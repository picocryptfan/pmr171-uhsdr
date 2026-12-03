/* Satellite tracking (coverage rows 55 and 56). The app sends TLE sets (SAT_SET), held in RAM
 * only: 16 slots, so SAT_LIST fits one frame, about 2 kB. While tracking, every 250 ms: the time
 * (a GPS fix, else the app's TIME_SET through the hop time base), the position (the fix, else the
 * app's from SAT_CTL), firmware/sat's look angles and range rate; receive is retuned when the
 * correction moves by the mode's step (FM 500 Hz, else 10 Hz) and the split TX frequency is set
 * pre-shifted the other way. The dial tunes the satellite's own frequency: a turn moves it, and
 * the correction stays on top. Nothing is retuned while keyed: the correction waits for receive.
 * No time or no position: tracking stops and the strip says why. */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "audio_driver.h"
#include "pmr171_gps_glue.h"    /* after UHSDR's headers: gps.h's <stdbool.h> would change their bool */
#include "gps.h"
#include "hopsync.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_sat_glue.h"
#include "oproto.h"
#include "sat.h"
#include <stdio.h>
#include <string.h>

#define SAT_TICK_MS      250u
#define SAT_JD_UNIX      2440587.5
#define SAT_PASS_RETRY   (600.0 / 86400.0)   /* no pass in the next day: look again in 10 min */

static struct { uint8_t used, name_len; uint8_t name[OPROTO_SAT_NAME_MAX]; struct sat_tle tle; } slots[OPROTO_SAT_SLOTS];
static struct sat_sgp4 sg;
static struct sat_look look;
static struct sat_pass pass;
static double pass_next;
static uint8_t on, first, have_pass, cur, last = 0xFFu, state = OPROTO_SAT_OFF, tsrc, psrc, app_pos, fresh;
static int32_t app_lat, app_lon, app_alt, rx_corr, tx_corr, rx_done, tx_done;
static uint32_t down_hz, up_hz, set_rx, last_ms;
static uint8_t pend_split;                      /* started keyed: split waits for receive, as Hop's pend_rx */
static const void *trk_band;                    /* the band tracked on: a band change stops the track */
static const char *note;
#define SAT_LIST_MS      60000u               /* SAT LIST: a sweep of the next passes at most once a minute */
static struct { uint8_t row; struct sat_pass p; } rows[OPROTO_SAT_SLOTS];
static struct sat_sgp4 list_sg;
static uint8_t list_sweep, list_at, list_started;
/* a set's search in slices: SAT_LIST_STEPS elevation steps (SGP4) a tick, never while TX is keyed. 120 of 60 s
 * is 2 h of the day a call, so 12 calls a set (3 s at the 250 ms tick) and 16 sets in 48 s, inside the minute
 * between sweeps; at the about 30 ms a day this file guessed before (not measured), about 2.5 ms a call. */
#define SAT_LIST_STEPS   120u
static struct sat_pass_search list_q;
static struct sat_obs list_o;
static struct sat_pass list_p;              /* the search's pass, copied to its row at the end */
static int8_t list_busy = -1;               /* the slot being searched */
static uint32_t list_ms;
static int32_t list_lat, list_lon;

static uint32_t freq_delta(void)
{
    if (ts.xlat == 0 && ts.tx_audio_source == TX_AUDIO_DIGIQ)
        return (uint32_t)AudioDriver_GetTranslateFreq();
    return 0;
}

static VfoReg *other_vfo(void)
{
    return &vfo[is_vfo_b() ? VFO_A : VFO_B].band[ts.band->band_mode];
}

static uint32_t unix_s(double jd)
{
    return jd > SAT_JD_UNIX ? (uint32_t)((jd - SAT_JD_UNIX) * 86400.0 + 0.5) : 0u;
}

static void stop(uint8_t st)
{
    static const char *const words[] = { [OPROTO_SAT_NO_TIME] = "SAT: NO TIME (GPS OR APP)",
        [OPROTO_SAT_NO_POS] = "SAT: NO POSITION (GPS OR APP)", [OPROTO_SAT_EMPTY] = "SAT: EMPTY SLOT",
        [OPROTO_SAT_DECAYED] = "SAT: NO ORBIT", [OPROTO_SAT_BAD_FREQ] = "SAT: NO DOWNLINK" };
    on = 0; state = st; fresh = 1;
    note = st < sizeof words / sizeof words[0] ? words[st] : NULL;
}

static void start(uint8_t slot, uint32_t down, uint32_t up)
{
    cur = slot; last = slot; down_hz = down; up_hz = up; have_pass = 0; first = 1; tsrc = psrc = 0;
    if (slot >= OPROTO_SAT_SLOTS || !slots[slot].used) { stop(OPROTO_SAT_EMPTY); return; }
    if (down == 0) { stop(OPROTO_SAT_BAD_FREQ); return; }
    if (sat_init(&sg, &slots[slot].tle) < 0) { stop(OPROTO_SAT_DECAYED); return; }
    pend_split = up && !is_splitmode();         /* TX on the other VFO, set in receive by the tick */
    if (pend_split && ts.txrx_mode == TRX_MODE_RX) { UiDriver_SetSplitMode(true); pend_split = 0; }
    trk_band = ts.band;
    on = 1; state = OPROTO_SAT_TRACK; fresh = 1; note = NULL;
}

uint8_t Pmr171Sat_Set(uint8_t slot, const uint8_t *name, uint8_t name_len, const uint8_t *l1, const uint8_t *l2)
{
    static struct sat_sgp4 t;   /* a deep-space set is refused here, not at the track */
    char a[OPROTO_SAT_LINE + 1], b[OPROTO_SAT_LINE + 1];
    struct sat_tle tle;
    if (slot >= OPROTO_SAT_SLOTS || name_len == 0 || name_len > OPROTO_SAT_NAME_MAX) return (uint8_t)-SAT_ELINE;
    memcpy(a, l1, OPROTO_SAT_LINE); a[OPROTO_SAT_LINE] = 0;
    memcpy(b, l2, OPROTO_SAT_LINE); b[OPROTO_SAT_LINE] = 0;
    int e = sat_tle_parse(a, b, &tle);
    if (e == 0) e = sat_init(&t, &tle);
    if (e < 0) return (uint8_t)-e;
    if (on && slot == cur) stop(OPROTO_SAT_OFF);
    slots[slot].used = 1; slots[slot].name_len = name_len; rows[slot].row = SAT_ROW_WAIT;
    if (list_busy == (int8_t)slot) list_busy = -1;   /* a search of the old set: dropped */
    memcpy(slots[slot].name, name, name_len); slots[slot].tle = tle;
    return 0;
}

void Pmr171Sat_Clear(uint8_t slot)
{
    for (uint8_t i = 0; i < OPROTO_SAT_SLOTS; i++)
        if (slot == OPROTO_SAT_ALL || slot == i) {
            if (on && cur == i) stop(OPROTO_SAT_OFF);
            slots[i].used = 0; rows[i].row = SAT_ROW_WAIT;
        }
}

void Pmr171Sat_Ctl(uint8_t action, uint8_t slot, uint32_t down, uint32_t up, uint8_t pos, int32_t lat_e7, int32_t lon_e7, int32_t alt_dm)
{
    if (pos) { app_pos = 1; app_lat = lat_e7; app_lon = lon_e7; app_alt = alt_dm; }
    if (action == 0) { stop(OPROTO_SAT_OFF); return; }
    start(slot, down, up);
}

void Pmr171Sat_List(struct oproto_msg *a)
{
    memset(a, 0, sizeof *a);
    a->type = OP_SAT_LIST;
    a->u.sat_list.n = OPROTO_SAT_SLOTS;
    for (uint8_t i = 0; i < OPROTO_SAT_SLOTS; i++)
        if (slots[i].used) {
            a->u.sat_list.slot[i].present = 1; a->u.sat_list.slot[i].cat = slots[i].tle.cat;
            a->u.sat_list.slot[i].epoch_s = unix_s(slots[i].tle.jd);
            a->u.sat_list.slot[i].name_len = slots[i].name_len; a->u.sat_list.slot[i].name = slots[i].name;
        }
}

static int32_t round_i32(double x)
{
    return (int32_t)(x >= 0 ? x + 0.5 : x - 0.5);
}

void Pmr171Sat_State(struct oproto_msg *a)
{
    memset(a, 0, sizeof *a);
    a->type = OP_SAT_STATE;
    a->u.sat_state.state = state; a->u.sat_state.slot = last == 0xFFu ? 0u : last;
    a->u.sat_state.time_src = tsrc; a->u.sat_state.pos_src = psrc;
    a->u.sat_state.down_hz = down_hz; a->u.sat_state.up_hz = up_hz;
    if (!on) return;
    int32_t az = round_i32(look.az * 10.0), el = round_i32(look.el * 10.0);
    a->u.sat_state.az_x10 = (uint16_t)(((az % 3600) + 3600) % 3600);
    a->u.sat_state.el_x10 = (int16_t)(el > 900 ? 900 : el < -900 ? -900 : el);
    a->u.sat_state.rate_mms = round_i32(look.rate * 1e6);
    a->u.sat_state.rx_hz = rx_corr; a->u.sat_state.tx_hz = tx_corr;
    if (have_pass) {
        a->u.sat_state.rise_s = unix_s(pass.rise); a->u.sat_state.peak_s = unix_s(pass.peak);
        a->u.sat_state.set_s = unix_s(pass.set);
        a->u.sat_state.peak_el = (uint8_t)(pass.el_max > 90.0 ? 90 : pass.el_max < 0.0 ? 0 : (int)(pass.el_max + 0.5));
    }
}

uint8_t Pmr171Sat_On(void) { return on; }

void Pmr171Sat_Menu(uint8_t want)
{
    if (!want) { if (on) stop(OPROTO_SAT_OFF); }
    else if (!on && last != 0xFFu) start(last, down_hz, up_hz);
}

static int32_t iabs(int32_t x) { return x < 0 ? -x : x; }

/* the time: the GPS fix's date, else the hop time base when it traces to GPS or the app's TIME_SET */
static void fix_now(struct gps_fix *f)
{
    char grid[9];
    memset(f, 0, sizeof *f);
    (void)Pmr171Gps_Now(f, grid);
}

static uint8_t when(const struct gps_fix *f, double *jd)
{
    uint64_t u;
    if (f->year >= 2000u) { *jd = sat_jd(f->year, f->month, f->day, f->utc_ms); return OPROTO_SAT_SRC_GPS; }
    if (hs_utc_trusted(Pmr171Crypt_Clock(), Pmr171Crypt_TickUs(), &u)) {
        *jd = SAT_JD_UNIX + (double)u / 86400000.0;
        return hs_src_now(Pmr171Crypt_Clock(), Pmr171Crypt_TickUs()) == HS_SRC_GPS ? OPROTO_SAT_SRC_GPS : OPROTO_SAT_SRC_APP;
    }
    return OPROTO_SAT_SRC_NONE;
}

/* the position: the fix's, else the one sent in SAT_CTL */
static uint8_t where(const struct gps_fix *f, int32_t *lat, int32_t *lon, int32_t *alt)
{
    if (f->fix) { *lat = f->lat_e7; *lon = f->lon_e7; *alt = f->alt_dm; return OPROTO_SAT_SRC_GPS; }
    if (app_pos) { *lat = app_lat; *lon = app_lon; *alt = app_alt; return OPROTO_SAT_SRC_APP; }
    return OPROTO_SAT_SRC_NONE;
}


static const char *track_tick(uint32_t ms)
{
    if (!on) {
        const char *n = note;
        note = NULL;
        if (fresh) { fresh = 0; Pmr171Oproto_PushSat(); }
        return n;
    }
    if ((const void *)ts.band != trk_band) { stop(OPROTO_SAT_OFF); return track_tick(ms); }   /* a band key: not a turn */
    if (ms - last_ms < SAT_TICK_MS && !fresh) return NULL;
    last_ms = ms;

    struct gps_fix f;
    double jd;
    int32_t lat, lon, alt;
    fix_now(&f);
    if ((tsrc = when(&f, &jd)) == OPROTO_SAT_SRC_NONE) { stop(OPROTO_SAT_NO_TIME); return track_tick(ms); }
    if ((psrc = where(&f, &lat, &lon, &alt)) == OPROTO_SAT_SRC_NONE) { stop(OPROTO_SAT_NO_POS); return track_tick(ms); }

    struct sat_obs o;
    sat_obs_set(&o, lat, lon, alt);
    if (sat_look_at(&sg, &o, jd, &look) < 0) { stop(OPROTO_SAT_DECAYED); return track_tick(ms); }
    rx_corr = (int32_t)(sat_rx_hz(down_hz, look.rate) - (int64_t)down_hz);
    tx_corr = up_hz ? (int32_t)(sat_tx_hz(up_hz, look.rate) - (int64_t)up_hz) : 0;
    if (!have_pass || jd >= pass_next) {   /* about 30 ms for a day's search, once a pass */
        have_pass = sat_next_pass(&sg, &o, jd, jd + 1.0, 0.0, 60.0, &pass) == 1;
        pass_next = have_pass ? pass.set : jd + SAT_PASS_RETRY;
    }

    if (ts.txrx_mode == TRX_MODE_TX) {     /* keyed: nothing moves; the correction waits for receive */
        if (state != OPROTO_SAT_HELD) state = OPROTO_SAT_HELD;
    } else {
        state = OPROTO_SAT_TRACK;
        if (pend_split) {                      /* started keyed: split now, then the first retune below */
            pend_split = 0;
            if (up_hz && !is_splitmode()) UiDriver_SetSplitMode(true);
        }
        const int32_t step = ts.dmod_mode == DEMOD_FM ? 500 : 10;
        int moved = 0;
        if (!first && df.tune_new != set_rx) {   /* the dial: the satellite's own frequency moves */
            down_hz = (uint32_t)((int64_t)down_hz + (int64_t)df.tune_new - (int64_t)set_rx);
            moved = 1;
        }
        if (first || moved || iabs(rx_corr - rx_done) >= step) {
            rx_done = rx_corr;
            set_rx = (uint32_t)((int64_t)down_hz + rx_corr) - freq_delta();
            df.tune_new = set_rx;              /* applied by the main loop */
        }
        if (up_hz && (first || iabs(tx_corr - tx_done) >= step)) {
            tx_done = tx_corr;
            other_vfo()->dial_value = (uint32_t)((int64_t)up_hz + tx_corr);   /* the TX check applies at key-up */
        }
        first = 0;
    }
    fresh = 0;
    Pmr171Oproto_PushSat();
    return NULL;
}

/* SAT LIST: each stored set's next pass, searched in the main loop (this tick, never the audio interrupt).
 * A sweep starts at most once a minute and searches one set per call (a day at a 60 s step, about 30 ms);
 * a pass still ahead or up is kept, so most sweeps search nothing. A move of the position over about
 * 1 km, or a set replaced or cleared, searches again. */
static void list_tick(uint32_t ms)
{
    if (ts.txrx_mode != TRX_MODE_RX) return;   /* keyed: PTT is the main loop's, an unkey never waits on this */
    if (list_busy >= 0) {
        const uint8_t i = (uint8_t)list_busy;
        if (!slots[i].used) { list_busy = -1; return; }   /* cleared (a replace drops it where it is set) */
        const int r = sat_pass_step(&list_q, &list_sg, &list_o, SAT_LIST_STEPS, &list_p);
        if (r == SAT_PASS_MORE) return;
        list_busy = -1;
        rows[i].p = list_p;
        rows[i].row = r == 1 ? SAT_ROW_PASS : r == 0 ? SAT_ROW_NONE : SAT_ROW_NO_ORBIT;
        return;
    }
    if (!list_sweep) {
        if (list_started && ms - list_ms < SAT_LIST_MS) return;
        list_started = 1; list_ms = ms; list_sweep = 1; list_at = 0;
    }
    while (list_at < OPROTO_SAT_SLOTS && !slots[list_at].used) list_at++;
    if (list_at >= OPROTO_SAT_SLOTS) { list_sweep = 0; return; }
    const uint8_t i = list_at++;
    struct gps_fix f;
    double jd;
    int32_t lat, lon, alt;
    fix_now(&f);
    if (when(&f, &jd) == OPROTO_SAT_SRC_NONE) { rows[i].row = SAT_ROW_NO_TIME; return; }
    if (where(&f, &lat, &lon, &alt) == OPROTO_SAT_SRC_NONE) { rows[i].row = SAT_ROW_NO_POS; return; }
    if (iabs(lat - list_lat) > 100000 || iabs(lon - list_lon) > 100000) {   /* 0.01 deg */
        list_lat = lat; list_lon = lon;
        for (uint8_t k = 0; k < OPROTO_SAT_SLOTS; k++) rows[k].row = SAT_ROW_WAIT;
    }
    if (rows[i].row == SAT_ROW_NO_ORBIT || (rows[i].row == SAT_ROW_PASS && jd < rows[i].p.set)) return;
    if (sat_init(&list_sg, &slots[i].tle) < 0) { rows[i].row = SAT_ROW_NO_ORBIT; return; }
    sat_obs_set(&list_o, lat, lon, alt);
    rows[i].row = SAT_ROW_WAIT;             /* searching: its old pass is over */
    sat_pass_begin(&list_q, jd, jd + 1.0, 0.0, 60.0, &list_p);
    list_busy = (int8_t)i;
}

const char *Pmr171Sat_Tick(uint32_t ms)
{
    list_tick(ms);
    return track_tick(ms);
}

static uint8_t nth(uint8_t row)   /* SAT LIST's row'th stored set's slot, or OPROTO_SAT_SLOTS */
{
    for (uint8_t i = 0; i < OPROTO_SAT_SLOTS; i++)
        if (slots[i].used && row-- == 0) return i;
    return OPROTO_SAT_SLOTS;
}

uint8_t Pmr171Sat_Count(void)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < OPROTO_SAT_SLOTS; i++) n += slots[i].used;
    return n;
}

void Pmr171Sat_RowText(uint8_t row, char *buf, uint8_t n)
{
    const uint8_t i = nth(row);
    struct gps_fix f;
    double jd = 0;
    int32_t lat, lon, alt;
    int r;
    if (n == 0) return;
    if (i >= OPROTO_SAT_SLOTS) { snprintf(buf, n, "No sets (the app)"); return; }
    fix_now(&f);
    if (when(&f, &jd) == OPROTO_SAT_SRC_NONE) r = SAT_ROW_NO_TIME;
    else if (where(&f, &lat, &lon, &alt) == OPROTO_SAT_SRC_NONE) r = SAT_ROW_NO_POS;
    else r = rows[i].row;
    (void)sat_row_text(buf, n, (const char *)slots[i].name, slots[i].name_len, r, &rows[i].p, jd);
}

void Pmr171Sat_Pick(uint8_t row)
{
    const uint8_t i = nth(row);
    if (i >= OPROTO_SAT_SLOTS) return;
    if (i == last && down_hz) start(i, down_hz, up_hz);                  /* the last one: its downlink and uplink again */
    else start(i, (uint32_t)(df.tune_new + freq_delta()), 0);         /* another: the dial is its downlink, no uplink */
}

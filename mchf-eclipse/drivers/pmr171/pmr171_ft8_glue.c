/*
 * PMR-171: FT8, FT4 and FT2 on the radio: decoding, and sending from the link (fx_run) through the same
 * TX request and TX check as CAT TX; a receive-only image (PMR171_RX_ONLY) has no send code at all.
 * The mode arena lives in SRAM1 from 32 KiB, SRAM2 and SRAM3 (0x30008000-0x30047FFF,
 * the linker's .fxarena; nothing else goes there, tools/check-pmr171-layout.sh). The
 * audio interrupt copies the 12 kHz (or 24 kHz) USB audio into a ring; each main-loop
 * pass drains it into fx_feed, then runs one slice of a waiting decode and sends the list
 * to the links in parts. The clock (firmware/ft8/fx_clock.c): the link's UTC when it set one,
 * else GPS UTC while a fix is held and GPS CLOCK is on, else the RTC's time of day when the
 * board's RTC runs (ts.rtc_present), else the local clock, on from the last sync.
 */
#include <string.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "cat_driver.h"
#include "arena.h"
#include "fx.h"
#include "ft2.h"
#include "fx_ring.h"
#include "fx_clock.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_gps_glue.h"
#ifndef PMR171_RX_ONLY
#include "audio_driver.h"
#include "fx_run.h"
#include "pmr171_keys_glue.h"
#include "pmr171_vox_glue.h"
#endif
#include "pmr171_js8_glue.h"
#include "pmr171_crypt_clear.h"
#include "pmr171_dec_glue.h"
#include "pmr171_olivia_glue.h"
#include "pmr171_wspr_glue.h"   /* after UHSDR's headers: its <stdbool.h> would change their bool */

#define FT8_SLICE   1u          /* candidates a pass after the search: host 1.4 ms at most (test_ft8 test_sliced);
                                   the search runs FX_SEARCH_ROWS rows a pass (test_search) */
#define FT8_DRAIN   2048u       /* samples a pass at most: 170 ms at 12 kHz */
#define FT8_PART    400u        /* FT8_LIST line bytes a frame */

uint8_t pmr171_ft8_mode = FT8_MODE_DEFAULT;
uint8_t pmr171_ft8_wd = FT8_WD_DEFAULT;
uint16_t pmr171_ft8_station[8];
static uint8_t pushed_mode = 0xFFu;     /* FT8_STATE pushed when the mode changes, the menu's too */
#ifndef PMR171_RX_ONLY
#define FT8_TX_LEVEL 16384.0f           /* the send's peak, int16 full scale -6 dB, as USB audio at -6 dBFS */
static struct fx_run RUN;
static int run_port = -1;               /* the link port that started it; -1 the panel */
static uint8_t panel_on;                /* a run the panel started, its end not yet told */
#define FT8_PANEL_CQ_MAX 5u             /* the panel's CQ: calls before it stops */
static struct fx_tx *volatile tx_buf;   /* set while the samples go out (the audio interrupt reads it) */
static volatile uint8_t tx_audio;       /* 0 off, 1 keyed for a send: silence, 2 the samples */
static volatile uint8_t tx_done;        /* the samples are all out */
static bool dec_busy;                   /* a slot's decode under way */
static struct { uint8_t run, step, stop; uint16_t wd_min; char text[FX_TEXT_LEN]; } pushed_tx;
#endif

/* the mode arena: one region, one owner at a time (firmware/arena) */
uint8_t pmr171_fx_arena[256u * 1024u] __attribute__((section(".fxarena"), aligned(32)));
static struct arena A;
static bool a_ok;

static struct fx *E;
static struct ft2 *E2;                  /* FT2 (FT2_MODE): its own engine, E stays NULL */
/* FT2's decode time (tools/swd/run.py diag reads its first FT2_TIME_WORDS words) */
struct ft2_time pmr171_ft2_time __attribute__((used));
static uint8_t open_mode, fail_mode;
static uint32_t open_rate, fail_rate;
static struct fx_ring R;
static struct fx_level L;
static volatile bool tap_on;
static volatile uint32_t tap_rate, tap_seen;

/* the list being sent, a part a pass */
static bool list_pending;
static int list_i;
static uint32_t list_gen;   /* lists done: the FT8 screen redraws on a new one */

/* the clock: offsets from the local clock (HAL_GetTick) to UTC's time of day */
static bool rtc_ok, link_ok, rtc_seen;
static int64_t rtc_off, link_off;
static uint32_t rtc_tr;
static uint8_t rtc_edges;
static struct fx_clock clk;
/* the RTC's date, taken with rtc_off: FT2 counts its 3.8 s cycles from the epoch (ft2_day_phase_ms) */
static bool rtc_days_ok;
static int64_t rtc_days;
_Static_assert(FX_CLOCK_GPS == (int)OPROTO_FT8_CLOCK_GPS && FX_CLOCK_LINK == (int)OPROTO_FT8_CLOCK_LINK, "the clock ids");
/* the longest decode slice since FT8 or FT4 was turned on, DWT cycles (FT8_STATE) */
static uint32_t slice_max;

void Pmr171Ft8_AudioTap(const float *x, uint16_t n, uint32_t rate)
{
    tap_seen = rate;
    if (!tap_on || rate != tap_rate) return;
    fx_ring_push(&R, x, n, HAL_GetTick());
}

/* the RTC's seconds edge sets the offset; the largest of 64 edges is the one seen soonest */
static void clock_tick(uint32_t now)
{
    if (!ts.rtc_present) return;
    const uint32_t tr = RTC->TR & 0x007F7F7Fu;
    const uint32_t dr = RTC->DR;                    /* reading TR locks the shadow registers until DR is read */
    if (!rtc_seen) { rtc_seen = true; rtc_tr = tr; return; }
    if (tr == rtc_tr) return;
    rtc_tr = tr;
    const uint32_t h = ((tr >> 20) & 3u) * 10u + ((tr >> 16) & 15u);
    const uint32_t m = ((tr >> 12) & 7u) * 10u + ((tr >> 8) & 15u);
    const uint32_t s = ((tr >> 4) & 7u) * 10u + (tr & 15u);
    const int64_t est = (int64_t)((h * 3600u + m * 60u + s) * 1000u) - (int64_t)now;
    if (!rtc_ok || est > rtc_off || rtc_edges == 0) {
        rtc_off = est;
        const unsigned y = ((dr >> 20) & 15u) * 10u + ((dr >> 16) & 15u), mo = ((dr >> 12) & 1u) * 10u + ((dr >> 8) & 15u);
        const unsigned d = ((dr >> 4) & 3u) * 10u + (dr & 15u);
        rtc_days_ok = y >= 25u && mo >= 1u && mo <= 12u && d >= 1u && d <= 31u;   /* 2025 on: a date someone set */
        if (rtc_days_ok) rtc_days = ft2_days_from_civil(2000 + (int)y, mo, d);
    }
    rtc_ok = true;
    rtc_edges = (uint8_t)((rtc_edges + 1u) & 63u);
}

static uint8_t clock_src(int64_t *off)
{
    uint32_t g_utc, g_at;
    struct fx_clock_in in = { .link_ok = link_ok, .rtc_ok = rtc_ok, .link_off = link_off, .rtc_off = rtc_off };
    if (Pmr171Gps_ClockSync(&g_utc, &g_at)) {
        in.gps_ok = 1;
        in.gps_off = (int64_t)g_utc - (int64_t)g_at;
    }
    return fx_clock_pick(&clk, &in, HAL_GetTick(), off);
}

static bool eng_on(void) { return E != NULL || E2 != NULL; }
static enum fx_mode run_mode(void) { return open_mode == FT2_MODE ? FX_FT2 : open_mode == 2u ? FX_FT4 : FX_FT8; }
/* FT2's cycles from the epoch: the date's phase added to the time of day; 0 without a date (not aligned) */
static int64_t ft2_phase(void) { return E2 && rtc_days_ok ? (int64_t)ft2_day_phase_ms(rtc_days, FT2_PERIOD_MS) : 0; }
static const struct fx_decode *eng_list(int *n) { return E2 ? ft2_list(E2, n) : fx_list(E, n); }
static int64_t eng_slot(void) { return E2 ? ft2_list_slot(E2) : fx_list_slot(E); }
void Pmr171Ft8_SetMode(uint8_t mode) { pmr171_ft8_mode = mode <= FT8_MODE_MAX ? mode : 0u; }

void Pmr171Ft8_SetUtc(uint32_t utc_ms_of_day)
{
    link_off = (int64_t)utc_ms_of_day - (int64_t)HAL_GetTick();
    link_ok = true;
}

uint8_t Pmr171Ft8_State(uint8_t *clock, uint32_t *utc_ms_of_day, uint32_t *slice_cycles)
{
    *slice_cycles = Pmr171Js8_IsOpen() ? Pmr171Js8_SliceMax() : slice_max;
    int64_t off;
    *clock = clock_src(&off);
    int64_t t = ((int64_t)HAL_GetTick() + off) % (int64_t)OPROTO_FT8_DAY_MS;
    *utc_ms_of_day = (uint32_t)(t < 0 ? t + OPROTO_FT8_DAY_MS : t);
    return pmr171_ft8_mode;
}

void Pmr171Ft8_StationText(char *out, size_t cap)
{
    char st[17];
    for (int i = 0; i < 8; i++) { st[2 * i] = (char)(pmr171_ft8_station[i] & 0xFFu); st[2 * i + 1] = (char)(pmr171_ft8_station[i] >> 8); }
    st[11] = 0;                                     /* a callsign of up to 11 */
    char grid[5];
    memcpy(grid, st + 12, 4);
    grid[4] = 0;
    size_t n = 0;
    for (const char *c = st; *c && n + 1 < cap; c++) out[n++] = (*c >= 0x20 && *c < 0x7F) ? *c : '?';
    if (n && grid[0] && n + 5 < cap) { out[n++] = ' '; for (int i = 0; i < 4; i++) out[n++] = (grid[i] >= 0x20 && grid[i] < 0x7F) ? grid[i] : '?'; }
    out[n] = 0;
}

void Pmr171Ft8_StateMsg(struct oproto_msg *m)
{
    m->type = OP_FT8_STATE;
    m->u.ft8.mode = Pmr171Ft8_State(&m->u.ft8.clock, &m->u.ft8.utc_ms, &m->u.ft8.slice_cycles);
}

#ifdef PMR171_RX_ONLY
int Pmr171Ft8_SetStation(const uint8_t *t, uint16_t n) { (void)t; (void)n; return OPE_RX_ONLY; }
int Pmr171Ft8_Send(int port, uint8_t action, uint8_t parity, uint16_t hz, const uint8_t *t, uint16_t n)
{
    (void)port; (void)action; (void)parity; (void)hz; (void)t; (void)n;
    return OPE_RX_ONLY;
}
int Pmr171Ft8_TxMsg(struct oproto_msg *m) { (void)m; return false; }
int Pmr171Ft8_PanelStop(void) { return 0; }
const char *Pmr171Ft8_PanelEnded(void) { return NULL; }
#else
int Pmr171Ft8_SetStation(const uint8_t *t, uint16_t n)
{
    char call[12] = { 0 }, grid[5] = { 0 };
    uint16_t i = 0, k = 0;
    while (i < n && t[i] != ' ') { if (k >= 11) return OPE_BAD_VALUE; call[k++] = (char)t[i++]; }
    if (i < n) {
        i++;
        for (k = 0; i < n; i++) { if (k >= 4) return OPE_BAD_VALUE; grid[k++] = (char)t[i]; }
    }
    if (call[0] ? !fx_run_call_ok(call) || !fx_run_grid_ok(grid) : grid[0] != 0) return OPE_BAD_VALUE;
    if (RUN.run != FXR_IDLE) fx_run_stop(&RUN, FXR_S_LINK);    /* a new station: what runs stops */
    uint8_t st[16] = { 0 };
    memcpy(st, call, 11);
    memcpy(st + 12, grid, 4);
    for (int j = 0; j < 8; j++) pmr171_ft8_station[j] = (uint16_t)(st[2 * j] | (st[2 * j + 1] << 8));
    return 0;
}

int Pmr171Ft8_Send(int port, uint8_t action, uint8_t parity, uint16_t hz, const uint8_t *t, uint16_t n)
{
    if (action == OPROTO_FT8_STOP) { fx_run_stop(&RUN, FXR_S_LINK); return 0; }
    if (action == OPROTO_FT8_TEXT && Pmr171Crypt_ClearRefuse(PMR171_CRYPT_NO_FT8)) return OPE_TX_REFUSED;   /* Crypt on */
    if (!eng_on() || !open_mode || ts.dmod_mode != DEMOD_USB || ts.tx_audio_source != TX_AUDIO_DIG) return OPE_TX_REFUSED;
    char text[FX_TEXT_LEN];
    if (n >= sizeof text) return OPE_BAD_VALUE;
    memcpy(text, t, n);
    text[n] = 0;
    struct fx_seq_cfg c;
    memset(&c, 0, sizeof c);
    char st[17];
    Pmr171Ft8_StationText(st, sizeof st);
    char *sp = strchr(st, ' ');
    if (sp) { *sp = 0; memcpy(c.mycall, st, strlen(st)); memcpy(c.mygrid, sp + 1, 4); }
    else memcpy(c.mycall, st, strlen(st));
    { char g[9]; if (Pmr171Gps_Grid(g, 4) == 4) memcpy(c.mygrid, g, 4); }   /* GPS GRID: RAM only */
    c.retries = 3;
    c.cq_max = port < 0 ? FT8_PANEL_CQ_MAX : 0u;   /* the link's: the watchdog bounds it */
    if (fx_run_start(&RUN, &c, run_mode(), action, parity, hz, text, pmr171_ft8_wd, HAL_GetTick()))
        return OPE_BAD_VALUE;
    run_port = port;
    panel_on = port < 0;
    return 0;
}

int Pmr171Ft8_PanelStop(void)
{
    if (!panel_on || RUN.run == FXR_IDLE)
        return 0;
    fx_run_stop(&RUN, FXR_S_LINK);
    return 1;
}

const char *Pmr171Ft8_PanelEnded(void)
{
    if (!panel_on || RUN.run != FXR_IDLE)
        return NULL;
    panel_on = 0;
    switch (RUN.stop) {
    case FXR_S_LINK:     return "FT8 send stopped";
    case FXR_S_REFUSED:  return "FT8 send refused by the TX check";
    case FXR_S_WATCHDOG: return "FT8 send stopped by the watchdog";
    default:             return "FT8 send ended";
    }
}

int Pmr171Ft8_TxMsg(struct oproto_msg *m)
{
    m->type = OP_FT8_TX;
    m->u.ft8_tx.run = RUN.run;
    m->u.ft8_tx.step = RUN.seq.state;
    m->u.ft8_tx.stop = RUN.stop;
    m->u.ft8_tx.parity = RUN.parity;
    m->u.ft8_tx.hz = RUN.hz;
    m->u.ft8_tx.wd_s = (uint16_t)fx_run_wd_left(&RUN, HAL_GetTick());
    m->u.ft8_tx.len = (uint16_t)strlen(RUN.text);
    m->u.ft8_tx.text = (const uint8_t *)RUN.text;
    return true;
}

/* the audio interrupt, TX from USB audio: while a send is keyed it replaces the samples */
void Pmr171Ft8_TxAudio(AudioSample_t *a, uint16_t n)
{
    const uint8_t js = Pmr171Js8_TxAudio();         /* a JS8 send (pmr171_js8_glue.c): 1 silence, 2 its samples */
    /* an SSTV send (pmr171_dec_glue.c), the same; the arena keeps one. TUNE leaves an armed one as it is: no render,
     * no key-up counted, the tune tone goes out */
    const uint8_t sv = ts.tune ? 0u : Pmr171Sstv_TxAudio();
    const uint8_t ov = ts.tune ? 0u : Pmr171Olivia_TxAudio();   /* an Olivia send (pmr171_olivia_glue.c), the same */
    if (!tx_audio && !js && !sv && !ov) return;
    struct fx_tx *const t = tx_buf;
    uint16_t i = 0;
    if (ts.txrx_mode == TRX_MODE_TX && (sv ? sv == 2u : ov ? ov == 2u : js ? js == 2u : tx_audio == 2u && t && !tx_done)) {
        float f[32];
        while (i < n) {
            const uint32_t k = n - i < 32u ? n - i : 32u;
            const uint32_t got = sv ? Pmr171Sstv_TxFill(f, k) : ov ? Pmr171Olivia_TxFill(f, k) : js ? Pmr171Js8_TxFill(f, k) : fx_tx_fill(t, f, k);
            for (uint32_t j = 0; j < got; j++) {
                const float v = f[j] * FT8_TX_LEVEL;
                a[i + j].l = a[i + j].r = (__typeof__(a->l))v;
            }
            i += (uint16_t)got;
            if (got < k) { if (!js && !sv && !ov) tx_done = 1; break; }
        }
    }
    for (; i < n; i++) a[i].l = a[i].r = 0;
}

/* another source holds TX or asks for it: CAT, the link's PTT, VOX, tune (its own audio goes out) */
static bool other_holds(void)
{
    return CatDriver_CatPttActive() || Pmr171Oproto_PttActive() || Pmr171Vox_Holding() || ts.tune;
}

/* TX or a key-up not ours: a panel key (any key stops a send), or another source */
static bool other_tx(void)
{
    return Pmr171Keys_Physical() != 0u || other_holds();
}

/* a send keyed, from its key-up until its unkey: the PTT handler holds TX on, as for VOX */
bool Pmr171Ft8_Holding(void)
{
    return fx_run_keyed(&RUN) || Pmr171Js8_Keyed() || Pmr171Olivia_Keyed();
}

uint8_t Pmr171Ft8_Others(void) { return (uint8_t)((other_tx() ? 1u : 0u) | (other_holds() ? 2u : 0u)); }

static void send_tick(uint32_t now, int64_t utc)
{
    if (RUN.run != FXR_IDLE && (!eng_on() || ts.dmod_mode != DEMOD_USB || ts.tx_audio_source != TX_AUDIO_DIG
                                || RUN.mode != run_mode()))
        fx_run_stop(&RUN, FXR_S_MODE);
    const struct fx_run_in in = {
        .utc_ms = utc, .ms = now, .tx_on = ts.txrx_mode == TRX_MODE_TX, .pending = ts.ptt_req, .audio_done = tx_done,
        .other = other_tx(), .link_up = (uint8_t)(run_port < 0 || Pmr171Oproto_InControl(run_port)), .decoding = dec_busy,
        .other_tx = other_holds(),
    };
    uint32_t lead = 0;
    switch (fx_run_tick(&RUN, &in, &lead)) {
    case FXR_KEY:
        tx_done = 0;
        tx_buf = NULL;
        tx_audio = 1;                               /* silence, not the PC's audio, while keyed for a send */
        if (!RadioManagement_IsTxDisabled())        /* as CAT TX; otherwise no TX shows and fx_run stops, refused */
            RadioManagement_Request_TxOn();         /* the TX check again in RadioManagement_SwitchTxRx */
        break;
    case FXR_AUDIO: {
        struct fx_tx *const t = E2 ? ft2_txbuf(E2) : E ? fx_txbuf(E) : NULL;
        if (t && (RUN.mode == FX_FT2 ? ft2_tx_prepare(t, RUN.text, (float)RUN.hz, AUDIO_SAMPLE_RATE, lead)
                                     : fx_tx_prepare(t, (enum fx_mode)RUN.mode, RUN.text, (float)RUN.hz, AUDIO_SAMPLE_RATE, lead)) == 0) {
            tx_buf = t;
            __DSB();
            tx_audio = 2;
        } else
            fx_run_stop(&RUN, FXR_S_DONE);          /* doesn't encode: unkeyed next pass */
        break;
    }
    case FXR_UNKEY:
        tx_audio = 1;                               /* silence until TX is off: never the PC's audio */
        tx_buf = NULL;
        RadioManagement_Request_TxOff();
        break;
    default:
        break;
    }
    if (fx_run_audio_free(&RUN, &in)) tx_audio = 0;   /* TX off, or another source's TX: its own audio; a plain key: zeros */
    /* FT8_TX to the links when it changes (the watchdog by the minute) */
    const uint16_t wd_min = (uint16_t)((fx_run_wd_left(&RUN, now) + 59u) / 60u);
    if (pushed_tx.run != RUN.run || pushed_tx.step != RUN.seq.state || pushed_tx.stop != RUN.stop
        || pushed_tx.wd_min != wd_min || strcmp(pushed_tx.text, RUN.text) != 0) {
        struct oproto_msg m;
        Pmr171Ft8_TxMsg(&m);
        if (Pmr171Oproto_PushFt8(&m) != 0) {        /* -1: no link wants it; else wait for room */
            pushed_tx.run = RUN.run; pushed_tx.step = RUN.seq.state; pushed_tx.stop = RUN.stop; pushed_tx.wd_min = wd_min;
            memcpy(pushed_tx.text, RUN.text, sizeof pushed_tx.text);
        }
    }
}
#endif

static void ft8_close(void)
{
#ifndef PMR171_RX_ONLY
    if (tx_audio) tx_audio = 1;                     /* the interrupt leaves the arena first; silence while keyed */
    tx_buf = NULL;
    __DSB();
#endif
    tap_on = false;
    if (E) fx_close(E);
    if (E2) ft2_close(E2);
    E = NULL;
    E2 = NULL;
    open_mode = 0;
    list_pending = false;
}

static void ft8_open(uint8_t mode, uint32_t rate)
{
    struct fx_cfg c;
    enum arena_rc rc;
    if (mode == FT2_MODE) {
        struct ft2_cfg c2;
        ft2_cfg_default(&c2, rate);
        E2 = ft2_open(&A, &c2, &rc);
        ft2_time_reset(&pmr171_ft2_time);
    } else {
        fx_cfg_default(&c, mode == 2u ? FX_FT4 : FX_FT8, rate);
        E = fx_open(&A, &c, &rc);
    }
    if (!eng_on()) { fail_mode = mode; fail_rate = rate; return; }       /* not tried again until either changes */
    fail_mode = 0;
    open_mode = mode;
    open_rate = rate;
    fx_ring_init(&R, rate);
    L.ms = 0.0f;
    tap_rate = rate;
    list_pending = false;
    slice_max = 0;
}

/* JS8 (pmr171_js8_glue.c): the same tap, ring and level, no FT8 engine open */
static void js8_start(uint8_t mode, uint32_t rate)
{
    if (!Pmr171Js8_Open(&A, mode, rate)) { fail_mode = mode; fail_rate = rate; return; }
    fail_mode = 0;
    open_mode = mode;
    open_rate = rate;
    fx_ring_init(&R, rate);
    L.ms = 0.0f;
    tap_rate = rate;
}
static void js8_stop(void)
{
    tap_on = false;
    Pmr171Js8_Close();
    open_mode = 0;
}

/* WSPR (pmr171_wspr_glue.c): the same tap, ring, level and clock; it holds the arena while on */
static void wspr_start(uint32_t rate)
{
    if (!Pmr171Wspr_Open(&A, rate)) { fail_mode = WSPR_MODE; fail_rate = rate; return; }
    fail_mode = 0;
    open_mode = WSPR_MODE;
    open_rate = rate;
    fx_ring_init(&R, rate);
    L.ms = 0.0f;
    tap_rate = rate;
}

/* Olivia and Contestia (pmr171_olivia_glue.c): the same tap and ring; it holds the arena while on */
static void olivia_start(uint32_t rate)
{
    if (Pmr171Olivia_Open(&A, rate) != OLIVIA_OK) { fail_mode = OLIVIA_MODE; fail_rate = rate; return; }
    fail_mode = 0;
    open_mode = OLIVIA_MODE;
    open_rate = rate;
    fx_ring_init(&R, rate);
    tap_rate = rate;
}

/* one FT8_LIST part a pass; dropped when no link wants it */
static void push_part(void)
{
    static uint8_t lines[FT8_PART];
    int n;
    const struct fx_decode *l = eng_list(&n);
    size_t len = 0;
    int k = list_i;
    for (; k < n; k++) {
        const struct oproto_ft8_line x = { l[k].snr, l[k].kind, l[k].dt_cs, l[k].hz, (uint8_t)strlen(l[k].text), l[k].text };
        const size_t w = oproto_ft8_line_put(lines + len, sizeof lines - len, &x);
        if (!w) break;
        len += w;
    }
    const int64_t per_day = (int64_t)(OPROTO_FT8_DAY_MS / fx_period_ms(run_mode()));   /* FT2: 22736 */
    const int64_t s = eng_slot() % per_day;
    struct oproto_msg m = { .type = OP_FT8_LIST };
    m.u.ft8_list.slot = (uint16_t)(s < 0 ? s + per_day : s);
    m.u.ft8_list.mode = open_mode;
    m.u.ft8_list.flags = k >= n ? OPROTO_FT8_LAST : 0u;
    m.u.ft8_list.n = (uint8_t)(k - list_i);
    m.u.ft8_list.len = (uint16_t)len;
    m.u.ft8_list.lines = lines;
    const int r = Pmr171Oproto_PushFt8(&m);
    if (r < 0) { list_pending = false; return; }
    if (r > 0) { list_i = k; list_pending = k < n; }
}

void Pmr171Ft8_Tick(void)
{
    const uint32_t now = HAL_GetTick();
    if (!a_ok) {                                    /* once, at boot: SRAM1, SRAM2 and SRAM3 clocks on, then the arena */
        RCC->AHB2ENR |= (1u << 29) | (1u << 30) | (1u << 31);
        (void)RCC->AHB2ENR;
        __DSB();
        a_ok = arena_init(&A, pmr171_fx_arena, sizeof pmr171_fx_arena) == ARENA_OK;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* the cycle counter, for the slice count (as the expander glue) */
        DWT->LAR = 0xC5ACCE55u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        if (!a_ok) return;
    }
    clock_tick(now);
    const uint8_t want = pmr171_ft8_mode <= FT8_MODE_MAX ? pmr171_ft8_mode : 0u;
    const uint32_t rate = tap_seen ? tap_seen : FX_RATE;
    if (eng_on() && (want != open_mode || rate != open_rate)) ft8_close();
    if (Pmr171Js8_IsOpen() && (want != open_mode || rate != open_rate)) js8_stop();
    if (Pmr171Wspr_IsOpen() && (want != open_mode || rate != open_rate)) { tap_on = false; Pmr171Wspr_Close(); open_mode = 0; }
    if (Pmr171Olivia_IsOpen() && (want != open_mode || rate != open_rate || Pmr171Olivia_Stale())) { tap_on = false; Pmr171Olivia_Close(); open_mode = 0; }
    if (!want || (want == OLIVIA_MODE && fail_mode == OLIVIA_MODE && Pmr171Olivia_Retry())) fail_mode = 0;   /* Olivia: a new pair or centre, or the arena busy 2 s ago */
    if (!eng_on() && !Pmr171Js8_IsOpen() && !Pmr171Wspr_IsOpen() && !Pmr171Olivia_IsOpen() && want && !(want == fail_mode && rate == fail_rate))
    {
        if (want == OLIVIA_MODE) olivia_start(rate); else if (want == WSPR_MODE) wspr_start(rate); else if (want >= JS8_MODE_FIRST) js8_start(want, rate); else ft8_open(want, rate);
    }
    if (pushed_mode != pmr171_ft8_mode) {          /* the menu's change too */
        struct oproto_msg m;
        Pmr171Ft8_StateMsg(&m);
        if (Pmr171Oproto_PushFt8(&m) != 0) pushed_mode = pmr171_ft8_mode;
    }
    int64_t off;
    clock_src(&off);
#ifndef PMR171_RX_ONLY
    if (!eng_on()) dec_busy = false;
    send_tick(now, (int64_t)now + off + ft2_phase());   /* FT2: fx_run's slots are the engine's */
    Pmr171Js8_SendTick(now, off);                   /* JS8's send: ticked when closed too, so a mode change unkeys */
#endif
    if (Pmr171Olivia_IsOpen())
    {
        const bool otx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
        tap_on = !otx && ts.dmod_mode == DEMOD_USB;
        static float ob[256];
        uint32_t ototal = 0, ogot;
        int64_t ot;
        while (ototal < FT8_DRAIN && (ogot = fx_ring_pop(&R, ob, 256u, &ot)) > 0) {
            ototal += ogot;
            if (!otx) Pmr171Olivia_Feed(ob, ogot);  /* no feed while sending, as FT8 */
        }
        Pmr171Olivia_Run();                         /* its text to the link's TEXT ring */
        return;
    }
    if (Pmr171Wspr_IsOpen())
    {
        const bool wtx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
        tap_on = !wtx && ts.dmod_mode == DEMOD_USB;
        static float wb[256];
        uint32_t wtotal = 0, wgot;
        int64_t wt;
        while (wtotal < FT8_DRAIN && (wgot = fx_ring_pop(&R, wb, 256u, &wt)) > 0) {
            wtotal += wgot;
            if (wtx) continue;                      /* no feed while sending, as FT8: the window takes the gap */
            fx_level_apply(&L, wb, wgot, open_rate);
            Pmr171Wspr_Feed(wb, wgot, wt + off);
        }
        Pmr171Wspr_Run(wtx);                        /* one decode slice a pass at most */
        return;
    }
    if (Pmr171Js8_IsOpen())
    {
        const bool jtx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
        tap_on = !jtx && ts.dmod_mode == DEMOD_USB;
        static float jb[256];
        uint32_t jtotal = 0, jgot;
        int64_t jt;
        while (jtotal < FT8_DRAIN && (jgot = fx_ring_pop(&R, jb, 256u, &jt)) > 0) {
            jtotal += jgot;
            if (jtx) continue;                      /* no feed while sending, as FT8 */
            fx_level_apply(&L, jb, jgot, open_rate);
            Pmr171Js8_Feed(jb, jgot, jt);
        }
        Pmr171Js8_Run(now, off, jtx);
        return;
    }
    if (!eng_on()) return;
    if (E2) ft2_set_offset(E2, off + ft2_phase()); else fx_set_offset(E, off);
    /* TX on, or a key-up on its way (PTT, CAT, tune, a stop not yet done): no feed and no decode slice, so the
     * pass stays short while the PTT handler and the TX protection wait in this loop; the slot is dropped */
    const bool tx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
    tap_on = !tx && ts.dmod_mode == DEMOD_USB;
    if (tx) { if (E2) ft2_cut(E2, (int64_t)now); else fx_cut(E, (int64_t)now); }
    static float blk[256];
    uint32_t total = 0, got;
    int64_t t;
    while (total < FT8_DRAIN && (got = fx_ring_pop(&R, blk, 256u, &t)) > 0) {
        total += got;
        if (tx) continue;                           /* no feed while sending: what waited is dropped */
        fx_level_apply(&L, blk, got, open_rate);
        if (E2) ft2_feed(E2, blk, got, t); else fx_feed(E, blk, got, t);
    }
    if (!tx && ((E2 ? ft2_poll(E2, (int64_t)now, NULL) : fx_poll(E, (int64_t)now, NULL)) & FX_EV_DECODE)) {
#ifndef PMR171_RX_ONLY
        dec_busy = true;
#endif
        const uint32_t c0 = DWT->CYCCNT;
        const int r = E2 ? ft2_decode_step(E2, FT8_SLICE) : fx_decode_step(E, FT8_SLICE);
        const uint32_t dc = DWT->CYCCNT - c0;
        if (dc > slice_max) slice_max = dc;
        if (E2) ft2_time_slice(&pmr171_ft2_time, dc, HAL_GetTick(), r);
        if (r >= 0) {
            list_i = 0;
            list_pending = true;
            list_gen++;
#ifndef PMR171_RX_ONLY
            dec_busy = false;
            int n;
            const struct fx_decode *l = eng_list(&n);
            fx_run_rx(&RUN, eng_slot(), l, n);    /* the sequencer takes the other side's slots */
#endif
        }
    }
    if (list_pending) push_part();
}

const struct fx_decode *Pmr171Ft8_Decodes(int *n, uint32_t *gen)
{
    *gen = list_gen;
    *n = 0;
    if (!eng_on() || !list_gen)
        return NULL;
    return eng_list(n);
}

struct arena *Pmr171Ft8_Arena(void) { return a_ok ? &A : NULL; }

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: channel mode on the radio. firmware/chanui decides; this file
 * does what it asks with UHSDR's own calls: a recall sets the RX and TX frequency (split
 * on the other VFO), the mode (UHSDR picks the mode's filter), both tones and the power;
 * TX still goes through the TX check and the filter and PA bound, as any TX does. The
 * channel number goes where UHSDR shows its band memory, the rest on the text line.
 * Scans: firmware/scan, stepped here every 10 ms; PTT stops one at once.
 */
#include "uhsdr_board.h"
#include "audio_driver.h"
#include "audio_management.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "ui_lcd_hy28.h"
#include "fm_subaudible_tone_table.h"
#include "pmr171_tune_glue.h"
#include "pmr171_chanui_glue.h"
#include "pmr171_vox_glue.h"
#include "keys.h"
#include "cat_proto.h"
#include "chanui.h"
#include "scan.h"
#include <string.h>

uint8_t pmr171_scan_slevel = PMR171_SCAN_SLEVEL_DEFAULT;
uint8_t pmr171_scan_range = 0, pmr171_scan_on_sig = 0, pmr171_scan_wait = 2, pmr171_scan_time = 5;
uint16_t pmr171_scan_from = 1, pmr171_scan_to = 1000, pmr171_scan_prio = 0;

static struct chanui cui;
static uint8_t cui_ready, cui_dirty, cui_label_shown;
static const char *cui_note;
static struct { uint32_t rx, other; uint8_t dmod, cw_lsb, split, gen, det, power; } saved;
static struct scan cui_scan;
static uint8_t sc_key, sc_mem;
static uint16_t sc_last = SCAN_NO_MEM;

#define QN 8u
static volatile uint8_t q_key[QN], q_head, q_tail;
static volatile int32_t q_turn;

static uint8_t mode_to_cat(uint8_t dmod)
{
    switch (dmod) {
    case DEMOD_LSB:  return CAT_M_LSB;
    case DEMOD_CW:   return ts.cw_lsb ? CAT_M_CWL : CAT_M_CWR;
    case DEMOD_AM: case DEMOD_SAM: return CAT_M_AM;
    case DEMOD_FM:   return CAT_M_NFM;
    case DEMOD_DIGI: return CAT_M_DIGI;
    default:         return CAT_M_USB;
    }
}

static void set_mode(uint8_t dmod, uint8_t cw_lsb)
{
    if (RadioManagement_IsApplicableDemodMode(dmod) && (dmod != ts.dmod_mode || cw_lsb != ts.cw_lsb)) {
        ts.cw_lsb = cw_lsb;
        RadioManagement_SetDemodMode(dmod);
    }
}

/* The record's modes are the stock CAT modes; WFM, packet and DMR have no UHSDR mode: FM. */
static void set_cat_mode(uint8_t m)
{
    switch (m) {
    case CAT_M_LSB:  set_mode(DEMOD_LSB, ts.cw_lsb); break;
    case CAT_M_USB:  set_mode(DEMOD_USB, ts.cw_lsb); break;
    case CAT_M_CWR:  set_mode(DEMOD_CW, 0); break;
    case CAT_M_CWL:  set_mode(DEMOD_CW, 1); break;
    case CAT_M_AM:   set_mode(DEMOD_AM, ts.cw_lsb); break;
    case CAT_M_DIGI: set_mode(DEMOD_DIGI, ts.cw_lsb); break;
    default:         set_mode(DEMOD_FM, ts.cw_lsb); break;
    }
}

static VfoReg *other_vfo(void) { return &vfo[is_vfo_b() ? VFO_A : VFO_B].band[ts.band->band_mode]; }

static void set_tones(uint32_t gen, uint32_t det)
{
    const uint32_t n = sizeof fm_subaudible_tone_table / sizeof fm_subaudible_tone_table[0];
    ts.fm_subaudible_tone_gen_select = gen < n ? gen : 0;
    ts.fm_subaudible_tone_det_select = det < n ? det : 0;
    AudioManagement_CalcSubaudibleGenFreq(fm_subaudible_tone_table[ts.fm_subaudible_tone_gen_select]);
    AudioManagement_CalcSubaudibleDetFreq(fm_subaudible_tone_table[ts.fm_subaudible_tone_det_select]);
}

static void set_split(uint32_t rx, uint32_t tx)
{
    const bool want = tx && tx != rx;
    if (want) other_vfo()->dial_value = tx;
    if (want != is_splitmode()) UiDriver_SetSplitMode(want);
}

static void recall(uint16_t idx)
{
    const chan_record_t *r = chan_get(idx);
    if (!chanui_in_use(idx)) return;
    set_cat_mode(r->rx_mode);
    df.tune_new = Pmr171BandPull_Recall(Pmr171Tune_Clamp(r->rx_hz)); /* applied by the main loop, as a CAT set; OUT-BAND-EN */
    set_split(r->rx_hz, r->tx_hz);
    set_tones(r->tx_ctcss, r->rx_ctcss);
    const uint8_t p = chanui_ext_power(idx);        /* 1 minimal .. 5 full; 0 keeps the VFO's */
    if (p) RadioManagement_SetPowerLevel(ts.band, (power_level_t)(CHANUI_POWERS - p));
    UiDriver_UpdateDisplayAfterParamChange();
    cui_dirty = 1;
}

static void save_vfo(void)
{
    saved.rx = df.tune_new;
    saved.split = is_splitmode();
    saved.other = other_vfo()->dial_value;
    saved.dmod = ts.dmod_mode;
    saved.cw_lsb = ts.cw_lsb;
    saved.gen = (uint8_t)ts.fm_subaudible_tone_gen_select;
    saved.det = (uint8_t)ts.fm_subaudible_tone_det_select;
    saved.power = ts.power_level;
    const struct chanui_vfo v = { saved.rx, saved.split ? saved.other : saved.rx, mode_to_cat(ts.dmod_mode),
                                  saved.gen, saved.det };
    chanui_set_vfo(&cui, &v);
}

static void restore_vfo(void)
{
    set_mode(saved.dmod, saved.cw_lsb);
    df.tune_new = saved.rx;
    set_split(saved.rx, saved.split ? saved.other : saved.rx);
    set_tones(saved.gen, saved.det);
    RadioManagement_SetPowerLevel(ts.band, (power_level_t)saved.power);
    UiDriver_UpdateDisplayAfterParamChange();
    cui_dirty = 1;
}

static void scan_begin(bool mem)
{
    struct scan_cfg c;
    scan_defaults(&c);
    c.resume = pmr171_scan_on_sig <= SCAN_RESUME_STOP ? pmr171_scan_on_sig : SCAN_RESUME_CARRIER;   /* SET's scan rows */
    c.hang_ms = 1000u * (pmr171_scan_wait ? pmr171_scan_wait : 2u);
    c.time_ms = 1000u * (pmr171_scan_time ? pmr171_scan_time : 5u);
    const uint32_t now = HAL_GetTick();
    int e;
    if (mem) {
        e = scan_start_memory(&cui_scan, &c, chanui_scan_mem, NULL, CHAN_COUNT, cui.cur, now);
    } else {
        const rfp_tune_limits_t l = Pmr171Tune_Limits();
        uint32_t lo = ts.band->tune, hi = ts.band->tune + ts.band->size;
        if (!ts.band->size) { lo = l.lo_hz; hi = l.hi_hz; }   /* outside the band table */
        e = scan_start_band(&cui_scan, &c, lo, hi, df.tuning_step ? df.tuning_step : 1000u, mode_to_cat(ts.dmod_mode),
                            df.tune_new, now);
    }
    if (e) { cui_note = mem ? "No channels to scan" : "No band to scan"; cui_dirty = 1; return; }
    sc_mem = mem;
    sc_key = cui.scan_dir < 0 ? SCAN_KEY_DOWN : SCAN_KEY_NONE;
    sc_last = SCAN_NO_MEM;
    chanui_scan_state(&cui, true, SCAN_STOP_NONE, SCAN_NO_MEM);
    cui_dirty = 1;
}

static void act(enum chanui_act a)
{
    switch (a) {
    case CUI_A_ENTER:     recall(cui.cur); break;
    case CUI_A_LEAVE:     restore_vfo(); break;
    case CUI_A_RECALL:    recall(cui.cur); break;
    case CUI_A_EMPTY:     cui_note = "No channels stored"; cui_dirty = 1; break;
    case CUI_A_SCAN_MEM:  scan_begin(true); break;
    case CUI_A_SCAN_BAND: scan_begin(false); break;
    case CUI_A_SCAN_UP:   sc_key = SCAN_KEY_UP; break;
    case CUI_A_SCAN_DOWN: sc_key = SCAN_KEY_DOWN; break;
    case CUI_A_SCAN_STOP: sc_key = SCAN_KEY_STOP; break;
    case CUI_A_REFUSED:   cui_note = "Not stored: the channel store refused it"; cui_dirty = 1; break;
    case CUI_A_DRAW:      cui_dirty = 1; break;
    default: break;
    }
}

void Pmr171ChanUi_KeyEvent(uint8_t kind, uint8_t code)
{
    uint8_t k = 0xFF;
    const bool lg = kind == KEYS_EV_LONG || kind == KEYS_EV_REPEAT;
    if (kind == KEYS_EV_NONE) return;
    switch (code) {
    case KEY_BAND:  if (lg) k = CUI_K_AF_LONG; break;   /* BAND held: channel mode (the owner) */
    case KEY_UP:    k = lg ? CUI_K_UP_LONG : CUI_K_UP; break;
    case KEY_DOWN:  k = lg ? CUI_K_DOWN_LONG : CUI_K_DOWN; break;
    case KEY_LEFT:  k = lg ? CUI_K_LEFT_LONG : CUI_K_LEFT; break;
    case KEY_RIGHT: k = lg ? CUI_K_RIGHT_LONG : CUI_K_RIGHT; break;
    case KEY_MENU:  k = lg ? CUI_K_MENU_LONG : CUI_K_MENU; break;
    default:        k = CUI_K_OTHER; break;   /* only while scanning (uk_route): stops it */
    }
    if (k == 0xFF || (uint8_t)(q_head + 1u - q_tail) > QN) return;
    q_key[q_head % QN] = k;
    q_head++;
}

void Pmr171ChanUi_Turn(int32_t detents) { q_turn += detents; }

int Pmr171ChanUi_OwnsKeys(void) { return cui_ready && chanui_owns_keys(&cui); }

int Pmr171ChanUi_Scanning(void) { return cui_ready && cui.scanning; }

static void draw(void)
{
    char lab[9], line[CHANUI_LINE + 1];
    int cur;
    const uint8_t c = chanui_text(&cui, lab, line, &cur);
    if (cui_note) { strncpy(line, cui_note, CHANUI_LINE); line[CHANUI_LINE] = 0; cur = -1; cui_note = NULL; }
    const uint16_t x = ts.Layout->TextMsgLine.x, y = ts.Layout->TextMsgLine.y;
    unsigned w = x < 320u ? (320u - x) / SMALL_FONT_WIDTH : 0;
    if (w > CHANUI_LINE) w = CHANUI_LINE;
    for (size_t i = strlen(line); i < w; i++) line[i] = ' ';   /* blank what an older line left */
    line[w] = 0;
    UiLcdHy28_PrintText(x, y, line, c == CUI_C_SCAN ? Yellow : White, Black, 0);
    if (cur >= 0 && (unsigned)cur < w) {
        const char ch[2] = { line[cur], 0 };
        UiLcdHy28_PrintText(x + cur * SMALL_FONT_WIDTH, y, ch, Black, White, 0);
    }
    if (lab[0]) {
        UiLcdHy28_PrintText(ts.Layout->MEMORYLABEL.x, ts.Layout->MEMORYLABEL.y, lab,
                            c == CUI_C_PICK ? Red : c == CUI_C_SCAN ? Yellow : Green, Black, 0);
        cui_label_shown = 1;
    } else if (cui_label_shown) {
        cui_label_shown = 0;
        UiDriver_UpdateDisplayAfterParamChange();        /* UHSDR's band memory label again */
    }
}

static void scan_tick(void)
{
    const bool fm = ts.dmod_mode == DEMOD_FM;
    const struct scan_in in = { HAL_GetTick(), chanui_carrier(fm, ads.fm_conf.squelched, sm.s_count, pmr171_scan_slevel),
                                ts.ptt_req || ts.txrx_mode == TRX_MODE_TX, sc_key };
    sc_key = SCAN_KEY_NONE;
    const struct scan_out o = scan_step(&cui_scan, &in);
    if (o.retune) {
        if (sc_mem) set_cat_mode(o.mode);
        df.tune_new = o.hz;
    }
    if (!o.active) {
        chanui_scan_state(&cui, false, o.stop, o.mem);
        if (sc_mem && o.mem != SCAN_NO_MEM && o.stop != SCAN_STOP_PTT) recall(o.mem);   /* tones, split, power too */
        cui_dirty = 1;
    } else if (o.mem != sc_last) {
        chanui_scan_state(&cui, true, SCAN_STOP_NONE, o.mem);
        sc_last = o.mem;
        cui_dirty = 1;
    }
}

void Pmr171ChanUi_Tick(void)
{
    if (!cui_ready) { chanui_init(&cui, CHAN_COUNT); cui_ready = 1; }
    if (cui.scanning) scan_tick();      /* first: PTT stops the scan in the tick it shows up */
    while (q_tail != q_head) {
        const uint8_t k = q_key[q_tail % QN];
        q_tail++;
        if (k == CUI_K_AF_LONG && cui.state == CUI_VFO && !cui.scanning) save_vfo();
        act(chanui_key(&cui, k));
    }
    const int32_t t = q_turn;
    if (t) { q_turn -= t; act(chanui_turn(&cui, (int)t)); }
    if (cui_dirty && ts.txrx_mode != TRX_MODE_TX && !ts.menu_mode) { cui_dirty = 0; draw(); }
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: our key map on the main screen (pmr171_uikeys_glue.h, firmware/uikeys). */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "radio_management.h"
#include "ui_spectrum.h"
#include "ui_configuration.h"
#include "pmr171_tune_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_meters_glue.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_uikeys_glue.h"
#include "pmr171_keys_glue.h"   /* pmr171_linkdiag, pmr171_knobdiag */
#include "pmr171_uiapps_glue.h"
#include "pmr171_fwupdate_glue.h"
#include "pmr171_uimodes_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_cwtext_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_modekey_glue.h"
#if defined(PMR171_CAT)
#include "pmr171_oproto_glue.h"
#endif
#include "pmr171_font.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_cat_glue.h"
#include "pmr171_menu_glue.h"
#include "uikeys.h"
#include "settings.h"
#include "txpolicy.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_fdv.h"
_Static_assert((int)UK_FDV_SUB == (int)PMR171_FDV_SUB && (int)UK_FDV_SQL == (int)PMR171_FDV_SQL && (int)UK_FDV_LVL == (int)PMR171_FDV_LVL, "FreeDV's panel rows");
#include "rxpanel.h"
#include "pmr171_nb.h"
#include "pmr171_chanui_glue.h"
#include "keys.h"
#include <stdio.h>
#include <string.h>

#define FONT_SMALL 4   /* 8x8, as the main view's */
#define FONT_BIG   1   /* 16x24, the big frequency's */

static uk_state_t st;
static bool ready, uhsdr_has, bar_shown;
static uint32_t last_tick;
static struct { uint8_t key, is_long; int8_t arg; uint8_t link; } q[8];   /* link: the press was a link's */
static bool uk_link;   /* is_long: 0 short, 1 long, 2 double */
static uint8_t qh, qt, last_act = 0xffu;   /* last_act: enc-step part 2, the act apply() gave */
static mv_key_t bar[4];

static void push(unsigned key, uint8_t is_long, int arg)
{
    uint8_t n = (uint8_t)((qh + 1u) & 7u);
    if (n == qt)
    {
        if (key == UK_ENC && !uk_link)
            pmr171_knobdiag.full++;   /* enc-step */
        return;   /* full: the key is dropped */
    }
    q[qh].key = (uint8_t)key;
    q[qh].is_long = is_long;
    q[qh].arg = (int8_t)(arg > 100 ? 100 : arg < -100 ? -100 : arg);
    q[qh].link = uk_link;
    qh = n;
}

void Pmr171UiKeys_FromLink(bool link)
{
    uk_link = link;
}

bool Pmr171UiKeys_Queued(void)
{
    return qt != qh;
}

static void limits(void)
{
    const rfp_tune_limits_t l = Pmr171Tune_Limits();
    st.lo = l.lo_hz;
    st.hi = l.hi_hz;
}

static void init_once(void)
{
    if (ready)
        return;
    uk_init(&st, 0, 0);
    limits();
    ready = true;
    last_tick = HAL_GetTick();
}

unsigned Pmr171UiKeys_Who(uint32_t stable)
{
    if (!ts.menu_mode)
        uhsdr_has = false;
    else if (stable == 0)
        uhsdr_has = true;    /* the key that opened the menu is up: UHSDR has the keys */
    return uhsdr_has ? UK_S_UHSDR : ts.menu_mode ? UK_S_OPENING : UK_S_MAIN;
}

void Pmr171UiKeys_Event(bool is_long, uint8_t code)
{
    if (ts.menu_mode && !uhsdr_has)
        return;   /* the key that opened UHSDR's menu: nothing more */
    int a = 0;
    const unsigned k = uk_key_of_code(code, &a);
    if (k < UK_KEYS)
        push(k, is_long ? 1u : 0u, a);
}

void Pmr171UiKeys_ChanKey(bool is_long, uint8_t code)
{
    int a = 0;
    const uk_entry_t *e = uk_map(UK_SCR_CHAN, uk_key_of_code(code, &a));
    switch (e ? (is_long ? e->l : e->s) : UK_A_NONE)
    {
    case UK_A_NEXT_MODE:   UiDriver_Pmr171Action(P171_UA_MODE); break;
    case UK_A_SIDEBAND:    UiDriver_Pmr171Action(P171_UA_SIDEBAND); break;
    case UK_A_NEXT_FILTER: UiDriver_Pmr171Action(P171_UA_FILTER); break;
    case UK_A_TONE_BURST:  UiDriver_Pmr171Action(P171_UA_BURST); break;
    default: break;
    }
}

bool Pmr171UiKeys_BwOpen(void) { return uk_bw_open(&st) != 0; }

void Pmr171UiKeys_Double(uint8_t code)
{
    if (ts.menu_mode)
        return;   /* never given there (Pmr171UiKeys_DoubleCodes) */
    int a = 0;
    const unsigned k = uk_key_of_code(code, &a);
    if (k < UK_KEYS)
        push(k, 2u, a);
}

uint32_t Pmr171UiKeys_DoubleCodes(void)
{
    if (!ready || ts.menu_mode || Pmr171UiApps_Up() || Pmr171UiModes_Up() || !Pmr171MainView_Active())
        return 0;   /* every key immediate there */
    st.asleep = ts.lcd_blanking_flag;
    return uk_double_codes(&st);
}

bool Pmr171UiKeys_TakeTurn(int32_t d)
{
    if (!ready || d == 0 || (ts.menu_mode && !uhsdr_has))
        return false;
    if (ts.menu_mode)
    {
        push(UK_TURN, false, (int)d);   /* UHSDR's menu: the knob moves between rows */
        return true;
    }
    push(UK_TURN, false, (int)d);   /* the key line shows; a typed frequency closes */
    return uk_turn_taken(&st, Pmr171UiApps_Up(), Pmr171UiApps_Linked(), Pmr171UiModes_TakesTurn());   /* a list or panel the knob moves or changes, never tunes; the linked view closes and the dial tunes (encoder-fix) */
}

bool Pmr171UiKeys_Covers(void) { return ready && (st.panel != UK_P_NONE || Pmr171UiApps_Up()); }
const char* Pmr171UiKeys_Message(void) { return ready ? st.msg : NULL; }
const char* Pmr171UiKeys_Notice(void) { return ready ? uk_notice(&st) : NULL; }   /* keys-ind */

const mv_key_t* Pmr171UiKeys_Bar(size_t* n)
{
    const uk_pair_t* p;
    size_t k = uk_bar(&st, &p);
    if (k > 4)
        k = 4;
    for (size_t i = 0; i < k; i++)
    {
        bar[i].key = p[i].key;
        bar[i].what = p[i].what;
    }
    *n = k;
    return bar;
}

uint32_t Pmr171UiKeys_MicRaw(void)
{
    if (ts.txrx_mode != TRX_MODE_RX)
        return 0;    /* ADC3 also reads the power detectors in TX: leave it to them */
    const uint16_t in7 = Pmr171Meters_Read(3, 7), in10 = Pmr171Meters_Read(3, 10);
    return keys_mic_raw(in7, in10);
}

static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }

static void tune_to(uint64_t hz)
{
    if (hz < st.lo) hz = st.lo;
    if (hz > st.hi) hz = st.hi;
    df.tune_new = (uint32_t)hz;
    UiDriver_FrequencyUpdateLOandDisplay(true);
}

uint8_t Pmr171UiKeys_BandMode(uint32_t hz)
{
    /* the band path's glue keeps variant A to itself: the any-A rows answer (all rows are, today) */
    switch (uk_band_mode(pmr171_rfpath_model, UK_BM_ANY, hz)) {
    case UK_BM_FM:  return DEMOD_FM;
    case UK_BM_AM:  return DEMOD_AM;
    case UK_BM_USB: return DEMOD_USB;
    default:        return DEMOD_LSB;
    }
}

/* dial-fix-3: the region's bands (bandInfo) the radio tunes, as edges for uk_band_file;
 * at[] gives each one's bandInfo index. */
static unsigned band_edges(uk_edge_t* e, uint8_t* at)
{
    unsigned n = 0;
    for (unsigned i = 0; i < MAX_BANDS; i++)
    {
        const BandInfo* x = bandInfo[i];
        if (RadioManagement_IsGenericBand(x) || x->band_mode >= MAX_BANDS
            || x->tune < st.lo || x->tune + x->size > st.hi)
            continue;
        e[n].lo = x->tune;
        e[n].hi = x->tune + x->size;
        at[n++] = (uint8_t)i;
    }
    return n;
}

/* dial-fix-3: the band a frequency files under: its own, else (general coverage) the nearest
 * of the region's bands by distance to an edge (radio-check-9: 14.360 MHz goes to 20 m) */
static const BandInfo* band_file(uint32_t hz)
{
    const BandInfo* b = RadioManagement_GetBand(hz);
    if (!RadioManagement_IsGenericBand(b))
        return b;
    uk_edge_t e[MAX_BANDS];
    uint8_t at[MAX_BANDS];
    const int k = uk_band_file(e, band_edges(e, at), hz);
    return k < 0 ? b : bandInfo[at[k]];
}

/* The band list or a typed frequency onto another band: UHSDR's band memory, as its band
 * keys use it (UiDriver_ChangeBand): the old band keeps the dial and mode heard there, the
 * new one loads its own dial and mode (a band the store holds nothing for has
 * Pmr171UiKeys_BandMode's), then the frequency asked for. Not during TX. dial-fix-3: a
 * frequency in general coverage files under the nearest band (band_file), which is then the
 * band moved to. A frequency jump (jump: STATE_SET, CAT 0x09, keypad entry) keeps the mode
 * in use (uk_move_modes), which the new band's memory takes at the next save; the band
 * list's pick brings the band memory's mode. Entering the air band from outside it gives
 * AM, as before. The knob does not come here: tuned out of a band, it keeps that band. */
static void band_to(uint64_t hz, bool jump)
{
    if (hz < st.lo) hz = st.lo;
    if (hz > st.hi) hz = st.hi;
    const BandInfo* nb = band_file((uint32_t)hz);
    const uint32_t was = df.tune_new;
    const uk_modes_t now = { ts.dmod_mode, ts.digital_mode };
    const bool lsb = ts.cw_lsb;
    const uint8_t cur = ts.band->band_mode;
    if (ts.txrx_mode != TRX_MODE_TX && nb->band_mode != cur)
    {
        const vfo_name_t v = get_active_vfo();
        if (cur < MAX_BANDS && !RadioManagement_IsGenericBand(ts.band) && ts.cat_band_index == 255)
        {
            vfo[v].band[cur].dial_value = df.tune_new;
            vfo[v].band[cur].decod_mode = ts.dmod_mode;
            vfo[v].band[cur].digital_mode = ts.digital_mode;
        }
        else
            ts.cat_band_index = 255;
        if (!RadioManagement_IsGenericBand(nb) && nb->band_mode < MAX_BANDS)
        {
            UiDriver_SelectBandMemory(v, nb->band_mode);
            const uk_modes_t want = uk_move_modes(jump, now, (uk_modes_t){ ts.dmod_mode, ts.digital_mode });
            if (want.mode != ts.dmod_mode || want.digital != ts.digital_mode || (jump && ts.cw_lsb != lsb))
            {
                ts.digital_mode = (uint8_t)want.digital;
                if (jump)
                    ts.cw_lsb = lsb;
                RadioManagement_SetDemodMode((uint8_t)want.mode);
            }
        }
    }
    if (ts.txrx_mode != TRX_MODE_TX && RadioManagement_IsGenericBand(RadioManagement_GetBand((uint32_t)hz))
        && Pmr171UiKeys_BandMode((uint32_t)hz) == DEMOD_AM && Pmr171UiKeys_BandMode(was) != DEMOD_AM)
        RadioManagement_SetDemodMode(DEMOD_AM);
    tune_to(hz);
}

/* dial-fix-3: the band list's pick: the band's memory (dial and mode) when its dial files
 * under the band (inside it, or general coverage nearest to it, uk_band_pick), else the
 * list's frequency with the memory's mode, as before. The band in use has its memory in the
 * live dial. In FT8 (FT4 too) the list's FT8 dial, as before. */
static void band_pick(uint32_t list_hz)
{
    uint32_t hz = list_hz;
    const BandInfo* nb = RadioManagement_GetBand(list_hz);
    if (st.mode_now != UK_MD_FT8 && !RadioManagement_IsGenericBand(nb) && nb->band_mode < MAX_BANDS)
    {
        uk_edge_t e[MAX_BANDS];
        uint8_t at[MAX_BANDS];
        const unsigned n = band_edges(e, at);
        for (unsigned k = 0; k < n; k++)
            if (bandInfo[at[k]] == nb)
                hz = uk_band_pick(e, n, k, nb == ts.band ? df.tune_new
                                  : vfo[get_active_vfo()].band[nb->band_mode].dial_value, list_hz, st.lo, st.hi);
    }
    band_to(hz, false);
}

static void tune_by(int64_t delta)
{
    const int64_t f = (int64_t)df.tune_new + delta;
    tune_to(f < 0 ? 0 : (uint64_t)f);
}

/* dial-fix: the link's STATE_SET as a typed frequency: the band memory moves with it (band_to),
 * so the saves go to the band tuned (radio-check-8 row 1: 14.360 MHz saved in 80 m's memory) */
void Pmr171UiKeys_TuneBand(uint32_t hz)
{
    if (!ready) { df.tune_new = hz; return; }   /* before the key line's start: as before */
    band_to(hz, true);
}

static void set_step(void)
{
    df.tuning_step = uk_steps[st.step];
    for (unsigned i = 0; i < T_STEP_MAX_STEPS; i++)
        if (tune_steps[i] == df.tuning_step)
            df.selected_idx = i;
    UiDriver_DisplayFreqStepSize();
    Pmr171MainView_StepMark();
}

/* SET's step row: the step only; the main view shows it when it is back. */
void Pmr171UiKeys_SetStep(unsigned i)
{
    if (i >= UK_STEPS)
        return;
    st.step = (uint8_t)i;
    df.tuning_step = uk_steps[i];
    for (unsigned j = 0; j < T_STEP_MAX_STEPS; j++)
        if (tune_steps[j] == df.tuning_step)
            df.selected_idx = j;
}

/* The typed frequency, in the big frequency's place. */
static void draw_entry(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL)
        return;
    char t[UK_ENTRY_MAX + 2];
    snprintf(t, sizeof t, "%s_", st.entry);
    /* bigFreq's entry: the digits in 28 px semibold amber, "kHz" 11 px dim on the same baseline;
     * drawn over in place, fills only where no text goes (a clear first flashes) */
    const uint8_t fb = P171_FONT_28B, fk = P171_FONT_14;
    const uint16_t bg = col(m->col->bg), fh = Pmr171Font_Height(fb), kh = Pmr171Font_Height(fk);
    const uint16_t kt = m->freq.y + Pmr171Font_Ascent(fb) - Pmr171Font_Ascent(fk), right = m->freq.x + m->freq.w;
    const uint16_t x = Pmr171Font_Print(m->freq.x, m->freq.y, t, col(m->col->amb), bg, fb);
    UiLcdHy28_DrawFullRect(x, m->freq.y, fh, 4, bg);
    const uint16_t ke = Pmr171Font_Print(x + 4, kt, "kHz", col(m->col->dim), bg, fk);
    UiLcdHy28_DrawFullRect(x + 4, m->freq.y, kt - m->freq.y, ke - x - 4, bg);
    UiLcdHy28_DrawFullRect(x + 4, kt + kh, m->freq.y + fh - kt - kh, ke - x - 4, bg);
    if (ke < right)
        UiLcdHy28_DrawFullRect(ke, m->freq.y, fh, right - ke, bg);
}

static int list_drawn = -1;   /* the row drawn as selected; -1 while no list or panel is drawn */

/* the cell top that puts a font's baseline at base rows into a band y0, h tall, the cell inside it */
static int band_top(int y0, int h, int base, uint8_t f)
{
    int top = y0 + base - Pmr171Font_Ascent(f);
    if (top + Pmr171Font_Height(f) > y0 + h)
        top = y0 + h - Pmr171Font_Height(f);
    return top < y0 ? y0 : top;
}

/* One row of the band list or a panel, drawn over in place: fills only where no text goes. */
static void pop_row(const mv_colours_t* c, int i, int x, int y, int w, int rh, const char* label, const char* t)
{
    const int yy = y + 18 + i * rh;
    const bool sel = i == st.row;
    const uint16_t bg = sel ? col(c->ambd) : col(c->panel);
    char nm[40];
    const uint8_t f = sel ? P171_FONT_14B : P171_FONT_14;   /* the mockup's 10 px, semibold on the chosen row */
    const int fh = Pmr171Font_Height(f), ty = band_top(yy, rh, rh - 4, f);
    const int cw = Pmr171Font_Width("0000000000000000", f) / 16 + 1, fx = x + w - 8 - Pmr171Font_Width(t, f);
    int n = cw > 0 ? (fx - (x + 8)) / cw : 0;
    if (n > 38) n = 38;
    if (n < 0) n = 0;
    snprintf(nm, sizeof nm, "%-*s", n, label);
    const int nx = x + 8 + Pmr171Font_Width(nm, f);
    if (ty > yy)
        UiLcdHy28_DrawFullRect(x + 2, yy, ty - yy, w - 4, bg);
    if (ty + fh < yy + rh)
        UiLcdHy28_DrawFullRect(x + 2, ty + fh, yy + rh - ty - fh, w - 4, bg);
    UiLcdHy28_DrawFullRect(x + 2, ty, fh, 6, bg);
    UiLcdHy28_DrawFullRect(x + w - 8, ty, fh, 6, bg);
    if (fx > nx)
        UiLcdHy28_DrawFullRect(nx, ty, fh, fx - nx, bg);
    Pmr171Font_Print(x + 8, ty, nm, col(c->fg), bg, f);
    Pmr171Font_Print(fx, ty, t, sel ? col(c->amb) : col(c->dim), bg, f);
}

static void mode_row(const mv_colours_t* c, int i, int x, int y, int w, int rh)
{
    char t[24];
    const unsigned m = uk_mode_list[i];   /* row i's mode: its bit and name */
    snprintf(t, sizeof t, "%s", m == st.mode_now ? "now" : "");
    pop_row(c, i, x, y, w, rh, uk_mode_name[m], t);
}

static void list_row(const mv_colours_t* c, int i, int x, int y, int w, int rh)
{
    if (st.panel == UK_P_MODES) { mode_row(c, i, x, y, w, rh); return; }
    const uk_band_t* b = &uk_bands[st.band[i]];
    char t[24];
    const bool now = df.tune_new >= b->lo && df.tune_new <= b->hi;
    const uint32_t hz = uk_band_hz(st.band[i], st.mode_now);   /* in FT8 the band's FT8 dial */
    snprintf(t, sizeof t, "%lu.%03lu%s", (unsigned long)(hz / 1000000u),
             (unsigned long)(hz / 1000u % 1000u), now ? "  now" : "");
    pop_row(c, i, x, y, w, rh, b->name, t);
}

/* drawPop's top for n rows rh tall */
static int pop_y(int n, int rh)
{
    const int y = 224 - (18 + n * rh + 4);   /* ends above the key bar at 224 */
    return y > 56 ? 56 : y < 18 ? 18 : y;
}

static void uncover_flush(void);
/* drawPop's frame and title bar */
static void pop_frame(const mv_colours_t* c, int n, int rh, const char* title, const char* right)
{
    const int h = 18 + n * rh + 4, x = 24, w = 272, y = pop_y(n, rh);
    uncover_flush();   /* linked-off-2: a staged uncover done first, under the panel */
    Pmr171MainView_Popup(true);   /* the main view's parts stop until uncover() */
    UiLcdHy28_DrawFullRect(x - 1, y - 1, h + 2, w + 2, col(c->amb));
    UiLcdHy28_DrawFullRect(x, y, h, w, col(c->panel));
    UiLcdHy28_DrawFullRect(x, y, 16, w, col(c->amb));
    Pmr171Font_Print(x + 6, band_top(y, 16, 12, P171_FONT_14B), title, col(c->bg), col(c->amb), P171_FONT_14B);   /* drawPop's title, baseline 12 */
    Pmr171Font_PrintRight(x + w - 6, band_top(y, 16, 12, P171_FONT_14), right, col(c->bg), col(c->amb), P171_FONT_14);
}

#define PANEL_RH 16   /* keys-ind-2: a panel row is the font's 16 px cell, as LIST_RH; 14 let six rows overlap */

/* One panel row; a value with nothing behind it in this image is marked with a star
 * (the Spectrum panel's rows drive UHSDR's own settings: no star). */
static void panel_row(const mv_colours_t* c, const uk_panel_t* p, int i, int y)
{
    char t[36];
    if (p->row[i].src == UK_SRC_MENU)
        Pmr171Menu_ModeText(p->row[i].ctl, t, sizeof t - 2);   /* UHSDR's own words (SV, the tone in Hz) */
    else
        uk_row_text(&p->row[i], st.val[st.panel][i], t, sizeof t - 2);
    if (st.panel == UK_P_DSP && p->row[i].src == UK_SRC_RX && p->row[i].ctl == RXP_NB)
    {   /* the NB's live pulse count beside its threshold */
        const size_t l = strlen(t);
        snprintf(t + l, sizeof t - 2 - l, "  %lu pulses", (unsigned long)pmr171_nb_pulses);
    }
    if (p->row[i].src == UK_SRC_NONE)
        strcat(t, " *");
    pop_row(c, i, 24, y, 272, PANEL_RH, p->row[i].label, t);
}

/* A panel, as the mockup's drawPop. Opened: the whole panel; then only the row whose
 * value changed (only >= 0) and the two rows a row move changes, each drawn over. */
static void draw_panel(int only)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    const uk_panel_t* p = uk_panel(st.panel);
    if (m == NULL || p == NULL)
        return;
    const int y = pop_y(p->nrows, PANEL_RH);
    if (list_drawn >= 0 && list_drawn < p->nrows)
    {
        if (only >= 0 && only < p->nrows)
            panel_row(m->col, p, only, y);
        if (list_drawn != st.row)
        {
            panel_row(m->col, p, list_drawn, y);
            panel_row(m->col, p, st.row, y);
        }
        list_drawn = st.row;
        return;
    }
    pop_frame(m->col, p->nrows, PANEL_RH, p->title, "MENU closes");
    for (int i = 0; i < p->nrows; i++)
        panel_row(m->col, p, i, y);
    list_drawn = st.row;
}

/* The Spectrum panel's settings in UHSDR, as its menu sets them. */
static int32_t spec_get(unsigned ctl)
{
    return ctl == UK_SPEC_SPAN ? sd.magnify : ctl == UK_SPEC_RANGE ? ts.spectrum_db_scale : ts.waterfall.speed;
}

static void spec_set(unsigned ctl, int32_t v)
{
    const int32_t u = uk_spec_to_uhsdr(ctl, v);
    if (ctl == UK_SPEC_SPAN && u >= MAGNIFY_MIN && u <= MAGNIFY_MAX && sd.magnify != (uint8_t)u)
    {
        sd.magnify = (uint8_t)u;
        UiDriver_SpectrumChangeLayoutParameters();
    }
    else if (ctl == UK_SPEC_RANGE && u >= DB_DIV_ADJUST_MIN && u <= DB_DIV_ADJUST_MAX && ts.spectrum_db_scale != (uint8_t)u)
    {
        ts.spectrum_db_scale = (uint8_t)u;
        UiDriver_SpectrumChangeLayoutParameters();
    }
    else if (ctl == UK_SPEC_WFSPEED && u > WATERFALL_SPEED_MIN && u <= WATERFALL_SPEED_MAX)
    {
        ts.waterfall.speed = (uint8_t)u;
    }
}

/* A panel opened: its bound rows read from UHSDR, kept in the row's range. */
/* dead-keys: a Settings row's value, by its config id (UK_SRC_SET) */
static int32_t set_get(unsigned ctl)
{
    const int row = st_find(uk_set_key(ctl));
    return row >= 0 ? Pmr171UiApps_RowGet((unsigned)row) : 0;
}

/* dead-keys: R/X's RIT into UHSDR (heard at once, as CAT's); XIT is read at the next key-up */
static void rx_apply(void)
{
    ts.rit_value = uk_rx_rit_steps(&st.rx);
    ts.dial_moved = 1;
}

static void panel_load(void)
{
    const uk_panel_t* p = uk_panel(st.panel);
    for (unsigned i = 0; p != NULL && i < p->nrows; i++)
    {
        const uk_row_t* r = &p->row[i];
        if (r->src == UK_SRC_RX || r->src == UK_SRC_CW)
        {
            const int32_t v = r->src == UK_SRC_RX ? Pmr171Cat_RxGet(r->ctl) : Pmr171Cat_CwGet(r->ctl);
            st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, v, 0);
        }
        else if (r->src == UK_SRC_SPEC)
        {
            st.val[st.panel][i] = (int16_t)uk_spec_from_uhsdr(r->ctl, spec_get(r->ctl));
        }
        else if (r->src == UK_SRC_MENU)
        {
            st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, Pmr171Menu_ModeGet(r->ctl), 0);
        }
        else if (r->src == UK_SRC_PWR)   /* pa-panel: the step in use (0, not in steps, shows as 1) */
        {
            st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, RadioManagement_PowerStepSet(), 0);
        }
        else if (r->src == UK_SRC_RXO)   /* dead-keys: the RIT or XIT offset */
        {
            st.val[st.panel][i] = r->ctl == UK_RXO_XIT ? uk_rx_hz(st.rx.xit) : uk_rx_hz(st.rx.rit);
        }
        else if (r->src == UK_SRC_SET)   /* dead-keys: the Settings row's value */
        {
            st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, set_get(r->ctl), 0);
        }
#ifdef USE_FREEDV
        else if (r->src == UK_SRC_FDV)
            st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, Pmr171Fdv_PanelGet(r->ctl), 0);
#endif
    }
}

/* A value changed: applied as CAT applies it; a row with nothing behind it is stored only. */
/* Returns true when other rows may have changed with it (the DSP states, NB on): redraw them all. */
static bool panel_set(unsigned i)
{
    const uk_panel_t* p = uk_panel(st.panel);
    if (p == NULL || i >= p->nrows)
        return false;
    const uk_row_t* r = &p->row[i];
    if (r->src == UK_SRC_RX)
        Pmr171Cat_RxSet(r->ctl, st.val[st.panel][i]);
    else if (r->src == UK_SRC_CW)
        Pmr171Cat_CwSet(r->ctl, st.val[st.panel][i]);
    else if (r->src == UK_SRC_SPEC)
        spec_set(r->ctl, st.val[st.panel][i]);
    else if (r->src == UK_SRC_PWR)
    {   /* pa-panel: the link's STATE_SET setter, then what the radio took */
        (void)RadioManagement_SetPowerStep((uint8_t)st.val[st.panel][i]);
        st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, RadioManagement_PowerStepSet(), 0);
    }
    else if (r->src == UK_SRC_RXO)
    {   /* dead-keys: the offset, to 20 Hz; RIT heard at once, XIT at the next key-up (every TX check sees it) */
        const int16_t hz = uk_rx_hz(st.val[st.panel][i]);
        if (r->ctl == UK_RXO_XIT)
            st.rx.xit = hz;
        else
            st.rx.rit = hz;
        st.val[st.panel][i] = hz;
        rx_apply();
    }
    else if (r->src == UK_SRC_SET)
    {   /* dead-keys: set as the link sets a Settings row (a TX row is refused while TX is on), then what it took */
        const int row = st_find(uk_set_key(r->ctl));
        if (row >= 0)
            (void)Pmr171UiApps_RowSetLink((unsigned)row, st.val[st.panel][i]);
        st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, set_get(r->ctl), 0);
    }
#ifdef USE_FREEDV
    else if (r->src == UK_SRC_FDV)
        Pmr171Fdv_PanelSet(r->ctl, st.val[st.panel][i]);
#endif
    else if (r->src == UK_SRC_MENU)
    {
        Pmr171Menu_ModeSet(r->ctl, st.val[st.panel][i]);
        st.val[st.panel][i] = (int16_t)uk_row_step(&st, st.panel, i, Pmr171Menu_ModeGet(r->ctl), 0);   /* what UHSDR took */
        if (r->ctl == UK_MENU_NB_ON || r->ctl >= UK_MENU_ANOTCH)
        {
            panel_load();
            return true;
        }
    }
    return false;
}

/* The band list or the Modes list, as the mockup's drawPop for a list. At most
 * LIST_VIS rows show, from y 56 (below the frequency) to the key bar at 224: a longer
 * list scrolls a row at a time. Opened: the whole list; a row move: the two rows that
 * changed, each cleared, upper first; a scroll or a jump: every row, over a cleared area. A row
 * is the font's 16 px cell, so no fill or print reaches into the next row. */
#define LIST_RH  16   /* the font's 16 px cell: each row's fill and print stay inside it */
#define LIST_VIS ((224 - 56 - 22) / LIST_RH)
static int list_top;   /* the first row shown */

static void draw_list(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL)
        return;
    const mv_colours_t* c = m->col;
    const bool modes = st.panel == UK_P_MODES;
    const int n = modes ? (int)UK_MODES : st.nb;
    const int v = n < LIST_VIS ? n : LIST_VIS;
    const int rh = LIST_RH, x = 24, w = 272, y = pop_y(v, rh);
    const int top0 = list_drawn >= 0 && list_drawn < n ? list_top : 0;
    int top = top0;
    if (st.row < top) top = st.row;
    if (st.row >= top + v) top = st.row - v + 1;
    if (top > n - v) top = n - v;
    if (top < 0) top = 0;
    list_top = top;
    const int yb = y - top * rh;   /* row i at yb + 18 + i * rh */
    if (list_drawn >= 0 && list_drawn < n)
    {
        if (list_drawn == st.row)
            return;
        const int lo = list_drawn < st.row ? list_drawn : st.row, hi = list_drawn ^ st.row ^ lo;
        if (top == top0 && hi - lo == 1)
        {
            /* each of the two cleared first: its text changes weight, so is not drawn over in place */
            const int fh = rh;
            UiLcdHy28_DrawFullRect(x + 2, yb + 18 + lo * rh, fh, w - 4, col(lo == st.row ? c->ambd : c->panel));
            list_row(c, lo, x, yb, w, rh);
            UiLcdHy28_DrawFullRect(x + 2, yb + 18 + hi * rh, fh, w - 4, col(hi == st.row ? c->ambd : c->panel));
            list_row(c, hi, x, yb, w, rh);
            list_drawn = st.row;
            return;
        }
        UiLcdHy28_DrawFullRect(x + 2, y + 18, v * rh + 3, w - 4, col(c->panel));
    }
    else if (modes) pop_frame(c, v, rh, "Modes", "");
    else pop_frame(c, v, rh, "Band", "MENU tunes there");
    for (int i = top; i < top + v; i++)
        list_row(c, i, x, yb, w, rh);
    list_drawn = st.row;
}

/* The DSP panel's NB pulse count: its row redrawn at most once a second while the count moves. */
static void nb_count_poll(void)
{
    static uint32_t shown, at;
    const uk_panel_t* p = uk_panel(st.panel);
    if (st.panel != UK_P_DSP || p == NULL || list_drawn < 0 || ts.menu_mode || HAL_GetTick() - at < 1000u)
        return;
    const uint32_t n = pmr171_nb_pulses;
    if (n == shown)
        return;
    for (int i = 0; i < p->nrows; i++)
        if (p->row[i].src == UK_SRC_RX && p->row[i].ctl == RXP_NB)
            draw_panel(i);
    shown = n;
    at = HAL_GetTick();
}

/* pa-panel: the Power panel follows a step set elsewhere (the app, CAT) while it is open. */
static void pwr_poll(void)
{
    const uk_panel_t* p = uk_panel(st.panel);
    if (st.panel != UK_P_PA || p == NULL || list_drawn < 0 || ts.menu_mode)
        return;
    for (int i = 0; i < p->nrows; i++)
    {
        if (p->row[i].src != UK_SRC_PWR)
            continue;
        const int16_t v = (int16_t)uk_row_step(&st, st.panel, (unsigned)i, RadioManagement_PowerStepSet(), 0);
        if (v != st.val[st.panel][i])
        {
            st.val[st.panel][i] = v;
            draw_panel(i);
        }
    }
}

/* SET's CW keyer row: a quick panel over the home screen, as right on CW in the Modes list. */
void Pmr171UiKeys_OpenPanel(unsigned panel)
{
    init_once();
    uk_panel_open(&st, panel);
    if (st.panel != panel)
        return;
    UiDriver_LcdBlankingStartTimer();
    list_drawn = -1;
    panel_load();
    draw_panel(-1);
    Pmr171MainView_SetKeyBar(true);
    bar_shown = true;
}

/* linked-off-2: the main view put back a part a main-loop pass (uk_uncover_step), each part timed */
static uk_uncover_t uc;      /* part UK_UC_NONE: nothing staged */
static uint16_t uc_x, uc_w;  /* its clear's columns */

static void uncover_part(void)
{
    int y = 0, h = 0;
    const uint32_t t0 = HAL_GetTick();
    const int was = uc.part;
    const int p = uk_uncover_step(&uc, (int)UiLcdHy28_BandRows(), 240, Pmr171MainView_Covers(), ts.menu_mode ? 1 : 0, &y, &h);
    switch (p)
    {
    case UK_UC_CLEAR: UiLcdHy28_DrawFullRect(uc_x, (uint16_t)y, (uint16_t)h, uc_w, Black); break;
    case UK_UC_FRAME: Pmr171MainView_Popup(false); Pmr171MainView_DrawFramePart(0); break;   /* linked-off-3: DrawFrame in two parts, */
    case UK_UC_SCALE: Pmr171MainView_DrawFramePart(1); break;                               /* the scale once, as a normal start draws it */
    case UK_UC_REFRESH: Pmr171MainView_Refresh(); break;                                    /* (DrawFrame's own Refresh is this one) */
    case UK_UC_FREQ: UiDriver_FrequencyUpdateLOandDisplay(true); break;
    case UK_UC_SPEC_START: uk_uncover_rows(&uc, (int)UiSpectrum_InitStart()); break;      /* UiSpectrum_Init in three parts */
    case UK_UC_SPEC_FILL: Pmr171Scope_ClearRows((uint16_t)y, (uint16_t)h); break;
    case UK_UC_SPECTRUM: Pmr171Scope_ClearEnd(); UiSpectrum_InitEnd(); break;
    default: break;
    }
#if defined(PMR171_CAT)
    const uint32_t d = HAL_GetTick() - t0;
    volatile pmr171_linkdiag_t* g = &pmr171_linkdiag;
    if (p != UK_UC_NONE && d > g->uc_max_ms) { g->uc_max_ms = d; }
    switch (p)
    {
    case UK_UC_CLEAR: if (y == 0) { g->uc_clear_ms = 0; } g->uc_clear_ms += d; break;
    case UK_UC_FRAME: g->uc_frame_ms = d; break;
    case UK_UC_SCALE: g->uc_scale_ms = d; break;
    case UK_UC_REFRESH: g->uc_refresh_ms = d; break;
    case UK_UC_SPEC_START: g->uc_start_ms = d; break;
    case UK_UC_SPEC_FILL: if (y == 0) { g->uc_fill_ms = 0; } if (d > g->uc_fill_ms) { g->uc_fill_ms = d; } break;
    case UK_UC_FREQ: g->uc_freq_ms = d; break;
    case UK_UC_SPECTRUM: g->uc_spec_ms = d; g->uc_done++; break;
    default:
        if (was != UK_UC_NONE && uc.part == UK_UC_NONE) { g->uc_cancels++; }
        else if (was != UK_UC_NONE) { g->uc_menu++; }
        break;
    }
#else
    (void)t0; (void)was;
#endif
}

static void uncover_from(int clear, uint16_t x, uint16_t w)
{
    list_drawn = -1;
    if (clear) { Pmr171MainView_Hide(true); }   /* nothing of the main view draws under its clear */
    uc_x = x;
    uc_w = w;
    uk_uncover_start(&uc, clear, Pmr171MainView_Covers());
}

static void uncover(void) { uncover_from(0, 0, 0); }

/* A panel opening over the main view mid-way: the rest at once, so the panel sits on the main view whole */
static void uncover_flush(void)
{
    if (uc.part == UK_UC_NONE)
        return;
#if defined(PMR171_CAT)
    pmr171_linkdiag.uc_flushes++;
#endif
    for (int i = 0; i < 600 && uc.part != UK_UC_NONE; i++)   /* 240 one-row bands twice (the clear, the spectrum's rows) and the parts at most; UHSDR's menu up holds it */
        uncover_part();
}

void Pmr171UiKeys_Uncover(void) { uncover(); }
void Pmr171UiKeys_UncoverClear(uint16_t x, uint16_t w) { uncover_from(1, x, w); }
int Pmr171UiKeys_Uncovering(void) { return uc.part != UK_UC_NONE; }   /* int: ui_spectrum.c declares it so */


#ifndef PMR171_RX_ONLY
/* DOT held: UHSDR's tune carrier at the tune power, keyed through RadioManagement_Tune and
 * the TX switch, so the TX policy (TX range, TX lock, the calibration) and every protection
 * apply as for PTT. Any key or a PTT press ends it, and its own 30 s limit (carrier_watch). */
static uk_carrier_t car;   /* the carrier the DOT hold started */
static const char *carrier(void)
{
    if (Pmr171Tuner_Busy())
        return "No carrier while the tuner tunes";
    const sws_t *w = Pmr171SwrSweep_State();
    if (w && sws_running(w))
        return "No carrier during an SWR sweep";
    if (ts.tune)
    {
        ts.tune = RadioManagement_Tune(false);
        return "Carrier off";
    }
    if (ts.txrx_mode == TRX_MODE_TX)
        return "No carrier while sending";
    const txp_result_t r = Pmr171TxPolicy_Check(txp_tx_hz(df.tune_new, uk_rx_xit_hz(&st.rx)), ts.dmod_mode);   /* dead-keys: with XIT */
    if (r == TXP_REFUSED_NO_CALIB)
        return UK_MSG_NO_CAL;
    if (r != TXP_OK)
        return txp_reason(r);
    ts.tune = RadioManagement_Tune(true);
    if (ts.tune && ts.txrx_mode != TRX_MODE_TX)
    {
        ts.tune = RadioManagement_Tune(false);   /* the TX switch refused: nothing left half on */
        return "Carrier refused";
    }
    if (ts.tune)
        uk_carrier_start(&car, Pmr171Ptt_Presses());
    return ts.tune ? "Carrier on: any key or PTT stops it" : "Carrier refused";
}

/* The DOT hold's carrier ends at any key (taken as the stop), a PTT press or 30 s; the panel's
 * FT8 run at any key. True when it ended one. */
static bool tx_watch(uint32_t dt, bool key)
{
    const int why = uk_carrier_tick(&car, dt, Pmr171Ptt_Presses(), key, ts.tune != 0);
    if (why != UK_CAR_KEEP && why != UK_CAR_GONE)
    {
        ts.tune = RadioManagement_Tune(false);
        if (why == UK_CAR_PTT)
            ts.ptt_req = false;   /* the press was the stop: no key-up after it */
        st.msg = why == UK_CAR_TIME ? "Carrier off: 30 s limit" : "Carrier off";
        return true;
    }
    if (key && Pmr171Ft8_PanelStop())
    {
        st.msg = "FT8 send stopped";
        return true;
    }
    return false;
}
#endif

/* Any key, on any route, ends a carrier or a panel FT8 run before it does anything else (merge-review 1:
 * a BAND hold went straight to channel mode, stopped nothing, and every key after it went there too).
 * Called from the key scan, in the main loop as Poll is. True when the key was the stop. */
bool Pmr171UiKeys_TxStop(void)
{
#ifndef PMR171_RX_ONLY
    return tx_watch(0u, true);
#else
    return false;
#endif
}

static void apply(unsigned key, uint8_t kind, int arg)
{
    st.asleep = ts.lcd_blanking_flag;
    st.hz_now = df.tune_new;
    const int si = uk_step_index(df.tuning_step);
    if (si >= 0)
        st.step = (uint8_t)si;
    limits();
    st.mode_now = (uint8_t)Pmr171ModeKey_Now();
    const uk_out_t o = kind == 2u ? uk_double(&st, key, arg) : uk_press(&st, key, kind == 1u, arg);
    last_act = (uint8_t)o.act;
    UiDriver_LcdBlankingStartTimer();
    if (uk_covered(&st) && Pmr171UiModes_Up())
        Pmr171UiModes_Cover();   /* a mode's screen closes (and uncovers) before the list or panel draws, not after: nothing of the list under its clear */
    else if (o.closed == 1 || o.closed == 3)
        uncover();
    else if (o.closed == 2)
        UiDriver_FrequencyUpdateLOandDisplay(true);
#ifdef PMR171_RX_ONLY
    if (o.tx)
        return;   /* nothing sends in the receive-only image: the key line says so */
#endif
    switch (o.act)
    {
    case UK_A_TUNE:   /* ◀ ▶: one step, as the stock; the knob tunes through UHSDR's own dial path */
        if (key == UK_LR) tune_by((int64_t)o.arg * (int64_t)uk_steps[st.step]);
        break;
    case UK_A_NONE: case UK_A_WAKE: case UK_A_CLOSE:
    case UK_A_ENTRY_CANCEL: case UK_A_BAD_FREQ:
        break;   /* the knob tunes through UHSDR's own dial path */
    case UK_A_TUNE10:   tune_by((int64_t)o.arg * 10 * (int64_t)uk_steps[st.step]); break;
    case UK_A_TUNE100:  tune_by((int64_t)o.arg * 100 * (int64_t)uk_steps[st.step]); break;
    case UK_A_NEXT_STEP: set_step(); break;
    case UK_A_ENTRY: case UK_A_ENTRY_EDIT: draw_entry(); break;
    case UK_A_SET_FREQ: band_to(o.hz, true); break;
    case UK_A_SET_BAND:   /* in FT8 o.hz is the band's FT8 dial, and FT8 stays over the new band's memory */
        band_pick(o.hz);
        if (st.mode_now == UK_MD_FT8 && Pmr171ModeKey_Now() != UK_MD_FT8)
            (void)Pmr171ModeKey_Set(UK_MD_FT8);
        break;
    case UK_A_LIST_ROW: draw_list(); break;
    case UK_A_PANEL_ROW: draw_panel(-1); break;
    case UK_A_PANEL_SET: draw_panel(panel_set((unsigned)o.arg) ? -1 : (int)o.arg); break;
    case UK_A_NR:          /* NR key: NR on or off, the auto notch kept (none in FM) */
        Pmr171Menu_ModeSet(UK_MENU_NR, !Pmr171Menu_ModeGet(UK_MENU_NR));
        st.msg = Pmr171Menu_ModeGet(UK_MENU_NR) ? "NR on" : "NR off";
        break;
    case UK_A_NR_OFF:      /* long DSP: NR and the notches off */
        Pmr171Menu_ModeSet(UK_MENU_DSP_MODE, 0);   /* DSP_SWITCH_OFF */
        st.msg = "DSP off";
        break;
    case UK_A_PANEL:
        if (st.panel == UK_P_BAND || st.panel == UK_P_MODES) { list_drawn = -1; draw_list(); }   /* opened: the whole list */
        else if (uk_panel(st.panel)) { list_drawn = -1; panel_load(); draw_panel(-1); }
        else st.msg = "That panel comes in a later image";
        break;
    case UK_A_APPS:        Pmr171UiApps_Open(); break;   /* the apps grid (pmr171_uiapps_glue.c) */
    case UK_A_MODE_LIST:   list_drawn = -1; draw_list(); break;   /* MODE: the Modes list */
    case UK_A_SET_MODE:    /* the mode list's pick, set up as a press's */
    {
        const int r = Pmr171ModeKey_Set((unsigned)o.arg);
        if (!r) st.msg = "No mode change while sending";
        else if (r == 2) { st.msg = UK_MSG_NODIAL; Pmr171UiModes_Note(UK_MSG_NODIAL); }   /* decoders-mode: stays put, says so; owner-asks: on the mode's screen too */
    }
        break;
    case UK_A_NEXT_FILTER: UiDriver_Pmr171Action(P171_UA_FILTER); break;
    case UK_A_BW_STEP:     UiDriver_Pmr171FilterTurn(o.arg); break;   /* bw-cycle part 2: the knob on the open width */
    case UK_A_BW_OPEN:     case UK_A_BW_CLOSE: break;                 /* the strip draws the width in the amber while open */
    case UK_A_SWAP_AB:     UiDriver_Pmr171Action(P171_UA_SWAP); break;
    case UK_A_COPY_AB:     UiDriver_Pmr171Action(P171_UA_COPY); break;
    case UK_A_VFO_MEM:     UiDriver_Pmr171Action(P171_UA_VFOMEM); break;
    case UK_A_DISPLAY:     UiDriver_Pmr171Action(P171_UA_DISPLAY); break;
    case UK_A_METER:       Pmr171MainView_NextMeter(); break;
    case UK_A_TUNER:       st.msg = Pmr171Tuner_Key(0); break;   /* TUNE: the tuner on or off, or stops a tune */
    case UK_A_TUNE_TX:     st.msg = Pmr171Tuner_Key(1); break;   /* long TUNE: a tune (the stock's), or stops one */
#ifndef PMR171_RX_ONLY
    case UK_A_CARRIER:     st.msg = carrier(); break;   /* long DOT: the carrier on, or off */
    case UK_A_AUTOCALL:    /* long 1-4 (the stock's): A-CALL's slot through A-CALL's own start, its TX check and its reasons */
        if (o.arg >= 1 && o.arg <= 4)
            Pmr171UiApps_AcallSlot((unsigned)(o.arg - 1));
        break;
    case UK_A_RIT:         /* R/X (the stock's): RIT, XIT, off; R/X held sets the offsets; the strip shows it */
        rx_apply();
        st.msg = o.arg == UK_RX_RIT ? "RIT on: hold R/X to set it" : o.arg == UK_RX_XIT ? "XIT on: TX moves, hold R/X to set it" : "RIT and XIT off";
        Pmr171MainView_Refresh();
        break;
    case UK_A_SPLIT:       /* SPLIT (the stock's): split on or off through CAT's setter: TX on the other VFO */
        if (ts.txrx_mode == TRX_MODE_TX)
        {
            st.msg = "Not while sending";
            break;
        }
        Pmr171Cat_SetSplit(!is_splitmode());
        st.msg = is_splitmode() ? "Split on: TX on the other VFO" : "Split off";
        Pmr171MainView_Refresh();
        break;
    case UK_A_TX_LOCK:   /* keys-ind: PA held, the TX lock row set as the link sets it, so Settings and the app agree */
    {
        const int r = Pmr171UiApps_RowSetLink(ST_R_TXLOCK, o.arg ? 1 : 0);
        st.tx_off = Pmr171UiApps_RowGet(ST_R_TXLOCK) != 0;
        st.msg = r == 7 ? "Not while sending" : r != 0 ? "TX lock not changed" : st.tx_off ? "TX off" : "TX on";
        break;
    }
    case UK_A_DMR:         st.msg = "DMR settings: no DMR app yet"; break;   /* the stock's: DMR settings, with the module */
#endif
    case UK_A_SCAN:        Pmr171ChanUi_KeyEvent(KEYS_EV_LONG, o.arg > 0 ? KEY_RIGHT : KEY_LEFT); break;   /* the scan engine (chanui) */
    case UK_A_MUTE:
        /* keys-ind: mute is volume 0; unmute to the last volume above 0 (uk_unmute_vol), kept by uk_vol_seen */
        uk_vol_seen(&st, Pmr171Cat_RxGet(RXP_SVOL));
        Pmr171Cat_RxSet(RXP_SVOL, o.arg ? 0 : uk_unmute_vol(&st));
        uk_vol_seen(&st, Pmr171Cat_RxGet(RXP_SVOL));
        st.msg = st.muted ? "Muted" : "Unmuted";
        break;
    default:               st.msg = "Not in this image yet"; break;
    }
}

void Pmr171UiKeys_Poll(void)
{
    init_once();
    if (uc.part != UK_UC_NONE)
        uncover_part();   /* linked-off-2: one part of a staged uncover a pass, the keys after it */
    uk_vol_seen(&st, Pmr171Cat_RxGet(RXP_SVOL));   /* keys-ind: volume 0 is mute, whatever set it (AF panel, CAT, the app) */
#ifndef PMR171_RX_ONLY
    st.tx_off = Pmr171UiApps_RowGet(ST_R_TXLOCK) != 0;   /* keys-ind: the notice follows the TX lock row, whoever set it */
#endif
    const uint32_t now = HAL_GetTick();
    const uint32_t dt = now - last_tick;
    uk_tick(&st, dt);
    last_tick = now;
#ifndef PMR171_RX_ONLY
    bool pressed = tx_watch(dt, false);
#else
    bool pressed = false;
#endif
    while (qt != qh)
    {
        const unsigned k = q[qt].key;
        const uint8_t kind = q[qt].is_long;
        const bool l = kind == 1u;
        const int a = q[qt].arg;
        const bool from_link = q[qt].link != 0;
        qt = (uint8_t)((qt + 1u) & 7u);
#ifndef PMR171_RX_ONLY
        if (tx_watch(0u, true))
        {
            pressed = true;
            if (k == UK_ENC && !from_link)
                pmr171_knobdiag.stop++;   /* enc-step */
            continue;   /* the key was the stop */
        }
#endif
        if (k == UK_ENC && !from_link)
            pmr171_knobdiag.acted++;   /* enc-step: a screen has it from here */
        if (from_link && Pmr171Update_Up())
            continue;   /* a link's key queued before the update's question came up: dropped */
        if (Pmr171Update_Key(k, l, a))
            continue;   /* the firmware update's confirm takes every key: its own restarts, any other cancels */
#if defined(PMR171_CAT)
        if (k == UK_LR && !l && Pmr171Oproto_Asking() && Pmr171Oproto_PanelKey(a > 0))
            continue;   /* a link's or the mic's prompt is up: the radio's short RIGHT or LEFT answers it before any screen takes the key */
#endif
        if (Pmr171UiModes_Up() && !Pmr171UiApps_Up() && !uk_covered(&st) && !Pmr171UiModes_Key(k, l, a))
            continue;   /* the text or FT8 screen's own key (pmr171_uimodes_glue.c); else its main-screen job */
        if (Pmr171UiApps_Up())
        {
            if (!Pmr171UiApps_Key(k, l, a))
                continue;   /* the apps screens' own key; else the linked view closed and the key goes on */
        }
#if defined(PMR171_CAT)
        else if (k == UK_LR && !l && Pmr171Oproto_PanelKey(a > 0))
            continue;   /* a link's accept, refusal or take-back: the link code checks the press */
#endif
        last_act = 0xffu;
        apply(k, kind, a);
        if (k == UK_ENC && !from_link)   /* enc-step part 2: what the press did and the step it left */
        {
            pmr171_knobdiag.stepped += last_act == (uint8_t)UK_A_NEXT_STEP;
            pmr171_knobdiag.woke += last_act == (uint8_t)UK_A_WAKE;
            pmr171_knobdiag.last_act = last_act;
            pmr171_knobdiag.step_hz = df.tuning_step;
        }
        if (uk_covered(&st))
            Pmr171UiModes_Cover();   /* the list or panel the key opened shows over a mode's screen, and takes its keys */
        pressed = true;
    }
    st.bar_always = pmr171_key_labels;
    nb_count_poll();
    pwr_poll();
    Pmr171UiApps_Poll(!ts.menu_mode && st.panel == UK_P_NONE && !st.entry_on && Pmr171MainView_Active());
    Pmr171UiModes_Poll(!ts.menu_mode && st.panel == UK_P_NONE && !st.entry_on && Pmr171MainView_Active() && !Pmr171UiApps_Up());
    if (Pmr171UiModes_Up())
        return;   /* its own key line */
    if (ts.menu_mode || !Pmr171MainView_Active() || Pmr171UiApps_Up())
        return;
    const bool on = uk_bar_on(&st);
    if (pressed || on != bar_shown)
    {
        bar_shown = on;
        Pmr171MainView_SetKeyBar(on);
    }
}

/* dead-keys: R/X's XIT for the key-up (RadioManagement_SwitchTxRx), 0 unless XIT is picked */
int32_t Pmr171UiKeys_XitHz(void)
{
    return ready ? uk_rx_xit_hz(&st.rx) : 0;
}

/* dead-keys: the strip's RIT or XIT and its offset, "" when off */
void Pmr171UiKeys_RxText(char* buf, size_t n)
{
    if (ready)
        uk_rx_text(&st.rx, buf, n);
    else if (n)
        buf[0] = 0;
}

/* dead-keys: CAT's RIT (UHSDR's 20 Hz steps): R/X's RIT offset, RIT picked while nonzero as before */
/* cat-fill: CAT 0x2A's XIT, as R/X held sets it: read at the next key-up, where every TX check sees it */
void Pmr171UiKeys_SetXit(int16_t steps)
{
    init_once();
    st.rx.xit = uk_rx_hz((int32_t)steps * UK_RX_STEP_HZ);
    if (steps != 0)
        st.rx.sel = UK_RX_XIT;
    else if (st.rx.sel == UK_RX_XIT)
        st.rx.sel = UK_RX_OFF;
    rx_apply();
}

void Pmr171UiKeys_SetRit(int16_t steps)
{
    init_once();
    st.rx.rit = uk_rx_hz((int32_t)steps * UK_RX_STEP_HZ);
    if (steps != 0)
        st.rx.sel = UK_RX_RIT;
    else if (st.rx.sel == UK_RX_RIT)
        st.rx.sel = UK_RX_OFF;
    rx_apply();
}

/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "ui_lcd_layouts.h"
#include "ui_spectrum.h"
#include "radio_management.h"
#include "audio_driver.h"
#include "pmr171_power_glue.h"   /* pmr171_diag */
#include "audio_filter.h"
#include "audio_agc.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_mainview_glue.h"
#include "settings.h"             /* st_clock_text (small-fixes) */
#include "pmr171_uiapps_glue.h"   /* the zone, daylight and seconds rows */
#include "pmr171_font.h"
#include "pmr171_uikeys_glue.h"
#include "pmr171_tuner_glue.h"   /* the strip's T */
#include "pmr171_crypt_glue.h"   /* the lock and the last receive in the strip */
#include "pmr171_hop_glue.h"     /* the hop mark */
#include "pmr171_oproto_glue.h"  /* who holds control (usb-control) */
#pragma weak Pmr171UiKeys_Message   /* panelsim builds the main view without the key map */
#pragma weak Pmr171UiKeys_Notice
#pragma weak Pmr171UiKeys_Bar
#include <stdio.h>
#include <string.h>

#define MV_FONT_SMALL 4   /* 8x8: the mockup's 8 and 9 px text */
#define MV_CW         (Pmr171Font_Width("0", MV_F_VFO))   /* the 14 px advance (was 8, the 8x8 font) */
#define MV_F_STRIP    P171_FONT_14    /* the strip and the key line words: 11 px (the mockup's 9 before fonts-2) */
#define MV_F_KEY      P171_FONT_14B   /* the key line keys: 11 px semibold */
#define MV_F_SCALE    P171_FONT_14    /* the S-meter scale (13 before layouts-3) */
#define MV_F_TOPS     P171_FONT_16    /* the top panel's strip (layouts-3: a step up from 14) */
#define MV_F_ALERT    P171_FONT_16    /* the alert over the spectrum's top grid */
#define MV_F_FREQ     P171_FONT_28B   /* bigFreq: 28 px semibold */
#define MV_F_VFO      P171_FONT_16    /* vfoLine (14 before layouts-3), semibold in split and on the right */
#define MV_F_VFOB     P171_FONT_16B

uint8_t pmr171_mainview_variant_a;
static LcdLayout layout;
/* The PMR-171's LcdLayout (legacy-layouts, D1): UHSDR's table (ui_lcd_layouts.c) is out of this build.
   Only what code still linked reads: the panel size (menu-out: no menu geometry); the
   channel line and label while no main view is up (pmr171_chanui_glue.c); the text buffer's length.
   Pmr171MainView_ApplyLayout adds the frequency and spectrum positions from mv_layout. */
const LcdLayout pmr171_base_layout = {
    .Size = { 320, 240 },
    .TextMsgLine = { 5, 92 },
    .TextMsg_buffer_max = 44,
    .MEMORYLABEL = { 161 + SMALL_FONT_WIDTH * 11 + 4, 64 },   /* the channel label, right of the frequency's old spot */
};
static const mv_layout_t* M;
uint8_t pmr171_mv_disp = MV_DISP_TWO_FIFTHS;               /* the layout (mainview.h mv_disp), config id 561; NR hold steps it */
static mv_layout_t cur;               /* M with this layout's spectrum and waterfall */
static uint8_t cur_disp = 0xff;
static bool disp_pending;             /* set while the main view was covered: applied on its next frame */
static bool keybar_on = true;
static pmr171_mv_scope_t scope = { Black, White, White, Black, Grey, White, Red };
static char volts[8] = "";
static uint16_t volts_col = White;
static mv_bat_t volts_level = MV_BAT_NONE;   /* battery-colour: the reading's green, yellow or red */
static int8_t clk_h = -1, clk_m = -1, clk_s = -1;
static uint16_t step_ul_x;
static char s_last[16];
static uint16_t step_end, s_start;   /* the step's text end and the S label's first x on screen: each clears only its own old pixels */
static uint16_t s_last_col;
static bool hidden;   /* Pmr171MainView_Hide: an apps screen covers the main view */
static bool tx_meter; /* Pmr171MainView_MeterMode: the bar shows forward power (transmit) */
#define TX_FULL_W 25u   /* the power scale, 0-25 W in every PA range, as the stock (the owner, 7 Dec 2026) */
static bool popup;    /* Pmr171MainView_Popup: a popup is up; hidden too, but its key bar draws */
extern uint8_t pmr171_meter;   /* settings-finish: the meter choice is the saved setting (EEPROM_PMR171_METER) */
#define meter pmr171_meter
static uint8_t s_count;   /* the VFO line's right (vfoLine): 0 S units, 1 dBm, 2 supply */
static int16_t s_dbm = -127;
static int16_t s_dbmhz = -145;   /* dead-settings: Signal in dBm, per Hz (ts.display_dbm 2) */
static void vfo_left(void);
static struct { char label[8]; char value[8]; bool active; } enc[2][3];   /* UHSDR's encoder values, for ui-keys' panels */

#define C(f) mv_rgb565(M->col->f)   /* a colour of the layout row's set (M is set) */

static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }

const pmr171_mv_scope_t* Pmr171MainView_Scope(void)
{
    (void)Pmr171MainView_Layout();
    return &scope;
}

void Pmr171MainView_WaterfallPalette(uint16_t* out, size_t n)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m != NULL && m->col != NULL && n >= 2) { mv_wf_palette(m->col, out, n); }
}

const mv_layout_t* Pmr171MainView_Layout(void)
{
    if (M == NULL)
    {
        M = mv_layout_for(pmr171_rfpath_model, pmr171_mainview_variant_a);
        if (M == NULL) { M = mv_layout_for(PMR171_RFPATH_MODEL_DEFAULT, 0); }
        if (M != NULL && M->col != NULL)
        {
            const mv_colours_t* c = M->col;
            scope.bg = mv_rgb565(c->panel); scope.fill = mv_rgb565(c->trace_fill);
            scope.top = mv_rgb565(c->fg); scope.passband = mv_rgb565(c->passband);
            scope.grid = mv_rgb565(c->faint); scope.centre = mv_rgb565(c->ambl); scope.tx = mv_rgb565(c->red);
        }
    }
    if (M != NULL && cur_disp != pmr171_mv_disp)
    {
        cur = *M; cur_disp = pmr171_mv_disp;
        mv_disp_boxes(M, cur_disp, &cur.spec, &cur.wfall);   /* the table's area, split as the layout says */
    }
    return M != NULL ? &cur : NULL;
}

void Pmr171MainView_ApplyLayout(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout == NULL || ts.Layout->Size.x != 320 || ts.Layout->Size.y != 240) { return; }
    if (ts.Layout != &layout) { layout = *ts.Layout; }
    layout.TUNE_FREQ.x = m->freq.x;
    layout.TUNE_FREQ.y = m->freq.y;
    layout.TUNE_SPLIT_FREQ_X = m->freq.x + 3 * MV_CW;
    layout.TUNE_SPLIT_FREQ_Y_TX = m->freq.y + 12;
    layout.TUNE_SFREQ.x = m->vfo.x + 5 * MV_CW;          /* after "TX B " */
    layout.TUNE_SFREQ.y = m->vfo.y;
    layout.SpectrumWindow.x = m->spec.x; layout.SpectrumWindow.y = m->spec.y;
    /* vMain: below the top area the layout's spectrum, then the waterfall to the last row (the key
       line draws over it while shown); the spectrum alone ends at the key line (mv_disp_boxes) */
    const uint16_t end = m->wfall.y + m->wfall.h, spec_h = m->spec.h;
    layout.SpectrumWindow.w = m->spec.w; layout.SpectrumWindow.h = end - m->spec.y;
    layout.SpectrumWindowPadding = 0;
    ts.Layout = &layout;
    ts.spectrum_size = SPECTRUM_BIG;                       /* no title row */
    ts.graticulePowerupYpos = m->spec.y + spec_h;          /* no band: the scope's own rows end at the waterfall (graticule.h 0) */
    UiDriver_SetSpectrumMode(spec_h == 0 ? SPECTRUM_WATERFALL : m->wfall.h == 0 ? SPECTRUM_SCOPE : SPECTRUM_DUAL);   /* the layout's */
}

static uint16_t strip_end;   /* items stop short of the clock and volts */

/* the cell top that puts a font's baseline at base rows into a band y0, h tall, the cell inside it */
static uint16_t text_top(uint16_t y0, uint16_t h, uint8_t base, uint8_t f)
{
    int top = (int)y0 + base - Pmr171Font_Ascent(f);
    const int fh = Pmr171Font_Height(f);
    if (top + fh > (int)y0 + h) { top = (int)y0 + h - fh; }
    return (uint16_t)(top < (int)y0 ? y0 : top);
}

#define STRIP_MAX  11u       /* TX, VFO, mode, lock, hop, hop note, width, AGC, NR/NB, PA, last receive */
#define STRIP_NONE 0xFFFFu    /* an item not drawn: empty, or past strip_end */
typedef struct { const char* s[STRIP_MAX]; uint16_t c[STRIP_MAX], x[STRIP_MAX], w[STRIP_MAX]; unsigned n; uint16_t at; } strip_items_t;
static strip_items_t strip_last;   /* the items as last drawn: only their places and widths are read */
static mv_box_t tx_box;            /* tx-indicator: the strip's TX mark, where it is or would be */
static bool tx_drawn;              /* and whether it is drawn */

/* an item's place, as it will be drawn: dropped when empty or when it would pass strip_end */
static void strip_add(strip_items_t* it, const char* s, uint16_t c)
{
    if (it->n >= STRIP_MAX) { return; }
    const unsigned i = it->n++;
    it->s[i] = s; it->c[i] = c; it->x[i] = STRIP_NONE;
    it->w[i] = s[0] ? (uint16_t)Pmr171Font_Width(s, MV_F_TOPS) : 0;
    if (s[0] && it->at + it->w[i] <= strip_end) { it->x[i] = it->at; it->at += it->w[i] + 7; }
}

static const char* mode_name(void)
{
    switch (ts.dmod_mode)
    {
    case DEMOD_LSB: return "LSB";
    case DEMOD_USB: return "USB";
    case DEMOD_CW:  return "CW";
    case DEMOD_AM:  return "AM";
    case DEMOD_SAM: return "SAM";
    case DEMOD_FM:  return "FM";
    case DEMOD_DIGI: return "DIGI";
    default:        return "";
    }
}

/* the widest digit of a font: boxes sized by it hold any value of that many digits */
static uint16_t digit_w(uint8_t f)
{
    uint16_t w = 0;
    char d[2] = { '0', 0 };
    for (; d[0] <= '9'; d[0]++) { const uint16_t x = Pmr171Font_Width(d, f); if (x > w) { w = x; } }
    return w;
}

/* a value right-aligned in a box of fixed width, drawn over in place: the gap left of it filled, never a clear
   (redrawn once a second with no flash) */
static uint16_t clock_lw = 0xFFFFu, volts_lw = 0xFFFFu;
static int tun_drawn = -1;      /* the T's icon as last drawn */
static mv_box_t tun_box;        /* and its box (w 0: never drawn) */   /* each box's text width as last drawn */
static void box_text(uint16_t x0, uint16_t w, uint16_t y, uint16_t fh, const char* s, uint16_t fg, uint16_t bg, uint16_t* lw)
{
    const uint16_t tw = Pmr171Font_Width(s, MV_F_TOPS);
    const uint16_t tx = tw < w ? (uint16_t)(x0 + w - tw) : x0;
    if (tw != *lw) { UiLcdHy28_DrawFullRect(x0, y, fh, w, bg); *lw = tw; }   /* the width changed: the whole box once, as vfo_right does */
    else if (tx > x0) { UiLcdHy28_DrawFullRect(x0, y, fh, tx - x0, bg); }
    if (s[0]) { Pmr171Font_Print(tx, y, s, fg, bg, MV_F_TOPS); }
}

/* the strip's right: the supply volts always, then the clock (hh:mm:ss) while a running RTC gives a real
   time, each in its fixed box; returns the left edge */
static uint16_t strip_right(const mv_layout_t* m, uint16_t y, uint16_t fh)
{
    const uint16_t sb = C(strip), dw = digit_w(MV_F_TOPS);
    uint16_t rx = m->strip.x + m->strip.w - m->pad;
    char t[12];
    UiLcdHy28_DrawFullRect(rx, y, fh, m->pad, sb);
    if (Pmr171MainView_ClockText(t, sizeof t))
    {
        const uint16_t w = 6 * dw + 2 * Pmr171Font_Width(":", MV_F_TOPS);
        rx -= w;
        box_text(rx, w, y, fh, t, C(dim), sb, &clock_lw);
        rx -= 7;
        UiLcdHy28_DrawFullRect(rx, y, fh, 7, sb);
    }
    bool warn = false;
    uint16_t vc = 0;
    Pmr171MainView_VoltsText(t, sizeof t, &warn, &vc);
    const uint16_t wd = 3 * dw + Pmr171Font_Width(". V", MV_F_TOPS), wn = Pmr171Font_Width("--.- V", MV_F_TOPS);
    const uint16_t w = wd > wn ? wd : wn;   /* digits, or "--.- V" with no reading */
    rx -= w;
    box_text(rx, w, y, fh, t, vc, sb, &volts_lw);   /* green, yellow or red (battery-colour) */
    const int ti = Pmr171Tuner_Icon();   /* the stock's T: off dim grey, on white, matched green, a failed tune grey */
    tun_drawn = ti;
    if (ti != 0)
    {
        const uint16_t tw = Pmr171Font_Width("T", MV_F_TOPS);
        rx -= 7;
        UiLcdHy28_DrawFullRect(rx, y, fh, 7, sb);
        rx -= tw;
        Pmr171Font_Print(rx, y, "T", mv_rgb565(mv_tuner_rgb((unsigned)ti)), sb, MV_F_TOPS);
        tun_box = (mv_box_t){ rx, y, tw, fh };
    }
    return rx;
}

static uint16_t strip_y(const mv_layout_t* m)
{
    return text_top(m->strip.y, m->strip.h, (uint8_t)((m->strip.h * 11 + 8) / 16), MV_F_TOPS);
}

/* the volts and the clock alone, as their values change (the rest of the strip stays) */
static void strip_right_now(void)
{
    if (hidden) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    (void)strip_right(m, strip_y(m), Pmr171Font_Height(MV_F_TOPS));
}

void Pmr171MainView_VoltsText(char* out, size_t n, bool* warn, uint16_t* colour)
{
    const char* v = volts[0] == ' ' ? volts + 1 : volts;
    const char* d = strchr(v, '.');
    const int k = d != NULL && strlen(d) > 2 ? (int)(d - v) + 2 : (int)strlen(v);   /* "13.80" -> "13.8" */
    if (v[0]) { snprintf(out, n, "%.*s V", k, v); } else if (n) { out[0] = 0; }
    *warn = volts[0] && volts_level == MV_BAT_RED;
    *colour = volts_level == MV_BAT_NONE && M != NULL ? C(dim) : volts_col;   /* the level's colour, dim with no reading */
}

/* usb-control: the ports whose client holds control, bit 0 USB, bit 1 Bluetooth, as the strip last showed them */
static uint8_t ctl_bits;
static uint8_t ctl_now(void)
{
    return (uint8_t)(((Pmr171Oproto_LinkState(0, NULL) & 2) ? 1u : 0u) | ((Pmr171Oproto_LinkState(1, NULL) & 2) ? 2u : 0u));
}

void Pmr171MainView_Refresh(void)
{
    if (hidden) return;   /* an apps screen covers the main view */
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    char w[16], st[24];
    /* the strip: VFO, mode, filter width, NR and NB */
    /* drawn over in place, never cleared first: a clear shows on the panel as a flash.
     * Fills go only where no text is drawn: above and below the text line, the gaps. */
    const uint16_t fh = Pmr171Font_Height(MV_F_TOPS);   /* the mockup's 9 px text, baseline 11 of 16 */
    uint16_t x = m->pad, y = text_top(m->strip.y, m->strip.h, (uint8_t)((m->strip.h * 11 + 8) / 16), MV_F_TOPS);
    const uint16_t s_end = m->strip.x + m->strip.w;
    if (y > m->strip.y) { UiLcdHy28_DrawFullRect(m->strip.x, m->strip.y, y - m->strip.y, m->strip.w, C(strip)); }
    if (y + fh < m->strip.y + m->strip.h) { UiLcdHy28_DrawFullRect(m->strip.x, y + fh, m->strip.y + m->strip.h - (y + fh), m->strip.w, C(strip)); }
    if (x > m->strip.x) { UiLcdHy28_DrawFullRect(m->strip.x, y, fh, x - m->strip.x, C(strip)); }
    const bool vfo_b = get_active_vfo() == VFO_B;
    const uint16_t sb = C(strip);
    (void)s_end;
    const uint16_t rx = strip_right(m, y, fh);   /* the supply volts, then the clock while a running RTC gives a real time */
    UiLcdHy28_DrawFullRect(rx - 7, y, fh, 7, sb);
    strip_end = rx - 7;
    /* the items placed first, drawn after: when one moves or gets narrower than last time, the text line is
     * cleared once before they're drawn, as a print over part of another's glyphs leaves a mix of both
     * (textexit: USB over CW's 500). Items in their old places draw over in place, with no flash. */
    strip_items_t it = { .n = 0, .at = x };
    const bool tx = ts.txrx_mode == TRX_MODE_TX;
    strip_add(&it, tx ? "TX" : "", C(red));   /* tx-indicator: red TX first while transmitting, gone in receive */
    tx_box = (mv_box_t){ x, y, (uint16_t)Pmr171Font_Width("TX", MV_F_TOPS), fh };
    tx_drawn = tx && it.x[0] != STRIP_NONE;
    strip_add(&it, vfo_b ? "VFO B" : "VFO A", C(fg));
    char rxo[12];
    Pmr171UiKeys_RxText(rxo, sizeof rxo);
    strip_add(&it, rxo, C(amb));   /* dead-keys: RIT or XIT and its offset in Hz, as the stock's main screen */
    strip_add(&it, mode_name(), C(amb));
    ctl_bits = ctl_now();
    strip_add(&it, ctl_bits & 1u ? "USB CTL" : ctl_bits & 2u ? "BT CTL" : "", C(amb));   /* usb-control: a client holds control */
    char lock[28], crx[40];   /* lock: or the reason a sender was refused with Crypt on */
    Pmr171Crypt_Words(lock, sizeof lock, crx, sizeof crx);
    for (size_t n = strlen(lock); n && it.at + Pmr171Font_Width(lock, MV_F_TOPS) > strip_end; ) { lock[--n] = 0; }   /* too wide: cut, never dropped */
    strip_add(&it, lock, C(amb));   /* Crypt on: the lock with its key id, after the mode */
    char hmk[12], ham[20];
    Pmr171Hop_Words(hmk, sizeof hmk, ham, sizeof ham);
    strip_add(&it, hmk, C(fg));     /* Hop on: "HOP 10G", the rate and time source (G, A, B or -) */
    strip_add(&it, ham, C(amb));    /* "no sync", or PTT refused while hopping */
    strip_add(&it, ts.filters_p ? mv_fmt_width(FilterInfo[ts.filters_p->id].width, w) : "", Pmr171UiKeys_BwOpen() ? C(amb) : C(fg));   /* bw-cycle part 2: amber while BW has it open */
    const bool nr = (ts.dsp.active & DSP_NR_ENABLE) != 0, nb = (ts.dsp.active & DSP_NB_ENABLE) != 0;
    static const char* const agc[] = { "AGC-vL", "AGC-L", "AGC-S", "AGC-M", "AGC-F", "AGC off" };
    strip_add(&it, agc_wdsp_conf.mode < 6 ? agc[agc_wdsp_conf.mode] : "", C(dim));
    strip_add(&it, nr && nb ? "NR+NB" : nr ? "NR" : nb ? "NB" : "", C(dim));
    pmr171_diag.rx_set = ts.dmod_mode | (uint32_t)ts.dsp.active << 8 | (uint32_t)agc_wdsp_conf.mode << 16
            | (uint32_t)ts.dsp.nb_setting << 24;
    pmr171_diag.rx_store = (pmr171_diag.rx_store & 0xFFFF0000u)
            | (ts.filters_p ? (FilterInfo[ts.filters_p->id].width & 0xFFFFu) : 0);
    char pw[24];
    strip_add(&it, RadioManagement_PowerStepSet()   /* power-steps: the step, never watts */
        ? mv_fmt_pstep(ts.power_level == PA_LEVEL_FULL, RadioManagement_PowerStep(), RadioManagement_PowerStepSet(), pw)
        : mv_fmt_pa(ts.power_level == PA_LEVEL_FULL, ts.power, pw), C(dim));   /* FULL as the H range, as the CAT's high power */
    strip_add(&it, lock[0] ? crx : "", C(dim));    /* the last receive, last: it drops first when the strip is full */
    bool moved = it.n != strip_last.n;
    for (unsigned i = 0; !moved && i < it.n; i++) { moved = it.x[i] != strip_last.x[i] || (it.x[i] != STRIP_NONE && it.w[i] < strip_last.w[i]); }
    if (moved && x < rx) { UiLcdHy28_DrawFullRect(x, y, fh, rx - x, sb); }
    for (unsigned i = 0; i < it.n; i++)
    {
        if (it.x[i] == STRIP_NONE) { continue; }
        Pmr171Font_Print(it.x[i], y, it.s[i], it.c[i], sb, MV_F_TOPS);
        const uint16_t xe = it.x[i] + it.w[i];
        const uint16_t gap = xe + 7 > strip_end ? (uint16_t)(strip_end > xe ? strip_end - xe : 0) : 7;
        if (gap) { UiLcdHy28_DrawFullRect(xe, y, fh, gap, sb); }   /* the gap only, never under text */
    }
    if (it.at < rx) { UiLcdHy28_DrawFullRect(it.at, y, fh, rx - it.at, sb); }   /* what an item that got shorter left */
    strip_last = it;
    x = it.at;
    Pmr171MainView_StepMark();
    /* the VFO line: the other VFO (TX in split) and the step, baseline 10 of the band */
    vfo_left();
    snprintf(st, sizeof st, "STEP %s", mv_fmt_step(df.tuning_step, w));
    const uint16_t sy = text_top(m->vfo.y, m->vfo.h, 15, MV_F_VFO);
    const uint16_t e = Pmr171Font_Print(m->step_x, sy, st, C(dim), Black, MV_F_VFO);   /* its own box: never under the S label */
    uint16_t to = step_end;   /* a longer old label: cleared to its end, never into the S label */
    if (s_start && to > s_start) { to = s_start; }
    if (to > e) { UiLcdHy28_DrawFullRect(e, sy, Pmr171Font_Height(MV_F_VFO), to - e, Black); }
    step_end = e;
}

static const struct { const char* s; int dbm; } scale[] = {
    /* the mockup's labels; red marks them over S9 */
    { "1", -121 }, { "3", -109 }, { "5", -97 }, { "7", -85 }, { "9", -73 }, { "+20", -53 }, { "+40", -33 }, { "+60", -13 },
};

void Pmr171MainView_SMeterScale(void)
{
    if (hidden) return;   /* an apps screen covers the main view */
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    const uint16_t x0 = m->smeter.x + 8, w = m->smeter.w - 8, y = m->smeter.y;
    UiLcdHy28_DrawFullRect(m->smeter.x, y, m->smeter.h, m->smeter.w, Black);
    if (tx_meter)   /* smeter-fix: on transmit the bar is forward power in watts, red */
    {
        Pmr171Font_Print(m->smeter.x, text_top(y, m->smeter.h, 21, MV_F_SCALE), "W", C(red), Black, MV_F_SCALE);
        const uint16_t ty = text_top(y, m->smeter.h, 11, MV_F_SCALE);
        for (unsigned wv = 0; wv <= TX_FULL_W; wv += 5)
        {
            char t[4];
            snprintf(t, sizeof t, "%u", wv);
            const uint16_t xx = x0 + (uint16_t)(mv_txpower_milli(wv * 1000u, TX_FULL_W) * w / 1000u);
            const uint16_t tw = Pmr171Font_Width(t, MV_F_SCALE);
            Pmr171Font_Print(xx + tw > 320 ? 320 - tw : (xx > tw / 2 ? xx - tw / 2 : xx), ty, t, C(dim), Black, MV_F_SCALE);
            UiLcdHy28_DrawFullRect(xx > 319 ? 319 : xx, y + 13, 1, 1, C(faint));
        }
        Pmr171MainView_TxPower(0.0f);
        return;
    }
    Pmr171Font_Print(m->smeter.x, text_top(y, m->smeter.h, 21, MV_F_SCALE), "S", C(dim), Black, MV_F_SCALE);   /* baseline 48, the frequency's */
    const uint16_t ly = text_top(y, m->smeter.h, 11, MV_F_SCALE);   /* the font's ascent 13 is over 11, so the cell sits at the band's top: baseline y + 13 (row 40), the digits end on y + 12 */
    int last_end = -1;
    for (size_t i = 0; i < sizeof scale / sizeof scale[0]; i++)
    {
        const uint16_t xx = x0 + (uint16_t)(mv_smeter_milli(scale[i].dbm) * w / 1000u);
        const uint16_t tw = Pmr171Font_Width(scale[i].s, MV_F_SCALE);
        int lx = xx - tw / 2;
        if (lx + tw > 320) { lx = 320 - tw; }
        if (lx > last_end)
        {
            Pmr171Font_Print(lx, ly, scale[i].s, col(scale[i].dbm > -73 ? MV_RED : MV_DIM), Black, MV_F_SCALE);
            last_end = lx + tw;
        }
        UiLcdHy28_DrawFullRect(xx > 319 ? 319 : xx, y + 13, 1, 1, C(faint));   /* the tick: y + 13 (row 40), between the digits and the bar at y + 14 */
    }
    s_last[0] = 0;
    Pmr171MainView_SMeter(0);
}

/* the VFO line's right (vfoLine): the S-label or the dBm reading, by the meter choice. screen-diffs: one
   supply readout, the strip's (strip_right, always, in its level's colour); before, a red level or the
   meter's supply choice drew it here too, so the screen showed the volts twice (the owner's 14 Dec photo). */
static void vfo_right(void)
{
    if (hidden) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    char s[16];
    uint16_t c = C(fg);
    const unsigned lbl = mv_meter_label(meter, ts.display_dbm);   /* dead-settings: Signal in dBm, the stock's DBM_EN */
    if (lbl == MV_LBL_VOLTS)   /* not reached: NextMeter keeps meter at 0 or 1 */
    {
        const char* v = volts[0] == ' ' ? volts + 1 : volts;
        const char* d = strchr(v, '.');
        const int n = d != NULL && strlen(d) > 2 ? (int)(d - v) + 2 : (int)strlen(v);   /* "13.80" -> "13.8" */
        snprintf(s, sizeof s, "%.*s V", n, v);
        if (volts_level != MV_BAT_NONE) { c = volts_col; }
    }
    else if (lbl != MV_LBL_S) { char t[8]; snprintf(s, sizeof s, "%s", mv_dbm_text(lbl == MV_LBL_DBMHZ ? s_dbmhz : s_dbm, lbl == MV_LBL_DBMHZ, t)); }   /* 7 characters at most */
    else { mv_s_label_count(s_count, s); }
    if (strcmp(s, s_last) == 0 && c == s_last_col) { return; }
    snprintf(s_last, sizeof s_last, "%s", s);
    s_last_col = c;
    const uint16_t r = m->vfo.x + m->vfo.w;
    const uint16_t sy = text_top(m->vfo.y, m->vfo.h, 15, MV_F_VFOB);
    const uint16_t from = s_start > step_end ? s_start : step_end;   /* the old value's box, not over the step */
    if (s_start && from < r && from != r - Pmr171Font_Width(s, MV_F_VFOB)) { UiLcdHy28_DrawFullRect(from, sy, Pmr171Font_Height(MV_F_VFOB), r - from, Black); }   /* a value of another width: its old box cleared whole first */
    s_start = Pmr171Font_PrintRight(r, sy, s, c, Black, MV_F_VFOB);   /* its own box: never over the step */
}

/* smeter-fix: RX gets the S-meter, TX the power meter in the same bar, switched at the RX/TX change */
void Pmr171MainView_MeterMode(bool tx)
{
    tx_meter = tx;   /* kept while hidden: the main view's next scale draws by it */
    Pmr171MainView_SMeterScale();
    Pmr171MainView_Refresh();   /* tx-indicator: the strip's TX mark at the RX/TX change */
}

void Pmr171MainView_TxPower(float watts)
{
    if (hidden || !tx_meter) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    const uint16_t x0 = m->smeter.x + 8, w = m->smeter.w - 8, y = m->smeter.y + 14;
    const unsigned mw = watts <= 0.0f ? 0u : watts >= 100.0f ? 100000u : (unsigned)(watts * 1000.0f);
    const uint16_t all = (uint16_t)(mv_txpower_milli(mw, TX_FULL_W) * w / 1000u);
    if (all) { UiLcdHy28_DrawFullRect(x0, y, 6, all, C(red)); }
    if (w > all) { UiLcdHy28_DrawFullRect(x0 + all, y, 6, w - all, C(faint)); }
}

void Pmr171MainView_SMeter(uint8_t count)
{
    s_count = count;   /* kept while hidden: the linked view reads it */
    if (hidden || tx_meter) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    const uint16_t x0 = m->smeter.x + 8, w = m->smeter.w - 8, y = m->smeter.y + 14;
    const unsigned f = mv_smeter_milli_count(count);
    const uint16_t amb = (uint16_t)((f < 600 ? f : 600) * w / 1000u), all = (uint16_t)(f * w / 1000u);
    if (amb) { UiLcdHy28_DrawFullRect(x0, y, 6, amb, C(amb)); }
    if (all > amb) { UiLcdHy28_DrawFullRect(x0 + amb, y, 6, all - amb, C(red)); }
    if (w > all) { UiLcdHy28_DrawFullRect(x0 + all, y, 6, w - all, C(faint)); }
    s_count = count;
    vfo_right();
}

static void keybar_draw(void)
{
    if (hidden && !popup) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    if (!keybar_on)
    {
        /* under the waterfall its next line gives the rows back: no clear */
        if (m->wfall.y + m->wfall.h <= m->keybar.y) { UiLcdHy28_DrawFullRect(m->keybar.x, m->keybar.y, m->keybar.h, m->keybar.w, Black); }
        return;
    }
    UiLcdHy28_DrawFullRect(m->keybar.x, m->keybar.y, m->keybar.h, m->keybar.w, C(strip));
    size_t n;
    const mv_key_t* k = Pmr171UiKeys_Bar != NULL ? Pmr171UiKeys_Bar(&n) : mv_keys(MV_VIEW_MAIN, &n);   /* the keys for the screen, list or typing shown */
    const unsigned cw = Pmr171Font_Width("0000000000000000", MV_F_KEY) / 16 + 1;   /* whole pixels, never under a string's width */
    unsigned gap = mv_keys_gap(k, n, cw, m->pad, m->keybar.w);
    if (gap == 0) { n = mv_keys_fit(k, n, cw, m->pad, m->keybar.w); gap = 10; }
    uint16_t x = m->pad;
    const uint16_t yk = text_top(m->keybar.y, m->keybar.h, 13, MV_F_KEY), y = text_top(m->keybar.y, m->keybar.h, 13, MV_F_STRIP);   /* baseline 237 */
    for (size_t i = 0; i < n; i++)
    {
        x = Pmr171Font_Print(x, yk, k[i].key, C(amb), C(strip), MV_F_KEY) + 4;
        x = Pmr171Font_Print(x, y, k[i].what, C(dim), C(strip), MV_F_STRIP) + gap;
    }
}

void Pmr171MainView_SetKeyBar(bool on) { keybar_on = on; keybar_draw(); }

const char* Pmr171MainView_DisplayName(uint8_t d) { return mv_disp[d < MV_DISP_N ? d : 0].name; }

/* resize UHSDR's scope and waterfall to the layout and clear their rows */
static void disp_apply(void)
{
    disp_pending = false;
    Pmr171MainView_ApplyLayout();
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    UiLcdHy28_DrawFullRect(m->spec.x, m->spec.y, 240 - m->spec.y, m->spec.w, Black);   /* the old scope's and waterfall's rows */
    UiSpectrum_Init();   /* lays the spectrum out (sets sd.Slayout), then resets the split itself: a reset before it read a NULL sd.Slayout when the first frame applied a layout */
    keybar_draw();
}

/* The alert (layouts-3): the channels and scan line, or a key's short note for its 5 s, typed
   over the top of the spectrum's grid (the waterfall's top with no spectrum), glyph pixels only.
   Drawn after each scope (or waterfall) update, so the trace never cuts it; a changed or cleared
   alert gives its box back to the scope's background and grid. */
static char alert_cui[48], alert_shown[48];
static uint16_t alert_cui_col, alert_col, alert_x, alert_y, alert_w;
static int8_t alert_cui_cur = -1, alert_cur = -1;

void Pmr171MainView_Alert(const char* s, uint16_t colour, int cur)
{
    snprintf(alert_cui, sizeof alert_cui, "%s", s != NULL ? s : "");
    for (size_t n = strlen(alert_cui); n > 0 && alert_cui[n - 1] == ' '; n--) { alert_cui[n - 1] = 0; }
    alert_cui_col = colour;
    alert_cui_cur = (int8_t)(cur >= 0 && cur < (int)sizeof alert_cui ? cur : -1);
}

void Pmr171MainView_AlertDraw(bool scope_pass)
{
    if (hidden || !Pmr171MainView_Active()) return;
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout || (m->spec.h > 0) != scope_pass) { return; }
    const char* msg = Pmr171UiKeys_Message != NULL ? Pmr171UiKeys_Message() : NULL;
    if (msg == NULL && alert_cui[0] == 0 && Pmr171UiKeys_Notice != NULL)
    {   /* keys-ind: TX off or muted stays on the line, under a key's message and any other alert */
        msg = Pmr171UiKeys_Notice();
    }
    const char* s = msg != NULL ? msg : alert_cui;
    const uint16_t col = msg != NULL ? C(fg) : alert_cui_col, x = m->pad;
    const uint16_t y = (uint16_t)((scope_pass ? m->spec.y : m->wfall.y) + 1);
    const int8_t cur = msg != NULL ? -1 : alert_cui_cur;
    if (strcmp(s, alert_shown) != 0 || col != alert_col || cur != alert_cur || y != alert_y)
    {
        if (alert_w > 0 && scope_pass && y == alert_y) { UiSpectrum_Pmr171Repaint(alert_x, alert_y, alert_w, Pmr171Font_Height(MV_F_ALERT) + 3); }
        alert_w = 0;   /* the waterfall's next lines cover its own */
        snprintf(alert_shown, sizeof alert_shown, "%s", s);
        alert_col = col; alert_cur = cur; alert_y = y; alert_x = x;
    }
    if (s[0] == 0) { return; }
    const uint16_t bg = scope_pass ? Pmr171MainView_Scope()->bg : Black;
    alert_w = (uint16_t)(Pmr171Font_PrintOver(x, y, s, col, bg, MV_F_ALERT) - x + 1);
    if (cur >= 0 && (size_t)cur < strlen(s))
    {   /* the typing cursor: a bar under its character */
        char pre[48];
        snprintf(pre, sizeof pre, "%.*s", (int)cur, s);
        UiLcdHy28_DrawFullRect(x + Pmr171Font_Width(pre, MV_F_ALERT), y + Pmr171Font_Ascent(MV_F_ALERT) + 1, 2, Pmr171Font_Width("0", MV_F_ALERT), col);
    }
}

void Pmr171MainView_SetDisplay(uint8_t d)
{
    pmr171_mv_disp = d < MV_DISP_N ? d : MV_DISP_TWO_FIFTHS;
    disp_pending = true;
    if (!hidden && Pmr171MainView_Active()) { disp_apply(); }   /* else on the main view's next frame */
}

void Pmr171MainView_NextDisplay(void) { Pmr171MainView_SetDisplay(mv_disp_next(pmr171_mv_disp)); }

uint16_t Pmr171MainView_WaterfallRows(uint16_t y, uint16_t h)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout || !keybar_on || m->keybar.y <= y || m->keybar.y >= y + h) { return h; }
    return m->keybar.y - y;   /* the key line covers the rest */
}
bool Pmr171MainView_KeyBarOn(void) { return keybar_on; }

/* linked-off-3: the frame in two parts, so a staged uncover draws one a main-loop pass; DrawFrame both and the strip */
void Pmr171MainView_DrawFramePart(int part)
{
    if (part == 0 && disp_pending && !hidden && Pmr171MainView_Active()) { disp_apply(); }   /* a layout set from SET or the menu */
    if (hidden) return;   /* an apps screen covers the main view */
    if (part != 0)
    {
        Pmr171MainView_SMeterScale();
        keybar_draw();
        return;
    }
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m != NULL && ts.Layout == &layout)
    {   /* the top area's rows no item draws, before the items: an earlier layout's pixels
           (R3's amber line in rows 62-66) stay otherwise. The frequency's own cell is left alone. */
        const uint16_t y0 = m->strip.y + m->strip.h, y1 = m->vfo.y, fx = m->freq.x + m->freq.w, W = m->strip.w;
        const uint16_t sx = m->smeter.x, sy = m->smeter.y, sx1 = sx + m->smeter.w, sy1 = sy + m->smeter.h;
        if (m->freq.x > 0) { UiLcdHy28_DrawFullRect(0, y0, y1 - y0, m->freq.x, Black); }
        if (sy > y0) { UiLcdHy28_DrawFullRect(fx, y0, sy - y0, W - fx, Black); }
        if (y1 > sy1) { UiLcdHy28_DrawFullRect(fx, sy1, y1 - sy1, W - fx, Black); }
        if (sx > fx) { UiLcdHy28_DrawFullRect(fx, sy, m->smeter.h, sx - fx, Black); }
        if (W > sx1) { UiLcdHy28_DrawFullRect(sx1, sy, m->smeter.h, W - sx1, Black); }
        if (m->spec.y > y1) { UiLcdHy28_DrawFullRect(0, y1, m->spec.y - y1, W, Black); }   /* the VFO line's box to the scope */
    }
}

void Pmr171MainView_DrawFrame(void)
{
    Pmr171MainView_DrawFramePart(0);
    if (hidden) return;
    Pmr171MainView_DrawFramePart(1);
    Pmr171MainView_Refresh();
}

#define MV_DOT_W 6   /* vhf-ui: a dot's width in an 11-character frequency: 9 digits and 2 dots fit bigFreq's 170 px; 3 in a 12-character one (1 GHz up), its 10 digits ending short of the S at smeter.x */

/* vhf-ui: bigFreq's text. 10 characters as the font prints them; longer (100 MHz up) with narrow
 * dots, so every digit fits the cell. Draws when draw is set; returns the x where character upto
 * starts, or with upto < 0 the end. */
static uint16_t big_freq(const mv_layout_t* m, const char* f, int upto, bool draw, uint16_t fg)
{
    const size_t n = strlen(f);
    const bool narrow = n > 10;
    const uint16_t dw = n > 11 ? 3 : MV_DOT_W, ink = dw > 3 ? 3 : 2;
    const uint16_t base = m->freq.y + Pmr171Font_Ascent(MV_F_FREQ), h = Pmr171Font_Height(MV_F_FREQ);
    uint16_t x = m->freq.x;
    char g[16];
    size_t k = 0;
    for (int i = 0; ; i++)
    {
        const char ch = f[i];
        const bool dot = narrow && ch == '.';
        if (k && (ch == 0 || dot || i == upto))
        {   /* the characters before: printed, or measured */
            g[k] = 0;
            x = draw ? Pmr171Font_Print(x, m->freq.y, g, fg, Black, MV_F_FREQ) : x + Pmr171Font_Width(g, MV_F_FREQ);
            k = 0;
        }
        if (i == upto || ch == 0) { break; }
        if (dot)
        {
            if (draw) { UiLcdHy28_DrawFullRect(x, m->freq.y, h, dw, Black); UiLcdHy28_DrawFullRect(x + (dw - ink + 1) / 2, base - ink, ink, ink, fg); }
            x += dw;
        }
        else if (k < sizeof g - 1) { g[k++] = ch; }
    }
    if (draw && narrow && x < m->smeter.x) { UiLcdHy28_DrawFullRect(x, m->freq.y, h, m->smeter.x - x, Black); }   /* a longer text's last pixels, up to the S */
    return x;
}

static uint32_t big_hz;        /* enc-step: the big frequency drawn last */
static bool big_hz_set;
static int step_col = -2;      /* enc-step: the column the underline is under, -1 none */

void Pmr171MainView_StepMark(void)
{
    if (hidden) return;   /* an apps screen covers the main view */
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    const uint16_t y = m->freq.y + Pmr171Font_Ascent(MV_F_FREQ) + 1;   /* bigFreq's underline: 1 px under the baseline, 2 rows */
    const uint16_t cw = Pmr171Font_Width("0", MV_F_FREQ);
    if (step_ul_x) { UiLcdHy28_DrawFullRect(step_ul_x, y, 2, cw - 2, Black); step_ul_x = 0; }
    /* enc-step: the step's digit in the text shown (mv_step_col), its x the width of what is before it */
    const uint32_t hz = big_hz_set ? big_hz : (uint32_t)df.tune_new;
    const int c = mv_step_col(hz, df.tuning_step);
    step_col = c;
    if (c < 0) { return; }
    char f[16];
    step_ul_x = big_freq(m, mv_fmt_freq(hz, f), c, false, 0);   /* vhf-ui: as bigFreq lays it out */
    UiLcdHy28_DrawFullRect(step_ul_x, y, 2, cw - 2, C(amb));
}

void Pmr171MainView_Voltage(const char* digits, uint16_t colour)
{
    /* battery-colour: the colour is the main view's, from the reading and the low-voltage row (mv_bat_level);
       UHSDR's own is kept only for its blink (black) while a low-voltage shut-off is pending */
    const mv_bat_t lv = digits[0] == '-' ? MV_BAT_NONE : mv_bat_level(pwmt.voltage, ts.low_power_config);
    const uint16_t c = colour == Black ? Black : mv_rgb565(mv_bat_rgb(lv));
    if (strcmp(volts, digits) == 0 && c == volts_col && lv == volts_level) { return; }
    snprintf(volts, sizeof volts, "%s", digits);
    volts_col = c;
    volts_level = lv;
    if (hidden) return;   /* kept while hidden: the apps screens' strip draws them */
    vfo_right();          /* the VFO line's right shows them too, by the meter choice */
    strip_right_now();    /* and the strip beside the clock, always */
}

void Pmr171MainView_NextMeter(void) { meter = (uint8_t)((meter + 1) % 2); vfo_right(); }   /* screen-diffs: S or dBm; the supply is the strip's */
uint8_t Pmr171MainView_Meter(void) { return meter; }
void Pmr171MainView_Dbm(int dbm) { s_dbm = (int16_t)dbm; }
void Pmr171MainView_DbmHz(int dbm) { s_dbmhz = (int16_t)dbm; }
static uint8_t covers;   /* linked-off-2: each Hide or Popup on, so a staged uncover sees a screen open */
void Pmr171MainView_Hide(bool on) { if (on) { covers++; } hidden = on; }
unsigned Pmr171MainView_Covers(void) { return covers; }
static uint8_t vfo_font = MV_F_VFO;   /* the VFO line's font as last drawn */
void Pmr171MainView_Popup(bool on)
{
    const mv_layout_t* m = M;
    if (on && !hidden && m != NULL && Pmr171MainView_Active())   /* the VFO line goes whole as a popup opens, not cut by its frame */
    {
        const uint16_t top = text_top(m->vfo.y, m->vfo.h, 13, vfo_font);
        UiLcdHy28_DrawFullRect(m->vfo.x, top, Pmr171Font_Height(vfo_font), m->step_x - m->vfo.x, Black);
    }
    if (on) { covers++; }
    popup = on;
    hidden = on;
}
bool Pmr171MainView_Active(void) { return Pmr171MainView_Layout() != NULL && ts.Layout == &layout; }
uint16_t Pmr171MainView_Amber(void) { return Pmr171MainView_Layout() != NULL ? C(amb) : Orange; }
static uint16_t vfo_freq_min;   /* the VFO line frequency's first digit */
uint16_t Pmr171MainView_VfoFreqMin(void) { return vfo_freq_min; }

void Pmr171MainView_VfoFreqAt(uint64_t freq)
{
    (void)freq;   /* Pmr171MainView_Freq draws the VFO line whole, label and frequency in one string */
}

static uint64_t vfo_hz;
static bool vfo_hz_set;

/* vfoLine's left: "B 7.074.000" dim, or "TX B 7.074.000" amber and semibold in split, over in place */
static void vfo_left(void)
{
    if (hidden) return;
    const mv_layout_t* m = M;
    if (m == NULL) { return; }
    const bool split = is_splitmode(), vfo_b = is_vfo_b();
    const char* lbl = split ? (vfo_b ? "TX A" : "TX B") : (vfo_b ? "A" : "B");
    char f[16], s[24];
    const char* v = vfo_hz_set ? mv_fmt_freq((uint32_t)vfo_hz, f) : "";
    f[10] = 0;   /* vhf-ui: the first 10 as before: "TX B " and 11 would run under the step at step_x */
    while (*v == ' ') { v++; }
    snprintf(s, sizeof s, "%s %s", lbl, v);
    const uint8_t font = split ? MV_F_VFOB : MV_F_VFO;
    const uint16_t top = text_top(m->vfo.y, m->vfo.h, 13, font);
    const uint16_t end = Pmr171Font_Print(m->vfo.x, top, s, col(split ? MV_AMB : MV_DIM), Black, font);
    if (end < m->step_x) { UiLcdHy28_DrawFullRect(end, top, Pmr171Font_Height(font), m->step_x - end, Black); }   /* a longer old one, up to the step: never over it */
    const uint8_t h = Pmr171Font_Height(font), old_h = Pmr171Font_Height(vfo_font);
    if (old_h > h) { UiLcdHy28_DrawFullRect(m->vfo.x, top + h, old_h - h, m->step_x - m->vfo.x, Black); }   /* semibold's taller cell */
    vfo_font = font;
}

/* UHSDR's frequency display in the main view: bigFreq in 28 px semibold, or the VFO line; false
 * leaves it to UHSDR's digits (no main view) */
bool Pmr171MainView_Freq(uint64_t hz, uint16_t colour, bool vfo_line)
{
    if (hidden) return true;   /* drawn by no one while an apps screen is up */
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return false; }
    if (vfo_line) { vfo_hz = hz; vfo_hz_set = true; vfo_left(); return true; }
    char f[16];
    big_freq(m, mv_fmt_freq((uint32_t)hz, f), -1, true, colour == White ? C(fg) : colour);   /* the spaces cover old digits */
    big_hz = (uint32_t)hz;
    big_hz_set = true;
    if (mv_step_col(big_hz, df.tuning_step) != step_col)
        Pmr171MainView_StepMark();   /* enc-step: a new width moves the step's digit */
    return true;
}

uint16_t Pmr171MainView_Dim(void) { return Pmr171MainView_Layout() != NULL ? C(dim) : Grey; }

bool Pmr171MainView_Encoder(uint8_t row, uint8_t column, const char* label, bool active, const char* value)
{
    if (row < 2 && column < 3)
    {
        snprintf(enc[row][column].label, sizeof enc[row][column].label, "%s", label);
        snprintf(enc[row][column].value, sizeof enc[row][column].value, "%s", value);
        enc[row][column].active = active;
    }
    return hidden || Pmr171MainView_Active();
}

const char* Pmr171MainView_EncoderValue(uint8_t row, uint8_t column, const char** label, bool* active)
{
    if (row >= 2 || column >= 3) { return NULL; }
    if (label != NULL) { *label = enc[row][column].label; }
    if (active != NULL) { *active = enc[row][column].active; }
    return enc[row][column].value;
}

void Pmr171MainView_Clock(uint8_t h, uint8_t mi, uint8_t sec)
{
    if (!hidden && ctl_now() != ctl_bits) { Pmr171MainView_Refresh(); }   /* usb-control: control taken or given back */
    if (h == clk_h && mi == clk_m && sec == clk_s) { return; }
    const bool had = clk_h >= 0;
    clk_h = (int8_t)h; clk_m = (int8_t)mi; clk_s = (int8_t)sec;   /* kept while hidden: the apps screens draw it */
    if (hidden) return;
    if (had) { strip_right_now(); }       /* once a second: the clock's box alone, drawn over in place */
    else { Pmr171MainView_Refresh(); }    /* the first time: the strip's items make room */
}

void Pmr171MainView_TunerIcon(void)
{
    if (Pmr171Tuner_Icon() != tun_drawn) { strip_right_now(); }   /* the T alone with the volts and clock, drawn over in place */
}

bool Pmr171MainView_TxMark(mv_box_t* b)
{
    *b = tx_box;
    return tx_drawn;
}

bool Pmr171MainView_TunerBox(mv_box_t* b)
{
    *b = tun_box;
    return tun_box.w != 0;
}

bool Pmr171MainView_ClockText(char* out, size_t n)
{
    if (n == 0) { return false; }
    if (clk_h < 0 || !ts.rtc_present) { out[0] = 0; return false; }
    /* small-fixes: the RTC keeps UTC; only the text shown takes the zone and daylight. n: the callers' ck[6] took 9 bytes before */
    st_clock_text(out, n, (unsigned)clk_h, (unsigned)clk_m, clk_s < 0 ? 0u : (unsigned)clk_s, pmr171_tz, pmr171_dst, pmr171_clock_secs);
    return true;
}

uint8_t Pmr171MainView_SCount(void) { return s_count; }
const char* Pmr171MainView_ModeName(void) { return mode_name(); }

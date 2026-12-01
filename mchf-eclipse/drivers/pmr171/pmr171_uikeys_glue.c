/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: our key map on the main screen (pmr171_uikeys_glue.h, firmware/uikeys). */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "radio_management.h"
#include "ui_spectrum.h"
#include "pmr171_tune_glue.h"
#include "pmr171_meters_glue.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_uikeys_glue.h"
#include "pmr171_font.h"
#include "uikeys.h"
#include "keys.h"
#include <stdio.h>
#include <string.h>

#define FONT_SMALL 4   /* 8x8, as the main view's */
#define FONT_BIG   1   /* 16x24, the big frequency's */

static uk_state_t st;
static bool ready, uhsdr_has, bar_shown;
static uint32_t last_tick;
static struct { uint8_t key, is_long; int8_t arg; } q[8];
static uint8_t qh, qt;
static mv_key_t bar[4];

static void push(unsigned key, bool is_long, int arg)
{
    uint8_t n = (uint8_t)((qh + 1u) & 7u);
    if (n == qt)
        return;   /* full: the key is dropped */
    q[qh].key = (uint8_t)key;
    q[qh].is_long = is_long;
    q[qh].arg = (int8_t)(arg > 100 ? 100 : arg < -100 ? -100 : arg);
    qh = n;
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
    if (uhsdr_has || ts.menu_mode)
        return;
    int a = 0;
    const unsigned k = uk_key_of_code(code, &a);
    if (k < UK_KEYS)
        push(k, is_long, a);
}

bool Pmr171UiKeys_TakeTurn(int32_t d)
{
    if (!ready || ts.menu_mode || d == 0)
        return false;
    push(UK_TURN, false, (int)d);   /* the key line shows; a typed frequency closes */
    return st.panel == UK_P_BAND;
}

bool Pmr171UiKeys_Covers(void) { return ready && st.panel == UK_P_BAND; }
const char* Pmr171UiKeys_Message(void) { return ready ? st.msg : NULL; }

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

static void tune_by(int64_t delta)
{
    const int64_t f = (int64_t)df.tune_new + delta;
    tune_to(f < 0 ? 0 : (uint64_t)f);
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

/* The typed frequency, in the big frequency's place. */
static void draw_entry(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL)
        return;
    char t[UK_ENTRY_MAX + 8];
    snprintf(t, sizeof t, "%s kHz", st.entry);
    /* drawn over in place; fills only right of and under the text (a clear first flashes) */
    const uint16_t bg = col(m->col->bg), tw = UiLcdHy28_TextWidth(t, FONT_BIG);
    UiLcdHy28_PrintText(m->freq.x, m->freq.y, t, col(m->col->amb), bg, FONT_BIG);
    if (tw < m->freq.w)
        UiLcdHy28_DrawFullRect(m->freq.x + tw, m->freq.y, m->freq.h, m->freq.w - tw, bg);
    if (m->freq.h > 24)
        UiLcdHy28_DrawFullRect(m->freq.x, m->freq.y + 24, m->freq.h - 24, tw < m->freq.w ? tw : m->freq.w, bg);
}

static int list_drawn = -1;   /* the row drawn as selected; -1 while the list is not drawn */

/* the cell top that puts a font's baseline at base rows into a band y0, h tall, the cell inside it */
static int band_top(int y0, int h, int base, uint8_t f)
{
    int top = y0 + base - Pmr171Font_Ascent(f);
    if (top + Pmr171Font_Height(f) > y0 + h)
        top = y0 + h - Pmr171Font_Height(f);
    return top < y0 ? y0 : top;
}

/* One row of the band list, drawn over in place: fills only where no text goes. */
static void list_row(const mv_colours_t* c, int i, int x, int y, int w, int rh)
{
    const uk_band_t* b = &uk_bands[st.band[i]];
    const int yy = y + 18 + i * rh;
    const bool sel = i == st.row;
    const uint16_t bg = sel ? col(c->ambd) : col(c->panel);
    char t[24], nm[40];
    const bool now = df.tune_new >= b->lo && df.tune_new <= b->hi;
    snprintf(t, sizeof t, "%lu.%03lu%s", (unsigned long)(b->hz / 1000000u),
             (unsigned long)(b->hz / 1000u % 1000u), now ? "  now" : "");
    const uint8_t f = sel ? P171_FONT_10B : P171_FONT_10;   /* the mockup's 10 px, semibold on the chosen row */
    const int fh = Pmr171Font_Height(f), ty = band_top(yy, rh, rh - 4, f);
    const int cw = Pmr171Font_Width("0000000000000000", f) / 16 + 1, fx = x + w - 8 - Pmr171Font_Width(t, f);
    int n = cw > 0 ? (fx - (x + 8)) / cw : 0;
    if (n > 38) n = 38;
    if (n < 0) n = 0;
    snprintf(nm, sizeof nm, "%-*s", n, b->name);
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

/* The band list, as the mockup's drawPop for a list. Opened: the whole list; a row
 * move: only the two rows that changed. */
static void draw_list(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL)
        return;
    const mv_colours_t* c = m->col;
    const int rh = 13, h = 18 + st.nb * rh + 4, x = 24, w = 272;
    int y = 228 - h;
    if (y > 56) y = 56;
    if (y < 18) y = 18;
    if (list_drawn >= 0 && list_drawn < st.nb)
    {
        if (list_drawn != st.row)
        {
            list_row(c, list_drawn, x, y, w, rh);
            list_row(c, st.row, x, y, w, rh);
        }
        list_drawn = st.row;
        return;
    }
    UiLcdHy28_DrawFullRect(x - 1, y - 1, h + 2, w + 2, col(c->amb));
    UiLcdHy28_DrawFullRect(x, y, h, w, col(c->panel));
    UiLcdHy28_DrawFullRect(x, y, 16, w, col(c->amb));
    Pmr171Font_Print(x + 6, band_top(y, 16, 12, P171_FONT_10B), "Band", col(c->bg), col(c->amb), P171_FONT_10B);   /* drawPop's title, baseline 12 */
    Pmr171Font_PrintRight(x + w - 6, band_top(y, 16, 12, P171_FONT_9), "MENU tunes there", col(c->bg), col(c->amb), P171_FONT_9);
    for (int i = 0; i < st.nb; i++)
        list_row(c, i, x, y, w, rh);
    list_drawn = st.row;
}

/* The list closed: the main view redrawn under it. */
static void uncover(void)
{
    list_drawn = -1;
    Pmr171MainView_DrawFrame();
    Pmr171MainView_SMeterScale();
    Pmr171MainView_Refresh();
    UiDriver_FrequencyUpdateLOandDisplay(true);
    UiSpectrum_Init();
}

static void apply(unsigned key, bool is_long, int arg)
{
    st.asleep = ts.lcd_blanking_flag;
    st.hz_now = df.tune_new;
    const int si = uk_step_index(df.tuning_step);
    if (si >= 0)
        st.step = (uint8_t)si;
    limits();
    const uk_out_t o = uk_press(&st, key, is_long, arg);
    UiDriver_LcdBlankingStartTimer();
    if (o.closed == 1)
        uncover();
    else if (o.closed == 2)
        UiDriver_FrequencyUpdateLOandDisplay(true);
    if (o.tx)
        return;   /* nothing sends in this image: the key line says so */
    switch (o.act)
    {
    case UK_A_NONE: case UK_A_WAKE: case UK_A_TUNE: case UK_A_CLOSE:
    case UK_A_ENTRY_CANCEL: case UK_A_BAD_FREQ:
        break;   /* the knob tunes through UHSDR's own dial path */
    case UK_A_TUNE10:   tune_by((int64_t)o.arg * 10 * (int64_t)uk_steps[st.step]); break;
    case UK_A_TUNE100:  tune_by((int64_t)o.arg * 100 * (int64_t)uk_steps[st.step]); break;
    case UK_A_NEXT_STEP: set_step(); break;
    case UK_A_ENTRY: case UK_A_ENTRY_EDIT: draw_entry(); break;
    case UK_A_SET_FREQ: case UK_A_SET_BAND: tune_to(o.hz); break;
    case UK_A_LIST_ROW: draw_list(); break;
    case UK_A_PANEL:
        if (st.panel == UK_P_BAND) { list_drawn = -1; draw_list(); }   /* opened: the whole list */
        else st.msg = "That panel comes in a later image";
        break;
    case UK_A_APPS:        UiDriver_Pmr171Action(P171_UA_MENU); break;
    case UK_A_NEXT_MODE:   UiDriver_Pmr171Action(P171_UA_MODE); break;
    case UK_A_SIDEBAND:    UiDriver_Pmr171Action(P171_UA_SIDEBAND); break;
    case UK_A_NEXT_FILTER: UiDriver_Pmr171Action(P171_UA_FILTER); break;
    case UK_A_SWAP_AB:     UiDriver_Pmr171Action(P171_UA_SWAP); break;
    case UK_A_COPY_AB:     UiDriver_Pmr171Action(P171_UA_COPY); break;
    case UK_A_VFO_MEM:     UiDriver_Pmr171Action(P171_UA_VFOMEM); break;
    case UK_A_DISPLAY:     UiDriver_Pmr171Action(P171_UA_DISPLAY); break;
    case UK_A_METER:       Pmr171MainView_NextMeter(); break;
    default:               st.msg = "Not in this image yet"; break;
    }
}

void Pmr171UiKeys_Poll(void)
{
    init_once();
    const uint32_t now = HAL_GetTick();
    uk_tick(&st, now - last_tick);
    last_tick = now;
    bool pressed = false;
    while (qt != qh)
    {
        const unsigned k = q[qt].key;
        const bool l = q[qt].is_long;
        const int a = q[qt].arg;
        qt = (uint8_t)((qt + 1u) & 7u);
        if (ts.menu_mode)
            continue;
        apply(k, l, a);
        pressed = true;
    }
    if (ts.menu_mode || !Pmr171MainView_Active())
        return;
    const bool on = uk_bar_on(&st);
    if (pressed || on != bar_shown)
    {
        bar_shown = on;
        Pmr171MainView_SetKeyBar(on);
    }
}

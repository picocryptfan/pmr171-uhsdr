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
    UiLcdHy28_DrawFullRect(m->freq.x, m->freq.y, m->freq.h, m->freq.w, col(m->col->bg));
    UiLcdHy28_PrintText(m->freq.x, m->freq.y, t, col(m->col->amb), col(m->col->bg), FONT_BIG);
}

/* The band list, as the mockup's drawPop for a list. */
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
    UiLcdHy28_DrawFullRect(x - 1, y - 1, h + 2, w + 2, col(c->amb));
    UiLcdHy28_DrawFullRect(x, y, h, w, col(c->panel));
    UiLcdHy28_DrawFullRect(x, y, 16, w, col(c->amb));
    UiLcdHy28_PrintText(x + 6, y + 4, "Band", col(c->bg), col(c->amb), FONT_SMALL);
    const char* tip = "MENU tunes there";
    UiLcdHy28_PrintText(x + w - 6 - UiLcdHy28_TextWidth(tip, FONT_SMALL), y + 4, tip, col(c->bg), col(c->amb), FONT_SMALL);
    for (int i = 0; i < st.nb; i++)
    {
        const uk_band_t* b = &uk_bands[st.band[i]];
        const int yy = y + 18 + i * rh;
        const bool sel = i == st.row;
        const uint16_t bg = sel ? col(c->ambd) : col(c->panel);
        UiLcdHy28_DrawFullRect(x + 2, yy, rh, w - 4, bg);
        char t[24];
        const bool now = df.tune_new >= b->lo && df.tune_new <= b->hi;
        snprintf(t, sizeof t, "%lu.%03lu%s", (unsigned long)(b->hz / 1000000u),
                 (unsigned long)(b->hz / 1000u % 1000u), now ? "  now" : "");
        UiLcdHy28_PrintText(x + 8, yy + 3, b->name, col(c->fg), bg, FONT_SMALL);
        UiLcdHy28_PrintText(x + w - 8 - UiLcdHy28_TextWidth(t, FONT_SMALL), yy + 3, t,
                            sel ? col(c->amb) : col(c->dim), bg, FONT_SMALL);
    }
}

/* The list closed: the main view redrawn under it. */
static void uncover(void)
{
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
        if (st.panel == UK_P_BAND) draw_list();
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

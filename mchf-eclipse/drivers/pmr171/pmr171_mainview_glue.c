/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "ui_lcd_layouts.h"
#include "ui_spectrum.h"
#include "radio_management.h"
#include "audio_driver.h"
#include "audio_filter.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_mainview_glue.h"
#include <stdio.h>
#include <string.h>

#define MV_FONT_SMALL 4   /* 8x8: the mockup's 8 and 9 px text */
#define MV_CW         8

uint8_t pmr171_mainview_variant_a;
static LcdLayout layout;
static const mv_layout_t* M;
static bool keybar_on = true;

static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }

const mv_layout_t* Pmr171MainView_Layout(void)
{
    if (M == NULL)
    {
        M = mv_layout_for(pmr171_rfpath_model, pmr171_mainview_variant_a);
        if (M == NULL) { M = mv_layout_for(PMR171_RFPATH_MODEL_DEFAULT, 0); }
    }
    return M;
}

void Pmr171MainView_ApplyLayout(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout == NULL || ts.Layout->Size.x != 320 || ts.Layout->Size.y != 240) { return; }
    if (ts.Layout != &layout) { layout = *ts.Layout; }
    layout.TUNE_FREQ.x = m->freq.x;
    layout.TUNE_FREQ.y = m->freq.y;
    layout.TUNE_SPLIT_FREQ_X = m->freq.x + 3 * MV_CW;
    layout.TUNE_SPLIT_MARKER_X = m->freq.x;
    layout.TUNE_SPLIT_FREQ_Y_TX = m->freq.y + 12;
    layout.TUNE_SFREQ.x = m->vfo.x + 5 * MV_CW;          /* after "TX B " */
    layout.TUNE_SFREQ.y = m->vfo.y;
    layout.SM_IND.x = m->smeter.x; layout.SM_IND.y = m->smeter.y;
    layout.SM_IND.w = m->smeter.w; layout.SM_IND.h = m->smeter.h;
    layout.PWR_IND.x = m->vfo.x + m->vfo.w - 8 * MV_CW;   /* the meter in numbers, volts */
    layout.PWR_IND.y = m->vfo.y;
    layout.SpectrumWindow.x = m->spec.x; layout.SpectrumWindow.y = m->spec.y;
    layout.SpectrumWindow.w = m->spec.w; layout.SpectrumWindow.h = m->spec.h + m->wfall.h;
    layout.SpectrumWindowPadding = 0;
    layout.BOTTOM_BAR.y = m->keybar.y;
    ts.Layout = &layout;
    ts.spectrum_size = SPECTRUM_BIG;                       /* no title row */
    ts.graticulePowerupYpos = m->spec.y + m->spec.h - 16;  /* the 16 px labels end the spectrum */
}

static void strip_text(uint16_t* x, uint16_t y, const char* s, uint32_t c, uint32_t bg)
{
    if (s[0] == 0) { return; }
    UiLcdHy28_PrintText(*x, y, s, col(c), col(bg), MV_FONT_SMALL);
    *x += UiLcdHy28_TextWidth(s, MV_FONT_SMALL) + 7;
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

void Pmr171MainView_Refresh(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL || ts.Layout != &layout) { return; }
    char w[8], st[16];
    /* the strip: VFO, mode, filter width, NR and NB */
    UiLcdHy28_DrawFullRect(m->strip.x, m->strip.y, m->strip.h, m->strip.w, col(MV_STRIP));
    uint16_t x = m->pad, y = m->strip.y + (m->strip.h - 8) / 2;
    const bool vfo_b = get_active_vfo() == VFO_B;
    strip_text(&x, y, vfo_b ? "VFO B" : "VFO A", MV_FG, MV_STRIP);
    strip_text(&x, y, mode_name(), MV_AMB, MV_STRIP);
    strip_text(&x, y, ts.filters_p ? mv_fmt_width(FilterInfo[ts.filters_p->id].width, w) : "", MV_FG, MV_STRIP);
    const bool nr = (ts.dsp.active & DSP_NR_ENABLE) != 0, nb = (ts.dsp.active & DSP_NB_ENABLE) != 0;
    strip_text(&x, y, nr && nb ? "NR+NB" : nr ? "NR" : nb ? "NB" : "", MV_DIM, MV_STRIP);
    /* the VFO line's labels: the other VFO (TX in split) and the step */
    const bool split = is_splitmode();
    UiLcdHy28_DrawFullRect(m->vfo.x, m->vfo.y, 12, 5 * MV_CW, Black);
    const char* lbl = split ? (vfo_b ? "TX A" : "TX B") : (vfo_b ? "A" : "B");
    UiLcdHy28_PrintTextRight(m->vfo.x + 4 * MV_CW, m->vfo.y, lbl, col(split ? MV_AMB : MV_DIM), Black, 0);
    if (df.tuning_step >= 1000) { snprintf(st, sizeof st, "STEP %lu kHz", (unsigned long)(df.tuning_step / 1000)); }
    else { snprintf(st, sizeof st, "STEP %lu Hz", (unsigned long)df.tuning_step); }
    UiLcdHy28_DrawFullRect(m->step_x, m->vfo.y, 12, 13 * MV_CW, Black);
    UiLcdHy28_PrintText(m->step_x, m->vfo.y + 2, st, col(MV_DIM), Black, MV_FONT_SMALL);
}

static const struct { const char* s; int dbm; } scale[] = {
    { "1", -121 }, { "3", -109 }, { "5", -97 }, { "7", -85 }, { "9", -73 }, { "+20", -53 }, { "+40", -33 }, { "+60", -13 },
};

void Pmr171MainView_SMeterScale(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    const uint16_t x0 = m->smeter.x + 8, w = m->smeter.w - 8, y = m->smeter.y;
    UiLcdHy28_DrawFullRect(m->smeter.x, y, m->smeter.h, m->smeter.w, Black);
    UiLcdHy28_PrintText(m->smeter.x, y + 8, "S", col(MV_DIM), Black, MV_FONT_SMALL);
    int last_end = -1;
    for (size_t i = 0; i < sizeof scale / sizeof scale[0]; i++)
    {
        const uint16_t xx = x0 + (uint16_t)(mv_smeter_milli(scale[i].dbm) * w / 1000u);
        const uint16_t tw = UiLcdHy28_TextWidth(scale[i].s, MV_FONT_SMALL);
        int lx = xx - tw / 2;
        if (lx + tw > 320) { lx = 320 - tw; }
        if (lx > last_end)
        {
            UiLcdHy28_PrintText(lx, y, scale[i].s, col(scale[i].dbm > -73 ? MV_RED : MV_DIM), Black, MV_FONT_SMALL);
            last_end = lx + tw;
        }
        UiLcdHy28_DrawFullRect(xx > 319 ? 319 : xx, y + 9, 2, 1, col(MV_FAINT));
    }
    Pmr171MainView_SMeter(0);
}

void Pmr171MainView_SMeter(uint8_t count)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    const uint16_t x0 = m->smeter.x + 8, w = m->smeter.w - 8, y = m->smeter.y + 11;
    const unsigned f = mv_smeter_milli_count(count);
    const uint16_t amb = (uint16_t)((f < 600 ? f : 600) * w / 1000u), all = (uint16_t)(f * w / 1000u);
    if (amb) { UiLcdHy28_DrawFullRect(x0, y, 6, amb, col(MV_AMB)); }
    if (all > amb) { UiLcdHy28_DrawFullRect(x0 + amb, y, 6, all - amb, col(MV_RED)); }
    if (w > all) { UiLcdHy28_DrawFullRect(x0 + all, y, 6, w - all, col(MV_FAINT)); }
}

static void keybar_draw(void)
{
    const mv_layout_t* m = Pmr171MainView_Layout();
    if (m == NULL) { return; }
    if (!keybar_on) { UiLcdHy28_DrawFullRect(m->keybar.x, m->keybar.y, m->keybar.h, m->keybar.w, Black); return; }
    UiLcdHy28_DrawFullRect(m->keybar.x, m->keybar.y, m->keybar.h, m->keybar.w, col(MV_STRIP));
    size_t n;
    const mv_key_t* k = mv_keys(MV_VIEW_MAIN, &n);
    n = mv_keys_fit(k, n, MV_CW, m->pad, m->keybar.w);
    uint16_t x = m->pad;
    const uint16_t y = m->keybar.y + (m->keybar.h - 8) / 2;
    for (size_t i = 0; i < n; i++)
    {
        UiLcdHy28_PrintText(x, y, k[i].key, col(MV_AMB), col(MV_STRIP), MV_FONT_SMALL);
        x += UiLcdHy28_TextWidth(k[i].key, MV_FONT_SMALL) + 4;
        UiLcdHy28_PrintText(x, y, k[i].what, col(MV_DIM), col(MV_STRIP), MV_FONT_SMALL);
        x += UiLcdHy28_TextWidth(k[i].what, MV_FONT_SMALL) + 10;
    }
}

void Pmr171MainView_SetKeyBar(bool on) { keybar_on = on; keybar_draw(); }
bool Pmr171MainView_KeyBarOn(void) { return keybar_on; }

void Pmr171MainView_DrawFrame(void)
{
    Pmr171MainView_SMeterScale();
    keybar_draw();
    Pmr171MainView_Refresh();
}

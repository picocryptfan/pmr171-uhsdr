/* The main view's scope and waterfall drawn from firmware/scope (purge D7, scope-draw).
 * ui_spectrum.c keeps the FFT, the averaging, the waterfall's line store and its scroll timing,
 * and calls these under PMR171_BOARD: the column heights and the AGC, each scope column's changed
 * rows from the model's pixel kinds, the waterfall's colour line and each stored line's shift.
 * Frame time: pmr171_scope_cycles (the last scope and waterfall update, CPU cycles) and
 * pmr171_scope_cycles_max, read over SWD by symbol; pmr171_scope_old set to 1 over SWD draws with
 * UHSDR's code again (the before count), 0 with the model. */
#include "uhsdr_board.h"
#include "ui_lcd_hy28.h"
#include "ui_spectrum.h"
#include "radio_management.h"
#include "audio_driver.h"
#include "audio_filter.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_scope_glue.h"
#include "scope.h"
#include "uhsdr_math.h"   /* Math_log10f_fast */
#include "mainview.h"   /* mv_wf_colour_rows */
#include <string.h>

volatile uint8_t  pmr171_scope_old;
volatile uint32_t pmr171_scope_cycles;
volatile uint32_t pmr171_scope_cycles_max;

#define ST_BAND   0x01u
#define ST_MARKER 0x02u
#define ST_DRAWN  0x80u   /* the column on the panel is the model's ft_old, lt_old and flags */

static scope_t  sbox;
static uint16_t ft_old[SCOPE_W_MAX], lt_old[SCOPE_W_MAX];
static uint8_t  st_old[SCOPE_W_MAX];
static uint16_t box_w, box_h;

static uint32_t cycles(void)
{
#ifdef PMR171_PANELSIM
    return 0;
#else
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    return DWT->CYCCNT;
#endif
}

static uint32_t frame_t0;
void Pmr171Scope_FrameStart(void) { frame_t0 = cycles(); }
void Pmr171Scope_FrameEnd(void)
{
    const uint32_t n = cycles() - frame_t0;
    pmr171_scope_cycles = n;
    if (n > pmr171_scope_cycles_max) { pmr171_scope_cycles_max = n; }
}

void Pmr171Scope_Forget(uint16_t x0, uint16_t x1)
{
    if (x1 > SCOPE_W_MAX) { x1 = SCOPE_W_MAX; }
    if (x0 < x1) { memset(&st_old[x0], 0, x1 - x0); }
}

static void setup(void)
{
    scope_set_log10(Math_log10f_fast);   /* UiSpectrum_ScaleFFTValue's: the same columns as today's, and cheaper than log10f */
    const uint16_t w = sd.Slayout->scope.w, h = sd.scope_size;
    scope_init(&sbox, w > SCOPE_W_MAX ? SCOPE_W_MAX : w, h, sd.magnify, IQ_SAMPLE_RATE, sd.magnify ? 0 : AudioDriver_GetTranslateFreq());
    if (w != box_w || h != box_h) { box_w = w; box_h = h; Pmr171Scope_Forget(0, SCOPE_W_MAX); }
}

static scope_span_t passband(float* left_px, float* width_px)
{
    const FilterPathDescriptor* path_p = &FilterPathInfo[ts.filter_path];
    const FilterDescriptor* filter_p = &FilterInfo[path_p->id];
    const enum scope_sb sb = RadioManagement_UsesBothSidebands(ts.dmod_mode) ? SCOPE_DSB : RadioManagement_LSBActive(ts.dmod_mode) ? SCOPE_LSB : SCOPE_USB;
    return scope_filter(&sbox, filter_p->width, path_p->offset, sb, left_px, width_px);
}

float Pmr171Scope_Columns(const float* avg, uint16_t n, float* cols)
{
    setup();
    const float min_level = scope_columns(avg, n, sd.display_offset, sd.db_scale, sd.Slayout->scope.w, cols);
    sd.display_offset = scope_agc(sd.display_offset, sd.agc_rate, min_level);
    return min_level;
}

void Pmr171Scope_Draw(const float* cols)
{
    setup();
    if (sbox.h == 0 || sbox.w == 0) { return; }
    static uint16_t ft[SCOPE_W_MAX], lt[SCOPE_W_MAX];
    scope_tops(&sbox, cols, ft, lt);
    float lp, wp;
    const scope_span_t band = passband(&lp, &wp);
    const pmr171_mv_scope_t* mc = Pmr171MainView_Scope();
    const uint16_t clr[6] = { mc->bg, mc->passband, (uint16_t)sd.scope_grid_colour_active, (uint16_t)sd.scope_centre_grid_colour_active, mc->fill, mc->top };
    const uint16_t bx = sd.Slayout->scope.x, by = sd.scope_ystart;
    uint8_t kinds[SCOPE_H_MAX];
    uint16_t px[SCOPE_H_MAX];
    for (uint16_t x = 0; x < sbox.w && ts.ptt_req == false; x++)
    {
        uint8_t st = ST_DRAWN;
        if (x >= band.x0 && x <= band.x1) { st |= ST_BAND; }
        for (uint16_t k = 0; k < sd.marker_num && k < SPECTRUM_MAX_MARKER; k++)
        {
            const uint16_t mp = (uint16_t)(bx + sd.marker_pos[k]) - bx;   /* as UiSpectrum_DrawScope's marker_line_pos; column 0 is off the box */
            if (mp > 0 && mp == x) { st |= ST_MARKER; }
        }
        uint16_t y0, y1;
        if (st != st_old[x]) { y0 = 1; y1 = sbox.h; }   /* a new passband, marker or a cleared box: the whole column but row 0 */
        else if (st & ST_MARKER) { continue; }
        else { scope_changed_rows(&sbox, ft_old[x], lt_old[x], ft[x], lt[x], &y0, &y1); }
        ft_old[x] = ft[x]; lt_old[x] = lt[x]; st_old[x] = st;
        if (y1 > SCOPE_H_MAX) { y1 = SCOPE_H_MAX; }
        if (y0 >= y1) { continue; }
        scope_column(&sbox, x, ft[x], lt[x], (st & ST_BAND) != 0, (st & ST_MARKER) != 0, y0, y1, kinds);
        for (uint16_t i = 0; i < y1 - y0; i++) { px[i] = clr[kinds[i]]; }
        UiLcdHy28_BulkPixel_OpenWrite(bx + x, 1, by + y0, y1 - y0);
        UiLcdHy28_BulkPixel_PutBuffer(px, y1 - y0);
        UiLcdHy28_BulkPixel_CloseWrite();
    }
}

void Pmr171Scope_WfLine(const float* cols, uint16_t w, uint8_t* line)
{
    scope_wf_line(cols, w, mv_wf_colour_rows(sd.scope_size, sd.Slayout->wfall.h), line);
}

void Pmr171Scope_WfRow(const uint8_t* line, uint16_t w, int32_t line_hz, int32_t cur_hz, uint16_t* out)
{
    uint8_t row[SCOPE_W_MAX];
    if (w > SCOPE_W_MAX) { w = SCOPE_W_MAX; }
    scope_wf_shift(line, w, line_hz, cur_hz, sd.hz_per_pixel, row);
    for (uint16_t i = 0; i < w; i++) { out[i] = sd.waterfall_colours[row[i]]; }
}

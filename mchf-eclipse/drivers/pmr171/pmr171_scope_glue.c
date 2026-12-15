/* The main view's scope and waterfall drawn from firmware/scope (purge D7, scope-draw).
 * ui_spectrum.c keeps the FFT, the averaging, the waterfall's line store and its scroll timing,
 * and calls these under PMR171_BOARD: the column heights and the AGC, each scope column's changed
 * rows from the model's pixel kinds, the waterfall's colour line and each stored line's shift.
 * scope-out: the waterfall's line store and scroll, the edge labels, UiSpectrum_Clear and the text
 * screen's zoom too; UHSDR's drawing is compiled out (ui_spectrum.h, PMR171_SCOPE_NEW).
 * Frame time: pmr171_scope_cycles (the last scope and waterfall update, CPU cycles) and
 * pmr171_scope_cycles_max, read over SWD by symbol. A PMR171_SCOPE_OLD build only: pmr171_scope_old
 * set to 1 over SWD draws with UHSDR's code again (the before count), 0 with the model. */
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
#include "pmr171_power_glue.h"   /* pmr171_diag */
#include "pmr171_font.h"
#include <string.h>

#ifdef PMR171_SCOPE_OLD
volatile uint8_t  pmr171_scope_old;
#endif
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

/* Pmr171Scope_Overlay: screen rows an overlay holds over the box (the link's CONTROL prompt); the
   columns skip them while it is up, and its end gives them back to the background and grid. */
static uint16_t ov_y0, ov_y1;
void Pmr171Scope_Overlay(uint16_t y0, uint16_t y1)
{
    if (y1 < y0) { y1 = y0; }
    if (ov_y1 > ov_y0 && (y0 != ov_y0 || y1 != ov_y1))
    {   /* without this the box keeps the overlay's black: the columns redraw only their changed rows */
        const uint16_t a = ov_y0, b = ov_y1;
        ov_y0 = ov_y1 = 0;
        UiSpectrum_Pmr171Repaint(sd.Slayout->scope.x, a, sd.Slayout->scope.w, b - a);   /* Forgets the columns too */
    }
    ov_y0 = y0; ov_y1 = y1;
}

static void put_rows(uint16_t x, uint16_t y, const uint16_t* px, uint16_t n)
{
    if (n == 0) { return; }
    UiLcdHy28_BulkPixel_OpenWrite(x, 1, y, n);
    UiLcdHy28_BulkPixel_PutBuffer((uint16_t*)px, n);
    UiLcdHy28_BulkPixel_CloseWrite();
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

void Pmr171Scope_Average(float* avg, const float* mag, uint16_t n, float k)
{
    if (!scope_average(avg, mag, n, k) && pmr171_diag.scope_bad != 0xFFFFFFFFu) { pmr171_diag.scope_bad++; }   /* scope-blank: the frame dropped */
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
    const uint16_t oa = ov_y0 > by ? ov_y0 - by : 0, ob = ov_y1 > by ? ov_y1 - by : 0;   /* the overlay's rows in the box */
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
        if (ob <= oa || y1 <= oa || y0 >= ob) { put_rows(bx + x, by + y0, px, y1 - y0); continue; }
        if (y0 < oa) { put_rows(bx + x, by + y0, px, oa - y0); }   /* above the overlay */
        if (y1 > ob) { put_rows(bx + x, by + ob, px + (ob - y0), y1 - ob); }   /* below it */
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

void Pmr171Scope_Waterfall(uint8_t draws)
{   /* UiSpectrum_DrawWaterfall's PMR-171 path: the new colour line into the line store; each
       vert_step_size lines, the stored lines from the newest down, each shifted to today's centre */
    const UiArea_t* const wf = &sd.Slayout->wfall;
    sd.wfall_line %= sd.wfall_size;
    Pmr171Scope_WfLine(sd.FFT_Samples, wf->w, &sd.waterfall[sd.wfall_line * wf->w]);
    sd.waterfall_frequencies[sd.wfall_line] = sd.FFT_frequency;
    static uint8_t repeat_start = 0;
    repeat_start--;   /* the newest line's repeat count changes line by line, so repeated lines scroll smoothly */
    if (repeat_start == 0xff) { repeat_start = sd.repeatWaterfallLine; sd.wfall_line++; }
    uint32_t lptr = sd.wfall_line;
    sd.wfall_line_update++;
    sd.wfall_line_update %= ts.waterfall.vert_step_size;
    if (sd.wfall_line_update || !draws) { return; }
    lptr = lptr ? lptr - 1 : sd.wfall_size - 1;
    lptr %= sd.wfall_size;
    const uint16_t wf_h = Pmr171MainView_WaterfallRows(wf->y, wf->h);   /* the key line's rows stay its own */
    UiLcdHy28_BulkPixel_OpenWrite(wf->x, wf->w, wf->y, wf_h);
    uint16_t px[wf->w];
    const int32_t cur_hz = sd.FFT_frequency;
    uint8_t rep = repeat_start;
    for (uint16_t lcnt = 0; ts.ptt_req == false && lcnt < wf_h;)
    {
        Pmr171Scope_WfRow(&sd.waterfall[lptr * wf->w], wf->w, sd.waterfall_frequencies[lptr], cur_hz, px);
        for (; rep < sd.repeatWaterfallLine + 1; rep++)
        {
            UiLcdHy28_BulkPixel_PutBuffer(px, wf->w);
            lcnt++;
            if (lcnt == wf_h) { break; }
        }
        rep = 0;
        lptr = lptr ? lptr - 1 : sd.wfall_size - 1;
        lptr %= sd.wfall_size;
    }
    UiLcdHy28_BulkPixel_CloseWrite();
    pmr171_diag.wf_lines++;
}

void Pmr171Scope_Labels(void)
{   /* the edge frequencies (scope_labels) typed over the grid and trace in the box's bottom rows, glyph
       pixels only; a changed label's box goes back to the grid first. Off the main view: none. */
    static char shown[2][12];
    static uint16_t shown_x[2], shown_w[2], shown_y;
    if (!Pmr171MainView_Active()) { return; }
    setup();
    char t[2][12];
    if (!scope_labels(&sbox, RadioManagement_GetRXDialFrequency(), ts.dmod_mode == DEMOD_CW ? RadioManagement_GetCWDialOffset() : 0,
                      AudioDriver_GetTranslateFreq(), t[0], t[1]))
    { shown_w[0] = shown_w[1] = 0; return; }   /* the waterfall alone: no scope, no labels */
    const uint16_t bx = sd.Slayout->scope.x, y = sd.scope_ystart + sbox.h - SCOPE_LABEL_ROWS;
    const uint16_t rw = Pmr171Font_Width(t[1], P171_FONT_13), re = bx + sd.Slayout->scope.w - SCOPE_LABEL_PAD;
    const uint16_t tx[2] = { (uint16_t)(bx + SCOPE_LABEL_PAD), (uint16_t)(rw > re ? 0 : re - rw) };
    for (int i = 0; i < 2; i++)
    {
        if (y != shown_y || tx[i] != shown_x[i] || strcmp(t[i], shown[i]) != 0)
        {
            if (shown_w[i] > 0 && y == shown_y) { UiSpectrum_Pmr171Repaint(shown_x[i], shown_y, shown_w[i], Pmr171Font_Height(P171_FONT_13) + 3); }
            memcpy(shown[i], t[i], sizeof shown[i]);
            shown_x[i] = tx[i];
        }
        shown_w[i] = (uint16_t)(Pmr171Font_PrintOver(tx[i], y, t[i], Pmr171MainView_Dim(), Pmr171MainView_Scope()->bg, P171_FONT_13) - tx[i] + 1);
    }
    shown_y = y;
}

void Pmr171Scope_Clear(void)
{   /* UiSpectrum_Clear: the spectrum window black, the scope's box its background, no column as drawn */
    Pmr171Scope_ClearRows(0, sd.Slayout->full.h);
    Pmr171Scope_ClearEnd();
}

/* linked-off-3: rows y..y+h-1 of the spectrum window as Pmr171Scope_Clear leaves them, each pixel drawn
 * once, so a staged uncover (pmr171_uikeys_glue.c) clears the window a band a main-loop pass */
void Pmr171Scope_ClearRows(uint16_t y, uint16_t h)
{
    const SpectrumAreas_t* const a = sd.Slayout;
    const uint16_t bg = Pmr171MainView_Scope()->bg;
    const uint32_t fx = a->full.x, fw = a->full.w, fy = a->full.y, fh = a->full.h;
    const uint32_t sx = a->scope.x, sw = a->scope.w, s0 = a->scope.y, s1 = s0 + a->scope.h;
    if (sx < fx || sx + sw > fx + fw || s0 < fy || s1 > fy + fh)
    {   /* the scope's box not inside the window: the whole of both, as before, with the first band */
        if (y == 0)
        {
            UiLcdHy28_DrawFullRect(a->full.x, a->full.y, a->full.h, a->full.w, Black);
            UiLcdHy28_DrawFullRect(a->scope.x, a->scope.y, a->scope.h, a->scope.w, bg);
        }
        return;
    }
    if (y >= fh) { return; }
    const uint32_t r0 = fy + y, r1 = r0 + (h < fh - y ? h : fh - y);
    uint32_t t0 = r0, t1 = r1 < s0 ? r1 : s0;   /* above the scope's box */
    if (t1 > t0) { UiLcdHy28_DrawFullRect(fx, t0, t1 - t0, fw, Black); }
    t0 = r0 > s0 ? r0 : s0;
    t1 = r1 < s1 ? r1 : s1;
    if (t1 > t0)
    {   /* beside it black, the box its background */
        if (sx > fx) { UiLcdHy28_DrawFullRect(fx, t0, t1 - t0, sx - fx, Black); }
        if (sw > 0) { UiLcdHy28_DrawFullRect(sx, t0, t1 - t0, sw, bg); }
        if (fx + fw > sx + sw) { UiLcdHy28_DrawFullRect(sx + sw, t0, t1 - t0, fx + fw - sx - sw, Black); }
    }
    t0 = r0 > s1 ? r0 : s1;   /* below it */
    if (r1 > t0) { UiLcdHy28_DrawFullRect(fx, t0, r1 - t0, fw, Black); }
}

/* The rest of Pmr171Scope_Clear once every row is drawn */
void Pmr171Scope_ClearEnd(void)
{
    Pmr171Scope_Forget(0, SCOPE_W_MAX);
    if (Pmr171MainView_KeyBarOn()) { Pmr171MainView_SetKeyBar(true); }   /* the key line sits over the waterfall's last rows */
    ts.VirtualKeysShown_flag = false;   /* the virtual keypad, if shown, is gone */
}

/* The text screen's small spectrum (the mockup's vDec): the centre eighth of the newest waterfall lines
 * zoomed into x..x+w by y..y+h (scope_zoom_row), newest at the top, the passband's edges in edge. Draws
 * only when a new line is in, or always with force. uint8_t force: bool is int in UHSDR files. */
void UiSpectrum_Pmr171Zoom(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t edge, uint8_t force)
{
    static uint32_t drawn_line = 0xFFFFFFFFu;
    /* rows past the line store; main loop only, so in flash sectors 8-9 (.bank2_ro, layout check 5) */
    static const uint8_t blank[SCOPE_W_MAX]
#if defined(PMR171_BOARD) && defined(__arm__)
        __attribute__((section(".bank2_ro.scope")))
#endif
        = { 0 };
    const uint16_t ww = sd.Slayout->wfall.w;
    if (w == 0 || h == 0 || ww / 8u == 0 || ww > SCOPE_W_MAX || sd.wfall_size == 0 || ts.txrx_mode != TRX_MODE_RX) { return; }
    if (!force && sd.wfall_line == drawn_line) { return; }
    drawn_line = sd.wfall_line;
    setup();
    float lp, wp;
    (void)passband(&lp, &wp);
    uint8_t row[w];
    uint16_t buf[w];
    UiLcdHy28_BulkPixel_OpenWrite(x, w, y, h);
    uint32_t lptr = sd.wfall_line % sd.wfall_size;
    for (uint16_t r = 0; r < h; r++)
    {
        lptr = lptr ? lptr - 1 : sd.wfall_size - 1u;   /* the main waterfall's order: the newest complete line first */
        scope_zoom_row(r < sd.wfall_size ? &sd.waterfall[lptr * ww] : blank, ww, w, lp, wp, row);
        for (uint16_t i = 0; i < w; i++) { buf[i] = row[i] == SCOPE_WF_EDGE ? edge : sd.waterfall_colours[row[i]]; }
        UiLcdHy28_BulkPixel_PutBuffer(buf, w);
    }
    UiLcdHy28_BulkPixel_CloseWrite();
}

/* PMR-171: WSPR's own screen (the mockup's vWspr): the strip, the two-minute slot's bar,
 * the decodes newest first (UTC, dB, dt, Hz, drift, call, grid, dBm) and the status line
 * (the next slot, the last decode's time, the count heard). Receive only: nothing here keys.
 * P171 Mono, the main view's colours. The rows come from Pmr171Wspr_Decodes, one slot a time;
 * this keeps the last HIST of them, the newest slot on top. */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "radio_management.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_wspr_glue.h"
#include "pmr171_wspr_ui.h"
#include "pmr171_font.h"
#include "mainview.h"
#include "wspr.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define W 320
#define F11  P171_FONT_14
#define ROWS 10u        /* tops 38 to 182, 16 px apart, as the FT8 view */
#define HIST 48u
#define SLOT_MS 120000u
#define TAKE_MS 111600u /* a slot's audio ends 1 s + 110.6 s after its even minute: no decode is done before */
#define COLS "0000 -00 -0.0 0000 -0 "   /* UTC, dB, dt, Hz, drift: the call starts after them */

typedef struct { char call[WSPR_CALL_MAX + 3], grid[5]; int8_t snr, dbm, drift, dt10; uint16_t hz, min; } row_t;
static row_t h[HIST];
static uint8_t n_h;
static uint32_t gen_l = 0xFFFFFFFFu;
static uint16_t shown_bar = 0xFFFFu, line_n;
static char shown_strip[40], shown_line[48];
static const um_pair_t bar[] = { { "knob", "tune" }, { "\xE2\x96\xB2\xE2\x96\xBC", "scroll" }, { "MENU", "hold: apps" } };   /* ▲▼; receive only */

static const mv_colours_t *C(void) { const mv_layout_t *m = Pmr171MainView_Layout(); return m ? m->col : NULL; }
static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }
static void rect(int x, int y, int w, int h_, uint16_t c) { if (w > 0 && h_ > 0) UiLcdHy28_DrawFullRect((uint16_t)x, (uint16_t)y, (uint16_t)h_, (uint16_t)w, c); }
/* x and the baseline, cut to maxw; align 0 left, 2 right. The x after it. */
static int text(int x, int base, const char *t, uint16_t fg, uint16_t bg, uint8_t f, int align, int maxw)
{
    char b[72];
    snprintf(b, sizeof b, "%s", t);
    size_t l = strlen(b);
    const size_t l0 = l;
    while (l > 0 && Pmr171Font_Width(b, f) > maxw)
    {
        do { b[--l] = 0; } while (l > 0 && (b[l] & 0xC0) == 0x80);
    }
    const int w = Pmr171Font_Width(b, f), top = base - Pmr171Font_Ascent(f);
    const int x0 = align == 2 ? x - w : x;
    if (l < l0) pmr171_text_lost++;   /* cut to fit */
    if (x0 < 0 || top < 0)
    {
        pmr171_text_lost++;
        return x;
    }
    Pmr171Font_Print((uint16_t)x0, (uint16_t)top, b, fg, bg, f);
    return x0 + w;
}
/* as text(), but a call wider than maxw ends in a clip mark: drawn on purpose, so not lost */
static void clip(int x, int base, const char *t, uint16_t fg, uint16_t bg, uint8_t f, int maxw)
{
    char b[40];
    snprintf(b, sizeof b, "%s", t);
    size_t l = strlen(b);
    if (Pmr171Font_Width(b, f) > maxw)
    {
        const int room = maxw - Pmr171Font_Width("\u2026", f);
        while (l > 0 && Pmr171Font_Width(b, f) > room) b[--l] = 0;
        snprintf(b + l, sizeof b - l, "\u2026");
    }
    (void)text(x, base, b, fg, bg, f, 0, maxw);
}

bool Pmr171WsprUi_On(void) { return pmr171_ft8_mode == WSPR_MODE; }
static uint32_t utc_now(void)
{
    uint8_t clk;
    uint32_t utc, cyc;
    (void)Pmr171Ft8_State(&clk, &utc, &cyc);
    return utc % 86400000u;
}
/* ms into the slot: from its even minute plus 1 s */
static uint32_t in_slot(void) { return (utc_now() + 86400000u - 1000u) % SLOT_MS; }
/* a new slot's decodes: on top, the oldest dropped past HIST */
static void load(void)
{
    int n = 0;
    uint32_t gen = 0;
    const struct wspr_hit *d = Pmr171Wspr_Decodes(&n, &gen);
    if (gen == gen_l)
        return;
    gen_l = gen;
    if (d == NULL || n <= 0)
        return;
    if (n > (int)HIST) n = (int)HIST;
    const uint32_t start = (utc_now() + 86400000u - TAKE_MS) / SLOT_MS * SLOT_MS % 86400000u;   /* the slot just decoded */
    const unsigned keep = n_h + (unsigned)n > HIST ? HIST - (unsigned)n : n_h;
    memmove(&h[n], &h[0], keep * sizeof h[0]);
    for (int i = 0; i < n; i++)
    {
        row_t *r = &h[i];
        snprintf(r->call, sizeof r->call, "%s", d[i].call);
        snprintf(r->grid, sizeof r->grid, "%.4s", d[i].grid);   /* a type 3's six: the square's four */
        r->snr = d[i].snr;
        r->dbm = d[i].dbm;
        r->drift = (int8_t)lrintf(d[i].drift);
        r->dt10 = (int8_t)lrintf(d[i].dt * 10.0f);
        r->hz = (uint16_t)lrintf(d[i].hz);
        r->min = (uint16_t)(start / 60000u);
    }
    n_h = (uint8_t)(keep + (unsigned)n);
}
unsigned Pmr171WsprUi_Lines(void) { return n_h > ROWS ? n_h - ROWS + 1u : 1u; }
size_t Pmr171WsprUi_Bar(const um_pair_t **p) { *p = bar; return sizeof bar / sizeof bar[0]; }

/* the columns' x: the call after COLS, the grid, then dBm to the right edge under its heading */
static void cols(int *xc, int *xg)
{
    *xc = 4 + Pmr171Font_Width(COLS, F11);
    *xg = W - 4 - Pmr171Font_Width("dBm", F11) - 7 - Pmr171Font_Width("0000", F11);
}
static void strip(bool force)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char ck[6], b[40];
    const uint32_t hz = (uint32_t)df.tune_new;
    Pmr171MainView_ClockText(ck, sizeof ck);
    snprintf(b, sizeof b, "%lu.%06lu %s", (unsigned long)(hz / 1000000u), (unsigned long)(hz % 1000000u), ck);
    if (!force && strcmp(b, shown_strip) == 0)
        return;
    snprintf(shown_strip, sizeof shown_strip, "%s", b);
    rect(0, 0, W, 20, bg);
    int end = W - 4;   /* the clock at the right, as the main view's strip; each part stops short of it */
    if (ck[0])
    {
        (void)text(W - 4, 14, ck, col(c->dim), bg, F11, 2, W);
        end = W - 4 - Pmr171Font_Width(ck, F11) - 7;
    }
    int x = text(4, 14, "WSPR", col(c->amb), bg, F11, 0, end - 4) + 7;
    snprintf(b, sizeof b, "%lu.%06lu", (unsigned long)(hz / 1000000u), (unsigned long)(hz % 1000000u));   /* the dial, to the Hz */
    if (x < end) x = text(x, 14, b, col(c->fg), bg, F11, 0, end - x) + 7;
    if (x < end) (void)text(x, 14, "RX", col(c->fg), bg, F11, 0, end - x);
}
static void slot_bar(bool force)
{
    const mv_colours_t *c = C();
    const int w = (int)(W * in_slot() / SLOT_MS);
    if (!force && (uint16_t)w == shown_bar)
        return;
    rect(0, 20, w, 2, col(c->amb));
    rect(w, 20, W - w, 2, col(c->strip));
    shown_bar = (uint16_t)w;
}
void Pmr171WsprUi_List(uint8_t top)
{
    const mv_colours_t *c = C();
    if (c == NULL)
        return;
    const uint16_t bg = col(c->bg);
    int xc, xg;
    cols(&xc, &xg);
    const unsigned first = top < Pmr171WsprUi_Lines() ? top : Pmr171WsprUi_Lines() - 1u;
    char b[40], dt[8];
    for (unsigned i = 0; i < ROWS; i++)
    {
        const int y = 38 + (int)i * 16;
        const unsigned k = first + i;
        rect(0, y, W, 16, bg);
        if (k >= n_h)
        {
            if (k == 0) text(4, y + 13, "No decodes yet", col(c->dim), bg, F11, 0, W - 8);
            continue;
        }
        const row_t *r = &h[k];
        const int a = abs(r->dt10);
        snprintf(dt, sizeof dt, "%s%d.%d", r->dt10 < 0 ? "-" : "", a / 10, a % 10);
        snprintf(b, sizeof b, "%02u%02u %3d %4s %4u %2d", (unsigned)(r->min / 60u), (unsigned)(r->min % 60u), r->snr, dt, (unsigned)r->hz, r->drift);
        const uint16_t fg = k > 0 && r->min != h[0].min ? col(c->dim) : col(c->fg);   /* older slots dimmed */
        (void)text(4, y + 13, b, fg, bg, F11, 0, xc - 4);
        clip(xc, y + 13, r->call, col(c->fg), bg, F11, xg - 7 - xc);   /* six fit; a longer call or a <hash> ends in the mark */
        (void)text(xg, y + 13, r->grid, fg, bg, F11, 0, W - 4 - xg);
        snprintf(b, sizeof b, "%d", r->dbm);
        (void)text(W - 4, y + 13, b, fg, bg, F11, 2, W);
    }
}
static void status(bool force)
{
    const mv_colours_t *c = C();
    char st[24], b[48];
    const uint32_t left = (SLOT_MS - in_slot() + 999u) / 1000u;
    Pmr171Wspr_StatusText(st, sizeof st);
    snprintf(b, sizeof b, "next %lu:%02lu   %s   %u heard", (unsigned long)(left / 60u), (unsigned long)(left % 60u), st, (unsigned)n_h);
    if (!force && strcmp(b, shown_line) == 0)
        return;
    snprintf(shown_line, sizeof shown_line, "%s", b);
    const uint16_t bg = col(c->panel);
    if (force) rect(0, 208, W, 16, bg);   /* else the new text over the old, then the rest of the line */
    const int e = text(4, 220, b, col(c->dim), bg, F11, 0, W - 8);
    if (!force) rect(e, 208, W - e, 16, bg);
    line_n++;
}
void Pmr171WsprUi_Line(void) { if (C() != NULL) status(true); }
uint16_t Pmr171WsprUi_LineN(void) { return line_n; }
void Pmr171WsprUi_Draw(uint8_t top)
{
    const mv_colours_t *c = C();
    if (c == NULL)
        return;
    load();
    strip(true);
    slot_bar(true);
    Pmr171WsprUi_List(top);
    status(true);
    Pmr171WsprUi_Head();
}
void Pmr171WsprUi_Head(void)
{
    const mv_colours_t *c = C();
    if (c == NULL)
        return;
    rect(0, 22, W, 16, col(c->bg));
    int xc, xg;
    cols(&xc, &xg);
    (void)text(4, 35, "UTC   dB   dt   Hz dr", col(c->dim), col(c->bg), F11, 0, xc - 4);
    (void)text(xc, 35, "call", col(c->dim), col(c->bg), F11, 0, xg - 7 - xc);
    (void)text(xg, 35, "grid", col(c->dim), col(c->bg), F11, 0, W - xg);
    (void)text(W - 4, 35, "dBm", col(c->dim), col(c->bg), F11, 2, W);
}
void Pmr171WsprUi_Tick(uint8_t top, bool line)
{
    if (C() == NULL)
        return;
    strip(false);
    slot_bar(false);
    const uint8_t was = n_h;
    const uint32_t g = gen_l;
    load();
    if (gen_l != g || n_h != was)
        Pmr171WsprUi_List(top);
    if (line)
        status(false);
}

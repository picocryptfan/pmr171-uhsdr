/* PMR-171: JS8's own screen (the mockup's vJs8): the strip with the submode and the
 * slot, the last slot's decodes, the stations heard and the messages to our call.
 * Receive only: nothing here keys. P171 Mono, the main view's colours. */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "radio_management.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_js8_glue.h"
#include "pmr171_js8_ui.h"
#include "pmr171_font.h"
#include "mainview.h"
#include "js8_station.h"
#include <stdio.h>
#include <string.h>

#define W 320
#define F11  P171_FONT_14
#define F11B P171_FONT_14B
#define ROWS 10u       /* the decodes: tops 38 to 182, 16 px apart, as the FT8 view */
#define MAXL 48u
#define ACT_ROWS 5u    /* heard: tops 38 to 102, 16 px apart */
#define MSG_ROWS 4u    /* to us: tops 134 to 182, 16 px apart; each message its sender, then its text wrapped */

static const struct { const char *name; uint32_t ms; } SUB[4] = {
    { "Normal", 15000u }, { "Fast", 10000u }, { "Turbo", 6000u }, { "Slow", 30000u } };
static const um_pair_t bar[] = { { "knob", "pick" }, { "◀▶", "sort" }, { "MENU", "hold: apps" } };   /* receive only; the pairs as the main bar */

static char lt[MAXL][40];
static um_ft8_line_t ln[MAXL];
static uint8_t idx[MAXL], n_l, shown_s = 0xFFu, shown_sort = 0xFFu;
static uint16_t shown_bar = 0xFFFFu;
static uint32_t gen_l = 0xFFFFFFFFu;
static uint32_t shown_tx = 0xFFFFFFFFu;
/* the send's state as one number: 0 nothing sends; a change redraws the strip and the line */
static uint32_t tx_key(void)
{
    uint8_t r, f, n;
    const char *t;
    bool a;
    return Pmr171Js8_TxView(&r, &f, &n, &t, &a) ? 1u + r + ((uint32_t)f << 8) + ((uint32_t)n << 16) + (a ? 1u << 24 : 0u) : 0u;
}

static const mv_colours_t *C(void) { const mv_layout_t *m = Pmr171MainView_Layout(); return m ? m->col : NULL; }
static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }
static void rect(int x, int y, int w, int h, uint16_t c) { if (w > 0 && h > 0) UiLcdHy28_DrawFullRect((uint16_t)x, (uint16_t)y, (uint16_t)h, (uint16_t)w, c); }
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
/* as text(), but a row wider than maxw ends in a clip mark: drawn on purpose, so not lost */
static void clip(int x, int base, const char *t, uint16_t fg, uint16_t bg, uint8_t f, int maxw)
{
    char b[72];
    snprintf(b, sizeof b, "%s", t);
    size_t l = strlen(b);
    if (Pmr171Font_Width(b, f) > maxw)
    {
        const int room = maxw - Pmr171Font_Width("\u2026", f);
        while (l > 0 && Pmr171Font_Width(b, f) > room)
        {
            do { b[--l] = 0; } while (l > 0 && (b[l] & 0xC0) == 0x80);
        }
        while (l > 0 && b[l - 1u] == ' ') b[--l] = 0;
        snprintf(b + l, sizeof b - l, "\u2026");
    }
    (void)text(x, base, b, fg, bg, f, 0, maxw);
}
static int width_n(const char *s, size_t n, void *ctx)
{
    char b[72];
    if (n >= sizeof b) n = sizeof b - 1u;
    memcpy(b, s, n);
    b[n] = 0;
    return Pmr171Font_Width(b, *(const uint8_t *)ctx);
}

bool Pmr171Js8Ui_On(void) { return pmr171_ft8_mode >= JS8_MODE_FIRST && pmr171_ft8_mode < JS8_MODE_FIRST + 4u; }
static unsigned sub(void) { return Pmr171Js8Ui_On() ? pmr171_ft8_mode - JS8_MODE_FIRST : 0u; }
static um_slot_t slot_now(void)
{
    uint8_t clk;
    uint32_t utc, cyc;
    (void)Pmr171Ft8_State(&clk, &utc, &cyc);
    return um_ft8_slot((int64_t)utc, SUB[sub()].ms);
}
static void strip(const um_slot_t *sl, uint8_t sort)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char b[24];
    rect(0, 0, W, 20, bg);
    char ck[6];
    Pmr171MainView_ClockText(ck, sizeof ck);
    int end = W - 4;   /* the clock at the right, as the main view's strip; each part stops short of it */
    if (ck[0])
    {
        (void)text(W - 4, 14, ck, col(c->dim), bg, F11, 2, W);
        end = W - 4 - Pmr171Font_Width(ck, F11) - 7;
    }
    int x = text(4, 14, "JS8", col(c->amb), bg, F11, 0, W) + 7;
    x = text(x, 14, SUB[sub()].name, col(c->amb), bg, F11, 0, W) + 7;
    const uint32_t hz = (uint32_t)df.tune_new;
    snprintf(b, sizeof b, "%lu.%03lu", (unsigned long)(hz / 1000000u), (unsigned long)(hz / 1000u % 1000u));   /* MHz and kHz: room for the clock */
    x = text(x, 14, b, col(c->fg), bg, F11, 0, W) + 7;
    uint8_t run, fr, frs;
    const char *on_air;
    bool ar;
    const bool tx = Pmr171Js8_TxView(&run, &fr, &frs, &on_air, &ar);
    /* each part stops short of the clock, as the mockup's strip */
    if (tx)   /* the mark: red keyed, amber waiting for its slot; then frame n of m, in one colour and weight */
    {
        const uint16_t mk = col(run >= 2u ? c->red : c->amb);
        if (x < end) x = text(x, 14, "TX", mk, bg, F11, 0, end - x) + 7;
        snprintf(b, sizeof b, "%u/%u", (unsigned)fr, (unsigned)frs);
        if (x < end) x = text(x, 14, b, mk, bg, F11, 0, end - x) + 7;
    }
    else if (x < end)
        x = text(x, 14, "RX", col(c->fg), bg, F11, 0, end - x) + 7;
    snprintf(b, sizeof b, "%u s", (unsigned)sl->left_s);
    if (x < end) x = text(x, 14, b, col(c->dim), bg, F11, 0, end - x) + 7;
    if (tx && x < end && Pmr171Font_Width(on_air, F11) <= end - x)   /* the text on the air: in full on the bottom line; the sort shows in the list's order */
        (void)text(x, 14, on_air, col(c->fg), bg, F11, 0, end - x);
    shown_s = sl->left_s;
    shown_sort = sort;
}
static void progress(const um_slot_t *sl)
{
    const mv_colours_t *c = C();
    const int w = W * sl->permille / 1000;
    rect(0, 20, w, 2, col(c->amb));
    rect(w, 20, W - w, 2, col(c->strip));
    shown_bar = (uint16_t)w;
}
static void load(uint8_t sort)
{
    int n = 0;
    uint32_t g = 0;
    const struct js8_rx *d = Pmr171Js8_Decodes(&n, &g);
    gen_l = g;
    n_l = 0;
    for (int i = 0; d && i < n && n_l < MAXL; i++)
    {
        if (Pmr171Js8_Line(i, lt[n_l], sizeof lt[n_l]) < 0)
            continue;
        ln[n_l] = (um_ft8_line_t){ d[i].snr, d[i].hz, lt[n_l] };
        n_l++;
    }
    um_ft8_order(ln, n_l, sort, idx);
}
static char sel_full[64];   /* the selected row's text when the list clips it, shown in full on the bottom line; else empty */
static void list(uint8_t sel)
{
    char full[sizeof sel_full] = "";
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    if (n_l && sel >= n_l) sel = (uint8_t)(n_l - 1u);
    const unsigned first = sel >= ROWS ? sel - (ROWS - 1u) : 0u;
    const struct js8_station *st = Pmr171Js8_Station(NULL);
    const char *me = st && st->mycall[0] ? st->mycall : NULL;
    char b[64];
    for (unsigned i = 0; i < ROWS; i++)
    {
        const int y = 38 + (int)i * 16;
        const unsigned k = first + i;
        const bool on = k == sel && k < n_l;
        rect(0, y, 216, 16, on ? col(c->amb) : bg);
        if (k >= n_l)
        {
            if (k == 0) (void)text(4, y + 13, "No decodes yet", col(c->dim), bg, F11, 0, 210);
            continue;
        }
        const um_ft8_line_t *l = &ln[idx[k]];
        um_ft8_row(b, sizeof b, l);
        const bool mine = me && strstr(l->text, me) != NULL;
        const uint16_t fg = on ? bg : mine ? col(c->red) : strncmp(l->text, "CQ ", 3) == 0 ? col(c->amb) : col(c->fg);
        clip(4, y + 13, b, fg, on ? col(c->amb) : bg, on || mine ? F11B : F11, 210);   /* the columns fixed, the text to the pane's edge */
        if (on && Pmr171Font_Width(b, F11B) > 210)
            snprintf(full, sizeof full, "%s", l->text);
    }
    if (strcmp(full, sel_full) != 0)   /* the bottom line follows the selection: its text in full, or the hint back */
    {
        memcpy(sel_full, full, sizeof sel_full);
        Pmr171Js8Ui_Line();
    }
}
/* the right column: the stations heard, newest first, then the messages to us, newest first */
static void side(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    const struct js8_station *st = Pmr171Js8_Station(NULL);
    char b[24];
    rect(217, 22, W - 217, 186, bg);
    (void)text(221, 35, "Heard", col(c->dim), bg, F11, 0, W - 223);
    const int na = st ? st->nact : 0;
    uint8_t o[JS8_ACT_N];
    for (int i = 0; i < na; i++)
    {
        int j = i;
        for (; j > 0 && st->act[o[j - 1]].last_ms < st->act[i].last_ms; j--) o[j] = o[j - 1];
        o[j] = (uint8_t)i;
    }
    for (unsigned i = 0; i < ACT_ROWS && (int)i < na; i++)
    {
        const struct js8_heard *h = &st->act[o[i]];
        snprintf(b, sizeof b, "%d", (int)h->snr);
        (void)text(W - 4, 51 + (int)i * 16, b, col(c->dim), bg, F11, 2, W);
        (void)text(221, 51 + (int)i * 16, h->call, col(c->fg), bg, F11, 0, W - 257);
    }
    if (na == 0) (void)text(221, 51, "(none yet)", col(c->dim), bg, F11, 0, W - 223);
    snprintf(b, sizeof b, "To %s", st && st->mycall[0] ? st->mycall : "us");
    (void)text(221, 131, b, col(c->dim), bg, F11, 0, W - 223);
    const int nm = st ? st->ninbox : 0;
    uint8_t f = F11;
    unsigned row = 0;
    for (int i = 0; i < nm && row < MSG_ROWS; i++)
    {
        const struct js8_mail *m = &st->inbox[nm - 1 - i];
        const char *cmd = m->cmd >= 0 ? js8_cmd_name(m->cmd) : NULL;
        const char *t = m->text[0] ? m->text : cmd ? cmd + (cmd[0] == ' ') : "";
        um_span_t sp[MSG_ROWS];
        const unsigned nt = um_wrap(t, W - 223, width_n, &f, sp, MSG_ROWS);
        if (i > 0 && row + 1u + nt > MSG_ROWS) break;   /* an older message shows whole or not at all */
        (void)text(221, 147 + (int)row++ * 16, m->from, col(c->amb), bg, F11B, 0, W - 223);
        for (unsigned r = 0; r < nt && row < MSG_ROWS; r++, row++)
        {
            char b2[72];
            const int base = 147 + (int)row * 16;
            if (row == MSG_ROWS - 1u && r + 1u < nt)   /* the newest, longer than the pane: its last row clipped */
            {
                clip(221, base, t + sp[r].at, col(c->fg), bg, F11, W - 223);
                row = MSG_ROWS;
                break;
            }
            snprintf(b2, sizeof b2, "%.*s", (int)sp[r].n, t + sp[r].at);
            (void)text(221, base, b2, col(c->fg), bg, F11, 0, W - 223);
        }
    }
    if (nm == 0) (void)text(221, 147, "(none yet)", col(c->dim), bg, F11, 0, W - 223);
}

static uint16_t line_n;
uint16_t Pmr171Js8Ui_LineN(void) { return line_n; }
void Pmr171Js8Ui_Line(void)
{
    const mv_colours_t *c = C();
    line_n++;
    rect(0, 208, W, 16, col(c->panel));
    uint8_t run, fr, frs;
    const char *on_air;
    bool ar;
    if (Pmr171Js8_TxView(&run, &fr, &frs, &on_air, &ar))   /* the text on the air in full, AUTO for an automatic reply */
    {
        char b[16];
        snprintf(b, sizeof b, "%s %u/%u", ar ? "AUTO" : "TX", (unsigned)fr, (unsigned)frs);
        const int x = text(4, 220, b, col(run >= 2u ? c->red : c->amb), col(c->panel), F11B, 0, W - 8) + 7;
        (void)text(x, 220, on_air, col(c->fg), col(c->panel), F11B, 0, W - 4 - x);
        return;
    }
    if (sel_full[0])   /* the selected row, clipped in the list: its text in full, ending in a clip mark if longer still */
    {
        clip(4, 220, sel_full, col(c->fg), col(c->panel), F11B, W - 8);
        return;
    }
#ifdef PMR171_RX_ONLY
    (void)text(4, 220, "Receive only: no heartbeat or replies", col(c->dim), col(c->panel), F11B, 0, W - 8);
#else
    (void)text(4, 220, "Sends from the phone or laptop", col(c->dim), col(c->panel), F11B, 0, W - 8);
#endif
}
void Pmr171Js8Ui_Draw(uint8_t sel, uint8_t sort)
{
    const mv_colours_t *c = C();
    if (c == NULL)
        return;
    const um_slot_t sl = slot_now();
    shown_tx = tx_key();
    strip(&sl, sort);
    progress(&sl);
    (void)text(4, 35, " dB   Hz  text", col(c->dim), col(c->bg), F11, 0, 210);
    rect(216, 22, 1, 186, col(c->faint));
    load(sort);
    list(sel);
    side();
    Pmr171Js8Ui_Line();
}
unsigned Pmr171Js8Ui_Tick(uint8_t sel, uint8_t sort)
{
    if (C() == NULL)
        return n_l;
    const um_slot_t sl = slot_now();
    const uint32_t k = tx_key();
    if (sl.left_s != shown_s || sort != shown_sort || k != shown_tx) strip(&sl, sort);
    if (k != shown_tx) { shown_tx = k; Pmr171Js8Ui_Line(); }
    if ((uint16_t)(W * sl.permille / 1000) != shown_bar) progress(&sl);
    int n;
    uint32_t g;
    (void)Pmr171Js8_Decodes(&n, &g);
    if (g != gen_l)
    {
        load(sort);
        list(sel);
        side();
    }
    return n_l;
}
void Pmr171Js8Ui_List(uint8_t sel, uint8_t sort)
{
    if (C() == NULL)
        return;
    if (sort != shown_sort)
    {
        um_ft8_order(ln, n_l, sort, idx);
        const um_slot_t sl = slot_now();
        strip(&sl, sort);
    }
    list(sel);
}
unsigned Pmr171Js8Ui_Lines(void) { return n_l; }
size_t Pmr171Js8Ui_Bar(const um_pair_t **p) { *p = bar; return sizeof bar / sizeof bar[0]; }

/* PMR-171: WSPR receive (firmware/wspr), id 523's mode 7 (USB, the dial 1500 Hz below the
 * band's WSPR frequency). pmr171_ft8_glue.c opens it on the mode arena, so FT8, FT4 and JS8
 * wait while it holds it, and feeds it the tap's audio with UTC from fx_clock. The decode
 * runs a slice a main-loop pass (wspr_rx_step: the tables, a pass's peaks, or a candidate),
 * so the audio interrupt and the screen keep going; each slice is timed with the DWT cycle
 * counter into pmr171_wspr_time, read over SWD by its symbol. */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#include "arena.h"
#include "wspr.h"
#include "pmr171_wspr_glue.h"

#define WSPR_HITS 32u

volatile struct pmr171_wspr_time pmr171_wspr_time __attribute__((used));
static struct wspr_rx W;
static bool w_open, dec_on;
static uint32_t w_rate, w_div, w_acc_n;
static float w_acc;
static struct wspr_hit work[WSPR_HITS], shown[WSPR_HITS];
static int shown_n;
static uint32_t shown_gen, dec_t0, slice_cyc;
static uint64_t dec_cyc;

bool Pmr171Wspr_Open(struct arena *a, uint32_t rate)
{
    if (w_open || rate < WSPR_FS || rate % WSPR_FS) return false;
    if (wspr_rx_open(&W, a) != WSPR_OK) return false;
    w_open = true;
    w_rate = rate;
    w_div = rate / WSPR_FS;
    w_acc = 0.0f;
    w_acc_n = 0;
    dec_on = false;
    shown_n = 0;
    pmr171_wspr_time.magic = PMR171_WSPR_MAGIC;
    pmr171_wspr_time.bytes = (uint32_t)wspr_rx_bytes();
    return true;
}

void Pmr171Wspr_Close(void)
{
    if (w_open) wspr_rx_close(&W);
    w_open = false;
    dec_on = false;
}

bool Pmr171Wspr_IsOpen(void) { return w_open; }

/* to 12 kHz by averaging w_div samples (the band's 1.4-1.6 kHz is far below the fold) */
void Pmr171Wspr_Feed(const float *x, uint32_t n, int64_t utc_ms)
{
    if (!w_open) return;
    if (w_div == 1u) { (void)wspr_rx_feed(&W, x, n, utc_ms); return; }
    static float b[256];
    uint32_t m = 0, first = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (w_acc_n == 0u && m == 0u) first = i;
        w_acc += x[i];
        if (++w_acc_n < w_div) continue;
        b[m++] = w_acc / (float)w_div;
        w_acc = 0.0f;
        w_acc_n = 0;
        if (m == sizeof b / sizeof b[0] || i + 1u == n) {
            (void)wspr_rx_feed(&W, b, m, utc_ms + (int64_t)first * 1000 / (int64_t)w_rate);
            m = 0;
        }
    }
    if (m) (void)wspr_rx_feed(&W, b, m, utc_ms + (int64_t)first * 1000 / (int64_t)w_rate);
}

static uint32_t cyc_to(uint64_t c, uint32_t per_s) { return (uint32_t)(c * per_s / (SystemCoreClock ? SystemCoreClock : 1u)); }

void Pmr171Wspr_Run(bool tx)
{
    if (!w_open || tx || W.state != WSPR_RX_FULL) return;
    if (!dec_on) { dec_on = true; dec_t0 = HAL_GetTick(); dec_cyc = 0; slice_cyc = 0; }
    const uint32_t c0 = DWT->CYCCNT;
    const int r = wspr_rx_step(&W, work, (int)WSPR_HITS);
    const uint32_t dc = DWT->CYCCNT - c0;
    dec_cyc += dc;
    if (dc > slice_cyc) slice_cyc = dc;
    if (r < 0) return;
    volatile struct pmr171_wspr_time *t = &pmr171_wspr_time;
    t->last_ms = cyc_to(dec_cyc, 1000u);
    if (t->last_ms > t->worst_ms) t->worst_ms = t->last_ms;
    t->wall_ms = HAL_GetTick() - dec_t0;
    if (t->wall_ms > t->wall_worst_ms) t->wall_worst_ms = t->wall_ms;
    t->slice_us = cyc_to(slice_cyc, 1000000u);
    if (t->slice_us > t->slice_worst_us) t->slice_worst_us = t->slice_us;
    t->hits = (uint32_t)r;
    t->cand = W.cand;
    t->slots++;
    memcpy(shown, work, (size_t)r * sizeof shown[0]);
    shown_n = r;
    shown_gen++;
    dec_on = false;
}

const struct wspr_hit *Pmr171Wspr_Decodes(int *n, uint32_t *gen)
{
    *gen = shown_gen;
    *n = w_open ? shown_n : 0;
    return *n ? shown : NULL;
}

void Pmr171Wspr_StatusText(char *out, size_t cap)
{
    const uint32_t ms = pmr171_wspr_time.last_ms;
    if (dec_on) snprintf(out, cap, "decoding");
    else if (pmr171_wspr_time.slots) snprintf(out, cap, "decode %lu.%lu s", (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u / 100u));
    else snprintf(out, cap, "listening");
}

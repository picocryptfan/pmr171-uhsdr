/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: Olivia and Contestia receive (firmware/olivia). pmr171_ft8_glue.c opens it on the mode
 * arena when id 523 is 8 (OLIVIA), so FT8, FT4, JS8 and WSPR are off while it runs, and SSTV, WEFAX
 * or FreeDV holding the arena refuse its claim (a notice on the link, BUSY on the menu row). The
 * main loop drains the tap's ring (12 or 24 kHz) a pass at a time, resamples it to 8 kHz
 * (firmware/rsmp: polyphase, Blackman-windowed sinc, -6 dB at 3.8 kHz, 1.2 kHz transition, 110
 * taps at 24 kHz: 55 multiply-adds an output from 12 kHz, 110 from 24 kHz) and feeds the receiver;
 * nothing here runs in the audio interrupt. Each second of audio is timed with the DWT cycle
 * counter into pmr171_olivia_time. The text goes into the kbd-rx ring as TEXT source 8. */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#include "arena.h"
#include "olivia.h"
#include "rsmp.h"
#include "pmr171_kbdrx_glue.h"
#include "pmr171_olivia_glue.h"

uint8_t pmr171_olivia_pair = OLIVIA_PAIR_DEFAULT;
uint16_t pmr171_olivia_centre = OLIVIA_CENTRE_DEFAULT;
volatile struct pmr171_olivia_time pmr171_olivia_time __attribute__((used));

static const uint16_t pairs[8][2] = { {4,125}, {4,250}, {8,250}, {8,500}, {16,500}, {16,1000}, {32,1000}, {64,2000} };
static const char *const owners[] = { "", "FT8", "FT4", "WSPR", "FREEDV", "SSTV", "JS8", "WEFAX", "OLIVIA" };
static struct arena *Ar;
static struct ol_rx *O;
static struct rsmp S;
static uint8_t t_pair, refused;           /* the last start's settings and result */
static uint16_t t_centre;
static uint32_t t_rate, t_ms, samp;
static uint64_t cyc;

static void pair_of(uint8_t p, uint8_t *kind, uint16_t *tones, uint16_t *bw)
{
    if (p > OLIVIA_PAIR_MAX) p = OLIVIA_PAIR_DEFAULT;
    *kind = p >= 8u ? OL_CONTESTIA : OL_OLIVIA;
    *tones = pairs[p & 7u][0];
    *bw = pairs[p & 7u][1];
}

void Pmr171Olivia_Name(uint8_t pair, char *out, uint32_t cap)
{
    uint8_t k; uint16_t t, b;
    pair_of(pair, &k, &t, &b);
    snprintf(out, cap, "%s %u/%u", k == OL_CONTESTIA ? "CONTESTIA" : "OLIVIA", (unsigned)t, (unsigned)b);
}

/* main loop to the ring the audio interrupt also fills: the interrupt held off for each character */
static void put(uint8_t source, char c)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    Pmr171KbdRx_Char(source, c);
    __set_PRIMASK(pm);
}

static void notice(const char *s)
{
    while (*s) put(7u, *s++);
    put(7u, '\n');
}

uint8_t Pmr171Olivia_Open(struct arena *a, uint32_t rate)
{
    if (O) return OLIVIA_OK;
    const uint8_t was = refused;
    uint8_t k; uint16_t t, b;
    t_pair = pmr171_olivia_pair;
    t_centre = pmr171_olivia_centre;
    t_rate = rate;
    t_ms = HAL_GetTick();
    pair_of(t_pair, &k, &t, &b);
    enum arena_rc rc = ARENA_OK;
    char m[48];
    if (rsmp_init(&S, rate, OL_RATE, 3800.0f, 1200.0f)) {
        refused = OLIVIA_BAD_RATE;
        snprintf(m, sizeof m, "OLIVIA: TAP RATE %lu REFUSED", (unsigned long)rate);
    } else if ((O = ol_rx_open(a, ARENA_OLIVIA, k, t, b, (float)t_centre, 0u, &rc)) != NULL) {
        refused = OLIVIA_OK;
        Ar = a;
        samp = 0;
        cyc = 0;
        pmr171_olivia_time.magic = PMR171_OLIVIA_MAGIC;
        pmr171_olivia_time.bytes = (uint32_t)a->used;
        pmr171_olivia_time.cyc_last = 0;
        pmr171_olivia_time.seconds = 0;
        return OLIVIA_OK;
    } else if (rc == ARENA_OK) {
        refused = OLIVIA_BAD_PAIR;
        snprintf(m, sizeof m, "OLIVIA: %u/%u AT %u HZ REFUSED", (unsigned)t, (unsigned)b, (unsigned)t_centre);
    } else {
        refused = OLIVIA_BUSY;
        snprintf(m, sizeof m, "OLIVIA: MODE ARENA HELD BY %s", a->owner < sizeof owners / sizeof owners[0] ? owners[a->owner] : "?");
    }
    if (refused != was) notice(m);
    return refused;
}

void Pmr171Olivia_Close(void)
{
    if (O) (void)ol_rx_close(O);
    O = NULL;
    refused = OLIVIA_OK;
}

_Bool Pmr171Olivia_IsOpen(void) { return O != NULL; }
uint8_t Pmr171Olivia_Refused(void) { return refused; }

_Bool Pmr171Olivia_Stale(void) { return O && (pmr171_olivia_pair != t_pair || pmr171_olivia_centre != t_centre); }

_Bool Pmr171Olivia_Retry(void)
{
    return !O && (pmr171_olivia_pair != t_pair || pmr171_olivia_centre != t_centre
                  || (refused == OLIVIA_BUSY && HAL_GetTick() - t_ms >= 2000u));
}

void Pmr171Olivia_Feed(const float *x, uint32_t n)
{
    if (!O) return;
    static float b[264];                  /* 256 inputs from 12 kHz or more make at most 171 */
    const uint32_t c0 = DWT->CYCCNT;
    while (n) {
        const uint32_t k = n < 256u ? n : 256u;
        const uint32_t m = rsmp_run(&S, x, k, b, sizeof b / sizeof b[0]);
        ol_rx_feed(O, b, m);
        x += k;
        n -= k;
        samp += k;
    }
    cyc += DWT->CYCCNT - c0;
    if (samp >= t_rate) {
        const uint32_t c = (uint32_t)(cyc * t_rate / samp);
        pmr171_olivia_time.cyc_last = c;
        if (c > pmr171_olivia_time.cyc_max) pmr171_olivia_time.cyc_max = c;
        pmr171_olivia_time.seconds++;
        samp = 0;
        cyc = 0;
    }
}

void Pmr171Olivia_Run(void)
{
    if (!O) return;
    char t[32];
    const uint32_t n = ol_rx_read(O, t, sizeof t);
    for (uint32_t i = 0; i < n; i++)
        if (t[i]) put(OLIVIA_TEXT_SOURCE, t[i]);
}

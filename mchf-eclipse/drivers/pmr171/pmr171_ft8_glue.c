/*
 * PMR-171: FT8 and FT4 decoding on the radio, receive only (no fx_tx_ call here).
 * The mode arena lives in SRAM1 from 32 KiB, SRAM2 and SRAM3 (0x30008000-0x30047FFF,
 * the linker's .fxarena; nothing else goes there, tools/check-pmr171-layout.sh). The
 * audio interrupt copies the 12 kHz (or 24 kHz) USB audio into a ring; each main-loop
 * pass drains it into fx_feed, then runs one slice of a waiting decode and sends the list
 * to the links in parts. The clock: the link's UTC when it set one, else the RTC's time of
 * day when the board's RTC runs (ts.rtc_present), else the local clock alone.
 */
#include <string.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "cat_driver.h"
#include "arena.h"
#include "fx.h"
#include "fx_ring.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_ft8_glue.h"

#define FT8_SLICE   1u          /* candidates a pass after the search: host 1.4 ms at most (test_ft8 test_sliced);
                                   the search runs FX_SEARCH_ROWS rows a pass (test_search) */
#define FT8_DRAIN   2048u       /* samples a pass at most: 170 ms at 12 kHz */
#define FT8_PART    400u        /* FT8_LIST line bytes a frame */

uint8_t pmr171_ft8_mode = FT8_MODE_DEFAULT;

/* the mode arena: one region, one owner at a time (firmware/arena) */
uint8_t pmr171_fx_arena[256u * 1024u] __attribute__((section(".fxarena"), aligned(32)));
static struct arena A;
static bool a_ok;

static struct fx *E;
static uint8_t open_mode, fail_mode;
static uint32_t open_rate, fail_rate;
static struct fx_ring R;
static struct fx_level L;
static volatile bool tap_on;
static volatile uint32_t tap_rate, tap_seen;

/* the list being sent, a part a pass */
static bool list_pending;
static int list_i;

/* the clock: offsets from the local clock (HAL_GetTick) to UTC's time of day */
static bool rtc_ok, link_ok, rtc_seen;
static int64_t rtc_off, link_off;
static uint32_t rtc_tr;
static uint8_t rtc_edges;
/* the longest decode slice since FT8 or FT4 was turned on, DWT cycles (FT8_STATE) */
static uint32_t slice_max;

void Pmr171Ft8_AudioTap(const float *x, uint16_t n, uint32_t rate)
{
    tap_seen = rate;
    if (!tap_on || rate != tap_rate) return;
    fx_ring_push(&R, x, n, HAL_GetTick());
}

/* the RTC's seconds edge sets the offset; the largest of 64 edges is the one seen soonest */
static void clock_tick(uint32_t now)
{
    if (!ts.rtc_present) return;
    const uint32_t tr = RTC->TR & 0x007F7F7Fu;
    (void)RTC->DR;                                  /* reading TR locks the shadow registers until DR is read */
    if (!rtc_seen) { rtc_seen = true; rtc_tr = tr; return; }
    if (tr == rtc_tr) return;
    rtc_tr = tr;
    const uint32_t h = ((tr >> 20) & 3u) * 10u + ((tr >> 16) & 15u);
    const uint32_t m = ((tr >> 12) & 7u) * 10u + ((tr >> 8) & 15u);
    const uint32_t s = ((tr >> 4) & 7u) * 10u + (tr & 15u);
    const int64_t est = (int64_t)((h * 3600u + m * 60u + s) * 1000u) - (int64_t)now;
    if (!rtc_ok || est > rtc_off || rtc_edges == 0) rtc_off = est;
    rtc_ok = true;
    rtc_edges = (uint8_t)((rtc_edges + 1u) & 63u);
}

static uint8_t clock_src(int64_t *off)
{
    if (link_ok) { *off = link_off; return OPROTO_FT8_CLOCK_LINK; }
    if (rtc_ok) { *off = rtc_off; return OPROTO_FT8_CLOCK_RTC; }
    *off = 0;
    return OPROTO_FT8_CLOCK_LOCAL;
}

void Pmr171Ft8_SetMode(uint8_t mode) { pmr171_ft8_mode = mode <= FT8_MODE_MAX ? mode : 0u; }

void Pmr171Ft8_SetUtc(uint32_t utc_ms_of_day)
{
    link_off = (int64_t)utc_ms_of_day - (int64_t)HAL_GetTick();
    link_ok = true;
}

uint8_t Pmr171Ft8_State(uint8_t *clock, uint32_t *utc_ms_of_day, uint32_t *slice_cycles)
{
    *slice_cycles = slice_max;
    int64_t off;
    *clock = clock_src(&off);
    int64_t t = ((int64_t)HAL_GetTick() + off) % (int64_t)OPROTO_FT8_DAY_MS;
    *utc_ms_of_day = (uint32_t)(t < 0 ? t + OPROTO_FT8_DAY_MS : t);
    return pmr171_ft8_mode;
}

static void ft8_close(void)
{
    tap_on = false;
    if (E) fx_close(E);
    E = NULL;
    open_mode = 0;
    list_pending = false;
}

static void ft8_open(uint8_t mode, uint32_t rate)
{
    struct fx_cfg c;
    enum arena_rc rc;
    fx_cfg_default(&c, mode == 2u ? FX_FT4 : FX_FT8, rate);
    E = fx_open(&A, &c, &rc);
    if (!E) { fail_mode = mode; fail_rate = rate; return; }       /* not tried again until either changes */
    fail_mode = 0;
    open_mode = mode;
    open_rate = rate;
    fx_ring_init(&R, rate);
    L.ms = 0.0f;
    tap_rate = rate;
    list_pending = false;
    slice_max = 0;
}

/* one FT8_LIST part a pass; dropped when no link wants it */
static void push_part(void)
{
    static uint8_t lines[FT8_PART];
    int n;
    const struct fx_decode *l = fx_list(E, &n);
    size_t len = 0;
    int k = list_i;
    for (; k < n; k++) {
        const struct oproto_ft8_line x = { l[k].snr, l[k].kind, l[k].dt_cs, l[k].hz, (uint8_t)strlen(l[k].text), l[k].text };
        const size_t w = oproto_ft8_line_put(lines + len, sizeof lines - len, &x);
        if (!w) break;
        len += w;
    }
    const int64_t per_day = (int64_t)(OPROTO_FT8_DAY_MS / fx_period_ms(open_mode == 2u ? FX_FT4 : FX_FT8));
    const int64_t s = fx_list_slot(E) % per_day;
    struct oproto_msg m = { .type = OP_FT8_LIST };
    m.u.ft8_list.slot = (uint16_t)(s < 0 ? s + per_day : s);
    m.u.ft8_list.mode = open_mode;
    m.u.ft8_list.flags = k >= n ? OPROTO_FT8_LAST : 0u;
    m.u.ft8_list.n = (uint8_t)(k - list_i);
    m.u.ft8_list.len = (uint16_t)len;
    m.u.ft8_list.lines = lines;
    const int r = Pmr171Oproto_PushFt8(&m);
    if (r < 0) { list_pending = false; return; }
    if (r > 0) { list_i = k; list_pending = k < n; }
}

void Pmr171Ft8_Tick(void)
{
    const uint32_t now = HAL_GetTick();
    if (!a_ok) {                                    /* once, at boot: SRAM1, SRAM2 and SRAM3 clocks on, then the arena */
        RCC->AHB2ENR |= (1u << 29) | (1u << 30) | (1u << 31);
        (void)RCC->AHB2ENR;
        __DSB();
        a_ok = arena_init(&A, pmr171_fx_arena, sizeof pmr171_fx_arena) == ARENA_OK;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* the cycle counter, for the slice count (as the expander glue) */
        DWT->LAR = 0xC5ACCE55u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        if (!a_ok) return;
    }
    clock_tick(now);
    const uint8_t want = pmr171_ft8_mode <= FT8_MODE_MAX ? pmr171_ft8_mode : 0u;
    const uint32_t rate = tap_seen ? tap_seen : FX_RATE;
    if (E && (want != open_mode || rate != open_rate)) ft8_close();
    if (!want) fail_mode = 0;
    if (!E && want && !(want == fail_mode && rate == fail_rate)) ft8_open(want, rate);
    if (!E) return;

    int64_t off;
    clock_src(&off);
    fx_set_offset(E, off);
    /* TX on, or a key-up on its way (PTT, CAT, tune, a stop not yet done): no feed and no decode slice, so the
     * pass stays short while the PTT handler and the TX protection wait in this loop; the slot is dropped */
    const bool tx = ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req || ts.tune || CatDriver_CatPttActive();
    tap_on = !tx && ts.dmod_mode == DEMOD_USB;
    if (tx) fx_cut(E, (int64_t)now);
    static float blk[256];
    uint32_t total = 0, got;
    int64_t t;
    while (total < FT8_DRAIN && (got = fx_ring_pop(&R, blk, 256u, &t)) > 0) {
        total += got;
        if (tx) continue;                           /* no feed while sending: what waited is dropped */
        fx_level_apply(&L, blk, got, open_rate);
        fx_feed(E, blk, got, t);
    }
    if (!tx && (fx_poll(E, (int64_t)now, NULL) & FX_EV_DECODE)) {
        const uint32_t c0 = DWT->CYCCNT;
        const int r = fx_decode_step(E, FT8_SLICE);
        const uint32_t dc = DWT->CYCCNT - c0;
        if (dc > slice_max) slice_max = dc;
        if (r >= 0) { list_i = 0; list_pending = true; }
    }
    if (list_pending) push_part();
}

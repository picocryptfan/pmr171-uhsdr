/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 front panel keys: the six-line matrix and two direct keys, through
 * firmware/keys. Lines idle as inputs with pull-ups; only km_drive_low and
 * km_release change a line's direction, with constant ports and pins so the pin
 * check can resolve every store. The main tuning encoder is at the end: it stands
 * in for the timer UHSDR reads its dial from (drivers/ui/encoder/ui_rotary.c).
 */
#include <stddef.h>
#include "uhsdr_board.h"
#include "uhsdr_keypad.h"
#include "pmr171_full_pins.h"
#include "pmr171_keys_glue.h"
#include "keys.h"
#include "pmr171_fwupdate_glue.h"
#if defined(PMR171_CAT)
#include "pmr171_uikeys_glue.h"
#include "uikeys.h"
#endif
#include "ui_rotary.h"
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
#include "pmr171_chanui_glue.h"
#include "pmr171_uimodes_glue.h"   /* encoder-first: Pmr171UiModes_Up */
#endif

#define MODER_MASK(n)  (3ul << (2u * (n)))
#define MODER_OUT(n)   (1ul << (2u * (n)))
#define LINE_LOW(port, n)  do { (port)->BSRRH = (uint16_t)(1u << (n)); \
        (port)->MODER = ((port)->MODER & ~MODER_MASK(n)) | MODER_OUT(n); } while (0)
#define LINE_IN(port, n)   do { (port)->MODER &= ~MODER_MASK(n); } while (0)

static void km_drive_low(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: LINE_LOW(GPIOD, 13u); break;
    case 1: LINE_LOW(GPIOH, 6u); break;
    case 2: LINE_LOW(GPIOB, 4u); break;
    case 3: LINE_LOW(GPIOB, 3u); break;
    case 4: LINE_LOW(GPIOE, 5u); break;
    case 5: LINE_LOW(GPIOE, 4u); break;
    default: break;
    }
    for (volatile int i = 0; i < 20; i++) { } /* let the sense lines settle */
}

static void km_release(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: LINE_IN(GPIOD, 13u); break;
    case 1: LINE_IN(GPIOH, 6u); break;
    case 2: LINE_IN(GPIOB, 4u); break;
    case 3: LINE_IN(GPIOB, 3u); break;
    case 4: LINE_IN(GPIOE, 5u); break;
    case 5: LINE_IN(GPIOE, 4u); break;
    default: break;
    }
}

static int km_read(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: return (GPIOD->IDR & GPIO_PIN_13) != 0;
    case 1: return (GPIOH->IDR & GPIO_PIN_6) != 0;
    case 2: return (GPIOB->IDR & GPIO_PIN_4) != 0;
    case 3: return (GPIOB->IDR & GPIO_PIN_3) != 0;
    case 4: return (GPIOE->IDR & GPIO_PIN_5) != 0;
    case 5: return (GPIOE->IDR & GPIO_PIN_4) != 0;
    default: return 1;
    }
}

/* Direct inputs: 0 PC8 is not set up and reads as released. */
static int km_direct(void *ctx, unsigned input)
{
    (void)ctx;
    switch (input) {
    case 1: return (GPIOB->IDR & GPIO_PIN_2) == 0;
    case 2: return (GPIOG->IDR & GPIO_PIN_9) == 0;
    default: return 0;
    }
}

static const keys_hooks_t km_hooks = { km_drive_low, km_release, km_read, km_direct, 0 };
static keys_state_t km_state;
static keys_dbl_t km_dbl = { KEYS_NONE, 0 };   /* the double press (keys_double) */
static uint32_t km_phys;          /* the last scan's own keys, before the link's */
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
uint32_t Pmr171Oproto_LinkKeys(void);   /* pmr171_oproto_glue.c: KEY from the open protocol */
int32_t  Pmr171Oproto_LinkTurn(void);
#endif

uint32_t Pmr171Keys_Physical(void) { return km_phys; }
int Pmr171Keys_FromPanel(uint8_t code) { return keys_from_panel(&km_state, code); }
static uint32_t km_began;                           /* when km_began_code's latest press began */
static uint8_t km_began_code = KEYS_NONE, km_active = KEYS_NONE;
int Pmr171Keys_Began(uint8_t code, uint32_t *ms)
{
    if (code == KEYS_NONE || code != km_began_code)
        return 0;
    *ms = km_began;
    return 1;
}
static uint32_t km_last_tick;
volatile pmr171_knobdiag_t pmr171_knobdiag __attribute__((used)) = { .magic = PMR171_KNOBDIAG_MAGIC };
static keys_tap_t km_tap;          /* enc-step: written by the 1 kHz poll only, once km_enc_ready */
static keys_tapscan_t km_tapscan;  /* enc-step: written by Pmr171Keys_Scan only */
static volatile uint8_t km_enc_ready;   /* enc-step: set where the 1 kHz poll starts, below */
volatile pmr171_keylog_t pmr171_keylog __attribute__((used)) = { PMR171_KEYLOG_MAGIC, 0, 0, 0, 0 };
static uint32_t km_last_event;

/* Stock key code to UHSDR button: only names the trace backs (likely); the rest
 * stay unmapped until the SWD read with keys held. */
void Pmr171Keys_Init(void)
{
    GPIO_InitTypeDef g = { 0 };
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOD, &g);
    g.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOH, &g);
    g.Pin = GPIO_PIN_4 | GPIO_PIN_3 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_5 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOE, &g);
    g.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOG, &g);
    keys_init(&km_state);
    keys_dbl_init(&km_dbl);
    km_last_tick = HAL_GetTick();
}

/* rx-waterfall-2: MENU held while the radio powers on (one raw scan, no debounce): the
 * panel's writes stay at 8 MHz until the next power-on (ui_lcd_hy28.c) */
int Pmr171Keys_MenuHeldAtStart(void)
{
    Pmr171Keys_Init();
    const uint32_t bits = keys_scan_raw(&km_hooks, keys_pmr171_matrix, keys_pmr171_matrix_count,
                                        keys_pmr171_direct, KEYS_DIRECT);
    return ((bits >> KEY_MENU) | (bits >> KEY_KNOB)) & 1u;   /* MENU or the knob press */
}

/* The SWD key (tools/swd/run.py row key; keys.h keys_swd_step), for scripted device runs: one word at
 * a fixed address in SRAM4, in a cache line of its own that nothing else uses (the stock bootloader's
 * mark is at SRAM4's start, a line before). SWD access means the case is open and the probe is on the
 * board, which allows anything already: the word opens no way in beyond that. It is cleared at boot
 * (SRAM4 outlives a reset) and once taken, read once a key scan (the main loop's), and its key goes
 * in as the panel's own would. */
#define PMR171_SWD_KEY_ADDR 0x38000020u
static keys_swd_t km_swd;
static uint8_t km_swd_ready;

static uint32_t swd_key(uint16_t dt_ms)
{
    volatile uint32_t *w = (volatile uint32_t *)PMR171_SWD_KEY_ADDR;
    if (!km_swd_ready)
    {
        km_swd_ready = 1;
        *w = 0;
        SCB_CleanDCache_by_Addr((uint32_t *)PMR171_SWD_KEY_ADDR, 32);
    }
    SCB_InvalidateDCache_by_Addr((uint32_t *)PMR171_SWD_KEY_ADDR, 32);   /* the probe writes RAM, not the cache */
    int clear;
    const uint32_t bits = keys_swd_step(&km_swd, *w, &clear, &keys_default_timing, dt_ms);
    if (clear)
    {
        *w = 0;
        SCB_CleanDCache_by_Addr((uint32_t *)PMR171_SWD_KEY_ADDR, 32);
    }
    return bits;
}

static uint8_t km_link_scan;   /* review-fixes-2: PMR171_LINK_*, as the last scan left them */
uint8_t Pmr171Keys_LinkScan(void) { return km_link_scan; }

uint32_t Pmr171Keys_Scan(uint32_t *raw)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - km_last_tick;
    km_last_tick = now;
    uint32_t bits = keys_scan_raw(&km_hooks, keys_pmr171_matrix, keys_pmr171_matrix_count,
                                  keys_pmr171_direct, KEYS_DIRECT);
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    bits |= Pmr171UiKeys_MicRaw();     /* the hand mic's keys repeat panel keys (its PTT stays out) */
#endif
    km_phys = bits;
    int knob_fed = 0;
    if (km_enc_ready)   /* enc-step: the knob from the 1 kHz poll, held down until this scan has it */
    {
        const uint32_t seen = *(volatile uint32_t *)&km_tap.seen;
        const int lvl = *(volatile uint8_t *)&km_tap.level;
        knob_fed = keys_tap_level(&km_tapscan, seen, lvl, (int)((km_state.stable & km_state.panel) >> KEY_KNOB & 1u));
        bits = (bits & ~(1ul << KEY_KNOB)) | (uint32_t)knob_fed << KEY_KNOB;
    }
    uint32_t link = 0;
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    link = Pmr171Oproto_LinkKeys();    /* the same debounce, long press and channel mode as the panel's */
    if (Pmr171Update_Up())
        link = 0;                       /* the update's question: the radio's own keys only */
#endif
    /* the panel's LEFT takes control back: the link's keys stay out while it is down */
    const uint16_t step_ms = (uint16_t)(dt > 1000u ? 1000u : dt);
    bits |= swd_key(step_ms);           /* the SWD key, as the panel's own */
    km_state.repeat = 1ul << KEY_UP | 1ul << KEY_DOWN;   /* step on while held (the owner) */
    const uint32_t was_stable = km_state.stable;
    keys_event_t ev = keys_step_src(&km_state, &keys_default_timing, bits, link, 1ul << KEY_LEFT, step_ms);
    if (km_enc_ready)
    {
        const int rose = knob_fed && ((km_state.stable & ~was_stable) >> KEY_KNOB & 1u);
        keys_tap_took(&km_tapscan, rose, *(volatile uint8_t *)&km_tap.level);
        if (rose && km_state.active != KEY_KNOB)
            pmr171_knobdiag.busy++;   /* another key is followed: this press gives no event */
        pmr171_knobdiag.edges = *(volatile uint32_t *)&km_tap.seen;
        pmr171_knobdiag.held = km_tapscan.held;
        pmr171_knobdiag.fast = km_tapscan.drop_fast;
    }
    uint32_t dbl = 0;   /* the keys with a double action on the screen shown: every other key stays immediate */
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    if (!Pmr171ChanUi_OwnsKeys())
        dbl = Pmr171UiKeys_DoubleCodes();
#endif
    ev = keys_double(&km_dbl, &km_state, ev, dbl, KEYS_DOUBLE_MS, step_ms);
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    if (Pmr171Update_Up())
        ev = keys_panel_only(&km_state, ev);   /* a link's press, one held from before too, reaches nothing */
#endif
    if (km_state.active != km_active)   /* a new press is stable: it began a debounce time ago */
    {
        km_active = km_state.active;
        if (km_active != KEYS_NONE)
        {
            km_began_code = km_active;
            km_began = now - keys_default_timing.debounce_ms;
        }
    }
    if (ev.kind != KEYS_EV_NONE && ev.code < 32u)
    {
        pmr171_keylog.last = ev.code | (uint32_t)ev.kind << 8
                             | (uint32_t)(keys_from_panel(&km_state, ev.code) != 0) << 16;
        pmr171_keylog.seen |= 1ul << ev.code;
        pmr171_keylog.count++;
        const uint32_t held = km_state.held_ms, since = now - km_last_event;
        km_last_event = now;
        pmr171_keylog.timing = (held > 0xffffu ? 0xffffu : held) | (since > 0xffffu ? 0xffffu : since) << 16;
        if (ev.code == KEY_KNOB && ev.kind != KEYS_EV_REPEAT)
        {
            if (keys_from_panel(&km_state, ev.code)) pmr171_knobdiag.events++;
            else pmr171_knobdiag.link++;
        }
    }
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    /* Each event goes to one handler (uikeys.h uk_route): our map on the main screen and in
     * UHSDR's menu, or channel mode. UHSDR's own buttons get nothing. */
    const uint32_t stable = km_state.stable;
    const unsigned who = Pmr171ChanUi_Scanning() ? (unsigned)UK_S_SCAN
                       : Pmr171ChanUi_OwnsKeys() ? (Pmr171ChanUi_ListUp() ? (unsigned)UK_S_LIST : (unsigned)UK_S_CHAN)
                       : Pmr171UiKeys_Who(stable);
    const bool held = ev.kind == KEYS_EV_LONG || ev.kind == KEYS_EV_REPEAT;   /* a repeat acts as the hold */
    Pmr171UiKeys_FromLink(ev.kind != KEYS_EV_NONE && !keys_from_panel(&km_state, ev.code));
    const bool was_stop = ev.kind != KEYS_EV_NONE && Pmr171UiKeys_TxStop();   /* the key ended a carrier or FT8 run: nothing else */
    const int knob_panel = ev.kind != KEYS_EV_NONE && ev.code == KEY_KNOB && keys_from_panel(&km_state, ev.code);
    if (knob_panel && was_stop)
        pmr171_knobdiag.stop++;
    if (knob_panel && !was_stop)
        switch (uk_route(who, ev.code, held)) {
        case UK_R_CHAN: case UK_R_CHAN_MAP: pmr171_knobdiag.chan++; break;
        case UK_R_OURS: break;   /* counted at the queue (Pmr171UiKeys_Poll) */
        default: pmr171_knobdiag.other++; break;
        }
    if (ev.kind != KEYS_EV_NONE && !was_stop)
        switch (uk_route(who, ev.code, held)) {
        case UK_R_CHAN: Pmr171ChanUi_KeyEvent((uint8_t)ev.kind, ev.code); break;
        case UK_R_CHAN_MAP: Pmr171UiKeys_ChanKey(held, ev.code); break;
        case UK_R_OURS:
            if (ev.kind == KEYS_EV_DOUBLE) Pmr171UiKeys_Double(ev.code);
            else Pmr171UiKeys_Event(held, ev.code);
            break;
        default: break;   /* the rest do nothing */
        }
    Pmr171UiKeys_FromLink(false);
    {   /* review-fixes-2: a KEY_DONE waits for this (Pmr171Keys_LinkScan) */
        const int down = km_state.active != KEYS_NONE && !keys_from_panel(&km_state, km_state.active);
        const int wait = km_dbl.code != KEYS_NONE && !keys_from_panel(&km_state, km_dbl.code);
        km_link_scan = (uint8_t)((link || down || wait ? PMR171_LINK_BUSY : 0u)
                                 | (down && km_state.long_sent ? PMR171_LINK_LONG : 0u));
    }
#else
    (void)ev;
#endif
    /* UHSDR's raw key reads (UiDriver_IsButtonPressed, Keypad_IsKeyPressed) see no key:
     * every key is ours (legacy-keys). */
    if (raw)
        *raw = 0;
    return 0;
}

/* The encoder: a full-state decoder (firmware/keys), one step per detent (one whole
 * cycle of four states, rest A=1 B=1), fed by a 1 kHz poll from SysTick. The stock counts
 * at each A edge, +1 when A equals B, so a B-first turn counts up; sign -1 keeps that
 * (the decoder counts A-first up). */
#define ENC_SIGN              (-1)
static keys_quad_t km_enc;
static volatile uint8_t km_enc_ready;
static uint32_t km_enc_count;
static int32_t  km_link_steps;              /* link-keys: the link's turns for the dial, step for step (main loop) */
static volatile uint32_t km_det_ms;         /* dial-own: SysTick ms | 1 of the first detent not yet read, 0 none */
static uint32_t km_dial_t0;                 /* dial-own: that stamp, for detents read that went to the dial */
static keys_dial_t km_dial;                 /* dial-own: the dial's read (firmware/keys) */

volatile pmr171_linkdiag_t pmr171_linkdiag __attribute__((used)) = { .magic = 0x4C4B4431u };
static uint8_t lkd_applied, lkd_next;
static uint32_t lkd_pre, lkd_pass_ms;
void Pmr171LinkDiag_Clear(void)
{
    const uint32_t h = pmr171_linkdiag.hellos + 1u;
    volatile uint32_t *w = (volatile uint32_t *)&pmr171_linkdiag;
    for (size_t i = 0; i < offsetof(pmr171_linkdiag_t, dial_detents) / sizeof *w; i++)   /* dial-own: the boot counters kept */
        w[i] = 0;
    pmr171_linkdiag.magic = 0x4C4B4431u;
    pmr171_linkdiag.hellos = h;
}
void Pmr171LinkDiag_Max(volatile uint32_t *max, uint32_t t0)
{
    const uint32_t d = HAL_GetTick() - t0;
    if (d > *max)
        *max = d;
}
void Pmr171LinkDiag_Pass(void)
{
    const uint32_t now = HAL_GetTick();
    if (lkd_pass_ms != 0u)
    {
        Pmr171LinkDiag_Max(&pmr171_linkdiag.max_pass_ms, lkd_pass_ms);
        Pmr171LinkDiag_Max(&pmr171_linkdiag.boot_pass_ms, lkd_pass_ms);
    }
    lkd_pass_ms = now ? now : 1u;
}
void Pmr171LinkDiag_Block(unsigned phase, uint32_t tune_new, uint32_t tune_old, uint32_t ms)
{
    if (phase == 0u) {
        if (lkd_next) { pmr171_linkdiag.tune_next = tune_new; pmr171_linkdiag.old_next = tune_old; lkd_next = 0; }
        lkd_pre = tune_new;
        lkd_applied = 0;
    } else if (phase == 1u && lkd_applied) {
        pmr171_linkdiag.tune_pre = lkd_pre;
        pmr171_linkdiag.tune_check = tune_new;
    } else if (phase == 2u && lkd_applied) {
        pmr171_linkdiag.tune_post = tune_new;
        pmr171_linkdiag.old_post = tune_old;
        pmr171_linkdiag.block_ms = ms;
        if (ms > pmr171_linkdiag.max_block_ms) pmr171_linkdiag.max_block_ms = ms;
        lkd_next = 1;
        lkd_applied = 0;
    }
}

/* The only place PD4 is set up (tools/check-pmr171-pins.py); kept out of line so the
 * check sees it here. */
__attribute__((noinline)) void Pmr171Keys_EncoderInit(void)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Mode = GPIO_MODE_INPUT;
    g.Pin = PMR171_FULL_ENC_B_PIN;
    HAL_GPIO_Init(PMR171_FULL_ENC_B_PORT, &g);
#ifdef PMR171_FULL_PINS_NEGTEST
    g.Mode = GPIO_MODE_OUTPUT_PP;   /* the negative test: the pin check must catch this */
#else
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
#endif
    g.Pin = PMR171_FULL_ENC_A_PIN;
    HAL_GPIO_Init(PMR171_FULL_ENC_A_PORT, &g);
    keys_quad_init(&km_enc, (PMR171_FULL_ENC_A_PORT->IDR & PMR171_FULL_ENC_A_PIN) != 0,
                   (PMR171_FULL_ENC_B_PORT->IDR & PMR171_FULL_ENC_B_PIN) != 0, ENC_SIGN);
    keys_tap_init(&km_tap, (GPIOG->IDR & GPIO_PIN_9) == 0);   /* enc-step: before the poll feeds it */
    km_enc_ready = 1;
    /* EXTI 4 stays set up as the stock has it (the pin check), but its interrupt is left
     * off: the poll below is the one feed, so the decoder has one writer. */
}

/* From SysTick_Handler, every 1 ms: both levels, read together. A state lasts 2.5 ms
 * or more even at 10 ms a detent; bounce shorter than 1 ms is mostly never seen, and
 * what is seen cancels in the decoder. The name is the pin check's ENC_READ. */
__attribute__((noinline)) void Pmr171Keys_EncoderEdge(void)
{
    if (!km_enc_ready)
        return;
    uint32_t idr = PMR171_FULL_ENC_A_PORT->IDR;
    int a = (idr & PMR171_FULL_ENC_A_PIN) != 0;
    int b = (idr & PMR171_FULL_ENC_B_PIN) != 0;   /* same port: one read */
    const int32_t c0 = km_enc.count;
    keys_quad_feed(&km_enc, a, b);
    if (km_enc.count != c0 && km_det_ms == 0u)
        km_det_ms = HAL_GetTick() | 1u;   /* dial-own: | 1 so 0 means none (up to 1 ms early) */
    keys_tap_poll(&km_tap, (GPIOG->IDR & GPIO_PIN_9) == 0, keys_default_timing.debounce_ms);   /* enc-step: PG9, the knob press */
}

/* A running count as UHSDR's encoder timer gives it: USE_DETENTED_VALUE (4) counts per
 * detent, wrapping at ENCODER_RANGE. UiDriverEncoderRead skips changes under 4, so each
 * detent passes as one step; the count's sign sets the way. */
int32_t Pmr171Keys_LinkSteps(void) { const int32_t t = km_link_steps; km_link_steps = 0; if (t) lkd_applied = 1; return t; }
int32_t Pmr171Keys_LinkStepsLeft(void) { return km_link_steps; }

uint32_t Pmr171Keys_EncoderCount(void)
{
    if (!km_enc_ready)
        return 0;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    int32_t d = keys_quad_take(&km_enc);
    const uint32_t det_ms = km_det_ms;
    km_det_ms = 0u;
    __set_PRIMASK(pm);
    if (d)
        pmr171_linkdiag.dial_detents += (uint32_t)(d < 0 ? -d : d);   /* dial-own */
#if defined(PMR171_CAT) && defined(PMR171_BOARD)
    {
        const int32_t lt = Pmr171Oproto_LinkTurn();   /* KEY turns, + clockwise (the sign wants a device check) */
        int32_t l = Pmr171Update_Up() ? 0 : lt;      /* dropped while the update's question is up */
        if (lt) { pmr171_linkdiag.lt_turns++; pmr171_linkdiag.lt_steps += (uint32_t)(lt < 0 ? -lt : lt); if (!l) pmr171_linkdiag.drop_update++; }   /* encoder-first */
        int32_t s = d + l;
        if (!s) { if (l) pmr171_linkdiag.drop_cancel++; d = l = 0; }              /* a knob turn and a link turn that cancel: nothing */
        if (s && Pmr171ChanUi_OwnsKeys()) { if (l) pmr171_linkdiag.drop_chan++; Pmr171ChanUi_Turn(s); d = l = s = 0; }   /* channel mode steps channels */
        if (s && Pmr171UiKeys_TakeTurn(s)) {   /* the band list moves its row */
            if (l) { pmr171_linkdiag.drop_take++; pmr171_linkdiag.take_why = (Pmr171UiKeys_Covers() ? 1u : 0u) | (Pmr171UiModes_Up() ? 2u : 0u) | (ts.menu_mode ? 4u : 0u); }
            d = l = 0;
        }
        if (l) pmr171_linkdiag.to_dial++;
        km_link_steps += l;             /* link-keys: the dial takes these step for step (UiDriver_CheckFrequencyEncoder) */
    }
#endif
    if (d && km_dial_t0 == 0u)
        km_dial_t0 = det_ms;   /* dial-own: these reach the dial; timed to their LO write */
    km_enc_count += (uint32_t)(d * USE_DETENTED_VALUE);
    return km_enc_count & ENCODER_RANGE;
}

/* dial-own: the dial's read, ours (firmware/keys keys_dial_take) in place of UHSDR's sum of
 * changes: every detent of the read, a bounce back never a step back. */
int32_t Pmr171Keys_DialSteps(void)
{
    return keys_dial_take(&km_dial, Pmr171Keys_EncoderCount(), ENCODER_RANGE, USE_DETENTED_VALUE);
}

void Pmr171Keys_DialDone(int lo_written)
{
    const uint32_t t0 = km_dial_t0;
    if (t0 == 0u)
        return;
    km_dial_t0 = 0u;
    if (!lo_written)
        return;   /* dropped (TX, lock, the limit): not timed */
    const uint32_t ms = HAL_GetTick() - t0;
    pmr171_linkdiag.dial_timed++;
    pmr171_linkdiag.dial_last_ms = ms;
    if (ms > pmr171_linkdiag.dial_max_ms)
        pmr171_linkdiag.dial_max_ms = ms;
}

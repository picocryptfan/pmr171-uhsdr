/* The key slots over the config store. The store wipes its flash words once
 * written; keyslot wipes its records; the link wipes a KEY_SET's master in
 * its frame buffer (firmware/oproto). No master is kept anywhere else. */
#include "uhsdr_board.h"     /* first: UHSDR's own bool and the chip family, before uhsdr_flash.h */
#include "pmr171_crypt_glue.h"
#include <string.h>
#include "uhsdr_flash.h"
#include "uhsdr_rtc.h"         /* UHSDR headers before the firmware ones, which take <stdbool.h> */
#include "oproto.h"
#include "cryptlink.h"
#include "hopsync.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_hop_glue.h"
#include "pmr171_crypt_clear.h"

static int key_put(void *ctx, uint8_t slot, const uint8_t rec[KEYSLOT_REC])
{
    (void)ctx;
    return Pmr171Flash_KeyPut(slot, rec);
}

static int key_get(void *ctx, uint8_t slot, uint8_t rec[KEYSLOT_REC])
{
    (void)ctx;
    return Pmr171Flash_KeyGet(slot, rec);
}

static const struct keyslot_io key_io = { key_put, key_get, 0 };

const struct keyslot_io *Pmr171Crypt_Io(void) { return &key_io; }

uint8_t pmr171_crypt_on = CRYPT_ON_DEFAULT, pmr171_crypt_slot = CRYPT_SLOT_DEFAULT, pmr171_crypt_rx = CRYPT_RX_DEFAULT;
uint8_t pmr171_crypt_own = CRYPT_OWN_DEFAULT, pmr171_crypt_target = CRYPT_TARGET_DEFAULT;

static struct cryptlink C;
static bool up;
static hs_clock_t clk;                          /* the one time base: TIME_SET, the RTC (and the hop glue later) */

extern volatile uint64_t pmr171_ms64;          /* SysTick's ms count (stm32h7xx_it.c): never wraps */

static uint64_t tick_us(void)                   /* the one tick of the crypt and hop glue, in us; safe in the hop ISR */
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();                            /* SysTick can't land between the two halves */
    const uint64_t ms = pmr171_ms64;
    __set_PRIMASK(pm);
    return ms * 1000ull;
}

void Pmr171Crypt_RtcSet(void)
{
#if defined(STM32H7)
    if (!ts.rtc_present) return;
    RTC_TimeTypeDef t;
    RTC_DateTypeDef d;
    Rtc_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);   /* after the time: frees the shadow registers */
    if (d.Year < 26u) return;                     /* before 2026: never set */
    const uint64_t ms = cryptlink_unix_ms(2000u + d.Year, d.Month, d.Date, t.Hours, t.Minutes, t.Seconds);
    __disable_irq();   /* the hop tick reads the clock */
    if (ms) (void)hs_rtc_set(&clk, ms, tick_us());
    __enable_irq();
#endif
}

void Pmr171Crypt_TimeSet(uint64_t utc_ms, uint16_t rtt_ms)
{
    __disable_irq();   /* the hop tick reads the clock */
    (void)hs_time_set(&clk, utc_ms, rtt_ms, tick_us());
    __enable_irq();
}

/* The RNG: HSI48 its clock, then RNGEN; a clock that never starts shows as an RNG fault
 * (rng_h7_read32), so a sealed send is refused, never sent with a weak session. */
static void rng_on(void)
{
#if defined(STM32H7)
    __HAL_RCC_HSI48_ENABLE();
    for (uint32_t i = 0; i < 100000u && !__HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY); i++) {}
    __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
    __HAL_RCC_RNG_CLK_ENABLE();
    ((struct rng_h7_regs *)RNG_H7_BASE)->cr |= RNG_H7_CR_RNGEN;
#endif
}

static struct cryptlink *cl_get(void)
{
    if (!up) {
        static const struct rng_port port = { rng_h7_read32, (void *)RNG_H7_BASE };
        rng_on();
        hs_init(&clk, pmr171_hop_time, hop_rate_ok(pmr171_hop_rate) ? pmr171_hop_rate : HOP_DEF_RATE, pmr171_hop_hold);   /* the Hop time and Hop hold rows */
        cryptlink_init(&C, &port);
        (void)cryptlink_keys_reload(&C, &key_io);
        up = true;
        Pmr171Crypt_RtcSet();                   /* the RTC at start-up */
    }
    const struct cryptlink_cfg cfg = { pmr171_crypt_on, pmr171_crypt_slot, pmr171_crypt_rx, pmr171_crypt_own, pmr171_crypt_target };
    cryptlink_config(&C, &cfg);
    return &C;
}

hs_clock_t *Pmr171Crypt_Clock(void) { (void)cl_get(); return &clk; }
uint64_t Pmr171Crypt_TickUs(void) { return tick_us(); }

void Pmr171Crypt_KeysChanged(void)
{
    Pmr171Hop_Changed();                        /* the hop key comes from the Crypt key's slot */
    (void)cryptlink_keys_reload(cl_get(), &key_io);
}

uint16_t Pmr171Crypt_Seal(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint8_t *err)
{
    const int r = cryptlink_send(cl_get(), f, n, out, max);
    if (r > 0) { *err = 0; return (uint16_t)r; }
    *err = r == CL_REFUSED_LEN ? OPE_BAD_VALUE : OPE_TX_REFUSED;
    return 0;
}

static const char *clear_why;                   /* the last sender refused with Crypt on */
static uint32_t clear_at;                       /* HAL ms of it, | 1: the strip shows it 3 s */
uint32_t pmr171_crypt_clear_refused;

int Pmr171Crypt_ClearRefuse(const char *why)
{
    if (!pmr171_crypt_on) return 0;
    clear_why = why;
    clear_at = HAL_GetTick() | 1u;
    pmr171_crypt_clear_refused++;
    return 1;
}

void Pmr171Crypt_Words(char *lock, size_t nl, char *rx, size_t nr)
{
    struct cryptlink_state s;
    memset(&s, 0, sizeof s);
    cryptlink_state(cl_get(), &s);
    cryptlink_words(&s, lock, nl, rx, nr);
    if (clear_at && HAL_GetTick() - clear_at < 3000u && nl) snprintf(lock, nl, "%s", clear_why);
    else clear_at = 0;
}

void Pmr171Crypt_Tick(void)
{
    static struct cryptlink_state was;
    static uint8_t links;
    struct cryptlink *const c = cl_get();
    const uint64_t now = tick_us();
    uint64_t utc = 0;
    const int trusted = hs_utc_trusted(&clk, now, &utc);
    cryptlink_clock(c, trusted, utc);           /* no trusted time: 0, the window alone */
    struct cryptlink_state s;
    memset(&s, 0, sizeof s);
    cryptlink_state(c, &s);
    uint8_t l = 0;
    for (int p = 0; p < 2; p++) l |= (uint8_t)((Pmr171Oproto_LinkState(p, NULL) & 3) << (2 * p));
    const bool fresh = (l & (uint8_t)~links) != 0u;   /* a HELLO, or control taken */
    links = l;
    struct oproto_msg m;
    if (fresh || memcmp(&s, &was, sizeof s)) {
        memset(&m, 0, sizeof m);
        m.type = OP_CRYPT_STATE;
        m.u.crypt_state.on = s.on;
        m.u.crypt_state.slot = (uint8_t)(s.slot - 1u);   /* 0-3 on the link */
        m.u.crypt_state.id = s.id;
        m.u.crypt_state.last = s.last;
        m.u.crypt_state.last_id = s.last_id;
        m.u.crypt_state.last_own = s.last_own;
        m.u.crypt_state.bad_tags = s.bad_tags;
        m.u.crypt_state.replays = s.replays;
        if (Pmr171Oproto_PushAll(&m) != 0) was = s;      /* no room: again next pass */
    }
    Pmr171Hop_Poll(fresh);                      /* HOP_STATE: on change, HELLO and taking control (hop glue) */
}

int Pmr171Crypt_Open(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint16_t *outn)
{
    size_t on = 0;
    uint8_t kind = 0;
    const int r = cryptlink_recv(cl_get(), f, n, out, max, &on, &kind);
    *outn = (uint16_t)on;
    return r == CL_RX_PASS;
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the fault handlers. Before this, a fault looped at `b .` with every
 * output as it was: in TX the PA bias (DAC1) and expander 2's bits 3 and 4 stayed
 * on and the SAI DMA kept running, so the radio stayed keyed with no watchdog.
 * Now the IWDG starts first at about 0.5 s (a fault inside this path locks the core
 * up; the watchdog still resets it), is stretched to about 32 s once TX is off, and
 * the next boot refreshes it (Pmr171Fault_WdgBoot, every stage and main-loop pass), so it can't restart the radio in a loop; the TX path drops in the TX protection's unkey order
 * (Pmr171TxProtect_FaultOff: bit-banged I2C, no tick needed), and the MCU resets.
 * Three words in the DTCM, which neither the bootloader nor this image links and
 * which is never cached, count faults before the boot is done.
 */
#include "uhsdr_board.h"
#include "pmr171_fault.h"
#include "pmr171_power_glue.h"          /* pmr171_diag.rcc_rsr: Pmr171Power_HoldEarly's copy of RCC_RSR */
#include "pmr171_txprotect_glue.h"

#define FAULT_WORDS ((volatile uint32_t *)0x2001FF00u)
#define FAULT_MAGIC 0x464C5431u
#define FAULT_MAX   99u           /* the count stops here: count_get reads 100 or more as no count */

static bool boot_done;

#define WDG_MAGIC 0x31474457u      /* "WDG1" in FAULT_WORDS[3]: the fault path started the IWDG */
#define WDG_WAIT  200000u          /* cap on a register update wait (it takes about 5 LSI periods) */
#define WDG_LONG  6u               /* prescaler /256, reload 0xFFF: about 32 s at 32 kHz */
/* The refresh key, written at every boot, stage and main-loop pass with or without the mark:
 * 0xAAAA only reloads the counter, and only 0xCCCC starts the IWDG (RM0433, IWDG key register;
 * the HAL's IWDG_KEY_RELOAD and IWDG_KEY_ENABLE), so it does nothing while the IWDG is stopped.
 * Only Pmr171Fault_Reset writes the start key. */
#define WDG_KICK() (IWDG1->KR = 0xAAAAu)

#define HB_WORDS  ((volatile uint32_t *)0x20000000u)  /* the heartbeat, see pmr171_fault.h */
#define HB_MAGIC  0x31373150u                         /* "P171" in memory order */
#define HB_FAULT  0xFA17FA17u
static const uint32_t *fault_frame;                   /* set by Pmr171Fault_Record */

/* A load whose bus fault is ignored: the words hold no valid ECC after a power-on. */
static uint32_t guarded_read(volatile uint32_t *p)
{
    __disable_fault_irq();
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    const uint32_t v = *p;
    __DSB();
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __DSB();
    __ISB();
    SCB->CFSR = SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk;
    __enable_fault_irq();
    return v;
}

static uint32_t count_get(void)
{
    const uint32_t m = guarded_read(&FAULT_WORDS[0]), n = guarded_read(&FAULT_WORDS[1]), c = guarded_read(&FAULT_WORDS[2]);
    return m == FAULT_MAGIC && n == ~c && n <= FAULT_MAX ? n : 0u;
}

/* store-v2-fix 1: FAULT_WORDS[4] marks the store's boot code running; [5] and [6] count the
 * faults that hit inside it before the boot was done (valid with the count's magic in [0]) */
#define STORE_MARK 0x53544F52u
#define STORE_MARK_LATE 0x5354524Cu   /* store-v2-fix-5: set after the boot got through, never counted */
static uint32_t store_get(void)
{
    const uint32_t m = guarded_read(&FAULT_WORDS[0]), n = guarded_read(&FAULT_WORDS[5]), c = guarded_read(&FAULT_WORDS[6]);
    return m == FAULT_MAGIC && n == ~c && n <= FAULT_MAX ? n : 0u;
}
static void store_set(uint32_t n)
{
    FAULT_WORDS[5] = n;
    FAULT_WORDS[6] = ~n;
    __DSB();
}
static void count_set(uint32_t n)
{
    FAULT_WORDS[0] = FAULT_MAGIC;
    FAULT_WORDS[1] = n;
    FAULT_WORDS[2] = ~n;
    __DSB();
}

/* A stacked frame word, or 0xFFFFFFFF when the frame is not in RAM (a bad stack). */
static uint32_t frame_word(const uint32_t *frame, unsigned i)
{
    const uintptr_t a = (uintptr_t)&frame[i];
    const bool ram = (a >= 0x20000000u && a < 0x20020000u) || (a >= 0x24000000u && a < 0x24080000u)
            || (a >= 0x30000000u && a < 0x30048000u) || (a >= 0x38000000u && a < 0x38010000u);
    return frame != NULL && (a & 3u) == 0 && ram ? guarded_read((volatile uint32_t *)a) : 0xFFFFFFFFu;
}

/* The IWDG's prescaler with the longest reload, after any update under way (capped). */
static void wdg_set(uint32_t pr)
{
    for (uint32_t i = 0; i < WDG_WAIT && (IWDG1->SR & 3u) != 0; i++)
    {
        __NOP();
    }
    IWDG1->KR = 0x5555u;
    IWDG1->PR = pr;
    IWDG1->RLR = 0xFFFu;
    for (uint32_t i = 0; i < WDG_WAIT && (IWDG1->SR & 3u) != 0; i++)
    {
        __NOP();
    }
    WDG_KICK();
}

void Pmr171Fault_WdgBoot(void)
{
    WDG_KICK();                           /* what is left of the fault path's timeout, if it runs */
    /* store-v2-fix-5 5: a boot's mark still set at a watchdog reset is a hang in the store (or the fault
     * path stopped before its count): counted as a store fault. The fault path clears the mark before
     * its own count, so nothing is counted twice. The reset flags are then removed (RMVF, the one
     * writable bit), so an older reset's flag can't count a later mark. */
    /* store-v3-fix-3 3: main's Pmr171Power_HoldEarly keeps RCC_RSR in pmr171_diag and clears the flags
     * before this runs, so its copy is read too (zero from start-up when HoldEarly hasn't run) */
    const bool hang = ((RCC->RSR | pmr171_diag.rcc_rsr) & RCC_RSR_IWDG1RSTF) != 0u
                      && guarded_read(&FAULT_WORDS[4]) == STORE_MARK;
    RCC->RSR = RCC_RSR_RMVF;
    RCC->RSR = 0u;
    FAULT_WORDS[4] = 0u;                  /* store-v2-fix-3 2: the mark is not this boot's */
    if (hang)
    {
        const uint32_t sn = store_get();
        count_set(count_get());           /* the magic store_get needs, the count as it reads */
        store_set(sn < FAULT_MAX ? sn + 1u : sn);
    }
    if (guarded_read(&FAULT_WORDS[3]) == WDG_MAGIC)
    {
        wdg_set(WDG_LONG);                /* the fault path started it: about 32 s from here */
    }
}

/* The stall watchdog (watchdog-1): from the boot's first step, about 32 s, refreshed only by
 * WdgKick. A main loop held up (an interrupt storm, a hang) restarts the radio by itself. */
void Pmr171Fault_WdgStart(void)
{
#ifndef PMR171_RX_ONLY
    IWDG1->KR = 0xCCCCu;                  /* LSI on and the count running, at the reset's 0.5 s */
    wdg_set(WDG_LONG);                    /* then about 32 s, and a refresh */
#endif
}

/* Thread mode only: an interrupt (a storm) never feeds it, only the boot stages, the main
 * loop's pass and the flash steps it calls. */
void Pmr171Fault_WdgKick(void)
{
    if (__get_IPSR() == 0u)
    {
        WDG_KICK();
    }
}

void Pmr171Fault_Reset(void)
{
#ifndef PMR171_RX_ONLY
    FAULT_WORDS[3] = WDG_MAGIC;           /* the next boot finds the watchdog by this */
    IWDG1->KR = 0x5555u;                  /* about 0.5 s, even if a boot stretched it while stopped */
    IWDG1->PR = 0u;
    IWDG1->RLR = 0xFFFu;
    IWDG1->KR = 0xCCCCu;                  /* the watchdog first */
#endif
    /* PMR171_RX_ONLY: no watchdog. Nothing can stay keyed, and a lock-up in this path
     * then waits for SWD or a power cycle instead of restarting the radio in a loop. */
    Pmr171TxProtect_FaultOff();           /* then TX off: PA bias 0, TX path off, expander 2 bits 3 and 4 */
    if (fault_frame != NULL)              /* the record's PC and LR, read once TX is off */
    {
        HB_WORDS[5] = frame_word(fault_frame, 6);
        HB_WORDS[6] = frame_word(fault_frame, 5);
    }
#ifndef PMR171_RX_ONLY
    wdg_set(WDG_LONG);                    /* TX is off: time for the bootloader and the boot */
#endif
    const uint32_t n = count_get(), sn = store_get();
    /* store-v2-fix-5 3: the store's own code runs in thread mode; a fault in an interrupt (stacked
     * xPSR's exception number not 0) is not the store's. No frame read: not known, counted as before. */
    const uint32_t xpsr = frame_word(fault_frame, 7);
    const bool thread = xpsr == 0xFFFFFFFFu || (xpsr & 0x1FFu) == 0u;
    const bool in_store = thread && guarded_read(&FAULT_WORDS[4]) == STORE_MARK;
    FAULT_WORDS[4] = 0u;
    store_set(!boot_done && in_store ? (sn < FAULT_MAX ? sn + 1u : sn) : sn);
    count_set(!boot_done ? (n < FAULT_MAX ? n + 1u : n) : n >= PMR171_FAULTS_CLOSE ? n : 0u);
    NVIC_SystemReset();
    for (;;)                              /* the reset is pending; never return to the fault */
    {
        __NOP();
    }
}

void Pmr171Fault_BootDone(void)
{
    boot_done = true;
    store_set(0u);                        /* a boot that got through: the next reset tries the store again */
    if (count_get() < PMR171_FAULTS_CLOSE)
        count_set(0);
}
uint32_t Pmr171Fault_StoreFaults(void)
{
    return store_get();
}
void Pmr171Fault_StoreClear(void)
{
    store_set(0u);                        /* store-v2-fix-3 5: Reset store, before its restart */
}
void Pmr171Fault_StoreBegin(void)
{
    FAULT_WORDS[4] = boot_done ? STORE_MARK_LATE : STORE_MARK;
    __DSB();
}
void Pmr171Fault_StoreEnd(void)
{
    FAULT_WORDS[4] = 0u;
    __DSB();
}

#ifndef FAULT_SRC  /* not in firmware/test/test_fault.c: its stubs have no HFSR, BFAR or tick */
/* used: only the fault entries' asm branches here, which LTO does not see */
__attribute__((used)) void Pmr171Fault_Record(const uint32_t *frame)
{
    /* the entry wrote the marker, CFSR, HFSR, BFAR and IPSR, and PC and LR as unknown */
    fault_frame = frame;
    Pmr171Fault_Reset();
}


void Pmr171Hb_Start(void)
{
    Pmr171Fault_WdgBoot();
    Pmr171Fault_WdgStart();
    const bool keep = guarded_read(&HB_WORDS[0]) == HB_MAGIC && guarded_read(&HB_WORDS[4]) == HB_FAULT;
    HB_WORDS[1] = PMR171_HB_STAGE_HAL;
    HB_WORDS[2] = 0;
    HB_WORDS[3] = 0;
    if (!keep)
    {
        for (unsigned i = 4; i < 11; i++)
        {
            HB_WORDS[i] = 0;
        }
    }
    HB_WORDS[0] = HB_MAGIC;
    __DSB();
}

void Pmr171Hb_Stage(uint32_t stage)
{
    HB_WORDS[1] = stage;
    __DSB();
    Pmr171Fault_WdgKick();
}

void Pmr171Hb_Loop(void)
{
    HB_WORDS[2] = HB_WORDS[2] + 1u;
    HB_WORDS[3] = HAL_GetTick();
    Pmr171Fault_WdgKick();
}
#endif

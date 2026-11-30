/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the fault handlers. Before this, a fault looped at `b .` with every
 * output as it was: in TX the PA bias (DAC1) and expander 2's bits 3 and 4 stayed
 * on and the SAI DMA kept running, so the radio stayed keyed with no watchdog.
 * Now the IWDG starts first (a fault inside this path locks the core up; the
 * watchdog still resets it), the TX path drops in the TX protection's unkey order
 * (Pmr171TxProtect_FaultOff: bit-banged I2C, no tick needed), and the MCU resets.
 * Three words in the DTCM, which neither the bootloader nor this image links and
 * which is never cached, count faults before the boot is done.
 */
#include "uhsdr_board.h"
#include "pmr171_fault.h"
#include "pmr171_txprotect_glue.h"
#include "stm32h7xx_it.h"

#define FAULT_WORDS ((volatile uint32_t *)0x2001FF00u)
#define FAULT_MAGIC 0x464C5431u
#define FAULT_MAX   99u           /* the count stops here: count_get reads 100 or more as no count */

static bool boot_done;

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
    const uint32_t a = (uint32_t)&frame[i];
    const bool ram = (a >= 0x20000000u && a < 0x20020000u) || (a >= 0x24000000u && a < 0x24080000u)
            || (a >= 0x30000000u && a < 0x30048000u) || (a >= 0x38000000u && a < 0x38010000u);
    return frame != NULL && (a & 3u) == 0 && ram ? guarded_read((volatile uint32_t *)a) : 0xFFFFFFFFu;
}

void Pmr171Fault_Reset(void)
{
#ifndef PMR171_RX_ONLY
    IWDG1->KR = 0xCCCCu;                  /* the watchdog first: about 0.5 s at its reset values */
#endif
    /* PMR171_RX_ONLY: no watchdog. Nothing can stay keyed, and a lock-up in this path
     * then waits for SWD or a power cycle instead of restarting the radio in a loop. */
    Pmr171TxProtect_FaultOff();           /* then TX off: PA bias 0, TX path off, expander 2 bits 3 and 4 */
    if (fault_frame != NULL)              /* the record's PC and LR, read once TX is off */
    {
        HB_WORDS[5] = frame_word(fault_frame, 6);
        HB_WORDS[6] = frame_word(fault_frame, 5);
    }
    const uint32_t n = count_get();
    count_set(!boot_done ? (n < FAULT_MAX ? n + 1u : n) : n >= PMR171_FAULTS_CLOSE ? n : 0u);
    NVIC_SystemReset();
    for (;;)                              /* the reset is pending; never return to the fault */
    {
        __NOP();
    }
}

uint32_t Pmr171Fault_BootFaults(void)
{
    return count_get();
}

void Pmr171Fault_BootDone(void)
{
    boot_done = true;
    if (count_get() < PMR171_FAULTS_CLOSE)
        count_set(0);
}

void Pmr171Fault_Record(const uint32_t *frame)
{
    HB_WORDS[7] = SCB->CFSR;
    HB_WORDS[8] = SCB->HFSR;
    HB_WORDS[9] = SCB->BFAR;
    HB_WORDS[5] = HB_WORDS[6] = 0xFFFFFFFFu;
    HB_WORDS[4] = HB_FAULT;
    __DSB();
    fault_frame = frame;
    Pmr171Fault_Reset();
}

/* The fault vectors: pass the stacked frame (MSP or PSP, from EXC_RETURN bit 2) to
 * Pmr171Fault_Record. stm32h7xx_it.c's handlers are renamed *C and unused. */
#define PMR171_FAULT_ENTRY(name) \
    void name(void) __attribute__((naked)); \
    void name(void) \
    { \
        __asm volatile("tst lr, #4\n" "ite eq\n" "mrseq r0, msp\n" "mrsne r0, psp\n" \
                       "b Pmr171Fault_Record\n"); \
    }
PMR171_FAULT_ENTRY(HardFault_Handler)
PMR171_FAULT_ENTRY(MemManage_Handler)
PMR171_FAULT_ENTRY(UsageFault_Handler)

void Pmr171Hb_Start(void)
{
    const bool keep = guarded_read(&HB_WORDS[0]) == HB_MAGIC && guarded_read(&HB_WORDS[4]) == HB_FAULT;
    HB_WORDS[1] = PMR171_HB_STAGE_CLOCKS;
    HB_WORDS[2] = 0;
    HB_WORDS[3] = 0;
    if (!keep)
    {
        for (unsigned i = 4; i < 10; i++)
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
}

void Pmr171Hb_Loop(void)
{
    HB_WORDS[2] = HB_WORDS[2] + 1u;
    HB_WORDS[3] = HAL_GetTick();
}

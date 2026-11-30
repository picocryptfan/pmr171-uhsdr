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

#define FAULT_WORDS ((volatile uint32_t *)0x2001FF00u)
#define FAULT_MAGIC 0x464C5431u
#define FAULT_MAX   99u           /* the count stops here: count_get reads 100 or more as no count */

static bool boot_done;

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

void Pmr171Fault_Reset(void)
{
    IWDG1->KR = 0xCCCCu;                  /* the watchdog first: about 0.5 s at its reset values */
    Pmr171TxProtect_FaultOff();           /* then TX off: PA bias 0, TX path off, expander 2 bits 3 and 4 */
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

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the fault handlers' path (drivers/pmr171/pmr171_fault.c). */
#ifndef PMR171_FAULT_H
#define PMR171_FAULT_H

#include <stdint.h>

#define PMR171_FAULTS_CLOSE 3u   /* faults in a row before the boot is done: the channel store stays closed */

/* From HardFault, MemManage and UsageFault: watchdog, TX to RX, count, reset. */
void Pmr171Fault_Reset(void) __attribute__((noreturn));
/* Faults in a row before the boot was done (0 after a power-on). */
uint32_t Pmr171Fault_BootFaults(void);
/* The boot got through: the count starts over (unless the store was closed). */
void Pmr171Fault_BootDone(void);

/* The heartbeat: the boot test's words at 0x20000000 (DTCM, linked by neither the
 * bootloader nor this image), read over SWD by tools/swd/run.py heartbeat:
 * 0x00 magic, 0x04 stage (the step under way), 0x08 loop counter, 0x0C tick (ms),
 * 0x10 fault marker 0xFA17FA17, then the stacked PC and LR, CFSR, HFSR, BFAR. */
#define PMR171_HB_STAGE_CLOCKS 0x10u  /* main(): HAL, MPU, caches, clocks */
#define PMR171_HB_STAGE_BUS    0x11u  /* Board_InitMinimal: the expander bus and expanders */
#define PMR171_HB_STAGE_PANEL  0x12u  /* the start-up screen: the panel */
#define PMR171_HB_STAGE_RX     0x13u  /* Board_InitFull to UiDriver_Init: PLL, config, receive */
#define PMR171_HB_STAGE_AUDIO  0x14u  /* AudioDriver_Init to the codec DMA start */
#define PMR171_HB_STAGE_LOOP   0x15u  /* the main loop running */
/* Magic, stage clocks, counter and tick 0; a fault record left by the boot before
 * (since power-on) is kept, so a fault and its reset still show. */
void Pmr171Hb_Start(void);
void Pmr171Hb_Stage(uint32_t stage);
/* Once a main loop pass: the counter and the tick. */
void Pmr171Hb_Loop(void);
/* From the fault entries (naked, in pmr171_fault.c) with the stacked frame: fills the
 * fault record, then Pmr171Fault_Reset. */
void Pmr171Fault_Record(const uint32_t *frame) __attribute__((noreturn));
/* stm32h7xx_it.c's handlers, renamed: the entries above take their vector names. */
void Pmr171Fault_HardFaultC(void);
void Pmr171Fault_MemManageC(void);
void Pmr171Fault_UsageFaultC(void);

#endif

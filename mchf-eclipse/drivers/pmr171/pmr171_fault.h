/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the fault handlers' path (drivers/pmr171/pmr171_fault.c). */
#ifndef PMR171_FAULT_H
#define PMR171_FAULT_H

#include <stdint.h>

#define PMR171_FAULTS_CLOSE 3u   /* faults in a row before the boot is done: the channel store stays closed */

/* From the fault entries: watchdog (normal image), TX to RX, count, reset. */
void Pmr171Fault_Reset(void) __attribute__((noreturn));
/* Faults in a row before the boot was done (0 after a power-on). */
/* The boot got through: the count starts over (unless the store was closed). */
void Pmr171Fault_BootDone(void);
/* store-v2-fix 1: faults that hit inside the store's own boot code (StoreBegin to StoreEnd) before
 * the boot was done; a boot that gets through clears it. The store stays closed at PMR171_FAULTS_CLOSE. */
uint32_t Pmr171Fault_StoreFaults(void);
void Pmr171Fault_StoreBegin(void);
void Pmr171Fault_StoreClear(void);   /* Reset store: the store's fault count to 0 */
void Pmr171Fault_StoreEnd(void);
/* The IWDG a fault started is stopped by the system reset that follows (device check 5 Dec 2026,
 * tools/swd/iwdg-survive.tcl; an earlier note here said the opposite):
 * WdgBoot, from Pmr171Hb_Start, refreshes it and, with the fault path's mark in the DTCM,
 * stretches it to about 32 s; WdgKick, from each stage and main loop pass, refreshes it.
 * Both write the refresh key with or without the mark (it does nothing to a stopped IWDG);
 * neither ever writes the start key. WdgStart, from Pmr171Hb_Start after WdgBoot, starts it
 * at about 32 s on every boot (watchdog-1: a stalled main loop restarts the radio); WdgKick
 * refreshes only in thread mode, also around each flash erase and program step. */
void Pmr171Fault_WdgBoot(void);
void Pmr171Fault_WdgStart(void);
void Pmr171Fault_WdgKick(void);

/* The heartbeat: the boot test's words at 0x20000000 (DTCM, linked by neither the
 * bootloader nor this image), read over SWD by tools/swd/run.py heartbeat:
 * 0x00 magic, 0x04 stage (the step under way), 0x08 loop counter, 0x0C tick (ms),
 * 0x10 fault marker 0xFA17FA17, then the stacked PC and LR, CFSR, HFSR, BFAR, and at
 * 0x28 the exception number (IPSR: 2 NMI, 3 HardFault, 5 BusFault, 16 on an IRQ).
 * The stages are numbered as added, not in boot order: 10, 16, 17, 11, 12, 13, 18, 14, 15. */
#define PMR171_HB_STAGE_HAL    0x10u  /* main(): HAL_Init and the RCC reset */
#define PMR171_HB_STAGE_CLOCKS 0x16u  /* main(): SystemClock_Config */
#define PMR171_HB_STAGE_PERIPH 0x17u  /* main(): the MX_*_Init peripherals, to mchfMain */
#define PMR171_HB_STAGE_BUS    0x11u  /* Board_InitMinimal: the expander bus and expanders */
#define PMR171_HB_STAGE_PANEL  0x12u  /* the start-up screen: the panel */
#define PMR171_HB_STAGE_RX     0x13u  /* Board_InitFull: PLL and receive */
#define PMR171_HB_STAGE_STORE  0x18u  /* ConfigStorage_Init to UiDriver_Init: config and channel stores */
#define PMR171_HB_STAGE_AUDIO  0x14u  /* AudioDriver_Init to the codec DMA start */
#define PMR171_HB_STAGE_LOOP   0x15u  /* the main loop running */
/* Magic, stage HAL, counter and tick 0; a fault record left by the boot before
 * (since power-on) is kept, so a fault and its reset still show. */
void Pmr171Hb_Start(void);
void Pmr171Hb_Stage(uint32_t stage);
/* Once a main loop pass: the counter and the tick. */
void Pmr171Hb_Loop(void);
/* From the fault entries (naked, in stm32h7xx_it.c), which write the record's marker,
 * CFSR, HFSR, BFAR and IPSR before any stack use, with the stacked frame: Pmr171Fault_Reset. */
void Pmr171Fault_Record(const uint32_t *frame) __attribute__((noreturn));
/* stm32h7xx_it.c's handlers, renamed: the entries above take their vector names. */
void Pmr171Fault_HardFaultC(void);
void Pmr171Fault_MemManageC(void);
void Pmr171Fault_UsageFaultC(void);
void Pmr171Fault_NmiC(void);

#endif

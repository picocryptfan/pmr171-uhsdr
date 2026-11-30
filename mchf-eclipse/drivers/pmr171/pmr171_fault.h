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

#endif

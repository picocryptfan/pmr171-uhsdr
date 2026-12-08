/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: TX protection glue (firmware/txprotect).
 *
 * Fed every 10 ms of SysTick from the main loop's as-often-as-possible part, not the
 * audio clock, with firmware/meters' readings; its key-up
 * answer is part of the TX check's hardware-bound stage (RadioManagement_SwitchTxRx),
 * so PTT, CAT, tune and every later key source get it.  Trip actions: PA bias 0,
 * UHSDR's TX enable off, expander 2 bits 3 and 4 low (their receive level), unkey;
 * power to the lowest level while keyed once the PA runs hot, held.  A trip also
 * flushes the CW text and the digital modes' TX buffer, and holds until 500 ms pass
 * with no key request.
 */
#ifndef PMR171_TXPROTECT_GLUE_H
#define PMR171_TXPROTECT_GLUE_H

#include <stdint.h>

/* EEPROM_PMR171_TOT_TIMER: TOT-TIMER, 40-60 s, 61 off; 60 by default */
extern uint8_t pmr171_tot_timer;
#define PMR171_TOT_DEFAULT 60u

/* 0: a key-up is allowed; else the refusal's reason (txpr_reason_t), its text shown
 * once by the next tick.  While keyed only a trip refuses. */
int         Pmr171TxProtect_KeyUp(void);
/* A new SWR result (from the meters glue). */
void        Pmr171TxProtect_SwrResult(float swr);
/* The tick, every 10 ms of HAL_GetTick() (ms): feeds the module and does the trip
 * actions.  Returns a status text to show in the TX status area, or NULL. */
const char *Pmr171TxProtect_Tick(uint32_t ms);

/* The fault handlers' TX-off: PaOff's steps, no tick needed. */
void Pmr171TxProtect_FaultOff(void);

void Pmr171TxProtect_Refused(int reason);   /* a txpr_reason_t from another check */

#endif

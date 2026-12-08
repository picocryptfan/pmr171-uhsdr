/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: a refused key-up says why (tx-indicator).  Every place a
 * TX request is refused notes its reason (firmware/txrefuse txr_reason_t); the main
 * loop's tick then pushes PTT_STATE off with the reason's code to the links (a keyed
 * link is released, a listening one told) and gives the text for the screen.
 * Built only with -DPMR171_BOARD.
 */
#ifndef PMR171_TXREFUSE_GLUE_H
#define PMR171_TXREFUSE_GLUE_H
#include <stdint.h>
#include "txrefuse.h"
/* Any context, an interrupt too: only records the reason. */
void Pmr171TxRefuse_Note(uint8_t reason);
/* The main loop: the noted refusal pushed to the links and its text to show, NULL for
 * none.  The same reason again within PMR171_TXREFUSE_QUIET_MS (a request repeated each
 * pass while it stays refused) releases a keyed link but shows and tells nothing more. */
#define PMR171_TXREFUSE_QUIET_MS 1000u
const char *Pmr171TxRefuse_Tick(void);
extern volatile uint32_t pmr171_txr_count;   /* refusals noted, for SWD */
extern volatile uint8_t  pmr171_txr_last;    /* the last one's txr_reason_t */
#endif

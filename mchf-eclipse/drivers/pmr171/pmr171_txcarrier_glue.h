/* SPDX-License-Identifier: GPL-3.0-or-later
 * The stock's TX frequency set (key-up step 8) and its undo, from firmware/txcarrier,
 * sent to the Si5351, the BK4819 and the expanders (docs/reports/tx-carrier.md).
 * RadioManagement_SwitchTxRx calls these after every TX check has passed. */
#ifndef PMR171_TXCARRIER_GLUE_H
#define PMR171_TXCARRIER_GLUE_H
#include <stdint.h>

/* Non-zero while a value step 8 needs at hz in the current mode is not known (the
 * txc_refuse_t, or 0x100 with the board variant not read): the key-up is refused. */
unsigned Pmr171TxCarrier_Refused(uint32_t hz);
/* Step 8 after the switch keyed an HF path (none otherwise): 0 done or not needed,
 * 1 refused or a write failed (the caller unkeys). */
int      Pmr171TxCarrier_Key(uint32_t hz);
/* The undo, only after a key-up: part 0 before the receive tune (the Si5351's receive
 * state), part 1 after it (the BK4819 receive-on, the exp 7 code). */
void     Pmr171TxCarrier_Unkey(int part);
extern volatile uint16_t pmr171_txc_fails;  /* writes that failed at key-up or unkey */
#endif

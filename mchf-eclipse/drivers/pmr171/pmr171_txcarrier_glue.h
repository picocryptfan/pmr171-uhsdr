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
/* txif-import: 1 when a key-up at hz in the current mode uses the TX IF and the unit's is not loaded or
 * out of range (TXR_TX_IF_UNKNOWN); 0 otherwise. */
int      Pmr171TxCarrier_IfRefused(uint32_t hz);
int32_t  Pmr171TxCarrier_CwOffset(uint32_t hz);   /* bandpath-fix part 3: the CW carrier's offset from the dial */
int      Pmr171TxCarrier_FmHiRefused(uint32_t hz);   /* tx-vu: 1 for FM from 28 MHz with a BK4819 direct value not known */
/* Step 8 after the switch keyed an HF path (none otherwise): 0 done or not needed,
 * 1 refused or a write failed (the caller unkeys). */
int      Pmr171TxCarrier_Key(uint32_t hz);
/* The undo, only after a key-up: part 0 before the receive tune (the Si5351's receive
 * state), part 1 after it (the BK4819 receive-on, the exp 7 code). */
void     Pmr171TxCarrier_Unkey(int part);
int      Pmr171TxCarrier_Faulted(void);          /* an unkey BK4819 write failed: no key-up until a restart */
/* keyed TX move: the frequency set again; 1 failed, and every move is refused until the unkey */
int      Pmr171TxCarrier_Move(uint32_t hz);
void     Pmr171TxCarrier_Reading(float fwd_w);      /* txc-fm-digi-2: a new forward W; keyed FM from 28 MHz, the power loop */
int      Pmr171TxCarrier_InvertSb(void);         /* keyed on a plain exciter: UHSDR's SSB sideband inverted */
int      Pmr171TxCarrier_MoveRefused(uint32_t hz); /* keyed: step 8 can't be set at hz, or a move failed */
void     Pmr171TxCarrier_Abort(void (*rx_tune)(void)); /* step 8 failed: undone, the receive tune, the switch */
extern volatile uint16_t pmr171_txc_fails;  /* writes that failed at key-up or unkey */
extern volatile uint16_t pmr171_txc_unkey_fails; /* unkey writes (BK4819, Si5351, exp 7) that never went out (the latch) */
#endif

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: glue between the portable TX policy module
 * (../../firmware/txpolicy in the pmr171-open-source repo) and UHSDR.
 * Built only with -DPMR171_BOARD.
 *
 * Settings, all off by default and each the user's own choice:
 *   TX lock      = UHSDR's saved "Transmit Disable" bit (TX_DISABLE_ALWAYS
 *                  in ts.tx_disable, EEPROM_TX_DISABLE)
 *   TX range     = pmr171_tx_range (EEPROM_PMR171_TX_RANGE): Filters (the
 *                  default), Regional or Wide open; replaces UHSDR's "TX on
 *                  Out-Of-Band Freq."  pmr171_region_lock (the old region
 *                  lock, EEPROM_PMR171_REGION_LOCK) is kept as Regional's
 *                  mirror, so a saved lock "on" reads back as Regional.
 *   region       = pmr171_region (EEPROM_PMR171_REGION), a txp_region_t
 * The hardware bound is a const table in the module and has no setting.
 * The check takes the filter selection from the switch glue
 * (Pmr171RfPath_Selection), with the variant and flags the switch uses.
 */
#ifndef PMR171_TXPOLICY_GLUE_H
#define PMR171_TXPOLICY_GLUE_H

#include <stdint.h>
#include "txpolicy.h"

extern uint8_t pmr171_region_lock;   /* 0 or 1, saved: 1 while Regional */
extern uint8_t pmr171_tx_range;      /* txp_range_choice_t, saved in the config store */
/* The PA the last allowed key-up's row names (txp_pa_t), TXP_PA_NONE after a
 * refusal.  The TX-drive job keys this PA and no other; nothing keys one yet. */
extern uint8_t pmr171_tx_pa;
extern uint8_t pmr171_region;        /* txp_region_t, saved in the config store */

/* The current settings, read from UHSDR's state and the two saved values. */
void         Pmr171TxPolicy_GetSettings(txp_settings_t *s);
txp_mode_t   Pmr171TxPolicy_Mode(uint8_t dmod_mode);

/* The one check (txp_check_tx): TX range, the filters the switch selects,
 * TX lock, then the region in Regional.  dmod_mode is a UHSDR DemodModes_t;
 * unknown modes are refused.  *pa (if pa isn't NULL): the row's PA. */
txp_result_t Pmr171TxPolicy_CheckTx(uint32_t dial_freq, uint8_t dmod_mode, uint8_t *pa);
txp_result_t Pmr171TxPolicy_Check(uint32_t dial_freq, uint8_t dmod_mode);
/* tx-vu: 1 when Pmr171TxPolicy_Check allows dial_freq: RadioManagement_ValidateFrequencyForTX's whole
 * frequency rule on the PMR-171 (no 1.8-32 MHz PA range) */
int          Pmr171TxPolicy_FreqOk(uint32_t dial_freq, uint8_t dmod_mode);
/* 1: TX lock on, the user's or because no settings loaded (TXP_REFUSED_STORE); the Transmit row reads it */
int Pmr171TxPolicy_LockOn(void);
/* The key-up: the check, and pmr171_tx_pa set from the row. */
txp_result_t Pmr171TxPolicy_KeyUp(uint32_t dial_freq, uint8_t dmod_mode);
/* The DMR module's PTT gate (txp_check_dmr): any path that keys the module
 * calls this first and keys only on TXP_OK.  Nothing keys it yet; until its
 * TX path is traced every frequency is refused. */
txp_result_t Pmr171TxPolicy_DmrPtt(uint32_t hz);

/* Setters for the menu: TXP_OK when applied, otherwise nothing changes and
 * txp_reason() gives the text to show. */
txp_result_t Pmr171TxPolicy_SetTxRange(uint8_t range);
txp_result_t Pmr171TxPolicy_SetRegion(uint8_t region);
void         Pmr171TxPolicy_Tick(void);                /* a TX setting changed while keyed: the TX check again */
uint8_t      Pmr171TxPolicy_BandSet(uint8_t region);   /* UHSDR's band-edge set for our region (menu-out-fix-4) */
void         Pmr171TxPolicy_BandFollow(void);          /* bandinfo_idx and bandInfo from pmr171_region */

#ifdef PMR171_RX_ONLY
/* The receive-only image: every TX request (PTT, CAT, the link, tune, CW, DMR) is
 * refused before RadioManagement_SwitchTxRx, and every policy check gives
 * TXP_REFUSED_RX_ONLY. Each refusal counts here, with its reason, for SWD. */
#define PMR171_RX_ONLY_REASON "receive-only image"
extern volatile uint32_t pmr171_tx_refusals;
extern const char *volatile pmr171_tx_refused_why;
void Pmr171TxPolicy_RxOnlyRefuse(void);
#endif

#endif /* PMR171_TXPOLICY_GLUE_H */

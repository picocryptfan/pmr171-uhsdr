/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: glue between the portable TX policy module
 * (../../firmware/txpolicy in the pmr171-open-source repo) and UHSDR.
 * Built only with -DPMR171_BOARD.
 *
 * Settings, all off by default and each the user's own choice:
 *   TX lock      = UHSDR's saved "Transmit Disable" bit (TX_DISABLE_ALWAYS
 *                  in ts.tx_disable, EEPROM_TX_DISABLE)
 *   region lock  = pmr171_region_lock (EEPROM_PMR171_REGION_LOCK), replaces
 *                  UHSDR's "TX on Out-Of-Band Freq."
 *   region       = pmr171_region (EEPROM_PMR171_REGION), a txp_region_t
 * The hardware bound is a const table in the module and has no setting.
 */
#ifndef PMR171_TXPOLICY_GLUE_H
#define PMR171_TXPOLICY_GLUE_H

#include <stdbool.h>
#include <stdint.h>
#include "txpolicy.h"

extern uint8_t pmr171_region_lock;   /* 0 or 1, saved in the config store */
extern uint8_t pmr171_region;        /* txp_region_t, saved in the config store */

/* The current settings, read from UHSDR's state and the two saved values. */
void         Pmr171TxPolicy_GetSettings(txp_settings_t *s);

/* The one check: hardware bound, TX lock, region lock, in that order.
 * dmod_mode is a UHSDR DemodModes_t; unknown modes are refused. */
txp_result_t Pmr171TxPolicy_Check(uint32_t dial_freq, uint8_t dmod_mode);

/* Setters for the menu: TXP_OK when applied, otherwise nothing changes and
 * txp_reason() gives the text to show. */
txp_result_t Pmr171TxPolicy_SetRegionLock(bool on);
txp_result_t Pmr171TxPolicy_SetRegion(uint8_t region);

#endif /* PMR171_TXPOLICY_GLUE_H */

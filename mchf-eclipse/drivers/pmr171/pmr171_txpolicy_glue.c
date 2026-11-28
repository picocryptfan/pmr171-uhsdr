/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: TX policy glue (see pmr171_txpolicy_glue.h).
 */
#include "uhsdr_board.h"
#include "pmr171_txpolicy_glue.h"

uint8_t pmr171_region_lock = 0;
uint8_t pmr171_region = TXP_REGION_NONE;

static txp_mode_t Pmr171TxPolicy_Mode(uint8_t dmod_mode)
{
    switch (dmod_mode)
    {
    case DEMOD_USB:  return TXP_MODE_USB;
    case DEMOD_LSB:  return TXP_MODE_LSB;
    case DEMOD_CW:   return TXP_MODE_CW;
    case DEMOD_AM:   return TXP_MODE_AM;
    case DEMOD_SAM:  return TXP_MODE_AM;
    case DEMOD_FM:   return TXP_MODE_FM;
    case DEMOD_DIGI: return TXP_MODE_DIGI;
    default:         return TXP_MODE_COUNT;   /* refused as an unknown mode */
    }
}

void Pmr171TxPolicy_GetSettings(txp_settings_t *s)
{
    txp_settings_default(s);
    s->tx_lock = (ts.tx_disable & TX_DISABLE_ALWAYS) != 0;
    s->region_lock = pmr171_region_lock != 0;
    s->region = pmr171_region;
}

txp_result_t Pmr171TxPolicy_Check(uint32_t dial_freq, uint8_t dmod_mode)
{
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    return txp_check(&s, dial_freq, Pmr171TxPolicy_Mode(dmod_mode));
}

txp_result_t Pmr171TxPolicy_SetRegionLock(_Bool on)
{
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    txp_result_t r = txp_set_region_lock(&s, on);
    if (r == TXP_OK)
    {
        pmr171_region_lock = s.region_lock ? 1 : 0;
    }
    return r;
}

txp_result_t Pmr171TxPolicy_SetRegion(uint8_t region)
{
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    txp_result_t r = txp_set_region(&s, region);
    if (r == TXP_OK)
    {
        pmr171_region = s.region;
    }
    return r;
}

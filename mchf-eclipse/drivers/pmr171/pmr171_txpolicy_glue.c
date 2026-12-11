/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: TX policy glue (see pmr171_txpolicy_glue.h).
 */
#include "rfp_board.h"
#include "uhsdr_board.h"
#include "radio_management.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_txpolicy_glue.h"

uint8_t pmr171_region_lock = 0;
uint8_t pmr171_tx_range = TXP_RANGE_FILTERS;
uint8_t pmr171_region = TXP_REGION_NONE;
uint8_t pmr171_tx_pa = TXP_PA_NONE;

txp_mode_t Pmr171TxPolicy_Mode(uint8_t dmod_mode)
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

/* store-v2-fix-3 1: TX off because no settings loaded (the store closed or not moved) says so */
static txp_result_t store_why(txp_result_t r)
{
    return r == TXP_REFUSED_TX_LOCK && (ts.tx_disable & TX_DISABLE_ALWAYS) == 0
           && ts.configstore_in_use != CONFIGSTORE_IN_USE_FLASH ? TXP_REFUSED_STORE : r;
}

int Pmr171TxPolicy_LockOn(void)
{
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    return s.tx_lock ? 1 : 0;
}

void Pmr171TxPolicy_GetSettings(txp_settings_t *s)
{
    txp_settings_default(s);
    /* store-v2-fix 1: with the config store not loaded (closed, not moved) TX lock is not known: TX off */
    s->tx_lock = (ts.tx_disable & TX_DISABLE_ALWAYS) != 0 || ts.configstore_in_use != CONFIGSTORE_IN_USE_FLASH;
    s->tx_range = pmr171_tx_range;
    /* A saved region lock "on" from before the TX range reads back as
     * Regional: the lock is Regional's mirror, cleared by any other choice. */
    if (pmr171_region_lock != 0 && pmr171_tx_range == TXP_RANGE_FILTERS)
    {
        s->tx_range = TXP_RANGE_REGIONAL;
    }
    s->region = pmr171_region;
}

#ifdef PMR171_RX_ONLY
volatile uint32_t pmr171_tx_refusals;
const char *volatile pmr171_tx_refused_why;

/* noinline and used: every refusal goes through here, and the build's nm check finds it */
__attribute__((noinline, used)) void Pmr171TxPolicy_RxOnlyRefuse(void)
{
    pmr171_tx_refusals++;
    pmr171_tx_refused_why = PMR171_RX_ONLY_REASON;
}
#endif

int Pmr171EepromCal_Loaded(void);   /* pmr171_eepromcal_glue.c: 1 once the stock's calibration is in our store */

/* txc-cw-tone-2: the CW offset in tune, TXC_CW_TUNE_HZ (firmware/txcarrier/txcarrier.h, 0x080454e8) */
#define PMR171_CW_TUNE_HZ 750

txp_result_t Pmr171TxPolicy_CheckTx(uint32_t dial_freq, uint8_t dmod_mode, uint8_t *pa)
{
#ifdef PMR171_RX_ONLY
    (void)dial_freq; (void)dmod_mode; (void)pa;
    Pmr171TxPolicy_RxOnlyRefuse();
    return TXP_REFUSED_RX_ONLY;
#else
    txp_settings_t s;
    txp_sel_t sel;
    uint8_t lpf = 0xFF;
    const int known = Pmr171RfPath_Selection(dial_freq, &sel.bpf_entry, &lpf);
    sel.lpf = lpf > 7 ? TXP_LPF_NONE : lpf;
    Pmr171TxPolicy_GetSettings(&s);
    /* an unknown board (pmr171_board) refuses every key-up: TXP_REFUSED_BOARD_UNKNOWN; so does
     * a calibration that never loaded (pmr171_eepromcal_glue.c): TXP_REFUSED_NO_CALIB */
    const int board = rfp_board_known(&pmr171_board), cal = Pmr171EepromCal_Loaded();
    const txp_mode_t m = Pmr171TxPolicy_Mode(dmod_mode);
    txp_result_t r = txp_check_tx_cal(board, cal, &s, dial_freq, m, known ? &sel : NULL, pa);
    /* txc-cw-tone-2: in CW the carrier isn't at dial_freq (the dial, XIT included by the caller). The model of
     * docs/reports/txc-cw-tone.md puts it a sidetone off in CW offset modes 0-5 and at the dial in 6-8, and 750 Hz
     * off in tune; the side is an inference. Until that report's key-up plan, row 1, settles it (then one
     * candidate each), every candidate must pass through the filter path the dial selects: the dial, the dial
     * plus and minus the sidetone, and plus and minus 750 Hz (tune's offset, checked always: ts.tune is set
     * only once the tune has keyed). Every key-up path and the recheck while keyed come through here. */
    for (unsigned i = 0; dmod_mode == DEMOD_CW && i < 2u && r == TXP_OK; i++)
    {
        const int32_t o = i == 0u ? (int32_t)ts.cw_sidetone_freq : PMR171_CW_TUNE_HZ;
        if (r == TXP_OK) r = txp_check_tx_cal(board, cal, &s, txp_tx_hz(dial_freq, o), m, &sel, NULL);    /* above */
        if (r == TXP_OK) r = txp_check_tx_cal(board, cal, &s, txp_tx_hz(dial_freq, -o), m, &sel, NULL);   /* below */
        if (r != TXP_OK && pa != NULL) *pa = TXP_PA_NONE;
    }
    return store_why(r);
#endif
}

txp_result_t Pmr171TxPolicy_Check(uint32_t dial_freq, uint8_t dmod_mode)
{
    return Pmr171TxPolicy_CheckTx(dial_freq, dmod_mode, NULL);
}

/* tx-vu: RadioManagement_ValidateFrequencyForTX on the PMR-171: our check alone, never UHSDR's PA range */
int Pmr171TxPolicy_FreqOk(uint32_t dial_freq, uint8_t dmod_mode)
{
    return Pmr171TxPolicy_Check(dial_freq, dmod_mode) == TXP_OK;
}

txp_result_t Pmr171TxPolicy_KeyUp(uint32_t dial_freq, uint8_t dmod_mode)
{
    uint8_t pa = TXP_PA_NONE;
    const txp_result_t r = Pmr171TxPolicy_CheckTx(dial_freq, dmod_mode, &pa);
    pmr171_tx_pa = r == TXP_OK ? pa : TXP_PA_NONE;
    return r;
}

txp_result_t Pmr171TxPolicy_DmrPtt(uint32_t hz)
{
#ifdef PMR171_RX_ONLY
    (void)hz;
    Pmr171TxPolicy_RxOnlyRefuse();
    return TXP_REFUSED_RX_ONLY;
#else
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    return store_why(txp_check_dmr(&s, hz));
#endif
}

txp_result_t Pmr171TxPolicy_SetTxRange(uint8_t range)
{
    txp_settings_t s;
    Pmr171TxPolicy_GetSettings(&s);
    txp_result_t r = txp_set_tx_range(&s, range);
    if (r == TXP_OK)
    {
        pmr171_tx_range = s.tx_range;
        pmr171_region_lock = s.tx_range == TXP_RANGE_REGIONAL ? 1 : 0;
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
        Pmr171TxPolicy_BandFollow();
    }
    return r;
}

/* menu-out-fix-4: UHSDR's band-edge set (bandinfo_idx, store field BAND_REGION; bandInfo names the band a frequency
 * is in and gives each band's edges) follows our region setting, so the two can't differ: from SetRegion, at start-up
 * (ui_configuration.c, after the store loads) and each main-loop pass (Tick). ITU 1, 2 and 3 take UHSDR's Region 1, 2
 * and 3; Canada and the US are in ITU Region 2; no region takes UHSDR's catch-all set. TX is the TX policy's alone. */
static const uint8_t band_set_of[TXP_REGION_COUNT] = {
    [TXP_REGION_NONE] = BAND_INFO_SET_DEFAULT, [TXP_REGION_ITU1] = 1, [TXP_REGION_ITU2] = 2, [TXP_REGION_ITU3] = 3,
    [TXP_REGION_CANADA] = 2, [TXP_REGION_US] = 2,
};
uint8_t Pmr171TxPolicy_BandSet(uint8_t region)
{
    return region < TXP_REGION_COUNT ? band_set_of[region] : BAND_INFO_SET_DEFAULT;
}
void Pmr171TxPolicy_BandFollow(void)
{
    bandinfo_idx = Pmr171TxPolicy_BandSet(pmr171_region);
    bandInfo = bandInfos[bandinfo_idx].bands;
}

/* each main-loop pass: TX lock, the TX range or the region changed since the last pass (the menu,
 * CAT, a link) asks the TX check again at once while keyed (RadioManagement_Pmr171TxRecheck) */
void Pmr171TxPolicy_Tick(void)
{
    static txp_settings_t last;
    static uint8_t have;
    txp_settings_t s;
    Pmr171TxPolicy_BandFollow();
    Pmr171TxPolicy_GetSettings(&s);
    const uint8_t changed = have && !txp_settings_same(&last, &s);
    last = s;
    have = 1;
    if (changed)
    {
        RadioManagement_Pmr171TxRecheck();
    }
}

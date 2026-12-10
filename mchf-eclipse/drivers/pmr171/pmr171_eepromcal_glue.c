/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the unit's calibration, imported once from the stock's serial EEPROM
 * (firmware/eepromcal; docs/reports/eeprom-import.md). */
#include <string.h>
#include "uhsdr_board.h"
#include "config_storage.h"
#include "ui_configuration.h"
#include "eepromcal.h"
#include "radio_management.h"
#include "rfp_board.h"
#include "pmr171_expander_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_rfpath_glue.h"
#include "radio_management.h"

volatile uint8_t pmr171_eepromcal_result = PMR171_EEPROMCAL_NOT_RUN;
volatile uint8_t pmr171_eepromcal_flagged;
volatile uint8_t pmr171_eepromcal_head[8];    /* bytes 0-7 of the last read: type, in-use state, ids 1-3 (no calibration) */
volatile uint16_t pmr171_eepromcal_got;       /* bytes the last read returned, of EEPROMCAL_IMAGE_LEN */
volatile uint8_t pmr171_eepromcal_tries;      /* reads made: a second only after a short read */
volatile uint16_t pmr171_eepromcal_bad_id;
volatile uint8_t pmr171_eepromcal_type;
volatile uint8_t pmr171_eepromcal_source;     /* PMR171_EEPROMCAL_SRC_* */

int Pmr171EepromCal_Loaded(void)
{
    return pmr171_eepromcal_result == PMR171_EEPROMCAL_IMPORTED || pmr171_eepromcal_result == PMR171_EEPROMCAL_ALREADY;
}
/* import-boot: a defaults load keeps the ids the import wrote while the store holds its mark */
int Pmr171EepromCal_LoadDefault(uint16_t id, int load_default, int marked)
{
    static const eepromcal_store_ids_t ids = { EEPROM_PMR171_FWD_TRIM, EEPROM_PMR171_SWR_TRIM,
                                               EEPROM_PMR171_TX_LEVEL, EEPROM_PMR171_CALIB_IMPORTED };
    return eepromcal_load_default(&ids, id, load_default, marked);
}
static uint8_t pmr171_eepromcal_img[EEPROMCAL_IMAGE_LEN];
txsw_cal_t pmr171_txcal;
volatile uint8_t pmr171_txcal_status = EEPROMCAL_BADARG;
/* The check without TX (tx-cal-2): the inputs loaded and the DAC values at 14.2 MHz, at this
 * symbol for an SWD read in receive; layout txsw_cal_check_t (txswitch.h), 52 bytes. */
__attribute__((used)) volatile txsw_cal_check_t pmr171_txcal_check;
/* The same at 7.1 MHz (the stock's band index 3 in every list, tx-cal-3), to compare with the
 * stock's keyed HF read, which was on that index. */
__attribute__((used)) volatile txsw_cal_check_t pmr171_txcal_check40;
/* hf-power: the stock's HF power row and table B (eepromcal_hfp_t), loaded with the drive's inputs */
static eepromcal_hfp_t pmr171_hfp;
/* tx-carrier-2: the BK4819's calibration c (stock id 546, 0.1 ppm), loaded with the TX inputs */
static int32_t pmr171_bk_cal;
static uint8_t pmr171_bk_cal_ok;
/* txif-import: the TX IF (settings +0x4c, stock ids 74 and 73), loaded with the TX inputs; the value as read
 * and its eepromcal_status_t go to the check (pmr171_txcal_check bytes 72-76) */
static uint32_t pmr171_tx_if_raw;
static uint32_t pmr171_tx_if_hz;
static uint8_t pmr171_tx_if_st = EEPROMCAL_BADARG;
/* txc-fm-digi: the BK4819 PA level by band for FM from 28 MHz (stock ids 521-523, 532-544), read with the TX inputs */
static uint8_t pmr171_fm_pa_lvl[EEPROMCAL_FM_PA_SLOTS] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
_Static_assert(EEPROMCAL_FM_PA_SLOTS == 16u && EEPROMCAL_FM_PA_UNSET == 0xFFu, "the FM PA levels' initialiser");

int Pmr171EepromCal_FmPaLevel(uint8_t band)
{
    return band < EEPROMCAL_FM_PA_SLOTS && pmr171_fm_pa_lvl[band] <= EEPROMCAL_FM_PA_MAX ? pmr171_fm_pa_lvl[band] : -1;
}

int Pmr171EepromCal_TxIf(uint32_t *hz)
{
    if (pmr171_tx_if_st != EEPROMCAL_OK)
    {
        return -1;              /* not loaded, never written or out of range: a key-up that uses the IF is refused */
    }
    *hz = pmr171_tx_if_hz;
    return 0;
}

int Pmr171EepromCal_BkCal(int32_t *c)
{
    if (!pmr171_bk_cal_ok)
    {
        return -1;              /* not loaded, never written or out of range: the key-up is refused */
    }
    *c = pmr171_bk_cal;
    return 0;
}
static uint8_t pmr171_hfp_blk[EEPROMCAL_BLOCK_LEN];

int Pmr171EepromCal_PowerSteps(void)
{
    const int known = rfp_board_known(&pmr171_board);
    return eepromcal_power_steps(known ? pmr171_board.model : pmr171_rfpath_model);   /* power-steps-3: by the model table, a model not read too */
}

uint8_t Pmr171EepromCal_StepInEffect(uint8_t step)
{
    const uint8_t s = pmr171_txcal.ok ? eepromcal_hfp_step(step, pmr171_txcal.range) : 0u;
    return s != 0u ? s : step;
}

int Pmr171EepromCal_HfFactor(uint32_t hz, uint8_t step, float *pf)
{
    /* hf-fix: a board not known on the PMR-171's TX row (the TX switch's row()) is refused, -1 */
    const int known = rfp_board_known(&pmr171_board);
    const txsw_row_t *r = txsw_row(known ? pmr171_board.model : pmr171_rfpath_model, TXSW_ANY_VARIANT);
    const int path = eepromcal_hfp_path(known, pmr171_board.model, pmr171_rfpath_model,
                                        r != NULL && txsw_band(r, hz) == TXSW_HF);
    if (path <= 0)
        return path;
    float f = 0, fo = 0;
    uint8_t other;   /* tx-vu-3: between bands, the nearest band's row, never above the other neighbour's */
    const uint8_t bi = Pmr171EepromCal_TxBandIndex(hz, &other);
    const uint8_t s = eepromcal_hfp_step(step, pmr171_txcal.range);
    if (!pmr171_txcal.ok || !eepromcal_hfp_factor(pmr171_board.model, pmr171_board.a, &pmr171_hfp,
                                                  bi, pmr171_txcal.range, s, &f))
        return -1;
    if (other != EEPROMCAL_NO_BAND && eepromcal_hfp_factor(pmr171_board.model, pmr171_board.a, &pmr171_hfp,
                                                           other, pmr171_txcal.range, s, &fo) && fo < f)
        f = fo;
    if (pf)
        *pf = f;
    return 1;
}

/* power-steps: the factor at steps 1, 5, 10, 15 and 20, -1 where refused or not the rule */
static void hfp_fill(txsw_cal_check_t *k)
{
    static const uint8_t st[TXSW_HFP_LEVELS] = { 1u, 5u, 10u, 15u, 20u };
    for (unsigned j = 0; j < TXSW_HFP_LEVELS; j++)
    {
        float f = -1.0f;
        if (Pmr171EepromCal_HfFactor(k->hz, st[j], &f) <= 0)
            f = -1.0f;
        k->hf_pf[j] = f;
    }
    k->tx_if_hz = pmr171_tx_if_raw;     /* txif-import */
    k->tx_if_status = pmr171_tx_if_st;
    memset(k->tx_if_pad, 0, sizeof k->tx_if_pad);
}
static void check_fill(uint8_t st)
{
    txsw_cal_check_t k;
    /* the model as Pmr171EepromCal_BandIndex takes it: the PMR-171's row while none is set */
    const uint8_t model = pmr171_rfpath_model == PMR171_RFPATH_MODEL_UNSET ? TXSW_PMR171 : pmr171_rfpath_model;
    txsw_cal_check_fill(&k, txsw_row(model, TXSW_ANY_VARIANT), &pmr171_txcal, 14200000u,
                        Pmr171EepromCal_BandIndex(14200000u), Pmr171EepromCal_Plan(), st);
    hfp_fill(&k);
    memcpy((void *)&pmr171_txcal_check, &k, sizeof k);
    txsw_cal_check_fill(&k, txsw_row(model, TXSW_ANY_VARIANT), &pmr171_txcal, 7100000u,
                        Pmr171EepromCal_BandIndex(7100000u), Pmr171EepromCal_Plan(), st);
    hfp_fill(&k);
    memcpy((void *)&pmr171_txcal_check40, &k, sizeof k);
}
_Static_assert(EEPROMCAL_TX_SLOTS == TXSW_CAL_SLOTS && EEPROMCAL_BIAS_SLOTS == TXSW_LEVEL_SLOTS
               && EEPROMCAL_BIAS_MAX == TXSW_LEVEL_MAX, "the drive's inputs: the import's slots");
/* tx-vu-2: bit k, the store gave coupling band k's factor (COUPLING_2200M + k) at start-up */
static uint8_t pmr171_cpl_held;
/* tx-vu-3: the store's factors, put in place by Pmr171EepromCal_UseCoupling after UHSDR's config load */
static uint8_t pmr171_cpl_raw[EEPROMCAL_CPL_BANDS];
_Static_assert(COUPLING_2200M == 0 && COUPLING_160M == 2 && COUPLING_6M == EEPROMCAL_CPL_BANDS - 1,
               "eepromcal_cpl_ids follows UHSDR's coupling band order");

void __attribute__((noinline)) Pmr171EepromCal_LoadTx(void)
{
    pmr171_cpl_held = 0;   /* tx-vu-2: nothing held until this load gives it */
    /* the stock loads them from this chip at every start-up: so do we, read only; the TX level
     * from the same read (ids 547-562).  Anything not loaded leaves ok 0. */
    const uint8_t model = pmr171_board.model, variant = pmr171_board.a;
    memset(&pmr171_txcal, 0, sizeof pmr171_txcal);
    memset(pmr171_eepromcal_img, 0xFF, sizeof pmr171_eepromcal_img);
    const size_t got = Pmr171I2c_EepromRead(pmr171_eepromcal_img, sizeof pmr171_eepromcal_img);
    eepromcal_txcal_t t;
    eepromcal_value_t v[EEPROMCAL_COUNT];
    eepromcal_bands_t b;
    unsigned flagged = 0;
    uint16_t bad_id = 0;
    eepromcal_status_t st = eepromcal_extract_txcal(pmr171_eepromcal_img, got, model, variant, &t);
    /* hf-power: the HF power row (ids 510-526) from the same image, table B from the stock's
     * block at chip address 0x1000; read only. Not loaded: HF key-ups refused as not known. */
    memset(pmr171_hfp_blk, 0xFF, sizeof pmr171_hfp_blk);
    const size_t got_b = Pmr171I2c_EepromReadAt(EEPROMCAL_BLOCK_ADDR, pmr171_hfp_blk, sizeof pmr171_hfp_blk);
    (void)eepromcal_extract_hfp(pmr171_eepromcal_img, got, pmr171_hfp_blk, got_b, model, variant, &pmr171_hfp);
    pmr171_bk_cal_ok = eepromcal_bk_cal(pmr171_eepromcal_img, got, &pmr171_bk_cal) == EEPROMCAL_OK; /* tx-carrier-2 */
    pmr171_tx_if_raw = 0;
    pmr171_tx_if_st = (uint8_t)eepromcal_tx_if(pmr171_eepromcal_img, got, &pmr171_tx_if_raw, &pmr171_tx_if_hz); /* txif-import */
    (void)eepromcal_fm_pa_levels(pmr171_eepromcal_img, got, pmr171_fm_pa_lvl);   /* txc-fm-digi: all unset unless read */
    memset(pmr171_hfp_blk, 0, sizeof pmr171_hfp_blk);
    if (st == EEPROMCAL_OK && t.ok)
    {
        st = eepromcal_import(pmr171_eepromcal_img, got, model, variant, v, &b, &flagged, &bad_id);
    }
    memset(pmr171_eepromcal_img, 0, sizeof pmr171_eepromcal_img);
    pmr171_txcal_status = (uint8_t)st;
    if (st != EEPROMCAL_OK || !t.ok)
    {
        check_fill((uint8_t)st);
        return;
    }
    /* tx-vu-3: only a factor in 50-150 is held (59 refuses the rest); it goes into the meter
     * after UiDriver_Init, which loads UHSDR's saved factors (Pmr171EepromCal_UseCoupling) */
    pmr171_cpl_held = eepromcal_cpl_take(v, pmr171_cpl_raw);
    pmr171_txcal.range = t.range;
    pmr171_txcal.hf_power = t.hf_power;
    for (unsigned k = 0; k < TXSW_CAL_SLOTS; k++)
    {
        pmr171_txcal.trim[k] = t.trim[k];
    }
    for (unsigned k = 0; k < TXSW_LEVEL_SLOTS; k++)
    {
        pmr171_txcal.level[k] = b.bias[k];   /* EEPROMCAL_BIAS_UNSET above 100: that band refused */
    }
    pmr171_txcal.vu_ok = t.vu_ok;
    pmr171_txcal.vu_power = t.vu_power;
    pmr171_txcal.ok = 1u;
    check_fill((uint8_t)st);
}

void Pmr171EepromCal_UseCoupling(void)
{
    for (uint8_t k = 0; k < EEPROMCAL_CPL_BANDS; k++)
        if (pmr171_cpl_held & (1u << k))
            swrm.coupling_calc[k] = pmr171_cpl_raw[k];   /* the unit's own factor wins over UHSDR's saved one */
}

int Pmr171EepromCal_CouplingHeld(uint32_t freq_hz)
{
    const uint8_t k = eepromcal_cpl_band(freq_hz);
    return k < EEPROMCAL_CPL_BANDS && (pmr171_cpl_held & (1u << k)) != 0;
}

uint8_t Pmr171EepromCal_Plan(void)
{
    switch (pmr171_region)
    {
    case TXP_REGION_ITU1: return EEPROMCAL_PLAN_ITU1;
    case TXP_REGION_ITU3: return EEPROMCAL_PLAN_ITU3;
    case TXP_REGION_ITU2:
    case TXP_REGION_CANADA:
    case TXP_REGION_US: return EEPROMCAL_PLAN_ITU2;
    default: return EEPROMCAL_PLAN_ALL;
    }
}

uint8_t Pmr171EepromCal_BandIndex(uint32_t freq_hz)
{
    uint8_t model = pmr171_rfpath_model == PMR171_RFPATH_MODEL_UNSET ? EEPROMCAL_MODEL_PMR171 : pmr171_rfpath_model;
    return eepromcal_band_index(model, EEPROMCAL_ANY_VARIANT, Pmr171EepromCal_Plan(), freq_hz);
}

uint8_t Pmr171EepromCal_TxBandIndex(uint32_t freq_hz, uint8_t *other)
{
    uint8_t model = pmr171_rfpath_model == PMR171_RFPATH_MODEL_UNSET ? EEPROMCAL_MODEL_PMR171 : pmr171_rfpath_model;
    return eepromcal_band_index_tx(model, EEPROMCAL_ANY_VARIANT, Pmr171EepromCal_Plan(), freq_hz, other);
}

void Pmr171EepromCal_FwdTrimsTx(uint32_t freq_hz, uint16_t *drive, uint16_t *other)
{
    uint8_t model = pmr171_rfpath_model == PMR171_RFPATH_MODEL_UNSET ? EEPROMCAL_MODEL_PMR171 : pmr171_rfpath_model;
    eepromcal_fwd_trims_tx(model, EEPROMCAL_ANY_VARIANT, Pmr171EepromCal_Plan(), &pmr171_cal_bands, freq_hz, drive, other);
}

float Pmr171EepromCal_MoveFactor(uint32_t hz, uint8_t step, float keyed)
{
    float pf = 0;
    const int r = Pmr171EepromCal_HfFactor(hz, step, &pf);
    return eepromcal_hfp_move(keyed, r, pf);
}

void __attribute__((noinline)) Pmr171EepromCal_Import(void)
{
    uint16_t done = 0;
    if (ts.configstore_in_use != CONFIGSTORE_IN_USE_FLASH)
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_NO_STORE;
        return;
    }
    if (ConfigStorage_ReadVariable(EEPROM_PMR171_CALIB_IMPORTED, &done) == 0 && done == 1)
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_ALREADY;
        pmr171_eepromcal_source = PMR171_EEPROMCAL_SRC_STORE;
        return;
    }
    /* the serial EEPROM at 7-bit 0x54 on the PH7/PH8 soft bus, read only. A short read (the bus
     * lost the chip) reads once more; a header that fails reads the same again, so it doesn't
     * (7 Dec 2026: three reads, the later two slow, all alike). A blank type byte takes the
     * type from the board's row (model id, variant A; set by Pmr171Expander_Init). */
    const uint8_t model = pmr171_board.model, variant = pmr171_board.a;
    uint8_t type = EEPROMCAL_TYPE_UNKNOWN;
    size_t got = 0;
    eepromcal_status_t st = EEPROMCAL_SHORT;
    for (uint8_t t = 0; t < 2u && st == EEPROMCAL_SHORT; t++)
    {
        memset(pmr171_eepromcal_img, 0xFF, sizeof pmr171_eepromcal_img);
        got = Pmr171I2c_EepromRead(pmr171_eepromcal_img, sizeof pmr171_eepromcal_img);
        st = eepromcal_check_board(pmr171_eepromcal_img, got, model, variant, &type);
        pmr171_eepromcal_tries = (uint8_t)(t + 1u);
    }
    pmr171_eepromcal_type = type;
    for (unsigned k = 0; k < sizeof pmr171_eepromcal_head; k++)
    {
        pmr171_eepromcal_head[k] = pmr171_eepromcal_img[k];
    }
    pmr171_eepromcal_got = (uint16_t)got;
    eepromcal_value_t v[EEPROMCAL_COUNT];
    eepromcal_bands_t bands;
    unsigned flagged = EEPROMCAL_COUNT + EEPROMCAL_BAND_IDS;
    uint16_t bad_id = 0;
    /* a blank type byte: every value in range, or nothing imported (bad_id says which) */
    st = eepromcal_import(pmr171_eepromcal_img, got, model, variant, v, &bands, &flagged, &bad_id);
    memset(pmr171_eepromcal_img, 0, sizeof pmr171_eepromcal_img);
    pmr171_eepromcal_flagged = (uint8_t)flagged;
    pmr171_eepromcal_bad_id = bad_id;
    if (st != EEPROMCAL_OK)
    {
        pmr171_eepromcal_result = (uint8_t)(PMR171_EEPROMCAL_CHECK + st);
        return;
    }
    unsigned failed = 0;
    for (unsigned i = 0; i < EEPROMCAL_COUNT; i++)
    {
        if (v[i].ok && ConfigStorage_WriteVariable(v[i].id, v[i].raw) != 0)
        {
            failed++;
        }
    }
    // a slot left at its default (out of range, or x1) is not written: the descriptor's default is the same
    for (unsigned k = 0; k < EEPROMCAL_FWD_SLOTS; k++)
    {
        if (bands.fwd[k] != EEPROMCAL_TRIM_X1 && ConfigStorage_WriteVariable(EEPROM_PMR171_FWD_TRIM + k, bands.fwd[k]) != 0)
        {
            failed++;
        }
    }
    for (unsigned k = 0; k < EEPROMCAL_SWR_SLOTS; k++)
    {
        if (bands.swr[k] != EEPROMCAL_TRIM_X1 && ConfigStorage_WriteVariable(EEPROM_PMR171_SWR_TRIM + k, bands.swr[k]) != 0)
        {
            failed++;
        }
    }
    for (unsigned k = 0; k < EEPROMCAL_BIAS_SLOTS; k++)
    {
        if (bands.bias[k] <= EEPROMCAL_BIAS_MAX && ConfigStorage_WriteVariable(EEPROM_PMR171_TX_LEVEL + k, bands.bias[k]) != 0)
        {
            failed++;
        }
    }
    if (failed == 0 && ConfigStorage_WriteVariable(EEPROM_PMR171_CALIB_IMPORTED, 1) == 0)
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_IMPORTED;
        pmr171_eepromcal_source = PMR171_EEPROMCAL_SRC_EEPROM;
    }
    else
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_STORE_FAILED;
    }
}

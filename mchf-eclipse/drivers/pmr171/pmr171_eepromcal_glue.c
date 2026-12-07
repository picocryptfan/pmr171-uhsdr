/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the unit's calibration, imported once from the stock's serial EEPROM
 * (firmware/eepromcal; docs/reports/eeprom-import.md). */
#include <string.h>
#include "uhsdr_board.h"
#include "config_storage.h"
#include "ui_configuration.h"
#include "eepromcal.h"
#include "rfp_board.h"
#include "pmr171_expander_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_rfpath_glue.h"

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
static uint8_t pmr171_eepromcal_img[EEPROMCAL_IMAGE_LEN];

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

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the unit's calibration, imported once from the stock's serial EEPROM
 * (firmware/eepromcal; docs/reports/eeprom-import.md). */
#include <string.h>
#include "uhsdr_board.h"
#include "config_storage.h"
#include "ui_configuration.h"
#include "eepromcal.h"
#include "pmr171_expander_glue.h"
#include "pmr171_eepromcal_glue.h"

uint8_t pmr171_calib_imported;
volatile uint8_t pmr171_eepromcal_result = PMR171_EEPROMCAL_NOT_RUN;
volatile uint8_t pmr171_eepromcal_flagged;
static uint8_t pmr171_eepromcal_img[EEPROMCAL_IMAGE_LEN];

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
        return;
    }
    size_t got = Pmr171I2c_EepromRead(pmr171_eepromcal_img, sizeof pmr171_eepromcal_img);
    eepromcal_value_t v[EEPROMCAL_COUNT];
    unsigned flagged = EEPROMCAL_COUNT;
    eepromcal_status_t st = eepromcal_extract(pmr171_eepromcal_img, got, v, &flagged);
    memset(pmr171_eepromcal_img, 0, sizeof pmr171_eepromcal_img);
    pmr171_eepromcal_flagged = (uint8_t)flagged;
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
    if (failed == 0 && ConfigStorage_WriteVariable(EEPROM_PMR171_CALIB_IMPORTED, 1) == 0)
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_IMPORTED;
    }
    else
    {
        pmr171_eepromcal_result = PMR171_EEPROMCAL_STORE_FAILED;
    }
}

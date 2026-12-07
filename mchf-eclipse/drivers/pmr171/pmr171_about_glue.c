/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: what the About screen reads. The calibration's state is read here, in one place, so a change to
 * the import (pmr171_eepromcal_glue.c) changes only Pmr171About_Cal. */
#include "uhsdr_board.h"
#include "stm32h7xx_hal.h"   /* HAL_GetUIDw0-2: the MCU's 96-bit id */
#include "pmr171_eepromcal_glue.h"
#include "pmr171_about_glue.h"
#include "uiapps.h"

uint8_t Pmr171About_Cal(void)
{
    const uint8_t r = pmr171_eepromcal_result;
    switch (r)
    {
    case PMR171_EEPROMCAL_NOT_RUN:      return UA_CAL_NOT_RUN;
    case PMR171_EEPROMCAL_IMPORTED:     return UA_CAL_IMPORTED;
    case PMR171_EEPROMCAL_ALREADY:      return UA_CAL_KEPT;
    case PMR171_EEPROMCAL_NO_STORE:     return UA_CAL_NO_STORE;
    case PMR171_EEPROMCAL_STORE_FAILED: return UA_CAL_STORE_FAILED;
    default:                            return r >= PMR171_EEPROMCAL_CHECK ? UA_CAL_CHECK_FAILED : 0xFFu;
    }
}

void Pmr171About_Uid(uint32_t w[3])
{
    w[0] = HAL_GetUIDw0();
    w[1] = HAL_GetUIDw1();
    w[2] = HAL_GetUIDw2();
}

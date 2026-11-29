/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the unit's calibration, imported once from the stock's serial EEPROM.
 *
 * Pmr171EepromCal_Import runs right after ConfigStorage_Init, before the settings
 * are loaded. While "calibration imported" (EEPROM_PMR171_CALIB_IMPORTED) is unset
 * in our flash store, it reads the chip's 0x49A bytes over the soft I2C bus
 * (Pmr171I2c_EepromRead: write-then-read only), checks the signature, writes each
 * calibration value that is in range into the flash store under UHSDR's id, and
 * then sets the setting, so our store wins from then on. A failed read, a bad
 * signature or a failed store write imports nothing more and leaves it unset.
 * Nothing here can write the EEPROM: the writers are compiled out and the bus
 * refuses writes to 0x50-0x57 (tools/check-pmr171-eeprom.sh walks this path).
 */
#ifndef PMR171_EEPROMCAL_GLUE_H
#define PMR171_EEPROMCAL_GLUE_H
#include <stdint.h>

/* pmr171_eepromcal_result, for an SWD read */
#define PMR171_EEPROMCAL_NOT_RUN      0x00
#define PMR171_EEPROMCAL_IMPORTED     0x01
#define PMR171_EEPROMCAL_ALREADY      0x02 /* the setting was set: nothing read */
#define PMR171_EEPROMCAL_NO_STORE     0x03 /* the flash store isn't working */
#define PMR171_EEPROMCAL_STORE_FAILED 0x04 /* a flash write failed: setting left unset */
#define PMR171_EEPROMCAL_CHECK        0x10 /* + eepromcal_status_t: short, type, in use */

extern uint8_t pmr171_calib_imported;             /* EEPROM_PMR171_CALIB_IMPORTED, 0 or 1; kept
                                                     with its descriptor in ui_configuration.c */
extern volatile uint8_t pmr171_eepromcal_result;  /* one of the above */
extern volatile uint8_t pmr171_eepromcal_flagged; /* ids out of range: UHSDR's default kept */

void Pmr171EepromCal_Import(void);
#endif

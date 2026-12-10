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
#include "eepromcal.h"
#include "txswitch.h"

/* pmr171_eepromcal_result, for an SWD read */
#define PMR171_EEPROMCAL_NOT_RUN      0x00
#define PMR171_EEPROMCAL_IMPORTED     0x01
#define PMR171_EEPROMCAL_ALREADY      0x02 /* the setting was set: nothing read */
#define PMR171_EEPROMCAL_NO_STORE     0x03 /* the flash store isn't working */
#define PMR171_EEPROMCAL_STORE_FAILED 0x04 /* a flash write failed: setting left unset */
#define PMR171_EEPROMCAL_CHECK        0x10 /* + eepromcal_status_t: short, type, in use; 0x15 a value out
                                              of range on a blank-type chip (pmr171_eepromcal_bad_id) */

extern uint8_t pmr171_calib_imported;             /* EEPROM_PMR171_CALIB_IMPORTED, 0 or 1; kept
                                                     with its descriptor in ui_configuration.c */
extern volatile uint8_t pmr171_eepromcal_result;  /* one of the above */
extern volatile uint8_t pmr171_eepromcal_flagged; /* ids out of range: UHSDR's default kept */
/* pmr171_eepromcal_source, for an SWD read: where the calibration in use came from */
#define PMR171_EEPROMCAL_SRC_NONE   0x00 /* none: TX refused (TXP_REFUSED_NO_CALIB) */
#define PMR171_EEPROMCAL_SRC_EEPROM 0x01 /* read this boot from the serial EEPROM (0x54) */
#define PMR171_EEPROMCAL_SRC_STORE  0x02 /* our flash store, imported on an earlier boot */
extern volatile uint8_t pmr171_eepromcal_head[8];
extern volatile uint16_t pmr171_eepromcal_got;
extern volatile uint8_t pmr171_eepromcal_tries;
extern volatile uint8_t pmr171_eepromcal_source;
extern volatile uint16_t pmr171_eepromcal_bad_id; /* the stock id out of range (result 0x15), else 0 */
extern volatile uint8_t pmr171_eepromcal_type;    /* the type used: byte 0, or the board table's for a blank one */
/* 1 once the calibration is in our store (imported now or before): TX needs it */
int Pmr171EepromCal_Loaded(void);
/* The HF drive's inputs (firmware/txswitch txsw_cal_t), read from the serial EEPROM at every
 * start-up, read only, as the stock loads them (docs/reports/tx-cal.md); ok 0: HF key-ups are
 * refused as not known. */
extern txsw_cal_t pmr171_txcal;
extern volatile uint8_t pmr171_txcal_status;     /* eepromcal_status_t of the last load */
void Pmr171EepromCal_LoadTx(void);
/* hf-power: 1 and *pf (when not NULL) by the stock's HF power rule (eepromcal_hfp_factor) for this
 * board at hz and our level's mW (0: full); -1 on the PMR-171's HF path with the rule's inputs not
 * known (HF key-ups refused as not known); 0 not that path (another model, an unknown board,
 * VHF/UHF, no TX path): UHSDR's own factor. */
int Pmr171EepromCal_HfFactor(uint32_t hz, uint8_t step, float *pf);   /* power-steps: our step 1-25 */
/* power-steps-3: 1 when the power is steps 1-25: eepromcal_power_steps of the board's model, else the TX row's (a model not read too) */
int Pmr171EepromCal_PowerSteps(void);
/* power-steps: the step held to the stock's power range (eepromcal_hfp_step), the step itself when not loaded */
uint8_t Pmr171EepromCal_StepInEffect(uint8_t step);

void Pmr171EepromCal_Import(void);
/* import-boot: 1 gives id its default at a settings load; a defaults load reads the ids the import
 * wrote from the store while it holds the mark (marked), so the start that imports keeps them */
int Pmr171EepromCal_LoadDefault(uint16_t id, int load_default, int marked);
/* The stock's per-band trims and TX level (EEPROM_PMR171_FWD_TRIM, _SWR_TRIM,
 * _TX_LEVEL; descriptors in ui_configuration.c): written to the store once, by the
 * import above under the same setting, then loaded like any setting. Never
 * imported, the trims are x1 and the level unset. The level is held for the job
 * that drives TX (eepromcal_bias_dac); nothing here writes the DAC. */
extern eepromcal_bands_t pmr171_cal_bands; /* kept with its descriptors in ui_configuration.c */
/* The stock's band list for our region setting: none -> ALL, ITU 1 and 3 as
 * they are, ITU 2, Canada and US -> ITU 2. */
uint8_t Pmr171EepromCal_Plan(void);
/* The stock's band index for freq_hz on this board (unset model: the PMR-171). */
uint8_t Pmr171EepromCal_BandIndex(uint32_t freq_hz);
/* tx-vu-3: the band index the key-up's TX values come from (eepromcal_band_index_tx) */
uint8_t Pmr171EepromCal_TxBandIndex(uint32_t freq_hz, uint8_t *other);
/* tx-vu-4: the meter's forward trims at freq_hz (eepromcal_fwd_trims_tx): the drive's band, the other neighbour */
void Pmr171EepromCal_FwdTrimsTx(uint32_t freq_hz, uint16_t *drive, uint16_t *other);
/* tx-vu-4: the power factor after a move keyed to hz at our step: never above a key-up's there (eepromcal_hfp_move) */
float Pmr171EepromCal_MoveFactor(uint32_t hz, uint8_t step, float keyed);
void Pmr171EepromCal_UseCoupling(void);   /* tx-vu-3: the held factors (50-150) into the meter; after UiDriver_Init */
int Pmr171EepromCal_CouplingHeld(uint32_t freq_hz);   /* tx-vu-2: 1 when the store gave the frequency's coupling factor at start-up (none from 60 MHz) */
int Pmr171EepromCal_BkCal(int32_t *c);  /* 0: the BK4819 calibration (id 546, 0.1 ppm) loaded, in range */
int Pmr171EepromCal_FmPaLevel(uint8_t band); /* txc-fm-digi: the band's FM PA level 0-7 (ids 521-523, 532-544), -1 not held */
int Pmr171EepromCal_TxIf(uint32_t *hz); /* 0: the TX IF (ids 74, 73, Hz) loaded, 45-200 MHz (txif-import) */

#endif

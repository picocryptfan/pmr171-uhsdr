/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 board: the meters' ADC reads (firmware/meters), set up as the stock's:
 * ADC1 inputs 3 (PA6, battery) and 9 (PB0, PA temperature NTC), ADC3 inputs 1
 * (forward) and 2 (PF9, reflected), one software-started conversion per read.
 * Read only: no threshold acts here (low battery, temperature and SWR limits are
 * the TX protection job's).
 * Returns are int (0 or 1): UHSDR's bool is an int, not C99's.
 */
#ifndef PMR171_METERS_GLUE_H
#define PMR171_METERS_GLUE_H

#include <stdint.h>

/* One read of ADC 1 or 3, input ch, as the stock: rank 1, 1.5 cycles, poll 10 ms. */
uint16_t Pmr171Meters_Read(uint8_t adc, uint8_t ch);
/* The battery and NTC reads on the meters' cadence (meters_tick: every 80 ms), called each
 * main-loop tick with HAL_GetTick() before the TX protection's: pwmt.voltage in 10 mV; true when it changed. */
int Pmr171Meters_Tick(uint32_t ms);
/* RadioManagement_UpdatePowerAndVSWR on this board: the swrm readings. */
int Pmr171Meters_UpdatePowerAndVSWR(void);
/* tx-meter: the power meter's scale (setting 876, % of the stock's watts) */
extern uint16_t pmr171_meter_scale;
/* tx-meter: the last key-up's record (pmr171_txlast, meters_txlast_t), read by run.py diag */
void Pmr171Meters_TxLastKey(int keyed, uint32_t ms, uint32_t hz, int temp_known, int16_t temp_c);
void Pmr171Meters_TxLastTrip(uint8_t reason, int watt, int swr, int heat);
/* The PA temperature in degC; false: unknown (no reading yet, or out of range).
 * The fan rule takes this. */
int Pmr171Meters_PaTempC(int16_t *deg_c);
/* the fan rule's PA temperature: the early reading until the first average */
int Pmr171Meters_FanTempC(int16_t *deg_c);
/* true when the PA temperature was converted and failed (not just not yet) */
int Pmr171Meters_PaTempFailed(void);
/* The start-up row: the NTC read 4 times, as for the fan's first value, into a state of
 * its own; "ok", or "failed" (open or shorted NTC: TX stays refused). */
const char *Pmr171Meters_StartupTempRow(void);

#endif

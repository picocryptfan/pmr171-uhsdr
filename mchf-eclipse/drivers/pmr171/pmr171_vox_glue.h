/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: VOX on USB audio and the OUT-BAND-EN recall rule
 * (-DPMR171_BOARD), from firmware/vox and firmware/bandpull.
 */
#ifndef PMR171_VOX_GLUE_H
#define PMR171_VOX_GLUE_H
#include <stdint.h>
#include "radio_management.h"

extern uint8_t pmr171_band_pull;      /* EEPROM_PMR171_BAND_PULL: 0 keep (default), 1 band start + 3 kHz */
extern uint8_t pmr171_vox_en;         /* EEPROM_PMR171_VOX_EN: 0 off (default) */
extern uint8_t pmr171_vox_threshold;  /* EEPROM_PMR171_VOX_THRESHOLD: 0-100, 0 off, 10 default */

/* Every 10 ms from the main loop, before the PTT handler; never in an interrupt. */
void Pmr171Vox_Tick(void);
/* Ints, not bool: callers see UHSDR's bool (an int) or <stdbool.h>'s _Bool
 * (pmr171_ft8_glue.c, through fx.h), so one type both sides agree on.
 * VOX holds TX (1, else 0): the PTT release timer leaves it keyed, as it does for CAT. */
int Pmr171Vox_Holding(void);
/* VOX is locked after a TOT, a trip or a refused key-up, until it is turned
 * off and on again: the menu shows VOX_EN as LOCKED. */
int Pmr171Vox_Locked(void);

/* The dial for a band being entered: with the rule on, outside band b goes to
 * its start + 3 kHz.  For a recall: a frequency in no ham band goes to the
 * current band's start + 3 kHz.  Rule off, or b the generic band: unchanged. */
uint32_t Pmr171BandPull_Band(uint32_t hz, const BandInfo *b);
uint32_t Pmr171BandPull_Recall(uint32_t hz);

#endif /* PMR171_VOX_GLUE_H */

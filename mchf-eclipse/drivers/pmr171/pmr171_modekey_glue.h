/* SPDX-License-Identifier: GPL-3.0-or-later
 * The MODE key on the radio (firmware/uikeys uk_mode): the mode heard, and a mode set
 * through UHSDR's own mode change, with config id 523 for FT8 and JS8. */
#ifndef PMR171_MODEKEY_GLUE_H
#define PMR171_MODEKEY_GLUE_H
#include <stdint.h>
#define PMR171_MODE_KEYS_DEF 0x7FFu   /* uikeys.h UK_MODE_KEYS_DEF: every mode */
#define PMR171_MODE_KEYS_ALL 0x7FFu   /* WSPR bit 10, FreeDV bit 9; RTTY to JS8 keep bits 5 to 8 */
extern uint16_t pmr171_mode_keys;     /* EEPROM_PMR171_MODE_KEYS: the press list */
unsigned Pmr171ModeKey_Now(void);     /* the uk_mode heard, UK_MODES for one not in the list */
int Pmr171ModeKey_Set(unsigned mode); /* 0: refused (sending or tuning, as UHSDR's own MODE) */
#endif

/* SPDX-License-Identifier: GPL-3.0-or-later
 * The MODE key on the radio (firmware/uikeys uk_mode): the mode heard, and a mode set
 * through UHSDR's own mode change, with config id 523 for FT8 and JS8. decoders-mode: a decoder
 * mode (FT4 to WeFax) sets 523 or 540 itself, and every digital mode starts on its usual
 * frequency for the band (firmware/uimodes um_dial_*), or where the operator last left it. */
#ifndef PMR171_MODEKEY_GLUE_H
#define PMR171_MODEKEY_GLUE_H
#include <stdint.h>
#define PMR171_MODE_KEYS_DEF 0xFFFu   /* uikeys.h UK_MODE_KEYS_DEF: every mode */
#define PMR171_MODE_KEYS_ALL 0xFFFu   /* DIGI bit 11, WSPR bit 10, FreeDV bit 9; RTTY to JS8 keep bits 5 to 8 */
unsigned Pmr171ModeKey_Now(void);     /* the uk_mode heard, UK_MODES for one not in the list */
int Pmr171ModeKey_Set(unsigned mode); /* 0: refused (sending or tuning, as UHSDR's own MODE); 1 set;
                                        2 set, a digital mode with no usual frequency here: tuned as it was */
#endif

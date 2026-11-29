/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 front panel keys for UHSDR's keypad layer (firmware/keys).
 */
#ifndef PMR171_KEYS_GLUE_H
#define PMR171_KEYS_GLUE_H

#include <stdint.h>

void     Pmr171Keys_Init(void);
/* One scan, debounced: UHSDR button bits (1 << BUTTON_*_PRESSED); raw gets the
 * debounced stock key codes. */
uint32_t Pmr171Keys_Scan(uint32_t *raw);

#endif

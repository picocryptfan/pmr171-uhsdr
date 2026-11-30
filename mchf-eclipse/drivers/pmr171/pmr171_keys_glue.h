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
uint32_t Pmr171Keys_Physical(void);   /* the last scan's panel keys, without the link's */
int Pmr171Keys_FromPanel(uint8_t code); /* the key's latest press was the panel's (marked as it began) */
/* The main tuning encoder: set up PD4/PD5 and EXTI 4; the edge handler; the count
 * UHSDR reads in place of its dial timer's (0 to ENCODER_RANGE, wrapping). */
void     Pmr171Keys_EncoderInit(void);
void     Pmr171Keys_EncoderEdge(void);
uint32_t Pmr171Keys_EncoderCount(void);

#endif

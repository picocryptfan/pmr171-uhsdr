/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 front panel keys for UHSDR's keypad layer (firmware/keys).
 */
#ifndef PMR171_KEYS_GLUE_H
#define PMR171_KEYS_GLUE_H

#include <stdint.h>

void     Pmr171Keys_Init(void);
int      Pmr171Keys_MenuHeldAtStart(void);   /* MENU held at power-on (rx-waterfall-2) */
/* One scan, debounced: UHSDR button bits (1 << BUTTON_*_PRESSED); raw gets the
 * debounced stock key codes. */
uint32_t Pmr171Keys_Scan(uint32_t *raw);
uint32_t Pmr171Keys_Physical(void);   /* the last scan's panel keys, without the link's */
int Pmr171Keys_FromPanel(uint8_t code); /* the key's latest press was the panel's (marked as it began) */
int Pmr171Keys_Began(uint8_t code, uint32_t *ms); /* when the key's latest press began; 0 when none is on record */
/* The main tuning encoder: set up PD4/PD5 and EXTI 4; the edge handler; the count
 * UHSDR reads in place of its dial timer's (0 to ENCODER_RANGE, wrapping). */
void     Pmr171Keys_EncoderInit(void);
void     Pmr171Keys_EncoderEdge(void);
uint32_t Pmr171Keys_EncoderCount(void);
int32_t  Pmr171Keys_LinkSteps(void);       /* link-keys: the link's turns for the dial, taken */
int32_t  Pmr171Keys_LinkStepsLeft(void);   /* and not yet taken */

/* Read over SWD by symbol (`pmr171_keylog`, tools/swd/run.py's key-code row), so the
 * keys with no name yet are named on the radio. Written only by Pmr171Keys_Scan. */
#define PMR171_KEYLOG_MAGIC 0x4B455953u   /* "KEYS" */
typedef struct {
    uint32_t magic;
    uint32_t last;    /* the last key event: code | kind << 8 (1 short, 2 long) | 1 << 16 from the panel */
    uint32_t count;   /* key events since start */
    uint32_t seen;    /* one bit per code that has made an event */
    uint32_t timing;  /* the last event: held ms (low 16) | ms since the event before (high 16), capped */
} pmr171_keylog_t;
extern volatile pmr171_keylog_t pmr171_keylog;

#endif

/* PMR-171: WSPR's own screen, in place of the FT8 view when the mode setting is WSPR
 * (523 value 7). Receive only: nothing here keys. The modes glue keeps the key line
 * and the key's message line; this draws the rest. */
#ifndef PMR171_WSPR_UI_H
#define PMR171_WSPR_UI_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "uimodes.h"
bool Pmr171WsprUi_On(void);                    /* the mode setting is WSPR */
void Pmr171WsprUi_Draw(uint8_t top);           /* the whole view but the key line; top: the first row shown */
void Pmr171WsprUi_Tick(uint8_t top, bool line); /* each 100 ms: the strip, the slot bar, new decodes; the status line unless a key's message is over it */
void Pmr171WsprUi_List(uint8_t top);           /* ▲▼ or the knob */
void Pmr171WsprUi_Head(void);                  /* the column names, 22 to 38: a key's message goes over them, not the status line */
void Pmr171WsprUi_Line(void);                  /* the status line, 208 to 224 */
uint16_t Pmr171WsprUi_LineN(void);             /* times the status line was drawn: a key's message over it needs drawing again */
unsigned Pmr171WsprUi_Lines(void);             /* the places the list can scroll to: 1 while it fits */
size_t Pmr171WsprUi_Bar(const um_pair_t **p);  /* the key line's pairs */
#endif

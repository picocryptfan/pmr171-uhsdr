/* PMR-171: JS8's own screen, in place of the FT8 view when the mode setting is JS8
 * (523 values 3-6). Receive only: nothing here keys. The modes glue keeps the key
 * line and the key's message line; this draws the rest. */
#ifndef PMR171_JS8_UI_H
#define PMR171_JS8_UI_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "uimodes.h"
bool Pmr171Js8Ui_On(void);                            /* the mode setting is JS8 */
void Pmr171Js8Ui_Draw(uint8_t sel, uint8_t sort);     /* the whole view but the two key lines */
unsigned Pmr171Js8Ui_Tick(uint8_t sel, uint8_t sort); /* each 100 ms: what changed; the decode count */
void Pmr171Js8Ui_List(uint8_t sel, uint8_t sort);     /* the knob or a new sort */
void Pmr171Js8Ui_Line(void);                          /* the receive line, 206 to 228 */
uint16_t Pmr171Js8Ui_LineN(void);                     /* times the receive line was drawn: a key's message over it needs drawing again */
unsigned Pmr171Js8Ui_Lines(void);                     /* the decodes listed */
size_t Pmr171Js8Ui_Bar(const um_pair_t **p);          /* the key line's pairs */
#endif

/* PMR-171: typed CW (firmware/cwtext) keyed on UHSDR's straight-key path, the way CAT keys CW:
 * TEXT_SEND target 1 from the open protocol. TX only: nothing here is in the receive-only image. */
#ifndef PMR171_CWTEXT_GLUE_H
#define PMR171_CWTEXT_GLUE_H
#include <stdint.h>              /* no stdbool.h: UHSDR has its own bool */

struct oproto_msg;
/* The operator's PTT or key was pressed (the Bluetooth mic, the PTT and paddle lines, a link's or
 * CAT's PTT): every automatic sender stops, its key up at the next audio block and its TX request
 * dropped. Called before the press does its own work, which is then as before. Both images: the
 * receive-only one has no automatic sender, so there it only counts. */
void     Pmr171Ptt_Press(void);
uint32_t Pmr171Ptt_Presses(void);   /* a sender that polls (the ARQ later) watches this count */
#ifndef PMR171_RX_ONLY
/* The audio interrupt, once a block from CwGen_Process: -1 not sending, 0 key up, 1 key down. */
int  Pmr171CwText_Tick(void);
/* TEXT_SEND: 0, or the OPE_ code to answer with (the link has let it through: control, or a stop). */
int  Pmr171CwText_Send(int port, uint8_t target, uint8_t flags, const uint8_t *text, uint16_t len);
/* TEXT_STATE for a target (1 to 3; 2 and 3 have no queue here: room 0). */
void Pmr171CwText_State(uint8_t target, struct oproto_msg *a);
/* The main loop: the TX request and the stop rules. >= 0: push *a (TEXT_STATE) to that port. */
int  Pmr171CwText_Poll(uint32_t now, struct oproto_msg *a);
/* Key up within one keyer tick, the queue emptied. */
void Pmr171CwText_Cancel(void);
#endif
#endif

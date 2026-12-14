/* SPDX-License-Identifier: GPL-3.0-or-later
 * The menu over the open protocol (docs/protocol.md §3, MENU_READ to SET_VALUE): the Settings
 * table's groups and rows, walked by firmware/menuwalk; each value read and set through the row's
 * own get and set, as the Settings page does (menu-out: UHSDR's menu is out of the image). */
#ifndef PMR171_MENU_GLUE_H
#define PMR171_MENU_GLUE_H
#include <stdint.h>
struct oproto_msg;

/* false: no room now, stop (the client asks again from MENU_END's next) */
/* Ints, not bool: UHSDR's bool differs from <stdbool.h>'s. */
typedef int (*Pmr171MenuSend)(const struct oproto_msg *m, int seq);

uint16_t Pmr171Menu_Read(uint16_t first, uint16_t count, int seq, Pmr171MenuSend send);   /* MENU_ITEMs; the next position */
int  Pmr171Menu_Get(uint16_t id, int seq, Pmr171MenuSend send);                           /* SETTING, or an error code */
int  Pmr171Menu_Step(uint16_t id, int8_t steps, int tx_busy, int seq, Pmr171MenuSend send);
int  Pmr171Menu_Set(uint16_t id, int32_t value, int tx_busy, int seq, Pmr171MenuSend send);
/* SET_VALUE's and SET_STEP's steps are capped per pass (menuwalk.h MW_PASS_STEPS, _TX): Step, Set and SetMore give
 * 0 (replied), an error code, or MW_PENDING (-1: call SetMore on the next pass). */
int  Pmr171Menu_SetMore(int tx_busy, Pmr171MenuSend send);
void Pmr171Menu_SetCancel(void);
void Pmr171Menu_PassBegin(int tx_busy);
/* mode-row-push: a push to every port reading settings but one (-1: every one); 1 when sent or no port to send to */
typedef int (*Pmr171MenuPushBut)(const struct oproto_msg *m, int but_port);
void Pmr171Menu_PushPoll(Pmr171MenuSend send, Pmr171MenuPushBut but);   /* a few items a pass: SETTING with bit 1 when one changed,
                                                                          * and rows a link changed, to the other links */
void Pmr171Menu_PushReset(void);

/* The mode panels' UHSDR rows (uikeys UK_SRC_MENU, ctl a uk_menu_item): the value, a change
 * made one encoder step at a time through the item's own handler (none while transmitting),
 * and the menu's own text for it. */
int32_t Pmr171Menu_ModeGet(unsigned ctl);
void Pmr171Menu_ModeSet(unsigned ctl, int32_t v);
void Pmr171Menu_ModeText(unsigned ctl, char *buf, unsigned n);
#include <stddef.h>
/* the settings table on the link (docs/protocol.md 0x87-0x89): 0 or an ERROR code */
int Pmr171Menu_Desc(uint16_t id, uint16_t from, size_t room, int seq, Pmr171MenuSend send);
int Pmr171Menu_Text(uint16_t id, const uint8_t *text, uint8_t n, int tx_busy, int seq, Pmr171MenuSend send);
#endif

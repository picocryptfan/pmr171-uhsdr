/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the open protocol (../../firmware/oproto, docs/protocol.md
 * in pmr171-open-source) on the USB serial port, beside the stock CAT and UHSDR's
 * FT-817 driver.  Built with -DPMR171_CAT and -DPMR171_BOARD.
 *
 * The CDC interrupt offers each OUT packet to Pmr171Oproto_UsbReceive first: a
 * packet starting C3 5A, or any packet while one of our frames is open, goes to a
 * ring the main loop drains into the link.  The line-state request goes through the
 * RTS rule (../../firmware/rtsrule), and UHSDR's virtual RTS PTT reads the rule's
 * answer (Pmr171Oproto_RtsLines).  PTT from the link only once the operator
 * accepts the client on the radio, through RadioManagement_Request_TxOn and the
 * TX check.  Ints, not bool: UHSDR's bool differs from <stdbool.h>'s.
 */
#ifndef PMR171_OPROTO_GLUE_H
#define PMR171_OPROTO_GLUE_H
#include <stdint.h>
#include "usbd_cdc_if.h"
/* USB interrupt: 1 when the packet is ours (and taken). */
int  Pmr171Oproto_UsbReceive(const uint8_t *buf, uint32_t len);
/* USB interrupt: a SET_CONTROL_LINE_STATE request's wValue. */
void Pmr171Oproto_UsbLines(uint16_t wValue);
/* The lines as UHSDR's FT-817 driver sees them: DTR as sent, RTS as the rule keys. */
CdcVcp_CtrlLines_t *Pmr171Oproto_RtsLines(void);
/* Main loop, from CatDriver_HandleProtocol: connected is the USB device state. */
void Pmr171Oproto_Poll(int connected);
void Pmr171Oproto_PassStart(void);   /* review-pf2b: a main-loop pass begins; the poll's per-pass caps reset at its next call */
/* The link holds a key request (counted as CAT PTT, as the watchdogs expect). */
int  Pmr171Oproto_PttActive(void);
/* The serial update's UPDATE_STATE pushed on port (0 USB, 1 Bluetooth): the confirm closed or refused. */
void Pmr171Oproto_UpdateState(int port, uint8_t state, uint8_t reason);
int  Pmr171Oproto_InControl(int port);   /* the port's session holds control (FT8 sends stop when it doesn't) */
int  Pmr171Oproto_AskPort(void);         /* mode-row-push: the port whose SET_VALUE, SET_STEP or SET_TEXT runs now, else -1 */
int  Pmr171Oproto_MenuPort(void);        /* the port whose SET_VALUE or SET_STEP is running a menu row now, else -1 */
/* A HELLO came since DTR rose: the port is ours, so DTR is no CW key and RTS no PTT. */
int  Pmr171Oproto_PortClaimed(void);
/* TX left the TX policy's bound after the key-up (RadioManagement_ChangeFrequency): the link's key-up ends. */
void Pmr171Oproto_TxRefused(uint8_t txcheck);
/* tx-indicator: a refused key-up from any source.  A keyed port is released as
 * Pmr171Oproto_TxRefused does; with listeners, every other port past HELLO gets
 * PTT_STATE off, reason 1 (the TX check), with txcheck. */
void Pmr171Oproto_TxRefusedAll(uint8_t txcheck, int listeners);
/* Bluetooth (pmr171_bt_glue.c, main loop): a byte of ours from USART1, 1 while a frame is open. */
int  Pmr171Oproto_BtHold(void);   /* our Bluetooth link is at its pass cap: leave the bytes in the ring */
int  Pmr171Oproto_BtFeed(uint8_t b);
/* KISS on USART1 from btmod: 1 in a frame, 0 it ended, -1 not KISS's */
int  Pmr171Oproto_BtKiss(uint8_t b);
/* a frame decoded on the air, as KISS data to each port that sent KISS since it opened */
void Pmr171Oproto_KissOut(const uint8_t *frame, uint16_t len);
/* Bluetooth: the module's link dropped; the port's session ends as USB's does on close. */
void Pmr171Oproto_BtClosed(void);
/* The keyboard: 1 when the accept prompt took this UHSDR button. */
int  Pmr171Oproto_Key(uint32_t button);
int  Pmr171Oproto_LinkState(int port, const char **client);   /* 1 a session, 2 in control, 4 asking (port 0 USB, 1 Bluetooth) */
int  Pmr171Oproto_PushTuner(void);       /* TUNER_STATE to every session: -1 none, 0 not taken, 1 taken */
int  Pmr171Oproto_Asking(void);      /* a port's or the mic's prompt is up: RIGHT and LEFT go to it first */
int  Pmr171Oproto_PanelKey(int allow);   /* a short RIGHT or LEFT from our key glue: 1 when the link code used it */
/* FT8_LIST pushes (pmr171_ft8_glue.c): -1 when no port wants them, else whether one took it. */
struct oproto_msg;
int  Pmr171Oproto_PushAll(const struct oproto_msg *m);
int  Pmr171Oproto_PushFt8(const struct oproto_msg *m);
int  Pmr171Oproto_PushDecode(const struct oproto_msg *m);
void Pmr171Oproto_SendError(int port, uint8_t code, uint8_t type, uint8_t seq);   /* ERROR on a port with a session */   /* DECODE: as PushFt8 */
int  Pmr171Oproto_PushSat(void);    /* SAT_STATE to every session: -1 none, else whether each took it */

/* usb-control: the "USB control" setting (Links), OPCTL_USB_*: Allow grants the USB cable control without the prompt */
extern uint8_t pmr171_usb_control;
#endif

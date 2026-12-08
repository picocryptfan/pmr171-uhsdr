/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: APRS sending on FM (1200 baud AFSK): position beacons and frames sent from the link,
 * keyed through the same TX request and TX check as CAT TX and FT8 (pmr171_aprs_glue.c).
 */
#ifndef PMR171_APRS_GLUE_H
#define PMR171_APRS_GLUE_H
#include <stdint.h>

#define APRS_INT_DEFAULT    0u      /* APRS BEACON: minutes, 0 off */
#define APRS_INT_MAX        60u
#define APRS_SSID_DEFAULT   9u
#define APRS_SSID_MAX       15u
#define APRS_PATH_DEFAULT   1u      /* 0 none, 1 WIDE1-1, 2 WIDE1-1,WIDE2-1 */
#define APRS_PATH_MAX       2u
#define APRS_SYM_DEFAULT    0u      /* 0 car, 1 house, 2 walker, 3 bicycle, 4 truck, 5 boat */
#define APRS_SYM_MAX        5u
#define KISS_TNC_DEFAULT    0u      /* KISS TNC: frames from a KISS program sent on the air; off */

/* why the last send ended */
enum { APRS_S_NONE = 0, APRS_S_STOP, APRS_S_REFUSED, APRS_S_ENDED, APRS_S_OTHER, APRS_S_LINK, APRS_S_MODE,
       APRS_S_OFF, APRS_S_DONE, APRS_S_TIME, APRS_S_FREQ, APRS_S_PATH,
       APRS_S_CLOSED, APRS_S_HOLD };

extern uint8_t pmr171_aprs_int, pmr171_aprs_ssid, pmr171_aprs_path, pmr171_aprs_sym, pmr171_kiss_tnc;

void Pmr171Aprs_Tick(void);                     /* the main loop, each pass */
int  Pmr171Aprs_Holding(void);                  /* a send keyed, from its key-up to its unkey */
void Pmr171Aprs_Stop(void);                     /* the link's PTT off: ends a send, as any */
/* PACKET with flags bit 0 from a link in control: 0, or an OPE_ error (nothing sent); a key-up
 * refused later answers ERROR TX_REFUSED about seq on that port */
int  Pmr171Aprs_SendFrame(int port, uint8_t seq, const uint8_t *frame, uint16_t len);
/* A KISS data frame from port (0 USB, 1 Bluetooth): 0 queued for the channel, else an OPE_ code.
 * Refused with KISS TNC off and in the receive-only image; sent through the same TX request. */
int  Pmr171Aprs_SendKiss(int port, const uint8_t *frame, uint16_t len);
struct kiss_settings;
/* KISS's TX delay, persistence, slot time and TX tail, held to bounds; the beacon's too; not stored */
void Pmr171Aprs_KissAccess(const struct kiss_settings *s);
/* The port (0 USB, 1 Bluetooth) closed: its queued KISS frame dropped, a KISS send from it ended */
void Pmr171Aprs_KissClosed(int port);
const char *Pmr171Aprs_PathName(uint8_t i);
const char *Pmr171Aprs_SymbolName(uint8_t i);
/* The APRS app (receive only): a frame heard (its FCS cut) filed in the app's store; what its screen reads */
void Pmr171Aprs_FrameRx(const uint8_t *f, uint16_t n);
struct aa_screen;
void Pmr171Aprs_Screen(struct aa_screen *v);
#endif

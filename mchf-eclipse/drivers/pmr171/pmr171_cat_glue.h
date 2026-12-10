/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: glue between the portable CAT and channel modules
 * (../../firmware/cat, ../../firmware/channel in the pmr171-open-source repo)
 * and UHSDR.  Built only with -DPMR171_CAT.  It provides the CatDriver_* exports
 * (cat_driver.h), so the main loop, the CW keyer and the menu need no changes, and
 * UHSDR's FT-817 driver is built beside it under the Ft817Cat_ prefix
 * (pmr171_ft817.c).
 *
 * The USB CDC interrupt hands each OUT packet to Pmr171Cat_UsbReceive, which sorts
 * it as the stock does: a packet starting A5 A5 goes to a ring that the main loop
 * (CatDriver_HandleProtocol) drains into cat_rx(..., CAT_IF_USB, ...); every other
 * packet goes to the FT-817 driver.  Both reply on the same CDC IN endpoint.
 */
#ifndef PMR171_CAT_GLUE_H
#define PMR171_CAT_GLUE_H

#include "cat_driver.h"

/* Sets up the channel manager and the CAT context.  Called on the first
 * CatDriver_HandleProtocol(); safe to call again. */
void Pmr171Cat_Init(void);

/* UHSDR's FT-817 driver (pmr171_ft817.c) is one instance for every link: its
 * replies go to the link that last gave it bytes (USB or RS-232), through
 * Pmr171Cat_Ft817Send, and pmr171_ft817_link stands in for the USB handle it
 * tests before each reply (configured while that link is RS-232). */
struct pmr171_ft817_link { uint8_t dev_state; };
extern struct pmr171_ft817_link pmr171_ft817_link;
uint8_t Pmr171Cat_Ft817Send(uint8_t *buf, uint16_t len);

/* The USB CDC receive interrupt (usbd_cdc_if.c): one OUT packet. */
void Pmr171Cat_UsbReceive(const uint8_t *buf, uint32_t len);
void Pmr171Cat_ServiceMid(void);   /* parity-fix-2: USB CAT bytes answered mid-pass (main loop only) */
/* The current display spectrum, `points` (1-512) bytes picked from UHSDR's
 * 512, low frequency first, the full span centred; any rate, never waits.
 * Returns points, or 0 before the first FFT.  CAT 0x39's and the open
 * protocol's source. */
uint16_t Pmr171Spectrum_Read(uint8_t *out, uint16_t points);

/* The receive panel settings with no UHSDR field (docs/reports/rx-panels.md),
 * defined in ui_configuration.c; ranges and steps from firmware/rxpanel. */
#define PMR171_RFG_DEFAULT  54u   /* the owner's best by ear (audio-stock, test 4); the stock's code default is 40 */
#define PMR171_RFG_MAX      100u  /* 48 with B */
#define PMR171_AB_A         0u
#define PMR171_AB_B         1u
#define PMR171_HVOL_DEFAULT 64u   /* dead-settings: the handset top spkvol measured (the stock's code: 73) */
#define PMR171_HVOL_MIN     50u
#define PMR171_HVOL_MAX     80u
extern uint8_t pmr171_rfg;   /* sent as the SPI4 gain word (pmr171_pll_glue) */
extern uint8_t pmr171_ab;    /* saved; narrows RFG; drives no pin yet */
extern uint8_t pmr171_cw_practice; /* the CW_SET panel's TRAINING: CW practice, the paddles sound the
                                    * sidetone in receive and TX is refused (dead-settings) */
extern uint8_t pmr171_hvol;  /* the AF panel's HVOL: the handset's level, codec register 3 at the
                              * top step (spkvol_map_hvol, Codec_VolumeLineOut; dead-settings) */

/* The TX backstop and the link's take-back: both CAT drivers' PTT flags clear, so
 * HandlePttOnOff's release runs and no CAT key-up outlives them. The program's next
 * PTT on keys again only through the TX check. */
void CatDriver_DropPtt(void);
/* cat-modes: the mode rule CAT 0x0A and the link's STATE_SET share (cat_dispatch.h's cat_rsel) */
struct cat_rsel;
void Pmr171Cat_ModeNow(uint8_t dmod, struct cat_rsel *s);   /* UHSDR's demod mode, with ts's CW and DIGI sides */
uint8_t Pmr171Cat_ModeDemod(uint8_t rm);                    /* enum cat_rmode to UHSDR's demod mode */
int Pmr171Cat_ModeApply(const struct cat_rsel *want, int digi_named);   /* in RX only: 1 when the mode moved */
/* The quick panels: a receive panel control (rxp_ctl_t) or CW panel control (cwp_ctl_t:
 * KEY, STF and SPEED only) read as CAT reads it and set as CAT sets it. */
int32_t Pmr171Cat_RxGet(int c);
void Pmr171Cat_RxSet(int c, int32_t v);
int32_t Pmr171Cat_CwGet(int c);
void Pmr171Cat_CwSet(int c, int32_t v);
void Pmr171Cat_SetSplit(bool on);   /* dead-keys: the SPLIT key, through glue_set_split */
#endif /* PMR171_CAT_GLUE_H */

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

#endif /* PMR171_CAT_GLUE_H */

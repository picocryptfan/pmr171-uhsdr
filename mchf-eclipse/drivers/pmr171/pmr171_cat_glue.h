/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: glue between the portable CAT and channel modules
 * (../../firmware/cat, ../../firmware/channel in the pmr171-open-source repo)
 * and UHSDR.  Built only with -DPMR171_CAT, in place of drivers/cat/cat_driver.c:
 * it provides the same CatDriver_* exports (cat_driver.h), so the USB CDC
 * receive path, the main loop, the CW keyer and the menu need no changes.
 *
 * Bytes from the USB CDC interrupt go into a ring buffer
 * (CatDriver_InterfaceBufferAddData); the main loop (CatDriver_HandleProtocol)
 * drains it into cat_rx(..., CAT_IF_USB, ...).  Replies go out over CDC.
 */
#ifndef PMR171_CAT_GLUE_H
#define PMR171_CAT_GLUE_H

#include "cat_driver.h"

/* Sets up the channel manager and the CAT context.  Called on the first
 * CatDriver_HandleProtocol(); safe to call again. */
void Pmr171Cat_Init(void);

#endif /* PMR171_CAT_GLUE_H */

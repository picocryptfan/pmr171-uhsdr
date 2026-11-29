/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: UHSDR's FT-817 CAT driver (drivers/cat/cat_driver.c),
 * built unchanged beside the PMR-171 CAT glue (-DPMR171_CAT).  Both define the
 * cat_driver.h exports; here, and only in this file, the FT-817 driver's
 * clashing ones take the Ft817Cat_ prefix, so no upstream file is renamed or
 * changed.  The glue (pmr171_cat_glue.c) owns the CatDriver_* names, sends it
 * every USB packet that is not PMR-171 CAT, and runs its protocol loop.
 */
#define CatDriver_GetInterfaceState      Ft817Cat_GetInterfaceState
#define CatDriver_InterfaceBufferAddData Ft817Cat_InterfaceBufferAddData
#define CatDriver_HandleProtocol         Ft817Cat_HandleProtocol
#define CatDriver_CloneOutStart          Ft817Cat_CloneOutStart
#define CatDriver_CloneInStart           Ft817Cat_CloneInStart
#define CatDriver_CWKeyPressed           Ft817Cat_CWKeyPressed
#define CatDriver_CatPttActive           Ft817Cat_CatPttActive
/* Replies go to the link the FT-817 bytes came from (pmr171_cat_glue.h): the
 * real CDC and USB declarations first, then the names the driver uses. */
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "pmr171_cat_glue.h"
#define CDC_Transmit_FS                  Pmr171Cat_Ft817Send
#define hUsbDeviceFS                     pmr171_ft817_link
#include "../cat/cat_driver.c"

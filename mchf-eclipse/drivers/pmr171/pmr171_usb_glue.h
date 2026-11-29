/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the USB-C device as the stock's (-DPMR171_BOARD).
 * Ids and strings come from firmware/usbid (usb_ident.h), keyed by the saved
 * model identity; the USB/SDR setting picks what the radio sends the PC.
 */
#ifndef PMR171_USB_GLUE_H
#define PMR171_USB_GLUE_H
#include <stdint.h>

/* EEPROM_PMR171_USB_SDR, defined in ui_configuration.c.  What the radio-to-PC
 * USB audio stream carries in receive, whatever the TX audio source is. */
#define PMR171_USB_SDR_AUDIO 0u   /* USB: receive audio (the default) */
#define PMR171_USB_SDR_IQ    1u   /* SDR: I/Q */
extern uint8_t pmr171_usb_sdr;

#endif /* PMR171_USB_GLUE_H */

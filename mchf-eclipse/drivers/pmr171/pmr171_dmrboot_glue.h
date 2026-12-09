/* SPDX-License-Identifier: GPL-3.0-or-later
 * The DMR boot block's link messages (oproto 0xC0-0xC3, firmware/dmrboot) over the config
 * store's blob records (Pmr171Flash_BlobPut, Pmr171Flash_BlobGet: sectors 10-11). */
#ifndef PMR171_DMRBOOT_GLUE_H
#define PMR171_DMRBOOT_GLUE_H
#include <stdint.h>
#define PMR171_DMRBOOT_STATE_LEN 9u   /* dmrboot.h's DMRBOOT_STATE_LEN */
/* type and payload: a client's DMRBOOT_*; busy: transmitting. Fills out with the
 * DMRBOOT_STATE answer and returns its length. */
uint16_t Pmr171DmrBoot_Answer(uint8_t type, const uint8_t *p, uint16_t n, int busy, uint8_t out[PMR171_DMRBOOT_STATE_LEN]);
#endif

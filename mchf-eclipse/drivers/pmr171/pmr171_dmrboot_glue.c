/* SPDX-License-Identifier: GPL-3.0-or-later
 * The DMR boot block's store glue: see pmr171_dmrboot_glue.h. Nothing here sends the block
 * to the module yet (DMR job 5, dmr-hpi). */
#include "uhsdr_board.h"     /* first: UHSDR's own bool and the chip family, before uhsdr_flash.h */
#include "pmr171_dmrboot_glue.h"
#include "uhsdr_flash.h"
#include "dmrboot.h"         /* after UHSDR's headers: its <stdbool.h> would change their bool */

_Static_assert(PMR171_DMRBOOT_STATE_LEN == DMRBOOT_STATE_LEN, "the answer's length");

static int blob_put(void *ctx, uint8_t form, const uint8_t rec[DMRBOOT_LEN]) { (void)ctx; return Pmr171Flash_BlobPut(form, rec); }
static int blob_get(void *ctx, uint8_t form, uint8_t rec[DMRBOOT_LEN]) { (void)ctx; return Pmr171Flash_BlobGet(form, rec); }
static const struct dmrboot_io io = { NULL, blob_put, blob_get, dmrboot_hashes };
static struct dmrboot_rx rx;   /* the block being received: 2 KB */
static uint8_t started;

uint16_t Pmr171DmrBoot_Answer(uint8_t type, const uint8_t *p, uint16_t n, int busy, uint8_t out[PMR171_DMRBOOT_STATE_LEN])
{
    if (!started) { dmrboot_init(&rx); started = 1; }
    return (uint16_t)dmrboot_answer(&rx, &io, type, p, n, busy != 0, out);
}

/* The key slots over the config store. The store wipes its flash words once
 * written; keyslot wipes its records; the link wipes a KEY_SET's master in
 * its frame buffer (firmware/oproto). No master is kept anywhere else. */
#include "uhsdr_board.h"     /* first: UHSDR's own bool and the chip family, before uhsdr_flash.h */
#include "pmr171_crypt_glue.h"
#include "uhsdr_flash.h"

static int key_put(void *ctx, uint8_t slot, const uint8_t rec[KEYSLOT_REC])
{
    (void)ctx;
    return Pmr171Flash_KeyPut(slot, rec);
}

static int key_get(void *ctx, uint8_t slot, uint8_t rec[KEYSLOT_REC])
{
    (void)ctx;
    return Pmr171Flash_KeyGet(slot, rec);
}

static const struct keyslot_io key_io = { key_put, key_get, 0 };

const struct keyslot_io *Pmr171Crypt_Io(void) { return &key_io; }

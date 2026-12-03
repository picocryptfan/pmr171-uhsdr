/* The key slots over the config store. The store wipes its flash words once
 * written; keyslot wipes its records; the link wipes a KEY_SET's master in
 * its frame buffer (firmware/oproto). No master is kept anywhere else. */
#include "uhsdr_board.h"     /* first: UHSDR's own bool and the chip family, before uhsdr_flash.h */
#include "pmr171_crypt_glue.h"
#include "uhsdr_flash.h"
#include "oproto.h"
#include "cryptlink.h"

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

uint8_t pmr171_crypt_on = CRYPT_ON_DEFAULT, pmr171_crypt_slot = CRYPT_SLOT_DEFAULT, pmr171_crypt_rx = CRYPT_RX_DEFAULT;
uint8_t pmr171_crypt_own = CRYPT_OWN_DEFAULT, pmr171_crypt_target = CRYPT_TARGET_DEFAULT;

static struct cryptlink C;
static bool up;

/* The RNG: HSI48 its clock, then RNGEN; a clock that never starts shows as an RNG fault
 * (rng_h7_read32), so a sealed send is refused, never sent with a weak session. */
static void rng_on(void)
{
#if defined(STM32H7)
    __HAL_RCC_HSI48_ENABLE();
    for (uint32_t i = 0; i < 100000u && !__HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY); i++) {}
    __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
    __HAL_RCC_RNG_CLK_ENABLE();
    ((struct rng_h7_regs *)RNG_H7_BASE)->cr |= RNG_H7_CR_RNGEN;
#endif
}

static struct cryptlink *cl_get(void)
{
    if (!up) {
        static const struct rng_port port = { rng_h7_read32, (void *)RNG_H7_BASE };
        rng_on();
        cryptlink_init(&C, &port);
        (void)cryptlink_keys_reload(&C, &key_io);
        up = true;
    }
    const struct cryptlink_cfg cfg = { pmr171_crypt_on, pmr171_crypt_slot, pmr171_crypt_rx, pmr171_crypt_own, pmr171_crypt_target };
    cryptlink_config(&C, &cfg);
    return &C;
}

void Pmr171Crypt_KeysChanged(void)
{
    (void)cryptlink_keys_reload(cl_get(), &key_io);
}

uint16_t Pmr171Crypt_Seal(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint8_t *err)
{
    const int r = cryptlink_send(cl_get(), f, n, out, max);
    if (r > 0) { *err = 0; return (uint16_t)r; }
    *err = r == CL_REFUSED_LEN ? OPE_BAD_VALUE : OPE_TX_REFUSED;
    return 0;
}

int Pmr171Crypt_Open(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint16_t *outn)
{
    size_t on = 0;
    uint8_t kind = 0;
    const int r = cryptlink_recv(cl_get(), f, n, out, max, &on, &kind);
    *outn = (uint16_t)on;
    return r == CL_RX_PASS;
}

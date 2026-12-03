/* The key slots (firmware/keyslot) over the config store's key records
 * (Pmr171Flash_KeyPut, Pmr171Flash_KeyGet: sectors 10-11). */
#ifndef PMR171_CRYPT_GLUE_H
#define PMR171_CRYPT_GLUE_H
#include "keyslot.h"
const struct keyslot_io *Pmr171Crypt_Io(void);
#endif

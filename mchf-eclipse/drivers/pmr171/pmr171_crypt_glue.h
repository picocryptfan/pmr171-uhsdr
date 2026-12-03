/* The key slots (firmware/keyslot) over the config store's key records
 * (Pmr171Flash_KeyPut, Pmr171Flash_KeyGet: sectors 10-11). */
#ifndef PMR171_CRYPT_GLUE_H
#define PMR171_CRYPT_GLUE_H
#include "keyslot.h"
const struct keyslot_io *Pmr171Crypt_Io(void);
/* The status strip's words (cryptlink_words): lock "Crypt 3F2A" with Crypt on, rx the last receive. */
void Pmr171Crypt_Words(char *lock, size_t nl, char *rx, size_t nr);
/* The settings (design §4), kept in the config store: Crypt (0 off, 1 on), Crypt key (slot 1-4),
 * Crypt receive (0 clear and sealed, 1 sealed only), OWN ID (1-255), Target ID (0-255, 0 everyone). */
extern uint8_t pmr171_crypt_on, pmr171_crypt_slot, pmr171_crypt_rx, pmr171_crypt_own, pmr171_crypt_target;
#define CRYPT_ON_DEFAULT     0u
#define CRYPT_SLOT_DEFAULT   1u
#define CRYPT_RX_DEFAULT     0u
#define CRYPT_OWN_DEFAULT    1u
#define CRYPT_TARGET_DEFAULT 0u
/* The key slots changed (KEY_SET, KEY_CLEAR): the held keys again. */
void Pmr171Crypt_KeysChanged(void);
#ifdef PMR171_HOPSYNC_H
hs_clock_t *Pmr171Crypt_Clock(void);           /* the one time base (hop glue) */
#endif
uint64_t Pmr171Crypt_TickUs(void);       /* SysTick's 64-bit ms in us, read with IRQs off: the main loop and the hop ISR */
/* A frame to send, sealed when Crypt is on (out may be f): its length, or 0 and *err the open
 * protocol error (OPE_TX_REFUSED: no key, an RNG fault; OPE_BAD_VALUE: too long): nothing keys. */
uint16_t Pmr171Crypt_Seal(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint8_t *err);
/* A received frame: 1 and *outn bytes to hand on (opened, or as heard), 0 dropped. */
/* TIME_SET (0xA6): the app's UTC ms and its round trip, into the time base. */
void Pmr171Crypt_TimeSet(uint64_t utc_ms, uint16_t rtt_ms);
/* The RTC was set (GPS): its reading into the time base. */
void Pmr171Crypt_RtcSet(void);
/* Each main-loop pass: the clock into the sealed frames' times; CRYPT_STATE and HOP_STATE pushed
 * when they change, when a link says HELLO and when one takes control. */
void Pmr171Crypt_Tick(void);
int Pmr171Crypt_Open(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint16_t *outn);
#endif

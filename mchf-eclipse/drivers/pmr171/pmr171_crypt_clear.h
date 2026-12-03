/* PMR-171: Crypt on and a sender that isn't sealed yet (FreeDV voice, JS8, FT8 free text,
 * PSK, RTTY, SSTV): refused, nothing keys. The reason shows on the strip for 3 s; the app hears an
 * ERROR (OPE_TX_REFUSED) for JS8_SEND, FT8_SEND and SSTV_SEND, a refused key-up for PTT and CAT.
 * With Crypt off nothing is refused. APRS, KISS and link frames are sealed (pmr171_aprs_glue.c). */
#ifndef PMR171_CRYPT_CLEAR_H
#define PMR171_CRYPT_CLEAR_H
#define PMR171_CRYPT_NO_VOICE "Crypt: no voice"
#define PMR171_CRYPT_NO_JS8   "Crypt: no JS8"
#define PMR171_CRYPT_NO_FT8   "Crypt: no text"
#define PMR171_CRYPT_NO_SSTV  "Crypt: no SSTV"
#define PMR171_CRYPT_NO_DIGI  "Crypt: no digi"   /* PSK and RTTY: UHSDR's DIGI, shown before it */
int Pmr171Crypt_ClearRefuse(const char *why);   /* 0 with Crypt off; 1 with Crypt on: why on the strip, counted */
#endif

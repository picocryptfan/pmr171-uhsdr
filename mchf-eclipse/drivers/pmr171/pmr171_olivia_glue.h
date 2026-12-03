/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: Olivia and Contestia receive (firmware/olivia, coverage row 34), id 523's mode 8.
 * pmr171_ft8_glue.c opens it on the mode arena and hands it the decoders' tap; the text goes
 * to the link as TEXT source 8 (stream 4). Receive only, in both images. */
#ifndef PMR171_OLIVIA_GLUE_H
#define PMR171_OLIVIA_GLUE_H
#include <stdint.h>
struct arena;

/* EEPROM_PMR171_OLIVIA_PAIR: 0-7 Olivia, 8-15 Contestia, each 4/125, 4/250, 8/250, 8/500,
 * 16/500, 16/1000, 32/1000, 64/2000 (tones/bandwidth Hz); Olivia 32/1000 by default */
extern uint8_t pmr171_olivia_pair;
#define OLIVIA_PAIR_DEFAULT  6u
#define OLIVIA_PAIR_MAX      15u
/* EEPROM_PMR171_OLIVIA_CENTRE: the audio centre, Hz, 500-2500 in 10 Hz steps, 1500 by default */
extern uint16_t pmr171_olivia_centre;
#define OLIVIA_CENTRE_DEFAULT 1500u
#define OLIVIA_CENTRE_MIN     500u
#define OLIVIA_CENTRE_MAX     2500u
#define OLIVIA_CENTRE_STEP    10u
#define OLIVIA_TEXT_SOURCE    8u    /* TEXT's source (docs/protocol.md); 7 the radio's own notices */

/* the last start's result (the menu's FT8 row, the notice on the link) */
enum { OLIVIA_OK = 0, OLIVIA_BUSY = 1, OLIVIA_BAD_PAIR = 2, OLIVIA_BAD_RATE = 3 };

#define PMR171_OLIVIA_MAGIC 0x564C4F4Fu   /* "OOLV" in memory */
struct pmr171_olivia_time {               /* read over SWD by its symbol */
    uint32_t magic;                       /* PMR171_OLIVIA_MAGIC once Olivia has been on */
    uint32_t bytes;                       /* the receiver's take of the arena */
    uint32_t cyc_last, cyc_max;           /* DWT cycles a second of tap audio: resample and feed */
    uint32_t seconds;                     /* seconds of audio timed since it opened */
};
extern volatile struct pmr171_olivia_time pmr171_olivia_time;

void Pmr171Olivia_Name(uint8_t pair, char *out, uint32_t cap);  /* "OLIVIA 32/1000", "CONTESTIA 8/250" */
uint8_t Pmr171Olivia_Open(struct arena *a, uint32_t rate);      /* OLIVIA_OK or why not; a refusal is a notice on the link */
void Pmr171Olivia_Close(void);
_Bool Pmr171Olivia_IsOpen(void);
_Bool Pmr171Olivia_Retry(void);           /* the pair or centre changed since the last start, or the arena was busy 2 s ago */
_Bool Pmr171Olivia_Stale(void);           /* open with a pair or centre the settings no longer hold */
uint8_t Pmr171Olivia_Refused(void);       /* the last start's result */
void Pmr171Olivia_Feed(const float *x, uint32_t n);   /* the main loop: the tap's samples at the open rate */
void Pmr171Olivia_Run(void);              /* the main loop: decoded text to the link's TEXT ring */
#ifndef PMR171_RX_ONLY
/* the sender: TEXT_SEND target 4 (pmr171_cwtext_glue.c), the rules RTTY's and PSK's */
struct oproto_msg;
int Pmr171Olivia_Send(int port, uint8_t flags, const uint8_t *text, uint16_t len);   /* 0 or an OPE_ code */
void Pmr171Olivia_TextState(struct oproto_msg *a);
int Pmr171Olivia_Poll(uint32_t now, struct oproto_msg *a);   /* the main loop; the port to push TEXT_STATE to, or -1 */
void Pmr171Olivia_PttPress(void);         /* the EXTI: the operator's PTT or key */
_Bool Pmr171Olivia_Keyed(void);           /* the send asked TX and holds it */
uint8_t Pmr171Olivia_TxAudio(void);       /* the audio interrupt: 0 off, 1 silence, 2 the samples */
uint32_t Pmr171Olivia_TxFill(float *out, uint32_t n);   /* the audio interrupt: 48 kHz samples, fewer at the end */
#endif
#endif

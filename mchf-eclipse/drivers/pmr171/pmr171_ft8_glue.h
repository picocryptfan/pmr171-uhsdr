/* PMR-171: FT8 and FT4 decoding (firmware/ft8 on ft8_lib), receive only. */
#ifndef PMR171_FT8_GLUE_H
#define PMR171_FT8_GLUE_H
#include <stdint.h>
#include <stddef.h>
struct oproto_msg;

extern uint8_t pmr171_ft8_mode;         /* EEPROM_PMR171_FT8: 0 off (default), 1 FT8, 2 FT4, 3-6 JS8 Normal, Fast, Turbo, Slow, 7 WSPR, 8 Olivia, 9 FT2 */
#define FT8_MODE_DEFAULT 0u
#define FT8_MODE_MAX     9u
#define FT2_MODE         9u             /* FT2 (firmware/ft2): FT4's frame at twice the rate, 3.8 s cycles */
#define WSPR_MODE        7u             /* pmr171_wspr_glue.c */
#define OLIVIA_MODE      8u             /* pmr171_olivia_glue.c: Olivia or Contestia, the pair its own setting */

extern uint8_t pmr171_ft8_wd;           /* EEPROM_PMR171_FT8_WD: the TX watchdog, minutes */
extern uint16_t pmr171_ft8_station[8];  /* EEPROM_PMR171_FT8_STATION: callsign (12 bytes), grid (4), 2 an id */
#define FT8_WD_DEFAULT 6u               /* fx_run.h FXR_WD_* */
#define FT8_WD_MIN     1u
#define FT8_WD_MAX     30u
void Pmr171Ft8_StationText(char *out, size_t cap);                  /* "CALL GRID", "" with none */
int  Pmr171Ft8_SetStation(const uint8_t *t, uint16_t n);           /* the link's FT8_STATION: 0 or an ERROR code */
int  Pmr171Ft8_Send(int port, uint8_t action, uint8_t parity, uint16_t hz, const uint8_t *t, uint16_t n);  /* FT8_SEND: 0 or a code */
int  Pmr171Ft8_TxMsg(struct oproto_msg *m);                         /* FT8_TX now; false on a receive-only image */
int  Pmr171Ft8_PanelStop(void);                                     /* stops the panel's run: 1 when one ran */
const char *Pmr171Ft8_PanelEnded(void);                             /* the panel's run ended: its text, once, else NULL */
void Pmr171Ft8_StateMsg(struct oproto_msg *m);                      /* FT8_STATE now */
void Pmr171Ft8_Tick(void);
struct arena *Pmr171Ft8_Arena(void);                               /* the mode arena once it is up, else NULL (SSTV claims it too) */
struct fx_decode;
const struct fx_decode *Pmr171Ft8_Decodes(int *n, uint32_t *gen);  /* the last slot's decodes (NULL, 0 none); gen counts the lists */
#ifdef PMR171_RX_ONLY
#define Pmr171Ft8_Holding() ((_Bool)0)
#else
_Bool Pmr171Ft8_Holding(void);                                      /* a send keyed: the PTT handler holds TX on */
uint8_t Pmr171Ft8_Others(void);                                     /* bit 0 a key or another source's TX, bit 1 another source's */
#endif                                          /* the main loop, each pass */
void Pmr171Ft8_AudioTap(const float *x, uint16_t n, uint32_t rate); /* the audio interrupt, USB RX: a copy only */
void Pmr171Ft8_SetMode(uint8_t mode);                               /* the link's FT8_CTL */
void Pmr171Ft8_SetUtc(uint32_t utc_ms_of_day);                      /* the link's FT8_CLOCK */
uint8_t Pmr171Ft8_State(uint8_t *clock, uint32_t *utc_ms_of_day, uint32_t *slice_cycles);  /* the mode, the clock's source, UTC now,
                                                                    the longest decode slice in DWT cycles */
#endif

/* PMR-171: FT8 and FT4 decoding (firmware/ft8 on ft8_lib), receive only. */
#ifndef PMR171_FT8_GLUE_H
#define PMR171_FT8_GLUE_H
#include <stdint.h>

extern uint8_t pmr171_ft8_mode;         /* EEPROM_PMR171_FT8: 0 off (default), 1 FT8, 2 FT4 */
#define FT8_MODE_DEFAULT 0u
#define FT8_MODE_MAX     2u

void Pmr171Ft8_Tick(void);                                          /* the main loop, each pass */
void Pmr171Ft8_AudioTap(const float *x, uint16_t n, uint32_t rate); /* the audio interrupt, USB RX: a copy only */
void Pmr171Ft8_SetMode(uint8_t mode);                               /* the link's FT8_CTL */
void Pmr171Ft8_SetUtc(uint32_t utc_ms_of_day);                      /* the link's FT8_CLOCK */
uint8_t Pmr171Ft8_State(uint8_t *clock, uint32_t *utc_ms_of_day, uint32_t *slice_cycles);  /* the mode, the clock's source, UTC now,
                                                                    the longest decode slice in DWT cycles */
#endif

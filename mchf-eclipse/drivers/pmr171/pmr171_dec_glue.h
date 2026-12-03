/* PMR-171: NavTex, DSC and Feld Hell receive (firmware/decrx), receive only. */
#ifndef PMR171_DEC_GLUE_H
#define PMR171_DEC_GLUE_H
#include <stdint.h>              /* no stdbool.h: UHSDR has its own bool */

extern uint8_t pmr171_decoder;          /* EEPROM_PMR171_DECODER: 0 off (default), 1 NavTex, 2 DSC HF, 3 DSC VHF, 4 Feld Hell, 5 APRS, 6 SSTV */
#define DECODER_DEFAULT 0u
#define DECODER_MAX     6u

void Pmr171Dec_Tick(void);                                                  /* the main loop, each pass */
void Pmr171Dec_AudioTap(const float *x, uint16_t n, uint32_t rate, uint8_t fm); /* the audio interrupt, USB (fm 0) or FM (1) RX: a copy only */
uint8_t Pmr171Dec_Covers(void);   /* 1 while SSTV holds the spectrum window for its picture */
#endif

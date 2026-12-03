/* PMR-171: NavTex, DSC and Feld Hell receive (firmware/decrx), receive only. */
#ifndef PMR171_DEC_GLUE_H
#define PMR171_DEC_GLUE_H
#include <stdint.h>              /* no stdbool.h: UHSDR has its own bool */

extern uint8_t pmr171_decoder;          /* EEPROM_PMR171_DECODER: 0 off (default), 1 NavTex, 2 DSC HF, 3 DSC VHF, 4 Feld Hell, 5 APRS, 6 SSTV, 7 WeFax */
#define DECODER_DEFAULT 0u
#define DECODER_MAX     7u
/* WeFax (decoder 7): lines a minute and IOC as menu indexes (EEPROM_PMR171_WEFAX_LPM, _IOC) */
extern uint8_t pmr171_wefax_lpm, pmr171_wefax_ioc;
#define PMR171_WEFAX_LPM_DEFAULT 2u      /* 0 60, 1 90, 2 120, 3 240 */
#define PMR171_WEFAX_LPM_MAX     3u
#define PMR171_WEFAX_IOC_MAX     1u      /* 0 576 (default), 1 288 */
uint16_t Pmr171Wefax_Lpm(void);
uint16_t Pmr171Wefax_Ioc(void);

void Pmr171Dec_Tick(void);                                                  /* the main loop, each pass */
void Pmr171Dec_AudioTap(const float *x, uint16_t n, uint32_t rate, uint8_t fm); /* the audio interrupt, USB (fm 0) or FM (1) RX: a copy only */
#ifndef PMR171_RX_ONLY
/* SSTV send (SSTV_SEND, SSTV_PUT): armed by the link, on air only while the operator holds TX in USB with the
 * digital source, through Pmr171Ft8_TxAudio's hook; it never keys or unkeys. 0 or an OPE_ code. */
int Pmr171Sstv_Send(int port, uint8_t action, uint8_t mode);
int Pmr171Sstv_Put(uint8_t mode, uint16_t row, uint16_t x0, const uint8_t *px, uint16_t n);
struct oproto_msg;
void Pmr171Sstv_TxMsg(struct oproto_msg *m);   /* SSTV_TX now */
uint8_t Pmr171Sstv_TxAudio(void);         /* the audio interrupt: 0 not ours, 1 silence, 2 the picture's samples */
uint32_t Pmr171Sstv_TxFill(float *out, uint32_t n);
#endif
void Pmr171Sstv_SessionEnd(int port);    /* the oproto glue: the session on this link port ended (a no-op receive-only) */
uint8_t Pmr171Dec_Covers(void);   /* 1 while SSTV or WeFax holds the spectrum window for its picture */
#endif

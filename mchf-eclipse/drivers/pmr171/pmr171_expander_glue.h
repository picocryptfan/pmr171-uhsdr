/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the expander bus on PH7 (SCL) and PH8 (SDA), and the eight
 * GPIO expanders on it (firmware/softi2c, firmware/expander).
 */
#ifndef PMR171_EXPANDER_GLUE_H
#define PMR171_EXPANDER_GLUE_H

#include "expander.h"
#include "rfp_board.h"
#include "wm8731.h"

/* Rule: interrupt code reaches this bus only through a claim (the codec write's,
 * Pmr171Codec_Write). Everything else here is main loop only; TX/RX switching, which
 * writes the expanders, is kept out of interrupts (RadioManagement_SwitchTxRx_Possible). */

extern expander_t pmr171_expanders;
extern uint8_t pmr171_expanders_failed; /* bit n: expander n did not answer at start-up */

/* Sets up PH7/PH8 open drain and puts the expanders in the stock's start-up state.
 * Run once, early, after the power hold. */
void Pmr171Expander_Init(void);
void Pmr171Expander_WaitMs(unsigned ms);   /* ms on the bus delay's cycle counter (any context): the tuner latch's wait */

/* The display reset, expander 0 bit 5, with the stock's timing: high, 1 ms, low,
 * 10 ms, high, 300 ms. The stock runs it inside its display start-up; ours runs
 * it from Board_InitMinimal just before UiLcdHy28_Init, so the display driver
 * (shared with tools/panelsim, which has no expanders) keeps its plain wait. */
void Pmr171Expander_PanelReset(void);
/* The speaker amp (expander 0 bit 3) set: the stock's mode 1. Clear (mode 2) is silent
 * on this unit (docs/reports/audio-stock.md, test 7), so ours never clears it. */
void Pmr171Expander_SpeakerAmp(void);
/* Power-off, before PC13 goes low: exp 0 bit 3 low (amp off), exp 2 bit 5 high and bit 6 low
 * (the power-on step undone), as the stock's cut does (docs/reports/power-trace.md). */
void Pmr171Expander_PowerOff(void);
/* The Si5351 on the same bus (7-bit 0x60): len register bytes from reg on, at most
 * 31; and a probe (address only). Both return 0 when every byte was acknowledged.
 * Main loop only: nothing guards the bus against an interrupt. */
int Pmr171Si5351_Write(uint8_t reg, const uint8_t *val, size_t len);
/* The serial EEPROM (7-bit 0x54): len bytes from address 0, read only, in
 * write-then-read chunks (firmware/eepromcal). Returns the bytes read. Boot only. */
size_t Pmr171I2c_EepromRead(uint8_t *img, size_t len);
/* The same from chip address addr (hf-power: the stock's block at 0x1000), read only. */
size_t Pmr171I2c_EepromReadAt(uint16_t addr, uint8_t *buf, size_t len);
/* The stock's saved model (setting 63) as read at start-up: 0-7, or 0xFF not readable. */
extern volatile uint8_t pmr171_saved_model;
extern rfp_board_inputs_t pmr171_board_in;   /* owner-asks: start-up's board inputs */
extern uint8_t pmr171_model_ask;             /* setting 671, rfp_board.h RFP_ASK_* */
void Pmr171Expander_ApplyAnswer(void);       /* the board identity again with the answer */
_Bool Pmr171Expander_ModelAsk(void);          /* the saved model names another radio and nothing is answered yet */
extern volatile uint8_t pmr171_saved_head[2];
extern volatile uint8_t pmr171_i2c_slow;
int Pmr171Si5351_Ready(void);
/* The broadcast FM chip on the same bus, random access at 7-bit 0x11 only
 * (firmware/fmchip): a write, and a write then read. 0 when every byte was
 * acknowledged; -1, with nothing sent, for any other address or while another
 * transaction holds the bus. Main loop only. */
#define PMR171_FM_ADDR7 0x11u
int Pmr171Fm_Write(uint8_t addr7, const uint8_t *data, size_t len);
int Pmr171Fm_Read(uint8_t addr7, const uint8_t *wr, size_t wlen, uint8_t *rd, size_t rlen);
/* The compass module on the same bus (firmware/compass): 7-bit 0x68, 0x0C, 0x19 and
 * 0x1E only. A write (len 0: the address alone) and a register read: CMP_OK, CMP_BUSY
 * with nothing sent while another transaction holds the bus, CMP_NACK otherwise. Main loop only. */
int Pmr171Cmp_Write(uint8_t addr7, const uint8_t *data, size_t len);
int Pmr171Cmp_Read(uint8_t addr7, uint8_t reg, uint8_t *rd, size_t rlen);

/* The WM8731-class codec on the same bus (7-bit 0x1A, firmware/codec): one register
 * write, no retry. BUSY, with nothing sent, while another transaction holds the bus.
 * pmr171_codec holds the shadow and the counts (nacks, busy, refused). */
extern wm8731_t pmr171_codec;
/* Half-bit waits ended by the delay loop's cap, not the cycle counter (it stopped). */
extern uint32_t pmr171_i2c_stalls;
wm8731_status_t Pmr171Codec_Write(uint8_t reg, uint16_t val);
/* 1 when no transaction holds the bus (Codec_ReadyForIrqCall). */
int Pmr171Codec_BusFree(void);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the BK4819 on SPI2 (select PB13), receive side.
 * firmware/bk4819 gives the writes; this file sends them. PB13 is written low only in
 * Pmr171Bk_Send (tools/check-pmr171-pins.py holds it to that).
 *
 * The bus: the display (select PD7) and the touch controller share SPI2. Their transfers
 * run in thread mode and never call the radio code with their select low; the BK4819's
 * writes also run in thread mode only, so they never land inside a display transfer.
 * Pmr171Bk_Send checks it anyway: from an interrupt, with SPI2 busy or with the display
 * selected it sends nothing, and the whole sequence goes again at the next receive change.
 */
#ifndef PMR171_BK4819_GLUE_H
#define PMR171_BK4819_GLUE_H

#include <stdint.h>

/* Defined in radio_management.c (tools/panelsim compiles it without this glue): called
 * after the SPI4 tune on each receive change. */
extern void (*pmr171_rx_after_lo)(uint32_t hz);

/* Installs Pmr171Bk_RxChange. Run after Pmr171RfPath_Init and Pmr171Pll_Init. */
void Pmr171Bk_Init(void);

/* Expander 4's receive bits for hz, then the BK4819: its start-up the first time
 * (ending with the receive-on), the receive-on after. No frequency: the stock sets
 * none in receive. */
void Pmr171Bk_RxChange(uint32_t hz);

/* One 24-bit write, select low around it. Nothing on a busy bus. */
void Pmr171Bk_Send(void *ctx, const uint8_t frame[3]);

/* One write through bk4819_write_keyed: a transmit value goes out only with keyed set (the
 * TX switch keyed an HF path) and only the stock's. 0 sent, 1 refused or not sent. */
int Pmr171Bk_WriteKeyed(uint8_t reg, uint16_t value, int keyed);

#endif

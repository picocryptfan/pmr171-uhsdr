/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the receive LO, a PLL on SPI4 with its select on PB10
 * (firmware/spipll). Set up as the stock: SPI4 master, transmit only on one line
 * (PE2 SCK, PE6 MOSI), 8-bit, mode 0, MSB first, at most 3 MHz; PB10 low around each
 * 24-bit word. Tuned on each receive frequency change, never in transmit.
 */
#ifndef PMR171_PLL_GLUE_H
#define PMR171_PLL_GLUE_H

#include <stdint.h>

/* Defined in radio_management.c (tools/panelsim compiles it without this glue):
 * the receive tune hook Pmr171Pll_Init installs (NULL before). */
extern void (*pmr171_pll_tune)(uint32_t hz);

/* SPI4 and PB10 set-up, the stock's start-up words, then installs the hook. */
void Pmr171Pll_Init(void);

/* Tunes the LO for the receive tune frequency hz; outside the plan, sends nothing. */
void Pmr171Pll_Tune(uint32_t hz);
int Pmr171Pll_Busy(void);           /* 1 while Tune writes words (the hop tick waits) */
uint32_t Pmr171Pll_LastHz(void);    /* the last frequency tuned, 0 none */
/* RFG (0-100, pmr171_rfg) changed: the next six words carry its gain word. Sent at
 * once in receive (a retune at the last frequency), never in TX: held until
 * Pmr171Pll_Poll sees receive again. */
void Pmr171Pll_SetGain(uint8_t g);
/* Main loop: sends a held gain change once back in receive. */
void Pmr171Pll_Poll(void);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the expander bus on PH7 (SCL) and PH8 (SDA), and the eight
 * GPIO expanders on it (firmware/softi2c, firmware/expander).
 */
#ifndef PMR171_EXPANDER_GLUE_H
#define PMR171_EXPANDER_GLUE_H

#include "expander.h"

extern expander_t pmr171_expanders;
extern uint8_t pmr171_expanders_failed; /* bit n: expander n did not answer at start-up */

/* Sets up PH7/PH8 open drain and puts the expanders in the stock's start-up state.
 * Run once, early, after the power hold. */
void Pmr171Expander_Init(void);

/* The display reset, expander 0 bit 5, with the stock's timing: high, 1 ms, low,
 * 10 ms, high, 300 ms. The stock runs it inside its display start-up; ours runs
 * it from Board_InitMinimal just before UiLcdHy28_Init, so the display driver
 * (shared with tools/panelsim, which has no expanders) keeps its plain wait. */
void Pmr171Expander_PanelReset(void);

#endif

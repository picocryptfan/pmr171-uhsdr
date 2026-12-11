/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: UHSDR's receive tuning limits from firmware/rfpath/rfp_tune,
 * keyed by the board found at start-up (pmr171_board; unknown gives the range every
 * model covers). The Si5351 driver reports them as its limits, the dial is clamped to
 * them and the encoder steps stop at them. Receive only: TX stays with txp_check.
 */
#ifndef PMR171_TUNE_GLUE_H
#define PMR171_TUNE_GLUE_H
#include <stdint.h>
#include "rfp_tune.h"
#include "rfp_board.h"
#include "pmr171_rfpath_glue.h"

static inline rfp_tune_limits_t Pmr171Tune_Limits(void)
{
    rfp_tune_limits_t l;
    /* the board found at start-up; an unknown one gets the range every row covers */
    const int known = rfp_board_known(&pmr171_board);
    (void)rfp_tune_limits(known ? pmr171_board.model : PMR171_RFPATH_MODEL_UNSET, known ? pmr171_board.a : RFP_TUNE_ANY_A, &l);
    return l;
}

static inline uint32_t Pmr171Tune_Clamp(uint32_t hz)
{
    const rfp_tune_limits_t l = Pmr171Tune_Limits();
    return rfp_tune_clamp(&l, hz);
}

static inline uint32_t Pmr171Tune_Step(uint32_t hz, int up, uint32_t amount)
{
    const rfp_tune_limits_t l = Pmr171Tune_Limits();
    return rfp_tune_step(&l, hz, up, amount);
}

static inline uint32_t Pmr171Tune_Steps(uint32_t hz, int32_t n, uint32_t step)
{
    const rfp_tune_limits_t l = Pmr171Tune_Limits();
    return rfp_tune_steps(&l, hz, n, step);
}
#endif

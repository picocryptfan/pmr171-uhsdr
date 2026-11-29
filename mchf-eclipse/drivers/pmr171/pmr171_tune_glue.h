/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: UHSDR's receive tuning limits from firmware/rfpath/rfp_tune,
 * keyed by the saved model identity (pmr171_rfpath_model; unset gives the range every
 * model covers). The Si5351 driver reports them as its limits, the dial is clamped to
 * them and the encoder steps stop at them. Receive only: TX stays with txp_check.
 */
#ifndef PMR171_TUNE_GLUE_H
#define PMR171_TUNE_GLUE_H
#include <stdint.h>
#include "rfp_tune.h"
#include "pmr171_rfpath_glue.h"

static inline rfp_tune_limits_t Pmr171Tune_Limits(void)
{
    rfp_tune_limits_t l;
    (void)rfp_tune_limits(pmr171_rfpath_model, RFP_TUNE_ANY_A, &l); /* A is not kept outside the filter glue */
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
#endif

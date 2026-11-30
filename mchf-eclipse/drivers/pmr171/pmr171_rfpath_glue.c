/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: receive filter switching glue (see pmr171_rfpath_glue.h).
 * Every write goes through expander_set, under the TX-side mask.
 */
#include "uhsdr_board.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "rfpath.h"
#include "rfp_exp4.h"

static rfp_state_t pmr171_rfpath;

static uint8_t rfpath_ready; /* 0: not started, 1: A read, 2: A unknown */
static uint8_t rfpath_a;

static void Pmr171RfPath_Wait(void *ctx, unsigned ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static int Pmr171RfPath_Variant(rfp_variant_t *v)
{
    if (rfpath_ready == 0)
    {
        uint16_t in = 0;
        rfp_init(&pmr171_rfpath, &pmr171_expanders, Pmr171RfPath_Wait, NULL);
        rfpath_ready = (expander_read_inputs(&pmr171_expanders, 6, &in) == EXP_OK
                        && rfp_variant_a_from_inputs(in, &rfpath_a) == RFP_OK) ? 1 : 2;
    }
    if (rfpath_ready != 1 || pmr171_rfpath_model > 7)
    {
        return 0;
    }
    v->a = rfpath_a;
    v->b = pmr171_rfpath_model;
    v->region = 0; /* the stock's "ALL"; with no flags set it only matters for model 0 */
    return 1;
}

int Pmr171RfPath_SetFrequency(uint32_t hz)
{
    rfp_variant_t v;
    rfp_target_t t;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    rfp_apply(&pmr171_rfpath, &t);
    return pmr171_rfpath.changed;
}

int Pmr171RfPath_WouldSwitch(uint32_t hz)
{
    rfp_variant_t v;
    rfp_target_t t;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    return rfp_would_change(&pmr171_rfpath, &t);
}

void Pmr171RfPath_Exp4Rx(uint32_t hz)
{
    rfp_variant_t v;
    uint16_t mask, value;
    if (Pmr171RfPath_Variant(&v) && rfp_exp4_rx(hz, &v, &mask, &value) == RFP_OK)
    {
        expander_set(&pmr171_expanders, 4, mask, value);
    }
}

void Pmr171RfPath_Init(void)
{
    pmr171_rfpath_switch = Pmr171RfPath_SetFrequency;
    pmr171_rfpath_would_switch = Pmr171RfPath_WouldSwitch;
}

int Pmr171RfPath_Selection(uint32_t hz, uint8_t *bpf_entry, uint8_t *lpf)
{
    rfp_variant_t v;
    rfp_target_t t;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    *bpf_entry = t.bpf_entry;
    *lpf = t.lpf; /* RFP_LPF_LEAVE (0xFF) above 108 MHz */
    return 1;
}

uint8_t Pmr171RfPath_LowPass(void)
{
    return rfpath_ready ? rfp_lpf_setting(&pmr171_rfpath) : RFP_LPF_UNKNOWN;
}

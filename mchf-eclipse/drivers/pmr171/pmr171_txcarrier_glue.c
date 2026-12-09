/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: step 8 of the key-up and its undo (pmr171_txcarrier_glue.h). */
#include <string.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "pmr171_expander_glue.h"
#include "pmr171_bk4819_glue.h"
#include "pmr171_txswitch_glue.h"
#include "pmr171_txcarrier_glue.h"
#include "rfpath.h"
#include "txswitch.h"
#include "txcarrier.h"

int Pmr171RfPath_GetVariant(rfp_variant_t *v);   /* defined in the rfpath glue */

__attribute__((used)) volatile uint16_t pmr171_txc_fails;
static uint8_t txc_keyed;       /* step 8 began: the unkey undoes it */
static uint32_t txc_key_hz;
static txc_seq_t txc_seq;

/* Our settings as the stock's inputs. Defaults where ours has no counterpart: the TX IF
 * at the stock's reset value; ts+0x1f8 (the Si5351 offset) as 0; the BK4819 calibration
 * (store +0x5dc) as 0, uncalibrated; FM from 17 MHz's PA and bandwidth words not known. */
static int txc_fill(txc_in_t *in, uint32_t hz)
{
    rfp_variant_t v;
    memset(in, 0, sizeof *in);
    in->dial_hz = hz;
    switch (ts.dmod_mode)
    {
    case DEMOD_USB:
    case DEMOD_LSB: in->mode = TXC_SSB; break;
    case DEMOD_AM:  in->mode = TXC_AM;  break;
    case DEMOD_FM:  in->mode = TXC_FM;  break;
    case DEMOD_CW:  in->mode = TXC_CW;  break;
    default:        in->mode = TXC_OTHER; break;
    }
    in->fm_5k = (ts.flags2 & FLAGS2_FM_MODE_DEVIATION_5KHZ) != 0;
    in->tone = ts.fm_subaudible_tone_gen_select != 0;
    in->xtal_hz = SI5351_CLK0_HZ;   /* CLK0 is the crystal itself (si5351_plan.h) */
    in->tx_if_hz = TXC_TX_IF_DEFAULT;
    in->pa36_fm_hi = -1;
    in->bw43_fm_hi = -1;
    if (!Pmr171RfPath_GetVariant(&v))
    {
        return 0;
    }
    in->code_swap = v.a == 2 || v.a == 3;
    return 1;
}

unsigned Pmr171TxCarrier_Refused(uint32_t hz)
{
    txc_in_t in;
    if (!txc_fill(&in, hz))
    {
        return 0x100u;
    }
    return (unsigned)txc_refused(&in);
}

static int txc_run(unsigned from, unsigned to, int keyed, int stop)
{
    int failed = 0;
    for (unsigned i = from; i < to && i < txc_seq.n; i++)
    {
        const txc_op_t *o = &txc_seq.op[i];
        int bad = 0;
        switch (o->kind)
        {
        case TXC_OP_SI:
            bad = Pmr171Si5351_Write(txc_seq.si.w[o->a].reg, txc_seq.si.w[o->a].val, txc_seq.si.w[o->a].len) != 0;
            break;
        case TXC_OP_BK:
            bad = Pmr171Bk_WriteKeyed(o->a, o->v, keyed);
            break;
        case TXC_OP_WAIT:
            HAL_Delay(o->v);
            break;
        case TXC_OP_EXP:
        {
            const txsw_op_t t = { TXSW_OP_EXP, o->a, o->b, o->n, o->v };
            bad = Pmr171TxSwitch_Other(&t);
            break;
        }
        default:
            break;
        }
        if (bad)
        {
            failed = 1;
            pmr171_txc_fails++;
            if (stop)
            {
                break;
            }
        }
    }
    return failed;
}

int Pmr171TxCarrier_Key(uint32_t hz)
{
    txc_in_t in;
    if (!Pmr171TxSwitch_HfKeyed(hz))
    {
        return 0;               /* the switch keyed no HF path (CW training, tx disabled): no carrier */
    }
    if (!txc_fill(&in, hz) || txc_key(&in, &txc_seq) != TXC_MAY)
    {
        return 1;               /* nothing written */
    }
    txc_keyed = 1;
    txc_key_hz = hz;
    return txc_run(0, txc_seq.n, 1, 1);
}

void Pmr171TxCarrier_Unkey(int part)
{
    txc_in_t in;
    unsigned tune = 0;
    if (!txc_keyed)
    {
        return;
    }
    (void)txc_fill(&in, txc_key_hz);
    if (txc_unkey(&in, &txc_seq) != 0)
    {
        pmr171_txc_fails++;
        txc_keyed = part == 0;
        return;
    }
    while (tune < txc_seq.n && txc_seq.op[tune].kind != TXC_OP_TUNE)
    {
        tune++;
    }
    if (part == 0)
    {
        (void)txc_run(0, tune, 0, 0);
    }
    else
    {
        (void)txc_run(tune + 1u, txc_seq.n, 0, 0);
        txc_keyed = 0;
    }
}

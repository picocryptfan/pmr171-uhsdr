/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: step 8 of the key-up and its undo (pmr171_txcarrier_glue.h). */
#include <string.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "pmr171_expander_glue.h"
#include "pmr171_bk4819_glue.h"
#include "pmr171_txswitch_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_txcarrier_glue.h"
#include "rfpath.h"
#include "txswitch.h"
#include "fm_subaudible_tone_table.h"
#include "txcarrier.h"

int Pmr171RfPath_GetVariant(rfp_variant_t *v);   /* defined in the rfpath glue */

__attribute__((used)) volatile uint16_t pmr171_txc_fails;
__attribute__((used)) volatile uint16_t pmr171_txc_unkey_fails; /* unkey writes that never went out */
static uint8_t txc_fault;       /* one did, or no unkey plan: every key-up is refused until a restart */
static volatile uint8_t txc_inv_sb; /* the key-up's txc_invert_sb, read by the TX DSP */
static uint8_t txc_keyed;       /* step 8 began: the unkey undoes it */
static uint8_t txc_move_failed; /* a keyed move failed: every move refused, so the caller unkeys at once */
static uint32_t txc_key_hz;
static txc_seq_t txc_seq;
/* txc-fm-digi-2: the stock's power loop for FM from 28 MHz (txc_fmpl_step): P, the keyed band's level and 0x36's
 * bits, and 0x36 as last written; the last txc_fill's level and bits, copied at a key-up */
static uint8_t txc_fmpl_on;
static uint16_t txc_fmpl_p;
static int txc_fmpl_lvl, txc_fill_lvl = -1;
static uint8_t txc_fmpl_b, txc_fill_b;
static int txc_fmpl_itu, txc_fill_itu;
static int32_t txc_fmpl_36;

/* Our settings as the stock's inputs. Defaults where ours has no counterpart: the TX IF
 * at the stock's reset value; FM from 28 MHz's PA and bandwidth words not known. */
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
    case DEMOD_DIGI: in->mode = TXC_DIGI; break;   /* txc-fm-digi: as SSB, the IF way */
    default:        in->mode = TXC_OTHER; break;   /* SAM: UHSDR has no SAM TX (TXC_NK_MODE) */
    }
    in->fm_5k = (ts.flags2 & FLAGS2_FM_MODE_DEVIATION_5KHZ) != 0;
    /* txc-cw-tone: the tone in 0.1 Hz from ours's table (the stock's, index for index); an index past it is
     * 0xFFFF, refused (TXC_NK_TONE) */
    in->tone_dhz = ts.fm_subaudible_tone_gen_select == 0 ? 0u
        : ts.fm_subaudible_tone_gen_select < sizeof fm_subaudible_tone_table / sizeof fm_subaudible_tone_table[0]
        ? (uint16_t)(fm_subaudible_tone_table[ts.fm_subaudible_tone_gen_select] * 10.0f + 0.5f) : 0xFFFFu;
    in->cw_offset_mode = ts.cw_offset_mode;   /* the stock's 0x080454a8 inputs: ts+0x1f4, +0x1f5, +0x142, +0x120 */
    in->cw_lsb = ts.cw_lsb ? 1u : 0u;
    in->tune = ts.tune ? 1u : 0u;
    in->cw_sidetone_hz = ts.cw_sidetone_freq;
    in->xtal_hz = SI5351_CLK0_HZ;   /* CLK0 is the crystal itself (si5351_plan.h) */
    /* txif-import: the unit's TX IF (stock ids 74 and 73), 0 when not loaded or out of range: a key-up that
     * uses the IF is then refused (TXC_NK_IF), never keyed on the stock's 45 MHz reset value */
    uint32_t tx_if = 0;
    in->tx_if_hz = Pmr171EepromCal_TxIf(&tx_if) == 0 ? tx_if : 0u;
    in->pa36_fm_hi = -1;
    in->bw43_fm_hi = TXC_FM_BW43;   /* txc-fm-digi: 0x0805f454(2), the stock's one call */
    if (!Pmr171RfPath_GetVariant(&v))
    {
        return 0;
    }
    in->code_swap = v.a == 2 || v.a == 3;
    /* txc-fm-digi: FM from 28 MHz, 0x36 as the stock's 0x0805f2e8 at key-up: the band's level (0x0804591c's index)
     * x +0x2e0; in tune that value wasn't read, so refused. txc-fm-digi-2: +0x2e0 at key-up is ours's TXC_FMPL_START
     * (the stock's 100), then the power loop trims it per reading (Pmr171TxCarrier_Reading) */
    if (txc_fm_hi(in) && !in->tune)
    {
        const uint8_t plan = Pmr171EepromCal_Plan();
        txc_fill_lvl = Pmr171EepromCal_FmPaLevel(Pmr171EepromCal_BandIndex(hz));
        txc_fill_b = v.b;
        txc_fill_itu = plan == EEPROMCAL_PLAN_ITU1 || plan == EEPROMCAL_PLAN_ITU2 || plan == EEPROMCAL_PLAN_ITU3;
        in->pa36_fm_hi = txc_fm_pa36(txc_fill_lvl, TXC_FMPL_START, txc_fill_b, txc_fill_itu);
    }
    /* tx-review-5 finding 1: the exciter's mirror from the model table, and CLK2's offset by it
     * (tx-review-4 finding 1: CLK2 follows our own TX DSP's translation, by the stock's rule) */
    in->iq_path = txc_iq_path(v.a, v.b);
    in->si_offset_hz = txc_si_offset(ts.iq_freq_mode, in->mode, RadioManagement_IsTxAtZeroIF(ts.dmod_mode, ts.digital_mode), in->iq_path);
    /* tx-review-4 finding 4: the BK4819's calibration c, ts+0x5dc = stock id 546 */
    return Pmr171EepromCal_BkCal(&in->bk_cal) == 0;
}

_Static_assert(EEPROMCAL_TX_IF_MIN == TXC_TX_IF_MIN && EEPROMCAL_TX_IF_MAX == TXC_TX_IF_MAX, "the TX IF's range");
/* bandpath-fix part 3: the TX carrier's offset from the dial (CW's shift modes), the filters' signal */
int32_t Pmr171TxCarrier_CwOffset(uint32_t hz)
{
    txc_in_t in;
    (void)txc_fill(&in, hz);
    return txc_cw_offset(&in);
}

int Pmr171TxCarrier_IfRefused(uint32_t hz)
{
    txc_in_t in;
    (void)txc_fill(&in, hz);    /* the mode and the IF are set before anything that can fail */
    return !txc_fm_hi(&in) && !txc_if_ok(in.tx_if_hz);
}

int Pmr171TxCarrier_FmHiRefused(uint32_t hz)
{
    txc_in_t in;
    return txc_fill(&in, hz) && txc_fm_hi_unknown(&in);
}

unsigned Pmr171TxCarrier_Refused(uint32_t hz)
{
    txc_in_t in;
    if (txc_fault)
    {
        return 0x200u;          /* an unkey's BK4819 write failed: Pmr171TxCarrier_Faulted */
    }
    if (!txc_fill(&in, hz))
    {
        return 0x100u;
    }
    return (unsigned)txc_refused(&in);
}

int Pmr171TxCarrier_Faulted(void)
{
    return txc_fault;
}

static void txc_latch(void)
{
    txc_fault = 1;
    if (pmr171_txc_unkey_fails < 0xFFFFu)
    {
        pmr171_txc_unkey_fails++;
    }
}

/* One write of the sequence; non-zero: it didn't go out. */
static int txc_once(const txc_op_t *o, int keyed)
{
    switch (o->kind)
    {
    case TXC_OP_SI:
        return Pmr171Si5351_Write(txc_seq.si.w[o->a].reg, txc_seq.si.w[o->a].val, txc_seq.si.w[o->a].len) != 0;
    case TXC_OP_BK:
        return Pmr171Bk_WriteKeyed(o->a, o->v, keyed) != 0;
    case TXC_OP_WAIT:
        HAL_Delay(o->v);
        return 0;
    case TXC_OP_EXP:
    {
        const txsw_op_t t = { TXSW_OP_EXP, o->a, o->b, o->n, o->v };
        return Pmr171TxSwitch_Other(&t) != 0;
    }
    default:
        return 0;
    }
}

/* tx-review-4 finding 2: an unkey BK4819 write waits out a busy SPI2 (the display's DMA,
 * the panel), up to TXC_UNKEY_TRIES tries 1 ms apart; one that never goes out latches
 * the fault, so nothing keys again over a BK4819 left in its TX state. tx-review-5 finding 4:
 * the Si5351 receive state and the exp 7 code the same, so CLK2 is never left in TX unlatched. */
static int txc_unkey_op(const txc_op_t *o)
{
    for (unsigned t = 0; t < TXC_UNKEY_TRIES; t++)
    {
        if (t != 0u)
        {
            HAL_Delay(1);
        }
        if (txc_once(o, 0) == 0)
        {
            return 0;
        }
    }
    txc_latch();
    return 1;
}

static int txc_run(unsigned from, unsigned to, int keyed, int stop)
{
    int failed = 0;
    for (unsigned i = from; i < to && i < txc_seq.n; i++)
    {
        const txc_op_t *o = &txc_seq.op[i];
        const int bad = keyed ? txc_once(o, 1) : txc_unkey_op(o);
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
    txc_move_failed = 0;
    txc_key_hz = hz;
    txc_inv_sb = (uint8_t)txc_invert_sb(in.iq_path);
    txc_fmpl_on = 0;
    const int r = txc_run(0, txc_seq.n, 1, 1);
    if (r == 0 && txc_fm_hi(&in))
    {
        txc_fmpl_p = TXC_FMPL_START;
        txc_fmpl_lvl = txc_fill_lvl;
        txc_fmpl_b = txc_fill_b;
        txc_fmpl_itu = txc_fill_itu;
        txc_fmpl_36 = in.pa36_fm_hi;
        txc_fmpl_on = 1;
    }
    return r;
}

/* txc-fm-digi-2: a new forward reading (the meters glue, the UI loop): keyed FM from 28 MHz, one step of the
 * stock's loop on the power step set now, and 0x36 rewritten when its value changes (the stock's 0x08048c64).
 * A write that fails keeps P and 0x36 as they were, so the next reading tries again. */
void Pmr171TxCarrier_Reading(float fwd_w)
{
    if (!txc_keyed || !txc_fmpl_on)
    {
        return;
    }
    const uint16_t p = txc_fmpl_step(txc_fmpl_p, RadioManagement_PowerStepSet(), fwd_w, 1);
    const int32_t v = txc_fm_pa36(txc_fmpl_lvl, p, txc_fmpl_b, txc_fmpl_itu);
    if (v < 0)
    {
        return;
    }
    if (v != txc_fmpl_36)
    {
        if (Pmr171Bk_WriteKeyed(0x36, (uint16_t)v, 1) != 0)
        {
            return;
        }
        txc_fmpl_36 = v;
    }
    txc_fmpl_p = p;
}

void Pmr171TxCarrier_Unkey(int part)
{
    txc_in_t in;
    unsigned tune = 0;
    if (!txc_keyed)
    {
        return;
    }
    txc_fmpl_on = 0;            /* txc-fm-digi-2: no 0x36 write once the unkey begins */
    (void)txc_fill(&in, txc_key_hz);
    if (txc_unkey(&in, &txc_seq) != 0)
    {
        pmr171_txc_fails++;
        txc_latch();            /* tx-review-5 finding 4: no receive plan, the Si5351 left in TX */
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
        txc_move_failed = 0;
        txc_inv_sb = 0;
    }
}

int Pmr171TxCarrier_Move(uint32_t hz)
{
    txc_in_t in;
    if (!txc_keyed || hz == txc_key_hz)
    {
        return 0;
    }
    /* tx-review-4 finding 5: a TX move the checks let through re-runs the frequency set,
     * as the stock does: the Si5351 TX state, then 0x38/0x39 at the new dial */
    if (!txc_fill(&in, hz) || txc_retune(&in, &txc_seq) != TXC_MAY)
    {
        pmr171_txc_fails++;
        txc_move_failed = 1;    /* nothing written: refused, the caller unkeys */
        return 1;
    }
    txc_key_hz = hz;
    /* tx-review-5 finding 3: a write that failed (0x38 out, 0x39 not) leaves the BK4819 between two
     * frequencies at drive: every move is refused from here (MoveRefused), so the caller's off-band
     * path runs the full unkey at once, not the next PTT pass */
    txc_move_failed = txc_run(0, txc_seq.n, 1, 1) != 0;
    return txc_move_failed;
}

int Pmr171TxCarrier_InvertSb(void)
{
    return txc_keyed && txc_inv_sb;
}

int Pmr171TxCarrier_MoveRefused(uint32_t hz)
{
    return txc_keyed && (txc_move_failed || (hz != txc_key_hz && Pmr171TxCarrier_Refused(hz) != 0u));
}

void Pmr171TxCarrier_Abort(void (*rx_tune)(void))
{
    /* tx-review-4 finding 6: step 8 refused or failed, undone in the stock's unkey order:
     * the Si5351 receive state, the receive tune, the BK4819 receive-on, then the switch */
    static txsw_op_t ops[TXSW_MAX_OPS];
    Pmr171TxCarrier_Unkey(0);
    rx_tune();
    Pmr171TxCarrier_Unkey(1);
    (void)Pmr171TxSwitch_Run(ops, Pmr171TxSwitch_UnkeyOps(ops), 0);
}

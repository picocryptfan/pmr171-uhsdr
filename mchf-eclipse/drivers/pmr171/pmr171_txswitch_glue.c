/* SPDX-License-Identifier: GPL-3.0-or-later
 * The TX switching's glue: the refusal while values are not known, the step
 * lists from firmware/txswitch for the model, and the tuner, expander and DAC
 * steps.  The pin steps run in RadioManagement_SwitchTxRx (pmr171_txswitch_glue.h).
 */
#include "uhsdr_board.h"
#include "rfpath.h"
#include "radio_management.h"
#include "dac.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_txprotect_glue.h"
#include "txprotect.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txswitch_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_txcarrier_glue.h"
#ifdef PMR171_CAT
#include "cat_driver.h"
#include "pmr171_cat_glue.h"
#include "pmr171_oproto_glue.h"
#endif

uint8_t pmr171_txsw_pins_up;            /* PB1 and PA9 set up as outputs (first RF key-up) */
__attribute__((used)) volatile uint16_t pmr171_txsw_unkey_fails;
static txsw_latch_t latch;              /* the last check's frequency, and the keyed one: steps 4-6
                                           ran, the unkey undoes them (latched: tx-recheck finding A) */

static const txsw_row_t *row(void)
{
    return txsw_row(pmr171_rfpath_model, TXSW_ANY_VARIANT);
}

int Pmr171RfPath_GetVariant(rfp_variant_t *v);   /* defined in the rfpath glue */

/* tx-review-5 finding 2: exp 2 bit 3 at an HF key-up only where the stock raises it (txsw_exp2_stock:
 * B the stock's id 63, A its +0x5cf); 1 raise, 0 not, -1 not known (refused) */
static int exp2_hf(uint32_t hz)
{
    rfp_variant_t v;
    if (txsw_band(row(), hz) != TXSW_HF)
    {
        return 1;
    }
    return Pmr171RfPath_GetVariant(&v) ? txsw_exp2_stock(v.b, v.a, hz) : -1;
}

/* The stock's drive inputs at our power step (txsw_power_t).  Not settled: which stock power
 * setting (ts+0x23 HF, ts+0x27 VHF/UHF) each of our power steps is, the power range ts+0x128,
 * and the gain float at 0x24017014 + 0x30, which our import doesn't load (docs/reports/tx-power.md).
 * NULL: with the gate (TXSW_K_DRIVE_STEPS) clear the filled value drives every step; set, every
 * key-up is refused as not known until this is filled. */
static const txsw_power_t *power(void)
{
    return NULL;
}

int Pmr171TxSwitch_VuRefused(uint32_t hz)
{
    return txsw_vu_unknown(row(), hz) != 0u;
}

int Pmr171TxSwitch_KeyUpRefused(uint32_t hz)
{
    txsw_latch_check(&latch, hz);
    txpr_reason_t why = TXPR_TX_NOT_KNOWN;
#ifndef PMR171_RX_ONLY
    const txsw_refuse_t r = txsw_refused(row(), hz);
    if (r == TXSW_MAY_KEY && txsw_step_refused(row(), hz, power()) == 0u
            && txsw_cal_refused(row(), hz, Pmr171EepromCal_TxBandIndex(hz, NULL), &pmr171_txcal) == 0u
            && Pmr171EepromCal_HfFactor(hz, 0u, NULL) >= 0 && hdac.Instance != NULL  /* hf-power: its inputs known */
            && Pmr171TxCarrier_Refused(hz) == 0u           /* tx-carrier: step 8's values known */
            && exp2_hf(hz) >= 0)                           /* tx-review-5 finding 2: the stock's exp 2 branch known */
    {
        return 0;
    }
    if (r == TXSW_NO_PATH)
    {
        why = TXPR_TX_PATH_UNKNOWN;               /* no TX path known at this frequency */
    }
#endif
    Pmr171TxProtect_Refused(why);                 /* the protection's strip text and latch */
#ifdef PMR171_CAT
    CatDriver_DropPtt();                          /* the links are told by the key-up's note */
#endif
    return (int)why;
}

unsigned Pmr171TxSwitch_KeyOps(txsw_op_t *ops, int from_line)
{
    /* the stock's PTT source: 1 the wired PTT (exp 1 bits 8-10 = 7), else 0 (= 1); a key-up from a
     * line on the radio (the mic's PTT or the paddle), as the caller says: PA9 with PB1 on HF, as the
     * stock's keyed read; never on a CAT, link or tune key-up (tx-review-3 finding 5) */
    const uint8_t src = txsw_source(from_line, Board_PttDahLinePressed() ? 1 : 0);
    return txsw_latch_key(&latch, txsw_key_path_x(row(), latch.check_hz, src, exp2_hf(latch.check_hz), ops));
}

unsigned Pmr171TxSwitch_DriveOps(txsw_op_t *ops)
{
    /* HF from the radio's own calibration (tx-cal), VHF/UHF as before */
    return latch.keyed ? txsw_drive_cal(row(), latch.key_hz, Pmr171EepromCal_TxBandIndex(latch.key_hz, NULL), &pmr171_txcal, power(), ops) : 0u;
}

int Pmr171TxSwitch_MoveRefused(uint32_t hz)
{
    /* the stock's band index too: the DAC values were for the key-up's (tx-review-3 finding 2) */
    return latch.keyed && txsw_move_refused(row(), latch.key_hz, Pmr171EepromCal_TxBandIndex(latch.key_hz, NULL),
                                            hz, Pmr171EepromCal_TxBandIndex(hz, NULL)) != 0u; /* nothing switched: nothing to undo */
}

int Pmr171TxSwitch_HfKeyed(uint32_t hz)
{
    return latch.keyed && txsw_refused(row(), hz) == TXSW_MAY_KEY && txsw_band(row(), hz) == TXSW_HF;
}

unsigned Pmr171TxSwitch_UnkeyOps(txsw_op_t *ops)
{
    if (!latch.keyed)
    {
        return 0u;                      /* nothing was switched */
    }
    const unsigned n = txsw_unkey(row(), latch.keyed, ops);
    txsw_latch_unkey(&latch);
    return n;
}

#ifndef PMR171_RX_ONLY
/* As the stock: push-pull, pull-down, low first.  Its own function, with constants, so
 * tools/check-pmr171-pins.py resolves the set-ups (a TX function there, called only
 * from RadioManagement_SwitchTxRx). */
__attribute__((noinline)) void Pmr171TxSwitch_PinsInit(void)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin = PMR171_FULL_TX_HF_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(PMR171_FULL_TX_HF_PORT, PMR171_FULL_TX_HF_PIN, GPIO_PIN_RESET);
    HAL_GPIO_Init(PMR171_FULL_TX_HF_PORT, &g);
    GPIO_InitTypeDef v = { 0 };
    v.Pin = PMR171_FULL_TX_VU_PIN;
    v.Mode = GPIO_MODE_OUTPUT_PP;
    v.Pull = GPIO_PULLDOWN;
    v.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(PMR171_FULL_TX_VU_PORT, PMR171_FULL_TX_VU_PIN, GPIO_PIN_RESET);
    HAL_GPIO_Init(PMR171_FULL_TX_VU_PORT, &v);
    pmr171_txsw_pins_up = 1;
}

/* The trip's and the fault's PB1 and PA9 low, as the stock's trip (0x0806d1a0(0)); only once
 * they're set up (tools/check-pmr171-pins.py lets this function only write them low). */
__attribute__((noinline)) void Pmr171TxSwitch_PinsLow(void)
{
    if (pmr171_txsw_pins_up)
    {
        HAL_GPIO_WritePin(PMR171_FULL_TX_HF_PORT, PMR171_FULL_TX_HF_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(PMR171_FULL_TX_VU_PORT, PMR171_FULL_TX_VU_PIN, GPIO_PIN_RESET);
    }
}
#endif

int Pmr171TxSwitch_Other(const txsw_op_t *o)
{
    switch (o->kind)
    {
    case TXSW_OP_TUNER:
        (void)Pmr171Tuner_SourceCode((uint8_t)o->v);   /* 0 when the tuner holds its relays off: as before, not a failure */
        return 0;
    case TXSW_OP_EXP:
    {
        const uint16_t m = (uint16_t)(((1u << o->n) - 1u) << o->b);
        return expander_key_set(&pmr171_expanders, o->a, m, (uint16_t)(((unsigned)o->v << o->b) & m)) != EXP_OK;
    }
    case TXSW_OP_DAC:
        if (hdac.Instance != NULL)
        {
            return HAL_DAC_SetValue(&hdac, o->a == 1u ? DAC_CHANNEL_1 : DAC_CHANNEL_2, DAC_ALIGN_8B_R, o->v) != HAL_OK; // 8-bit, as the stock writes them
        }
        return 0;
    default:
        return 0;
    }
}

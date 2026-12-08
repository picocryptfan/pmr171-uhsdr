/* SPDX-License-Identifier: GPL-3.0-or-later
 * The TX switching's glue: the refusal while values are not known, the step
 * lists from firmware/txswitch for the model, and the tuner, expander and DAC
 * steps.  The pin steps run in RadioManagement_SwitchTxRx (pmr171_txswitch_glue.h).
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "dac.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_txprotect_glue.h"
#include "txprotect.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txswitch_glue.h"
#ifdef PMR171_CAT
#include "cat_driver.h"
#include "pmr171_cat_glue.h"
#include "pmr171_oproto_glue.h"
#endif

uint8_t pmr171_txsw_pins_up;            /* PB1 and PA9 set up as outputs (first RF key-up) */
static uint32_t key_hz;                 /* the TX frequency the last check passed for */
static uint8_t keyed;                   /* steps 4-6 ran: the unkey undoes them */

static const txsw_row_t *row(void)
{
    return txsw_row(pmr171_rfpath_model, TXSW_ANY_VARIANT);
}

int Pmr171TxSwitch_KeyUpRefused(uint32_t hz)
{
    key_hz = hz;
    txpr_reason_t why = TXPR_TX_NOT_KNOWN;
#ifndef PMR171_RX_ONLY
    const txsw_refuse_t r = txsw_refused(row(), hz);
    if (r == TXSW_MAY_KEY && hdac.Instance != NULL)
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

unsigned Pmr171TxSwitch_KeyOps(txsw_op_t *ops)
{
    /* the stock's PTT source: 1 the wired PTT (exp 1 bits 8-10 = 7), else 0 (= 1) */
    const unsigned n = txsw_key_path(row(), key_hz, Board_PttDahLinePressed() ? 1u : 0u, ops);
    if (n != 0u)
    {
        keyed = 1;
    }
    return n;
}

unsigned Pmr171TxSwitch_DriveOps(txsw_op_t *ops)
{
    return keyed ? txsw_drive(row(), key_hz, ops) : 0u;
}

int Pmr171TxSwitch_MoveRefused(uint32_t hz)
{
    return keyed && txsw_move_refused(row(), key_hz, hz) != 0u; /* nothing switched: nothing to undo */
}

unsigned Pmr171TxSwitch_UnkeyOps(txsw_op_t *ops)
{
    if (!keyed)
    {
        return 0u;                      /* nothing was switched */
    }
    const unsigned n = txsw_unkey(row(), keyed, ops);
    keyed = 0;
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

void Pmr171TxSwitch_Other(const txsw_op_t *o)
{
    switch (o->kind)
    {
    case TXSW_OP_TUNER:
        (void)Pmr171Tuner_SourceCode((uint8_t)o->v);
        break;
    case TXSW_OP_EXP:
    {
        const uint16_t m = (uint16_t)(((1u << o->n) - 1u) << o->b);
        (void)expander_set(&pmr171_expanders, o->a, m, (uint16_t)(((unsigned)o->v << o->b) & m));
        break;
    }
    case TXSW_OP_DAC:
        if (hdac.Instance != NULL)
        {
            HAL_DAC_SetValue(&hdac, o->a == 1u ? DAC_CHANNEL_1 : DAC_CHANNEL_2, DAC_ALIGN_8B_R, o->v); // 8-bit, as the stock writes them
        }
        break;
    default:
        break;
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * The TX switching (firmware/txswitch) at key-up and unkey, in the stock's order.
 * The pin steps (PB1, PA9) run inline in RadioManagement_SwitchTxRx, the one place
 * tools/check-pmr171-pins.py lets a TX-side pin be set up or written; the tuner,
 * expander and DAC steps go through Pmr171TxSwitch_Other. */
#ifndef PMR171_TXSWITCH_GLUE_H
#define PMR171_TXSWITCH_GLUE_H
#include <stdint.h>
#include "txswitch.h"
#include "pmr171_full_pins.h"

/* After every other TX check: 1 (refused, the reason shown, nothing switched) while a
 * value the band of hz needs is not known or DAC1 isn't started. */
int      Pmr171TxSwitch_KeyUpRefused(uint32_t hz);
unsigned Pmr171TxSwitch_KeyOps(txsw_op_t *ops);    /* steps 4-6 */
unsigned Pmr171TxSwitch_DriveOps(txsw_op_t *ops);  /* step 10 */
unsigned Pmr171TxSwitch_UnkeyOps(txsw_op_t *ops);  /* the unkey's steps; none unless keyed */
void     Pmr171TxSwitch_Other(const txsw_op_t *o); /* a tuner, expander or DAC step */
extern uint8_t pmr171_txsw_pins_up;

#ifndef PMR171_RX_ONLY
static inline __attribute__((always_inline)) void Pmr171TxSwitch_Pin(GPIO_TypeDef *port, uint32_t pin, uint16_t level)
{
    if (!pmr171_txsw_pins_up)
    {
        if (!level)
        {
            return;                              /* never set up: nothing to drop */
        }
        /* as the stock: push-pull, pull-down, low first; one constant struct each for the pin check */
        GPIO_InitTypeDef hf = { .Pin = PMR171_FULL_TX_HF_PIN, .Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_PULLDOWN, .Speed = GPIO_SPEED_FREQ_LOW };
        GPIO_InitTypeDef vu = { .Pin = PMR171_FULL_TX_VU_PIN, .Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_PULLDOWN, .Speed = GPIO_SPEED_FREQ_LOW };
        HAL_GPIO_WritePin(PMR171_FULL_TX_HF_PORT, PMR171_FULL_TX_HF_PIN, GPIO_PIN_RESET);
        HAL_GPIO_Init(PMR171_FULL_TX_HF_PORT, &hf);
        HAL_GPIO_WritePin(PMR171_FULL_TX_VU_PORT, PMR171_FULL_TX_VU_PIN, GPIO_PIN_RESET);
        HAL_GPIO_Init(PMR171_FULL_TX_VU_PORT, &vu);
        pmr171_txsw_pins_up = 1;
    }
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif

/* Runs the steps in order; called only from RadioManagement_SwitchTxRx */
static inline __attribute__((always_inline)) void Pmr171TxSwitch_Run(const txsw_op_t *ops, unsigned n)
{
#ifdef PMR171_RX_ONLY
    (void)ops;
    (void)n;                                     /* no TX-side pin in this image */
#else
    for (unsigned i = 0; i < n && i < TXSW_MAX_OPS; i++)
    {
        const txsw_op_t *o = &ops[i];
        if (o->kind != TXSW_OP_PIN)
        {
            Pmr171TxSwitch_Other(o);
        }
        else if (o->a == 1u && o->b == 1u)
        {
            Pmr171TxSwitch_Pin(PMR171_FULL_TX_HF_PORT, PMR171_FULL_TX_HF_PIN, o->v);
        }
        else if (o->a == 0u && o->b == 9u)
        {
            Pmr171TxSwitch_Pin(PMR171_FULL_TX_VU_PORT, PMR171_FULL_TX_VU_PIN, o->v);
        }
        /* another pin: none in the table; add it here with its allow-list entry */
    }
#endif
}

#endif

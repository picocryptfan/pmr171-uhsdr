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
int      Pmr171TxSwitch_VuRefused(uint32_t hz);      /* tx-vu: 1 on VHF/UHF while its drive is not confirmed */
int      Pmr171TxSwitch_KeyUpRefused(uint32_t hz);   /* 0: may key; else the txpr_reason_t shown */
unsigned Pmr171TxSwitch_KeyOps(txsw_op_t *ops, int by); /* steps 4-6; by (txsw_by_t): LINE the mic's PTT (or the
                                                   shared PTT/dah line), CAT and VOX the stock's source 2 (exp 1 bits
                                                   8-10 not written), OTHER a link or an app, PADDLE and TUNE the last
                                                   key-up's source (vu-exp2) */
unsigned Pmr171TxSwitch_DriveOps(txsw_op_t *ops);  /* step 10 */
unsigned Pmr171TxSwitch_UnkeyOps(txsw_op_t *ops);  /* the unkey's steps; none unless keyed */
int Pmr171TxSwitch_SpkMayOn(void);                 /* spkamp-tx: 0 while a key-up holds the speaker amp off */
int      Pmr171TxSwitch_HfKeyed(uint32_t hz);     /* 1: steps 4-6 ran and hz is on an HF path the switch allows */
int      Pmr171TxSwitch_Other(const txsw_op_t *o); /* a tuner, expander, wait or DAC step: 0 done, 1 failed */
extern uint8_t pmr171_txsw_pins_up;
extern volatile uint16_t pmr171_txsw_unkey_fails;  /* the unkey's and step 10's failed steps, for the diagnostics (SWD) */
void     Pmr171TxSwitch_PinsInit(void);        /* only from RadioManagement_SwitchTxRx, first RF key-up */
void     Pmr171TxSwitch_PinsLow(void);         /* PB1 and PA9 low once set up: the trip and the fault */
/* Keyed, a move to hz: 1 when it leaves the key-up's band (PB1 or PA9) or lands where the path
 * or a value is not known: the caller unkeys fully first.  0 when not keyed or the same band. */
int      Pmr171TxSwitch_MoveRefused(uint32_t hz);

#ifndef PMR171_RX_ONLY
static inline __attribute__((always_inline)) void Pmr171TxSwitch_Pin(GPIO_TypeDef *port, uint32_t pin, uint16_t level)
{
    if (!pmr171_txsw_pins_up)
    {
        if (!level)
        {
            return;                              /* never set up: nothing to drop */
        }
        Pmr171TxSwitch_PinsInit();               /* PB1 and PA9 as outputs, low */
    }
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif

/* Runs the steps in order; called only from RadioManagement_SwitchTxRx.  Returns the first failed
 * step's index, n when none failed (tx-review-3 finding 3).  stop: no step runs after a failed one (the
 * key path: txsw_key_failed); else every step runs and the failures are counted (pmr171_txsw_unkey_fails). */
static inline __attribute__((always_inline)) unsigned Pmr171TxSwitch_Run(const txsw_op_t *ops, unsigned n, int stop)
{
    unsigned first = n;
#ifdef PMR171_RX_ONLY
    (void)ops;
    (void)stop;                                  /* no TX-side pin in this image */
#else
    unsigned fails = 0;
    for (unsigned i = 0; i < n && i < TXSW_MAX_OPS; i++)
    {
        const txsw_op_t *o = &ops[i];
        if (o->kind != TXSW_OP_PIN)
        {
            if (Pmr171TxSwitch_Other(o) != 0)
            {
                fails++;
                first = first == n ? i : first;
                if (stop)
                {
                    break;
                }
            }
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
    if (!stop && fails != 0u)
    {
        pmr171_txsw_unkey_fails = txsw_count_add(pmr171_txsw_unkey_fails, fails);
    }
#endif
    return first;
}

#endif

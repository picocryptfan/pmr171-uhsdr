/* SPDX-License-Identifier: GPL-3.0-or-later
 * The wired PTT and key lines: PG10 (mic PTT), PC2 and PB8 (paddles) on the
 * PMR-171, from firmware/pttpin's table keyed by model id and variant.  Inputs
 * with pull-up, EXTI on the falling edge, as the stock sets them up
 * (docs/pin-map.md).  A press goes to the same path as UHSDR's PTT/dah line:
 * Pmr171Ptt_Press, then RadioManagement_Request_TxOn, whose TX checks run in
 * RadioManagement_SwitchTxRx before anything switches.  Unlike the stock, which
 * sets PA9 in this interrupt before its checks, nothing switches here.
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "cw_gen.h"
#include "pmr171_cwtext_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_full_pins.h"
#include "pmr171_pttpin_glue.h"

static const pttpin_row_t *row;     /* NULL: no row, nothing set up, nothing read */

static GPIO_TypeDef *port_of(uint8_t p)
{
    static GPIO_TypeDef *const ports[] = { GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG, GPIOH, GPIOI };
    return p < sizeof ports / sizeof ports[0] ? ports[p] : NULL;
}

static uint8_t up;                  /* bit per pttpin_line_t: set up */

static inline __attribute__((always_inline)) void in_irq(GPIO_TypeDef *port, uint32_t pin, IRQn_Type irq)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin = pin;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &g);                 /* also points the EXTI line at this port */
    HAL_NVIC_SetPriority(irq, 14, 0);        /* UHSDR's paddle priority */
    HAL_NVIC_EnableIRQ(irq);
}

/* The table picks the pins; each one this glue can set up is a constant here and an
 * allow-list entry in pmr171_full_pins.h, for tools/check-pmr171-pins.py.  Any other
 * pin isn't set up and reads as up. */
static inline __attribute__((always_inline)) unsigned setup(pttpin_pin_t p)
{
    if (p.port == 6u && p.pin == 10u)
        in_irq(PMR171_FULL_PTT_PORT, PMR171_FULL_PTT_PIN, EXTI15_10_IRQn);
    else if (p.port == 2u && p.pin == 2u)
        in_irq(PMR171_FULL_KEY_DAH_PORT, PMR171_FULL_KEY_DAH_PIN, EXTI2_IRQn);
    else if (p.port == 1u && p.pin == 8u)
        in_irq(PMR171_FULL_KEY_DIT_PORT, PMR171_FULL_KEY_DIT_PIN, EXTI9_5_IRQn);
    else
        return 0u;
    return 1u;
}

__attribute__((noinline)) void Pmr171PttPin_Init(void)   /* the pin check looks for the set-ups here */
{
    const pttpin_row_t *r = pttpin_row(pmr171_rfpath_model, PTTPIN_ANY_VARIANT);
    if (r == NULL || r == row)
        return;                              /* no row: the lines stay as they are, read as up */
    up = (uint8_t)((setup(r->ptt) << PTTPIN_LINE_PTT) | (setup(r->dah) << PTTPIN_LINE_DAH)
                   | (setup(r->dit) << PTTPIN_LINE_DIT));
    row = r;
}

_Bool Pmr171PttPin_Held(pttpin_line_t line)
{
    if (row == NULL || line > PTTPIN_LINE_DIT || !(up & (1u << line)))
        return false;                        /* an unset pin reads 0, which would be "held" */
    const pttpin_pin_t p = line == PTTPIN_LINE_PTT ? row->ptt
                         : line == PTTPIN_LINE_DAH ? row->dah
                         : line == PTTPIN_LINE_DIT ? row->dit
                         : (pttpin_pin_t){ PTTPIN_NO_PORT, 0 };
    GPIO_TypeDef *port = port_of(p.port);
    return port != NULL && p.pin < 16u && (port->IDR & (1u << p.pin)) == 0u;   /* active low */
}

void Pmr171PttPin_Exti(uint16_t gpio_pin)
{
    const pttpin_line_t line = pttpin_line(row, gpio_pin);
    const pttpin_mode_t m = {
        .cw_type = ts.dmod_mode == DEMOD_CW || is_demod_rtty() || is_demod_psk() || ts.cw_text_entry,
        .straight = ts.cw_keyer_mode == CW_KEYER_MODE_STRAIGHT,
        .rx_only = RadioManagement_IsTxDisabledBy(TX_DISABLE_RXMODE),
    };
    const unsigned act = pttpin_edge(line, Pmr171PttPin_Held(line), &m);
    if (act & PTTPIN_DO_PRESS)
        Pmr171Ptt_Press();                   /* stops any automatic send first */
    if (act & PTTPIN_DO_TX)
        (line == PTTPIN_LINE_PTT ? RadioManagement_Request_TxOnLine      /* vu-exp2: the paddle keeps */
                                 : RadioManagement_Request_TxOnPaddle)(); /* the last source; the TX checks run at the switch, before anything keys */
    if (act & PTTPIN_DO_DAH)
        CwGen_DahIRQ();
    if (act & PTTPIN_DO_DIT)
        CwGen_DitIRQ();
}

void Pmr171PttPin_Irq(unsigned first, unsigned last)
{
    for (unsigned n = first; n <= last && n < 16u; n++)
        HAL_GPIO_EXTI_IRQHandler((uint16_t)(1u << n));   /* acts only on a pending line */
}

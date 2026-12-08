/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the Bluetooth module on USART1 (pmr171_bt_glue.h). */
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
#include "uhsdr_board.h"
#include "radio_management.h"
#include "pmr171_bt_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_expander_glue.h"
#include "pmr171_full_pins.h"
#include "expander.h"
#include "pmr171_fm_glue.h"
#include "btmod.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_cwtext_glue.h"

#ifndef USART_CR1_RXNEIE
#define USART_CR1_RXNEIE USART_CR1_RXNEIE_RXFNEIE
#endif
#ifndef USART_CR1_TXEIE
#define USART_CR1_TXEIE USART_CR1_TXEIE_TXFNFIE
#endif
#ifndef USART_ISR_RXNE
#define USART_ISR_RXNE USART_ISR_RXNE_RXFNE
#endif
#ifndef USART_ISR_TXE
#define USART_ISR_TXE USART_ISR_TXE_TXFNF
#endif
#ifndef USART_ICR_NECF
#define USART_ICR_NECF USART_ICR_NCF
#endif
#define BT_RX_SIZE 512u
#define BT_TX_SIZE 1024u
#define BT_ERR_ICR (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)

uint8_t pmr171_bt_vol = PMR171_BT_VOL_DEFAULT;
uint8_t pmr171_bt_mic = PMR171_BT_MIC_DEFAULT;
uint8_t pmr171_bt_music_vol = PMR171_BT_MUSIC_DEFAULT;

static volatile uint8_t rx_buf[BT_RX_SIZE];
static volatile uint32_t rx_head, rx_tail;        /* head: the interrupt; tail: main loop */
static volatile uint8_t tx_buf[BT_TX_SIZE];
static volatile uint32_t tx_head, tx_tail;        /* head: main loop; tail: the interrupt */
static volatile uint32_t line_errors;
static uint32_t errors_seen, baud_now;
static bt_t bt;
static uint8_t started, keyed, vol_now, mic_now, music_vol_now, link_was;

/* PB6 USART1_TX, PB7 USART1_RX: AF7 with pull-up (docs/reports/uart-trace.md). */
__attribute__((noinline)) void Pmr171Bt_PinsInit(void)
{
    GPIO_InitTypeDef g = { 0 };
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = PMR171_FULL_BT_TX_PIN | PMR171_FULL_BT_RX_PIN;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(PMR171_FULL_BT_TX_PORT, &g);
}

void USART1_IRQHandler(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        USART1->ICR = BT_ERR_ICR;
        line_errors++;
    }
    if (isr & USART_ISR_RXNE) {                   /* the receive buffer, nothing more */
        const uint8_t c = (uint8_t)USART1->RDR;
        const uint32_t h = (rx_head + 1u) % BT_RX_SIZE;
        if (h != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = h;
        }
    }
    if ((USART1->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE)) {
        if (tx_tail != tx_head) {
            USART1->TDR = tx_buf[tx_tail];
            tx_tail = (tx_tail + 1u) % BT_TX_SIZE;
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

/* The kernel clock is PCLK2 unless the clock set-up picked another source. */
static void set_baud(void *u, uint32_t baud)
{
    (void)u;
    if (RCC->D2CCIP2R & RCC_D2CCIP2R_USART16SEL_Msk)
        return;
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    __HAL_RCC_USART1_CLK_ENABLE();
    Pmr171Bt_PinsInit();
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = USART_CR3_OVRDIS;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + baud / 2u) / baud;
    rx_head = rx_tail = tx_head = tx_tail = 0;
    USART1->ICR = BT_ERR_ICR;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    HAL_NVIC_SetPriority(USART1_IRQn, 14, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    baud_now = baud;
}

uint32_t Pmr171Bt_TxFree(void)
{
    if (!baud_now)
        return 0;
    return BT_TX_SIZE - 1u - (tx_head + BT_TX_SIZE - tx_tail) % BT_TX_SIZE;
}

int Pmr171Bt_Send(const uint8_t *buf, uint32_t len)
{
    if (!baud_now || len == 0)
        return 0;
    const uint32_t used = (tx_head + BT_TX_SIZE - tx_tail) % BT_TX_SIZE;
    if (len > BT_TX_SIZE - 1u - used)
        return 0;
    uint32_t h = tx_head;
    for (uint32_t i = 0; i < len; i++) {
        tx_buf[h] = buf[i];
        h = (h + 1u) % BT_TX_SIZE;
    }
    __DMB();
    tx_head = h;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    USART1->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(primask);
    return 1;
}

static int send_cmd(void *u, const char *cmd)
{
    (void)u;
    uint8_t line[48];
    uint32_t n = 0;
    while (cmd[n] && n < sizeof line - 2u) {
        line[n] = (uint8_t)cmd[n];
        n++;
    }
    line[n++] = '\r';                             /* CR LF: the usual end (guess) */
    line[n++] = '\n';
    return Pmr171Bt_Send(line, n) ? 0 : -1;
}

/* Expander 0 and 2 bits from the model table; none of them is TX-side, and
 * expander_set refuses any that is. */
static int route(void *u, unsigned exp, uint16_t mask, uint16_t value)
{
    (void)u;
    return expander_set(&pmr171_expanders, exp, mask, value) == EXP_OK ? 0 : -1;
}

static int tx_check(void *u)
{
    (void)u;
    if (RadioManagement_IsTxDisabled())
        return -1;
    return Pmr171TxPolicy_KeyUp(df.tune_new, ts.dmod_mode) == TXP_OK ? 0 : -1;
}

static void ptt(void *u, int on)
{
    (void)u;
    if (on && !keyed)
        Pmr171Ptt_Press();                        /* the mic's PTT stops any automatic send first */
    keyed = (uint8_t)(on != 0);
    if (on)
        RadioManagement_Request_TxOn();           /* checked again in SwitchTxRx */
    else
        RadioManagement_Request_TxOff();
}

/* Our protocol: the oproto glue's Bluetooth port, with its own decoder. */
static int feed_oproto(void *u, uint8_t b) { (void)u; return Pmr171Oproto_BtFeed(b); }
static int feed_cat(void *u, uint8_t b) { (void)u; return Pmr171Cat_BtFeed(b); }
static int feed_kiss(void *u, uint8_t b) { (void)u; return Pmr171Oproto_BtKiss(b); }

static int in_tx(void *u) { (void)u; return ts.txrx_mode == TRX_MODE_TX; }

static const bt_ops_t ops = { send_cmd, set_baud, route, tx_check, ptt, feed_oproto, feed_cat, NULL, in_tx, feed_kiss };

void Pmr171Bt_Poll(void)
{
    const uint32_t now = HAL_GetTick();
    if (!started) {
        /* the radio's TOT in seconds (txprotect); 61 and over: off, so btmod's cap */
        const uint32_t tot = pmr171_tot_timer >= 61u ? 0u : pmr171_tot_timer * 1000u;
        vol_now = pmr171_bt_vol; mic_now = pmr171_bt_mic; music_vol_now = pmr171_bt_music_vol;
        bt_init(&bt, &ops, bt_model_for(pmr171_rfpath_model, BT_MODEL_ANY),
                vol_now, mic_now, music_vol_now, tot);
        started = 1;
    }
    if (pmr171_bt_vol != vol_now)             { vol_now = pmr171_bt_vol; bt_set_volume(&bt, vol_now); }
    if (pmr171_bt_mic != mic_now)             { mic_now = pmr171_bt_mic; bt_set_mic(&bt, mic_now); }
    if (pmr171_bt_music_vol != music_vol_now) { music_vol_now = pmr171_bt_music_vol; bt_set_music_volume(&bt, music_vol_now); }
    if (line_errors != errors_seen) {         /* a broken line ends a held key */
        errors_seen = line_errors;
        if (keyed)
            bt_link_lost(&bt);
    }
    for (uint32_t n = 0; rx_tail != rx_head && n < 64u && !Pmr171Oproto_BtHold(); n++) {
        uint8_t c = rx_buf[rx_tail];          /* a byte at a time: our link's frames stop at the pass cap */
        rx_tail = (rx_tail + 1u) % BT_RX_SIZE;
        bt_rx(&bt, &c, 1, now);
    }
    bt_poll(&bt, now);
    if (link_was && !bt.link)
        Pmr171Oproto_BtClosed();              /* the module's DISCONNECT: our session there ends */
    link_was = bt.link;
}

uint8_t Pmr171Bt_Family(void) { return bt_family(&bt); }
int     Pmr171Bt_Music(int open) { return Pmr171Audio_Music(open); }
int     Pmr171Bt_MusicOn(void) { return bt.music; }
uint8_t Pmr171Bt_Link(void) { return started ? bt.link : 0; }
int     Pmr171Bt_MusicOpen(void) { return bt_music(&bt, 1); }
/* 1 once the route is out, or there is none to put out */
int     Pmr171Bt_MusicClose(void) { return bt_music(&bt, 0) == 0 || !bt.row || !bt.row->route[0].mask; }
int     Pmr171Bt_PttActive(void) { return keyed; }
int     Pmr171Bt_MicAsking(void) { return started && bt_mic_asking(&bt); }
void    Pmr171Bt_MicShown(uint32_t now) { if (started) bt_mic_shown(&bt, now); }
int     Pmr171Bt_MicAnswer(int allow, uint32_t press_ms, int hold, uint32_t now)
{
    return started ? bt_mic_answer(&bt, allow, press_ms, hold, now) : 0;
}
void    Pmr171Bt_MicDrop(void) { if (started) bt_mic_drop(&bt); }
#endif /* PMR171_BOARD && PMR171_CAT */

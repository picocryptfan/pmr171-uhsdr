/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: UART7, CAT on the RS-232 jack.  See pmr171_uart_glue.h.
 * Registers are set directly, as the HAL's UART module is not built here.
 */
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
#include "uhsdr_board.h"
#include "pmr171_uart_glue.h"
#include "pmr171_rfpath_glue.h"
#include "cat_ports.h"

#ifndef USART_CR1_TXEIE
#define USART_CR1_TXEIE USART_CR1_TXEIE_TXFNFIE
#endif
#ifndef USART_ICR_NECF
#define USART_ICR_NECF USART_ICR_NCF
#endif
#ifndef USART_ISR_TXE
#define USART_ISR_TXE USART_ISR_TXE_TXFNF
#endif

#define RX_SIZE 512u                       /* the DMA ring: 44 ms at 115200 */
#define TX_SIZE 1024u
#define RX_DMA  DMA1_Stream5               /* free on this board (basesw/ovi40-h7) */
#define RX_MUX  DMAMUX1_Channel5
#define RX_DMA_FLAGS (0x3Du << 6)          /* stream 5's flags in DMA1 HIFCR */
#define UART_ERR_ICR (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)

static uint8_t __UHSDR_DMAMEM __attribute__((aligned(32))) rx_dma[RX_SIZE];
static uint32_t rx_tail;
static volatile uint8_t tx_buf[TX_SIZE];
static volatile uint32_t tx_head, tx_tail; /* head: main loop; tail: the interrupt */
static uint32_t baud_now, baud_failed;     /* in force; refused (kernel clock) */
static volatile uint32_t idle_events, line_errors;

static const uint32_t bauds[] = { 4800u, 9600u, 19200u, 38400u, 57600u, 115200u };

/* The only driver here is for UART7 on PF6/PF7: a table row naming another port
 * leaves the link off until that board's driver exists. */
static uint32_t wanted_baud(void)
{
    cat_port_t p;
    const uint8_t s = pmr171_rs232;
    if (s == PMR171_RS232_OFF || s > PMR171_RS232_MAX
        || !cat_port_for(pmr171_rfpath_model, CAT_PORTS_ANY, CAT_IF_RS232, &p)
        || p.uart != 7 || p.rx_port != 'F' || p.rx_pin != 6 || p.tx_port != 'F' || p.tx_pin != 7)
        return 0;
    return s == PMR171_RS232_STOCK ? p.baud : bauds[s - 2u];
}

/* PF6 UART7_RX, PF7 UART7_TX: AF7 with pull-up, as the stock sets them. */
__attribute__((noinline)) void Pmr171Uart_PinsInit(void)
{
    GPIO_InitTypeDef g = { 0 };
    __HAL_RCC_GPIOF_CLK_ENABLE();
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GPIOF, &g);
}

static void dma_off(void)
{
    RX_DMA->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (RX_DMA->CR & DMA_SxCR_EN); i++)
        ;                                  /* ends within a byte; capped */
}

static void uart7_stop(void)
{
    HAL_NVIC_DisableIRQ(UART7_IRQn);
    UART7->CR1 = 0;
    UART7->CR3 = 0;
    dma_off();
    tx_head = tx_tail = 0;
}

static int uart7_start(uint32_t baud)
{
    /* the kernel clock: PCLK1 unless the clock set-up picked another source */
    if (RCC->D2CCIP2R & RCC_D2CCIP2R_USART28SEL_Msk)
        return 0;
    const uint32_t clk = HAL_RCC_GetPCLK1Freq();
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    Pmr171Uart_PinsInit();
    UART7->CR1 = 0;
    UART7->CR2 = 0;
    UART7->BRR = (clk + baud / 2u) / baud;
    UART7->CR3 = USART_CR3_DMAR | USART_CR3_OVRDIS;   /* overrun detection off, as the stock */
    dma_off();
    DMA1->HIFCR = RX_DMA_FLAGS;
    RX_MUX->CCR = DMA_REQUEST_UART7_RX;
    RX_DMA->PAR = (uint32_t)&UART7->RDR;
    RX_DMA->M0AR = (uint32_t)rx_dma;
    RX_DMA->NDTR = RX_SIZE;
    RX_DMA->FCR = 0;                                  /* direct mode, bytes */
    RX_DMA->CR = DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_EN;
    rx_tail = 0;
    tx_head = tx_tail = 0;
    UART7->ICR = USART_ICR_IDLECF | UART_ERR_ICR;
    UART7->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE | USART_CR1_UE;
    HAL_NVIC_SetPriority(UART7_IRQn, 14, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    return 1;
}

/* Idle line: the end of a burst, counted; line errors cleared; the send queue
 * fed into TDR one byte per TXE. */
void UART7_IRQHandler(void)
{
    const uint32_t isr = UART7->ISR;
    if (isr & USART_ISR_IDLE) {
        UART7->ICR = USART_ICR_IDLECF;
        idle_events++;
    }
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        UART7->ICR = UART_ERR_ICR;
        line_errors++;
    }
    if ((UART7->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE)) {
        if (tx_tail != tx_head) {
            UART7->TDR = tx_buf[tx_tail];
            tx_tail = (tx_tail + 1u) % TX_SIZE;
        } else {
            UART7->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

uint32_t Pmr171Uart_Poll(uint8_t *buf, uint32_t max)
{
    const uint32_t want = wanted_baud();
    if (want != baud_now && want != baud_failed) {
        if (baud_now)
            uart7_stop();
        baud_now = 0;
        baud_failed = 0;
        if (want) {
            if (uart7_start(want))
                baud_now = want;
            else
                baud_failed = want;        /* not retried until the setting changes */
        }
    }
    if (!baud_now)
        return 0;
    const uint32_t head = (RX_SIZE - RX_DMA->NDTR) % RX_SIZE;
    SCB_InvalidateDCache_by_Addr((uint32_t *)(void *)rx_dma, RX_SIZE);
    uint32_t n = 0;
    while (rx_tail != head && n < max) {
        buf[n++] = rx_dma[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_SIZE;
    }
    return n;
}

int Pmr171Uart_Send(const uint8_t *buf, uint32_t len)
{
    if (!baud_now || len == 0)
        return 0;
    const uint32_t used = (tx_head + TX_SIZE - tx_tail) % TX_SIZE;
    if (len > TX_SIZE - 1u - used)
        return 0;
    uint32_t h = tx_head;
    for (uint32_t i = 0; i < len; i++) {
        tx_buf[h] = buf[i];
        h = (h + 1u) % TX_SIZE;
    }
    __DMB();
    tx_head = h;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    UART7->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(primask);
    return 1;
}
#endif /* PMR171_BOARD && PMR171_CAT */

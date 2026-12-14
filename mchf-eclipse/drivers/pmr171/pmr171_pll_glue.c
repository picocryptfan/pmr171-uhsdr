/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: receive LO on SPI4 (see pmr171_pll_glue.h).
 */
#include "uhsdr_board.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_pll_glue.h"
#include "spipll.h"
#include "pmr171_cat_glue.h"

static SPI_HandleTypeDef pmr171_hspi4;
static uint8_t pll_ready, gain_held;
static uint32_t last_hz;
static volatile uint8_t busy;                   /* 1 while words go out: the hop tick waits a tick */

/* Busy wait on SysTick, as the stock's microsecond delay does. */
static void Pmr171Pll_DelayUs(uint32_t us)
{
    const uint32_t load = SysTick->LOAD + 1u;
    const uint32_t need = us * (load / 1000u);
    uint32_t last = SysTick->VAL, done = 0;
    while (done < need)
    {
        uint32_t now = SysTick->VAL;
        done += (last >= now) ? (last - now) : (last + load - now);
        last = now;
    }
}

static void Pmr171Pll_Word(uint32_t w)
{
    uint8_t b[3] = { (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w };
    GPIO_ResetBits(GPIOB, GPIO_PIN_10);        /* select low */
    Pmr171Pll_DelayUs(1);
    HAL_SPI_Transmit(&pmr171_hspi4, b, sizeof b, 100);
    Pmr171Pll_DelayUs(1);
    GPIO_SetBits(GPIOB, GPIO_PIN_10);          /* select high */
    Pmr171Pll_DelayUs(10);
}

void Pmr171Pll_Tune(uint32_t hz)
{
    spipll_words_t w;
    if (!pll_ready || spipll_tune(&spipll_plan_pmr171, hz, pmr171_rfg, &w) != SPIPLL_OK)
    {
        return;
    }
    busy = 1;
    last_hz = hz;
    Pmr171RfPath_NoteLo(hz); // bandpath-fix: diag reads the LO beside the band path
    gain_held = 0;
    for (unsigned i = 0; i < w.n; i++)
    {
        Pmr171Pll_DelayUs(10);
        Pmr171Pll_Word(w.w[i]);
    }
    busy = 0;
}

int Pmr171Pll_Busy(void) { return busy; }
uint32_t Pmr171Pll_LastHz(void) { return last_hz; }

void Pmr171Pll_Init(void)
{
    GPIO_InitTypeDef g = { 0 };

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SPI4_CLK_ENABLE();

    GPIO_SetBits(GPIOB, GPIO_PIN_10);          /* select high before it drives */
    g.Pin = GPIO_PIN_10;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    g.Pin = GPIO_PIN_2 | GPIO_PIN_6;           /* SCK, MOSI */
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLDOWN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF5_SPI4;
    HAL_GPIO_Init(GPIOE, &g);

    /* SPI4's kernel clock is APB2 here; the stock runs it at 48 MHz / 16 = 3 MHz.
     * Take the smallest prescaler that stays at or under 3 MHz. */
    static const uint32_t presc[] = { SPI_BAUDRATEPRESCALER_2, SPI_BAUDRATEPRESCALER_4,
        SPI_BAUDRATEPRESCALER_8, SPI_BAUDRATEPRESCALER_16, SPI_BAUDRATEPRESCALER_32,
        SPI_BAUDRATEPRESCALER_64, SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256 };
    uint32_t clk = HAL_RCC_GetPCLK2Freq() / 2u;
    unsigned i = 0;
    while (clk > 3000000u && i < 7u)
    {
        clk /= 2u;
        i++;
    }

    pmr171_hspi4.Instance = SPI4;
    pmr171_hspi4.Init.Mode = SPI_MODE_MASTER;
    pmr171_hspi4.Init.Direction = SPI_DIRECTION_1LINE;
    pmr171_hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
    pmr171_hspi4.Init.CLKPolarity = SPI_POLARITY_LOW;
    pmr171_hspi4.Init.CLKPhase = SPI_PHASE_1EDGE;
    pmr171_hspi4.Init.NSS = SPI_NSS_SOFT;
    pmr171_hspi4.Init.BaudRatePrescaler = presc[i];
    pmr171_hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
    pmr171_hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
    pmr171_hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    pmr171_hspi4.Init.CRCPolynomial = 0;
    pmr171_hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    pmr171_hspi4.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    pmr171_hspi4.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    if (HAL_SPI_Init(&pmr171_hspi4) != HAL_OK)
    {
        return; /* left untuned: no hook */
    }

    /* the stock's start-up: the gain word 14 times, 10 ms apart (RFG's, where the fixed
     * base word 0x014001 went before; path code 0, as the stock's start-up); the first tune
     * comes with UHSDR's first frequency change */
    for (unsigned n = 0; n < SPIPLL_START_R1_COUNT; n++)
    {
        Pmr171Pll_Word(spipll_r1(pmr171_rfg, 0));
        HAL_Delay(10);
    }
    pll_ready = 1;
    pmr171_pll_tune = Pmr171Pll_Tune;
}

void Pmr171Pll_SetGain(uint8_t g)
{
    pmr171_rfg = g > PMR171_RFG_MAX ? PMR171_RFG_MAX : g;
    gain_held = 1;
    Pmr171Pll_Poll();
}

void Pmr171Pll_Poll(void)
{
    if (gain_held && pll_ready && last_hz != 0 && ts.txrx_mode != TRX_MODE_TX)
    {
        Pmr171Pll_Tune(last_hz);
    }
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the BK4819 on SPI2 (see pmr171_bk4819_glue.h).
 * firmware/bk4819 refuses every write that would turn on its transmitter.
 */
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "pmr171_bk4819_glue.h"
#include "pmr171_rfpath_glue.h"
#include "bk4819.h"

extern SPI_HandleTypeDef hspi2;
void UiLcdHy28_Pmr171_SpiIdle(void); /* waits out a panel pixel run on SPI2 */
void UiLcdHy28_Pmr171_SpiForBk4819(void); /* SPI2 back to 8 MHz after a panel write */

static uint8_t bk_started;  /* the start-up went out whole */
static uint8_t bk_missed;   /* a write in this sequence was not sent */

static void Pmr171Bk_Wait(void *ctx, unsigned ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static const bk4819_t pmr171_bk = { Pmr171Bk_Send, Pmr171Bk_Wait, NULL };

static int Pmr171Bk_BusFree(void)
{
    return __get_IPSR() == 0
        && hspi2.State == HAL_SPI_STATE_READY
        && (PMR171_FULL_LCD_CS_PORT->IDR & PMR171_FULL_LCD_CS_PIN) != 0;
}

void __attribute__((noinline)) Pmr171Bk_Send(void *ctx, const uint8_t frame[3])
{
    (void)ctx;
    if (bk_missed || !Pmr171Bk_BusFree())
    {
        bk_missed = 1;
        return;
    }
    UiLcdHy28_Pmr171_SpiIdle();
    UiLcdHy28_Pmr171_SpiForBk4819();
    GPIO_ResetBits(PMR171_FULL_BK4819_SEL_PORT, PMR171_FULL_BK4819_SEL_PIN);
    if (HAL_SPI_Transmit(&hspi2, (uint8_t *)frame, 3, 6) != HAL_OK)
    {
        bk_missed = 1;
    }
    GPIO_SetBits(PMR171_FULL_BK4819_SEL_PORT, PMR171_FULL_BK4819_SEL_PIN);
}

void Pmr171Bk_RxChange(uint32_t hz)
{
    Pmr171RfPath_Exp4Rx(hz);
    bk_missed = 0;
    if (!bk_started)
    {
        bk4819_startup(&pmr171_bk);
        bk_started = !bk_missed;
    }
    else
    {
        bk4819_rx_on(&pmr171_bk);
    }
    (void)bk4819_write(&pmr171_bk, 0x30, 0x0000); /* uhf-birdies test: the BK4819's VCO, PLL, receive and DSP all off */
}

void Pmr171Bk_Init(void)
{
    pmr171_rx_after_lo = Pmr171Bk_RxChange;
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the BK4819 on SPI2 (see pmr171_bk4819_glue.h).
 * firmware/bk4819 refuses every write that would turn on its transmitter.
 */
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "pmr171_bk4819_glue.h"
#include "pmr171_rfpath_glue.h"
#include "bk4819.h"
#include "pmr171_power_glue.h"

extern SPI_HandleTypeDef hspi2;
void UiLcdHy28_Pmr171_SpiIdle(void); /* waits out a panel pixel run on SPI2 */
void UiLcdHy28_Pmr171_SpiForBk4819(void); /* SPI2 back to 8 MHz after a panel write */
void UiLcdHy28_Pmr171_PanelRelease(void); /* closes a pixel write left open: PD7 up */

static uint8_t bk_started;  /* the start-up went out whole */
static uint8_t bk_missed;   /* a write in this sequence was not sent */

static void Pmr171Bk_Wait(void *ctx, unsigned ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static const bk4819_t pmr171_bk = { Pmr171Bk_Send, Pmr171Bk_Wait, NULL };

/* nor-flash-3: the display leaves PD7 low after each pixel write until its next command,
 * so the PD7 check alone skipped a sequence whenever the screen had drawn since its last
 * command. The open write is closed first, as the NOR glue does; a band being drawn
 * stays open, and the sequence is skipped and counted (pmr171_diag.bk_seq). */
/* out of line: the pins check's linear pass carried GPIOB's base across Pmr171Bk_Send's
 * return into this store and took it for a MODER write (build of fork 402486f0) */
static void __attribute__((noinline)) Pmr171Bk_Miss(void)
{
    bk_missed = 1;
}

static int Pmr171Bk_BusFree(void)
{
    if (__get_IPSR() != 0 || hspi2.State != HAL_SPI_STATE_READY)
    {
        return 0;
    }
    UiLcdHy28_Pmr171_PanelRelease();
    return (PMR171_FULL_LCD_CS_PORT->IDR & PMR171_FULL_LCD_CS_PIN) != 0;
}

static void Pmr171Bk_Count(void)
{
    uint32_t v = pmr171_diag.bk_seq, skipped = v & 0xFFFFu, runs = v >> 16;
    if (runs < 0xFFFFu)
    {
        runs++;
    }
    if (bk_missed && skipped < 0xFFFFu)
    {
        skipped++;
    }
    pmr171_diag.bk_seq = skipped | runs << 16;
}

void __attribute__((noinline)) Pmr171Bk_Send(void *ctx, const uint8_t frame[3])
{
    (void)ctx;
    if (bk_missed || !Pmr171Bk_BusFree())
    {
        Pmr171Bk_Miss();
        return;
    }
    UiLcdHy28_Pmr171_SpiIdle();
    UiLcdHy28_Pmr171_SpiForBk4819();
    GPIO_ResetBits(PMR171_FULL_BK4819_SEL_PORT, PMR171_FULL_BK4819_SEL_PIN);
    if (HAL_SPI_Transmit(&hspi2, (uint8_t *)frame, 3, 6) != HAL_OK)
    {
        Pmr171Bk_Miss();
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
    Pmr171Bk_Count();
}

int Pmr171Bk_WriteKeyed(uint8_t reg, uint16_t value, int keyed)
{
    bk_missed = 0;
    const bk4819_status_t r = bk4819_write_keyed(&pmr171_bk, reg, value, keyed);
    return r != BK4819_OK || bk_missed;
}

void Pmr171Bk_Init(void)
{
    pmr171_rx_after_lo = Pmr171Bk_RxChange;
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the SPI NOR flash on SPI2 (see pmr171_nor_glue.h).
 * Read only: Pmr171Nor_Xfer is the one place PG3 goes low, and it refuses any command
 * outside norflash_guard (03, 05, 9F, 5A) before the select. tools/check-pmr171-nor.sh
 * checks the image for the list, the gate and the absence of any writer.
 * SPI2 is shared as the BK4819 glue shares it: never from an interrupt, never during a
 * panel transfer, at the BK4819's 8 MHz, mode 0.
 */
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "pmr171_nor_glue.h"
#include "norflash.h"
#include <string.h>

extern SPI_HandleTypeDef hspi2;
void UiLcdHy28_Pmr171_SpiIdle(void);
void UiLcdHy28_Pmr171_SpiForBk4819(void);
void UiLcdHy28_Pmr171_PanelRelease(void);

volatile pmr171_nor_t pmr171_nor;
static norflash_info_t nor_info;

#define NOR_PROBE_TRIES 50u

static int Pmr171Nor_Fail(int code)
{
    volatile pmr171_nor_t *n = &pmr171_nor;
    n->fail = code;
    n->fails++;
    n->spi_state = hspi2.State;
    n->spi_err = hspi2.ErrorCode;
    n->spi_cfg1 = SPI2->CFG1;
    n->spi_cfg2 = SPI2->CFG2;
    n->spi_sr = SPI2->SR;
    n->pins = (GPIOG->MODER >> 6 & 3u) | (GPIOI->MODER >> 4 & 3u) << 2 | (GPIOI->AFR[0] >> 8 & 0xFu) << 4
              | ((PMR171_FULL_LCD_CS_PORT->IDR & PMR171_FULL_LCD_CS_PIN) != 0) << 8
              | ((PMR171_FULL_FLASH_SEL_PORT->IDR & PMR171_FULL_FLASH_SEL_PIN) != 0) << 9
              | (__get_IPSR() & 0x1FFu) << 16;
    return code;
}

/* nor-flash-2: the display leaves PD7 low after a pixel write until its next command
 * (UiLcdHy28_CloseBulkWrite does nothing for SPI; upstream's touch-panel read closed it each
 * pass, which the PMR-171 has no use for), so the check alone failed on every probe. The
 * open write is closed first, as that touch-panel read did, then the select is checked. */
static int Pmr171Nor_BusCheck(void)
{
    if (__get_IPSR() != 0)
    {
        return PMR171_NOR_F_IRQ;
    }
    if (hspi2.State != HAL_SPI_STATE_READY)
    {
        return PMR171_NOR_F_STATE;
    }
    UiLcdHy28_Pmr171_PanelRelease();
    if ((PMR171_FULL_LCD_CS_PORT->IDR & PMR171_FULL_LCD_CS_PIN) == 0)
    {
        return PMR171_NOR_F_PANEL;
    }
    return 0;
}

int __attribute__((noinline)) Pmr171Nor_Xfer(void *ctx, const uint8_t *tx, unsigned ntx, uint8_t *rx, unsigned nrx)
{
    (void)ctx;
    if (ntx == 0 || !norflash_cmd_ok(tx[0]))
    {
        return -1;
    }
    int rc = Pmr171Nor_BusCheck();
    if (rc != 0)
    {
        return Pmr171Nor_Fail(rc);
    }
    UiLcdHy28_Pmr171_SpiIdle();
    UiLcdHy28_Pmr171_SpiForBk4819();
    GPIO_ResetBits(PMR171_FULL_FLASH_SEL_PORT, PMR171_FULL_FLASH_SEL_PIN);
    if (HAL_SPI_Transmit(&hspi2, (uint8_t *)tx, ntx, 2) != HAL_OK)
    {
        rc = PMR171_NOR_F_TX;
    }
    else if (nrx)
    {
        memset(rx, 0xFF, nrx);   /* clocked out during the data phase, which the chip ignores */
        if (HAL_SPI_TransmitReceive(&hspi2, rx, rx, nrx, 5) != HAL_OK)
        {
            rc = PMR171_NOR_F_TXRX;
        }
    }
    GPIO_SetBits(PMR171_FULL_FLASH_SEL_PORT, PMR171_FULL_FLASH_SEL_PIN);
    return rc ? Pmr171Nor_Fail(rc) : 0;
}

static const norflash_bus_t nor_bus = { Pmr171Nor_Xfer, NULL };

void Pmr171Nor_Poll(void)
{
    volatile pmr171_nor_t *n = &pmr171_nor;
    if (n->magic != PMR171_NOR_MAGIC)
    {
        if (n->probes >= NOR_PROBE_TRIES)
        {
            return;
        }
        n->probes++;
        int rc = norflash_probe(&nor_bus, &nor_info);
        n->probe_rc = rc;
        if (rc == NORFLASH_E_BUS && n->probes < NOR_PROBE_TRIES)
        {
            return;   /* the bus was busy: again at the next pass */
        }
        for (unsigned i = 0; i < 3; i++)
        {
            n->jedec[i] = nor_info.jedec[i];
        }
        n->size_from = nor_info.size_from;
        n->sfdp_bytes = nor_info.sfdp_bytes;
        n->jedec_bytes = nor_info.jedec_bytes;
        n->size = nor_info.size;
        n->done_seq = n->req_seq;   /* a request left from before the probe is not served */
        n->magic = PMR171_NOR_MAGIC;
        return;
    }
    uint32_t seq = n->req_seq;
    if (seq == n->done_seq)
    {
        return;
    }
    uint32_t addr = n->req_addr;
    uint32_t len = addr < nor_info.size ? nor_info.size - addr : 0;
    if (len > PMR171_NOR_BUF)
    {
        len = PMR171_NOR_BUF;
    }
    int rc = len ? norflash_read(&nor_bus, &nor_info, addr, (uint8_t *)n->buf, len) : NORFLASH_E_RANGE;
    n->read_rc = rc;
    n->done_len = rc == NORFLASH_OK ? len : 0;
    __DMB();
    n->done_seq = seq;
}

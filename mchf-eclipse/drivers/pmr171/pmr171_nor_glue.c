/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the SPI NOR flash on SPI2 (see pmr171_nor_glue.h).
 * Read only: Pmr171Nor_Xfer is the one place PG3 goes low, and it refuses any command
 * outside norflash_guard (03, 05, 9F, 5A, AB, 90) before the select. tools/check-pmr171-nor.sh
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

/* nor-flash-3: the divider for the snapshot's frames (the SPI_CFG1_MBR field), -1: the
 * BK4819's rate, as every other transfer runs at */
static int nor_mbr = -1;
static uint8_t nor_frame[8u + NORFLASH_CHUNK];

static void Pmr171Nor_Cfg1(uint32_t cfg1)
{
    if (SPI2->CFG1 != cfg1)
    {
        SPI2->CR1 &= ~SPI_CR1_SPE;   /* CFG1 is written with SPE off; the HAL's transfers end so */
        SPI2->CFG1 = cfg1;
        hspi2.Init.BaudRatePrescaler = cfg1 & SPI_CFG1_MBR;
    }
}

/* One frame, full duplex as the stock's one-byte exchange (0x0806e108: each byte through
 * HAL_SPI_TransmitReceive): the command bytes, then nrx bytes of FF while the chip answers.
 * ctx, when not NULL, takes the ntx bytes clocked in during the command. As the stock's
 * select (0x0806df48), the BK4819's (PB13) and the fourth device's (PD6) selects go high
 * before PG3 goes low; the display's PD7 is checked high, never forced (a band being
 * drawn keeps it low and the transfer waits for the next pass). */
int __attribute__((noinline)) Pmr171Nor_Xfer(void *ctx, const uint8_t *tx, unsigned ntx, uint8_t *rx, unsigned nrx)
{
    if (ntx == 0 || !norflash_cmd_ok(tx[0]) || ntx > 8u || nrx > NORFLASH_CHUNK)
    {
        return -1;
    }
    int rc = Pmr171Nor_BusCheck();
    if (rc != 0)
    {
        return Pmr171Nor_Fail(rc);
    }
    UiLcdHy28_Pmr171_SpiIdle();
    if (nor_mbr < 0)
    {
        UiLcdHy28_Pmr171_SpiForBk4819();
    }
    else
    {
        Pmr171Nor_Cfg1((SPI2->CFG1 & ~SPI_CFG1_MBR) | ((uint32_t)nor_mbr << SPI_CFG1_MBR_Pos & SPI_CFG1_MBR));
    }
    memcpy(nor_frame, tx, ntx);
    memset(nor_frame + ntx, 0xFF, nrx);
    GPIO_SetBits(PMR171_FULL_BK4819_SEL_PORT, PMR171_FULL_BK4819_SEL_PIN);
    GPIO_SetBits(PMR171_FULL_SPI2_DEV4_SEL_PORT, PMR171_FULL_SPI2_DEV4_SEL_PIN);
    GPIO_ResetBits(PMR171_FULL_FLASH_SEL_PORT, PMR171_FULL_FLASH_SEL_PIN);
    if (HAL_SPI_TransmitReceive(&hspi2, nor_frame, nor_frame, (uint16_t)(ntx + nrx), 10) != HAL_OK)
    {
        rc = PMR171_NOR_F_TXRX;
    }
    GPIO_SetBits(PMR171_FULL_FLASH_SEL_PORT, PMR171_FULL_FLASH_SEL_PIN);
    if (rc != 0)
    {
        return Pmr171Nor_Fail(rc);
    }
    if (ctx != NULL)
    {
        memcpy(ctx, nor_frame, ntx);
    }
    if (nrx)
    {
        memcpy(rx, nor_frame + ntx, nrx);
    }
    return 0;
}

static uint16_t Pmr171Nor_Pin(const GPIO_TypeDef *p, unsigned n)
{
    return (uint16_t)((p->MODER >> (2u * n) & 3u) | (p->PUPDR >> (2u * n) & 3u) << 2
                      | (p->AFR[n >> 3] >> (4u * (n & 7u)) & 0xFu) << 4 | (p->IDR >> n & 1u) << 8);
}

#define NOR_MBR_STOCK 1u   /* kernel clock / 4: the stock's SPI2 divider (board-io) */
#define NOR_MBR_SLOW  7u   /* / 256, the slowest */

/* nor-flash-3: the raw replies to every allowed read command at two rates, with SPI2's
 * registers and the bus pins, at every probe attempt (pmr171_nor_t from 4176) */
static void Pmr171Nor_Snapshot(void)
{
    static const struct { uint8_t cmd, ntx, nrx; } q[5] = {
        { NORFLASH_CMD_RDID, 1, 3 }, { NORFLASH_CMD_RES, 4, 1 }, { NORFLASH_CMD_REMS, 4, 2 },
        { NORFLASH_CMD_RDSR1, 1, 1 }, { NORFLASH_CMD_READ, 4, 8 } };
    static GPIO_TypeDef *const pp[8] = { GPIOG, GPIOI, GPIOI, GPIOI, GPIOD, GPIOB, GPIOD, GPIOG };
    static const uint8_t pn[8] = { 3, 1, 2, 3, 7, 13, 6, 7 };
    volatile pmr171_nor_t *n = &pmr171_nor;
    const uint32_t cfg1 = SPI2->CFG1;
    n->snap_cfg1 = cfg1;
    n->snap_cfg2 = SPI2->CFG2;
    n->snap_sr = SPI2->SR;
    for (unsigned i = 0; i < 8u; i++)
    {
        n->snap_pins[i] = Pmr171Nor_Pin(pp[i], pn[i]);
    }
    for (unsigned r = 0; r < 2u; r++)
    {
        uint8_t out[sizeof n->snap_rx[0]];
        unsigned o = 0;
        int rc = 0;
        memset(out, 0, sizeof out);
        nor_mbr = r == 0 ? (int)NOR_MBR_STOCK : (int)NOR_MBR_SLOW;
        for (unsigned k = 0; k < 5u && rc == 0; k++)
        {
            const uint8_t tx[4] = { q[k].cmd, 0, 0, 0 };
            rc = Pmr171Nor_Xfer(out + o, tx, q[k].ntx, out + o + q[k].ntx, q[k].nrx);
            o += q[k].ntx + q[k].nrx;
            if (q[k].cmd == NORFLASH_CMD_RES)
            {
                HAL_Delay(1);   /* tRES1: the chip back from deep power-down */
            }
        }
        for (unsigned i = 0; i < sizeof out; i++)
        {
            n->snap_rx[r][i] = out[i];
        }
        n->snap_rc[r] = rc;
    }
    nor_mbr = -1;
    Pmr171Nor_Cfg1(cfg1);   /* SPI2 as found: a build without the panel DMA sets no divider */
    n->snap_seq++;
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
        Pmr171Nor_Snapshot();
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

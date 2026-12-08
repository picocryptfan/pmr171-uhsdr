/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the SPI NOR flash on SPI2, select PG3, read only (firmware/norflash). */
#ifndef PMR171_NOR_GLUE_H
#define PMR171_NOR_GLUE_H

#include <stdint.h>

#define PMR171_NOR_MAGIC 0x314F524Eu   /* 'NOR1': the probe has run */
#define PMR171_NOR_BUF   4096u

/* Read over SWD by tools/swd/run.py nor-read; the field offsets are fixed (NOR_* there). */
typedef struct {
    uint32_t magic;        /* 0 */
    int32_t probe_rc;      /* 4: NORFLASH_OK or NORFLASH_E_* */
    uint8_t jedec[3];      /* 8: maker, type, capacity code */
    uint8_t size_from;     /* 11: NORFLASH_SIZE_* */
    uint32_t sfdp_bytes;   /* 12 */
    uint32_t jedec_bytes;  /* 16 */
    uint32_t size;         /* 20: the size reads are bound by */
    uint32_t req_addr;     /* 24: the runner's request: chip address of a chunk */
    uint32_t req_seq;      /* 28: the runner raises it to ask for the chunk */
    uint32_t done_seq;     /* 32: set to req_seq once buf holds the chunk */
    int32_t read_rc;       /* 36 */
    uint32_t done_len;     /* 40: bytes in buf */
    uint32_t probes;       /* 44: probe attempts (a busy bus retries) */
    uint8_t buf[PMR171_NOR_BUF];   /* 48 */
    /* 4144 (nor-flash-2): the last failed transfer, as it found SPI2, so one read tells the
     * paths apart. fail: PMR171_NOR_F_*; pins: PG3 mode (bits 0-1), PI2 mode (2-3), PI2's
     * alternate function (4-7), PD7 level (8), PG3 level (9), IPSR (16-24). */
    int32_t fail;          /* 4144 */
    uint32_t fails;        /* 4148: failed transfers */
    uint32_t spi_state;    /* 4152: hspi2.State */
    uint32_t spi_err;      /* 4156: hspi2.ErrorCode */
    uint32_t spi_cfg1;     /* 4160 */
    uint32_t spi_cfg2;     /* 4164 */
    uint32_t pins;         /* 4168 */
    uint32_t spi_sr;       /* 4172 */
    /* 4176 (nor-flash-3): taken at every probe attempt, before the probe's own 9F, so the
     * raw replies show with or without a failure. Each rate's frames, full duplex, the bytes
     * clocked in while each byte went out (command bytes included): 9F +3, AB 00 00 00 +1,
     * 90 00 00 00 +2, 05 +1, 03 00 00 00 +8 (29 bytes, then 0). Rate 0: SPI2 kernel clock / 4,
     * the stock's divider; rate 1: / 256. pins: PG3, PI1, PI2, PI3, PD7, PB13, PD6, PG7, each
     * mode (bits 0-1), pull (2-3), alternate function (4-7), input level (8). */
    uint32_t snap_seq;     /* 4176: snapshots taken */
    int32_t snap_rc[2];    /* 4180: 0 or the PMR171_NOR_F_* that stopped that rate's frames */
    uint32_t snap_cfg1;    /* 4188: SPI2 CFG1, CFG2 and SR before the frames */
    uint32_t snap_cfg2;    /* 4192 */
    uint32_t snap_sr;      /* 4196 */
    uint16_t snap_pins[8]; /* 4200 */
    uint8_t snap_rx[2][32];/* 4216 */
} pmr171_nor_t;

/* Pmr171Nor_Xfer's failures, each its own code (norflash_cmd reports any of them as
 * NORFLASH_E_BUS, so the code is kept in pmr171_nor.fail) */
#define PMR171_NOR_F_IRQ      (-21)   /* called from an interrupt */
#define PMR171_NOR_F_STATE    (-22)   /* hspi2.State not READY */
#define PMR171_NOR_F_PANEL    (-23)   /* the display's select PD7 still low */
#define PMR171_NOR_F_TX       (-24)   /* HAL_SPI_Transmit failed (the command) */
#define PMR171_NOR_F_TXRX     (-25)   /* HAL_SPI_TransmitReceive failed (the reply) */

extern volatile pmr171_nor_t pmr171_nor;

void Pmr171Nor_Poll(void);   /* main loop only: the probe at the first passes, then a requested chunk */

#endif

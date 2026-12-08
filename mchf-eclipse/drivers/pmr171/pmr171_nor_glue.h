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
} pmr171_nor_t;

extern volatile pmr171_nor_t pmr171_nor;

void Pmr171Nor_Poll(void);   /* main loop only: the probe at the first passes, then a requested chunk */

#endif

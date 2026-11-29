/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the channel store in flash sectors 12-13 behind channel_manager.
 *
 * Records are the 116 stock bytes, kept as they are (firmware/chanstore).
 * Writes run in the main loop. A save appends 4 flash words (bank 2: code
 * fetched from bank 2, sectors 8-9, waits meanwhile, a few hundred us at most).
 * An erase (a 128 KB sector, seconds) runs only when no TX is on: at boot, at
 * power-off, or in RX when a save can't wait for it; a save that meets TX
 * waits here and is written once TX ends or at power-off.
 */
#include "uhsdr_board.h"     /* first: UHSDR's own bool, as every other unit sees ts */
#include "uhsdr_flash.h"
#include "pmr171_chan_glue.h"
#include "channel_manager.h"
#include "chanstore.h"
#include "chanimport.h"
#include "calib.h"
#include <string.h>

_Static_assert(sizeof(chan_record_t) == 116, "the stock record is the store's record");

#define CHAN_FLASH_BASE 0x08000000u
#define CHAN_WAIT       8u          /* saves that can wait for an erase */

static struct chanstore cs;
static bool cs_open;
static struct { uint16_t idx; chan_record_t rec; } waiting[CHAN_WAIT];
static uint8_t n_waiting;

static const uint8_t *g_map(void *c, unsigned sec)
{
    (void)c;
    return (const uint8_t *)(CHAN_FLASH_BASE + sec * CHANSTORE_SECTOR_SIZE);
}

static int g_prog(void *c, unsigned sec, uint32_t off, const uint8_t w[CHANSTORE_FW])
{
    (void)c;
    uint32_t words[CHANSTORE_FW / 4];
    memcpy(words, w, sizeof words);
    return Pmr171Flash_ChanProgram(CHAN_FLASH_BASE + sec * CHANSTORE_SECTOR_SIZE + off, words);
}

static int g_erase(void *c, unsigned sec)
{
    (void)c;
    return Pmr171Flash_ChanErase(sec);
}

static const struct chanstore_flash flash_ops = { NULL, g_map, g_prog, g_erase };

static bool may_erase(void)
{
    return ts.txrx_mode != TRX_MODE_TX;
}

static bool import_stock(void)
{
    const uint8_t *blk = (const uint8_t *)CALIB_STORE_ADDR;     /* sector 14: read only */
    if (!chanimport_valid(blk, CALIB_STORE_SIZE))
        return false;
    struct chanimport im = { blk, CALIB_STORE_SIZE };
    return chanstore_rebuild(&cs, chanimport_src, &im, true) == CHS_OK;
}

void Pmr171Chan_Init(void)
{
    if (cs_open)
        return;
    cs_open = chanstore_open(&cs, &flash_ops, CHANSTORE_SECTOR_A, CHANSTORE_SECTOR_B,
                             CHANSTORE_MODEL_PMR171) == CHS_OK;
    if (!cs_open)
        return;
    if (chanstore_blank(&cs))
        (void)import_stock();
    (void)chanstore_service(&cs, may_erase());   /* boot: an erase left from the last session */
}

int Pmr171Chan_ImportStock(void)
{
    if (!cs_open || !may_erase())
        return 0;
    n_waiting = 0;
    return import_stock() ? 1 : 0;
}

static void c_load(uint16_t idx, chan_record_t *r)
{
    for (int i = n_waiting - 1; i >= 0; i--)
        if (waiting[i].idx == idx) {
            *r = waiting[i].rec;
            return;
        }
    const uint8_t *p = cs_open ? chanstore_get(&cs, idx) : NULL;
    if (p)
        memcpy(r, p, sizeof *r);
}

static void wait_save(uint16_t idx, const chan_record_t *r)
{
    for (uint8_t i = 0; i < n_waiting; i++)
        if (waiting[i].idx == idx) {
            waiting[i].rec = *r;
            return;
        }
    if (n_waiting < CHAN_WAIT) {
        waiting[n_waiting].idx = idx;
        waiting[n_waiting].rec = *r;
        n_waiting++;
    }                                    /* else dropped: 8 saves during one TX */
}

static void c_store(uint16_t idx, const chan_record_t *r)
{
    if (!cs_open)
        return;
    if (n_waiting || chanstore_put(&cs, idx, (const uint8_t *)r, may_erase()) == CHS_BUSY)
        wait_save(idx, r);
}

static void flush(bool erase_ok)
{
    while (n_waiting) {
        if (chanstore_put(&cs, waiting[0].idx, (const uint8_t *)&waiting[0].rec, erase_ok) == CHS_BUSY)
            return;
        memmove(&waiting[0], &waiting[1], (size_t)(n_waiting - 1) * sizeof waiting[0]);
        n_waiting--;
    }
}

void Pmr171Chan_Poll(void)
{
    if (cs_open && n_waiting && may_erase())
        flush(true);
}

void Pmr171Chan_PowerOff(void)
{
    if (!cs_open)
        return;
    flush(true);
    (void)chanstore_service(&cs, true);
}

static const struct chan_backend backend = { c_load, c_store, NULL };

const struct chan_backend *Pmr171Chan_Backend(void)
{
    return &backend;
}

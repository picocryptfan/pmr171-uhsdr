/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the channel store in flash sectors 12-13 behind channel_manager.
 *
 * Records are the 116 stock bytes, kept as they are (firmware/chanstore).
 * Writes run in the main loop. A save appends 4 flash words. Nothing is linked
 * in bank 2, so a program or erase there holds up the main loop, not code
 * fetches; interrupts run on from bank 1. A copy, like an erase, never runs in TX.
 * A refused save is reported (CHAN_NOT_STORED, a note on the screen), never lost
 * without a word. Every word read at open is probed first (Pmr171Flash_ChanReadable).
 * An erase (a 128 KB sector, seconds) runs only when no TX is on: at boot, at
 * power-off, or in RX when a save can't wait for it; a save that meets TX
 * waits here and is written once TX ends or at power-off.
 * parity-fix-2: in RX the old sector's erase starts in the background as soon
 * as a copy leaves it waiting (Pmr171Chan_Poll), and the main loop carries on.
 * While it runs, saves wait here, the settings save and a key-up wait (bank 2
 * is busy, and a read there waits for the erase), and the next copy finds the
 * sector blank, so no save erases in the main loop.
 */
#include "uhsdr_board.h"     /* first: UHSDR's own bool, as every other unit sees ts */
#include "uhsdr_flash.h"
#include "pmr171_chan_glue.h"
#include "channel_manager.h"
#include "chanstore.h"
#include "chanimport.h"
#include "calib.h"
#include "cat_proto.h"
#include "pmr171_tune_glue.h"
#include "pmr171_fault.h"
#include <string.h>

_Static_assert(sizeof(chan_record_t) == 116, "the stock record is the store's record");

#define CHAN_FLASH_BASE 0x08000000u
#define CHAN_WAIT       8u          /* saves that can wait for an erase */

_Static_assert(CHAN_EXT_SIZE == CHANSTORE_EXT_SIZE, "channel_manager's ext is the store's");

static struct chanstore cs;
static bool cs_open;
static bool cs_closed;            /* three faults in a row at boot: not opened */
static const char *note;           /* for the screen, once */
static uint16_t import_skipped;    /* records out of range at the last import */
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

static int g_readable(void *c, unsigned sec, uint32_t off)
{
    (void)c;
    return Pmr171Flash_ChanReadable(CHAN_FLASH_BASE + sec * CHANSTORE_SECTOR_SIZE + off);
}

static const struct chanstore_flash flash_ops = { NULL, g_map, g_prog, g_erase, g_readable };

static int refused(void)
{
    note = "CH NOT SAVED";
    return -1;
}

static int8_t bg_erasing = -1;     /* parity-fix-2: which of cs's two sectors erases in the background */

static bool may_erase(void)
{
    return ts.txrx_mode != TRX_MODE_TX && bg_erasing < 0;
}

int Pmr171Chan_EraseBusy(void)
{
    return bg_erasing >= 0;
}

/* sector 14, read only: every flash word probed before calib_parse reads it, so a
 * stock save cut by a power loss (a double ECC word) means no block, not a fault */
static bool import_ready(void)
{
    return Pmr171Flash_Readable(CALIB_STORE_ADDR, CALIB_STORE_SIZE)
        && chanimport_valid((const uint8_t *)CALIB_STORE_ADDR, CALIB_STORE_SIZE);
}

static bool import_stock(void)
{
    const uint8_t *blk = (const uint8_t *)CALIB_STORE_ADDR;
    if (!import_ready())
        return false;
    const rfp_tune_limits_t t = Pmr171Tune_Limits();
    struct chanimport im = { blk, CALIB_STORE_SIZE, t.lo_hz, t.hi_hz, CAT_M_DMR, 0 };
    const bool ok = chanstore_rebuild(&cs, chanimport_src, &im, true) == CHS_OK;
    import_skipped = im.skipped;
    return ok;
}

void Pmr171Chan_Init(void)
{
    if (cs_open || cs_closed)
        return;
    if (Pmr171Fault_BootFaults() >= PMR171_FAULTS_CLOSE) {
        cs_closed = true;                        /* the store may be what faults: left shut this boot */
        note = "CH STORE CLOSED";
        return;
    }
    cs_open = chanstore_open(&cs, &flash_ops, CHANSTORE_SECTOR_A, CHANSTORE_SECTOR_B,
                             CHANSTORE_MODEL_PMR171) == CHS_OK;
    if (!cs_open)
        return;
    if (chanstore_readonly(&cs))
        note = "CH STORE READ ONLY";             /* another layout: kept, saves refused */
    if (chanstore_import_ok(&cs))                /* only when neither sector holds our magic */
        (void)import_stock();
    (void)chanstore_service(&cs, may_erase());   /* boot: an erase left from the last session */
}

int Pmr171Chan_ImportStock(void)
{
    if (!cs_open || !may_erase() || !import_ready())
        return 0;                                /* no import: the waiting saves stay */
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

static int wait_save(uint16_t idx, const chan_record_t *r)
{
    for (uint8_t i = 0; i < n_waiting; i++)
        if (waiting[i].idx == idx) {
            waiting[i].rec = *r;
            return 0;
        }
    if (n_waiting >= CHAN_WAIT)
        return refused();                /* a ninth waiting save: refused, not dropped */
    waiting[n_waiting].idx = idx;
    waiting[n_waiting].rec = *r;
    n_waiting++;
    return 0;
}

static int c_store(uint16_t idx, const chan_record_t *r)
{
    if (!cs_open)
        return refused();
    if (n_waiting || bg_erasing >= 0)
        return wait_save(idx, r);
    const int e = chanstore_put(&cs, idx, (const uint8_t *)r, false);   /* a copy's erase: in the background */
    if (e == CHS_BUSY)
        return wait_save(idx, r);
    return e == CHS_OK ? 0 : refused();
}

static bool c_load_ext(uint16_t idx, uint8_t ext[CHAN_EXT_SIZE])
{
    const uint8_t *p = cs_open ? chanstore_get_ext(&cs, idx) : NULL;
    if (p)
        memcpy(ext, p, CHAN_EXT_SIZE);
    return p != NULL;
}

/* Not queued: in TX a copy can't run, so a save that needs one is refused. */
static int c_store_ext(uint16_t idx, const uint8_t ext[CHAN_EXT_SIZE])
{
    if (!cs_open || bg_erasing >= 0)
        return refused();
    return chanstore_put_ext(&cs, idx, ext, may_erase()) == CHS_OK ? 0 : refused();
}

static void flush(bool erase_ok)
{
    while (n_waiting) {
        const int e = chanstore_put(&cs, waiting[0].idx, (const uint8_t *)&waiting[0].rec, erase_ok);
        if (e == CHS_BUSY)
            return;
        if (e != CHS_OK)
            (void)refused();             /* answered as queued, then refused: the note says so */
        memmove(&waiting[0], &waiting[1], (size_t)(n_waiting - 1) * sizeof waiting[0]);
        n_waiting--;
    }
}

void Pmr171Chan_Poll(void)
{
    static bool boot_ok;
    if (!boot_ok && HAL_GetTick() > 15000u) {   /* 15 s in the main loop: the boot got through */
        boot_ok = true;
        Pmr171Fault_BootDone();
    }
    if (bg_erasing >= 0) {
        if (Pmr171Flash_ChanErasePoll() == 1)
            return;                      /* still erasing: saves wait */
        bg_erasing = -1;
        (void)chanstore_service(&cs, true);   /* erased: reads blank, marked clean; failed: erased here */
    }
    if (!cs_open || cs.readonly || ts.txrx_mode == TRX_MODE_TX || ts.powering_down)
        return;
    for (int i = 0; i < 2; i++)
        if (cs.dirty[i] && i != cs.active && Pmr171Flash_ChanEraseStart(cs.sector[i]) == 0) {
            bg_erasing = (int8_t)i;
            return;                      /* the waiting saves once it ends */
        }
    if (n_waiting)
        flush(true);                     /* no sector waits for an erase: a copy, if one is due, erases nothing */
}

/* review-pf2: no TX while a channel sector erases in bank 2. The main loop reads sectors 8-9
 * (fonts, menus, ConfigEntryInfo) nearly every pass, and such a read waits for the erase, so
 * in TX the protections (Pmr171TxProtect_Tick, main loop) would wait too. The erase ends here
 * first, as the old inline erase did. 1: none running now; 0: still running after 6 s. */
int Pmr171Chan_EraseFinish(void)
{
    const uint32_t t0 = HAL_GetTick();
    while (bg_erasing >= 0 && Pmr171Flash_ChanErasePoll() == 1)
        if (HAL_GetTick() - t0 >= 6000u)
            return 0;
    if (bg_erasing >= 0) {
        bg_erasing = -1;
        (void)chanstore_service(&cs, may_erase());   /* as Pmr171Chan_Poll: blank marked clean, a failure erased here in RX */
    }
    return 1;
}

void Pmr171Chan_PowerOff(void)
{
    if (!cs_open)
        return;
    const uint32_t t0 = HAL_GetTick();
    while (bg_erasing >= 0 && Pmr171Flash_ChanErasePoll() == 1 && HAL_GetTick() - t0 < 6000u)
        ;                                /* parity-fix-2: a background erase ends first (seconds at most) */
    bg_erasing = -1;
    flush(true);
    (void)chanstore_service(&cs, true);
}

uint16_t Pmr171Chan_ImportSkipped(void)
{
    return import_skipped;
}

const char *Pmr171Chan_Note(void)
{
    const char *n = note;
    note = NULL;
    return n;
}

static const struct chan_backend backend = { c_load, c_store, NULL, c_load_ext, c_store_ext };

const struct chan_backend *Pmr171Chan_Backend(void)
{
    return &backend;
}

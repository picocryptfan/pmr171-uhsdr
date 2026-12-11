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
 */
#include "uhsdr_board.h"     /* first: UHSDR's own bool, as every other unit sees ts */
#include "uhsdr_flash.h"
#include "pmr171_chan_glue.h"
#include "channel_manager.h"
#include "chanstore.h"
#include "chs2.h"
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

static struct chs2 cs;          /* store-v2: channels, settings and keys in one store */
static bool cs_open;
static bool cs_closed;            /* three faults in a row at boot: not opened */
static bool first_start;          /* no store of ours at this boot: the channel sets go in */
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

static bool may_erase(void)
{
    return ts.txrx_mode != TRX_MODE_TX;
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
    const bool ok = chs2_rebuild(&cs, chanimport_src, &im, true) == CHS_OK;
    import_skipped = im.skipped;
    return ok;
}

/* store-v2: the migration's sources, read only (uhsdr_flash.c, sectors 10-11) */
static bool v1_setting(void *c, uint16_t id, uint16_t *v) { (void)c; return Pmr171Flash_V1Setting(id, v) == 1; }
static int v1_key(void *c, uint8_t slot, uint8_t rec[48]) { (void)c; return Pmr171Flash_V1Key(slot, rec); }
static struct chanimport mig_im;
static struct chs2_v1 mig_src = { NULL, v1_setting, v1_key, NULL, &mig_im };

/* store-v2-fix-3 2: the fault path's store mark over every use of the store, not only its open
 * (Flash_Init's settings, the keys, the channel loads, Poll's flush): a fault in one before the
 * boot gets through (15 s) counts toward closing it. A use inside another marks once. */
static uint8_t store_depth;
static void store_in(void) { if (store_depth++ == 0u) Pmr171Fault_StoreBegin(); }
static void store_out(void) { if (store_depth != 0u && --store_depth == 0u) Pmr171Fault_StoreEnd(); }

static void chan_open(void)
{
    cs_open = chs2_open(&cs, &flash_ops, CHANSTORE_SECTOR_A, CHANSTORE_SECTOR_B,
                             CHANSTORE_MODEL_PMR171) == CHS_OK;
    if (!cs_open)
        return;
    if (chs2_readonly(&cs))                      /* another layout: kept, saves refused; with no CHS2 copy */
        note = chs2_in_use(&cs) ? "CH STORE READ ONLY" : "STORE READ ONLY, TX OFF";   /* no settings: TX off */
    if (chs2_needs_migration(&cs)) {             /* once: the settings page, its keys and CHS1 (or the stock's channels) move in */
        first_start = chs2_import_ok(&cs);        /* only when neither sector holds our magic */
        if (first_start && import_ready()) {
            const rfp_tune_limits_t t = Pmr171Tune_Limits();
            mig_im = (struct chanimport){ (const uint8_t *)CALIB_STORE_ADDR, CALIB_STORE_SIZE, t.lo_hz, t.hi_hz, CAT_M_DMR, 0 };
            mig_src.chan = chanimport_src;
        }
        if (chs2_migrate(&cs, &mig_src, true) != CHS_OK)
            note = "STORE NOT MOVED, TX OFF: RESTART";   /* the old stores stay whole: the next boot tries again */
        import_skipped = mig_im.skipped;
    }
    (void)chs2_service(&cs, may_erase());   /* boot: an erase left from the last session */
}
void Pmr171Chan_Init(void)
{
    if (cs_open || cs_closed)
        return;
    /* store-v2-fix 1: shut only when faults hit inside the store's own boot code three boots in a
     * row; the settings then load as defaults, so the TX policy keeps TX off (config store ERROR) */
    if (Pmr171Fault_StoreFaults() >= PMR171_FAULTS_CLOSE) {
        cs_closed = true;
        note = "STORE CLOSED, TX OFF";
        return;
    }
    store_in();
    chan_open();
    store_out();
}

int Pmr171Chan_Closed(void)
{
    return cs_closed ? 1 : 0;
}

/* store-v2-fix-3 5: the way out of a closed store, the user's choice after a confirm. Only sectors
 * 12 and 13 are erased; the store's fault count is cleared, so the restart the caller makes opens
 * the store and migrates the settings and keys from 10-11 (only read) and the stock channels
 * again. 0: not closed, in TX, or an erase failed (the store stays closed). */
int Pmr171Chan_ResetStore(void)
{
    if (!cs_closed || !may_erase())
        return 0;
    if (Pmr171Flash_ChanErase(CHANSTORE_SECTOR_A) != 0 || Pmr171Flash_ChanErase(CHANSTORE_SECTOR_B) != 0)
        return 0;
    Pmr171Fault_StoreClear();
    return 1;
}

void Pmr171Chan_Restart(void)
{
    NVIC_SystemReset();
}

int Pmr171Chan_ImportStock(void)
{
    if (!cs_open || !may_erase() || !import_ready())
        return 0;                                /* no import: the waiting saves stay */
    n_waiting = 0;
    store_in();
    const bool ok = import_stock();
    store_out();
    return ok ? 1 : 0;
}

static void c_load(uint16_t idx, chan_record_t *r)
{
    for (int i = n_waiting - 1; i >= 0; i--)
        if (waiting[i].idx == idx) {
            *r = waiting[i].rec;
            return;
        }
    const uint8_t *p = cs_open ? chs2_get(&cs, idx) : NULL;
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
    if (n_waiting)
        return wait_save(idx, r);
    const int e = chs2_put(&cs, idx, (const uint8_t *)r, may_erase());
    if (e == CHS_BUSY)
        return wait_save(idx, r);
    return e == CHS_OK ? 0 : refused();
}

static bool c_load_ext(uint16_t idx, uint8_t ext[CHAN_EXT_SIZE])
{
    return cs_open && chs2_get_ext(&cs, idx, ext);   /* copied out (an inline ext is not 16 bytes in flash) */
}

/* Not queued: in TX a copy can't run, so a save that needs one is refused. */
static int c_store_ext(uint16_t idx, const uint8_t ext[CHAN_EXT_SIZE])
{
    if (!cs_open)
        return refused();
    return chs2_put_ext(&cs, idx, ext, may_erase()) == CHS_OK ? 0 : refused();
}

static void flush(bool erase_ok)
{
    while (n_waiting) {
        const int e = chs2_put(&cs, waiting[0].idx, (const uint8_t *)&waiting[0].rec, erase_ok);
        if (e == CHS_BUSY)
            return;
        if (e != CHS_OK)
            (void)refused();             /* answered as queued, then refused: the note says so */
        memmove(&waiting[0], &waiting[1], (size_t)(n_waiting - 1) * sizeof waiting[0]);
        n_waiting--;
    }
}

/* pf2-fix, for SWD: the sector (12 or 13) whose erase failed CHANSTORE_ERASE_TRIES (3) times in a
 * row and is no longer tried until the next boot; 0 none. Saves that need it are refused. */
volatile uint32_t pmr171_chan_erase_stuck __attribute__((used));

void Pmr171Chan_Poll(void)
{
    static bool boot_ok;
    if (!boot_ok && HAL_GetTick() > 15000u) {   /* 15 s in the main loop: the boot got through */
        boot_ok = true;
        Pmr171Fault_BootDone();
    }
    store_in();
    if (cs_open && n_waiting && may_erase())
        flush(true);
    if (cs_open)
        pmr171_chan_erase_stuck = chs2_erase_stuck(&cs);
    store_out();
}

void Pmr171Chan_PowerOff(void)
{
    if (!cs_open)
        return;
    store_in();
    flush(true);
    (void)chs2_service(&cs, true);
    store_out();
}

int Pmr171Chan_FirstStart(void)
{
    return first_start ? 1 : 0;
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

/* chan-capacity: a record and its ext stored together or not at all (chanstore_put_both). Not
 * queued, as c_store_ext; refused while a save of the channel waits, which would land after it. */
static int c_store_both(uint16_t idx, const chan_record_t *r, const uint8_t ext[CHAN_EXT_SIZE])
{
    if (!cs_open)
        return refused();
    for (uint8_t i = 0; i < n_waiting; i++)
        if (waiting[i].idx == idx)
            return refused();
    return chs2_put_both(&cs, idx, (const uint8_t *)r, ext, may_erase()) == CHS_OK ? 0 : refused();
}

static void m_load(uint16_t idx, chan_record_t *r) { store_in(); c_load(idx, r); store_out(); }
static int m_store(uint16_t idx, const chan_record_t *r) { store_in(); const int e = c_store(idx, r); store_out(); return e; }
static bool m_load_ext(uint16_t idx, uint8_t ext[CHAN_EXT_SIZE]) { store_in(); const bool ok = c_load_ext(idx, ext); store_out(); return ok; }
static int m_store_ext(uint16_t idx, const uint8_t ext[CHAN_EXT_SIZE]) { store_in(); const int e = c_store_ext(idx, ext); store_out(); return e; }
static int m_store_both(uint16_t idx, const chan_record_t *r, const uint8_t ext[CHAN_EXT_SIZE])
{
    store_in();
    const int e = c_store_both(idx, r, ext);
    store_out();
    return e;
}
static const struct chan_backend backend = { m_load, m_store, NULL, m_load_ext, m_store_ext, m_store_both };

const struct chan_backend *Pmr171Chan_Backend(void)
{
    return &backend;
}

int Pmr171Chan_IsChs2(void) { return cs_open && chs2_in_use(&cs) ? 1 : 0; }

/* store-v2: UHSDR's settings and the key slots (uhsdr_flash.c's wrappers) */
int Pmr171Store_Open(void)
{
    Pmr171Chan_Init();
    /* store-v3-fix-3 2: up only with a CHS2 copy; a read-only store with none (store-v2's 0x82, a later
     * layout, another model's) loads no settings, so the config store is ERROR and TX refused (17) */
    return cs_open && chs2_in_use(&cs) ? 0 : -1;
}

int Pmr171Store_SetGet(uint16_t id, uint16_t *value)
{
    store_in();
    const int r = cs_open && chs2_set_get(&cs, id, value) ? 1 : 0;
    store_out();
    return r;
}

int Pmr171Store_SetPut(uint16_t id, uint16_t value)
{
    store_in();
    const int r = cs_open && chs2_set_put(&cs, &id, &value, 1, may_erase()) == CHS_OK ? 0 : -1;
    store_out();
    return r;
}

int Pmr171Store_SetPutN(const uint16_t *ids, const uint16_t *values, uint32_t n)
{
    store_in();
    const int r = cs_open && chs2_set_put(&cs, ids, values, n, may_erase()) == CHS_OK ? 0 : -1;
    store_out();
    return r;
}
int Pmr171Store_KeyGet(uint8_t slot, uint8_t rec[48])
{
    if (!cs_open) {
        memset(rec, 0, 48);
        return -1;
    }
    store_in();
    const int r = chs2_key_get(&cs, slot, rec);
    store_out();
    return r;
}

int Pmr171Store_KeyPut(uint8_t slot, const uint8_t rec[48])
{
    store_in();
    const int r = cs_open && chs2_key_put(&cs, slot, rec, may_erase()) == CHS_OK ? 0 : -1;
    store_out();
    return r;
}

/* a save may write any number of settings: a full log is copied on the way (never in TX) */
uint32_t Pmr171Store_SetRoom(void)
{
    return cs_open && !chs2_readonly(&cs) && !chs2_needs_migration(&cs) ? 0xFFFFu : 0u;
}

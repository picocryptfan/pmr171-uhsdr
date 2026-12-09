/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the SWR sweep's glue.  The carrier is UHSDR's tune, keyed through
 * RadioManagement_Tune (the TX policy's key-up check and txprotect, as any
 * key-up) at PA_LEVEL_MINIMAL; each point is asked of the TX policy before it
 * is tuned; txprotect's scan flag is set only while the sweep is keyed.
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "cat_driver.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "pmr171_txrefuse_glue.h"

#ifndef PMR171_RX_ONLY
static sws_t sw;
static bool active, changed, scan, stop_req;
static volatile bool rd_new;
static volatile float rd_fwd, rd_rev;
static uint8_t saved_level;
static uint32_t saved_freq, last_ms;

static txp_result_t check(void *ctx, uint32_t hz)
{
    (void)ctx;
    return Pmr171TxPolicy_CheckTx(hz, ts.dmod_mode, NULL);
}

static _Bool select_of(void *ctx, uint32_t hz, txp_sel_t *sel)
{
    (void)ctx;
    uint8_t lpf = 0xFF;
    const int known = Pmr171RfPath_Selection(hz, &sel->bpf_entry, &lpf);
    sel->lpf = lpf > 7 ? TXP_LPF_NONE : lpf;
    return known != 0;
}

static uint8_t scan_level = PA_LEVEL_MINIMAL;   /* the level this sweep keys at */
static bool key_asked;          /* a key-up asked this sweep */
static uint32_t txr_seen;       /* pmr171_txr_count when it was asked */

const char *Pmr171SwrSweep_Start(uint32_t lo, uint32_t hi, _Bool live)
{
    if (active)
    {
        stop_req = true;
        return "Stopping the sweep";
    }
    sws_cfg_t c;
    sws_cfg_default(&c, lo, hi);
    c.live = live;
    const sws_port_t p = { check, select_of, NULL };
    const sws_err_t e = sws_start(&sw, &c, &p);
    if (e != SWS_OK)
        return sws_err_text(e);
    saved_level = ts.tune_power_level;
    saved_freq = df.tune_new;
    /* the stock's scan drive on its HF rule's path, else the lowest step; never more (sws_scan_level) */
    scan_level = sws_scan_level(Pmr171EepromCal_HfFactor(lo, 0u, NULL), PA_LEVEL_FULL, PA_LEVEL_MINIMAL);
    ts.tune_power_level = scan_level;
    key_asked = false;
    last_ms = HAL_GetTick();
    active = changed = true;
    return live ? "Live sweep: MENU stops" : "Sweeping: MENU stops";
}

void Pmr171SwrSweep_Reading(float fwd_w, float rev_w)
{
    rd_fwd = fwd_w;
    rd_rev = rev_w;
    rd_new = true;
}

void Pmr171SwrSweep_Tick(uint32_t ms)
{
    if (!active)
        return;
    const bool keyed = ts.txrx_mode == TRX_MODE_TX && ts.tune;
    sws_in_t in = {
        .dt_ms = ms - last_ms,
        .stop_key = stop_req,
        .ptt = ts.ptt_req || CatDriver_CatPttActive() || Board_PttDahLinePressed(),
        .keyed = keyed,
        /* unkeyed: the level the tune key-up will set */
        .power_is_scan = (keyed ? ts.power_level : ts.tune_power_level) == scan_level,
        .tripped = (txpr_reason_t)Pmr171TxProtect_KeyUp(),
        .tot_s = pmr171_tot_timer,
        .reading = rd_new,
        /* a refusal noted since the key-up was asked: the refusal table's text */
        .refusal = key_asked && pmr171_txr_count != txr_seen ? txr_text((txr_reason_t)pmr171_txr_last) : NULL,
        .fwd_w = rd_fwd,
        .rev_w = rd_rev,
    };
    last_ms = ms;
    stop_req = false;
    rd_new = false;
    sws_out_t o;
    sws_tick(&sw, &in, &o);
    scan = o.swr_scan;
    if (o.freq_hz)
        df.tune_new = o.freq_hz;   /* the policy allowed it (port.check) before it is tuned */
    if (o.key && !keyed)
    {
        if (!key_asked) { key_asked = true; txr_seen = pmr171_txr_count; }
        ts.tune = RadioManagement_Tune(true);
    }
    else if (!o.key && keyed)
        ts.tune = RadioManagement_Tune(false);
    if (!sws_running(&sw))
    {
        scan = false;
        if (ts.tune)
            ts.tune = RadioManagement_Tune(false);
        ts.tune_power_level = saved_level;
        df.tune_new = saved_freq;
        active = false;
    }
    if (o.changed)
        changed = true;
}

int Pmr171SwrSweep_Scan(void) { return scan; }

_Bool Pmr171SwrSweep_TakeChanged(void)
{
    const bool c = changed;
    changed = false;
    return c;
}

const sws_t *Pmr171SwrSweep_State(void) { return &sw; }

#else

const char  *Pmr171SwrSweep_Start(uint32_t lo, uint32_t hi, _Bool live) { (void)lo; (void)hi; (void)live; return "The sweep transmits: off in this receive-only image"; }
void         Pmr171SwrSweep_Tick(uint32_t ms) { (void)ms; }
void         Pmr171SwrSweep_Reading(float fwd_w, float rev_w) { (void)fwd_w; (void)rev_w; }
int          Pmr171SwrSweep_Scan(void) { return 0; }
_Bool        Pmr171SwrSweep_TakeChanged(void) { return 0; }
const sws_t *Pmr171SwrSweep_State(void) { return NULL; }

#endif

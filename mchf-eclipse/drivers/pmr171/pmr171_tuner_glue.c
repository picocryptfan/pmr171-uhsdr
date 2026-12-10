/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the antenna tuner's glue (firmware/tuner).
 *
 * Relays (docs/hardware-reference.md, Tuner relays): 20 latching relays, two
 * coil codes each (code and code + 1, one per position) on expander 6's three
 * 4-bit groups: relays 0-3 bits 0-3 (latched by exp 5 bit 14), 4-11 bits 4-7
 * (exp 6 bit 13), 12-19 bits 8-11 (exp 5 bit 10).  One coil at a time: the code
 * is latched, held 10 ms (one tick), then the group's code from before is
 * latched back.  Only relays whose position changed or is not known are pulsed;
 * start-up leaves them known where the stock's sequence ends (tun_rly_startup);
 * a tune's start and bypass forget every position, as the stock.  The codes are
 * the stock's table (tuner.h); which position puts an element in, and the
 * hold's polarity: to confirm by SWD before any key-up.  Relays never move during TX unless this tune keyed it at the
 * lowest power step.
 *
 * The tune: firmware/tuner's engine, keyed through RadioManagement_Tune (the TX
 * policy's key-up check and txprotect, as any key-up) at PA_LEVEL_MINIMAL, as
 * the SWR sweep.  The engine asks the policy at start and before each key-up;
 * a txprotect trip (the SWR trip included), PTT, a TUNE press, power up, an
 * unkey, its time or step limit and TOT end it.  While relays move, the engine's
 * clock and readings are held, so it settles after the last pulse; the glue's
 * own clock ends a tune 3 s past the time limit whatever the engine does.
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "cat_driver.h"
#include "config_storage.h"
#include "ui_configuration.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_expander_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_tuner_glue.h"
#include "rfp_board.h"
#include "softi2c.h"
#include "tuner.h"
#ifdef PMR171_CAT
#include "pmr171_oproto_glue.h"
#endif
#include <stdio.h>
#include <string.h>

uint8_t pmr171_tuner_on = 0;
uint8_t pmr171_tuner_auto = PMR171_TUNER_AUTO_OFF;
uint8_t pmr171_tuner_accept = TUN_ACCEPT_DEFAULT / 10u;
uint8_t pmr171_tuner_time = TUN_TIME_DEFAULT_MS / 1000u;
uint8_t pmr171_tuner_steps = TUN_STEPS_DEFAULT / 10u;

static const tun_layout_t *layout(void)
{
    if (!rfp_board_known(&pmr171_board))
        return NULL;
    return tun_layout(pmr171_board.model, pmr171_board.a);
}

int Pmr171Tuner_Present(void) { return layout() != NULL; }

#ifndef PMR171_RX_ONLY
/* ---- the relay driver ------------------------------------------------------ */
/* Held off unless built with -DPMR171_TUNER_RELAYS, until the SWD check of exp 5 and 6
 * (docs/hardware-reference.md, Tuner relays): the stock's receive/TX source state pulses
 * codes 4-7 in group 0 through the same strobe, and a strobe held low may itself drive the coil, so
 * the latch-back below could pulse a second coil.  Held off: no exp 5 or 6 write after
 * start-up, the planner's moves count as done, and no tune starts. */
#ifdef PMR171_TUNER_RELAYS
#define TUN_RELAYS_ON 1
#else
#define TUN_RELAYS_ON 0
#endif
static tun_rly_t rly;   /* the planner (firmware/tuner): one coil at a time, only changed relays */
#ifdef PMR171_TUNER_RELAYS
static const struct { uint8_t first; uint8_t shift; uint8_t exp; uint16_t strobe; uint8_t rest_high; } grp[3] = {
    { 0u,  0u, EXP_ROW_STROBE, EXP_STROBE_LOW_NIBBLE,  1u },   /* exp 5 bit 14: high at rest, latched on the rising edge */
    { 4u,  4u, EXP_ROW_LATCH,  1u << 13,               0u },   /* exp 6 bit 13: low at rest, "written with bit 13 high" */
    { 12u, 8u, EXP_ROW_STROBE, EXP_STROBE_HIGH_NIBBLE, 1u },   /* exp 5 bit 10 */
};

static int put_reg(uint8_t n, uint16_t v)
{
    const uint8_t b[3] = { EXP_REG_OUTPUT, (uint8_t)(v & 0xFFu), (uint8_t)(v >> 8) };
    return softi2c_write(pmr171_expanders.bus, expander_startup[n].addr7, b, sizeof b) == SOFTI2C_OK;
}

/* Puts code in group g and latches it; the strobe always ends at rest.  Group 0 goes through the stock's latch
 * 0x0805cc00, as its relay writer does (0x0805cd7a): exp 6 bit 12 high before the code (0x0805cc0c) and again
 * after the strobe (0x0805cc5c; keyup-exp-3). */
static int latch(unsigned g, uint8_t code)
{
    const uint16_t on = g == 0u ? (uint16_t)(1u << 12) : 0u;
    if (on && expander_set(&pmr171_expanders, EXP_ROW_LATCH, on, on) != EXP_OK)
        return 0;
    const uint16_t m = (uint16_t)(0xFu << grp[g].shift);
    if (expander_set(&pmr171_expanders, EXP_ROW_LATCH, m, (uint16_t)((code & 0xFu) << grp[g].shift)) != EXP_OK)
        return 0;
    const uint16_t rest = expander_output(&pmr171_expanders, grp[g].exp);
    const uint16_t edge = grp[g].rest_high ? (uint16_t)(rest & ~grp[g].strobe) : (uint16_t)(rest | grp[g].strobe);
    int ok = put_reg(grp[g].exp, edge);
    for (unsigned w = 0; w < EXP_STROBE_WAIT; w++)
        pmr171_expanders.bus->delay(pmr171_expanders.bus->ctx);
    ok &= put_reg(grp[g].exp, rest);
    if (on)
        ok &= expander_set(&pmr171_expanders, EXP_ROW_LATCH, on, on) == EXP_OK;
    return ok;
}

#endif

/* The stock's TX/RX source state: codes 4-7 in group 0 (docs/reports/tx-static.md
 * steps 4 and the unkey).  0 while the relay writes are held off. */
int Pmr171Tuner_SourceCode(uint8_t code)
{
#if TUN_RELAYS_ON
    return latch(0u, code);
#else
    (void)code;
    return 0;
#endif
}

static int rly_busy(void) { return tun_rly_busy(&rly); }
static void rly_forget(void) { rly.known = 0; }

/* One step per 10 ms tick: release the coil held since the last tick, or pulse
 * the next relay that has to move.  allowed 0: only the release. */
static void rly_step(int allowed)
{
#ifndef PMR171_TUNER_RELAYS
    (void)allowed;
    rly.latched = rly.want;
    rly.known = (1u << TUN_RLY_N) - 1u;
    rly.hold = 0;
#else
    if ((pmr171_expanders.started & (1u << EXP_ROW_STROBE | 1u << EXP_ROW_LATCH)) !=
        (1u << EXP_ROW_STROBE | 1u << EXP_ROW_LATCH) || !Pmr171Codec_BusFree())
        return;
    const uint16_t now = expander_output(&pmr171_expanders, EXP_ROW_LATCH);
    uint8_t cur[3];
    for (unsigned g = 0; g < 3u; g++)
        cur[g] = (uint8_t)((now >> grp[g].shift) & 0xFu);
    tun_rly_act_t a;
    tun_rly_step(&rly, allowed != 0, cur, &a);
    if (a.kind != TUN_RLY_NONE)
        tun_rly_done(&rly, &a, latch(a.group, a.code) != 0);
#endif
}

/* ---- the tune ---------------------------------------------------------------- */
static tun_t tn;
static uint8_t inited, tuning, start_req, stop_req, pend_start, auto_pend, last_on = 0xFF, last_band = TUN_NO_BAND;
static uint8_t saved_level, rec_dirty, recall_req;
static volatile uint8_t rd_new;
static volatile float rd_fwd, rd_rev;
static uint16_t last_swr = TUN_SWR_INF;
static uint32_t last_ms, wall_ms;
#ifdef PMR171_CAT
static uint8_t push_state = 0xFF, push_band, push_end;
static uint16_t push_reads;
static uint32_t push_ms;
#endif
static tun_result_t end_res;
static char status[24];
static uint32_t change_n;

static txp_result_t check(void *ctx, uint32_t hz)
{
    (void)ctx;
    return Pmr171TxPolicy_CheckTx(hz, ts.dmod_mode, NULL);
}

static void cfg_now(tun_cfg_t *c)
{
    tun_cfg_default(c);
    c->accept_x100 = (uint16_t)(pmr171_tuner_accept * 10u);
    c->auto_x100 = pmr171_tuner_auto <= PMR171_TUNER_AUTO_OFF ? TUN_AUTO_OFF : (uint16_t)(pmr171_tuner_auto * 10u);
    c->time_limit_ms = (uint16_t)(pmr171_tuner_time * 1000u);
    c->step_limit = (uint16_t)(pmr171_tuner_steps * 10u);
    if (tun_cfg_check(c) != TUN_RES_NONE)
        tun_cfg_default(c);
}

static int setup(void)
{
    if (!inited) {
        const tun_layout_t *lay = layout();
        if (!lay)
            return 0;
        tun_cfg_t c;
        cfg_now(&c);
        const tun_port_t p = { check, NULL };
        tun_init(&tn, lay, &c, &p);
        Pmr171Tuner_LoadMatches();   /* the record, read once (the config is loaded by now) */
        /* expander_start_ms keeps both rows only when the start-up sequence ran: the
         * relays sit where it left them, so the first match moves only what differs */
        if ((pmr171_expanders.started & (1u << EXP_ROW_STROBE | 1u << EXP_ROW_LATCH)) ==
            (1u << EXP_ROW_STROBE | 1u << EXP_ROW_LATCH))
            tun_rly_startup(&rly);
        inited = 1;
    }
    return 1;
}

static void apply(const tun_out_t *o)
{
    if (o->relays_changed || o->state == TUN_BYPASSED)
        rly.want = o->relays;
    if (o->changed)
        change_n++;
}

static int sweep_running(void)
{
    const sws_t *w = Pmr171SwrSweep_State();
    return w && sws_running(w);
}

/* As the stock's handlers (tun_key): short, the tuner on or off; long, the band's stored match, else a tune
   (held off until the relays are tested: TUN_RELAYS_ON); any press stops a tune. */
const char *Pmr171Tuner_Key(int is_long)
{
    if (!setup())
        return tun_key_text(TUN_KEY_NO_TUNER);
    const tun_key_in_t k = { .busy = tuning || pend_start, .on = pmr171_tuner_on != 0, .tx = ts.txrx_mode == TRX_MODE_TX,
                             .sweep = sweep_running() != 0, .allowed = TUN_RELAYS_ON };
    const tun_key_t a = tun_key(&tn, &k, is_long, df.tune_new);
    switch (a) {
    case TUN_KEY_STOP:   stop_req = 1; break;
    case TUN_KEY_ON:     pmr171_tuner_on = 1; break;
    case TUN_KEY_OFF:    pmr171_tuner_on = 0; break;
    case TUN_KEY_RECALL: pmr171_tuner_on = 1; recall_req = 1; break;   /* switched in on the next tick, outside TX */
    case TUN_KEY_START:  start_req = 1; break;
    default: break;
    }
    return tun_key_text(a);
}

void Pmr171Tuner_Reading(float fwd_w, float rev_w)
{
    rd_fwd = fwd_w;
    rd_rev = rev_w;
    rd_new = 1;
}

int Pmr171Tuner_TrimApplies(int keyed)
{
    if (!layout() || !inited)
        return 1;
    return tun_trim_applies(&tn, keyed != 0);
}

static void end_tune(void)
{
    if (ts.tune)
        ts.tune = RadioManagement_Tune(false);
    ts.tune_power_level = saved_level;
    tuning = 0;
    end_res = tn.result;
    if (end_res == TUN_RES_MATCHED)
        rec_dirty = 1;   /* written after the unkey */
    change_n++;
}

static void save_record(void);

const char *Pmr171Tuner_Tick(uint32_t ms)
{
    const char *say = NULL;
    const uint32_t dt = ms - last_ms;
    last_ms = ms;
    if (!setup())
        return NULL;
    const int tx = ts.txrx_mode == TRX_MODE_TX;
    const int keyed = tx && ts.tune;
    rly_step(!tx || (tuning && keyed && ts.power_level == RadioManagement_PowerLevelMin()));
    const uint32_t hz = df.tune_new;
    tun_out_t o = { 0 };
    if (pend_start) {   /* every relay to a known position (bypass), then the search */
        if (stop_req) {
            pend_start = stop_req = 0;
            rly.want = tn.lay->bypass;
            say = "Tune stopped";
        } else if (!rly_busy()) {
            pend_start = 0;
            const tun_result_t r = tun_start(&tn, hz);
            if (r != TUN_RES_NONE) {
                end_res = r;
                say = tun_result_text(r);
                change_n++;
            } else {
                pmr171_tuner_on = last_on = 1;   /* a tune uses the tuner */
                saved_level = ts.tune_power_level;
                ts.tune_power_level = RadioManagement_PowerLevelMin();   /* the lowest step, never more */
                tuning = 1;
                wall_ms = 0;
                end_res = TUN_RES_NONE;
                change_n++;
            }
        }
    } else if (tuning) {
        const int busy = rly_busy();
        wall_ms += dt;
        tun_in_t in = {
            .dt_ms = busy ? 0u : dt,
            .stop_key = stop_req || sweep_running() || wall_ms > tn.cfg.time_limit_ms + 3000u,
            .ptt = ts.ptt_req || CatDriver_CatPttActive() || Board_PttDahLinePressed(),
            .keyed = keyed,
            .power_is_lowest = (keyed ? ts.power_level : ts.tune_power_level) == RadioManagement_PowerLevelMin(),
            .tripped = (txpr_reason_t)Pmr171TxProtect_KeyUp(),
            .tot_s = pmr171_tot_timer,
            .reading = rd_new && !busy,
            .fwd_w = rd_fwd,
            .rev_w = rd_rev,
        };
        if (in.reading)
            last_swr = tun_swr_x100(rd_fwd, rd_rev);
        stop_req = 0;
        rd_new = 0;
        tun_tick(&tn, &in, &o);
        apply(&o);
        if (o.key && !keyed && !busy)
            ts.tune = RadioManagement_Tune(true);
        else if (!o.key && keyed)
            ts.tune = RadioManagement_Tune(false);
        if (tn.state != TUN_TUNING || tn.result != TUN_RES_NONE) {
            end_tune();
            say = tn.result == TUN_RES_STOP && wall_ms > tn.cfg.time_limit_ms + 3000u ? "Tune: time limit" : tun_result_text(tn.result);
        }
    } else {
        stop_req = 0;
        if (!tx && start_req) {
            start_req = 0;
            rly_forget();
            rly.want = tn.lay->bypass;
            pend_start = 1;
        } else if (!tx) {
            const uint8_t band = tun_band(hz);
            if (pmr171_tuner_on != last_on || band != last_band || recall_req) {
                recall_req = 0;
                if (pmr171_tuner_on)
                    (void)tun_recall(&tn, hz, &o);
                else {
                    rly_forget();
                    tun_bypass(&tn, &o);
                }
                apply(&o);
                last_on = pmr171_tuner_on;
                last_band = band;
                change_n++;
            }
            if (auto_pend) {
                auto_pend = 0;
                if (pmr171_tuner_on && !sweep_running()) {
                    rly_forget();
                    rly.want = tn.lay->bypass;
                    pend_start = 1;
                    say = "Auto tune, lowest power: TUNE stops";
                }
            }
            if (rec_dirty)
                save_record();
            tun_cfg_t c;
            cfg_now(&c);
            tn.cfg = c;
        } else if (!ts.tune && pmr171_tuner_on && rd_new) {   /* a normal TX: the auto trigger */
            rd_new = 0;
            if (tun_auto_want(&tn, hz, tun_swr_x100(rd_fwd, rd_rev)))
                auto_pend = TUN_RELAYS_ON;
        }
        rd_new = 0;
    }
#ifdef PMR171_CAT
    {   /* TUNER_STATE on a change; the readings at most every 250 ms */
        uint8_t s, b, e;
        uint16_t w, r;
        if (Pmr171Tuner_State(&s, &b, &w, &r, &e) &&
            (s != push_state || b != push_band || e != push_end || (r != push_reads && ms - push_ms >= 250u)) &&
            Pmr171Oproto_PushTuner() != 0) {
            push_state = s; push_band = b; push_end = e; push_reads = r; push_ms = ms;
        }
    }
#endif
    Pmr171MainView_TunerIcon();   /* the strip's T, when it changed */
    return say;
}

const char *Pmr171Tuner_StatusText(void)
{
    if (!layout())
        return "No tuner";
    if (pend_start)
        snprintf(status, sizeof status, "Setting relays");
    else if (tuning)
        snprintf(status, sizeof status, "Tuning %u", (unsigned)tn.reads);
    else if (tn.state == TUN_MATCHED && tn.band < TUN_BANDS)
        snprintf(status, sizeof status, "Matched %u.%u", tn.match[tn.band].swr_x100 / 100u, tn.match[tn.band].swr_x100 / 10u % 10u);
    else
        snprintf(status, sizeof status, "Bypassed");
    return status;
}

int Pmr171Tuner_Busy(void) { return tuning || pend_start; }

int Pmr171Tuner_Icon(void)
{
    if (!layout())
        return TUN_ICON_NONE;
    if (!inited)   /* before the first tick: the setting alone */
        return pmr171_tuner_on ? TUN_ICON_ON : TUN_ICON_OFF;
    return (int)tun_icon(&tn, pmr171_tuner_on || pend_start);
}

int Pmr171Tuner_SwrHeld(void) { return inited && tun_swr_trip_held(&tn); }

#ifdef PMR171_PANELSIM
/* panelsim's T scenes: 1 on; 2 on, the band's match recalled; 3 on, after a tune that found none (stopped) */
int Pmr171Tuner_SimState(int s)
{
    if (!setup())
        return -1;
    const uint32_t hz = df.tune_new;
    const uint8_t b = tun_band(hz);
    tun_out_t o;
    pmr171_tuner_on = s != 0;
    if (s == 2 && b != TUN_NO_BAND)
        tn.match[b] = (tun_match_t){ .stored = 1, .swr_x100 = 130 };
    const int r = s == 3 ? (int)tun_start(&tn, hz) : -1;
    if (r == TUN_RES_NONE)
        tun_bypass(&tn, &o);
    if (s == 2)
        (void)tun_recall(&tn, hz, &o);
    if (s == 3 && r != TUN_RES_NONE)   /* no tune ran (the sim's TX check refuses: no filter selection, stubs.c):
                                          the state a tune that found no match leaves, bypassed and failed */
    {
        tun_bypass(&tn, &o);
        tn.failed = 1;
    }
    last_on = pmr171_tuner_on;
    last_band = b;
    return r;
}
#endif

int Pmr171Tuner_State(uint8_t *state, uint8_t *band, uint16_t *swr_x100, uint16_t *readings, uint8_t *end)
{
    if (!layout() || !inited)
        return 0;
    *state = (tuning || pend_start) ? TUN_TUNING : tn.state;
    *band = tn.band < TUN_BANDS ? tn.band : TUN_NO_BAND;
    *swr_x100 = last_swr;
    *readings = tn.reads;
    *end = (uint8_t)(end_res < TUN_RES_COUNT ? end_res : TUN_RES_NONE);
    return 1;
}

/* ---- the match record: config ids EEPROM_PMR171_TUNER_MATCH + 4 per band ----- */
static void save_record(void)
{
    rec_dirty = 0;
    if (ts.txrx_mode == TRX_MODE_TX)
    {
        rec_dirty = 1;   /* never during TX */
        return;
    }
    for (unsigned b = 0; b < TUN_BANDS; b++) {
        const tun_match_t *m = &tn.match[b];
        const uint16_t v[4] = { (uint16_t)(m->stored | m->side << 8), (uint16_t)(m->l_mask | m->c_mask << 8), m->swr_x100, m->reserved };
        for (unsigned i = 0; i < 4; i++) {
            const uint16_t id = (uint16_t)(EEPROM_PMR171_TUNER_MATCH + 4u * b + i);
            uint16_t now = 0;
            if (ConfigStorage_ReadVariable(id, &now) != 0 || now != v[i])
                (void)ConfigStorage_WriteVariable(id, v[i]);   /* only what changed */
        }
    }
}

void Pmr171Tuner_LoadMatches(void)
{
    for (unsigned b = 0; b < TUN_BANDS; b++) {
        uint16_t v[4] = { 0 };
        int ok = 1;
        for (unsigned i = 0; i < 4; i++)
            ok &= ConfigStorage_ReadVariable((uint16_t)(EEPROM_PMR171_TUNER_MATCH + 4u * b + i), &v[i]) == 0;
        tun_match_t *m = &tn.match[b];
        if (ok && (v[0] & 0xFFu) == 1u && (v[0] >> 8) < TUN_SIDES_MAX) {
            m->stored = 1;
            m->side = (uint8_t)(v[0] >> 8);
            m->l_mask = (uint8_t)v[1];
            m->c_mask = (uint8_t)(v[1] >> 8);
            m->swr_x100 = v[2];
            m->reserved = 0;
        } else
            memset(m, 0, sizeof *m);
    }
}

#else

const char *Pmr171Tuner_Key(int is_long) { (void)is_long; return "The tune transmits: off in this receive-only image"; }
const char *Pmr171Tuner_Tick(uint32_t ms) { (void)ms; return NULL; }
int         Pmr171Tuner_Busy(void) { return 0; }
int         Pmr171Tuner_Icon(void) { return layout() ? TUN_ICON_OFF : TUN_ICON_NONE; }
int         Pmr171Tuner_SwrHeld(void) { return 0; }
void        Pmr171Tuner_Reading(float fwd_w, float rev_w) { (void)fwd_w; (void)rev_w; }
int         Pmr171Tuner_TrimApplies(int keyed) { (void)keyed; return 1; }
const char *Pmr171Tuner_StatusText(void) { return layout() ? "Off in this image" : "No tuner"; }
int         Pmr171Tuner_State(uint8_t *state, uint8_t *band, uint16_t *swr_x100, uint16_t *readings, uint8_t *end)
{ (void)state; (void)band; (void)swr_x100; (void)readings; (void)end; return 0; }
void        Pmr171Tuner_LoadMatches(void) { }

#endif

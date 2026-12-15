/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: TX protection glue (see pmr171_txprotect_glue.h).
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "cat_driver.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_meters_glue.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_txswitch_glue.h"
#include "txprotect.h"
#include "txrefuse.h"
#include "pmr171_txrefuse_glue.h"
#include "cw_gen.h"

uint8_t pmr171_tot_timer = PMR171_TOT_DEFAULT;
uint8_t pmr171_watt_on = 1;
uint8_t pmr171_watt_w[2] = { TXPR_WATT_HF_DEFAULT, TXPR_WATT_VU_DEFAULT };
static float  fwd_last;                /* the last result's forward power, W */
static char   watt_text[TXPR_WATT_TEXT_MAX];

static txpr_t prot;
static uint8_t prot_model = 0xff;      /* the model prot was set up for */
static _Bool  prot_ready;
static _Bool  swr_new;
static float  swr_last = 1.0f;
static uint32_t last_ms;               /* HAL_GetTick() at the last tick */
static _Bool  req_seen;                /* a refused key-up since the last tick */
static txpr_reason_t pending;          /* to show at the next tick */
static _Bool  shown;                   /* one text per PTT press */
static txpr_step_t step;               /* the step-down while hot, held */

static txpr_t *Pmr171TxProtect_State(void)
{
    if (!prot_ready || prot_model != pmr171_rfpath_model)
    {
        txpr_init(&prot, pmr171_rfpath_model, TXPR_ANY_VARIANT);
        prot_model = pmr171_rfpath_model;
        prot_ready = 1;
    }
    return &prot;
}

int Pmr171TxProtect_KeyUp(void)
{
    txpr_t *p = Pmr171TxProtect_State();
    txpr_reason_t r = ts.txrx_mode == TRX_MODE_TX ? p->latch : txpr_keyup(p);
    if (r != TXPR_OK)
    {
        req_seen = 1;                  // a key request: it keeps a trip's latch
        if (!shown)
        {
            pending = r;
        }
    }
    return (int)r;
}

/* Another check's refusal (txswitch), shown and latched as the protection's own */
void Pmr171TxProtect_Refused(int reason)
{
    req_seen = 1;
    if (!shown)
    {
        pending = (txpr_reason_t)reason;
    }
}

void Pmr171TxProtect_SwrResult(float swr, float fwd_w)
{
    swr_last = swr;
    fwd_last = fwd_w;
    swr_new = 1;
}

float Pmr171TxProtect_SwrLast(void)
{
    return swr_last;
}

uint8_t Pmr171TxProtect_Band(uint32_t hz)
{
    const txpr_t *p = Pmr171TxProtect_State();
    return p->b ? (hz >= p->b->vu_from_hz ? 1u : 0u) : 0xffu;
}

uint8_t Pmr171TxProtect_WattLimit(uint32_t hz)
{
    const uint8_t band = Pmr171TxProtect_Band(hz);
    return (pmr171_watt_on && band <= 1u) ? pmr171_watt_w[band] : 0u;
}

static void Pmr171TxProtect_PaOff(void)
{
    Board_SetPaBiasValue(0);              // RadioManagement_DisablePaBias (static there); UHSDR drives one DAC channel
    Board_EnableTXSignalPath(false);      // UHSDR's TX enable
    (void)expander_set_bit(&pmr171_expanders, 2, 3, 0);
    (void)expander_set_bit(&pmr171_expanders, 2, 4, 0);
#ifndef PMR171_RX_ONLY
    Pmr171TxSwitch_PinsLow();             // PB1 and PA9 low, as the stock's trip (0x0806d1a0(0))
#endif
}

void Pmr171TxProtect_FaultOff(void)
{
    Pmr171TxProtect_PaOff();
}

static void Pmr171TxProtect_Unkey(void)
{
    ts.ptt_req = false;
    if (ts.tune)
    {
        ts.tune = RadioManagement_Tune(false);
    }
    else if (RadioManagement_SwitchTxRx_Possible())
    {
        RadioManagement_SwitchTxRx(TRX_MODE_RX, false);
    }
    // else: tried again at the next tick; the PA path is already off on an SWR trip
}

const char *Pmr171TxProtect_Tick(uint32_t ms)
{
    txpr_t *p = Pmr171TxProtect_State();
    const uint32_t dt = ms - last_ms;   // SysTick, not the audio clock; a stall counts in full
    last_ms = ms;

    int16_t temp_c = 0;
    const uint32_t freq = RadioManagement_GetTXDialFrequency();
    txpr_in_t in = {
        .keyed = ts.txrx_mode == TRX_MODE_TX,
        .key_req = req_seen || ts.ptt_req || ts.tune || CatDriver_CatPttActive()
                   || Board_PttDahLinePressed() || CwGen_SenderBusy(),
        .swr_new = swr_new,
        .swr = swr_last,
        .swr_scan = Pmr171SwrSweep_Scan() != 0 || Pmr171Tuner_SwrHeld(), // only while the sweep is keyed, or a tune runs (the stock's)
        .temp_known = Pmr171Meters_PaTempC(&temp_c) != 0,
        .temp_c = temp_c,
        .bat_known = 1,                 // 0 until read: out of range, refused
        .bat_10mv = pwmt.voltage,
        .freq_hz = freq,
        .swr_threshold = ts.vswr_protection_threshold,
        .tot_s = pmr171_tot_timer,
        .clock = ts.sysclock,           // must move while keyed
        .dt_ms = dt,
        .fwd_w = fwd_last,
        .watt_on = pmr171_watt_on != 0,
        .watt_w = { pmr171_watt_w[0], pmr171_watt_w[1] },
    };
    swr_new = 0;
    req_seen = 0;

    txpr_out_t out;
    txpr_tick(p, &in, &out);
    Pmr171Meters_TxLastKey(in.keyed, ms, freq, in.temp_known, in.temp_c);   // tx-meter: the last key-up's record

    if (out.pa_off)
    {
        Pmr171TxProtect_PaOff();
    }
    if (out.tripped != TXPR_OK || (p->latch != TXPR_OK && in.key_req))
    {
        CwGen_AbortSending();           // the CW text and the digital modes' TX buffer: no re-key
    }
    {
        // the user's level: before tune when tune set its own (RadioManagement_Tune)
        const uint8_t user = (ts.tune && ts.tune_power_level != PA_LEVEL_TUNE_KEEP_CURRENT) ? ts.power_temp : ts.power_level;
        const uint8_t lvl = txpr_step(&step, out.power_min, in.keyed, ts.power_level, user, RadioManagement_PowerLevelMin());   /* power-steps: step 1 */
        if (lvl != TXPR_LEVEL_KEEP)
        {
            (void)RadioManagement_SetPowerLevel(RadioManagement_GetBand(freq), lvl);
        }
    }
    if (out.unkey)
    {
        Pmr171TxProtect_Unkey();
    }
    if (out.tripped != TXPR_OK)
    {
        Pmr171Meters_TxLastTrip((uint8_t)out.tripped, out.tripped == TXPR_WATT_HIGH, out.tripped == TXPR_VSWR_HIGH,
                               out.tripped == TXPR_HIGH_TEMP || out.tripped == TXPR_NO_TEMP);
        pending = out.tripped;
        shown = 0;
        if (out.tripped == TXPR_WATT_HIGH)
        {
            Pmr171TxRefuse_Note(TXR_WATT_HIGH);   // power-limit: the links get PTT_STATE off, reason 1, 47
        }
    }
    if (!in.keyed && !in.key_req && pending == TXPR_OK)
    {
        shown = 0;
    }

    if (pending != TXPR_OK && !in.keyed)
    {
        const char *txt = txpr_text(pending);
        if (pending == TXPR_WATT_HIGH && p->latch == TXPR_WATT_HIGH)
        {
            txpr_watt_text(p, watt_text, sizeof watt_text);   // two lines: the reading, the limit, what to do
            txt = watt_text;
        }
        pending = TXPR_OK;
        shown = 1;
        return txt;
    }
    return NULL;
}

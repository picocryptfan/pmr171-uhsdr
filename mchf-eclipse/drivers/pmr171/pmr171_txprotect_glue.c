/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: TX protection glue (see pmr171_txprotect_glue.h).
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "cat_driver.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_meters_glue.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "txprotect.h"

uint8_t pmr171_tot_timer = PMR171_TOT_DEFAULT;

static txpr_t prot;
static uint8_t prot_model = 0xff;      /* the model prot was set up for */
static _Bool  prot_ready;
static _Bool  swr_new;
static float  swr_last = 1.0f;
static uint32_t last_clock;
static txpr_reason_t pending;          /* to show at the next tick */
static _Bool  shown;                   /* one text per PTT press */
static _Bool  stepped;                 /* power stepped down in this transmission */
static uint8_t saved_level;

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
    if (r != TXPR_OK && !shown)
    {
        pending = r;
    }
    return (int)r;
}

void Pmr171TxProtect_SwrResult(float swr)
{
    swr_last = swr;
    swr_new = 1;
}

static void Pmr171TxProtect_PaOff(void)
{
    Board_SetPaBiasValue(0);              // RadioManagement_DisablePaBias (static there); UHSDR drives one DAC channel
    Board_EnableTXSignalPath(false);      // UHSDR's TX enable (PB1 and PA9 are not driven by this image)
    (void)expander_set_bit(&pmr171_expanders, 2, 3, 0);
    (void)expander_set_bit(&pmr171_expanders, 2, 4, 0);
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

const char *Pmr171TxProtect_Tick(void)
{
    txpr_t *p = Pmr171TxProtect_State();
    const uint32_t now = ts.sysclock;   // 10 ms units
    uint32_t dt = (now - last_clock) * 10u;
    last_clock = now;
    if (dt > 1000u)
    {
        dt = 1000u;
    }

    int16_t temp_c = 0;
    const uint32_t freq = RadioManagement_GetTXDialFrequency();
    txpr_in_t in = {
        .keyed = ts.txrx_mode == TRX_MODE_TX,
        .ptt_held = Board_PttDahLinePressed() || CatDriver_CatPttActive(),
        .swr_new = swr_new,
        .swr = swr_last,
        .swr_scan = 0,                  // the VSWR scan job sets this
        .temp_known = Pmr171Meters_PaTempC(&temp_c) != 0,
        .temp_c = temp_c,
        .bat_known = 1,                 // 0 until read: out of range, refused
        .bat_10mv = pwmt.voltage,
        .freq_hz = freq,
        .swr_threshold = ts.vswr_protection_threshold,
        .tot_s = pmr171_tot_timer,
        .dt_ms = (uint16_t)dt,
    };
    swr_new = 0;

    txpr_out_t out;
    txpr_tick(p, &in, &out);

    if (out.pa_off)
    {
        Pmr171TxProtect_PaOff();
    }
    if (out.power_min && !stepped)
    {
        saved_level = ts.power_level;
        (void)RadioManagement_SetPowerLevel(RadioManagement_GetBand(freq), PA_LEVEL_MINIMAL);
        stepped = 1;
    }
    if (out.unkey)
    {
        Pmr171TxProtect_Unkey();
    }
    if (!in.keyed && stepped)
    {
        RadioManagement_SetPowerLevel(RadioManagement_GetBand(freq), saved_level);
        stepped = 0;
    }
    if (out.tripped != TXPR_OK)
    {
        pending = out.tripped;
        shown = 0;
    }
    if (!in.keyed && !in.ptt_held && pending == TXPR_OK)
    {
        shown = 0;
    }

    if (pending != TXPR_OK && !in.keyed)
    {
        const char *txt = txpr_text(pending);
        pending = TXPR_OK;
        shown = 1;
        return txt;
    }
    return NULL;
}

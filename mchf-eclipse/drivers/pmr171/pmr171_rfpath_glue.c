/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: receive filter switching glue (see pmr171_rfpath_glue.h).
 * Every write goes through expander_set, under the TX-side mask.
 */
#include "rfp_board.h"
#include "uhsdr_board.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_eepromcal_glue.h"
#define PMR171_DBM_STOCK_NOMINAL (-25)   /* the stock's default for id 379 (docs/reports/calib-format.md) */
#include "rfpath.h"
#include "rfp_exp4.h"
#include "bandfollow.h"

static rfp_state_t pmr171_rfpath;

static uint8_t rfpath_ready; /* 0: A not read yet, read again at the next call; 1: A read; 2: A not in the tables */
static uint8_t rfpath_a;

/* For an SWD read of the band path on tuning (docs/reports/expander-rx.md): the calls from
 * RadioManagement_SetHWFiltersForFrequency, the variant reads that failed, rfp_apply's last
 * result (0 OK, -1 none yet) and the frequency it was given; then the variant (docs/reports/rx-fix.md):
 * the row 0 read's state (rfpath_ready), A, the saved model and the model used (0xFF: none); then
 * (bandpath-fix) the frequency last applied with rfp_apply OK (0 none) and the receive LO's last
 * frequency (Pmr171Pll_Tune, 0 none); part 2: the signal's frequency for the dial in use
 * (RadioManagement_Pmr171SignalHz, each main-loop pass): diag flags the band path apart from it. */
volatile struct
{
    uint32_t calls;
    uint32_t variant_fails;
    int32_t last_apply;
    uint32_t last_hz;
    uint32_t variant;
    uint32_t applied_hz;
    uint32_t lo_hz;
    uint32_t signal_hz;
} pmr171_rfpath_diag = { 0, 0, -1, 0, 0xFF000000u, 0, 0, 0 };

static void Pmr171RfPath_Wait(void *ctx, unsigned ms)
{
    (void)ctx;
    HAL_Delay(ms);
}

static int Pmr171RfPath_Variant(rfp_variant_t *v)
{
    if (rfpath_ready == 0)
    {
        // row 0's inputs (0x26), as the stock; a failed read is not kept: the next call reads again
        const rfp_status_t r = rfp_variant_a_read(&pmr171_expanders, &rfpath_a);
        if (r == RFP_OK)
        {
            rfpath_ready = 1;
        }
        else if (r == RFP_BAD_VARIANT)
        {
            rfpath_ready = 2;
        }
        else
        {
            pmr171_rfpath_diag.variant_fails++;
        }
    }
    // a saved model outside 0-7 (the 0xFF older images saved as their default) gives the board found at start-up
    const int ok = rfpath_ready == 1
        && rfp_variant_for(rfpath_a, pmr171_rfpath_model, pmr171_board.model, v) == RFP_OK;
    pmr171_rfpath_diag.variant = (uint32_t)rfpath_ready | (uint32_t)rfpath_a << 8
        | (uint32_t)pmr171_rfpath_model << 16 | (uint32_t)(ok ? v->b : 0xFFu) << 24;
    return ok;
}

/* 1 with this unit's model and board variant (the hop glue's sets; declared there, rfp_variant_t being rfpath's) */
int Pmr171RfPath_GetVariant(rfp_variant_t *v);
int Pmr171RfPath_GetVariant(rfp_variant_t *v) { return Pmr171RfPath_Variant(v); }

int Pmr171RfPath_SetFrequency(uint32_t hz)
{
    rfp_variant_t v;
    rfp_target_t t;
    pmr171_rfpath_diag.calls++;
    pmr171_rfpath_diag.last_hz = hz;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    pmr171_rfpath_diag.applied_hz = 0; // part 3 (bandpath-review finding 2): a failed pulse can leave a half-switched LPF
    pmr171_rfpath_diag.last_apply = (int32_t)rfp_apply(&pmr171_rfpath, &t);
    pmr171_rfpath_diag.applied_hz = bpf_applied_hz(hz, pmr171_rfpath_diag.last_apply == (int32_t)RFP_OK); // bandpath-fix
    return pmr171_rfpath.changed;
}
uint32_t Pmr171RfPath_AppliedHz(void) { return pmr171_rfpath_diag.applied_hz; }
void Pmr171RfPath_NoteLo(uint32_t hz) { pmr171_rfpath_diag.lo_hz = hz; }
void Pmr171RfPath_NoteSignal(uint32_t hz) { pmr171_rfpath_diag.signal_hz = hz; }

int Pmr171RfPath_WouldSwitch(uint32_t hz)
{
    rfp_variant_t v;
    rfp_target_t t;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    return rfp_would_change(&pmr171_rfpath, &t);
}

/* tx-dots: the exp 2 band bits the last receive frequency set wrote, TXSW_EXP2(mask, value) (txswitch.h); -1 none
 * yet. The unkey writes them again after it drops bits 3 and 4 (Pmr171TxSwitch_UnkeyOps). */
int pmr171_rfpath_exp2_rx = -1;

void Pmr171RfPath_Exp4Rx(uint32_t hz)
{
    rfp_variant_t v;
    uint16_t mask, value;
    if (!Pmr171RfPath_Variant(&v))
    {
        return;
    }
    if (rfp_exp4_rx(hz, &v, &mask, &value) == RFP_OK)
    {
        expander_set(&pmr171_expanders, 4, mask, value);
    }
    // expander 2 bits 3-4 (bits 1-4 on model 3), as the stock's frequency set (docs/reports/rx-bandsel.md)
    if (rfp_exp2_rx(hz, &v, &mask, &value) == RFP_OK)
    {
        pmr171_rfpath_exp2_rx = (int)(((unsigned)mask << 8) | value);
        expander_set(&pmr171_expanders, 2, mask, value);
    }
}

void Pmr171RfPath_Init(void)
{
    rfp_init(&pmr171_rfpath, &pmr171_expanders, Pmr171RfPath_Wait, NULL); // after Pmr171Expander_Init
    pmr171_rfpath_switch = Pmr171RfPath_SetFrequency;
    pmr171_rfpath_would_switch = Pmr171RfPath_WouldSwitch;
}

int Pmr171RfPath_Selection(uint32_t hz, uint8_t *bpf_entry, uint8_t *lpf)
{
    rfp_variant_t v;
    rfp_target_t t;
    if (!Pmr171RfPath_Variant(&v) || rfp_target(hz, &v, 0, &t) != RFP_OK)
    {
        return 0;
    }
    *bpf_entry = t.bpf_entry;
    *lpf = t.lpf; /* RFP_LPF_LEAVE (0xFF) above 108 MHz */
    return 1;
}

uint8_t Pmr171RfPath_LowPass(void)
{
    return rfp_lpf_setting(&pmr171_rfpath);
}

/* smeter-fix: dB added to UHSDR's S-meter constant (ui_spectrum.c, slope 19.8 and -225, measured on the mcHF), by model
 * identity 0-7. The PMR-171's front end has about 12 dB more gain: with no antenna test.6 read S3 (-109 dBm) at 7.1 MHz
 * where a sound receiver reads S0-S1 (-121 or less), the owner, 7 Dec 2026. The other models copy it until measured. */
static const int8_t dbm_offset[8] = { -12, -12, -12, -12, -12, -12, -12, -12 };
int32_t Pmr171RfPath_DbmOffset(void);
int32_t Pmr171RfPath_DbmOffset(void)
{
    const unsigned m = (unsigned)pmr171_board.model;
    const int32_t off = m < 8 ? dbm_offset[m] : -12;
    /* -12 was measured with ts.dbm_constant at UHSDR's 0. The import sets it to the unit's own
     * dBm calibration (id 379), which the stock centres on its default, -25: so the offset moves
     * by +25, the floor stays where it was at the nominal value and moves by the unit's own
     * difference from it (tx-enable report). */
    return Pmr171EepromCal_Loaded() ? off - PMR171_DBM_STOCK_NOMINAL : off;
}

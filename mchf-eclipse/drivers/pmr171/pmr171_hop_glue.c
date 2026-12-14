/* Receive hopping. The 1 ms SysTick drives the edges: dwells are 20 ms and more
 * (50 a second at most), so a retune lands under 1 ms after its edge, under 5 % of
 * the shortest dwell; no timer of its own is needed. Each retune writes only the
 * SPI4 PLL words (Pmr171Pll_Tune): the set is one hop cell (hop_set_build), so no
 * relay, band-pass or expander write changes, and the rfpath is not called. */
#include "uhsdr_board.h"     /* first: UHSDR's own bool and the chip family */
#include "pmr171_hop_glue.h"
#include <string.h>
#include "audio_driver.h"
#include "radio_management.h"
#include "pmr171_pll_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_oproto_glue.h"
#include "hoprun.h"            /* UHSDR headers before the firmware ones, which take <stdbool.h> */
#include "keyslot.h"
#include "oproto.h"
#include "pmr171_crypt_glue.h"     /* after hopsync.h: Pmr171Crypt_Clock */
#include "uiapps.h"                /* ua_hop_t: the HFSS app's screen */

uint8_t  pmr171_hop_on = 0, pmr171_hop_set = HOP_SET_RANGE, pmr171_hop_rate = HOP_DEF_RATE;
uint8_t  pmr171_hop_pattern = HOP_PAT_KEYED, pmr171_hop_time = HOP_TIME_AUTO;
uint32_t pmr171_hop_start = 0, pmr171_hop_end = 0;
uint16_t pmr171_hop_step = HOP_DEF_STEP_KHZ, pmr171_hop_mem_first = 1, pmr171_hop_mem_last = 10, pmr171_hop_hold = HOP_DEF_HOLD_S;
volatile pmr171_hop_diag_t pmr171_hop_diag;

int Pmr171RfPath_GetVariant(rfp_variant_t *v);   /* pmr171_rfpath_glue.c */

static hop_set_t set;
static hop_t hop;
static hoprun_t run;
static uint8_t rkey[32];
static uint16_t rdv, kid;
static volatile uint8_t running, retuned;
volatile uint8_t pmr171_hop_mute;              /* the hop's own mute: UHSDR's ts.audio_dac_muting_flag is never touched */
static uint8_t pend_rx;                         /* Hop set on in TX: started by Poll back in receive */
static volatile int32_t lo_off;                 /* UHSDR's dial-to-LO offset in RX (translate, CW offset, RIT), added to each cell */
static const char *note;

#define PMR171_HOP_IRQn        CEC_IRQn         /* a spare vector: see PMR171_HOP_IRQHandler */
#define PMR171_HOP_IRQHandler  CEC_IRQHandler
void PMR171_HOP_IRQHandler(void);

static void wipe(void *p, size_t n) { volatile uint8_t *v = p; while (n--) *v++ = 0; }

static void stop(void)
{
    if (!running) return;
    running = 0;                                /* the ISR checks it first */
    if (retuned && ts.txrx_mode == TRX_MODE_RX) {   /* back to the dial's tune frequency; never in transmit */
        const uint32_t t = RadioManagement_Dial2TuneFrequency(df.tune_new, TRX_MODE_RX);
        RadioManagement_SetHWFiltersForTune(RadioManagement_Pmr171SignalHz(df.tune_new, TRX_MODE_RX)); /* bandpath-fix: by the signal */
        Pmr171Pll_Tune(t);
    }
    pmr171_hop_mute = 0;
    retuned = 0;
    hop_end(&hop);
    wipe(rkey, sizeof rkey);
}

void Pmr171Hop_Changed(void)
{
    stop();
    note = NULL;
    pend_rx = 0;
    hs_clock_t *c = Pmr171Crypt_Clock();       /* Hop time and Hop hold into the clock (hs_init's fields; a fix is kept) */
    __disable_irq();
    c->mode = pmr171_hop_time;
    c->hold_s = pmr171_hop_hold;
    if (hop_rate_ok(pmr171_hop_rate)) c->rate = pmr171_hop_rate;
    __enable_irq();
    if (!pmr171_hop_on) return;
    if (ts.txrx_mode != TRX_MODE_RX) { pend_rx = 1; return; }   /* no retune in TX: start in receive */
    hop_settings_t s;
    hop_settings_default(&s, df.tune_new);
    s.on = 1; s.set = pmr171_hop_set; s.step_khz = pmr171_hop_step;
    if (pmr171_hop_start) s.start_hz = pmr171_hop_start;
    s.end_hz = pmr171_hop_end ? pmr171_hop_end : s.start_hz + HOP_DEF_STEPS * (uint32_t)s.step_khz * 1000u;
    s.mem_first = pmr171_hop_mem_first; s.mem_last = pmr171_hop_mem_last;
    s.rate = pmr171_hop_rate; s.pattern = pmr171_hop_pattern; s.time = pmr171_hop_time; s.hold_s = pmr171_hop_hold;
    hop_err_t e = hop_settings_validate(&s);
    if (e == HOP_OK && s.set == HOP_SET_MEMORIES) { note = "MEMORIES: NOT YET"; pmr171_hop_on = 0; return; }
    rfp_variant_t v;
    txp_settings_t txs;
    uint32_t bad = 0;
    if (e == HOP_OK && !Pmr171RfPath_GetVariant(&v)) e = HOP_ERR_VARIANT;
    Pmr171TxPolicy_GetSettings(&txs);
    if (e == HOP_OK) e = hop_set_build(&set, &s, NULL, &v, &txs, Pmr171TxPolicy_Mode(ts.dmod_mode), &bad);
    uint8_t m[32];
    struct keyslot_info ki;
    if (e == HOP_OK && keyslot_load(Pmr171Crypt_Io(), pmr171_crypt_slot, m, &ki) != KEYSLOT_OK) e = HOP_ERR_KEY;   /* keyslot-fix: setting 1-4, slot 0-3 */
    if (e == HOP_OK) e = hop_begin(&hop, &set, s.pattern, m);
    if (e == HOP_OK && hs_rendezvous(m, set.n, rkey, &rdv) != 0) { hop_end(&hop); e = HOP_ERR_KEY; }
    wipe(m, sizeof m);
    if (e != HOP_OK) { note = hop_err_text(e); pmr171_hop_on = 0; return; }   /* Hop stays off */
    kid = ki.id;
    hoprun_init(&run, c, &hop, rdv);
    lo_off = (int32_t)(RadioManagement_Dial2TuneFrequency(df.tune_new, TRX_MODE_RX) - df.tune_new);
    HAL_NVIC_SetPriority(PMR171_HOP_IRQn, 15, 0);  /* the lowest, as PendSV: under audio DMA, the UARTs and SysTick */
    HAL_NVIC_EnableIRQ(PMR171_HOP_IRQn);
    running = 1;
}

const char *Pmr171Hop_Note(void) { return note; }

int Pmr171Hop_Running(void) { return running; } /* bandpath-fix: no side effect, unlike Pmr171Hop_DialTune */

int Pmr171Hop_DialTune(void)
{
    if (!running) return 0;
    const int32_t off = (int32_t)(RadioManagement_Dial2TuneFrequency(df.tune_new, TRX_MODE_RX) - df.tune_new);
    __disable_irq();
    if (off != lo_off) { lo_off = off; run.have = 0; }   /* a mode, CW offset or RIT change: the next tick retunes */
    __enable_irq();
    return 1;
}

/* The retune runs here, not in SysTick (priority 0): SysTick only pends this interrupt. CEC_IRQn is
 * HDMI-CEC's vector: no CEC on this board, the startup file's weak Default_Handler is the only other
 * definition, and nothing else in the image enables it or sets it pending. HAL_GetTick advances in here. */
void PMR171_HOP_IRQHandler(void)
{
    if (!running) return;
    if (ts.txrx_mode != TRX_MODE_RX) {          /* no PLL word in TX; the next receive tick retunes */
        run.have = 0;
        pmr171_hop_mute = 0;
        return;
    }
    const uint64_t now = Pmr171Crypt_TickUs();   /* the clock's own tick, so the anchors agree */
    hoprun_out_t o;
    hoprun_tick(&run, now, &o);
    if (o.retune) {
        if (Pmr171Pll_Busy()) {                 /* the main loop is mid-word on SPI4: the next tick */
            pmr171_hop_diag.deferred++;
            run.have = 0;
        } else {
            pmr171_hop_mute = 1;
            const uint32_t c0 = DWT->CYCCNT;
            Pmr171Pll_Tune((uint32_t)((int32_t)o.hz + lo_off));   /* heard on the cell, as UHSDR tunes the dial */
            const uint32_t dc = DWT->CYCCNT - c0;
            retuned = 1;
            volatile pmr171_hop_diag_t *d = &pmr171_hop_diag;
            if (d->retunes == 0 || dc < d->cyc_min) d->cyc_min = dc;
            if (dc > d->cyc_max) d->cyc_max = dc;
            d->cyc_sum += dc;
            d->retunes++;
            if (!o.parked) {
                const uint64_t dwell = (uint64_t)hop_dwell_ms(run.clk->rate) * 1000u;
                const uint64_t late = now + dwell - o.edge_tick;
                if (late > d->late_max_us && late < dwell) d->late_max_us = (uint32_t)late;
            }
        }
    }
    if (!o.mute) pmr171_hop_mute = 0;
}

void Pmr171Hop_Tick1ms(void)
{
    if (running) NVIC_SetPendingIRQ(PMR171_HOP_IRQn);
}

int Pmr171Hop_TxRefuse(void)
{
    if (!pmr171_hop_on) return 0;
    pmr171_hop_diag.ptt_refused++;
    return 1;
}

static uint32_t refused_at;                     /* HAL ms of the last refusal: the strip shows the reason 3 s */

void Pmr171Hop_Words(char *mark, size_t nm, char *amber, size_t na)
{
    static uint32_t seen;
    if (nm) mark[0] = 0;
    if (na) amber[0] = 0;
    if (pmr171_hop_diag.ptt_refused != seen) { seen = pmr171_hop_diag.ptt_refused; refused_at = HAL_GetTick() | 1u; }
    if (refused_at && HAL_GetTick() - refused_at < 3000u) { snprintf(amber, na, "%s", PMR171_HOP_TX_REASON); return; }
    refused_at = 0;
    if (!running) return;
    uint8_t t = 0, sy = 0;
    hs_hop_state(run.clk, Pmr171Crypt_TickUs(), &t, &sy);
    snprintf(mark, nm, "HOP %u%c", (unsigned)run.clk->rate, "-GAB-"[t < 4 ? t : 0]);
    if (!sy) snprintf(amber, na, "no sync");
}

static volatile uint8_t cat_req;               /* CAT 0x49: 0 none, 1 off, 2 on; the CAT byte paths may run outside the main loop */
void Pmr171Hop_Cat(uint8_t on) { cat_req = on ? 2u : 1u; }

void Pmr171Hop_Poll(int fresh)
{
    static uint8_t first = 1;
    static struct { uint8_t on, rate, time, synced; uint16_t n; uint32_t refused; } was;
    if (first) { first = 0; Pmr171Hop_Changed(); }      /* Hop on from the store: start after the config is read */
    if (pend_rx && ts.txrx_mode == TRX_MODE_RX) Pmr171Hop_Changed();   /* set on in TX: start now */
    const uint8_t cq = cat_req;
    cat_req = 0;
    if (cq && (cq == 1u || ts.txrx_mode == TRX_MODE_RX) && (cq == 2u) != (pmr171_hop_on != 0)) {
        pmr171_hop_on = cq == 2u;               /* the row changes as the HFSS app's key changes it */
        Pmr171Hop_Changed();
    }
    uint8_t t = 0, sy = 0;
    if (running) hs_hop_state(run.clk, Pmr171Crypt_TickUs(), &t, &sy);
    else hs_hop_state(Pmr171Crypt_Clock(), Pmr171Crypt_TickUs(), &t, &sy);
    const uint8_t on = running;
    const uint8_t rate = Pmr171Crypt_Clock()->rate;
    const uint16_t n = running ? set.n : 0;
    const uint32_t refused = running ? hop.refused : 0;
    if (!fresh && on == was.on && rate == was.rate && t == was.time && sy == was.synced && n == was.n && refused == was.refused) return;
    struct oproto_msg m;
    memset(&m, 0, sizeof m);
    m.type = OP_HOP_STATE;
    m.u.hop_state.on = on;
    m.u.hop_state.rate = rate;
    m.u.hop_state.n = n;
    m.u.hop_state.time = t;
    m.u.hop_state.synced = sy;
    m.u.hop_state.slot = on ? run.slot : 0;
    m.u.hop_state.refused = refused;            /* TX hops refused: none yet (no TX hops) */
    if (Pmr171Oproto_PushAll(&m) != 0) { was.on = on; was.rate = rate; was.time = t; was.synced = sy; was.n = n; was.refused = refused; }
}

_Static_assert((int)UA_HS_NONE == (int)HS_NONE && (int)UA_HS_SYNCED == (int)HS_SYNCED && (int)UA_HS_HOLD == (int)HS_HOLD
               && (int)UA_HS_PARKED == (int)HS_PARKED, "ua_hop sync");   /* ints: two enums compared warn */
_Static_assert((int)UA_HSRC_NONE == (int)HS_SRC_NONE && (int)UA_HSRC_GPS == (int)HS_SRC_GPS && (int)UA_HSRC_APP == (int)HS_SRC_APP
               && (int)UA_HSRC_BURST == (int)HS_SRC_BURST && (int)UA_HSRC_OWN == (int)HS_SRC_OWN, "ua_hop source");

void Pmr171Hop_Screen(struct ua_hop *h)
{
    memset(h, 0, sizeof *h);
    h->on = pmr171_hop_on;
    h->set = pmr171_hop_set;
    h->step_khz = pmr171_hop_step;
    h->start_hz = pmr171_hop_start ? pmr171_hop_start : df.tune_new;   /* as Pmr171Hop_Changed puts them in */
    h->end_hz = pmr171_hop_end ? pmr171_hop_end : h->start_hz + HOP_DEF_STEPS * (uint32_t)pmr171_hop_step * 1000u;
    h->mem_first = pmr171_hop_mem_first;
    h->mem_last = pmr171_hop_mem_last;
    h->rate = pmr171_hop_rate;
    h->pattern = pmr171_hop_pattern;
    h->time = pmr171_hop_time;
    h->key_slot = pmr171_crypt_slot;
    h->note = note;
    const uint64_t now = Pmr171Crypt_TickUs();
    const hs_clock_t *c = running ? run.clk : Pmr171Crypt_Clock();
    h->sync = (uint8_t)hs_state(c, now);
    h->src = hs_src_now(c, now);
    if (running)
    {
        h->running = 1;
        h->n = set.n;
        h->key_ok = 1;
        h->key_id = kid;
        __disable_irq();                        /* the retune interrupt moves these */
        const uint8_t have = run.have, parked = run.parked;
        const uint16_t ch = run.ch;
        __enable_irq();
        h->parked = parked;
        if (have && ch < set.n) { h->ch = ch; h->hz = set.hz[ch]; }
        h->refused = hop.refused;
        h->rate = c->rate;
    }
    else
    {
        struct keyslot_info ki;
        if (keyslot_info(Pmr171Crypt_Io(), keyslot_index(pmr171_crypt_slot), &ki) == 0 && ki.present) { h->key_ok = 1; h->key_id = ki.id; }
    }
}

const char *Pmr171Hop_Ui(int what)
{
    if (what == UA_HOP_SET) pmr171_hop_set = pmr171_hop_set ? 0 : 1;
    else pmr171_hop_on = pmr171_hop_on ? 0 : 1;
    Pmr171Hop_Changed();
    return Pmr171Hop_Note();
}

void Pmr171Hop_FrameRx(const uint8_t *f, uint16_t n)
{
    if (!running || run.ch != rdv) return;      /* receive only: bursts heard on the rendezvous channel */
    const uint64_t now = Pmr171Crypt_TickUs();
    __disable_irq();
    (void)hs_burst_rx(run.clk, rkey, kid, f, n, now);
    __enable_irq();
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the open protocol on USB (pmr171_oproto_glue.h). */
#include "uhsdr_board.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_uikeys_glue.h"   /* dial-fix */
#include "pmr171_tuner_glue.h"
#include "pmr171_aprs_glue.h"
#include "pmr171_gps_glue.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_fwupdate_glue.h"
#include "pmr171_nb.h"
#include "pmr171_lmsnr.h"
#include "pmr171_notch.h"
#include "pmr171_version.h"
#include "usb_device.h"
#include "audio_driver.h"
#include "audio_filter.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "ui_spectrum.h"
#include "ui_lcd_hy28.h"
#include "pmr171_font.h"
#include "uhsdr_keypad.h"
#include "pmr171_cat_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_meters_glue.h"
#ifndef PMR171_RX_ONLY
#include "dac.h"                 /* TX_STATE reads DAC1's two outputs back */
#include "pmr171_txswitch_glue.h"
#endif
#include "pmr171_js8_glue.h"   /* after UHSDR's headers: its <stdbool.h> would change their bool */
#include "oproto.h"
#include "cat_dispatch.h"   /* cat-modes: the mode rule CAT shares */
#include "keymsg.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_scope_glue.h"   /* Pmr171Scope_Overlay */
#include "pmr171_sat_glue.h"
#include "serupd.h"
#include "gps.h"                /* after UHSDR's headers: its <stdbool.h> would change their bool */
#include "rtsrule.h"
#include "opctl.h"
#include "kissport.h"
#include "memmap.h"
#include "pmr171_tune_glue.h"
#include "menuwalk.h"
#include "pmr171_menu_glue.h"
#include "pmr171_keys_glue.h"
#include "keys.h"
#include "pmr171_bt_glue.h"
#include "pmr171_dec_glue.h"
#include "pmr171_cwtext_glue.h"
#include "pmr171_koch_glue.h"
#include "pmr171_kbdrx_glue.h"
#include <string.h>

#define OP_RING        2048u      /* two whole frames */
#define OP_RESERVE     256u       /* CDC room a stream frame leaves for replies */
#define OP_NOTICE_MS   3000u      /* how long "control taken back" stays up */
#ifdef PMR171_RX_ONLY
#define OP_CAPS        0x1BAE4Fu  /* state, meters, PTT, spectrum; bit 6 memories, 9 channels, 10 settings, 11 keys, 13 FT8, 15 PACKET, 16 GPS, 17 JS8, 19 crypt, 20 hop (HOP_STATE, TIME_SET) */
#else
#define OP_CAPS        0x1FFE6Fu  /* and 5 text to send (TEXT_SEND: the CW keyer, RTTY, PSK), 12 the text queue (TEXT_STATE), 14 FT8 sending, 18 JS8 sending */
#endif
#define LK_HOLD_MS     5000u      /* a link's held key is let go after this */
#define OP_KEY_ALLOW   BUTTON_STEPP_PRESSED   /* RIGHT */
#define OP_KEY_REFUSE  BUTTON_STEPM_PRESSED   /* LEFT */

static volatile uint8_t  op_buf[OP_RING];
/* bit i: bytes were dropped at a full ring just before op_buf[i]; set by the interrupt at the free
 * slot op_head, cleared by the main loop (interrupts off) when it reaches that slot */
static volatile uint8_t  op_gap[OP_RING / 8u];
static volatile uint32_t op_overflows;      /* USB packets cut at a full ring */
static volatile uint32_t op_head, op_tail;
static volatile bool     op_open;          /* one of our frames is open: every packet is ours */
static struct rtsrule     rts;              /* fed by the USB interrupt; HELLO and close with it masked */
static CdcVcp_CtrlLines_t rts_view;
static bool inited, was_connected;
static bool pass_due = true;               /* review-pf2b: pass_begin once a main-loop pass (Pmr171Oproto_PassStart) */
static volatile uint32_t op_lines;          /* DTR changes, counted where the line state arrives */
static volatile uint32_t op_rx_ms;          /* when the last packet of ours arrived */
static bool     op_dtr;                     /* the last request's DTR (interrupt) */
static uint8_t  shown_what;                 /* on the panel: 0 nothing, 1 the prompt, 2 the notice */
static bool     notice;
static uint32_t panel_ms, notice_ms;
static bool     key_down, ptt_line;         /* a key held and the radio's PTT, as the last pass saw them */
static uint32_t key_down_ms;                /* when the last key press began */
static uint8_t  lk_code = KEYS_NONE;        /* the stock key code the link holds down */
static uint32_t lk_until;                   /* when it is let go: a press's length or a hold's 5 s */
static int32_t  lk_turn;                    /* encoder steps from the link, not yet taken */

static uint8_t  spec_src[OPROTO_SRC_POINTS], spec_out[OPROTO_SRC_POINTS];

/* One per port, 0 USB and 1 Bluetooth: each its own decoder, session, access and streams;
 * opctl_share lets one at a time hold control.  P is the port being served: set at each
 * main-loop entry, never read by the USB interrupt (it uses ports[0] by name). */
#define OP_PORTS 2
struct op_port {
    struct oproto_link link;
    struct oproto_keydone kd;               /* link-keys: a KEY_DONE held until its key has acted */
    struct opctl ctl;
    char client[OPROTO_NAME_MAX + 1];
    bool settings_on;                       /* this session read the menu or a setting: pushes go */
    bool ft8_on;                            /* this session sent an FT8 command: FT8_LIST pushes go */
    struct { uint8_t rate; uint16_t points; uint32_t last_ms; } sub[OPS_GPS + 1];
    bool gps_once;                          /* a SUBSCRIBE to stream 6: one GPS at once */
    struct oproto_state last_state;
    bool state_due;
    uint16_t spec_frame;
    uint8_t work;                           /* frames handled this pass (MW_PASS_FRAMES) */
    bool held_on;                           /* a frame decoded past the cap: first on the next pass */
    uint8_t held_seq;
    struct oproto_msg held;
    struct oproto_pager chan_pg;            /* CHAN_READ's reply, as the port has room (link-fix) */
};
static struct op_port *set_port;            /* the port whose SET_VALUE goes on over passes */
static uint8_t set_seq, set_type;           /* the SET_VALUE or SET_STEP in progress */
static struct op_port ports[OP_PORTS];
uint8_t pmr171_usb_control = OPCTL_USB_DEFAULT;   /* usb-control: the store sets it (EEPROM_PMR171_USB_CONTROL) */
static const struct opctl *const port_ctl[OP_PORTS] = { &ports[0].ctl, &ports[1].ctl };
static struct op_port *P = &ports[0];
static struct op_port *shown_port, *notice_port = &ports[0];   /* whose prompt or notice is up */
static struct kiss_port kp[OP_PORTS];       /* KISS on each port, split from ours and the A5 CAT (kissport.h) */
static uint32_t kiss_refused, kiss_out_drops;
static uint32_t bt_drops, bt_rx_ms;         /* Bluetooth's drops (as op_lines) and its last byte of ours */

/* A KISS data frame from a port: to the APRS send, which the KISS TNC setting gates; KISS has no reply */
static void kiss_rx(void *ctx, const uint8_t *f, size_t n)
{
    if (Pmr171Aprs_SendKiss(ctx == &ports[1] ? 1 : 0, f, n > 0xFFFFu ? 0xFFFFu : (uint16_t)n) != 0)
        kiss_refused++;
}
static void kiss_access(struct kiss_port *k)
{
    if (!k->set_new) return;
    k->set_new = false;
    Pmr171Aprs_KissAccess(&k->seen);
}

/* ---- USB interrupt ---------------------------------------------------- */
int Pmr171Oproto_UsbReceive(const uint8_t *buf, uint32_t len)
{
    if (len == 0)
        return 0;
    /* While no frame of ours is open the main loop doesn't touch the decoder,
     * so its idle state is safe to read here. */
    /* Once a HELLO claimed the port, every packet is ours until DTR falls (protocol.md 1). */
    /* KISS likewise: kp[0] is only changed by the main loop while op_open. */
    if (!op_open && !rts.hello && !oproto_link_wants(&ports[0].link, buf, len, HAL_GetTick())
        && !kiss_port_wants(&kp[0], buf, len, HAL_GetTick()))
        return 0;
    op_open = true;
    for (uint32_t i = 0; i < len; i++) {
        const uint32_t next = (op_head + 1u) % OP_RING;
        if (next == op_tail) {              /* full: our decoder's CRC drops its frame; KISS has none, */
            op_gap[op_head >> 3] |= (uint8_t)(1u << (op_head & 7u));   /* so its frame is cut at the gap */
            op_overflows++;
            break;
        }
        op_buf[op_head] = buf[i];
        op_head = next;
    }
    op_rx_ms = HAL_GetTick();               /* the keep-alive and the idle timeout count from here */
    return 1;
}

void Pmr171Oproto_UsbLines(uint16_t wValue)
{
    const bool dtr = (wValue & 1u) != 0;
    if (dtr != op_dtr) {                    /* a close and reopen between two passes still counts */
        op_dtr = dtr;
        op_lines++;
    }
    (void)rtsrule_lines(&rts, dtr, (wValue & 2u) != 0, HAL_GetTick());
}

CdcVcp_CtrlLines_t *Pmr171Oproto_RtsLines(void)
{
    rts_view.dtr = cdcvcp_ctrllines.dtr;
    rts_view.rts = rtsrule_keyed(&rts) ? 1 : 0;
    return &rts_view;
}

int Pmr171Oproto_PttActive(void)    { return ports[0].ctl.ptt || ports[1].ctl.ptt; }

/* The serial update in the running app (docs/serial-update.md §4): UPDATE_GET's hash, a pass at a time */
static su_hash_t upd_hash;
static int upd_hash_port;
static uint8_t upd_hash_seq;

static const uint8_t *upd_flash_at(void *c, uint32_t off, uint32_t len) { (void)c; (void)len; return (const uint8_t *)(FW_APP_BASE + off); }

static void upd_state_to(int port, int seq, uint8_t state, uint8_t reason, uint32_t size, const uint8_t *sha)
{
    if (port < 0 || port >= OP_PORTS) return;
    struct oproto_msg a = { .type = OP_UPDATE_STATE };
    a.u.upd_state.state = state; a.u.upd_state.reason = reason; a.u.upd_state.size = size;
    if (sha) memcpy(a.u.upd_state.sha256, sha, 32);
    oproto_link_send(&ports[port].link, &a, seq);
}

void Pmr171Oproto_UpdateState(int port, uint8_t state, uint8_t reason) { upd_state_to(port, -1, state, reason, 0, NULL); }

static void upd_hash_poll(void)
{
    uint8_t out[32];
    if (upd_hash.busy && su_hash_step(&upd_hash, upd_flash_at, NULL, SU_HASH_STEP, out) == 1)
        upd_state_to(upd_hash_port, upd_hash_seq, OPROTO_UPD_IDLE, 0, upd_hash.size, out);
}
static int menu_port = -1;               /* the port changing a menu row right now */
int Pmr171Oproto_MenuPort(void) { return menu_port; }
static int text_port = -1;   /* mode-row-push: the port whose SET_TEXT runs now */
int Pmr171Oproto_AskPort(void) { return menu_port >= 0 ? menu_port : text_port; }
int Pmr171Oproto_InControl(int port) { return inited && port >= 0 && port < OP_PORTS && ports[port].link.hello && ports[port].ctl.access == OPA_CONTROL; }
int Pmr171Oproto_PortClaimed(void)  { return rts.hello; }

/* ---- sending: never waits ---------------------------------------------- */
static uint32_t cdc_room(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED ? CDC_Tx_Free() : 0;
}

/* Bluetooth's room: its transmit ring; USB's: the CDC buffer. */
static uint32_t port_room(void)
{
    return P == &ports[1] ? Pmr171Bt_TxFree() : cdc_room();
}

static void link_send(void *ctx, const uint8_t *frame, size_t n)
{
    if (ctx == &ports[1]) {
        (void)Pmr171Bt_Send(frame, (uint32_t)n);   /* whole or not at all */
        return;
    }
    if (n <= cdc_room())                    /* a reply that can't fit would overwrite the ring */
        CDC_Transmit_FS((uint8_t *)frame, (uint16_t)n);
}

/* The port's room, so oproto_link_send says when a frame didn't go (link-fix). */
static size_t link_room(void *ctx)
{
    return ctx == &ports[1] ? Pmr171Bt_TxFree() : cdc_room();
}

/* A stream frame goes only when it fits with room left for replies. */
static bool stream_fits(size_t n)
{
    return port_room() >= n + OP_RESERVE;
}

/* CHAN_READ's frames (link-fix): one CHAN at a time, built when the port has room for it. */
static uint8_t chan_buf[OPROTO_PAYLOAD_MAX];
static bool chan_item(void *ctx, uint16_t i, struct oproto_msg *m)
{
    const struct oproto_link *l = &((struct op_port *)ctx)->link;
    const size_t cap = l->client_max > 2u && l->client_max - 2u < sizeof chan_buf ? l->client_max - 2u : sizeof chan_buf;
    return memmap_chan_get(i, chan_buf, cap, m) == OPE_OK;
}
static void chan_last(void *ctx, uint16_t end, struct oproto_msg *m)
{
    (void)ctx;
    m->type = OP_CHAN_END;
    m->u.chan_end.next = end;
}

/* CHAN_INFO and CHAN_SET: this model's receive range (the tuning table, keyed by the model). */
static struct memmap_chan_limits chan_limits(void)
{
    const rfp_tune_limits_t t = Pmr171Tune_Limits();
    struct memmap_chan_limits lim;
    memset(&lim, 0, sizeof lim);
    lim.n_ranges = 1;
    lim.range[0].lo_hz = t.lo_hz;
    lim.range[0].hi_hz = t.hi_hz;
    return lim;
}

static void send_error(uint8_t code, uint8_t type, uint8_t seq)
{
    struct oproto_msg e = { .type = OP_ERROR };
    e.u.error.code = code; e.u.error.about_type = type; e.u.error.about_seq = seq;
    oproto_link_send(&P->link, &e, seq);
}

void Pmr171Oproto_SendError(int port, uint8_t code, uint8_t type, uint8_t seq)
{
    if (!inited || port < 0 || port >= OP_PORTS || !ports[port].link.hello) return;
    struct oproto_msg e = { .type = OP_ERROR };
    e.u.error.code = code; e.u.error.about_type = type; e.u.error.about_seq = seq;
    oproto_link_send(&ports[port].link, &e, seq);
}

/* ---- state, through UHSDR's own fields and calls --------------------------- */
static uint32_t freq_delta(void)
{
    if (ts.xlat == 0 && ts.tx_audio_source == TX_AUDIO_DIGIQ)
        return (uint32_t)AudioDriver_GetTranslateFreq();
    return 0;
}

static VfoReg *other_vfo(void)
{
    return &vfo[is_vfo_b() ? VFO_A : VFO_B].band[ts.band->band_mode];
}

static uint8_t mode_out(void)
{   /* cat-modes: by the shared rule; DIGI's side as 6 (LSB) or 7, as STATE_SET takes it */
    struct cat_rsel s;
    Pmr171Cat_ModeNow(ts.dmod_mode, &s);
    return cat_rsel_to_link(&s);
}

int32_t Pmr171UiKeys_XitHz(void);   /* pmr171_uikeys_glue.c (dead-keys) */
static void fill_state(struct oproto_state *s)
{
    memset(s, 0, sizeof *s);
    s->rx_hz = df.tune_new + freq_delta();
    s->tx_hz = is_splitmode() ? other_vfo()->dial_value : s->rx_hz;
    s->mode = mode_out();
    s->flags = (ts.txrx_mode == TRX_MODE_TX ? 1u : 0u) | (is_splitmode() ? 2u : 0u)
             | (is_vfo_b() ? 4u : 0u) | (RadioManagement_IsTxDisabled() ? 8u : 0u)
             | (pmr171_region_lock ? 16u : 0u);
    if (ts.filter_path < AUDIO_FILTER_PATH_NUM)
        s->filter_hz = FilterInfo[FilterPathInfo[ts.filter_path].filter_select_id].width;
    s->power_dw = ts.power > 0 ? (uint16_t)(ts.power / 100) : 0;
    s->power_step = RadioManagement_PowerStepSet();   /* power-steps (1.6): the step set, 0 not steps */
    s->rit_hz = (int16_t)(ts.rit_value * 20);          /* vfo-keep: as RadioManagement adds it on receive */
    s->xit_hz = (int16_t)Pmr171UiKeys_XitHz();         /* vfo-keep: R/X's XIT, added at key-up */
}

static void send_state(int seq)
{
    struct oproto_msg m = { .type = OP_STATE };
    fill_state(&m.u.state);
    P->last_state = m.u.state;
    oproto_link_send(&P->link, &m, seq);
}

/* ---- the radio's side of opctl --------------------------------------------- */
static uint8_t tx_policy(void *ctx, uint32_t hz)
{
    (void)ctx;
    return (uint8_t)Pmr171TxPolicy_Check(hz, ts.dmod_mode);
}

static uint8_t tx_protect(void *ctx)
{
    (void)ctx;
    return (uint8_t)Pmr171TxProtect_KeyUp();
}

static void radio(struct opctl_radio *r)
{
    r->tx = ts.txrx_mode == TRX_MODE_TX;
    r->tx_req = ts.ptt_req;
    r->tx_disabled = RadioManagement_IsTxDisabled();
    r->split = is_splitmode();
    r->rx_hz = df.tune_new;
    r->tx_hz = other_vfo()->dial_value;
    r->policy = tx_policy;
    r->protect = tx_protect;
    r->ctx = NULL;
}

static void run(uint8_t tx)
{
    if (tx == OPCTL_TX_ON) {
        Pmr171Ptt_Press();                   /* a link's PTT stops any automatic send first */
        RadioManagement_Request_TxOn();      /* the TX check again, in RadioManagement_SwitchTxRx */
    } else if (tx == OPCTL_TX_OFF)
        RadioManagement_Request_TxOff();
}

/* The nearest of UHSDR's filter paths for the mode, as the encoder would select it. */
static void set_filter(uint32_t hz)
{
    const uint16_t fmode = AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode);
    uint8_t best = 0;
    uint32_t best_d = UINT32_MAX;
    for (uint8_t p = 1; p < AUDIO_FILTER_PATH_NUM; p++) {   /* 0 is "none" in the path memory */
        if (!AudioFilter_IsApplicableFilterPath(PATH_ALL_APPLICABLE, fmode, p))
            continue;
        const uint32_t w = FilterInfo[FilterPathInfo[p].filter_select_id].width;
        const uint32_t d = w > hz ? w - hz : hz - w;
        if (d < best_d) { best_d = d; best = p; }
    }
    if (best == 0 || best == ts.filter_path)
        return;
    ts.filter_path_mem[fmode][0] = best;    /* the path the chain takes as last used */
    AudioDriver_SetProcessingChain(ts.dmod_mode, false);
    UiDriver_UpdateDisplayAfterParamChange();
}

/* false: refused with an ERROR, nothing changed */
static bool set_state(const struct oproto_msg *m, uint8_t seq)
{
    const uint8_t mask = m->u.state_set.mask;
    const struct oproto_state *v = &m->u.state_set.v;
    struct opctl_radio r;
    radio(&r);
    if ((mask & (OPROTO_SET_RX | OPROTO_SET_TX)) && !opctl_may_retune(&P->ctl, &r)) {
        send_error(OPE_BUSY, m->type, seq);  /* never while keyed: TX would move past the key-up's check */
        return false;
    }
    if ((mask & OPROTO_SET_RX) && v->rx_hz > freq_delta())
        Pmr171UiKeys_TuneBand(v->rx_hz - freq_delta());   /* dial-fix: as a typed frequency, the band with it */
    if ((mask & OPROTO_SET_TX) && is_splitmode())
        other_vfo()->dial_value = v->tx_hz;             /* without split TX is RX */
    if (mask & OPROTO_SET_MODE) {
        struct cat_rsel s;   /* cat-modes: CAT 0x0A's rule: AM, NFM with the I/Q shift, USB/LSB not held to the auto side */
        Pmr171Cat_ModeNow(ts.dmod_mode, &s);
        if (ts.txrx_mode != TRX_MODE_TX && cat_rsel_from_link(v->mode, &s) && Pmr171Cat_ModeApply(&s, 1))
            UiDriver_UpdateDisplayAfterParamChange();
    }
    if ((mask & OPROTO_SET_FILTER) && ts.txrx_mode != TRX_MODE_TX)
        set_filter(v->filter_hz);           /* STATE answers with the path's own width */
    const int in_steps = RadioManagement_PowerLevels() != &mchf_power_levelsInfo;   /* tx-review-5 finding 5: by the table */
    if (mask & OPROTO_SET_STEP)   /* power-steps: held to 1-25; pa-panel: the setter the PA panel shares */
        (void)RadioManagement_SetPowerStep(v->power_step);
    if ((mask & OPROTO_SET_POWER) && !in_steps) {   /* power-steps: watts ignored in steps, by the table */
        uint32_t best = 0;
        int32_t best_d = INT32_MAX;
        for (uint32_t i = 0; i < mchf_power_levelsInfo.count; i++) {
            int32_t d = mchf_power_levelsInfo.levels[i].mW - (int32_t)v->power_dw * 100;
            if (d < 0) d = -d;
            if (d < best_d) { best_d = d; best = i; }
        }
        RadioManagement_SetPowerLevel(ts.band, (power_level_t)best);
    }
    return true;
}

/* ---- the operator's panel: the prompt, and the notice when control is taken back ---- */
#define OP_PANEL_ROWS 42   /* panel_draw's three lines, 14 rows apart */
static void panel_draw(uint8_t what, bool show, const struct op_port *p)
{
    char line[OPROTO_NAME_MAX + 24];
    const uint16_t x = sd.Slayout->full.x, y = sd.Slayout->full.y + 4, w = sd.Slayout->full.w;
    const uint16_t fg = show ? Yellow : Black;
/* each line centred over the scope in our font (legacy-fonts; UHSDR's 8x12 bold before), on black */
#define PANEL_LINE(dy, s, c) Pmr171Font_PrintCentered(x, (uint16_t)(y + (dy)), w, (s), (c), Black, P171_FONT_13)
    if (what == 3) {                        /* the Bluetooth mic's first PTT this connection */
        PANEL_LINE(0, "Allow the Bluetooth mic", fg);
        PANEL_LINE(14, "to transmit?", fg);
        PANEL_LINE(28, "RIGHT: allow   LEFT: refuse", show ? White : Black);
    } else if (what == 1) {
        strcpy(line, "Allow ");
        strcat(line, p->client[0] ? p->client : "a client");
        strcat(line, p == &ports[1] ? " on Bluetooth" : " on USB");
        PANEL_LINE(0, line, fg);
        PANEL_LINE(14, "to control and transmit?", fg);
        PANEL_LINE(28, "RIGHT: allow   LEFT: refuse", show ? White : Black);
    } else {
        PANEL_LINE(0, p == &ports[1] ? "Bluetooth control taken back" : "USB control taken back", fg);
        PANEL_LINE(14, "the link is listen-only", show ? White : Black);
    }
}
#undef PANEL_LINE

static void panel_poll(uint32_t now)
{
    if (notice && now - notice_ms >= OP_NOTICE_MS)
        notice = false;
    struct op_port *asking = NULL;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].ctl.prompt != OPCTL_PROMPT_NONE)
            asking = &ports[i];             /* one at a time (opctl_share) */
    const bool mic = !asking && Pmr171Bt_MicAsking();   /* a port's prompt first */
    const uint8_t want = asking ? 1 : mic ? 3 : notice ? 2 : 0;
    struct op_port *const who = asking ? asking : mic ? &ports[1] : notice_port;
    if (shown_what && (shown_what != want || shown_port != who)) {
        panel_draw(shown_what, false, shown_port);
        shown_what = 0;
        Pmr171Scope_Overlay(0, 0);   /* the prompt's rows back to the scope (the photos of 9 Dec: black boxes left) */
    }
    if (want && (shown_what != want || now - panel_ms >= 250u)) {   /* the scope draws over it */
        Pmr171Scope_Overlay(sd.Slayout->full.y + 4, sd.Slayout->full.y + 4 + OP_PANEL_ROWS);   /* the scope draws under it, not over it */
        panel_draw(want, true, who);
        shown_what = want;
        shown_port = who;
        panel_ms = now;
        if (want == 1 || want == 3)
            UiDriver_LcdBlankingStartTimer();   /* a dark screen lights when a prompt shows, and stays lit while it asks */
        if (want == 1)
            opctl_shown(&asking->ctl, now);  /* a key press must begin after this (opctl.h) */
        else if (want == 3)
            Pmr171Bt_MicShown(now);          /* the same guard (btmod.h) */
    }
}

/* A key for opctl; the panel says so when the operator took control back. */
static bool key_in(uint8_t key, uint32_t press_ms, bool hold, uint32_t now)
{
    bool any = false;
    for (int i = 0; i < OP_PORTS; i++) {    /* only one port can be asking or in control */
        bool used = false;
        P = &ports[i];
        const uint8_t was = P->ctl.access;
        const uint8_t tx = opctl_key(&P->ctl, &P->link, key, press_ms, hold, now, &used);
        if (tx == OPCTL_TX_OFF)
        {
            CatDriver_DropPtt();            /* a take-back: a CAT key-up ends with the link's */
        }
        run(tx);
        if (was == OPA_CONTROL && P->ctl.access == OPA_LISTEN) {
            notice = true;
            notice_ms = now;
            notice_port = P;
        }
        any = any || used;
    }
    return any;
}

int Pmr171Oproto_Key(uint32_t button)
{
    const uint8_t k = button == OP_KEY_ALLOW ? OPCTL_KEY_ALLOW : button == OP_KEY_REFUSE ? OPCTL_KEY_REFUSE : 0;
    if (!inited || k == 0)
        return 0;
    if (!Pmr171Keys_FromPanel(k == OPCTL_KEY_ALLOW ? KEY_RIGHT : KEY_LEFT))
        return 0;                           /* the link's own LEFT or RIGHT: a plain key, never the prompt's */
    const uint32_t now = HAL_GetTick();
    if (shown_what == 3)                    /* the mic's prompt is up, no port's */
        return Pmr171Bt_MicAnswer(k == OPCTL_KEY_ALLOW, key_down_ms, ks.press_hold, now) ? 1 : key_in(k, key_down_ms, ks.press_hold, now) ? 1 : 0;
    return key_in(k, key_down_ms, ks.press_hold, now) ? 1 : 0;
}

int Pmr171Oproto_LinkState(int port, const char **client)
{
    if (!inited || port < 0 || port >= OP_PORTS)
        return 0;
    const struct op_port *p = &ports[port];
    if (client)
        *client = p->client;
    return (p->link.hello ? 1 : 0) | (p->link.hello && p->ctl.access == OPA_CONTROL ? 2 : 0) |
           (p->ctl.prompt != OPCTL_PROMPT_NONE ? 4 : 0);
}

/* Our key glue's short press of RIGHT (allow) or LEFT: since ui-keys these keys reach UHSDR's
 * key handling (Pmr171Oproto_Key) no more. As there, only the panel's own press counts, never
 * a link's LEFT or RIGHT; the prompt's guard (OPCTL_KEY_GUARD_MS after it was drawn) is
 * checked against when the key glue saw the press begin. */
int Pmr171Oproto_PanelKey(int allow)
{
    const uint8_t k = allow ? OPCTL_KEY_ALLOW : OPCTL_KEY_REFUSE, code = allow ? KEY_RIGHT : KEY_LEFT;
    uint32_t began;
    if (!inited)
        return 0;
    if (!Pmr171Keys_FromPanel(code) || !Pmr171Keys_Began(code, &began))
        return 0;                           /* the link's own LEFT or RIGHT: a plain key, never the prompt's */
    const uint32_t now = HAL_GetTick();
    if (shown_what == 3)                    /* the mic's prompt is up, no port's */
        return Pmr171Bt_MicAnswer(allow, began, 0, now) ? 1 : key_in(k, began, false, now) ? 1 : 0;
    return key_in(k, began, false, now) ? 1 : 0;
}

/* A prompt is on the panel (a port's or the Bluetooth mic's): the key glue gives it the radio's
 * short RIGHT and LEFT before the menu, a mode's screen or the apps screens. */
int Pmr171Oproto_Asking(void)
{
    return inited && (shown_what == 1 || shown_what == 3);
}

void Pmr171Oproto_TxRefused(uint8_t txcheck)
{
    if (!inited)
        return;
    for (int i = 0; i < OP_PORTS; i++) {
        P = &ports[i];
        run(opctl_refused(&P->ctl, &P->link, txcheck, HAL_GetTick()));   /* nothing on a port not keyed */
    }
}

void Pmr171Oproto_TxRefusedAll(uint8_t txcheck, int listeners)
{
    if (!inited)
        return;
    for (int i = 0; i < OP_PORTS; i++) {
        P = &ports[i];
        if (P->ctl.ptt)
            run(opctl_refused(&P->ctl, &P->link, txcheck, HAL_GetTick()));
        else if (listeners && P->link.hello)   /* not keyed: told, nothing else changes */
            oproto_link_ptt_result(&P->link, -1, false, OPP_TX_CHECK, txcheck, HAL_GetTick());
    }
}

static void on_ptt_drop(void *ctx, struct oproto_link *l, uint8_t reason)
{
    (void)l;
    P = ctx;
    run(opctl_drop(&P->ctl, reason));
}

static void ctl_msg(struct oproto_link *l, uint8_t seq, const struct oproto_msg *m, uint32_t now)
{
    struct opctl_radio r;
    radio(&r);
    run(opctl_msg(&P->ctl, l, seq, m, &r, now));
}

/* ---- keys and settings from the link ---------------------------------------- */
/* KEY's ids (oproto.h) to the stock key codes the scan reports (firmware/keys). */
static int key_code(uint8_t k)
{
    if (k <= 9u) return KEY_DIGIT0 + k;
    switch (k) {
    case OPKEY_MODE: return KEY_MODE;   case OPKEY_BAND: return KEY_BAND;   case OPKEY_RF: return KEY_RF;
    case OPKEY_BW: return KEY_BW;       case OPKEY_AF: return KEY_AF;       case OPKEY_PA: return KEY_PA;
    case OPKEY_MENU: return KEY_MENU;   case OPKEY_UP: return KEY_UP;       case OPKEY_DOWN: return KEY_DOWN;
    case OPKEY_LEFT: return KEY_LEFT;   case OPKEY_RIGHT: return KEY_RIGHT;
    case OPKEY_KNOB: return KEY_KNOB;   /* dial-fix-2: the knob press, as the panel's */
    default: return -1;
    }
}

/* link-keys: the port's held KEY_DONE, sent now with its KEY's seq */
static void keydone_flush(struct op_port *pt)
{
    struct oproto_msg m;
    uint8_t seq;
    if (oproto_keydone_take(&pt->kd, &m, &seq))
        oproto_link_send(&pt->link, &m, seq);
}

/* link-keys: the port's held KEY_DONE has its key's effect behind it: the scan has given the
 * key's event and the key queue has applied it (review-fixes-2) */
static bool keydone_due_now(const struct op_port *pt)
{
    const uint8_t s = Pmr171Keys_LinkScan();
    return oproto_keydone_due(&pt->kd, lk_turn + Pmr171Keys_LinkStepsLeft(),
                              lk_code == KEYS_NONE && !(s & PMR171_LINK_BUSY), (s & PMR171_LINK_LONG) != 0,
                              Pmr171UiKeys_Queued());
}

static void link_keys_off(void)
{
    for (int i = 0; i < OP_PORTS; i++) {
        if (keydone_due_now(&ports[i])) {   /* its key has acted: KEY_DONE, not ERROR 7 (review-fixes-2) */
            keydone_flush(&ports[i]);
            continue;
        }
        struct oproto_msg m;                /* link-keys: a held KEY_DONE whose key was let go unused: ERROR 7 */
        uint8_t seq;
        if (oproto_keydone_take(&ports[i].kd, &m, &seq))
            Pmr171Oproto_SendError(i, 7u, OP_KEY, seq);
    }
    lk_code = KEYS_NONE;
    lk_turn = 0;
}

/* A HELLO on pt: the last session's held KEY_DONE has no one to go to, and goes unsent
 * (review-fixes-2); a port in control lets go of its key */
static void link_keys_hello(struct op_port *pt, bool control)
{
    struct oproto_msg m;
    uint8_t seq;
    (void)oproto_keydone_take(&pt->kd, &m, &seq);
    if (control)
        link_keys_off();
}

/* Each pass: a press's end or a hold's 5 s, the update's question and the end of control let
 * the link's key go; each KEY_DONE goes once its key has acted */
static void link_keys_poll(uint32_t now, bool held)
{
    if (lk_code != KEYS_NONE && (int32_t)(now - lk_until) >= 0)
        lk_code = KEYS_NONE;                /* a press's end, or a hold's 5 s */
    if (Pmr171Update_Up())
        link_keys_off();                    /* the update's question: a held link key is let go */
    if (!held)
        link_keys_off();                    /* control ended: let go now */
    for (int i = 0; i < OP_PORTS; i++)
        if (keydone_due_now(&ports[i]))
            keydone_flush(&ports[i]);
}

/* For the key scan (pmr171_keys_glue.c): the link's key as a pressed code, and its turns. */
uint32_t Pmr171Oproto_LinkKeys(void) { return lk_code == KEYS_NONE ? 0 : 1ul << lk_code; }
int32_t  Pmr171Oproto_LinkTurn(void) { const int32_t t = lk_turn; lk_turn = 0; return t; }

/* MENU_ITEMs and pushes go only with room left for replies; one reply always goes. */
static int menu_send(const struct oproto_msg *m, int seq)
{
    return port_room() >= 2u * OP_RESERVE && oproto_link_send(&P->link, m, seq);
}
/* Pushes: to each port whose session reads settings (one hash, so one pass for all). */
static int push_to(const struct oproto_msg *m, int seq, int but)
{
    struct op_port *const was = P;
    int sent = 0, any = 0;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].settings_on && i != but) {
            P = &ports[i];
            any = 1;
            sent |= menu_send(m, seq);
        }
    P = was;
    return any ? sent : 1;                  /* no port to send to: nothing owed */
}
static int push_send(const struct oproto_msg *m, int seq) { return push_to(m, seq, -1); }
static int push_but(const struct oproto_msg *m, int but) { return push_to(m, -1, but); }   /* mode-row-push */
/* FT8_LIST: to each port that sent an FT8 command or reads settings; -1 when none does,
 * else whether one took it */
int Pmr171Oproto_PushFt8(const struct oproto_msg *m)
{
    struct op_port *const was = P;
    int sent = 0, any = 0;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].ft8_on || ports[i].settings_on) {
            any = 1;
            P = &ports[i];
            sent |= menu_send(m, -1);
        }
    P = was;
    return any ? sent : -1;
}
/* CRYPT_STATE, HOP_STATE: to each session past HELLO; -1 when none, 0 when one had no room */
int Pmr171Oproto_PushAll(const struct oproto_msg *m)
{
    struct op_port *const was = P;
    int sent = 1, any = 0;
    for (int i = 0; i < OP_PORTS; i++)
        if (inited && ports[i].link.hello) {
            any = 1;
            P = &ports[i];
            if (port_room() < 2u * OP_RESERVE || oproto_link_offer(&P->link, m, -1) == OPL_NOT_SENT) sent = 0;
        }
    P = was;
    return any ? sent : -1;
}
/* DECODE (0x94) and PACKET (0x98) to each session that turned on settings or FT8; -1 when none */
int Pmr171Oproto_PushDecode(const struct oproto_msg *m)
{
    struct op_port *const was = P;
    int sent = 0, any = 0;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].ft8_on || ports[i].settings_on) {
            any = 1;
            P = &ports[i];
            /* a full link waits; a record bigger than this client takes is dropped for it (link.too_big) */
            sent |= port_room() >= 2u * OP_RESERVE && oproto_link_offer(&P->link, m, -1) != OPL_NOT_SENT;
        }
    P = was;
    return any ? sent : -1;
}
static int reply_send(const struct oproto_msg *m, int seq)
{
    return oproto_link_send(&P->link, m, seq);
}
static bool tx_busy(void)
{
    return ts.txrx_mode == TRX_MODE_TX || Pmr171Oproto_PttActive();
}

static void key_msg(struct oproto_link *l, uint8_t seq, const struct oproto_msg *m, uint32_t now)
{
    const uint8_t act = m->u.key.action;
    const int code = key_code(m->u.key.key);
    bool ok = true;
    if (m->u.key.key == OPKEY_ENCODER)
        ok = act == OPKA_TURN;
    else
        ok = code >= 0 && act != OPKA_TURN;
    if (!ok) { send_error(3u, m->type, seq); return; }
    if (Pmr171Update_Up()) {            /* the update's question: only the radio's own keys answer it */
        link_keys_off();
        send_error(7u, m->type, seq);
        return;
    }
    if (act == OPKA_TURN)
        lk_turn += m->u.key.steps;
    else if (act == OPKA_PRESS || act == OPKA_HOLD) {
        lk_code = (uint8_t)code;            /* down through the scan's own debounce and long press */
        lk_until = now + (act == OPKA_HOLD ? LK_HOLD_MS : keys_default_timing.debounce_ms + 100u);
    } else if (lk_code == (uint8_t)code)
        lk_code = KEYS_NONE;
    struct op_port *const pt = l == &ports[1].link ? &ports[1] : &ports[0];
    keydone_flush(pt);                      /* link-keys: an earlier KEY's answer goes first, as it stands */
    oproto_keydone_hold(&pt->kd, m->u.key.key, act, seq, now);   /* answered once applied (Pmr171Oproto_Poll) */
    if (act == OPKA_RELEASE && lk_code != KEYS_NONE && lk_code != (uint8_t)code)
        keydone_flush(pt);                  /* not the key the link holds: nothing to wait for (review-fixes-2) */
}

/* ---- messages -------------------------------------------------------------- */
/* FT8_STATE and FT8_TX to the port being served, as pushes */
static void ft8_push_state(void)
{
    struct oproto_msg a = { .type = OP_FT8_STATE };
    Pmr171Ft8_StateMsg(&a);
    oproto_link_send(&P->link, &a, -1);
    if (Pmr171Ft8_TxMsg(&a))
        oproto_link_send(&P->link, &a, -1);
#ifndef PMR171_RX_ONLY
    if (Pmr171Js8_TxMsg(&a))
        oproto_link_send(&P->link, &a, -1);
#endif
}

/* SAT_STATE (cap bit 25): to the port being served (after HELLO, on taking control) */
static void sat_push_here(void)
{
    static struct oproto_msg a;
    Pmr171Sat_State(&a);
    oproto_link_send(&P->link, &a, -1);
}

/* TUNER_STATE (cap bit 23): to the port being served (after HELLO, on taking control) */
static void tuner_push_here(void)
{
    struct oproto_msg a = { .type = OP_TUNER_STATE };
    if (Pmr171Tuner_State(&a.u.tuner_state.state, &a.u.tuner_state.band, &a.u.tuner_state.swr_x100,
                          &a.u.tuner_state.readings, &a.u.tuner_state.end))
        oproto_link_send(&P->link, &a, -1);
}

/* TUNER_STATE on a change: to every port with a session; -1 when none has one,
 * else whether each took it (room left for replies) */
int Pmr171Oproto_PushTuner(void)
{
    struct oproto_msg a = { .type = OP_TUNER_STATE };
    if (!inited || !Pmr171Tuner_State(&a.u.tuner_state.state, &a.u.tuner_state.band, &a.u.tuner_state.swr_x100,
                                      &a.u.tuner_state.readings, &a.u.tuner_state.end))
        return -1;
    struct op_port *const was = P;
    int open = 0, sent = 1;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].link.hello) {
            open = 1;
            P = &ports[i];
            sent &= menu_send(&a, -1) ? 1 : 0;
        }
    P = was;
    return open ? sent : -1;
}

/* SAT_STATE (cap bit 25) while tracking and on a change: to every port with a session; -1 when none
 * has one, else whether each took it */
int Pmr171Oproto_PushSat(void)
{
    static struct oproto_msg a;
    if (!inited) return -1;
    Pmr171Sat_State(&a);
    struct op_port *const was = P;
    int open = 0, sent = 1;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].link.hello) {
            open = 1;
            P = &ports[i];
            sent &= menu_send(&a, -1) ? 1 : 0;
        }
    P = was;
    return open ? sent : -1;
}

/* NOISE_STATE (cap bit 24): the noise tools as the DSP box shows them */
static void noise_state(struct oproto_msg *a)
{
    memset(a, 0, sizeof *a);
    a->type = OP_NOISE_STATE;
    const uint32_t d = ts.dsp.active;
    a->u.noise_state.flags = (uint8_t)(((d & DSP_NR_ENABLE) ? OPROTO_NOISE_NR : 0u)
        | ((ts.dsp.nb_setting > 0 && (d & DSP_NB_ENABLE)) ? OPROTO_NOISE_NB : 0u)    /* as audio_driver.c gates the blanker */
        | ((d & DSP_NOTCH_ENABLE) ? OPROTO_NOISE_AUTO_NOTCH : 0u) | ((d & DSP_MNOTCH_ENABLE) ? OPROTO_NOISE_NOTCH : 0u)
        | ((d & DSP_MPEAK_ENABLE) ? OPROTO_NOISE_TONE : 0u));
    a->u.noise_state.nr_type = pmr171_nr_type ? 1u : 0u;
    a->u.noise_state.nb_pulses = pmr171_nb_pulses;
    a->u.noise_state.notch_hz = (uint16_t)ts.dsp.notch_frequency;
    a->u.noise_state.notch_bw_hz = pmr171_notch_bw_hz;
}
/* to the port being served (after HELLO, on taking control) */
static void noise_push_here(void)
{
    struct oproto_msg a;
    noise_state(&a);
    oproto_link_send(&P->link, &a, -1);
}
/* on a change to every session, the pulse count alone at most once a second; a port with no room: next pass */
static void noise_poll(void)
{
    static struct oproto_msg was;
    static uint32_t sent_ms;
    if (!inited) return;
    struct oproto_msg a;
    noise_state(&a);
    const uint32_t now = HAL_GetTick();
    if (a.u.noise_state.flags == was.u.noise_state.flags && a.u.noise_state.nr_type == was.u.noise_state.nr_type
        && a.u.noise_state.notch_hz == was.u.noise_state.notch_hz && a.u.noise_state.notch_bw_hz == was.u.noise_state.notch_bw_hz
        && (a.u.noise_state.nb_pulses == was.u.noise_state.nb_pulses || now - sent_ms < 1000u)) return;
    if (Pmr171Oproto_PushAll(&a) != 0) { was = a; sent_ms = now; }
}

static void streams_off(void)
{
    memset(P->sub, 0, sizeof P->sub);
    P->gps_once = false;
}

static void on_msg(void *ctx, struct oproto_link *l, uint8_t seq, const struct oproto_msg *m)
{
    P = ctx;
    if (!P->held_on && (set_port == P || P->work >= MW_PASS_FRAMES)) {
        P->held = *m;                       /* the drains stop here; it goes first on the next pass */
        P->held_seq = seq;
        P->held_on = true;
        return;
    }
    P->work++;
    const uint32_t now = l->now_ms;
    switch (m->type) {
    case OP_HELLO: {
        P->settings_on = false;                /* a new session asks again */
        P->chan_pg.active = 0;                 /* the last session's CHAN_READ ends, no CHAN_END */
        P->ft8_on = false;
        Pmr171Sstv_SessionEnd((int)(P - ports));   /* the last session's armed picture goes */
        Pmr171LinkDiag_Clear();             /* encoder-first: the dial counters start over */
        link_keys_hello(P, P->ctl.access == OPA_CONTROL);   /* its own held key only */
        Pmr171Menu_PushReset();
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (P == &ports[0])
            rtsrule_hello(&rts);                /* RTS keys nothing now, until DTR falls */
        __set_PRIMASK(primask);
        uint8_t n = 0;
        for (uint8_t i = 0; i < m->u.hello.name_len && n < OPROTO_NAME_MAX; i++) {
            const uint8_t c = m->u.hello.name[i];
            P->client[n++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';   /* the LCD's font is ASCII */
        }
        P->client[n] = 0;
        streams_off();
        ctl_msg(l, seq, m, now);            /* listen-only, the prompt and any key-up gone */
        ft8_push_state();
        tuner_push_here();
        sat_push_here();
        noise_push_here();
        break;
    }
    case OP_BYE:
        Pmr171Sstv_SessionEnd((int)(P - ports));
        streams_off();
        ctl_msg(l, seq, m, now);
        break;
    case OP_CONTROL:
        ctl_msg(l, seq, m, now);
        if (P->ctl.access == OPA_CONTROL) {
            ft8_push_state();
            tuner_push_here();
        sat_push_here();
            noise_push_here();
        }
        break;
    case OP_STATE_GET:
        send_state(seq);
        break;
    case OP_STATE_SET:
        if (set_state(m, seq))
            send_state(seq);
        break;
    case OP_SUBSCRIBE: {
        struct oproto_msg r = { .type = OP_SUBSCRIBED };
        r.u.sub = m->u.sub;
        if (r.u.sub.stream >= OPS_STATE && r.u.sub.stream <= OPS_SPECTRUM) {
            oproto_stream_clamp(P->link.kind, r.u.sub.stream, &r.u.sub.rate, &r.u.sub.points);
            P->sub[r.u.sub.stream].rate = r.u.sub.rate;
            P->sub[r.u.sub.stream].points = r.u.sub.points;
            P->sub[r.u.sub.stream].last_ms = now - 1000u;
            if (r.u.sub.stream == OPS_STATE && r.u.sub.rate)
                P->state_due = true;
        } else if (r.u.sub.stream == OPS_GPS) {
            r.u.sub.rate = r.u.sub.rate ? 1u : 0u;   /* once a second; 0: this one and stop */
            r.u.sub.points = 0;
            P->sub[OPS_GPS].rate = r.u.sub.rate;
            P->sub[OPS_GPS].points = 0;
            P->sub[OPS_GPS].last_ms = now;
            P->gps_once = true;
        } else if (r.u.sub.stream == OPS_TEXT) {
            r.u.sub.rate = r.u.sub.rate ? 1u : 0u;   /* on or off: the decoders' batches as they close */
            r.u.sub.points = 0;
            P->sub[OPS_TEXT].rate = r.u.sub.rate;
        } else {
            r.u.sub.rate = 0;               /* audio: not on this link yet */
            r.u.sub.points = 0;
        }
        oproto_link_send(l, &r, seq);
        break;
    }
    case OP_PTT:
        if (!m->u.ptt.on) Pmr171Aprs_Stop();   /* a stop ends an APRS send as any */
        ctl_msg(l, seq, m, now);
        break;
    case OP_MEM_GET: {                      /* the channel store, through memmap */
        struct oproto_msg a;
        const int e = memmap_get(m->u.mem_get.index, &a);
        if (e) send_error((uint8_t)e, m->type, seq);
        else oproto_link_send(l, &a, seq);
        break;
    }
    case OP_MEM_SET: {                      /* the link lets it through only in control */
        const rfp_tune_limits_t t = Pmr171Tune_Limits();
        const struct memmap_limits lim = { t.lo_hz, t.hi_hz };
        struct oproto_msg a;
        const int e = memmap_set(m, &lim, &a);
        if (e) send_error((uint8_t)e, m->type, seq);
        else oproto_link_send(l, &a, seq);
        break;
    }
    case OP_CHAN_INFO_GET: {                /* the model's limits, as MEM_SET's */
        const struct memmap_chan_limits lim = chan_limits();
        struct oproto_msg a;
        memset(&a, 0, sizeof a);
        a.type = OP_CHAN_INFO;
        memmap_chan_info(&lim, &a.u.chan_info);
        oproto_link_send(l, &a, seq);
        break;
    }
    case OP_CHAN_READ: {                    /* one CHAN per channel in the range, then CHAN_END: as the port has room */
        uint16_t end;
        const int e = memmap_chan_range(m->u.chan_read.first, m->u.chan_read.count, &end);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        if (!oproto_pager_start(&P->chan_pg, m->u.chan_read.first, end, seq)) {
            send_error(OPE_BUSY, m->type, seq);   /* the last CHAN_READ is still going: ERROR 7 */
            break;
        }
        (void)oproto_pager_pump(&P->chan_pg, l, OP_RESERVE);   /* the rest from the poll */
        break;
    }
    case OP_CHAN_SET: {                     /* the link lets it through only in control */
        static uint8_t buf[OPROTO_PAYLOAD_MAX];
        if (ts.txrx_mode == TRX_MODE_TX) { send_error(OPE_BUSY, m->type, seq); break; }
        const struct memmap_chan_limits lim = chan_limits();
        const size_t cap = l->client_max > 2u && l->client_max - 2u < sizeof buf ? l->client_max - 2u : sizeof buf;
        struct oproto_msg a;
        const int e = memmap_chan_set(m, &lim, buf, cap, &a);
        if (e) send_error((uint8_t)e, m->type, seq);
        else oproto_link_send(l, &a, seq);
        break;
    }
    case OP_MENU_READ: {                    /* MENU_ITEMs while they fit, then MENU_END with where to go on */
        P->settings_on = true;
        struct oproto_msg a;
        memset(&a, 0, sizeof a);
        a.type = OP_MENU_END;
        a.u.menu_end.next = Pmr171Menu_Read(m->u.menu_read.first, m->u.menu_read.count, seq, menu_send);
        oproto_link_send(l, &a, seq);
        break;
    }
    case OP_SET_GET: {
        P->settings_on = true;
        const int e = Pmr171Menu_Get(m->u.set_get.item, seq, reply_send);
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_DESC: {
        P->settings_on = true;
        const size_t room = l->client_max && l->client_max < OPROTO_PAYLOAD_MAX ? l->client_max : OPROTO_PAYLOAD_MAX;
        const int e = Pmr171Menu_Desc(m->u.set_desc.item, m->u.set_desc.from, room, seq, reply_send);
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_TEXT: {                     /* the link lets this through only in control */
        text_port = (int)(P - ports);
        const int e = Pmr171Menu_Text(m->u.set_text.item, m->u.set_text.text, m->u.set_text.text_len, tx_busy(), seq, reply_send);
        text_port = -1;
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_STEP: {                     /* the link lets these through only in control */
        menu_port = (int)(P - ports);
        const int e = Pmr171Menu_Step(m->u.set_step.item, m->u.set_step.steps, tx_busy(), seq, reply_send);
        menu_port = -1;
        if (e == MW_PENDING) { set_port = P; set_seq = seq; set_type = m->type; }   /* the pass's cap: on next pass */
        else if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_VALUE: {
        menu_port = (int)(P - ports);
        const int e = Pmr171Menu_Set(m->u.set_value.item, m->u.set_value.value, tx_busy(), seq, reply_send);
        menu_port = -1;
        if (e == MW_PENDING) { set_port = P; set_seq = seq; set_type = m->type; }   /* its steps go on next pass */
        else if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_KEY:
        key_msg(l, seq, m, now);
        break;
    case OP_FT8_CTL:                        /* the link lets these through only in control */
    case OP_FT8_CLOCK: {
        if (m->type == OP_FT8_CTL) Pmr171Ft8_SetMode(m->u.ft8.mode);
        else Pmr171Ft8_SetUtc(m->u.ft8.utc_ms);
        P->ft8_on = true;
        struct oproto_msg a = { .type = OP_FT8_STATE };
        a.u.ft8.mode = Pmr171Ft8_State(&a.u.ft8.clock, &a.u.ft8.utc_ms, &a.u.ft8.slice_cycles);
        reply_send(&a, seq);
        break;
    }
    case OP_JS8_CTL: {                      /* the link lets it through only in control */
        Pmr171Js8_SetCtl(m->u.js8_ctl.mode, m->u.js8_ctl.offset_ms);
        P->ft8_on = true;
        struct oproto_msg a = { .type = OP_JS8_CTL };
        Pmr171Js8_Ctl(&a.u.js8_ctl.mode, &a.u.js8_ctl.offset_ms);
        reply_send(&a, seq);
        break;
    }
    case OP_JS8_TABLE: {                    /* an ask: listen-only too, and the session's JS8 pushes start */
        if (!m->u.js8_table.ask) { send_error(OPE_BAD_VALUE, m->type, seq); break; }
        P->ft8_on = true;
        static uint8_t rows[400];
        int at = 0;
        for (int part = 0; part < 8; part++) {      /* the inbox's 16 at most fit in 8 */
            struct oproto_msg a = { .type = OP_JS8_TABLE };
            a.u.js8_table.table = m->u.js8_table.table;
            a.u.js8_table.flags = Pmr171Js8_TablePart(a.u.js8_table.table, &at, rows, sizeof rows, &a.u.js8_table.n, &a.u.js8_table.len);
            a.u.js8_table.rows = rows;
            reply_send(&a, seq);
            if (a.u.js8_table.flags & OPROTO_FT8_LAST) break;
        }
        break;
    }
    case OP_FT8_STATION: {                  /* the link lets these through only in control */
        P->ft8_on = true;
        const int e = Pmr171Ft8_SetStation(m->u.ft8_station.text, m->u.ft8_station.len);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        char t[OPROTO_FT8_STATION_MAX + 1];
        Pmr171Ft8_StationText(t, sizeof t);
        struct oproto_msg a = { .type = OP_FT8_STATION };
        a.u.ft8_station.len = (uint16_t)strlen(t);
        a.u.ft8_station.text = (const uint8_t *)t;
        reply_send(&a, seq);
        break;
    }
    case OP_FT8_SEND: {
        P->ft8_on = true;
        const int e = Pmr171Ft8_Send((int)(P - ports), m->u.ft8_send.action, m->u.ft8_send.parity, m->u.ft8_send.hz,
                                     m->u.ft8_send.text, m->u.ft8_send.len);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        struct oproto_msg a = { .type = OP_FT8_TX };
        if (Pmr171Ft8_TxMsg(&a))
            reply_send(&a, seq);
        break;
    }
    case OP_JS8_SEND: {                     /* the link lets it through only in control, but a stop */
        P->ft8_on = true;
#ifdef PMR171_RX_ONLY
        send_error(OPE_RX_ONLY, m->type, seq);   /* no send code in this image */
#else
        const int e = Pmr171Js8_Send((int)(P - ports), m->u.js8_send.action, m->u.js8_send.value,
                                     m->u.js8_send.text, m->u.js8_send.len);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        struct oproto_msg a = { .type = OP_JS8_TX };
        if (Pmr171Js8_TxMsg(&a))
            reply_send(&a, seq);
#endif
        break;
    }
    case OP_SSTV_SEND: {                    /* the link lets it through only in control, but a stop */
        P->ft8_on = true;                   /* SSTV_TX reaches it */
#ifdef PMR171_RX_ONLY
        send_error(OPE_RX_ONLY, m->type, seq);   /* no send code in this image */
#else
        const int e = Pmr171Sstv_Send((int)(P - ports), m->u.sstv_send.action, m->u.sstv_send.mode);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        struct oproto_msg a;
        Pmr171Sstv_TxMsg(&a);
        reply_send(&a, seq);
#endif
        break;
    }
    case OP_SSTV_PUT: {                     /* a row's part to send: no answer, SSTV_TX's want moves */
#ifdef PMR171_RX_ONLY
        send_error(OPE_RX_ONLY, m->type, seq);
#else
        const int e = Pmr171Sstv_Put(m->u.sstv_row.mode, m->u.sstv_row.row, m->u.sstv_row.x0, m->u.sstv_row.px, m->u.sstv_row.n);
        if (e) send_error((uint8_t)e, m->type, seq);
#endif
        break;
    }
    case OP_PACKET: {                       /* flags bit 0: send this frame on FM, through the TX check */
        if (!(m->u.packet.flags & OPROTO_PACKET_OWN)) { send_error(OPE_BAD_VALUE, m->type, seq); break; }
#ifdef PMR171_RX_ONLY
        const int e = OPE_RX_ONLY;          /* no send code in this image */
#else
        const int e = Pmr171Aprs_SendFrame((int)(P - ports), seq, m->u.packet.frame, m->u.packet.len);
#endif
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        reply_send(m, seq);                 /* the frame as it goes; PACKET again when it is sent */
        break;
    }
    case OP_FLASH_READ: {                   /* the backup: sectors 1-9 only (the link checked the span too) */
        if (!Pmr171Oproto_InControl((int)(P - ports))) { send_error(OPE_LISTEN_ONLY, m->type, seq); break; }
        if (!fw_guard_range(FW_APP_BASE + m->u.flash_read.offset, m->u.flash_read.len)) { send_error(OPE_BAD_VALUE, m->type, seq); break; }
        struct oproto_msg a = { .type = OP_FLASH_DATA };
        a.u.flash_data.offset = m->u.flash_read.offset; a.u.flash_data.len = m->u.flash_read.len;
        a.u.flash_data.data = (const uint8_t *)(FW_APP_BASE + m->u.flash_read.offset);
        reply_send(&a, seq);
        break;
    }
    case OP_UPDATE_GET:                     /* idle; the hash, when a size is given, over main loop passes */
        if (!m->u.upd_get.has_size) {       /* the notice up after a BEGIN: confirm, so the app waits on it */
            static uint16_t held;           /* sectors 1-9 don't change while the app runs: read once */
            static bool held_read;
            if (!held_read) { held = su_held((const uint8_t *)FW_APP_BASE, FW_SECTOR_SIZE); held_read = true; }
            struct oproto_msg a = { .type = OP_UPDATE_STATE };
            a.u.upd_state.state = Pmr171Update_SerialUp() ? OPROTO_UPD_CONFIRM : OPROTO_UPD_IDLE;
            a.u.upd_state.held = held;      /* the backup reads these; 0 read as none held (6 Dec 2026) */
            oproto_link_send(&P->link, &a, seq);
            break;
        }
        if (su_hash_start(&upd_hash, m->u.upd_get.size) != 0) { send_error(OPE_BAD_VALUE, m->type, seq); break; }
        upd_hash_port = (int)(P - ports); upd_hash_seq = seq;   /* a later GET takes over a hash under way */
        upd_hash_poll();
        break;
    case OP_UPDATE_BEGIN: {                 /* the checks, then the notice on the radio; after its 5 s, the writer */
        if (!Pmr171Oproto_InControl((int)(P - ports))) { send_error(OPE_LISTEN_ONLY, m->type, seq); break; }
        fw_begin_t b;
        b.size = m->u.upd_begin.size; memcpy(b.sha256, m->u.upd_begin.sha256, 32);
        b.model = m->u.upd_begin.model; b.variant = m->u.upd_begin.variant; b.chunk = m->u.upd_begin.chunk;
        memcpy(b.first, m->u.upd_begin.first, 32);
        uint8_t why = 0;
        const uint8_t st = Pmr171Update_SerialBegin(&b, (int)(P - ports), &why);
        upd_state_to((int)(P - ports), seq, st, why, 0, NULL);
        break;
    }
    case OP_FW_UPDATE: {                    /* the restart into the USB updater: answered at once, the notice on the radio */
        if (!Pmr171Oproto_InControl((int)(P - ports))) { send_error(OPE_LISTEN_ONLY, m->type, seq); break; }
        struct oproto_msg a = { .type = OP_FW_UPDATE_STATE };
        a.u.fw_update.answer = Pmr171Update_Notice(&a.u.fw_update.why);
        reply_send(&a, seq);
        break;
    }
    case OP_TIME_SET:                       /* the app's UTC into the time base; no answer */
        if (!Pmr171Oproto_InControl((int)(P - ports))) { send_error(OPE_LISTEN_ONLY, m->type, seq); break; }
        Pmr171Crypt_TimeSet(m->u.time_set.utc_ms, m->u.time_set.rtt_ms);
        break;
    case OP_KEY_LIST:                       /* the key slots; the link takes KEY_SET on USB and Bluetooth only, */
    case OP_KEY_SET:                        /* KEY_SET and KEY_CLEAR in control only, and wipes the master after */
    case OP_KEY_CLEAR: {
        static struct keymsg_list a;
        if (m->type != OP_KEY_LIST && ts.txrx_mode == TRX_MODE_TX) { send_error(OPE_BUSY, m->type, seq); break; }   /* no flash write in TX */
        const int e = keymsg_answer(Pmr171Crypt_Io(), m, &a);
        if (e) send_error((uint8_t)e, m->type, seq);
        else oproto_link_send(l, &a.msg, seq);
        if (!e && m->type != OP_KEY_LIST) Pmr171Crypt_KeysChanged();   /* the held keys again */
        break;
    }
    case OP_SAT_LIST:                       /* the satellite sets, RAM only; the link takes SET and CLEAR in control only */
    case OP_SAT_SET:
    case OP_SAT_CLEAR: {
        static struct oproto_msg a;
        uint8_t why = 0;
        if (m->type == OP_SAT_SET)
            why = Pmr171Sat_Set(m->u.sat_set.slot, m->u.sat_set.name, m->u.sat_set.name_len, m->u.sat_set.l1, m->u.sat_set.l2);
        else if (m->type == OP_SAT_CLEAR)
            Pmr171Sat_Clear(m->u.sat_clear.slot);
        if (why) {                          /* ERROR 3, the core's reason as detail */
            struct oproto_msg e = { .type = OP_ERROR };
            e.u.error.code = OPE_BAD_VALUE; e.u.error.about_type = m->type; e.u.error.about_seq = seq; e.u.error.detail = why;
            oproto_link_send(l, &e, seq);
        } else {
            Pmr171Sat_List(&a);
            oproto_link_send(l, &a, seq);
        }
        break;
    }
    case OP_SAT_CTL: {                      /* the link takes a track in control only, a stop from any */
        static struct oproto_msg a;
        Pmr171Sat_Ctl(m->u.sat_ctl.action, m->u.sat_ctl.slot, m->u.sat_ctl.down_hz, m->u.sat_ctl.up_hz,
                      m->u.sat_ctl.pos, m->u.sat_ctl.lat_e7, m->u.sat_ctl.lon_e7, m->u.sat_ctl.alt_dm);
        Pmr171Sat_State(&a);
        oproto_link_send(l, &a, seq);
        break;
    }
#ifndef PMR171_RX_ONLY
    case OP_TEXT_SEND: {                    /* the link lets it through only in control, but the plain clear */
        const int e = Pmr171CwText_Send((int)(P - ports), m->u.text.source, m->u.text.flags, m->u.text.text, m->u.text.len);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        struct oproto_msg a;
        Pmr171CwText_State(m->u.text.source, &a);
        reply_send(&a, seq);
        break;
    }
    case OP_TEXT_STATE_GET: {
        struct oproto_msg a;
        Pmr171CwText_State(m->u.text_state.target, &a);
        reply_send(&a, seq);
        break;
    }
#endif
    case OP_PING: case OP_PONG: case OP_ERROR:
        break;
    default:                                /* log, audio; text in the receive-only image: not listed in the caps */
        send_error(OPE_UNKNOWN_TYPE, m->type, seq);
        break;
    }
}

static const struct oproto_handlers handlers = { link_send, on_msg, on_ptt_drop, link_room };

/* ---- streams ------------------------------------------------------------------ */
static bool due(uint8_t s, uint32_t now)
{
    return P->sub[s].rate && now - P->sub[s].last_ms >= 1000u / P->sub[s].rate;
}

/* GPS (0x99): the fix now, the grid to 8; fix 0 and no position with GPS off or no fix */
static void send_gps(void)
{
    struct gps_fix f;
    char grid[9];
    const int g = Pmr171Gps_Now(&f, grid);
    struct oproto_msg m = { .type = OP_GPS };
    m.u.gps.fix = f.fix;
    m.u.gps.flags = f.flags;
    m.u.gps.sats = f.sats;
    m.u.gps.lat_e7 = f.lat_e7;
    m.u.gps.lon_e7 = f.lon_e7;
    m.u.gps.alt_dm = f.alt_dm;
    m.u.gps.speed_dkmh = f.speed_dkmh;
    m.u.gps.course_dd = f.course_dd;
    m.u.gps.year = f.year;
    m.u.gps.month = f.month;
    m.u.gps.day = f.day;
    m.u.gps.utc_ms = f.utc_ms;
    m.u.gps.len = g > 0 ? (uint16_t)g : 0u;
    m.u.gps.grid = (const uint8_t *)grid;
    oproto_link_send(&P->link, &m, -1);
}

/* TEXT (stream 4): a decoder batch to each session that takes the stream and has room;
 * 1 sent to one at least, 0 none had room (it waits), -1 no session takes it (it goes) */
static int text_push(const struct oproto_msg *m)
{
    struct op_port *const was = P;
    int sent = 0, any = 0;
    for (int i = 0; i < OP_PORTS; i++)
        if (ports[i].link.hello && ports[i].sub[OPS_TEXT].rate) {
            any = 1;
            P = &ports[i];
            if (stream_fits(OPROTO_HEADER + 4u + m->u.text.len)) {
                oproto_link_send(&P->link, m, -1);
                sent = 1;
            }
        }
    P = was;
    return any ? sent : -1;
}

static void streams_poll(uint32_t now)
{
    if ((P->gps_once || due(OPS_GPS, now))
        && stream_fits(OPROTO_HEADER + 2u + OPROTO_GPS_HEAD + OPROTO_GPS_GRID_MAX)) {
        P->gps_once = false;
        P->sub[OPS_GPS].last_ms = now;
        send_gps();
    }
    if (P->sub[OPS_STATE].rate) {
        struct oproto_state s;
        fill_state(&s);
        if (memcmp(&s, &P->last_state, sizeof s) != 0)
            P->state_due = true;
        if (P->state_due && due(OPS_STATE, now) && stream_fits(OPROTO_HEADER + 2u + 16u)) {
            P->state_due = false;              /* the latest state, sent once it fits */
            P->sub[OPS_STATE].last_ms = now;
            send_state(-1);
        }
    }
    if (due(OPS_METERS, now) && stream_fits(OPROTO_HEADER + 2u + 10u)) {
        struct oproto_msg m = { .type = OP_METERS };
        int16_t pa = 0;
        P->sub[OPS_METERS].last_ms = now;
        m.u.meters.signal_dbm_x10 = (int16_t)(sm.dbm * 10.0f);
        if (ts.txrx_mode == TRX_MODE_TX) {
            m.u.meters.fwd_dw = (uint16_t)(swrm.fwd_pwr * 10.0f);
            m.u.meters.swr_x100 = (uint16_t)(swrm.vswr * 100.0f);
        }
        m.u.meters.battery_mv = (uint16_t)(pwmt.voltage * 10u);   /* pwmt.voltage is in 10 mV */
        if (Pmr171Meters_PaTempC(&pa))
            m.u.meters.pa_temp_x10 = (int16_t)(pa * 10);
        oproto_link_send(&P->link, &m, -1);
    }
#ifndef PMR171_RX_ONLY
    /* power-limit: our TX state while keyed, at 5 Hz whatever the meters' rate, to a link taking METERS */
    static uint32_t tx_state_ms;
    if (P->sub[OPS_METERS].rate && ts.txrx_mode == TRX_MODE_TX && (uint32_t)(now - tx_state_ms) >= 200u
        && stream_fits(OPROTO_HEADER + 2u + 24u)) {
        struct oproto_msg m = { .type = OP_TX_STATE };
        int16_t pa = 0;
        const float swr = Pmr171TxProtect_SwrLast();   /* the trip's, untrimmed */
        tx_state_ms = now;
        m.u.tx_state.tx_hz = RadioManagement_GetTXDialFrequency();
        m.u.tx_state.band = Pmr171TxProtect_Band(m.u.tx_state.tx_hz);
        m.u.tx_state.pins = (uint8_t)(((PMR171_FULL_TX_HF_PORT->ODR & PMR171_FULL_TX_HF_PIN) ? 1u : 0u)
                          | ((PMR171_FULL_TX_VU_PORT->ODR & PMR171_FULL_TX_VU_PIN) ? 2u : 0u)
                          | (pmr171_txsw_pins_up ? 0x80u : 0u));   /* the output latches, as driven */
        m.u.tx_state.dac1 = (uint16_t)HAL_DAC_GetValue(&hdac, DAC_CHANNEL_1);
        m.u.tx_state.dac2 = (uint16_t)HAL_DAC_GetValue(&hdac, DAC_CHANNEL_2);
        m.u.tx_state.factor_x1000 = (uint16_t)(ts.tx_power_factor > 65.0f ? 65535u : ts.tx_power_factor * 1000.0f + 0.5f);
        m.u.tx_state.fwd_dw = oproto_x10(swrm.fwd_pwr);   /* NaN and negatives 0 (tx-review-3 finding 7) */
        m.u.tx_state.rev_dw = oproto_x10(swrm.rev_pwr);
        m.u.tx_state.swr_x100 = (swr >= 1.0f && swr < 655.0f) ? (uint16_t)(swr * 100.0f) : 0u;
        m.u.tx_state.pa_temp_x10 = Pmr171Meters_PaTempC(&pa) ? (int16_t)(pa * 10) : INT16_MIN;
        m.u.tx_state.supply_mv = (uint16_t)(pwmt.voltage * 10u);
        m.u.tx_state.mode = mode_out();
        m.u.tx_state.watt_limit = Pmr171TxProtect_WattLimit(m.u.tx_state.tx_hz);
        oproto_link_send(&P->link, &m, -1);
    }
#endif
    if (due(OPS_SPECTRUM, now)) {
        const uint16_t n = P->sub[OPS_SPECTRUM].points;
        P->sub[OPS_SPECTRUM].last_ms = now;
        if (!stream_fits(OPROTO_HEADER + 2u + OPROTO_SPECTRUM_HEAD + n))
            return;                         /* the CDC is busy: this frame is skipped */
        if (Pmr171Spectrum_Read(spec_src, OPROTO_SRC_POINTS) != OPROTO_SRC_POINTS
            || oproto_reduce(spec_src, OPROTO_SRC_POINTS, spec_out, n) != n)
            return;
        struct oproto_msg m = { .type = OP_SPECTRUM };
        m.u.spectrum.frame = P->spec_frame++;
        /* the points' middle, in rx_hz's terms: Pmr171Spectrum_Read centres them on the receive
           point (the dial plus the CW dial offset), as the radio's labels count it (ui_spectrum.c) */
        m.u.spectrum.centre_hz = df.tune_new + freq_delta()
            + (uint32_t)(ts.dmod_mode == DEMOD_CW ? RadioManagement_GetCWDialOffset() : 0);
        m.u.spectrum.span_hz = IQ_SAMPLE_RATE >> sd.magnify;
        UiSpectrum_Pmr171Scale(&m.u.spectrum.floor_dbm_x10, &m.u.spectrum.step_x10);   /* dB re full scale, not dBm */
        m.u.spectrum.count = n;
        m.u.spectrum.points = spec_out;
        oproto_link_send(&P->link, &m, -1);
    }
}

/* ---- the main loop --------------------------------------------------------------- */
/* The port closed (and perhaps opened again): the session ends, a new HELLO is needed. */
static void port_closed(struct op_port *p, uint32_t count)
{
    P = p;
    streams_off();
    if (p->ctl.access == OPA_CONTROL)
        link_keys_off();                    /* a held key goes at once */
    p->settings_on = false;
    p->ft8_on = false;
    Pmr171Sstv_SessionEnd((int)(p - ports));   /* an armed picture goes with its session */
    kiss_port_close(&kp[p - ports]);       /* no KISS out until it sends KISS again */
    Pmr171Aprs_KissClosed((int)(p - ports));   /* its queued KISS frame dropped, its KISS send ended */
    p->held_on = false;                     /* the old session's frame */
    if (set_port == p) {
        set_port = NULL;
        Pmr171Menu_SetCancel();
    }
    run(opctl_lines(&p->ctl, &p->link, count));   /* drops a keyed PTT, closes the link */
}
static void link_closed(void) { port_closed(&ports[0], op_lines); }

/* ---- Bluetooth: USART1's bytes of ours, split from the A5 CAT by btmod ---------- */
int Pmr171Oproto_BtFeed(uint8_t b)
{
    if (!inited)
        return 0;
    P = &ports[1];
    bt_rx_ms = HAL_GetTick();
    oproto_link_rx(&P->link, &b, 1, bt_rx_ms);
    return oproto_dec_busy(&P->link.dec, bt_rx_ms) ? 1 : 0;
}
void Pmr171Oproto_BtClosed(void) { bt_drops++; }

/* KISS's bytes on USART1, split by btmod at a FEND outside ours and the A5 CAT */
int Pmr171Oproto_BtKiss(uint8_t b)
{
    if (!inited) return -1;
    const int r = kiss_port_take(&kp[1], false, b, HAL_GetTick(), kiss_rx, &ports[1]);
    kiss_access(&kp[1]);
    return r;
}

/* A frame decoded on the air: KISS data to each port that sent KISS since it opened, whole or not at all */
void Pmr171Oproto_KissOut(const uint8_t *f, uint16_t n)
{
    static uint8_t out[KISS_ENC_MAX(OPROTO_PACKET_MAX)];
    if (!inited) return;
    const size_t k = kiss_encode(0, KISS_DATA, f, n, out, sizeof out);
    for (int i = 0; i < OP_PORTS; i++) {
        if (!kp[i].heard) continue;
        const uint32_t room = i ? Pmr171Bt_TxFree() : cdc_room();
        if (k && room >= k) link_send(&ports[i], out, k);
        else kiss_out_drops++;
    }
}

static bool port_hold(const struct op_port *p)
{
    return p->held_on || set_port == p || p->work >= MW_PASS_FRAMES;
}
int Pmr171Oproto_BtHold(void) { return inited && port_hold(&ports[1]); }

/* Each pass: a SET_VALUE in progress, then a frame held at the last pass's cap. */
static void pass_begin(void)
{
    Pmr171Menu_PassBegin(tx_busy());
    for (int i = 0; i < OP_PORTS; i++) {
        P = &ports[i];
        P->work = 0;
        if (set_port == P && !opctl_in_control(&P->ctl)) {
            set_port = NULL;                /* taken back: the rest of its steps never run */
            Pmr171Menu_SetCancel();
            send_error(OPE_LISTEN_ONLY, set_type, set_seq);
        }
        if (set_port == P) {
            menu_port = i;
            const int e = Pmr171Menu_SetMore(tx_busy(), reply_send);
            menu_port = -1;
            if (e == MW_PENDING)
                continue;
            set_port = NULL;
            if (e)
                send_error((uint8_t)e, set_type, set_seq);
        }
        if (P->held_on) {
            P->held_on = false;
            on_msg(P, &P->link, P->held_seq, &P->held);
        }
    }
}

static void bt_pass(uint32_t now)
{
    struct op_port *const b = &ports[1];
    if (b->link.hello && now - bt_rx_ms >= RTSRULE_IDLE_MS) {
        bt_drops++;                         /* no frame for 5 s: gone, as USB's idle rule */
        Pmr171Bt_MicDrop();                 /* and the mic PTT with it, asked again (link-fixes B) */
    }
    if (bt_drops != b->ctl.lines)
        port_closed(b, bt_drops);           /* unkeys, lets its keys go, a new HELLO needed */
}

static void usb_pass(uint32_t now)
{
    P = &ports[0];
    was_connected = true;
    if (op_lines != P->ctl.lines)
        link_closed();                      /* DTR moved since the last pass: before this pass's bytes */

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t head = op_head, rx_ms = op_rx_ms;   /* the bytes and their packet's time together */
    __set_PRIMASK(primask);
    while (op_tail != head && !port_hold(P)) {   /* a byte at a time: the rest waits at the cap */
        const uint8_t gap = (uint8_t)(1u << (op_tail & 7u));
        if (op_gap[op_tail >> 3] & gap) {   /* bytes lost before this one: the open KISS frame goes */
            primask = __get_PRIMASK();
            __disable_irq();
            op_gap[op_tail >> 3] &= (uint8_t)~gap;
            __set_PRIMASK(primask);
            kiss_port_cut(&kp[0]);
        }
        const uint8_t b = op_buf[op_tail];
        op_tail = (op_tail + 1u) % OP_RING;
        if (kiss_port_take(&kp[0], oproto_dec_busy(&P->link.dec, rx_ms), b, rx_ms, kiss_rx, &ports[0]) < 0)
            oproto_link_rx(&P->link, &b, 1, rx_ms);
    }
    kiss_access(&kp[0]);
    if (rtsrule_idle(&rts, rx_ms, now)) {
        primask = __get_PRIMASK();       /* no frame for 5 s: closed, as DTR falling (HUPCL off) */
        __disable_irq();
        rtsrule_close(&rts);                /* bytes go to the CAT again; RTS keys after a new DTR rise */
        op_lines++;
        __set_PRIMASK(primask);
        link_closed();
    }
    if (op_open && !oproto_dec_busy(&P->link.dec, now) && !kiss_port_busy(&kp[0], now)) {
        primask = __get_PRIMASK();
        __disable_irq();
        if (op_tail == op_head)
            op_open = false;
        __set_PRIMASK(primask);
    }
}

/* review-pf2b: the main loop's pass begins (CatDriver_HandleProtocol). Pmr171Cat_ServiceMid calls
 * Pmr171Oproto_Poll twice more a pass, so the per-pass caps (MW_PASS_FRAMES, the menu's steps,
 * MW_PASS_STEPS_TX in TX) reset here, once a pass, not at each call. */
void Pmr171Oproto_PassStart(void) { pass_due = true; }

void Pmr171Oproto_Poll(int connected)
{
    noise_poll();
    upd_hash_poll();
    const uint32_t now = HAL_GetTick();
    if (!inited) {
        for (int i = 0; i < OP_PORTS; i++) {
            oproto_link_init(&ports[i].link, i ? OPL_BT : OPL_USB, pmr171_rfpath_model, 0, OP_CAPS | OPROTO_CAP_NOISE | (Pmr171Tuner_Present() ? OPROTO_CAP_TUNER : 0u) | OPROTO_CAP_SAT | OPROTO_CAP_SSTV | OPROTO_CAP_WEFAX | OPROTO_CAP_TEXT
                            | OPROTO_CAP_UPDATE | OPROTO_CAP_SETTAB, &handlers, &ports[i]);   /* bit 28: the serial update passed on the radio (6 Dec 2026) */
            ports[i].link.release = Pmr171_FirmwareName();   /* HELLO_ACK's release name (1.3) */
            opctl_init(&ports[i].ctl);
            opctl_share(&ports[i].ctl, port_ctl, OP_PORTS);
            kiss_port_init(&kp[i]);
            ports[i].chan_pg = (struct oproto_pager){ chan_item, chan_last, &ports[i], 0, 0, 0, 0 };
        }
        rtsrule_init(&rts);
        inited = true;
    }
    if (pass_due) {
        pass_due = false;
        pass_begin();
    }
    for (int i = 0; i < OP_PORTS; i++)      /* usb-control: Allow on the cable alone (port 0); Bluetooth keeps the prompt */
        opctl_usb_control(&ports[i].ctl, i == 0, pmr171_usb_control);
    if (!connected) {
        if (was_connected) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            op_tail = op_head;
            memset((void *)op_gap, 0, sizeof op_gap);   /* the bytes are gone, and their gaps */
            op_open = false;
            rtsrule_close(&rts);
            op_dtr = false;
            op_lines++;                     /* gone: as DTR falling */
            __set_PRIMASK(primask);
            link_closed();
            was_connected = false;
        }
    } else
        usb_pass(now);
    bt_pass(now);
    for (int i = 0; i < OP_PORTS; i++)      /* CHAN_READ's frames as each port has room (link-fix) */
        (void)oproto_pager_pump(&ports[i].chan_pg, &ports[i].link, OP_RESERVE);

    Pmr171Koch_Poll();                      /* the Koch sender's next group (no TX) */
    const bool line = Board_PttDahLinePressed() != 0;
    if (line && !ptt_line)
        (void)key_in(OPCTL_KEY_PTT, now, false, now);   /* the radio's PTT ends a link's key-up */
    ptt_line = line;
    if (ks.button_pressed && !key_down)
        key_down_ms = now;                  /* the keypad's press began */
    key_down = ks.button_pressed;

    bool held = false;
    for (int i = 0; i < OP_PORTS; i++) {
        struct opctl_radio r;
        P = &ports[i];
        radio(&r);
        run(opctl_poll(&P->ctl, &P->link, &r, now));  /* the keep-alive, a refused or ended key-up, the prompt's timeout */
        held = held || P->ctl.access == OPA_CONTROL;
        streams_poll(now);
    }
    panel_poll(now);
    for (int n = 0; n < 4; n++) {           /* decoder text (stream 4), a few batches a pass at most */
        static struct oproto_msg kb;
        if (!Pmr171KbdRx_Poll(now, &kb) || text_push(&kb) == 0) break;
        Pmr171KbdRx_Sent();
    }
    link_keys_poll(now, held);
#ifndef PMR171_RX_ONLY
    {
        static struct oproto_msg ts_msg;    /* TEXT_STATE: the CW queue's stop rules, and its push */
        const int p = Pmr171CwText_Poll(now, &ts_msg);
        if (p >= 0 && p < OP_PORTS && ports[p].link.hello)
            oproto_link_send(&ports[p].link, &ts_msg, -1);
    }
#endif
    if (ports[0].settings_on || ports[1].settings_on)
        Pmr171Menu_PushPoll(push_send, push_but);
}

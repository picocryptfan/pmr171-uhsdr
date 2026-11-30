/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the open protocol on USB (pmr171_oproto_glue.h). */
#include "uhsdr_board.h"
#include "pmr171_oproto_glue.h"
#include "usb_device.h"
#include "audio_driver.h"
#include "audio_filter.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "ui_spectrum.h"
#include "ui_lcd_hy28.h"
#include "uhsdr_keypad.h"
#include "pmr171_cat_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_meters_glue.h"
#include "oproto.h"
#include "rtsrule.h"
#include "opctl.h"
#include "memmap.h"
#include "pmr171_tune_glue.h"
#include "pmr171_menu_glue.h"
#include "pmr171_keys_glue.h"
#include "keys.h"
#include <string.h>

#define OP_RING        2048u      /* two whole frames */
#define OP_RESERVE     256u       /* CDC room a stream frame leaves for replies */
#define OP_NOTICE_MS   3000u      /* how long "control taken back" stays up */
#define OP_CAPS        0xE4Fu     /* state, meters, PTT, spectrum; bit 6 memories, 9 channels, 10 settings, 11 keys */
#define LK_HOLD_MS     5000u      /* a link's held key is let go after this */
#define OP_KEY_ALLOW   BUTTON_STEPP_PRESSED   /* RIGHT */
#define OP_KEY_REFUSE  BUTTON_STEPM_PRESSED   /* LEFT */

static volatile uint8_t  op_buf[OP_RING];
static volatile uint32_t op_head, op_tail;
static volatile bool     op_open;          /* one of our frames is open: every packet is ours */
static struct oproto_link link;
static struct rtsrule     rts;              /* fed by the USB interrupt; HELLO and close with it masked */
static CdcVcp_CtrlLines_t rts_view;
static bool inited, was_connected;
static volatile uint32_t op_lines;          /* DTR changes, counted where the line state arrives */
static volatile uint32_t op_rx_ms;          /* when the last packet of ours arrived */
static bool     op_dtr;                     /* the last request's DTR (interrupt) */
static struct opctl ctl;                    /* access, the prompt and PTT (firmware/opctl) */
static uint8_t  shown_what;                 /* on the panel: 0 nothing, 1 the prompt, 2 the notice */
static bool     notice;
static uint32_t panel_ms, notice_ms;
static bool     key_down, ptt_line;         /* a key held and the radio's PTT, as the last pass saw them */
static uint32_t key_down_ms;                /* when the last key press began */
static char     client[OPROTO_NAME_MAX + 1];
static uint8_t  lk_code = KEYS_NONE;        /* the stock key code the link holds down */
static uint32_t lk_until;                   /* when it is let go: a press's length or a hold's 5 s */
static int32_t  lk_turn;                    /* encoder steps from the link, not yet taken */
static bool     settings_on;                /* this session read the menu or a setting: pushes go */

static struct { uint8_t rate; uint16_t points; uint32_t last_ms; } sub[OPS_SPECTRUM + 1];
static struct oproto_state last_state;
static bool     state_due;
static uint16_t spec_frame;
static uint8_t  spec_src[OPROTO_SRC_POINTS], spec_out[OPROTO_SRC_POINTS];

/* ---- USB interrupt ---------------------------------------------------- */
int Pmr171Oproto_UsbReceive(const uint8_t *buf, uint32_t len)
{
    if (len == 0)
        return 0;
    /* While no frame of ours is open the main loop doesn't touch the decoder,
     * so its idle state is safe to read here. */
    /* Once a HELLO claimed the port, every packet is ours until DTR falls (protocol.md 1). */
    if (!op_open && !rts.hello && !oproto_link_wants(&link, buf, len, HAL_GetTick()))
        return 0;
    op_open = true;
    for (uint32_t i = 0; i < len; i++) {
        const uint32_t next = (op_head + 1u) % OP_RING;
        if (next == op_tail)
            break;                          /* full: the decoder's CRC drops the frame */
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

int Pmr171Oproto_PttActive(void)    { return ctl.ptt; }
int Pmr171Oproto_PortClaimed(void)  { return rts.hello; }

/* ---- sending: never waits ---------------------------------------------- */
static uint32_t cdc_room(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED ? CDC_Tx_Free() : 0;
}

static void link_send(void *ctx, const uint8_t *frame, size_t n)
{
    (void)ctx;
    if (n <= cdc_room())                    /* a reply that can't fit would overwrite the ring */
        CDC_Transmit_FS((uint8_t *)frame, (uint16_t)n);
}

/* A stream frame goes only when it fits with room left for replies. */
static bool stream_fits(size_t n)
{
    return cdc_room() >= n + OP_RESERVE;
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
    oproto_link_send(&link, &e, seq);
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
{
    switch (ts.dmod_mode) {
    case DEMOD_LSB:  return 0;
    case DEMOD_USB:  return 1;
    case DEMOD_CW:   return ts.cw_lsb ? 3 : 2;
    case DEMOD_AM:
    case DEMOD_SAM:  return 4;
    case DEMOD_FM:   return 5;
    case DEMOD_DIGI: return 7;
    default:         return 1;
    }
}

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
}

static void send_state(int seq)
{
    struct oproto_msg m = { .type = OP_STATE };
    fill_state(&m.u.state);
    last_state = m.u.state;
    oproto_link_send(&link, &m, seq);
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
    if (tx == OPCTL_TX_ON)
        RadioManagement_Request_TxOn();      /* the TX check again, in RadioManagement_SwitchTxRx */
    else if (tx == OPCTL_TX_OFF)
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
    if ((mask & (OPROTO_SET_RX | OPROTO_SET_TX)) && !opctl_may_retune(&ctl, &r)) {
        send_error(OPE_BUSY, m->type, seq);  /* never while keyed: TX would move past the key-up's check */
        return false;
    }
    if ((mask & OPROTO_SET_RX) && v->rx_hz > freq_delta())
        df.tune_new = v->rx_hz - freq_delta();          /* applied by the main loop */
    if ((mask & OPROTO_SET_TX) && is_splitmode())
        other_vfo()->dial_value = v->tx_hz;             /* without split TX is RX */
    if (mask & OPROTO_SET_MODE) {
        static const uint8_t dmod[8] = { DEMOD_LSB, DEMOD_USB, DEMOD_CW, DEMOD_CW,
                                         DEMOD_AM, DEMOD_FM, DEMOD_DIGI, DEMOD_DIGI };
        const uint8_t d = dmod[v->mode & 7u];
        const bool cw_lsb = v->mode == 3 ? true : v->mode == 2 ? false : ts.cw_lsb;
        if (ts.txrx_mode != TRX_MODE_TX && RadioManagement_IsApplicableDemodMode(d)
            && (d != ts.dmod_mode || cw_lsb != ts.cw_lsb)) {
            ts.cw_lsb = cw_lsb;
            RadioManagement_SetDemodMode(d);
            UiDriver_UpdateDisplayAfterParamChange();
        }
    }
    if ((mask & OPROTO_SET_FILTER) && ts.txrx_mode != TRX_MODE_TX)
        set_filter(v->filter_hz);           /* STATE answers with the path's own width */
    if (mask & OPROTO_SET_POWER) {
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
static void panel_draw(uint8_t what, bool show)
{
    char line[OPROTO_NAME_MAX + 24];
    const uint16_t x = sd.Slayout->full.x, y = sd.Slayout->full.y + 4, w = sd.Slayout->full.w;
    const uint32_t fg = show ? Yellow : Black;
    if (what == 1) {
        strcpy(line, "Allow ");
        strcat(line, client[0] ? client : "a client");
        strcat(line, " on USB");
        UiLcdHy28_PrintTextCentered(x, y, w, line, fg, Black, 0);
        UiLcdHy28_PrintTextCentered(x, y + 14, w, "to control and transmit?", fg, Black, 0);
        UiLcdHy28_PrintTextCentered(x, y + 28, w, "RIGHT: allow   LEFT: refuse", show ? White : Black, Black, 0);
    } else {
        UiLcdHy28_PrintTextCentered(x, y, w, "USB control taken back", fg, Black, 0);
        UiLcdHy28_PrintTextCentered(x, y + 14, w, "the link is listen-only", show ? White : Black, Black, 0);
    }
}

static void panel_poll(uint32_t now)
{
    if (notice && now - notice_ms >= OP_NOTICE_MS)
        notice = false;
    const uint8_t want = ctl.prompt != OPCTL_PROMPT_NONE ? 1 : notice ? 2 : 0;
    if (shown_what && shown_what != want) {
        panel_draw(shown_what, false);
        shown_what = 0;
    }
    if (want && (shown_what != want || now - panel_ms >= 250u)) {   /* the scope draws over it */
        panel_draw(want, true);
        shown_what = want;
        panel_ms = now;
        if (want == 1)
            opctl_shown(&ctl, now);         /* a key press must begin after this (opctl.h) */
    }
}

/* A key for opctl; the panel says so when the operator took control back. */
static bool key_in(uint8_t key, uint32_t press_ms, bool hold, uint32_t now)
{
    bool used;
    const uint8_t was = ctl.access;
    const uint8_t tx = opctl_key(&ctl, &link, key, press_ms, hold, now, &used);
    if (tx == OPCTL_TX_OFF)
    {
        CatDriver_DropPtt();                /* a take-back: a CAT key-up ends with the link's */
    }
    run(tx);
    if (was == OPA_CONTROL && ctl.access == OPA_LISTEN) {
        notice = true;
        notice_ms = now;
    }
    return used;
}

int Pmr171Oproto_Key(uint32_t button)
{
    const uint8_t k = button == OP_KEY_ALLOW ? OPCTL_KEY_ALLOW : button == OP_KEY_REFUSE ? OPCTL_KEY_REFUSE : 0;
    if (!inited || k == 0)
        return 0;
    if (lk_code != KEYS_NONE && !(Pmr171Keys_Physical() & (1ul << lk_code)))
        return 0;                           /* the link's own LEFT or RIGHT: a plain key, never the prompt's */
    return key_in(k, key_down_ms, ks.press_hold, HAL_GetTick()) ? 1 : 0;
}

void Pmr171Oproto_TxRefused(uint8_t txcheck)
{
    if (inited)
        run(opctl_refused(&ctl, &link, txcheck, HAL_GetTick()));
}

static void on_ptt_drop(void *ctx, struct oproto_link *l, uint8_t reason)
{
    (void)ctx; (void)l;
    run(opctl_drop(&ctl, reason));
}

static void ctl_msg(struct oproto_link *l, uint8_t seq, const struct oproto_msg *m, uint32_t now)
{
    struct opctl_radio r;
    radio(&r);
    run(opctl_msg(&ctl, l, seq, m, &r, now));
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
    default: return -1;
    }
}

static void link_keys_off(void)
{
    lk_code = KEYS_NONE;
    lk_turn = 0;
}

/* For the key scan (pmr171_keys_glue.c): the link's key as a pressed code, and its turns. */
uint32_t Pmr171Oproto_LinkKeys(void) { return lk_code == KEYS_NONE ? 0 : 1ul << lk_code; }
int32_t  Pmr171Oproto_LinkTurn(void) { const int32_t t = lk_turn; lk_turn = 0; return t; }

/* MENU_ITEMs and pushes go only with room left for replies; one reply always goes. */
static bool menu_send(const struct oproto_msg *m, int seq)
{
    return cdc_room() >= 2u * OP_RESERVE && oproto_link_send(&link, m, seq);
}
static bool reply_send(const struct oproto_msg *m, int seq)
{
    return oproto_link_send(&link, m, seq);
}
static bool tx_busy(void)
{
    return ts.txrx_mode == TRX_MODE_TX || ctl.ptt;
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
    if (act == OPKA_TURN)
        lk_turn += m->u.key.steps;
    else if (act == OPKA_PRESS || act == OPKA_HOLD) {
        lk_code = (uint8_t)code;            /* down through the scan's own debounce and long press */
        lk_until = now + (act == OPKA_HOLD ? LK_HOLD_MS : keys_default_timing.debounce_ms + 100u);
    } else if (lk_code == (uint8_t)code)
        lk_code = KEYS_NONE;
    struct oproto_msg a;
    memset(&a, 0, sizeof a);
    a.type = OP_KEY_DONE;
    a.u.key.key = m->u.key.key;
    a.u.key.action = act;
    oproto_link_send(l, &a, seq);
}

/* ---- messages -------------------------------------------------------------- */
static void streams_off(void)
{
    memset(sub, 0, sizeof sub);
}

static void on_msg(void *ctx, struct oproto_link *l, uint8_t seq, const struct oproto_msg *m)
{
    (void)ctx;
    const uint32_t now = l->now_ms;
    switch (m->type) {
    case OP_HELLO: {
        settings_on = false;                /* a new session asks again */
        link_keys_off();
        Pmr171Menu_PushReset();
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        rtsrule_hello(&rts);                /* RTS keys nothing now, until DTR falls */
        __set_PRIMASK(primask);
        uint8_t n = 0;
        for (uint8_t i = 0; i < m->u.hello.name_len && n < OPROTO_NAME_MAX; i++) {
            const uint8_t c = m->u.hello.name[i];
            client[n++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';   /* the LCD's font is ASCII */
        }
        client[n] = 0;
        streams_off();
        ctl_msg(l, seq, m, now);            /* listen-only, the prompt and any key-up gone */
        break;
    }
    case OP_BYE:
        streams_off();
        ctl_msg(l, seq, m, now);
        break;
    case OP_CONTROL:
        ctl_msg(l, seq, m, now);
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
            oproto_stream_clamp(OPL_USB, r.u.sub.stream, &r.u.sub.rate, &r.u.sub.points);
            sub[r.u.sub.stream].rate = r.u.sub.rate;
            sub[r.u.sub.stream].points = r.u.sub.points;
            sub[r.u.sub.stream].last_ms = now - 1000u;
            if (r.u.sub.stream == OPS_STATE && r.u.sub.rate)
                state_due = true;
        } else {
            r.u.sub.rate = 0;               /* text and audio: not on this link yet */
            r.u.sub.points = 0;
        }
        oproto_link_send(l, &r, seq);
        break;
    }
    case OP_PTT:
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
    case OP_CHAN_READ: {                    /* one CHAN per channel in the range, then CHAN_END */
        static uint8_t buf[OPROTO_PAYLOAD_MAX];
        uint16_t end;
        const int e = memmap_chan_range(m->u.chan_read.first, m->u.chan_read.count, &end);
        if (e) { send_error((uint8_t)e, m->type, seq); break; }
        const size_t cap = l->client_max > 2u && l->client_max - 2u < sizeof buf ? l->client_max - 2u : sizeof buf;
        struct oproto_msg a;
        for (uint16_t i = m->u.chan_read.first; i < end; i++)
            if (memmap_chan_get(i, buf, cap, &a) == OPE_OK)
                oproto_link_send(l, &a, seq);
        memset(&a, 0, sizeof a);
        a.type = OP_CHAN_END;
        a.u.chan_end.next = end;
        oproto_link_send(l, &a, seq);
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
        settings_on = true;
        struct oproto_msg a;
        memset(&a, 0, sizeof a);
        a.type = OP_MENU_END;
        a.u.menu_end.next = Pmr171Menu_Read(m->u.menu_read.first, m->u.menu_read.count, seq, menu_send);
        oproto_link_send(l, &a, seq);
        break;
    }
    case OP_SET_GET: {
        settings_on = true;
        const int e = Pmr171Menu_Get(m->u.set_get.item, seq, reply_send);
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_STEP: {                     /* the link lets these through only in control */
        const int e = Pmr171Menu_Step(m->u.set_step.item, m->u.set_step.steps, tx_busy(), seq, reply_send);
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_SET_VALUE: {
        const int e = Pmr171Menu_Set(m->u.set_value.item, m->u.set_value.value, tx_busy(), seq, reply_send);
        if (e) send_error((uint8_t)e, m->type, seq);
        break;
    }
    case OP_KEY:
        key_msg(l, seq, m, now);
        break;
    case OP_PING: case OP_PONG: case OP_ERROR:
        break;
    default:                                /* log, text, audio: not listed in the caps */
        send_error(OPE_UNKNOWN_TYPE, m->type, seq);
        break;
    }
}

static const struct oproto_handlers handlers = { link_send, on_msg, on_ptt_drop };

/* ---- streams ------------------------------------------------------------------ */
static bool due(uint8_t s, uint32_t now)
{
    return sub[s].rate && now - sub[s].last_ms >= 1000u / sub[s].rate;
}

static void streams_poll(uint32_t now)
{
    if (sub[OPS_STATE].rate) {
        struct oproto_state s;
        fill_state(&s);
        if (memcmp(&s, &last_state, sizeof s) != 0)
            state_due = true;
        if (state_due && due(OPS_STATE, now) && stream_fits(OPROTO_HEADER + 2u + 16u)) {
            state_due = false;              /* the latest state, sent once it fits */
            sub[OPS_STATE].last_ms = now;
            send_state(-1);
        }
    }
    if (due(OPS_METERS, now) && stream_fits(OPROTO_HEADER + 2u + 10u)) {
        struct oproto_msg m = { .type = OP_METERS };
        int16_t pa = 0;
        sub[OPS_METERS].last_ms = now;
        m.u.meters.signal_dbm_x10 = (int16_t)(sm.dbm * 10.0f);
        if (ts.txrx_mode == TRX_MODE_TX) {
            m.u.meters.fwd_dw = (uint16_t)(swrm.fwd_pwr * 10.0f);
            m.u.meters.swr_x100 = (uint16_t)(swrm.vswr * 100.0f);
        }
        m.u.meters.battery_mv = (uint16_t)(pwmt.voltage * 10u);   /* pwmt.voltage is in 10 mV */
        if (Pmr171Meters_PaTempC(&pa))
            m.u.meters.pa_temp_x10 = (int16_t)(pa * 10);
        oproto_link_send(&link, &m, -1);
    }
    if (due(OPS_SPECTRUM, now)) {
        const uint16_t n = sub[OPS_SPECTRUM].points;
        sub[OPS_SPECTRUM].last_ms = now;
        if (!stream_fits(OPROTO_HEADER + 2u + OPROTO_SPECTRUM_HEAD + n))
            return;                         /* the CDC is busy: this frame is skipped */
        if (Pmr171Spectrum_Read(spec_src, OPROTO_SRC_POINTS) != OPROTO_SRC_POINTS
            || oproto_reduce(spec_src, OPROTO_SRC_POINTS, spec_out, n) != n)
            return;
        struct oproto_msg m = { .type = OP_SPECTRUM };
        m.u.spectrum.frame = spec_frame++;
        m.u.spectrum.centre_hz = df.tune_new + freq_delta();
        m.u.spectrum.span_hz = IQ_SAMPLE_RATE >> sd.magnify;
        UiSpectrum_Pmr171Scale(&m.u.spectrum.floor_dbm_x10, &m.u.spectrum.step_x10);   /* dB re full scale, not dBm */
        m.u.spectrum.count = n;
        m.u.spectrum.points = spec_out;
        oproto_link_send(&link, &m, -1);
    }
}

/* ---- the main loop --------------------------------------------------------------- */
/* The port closed (and perhaps opened again): the session ends, a new HELLO is needed. */
static void link_closed(void)
{
    streams_off();
    link_keys_off();                        /* a held key goes at once */
    settings_on = false;
    run(opctl_lines(&ctl, &link, op_lines));   /* drops a keyed PTT, closes the link */
}

void Pmr171Oproto_Poll(int connected)
{
    const uint32_t now = HAL_GetTick();
    if (!inited) {
        oproto_link_init(&link, OPL_USB, pmr171_rfpath_model, 0, OP_CAPS, &handlers, NULL);
        rtsrule_init(&rts);
        opctl_init(&ctl);
        inited = true;
    }
    if (!connected) {
        if (was_connected) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            op_tail = op_head;
            op_open = false;
            rtsrule_close(&rts);
            op_dtr = false;
            op_lines++;                     /* gone: as DTR falling */
            __set_PRIMASK(primask);
            link_closed();
            was_connected = false;
        }
        return;
    }
    was_connected = true;
    if (op_lines != ctl.lines)
        link_closed();                      /* DTR moved since the last pass: before this pass's bytes */

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t head = op_head, rx_ms = op_rx_ms;   /* the bytes and their packet's time together */
    __set_PRIMASK(primask);
    uint8_t chunk[64];
    size_t n = 0;
    while (op_tail != head) {
        chunk[n++] = op_buf[op_tail];
        op_tail = (op_tail + 1u) % OP_RING;
        if (n == sizeof chunk) {
            oproto_link_rx(&link, chunk, n, rx_ms);
            n = 0;
        }
    }
    if (n)
        oproto_link_rx(&link, chunk, n, rx_ms);
    if (rtsrule_idle(&rts, rx_ms, now)) {
        primask = __get_PRIMASK();       /* no frame for 5 s: closed, as DTR falling (HUPCL off) */
        __disable_irq();
        rtsrule_close(&rts);                /* bytes go to the CAT again; RTS keys after a new DTR rise */
        op_lines++;
        __set_PRIMASK(primask);
        link_closed();
    }
    if (op_open && !oproto_dec_busy(&link.dec, now)) {
        primask = __get_PRIMASK();
        __disable_irq();
        if (op_tail == op_head)
            op_open = false;
        __set_PRIMASK(primask);
    }

    const bool line = Board_PttDahLinePressed() != 0;
    if (line && !ptt_line)
        (void)key_in(OPCTL_KEY_PTT, now, false, now);   /* the radio's PTT ends a link's key-up */
    ptt_line = line;
    if (ks.button_pressed && !key_down)
        key_down_ms = now;                  /* the keypad's press began */
    key_down = ks.button_pressed;

    struct opctl_radio r;
    radio(&r);
    run(opctl_poll(&ctl, &link, &r, now));  /* the keep-alive, a refused or ended key-up, the prompt's timeout */
    panel_poll(now);
    if (lk_code != KEYS_NONE && (int32_t)(now - lk_until) >= 0)
        lk_code = KEYS_NONE;                /* a press's end, or a hold's 5 s */
    if (ctl.access != OPA_CONTROL)
        link_keys_off();                    /* control ended: let go now */
    streams_poll(now);
    if (settings_on)
        Pmr171Menu_PushPoll(menu_send);
}

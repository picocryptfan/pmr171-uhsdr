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
#include "memmap.h"
#include "pmr171_tune_glue.h"
#include <string.h>

#define OP_RING        2048u      /* two whole frames */
#define OP_RESERVE     256u       /* CDC room a stream frame leaves for replies */
#define OP_TX_WAIT_MS  500u       /* a key-up not seen by then was refused by the TX check */
#define OP_PROMPT_MS   60000u     /* an unanswered prompt refuses */
#define OP_CAPS        0x4Fu      /* state, meters, PTT, spectrum; bit 6 memories */
#define OP_KEY_ALLOW   BUTTON_STEPP_PRESSED   /* RIGHT */
#define OP_KEY_REFUSE  BUTTON_STEPM_PRESSED   /* LEFT */

static volatile uint8_t  op_buf[OP_RING];
static volatile uint32_t op_head, op_tail;
static volatile bool     op_open;          /* one of our frames is open: every packet is ours */
static struct oproto_link link;
static struct rtsrule     rts;              /* fed by the USB interrupt; HELLO and close with it masked */
static CdcVcp_CtrlLines_t rts_view;
static bool inited, was_connected, port_was_open;

static bool     ptt, ptt_saw_tx;            /* the link's key request, and TX seen since */
static uint32_t ptt_ms;
static bool     prompt, prompt_drawn;
static uint32_t prompt_ms, prompt_draw_ms;
static char     client[OPROTO_NAME_MAX + 1];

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
    if (!op_open && !oproto_link_wants(&link, buf, len, HAL_GetTick()))
        return 0;
    op_open = true;
    for (uint32_t i = 0; i < len; i++) {
        const uint32_t next = (op_head + 1u) % OP_RING;
        if (next == op_tail)
            break;                          /* full: the decoder's CRC drops the frame */
        op_buf[op_head] = buf[i];
        op_head = next;
    }
    return 1;
}

void Pmr171Oproto_UsbLines(uint16_t wValue)
{
    (void)rtsrule_lines(&rts, (wValue & 1u) != 0, (wValue & 2u) != 0, HAL_GetTick());
}

CdcVcp_CtrlLines_t *Pmr171Oproto_RtsLines(void)
{
    rts_view.dtr = cdcvcp_ctrllines.dtr;
    rts_view.rts = rtsrule_keyed(&rts) ? 1 : 0;
    return &rts_view;
}

int Pmr171Oproto_PttActive(void)    { return ptt; }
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

static void set_state(const struct oproto_msg *m)
{
    const uint8_t mask = m->u.state_set.mask;
    const struct oproto_state *v = &m->u.state_set.v;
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
    /* OPROTO_SET_FILTER: not applied yet; STATE answers with the filter in use. */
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
}

/* ---- PTT ----------------------------------------------------------------- */
static void ptt_release(void)
{
    if (ptt) {
        ptt = false;
        RadioManagement_Request_TxOff();
    }
}

static void ptt_ask(int seq, bool on, uint32_t now)
{
    if (!on) {
        ptt_release();
        oproto_link_ptt_result(&link, seq, false, OPP_OK, 0, now);
        return;
    }
    if (ts.txrx_mode == TRX_MODE_TX && !ptt) {
        oproto_link_ptt_result(&link, seq, false, OPP_OTHER_SOURCE, 0, now);
        return;
    }
    const txp_result_t txp = Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode);
    const int why = Pmr171TxProtect_KeyUp();
    if (RadioManagement_IsTxDisabled() || txp != TXP_OK || why != 0) {
        oproto_link_ptt_result(&link, seq, false, OPP_TX_CHECK,
                               (uint8_t)(txp != TXP_OK ? txp : why != 0 ? why : 0xFF), now);
        return;
    }
    RadioManagement_Request_TxOn();          /* the TX check again, in RadioManagement_SwitchTxRx */
    ptt = true;
    ptt_saw_tx = false;
    ptt_ms = now;
    oproto_link_ptt_result(&link, seq, true, OPP_OK, 0, now);
}

/* A key-up the TX check refused, or TX ended by something else (the operator, a trip). */
static void ptt_watch(uint32_t now)
{
    if (!ptt)
        return;
    if (ts.txrx_mode == TRX_MODE_TX) {
        ptt_saw_tx = true;
        return;
    }
    if (ptt_saw_tx || now - ptt_ms >= OP_TX_WAIT_MS) {
        const uint8_t reason = ptt_saw_tx ? OPP_OPERATOR : OPP_TX_CHECK;
        ptt_release();
        oproto_link_ptt_result(&link, -1, false, reason, 0, now);
    }
}

static void on_ptt_drop(void *ctx, struct oproto_link *l, uint8_t reason)
{
    (void)ctx; (void)l; (void)reason;
    ptt_release();
}

/* ---- the accept prompt ---------------------------------------------------- */
static void prompt_draw(bool show)
{
    char line[OPROTO_NAME_MAX + 24];
    const uint16_t x = sd.Slayout->full.x, y = sd.Slayout->full.y + 4, w = sd.Slayout->full.w;
    const uint32_t fg = show ? Yellow : Black;
    strcpy(line, "Allow ");
    strcat(line, client[0] ? client : "a client");
    strcat(line, " on USB");
    UiLcdHy28_PrintTextCentered(x, y, w, line, fg, Black, 0);
    UiLcdHy28_PrintTextCentered(x, y + 14, w, "to control and transmit?", fg, Black, 0);
    UiLcdHy28_PrintTextCentered(x, y + 28, w, "RIGHT: allow   LEFT: refuse", show ? White : Black, Black, 0);
}

static void prompt_end(void)
{
    if (prompt) {
        prompt = false;
        if (prompt_drawn)
            prompt_draw(false);
        prompt_drawn = false;
    }
}

static void prompt_answer(bool allow)
{
    prompt_end();
    oproto_link_set_access(&link, allow ? OPA_CONTROL : OPA_LISTEN, allow ? 1 : 2);
}

int Pmr171Oproto_Key(uint32_t button)
{
    if (!prompt || (button != OP_KEY_ALLOW && button != OP_KEY_REFUSE))
        return 0;
    prompt_answer(button == OP_KEY_ALLOW);
    return 1;
}

static void prompt_poll(uint32_t now)
{
    if (!prompt)
        return;
    if (now - prompt_ms >= OP_PROMPT_MS) {
        prompt_answer(false);
        return;
    }
    if (!prompt_drawn || now - prompt_draw_ms >= 250u) {   /* the scope draws over it */
        prompt_draw(true);
        prompt_drawn = true;
        prompt_draw_ms = now;
    }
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
        break;
    }
    case OP_BYE:
        prompt_end();
        streams_off();
        break;
    case OP_CONTROL:
        if (!m->u.control.want) {
            prompt_end();
            oproto_link_set_access(l, OPA_LISTEN, 5);
        } else if (l->access == OPA_LISTEN) {
            oproto_link_set_access(l, OPA_WAITING, 0);
            prompt = true;
            prompt_drawn = false;
            prompt_ms = now;
        } else {
            oproto_link_set_access(l, l->access, 0);   /* already waiting or in control */
        }
        break;
    case OP_STATE_GET:
        send_state(seq);
        break;
    case OP_STATE_SET:
        set_state(m);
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
        ptt_ask(seq, m->u.ptt.on != 0, now);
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
        m.u.spectrum.floor_dbm_x10 = 0;     /* the scope's own pixel scale, not dBm yet */
        m.u.spectrum.step_x10 = 0;
        m.u.spectrum.count = n;
        m.u.spectrum.points = spec_out;
        oproto_link_send(&link, &m, -1);
    }
}

/* ---- the main loop --------------------------------------------------------------- */
static void link_closed(void)
{
    prompt_end();
    streams_off();
    oproto_link_close(&link);               /* drops a keyed PTT through on_ptt_drop */
    ptt_release();
}

void Pmr171Oproto_Poll(int connected)
{
    const uint32_t now = HAL_GetTick();
    if (!inited) {
        oproto_link_init(&link, OPL_USB, pmr171_rfpath_model, 0, OP_CAPS, &handlers, NULL);
        rtsrule_init(&rts);
        inited = true;
    }
    if (!connected) {
        if (was_connected) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            op_tail = op_head;
            op_open = false;
            rtsrule_close(&rts);
            __set_PRIMASK(primask);
            link_closed();
            was_connected = port_was_open = false;
        }
        return;
    }
    was_connected = true;

    uint8_t chunk[64];
    size_t n = 0;
    while (op_tail != op_head) {
        chunk[n++] = op_buf[op_tail];
        op_tail = (op_tail + 1u) % OP_RING;
        if (n == sizeof chunk) {
            oproto_link_rx(&link, chunk, n, now);
            n = 0;
        }
    }
    if (n)
        oproto_link_rx(&link, chunk, n, now);
    if (op_open && !oproto_dec_busy(&link.dec, now)) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (op_tail == op_head)
            op_open = false;
        __set_PRIMASK(primask);
    }

    const bool open = rtsrule_open(&rts);
    if (port_was_open && !open)
        link_closed();                      /* DTR fell: the port closed */
    port_was_open = open;

    oproto_link_tick(&link, now);           /* the keep-alive */
    ptt_watch(now);
    prompt_poll(now);
    streams_poll(now);
}

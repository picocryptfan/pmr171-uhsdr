/* PMR-171: JS8 receive (firmware/js8). The FT8 glue owns the audio tap, the ring,
 * the mode arena and the clock, and hands JS8 the samples while a JS8 submode is
 * the FT8 setting's choice (config id 523, 3-6). Decoded frames are joined into
 * messages and kept in the station's activity, heartbeat and inbox tables.
 * Sending (js8_run): JS8_SEND's messages and, when set, the automatic replies, each key-up through the
 * TX check as FT8's; the TX audio and PTT hold go through the FT8 glue. Each slot's frames go to the links as JS8_LIST,
 * each joined message as JS8_MSG; a TX in a slot drops it (js8_cut), as FT8's fx_cut.
 *
 * Licence: GNU GPLv3 */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#ifndef PMR171_RX_ONLY
#include "radio_management.h"
#include "audio_driver.h"
#endif
#include "arena.h"
#include "js8.h"
#include "js8_msg.h"
#include "js8_station.h"
#include "oproto.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_gps_glue.h"
#include "pmr171_js8_glue.h"
#include "pmr171_crypt_clear.h"
#ifndef PMR171_RX_ONLY
#include "js8_run.h"
#endif

#define JS8_ROWS 4u     /* search rows a slice (test_js8 test_sliced) */
#define JS8_CAND 1      /* candidates a slice once the search is done */
#define JS8_LDPC 8u     /* LDPC passes a slice: a candidate's 31 over 4 slices (test_js8 test_sliced) */
#define JS8_QMSG 4      /* joined messages waiting for a link */

static struct js8 *J;
static struct js8_join join;
static struct js8_station st;
static struct js8_rx list[JS8_MAX_DECODES];
static int nlist;
static bool busy;                   /* a slot's decode under way */
static uint32_t gen, msgs, slice_max;
static uint32_t dec_k, acc_n;       /* the tap's rate over 12 kHz, samples summed */
static float acc, blk[256];
static uint8_t sub;                 /* the open submode, 0-3 */
static int16_t drift;               /* JS8_CTL's offset, ms */
static int64_t t_now;               /* the last pass's UTC ms, for the tables' ages */
static bool list_pending;
static struct js8_msg q[JS8_QMSG];
static int qn;
static uint32_t q_lost;
#ifndef PMR171_RX_ONLY
static struct js8_run RUN;
static int run_port = -1, auto_port = -1;   /* the link that started the message; the one that set the automatic replies */
static uint8_t auto_bits;                   /* JS8_SEND action 4: held until the radio restarts */
static uint16_t last_hz = 1500u;            /* the last action 1-3's Hz: an automatic reply's */
static uint32_t op_ms;                      /* the operator's last JS8_SEND: the watchdog of an automatic reply */
static struct js8_tx tx;
static volatile uint8_t tx_audio;           /* 0 off, 1 keyed for a send: silence, 2 the samples */
static volatile uint8_t tx_done;            /* the frame's samples are all out */
static struct { uint8_t run, i, n, stop; uint16_t wd_min; char text[JS8_TEXT_LEN]; } pushed_tx;
static void auto_reply(const char *reply, uint32_t now);
#endif

bool Pmr171Js8_Open(struct arena *a, uint8_t mode, uint32_t rate)
{
    if (J || mode < JS8_MODE_FIRST || mode > JS8_MODE_FIRST + 3u || rate < JS8_RATE || rate % JS8_RATE) return false;
    struct js8_cfg c;
    enum arena_rc rc;
    js8_cfg_default(&c, (enum js8_sub)(mode - JS8_MODE_FIRST));
    c.ldpc_slice = JS8_LDPC;
    J = js8_open(a, &c, &rc);
    if (!J) return false;
    dec_k = rate / JS8_RATE;
    acc = 0.0f;
    acc_n = 0;
    nlist = 0;
    busy = false;
    slice_max = 0;
    sub = (uint8_t)(mode - JS8_MODE_FIRST);
    list_pending = false;
    qn = 0;
    js8_join_init(&join);
    char t[24];
    Pmr171Ft8_StationText(t, sizeof t);              /* FT8's callsign and grid (ids 525-530) */
    char *g = strchr(t, ' ');
    if (g) *g++ = 0;
    js8_station_init(&st, t, g ? g : "");
#ifndef PMR171_RX_ONLY
    st.set.autoreply = auto_bits;
#endif
    return true;
}

void Pmr171Js8_Close(void)
{
    if (J) js8_close(J);
    J = NULL;
    nlist = 0;
    busy = false;
}

bool Pmr171Js8_IsOpen(void) { return J != NULL; }

/* to 12 kHz by the mean of dec_k samples: the receive filter has already cut above 3 kHz */
void Pmr171Js8_Feed(const float *x, uint32_t n, int64_t t_ms)
{
    if (!J) return;
    uint32_t m = 0;
    int64_t t0 = t_ms;
    for (uint32_t i = 0; i < n; i++) {
        acc += x[i];
        if (++acc_n < dec_k) continue;
        if (m == 0) t0 = t_ms + (int64_t)((uint64_t)i * 1000u / ((uint64_t)JS8_RATE * dec_k));
        blk[m++] = acc / (float)dec_k;
        acc = 0.0f;
        acc_n = 0;
        if (m == sizeof blk / sizeof blk[0]) { js8_feed(J, blk, m, t0); m = 0; }
    }
    if (m) js8_feed(J, blk, m, t0);
}

static size_t slen(const char *s, size_t most) { size_t n = 0; while (s && n < most && s[n]) n++; return n; }

static uint16_t slot_of_day(int64_t s)
{
    const int64_t per_day = OPROTO_FT8_DAY_MS / js8_sub((enum js8_sub)sub)->period_ms;
    s %= per_day;
    return (uint16_t)(s < 0 ? s + per_day : s);
}

/* the last slot's frames as one JS8_LIST (the lines past one payload are left out); dropped when no link wants it */
static void push_list(void)
{
    static uint8_t lines[OPROTO_PAYLOAD_MAX - 5u];
    size_t len = 0;
    int k = 0;
    for (; k < nlist; k++) {
        const struct oproto_ft8_line x = { list[k].snr, list[k].i3, list[k].dt_cs, list[k].hz, (uint8_t)slen(list[k].text, JS8_CHARS), list[k].text };
        const size_t w = oproto_ft8_line_put(lines + len, sizeof lines - len, &x);
        if (!w) break;
        len += w;
    }
    struct oproto_msg m = { .type = OP_JS8_LIST };
    m.u.ft8_list.slot = slot_of_day(nlist ? list[0].slot : js8_sub((enum js8_sub)sub)->period_ms ? t_now / js8_sub((enum js8_sub)sub)->period_ms - 1 : 0);
    m.u.ft8_list.mode = sub;
    m.u.ft8_list.flags = OPROTO_FT8_LAST;
    m.u.ft8_list.n = (uint8_t)k;
    m.u.ft8_list.len = (uint16_t)len;
    m.u.ft8_list.lines = lines;
    if (Pmr171Oproto_PushFt8(&m) != 0) list_pending = false;   /* sent, or no link wants it; else the next pass */
}

/* the oldest joined message as JS8_MSG */
static void push_msg(void)
{
    const struct js8_msg *x = &q[0];
    struct oproto_msg m = { .type = OP_JS8_MSG };
    m.u.js8_msg.sub = sub;
    m.u.js8_msg.flags = (uint8_t)((x->heartbeat ? 1u : 0u) | (x->cq ? 2u : 0u) | (x->lost ? OPROTO_JS8_LOST : 0u));
    m.u.js8_msg.snr = x->snr;
    m.u.js8_msg.hz = x->hz;
    m.u.js8_msg.slot = slot_of_day(x->slot);
    m.u.js8_msg.cmd = x->cmd < 0 || x->cmd > 254 ? OPROTO_JS8_NO_CMD : (uint8_t)x->cmd;
    m.u.js8_msg.num = (int16_t)(x->num < -32768 ? -32768 : x->num > 32767 ? 32767 : x->num);
    m.u.js8_msg.nfrom = (uint8_t)slen(x->from, OPROTO_JS8_CALL_MAX); m.u.js8_msg.from = (const uint8_t *)x->from;
    m.u.js8_msg.nto = (uint8_t)slen(x->to, OPROTO_JS8_CALL_MAX); m.u.js8_msg.to = (const uint8_t *)x->to;
    m.u.js8_msg.ngrid = (uint8_t)slen(x->grid, OPROTO_JS8_GRID_MAX); m.u.js8_msg.grid = (const uint8_t *)x->grid;
    m.u.js8_msg.len = (uint16_t)slen(x->text, OPROTO_JS8_TEXT_MAX); m.u.js8_msg.text = (const uint8_t *)x->text;
    if (Pmr171Oproto_PushFt8(&m) == 0) return;      /* no room: the next pass */
    qn--;
    memmove(q, q + 1, (size_t)qn * sizeof q[0]);
}

void Pmr171Js8_Run(uint32_t now, int64_t off, bool tx)
{
    if (!J) return;
    js8_set_offset(J, off + drift);
    t_now = (int64_t)now + off + drift;
    if (tx) js8_cut(J, (int64_t)now);              /* TX in a slot: it is dropped, not decoded short */
    if (list_pending) push_list();                  /* one push a pass: the list, then the messages */
    else if (qn) push_msg();
    if (!tx && (js8_poll(J, (int64_t)now, NULL) & JS8_EV_DECODE)) busy = true;
    if (tx || !busy) return;                        /* no decode slice while TX is on or on its way */
    const uint32_t c0 = DWT->CYCCNT;
    const int r = js8_decode_step(J, JS8_ROWS, JS8_CAND);
    const uint32_t dc = DWT->CYCCNT - c0;
    if (dc > slice_max) slice_max = dc;
    if (r == JS8_DECODE_MORE) return;
    busy = false;
    if (r < 0) return;
    int n;
    const struct js8_rx *l = js8_list(J, &n);
    nlist = n;
    memcpy(list, l, (size_t)n * sizeof *l);
    gen++;
    list_pending = true;
    for (int i = 0; i < n; i++) {
        struct js8_air a;
        memcpy(a.text, l[i].text, sizeof a.text);
        a.i3 = l[i].i3;
        struct js8_frame f;
        struct js8_msg m;
        if (js8_frame_unpack(&a, &f) != 0 || js8_join_add(&join, &f, &l[i], &m) <= 0) continue;
        char reply[JS8_TEXT_LEN];
        const int ar = js8_station_heard(&st, &m, (int64_t)now + off, reply, sizeof reply);
#ifndef PMR171_RX_ONLY
        if (ar == 1 && reply[0]) auto_reply(reply, now);   /* one at most: the rest find it busy */
#else
        (void)ar;
#endif
        msgs++;
        if (qn < JS8_QMSG) q[qn++] = m; else q_lost++;
    }
}

const struct js8_rx *Pmr171Js8_Decodes(int *n, uint32_t *g)
{
    *g = gen;
    *n = J ? nlist : 0;
    return *n ? list : NULL;
}

const struct js8_station *Pmr171Js8_Station(uint32_t *m)
{
    if (m) *m = msgs;
    return J ? &st : NULL;
}

/* the screen's decode list: a frame as JS8Call shows it, the raw air text when it won't unpack */
int Pmr171Js8_Line(int i, char *out, size_t n)
{
    if (!J || i < 0 || i >= nlist) return -1;
    struct js8_air a;
    memcpy(a.text, list[i].text, sizeof a.text);
    a.i3 = list[i].i3;
    struct js8_frame f;
    if (js8_frame_unpack(&a, &f) != 0) { snprintf(out, n, "%s", list[i].text); return 0; }
    const char *c = f.cmd >= 0 ? js8_cmd_name(f.cmd) : NULL;
    char num[8] = "";
    if (f.num != JS8_NO_NUM) snprintf(num, sizeof num, " %+d", f.num);
    switch (f.kind) {
    case JS8_K_HEARTBEAT: snprintf(out, n, "%s %s %s", f.cq ? "CQ" : "HB", f.call, f.grid); break;
    case JS8_K_COMPOUND: snprintf(out, n, "%s %s", f.call, f.grid); break;
    case JS8_K_COMPOUND_DIRECTED: case JS8_K_DIRECTED: snprintf(out, n, "%s: %s%s%s", f.from, f.to, c ? c : "", num); break;
    default: snprintf(out, n, "%s", f.text); break;
    }
    return 0;
}

uint32_t Pmr171Js8_SliceMax(void) { return slice_max; }

void Pmr171Js8_SetCtl(uint8_t mode, int16_t offset_ms)
{
    drift = offset_ms;
    uint8_t clk;
    uint32_t utc, cyc;
    const uint8_t now_mode = Pmr171Ft8_State(&clk, &utc, &cyc);
    if (mode) Pmr171Ft8_SetMode((uint8_t)(JS8_MODE_FIRST + mode - 1u));
    else if (now_mode >= JS8_MODE_FIRST && now_mode <= JS8_MODE_FIRST + 3u) Pmr171Ft8_SetMode(0);
}

void Pmr171Js8_Ctl(uint8_t *mode, int16_t *offset_ms)
{
    uint8_t clk;
    uint32_t utc, cyc;
    const uint8_t m = Pmr171Ft8_State(&clk, &utc, &cyc);
    *mode = m >= JS8_MODE_FIRST && m <= JS8_MODE_FIRST + 3u ? (uint8_t)(m - JS8_MODE_FIRST + 1u) : 0u;
    *offset_ms = drift;
}

uint8_t Pmr171Js8_TablePart(uint8_t table, int *at, uint8_t *rows, size_t cap, uint8_t *n, uint16_t *len)
{
    const int total = !J ? 0 : table == OPROTO_JS8_ACTIVITY ? st.nact : table == OPROTO_JS8_HEARTBEATS ? st.nhb : st.ninbox;
    size_t w = 0;
    uint8_t k = 0;
    for (; *at < total && k < 255u; (*at)++, k++) {
        struct oproto_js8_row x = { OPROTO_JS8_NO_CMD, 0, 0, 0, 0, 0, 0, NULL, NULL };
        int64_t t;
        if (table != OPROTO_JS8_INBOX) {
            const struct js8_heard *h = table == OPROTO_JS8_HEARTBEATS ? &st.hb[*at] : &st.act[*at];
            x.snr = h->snr; x.hz = h->hz; x.call = h->call; x.text = h->grid; t = h->last_ms;
        } else {
            const struct js8_mail *b = &st.inbox[*at];
            x.cmd = b->cmd < 0 || b->cmd > 254 ? OPROTO_JS8_NO_CMD : (uint8_t)b->cmd;
            x.flags = b->lost ? 1u : 0u; x.call = b->from; x.text = b->text; t = b->t_ms;
        }
        x.ncall = (uint8_t)slen(x.call, OPROTO_JS8_CALL_MAX);
        x.ntext = (uint8_t)slen(x.text, OPROTO_JS8_TEXT_MAX);
        x.age_s = t_now > t ? (uint32_t)((t_now - t) / 1000) : 0u;
        const size_t d = oproto_js8_row_put(rows + w, cap - w, &x);
        if (!d) break;
        w += d;
    }
    *n = k;
    *len = (uint16_t)w;
    return *at >= total ? OPROTO_FT8_LAST : 0u;
}

#ifdef PMR171_RX_ONLY
bool Pmr171Js8_TxView(uint8_t *run, uint8_t *frame, uint8_t *frames, const char **text, bool *autoreply)
{
    (void)run; (void)frame; (void)frames; (void)text; (void)autoreply;
    return false;
}
#else
/* FT8's station (ids 525-530), the GPS grid over it when GPS GRID is on */
static void station(char *call, char *grid)
{
    char t[24];
    Pmr171Ft8_StationText(t, sizeof t);
    char *g = strchr(t, ' ');
    if (g) *g++ = 0;
    snprintf(call, 12, "%.11s", t);
    snprintf(grid, 5, "%.4s", g ? g : "");
    char p[9];
    if (Pmr171Gps_Grid(p, 4) == 4) { memcpy(grid, p, 4); grid[4] = 0; }
}

static bool usb_dig(void) { return J && ts.dmod_mode == DEMOD_USB && ts.tx_audio_source == TX_AUDIO_DIG; }

int Pmr171Js8_Send(int port, uint8_t action, uint16_t value, const uint8_t *t, uint16_t n)
{
    if (action == OPROTO_JS8_STOP) { js8_run_stop(&RUN, JS8R_S_LINK); return 0; }
    op_ms = HAL_GetTick();
    if (action == OPROTO_JS8_AUTO) {
        if (value > OPROTO_JS8_AUTO_MAX) return OPE_BAD_VALUE;
        auto_bits = (uint8_t)value;
        auto_port = port;
        st.set.autoreply = auto_bits;
        return 0;
    }
    if (action > OPROTO_JS8_CQ) return OPE_BAD_VALUE;
    if (Pmr171Crypt_ClearRefuse(PMR171_CRYPT_NO_JS8)) return OPE_TX_REFUSED;   /* Crypt on: JS8 isn't sealed */
    if (!usb_dig()) return OPE_TX_REFUSED;
    char text[JS8_TEXT_LEN], call[12], grid[5];
    if (n >= sizeof text) return OPE_BAD_VALUE;
    memcpy(text, t, n);
    text[n] = 0;
    station(call, grid);
    if (js8_run_start(&RUN, sub, action, call, grid, value, text, pmr171_ft8_wd, op_ms) != JS8R_OK) return OPE_BAD_VALUE;
    run_port = port;
    last_hz = value;
    return 0;
}

/* a reply js8_station_heard made: only while the setting is on, the link that set it holds control, the operator's
 * watchdog has time left and nothing sends; the same start, TX check and stops as the link's, never queued or retried */
static void auto_reply(const char *reply, uint32_t now)
{
    if (!auto_bits || RUN.run != JS8R_IDLE || !usb_dig() || !Pmr171Oproto_InControl(auto_port)
        || now - op_ms >= (uint32_t)pmr171_ft8_wd * 60000u) return;
    char call[12], grid[5];
    station(call, grid);
    if (js8_run_start(&RUN, sub, JS8R_TEXT, call, grid, last_hz, reply, pmr171_ft8_wd, op_ms) == JS8R_OK) RUN.autoreply = 1;
}

int Pmr171Js8_TxMsg(struct oproto_msg *m)
{
    m->type = OP_JS8_TX;
    m->u.js8_tx.run = RUN.run;
    m->u.js8_tx.frame = (uint8_t)(RUN.n ? RUN.i + 1u : 0u);
    m->u.js8_tx.frames = RUN.n;
    m->u.js8_tx.stop = RUN.stop;
    m->u.js8_tx.flags = RUN.autoreply ? OPROTO_JS8_TX_AUTO : 0u;
    m->u.js8_tx.hz = RUN.hz;
    m->u.js8_tx.wd_s = (uint16_t)js8_run_wd_left(&RUN, HAL_GetTick());
    m->u.js8_tx.len = (uint16_t)slen(RUN.text, OPROTO_JS8_TEXT_MAX);
    m->u.js8_tx.text = (const uint8_t *)RUN.text;
    return true;
}

bool Pmr171Js8_Keyed(void) { return js8_run_keyed(&RUN); }
uint8_t Pmr171Js8_TxAudio(void) { return tx_audio == 2u && tx_done ? 1u : tx_audio; }
uint32_t Pmr171Js8_TxFill(float *out, uint32_t n)
{
    const uint32_t got = js8_tx_fill(&tx, out, n);
    if (got < n) tx_done = 1;
    return got;
}

bool Pmr171Js8_TxView(uint8_t *run, uint8_t *frame, uint8_t *frames, const char **text, bool *autoreply)
{
    if (RUN.run == JS8R_IDLE || !RUN.n) return false;
    *run = RUN.run;
    *frame = (uint8_t)(RUN.i + 1u);
    *frames = RUN.n;
    *text = RUN.text;
    *autoreply = RUN.autoreply != 0;
    return true;
}

/* as the FT8 glue's send_tick: the key-up asked through the TX check, the samples at the TX path's rate */
void Pmr171Js8_SendTick(uint32_t now, int64_t off)
{
    if (RUN.run != JS8R_IDLE && (!usb_dig() || RUN.sub != sub)) js8_run_stop(&RUN, JS8R_S_MODE);
    const uint8_t o = Pmr171Ft8_Others();
    const struct js8_run_in in = {
        .utc_ms = (int64_t)now + off + drift, .ms = now, .tx_on = ts.txrx_mode == TRX_MODE_TX, .pending = ts.ptt_req,
        .audio_done = tx_done, .other = (o & 1u) != 0u,
        .link_up = (uint8_t)Pmr171Oproto_InControl(RUN.autoreply ? auto_port : run_port), .other_tx = (o & 2u) != 0u,
    };
    uint32_t lead = 0;
    switch (js8_run_tick(&RUN, &in, &lead)) {
    case JS8R_KEY:
        tx_done = 0;
        tx_audio = 1;                               /* silence, not the PC's audio, while keyed for a send */
        if (!RadioManagement_IsTxDisabled()         /* as CAT TX; otherwise no TX shows and js8_run stops, refused */
                && !Pmr171Crypt_ClearRefuse(PMR171_CRYPT_NO_JS8))   /* Crypt on: automatic replies too */
            RadioManagement_Request_TxOn();         /* the TX check again in RadioManagement_SwitchTxRx */
        break;
    case JS8R_AUDIO: {
        const struct js8_air *f = js8_run_frame(&RUN);
        if (js8_tx_prepare(&tx, (enum js8_sub)RUN.sub, f->text, f->i3, (float)RUN.hz, AUDIO_SAMPLE_RATE, lead) == 0) {
            __DSB();
            tx_audio = 2;
        } else
            js8_run_stop(&RUN, JS8R_S_DONE);        /* doesn't encode: unkeyed next pass */
        break;
    }
    case JS8R_UNKEY:
        tx_audio = 1;                               /* silence until TX is off: never the PC's audio */
        RadioManagement_Request_TxOff();
        break;
    default:
        break;
    }
    if (js8_run_audio_free(&RUN, &in)) tx_audio = 0;
    /* JS8_TX to the links when it changes (the watchdog by the minute) */
    const uint16_t wd_min = (uint16_t)((js8_run_wd_left(&RUN, now) + 59u) / 60u);
    if (pushed_tx.run != RUN.run || pushed_tx.i != RUN.i || pushed_tx.n != RUN.n || pushed_tx.stop != RUN.stop
        || pushed_tx.wd_min != wd_min || strcmp(pushed_tx.text, RUN.text) != 0) {
        struct oproto_msg m;
        Pmr171Js8_TxMsg(&m);
        if (Pmr171Oproto_PushFt8(&m) != 0) {        /* -1: no link wants it; else wait for room */
            pushed_tx.run = RUN.run; pushed_tx.i = RUN.i; pushed_tx.n = RUN.n; pushed_tx.stop = RUN.stop;
            pushed_tx.wd_min = wd_min;
            memcpy(pushed_tx.text, RUN.text, sizeof pushed_tx.text);
        }
    }
}
#endif

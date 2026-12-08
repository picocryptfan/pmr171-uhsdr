/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: APRS sending on FM, 1200 baud AFSK (Bell 202). Position beacons on APRS BEACON's
 * interval (firmware/packet/beacon.c: the first a few seconds after it's turned on, none without a
 * GPS fix, held up to 10 s while the channel is busy, then that turn skipped), and frames a link in
 * control sends with PACKET flags bit 0. Each send asks for TX as CAT TX and FT8 do:
 * RadioManagement_Request_TxOn, so the TX check (TX lock, the TX range, the filter and PA bound)
 * runs in RadioManagement_SwitchTxRx and every protection holds; under PMR171_RX_ONLY that entry
 * refuses every request. A refused key-up ends that send, never retried. A trip, the TX timer, a
 * panel key or another source's TX, a mode change away from FM, APRS BEACON turned off (a beacon),
 * the link losing control (a link's frame) or the link's PTT off ends it at once. The samples
 * replace the TX audio in the FM branch of the TX processor (Pmr171Aprs_TxAudio), whatever the
 * TX source; silence from the key-up until the TX is on, and from the end until TX is off.
 * Each frame sent goes to the links as PACKET with flags bit 0.
 * A send needs the TX audio to run through that FM branch: with USB IQ (DIGIQ), a digital mode, CW
 * text or no frequency translation it is refused, and ends if that changes. Whatever the audio path
 * does (a mute that skips the branch), a send ends once the frame's bits at 1200 baud and
 * APRS_END_MS have passed since TX came on. A frequency change while keyed ends it. A link's frame
 * needs control on its port. A change of APRS BEACON never brings the next beacon nearer than the
 * interval after the last key-up. Under PMR171_RX_ONLY none of the send code is built.
 */
#include <string.h>
#include "uhsdr_board.h"                /* first: UHSDR's bool (no <stdbool.h> ahead of it) */
#include "radio_management.h"
#ifndef APRS_GLUE_HOST
#include "audio_driver.h"               /* UHSDR's own headers, all ahead of ours (oproto.h brings <stdbool.h>) */
#include "cat_driver.h"
#endif
#include "oproto.h"
#include "afsk.h"
#include "ax25.h"
#include "beacon.h"
#include "pmr171_aprs_glue.h"
#include "kissport.h"
#ifndef APRS_GLUE_HOST
#include "gps.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_gps_glue.h"
#include "pmr171_keys_glue.h"
#include "pmr171_vox_glue.h"
#ifndef APRS_GLUE_HOST
#include "txprotect.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_dec_glue.h"     /* pmr171_decoder: APRS receive on */
#include "decrx.h"
#include "aprsapp_rx.h"
#endif
#endif

#define APRS_PRE        40u         /* flags before the frame, 267 ms: the key-up settles (TXDELAY) */
#define APRS_TAIL       3u
#define APRS_PRE_MAX    75u         /* a KISS TX delay of 500 ms: the longest frame ends inside 4 s */
#define APRS_TAIL_MAX   15u         /* a KISS TX tail of 100 ms */
#define KISS_WAIT_MS    10000u      /* a KISS frame not sent this long (a busy channel): dropped */
/* KISS's hold of the channel: keyed time adds up across KISS sends while the gaps between them are
 * under KISS_HOLD_GAP_MS; at the TX timer's time (KISS_HOLD_NO_TOT_MS with it off) KISS sends stop
 * for KISS_REST_MS and frames in that time are dropped. Beacons, links and FT8 don't count. */
#define KISS_HOLD_GAP_MS    2000u
#define KISS_HOLD_NO_TOT_MS 30000u
#define KISS_REST_MS        10000u
#define APRS_KEY_MS     1000u       /* TX not on this long after the request: refused */
#define APRS_TX_LEVEL   16384.0f    /* the peak, full scale -6 dB, as FT8's */
#define APRS_BAUD       1200u
/* past the frame's own time: the key-up mute that holds the first samples back (tens of ms), a
 * main-loop pass or two before the end is seen, and the codec's buffers; a 328-byte frame ends by
 * about 3.4 s, well inside the 5 s idle that drops a Bluetooth link */
#define APRS_END_MS     500u

uint8_t pmr171_aprs_int = APRS_INT_DEFAULT;
uint8_t pmr171_aprs_ssid = APRS_SSID_DEFAULT;
uint8_t pmr171_aprs_path = APRS_PATH_DEFAULT;
uint8_t pmr171_aprs_sym = APRS_SYM_DEFAULT;
uint8_t pmr171_kiss_tnc = KISS_TNC_DEFAULT;

#ifndef PMR171_RX_ONLY
/* the longest a send may hold TX once it is on: the bits at 1200 baud, rounded up, and the margin */
static uint32_t aprs_send_ms(size_t bits)
{
    return (uint32_t)((bits * 1000u + APRS_BAUD - 1u) / APRS_BAUD) + APRS_END_MS;
}

/* the radio around a send; the host test (firmware/test/test_aprs_glue.c) gives its own */
#ifdef APRS_GLUE_HOST
bool env_other(void);
bool env_busy(void);
bool env_fix(int32_t *lat_e7, int32_t *lon_e7);
void env_call(char *call, size_t cap);
int  env_in_control(int port);
void env_push(const uint8_t *f, uint16_t n);
bool env_fm_path(void);
uint32_t env_freq(void);
void env_refused(int port, uint8_t seq);
uint32_t env_tot_ms(void);
uint16_t Pmr171Crypt_Seal(const uint8_t *f, uint16_t n, uint8_t *out, uint16_t max, uint8_t *err);
#else
/* a panel key, or another source holds or asks for TX (CAT, the link's PTT, VOX, tune, FT8) */
static bool env_other(void)
{
    return Pmr171Keys_Physical() != 0u || CatDriver_CatPttActive() || Pmr171Oproto_PttActive()
           || Pmr171Vox_Holding() || ts.tune || Pmr171Ft8_Holding();
}
/* a signal on the channel: the FM squelch open (with the squelch off, nothing counts as busy) */
static bool env_busy(void) { return ts.fm_sql_threshold != 0u && !ads.fm_conf.squelched; }
static bool env_fix(int32_t *lat_e7, int32_t *lon_e7)
{
    struct gps_fix f;
    char g[9];
    (void)Pmr171Gps_Now(&f, g);                 /* fix 0 when stale or off */
    if (f.fix == 0u) return false;
    *lat_e7 = f.lat_e7;
    *lon_e7 = f.lon_e7;
    return true;
}
/* FT8 STATION's callsign: one call for the radio */
static void env_call(char *call, size_t cap)
{
    char st[17];
    Pmr171Ft8_StationText(st, sizeof st);
    char *const sp = strchr(st, ' ');
    if (sp) *sp = 0;
    strncpy(call, st, cap - 1u);
    call[cap - 1u] = 0;
}
static int env_in_control(int port) { return Pmr171Oproto_InControl(port); }
static void env_push(const uint8_t *f, uint16_t n)
{
    struct oproto_msg m;
    memset(&m, 0, sizeof m);
    m.type = OP_PACKET;
    m.u.packet.port = 0;
    m.u.packet.flags = OPROTO_PACKET_OWN;
    m.u.packet.len = n;
    m.u.packet.frame = f;
    (void)Pmr171Oproto_PushDecode(&m);          /* once: no link, or no room, and it's gone */
}
/* the TX audio goes through the TX processor's FM branch, where Pmr171Aprs_TxAudio runs: not USB IQ
 * (DIGIQ, whose branch comes first), no digital mode or CW text, frequency translation on */
static bool env_fm_path(void)
{
    return ts.tx_audio_source != TX_AUDIO_DIGIQ && !ts.dvmode && !ts.cw_text_entry && ts.iq_freq_mode != 0;
}
static uint32_t env_freq(void) { return df.tune_new; }
static void env_refused(int port, uint8_t seq) { Pmr171Oproto_SendError(port, OPE_TX_REFUSED, OP_PACKET, seq); }
/* the TX timer's time, KISS's cap on its hold of the channel */
static uint32_t env_tot_ms(void)
{
    const uint8_t s = pmr171_tot_timer;
    return s >= TXPR_TOT_MIN && s <= TXPR_TOT_MAX ? s * 1000u : KISS_HOLD_NO_TOT_MS;
}
#endif

enum { A_IDLE = 0, A_KEY, A_SEND };
enum { W_BEACON = 1, W_LINK, W_KISS };

static struct bcn B;
static uint8_t bcn_min = 0xFFu;
static uint8_t st, why, last_stop;
static int link_port = -1;
static uint8_t link_seq;
static uint32_t t0, t_on, send_ms, f_on, bcn_last;
static bool bcn_any;                            /* a beacon asked for TX since power-up, at bcn_last */
static uint8_t frame[OPROTO_PACKET_MAX];
static uint16_t flen;
static uint8_t clr[OPROTO_PACKET_MAX];         /* the frame as given, for PACKET to the app once sent */
static uint16_t clen;
static uint8_t lv[(HDLC_TX_BITS(OPROTO_PACKET_MAX, APRS_PRE_MAX, APRS_TAIL_MAX) + 7u) / 8u];
static struct afsk_mod M;
static volatile uint8_t aud;                    /* 0 off, 1 keyed for a send: silence, 2 the samples */
static volatile uint8_t aud_done;               /* the samples are all out */
static unsigned acc_pre = APRS_PRE, acc_tail = APRS_TAIL;   /* flags; KISS's TX delay and tail once set */
static struct kiss_settings acc = { 50, 63, 10, 0, 0 };    /* KISS's channel access (kiss_defaults), not stored */
static uint8_t kq[OPROTO_PACKET_MAX];                       /* a KISS frame waiting for the channel */
static uint16_t kq_n;
static int kq_port;
static uint32_t kq_t0, kq_next, kiss_drops, rs = 0x2545F491u;
static uint32_t kiss_ctl_drops, kiss_close_drops, kiss_rest_drops;  /* dropped or ended: control, the port closed, the rest */
static uint32_t kiss_held, kiss_off, kiss_rest_t0;     /* keyed time added up, the last KISS send's end, the rest's start */
static bool kiss_rest;

/* a link on a port other than the KISS frame's in control */
static bool kiss_other_ctl(int port)
{
    for (int i = 0; i < 2; i++)
        if (i != port && env_in_control(i)) return true;
    return false;
}

static void end(uint8_t why_stop)
{
    const bool tx = ts.txrx_mode == TRX_MODE_TX || ts.ptt_req;
    const uint32_t now = HAL_GetTick();
    if (why == W_KISS) {
        if (st == A_SEND) kiss_held += now - t_on;
        kiss_off = now;
        if (why_stop == APRS_S_HOLD) {
            kiss_rest = true;
            kiss_rest_t0 = now;
            kiss_held = 0;
        }
    }
    st = A_IDLE;
    if (why == W_LINK && why_stop == APRS_S_REFUSED) env_refused(link_port, link_seq);   /* not left silent */
    link_port = -1;
    last_stop = why_stop;
    if (why_stop == APRS_S_OTHER || !tx) { aud = 0; return; }   /* another's TX: its own audio */
    aud = 1;                                    /* silence until TX is off: never the mic */
    RadioManagement_Request_TxOff();
}

/* KISS's TX delay and tail are KISS's own: beacons and link sends keep the defaults (note 5) */
static unsigned pre_of(uint8_t w)  { return w == W_KISS ? acc_pre : APRS_PRE; }
static unsigned tail_of(uint8_t w) { return w == W_KISS ? acc_tail : APRS_TAIL; }

static int start(uint8_t w, int port, uint32_t now)
{
    uint8_t err = 0;
    memcpy(clr, frame, flen);
    clen = flen;
    flen = Pmr171Crypt_Seal(clr, clen, frame, sizeof frame, &err);   /* Crypt on: sealed, or refused here */
    if (flen == 0u) return err;
    const size_t nb = hdlc_tx_build(frame, flen, pre_of(w), tail_of(w), lv, sizeof lv * 8u);
    struct afsk_cfg c;
    afsk_cfg_bell202(&c, (float)AUDIO_SAMPLE_RATE);
    if (nb == 0u || !afsk_mod_init(&M, &c, 1.0f)) return OPE_BAD_VALUE;
    afsk_mod_start(&M, lv, nb);
    send_ms = aprs_send_ms(nb);
    aud_done = 0;
    aud = 1;
    st = A_KEY;
    why = w;
    link_port = port;
    t0 = now;
    if (!RadioManagement_IsTxDisabled())        /* as CAT TX; otherwise no TX shows and it ends, refused */
        RadioManagement_Request_TxOn();         /* the TX check again in RadioManagement_SwitchTxRx */
    return 0;
}

static void run(uint32_t now)
{
    if (env_other()) { end(APRS_S_OTHER); return; }
    if (ts.tx_stop_req) { end(APRS_S_STOP); return; }
    if (ts.dmod_mode != DEMOD_FM) { end(APRS_S_MODE); return; }
    if (why == W_BEACON && pmr171_aprs_int == 0u) { end(APRS_S_OFF); return; }
    if (why == W_LINK && !env_in_control(link_port)) { end(APRS_S_LINK); return; }
    if (why == W_KISS && pmr171_kiss_tnc == 0u) { end(APRS_S_OFF); return; }
    if (why == W_KISS && kiss_other_ctl(link_port)) {
        kiss_ctl_drops++;
        if (kq_n) { kq_n = 0; kiss_ctl_drops++; }
        end(APRS_S_LINK);
        return;
    }
    if (!env_fm_path()) { end(APRS_S_PATH); return; }
    if (st == A_KEY) {
        if (ts.txrx_mode == TRX_MODE_TX) {
            st = A_SEND;
            t_on = now;
            if (why == W_KISS && now - kiss_off >= KISS_HOLD_GAP_MS) kiss_held = 0;   /* a gap: a fresh hold */
            f_on = env_freq();                  /* taken once TX is on: the key-up may set the dial back */
            __DSB();
            aud = 2;
        } else if (!ts.ptt_req || now - t0 >= APRS_KEY_MS)
            end(APRS_S_REFUSED);                /* the request gone and no TX: not asked again */
        return;
    }
    if (ts.txrx_mode != TRX_MODE_TX) { end(APRS_S_ENDED); return; }   /* a trip, the TX timer, ... */
    if (env_freq() != f_on) { end(APRS_S_FREQ); return; }
    if (why == W_KISS && kiss_held + (now - t_on) >= env_tot_ms()) { end(APRS_S_HOLD); return; }
    if (aud_done) {
        env_push(clr, clen);
        end(APRS_S_DONE);
    } else if (now - t_on >= send_ms)
        end(APRS_S_TIME);                       /* the samples never ran out: the audio skipped the FM branch */
}

static uint8_t rnd8(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (uint8_t)(rs >> 24); }

/* A KISS frame: p-persistence each slot time while the channel is clear, as a TNC does; dropped
 * after KISS_WAIT_MS, or once KISS TNC is off or the radio leaves the FM path. */
static bool kiss_turn(uint32_t now)
{
    if (kiss_rest && now - kiss_rest_t0 < KISS_REST_MS) { kq_n = 0; kiss_rest_drops++; return false; }
    kiss_rest = false;
    if (kiss_other_ctl(kq_port)) { kq_n = 0; kiss_ctl_drops++; return false; }   /* a link took control */
    if (pmr171_kiss_tnc == 0u || ts.dmod_mode != DEMOD_FM || !env_fm_path() || now - kq_t0 >= KISS_WAIT_MS) {
        kq_n = 0;
        kiss_drops++;
        return false;
    }
    if ((int32_t)(now - kq_next) < 0) return false;
    kq_next = now + 10u * acc.slottime;
    const bool busy = aud || env_busy() || env_other() || ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req;
    if (!kiss_may_send(&acc, busy, rnd8())) return false;
    memcpy(frame, kq, kq_n);
    flen = kq_n;
    kq_n = 0;
    return start(W_KISS, kq_port, now) == 0;
}

void Pmr171Aprs_Tick(void)
{
    const uint32_t now = HAL_GetTick();
    if (bcn_min != pmr171_aprs_int) {
        bcn_min = pmr171_aprs_int;
        bcn_set(&B, bcn_min, now);
        if (bcn_any && B.interval_ms != 0u && (int32_t)(B.next_ms - (bcn_last + B.interval_ms)) < 0)
            B.next_ms = bcn_last + B.interval_ms;   /* changing it never beacons faster than the interval */
    }
    if (st != A_IDLE) { run(now); return; }
    if (aud && ts.txrx_mode != TRX_MODE_TX && !ts.ptt_req) aud = 0;
    if (kq_n && kiss_turn(now)) return;
    if (B.interval_ms == 0u || (int32_t)(now - B.next_ms) < 0) return;
    int32_t lat = 0, lon = 0;
    char call[17];
    env_call(call, sizeof call);
    flen = 0;
    if (ts.dmod_mode == DEMOD_FM && env_fm_path() && env_fix(&lat, &lon))
        flen = (uint16_t)bcn_frame(call, pmr171_aprs_ssid, pmr171_aprs_path, pmr171_aprs_sym, lat, lon, frame, sizeof frame);
    const bool busy = aud || env_busy() || env_other() || ts.txrx_mode != TRX_MODE_RX || ts.ptt_req || ts.tx_stop_req;
    if (bcn_tick(&B, now, flen != 0u, busy) == BCN_SEND) {
        bcn_last = now;
        bcn_any = true;
        (void)start(W_BEACON, -1, now);
    }
}

int Pmr171Aprs_Holding(void) { return st != A_IDLE; }

void Pmr171Aprs_Stop(void) { if (st != A_IDLE) end(APRS_S_STOP); }

int Pmr171Aprs_SendFrame(int port, uint8_t seq, const uint8_t *f, uint16_t n)
{
    static struct ax25_frame d;
    if (!env_in_control(port)) return OPE_LISTEN_ONLY;  /* checked again here: a held frame's replay */
    if (n < OPROTO_PACKET_MIN || n > sizeof frame || !ax25_decode(f, n, &d)) return OPE_BAD_VALUE;
    if (ts.dmod_mode != DEMOD_FM || !env_fm_path()) return OPE_TX_REFUSED;
    if (st != A_IDLE || aud || env_other() || ts.txrx_mode != TRX_MODE_RX || ts.ptt_req) return OPE_BUSY;
    memcpy(frame, f, n);
    flen = n;
    link_seq = seq;
    return start(W_LINK, port, HAL_GetTick());
}

/* KISS has no control handshake: the KISS TNC setting allows it, and a link on another port in
 * control keeps it out. The frame waits for the channel (kiss_turn), then takes the link's path. */
int Pmr171Aprs_SendKiss(int port, const uint8_t *f, uint16_t n)
{
    static struct ax25_frame d;
    if (pmr171_kiss_tnc == 0u) return OPE_TX_REFUSED;
    if (n < OPROTO_PACKET_MIN || n > sizeof kq || !ax25_decode(f, n, &d)) return OPE_BAD_VALUE;
    if (ts.dmod_mode != DEMOD_FM || !env_fm_path()) return OPE_TX_REFUSED;
    if (kiss_other_ctl(port)) return OPE_LISTEN_ONLY;
    if (kq_n) return OPE_BUSY;
    memcpy(kq, f, n);
    kq_n = n;
    kq_port = port;
    kq_t0 = kq_next = HAL_GetTick();
    return 0;
}

void Pmr171Aprs_KissClosed(int port)
{
    if (kq_n && kq_port == port) { kq_n = 0; kiss_close_drops++; }
    if (st != A_IDLE && why == W_KISS && link_port == port) { kiss_close_drops++; end(APRS_S_CLOSED); }
}

void Pmr171Aprs_KissAccess(const struct kiss_settings *s)
{
    if (pmr171_kiss_tnc == 0u) return;          /* KISS commands act only with KISS TNC on (note 5) */
    kiss_access_clamp(s, &acc);
    acc_pre = kiss_preamble_flags(&acc, APRS_BAUD);
    const unsigned t = (10u * acc.txtail * APRS_BAUD + 7999u) / 8000u;
    acc_tail = t > APRS_TAIL ? t : APRS_TAIL;
}

/* the TX processor's FM branch, in the audio interrupt: while a send is keyed it replaces the samples */
void Pmr171Aprs_TxAudio(AudioSample_t *a, uint16_t n)
{
    if (!aud) return;
    uint16_t i = 0;
    if (aud == 2u && !aud_done && ts.txrx_mode == TRX_MODE_TX) {
        float x[32];
        while (i < n) {
            const size_t left = (size_t)n - i;
            const size_t k = left < 32u ? left : 32u;
            const size_t got = afsk_mod_render(&M, x, k);
            for (size_t j = 0; j < got; j++) a[i + j].l = a[i + j].r = (__typeof__(a->l))(x[j] * APRS_TX_LEVEL);
            i += (uint16_t)got;
            if (got < k) { aud_done = 1; break; }
        }
    }
    for (; i < n; i++) a[i].l = a[i].r = 0;
}
#else
/* receive only: no send code, nothing to tick, hold or stop */
void Pmr171Aprs_Tick(void) {}
int Pmr171Aprs_Holding(void) { return 0; }
void Pmr171Aprs_Stop(void) {}
int Pmr171Aprs_SendKiss(int port, const uint8_t *f, uint16_t n) { (void)port; (void)f; (void)n; return OPE_TX_REFUSED; }
void Pmr171Aprs_KissAccess(const struct kiss_settings *s) { (void)s; }
void Pmr171Aprs_KissClosed(int port) { (void)port; }
#endif

const char *Pmr171Aprs_PathName(uint8_t i)
{
    static const char *const names[APRS_PATH_MAX + 1u] = { "NONE", "WIDE1-1", "WIDE1+2" };
    return names[i <= APRS_PATH_MAX ? i : 0u];
}
const char *Pmr171Aprs_SymbolName(uint8_t i) { const char *s = bcn_symbol_name(i); return s ? s : "CAR"; }

/* ---- the APRS app: frames heard filed, its screen's reads. Receive only: nothing here sends. ---- */
#ifndef APRS_GLUE_HOST   /* the host glue test builds the sending only; firmware/aprsapp has its own tests */
static aa_store_t app;                          /* zeroed at start: an empty store */
static void my_call(char *out, size_t n)        /* the beacon's source: FT8 STATION's call and the APRS SSID */
{
    char st[17];
    Pmr171Ft8_StationText(st, sizeof st);
    char *const sp = strchr(st, ' ');
    if (sp) *sp = 0;
    if (pmr171_aprs_ssid) snprintf(out, n, "%s-%u", st, (unsigned)pmr171_aprs_ssid);
    else snprintf(out, n, "%s", st);
}
void Pmr171Aprs_FrameRx(const uint8_t *f, uint16_t n)
{
    char me[16];
    my_call(me, sizeof me);
    (void)aa_rx(&app, f, n, me, HAL_GetTick() / 1000u);
}
void Pmr171Aprs_Screen(aa_screen_t *v)
{
    memset(v, 0, sizeof *v);
    v->now = HAL_GetTick() / 1000u;
    aa_expire(&app, v->now);
    v->st = &app;
    struct gps_fix f;
    char g[9];
    (void)Pmr171Gps_Now(&f, g);                 /* fix 0 when stale or off */
    if (f.fix) { v->fix = 1; v->lat = f.lat_e7 / 10; v->lon = f.lon_e7 / 10; }
    v->rx_on = pmr171_decoder == DECRX_APRS;
#ifndef PMR171_RX_ONLY
    v->beacon_min = pmr171_aprs_int;
    if (bcn_any) { v->beacon_sent = 1; v->beacon_ago = (HAL_GetTick() - bcn_last) / 1000u; }
#endif
}
#endif

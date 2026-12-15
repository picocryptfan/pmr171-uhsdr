/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: Olivia and Contestia receive (firmware/olivia). pmr171_ft8_glue.c opens it on the mode
 * arena when id 523 is 8 (OLIVIA), so FT8, FT4, JS8 and WSPR are off while it runs, and SSTV, WEFAX
 * or FreeDV holding the arena refuse its claim (a notice on the link, BUSY on the menu row). The
 * main loop drains the tap's ring (12 or 24 kHz) a pass at a time, resamples it to 8 kHz
 * (firmware/rsmp: polyphase, Blackman-windowed sinc, -6 dB at 3.8 kHz, 1.2 kHz transition, 110
 * taps at 24 kHz: 55 multiply-adds an output from 12 kHz, 110 from 24 kHz) and feeds the receiver;
 * nothing here runs in the audio interrupt. Each second of audio is timed with the DWT cycle
 * counter into pmr171_olivia_time. The text goes into the kbd-rx ring as TEXT source 8. */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#ifndef PMR171_RX_ONLY
#include "radio_management.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_keys_glue.h"
#endif
#include "arena.h"
#include "olivia.h"
#include "rsmp.h"
#include "pmr171_kbdrx_glue.h"
#include "pmr171_olivia_glue.h"
#ifndef PMR171_RX_ONLY
#include "oproto.h"
#endif

uint8_t pmr171_olivia_pair = OLIVIA_PAIR_DEFAULT;
uint16_t pmr171_olivia_centre = OLIVIA_CENTRE_DEFAULT;
volatile struct pmr171_olivia_time pmr171_olivia_time __attribute__((used));

static const uint16_t pairs[8][2] = { {4,125}, {4,250}, {8,250}, {8,500}, {16,500}, {16,1000}, {32,1000}, {64,2000} };
static const char *const owners[] = { "", "FT8", "FT4", "WSPR", "FREEDV", "SSTV", "JS8", "WEFAX", "OLIVIA" };
static struct arena *Ar;
static struct ol_rx *O;
#ifdef PMR171_RX_ONLY
#define T ((struct ol_tx *)0)                 /* no sender in the receive-only image */
#else
static struct ol_tx *volatile T;          /* the sender, in the arena while a burst is on */
static void ov_cancel(bool drop);
static void ov_free(bool back);
#endif
static struct rsmp S;                     /* the receiver's, or the sender's while a burst is on */
static uint8_t t_pair, refused;           /* the last start's settings and result */
static uint16_t t_centre;
static uint32_t t_rate, t_ms, samp;
static uint64_t cyc;

static void pair_of(uint8_t p, uint8_t *kind, uint16_t *tones, uint16_t *bw)
{
    if (p > OLIVIA_PAIR_MAX) p = OLIVIA_PAIR_DEFAULT;
    *kind = p >= 8u ? OL_CONTESTIA : OL_OLIVIA;
    *tones = pairs[p & 7u][0];
    *bw = pairs[p & 7u][1];
}

void Pmr171Olivia_Name(uint8_t pair, char *out, uint32_t cap)
{
    uint8_t k; uint16_t t, b;
    pair_of(pair, &k, &t, &b);
    snprintf(out, cap, "%s %u/%u", k == OL_CONTESTIA ? "CONTESTIA" : "OLIVIA", (unsigned)t, (unsigned)b);
}

/* main loop to the ring the audio interrupt also fills: the interrupt held off for each character */
static void put(uint8_t source, char c)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    Pmr171KbdRx_Char(source, c);
    __set_PRIMASK(pm);
}

static void notice(const char *s)
{
    while (*s) put(7u, *s++);
    put(7u, '\n');
}

uint8_t Pmr171Olivia_Open(struct arena *a, uint32_t rate)
{
    if (O) return OLIVIA_OK;
    const uint8_t was = refused;
    uint8_t k; uint16_t t, b;
    t_pair = pmr171_olivia_pair;
    t_centre = pmr171_olivia_centre;
    t_rate = rate;
    t_ms = HAL_GetTick();
    pair_of(t_pair, &k, &t, &b);
    enum arena_rc rc = ARENA_OK;
    char m[48];
    if (rsmp_init(&S, rate, OL_RATE, 3800.0f, 1200.0f)) {
        refused = OLIVIA_BAD_RATE;
        snprintf(m, sizeof m, "OLIVIA: TAP RATE %lu REFUSED", (unsigned long)rate);
    } else if ((O = ol_rx_open(a, ARENA_OLIVIA, k, t, b, (float)t_centre, 0u, &rc)) != NULL) {
        refused = OLIVIA_OK;
        Ar = a;
        samp = 0;
        cyc = 0;
        pmr171_olivia_time.magic = PMR171_OLIVIA_MAGIC;
        pmr171_olivia_time.bytes = (uint32_t)a->used;
        pmr171_olivia_time.cyc_last = 0;
        pmr171_olivia_time.seconds = 0;
        return OLIVIA_OK;
    } else if (rc == ARENA_OK) {
        refused = OLIVIA_BAD_PAIR;
        snprintf(m, sizeof m, "OLIVIA: %u/%u AT %u HZ REFUSED", (unsigned)t, (unsigned)b, (unsigned)t_centre);
    } else {
        refused = OLIVIA_BUSY;
        snprintf(m, sizeof m, "OLIVIA: MODE ARENA HELD BY %s", a->owner < sizeof owners / sizeof owners[0] ? owners[a->owner] : "?");
    }
    if (refused != was) notice(m);
    return refused;
}

void Pmr171Olivia_Close(void)
{
#ifndef PMR171_RX_ONLY
    ov_cancel(true);                      /* a mode, pair, centre or rate change: the send ends, the rest dropped */
    ov_free(false);
#endif
    if (O) (void)ol_rx_close(O);
    O = NULL;
    refused = OLIVIA_OK;
}

_Bool Pmr171Olivia_IsOpen(void) { return O != NULL || T != NULL; }
uint8_t Pmr171Olivia_Refused(void) { return refused; }

_Bool Pmr171Olivia_Stale(void) { return (O || T) && (pmr171_olivia_pair != t_pair || pmr171_olivia_centre != t_centre); }

_Bool Pmr171Olivia_Retry(void)
{
    return !O && !T && (pmr171_olivia_pair != t_pair || pmr171_olivia_centre != t_centre
                  || (refused == OLIVIA_BUSY && HAL_GetTick() - t_ms >= 2000u));
}

void Pmr171Olivia_Feed(const float *x, uint32_t n)
{
    if (!O) return;
    static float b[264];                  /* 256 inputs from 12 kHz or more make at most 171 */
    const uint32_t c0 = DWT->CYCCNT;
    while (n) {
        const uint32_t k = n < 256u ? n : 256u;
        const uint32_t m = rsmp_run(&S, x, k, b, sizeof b / sizeof b[0]);
        ol_rx_feed(O, b, m);
        x += k;
        n -= k;
        samp += k;
    }
    cyc += DWT->CYCCNT - c0;
    if (samp >= t_rate) {
        const uint32_t c = (uint32_t)(cyc * t_rate / samp);
        pmr171_olivia_time.cyc_last = c;
        if (c > pmr171_olivia_time.cyc_max) pmr171_olivia_time.cyc_max = c;
        pmr171_olivia_time.seconds++;
        samp = 0;
        cyc = 0;
    }
}

void Pmr171Olivia_Run(void)
{
    if (!O) return;
    char t[32];
    const uint32_t n = ol_rx_read(O, t, sizeof t);
    for (uint32_t i = 0; i < n; i++)
        if (t[i]) put(OLIVIA_TEXT_SOURCE, t[i]);
}

#ifndef PMR171_RX_ONLY
/* ---- the sender: TEXT_SEND target 4, handed here by pmr171_cwtext_glue.c ----
 * RTTY's and PSK's rules (pmr171_cwtext_glue.c, dt_*): text waits in ov_q, held without "send now"; a
 * Send from receive, with nothing else keying or asking TX, takes it: the receiver leaves the arena, the
 * sender (struct ol_tx, 10 884 B) takes the same ARENA_OLIVIA claim, and TX is asked as the FT8 send asks
 * it, the TX check again in RadioManagement_SwitchTxRx. The audio interrupt (Pmr171Ft8_TxAudio) runs
 * ol_tx_fill and the resampler, S again (receive and send never at once), 8 kHz to the TX path's 48 kHz:
 * four 8 kHz samples, 24 out, a call; a symbol's shape is summed when its chunk starts. The main
 * loop encodes each block's symbols a block ahead (ol_tx_encode, ov_ahead), so the interrupt only shapes
 * them; a block not ready in time ends the burst as a stop does. pmr171_olivia_fill_cyc: the worst
 * cycles of one TxFill call since the burst started (the DWT counter, on since boot, pmr171_ft8_glue.c). The main loop
 * runs the rules. A burst takes its text whole: more text while it is on air is BUSY. When the text and
 * Olivia's tail are out the EOT push goes at once and TX is let go; once TX is down the receiver comes
 * back. Every stop ends TX and drops the rest with the drop push (queued 0, room OV_ROOM). */
#define OV_TARGET  4u
#define OV_ROOM    255u     /* characters a burst takes; at 32/1000 53 blocks of 2.05 s, 1 min 49 s (past the TX timer's
                               * shortest settings), at 4/125 130 blocks, about 4.4 minutes */
#define OV_WAIT_MS 1500u    /* no TX this long after asking: the TX check refused it */
#define OV_PUSH_MS 500u
#define OV_LEAD    1u       /* nul blocks before the text */
enum { OV_IDLE, OV_WAIT, OV_RUN };
static volatile uint8_t ov_audio;         /* the interrupt reads it: 0 off, 1 keyed (silence), 2 the samples */
static volatile uint8_t ov_done;          /* the interrupt: the burst is all out */
static volatile uint8_t ov_on, ov_state, ov_asked, ov_drop;   /* the EXTI's press clears the first three */
static uint8_t ov_held, ov_eot, ov_eotpush, ov_had, ov_oi, ov_on_n;
static char ov_q[OV_ROOM + 1u];
static uint16_t ov_qn;
static int ov_owner = -1;
static uint32_t ov_wait_ms, ov_push_ms;
static float ov_o[32];                    /* resampled samples the interrupt hasn't handed out */
volatile uint32_t pmr171_olivia_fill_cyc __attribute__((used));   /* SWD: --sym pmr171_olivia_fill_cyc */

static bool ov_mode_ok(void)
{
    return (O || T) && !Pmr171Olivia_Stale() && (ts.dmod_mode == DEMOD_USB || ts.dmod_mode == DEMOD_LSB)
        && ts.tx_audio_source == TX_AUDIO_DIG;   /* sideband-free: either sideband */
}

/* the send ended; TX let go if it asked, unless the operator's own PTT or key stopped it. Also the EXTI's. */
static void ov_cancel(bool drop)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (ov_on) {
        if (ov_asked && drop) RadioManagement_Request_TxOff();
        ov_drop = 1;
    }
    if (ov_audio == 2u) ov_audio = ov_asked && drop ? 1u : 0u;   /* silence until TX is down; the operator's TX: theirs */
    else if (ov_audio == 1u && !drop) ov_audio = 0u;
    ov_on = 0;
    ov_state = OV_IDLE;
    ov_asked = 0;
    ov_held = 0;
    ov_eot = 0;
    ov_qn = 0;
    __set_PRIMASK(pm);
}

/* the main loop, with the interrupt off T (ov_audio not 2): the sender out, the receiver back */
static void ov_free(bool back)
{
    if (T) {
        T = NULL;
        (void)arena_release(Ar, ARENA_OLIVIA);
    }
    ov_oi = ov_on_n = 0;
    if (!back || O || !Ar) return;
    uint8_t k; uint16_t t, b;
    enum arena_rc rc;
    pair_of(t_pair, &k, &t, &b);
    if (rsmp_init(&S, t_rate, OL_RATE, 3800.0f, 1200.0f) == 0)
        O = ol_rx_open(Ar, ARENA_OLIVIA, k, t, b, (float)t_centre, 0u, &rc);
    /* not back: Pmr171Olivia_IsOpen() false, and pmr171_ft8_glue.c opens it again */
}

/* a Send from receive: the receiver out, the sender in, TX asked */
static void ov_move(uint32_t now)
{
    uint8_t k; uint16_t t, b;
    pair_of(t_pair, &k, &t, &b);
    if (O) { (void)ol_rx_close(O); O = NULL; }
    struct ol_tx *x = arena_claim(Ar, ARENA_OLIVIA) == ARENA_OK
        ? (struct ol_tx *)arena_take(Ar, ARENA_OLIVIA, sizeof *x, 8u) : NULL;
    ov_q[ov_qn] = 0;
    const bool ok = x && ol_tx_prepare(x, k, t, b, (float)t_centre, ov_q, OV_LEAD) == 0
        && rsmp_init(&S, OL_RATE, AUDIO_SAMPLE_RATE, 3800.0f, 1200.0f) == 0;
    if (x) T = x;
    else if (Ar->owner == ARENA_OLIVIA) (void)arena_release(Ar, ARENA_OLIVIA);   /* claimed, the take failed */
    if (ok) ol_tx_sideband(x, ts.dmod_mode == DEMOD_LSB);   /* sideband-free: USB's RF order on LSB */
    if (ok) { x->ahead = 1; (void)ol_tx_encode(x); (void)ol_tx_encode(x); }   /* blocks 0 and 1 before the key-up */
    if (!ok) { ov_cancel(false); return; }     /* dropped with the drop push; the receiver back */
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (ov_on) {                              /* the EXTI's press may have ended the send since the check */
        ov_done = 0;
        ov_oi = ov_on_n = 0;
        pmr171_olivia_fill_cyc = 0;
        ov_audio = 2;
        ov_qn = 0;
        ov_state = OV_WAIT;
        ov_wait_ms = now;
        RadioManagement_Request_TxOn();       /* the TX check again in RadioManagement_SwitchTxRx */
        ov_asked = 1;
    }
    __set_PRIMASK(pm);
}

int Pmr171Olivia_Send(int port, uint8_t flags, const uint8_t *text, uint16_t len)
{
    const bool stop = flags == OPROTO_TS_CLEAR && len == 0;   /* any link's, no control needed */
    if (ov_on && port != ov_owner && !stop) return OPE_BUSY;   /* another link's send */
    if (flags & OPROTO_TS_CLEAR)
        ov_cancel(true);
    const bool busy = ts.txrx_mode == TRX_MODE_TX || ts.ptt_req;   /* TX up or asked for another reason */
    if (len == 0) {
        if ((flags & OPROTO_TS_NOW) && ov_on) {
            if (ov_state == OV_IDLE && busy) return OPE_BUSY;
            ov_held = 0;
        }
        return 0;
    }
    if (!ov_mode_ok() || Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK)
        return OPE_TX_REFUSED;       /* Olivia off or refused, not USB with the digital source, TX lock, TX range */
    if (ov_state != OV_IDLE || ((flags & OPROTO_TS_NOW) && busy) || (uint32_t)ov_qn + len > OV_ROOM)
        return OPE_BUSY;             /* a burst on air, TX up or asked, no room: the text not added */
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const bool was = ov_on;
    for (uint16_t i = 0; i < len; i++) {
        const uint8_t c = text[i];
        ov_q[ov_qn++] = (char)((c < 0x20u && c != '\r' && c != '\n') || c >= 0x7Fu ? ' ' : c);
    }
    ov_on = 1;                       /* a cut burst's drop push stays pending (Poll) */
    __set_PRIMASK(pm);
    ov_owner = port;
    if (flags & OPROTO_TS_NOW) ov_held = 0;
    else if (!was) ov_held = 1;      /* type-ahead: it waits for a send now */
    return 0;
}

void Pmr171Olivia_TextState(struct oproto_msg *a)
{
    uint16_t n = 0;
    struct ol_tx *const t = T;
    if (ov_on) n = ov_state == OV_IDLE ? ov_qn : t && !ov_eot && t->len > t->pos ? (uint16_t)(t->len - t->pos) : 0u;
    memset(a, 0, sizeof *a);
    a->type = OP_TEXT_STATE;
    a->u.text_state.target = OV_TARGET;
    a->u.text_state.queued = n;
    a->u.text_state.room = ov_mode_ok() && ov_state == OV_IDLE ? (uint16_t)(OV_ROOM - ov_qn) : 0u;
}

/* the main loop: the next block's symbols, a block ahead of the interrupt */
static void ov_ahead(void)
{
    struct ol_tx *const t = T;
    if (t && ov_audio == 2u) (void)ol_tx_encode(t);
}

int Pmr171Olivia_Poll(uint32_t now, struct oproto_msg *a)
{
    const bool tx = ts.txrx_mode == TRX_MODE_TX;
    ov_ahead();
    if (ov_on) {
        if (ov_state == OV_WAIT && tx) ov_state = OV_RUN;
        const bool op = Board_PttDahLinePressed() || Board_DitLinePressed();
        const bool stop = !ov_mode_ok()                                  /* the mode, pair, centre or source changed */
            || op || ts.tune                                             /* the radio's own PTT, key or TUNE */
            || (T && T->starved)                                         /* a block not encoded in time */
            || (T && ov_state != OV_IDLE && T->lsb != (ts.dmod_mode == DEMOD_LSB))   /* the sideband flipped */
            || ((ov_state != OV_IDLE || !ov_held) && Pmr171Keys_Physical() != 0u)   /* a panel key, as FT8's send */
            || !Pmr171Oproto_InControl(ov_owner)                         /* session ended, control taken back */
            || (ov_state == OV_RUN && !tx && !ov_eot)                    /* TX dropped: a protection, the TX timer */
            || (ov_state == OV_WAIT && !tx && (int32_t)(now - ov_wait_ms) >= (int32_t)OV_WAIT_MS);   /* refused */
        if (stop) {
            ov_cancel(!op);
        } else if (ov_state == OV_RUN && !tx) {
            ov_on = 0;               /* after the EOT: TX let go */
            ov_state = OV_IDLE;
            ov_eot = 0;
        } else if (ov_state == OV_RUN && ov_done && !ov_eot) {
            const uint32_t pm = __get_PRIMASK();
            __disable_irq();
            if (ov_on) {             /* the text and the tail are out: the EOT */
                ov_eot = 1;
                ov_eotpush = 1;
                ov_audio = 1;
                ov_asked = 0;
                RadioManagement_Request_TxOff();
            }
            __set_PRIMASK(pm);
        } else if (ov_state == OV_IDLE && !ov_held) {   /* a Send from receive */
            if (tx || ts.ptt_req || Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK)
                ov_cancel(false);    /* TX came up or was asked since: dropped, never waits to key */
            else if (!T && !ov_audio)
                ov_move(now);        /* else the last burst's sender and silence go first, below */
        }
    }
    const bool idle = !ov_on || ov_state == OV_IDLE;   /* no burst: text may wait, the last sender goes */
    if (idle && ov_audio != 2u && T) ov_free(true);
    if (idle && ov_audio == 1u && !tx) ov_audio = 0;
    if (ov_owner < 0) return -1;
    if (ov_drop) {                   /* queued 0 with all the room and no EOT push before it: dropped */
        ov_drop = 0;
        ov_had = 1;
        ov_push_ms = now;
        Pmr171Olivia_TextState(a);
        a->u.text_state.queued = 0;
        a->u.text_state.room = OV_ROOM;
        return ov_owner;
    }
    if (ov_on) {                     /* the EOT's push (queued 0, room 0) at once */
        if (!ov_eotpush && (int32_t)(now - ov_push_ms) < (int32_t)OV_PUSH_MS) return -1;
        ov_eotpush = 0;
        ov_had = 1;
    } else if (ov_had) {
        ov_had = 0;
    } else {
        return -1;
    }
    ov_push_ms = now;
    Pmr171Olivia_TextState(a);
    return ov_owner;
}

/* the EXTI: the operator's PTT or key ends the send; their TX from here */
void Pmr171Olivia_PttPress(void)
{
    if (!ov_on) return;
    if (ov_state == OV_WAIT && ts.txrx_mode != TRX_MODE_TX) ts.ptt_req = false;
    ov_cancel(false);
}

_Bool Pmr171Olivia_Keyed(void) { return ov_asked != 0; }
uint8_t Pmr171Olivia_TxAudio(void) { return ov_audio; }

/* the audio interrupt, while ov_audio is 2 and TX is up: n samples at 48 kHz, fewer at the end */
uint32_t Pmr171Olivia_TxFill(float *out, uint32_t n)
{
    struct ol_tx *const t = T;
    const uint32_t c0 = DWT->CYCCNT;
    uint32_t k = 0;
    while (k < n) {
        if (ov_oi >= ov_on_n) {
            float x[4];
            const uint32_t got = t && !ov_done ? ol_tx_fill(t, x, 4u) : 0u;
            if (!got) { ov_done = 1; break; }
            ov_on_n = (uint8_t)rsmp_run(&S, x, got, ov_o, sizeof ov_o / sizeof ov_o[0]);
            ov_oi = 0;
            continue;
        }
        out[k++] = ov_o[ov_oi++];
    }
    const uint32_t c = DWT->CYCCNT - c0;
    if (c > pmr171_olivia_fill_cyc) pmr171_olivia_fill_cyc = c;
    return k;
}
#endif /* !PMR171_RX_ONLY */

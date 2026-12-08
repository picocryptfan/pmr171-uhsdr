/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: typed CW from the open protocol (TEXT_SEND target 1) sent by UHSDR's keyer. The queue is
 * firmware/cwtext's sender; its key events drive the straight-key path in CwGen_Process the way CAT
 * keying does, so the shaping, break-in, the TX check and every protection stay UHSDR's.
 * The main loop asks for TX and applies the stop rules. The audio interrupt steps the sender once a
 * block only while the radio is in TX, so the send's clock starts with TX up and the first element
 * is whole. TEXT_SEND targets 2 (RTTY) and 3 (PSK) go through UHSDR's digital buffer with the same
 * rules (dt_ below). TX only: none of this is in the receive-only image. */
#include <stdint.h>
#include "uhsdr_board.h"
#include "pmr171_cwtext_glue.h"
uint8_t pmr171_cw_beacon_mode;                                 /* stored; both images keep the row */
uint8_t pmr171_cw_beacon_dot = PMR171_CW_BEACON_DOT_DEFAULT;
#ifndef PMR171_RX_ONLY
#include "uhsdr_digi_buffer.h"    /* UHSDR headers before any <stdbool.h> */
#include <string.h>
#include "radio_management.h"
#include "ui_driver.h"
#include "cw_gen.h"
#include "cwtext.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_olivia_glue.h"

#define CT_TARGET   1u      /* TEXT_SEND's CW keyer */
#define CT_WAIT_MS  1500u   /* no TX this long after asking: the TX check refused it, the queue goes */
#define CT_PUSH_MS  500u    /* TEXT_STATE at most twice a second while the queue holds text */

enum { CT_IDLE, CT_WAIT, CT_RUN };
static struct cwt_sender snd;        /* the interrupt steps it; the main loop changes it with IRQs off */
static volatile uint8_t ct_state;
static uint8_t ct_held;              /* text queued without "send now" waits for one */
static int ct_owner = -1;            /* the port whose text it is */
static uint32_t ct_wait_ms, ct_push_ms;
static uint8_t ct_had;               /* the last push saw text: one more when the queue empties */
static uint8_t ct_inited;
static volatile uint8_t bc_on;       /* the beacon runs; the interrupt reads it */
static volatile uint8_t any_drop;   /* acall: TX dropped under a send, cleared by Pmr171CwText_TakeDrop */
static volatile uint8_t ct_dropped;  /* the interrupt saw TX drop under a send */
static volatile uint8_t ct_keyed;    /* the send keyed an element since it asked for TX */
static uint8_t ct_asked;             /* the send asked for TX and hasn't let it go */
static const char *bc_start(bool next);
static int dt_send(int port, uint8_t target, uint8_t flags, const uint8_t *text, uint16_t len);
static void dt_state_msg(uint8_t target, struct oproto_msg *a);
static int dt_poll(uint32_t now, struct oproto_msg *a);

static uint8_t ct_wpm(void)
{
    const uint8_t w = ts.cw_keyer_speed;   /* the radio's keyer setting */
    return w < CWT_WPM_MIN ? CWT_WPM_MIN : w > CWT_WPM_MAX ? CWT_WPM_MAX : w;
}

static void ct_cfg(struct cwt_cfg *c)
{
    memset(c, 0, sizeof *c);
    c->mode = bc_on ? (pmr171_cw_beacon_mode == 2 ? CWT_DFCW : CWT_QRSS) : CWT_CW;
    c->wpm = ct_wpm();
    const uint8_t d = pmr171_cw_beacon_dot;
    c->dot_s = bc_on ? (d < CWT_DOT_S_MIN ? CWT_DOT_S_MIN : d > CWT_DOT_S_MAX ? CWT_DOT_S_MAX : d) : CWT_DOT_S_MIN;
}

static void ct_init(void)
{
    if (ct_inited) return;
    struct cwt_cfg c;
    ct_cfg(&c);
    (void)cwt_init(&snd, &c);
    ct_inited = 1;
}

/* cw_gen.c's break timer, which ends a CW TX, starts only at a key-down: a send that keyed nothing
 * (spaces, characters with no code, a stop before its first element) lets the TX it asked for go
 * here, pending or up, under any TOT. Not when the operator's own PTT or key stopped it. */
static void ct_release(bool drop)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();                 /* the EXTI's press clears ct_asked before its own TX request */
    if (ct_asked && !ct_keyed && drop)
        RadioManagement_Request_TxOff();
    ct_asked = 0;
    __set_PRIMASK(primask);
}

static void ct_cancel(bool drop)
{
    if (!ct_inited) return;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    cwt_cancel(&snd);
    ct_state = CT_IDLE;            /* the next block's tick sees no key: the falling edge starts */
    ct_held = 0;
    __set_PRIMASK(primask);
    CwGen_AbortSending();
    ct_release(drop);
}

void Pmr171CwText_Cancel(void) { ct_cancel(true); }

int Pmr171CwText_Tick(void)
{
    if (ct_state == CT_IDLE) return -1;
    if (ts.txrx_mode != TRX_MODE_TX) {
        if (ct_state == CT_RUN) {    /* TX dropped under it: a protection, PTT off, a take-back */
            cwt_cancel(&snd);
            ct_state = CT_IDLE;
            ct_dropped = 1;
            any_drop = 1;
        }
        return -1;
    }
    ct_state = CT_RUN;
    const struct cwt_out o = cwt_step(&snd, HAL_GetTick());
    if (o.down) ct_keyed = 1;
    if (!o.sending) {
        if (bc_on) return 0;         /* between beacon passes: key up, TX held, still CT_RUN so a drop is seen */
        ct_state = CT_IDLE;          /* done: the break timer takes it back to receive */
        return -1;
    }
    return o.down ? (o.tone ? 2 : 1) : 0;
}

int Pmr171CwText_TakeDrop(void)
{
    const int d = any_drop;
    any_drop = 0;
    return d;
}


int Pmr171CwText_Send(int port, uint8_t target, uint8_t flags, const uint8_t *text, uint16_t len)
{
    if (target == 4)
        return Pmr171Olivia_Send(port, flags, text, len);   /* Olivia, Contestia: pmr171_olivia_glue.c */
    if (target == 2 || target == 3)
        return dt_send(port, target, flags, text, len);
    if (target != CT_TARGET)
        return OPE_BAD_VALUE;
    ct_init();
    if (bc_on) {                     /* the beacon holds the sender: its row, or its own port's stop */
        if (port != ct_owner || ct_owner < 0 || !(flags & OPROTO_TS_CLEAR)) return OPE_BUSY;
        Pmr171CwBeacon_Stop();
        return 0;
    }
    if (flags & OPROTO_TS_CLEAR)
        Pmr171CwText_Cancel();       /* the queue first; with no text, the send ends here */
    if (len == 0) {
        if (flags & OPROTO_TS_NOW) ct_held = 0;
        return 0;
    }
    if (ts.dmod_mode != DEMOD_CW || Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK)
        return OPE_TX_REFUSED;       /* as a hand key would be: TX lock, TX range, the mode */
    if (len > CWT_QUEUE) return OPE_BUSY;
    char buf[CWT_QUEUE + 1];
    for (uint16_t i = 0; i < len; i++)
        buf[i] = text[i] ? (char)text[i] : ' ';
    buf[len] = 0;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool was = cwt_sending(&snd);
    const bool ok = cwt_append(&snd, buf);
    __set_PRIMASK(primask);
    if (!ok) return OPE_BUSY;        /* all of it or nothing */
    ct_owner = port;
    if (flags & OPROTO_TS_NOW) ct_held = 0;
    else if (!was) ct_held = 1;      /* type-ahead: it waits for a send now */
    return 0;
}

void Pmr171CwText_State(uint8_t target, struct oproto_msg *a)
{
    if (target == 2 || target == 3) {
        dt_state_msg(target, a);
        return;
    }
    if (target == 4) {
        Pmr171Olivia_TextState(a);
        return;
    }
    const bool cw = target == CT_TARGET;
    const uint16_t n = cw ? snd.count : 0u;
    memset(a, 0, sizeof *a);
    a->type = OP_TEXT_STATE;
    a->u.text_state.target = target;
    a->u.text_state.wpm = cw ? ct_wpm() : 0u;
    a->u.text_state.queued = n;
    a->u.text_state.room = cw ? (uint16_t)(CWT_QUEUE - n) : 0u;
}

static int ct_poll(uint32_t now, struct oproto_msg *a);

int Pmr171CwText_Poll(uint32_t now, struct oproto_msg *a)
{
    struct oproto_msg b;
    const int d = dt_poll(now, &b);  /* both run their stop rules every pass; the modes rule out both pushing */
    static struct oproto_msg o;      /* Olivia's push (its EOT or drop), kept until it goes */
    static int v = -1;
    struct oproto_msg o2;
    const int v2 = Pmr171Olivia_Poll(now, &o2);   /* Olivia's send, its own rules */
    if (v2 >= 0) { o = o2; v = v2; }
    const int c = ct_poll(now, a);
    if (c >= 0) return c;
    if (d >= 0) { *a = b; return d; }
    const int p = v;
    if (p >= 0) { *a = o; v = -1; }
    return p;
}

static int ct_poll(uint32_t now, struct oproto_msg *a)
{
    if (!ct_inited) return -1;
    if (ct_dropped) {
        ct_dropped = 0;
        bc_on = 0;                   /* a protection or a take-back ends the beacon too */
    }
    if (bc_on && !cwt_sending(&snd) && ct_state == CT_RUN) {
        if (ts.txrx_mode != TRX_MODE_TX)
            bc_on = 0;               /* TX dropped before the interrupt saw it: the stop rule below */
        else if (bc_start(true) != NULL)
            bc_on = 0;               /* the next pass: refused, or the mode left CW; the break timer ends TX */
        else {                       /* the next pass in the same TX, at the settings now */
            struct cwt_cfg c;
            ct_cfg(&c);
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (snd.phase == 0) {
                (void)cwt_times(&c, &snd.tm);
                snd.mode = c.mode;
            }
            __set_PRIMASK(primask);
        }
    }
    if (cwt_sending(&snd)) {
        const bool op = Board_PttDahLinePressed() || Board_DitLinePressed();  /* the radio's own PTT or key */
        bool stop = ts.dmod_mode != DEMOD_CW                          /* the mode left CW */
            || op
            || (ct_owner >= 0 && !Pmr171Oproto_InControl(ct_owner))    /* session ended, control taken back */
            || (ct_state == CT_RUN && ts.txrx_mode != TRX_MODE_TX)
            || (ct_state == CT_WAIT && ts.txrx_mode != TRX_MODE_TX && (int32_t)(now - ct_wait_ms) >= (int32_t)CT_WAIT_MS);
        if (stop) {
            ct_cancel(!op);
            bc_on = 0;
        } else if (ct_state == CT_IDLE && !ct_held) {
            struct cwt_cfg c;
            ct_cfg(&c);
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (snd.phase == 0) {    /* idle: this send's speed is the keyer setting now */
                (void)cwt_times(&c, &snd.tm);
                snd.mode = c.mode;
            }
            ct_state = CT_WAIT;
            ct_keyed = 0;
            ct_wait_ms = now;
            RadioManagement_Request_TxOn();   /* the TX check again in RadioManagement_SwitchTxRx */
            ct_asked = 1;
            __set_PRIMASK(primask);  /* with the request: the EXTI's press takes back both or neither */
        }
    }
    if (ct_asked && ct_state == CT_IDLE && !cwt_sending(&snd))
        ct_release(true);            /* the send ended */
    if (ct_owner < 0) return -1;
    if (snd.count || ct_state != CT_IDLE) {
        if ((int32_t)(now - ct_push_ms) < (int32_t)CT_PUSH_MS) return -1;
        ct_had = 1;
    } else if (ct_had) {
        ct_had = 0;                  /* the queue emptied */
    } else {
        return -1;
    }
    ct_push_ms = now;
    Pmr171CwText_State(CT_TARGET, a);
    return ct_owner;
}

/* next: the pass after a pass, from Poll; a PTT press since then (bc_on gone) ends it */
static const char *bc_start(bool next)
{
    char call[32];
    if (pmr171_cw_beacon_mode == 0) return "MODE OFF";
    if (ts.dmod_mode != DEMOD_CW) return "NOT CW";
    if (Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK) return "TX REFUSED";
    if (pmr171_cw_beacon_mode == 2) {   /* DFCW's dash is the shift off the dial; its sign by sideband
                                         * not traced here: both sides checked */
        const uint32_t sh = (uint32_t)PMR171_DFCW_SHIFT_HZ;
        if (Pmr171TxPolicy_Check(df.tune_new + sh, ts.dmod_mode) != TXP_OK
            || Pmr171TxPolicy_Check(df.tune_new - sh, ts.dmod_mode) != TXP_OK)
            return "TX REFUSED";
    }
    ct_init();
    if (!bc_on && (cwt_sending(&snd) || ct_state != CT_IDLE)) return "BUSY";   /* typed CW is sending */
    Pmr171Ft8_StationText(call, sizeof call - 2);
    char *sp = strchr(call, ' ');
    if (sp) *sp = 0;                 /* the call alone: "CALL GRID" */
    bool code = false;               /* a pass that keys nothing would ask TX over and over */
    for (const char *p = call; *p; p++) code |= cwt_code(*p) != 0;
    if (!code) return "NO CALL";
    strcat(call, " ");               /* a word gap between passes */
    const int owner = next ? ct_owner : Pmr171Oproto_MenuPort();   /* over the link: that port's */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();                 /* the queue and bc_on together: the EXTI's press sees both or neither */
    if (next && !bc_on) {
        __set_PRIMASK(primask);
        return "STOPPED";
    }
    const bool ok = cwt_append(&snd, call);
    if (ok) {
        ct_owner = owner;
        bc_on = 1;
        ct_held = 0;
    }
    __set_PRIMASK(primask);
    return ok ? NULL : "BUSY";
}

const char *Pmr171CwBeacon_Start(void) { return bc_start(false); }

void Pmr171CwBeacon_Stop(void)
{
    if (!bc_on) return;
    bc_on = 0;
    Pmr171CwText_Cancel();
}

int Pmr171CwBeacon_Running(void) { return bc_on; }

/* RTTY and PSK text: UHSDR's digital buffer (uhsdr_digi_buffer.c), which rtty.c and psk.c read in the
 * audio interrupt while in TX. The audio interrupt is its one reader; the writers (this, the radio's
 * keyboard and macros) are all in the main loop, and this glue's appends and resets run with IRQs off
 * (an append is at most 126 characters, a few microseconds), so the reader sees all of a send or none
 * and never an index half moved. The modulators ask TX off at an EOT (0x04) and idle while the buffer
 * is empty, so the main loop puts the EOT when the buffer runs dry; text in the moment between that and
 * TX off is BUSY (the EOT can't be taken back). The stop rules are typed CW's.
 * The modulators read the buffer whenever TX is up in their mode, whoever keyed it (the operator's PTT,
 * CAT, the radio's macro, PSK's postamble after a stop), so text waits in the glue's own queue (dt_q)
 * and goes into the buffer only when the send asks for TX, and only from RX. */
#define DT_RING     128u     /* DIGIMODES_TX_BUFFER_SIZE: it holds 127 */
#define DT_ROOM     126u     /* one kept for the EOT */
#define DT_EOT      0x04u
#define DT_STALL_MS 3000u    /* in TX with the buffer not moving this long (the macro screen holds it) */

static volatile uint8_t dt_on;        /* a send's text is queued or going out; the EXTI's press clears it */
static volatile uint8_t dt_state;     /* CT_IDLE, CT_WAIT, CT_RUN */
static volatile uint8_t dt_asked;     /* it asked for TX and hasn't let it go */
static uint8_t dt_target, dt_held, dt_eot, dt_had, dt_last;
static uint8_t dt_q[DT_ROOM];       /* text before its send asks TX: none of it in UHSDR's buffer */
static uint8_t dt_qn;
static volatile uint8_t dt_drop;     /* a stop emptied a send's text: the next push says so */
static uint8_t dt_eotpush;           /* the EOT just went in: push at once, so the app sees the end */
static int dt_owner = -1;
static uint32_t dt_wait_ms, dt_moved_ms, dt_push_ms;

static bool dt_mode_ok(uint8_t target)
{
    return ts.dmod_mode == DEMOD_DIGI
        && ts.digital_mode == (target == 2 ? DigitalMode_RTTY : DigitalMode_BPSK);
}

/* the buffer's reader is the mode's modulator, not the radio's keyer macro recorder (ui_driver.c gives it
 * the buffer while it records, and would put the link's text into the macro) */
static bool dt_reader_ok(uint8_t target)
{
    return DigiModes_TxBufferGetCurrentConsumer() == (uint32_t)(target == 2 ? RTTY : BPSK);
}

static uint16_t dt_queued(void)
{
    const uint16_t n = DigiModes_TxBufferHasData();
    return (uint16_t)(dt_qn + (dt_eot && n ? n - 1u : n));   /* the EOT, last, is no text */
}

/* the queue emptied, the send ended; TX let go if it asked, pending or up, unless the operator's own
 * PTT or key stopped it. Also from the EXTI's press. */
static void dt_cancel(bool drop)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (dt_on) {
        if (dt_state != CT_IDLE)     /* before that its text is only in dt_q */
            DigiModes_TxBufferReset();
        if (dt_asked && drop)
            RadioManagement_Request_TxOff();
        dt_drop = 1;
        any_drop = 1;
    }
    dt_on = 0;
    dt_state = CT_IDLE;
    dt_asked = 0;
    dt_held = 0;
    dt_eot = 0;
    dt_qn = 0;
    __set_PRIMASK(primask);
}

static int dt_send(int port, uint8_t target, uint8_t flags, const uint8_t *text, uint16_t len)
{
    const bool stop = flags == OPROTO_TS_CLEAR && len == 0;   /* any link's, no control needed */
    if (dt_on && port != dt_owner && !stop) return OPE_BUSY;  /* another link's send */
    if (flags & OPROTO_TS_CLEAR)
        dt_cancel(true);
    /* TX up for another reason (a PTT, CAT, the radio's macro, a postamble) or a PTT's request not yet
     * taken: a Send from CT_IDLE would go out on that TX, or key when it drops (the TX timer, a
     * protection), so it is refused; held text stays held until a Send from receive */
    const bool busy = ts.txrx_mode == TRX_MODE_TX || ts.ptt_req;
    if (len == 0) {
        if ((flags & OPROTO_TS_NOW) && dt_on) {
            if (dt_state == CT_IDLE && busy) return OPE_BUSY;
            dt_held = 0;
        }
        return 0;
    }
    if (!dt_mode_ok(target) || Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK)
        return OPE_TX_REFUSED;       /* the wrong mode for the target, TX lock, the TX range */
    if (!dt_reader_ok(target)) return OPE_BUSY;   /* the radio records a keyer macro */
    if (dt_eot || len > DT_ROOM) return OPE_BUSY;
    uint8_t buf[DT_ROOM];
    for (uint16_t i = 0; i < len; i++) {
        const uint8_t c = text[i];   /* no EOT or other control in the text: it would end TX */
        buf[i] = (c < 0x20u && c != '\r' && c != '\n') || c >= 0x7Fu ? (uint8_t)' ' : c;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool refuse = (flags & OPROTO_TS_NOW) && dt_state == CT_IDLE && busy;   /* the text not added */
    const bool fits = !refuse && (uint32_t)dt_qn + DigiModes_TxBufferHasData() + len <= DT_ROOM;
    const bool was = dt_on;
    if (fits) {
        if (dt_state == CT_IDLE) {   /* held, or not yet started: the glue keeps it */
            memcpy(dt_q + dt_qn, buf, len);
            dt_qn = (uint8_t)(dt_qn + len);
        } else {                     /* the send's own TX: straight to the modulator */
            for (uint16_t i = 0; i < len; i++)
                (void)DigiModes_TxBufferPutChar(buf[i], KeyBoard);
        }
        dt_on = 1;
        dt_target = target;
        dt_drop = 0;
    }
    __set_PRIMASK(primask);
    if (!fits) return OPE_BUSY;      /* all of it or nothing; refused, nothing */
    dt_owner = port;
    if (flags & OPROTO_TS_NOW) dt_held = 0;
    else if (!was) dt_held = 1;      /* type-ahead: it waits for a send now */
    return 0;
}

static void dt_state_msg(uint8_t target, struct oproto_msg *a)
{
    const bool ok = dt_mode_ok(target);
    const uint16_t n = ok ? dt_queued() : 0u;
    memset(a, 0, sizeof *a);
    a->type = OP_TEXT_STATE;
    a->u.text_state.target = target;
    a->u.text_state.queued = dt_on && dt_target == target ? n : 0u;
    a->u.text_state.room = ok && !dt_eot && n < DT_ROOM ? (uint16_t)(DT_ROOM - n) : 0u;
}

static int dt_poll(uint32_t now, struct oproto_msg *a)
{
    if (dt_on) {
        const bool tx = ts.txrx_mode == TRX_MODE_TX;
        const uint8_t n = DigiModes_TxBufferHasData();
        if (n != dt_last) { dt_last = n; dt_moved_ms = now; }
        if (dt_state == CT_WAIT && tx) { dt_state = CT_RUN; dt_moved_ms = now; }
        const bool op = Board_PttDahLinePressed() || Board_DitLinePressed();
        const bool stop = !dt_mode_ok(dt_target)                         /* the mode changed */
            || op                                                        /* the radio's own PTT or key */
            || !Pmr171Oproto_InControl(dt_owner)                         /* session ended, control taken back */
            || (dt_state == CT_RUN && !tx && !(dt_eot && n == 0))        /* TX dropped: a protection, the TX timer */
            || (dt_state == CT_WAIT && !tx && (int32_t)(now - dt_wait_ms) >= (int32_t)CT_WAIT_MS)   /* refused */
            || (dt_state == CT_RUN && tx && (int32_t)(now - dt_moved_ms) >= (int32_t)DT_STALL_MS);
        if (stop) {
            dt_cancel(!op);
        } else if (dt_state == CT_RUN && !tx) {
            dt_on = 0;               /* the EOT ended it: the modulator let TX go */
            dt_state = CT_IDLE;
            dt_asked = 0;
            dt_eot = 0;
        } else if (dt_state == CT_RUN && n == 0 && !dt_eot) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (dt_on) {             /* the EXTI's press may have ended the send since the check */
                (void)DigiModes_TxBufferPutChar(DT_EOT, KeyBoard);
                dt_eot = 1;
                dt_eotpush = 1;
            }
            __set_PRIMASK(primask);
        } else if (dt_state == CT_IDLE && !dt_held) {   /* a Send from receive: the move, its own TX */
            if (tx || ts.ptt_req     /* TX came up, or was asked, for another reason since: never waits */
                || Pmr171TxPolicy_Check(df.tune_new, ts.dmod_mode) != TXP_OK || !dt_reader_ok(dt_target)) {
                dt_cancel(false);    /* dropped with the drop push; the policy or a macro recording too */
            } else {
                const uint32_t primask = __get_PRIMASK();
                __disable_irq();
                if (dt_on && (uint32_t)dt_qn + DigiModes_TxBufferHasData() > DT_ROOM) {
                    dt_cancel(false);   /* the radio's macro took the room since the Send: dropped whole */
                } else if (dt_on) {  /* the EXTI's press takes back both or neither */
                    for (uint8_t i = 0; i < dt_qn; i++)
                        (void)DigiModes_TxBufferPutChar(dt_q[i], KeyBoard);
                    dt_qn = 0;
                    dt_state = CT_WAIT;
                    dt_wait_ms = now;
                    RadioManagement_Request_TxOn();   /* the TX check again in RadioManagement_SwitchTxRx */
                    dt_asked = 1;
                }
                __set_PRIMASK(primask);
            }
        }
    }
    if (dt_owner < 0) return -1;
    if (dt_drop && !dt_on) {         /* queued 0 with all the room and no EOT push before it: dropped */
        dt_drop = 0;
        dt_had = 1;                  /* the real state (room 0 out of the mode) on the next pass */
        dt_push_ms = now;
        dt_state_msg(dt_target, a);
        a->u.text_state.queued = 0;
        a->u.text_state.room = DT_ROOM;
        return dt_owner;
    }
    if (dt_on) {                     /* the EOT's push (queued 0, room 0) at once: the text went out */
        if (!dt_eotpush && (int32_t)(now - dt_push_ms) < (int32_t)CT_PUSH_MS) return -1;
        dt_eotpush = 0;
        dt_had = 1;
    } else if (dt_had) {
        dt_had = 0;                  /* the queue emptied */
    } else {
        return -1;
    }
    dt_push_ms = now;
    dt_state_msg(dt_target, a);
    return dt_owner;
}
#endif /* !PMR171_RX_ONLY */

/* The operator's PTT or key: the hook every automatic sender listens to. */
static volatile uint32_t ptt_presses;

void Pmr171Ptt_Press(void)
{
    ptt_presses++;
#ifndef PMR171_RX_ONLY
    bc_on = 0;                       /* the beacon too, between passes as well */
    ct_asked = 0;                    /* the operator's TX from here: the send doesn't let it go */
    if (ct_inited && (ct_state != CT_IDLE || cwt_sending(&snd))) {
        const bool asked = ct_state == CT_WAIT && ts.txrx_mode != TRX_MODE_TX;
        ct_cancel(false);            /* key up at the next audio block's tick */
        if (asked)
            ts.ptt_req = false;      /* the send's own TX request, not yet taken */
    }
    if (dt_on) {                     /* RTTY or PSK text: emptied, so the press doesn't send it */
        if (dt_state == CT_WAIT && ts.txrx_mode != TRX_MODE_TX)
            ts.ptt_req = false;
        dt_cancel(false);
    }
    Pmr171Olivia_PttPress();         /* Olivia's send too */
#endif
}

uint32_t Pmr171Ptt_Presses(void) { return ptt_presses; }

#ifndef PMR171_RX_ONLY
int Pmr171CwText_Busy(void) { return cwt_sending(&snd) || ct_state != CT_IDLE || dt_on || dt_state != CT_IDLE; }
#endif

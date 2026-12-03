/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: typed CW from the open protocol (TEXT_SEND target 1) sent by UHSDR's keyer. The queue is
 * firmware/cwtext's sender; its key events drive the straight-key path in CwGen_Process the way CAT
 * keying does, so the shaping, break-in, the TX check and every protection stay UHSDR's.
 * The main loop asks for TX and applies the stop rules. The audio interrupt steps the sender once a
 * block only while the radio is in TX, so the send's clock starts with TX up and the first element
 * is whole. TX only: none of this is in the receive-only image. */
#include <stdint.h>
#include "uhsdr_board.h"
#include "pmr171_cwtext_glue.h"
uint8_t pmr171_cw_beacon_mode;                                 /* stored; both images keep the row */
uint8_t pmr171_cw_beacon_dot = PMR171_CW_BEACON_DOT_DEFAULT;
#ifndef PMR171_RX_ONLY
#include <string.h>
#include "radio_management.h"
#include "ui_driver.h"
#include "cw_gen.h"
#include "cwtext.h"
#include "oproto.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_ft8_glue.h"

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
static volatile uint8_t ct_dropped;  /* the interrupt saw TX drop under a send */
static volatile uint8_t ct_keyed;    /* the send keyed an element since it asked for TX */
static uint8_t ct_asked;             /* the send asked for TX and hasn't let it go */
static const char *bc_start(bool next);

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

int Pmr171CwText_Send(int port, uint8_t target, uint8_t flags, const uint8_t *text, uint16_t len)
{
    if (target != CT_TARGET)       /* RTTY and PSK have no queue here; their stop has nothing to stop */
        return (flags == OPROTO_TS_CLEAR && len == 0) ? 0 : OPE_BAD_VALUE;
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
    const bool cw = target == CT_TARGET;
    const uint16_t n = cw ? snd.count : 0u;
    memset(a, 0, sizeof *a);
    a->type = OP_TEXT_STATE;
    a->u.text_state.target = target;
    a->u.text_state.wpm = cw ? ct_wpm() : 0u;
    a->u.text_state.queued = n;
    a->u.text_state.room = cw ? (uint16_t)(CWT_QUEUE - n) : 0u;
}

int Pmr171CwText_Poll(uint32_t now, struct oproto_msg *a)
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
#endif
}

uint32_t Pmr171Ptt_Presses(void) { return ptt_presses; }

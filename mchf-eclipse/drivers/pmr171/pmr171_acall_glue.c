/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the A-CALL app's store and run (pmr171_acall_glue.h). */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "pmr171_acall_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_txrefuse_glue.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_gps_glue.h"
#include "pmr171_cwtext_glue.h"
#include "oproto.h"
#include "txrefuse.h"
#include "uikeys.h"
#include "acall.h"
#include "settings.h"
#include "uiapps.h"
#include "t9.h"
#include <stdio.h>
#include <string.h>

uint8_t  pmr171_acl_mode, pmr171_acl_count = ACL_COUNT_DEF, pmr171_acl_delay = ACL_DELAY_DEF;
uint8_t  pmr171_acl_on[8] = { 1, 1, 1, 1, 0, 0, 0, 0 };
uint16_t pmr171_acl_text[8][PMR171_ACL_TEXT_IDS];

static struct acl_cfg cfg;
static struct acl_run run;
static struct cwt_fields fl;
static char f_call[17], f_grid[9];
static uint16_t serial = 1;              /* {NR}: RAM only, from 1 at each start */
static const char *note;                 /* shown instead of the run's end text */
static uint32_t txr_at, drawn_ms;
static uint8_t at_mode, at_dig;
static int at_band;
static uint8_t last_phase, last_n, last_left;
/* acall-2: a slot's text typed on the keypad (t9), opened by the right arrow on the slot; -1 none open */
static t9_t ed;
static int8_t ed_slot = -1;
static uint16_t ed_seen;
_Static_assert((int)T9_KNEXT == (int)UA_T9_NEXT && (int)T9_KACCEPT == (int)UA_T9_ACCEPT && (int)T9_KDEL == (int)UA_T9_DEL
               && (int)T9_KMODE == (int)UA_T9_MODE && (int)T9_KPHRASE == (int)UA_T9_PHRASE, "uiapps' A-CALL entry codes are t9's keys");
_Static_assert(UA_ACL_R_ON1 == 3u, "A-CALL's slot rows start at 3, as Pmr171Acall_Set's");

int32_t Pmr171Acall_Get(unsigned i)
{
    return i == 0 ? pmr171_acl_mode : i == 1 ? pmr171_acl_count : i == 2 ? pmr171_acl_delay
         : i < 11 ? pmr171_acl_on[i - 3] : 0;
}

void Pmr171Acall_Set(unsigned i, int32_t v)
{
    if (i == 0) pmr171_acl_mode = (uint8_t)(v >= 0 && v < ACL_MODES ? v : 0);
    else if (i == 1) pmr171_acl_count = (uint8_t)(v < (int32_t)ACL_COUNT_MIN ? ACL_COUNT_MIN : v > (int32_t)ACL_COUNT_MAX ? ACL_COUNT_MAX : v);
    else if (i == 2) pmr171_acl_delay = (uint8_t)(v < (int32_t)ACL_DELAY_MIN ? ACL_DELAY_MIN : v > (int32_t)ACL_DELAY_MAX ? ACL_DELAY_MAX : v);
    else if (i < 11) pmr171_acl_on[i - 3] = v != 0;
}

void Pmr171Acall_Text(unsigned slot, char *buf, size_t n)
{
    if (!n) return;
    size_t k = 0;
    for (unsigned i = 0; slot < 8 && i < 2 * PMR171_ACL_TEXT_IDS && k + 1 < n; i++) {
        const uint16_t w = pmr171_acl_text[slot][i / 2];
        const char c = (char)((i & 1) ? (w >> 8) : (w & 0xFFu));
        if (c == 0 || (uint8_t)c == 0xFF) break;
        buf[k++] = (c >= 0x20 && c < 0x7F) ? c : '?';
    }
    buf[k] = 0;
}

int Pmr171Acall_SetText(unsigned slot, const char *t)
{
    if (slot >= 8 || strlen(t) > 2 * PMR171_ACL_TEXT_IDS) return 1;
    for (const char *c = t; *c; c++) if (*c < 0x20 || *c >= 0x7F) return 1;
    uint16_t w[PMR171_ACL_TEXT_IDS] = { 0 };
    for (unsigned i = 0; t[i]; i++) w[i / 2] |= (uint16_t)((uint8_t)t[i] << ((i & 1) ? 8 : 0));
    memcpy(pmr171_acl_text[slot], w, sizeof w);
    return 0;
}

/* apps-join: the slots' rows in the settings table, ON1, TEXT1, ON2 ... TEXT8: the slot (0-7), or -1 */
_Static_assert(ST_R_ACL_TEXT8 == ST_R_ACL_ON1 + 15u, "A-CALL's slot rows: an on and a text each, in slot order");
static int row_slot(unsigned row, unsigned text)
{
    if (row < ST_R_ACL_ON1 || row > ST_R_ACL_TEXT8 || ((row - ST_R_ACL_ON1) & 1u) != text) return -1;
    return (int)((row - ST_R_ACL_ON1) / 2u);
}
int Pmr171Acall_RowOn(unsigned row) { return row_slot(row, 0); }
int Pmr171Acall_RowText(unsigned row, char *buf, size_t n)
{
    const int s = row_slot(row, 1);
    if (s >= 0) Pmr171Acall_Text((unsigned)s, buf, n);
    return s >= 0;
}
int Pmr171Acall_RowSetText(unsigned row, const char *t)
{
    const int s = row_slot(row, 1);
    return s < 0 ? -1 : Pmr171Acall_SetText((unsigned)s, t);
}

static void load(void)
{
    acl_defaults(&cfg);
    cfg.mode = pmr171_acl_mode;
    cfg.count = pmr171_acl_count;
    cfg.delay_s = pmr171_acl_delay;
    cfg.on = 0;
    for (unsigned i = 0; i < 8; i++) {
        if (pmr171_acl_on[i]) cfg.on |= (uint8_t)(1u << i);
        Pmr171Acall_Text(i, cfg.text[i], sizeof cfg.text[i]);
    }
    acl_clamp(&cfg);
    char st[32];                         /* {CALL} and {GRID}: the station (SET's FT8 station), GPS for no grid */
    Pmr171Ft8_StationText(st, sizeof st);
    char *sp = strchr(st, ' ');
    if (sp) *sp++ = 0;
    snprintf(f_call, sizeof f_call, "%s", st);
    snprintf(f_grid, sizeof f_grid, "%s", sp ? sp : "");
    if (!f_grid[0] && Pmr171Gps_Grid(f_grid, 4) != 4) f_grid[0] = 0;
    uint32_t ms = 0;
    const int clock = Pmr171Gps_UtcMs(&ms);
    fl.call = f_call;
    fl.grid = f_grid;
    fl.utc_min = clock ? (uint16_t)(ms / 60000u % 1440u) : 0u;
    fl.serial = serial;
    (void)clock;
}

static int band_now(void)
{
    for (unsigned i = 0; i < uk_band_count; i++)
        if (df.tune_new >= uk_bands[i].lo && df.tune_new <= uk_bands[i].hi) return (int)i;
    return -1;
}

static void unkey(void)
{
#ifndef PMR171_RX_ONLY
    Pmr171CwText_Cancel();
    static const uint8_t none = 0;
    (void)Pmr171CwText_Send(-1, (uint8_t)(cfg.mode == ACL_CW ? 1u : cfg.mode == ACL_RTTY ? 2u : 3u), OPROTO_TS_CLEAR, &none, 0);
#endif
}

static void stop(enum acl_end why)
{
    if (acl_stop(&run, why) == ACL_A_STOP) unkey();
}

/* r->text through the TEXT screen's sender, after the TX policy check */
int32_t Pmr171UiKeys_XitHz(void);   /* pmr171_uikeys_glue.c (dead-keys) */
static void send(void)
{
#ifdef PMR171_RX_ONLY
    (void)acl_stop(&run, ACL_E_REFUSED);
    note = "Receive-only image";
#else
    const txp_result_t p = Pmr171TxPolicy_Check(txp_tx_hz(df.tune_new, Pmr171UiKeys_XitHz()), ts.dmod_mode);   /* dead-keys: with XIT */
    if (p != TXP_OK) {
        (void)acl_sent(&run, (uint8_t)txr_from_txp(p), &fl);
        note = txr_text((txr_reason_t)run.reason);
        return;
    }
    const uint8_t target = (uint8_t)(cfg.mode == ACL_CW ? 1u : cfg.mode == ACL_RTTY ? 2u : 3u);
    const int rc = Pmr171CwText_Send(-1, target, OPROTO_TS_NOW, (const uint8_t *)run.text, (uint16_t)strlen(run.text));
    if (rc == OPE_TX_REFUSED) {          /* the radio isn't in the slot's mode */
        (void)acl_stop(&run, ACL_E_MODE);
        note = cfg.mode == ACL_CW ? "Set the radio to CW first" : cfg.mode == ACL_RTTY ? "Set the radio to RTTY first" : "Set the radio to PSK31 first";
        return;
    }
    if (rc != 0) {
        (void)acl_stop(&run, ACL_E_DROP);
        note = "The sender is busy";
        return;
    }
    (void)acl_sent(&run, 0, &fl);
    serial = fl.serial;
    txr_at = pmr171_txr_count;
    (void)Pmr171CwText_TakeDrop();
#endif
}

static void edit_open(unsigned slot)
{
    char b[2 * PMR171_ACL_TEXT_IDS + 1];
    load();
    t9_init(&ed, cfg.mode == ACL_CW ? T9_ALPHA_CW : cfg.mode == ACL_RTTY ? T9_ALPHA_RTTY : T9_ALPHA_ANY);
    ed.mode = T9_MULTITAP;               /* calls and contest words: letter by letter; MODE goes to predictive or digits */
    Pmr171Acall_Text(slot, b, sizeof b);
    const size_t n = strlen(b);
    memcpy(ed.text, b, n + 1);
    ed.len = (uint8_t)n;
    t9_set_max(&ed, 2 * PMR171_ACL_TEXT_IDS);   /* apps-fix-2: keys stop at what a slot saves, 32 */
    ed_slot = (int8_t)slot;
}

/* the entry's text, set on the slot's row; 0, or the note that says why not */
static const char *edit_save(void)
{
    char b[T9_TEXT_MAX + 1];
    t9_commit(&ed);
    snprintf(b, sizeof b, "%s", t9_text(&ed));
    size_t n = strlen(b);
    while (n > 0 && b[n - 1] == ' ') b[--n] = 0;
    if (n > 2 * PMR171_ACL_TEXT_IDS) return "32 characters at most";
    if (cfg.mode != ACL_PSK31)           /* CW and RTTY have no case: upper case, as the rows show it */
        for (char *c = b; *c; c++) if (*c >= 'a' && *c <= 'z') *c = (char)(*c - 'a' + 'A');
    if (Pmr171Acall_SetText((unsigned)ed_slot, b) != 0) return "Letters, digits and signs only";
    return NULL;
}

int Pmr171Acall_Ui(int code, unsigned row)
{
    if (acl_running(&run)) {             /* any key ends the run, and does nothing else */
        stop(ACL_E_KEY);
        note = NULL;
        ed_slot = -1;
        return 0;
    }
    note = NULL;
    if (code == UA_ACL_EDIT) {
        if (row < UA_ACL_R_ON1 || row >= UA_ACL_ROWS) return 0;
        edit_open(row - UA_ACL_R_ON1);
        return 1;
    }
    if (ed_slot >= 0) {
        if (code == UA_ACL_CANCEL) { ed_slot = -1; return 0; }
        if (code == UA_ACL_SAVE) {
            note = edit_save();
            if (note) return 1;          /* refused: the entry stays */
            ed_slot = -1;
            return 0;
        }
        if (code >= UA_ACL_T9 && code < UA_ACL_T9 + 16 && !t9_key(&ed, code - UA_ACL_T9, HAL_GetTick()))
            note = t9_left(&ed) <= 0 ? "32 characters at most" : "That key does nothing here";
        return 1;
    }
    if (code >= 0x10 && code < 0x18) {
        load();
        if (cfg.mode == ACL_RTTY ? !(ts.dmod_mode == DEMOD_DIGI) : cfg.mode == ACL_PSK31 ? !(ts.dmod_mode == DEMOD_DIGI) : ts.dmod_mode != DEMOD_CW) {
            note = cfg.mode == ACL_CW ? "Set the radio to CW first" : cfg.mode == ACL_RTTY ? "Set the radio to RTTY first" : "Set the radio to PSK31 first";
            return 0;
        }
        uint32_t ms;
        if (strstr(cfg.text[code - 0x10], "{UTC}") && !Pmr171Gps_UtcMs(&ms)) {
            note = "No UTC time yet: GPS has not set the clock";
            return 0;
        }
        const enum acl_end e = acl_start(&run, &cfg, (unsigned)(code - 0x10), &fl);
        if (e != ACL_E_NONE) return 0;   /* the state line says why */
        at_mode = ts.dmod_mode;
        at_dig = ts.digital_mode;
        at_band = band_now();
        send();
        return 0;
    }
    if (code == 0x20 || code == 0x21) {  /* the knob: the picked field */
        const int d = code == 0x20 ? 1 : -1;
        int32_t v = Pmr171Acall_Get(row);
        if (row == 0) v = (v + d + ACL_MODES) % ACL_MODES;
        else if (row >= 3) v = !v;
        else v += d;
        Pmr171Acall_Set(row, v);
    }
    return 0;
}

int Pmr171Acall_Running(void) { return acl_running(&run); }

int Pmr171Acall_Poll(int on_screen)
{
    const uint32_t now = HAL_GetTick();
    if (acl_running(&run)) {
#ifndef PMR171_RX_ONLY
        const int dropped = Pmr171CwText_TakeDrop();
#else
        const int dropped = 0;
#endif
        const int tx = ts.txrx_mode == TRX_MODE_TX || ts.ptt_req;
        if (!on_screen) stop(ACL_E_LEAVE);
        else if (pmr171_txr_count != txr_at) {   /* a protection or the TX timer took TX down */
            stop(pmr171_txr_last == TXR_TOT ? ACL_E_TXTIMER : ACL_E_TRIP);
            note = txr_text((txr_reason_t)pmr171_txr_last);
        }
        else if (dropped) stop(ACL_E_DROP);
        else if (Board_PttDahLinePressed() || (run.phase == ACL_P_WAIT && tx)) stop(ACL_E_PTT);
        else if (ts.dmod_mode != at_mode || ts.digital_mode != at_dig) stop(ACL_E_MODE);
        else if (band_now() != at_band) stop(ACL_E_BAND);
        else {
#ifndef PMR171_RX_ONLY
            const int busy = tx || Pmr171CwText_Busy();
#else
            const int busy = tx;
#endif
            load();
            if (acl_poll(&run, &cfg, busy, &fl, now) == ACL_A_SEND) send();
        }
    }
    uint16_t seen = 0;
    if (ed_slot >= 0) {
        if (!on_screen) ed_slot = -1;    /* leaving the screen leaves the text as it was */
        else {
            t9_tick(&ed, now);           /* multi-tap's letter closes at its timeout */
            seen = (uint16_t)(1u + ed.len + 64u * strlen(t9_pending(&ed)) + 1024u * (unsigned)ed.mode);
        }
    }
    const int ed_changed = seen != ed_seen;
    ed_seen = seen;
    const uint8_t left = (uint8_t)((acl_wait_left_ms(&run, now) + 999u) / 1000u);
    const int changed = ed_changed || run.phase != last_phase || run.n != last_n || left != last_left || now - drawn_ms >= 5000u;
    last_phase = run.phase; last_n = (uint8_t)run.n; last_left = left;
    if (changed) drawn_ms = now;
    return changed;
}

void Pmr171Acall_Line(unsigned i, char *buf, size_t n)
{
    if (!n) return;
    buf[0] = 0;
    if (i < 3 || i == 11) load();
    if (i == 0) snprintf(buf, n, "Mode   %s", acl_mode_name[cfg.mode]);
    else if (i == 1) snprintf(buf, n, "COUNT  %u", cfg.count);
    else if (i == 2) snprintf(buf, n, "DELAY  %u s", cfg.delay_s);
    else if (i < 11 && ed_slot >= 0 && i - 3u == (unsigned)ed_slot) {   /* the entry: its text, the pending part in brackets */
        const char *t = t9_text(&ed), *p = t9_pending(&ed);
        const size_t tl = strlen(t), room = 22u;   /* the tail that fits beside "n> " */
        snprintf(buf, n, "%u> %s%s%s%s_", i - 2u, tl > room ? t + tl - room : t, *p ? "[" : "", p, *p ? "]" : "");
    }
    else if (i < 11) { load(); acl_slot_line(&cfg, i - 3, buf, n); }
    else if (note && !acl_running(&run)) snprintf(buf, n, "%s", note);
    else if (ed_slot >= 0) {
        const int left = t9_left(&ed);
        snprintf(buf, n, "%s %d left. Press: set, hold: back", ed.mode == T9_PREDICT ? "T9" : ed.mode == T9_MULTITAP ? "ABC" : "123", left);
    }
    else acl_state_line(&run, HAL_GetTick(), buf, n);
}

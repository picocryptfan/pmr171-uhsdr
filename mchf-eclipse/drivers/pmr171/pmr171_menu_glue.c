/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the radio's settings over the open protocol (MENU_READ, SET_GET, SET_STEP, SET_VALUE,
 * SET_DESC, SET_TEXT and the pushes), all from the Settings table (settings.c) through its rows' own
 * get and set (pmr171_uiapps_glue.c), and the panels' mode items.  menu-out: UHSDR's menu is out of
 * this image, so nothing here walks or steps it.  See pmr171_menu_glue.h. */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "audio_management.h"
#include "dspctl.h"
#include "pmr171_menu_glue.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_chan_glue.h"
#include "pmr171_uiapps_glue.h"
#include "menuwalk.h"
#include "oproto.h"
#include "uikeys.h"
#include "audio_driver.h"
#include "pmr171_lmsnr.h"
#include "pmr171_notch.h"
#include <stdio.h>
#include <string.h>

#define PUSH_ITEMS       (ST_ROWS + ST_GROUPS)   /* positions with a hash kept for the pushes: the table's groups and rows */
#define MODEL            ST_M_PMR171   /* the table's rows on this model (settings.h) */
#define PUSH_PER_PASS    4u
#define PUSH_EVERY_MS    10u

static uint16_t seen[PUSH_ITEMS];
static struct mw_all pit;
static bool pit_on;
static uint32_t push_ms;
static struct mw_owed owed;           /* mode-row-push: rows one link changed, owed to the other links */
static Pmr171MenuPushBut but_fn;
static int but_port;
static int send_but(const struct oproto_msg *m, int seq) { (void)seq; return but_fn(m, but_port); }

int32_t Pmr171Menu_ModeGet(unsigned ctl)
{
    switch (ctl) {
    case UK_MENU_COMP:    return ts.tx_comp_level;
    case UK_MENU_MIC:     return ts.tx_gain[TX_AUDIO_MIC];
    case UK_MENU_FMDEV:   return RadioManagement_FmDevIs5khz() ? 1 : 0;
    case UK_MENU_TONE_TX: return (int32_t)ts.fm_subaudible_tone_gen_select;
    case UK_MENU_TONE_RX: return (int32_t)ts.fm_subaudible_tone_det_select;
    case UK_MENU_DIGI_SB: return ts.digi_lsb ? 1 : 0;
    case UK_MENU_NR_TYPE: return pmr171_nr_type;
    case UK_MENU_NB_ON:   return (ts.dsp.active & DSP_NB_ENABLE) ? 1 : 0;
    case UK_MENU_NOTCH_F: return (int32_t)ts.dsp.notch_frequency;
    case UK_MENU_NOTCH_W: return pmr171_notch_bw_hz;
    case UK_MENU_DSP_MODE: return ts.dsp.mode;
    case UK_MENU_ANOTCH: case UK_MENU_MNOTCH: case UK_MENU_PEAK: case UK_MENU_NR:
        return dspctl_is_on(ctl - UK_MENU_ANOTCH, ts.dsp.mode);
    default:              return 0;
    }
}

/* The panels' mode items with a row of the table: set and shown as the Settings page sets and shows
 * them.  The rest (-1) have no row: UHSDR's compressor level, the NB key's on and off, the manual
 * notch's frequency and the DSP key's state, set below as UHSDR's menu handlers set them. */
static int mode_row(unsigned ctl)
{
    switch (ctl) {
    case UK_MENU_MIC:     return ST_R_MIC_GAIN;
    case UK_MENU_FMDEV:   return ST_R_FM_DEV;
    case UK_MENU_TONE_TX: return ST_R_FM_TONE_TX;
    case UK_MENU_TONE_RX: return ST_R_FM_TONE_RX;
    case UK_MENU_NR_TYPE: return ST_R_NR_TYPE;
    case UK_MENU_NOTCH_W: return ST_R_NOTCH_W;
    default:              return -1;
    }
}

static int32_t clamp(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

_Static_assert(UK_MENU_MNOTCH - UK_MENU_ANOTCH == DSPCTL_I_MNOTCH && UK_MENU_PEAK - UK_MENU_ANOTCH == DSPCTL_I_PEAK
               && UK_MENU_NR - UK_MENU_ANOTCH == DSPCTL_I_NR, "dspctl rows in uk_menu_item order");
_Static_assert((int)DSP_SWITCH_NR == (int)DSPCTL_NR && (int)DSP_SWITCH_NOTCH == (int)DSPCTL_NOTCH
               && (int)DSP_SWITCH_NR_AND_NOTCH == (int)DSPCTL_NR_NOTCH && (int)DSP_SWITCH_NOTCH_MANUAL == (int)DSPCTL_MNOTCH
               && (int)DSP_SWITCH_PEAK_FILTER == (int)DSPCTL_PEAK, "dspctl states as UHSDR's");

static bool dsp_state(unsigned ctl) { return ctl >= UK_MENU_ANOTCH && ctl <= UK_MENU_NR; }

/* The DSP key's state that turns one of them on or off: NR and the auto notch keep each other. */
static int32_t dsp_mode_for(unsigned ctl, bool on)
{
    return (int32_t)dspctl_mode_for(ctl - UK_MENU_ANOTCH, ts.dsp.mode, on);
}

void Pmr171Menu_ModeSet(unsigned ctl, int32_t v)
{
    if (ctl >= UK_MENU_ITEMS || ts.txrx_mode != TRX_MODE_RX || ts.ptt_req)
        return;   /* the compressor and mic gain are TX items: not while transmitting or with a PTT asked for */
    if (ctl == UK_MENU_DIGI_SB)
    {   /* DIGI's sideband: no menu item behind it */
        ts.digi_lsb = v != 0;
        if (ts.dmod_mode == DEMOD_DIGI)
            UiDriver_SetDemodMode(DEMOD_DIGI);
        return;
    }
    if (dsp_state(ctl))
    {   /* the DSP state stepped to that one; nothing when it is already on or off */
        if (Pmr171Menu_ModeGet(ctl) != (v != 0))
            Pmr171Menu_ModeSet(UK_MENU_DSP_MODE, dsp_mode_for(ctl, v != 0));
        return;
    }
    if (Pmr171Menu_ModeGet(ctl) == v)
        return;   /* already there: no set, no side effect */
    const int row = mode_row(ctl);
    if (row >= 0)
    {
        Pmr171UiApps_RowSet((unsigned)row, st_clamp((unsigned)row, v));
        return;
    }
    switch (ctl) {
    case UK_MENU_COMP:      /* UHSDR's compressor level, -1 (off) to its most, then its parameters again */
        ts.tx_comp_level = (int16_t)clamp(v, -1, TX_AUDIO_COMPRESSION_MAX);
        AudioManagement_CalcTxCompLevel();
        if (ts.dmod_mode != DEMOD_CW)
            UiDriver_RefreshEncoderDisplay();
        break;
    case UK_MENU_NB_ON:     /* the NB key's toggle: on at level 0 it blanks nothing, so on at its on level */
        if (v != 0)
            ts.dsp.nb_setting = dspctl_nb_on_level(ts.dsp.nb_setting);
        ts.dsp.active = v != 0 ? (ts.dsp.active | DSP_NB_ENABLE) : (ts.dsp.active & ~DSP_NB_ENABLE);
        break;
    case UK_MENU_NOTCH_F:   /* EEPROM_MANUAL_NOTCH, in the encoder's bounds; the notch's coefficients again */
        ts.dsp.notch_frequency = (uint32_t)clamp(v, MIN_PEAK_NOTCH_FREQ, PMR171_NOTCH_FREQ_MAX);
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);
        break;
    case UK_MENU_DSP_MODE:  /* the DSP key's states one at a time, none in FM; a state the radio can't run is skipped */
        if (ts.dmod_mode == DEMOD_FM)
            break;
        {
            const int dir = v > (int32_t)ts.dsp.mode ? 1 : -1;
            for (unsigned n = 0; n < DSP_SWITCH_MAX; n++) {
                const int32_t cur = ts.dsp.mode, m = cur + dir;
                if (cur == v || (v > cur ? 1 : -1) != dir || m < DSP_SWITCH_OFF || m > DSP_SWITCH_MAX - 1)
                    break;   /* there, past it, or at an end */
                UiDriver_UpdateDSPmode((uint8_t)m);
                if ((int32_t)ts.dsp.mode == cur)
                    break;
            }
        }
        break;
    default:
        break;
    }
}

void Pmr171Menu_ModeText(unsigned ctl, char *buf, unsigned n)
{
    static const char *const dsp_names[DSP_SWITCH_MAX] = { "OFF", "NR", "NOTCH", "NR+NOTCH", "MAN NOTCH", "TONE" };
    if (n == 0)
        return;
    buf[0] = 0;
    if (ctl >= UK_MENU_ITEMS)
        return;
    const int row = mode_row(ctl);
    if (row >= 0)
    {
        st_text((unsigned)row, Pmr171UiApps_RowGet((unsigned)row), buf, n);
        return;
    }
    const int32_t v = Pmr171Menu_ModeGet(ctl);
    switch (ctl) {
    case UK_MENU_DIGI_SB:  snprintf(buf, n, "%s", v ? "LSB" : "USB"); break;
    case UK_MENU_COMP:     /* as UHSDR's menu showed it */
        if (v >= 0 && v < TX_AUDIO_COMPRESSION_SV) snprintf(buf, n, "%d", (int)v);
        else snprintf(buf, n, "%s", v == TX_AUDIO_COMPRESSION_MIN ? "OFF" : "CUS");
        break;
    case UK_MENU_NB_ON:    snprintf(buf, n, "%s", v ? "ON" : "OFF"); break;
    case UK_MENU_NOTCH_F:  snprintf(buf, n, "%luHz", (unsigned long)v); break;
    case UK_MENU_DSP_MODE: snprintf(buf, n, "%s", dsp_names[v >= 0 && v < DSP_SWITCH_MAX ? v : DSP_SWITCH_OFF]); break;
    default:               snprintf(buf, n, "%s", v ? "on" : "off"); break;   /* the DSP states */
    }
}

struct look { uint8_t kind, flags, sflags; int32_t v, lo, hi; char text[OPROTO_NAME_MAX > 32 ? OPROTO_NAME_MAX + 1 : 33]; };

/* A row of the settings table, or one of its groups: the value and text as the radio's Settings page has them. */
static void look_row(const struct mw_entry *e, struct look *o)
{
    memset(o, 0, sizeof *o);
    o->flags = MW_MF_ON;
    if (e->row < 0)
        return;                             /* a group: kind 0 */
    const unsigned r = (unsigned)e->row;
    const int32_t v = Pmr171UiApps_RowGet(r);
    o->kind = mw_row_kind(r);
    o->flags = mw_row_flags(r);
    if (o->kind == MW_K_LIST || o->kind == MW_K_NUMBER || o->kind == MW_K_ONOFF) {
        o->sflags = OPROTO_SF_NUMBER; o->v = v; o->lo = st_table[r].lo; o->hi = st_table[r].hi;
    }
    st_text(r, v, o->text, 33);
}

static bool send_setting(const struct mw_entry *e, const struct look *o, uint8_t extra, int seq, Pmr171MenuSend send)
{
    struct oproto_msg a;
    memset(&a, 0, sizeof a);
    a.type = OP_SETTING;
    a.u.setting.item = e->id;
    a.u.setting.flags = (uint8_t)(o->sflags | extra);
    a.u.setting.value = o->v; a.u.setting.min = o->lo; a.u.setting.max = o->hi;
    a.u.setting.text_len = (uint8_t)strlen(o->text);
    a.u.setting.text = (const uint8_t *)o->text;
    return send(&a, seq) != 0;
}

uint16_t Pmr171Menu_Read(uint16_t first, uint16_t count, int seq, Pmr171MenuSend send)
{
    struct mw_all it;
    struct mw_entry e;
    mw_all_begin(&it, MODEL);
    uint16_t next = 0;
    while (mw_all_next(&it, &e)) {
        next = (uint16_t)(e.pos + 1u);
        if (e.pos < first)
            continue;
        if (e.pos >= (uint32_t)first + count)
            return e.pos;
        struct look o;
        look_row(&e, &o);
        const char *label = e.row >= 0 ? st_table[e.row].label : ((const st_group_t *)e.d.ref)->name;
        struct oproto_msg a;
        memset(&a, 0, sizeof a);
        a.type = OP_MENU_ITEM;
        a.u.menu_item.item = e.id; a.u.menu_item.parent = e.parent;
        a.u.menu_item.kind = o.kind; a.u.menu_item.flags = o.flags;
        const size_t n = label ? strlen(label) : 0;
        a.u.menu_item.label_len = (uint8_t)(n > 32 ? 32 : n);
        a.u.menu_item.label = (const uint8_t *)(label ? label : "");
        if (send(&a, seq) == 0)
            return e.pos;                   /* no room: the client reads on from here */
    }
    return next > first ? next : first;
}

static void after(const struct mw_entry *e, int seq, Pmr171MenuSend send)
{
    struct look o;
    look_row(e, &o);
    if (e->pos < PUSH_ITEMS)   /* the reply tells the asker; a change goes to the other links as a push (mode-row-push) */
        seen[e->pos] = mw_reply_seen(&owed, seen[e->pos], mw_hash(o.text, o.v), e->id, Pmr171Oproto_AskPort());
    send_setting(e, &o, 0, seq, send);
}

/* SET_STEP and SET_VALUE on a row of the table: the radio's own range and TX rule (mw_row_*), then the same set
 * as its Settings page (Pmr171UiApps_RowSetLink: the TX policy's refusals, UHSDR's side effects). */
static int row_change(const struct mw_entry *e, bool step, int32_t arg, int tx_busy, int seq, Pmr171MenuSend send)
{
    if (e->row < 0)
        return MW_ERR_BAD;                  /* a group */
    const unsigned r = (unsigned)e->row;
    int32_t v = step ? Pmr171UiApps_RowGet(r) : arg;
    int x = step ? mw_row_steps(r, tx_busy != 0, (int)arg, &v) : mw_row_value(r, tx_busy != 0, &v);
    if (x == 0)
        x = Pmr171UiApps_RowSetLink(r, v);
    if (x == 0)
        after(e, seq, send);
    return x;
}

/* SET_DESC: a row's choice count, step, unit and help, and the choice names from `from` that fit room bytes. */
int Pmr171Menu_Desc(uint16_t id, uint16_t from, size_t room, int seq, Pmr171MenuSend send)
{
    static struct st_desc d;                /* off the stack: 280 bytes */
    struct mw_entry e;
    if (!mw_all_find(MODEL, id, &e))
        return MW_ERR_BAD;
    memset(&d, 0, sizeof d);
    d.unit = d.help = "";
    if (e.row >= 0)
        st_desc((unsigned)e.row, Pmr171UiApps_RowGet((unsigned)e.row), from, room, &d);
    struct oproto_msg a;
    memset(&a, 0, sizeof a);
    a.type = OP_SET_DESC_R;
    a.u.set_desc_r.item = id; a.u.set_desc_r.from = from; a.u.set_desc_r.count = d.count; a.u.set_desc_r.step = d.step;
    a.u.set_desc_r.unit_len = d.unit_len; a.u.set_desc_r.unit = (const uint8_t *)d.unit;
    a.u.set_desc_r.help_len = d.help_len; a.u.set_desc_r.help = (const uint8_t *)d.help;
    a.u.set_desc_r.names_len = d.names_len; a.u.set_desc_r.names = d.names;
    send(&a, seq);
    return 0;
}

/* SET_TEXT: a text row's value (the FT8 station so far), with SET_VALUE's TX rule; an id that isn't a text row
 * gets ERROR 3. */
int Pmr171Menu_Text(uint16_t id, const uint8_t *text, uint8_t n, int tx_busy, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    if (!mw_all_find(MODEL, id, &e) || e.row < 0)
        return MW_ERR_BAD;
    int r = mw_row_text((unsigned)e.row, tx_busy != 0, n);
    if (r)
        return r;
    char t[ST_TEXT_MAX + 1];
    memcpy(t, text, n);
    t[n] = 0;
    r = Pmr171UiApps_TextSetLink((unsigned)e.row, t);   /* the page's own set */
    if (r == 0)
        after(&e, seq, send);
    return r;
}

int Pmr171Menu_Get(uint16_t id, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    if (!mw_all_find(MODEL, id, &e))
        return MW_ERR_BAD;
    struct look o;
    look_row(&e, &o);
    send_setting(&e, &o, 0, seq, send);
    return 0;
}

/* link-fix: Import channels and Load channel sets from a link, asked as the radio's page asks (a second
 * press): the first SET_STEP +1 answers SETTING with OPROTO_SF_ASK and the question, a second runs it. */
static struct mw_arm arm;
static int action_step(const struct mw_entry *e, int8_t steps, int tx_busy, int seq, Pmr171MenuSend send)
{
    const unsigned r = (unsigned)e->row;
    const int x = mw_action_step(&arm, r, Pmr171Oproto_MenuPort(), steps, tx_busy != 0, HAL_GetTick());
    if (x != MW_ACT_ASK && x != MW_ACT_RUN)
        return x;
    struct look o;
    look_row(e, &o);
    const char *t = mw_action_text(r);
    if (x == MW_ACT_RUN)
        t = (r == ST_R_CHAN_IMPORT ? Pmr171Chan_ImportStock() : Pmr171Chan_LoadSets()) ? "Done" : "Failed";
    strncpy(o.text, t, sizeof o.text - 1);
    o.text[sizeof o.text - 1] = 0;
    send_setting(e, &o, x == MW_ACT_ASK ? OPROTO_SF_ASK : 0u, seq, send);
    return 0;
}

int Pmr171Menu_Step(uint16_t id, int8_t steps, int tx_busy, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    if (steps == 0 || !mw_all_find(MODEL, id, &e))
        return MW_ERR_BAD;
    if (e.row >= 0 && mw_row_kind((unsigned)e.row) == MW_K_ACTION)
        return action_step(&e, steps, tx_busy, seq, send);
    arm.on = 0;                             /* any other step takes a question back */
    return row_change(&e, true, steps, tx_busy, seq, send);
}

int Pmr171Menu_Set(uint16_t id, int32_t value, int tx_busy, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    arm.on = 0;
    if (!mw_all_find(MODEL, id, &e))
        return MW_ERR_BAD;
    return row_change(&e, false, value, tx_busy, seq, send);
}

/* A row's set is done in one go (row_change), so no SET_VALUE runs on over passes any more: UHSDR's
 * items took one handler step at a time.  Kept for the link's pass (pmr171_oproto_glue.c). */
void Pmr171Menu_PassBegin(int tx_busy) { (void)tx_busy; }
void Pmr171Menu_SetCancel(void) { }
int Pmr171Menu_SetMore(int tx_busy, Pmr171MenuSend send) { (void)tx_busy; (void)send; return 0; }

void Pmr171Menu_PushReset(void)
{
    memset(seen, 0, sizeof seen);
    pit_on = false;
}

void Pmr171Menu_PushPoll(Pmr171MenuSend send, Pmr171MenuPushBut but)
{
    const uint32_t now = HAL_GetTick();
    if (now - push_ms < PUSH_EVERY_MS)
        return;
    push_ms = now;
    struct mw_entry e;
    unsigned k = 0;
    uint16_t id;
    for (; k < PUSH_PER_PASS && mw_owed_peek(&owed, &id, &but_port); k++) {   /* owed rows first, in the same rate */
        if (mw_all_find(MODEL, id, &e)) {
            struct look o;
            look_row(&e, &o);
            but_fn = but;
            if (!send_setting(&e, &o, OPROTO_SF_PUSHED, -1, send_but))
                return;                     /* no room: again next pass */
        }
        mw_owed_drop(&owed);
    }
    for (; k < PUSH_PER_PASS; ) {
        if (!pit_on) { mw_all_begin(&pit, MODEL); pit_on = true; }
        if (!mw_all_next(&pit, &e)) { pit_on = false; return; }
        if (e.d.kind != MW_ITEM || e.pos >= PUSH_ITEMS)
            continue;                       /* groups, and info rows that change all the time: SET_GET reads them */
        k++;
        struct look o;
        look_row(&e, &o);
        const uint16_t h = mw_hash(o.text, o.v);
        if (seen[e.pos] && seen[e.pos] != h && !send_setting(&e, &o, OPROTO_SF_PUSHED, -1, send))
            return;                         /* no room: the same item again next pass */
        seen[e.pos] = h;
    }
}

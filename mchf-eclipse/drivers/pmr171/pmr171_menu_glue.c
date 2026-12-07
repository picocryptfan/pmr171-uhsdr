/* SPDX-License-Identifier: GPL-3.0-or-later
 * See pmr171_menu_glue.h.  A value comes from a probe: while the glue draws an item,
 * UHSDR's step helpers (UiDriverMenuItemChangeUInt8 and the rest, which every on/off
 * helper ends in) report the value and its min and max.  An item whose handler reports one
 * is a number, list or on/off item with a value; one that reports none or several has only
 * its text, stepped.  No pointer is kept: many handlers step a copy on their stack. */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "dspctl.h"
#include "ui_menu.h"
#include "ui_menu_internal.h"
bool UiMenu_IsEnabled(const MenuDescriptor *entry);   /* ui_menu_internal.c; UHSDR's bool, before <stdbool.h> */
#include "pmr171_menu_glue.h"
#include "pmr171_uiapps_glue.h"
#include "menuwalk.h"
#include "oproto.h"
#include "uikeys.h"
#include "audio_driver.h"
#include "pmr171_lmsnr.h"
#include "pmr171_notch.h"
#include <string.h>

#define UHSDR_MENU_POW   6u     /* "PA Configuration", ui_menu_structure.c's enum MENU_GROUP_ITEM */
#define PUSH_ITEMS       680u   /* positions with a hash kept for the pushes: the table's rows, then UHSDR's */
#define MODEL            ST_M_PMR171   /* the table's rows on this model (settings.h) */
#define PUSH_PER_PASS    4u
#define PUSH_EVERY_MS    10u

/* TX-related outside "PA Configuration": changes stay behind the TX check (OPROTO_MF_TX). */
static const uint16_t tx_ids[] = {
    CONFIG_TX_DISABLE, CONFIG_PMR171_TX_RANGE, CONFIG_PMR171_REGION, MENU_MIC_TYPE,
    MENU_ALC_RELEASE, MENU_ALC_POSTFILT_GAIN, MENU_TX_COMPRESSION_LEVEL,
    CONFIG_VSWR_PROTECTION_THRESHOLD, CONFIG_CW_PA_BIAS, CONFIG_PA_BIAS, CONFIG_RF_FWD_PWR_NULL,
    CONFIG_80M_TX_IQ_GAIN_BAL, CONFIG_80M_TX_IQ_PHASE_BAL, CONFIG_10M_TX_IQ_GAIN_BAL, CONFIG_10M_TX_IQ_PHASE_BAL,
    CONFIG_80M_TX_IQ_GAIN_BAL_TRANS_OFF, CONFIG_80M_TX_IQ_PHASE_BAL_TRANS_OFF, CONFIG_10M_TX_IQ_GAIN_BAL_TRANS_OFF,
    CONFIG_10M_TX_IQ_PHASE_BAL_TRANS_OFF, CONFIG_20M_TX_IQ_GAIN_BAL, CONFIG_20M_TX_IQ_PHASE_BAL,
    CONFIG_15M_TX_IQ_GAIN_BAL, CONFIG_15M_TX_IQ_PHASE_BAL, CONFIG_10M_UP_TX_IQ_GAIN_BAL, CONFIG_10M_UP_TX_IQ_PHASE_BAL,
    CONFIG_20M_TX_IQ_GAIN_BAL_TRANS_OFF, CONFIG_20M_TX_IQ_PHASE_BAL_TRANS_OFF, CONFIG_15M_TX_IQ_GAIN_BAL_TRANS_OFF,
    CONFIG_15M_TX_IQ_PHASE_BAL_TRANS_OFF, CONFIG_10M_UP_TX_IQ_GAIN_BAL_TRANS_OFF, CONFIG_10M_UP_TX_IQ_PHASE_BAL_TRANS_OFF,
    CONFIG_FWD_REV_COUPLING_2200M_ADJ, CONFIG_FWD_REV_COUPLING_630M_ADJ, CONFIG_FWD_REV_COUPLING_160M_ADJ,
    CONFIG_FWD_REV_COUPLING_80M_ADJ, CONFIG_FWD_REV_COUPLING_40M_ADJ, CONFIG_FWD_REV_COUPLING_20M_ADJ,
    CONFIG_FWD_REV_COUPLING_15M_ADJ, CONFIG_FWD_REV_COUPLING_6M_ADJ, CONFIG_FWD_REV_COUPLING_2M_ADJ,
    CONFIG_FWD_REV_COUPLING_70CM_ADJ, CONFIG_FWD_REV_COUPLING_23CM_ADJ, CONFIG_FWD_REV_SENSE_SWAP,
    CONFIG_XVTR_FREQUENCY_OFFSET_TX, CONFIG_AM_TX_FILTER_DISABLE, CONFIG_SSB_TX_FILTER,
    CONFIG_TUNE_TONE_MODE, CONFIG_CAT_PTT_RTS, CONFIG_REDUCE_POWER_ON_LOW_BANDS, CONFIG_REDUCE_POWER_ON_HIGH_BANDS,
    MENU_DEBUG_TX_AUDIO,
    /* the TX frequency, the filter wiring and the TX path: CW offset, FM TX tones and deviation, digital mode */
    CONFIG_FREQUENCY_CALIBRATE, MENU_CW_OFFSET_MODE,
    MENU_CW_AUTO_MODE_SELECT, MENU_FM_DEV_MODE, MENU_FM_GEN_SUBAUDIBLE_TONE,
    MENU_DIGITAL_MODE_SELECT,   /* CONFIG_TX_OUT_ENABLE is not built here: CONFIG_PMR171_TX_RANGE is */
};
/* Actions the link never runs: config backup and restore, the serial EEPROM's resets, resets
 * and runs that need the operator at the radio.  Listed as kind 5, refused (ERROR 3). */
static const uint16_t action_ids[] = {
    MENU_BACKUP_CONFIG, MENU_RESTORE_CONFIG, MENU_RESTART_CODEC, CONFIG_PMR171_CHAN_IMPORT, CONFIG_PMR171_CHAN_SETS,
    CONFIG_RESET_SER_EEPROM, CONFIG_RESET_SER_EEPROM_SIGNATURE, MENU_DEBUG_OSC_SI5351_PLLRESET,
    MENU_DEBUG_TWINPEAKS_CORR_RUN, CONFIG_RTC_RESET, CONFIG_RTC_START, MENU_DEBUG_CLONEOUT, MENU_DEBUG_CLONEIN,
};

static struct { bool on, mixed; uint8_t n; int32_t v, lo, hi; } pr;
static struct { struct mw_entry e; struct mw_set s; int seq; } ms;   /* the SET_VALUE in progress */
static unsigned pass_left;                  /* SET_VALUE steps left this pass */
static bool quiet;
static uint16_t seen[PUSH_ITEMS];
static struct mw_all pit;
static bool pit_on;
static uint32_t push_ms;

void Pmr171Menu_Probe(int32_t value, int32_t lo, int32_t hi)
{
    if (!pr.on)
        return;
    if (pr.n == 0) { pr.v = value; pr.lo = lo; pr.hi = hi; }
    else if (pr.lo != lo || pr.hi != hi) pr.mixed = true;
    if (pr.n < 255u) pr.n++;
}

int Pmr171Menu_Quiet(void) { return quiet; }

static const uint16_t mode_items[UK_MENU_ITEMS] = {
    [UK_MENU_COMP] = MENU_TX_COMPRESSION_LEVEL, [UK_MENU_MIC] = MENU_MIC_GAIN, [UK_MENU_FMDEV] = MENU_FM_DEV_MODE,
    [UK_MENU_TONE_TX] = MENU_FM_GEN_SUBAUDIBLE_TONE, [UK_MENU_TONE_RX] = MENU_FM_DET_SUBAUDIBLE_TONE,
    [UK_MENU_NR_TYPE] = MENU_PMR171_NR_TYPE, [UK_MENU_NB_ON] = MENU_PMR171_DSP_NB, [UK_MENU_NOTCH_F] = MENU_PMR171_NOTCH_FREQ,
    [UK_MENU_NOTCH_W] = MENU_PMR171_NOTCH_BW, [UK_MENU_DSP_MODE] = MENU_PMR171_DSP_MODE,
};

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

/* One encoder step (dir +1 or -1), or the item drawn (dir 0), quietly, as look_at does. */
static const char *mode_item(unsigned ctl, int dir, char *options)
{
    const char *txt = NULL;
    uint32_t clr = White;
    strcpy(options, "ERROR");
    quiet = true;
    UiMenu_UpdateItem(mode_items[ctl], dir ? MENU_PROCESS_VALUE_CHANGE : MENU_RENDER_ONLY, 0, dir, options, &txt, &clr);
    quiet = false;
    return txt != NULL ? txt : options;
}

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
    char options[48];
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
    {   /* the DSP Mode item stepped to that state; nothing when it is already on or off */
        if (Pmr171Menu_ModeGet(ctl) != (v != 0))
            Pmr171Menu_ModeSet(UK_MENU_DSP_MODE, dsp_mode_for(ctl, v != 0));
        return;
    }
    const int dir0 = v > Pmr171Menu_ModeGet(ctl) ? 1 : -1;
    for (unsigned n = 0; n < 128u; n++) {   /* capped above the widest item (mic gain, 2-99); an item that won't move stops at once */
        const int32_t cur = Pmr171Menu_ModeGet(ctl);
        if (cur == v || (v > cur ? 1 : -1) != dir0)
            break;   /* there, or past it: DSP Mode skips a state the radio can't run now */
        mode_item(ctl, dir0, options);
        if (Pmr171Menu_ModeGet(ctl) == cur)
            break;
    }
}

void Pmr171Menu_ModeText(unsigned ctl, char *buf, unsigned n)
{
    char options[48];
    if (n == 0)
        return;
    buf[0] = 0;
    if (ctl >= UK_MENU_ITEMS)
        return;
    if (ctl == UK_MENU_DIGI_SB)
    {
        strncpy(buf, ts.digi_lsb ? "LSB" : "USB", n - 1);
        buf[n - 1] = 0;
        return;
    }
    if (dsp_state(ctl))
    {
        strncpy(buf, Pmr171Menu_ModeGet(ctl) ? "on" : "off", n - 1);
        buf[n - 1] = 0;
        return;
    }
    const char *txt = mode_item(ctl, 0, options);
    while (*txt == ' ')
        txt++;
    strncpy(buf, txt, n - 1);
    buf[n - 1] = 0;
}

static bool in(const uint16_t *t, size_t n, uint16_t v)
{
    for (size_t i = 0; i < n; i++)
        if (t[i] == v)
            return true;
    return false;
}

static bool get(void *ctx, uint16_t g, uint16_t i, struct mw_desc *d)
{
    (void)ctx;
    const MenuDescriptor *m = &groups[g].entries[i];
    if (m->kind == MENU_STOP)
        return false;
    d->group = m->menuId; d->kind = m->kind; d->number = m->number; d->ref = m;
    return true;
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

/* Draw one entry as the menu does, quietly; mode MENU_PROCESS_VALUE_CHANGE with var +1 or -1 is one encoder step. */
static void look_at(const struct mw_entry *e, MenuProcessingMode_t mode, int var, struct look *o)
{
    if (e->row != MW_ROW_MENU) {
        look_row(e, o);
        return;
    }
    const MenuDescriptor *m = e->d.ref;
    char options[48];
    const char *txt = NULL;
    uint32_t clr = White;
    memset(o, 0, sizeof *o);
    strcpy(options, "ERROR");
    memset(&pr, 0, sizeof pr);
    pr.on = true;
    quiet = true;                           /* handlers that draw at the menu's row don't */
    if (m->kind == MENU_ITEM)
        UiMenu_UpdateItem(m->number, mode, 0, var, options, &txt, &clr);
    else if (m->kind == MENU_INFO)
        txt = UiMenu_GetSystemInfo(&clr, m->number);
    else if (m->kind == MENU_TEXT)
        txt = m->label;
    else
        txt = "";
    quiet = false;
    pr.on = false;
    if (txt == NULL)
        txt = options;
    while (*txt == ' ')
        txt++;
    strncpy(o->text, txt, 32);
    o->text[32] = 0;
    const bool action = m->kind == MENU_ITEM && in(action_ids, sizeof action_ids / sizeof action_ids[0], m->number);
    const bool probed = m->kind == MENU_ITEM && pr.n == 1 && !pr.mixed;
    o->kind = mw_kind(m->kind, probed, pr.lo, pr.hi, o->text, action);
    if (probed && !action) { o->sflags = OPROTO_SF_NUMBER; o->v = pr.v; o->lo = pr.lo; o->hi = pr.hi; }
    const bool tx = m->menuId == UHSDR_MENU_POW || (m->kind == MENU_GROUP && m->number == UHSDR_MENU_POW)
                 || (m->kind == MENU_ITEM && in(tx_ids, sizeof tx_ids / sizeof tx_ids[0], m->number));
    o->flags = (uint8_t)((UiMenu_IsEnabled(m) ? OPROTO_MF_ON : 0) | (tx ? OPROTO_MF_TX : 0));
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
    mw_all_begin(&it, get, NULL, MODEL);
    uint16_t next = 0;
    while (mw_all_next(&it, &e)) {
        next = (uint16_t)(e.pos + 1u);
        if (e.pos < first)
            continue;
        if (e.pos >= (uint32_t)first + count)
            return e.pos;
        struct look o;
        look_at(&e, MENU_RENDER_ONLY, 0, &o);
        const char *label = e.row >= 0 ? st_table[e.row].label
                          : e.row == MW_ROW_GROUP ? ((const st_group_t *)e.d.ref)->name
                          : e.row == MW_ROW_UHSDR ? "UHSDR menu" : ((const MenuDescriptor *)e.d.ref)->label;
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
    look_at(e, MENU_RENDER_ONLY, 0, &o);
    if (e->pos < PUSH_ITEMS)
        seen[e->pos] = mw_hash(o.text, o.v);   /* the reply says it; no push of our own change */
    send_setting(e, &o, 0, seq, send);
    if (ts.menu_mode)
        UiMenu_RenderMenu(MENU_RENDER_ONLY);    /* the radio's screen shows it too */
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

/* SET_DESC: a row's choice count, step, unit and help, and the choice names from `from` that fit room bytes;
 * an entry of UHSDR's tree has none of these (count 0, step 0, no unit or help). */
int Pmr171Menu_Desc(uint16_t id, uint16_t from, size_t room, int seq, Pmr171MenuSend send)
{
    static struct st_desc d;                /* off the stack: 280 bytes */
    struct mw_entry e;
    if (!mw_all_find(get, NULL, MODEL, id, &e))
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
    if (!mw_all_find(get, NULL, MODEL, id, &e) || e.row < 0)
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
    if (!mw_all_find(get, NULL, MODEL, id, &e))
        return MW_ERR_BAD;
    struct look o;
    look_at(&e, MENU_RENDER_ONLY, 0, &o);
    send_setting(&e, &o, 0, seq, send);
    return 0;
}

int Pmr171Menu_Step(uint16_t id, int8_t steps, int tx_busy, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    struct look o;
    if (steps == 0 || !mw_all_find(get, NULL, MODEL, id, &e))
        return MW_ERR_BAD;
    if (e.row != MW_ROW_MENU)
        return row_change(&e, true, steps, tx_busy, seq, send);
    look_at(&e, MENU_RENDER_ONLY, 0, &o);
    const int r = mw_can_change(o.kind, o.flags, tx_busy != 0);
    if (r)
        return r;
    ms.e = e;                               /* each step counts against the pass's cap, as SET_VALUE's */
    ms.seq = seq;
    mw_step_start(&ms.s, steps);
    return Pmr171Menu_SetMore(tx_busy, send);
}

int Pmr171Menu_Set(uint16_t id, int32_t value, int tx_busy, int seq, Pmr171MenuSend send)
{
    struct mw_entry e;
    struct look o;
    if (!mw_all_find(get, NULL, MODEL, id, &e))
        return MW_ERR_BAD;
    if (e.row != MW_ROW_MENU)
        return row_change(&e, false, value, tx_busy, seq, send);
    look_at(&e, MENU_RENDER_ONLY, 0, &o);
    int r = mw_can_change(o.kind, o.flags, tx_busy != 0);
    if (!r)
        r = mw_check_value(o.sflags & OPROTO_SF_NUMBER, value, o.lo, o.hi);
    if (r)
        return r;
    ms.e = e;
    ms.seq = seq;
    mw_set_start(&ms.s, o.v, value);
    return Pmr171Menu_SetMore(tx_busy, send);
}

void Pmr171Menu_PassBegin(int tx_busy) { pass_left = mw_pass_steps(tx_busy != 0); }
void Pmr171Menu_SetCancel(void) { ms.s.on = false; }

int Pmr171Menu_SetMore(int tx_busy, Pmr171MenuSend send)
{
    if (!ms.s.on)
        return 0;
    struct look o;
    look_at(&ms.e, MENU_RENDER_ONLY, 0, &o);
    const int r = mw_can_change(o.kind, o.flags, tx_busy != 0);
    if (r) {
        ms.s.on = false;                        /* TX began part way on a TX item: ERROR 7, the value as it got */
        return r;
    }
    for (int d; pass_left && (d = mw_set_next(&ms.s, o.v)) != 0; pass_left--) {
        look_at(&ms.e, MENU_PROCESS_VALUE_CHANGE, d, &o);
        look_at(&ms.e, MENU_RENDER_ONLY, 0, &o);
    }
    if (ms.s.on)
        return MW_PENDING;                      /* the pass's steps are spent: on with the next pass */
    after(&ms.e, ms.seq, send);
    return 0;
}

void Pmr171Menu_PushReset(void)
{
    memset(seen, 0, sizeof seen);
    pit_on = false;
}

void Pmr171Menu_PushPoll(Pmr171MenuSend send)
{
    const uint32_t now = HAL_GetTick();
    if (now - push_ms < PUSH_EVERY_MS)
        return;
    push_ms = now;
    struct mw_entry e;
    for (unsigned k = 0; k < PUSH_PER_PASS; ) {
        if (!pit_on) { mw_all_begin(&pit, get, NULL, MODEL); pit_on = true; }
        if (!mw_all_next(&pit, &e)) { pit_on = false; return; }
        if (e.d.kind != MENU_ITEM || e.pos >= PUSH_ITEMS)
            continue;                       /* info lines change all the time: SET_GET reads them */
        k++;
        struct look o;
        look_at(&e, MENU_RENDER_ONLY, 0, &o);
        const uint16_t h = mw_hash(o.text, o.v);
        if (seen[e.pos] && seen[e.pos] != h && !send_setting(&e, &o, OPROTO_SF_PUSHED, -1, send))
            return;                         /* no room: the same item again next pass */
        seen[e.pos] = h;
    }
}

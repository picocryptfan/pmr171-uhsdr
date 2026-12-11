/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**  PMR-171: the apps grid and the screens behind it (pmr171_uiapps_glue.h). The keys
**  and SET's rows are ../../firmware/uiapps; this file draws and applies them.
**  Nothing here transmits: the VSWR sweep does nothing in this image, and TX lock and
**  TX range only set the values the TX policy reads (pmr171_txpolicy_glue.c).
**  License:   GNU GPLv3
************************************************************************************/
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_lcd_hy28.h"
#include "radio_management.h"
#include "pmr171_rfpath_glue.h"   /* pmr171_rfpath_model */
#include "ui_configuration.h"
#include "pmr171_mainview_glue.h"
#include "pmr171_uikeys_glue.h"
#if defined(PMR171_CAT)
#include "pmr171_keys_glue.h"   /* linked-off: pmr171_linkdiag */
#endif
#include "pmr171_uiapps_glue.h"
#include "pmr171_expander_glue.h"   /* owner-asks: Pmr171Expander_ApplyAnswer */
#include "pmr171_fwupdate_glue.h"   /* before the portable headers: their <stdbool.h> would change its bool */
#include "pmr171_modekey_glue.h"
#include "pmr171_font.h"
#include "pmr171_txpolicy_glue.h"
#include "pmr171_gps_glue.h"
#include "pmr171_acall_glue.h"   /* the A-CALL app (acall) */
#include "pmr171_hop_glue.h"   /* the HFSS app: Pmr171Hop_Screen, _Ui */
#include "pmr171_chanui_glue.h"
#include "pmr171_chan_glue.h"   /* store-v2-fix-4: Reset store */
#include "pmr171_lights_glue.h"
#include "pmr171_cat_glue.h"   /* pmr171_hvol */
#include "pmr171_afx.h"
#include "pmr171_txprotect_glue.h"   /* pmr171_tot_timer */
#include "pmr171_vox_glue.h"
#include "cw_decoder.h"   /* cw_decoder_config */
#include "pmr171_ft8_glue.h"   /* pmr171_ft8_mode, _wd */
#include "pmr171_fdv.h"   /* FreeDV's panel controls: the table's FreeDV rows */
#include "pmr171_olivia_glue.h"
#include "pmr171_dec_glue.h"   /* pmr171_decoder, _wefax_lpm, _ioc */
#include "codec.h"
#include "audio_driver.h"
#include "audio_management.h"
#include "audio_agc.h"
#include "audio_nr.h"
#include "pmr171_lmsnr.h"
#include "pmr171_nb.h"
#include "pmr171_notch.h"
#if defined(PMR171_CAT)
#include "pmr171_oproto_glue.h"
#include "pmr171_usb_glue.h"    /* pmr171_usb_sdr */
#include "pmr171_uart_glue.h"   /* pmr171_rs232 */
#include "pmr171_gps_glue.h"    /* settings-g7-10: pmr171_gps_en, _grid */
#include "ui_menu.h"            /* settings-g11: UiMenu_GetSystemInfo, the System rows' text */
#include "uhsdr_rtc.h"          /* settings-time: Rtc_GetTime, hrtc */
#include "pmr171_sat_glue.h"
#include "pmr171_chan_glue.h"
#include "pmr171_eepromcal_glue.h"   /* pmr171_calib_imported */
#include "pmr171_aprs_glue.h"   /* pmr171_aprs_*, pmr171_kiss_tnc */
#include "pmr171_crypt_glue.h"  /* pmr171_crypt_*, Pmr171Crypt_KeysChanged */
#include "pmr171_hop_glue.h"    /* pmr171_hop_*, Pmr171Hop_Changed, _Note */
#include "pmr171_tuner_glue.h"  /* pmr171_tuner_*, the state */
#include "pmr171_bt_glue.h"
#include "cw_gen.h"
#include "cw_decoder.h"
#include "softdds.h"
#include "fm_subaudible_tone_table.h"   /* the CTCSS tones, by the FM rows' index */
#endif
#include "mainview.h"
#include "uikeys.h"
#include "uiapps.h"
#include "uimodes.h"   /* um_wrap: the help's word wrap */
#include "keyscreen.h"
#include "fwupdate.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_about_glue.h"
#include "pmr171_aprs_glue.h"  /* the APRS app: Pmr171Aprs_Screen */
#include "aprsapp.h"
#include "pmr171_version.h"   /* Pmr171_FirmwareName */
#include "rfp_board.h"         /* rfp_board_name */
#include "pmr171_fm_glue.h"     /* menu-out-fix: the broadcast FM rows */
#include "pmr171_koch_glue.h"   /* the Koch rows */
#include "pmr171_cwtext_glue.h" /* the CW beacon rows */
#include "osc_interface.h"
#include "ui_spectrum.h"      /* menu-out-fix-2: sd, SPECTRUM_AGC_SCALING */      /* osc->setPPM: frequency calibration */
#include <math.h>   /* the GPS rose */
#include <stdio.h>
#include <string.h>

_Static_assert(UA_ID_BACKLIGHT == EEPROM_PMR171_BACKLIGHT, "SET's brightness id");
_Static_assert(UA_ID_SLEEP == EEPROM_LCD_BLANKING_CONFIG, "SET's sleep id");
_Static_assert(UA_ID_KEY_LABELS == EEPROM_PMR171_KEY_LABELS, "SET's key labels id");
_Static_assert(UA_ID_LINKED_VIEW == EEPROM_PMR171_LINKED_VIEW, "SET's linked view id");
_Static_assert(UA_ID_APPS_ORDER == EEPROM_PMR171_APPS_ORDER, "SET's apps order id");
_Static_assert(UA_ID_CLOCK == EEPROM_PMR171_CLOCK_SRC, "SET's clock id");
_Static_assert(UA_ID_END == UK_ID_MODE_KEYS, "SET's ids end where the MODE key's press list begins");
_Static_assert(UK_ID_MODE_KEYS == EEPROM_PMR171_MODE_KEYS, "the MODE key's press list id");
_Static_assert(UK_ID_MODE_KEYS + 1u == UA_ID_SCAN_FIRST, "the scan ids follow the MODE key's");
_Static_assert(UA_ID_SCAN_RANGE == EEPROM_PMR171_SCAN_RANGE && UA_ID_SCAN_FROM == EEPROM_PMR171_SCAN_FROM
               && UA_ID_SCAN_TO == EEPROM_PMR171_SCAN_TO && UA_ID_SCAN_ON_SIG == EEPROM_PMR171_SCAN_ON_SIG
               && UA_ID_SCAN_WAIT == EEPROM_PMR171_SCAN_WAIT && UA_ID_SCAN_TIME == EEPROM_PMR171_SCAN_TIME
               && UA_ID_SCAN_PRIO == EEPROM_PMR171_SCAN_PRIO && UA_ID_SCAN_LEVEL == EEPROM_PMR171_SCAN_SLEVEL, "SET's scan ids");
_Static_assert(UA_ID_LAYOUT == UA_ID_SCAN_END && UA_ID_LAYOUT == EEPROM_PMR171_SCREEN_LAYOUT, "the layout id follows the scan's");
_Static_assert(UA_ID_LAYOUT + 1u == EEPROM_PMR171_FDV_SQL && EEPROM_PMR171_FDV_SQL + 1u == EEPROM_PMR171_NR_TYPE, "FreeDV squelch follows the layout id, then the noise tools' ids");
_Static_assert(UK_STEPS == 7, "SET's step row has seven choices");

#define W 320
#define F10  P171_FONT_13
#define F11  P171_FONT_14
#define F11B P171_FONT_14B
#define F28B P171_FONT_28B
#define F17B P171_FONT_17B
#define F16  P171_FONT_16
#define F16B P171_FONT_16B
#define F53B P171_FONT_53B   /* ASCII 32-63 only: digits and '.' */

static ua_state_t s;
static bool ready, up;
static uint32_t bottom_ms, links_ms, last_ms, linked_hz;
static bool bottom_on;
static ua_links_t links;
static const char *refused;   /* SET's message when the TX policy refused a value */
static const char busy[] ST_BANK2 = "Not while transmitting";
static uint8_t sat_row;            /* settings-g11: the Satellite row's pick */
static uint16_t act_armed = 0xFFFFu;   /* settings-g11: the replacing action row asked once, or none */
static const char m_again[] ST_BANK2 = "Replaces channels: press again", m_working[] ST_BANK2 = "Working",
    m_done[] ST_BANK2 = "Done", m_failed[] ST_BANK2 = "Failed", m_track[] ST_BANK2 = "Tracking", m_nosat[] ST_BANK2 = "No satellites from the app";   /* sectors 8-9, as the messages below (settings-move-9) */
static const char no_build[] ST_BANK2 = "Not in this build", bad_station[] ST_BANK2 = "A callsign, a space, a 4-character grid",
    bad_acl_text[] ST_BANK2 = "Letters, digits and signs only",
    bad_range[] ST_BANK2 = "The TX policy refused that range", bad_region[] ST_BANK2 = "The TX policy refused that region";   /* the link's ERROR 7 rule */
static char clock_shown[32];   /* the strip's volts and clock as drawn, "" when none */
static uint8_t linked_s, linked_af;
static ks_state_t kscr;        /* the Keys screen (firmware/keyscreen) */
static unsigned keys_pct;      /* the percent drawn on the making page */

static const mv_colours_t *C(void) { const mv_layout_t *m = Pmr171MainView_Layout(); return m ? m->col : NULL; }
static uint16_t col(uint32_t rgb) { return mv_rgb565(rgb); }
static void rect(int x, int y, int w, int h, uint16_t c) { if (w > 0 && h > 0) UiLcdHy28_DrawFullRect((uint16_t)x, (uint16_t)y, (uint16_t)h, (uint16_t)w, c); }

/* s cut to fit maxw pixels */
static const char *fit(const char *t, uint8_t f, int maxw, char *buf, size_t n)
{
    snprintf(buf, n, "%s", t);
    size_t l = strlen(buf);
    while (l > 0 && Pmr171Font_Width(buf, f) > maxw)
    {
        do { buf[--l] = 0; } while (l > 0 && (buf[l] & 0xC0) == 0x80);   /* whole UTF-8 characters */
    }
    return buf;
}

/* the mockup's T(): x and its baseline; align 0 left, 1 centre, 2 right. The x after it. */
static int text(int x, int base, const char *t, uint16_t fg, uint16_t bg, uint8_t f, int align)
{
    char b[64];
    fit(t, f, align == 1 ? W : align == 2 ? x : W - x, b, sizeof b);
    const int w = Pmr171Font_Width(b, f), top = base - Pmr171Font_Ascent(f);
    const int x0 = align == 1 ? x - w / 2 : align == 2 ? x - w : x;
    if (x0 < 0 || top < 0)
    {
        pmr171_text_lost++;
        return x;
    }
    Pmr171Font_Print((uint16_t)x0, (uint16_t)top, b, fg, bg, f);
    return x0 + w;
}

/* panel-speed: fn drawn into bands of full-width rows y..y+h-1, each sent in one window,
 * so no box shows before the text over it and a page lands band by band, not as a wipe.
 * fn runs once a band, draws every pixel of y..y+h-1 and changes nothing but the panel:
 * the clipped-text count is kept from its first run. Inside an open band (a page's draw),
 * fn simply runs once into it. */
static void banded(int y, int h, void (*fn)(void))
{
    const int rows = UiLcdHy28_BandRows();
    uint16_t lost = pmr171_text_lost;
    for (int b = y; b < y + h; b += rows)
    {
        const bool on = UiLcdHy28_BandBegin((uint16_t)b, (uint16_t)(y + h - b < rows ? y + h - b : rows));
        fn();
        if (b == y) { lost = pmr171_text_lost; } else { pmr171_text_lost = lost; }
        if (!on) { break; }
        UiLcdHy28_BandEnd();
    }
}

/* panel-speed: the last SET row step's draw (low half) and the last page draw (high half),
 * in microseconds from DWT->CYCCNT, 65535 at most. Read by SWD (symbol row). */
uint32_t pmr171_draw_us;
static uint32_t us_start(void)
{
#ifndef PMR171_PANELSIM
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return DWT->CYCCNT;
#else
    return 0;
#endif
}
static void us_end(uint32_t c0, bool page)
{
#ifndef PMR171_PANELSIM
    uint32_t us = (DWT->CYCCNT - c0) / (SystemCoreClock / 1000000u);
    if (us > 0xFFFFu) { us = 0xFFFFu; }
    pmr171_draw_us = page ? (pmr171_draw_us & 0xFFFFu) | us << 16 : (pmr171_draw_us & 0xFFFF0000u) | us;
#else
    (void)c0; (void)page;
#endif
}

#define TILE_H 58   /* three rows of tiles, then the two help lines */
#define SB 13   /* the strip's baseline: the 14 px text (ascent 13, 16 rows) fills the 16 px strip */
/* the strip's clock at its right, as the main view draws it: only while the RTC runs */
/* a value right-aligned in a fixed box on the strip, drawn over in place (no clear, no flash) */
static void box11(int x0, int w, const char *t, uint16_t fg, uint16_t bg)
{
    const int tw = Pmr171Font_Width(t, F11), tx = tw < w ? x0 + w - tw : x0;
    rect(x0, 0, tx - x0, 16, bg);
    if (t[0])
        text(tx, SB, t, fg, bg, F11, 0);
}

/* the widths of the strip's clock (hh:mm:ss) and volts boxes; the volts box holds "--.- V" too */
static void right_w(int *cw, int *vw)
{
    int dw = 0;
    for (char d[2] = { '0', 0 }; d[0] <= '9'; d[0]++)
        if (Pmr171Font_Width(d, F11) > dw)
            dw = Pmr171Font_Width(d, F11);
    *cw = 6 * dw + 2 * Pmr171Font_Width(":", F11);
    *vw = 3 * dw + Pmr171Font_Width(". V", F11);
    if (Pmr171Font_Width("--.- V", F11) > *vw)
        *vw = Pmr171Font_Width("--.- V", F11);
}

/* the strip's right, as the main view draws it: the supply volts always, the clock (hh:mm:ss) while
 * the RTC runs, each in a box of fixed width; redrawn only when a value changes (force: the strip's own) */
static void clock_draw_if(bool force)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char t[12], v[12], now[sizeof clock_shown];
    bool warn = false;
    uint16_t vc = 0;
    Pmr171MainView_ClockText(t, sizeof t);
    Pmr171MainView_VoltsText(v, sizeof v, &warn, &vc);
    snprintf(now, sizeof now, "%s|%s|%d%04x", v, t, (int)warn, (unsigned)vc);
    if (!force && strcmp(now, clock_shown) == 0)
        return;
    int cw, vw;
    right_w(&cw, &vw);
    if (!force && (clock_shown[0] && strstr(clock_shown, "||") == NULL) != (t[0] != 0))
        rect(W - 4 - cw - 7 - vw, 0, cw + 7 + vw, 16, bg);   /* the clock came or went: the volts move */
    int r = W - 4;
    rect(r, 0, 4, 16, bg);
    if (t[0])
    {
        box11(r - cw, cw, t, col(c->dim), bg);
        r -= cw + 7;
        rect(r, 0, 7, 16, bg);
    }
    box11(r - vw, vw, v, vc, bg);   /* the volts in their level's colour (battery-colour) */
    memcpy(clock_shown, now, sizeof clock_shown);
}

static void clock_draw(void) { clock_draw_if(true); }

/* a strip item cut to end by lim */
static int strip_item(int x, int lim, const char *t, uint16_t fg, uint16_t bg)
{
    char b[64];
    return text(x, SB, fit(t, F11, lim - x, b, sizeof b), fg, bg, F11, 0);
}

/* the mockup's strip(): its segments in 11 px, 7 px apart, cut to end 7 px left of the volts box */
static void strip(const char *a, const char *b, const char *c3)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char t[12];
    int cw, vw;
    right_w(&cw, &vw);
    Pmr171MainView_ClockText(t, sizeof t);
    const int lim = W - 4 - (t[0] ? cw + 7 : 0) - vw - 7;
    rect(0, 0, W, 16, bg);
    int x = strip_item(4, lim, a, col(c->amb), bg) + 7;
    if (b && b[0] && x < lim)
        x = strip_item(x, lim, b, col(c->dim), bg) + 7;
    if (c3 && c3[0] && x < lim)
        strip_item(x, lim, c3, col(c->fg), bg);
    clock_shown[0] = 0;
    clock_draw();
}

/* ---- the apps grid (vApps) ---- */
static void tile(unsigned i)
{
    const mv_colours_t *c = C();
    const unsigned pg = ua_slot_of(s.app) / UA_PER_PAGE, n = pg * UA_PER_PAGE + i;
    const int x = (int)(i % 4) * 80, y = 16 + (int)(i / 4) * TILE_H;
    if (n >= UA_APPS)
        return;
    const unsigned a = ua_app_at(n);   /* dead-settings-3: Apps shown's order */
    const bool sel = a == s.app;
    const uint16_t bg = sel ? col(c->amb) : col(c->panel), ink = col(c->bg);
    rect(x + 2, y + 2, 76, TILE_H - 4, bg);
    char d[4];   /* every tile numbered; the number keys open 1 to 9, the knob reaches 10 to 12 */
    snprintf(d, sizeof d, "%u", i + 1u);
    text(x + 7, y + 15, d, sel ? ink : col(c->dim), bg, F11, 0);
    text(x + 40, y + 35, ua_apps[a].code, sel ? ink : col(c->fg), bg, F17B, 1);
    text(x + 40, y + 51, ua_apps[a].name, sel ? ink : col(c->dim), bg, sel ? F11B : F10, 1);   /* bold on amber: readable */
}

static void apps_bottom(void)
{
    const mv_colours_t *c = C();
    char t[96];
    snprintf(t, sizeof t, "%s: %s", ua_apps[s.app].name, ua_apps[s.app].what);
    const int top = 16 + 3 * TILE_H;   /* two lines under the grid: the help is never cut */
    rect(0, top, W, 224 - top, col(c->strip));
    size_t cut = strlen(t);   /* the first line ends at the last space that fits */
    while (cut > 0)
    {
        char a[96];
        memcpy(a, t, cut);
        a[cut] = 0;
        if ((t[cut] == ' ' || t[cut] == 0) && Pmr171Font_Width(a, F11) <= W - 8)
            break;
        cut--;
    }
    char l2[96];
    snprintf(l2, sizeof l2, "%s", t[cut] ? t + cut + 1 : "");
    t[cut] = 0;
    text(4, top + 13, t, col(c->fg), col(c->strip), F11, 0);
    text(4, top + 29, l2, col(c->fg), col(c->strip), F11, 0);
}

static void draw_apps(void)
{
    char pg[16];
    snprintf(pg, sizeof pg, "page %u of %u", (unsigned)(ua_slot_of(s.app) / UA_PER_PAGE + 1), (unsigned)((UA_APPS + UA_PER_PAGE - 1u) / UA_PER_PAGE));
    strip("Apps", pg, NULL);
    for (unsigned i = 0; i < UA_PER_PAGE; i++)
        tile(i);
    apps_bottom();
}

/* ---- SET (vSet) ---- */
/* The RX filter model's names for the Settings table, from the model table (settings.h). */
const char *st_model_name(unsigned id)
{
    return id <= 7u ? Pmr171_ModelName((uint8_t)id) : NULL;
}

static volatile int32_t *iq_row(unsigned row);   /* menu-out-fix: below, by row_set */
static int32_t row_get(void *ctx, unsigned row)
{
    (void)ctx;
    switch (row)
    {
    case ST_R_BRIGHT:    return ts.lcd_backlight_brightness;
    case ST_R_ACL_MODE: case ST_R_ACL_COUNT: case ST_R_ACL_DELAY:
                         return Pmr171Acall_Get(row - ST_R_ACL_MODE);
    case ST_R_ACL_ON1: case ST_R_ACL_ON2: case ST_R_ACL_ON3: case ST_R_ACL_ON4:   /* apps-join: the slots' on rows */
    case ST_R_ACL_ON5: case ST_R_ACL_ON6: case ST_R_ACL_ON7: case ST_R_ACL_ON8:
                         return Pmr171Acall_Get(3u + (unsigned)Pmr171Acall_RowOn(row));
    case ST_R_SLEEP:     return (ts.lcd_backlight_blanking & LCD_BLANKING_ENABLE) ? (ts.lcd_backlight_blanking & LCD_BLANKING_TIMEMASK) : 0;
    case ST_R_KEYLABELS: return pmr171_key_labels;
    case ST_R_LAYOUT:    return pmr171_mv_disp;
    case ST_R_BEEP:      return (ts.flags2 & FLAGS2_KEY_BEEP_ENABLE) ? ts.beep_loudness : 0;
    case ST_R_STEP:      { const int i = uk_step_index(df.tuning_step); return i < 0 ? 2 : i; }
    case ST_R_AGC:       return agc_wdsp_conf.mode;
    case ST_R_AGC_THRESH: return agc_wdsp_conf.thresh;
    case ST_R_NB:        return ts.dsp.nb_setting;
    case ST_R_NB_TIME:   return pmr171_nb_tc_ms;
    case ST_R_NR:        return ts.dsp.nr_strength;
    case ST_R_NR_TYPE:   return pmr171_nr_type;
    case ST_R_LMS_GAIN:  return (int32_t)leakyLMS.two_mu_int;
    case ST_R_NOTCH_W:   return pmr171_notch_bw_hz;
    case ST_R_EDGE_SSB_LO: case ST_R_EDGE_SSB_HI: case ST_R_EDGE_CW_LO: case ST_R_EDGE_CW_HI:
                         return pmr171_rx_edge[row - ST_R_EDGE_SSB_LO];
    case ST_R_BAND_PULL: return pmr171_band_pull;
    case ST_R_OOB_KEEP:  return (ts.flags2 & FLAGS2_FREQ_MEM_LIMIT_RELAX) ? 1 : 0;
    case ST_R_RX_MODEL:  return pmr171_rfpath_model > 7 ? 8 : pmr171_rfpath_model;   /* 8: not set */
    case ST_R_LINKED:    return pmr171_linked_view;
    case ST_R_APPS:      return ua_apps_order;
    case ST_R_KEYLED:    return pmr171_key_led;
    case ST_R_LEDLVL:    return pmr171_led_level;
    case ST_R_DBM:       return ts.display_dbm;
    case ST_R_SPEC_SPEED:  return ts.scope_speed;
    case ST_R_WF_SPEED:    return ts.waterfall.speed;
    case ST_R_WF_COLOURS:  return ts.waterfall.color_scheme;
    case ST_R_BEEP_HZ:   return (int32_t)ts.beep_frequency;
    case ST_R_VOL_MAX:   return ts.rx_gain[RX_AUDIO_SPKR].max;
    case ST_R_HVOL:      return pmr171_hvol;
    case ST_R_LINEOUT:   return ts.lineout_gain;
    case ST_R_BASS:      return ts.dsp.bass_gain;
    case ST_R_TREBLE:    return ts.dsp.treble_gain;
    case ST_R_EQ500: case ST_R_EQ1K: case ST_R_EQ2K: return pmr171_eq_rx[row - ST_R_EQ500];
#if defined(PMR171_CAT)
    case ST_R_BT_VOL:    return pmr171_bt_vol;
    case ST_R_BT_MIC:    return pmr171_bt_mic;
    case ST_R_BT_MUSIC:  return pmr171_bt_music_vol;
#endif
    case ST_R_TXLOCK:    return Pmr171TxPolicy_LockOn();   /* store-v2-fix-3 1: on also while no settings loaded */
    case ST_R_TXRANGE:   return pmr171_tx_range;
    case ST_R_REGION:    return pmr171_region;
    case ST_R_SWR:       return ts.vswr_protection_threshold;
    case ST_R_TOT:       return pmr171_tot_timer;
    case ST_R_WATT_ON:   return pmr171_watt_on;
    case ST_R_WATT_HF:   return pmr171_watt_w[0];
    case ST_R_WATT_VU:   return pmr171_watt_w[1];
    case ST_R_TUNE_PWR:  return ts.tune_power_level;
    case ST_R_MIC_SRC:   return ts.tx_audio_source;
    case ST_R_MIC_GAIN:  return ts.tx_gain[TX_AUDIO_MIC];
    case ST_R_LINE_GAIN: return ts.tx_gain[ts.tx_audio_source == TX_AUDIO_MIC ? TX_AUDIO_LINEIN_L : ts.tx_audio_source];
    case ST_R_TX_COMP:   return pmr171_tx_comp;
    case ST_R_TX_BASS:   return ts.dsp.tx_bass_gain;
    case ST_R_TX_TREBLE: return ts.dsp.tx_treble_gain;
    case ST_R_TX_EQ500: case ST_R_TX_EQ1K: case ST_R_TX_EQ2K: return pmr171_eq_tx[row - ST_R_TX_EQ500];
    case ST_R_VOX:       return pmr171_vox_en;
    case ST_R_VOX_LEVEL: return pmr171_vox_threshold;
    case ST_R_CLOCK:     return pmr171_clock_src;
    case ST_R_TIME_H: case ST_R_TIME_M: case ST_R_TIME_S:   /* settings-time: the RTC, as UHSDR's RTC Hour, Min, Seconds */
    {
        RTC_TimeTypeDef t;
        Rtc_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
        return row == ST_R_TIME_H ? t.Hours : row == ST_R_TIME_M ? t.Minutes : t.Seconds;
    }
    case ST_R_TZ:        return pmr171_tz;
    case ST_R_DST:       return pmr171_dst;
    case ST_R_SECS:      return pmr171_clock_secs;
    case ST_R_GPS:       return pmr171_gps_en;
    case ST_R_GPS_CLOCK: return pmr171_gps_clock;
    case ST_R_GPS_GRID:  return pmr171_gps_grid;
    case ST_R_APRS_INT:  return pmr171_aprs_int;
    case ST_R_APRS_SSID: return pmr171_aprs_ssid;
    case ST_R_APRS_PATH: return pmr171_aprs_path;
    case ST_R_APRS_SYM:  return pmr171_aprs_sym;
    case ST_R_KISS:      return pmr171_kiss_tnc;
    case ST_R_USB_CONTROL: return pmr171_usb_control;
    case ST_R_MODE:      { const unsigned m = Pmr171ModeKey_Now(); return m < UK_MODES ? (int32_t)m : (int32_t)UK_MODES; }   /* usb-control: 20 other */
    case ST_R_CRYPT:     return pmr171_crypt_on;
    case ST_R_CRYPT_SLOT: return pmr171_crypt_slot;   /* the slot's number alone, never its key */
    case ST_R_CRYPT_RX:  return pmr171_crypt_rx;
    case ST_R_OWN_ID:    return pmr171_crypt_own;
    case ST_R_TARGET_ID: return pmr171_crypt_target;
    case ST_R_HOP_ON:    return pmr171_hop_on;
    case ST_R_HOP_SET:   return pmr171_hop_set;
    case ST_R_HOP_START: return (int32_t)(pmr171_hop_start / 1000u);   /* kHz; stored in Hz */
    case ST_R_HOP_END:   return (int32_t)(pmr171_hop_end / 1000u);
    case ST_R_HOP_STEP:  return pmr171_hop_step;
    case ST_R_HOP_FIRST: return pmr171_hop_mem_first;
    case ST_R_HOP_LAST:  return pmr171_hop_mem_last;
    case ST_R_HOP_RATE:  return pmr171_hop_rate;
    case ST_R_HOP_PATTERN: return pmr171_hop_pattern;
    case ST_R_HOP_TIME:  return pmr171_hop_time;
    case ST_R_HOP_HOLD:  return pmr171_hop_hold;
    case ST_R_METER:     return pmr171_meter;
    case ST_R_USB_SDR:   return pmr171_usb_sdr;
    case ST_R_RS232:     return pmr171_rs232;
    case ST_R_PTT_RTS:   return ts.enable_ptt_rts ? 1 : 0;
    case ST_R_FAN_TEMP:  return pmr171_fan_temp;
    case ST_R_FAN_AUTO:  return pmr171_fan_auto;
    case ST_R_TUNER_ON:  return pmr171_tuner_on;
    case ST_R_TUNER_AUTO: return pmr171_tuner_auto;
    case ST_R_TUNER_ACCEPT: return pmr171_tuner_accept;
    case ST_R_TUNER_TIME: return pmr171_tuner_time;
    case ST_R_TUNER_STEPS: return pmr171_tuner_steps;
    /* menu-out-fix-5: the last ROW_NEXT fields; a bit field's row reads its own bits */
    case ST_R_TXLINE_COL: return ts.spectrum_centre_line_colour;
    case ST_R_SM_ATTACK: return sm.config.alphaSplit.AttackAlpha;
    case ST_R_SM_DECAY:  return sm.config.alphaSplit.DecayAlpha;
    case ST_R_TX_METER:  return ts.tx_meter_mode;
    case ST_R_AM_ON:     return (ts.demod_mode_disable & DEMOD_AM_DISABLE) == 0;
    case ST_R_CW_ON:     return (ts.demod_mode_disable & DEMOD_CW_DISABLE) == 0;
    case ST_R_DIGI_ON:   return (ts.demod_mode_disable & DEMOD_DIGI_DISABLE) == 0;
    case ST_R_CWD_NOISE: return cw_decoder_config.noisecancel_enable;
    case ST_R_CWD_SPIKE: return cw_decoder_config.spikecancel;
    case ST_R_CWD_3G:    return cw_decoder_config.use_3_goertzels;
    case ST_R_CWD_SNAP:  return cw_decoder_config.snap_enable;
    case ST_R_CWD_LED:   return cw_decoder_config.show_CW_LED;
    /* menu-out-fix-7: each flag row reads and sets its own bit of FLAGS1, FLAGS2 or EXPFLAGS1, no other */
    case ST_R_TXUI_SW:      return (ts.flags1 & FLAGS1_TX_AUTOSWITCH_UI_DISABLE) == 0;
    case ST_R_SSB_TXF:      return (ts.flags1 & FLAGS1_SSB_TX_FILTER_DISABLE) == 0;
    case ST_R_AM_TXF:       return (ts.flags1 & FLAGS1_AM_TX_FILTER_DISABLE) == 0;
    case ST_R_MUTE_LO_TX:   return (ts.flags1 & FLAGS1_MUTE_LINEOUT_TX) != 0;
    case ST_R_DYN_TUNE:     return (ts.flags1 & FLAGS1_DYN_TUNE_ENABLE) != 0;
    case ST_R_DYN_SMOOTH:   return (ts.expflags1 & EXPFLAGS1_SMOOTH_DYNAMIC_TUNE) != 0;
    case ST_R_FM_MODE_ON:   return (ts.flags2 & FLAGS2_FM_MODE_ENABLE) != 0;
    case ST_R_SAM_ON:       return (ts.flags1 & FLAGS1_SAM_ENABLE) != 0;
    case ST_R_CAT_SANDBOX:  return (ts.flags1 & FLAGS1_CAT_IN_SANDBOX) != 0;
    case ST_R_TX_FILTER: return ts.tx_filter;
    case ST_R_LOWV_ON:   return (ts.low_power_config & LOW_POWER_ENABLE_MASK) == LOW_POWER_ENABLE;
    case ST_R_LOWV_AT:   return (ts.low_power_config & LOW_POWER_THRESHOLD_MASK) + LOW_POWER_THRESHOLD_OFFSET;   /* 0.1 V */
    case ST_R_MODEL_ASK: return pmr171_model_ask;
    case ST_R_CALIB:     return pmr171_calib_imported;   /* settings-g11: read only */
    /* menu-out-fix: the features and settings UHSDR's menu held, the same fields */
    case ST_R_FM_ON:     return pmr171_fm_open ? 1 : 0;
    case ST_R_FM_FREQ:   return pmr171_fm_freq;
    case ST_R_FM_VOL:    return pmr171_fm_vol;
    case ST_R_MIC_TYPE:  return ts.tx_mic_boost ? 1 : 0;
    case ST_R_CW_OFFSET: return RadioManagement_CWConfigValueToModeEntry(ts.cw_offset_mode)->dial_mode;
    case ST_R_BEACON_ON: return Pmr171CwBeacon_Running() ? 1 : 0;
    case ST_R_BEACON_MODE: return pmr171_cw_beacon_mode;
    case ST_R_BEACON_DOT: return pmr171_cw_beacon_dot;
    case ST_R_KOCH_ON:   return Pmr171Koch_Running() ? 1 : 0;
    case ST_R_KOCH_LESSON: return pmr171_koch_lesson;
    case ST_R_KOCH_WPM:  return pmr171_koch_wpm;
    case ST_R_KOCH_EFF:  return pmr171_koch_eff;
    case ST_R_FREQ_CAL:  return ts.freq_cal;
    case ST_R_DBM_CAL:   return ts.dbm_constant;
    case ST_R_VOLT_CAL:  return (int32_t)ts.voltmeter_calibrate;
    case ST_R_IQ_MODE:   return ts.iq_freq_mode;
    case ST_R_RX_CODEC:  return ts.rf_codec_gain;
    case ST_R_TX_MUTE:   return ts.txrx_switch_audio_muting_timing;
    case ST_R_ALC_REL:   return (int32_t)ts.alc_decay_var;
    case ST_R_ALC_GAIN:  return (int32_t)ts.alc_tx_postfilt_gain_var;
    case ST_R_XVTR_MULT: return (int32_t)(ts.xverter_mode & 0xfu);
    case ST_R_IQ_AUTO:   return ts.iq_auto_correction;
    case ST_R_RXIQ0 ... ST_R_RXIQ3: case ST_R_TXIQ0 ... ST_R_TXIQ19: return *iq_row(row);
    /* menu-out-fix-2: the fields UHSDR's menu set that the image still reads */
    case ST_R_SCOPE_FILT: return (int32_t)ts.spectrum_filter;
    case ST_R_SCOPE_AGC: return (int32_t)ts.spectrum_agc_rate;
    case ST_R_WF_CONTRAST: return (int32_t)ts.waterfall.contrast;
    case ST_R_WF_STEP: return (int32_t)ts.waterfall.vert_step_size;
    case ST_R_AGC_HANG: return (int32_t)agc_wdsp_conf.hang_enable;
    case ST_R_AGC_SLOPE: return (int32_t)agc_wdsp_conf.slope;
    case ST_R_AGC_DEC0: return (int32_t)agc_wdsp_conf.tau_decay[0];
    case ST_R_AGC_DEC1: return (int32_t)agc_wdsp_conf.tau_decay[1];
    case ST_R_AGC_DEC2: return (int32_t)agc_wdsp_conf.tau_decay[2];
    case ST_R_AGC_DEC3: return (int32_t)agc_wdsp_conf.tau_decay[3];
    case ST_R_AGC_DEC4: return (int32_t)agc_wdsp_conf.tau_decay[4];
    case ST_R_AGC_HANG_DEC: return (int32_t)agc_wdsp_conf.tau_hang_decay;
    case ST_R_NOTCH_MU: return (int32_t)ts.dsp.notch_mu;
    case ST_R_SAM_RANGE: return (int32_t)ads.pll_fmax_int;
    case ST_R_SAM_ZETA: return (int32_t)ads.zeta_int;
    case ST_R_SAM_BW: return (int32_t)ads.omegaN_int;
    case ST_R_SAM_FADE: return (int32_t)ads.fade_leveler;
    case ST_R_LSB_USB: return (int32_t)ts.lsb_usb_auto_select;
    case ST_R_CW_BLOCK: return (int32_t)cw_decoder_config.blocksize;
    case ST_R_RTC_CAL: return (int32_t)ts.rtc_calib;
    case ST_R_CAT_XLAT: return (int32_t)ts.xlat;
#ifdef PMR171_CAT
    case ST_R_SAT_TRACK: return Pmr171Sat_On();
#endif
    case ST_R_SAT_LIST:  return sat_row;
    case ST_R_CW_SPEED:      return ts.cw_keyer_speed;
    case ST_R_CW_KEYER_MODE: return ts.cw_keyer_mode;
    case ST_R_CW_WEIGHT:     return ts.cw_keyer_weight;
    case ST_R_CW_PITCH:      return (int32_t)ts.cw_sidetone_freq;
    case ST_R_CW_ST_GAIN:    return ts.cw_sidetone_gain;
    case ST_R_CW_PADDLE_REV: return ts.cw_paddle_reverse;
    case ST_R_CW_DELAY:      return ts.cw_rx_delay;
    case ST_R_CW_DECODER:    return ts.cw_decoder_enable;
    case ST_R_CW_THRESH:     return (int32_t)cw_decoder_config.thresh;
    case ST_R_FM_SQL:        return ts.fm_sql_threshold;
    case ST_R_FM_DEV:        return RadioManagement_FmDevIs5khz() ? 1 : 0;
    case ST_R_FM_TONE_TX:    return (int32_t)ts.fm_subaudible_tone_gen_select;
    case ST_R_FM_TONE_RX:    return (int32_t)ts.fm_subaudible_tone_det_select;
    case ST_R_FM_BURST:      return ts.fm_tone_burst_mode;
    case ST_R_CW_PRACTICE:   return pmr171_cw_practice;   /* settings-move-8 */
#ifdef USE_FREEDV
    case ST_R_FDV_MODE:      return Pmr171Fdv_PanelGet(PMR171_FDV_SUB);
    case ST_R_FDV_SQL:       return Pmr171Fdv_PanelGet(PMR171_FDV_SQL);
    case ST_R_FDV_LVL:       return Pmr171Fdv_PanelGet(PMR171_FDV_LVL);
#endif
    case ST_R_FT8:           return pmr171_ft8_mode;
    case ST_R_FT8_WD:        return pmr171_ft8_wd;
    case ST_R_OLIVIA_PAIR:   return pmr171_olivia_pair;
    case ST_R_OLIVIA_CENTRE: return pmr171_olivia_centre;
    case ST_R_DECODER:       return pmr171_decoder;
    case ST_R_WEFAX_LPM:     return pmr171_wefax_lpm;
    case ST_R_WEFAX_IOC:     return pmr171_wefax_ioc;
    case ST_R_SCAN_RANGE:  return pmr171_scan_range;
    case ST_R_SCAN_FROM:   return pmr171_scan_from;
    case ST_R_SCAN_TO:     return pmr171_scan_to;
    case ST_R_SCAN_ON_SIG: return pmr171_scan_on_sig;
    case ST_R_SCAN_WAIT:   return pmr171_scan_wait;
    case ST_R_SCAN_TIME:   return pmr171_scan_time;
    case ST_R_SCAN_LEVEL:  return pmr171_scan_slevel;
    case ST_R_SCAN_PRIO:   return pmr171_scan_prio;
    default:             return 0;
    }
}

/* menu-out-fix: the IQ rows' fields, as UHSDR's menu and the store (ui_configuration.c) name them:
 * RX 80m and 10m, gain then phase; TX 80m, 20m, 15m, 10m, 10m up, each gain and phase with translation on, then off (CW) */
static volatile int32_t *iq_row(unsigned row)
{
    static const uint8_t band[5] = { IQ_80M, IQ_20M, IQ_15M, IQ_10M, IQ_10M_UP };
    if (row <= ST_R_RXIQ3)
    {
        const unsigned i = row - ST_R_RXIQ0;
        iq_adjust_balance_t *b = &iq_adjust[i < 2u ? IQ_80M : IQ_10M].adj.rx;
        return (i & 1u) ? &b->phase : &b->gain;
    }
    const unsigned i = row - ST_R_TXIQ0;
    iq_adjust_balance_t *b = &iq_adjust[band[i / 4u]].adj.tx[(i & 2u) ? IQ_TRANS_OFF : IQ_TRANS_ON];
    return (i & 1u) ? &b->phase : &b->gain;
}

static int row_set(void *ctx, unsigned row, int32_t v)
{
    (void)ctx;
    if (row >= ST_ROWS)
        return 1;
    v = st_clamp(row, v);
    refused = NULL;
    if (row == ST_R_ACL_COUNT || row == ST_R_ACL_DELAY)   /* acall: no TX check; the mode row is a TX row as below */
    {
        Pmr171Acall_Set(row - ST_R_ACL_MODE, v);
        return 0;
    }
    if (Pmr171Acall_RowOn(row) >= 0)   /* apps-join: a slot's on, no TX check (what it sends goes through every TX check) */
    {
        Pmr171Acall_Set(3u + (unsigned)Pmr171Acall_RowOn(row), v);
        return 0;
    }
    if (ts.txrx_mode == TRX_MODE_TX || ts.ptt_req)   /* on or asked for */
    {   /* VOX and its level: only arming it is refused, never off or down */
        const int arms = row == ST_R_VOX ? v && !pmr171_vox_en
                       : row == ST_R_BEACON_ON ? v && !Pmr171CwBeacon_Running()   /* menu-out-fix: stopping the beacon never refused */
                       : row == ST_R_VOX_LEVEL ? pmr171_vox_en && !pmr171_vox_threshold && v
                       : (st_table[row].flags & ST_F_TX) != 0;
        if (arms) { refused = busy; return 1; }
    }
    if (row == ST_R_CRYPT_SLOT || (row >= ST_R_HOP_ON && row <= ST_R_HOP_HOLD))
    {   /* settings-g7-10: as UHSDR's cases, a change alone reloads the key slots (the slot) and restarts the hop; a refused hop stays off and says why */
        const int32_t was = row_get(NULL, row);
        switch (row)
        {
        case ST_R_CRYPT_SLOT: pmr171_crypt_slot = (uint8_t)v; break;
        case ST_R_HOP_ON:     pmr171_hop_on = (uint8_t)v; break;
        case ST_R_HOP_SET:    pmr171_hop_set = (uint8_t)v; break;
        case ST_R_HOP_START:  pmr171_hop_start = (uint32_t)v * 1000u; break;
        case ST_R_HOP_END:    pmr171_hop_end = (uint32_t)v * 1000u; break;
        case ST_R_HOP_STEP:   pmr171_hop_step = (uint16_t)v; break;
        case ST_R_HOP_FIRST:  pmr171_hop_mem_first = (uint16_t)v; break;
        case ST_R_HOP_LAST:   pmr171_hop_mem_last = (uint16_t)v; break;
        case ST_R_HOP_RATE:   pmr171_hop_rate = (uint8_t)st_hop_rate(v, 0); break;   /* a rate the glue lacks: the one below */
        case ST_R_HOP_PATTERN: pmr171_hop_pattern = (uint8_t)v; break;
        case ST_R_HOP_TIME:   pmr171_hop_time = (uint8_t)v; break;
        default:              pmr171_hop_hold = (uint16_t)v; break;
        }
        if (row_get(NULL, row) != was)
        {
            if (row == ST_R_CRYPT_SLOT)
                Pmr171Crypt_KeysChanged();
            Pmr171Hop_Changed();
            if (row == ST_R_HOP_ON && v && !pmr171_hop_on) { refused = Pmr171Hop_Note(); return 1; }
        }
        return 0;
    }
    switch (row)
    {
    case ST_R_BRIGHT:    ts.lcd_backlight_brightness = (uint8_t)v; break;
    case ST_R_SLEEP:
        ts.lcd_backlight_blanking = v ? (uint8_t)(LCD_BLANKING_ENABLE | ((uint8_t)v & LCD_BLANKING_TIMEMASK))
                                      : (uint8_t)(ts.lcd_backlight_blanking & ~LCD_BLANKING_ENABLE);
        UiDriver_LcdBlankingStartTimer();
        break;
    case ST_R_KEYLABELS: pmr171_key_labels = (uint8_t)v; break;
    case ST_R_LAYOUT:    Pmr171MainView_SetDisplay((uint8_t)v); break;
    case ST_R_BEEP:      /* the beep flag follows the volume, as UHSDR's menu sets it */
        ts.beep_loudness = (uint8_t)v;
        if (v) ts.flags2 |= FLAGS2_KEY_BEEP_ENABLE; else ts.flags2 &= ~FLAGS2_KEY_BEEP_ENABLE;
        break;
    case ST_R_STEP:      Pmr171UiKeys_SetStep((unsigned)v); break;
    /* group 4, as UHSDR's menu set them (settings-move-3) */
    case ST_R_AGC:       agc_wdsp_conf.mode = (uint8_t)v; agc_wdsp_conf.switch_mode = 1; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_THRESH: agc_wdsp_conf.thresh = v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_NB:        ts.dsp.nb_setting = (uint8_t)v; break;          /* read each block */
    case ST_R_NB_TIME:   pmr171_nb_tc_ms = (uint16_t)v; break;           /* read each frame */
    case ST_R_NR:        /* the spectral NR's alpha, only with NR on, as the menu */
        ts.dsp.nr_strength = (uint8_t)v;
        if (ts.dsp.active & DSP_NR_ENABLE) nr_params.alpha = 0.799 + ((float32_t)ts.dsp.nr_strength / 1000.0);
        break;
    case ST_R_NR_TYPE:   pmr171_nr_type = (uint8_t)v; break;             /* read each block */
    case ST_R_LMS_GAIN:  leakyLMS.two_mu_int = (uint32_t)v; break;       /* read each block */
    case ST_R_NOTCH_W:   pmr171_notch_bw_hz = (uint16_t)v; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;
    /* settings-move-4: the Custom path's edges designed again for the mode's filter, as UHSDR's menu */
    case ST_R_EDGE_SSB_LO: case ST_R_EDGE_SSB_HI: case ST_R_EDGE_CW_LO: case ST_R_EDGE_CW_HI:
        pmr171_rx_edge[row - ST_R_EDGE_SSB_LO] = (uint16_t)v;
        Pmr171Afx_SetEdges(AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode) == FILTER_MODE_CW);
        break;
    case ST_R_BAND_PULL: pmr171_band_pull = (uint8_t)v; break;   /* read at a band change or recall */
    case ST_R_OOB_KEEP:  /* UHSDR's flag, read when the settings are saved and loaded */
        if (v) ts.flags2 |= FLAGS2_FREQ_MEM_LIMIT_RELAX; else ts.flags2 &= ~FLAGS2_FREQ_MEM_LIMIT_RELAX;
        break;
    case ST_R_RX_MODEL:  pmr171_rfpath_model = v > 7 ? PMR171_RFPATH_MODEL_UNSET : (uint8_t)v; break;   /* a TX row */
    case ST_R_CW_SPEED: case ST_R_CW_WEIGHT:   /* as UHSDR's menu: the keyer's timing again, in CW */
        if (row == ST_R_CW_SPEED) ts.cw_keyer_speed = (uint8_t)v; else ts.cw_keyer_weight = (uint8_t)v;
        if (ts.dmod_mode == DEMOD_CW) { CwGen_SetSpeed(); UiDriver_RefreshEncoderDisplay(); }
        break;
    case ST_R_CW_KEYER_MODE: ts.cw_keyer_mode = (uint8_t)v; break;       /* read by the keyer */
    case ST_R_CW_PITCH:      /* a TX row; as UHSDR's menu: the sidetone, the LO's offset and the decoder's filter, in CW */
        ts.cw_sidetone_freq = (uint32_t)v;
        if (ts.dmod_mode == DEMOD_CW) {
            float32_t freq[2] = { (float32_t)ts.cw_sidetone_freq, 0.0f };
            softdds_configRunIQ(freq, ts.samp_rate, 0);
            UiDriver_FrequencyUpdateLOandDisplay(false);
            CwDecode_Filter_Set();
        }
        break;
    case ST_R_CW_ST_GAIN:    ts.cw_sidetone_gain = (uint8_t)v; if (ts.dmod_mode == DEMOD_CW) UiDriver_RefreshEncoderDisplay(); break;
    case ST_R_CW_PADDLE_REV: ts.cw_paddle_reverse = (uint8_t)v; break;   /* read by the keyer */
    case ST_R_CW_DELAY:      ts.cw_rx_delay = (uint8_t)v; break;         /* a TX row; read at each element's end */
    /* menu-out-fix: each as UHSDR's menu item did */
    case ST_R_FM_ON:
        if (v && !pmr171_fm_open) { if (Pmr171Fm_Open() != PMR171_FM_OK) return 1; }
        else if (!v && pmr171_fm_open) Pmr171Fm_Close();
        break;
    case ST_R_FM_FREQ:   Pmr171Fm_SetFreq((uint16_t)v); break;
    case ST_R_FM_VOL:    Pmr171Fm_SetVol((uint8_t)v); break;
    case ST_R_MIC_TYPE:  ts.tx_mic_boost = v ? MIC_BOOST_DYNAMIC : 0; break;   /* a TX row */
    case ST_R_CW_OFFSET: /* a TX row: the dial part alone, the sideband kept */
    {
        const cw_mode_map_entry_t *cur = RadioManagement_CWConfigValueToModeEntry(ts.cw_offset_mode);
        cw_mode_map_entry_t nm;
        nm.sideband_mode = cur->sideband_mode;
        nm.dial_mode = (uint8_t)v;
        ts.cw_offset_mode = RadioManagement_CWModeEntryToConfigValue(&nm);
        ts.cw_lsb = RadioManagement_CalculateCWSidebandMode();
        UiDriver_FrequencyUpdateLOandDisplay(true);
        UiDriver_DisplayDemodMode();   /* the mode label, as UHSDR's menu did (ui_menu.c:1626-1647) */
        break;
    }
    case ST_R_BEACON_ON:   /* a TX row: starting it keys up; why it can't, on the page */
        if (v && !Pmr171CwBeacon_Running()) { const char *why = Pmr171CwBeacon_Start(); if (why) { refused = why; return 1; } }
        else if (!v) Pmr171CwBeacon_Stop();
        break;
    case ST_R_BEACON_MODE: pmr171_cw_beacon_mode = (uint8_t)v; break;
    case ST_R_BEACON_DOT:  pmr171_cw_beacon_dot = (uint8_t)v; break;
    case ST_R_KOCH_ON:
        if (v && !Pmr171Koch_Running()) { const char *why = Pmr171Koch_Start(); if (why) { refused = why; return 1; } }
        else if (!v) Pmr171Koch_Stop();
        break;
    case ST_R_KOCH_LESSON: pmr171_koch_lesson = (uint8_t)v; break;   /* the next start reads them */
    case ST_R_KOCH_WPM:    pmr171_koch_wpm = (uint8_t)v; break;
    case ST_R_KOCH_EFF:    pmr171_koch_eff = (uint8_t)v; break;
    case ST_R_FREQ_CAL:  /* a TX row: the LO's ppm, and a retune */
        ts.freq_cal = v;
        osc->setPPM(((float32_t)ts.freq_cal) / 10.0f);
        df.temp_factor_changed = true;
        break;
    case ST_R_DBM_CAL:   ts.dbm_constant = v; break;
    case ST_R_VOLT_CAL:  ts.voltmeter_calibrate = (uint32_t)v; break;
    case ST_R_IQ_MODE:   /* a TX row; off is not offered in AM, SAM and FM */
        if (v == FREQ_IQ_CONV_MODE_OFF && (ts.dmod_mode == DEMOD_AM || ts.dmod_mode == DEMOD_SAM || ts.dmod_mode == DEMOD_FM)) v = FREQ_IQ_CONV_P6KHZ;
        ts.iq_freq_mode = v;
        UiDriver_FrequencyUpdateLOandDisplay(true);
        break;
    case ST_R_RX_CODEC:  ts.rf_codec_gain = (uint8_t)v; break;
    case ST_R_TX_MUTE:   ts.txrx_switch_audio_muting_timing = (uint8_t)v; break;
    case ST_R_ALC_REL:   /* a TX row; as the menu, set only at the custom compressor level */
        if (ts.tx_comp_level != TX_AUDIO_COMPRESSION_MAX) return 1;
        ts.alc_decay_var = (uint32_t)v;
        AudioManagement_CalcALCDecay();
        if (ts.tx_comp_level == TX_AUDIO_COMPRESSION_SV) ts.alc_decay = ts.alc_decay_var;
        break;
    case ST_R_ALC_GAIN:
        if (ts.tx_comp_level != TX_AUDIO_COMPRESSION_MAX) return 1;
        ts.alc_tx_postfilt_gain_var = (uint32_t)v;
        if (ts.tx_comp_level == TX_AUDIO_COMPRESSION_SV) ts.alc_tx_postfilt_gain = ts.alc_tx_postfilt_gain_var;
        break;
    case ST_R_XVTR_MULT: ts.xverter_mode = (ts.xverter_mode & 0xfffffff0u) | (uint32_t)v; UiDriver_FrequencyUpdateLOandDisplay(true); break;
    case ST_R_IQ_AUTO:   ts.iq_auto_correction = (uint8_t)v; break;
    case ST_R_RXIQ0 ... ST_R_RXIQ3: case ST_R_TXIQ0 ... ST_R_TXIQ19:   /* TX ones are TX rows */
        *iq_row(row) = v;
        AudioManagement_CalcIqPhaseGainAdjust(ts.tune_freq);
        break;
    /* menu-out-fix-2: each with the call UHSDR's menu item made */
    case ST_R_SCOPE_FILT: ts.spectrum_filter = (__typeof__(ts.spectrum_filter))v; break;
    case ST_R_SCOPE_AGC: ts.spectrum_agc_rate = (__typeof__(ts.spectrum_agc_rate))v; sd.agc_rate = (float32_t)ts.spectrum_agc_rate / SPECTRUM_AGC_SCALING; break;
    case ST_R_WF_CONTRAST: ts.waterfall.contrast = (__typeof__(ts.waterfall.contrast))v; sd.wfall_contrast = (float)ts.waterfall.contrast / 100.0f; break;
    case ST_R_WF_STEP: ts.waterfall.vert_step_size = (__typeof__(ts.waterfall.vert_step_size))v; break;
    case ST_R_AGC_HANG: agc_wdsp_conf.hang_enable = (__typeof__(agc_wdsp_conf.hang_enable))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_SLOPE: agc_wdsp_conf.slope = (__typeof__(agc_wdsp_conf.slope))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_DEC0: agc_wdsp_conf.tau_decay[0] = (__typeof__(agc_wdsp_conf.tau_decay[0]))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_DEC1: agc_wdsp_conf.tau_decay[1] = (__typeof__(agc_wdsp_conf.tau_decay[1]))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_DEC2: agc_wdsp_conf.tau_decay[2] = (__typeof__(agc_wdsp_conf.tau_decay[2]))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_DEC3: agc_wdsp_conf.tau_decay[3] = (__typeof__(agc_wdsp_conf.tau_decay[3]))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_DEC4: agc_wdsp_conf.tau_decay[4] = (__typeof__(agc_wdsp_conf.tau_decay[4]))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_AGC_HANG_DEC: agc_wdsp_conf.tau_hang_decay = (__typeof__(agc_wdsp_conf.tau_hang_decay))v; AudioDriver_AgcWdsp_Set(); break;
    case ST_R_NOTCH_MU: ts.dsp.notch_mu = (__typeof__(ts.dsp.notch_mu))v; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;
    case ST_R_SAM_RANGE: ads.pll_fmax_int = (__typeof__(ads.pll_fmax_int))v; AudioDriver_SetSamPllParameters(); break;
    case ST_R_SAM_ZETA: ads.zeta_int = (__typeof__(ads.zeta_int))v; AudioDriver_SetSamPllParameters(); break;
    case ST_R_SAM_BW: ads.omegaN_int = (__typeof__(ads.omegaN_int))v; AudioDriver_SetSamPllParameters(); break;
    case ST_R_SAM_FADE: ads.fade_leveler = (__typeof__(ads.fade_leveler))v; break;
    case ST_R_LSB_USB: ts.lsb_usb_auto_select = (__typeof__(ts.lsb_usb_auto_select))v; break;
    case ST_R_CW_BLOCK: cw_decoder_config.blocksize = (__typeof__(cw_decoder_config.blocksize))v; CwDecode_Filter_Set(); break;
    case ST_R_RTC_CAL: ts.rtc_calib = (__typeof__(ts.rtc_calib))v; if (ts.rtc_present) Rtc_SetPpm(ts.rtc_calib); break;
    case ST_R_CAT_XLAT: ts.xlat = (__typeof__(ts.xlat))v; break;
    /* settings-move-6: the CW decoder and FM, each as UHSDR's menu did */
    case ST_R_CW_DECODER:    /* the mode's display again in CW; the decoder's red LED off */
        ts.cw_decoder_enable = (uint8_t)v;
        if (ts.dmod_mode == DEMOD_CW) UiDriver_UpdateDemodSpecificDisplayAfterParamChange();
        Board_RedLed(LED_STATE_OFF);
        break;
    case ST_R_CW_THRESH:     cw_decoder_config.thresh = (uint32_t)v; break;   /* settings-move-7: as UHSDR's menu, the value alone; read each block */
    case ST_R_FM_SQL:        ts.fm_sql_threshold = (uint8_t)v; break;    /* read each block, as the FM panel's Squelch */
    case ST_R_FM_DEV:        RadioManagement_FmDevSet5khz(v != 0); break;   /* a TX row */
    case ST_R_FM_TONE_TX:    /* a TX row */
        ts.fm_subaudible_tone_gen_select = (uint32_t)v;
        AudioManagement_CalcSubaudibleGenFreq(fm_subaudible_tone_table[v]);
        break;
    case ST_R_FM_TONE_RX:
        ts.fm_subaudible_tone_det_select = (uint32_t)v;
        AudioManagement_CalcSubaudibleDetFreq(fm_subaudible_tone_table[v]);
        break;
    case ST_R_FM_BURST:      /* a TX row: any burst under way stopped, the mode loaded */
        ts.fm_tone_burst_mode = (uint8_t)v;
        ads.fm_conf.tone_burst_active = 0;
        AudioManagement_LoadToneBurstMode();
        break;
    /* settings-move-8: CW practice stored only; FreeDV through its panel's setter, as UHSDR's menu and the panel set it */
    case ST_R_CW_PRACTICE:   pmr171_cw_practice = (uint8_t)v; break;
#ifdef USE_FREEDV
    case ST_R_FDV_MODE:      /* a TX row; FreeDV_SetMode, as the menu's FreeDV mode; one this build lacks stays as it was */
        Pmr171Fdv_PanelSet(PMR171_FDV_SUB, v);
        if (Pmr171Fdv_PanelGet(PMR171_FDV_SUB) != v) { refused = no_build; return 1; }
        break;
    case ST_R_FDV_SQL:       Pmr171Fdv_PanelSet(PMR171_FDV_SQL, v); break;   /* FreeDV_Squelch_Update, the level kept */
    case ST_R_FDV_LVL:       Pmr171Fdv_PanelSet(PMR171_FDV_LVL, v); break;
#endif
    /* settings-move-7: as UHSDR's menu set them, the value alone; each runner reads it in the main loop */
    case ST_R_FT8:           pmr171_ft8_mode = (uint8_t)v; break;
    case ST_R_FT8_WD:        pmr171_ft8_wd = (uint8_t)v; break;          /* a TX row */
    case ST_R_OLIVIA_PAIR:   pmr171_olivia_pair = (uint8_t)v; break;     /* a TX row */
    case ST_R_OLIVIA_CENTRE: pmr171_olivia_centre = (uint16_t)v; break;  /* a TX row */
    case ST_R_DECODER:       pmr171_decoder = (uint8_t)v; break;
    case ST_R_WEFAX_LPM:     pmr171_wefax_lpm = (uint8_t)v; break;
    case ST_R_WEFAX_IOC:     pmr171_wefax_ioc = (uint8_t)v; break;
    case ST_R_LINKED:    pmr171_linked_view = (uint8_t)v; break;
    case ST_R_APPS:      ua_apps_order = (uint8_t)v; break;
    /* as UHSDR's menu set them: the value alone; the lights glue, the dBm readout and the spectrum read it */
    case ST_R_KEYLED:    pmr171_key_led = (uint8_t)v; break;
    case ST_R_LEDLVL:    pmr171_led_level = (uint8_t)v; break;
    case ST_R_DBM:       ts.display_dbm = (uint8_t)v; break;
    case ST_R_SPEC_SPEED:  ts.scope_speed = (uint8_t)v; break;
    case ST_R_WF_SPEED:    ts.waterfall.speed = (uint8_t)v; break;
    case ST_R_WF_COLOURS:  ts.waterfall.color_scheme = (uint8_t)v; break;
    case ST_R_BEEP_HZ:   /* as UHSDR's menu: the new tone made, and a beep to hear it */
        ts.beep_frequency = (uint32_t)v;
        AudioManagement_KeyBeepPrepare();
        AudioManagement_KeyBeep();
        break;
    case ST_R_VOL_MAX:   /* as UHSDR's menu: the volume brought down to the new limit */
        ts.rx_gain[RX_AUDIO_SPKR].max = (uint8_t)v;
        if (ts.rx_gain[RX_AUDIO_SPKR].value > ts.rx_gain[RX_AUDIO_SPKR].max)
        {
            ts.rx_gain[RX_AUDIO_SPKR].value = ts.rx_gain[RX_AUDIO_SPKR].max;
            UiDriver_RefreshEncoderDisplay();
        }
        break;
    case ST_R_HVOL:      pmr171_hvol = (uint8_t)v; Codec_VolumeLineOut(ts.txrx_mode); break;   /* dead-settings: register 3 now */
    case ST_R_LINEOUT:   ts.lineout_gain = (uint8_t)v; Codec_VolumeLineOut(ts.txrx_mode); break;
    case ST_R_BASS: case ST_R_TREBLE: case ST_R_EQ500: case ST_R_EQ1K: case ST_R_EQ2K:
        if (row == ST_R_BASS) ts.dsp.bass_gain = v; else if (row == ST_R_TREBLE) ts.dsp.treble_gain = v;
        else pmr171_eq_rx[row - ST_R_EQ500] = (int16_t)v;
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);   /* the EQ's coefficients again, as UHSDR's menu */
        break;
#if defined(PMR171_CAT)
    case ST_R_BT_VOL:    pmr171_bt_vol = (uint8_t)v; break;   /* the Bluetooth glue sends a change to the module */
    case ST_R_BT_MIC:    pmr171_bt_mic = (uint8_t)v; break;
    case ST_R_BT_MUSIC:  pmr171_bt_music_vol = (uint8_t)v; break;
#endif
    case ST_R_SWR:       ts.vswr_protection_threshold = (uint8_t)v; break;   /* 2-10, as UHSDR's menu sets it: never off */
    /* group 3, as UHSDR's menu set them (settings-move-2) */
    case ST_R_TOT:       pmr171_tot_timer = (uint8_t)v; break;   /* 40-60 s, 61 off; the TX protection reads it */
    case ST_R_WATT_ON:   pmr171_watt_on = (uint8_t)v; break;     /* power-limit: the TX protection reads these */
    case ST_R_WATT_HF:   pmr171_watt_w[0] = (uint8_t)v; break;   /* 1-50 W */
    case ST_R_WATT_VU:   pmr171_watt_w[1] = (uint8_t)v; break;
    case ST_R_TUNE_PWR:  ts.tune_power_level = (uint8_t)v; break;   /* a PA_LEVEL_*, or keep current */
    case ST_R_MIC_SRC:
        ts.tx_audio_source = (uint8_t)v;
        if (ts.dmod_mode != DEMOD_CW) UiDriver_RefreshEncoderDisplay();
        break;
    case ST_R_MIC_GAIN:  /* the menu applied it only with the mic selected */
        ts.tx_gain[TX_AUDIO_MIC] = (uint8_t)v;
        if (ts.tx_audio_source == TX_AUDIO_MIC)
        {
            Codec_SwitchMicTxRxMode(ts.txrx_mode);
            if (ts.dmod_mode != DEMOD_CW) UiDriver_RefreshEncoderDisplay();
        }
        break;
    case ST_R_LINE_GAIN: /* as UHSDR's case, the TX gain of the source picked but the mic, and only it; with the mic,
                          * line left (the stored line in gain), which UHSDR showed but left. A TX row, so never during TX */
        ts.tx_gain[ts.tx_audio_source == TX_AUDIO_MIC ? TX_AUDIO_LINEIN_L : ts.tx_audio_source] = (uint8_t)v;
        if (ts.dmod_mode != DEMOD_CW) UiDriver_RefreshEncoderDisplay();
        break;
    case ST_R_TX_COMP: case ST_R_TX_BASS: case ST_R_TX_TREBLE: case ST_R_TX_EQ500: case ST_R_TX_EQ1K: case ST_R_TX_EQ2K:
        if (row == ST_R_TX_COMP) pmr171_tx_comp = (uint8_t)v;
        else if (row == ST_R_TX_BASS) ts.dsp.tx_bass_gain = v;
        else if (row == ST_R_TX_TREBLE) ts.dsp.tx_treble_gain = v;
        else pmr171_eq_tx[row - ST_R_TX_EQ500] = (int16_t)v;
        AudioDriver_SetProcessingChain(ts.dmod_mode, false);   /* the EQ's coefficients, then TxProcessor_Set: our level */
        AudioManagement_CalcTxCompLevel();                     /* UHSDR's compressor held at 0, or back; the ALC as a limiter */
        break;
    case ST_R_VOX:       pmr171_vox_en = (uint8_t)v; break;   /* the VOX glue clears its lock on off, then on */
    case ST_R_VOX_LEVEL: pmr171_vox_threshold = (uint8_t)v; break;
    case ST_R_TXLOCK:    /* the value the TX policy reads; it opens no path to TX */
        if (v) ts.tx_disable |= TX_DISABLE_ALWAYS; else ts.tx_disable &= ~TX_DISABLE_ALWAYS;
        break;
    case ST_R_CWKEYER:     break;   /* one choice: the knob opens the panel */
    case ST_R_FWUPDATE:    break;   /* one choice: the knob asks for the confirm */
    case ST_R_SCAN_RANGE:  pmr171_scan_range = (uint8_t)v; break;
    case ST_R_SCAN_FROM:   pmr171_scan_from = (uint16_t)v; break;
    case ST_R_SCAN_TO:     pmr171_scan_to = (uint16_t)v; break;
    case ST_R_SCAN_ON_SIG: pmr171_scan_on_sig = (uint8_t)v; break;
    case ST_R_SCAN_WAIT:   pmr171_scan_wait = (uint8_t)v; break;
    case ST_R_SCAN_TIME:   pmr171_scan_time = (uint8_t)v; break;
    case ST_R_SCAN_LEVEL:  pmr171_scan_slevel = (uint8_t)v; break;
    case ST_R_SCAN_PRIO:   pmr171_scan_prio = (uint16_t)v; break;
    case ST_R_TXRANGE:
        if (Pmr171TxPolicy_SetTxRange((uint8_t)v) != TXP_OK) { refused = bad_range; return 1; }
        break;
    case ST_R_REGION:
        if (Pmr171TxPolicy_SetRegion((uint8_t)v) != TXP_OK) { refused = bad_region; return 1; }
        break;
    case ST_R_CLOCK:     /* GPS's clock setting follows: on only for "from GPS" */
        pmr171_clock_src = (uint8_t)v;
        pmr171_gps_clock = v == 0 ? 1 : 0;
        break;
    case ST_R_TZ:        pmr171_tz = v; break;
    case ST_R_DST:       pmr171_dst = (uint8_t)(v != 0); break;
    case ST_R_SECS:      pmr171_clock_secs = (uint8_t)(v != 0); break;
    case ST_R_TIME_H: case ST_R_TIME_M: case ST_R_TIME_S:   /* settings-time: UHSDR's RTC Hour, Min, Seconds: the RTC set on a change alone */
    {
        RTC_TimeTypeDef t;
        Rtc_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
        t.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
        t.StoreOperation = RTC_STOREOPERATION_SET;
        uint8_t *f = row == ST_R_TIME_H ? &t.Hours : row == ST_R_TIME_M ? &t.Minutes : &t.Seconds;
        if (*f != (uint8_t)v)
        {
            *f = (uint8_t)v;
            HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN);
        }
        break;
    }
    /* settings-g7-10, group 7: UHSDR's menu set the value alone; the GPS and APRS glue read each where it is used */
    case ST_R_GPS:       pmr171_gps_en = (uint8_t)v; break;
    case ST_R_GPS_CLOCK: pmr171_gps_clock = (uint8_t)v; break;
    case ST_R_GPS_GRID:  pmr171_gps_grid = (uint8_t)v; break;
    case ST_R_APRS_INT:  pmr171_aprs_int = (uint8_t)v; break;
    case ST_R_APRS_SSID: pmr171_aprs_ssid = (uint8_t)v; break;
    case ST_R_APRS_PATH: pmr171_aprs_path = (uint8_t)v; break;
    case ST_R_APRS_SYM:  pmr171_aprs_sym = (uint8_t)v; break;
    case ST_R_KISS:      pmr171_kiss_tnc = (uint8_t)v; break;
    case ST_R_USB_CONTROL: pmr171_usb_control = (uint8_t)v; break;   /* the oproto glue hands it to the USB port's opctl each pass */
    case ST_R_MODE:      /* usb-control: the Mode key's choice, its decoder on with it; refused sending or tuning */
        if ((unsigned)v >= UK_MODES || !Pmr171ModeKey_Set((unsigned)v)) { refused = "The mode can't change now"; return 1; }
        break;
    /* settings-g7-10, group 10: crypt on, receive and the ids the value alone, as UHSDR's cases; the slot and the hop rows below */
    case ST_R_CRYPT:     pmr171_crypt_on = (uint8_t)v; break;
    case ST_R_CRYPT_RX:  pmr171_crypt_rx = (uint8_t)v; break;
    case ST_R_OWN_ID:    pmr171_crypt_own = (uint8_t)v; break;
    case ST_R_TARGET_ID: pmr171_crypt_target = (uint8_t)v; break;   /* the clock shown only: the RTC, GPS, FT8 and logs keep UTC */
    case ST_R_METER:     pmr171_meter = (uint8_t)v; break;          /* the main view draws it when shown again */
    /* settings-g89, group 8: UHSDR's menu set the value alone; each is read where it is used */
    case ST_R_USB_SDR:   pmr171_usb_sdr = (uint8_t)v; break;        /* audio_driver.c, each block */
    case ST_R_RS232:     pmr171_rs232 = (uint8_t)v; break;          /* the UART glue's tick opens or closes the port */
    case ST_R_PTT_RTS:   ts.enable_ptt_rts = v != 0; break;         /* cat_driver.c */
    /* settings-g89, group 9: the value alone, as UHSDR's menu; the tuner rows never start a tune (its tick reads them) */
    case ST_R_FAN_TEMP:  pmr171_fan_temp = (uint8_t)v; break;       /* the lights glue, each tick */
    case ST_R_FAN_AUTO:  pmr171_fan_auto = (uint8_t)v; break;
    case ST_R_TUNER_ON:  pmr171_tuner_on = (uint8_t)v; break;
    case ST_R_TUNER_AUTO: pmr171_tuner_auto = (uint8_t)v; break;
    case ST_R_TUNER_ACCEPT: pmr171_tuner_accept = (uint8_t)v; break;
    case ST_R_TUNER_TIME: pmr171_tuner_time = (uint8_t)v; break;
    case ST_R_TUNER_STEPS: pmr171_tuner_steps = (uint8_t)v; break;
    /* menu-out-fix-5: each bit field or half of a pair changes only its own bits */
    case ST_R_TXLINE_COL: ts.spectrum_centre_line_colour = (uint8_t)v; break;
    case ST_R_SM_ATTACK: sm.config.alphaSplit.AttackAlpha = (uint8_t)v; break;
    case ST_R_SM_DECAY:  sm.config.alphaSplit.DecayAlpha = (uint8_t)v; break;
    case ST_R_TX_METER:  ts.tx_meter_mode = (uint8_t)v; break;
    case ST_R_AM_ON:     ts.demod_mode_disable = (uint16_t)((ts.demod_mode_disable & ~DEMOD_AM_DISABLE) | (v ? 0 : DEMOD_AM_DISABLE)); break;
    case ST_R_CW_ON:     ts.demod_mode_disable = (uint16_t)((ts.demod_mode_disable & ~DEMOD_CW_DISABLE) | (v ? 0 : DEMOD_CW_DISABLE)); break;
    case ST_R_DIGI_ON:   ts.demod_mode_disable = (uint16_t)((ts.demod_mode_disable & ~DEMOD_DIGI_DISABLE) | (v ? 0 : DEMOD_DIGI_DISABLE)); break;
    case ST_R_CWD_NOISE: cw_decoder_config.flags = (uint16_t)((cw_decoder_config.flags & ~0x01u) | (v ? 0x01u : 0)); break;   /* bit 0 */
    case ST_R_CWD_SPIKE: cw_decoder_config.flags = (uint16_t)((cw_decoder_config.flags & ~0x06u) | (((uint32_t)v & 3u) << 1)); break;   /* bits 1-2 */
    case ST_R_CWD_3G:    cw_decoder_config.flags = (uint16_t)((cw_decoder_config.flags & ~0x08u) | (v ? 0x08u : 0)); break;   /* bit 3 */
    case ST_R_CWD_SNAP:  cw_decoder_config.flags = (uint16_t)((cw_decoder_config.flags & ~0x10u) | (v ? 0x10u : 0)); break;   /* bit 4 */
    case ST_R_CWD_LED:   cw_decoder_config.flags = (uint16_t)((cw_decoder_config.flags & ~0x20u) | (v ? 0x20u : 0)); break;   /* bit 5 */
    /* menu-out-fix-7: one bit each; a DISABLE bit is set when the row is off */
    case ST_R_TXUI_SW: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_TX_AUTOSWITCH_UI_DISABLE) | (!v ? FLAGS1_TX_AUTOSWITCH_UI_DISABLE : 0)); break;
    case ST_R_SSB_TXF: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_SSB_TX_FILTER_DISABLE) | (!v ? FLAGS1_SSB_TX_FILTER_DISABLE : 0)); break;
    case ST_R_AM_TXF: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_AM_TX_FILTER_DISABLE) | (!v ? FLAGS1_AM_TX_FILTER_DISABLE : 0)); break;
    case ST_R_MUTE_LO_TX: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_MUTE_LINEOUT_TX) | (v ? FLAGS1_MUTE_LINEOUT_TX : 0)); break;
    case ST_R_DYN_TUNE: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_DYN_TUNE_ENABLE) | (v ? FLAGS1_DYN_TUNE_ENABLE : 0)); break;
    case ST_R_DYN_SMOOTH: ts.expflags1 = (uint16_t)((ts.expflags1 & ~EXPFLAGS1_SMOOTH_DYNAMIC_TUNE) | (v ? EXPFLAGS1_SMOOTH_DYNAMIC_TUNE : 0)); break;
    case ST_R_FM_MODE_ON: ts.flags2 = (uint16_t)((ts.flags2 & ~FLAGS2_FM_MODE_ENABLE) | (v ? FLAGS2_FM_MODE_ENABLE : 0)); break;
    case ST_R_SAM_ON: ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_SAM_ENABLE) | (v ? FLAGS1_SAM_ENABLE : 0)); break;
    case ST_R_CAT_SANDBOX:
        ts.flags1 = (uint16_t)((ts.flags1 & ~FLAGS1_CAT_IN_SANDBOX) | (v ? FLAGS1_CAT_IN_SANDBOX : 0));
        if (!v) ts.cat_band_index = 255;   /* as UHSDR's menu did on turning it off */
        break;
    case ST_R_TX_FILTER: ts.tx_filter = (uint8_t)v; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;   /* TxProcessor_Set, as UHSDR's menu did */
    case ST_R_LOWV_ON:   /* LOW_POWER_CONFIG: its enable bit alone */
        if (v) ts.low_power_config |= LOW_POWER_ENABLE; else ts.low_power_config &= (uint8_t)~LOW_POWER_ENABLE;
        break;
    case ST_R_LOWV_AT:   /* its threshold bits alone */
        ts.low_power_config = (ts.low_power_config & ~LOW_POWER_THRESHOLD_MASK) | ((uint8_t)(v - LOW_POWER_THRESHOLD_OFFSET) & LOW_POWER_THRESHOLD_MASK);
        break;
    case ST_R_MODEL_ASK: pmr171_model_ask = (uint8_t)v; Pmr171Expander_ApplyAnswer(); break;   /* owner-asks: at once, not at the next start */
#ifdef PMR171_CAT
    case ST_R_SAT_TRACK: if ((uint8_t)v != Pmr171Sat_On()) Pmr171Sat_Menu((uint8_t)v); break;   /* UHSDR's SAT TRACK: on a change, off stops, on the last one again */
    case ST_R_SAT_LIST: { const uint8_t c = Pmr171Sat_Count(); sat_row = (uint8_t)(v < c ? v : c ? c - 1 : 0); break; }
#endif
    default:             return 1;
    }
    return 0;
}

/* settings-move-8: a text row's value and its set (the page's text entry and the link's SET_TEXT) */
void st_text_value(unsigned row, char *buf, size_t n)
{
    if (n)
        buf[0] = 0;
    if (row == ST_R_FT8_STATION)
        Pmr171Ft8_StationText(buf, n);
    else if (Pmr171Acall_RowText(row, buf, n))   /* apps-join: a slot's text */
        ;
    else if (row == ST_R_TUNER_STATE && n)   /* settings-g89: an info row's text */
        snprintf(buf, n, "%s", Pmr171Tuner_StatusText());
    else if (row >= ST_R_INFO_FW && row <= ST_R_INFO_LICENCE && n)   /* settings-g11: System Info's lines, UHSDR's texts */
    {
        static const uint8_t info[] ST_BANK2 = { INFO_FW_VERSION, INFO_PMR171_BASED, INFO_BUILD, INFO_BL_VERSION, INFO_CPU, INFO_FLASH,
            INFO_RFBOARD, INFO_RAM, INFO_EEPROM, INFO_CODEC, INFO_RTC, INFO_LICENCE };
        uint32_t clr;
        const char *t = UiMenu_GetSystemInfo(&clr, info[row - ST_R_INFO_FW]);
        snprintf(buf, n, "%s", t ? t : "");
    }
#ifdef PMR171_CAT
    else if (row == ST_R_GPS_FIX && n)
        Pmr171Gps_StatusText(buf, n);
#endif
}

/* settings-g11: the Satellite row's text, the set's next pass */
void st_row_text(unsigned row, int32_t v, char *buf, size_t n)
{
    if (n)
        buf[0] = 0;
#ifdef PMR171_CAT
    if (row == ST_R_SAT_LIST && n)
        Pmr171Sat_RowText((uint8_t)v, buf, (uint8_t)(n > 255 ? 255 : n));
#else
    (void)row; (void)v;
#endif
}

static int text_set(void *ctx, unsigned row, const char *t)
{
    (void)ctx;
    refused = NULL;
    const int acl = Pmr171Acall_RowSetText(row, t);   /* apps-join: a slot's text, no TX check (its send has them all) */
    if (acl >= 0)
    {
        if (acl) refused = bad_acl_text;
        return acl;
    }
    if (row != ST_R_FT8_STATION)
        return 1;
    if (ts.txrx_mode == TRX_MODE_TX || ts.ptt_req)   /* a TX row: refused while on or asked for */
    {
        refused = busy;
        return 1;
    }
    if (Pmr171Ft8_SetStation((const uint8_t *)t, (uint16_t)strlen(t)) != 0)   /* a new station stops what FT8 runs */
    {
        refused = bad_station;
        return 1;
    }
    return 0;
}

int32_t st_clock_src(void) { return pmr171_clock_src; }   /* settings-time: settings.c's weak one replaced; the Time rows shown by hand alone */
int32_t st_hop_step_khz(void) { return pmr171_hop_step ? pmr171_hop_step : 25; }   /* settings-g7-10: settings.c's weak one replaced */

static const ua_io_t io = { row_get, row_set, NULL, text_set };

/* SET's rows for the menu items (ui_menu.c): the same value and the same set as the SET page. */
int32_t Pmr171UiApps_RowGet(unsigned row) { return row_get(NULL, row); }
/* The link's set (SET_VALUE, SET_STEP on a table row): 0, 7 (ERROR busy: a TX row while TX is on or asked for)
 * or 3 (the TX policy refused it). The page's own message is left as it was. */
int Pmr171UiApps_RowSetLink(unsigned row, int32_t v)
{
    const char *keep = refused;
    const int r = row_set(NULL, row, v), tx = r && row < ST_ROWS && refused == busy;
    refused = keep;
    return r == 0 ? 0 : tx ? 7 : 3;
}
void Pmr171UiApps_RowSet(unsigned row, int32_t v) { (void)row_set(NULL, row, v); }
int Pmr171UiApps_TextSetLink(unsigned row, const char *t)
{
    const char *keep = refused;
    const int r = text_set(NULL, row, t), tx = r && refused == busy;
    refused = keep;
    return r == 0 ? 0 : tx ? 7 : 3;
}

/* ---- Settings (docs/settings-app.md §2): the group list, a group's page and its edits ---- */
#define SG_RH    24     /* a group: 8 rows from y 16 in the 17 px bold font */
#define SG_SHOWN 8u
#define SG_DESC  208    /* the picked group's line, above the key line at 224 */
#define SP_RH    20     /* a setting: 8 rows from y 16 in the 16 px font */
#define SP_SHOWN 8u
#define SET_HELP 176    /* the help: 3 lines of 16 px, the last cell ending at the key line at 224 */
static unsigned sg_top, sp_top, sp_n;
static uint16_t sp_idx[ST_ROWS];   /* apps-join: 16-bit row indices */

static void sp_load(void) { s.store_closed = (uint8_t)Pmr171Chan_Closed(); sp_n = ua_set_rows(&s, sp_idx); }
static bool set_page(void) { return s.view == UA_V_SETPAGE; }
static int mid(int y, int h, uint8_t f) { return y + (h - (int)Pmr171Font_Height(f)) / 2 + (int)Pmr171Font_Ascent(f); }

/* Keeps the picked group or row in view: true when the window moved. */
static bool set_scroll(void)
{
    const bool page = set_page();
    unsigned *top = page ? &sp_top : &sg_top;
    const unsigned at = page ? s.row : s.group, shown = page ? SP_SHOWN : SG_SHOWN;
    unsigned t = *top;
    if (at < t) t = at;
    else if (at >= t + shown) t = at - shown + 1u;
    const bool moved = t != *top;
    *top = t;
    return moved;
}

/* one group: its number and name, and on Transmit the TX state */
static void sg_row_draw(unsigned g)
{
    const mv_colours_t *c = C();
    const int y = 16 + (int)(g - sg_top) * SG_RH;
    const bool sel = g == s.group;
    const uint16_t bg = sel ? col(c->amb) : col(c->bg), ink = col(c->bg);
    rect(0, y, W, SG_RH, bg);
    if (g >= ST_GROUPS)
        return;
    char t[40], r[ST_OPT_W];
    snprintf(t, sizeof t, "%u  %s", g + 1u, st_groups[g].name);
    text(6, mid(y, SG_RH, F17B), t, sel ? ink : col(c->fg), bg, F17B, 0);
    if (g == st_table[ST_R_TXLOCK].group)
    {
        st_text(ST_R_TXRANGE, row_get(NULL, ST_R_TXRANGE), r, sizeof r);
        snprintf(t, sizeof t, "TX lock %s, %s", row_get(NULL, ST_R_TXLOCK) ? "on" : "off", r);
        text(314, mid(y, SG_RH, F11), t, sel ? ink : col(c->amb), bg, F11, 2);
    }
}

/* one setting: label, value right-aligned (TX-related amber), "◀ value ▶" in an edit, the scroll bar's part */
static void sp_row_draw(unsigned i)
{
    const mv_colours_t *c = C();
    const int y = 16 + (int)(i - sp_top) * SP_RH, xr = sp_n > SP_SHOWN ? 312 : 314, w = sp_n > SP_SHOWN ? 316 : W;
    if (sp_n > SP_SHOWN)
    {
        const int h = (int)SP_SHOWN * SP_RH, th = h * (int)SP_SHOWN / (int)sp_n;
        const int ty = 16 + (h - th) * (int)sp_top / (int)(sp_n - SP_SHOWN);
        const int a = ty > y ? ty : y, b = ty + th < y + SP_RH ? ty + th : y + SP_RH;
        rect(316, y, 4, SP_RH, col(c->panel));
        rect(316, a, 4, b - a, col(c->dim));
    }
    if (i >= sp_n)
    {
        rect(0, y, w, SP_RH, col(c->bg));
        return;
    }
    const unsigned e = sp_idx[i];
    const st_entry_t *t = &st_table[e];
    const bool sel = i == s.row, ed = sel && s.edit;
    const uint16_t bg = sel && !ed ? col(c->amb) : col(c->bg), ink = col(c->bg);
    const uint16_t vc = ed ? col(c->amb) : sel ? ink : ((t->flags & ST_F_TX) || t == &st_table[ST_R_VOX]) ? col(c->amb) : col(c->dim);
    char v[48], u[56];
    st_text(e, row_get(NULL, e), v, sizeof v - 2);
    if (t->flags & ST_F_STORED)
        strcat(v, " *");
    if (e == ST_R_REGION && pmr171_tx_range == TXP_RANGE_REGIONAL && pmr171_region == TXP_REGION_NONE)
        snprintf(v, sizeof v, "no region: TX refused");
    if (ed && t->kind == ST_TEXT)
        ua_text_shown(&s, v, sizeof v);   /* the text entry: its place in brackets */
    else if (ed)
        snprintf(u, sizeof u, "\xe2\x97\x80 %s \xe2\x96\xb6", v);
    const char *vt = ed && t->kind != ST_TEXT ? u : v;
    const uint8_t f = sel ? F16B : F16;
    uint8_t vf = f;
    if (6 + Pmr171Font_Width(t->label, f) + 8 + Pmr171Font_Width(vt, vf) > xr)
        vf = sel ? F11B : F11;   /* a long value: the 14 px font, so it stays clear of the label */
    rect(0, y, w, SP_RH, bg);
    text(6, mid(y, SP_RH, f), t->label, sel && !ed ? ink : col(c->fg), bg, f, 0);
    text(xr, mid(y, SP_RH, f), vt, vc, bg, vf, 2);
}

/* a row in a band of its own: box, label and value reach the panel together */
static void in_band(int y, int h, void (*fn)(unsigned), unsigned i)
{
    const bool on = UiLcdHy28_BandBegin((uint16_t)y, (uint16_t)h);
    fn(i);
    if (on)
        UiLcdHy28_BandEnd();
}

static void sg_row(unsigned g) { if (g >= sg_top && g < sg_top + SG_SHOWN) in_band(16 + (int)(g - sg_top) * SG_RH, SG_RH, sg_row_draw, g); }
static void sp_row(unsigned i) { if (i >= sp_top && i < sp_top + SP_SHOWN) in_band(16 + (int)(i - sp_top) * SP_RH, SP_RH, sp_row_draw, i); }

static void set_rows(void)
{
    if (set_page())
        for (unsigned i = sp_top; i < sp_top + SP_SHOWN; i++) sp_row(i);
    else
        for (unsigned g = sg_top; g < sg_top + SG_SHOWN; g++) sg_row(g);
}

#ifdef PMR171_PANELSIM
/* menu-out-fix-3: the selected row's label on a SET page, or NULL on the group list (the panel simulator's scene check) */
const char *Pmr171UiApps_SetSelLabel(void) { return set_page() && s.row < sp_n ? st_table[sp_idx[s.row]].label : NULL; }
#endif

/* the help font's width of n bytes from t, for um_wrap */
static int help_w(const char *t, size_t n, void *ctx)
{
    char b[48];
    (void)ctx;
    snprintf(b, sizeof b, "%.*s", (int)n, t);
    return Pmr171Font_Width(b, F11);
}

/* the page's help in 3 lines, or the group list's description in one; a message in amber over either */
static void set_help_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->panel);
    const bool page = set_page();
    const int top = page ? SET_HELP : SG_DESC;
    const int e = page && s.row < sp_n ? sp_idx[s.row] : -1;
    const char *h = s.msg ? s.msg : e >= 0 ? st_help((unsigned)e, row_get(NULL, (unsigned)e))
                                           : st_groups[s.group < ST_GROUPS ? s.group : 0].desc;
    char line[48];
    um_span_t r[ST_HELP_LINES];
    rect(0, top, W, 224 - top, bg);
    /* wrapped at a space to fit 308 px, a word wider than that cut hard (um_wrap moves on at least
     * one character a row); text past the last line is not drawn: test_settings keeps each help in 3 */
    const unsigned rows = um_wrap(h, 308, help_w, NULL, r, page ? ST_HELP_LINES : 1u);
    for (unsigned n = 0; n < rows; n++)
    {
        snprintf(line, sizeof line, "%.*s", (int)r[n].n, h + r[n].at);
        text(6, top + 13 + (int)n * 16, line, s.msg ? col(c->amb) : col(c->fg), bg, F11, 0);
    }
}

static void set_help(void) { const int top = set_page() ? SET_HELP : SG_DESC; banded(top, 224 - top, set_help_draw); }

static void draw_set(void)
{
    sp_load();
    strip("Settings", set_page() ? st_groups[s.group < ST_GROUPS ? s.group : 0].name : "", NULL);
    set_scroll();
    set_rows();
    set_help();
}

/* ---- Links (vLinks) ---- */
static void links_read(void)
{
    memset(&links, 0, sizeof links);
#if defined(PMR171_CAT)
    for (int i = 0; i < 2; i++)
        links.bits[i] = (uint8_t)Pmr171Oproto_LinkState(i, NULL);
    links.mic_asking = Pmr171Bt_MicAsking() ? 1 : 0;
#endif
}

static const char *holder_name(void)
{
    const int h = ua_links_holder(&links);
    return h == 0 ? "laptop over USB" : h == 1 ? "phone over Bluetooth" : NULL;
}

static void sec(int y, int h, const char *title, const char *l1, uint16_t c1, const char *l2, const char *l3)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    rect(0, y, W, h, bg);
    rect(0, y + h - 1, W, 1, col(c->faint));
    text(6, y + 13, title, col(c->amb), bg, F11B, 0);
    if (l1) text(6, y + 29, l1, c1, bg, F11, 0);
    if (l2) text(6, y + 45, l2, col(c->dim), bg, F11, 0);
    if (l3) text(6, y + 61, l3, col(c->dim), bg, F11, 0);
}

static void links_bottom(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char t[64];
    const char *h = holder_name();
    snprintf(t, sizeof t, "In control: %s", h ? h : "only the radio keys");
    rect(0, 192, W, 32, bg);   /* two 16-row lines, 192-223, above the key bar */
    text(6, 205, t, col(c->fg), bg, F11, 0);
    text(6, 221, "One tunes at a time; radio keys work.", col(c->dim), bg, F10, 0);
}

static void draw_links(void)
{
    const mv_colours_t *c = C();
    const uint16_t fg = col(c->fg), amb = col(c->amb), dim = col(c->dim);
    const char *h = holder_name();
    char t[48];
    snprintf(t, sizeof t, "in control: %s", h ? h : "");
    strip("Links", h ? t : "no controller", NULL);
    const uint8_t u = links.bits[0], b = links.bits[1];
    if (u & UA_L_ASKING)
        sec(16, 64, "USB", "The laptop app asks for control.", amb, "Press \xe2\x96\xb6 to accept, \xe2\x97\x80 to refuse.", NULL);
    else
        sec(16, 64, "USB", (u & UA_L_CONTROL) ? "Laptop app: connected, in control" : (u & UA_L_UP) ? "Laptop app: connected" : "Laptop app: not connected",
            (u & UA_L_UP) ? fg : dim, "Audio: 48 kHz, 16-bit, both ways", "Serial: CAT and full control");
    if (b & UA_L_ASKING)
        sec(80, 64, "Bluetooth", "A phone asks for control.", amb, "Check it is yours,", "then press \xe2\x96\xb6 to accept, \xe2\x97\x80 to refuse.");
    else if (links.mic_asking)
        sec(80, 64, "Bluetooth", "The Bluetooth mic asks to transmit.", amb, "Press \xe2\x96\xb6 to allow, \xe2\x97\x80 to refuse.", NULL);
    else
        sec(80, 64, "Bluetooth", (b & UA_L_CONTROL) ? "Phone: connected, in control" : (b & UA_L_UP) ? "Phone: connected" : "Phone: not connected",
            (b & UA_L_UP) ? fg : dim, NULL, NULL);
    sec(144, 48, "LAN", "Not built in this image.", dim, NULL, NULL);
    links_bottom();
}

/* ---- ABOUT: the build, the board found, the serial number, the calibration, the source and licence ---- */
#ifndef PMR171_MAIN_COMMIT
#define PMR171_MAIN_COMMIT ""   /* the Makefile sets it from the main repository's git */
#endif
#define AB_TOP 48   /* the list's first row, under the title */
#define AB_RH  21   /* UA_ABOUT_SHOWN rows: 48-215, none under the key line (216 and down) */
/* about-scroll: the knob picks a row (highlighted); a picked value too long for its place scrolls sideways,
 * ua_about_offset's pace; only the picked row redraws while it does. */
static ua_about_row_t ab_r[UA_ABOUT_ROWS];
static unsigned ab_n;
static unsigned ab_hidden;   /* the picked value's characters cut off at its start (0: it fits) */
static unsigned ab_off;      /* the characters it is shifted left as last drawn */
static uint32_t ab_t0;       /* when a key last came (the scroll starts again from there) */
static unsigned ab_skip(const char *t, unsigned chars)   /* the bytes of that many whole UTF-8 characters */
{
    unsigned b = 0;
    while (chars > 0u && t[b])
    {
        do { b++; } while ((t[b] & 0xC0) == 0x80);
        chars--;
    }
    return b;
}
static int ab_avail(const char *label) { return W - 10 - (6 + (int)Pmr171Font_Width(label, F11)) - 8; }
static void ab_fill(void)
{
    ua_about_t in;
    memset(&in, 0, sizeof in);
    in.release = Pmr171_FirmwareName();
    in.main_commit = PMR171_MAIN_COMMIT;
    in.fork_commit = PMR171_FORK_COMMIT;
    in.built = __DATE__ " " __TIME__;
    in.board = rfp_board_name(&pmr171_board);
    Pmr171About_Uid(in.uid);
    in.cal = Pmr171About_Cal();
    ab_n = ua_about_rows(&in, ab_r);
    ab_hidden = 0;
    if (s.about_sel < ab_n)
    {
        const char *v = ab_r[s.about_sel].value;
        const int avail = ab_avail(ab_r[s.about_sel].label);
        while (v[ab_skip(v, ab_hidden)] && Pmr171Font_Width(v + ab_skip(v, ab_hidden), F11) > avail)
            ab_hidden++;
    }
}
/* one row, every pixel of its full width (so it can go out as a band of its own) */
static void ab_paint(unsigned k)
{
    const mv_colours_t *c = C();
    const unsigned i = s.about_top + k;
    const bool pick = i == s.about_sel;
    const uint16_t bg = pick ? col(c->ambd) : col(c->bg), fg = col(c->fg), dim = pick ? fg : col(c->dim);
    const int y = AB_TOP + (int)k * AB_RH, base = mid(y, AB_RH, F11);
    char v[UA_ABOUT_VALUE];
    rect(0, y, W, AB_RH, bg);
    const int lx = text(6, base, ab_r[i].label, dim, bg, F11, 0), avail = W - 10 - lx - 8;
    if (pick && ab_hidden > 0u)
    {
        ab_off = ua_about_offset(ab_hidden, HAL_GetTick() - ab_t0);
        fit(ab_r[i].value + ab_skip(ab_r[i].value, ab_off), F11, avail, v, sizeof v);
        text(lx + 8, base, v, fg, bg, F11, 0);
    }
    else
    {
        if (pick) ab_off = 0;
        text(W - 10, base, fit(ab_r[i].value, F11, avail, v, sizeof v), fg, bg, F11, 2);
    }
    rect(6, y + AB_RH - 1, W - 16, 1, col(c->faint));
    /* the scroll's mark: where the rows shown sit in the list (this row's slice of it) */
    const int th = (int)UA_ABOUT_SHOWN * AB_RH, t0 = AB_TOP + th * (int)s.about_top / (int)ab_n, t1 = t0 + th * (int)UA_ABOUT_SHOWN / (int)ab_n;
    rect(W - 4, y, 2, AB_RH, col(c->faint));
    rect(W - 4, t0 > y ? t0 : y, 2, (t1 < y + AB_RH ? t1 : y + AB_RH) - (t0 > y ? t0 : y), col(c->amb));
}
static unsigned ab_band_k;
static void ab_band(void) { ab_paint(ab_band_k); }
unsigned Pmr171UiApps_AboutOffset(void) { return ab_off; }
unsigned Pmr171UiApps_AboutHidden(void) { return ab_hidden; }
static void draw_about(void)
{
    const mv_colours_t *c = C();
    ab_fill();
    strip("About", NULL, NULL);
    text(6, mid(16, AB_TOP - 16, F17B), "OpenPMR", col(c->amb), col(c->bg), F17B, 0);
    for (unsigned k = 0; k < UA_ABOUT_SHOWN && s.about_top + k < ab_n; k++)
        ab_paint(k);
}
/* the picked long value's next step, on the loop's clock: its row alone */
static void about_poll(uint32_t now)
{
    if (ab_hidden == 0u || ua_about_offset(ab_hidden, now - ab_t0) == ab_off)
        return;
    ab_band_k = s.about_sel - s.about_top;
    banded(AB_TOP + (int)ab_band_k * AB_RH, AB_RH, ab_band);
}

/* ---- GPS (DIR in the stock): the fix, the clock, the sun, the rose and the locator ---- */
#define GP_TOP  17    /* UA_GPS_ROWS rows of GP_RH: 17-226 */
#define GP_RH   21
#define GP_COLW 204   /* the rows' right edge; the rose right of it */
#define GP_CX   262
#define GP_CY   92
#define GP_R    54    /* the rose: 108 px across */
static ua_gps_t gps_in;
static uint32_t gps_ms;
static void gps_read(void)
{
#if (defined(PMR171_BOARD) && defined(PMR171_CAT)) || defined(PMR171_PANELSIM)
    Pmr171Gps_Screen(&gps_in);
#else
    memset(&gps_in, 0, sizeof gps_in);
    gps_in.line_age_ms = 0xFFFFFFFFu;
    gps_in.sun = -1;
#endif
    gps_in.clock_src = pmr171_clock_src;
    gps_ms = HAL_GetTick();
}
static void gps_dot(int deg10, int r, int sz, uint16_t c)
{
    const float a = (float)deg10 * 0.0017453293f;
    rect(GP_CX + (int)lrintf((float)r * sinf(a)) - sz / 2, GP_CY - (int)lrintf((float)r * cosf(a)) - sz / 2, sz, sz, c);
}
static void gps_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), faint = col(c->faint), amb = col(c->amb);
    ua_about_row_t r[UA_GPS_ROWS];
    char v[UA_ABOUT_VALUE];
    int dd;
    const int data = ua_gps_data(&gps_in);
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    const unsigned n = ua_gps_rows(&gps_in, r);
    for (unsigned i = 0; i < n; i++)
    {
        const int y = GP_TOP + (int)i * GP_RH, base = mid(y, GP_RH, F11);
        const int lx = text(6, base, r[i].label, dim, bg, F11, 0);
        text(GP_COLW - 4, base, fit(r[i].value, F11, GP_COLW - 4 - lx - 6, v, sizeof v), i == 0 && !data ? amb : fg, bg, F11, 2);
        rect(6, y + GP_RH - 1, GP_COLW - 10, 1, faint);
    }
    /* the rose: a dot every 5 degrees, a tick every 45, N E S W, the heading's needle from the centre */
    for (int a = 0; a < 3600; a += 50)
        gps_dot(a, GP_R, 2, faint);
    for (int a = 0; a < 3600; a += 450)
        for (int k = 1; k <= (a % 900 ? 3 : 6); k++)
            gps_dot(a, GP_R - k, 2, dim);
    static const char *const nesw[] = { "N", "E", "S", "W" };
    for (int i = 0; i < 4; i++)
    {
        const int d = GP_R - 18, x = GP_CX + (i == 1 ? d : i == 3 ? -d : 0), y = GP_CY + (i == 0 ? -d : i == 2 ? d : 0);
        text(x - (int)Pmr171Font_Width(nesw[i], F11) / 2, mid(y - 8, 16, F11), nesw[i], i == 0 ? amb : dim, bg, F11, 0);
    }
    const int hd = ua_gps_heading(&gps_in, &dd);
    rect(GP_CX - 2, GP_CY - 2, 4, 4, dim);
    if (hd != UA_HD_NONE)
        for (int k = 6; k <= GP_R - 28; k += 2)
            gps_dot(dd, k, 3, amb);
    char cap[32];
    ua_gps_caption(&gps_in, hd, cap, sizeof cap);
    if ((int)Pmr171Font_Width(cap, F11) > 2 * GP_R + 8 && gps_in.attitude)   /* too wide: the tilt alone */
        snprintf(cap, sizeof cap, "P%+d R%+d", (gps_in.pitch_dd + (gps_in.pitch_dd < 0 ? -5 : 5)) / 10, (gps_in.roll_dd + (gps_in.roll_dd < 0 ? -5 : 5)) / 10);
    text(GP_CX - (int)Pmr171Font_Width(cap, F11) / 2, mid(GP_CY + GP_R + 4, 18, F11), cap, hd == UA_HD_NONE ? dim : fg, bg, F11, 0);
    /* the locator, 6 characters, under the rose */
    char gr[7] = "------";
    if (data && gps_in.fix && gps_in.grid[0])
    {
        memcpy(gr, gps_in.grid, 6);
        gr[6] = 0;
    }
    text(GP_CX - (int)Pmr171Font_Width(gr, F17B) / 2, mid(GP_CY + GP_R + 24, 30, F17B), gr, gr[0] == '-' ? dim : amb, bg, F17B, 0);
}
static void draw_gps(void)
{
    gps_read();
    strip("GPS", NULL, NULL);
    gps_body();
}

/* ---- HFSS: the hopping screen, its rows twice a second ---- */
#define HP_TOP  17    /* UA_HOP_ROWS rows of HP_RH: 17-223 */
#define HP_RH   23
static ua_hop_t hop_in;
static uint32_t hop_ms;
static void hop_read(void)
{
    Pmr171Hop_Screen(&hop_in);
    hop_ms = HAL_GetTick();
}
static void hop_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), faint = col(c->faint), amb = col(c->amb);
    ua_about_row_t r[UA_HOP_ROWS];
    char v[UA_ABOUT_VALUE];
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    const unsigned n = ua_hop_rows(&hop_in, r);
    for (unsigned i = 0; i < n; i++)
    {
        const int y = HP_TOP + (int)i * HP_RH, base = mid(y, HP_RH, F11);
        const int lx = text(6, base, r[i].label, dim, bg, F11, 0);
        /* amber: a refused start, a missing key, and hopping with no sync */
        const bool warn = (i == 0 && !hop_in.on && hop_in.note) || (i == 5 && !hop_in.key_ok)
                       || (i == 6 && hop_in.running && hop_in.sync != UA_HS_SYNCED);
        text(W - 6, base, fit(r[i].value, F11, W - 6 - lx - 10, v, sizeof v), warn ? amb : fg, bg, F11, 2);
        rect(6, y + HP_RH - 1, W - 12, 1, faint);
    }
}
/* ---- APRS: the station list, a station's detail, the messages (receive only) ---- */
#define AP_TOP  17    /* the beacon and messages line: 17-38 */
#define AP_LH   22
#define AP_Y0   40    /* UA_APRS_SHOWN rows of two lines: 40-224 */
#define AP_RH   37
#define AP_DH   25    /* the detail's rows: 17-216 */
static aa_screen_t ap;
static uint8_t ap_ord[AA_STATIONS], ap_mord[AA_MSGS];
static uint32_t ap_ms, ap_drawn, ap_changes;
static void aprs_read(void)
{
    Pmr171Aprs_Screen(&ap);
    s.aprs_n = (uint8_t)aa_stations(ap.st, ap_ord);
    s.aprs_m = (uint8_t)aa_messages(ap.st, ap_mord);
    if (s.aprs_n && s.aprs_sel >= s.aprs_n) s.aprs_sel = (uint8_t)(s.aprs_n - 1u);
    if (s.aprs_m && s.aprs_top >= s.aprs_m) s.aprs_top = (uint8_t)(s.aprs_m - 1u);
    if (s.aprs_view == UA_APRS_DETAIL && !s.aprs_n) s.aprs_view = UA_APRS_LIST;
    ap_changes = ap.st->changes;
    ap_ms = HAL_GetTick();
}
static void ap_line(int y, const char *l, uint16_t lc, const char *r, uint16_t rc, uint16_t bg)   /* left and right on one line */
{
    char v[AA_TEXT + 4];
    const int base = mid(y, AP_LH, F11), rw = r && r[0] ? Pmr171Font_Width(r, F11) : 0;
    if (rw) text(W - 6, base, r, rc, bg, F11, 2);
    text(8, base, fit(l, F11, W - 14 - (rw ? rw + 10 : 0), v, sizeof v), lc, bg, F11, 0);
}
static void aprs_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), faint = col(c->faint), amb = col(c->amb), pan = col(c->panel);
    char t[48], u[24];
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    ap_drawn = HAL_GetTick();
    if (s.aprs_view == UA_APRS_DETAIL && s.aprs_n)
    {
        aa_pair_t r[AA_DETAIL_ROWS];
        char v[AA_COMMENT + 4];
        aa_detail_rows(&ap.st->st[ap_ord[s.aprs_sel]], ap.fix, ap.lat, ap.lon, ap.now, r);
        for (unsigned i = 0; i < AA_DETAIL_ROWS; i++)
        {
            const int y = AP_TOP + (int)i * AP_DH, base = mid(y, AP_DH, F11);
            const int lx = text(6, base, r[i].label, dim, bg, F11, 0);
            text(W - 6, base, fit(r[i].value, F11, W - 6 - lx - 10, v, sizeof v), fg, bg, F11, 2);
            rect(6, y + AP_DH - 1, W - 12, 1, faint);
        }
        return;
    }
    const unsigned un = aa_unread(ap.st);
    if (s.aprs_view == UA_APRS_MSGS)
    {
        snprintf(u, sizeof u, un ? "%u new" : "%u held", un ? un : (unsigned)s.aprs_m);
        ap_line(AP_TOP, "Messages to you and bulletins", dim, u, un ? amb : dim, bg);
    }
    else
    {
        aa_beacon_text(ap.beacon_min, ap.beacon_sent, ap.beacon_ago, t, sizeof t);
        if (un) snprintf(u, sizeof u, "%u new msg%s", un, un == 1u ? "" : "s");
        else snprintf(u, sizeof u, "%u heard", (unsigned)s.aprs_n);
        ap_line(AP_TOP, t, dim, u, un ? amb : dim, bg);
    }
    rect(6, AP_TOP + AP_LH, W - 12, 1, faint);
    const bool msgs = s.aprs_view == UA_APRS_MSGS;
    const unsigned n = msgs ? s.aprs_m : s.aprs_n, first = msgs ? s.aprs_top : ua_aprs_first(s.aprs_sel, n);
    if (!n)
    {
        const char *a = msgs ? "No messages yet" : ap.rx_on ? "No stations heard yet" : "Receive is off";
        const char *b = msgs ? "Messages to your call and bulletins show here" : ap.rx_on ? "Stations show here as they're heard"
                                                                               : "Set Text decoder to APRS, on FM";
        ap_line(90, a, fg, NULL, fg, bg);
        ap_line(90 + AP_LH, b, dim, NULL, dim, bg);
        return;
    }
    for (unsigned k = 0; k < UA_APRS_SHOWN && first + k < n; k++)
    {
        const int y = AP_Y0 + (int)k * AP_RH;
        const bool sel = !msgs && first + k == s.aprs_sel;
        const uint16_t rb = sel ? pan : bg;
        if (sel) { rect(0, y, W, AP_RH - 1, rb); rect(0, y, 3, AP_RH - 1, amb); }
        if (msgs)
        {
            const aa_msg_t *m = &ap.st->msg[ap_mord[first + k]];
            char a[8];
            aa_age_text(ap.now - m->heard, a, sizeof a);
            if (aa_bulletin(m->to)) snprintf(t, sizeof t, "%s to %s", m->from, m->to); else snprintf(t, sizeof t, "%s", m->from);
            ap_line(y, t, m->unread ? amb : fg, a, dim, rb);
            ap_line(y + 15, m->text, fg, NULL, fg, rb);
        }
        else
        {
            aa_row_t r;
            aa_station_row(&ap.st->st[ap_ord[first + k]], ap.fix, ap.lat, ap.lon, ap.now, &r);
            snprintf(u, sizeof u, "%s  %s", r.where, r.age);
            ap_line(y, r.call, fg, u, dim, rb);
            ap_line(y + 15, r.comment[0] ? r.comment : "-", dim, NULL, dim, rb);
        }
        rect(6, y + AP_RH - 1, W - 12, 1, faint);
    }
    if (msgs && un) { aa_seen(ap.st); ap_changes = ap.st->changes; }   /* shown: read */
}
static void draw_aprs(void)
{
    aprs_read();
    const char *v = s.aprs_view == UA_APRS_MSGS ? "Messages" : s.aprs_view == UA_APRS_DETAIL && s.aprs_n ? ap.st->st[ap_ord[s.aprs_sel]].call : NULL;
    strip("APRS", ap.rx_on ? "receiving" : "receive off", v);
    aprs_body();
}

/* ---- A-CALL (acall): the fields, the eight slots and the run's state ---- */
#define AC_TOP 17
#define AC_RH  16
static void acall_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), amb = col(c->amb);
    char line[48], v[48];
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    for (unsigned i = 0; i < PMR171_ACL_LINES; i++)
    {
        const int y = AC_TOP + (int)i * AC_RH + (i == PMR171_ACL_LINES - 1u ? 4 : 0), base = mid(y, AC_RH, F11);
        Pmr171Acall_Line(i, line, sizeof line);
        const bool pick = i == s.acl_row;
        text(6, base, fit(line, F11, W - 12, v, sizeof v), pick ? amb : i >= 3 ? fg : dim, bg, F11, 0);
    }
}

static void draw_acall(void)
{
    strip("A-CALL", NULL, NULL);
    acall_body();
}

static void draw_hop(void)
{
    hop_read();
    strip("HFSS", NULL, NULL);
    hop_body();
}

/* ---- RADIO (fmapp): broadcast FM; the chip on while the screen is up ---- */
static fa_screen_t fm_in;
static uint32_t fm_ms;
static uint8_t fm_mine;      /* RADIO turned the chip on: leaving turns it off */
static char fm_msg[48];
static void fm_saved(fa_saved_t *sv)
{
    sv->freq = pmr171_fm_freq;
    sv->vol = pmr171_fm_vol;
    memcpy(sv->preset, pmr171_fm_presets, sizeof sv->preset);
}
static void fm_read(void)
{
    fa_saved_t sv;
    Pmr171Fm_Screen(&fm_in);
    fm_saved(&sv);
    fm_in.preset = (int8_t)fa_preset_of_freq(&sv, fm_in.freq);
    fm_ms = HAL_GetTick();
}
static void fm_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), faint = col(c->faint), amb = col(c->amb);
    fa_row_t r[FA_ROWS];
    char v[FA_VALUE];
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    const unsigned n = fa_rows(&fm_in, r);
    for (unsigned i = 0; i < n; i++)
    {
        const int y = HP_TOP + (int)i * HP_RH, base = mid(y, HP_RH, F11);
        const int lx = text(6, base, r[i].label, dim, bg, F11, 0);
        const bool warn = i == 1 && !fm_in.open && fm_in.err;   /* amber: why the chip is off */
        text(W - 6, base, fit(r[i].value, F11, W - 6 - lx - 10, v, sizeof v), warn ? amb : fg, bg, F11, 2);
        rect(6, y + HP_RH - 1, W - 12, 1, faint);
    }
}
static void draw_fm(void)
{
    fm_read();
    strip("RADIO", NULL, NULL);
    fm_body();
}
static void fm_leave(void)   /* leaving RADIO by any way turns the chip off, as the stock's close */
{
    if (fm_mine && s.view != UA_V_FM)
    {
        fm_mine = 0;
        Pmr171Fm_Close();
    }
}

/* ---- MUSIC (musicapp): a phone's music over Bluetooth to the speaker ---- */
static mu_screen_t mu_in;
static uint32_t mu_ms;
static uint8_t mu_mine;      /* MUSIC turned Bluetooth audio on: leaving ends it */
static uint8_t mu_err;       /* enum mu_err: the last turn-on's */
static void mu_read(void)
{
    mu_in.on = (uint8_t)Pmr171Bt_MusicOn();
    mu_in.waiting = (uint8_t)Pmr171Audio_MusicWaiting();
    mu_in.family = Pmr171Bt_Family();
    mu_in.link = Pmr171Bt_Link();
    mu_in.vol = pmr171_bt_music_vol;
    mu_in.err = mu_err;
    mu_in.ended = pmr171_music_end;
    mu_ms = HAL_GetTick();
}
static void mu_body(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), faint = col(c->faint), amb = col(c->amb);
    mu_row_t r[MU_ROWS];
    char v[MU_VALUE];
    rect(0, 16, W, 208, bg);   /* 16-223: the key line's rows 224-239 are drawBar's */
    const unsigned n = mu_rows(&mu_in, r);
    for (unsigned i = 0; i < n; i++)
    {
        const int y = HP_TOP + (int)i * HP_RH, base = mid(y, HP_RH, F11);
        const int lx = text(6, base, r[i].label, dim, bg, F11, 0);
        const bool warn = i == 0 && !mu_in.on && (mu_in.err || mu_in.ended);   /* amber: why it is off */
        text(W - 6, base, fit(r[i].value, F11, W - 6 - lx - 10, v, sizeof v), warn ? amb : fg, bg, F11, 2);
        rect(6, y + HP_RH - 1, W - 12, 1, faint);
    }
}
static void draw_mu(void)
{
    mu_read();
    strip("MUSIC", NULL, NULL);
    mu_body();
}
static void mu_on(void)   /* as the stock's MUSIC: on when opened; refused in TX */
{
    if (ts.txrx_mode == TRX_MODE_TX)
    {
        mu_err = MU_E_TX;
        return;
    }
    const uint8_t f = Pmr171Bt_Family();
    mu_err = Pmr171Audio_Music(1) < 0 ? (mu_vol_known(f) ? MU_E_ROUTE : MU_E_MODULE) : MU_E_NONE;
}
static void mu_leave(void)   /* leaving MUSIC by any way ends it, the phone told to stop (roadmap item 40) */
{
    if (mu_mine && s.view != UA_V_MUSIC)
    {
        mu_mine = 0;
        (void)Pmr171Music_End(MU_END_LEAVE);
    }
}

/* ---- VSWR (vSwr): the sweep's curve (none in the receive image) ---- */
static void swr_band(void)
{
    s.band_lo = 14000000u;
    s.band_hi = 14350000u;
    for (unsigned i = 0; i < uk_band_count; i++)
        if (df.tune_new >= uk_bands[i].lo && df.tune_new <= uk_bands[i].hi)
        {
            s.band_lo = uk_bands[i].lo;
            s.band_hi = uk_bands[i].hi;
        }
}

static const char *band_name(void)
{
    for (unsigned i = 0; i < uk_band_count; i++)
        if (uk_bands[i].lo == s.band_lo && uk_bands[i].hi == s.band_hi)
            return uk_bands[i].name;
    return "";
}

static int swr_mk_x = W;   /* the marker line's first x on screen */
static int swr_at_end = 72;   /* the end of the head's left "at" line, which shares the SWR line's rows */
static int swr_y(int tenths) { return 196 - (tenths - 10) * 132 / 30; }   /* Y(s) for s up to 4 */
static int swr_yh(uint16_t v) { return 196 - ((int)(v > 400u ? 400u : v) - 100) * 132 / 300; }   /* the same, x100 */
static const sws_t *swr_run(void)   /* the sweep, once one has run */
{
    const sws_t *w = Pmr171SwrSweep_State();
    return w && w->cfg.points >= SWS_POINTS_MIN && (sws_running(w) || w->stop != SWS_STOP_NONE) ? w : NULL;
}
static void swr_x100(char *t, size_t n, uint16_t v)
{
    if (v == SWS_UNREAD) snprintf(t, n, "--");
    else if (v == SWS_SWR_INF) snprintf(t, n, "inf");
    else snprintf(t, n, "%u.%02u", v / 100u, v % 100u);
}
static void swr_hz(char *t, size_t n, uint32_t hz)   /* "432.175.000": mv_fmt_freq cut 3-digit MHz to "432.175.00" */
{
    snprintf(t, n, "%lu.%03lu.%03lu", (unsigned long)(hz / 1000000u), (unsigned long)(hz / 1000u % 1000u), (unsigned long)(hz % 1000u));
}

static void swr_graph(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    const uint32_t bw = s.band_hi - s.band_lo;
    char t[24], f[16];
    static const int lv[] = { 10, 15, 20, 30, 40 };
    static const char *const ln[] = { "1", "1.5", "2", "3", "4" };
    rect(0, 52, W, 158, bg);
    for (int i = 0; i < 5; i++)
    {
        rect(24, swr_y(lv[i]), 290, 1, col(c->faint));
        text(23, swr_y(lv[i]) + 3, ln[i], col(c->dim), bg, F10, 2);   /* "1.5" is 23 px in F10: right edge at 23, next to the grid */
    }
    const uint32_t mk = s.mk > bw ? bw : s.mk;
    rect(24 + (int)((uint64_t)mk * 290u / (bw ? bw : 1)), 60, 1, 140, col(c->fg));
    const sws_t *w = swr_run();
    if (w)
    {
        int px = -1, py = 0;
        for (unsigned i = 0; i < w->cfg.points; i++)
        {
            const uint16_t v = w->swr[i];
            if (v == SWS_UNREAD) { px = -1; continue; }
            const int x = 24 + (int)(i * 290u / (w->cfg.points - 1u)), y = swr_yh(v);
            int ly = px < 0 ? y : py;
            for (int xx = px < 0 ? x : px + 1; xx <= x; xx++)
            {
                const int yy = px < 0 ? y : py + (y - py) * (xx - px) / (x - px);
                rect(xx, yy < ly ? yy : ly, 1, (yy < ly ? ly - yy : yy - ly) + 1, col(c->amb));
                ly = yy;
            }
            px = x; py = y;
        }
    }
    else
        text(160, 134, "No sweep run: the sweep transmits.", col(c->dim), bg, F11, 1);
    snprintf(t, sizeof t, "%lu.%03lu", (unsigned long)(s.band_lo / 1000000u), (unsigned long)(s.band_lo / 1000u % 1000u));
    text(24, 206, t, col(c->dim), bg, F10, 0);
    snprintf(t, sizeof t, "%lu.%03lu", (unsigned long)(s.band_hi / 1000000u), (unsigned long)(s.band_hi / 1000u % 1000u));
    text(314, 206, t, col(c->dim), bg, F10, 2);
    /* the marker's line in the head */
    swr_hz(f, sizeof f, s.band_lo + mk);
    snprintf(t, sizeof t, "marker %s", f);
    const int mx = 316 - Pmr171Font_Width(t, F11), wx = 316 - Pmr171Font_Width("SWR --", F11B);
    const int nx = mx < wx ? mx : wx, bx = 72 + Pmr171Font_Width("best SWR", F11);
    int cx = nx < swr_mk_x ? nx : swr_mk_x;   /* the old and the new right-hand text's first x */
    if (cx < bx) cx = bx;
    /* cleared by row: the marker line's cell ends at row 31, the second row's cells start at 30 and
     * their glyphs at 32, so at 3-digit MHz ("marker 432.290.000" from x 165, "at 432.175.000" to
     * x 189) the two lines share columns without touching */
    rect(cx, 16, W - cx, 14, bg);   /* rows 16-29: the marker line */
    const int c2 = cx > swr_at_end ? cx : swr_at_end;
    rect(c2, 30, W - c2, 22, bg);   /* rows 30-51: the SWR line, right of the "at" line */
    swr_mk_x = nx;
    text(316, 29, t, col(c->dim), bg, F11, 2);
    char v[8] = "--";
    if (w)
        swr_x100(v, sizeof v, w->swr[(uint32_t)(((uint64_t)mk * (w->cfg.points - 1u) + bw / 2u) / (bw ? bw : 1))]);
    snprintf(t, sizeof t, "SWR %s", v);
    text(316, 43, t, col(c->fg), bg, F11B, 2);
}

static void swr_bottom(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    char t[12];
    rect(0, 208, W, 16, bg);   /* 208-223, above the key bar */
    for (int i = 0; i < 4; i++)
    {
        snprintf(t, sizeof t, "%d empty", i + 1);
        text(6 + i * 76, 221, t, col(c->dim), bg, F11, 0);
    }
}

static void draw_swr(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    char t[32];
    swr_band();
    const sws_t *w = swr_run();
    if (!w)
        snprintf(t, sizeof t, "no sweep yet, %s", band_name());
    else if (sws_running(w))
        snprintf(t, sizeof t, w->cfg.live ? "live, %s, sweep %lu" : "sweeping, %s", band_name(), (unsigned long)w->sweeps + 1u);
    else if (w->stop == SWS_STOP_DONE)
        snprintf(t, sizeof t, "last sweep, %s", band_name());
    else
        snprintf(t, sizeof t, "%s, %s", sws_stop_text(w->stop), band_name());
    strip("VSWR", t, NULL);
    rect(0, 16, W, 36, bg);   /* the head under the strip's 16 rows */
    swr_mk_x = W;
    char v[8] = "--", f[16];
    if (w && w->best_swr != SWS_UNREAD)
        swr_x100(v, sizeof v, w->best_swr);
    text(4, 44, v, col(c->amb), bg, F28B, 0);
    text(72, 29, "best SWR", col(c->dim), bg, F11, 0);
    if (w && w->best_swr != SWS_UNREAD)
    {
        swr_hz(f, sizeof f, sws_freq(w, w->best_idx));
        snprintf(t, sizeof t, "at %s", f);
    }
    else
        snprintf(t, sizeof t, w ? "none read" : "no sweep run");
    text(72, 43, t, col(c->fg), bg, F11, 0);
    swr_at_end = 72 + Pmr171Font_Width(t, F11);
    swr_graph();
    swr_bottom();
}

/* ---- the "not built" page (vApp) and the linked view (vLinked) ---- */
static void draw_app(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    strip(ua_apps[s.app].name, NULL, NULL);
    text(160, 104, ua_apps[s.app].name, col(c->amb), bg, F28B, 1);
    text(160, 134, "Not built in this image yet;", col(c->dim), bg, F11, 1);
    text(160, 148, "it comes later in the screen plan.", col(c->dim), bg, F11, 1);
}

static void linked_freq(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    char f[12];
    const char *t = mv_fmt_freq((uint32_t)df.tune_new, f);
    while (*t == ' ') t++;
    linked_hz = (uint32_t)df.tune_new;
    const int top = 66 - Pmr171Font_Ascent(F53B), h = Pmr171Font_Height(F53B);
    rect(0, top, W, top + h > 79 ? 79 - top : h, bg);   /* above the S bar's label */
    text(160, 66, t, col(c->fg), bg, Pmr171Font_Width(t, F53B) <= W ? F53B : F28B, 1);   /* 100 MHz and up: 28 px */
}

/* vLinked's S and AF bars: 244 px from x 24 (the label's 16 rows fit left of it), the value right at 314 */
static void linked_bar(int y, const char *l, unsigned milli, uint16_t fill, const char *v)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    const int f = (int)((milli > 1000u ? 1000u : milli) * 244u / 1000u);
    text(6, y + 8, l, col(c->dim), bg, F11, 0);
    rect(24, y, f, 8, fill);
    rect(24 + f, y, 244 - f, 8, col(c->faint));
    rect(270, y + 8 - Pmr171Font_Ascent(F11B), W - 270, Pmr171Font_Height(F11B), bg);   /* the old value's whole box */
    text(314, y + 8, v, col(c->fg), bg, F11B, 2);
}

static void linked_meters(void)
{
    const mv_colours_t *c = C();
    char sv[16], av[8];
    const unsigned mx = ts.rx_gain[RX_AUDIO_SPKR].max ? ts.rx_gain[RX_AUDIO_SPKR].max : 1;
    linked_s = Pmr171MainView_SCount();
    linked_af = (uint8_t)ts.rx_gain[RX_AUDIO_SPKR].value;
    linked_bar(82, "S", mv_smeter_milli_count(linked_s), col(c->amb), mv_s_label_count(linked_s, sv));
    snprintf(av, sizeof av, "%u", (unsigned)linked_af);
    linked_bar(98, "AF", linked_af * 1000u / mx, col(c->dim), av);
}

static void draw_linked(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), sb = col(c->strip);
    const char *h = holder_name();
    strip("Linked", h ? h : "no controller", Pmr171MainView_ModeName());
    linked_freq();
    linked_meters();
    text(6, 128, "Voice: no text to show.", col(c->fg), bg, F11, 0);
    text(6, 141, "The laptop has the full controls.", col(c->fg), bg, F11, 0);
    rect(0, 192, W, 32, sb);   /* two 16-row lines, 192-223, above the key bar */
    text(6, 205, "The laptop has the full screen.", col(c->dim), sb, F10, 0);   /* wrapped inside the screen */
    text(6, 221, "Keys still work. Hold MENU for the apps.", col(c->dim), sb, F10, 0);
}

/* ---- the key line (drawBar): rows 224-240 under each screen's own bottom line, UK_BAR_MS after
 * a key or the screen opening, always with the key labels setting; a key's message shows there too ---- */
static const ua_pair_t b_linked[] = { { "MENU", "hold: apps" }, { "knob", "tune" }, { "press", "step" }, { "BAND", "bands" } };   /* BAR.linked = BAR.main */

/* ---- Keys (the mockup's keys view): four slots, a slot's page, making key, the id ---- */
static void keys_fields(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), panel = col(c->panel), sp = col(c->strip), amb = col(c->amb), dim = col(c->dim);
    char t[KS_PASS_MAX + 1];
    rect(0, 24, W, 22, bg);
    text(6, 40, "Net name", kscr.field ? dim : amb, bg, kscr.field ? F11 : F11B, 0);
    rect(0, 46, W, 24, panel);
    const int xn = kscr.net_len ? text(8, 63, kscr.net, col(c->fg), panel, F11, 0) : 8;
    rect(0, 80, W, 22, bg);
    text(6, 96, "Passphrase", kscr.field ? amb : dim, bg, kscr.field ? F11B : F11, 0);
    rect(0, 102, W, 24, sp);
    ks_pass_shown(&kscr, t, sizeof t);
    const int xp = t[0] ? text(8, 119, t, col(c->fg), sp, F11, 0) : 8;
    crypt_wipe(t, sizeof t);
    if (kscr.field) rect(xp + 1, 122, 7, 2, amb); else rect(xn + 1, 66, 7, 2, amb);
}

static void keys_progress(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg);
    char t[8];
    keys_pct = ks_percent(&kscr);
    rect(20, 104, 280, 16, col(c->faint));
    rect(20, 104, (int)(280u * keys_pct / 100u), 16, col(c->amb));
    snprintf(t, sizeof t, "%u %%", keys_pct);
    rect(100, 130, 120, 18, bg);
    text(160, 144, t, col(c->fg), bg, F11, 1);
}

static void draw_keys(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), panel = col(c->panel), fg = col(c->fg), dim = col(c->dim), amb = col(c->amb);
    char t[48], id[8];
    const unsigned n = kscr.sel + 1u;
    if (kscr.page == KS_LIST)
    {
        strip("Keys", "crypt key slots", NULL);
        for (unsigned i = 0; i < KEYSLOT_COUNT; i++)
        {
            const int y = 16 + (int)i * 40;
            const bool sel = i == kscr.sel;
            const struct keyslot_info *k = &kscr.slot[i];
            const uint16_t b = sel ? amb : bg;
            rect(0, y, W, 40, b);
            if (!sel)
                rect(0, y + 39, W, 1, col(c->faint));
            const char d[2] = { (char)('1' + i), 0 };
            text(10, y + 28, d, sel ? bg : amb, b, F28B, 0);
            text(44, y + 25, k->present ? (k->net_len ? k->net : "(no net name)") : "empty", sel ? bg : k->present ? fg : dim, b, sel ? F11B : F11, 0);
            if (k->present)
            {
                snprintf(id, sizeof id, "%04X", k->id);
                text(314, y + 28, id, sel ? bg : amb, b, F28B, 2);
            }
        }
        rect(0, 176, W, 48, panel);   /* ends at 224: the key line takes rows 224-240 */
        snprintf(t, sizeof t, "Press: set slot %u from a passphrase.", n);
        text(6, 191, t, fg, panel, F11, 0);
        text(6, 207, "0: clear it. The id shows the key, never", dim, panel, F10, 0);
        text(6, 221, "the passphrase. Compare ids across radios.", dim, panel, F10, 0);
        return;
    }
    snprintf(t, sizeof t, "Key %u", n);
    strip(t, kscr.page == KS_ENTRY ? "net name and passphrase" : kscr.page == KS_MAKING ? "making key" : "key made", NULL);
    if (kscr.page == KS_ENTRY)
    {
        keys_fields();
        text(6, 148, "Never shown in full, never stored.", dim, bg, F10, 0);
        rect(0, 176, W, 48, panel);   /* ends at 224: the key line takes rows 224-240 */
        text(6, 191, "2-9: letters, 0: space, 1: . - /", fg, panel, F11, 0);
        text(6, 207, "Five random words make a strong one.", dim, panel, F10, 0);
        text(6, 221, "MENU: make the key.", dim, panel, F10, 0);
    }
    else if (kscr.page == KS_MAKING)
    {
        text(160, 80, "Making key", amb, bg, F28B, 1);
        keys_progress();
        text(6, 195, "200 000 rounds of PBKDF2. Audio keeps", dim, bg, F10, 0);
        text(6, 211, "playing. MENU hold: stop and wipe.", dim, bg, F10, 0);
    }
    else
    {
        const struct keyslot_info *k = &kscr.slot[kscr.sel];
        text(160, 60, "Key id", dim, bg, F11, 1);
        snprintf(id, sizeof id, "%04X", kscr.id);
        text(160, 104, id, amb, bg, F28B, 1);
        snprintf(t, sizeof t, "%s, slot %u", k->net_len ? k->net : "(no net name)", n);
        text(160, 132, t, fg, bg, F11, 1);
        text(6, 195, "Stored. The passphrase is wiped.", fg, bg, F11, 0);
        text(6, 211, "Compare this id with the other radios.", dim, bg, F10, 0);
    }
}

static void draw(void);
static void keys_apply(int r)   /* a keyscreen answer: its message, then what to draw */
{
    s.msg = kscr.msg;
    kscr.msg = NULL;
    switch (r)
    {
    case KS_A_DRAW:     draw(); break;
    case KS_A_FIELD:    keys_fields(); break;
    case KS_A_PROGRESS: if (ks_percent(&kscr) != keys_pct) keys_progress(); break;
    case KS_A_BACK:     ks_leave(&kscr); s.view = UA_V_APPS; s.msg = NULL; draw(); break;
    default: break;
    }
    s.keys_page = kscr.page;
}

static void bar_clear(void)
{
    const mv_colours_t *c = C();
    rect(0, 224, W, 16, col(c->bg));
}

static void bottom_keys(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->strip);
    if ((s.view == UA_V_SET || s.view == UA_V_SETPAGE) && s.msg)
    {
        set_help();   /* SET's messages go in its help panel */
        return;
    }
    rect(0, 224, W, 16, bg);
    if (s.msg)
    {
        text(4, 237, s.msg, col(c->amb), bg, F11, 0);
        return;
    }
    const ua_pair_t *p = b_linked;
    const size_t n = s.view == UA_V_LINKED ? sizeof b_linked / sizeof *b_linked : s.view == UA_V_KEYS ? ks_bar(&kscr, &p) : ua_bar(&s, &p);
    int x = 4, sum = 0, gap = 10;
    for (size_t i = 0; i < n; i++)
        sum += Pmr171Font_Width(p[i].key, F11B) + 4 + Pmr171Font_Width(p[i].what, F11);
    while (gap > 4 && n > 1 && 4 + sum + gap * (int)(n - 1) > W - 4)
        gap--;
    for (size_t i = 0; i < n; i++)
    {
        if (x + Pmr171Font_Width(p[i].key, F11B) + 4 + Pmr171Font_Width(p[i].what, F11) > W - 4)
            break;
        x = text(x, 237, p[i].key, col(c->amb), bg, F11B, 0) + 4;
        x = text(x, 237, p[i].what, col(c->dim), bg, F11, 0) + gap;
    }
}

static void draw_page(void)
{
    const mv_colours_t *c = C();
    rect(0, 0, W, 240, col(c->bg));
    switch (s.view)
    {
    case UA_V_APPS:   draw_apps(); break;
    case UA_V_SET:    draw_set(); break;
    case UA_V_SETPAGE: draw_set(); break;
    case UA_V_LINKS:  draw_links(); break;
    case UA_V_SWR:    draw_swr(); break;
    case UA_V_APP:    draw_app(); break;
    case UA_V_LINKED: draw_linked(); break;
    case UA_V_KEYS:   draw_keys(); break;
    case UA_V_ABOUT:  draw_about(); break;
    case UA_V_GPS:    draw_gps(); break;
    case UA_V_HOP:    draw_hop(); break;
    case UA_V_ACALL:  draw_acall(); break;
    case UA_V_FM:     draw_fm(); break;
    case UA_V_MUSIC:  draw_mu(); break;
    case UA_V_APRS:   draw_aprs(); break;
    default: break;
    }
}

/* a page: in bands, with no clear sent first (panel-speed) */
/* linked-off: the linked view's page and its close, drawn one band a main-loop pass (Pmr171UiApps_Poll):
 * drawn whole in one pass they held Pmr171UiKeys_Poll 84-143 ms (encoder-first), and the knob with it */
static ua_stage_t lv_stage = { -1, 0 };
static bool lv_shown;   /* the panel shows the linked view's page */

static void draw(void)
{
    if (C() == NULL)
        return;
    lv_stage.row = -1;   /* linked-off: a whole page drawn now ends a staged one */
    lv_shown = s.view == UA_V_LINKED;
    const uint32_t c0 = us_start();
    if (s.view == UA_V_SET || s.view == UA_V_SETPAGE)
    {
        sp_load();
        set_scroll();
    }
    if (s.view == UA_V_LINKS)
        links_read();
    banded(0, 240, draw_page);
    us_end(c0, true);
}

static void init_once(void)
{
    if (ready)
        return;
    ua_init(&s);
    ready = true;
    last_ms = HAL_GetTick();
}

static void cover(void)
{
    up = true;
    Pmr171MainView_Hide(true);
    draw();
    bottom_on = true;   /* the key line for its first 5 s */
    bottom_ms = UK_BAR_MS;
    bottom_keys();
}

/* linked-off: the linked view, its page drawn a band a pass from Pmr171UiApps_Poll */
static void cover_linked(void)
{
    up = true;
    Pmr171MainView_Hide(true);
    lv_shown = true;
    ua_stage_start(&lv_stage, 0);
#if defined(PMR171_CAT)
    pmr171_linkdiag.lv_page_ms = 0;
#endif
}

static bool rs_up;   /* Reset store's question (below), cleared when its page goes */
static void home(void)
{
    up = false;
    rs_up = false;
    ks_leave(&kscr);   /* a passphrase or a run never outlives the screen */
    s.keys_page = 0;
    s.view = UA_V_NONE;
    bottom_on = false;
    if (lv_shown && C() != NULL)
    {   /* linked-off: from the linked view, the clear and the main view's frame in the next passes (Pmr171UiApps_Poll) */
        lv_shown = false;
        ua_stage_start(&lv_stage, 1);
#if defined(PMR171_CAT)
        pmr171_linkdiag.lv_clear_ms = 0;
#endif
        return;
    }
    lv_shown = false;
    lv_stage.row = -1;
    Pmr171MainView_Hide(false);
    UiLcdHy28_DrawFullRect(0, 0, 240, W, Black);
    Pmr171UiKeys_Uncover();
}

/* update-confirm: the firmware update's question, a page of its own over whatever is up. While it
 * is up Pmr171UiApps_Up() is true, so nothing behind it draws (the spectrum, the main view's parts
 * and the mode screens hold, as under the Apps grid) and only its seconds line changes. ▶ says yes,
 * any other key no, 30 s no (pmr171_fwupdate_glue.c); the screen under it comes back whole. */
static bool fu_up, fu_from_set, fu_serial, fu_note;   /* fu_note: the notice, not the question */
static uint32_t fu_ms;
static unsigned fu_secs;
static char fu_who[48];
#define FU_M 12          /* the margins */
#define FU_LEFT_Y 208    /* the seconds line's band, to the bottom */

static void fu_fits(const char *t, uint8_t f, int room) { if (Pmr171Font_Width(t, f) > room) { pmr171_text_lost++; } }
static void fu_centre(int base, const char *t, uint16_t fg, uint16_t bg, uint8_t f)
{
    fu_fits(t, f, W - 2 * FU_M);
    text(W / 2, base, t, fg, bg, f, 1);
}

static unsigned fu_left_now(void)
{
    const uint32_t gone = HAL_GetTick() - fu_ms, all = fu_note ? FU_NOTICE_MS : FU_TIMEOUT_MS;
    return gone >= all ? 0u : (unsigned)((all - gone + 999u) / 1000u);
}

static void fu_left_draw(void)
{
    const mv_colours_t *c = C();
    char t[48];
    rect(0, FU_LEFT_Y, W, 240 - FU_LEFT_Y, col(c->bg));
    snprintf(t, sizeof t, fu_note ? FU_NOTICE_LEFT_FMT : FU_LEFT_FMT, fu_secs);
    fu_centre(228, t, col(c->dim), col(c->bg), F11);
}

static void fu_key_box(int y, const char *t, bool arrow, uint16_t fg, uint16_t bg)   /* a big key: 34 rows */
{
    rect(FU_M, y, W - 2 * FU_M, 34, bg);
    if (arrow)   /* ▶, 17 rows high: the 14 px fonts' glyph is too small for a key */
        for (int i = 0; i < 17; i++) { rect(FU_M + 12, y + 9 + i, 1 + (i < 9 ? i : 16 - i), 1, fg); }
    fu_fits(t, F17B, W - 2 * FU_M - 36);
    text(FU_M + 32, y + 24, t, fg, bg, F17B, 0);
}

static void fu_page_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg);
    const char *const *l = fu_serial ? fu_serial_lines : fu_from_set ? fu_apps_lines : fu_link_lines;
    rect(0, 0, W, FU_LEFT_Y, bg);
    if (fu_note)   /* who asked, what happens next, that a key cancels; no Yes */
    {
        const char *const *n = fu_serial ? fu_notice_serial_lines : fu_notice_link_lines;
        fu_centre(30, fu_notice_title, fg, bg, F17B);
        fu_centre(64, fu_who, fg, bg, F11);
        for (unsigned i = 0; i < FU_NOTICE_LINES; i++) { fu_centre(84 + 20 * (int)i, n[i], fg, bg, F11); }
        fu_key_box(152, fu_notice_key, false, fg, col(c->strip));
        fu_left_draw();
        return;
    }
    fu_centre(30, fu_title, fg, bg, F17B);
    fu_centre(64, fu_who, fg, bg, F11);
    for (unsigned i = 0; i < FU_LINES; i++) { fu_centre(84 + 20 * (int)i, l[i], fg, bg, F11); }
    fu_key_box(128, fu_yes, true, fg, col(c->strip));
    fu_key_box(168, fu_no, false, fg, col(c->strip));
    fu_left_draw();
}

static void fu_go_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg);
    rect(0, 0, W, 240, bg);
    fu_centre(40, fu_go_title, fg, bg, F17B);
    for (unsigned i = 0; i < FU_GO_LINES; i++) { fu_centre(84 + 24 * (int)i, fu_go_lines[i], fg, bg, F11); }
}

void Pmr171UiApps_UpdateAsk(void)
{
    init_once();
    const char *h = NULL;
#if defined(PMR171_CAT)
    links_read();
    h = holder_name();
#endif
    if (fu_from_set)
        snprintf(fu_who, sizeof fu_who, "%s", fu_apps_who);
    else
        snprintf(fu_who, sizeof fu_who, FU_WHO_FMT, h ? h : "computer");
    fu_up = true;
    fu_ms = HAL_GetTick();
    fu_secs = fu_left_now();
    Pmr171MainView_Hide(true);
    if (C() != NULL)
        banded(0, 240, fu_page_draw);
}

void Pmr171UiApps_UpdateNotice(void)
{
    fu_note = true;
    Pmr171UiApps_UpdateAsk();
}

void Pmr171UiApps_UpdateNoticeSerial(void)
{
    fu_serial = true;
    Pmr171UiApps_UpdateNotice();
}

void Pmr171UiApps_UpdateAskSerial(void)
{
    fu_serial = true;
    Pmr171UiApps_UpdateAsk();
}

void Pmr171UiApps_UpdateGo(void)
{
    if (C() != NULL)
        banded(0, 240, fu_go_draw);
}

/* The question gone: the screen under it again, as home() leaves the home screen. */
void Pmr171UiApps_Restore(void)
{
    rs_up = false;   /* store-v2-fix-5 4: no question outlives a redraw of its page; a RIGHT then edits */
    fu_up = false;
    fu_serial = false;
    fu_note = false;
    if (up)
    {
        draw();
        if (s.view != UA_V_NONE && s.view != UA_V_LINKED)
        {   /* the key line as Pmr171UiApps_Key leaves it after a page draw */
            bottom_on = true;
            bottom_ms = UK_BAR_MS;
            bottom_keys();
        }
        return;
    }
    Pmr171MainView_Hide(false);
    UiLcdHy28_DrawFullRect(0, 0, 240, W, Black);
    Pmr171UiKeys_Uncover();
}

/* owner-asks part 2: the model question at start-up (rfp_board.h). When the saved model names another
 * radio and setting 671 is not answered (Pmr171Expander_ModelAsk), a page of its own asks whether this
 * is a PMR-171, with the model read; on No, whether to allow TX at the user's own risk. The knob moves
 * between Yes and No, MENU or the knob's press answers (as in the lists), every other key waits. Both
 * start on No, so two presses leave it receive only. The answer goes to setting 671 through the
 * Settings row (row_set), which applies it at once (Pmr171Expander_ApplyAnswer). Asked once a start. */
static uint8_t ma_q;    /* 0 none up, 1 the PMR-171 question, 2 the TX question */
static uint8_t ma_no;   /* the pick: 1 No, 0 Yes */
static bool ma_done;
#define MA_KEYS_Y 128   /* the Yes and No keys, 34 rows each, 6 apart */

static void ma_keys_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg), dim = col(c->dim), on = col(c->strip);
    fu_key_box(MA_KEYS_Y, "Yes", !ma_no, ma_no ? dim : fg, ma_no ? bg : on);
    fu_key_box(MA_KEYS_Y + 40, "No", ma_no, ma_no ? fg : dim, ma_no ? on : bg);
}

static void ma_page_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg);
    rect(0, 0, W, 240, bg);
    if (ma_q == 1)
    {
        const char *n = st_model_name(pmr171_board_in.saved_model);
        char t[48];
        snprintf(t, sizeof t, "Its saved model reads: %s", n ? n : "unknown");
        fu_centre(30, "Is this radio a PMR-171?", fg, bg, F17B);
        fu_centre(64, t, fg, bg, F11);
        fu_centre(84, "Yes runs it as a PMR-171.", fg, bg, F11);
        fu_centre(104, "No asks about TX next.", fg, bg, F11);
    }
    else
    {
        fu_centre(30, "TX on this model is untested.", fg, bg, F17B);
        fu_centre(56, "Enable TX at your own risk?", fg, bg, F17B);
        fu_centre(84, "Yes: TX under every usual rule.", fg, bg, F11);
        fu_centre(104, "No: receive only.", fg, bg, F11);
    }
    ma_keys_draw();
    fu_centre(228, "Turn the knob, press it or MENU", col(c->dim), bg, F11);
}

static void ma_answer(void)
{
    if (ma_q == 1 && ma_no)
    {
        ma_q = 2;
        banded(0, 240, ma_page_draw);
        return;
    }
    const int32_t v = ma_q == 1 ? RFP_ASK_IS171 : ma_no ? RFP_ASK_RXONLY : RFP_ASK_OWNRISK;
    if (row_set(NULL, ST_R_MODEL_ASK, v) != 0)
        return;   /* refused (TX on or asked for): the question stays */
    ma_q = 0;
    Pmr171UiApps_Restore();
}

static void ma_open(void)
{
    ma_done = true;
    ma_q = 1;
    ma_no = 1;
    UiDriver_LcdBlankingStartTimer();   /* a dark screen lights, so the question is seen */
    Pmr171MainView_Hide(true);
    if (C() != NULL)
        banded(0, 240, ma_page_draw);
}

/* The FT8 tile (app-ft8): the mode and dial before it, put back when FT8 ends (firmware/uiapps ua_ft8_end) */
static ua_ft8_t ft8t;
static bool ft8_open(void)
{
    const unsigned m = Pmr171ModeKey_Now();
    const uint32_t hz = df.tune_new;
    if (!Pmr171ModeKey_Set(UK_MD_FT8))
        return false;   /* sending or tuning */
    const uint32_t dial = uk_ft8_dial(hz);   /* the band's FT8 dial; none leaves it */
    if (dial && dial != df.tune_new)
    {
        df.tune_new = dial;
        UiDriver_FrequencyUpdateLOandDisplay(true);
    }
    ua_ft8_begin(&ft8t, m, hz, df.tune_new);
    return true;
}
/* The TEXT tile (app-text): the last text mode heard (CW, RTTY or PSK31; CW when none) and its text screen,
 * the dial kept; put back as FT8's is (ft8_back) */
static uint8_t last_text = UK_MD_CW;
static bool text_open(void)
{
    const unsigned m = Pmr171ModeKey_Now(), to = ua_text_mode(last_text);
    if (!Pmr171ModeKey_Set(to))
        return false;   /* sending or tuning */
    ua_text_begin(&ft8t, to, m, df.tune_new);
    return true;
}
/* FT8 (or TEXT's mode) ends at the apps (MENU held) or a mode change; while sending or tuning, after it */
static void ft8_back(bool apps)
{
    if (!ft8t.on || ts.tune || ts.txrx_mode != TRX_MODE_RX)
        return;
    const unsigned now = Pmr171ModeKey_Now();
    if (!apps && now == ft8t.to)
        return;
    unsigned m;
    uint32_t hz;
    if (!ua_ft8_end(&ft8t, now, df.tune_new, &m, &hz))
        return;
    if (m < UK_MODES)
        (void)Pmr171ModeKey_Set(m);
    if (hz)
    {
        df.tune_new = hz;
        UiDriver_FrequencyUpdateLOandDisplay(true);
    }
}
bool Pmr171UiApps_Up(void) { return up || fu_up || ma_q || rs_up; }   /* store-v3: the model question and Reset store's */
bool Pmr171UiApps_Linked(void) { return up && !fu_up && !ma_q && s.view == UA_V_LINKED; }   /* encoder-fix: the knob tunes from it */
/* store-v2-fix-4 1: SET's Reset store row (only while the store is closed) asks this, a page like the
 * firmware update's over the Settings page. A short RIGHT says yes: Pmr171Chan_ResetStore (sectors 12
 * and 13 only; refused in TX), then the restart, whose boot migrates from 10-11. Any other key, or
 * 30 s, says no: the page back, nothing changed. A link's keys are dropped while it is up (the key
 * loop in pmr171_uikeys_glue.c, as for the firmware update's); Restore and home() say no. */
static uint32_t rs_ms;
static unsigned rs_secs;
static unsigned rs_left_now(void)
{
    const uint32_t gone = HAL_GetTick() - rs_ms;
    return gone >= FU_TIMEOUT_MS ? 0u : (unsigned)((FU_TIMEOUT_MS - gone + 999u) / 1000u);
}
static void rs_left_draw(void)
{
    const mv_colours_t *c = C();
    char t[48];
    rect(0, FU_LEFT_Y, W, 240 - FU_LEFT_Y, col(c->bg));
    snprintf(t, sizeof t, FU_LEFT_FMT, rs_secs);
    fu_centre(228, t, col(c->dim), col(c->bg), F11);
}
static void rs_page_draw(void)
{
    const mv_colours_t *c = C();
    const uint16_t bg = col(c->bg), fg = col(c->fg);
    rect(0, 0, W, FU_LEFT_Y, bg);
    fu_centre(30, ua_rs_title, fg, bg, F17B);
    for (unsigned i = 0; i < UA_RS_LINES; i++) { fu_centre(62 + 20 * (int)i, ua_rs_lines[i], fg, bg, F11); }
    fu_key_box(128, ua_rs_yes, true, fg, col(c->strip));
    fu_key_box(168, fu_no, false, fg, col(c->strip));
    rs_left_draw();
}
static void rs_going_draw(void)
{
    const mv_colours_t *c = C();
    rect(0, 0, W, 240, col(c->bg));
    fu_centre(120, ua_rs_going, col(c->fg), col(c->bg), F17B);
}
static void rs_ask(void)
{
    rs_up = true;
    rs_ms = HAL_GetTick();
    rs_secs = rs_left_now();
    UiDriver_LcdBlankingStartTimer();   /* a dark screen lights, so the question is seen */
    if (C() != NULL)
        banded(0, 240, rs_page_draw);
}
static void rs_answer(bool yes)
{
    rs_up = false;
    if (yes && Pmr171Chan_ResetStore())
    {
        if (C() != NULL)
            banded(0, 240, rs_going_draw);
        Pmr171Chan_Restart();   /* no return on the radio */
        return;
    }
    if (yes)
        s.msg = ua_rs_refused;
    draw();
}
bool Pmr171UiApps_ResetStoreUp(void) { return rs_up; }


void Pmr171UiApps_Open(void)
{
    init_once();
    if (C() == NULL)
        return;
    ua_open_apps(&s);
    cover();
}

bool Pmr171UiApps_Key(unsigned key, bool is_long, int arg)
{
    init_once();
    if (ts.lcd_blanking_flag)
    {
        UiDriver_LcdBlankingStartTimer();   /* the first key only wakes the screen */
        return false;
    }
    UiDriver_LcdBlankingStartTimer();
    if (ma_q)   /* the model question: the knob picks, MENU or its press answers */
    {
        if (key == UK_TURN && arg != 0) { ma_no = arg > 0; banded(MA_KEYS_Y, 74, ma_keys_draw); }
        else if ((key == UK_ENC || key == UK_MENU) && !is_long) { ma_answer(); }
        return false;
    }
    if (rs_up)   /* Reset store's question: a short RIGHT yes, any other key no */
    {
        rs_answer(key == UK_LR && !is_long && arg > 0);
        return false;
    }
    s.store_closed = (uint8_t)Pmr171Chan_Closed();
    const uint8_t was = s.app, vwas = s.view;
    if (s.view == UA_V_APRS) aprs_read();   /* the counts the keys hold the pick to */
    const ua_out_t o = ua_press(&s, key, is_long, arg, &io);
    if (s.view == UA_V_ABOUT) ab_t0 = HAL_GetTick();   /* about-scroll: a key starts the picked line's scroll again */
    if (s.view == UA_V_FM && vwas != UA_V_FM)   /* RADIO: the chip on; its screen says why when it can't */
    {
        fm_mine = 1;
        if (!pmr171_fm_open) (void)Pmr171Fm_Open();
    }
    fm_leave();
    if (s.view == UA_V_MUSIC && vwas != UA_V_MUSIC)   /* MUSIC: Bluetooth audio on; its screen says why when it can't */
    {
        mu_mine = 1;
        mu_on();
    }
    mu_leave();
    if (s.view == UA_V_KEYS && vwas != UA_V_KEYS)
        ks_open(&kscr, Pmr171Crypt_Io());
    else if (s.view != UA_V_KEYS && vwas == UA_V_KEYS)
        ks_leave(&kscr);
    s.keys_page = kscr.page;
    if (o.tx)
    {
        /* the key's job transmits: nothing was done, the bottom line says so */
    }
    if (o.act != UA_A_ACT)
        act_armed = 0xFFFFu;   /* settings-g11: any other key takes the question back */
    switch (o.act)
    {
    case UA_A_DRAW:   draw(); break;
    case UA_A_ACT: {   /* settings-g11: SET's action rows; one that replaces channels asks once more */
        const unsigned r = (unsigned)o.arg;
#ifdef PMR171_CAT
        if (r == ST_R_SAT_GO)   /* UHSDR's SAT LIST DEFLT: the set shown, on the dial's frequency */
        {
            if (Pmr171Sat_Count()) { Pmr171Sat_Pick(sat_row); s.msg = m_track; } else s.msg = m_nosat;
        }
        else if (r == ST_R_CHAN_IMPORT || r == ST_R_CHAN_SETS)
        {
            if (ts.txrx_mode == TRX_MODE_TX || ts.ptt_req) { s.msg = busy; act_armed = 0xFFFFu; }
            else if (act_armed != r) { act_armed = (uint16_t)r; s.msg = m_again; }
            else
            {
                act_armed = 0xFFFFu;
                s.msg = m_working; draw();
                s.msg = (r == ST_R_CHAN_IMPORT ? Pmr171Chan_ImportStock() : Pmr171Chan_LoadSets()) ? m_done : m_failed;
            }
        }
#else
        (void)r;
#endif
        draw();
        break;
    }
    case UA_A_SEL:    tile((unsigned)o.arg % UA_PER_PAGE); tile(ua_slot_of(s.app) % UA_PER_PAGE); (void)was; apps_bottom(); break;
    case UA_A_ROW:
    {
        const uint32_t c0 = us_start();
        sp_load();
        if (set_scroll()) { set_rows(); }
        else if (set_page()) { sp_row((unsigned)o.arg); sp_row(s.row); }
        else { sg_row((unsigned)o.arg); sg_row(s.group); }
        set_help();
        us_end(c0, false);
        break;
    }
    case UA_A_VALUE:
        sp_load();
        sp_row((unsigned)o.arg);
        if ((unsigned)o.arg < sp_n && sp_idx[o.arg] == ST_R_TXRANGE)   /* Region's text follows TX range (review finding 5) */
            for (unsigned j = 0; j < sp_n; j++)
                if (sp_idx[j] == ST_R_REGION)
                    sp_row(j);
        set_help();
        break;
    case UA_A_MARKER: swr_graph(); break;
    case UA_A_KEYS:   keys_apply(ks_press(&kscr, key, is_long, arg, HAL_GetTick(), Pmr171Crypt_Io())); break;
    case UA_A_HOME:   home(); return false;
    case UA_A_PASS:   home(); return true;
    case UA_A_FWUPDATE: {  /* SET's firmware update row: the confirm, or why not on the bottom line */
        uint8_t why = 0;
        fu_from_set = true;   /* the page says who asked */
        const uint8_t a = Pmr171Update_Request(&why);
        fu_from_set = false;
        if (a == FU_REFUSED) { s.msg = fu_why_text(why); draw(); }
        if (a == FU_OK) { return false; }   /* the page is up: no key line over it */
        break;
    }
    case UA_A_RESETSTORE: rs_ask(); return false;   /* store-v2-fix-4: the question over the page */
    case UA_A_CW_PANEL:    /* SET's CW keyer row: the CW keyer panel over the home screen */
        home();
        Pmr171UiKeys_OpenPanel(UK_P_CW);
        return false;
    case UA_A_FT8:   /* the FT8 tile: FT8 and the band's FT8 dial; the modes glue opens FT8's screen */
        if (!ft8_open())
        {
            s.view = UA_V_APPS;
            s.msg = "Not while sending or tuning";
            draw();
            break;
        }
        home();
        return false;
    case UA_A_TEXT:   /* the TEXT tile: the last text mode; the modes glue opens its text screen */
        if (!text_open())
        {
            s.view = UA_V_APPS;
            s.msg = "Not while sending or tuning";
            draw();
            break;
        }
        home();
        return false;
    case UA_A_ALLOW: case UA_A_REFUSE:
#if defined(PMR171_CAT)
        if (Pmr171Oproto_PanelKey(o.act == UA_A_ALLOW) == 0)
#endif
            s.msg = "Nothing waiting: no link asks, none in control";
        links_read();
        draw();
        break;
    case UA_A_MSG:
#ifndef PMR171_RX_ONLY
        if (o.tx && s.view == UA_V_SWR)   /* MENU: one sweep, DOT: live; either stops a running one */
        {
            s.msg = Pmr171SwrSweep_Start(s.band_lo, s.band_hi, o.arg == 1);
            draw_swr();
            break;
        }
#endif
        if (refused)
            s.msg = refused;
        break;
    case UA_A_ACALL:  if (!Pmr171Acall_Ui((int)o.arg, s.acl_row)) s.acl_edit = 0; banded(16, 208, acall_body); break;
    case UA_A_MUSIC: {   /* MUSIC: the press turns Bluetooth audio on or off, the knob its volume */
        const mu_cmd_t c = mu_unpack(o.arg);
        if (c.op == MU_OP_TOGGLE)
        {
            if (Pmr171Audio_MusicOn())
            {
                mu_err = Pmr171Audio_Music(0) < 0 ? MU_E_ROUTE : MU_E_NONE;   /* the owner's off: no end shown */
                pmr171_music_end = MU_END_NONE;
            }
            else
                mu_on();
        }
        else if (c.op == MU_OP_VOL && mu_vol_known(Pmr171Bt_Family()))
            pmr171_bt_music_vol = mu_vol_step(pmr171_bt_music_vol, c.val);   /* the bt glue's poll sends it */
        mu_read();
        banded(16, 208, mu_body);
        break;
    }
    case UA_A_FM: {   /* RADIO: a key's change to the saved values, then to the chip */
        fa_saved_t sv;
        const fa_cmd_t c = fa_unpack(o.arg);
        fm_saved(&sv);
        const unsigned d = fa_apply(&sv, c, fm_msg, sizeof fm_msg);
        memcpy(pmr171_fm_presets, sv.preset, sizeof sv.preset);
        if (d & FA_DO_TUNE) Pmr171Fm_SetFreq(sv.freq);
        if (d & FA_DO_VOL) Pmr171Fm_SetVol(sv.vol);
        if (d & FA_DO_SEEK) Pmr171Fm_Seek(c.val > 0);
        if (d & FA_DO_MSG) s.msg = fm_msg;
        fm_read();
        banded(16, 208, fm_body);
        break;
    }
    case UA_A_HOP:   /* HFSS: the Hop row changed as the menu changes it; a refused start says why on the bottom line */
        s.msg = Pmr171Hop_Ui(o.arg);
        hop_read();
        banded(16, 208, hop_body);
        break;
    default: break;
    }
    if (s.view != UA_V_NONE && s.view != UA_V_LINKED)
    {
        bottom_on = true;
        bottom_ms = UK_BAR_MS;
        bottom_keys();
    }
    return false;
}

void Pmr171UiApps_Poll(bool home_free)
{
    init_once();
    ft8_back(up);
    {
        const unsigned m = Pmr171ModeKey_Now();
        if (ua_text_mode(m) == m)
            last_text = (uint8_t)m;   /* the TEXT tile's mode */
    }
    Pmr171Update_Poll();   /* the confirm's 30 s */
    const uint32_t now = HAL_GetTick(), dt = now - last_ms;
    last_ms = now;
    if (fu_up)   /* the update question: only its seconds line draws */
    {
        const unsigned left = fu_left_now();
        if (left != fu_secs) { fu_secs = left; banded(FU_LEFT_Y, 240 - FU_LEFT_Y, fu_left_draw); }
        return;
    }
    if (!ma_done && home_free && Pmr171Expander_ModelAsk())
        ma_open();   /* owner-asks: the model question, once a start */
    if (ma_q)
        return;   /* nothing behind it draws */
    if (rs_up)   /* Reset store's question: its seconds line, no by itself at 30 s */
    {
        const unsigned left = rs_left_now();
        if (left == 0) { rs_answer(false); return; }
        if (left != rs_secs) { rs_secs = left; banded(FU_LEFT_Y, 240 - FU_LEFT_Y, rs_left_draw); }
        return;
    }
    if (bottom_on)
    {
        bottom_ms = dt >= bottom_ms ? 0 : bottom_ms - dt;
        if (bottom_ms == 0)
        {
            const bool had = s.msg != NULL;
            bottom_on = false;
            s.msg = NULL;
            refused = NULL;
            if (up && s.view != UA_V_NONE)
            {
                if (had && (s.view == UA_V_SET || s.view == UA_V_SETPAGE)) set_help();
                if (pmr171_key_labels) bottom_keys(); else bar_clear();
            }
        }
    }
    if (up && s.view == UA_V_ABOUT)
        about_poll(now);
    if (up && s.view == UA_V_KEYS)   /* the entry's multi-tap letter, or a PBKDF2 slice */
    {
        const int r = ks_poll(&kscr, KS_SLICE, now, Pmr171Crypt_Io());
        if (r != KS_A_NONE)
            keys_apply(r);
        if (r == KS_A_DRAW)
        {
            bottom_on = true;
            bottom_ms = UK_BAR_MS;
            bottom_keys();
        }
    }
    if (now - links_ms < 250u)
        return;
    links_ms = now;
    const ua_links_t was = links;
    links_read();
    const bool changed = memcmp(&was, &links, sizeof links) != 0;
    if (up && s.view == UA_V_GPS && now - gps_ms >= 1000u)   /* the GPS screen, once a second */
    {
        gps_read();
        banded(16, 208, gps_body);
    }
    if (up && s.view == UA_V_APRS && now - ap_ms >= 1000u)   /* APRS: a station or message filed, or the ages every 10 s */
    {
        const uint32_t was = ap_changes;
        aprs_read();
        if (ap_changes != was || now - ap_drawn >= 10000u)
            banded(16, 208, aprs_body);
    }
    if (Pmr171Acall_Poll(up && s.view == UA_V_ACALL) && up && s.view == UA_V_ACALL)   /* acall: the run, and its line */
        banded(16, 208, acall_body);
    fm_leave();
    mu_leave();
    if (up && s.view == UA_V_MUSIC && now - mu_ms >= 500u)   /* MUSIC: the link and an end, twice a second */
    {
        mu_read();
        banded(16, 208, mu_body);
    }
    if (up && s.view == UA_V_FM && now - fm_ms >= 500u)   /* RADIO: the signal, stereo and a seek's station, twice a second */
    {
        fm_read();
        banded(16, 208, fm_body);
    }
    if (up && s.view == UA_V_HOP && now - hop_ms >= 500u)   /* the HFSS screen: sync and the current hop, twice a second */
    {
        hop_read();
        banded(16, 208, hop_body);
    }
    if (Pmr171SwrSweep_TakeChanged() && up && s.view == UA_V_SWR)
        draw_swr();
    if (up && s.view == UA_V_LINKS && changed)
        draw_links();
    if (lv_stage.row >= 0)
    {   /* linked-off: one band of the linked view's page, or of its close, this pass */
        const uint32_t t0 = HAL_GetTick();
        const bool clear = lv_stage.clear != 0;
        int y = 0, h = 0;
        const int r = ua_stage_step(&lv_stage, (int)UiLcdHy28_BandRows(), 240, &y, &h);
        if (r == 1 && !clear) { banded(y, h, draw_page); }
        else if (r == 1) { UiLcdHy28_DrawFullRect(0, (uint16_t)y, (uint16_t)h, W, Black); }
        else if (r == 2 && !clear) { bottom_on = true; bottom_ms = UK_BAR_MS; bottom_keys(); }   /* the key line for its first 5 s, as cover() */
        else if (r == 2) { Pmr171MainView_Hide(false); Pmr171UiKeys_Uncover(); }   /* the main view back, as home() */
#if defined(PMR171_CAT)
        const uint32_t d = HAL_GetTick() - t0;
        if (d > pmr171_linkdiag.max_lv_step_ms) { pmr171_linkdiag.max_lv_step_ms = d; }
        if (!clear) { pmr171_linkdiag.lv_page_ms += d; }
        else if (r == 1) { pmr171_linkdiag.lv_clear_ms += d; }
        else { pmr171_linkdiag.lv_uncover_ms = d; }
#else
        (void)t0;
#endif
        return;   /* the rest of the poll the next pass */
    }
    if (up && s.view == UA_V_LINKED && (uint32_t)df.tune_new != linked_hz)
        linked_freq();
    if (up && s.view == UA_V_LINKED && (Pmr171MainView_SCount() != linked_s || ts.rx_gain[RX_AUDIO_SPKR].value != linked_af))
        linked_meters();
    if (up && s.view != UA_V_NONE)
    {
        clock_draw_if(false);   /* once a second: the clock's seconds, and the volts as they change */
    }
    if ((up && s.view == UA_V_LINKED) || (!up && home_free))
    {
        if (ua_linked_poll(&s, &links, pmr171_linked_view))
        {
            if (s.view == UA_V_LINKED) cover_linked(); else home();
        }
    }
}

void Pmr171UiApps_LocalTime(uint8_t* h, uint8_t* m)
{
    st_local_hm(st_zone_q(pmr171_tz, pmr171_dst), h, m);
}

/* dead-keys: long 1-4 on the main screen: A-CALL opens as its tile does and starts the slot as its
 * own key does (Pmr171Acall_Ui): its TX check, and its state line says why when it is refused. */
void Pmr171UiApps_AcallSlot(unsigned slot)
{
    init_once();
    if (C() == NULL || slot >= 8u || ua_open_kind(&s, UA_K_ACALL) != 0)
        return;
    cover();
    (void)Pmr171Acall_Ui((int)(UA_ACL_SEND + slot), s.acl_row);
    banded(16, 208, acall_body);
}

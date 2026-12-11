/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the PMR-171 CAT protocol on top of UHSDR.
 * See pmr171_cat_glue.h.  The radio-side calls follow what the FT-817
 * emulation in drivers/cat/cat_driver.c does, so TX goes through the same
 * RadioManagement_Request_TxOn()/_TxOff() path and the same checks.
 */
#include "uhsdr_board.h"
#include "codec.h"   /* Codec_VolumeLineOut: HVOL (dead-settings) */
#include "pmr171_chanui_glue.h"
#include "pmr171_cat_glue.h"
#include "pmr171_cwtext_glue.h"
#include "pmr171_fm_glue.h"
#include "pmr171_compass_glue.h"
#ifdef PMR171_BOARD
#include "pmr171_lights_glue.h"
#endif
#include "pmr171_txpolicy_glue.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "audio_driver.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "ui_spectrum.h"
#include "audio_nr.h"
#include "audio_agc.h"
#include "pmr171_pll_glue.h"
#include "pmr171_rfpath_glue.h"
#include "rxpanel.h"
#include "cwpanel.h"
#include "cw_gen.h"
#include "cw_decoder.h"
#include "softdds.h"
#include "audio_filter.h"
#include "uhsdr_rtc.h"
#include "uikeys.h"               /* UK_MENU_*, UK_RX_STEP_HZ */
#include "settings.h"             /* ST_R_SPEC_SPEED */
#include "pmr171_menu_glue.h"
#include "pmr171_uikeys_glue.h"
#include "pmr171_uiapps_glue.h"
#include "mainview.h"             /* mv_disp_by_spec */
#include "pmr171_tuner_glue.h"
#include <string.h>

/* UHSDR's bool is an int typedef (uhsdr_types.h); the portable modules use
 * <stdbool.h>, which redefines bool as _Bool from here on.  The cat_driver.h
 * exports below keep UHSDR's type. */
typedef bool uhsdr_bool;

/* UHSDR's FT-817 driver, built beside this glue under its own prefix (pmr171_ft817.c). */
int        Ft817Cat_InterfaceBufferAddData(uint8_t c);
void       Ft817Cat_HandleProtocol(void);
uhsdr_bool Ft817Cat_CloneOutStart(void);
uhsdr_bool Ft817Cat_CloneInStart(void);
uhsdr_bool Ft817Cat_CatPttActive(void);

#include "cat_dispatch.h"
#include "cat_status.h"
#include "channel_manager.h"
#ifdef PMR171_BOARD
#include "pmr171_uart_glue.h"
#include "pmr171_oproto_glue.h"
#include "pmr171_crypt_glue.h"
#include "pmr171_bt_glue.h"
#include "pmr171_nor_glue.h"   /* the SPI NOR, read only */
#include "pmr171_hop_glue.h"   /* Pmr171Hop_Cat: CAT 0x49 */
uhsdr_bool Ft817Cat_Cloning(void);
#endif

/* ---- USB receive ring: written by the CDC interrupt, read by the main loop */
#define PMR171_RX_SIZE 512u
static volatile uint8_t  rx_buf[PMR171_RX_SIZE];
static volatile uint32_t rx_head, rx_tail;

static struct cat_ctx ctx;
static bool inited, was_connected, cat_ptt_active;

/* A PMR-171 frame is open: set by the USB interrupt on an A5 A5 packet, cleared by
 * the main loop once the ring is drained and the parser holds no partial frame
 * (the frame ended, or the parser dropped it).  While it is open every packet goes
 * to firmware/cat, so a frame split across packets is kept whole.  Better than the
 * stock, which sorts each packet on its own first two bytes and so sends a split
 * frame's tail to its other CAT path. */
static volatile bool pmr_open;

/* The link UHSDR's FT-817 driver last took bytes from: its replies go there. */
static volatile uint8_t ft817_port = CAT_IF_USB;
struct pmr171_ft817_link pmr171_ft817_link;
static int ft817_put(enum cat_iface port, uint8_t c)
{
    ft817_port = (uint8_t)port;
    return Ft817Cat_InterfaceBufferAddData(c);
}
static uint32_t pmr_last_ms;           /* main loop: when the open frame last grew */
#define PMR171_FRAME_IDLE_MS 500u      /* a partial frame idle this long is dropped */

CatInterfaceState CatDriver_GetInterfaceState(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED ? CAT_CONNECTED : CAT_DISCONNECTED;
}

/* USB interrupt.  No room left returns 0 (byte dropped). */
static int pmr_ring_put(uint8_t c)
{
    uint32_t next = (rx_head + 1) % PMR171_RX_SIZE;
    if (next == rx_tail)
        return 0;
    rx_buf[rx_head] = c;
    rx_head = next;
    return 1;
}

/* USB interrupt: one CDC OUT packet, sorted by its first two bytes as the stock
 * does.  The stock's "--" packets (a text path not traced yet) go to the FT-817
 * driver with every other packet. */
void Pmr171Cat_UsbReceive(const uint8_t *buf, uint32_t len)
{
    if (len == 0)
        return;
#ifdef PMR171_BOARD
    /* the open protocol first (C3 5A, or one of its frames open); never during
     * FT-817 clone mode, whose raw image bytes may start a packet with C3 5A */
    if (!pmr_open && !Ft817Cat_Cloning() && Pmr171Oproto_UsbReceive(buf, len))
        return;
#endif
    if (pmr_open || (len >= 2 && buf[0] == 0xA5 && buf[1] == 0xA5)) {
        pmr_open = true;
        for (uint32_t i = 0; i < len; i++)
            (void)pmr_ring_put(buf[i]);
    } else {
        for (uint32_t i = 0; i < len; i++)
            (void)ft817_put(CAT_IF_USB, buf[i]);
    }
}

/* One byte, as a one-byte packet. */
int CatDriver_InterfaceBufferAddData(uint8_t c)
{
    if (pmr_open)
        return pmr_ring_put(c);
    return ft817_put(CAT_IF_USB, c);
}

static void glue_send(enum cat_iface iface, const uint8_t *frame, size_t len)
{
    if (len == 0 || len > 0xFFFFu)
        return;
#ifdef PMR171_BOARD
    if (iface == CAT_IF_RS232) {
        (void)Pmr171Uart_Send(frame, (uint32_t)len);   /* queued, never waits */
        return;
    }
    if (iface == CAT_IF_BT) {
        (void)Pmr171Bt_Send(frame, (uint32_t)len);     /* USART1, never waits */
        return;
    }
#endif
    if (iface != CAT_IF_USB)
        return;
    if (CatDriver_GetInterfaceState() == CAT_CONNECTED)
        CDC_Transmit_FS((uint8_t *)frame, (uint16_t)len);
}

/* ---- helpers --------------------------------------------------------------- */
/* Same correction as the FT-817 emulation: in digital IQ output mode the host
 * sees the real tune frequency, not the translated one. */
static uint32_t freq_delta(void)
{
    if (ts.xlat == 0 && ts.tx_audio_source == TX_AUDIO_DIGIQ)
        return (uint32_t)AudioDriver_GetTranslateFreq();
    return 0;
}

static void sandbox_note(void)
{
    if (ts.flags1 & FLAGS1_CAT_IN_SANDBOX)
        ts.cat_band_index = ts.band->band_mode;
}

static VfoReg *other_vfo(void)
{
    return &vfo[is_vfo_b() ? VFO_A : VFO_B].band[ts.band->band_mode];
}

/* cat-modes: UHSDR's demod mode as the mode rule CAT and the link share (cat_dispatch.h); SAM is AM,
 * and a mode none of these is CAT_RM_COUNT (read back as USB; any set moves it). */
void Pmr171Cat_ModeNow(uint8_t dmod, struct cat_rsel *s)
{
    s->cw_lsb = ts.cw_lsb;
    s->digi_lsb = ts.digi_lsb;
    switch (dmod) {
    case DEMOD_USB:  s->mode = CAT_RM_USB;  break;
    case DEMOD_LSB:  s->mode = CAT_RM_LSB;  break;
    case DEMOD_CW:   s->mode = CAT_RM_CW;   break;
    case DEMOD_AM:
    case DEMOD_SAM:  s->mode = CAT_RM_AM;   break;
    case DEMOD_FM:   s->mode = CAT_RM_FM;   break;
    case DEMOD_DIGI: s->mode = CAT_RM_DIGI; break;
    default:         s->mode = CAT_RM_COUNT; break;
    }
}

uint8_t Pmr171Cat_ModeDemod(uint8_t rm)
{
    static const uint8_t d[CAT_RM_COUNT] = { DEMOD_LSB, DEMOD_USB, DEMOD_CW, DEMOD_AM, DEMOD_FM, DEMOD_DIGI };
    return rm < CAT_RM_COUNT ? d[rm] : DEMOD_USB;
}

static uint8_t mode_to_cat(uint8_t dmod)
{
    struct cat_rsel s;
    Pmr171Cat_ModeNow(dmod, &s);
    return cat_rsel_to_cat(&s);
}

/* The mode a set leaves: 1 when it moved.  Plain DIGI, no codec, unless a DIGI mode is on already. */
int Pmr171Cat_ModeApply(const struct cat_rsel *want, int digi_named)
{
    struct cat_rsel now, w = *want;
    Pmr171Cat_ModeNow(ts.dmod_mode, &now);
    const int en = RadioManagement_IsApplicableDemodMode(Pmr171Cat_ModeDemod(w.mode)); // CW, DIGI: UHSDR's enable; DIGI under the LSB/USB auto-select sets ts.digi_lsb by the frequency
    if (digi_named)
        ts.digi_lsb = now.digi_lsb;   /* the link names DIGI's side: no auto side */
    else
        w.digi_lsb = ts.digi_lsb;     /* CAT names none: the auto side, as before cat-modes */
    if (!cat_rsel_set(&now, &w, en, ts.iq_freq_mode != FREQ_IQ_CONV_MODE_OFF)) // tx-vu-2: FM needs the I/Q shift
        return 0;
    const uint8_t d = Pmr171Cat_ModeDemod(now.mode);
    if (d == DEMOD_DIGI && ts.dmod_mode != DEMOD_DIGI)
        ts.digital_mode = DigitalMode_None;
    ts.cw_lsb = now.cw_lsb;
    ts.digi_lsb = now.digi_lsb;
    RadioManagement_SetDemodMode(d);
    return 1;
}

/* ---- struct cat_radio_ops ---------------------------------------------- */
static void glue_set_freq(uint32_t a_hz, uint32_t b_hz)
{
    const bool on_b = is_vfo_b();
    const uint32_t act = on_b ? b_hz : a_hz, oth = on_b ? a_hz : b_hz;

    if (ts.txrx_mode == TRX_MODE_TX)
        return;   /* review-fixes: never in TX, as the link's STATE_SET (the dispatcher drops it too) */
    if (act) {
        const uint32_t f = act - freq_delta();
        if (f != df.tune_new) {
            if (ts.flags1 & FLAGS1_CAT_IN_SANDBOX) {
                sandbox_note();
                df.tune_new = f;          /* applied by the main loop; the sandbox keeps the band memory out */
            } else
                Pmr171UiKeys_TuneBand(f); /* dial-fix-2: as the link's STATE_SET, the band memory moves with the frequency */
        }
    }
    if (oth)
        other_vfo()->dial_value = oth;    /* dial-fix-2: after the band move, the new band's other VFO */
}

static void glue_set_mode(uint8_t a_mode, uint8_t b_mode)
{
    const bool on_b = is_vfo_b();
    struct cat_rsel s;

    if (ts.txrx_mode == TRX_MODE_TX)
        return;   /* tx-vu-2: no mode change in TX, as the link's SET and the Mode key (the dispatcher drops it too) */
    Pmr171Cat_ModeNow(other_vfo()->decod_mode, &s);
    if (cat_rsel_from_cat(on_b ? a_mode : b_mode, &s))
        other_vfo()->decod_mode = Pmr171Cat_ModeDemod(s.mode);

    Pmr171Cat_ModeNow(ts.dmod_mode, &s);   /* cat-modes: the link's rule (cat_mode_applies), AM included */
    if (cat_rsel_from_cat(on_b ? b_mode : a_mode, &s) && Pmr171Cat_ModeApply(&s, 0)) {
        sandbox_note();
        UiDriver_UpdateDisplayAfterParamChange();
    }
}

/* Same as CatDriver_CatEnableTX() in the FT-817 driver. */
static void glue_set_ptt(bool tx)
{
    if (tx) {
        if (!cat_ptt_active)
            Pmr171Ptt_Press();                /* CAT's PTT stops any automatic send first */
        if (RadioManagement_IsTxDisabled() == false) {
            RadioManagement_Request_TxOnCat();   /* the stock's PTT source 2 (keyup-exp-2) */
            cat_ptt_active = true;
        }
    } else {
        cat_ptt_active = false;
        RadioManagement_Request_TxOff();
    }
}

static void glue_select_vfo(bool want_b)
{
    if (ts.txrx_mode == TRX_MODE_TX)
        return;   /* tx-vu-3: no VFO swap in TX (the dispatcher drops it too); UiAction_ToggleVfoAB refuses it as well */
    if (want_b != is_vfo_b())
        UiAction_ToggleVfoAB();
}


static void glue_set_split(bool on)
{
    if (ts.txrx_mode == TRX_MODE_TX)
        return;   /* tx-vu-3: no split change in TX: it would move the TX frequency with no TX check */
    if (on != is_splitmode())
        UiDriver_SetSplitMode(on);
}

static power_level_t percent_to_level(int32_t pct)
{
    if (pct >= 90) return PA_LEVEL_FULL;
    if (pct >= 60) return PA_LEVEL_HIGH;
    if (pct >= 30) return PA_LEVEL_MEDIUM;
    if (pct >= 10) return PA_LEVEL_LOW;
    return PA_LEVEL_MINIMAL;
}

static const rxp_row_t *rx_row(void)
{
    return rxp_row(pmr171_rfpath_model, RXP_ANY);
}

/* A receive panel control's value (firmware/rxpanel, already in its range) on the
 * UHSDR field rx-panels names, applied as UHSDR's own menu or encoder applies it.
 * UHSDR's menus keep their own ranges. */
static void glue_rx_ctl(rxp_ctl_t c, int32_t f)
{
    switch (c) {
    case RXP_RFG:  Pmr171Pll_SetGain((uint8_t)f); break;
    case RXP_AMP:  /* B narrows RFG to 0-48: clip it, then resend the gain word */
        pmr171_ab = (uint8_t)f;
        Pmr171Pll_SetGain((uint8_t)rxp_clamp(rx_row(), RXP_RFG, pmr171_ab, pmr171_rfg));
        break;
    case RXP_IFG:  /* UHSDR's AGC threshold: set, then AudioDriver_AgcWdsp_Set */
        agc_wdsp_conf.thresh = (int)f;
        AudioDriver_AgcWdsp_Set();
        break;
    case RXP_AGC:  /* UHSDR's AGC mode: switch_mode, so AGC_prep really switches */
        agc_wdsp_conf.mode = (uint8_t)f;
        agc_wdsp_conf.switch_mode = 1;
        AudioDriver_AgcWdsp_Set();
        break;
    case RXP_SQL:  ts.fm_sql_threshold = (uint8_t)f; break;
    case RXP_NR:   /* UHSDR's NR strength: the alpha only, while NR is on */
        ts.dsp.nr_strength = (uint8_t)f;
        if (ts.dsp.active & DSP_NR_ENABLE)
            nr_params.alpha = 0.799 + ((float32_t)ts.dsp.nr_strength / 1000.0);
        break;
    case RXP_NB:   /* read by the blanker each block, as the encoder sets it */
        ts.dsp.nb_setting = (uint8_t)f;
        break;
    case RXP_PEAK: ts.dsp.peak_frequency = f; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;
    case RXP_BAS:  ts.dsp.bass_gain = (int)f; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;
    case RXP_TRB:  ts.dsp.treble_gain = (int)f; AudioDriver_SetProcessingChain(ts.dmod_mode, false); break;
    case RXP_SVOL:
        ts.rx_gain[RX_AUDIO_SPKR].value = (uint8_t)(f > AUDIO_GAIN_MAX ? AUDIO_GAIN_MAX : f);
        break;
    case RXP_HVOL: pmr171_hvol = (uint8_t)f; Codec_VolumeLineOut(ts.txrx_mode); break;  /* dead-settings: register 3 now */
    default: break;
    }
}

static const cwp_row_t *cw_row(void)
{
    return cwp_row(pmr171_rfpath_model, RXP_ANY);
}

/* The CW_SET panel's KEY MODE on UHSDR's keyer mode and paddle reverse
 * (bw-cat-trace § 5a item 2): AUTO-L iambic A, AUTO-R iambic A reversed, KEY
 * straight. UHSDR's other iambic modes read as AUTO-L or AUTO-R. */
static int32_t cw_key_mode(void)
{
    if (ts.cw_keyer_mode == CW_KEYER_MODE_STRAIGHT) return CWP_KEY_KEY;
    return ts.cw_paddle_reverse ? CWP_KEY_AUTO_R : CWP_KEY_AUTO_L;
}

static uint8_t pmr171_cw33 = 1;   /* 0x33's value, 1-2: RAM only, field untraced */

/* A CW panel control's value (firmware/rxpanel/cwpanel, already in its range) on
 * UHSDR's field, applied as UHSDR applied it. */
static void glue_cw_ctl(cwp_ctl_t c, int32_t f)
{
    const bool cw = ts.dmod_mode == DEMOD_CW;
    switch (c) {
    case CWP_KEY:
        ts.cw_keyer_mode = f == CWP_KEY_KEY ? CW_KEYER_MODE_STRAIGHT : CW_KEYER_MODE_IAM_A;
        ts.cw_paddle_reverse = f == CWP_KEY_AUTO_R;
        break;
    case CWP_STG:
        ts.cw_sidetone_gain = (uint8_t)f;
        if (cw) UiDriver_RefreshEncoderDisplay();
        break;
    case CWP_STF:
        ts.cw_sidetone_freq = (uint32_t)f;
        if (cw) {
            float freq[2] = { ts.cw_sidetone_freq, 0.0 };
            softdds_configRunIQ(freq, ts.samp_rate, 0);
            UiDriver_FrequencyUpdateLOandDisplay(false);
            CwDecode_Filter_Set();
        }
        break;
    case CWP_DELAY:    ts.cw_rx_delay = (uint8_t)f; break;
    case CWP_C33:      pmr171_cw33 = (uint8_t)f; break;
    case CWP_PRACTICE: pmr171_cw_practice = (uint8_t)f; break;
    case CWP_SPEED:
        ts.cw_keyer_speed = (uint8_t)f;
        if (cw) { CwGen_SetSpeed(); UiDriver_RefreshEncoderDisplay(); }
        break;
    case CWP_DECODE:
        ts.cw_decoder_enable = (uint8_t)f;
        if (cw) UiDriver_UpdateDemodSpecificDisplayAfterParamChange();
        break;
    case CWP_THRESH:   cw_decoder_config.thresh = (uint32_t)f * 1000u; break;
    default: break;
    }
}

/* The stock's power range (0x28's scale, stepped by 0x2C): RAM only, range 0 at
 * start. Changing it moves no UHSDR setting: only the scale of the next 0x28. */
#define PMR171_PWR_RANGES 2u
static uint8_t pmr171_pwr_range;

/* Calibration values with no UHSDR field yet (bw-cat-trace § 4: ids 2-10 are
 * per-band or per-mode words not traced): kept per band in RAM, read back, used
 * by nothing and never saved. */
static int16_t pmr171_cal_ram[11][MAX_BAND_NUM];

static uint32_t cal_band(void)
{
    const uint32_t b = ts.band ? ts.band->band_mode : 0;
    return b < MAX_BAND_NUM ? b : 0;
}

/* Id 1 is the per-band TX power table: UHSDR's power factor for the band and
 * the current level's table, as UHSDR's power menu read it. */
static int32_t glue_cal_get(uint8_t id)
{
    if (id == 1)
        return ts.pwr_adj[ts.power_level == PA_LEVEL_FULL ? ADJ_FULL_POWER : ADJ_REF_PWR][cal_band()];
    return id < 11 ? pmr171_cal_ram[id][cal_band()] : 0;
}

/* RAM only, clamped as UHSDR's calibration menu clamps; UHSDR saves pwr_adj with
 * its other settings, from its own save path only. */
static void glue_cal_set(uint8_t id, int32_t v)
{
    if (id == 1) {
        const int32_t hi = RadioManagement_IsPowerFactorReduce(df.tune_old)
                         ? (int32_t)TX_POWER_FACTOR_MAX : (int32_t)(TX_POWER_FACTOR_MAX / 4);
        ts.pwr_adj[ts.power_level == PA_LEVEL_FULL ? ADJ_FULL_POWER : ADJ_REF_PWR][cal_band()] =
            (uint8_t)(v < TX_POWER_FACTOR_MIN ? TX_POWER_FACTOR_MIN : v > hi ? hi : v);
        RadioManagement_SetPowerLevel(ts.band, ts.power_level);   /* as the menu */
        return;
    }
    if (id < 11) {
        const int32_t lo = (id == 3 || id == 7) ? -100 : 0, hi = lo + 255;
        pmr171_cal_ram[id][cal_band()] = (int16_t)(v < lo ? lo : v > hi ? hi : v);
    }
}

/* Receive panel levels go through firmware/rxpanel (offsets, clamps, A/B); the
 * rest without a line here have no UHSDR mapping yet and are ignored, the way the
 * dispatcher ignores an unsupported command. 0x0F (mic) and 0x10 stay as before;
 * 0x23 and 0x24 (fields not traced) and 0x2A (UHSDR has no XIT) set nothing. */
/* The spectrum source, for CAT 0x39 and the open protocol's push (any rate:
 * it copies the current frame, never waits for a new one).  At magnify 0 the
 * 48 kHz span is rotated so the carrier sits in the middle and the DC bin (the
 * LO, off the carrier while the IF is translated) is filled: no offset, no
 * spike.  `points` (1-512) are picked from the 512. */
uint16_t Pmr171Spectrum_Read(uint8_t *out, uint16_t points)
{
    static uint8_t v[CAT_SPEC_POINTS];
    if (points == 0 || points > CAT_SPEC_POINTS
        || UiSpectrum_Pmr171Bins(v) != CAT_SPEC_POINTS)
    {
        return 0;
    }
    const int32_t t = AudioDriver_GetTranslateFreq();
    if (sd.magnify == 0 && t != 0)
    {
        cat_spectrum_centre(v, (int32_t)CAT_SPEC_POINTS / 2 - t * (int32_t)CAT_SPEC_POINTS / IQ_SAMPLE_RATE,
                            (int32_t)CAT_SPEC_POINTS / 2 - 1);
    }
    for (uint32_t k = 0; k < points; k++)
    {
        out[k] = v[k * CAT_SPEC_POINTS / points];
    }
    return points;
}

static bool glue_spectrum_read(uint8_t out[CAT_SPEC_POINTS])
{
    return Pmr171Spectrum_Read(out, CAT_SPEC_POINTS) != 0;
}

extern uint8_t pmr171_meter_top, pmr171_meter_btm;   /* ui_driver.c (cat-fill) */
void UiAction_CopyVfoABQuiet(void);                   /* ui_driver.c: UHSDR's A=B, no 3 s note (cat-fill-2) */
void UiDriver_PowerOffRequest(void);                  /* ui_driver.c: off as the power key's hold (cat-fill-2) */

/* cat25-regionx: CAT 0x25, the stock's Spectrum Type (0 both, 1 scope, 2 waterfall): the layout, as Settings' row sets it */
static void glue_spec_type(uint8_t t) { Pmr171UiApps_RowSet(ST_R_LAYOUT, mv_disp_by_spec(pmr171_mv_disp, t)); }

/* cat-fill: a CAT control (cat_ctl_map) through the setter the radio's own keys, knob or menus use */
static void glue_ctl(uint8_t ctl, int32_t v)
{
    switch (ctl) {
    case CAT_CTL_COMP:    Pmr171Menu_ModeSet(UK_MENU_COMP, v); break;     /* the quick menu's COMP, -1..13 */
    case CAT_CTL_NR:      Pmr171Menu_ModeSet(UK_MENU_NR, v); break;       /* the NR key's on or off */
    case CAT_CTL_NB:      Pmr171Menu_ModeSet(UK_MENU_NB_ON, v); break;    /* the NB key's on or off */
    case CAT_CTL_TONE_TX: Pmr171Menu_ModeSet(UK_MENU_TONE_TX, v); break;  /* the menu's tones: its TX check */
    case CAT_CTL_TONE_RX: Pmr171Menu_ModeSet(UK_MENU_TONE_RX, v); break;
    case CAT_CTL_SPEC_SPEED: Pmr171UiApps_RowSet(ST_R_SPEC_SPEED, v); break;   /* Settings' row, kept in 0-30 */
    case CAT_CTL_XIT:     Pmr171UiKeys_SetXit((int16_t)v); break;         /* R/X's XIT, read at the next key-up */
    case CAT_CTL_TUNE:    (void)Pmr171Tuner_Key((int)v); break;           /* the TUNE key, short or long: its own TX path */
    case CAT_CTL_FILTER:  /* the stock's direct set (0x0805143c): from path v - 1 up to the next one the mode has,
                           * kept as the mode's last used, then applied as the link's filter set does */
    {
        const uint16_t fm = AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode);
        const uint8_t p = AudioFilter_NextApplicableFilterPath(PATH_ALL_APPLICABLE | PATH_UP | PATH_DONT_STORE, fm, (uint8_t)(v - 1));
        if (p && p != ts.filter_path) {
            ts.filter_path_mem[fm][0] = p;
            AudioDriver_SetProcessingChain(ts.dmod_mode, false);
            UiDriver_UpdateDisplayAfterParamChange();
        }
        break;
    }
    default: break;
    }
}

static void glue_vfo_copy(void)
{
    if (ts.txrx_mode != TRX_MODE_TX)
        UiAction_CopyVfoABQuiet();
}

/* cat-fill-2: 0x0C d0 0, after the echo: the next main-loop pass saves the store and powers off as the
 * power key's 3 s hold does (UiDriver_PowerDownCleanup(true), Board_HandlePowerDown); RX only, as the key */
static void glue_power_off(void)
{
    if (ts.txrx_mode == TRX_MODE_RX)
        UiDriver_PowerOffRequest();
}

/* 0x52: the RTC set as the GPS's clock sets it, then the time base takes it again */
static void glue_set_clock(const uint8_t t[6])
{
    static const uint8_t k[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    const int y = 2000 + t[0] - (t[1] < 3);
    const int wd = (y + y / 4 - y / 100 + y / 400 + k[t[1] - 1] + t[2]) % 7;   /* 0 Sunday */
    RTC_TimeTypeDef h;
    RTC_DateTypeDef d;
    memset(&h, 0, sizeof h);
    memset(&d, 0, sizeof d);
    h.Hours = t[3]; h.Minutes = t[4]; h.Seconds = t[5];
    h.TimeFormat = RTC_HOURFORMAT12_AM;
    h.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    h.StoreOperation = RTC_STOREOPERATION_RESET;
    d.Year = t[0]; d.Month = t[1]; d.Date = t[2];
    d.WeekDay = (uint8_t)(wd == 0 ? RTC_WEEKDAY_SUNDAY : wd);   /* HAL: 1 Monday .. 7 Sunday */
    HAL_RTC_SetTime(&hrtc, &h, RTC_FORMAT_BIN);
    HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN);
    Pmr171Crypt_RtcSet();
}

static void glue_set_level(uint8_t cmd, int32_t v)
{
    rxp_ctl_t c;
    int32_t f;
    if (v >= 0 && v <= 255 && rxp_from_cat(rx_row(), cmd, (uint8_t)v, pmr171_ab, &c, &f))
    {
        glue_rx_ctl(c, f);
        return;
    }
    cwp_ctl_t w;
    if (v >= 0 && v <= 255 && cwp_from_cat(cw_row(), cmd, (uint8_t)v, &w, &f))
    {
        glue_cw_ctl(w, f);
        return;
    }
    switch (cmd) {
    case CAT_RIT:           /* d0 - 60 on UHSDR's RIT, on while nonzero */
        Pmr171UiKeys_SetRit((int16_t)(v < MIN_RIT_VALUE ? MIN_RIT_VALUE : v > MAX_RIT_VALUE ? MAX_RIT_VALUE : v));   /* dead-keys: R/X's RIT */
        break;
    case CAT_MIC_GAIN:      /* 0..100 -> the Mic gain row's 2..99, applied at the next TX switch */
        ts.tx_gain[TX_AUDIO_MIC] = (uint8_t)(v < MIC_GAIN_MIN ? MIC_GAIN_MIN : v > MIC_GAIN_MAX ? MIC_GAIN_MAX : v);
        break;
    case CAT_POWER_LEVEL:   /* the stock's scale for the range, as a percent, onto
                             * UHSDR's five levels: never past UHSDR's own FULL */
        /* power-steps: the stock's step for the range (cat_power_step); tx-review-5 finding 5: in steps by
         * the levels table, never a UHSDR level there (a step 0 is held to step 1 by SetPowerLevel) */
        if (RadioManagement_PowerLevels() != &mchf_power_levelsInfo)
            RadioManagement_SetPowerLevel(ts.band, (power_level_t)(PMR171_POWER_STEPS
                - cat_power_step(pmr171_pwr_range, (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v))));
        else
        RadioManagement_SetPowerLevel(ts.band, percent_to_level(cat_power_percent(
            pmr171_pwr_range, cat_power_scale(pmr171_pwr_range, (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v)))));
        break;
    case CAT_SPAN:          /* 0x22: code c spans 48 kHz >> c (cat_span_hz, the
                             * stock's order), UHSDR's magnify c, as its menu */
        if (v >= MAGNIFY_MIN && v <= MAGNIFY_MAX && sd.magnify != (uint8_t)v)
        {
            sd.magnify = (uint8_t)v;
            UiDriver_SpectrumChangeLayoutParameters();
        }
        break;
    case CAT_HPOWER:        /* 0x2C: d0 equal to the range steps it, wrapping */
        pmr171_pwr_range = cat_power_range_step(pmr171_pwr_range, (uint8_t)v, PMR171_PWR_RANGES);
        break;
    default: {
        struct cat_ctl_set m[2];
        const uint8_t n = cat_ctl_map(cmd, v, m);
        for (uint8_t i = 0; i < n; i++)
            glue_ctl(m[i].ctl, m[i].v);
        break;
    }
    }
}

static int glue_chan_read(uint16_t idx, uint8_t out24[24])
{
    return chan_read_wire(idx, out24);
}

static int glue_chan_write(uint16_t idx, const uint8_t rec[32])
{
    return chan_write_wire(idx, rec);
}

static uint8_t glue_fill_status(uint8_t out[27])
{
    cat_status_t s;
    memset(&s, 0, sizeof(s));
    const bool on_b = is_vfo_b();
    const VfoReg *o = other_vfo();
    const uint8_t  act_m = mode_to_cat(ts.dmod_mode), oth_m = mode_to_cat(o->decod_mode);
    const uint32_t act_f = df.tune_new + freq_delta(), oth_f = o->dial_value;

    s.tx     = ts.txrx_mode == TRX_MODE_TX;
    s.mode_a = on_b ? oth_m : act_m;
    s.mode_b = on_b ? act_m : oth_m;
    s.freq_a = on_b ? oth_f : act_f;
    s.freq_b = on_b ? act_f : oth_f;
    s.rit    = (int8_t)(ts.rit_value < MIN_RIT_VALUE ? MIN_RIT_VALUE
                      : ts.rit_value > MAX_RIT_VALUE ? MAX_RIT_VALUE : ts.rit_value);
    s.vfo_b  = on_b;                  /* d11: the VFO, 0 A, 1 B, as the stock */
    s.high_power = ts.power_level == PA_LEVEL_FULL;
    /* bt, gps, lora, ecompass: no such hardware support in UHSDR, reported off.
     * cat-fill: XIT, filter, span, volts, the RTC's time and the meters as the stock's builder reads them */
    RTC_TimeTypeDef t;
    Rtc_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    const cat_live_t l = { .tx = s.tx, .nr = Pmr171Menu_ModeGet(UK_MENU_NR) != 0, .nb = (ts.dsp.active & DSP_NB_ENABLE) != 0,
                           .xit = (int16_t)(Pmr171UiKeys_XitHz() / UK_RX_STEP_HZ),
                           .filter_path = ts.filter_path, .span_code = sd.magnify, .volt_10mv = pwmt.voltage,
                           .h = t.Hours, .m = t.Minutes, .s = t.Seconds,
                           .top = s.tx ? cat_po_bar(pmr171_pwr_range, swrm.fwd_pwr) : pmr171_meter_top, .btm = pmr171_meter_btm, .meter_kind = ts.tx_meter_mode };
    cat_status_live(&s, &l);
    return cat_status_encode(&s, out);
}

/* The quick panels (pmr171_uikeys_glue): a receive or CW panel control's value as
 * 0x2E reads it, and set through the same path as CAT, kept in its range first. */
int32_t Pmr171Cat_RxGet(int c)
{
    switch (c) {
    case RXP_RFG:  return pmr171_rfg;
    case RXP_AMP:  return pmr171_ab;
    case RXP_IFG:  return agc_wdsp_conf.thresh;
    case RXP_AGC:  return agc_wdsp_conf.mode;
    case RXP_SQL:  return ts.fm_sql_threshold;
    case RXP_NR:   return ts.dsp.nr_strength;
    case RXP_NB:   return ts.dsp.nb_setting;
    case RXP_PEAK: return ts.dsp.peak_frequency;
    case RXP_BAS:  return ts.dsp.bass_gain;
    case RXP_TRB:  return ts.dsp.treble_gain;
    case RXP_SVOL: return ts.rx_gain[RX_AUDIO_SPKR].value;
    case RXP_HVOL: return pmr171_hvol;
    default:       return 0;
    }
}

void Pmr171Cat_RxSet(int c, int32_t v)
{
    if (c >= 0 && c < RXP_COUNT)
        glue_rx_ctl((rxp_ctl_t)c, rxp_clamp(rx_row(), (rxp_ctl_t)c, pmr171_ab, v));
}

int32_t Pmr171Cat_CwGet(int c)
{
    switch (c) {
    case CWP_KEY:   return cw_key_mode();
    case CWP_STF:   return (int32_t)ts.cw_sidetone_freq;
    case CWP_SPEED: return ts.cw_keyer_speed;
    default:        return 0;
    }
}

void Pmr171Cat_CwSet(int c, int32_t v)
{
    if (c == CWP_KEY || c == CWP_STF || c == CWP_SPEED)
        glue_cw_ctl((cwp_ctl_t)c, cwp_clamp(cw_row(), (cwp_ctl_t)c, v));
}

/* 0x2E: the 30 bytes in the stock's order (enum cat_param_pos), each the byte its
 * level command takes. Bytes 14, 15, 19, 20 (no UHSDR field) report 0. */
static uint8_t glue_fill_params(uint8_t out[30])
{
    const rxp_row_t *r = rx_row();
    const cwp_row_t *w = cw_row();
    const uint8_t ab = pmr171_ab;
    memset(out, 0, 30);
    out[CAT_P_SVOL]   = rxp_param_byte(r, RXP_SVOL, ab, ts.rx_gain[RX_AUDIO_SPKR].value);
    out[CAT_P_HVOL]   = rxp_param_byte(r, RXP_HVOL, ab, pmr171_hvol);
    out[CAT_P_MIC]    = ts.tx_gain[TX_AUDIO_MIC];
    out[CAT_P_CMP]    = (uint8_t)(ts.tx_comp_level + 1);   /* cat-fill: as 0x10 sets it */
    out[CAT_P_SPEC_SPEED] = ts.scope_speed >= 1 && ts.scope_speed <= 30 ? (uint8_t)(31 - ts.scope_speed) : 0;
    out[CAT_P_17]     = (uint8_t)ts.fm_subaudible_tone_gen_select;   /* 0x26's d0, d1 */
    out[CAT_P_18]     = (uint8_t)ts.fm_subaudible_tone_det_select;
    out[CAT_P_BASS]   = rxp_param_byte(r, RXP_BAS, ab, ts.dsp.bass_gain);
    out[CAT_P_TREBLE] = rxp_param_byte(r, RXP_TRB, ab, ts.dsp.treble_gain);
    out[CAT_P_RFG]    = rxp_param_byte(r, RXP_RFG, ab, pmr171_rfg);
    out[CAT_P_IFG]    = rxp_param_byte(r, RXP_IFG, ab, agc_wdsp_conf.thresh);
    out[CAT_P_SQL]    = rxp_param_byte(r, RXP_SQL, ab, ts.fm_sql_threshold);
    out[CAT_P_AGC]    = rxp_param_byte(r, RXP_AGC, ab, agc_wdsp_conf.mode);
    out[CAT_P_AB]     = ab;
    out[CAT_P_NR]     = rxp_param_byte(r, RXP_NR, ab, ts.dsp.nr_strength);
    out[CAT_P_NB]     = rxp_param_byte(r, RXP_NB, ab, ts.dsp.nb_setting);
    out[CAT_P_PEAK]   = rxp_param_byte(r, RXP_PEAK, ab, ts.dsp.peak_frequency);
    out[CAT_P_KEY_MODE] = cwp_to_cat(w, CWP_KEY, cw_key_mode());
    out[CAT_P_DELAY]    = cwp_to_cat(w, CWP_DELAY, ts.cw_rx_delay);
    out[CAT_P_TRAINING] = cwp_to_cat(w, CWP_PRACTICE, pmr171_cw_practice);
    out[CAT_P_STF]      = cwp_to_cat(w, CWP_STF, (int32_t)ts.cw_sidetone_freq);
    out[CAT_P_STG]      = cwp_to_cat(w, CWP_STG, ts.cw_sidetone_gain);
    out[CAT_P_SPEED]    = cwp_to_cat(w, CWP_SPEED, ts.cw_keyer_speed);
    out[CAT_P_DECODE]   = cwp_to_cat(w, CWP_DECODE, ts.cw_decoder_enable);
    out[CAT_P_THRESH]   = cwp_to_cat(w, CWP_THRESH, (int32_t)(cw_decoder_config.thresh / 1000u));
    out[CAT_P_33]       = cwp_to_cat(w, CWP_C33, pmr171_cw33);
    return CAT_P_COUNT;
}

/* Stock band index (0 160 m, 1-12 80 m ... 2 m, 13 70 cm; cat_band_from_wire) to
 * UHSDR's band ids, which run 80 m ... 70 cm from 0 with 160 m at 16. */
static void glue_set_band(uint8_t b)
{
    if (b > 13 || ts.txrx_mode == TRX_MODE_TX)
        return;
    UiDriver_SelectBandMemory(get_active_vfo(), b == 0 ? BAND_MODE_160 : (uint8_t)(b - 1));
}

static bool glue_in_tx(void)
{
    return ts.txrx_mode == TRX_MODE_TX;
}

static uint32_t glue_tick(void)
{
    return HAL_GetTick();
}

/* 0x54: the menu's Region, in the stock's numbers (0 all, 1-3 ITU regions 1-3, 4 air:
 * docs/hardware-reference.md); air has no region here and is refused.  Canada and the US
 * read back as 2.  Never during TX; with Region Lock off it changes nothing TX can do,
 * and the filter and PA bound holds whatever the region. */
static const uint8_t region_stock[TXP_REGION_COUNT] = { 0, 1, 2, 3, 2, 2 };   /* by txp_region_t */
static int glue_region(int set)
{
    const uint8_t now = pmr171_region < TXP_REGION_COUNT ? region_stock[pmr171_region] : 0;
    if (set >= 0 && set <= 3 && set != now && ts.txrx_mode != TRX_MODE_TX)
        (void)Pmr171TxPolicy_SetRegion((uint8_t)set);   /* 0-3 are txp_region_t's none and ITU 1-3 */
    return pmr171_region < TXP_REGION_COUNT ? region_stock[pmr171_region] : 0;
}

static const struct cat_radio_ops glue_ops = {
    .region      = glue_region,
    .set_freq    = glue_set_freq,
    .set_mode    = glue_set_mode,
    .set_ptt     = glue_set_ptt,
    .select_vfo  = glue_select_vfo,
    .set_split   = glue_set_split,
    .set_band    = glue_set_band,
    .set_level   = glue_set_level,
    .chan_read   = glue_chan_read,
    .chan_write  = glue_chan_write,
    .fill_status = glue_fill_status,
    .fill_params = glue_fill_params,
    .fill_meter  = NULL,  /* 0x2D: 0x0B's d22, d23 (the dispatcher) */
    .vfo_copy    = glue_vfo_copy,
    .set_clock   = glue_set_clock,
    .spectrum_read = glue_spectrum_read,
    .chan_summary  = chan_summary_wire,  /* 0x44 */
    .spec_type     = glue_spec_type,         /* 0x25 */
    .chan_mode     = Pmr171ChanUi_CatMode,   /* 0x42 */
    .hop_set       = Pmr171Hop_Cat,          /* 0x49 */
    .power_off   = glue_power_off,
    .in_tx       = glue_in_tx,
    .tick        = glue_tick,
    .cal_get     = glue_cal_get,
    .cal_set     = glue_cal_set,
};

#ifdef PMR171_BOARD
#include "pmr171_chan_glue.h"   /* channels in flash sectors 12-13 */
#else
/* ---- channel storage: RAM only off the board ---------------------------- */
/* Holds what chan_write_wire() sets; 32 bytes x 1000 channels. */
typedef struct {
    uint32_t rx_hz, tx_hz, flags;
    uint8_t  rx_mode, tx_mode, rx_ctcss, tx_ctcss, band;
    char     name[CHAN_NAME_LEN];
} chan_ram_t;

static chan_ram_t chan_ram[CHAN_COUNT];

static void chan_ram_load(uint16_t idx, chan_record_t *r)
{
    /* TODO(flash): read the record from the config flash area once the stock
     * layout is known.  Until then channels live in RAM and start empty. */
    if (idx >= CHAN_COUNT)
        return;
    const chan_ram_t *e = &chan_ram[idx];
    r->rx_hz = e->rx_hz;       r->tx_hz = e->tx_hz;       r->flags = e->flags;
    r->rx_mode = e->rx_mode;   r->tx_mode = e->tx_mode;
    r->rx_ctcss = e->rx_ctcss; r->tx_ctcss = e->tx_ctcss; r->band = e->band;
    memcpy(r->name, e->name, CHAN_NAME_LEN);
}

static int chan_ram_store(uint16_t idx, const chan_record_t *r)
{
    /* TODO(flash): write the record to the config flash area (see load). */
    if (idx >= CHAN_COUNT)
        return -1;
    chan_ram_t *e = &chan_ram[idx];
    e->rx_hz = r->rx_hz;       e->tx_hz = r->tx_hz;       e->flags = r->flags;
    e->rx_mode = r->rx_mode;   e->tx_mode = r->tx_mode;
    e->rx_ctcss = (uint8_t)r->rx_ctcss; e->tx_ctcss = (uint8_t)r->tx_ctcss;
    e->band = r->band;
    memcpy(e->name, r->name, CHAN_NAME_LEN);
    return 0;
}

static const struct chan_backend chan_be = {
    .load = chan_ram_load,
    .store = chan_ram_store,
    .band_from_hz = NULL,     /* PMR-171 band numbering not mapped yet */
};
#endif

void Pmr171Cat_Init(void)
{
    if (inited)
        return;
#ifdef PMR171_BOARD
    Pmr171Chan_Init();
    chan_init(Pmr171Chan_Backend());
    Pmr171Chan_FirstSets();   /* first start: the channel sets, after the stock import */
#else
    chan_init(&chan_be);
#endif
    cat_ctx_init(&ctx, &glue_ops, glue_send);
    /* the board's model; the identity byte from the saved model, else the default */
    cat_ctx_set_model(&ctx, CAT_MODEL_PMR171, pmr171_rfpath_model <= 7 ? pmr171_rfpath_model
                                                                    : CAT_MODEL_ID_DEFAULT);
    inited = true;
}

/* ---- the rest of the cat_driver.h exports -------------------------------- */
uhsdr_bool CatDriver_CatPttActive(void)
{
#ifdef PMR171_BOARD
    if (Pmr171Oproto_PttActive() || Pmr171Bt_PttActive())
        return true;
#endif
    return cat_ptt_active || Ft817Cat_CatPttActive();
}

void Ft817Cat_DropPtt(void);
void CatDriver_DropPtt(void)
{
    cat_ptt_active = false;
    Ft817Cat_DropPtt();
}

uhsdr_bool CatDriver_CWKeyPressed(void)
{
#ifdef PMR171_BOARD
    if (Pmr171Oproto_PortClaimed())
        return false;          /* our apps key CW with text, never with DTR */
#endif
    return cdcvcp_ctrllines.dtr != 0;
}

/* FT-817 clone mode (the menu): the FT-817 driver's own. */
uhsdr_bool CatDriver_CloneOutStart(void)
{
    return Ft817Cat_CloneOutStart();
}

uhsdr_bool CatDriver_CloneInStart(void)
{
    return Ft817Cat_CloneInStart();
}

/* Main loop: close the open frame once the ring is drained and the parser is
 * between frames; drop a partial frame left idle, so FT-817 packets are not held
 * behind it for good. */
static void pmr_frame_poll(bool grew)
{
    if (!pmr_open)
        return;
    const uint32_t now = HAL_GetTick();
    if (grew)
        pmr_last_ms = now;
    else if (ctx.parser[CAT_IF_USB].len != 0 && now - pmr_last_ms >= PMR171_FRAME_IDLE_MS)
        cat_parser_init(&ctx.parser[CAT_IF_USB]);
    if (ctx.parser[CAT_IF_USB].len == 0) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (rx_tail == rx_head)
            pmr_open = false;
        __set_PRIMASK(primask);
    }
}

#ifdef PMR171_BOARD
/* RS-232 (UART7), a byte stream with no packets: A5 A5 opens a PMR-171 frame,
 * which goes to firmware/cat on its own parser until that parser is between
 * frames again; every other byte goes to the FT-817 driver.  Told apart by the
 * sync, never by burst length (the stock's length test takes an A5 frame of
 * LEN 5, 10 or 15 for FT-817 commands: uart-trace).  A lone A5 is held until
 * the next byte, or for PMR171_RS232_HOLD_MS. */
#define PMR171_RS232_HOLD_MS 20u
static bool rs232_frame, rs232_held;
static uint32_t rs232_last_ms;

static void rs232_byte(uint8_t b)
{
    if (rs232_frame) {
        cat_rx(&ctx, CAT_IF_RS232, &b, 1);
        if (ctx.parser[CAT_IF_RS232].len == 0)
            rs232_frame = false;
        return;
    }
    if (rs232_held) {
        rs232_held = false;
        if (b == CAT_SYNC0) {
            static const uint8_t sync2[2] = { CAT_SYNC0, CAT_SYNC0 };
            rs232_frame = true;
            cat_rx(&ctx, CAT_IF_RS232, sync2, 2);
            return;
        }
        (void)ft817_put(CAT_IF_RS232, CAT_SYNC0);
    }
    if (b == CAT_SYNC0)
        rs232_held = true;
    else
        (void)ft817_put(CAT_IF_RS232, b);
}

/* Main loop: drain UART7; a held A5 or a partial frame left idle is let go. */
static void rs232_poll(void)
{
    uint8_t chunk[64];
    uint32_t n;
    bool grew = false;
    while ((n = Pmr171Uart_Poll(chunk, sizeof chunk)) != 0) {
        grew = true;
        for (uint32_t i = 0; i < n; i++)
            rs232_byte(chunk[i]);
    }
    const uint32_t now = HAL_GetTick();
    if (grew) {
        rs232_last_ms = now;
    } else if (rs232_held && now - rs232_last_ms >= PMR171_RS232_HOLD_MS) {
        rs232_held = false;
        (void)ft817_put(CAT_IF_RS232, CAT_SYNC0);
    } else if (rs232_frame && now - rs232_last_ms >= PMR171_FRAME_IDLE_MS) {
        cat_parser_init(&ctx.parser[CAT_IF_RS232]);
        rs232_frame = false;
    }
}
#endif

#ifdef PMR171_BOARD
/* USART1 from firmware/btmod's split: an A5 frame on its own parser. */
int Pmr171Cat_BtFeed(uint8_t b)
{
    cat_rx(&ctx, CAT_IF_BT, &b, 1);
    return ctx.parser[CAT_IF_BT].len != 0;
}
#endif

uint8_t Pmr171Cat_Ft817Send(uint8_t *buf, uint16_t len)
{
#ifdef PMR171_BOARD
    if (ft817_port == CAT_IF_RS232)
        return Pmr171Uart_Send(buf, len) ? USBD_OK : USBD_FAIL;
#endif
    return CDC_Transmit_FS(buf, len);
}

/* Main loop (ui_driver.c), never the USB interrupt. */
static void cat_usb_service(void);

void CatDriver_HandleProtocol(void)
{
    Pmr171Pll_Poll();      /* a gain change held through TX */
    Pmr171Cat_Init();
#ifdef PMR171_BOARD
    Pmr171Chan_Poll();     /* a channel save that waited for TX to end */
    Pmr171Bt_Poll();       /* the Bluetooth module: probe, set-up, USART1 stream */
#endif
#ifdef PMR171_BOARD
    Pmr171Fm_Poll();       /* broadcast FM: the chip's start-up, STC and status polls */
    Pmr171Compass_Poll();  /* the compass module: the start-up probe, then its set-up */
    Pmr171Lights_Poll();   /* the fan rule; PG12 set up on the first pass */
    Pmr171Nor_Poll();      /* the SPI NOR, read only: the probe, then a chunk nor-read asked for */
    Pmr171Oproto_PassStart();   /* review-pf2b: the protocol's per-pass caps, once a pass (ServiceMid polls it too) */
#endif

    cat_usb_service();

    /* FT-817 commands and clone mode, and UHSDR's PTT over virtual RTS, which
     * the FT-817 driver's loop runs (through RadioManagement_Request_TxOn, as before). */
#ifdef PMR171_BOARD
    Pmr171Crypt_Tick();                         /* the time base into sealed frames; CRYPT_STATE, HOP_STATE */
    rs232_poll();
#endif
    pmr171_ft817_link.dev_state = ft817_port == CAT_IF_RS232 ? USBD_STATE_CONFIGURED
                                                             : hUsbDeviceFS.dev_state;
    Ft817Cat_HandleProtocol();
}

/* parity-fix-2: the USB bytes parsed and answered (the stock frames, the open protocol) at more
 * points of the main loop's pass than its start, so a reply doesn't wait behind the panel draws
 * or a retune's relay waits. Main loop context only, as at the pass's start. */
static void cat_usb_service(void)
{
    static bool in;
    if (in)
        return;
    in = true;
    if (CatDriver_GetInterfaceState() == CAT_DISCONNECTED) {
        if (was_connected) {
            rx_tail = rx_head;
            cat_parser_init(&ctx.parser[CAT_IF_USB]);
            pmr_open = false;
            was_connected = false;
        }
    } else {
        uint8_t chunk[64];
        size_t n = 0;
        const bool grew = rx_tail != rx_head;
        was_connected = true;
        while (rx_tail != rx_head) {
            chunk[n++] = rx_buf[rx_tail];
            rx_tail = (rx_tail + 1) % PMR171_RX_SIZE;
            if (n == sizeof(chunk)) {
                cat_rx(&ctx, CAT_IF_USB, chunk, n);
                n = 0;
            }
        }
        if (n)
            cat_rx(&ctx, CAT_IF_USB, chunk, n);
        pmr_frame_poll(grew);
    }
#ifdef PMR171_BOARD
    Pmr171Oproto_Poll(CatDriver_GetInterfaceState() == CAT_CONNECTED);
#endif
    in = false;
}

void Pmr171Cat_ServiceMid(void)
{
    if (inited)                          /* after the pass start's Pmr171Cat_Init */
        cat_usb_service();
}

/* dead-keys: the SPLIT key's split on or off, CAT's own setter (none in TX) */
void Pmr171Cat_SetSplit(int on)
{
    glue_set_split(on != 0);
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the PMR-171 CAT protocol on top of UHSDR.
 * See pmr171_cat_glue.h.  The radio-side calls follow what the FT-817
 * emulation in drivers/cat/cat_driver.c does, so TX goes through the same
 * RadioManagement_Request_TxOn()/_TxOff() path and the same checks.
 */
#include "uhsdr_board.h"
#include "pmr171_cat_glue.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "audio_driver.h"
#include "radio_management.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "audio_nr.h"
#include "audio_agc.h"
#include "pmr171_pll_glue.h"
#include "pmr171_rfpath_glue.h"
#include "rxpanel.h"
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

static uint8_t mode_to_cat(uint8_t dmod)
{
    switch (dmod) {
    case DEMOD_USB:  return CAT_M_USB;
    case DEMOD_LSB:  return CAT_M_LSB;
    case DEMOD_CW:   return ts.cw_lsb ? CAT_M_CWL : CAT_M_CWR;
    case DEMOD_AM:
    case DEMOD_SAM:  return CAT_M_AM;
    case DEMOD_FM:   return CAT_M_NFM;
    case DEMOD_DIGI: return CAT_M_DIGI;
    default:         return CAT_M_USB;
    }
}

/* false: no UHSDR equivalent (WFM, PKT, DMR) */
static bool mode_from_cat(uint8_t m, uint8_t *dmod, bool *cw_lsb)
{
    switch (m) {
    case CAT_M_USB:  *dmod = DEMOD_USB;  return true;
    case CAT_M_LSB:  *dmod = DEMOD_LSB;  return true;
    case CAT_M_CWR:  *dmod = DEMOD_CW;   *cw_lsb = false; return true;
    case CAT_M_CWL:  *dmod = DEMOD_CW;   *cw_lsb = true;  return true;
    case CAT_M_AM:   *dmod = DEMOD_AM;   return true;
    case CAT_M_NFM:  *dmod = DEMOD_FM;   return true;
    case CAT_M_DIGI: *dmod = DEMOD_DIGI; return true;
    default:         return false;
    }
}

/* ---- struct cat_radio_ops ---------------------------------------------- */
static void glue_set_freq(uint32_t a_hz, uint32_t b_hz)
{
    const bool on_b = is_vfo_b();
    const uint32_t act = on_b ? b_hz : a_hz, oth = on_b ? a_hz : b_hz;

    if (oth)
        other_vfo()->dial_value = oth;
    if (act) {
        const uint32_t f = act - freq_delta();
        if (f != df.tune_new) {
            sandbox_note();
            df.tune_new = f;              /* applied by the main loop */
        }
    }
}

static void glue_set_mode(uint8_t a_mode, uint8_t b_mode)
{
    const bool on_b = is_vfo_b();
    uint8_t dmod;
    bool cw_lsb = ts.cw_lsb;

    if (mode_from_cat(on_b ? a_mode : b_mode, &dmod, &cw_lsb))
        other_vfo()->decod_mode = dmod;

    cw_lsb = ts.cw_lsb;
    if (mode_from_cat(on_b ? b_mode : a_mode, &dmod, &cw_lsb)
        && RadioManagement_IsApplicableDemodMode(dmod)
        && (dmod != ts.dmod_mode || cw_lsb != ts.cw_lsb)) {
        sandbox_note();
        ts.cw_lsb = cw_lsb;
        RadioManagement_SetDemodMode(dmod);
        UiDriver_UpdateDisplayAfterParamChange();
    }
}

/* Same as CatDriver_CatEnableTX() in the FT-817 driver. */
static void glue_set_ptt(bool tx)
{
    if (tx) {
        if (RadioManagement_IsTxDisabled() == false) {
            RadioManagement_Request_TxOn();
            cat_ptt_active = true;
        }
    } else {
        cat_ptt_active = false;
        RadioManagement_Request_TxOff();
    }
}

static void glue_select_vfo(bool want_b)
{
    if (want_b != is_vfo_b())
        UiAction_ToggleVfoAB();
}

static void glue_set_split(bool on)
{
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
    case RXP_IFG:  /* ui_menu's AGC threshold: set, then AudioDriver_AgcWdsp_Set */
        agc_wdsp_conf.thresh = (int)f;
        AudioDriver_AgcWdsp_Set();
        break;
    case RXP_AGC:  /* ui_menu's AGC mode: switch_mode, so AGC_prep really switches */
        agc_wdsp_conf.mode = (uint8_t)f;
        agc_wdsp_conf.switch_mode = 1;
        AudioDriver_AgcWdsp_Set();
        break;
    case RXP_SQL:  ts.fm_sql_threshold = (uint8_t)f; break;
    case RXP_NR:   /* ui_menu's NR strength: the alpha only, while NR is on */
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
    case RXP_HVOL: pmr171_hvol = (uint8_t)f; break;  /* stored only: target untraced */
    default: break;
    }
}

/* Receive panel levels go through firmware/rxpanel (offsets, clamps, A/B); the
 * rest without a line here have no UHSDR mapping yet and are ignored, the way the
 * dispatcher ignores an unsupported command. 0x0F (mic) and 0x10 stay as before;
 * 0x23 and 0x24 (fields not traced) and 0x2A (UHSDR has no XIT) set nothing. */
static void glue_set_level(uint8_t cmd, int32_t v)
{
    rxp_ctl_t c;
    int32_t f;
    if (v >= 0 && v <= 255 && rxp_from_cat(rx_row(), cmd, (uint8_t)v, pmr171_ab, &c, &f))
    {
        glue_rx_ctl(c, f);
        return;
    }
    switch (cmd) {
    case CAT_RIT:           /* d0 - 60 on UHSDR's RIT, on while nonzero */
        ts.rit_value = (int16_t)(v < MIN_RIT_VALUE ? MIN_RIT_VALUE : v > MAX_RIT_VALUE ? MAX_RIT_VALUE : v);
        ts.dial_moved = 1;
        break;
    case CAT_MIC_GAIN:      /* 0..100 -> 0..99, applied at the next TX switch */
        ts.tx_gain[TX_AUDIO_MIC] = (uint8_t)(v > MIC_GAIN_MAX ? MIC_GAIN_MAX : v);
        break;
    case CAT_POWER_LEVEL:   /* 0..100 % -> UHSDR's five levels */
        RadioManagement_SetPowerLevel(ts.band, percent_to_level(v));
        break;
    default:
        break;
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
     * voltage, UTC, meters, filter, span: not wired yet, reported 0. */
    return cat_status_encode(&s, out);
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

static const struct cat_radio_ops glue_ops = {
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
    .fill_params = NULL,  /* 0x2E: no reply, as for an unsupported command */
    .fill_meter  = NULL,  /* 0x2D: no reply */
    .spectrum_enable = NULL,
    .power_off   = NULL,  /* UHSDR's power-down path is static to ui_driver.c */
    .in_tx       = glue_in_tx,
    .tick        = glue_tick,
};

/* ---- channel storage: RAM only for now ---------------------------------- */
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

static void chan_ram_store(uint16_t idx, const chan_record_t *r)
{
    /* TODO(flash): write the record to the config flash area (see load). */
    if (idx >= CHAN_COUNT)
        return;
    chan_ram_t *e = &chan_ram[idx];
    e->rx_hz = r->rx_hz;       e->tx_hz = r->tx_hz;       e->flags = r->flags;
    e->rx_mode = r->rx_mode;   e->tx_mode = r->tx_mode;
    e->rx_ctcss = (uint8_t)r->rx_ctcss; e->tx_ctcss = (uint8_t)r->tx_ctcss;
    e->band = r->band;
    memcpy(e->name, r->name, CHAN_NAME_LEN);
}

static const struct chan_backend chan_be = {
    .load = chan_ram_load,
    .store = chan_ram_store,
    .band_from_hz = NULL,     /* PMR-171 band numbering not mapped yet */
};

void Pmr171Cat_Init(void)
{
    if (inited)
        return;
    chan_init(&chan_be);
    cat_ctx_init(&ctx, &glue_ops, glue_send);
    /* the board's model; the identity byte from the saved model, else the default */
    cat_ctx_set_model(&ctx, CAT_MODEL_PMR171, pmr171_rfpath_model <= 7 ? pmr171_rfpath_model
                                                                    : CAT_MODEL_ID_DEFAULT);
    inited = true;
}

/* ---- the rest of the cat_driver.h exports -------------------------------- */
uhsdr_bool CatDriver_CatPttActive(void)
{
    return cat_ptt_active || Ft817Cat_CatPttActive();
}

uhsdr_bool CatDriver_CWKeyPressed(void)
{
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

uint8_t Pmr171Cat_Ft817Send(uint8_t *buf, uint16_t len)
{
#ifdef PMR171_BOARD
    if (ft817_port == CAT_IF_RS232)
        return Pmr171Uart_Send(buf, len) ? USBD_OK : USBD_FAIL;
#endif
    return CDC_Transmit_FS(buf, len);
}

/* Main loop (ui_driver.c), never the USB interrupt. */
void CatDriver_HandleProtocol(void)
{
    Pmr171Pll_Poll();      /* a gain change held through TX */
    Pmr171Cat_Init();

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

    /* FT-817 commands and clone mode, and UHSDR's PTT over virtual RTS, which
     * the FT-817 driver's loop runs (through RadioManagement_Request_TxOn, as before). */
#ifdef PMR171_BOARD
    rs232_poll();
#endif
    pmr171_ft817_link.dev_state = ft817_port == CAT_IF_RS232 ? USBD_STATE_CONFIGURED
                                                             : hUsbDeviceFS.dev_state;
    Ft817Cat_HandleProtocol();
}

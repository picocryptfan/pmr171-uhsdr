/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: broadcast FM glue (see pmr171_fm_glue.h).
 */
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "fmchip.h"
#include "rfpath.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_fm_glue.h"
#include "pmr171_bt_glue.h"
#include "pmr171_cwtext_glue.h"

_Static_assert(PMR171_FM_ADDR7 == FMCHIP_ADDR7, "the bus call is fixed to the chip's address");
_Static_assert(PMR171_FM_FREQ_DEFAULT == FMCHIP_F_DEFAULT && PMR171_FM_FREQ_MIN == FMCHIP_F_MIN
               && PMR171_FM_FREQ_MAX == FMCHIP_F_MAX && PMR171_FM_VOL_MAX == FMCHIP_VOL_MAX, "fmchip's range");

uint16_t pmr171_fm_freq = PMR171_FM_FREQ_DEFAULT;
uint8_t  pmr171_fm_vol = PMR171_FM_VOL_DEFAULT;
uint16_t pmr171_fm_presets[PMR171_FM_PRESETS];

static fmchip_t fm;
static const fmchip_audio_t *row;  /* the audio lines in use while open */
static fmchip_route_t route;       /* each line's level before open, and the hold */
static uint8_t closing, last_error, last_event, preset;

static int bus_write(void *ctx, uint8_t a, const uint8_t *d, size_t n)
{
    (void)ctx;
    return Pmr171Fm_Write(a, d, n);
}
static int bus_read(void *ctx, uint8_t a, const uint8_t *w, size_t wl, uint8_t *d, size_t n)
{
    (void)ctx;
    return Pmr171Fm_Read(a, w, wl, d, n);
}
static const fmchip_bus_t fm_bus = { bus_write, bus_read, NULL };

static void fm_close(void);

static pmr171_fm_result_t fm_open(void)
{
    uint8_t a = 0;
    if (pmr171_fm_open)
        return closing ? PMR171_FM_IO : PMR171_FM_OK;
    if (ts.txrx_mode != TRX_MODE_RX)
        return last_error = PMR171_FM_IN_TX;
    row = NULL;
    if (rfp_variant_a_read(&pmr171_expanders, &a) == RFP_OK) // row 0's inputs (0x26), as the stock
        row = fmchip_audio_for(pmr171_rfpath_model, a);
    if (!row)
        return last_error = PMR171_FM_NO_MODEL;
    fmchip_init(&fm, &fm_bus);
    const fmchip_status_t s = fmchip_start(&fm, HAL_GetTick(), pmr171_fm_freq, pmr171_fm_vol);
    if (s != FMCHIP_OK)
        return last_error = (s == FMCHIP_UNKNOWN_ID ? PMR171_FM_NO_CHIP : PMR171_FM_IO);
    pmr171_fm_open = 1; /* TX refused from here on */
    last_error = PMR171_FM_OK;
    last_event = FMCHIP_EV_NONE;
    if (fmchip_route_open(&route, &pmr171_expanders, row) != 0)
    {
        fm_close();
        return last_error = PMR171_FM_IO;
    }
    return PMR171_FM_OK;
}

static void fm_close(void)
{
    if (!pmr171_fm_open || !row)
        return;
    if (!closing)
        (void)fmchip_stop(&fm); /* 02h = 0 */
    closing = 1;
    /* TX stays refused until the source bit is back and the hold released; the poll retries. */
    if (fmchip_route_close(&route, &pmr171_expanders))
    {
        closing = 0;
        pmr171_fm_open = 0;
    }
}

/* F1: FM and MUSIC never share exp 0 bit 14 (fmchip_share). */
static fmchip_share_t share;
static int s_is_open(void *u, unsigned s)
{
    (void)u;
    return s == FMCHIP_SRC_FM ? pmr171_fm_open : Pmr171Bt_MusicOn();
}
static int s_close(void *u, unsigned s)
{
    (void)u;
    if (s == FMCHIP_SRC_MUSIC)
        return Pmr171Bt_MusicClose(); /* the phone is told to pause */
    if (pmr171_fm_open && share.want == FMCHIP_SRC_MUSIC)
        last_error = PMR171_FM_MUSIC; /* the FM menu's notice */
    fm_close();
    return !pmr171_fm_open;
}
static int s_open(void *u, unsigned s)
{
    (void)u;
    if (s == FMCHIP_SRC_MUSIC)
        return Pmr171Bt_MusicOpen();
    return fm_open() == PMR171_FM_OK ? 0 : -1;
}
static const fmchip_share_ops_t share_ops = { s_is_open, s_close, s_open, NULL };
static fmchip_share_t share = { .ops = &share_ops };

pmr171_fm_result_t Pmr171Fm_Open(void)
{
    if (pmr171_fm_open)
        return closing ? PMR171_FM_IO : PMR171_FM_OK;
    return fmchip_share_open(&share, FMCHIP_SRC_FM) == FMCHIP_SHARE_FAILED ? (pmr171_fm_result_t)last_error : PMR171_FM_OK;
}

void Pmr171Fm_Close(void)
{
    fmchip_share_close(&share, FMCHIP_SRC_FM);
}

static uint32_t music_ptt_seen;   /* Pmr171Ptt_Presses when MUSIC opened or last ended */
uint8_t pmr171_music_end;

int Pmr171Audio_Music(int open)
{
    if (!open)
    {
        fmchip_share_close(&share, FMCHIP_SRC_MUSIC);
        return (share.owed & (1u << FMCHIP_SRC_MUSIC)) ? -1 : 0;
    }
    music_ptt_seen = Pmr171Ptt_Presses();
    pmr171_music_end = MU_END_NONE;
    return fmchip_share_open(&share, FMCHIP_SRC_MUSIC);
}

int Pmr171Audio_MusicOn(void)
{
    return Pmr171Bt_MusicOn() || share.want == FMCHIP_SRC_MUSIC || (share.owed & (1u << FMCHIP_SRC_MUSIC));
}

int Pmr171Audio_MusicWaiting(void) { return share.want == FMCHIP_SRC_MUSIC && !Pmr171Bt_MusicOn(); }

static int music_is_on(void *u) { (void)u; return Pmr171Audio_MusicOn(); }
static int music_close(void *u) { (void)u; return Pmr171Audio_Music(0); }

int Pmr171Music_End(unsigned cause)
{
    static const mu_ops_t ops = { music_is_on, music_close, NULL };
    const uint32_t p = Pmr171Ptt_Presses();
    if (p != music_ptt_seen)
    {
        music_ptt_seen = p;
        if (cause == MU_END_TX)
            cause = MU_END_PTT;   /* the press asked this TX */
    }
    return mu_end(&ops, cause, &pmr171_music_end);
}

void Pmr171Fm_Poll(void)
{
    if (Pmr171Ptt_Presses() != music_ptt_seen)
        (void)Pmr171Music_End(MU_END_PTT);   /* a press that asked no TX (TX lock, the receive image) ends it too */
    fmchip_share_poll(&share);
    if (fm.state == FMCHIP_STOPPING)
        fmchip_tick(&fm, HAL_GetTick()); /* 02h = 0 retried (N2) */
    if (!pmr171_fm_open)
        return;
    if (closing)
    {
        fm_close();
        return;
    }
    fmchip_tick(&fm, HAL_GetTick());
    const fmchip_event_t e = fmchip_take_event(&fm);
    if (e != FMCHIP_EV_NONE)
    {
        last_event = (uint8_t)e;
        pmr171_fm_freq = fm.freq;
    }
    if (fm.state == FMCHIP_FAULT)
    {
        last_error = PMR171_FM_IO;
        fm_close();
    }
}

static void show_freq(char *o, unsigned p, uint16_t f)
{
    if (p)
        snprintf(o, 32, "P%u %u.%u", p, f / 100u, f / 10u % 10u);
    else
        snprintf(o, 32, "%u.%u MHz", f / 100u, f / 10u % 10u);
}

static void retune(void)
{
    if (pmr171_fm_open && !closing)
        (void)fmchip_tune(&fm, HAL_GetTick(), pmr171_fm_freq);
}

/* menu-out-fix: the Settings rows' setters, as the menu items' frequency and volume cases */
void Pmr171Fm_SetFreq(uint16_t f) { pmr171_fm_freq = f; retune(); }

_Static_assert(PMR171_FM_PRESETS == FA_PRESETS && PMR171_FM_FREQ_MIN == FA_FREQ_MIN && PMR171_FM_FREQ_MAX == FA_FREQ_MAX
               && PMR171_FM_VOL_MAX == FA_VOL_MAX, "the glue and firmware/fmapp agree");

void Pmr171Fm_Seek(int up)
{
    if (pmr171_fm_open && !closing)
        (void)fmchip_seek(&fm, HAL_GetTick(), up);
}

void Pmr171Fm_Screen(fa_screen_t *o)
{
    static const uint8_t err[] = { FA_E_NONE, FA_E_MODEL, FA_E_TX, FA_E_CHIP, FA_E_IO, FA_E_MUSIC };   /* pmr171_fm_result_t's order */
    memset(o, 0, sizeof *o);
    o->open = pmr171_fm_open && !closing;
    o->starting = o->open && (fm.state == FMCHIP_RESET || fm.state == FMCHIP_WARMUP);
    o->seeking = o->open && fm.state == FMCHIP_SEEKING;
    o->err = fmchip_share_stuck(&share, FMCHIP_SRC_FM) ? FA_E_STUCK   /* the close given up (FMCHIP_CLOSE_TRIES) */
           : last_error < sizeof err ? err[last_error] : FA_E_IO;
    o->rssi = fm.rssi;
    o->stereo = fm.stereo;
    o->vol = pmr171_fm_vol;
    o->freq = pmr171_fm_freq;
    o->preset = -1;
}
void Pmr171Fm_SetVol(uint8_t v)
{
    pmr171_fm_vol = v;
    if (pmr171_fm_open && !closing) (void)fmchip_volume(&fm, pmr171_fm_vol);
}

int Pmr171Fm_MenuItem(unsigned item, int var, unsigned mode, char *o, const char **txt)
{
    static const char *const why[] = { "OFF", "no model row", "not in TX", "no FM chip", "bus error", "BT MUSIC" };
    const int step = mode == 1 ? (var > 0) - (var < 0) : 0;
    const int open = pmr171_fm_open && !closing;
    int changed = 0;
    switch (item)
    {
    case 0: /* on/off, not saved */
        if (step > 0 && !pmr171_fm_open) (void)Pmr171Fm_Open();
        if ((step < 0 || mode == 2) && pmr171_fm_open) Pmr171Fm_Close();
        *txt = pmr171_fm_open ? (closing ? "closing" : "ON") : why[last_error < 6 ? last_error : 4];
        break;
    case 1: /* frequency, 100 kHz steps, the band ends wrapping */
        if (step || mode == 2)
        {
            pmr171_fm_freq = mode == 2 ? PMR171_FM_FREQ_DEFAULT : fmchip_step(pmr171_fm_freq, step > 0);
            retune();
            changed = 1;
        }
        show_freq(o, 0, pmr171_fm_freq);
        break;
    case 2: /* seek: right up, left down */
        if (step && open && fmchip_seek(&fm, HAL_GetTick(), step > 0) == FMCHIP_OK)
            last_event = FMCHIP_EV_NONE;
        *txt = !open ? "FM off" : fm.state == FMCHIP_SEEKING ? "seeking"
             : last_event == FMCHIP_EV_SEEK_FOUND ? "found" : last_event == FMCHIP_EV_SEEK_FAILED ? "none found" : "turn to seek";
        break;
    case 3: /* volume 0-15 */
    {
        int v = mode == 2 ? (int)PMR171_FM_VOL_DEFAULT : (int)pmr171_fm_vol + step;
        if (v < 0) v = 0;
        if (v > (int)PMR171_FM_VOL_MAX) v = PMR171_FM_VOL_MAX;
        if (v != pmr171_fm_vol)
        {
            pmr171_fm_vol = (uint8_t)v;
            if (open) (void)fmchip_volume(&fm, pmr171_fm_vol);
            changed = 1;
        }
        snprintf(o, 32, "%2u", (unsigned)pmr171_fm_vol);
    }
        break;
    case 4: /* pick a preset; a stored one is tuned */
        if (step)
        {
            preset = (uint8_t)((preset + PMR171_FM_PRESETS + (unsigned)step) % PMR171_FM_PRESETS);
            const uint16_t f = pmr171_fm_presets[preset];
            if (f >= PMR171_FM_FREQ_MIN && f <= PMR171_FM_FREQ_MAX && f != pmr171_fm_freq)
            {
                pmr171_fm_freq = f;
                retune();
                changed = 1;
            }
        }
        if (pmr171_fm_presets[preset] >= PMR171_FM_FREQ_MIN && pmr171_fm_presets[preset] <= PMR171_FM_FREQ_MAX)
            show_freq(o, preset + 1u, pmr171_fm_presets[preset]);
        else
            snprintf(o, 32, "P%u empty", preset + 1u);
        break;
    case 5: /* DEFLT stores the frequency in the picked preset */
        if (mode == 2)
        {
            pmr171_fm_presets[preset] = pmr171_fm_freq;
            changed = 1;
        }
        snprintf(o, 32, "P%u: DEFLT", preset + 1u);
        break;
    case 6: /* read only: signal and stereo, as of the last draw */
        if (open && fm.state == FMCHIP_READY)
            snprintf(o, 32, "RSSI %u %s", (unsigned)fm.rssi, fm.stereo ? "ST" : "MONO");
        else
            *txt = "FM off";
        break;
    default:
        break;
    }
    return changed;
}

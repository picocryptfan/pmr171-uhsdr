/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: broadcast FM glue (see pmr171_fm_glue.h).
 */
#include <stdio.h>
#include "uhsdr_board.h"
#include "radio_management.h"
#include "fmchip.h"
#include "rfpath.h"
#include "pmr171_expander_glue.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_fm_glue.h"

_Static_assert(PMR171_FM_ADDR7 == FMCHIP_ADDR7, "the bus call is fixed to the chip's address");
_Static_assert(PMR171_FM_FREQ_DEFAULT == FMCHIP_F_DEFAULT && PMR171_FM_FREQ_MIN == FMCHIP_F_MIN
               && PMR171_FM_FREQ_MAX == FMCHIP_F_MAX && PMR171_FM_VOL_MAX == FMCHIP_VOL_MAX, "fmchip's range");

uint16_t pmr171_fm_freq = PMR171_FM_FREQ_DEFAULT;
uint8_t  pmr171_fm_vol = PMR171_FM_VOL_DEFAULT;
uint16_t pmr171_fm_presets[PMR171_FM_PRESETS];

static fmchip_t fm;
static const fmchip_audio_t *row;  /* the audio lines in use while open */
static uint8_t before[3];          /* each line's level before open */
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

static const fmchip_line_t *line(unsigned i)
{
    return i == 0 ? &row->rx_audio : i == 1 ? &row->source : &row->fm_audio;
}
static int set_line(unsigned i, int level)
{
    const fmchip_line_t *l = line(i);
    return expander_set_bit(&pmr171_expanders, l->exp, l->bit, level) == EXP_OK;
}

pmr171_fm_result_t Pmr171Fm_Open(void)
{
    uint16_t in = 0;
    uint8_t a = 0;
    if (pmr171_fm_open)
        return closing ? PMR171_FM_IO : PMR171_FM_OK;
    if (ts.txrx_mode != TRX_MODE_RX)
        return last_error = PMR171_FM_IN_TX;
    row = NULL;
    if (expander_read_inputs(&pmr171_expanders, 6, &in) == EXP_OK && rfp_variant_a_from_inputs(in, &a) == RFP_OK)
        row = fmchip_audio_for(pmr171_rfpath_model, a);
    if (!row)
        return last_error = PMR171_FM_NO_MODEL;
    fmchip_init(&fm, &fm_bus);
    const fmchip_status_t s = fmchip_start(&fm, HAL_GetTick(), pmr171_fm_freq, pmr171_fm_vol);
    if (s != FMCHIP_OK)
        return last_error = (s == FMCHIP_UNKNOWN_ID ? PMR171_FM_NO_CHIP : PMR171_FM_IO);
    pmr171_fm_open = 1; /* TX refused from here on */
    for (unsigned i = 0; i < 3; i++)
        before[i] = (uint8_t)(expander_output(&pmr171_expanders, line(i)->exp) >> line(i)->bit & 1u);
    last_error = PMR171_FM_OK;
    last_event = FMCHIP_EV_NONE;
    if (expander_fm_audio(&pmr171_expanders, 1) != EXP_OK
            || !set_line(0, row->rx_audio.open_level) || !set_line(1, row->source.open_level)
            || !set_line(2, row->fm_audio.open_level))
    {
        Pmr171Fm_Close();
        return last_error = PMR171_FM_IO;
    }
    return PMR171_FM_OK;
}

void Pmr171Fm_Close(void)
{
    if (!pmr171_fm_open || !row)
        return;
    if (!closing)
        (void)fmchip_stop(&fm); /* 02h = 0 */
    closing = 1;
    int ok = 1;
    for (unsigned i = 3; i-- > 0;)
        ok &= set_line(i, before[i]);
    /* TX stays refused until the source bit is back and the hold released; the poll retries. */
    if (ok && expander_fm_audio(&pmr171_expanders, 0) == EXP_OK)
    {
        closing = 0;
        pmr171_fm_open = 0;
    }
}

void Pmr171Fm_Poll(void)
{
    if (!pmr171_fm_open)
        return;
    if (closing)
    {
        Pmr171Fm_Close();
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
        Pmr171Fm_Close();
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

bool Pmr171Fm_MenuItem(unsigned item, int var, unsigned mode, char *o, const char **txt)
{
    static const char *const why[] = { "OFF", "no model row", "not in TX", "no FM chip", "bus error" };
    const int step = mode == 1 ? (var > 0) - (var < 0) : 0;
    const int open = pmr171_fm_open && !closing;
    bool changed = false;
    switch (item)
    {
    case 0: /* on/off, not saved */
        if (step > 0 && !pmr171_fm_open) (void)Pmr171Fm_Open();
        if ((step < 0 || mode == 2) && pmr171_fm_open) Pmr171Fm_Close();
        *txt = pmr171_fm_open ? (closing ? "closing" : "ON") : why[last_error < 5 ? last_error : 4];
        break;
    case 1: /* frequency, 100 kHz steps, the band ends wrapping */
        if (step || mode == 2)
        {
            pmr171_fm_freq = mode == 2 ? PMR171_FM_FREQ_DEFAULT : fmchip_step(pmr171_fm_freq, step > 0);
            retune();
            changed = true;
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
            changed = true;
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
                changed = true;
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
            changed = true;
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

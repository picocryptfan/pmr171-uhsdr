/* SPDX-License-Identifier: GPL-3.0-or-later
 * The MODE key on the radio (pmr171_modekey_glue.h). Each mode keeps its own filter through
 * UHSDR's mode change; the modes glue moves to the mode's home screen when it sees the
 * change. A change during an FT8 send stops it: the FT8 glue's send_tick sees the mode or
 * id 523 change (stop 9, FXR_S_MODE). decoders-mode: the mode picked runs its decoder (523 or 540)
 * and the one left stops; a digital mode starts on um_dial_start's frequency, sideband and
 * filter, and the frequency it is left at is kept for its band (not forced; RAM only, gone at
 * power off). Receive only: refused while sending or tuning, and nothing here keys. */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "radio_management.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_modekey_glue.h"
#include "uikeys.h"
#include "pmr171_dec_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "audio_driver.h"
#include "audio_filter.h"
#include "uimodes.h"
#include "sbflip.h"

_Static_assert(UK_ID_MODE_KEYS == EEPROM_PMR171_MODE_KEYS, "the MODE key's id");
_Static_assert(PMR171_MODE_KEYS_DEF == UK_MODE_KEYS_DEF && PMR171_MODE_KEYS_ALL == UK_MODE_KEYS_ALL, "the press list's bits");

static uint8_t sb_mem[UK_MODES];           /* sideband-free: each mode's last sideband (uk_sb_*), RAM only */
static uint8_t last_ft = 1, last_js = 3;   /* id 523's last FT8 or FT4, and last JS8 submode */
static uint32_t dial_mem[UM_DIAL_ROWS];    /* the operator's last frequency per dial row: mode and band */
uint16_t pmr171_dial_keep[UM_DIAL_KEEP_IDS];   /* small-fixes: the most recent of them, saved with the settings (826-873) */
static uint8_t dial_restored;                /* keep put back in dial_mem, once, after the settings load */
_Static_assert(UM_DIAL_KEEP_IDS == PMR171_DIAL_KEEP_IDS && EEPROM_PMR171_DIAL_KEEP + PMR171_DIAL_KEEP_IDS <= EEPROM_FIRST_UNUSED,
               "the kept frequencies' store ids");
_Static_assert((int)UM_RG_ITU1 == (int)TXP_REGION_ITU1 && (int)UM_RG_ITU2 == (int)TXP_REGION_ITU2 && (int)UM_RG_ITU3 == (int)TXP_REGION_ITU3
               && (int)UM_RG_CANADA == (int)TXP_REGION_CANADA && (int)UM_RG_US == (int)TXP_REGION_US, "the regions as txp_region_t");

/* The nearest of UHSDR's filter paths to hz for the mode (as pmr171_oproto_glue.c set_filter). */
static void set_filter(uint32_t hz)
{
    const uint16_t fmode = AudioFilter_GetFilterModeFromDemodMode(ts.dmod_mode);
    uint8_t best = 0;
    uint32_t best_d = UINT32_MAX;
    for (uint8_t p = 1; p < AUDIO_FILTER_PATH_NUM; p++) {
        if (!AudioFilter_IsApplicableFilterPath(PATH_ALL_APPLICABLE, fmode, p))
            continue;
        const uint32_t w = FilterInfo[FilterPathInfo[p].filter_select_id].width;
        const uint32_t d = w > hz ? w - hz : hz - w;
        if (d < best_d) { best_d = d; best = p; }
    }
    if (best == 0 || best == ts.filter_path)
        return;
    ts.filter_path_mem[fmode][0] = best;
    AudioDriver_SetProcessingChain(ts.dmod_mode, false);
    UiDriver_UpdateDisplayAfterParamChange();
}

static void note(void)
{
    const uint8_t v = pmr171_ft8_mode;
    if (v == 1u || v == 2u) last_ft = v;
    else if (v >= 3u && v <= 6u) last_js = v;
}

unsigned Pmr171ModeKey_Now(void)
{
    note();
    unsigned base = UK_MODES;
    switch (ts.dmod_mode)
    {
    case DEMOD_LSB: base = UK_MD_LSB; break;
    case DEMOD_USB: base = UK_MD_USB; break;
    case DEMOD_CW:  base = UK_MD_CW; break;
    case DEMOD_AM:  base = UK_MD_AM; break;
    case DEMOD_FM:  base = UK_MD_FM; break;
    case DEMOD_DIGI:
        base = ts.digital_mode == DigitalMode_RTTY ? UK_MD_RTTY : ts.digital_mode == DigitalMode_BPSK ? UK_MD_PSK
             : ts.digital_mode == DigitalMode_None ? UK_MD_DIGI : UK_MODES;
#ifdef USE_FREEDV
        if (ts.digital_mode == DigitalMode_FreeDV) base = UK_MD_FDV;
#endif
        break;
    default: break;
    }
    const unsigned h = uk_mode_heard(base, pmr171_ft8_mode, pmr171_decoder);
    if (ts.dmod_mode == DEMOD_LSB || ts.dmod_mode == DEMOD_USB)
        uk_sb_note(sb_mem, h, ts.dmod_mode == DEMOD_LSB);   /* a flip by any way in (STATE_SET, CAT) is the mode's pick */
    return h;
}

int Pmr171ModeKey_Set(unsigned m)
{
    if (m >= UK_MODES || ts.tune || ts.txrx_mode != TRX_MODE_RX)
        return 0;
    const unsigned was = Pmr171ModeKey_Now();   /* note()s too */
    const int flip = uk_sb_flip(was, ts.dmod_mode == DEMOD_LSB, m);
    if (flip >= 0)
    {   /* sideband-free: LSB or USB picked in a mode that keeps itself: the sideband flips, mode and dial stay */
        uk_sb_note(sb_mem, was, flip);
        UiDriver_SetDemodMode(flip ? DEMOD_LSB : DEMOD_USB);
        return 1;
    }
    const uint32_t hz = df.tune_new;
    if (!dial_restored)
    {
        um_dial_restore(pmr171_dial_keep, pmr171_region, dial_mem);   /* the last start's, saved at power off */
        dial_restored = 1;
    }
    um_dial_leave(was, pmr171_region, hz, dial_mem);   /* the frequency the old mode is left at, for next time */
    um_dial_keep(pmr171_dial_keep, was, pmr171_region, hz);   /* and kept over power off */
    um_dial_t d = um_dial_digital(m) ? um_dial_start(m, pmr171_region, hz, dial_mem) : (um_dial_t){ 0, 0, UM_SB_USB, 0 };
    uint8_t dm = DEMOD_USB, dig = DigitalMode_None;
    switch (m)
    {
    case UK_MD_LSB: dm = DEMOD_LSB; break;
    case UK_MD_CW:  dm = DEMOD_CW; break;   /* CW keeps its side */
    case UK_MD_AM:  dm = DEMOD_AM; break;
    case UK_MD_FM:  dm = DEMOD_FM; break;
    case UK_MD_DIGI: dm = DEMOD_DIGI; break;   /* no codec: the USB sound card's audio */
    case UK_MD_RTTY: dm = DEMOD_DIGI; dig = DigitalMode_RTTY; break;
    case UK_MD_PSK:  dm = DEMOD_DIGI; dig = DigitalMode_BPSK; break;
#ifdef USE_FREEDV
    case UK_MD_FDV:  dm = DEMOD_DIGI; dig = DigitalMode_FreeDV; break;
#else
    case UK_MD_FDV:  return 0;   /* not in this image */
#endif
    case UK_MD_APRS: dm = DEMOD_FM; break;
    default: break;   /* USB, FT8, FT4, JS8, WSPR, Olivia, NavTex, DSC, Feld Hell, SSTV, WeFax */
    }
    if (d.hz)
        dm = d.sb == UM_SB_LSB ? DEMOD_LSB : d.sb == UM_SB_FM ? DEMOD_FM : DEMOD_USB;
    if (uk_sb_mode(m) && (dm == DEMOD_USB || dm == DEMOD_LSB))
    {   /* sideband-free: USB the first time, then the mode's last pick; a table dial moves up 3 kHz on LSB, so
         * the passband holds the same signals (sbflip.h), a remembered one is where the user left it */
        const bool lsb = uk_sb_pick(sb_mem, m);
        if (lsb && d.hz && !d.remembered && dm == DEMOD_USB) d.hz += SBF_SPAN_HZ;
        dm = lsb ? DEMOD_LSB : DEMOD_USB;
    }
    Pmr171Ft8_SetMode(uk_mode_523(m, last_ft, last_js));
    pmr171_decoder = uk_mode_dec(m, d.hz ? d.hz : hz);   /* 0 stops the one running */
    if (dm == DEMOD_DIGI)
    {
        if (ts.dmod_mode == DEMOD_DIGI && ts.digital_mode != dig)
            UiDriver_SetDemodMode(DEMOD_USB);   /* the old codec off first */
        ts.digital_mode = dig;
    }
    UiDriver_SetDemodMode(dm);
    if (d.hz)
    {
        df.tune_new = d.hz;
        UiDriver_FrequencyUpdateLOandDisplay(true);
        if (d.width)
            set_filter(d.width);
    }
    return um_dial_digital(m) && !d.hz ? 2 : 1;
}

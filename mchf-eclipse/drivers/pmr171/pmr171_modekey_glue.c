/* SPDX-License-Identifier: GPL-3.0-or-later
 * The MODE key on the radio (pmr171_modekey_glue.h). Each mode keeps its own filter through
 * UHSDR's mode change; the modes glue moves to the mode's home screen when it sees the
 * change. A change during an FT8 send stops it: the FT8 glue's send_tick sees the mode or
 * id 523 change (stop 9, FXR_S_MODE). */
#include "uhsdr_board.h"
#include "ui_driver.h"
#include "ui_configuration.h"
#include "radio_management.h"
#include "pmr171_ft8_glue.h"
#include "pmr171_modekey_glue.h"
#include "uikeys.h"

_Static_assert(UK_ID_MODE_KEYS == EEPROM_PMR171_MODE_KEYS, "the MODE key's id");
_Static_assert(PMR171_MODE_KEYS_DEF == UK_MODE_KEYS_DEF && PMR171_MODE_KEYS_ALL == UK_MODE_KEYS_ALL, "the press list's bits");

uint16_t pmr171_mode_keys = PMR171_MODE_KEYS_DEF;
static uint8_t last_ft = 1, last_js = 3;   /* id 523's last FT8 or FT4, and last JS8 submode */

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
    return uk_mode_of(base, pmr171_ft8_mode);
}

int Pmr171ModeKey_Set(unsigned m)
{
    if (m >= UK_MODES || ts.tune || ts.txrx_mode != TRX_MODE_RX)
        return 0;
    note();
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
    default: break;   /* USB, FT8, JS8, WSPR */
    }
    Pmr171Ft8_SetMode(uk_mode_523(m, last_ft, last_js));
    if (dm == DEMOD_DIGI)
    {
        if (ts.dmod_mode == DEMOD_DIGI && ts.digital_mode != dig)
            UiDriver_SetDemodMode(DEMOD_USB);   /* the old codec off first */
        ts.digital_mode = dig;
    }
    UiDriver_SetDemodMode(dm);
    if (m == UK_MD_WSPR)
    {
        const uint32_t dial = uk_wspr_dial(df.tune_new);   /* the band's WSPR dial; none leaves it */
        if (dial)
        {
            df.tune_new = dial;
            UiDriver_FrequencyUpdateLOandDisplay(true);
        }
    }
    return 1;
}

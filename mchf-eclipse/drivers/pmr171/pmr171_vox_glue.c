/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: VOX on USB audio and the OUT-BAND-EN recall rule.
 * The USB interrupt only counts packets (usbd_audio_if.c); the level is read
 * here, from the main loop.  A VOX key-up is asked for through the same entry
 * as CAT TX (RadioManagement_Request_TxOn), so it meets the same TX check in
 * RadioManagement_SwitchTxRx: the hardware bound, the TX protection, TX lock
 * and region lock.  Under -DPMR171_RX_ONLY that entry refuses it.
 */
#include "uhsdr_board.h"
#include "radio_management.h"
#include "usbd_audio_if.h"
#include "vox.h"
#include "bandpull.h"
#include "pmr171_vox_glue.h"

uint8_t pmr171_band_pull = BANDPULL_DEFAULT;
uint8_t pmr171_vox_en = VOX_ENABLE_DEFAULT;
uint8_t pmr171_vox_threshold = VOX_THRESHOLD_DEFAULT;

#define VOX_PEEK 96u   /* one 1 ms packet, 48 kHz stereo */

static struct vox vox;
static uint32_t last_pkts;
static bool started;

void Pmr171Vox_Tick(void)
{
    if (!started) {
        vox_init(&vox);
        last_pkts = UsbdAudio_OutPackets();
        started = true;
    }
    const uint32_t n = UsbdAudio_OutPackets();
    const uint32_t pk = n - last_pkts;
    last_pkts = n;
    uint8_t level = 0;
    if (pk) {
        int16_t s[VOX_PEEK];
        level = vox_peak_level(s, UsbdAudio_OutRecent(s, VOX_PEEK));
    }
    const struct vox_in in = {
        .enable = pmr171_vox_en != 0,
        .threshold = pmr171_vox_threshold,
        .usb_source = ts.tx_audio_source == TX_AUDIO_DIG || ts.tx_audio_source == TX_AUDIO_DIGIQ,
        .usb_up = UsbdAudio_OutUp(),
        .tx_on = ts.txrx_mode == TRX_MODE_TX || ts.tune,
        .pending = ts.ptt_req,
    };
    switch (vox_tick(&vox, &in, pk > VOX_WINDOW ? VOX_WINDOW : (unsigned)pk, level)) {
    case VOX_KEY:
        if (RadioManagement_IsTxDisabled() == false)  /* as CAT TX; otherwise vox sees no TX and drops it */
            RadioManagement_Request_TxOnVox();   /* the stock's PTT source 2 (0x0806bf82, keyup-exp-3) */
        break;
    case VOX_UNKEY:
        RadioManagement_Request_TxOff();
        break;
    default:
        break;
    }
}

int Pmr171Vox_Holding(void)
{
    return vox.keyed != 0;
}

int Pmr171Vox_Locked(void)
{
    return vox_locked(&vox) != 0;
}

uint32_t Pmr171BandPull_Band(uint32_t hz, const BandInfo *b)
{
    if (b == NULL || RadioManagement_IsGenericBand(b))
        return hz;
    return bandpull_apply(hz, b->tune, b->size, pmr171_band_pull != 0);
}

uint32_t Pmr171BandPull_Recall(uint32_t hz)
{
    const BandInfo *in = RadioManagement_GetBand(hz);
    if (pmr171_band_pull == 0 || (in != NULL && !RadioManagement_IsGenericBand(in)))
        return hz;
    return Pmr171BandPull_Band(hz, ts.band);
}

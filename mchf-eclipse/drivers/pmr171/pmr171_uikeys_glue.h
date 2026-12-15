/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: our key map on the main screen (firmware/uikeys). Key events come from the
 * key scan (pmr171_keys_glue.c), are queued, and are acted on in the main loop
 * (UiDriver_KeyboardProcessOldClicks). UHSDR's own key path is gone (legacy-keys): its menu
 * gets our keys through uk_menu_key, and channel mode's MODE and BW go through Pmr171UiKeys_ChanKey.
 */
#ifndef PMR171_UIKEYS_GLUE_H
#define PMR171_UIKEYS_GLUE_H

#include <stddef.h>
#include <stdint.h>
#include "mainview.h"

/* UHSDR's own actions, run in ui_driver.c (its static UiAction functions). */
enum {
    P171_UA_MENU = 1, P171_UA_MODE, P171_UA_SIDEBAND, P171_UA_FILTER, P171_UA_SWAP,
    P171_UA_COPY, P171_UA_VFOMEM, P171_UA_DISPLAY, P171_UA_BURST
};
int UiDriver_Pmr171Action(int action);   /* 0: not one of UHSDR's */
void UiDriver_Pmr171FilterTurn(int32_t detents);   /* bw-cycle part 2: the knob on BW's open width */
bool Pmr171UiKeys_BwOpen(void);   /* BW has the width open: drawn in the amber */

/* Who has the keys (uikeys.h UK_S_*): the main screen, UHSDR's menu while its opening
 * key is down, or UHSDR's menu after. stable is the held keys. */
unsigned Pmr171UiKeys_Who(uint32_t stable);
/* A key event from the scan (stock code). */
void Pmr171UiKeys_Event(bool is_long, uint8_t code);
bool Pmr171UiKeys_TxStop(void);   /* a key ends a carrier or a panel FT8 run first: true when it was the stop */
/* Channel mode's MODE and BW (uikeys.h UK_R_CHAN_MAP): their row of uk_map(UK_SCR_CHAN). */
void Pmr171UiKeys_ChanKey(bool is_long, uint8_t code);
/* A double press (keys_double), for the codes Pmr171UiKeys_DoubleCodes gave: the main
 * screen's keys with a double action (uikeys.h uk_double_codes), none elsewhere. */
void Pmr171UiKeys_Double(uint8_t code);
uint32_t Pmr171UiKeys_DoubleCodes(void);
void Pmr171UiKeys_OpenPanel(unsigned panel);   /* SET's CW keyer row: a uk_panel over the home screen */
/* The knob's detents; true when ours took them (the band list is open). */
bool Pmr171UiKeys_TakeTurn(int32_t detents);
void Pmr171UiKeys_TuneBand(uint32_t hz);   /* dial-fix: the link's STATE_SET, with the band memory */
/* Main loop: act on the queued keys, the key line's 5 s. */
void Pmr171UiKeys_Poll(void);
/* True while the band list covers the spectrum (its redraw waits). */
bool Pmr171UiKeys_Covers(void);
void Pmr171UiKeys_SetStep(unsigned i);   /* SET's step row: uk_steps index */
void Pmr171UiKeys_Uncover(void);         /* the main view drawn again whole, a part a main-loop pass (linked-off-2) */
void Pmr171UiKeys_UncoverClear(uint16_t x, uint16_t w);   /* the same after a clear of columns x..x+w, a band a pass; hidden till then */
int Pmr171UiKeys_Uncovering(void);       /* a staged uncover not yet done (int: ui_spectrum.c declares it so) */
/* The key line: a message, or NULL and the pairs. */
const char* Pmr171UiKeys_Message(void);
/* keys-ind: the main screen's lasting notice (TX off, muted: which key undoes it), or NULL */
const char* Pmr171UiKeys_Notice(void);
const mv_key_t* Pmr171UiKeys_Bar(size_t* n);
/* The hand mic's key as a panel code bit (ADC3 inputs 7 and 10), 0 for none or in TX. */
uint32_t Pmr171UiKeys_MicRaw(void);
/* The DEMOD_ mode a band memory loads when the store holds none for it (firmware/uikeys
 * uk_band_mode): LSB below 10 MHz, USB above, FM on 2 m and 70 cm, AM on the air band. */
uint8_t Pmr171UiKeys_BandMode(uint32_t hz);

/* The key scan's next events are a link's (true) or the radio's own; the queue keeps it, so a link's
 * key queued before the update's question came up is dropped there. */
void Pmr171UiKeys_FromLink(bool link);
bool Pmr171UiKeys_Queued(void);   /* review-fixes-2: a key or turn waits for Pmr171UiKeys_Poll */
int32_t Pmr171UiKeys_XitHz(void);                    /* dead-keys: R/X's XIT in Hz, 0 unless picked */
void Pmr171UiKeys_RxText(char* buf, size_t n);        /* dead-keys: "RIT +120", "XIT -200" or "" */
void Pmr171UiKeys_SetXit(int16_t steps);              /* cat-fill: CAT's XIT, 20 Hz steps */
void Pmr171UiKeys_SetRit(int16_t steps);              /* dead-keys: CAT's RIT, 20 Hz steps */

#endif

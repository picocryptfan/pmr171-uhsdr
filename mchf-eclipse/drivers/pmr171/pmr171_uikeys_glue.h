/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: our key map on the main screen (firmware/uikeys). Key events come from the
 * key scan (pmr171_keys_glue.c), are queued, and are acted on in the main loop
 * (UiDriver_KeyboardProcessOldClicks). UHSDR's own buttons get the keys only while its
 * menu is open (MENU held opens it, until the apps screen exists).
 */
#ifndef PMR171_UIKEYS_GLUE_H
#define PMR171_UIKEYS_GLUE_H

#include <stddef.h>
#include <stdint.h>
#include "mainview.h"

/* UHSDR's own actions, run in ui_driver.c (its static UiAction functions). */
enum {
    P171_UA_MENU = 1, P171_UA_MODE, P171_UA_SIDEBAND, P171_UA_FILTER, P171_UA_SWAP,
    P171_UA_COPY, P171_UA_VFOMEM, P171_UA_DISPLAY, P171_UA_NOTCH, P171_UA_DSP_OFF, P171_UA_SPLIT
};
int UiDriver_Pmr171Action(int action);   /* 0: not one of UHSDR's */
void UiDriver_Pmr171QuickSplit(uint32_t hz);   /* copy A to B, B up hz, split on (SPLIT hold) */

/* Who has the keys (uikeys.h UK_S_*): the main screen, UHSDR's menu while its opening
 * key is down, or UHSDR's menu after. stable is the held keys. */
unsigned Pmr171UiKeys_Who(uint32_t stable);
/* A key event from the scan (stock code). */
void Pmr171UiKeys_Event(bool is_long, uint8_t code);
/* A double press (keys_double), for the codes Pmr171UiKeys_DoubleCodes gave: the main
 * screen's keys with a double action (uikeys.h uk_double_codes), none elsewhere. */
void Pmr171UiKeys_Double(uint8_t code);
uint32_t Pmr171UiKeys_DoubleCodes(void);
/* SET's MODE key row: the mode list, as MODE twice opens it. */
void Pmr171UiKeys_OpenModes(void);
/* The knob's detents; true when ours took them (the band list is open). */
bool Pmr171UiKeys_TakeTurn(int32_t detents);
/* Main loop: act on the queued keys, the key line's 5 s. */
void Pmr171UiKeys_Poll(void);
/* True while the band list covers the spectrum (its redraw waits). */
bool Pmr171UiKeys_Covers(void);
void Pmr171UiKeys_SetStep(unsigned i);   /* SET's step row: uk_steps index */
void Pmr171UiKeys_Uncover(void);         /* the main view drawn again whole */
/* The key line: a message, or NULL and the pairs. */
const char* Pmr171UiKeys_Message(void);
const mv_key_t* Pmr171UiKeys_Bar(size_t* n);
/* The hand mic's key as a panel code bit (ADC3 inputs 7 and 10), 0 for none or in TX. */
uint32_t Pmr171UiKeys_MicRaw(void);
/* The DEMOD_ mode a band memory loads when the store holds none for it (firmware/uikeys
 * uk_band_mode): LSB below 10 MHz, USB above, FM on 2 m and 70 cm, AM on the air band. */
uint8_t Pmr171UiKeys_BandMode(uint32_t hz);

#endif

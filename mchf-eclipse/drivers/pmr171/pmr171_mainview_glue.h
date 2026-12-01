/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the main view (firmware/mainview, docs/screen-mockup.html) on
 * UHSDR's LCD layer. UHSDR draws the frequency digits, the second frequency, the spectrum
 * and the waterfall where this places them; this draws the status strip, the S-meter, the
 * VFO line's labels and the key labels, and UHSDR's other boxes are left off.
 */
#ifndef PMR171_MAINVIEW_GLUE_H
#define PMR171_MAINVIEW_GLUE_H

#include <stdint.h>
#include "mainview.h"

/* Board variant A for the layout lookup; 0 (any) until something reads it. */
extern uint8_t pmr171_mainview_variant_a;

/* The layout row for this radio (model id and variant A), the build's model's if none. */
const mv_layout_t* Pmr171MainView_Layout(void);
/* Points ts.Layout at a copy of the 320x240 layout with the main view's positions, and
 * sets the spectrum's split. Before UiSpectrum_Init. */
void Pmr171MainView_ApplyLayout(void);
/* The status strip's and key line's backgrounds, the S-meter scale, then Refresh. */
void Pmr171MainView_DrawFrame(void);
/* Redraws the status strip text and the VFO line's labels from the radio state. */
void Pmr171MainView_Refresh(void);
/* The S-meter scale, and its bar from UHSDR's S-meter count (0-34). */
void Pmr171MainView_SMeterScale(void);
void Pmr171MainView_SMeter(uint8_t count);
/* Key labels on or off (ui-keys: 5 s after a key press, or always on in SET). */
void Pmr171MainView_SetKeyBar(bool on);
bool Pmr171MainView_KeyBarOn(void);

#endif

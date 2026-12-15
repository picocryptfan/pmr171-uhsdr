/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the main view (firmware/mainview, docs/screen-mockup.html) on
 * UHSDR's LCD layer. UHSDR draws the frequency digits, the second frequency, the spectrum
 * and the waterfall where this places them; this draws the status strip, the S-meter, the
 * VFO line's labels and the key labels, and UHSDR's other boxes are left off.
 */
#ifndef PMR171_MAINVIEW_GLUE_H
#define PMR171_MAINVIEW_GLUE_H

#include <stdint.h>
#include <stddef.h>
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
void Pmr171MainView_DrawFramePart(int part);   /* linked-off-3: 0 the top area's rows, 1 the meter's scale and the key line */
/* Redraws the status strip text and the VFO line's labels from the radio state. */
void Pmr171MainView_Refresh(void);
/* The S-meter scale, and its bar from UHSDR's S-meter count (0-34). */
void Pmr171MainView_SMeterScale(void);
void Pmr171MainView_SMeter(uint8_t count);
/* RX the S-meter, TX forward power in watts in red, in the same bar (smeter-fix) */
void Pmr171MainView_MeterMode(bool tx);
void Pmr171MainView_TxPower(float watts);
/* Key labels on or off (ui-keys: 5 s after a key press, or always on in SET). */
void Pmr171MainView_SetKeyBar(bool on);
/* the waterfall rows to draw from y, h tall: those above the key line while it shows */
uint16_t Pmr171MainView_WaterfallRows(uint16_t y, uint16_t h);
bool Pmr171MainView_KeyBarOn(void);
/* The five layouts (mainview.h mv_disp): set (SET, the menu), step (NR hold), their names */
void Pmr171MainView_SetDisplay(uint8_t d);
void Pmr171MainView_NextDisplay(void);
const char* Pmr171MainView_DisplayName(uint8_t d);

/* The spectrum's colours from the layout row (ui_spectrum.c under PMR171_BOARD). */
typedef struct { uint16_t bg, fill, top, passband, grid, centre, tx; } pmr171_mv_scope_t;
const pmr171_mv_scope_t* Pmr171MainView_Scope(void);
void Pmr171MainView_Alert(const char* s, uint16_t colour, int cur);   /* the alert line over the spectrum; "" clears; cur: a cursor's character or -1 */
void Pmr171MainView_AlertDraw(bool scope_pass);                       /* after a scope (true) or waterfall (false) update */
void UiSpectrum_Pmr171Repaint(uint16_t x, uint16_t y, uint16_t w, uint16_t h);   /* ui_spectrum.c: background, grid and centre line in a box */
/* The waterfall's n colours from the row's palette (the mockup's PAL). */
void Pmr171MainView_WaterfallPalette(uint16_t* out, size_t n);
/* The step underline under its digit (bigFreq), after each frequency redraw. */
void Pmr171MainView_StepMark(void);
/* The supply voltage at the strip's right, White for normal (drawn dim). */
void Pmr171MainView_Voltage(const char* digits, uint16_t colour);
/* the VFO line's right: S units (0, the default) or dBm (1); the supply is the strip's alone; ui-keys puts NextMeter on PWR short */
void Pmr171MainView_NextMeter(void);
uint8_t Pmr171MainView_Meter(void);
void Pmr171MainView_Dbm(int dbm);
void Pmr171MainView_DbmHz(int dbm);   /* dead-settings: sm.dbmhz, for Signal in dBm per Hz */
bool Pmr171MainView_Active(void);
void Pmr171MainView_Popup(bool on);  /* a popup is up: no part draws (it would cover the popup) but the key bar */
void Pmr171MainView_Hide(bool on);   /* an apps screen covers the main view: its draws stop */
unsigned Pmr171MainView_Covers(void);   /* linked-off-2: counts each Hide or Popup on */
uint16_t Pmr171MainView_Amber(void);
uint16_t Pmr171MainView_Dim(void);
/* vfoLine: the label at the line's left, then one space and the frequency (no blank cells); moves
 * TUNE_SFREQ.x to put the frequency's first digit there.  Call before drawing that frequency. */
void Pmr171MainView_VfoFreqAt(uint64_t freq);
bool Pmr171MainView_Freq(uint64_t hz, uint16_t colour, bool vfo_line);   /* bigFreq or the VFO line in P171 Mono; false: not the main view */
uint16_t Pmr171MainView_VfoFreqMin(void);   /* the first digit's x: nothing of the frequency left of it */
/* UHSDR's encoder boxes stay off in the main view: their values are kept here for ui-keys' panels */
bool Pmr171MainView_Encoder(uint8_t row, uint8_t column, const char* label, bool active, const char* value);
const char* Pmr171MainView_EncoderValue(uint8_t row, uint8_t column, const char** label, bool* active);
/* The RTC's time at the strip's right, left of the volts (only while an RTC runs). */
void Pmr171MainView_Clock(uint8_t h, uint8_t m, uint8_t s);
/* The strip's T (the tuner: Pmr171Tuner_Icon), redrawn when it changed; its box as last drawn (false: none). */
void Pmr171MainView_TunerIcon(void);
bool Pmr171MainView_TunerBox(mv_box_t* b);
/* tx-indicator: the strip's red TX mark, its box as last drawn (or where it would be); true while drawn. */
bool Pmr171MainView_TxMark(mv_box_t* b);
void Pmr171MainView_VoltsText(char* out, size_t n, bool* warn, uint16_t* colour);   /* "13.8 V", "" before a reading; colour: green, yellow or red by mv_bat_level, dim with none; warn: red */
bool Pmr171MainView_ClockText(char* out, size_t n);   /* the clock shown, "hh:mm:ss" or "hh:mm" (zone, daylight and seconds rows; st_clock_text), cut to n, while a running RTC gives a real time, else false */
uint8_t Pmr171MainView_SCount(void);        /* the last S-meter count, also while hidden */
const char* Pmr171MainView_ModeName(void);  /* the strip's mode text */
#endif

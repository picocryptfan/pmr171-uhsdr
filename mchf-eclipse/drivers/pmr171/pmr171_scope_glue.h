/* The main view's scope and waterfall drawn from firmware/scope (purge D7, scope-draw): pmr171_scope_glue.c. */
#ifndef PMR171_SCOPE_GLUE_H
#define PMR171_SCOPE_GLUE_H

#include <stdint.h>

#define SCOPE_H_MAX 320u   /* the tallest scope box: the panel's height */

#ifdef PMR171_SCOPE_OLD
extern volatile uint8_t  pmr171_scope_old;          /* 1 (over SWD): UHSDR's scope and waterfall code, for the before count */
#endif
extern volatile uint32_t pmr171_scope_cycles;       /* the last scope and waterfall update, CPU cycles */
extern volatile uint32_t pmr171_scope_cycles_max;

void Pmr171Scope_Average(float* avg, const float* mag, uint16_t n, float k);   /* state 3's average; a frame with a bin not finite dropped and counted (pmr171_diag.scope_bad) */
float Pmr171Scope_Columns(const float* avg, uint16_t n, float* cols);   /* heights and the AGC; the lowest level */
void  Pmr171Scope_Draw(const float* cols);                               /* each column's changed rows */
void  Pmr171Scope_Overlay(uint16_t y0, uint16_t y1);                     /* screen rows y0 to y1 - 1 an overlay holds; 0, 0: none (its rows back) */
void  Pmr171Scope_Forget(uint16_t x0, uint16_t x1);                      /* box columns x0 to x1 - 1 no longer as drawn */
void  Pmr171Scope_WfLine(const float* cols, uint16_t w, uint8_t* line);  /* the waterfall's new colour line */
void  Pmr171Scope_WfRow(const uint8_t* line, uint16_t w, int32_t line_hz, int32_t cur_hz, uint16_t* out);   /* a stored line, shifted, as pixels */
void  Pmr171Scope_Waterfall(uint8_t draws);                             /* the line store, and the scroll when draws */
void  Pmr171Scope_Labels(void);                                          /* the edge labels (main view) */
void  Pmr171Scope_Clear(void);                                           /* UiSpectrum_Clear's work */
void  UiSpectrum_Pmr171Zoom(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t edge, uint8_t force);   /* the text screen's zoom */
void  Pmr171Scope_FrameStart(void);
void  Pmr171Scope_FrameEnd(void);

#endif

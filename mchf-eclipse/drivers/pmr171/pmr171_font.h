/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**  PMR-171: the main view's antialiased text (P171 Mono, tools/fonts/make_font_tables.py)
**  License:   GNU GPLv3; the glyph tables: SIL OFL 1.1 (pmr171_font_OFL.txt)
************************************************************************************/
#ifndef PMR171_FONT_H
#define PMR171_FONT_H

#include <stdint.h>
#include "pmr171_font_tables.h"

/* Each glyph is one window, its cell (the advance wide, the font's height tall): every pixel
 * written once, a blend of fg and bg by the glyph's 4-bit alpha, so no clear first and no
 * read-back. Strings are UTF-8; the symbols the tables hold (— … › ▲ ▶ ▼ ◀) are drawn, other
 * characters as '?'. y is the cell's top; the baseline is Pmr171Font_Ascent rows below. */
uint16_t Pmr171Font_Print(uint16_t x, uint16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t font);   /* the x after it */
uint16_t Pmr171Font_PrintRight(uint16_t right, uint16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t font);   /* its first x */
/* glyph pixels only, blended toward bg by their alpha (the faintest skipped); the rest left as it is */
uint16_t Pmr171Font_PrintOver(uint16_t x, uint16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t font);   /* the x after it */
/* centred in the w columns from x, the rest of those columns over the font's height filled with bg */
uint16_t Pmr171Font_PrintCentered(uint16_t x, uint16_t y, uint16_t w, const char* s, uint16_t fg, uint16_t bg, uint8_t font);   /* its first x */
uint16_t Pmr171Font_Width(const char* s, uint8_t font);
uint16_t Pmr171Font_Chars(const char* s);   /* characters, UTF-8 sequences counted once */
uint8_t Pmr171Font_Height(uint8_t font);
uint8_t Pmr171Font_Ascent(uint8_t font);
/* text lost: glyphs Print cut at the panel's edge, and prints a screen refused or cut to fit;
 * panelsim fails a scene with any */
extern uint16_t pmr171_text_lost;
uint16_t Pmr171Font_Blend(uint16_t fg, uint16_t bg, uint8_t alpha);   /* alpha 0 (bg) .. 15 (fg), RGB565 */

#endif

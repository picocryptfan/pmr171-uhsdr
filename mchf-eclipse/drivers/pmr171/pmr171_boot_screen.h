/*  PMR-171 boot test screen: what the boot test (pmr171_boot_test.c) draws, in one
 *  place so the host panel simulator (tools/panelsim in pmr171-open-source) draws the
 *  same screen through its own bus.  Static inline, so the boot test's image is laid
 *  out as when this code sat in its main (tools/check-pmr171-pins.py follows the
 *  GPIO calls through it; a separate unit moved them out of its reach).
 *
 *  Licence: GNU GPLv3
 */
#ifndef PMR171_BOOT_SCREEN_H
#define PMR171_BOOT_SCREEN_H

#include "ui_lcd_st7789.h"

#ifndef PMR171_BOOT_SCREEN_FONTS_DECLARED   /* ui_lcd_hy28.c declares them its own way */
extern const sFONT GL_Font16x24, GL_Font8x12;
#endif

#define PMR171_BOOT_FG  ST7789_RGB565(255, 255, 255)
#define PMR171_BOOT_BG  0x0000
#define PMR171_BOOT_DIM ST7789_RGB565(160, 160, 160)
#define PMR171_BOOT_LOOP_Y 104

static inline char* pmr171_boot_put_u32(char* p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do { tmp[n++] = '0' + v % 10; v /= 10; } while (v);
    while (n) { *p++ = tmp[--n]; }
    *p = 0;
    return p;
}

/* panel start-up (St7789_Init), then the fixed lines; the title takes two lines,
 * as its 21 glyphs of 16 px (336) don't fit the 312 px right of x 8 */
static inline void Pmr171_BootScreen_Draw(const St7789_Bus* bus)
{
    St7789_Init(bus);
    St7789_DrawText(bus, 8, 8, "PMR-171", PMR171_BOOT_FG, PMR171_BOOT_BG, &GL_Font16x24);
    St7789_DrawText(bus, 8, 32, "open firmware", PMR171_BOOT_FG, PMR171_BOOT_BG, &GL_Font16x24);
    St7789_DrawText(bus, 8, 64, "boot test, TX compiled out", PMR171_BOOT_DIM, PMR171_BOOT_BG, &GL_Font8x12);
    St7789_DrawText(bus, 8, 80, "built " __DATE__ " " __TIME__, PMR171_BOOT_DIM, PMR171_BOOT_BG, &GL_Font8x12);
}

/* the "loop N" line, cleared to the right edge */
static inline void Pmr171_BootScreen_Loop(const St7789_Bus* bus, uint32_t loops)
{
    char line[24] = "loop ";
    pmr171_boot_put_u32(line + 5, loops);
    const uint16_t x = St7789_DrawText(bus, 8, PMR171_BOOT_LOOP_Y, line, PMR171_BOOT_FG, PMR171_BOOT_BG, &GL_Font16x24);
    St7789_FillRect(bus, x, PMR171_BOOT_LOOP_Y, ST7789_WIDTH - x, 24, PMR171_BOOT_BG);
}

#endif

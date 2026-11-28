/*  PMR-171 boot test screen (see pmr171_boot_screen.h).
 *
 *  Licence: GNU GPLv3
 */
#include "pmr171_boot_screen.h"

extern const sFONT GL_Font16x24, GL_Font12x12, GL_Font8x12;

#define BOOT_FG  ST7789_RGB565(255, 255, 255)
#define BOOT_BG  0x0000
#define BOOT_DIM ST7789_RGB565(160, 160, 160)

static char* put_u32(char* p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do { tmp[n++] = '0' + v % 10; v /= 10; } while (v);
    while (n) { *p++ = tmp[--n]; }
    *p = 0;
    return p;
}

void Pmr171_BootScreen_Draw(const St7789_Bus* bus)
{
    St7789_Init(bus);
    /* 12x12: the 21 glyphs take 252 px; in 16x24 (336 px) the last two were cut off */
    St7789_DrawText(bus, 8, 8, "PMR-171 open firmware", BOOT_FG, BOOT_BG, &GL_Font12x12);
    St7789_DrawText(bus, 8, 40, "boot test, TX compiled out", BOOT_DIM, BOOT_BG, &GL_Font8x12);
    St7789_DrawText(bus, 8, 56, "built " __DATE__ " " __TIME__, BOOT_DIM, BOOT_BG, &GL_Font8x12);
}

void Pmr171_BootScreen_Loop(const St7789_Bus* bus, uint32_t loops)
{
    char line[24] = "loop ";
    put_u32(line + 5, loops);
    const uint16_t x = St7789_DrawText(bus, 8, 88, line, BOOT_FG, BOOT_BG, &GL_Font16x24);
    St7789_FillRect(bus, x, 88, ST7789_WIDTH - x, 24, BOOT_BG);
}

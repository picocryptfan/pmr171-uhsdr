/*  ST7789V panel start-up and simple drawing for the PMR-171 (320x240 landscape,
 *  RGB565, 8-bit serial bus).  The bus is the caller's: the boot test drives SPI2
 *  directly; the full firmware hands in UHSDR's SPI path (ui_lcd_hy28.c, display
 *  type DISPLAY_ST7789V_SPI), so both start the panel from the one table here.
 *
 *  Licence: GNU GPLv3
 */
#ifndef UI_LCD_ST7789_H
#define UI_LCD_ST7789_H

#include <stdint.h>
#include "uhsdr_board.h"        /* bool: UHSDR's own (uhsdr_types.h), as in ui_lcd_hy28.c */
#include "ui_lcd_hy28_fonts.h"

#define ST7789_WIDTH  320
#define ST7789_HEIGHT 240

#define ST7789_RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

typedef struct
{
    /* one transfer with the select low: data/command low (is_data false) for a
     * command, high for data; the select goes high again at the end */
    void (*write)(bool is_data, const uint8_t* bytes, uint32_t len);
    void (*delay_ms)(uint32_t ms);
} St7789_Bus;

/* software reset (0x01), then the stock start-up table, then the screen filled black */
void St7789_Init(const St7789_Bus* bus);
/* drawing window, x on the column address (0x2A), y on the row address (0x2B), ends
 * inclusive; no memory write (0x2C) */
void St7789_SetWindow(const St7789_Bus* bus, uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1);
void St7789_FillRect(const St7789_Bus* bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t colour);
/* text in one of UHSDR's 1-bit fonts (GL_Font8x12, GL_Font16x24, ...); returns the x after it */
uint16_t St7789_DrawText(const St7789_Bus* bus, uint16_t x, uint16_t y, const char* text,
                         uint16_t fg, uint16_t bg, const sFONT* font);

#endif

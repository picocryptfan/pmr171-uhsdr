/*  ST7789V panel start-up and simple drawing for the PMR-171.
 *
 *  The start-up order and values are the stock firmware's, as described in
 *  docs/hardware-reference.md (pmr171-open-source), § Hardware, Panel start-up,
 *  except the reset: the stock image pulses expander 0 bit 5, this one sends the
 *  panel's software reset so it needs no expander.  Each command goes out as 0x00
 *  (NOP) then the command byte, with data/command low, as the stock driver does.
 *
 *  Licence: GNU GPLv3
 */
#include "ui_lcd_st7789.h"

#define ST7789_DELAY 0xFF   /* table entry: wait <n> ms */
#define ST7789_END   0x00

/* { command, number of data bytes, data... }, or { ST7789_DELAY, ms } */
static const uint8_t st7789_start[] =
{
    0x11, 0, ST7789_DELAY, 120,                 /* sleep out */
    0x36, 1, 0x60,                              /* MADCTL: row/column exchange, column order: landscape */
    0x3A, 1, 0x05,                              /* COLMOD: 16-bit RGB565 */
    0xB2, 5, 0x08, 0x08, 0x00, 0x22, 0x22,      /* porch */
    0xB7, 1, 0x70,                              /* gate control */
    0xBB, 1, 0x3E,                              /* VCOM */
    0xC0, 1, 0x2C,                              /* LCM control */
    0xC2, 1, 0x01,                              /* VDV/VRH enable */
    0xC3, 1, 0x0D,                              /* VRH */
    0xC4, 1, 0x20,                              /* VDV */
    0xC6, 1, 0x0F,                              /* frame rate: 60 Hz */
    0xD0, 2, 0xA4, 0xA1,                        /* power control */
    0xE0, 14, 0xF0, 0x03, 0x05, 0x08, 0x08, 0x05, 0x1F, 0x44, 0x2F, 0x14, 0x0B, 0x0A, 0x06, 0x0D,
    0xE1, 13, 0xF0, 0x03, 0x06, 0x05, 0x04, 0x12, 0x1F, 0x53, 0x2F, 0x27, 0x0A, 0x0A, 0x05,
    0x21, 0,                                    /* inversion on */
    0x2A, 4, 0x00, 0x00, 0x00, 0xEF,            /* columns 0-239 */
    0x2B, 4, 0x00, 0x00, 0x01, 0x3F,            /* rows 0-319 */
    0x29, 0,                                    /* display on */
    ST7789_END
};

static void st7789_cmd(const St7789_Bus* bus, uint8_t cmd, const uint8_t* data, uint32_t len)
{
    const uint8_t c[2] = { 0x00, cmd };
    bus->write(false, c, 2);
    if (len)
    {
        bus->write(true, data, len);
    }
}

void St7789_Init(const St7789_Bus* bus)
{
    st7789_cmd(bus, 0x01, NULL, 0);             /* software reset */
    bus->delay_ms(150);

    const uint8_t* p = st7789_start;
    while (*p != ST7789_END)
    {
        if (p[0] == ST7789_DELAY)
        {
            bus->delay_ms(p[1]);
            p += 2;
        }
        else
        {
            st7789_cmd(bus, p[0], &p[2], p[1]);
            p += 2 + p[1];
        }
    }
    St7789_FillRect(bus, 0, 0, ST7789_WIDTH, ST7789_HEIGHT, 0x0000);
}

/* landscape window: x on the column address (0x2A), y on the row address (0x2B) */
void St7789_SetWindow(const St7789_Bus* bus, uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1)
{
    const uint8_t ca[4] = { x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF };
    const uint8_t ra[4] = { y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF };
    st7789_cmd(bus, 0x2A, ca, 4);
    st7789_cmd(bus, 0x2B, ra, 4);
}

static void st7789_window(const St7789_Bus* bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    St7789_SetWindow(bus, x, x + w - 1, y, y + h - 1);
    st7789_cmd(bus, 0x2C, NULL, 0);             /* memory write: pixel data follows */
}

void St7789_FillRect(const St7789_Bus* bus, uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t colour)
{
    if (x >= ST7789_WIDTH || y >= ST7789_HEIGHT || w == 0 || h == 0)
    {
        return;
    }
    if (w > ST7789_WIDTH - x) { w = ST7789_WIDTH - x; }
    if (h > ST7789_HEIGHT - y) { h = ST7789_HEIGHT - y; }

    uint8_t buf[64];
    for (uint32_t i = 0; i < sizeof(buf); i += 2)
    {
        buf[i] = colour >> 8;
        buf[i + 1] = colour & 0xFF;
    }
    st7789_window(bus, x, y, w, h);
    for (uint32_t left = (uint32_t)w * h * 2; left; )
    {
        const uint32_t n = left < sizeof(buf) ? left : sizeof(buf);
        bus->write(true, buf, n);
        left -= n;
    }
}

/* one glyph of a 1-bit UHSDR font: the row decoding of UiLcdHy28_DrawChar_1bit */
static void st7789_char(const St7789_Bus* bus, uint16_t x, uint16_t y, char symb,
                        uint16_t fg, uint16_t bg, const sFONT* font)
{
    const uint8_t* ch = (const uint8_t*)font->table;
    if ((uint8_t)symb < 32 || (uint8_t)symb > font->maxCode)
    {
        symb = ' ';
    }
    ch += (symb - 32) * font->Height * ((font->Width > 8) ? 2 : 1);

    st7789_window(bus, x, y, font->Width, font->Height);
    for (uint32_t i = 0; i < font->Height; i++)
    {
        uint32_t line;          /* left-most pixel in the MSB */
        if (font->Width > 8)
        {
            if (font->Width <= 12)
            {
                line = (ch[i * 2 + 1] << 24) | (ch[i * 2] << 16);
            }
            else
            {
                line = __RBIT((ch[i * 2 + 1] << 8) | ch[i * 2]);
            }
        }
        else
        {
            line = ch[i] << 24;
        }
        uint8_t row[2 * 32];
        uint32_t n = 0;
        uint32_t mask = 0x80000000U;
        for (uint32_t j = 0; j < font->Width && n < sizeof(row); j++, mask >>= 1)
        {
            const uint16_t c = (line & mask) ? fg : bg;
            row[n++] = c >> 8;
            row[n++] = c & 0xFF;
        }
        bus->write(true, row, n);
    }
}

uint16_t St7789_DrawText(const St7789_Bus* bus, uint16_t x, uint16_t y, const char* text,
                         uint16_t fg, uint16_t bg, const sFONT* font)
{
    if (font->BitCount != 1)
    {
        return x;               /* only the 1-bit fonts */
    }
    for (; *text && x + font->Width <= ST7789_WIDTH; text++)
    {
        st7789_char(bus, x, y, *text, fg, bg, font);
        x += font->Width + font->Spacing;
    }
    return x;
}

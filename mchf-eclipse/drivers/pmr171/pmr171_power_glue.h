/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 power: the hold on PC13 set first thing in main, as the stock does; the power
 * key's 3 s hold (firmware/power); and a block of start-up state for SWD. */
#ifndef PMR171_POWER_GLUE_H
#define PMR171_POWER_GLUE_H
#include <stdint.h>

/* Read over SWD by symbol (`pmr171_diag`): what decides a black screen or a power loss. */
typedef struct {
    uint32_t magic;      /* 0x44494147 ("DIAG") once main has run */
    uint32_t rcc_rsr;    /* RCC_RSR at main: why the last reset (BOR, pin, software, IWDG) */
    uint32_t dim_ticks;  /* passes of the backlight dimming in the audio interrupt (1500/s) */
    uint32_t backlight;  /* level | blanked << 8 | PD2 output level << 16 | PD2 mode << 24 */
    uint32_t display;    /* UHSDR's display type | its device code << 16 (0x7789: ST7789V) */
    uint32_t power_key;  /* PC8 pressed | seen released << 8 | held ms / 10 << 16 */
    uint32_t polls;      /* power key samples */
    uint32_t leds;       /* green LED PB9 output level | key light setting << 8 | LED level << 16 */
    /* rx-screen: what tells the black screen's causes apart */
    uint32_t expanders;  /* at the panel reset: failed mask | started mask << 8 | exp 0 output << 16 */
    uint32_t panel_reset;/* the three exp 0 bit 5 writes' status (0 ok) at bits 0, 4, 8 | done << 12 | I2C stalls << 16 */
    uint32_t lcd_cmd;    /* last panel command byte | commands sent << 8 */
    uint32_t lcd_bytes;  /* bytes sent to the panel (commands, parameters, pixels) */
    uint32_t lcd_errors; /* SPI2 transfers not HAL_OK | last such status << 16 | SPI2 ErrorCode << 24 */
    uint32_t spi2;       /* after the panel start-up: SPI2 CFG1 MBR, DSIZE | CFG2 MASTER, CPHA, CPOL, SSM | SPI123SEL << 8 */
    /* panel-fix */
    uint32_t exp0_in;    /* after the panel reset: exp 0 input port | read status << 16 | read done << 24 */
    uint32_t spi2_cfg2;  /* SPI2 CFG2 after the panel start-up (AFCNTR, bit 31: pins driven between transfers) */
} pmr171_diag_t;
extern volatile pmr171_diag_t pmr171_diag;

void Pmr171Power_HoldEarly(void);  /* main(), before HAL_Init: PC13 high */
int  Pmr171Power_Poll(void);       /* each main loop pass: 1 when a 3 s hold asks for off */
void Pmr171Power_DimTick(void);    /* the dimming handler, each audio interrupt */
#endif

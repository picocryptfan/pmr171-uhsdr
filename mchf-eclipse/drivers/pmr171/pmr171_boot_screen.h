/*  PMR-171 boot test screen: what the boot test (pmr171_boot_test.c) draws, kept
 *  apart from its start-up so the host panel simulator (tools/panelsim in
 *  pmr171-open-source) draws the same screen through its own bus.
 *
 *  Licence: GNU GPLv3
 */
#ifndef PMR171_BOOT_SCREEN_H
#define PMR171_BOOT_SCREEN_H

#include "ui_lcd_st7789.h"

/* panel start-up (St7789_Init), then the three fixed lines */
void Pmr171_BootScreen_Draw(const St7789_Bus* bus);
/* the "loop N" line, cleared to the right edge */
void Pmr171_BootScreen_Loop(const St7789_Bus* bus, uint32_t loops);

#endif

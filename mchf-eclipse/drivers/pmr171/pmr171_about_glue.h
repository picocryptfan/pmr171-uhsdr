/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: what the About screen (firmware/uiapps, ua_about_t) reads from the MCU and the calibration import. */
#ifndef PMR171_ABOUT_GLUE_H
#define PMR171_ABOUT_GLUE_H
#include <stdint.h>
uint8_t Pmr171About_Cal(void);         /* uiapps.h's ua_cal, from the import's result; 0xFF not known */
void Pmr171About_Uid(uint32_t w[3]);   /* the MCU's 96-bit unique id, word 0 first: the serial number */
#endif

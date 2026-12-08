/* SPDX-License-Identifier: GPL-3.0-or-later
 * The SET menu's lights and fan on the PMR-171 (firmware/lights, docs/reports/settings-trace.md):
 * LED_BRIGHTNESS on the green LED (PB9) and the fan (PG12) by the 16-step patterns, from
 * the audio interrupt's 1500 Hz tick, as UHSDR dims the backlight (PD2); the fan rule
 * from the PA temperature once a second in the main loop; the key light (KEY-LED, expander
 * row 1 pin 14) from the main loop, off while the screen is blanked. */
#ifndef PMR171_LIGHTS_GLUE_H
#define PMR171_LIGHTS_GLUE_H
#include <stdint.h>
#include "lights.h"

extern uint8_t pmr171_key_led;    /* EEPROM_PMR171_KEY_LED: the key light on or off, on by default */
extern uint8_t pmr171_led_level;  /* EEPROM_PMR171_LED_LEVEL: 0 brightest ... 5 dimmest */
extern uint8_t pmr171_fan_temp;   /* EEPROM_PMR171_FAN_TEMP: degC */
extern uint8_t pmr171_fan_auto;   /* EEPROM_PMR171_FAN_AUTO */

/* The audio interrupt (UiDriver_BacklightDimHandler, 1500 Hz): one pattern step. */
void Pmr171Lights_Tick(void);
/* Main loop: sets up PG12 on the first call, the key light on each call, the fan rule once a second. */
void Pmr171Lights_Poll(void);
/* PG12 (the fan) as an output, low: from main() right after the GPIO set-up */
void Pmr171Lights_Early(void);
/* The start-up row found the PA's NTC failed: the fan's failed-sensor rule from now on
 * (until a reading comes), before the start-up screen's hold (legacy-temp-2). */
void Pmr171Lights_StartupFailed(void);
#endif

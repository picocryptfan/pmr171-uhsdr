/* SPDX-License-Identifier: GPL-3.0-or-later
 * The SET menu's lights and fan on the PMR-171 (pmr171_lights_glue.h). */
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "pmr171_meters_glue.h"
#include "pmr171_lights_glue.h"

uint8_t pmr171_key_led   = LIGHTS_KEYLED_DEFAULT;
uint8_t pmr171_led_level = LIGHTS_LEVEL_DEFAULT;
uint8_t pmr171_fan_temp  = LIGHTS_FAN_TEMP_DEFAULT;
uint8_t pmr171_fan_auto  = LIGHTS_FAN_AUTO_DEFAULT;

static struct lights_fan fan;
static volatile uint8_t fan_level = LIGHTS_FAN_FULL;  /* the interrupt's copy; full until a reading */
static volatile uint8_t ready;                        /* PG12 set up: the tick may drive it */
static uint32_t fan_ms;

void Pmr171Lights_Tick(void)
{
    static uint8_t step;
    if (!ready)
        return;
    /* the green LED in receive only: TX lights the red one (RadioManagement_SwitchTxRx) */
    if (ts.txrx_mode == TRX_MODE_RX && lights_on(pmr171_led_level, step))
        GPIO_SetBits(PMR171_FULL_GREEN_LED_PORT, PMR171_FULL_GREEN_LED_PIN);
    else
        GPIO_ResetBits(PMR171_FULL_GREEN_LED_PORT, PMR171_FULL_GREEN_LED_PIN);
    uint8_t lv = fan_level;
    if (lv != LIGHTS_FAN_OFF && lights_on(lights_fan_row(lv), step))
        GPIO_SetBits(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN);
    else
        GPIO_ResetBits(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN);
    step = (uint8_t)((step + 1u) % LIGHTS_STEPS);
}

void Pmr171Lights_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (!ready) {
        GPIO_InitTypeDef g = { 0 };
        g.Pin = PMR171_FULL_FAN_PIN;
        g.Mode = GPIO_MODE_OUTPUT_PP;
        g.Pull = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_ResetBits(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN);
        HAL_GPIO_Init(PMR171_FULL_FAN_PORT, &g);
        lights_fan_init(&fan);
        fan_ms = now - 1000u;
        ready = 1;
    }
    if (now - fan_ms < 1000u)
        return;
    fan_ms = now;
    int16_t t;
    int16_t temp = Pmr171Meters_PaTempC(&t) ? t : LIGHTS_TEMP_UNKNOWN;
    fan_level = lights_fan_step(&fan, temp, pmr171_fan_temp, pmr171_fan_auto != 0);
}

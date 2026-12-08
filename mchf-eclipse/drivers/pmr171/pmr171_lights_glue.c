/* SPDX-License-Identifier: GPL-3.0-or-later
 * The SET menu's lights and fan on the PMR-171 (pmr171_lights_glue.h). */
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "pmr171_meters_glue.h"
#include "pmr171_expander_glue.h"
#include "pmr171_lights_glue.h"

uint8_t pmr171_key_led   = LIGHTS_KEYLED_DEFAULT;
uint8_t pmr171_led_level = LIGHTS_LEVEL_DEFAULT;
uint8_t pmr171_fan_temp  = LIGHTS_FAN_TEMP_DEFAULT;
uint8_t pmr171_fan_auto  = LIGHTS_FAN_AUTO_DEFAULT;

static struct lights_fan fan;
static volatile uint8_t fan_level = LIGHTS_FAN_OFF;   /* the interrupt's copy; set on the first pass */
static volatile uint8_t ready;                        /* PG12 set up: the tick may drive it */
static uint32_t fan_ms;
static uint32_t fan_t0;                               /* the first pass: the wait for a reading */
static struct lights_key key;

void Pmr171Lights_Early(void)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin = PMR171_FULL_FAN_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    __HAL_RCC_GPIOG_CLK_ENABLE();
    GPIO_ResetBits(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN);
    HAL_GPIO_Init(PMR171_FULL_FAN_PORT, &g);
}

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

static uint8_t boot_failed;   /* the start-up row found the PA's NTC failed (legacy-temp-2) */

static void lights_setup(uint32_t now)
{
    Pmr171Lights_Early();
    lights_fan_init(&fan);
    fan_t0 = now;
    lights_key_init(&key);
    fan_ms = now - 1000u;
    ready = 1;
}

static void lights_fan_poll(uint32_t now)
{
    int16_t t;
    /* off until the first reading (about 0.3 s) in receive; full in TX before it, on a
     * failed sensor (here or at start-up), or when none comes within LIGHTS_FAN_WAIT_MS (fan-quiet) */
    const int have = Pmr171Meters_FanTempC(&t);
    int16_t temp = lights_fan_temp(have, have ? t : 0, Pmr171Meters_PaTempFailed() || boot_failed,
                                   ts.txrx_mode == TRX_MODE_TX, now - fan_t0);
    fan_level = lights_fan_step(&fan, temp, pmr171_fan_temp, pmr171_fan_auto != 0);
}

void Pmr171Lights_StartupFailed(void)
{
    /* Before the start-up screen's hold, which stops the main loop (and so Pmr171Lights_Poll)
     * for up to 6 s: the failed-sensor rule now, and PG12 driven as the tick would at step 0,
     * in case the audio interrupt (the tick) is not running yet. */
    const uint32_t now = HAL_GetTick();
    boot_failed = 1;
    if (!ready)
        lights_setup(now);
    fan_ms = now;
    lights_fan_poll(now);
    const uint8_t lv = fan_level;
    if (lv != LIGHTS_FAN_OFF && lights_on(lights_fan_row(lv), 0))
        GPIO_SetBits(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN);
}

void Pmr171Lights_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (!ready)
        lights_setup(now);
    /* The key light: KEY-LED on and the screen awake (UHSDR's blanking is the stock's
     * sleep). The board row takes every model for now: the glue reads no model id. */
    const struct lights_board *b = lights_board(LIGHTS_ANY, LIGHTS_ANY);
    if (b && b->keyled_exp != LIGHTS_EXP_NONE) {
        const int lv = lights_key_step(&key, pmr171_key_led, ts.lcd_blanking_flag, now);
        if (lv >= 0)
            lights_key_result(&key, lv,
                              expander_set_bit(&pmr171_expanders, b->keyled_exp, b->keyled_pin, lv) == EXP_OK, now);
    }
    if (now - fan_ms < 1000u)
        return;
    fan_ms = now;
    lights_fan_poll(now);
}

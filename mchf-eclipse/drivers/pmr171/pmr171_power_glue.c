/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 power (pmr171_power_glue.h). */
#include "uhsdr_board.h"
#include "ui_lcd_hy28.h"
#include "pmr171_full_pins.h"
#include "pmr171_lights_glue.h"
#include "pmr171_power_glue.h"
#include "power_key.h"

volatile pmr171_diag_t pmr171_diag __attribute__((used));

void Pmr171Power_HoldEarly(void)
{
    GPIO_InitTypeDef g = { 0 };
    pmr171_diag.rcc_rsr = RCC->RSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();             /* RMVF: the next start shows only its own reset */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /* level before mode, so the pin never drives low */
    HAL_GPIO_WritePin(PMR171_FULL_POWER_HOLD_PORT, PMR171_FULL_POWER_HOLD_PIN, GPIO_PIN_SET);
    g.Pin = PMR171_FULL_POWER_HOLD_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PMR171_FULL_POWER_HOLD_PORT, &g);
    /* the fan (PG12) off from here until its driver takes it: the pin floats from reset, and
     * SPI6's set-up leaves it alone on this board (spi.c, PMR171_BOARD) */
    __HAL_RCC_GPIOG_CLK_ENABLE();
    HAL_GPIO_WritePin(PMR171_FULL_FAN_PORT, PMR171_FULL_FAN_PIN, GPIO_PIN_RESET);
    g.Pin = PMR171_FULL_FAN_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PMR171_FULL_FAN_PORT, &g);
    pmr171_diag.magic = 0x44494147u;
}

void Pmr171Power_DimTick(void)
{
    pmr171_diag.dim_ticks++;
}

int Pmr171Power_Poll(void)
{
    static power_key_t key;
    static uint32_t last;
    static uint8_t ready;
    uint32_t now = HAL_GetTick();
    if (!ready) {
        GPIO_InitTypeDef g = { 0 };
        g.Pin = PMR171_FULL_POWER_KEY_PIN;
        g.Mode = GPIO_MODE_INPUT;
        g.Pull = GPIO_PULLUP;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(PMR171_FULL_POWER_KEY_PORT, &g);
        power_key_init(&key);
        last = now;
        ready = 1;
        return 0;   /* the pull-up settles before the first sample */
    }
    int pressed = (PMR171_FULL_POWER_KEY_PORT->IDR & PMR171_FULL_POWER_KEY_PIN) == 0;
    int off = power_key_step(&key, pressed, now - last);
    last = now;
    pmr171_diag.polls++;
    pmr171_diag.power_key = (uint32_t)pressed | (uint32_t)key.seen_released << 8
                          | (key.held_ms / 10u) << 16;
    pmr171_diag.backlight = ts.lcd_backlight_brightness | (uint32_t)(ts.lcd_blanking_flag != 0) << 8
                          | ((GPIOD->ODR >> 2) & 1u) << 16 | ((GPIOD->MODER >> 4) & 3u) << 24;
    pmr171_diag.display = mchf_display.display_type | (uint32_t)mchf_display.DeviceCode << 16;
    pmr171_diag.leds = ((PMR171_FULL_GREEN_LED_PORT->ODR & PMR171_FULL_GREEN_LED_PIN) != 0)
                     | (uint32_t)pmr171_key_led << 8 | (uint32_t)pmr171_led_level << 16;
    return off;
}

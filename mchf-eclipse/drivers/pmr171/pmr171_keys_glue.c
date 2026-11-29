/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 front panel keys: the six-line matrix and two direct keys, through
 * firmware/keys. Lines idle as inputs with pull-ups; only km_drive_low and
 * km_release change a line's direction, with constant ports and pins so the pin
 * check can resolve every store. The encoder is not wired (its A line, PD4, is on
 * the TX-side list until that list is settled).
 */
#include "uhsdr_board.h"
#include "uhsdr_keypad.h"
#include "pmr171_full_pins.h"
#include "pmr171_keys_glue.h"
#include "keys.h"

#define MODER_MASK(n)  (3ul << (2u * (n)))
#define MODER_OUT(n)   (1ul << (2u * (n)))
#define LINE_LOW(port, n)  do { (port)->BSRRH = (uint16_t)(1u << (n)); \
        (port)->MODER = ((port)->MODER & ~MODER_MASK(n)) | MODER_OUT(n); } while (0)
#define LINE_IN(port, n)   do { (port)->MODER &= ~MODER_MASK(n); } while (0)

static void km_drive_low(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: LINE_LOW(GPIOD, 13u); break;
    case 1: LINE_LOW(GPIOH, 6u); break;
    case 2: LINE_LOW(GPIOB, 4u); break;
    case 3: LINE_LOW(GPIOB, 3u); break;
    case 4: LINE_LOW(GPIOE, 5u); break;
    case 5: LINE_LOW(GPIOE, 4u); break;
    default: break;
    }
    for (volatile int i = 0; i < 20; i++) { } /* let the sense lines settle */
}

static void km_release(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: LINE_IN(GPIOD, 13u); break;
    case 1: LINE_IN(GPIOH, 6u); break;
    case 2: LINE_IN(GPIOB, 4u); break;
    case 3: LINE_IN(GPIOB, 3u); break;
    case 4: LINE_IN(GPIOE, 5u); break;
    case 5: LINE_IN(GPIOE, 4u); break;
    default: break;
    }
}

static int km_read(void *ctx, unsigned line)
{
    (void)ctx;
    switch (line) {
    case 0: return (GPIOD->IDR & GPIO_PIN_13) != 0;
    case 1: return (GPIOH->IDR & GPIO_PIN_6) != 0;
    case 2: return (GPIOB->IDR & GPIO_PIN_4) != 0;
    case 3: return (GPIOB->IDR & GPIO_PIN_3) != 0;
    case 4: return (GPIOE->IDR & GPIO_PIN_5) != 0;
    case 5: return (GPIOE->IDR & GPIO_PIN_4) != 0;
    default: return 1;
    }
}

/* Direct inputs: 0 PC8 is not set up and reads as released. */
static int km_direct(void *ctx, unsigned input)
{
    (void)ctx;
    switch (input) {
    case 1: return (GPIOB->IDR & GPIO_PIN_2) == 0;
    case 2: return (GPIOG->IDR & GPIO_PIN_9) == 0;
    default: return 0;
    }
}

static const keys_hooks_t km_hooks = { km_drive_low, km_release, km_read, km_direct, 0 };
static keys_state_t km_state;
static uint32_t km_last_tick;

/* Stock key code to UHSDR button: only names the trace backs (likely); the rest
 * stay unmapped until the SWD read with keys held. */
static const struct { uint8_t code, button; } km_buttons[] = {
    { KEY_MENU,  BUTTON_F1_PRESSED },     /* menu */
    { KEY_BAND,  BUTTON_BNDP_PRESSED },   /* band up */
    { KEY_MODE,  BUTTON_G1_PRESSED },     /* demodulation mode */
    { KEY_BW,    BUTTON_G4_PRESSED },     /* filter bandwidth */
    { KEY_LEFT,  BUTTON_STEPM_PRESSED },
    { KEY_RIGHT, BUTTON_STEPP_PRESSED },
};

void Pmr171Keys_Init(void)
{
    GPIO_InitTypeDef g = { 0 };
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOD, &g);
    g.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOH, &g);
    g.Pin = GPIO_PIN_4 | GPIO_PIN_3 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_5 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOE, &g);
    g.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOG, &g);
    keys_init(&km_state);
    km_last_tick = HAL_GetTick();
}

uint32_t Pmr171Keys_Scan(uint32_t *raw)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - km_last_tick;
    km_last_tick = now;
    uint32_t bits = keys_scan_raw(&km_hooks, keys_pmr171_matrix, keys_pmr171_matrix_count,
                                  keys_pmr171_direct, KEYS_DIRECT);
    (void)keys_step(&km_state, &keys_default_timing, bits, (uint16_t)(dt > 1000u ? 1000u : dt));
    uint32_t stable = km_state.stable, buttons = 0;
    for (unsigned i = 0; i < sizeof km_buttons / sizeof km_buttons[0]; i++)
        if (stable & (1ul << km_buttons[i].code))
            buttons |= 1ul << km_buttons[i].button;
    if (raw)
        *raw = stable;
    return buttons;
}

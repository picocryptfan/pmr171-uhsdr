/*  PMR-171 boot test (-DPMR171_BOOT_TEST): the only GPIO pins the image may set up.
 *
 *  tools/check-pmr171-pins.py (pmr171-open-source) reads the PMR171_BOOT_*_PORT and
 *  PMR171_BOOT_*_PIN pairs below and fails the image if any other pin is set up or
 *  written, or if PH7/PH8 (the expander bus) appear at all.  Add a pin here only
 *  with its docs/pin-map.md row, and never a pin from that file's TX-side list
 *  that the display trace (board-io) does not account for.
 *
 *  Licence: GNU GPLv3
 */
#ifndef PMR171_BOOT_PINS_H
#define PMR171_BOOT_PINS_H

/* PC13 out-pp, pull-up: power hold, set high early in the stock main and cleared
 * by its shutdown routine (pin-map row PC13; board-chips). */
#define PMR171_BOOT_POWER_HOLD_PORT   GPIOC
#define PMR171_BOOT_POWER_HOLD_PIN    GPIO_PIN_13

/* PI1 af-pp, pull-down, AF5: SPI2_SCK (pin-map row PI1). */
#define PMR171_BOOT_SPI2_SCK_PORT     GPIOI
#define PMR171_BOOT_SPI2_SCK_PIN      GPIO_PIN_1

/* PI2 af-pp, pull-down, AF5: SPI2_MISO (pin-map row PI2). */
#define PMR171_BOOT_SPI2_MISO_PORT    GPIOI
#define PMR171_BOOT_SPI2_MISO_PIN     GPIO_PIN_2

/* PI3 af-pp, pull-down, AF5: SPI2_MOSI (pin-map row PI3). */
#define PMR171_BOOT_SPI2_MOSI_PORT    GPIOI
#define PMR171_BOOT_SPI2_MOSI_PIN     GPIO_PIN_3

/* PD7 out-pp: display chip select, active low, as OVI40 LCD_CSA (pin-map row PD7;
 * board-io). */
#define PMR171_BOOT_LCD_CS_PORT       GPIOD
#define PMR171_BOOT_LCD_CS_PIN        GPIO_PIN_7

/* PI8 out-pp: display data/command, high for data, low for a command (pin-map row
 * PI8; board-io). */
#define PMR171_BOOT_LCD_DC_PORT       GPIOI
#define PMR171_BOOT_LCD_DC_PIN        GPIO_PIN_8

/* PD2 out-pp: display backlight, OVI40 LCD_BACKLIGHT (pin-map row PD2). */
#define PMR171_BOOT_LCD_BL_PORT       GPIOD
#define PMR171_BOOT_LCD_BL_PIN        GPIO_PIN_2

/* The other SPI2 devices' selects (active low): push-pull outputs held high, level
 * set before mode, set up before SPI2 starts, never driven low in this image, so
 * those chips ignore the display traffic.  The stock driver raises them before each
 * display transfer.  tools/check-pmr171-pins.py fails the image if a *_SEL pin is
 * ever written low. */

/* PB13 out-pp: BK4819 transceiver select (pin-map row PB13; board-chips). */
#define PMR171_BOOT_BK4819_SEL_PORT   GPIOB
#define PMR171_BOOT_BK4819_SEL_PIN    GPIO_PIN_13

/* PG3 out-pp: SPI NOR flash select (pin-map row PG3; board-chips). */
#define PMR171_BOOT_FLASH_SEL_PORT    GPIOG
#define PMR171_BOOT_FLASH_SEL_PIN     GPIO_PIN_3

/* PD6 out-pp: the fourth SPI2 device's select; the stock image also sets it up as
 * SAI1_SD_A, which an idle-high output does not disturb (pin-map row PD6). */
#define PMR171_BOOT_SPI2_DEV4_SEL_PORT GPIOD
#define PMR171_BOOT_SPI2_DEV4_SEL_PIN  GPIO_PIN_6

/* PG7 out-pp: touch controller select, touch not fitted (pin-map row PG7; board-io). */
#define PMR171_BOOT_TOUCH_SEL_PORT    GPIOG
#define PMR171_BOOT_TOUCH_SEL_PIN     GPIO_PIN_7

/* Not here on purpose: PD3 (set up by the stock image as the display reset but never
 * written; the panel gets a software reset instead), PH7/PH8 (the expander bus,
 * which also carries the panel's hardware reset) and every other pin on pin-map's
 * TX-side list. */

#endif

/*  PMR-171 full firmware (-DPMR171_BOARD): the only GPIO pins the image may set up
 *  or write.
 *
 *  tools/check-pmr171-pins.py --full (pmr171-open-source) reads the PMR171_FULL_*_PORT
 *  and PMR171_FULL_*_PIN pairs below and fails the image if any other pin is set up
 *  or written, if PH7/PH8 (the expander bus) appear at all, if a pin from
 *  docs/pin-map.md's TX-side list is touched outside RadioManagement_SwitchTxRx (and
 *  only a PMR171_FULL_TX_* entry may be touched there), or if a *_SEL pin is ever
 *  written low.  The OVI40 start-up writers for every other pin are left out under
 *  PMR171_BOARD.  Add a pin here only with its docs/pin-map.md row, in the job that
 *  brings its driver; a TX-side pin only once an SWD read of the stock firmware
 *  confirms its role.
 *
 *  Licence: GNU GPLv3
 */
#ifndef PMR171_FULL_PINS_H
#define PMR171_FULL_PINS_H

/* PC13 out-pp, pull-up: power hold, high while running, cleared by Board_Powerdown,
 * as the stock does (pin-map row PC13; board-chips).  Replaces the OVI40 POWER_DOWN
 * (PC8). */
#define PMR171_FULL_POWER_HOLD_PORT   GPIOC
#define PMR171_FULL_POWER_HOLD_PIN    GPIO_PIN_13

/* The display, as the boot test (pmr171_boot_pins.h): SPI2 on PI1-PI3, select PD7,
 * data/command PI8, backlight PD2. */
#define PMR171_FULL_SPI2_SCK_PORT     GPIOI
#define PMR171_FULL_SPI2_SCK_PIN      GPIO_PIN_1
#define PMR171_FULL_SPI2_MISO_PORT    GPIOI
#define PMR171_FULL_SPI2_MISO_PIN     GPIO_PIN_2
#define PMR171_FULL_SPI2_MOSI_PORT    GPIOI
#define PMR171_FULL_SPI2_MOSI_PIN     GPIO_PIN_3
#define PMR171_FULL_LCD_CS_PORT       GPIOD
#define PMR171_FULL_LCD_CS_PIN        GPIO_PIN_7
#define PMR171_FULL_LCD_DC_PORT       GPIOI
#define PMR171_FULL_LCD_DC_PIN        GPIO_PIN_8
#define PMR171_FULL_LCD_BL_PORT       GPIOD
#define PMR171_FULL_LCD_BL_PIN        GPIO_PIN_2

/* The other SPI2 devices' selects, held high, never written low (pin-map rows PB13,
 * PG3, PD6, PG7; board-chips, board-io). */
#define PMR171_FULL_BK4819_SEL_PORT   GPIOB
#define PMR171_FULL_BK4819_SEL_PIN    GPIO_PIN_13
#define PMR171_FULL_FLASH_SEL_PORT    GPIOG
#define PMR171_FULL_FLASH_SEL_PIN     GPIO_PIN_3
#define PMR171_FULL_SPI2_DEV4_SEL_PORT GPIOD
#define PMR171_FULL_SPI2_DEV4_SEL_PIN  GPIO_PIN_6
#define PMR171_FULL_TOUCH_SEL_PORT    GPIOG
#define PMR171_FULL_TOUCH_SEL_PIN     GPIO_PIN_7

/* PB9 green LED, PB12 red LED (lit on TX): OVI40 GREEN_LED and RED_LED, same setup
 * in the stock image (pin-map rows PB9, PB12). */
#define PMR171_FULL_GREEN_LED_PORT    GPIOB
#define PMR171_FULL_GREEN_LED_PIN     GPIO_PIN_9
#define PMR171_FULL_RED_LED_PORT      GPIOB
#define PMR171_FULL_RED_LED_PIN       GPIO_PIN_12

/* PG12 the fan, an output set up only by its driver (pmr171_lights_glue.c; pin-map row
 * PG12, settings-trace). */
#define PMR171_FULL_FAN_PORT          GPIOG
#define PMR171_FULL_FAN_PIN           GPIO_PIN_12

/* USB: OTG_FS on PA11/PA12 and OTG_HS (internal full-speed PHY) on PB14/PB15, AF10
 * and AF12, as OVI40 and the stock image (pin-map rows PA11, PA12, PB14, PB15). */
#define PMR171_FULL_USB_FS_DM_PORT    GPIOA
#define PMR171_FULL_USB_FS_DM_PIN     GPIO_PIN_11
#define PMR171_FULL_USB_FS_DP_PORT    GPIOA
#define PMR171_FULL_USB_FS_DP_PIN     GPIO_PIN_12
#define PMR171_FULL_USB_HS_DM_PORT    GPIOB
#define PMR171_FULL_USB_HS_DM_PIN     GPIO_PIN_14
#define PMR171_FULL_USB_HS_DP_PORT    GPIOB
#define PMR171_FULL_USB_HS_DP_PIN     GPIO_PIN_15

/* PA6 analog: ADC1 input 3, battery voltage, as UHSDR's ADC1 supply reading (pin-map
 * row PA6). */
#define PMR171_FULL_BATTERY_ADC_PORT  GPIOA
#define PMR171_FULL_BATTERY_ADC_PIN   GPIO_PIN_6

/* The rest of the stock's ADC set-up, analog only (pmr171_meters_glue.c, adc.c):
 * PB0 ADC1 input 9, the PA temperature NTC; PF9 ADC3 input 2, reflected power;
 * PF8 ADC3 input 7 and PC0 ADC3 input 10, the hand mic's keys (not read yet).
 * ADC3 input 1, forward power, is the analog-only pad PC3_C: no GPIO set-up. */
#define PMR171_FULL_PA_TEMP_ADC_PORT  GPIOB
#define PMR171_FULL_PA_TEMP_ADC_PIN   GPIO_PIN_0
#define PMR171_FULL_REV_ADC_PORT      GPIOF
#define PMR171_FULL_REV_ADC_PIN       GPIO_PIN_9
#define PMR171_FULL_MIC_ADC_A_PORT    GPIOF
#define PMR171_FULL_MIC_ADC_A_PIN     GPIO_PIN_8
#define PMR171_FULL_MIC_ADC_B_PORT    GPIOC
#define PMR171_FULL_MIC_ADC_B_PIN     GPIO_PIN_0

/* PH7 SCL, PH8 SDA: the soft I2C bus of the eight expanders and the serial EEPROM
 * (open drain, pull-up). Only the Pmr171I2c_* functions of pmr171_expander_glue.c
 * may touch them; the pin check holds them to that. */
#define PMR171_FULL_I2C_SCL_PORT      GPIOH
#define PMR171_FULL_I2C_SCL_PIN       GPIO_PIN_7
#define PMR171_FULL_I2C_SDA_PORT      GPIOH
#define PMR171_FULL_I2C_SDA_PIN       GPIO_PIN_8

/* SAI2, the stock's one stereo stream (IQ in, audio or IQ out; docs/pin-map.md rows
 * PI4-PI7, PA0): block A master transmitter on PI4-PI7, block B slave receiver on PA0,
 * all AF10. Only Pmr171Sai_MspInit (pmr171_sai.c) may set them up, and nothing may
 * write them; the pin check holds them to that. */
#define PMR171_FULL_SAI2_MCLK_A_PORT  GPIOI
#define PMR171_FULL_SAI2_MCLK_A_PIN   GPIO_PIN_4
#define PMR171_FULL_SAI2_SCK_A_PORT   GPIOI
#define PMR171_FULL_SAI2_SCK_A_PIN    GPIO_PIN_5
#define PMR171_FULL_SAI2_SD_A_PORT    GPIOI
#define PMR171_FULL_SAI2_SD_A_PIN     GPIO_PIN_6
#define PMR171_FULL_SAI2_FS_A_PORT    GPIOI
#define PMR171_FULL_SAI2_FS_A_PIN     GPIO_PIN_7
#define PMR171_FULL_SAI2_SD_B_PORT    GPIOA
#define PMR171_FULL_SAI2_SD_B_PIN     GPIO_PIN_0

/* The wired PTT and key lines (firmware/pttpin's table): inputs with pull-up, EXTI on
 * the falling edge, set up only by the pttpin glue. */
#define PMR171_FULL_PTT_PORT          GPIOG
#define PMR171_FULL_PTT_PIN           GPIO_PIN_10
#define PMR171_FULL_KEY_DAH_PORT      GPIOC
#define PMR171_FULL_KEY_DAH_PIN       GPIO_PIN_2
#define PMR171_FULL_KEY_DIT_PORT      GPIOB
#define PMR171_FULL_KEY_DIT_PIN       GPIO_PIN_8
/* The TX switch (firmware/txswitch's table): PB1 HF, PA9 VHF/UHF, set up and written
 * only in RadioManagement_SwitchTxRx, after every TX check, and only once every value
 * the band needs is known. */
#define PMR171_FULL_TX_HF_PORT        GPIOB
#define PMR171_FULL_TX_HF_PIN         GPIO_PIN_1
#define PMR171_FULL_TX_VU_PORT        GPIOA
#define PMR171_FULL_TX_VU_PIN         GPIO_PIN_9

/* Not here on purpose: every pin of docs/pin-map.md's TX-side list (PB1 TX/RX, PA9,
 * the DAC on PA4/PA5, PF0-PF2 and the rest): the OVI40 TX switching
 * (Board_EnableTXSignalPath) is cut off from them until an SWD read confirms the
 * roles.  PD3 (never written by the stock image), PH7/PH8 (the expander bus), the
 * OVI40 keys, encoders, band and filter lines, codec, I2C, the OVI40 SAI1 and SAI2 pins, SPI3, SPI6 and FMC
 * pins: their drivers land in later jobs, which widen this list. */

/* Front panel keys (stock, docs/hardware-reference.md "Keys"): six matrix lines,
 * idle as inputs with pull-ups; the keys glue's scan hooks alone drive one at a time
 * low as an output. PB2 (BAND) and PG9 (MENU) are direct inputs, pull-up, low =
 * pressed. The encoder (PD4/PD5: PD4 is on the TX-side list) is not set up here. */
/* PC8 in, pull-up: the power key (guess, pin-map row PC8: code 16, low = pressed),
 * read only by the power glue for the 3 s hold. */
#define PMR171_FULL_POWER_KEY_PORT    GPIOC
#define PMR171_FULL_POWER_KEY_PIN     GPIO_PIN_8
#define PMR171_FULL_KEY_L0_PORT       GPIOD
#define PMR171_FULL_KEY_L0_PIN        GPIO_PIN_13
#define PMR171_FULL_KEY_L1_PORT       GPIOH
#define PMR171_FULL_KEY_L1_PIN        GPIO_PIN_6
#define PMR171_FULL_KEY_L2_PORT       GPIOB
#define PMR171_FULL_KEY_L2_PIN        GPIO_PIN_4
#define PMR171_FULL_KEY_L3_PORT       GPIOB
#define PMR171_FULL_KEY_L3_PIN        GPIO_PIN_3
#define PMR171_FULL_KEY_L4_PORT       GPIOE
#define PMR171_FULL_KEY_L4_PIN        GPIO_PIN_5
#define PMR171_FULL_KEY_L5_PORT       GPIOE
#define PMR171_FULL_KEY_L5_PIN        GPIO_PIN_4
#define PMR171_FULL_KEY_BAND_PORT     GPIOB
#define PMR171_FULL_KEY_BAND_PIN      GPIO_PIN_2
#define PMR171_FULL_KEY_MENU_PORT     GPIOG
#define PMR171_FULL_KEY_MENU_PIN      GPIO_PIN_9

/* The main tuning encoder (job encoder): A on PD4, input with pull-up on EXTI 4 (both
 * edges), B on PD5, input with pull-up, as the stock. PD4 is TX-side: the pin check lets
 * only Pmr171Keys_EncoderInit set it up, only that way, and only the encoder read it. */
#define PMR171_FULL_ENC_A_PORT        GPIOD
#define PMR171_FULL_ENC_A_PIN         GPIO_PIN_4
#define PMR171_FULL_ENC_B_PORT        GPIOD
#define PMR171_FULL_ENC_B_PIN         GPIO_PIN_5

/* The receive LO on SPI4 (job spi4-pll, pmr171_pll_glue.c): PE2 SCK and PE6 MOSI on
 * AF5, PB10 its select, low around each word (so not a *_SEL entry, which the check
 * holds high). */
#define PMR171_FULL_PLL_SCK_PORT      GPIOE
#define PMR171_FULL_PLL_SCK_PIN       GPIO_PIN_2
#define PMR171_FULL_PLL_MOSI_PORT     GPIOE
#define PMR171_FULL_PLL_MOSI_PIN      GPIO_PIN_6
#define PMR171_FULL_PLL_CS_PORT       GPIOB
#define PMR171_FULL_PLL_CS_PIN        GPIO_PIN_10

/* UART7, CAT on the RS-232 jack (pmr171_uart_glue.c; docs/pin-map.md rows PF6, PF7):
 * AF7 with pull-up, set up in Pmr171Uart_PinsInit only, never written as GPIO.  The
 * OVI40 base's SAI1 set-up of PF6-PF9 is compiled out here (basesw/ovi40-h7 sai.c). */
#define PMR171_FULL_UART7_RX_PORT     GPIOF
#define PMR171_FULL_UART7_RX_PIN      GPIO_PIN_6
#define PMR171_FULL_UART7_TX_PORT     GPIOF
#define PMR171_FULL_UART7_TX_PIN      GPIO_PIN_7
/* USART1, the Bluetooth module (pmr171_bt_glue.c; docs/reports/uart-trace.md: PB6 TX, PB7 RX). */
#define PMR171_FULL_BT_TX_PORT        GPIOB
#define PMR171_FULL_BT_TX_PIN         GPIO_PIN_6
#define PMR171_FULL_BT_RX_PORT        GPIOB
#define PMR171_FULL_BT_RX_PIN         GPIO_PIN_7
/* USART2 RX and UART4 TX, the GPS module (pmr171_gps_glue.c; docs/reports/uart-trace.md: PA3 RX, PH13 TX). */
#define PMR171_FULL_GPS_RX_PORT       GPIOA
#define PMR171_FULL_GPS_RX_PIN        GPIO_PIN_3
#define PMR171_FULL_GPS_TX_PORT       GPIOH
#define PMR171_FULL_GPS_TX_PIN        GPIO_PIN_13

#endif

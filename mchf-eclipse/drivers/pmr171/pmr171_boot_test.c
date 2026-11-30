/*  PMR-171 boot test (-DPMR171_BOOT_TEST, needs -DPMR171_BOARD).
 *
 *  The whole image for the first device run: hold power (PC13), run the stock
 *  clock settings, set up only the pins in pmr171_boot_pins.h (the other SPI2 selects held high), start the ST7789V
 *  panel on SPI2 and loop, drawing a short text and keeping a heartbeat in DTCM for
 *  SWD.  It never calls mchfMain and links none of UHSDR's radio code: no I2C, SAI,
 *  SPI3/4/6, timers, USB, Ethernet, no expander bus (PH7/PH8), no TX-side pin.
 *  The Makefile links only this file, the ST7789V driver, the fonts and the HAL
 *  core, GPIO, RCC and PWR files, and fails the build if mchfMain or
 *  RadioManagement_SwitchTxRx is in the image.
 *
 *  Licence: GNU GPLv3
 */
#if !defined(PMR171_BOOT_TEST) || !defined(PMR171_BOARD)
#error "pmr171_boot_test.c is built only with -DPMR171_BOOT_TEST -DPMR171_BOARD"
#endif

#include "stm32h7xx_hal.h"
#include "pmr171_boot_pins.h"
#include "pmr171_boot_screen.h"


/* ---- heartbeat: read over SWD at 0x20000000 (DTCM, not cleared by the start-up code) */
typedef struct
{
    volatile uint32_t magic;        /* 0x00 PMR171_HB_MAGIC once main has run */
    volatile uint32_t stage;        /* 0x04 PMR171_STAGE_*, 0xEE0000nn if stage nn failed;
                                     * 0xEE04xxxx SPI2 or 0xEE05xxxx panel: a fault or a
                                     * wait run out, xxxx the low 16 bits of SPI2's SR */
    volatile uint32_t loops;        /* 0x08 main loop counter */
    volatile uint32_t tick_ms;      /* 0x0C HAL tick at the last loop */
    volatile uint32_t fault_marker; /* 0x10 PMR171_FAULT_MARKER after a HardFault, else 0 */
    volatile uint32_t fault_pc;     /* 0x14 stacked PC of the fault */
    volatile uint32_t fault_lr;     /* 0x18 stacked LR */
    volatile uint32_t fault_cfsr;   /* 0x1C SCB->CFSR */
    volatile uint32_t fault_hfsr;   /* 0x20 SCB->HFSR */
    volatile uint32_t fault_bfar;   /* 0x24 SCB->BFAR */
} Pmr171_Heartbeat;

#define PMR171_HB_MAGIC     0x31373150U  /* "P171" in memory order */
#define PMR171_FAULT_MARKER 0xFA17FA17U

enum
{
    PMR171_STAGE_POWER_HOLD = 1,    /* PC13 high */
    PMR171_STAGE_CLOCKS     = 2,    /* PLL1 400 MHz, SPI2 kernel clock per_ck = HSI 64 MHz */
    PMR171_STAGE_PINS       = 3,    /* the allow-list set up */
    PMR171_STAGE_SPI2       = 4,    /* SPI2 enabled */
    PMR171_STAGE_PANEL      = 5,    /* ST7789V started, screen black */
    PMR171_STAGE_LOOP       = 6,    /* backlight on, text drawn, looping */
};

Pmr171_Heartbeat pmr171_hb __attribute__((used, section(".pmr171_heartbeat")));

static void __attribute__((noreturn)) boot_fail(uint32_t stage)
{
    pmr171_hb.stage = 0xEE000000U | stage;
    for (;;) { __NOP(); }
}

/* every wait has a bound: a register read in a loop this many times. One byte takes
 * 1 us on SPI2 at 8 MHz; a million reads over APB take tens of milliseconds at least. */
#define BOOT_WAIT_READS 1000000U

/* SPI2's fault flags: mode fault, overrun, underrun, CRC, TI frame, reload */
#define BOOT_SPI2_FAULTS (SPI_SR_MODF | SPI_SR_OVR | SPI_SR_UDR | SPI_SR_CRCE | SPI_SR_TIFRE \
                          | SPI_SR_TSERF)

/* 0xEE04xxxx (stage SPI2) or 0xEE05xxxx (the panel), xxxx the low 16 bits of SR */
static void __attribute__((noreturn, noinline)) spi2_fail(uint32_t stage)
{
    pmr171_hb.stage = 0xEE000000U | (stage << 16) | (SPI2->SR & 0xFFFFU);
    for (;;) { __NOP(); }
}

/* HardFault: record the stacked PC and LR and the fault registers, then wait for SWD */
void HardFault_Handler(void) __attribute__((naked));
void pmr171_hardfault_c(const uint32_t* frame);

void HardFault_Handler(void)
{
    __asm volatile(
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "b pmr171_hardfault_c \n");
}

void __attribute__((used)) pmr171_hardfault_c(const uint32_t* frame)
{
    pmr171_hb.fault_pc = frame[6];
    pmr171_hb.fault_lr = frame[5];
    pmr171_hb.fault_cfsr = SCB->CFSR;
    pmr171_hb.fault_hfsr = SCB->HFSR;
    pmr171_hb.fault_bfar = SCB->BFAR;
    pmr171_hb.fault_marker = PMR171_FAULT_MARKER;
    for (;;) { __NOP(); }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* ---- clocks: the stock settings (hardware-reference, Clocks), PLL2 (SAI) left off */
static void boot_clocks(void)
{
    RCC_OscInitTypeDef osc = { 0 };
    RCC_ClkInitTypeDef clk = { 0 };
    RCC_PeriphCLKInitTypeDef per = { 0 };

    MODIFY_REG(PWR->CR3, PWR_CR3_SCUEN, 0);     /* supply as OVI40: LDO */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    for (uint32_t n = BOOT_WAIT_READS; (PWR->D3CR & PWR_D3CR_VOSRDY) != PWR_D3CR_VOSRDY; n--)
    {
        if (n == 0) { boot_fail(PMR171_STAGE_CLOCKS); }
    }

    /* HSE 16 MHz bypass; PLL1 M8 N400 P2 Q2 R2: SYSCLK 400 MHz */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_BYPASS;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 400;
    osc.PLL.PLLP = 2;
    osc.PLL.PLLQ = 2;
    osc.PLL.PLLR = 2;
    osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;        /* 2 MHz in */
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;        /* 800 MHz VCO */
    osc.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) { boot_fail(PMR171_STAGE_CLOCKS); }

    /* HCLK 200 MHz, every APB bus 100 MHz, flash latency 3 (the stock value) */
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1
                  | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) { boot_fail(PMR171_STAGE_CLOCKS); }

    /* SPI1-3 kernel clock: per_ck from HSI, 64 MHz, with no PLL of its own to start (the
     * first flash used pll3_p; whether PLL3 ran was never read). SYSCLK runs from PLL1 on
     * HSE by now, so HSI feeds only kernel clocks: set it on, divider /1 (HSIDIV 0), and
     * wait for it to settle. PLL3 stays off. The selects are read back below. */
    SET_BIT(RCC->CR, RCC_CR_HSION);
    MODIFY_REG(RCC->CR, RCC_CR_HSIDIV, 0U);
    for (uint32_t n = BOOT_WAIT_READS;
         (RCC->CR & (RCC_CR_HSIRDY | RCC_CR_HSIDIVF)) != (RCC_CR_HSIRDY | RCC_CR_HSIDIVF); n--)
    {
        if (n == 0) { boot_fail(PMR171_STAGE_CLOCKS); }
    }
    per.PeriphClockSelection = RCC_PERIPHCLK_CKPER | RCC_PERIPHCLK_SPI123;
    per.CkperClockSelection = RCC_CLKPSOURCE_HSI;
    per.Spi123ClockSelection = RCC_SPI123CLKSOURCE_CLKP;
    if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK) { boot_fail(PMR171_STAGE_CLOCKS); }
    if ((RCC->D1CCIPR & RCC_D1CCIPR_CKPERSEL) != RCC_CLKPSOURCE_HSI
        || (RCC->D2CCIP1R & RCC_D2CCIP1R_SPI123SEL) != RCC_SPI123CLKSOURCE_CLKP)
    {
        boot_fail(PMR171_STAGE_CLOCKS);
    }
}

/* ---- pins: one HAL_GPIO_Init per allow-listed pin, with constant arguments */
static void boot_pin(GPIO_TypeDef* port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t af)
{
    GPIO_InitTypeDef g = { 0 };
    g.Pin = pin;
    g.Mode = mode;
    g.Pull = pull;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = af;
    HAL_GPIO_Init(port, &g);
}

/* not inlined: inside main the compiler kept pin numbers in registers set long
 * before the stores, which tools/pinmap's forward pass does not follow */
static void __attribute__((noinline)) boot_pins(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOI_CLK_ENABLE();

    /* the other SPI2 selects: high (deselected) before they become outputs, and
     * never written again, before SPI2 starts */
    HAL_GPIO_WritePin(PMR171_BOOT_BK4819_SEL_PORT, PMR171_BOOT_BK4819_SEL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PMR171_BOOT_FLASH_SEL_PORT, PMR171_BOOT_FLASH_SEL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PMR171_BOOT_SPI2_DEV4_SEL_PORT, PMR171_BOOT_SPI2_DEV4_SEL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PMR171_BOOT_TOUCH_SEL_PORT, PMR171_BOOT_TOUCH_SEL_PIN, GPIO_PIN_SET);
    boot_pin(PMR171_BOOT_BK4819_SEL_PORT, PMR171_BOOT_BK4819_SEL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_FLASH_SEL_PORT, PMR171_BOOT_FLASH_SEL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_SPI2_DEV4_SEL_PORT, PMR171_BOOT_SPI2_DEV4_SEL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_TOUCH_SEL_PORT, PMR171_BOOT_TOUCH_SEL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);

    /* outputs get their idle level before they become outputs */
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_CS_PORT, PMR171_BOOT_LCD_CS_PIN, GPIO_PIN_SET);    /* deselected */
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_DC_PORT, PMR171_BOOT_LCD_DC_PIN, GPIO_PIN_SET);    /* data */
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_BL_PORT, PMR171_BOOT_LCD_BL_PIN, GPIO_PIN_RESET);  /* dark */
    boot_pin(PMR171_BOOT_LCD_CS_PORT, PMR171_BOOT_LCD_CS_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_LCD_DC_PORT, PMR171_BOOT_LCD_DC_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_LCD_BL_PORT, PMR171_BOOT_LCD_BL_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    boot_pin(PMR171_BOOT_SPI2_SCK_PORT, PMR171_BOOT_SPI2_SCK_PIN, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF5_SPI2);
    boot_pin(PMR171_BOOT_SPI2_MISO_PORT, PMR171_BOOT_SPI2_MISO_PIN, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF5_SPI2);
    boot_pin(PMR171_BOOT_SPI2_MOSI_PORT, PMR171_BOOT_SPI2_MOSI_PIN, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF5_SPI2);
}

/* ---- SPI2: master, 8-bit, mode 0, kernel clock 64 MHz / 8 = 8 MHz (the stock display
 * setting), software select, full duplex with the received byte thrown away */
static void boot_spi2(void)
{
    __HAL_RCC_SPI2_CLK_ENABLE();
    SPI2->CR1 = 0;                                                       /* SPE off: CFG1/2 writable */
    /* the internal select inactive (SSI 1) before CFG2 sets MASTER and SSM: with SSI 0 the
     * select reads active and the SPI takes a mode fault, which clears MASTER and SPE
     * (the first flash: SR 0x202, CR1 0x1000, CFG2 0x84000000). HAL_SPI_Init does the same. */
    SPI2->CR1 = SPI_CR1_SSI;
    SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC | SPI_IFCR_CRCEC
               | SPI_IFCR_TIFREC | SPI_IFCR_MODFC | SPI_IFCR_TSERFC | SPI_IFCR_SUSPC;
    SPI2->CFG1 = SPI_BAUDRATEPRESCALER_8 | (8U - 1U);                   /* MBR /8, DSIZE 8 bits */
    SPI2->CFG2 = SPI_CFG2_AFCNTR | SPI_CFG2_SSM | SPI_CFG2_MASTER;       /* mode 0, MSB first */
    SPI2->CR2 = 0;                                                       /* endless transfer */
    SPI2->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
    if ((SPI2->SR & BOOT_SPI2_FAULTS) != 0 || (SPI2->CR1 & SPI_CR1_SPE) == 0
        || (SPI2->CFG2 & SPI_CFG2_MASTER) == 0)
    {
        spi2_fail(PMR171_STAGE_SPI2);
    }
    SPI2->CR1 = SPI_CR1_SSI | SPI_CR1_SPE | SPI_CR1_CSTART;
    if ((SPI2->SR & BOOT_SPI2_FAULTS) != 0)
    {
        spi2_fail(PMR171_STAGE_SPI2);
    }
}

/* one byte out, the byte in thrown away; a fault or a wait run out stops at 0xEE05xxxx */
static void spi2_byte(uint8_t b)
{
    uint32_t sr;
    uint32_t n = BOOT_WAIT_READS;
    while (((sr = SPI2->SR) & SPI_SR_TXP) == 0)
    {
        if ((sr & BOOT_SPI2_FAULTS) != 0 || --n == 0) { spi2_fail(PMR171_STAGE_PANEL); }
    }
    *(volatile uint8_t*)&SPI2->TXDR = b;
    n = BOOT_WAIT_READS;
    while (((sr = SPI2->SR) & SPI_SR_RXP) == 0)
    {
        if ((sr & BOOT_SPI2_FAULTS) != 0 || --n == 0) { spi2_fail(PMR171_STAGE_PANEL); }
    }
    (void)*(volatile uint8_t*)&SPI2->RXDR;
}

/* one function per data/command level, not a computed level: each store then has a
 * constant port and pin that tools/pinmap resolves (its single forward pass mixed
 * up the port register when the compiler moved one branch past the return) */
static void __attribute__((noinline)) lcd_dc_data(void)
{
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_DC_PORT, PMR171_BOOT_LCD_DC_PIN, GPIO_PIN_SET);
}

static void __attribute__((noinline)) lcd_dc_command(void)
{
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_DC_PORT, PMR171_BOOT_LCD_DC_PIN, GPIO_PIN_RESET);
}

static void lcd_write(bool is_data, const uint8_t* bytes, uint32_t len)
{
    if (is_data)
    {
        lcd_dc_data();
    }
    else
    {
        lcd_dc_command();
    }
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_CS_PORT, PMR171_BOOT_LCD_CS_PIN, GPIO_PIN_RESET);
    for (uint32_t i = 0; i < len; i++)
    {
        spi2_byte(bytes[i]);
    }
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_CS_PORT, PMR171_BOOT_LCD_CS_PIN, GPIO_PIN_SET);
}

static void lcd_delay(uint32_t ms)
{
    HAL_Delay(ms);
}

static const St7789_Bus boot_lcd = { lcd_write, lcd_delay };

int main(void)
{
    /* power hold first: level before mode, so the pin never drives low */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(PMR171_BOOT_POWER_HOLD_PORT, PMR171_BOOT_POWER_HOLD_PIN, GPIO_PIN_SET);
    boot_pin(PMR171_BOOT_POWER_HOLD_PORT, PMR171_BOOT_POWER_HOLD_PIN, GPIO_MODE_OUTPUT_PP, GPIO_PULLUP, 0);

    pmr171_hb.magic = PMR171_HB_MAGIC;
    pmr171_hb.stage = PMR171_STAGE_POWER_HOLD;
    pmr171_hb.loops = 0;
    pmr171_hb.tick_ms = 0;
    pmr171_hb.fault_marker = 0;
    pmr171_hb.fault_pc = pmr171_hb.fault_lr = 0;
    pmr171_hb.fault_cfsr = pmr171_hb.fault_hfsr = pmr171_hb.fault_bfar = 0;

    /* the stock bootloader ran before us: quiet whatever interrupts it left on */
    __disable_irq();
    SysTick->CTRL = 0;
    for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }
    SCB_EnableICache();
    HAL_Init();
    HAL_RCC_DeInit();
    __enable_irq();

    boot_clocks();
    pmr171_hb.stage = PMR171_STAGE_CLOCKS;

    boot_pins();
    pmr171_hb.stage = PMR171_STAGE_PINS;

    boot_spi2();
    pmr171_hb.stage = PMR171_STAGE_SPI2;

    Pmr171_BootScreen_Draw(&boot_lcd);   /* the panel start-up, then the text */
    pmr171_hb.stage = PMR171_STAGE_PANEL;
    HAL_GPIO_WritePin(PMR171_BOOT_LCD_BL_PORT, PMR171_BOOT_LCD_BL_PIN, GPIO_PIN_SET);
    pmr171_hb.stage = PMR171_STAGE_LOOP;

    uint32_t last = HAL_GetTick();
    for (;;)
    {
        pmr171_hb.loops++;
        pmr171_hb.tick_ms = HAL_GetTick();
        if (pmr171_hb.tick_ms - last >= 250)
        {
            Pmr171_BootScreen_Loop(&boot_lcd, pmr171_hb.loops);
            last = pmr171_hb.tick_ms;
        }
    }
}

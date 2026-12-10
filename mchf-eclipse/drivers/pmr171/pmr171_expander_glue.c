/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: expander bus glue (see pmr171_expander_glue.h).
 *
 * PH7 and PH8 are touched only by the six static Pmr171I2c_* functions below, each one
 * set, reset or read with constant pins, so tools/check-pmr171-pins.py --full can hold them
 * to it. They stay out of line (noinline) for the same reason. Nothing else gets
 * the bus: the softi2c handle is static here, and only the expander driver, the
 * two Si5351 calls below (fixed to its address), the two FM chip calls (7-bit 0x11
 * only, firmware/fmchip), the EEPROM read and the codec write
 * (7-bit 0x1A only, firmware/codec) use it. The hooks report every line change to
 * pmr171_i2c_hold, so an interrupt can tell when the bus is mid-transaction.
 */
#include <string.h>
#include "uhsdr_board.h"
#include "pmr171_full_pins.h"
#include "softi2c.h"
#include "eepromcal.h"
#include "codec_bus.h"
#include "pmr171_expander_glue.h"
#include "rfpath.h"
#include "rfp_board.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_power_glue.h"

#define PMR171_I2C_HALF_US 5u /* half a bit period: at most 100 kHz, as the stock's 4 us */

expander_t pmr171_expanders;
uint32_t pmr171_i2c_stalls;
uint8_t pmr171_expanders_failed;

/* 'SI2r', then the refused range and the most address bytes a read may send:
 * tools/check-pmr171-eeprom.sh checks it, with the refusal's name in the image. */
const uint32_t pmr171_softi2c_guard[2] __attribute__((used, section(".pmr171_layout"))) =
{
    0x72324953u,
    SOFTI2C_EEPROM_FIRST | SOFTI2C_EEPROM_LAST << 8 | SOFTI2C_EEPROM_MAX_ADDR_BYTES << 16
};

static void __attribute__((noinline)) Pmr171I2c_SclHigh(void)
{
    GPIO_SetBits(PMR171_FULL_I2C_SCL_PORT, PMR171_FULL_I2C_SCL_PIN);
}

static void __attribute__((noinline)) Pmr171I2c_SclLow(void)
{
    GPIO_ResetBits(PMR171_FULL_I2C_SCL_PORT, PMR171_FULL_I2C_SCL_PIN);
}

static void __attribute__((noinline)) Pmr171I2c_SdaHigh(void)
{
    GPIO_SetBits(PMR171_FULL_I2C_SDA_PORT, PMR171_FULL_I2C_SDA_PIN);
}

static void __attribute__((noinline)) Pmr171I2c_SdaLow(void)
{
    GPIO_ResetBits(PMR171_FULL_I2C_SDA_PORT, PMR171_FULL_I2C_SDA_PIN);
}

static int __attribute__((noinline)) Pmr171I2c_SdaRead(void)
{
    return (PMR171_FULL_I2C_SDA_PORT->IDR & PMR171_FULL_I2C_SDA_PIN) != 0;
}

/* Both lines released before they become outputs: open drain with the pull-up
 * on, so they idle high as the stock's lines do. */
static void __attribute__((noinline)) Pmr171I2c_PinsInit(void)
{
    __HAL_RCC_GPIOH_CLK_ENABLE();
    GPIO_SetBits(PMR171_FULL_I2C_SCL_PORT, PMR171_FULL_I2C_SCL_PIN | PMR171_FULL_I2C_SDA_PIN);
    GPIO_InitTypeDef g = {
        .Pin = PMR171_FULL_I2C_SCL_PIN | PMR171_FULL_I2C_SDA_PIN,
        .Mode = GPIO_MODE_OUTPUT_OD,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(PMR171_FULL_I2C_SCL_PORT, &g);
}

static i2c_hold_t pmr171_i2c_hold = { 1, 1, 0 };

static void Pmr171I2c_Scl(void *ctx, int high)
{
    (void)ctx;
    i2c_hold_scl(&pmr171_i2c_hold, high);
    if (high) Pmr171I2c_SclHigh(); else Pmr171I2c_SclLow();
}

static void Pmr171I2c_Sda(void *ctx, int high)
{
    (void)ctx;
    i2c_hold_sda_before(&pmr171_i2c_hold, high);
    if (high) Pmr171I2c_SdaHigh(); else Pmr171I2c_SdaLow();
    i2c_hold_sda_after(&pmr171_i2c_hold, high);
}

static int Pmr171I2c_Read(void *ctx)
{
    (void)ctx;
    return Pmr171I2c_SdaRead();
}

static void Pmr171I2c_Delay(void *ctx)
{
    (void)ctx;
    const uint32_t n = SystemCoreClock / 1000000u * PMR171_I2C_HALF_US * (pmr171_i2c_slow ? 4u : 1u);
    const uint32_t t0 = DWT->CYCCNT;
    /* Each pass reads the counter, a cycle at least, so a running counter ends the wait
     * within n passes. The cap, 4 n passes, ends it when the counter has stopped. */
    for (uint32_t i = 0; DWT->CYCCNT - t0 < n; i++)
    {
        if (i >= 4u * n)
        {
            pmr171_i2c_stalls++;
            break;
        }
    }
}

static const softi2c_bus_t pmr171_i2c = {
    Pmr171I2c_Scl, Pmr171I2c_Sda, Pmr171I2c_Read, Pmr171I2c_Delay, NULL
};

static uint32_t Pmr171Codec_IrqOff(void)
{
    const uint32_t s = __get_PRIMASK();
    __disable_irq();
    return s;
}

static void Pmr171Codec_IrqRestore(uint32_t s)
{
    __set_PRIMASK(s);
}

static wm8731_bus_t pmr171_codec_bus = {
    &pmr171_i2c, &pmr171_i2c_hold, Pmr171Codec_IrqOff, Pmr171Codec_IrqRestore
};

wm8731_t pmr171_codec = { .write = wm8731_bus_write, .ctx = &pmr171_codec_bus };

wm8731_status_t Pmr171Codec_Write(uint8_t reg, uint16_t val)
{
    return wm8731_write(&pmr171_codec, reg, val);
}

int Pmr171Codec_BusFree(void)
{
    return !i2c_hold_held(&pmr171_i2c_hold);
}

volatile uint8_t pmr171_saved_model = EEPROMCAL_MODEL_NONE;
volatile uint8_t pmr171_saved_head[2];   /* bytes 0-1 (type, in-use) of the start-up read, for an SWD read */
volatile uint8_t pmr171_i2c_slow;        /* 1: a quarter of the bus speed (unused since tx-enable-2: the slow reads served nothing) */

/* The tuner relay start-up's waits (expander_start_ms), on the bus delay's cycle counter. */
void Pmr171Expander_WaitMs(unsigned ms)
{
    for (unsigned m = 0; m < ms; m++)
        for (unsigned u = 0; u < 1000u; u += PMR171_I2C_HALF_US)
            Pmr171I2c_Delay(0);
}

void Pmr171Expander_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; /* the cycle counter for the delay */
    DWT->LAR = 0xC5ACCE55u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    Pmr171I2c_PinsInit();
    pmr171_expanders_failed = expander_start_ms(&pmr171_expanders, &pmr171_i2c, Pmr171Expander_WaitMs);
    /* the stock's saved model (setting 63), read again at every start-up: the import
     * runs once and later, and this needs no setting of ours. Bytes 0-127 only,
     * through the import's read path (read only). Not readable: today's rules. */
    {
        uint8_t head[EEPROMCAL_MODEL_READ_LEN];
        size_t got = Pmr171I2c_EepromRead(head, sizeof head);
        pmr171_saved_model = eepromcal_saved_model(head, got);
        pmr171_saved_head[0] = got > 0 ? head[0] : 0xFFu;
        pmr171_saved_head[1] = got > 1 ? head[1] : 0xFFu;
    }
    /* the board identity, before any key-up: variant A (row 0, up to three reads), the
     * expanders that answered and the saved model; anything the table lacks, or a saved
     * model naming another radio, stays unknown, receive only */
    rfp_board_inputs_t in = { RFP_IO, 0, pmr171_expanders_failed, pmr171_saved_model };
    for (int i = 0; i < 3 && in.a_status == RFP_IO; i++) { in.a_status = rfp_variant_a_read(&pmr171_expanders, &in.a); }
    pmr171_board_in = in;
    (void)rfp_board_identify(&in, &pmr171_board);
}

/* owner-asks: the model question (rfp_board.h). The settings load after this start-up read, so
 * the answer (setting 671) is applied then (ui_driver.c) and again when it changes. */
rfp_board_inputs_t pmr171_board_in = { RFP_IO, 0, 0xFFu, EEPROMCAL_MODEL_NONE };

void Pmr171Expander_ApplyAnswer(void)
{
    (void)rfp_board_apply(&pmr171_board_in, pmr171_model_ask, &pmr171_board);
}

_Bool Pmr171Expander_ModelAsk(void)
{
    return rfp_board_mismatch(&pmr171_board_in) && pmr171_model_ask == RFP_ASK_NONE;
}

/* The Si5351 shares the bus: the stock writes it at 0xC0 (7-bit 0x60) through the
 * same bit-banged routines as the expanders. */
#define PMR171_SI5351_ADDR7 0x60u

int Pmr171Si5351_Write(uint8_t reg, const uint8_t *val, size_t len)
{
    uint8_t buf[SOFTI2C_MAX_LEN];
    if (!val || len == 0 || len >= SOFTI2C_MAX_LEN) return -1;
    buf[0] = reg;
    memcpy(buf + 1, val, len);
    return softi2c_write(&pmr171_i2c, PMR171_SI5351_ADDR7, buf, len + 1) == SOFTI2C_OK ? 0 : -1;
}

size_t __attribute__((noinline)) Pmr171I2c_EepromRead(uint8_t *img, size_t len)
{
    return eepromcal_read(&pmr171_i2c, img, len);
}

size_t __attribute__((noinline)) Pmr171I2c_EepromReadAt(uint16_t addr, uint8_t *buf, size_t len)
{
    return eepromcal_read_at(&pmr171_i2c, addr, buf, len);
}

int Pmr171Si5351_Ready(void)
{
    return softi2c_write(&pmr171_i2c, PMR171_SI5351_ADDR7, NULL, 0) == SOFTI2C_OK ? 0 : -1;
}

int Pmr171Fm_Write(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (addr7 != PMR171_FM_ADDR7 || i2c_hold_held(&pmr171_i2c_hold)) return -1;
    return softi2c_write(&pmr171_i2c, PMR171_FM_ADDR7, data, len) == SOFTI2C_OK ? 0 : -1;
}

int Pmr171Fm_Read(uint8_t addr7, const uint8_t *wr, size_t wlen, uint8_t *rd, size_t rlen)
{
    if (addr7 != PMR171_FM_ADDR7 || i2c_hold_held(&pmr171_i2c_hold)) return -1;
    return softi2c_write_read(&pmr171_i2c, PMR171_FM_ADDR7, wr, wlen, rd, rlen) == SOFTI2C_OK ? 0 : -1;
}

static int cmp_addr(uint8_t a) { return a == 0x68u || a == 0x0Cu || a == 0x19u || a == 0x1Eu; }

int Pmr171Cmp_Write(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (!cmp_addr(addr7)) return -1;
    if (i2c_hold_held(&pmr171_i2c_hold)) return -2;
    return softi2c_write(&pmr171_i2c, addr7, data, len) == SOFTI2C_OK ? 0 : -1;
}

int Pmr171Cmp_Read(uint8_t addr7, uint8_t reg, uint8_t *rd, size_t rlen)
{
    if (!cmp_addr(addr7)) return -1;
    if (i2c_hold_held(&pmr171_i2c_hold)) return -2;
    return softi2c_write_read(&pmr171_i2c, addr7, &reg, 1, rd, rlen) == SOFTI2C_OK ? 0 : -1;
}

int Pmr171TxSwitch_SpkMayOn(void);   /* defined in the txswitch glue */

void Pmr171Expander_SpeakerAmp(void)
{
    static uint8_t on;
    /* spkamp-tx: not while a key-up holds it off; the unkey turns it on then */
    if (!on && Pmr171TxSwitch_SpkMayOn() && expander_set_bit(&pmr171_expanders, 0, 3, 1) == EXP_OK)
        on = 1;
}

void Pmr171Expander_PanelReset(void)
{
    const uint32_t s1 = expander_set_bit(&pmr171_expanders, 0, 5, 1);
    HAL_Delay(1);
    const uint32_t s2 = expander_set_bit(&pmr171_expanders, 0, 5, 0);
    HAL_Delay(10);
    const uint32_t s3 = expander_set_bit(&pmr171_expanders, 0, 5, 1);
    HAL_Delay(300);
    const uint32_t stalls = pmr171_i2c_stalls > 0xFFFFu ? 0xFFFFu : pmr171_i2c_stalls;
    pmr171_diag.expanders = pmr171_expanders_failed | (uint32_t)pmr171_expanders.started << 8
                            | (uint32_t)expander_output(&pmr171_expanders, 0) << 16;
    pmr171_diag.panel_reset = (s1 & 15u) | (s2 & 15u) << 4 | (s3 & 15u) << 8 | 1u << 12 | stalls << 16;
    uint16_t pins = 0;                           /* bit 5: the reset line's real level */
    const uint32_t s4 = expander_read_inputs(&pmr171_expanders, 0, &pins);
    pmr171_diag.exp0_in = pins | (s4 & 0xFFu) << 16 | 1u << 24;
}

/* The stock's power-on step sets exp 2 bit 5 low and bit 6 high beside PC13 high; the
 * power-off undoes both (bit 5 high, bit 6 low), as the stock switches them with PC13. */
void Pmr171Expander_PowerOff(void)
{
    (void)expander_set_bit(&pmr171_expanders, 0, 3, 0);     /* speaker amp off, as the stock's cut */
    (void)expander_set(&pmr171_expanders, 2, 0x0060u, 0x0020u);
}

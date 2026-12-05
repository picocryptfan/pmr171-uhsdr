/* The firmware update's restart into the chip's USB updater (the ROM's DFU), after a confirm on
 * the radio: the state, the hardware steps and the screen for firmware/fwupdate. The bootloader
 * reads 0x99 at SRAM2_BASE first thing after the reset and jumps to the ROM (bootloader_main.c).
 * Nothing here writes flash. */
#include "uhsdr_board.h"
#include "pmr171_fwupdate_glue.h"   /* before the portable headers: their <stdbool.h> would change its bool */
#include "adc.h"
#include "ui_driver.h"
#include "radio_management.h"
#include "pmr171_rfpath_glue.h"
#include "pmr171_txprotect_glue.h"
#include "pmr171_swrsweep_glue.h"
#include "pmr171_tuner_glue.h"
#include "pmr171_eepromcal_glue.h"
#include "meters.h"
#include "ui_driver.h"
#include "uikeys.h"
#include "fwupdate.h"
#include "meters.h"
#include "pmr171_uiapps_glue.h"
#if defined(PMR171_CAT)
#include "pmr171_oproto_glue.h"
#endif

static fu_t fu;

static void env(fu_env_t *e)
{
    e->tx = ts.txrx_mode == TRX_MODE_TX;
    e->tx_pending = ts.ptt_req      /* a key-up asked for and not yet made */
#if defined(PMR171_CAT)
        || Pmr171Oproto_PttActive() /* a link's PTT */
#endif
        ;
    /* pwmt.voltage is the battery in 10 mV, 0 before the first reading; the warning level is
     * the low-battery setting (meters_low_battery: off unless its bit 7 is set) */
    e->battery_low = pwmt.voltage > 0 && meters_low_battery(pwmt.voltage, ts.low_power_config);
}

static void h_save(void *x) { (void)x; UiDriver_SaveForRestart(); }
static void h_word(void *x, uint32_t v) { (void)x; *(__IO uint32_t *)(SRAM2_BASE) = v; }
static void h_dsb(void *x) { (void)x; __DSB(); }
static void h_clean(void *x) { (void)x; SCB_CleanDCache(); }
static void h_reset(void *x) { (void)x; NVIC_SystemReset(); }
static const fu_hooks_t hooks = { h_save, h_word, h_dsb, h_clean, h_reset, NULL };

uint8_t Pmr171Update_EnterRom(void)
{
    fu_env_t e;
    env(&e);
    return fu_enter(&e, &hooks);
}

uint8_t Pmr171Update_Request(uint8_t *why)
{
    fu_env_t e;
    env(&e);
    const uint8_t a = fu_request(&fu, &e, HAL_GetTick(), why);
    if (a == FU_OK)
    {
        UiDriver_LcdBlankingStartTimer();   /* a dark screen lights, so the question is seen before any key answers it */
        Pmr171UiApps_UpdateAsk();
    }
    return a;
}

int Pmr171Update_Key(unsigned key, int is_long, int arg)
{
    if (!fu.up)
        return false;
    fu_env_t e;
    env(&e);
    uint8_t why;
    const uint8_t k = fu_key(&fu, key == UK_LR && !is_long && arg > 0, &e, &why);
    if (k == FU_K_GO)
    {
        Pmr171UiApps_UpdateGo();   /* the last screen: what happens now, a second to read it */
        HAL_Delay(1000);
        Pmr171Update_EnterRom();   /* no return, unless the state moved since fu_key */
    }
    Pmr171UiApps_Restore();
    return true;
}

void Pmr171Update_Poll(void)
{
    if (fu.up)
        UiDriver_LcdBlankingStartTimer();   /* the screen stays lit while the question is up */
    if (fu_poll(&fu, HAL_GetTick()))
        Pmr171UiApps_Restore();
}

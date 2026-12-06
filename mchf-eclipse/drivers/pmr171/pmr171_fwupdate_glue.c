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
#include "serupd.h"
#include "oproto.h"
#include "pmr171_rfpath_glue.h"
#include "meters.h"
#include "pmr171_uiapps_glue.h"
#if defined(PMR171_CAT)
#include "pmr171_oproto_glue.h"
#endif

static fu_t fu;
static uint8_t su_up;        /* the confirm up is the serial update's */
static int su_port;
static fw_begin_t su_img;

static uint32_t battery_mv(void) { return (uint32_t)pwmt.voltage * 10u; }

/* UPDATE_STATE pushed to the link that asked: the confirm closed, or refused on Yes */
static void su_tell(uint8_t state, uint8_t why)
{
#if defined(PMR171_CAT)
    Pmr171Oproto_UpdateState(su_port, state, why);
#else
    (void)state; (void)why;
#endif
}

/* The confirm's Yes: the writer's block from the BEGIN, then the writer (pmr171_fwprog.c). Port 0 is USB,
 * 1 Bluetooth. Returns only when this image carries no writer: refused, no reason to give. */
uint8_t Pmr171Update_SerialGo(const void *b, uint8_t port)
{
    static fw_handoff_t h;   /* 2 KB and more: not on the stack */
    su_handoff_fill(&h, b, port == 1 ? FW_LINK_BT : FW_LINK_USB, pmr171_rfpath_model, 0, battery_mv());
    Pmr171Update_Handoff(&h);
    return FW_R_NONE;
}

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

/* A link's FW_UPDATE: the notice, then the restart by itself after FU_NOTICE_MS (Pmr171Update_Poll);
 * any key on the radio cancels. SET's row keeps the question (Pmr171Update_Request). */
uint8_t Pmr171Update_Notice(uint8_t *why)
{
    fu_env_t e;
    env(&e);
    const uint8_t a = fu_notice(&fu, &e, HAL_GetTick(), why);
    if (a == FU_OK)
    {
        UiDriver_LcdBlankingStartTimer();   /* a dark screen lights, so the notice is seen */
        Pmr171UiApps_UpdateNotice();
    }
    return a;
}

uint8_t Pmr171Update_SerialBegin(const void *img, int port, uint8_t *why)
{
    const fw_begin_t *b = img;
    fu_env_t e;
    env(&e);
    uint8_t w = su_begin_why(&e, b, pmr171_rfpath_model, 0, battery_mv());
    if (w == FW_R_NONE && fu_notice(&fu, &e, HAL_GetTick(), &w) == FU_OK)
    {
        su_up = 1; su_port = port; su_img = *b;
        UiDriver_LcdBlankingStartTimer();
        Pmr171UiApps_UpdateNoticeSerial();
        *why = FW_R_NONE;
        return OPROTO_UPD_CONFIRM;
    }
    *why = w;   /* FU_BUSY: another question is up, refused with no reason */
    return OPROTO_UPD_REFUSED;
}

/* The question's answer or the notice's end: the writer (serial) or the restart (ROM) on FU_K_GO;
 * else the screen back and, on the serial path, UPDATE_STATE to the link. */
static void fu_finish(uint8_t k, uint8_t why)
{
    const uint8_t serial = su_up;
    su_up = 0;
    if (serial)
    {
        if (k == FU_K_GO)   /* the floor again, then the writer: no return when it goes */
            why = battery_mv() < SU_FLOOR_MV ? FW_R_FLOOR : Pmr171Update_SerialGo(&su_img, (uint8_t)su_port);
        Pmr171UiApps_Restore();
        su_tell(k == FU_K_CANCEL ? OPROTO_UPD_IDLE : OPROTO_UPD_REFUSED, k == FU_K_CANCEL ? FW_R_NONE : why);
        return;
    }
    if (k == FU_K_GO)
    {
        Pmr171UiApps_UpdateGo();   /* the last screen: what happens now, a second to read it */
        HAL_Delay(1000);
        Pmr171Update_EnterRom();   /* no return, unless the state moved since fu_key */
    }
    Pmr171UiApps_Restore();
}

/* A key on the radio while the question or the notice is up (a link's keys never get here while
 * it is: fu_local_only). The notice: any key cancels. */
int Pmr171Update_Key(unsigned key, int is_long, int arg)
{
    if (!fu.up)
        return false;
    fu_env_t e;
    env(&e);
    uint8_t why;
    why = FW_R_NONE;
    fu_finish(fu_key(&fu, key == UK_LR && !is_long && arg > 0, &e, &why), why);
    return true;
}

int Pmr171Update_SerialUp(void) { return su_up; }

int Pmr171Update_Up(void)
{
    return fu_local_only(&fu);
}

void Pmr171Update_Poll(void)
{
    if (fu.up)
        UiDriver_LcdBlankingStartTimer();   /* the screen stays lit while the question is up */
    if (fu.up && fu.notice)   /* the notice's 5 s: then it goes ahead as on Yes */
    {
        fu_env_t e;
        env(&e);
        uint8_t why = FW_R_NONE;
        const uint8_t k = fu_notice_poll(&fu, &e, HAL_GetTick(), &why);
        if (k != FU_K_NONE)
            fu_finish(k, why);
        return;
    }
    if (fu_poll(&fu, HAL_GetTick()))
    {
        Pmr171UiApps_Restore();
        if (su_up) { su_up = 0; su_tell(OPROTO_UPD_IDLE, FW_R_NONE); }
    }
}

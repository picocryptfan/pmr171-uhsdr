/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the GPS module (pmr171_gps_glue.h). */
#if defined(PMR171_BOARD) && defined(PMR171_CAT)
#include <stdio.h>
#include <string.h>
#include "uhsdr_board.h"
#include "uhsdr_rtc.h"
#include "pmr171_full_pins.h"
#include "gps.h"
#include "uiapps.h"   /* ua_gps_t, after gps.h: both portable */
#include "pmr171_gps_glue.h"
#include "pmr171_compass_glue.h"
#include "pmr171_crypt_glue.h"

#ifndef USART_CR1_RXNEIE
#define USART_CR1_RXNEIE USART_CR1_RXNEIE_RXFNEIE
#endif
#ifndef USART_CR1_TXEIE
#define USART_CR1_TXEIE USART_CR1_TXEIE_TXFNFIE
#endif
#ifndef USART_ISR_RXNE
#define USART_ISR_RXNE USART_ISR_RXNE_RXFNE
#endif
#ifndef USART_ISR_TXE
#define USART_ISR_TXE USART_ISR_TXE_TXFNF
#endif
#ifndef USART_ICR_NECF
#define USART_ICR_NECF USART_ICR_NCF
#endif
#define GPS_BAUD        9600u
#define GPS_RX_SIZE     512u      /* half a second of NMEA at 9600 */
#define GPS_TX_SIZE     64u       /* one $PCAS03 */
#define GPS_SLICE       128u      /* bytes parsed a pass at most */
#define GPS_START_MS    1000u     /* the module's own start-up before $PCAS03 */
#define GPS_CLOCK_MS    60000u    /* the clock is set at most this often */
#define GPS_CLOCK_OFF_S 2         /* and only when off by this much */
#define GPS_ERR_ICR     (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF)

extern RTC_HandleTypeDef hrtc;

uint8_t pmr171_gps_en = PMR171_GPS_EN_DEFAULT;
uint8_t pmr171_gps_clock = PMR171_GPS_CLOCK_DEFAULT;
uint8_t pmr171_gps_grid = PMR171_GPS_GRID_DEFAULT;

static volatile uint8_t rx_buf[GPS_RX_SIZE];
static volatile uint32_t rx_head, rx_tail;        /* head: the interrupt; tail: main loop */
static volatile uint8_t tx_buf[GPS_TX_SIZE];
static volatile uint32_t tx_head, tx_tail;        /* head: main loop; tail: the interrupt */
static volatile uint32_t line_errors;
static struct gps G;
static uint8_t running, pcas_due;
static uint32_t line_ms;      /* the tick at the last NMEA line, good or bad */
static uint8_t have_line;
_Static_assert(UA_GPS_F_POS == GPS_F_POS && UA_GPS_F_ALT == GPS_F_ALT && UA_GPS_F_SPEED == GPS_F_SPEED
               && UA_GPS_F_COURSE == GPS_F_COURSE && UA_GPS_F_DATE == GPS_F_DATE, "the screen's flags are gps.h's");
static uint32_t clock_set_ms, soft_utc, soft_tick;
static uint8_t clock_set, soft_ok;

/* PA3 USART2_RX AF7, PH13 UART4_TX AF8, pull-up (docs/pin-map.md rows PA3 and PH13).
 * PA3 was analog only: ADC2 input 15 in UHSDR's set-up, a value our image never reads. */
static void pins_init(void)
{
    GPIO_InitTypeDef g = { 0 };
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = PMR171_FULL_GPS_RX_PIN;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(PMR171_FULL_GPS_RX_PORT, &g);
    g.Pin = PMR171_FULL_GPS_TX_PIN;
    g.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(PMR171_FULL_GPS_TX_PORT, &g);
}

void USART2_IRQHandler(void)
{
    const uint32_t isr = USART2->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        USART2->ICR = GPS_ERR_ICR;
        line_errors++;
    }
    if (isr & USART_ISR_RXNE) {                   /* the ring, nothing more */
        const uint8_t c = (uint8_t)USART2->RDR;
        const uint32_t h = (rx_head + 1u) % GPS_RX_SIZE;
        if (h != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = h;
        }
    }
}

void UART4_IRQHandler(void)
{
    if ((UART4->CR1 & USART_CR1_TXEIE) && (UART4->ISR & USART_ISR_TXE)) {
        if (tx_tail != tx_head) {
            UART4->TDR = tx_buf[tx_tail];
            tx_tail = (tx_tail + 1u) % GPS_TX_SIZE;
        } else {
            UART4->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

/* The kernel clock is PCLK1 unless the clock set-up picked another source: then no GPS. */
static void port_start(void)
{
    if (RCC->D2CCIP2R & RCC_D2CCIP2R_USART28SEL_Msk)
        return;
    const uint32_t brr = (HAL_RCC_GetPCLK1Freq() + GPS_BAUD / 2u) / GPS_BAUD;
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    HAL_NVIC_DisableIRQ(UART4_IRQn);
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();
    pins_init();
    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = USART_CR3_OVRDIS;
    USART2->BRR = brr;
    UART4->CR1 = 0;
    UART4->CR2 = 0;
    UART4->CR3 = 0;
    UART4->BRR = brr;
    rx_head = rx_tail = tx_head = tx_tail = 0;
    USART2->ICR = GPS_ERR_ICR;
    USART2->CR1 = USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;   /* receive only */
    UART4->CR1 = USART_CR1_TE | USART_CR1_UE;                       /* send only */
    HAL_NVIC_SetPriority(USART2_IRQn, 14, 0);
    HAL_NVIC_SetPriority(UART4_IRQn, 14, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_NVIC_EnableIRQ(UART4_IRQn);
    gps_init(&G);
    running = 1;
    pcas_due = 1;
}

static void port_stop(void)
{
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    HAL_NVIC_DisableIRQ(UART4_IRQn);
    USART2->CR1 = 0;
    UART4->CR1 = 0;
    gps_init(&G);
    running = 0;
}

static void send_pcas03(void)
{
    char line[GPS_TX_SIZE];
    const size_t n = gps_pcas03(line, sizeof line);
    if (n == 0 || n >= GPS_TX_SIZE)
        return;
    for (size_t i = 0; i < n; i++)
        tx_buf[i] = (uint8_t)line[i];
    tx_tail = 0;
    __DMB();
    tx_head = (uint32_t)n;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    UART4->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(primask);
}

/* 1 Monday .. 7 Sunday, as the RTC counts */
static uint8_t weekday(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3)
        y--;
    const uint8_t w = (uint8_t)((y + y / 4u - y / 100u + y / 400u + t[(m - 1u) % 12u] + d) % 7u);   /* 0 Sunday */
    return w ? w : 7u;
}

/* With a fix and clock from GPS on: the RTC to GPS UTC, at most once a minute and only
 * when 2 s or more off (or on another day); with no RTC, a clock from GPS time and the tick. */
static void clock_tick(uint32_t now)
{
    struct gps_fix f;
    char grid[9];
    if (!pmr171_gps_clock || (clock_set && now - clock_set_ms < GPS_CLOCK_MS))
        return;
    Pmr171Gps_Now(&f, grid);
    if (!f.fix || (f.flags & (GPS_F_DATE | GPS_F_TIME)) != (GPS_F_DATE | GPS_F_TIME) || f.year < 2000u || f.year > 2099u)
        return;
    clock_set = 1;
    clock_set_ms = now;
    soft_utc = f.utc_ms;
    soft_tick = now;
    soft_ok = 1;
    if (!ts.rtc_present)
        return;
    RTC_TimeTypeDef t;
    RTC_DateTypeDef d;
    Rtc_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);   /* after the time: frees the shadow registers */
    const int32_t rtc_s = (int32_t)t.Hours * 3600 + (int32_t)t.Minutes * 60 + (int32_t)t.Seconds;
    int32_t off = rtc_s - (int32_t)(f.utc_ms / 1000u);
    if (off < 0)
        off = -off;
    const int same_day = d.Year == f.year - 2000u && d.Month == f.month && d.Date == f.day;
    if (same_day && off < GPS_CLOCK_OFF_S)
        return;
    const uint32_t s = f.utc_ms / 1000u;
    memset(&t, 0, sizeof t);
    t.Hours = (uint8_t)(s / 3600u);
    t.Minutes = (uint8_t)(s / 60u % 60u);
    t.Seconds = (uint8_t)(s % 60u);
    t.TimeFormat = RTC_HOURFORMAT12_AM;
    t.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
    t.StoreOperation = RTC_STOREOPERATION_RESET;
    d.Year = (uint8_t)(f.year - 2000u);
    d.Month = f.month;
    d.Date = f.day;
    d.WeekDay = weekday(f.year, f.month, f.day);
    HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN);
    Pmr171Crypt_RtcSet();                       /* the time base takes the RTC again */
}

void Pmr171Gps_Tick(void)
{
    const uint32_t now = HAL_GetTick();
    if (pmr171_gps_en != running) {
        if (pmr171_gps_en)
            port_start();
        else
            port_stop();
        if (!running)
            return;
    }
    if (!running)
        return;
    if (pcas_due && now >= GPS_START_MS) {
        pcas_due = 0;
        send_pcas03();
    }
    for (uint32_t i = 0; i < GPS_SLICE && rx_tail != rx_head; i++) {
        const uint8_t c = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1u) % GPS_RX_SIZE;
        if (gps_feed(&G, c, now) != GPS_NONE) {
            line_ms = now;
            have_line = 1;
        }
    }
    clock_tick(now);
}

int Pmr171Gps_Now(struct gps_fix *f, char grid[9])
{
    const uint32_t now = HAL_GetTick();
    grid[0] = 0;
    if (!running) {
        memset(f, 0, sizeof *f);
        return 0;
    }
    gps_now(&G, now, f);
    if (f->flags & GPS_F_TIME) {
        f->utc_ms += now - G.time_ms;              /* under 3 s: gps_now drops an older time */
        if (f->utc_ms >= GPS_DAY_MS) {
            f->utc_ms -= GPS_DAY_MS;
            f->flags &= (uint8_t)~GPS_F_DATE;      /* the date rolls with the next RMC */
        }
    }
    if (!(f->flags & GPS_F_POS))
        return 0;
    return gps_grid(f->lat_e7, f->lon_e7, grid, 8);
}

int Pmr171Gps_Grid(char *out, int chars)
{
    struct gps_fix f;
    char grid[9];
    if (!pmr171_gps_grid || (chars != 4 && chars != 6 && chars != 8))
        return 0;
    if (Pmr171Gps_Now(&f, grid) != 8 || !f.fix)
        return 0;
    memcpy(out, grid, (size_t)chars);
    out[chars] = 0;
    return chars;
}

int Pmr171Gps_UtcMs(uint32_t *ms)
{
    if (!soft_ok)
        return 0;
    *ms = (soft_utc + (HAL_GetTick() - soft_tick)) % GPS_DAY_MS;
    return 1;
}

int Pmr171Gps_ClockSync(uint32_t *utc_ms, uint32_t *at)
{
    struct gps_fix f;
    if (!running || !pmr171_gps_en || !pmr171_gps_clock || !soft_ok)
        return 0;
    gps_now(&G, HAL_GetTick(), &f);
    if (!f.fix)
        return 0;
    *utc_ms = soft_utc;
    *at = soft_tick;
    return 1;
}

void Pmr171Gps_StatusText(char *out, size_t n)
{
    struct gps_fix f;
    char grid[9];
    if (!pmr171_gps_en) {
        snprintf(out, n, "OFF");
        return;
    }
    const int g = Pmr171Gps_Now(&f, grid);
    if (f.fix && g == 8) {
        grid[6] = 0;
        snprintf(out, n, "%2u SAT %s", f.sats, grid);
    } else {
        snprintf(out, n, "NO FIX %2u SAT", f.sats);
    }
}
/* the sun's times, worked out again only for a new date or a move of 0.01 degree */
static struct { int32_t la, lo; uint16_t y; uint8_t m, d, ok; int8_t st; int16_t r, s; } sun_c;

void Pmr171Gps_Screen(struct ua_gps *g)
{
    struct gps_fix f;
    memset(g, 0, sizeof *g);
    Pmr171Compass_Fill(g);   /* the compass module's heading and tilt, when it answers */
    g->line_age_ms = running && have_line ? HAL_GetTick() - line_ms : UINT32_MAX;
    if (Pmr171Gps_Now(&f, g->grid) != 8)
        g->grid[0] = 0;
    g->fix = f.fix;
    g->sats = f.sats;
    g->flags = f.flags;
    g->lat_e7 = f.lat_e7;
    g->lon_e7 = f.lon_e7;
    g->alt_dm = f.alt_dm;
    g->speed_dkmh = f.speed_dkmh;
    g->course_dd = f.course_dd;
    g->year = f.year;
    g->month = f.month;
    g->day = f.day;
    g->utc_ok = Pmr171Gps_UtcMs(&g->utc_ms) ? 1u : 0u;
    g->sun = GPS_SUN_BAD;
    if (!f.fix || (f.flags & (GPS_F_POS | GPS_F_DATE)) != (GPS_F_POS | GPS_F_DATE))
        return;
    const int32_t la = f.lat_e7 / 100000, lo = f.lon_e7 / 100000;
    if (!sun_c.ok || sun_c.la != la || sun_c.lo != lo || sun_c.y != f.year || sun_c.m != f.month || sun_c.d != f.day) {
        sun_c.st = (int8_t)gps_sun(f.lat_e7, f.lon_e7, f.year, f.month, f.day, &sun_c.r, &sun_c.s);
        sun_c.la = la; sun_c.lo = lo; sun_c.y = f.year; sun_c.m = f.month; sun_c.d = f.day; sun_c.ok = 1;
    }
    g->sun = sun_c.st;
    g->rise_min = sun_c.r;
    g->set_min = sun_c.s;
}
#endif

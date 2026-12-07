/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the GPS module (firmware/gps). USART2 receives on PA3 and
 * UART4 sends on PH13, both 9600 8N1, as the stock (docs/reports/uart-trace.md). The
 * receive interrupt only fills a ring; lines are parsed from the main loop's tick.
 * -DPMR171_BOARD with -DPMR171_CAT. */
#ifndef PMR171_GPS_GLUE_H
#define PMR171_GPS_GLUE_H
#include <stddef.h>
#include <stdint.h>
struct gps_fix;                       /* firmware/gps/gps.h: kept out of UHSDR's menu code, whose bool differs */

#define PMR171_GPS_EN_DEFAULT     1u   /* EEPROM_PMR171_GPS: the module read, on by default */
#define PMR171_GPS_CLOCK_DEFAULT  1u   /* EEPROM_PMR171_GPS_CLOCK: the clock set from GPS UTC, on by default */
#define PMR171_GPS_GRID_DEFAULT   1u   /* EEPROM_PMR171_GPS_GRID: the station grid from GPS, on by default */

extern uint8_t pmr171_gps_en, pmr171_gps_clock, pmr171_gps_grid;

/* the main loop: start or stop the port, parse what came in, set the clock */
void     Pmr171Gps_Tick(void);
/* the fix now (fix 0, no position when stale or off), UTC moved on to now; the
 * 8-character grid into grid[9] when a position is held; returns the grid's length */
int      Pmr171Gps_Now(struct gps_fix *f, char grid[9]);
/* the grid to 4, 6 or 8 characters while a fix is held and grid from GPS is on; else 0.
 * RAM only: the station grid in the store is never written from here */
int      Pmr171Gps_Grid(char *out, int chars);
/* UTC ms of the day from the GPS time and the tick, kept with no RTC; 0 when never set */
int      Pmr171Gps_UtcMs(uint32_t *ms);
/* the FT8 slot clock from GPS: UTC ms of the day *utc_ms at local tick *at, the last sync;
 * 1 only while GPS and GPS CLOCK are on and a fix is held, else 0 */
int      Pmr171Gps_ClockSync(uint32_t *utc_ms, uint32_t *at);
/* the GPS screen's read (firmware/uiapps ua_gps_t): the fix now, ms since the last NMEA line
 * (UINT32_MAX when none or the port is off), the clock, and today's sunrise and sunset here */
struct ua_gps;
void     Pmr171Gps_Screen(struct ua_gps *g);
/* the menu's read-only line: OFF, NO FIX and satellites, or satellites and the 6-character grid */
void     Pmr171Gps_StatusText(char *out, size_t n);

#endif

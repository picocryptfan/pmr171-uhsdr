/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: channel mode, the channel menu and the scans on the radio,
 * through firmware/chanui and firmware/scan (docs/reports/channels-ui.md).
 */
#ifndef PMR171_CHANUI_GLUE_H
#define PMR171_CHANUI_GLUE_H
/* No <stdbool.h>: ui_menu.c has its own bool. */
#include <stdint.h>

#define PMR171_SCAN_SLEVEL_DEFAULT 5u    /* S5 */
#define PMR171_SCAN_SLEVEL_MAX     15u
extern uint8_t pmr171_scan_slevel;      /* config id 491: SSB, CW and AM stop at this S level */
/* The scan settings (config ids 554-560, SET and the menu): range, its two channels, what a
 * signal does (scan_resume), the wait and the time in seconds, the priority channel (0 off). */
extern uint8_t pmr171_scan_range, pmr171_scan_on_sig, pmr171_scan_wait, pmr171_scan_time;
extern uint16_t pmr171_scan_from, pmr171_scan_to, pmr171_scan_prio;

/* From the key scan: each keys_step event (kind 1 short, 2 long; code the stock key). Queued. */
void Pmr171ChanUi_KeyEvent(uint8_t kind, uint8_t code);
/* Stock CAT 0x42: 0 VFO mode, 1 channel mode. Taken in the tick as BAND held, only from VFO or
 * channel mode, never in TX or a scan. */
void Pmr171ChanUi_CatMode(uint8_t chan);
/* From the encoder read, while channel mode has the encoder. Queued. */
void Pmr171ChanUi_Turn(int32_t detents);
/* 1 while MENU, LEFT, RIGHT and the encoder are channel mode's (or a scan runs). */
int  Pmr171ChanUi_OwnsKeys(void);
int  Pmr171ChanUi_ListUp(void);     /* the channels list is up: only its keys act */
int  Pmr171ChanUi_Scanning(void);   /* a scan runs: every key and the knob stop or skip it */
/* The main loop, every 10 ms: the queued keys, the scan step and its retune, the screen. */
void Pmr171ChanUi_Tick(void);
#endif

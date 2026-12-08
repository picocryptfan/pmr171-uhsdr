/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the antenna tuner's glue (firmware/tuner).  The relay driver, the tune
 * as a main-loop state machine, the menu's settings, TUNER_STATE and the match
 * record.  The receive image (PMR171_RX_ONLY) builds no tune and moves no relay.
 * _Bool, not bool: UHSDR has its own `typedef int bool` (txpolicy.h).
 */
#ifndef PMR171_TUNER_GLUE_H
#define PMR171_TUNER_GLUE_H

#include <stdint.h>

/* Menu settings (ui_configuration.c), read when no tune runs. */
extern uint8_t pmr171_tuner_on;      /* 0 off (the default), 1 on */
extern uint8_t pmr171_tuner_auto;    /* SWR x10: 14 off (the default), 15-80 */
extern uint8_t pmr171_tuner_accept;  /* SWR x10: 15-80, 30 */
extern uint8_t pmr171_tuner_time;    /* s: 2-40, 20 */
extern uint8_t pmr171_tuner_steps;   /* readings / 10: 2-100, 16 */
#define PMR171_TUNER_AUTO_OFF 14u

/* 1 when the board found at start-up has a row in the tuner's layout table. */
int         Pmr171Tuner_Present(void);
/* The TUNE key: long starts a tune (the stock's long TUNE), short switches the
 * tuner on or off; either stops a running tune.  The text for the bottom line. */
const char *Pmr171Tuner_Key(int is_long);
/* The main loop's 10 ms tick, before txprotect's.  Returns a text to show once
 * (the end of a tune, in plain words), else NULL. */
const char *Pmr171Tuner_Tick(uint32_t ms);
int         Pmr171Tuner_Busy(void);   /* 1 while a tune runs or waits for its relays */
/* The main view's T: tuner.h's tun_icon_t (0 no tuner, 1 off, 2 on, 3 matched, 4 a failed tune). */
int         Pmr171Tuner_Icon(void);
/* 1 while a tune runs: txprotect's SWR trip held for it, as the stock's (the TX timer still ends it). */
int         Pmr171Tuner_SwrHeld(void);
int         Pmr171Tuner_SourceCode(uint8_t code);   /* 0: not written (relays held off) */
#ifdef PMR171_PANELSIM
int         Pmr171Tuner_SimState(int s);   /* 3: tun_start's result (tuner.h), else -1 */
#endif
void        Pmr171Tuner_Reading(float fwd_w, float rev_w);   /* the meter's result */
/* The meter's band trim gate (tun_trim_applies); 1 with no tuner row. */
int         Pmr171Tuner_TrimApplies(int keyed);
/* The menu's status: "No tuner", "Tuning 42", "Matched 1.4" ... */
const char *Pmr171Tuner_StatusText(void);
/* TUNER_STATE's fields; 0 with no tuner (nothing to send). */
int         Pmr171Tuner_State(uint8_t *state, uint8_t *band, uint16_t *swr_x100,
                              uint16_t *readings, uint8_t *end);
/* The match record: read once at start-up (the config is loaded). */
void        Pmr171Tuner_LoadMatches(void);

#endif

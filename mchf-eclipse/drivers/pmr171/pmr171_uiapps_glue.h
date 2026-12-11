/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**  PMR-171: the screens behind the apps grid (../../firmware/uiapps): the grid, SET,
**  Links, VSWR, the linked view and the "not built" page, drawn as the screen mockup
**  (docs/screen-mockup.html) in P171 Mono. Nothing here transmits.
**  License:   GNU GPLv3
************************************************************************************/
#ifndef PMR171_UIAPPS_GLUE_H
#define PMR171_UIAPPS_GLUE_H

#include <stdint.h>   /* bool: UHSDR's own, from uhsdr_board.h before this header */

/* SET's new settings (ui_configuration.c, EEPROM_PMR171_KEY_LABELS to _CLOCK_SRC) */
extern uint8_t pmr171_key_labels, pmr171_linked_view, pmr171_clock_src, pmr171_meter;
extern uint8_t pmr171_model_ask;   /* owner-asks: the model question's answer, setting 671 */
extern int32_t pmr171_tz;   /* the time zone row, in quarter hours from UTC */
extern uint8_t pmr171_dst, pmr171_clock_secs;   /* small-fixes: daylight time (one hour more) and the clock's seconds */
/* settings-finish: the RTC's UTC hours and minutes to the time zone row's local time, for the clock shown */
void Pmr171UiApps_LocalTime(uint8_t* h, uint8_t* m);
extern uint8_t pmr171_mv_disp;   /* pmr171_mainview_glue.c: the main view's layout, config id 561 */

/* A SET row's value (settings.h ST_R_*), read and set as the SET page does: the menu items use these. */
int32_t Pmr171UiApps_RowGet(unsigned row);
void Pmr171UiApps_RowSet(unsigned row, int32_t v);
int Pmr171UiApps_RowSetLink(unsigned row, int32_t v);
unsigned Pmr171UiApps_AboutOffset(void);   /* panel simulator only: About's picked value, characters shifted left as drawn */
unsigned Pmr171UiApps_AboutHidden(void);   /* panel simulator only: its characters cut off at the start (0: fits) */
const char *Pmr171UiApps_SetSelLabel(void);   /* panel simulator only (PMR171_PANELSIM) */
/* The link's SET_TEXT on a text row: 0, 7 (busy) or 3 (refused). */
int Pmr171UiApps_TextSetLink(unsigned row, const char *t);
bool Pmr171UiApps_Up(void);      /* one of our screens covers the main view */
bool Pmr171UiApps_Linked(void);  /* the linked view alone is up: a knob turn closes it and tunes (encoder-fix) */
void Pmr171UiApps_AcallSlot(unsigned slot);   /* dead-keys: long 1-4, A-CALL's slot 0-3 */
void Pmr171UiApps_Open(void);    /* hold MENU on the main screen */
/* A key while Up(): true when the linked view closed and the key does its main-screen job too. */
bool Pmr171UiApps_Key(unsigned key, bool is_long, int arg);
/* Each pass of the key glue: the links, the bottom line's timer, the linked view (home_free:
 * the main screen is up with no list, panel or typing over it). */
void Pmr171UiApps_Poll(bool home_free);

void Pmr171UiApps_UpdateAsk(void);   /* the firmware update's question, a page of its own */
void Pmr171UiApps_UpdateGo(void);    /* its Yes: the last screen before the restart */
void Pmr171UiApps_UpdateNotice(void);        /* a link's update: the notice, its 5 s and that a key cancels */
void Pmr171UiApps_UpdateNoticeSerial(void);  /* the serial update's notice: its own lines */
void Pmr171UiApps_UpdateAskSerial(void);   /* the serial update's question: the same page, its own lines */
void Pmr171UiApps_Restore(void);
bool Pmr171UiApps_ResetStoreUp(void);   /* Reset store's question up: the key loop drops a link's keys */     /* the question gone: the screen under it again */

#endif

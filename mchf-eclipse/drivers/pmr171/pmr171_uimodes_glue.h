/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**  PMR-171: the mode's home screen (../../firmware/uimodes): CW, RTTY and PSK31 open
**  the text screen, FT8 its own. Nothing here transmits.
**  License:   GNU GPLv3
************************************************************************************/
#ifndef PMR171_UIMODES_GLUE_H
#define PMR171_UIMODES_GLUE_H
#include <stdint.h>
void Pmr171UiModes_Char(char c);              /* a decoder's character: any context, the audio interrupt too */
_Bool Pmr171UiModes_Up(void);                 /* the text or FT8 screen covers the main view */
_Bool Pmr171UiModes_TakesTurn(void);          /* the knob picks a decode, never tunes */
_Bool Pmr171UiModes_Key(unsigned key, _Bool is_long, int arg);   /* true: the key does its main-screen job too */
_Bool Pmr171UiModes_LegacyFree(void);         /* UHSDR's own text line, FreeDV status and snap marks may draw */
void Pmr171UiModes_Cover(void);              /* a list or panel opened over the screen: it closes until they do */
void Pmr171UiModes_Note(const char *msg);    /* owner-asks: a note the mode's screen shows when it opens (dropped for a mode with none) */
const char *Pmr171UiModes_Msg(void);         /* the screen's message line now, NULL for none (panelsim) */
void Pmr171UiModes_Poll(_Bool home_free);     /* the main loop, from Pmr171UiKeys_Poll */
#endif

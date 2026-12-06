/* The firmware update's restart into the chip's USB updater, PMR-171 builds (firmware/fwupdate). */
#ifndef PMR171_FWUPDATE_GLUE_H
#define PMR171_FWUPDATE_GLUE_H

#include <stdint.h>   /* ints, not bool: UHSDR's bool differs from <stdbool.h>'s */

/* Asks for the restart: shows the confirm and answers fu_answer, the reason in *why. */
uint8_t Pmr171Update_Request(uint8_t *why);
/* A key while the confirm is up: nonzero when it took the key (its key restarts, any other cancels). */
int     Pmr171Update_Key(unsigned key, int is_long, int arg);
/* The serial update's UPDATE_BEGIN from link port (0 USB, 1 Bluetooth): the checks (serupd.h), then the
 * same confirm as the ROM update's, worded for this path. Returns UPDATE_STATE's state (1 confirm up, 2 refused)
 * and its reason. b is a fw_begin_t (fwwriter.h). On Yes, Pmr171Update_SerialGo. */
uint8_t Pmr171Update_SerialBegin(const void *b, int port, uint8_t *why);
/* The handoff to the writer (fwprog's): no return when it goes, else the reason. Weak here: refuses. */
uint8_t Pmr171Update_SerialGo(const void *b, uint8_t port);
/* Nonzero while either question (the ROM update's or the serial update's) is up: only the radio's
 * own keys answer it then, never a link's (fwupdate.h fu_local_only). */
int     Pmr171Update_Up(void);
int     Pmr171Update_SerialUp(void);   /* a link's UPDATE_BEGIN notice is up: UPDATE_GET says confirm */
void    Pmr171Update_Poll(void);   /* the confirm's 30 s, the notice's 5 s */
uint8_t Pmr171Update_Notice(uint8_t *why);   /* a link's FW_UPDATE: the notice, fu_answer, the reason in *why */
/* The restart itself: refuses (returns the reason) while TX is on or asked for, or on a low
 * battery; else saves the settings, writes 0x99 to SRAM2_BASE and resets: no return. */
uint8_t Pmr171Update_EnterRom(void);

#endif

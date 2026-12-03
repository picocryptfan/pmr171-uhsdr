/* The firmware update's restart into the chip's USB updater, PMR-171 builds (firmware/fwupdate). */
#ifndef PMR171_FWUPDATE_GLUE_H
#define PMR171_FWUPDATE_GLUE_H

#include <stdint.h>   /* bool: UHSDR's own, from uhsdr_board.h before this header */

/* Asks for the restart: shows the confirm and answers fu_answer, the reason in *why. */
uint8_t Pmr171Update_Request(uint8_t *why);
/* A key while the confirm is up: true when it took the key (its key restarts, any other cancels). */
bool    Pmr171Update_Key(unsigned key, bool is_long, int arg);
void    Pmr171Update_Poll(void);   /* the confirm's 30 s */
/* The restart itself: refuses (returns the reason) while TX is on or asked for, or on a low
 * battery; else saves the settings, writes 0x99 to SRAM2_BASE and resets: no return. */
uint8_t Pmr171Update_EnterRom(void);

#endif

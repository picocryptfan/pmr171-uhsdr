/* The firmware update's restart into the chip's USB updater, PMR-171 builds (firmware/fwupdate). */
#ifndef PMR171_FWUPDATE_GLUE_H
#define PMR171_FWUPDATE_GLUE_H

#include <stdint.h>   /* ints, not bool: UHSDR's bool differs from <stdbool.h>'s */

/* Asks for the restart: shows the confirm and answers fu_answer, the reason in *why. */
uint8_t Pmr171Update_Request(uint8_t *why);
/* A key while the confirm is up: nonzero when it took the key (its key restarts, any other cancels). */
int     Pmr171Update_Key(unsigned key, int is_long, int arg);
void    Pmr171Update_Poll(void);   /* the confirm's 30 s */
/* The restart itself: refuses (returns the reason) while TX is on or asked for, or on a low
 * battery; else saves the settings, writes 0x99 to SRAM2_BASE and resets: no return. */
uint8_t Pmr171Update_EnterRom(void);

#endif

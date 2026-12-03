/* PMR-171: channels in flash sectors 12-13 (firmware/chanstore), the
 * channel_manager's backend on the board. Main loop only. */
#ifndef PMR171_CHAN_GLUE_H
#define PMR171_CHAN_GLUE_H

/* No includes: ui_menu.c has its own bool, which <stdbool.h> would change. */
struct chan_backend;

/* Opens the store; on a blank store with a stock block in sector 14, imports it once. */
void Pmr171Chan_Init(void);
const struct chan_backend *Pmr171Chan_Backend(void);
/* Main loop: writes a save that waited for an erase, once one is allowed. */
void Pmr171Chan_Poll(void);
/* Power-off path: writes what waits and runs a waiting erase. */
void Pmr171Chan_PowerOff(void);
int Pmr171Chan_EraseBusy(void);
int Pmr171Chan_EraseFinish(void);   /* review-pf2: waits for a background erase (6 s cap) before TX; 1 none running */   /* parity-fix-2: a channel sector erasing in the background */
/* The menu's import, asked first: replaces every channel with sector 14's. 1 done, 0 not. */
int Pmr171Chan_ImportStock(void);

/* A note for the screen once (a save refused, the store read only or closed), else NULL. */
const char *Pmr171Chan_Note(void);

/* Records the last import skipped: frequency or mode out of range. */
uint16_t Pmr171Chan_ImportSkipped(void);

#endif

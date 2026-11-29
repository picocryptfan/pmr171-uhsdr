/* PMR-171: channels in flash sectors 12-13 (firmware/chanstore), the
 * channel_manager's backend on the board. Main loop only. */
#ifndef PMR171_CHAN_GLUE_H
#define PMR171_CHAN_GLUE_H

#include <stdbool.h>
#include "channel_manager.h"

/* Opens the store; on a blank store with a stock block in sector 14, imports it once. */
void Pmr171Chan_Init(void);
const struct chan_backend *Pmr171Chan_Backend(void);
/* Main loop: writes a save that waited for an erase, once one is allowed. */
void Pmr171Chan_Poll(void);
/* Power-off path: writes what waits and runs a waiting erase. */
void Pmr171Chan_PowerOff(void);
/* The menu's import, asked first: replaces every channel with sector 14's. */
bool Pmr171Chan_ImportStock(void);

#endif

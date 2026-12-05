/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the ready-made channel sets (firmware/chansets) for the region setting:
 * at the first start into free slots of their blocks, and by the menu's
 * "Load Channel Sets", replacing those blocks.  Every write goes through the
 * channel manager, so the store and its format are as for any channel save.
 * Copyright (C) 2026  PMR-171 open-firmware project
 */
#include "uhsdr_board.h"     /* first: UHSDR's own bool, as every other unit sees ts */
#include "pmr171_chan_glue.h"
#include "pmr171_txpolicy_glue.h"
#include "chansets.h"

void Pmr171Chan_FirstSets(void)
{
    if (Pmr171Chan_FirstStart())
        (void)chansets_load(pmr171_region, 0, NULL);
}

int Pmr171Chan_LoadSets(void)
{
    if (ts.txrx_mode == TRX_MODE_TX)
        return 0;
    return chansets_load(pmr171_region, 1, NULL) == 0 ? 1 : 0;
}

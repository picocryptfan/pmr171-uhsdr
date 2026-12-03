/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: the SWR sweep's glue (firmware/swrsweep).  The receive image
 * (PMR171_RX_ONLY) builds none of it: no state, no scan flag, nothing keyed.
 * _Bool, not bool: UHSDR has its own `typedef int bool` (txpolicy.h).
 */
#ifndef PMR171_SWRSWEEP_GLUE_H
#define PMR171_SWRSWEEP_GLUE_H

#include <stdint.h>
#include "swrsweep.h"

/* Start a sweep of lo-hi (live: repeat until stopped); a sweep running is
 * stopped instead.  Returns the text for the bottom line. */
const char  *Pmr171SwrSweep_Start(uint32_t lo, uint32_t hi, _Bool live);
void         Pmr171SwrSweep_Tick(uint32_t ms);       /* the main loop, before txprotect's tick */
void         Pmr171SwrSweep_Reading(float fwd_w, float rev_w);
int          Pmr171SwrSweep_Scan(void);              /* txprotect's scan flag: keyed by the sweep */
_Bool        Pmr171SwrSweep_TakeChanged(void);
const sws_t *Pmr171SwrSweep_State(void);             /* NULL in the receive image */

#endif

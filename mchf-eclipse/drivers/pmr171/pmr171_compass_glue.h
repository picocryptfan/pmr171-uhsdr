/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the compass / motion-sensor module (firmware/compass).
 *
 * pmr171_compass (a cmp_t) starts with the start-up probe's answers, a
 * cmp_probe_t of 24 bytes, for an SWD read in receive (docs/reports/compass.md).
 * The bus: every transfer runs from the main loop (Pmr171Compass_Poll, and the
 * GPS screen's fill), as do the TX switch's expander writes, so one ends before
 * the other starts; while an interrupt's writer (the codec) holds the bus, the
 * calls send nothing and are tried again (Pmr171Cmp_Write/Read).
 */
#ifndef PMR171_COMPASS_GLUE_H
#define PMR171_COMPASS_GLUE_H
#include "compass.h"

struct ua_gps;
extern cmp_t pmr171_compass;
void Pmr171Compass_Poll(void);                 /* main loop: the probe, then the set-up steps */
void Pmr171Compass_Fill(struct ua_gps *g);     /* main loop: a read for the GPS screen */
#endif

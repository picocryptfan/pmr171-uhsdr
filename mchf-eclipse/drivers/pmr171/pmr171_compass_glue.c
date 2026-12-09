/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: the compass / motion-sensor module (pmr171_compass_glue.h). */
#include <string.h>
#include "uhsdr_board.h"
#include "compass.h"
#include "uiapps.h"
#include "pmr171_expander_glue.h"
#include "pmr171_compass_glue.h"

cmp_t pmr171_compass;

static int bus_wr(void *ctx, uint8_t a, const uint8_t *d, size_t n)
{
    (void)ctx;
    return Pmr171Cmp_Write(a, d, n);
}

static int bus_rd(void *ctx, uint8_t a, uint8_t reg, uint8_t *d, size_t n)
{
    (void)ctx;
    return Pmr171Cmp_Read(a, reg, d, n);
}

static const cmp_bus_t bus = { bus_wr, bus_rd, NULL };

void Pmr171Compass_Poll(void)
{
    if (pmr171_compass.probe.magic != CMP_PROBE_MAGIC)
        cmp_init(&pmr171_compass, &bus);
    (void)cmp_tick(&pmr171_compass, HAL_GetTick());
}

void Pmr171Compass_Fill(struct ua_gps *g)
{
    cmp_out_t o;
    if (pmr171_compass.probe.magic != CMP_PROBE_MAGIC || !cmp_read(&pmr171_compass, HAL_GetTick(), &o))
        return;
    g->compass = o.heading;
    g->compass_dd = o.heading_dd;
    g->attitude = o.attitude;
    g->pitch_dd = o.pitch_dd;
    g->roll_dd = o.roll_dd;
}

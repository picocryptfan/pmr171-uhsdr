/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171: FreeDV's state for its screen and its settings panel, from the fork's
 * freedv_uhsdr.c (panelsim: tools/panelsim/main/stubs.c). */
#ifndef PMR171_FDV_H
#define PMR171_FDV_H
#include <stdint.h>
typedef struct { uint8_t sync, tx, sub; int8_t snr; uint16_t ber_x100; } pmr171_fdv_t;
enum { PMR171_FDV_SUB = 0, PMR171_FDV_SQL, PMR171_FDV_LVL };   /* uikeys.h's uk_fdv_ctl */
/* sub: freedv_conf.mode (0 1600, 1 700D); sync, snr and BER 0 while the modem is closed */
void Pmr171Fdv_Get(pmr171_fdv_t* f);
int32_t Pmr171Fdv_PanelGet(unsigned ctl);
void Pmr171Fdv_PanelSet(unsigned ctl, int32_t v);
#endif

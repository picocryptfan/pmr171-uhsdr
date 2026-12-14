/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: receive filter switching on the expanders (firmware/rfpath),
 * called from UHSDR's filter selection on each frequency change.
 *
 * The variant: A is read once, like the stock, from expander 6 port 0 bits 6-7 after
 * the expander start-up. B, the stock's model identity, is the saved setting
 * pmr171_rfpath_model (EEPROM_PMR171_RFPATH_MODEL), by default the
 * model table's (6 on the PMR-171); set to unset (0xFF) nothing is switched and the
 * filters stay as the start-up left them.
 */
#ifndef PMR171_RFPATH_GLUE_H
#define PMR171_RFPATH_GLUE_H

#include <stdint.h>
#include <stddef.h>

#define PMR171_RFPATH_MODEL_UNSET 0xFFu
/* The model table: the receive filter model each board ships as (enum cat_model). The
 * PMR-171 is 6 (the owner, 29 Nov 2026); the TBR-119 and Q900 are not known yet. */
#define PMR171_RFPATH_MODEL_PMR171  6u
#define PMR171_RFPATH_MODEL_TBR119  PMR171_RFPATH_MODEL_UNSET
#define PMR171_RFPATH_MODEL_Q900    PMR171_RFPATH_MODEL_UNSET
#define PMR171_RFPATH_MODEL_DEFAULT PMR171_RFPATH_MODEL_PMR171   /* this build's board */

/* Both defined in radio_management.c, which tools/panelsim compiles without the
 * expanders: the setting, and the switch Pmr171RfPath_Init installs (NULL before). */
/* The model's name, keyed by the model id; NULL for an id not in the table (the TBR-119 and Q900 ids are not known yet).
   The start-up view and the early boot screen both use it. */
static inline const char* Pmr171_ModelName(uint8_t id)
{
    static const struct { uint8_t id; const char* name; } models[] = { { PMR171_RFPATH_MODEL_PMR171, "PMR-171" } };
    for (size_t i = 0; i < sizeof models / sizeof *models; i++) { if (models[i].id == id) { return models[i].name; } }
    return NULL;
}
extern uint8_t pmr171_rfpath_model; /* 0-7, or PMR171_RFPATH_MODEL_UNSET */
/* The board found at start-up (firmware/rfpath/rfp_board.h), set by Pmr171Expander_Init
 * before any key-up; unknown until then and on any board the table lacks, and the TX
 * policy refuses every key-up while it is. Defined in radio_management.c. */
struct rfp_board;   /* rfp_board_t, firmware/rfpath/rfp_board.h: include it to read the board */
extern struct rfp_board pmr171_board;
extern int (*pmr171_rfpath_switch)(uint32_t hz);
/* Whether pmr171_rfpath_switch(hz) would move a relay or path bit (the TX relay rule);
 * NULL before Pmr171RfPath_Init. */
extern int (*pmr171_rfpath_would_switch)(uint32_t hz);

/* Installs Pmr171RfPath_SetFrequency as the switch. Run after Pmr171Expander_Init. */
void Pmr171RfPath_Init(void);

/* Switches the receive filters for hz. Returns 1 when a filter moved. */
int Pmr171RfPath_SetFrequency(uint32_t hz);
/* bandpath-fix: the frequency the band path was last applied for with rfp_apply OK, 0 none since start-up */
uint32_t Pmr171RfPath_AppliedHz(void);
/* the receive LO's frequency, for diag (Pmr171Pll_Tune) */
void Pmr171RfPath_NoteLo(uint32_t hz);
/* part 2: the signal's frequency the band path should have, for diag */
void Pmr171RfPath_NoteSignal(uint32_t hz);
/* 1 when Pmr171RfPath_SetFrequency(hz) would move a filter; 0 on an unknown variant,
 * where it switches nothing either. */
int Pmr171RfPath_WouldSwitch(uint32_t hz);

/* For the TX bound check: the low-pass setting the relays hold, 0-7, or
 * RFP_LPF_UNKNOWN (rfpath.h) when nothing was pulsed or a pulse failed. This header
 * leaves rfpath.h out, so the config and menu code (and tools/panelsim) need only it. */
uint8_t Pmr171RfPath_LowPass(void);

/* What the switch selects for hz, with the same variant and flags it switches
 * with: band-pass entry 0-12 and low-pass setting 0-7, or 0xFF above 108 MHz
 * (relays left alone). 0 when the variant is unknown (nothing is switched).
 * The TX check compares these with the row's (txp_check_tx). */
int Pmr171RfPath_Selection(uint32_t hz, uint8_t *bpf_entry, uint8_t *lpf);

/* Expander 4's receive bits for hz (pins 7, 9-12; firmware/rfpath/rfp_exp4), through
 * expander_set. Nothing on an unknown variant. Receive only. */
void Pmr171RfPath_Exp4Rx(uint32_t hz);

#endif

/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: broadcast FM on the RDA5807-class chip (firmware/fmchip),
 * on the expander bus (pmr171_expander_glue.c), polled from the main loop.
 *
 * Open: the chip's id read and soft reset, then the audio lines of the model
 * table (fmchip_audio, keyed by model id and board variant A): exp 0 bit 14 low,
 * the exp 5 source bit, exp 0 bit 10 high. Close: the chip powered down and each
 * line back to the level it had before open, in reverse. A TX request while open
 * closes FM first in radio_management.c (fa_tx_handover, firmware/fmapp) and then
 * goes through every TX check as before; one whose close can't finish is refused.
 * Start-up is always closed; frequency, volume and presets are saved.
 *
 * The bus: every FM transfer runs from the main loop (Pmr171Fm_Poll, the menu, the
 * RADIO app), as do the TX switch's expander writes (RadioManagement_SwitchTxRx,
 * Pmr171TxProtect_Tick), so one ends before the other starts; an interrupt's writer
 * (the codec) claims the bus with i2c_hold and FM sends nothing while it is held.
 */
#ifndef PMR171_FM_GLUE_H
#define PMR171_FM_GLUE_H
#include <stdint.h>
#include "fmapp.h"
#include "musicapp.h"

#define PMR171_FM_PRESETS      10u   /* fmapp: keys 1-9 and 0 */
#define PMR171_FM_FREQ_DEFAULT 9380u  /* 10 kHz units: 93.8 MHz */
#define PMR171_FM_FREQ_MIN     8750u
#define PMR171_FM_FREQ_MAX     10800u
#define PMR171_FM_VOL_DEFAULT  6u
#define PMR171_FM_VOL_MAX      15u

/* Defined in radio_management.c, which tools/panelsim compiles without this glue:
 * 1 from open until the source bit is back at its receive level on close. */
extern volatile uint8_t pmr171_fm_open;
extern volatile uint32_t pmr171_fm_tx_refusals; /* TX requests refused while open */

extern uint16_t pmr171_fm_freq;                       /* EEPROM_PMR171_FM_FREQ */
extern uint8_t  pmr171_fm_vol;                        /* EEPROM_PMR171_FM_VOL */
extern uint16_t pmr171_fm_presets[PMR171_FM_PRESETS]; /* EEPROM_PMR171_FM_PRESET + n; 0: empty */

typedef enum {
    PMR171_FM_OK = 0, PMR171_FM_NO_MODEL, PMR171_FM_IN_TX, PMR171_FM_NO_CHIP, PMR171_FM_IO,
    PMR171_FM_MUSIC /* closed by Bluetooth MUSIC, which shares its audio line */
} pmr171_fm_result_t;

pmr171_fm_result_t Pmr171Fm_Open(void);
void Pmr171Fm_Close(void);
void Pmr171Fm_SetFreq(uint16_t f);   /* menu-out-fix: the Settings rows; f in 10 kHz units, in range */
void Pmr171Fm_SetVol(uint8_t v);
void Pmr171Fm_Seek(int up);              /* fmapp: RADIO's seek, while open */
void Pmr171Fm_Screen(fa_screen_t *out);  /* fmapp: what RADIO's screen shows (preset left -1) */
void Pmr171Fm_Poll(void); /* main loop: the chip's start-up, STC and status polls */
/* One audio route at a time (exp 0 bit 14): opening FM or MUSIC closes the other
 * first and waits for that close to finish. 0 done, 1 waiting (the poll opens it), -1 refused. */
int Pmr171Audio_Music(int open);   /* a close returns -1 while the route's close is owed */
/* MUSIC (musicapp.h): on while the route is in, wanted or its close owed; waiting for FM's close */
int Pmr171Audio_MusicOn(void);
int Pmr171Audio_MusicWaiting(void);
/* Ends MUSIC for cause (enum mu_end) before anything else: 0 off, go on; 1 the route is still in.
 * A PTT press since MUSIC opened (Pmr171Ptt_Presses, counted in the interrupt) is its cause, and
 * the main loop's poll ends it on a press that asked no TX. */
extern uint8_t pmr171_music_end;
int Pmr171Music_End(unsigned cause);

/* The menu's FM lines, item 0-6 (on/off, frequency, seek, volume, preset, save,
 * signal); mode 0 render, 1 an encoder step var, 2 DEFLT. 1 when a saved value
 * changed. int, not bool: UHSDR's bool is its own. */
int Pmr171Fm_MenuItem(unsigned item, int var, unsigned mode, char *options, const char **txt);
#endif

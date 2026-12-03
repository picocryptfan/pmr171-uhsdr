/* pmr171_afx.h: the five-band EQ, receive and TX, from firmware/audiofx,
 * in UHSDR's audio paths.  Bands 0 and 1 are UHSDR's bass and treble rows
 * (ts.dsp.bass_gain, treble_gain, tx_bass_gain, tx_treble_gain); bands 2
 * to 4 are peaks at 500, 1000 and 2000 Hz, rows 649-654.  GPLv3. */
#ifndef PMR171_AFX_H
#define PMR171_AFX_H
#include <stdint.h>
#include "arm_math.h"

#define PMR171_EQ_PEAKS     3u     /* bands 2-4 */
#define PMR171_EQ_MIN     (-20)    /* dB, the stock's range */
#define PMR171_EQ_MAX       20

extern int16_t pmr171_eq_rx[PMR171_EQ_PEAKS];   /* rows 649-651, dB, default 0 */
extern int16_t pmr171_eq_tx[PMR171_EQ_PEAKS];   /* rows 652-654, dB, default 0 */

/* On a change of any band, from the main loop, never the interrupt: the
 * new coefficients go into the idle set, then one byte store makes it live. */
void Pmr171Afx_SetRx(void);
void Pmr171Afx_SetTx(void);
/* In the audio interrupt, at 48 kHz, in place; ch the audio channel. */
void Pmr171Afx_RxEq(float32_t *buf, unsigned ch, unsigned n);
void Pmr171Afx_TxEq(float32_t *buf, unsigned n);
#endif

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

#define PMR171_TX_COMP_MAX  10u    /* row 655: 0 off, 1-10 the presets */
extern uint8_t pmr171_tx_comp;

/* On a change of any band, from the main loop, never the interrupt: the
 * new coefficients go into the idle set, then one byte store makes it live. */
void Pmr171Afx_SetRx(void);
void Pmr171Afx_SetTx(void);
/* In the audio interrupt, at 48 kHz, in place; ch the audio channel. */
void Pmr171Afx_RxEq(float32_t *buf, unsigned ch, unsigned n);
void Pmr171Afx_TxEq(float32_t *buf, unsigned n);

/* The TX compressor (afx_comp, full scale 32768): its level from row 655 on a
 * change, from the main loop; its block in the interrupt, after the TX EQ
 * and before UHSDR's ALC.  While it is on, UHSDR's own compression level is
 * held at 0, its gentlest (post-filter gain 1, the slowest ALC decay), so the
 * ALC is the last-ditch limiter only; while it is off, nothing changes. */
void Pmr171Afx_SetComp(void);
void Pmr171Afx_TxComp(float32_t *buf, unsigned n);
int16_t Pmr171Afx_UhsdrCompLevel(int16_t level);
#endif

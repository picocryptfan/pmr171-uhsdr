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

/* The receive passband edges, Hz, 50 Hz steps, rows 656-659: SSB low and
 * high, CW low and high.  Used only while the filter path is "Custom"
 * (PMR171_PATH_CUSTOM): an FIR from afx_bp_design at 12 kHz in place of the
 * pre-filter.  A width under PMR171_EDGE_MIN_WIDTH is clamped there: the
 * high edge raised, or the low edge lowered at the top; the rows keep what
 * was set. */
#define PMR171_EDGE_STEP          50u
#define PMR171_EDGE_MIN_WIDTH    200
#define PMR171_EDGES               4u
extern uint16_t pmr171_rx_edge[PMR171_EDGES];
extern const uint16_t pmr171_edge_min[PMR171_EDGES], pmr171_edge_max[PMR171_EDGES], pmr171_edge_def[PMR171_EDGES];
#define PMR171_RX_EDGE_LO_DEF    300u   /* 0-1000 */
#define PMR171_RX_EDGE_HI_DEF   2700u   /* 1000-5000 */
#define PMR171_CW_EDGE_LO_DEF    500u   /* 0-1500 */
#define PMR171_CW_EDGE_HI_DEF   1000u   /* 200-2000 */
/* From the main loop, on a change of a row or the path: the taps go into
 * the idle set, then one byte store makes it live; nothing unless the path
 * is "Custom".  cw: the CW rows, else the SSB rows. */
void Pmr171Afx_SetEdges(bool cw);
/* In the audio interrupt at 12 kHz, in place, n at most 32. */
void Pmr171Afx_RxEdges(float32_t *buf, unsigned ch, unsigned n);
#endif

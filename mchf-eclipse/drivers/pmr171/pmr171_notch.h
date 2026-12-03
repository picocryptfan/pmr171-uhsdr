/* pmr171_notch.h: the manual notch (UHSDR's bandstop biquad) with its
 * width a setting.  GPLv3. */
#ifndef PMR171_NOTCH_H
#define PMR171_NOTCH_H
#include <stdint.h>
#include "arm_math.h"

#define PMR171_NOTCH_BW_MIN      10u   /* Hz, -3 dB width */
#define PMR171_NOTCH_BW_MAX     600u
#define PMR171_NOTCH_FREQ_MAX  5000u   /* the menu's notch frequency bound: the encoder's narrow-filter bound */
#define PMR171_NOTCH_BW_DEFAULT  80u   /* UHSDR's fixed Q of 10 at its 800 Hz start */

extern uint16_t pmr171_notch_bw_hz;

/* coeffs in CMSIS df1 order b0, b1, b2, a1, a2 (a1, a2 negated) */
void Pmr171Notch_Bandstop(float32_t coeffs[5], float32_t f0, float32_t bw, float32_t fs);
#endif

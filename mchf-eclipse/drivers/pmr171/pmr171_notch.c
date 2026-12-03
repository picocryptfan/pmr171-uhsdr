/* pmr171_notch.c: the manual notch's biquad, UHSDR's AudioDriver_CalcBandstop
 * moved here so a host test can run it, with its -3 dB width a setting
 * instead of UHSDR's fixed Q of 10.  GPLv3. */
#include "pmr171_notch.h"
#include <math.h>

uint16_t pmr171_notch_bw_hz = PMR171_NOTCH_BW_DEFAULT;

void Pmr171Notch_Bandstop(float32_t coeffs[5], float32_t f0, float32_t bw, float32_t fs)
{
    if (bw < (float32_t)PMR171_NOTCH_BW_MIN) bw = (float32_t)PMR171_NOTCH_BW_MIN;
    if (bw > (float32_t)PMR171_NOTCH_BW_MAX) bw = (float32_t)PMR171_NOTCH_BW_MAX;
    const float32_t w0 = 2.0f * 3.14159265358979f * f0 / fs;
    /* alpha = tan(pi bw / fs) puts the -3 dB edges exactly bw apart at any f0; UHSDR's
     * sin(w0) / 2Q (Q = f0 / bw) came out 17 % narrow at 2 kHz in 12 kHz (test_notch) */
    const float32_t alpha = tanf(3.14159265358979f * bw / fs);
    const float32_t scaling = 1.0f + alpha;

    coeffs[0] = 1.0f / scaling;
    coeffs[1] = -2.0f * cosf(w0) / scaling;
    coeffs[2] = 1.0f / scaling;
    coeffs[3] = 2.0f * cosf(w0) / scaling;   /* already negated */
    coeffs[4] = (alpha - 1.0f) / scaling;    /* already negated */
}

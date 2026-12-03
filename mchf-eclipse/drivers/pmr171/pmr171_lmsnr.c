#include "pmr171_lmsnr.h"

lLMS leakyLMS;
uint8_t pmr171_nr_type;   /* 0 spectral NR, 1 leaky LMS NR */

void AudioDriver_LeakyLmsNr_Init(void)
{
    /////////////////////// LEAKY LMS noise reduction
    leakyLMS.n_taps =     64; //64;                       // taps
    leakyLMS.delay =    16; //16;                       // delay
    leakyLMS.dline_size = LEAKYLMSDLINE_SIZE;
    //int ANR_buff_size = FFT_length / 2.0;
    leakyLMS.position = 0;
    leakyLMS.two_mu =   0.00005;   // pmr171: half UHSDR's 0.0001, 3 dB more SNR gain and no burble on the host test                     // two_mu --> "gain"
    leakyLMS.two_mu_int = PMR171_LMS_GAIN_DEFAULT;
    leakyLMS.gamma =    0.1;                      // gamma --> "leakage"
    leakyLMS.gamma_int = 100;
    leakyLMS.lidx =     120.0;                      // lidx
    leakyLMS.lidx_min = 0.0;                      // lidx_min
    leakyLMS.lidx_max = 200.0;                      // lidx_max
    leakyLMS.ngamma =   0.001;                      // ngamma
    leakyLMS.den_mult = 6.25e-10;                   // den_mult
    leakyLMS.lincr =    1.0;                      // lincr
    leakyLMS.ldecr =    3.0;                     // ldecr
    //int leakyLMS.mask = leakyLMS.dline_size - 1;
    leakyLMS.mask = LEAKYLMSDLINE_SIZE - 1;
    leakyLMS.in_idx = 0;
    leakyLMS.on = 0;
    leakyLMS.notch = 0;
    /////////////////////// LEAKY LMS END

}

// Automatic noise reduction
// Variable-leak LMS algorithm
// taken from (c) Warren Pratts wdsp library 2016
// GPLv3 licensed
void AudioDriver_LeakyLmsNr (float32_t *in_buff, float32_t *out_buff, int buff_size, _Bool notch)
{
    int i, j, idx;
    float32_t c0, c1;
    float32_t y, error, sigma, inv_sigp;
    float32_t nel, nev;
    leakyLMS.two_mu = (float32_t)leakyLMS.two_mu_int * 1e-6f;  // pmr171: the stored setting, in millionths
        for (i = 0; i < buff_size; i++)
        {
            leakyLMS.d[leakyLMS.in_idx] = in_buff[i];

            y = 0;
            sigma = 0;

            for (j = 0; j < leakyLMS.n_taps; j++)
            {
                idx = (leakyLMS.in_idx + j + leakyLMS.delay) & leakyLMS.mask;
                y += leakyLMS.w[j] * leakyLMS.d[idx];
                sigma += leakyLMS.d[idx] * leakyLMS.d[idx];
            }
            inv_sigp = 1.0 / (sigma + 1e-10);
            error = leakyLMS.d[leakyLMS.in_idx] - y;

            if(notch)
            { // automatic notch filter
                out_buff[i] = error;
            }
            else
            { // noise reduction
                out_buff[i] = y;
            }
//          leakyLMS.out_buff[2 * i + 1] = 0.0;

            if((nel = error * (1.0 - leakyLMS.two_mu * sigma * inv_sigp)) < 0.0) nel = -nel;
            if((nev = leakyLMS.d[leakyLMS.in_idx] - (1.0 - leakyLMS.two_mu * leakyLMS.ngamma) * y - leakyLMS.two_mu * error * sigma * inv_sigp) < 0.0) nev = -nev;
            if (nev < nel)
            {
                if((leakyLMS.lidx += leakyLMS.lincr) > leakyLMS.lidx_max) leakyLMS.lidx = leakyLMS.lidx_max;
            }
            else
            {
                if((leakyLMS.lidx -= leakyLMS.ldecr) < leakyLMS.lidx_min) leakyLMS.lidx = leakyLMS.lidx_min;
            }
            leakyLMS.ngamma = leakyLMS.gamma * (leakyLMS.lidx * leakyLMS.lidx) * (leakyLMS.lidx * leakyLMS.lidx) * leakyLMS.den_mult;

            c0 = 1.0 - leakyLMS.two_mu * leakyLMS.ngamma;
            c1 = leakyLMS.two_mu * error * inv_sigp;

            for (j = 0; j < leakyLMS.n_taps; j++)
            {
                idx = (leakyLMS.in_idx + j + leakyLMS.delay) & leakyLMS.mask;
                leakyLMS.w[j] = c0 * leakyLMS.w[j] + c1 * leakyLMS.d[idx];
            }
            leakyLMS.in_idx = (leakyLMS.in_idx + leakyLMS.mask) & leakyLMS.mask;
        }
}

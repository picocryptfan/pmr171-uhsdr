/* pmr171_lmsnr.h: UHSDR's leaky LMS noise reduction (from Warren Pratt's
 * WDSP, GPLv3), moved out of audio_driver.c so a host test can run it. */
#ifndef PMR171_LMSNR_H
#define PMR171_LMSNR_H
/* no stdbool.h, and _Bool, not bool: UHSDR has its own `typedef int bool` */
#include <stdint.h>
#include "arm_math.h"
#define LEAKYLMSDLINE_SIZE 256 //512 // was 256 //2048   // dline_size
// 1024 funktioniert nicht
typedef struct
{// Automatic noise reduction
	// Variable-leak LMS algorithm
	// taken from (c) Warren Pratts wdsp library 2016
	// GPLv3 licensed
//	#define DLINE_SIZE 256 //512 //2048  // dline_size
	int16_t n_taps; // =     64; //64;                       // taps
	int16_t delay; // =    16; //16;                       // delay
	int dline_size; // = LEAKYLMSDLINE_SIZE;
	//int ANR_buff_size = FFT_length / 2.0;
	int position;// = 0;
	float32_t two_mu;// =   0.0001;   typical: 0.001 to 0.000001  = 1000 to 1 -> div by 1000000     // two_mu --> "gain"
	uint32_t two_mu_int;
	float32_t gamma;// =    0.1;      typical: 1.000 to 0.001  = 1000 to 1 -> div by 1000           // gamma --> "leakage"
	uint32_t gamma_int;
	float32_t lidx;// =     120.0;                      // lidx
	float32_t lidx_min;// = 0.0;                      // lidx_min
	float32_t lidx_max;// = 200.0;                      // lidx_max
	float32_t ngamma;// =   0.001;                      // ngamma
	float32_t den_mult;// = 6.25e-10;                   // den_mult
	float32_t lincr;// =    1.0;                      // lincr
	float32_t ldecr;// =    3.0;                     // ldecr
	//int ANR_mask = ANR_dline_size - 1;
	int mask;// = DLINE_SIZE - 1;
	int in_idx;// = 0;
	float32_t d [LEAKYLMSDLINE_SIZE];
	float32_t w [LEAKYLMSDLINE_SIZE];
	uint8_t on;// = 0;
	uint8_t notch;// = 0;
} lLMS;

extern lLMS leakyLMS;

#define PMR171_LMS_GAIN_DEFAULT 50u   /* two_mu in millionths; UHSDR had 100 */
#define PMR171_LMS_GAIN_MAX     1000u

extern uint8_t pmr171_nr_type;
void AudioDriver_LeakyLmsNr_Init(void);
void AudioDriver_LeakyLmsNr(float32_t *in_buff, float32_t *out_buff, int buff_size, _Bool notch);
#endif

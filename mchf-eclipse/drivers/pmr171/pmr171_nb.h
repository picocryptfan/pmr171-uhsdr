/* pmr171_nb.h: the receive noise blanker (UHSDR's LPC blanker) with its
 * pulse count and time constant.  GPLv3. */
#ifndef PMR171_NB_H
#define PMR171_NB_H
#include <stdint.h>
#include "arm_math.h"

#ifndef NR_FFT_SIZE
#define NR_FFT_SIZE 128
#endif
#define PMR171_NB_TC_MAX      1000u    /* ms */
#define PMR171_NB_TC_DEFAULT  0u       /* ms; 0 = per frame, as UHSDR */

extern volatile uint32_t pmr171_nb_pulses; /* pulses found since start-up */
extern uint16_t pmr171_nb_tc_ms;
extern volatile uint32_t pmr171_nr_in_rate; /* rate of the audio fed to the NR frames: 12 or 24 kHz */
extern volatile uint32_t pmr171_nb_fs;      /* the frames' own rate: 6 kHz when the NR halves 12 kHz */

float32_t Pmr171Nb_Floor(float32_t sigma2, int Nsam, uint16_t tc_ms);
void Pmr171Nb_Run(float32_t* insamp, int Nsam, uint8_t setting, uint16_t tc_ms);
#endif

/*  PMR-171 SAI set-up (-DPMR171_BOARD): see pmr171_sai.c. */
#ifndef PMR171_SAI_H
#define PMR171_SAI_H

#include "sai.h"

void Pmr171Sai_Init(void);
void Pmr171Sai_MspInit(SAI_HandleTypeDef* hsai);
void Pmr171Sai_Set32Bits(void);

#endif

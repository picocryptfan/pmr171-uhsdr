/* PMR-171: the Koch sender on the radio. Lesson groups from firmware/cwtext played through the
 * sidetone only: it never asks for TX, in any state. Both images: nothing it needs is TX-only. */
#ifndef PMR171_KOCH_GLUE_H
#define PMR171_KOCH_GLUE_H
#include <stdint.h>
/* Koch Spacing adds a gap only from 5 wpm (the sender's least) up to Char Speed less 1: else OFF */
#define PMR171_KOCH_EFF_ON(e, w) ((e) >= 5u && (e) < (w))
/* EEPROM_PMR171_KOCH_LESSON 1-39 (1), EEPROM_PMR171_KOCH_WPM character speed 5-60 (20),
 * EEPROM_PMR171_KOCH_EFF Farnsworth spacing as an overall speed, 0 none (the default) */
extern uint8_t pmr171_koch_lesson, pmr171_koch_wpm, pmr171_koch_eff;
#define PMR171_KOCH_WPM_DEFAULT 20u
const char *Pmr171Koch_Start(void);   /* NULL, or why it can't (shown on the menu row) */
void Pmr171Koch_Stop(void);
int  Pmr171Koch_Running(void);
char Pmr171Koch_NewChar(uint8_t lesson);   /* the character a lesson adds (no stdbool.h in the menu) */
/* The main loop: queues the next group, and shows each group on the text line once it is sent. */
void Pmr171Koch_Poll(void);
/* The receive audio interrupt, once a block: steps the sender and adds the tone, with soft edges. */
void Pmr171Koch_Mix(float *left, float *right, uint32_t n);
/* CW practice's sidetone in receive (dead-settings): the paddles through firmware/cwprac's keyer. */
void Pmr171CwPrac_Mix(float *left, float *right, uint32_t n);
#endif

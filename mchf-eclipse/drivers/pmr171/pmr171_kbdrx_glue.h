/* SPDX-License-Identifier: GPL-3.0-or-later
 * The CW, RTTY and BPSK decoders' text to the link (TEXT, stream 4): the decoders run in the audio
 * interrupt and put each character in a small ring; the main loop drains it into batches. */
#ifndef PMR171_KBDRX_GLUE_H
#define PMR171_KBDRX_GLUE_H
#include <stdint.h>

/* TEXT sources (docs/protocol.md §4), the same values as TEXT_SEND's targets */
#define KBDRX_CW    1u
#define KBDRX_RTTY  2u
#define KBDRX_PSK   3u

#define KBDRX_RING   64u    /* characters the interrupt can put before the main loop drains them */
#define KBDRX_BATCH  32u    /* characters a TEXT carries at most */
#define KBDRX_MS     100u   /* a batch's first character waits at most this long */

struct oproto_msg;

/* The audio interrupt: one decoded character; a full ring drops it and counts. */
void Pmr171KbdRx_Char(uint8_t source, char c);
/* The main loop: 1 when *m holds a TEXT to push (the same one until Pmr171KbdRx_Sent), else 0. */
int Pmr171KbdRx_Poll(uint32_t now, struct oproto_msg *m);
/* The TEXT from the last poll went, or no session wanted it: the next batch starts. */
void Pmr171KbdRx_Sent(void);
/* Characters the full ring dropped since start. */
uint32_t Pmr171KbdRx_Dropped(void);

#endif

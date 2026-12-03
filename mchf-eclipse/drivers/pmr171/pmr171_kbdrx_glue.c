/* SPDX-License-Identifier: GPL-3.0-or-later
 * The CW, RTTY and BPSK decoders' text to the link (TEXT 0x50, stream 4, cap bit 4).
 * UHSDR's decoders run in the audio interrupt (AudioDriver_I2SCallback) and print each character
 * with UiDriver_TextMsgPutChar; beside that call they put it here, in a ring of KBDRX_RING (the
 * interrupt writes the head, the main loop the tail; a full ring drops and counts). The interrupt
 * side reads RAM only, nothing in .bank2_ro. The main loop (Pmr171Oproto_Poll) drains the ring into
 * one batch: a TEXT goes at a line end (flag bit 0, CR LF as one end), at KBDRX_BATCH characters, at
 * a change of source, or KBDRX_MS after the batch's first character. Control characters other than
 * CR and LF are dropped; a byte past ASCII goes as '?', so the text stays valid UTF-8. */
#include "pmr171_kbdrx_glue.h"
#include "oproto.h"
#include <stdbool.h>
#include <string.h>

#define KBDRX_MASK (KBDRX_RING - 1u)
#if (KBDRX_RING & KBDRX_MASK) || KBDRX_RING > 128u
#error "KBDRX_RING: a power of 2, at most 128 (8-bit indexes)"
#endif

static uint16_t k_ring[KBDRX_RING];          /* source << 8 | character */
static volatile uint8_t k_head;              /* the interrupt's */
static volatile uint8_t k_tail;              /* the main loop's */
static volatile uint32_t k_dropped;

static uint8_t b_text[KBDRX_BATCH];
static uint8_t b_len, b_source, b_flags;
static bool b_ready;                         /* closed, waiting for Pmr171KbdRx_Sent */
static bool b_eol;                           /* the last thing closed was a line end */
static uint32_t b_start;                     /* when the batch's first character was drained */

void Pmr171KbdRx_Char(uint8_t source, char c)
{
    const uint8_t h = k_head;
    if ((uint8_t)(h - k_tail) >= KBDRX_RING) {
        k_dropped++;
        return;
    }
    k_ring[h & KBDRX_MASK] = (uint16_t)((unsigned)source << 8 | (uint8_t)c);
    __atomic_signal_fence(__ATOMIC_RELEASE);  /* the entry before the head that shows it */
    k_head = (uint8_t)(h + 1u);
}

static void close_batch(uint8_t flags)
{
    b_flags = flags;
    b_ready = true;
    b_eol = (flags & 1u) != 0;
}

int Pmr171KbdRx_Poll(uint32_t now, struct oproto_msg *m)
{
    while (!b_ready && k_tail != k_head) {
        __atomic_signal_fence(__ATOMIC_ACQUIRE);
        const uint16_t e = k_ring[k_tail & KBDRX_MASK];
        const uint8_t src = (uint8_t)(e >> 8);
        uint8_t c = (uint8_t)e;
        if (b_len && src != b_source) {      /* another decoder: this batch ends, the character waits */
            close_batch(0);
            break;
        }
        k_tail = (uint8_t)(k_tail + 1u);
        if (src != b_source) b_eol = false;
        b_source = src;
        if (c == '\r' || c == '\n') {
            if (b_len || !b_eol) close_batch(1);   /* a line end; CR LF's second half is skipped */
            continue;
        }
        if (c < 0x20u || c == 0x7Fu) continue;
        if (c > 0x7Fu) c = '?';
        if (!b_len) b_start = now;
        b_text[b_len++] = c;
        b_eol = false;
        if (b_len >= KBDRX_BATCH) close_batch(0);
    }
    if (!b_ready && b_len && now - b_start >= KBDRX_MS)
        close_batch(0);
    if (!b_ready) return 0;
    memset(m, 0, sizeof *m);
    m->type = OP_TEXT;
    m->u.text.source = b_source;
    m->u.text.flags = b_flags;
    m->u.text.len = b_len;
    m->u.text.text = b_text;
    return 1;
}

void Pmr171KbdRx_Sent(void)
{
    b_ready = false;
    b_len = 0;
}

uint32_t Pmr171KbdRx_Dropped(void)
{
    return k_dropped;
}

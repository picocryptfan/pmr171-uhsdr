/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The serial update's writer program (docs/serial-update.md §1): runs from ITCM and DTCM, polls,
   owns the flash, the two links and the screen until it resets the radio. */
#ifndef FWPROG_HW_H
#define FWPROG_HW_H
#include <stddef.h>
#include <stdint.h>
#include "stm32h7xx.h"
#include "fw_handoff.h"

uint32_t fp_now_ms(void);
void fp_kick(void);              /* the IWDG */
void fp_service(void);           /* kick, drain the module's UART, poll USB's control and OUT: never the dispatch */
void fp_delay_ms(uint32_t ms);   /* serving all the while */

void fpu_init(const fw_handoff_t *h);   /* the app's USB device back, after a 200 ms disconnect */
void fpu_poll(void);
size_t fpu_read(uint8_t *dst, size_t cap);
int fpu_send(const uint8_t *p, size_t n);   /* 0, or -1 dropped (not configured, or the host not reading) */
int fpu_idle(void);                     /* the last IN transfer has left */
uint32_t fpu_resets(void);              /* bus resets so far: a new one is a lost link */

void fpl_init(void);
void fpl_line(int row, const char *s, uint16_t fg);   /* rows 0-6 of 32 px, 26 characters */
void fpl_bar(uint32_t num, uint32_t den);

#endif

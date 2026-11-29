/* SPDX-License-Identifier: GPL-3.0-or-later
 * PMR-171 open firmware: CAT on the RS-232 jack, UART7 on PF6 (RX) and PF7 (TX),
 * as the stock (docs/reports/uart-trace.md).  -DPMR171_BOARD with -DPMR171_CAT.
 * Receive: DMA1 stream 5 in circular mode into a ring in DMA memory, with the
 * idle-line event on; the main loop drains it.  Send: a queue the UART7
 * interrupt empties, so the main loop never waits on the line.  The pins, the
 * port and the stock baud come from firmware/cat/cat_ports, keyed by model.
 */
#ifndef PMR171_UART_GLUE_H
#define PMR171_UART_GLUE_H

#include <stdint.h>

/* EEPROM_PMR171_RS232, defined in ui_configuration.c: 0 off, 1 the model's stock
 * baud from the port table (9600 8N1; the default), 2-7 4800, 9600, 19200, 38400,
 * 57600 and 115200 baud. */
#define PMR171_RS232_OFF    0u
#define PMR171_RS232_STOCK  1u
#define PMR171_RS232_MAX    7u
extern uint8_t pmr171_rs232;

/* Main loop: applies the setting (starts, stops or changes the baud of UART7) and
 * copies up to max bytes received since the last call to buf; returns the count. */
uint32_t Pmr171Uart_Poll(uint8_t *buf, uint32_t max);

/* Main loop: queues len bytes for UART7.  Returns 0, sending nothing, when the
 * link is off or the queue has no room for all of them; never blocks. */
int Pmr171Uart_Send(const uint8_t *buf, uint32_t len);

#endif /* PMR171_UART_GLUE_H */

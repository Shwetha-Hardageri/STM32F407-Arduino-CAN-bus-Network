#ifndef LOGGER_H
#define LOGGER_H

#include "main.h"
#include "mcp2515_stm32.h"
#include <stdint.h>

/* Day 10: machine-readable CAN log on USART2 (PA2 = TX, no CubeMX needed, registers are set up here)
 * and end-to-end latency measurement.
 *
 * Stream format (one line per event, plain ASCII, newline terminated):
 *   F,<t_ms>,<R|T>,<id hex>,<dlc>,<data hex>     a frame the STM32 received (R) or queued for sending (T)
 *   L,<seq>,<dec_us>,<led_us>                    latency of one step: edge -> frame decoded, edge -> LED written
 *   L,<seq>,timeout,timeout                      the step produced no visible change within 600 ms
 *   #DROP,<n>                                    the log buffer overflowed, n bytes lost
 *
 * Wiring: STM32 PA2 -> USB-UART adapter RX (3.3 V logic), GND -> adapter GND.
 */
#define LOG_BAUD     115200
#define LOG_TO_ITM   1          /* 1 = also send every log byte to SWV/ITM (for capturing without an adapter) */

void log_init(void);
void log_task(void);                                  /* call every main-loop pass: drains the buffer to the UART */
void log_printf(const char *fmt, ...);
void log_frame(char dir, const CanFrame *f);

/* latency measurement: stimulus = rising edge on PD0 (Uno D3), sent by the Uno at the moment it steps the throttle */
void lat_irq_stamp(void);                             /* from the MCP2515 INT interrupt */
void lat_on_edge(void);                               /* from the PD0 interrupt (arb_test.c) */
void lat_on_throttle(uint8_t thr);                    /* after a valid 0x100 frame was accepted */
void lat_on_led(uint8_t on);                          /* after the blue LED (throttle > 50 %) was written */
void lat_task(void);

#endif

#ifndef ARB_TEST_H
#define ARB_TEST_H

#include "main.h"
#include <stdint.h>

/* Day 7b: arbitration test, STM32 side (responder).
 *
 * Wire:   Uno D3 --[1k]--+--> STM32 PD0
 *                        |
 *                       [2k]  (two 1k in series)
 *                        |
 *                       GND
 *
 * Keys (STM32 keypad):
 *   '6' = arbitration mode ON/OFF. ON: no 0x300 is sent, nothing else touches SPI; the bus is silent
 *         until the Uno starts a collision. OFF: normal dashboard operation.
 *   '7' = toggle the STM32 test ID:  0x250 (loses against the Uno's 0x150)  <->  0x050 (wins)
 *
 * Integration in dashboard.c: see the comments in README_7b.txt.
 */
void    arb_init(void);              /* PD0 interrupt, SPI speed x8, cycle counter. Call at the end of dashboard_init() */
uint8_t arb_key(int k);              /* call first in handle_key(); returns 1 if the key was used here */
uint8_t arb_active(void);            /* 1 while arbitration mode is on */
void    arb_task(void);              /* prints the result of each run (call from the main loop) */

#endif

#ifndef DAY9_H
#define DAY9_H

#include "main.h"
#include "mcp2515_stm32.h"
#include <stdint.h>

/* Day 9: diagnostics (simplified UDS over CAN) and data integrity (rolling counter + CRC-8).
 *
 * Throttle frame 0x100, DLC 3:   B0 = throttle 0..255,  B1 = rolling counter 0..255,  B2 = CRC-8 over B0..B1
 *   CRC-8 SAE-J1850: poly 0x1D, init 0xFF, xor-out 0xFF (check value of "123456789" is 0x4B)
 *
 * Diagnostic request  0x7DF (STM32 -> Uno):  [03] [22] [DID hi] [DID lo]          ReadDataByIdentifier
 * Positive response   0x7E8 (Uno -> STM32):  [len] [62] [DID hi] [DID lo] [data...]
 * Negative response   0x7E8:                 [03] [7F] [22] [NRC]   (0x11 service, 0x13 length, 0x31 DID unknown)
 * DIDs:  0x0100 temperature (2 B, 0.1 C)   0x0101 throttle (1 B)   0x0102 uptime in s (4 B)
 *
 * Keypad (columns A-D are not used):
 *          * = send the next diagnostic request:  temperature -> throttle -> uptime -> unknown DID (NRC 0x31) -> ...
 *          # = print the Day 9 counters
 */
uint8_t day9_throttle_rx(const CanFrame *f);   /* validates a 0x100 frame; 1 = accepted (throttle/thrAlive updated) */
void    day9_on_response(const CanFrame *f);   /* call for every received 0x7E8 frame */
uint8_t day9_key(int k);                       /* returns 1 if the key was used here */
void    day9_task(void);                       /* response time-out, call every main-loop pass */

#endif

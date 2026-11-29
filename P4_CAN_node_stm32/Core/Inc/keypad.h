#ifndef KEYPAD_H
#define KEYPAD_H

#include "main.h"
#include <stdint.h>

/* Default wiring (all free header pins on the DISC1), 4x4 keypad:
 *   rows    PE7  PE8  PE9  PE10   (open-drain outputs, driven low one at a time)
 *   columns PE11 PE12 PE13 PE14   (inputs with pull-up)
 * Membrane keypad pins left to right are usually R1 R2 R3 R4 C1 C2 C3 C4. */
#define KP_ROWS            4
#define KP_COLS            4
#define KP_SCAN_MS         10   /* one matrix scan every 10 ms */
#define KP_DEBOUNCE_SCANS  3    /* a key state must be stable for this many extra scans (~30 ms) */
#define KP_SETTLE_LOOPS    300  /* settle delay after driving a row low */

void     keypad_init(void);
void     keypad_task(void);      /* call as often as you like; it scans every KP_SCAN_MS */
int      keypad_get(void);       /* next key PRESS as ASCII, or -1 if none waiting */
uint16_t keypad_held(void);      /* debounced bitmask of keys currently held (bit = row*KP_COLS+col) */

#endif

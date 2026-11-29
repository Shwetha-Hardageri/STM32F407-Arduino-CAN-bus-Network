#ifndef CAN_DIAG_H
#define CAN_DIAG_H

#include "main.h"
#include <stdint.h>

/* Day 8: error flags, TEC/REC, sensor-node timeout, bus-off recovery (STM32 / MCP2515).
 *
 * Keys:  '8' = dump the decoded error flags and counters      '9' = force a hard controller re-init
 */
typedef enum { BUS_ACTIVE = 0, BUS_PASSIVE = 1, BUS_OFF = 2 } BusState;

#define DIAG_POLL_MS        50      /* how often the error registers are read                       */
#define DIAG_STALE_TX_MS    200     /* a command frame still unsent after this long is aborted      */
#define DIAG_BUSOFF_HARD_MS 1000    /* bus-off that does not clear by itself in this time -> re-init */

extern volatile uint32_t diag_busoff_count, diag_recover_count, diag_hard_count,
                         diag_stale_aborts, diag_node_losses;

void        diag_poll(uint8_t thrOk, uint8_t tempOk);  /* call every main-loop pass (after thrOk/tempOk are known) */
uint8_t     diag_tx_allowed(void);                      /* 0 while bus-off: do not queue frames */
uint8_t     diag_node_missing(void);                    /* 1 = sensor node missing (0x100 or 0x200 overdue) */
BusState    diag_state(void);
const char *diag_state_str(void);
uint8_t     diag_eflg(void);
void        diag_key(int k);                            /* '8' and '9' */

#endif

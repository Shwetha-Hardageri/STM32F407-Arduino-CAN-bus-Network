#ifndef DASHBOARD_H
#define DASHBOARD_H

#include "main.h"
#include <stdint.h>
#include "can_messages.h"

/* 1 = print on USART2 (PA2) AND on SWV/ITM. Needs USART2 enabled in CubeMX.
 * 0 = print on SWV/ITM only (no USART2 needed). */
#define DASH_USE_UART        0

/* CAN bit rate for this node. Both nodes MUST use the same value (50 or 125). */
#define DASH_BITRATE_KBPS    CAN_BITRATE_KBPS

/* 1 = STM32 sends the 0x300 command frames. 0 = receive only (same as Day 5): use this to test the bus. */
#define DASH_SEND_CMD        1

/* 1 = this node accepts only the IDs it needs (0x100, 0x200). 0 = accept everything. */
#define DASH_FILTERS         1
/* 1 = send 0x300 immediately on a key press (can overlap other nodes). 0 = only in the fixed 100 ms slot. */
#define DASH_CMD_IMMEDIATE   0

/* 0 = pure interrupt-driven receive (the Day 5 goal).
 * 1 = TEMPORARY test aid: ALSO poll the chip every 10 ms, so you can check decode/LEDs/keypad
 *     while the INT path is being fixed. irq= in the status line still shows whether INT works. */
#define DASH_POLL_FALLBACK   0

#define TEMP_WARN_ON_T10     270    /* orange LED on at >= 27.0 C */
#define TEMP_WARN_OFF_T10    260    /* ...and off again at <= 26.0 C */
/* Timing comes from can_messages.h */
#define CMD_PERIOD_MS        MSG_CMD_CYCLE_MS
#define THR_TIMEOUT_MS       MSG_THROTTLE_TIMEOUT_MS
#define TEMP_TIMEOUT_MS      MSG_TEMP_TIMEOUT_MS

/* Fallback pin names if CubeMX used different labels */
#ifndef MCP_INT_Pin
#define MCP_INT_Pin        GPIO_PIN_1
#define MCP_INT_GPIO_Port  GPIOB
#endif

#ifndef LD4_Pin
#define LD4_Pin GPIO_PIN_12
#define LD3_Pin GPIO_PIN_13
#define LD5_Pin GPIO_PIN_14
#define LD6_Pin GPIO_PIN_15
#define LD4_GPIO_Port GPIOD
#define LD3_GPIO_Port GPIOD
#define LD5_GPIO_Port GPIOD
#define LD6_GPIO_Port GPIOD
#endif

/* Live Expressions */
extern volatile uint8_t  stat, ok, throttle, thrAlive, tec, rec, eflg;
extern volatile uint16_t temp10;
extern volatile uint32_t rxCount, irqCount, thrMissed, thrResync, txCount, txBusy, rxOther, noiseTx;
extern volatile uint8_t  fanCmd, lampCmd;

void dashboard_init(void);
void dashboard_task(void);

#endif

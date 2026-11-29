#ifndef MCP2515_STM32_H
#define MCP2515_STM32_H

#include "main.h"   /* pulls in HAL, MCP_CS_Pin, MCP_CS_GPIO_Port */
#include <stdint.h>

extern SPI_HandleTypeDef hspi1;

/* Registers */
#define MCP_CANSTAT   0x0E
#define MCP_CANCTRL   0x0F
#define MCP_CNF3      0x28
#define MCP_CNF2      0x29
#define MCP_CNF1      0x2A
#define MCP_CANINTE   0x2B
#define MCP_CANINTF   0x2C
#define MCP_EFLG      0x2D
#define MCP_TXB0CTRL  0x30
#define MCP_TXB0SIDH  0x31
#define MCP_RXB0CTRL  0x60
#define MCP_RXB1CTRL  0x70

/* Modes (value of REQOP bits in CANCTRL) */
#define MCP_MODE_NORMAL    0x00
#define MCP_MODE_LOOPBACK  0x40
#define MCP_MODE_CONFIG    0x80

typedef struct {
    uint16_t id;        /* 11-bit standard ID */
    uint8_t  dlc;
    uint8_t  data[8];
} CanFrame;

void    mcp_reset(void);
uint8_t mcp_read_reg(uint8_t addr);
void    mcp_write_reg(uint8_t addr, uint8_t val);
void    mcp_bit_modify(uint8_t addr, uint8_t mask, uint8_t val);

/* Bit timing for an 8 MHz crystal */
void    mcp_set_bitrate_8MHz_500k(void);
void    mcp_set_bitrate_8MHz_125k(void);
void    mcp_set_bitrate_8MHz_50k(void);

uint8_t mcp_set_mode(uint8_t mode);       /* returns 1 if mode was accepted */
uint8_t mcp_send(const CanFrame *f);      /* uses TXB0; 1 = queued, 0 = TXB0 still busy (previous frame not sent) */
uint8_t mcp_receive(CanFrame *f);         /* RXB0 only (old API) */

/* New for Day 5 */
void    mcp_init_rx_all(void);            /* call in CONFIG mode: accept all IDs, RXB0 rolls over into RXB1 */
void    mcp_rx_interrupt_enable(void);    /* INT pin goes low when a frame is received */
uint8_t mcp_receive_any(CanFrame *f);     /* reads whichever buffer holds a frame; 1 = got one */

/* New for Day 7: acceptance filters (call in CONFIG mode, i.e. after mcp_reset and before mcp_set_mode).
 * RXB0 uses mask 0 and filters 0-1, RXB1 uses mask 1 and filters 2-5.
 * A frame is accepted when (frame ID XOR filter) AND mask == 0. Unused filters should repeat a wanted ID. */
void    mcp_set_mask_std(uint8_t idx, uint16_t mask);     /* idx 0..1 */
void    mcp_set_filter_std(uint8_t idx, uint16_t id);     /* idx 0..5 */
void    mcp_init_rx_filtered(void);                       /* turn filtering ON (RXM=00), keep RXB0->RXB1 rollover */

#endif

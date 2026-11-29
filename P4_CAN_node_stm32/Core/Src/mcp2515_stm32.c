#include "mcp2515_stm32.h"

#define CMD_RESET    0xC0
#define CMD_READ     0x03
#define CMD_WRITE    0x02
#define CMD_BITMOD   0x05
#define CMD_RTS_TX0  0x81
#define CMD_READ_RX0 0x90   /* read RXB0 starting at SIDH, clears RX0IF */
#define CMD_READ_RX1 0x94   /* read RXB1 starting at SIDH, clears RX1IF */

static inline void cs_low(void)  { HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(MCP_CS_GPIO_Port, MCP_CS_Pin, GPIO_PIN_SET); }

void mcp_reset(void)
{
    uint8_t c = CMD_RESET;
    cs_low();
    HAL_SPI_Transmit(&hspi1, &c, 1, 10);
    cs_high();
    HAL_Delay(10);   /* oscillator start-up after reset */
}

uint8_t mcp_read_reg(uint8_t addr)
{
    uint8_t tx[2] = { CMD_READ, addr };
    uint8_t v = 0;
    cs_low();
    HAL_SPI_Transmit(&hspi1, tx, 2, 10);
    HAL_SPI_Receive(&hspi1, &v, 1, 10);
    cs_high();
    return v;
}

void mcp_write_reg(uint8_t addr, uint8_t val)
{
    uint8_t tx[3] = { CMD_WRITE, addr, val };
    cs_low();
    HAL_SPI_Transmit(&hspi1, tx, 3, 10);
    cs_high();
}

void mcp_bit_modify(uint8_t addr, uint8_t mask, uint8_t val)
{
    uint8_t tx[4] = { CMD_BITMOD, addr, mask, val };
    cs_low();
    HAL_SPI_Transmit(&hspi1, tx, 4, 10);
    cs_high();
}

/* Values taken from the autowp-mcp2515 library (same as the Uno). */
void mcp_set_bitrate_8MHz_500k(void)
{
    mcp_write_reg(MCP_CNF1, 0x00);
    mcp_write_reg(MCP_CNF2, 0x90);
    mcp_write_reg(MCP_CNF3, 0x82);
}

void mcp_set_bitrate_8MHz_125k(void)
{
    mcp_write_reg(MCP_CNF1, 0x01);
    mcp_write_reg(MCP_CNF2, 0xB1);
    mcp_write_reg(MCP_CNF3, 0x85);
}

void mcp_set_bitrate_8MHz_50k(void)
{
    mcp_write_reg(MCP_CNF1, 0x03);
    mcp_write_reg(MCP_CNF2, 0xB4);
    mcp_write_reg(MCP_CNF3, 0x86);
}

uint8_t mcp_set_mode(uint8_t mode)
{
    mcp_bit_modify(MCP_CANCTRL, 0xE0, mode);
    HAL_Delay(5);
    return ((mcp_read_reg(MCP_CANSTAT) & 0xE0) == mode);
}

uint8_t mcp_send(const CanFrame *f)
{
    if (mcp_read_reg(MCP_TXB0CTRL) & 0x08) return 0;   /* TXREQ still set: do not overwrite */

    uint8_t buf[2 + 5 + 8];
    uint8_t n = 0;
    buf[n++] = CMD_WRITE;
    buf[n++] = MCP_TXB0SIDH;
    buf[n++] = (uint8_t)(f->id >> 3);           /* SIDH */
    buf[n++] = (uint8_t)((f->id & 0x07) << 5);  /* SIDL (standard frame) */
    buf[n++] = 0;                               /* EID8 */
    buf[n++] = 0;                               /* EID0 */
    buf[n++] = f->dlc & 0x0F;                   /* DLC */
    for (uint8_t i = 0; i < f->dlc && i < 8; i++) buf[n++] = f->data[i];

    cs_low();
    HAL_SPI_Transmit(&hspi1, buf, n, 10);
    cs_high();

    uint8_t rts = CMD_RTS_TX0;
    cs_low();
    HAL_SPI_Transmit(&hspi1, &rts, 1, 10);
    cs_high();
    return 1;
}

static void read_rx(uint8_t cmd, CanFrame *f)
{
    uint8_t r[13];
    cs_low();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, 10);
    HAL_SPI_Receive(&hspi1, r, 13, 10);   /* SIDH SIDL EID8 EID0 DLC D0..D7 */
    cs_high();                            /* raising CS clears the RXnIF flag */

    f->id  = ((uint16_t)r[0] << 3) | (r[1] >> 5);
    f->dlc = r[4] & 0x0F;
    if (f->dlc > 8) f->dlc = 8;
    for (uint8_t i = 0; i < f->dlc; i++) f->data[i] = r[5 + i];
}

uint8_t mcp_receive(CanFrame *f)
{
    if (!(mcp_read_reg(MCP_CANINTF) & 0x01)) return 0;   /* RX0IF not set */
    read_rx(CMD_READ_RX0, f);
    return 1;
}

void mcp_init_rx_all(void)
{
    mcp_write_reg(MCP_RXB0CTRL, 0x64);   /* RXM=11 (no filters), BUKT=1 (roll over to RXB1) */
    mcp_write_reg(MCP_RXB1CTRL, 0x60);   /* RXM=11 (no filters) */
}

void mcp_rx_interrupt_enable(void)
{
    mcp_write_reg(MCP_CANINTE, 0x03);    /* RX0IE | RX1IE */
}

uint8_t mcp_receive_any(CanFrame *f)
{
    uint8_t flags = mcp_read_reg(MCP_CANINTF);
    if (flags & 0x01)      read_rx(CMD_READ_RX0, f);
    else if (flags & 0x02) read_rx(CMD_READ_RX1, f);
    else return 0;
    return 1;
}

/* ---- acceptance masks and filters (standard 11-bit IDs) ---- */
static const uint8_t MASK_ADDR[2]   = { 0x20, 0x24 };                         /* RXM0, RXM1 */
static const uint8_t FILTER_ADDR[6] = { 0x00, 0x04, 0x08, 0x10, 0x14, 0x18 }; /* RXF0..RXF5 */

static void write_id4(uint8_t addr, uint16_t id)
{
    uint8_t tx[6];
    tx[0] = CMD_WRITE;
    tx[1] = addr;
    tx[2] = (uint8_t)(id >> 3);            /* SIDH */
    tx[3] = (uint8_t)((id & 0x07) << 5);   /* SIDL, EXIDE = 0: standard frames */
    tx[4] = 0;                             /* EID8: 0 = don't care in a mask */
    tx[5] = 0;                             /* EID0 */
    cs_low();
    HAL_SPI_Transmit(&hspi1, tx, sizeof(tx), 10);
    cs_high();
}

void mcp_set_mask_std(uint8_t idx, uint16_t mask)
{
    if (idx < 2) write_id4(MASK_ADDR[idx], mask);
}

void mcp_set_filter_std(uint8_t idx, uint16_t id)
{
    if (idx < 6) write_id4(FILTER_ADDR[idx], id);
}

void mcp_init_rx_filtered(void)
{
    mcp_write_reg(MCP_RXB0CTRL, 0x04);   /* RXM=00 (use filters), BUKT=1 */
    mcp_write_reg(MCP_RXB1CTRL, 0x00);   /* RXM=00 (use filters) */
}

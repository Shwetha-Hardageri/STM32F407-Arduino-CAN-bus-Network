
#include "dashboard.h"
#include "mcp2515_stm32.h"
#include "keypad.h"
#include "arb_test.h"      /* Day 7b */
#include "can_diag.h"      /* Day 8 */
#include "day9.h"
#include "logger.h"
#include "can_messages.h"
#include <stdio.h>

#if DASH_USE_UART
extern UART_HandleTypeDef huart2;
#endif

volatile uint8_t  stat, ok, throttle, thrAlive, tec, rec, eflg;
volatile uint16_t temp10;
volatile uint32_t rxCount, irqCount, thrMissed, thrResync, txCount, txBusy, rxOther, noiseTx;
volatile uint8_t  fanCmd, lampCmd;

static volatile uint8_t canIrq;
static uint32_t lastThrTick, lastTempTick, lastPrint, lastLed;
static uint8_t thrSeen, tempSeen, tempWarn;
static uint8_t cmdAlive, cmdDirty, noisePending;
static uint32_t lastCmdTx;

/* printf goes to SWV/ITM and (optionally) USART2 */
int __io_putchar(int ch)
{
    ITM_SendChar((uint32_t)ch);

#if DASH_USE_UART
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart2, &c, 1, 10);
#endif

    return ch;
}

/* EXTI interrupt from MCP2515 INT pin */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == MCP_INT_Pin) {
        irqCount++;
        lat_irq_stamp();
        canIrq = 1;
    }
}

static void can_service(void)
{
    CanFrame f;

    for (uint8_t guard = 0; guard < 16; guard++) {
        if (!mcp_receive_any(&f)) break;

        rxCount++;
        logger_rx_hook(&f);

        uint32_t now = HAL_GetTick();

        if (f.id == MSG_THROTTLE_ID) {
            if (day9_throttle_rx(&f)) {
                lastThrTick = now;
                thrSeen = 1;
                lat_on_throttle(throttle);
            }
        }
        else if (f.id == MSG_TEMP_ID && f.dlc >= MSG_TEMP_DLC) {
            temp10 = msg_temp_unpack(f.data);
            lastTempTick = now;
            tempSeen = 1;
        }
        else if (f.id == MSG_DIAG_RSP_ID) {
            day9_on_response(&f);
        }
        else {
            rxOther++;
        }
    }
}

/* 0x300 command, STM32 -> Uno */
#if DASH_SEND_CMD
static void send_cmd(void)
{
    CanFrame f;

    f.id  = MSG_CMD_ID;
    f.dlc = MSG_CMD_DLC;
    msg_cmd_pack(f.data, fanCmd, lampCmd, cmdAlive++);

    if (mcp_send(&f)) {
        txCount++;
        logger_tx_hook(&f);
    } else {
        txBusy++;
    }
}
#endif

static void handle_key(int k)
{
    if (arb_key(k)) return;
    if (day9_key(k)) return;

    switch (k) {
    case '1':
        fanCmd = 1;
        break;

    case '2':
        fanCmd = 0;
        break;

    case '3':
        lampCmd = 1;
        break;

    case '4':
        lampCmd = 0;
        break;

    case '0':
        fanCmd = 0;
        lampCmd = 0;
        break;

    case '5':
        noisePending = 1;
        printf("KEY 5 -> test frame 0x555 will be sent\r\n");
        return;

    case '8':
    case '9':
        diag_key(k);
        return;

    default:
        printf("KEY %c (no function)\r\n", k);
        return;
    }

    cmdDirty = 1;
    printf("KEY %c -> FAN %s, LAMP %s\r\n",
           k, fanCmd ? "ON" : "OFF", lampCmd ? "ON" : "OFF");
}

static void update_leds(uint8_t thrOk, uint8_t tempOk)
{
    if (tempOk) {
        if (temp10 >= TEMP_WARN_ON_T10) {
            tempWarn = 1;
        }
        else if (temp10 <= TEMP_WARN_OFF_T10) {
            tempWarn = 0;
        }
    } else {
        tempWarn = 0;
    }

    uint8_t commsOk = thrOk && tempOk;

    HAL_GPIO_WritePin(LD4_GPIO_Port, LD4_Pin,
                      commsOk ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin,
                      tempWarn ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(LD5_GPIO_Port, LD5_Pin,
                      (HAL_GetTick() > 1000 && !commsOk)
                      ? GPIO_PIN_SET : GPIO_PIN_RESET);

    uint8_t blueOn = (thrOk && throttle > 127) ? 1u : 0u;

    HAL_GPIO_WritePin(LD6_GPIO_Port, LD6_Pin,
                      blueOn ? GPIO_PIN_SET : GPIO_PIN_RESET);

    lat_on_led(blueOn);
}

static void print_status(uint8_t thrOk, uint8_t tempOk)
{
    printf("[%lu] ", (unsigned long)HAL_GetTick());

    tec  = mcp_read_reg(0x1C);
    rec  = mcp_read_reg(0x1D);
    eflg = mcp_read_reg(MCP_EFLG);

    if (eflg & 0xC0) {
        mcp_bit_modify(MCP_EFLG, 0xC0, 0);
    }

    if (thrOk) {
        unsigned p10 = (unsigned)((uint32_t)throttle * 1000u / 255u);
        printf("THR %u.%u%%  ", p10 / 10, p10 % 10);
    } else {
        printf("THR ---  ");
    }

    if (tempOk) {
        printf("TEMP %u.%u C%s  ",
               (unsigned)(temp10 / 10),
               (unsigned)(temp10 % 10),
               tempWarn ? " WARN" : "");
    } else {
        printf("TEMP ---  ");
    }

    unsigned pin = (HAL_GPIO_ReadPin(MCP_INT_GPIO_Port, MCP_INT_Pin)
                    == GPIO_PIN_SET) ? 1u : 0u;

    unsigned intf = mcp_read_reg(MCP_CANINTF);

    if (intf & 0xA0) {
        mcp_bit_modify(MCP_CANINTF, 0xA0, 0);
    }

    unsigned txc = mcp_read_reg(MCP_TXB0CTRL);

    printf("| %s EFLG=0x%02X node=%s ",
           diag_state_str(), diag_eflg(),
           diag_node_missing() ? "MISSING" : "ok");

    printf("| FAN %s LAMP %s | rx=%lu other=%lu irq=%lu pin=%u canintf=0x%02X miss=%lu tx=%lu ntx=%lu busy=%lu txc=0x%02X TEC=%u REC=%u\r\n",
           fanCmd ? "ON" : "OFF",
           lampCmd ? "ON" : "OFF",
           (unsigned long)rxCount,
           (unsigned long)rxOther,
           (unsigned long)irqCount,
           pin,
           intf,
           (unsigned long)thrMissed,
           (unsigned long)txCount,
           (unsigned long)noiseTx,
           (unsigned long)txBusy,
           txc,
           (unsigned)tec,
           (unsigned)rec);
}

/* CAN controller setup */
void dashboard_can_setup(void)
{
    mcp_reset();

#if DASH_BITRATE_KBPS == 50
    mcp_set_bitrate_8MHz_50k();
#else
    mcp_set_bitrate_8MHz_125k();
#endif

#if DASH_FILTERS
    mcp_set_mask_std(0, 0x7FF);
    mcp_set_mask_std(1, 0x7FF);

    mcp_set_filter_std(0, MSG_THROTTLE_ID);
    mcp_set_filter_std(1, MSG_TEMP_ID);
    mcp_set_filter_std(2, MSG_DIAG_RSP_ID);

    for (uint8_t i = 3; i < 6; i++) {
        mcp_set_filter_std(i, MSG_THROTTLE_ID);
    }

    mcp_init_rx_filtered();
#else
    mcp_init_rx_all();
#endif

    ok   = mcp_set_mode(MCP_MODE_NORMAL);
    stat = mcp_read_reg(MCP_CANSTAT);
    mcp_rx_interrupt_enable();
}

void dashboard_init(void)
{
    keypad_init();
    dashboard_can_setup();

    printf("\r\n=== DASHBOARD NODE %ukbps  mode_ok=%u ===\r\n",
           (unsigned)DASH_BITRATE_KBPS, (unsigned)ok);

    can_service();
    arb_init();
}

void dashboard_task(void)
{
    uint32_t now = HAL_GetTick();

    if (arb_active()) {
        keypad_task();

        int ak;
        while ((ak = keypad_get()) >= 0) {
            handle_key(ak);
        }

        arb_task();
        return;
    }

    if (canIrq) {
        canIrq = 0;
        can_service();
    }

#if DASH_POLL_FALLBACK
    static uint32_t lastPoll;

    if ((now - lastPoll) >= 10) {
        lastPoll = now;
        can_service();
    }
#endif

    keypad_task();

    int k;
    while ((k = keypad_get()) >= 0) {
        handle_key(k);
    }

    uint8_t thrOk  = thrSeen  && ((now - lastThrTick) < THR_TIMEOUT_MS);
    uint8_t tempOk = tempSeen && ((now - lastTempTick) < TEMP_TIMEOUT_MS);

    diag_poll(thrOk, tempOk);
    day9_task();
    lat_task();

#if DASH_SEND_CMD
    if (diag_tx_allowed() &&
        (((now - lastCmdTx) >= CMD_PERIOD_MS) ||
         (DASH_CMD_IMMEDIATE && cmdDirty))) {

        cmdDirty = 0;
        lastCmdTx = now;
        send_cmd();
    }

    if (diag_tx_allowed() && noisePending &&
        (now - lastCmdTx) >= 85) {

        CanFrame n;

        n.id = MSG_TEST_ID;
        n.dlc = MSG_TEST_DLC;
        n.data[0] = 0xA5;

        if (mcp_send(&n)) {
            noiseTx++;
            logger_tx_hook(&n);
        } else {
            txBusy++;
        }

        noisePending = 0;
    }

#else
    cmdDirty = 0;
    noisePending = 0;
    (void)lastCmdTx;
#endif

    if ((now - lastLed) >= 20) {
        lastLed = now;
        update_leds(thrOk, tempOk);
    }

    if ((now - lastPrint) >= 500) {
        lastPrint = now;
        print_status(thrOk, tempOk);
    }
}

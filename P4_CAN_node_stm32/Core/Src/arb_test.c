#include "arb_test.h"
#include "mcp2515_stm32.h"
#include "logger.h"      /* Day 10 */
#include "can_messages.h"
#include <stdio.h>

#define TRIG_PORT      GPIOD
#define TRIG_PIN       GPIO_PIN_0          /* EXTI line 0 */

#define ID_LOSES    MSG_ARB_STM_LOSE_ID
#define ID_WINS     MSG_ARB_STM_WIN_ID

static volatile uint8_t  arbMode;
static volatile uint16_t testId = ID_LOSES;
static volatile uint8_t  pending, queuedOk;
static volatile uint32_t runs, pendTick, latencyCyc, busyCount;

/* ---------- PD0 rising edge: the Uno has just put its ~1 ms blocker frame on the bus ----------
 * We queue our frame right now, inside the interrupt, so that when the bus goes idle both nodes
 * are waiting and start in the same bit time. In arbitration mode the main loop does no SPI,
 * so the SPI access here cannot collide with anything. */
static void on_trigger(void)
{
	if (!arbMode) {
	    lat_on_edge();
	    return;
	}
    uint32_t t0 = DWT->CYCCNT;

    CanFrame f;
    f.id = testId; f.dlc = 2; f.data[0] = 0xBB; f.data[1] = 0x66;
    queuedOk = mcp_send(&f);                 /* TXB0 */
    if (!queuedOk) busyCount++;

    latencyCyc = DWT->CYCCNT - t0;           /* time needed to load the frame into the MCP2515 */
    pendTick   = HAL_GetTick();
    pending    = 1;
    runs++;
}

void EXTI0_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(TRIG_PIN) != RESET) {
        __HAL_GPIO_EXTI_CLEAR_IT(TRIG_PIN);
        on_trigger();
    }
}

void arb_init(void)
{
    /* 1) SPI1: 12.5 MHz / 128 = 98 kHz is far too slow for this test. /16 = 781 kHz (MCP2515 allows 10 MHz). */
    __HAL_SPI_DISABLE(&hspi1);
    MODIFY_REG(hspi1.Instance->CR1, SPI_CR1_BR, SPI_BAUDRATEPRESCALER_16);
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    __HAL_SPI_ENABLE(&hspi1);

    /* 2) cycle counter for the latency measurement */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* 3) PD0 as rising-edge interrupt input (the 2k to GND of the divider keeps it low) */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin  = TRIG_PIN;
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(TRIG_PORT, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);          /* priority group 0 in this project: only 0 is valid */
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

uint8_t arb_active(void) { return arbMode; }

uint8_t arb_key(int k)
{
    if (k == '6') {
        arbMode = !arbMode;
        pending = 0;
        runs = 0; busyCount = 0;
        if (arbMode) {
            printf("KEY 6 -> ARBITRATION MODE ON  (STM32 test ID 0x%03X, bus silent). Now press 'r' in the Uno monitor.\r\n", testId);
        } else {
            printf("KEY 6 -> arbitration mode OFF, normal operation resumes\r\n");
        }
        return 1;
    }
    if (k == '7') {
        testId = (testId == ID_LOSES) ? ID_WINS : ID_LOSES;
        printf("KEY 7 -> STM32 test ID = 0x%03X (%s against the Uno's 0x150)\r\n",
               testId, (testId < 0x150) ? "should WIN" : "should LOSE");
        return 1;
    }
    return 0;
}

void arb_task(void)
{
    if (pending && (HAL_GetTick() - pendTick) >= 40) {    /* the frame has long finished by now */
        pending = 0;
        uint8_t c   = mcp_read_reg(MCP_TXB0CTRL);          /* bit5 MLOA, bit4 TXERR, bit3 TXREQ */
        uint8_t tec = mcp_read_reg(0x1C);
        uint8_t rec = mcp_read_reg(0x1D);
        printf("ARB #%lu: ID 0x%03X queued=%u in %lu us | MLOA=%u TXERR=%u TXREQ=%u | TEC=%u REC=%u | busy=%lu\r\n",
               (unsigned long)runs, testId, queuedOk,
               (unsigned long)(latencyCyc / (SystemCoreClock / 1000000u)),
               (c >> 5) & 1u, (c >> 4) & 1u, (c >> 3) & 1u,
               tec, rec, (unsigned long)busyCount);
    }
}

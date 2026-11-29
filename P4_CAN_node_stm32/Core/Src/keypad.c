#include "keypad.h"

#define KP_PORT GPIOE

static const uint16_t rowPins[KP_ROWS] = { GPIO_PIN_7,  GPIO_PIN_8,  GPIO_PIN_9,  GPIO_PIN_10 };
static const uint16_t colPins[KP_COLS] = { GPIO_PIN_11, GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14 };

static const char keymap[KP_ROWS][KP_COLS] = {
    { '1', '2', '3', 'A' },
    { '4', '5', '6', 'B' },
    { '7', '8', '9', 'C' },
    { '*', '0', '#', 'D' }
};

#define QSIZE 16
static char    queue[QSIZE];
static uint8_t qHead, qTail;

static uint16_t stable, candidate;
static uint8_t  cnt;
static uint32_t lastScan;

static void push(char c)
{
    uint8_t next = (uint8_t)((qHead + 1) % QSIZE);
    if (next != qTail) { queue[qHead] = c; qHead = next; }   /* drop if full */
}

void keypad_init(void)
{
    __HAL_RCC_GPIOE_CLK_ENABLE();

    uint16_t rowMask = 0, colMask = 0;
    for (uint8_t r = 0; r < KP_ROWS; r++) rowMask |= rowPins[r];
    for (uint8_t c = 0; c < KP_COLS; c++) colMask |= colPins[c];

    GPIO_InitTypeDef g = {0};
    g.Pin   = rowMask;
    g.Mode  = GPIO_MODE_OUTPUT_OD;      /* open-drain: no short circuit if two keys are pressed */
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(KP_PORT, &g);
    HAL_GPIO_WritePin(KP_PORT, rowMask, GPIO_PIN_SET);   /* all rows released */

    g.Pin  = colMask;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KP_PORT, &g);
}

static uint16_t scan_raw(void)
{
    uint16_t m = 0;
    for (uint8_t r = 0; r < KP_ROWS; r++) {
        HAL_GPIO_WritePin(KP_PORT, rowPins[r], GPIO_PIN_RESET);          /* pull this row low */
        for (volatile uint32_t d = 0; d < KP_SETTLE_LOOPS; d++) { }      /* let columns settle */
        for (uint8_t c = 0; c < KP_COLS; c++) {
            if (HAL_GPIO_ReadPin(KP_PORT, colPins[c]) == GPIO_PIN_RESET)
                m |= (uint16_t)(1u << (r * KP_COLS + c));                /* low = key pressed */
        }
        HAL_GPIO_WritePin(KP_PORT, rowPins[r], GPIO_PIN_SET);            /* release row */
    }
    return m;
}

void keypad_task(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - lastScan) < KP_SCAN_MS) return;
    lastScan = now;

    uint16_t raw = scan_raw();
    if (raw != candidate) {            /* something changed (or contact bounce): restart the count */
        candidate = raw;
        cnt = 0;
        return;
    }
    if (cnt < KP_DEBOUNCE_SCANS) cnt++;
    if (cnt >= KP_DEBOUNCE_SCANS && candidate != stable) {
        uint16_t newly = candidate & (uint16_t)~stable;                  /* keys that just went down */
        for (uint8_t i = 0; i < KP_ROWS * KP_COLS; i++)
            if (newly & (1u << i)) push(keymap[i / KP_COLS][i % KP_COLS]);
        stable = candidate;
    }
}

int keypad_get(void)
{
    if (qTail == qHead) return -1;
    char c = queue[qTail];
    qTail = (uint8_t)((qTail + 1) % QSIZE);
    return (unsigned char)c;
}

uint16_t keypad_held(void) { return stable; }

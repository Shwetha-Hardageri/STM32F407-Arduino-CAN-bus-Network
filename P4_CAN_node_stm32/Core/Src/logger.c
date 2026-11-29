#include "logger.h"
#include "dashboard.h"          /* throttle */
#include <stdarg.h>
#include <stdio.h>

/* ---------------- ring buffer ---------------- */
#define RB_SIZE   2048          /* power of two */
#define RB_MASK   (RB_SIZE - 1)
#define BUDGET_US 1500          /* longest time log_task() may spend pushing bytes into the UART per call */

static uint8_t           rb[RB_SIZE];
static volatile uint16_t head, tail;
static uint32_t          dropped, dropReported;

static void rb_put(const char *s, uint16_t n)
{
    for (uint16_t i = 0; i < n; i++) {
        uint16_t nh = (uint16_t)((head + 1) & RB_MASK);
        if (nh == tail) { dropped++; continue; }
        rb[head] = (uint8_t)s[i];
        head = nh;
    }
}

void log_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_2;                 /* PA2 = USART2_TX */
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    USART2->CR1 = 0;
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + LOG_BAUD / 2) / LOG_BAUD;     /* 16x oversampling */
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;                       /* cycle counter for the latency timestamps */
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

void log_task(void)
{
    if (dropped != dropReported) {
        char b[24]; int n = snprintf(b, sizeof(b), "#DROP,%lu\n", (unsigned long)dropped);
        dropReported = dropped;
        rb_put(b, (uint16_t)n);
    }
    uint32_t t0 = DWT->CYCCNT, limit = (SystemCoreClock / 1000000u) * BUDGET_US;
    while (tail != head) {
        while (!(USART2->SR & USART_SR_TXE)) {
            if ((DWT->CYCCNT - t0) > limit) return;                       /* try again on the next pass */
        }
        uint8_t c = rb[tail];
        tail = (uint16_t)((tail + 1) & RB_MASK);
        USART2->DR = c;
#if LOG_TO_ITM
        ITM_SendChar(c);
#endif
        if ((DWT->CYCCNT - t0) > limit) return;
    }
}

void log_printf(const char *fmt, ...)
{
    char b[96];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n > (int)sizeof(b) - 1) n = (int)sizeof(b) - 1;
    if (n > 0) rb_put(b, (uint16_t)n);
}

/* ---------------- frame lines, formatted by hand (fast, no printf) ---------------- */
static char *put_u32(char *p, uint32_t v)
{
    char t[10]; int n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *p++ = t[--n];
    return p;
}
static char *put_hex(char *p, uint32_t v, int digits)
{
    static const char H[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) *p++ = H[(v >> (4 * i)) & 0xF];
    return p;
}

void log_frame(char dir, const CanFrame *f)
{
    char b[48], *p = b;
    *p++ = 'F'; *p++ = ',';
    p = put_u32(p, HAL_GetTick());      *p++ = ',';
    *p++ = dir;                         *p++ = ',';
    p = put_hex(p, f->id, 3);           *p++ = ',';
    *p++ = (char)('0' + (f->dlc & 0x0F)); *p++ = ',';
    for (uint8_t i = 0; i < f->dlc && i < 8; i++) p = put_hex(p, f->data[i], 2);
    *p++ = '\n';
    rb_put(b, (uint16_t)(p - b));
}

/* the CAN driver calls these (weak hooks in mcp2515_stm32.c) */
void logger_rx_hook(const CanFrame *f) { log_frame('R', f); }
void logger_tx_hook(const CanFrame *f) { log_frame('T', f); }

/* ---------------- latency: Uno steps the throttle and pulses D3 in the same instant ---------------- */
#define CYC_PER_US (SystemCoreClock / 1000000u)

static volatile uint32_t irqCyc, edgeCyc, edgeTick;
static volatile uint8_t  armed, preState, decoded, ledDone;
static uint32_t          decCyc, ledCyc, seq;
static uint8_t           expState;

void lat_irq_stamp(void) { irqCyc = DWT->CYCCNT; }

void lat_on_edge(void)                      /* interrupt context */
{
    edgeCyc  = DWT->CYCCNT;
    edgeTick = HAL_GetTick();
    preState = (throttle > 127) ? 1u : 0u;
    decoded = 0; ledDone = 0;
    seq++;
    armed = 1;
}

void lat_on_throttle(uint8_t thr)
{
    if (armed && !decoded && (((thr > 127) ? 1u : 0u) != preState)) {
        decCyc = irqCyc;                                       /* time of the INT edge that announced this frame */
        if ((int32_t)(decCyc - edgeCyc) < 0) decCyc = DWT->CYCCNT;   /* stale stamp: fall back to now */
        expState = (thr > 127) ? 1u : 0u;
        decoded  = 1;
    }
}

void lat_on_led(uint8_t on)
{
    if (armed && decoded && !ledDone && (on == expState)) {
        ledCyc  = DWT->CYCCNT;
        ledDone = 1;
    }
}

void lat_task(void)
{
    if (!armed) return;
    if (decoded && ledDone) {
        log_printf("L,%lu,%lu,%lu\n", (unsigned long)seq,
                   (unsigned long)((decCyc - edgeCyc) / CYC_PER_US),
                   (unsigned long)((ledCyc - edgeCyc) / CYC_PER_US));
        armed = 0;
    } else if ((HAL_GetTick() - edgeTick) > 600) {
        log_printf("L,%lu,timeout,timeout\n", (unsigned long)seq);
        armed = 0;
    }
}

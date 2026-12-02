#include "console.h"
#include "board.h"
#include "link.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TX_SIZE 2048u          /* power of two */
#define RX_SIZE 64u

static uint8_t  tx_buf[TX_SIZE];
static volatile uint32_t tx_head, tx_tail;   /* head: write, tail: read */
static volatile uint32_t tx_inflight;        /* bytes handed to the HAL */

static uint8_t  rx_byte;
static uint8_t  rx_buf[RX_SIZE];
static volatile uint32_t rx_head, rx_tail;

static void kick_tx(void)
{
    if (tx_inflight || tx_head == tx_tail)
        return;
    uint32_t start = tx_tail & (TX_SIZE - 1);
    uint32_t avail = tx_head - tx_tail;
    uint32_t len = TX_SIZE - start;              /* contiguous run */
    if (len > avail)
        len = avail;
    tx_inflight = len;
    if (HAL_UART_Transmit_IT(&hlpuart1, &tx_buf[start], (uint16_t)len) != HAL_OK)
        tx_inflight = 0;
}

void console_init(void)
{
    HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
}

void console_write(const char *s)
{
    size_t n = strlen(s);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (size_t i = 0; i < n; i++) {
        if (tx_head - tx_tail >= TX_SIZE)
            break;                                /* full: drop the rest */
        tx_buf[tx_head & (TX_SIZE - 1)] = (uint8_t)s[i];
        tx_head++;
    }
    kick_tx();
    __set_PRIMASK(primask);
}

void console_printf(const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    console_write(line);
}

int console_getc(void)
{
    if (rx_head == rx_tail)
        return -1;
    int c = rx_buf[rx_tail % RX_SIZE];
    rx_tail++;
    return c;
}

/* ---------- HAL callbacks shared by both UARTs ---------- */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == LPUART1) {
        tx_tail += tx_inflight;
        tx_inflight = 0;
        kick_tx();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == LPUART1) {
        if (rx_head - rx_tail < RX_SIZE) {
            rx_buf[rx_head % RX_SIZE] = rx_byte;
            rx_head++;
        }
        HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
    } else if (h->Instance == USART2) {
        link_rx_isr();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    /* Overrun/noise/framing: clear and re-arm reception. */
    if (h->Instance == LPUART1) {
        HAL_UART_Receive_IT(&hlpuart1, &rx_byte, 1);
        if (h->gState == HAL_UART_STATE_READY && tx_inflight) {
            tx_tail += tx_inflight;                /* transfer aborted: drop it */
            tx_inflight = 0;
            kick_tx();
        }
    } else if (h->Instance == USART2) {
        link_rearm();
    }
}

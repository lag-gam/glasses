#include "link.h"
#include "board.h"
#include "proto.h"

#define RX_SIZE 128u

static uint8_t rx_byte;
static uint8_t rx_buf[RX_SIZE];
static volatile uint32_t rx_head, rx_tail;
static proto_parser_t parser;
static uint32_t tx_count;

void link_init(void)
{
    proto_parser_init(&parser);
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

void link_rx_isr(void)
{
    if (rx_head - rx_tail < RX_SIZE) {
        rx_buf[rx_head % RX_SIZE] = rx_byte;
        rx_head++;
    }
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

void link_rearm(void)
{
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

static void send(uint8_t type, const uint8_t *pl, uint8_t len)
{
    uint8_t frame[PROTO_MAX_FRAME];
    size_t n = proto_encode(type, pl, len, frame);
    /* 9 bytes at 115200 baud is under 1 ms, so blocking here is fine. */
    if (n && HAL_UART_Transmit(&huart2, frame, (uint16_t)n, 3) == HAL_OK)
        tx_count++;
}

void link_send_mouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel, int8_t pan)
{
    uint8_t pl[5] = { buttons, (uint8_t)dx, (uint8_t)dy, (uint8_t)wheel, (uint8_t)pan };
    send(PKT_MOUSE, pl, sizeof pl);
}

void link_send_ping(void)
{
    send(PKT_PING, 0, 0);
}

int link_poll(uint8_t *linked)
{
    while (rx_head != rx_tail) {
        uint8_t b = rx_buf[rx_tail % RX_SIZE];
        rx_tail++;
        if (proto_parser_feed(&parser, b) && parser.pkt.type == PKT_LINK && parser.pkt.len >= 1) {
            *linked = parser.pkt.payload[0];
            return 1;
        }
    }
    return 0;
}

uint32_t link_crc_errors(void) { return parser.crc_errors; }
uint32_t link_tx_count(void)   { return tx_count; }

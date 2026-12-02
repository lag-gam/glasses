/*
 * link.h - USART2 link to the XIAO ESP32-C3 (see shared/proto.h).
 */
#ifndef LINK_H
#define LINK_H

#include <stdint.h>

void link_init(void);
void link_send_mouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel, int8_t pan);
void link_send_ping(void);

/* Returns 1 and sets *linked when a LINK packet arrived. Call until it returns 0. */
int  link_poll(uint8_t *linked);

uint32_t link_crc_errors(void);
uint32_t link_tx_count(void);

/* Called from the UART callbacks in console.c. */
void link_rx_isr(void);
void link_rearm(void);

#endif

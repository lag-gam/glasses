/*
 * proto.h - UART link between the STM32 (gesture decoder) and the
 * XIAO ESP32-C3 (Bluetooth mouse). Shared by both firmwares.
 *
 * Frame:  0xA5 | type | len | payload[len] | crc8
 *   crc8 = CRC-8/ATM (poly 0x07, init 0x00) over type, len, payload.
 *
 * STM32 -> ESP32
 *   PKT_MOUSE  (5 B): buttons, dx, dy, wheel, pan   (dx..pan are int8)
 *                     buttons: bit0 left, bit1 right, bit2 middle
 *   PKT_PING   (0 B): sent every 500 ms so the ESP can tell the STM is alive
 *
 * ESP32 -> STM32
 *   PKT_LINK   (1 B): 1 = a host is connected over BLE, 0 = advertising
 *                     sent on change and every 500 ms
 */
#ifndef PROTO_H
#define PROTO_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_SYNC        0xA5u
#define PROTO_MAX_PAYLOAD 8u
#define PROTO_MAX_FRAME   (PROTO_MAX_PAYLOAD + 4u)

enum {
    PKT_MOUSE = 0x01,
    PKT_PING  = 0x02,
    PKT_LINK  = 0x10,
};

#define MOUSE_BTN_LEFT   0x01u
#define MOUSE_BTN_RIGHT  0x02u
#define MOUSE_BTN_MIDDLE 0x04u

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_pkt_t;

typedef struct {
    uint8_t     state;
    uint8_t     idx;
    uint8_t     crc;
    proto_pkt_t pkt;
    uint32_t    crc_errors;
} proto_parser_t;

uint8_t proto_crc8(uint8_t crc, uint8_t byte);

/* Encodes a frame into out (at least PROTO_MAX_FRAME bytes). Returns its length, 0 on error. */
size_t proto_encode(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *out);

void proto_parser_init(proto_parser_t *p);

/* Feed one received byte. Returns 1 when a complete, valid packet is in p->pkt. */
int proto_parser_feed(proto_parser_t *p, uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif

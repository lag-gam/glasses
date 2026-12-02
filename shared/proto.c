#include "proto.h"

enum { ST_SYNC, ST_TYPE, ST_LEN, ST_PAYLOAD, ST_CRC };

uint8_t proto_crc8(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    return crc;
}

size_t proto_encode(uint8_t type, const uint8_t *payload, uint8_t len, uint8_t *out)
{
    if (len > PROTO_MAX_PAYLOAD)
        return 0;
    uint8_t crc = 0;
    size_t n = 0;
    out[n++] = PROTO_SYNC;
    out[n++] = type;  crc = proto_crc8(crc, type);
    out[n++] = len;   crc = proto_crc8(crc, len);
    for (uint8_t i = 0; i < len; i++) {
        out[n++] = payload[i];
        crc = proto_crc8(crc, payload[i]);
    }
    out[n++] = crc;
    return n;
}

void proto_parser_init(proto_parser_t *p)
{
    p->state = ST_SYNC;
    p->idx = 0;
    p->crc = 0;
    p->crc_errors = 0;
}

int proto_parser_feed(proto_parser_t *p, uint8_t b)
{
    switch (p->state) {
    case ST_SYNC:
        if (b == PROTO_SYNC) {
            p->crc = 0;
            p->state = ST_TYPE;
        }
        break;
    case ST_TYPE:
        p->pkt.type = b;
        p->crc = proto_crc8(p->crc, b);
        p->state = ST_LEN;
        break;
    case ST_LEN:
        if (b > PROTO_MAX_PAYLOAD) {
            p->state = (b == PROTO_SYNC) ? ST_TYPE : ST_SYNC;
            p->crc = 0;
            break;
        }
        p->pkt.len = b;
        p->idx = 0;
        p->crc = proto_crc8(p->crc, b);
        p->state = b ? ST_PAYLOAD : ST_CRC;
        break;
    case ST_PAYLOAD:
        p->pkt.payload[p->idx++] = b;
        p->crc = proto_crc8(p->crc, b);
        if (p->idx >= p->pkt.len)
            p->state = ST_CRC;
        break;
    case ST_CRC:
        p->state = ST_SYNC;
        if (b == p->crc)
            return 1;
        p->crc_errors++;
        if (b == PROTO_SYNC) {      /* resync quickly */
            p->crc = 0;
            p->state = ST_TYPE;
        }
        break;
    default:
        p->state = ST_SYNC;
        break;
    }
    return 0;
}

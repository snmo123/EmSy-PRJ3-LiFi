#include "lifi_proto.h"

static const uint16_t rate_table[LIFI_RATE_COUNT] = {500u, 1000u, 2000u, 4000u, 5000u, 8000u};

uint16_t lifi_rate_bps(uint8_t code)
{
    if (code >= LIFI_RATE_COUNT) {
        code = LIFI_RATE_DEFAULT;
    }
    return rate_table[code];
}

uint16_t lifi_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t lifi_crc8(const uint8_t *p, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

size_t lifi_build_frame(uint8_t *out, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    size_t k = 0;
    if (len > LIFI_MAX_PAYLOAD) {
        len = LIFI_MAX_PAYLOAD;
    }
    for (unsigned i = 0; i < LIFI_PREAMBLE_LEN; i++) {
        out[k++] = LIFI_PREAMBLE_BYTE;
    }
    out[k++] = LIFI_SFD;
    size_t body = k;
    out[k++] = seq;
    out[k++] = len;
    for (unsigned i = 0; i < len; i++) {
        out[k++] = payload[i];
    }
    uint16_t crc = lifi_crc16(&out[body], (size_t)len + LIFI_HDR_LEN);
    out[k++] = (uint8_t)(crc >> 8);
    out[k++] = (uint8_t)crc;
    return k;
}

int lifi_check_body(const uint8_t *body, size_t n, uint8_t *seq, uint8_t *len)
{
    if (n >= 1 && seq) {
        *seq = body[0];
    }
    if (n >= 2 && len) {
        *len = body[1];
    }
    if (n < LIFI_HDR_LEN + LIFI_CRC_LEN) {
        return 0;
    }
    uint8_t l = body[1];
    if (l > LIFI_MAX_PAYLOAD || n != (size_t)l + LIFI_HDR_LEN + LIFI_CRC_LEN) {
        return 0;
    }
    uint16_t crc = lifi_crc16(body, (size_t)l + LIFI_HDR_LEN);
    return body[l + 2u] == (uint8_t)(crc >> 8) && body[l + 3u] == (uint8_t)crc;
}

void link_build(uint8_t out[LINK_FRAME_LEN], uint8_t type, uint8_t arg)
{
    out[0] = LINK_SOF0;
    out[1] = LINK_SOF1;
    out[2] = type;
    out[3] = arg;
    out[4] = lifi_crc8(&out[2], 2);
}

int link_parse_byte(link_parser_t *ps, uint8_t b, uint8_t *type, uint8_t *arg)
{
    switch (ps->state) {
    case 0:
        ps->state = (b == LINK_SOF0) ? 1u : 0u;
        return 0;
    case 1:
        if (b == LINK_SOF1) {
            ps->state = 2;
        } else {
            ps->state = (b == LINK_SOF0) ? 1u : 0u;
        }
        return 0;
    case 2:
        ps->type = b;
        ps->state = 3;
        return 0;
    case 3:
        ps->arg = b;
        ps->state = 4;
        return 0;
    default: {
        uint8_t tmp[2] = {ps->type, ps->arg};
        ps->state = 0;
        if (lifi_crc8(tmp, 2) != b) {
            return -1;
        }
        *type = ps->type;
        *arg = ps->arg;
        return 1;
    }
    }
}

size_t lifi_manchester_chips(const uint8_t *bytes, size_t n, uint8_t *out)
{
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
        for (int b = 7; b >= 0; b--) {
            uint8_t bit = (uint8_t)((bytes[i] >> b) & 1u);
            out[k++] = (uint8_t)(bit ^ 1u); /* 첫 칩: bit1이면 꺼짐 */
            out[k++] = bit;                 /* 둘째 칩: bit1이면 켜짐 */
        }
    }
    return k;
}

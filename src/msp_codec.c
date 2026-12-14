// MSP v1 framing. Pure C (no ESP-IDF), tested on a PC. See msp_codec.h.

#include "msp_codec.h"

#include <string.h>

#define CH_DOLLAR   0x24U   // '$'
#define CH_M        0x4DU   // 'M'
#define CH_REQUEST  0x3CU   // '<'
#define CH_REPLY    0x3EU   // '>'
#define CH_ERROR    0x21U   // '!'

size_t msp_encode(uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t *out, size_t out_size)
{
    const size_t n = (size_t)len + MSP_FRAME_OVERHEAD;
    if ((out == NULL) || (out_size < n) || ((payload == NULL) && (len > 0U))) {
        return 0U;
    }
    uint8_t crc = (uint8_t)(len ^ cmd);
    out[0] = (uint8_t)CH_DOLLAR;
    out[1] = (uint8_t)CH_M;
    out[2] = (uint8_t)CH_REQUEST;
    out[3] = len;
    out[4] = cmd;
    for (size_t i = 0U; i < (size_t)len; i++) {
        out[5U + i] = payload[i];
        crc = (uint8_t)(crc ^ payload[i]);
    }
    out[5U + (size_t)len] = crc;
    return n;
}

void msp_parser_init(msp_parser_t *p)
{
    (void)memset(p, 0, sizeof *p);
    p->state = MSP_S_DOLLAR;
}

msp_parse_result_t msp_parser_feed(msp_parser_t *p, uint8_t c)
{
    msp_parse_result_t res = MSP_PARSE_NONE;
    switch (p->state) {
    case MSP_S_DOLLAR:
        if (c == CH_DOLLAR) {
            p->state = MSP_S_M;
        }
        break;
    case MSP_S_M:
        if (c == CH_M) {
            p->state = MSP_S_DIR;
        } else if (c == CH_DOLLAR) {
            // A new start: stay here, so "$$M>..." still parses.
        } else {
            p->state = MSP_S_DOLLAR;
        }
        break;
    case MSP_S_DIR:
        if ((c == CH_REPLY) || (c == CH_ERROR)) {
            p->is_error = (c == CH_ERROR);
            p->state = MSP_S_LEN;
        } else if (c == CH_DOLLAR) {
            p->state = MSP_S_M;         // "$M$M>...": restart the header
        } else {
            p->state = MSP_S_DOLLAR;
        }
        break;
    case MSP_S_LEN:
        p->len = c;
        p->crc = c;
        p->idx = 0U;
        p->state = MSP_S_CMD;
        break;
    case MSP_S_CMD:
        p->cmd = c;
        p->crc = (uint8_t)(p->crc ^ c);
        p->state = (p->len > 0U) ? MSP_S_DATA : MSP_S_CRC;
        break;
    case MSP_S_DATA:
        p->data[p->idx] = c;            // idx < len <= MSP_RX_MAX_PAYLOAD
        p->idx++;
        p->crc = (uint8_t)(p->crc ^ c);
        if (p->idx >= p->len) {
            p->state = MSP_S_CRC;
        }
        break;
    case MSP_S_CRC:
        p->state = MSP_S_DOLLAR;
        if (c != p->crc) {
            res = MSP_PARSE_BAD_CRC;
        } else if (p->is_error) {
            res = MSP_PARSE_ERROR_REPLY;
        } else {
            res = MSP_PARSE_FRAME;
        }
        break;
    default:
        p->state = MSP_S_DOLLAR;        // corrupted state: start over
        break;
    }
    return res;
}

bool msp_parser_payload(const msp_parser_t *p, uint8_t *out, size_t out_size, uint8_t *out_len)
{
    const bool ok = ((size_t)p->len <= out_size) && ((out != NULL) || (p->len == 0U));
    if (ok) {
        if (p->len > 0U) {
            (void)memcpy(out, p->data, (size_t)p->len);
        }
        if (out_len != NULL) {
            *out_len = p->len;
        }
    }
    return ok;
}

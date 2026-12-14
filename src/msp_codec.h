#ifndef MSP_CODEC_H
#define MSP_CODEC_H

// MSP v1 framing. Pure C (no ESP-IDF), tested on a PC (test/host/test_msp.c).
//
//   request: '$' 'M' '<' len cmd payload[len] crc
//   reply:   '$' 'M' '>' len cmd payload[len] crc      ('!' instead of '>'
//                                                      = error reply)
//   crc = len ^ cmd ^ every payload byte

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MSP_FRAME_OVERHEAD  6U      // '$' 'M' dir len cmd crc
#define MSP_RX_MAX_PAYLOAD  255U    // largest payload a v1 length byte can announce

// Build a request frame into `out`. Returns the frame length, or 0 if the
// arguments are bad (NULL payload with len > 0, NULL out, or out too small).
size_t msp_encode(uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t *out, size_t out_size);

typedef enum {
    MSP_PARSE_NONE,         // byte consumed, no complete frame yet
    MSP_PARSE_FRAME,        // good reply frame: cmd / len / data are valid
    MSP_PARSE_BAD_CRC,      // complete frame with a wrong checksum: dropped
    MSP_PARSE_ERROR_REPLY,  // good "$M!" frame (FC rejected the command): cmd is valid
} msp_parse_result_t;

typedef enum {
    MSP_S_DOLLAR, MSP_S_M, MSP_S_DIR, MSP_S_LEN, MSP_S_CMD, MSP_S_DATA, MSP_S_CRC,
} msp_parse_state_t;

typedef struct {
    msp_parse_state_t state;
    bool is_error;
    uint8_t len;
    uint8_t cmd;
    uint8_t crc;
    uint8_t idx;
    uint8_t data[MSP_RX_MAX_PAYLOAD];
} msp_parser_t;

void msp_parser_init(msp_parser_t *p);

// Feed one received byte. After MSP_PARSE_FRAME, p->cmd, p->len and
// p->data[0..len-1] hold the frame until the next call.
msp_parse_result_t msp_parser_feed(msp_parser_t *p, uint8_t c);

// Copy the last frame's payload into `out`. Fails (copies nothing) if it is
// larger than out_size, or if out is NULL and the payload is not empty.
// On success *out_len (if not NULL) is the number of bytes copied.
bool msp_parser_payload(const msp_parser_t *p, uint8_t *out, size_t out_size, uint8_t *out_len);

#endif // MSP_CODEC_H

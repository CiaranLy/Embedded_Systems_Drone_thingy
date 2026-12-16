#ifndef MSP_H
#define MSP_H

// MSP v1 link to the flight controller over a UART (ESP-IDF side). Framing
// and parsing are in msp_codec.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

// MSP v1 command IDs (Betaflight)
#define MSP_API_VERSION 1U
#define MSP_FC_VERSION  3U
#define MSP_RC          105U
#define MSP_ATTITUDE    108U
#define MSP_SET_RAW_RC  200U

#define MSP_MAX_PAYLOAD 64U

// Problems seen on the link since start-up. Counted, not logged, inside the
// timed read loop so a noisy link can't eat the reply window; the caller logs
// them at its own pace.
typedef struct {
    uint32_t bad_crc;       // frames with a wrong checksum
    uint32_t error_reply;   // "$M!" replies (FC rejected a command)
    uint32_t too_long;      // good frames larger than the caller's buffer
    uint32_t tx_fail;       // frames the UART driver did not accept in full
} msp_stats_t;

// Set up the UART link to the flight controller. Returns the first ESP-IDF
// error; the link is unusable (every call below fails) until this succeeds.
esp_err_t msp_init(int uart_num, int tx_pin, int rx_pin, int baud);

// Send a request without waiting. Several can be sent back to back; Betaflight
// answers them in order. False if the link is not set up, the arguments are
// bad (payload_len > MSP_MAX_PAYLOAD, or NULL payload with payload_len > 0),
// or the UART driver did not take the whole frame.
bool msp_send(uint8_t cmd, const uint8_t *payload, uint8_t payload_len);

// Throw away everything received but not yet read (late or unwanted replies).
void msp_flush_input(void);

// Read the next complete reply frame of any command, waiting up to
// timeout_ms. Returns true and sets *cmd_out on success; false on timeout.
// Error replies ("$M!") and frames with a bad checksum are skipped. A good
// frame whose payload is larger than out_size is skipped too (counted in
// too_long): on success *out_len is always the number of bytes copied, which
// is the whole payload.
bool msp_read_reply(uint8_t *cmd_out, uint8_t *out, size_t out_size, uint8_t *out_len, uint32_t timeout_ms);

// Send a request and wait for the matching reply, skipping replies to other
// commands. Discards pending input first. On success copies the whole
// payload into `out`, stores its length in *out_len and returns true. Returns
// false on timeout, checksum error, an MSP error reply ("$M!") or a payload
// larger than out_size.
bool msp_request(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
                 uint8_t *out, size_t out_size, uint8_t *out_len, uint32_t timeout_ms);

// Copy of the link counters.
void msp_get_stats(msp_stats_t *out);

#endif // MSP_H

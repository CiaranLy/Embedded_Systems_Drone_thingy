#include "msp.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fc_decode.h"
#include "msp_codec.h"

// RX ring buffer: several replies' worth (a cycle needs ~40 bytes back);
// the driver needs more than the 128-byte hardware FIFO. No TX buffer: a
// write returns once the frame (at most 70 bytes) is in the 128-byte TX FIFO.
#define MSP_UART_RX_BUF 512

static int s_uart = -1;
static msp_stats_t s_stats;

esp_err_t msp_init(int uart_num, int tx_pin, int rx_pin, int baud)
{
    const uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    esp_err_t err = uart_driver_install((uart_port_t)uart_num, MSP_UART_RX_BUF, 0, 0, NULL, 0);
    if (err == ESP_OK) {
        err = uart_param_config((uart_port_t)uart_num, &cfg);
    }
    if (err == ESP_OK) {
        err = uart_set_pin((uart_port_t)uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (err == ESP_OK) {
        s_uart = uart_num;
    }
    return err;
}

bool msp_send(uint8_t cmd, const uint8_t *payload, uint8_t payload_len)
{
    if ((s_uart < 0) || (payload_len > MSP_MAX_PAYLOAD)) {
        return false;
    }
    uint8_t buf[MSP_FRAME_OVERHEAD + MSP_MAX_PAYLOAD];
    const size_t n = msp_encode(cmd, payload, payload_len, buf, sizeof buf);
    if (n == 0U) {
        return false;
    }
    // Can't block indefinitely: the driver waits (without a timeout) only
    // for its TX lock, which no other task takes (the control task is the
    // only user of this UART), and for FIFO space, which drains at line rate
    // (a 10-byte frame takes 0.9 ms at 115200 8N1).
    const int written = uart_write_bytes((uart_port_t)s_uart, buf, n);
    const bool ok = (written >= 0) && ((size_t)written == n);
    if (!ok) {
        s_stats.tx_fail++;
    }
    return ok;
}

void msp_flush_input(void)
{
    if (s_uart >= 0) {
        // Nothing useful to do if it fails: stale bytes are then simply
        // parsed and skipped as before. The driver's RX lock it takes has
        // no other user than this task, so it is never waited for.
        (void)uart_flush_input((uart_port_t)s_uart);
    }
}

bool msp_read_reply(uint8_t *cmd_out, uint8_t *out, size_t out_size, uint8_t *out_len, uint32_t timeout_ms)
{
    if (s_uart < 0) {
        return false;
    }
    msp_parser_t p;
    msp_parser_init(&p);

    // Wrap-safe: compare elapsed ticks with the timeout, and block in the
    // driver for the time that is left. Its interrupt wakes us once the line
    // has been idle for 10 byte times (~0.87 ms) or 120 bytes are waiting.
    const TickType_t start = xTaskGetTickCount();
    const TickType_t limit = (TickType_t)fc_ms_to_ticks(timeout_ms, (uint32_t)configTICK_RATE_HZ);
    bool got = false;
    TickType_t elapsed = 0U;
    while (!got && (elapsed < limit)) {
        uint8_t c;
        const int n = uart_read_bytes((uart_port_t)s_uart, &c, 1U, limit - elapsed);
        if (n == 1) {
            const msp_parse_result_t r = msp_parser_feed(&p, c);
            if (r == MSP_PARSE_FRAME) {
                if (msp_parser_payload(&p, out, out_size, out_len)) {
                    if (cmd_out != NULL) {
                        *cmd_out = p.cmd;
                    }
                    got = true;
                } else {
                    s_stats.too_long++;
                }
            } else if (r == MSP_PARSE_BAD_CRC) {
                s_stats.bad_crc++;
            } else if (r == MSP_PARSE_ERROR_REPLY) {
                s_stats.error_reply++;
            } else {
                // frame not complete yet
            }
        }
        elapsed = xTaskGetTickCount() - start;
    }
    return got;
}

static bool msp_wait(uint8_t cmd, uint8_t *out, size_t out_size, uint8_t *out_len, uint32_t timeout_ms)
{
    const TickType_t start = xTaskGetTickCount();
    const TickType_t limit = (TickType_t)fc_ms_to_ticks(timeout_ms, (uint32_t)configTICK_RATE_HZ);
    bool found = false;
    bool more = true;
    while (!found && more) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= limit) {
            more = false;
        } else {
            uint8_t got;
            const uint32_t left_ms = (uint32_t)(limit - elapsed) * (uint32_t)portTICK_PERIOD_MS;
            if (!msp_read_reply(&got, out, out_size, out_len, left_ms)) {
                more = false;
            } else if (got == cmd) {
                found = true;
            } else {
                // a reply to something else: keep waiting
            }
        }
    }
    return found;
}

bool msp_request(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
                 uint8_t *out, size_t out_size, uint8_t *out_len, uint32_t timeout_ms)
{
    if (s_uart < 0) {
        return false;
    }
    msp_flush_input();
    if (!msp_send(cmd, payload, payload_len)) {
        return false;
    }
    return msp_wait(cmd, out, out_size, out_len, timeout_ms);
}

void msp_get_stats(msp_stats_t *out)
{
    if (out != NULL) {
        *out = s_stats;
    }
}

#ifndef TELEMETRY_H
#define TELEMETRY_H

// Wi-Fi telemetry. The ESP32 runs its own access point (no router needed):
// join the network TELEM_SSID from a phone or laptop and open
// http://192.168.4.1 for a live page fed over a WebSocket at 10 Hz. The page
// can also send commands (stop, allow, tilt): see cmd.h.
//
// Telemetry is strictly a passenger:
//   - it reads a copy of what the control loop already has. It sends no
//     extra MSP commands, so the 25 Hz loop's timing on UART6 is unchanged;
//   - the control loop only copies a small struct under a spinlock;
//     formatting, Wi-Fi and HTTP all run on the other CPU core at lower
//     priority;
//   - if Wi-Fi fails to start, the error is logged and the hold carries on.
//
// The JSON formatting below is pure C so it can be tested on a PC.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "diag.h"
#include "hold.h"

typedef struct {
    uint32_t uptime_ms;
    bool fc_link;               // attitude or pilot channels arrived recently
    bool hold_allowed;          // Betaflight new enough to hand back on silence
    bool stopped;               // stop command in force (cmd.h)
    float tilt_deg;             // pitch tilt at full stick, as set by command
    hold_out_t out;             // controller output (mode, reason, targets, rates, rc)
    float roll_deg, pitch_deg;  // measured attitude
    float i_roll, i_pitch;      // integral terms, deg/s
    float stall_s;              // stall watchdog timer
    uint16_t thr_us, yaw_us, ovr_us;
    uint16_t stick_roll_us, stick_pitch_us;    // pilot stick copies (ch9/ch10)
    int32_t att_age_ms, rc_age_ms;             // -1 = never received
    uint16_t loop_ms;           // length of the last control cycle
    // Evidence for the serial monitor (diag.h); only a few go into the JSON.
    link_stats_t link;          // FC link counters
    loop_timing_t timing;       // control-loop execution time / period, load test off
    loop_timing_t timing_load;  // the same for cycles during the load test
    bool load_on;               // load test running (load_test.h)
    mode_log_t modes;           // recent mode changes, so none are missed
    uint32_t boot_count;        // boots since power-on (RTC memory)
    uint8_t reset_reason;       // esp_reset_reason_t of this boot
} telem_t;

// Buffer for telem_json(), terminator included. test/host/test_telem.c
// formats the widest possible sample (every number at its longest, "false",
// the longest reason: 622 bytes + NUL) and
// checks it fits. 832 keeps over 25% headroom on top of that.
#define TELEM_JSON_MAX 832

// Format one sample as a single-line JSON object. Non-finite floats become
// null (a bare "nan" would break JSON.parse on the page). Returns the length
// written, or -1 if t or buf is NULL or it did not fit (buf is then left
// holding an empty string, if it has any room at all).
int telem_json(const telem_t *t, uint32_t seq, char *buf, size_t size);

// ---- ESP-IDF side (telemetry.c) ------------------------------------------

// Start the access point, web page and 10 Hz sender. Call once, from core 0.
// Never aborts: on failure it logs and returns.
void telemetry_start(void);

// Hand the latest sample to the telemetry side. Non-blocking, safe to call
// from the control loop before or after telemetry_start().
void telemetry_publish(const telem_t *t);

// Copy of the latest sample (all zero before the first publish). Works
// whether or not Wi-Fi started: the serial monitor reads it too.
void telemetry_latest(telem_t *out);

// Stack high-water mark of the 10 Hz sender task in bytes, 0 if it isn't
// running.
uint32_t telemetry_sender_stack_free(void);

#endif // TELEMETRY_H

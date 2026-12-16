#ifndef DIAG_H
#define DIAG_H

// Run-time evidence: counters and timing statistics recorded by the control
// loop (arithmetic only: no logging, blocking or heap there) and printed
// later by the low-priority monitor task. Pure C (no ESP-IDF), tested on a
// PC (test/host/test_diag.c).

#include <stdbool.h>
#include <stdint.h>

#include "hold.h"

// ---- min / average / max of a series ----------------------------------------
typedef struct {
    uint32_t n;                 // samples so far (0 = none: min/max not valid)
    uint32_t min;
    uint32_t max;
    uint64_t sum;
} stat_acc_t;

void stat_init(stat_acc_t *a);
void stat_add(stat_acc_t *a, uint32_t v);
uint32_t stat_avg(const stat_acc_t *a);     // 0 when empty, rounded down

// ---- control-loop timing ---------------------------------------------------
typedef struct {
    stat_acc_t exec_us;         // start of cycle to just before the delay
    stat_acc_t period_us;       // start of one cycle to the start of the next
    uint32_t max_jitter_us;     // largest |period - nominal|
    uint32_t deadline_misses;   // cycles whose execution took longer than the period
} loop_timing_t;

void loop_timing_init(loop_timing_t *t);

// One cycle. period_us = 0 means "no previous cycle" (the first one): only
// the execution time counts then.
void loop_timing_add(loop_timing_t *t, uint32_t exec_us, uint32_t period_us, uint32_t nominal_us);

// ---- FC link counters --------------------------------------------------------
typedef struct {
    uint32_t rx_att;            // good MSP_ATTITUDE replies used
    uint32_t rx_rc;             // good MSP_RC replies used
    uint32_t rx_other;          // good replies to anything else (skipped)
    uint32_t rc_rejected;       // MSP_RC frames refused by fc_decode_rc()
    uint32_t att_timeouts;      // cycles that ended without an attitude reply
    uint32_t rc_timeouts;       // cycles that ended without an RC reply
    uint32_t bad_crc;           // from msp.c
    uint32_t error_reply;
    uint32_t too_long;
    uint32_t tx_fail;
    uint32_t overruns;          // vTaskDelayUntil found the period already over
} link_stats_t;

// True if any of the error counters (not the rx_* counts) differ.
bool link_errors_changed(const link_stats_t *a, const link_stats_t *b);

// ---- mode changes ------------------------------------------------------------
// The control loop records every mode change here; the printer, which runs
// far less often, reads the ones it hasn't seen yet. Only the last
// MODE_LOG_LEN are kept: older ones are reported as lost, never silently.
#define MODE_LOG_LEN 8U

typedef struct {
    hold_mode_t mode;
    hold_reason_t reason;
    uint32_t t_ms;              // control-loop uptime of the change
} mode_event_t;

typedef struct {
    uint32_t count;             // changes recorded since start-up
    mode_event_t ev[MODE_LOG_LEN];
} mode_log_t;

void mode_log_init(mode_log_t *l);
void mode_log_push(mode_log_t *l, hold_mode_t mode, hold_reason_t reason, uint32_t t_ms);

// Change number `n` (1 = first ever). False if it hasn't happened yet or has
// already been overwritten.
bool mode_log_get(const mode_log_t *l, uint32_t n, mode_event_t *out);

// How many of the changes after `seen` were overwritten before being read.
uint32_t mode_log_lost(const mode_log_t *l, uint32_t seen);

#endif // DIAG_H

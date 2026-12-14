// Run-time statistics. Pure C (no ESP-IDF), tested on a PC. See diag.h.

#include "diag.h"

#include <stddef.h>

void stat_init(stat_acc_t *a)
{
    a->n = 0U;
    a->min = UINT32_MAX;
    a->max = 0U;
    a->sum = 0U;
}

void stat_add(stat_acc_t *a, uint32_t v)
{
    if (a->n < UINT32_MAX) {
        a->n++;
        a->sum += (uint64_t)v;
    }
    if (v < a->min) {
        a->min = v;
    }
    if (v > a->max) {
        a->max = v;
    }
}

uint32_t stat_avg(const stat_acc_t *a)
{
    uint32_t r = 0U;
    if (a->n > 0U) {
        r = (uint32_t)(a->sum / (uint64_t)a->n);
    }
    return r;
}

void loop_timing_init(loop_timing_t *t)
{
    stat_init(&t->exec_us);
    stat_init(&t->period_us);
    t->max_jitter_us = 0U;
    t->deadline_misses = 0U;
}

void loop_timing_add(loop_timing_t *t, uint32_t exec_us, uint32_t period_us, uint32_t nominal_us)
{
    stat_add(&t->exec_us, exec_us);
    if (exec_us > nominal_us) {
        t->deadline_misses++;
    }
    if (period_us > 0U) {
        stat_add(&t->period_us, period_us);
        const uint32_t jitter = (period_us > nominal_us) ? (period_us - nominal_us)
                                                         : (nominal_us - period_us);
        if (jitter > t->max_jitter_us) {
            t->max_jitter_us = jitter;
        }
    }
}

bool link_errors_changed(const link_stats_t *a, const link_stats_t *b)
{
    return (a->rc_rejected != b->rc_rejected) || (a->att_timeouts != b->att_timeouts) ||
           (a->rc_timeouts != b->rc_timeouts) || (a->bad_crc != b->bad_crc) ||
           (a->error_reply != b->error_reply) || (a->too_long != b->too_long) ||
           (a->tx_fail != b->tx_fail) || (a->overruns != b->overruns);
}

void mode_log_init(mode_log_t *l)
{
    l->count = 0U;
    for (size_t i = 0U; i < (size_t)MODE_LOG_LEN; i++) {
        l->ev[i].mode = HOLD_STANDBY;
        l->ev[i].reason = HB_NONE;
        l->ev[i].t_ms = 0U;
    }
}

void mode_log_push(mode_log_t *l, hold_mode_t mode, hold_reason_t reason, uint32_t t_ms)
{
    // Change number count+1 goes in slot count % LEN.
    mode_event_t *e = &l->ev[l->count % MODE_LOG_LEN];
    e->mode = mode;
    e->reason = reason;
    e->t_ms = t_ms;
    l->count++;
}

bool mode_log_get(const mode_log_t *l, uint32_t n, mode_event_t *out)
{
    // Kept: the last MODE_LOG_LEN changes, numbers count-LEN+1 .. count.
    const bool happened = (n >= 1U) && (n <= l->count);
    const bool kept = happened && ((l->count - n) < MODE_LOG_LEN);
    if (kept) {
        *out = l->ev[(n - 1U) % MODE_LOG_LEN];
    }
    return kept;
}

uint32_t mode_log_lost(const mode_log_t *l, uint32_t seen)
{
    uint32_t lost = 0U;
    if (l->count > seen) {
        const uint32_t unseen = l->count - seen;
        if (unseen > MODE_LOG_LEN) {
            lost = unseen - MODE_LOG_LEN;
        }
    }
    return lost;
}

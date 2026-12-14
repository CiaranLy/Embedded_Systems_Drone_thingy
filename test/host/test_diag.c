// PC unit tests for the run-time statistics (src/diag.c). Run from the repo root:
//   gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_diag.c src/diag.c -o test_diag && ./test_diag
// (CI adds -fsanitize=address,undefined; see .github/workflows/build.yml.)

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "diag.h"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

static void test_stat_acc(void)
{
    stat_acc_t a;
    memset(&a, 0xA5, sizeof a);
    stat_init(&a);
    CHECK(a.n == 0 && stat_avg(&a) == 0);
    stat_add(&a, 10);
    CHECK(a.n == 1 && a.min == 10 && a.max == 10 && stat_avg(&a) == 10);
    stat_add(&a, 30);
    stat_add(&a, 5);
    stat_add(&a, 20);
    CHECK(a.n == 4 && a.min == 5 && a.max == 30);
    CHECK(stat_avg(&a) == 16);                                // 65 / 4, rounded down
    stat_add(&a, 0);
    stat_add(&a, UINT32_MAX);
    CHECK(a.min == 0 && a.max == UINT32_MAX);
    CHECK(a.sum == 65ULL + UINT32_MAX);                       // no 32-bit wrap

    // The sum can't wrap the average either, even with huge samples.
    stat_init(&a);
    for (int i = 0; i < 1000; i++) stat_add(&a, UINT32_MAX);
    CHECK(stat_avg(&a) == UINT32_MAX);

    // A full counter stops counting rather than wrapping (min/max still kept).
    stat_init(&a);
    a.n = UINT32_MAX; a.sum = 7ULL * UINT32_MAX;
    stat_add(&a, 3);
    CHECK(a.n == UINT32_MAX && a.sum == 7ULL * UINT32_MAX && a.min == 3);
    CHECK(stat_avg(&a) == 7);
}

static void test_loop_timing(void)
{
    loop_timing_t t;
    memset(&t, 0xA5, sizeof t);
    loop_timing_init(&t);
    CHECK(t.exec_us.n == 0 && t.period_us.n == 0 && t.max_jitter_us == 0 && t.deadline_misses == 0);

    loop_timing_add(&t, 900, 0, 40000);                       // first cycle: no period yet
    CHECK(t.exec_us.n == 1 && t.period_us.n == 0 && t.max_jitter_us == 0);
    loop_timing_add(&t, 1200, 40000, 40000);                  // on time
    CHECK(t.period_us.n == 1 && t.max_jitter_us == 0);
    loop_timing_add(&t, 1000, 40250, 40000);                  // 250 us late
    CHECK(t.max_jitter_us == 250);
    loop_timing_add(&t, 1000, 39600, 40000);                  // 400 us early
    CHECK(t.max_jitter_us == 400);
    loop_timing_add(&t, 1000, 40100, 40000);                  // smaller: max kept
    CHECK(t.max_jitter_us == 400);
    CHECK(t.exec_us.min == 900 && t.exec_us.max == 1200 && t.deadline_misses == 0);

    loop_timing_add(&t, 40000, 40000, 40000);                 // exactly the period: not a miss
    CHECK(t.deadline_misses == 0);
    loop_timing_add(&t, 40001, 40000, 40000);                 // one microsecond over
    CHECK(t.deadline_misses == 1);
    loop_timing_add(&t, 95000, 120000, 40000);                // overran, period stretched
    CHECK(t.deadline_misses == 2 && t.max_jitter_us == 80000 && t.exec_us.max == 95000);
}

static void test_link_errors_changed(void)
{
    link_stats_t a, b;
    memset(&a, 0, sizeof a);
    b = a;
    CHECK(!link_errors_changed(&a, &b));
    b.rx_att = 5; b.rx_rc = 5; b.rx_other = 1;                // normal traffic is not an error
    CHECK(!link_errors_changed(&a, &b));
    uint32_t *err[] = {&b.rc_rejected, &b.att_timeouts, &b.rc_timeouts, &b.bad_crc,
                       &b.error_reply, &b.too_long, &b.tx_fail, &b.overruns};
    for (unsigned i = 0; i < sizeof err / sizeof err[0]; i++) {
        b = a;
        (*err[i])++;
        CHECK(link_errors_changed(&a, &b));
    }
}

static void test_mode_log(void)
{
    mode_log_t l;
    mode_event_t e;
    memset(&l, 0xA5, sizeof l);
    mode_log_init(&l);
    CHECK(l.count == 0 && !mode_log_get(&l, 0, &e) && !mode_log_get(&l, 1, &e));
    CHECK(mode_log_lost(&l, 0) == 0);

    // Two changes between prints: both readable, in order.
    mode_log_push(&l, HOLD_ACTIVE, HB_NONE, 100);
    mode_log_push(&l, HOLD_HANDBACK, HB_FULL_PITCH, 140);
    CHECK(l.count == 2 && mode_log_lost(&l, 0) == 0);
    CHECK(mode_log_get(&l, 1, &e) && e.mode == HOLD_ACTIVE && e.t_ms == 100);
    CHECK(mode_log_get(&l, 2, &e) && e.mode == HOLD_HANDBACK && e.reason == HB_FULL_PITCH && e.t_ms == 140);
    CHECK(!mode_log_get(&l, 3, &e));                          // not yet

    // Fill exactly to capacity: nothing lost; one more: the oldest goes.
    mode_log_init(&l);
    for (uint32_t i = 1; i <= MODE_LOG_LEN; i++) mode_log_push(&l, HOLD_ACTIVE, (hold_reason_t)(i % 9U), i);
    CHECK(mode_log_lost(&l, 0) == 0);
    CHECK(mode_log_get(&l, 1, &e) && e.t_ms == 1);
    CHECK(mode_log_get(&l, MODE_LOG_LEN, &e) && e.t_ms == MODE_LOG_LEN);
    mode_log_push(&l, HOLD_STANDBY, HB_NONE, 999);
    CHECK(mode_log_lost(&l, 0) == 1);
    CHECK(!mode_log_get(&l, 1, &e));                          // overwritten
    CHECK(mode_log_get(&l, 2, &e) && e.t_ms == 2);
    CHECK(mode_log_get(&l, MODE_LOG_LEN + 1, &e) && e.t_ms == 999 && e.mode == HOLD_STANDBY);
    CHECK(mode_log_lost(&l, 1) == 0);                         // reader had seen #1
    CHECK(mode_log_lost(&l, MODE_LOG_LEN + 1) == 0);          // reader is up to date
    for (int i = 0; i < 20; i++) mode_log_push(&l, HOLD_ACTIVE, HB_NONE, 0);
    CHECK(mode_log_lost(&l, 3) == l.count - 3 - MODE_LOG_LEN);
}

int main(void)
{
    test_stat_acc();
    test_loop_timing();
    test_link_errors_changed();
    test_mode_log();
    if (fails) {
        printf("%d check(s) failed\n", fails);
        return 1;
    }
    printf("all diag tests passed\n");
    return 0;
}

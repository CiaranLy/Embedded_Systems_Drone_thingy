// PC unit tests for the telemetry JSON (src/telem_json.c). Run from the repo root:
//   gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_telem.c src/telem_json.c src/hold.c -lm -o test_telem && ./test_telem
// (CI adds -fsanitize=address,undefined; see .github/workflows/build.yml.)

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "telemetry.h"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)

// Minimal structural JSON check: balanced braces/brackets outside strings,
// strings closed, no bare nan/inf, one object.
static int json_ok(const char *s)
{
    if (*s != '{') return 0;
    int depth = 0, in_str = 0;
    for (const char *p = s; *p; p++) {
        if (in_str) {
            if (*p == '\\') { if (!*++p) return 0; }
            else if (*p == '"') in_str = 0;
            else if ((unsigned char)*p < 0x20) return 0;
            continue;
        }
        if (*p == '"') in_str = 1;
        else if (*p == '{' || *p == '[') depth++;
        else if (*p == '}' || *p == ']') { if (--depth < 0) return 0; if (depth == 0 && p[1]) return 0; }
        else if (!strncmp(p, "nan", 3) || !strncmp(p, "inf", 3)) return 0;
    }
    return depth == 0 && !in_str;
}

static telem_t normal(void)
{
    telem_t t = {
        .uptime_ms = 12345, .fc_link = true, .hold_allowed = true,
        .out = {.mode = HOLD_ACTIVE, .send = true, .rc_roll = 1490, .rc_pitch = 1512,
                .target_pitch = 1.5f, .rate_roll = 3.0f, .rate_pitch = -4.5f},
        .roll_deg = -1.0f, .pitch_deg = 2.25f, .i_roll = 0.5f,
        .thr_us = 1300, .yaw_us = 1500, .ovr_us = 2000, .stick_roll_us = 1500, .stick_pitch_us = 1600,
        .att_age_ms = 12, .rc_age_ms = -1, .loop_ms = 40,
    };
    return t;
}

// Every field has a different value, so a swapped or dropped field, a missing
// comma or a changed number format all show up.
static telem_t distinct(void)
{
    telem_t t = {
        .uptime_ms = 12345, .fc_link = true, .hold_allowed = false,
        .out = {.mode = HOLD_ACTIVE, .send = true, .rc_roll = 1490, .rc_pitch = 1512,
                .target_roll = 0.25f, .target_pitch = 1.5f, .rate_roll = 3.0f, .rate_pitch = -4.5f},
        .roll_deg = -1.0f, .pitch_deg = 2.25f, .i_roll = 0.5f, .i_pitch = -0.75f, .stall_s = 0.12f,
        .thr_us = 1300, .yaw_us = 1501, .ovr_us = 2000, .stick_roll_us = 1502, .stick_pitch_us = 1600,
        .att_age_ms = 12, .rc_age_ms = -1, .loop_ms = 40,
        .timing = {.exec_us = {.n = 5, .min = 800, .max = 1234, .sum = 5000}, .deadline_misses = 3},
        .link = {.overruns = 2, .bad_crc = 77},
        .boot_count = 9, .reset_reason = 4,
        .stopped = true, .tilt_deg = 2.5f,
        .load_on = true, .timing_load = {.exec_us = {.n = 1, .max = 2345}, .deadline_misses = 6},
    };
    return t;
}

static void test_normal_sample(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = normal();
    int n = telem_json(&t, 7, buf, sizeof buf);
    CHECK(n > 0 && (size_t)n == strlen(buf));
    CHECK(json_ok(buf));
    CHECK(strstr(buf, "\"mode\":\"HOLD\""));
    CHECK(strstr(buf, "\"seq\":7"));
    CHECK(strstr(buf, "\"pitch\":2.25"));
    CHECK(strstr(buf, "\"arc\":-1"));
    CHECK(strstr(buf, "\"why\":\"\""));        // no reason outside HANDBACK
    CHECK(strstr(buf, "\"exmax\":0,"));        // no cycle timed yet: 0, not UINT32_MAX
}

static void test_exact_output(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = distinct();
    int n = telem_json(&t, 7, buf, sizeof buf);
    const char *want =
        "{\"seq\":7,\"t\":12345,\"link\":true,\"ok\":false,\"mode\":\"HOLD\",\"why\":\"\",\"send\":true,"
        "\"roll\":-1.00,\"pitch\":2.25,\"troll\":0.25,\"tpitch\":1.50,\"rroll\":3.00,\"rpitch\":-4.50,"
        "\"iroll\":0.50,\"ipitch\":-0.75,\"stall\":0.12,\"rcroll\":1490,\"rcpitch\":1512,"
        "\"thr\":1300,\"yaw\":1501,\"ovr\":2000,\"sroll\":1502,\"spitch\":1600,"
        "\"aatt\":12,\"arc\":-1,\"loop\":40,"
        "\"exmax\":1234,\"miss\":3,\"orun\":2,\"boot\":9,\"rst\":4,\"stop\":true,\"tilt\":2.50,\"load\":true,\"lexmax\":2345,\"lmiss\":6}";
    CHECK(n == (int)strlen(want));
    CHECK(!strcmp(buf, want));
    if (strcmp(buf, want)) printf("got:  %s\nwant: %s\n", buf, want);

    // The other values of the booleans and of mode/why.
    t.fc_link = false; t.hold_allowed = true; t.out.send = false;
    t.out.mode = HOLD_HANDBACK; t.out.reason = HB_FULL_YAW;
    CHECK(telem_json(&t, 7, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"link\":false,\"ok\":true,\"mode\":\"HANDBACK\",\"why\":\"full yaw\",\"send\":false,"));
}

// One NaN from the controller (e.g. a bad attitude frame) must not make the
// whole sample unparseable on the page.
static void test_nan_and_inf_become_null(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = normal();
    t.roll_deg = NAN;
    t.out.rate_pitch = INFINITY;
    t.i_pitch = -INFINITY;
    CHECK(telem_json(&t, 0, buf, sizeof buf) > 0);
    CHECK(json_ok(buf));
    CHECK(strstr(buf, "\"roll\":null"));
    CHECK(strstr(buf, "\"rpitch\":null"));
    CHECK(strstr(buf, "\"ipitch\":null"));
}

static void test_handback_reason_included(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = normal();
    t.out.mode = HOLD_HANDBACK;
    t.out.reason = HB_NOT_SEEN_OFF;
    CHECK(telem_json(&t, 0, buf, sizeof buf) > 0);
    CHECK(json_ok(buf));
    CHECK(strstr(buf, "\"why\":\"override was on at power-up"));
}

static void test_clamp_both_signs(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = normal();
    t.roll_deg = 1e30f; t.pitch_deg = -1e30f; t.i_roll = 99999.0f; t.i_pitch = 100000.0f;
    t.stall_s = -99999.5f;
    CHECK(telem_json(&t, 0, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"roll\":99999.00,"));
    CHECK(strstr(buf, "\"pitch\":-99999.00,"));
    CHECK(strstr(buf, "\"iroll\":99999.00,"));
    CHECK(strstr(buf, "\"ipitch\":99999.00,"));
    CHECK(strstr(buf, "\"stall\":-99999.00,"));
}

// The firmware's buffer is TELEM_JSON_MAX. If a sample ever didn't fit,
// telemetry would silently stop - so check the widest possible sample
// ("false" is longer than "true", the longest reason, every number at its
// widest).
static void test_worst_case_fits(void)
{
    char buf[4096];
    int worst = 0;
    for (int r = HB_NONE; r <= HB_STOPPED; r++) {
        telem_t t = {
            .uptime_ms = UINT32_MAX, .fc_link = false, .hold_allowed = false,
            .out = {.mode = HOLD_HANDBACK, .reason = (hold_reason_t)r, .send = false,
                    .rc_roll = UINT16_MAX, .rc_pitch = UINT16_MAX,
                    .target_roll = -1e30f, .target_pitch = -1e30f,
                    .rate_roll = -1e30f, .rate_pitch = -1e30f},
            .roll_deg = -1e30f, .pitch_deg = -1e30f, .i_roll = -1e30f, .i_pitch = -1e30f,
            .stall_s = -1e30f,
            .thr_us = UINT16_MAX, .yaw_us = UINT16_MAX, .ovr_us = UINT16_MAX,
            .stick_roll_us = UINT16_MAX, .stick_pitch_us = UINT16_MAX,
            .att_age_ms = INT32_MIN, .rc_age_ms = INT32_MIN, .loop_ms = UINT16_MAX,
            .timing = {.exec_us = {.n = 1, .max = UINT32_MAX}, .deadline_misses = UINT32_MAX},
            .link = {.overruns = UINT32_MAX},
            .boot_count = UINT32_MAX, .reset_reason = UINT8_MAX,
            .stopped = false, .tilt_deg = -1e30f, .load_on = false,
            .timing_load = {.exec_us = {.n = 1, .max = UINT32_MAX}, .deadline_misses = UINT32_MAX},
        };
        int n = telem_json(&t, UINT32_MAX, buf, sizeof buf);
        CHECK(n > 0);
        if (n > worst) worst = n;
    }
    printf("worst-case sample: %d bytes (buffer %d)\n", worst, TELEM_JSON_MAX);
    CHECK(worst + 1 <= TELEM_JSON_MAX);
    CHECK((worst + 1) * 125 / 100 <= TELEM_JSON_MAX);          // 25% headroom rule (docs/BUDGET.md)
}

// Too small a buffer: report failure, never hand out a cut-off object.
static void test_truncation_reported(void)
{
    char buf[64];
    telem_t t = normal();
    memset(buf, 'x', sizeof buf);
    CHECK(telem_json(&t, 0, buf, sizeof buf) == -1);
    CHECK(buf[0] == '\0');
    CHECK(telem_json(&t, 0, buf, 0) == -1);
}

// Every buffer size from 0 up to one short of what's needed must report -1,
// leave an empty string, and never write past the size it was given.
static void test_every_short_size_fails_cleanly(void)
{
    char full[TELEM_JSON_MAX];
    telem_t t = distinct();
    int n = telem_json(&t, 7, full, sizeof full);
    CHECK(n > 0);
    for (int size = 0; size <= n; size++) {                   // size == n: no room for the '\0'
        char buf[TELEM_JSON_MAX + 16];
        memset(buf, 'x', sizeof buf);
        CHECK(telem_json(&t, 7, buf, (size_t)size) == -1);
        if (size > 0) CHECK(buf[0] == '\0');
        for (size_t i = (size_t)size; i < sizeof buf; i++) {
            if (buf[i] != 'x') { CHECK(0 && "wrote past the end of the buffer"); break; }
        }
    }
    char exact[TELEM_JSON_MAX + 16];
    memset(exact, 'x', sizeof exact);
    CHECK(telem_json(&t, 7, exact, (size_t)n + 1) == n);     // exact fit works
    CHECK(!strcmp(exact, full) && exact[n + 1] == 'x');
}

static void test_null_arguments(void)
{
    char buf[TELEM_JSON_MAX];
    telem_t t = normal();
    CHECK(telem_json(&t, 7, NULL, 100) == -1);
    memset(buf, 'x', sizeof buf);
    CHECK(telem_json(NULL, 7, buf, sizeof buf) == -1);
    CHECK(buf[0] == '\0');
}

int main(void)
{
    test_normal_sample();
    test_exact_output();
    test_nan_and_inf_become_null();
    test_handback_reason_included();
    test_clamp_both_signs();
    test_worst_case_fits();
    test_truncation_reported();
    test_every_short_size_fails_cleanly();
    test_null_arguments();
    if (fails) {
        printf("%d check(s) failed\n", fails);
        return 1;
    }
    printf("all telemetry tests passed\n");
    return 0;
}

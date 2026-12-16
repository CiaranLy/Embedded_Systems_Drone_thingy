// PC unit tests for host/button commands (src/cmd.c). Run from the repo root:
//   gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_cmd.c src/cmd.c src/hold.c -lm -o test_cmd && ./test_cmd

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cmd.h"
#include "hold.h"
#include "hold_cfg.h"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)
#define NEAR(a, b) (fabsf((float)(a) - (float)(b)) <= 1e-5f)

static bool parse(const char *s, cmd_msg_t *m) { return cmd_parse(s, strlen(s), m); }

static void test_parse_good(void)
{
    cmd_msg_t m = {0};
    CHECK(parse("stop 1", &m) && m.type == CMD_STOP && m.id == 1);
    CHECK(parse("allow 4294967295", &m) && m.type == CMD_ALLOW && m.id == UINT32_MAX);
    CHECK(parse("tilt 7 25", &m) && m.type == CMD_TILT && m.id == 7 && m.value == 25);
    CHECK(parse("load 8 1", &m) && m.type == CMD_LOAD && m.id == 8 && m.value == 1);
    CHECK(parse("isr 9", &m) && m.type == CMD_ISR_TEST && m.id == 9);
    CHECK(parse("tilt 0 0", &m) && m.id == 0 && m.value == 0);
    CHECK(cmd_parse("stop 12garbage", 7, &m) && m.id == 12);      // len counts, not a NUL
}

static void test_parse_bad_leaves_output_alone(void)
{
    const char *bad[] = {"", "stop", "stop ", "stop x", "stop 1 ", "stop 1 2", " stop 1", "STOP 1", "stop  1",
                         "stopp 1", "stop -1", "stop 4294967296", "stop 99999999999999999999", "tilt 1",
                         "tilt 1 ", "tilt 1 -5", "tilt 1 2.5", "tilt 1 25 3", "load 1", "load 1 on", "isr", "isr 1 2", "go 1", "{\"cmd\":\"stop\"}",
                         "tilt 0000000000000000000000000001 5"};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        cmd_msg_t m = {.type = CMD_TILT, .id = 77, .value = 88};
        CHECK(!parse(bad[i], &m));
        CHECK(m.type == CMD_TILT && m.id == 77 && m.value == 88);
    }
    cmd_msg_t m;
    CHECK(!cmd_parse(NULL, 4, &m));
    CHECK(!cmd_parse("stop 1", 6, NULL));
    CHECK(!cmd_parse("stop\0001", 6, &m));
}

static void test_apply(void)
{
    cmd_state_t s;
    cmd_state_init(&s, 5.0f);
    CHECK(!s.stopped && NEAR(s.tilt_deg, 5.0f));
    const cmd_msg_t stop = {.type = CMD_STOP}, allow = {.type = CMD_ALLOW};
    CHECK(cmd_apply(&s, &stop) == CMD_RES_OK && s.stopped);
    CHECK(cmd_apply(&s, &stop) == CMD_RES_OK && s.stopped);
    cmd_msg_t tilt = {.type = CMD_TILT, .value = 25};
    CHECK(cmd_apply(&s, &tilt) == CMD_RES_OK && NEAR(s.tilt_deg, 2.5f) && s.stopped);   // doesn't un-stop
    CHECK(cmd_apply(&s, &allow) == CMD_RES_OK && !s.stopped && NEAR(s.tilt_deg, 2.5f));
    tilt.value = 50;                                    // the shipped limit itself is fine
    CHECK(cmd_apply(&s, &tilt) == CMD_RES_OK && NEAR(s.tilt_deg, 5.0f));
    const uint32_t over[] = {51, 900, UINT32_MAX};            // never above the shipped tuning
    for (unsigned i = 0; i < 3; i++) {
        tilt.value = over[i];
        CHECK(cmd_apply(&s, &tilt) == CMD_RES_RANGE && NEAR(s.tilt_deg, 5.0f));
    }
    cmd_msg_t load = {.type = CMD_LOAD, .value = 1};          // never touches the hold
    CHECK(cmd_apply(&s, &load) == CMD_RES_OK && !s.stopped && NEAR(s.tilt_deg, 5.0f));
    load.value = 2;
    CHECK(cmd_apply(&s, &load) == CMD_RES_RANGE);
    const cmd_msg_t isr = {.type = CMD_ISR_TEST};              // not the control task's business
    CHECK(cmd_apply(&s, &isr) == CMD_RES_BAD && !s.stopped);
    const cmd_msg_t odd = {.type = (cmd_type_t)99};
    CHECK(cmd_apply(&s, &odd) == CMD_RES_BAD && !s.stopped);
}

// Every tilt a command can set gives a configuration the controller accepts.
static void test_every_tilt_is_a_valid_config(void)
{
    for (uint32_t t = 0; t <= 60; t++) {
        cmd_state_t s;
        cmd_state_init(&s, HOLD_CFG.max_pitch_stick_deg);
        const cmd_msg_t m = {.type = CMD_TILT, .value = t};
        (void)cmd_apply(&s, &m);
        hold_cfg_t c = HOLD_CFG;
        c.max_pitch_stick_deg = s.tilt_deg;
        CHECK(hold_cfg_valid(&c) && s.tilt_deg <= HOLD_CFG.max_pitch_stick_deg);
    }
}

static void test_reply_json(void)
{
    char b[CMD_JSON_MAX];
    cmd_reply_t r = {.type = CMD_TILT, .src = CMD_SRC_PAGE, .id = 7, .result = CMD_RES_OK,
                     .stopped = false, .tilt_deg = 2.5f, .latency_us = 18250};
    const char *want = "{\"ack\":7,\"cmd\":\"tilt\",\"src\":\"page\",\"res\":\"ok\",\"stopped\":false,"
                       "\"tilt\":2.50,\"us\":18250}";
    CHECK(cmd_reply_json(&r, b, sizeof b) == (int)strlen(want) && !strcmp(b, want));
    r.type = CMD_ALLOW; r.src = CMD_SRC_BUTTON; r.result = CMD_RES_RANGE; r.stopped = true;
    r.id = UINT32_MAX; r.latency_us = UINT32_MAX; r.tilt_deg = -99999.0f;       // widest
    const int n = cmd_reply_json(&r, b, sizeof b);
    CHECK(n > 0 && (unsigned)(n + 1) * 125U / 100U <= CMD_JSON_MAX);
    CHECK(strstr(b, "\"src\":\"button\",\"res\":\"range\",\"stopped\":true"));
    for (size_t size = 1; size <= (size_t)n; size++) CHECK(cmd_reply_json(&r, b, size) == -1 && b[0] == '\0');
    CHECK(cmd_reply_json(&r, b, (size_t)n + 1U) == n);
    CHECK(cmd_reply_json(NULL, b, sizeof b) == -1 && cmd_reply_json(&r, NULL, 5) == -1 && cmd_reply_json(&r, b, 0) == -1);
}

int main(void)
{
    test_parse_good();
    test_parse_bad_leaves_output_alone();
    test_apply();
    test_every_tilt_is_a_valid_config();
    test_reply_json();
    if (fails) { printf("%d check(s) failed\n", fails); return 1; }
    printf("all command tests passed\n");
    return 0;
}

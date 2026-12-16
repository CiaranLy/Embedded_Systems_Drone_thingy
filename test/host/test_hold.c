// PC unit tests for the hold controller (src/hold.c). Run from the repo root:
//   gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_hold.c src/hold.c -lm -o test_hold && ./test_hold
// (CI adds -fsanitize=address,undefined; see .github/workflows/build.yml.)

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hold.h"
#include "hold_cfg.h"       // the shipped tuning, not a copy

// Exact float comparisons are deliberate here (e.g. "no rotation at all" is
// exactly 0.0f), so -Wfloat-equal is off for this file only.
#pragma GCC diagnostic ignored "-Wfloat-equal"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)
#define NEAR(a, b, tol) (fabsf((float)(a) - (float)(b)) <= (tol))

// What Betaflight would do with a stick value: rotate at this rate (deg/s).
static float bf_rate(uint16_t us) { return hold_rate_from_stick(&HOLD_CFG, ((float)us - 1500.0f) / 500.0f); }

// Healthy inputs: everything fresh, sticks centred, hovering throttle.
static hold_in_t base(bool override_on)
{
    hold_in_t in = {
        .hold_allowed = true,
        .override_on = override_on, .rc_fresh = true, .att_fresh = true,
        .roll_deg = 0.0f, .pitch_deg = 0.0f,
        .roll_us = 1500, .pitch_us = 1500, .thr_us = 1400, .yaw_us = 1500,
        .dt_s = 0.04f,
    };
    return in;
}

// A controller that has seen the switch off once and is now levelling.
static hold_state_t engaged(void)
{
    hold_state_t st; hold_init(&st);
    hold_in_t off = base(false), on = base(true);
    hold_step(&HOLD_CFG, &st, &off);
    hold_step(&HOLD_CFG, &st, &on);
    return st;
}

static void test_stick_norm(void)
{
    CHECK(hold_stick_norm(1500, 0.05f) == 0.0f);
    CHECK(hold_stick_norm(1520, 0.05f) == 0.0f);         // inside deadband
    CHECK(NEAR(hold_stick_norm(2000, 0.05f), 1.0f, 1e-6f));
    CHECK(NEAR(hold_stick_norm(1000, 0.05f), -1.0f, 1e-6f));
    CHECK(hold_stick_norm(0, 0.05f) == 0.0f);             // channel missing
    CHECK(hold_stick_norm(2500, 0.05f) == 0.0f);          // garbage
}

// Curve points around the deadband edge and mid-travel.
static void test_stick_norm_shape(void)
{
    CHECK(hold_stick_norm(1524, 0.05f) == 0.0f);
    CHECK(hold_stick_norm(1476, 0.05f) == 0.0f);
    CHECK(hold_stick_norm(1526, 0.05f) > 0.0f && hold_stick_norm(1526, 0.05f) < 0.003f);
    CHECK(hold_stick_norm(1474, 0.05f) < 0.0f && hold_stick_norm(1474, 0.05f) > -0.003f);
    CHECK(NEAR(hold_stick_norm(1750, 0.05f), 0.45f / 0.95f, 1e-5f));
    CHECK(NEAR(hold_stick_norm(1250, 0.05f), -0.45f / 0.95f, 1e-5f));
    CHECK(NEAR(hold_stick_norm(1750, 0.0f), 0.5f, 1e-6f));     // no deadband
}

static void test_ch_valid_bounds(void)
{
    CHECK(!hold_ch_valid(0));
    CHECK(!hold_ch_valid(799));
    CHECK(hold_ch_valid(800));
    CHECK(hold_ch_valid(2200));
    CHECK(!hold_ch_valid(2201));
    CHECK(!hold_ch_valid(65535));
    CHECK(hold_stick_norm(799, 0.05f) == 0.0f);
    CHECK(NEAR(hold_stick_norm(800, 0.05f), -1.0f, 1e-6f));    // valid, clamped to full
    CHECK(NEAR(hold_stick_norm(2200, 0.05f), 1.0f, 1e-6f));
    CHECK(hold_stick_norm(2201, 0.05f) == 0.0f);
}

static void test_rates_curve_matches_betaflight(void)
{
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, 0.0f), 0.0f, 1e-6f));
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, 1.0f), 670.0f, 1e-3f));    // max rate
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, -1.0f), -670.0f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, 0.1f), 70 * 0.1f + 600 * 0.01f, 1e-3f));
    const float rates[] = {0.5f, 5, 13, 30, 60, -7, -45, 400};
    for (unsigned i = 0; i < sizeof rates / sizeof rates[0]; i++) {
        float x = hold_stick_from_rate(&HOLD_CFG, rates[i]);
        CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, x), rates[i], 0.01f));
    }
}

// Rates curve against numbers worked out by hand (not by the code under test).
static void test_rates_curve_other_profiles(void)
{
    hold_cfg_t c = HOLD_CFG;
    c.rate_expo = 0.5f;
    // x=0.5: 0.5*70 + 600 * 0.5*(0.5^5*0.5 + 0.5*0.5) = 35 + 79.6875
    CHECK(NEAR(hold_rate_from_stick(&c, 0.5f), 114.6875f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&c, -0.5f), -114.6875f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&c, 1.0f), 670.0f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&c, hold_stick_from_rate(&c, 40.0f)), 40.0f, 0.01f));
    c.rate_expo = 1.0f;                                       // x=0.5: 35 + 600*0.5*0.03125
    CHECK(NEAR(hold_rate_from_stick(&c, 0.5f), 44.375f, 1e-3f));
    // expo 0, x=0.5: 35 + 600*0.25
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, 0.5f), 185.0f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, -0.5f), -185.0f, 1e-3f));
    // Input beyond the stick's travel is clamped.
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, 2.0f), 670.0f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&HOLD_CFG, -3.0f), -670.0f, 1e-3f));
    // Demand beyond the curve saturates at full stick.
    CHECK(NEAR(hold_stick_from_rate(&HOLD_CFG, 670.0f), 1.0f, 0.0f));
    CHECK(NEAR(hold_stick_from_rate(&HOLD_CFG, 1e6f), 1.0f, 0.0f));
    CHECK(NEAR(hold_stick_from_rate(&HOLD_CFG, -1e6f), -1.0f, 0.0f));
    CHECK(fabsf(hold_stick_from_rate(&HOLD_CFG, 0.0f)) < 1e-6f);
    // srate below rc_rate: Betaflight treats the curve as linear at rc_rate.
    c = HOLD_CFG; c.rate_center_dps = 200.0f; c.rate_max_dps = 100.0f;
    CHECK(NEAR(hold_rate_from_stick(&c, 1.0f), 200.0f, 1e-3f));
    CHECK(NEAR(hold_rate_from_stick(&c, 0.5f), 100.0f, 1e-3f));
}

// Stick output against the closed-form inverse for expo 0:
// 70x + 600x^2 = r  ->  x = (-70 + sqrt(4900 + 2400 r)) / 1200.
static void test_rc_output_matches_closed_form(void)
{
    hold_cfg_t c = HOLD_CFG; c.ki = 0.0f;
    for (int k = -600; k <= 600; k++) {
        float r = (float)k / 10.0f;                           // -60..60 deg/s
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_deg = -r / 3.0f;
        hold_out_t o = hold_step(&c, &st, &in);
        double x = (-70.0 + sqrt(4900.0 + 2400.0 * fabs((double)r))) / 1200.0;
        double us = 1500.0 + (r < 0 ? -500.0 : 500.0) * x;
        CHECK(fabs((double)o.rc_roll - us) <= 0.51);          // rounded to nearest us
        CHECK(o.rc_pitch == 1500);
    }
}

static void test_init_state(void)
{
    hold_state_t st;
    memset(&st, 0xA5, sizeof st);                             // garbage in every field
    hold_init(&st);
    CHECK(st.mode == HOLD_STANDBY && st.reason == HB_NONE && !st.seen_off);
    CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f && st.stall_s == 0.0f);
    CHECK(!st.stall_running && st.stall_ref_deg == 0.0f);
}

static void test_standby_passes_sticks_through(void)
{
    hold_state_t st; hold_init(&st);
    hold_in_t in = base(false);
    in.roll_us = 1234; in.pitch_us = 1777;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_STANDBY && o.send);
    CHECK(o.rc_roll == 1234 && o.rc_pitch == 1777);
}

static void test_passthrough_is_clamped(void)
{
    hold_state_t st; hold_init(&st);
    hold_in_t in = base(false);
    in.roll_us = 900; in.pitch_us = 2150;                     // valid, outside 1000..2000
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.send && o.rc_roll == 1000 && o.rc_pitch == 2000);
    in.roll_us = 2200; in.pitch_us = 800;
    o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.send && o.rc_roll == 2000 && o.rc_pitch == 1000);
}

// ---- Hold not allowed (old Betaflight, version unreadable, bad tuning) ------
// Old Betaflight keeps the last MSP value forever, so if the ESP32 sent even
// the pilot's own sticks and then died, roll/pitch would freeze. It must
// send nothing at all, whatever the switch and sticks do.
static void test_not_allowed_sends_nothing(void)
{
    hold_state_t st; hold_init(&st);
    for (int k = 0; k < 4; k++) {
        hold_in_t in = base((k & 1) != 0);
        in.hold_allowed = false;
        in.roll_us = 1600; in.pitch_us = 1400;
        if (k >= 2) { in.roll_us = 2000; in.roll_deg = 20.0f; }
        for (int i = 0; i < 50; i++) {
            hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
            CHECK(o.mode == HOLD_STANDBY && o.reason == HB_NONE);
            CHECK(!o.send);
            CHECK(o.rate_roll == 0.0f && o.rate_pitch == 0.0f);
        }
        CHECK(!st.seen_off);                                  // switch off never arms it
    }
}

// Even a controller that was already engaged drops straight to silence.
static void test_not_allowed_overrides_engaged(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = 5.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    in.hold_allowed = false;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_STANDBY && !o.send);
    CHECK(st.i_roll == 0.0f && st.stall_s == 0.0f && !st.stall_running);
}

static void test_level_and_centred_sends_no_rotation(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_ACTIVE && o.send);
    CHECK(o.rc_roll == 1500 && o.rc_pitch == 1500);
}

static void test_corrects_towards_level(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = -3.0f; in.pitch_deg = 2.0f;             // airborne (thr 1400)
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(o.rate_roll, 9.12f, 1e-4f));               // 3/s * 3 deg + 1 * 3 deg * 0.04 s
    CHECK(NEAR(o.rate_pitch, -6.08f, 1e-4f));             // 3/s * -2 deg + 1 * -2 deg * 0.04 s
    CHECK(o.rc_roll > 1500 && o.rc_pitch < 1500);
    CHECK(NEAR(bf_rate(o.rc_roll), 9.12f, 0.5f));         // Betaflight turns it back into ~9 deg/s
    CHECK(NEAR(bf_rate(o.rc_pitch), -6.08f, 0.5f));
}

static void test_pitch_stick_is_small_tilt_roll_ignored(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.pitch_us = 1940;                                   // 88%, just short of "full"
    in.roll_us = 1900;                                    // roll stick: ignored
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_ACTIVE);
    CHECK(o.target_pitch > 4.3f && o.target_pitch < 4.5f);
    CHECK(o.rate_pitch > 0 && o.rc_pitch > 1500);
    CHECK(o.target_roll == 0.0f && o.rc_roll == 1500);
}

static void test_rate_is_capped(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = 80.0f;                                  // way off: would be 240 deg/s
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(o.rate_roll, -60.0f, 1e-4f));
    CHECK(NEAR(bf_rate(o.rc_roll), -60.0f, 1.5f));
}

static void test_rate_cap_both_axes_both_signs(void)
{
    const float off[] = {80.0f, -80.0f};
    for (int k = 0; k < 2; k++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_deg = off[k]; in.pitch_deg = -off[k];
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        float want = off[k] > 0 ? -60.0f : 60.0f;
        CHECK(NEAR(o.rate_roll, want, 0.0f) && NEAR(o.rate_pitch, -want, 0.0f));
        CHECK(NEAR(bf_rate(o.rc_roll), want, 1.5f) && NEAR(bf_rate(o.rc_pitch), -want, 1.5f));
    }
}

static void test_integral_limits_and_ground_freeze(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.thr_us = 1000;                                     // on the ground
    in.pitch_deg = 3.0f;
    for (int i = 0; i < 500; i++) hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.i_pitch == 0.0f);                            // no wind-up on the ground
    in.thr_us = 1400;                                     // airborne
    for (int i = 0; i < 2000; i++) hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(st.i_pitch, -15.0f, 1e-4f));               // capped
    hold_in_t off = base(false);
    hold_step(&HOLD_CFG, &st, &off);
    CHECK(st.i_pitch == 0.0f);                            // cleared when not levelling
}

static void test_integral_clamp_both_axes_both_signs(void)
{
    const float lean[] = {3.0f, -3.0f};                       // == stall_err: watchdog stays quiet
    for (int k = 0; k < 2; k++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_deg = lean[k]; in.pitch_deg = lean[k];
        for (int i = 0; i < 2000; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
        CHECK(NEAR(st.i_roll, -5.0f * lean[k], 1e-4f));       // +/-15
        CHECK(NEAR(st.i_pitch, -5.0f * lean[k], 1e-4f));
    }
}

// Outside i_zone the integral must not move at all.
static void test_integral_frozen_outside_zone(void)
{
    const float errs[] = {10.0f, -10.0f, 5.0f, -5.0f};        // 5.0 == i_zone: still frozen
    for (int k = 0; k < 4; k++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_deg = errs[k]; in.pitch_deg = -errs[k];
        for (int i = 0; i < 10; i++) hold_step(&HOLD_CFG, &st, &in);
        CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f);
    }
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = -4.9f; in.pitch_deg = 4.9f;
    hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(st.i_roll, 0.196f, 1e-4f) && NEAR(st.i_pitch, -0.196f, 1e-4f));
}

// The integral stops building once kp*err + i reaches max_rate. With the
// shipped numbers (3*5 + 15 < 60) that can't happen, so use a tighter cap.
static void test_integral_frozen_while_demand_capped(void)
{
    hold_cfg_t c = HOLD_CFG;
    c.max_rate_dps = 10.0f;
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = -4.0f; in.pitch_deg = 4.0f;                 // kp*err = 12 >= 10
    for (int i = 0; i < 20; i++) hold_step(&c, &st, &in);
    CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f);

    st = engaged(); in = base(true);
    in.roll_deg = -3.0f; in.pitch_deg = 3.0f;                 // 9 + i builds until it reaches 10
    for (int i = 0; i < 200; i++) hold_step(&c, &st, &in);
    CHECK(NEAR(st.i_roll, 1.08f, 0.001f) && NEAR(st.i_pitch, -1.08f, 0.001f));

    // Exactly at the cap (kp*err == max_rate) counts as capped: frozen.
    c = HOLD_CFG; c.kp = 2.0f; c.max_rate_dps = 8.0f;
    st = engaged(); in = base(true);
    in.roll_deg = -4.0f; in.pitch_deg = 4.0f;                 // 2 * 4 = 8
    hold_step(&c, &st, &in);
    CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f);
}

static void test_integral_uses_dt(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = -2.0f; in.pitch_deg = 2.0f; in.dt_s = 0.1f;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(st.i_roll, 0.2f, 1e-5f) && NEAR(st.i_pitch, -0.2f, 1e-5f));
    CHECK(NEAR(o.rate_roll, 6.2f, 1e-4f) && NEAR(o.rate_pitch, -6.2f, 1e-4f));
}

static void test_full_input_hands_back_and_latches(void)
{
    const struct { int axis; uint16_t us; hold_reason_t why; } cases[] = {
        {0, 2000, HB_FULL_ROLL}, {0, 1000, HB_FULL_ROLL},
        {1, 1960, HB_FULL_PITCH}, {1, 1040, HB_FULL_PITCH},
        {2, 2000, HB_FULL_YAW}, {2, 1000, HB_FULL_YAW},
        {3, 1990, HB_FULL_THROTTLE},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_us = 1600; in.pitch_us = 1400;            // off-centre, so pass-through shows
        uint16_t *ch[] = {&in.roll_us, &in.pitch_us, &in.yaw_us, &in.thr_us};
        *ch[cases[i].axis] = cases[i].us;
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        CHECK(o.mode == HOLD_HANDBACK && o.reason == cases[i].why);
        CHECK(o.send && o.rc_roll == in.roll_us && o.rc_pitch == in.pitch_us);

        hold_in_t centred = base(true);
        CHECK(hold_step(&HOLD_CFG, &st, &centred).mode == HOLD_HANDBACK);   // latched
        hold_in_t off = base(false);
        CHECK(hold_step(&HOLD_CFG, &st, &off).mode == HOLD_STANDBY);
        CHECK(hold_step(&HOLD_CFG, &st, &centred).mode == HOLD_ACTIVE);     // re-armed by switch
    }
}

static hold_mode_t mode_with(int axis, uint16_t us)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    uint16_t *ch[] = {&in.roll_us, &in.pitch_us, &in.yaw_us, &in.thr_us};
    *ch[axis] = us;
    return hold_step(&HOLD_CFG, &st, &in).mode;
}

// full_stick = 0.9 -> exactly 1950 / 1050 us is "full", 1949 / 1051 is not.
static void test_full_stick_boundary(void)
{
    for (int axis = 0; axis < 3; axis++) {
        CHECK(mode_with(axis, 1949) == HOLD_ACTIVE);
        CHECK(mode_with(axis, 1950) == HOLD_HANDBACK);
        CHECK(mode_with(axis, 1051) == HOLD_ACTIVE);
        CHECK(mode_with(axis, 1050) == HOLD_HANDBACK);
        CHECK(mode_with(axis, 2200) == HOLD_HANDBACK);        // valid but beyond travel
        CHECK(mode_with(axis, 800) == HOLD_HANDBACK);
    }
    CHECK(mode_with(3, 1949) == HOLD_ACTIVE);
    CHECK(mode_with(3, 1950) == HOLD_HANDBACK);
    CHECK(mode_with(3, 2200) == HOLD_HANDBACK);
    CHECK(mode_with(3, 1050) == HOLD_ACTIVE);                 // throttle down is never full input
    CHECK(mode_with(3, 800) == HOLD_ACTIVE);
}

// Two axes at full at once: roll is reported first, then pitch, then yaw.
static void test_full_input_reason_order(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.pitch_us = 2000; in.yaw_us = 1000; in.thr_us = 2000;
    CHECK(hold_step(&HOLD_CFG, &st, &in).reason == HB_FULL_PITCH);
    st = engaged(); in = base(true);
    in.yaw_us = 1000; in.thr_us = 2000;
    CHECK(hold_step(&HOLD_CFG, &st, &in).reason == HB_FULL_YAW);
}

static void test_low_throttle_is_not_full_input(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.thr_us = 1000;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
}

static void test_airborne_boundary(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.pitch_deg = 3.0f;
    in.thr_us = 1150;
    CHECK(hold_step(&HOLD_CFG, &st, &in).rate_pitch == 0.0f);
    in.thr_us = 1151;
    CHECK(NEAR(hold_step(&HOLD_CFG, &st, &in).rate_pitch, -9.12f, 0.001f));
}

static void test_data_loss(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_us = 1600; in.pitch_us = 1400;
    in.att_fresh = false;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_ATTITUDE);
    CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);

    st = engaged(); in = base(true); in.rc_fresh = false;
    o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_RC && !o.send);

    st = engaged(); in = base(true); in.pitch_us = 0;     // radio mixer missing
    o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_RC && !o.send);
}

// Every one of the four pilot channels, at every kind of invalid value.
static void test_each_missing_channel_hands_back(void)
{
    const uint16_t bad[] = {0, 799, 2201, 65535};
    for (int axis = 0; axis < 4; axis++) {
        for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
            hold_state_t st = engaged();
            hold_in_t in = base(true);
            in.roll_us = 1600; in.pitch_us = 1400;
            in.roll_deg = 2.0f;                               // ACTIVE would not send 1600/1400
            uint16_t *ch[] = {&in.roll_us, &in.pitch_us, &in.yaw_us, &in.thr_us};
            *ch[axis] = bad[k];
            hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
            CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_RC);
            if (axis <= 1) {
                CHECK(!o.send);                               // can't see the pilot's sticks
            } else {
                CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);
            }
            CHECK(o.rate_roll == 0.0f && o.rate_pitch == 0.0f);
        }
    }
}

// Attitude that isn't a number (bad frame, maths upstream) is no attitude:
// hand back, and never engage on it.
static void test_non_finite_attitude_hands_back(void)
{
    const float bad[] = {NAN, INFINITY, -INFINITY};
    for (int axis = 0; axis < 2; axis++) {
        for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
            hold_state_t st = engaged();
            hold_in_t in = base(true);
            in.roll_us = 1600; in.pitch_us = 1400;
            if (axis == 0) { in.roll_deg = bad[k]; } else { in.pitch_deg = bad[k]; }
            hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
            CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_ATTITUDE);
            CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);   // pilot's sticks
            CHECK(isfinite(st.i_roll) && isfinite(st.i_pitch));

            hold_state_t fresh; hold_init(&fresh);              // switched on with bad data
            hold_in_t off = base(false);
            hold_step(&HOLD_CFG, &fresh, &off);
            CHECK(hold_step(&HOLD_CFG, &fresh, &in).mode == HOLD_HANDBACK);
        }
    }
}

// A loop period the integral and the stall timer can't use: hand back rather
// than silently integrating garbage or never timing out.
static void test_bad_dt_hands_back(void)
{
    const float bad[] = {NAN, INFINITY, -INFINITY, 0.0f, -0.04f, 1.0001f, 5.0f};
    for (unsigned k = 0; k < sizeof bad / sizeof bad[0]; k++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.roll_deg = 2.0f;
        in.dt_s = bad[k];
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_ATTITUDE);
        CHECK(st.i_roll == 0.0f && st.stall_s == 0.0f);
    }
    hold_state_t st = engaged();                              // 1 s is still accepted
    hold_in_t in = base(true);
    in.dt_s = 1.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
}

// main.c starts with ovr = 0 (override "off") before any MSP_RC has arrived.
// That must NOT count as "seen off".
static void test_stale_off_does_not_arm(void)
{
    hold_state_t st; hold_init(&st);
    hold_in_t off = base(false); off.rc_fresh = false;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &off);
    CHECK(o.mode == HOLD_STANDBY && !o.send);
    CHECK(!st.seen_off);
    hold_in_t on = base(true);
    o = hold_step(&HOLD_CFG, &st, &on);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_SEEN_OFF);
}

static void test_no_engage_after_reset_until_switch_cycled(void)
{
    hold_state_t st; hold_init(&st);
    hold_in_t on = base(true), off = base(false);
    on.roll_us = 1600; on.pitch_us = 1400;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &on);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_SEEN_OFF);
    CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);
    hold_step(&HOLD_CFG, &st, &off);
    CHECK(hold_step(&HOLD_CFG, &st, &on).mode == HOLD_ACTIVE);
}

static void test_reason_latched_then_cleared(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_us = 2000;
    CHECK(hold_step(&HOLD_CFG, &st, &in).reason == HB_FULL_ROLL);
    in = base(true); in.att_fresh = false;                    // a second, different cause
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_FULL_ROLL);   // first cause kept
    in = base(true); in.rc_fresh = false;
    o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_FULL_ROLL && !o.send);
    hold_in_t off = base(false);
    o = hold_step(&HOLD_CFG, &st, &off);
    CHECK(o.mode == HOLD_STANDBY && o.reason == HB_NONE && st.reason == HB_NONE);
}

static void test_leaving_active_clears_state(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_deg = -2.0f; in.pitch_deg = 2.0f;
    for (int i = 0; i < 50; i++) hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.i_roll > 3.0f && st.i_pitch < -3.0f);
    in.att_fresh = false;
    hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f);

    st = engaged(); in = base(true); in.roll_deg = 10.0f;
    for (int i = 0; i < 10; i++) hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.stall_s > 0.3f);
    hold_in_t off = base(false);
    hold_step(&HOLD_CFG, &st, &off);
    CHECK(st.stall_s == 0.0f && !st.stall_running);
}

// Closed loop: Betaflight's acro loop rotates the drone at the rate the stick
// asks for, 80 ms after we ask (2 loop periods of MSP delay), plus a steady
// 4 deg/s drift (off-centre battery, wind). Starts 10 deg off level.
static float sim(uint16_t pitch_stick_us, float seconds, float *max_late_err, float *final_err_roll)
{
    hold_state_t st = engaged();
    float roll = 10.0f, pitch = -8.0f, dt = 0.04f;
    uint16_t qr[2] = {1500, 1500}, qp[2] = {1500, 1500};
    int n = (int)(seconds / dt);
    *max_late_err = 0;
    for (int i = 0; i < n; i++) {
        hold_in_t in = base(true);
        in.roll_deg = roll; in.pitch_deg = pitch; in.pitch_us = pitch_stick_us;
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        CHECK(o.mode == HOLD_ACTIVE);                     // watchdog must not fire in flight
        roll += (bf_rate(qr[0]) + 4.0f) * dt;
        pitch += (bf_rate(qp[0]) - 4.0f) * dt;
        qr[0] = qr[1]; qr[1] = o.rc_roll;
        qp[0] = qp[1]; qp[1] = o.rc_pitch;
        if (i > n - 250) {                                // last 10 s
            float tgt = o.target_pitch;
            float e = fabsf(roll) > fabsf(pitch - tgt) ? fabsf(roll) : fabsf(pitch - tgt);
            if (e > *max_late_err) *max_late_err = e;
        }
    }
    *final_err_roll = roll;
    return pitch;
}

static void test_closed_loop_levels_and_tilts(void)
{
    float late, roll;
    float pitch = sim(1500, 30, &late, &roll);
    CHECK(NEAR(pitch, 0.0f, 0.2f));
    CHECK(NEAR(roll, 0.0f, 0.2f));
    CHECK(late < 0.3f);                                   // settled, no oscillation

    pitch = sim(1940, 30, &late, &roll);                  // 88% pitch stick -> ~4.4 deg
    CHECK(NEAR(pitch, 4.37f, 0.2f));
    CHECK(late < 0.3f);
}

// ---- Scenarios from the bench video: motors locking at full power ----------

// On the ground (throttle at the bottom) nothing the ESP32 sees - a tilted
// floor, an off accelerometer, the pilot holding the pitch stick - may turn
// into a rotation request: a drone that can't rotate lets Betaflight's rate
// loop wind up to full power and stay there.
static void test_ground_never_requests_rotation(void)
{
    hold_state_t st = engaged();
    for (int k = 0; k < 4; k++) {
        hold_in_t in = base(true);
        in.thr_us = (uint16_t[]){988, 1000, 1100, 1150}[k];
        in.roll_deg = 6.0f; in.pitch_deg = -5.5f;         // floor / accel offset
        in.pitch_us = 1880;                                // pilot holding pitch forward
        for (int i = 0; i < 250; i++) {                    // 10 s
            hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
            CHECK(o.mode == HOLD_ACTIVE);
            CHECK(o.rc_roll == 1500 && o.rc_pitch == 1500);
            CHECK(o.rate_roll == 0.0f && o.rate_pitch == 0.0f);
        }
        CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f);
    }
}

static void test_ground_clears_integral_and_stall(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.pitch_deg = 2.0f; in.roll_deg = -2.0f;
    for (int i = 0; i < 50; i++) hold_step(&HOLD_CFG, &st, &in);
    CHECK(NEAR(st.i_pitch, -4.0f, 0.01f) && NEAR(st.i_roll, 4.0f, 0.01f));
    in.thr_us = 1100;                                         // touch down
    hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.i_pitch == 0.0f && st.i_roll == 0.0f);

    st = engaged(); in = base(true); in.roll_deg = 30.0f;
    for (int i = 0; i < 30; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);   // 1.2 s stalled
    CHECK(st.stall_s > 1.0f);
    in.thr_us = 1100;
    hold_step(&HOLD_CFG, &st, &in);
    CHECK(st.stall_s == 0.0f && !st.stall_running);
    in.thr_us = 1400;
    for (int i = 0; i < 30; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);   // a fresh 1.5 s
}

// Throttle up but the drone can't rotate (held, stuck, props off): the stall
// watchdog must hand back after stall_timeout_s.
static void test_stuck_drone_hands_back(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_us = 1600; in.pitch_us = 1400;
    in.roll_deg = 30.0f;                                  // frozen 30 deg off
    int steps = 0;
    hold_out_t o;
    do {
        o = hold_step(&HOLD_CFG, &st, &in);
        steps++;
    } while (o.mode == HOLD_ACTIVE && steps < 200);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_RESPONDING);
    CHECK(steps == 38);                                   // 38 * 0.04 = 1.52 s: first step >= 1.5 s
    CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);   // pilot's sticks
    // Latched: still handed back even once the drone is level again.
    in.roll_deg = 0.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_HANDBACK);
}

// Exact watchdog timing with numbers that are exact in binary.
static void test_stall_exact_timing_and_progress(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.dt_s = 0.5f; in.roll_deg = 10.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 0.5
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 1.0
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);                 // 1.5 == timeout -> hand back
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_RESPONDING);
    CHECK(o.rate_roll == 0.0f && o.rate_pitch == 0.0f);
    CHECK(st.i_roll == 0.0f && st.i_pitch == 0.0f && st.stall_s == 0.0f);

    // Exactly stall_progress_deg closer is NOT progress; more than that is.
    st = engaged(); in = base(true); in.dt_s = 0.5f;
    in.roll_deg = 10.0f; CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    in.roll_deg = 9.0f;  CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_HANDBACK);
    st = engaged(); in = base(true); in.dt_s = 0.5f;
    in.roll_deg = 10.0f; CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    in.roll_deg = 8.5f;  CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);   // window restarts
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_HANDBACK);

    // Error exactly stall_err_deg is not "off target".
    st = engaged(); in = base(true); in.dt_s = 0.5f; in.roll_deg = 3.0f;
    for (int i = 0; i < 10; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);

    // Pitch alone off target is watched just the same.
    st = engaged(); in = base(true); in.dt_s = 0.5f; in.pitch_deg = -10.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_HANDBACK);

    // Dropping back within stall_err_deg closes the window: the next
    // excursion gets a full 1.5 s again.
    st = engaged(); in = base(true); in.dt_s = 0.5f;
    in.roll_deg = 10.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 0.5
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 1.0
    in.roll_deg = 1.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // closed
    CHECK(!st.stall_running && st.stall_s == 0.0f);
    in.roll_deg = 10.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 0.5 again
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);     // 1.0
}

// The watchdog only counts time spent off target without progress.
static void test_watchdog_resets_when_demand_drops(void)
{
    hold_state_t st = engaged();
    hold_in_t far = base(true), near = base(true);
    far.roll_deg = 30.0f; near.roll_deg = 1.0f;
    for (int rep = 0; rep < 10; rep++) {                  // 10 x 1.2 s saturated
        for (int i = 0; i < 30; i++) CHECK(hold_step(&HOLD_CFG, &st, &far).mode == HOLD_ACTIVE);
        hold_step(&HOLD_CFG, &st, &near);
        st.i_roll = 0.0f;                                 // isolate the watchdog
    }
}

// A real upset in flight (50 deg) recovers at max rate in under 1.5 s:
// the watchdog must not hand back.
static void test_big_upset_recovers_without_handback(void)
{
    hold_state_t st = engaged();
    float roll = 50.0f, dt = 0.04f, lowest = 50.0f;
    uint16_t q[2] = {1500, 1500};
    for (int i = 0; i < 250; i++) {
        hold_in_t in = base(true);
        in.roll_deg = roll;
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        CHECK(o.mode == HOLD_ACTIVE);
        roll += bf_rate(q[0]) * dt;
        q[0] = q[1]; q[1] = o.rc_roll;
        if (roll < lowest) lowest = roll;
    }
    CHECK(NEAR(roll, 0.0f, 0.3f));
    CHECK(lowest > -2.0f);                                // overshoot past level under 2 deg
}

// If the drone ever turned the opposite way (wrong sign), the error grows,
// the demand saturates and the watchdog hands back within ~2 s.
static void test_wrong_sign_hands_back(void)
{
    hold_state_t st = engaged();
    float roll = 3.0f, dt = 0.04f, t = 0;
    uint16_t q[2] = {1500, 1500};
    hold_out_t o;
    do {
        hold_in_t in = base(true);
        in.roll_deg = roll;
        o = hold_step(&HOLD_CFG, &st, &in);
        roll -= bf_rate(q[0]) * dt;                       // reversed
        q[0] = q[1]; q[1] = o.rc_roll;
        t += dt;
    } while (o.mode == HOLD_ACTIVE && t < 10.0f);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_RESPONDING);
    CHECK(t < 2.5f);
}

// Takeoff: levelling starts only once the throttle is up, from a clean state.
static void test_takeoff_starts_clean(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.thr_us = 1000; in.pitch_deg = -5.0f;
    for (int i = 0; i < 100; i++) hold_step(&HOLD_CFG, &st, &in);
    in.thr_us = 1300;                                     // lift-off
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_ACTIVE);
    CHECK(NEAR(o.rate_pitch, 15.0f, 0.3f));               // P only, nothing stored up
}

// The exact bench case from the video: throttle at half (so "airborne"), drone
// sitting still on the table reading 6 deg nose-up. The request (~18 deg/s +
// integral) is well under the 60 deg/s cap, so a max-rate check never fires;
// the stall watchdog must hand back within ~1.5 s.
static void test_table_with_throttle_up_hands_back(void)
{
    const float tilts[][2] = {{0, 6.0f}, {0, -6.0f}, {5.0f, 0}, {-3.5f, 0}, {4.0f, -4.0f}};
    for (unsigned k = 0; k < sizeof tilts / sizeof tilts[0]; k++) {
        hold_state_t st = engaged();
        hold_in_t in = base(true);
        in.thr_us = 1500;                                 // throttle half way
        in.roll_deg = tilts[k][0]; in.pitch_deg = tilts[k][1];
        float t = 0, worst = 0;
        hold_out_t o;
        do {
            o = hold_step(&HOLD_CFG, &st, &in);
            if (fabsf(o.rate_roll) > worst) worst = fabsf(o.rate_roll);
            if (fabsf(o.rate_pitch) > worst) worst = fabsf(o.rate_pitch);
            t += in.dt_s;
        } while (o.mode == HOLD_ACTIVE && t < 10.0f);
        CHECK(worst < HOLD_CFG.max_rate_dps);             // never saturated...
        CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NOT_RESPONDING);   // ...still caught
        CHECK(t < 1.7f);
    }
}

// Within 3 deg of target nothing is "stuck" (small offsets are left to the
// integral, and the pilot can't tell): no hand-back however long it lasts.
static void test_small_error_never_hands_back(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.pitch_deg = 2.9f;
    for (int i = 0; i < 1500; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);  // 60 s
}

// A slow but real recovery (gusty, heavy drone) keeps making progress, so it
// mustn't trip: drone follows at only a third of the requested rate.
static void test_sluggish_drone_still_levels(void)
{
    hold_state_t st = engaged();
    float pitch = 25.0f, dt = 0.04f;
    for (int i = 0; i < 500; i++) {
        hold_in_t in = base(true);
        in.pitch_deg = pitch;
        hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
        CHECK(o.mode == HOLD_ACTIVE);
        pitch += bf_rate(o.rc_pitch) / 3.0f * dt;
    }
    CHECK(NEAR(pitch, 0.0f, 0.5f));
}

// ---- Stop command (page or button) -------------------------------------------

static void test_stop_hands_back_and_latches(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.roll_us = 1600; in.pitch_us = 1400; in.roll_deg = 2.0f;
    CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_ACTIVE);
    in.stopped = true;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_STOPPED);
    CHECK(o.send && o.rc_roll == 1600 && o.rc_pitch == 1400);     // pilot's sticks, at once
    CHECK(o.rate_roll == 0.0f && st.i_roll == 0.0f);
    in.stopped = false;                                       // "allow" must not re-engage by itself
    for (int i = 0; i < 100; i++) CHECK(hold_step(&HOLD_CFG, &st, &in).mode == HOLD_HANDBACK);
    hold_in_t off = base(false), on = base(true);
    CHECK(hold_step(&HOLD_CFG, &st, &off).mode == HOLD_STANDBY);
    CHECK(hold_step(&HOLD_CFG, &st, &on).mode == HOLD_ACTIVE);    // only the pilot's switch does
}

static void test_stop_blocks_the_switch(void)
{
    hold_state_t st = engaged();
    hold_in_t off = base(false), on = base(true);
    off.stopped = on.stopped = true;
    for (int i = 0; i < 5; i++) {
        hold_out_t o = hold_step(&HOLD_CFG, &st, &off);
        CHECK(o.mode == HOLD_STANDBY && o.send);
        o = hold_step(&HOLD_CFG, &st, &on);
        CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_STOPPED && o.send);
    }
}

// A stop never makes the ESP32 talk when it would otherwise stay silent.
static void test_stop_keeps_silence(void)
{
    hold_state_t st = engaged();
    hold_in_t in = base(true);
    in.stopped = true; in.rc_fresh = false;
    hold_out_t o = hold_step(&HOLD_CFG, &st, &in);
    CHECK(o.mode == HOLD_HANDBACK && o.reason == HB_NO_RC && !o.send);
    st = engaged(); in = base(true); in.stopped = true; in.hold_allowed = false;
    CHECK(!hold_step(&HOLD_CFG, &st, &in).send);
}

// ---- Configuration check ----------------------------------------------------

static bool valid_with(void (*edit)(hold_cfg_t *c, float v), float v)
{
    hold_cfg_t c = HOLD_CFG;
    edit(&c, v);
    return hold_cfg_valid(&c);
}

#define SETTER(field) static void set_##field(hold_cfg_t *c, float v) { c->field = v; }
SETTER(rate_center_dps) SETTER(rate_max_dps) SETTER(rate_expo) SETTER(kp) SETTER(ki)
SETTER(i_max_dps) SETTER(i_zone_deg) SETTER(max_rate_dps) SETTER(stall_err_deg)
SETTER(stall_progress_deg) SETTER(stall_timeout_s) SETTER(max_roll_stick_deg)
SETTER(max_pitch_stick_deg) SETTER(deadband) SETTER(full_stick)

static void test_cfg_valid(void)
{
    CHECK(hold_cfg_valid(&HOLD_CFG));                         // what ships is accepted
    CHECK(!hold_cfg_valid(NULL));

    void (*const all[])(hold_cfg_t *, float) = {
        set_rate_center_dps, set_rate_max_dps, set_rate_expo, set_kp, set_ki, set_i_max_dps,
        set_i_zone_deg, set_max_rate_dps, set_stall_err_deg, set_stall_progress_deg,
        set_stall_timeout_s, set_max_roll_stick_deg, set_max_pitch_stick_deg, set_deadband,
        set_full_stick,
    };
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) {   // every field: not a number
        CHECK(!valid_with(all[i], NAN));
        CHECK(!valid_with(all[i], INFINITY));
        CHECK(!valid_with(all[i], -INFINITY));
    }

    // 0 <= deadband < full_stick <= 1
    CHECK(valid_with(set_deadband, 0.0f));
    CHECK(!valid_with(set_deadband, -0.01f));
    CHECK(!valid_with(set_deadband, 0.9f));                   // == full_stick
    CHECK(valid_with(set_deadband, 0.89f));
    CHECK(valid_with(set_full_stick, 1.0f));
    CHECK(!valid_with(set_full_stick, 1.001f));
    CHECK(!valid_with(set_full_stick, 0.05f));                // == deadband
    // 0 < rate_center <= rate_max, 0 <= expo <= 1
    CHECK(!valid_with(set_rate_center_dps, 0.0f));
    CHECK(valid_with(set_rate_center_dps, 670.0f));
    CHECK(!valid_with(set_rate_center_dps, 671.0f));
    CHECK(valid_with(set_rate_expo, 0.0f));
    CHECK(valid_with(set_rate_expo, 1.0f));
    CHECK(!valid_with(set_rate_expo, -0.01f));
    CHECK(!valid_with(set_rate_expo, 1.01f));
    // 0 < max_rate <= rate_max
    CHECK(!valid_with(set_max_rate_dps, 0.0f));
    CHECK(valid_with(set_max_rate_dps, 670.0f));
    CHECK(!valid_with(set_max_rate_dps, 671.0f));
    CHECK(!valid_with(set_rate_max_dps, 59.0f));              // below max_rate (and centre)
    // kp > 0; ki, i_max, i_zone >= 0
    CHECK(!valid_with(set_kp, 0.0f));
    CHECK(valid_with(set_ki, 0.0f));
    CHECK(!valid_with(set_ki, -0.01f));
    CHECK(valid_with(set_i_max_dps, 0.0f));
    CHECK(!valid_with(set_i_max_dps, -0.01f));
    CHECK(valid_with(set_i_zone_deg, 0.0f));
    CHECK(!valid_with(set_i_zone_deg, -0.01f));
    // watchdog: all > 0
    CHECK(!valid_with(set_stall_err_deg, 0.0f));
    CHECK(!valid_with(set_stall_progress_deg, 0.0f));
    CHECK(!valid_with(set_stall_timeout_s, 0.0f));
    CHECK(!valid_with(set_stall_timeout_s, -1.0f));
    // stick angles >= 0
    CHECK(valid_with(set_max_pitch_stick_deg, 0.0f));
    CHECK(!valid_with(set_max_pitch_stick_deg, -0.01f));
    CHECK(!valid_with(set_max_roll_stick_deg, -0.01f));
    // airborne throttle: a plausible channel value
    const struct { uint16_t us; bool ok; } thr[] = {{0, false}, {799, false}, {800, true},
                                                    {2200, true}, {2201, false}};
    for (unsigned i = 0; i < sizeof thr / sizeof thr[0]; i++) {
        hold_cfg_t c = HOLD_CFG;
        c.thr_airborne_us = thr[i].us;
        CHECK(hold_cfg_valid(&c) == thr[i].ok);
    }
}

static void test_names(void)
{
    CHECK(!strcmp(hold_mode_name(HOLD_STANDBY), "standby"));
    CHECK(!strcmp(hold_mode_name(HOLD_ACTIVE), "HOLD"));
    CHECK(!strcmp(hold_mode_name(HOLD_HANDBACK), "HANDBACK"));
    CHECK(!strcmp(hold_mode_name((hold_mode_t)99), "standby"));
    const char *want[] = {"-", "full roll", "full pitch", "full yaw", "full throttle",
                          "no attitude data", "no pilot channels",
                          "override was on at power-up (turn it off, then on)",
                          "drone not getting closer to target", "stop command"};
    for (int r = HB_NONE; r <= HB_STOPPED; r++)
        CHECK(!strcmp(hold_reason_name((hold_reason_t)r), want[r]));
    CHECK(!strcmp(hold_reason_name((hold_reason_t)99), "-"));
}

int main(void)
{
    test_stick_norm();
    test_stick_norm_shape();
    test_ch_valid_bounds();
    test_rates_curve_matches_betaflight();
    test_rates_curve_other_profiles();
    test_rc_output_matches_closed_form();
    test_init_state();
    test_standby_passes_sticks_through();
    test_passthrough_is_clamped();
    test_not_allowed_sends_nothing();
    test_not_allowed_overrides_engaged();
    test_level_and_centred_sends_no_rotation();
    test_corrects_towards_level();
    test_pitch_stick_is_small_tilt_roll_ignored();
    test_rate_is_capped();
    test_rate_cap_both_axes_both_signs();
    test_integral_limits_and_ground_freeze();
    test_integral_clamp_both_axes_both_signs();
    test_integral_frozen_outside_zone();
    test_integral_frozen_while_demand_capped();
    test_integral_uses_dt();
    test_full_input_hands_back_and_latches();
    test_full_stick_boundary();
    test_full_input_reason_order();
    test_low_throttle_is_not_full_input();
    test_airborne_boundary();
    test_data_loss();
    test_each_missing_channel_hands_back();
    test_non_finite_attitude_hands_back();
    test_bad_dt_hands_back();
    test_stale_off_does_not_arm();
    test_no_engage_after_reset_until_switch_cycled();
    test_reason_latched_then_cleared();
    test_leaving_active_clears_state();
    test_closed_loop_levels_and_tilts();
    test_ground_never_requests_rotation();
    test_ground_clears_integral_and_stall();
    test_stuck_drone_hands_back();
    test_stall_exact_timing_and_progress();
    test_watchdog_resets_when_demand_drops();
    test_big_upset_recovers_without_handback();
    test_wrong_sign_hands_back();
    test_takeoff_starts_clean();
    test_table_with_throttle_up_hands_back();
    test_small_error_never_hands_back();
    test_sluggish_drone_still_levels();
    test_stop_hands_back_and_latches();
    test_stop_blocks_the_switch();
    test_stop_keeps_silence();
    test_cfg_valid();
    test_names();
    printf(fails ? "%d FAILED\n" : "all tests passed\n", fails);
    return fails != 0;
}

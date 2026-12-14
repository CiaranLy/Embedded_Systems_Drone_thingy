#ifndef HOLD_CFG_H
#define HOLD_CFG_H

// Controller tuning, shared by the firmware (src/main.c) and the host tests
// (test/host/test_hold.c), so the tests always exercise the shipped values.
// Checked at start-up with hold_cfg_valid(): if it fails, the hold is
// disabled.

#include "hold.h"

static const hold_cfg_t HOLD_CFG = {
    // Betaflight acro rates: 2026.6 defaults (ACTUAL, rc_rate 7, srate 67,
    // expo 0). Change these if the rate profile is changed.
    .rate_center_dps     = 70.0f,
    .rate_max_dps        = 670.0f,
    .rate_expo           = 0.0f,

    // Angle loop. Gentle on purpose: the loop runs at 25 Hz with ~60-80 ms of
    // delay through MSP, so kp = 3/s (time constant ~0.3 s) keeps it stable.
    .kp                  = 3.0f,    // deg/s per deg of error
    .ki                  = 1.0f,    // deg/s per deg*s
    .i_max_dps           = 15.0f,
    .i_zone_deg          = 5.0f,    // integral only builds within 5 deg of target
    .max_rate_dps        = 60.0f,   // never ask for more than 60 deg/s
    .stall_err_deg       = 3.0f,    // watchdog: >3 deg off target and not
    .stall_progress_deg  = 1.0f,    // 1 deg closer within 1.5 s = not
    .stall_timeout_s     = 1.5f,    // following, hand back

    .max_roll_stick_deg  = 0.0f,    // roll held level, stick ignored
    .max_pitch_stick_deg = 5.0f,    // full pitch stick = 5 deg forward/back
    .deadband            = 0.05f,
    .full_stick          = 0.9f,    // last 10% of travel = "full input"
    .thr_airborne_us     = 1150U,   // at or below: on the ground, no rotation
};

#endif // HOLD_CFG_H

#include "hold.h"

#include <math.h>
#include <stddef.h>

// ---- Channel and stick geometry (us) ----------------------------------------
#define CH_VALID_MIN_US      800U       // outside 800..2200: missing / not mapped
#define CH_VALID_MAX_US      2200U
#define STICK_MIN_US         1000U      // stick travel Betaflight expects
#define STICK_MAX_US         2000U
#define STICK_CENTRE_US      1500.0f
#define STICK_HALF_TRAVEL_US 500.0f     // centre to either end = deflection 1.0

// Bisection steps in hold_stick_from_rate(): 2^-30 of half travel is far
// below the 1 us output resolution.
#define INVERSE_ITERATIONS   30

static float clampf(float v, float lo, float hi)
{
    float r = v;
    if (v < lo) {
        r = lo;
    } else if (v > hi) {
        r = hi;
    } else {
        // in range: unchanged
    }
    return r;
}

static float fabs_(float v)
{
    return (v < 0.0f) ? -v : v;
}

bool hold_ch_valid(uint16_t us)
{
    return (us >= CH_VALID_MIN_US) && (us <= CH_VALID_MAX_US);
}

float hold_stick_norm(uint16_t us, float deadband)
{
    if (!hold_ch_valid(us)) {
        return 0.0f;
    }
    float d = clampf(((float)us - STICK_CENTRE_US) / STICK_HALF_TRAVEL_US, -1.0f, 1.0f);
    if ((d > -deadband) && (d < deadband)) {
        return 0.0f;
    }
    // Rescale so output starts at 0 just outside the deadband.
    float sign = (d < 0.0f) ? -1.0f : 1.0f;
    return sign * ((d * sign) - deadband) / (1.0f - deadband);
}

static void stall_reset(hold_state_t *st)
{
    st->stall_running = false;
    st->stall_s = 0.0f;
}

static void clear_loop_state(hold_state_t *st)
{
    st->i_roll = 0.0f;
    st->i_pitch = 0.0f;
    stall_reset(st);
}

void hold_init(hold_state_t *st)
{
    st->mode = HOLD_STANDBY;
    st->reason = HB_NONE;
    st->seen_off = false;
    st->i_roll = 0.0f;
    st->i_pitch = 0.0f;
    st->stall_running = false;
    st->stall_s = 0.0f;
    st->stall_ref_deg = 0.0f;
}

static bool finite_nonneg(float v)
{
    return (isfinite(v) != 0) && (v >= 0.0f);
}

static bool finite_pos(float v)
{
    return (isfinite(v) != 0) && (v > 0.0f);
}

// Every setting finite, and in a range where the maths below means what the
// comments say (no division by zero in the deadband rescale, no inverted
// clamps, a watchdog that can actually fire).
bool hold_cfg_valid(const hold_cfg_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    bool ok = true;
    // Stick shape: 0 <= deadband < full_stick <= 1
    ok = ok && finite_nonneg(cfg->deadband) && (isfinite(cfg->full_stick) != 0);
    ok = ok && (cfg->deadband < cfg->full_stick) && (cfg->full_stick <= 1.0f);
    // Rates: 0 < centre <= max, 0 <= expo <= 1
    ok = ok && finite_pos(cfg->rate_center_dps) && (isfinite(cfg->rate_max_dps) != 0);
    ok = ok && (cfg->rate_center_dps <= cfg->rate_max_dps);
    ok = ok && finite_nonneg(cfg->rate_expo) && (cfg->rate_expo <= 1.0f);
    // Angle loop: 0 < max_rate <= rate_max, kp > 0, the rest >= 0
    ok = ok && finite_pos(cfg->max_rate_dps) && (cfg->max_rate_dps <= cfg->rate_max_dps);
    ok = ok && finite_pos(cfg->kp) && finite_nonneg(cfg->ki);
    ok = ok && finite_nonneg(cfg->i_max_dps) && finite_nonneg(cfg->i_zone_deg);
    // Watchdog: all strictly positive
    ok = ok && finite_pos(cfg->stall_err_deg) && finite_pos(cfg->stall_progress_deg);
    ok = ok && finite_pos(cfg->stall_timeout_s);
    // Pilot input
    ok = ok && finite_nonneg(cfg->max_roll_stick_deg) && finite_nonneg(cfg->max_pitch_stick_deg);
    ok = ok && hold_ch_valid(cfg->thr_airborne_us);
    return ok;
}

// Betaflight's applyActualRates() (src/main/fc/rc.c), x = stick -1..1.
float hold_rate_from_stick(const hold_cfg_t *cfg, float x)
{
    const float xc = clampf(x, -1.0f, 1.0f);
    float ax = fabs_(xc);
    float x5 = xc * xc * xc * xc * xc;
    float expof = ax * ((x5 * cfg->rate_expo) + (xc * (1.0f - cfg->rate_expo)));
    float move = cfg->rate_max_dps - cfg->rate_center_dps;
    if (move < 0.0f) {
        move = 0.0f;
    }
    return (xc * cfg->rate_center_dps) + (move * expof);
}

// Inverse by bisection: the curve is monotonic in x.
float hold_stick_from_rate(const hold_cfg_t *cfg, float rate_dps)
{
    float sign = (rate_dps < 0.0f) ? -1.0f : 1.0f;
    float target = fabs_(rate_dps);
    if (target >= hold_rate_from_stick(cfg, 1.0f)) {
        return sign;
    }
    float lo = 0.0f;
    float hi = 1.0f;
    for (int i = 0; i < INVERSE_ITERATIONS; i++) {
        float mid = 0.5f * (lo + hi);
        if (hold_rate_from_stick(cfg, mid) < target) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return sign * 0.5f * (lo + hi);
}

static uint16_t rate_to_us(const hold_cfg_t *cfg, float rate_dps)
{
    float us = STICK_CENTRE_US + (STICK_HALF_TRAVEL_US * hold_stick_from_rate(cfg, rate_dps));
    float rounded = clampf(us, (float)STICK_MIN_US, (float)STICK_MAX_US) + 0.5f;
    return (uint16_t)rounded;
}

static uint16_t clamp_us(uint16_t us)
{
    uint16_t r = us;
    if (us < STICK_MIN_US) {
        r = STICK_MIN_US;
    } else if (us > STICK_MAX_US) {
        r = STICK_MAX_US;
    } else {
        // in range: unchanged
    }
    return r;
}

// Raw deflection without deadband, -1..1.
static float defl(uint16_t us)
{
    return clampf(((float)us - STICK_CENTRE_US) / STICK_HALF_TRAVEL_US, -1.0f, 1.0f);
}

static bool at_end(uint16_t us, float f)
{
    return hold_ch_valid(us) && ((defl(us) >= f) || (defl(us) <= -f));
}

static hold_reason_t full_input(const hold_cfg_t *cfg, const hold_in_t *in)
{
    const float f = cfg->full_stick;
    hold_reason_t why = HB_NONE;
    if (at_end(in->roll_us, f)) {
        why = HB_FULL_ROLL;
    } else if (at_end(in->pitch_us, f)) {
        why = HB_FULL_PITCH;
    } else if (at_end(in->yaw_us, f)) {
        why = HB_FULL_YAW;
    } else if (hold_ch_valid(in->thr_us) && (defl(in->thr_us) >= f)) {
        // Throttle: only full UP counts; full down is normal idle.
        why = HB_FULL_THROTTLE;
    } else {
        // no full input
    }
    return why;
}

// Attitude usable for levelling: recent, finite, and a loop period that the
// integral and the stall timer can trust. Anything else hands back. (The
// firmware passes the constant nominal period, so there dt can't fail this.)
static bool attitude_ok(const hold_in_t *in)
{
    bool dt_ok = (isfinite(in->dt_s) != 0) && (in->dt_s > 0.0f) && (in->dt_s <= 1.0f);
    return in->att_fresh && (isfinite(in->roll_deg) != 0) && (isfinite(in->pitch_deg) != 0) && dt_ok;
}

hold_out_t hold_step(const hold_cfg_t *cfg, hold_state_t *st, const hold_in_t *in)
{
    hold_out_t o = {0};

    // ---- Mode transitions -------------------------------------------------
    if (!in->hold_allowed) {
        // Never level, never arm (seen_off stays as it is), and below: never
        // send anything at all.
        st->mode = HOLD_STANDBY;
        st->reason = HB_NONE;
    } else if (!in->override_on) {
        st->mode = HOLD_STANDBY;
        st->reason = HB_NONE;
        if (in->rc_fresh) {
            st->seen_off = true;
        }
    } else {
        hold_reason_t why;
        // Without all four pilot channels we can't spot full input: hand back.
        bool rc_ok = in->rc_fresh && hold_ch_valid(in->roll_us) && hold_ch_valid(in->pitch_us) &&
                     hold_ch_valid(in->thr_us) && hold_ch_valid(in->yaw_us);
        if (!st->seen_off) {
            why = HB_NOT_SEEN_OFF;
        } else if (!rc_ok) {
            why = HB_NO_RC;
        } else if (!attitude_ok(in)) {
            why = HB_NO_ATTITUDE;
        } else if (in->stopped) {
            why = HB_STOPPED;
        } else {
            why = full_input(cfg, in);
        }

        if (st->mode != HOLD_HANDBACK) {
            if (why != HB_NONE) {
                st->mode = HOLD_HANDBACK;   // latched until override goes off
                st->reason = why;
            } else {
                st->mode = HOLD_ACTIVE;
            }
        }
    }
    if (st->mode != HOLD_ACTIVE) {
        clear_loop_state(st);
    }

    // ---- Outputs ----------------------------------------------------------
    if (st->mode == HOLD_ACTIVE) {
        float roll_stick = hold_stick_norm(in->roll_us, cfg->deadband);
        float pitch_stick = hold_stick_norm(in->pitch_us, cfg->deadband);
        o.target_roll = roll_stick * cfg->max_roll_stick_deg;
        o.target_pitch = pitch_stick * cfg->max_pitch_stick_deg;
        float roll_error = o.target_roll - in->roll_deg;
        float pitch_error = o.target_pitch - in->pitch_deg;

        bool airborne = hold_ch_valid(in->thr_us) && (in->thr_us > cfg->thr_airborne_us);
        if (!airborne) {
            // On the ground: ask for no rotation. A drone that can't rotate
            // would otherwise let Betaflight's rate loop wind up to full power.
            clear_loop_state(st);
            o.rate_roll = 0.0f;
            o.rate_pitch = 0.0f;
        } else {
            // Anti-windup: the integral is only for small steady leans. It
            // builds only near the target and while the demand isn't capped;
            // otherwise a big recovery stores it up and overshoots level.
            if ((fabs_(roll_error) < cfg->i_zone_deg) && (fabs_((cfg->kp * roll_error) + st->i_roll) < cfg->max_rate_dps)) {
                st->i_roll = clampf(st->i_roll + (cfg->ki * roll_error * in->dt_s), -cfg->i_max_dps, cfg->i_max_dps);
            }
            if ((fabs_(pitch_error) < cfg->i_zone_deg) && (fabs_((cfg->kp * pitch_error) + st->i_pitch) < cfg->max_rate_dps)) {
                st->i_pitch = clampf(st->i_pitch + (cfg->ki * pitch_error * in->dt_s), -cfg->i_max_dps, cfg->i_max_dps);
            }
            o.rate_roll = clampf((cfg->kp * roll_error) + st->i_roll, -cfg->max_rate_dps, cfg->max_rate_dps);
            o.rate_pitch = clampf((cfg->kp * pitch_error) + st->i_pitch, -cfg->max_rate_dps, cfg->max_rate_dps);

            // Not-responding watchdog. A flying drone closes a few degrees of
            // error in well under a second; if it stays off target without
            // getting any closer, it isn't following us. This catches a drone
            // sitting on a table with the throttle up, which would otherwise
            // let Betaflight's rate loop wind up to full motor power.
            float worst_error = (fabs_(roll_error) > fabs_(pitch_error)) ? fabs_(roll_error) : fabs_(pitch_error);
            if (worst_error <= cfg->stall_err_deg) {
                stall_reset(st);
            } else if (!st->stall_running || (worst_error < (st->stall_ref_deg - cfg->stall_progress_deg))) {
                st->stall_running = true;         // (re)start the window from here
                st->stall_s = in->dt_s;
                st->stall_ref_deg = worst_error;
            } else {
                st->stall_s += in->dt_s;
            }
            if (st->stall_s >= cfg->stall_timeout_s) {
                st->mode = HOLD_HANDBACK;
                st->reason = HB_NOT_RESPONDING;
                clear_loop_state(st);
                o.rate_roll = 0.0f;
                o.rate_pitch = 0.0f;
            }
        }
    }
    o.mode = st->mode;
    o.reason = st->reason;

    if (st->mode == HOLD_ACTIVE) {
        o.rc_roll = rate_to_us(cfg, o.rate_roll);
        o.rc_pitch = rate_to_us(cfg, o.rate_pitch);
        o.send = true;
    } else if (in->hold_allowed && in->rc_fresh && hold_ch_valid(in->roll_us) && hold_ch_valid(in->pitch_us)) {
        // STANDBY / HANDBACK: pass the pilot's sticks straight through.
        o.rc_roll = clamp_us(in->roll_us);
        o.rc_pitch = clamp_us(in->pitch_us);
        o.send = true;
    } else {
        // Hold not allowed, or can't see the pilot's sticks: stay silent so
        // Betaflight returns roll/pitch to the receiver on its own.
        o.send = false;
    }
    return o;
}

const char *hold_mode_name(hold_mode_t m)
{
    const char *s;
    switch (m) {
    case HOLD_ACTIVE:
        s = "HOLD";
        break;
    case HOLD_HANDBACK:
        s = "HANDBACK";
        break;
    case HOLD_STANDBY:
    default:
        s = "standby";
        break;
    }
    return s;
}

const char *hold_reason_name(hold_reason_t r)
{
    const char *s;
    switch (r) {
    case HB_FULL_ROLL:
        s = "full roll";
        break;
    case HB_FULL_PITCH:
        s = "full pitch";
        break;
    case HB_FULL_YAW:
        s = "full yaw";
        break;
    case HB_FULL_THROTTLE:
        s = "full throttle";
        break;
    case HB_NO_ATTITUDE:
        s = "no attitude data";
        break;
    case HB_NO_RC:
        s = "no pilot channels";
        break;
    case HB_NOT_SEEN_OFF:
        s = "override was on at power-up (turn it off, then on)";
        break;
    case HB_NOT_RESPONDING:
        s = "drone not getting closer to target";
        break;
    case HB_STOPPED:
        s = "stop command";
        break;
    case HB_NONE:
    default:
        s = "-";
        break;
    }
    return s;
}

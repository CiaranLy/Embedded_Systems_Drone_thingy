#ifndef HOLD_H
#define HOLD_H

// Roll/pitch hold controller. Pure logic (no ESP-IDF), so it can be unit
// tested on a PC.
//
// Betaflight stays in its normal ACRO mode, where a stick deflection asks for
// a rotation RATE. The ESP32 does the levelling itself:
//   target angle = small fraction of the pilot's pitch stick, or 0 (level)
//   error        = target - measured attitude
//   rate demand  = kp * error + integral of (ki * error)      [deg/s]
// and converts the rate demand into the stick value that makes Betaflight's
// acro rates produce exactly that rate (inverse of Betaflight's ACTUAL rates
// curve). Sign convention is Betaflight's own: its ANGLE mode computes
// rate = gain * (target - attitude) with the same attitude numbers that
// MSP_ATTITUDE reports, so a positive stick gives a positive angle change.
//
// Modes:
//   STANDBY   override switch off. Pilot's sticks are passed through.
//   ACTIVE    override switch on, ESP32 levelling. On the ground (throttle at
//             or below thr_airborne_us) it asks for no rotation at all, so a
//             drone sitting on uneven ground can't wind Betaflight up.
//   HANDBACK  a stop command is in force, the pilot gave full input on any
//             axis, the ESP32 lost
//             attitude or pilot-channel data, or the drone isn't getting any
//             closer to its target (stall watchdog). Latched until the override
//             switch is turned off. The pilot's sticks are passed through, or
//             nothing is sent at all if they can't be read (Betaflight then
//             returns the channels to the receiver itself).
// Outside ACTIVE the pilot is simply flying acro with their own sticks.
// After a power-up or reset the hold never engages until the override switch
// has been seen off once, so an ESP32 that crashes and reboots mid-flight
// does not grab the sticks again on its own.
//
// Hold not allowed (Betaflight too old to hand back on silence, version
// unreadable, or a bad configuration): always STANDBY and nothing is ever
// sent, not even the pilot's own sticks - old Betaflight would keep the last
// value forever if the ESP32 then died.

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    // Betaflight acro rates (ACTUAL type) - must match the FC's rate profile.
    float rate_center_dps;      // `roll_rc_rate` * 10 (default 7 -> 70 deg/s)
    float rate_max_dps;         // `roll_srate` * 10   (default 67 -> 670 deg/s)
    float rate_expo;            // `roll_expo` / 100   (default 0)

    // Angle loop
    float kp;                   // deg/s of rotation per deg of angle error
    float ki;                   // deg/s per (deg * s) - removes steady lean
    float i_max_dps;            // integral limit per axis, deg/s
    float i_zone_deg;           // integral only builds within this error (anti-windup)
    float max_rate_dps;         // hard limit on the rotation rate ever requested
    // Not-responding watchdog: if the drone stays more than stall_err_deg
    // from its target and doesn't get stall_progress_deg closer within
    // stall_timeout_s, it isn't following (on a table with throttle up,
    // snagged, held, wrong sign) - hand back.
    float stall_err_deg;
    float stall_progress_deg;
    float stall_timeout_s;

    // Pilot input
    float max_roll_stick_deg;   // full roll stick -> this many degrees (0 = roll locked level)
    float max_pitch_stick_deg;  // full pitch stick -> this many degrees
    float deadband;             // stick deadband, fraction of full travel (0..1)
    float full_stick;           // |deflection| at or above this = full input (0..1)
    uint16_t thr_airborne_us;   // at or below this throttle the drone is on the
                                // ground: no rotation is requested at all
} hold_cfg_t;

typedef enum { HOLD_STANDBY, HOLD_ACTIVE, HOLD_HANDBACK } hold_mode_t;

typedef enum {
    HB_NONE = 0,
    HB_FULL_ROLL, HB_FULL_PITCH, HB_FULL_YAW, HB_FULL_THROTTLE,
    HB_NO_ATTITUDE,             // attitude stale, non-finite, or loop timing bad
    HB_NO_RC,
    HB_NOT_SEEN_OFF,            // override was already on at power-up
    HB_NOT_RESPONDING,          // drone not getting closer to target (see stall_*)
    HB_STOPPED,                 // stop command from the page or the button
} hold_reason_t;

typedef struct {
    hold_mode_t mode;
    hold_reason_t reason;       // why HANDBACK was entered (latched)
    bool seen_off;              // override switch seen off since power-up
    float i_roll;               // integral terms, deg/s
    float i_pitch;
    bool stall_running;         // a no-progress window is open
    float stall_s;              // time without progress while error > stall_err_deg
    float stall_ref_deg;        // error when that window started
} hold_state_t;

typedef struct {
    bool hold_allowed;          // false: never level, never send anything
    bool override_on;           // MSP OVERRIDE switch
    bool stopped;               // stop command in force: never level (cmd.h)
    bool rc_fresh;              // pilot channels read recently
    bool att_fresh;             // attitude recent enough to trust
    float roll_deg, pitch_deg;  // measured attitude
    uint16_t roll_us, pitch_us; // copies of the pilot's roll/pitch sticks (0 = missing)
    uint16_t thr_us, yaw_us;    // pilot's throttle and yaw (0 = missing)
    float dt_s;                 // loop period, must be in (0, 1] s
} hold_in_t;

typedef struct {
    hold_mode_t mode;
    hold_reason_t reason;       // why HANDBACK was entered (latched)
    bool send;                  // false = send nothing this cycle
    uint16_t rc_roll, rc_pitch; // us, for MSP_SET_RAW_RC when send is true
    float target_roll, target_pitch;   // deg
    float rate_roll, rate_pitch;       // deg/s requested (ACTIVE only)
} hold_out_t;

void hold_init(hold_state_t *st);

// True if every setting is finite and in a range the controller can work
// with (see hold.c for the list). The firmware refuses to hold otherwise.
bool hold_cfg_valid(const hold_cfg_t *cfg);

// Normalise a stick channel (us) to -1..1 with deadband. Values outside
// 800..2200 us (channel missing / not mapped) return 0.
float hold_stick_norm(uint16_t us, float deadband);

// True if `us` is a plausible channel value.
bool hold_ch_valid(uint16_t us);

// Betaflight ACTUAL rates: stick deflection (-1..1) -> rotation rate (deg/s),
// and its inverse.
float hold_rate_from_stick(const hold_cfg_t *cfg, float x);
float hold_stick_from_rate(const hold_cfg_t *cfg, float rate_dps);

hold_out_t hold_step(const hold_cfg_t *cfg, hold_state_t *st, const hold_in_t *in);

const char *hold_mode_name(hold_mode_t m);
const char *hold_reason_name(hold_reason_t r);

#endif // HOLD_H

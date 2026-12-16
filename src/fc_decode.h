#ifndef FC_DECODE_H
#define FC_DECODE_H

// Decoding of Betaflight's MSP replies and the small timing rules the control
// loop applies to them. Pure C (no ESP-IDF), tested on a PC
// (test/host/test_msp.c).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// ---- Channels as MSP_RC reports them (1-based) -----------------------------
// MSP_RC uses Betaflight's internal order: roll, pitch, YAW, THROTTLE, then
// AUX1 = ch5 ... (not the radio's AETR order). Seen on the bench: throttle
// at rest reads ~989 in slot 4.
#define CH_YAW          3U
#define CH_THROTTLE     4U
#define CH_OVERRIDE     6U      // switch with MSP OVERRIDE on it
#define CH_STICK_ROLL   9U      // copy of the roll stick (radio mixer)
#define CH_STICK_PITCH  10U     // copy of the pitch stick (radio mixer)

#define OVERRIDE_ON_US  1700U   // override switch counts as on above this

typedef struct {
    float roll_deg;
    float pitch_deg;
} fc_att_t;

typedef struct {
    uint16_t thr_us;
    uint16_t yaw_us;
    uint16_t ovr_us;
    uint16_t stick_roll_us;
    uint16_t stick_pitch_us;
} fc_rc_t;

// Little-endian unsigned 16-bit value.
uint16_t fc_rd_u16(const uint8_t *p);

// MSP_ATTITUDE: roll, pitch in 0.1 deg (signed). False if too short.
bool fc_decode_attitude(const uint8_t *p, size_t len, fc_att_t *out);

// MSP_RC: picks the channels above. False (and *out untouched) if the frame
// is too short to hold CH_STICK_PITCH, or if the override channel is not a
// plausible channel value (hold_ch_valid): such a frame says nothing
// trustworthy about the switch, so it must not count as "on" or as "off".
bool fc_decode_rc(const uint8_t *p, size_t len, fc_rc_t *out);

// Betaflight hands roll/pitch back to the receiver when MSP goes quiet only
// from 2026.6 (MSP_FC_VERSION 26.6) on.
bool fc_version_hands_back(uint8_t major, uint8_t minor);

// Override switch position from its channel value.
bool fc_override_on(uint16_t ovr_us);

// ---- Tick arithmetic (wrap-safe) -------------------------------------------
// Milliseconds to ticks, rounded up, never less than 1 tick.
uint32_t fc_ms_to_ticks(uint32_t ms, uint32_t tick_hz);

// True if `stamp` is at most max_age_ticks before `now`, across tick wrap.
bool fc_fresh(uint32_t now, uint32_t stamp, uint32_t max_age_ticks);

#endif // FC_DECODE_H

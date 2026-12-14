// Betaflight MSP reply decoding. Pure C (no ESP-IDF), tested on a PC.
// See fc_decode.h.

#include "fc_decode.h"

#include "hold.h"

#define ATT_PAYLOAD_LEN   6U        // roll, pitch, heading: int16 each
#define ATT_UNITS_PER_DEG 10.0f     // MSP_ATTITUDE sends tenths of a degree
#define MS_PER_S          1000U

uint16_t fc_rd_u16(const uint8_t *p)
{
    const uint16_t lo = (uint16_t)p[0];
    const uint16_t hi = (uint16_t)p[1];
    return (uint16_t)(lo | (uint16_t)(hi << 8U));
}

// The one place a wire value is read as signed: MSP_ATTITUDE sends two's
// complement int16 tenths of a degree.
static float tenths_deg(const uint8_t *p)
{
    const int16_t v = (int16_t)fc_rd_u16(p);
    return (float)v / ATT_UNITS_PER_DEG;
}

bool fc_decode_attitude(const uint8_t *p, size_t len, fc_att_t *out)
{
    if ((p == NULL) || (out == NULL) || (len < ATT_PAYLOAD_LEN)) {
        return false;
    }
    out->roll_deg = tenths_deg(&p[0]);
    out->pitch_deg = tenths_deg(&p[2]);
    return true;
}

static uint16_t channel(const uint8_t *p, uint32_t ch)
{
    return fc_rd_u16(&p[2U * (ch - 1U)]);
}

bool fc_decode_rc(const uint8_t *p, size_t len, fc_rc_t *out)
{
    if ((p == NULL) || (out == NULL) || ((len / 2U) < (size_t)CH_STICK_PITCH)) {
        return false;
    }
    const uint16_t ovr = channel(p, CH_OVERRIDE);
    if (!hold_ch_valid(ovr)) {
        return false;
    }
    out->thr_us = channel(p, CH_THROTTLE);
    out->yaw_us = channel(p, CH_YAW);
    out->ovr_us = ovr;
    out->stick_roll_us = channel(p, CH_STICK_ROLL);
    out->stick_pitch_us = channel(p, CH_STICK_PITCH);
    return true;
}

// MSP_FC_VERSION reports 4.5.x as 4.5.x and calendar versions as
// (year - 2000).month.patch, e.g. 2026.6.1 -> 26.6.1.
bool fc_version_hands_back(uint8_t major, uint8_t minor)
{
    return (major > 26U) || ((major == 26U) && (minor >= 6U));
}

bool fc_override_on(uint16_t ovr_us)
{
    return ovr_us > OVERRIDE_ON_US;
}

uint32_t fc_ms_to_ticks(uint32_t ms, uint32_t tick_hz)
{
    const uint64_t t = (((uint64_t)ms * (uint64_t)tick_hz) + (MS_PER_S - 1U)) / MS_PER_S;
    uint32_t r;
    if (t < 1U) {
        r = 1U;
    } else if (t > (uint64_t)UINT32_MAX) {
        r = UINT32_MAX;
    } else {
        r = (uint32_t)t;
    }
    return r;
}

bool fc_fresh(uint32_t now, uint32_t stamp, uint32_t max_age_ticks)
{
    const uint32_t age = now - stamp;   // unsigned: correct across wrap
    return age <= max_age_ticks;
}

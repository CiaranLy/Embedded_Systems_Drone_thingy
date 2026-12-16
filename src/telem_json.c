// JSON formatting for Wi-Fi telemetry. Pure C (no ESP-IDF), tested on a PC.

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

#include "telemetry.h"

// Any |value| beyond this is printed as this: real values are tens of
// degrees, and it bounds the width of a number for TELEM_JSON_MAX.
#define JSON_NUM_LIMIT 99999.0f

typedef struct {
    char *buf;
    size_t size;
    size_t pos;                 // bytes written so far (buf[pos] is the '\0')
    bool ok;
    bool first;
} writer_t;

// The one varargs function (MISRA deviation, see docs/MISRA.md): every call
// below passes a literal format, and vsnprintf is bounded by what is left.
static void put(writer_t *w, const char *fmt, ...)
{
    if (!w->ok) {
        return;
    }
    const size_t left = w->size - w->pos;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(&w->buf[w->pos], left, fmt, ap);
    va_end(ap);
    if ((n < 0) || ((size_t)n >= left)) {
        w->ok = false;
        return;
    }
    w->pos += (size_t)n;
}

static void key(writer_t *w, const char *k)
{
    put(w, w->first ? "\"%s\":" : ",\"%s\":", k);
    w->first = false;
}

static void num(writer_t *w, const char *k, float v)
{
    key(w, k);
    if (isfinite(v) != 0) {
        // Clamp so a runaway value can't outgrow the buffer (real ones are
        // tens of degrees at most).
        float c = v;
        if (c > JSON_NUM_LIMIT) {
            c = JSON_NUM_LIMIT;
        } else if (c < -JSON_NUM_LIMIT) {
            c = -JSON_NUM_LIMIT;
        } else {
            // in range
        }
        put(w, "%.2f", (double)c);
    } else {
        put(w, "null");
    }
}

static void uint_(writer_t *w, const char *k, uint32_t v)
{
    key(w, k);
    put(w, "%lu", (unsigned long)v);
}

static void int_(writer_t *w, const char *k, int32_t v)
{
    key(w, k);
    put(w, "%ld", (long)v);
}

static void bool_(writer_t *w, const char *k, bool v)
{
    key(w, k);
    put(w, v ? "true" : "false");
}

static void str(writer_t *w, const char *k, const char *s)
{
    key(w, k);
    put(w, "\"");
    if (s != NULL) {
        for (size_t i = 0U; s[i] != '\0'; i++) {
            const unsigned char c = (unsigned char)s[i];
            if ((c == (unsigned char)'"') || (c == (unsigned char)'\\')) {
                put(w, "\\%c", (int)c);
            } else if (c < 0x20U) {
                put(w, "\\u%04x", (unsigned)c);
            } else {
                put(w, "%c", (int)c);
            }
        }
    }
    put(w, "\"");
}

int telem_json(const telem_t *t, uint32_t seq, char *buf, size_t size)
{
    if ((buf == NULL) || (size == 0U)) {
        return -1;
    }
    if (t == NULL) {
        buf[0] = '\0';
        return -1;
    }
    writer_t w = {.buf = buf, .size = size, .pos = 0U, .ok = true, .first = true};
    put(&w, "{");
    uint_(&w, "seq", seq);
    uint_(&w, "t", t->uptime_ms);
    bool_(&w, "link", t->fc_link);
    bool_(&w, "ok", t->hold_allowed);
    str(&w, "mode", hold_mode_name(t->out.mode));
    str(&w, "why", (t->out.mode == HOLD_HANDBACK) ? hold_reason_name(t->out.reason) : "");
    bool_(&w, "send", t->out.send);
    num(&w, "roll", t->roll_deg);
    num(&w, "pitch", t->pitch_deg);
    num(&w, "troll", t->out.target_roll);
    num(&w, "tpitch", t->out.target_pitch);
    num(&w, "rroll", t->out.rate_roll);
    num(&w, "rpitch", t->out.rate_pitch);
    num(&w, "iroll", t->i_roll);
    num(&w, "ipitch", t->i_pitch);
    num(&w, "stall", t->stall_s);
    uint_(&w, "rcroll", t->out.rc_roll);
    uint_(&w, "rcpitch", t->out.rc_pitch);
    uint_(&w, "thr", t->thr_us);
    uint_(&w, "yaw", t->yaw_us);
    uint_(&w, "ovr", t->ovr_us);
    uint_(&w, "sroll", t->stick_roll_us);
    uint_(&w, "spitch", t->stick_pitch_us);
    int_(&w, "aatt", t->att_age_ms);
    int_(&w, "arc", t->rc_age_ms);
    uint_(&w, "loop", t->loop_ms);
    uint_(&w, "exmax", t->timing.exec_us.max);     // 0 until a cycle is timed
    uint_(&w, "miss", t->timing.deadline_misses);
    uint_(&w, "orun", t->link.overruns);
    uint_(&w, "boot", t->boot_count);
    uint_(&w, "rst", t->reset_reason);
    bool_(&w, "stop", t->stopped);
    num(&w, "tilt", t->tilt_deg);
    bool_(&w, "load", t->load_on);
    uint_(&w, "lexmax", t->timing_load.exec_us.max);
    uint_(&w, "lmiss", t->timing_load.deadline_misses);
    put(&w, "}");
    if (!w.ok) {
        buf[0] = '\0';
        return -1;
    }
    return (int)w.pos;
}

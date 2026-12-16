// Host and button commands. Pure C (no ESP-IDF), tested on a PC. See cmd.h.

#include "cmd.h"

#include <stdio.h>
#include <string.h>

#define TENTHS_PER_DEG 10.0f

void cmd_state_init(cmd_state_t *s, float tilt_max_deg)
{
    s->stopped = false;
    s->tilt_deg = tilt_max_deg;
    s->tilt_max_deg = tilt_max_deg;
}

// If the text at *pos starts with `word`, step over it.
static bool take_word(const char *text, size_t len, size_t *pos, const char *word)
{
    const size_t n = strlen(word);
    const bool ok = ((len - *pos) >= n) && (memcmp(&text[*pos], word, n) == 0);
    if (ok) {
        *pos += n;
    }
    return ok;
}

// One space, then an unsigned decimal number that fits 32 bits.
static bool take_number(const char *text, size_t len, size_t *pos, uint32_t *out)
{
    size_t p = *pos;
    if ((p >= len) || (text[p] != ' ')) {
        return false;
    }
    p++;
    uint64_t v = 0U;
    size_t digits = 0U;
    while ((p < len) && (text[p] >= '0') && (text[p] <= '9')) {
        v = (v * 10U) + (uint64_t)((unsigned)text[p] - (unsigned)'0');
        if (v > (uint64_t)UINT32_MAX) {
            return false;
        }
        p++;
        digits++;
    }
    if (digits == 0U) {
        return false;
    }
    *pos = p;
    *out = (uint32_t)v;
    return true;
}

bool cmd_parse(const char *text, size_t len, cmd_msg_t *out)
{
    if ((text == NULL) || (out == NULL) || (len > CMD_TEXT_MAX)) {
        return false;
    }
    size_t pos = 0U;
    cmd_type_t type;
    if (take_word(text, len, &pos, "stop")) {
        type = CMD_STOP;
    } else if (take_word(text, len, &pos, "allow")) {
        type = CMD_ALLOW;
    } else if (take_word(text, len, &pos, "tilt")) {
        type = CMD_TILT;
    } else if (take_word(text, len, &pos, "load")) {
        type = CMD_LOAD;
    } else if (take_word(text, len, &pos, "isr")) {
        type = CMD_ISR_TEST;
    } else {
        return false;
    }
    uint32_t id = 0U;
    uint32_t value = 0U;
    bool ok = take_number(text, len, &pos, &id);
    if (ok && ((type == CMD_TILT) || (type == CMD_LOAD))) {
        ok = take_number(text, len, &pos, &value);
    }
    if (!ok || (pos != len)) {
        return false;
    }
    out->type = type;
    out->id = id;
    out->value = value;
    return true;
}

cmd_result_t cmd_apply(cmd_state_t *s, const cmd_msg_t *m)
{
    cmd_result_t res = CMD_RES_OK;
    switch (m->type) {
    case CMD_STOP:
        s->stopped = true;
        break;
    case CMD_ALLOW:
        s->stopped = false;
        break;
    case CMD_TILT: {
        const float deg = (float)m->value / TENTHS_PER_DEG;
        if (deg <= s->tilt_max_deg) {
            s->tilt_deg = deg;
        } else {
            res = CMD_RES_RANGE;
        }
        break;
    }
    case CMD_LOAD:
        if (m->value > 1U) {
            res = CMD_RES_RANGE;
        }
        break;
    case CMD_ISR_TEST:
    default:
        res = CMD_RES_BAD;
        break;
    }
    return res;
}

static const char *type_name(cmd_type_t t)
{
    const char *s;
    switch (t) {
    case CMD_STOP:
        s = "stop";
        break;
    case CMD_ALLOW:
        s = "allow";
        break;
    case CMD_TILT:
        s = "tilt";
        break;
    case CMD_LOAD:
        s = "load";
        break;
    case CMD_ISR_TEST:
        s = "isr";
        break;
    default:
        s = "?";
        break;
    }
    return s;
}

static const char *result_name(cmd_result_t r)
{
    const char *s;
    switch (r) {
    case CMD_RES_OK:
        s = "ok";
        break;
    case CMD_RES_RANGE:
        s = "range";
        break;
    case CMD_RES_BUSY:
        s = "busy";
        break;
    case CMD_RES_BAD:
    default:
        s = "bad";
        break;
    }
    return s;
}

int cmd_reply_json(const cmd_reply_t *r, char *buf, size_t size)
{
    if ((r == NULL) || (buf == NULL) || (size == 0U)) {
        return -1;
    }
    const int n = snprintf(buf, size,
                           "{\"ack\":%lu,\"cmd\":\"%s\",\"src\":\"%s\",\"res\":\"%s\",\"stopped\":%s,"
                           "\"tilt\":%.2f,\"us\":%lu}",
                           (unsigned long)r->id, type_name(r->type),
                           (r->src == CMD_SRC_BUTTON) ? "button" : "page", result_name(r->result),
                           r->stopped ? "true" : "false", (double)r->tilt_deg, (unsigned long)r->latency_us);
    if ((n < 0) || ((size_t)n >= size)) {
        buf[0] = '\0';
        return -1;
    }
    return n;
}

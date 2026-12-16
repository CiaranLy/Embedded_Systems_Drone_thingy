#ifndef CMD_H
#define CMD_H

// Commands to the hold controller from the host (phone page) or the stop
// button, and the replies to them. Pure C (no ESP-IDF), tested on a PC
// (test/host/test_cmd.c). The queues that carry them are in cmd_link.h.
//
// Protocol, host -> ESP32: one text WebSocket message per command,
//   stop <id>            hand roll/pitch back and refuse to hold
//   allow <id>           let the pilot's switch engage the hold again
//   tilt <id> <tenths>   tilt at full pitch stick, 0.1 deg units (0..50)
//   load <id> <0|1>      stop/start the 30 s CPU overload test (load_test.h)
//   isr <id>             fire the stop input's interrupt without any wiring
//                        (cmd_link_fire_stop_isr); the stop it causes is
//                        answered separately, with "src":"button"
// <id> is any number 0..4294967295; the reply carries it back.
// ESP32 -> host, one JSON object per command:
//   {"ack":<id>,"cmd":"tilt","src":"page","res":"ok","stopped":false,
//    "tilt":2.50,"us":18250}
//   res: ok, range (value not allowed), busy (queue full, or no load task),
//        bad (not a command)
//   us:  time from receiving the command to the control loop acting on it
//
// Safety rule: a command can only take authority away from the ESP32. None
// of them engages the hold: after "allow" the pilot still has to turn the
// override switch off and on. The tilt can't go above the shipped tuning.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CMD_TEXT_MAX 32U        // longest command message accepted, bytes
#define CMD_JSON_MAX 192U       // buffer for one reply, terminator included

typedef enum { CMD_STOP, CMD_ALLOW, CMD_TILT, CMD_LOAD, CMD_ISR_TEST } cmd_type_t;
typedef enum { CMD_SRC_PAGE, CMD_SRC_BUTTON } cmd_src_t;
typedef enum { CMD_RES_OK, CMD_RES_RANGE, CMD_RES_BUSY, CMD_RES_BAD } cmd_result_t;

typedef struct {
    cmd_type_t type;
    cmd_src_t src;
    uint32_t id;
    uint32_t value;             // CMD_TILT: tenths of a degree, CMD_LOAD: 0 or 1
    int64_t t_us;               // when it was received (esp_timer)
} cmd_msg_t;

typedef struct {
    cmd_type_t type;
    cmd_src_t src;
    uint32_t id;
    cmd_result_t result;
    bool stopped;               // state after the command
    float tilt_deg;
    uint32_t latency_us;
} cmd_reply_t;

// Owned by the control task.
typedef struct {
    bool stopped;
    float tilt_deg;             // current tilt at full pitch stick
    float tilt_max_deg;         // shipped tuning: the upper limit
} cmd_state_t;

void cmd_state_init(cmd_state_t *s, float tilt_max_deg);

// Parse one message (not NUL-terminated). Strict: exactly the forms above,
// single spaces, digits only. Sets type, id and value; src and t_us are
// left to the caller. False (and *out untouched) if it isn't a command.
bool cmd_parse(const char *text, size_t len, cmd_msg_t *out);

// Carry out one command. CMD_LOAD is only checked here: the caller starts or
// stops the test. CMD_ISR_TEST never gets this far (the web server task fires
// the interrupt itself), so it is refused as CMD_RES_BAD.
cmd_result_t cmd_apply(cmd_state_t *s, const cmd_msg_t *m);

// Format a reply. Returns its length, or -1 if it did not fit.
int cmd_reply_json(const cmd_reply_t *r, char *buf, size_t size);

#endif // CMD_H

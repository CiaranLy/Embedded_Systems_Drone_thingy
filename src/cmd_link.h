#ifndef CMD_LINK_H
#define CMD_LINK_H

// The two queues between the outside world and the control task, and the
// stop button's interrupt (ESP-IDF side of cmd.h).
//
//   web server task, button ISR -> command queue -> control task
//   control task -> reply queue -> web server task
//
// Nobody ever waits on either queue: a full one is reported or counted.

#include <stdbool.h>
#include <stdint.h>

#include "cmd.h"
#include "esp_err.h"

// Create the queues and arm the stop button. Call once from app_main, before
// the tasks that use them. If the button fails the queues still work.
esp_err_t cmd_link_init(void);

// Web server task: queue a command. False if the queue is full or missing.
bool cmd_link_send(const cmd_msg_t *m);

// Control task: next command, if any. Never blocks.
bool cmd_link_receive(cmd_msg_t *out);

// Control task: queue a reply. Never blocks; dropped and counted if full.
void cmd_link_reply(const cmd_reply_t *r);

// Web server task: next reply, if any. Never blocks.
bool cmd_link_next_reply(cmd_reply_t *out);

// Web server task: fire the stop input's real interrupt with no button or
// wiring, by pulling the pin low from inside the chip for a moment. False if
// the pin or its interrupt was not set up.
bool cmd_link_fire_stop_isr(void);

// Messages lost because a queue was full.
uint32_t cmd_link_dropped(void);

#endif // CMD_LINK_H

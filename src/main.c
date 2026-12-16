// Roll/pitch hold for takeoff and landing - the ESP32 does the levelling.
//
// Betaflight stays in normal ACRO mode and has MSP OVERRIDE on roll and pitch
// only (msp_override_channels_mask = 3). At 25 Hz the ESP32:
//   1. reads attitude (MSP_ATTITUDE) and the pilot's channels (MSP_RC),
//   2. runs its own angle loop: target = level, or a small pitch tilt from
//      the pitch stick; rotation rate = kp * error + integral (see hold.c),
//   3. sends the stick values that make Betaflight's acro rates produce that
//      rotation rate, with MSP_SET_RAW_RC.
// Throttle, yaw, ARM and all switches stay with the pilot's radio, and
// whenever the ESP32 is not levelling the pilot simply flies acro.
//
// Control goes back to the pilot when:
//   - the MSP OVERRIDE switch is turned off (Betaflight, immediately),
//   - the pilot gives full input on any axis (latched until the switch is
//     turned off and on again),
//   - the ESP32 loses attitude or pilot-channel data,
//   - the ESP32 dies: it stops sending and Betaflight 2026.6+ returns the
//     channels to the receiver after 300 ms. Older Betaflight (4.x, 2025.12)
//     keeps the last command instead, so there this firmware stays silent:
//     it never sends anything to the FC, not even the pilot's own sticks.
//     Don't assign MSP OVERRIDE on older Betaflight at all.
//
// While override is on, Betaflight reports our own values on ch1/ch2, so the
// radio must copy the pilot's roll/pitch sticks onto spare channels
// (CH_STICK_ROLL / CH_STICK_PITCH, fc_decode.h) for us to read. See
// docs/SETUP.md.
//
// LED (IO2): fast blink = no link to FC yet (start-up only, or UART set-up
// failed), on = levelling, slow blink = handed back to the pilot, double blink =
// hold disabled (Betaflight too old or its version unreadable, or tuning out
// of range), off = standby. A link lost later shows as off or slow blink.
//
// Tasks (budgets in docs/BUDGET.md):
//   hold  core 1, prio 19: the 25 Hz control loop. It only records numbers
//         (diag.h) and publishes one snapshot per cycle: no logging, heap or
//         extra blocking in the periodic loop.
//   mon   core 1, prio 2: prints the serial status from that snapshot and
//         supervises the control loop through the task watchdog.
//   load  core 1, prio 1: asleep except during the bench overload test.
//   Wi-Fi, lwIP, the web server and the telemetry sender stay on core 0 and
//   only read the snapshot, and can ask for a stop or a smaller tilt through
//   a queue (cmd_link.h). They never talk to the FC or engage the hold.

#include <inttypes.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "cmd.h"
#include "cmd_link.h"
#include "diag.h"
#include "fc_decode.h"
#include "hold.h"
#include "hold_cfg.h"
#include "load_test.h"
#include "msp.h"
#include "telemetry.h"

// ---- Wiring --------------------------------------------------------------
#define FC_UART     UART_NUM_2
#define FC_TX_PIN   17          // -> FC RX6
#define FC_RX_PIN   16          // <- FC TX6
#define FC_BAUD     115200
#define LED_PIN     GPIO_NUM_2

// Controller tuning: src/hold_cfg.h (shared with the host tests).

// Betaflight handles one MSP command per serial-task run (100 Hz), i.e. at
// most 100 commands/s per port (src/main/msp/msp_serial.c). Each loop sends
// 3 (attitude, RC, set RC), so 25 Hz = 75 commands/s leaves headroom.
#define LOOP_MS          40U        // 25 Hz
#define STALE_MS         150U       // data older than this is not trusted
#define REPLY_WAIT_MS    30U        // both replies should be in by ~20 ms
#define US_PER_MS        1000U
#define CMDS_PER_CYCLE   8U         // at most this many host commands per cycle (= queue length)

// The timing above is only what it says if each value is a whole number of
// RTOS ticks (CONFIG_FREERTOS_HZ = 100: 10 ms).
_Static_assert(((LOOP_MS * (uint32_t)configTICK_RATE_HZ) % 1000U) == 0U, "LOOP_MS is not a whole number of ticks");
_Static_assert(((REPLY_WAIT_MS * (uint32_t)configTICK_RATE_HZ) % 1000U) == 0U, "REPLY_WAIT_MS is not a whole number of ticks");
_Static_assert(((STALE_MS * (uint32_t)configTICK_RATE_HZ) % 1000U) == 0U, "STALE_MS is not a whole number of ticks");
_Static_assert(sizeof(TickType_t) == sizeof(uint32_t), "fc_fresh() expects 32-bit ticks");

// Start-up handshake with the FC (before the control loop runs).
#define FC_SETUP_TIMEOUT_MS  100U   // per request
#define FC_SETUP_MIN_LEN     3U     // MSP_API_VERSION / MSP_FC_VERSION reply: 3 bytes
#define FC_CALVER_MIN_MAJOR  25U    // 25.x and up are calendar versions (20xx)
#define FC_CALVER_YEAR_BASE  2000U

// LED patterns, in control cycles (40 ms) or milliseconds.
#define LED_DOUBLE_PERIOD    50U    // double blink every 2 s = hold disabled:
#define LED_DOUBLE_ON1_END   5U     //   on for cycles 0-4,
#define LED_DOUBLE_ON2_START 10U    //   off 5-9,
#define LED_DOUBLE_ON2_END   15U    //   on 10-14, off for the rest
#define LED_SLOW_HALF        25U    // 1 s on, 1 s off = handed back
#define NO_LINK_BLINK_MS     100U   // fast blink = no link to the FC
#define NO_LINK_BLINKS       6U     // toggles between handshake retries

// Control loop task: core 1, above lwIP (18) so network bursts can't delay
// it. Wi-Fi's own task (23) and lwIP are pinned to core 0 (sdkconfig).
#define CONTROL_CORE     1
#define CONTROL_PRIO     19U
#define CONTROL_STACK    6144U

// Monitor task: core 1 too, at low priority. On core 1 the only things that
// can hold it off are the control task (whose hang is exactly what the
// watchdog is for) and the brief IPC task; on core 0 a busy Wi-Fi could
// starve it and the watchdog would then reset a healthy system.
#define MON_CORE         1
#define MON_PRIO         2U         // above the FreeRTOS timer task (1)
#define MON_STACK        4096U
#define MON_PERIOD_MS    200U       // 5 Hz status line, as before
#define MON_LINK_EVERY   5U         // link-error line: at most once a second
#define MON_STATS_EVERY  25U        // timing + memory lines: every 5 s
#define MON_STALL_EVERY  5U         // "loop not updating": at most once a second
#define WDT_CHECK_EVERY  12U        // 2.4 s: about half the watchdog timeout
_Static_assert((2U * WDT_CHECK_EVERY * MON_PERIOD_MS) <= ((uint32_t)CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000U),
               "watchdog check must run at least twice per timeout");

// Boot counter in RTC memory that survives a software/watchdog/panic reset
// but is garbage after power-on: validated with a magic word.
#define BOOT_MAGIC       0x484F4C44U    // "HOLD"

typedef struct {
    uint32_t magic;
    uint32_t count;
} boot_record_t;

static RTC_NOINIT_ATTR boot_record_t s_boot;

static const char *const TAG = "hold";

// Set in app_main before any task that reads them is created.
static TaskHandle_t s_control_task;
static uint32_t s_boot_count;
static uint8_t s_reset_reason;

// Control-task heartbeat, bumped every cycle (and while waiting for the FC
// or blinking a fault), checked by the monitor before feeding the watchdog.
static atomic_uint s_heartbeat;

void app_main(void);

static void heartbeat(void)
{
    (void)atomic_fetch_add_explicit(&s_heartbeat, 1U, memory_order_relaxed);
}

static void led(bool on)
{
    // Status only: a failed LED write can't affect the hold.
    (void)gpio_set_level(LED_PIN, on ? 1U : 0U);
}

static void led_init(void)
{
    (void)gpio_reset_pin(LED_PIN);
    (void)gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);
}

// "No link" fast blink, for good: used when the hold can't run at all. The
// heartbeat keeps going: a broken UART is not something a reset fixes.
static void blink_no_link_forever(void)
{
    bool on = false;
    for (;;) {
        heartbeat();
        on = !on;
        led(on);
        vTaskDelay(pdMS_TO_TICKS(NO_LINK_BLINK_MS));
    }
}

// Snapshot fields that are known before the loop runs.
static telem_t idle_snapshot(const cmd_state_t *cs)
{
    telem_t t = {
        .stopped = cs->stopped, .tilt_deg = cs->tilt_deg, .load_on = load_test_running(),
        .uptime_ms = xTaskGetTickCount() * portTICK_PERIOD_MS,
        .att_age_ms = -1, .rc_age_ms = -1,
        .boot_count = s_boot_count, .reset_reason = s_reset_reason,
    };
    return t;
}

// Carry out waiting commands from the page or the stop button and answer each
// one. Bounded, and never waits: an empty queue costs one check.
static void run_commands(cmd_state_t *cs)
{
    cmd_msg_t m;
    for (uint32_t i = 0U; (i < CMDS_PER_CYCLE) && cmd_link_receive(&m); i++) {
        cmd_result_t res = cmd_apply(cs, &m);
        if ((m.type == CMD_LOAD) && (res == CMD_RES_OK) && !load_test_set(m.value == 1U)) {
            res = CMD_RES_BUSY;
        }
        const cmd_reply_t r = {
            .type = m.type, .src = m.src, .id = m.id, .result = res,
            .stopped = cs->stopped, .tilt_deg = cs->tilt_deg,
            .latency_us = (uint32_t)(esp_timer_get_time() - m.t_us),
        };
        cmd_link_reply(&r);
    }
}

// Before the periodic loop starts: logging here is fine (nothing to time
// yet, the hold isn't running, and a missing FC is worth a line each try).
static void wait_for_fc(cmd_state_t *cs)
{
    uint8_t buf[MSP_MAX_PAYLOAD];
    uint8_t len = 0U;
    bool ok = false;
    while (!ok) {
        heartbeat();
        ok = msp_request(MSP_API_VERSION, NULL, 0U, buf, sizeof buf, &len, FC_SETUP_TIMEOUT_MS) &&
             (len >= FC_SETUP_MIN_LEN);
        if (!ok) {
            ESP_LOGW(TAG, "No reply from FC on UART6");
            for (uint32_t i = 0U; i < NO_LINK_BLINKS; i++) {
                heartbeat();
                run_commands(cs);
                // Every pass, not once per retry: the page calls data that
                // stands still for 0.5 s stale.
                const telem_t t = idle_snapshot(cs);
                telemetry_publish(&t);
                led((i & 1U) != 0U);
                vTaskDelay(pdMS_TO_TICKS(NO_LINK_BLINK_MS));
            }
        }
    }
    ESP_LOGI(TAG, "FC link OK (MSP API %u.%u)", buf[1], buf[2]);
}

// Betaflight before 2026.6 (4.x, 2025.12) keeps the last MSP command forever
// if the ESP32 goes quiet, so a dead ESP32 would never hand back. 2026.6 added
// a 300 ms freshness check (RX_MSP_RC_FRAME_FRESH_MS in src/main/rx/msp.c).
// See fc_version_hands_back() for the version numbering.
static bool fc_hands_back_on_silence(void)
{
    uint8_t buf[MSP_MAX_PAYLOAD];
    uint8_t len = 0U;
    if (!msp_request(MSP_FC_VERSION, NULL, 0U, buf, sizeof buf, &len, FC_SETUP_TIMEOUT_MS) ||
        (len < FC_SETUP_MIN_LEN)) {
        ESP_LOGE(TAG, "Could not read Betaflight version: hold disabled");
        return false;
    }
    const uint8_t major = buf[0];
    const uint8_t minor = buf[1];
    const bool ok = fc_version_hands_back(major, minor);
    if (major >= FC_CALVER_MIN_MAJOR) {
        ESP_LOGI(TAG, "Betaflight %u.%u.%u", FC_CALVER_YEAR_BASE + major, minor, buf[2]);
    } else {
        ESP_LOGI(TAG, "Betaflight %u.%u.%u", major, minor, buf[2]);
    }
    if (!ok) {
        ESP_LOGE(TAG, "This Betaflight keeps the last command if the ESP32 dies: hold disabled. "
                      "Update to 2026.6 or later.");
    }
    return ok;
}

static int32_t age_ms(bool have, TickType_t now, TickType_t last)
{
    const uint32_t ms = (now - last) * portTICK_PERIOD_MS;
    return have ? (int32_t)ms : -1;
}

static void control_task(void *arg)
{
    (void)arg;
    const esp_err_t err = msp_init(FC_UART, FC_TX_PIN, FC_RX_PIN, FC_BAUD);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART to FC failed (%s): hold disabled", esp_err_to_name(err));
        blink_no_link_forever();
    }
    cmd_state_t cmds;
    cmd_state_init(&cmds, HOLD_CFG.max_pitch_stick_deg);
    wait_for_fc(&cmds);
    const bool fc_ok = fc_hands_back_on_silence();
    const bool cfg_ok = hold_cfg_valid(&HOLD_CFG);
    if (!cfg_ok) {
        ESP_LOGE(TAG, "Tuning in src/hold_cfg.h is out of range: hold disabled");
    }
    const bool hold_allowed = fc_ok && cfg_ok;

    hold_cfg_t cfg = HOLD_CFG;      // only the pitch tilt ever differs (cmd.h)
    hold_state_t st;
    hold_init(&st);

    const TickType_t loop_ticks = pdMS_TO_TICKS(LOOP_MS);   // exact (asserted above)
    const uint32_t reply_ticks = fc_ms_to_ticks(REPLY_WAIT_MS, (uint32_t)configTICK_RATE_HZ);
    const uint32_t stale_ticks = fc_ms_to_ticks(STALE_MS, (uint32_t)configTICK_RATE_HZ);

    float roll = 0.0f;
    float pitch = 0.0f;
    fc_rc_t rc = {0};
    TickType_t last_att = 0U;
    TickType_t last_rc = 0U;
    bool have_att = false;
    bool have_rc = false;
    TickType_t wake = xTaskGetTickCount();
    TickType_t prev_start = wake;
    hold_mode_t last_mode = HOLD_STANDBY;

    // Evidence, recorded here and printed by the monitor (diag.h).
    link_stats_t link = {0};
    loop_timing_t timing;
    loop_timing_init(&timing);
    loop_timing_t timing_load;      // cycles during the load test, kept apart
    loop_timing_init(&timing_load);
    mode_log_t modes;
    mode_log_init(&modes);
    int64_t prev_start_us = 0;      // 0: no previous cycle yet

    for (uint32_t tick = 0U;; tick++) {
        uint8_t buf[MSP_MAX_PAYLOAD];
        uint8_t len = 0U;
        heartbeat();
        const int64_t start_us = esp_timer_get_time();
        const TickType_t start = xTaskGetTickCount();
        const uint16_t loop_ms = (uint16_t)((start - prev_start) * portTICK_PERIOD_MS);
        prev_start = start;

        // 1. Drop anything still pending (last cycle's SET_RAW_RC ack, or a
        //    reply that missed its window: it would otherwise be read now and
        //    look fresh). Then ask for attitude and pilot channels together.
        //    Betaflight answers one command per 10 ms, so the replies arrive
        //    ~10 ms apart: take them in whatever order they come, until both
        //    are in. Data is stamped with this cycle's request time. A failed
        //    send is counted in the link stats; the data then just goes stale.
        msp_flush_input();
        (void)msp_send(MSP_ATTITUDE, NULL, 0U);
        (void)msp_send(MSP_RC, NULL, 0U);
        bool got_att = false;
        bool got_rc = false;
        bool waiting = true;
        while (waiting && !(got_att && got_rc)) {
            const TickType_t elapsed = xTaskGetTickCount() - start;
            uint8_t cmd = 0U;
            if (elapsed >= reply_ticks) {
                waiting = false;
            } else if (!msp_read_reply(&cmd, buf, sizeof buf, &len,
                                       (reply_ticks - elapsed) * portTICK_PERIOD_MS)) {
                waiting = false;
            } else if (cmd == MSP_ATTITUDE) {
                fc_att_t att;
                if (fc_decode_attitude(buf, len, &att)) {
                    roll = att.roll_deg;
                    pitch = att.pitch_deg;
                    last_att = start;
                    have_att = true;
                    got_att = true;
                    link.rx_att++;
                }
            } else if (cmd == MSP_RC) {
                // A frame with an implausible override channel is ignored
                // altogether (fc_decode_rc), so it reads as stale.
                if (fc_decode_rc(buf, len, &rc)) {
                    last_rc = start;
                    have_rc = true;
                    got_rc = true;
                    link.rx_rc++;
                } else {
                    link.rc_rejected++;
                }
            } else {
                link.rx_other++;    // reply to something else: skip
            }
        }
        if (!got_att) {
            link.att_timeouts++;
        }
        if (!got_rc) {
            link.rc_timeouts++;
        }
        const TickType_t now = xTaskGetTickCount();

        // 2. Control. Commands last, so a stop acts on this very cycle.
        run_commands(&cmds);
        cfg.max_pitch_stick_deg = cmds.tilt_deg;
        hold_in_t in = {
            .hold_allowed = hold_allowed,
            .stopped = cmds.stopped,
            .override_on = fc_override_on(rc.ovr_us),
            .rc_fresh = have_rc && fc_fresh(now, last_rc, stale_ticks),
            .att_fresh = have_att && fc_fresh(now, last_att, stale_ticks),
            .roll_deg = roll, .pitch_deg = pitch,
            .roll_us = rc.stick_roll_us, .pitch_us = rc.stick_pitch_us,
            .thr_us = rc.thr_us, .yaw_us = rc.yaw_us,
            .dt_s = (float)LOOP_MS / 1000.0f,   // nominal, not measured
        };
        hold_out_t o = hold_step(&cfg, &st, &in);

        // 3. Send roll/pitch (exactly 2 channels, so throttle can never be
        //    touched even if the override mask were set wider). With send
        //    false we stay silent and Betaflight falls back to the receiver.
        if (o.send) {
            const uint8_t rcb[4] = {
                (uint8_t)(o.rc_roll & 0xFFU), (uint8_t)(o.rc_roll >> 8U),
                (uint8_t)(o.rc_pitch & 0xFFU), (uint8_t)(o.rc_pitch >> 8U),
            };
            // Its empty ack is discarded by the flush at the top of the next
            // cycle. A failed send is counted; Betaflight times out on its own.
            (void)msp_send(MSP_SET_RAW_RC, rcb, (uint8_t)sizeof rcb);
        }

        // 4. Record (numbers only) and publish one snapshot: telemetry and
        //    the serial monitor read copies of it, never this task's state.
        const uint32_t now_ms = now * portTICK_PERIOD_MS;
        if (o.mode != last_mode) {
            mode_log_push(&modes, o.mode, o.reason, now_ms);
            last_mode = o.mode;
        }
        msp_stats_t ms;
        msp_get_stats(&ms);
        link.bad_crc = ms.bad_crc;
        link.error_reply = ms.error_reply;
        link.too_long = ms.too_long;
        link.tx_fail = ms.tx_fail;
        telemetry_publish(&(telem_t){
            .uptime_ms = now_ms,
            .fc_link = in.att_fresh || in.rc_fresh,
            .hold_allowed = hold_allowed,
            .stopped = cmds.stopped, .tilt_deg = cmds.tilt_deg,
            .out = o,
            .roll_deg = roll, .pitch_deg = pitch,
            .i_roll = st.i_roll, .i_pitch = st.i_pitch, .stall_s = st.stall_s,
            .thr_us = rc.thr_us, .yaw_us = rc.yaw_us, .ovr_us = rc.ovr_us,
            .stick_roll_us = rc.stick_roll_us, .stick_pitch_us = rc.stick_pitch_us,
            .att_age_ms = age_ms(have_att, now, last_att),
            .rc_age_ms = age_ms(have_rc, now, last_rc),
            .loop_ms = loop_ms,
            .link = link,
            .timing = timing,       // up to the previous cycle
            .timing_load = timing_load, .load_on = load_test_running(),
            .modes = modes,
            .boot_count = s_boot_count, .reset_reason = s_reset_reason,
        });

        // 5. LED
        const uint32_t ph = tick % LED_DOUBLE_PERIOD;
        if (!hold_allowed) {
            led((ph < LED_DOUBLE_ON1_END) || ((ph >= LED_DOUBLE_ON2_START) && (ph < LED_DOUBLE_ON2_END)));
        } else if (o.mode == HOLD_ACTIVE) {
            led(true);
        } else if (o.mode == HOLD_HANDBACK) {
            led(((tick / LED_SLOW_HALF) & 1U) != 0U);
        } else {
            led(false);     // standby
        }

        // 6. Timing: execution up to here, period from the last start.
        const uint32_t exec_us = (uint32_t)(esp_timer_get_time() - start_us);
        const uint32_t period_us = (prev_start_us != 0) ? (uint32_t)(start_us - prev_start_us) : 0U;
        prev_start_us = start_us;
        loop_timing_add(load_test_running() ? &timing_load : &timing, exec_us, period_us, LOOP_MS * US_PER_MS);

        if (xTaskDelayUntil(&wake, loop_ticks) == pdFALSE) {
            // The cycle overran its period: no catch-up burst, just start a
            // fresh period from now.
            wake = xTaskGetTickCount();
            link.overruns++;
        }
    }
}

// ---- Monitor: serial view + supervisor ---------------------------------------

static const char *reset_reason_name(uint8_t r)
{
    const char *s;
    switch ((esp_reset_reason_t)r) {
    case ESP_RST_POWERON:
        s = "power-on";
        break;
    case ESP_RST_EXT:
        s = "external pin";
        break;
    case ESP_RST_SW:
        s = "software restart";
        break;
    case ESP_RST_PANIC:
        s = "panic/exception (incl. task watchdog)";
        break;
    case ESP_RST_INT_WDT:
        s = "interrupt watchdog";
        break;
    case ESP_RST_TASK_WDT:
        s = "task watchdog";
        break;
    case ESP_RST_WDT:
        s = "other watchdog";
        break;
    case ESP_RST_DEEPSLEEP:
        s = "deep sleep";
        break;
    case ESP_RST_BROWNOUT:
        s = "brownout (supply dipped)";
        break;
    case ESP_RST_SDIO:
        s = "SDIO";
        break;
    case ESP_RST_UNKNOWN:
    default:
        s = "unknown";
        break;
    }
    return s;
}

static void print_mode_changes(const telem_t *t, uint32_t *seen)
{
    const uint32_t lost = mode_log_lost(&t->modes, *seen);
    if (lost > 0U) {
        ESP_LOGW(TAG, "(%" PRIu32 " earlier mode changes not shown)", lost);
    }
    for (uint32_t n = *seen + 1U; n <= t->modes.count; n++) {
        mode_event_t e;
        if (mode_log_get(&t->modes, n, &e)) {
            if (e.mode == HOLD_HANDBACK) {
                ESP_LOGW(TAG, "HANDBACK: %s", hold_reason_name(e.reason));
            } else {
                ESP_LOGI(TAG, "-> %s", hold_mode_name(e.mode));
            }
        }
    }
    *seen = t->modes.count;
}

static void print_status(const telem_t *t)
{
    const hold_out_t *o = &t->out;
    ESP_LOGI(TAG, "%-8s att %5.1f/%5.1f  tgt %4.1f/%4.1f  rate %5.1f/%5.1f  i %4.1f/%4.1f  %s %u/%u  thr %u yaw %u",
             hold_mode_name(o->mode), (double)t->roll_deg, (double)t->pitch_deg,
             (double)o->target_roll, (double)o->target_pitch,
             (double)o->rate_roll, (double)o->rate_pitch, (double)t->i_roll, (double)t->i_pitch,
             o->send ? "rc" : "silent", o->rc_roll, o->rc_pitch, t->thr_us, t->yaw_us);
}

static void print_link_errors(const link_stats_t *l)
{
    ESP_LOGW(TAG, "link: %" PRIu32 " bad crc, %" PRIu32 " error replies, %" PRIu32 " too long, %" PRIu32
                  " send fails, %" PRIu32 " RC rejected, timeouts att/rc %" PRIu32 "/%" PRIu32
                  "; %" PRIu32 " loop overruns",
             l->bad_crc, l->error_reply, l->too_long, l->tx_fail, l->rc_rejected,
             l->att_timeouts, l->rc_timeouts, l->overruns);
}

static void print_timing_and_memory(const telem_t *t)
{
    const loop_timing_t *tm = &t->timing;
    ESP_LOGI(TAG, "timing: exec min/avg/max %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us, period avg %" PRIu32
                  " us, max jitter %" PRIu32 " us, %" PRIu32 " deadline misses, %" PRIu32 " overruns; rx att/rc %"
                  PRIu32 "/%" PRIu32,
             (tm->exec_us.n > 0U) ? tm->exec_us.min : 0U, stat_avg(&tm->exec_us), tm->exec_us.max,
             stat_avg(&tm->period_us), tm->max_jitter_us, tm->deadline_misses, t->link.overruns,
             t->link.rx_att, t->link.rx_rc);
    const loop_timing_t *tl = &t->timing_load;
    if (tl->exec_us.n > 0U) {
        ESP_LOGI(TAG, "under load: exec min/avg/max %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us, max jitter %" PRIu32
                      " us, %" PRIu32 " deadline misses in %" PRIu32 " cycles",
                 tl->exec_us.min, stat_avg(&tl->exec_us), tl->exec_us.max, tl->max_jitter_us,
                 tl->deadline_misses, tl->exec_us.n);
    }
    // Stack high-water marks are in bytes on ESP-IDF.
    ESP_LOGI(TAG, "memory: heap free %" PRIu32 " min %" PRIu32 " largest %u; stack free hold %u mon %u telem %"
                  PRIu32 "; boot #%" PRIu32 " (%s)",
             esp_get_free_heap_size(), esp_get_minimum_free_heap_size(),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
             (unsigned)uxTaskGetStackHighWaterMark(s_control_task), (unsigned)uxTaskGetStackHighWaterMark(NULL),
             telemetry_sender_stack_free(), t->boot_count, reset_reason_name(t->reset_reason));
}

// Commands show up here too, so the serial log explains a hand-back.
static void print_commands(const telem_t *t, uint32_t dropped)
{
    ESP_LOGI(TAG, "commands: %s, pitch tilt limit %.1f deg, %" PRIu32 " dropped",
             t->stopped ? "STOPPED" : "hold allowed", (double)t->tilt_deg, dropped);
}

// Supervisor: this task, not the control task, is subscribed to the task
// watchdog, and it feeds it only if the control task's heartbeat moved since
// the last check. So the chip resets if (and only if) the control task stops
// cycling for 5-7.4 s (a hang, a deadlock, a stuck driver call): Wi-Fi or
// telemetry faults can't trip it, and the idle-task checks are off in
// sdkconfig so core-0 load can't either. A reset there is safe by design:
// the hung ESP32 is already silent, Betaflight 2026.6+ took roll/pitch back
// after 300 ms, and after the reboot the hold can't re-engage until the
// pilot has turned the override switch off (seen_off). The reboot is then
// visible: boot count and reset reason are printed and sent as telemetry.
static void monitor_task(void *arg)
{
    (void)arg;
    static telem_t t;               // only this task uses it; keeps it off the stack
    uint32_t modes_seen = 0U;
    link_stats_t link_logged = {0};
    uint32_t last_uptime = 0U;
    uint32_t stalled_for = 0U;
    bool stopped_seen = false;
    uint32_t tilt_seen = (uint32_t)(HOLD_CFG.max_pitch_stick_deg * 10.0f);      // tenths
    uint32_t dropped_seen = 0U;
    unsigned hb_seen = atomic_load_explicit(&s_heartbeat, memory_order_relaxed);
    const esp_err_t wdt = esp_task_wdt_add(NULL);
    if (wdt != ESP_OK) {
        ESP_LOGE(TAG, "Task watchdog not available (%s): control loop not supervised", esp_err_to_name(wdt));
    }
    TickType_t wake = xTaskGetTickCount();
    for (uint32_t n = 1U;; n++) {
        if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(MON_PERIOD_MS)) == pdFALSE) {
            wake = xTaskGetTickCount();     // printing ran long: no burst
        }
        telemetry_latest(&t);
        print_mode_changes(&t, &modes_seen);
        const uint32_t tilt = (uint32_t)((t.tilt_deg * 10.0f) + 0.5f);
        const uint32_t dropped = cmd_link_dropped();
        if ((t.uptime_ms > 0U) &&
            ((t.stopped != stopped_seen) || (tilt != tilt_seen) || (dropped != dropped_seen))) {
            print_commands(&t, dropped);
            stopped_seen = t.stopped;
            tilt_seen = tilt;
            dropped_seen = dropped;
        }

        const bool running = t.timing.exec_us.n > 0U;   // control loop has started
        if (running && (t.uptime_ms != last_uptime)) {
            print_status(&t);
            last_uptime = t.uptime_ms;
            stalled_for = 0U;
        } else if (running) {
            stalled_for++;
            if ((stalled_for % MON_STALL_EVERY) == 0U) {
                ESP_LOGE(TAG, "control loop not updating (last at %" PRIu32 " ms)", t.uptime_ms);
            }
        } else {
            // still starting up: wait_for_fc() logs for itself
        }
        if (((n % MON_LINK_EVERY) == 0U) && link_errors_changed(&t.link, &link_logged)) {
            print_link_errors(&t.link);
            link_logged = t.link;
        }
        if ((n % MON_STATS_EVERY) == 0U) {
            print_timing_and_memory(&t);
        }
        if ((wdt == ESP_OK) && ((n % WDT_CHECK_EVERY) == 0U)) {
            const unsigned hb = atomic_load_explicit(&s_heartbeat, memory_order_relaxed);
            if (hb != hb_seen) {
                (void)esp_task_wdt_reset();     // only fails if not subscribed
                hb_seen = hb;
            }
        }
    }
}

void app_main(void)
{
    // Why did we (re)start? An in-flight reboot must not be invisible.
    const esp_reset_reason_t why = esp_reset_reason();
    if ((why == ESP_RST_POWERON) || (s_boot.magic != BOOT_MAGIC)) {
        s_boot.magic = BOOT_MAGIC;
        s_boot.count = 0U;
    }
    s_boot.count++;
    s_boot_count = s_boot.count;
    s_reset_reason = (uint8_t)why;
    if (why == ESP_RST_POWERON) {
        ESP_LOGI(TAG, "Boot #%" PRIu32 " since power-on, reset reason: %s", s_boot_count, reset_reason_name(s_reset_reason));
    } else {
        ESP_LOGW(TAG, "Boot #%" PRIu32 " since power-on, reset reason: %s", s_boot_count, reset_reason_name(s_reset_reason));
    }

    // Hold first. Wi-Fi then starts on core 0 below the control task, so
    // radio calibration doesn't hold the loop up, but start-up is not
    // entirely invisible to it: flash/NVS operations at boot (NVS init, PHY
    // calibration data) can briefly stall both cores.
    led_init();
    // Queues before the tasks that use them. Called here, on core 0, so the
    // button's interrupt also runs there, away from the control loop.
    const esp_err_t cerr = cmd_link_init();
    if (cerr != ESP_OK) {
        ESP_LOGE(TAG, "Command queues or stop button failed (%s): hold unaffected", esp_err_to_name(cerr));
    }
    if (xTaskCreatePinnedToCore(control_task, "hold", CONTROL_STACK, NULL,
                                CONTROL_PRIO, &s_control_task, CONTROL_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Could not start the control task: hold disabled");
        blink_no_link_forever();
    }
    // The monitor only reads (snapshot, heartbeat, stack marks) and needs
    // s_control_task, set just above. If it can't start, the hold still runs,
    // only unsupervised and without the serial status.
    if (xTaskCreatePinnedToCore(monitor_task, "mon", MON_STACK, NULL,
                                MON_PRIO, NULL, MON_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Could not start the monitor task: no serial status, no watchdog");
    }
    if (load_test_init() != ESP_OK) {
        ESP_LOGW(TAG, "Load test not available");
    }
    telemetry_start();
}

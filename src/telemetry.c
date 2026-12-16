// Wi-Fi telemetry: access point + web page + WebSocket push. See telemetry.h.

#include "telemetry.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "cmd.h"
#include "cmd_link.h"

// ---- Settings ---------------------------------------------------------------
#define TELEM_SSID          "drone-telemetry"
#define TELEM_PASS          "dronetelem"    // WPA2, at least 8 characters
#define TELEM_CHANNEL       6U
// Transmit power in 0.25 dBm steps: 34 = 8.5 dBm (~7 mW), enough for tens of
// metres line of sight. Kept low on purpose: the ELRS receiver sits a few cm
// away on the same 2.4 GHz band. (sdkconfig also caps the PHY at its 10 dBm
// minimum, for the moment between esp_wifi_start() and this call.)
#define TELEM_TX_POWER_QDBM 34
#define TELEM_PERIOD_MS     100U            // 10 Hz
// Sender task: core 0 with Wi-Fi, below everything that matters. Stack: see
// docs/BUDGET.md (holds one telem_t copy; the JSON buffer is static).
#define TELEM_TASK_STACK    3072U
#define TELEM_TASK_PRIO     4U
#define TELEM_TASK_CORE     0
#define TELEM_MAX_STATIONS  2U
#define REPLIES_PER_SEND    8U              // command replies sent per 10 Hz sample
// /stats page. vTaskGetRunTimeStats() does not check its buffer, so the task
// count is checked first: a line is at most 40 bytes (name, count, percent).
#define STATS_LINE_MAX      40U
#define STATS_MAX_TASKS     24U
#define STATS_TABLE_SIZE    ((STATS_MAX_TASKS * STATS_LINE_MAX) + 1U)
#define STATS_SUMMARY_SIZE  896U

static const char *const TAG = "telem";

// web/index.html, embedded by CMake (EMBED_TXTFILES adds a terminating NUL).
extern const char page_start[] asm("_binary_index_html_start");

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static telem_t s_latest;
static httpd_handle_t s_httpd;
static atomic_bool s_send_pending;
static bool s_wifi_inited;          // esp_wifi_init() succeeded
static bool s_handler_registered;   // wifi_event registered
static TaskHandle_t s_sender;       // under s_lock: read from the monitor on core 1

void telemetry_publish(const telem_t *t)
{
    taskENTER_CRITICAL(&s_lock);
    s_latest = *t;
    taskEXIT_CRITICAL(&s_lock);
}

void telemetry_latest(telem_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_latest;
    taskEXIT_CRITICAL(&s_lock);
}

uint32_t telemetry_sender_stack_free(void)
{
    taskENTER_CRITICAL(&s_lock);
    TaskHandle_t h = s_sender;
    taskEXIT_CRITICAL(&s_lock);
    // Stack units are bytes on ESP-IDF.
    return (h != NULL) ? (uint32_t)uxTaskGetStackHighWaterMark(h) : 0U;
}

// ---- HTTP -------------------------------------------------------------------

// Logs a failed start-up step. True if `err` is ESP_OK.
static bool step_ok(esp_err_t err, const char *what)
{
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s failed: %s - telemetry off, hold unaffected", what, esp_err_to_name(err));
    }
    return err == ESP_OK;
}

static esp_err_t page_handler(httpd_req_t *req)
{
    // Header setters only fail on bad arguments (constants here); the send
    // below reports anything that matters.
    (void)httpd_resp_set_type(req, "text/html");
    (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, page_start, (ssize_t)strlen(page_start));
}

// Plain-text measurements for the resource summary: CPU time per task since
// boot, control-loop timing and free memory. Runs in the HTTP server's task on
// core 0 and only when asked for. For the bench, not for flight: the kernel
// scans every stack with its lock held while it fills the table, which can
// delay the control loop's next wake-up.
static esp_err_t stats_handler(httpd_req_t *req)
{
    static char table[STATS_TABLE_SIZE];    // static: only the httpd task runs this
    static char summary[STATS_SUMMARY_SIZE];
    static telem_t t;

    telemetry_latest(&t);       // before the table, so the scan isn't in the timing
    table[0] = '\0';
    if (uxTaskGetNumberOfTasks() <= STATS_MAX_TASKS) {
        vTaskGetRunTimeStats(table);
    }
    const loop_timing_t *tm = &t.timing;
    const loop_timing_t *tl = &t.timing_load;
    const int n = snprintf(summary, sizeof summary,
        "\nCPU %% is of one core: the tasks on each core add up to 100%%.\n\n"
        "uptime %" PRIu32 " ms\n"
        "Control loop, load test off (deadline 40000 us; exec includes waiting for the FC):\n"
        "exec min/avg/max %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us\n"
        "period avg %" PRIu32 " us, max jitter %" PRIu32 " us\n"
        "deadline misses %" PRIu32 ", cycles %" PRIu32 "\n\n"
        "Control loop during the load test:\n"
        "exec min/avg/max %" PRIu32 "/%" PRIu32 "/%" PRIu32 " us\n"
        "period avg %" PRIu32 " us, max jitter %" PRIu32 " us\n"
        "deadline misses %" PRIu32 ", cycles %" PRIu32 "\n\n"
        "overruns %" PRIu32 " in total\n"
        "heap free %" PRIu32 ", min %" PRIu32 ", largest %u\n"
        "stack free: httpd %u, telem %" PRIu32 "\n",
        t.uptime_ms, (tm->exec_us.n > 0U) ? tm->exec_us.min : 0U, stat_avg(&tm->exec_us), tm->exec_us.max,
        stat_avg(&tm->period_us), tm->max_jitter_us,
        tm->deadline_misses, tm->exec_us.n,
        (tl->exec_us.n > 0U) ? tl->exec_us.min : 0U, stat_avg(&tl->exec_us), tl->exec_us.max,
        stat_avg(&tl->period_us), tl->max_jitter_us, tl->deadline_misses, tl->exec_us.n,
        t.link.overruns,
        esp_get_free_heap_size(), esp_get_minimum_free_heap_size(),
        (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
        (unsigned)uxTaskGetStackHighWaterMark(NULL), telemetry_sender_stack_free());
    if ((n < 0) || ((size_t)n >= sizeof summary)) {
        return httpd_resp_send_500(req);
    }
    (void)httpd_resp_set_type(req, "text/plain");
    (void)httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr_chunk(req, (table[0] != '\0') ? table : "task table unavailable\n");
    if (err == ESP_OK) {
        err = httpd_resp_sendstr_chunk(req, summary);
    }
    if (err == ESP_OK) {
        err = httpd_resp_sendstr_chunk(req, NULL);      // end of response
    }
    return err;
}

// Answer one viewer straight away, for commands that never reach the control
// task: not understood, or the queue is full.
static esp_err_t reply_now(httpd_req_t *req, const cmd_msg_t *m, cmd_result_t res)
{
    static char json[CMD_JSON_MAX];     // static: only the httpd task runs this
    static telem_t t;
    telemetry_latest(&t);
    const cmd_reply_t r = {
        .type = m->type, .src = CMD_SRC_PAGE, .id = m->id, .result = res,
        .stopped = t.stopped, .tilt_deg = t.tilt_deg,
    };
    const int n = cmd_reply_json(&r, json, sizeof json);
    if (n < 0) {
        return ESP_OK;
    }
    httpd_ws_frame_t f = {
        .final = true, .type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)json, .len = (size_t)n,
    };
    return httpd_ws_send_frame(req, &f);
}

// A message from the page is one command (cmd.h). It is only checked and
// queued here; the control task carries it out in its next cycle and its
// reply comes back through the other queue (ws_broadcast). (The
// WebSocket handshake itself is answered by the server and never reaches
// this handler: esp_http_server/src/httpd_uri.c, IDF 6.1.)
static esp_err_t ws_handler(httpd_req_t *req)
{
    const int64_t now = esp_timer_get_time();
    uint8_t buf[CMD_TEXT_MAX];
    httpd_ws_frame_t f = {.payload = buf};
    esp_err_t err = httpd_ws_recv_frame(req, &f, 0U);
    if ((err != ESP_OK) || (f.len > sizeof buf)) {
        return ESP_FAIL;
    }
    if (f.len != 0U) {
        err = httpd_ws_recv_frame(req, &f, f.len);
    }
    if ((err != ESP_OK) || (f.type != HTTPD_WS_TYPE_TEXT)) {
        return err;
    }
    cmd_msg_t m = {.type = CMD_STOP, .src = CMD_SRC_PAGE, .t_us = now};
    if (!cmd_parse((const char *)buf, f.len, &m)) {
        err = reply_now(req, &m, CMD_RES_BAD);
    } else if (m.type == CMD_ISR_TEST) {
        // Fired from here, not from the control task, so the stop takes the
        // same path as a real press: ISR, queue, next control cycle.
        ESP_LOGI(TAG, "page command: fire the stop interrupt");
        err = reply_now(req, &m, cmd_link_fire_stop_isr() ? CMD_RES_OK : CMD_RES_BUSY);
    } else if (!cmd_link_send(&m)) {
        err = reply_now(req, &m, CMD_RES_BUSY);
    } else {
        // queued: the control task answers
        ESP_LOGI(TAG, "page command \"%.*s\"", (int)f.len, (const char *)buf);
    }
    return err;
}

// Send one text frame to every connected page.
static void send_to_pages(const int *fds, size_t nfds, char *text, int len)
{
    httpd_ws_frame_t f = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = (size_t)len,
    };
    for (size_t i = 0U; i < nfds; i++) {
        if (httpd_ws_get_fd_info(s_httpd, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            if (httpd_ws_send_frame_async(s_httpd, fds[i], &f) != ESP_OK) {
                // A viewer that can't keep up: drop it, the page reconnects.
                (void)httpd_sess_trigger_close(s_httpd, fds[i]);
            }
        }
    }
}

// Runs in the HTTP server's task (httpd_queue_work), so it never races the
// server's own socket handling.
static void ws_broadcast(void *arg)
{
    (void)arg;
    static uint32_t seq;
    static char json[TELEM_JSON_MAX];
    static telem_t t;               // static: keeps ~0.4 kB off the httpd stack

    taskENTER_CRITICAL(&s_lock);
    t = s_latest;
    taskEXIT_CRITICAL(&s_lock);
    atomic_store(&s_send_pending, false);

    const uint32_t this_seq = seq;
    seq++;
    int n = telem_json(&t, this_seq, json, sizeof json);
    if (n < 0) {
        return;
    }
    int fds[8];
    size_t nfds = sizeof fds / sizeof fds[0];
    if (httpd_get_client_list(s_httpd, &nfds, fds) != ESP_OK) {
        return;
    }
    send_to_pages(fds, nfds, json, n);

    // Then the control task's answers to commands. Taken even with nobody
    // connected, so a page that joins later isn't sent old ones.
    static char ack[CMD_JSON_MAX];
    cmd_reply_t r;
    for (uint32_t i = 0U; (i < REPLIES_PER_SEND) && cmd_link_next_reply(&r); i++) {
        const int len = cmd_reply_json(&r, ack, sizeof ack);
        if (len > 0) {
            send_to_pages(fds, nfds, ack, len);
        }
    }
}

static bool http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.core_id = 0;                // keep off the control loop's core
    cfg.max_open_sockets = 4U;
    cfg.lru_purge_enable = true;    // a phone that vanished doesn't block new viewers
    cfg.send_wait_timeout = 1U;      // s: don't stall on a viewer that walked out of range
    cfg.recv_wait_timeout = 2U;
    if (httpd_start(&s_httpd, &cfg) != ESP_OK) {
        s_httpd = NULL;
        return false;
    }
    static const httpd_uri_t page = {.uri = "/", .method = HTTP_GET, .handler = page_handler};
    static const httpd_uri_t ws = {
        .uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true,
    };
    bool ok = step_ok(httpd_register_uri_handler(s_httpd, &page), "register /");
    if (ok) {
        ok = step_ok(httpd_register_uri_handler(s_httpd, &ws), "register /ws");
    }
    static const httpd_uri_t stats = {.uri = "/stats", .method = HTTP_GET, .handler = stats_handler};
    if (ok) {
        ok = step_ok(httpd_register_uri_handler(s_httpd, &stats), "register /stats");
    }
    return ok;
}

static void sender_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TELEM_PERIOD_MS));
        // At most one send queued at a time: if the server is busy we skip a
        // sample instead of piling them up.
        if (!atomic_exchange(&s_send_pending, true)) {
            if (httpd_queue_work(s_httpd, ws_broadcast, NULL) != ESP_OK) {
                atomic_store(&s_send_pending, false);
            }
        }
    }
}

// ---- Wi-Fi ------------------------------------------------------------------

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        const wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "Station " MACSTR " joined", MAC2STR(e->mac));
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        const wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGI(TAG, "Station " MACSTR " left", MAC2STR(e->mac));
    } else {
        // other Wi-Fi events: not interesting
    }
}

// Undo whatever got started, so "telemetry off" really means the radio is
// off (not an access point left beaconing). Safe to call at any point.
static void telemetry_stop(void)
{
    if (s_httpd != NULL) {
        (void)httpd_stop(s_httpd);      // nothing more to do if it fails
        s_httpd = NULL;
    }
    if (s_handler_registered) {
        (void)esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event);
        s_handler_registered = false;
    }
    if (s_wifi_inited) {
        (void)esp_wifi_stop();          // ESP_ERR_WIFI_NOT_STARTED is fine here
        (void)esp_wifi_deinit();
        s_wifi_inited = false;
    }
}

static bool wifi_start(void)
{
    esp_err_t err = nvs_flash_init();   // Wi-Fi keeps its PHY calibration here
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        (void)nvs_flash_erase();        // the init below reports any failure
        err = nvs_flash_init();
    }
    bool ok = step_ok(err, "nvs_flash_init");
    if (ok) {
        ok = step_ok(esp_netif_init(), "esp_netif_init");
    }
    if (ok) {
        ok = step_ok(esp_event_loop_create_default(), "esp_event_loop_create_default");
    }
    if (ok && (esp_netif_create_default_wifi_ap() == NULL)) {
        ESP_LOGE(TAG, "esp_netif_create_default_wifi_ap failed - telemetry off, hold unaffected");
        ok = false;
    }
    if (ok) {
        wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
        ok = step_ok(esp_wifi_init(&init), "esp_wifi_init");
        s_wifi_inited = ok;
    }
    if (ok) {
        ok = step_ok(esp_wifi_set_storage(WIFI_STORAGE_RAM), "esp_wifi_set_storage");
    }
    if (ok) {
        ok = step_ok(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL),
                     "esp_event_handler_register");
        s_handler_registered = ok;
    }
    if (ok) {
        wifi_config_t ap = {
            .ap = {
                .ssid = TELEM_SSID,
                .ssid_len = sizeof TELEM_SSID - 1U,
                .password = TELEM_PASS,
                .channel = TELEM_CHANNEL,
                .authmode = WIFI_AUTH_WPA2_PSK,
                .max_connection = TELEM_MAX_STATIONS,
            },
        };
        ok = step_ok(esp_wifi_set_mode(WIFI_MODE_AP), "esp_wifi_set_mode");
        if (ok) {
            ok = step_ok(esp_wifi_set_config(WIFI_IF_AP, &ap), "esp_wifi_set_config");
        }
    }
    if (ok) {
        ok = step_ok(esp_wifi_start(), "esp_wifi_start");
    }
    if (ok) {
        ok = step_ok(esp_wifi_set_max_tx_power(TELEM_TX_POWER_QDBM), "esp_wifi_set_max_tx_power");
    }
    return ok;  // on false the caller undoes what was started (telemetry_stop)
}

void telemetry_start(void)
{
    atomic_init(&s_send_pending, false);
    if (!wifi_start()) {
        telemetry_stop();
        return;
    }
    if (!http_start()) {
        ESP_LOGE(TAG, "HTTP server failed - telemetry off, hold unaffected");
        telemetry_stop();
        return;
    }
    TaskHandle_t h = NULL;
    if (xTaskCreatePinnedToCore(sender_task, "telem", TELEM_TASK_STACK, NULL, TELEM_TASK_PRIO,
                                &h, TELEM_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Sender task failed - telemetry off, hold unaffected");
        telemetry_stop();
        return;
    }
    taskENTER_CRITICAL(&s_lock);
    s_sender = h;
    taskEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "Telemetry: join Wi-Fi \"%s\" (password \"%s\"), open http://192.168.4.1",
             TELEM_SSID, TELEM_PASS);
}

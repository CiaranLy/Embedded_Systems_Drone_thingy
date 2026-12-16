// Command and reply queues, stop button interrupt. See cmd_link.h.

#include "cmd_link.h"

#include <stdatomic.h>
#include <stddef.h>

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Push button between this pin and GND (silkscreen D2). Internal pull-up, so
// with nothing connected it never fires. Not a strapping pin. The output side
// is open-drain and normally released: it can only pull low, like the button
// does, so a wire to GND is always safe.
#define STOP_BUTTON_PIN     GPIO_NUM_25
// Edges closer together than this are contact bounce.
#define STOP_DEBOUNCE_US    200000
#define SELF_TEST_PULSE_US  10U
// The control task empties the command queue every 40 ms.
#define CMD_QUEUE_LEN       8U
#define REPLY_QUEUE_LEN     8U

static QueueHandle_t s_commands;
static QueueHandle_t s_replies;
static atomic_uint s_dropped;
static bool s_button_ready;         // set before the tasks start, then only read

static void count_drop(void)
{
    (void)atomic_fetch_add_explicit(&s_dropped, 1U, memory_order_relaxed);
}

// Falling edge on the stop button. Only timestamps the press and queues it:
// the control task decides what a stop means. It goes to the front so a stop
// overtakes any page commands still waiting.
static void stop_button_isr(void *arg)
{
    (void)arg;
    static int64_t last_us = -STOP_DEBOUNCE_US;
    const int64_t now = esp_timer_get_time();       // safe in an ISR
    if ((now - last_us) >= STOP_DEBOUNCE_US) {
        last_us = now;
        const cmd_msg_t m = {.type = CMD_STOP, .src = CMD_SRC_BUTTON, .t_us = now};
        BaseType_t woken = pdFALSE;
        if (xQueueSendToFrontFromISR(s_commands, &m, &woken) != pdTRUE) {
            count_drop();
        }
        portYIELD_FROM_ISR(woken);
    }
}

static esp_err_t button_init(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << (unsigned)STOP_BUTTON_PIN,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    (void)gpio_set_level(STOP_BUTTON_PIN, 1U);      // released before it becomes an output
    esp_err_t err = gpio_config(&io);
    if (err == ESP_OK) {
        err = gpio_install_isr_service(0);
    }
    if (err == ESP_OK) {
        err = gpio_isr_handler_add(STOP_BUTTON_PIN, stop_button_isr, NULL);
    }
    s_button_ready = (err == ESP_OK);
    return err;
}

esp_err_t cmd_link_init(void)
{
    s_commands = xQueueCreate(CMD_QUEUE_LEN, sizeof(cmd_msg_t));
    s_replies = xQueueCreate(REPLY_QUEUE_LEN, sizeof(cmd_reply_t));
    if ((s_commands == NULL) || (s_replies == NULL)) {
        return ESP_ERR_NO_MEM;      // every call below then does nothing
    }
    return button_init();
}

bool cmd_link_send(const cmd_msg_t *m)
{
    const bool ok = (s_commands != NULL) && (xQueueSendToBack(s_commands, m, 0U) == pdTRUE);
    if (!ok) {
        count_drop();
    }
    return ok;
}

bool cmd_link_receive(cmd_msg_t *out)
{
    return (s_commands != NULL) && (xQueueReceive(s_commands, out, 0U) == pdTRUE);
}

void cmd_link_reply(const cmd_reply_t *r)
{
    if ((s_replies == NULL) || (xQueueSendToBack(s_replies, r, 0U) != pdTRUE)) {
        count_drop();
    }
}

bool cmd_link_next_reply(cmd_reply_t *out)
{
    return (s_replies != NULL) && (xQueueReceive(s_replies, out, 0U) == pdTRUE);
}

bool cmd_link_fire_stop_isr(void)
{
    if (!s_button_ready) {
        return false;
    }
    // The falling edge is latched by the GPIO hardware, so the pulse only has
    // to be long enough for the pin to follow.
    (void)gpio_set_level(STOP_BUTTON_PIN, 0U);
    esp_rom_delay_us(SELF_TEST_PULSE_US);
    (void)gpio_set_level(STOP_BUTTON_PIN, 1U);
    return true;
}

uint32_t cmd_link_dropped(void)
{
    return (uint32_t)atomic_load_explicit(&s_dropped, memory_order_relaxed);
}

// Deliberate CPU overload for timing evidence. See load_test.h.

#include "load_test.h"

#include <stdatomic.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LOAD_CORE   1           // the control loop's core: the hard case
#define LOAD_PRIO   1U          // below mon (2) and hold (19)
#define LOAD_STACK  2048U
#define LOAD_CHUNK  1000U       // additions between checks of the time

static TaskHandle_t s_task;
static atomic_bool s_running;

static void load_task(void *arg)
{
    (void)arg;
    volatile uint32_t sink = 0U;        // volatile: the work can't be optimised away
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);      // asleep until asked
        const TickType_t start = xTaskGetTickCount();
        while (atomic_load(&s_running) && ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(LOAD_TEST_MS))) {
            for (uint32_t i = 0U; i < LOAD_CHUNK; i++) {
                sink = sink + i;
            }
        }
        atomic_store(&s_running, false);
    }
}

esp_err_t load_test_init(void)
{
    return (xTaskCreatePinnedToCore(load_task, "load", LOAD_STACK, NULL, LOAD_PRIO, &s_task, LOAD_CORE) == pdPASS)
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

bool load_test_set(bool on)
{
    if (s_task == NULL) {
        return false;
    }
    const bool was = atomic_exchange(&s_running, on);
    if (on && !was) {
        (void)xTaskNotifyGive(s_task);
    }
    return true;
}

bool load_test_running(void)
{
    return atomic_load(&s_running);
}

#ifndef LOAD_TEST_H
#define LOAD_TEST_H

// Timing evidence: deliberately overload a low-priority task and see whether
// the control loop still meets its deadlines. The task runs on the control
// loop's own core (1) at priority 1, below everything that matters there, and
// takes every cycle the others leave. It stops by itself after LOAD_TEST_MS.
// Bench only.

#include <stdbool.h>

#include "esp_err.h"

#define LOAD_TEST_MS 30000U

// Create the (sleeping) task. Call once from app_main.
esp_err_t load_test_init(void);

// Start or stop the overload (starting twice changes nothing). Never blocks. False if the
// task could not be created.
bool load_test_set(bool on);

bool load_test_running(void);

#endif // LOAD_TEST_H

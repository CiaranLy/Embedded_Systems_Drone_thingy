# MISRA C:2012 notes

**This is not a compliance claim.** The project files in `src/` were reviewed
by hand against MISRA C:2012 (with Amendments 1-2) and cleaned up where that
was mechanical and behaviour-preserving. No MISRA checker has been run, so
violations may remain. ESP-IDF and FreeRTOS headers/macros are out of scope.
Advisory Rule 15.5 (single exit) and Directive 4.6 (`float32_t`-style
typedefs) were deliberately not pursued.

## Accepted deviations

| Rule | Where | Rationale |
|---|---|---|
| R17.1, R21.6 | `telem_json.c` `put()` (`vsnprintf`) | One varargs writer, literal formats only, bounded by the space left, host-tested for every short buffer size; telemetry only, never on the control path. ESP-IDF's `ESP_LOGx` are also printf-family. |
| R1.2 | `telemetry.c` (`asm` label for the embedded page); `main.c` `RTC_NOINIT_ATTR` (section attribute for the boot counter); ESP-IDF macros (`ESP_LOGx`, `MAC2STR`, ...) | Needed to reach the linker symbol CMake creates; framework macros use GCC extensions. |
| R1.4 (Amd 2) | `telemetry.c`, `main.c` `<stdatomic.h>` | `atomic_bool` for the flag shared by the sender and HTTP tasks, `atomic_uint` for the control-loop heartbeat read by the watchdog monitor; a plain `volatile` is not race-free. |
| R11.5 | `telemetry.c` `wifi_event()` | ESP event data arrives as `void *` and must be converted to the event's struct. |
| R15.5 (advisory) | many functions | Guard-clause early returns kept where they make the code clearer. |
| Dir 4.6 | ESP-IDF API boundaries; `float` throughout | `int`, `char` and `float` are what the framework and the C library take. |
| Dir 4.12, R21.3 | Wi-Fi, lwIP, HTTP server, FreeRTOS task creation | The framework allocates at start-up; our code calls no allocator. |
| R2.7 | task and event callbacks | Signatures are fixed by FreeRTOS/ESP-IDF; unused parameters are cast to `void`. |
| R19.2 (advisory) | `telemetry.c` `wifi_config_t` | ESP-IDF's Wi-Fi configuration type is a union. |
| Dir 1.1 (impl.-defined) | `fc_decode.c` `tenths_deg()` | The one `uint16_t` -> `int16_t` conversion: MSP_ATTITUDE is two's complement on the wire, and GCC defines the conversion as modulo 2^16. |

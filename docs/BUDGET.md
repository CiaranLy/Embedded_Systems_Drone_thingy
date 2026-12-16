# RAM and timing budgets

**The control loop has not been measured yet.** The only measured values
here are stack and heap readings from the 2026-12-11 boot log, taken with the
flight controller unpowered: the periodic loop never ran, so treat them as a
best case and take them again with the FC connected. The
other numbers come from the source, from line-rate arithmetic, or from the
framework's configuration. The rule from the lectures: keep at least 25%
headroom on every budget, and keep the budget in the repository next to the
code.

## How to fill the measured columns

Connect USB (battery out for the bench, or a USB pack in flight) and run
`pio run -t monitor`. About every 5 s the monitor task prints:

```
I (..) hold: timing: exec min/avg/max A/B/C us, period avg P us, max jitter J us, M deadline misses, O overruns; rx att/rc X/Y
I (..) hold: memory: heap free F min Fmin largest L; stack free hold H mon N telem T; boot #K (reason)
```

- The `stack free` values are high-water marks: the least free stack each
  task has ever had, in bytes. Used = configured - free.
- `C` (worst execution time) is the control loop's C below.
- `heap ... min` is the lowest the heap has been since boot.

CPU time per task (`vTaskGetRunTimeStats()`), with the same timing numbers, is
at **http://192.168.4.1/stats** on the ESP32's own Wi-Fi, so it can be read
while the USB cable powers the flight controller. Reload it for new values.
The counters run from boot and wrap after about 71 minutes. Bench only: filling
the table can briefly delay the control loop.

Take readings after a few minutes covering standby, hold, hand-back and a
page open on a phone with Recording on (the heaviest Wi-Fi load). The JSON
fields `exmax`, `miss` and `orun` carry the same timing numbers to the page.

## RAM

| Item | Size (bytes) | How it was sized | Measured |
|---|---|---|---|
| `hold` task stack (control loop) | 6144 | one 360 B snapshot built for publishing, 64 B reply buffer, 264 B MSP parser inside `msp_read_reply`, hold state; start-up `ESP_LOGx` calls (printf with floats, ~1.5-2 kB). Roughly 2.5 kB estimated, so over 25% headroom | free: 3864 (FC unpowered, loop not running) |
| `mon` task stack (serial monitor + watchdog) | 4096 | `ESP_LOGx` with floats (~1.5-2 kB); the snapshot copy is static, not on the stack | free: 3028 (FC unpowered) |
| `telem` task stack (10 Hz sender) | 3072 | only queues work for the HTTP server; no snapshot copy | free: 1964 (FC unpowered) |
| `load` task stack (overload test) | 2048 | one counting loop, no calls that log | free: _to be measured_ |
| HTTP server task stack | 4096 | ESP-IDF default (`HTTPD_DEFAULT_CONFIG`); `ws_broadcast`'s snapshot and JSON are static, not on this stack | not reported (no cheap task handle) |
| UART2 RX ring buffer | 512 | ~60 bytes come back per cycle; flushed every cycle | n/a |
| UART2 TX buffer | 0 | writes go straight into the 128-byte hardware FIFO; frames are at most 70 bytes | n/a |
| Telemetry JSON buffer (static) | 832 | worst case 622 bytes + NUL (host test), over 25% headroom | checked by host test |
| Snapshot `telem_t` | 360 each | 6 copies: published (`s_latest`), four static (sender, monitor, `/stats`, command replies), and a temporary on the control stack | n/a |
| Command and reply queues | 8 messages each | emptied every 40 ms and every 100 ms; created at start-up, never waited on. A full queue is answered `busy` or counted as dropped | dropped count on the serial log |
| Wi-Fi, lwIP, event loop, HTTP server internals | framework | allocated by ESP-IDF at start-up; our code allocates nothing after that | free: about 201 kB (FC unpowered); `min` / `largest` _to be measured_ |

Headroom check, once measured: for each stack, (configured - used) /
configured must be at least 25%; for the heap, `min` should stay well above
zero after a long run with a viewer connected. `largest` shows fragmentation.

## Timing

Tick: 10 ms (`CONFIG_FREERTOS_HZ` = 100). UART to the FC: 115200 baud 8N1 =
10 bits per byte = 86.8 us per byte.

### Tasks

| Task | Core | Prio | Period T | Deadline D | Class | C (CPU per run) | Measured |
|---|---|---|---|---|---|---|---|
| `hold` control loop | 1 | 19 | 40 ms | 40 ms | firm: a missed cycle is counted (`miss`, `orun`); stale data or a stuck loop ends in hand-back to the pilot | _to be measured_ (estimate: a few hundred us) | `exec max` |
| `mon` serial monitor + watchdog | 1 | 2 | 200 ms | 200 ms | soft | up to ~15 ms per status line (console output is written synchronously at 115200) | n/a |
| `load` overload test (bench only, else asleep) | 1 | 1 | on request | - | none | all spare time for 30 s | `under load` line, `/stats` |
| `telem` sender | 0 | 4 | 100 ms | 100 ms | soft: a busy server means a skipped sample | queues one job | n/a |
| HTTP server, lwIP (18), Wi-Fi (23), event loop | 0 | framework | event-driven | - | soft | framework | n/a |

**Rate-monotonic order.** On core 1 the shorter period has the higher
priority (control 40 ms at 19, monitor 200 ms at 2), as rate-monotonic
requires. Core 0 holds only telemetry and framework tasks, and no control
work, so a core-0 overload delays telemetry, never the hold.

### Stop button interrupt

GPIO interrupt on core 0 (installed from `app_main`), away from the control
loop. It reads the clock, ignores edges within 200 ms of the last one
(bounce), and puts one message at the front of the command queue with
`xQueueSendToFrontFromISR`. No loops, no logging, no waiting.

Press to action: the control task reads the queue once per cycle, after its
replies are in, so at most about one period (40 ms) plus the spread of the
reply wait (0-30 ms): about 70 ms. The measured time is in every reply (`us`)
and on the page. _To be measured._

### Control loop, one cycle

| Part | Time | CPU or blocked |
|---|---|---|
| Send two requests (2 x 6 bytes) | 1.04 ms on the wire | CPU only to fill the FIFO; the wire time overlaps the wait below |
| Wait for both replies | at most 30 ms (`REPLY_WAIT_MS`); typically ~20 ms (Betaflight answers one command per 10 ms) | **blocked**, not CPU: the driver's interrupt wakes the task once the line has been idle for 10 byte times (~0.87 ms) or 120 bytes are waiting, so about once per reply |
| Replies on the wire: attitude 12 bytes, RC ~42 bytes (16-18 channels) | 1.04 ms + ~3.6 ms | inside the wait |
| Parse ~54 bytes, decode, `hold_step` (two 30-step bisections), publish | _to be measured_ | CPU |
| Send `MSP_SET_RAW_RC` (10 bytes) | 0.87 ms on the wire | CPU only to fill the FIFO |

So the time from the start of a cycle to its end is at most
30 ms (blocked) + C(cpu) + the FIFO fills. With C(cpu) estimated at a few
hundred microseconds, that is about 31 ms against D = 40 ms: about 22%
spare. The measured `exec max` must stay at or below 30 ms (25% under D).

### Utilisation (core 1)

U = sum(C / T), counting CPU time only; the 30 ms reply wait is blocked
time, during which core 1 runs the monitor or idles.

- Control: C_hold / 40 ms. _To be measured._ At an estimated 0.5 ms that is 1.25%.
- Monitor: about 15 ms of console output per 200 ms is 7.5% (worst, with a
  timing/memory line on top every 5 s).
- U(core 1) is about 9% plus the measured C_hold / 40 ms, far below the
  rate-monotonic bound for two tasks (2(2^(1/2) - 1) = 82.8%).

### Response-time iteration (core 1)

The standard iteration: R(0) = C_i + B_i, then
R(n+1) = C_i + B_i + sum over higher-priority tasks j of ceil(R(n)/T_j) * C_j,
until it stops changing.

- **Control (highest application priority on core 1).** The only
  higher-priority task there is the IPC task, which is event-driven and
  short, so it is ignored. B is the 30 ms self-suspension for the replies,
  plus up to about 5 us of spinlock hold while the monitor copies the
  snapshot on the same core. R = C_hold + 30 ms, about 31 ms; check
  R <= D = 40 ms. _C_hold to be measured._
- **Monitor.** R(0) = C_mon = 15 ms.
  R(1) = 15 + ceil(15/40) * C_hold = 15 ms + C_hold.
  R(2) = 15 + ceil((15 + C_hold)/40) * C_hold, which is the same value, so
  it has converged: R is about 15.5 ms against D = 200 ms. The control
  task's 30 ms waits are blocked time and don't add to the monitor's
  response.

### Watchdog

The task watchdog times out after 5 s (`CONFIG_ESP_TASK_WDT_TIMEOUT_S`). The
monitor checks the control task's heartbeat every 2.4 s and feeds the
watchdog only if it moved. A control task that stops cycling therefore
resets the chip 5-7.4 s after it stops (5 s after the last feed, and the
last feed can come up to 2.4 s after the last heartbeat). That reset is visible afterwards as
`boot #N (task watchdog)` / `panic` on the serial line and as `boot` / `rst`
in the telemetry JSON.

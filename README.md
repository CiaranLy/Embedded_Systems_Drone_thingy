# ESP32 roll/pitch hold for a Betaflight quadcopter

A FireBeetle ESP32 holds a small quadcopter level during takeoff and landing.
It reads the drone's attitude from the flight controller 25 times a second and
sends back the roll and pitch stick values that bring it level. The pilot keeps
throttle, yaw and arming, and can take roll and pitch back at any time.

It holds the drone's *angle*, not its position or height: a level drone can
still drift sideways.

Built with ESP-IDF and FreeRTOS for CS4447 Embedded Real-Time Systems.

## How it works

```
radio --ELRS--> Betaflight flight controller <--MSP, UART--> ESP32 <--Wi-Fi--> phone page
```

Each 40 ms cycle, the control task asks the flight controller for attitude and
the pilot's channels, works out a rotation rate that corrects the tilt, and
sends the matching stick values.

| Task | Core | Priority | Period | Job |
|---|---|---|---|---|
| `hold` | 1 | 19 | 40 ms | Control loop |
| `mon` | 1 | 2 | 200 ms | Serial log, feeds the watchdog |
| `load` | 1 | 1 | on request | CPU overload test, bench only |
| `telem` | 0 | 4 | 100 ms | Queues telemetry for the web server |

Wi-Fi, TCP/IP and the web server also run on core 0, away from the control loop.

- **Queues:** commands from the phone page and the stop button reach `hold`
  through one queue; its replies go back through another.
- **Interrupts:** the stop input's ISR (IO25) timestamps the edge and queues a
  stop. A button can be wired to it; the phone page can also fire it from
  inside the chip.
  The ESP-IDF UART driver's ISR receives the flight controller's replies.
- **Fail-safe:** if the ESP32 stops sending, Betaflight 2026.6 or later returns
  roll and pitch to the pilot after 300 ms. On older versions the firmware
  sends nothing at all.

## Measured on the board (16 December 2026)

| | Normal, 74 min | CPU overloaded, 30 s |
|---|---|---|
| Cycle time min / avg / max | 15.5 / 20.6 / 26.0 ms | 15.5 / 20.6 / 25.7 ms |
| Missed 40 ms deadlines | 0 of 111,650 | 0 of 751 |

Cycle time includes waiting for the flight controller's replies.

## Where to find things

| Path | Contents |
|---|---|
| `src/main.c` | Tasks, the control cycle, start-up |
| `src/hold.c`, `src/hold.h` | Controller, hand-back rules, stall watchdog |
| `src/hold_cfg.h` | All the tuning values |
| `src/msp.c`, `src/msp_codec.c`, `src/fc_decode.c` | Flight controller link: UART, framing, decoding |
| `src/cmd.c`, `src/cmd_link.c` | Phone commands, the two queues, the stop button ISR |
| `src/telemetry.c`, `src/telem_json.c` | Wi-Fi access point, web server, JSON samples |
| `src/diag.c`, `src/load_test.c` | Timing statistics, overload test |
| `web/index.html` | The phone page, built into the firmware |
| `test/host/` | Unit tests that run on a PC |

To read the code, start with `src/hold.h`, then `hold_step()` in `src/hold.c`,
then `control_task()` in `src/main.c`.

## Build and test

With [PlatformIO](https://platformio.org) installed:

```
pio run              # build
pio run -t upload    # flash (the port is set in platformio.ini)
pio run -t monitor   # serial log
```

The PC tests only need `gcc`; the commands are in
[docs/SETUP.md](docs/SETUP.md#host-tests). CI runs them with the address and
undefined-behaviour sanitizers, then builds the firmware.

## Documentation

- [docs/SETUP.md](docs/SETUP.md): wiring, Betaflight and radio settings, bench
  tests, phone page, tuning
- [docs/BUDGET.md](docs/BUDGET.md): memory and timing budgets
- [docs/MISRA.md](docs/MISRA.md): coding-standard notes and deviations

## Safety

This is a student project, not a certified flight system. Do every bench test
with the **propellers off**, and follow the setup guide before flying: the
firmware can't detect a missing ch9/ch10 stick copy or rates that don't match
Betaflight's.

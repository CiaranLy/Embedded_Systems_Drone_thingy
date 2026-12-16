# Roll/pitch hold: setup and bench test

The ESP32 holds roll and pitch still during takeoff and landing. The pitch
stick tilts the drone a few degrees forward or back (up to about 4.5°). Roll
is held level. Throttle, yaw, ARM and all switches stay with the pilot.

## When the pilot gets control back

| Event | What happens |
|---|---|
| MSP OVERRIDE switch off | Betaflight gives roll/pitch back immediately |
| Full input on any axis (last 10% of roll, pitch or yaw travel, or full throttle up) | ESP32 passes the pilot's sticks straight through. Latched until the override switch is turned off and on again |
| Stop button on the ESP32, or **Stop hold** on the phone page | Same as full input, and the switch can't engage the hold again until **Allow hold** is pressed (or the ESP32 restarts) |
| ESP32 loses attitude data (stale, or not a number) | Same as full input |
| Drone stays more than 3° off target without getting 1° closer for 1.5 s (sitting on a table with the throttle up, snagged, held, or turning the wrong way) | Same as full input |
| ESP32 can't read the pilot's channels (no channel data for 150 ms, or ch9/ch10 absent or outside 800-2200 µs) | ESP32 stops sending; Betaflight returns roll/pitch to the radio 300 ms after the last command, so up to about 450 ms after the last good channel data |
| ESP32 dies, hangs or loses power | Same: Betaflight returns roll/pitch to the radio after 300 ms |
| ESP32 reboots with override on | It does not re-engage until the override switch has been off once |

The 300 ms fallback only exists in **Betaflight 2026.6 and later**. Older
versions (4.x, 2025.12) keep the ESP32's last command forever, so on those
the firmware never engages and stays completely silent (LED double-blinks):
it sends nothing to the FC at all, not even the pilot's own sticks, because
a frozen copy of them would be just as dangerous if the ESP32 then died.
**Don't assign MSP OVERRIDE to a switch on older Betaflight.** The same
silence applies if the version can't be read, or if the tuning in
`src/hold_cfg.h` is out of range (the serial log says which).

## Hardware

| CruxF405HD | FireBeetle ESP32 |
|---|---|
| TX6 | IO16 |
| RX6 (silkscreen may read "R8") | IO17 |
| GND | GND |
| +5V | VCC (battery connector left empty) |

**Stop button (optional):** a push button between IO25 (silkscreen D2) and
GND. No resistor needed: the pin uses its internal pull-up. Check the D2/IO25
label on your board before wiring. Leave the button and its wires off for
flight: a long wire next to the motors could pick up noise and trigger a stop.

Flash the ESP32 with the drone battery unplugged.

## Betaflight

1. **Ports:** MSP on UART6, 115200.
2. **CLI:**
   ```
   set msp_override_channels_mask = 3
   get rates_type
   get roll_rc_rate
   get roll_srate
   get roll_expo
   save
   ```
   Mask 3 = channel 1 (roll) and channel 2 (pitch) only. Read the mask back
   after `save`. The rates must match `rate_*` in `src/hold_cfg.h`: ACTUAL rates,
   `rc_rate` 7 (70°/s centre), `srate` 67 (670°/s max), `expo` 0 - the
   2026.6 defaults. If you change your rates, change `src/hold_cfg.h` too, or the
   ESP32 will ask for the wrong rotation speed.
3. **Modes:**
   - **No ANGLE mode** on the hold switch. The ESP32 does the levelling; with
     ANGLE on, Betaflight would read its rate commands as angles.
   - **MSP OVERRIDE** on its own switch, channel `CH_OVERRIDE` (default ch6,
     AUX2, set in `src/fc_decode.h`). Switch off = pilot has roll/pitch back
     immediately. Only on Betaflight 2026.6 or later (see above).
   - **ARM** stays on a normal radio switch. Never on ch1/ch2.
4. Run `version`. It must be **2026.6 or later** (see above). To update, use
   the Betaflight configurator's firmware flasher and add the custom defines
   `GYRO_SPI_ICM42688P ACC_SPI_ICM42688P`, or the gyro won't work.

## Radio (EdgeTX/OpenTX)

While override is on, Betaflight reports the ESP32's own values on ch1/ch2,
so the pilot's sticks are copied onto spare channels for the ESP32 to read:

- **CH9:** source `Ail`, weight 100%
- **CH10:** source `Ele`, weight 100%

Use an ExpressLRS packet rate with full-resolution channels (e.g.
"100Hz Full" or "333Hz Full"), or the "Wide" switch mode. In Hybrid mode
ch6–12 are very coarse and update slowly.

Check in Betaflight's Receiver tab that ch9/ch10 follow the roll/pitch
sticks, and that ch6 moves with the override switch. **Don't skip this: the
firmware can't detect a missing or wrong mix.** An unmixed channel most likely
sits near 1500 µs, which looks like a centred stick, so after a hand-back you
would have no roll or pitch until the override switch is off.

## Bench test (props off)

1. Battery in, ESP32 running. LED: off = standby, on = levelling,
   slow blink = handed back, double blink = hold disabled (Betaflight too
   old or its version unreadable, or tuning out of range; the ESP32 then
   sends nothing), fast blink = no link to the flight controller
   yet (start-up only: if the link drops later, the LED is off or slow-blinks).
2. Receiver tab, override switch off: ch1/ch2 follow the sticks.
3. Override on, drone held level: ch1/ch2 sit near 1500. Tilt the drone by
   hand and ch1/ch2 move in the direction that would rotate it back (about
   ±35 µs for 2.5°, up to ±132 µs at the 60°/s cap). The roll stick has no
   effect; the pitch stick shifts the target by up to ~4.5°.
   (This step needs throttle above 1150 µs to see corrections; at the bottom
   the ESP32 sends 1500/1500 on purpose.)
   Armed on the bench with props off, Betaflight itself winds the motors up
   to full whenever *anything* asks for rotation the drone can't do - your own
   stick in acro included. The ESP32 never asks with the throttle down, and
   with the throttle up it hands back after 1.5 s if the drone isn't moving
   towards its target. Betaflight's own build-up from before then can remain
   until you disarm; that is Betaflight bench behaviour, not the ESP32.
4. Push any stick to its end (or throttle fully up): LED slow-blinks and
   ch1/ch2 follow the sticks fully. Centre the sticks: still handed back.
   Override off and on: holding again.
5. Override on, then unplug the ESP32's 5V wire: within ~0.3 s ch1/ch2 must
   follow the sticks. Plug it back in: it must NOT re-engage until the
   override switch has been turned off and on.
6. Serial log (ESP32 on USB, battery out): `pio run -t monitor` prints
   attitude, target, requested rate, integral and the values sent, 5 times
   a second, plus every mode change (`-> HOLD`, `HANDBACK: <reason>`). A
   low-priority monitor task prints these from the control loop's snapshot,
   so they work with Wi-Fi off. Every 5 s it adds a `timing:` line (control
   loop execution time, jitter, deadline misses) and a `memory:` line (heap,
   task stacks, boot count and reset reason); link errors get a `link:` line
   when they change. At start-up the first line says why the ESP32 started
   (`Boot #N since power-on, reset reason: ...`): a reboot in flight shows
   up as a boot number above 1. See `docs/BUDGET.md` for what to do with the
   numbers.
7. Watchdog: if the control loop ever stops cycling, the task watchdog
   reboots the ESP32 after 5-7.4 s. That is safe: a stuck ESP32 is already
   silent, Betaflight has taken roll/pitch back after 300 ms, and after the
   reboot the hold won't engage until the override switch has been off.
   Only the control loop is watched; Wi-Fi problems can't cause a reboot.

## Wi-Fi telemetry

The ESP32 runs its own Wi-Fi access point with a live page; no router or
internet needed.

1. On a phone or laptop, join Wi-Fi **`drone-telemetry`**, password
   **`dronetelem`**. Phones may warn "no internet": choose to stay connected
   (and turn mobile data off if the page won't load).
2. Open **http://192.168.4.1**. The page updates 10 times a second: mode and
   hand-back reason, attitude vs target with a 20 s chart, requested rate,
   integral, values sent to the FC, pilot channels, stall watchdog, control
   loop time and the age of the FC data.
3. **Record** keeps every sample in the browser; **Stop & download** saves a
   CSV for tuning.

The page greys out and the dot turns red when samples stop arriving, and
also when they keep arriving but the control loop's own clock (`t`) has
stopped moving for 0.5 s, i.e. the values shown are a frozen copy.

Opening `web/index.html` straight from disk shows the page with demo data,
for editing the layout without the drone. The page is built into the
firmware, so re-flash after changing it.

Telemetry is a passenger: it adds no MSP traffic (it shows what the 25 Hz
loop already reads), the control loop runs on its own CPU core (Wi-Fi, lwIP
and the web server are pinned to the other one), and if Wi-Fi fails to
start the radio is switched off again and the hold carries on without it.

**Radio check before flying.** Wi-Fi shares 2.4 GHz with the ELRS receiver a
few cm away. Transmit power is kept low (8.5 dBm, `TELEM_TX_POWER_QDBM` in
`src/telemetry.c`; `sdkconfig.firebeetle32` also caps the radio at 10 dBm for
the moment before that setting is applied), but do an ELRS range check with the page open and
streaming before the first flight, and watch link quality / RSSI in the
radio's telemetry screen. SSID, password, channel and power are set at the
top of `src/telemetry.c`.

### Commands from the page

| Control | Message | Effect |
|---|---|---|
| **Stop hold** | `stop <id>` | Hands roll/pitch back in the next control cycle and blocks the hold |
| **Allow hold** | `allow <id>` | Removes the block. The hold engages only when the pilot turns the override switch off and on |
| **Set tilt** | `tilt <id> <tenths>` | Tilt at full pitch stick, 0 to 5.0° (never above the value in `src/hold_cfg.h`) |
| **Run load test** | `load <id> <0\|1>` | Bench only. A priority 1 task uses all spare time on core 1 for 30 s; loop timing is recorded separately for it (page and `/stats`) |
| **Test stop interrupt** | `isr <id>` | Pulls IO25 low inside the chip for 10 µs, so the stop input's real interrupt fires with nothing wired to it. Ends in a stop, like the button |

Commands can only take authority away from the ESP32; none of them engages
the hold. Each one travels through a queue to the control loop, which answers
through a second queue; the page shows the answer with the time it took, or
says so if none came within 1.5 s. If the phone disconnects, nothing changes:
a stop stays in force and the hold doesn't depend on the page. The full
message format is at the top of `src/cmd.h`. **In the air use the radio switch
first**: it doesn't depend on Wi-Fi.

Bench check, props off: hold on, throttle up, press **Stop hold**: ch1/ch2
must follow the sticks and the LED must slow-blink. Cycle the override switch:
still handed back. **Allow hold**, cycle the switch: holding again. Repeat the
stop with the button. Then turn the phone's Wi-Fi off and on during a hold:
the hold must carry on.

## Tuning (`src/hold_cfg.h`)

The tuning lives in `src/hold_cfg.h`, shared by the firmware and the host
tests. At start-up the firmware checks it (`hold_cfg_valid()` in
`src/hold.c`: every value finite and in a sensible range); if the check
fails the hold is disabled, like on old Betaflight.

| Setting | Default | Meaning |
|---|---|---|
| `max_pitch_stick_deg` | 5 | Tilt at 100% pitch stick (hand-back triggers at 90%, so ~4.5° in practice) |
| `max_roll_stick_deg` | 0 | Tilt at full roll stick (0 = roll locked) |
| `kp` | 3.0 | Rotation rate per degree of error (deg/s per deg). Higher = snappier, but the 25 Hz / ~80 ms loop goes unstable if pushed much past ~5 |
| `ki` | 1.0 | How fast the integral removes a steady lean or drift |
| `i_max_dps` | 15 | Largest integral correction, deg/s |
| `max_rate_dps` | 60 | Hard cap on any rotation rate the ESP32 asks for |
| `rate_center_dps` / `rate_max_dps` / `rate_expo` | 70 / 670 / 0 | Must match Betaflight's acro rates |
| `full_stick` | 0.9 | Stick travel that counts as "full input" (hand back) |
| `thr_airborne_us` | 1150 | At or below this throttle: on the ground, no rotation requested |
| `stall_err_deg` / `stall_progress_deg` / `stall_timeout_s` | 3 / 1 / 1.5 | Watchdog: more than 3° off and not 1° closer within 1.5 s = hand back |
| `i_zone_deg` | 5 | Integral only builds within 5° of target (anti-windup, prevents overshoot after a big upset) |

## Host tests

The controller, the telemetry JSON, the MSP framing, the decoding of
Betaflight's replies and the run-time statistics are plain C and are tested
on a PC. From the repo root:

```
gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_hold.c src/hold.c -lm -o test_hold && ./test_hold
gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_telem.c src/telem_json.c src/hold.c -lm -o test_telem && ./test_telem
gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_msp.c src/msp_codec.c src/fc_decode.c src/hold.c -lm -o test_msp && ./test_msp
gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_diag.c src/diag.c -o test_diag && ./test_diag
gcc -std=c11 -Wall -Wextra -Werror -Isrc test/host/test_cmd.c src/cmd.c src/hold.c -lm -o test_cmd && ./test_cmd
```

CI (`.github/workflows/build.yml`) runs the same five with stricter warnings
and the address/undefined-behaviour sanitizers, then builds the firmware.

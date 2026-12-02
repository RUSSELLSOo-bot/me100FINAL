# WheelGuard: Pass 1 (Logic + Test Bench)

Anti-theft firmware for a bicycle wheel, written in MicroPython for two Adafruit ESP32-S3 TFT Feathers. One board sits on the wheel and one is handheld.

This first pass covers the **wheel's security logic** and a **desktop test bench** for trying that logic before any hardware or radio code is written. ESP-NOW, the handheld firmware and the real sensor drivers come in pass 2.

---

## What goes on the ESP32?

| File | Goes on the wheel ESP32? | Notes |
|---|---|---|
| `common/__init__.py`, `constants.py`, `timing.py`, `protocol.py` | **Yes, unchanged** | `timing.py` uses the board's own `time.ticks_ms`. Its PC fallback code just never runs. Also goes on the handheld in pass 2. |
| `wheel/__init__.py`, `config.py` | **Yes** | Fill in the `REQUIRES CONFIGURATION` values first |
| `wheel/state_machine.py` | **Yes, unchanged** | |
| `wheel/sensor_manager.py` | **Yes, unchanged** | |
| `wheel/alarm_manager.py` | **Yes, unchanged** | |
| `wheel/command_handler.py` | **Yes, unchanged** | |
| `wheel/wheel_system.py` | **Yes, unchanged** | One loop pass: commands, sensors, state machine, alarm, telemetry |
| `wheel/sensors/__init__.py`, `imu.py`, `load_cell.py`, `ultrasonic.py`, `gps.py` | **Yes, but filled in during pass 2** | Interfaces now, real drivers later |
| `wheel/communication.py` | **Yes, but filled in during pass 2** | Mock radio now, ESP-NOW class later |
| `wheel/sensors/mock_sensors.py` | Optional | Only needed to run the simulation on the board |
| `tests/` and `simulation/` | Optional | Useful for checking the board in Thonny |
| `bench/` | **No, PC only** | The tkinter test bench |

Everything marked "unchanged" is **the same file the bench and tests run on your PC**. If the logic works on the bench, it is the same logic the board will run.

---

## 1. Try the logic on your PC (start here)

Requires Python 3 with tkinter (the normal python.org installer includes it).

```
cd WheelGuard
python bench/wheel_bench.py          (or double-click bench/run_bench.bat)
```

The window has these parts:

* **Sensor readings (left):** sliders for clamp force, ultrasonic distance, accelerometer, gyroscope and GPS offset. Untick **valid** to make a sensor fail.
* **Quick scenarios:** at rest, 150 ms bump, shake 1 s, shake (hold), ride away, clamp loosened or cut, wheel pulled out.
* **Fake handheld:** ARM, DISARM, SILENCE, RESET_ALARM and REQUEST_STATUS are sent as real encoded radio packets. There are also buttons to resend a duplicate, send a malformed packet, and send a packet from an unpaired device, plus switches for the radio link and the handheld heartbeat.
* **Status:** the state banner, the reason for the last change, the 7 event flags, persistence-timer progress bars, the TAMPERING to IDLE quiet timer, and processed values (force loss %, distance deviation, accel disturbance, gyro magnitude, tilt, GPS displacement, faults).
* **Alarm outputs:** a virtual LED that really flashes at 1 Hz or 4 Hz, the speaker and the silenced indicator.
* **Simulated time:** pause, ×1/×5/×20 speed, step 100 ms or 1 s, and restart (power cycle).
* **Event log:** the same text the ESP32 will print in Thonny.

A suggested first walkthrough:
1. Press **ARM**. The state goes to ARMING, then IDLE after 3 s.
2. Press **Bump**. Nothing happens (a single spike is shorter than the 300 ms requirement).
3. Press **Shake 1 s**. The state goes to TAMPERING and the LED flashes slowly. Wait 5 s and it returns to IDLE.
4. Press **Shake (hold)**. After 3 s of motion the state goes to STOLEN, with rapid LED and siren.
5. Press **At rest**. It stays STOLEN (latched). **SILENCE** stops the speaker only. **DISARM** clears STOLEN.
6. Untick ultrasonic **valid**, then ARM. Calibration fails and the state goes back to DISARMED.
7. Untick **Radio link up** while armed. The link is reported LOST but the security state does not change.

### Automated checks
```
python tests/test_timing.py
python tests/test_state_machine.py
python tests/test_alarm_manager.py
python simulation/simulate_wheel.py     # the 16 required scenarios, PASS/FAIL summary
```
All of these use a fake clock, so they finish instantly. They also run on the ESP32: upload `common/`, `wheel/`, `tests/` and `simulation/`, open a file in Thonny and press Run.

---

## 2. Architecture

```
 radio packets ──> CommandHandler ──(ARM/DISARM)──> SecurityStateMachine ──state──> AlarmManager ──> LED / speaker / servo
                   (validate, peer-filter,                  ^                          (patterns, silence)
                    de-duplicate)                           | events
 sensors ──raw──> SensorManager ── validity, baselines, thresholds, hysteresis, persistence
 (read(now))                                                 |
                                  WheelSystem.tick(now) runs it all once per loop, sends telemetry
```

* **The state machine never touches hardware.** It only receives event flags and returns a state.
* **Sensor health** (`fault_flags`) and **communication health** (`comm_ok`) are reported separately and never change the security state on their own.
* Nothing blocks. Each subsystem uses `Periodic` to decide when it is due: IMU, state machine and alarm at 50 Hz, load cell and ultrasonic at 10 Hz, telemetry at 5 Hz, GPS at 1 Hz. Telemetry is also sent immediately after any state change.

## 3. State transition rules

| From | To | When |
|---|---|---|
| DISARMED | ARMING | an authorised ARM command |
| ARMING | IDLE | 3 s calibration succeeded (valid load cell, ultrasonic, IMU, bike still; GPS optional) |
| ARMING | DISARMED | calibration failed, DISARM received (cancel), or 6 s timeout |
| IDLE | TAMPERING | `force_warning or motion_detected or separation_detected` |
| IDLE / TAMPERING | STOLEN | `force_critical or (force_warning and separation_detected) or sustained_motion or (motion_detected and gps_displaced)`. This is checked **before** TAMPERING. |
| TAMPERING | IDLE | no tampering condition for 5 s continuously |
| STOLEN | (none) | **latched**: normal readings and RESET_ALARM do not clear it |
| any | DISARMED | an authorised DISARM command |

Event flags (computed in `sensor_manager.py`):

| Flag | Condition | Must persist |
|---|---|---|
| force_warning | force loss `(F0-F)/F0` ≥ 15 % (clears below 10 %) | 500 ms |
| force_critical | force loss ≥ 60 % (clears below 55 %) | 500 ms |
| motion_detected | `abs(‖a‖-9.81)` > 1.5 m/s² **or** ‖gyro‖ > 30 deg/s **or** tilt > 15° | 300 ms |
| sustained_motion | same condition | 3000 ms |
| separation_detected | `abs(d - d0)` ≥ 3 cm (clears below 2 cm) | 500 ms |
| gps_displaced | valid fix and more than 30 m from the armed position | 2000 ms |
| sensor_fault | load cell, ultrasonic or IMU reading invalid (no fix on the GPS is *not* a fault) | (none) |

For motion, dips shorter than 200 ms (`MOTION_GAP_MS`) do not restart the timer, because real shaking keeps passing through zero. Only the time between samples above the threshold counts, so a 150 ms spike still counts as 150 ms.

Every transition stores `previous_state`, `state_entry_time` and `transition_reason`. The reason is a **bitmask**, so simultaneous causes are all kept (for example *Moderate clamp force loss + Wheel separation detected*). See `common/constants.py`.

## 4. Configuring thresholds

All numbers are in **`wheel/config.py`**, with units in the comments. Change them there and restart the bench to see the effect. Nothing in the logic files needs editing.

## 5. Replacing simulated sensors with real drivers (pass 2)

Each sensor only needs a `read(now)` method. The return formats are documented at the top of each file in `wheel/sensors/`:

| Sensor | Return value |
|---|---|
| load cell | force in N, or `None` |
| ultrasonic | distance in cm, or `None` |
| IMU | `((ax, ay, az) in m/s², (gx, gy, gz) in deg/s)`, or `None` |
| GPS | `{"lat", "lon", "valid"}`, or `None` |

Write the driver in place of the `Hardware*` placeholder class, then pass it to `SensorManager(...)` instead of the mock. The state machine does not change. `read()` must never wait: use short timeouts and non-blocking UART reads.

The sensor models and pins have not been chosen, so every pin in `config.py` is `None` and marked **REQUIRES CONFIGURATION**.

## 6. Radio protocol (`common/protocol.py`)

Packets are compact JSON, kept under the 250-byte ESP-NOW limit (a worst-case telemetry packet is 177 bytes, and the bench shows the exact size). They include sequence numbers, ACKs (`OK` / `DUPLICATE` / `REJECTED`), handheld heartbeats, and a 3 s link timeout.

Malformed packets, unknown commands and packets from unpaired MACs are dropped without reaching the state machine.

**Security limitations:** filtering by MAC address is *not* authentication, because MACs can be spoofed. Pass 2 should turn on ESP-NOW encryption (`ESPNOW_PMK` / `ESPNOW_LMK` in config). Even then, the duplicate check only remembers the last 8 sequence numbers, so it does not stop replay attacks.

## 7. Status

| Area | Status |
|---|---|
| State machine, reasons, latching | Implemented and tested |
| Sensor processing, calibration, hysteresis, persistence | Implemented and tested (with mock sensors) |
| Alarm manager (patterns, silence, reset) | Implemented and tested (mock outputs) |
| Command validation, de-duplication, ACKs, link timeout | Implemented and tested (mock radio) |
| PC test bench and 16-scenario simulation | Done |
| Real ESP-NOW transport | Pass 2 (placeholder `EspNowCommunication`) |
| `wheel/main.py` hardware loop | Pass 2 (will be a loop that calls `WheelSystem.tick(time.ticks_ms())`) |
| Handheld firmware (display, buttons, radio) | Pass 2 |
| Sensor, LED, speaker and servo drivers | Pass 2 (pins and models still to be decided) |

**Open design question:** if the wheel is removed, the ultrasonic sensor may see nothing and return *out of range*. The spec says invalid readings are faults and not theft, so separation would only be detected through the load cell. Check this against where the sensor is actually mounted.

## 8. Uploading to the wheel ESP32 (Thonny)

Use Thonny's file panel (*View → Files*) and right-click → *Upload to /*. Keep the same folders on the board:

```
/common/__init__.py  constants.py  timing.py  protocol.py
/wheel/__init__.py   config.py  state_machine.py  sensor_manager.py  alarm_manager.py
                     command_handler.py  communication.py  wheel_system.py
/wheel/sensors/__init__.py  imu.py  load_cell.py  ultrasonic.py  gps.py  [mock_sensors.py]
[/tests/...]  [/simulation/...]        (optional)
```
To check the board, run `simulation/simulate_wheel.py` from Thonny. It should print the same 36/36 summary as on the PC.

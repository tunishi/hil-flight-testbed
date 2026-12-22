# HIL Flight-Control Testbed

[![CI](https://github.com/tunishi/hil-flight-testbed/actions/workflows/ci.yml/badge.svg)](https://github.com/tunishi/hil-flight-testbed/actions/workflows/ci.yml)

> **Work in progress — graduation project (Konya Technical University)**, Computer Engineering, 2026–27, two semesters.

A hardware-in-the-loop (HIL) test infrastructure for flight-control software. The product is not
an aircraft or a simulator: it is the rig that checks how an autopilot behaves on a
resource-limited microcontroller, under real-time pressure, when fed degraded sensor data.

<!-- TODO: photo of the bench setup (board + PC + FlightGear) -->
<!-- TODO: GIF of a HIL flight in the ground station (estimate vs. truth) -->

## How it works

![Architecture](docs/rapor_sekiller/mimari.png)

<sub>Architecture diagram (labels in Turkish; drawn when the Cessna 172P was the test aircraft — the current one is the Rascal 110).</sub>

1. **FlightGear** runs the aircraft physics (JSBSim) and gives a 3D view.
2. **The bridge** (Python, PC) converts the simulator's clean state into what real sensors would
   measure (body-frame specific force, magnetic field, pressure), adds per-sensor error models and
   injected faults, and sends a frame to the board over USB at 100 Hz.
3. **The board** (STM32F411) runs the autopilot on the raw data: it estimates attitude/altitude
   itself, runs the control loops and returns actuator commands, which go back into the simulator.

The autopilot is a single C source tree. The same code runs on the STM32 (HIL) and on the PC
through `ctypes` (SIL), so every scenario can be flown both ways and compared.

## What's in it

| Area | What it does |
|---|---|
| `autopilot/` | Hardware-independent C core: complementary-filter estimator and cascaded PID (altitude → vertical speed → pitch, heading, airspeed), with bumpless engagement. Unit-tested. |
| `firmware/` | STM32F411 (Blackpill) platform layer, PlatformIO + STM32Cube: 96 MHz, hard-float FPU, native USB CDC, ICD decoder, cycle-accurate timing (DWT). |
| `icd/` | Interface control document: `messages.yaml` is the single source; C and Python framing code is generated from it. |
| `bridge/` | Links to the board (`mcu_link.py`) and to FlightGear (`fg_link.py`); `transform/` (simulator state → sensor quantities), `sensors/` (error models for six sensors, each with its own seeded random stream so changing one does not shift the others), scenario/event model. |
| `aircraft/` | Per-aircraft settings in one YAML file each (Rascal 110, Cessna 172P); a header for the firmware is generated from the same file, so scenarios stay aircraft-independent. |
| `tests/` | Scenario runner: YAML scenarios with events and acceptance criteria, flown in SIL or HIL, producing a PASS/FAIL table per campaign (`data/kampanya/`). |
| `mavlink/` | MAVLink telemetry from the bridge, so the flight can be watched in QGroundControl. |
| `gcs/` | Own PyQt6 ground station: starts flights, shows two flight displays side by side (the board's estimate vs. FlightGear's truth), issues commands and faults live, runs scenario campaigns, replays logs. |
| `analysis/` | Allan-variance check of the sensor models, step-response and timing analysis, figures. |

### Fault injection

Faults are applied in the bridge's sensor model; the board is not told about them.
GPS loss, gyro bias step, IMU freeze, gyro saturation, actuator stuck, packet loss, packet
delay, corrupted CRC, and board disconnect / reconnect.

## Results so far

Numbers below come from the campaign reports in `data/kampanya/` and the timing report in
`data/zamanlama/`.

- **Real-time on the board:** the autopilot step (estimation + control) takes a median of
  29.4 µs and at most 45.3 µs over 26 logged flights (~494 k ticks), i.e. under 0.5 % of the
  10 ms tick. Bridge ↔ board round trip: median 0.50 ms; max 1.74 ms with the bridge at high
  process priority (2.33 ms at normal priority). No skipped ticks or timeouts in the 10-minute HIL
  runs.
- **Baseline campaign** (level flight, altitude/heading/speed steps, GPS loss, gyro bias):
  30 / 30 criteria passed in SIL and 30 / 30 in HIL.
- **Extended fault campaign:** 17 / 26 criteria passed, with identical pass/fail results in SIL
  and HIL (16 / 26 after the stricter v2 overshoot definition). Actuator lock, packet loss and
  corrupted-CRC scenarios pass all their criteria; packet delay fails 1 of 4. IMU freeze and gyro
  saturation fail all of theirs, exposing a limit of the current estimator. Finding that kind of
  limit is what the testbed is for.
- **180° heading change:** the old controller changed turn direction mid-turn; a turn-direction
  lock fixed it. The `heading_180` scenario passes 5 / 5 in SIL and HIL (the old code fails it).

<!-- TODO: figure — SIL vs. HIL step response overlay -->


HIL flight: the STM32 board is reset mid-flight, the aircraft enters a spiral, and the autopilot re-aligns its filter in the air and recovers.
https://github.com/user-attachments/assets/b301922f-c771-4aaa-85b2-3f82fc41436e



## Continuous integration

FlightGear and the board cannot run in CI, so CI checks everything that does not need them, on
every push:

- **Unit tests** of the ICD framing (CRC, resync, split frames), sensor models, fault injection,
  estimator, control loops and the take-off state machine, on Windows and Linux. The C core is
  compiled with `-Werror=double-promotion`.
- **Deterministic replay regression:** the raw sensor stream of a real SIL take-off flight
  (6 864 ticks: alignment on the runway, every take-off phase, hand-over to cruise) is fed through
  the C core again. Estimate and surface commands must match the flight log **bit for bit** in
  float32 on every tick. Changing one gain by 0.01 % makes about 6 000 ticks fail. Regenerate the
  data with `autopilot/tests/replay_fixture_uret.py` after an intended behaviour change.
- **Firmware build** for the STM32F411 (flight and loopback images). After linking, the build
  scans the binary and fails if any software float/double routine got in, so the single-precision
  FPU rule cannot break silently.

## Hardware

- STM32F411 Blackpill, powered and connected over USB-C (virtual serial port)
- ST-Link/V2 for flashing (SWDIO, SWCLK, GND)
- PC running FlightGear 2024.1 and the Python bridge

## Getting started

```bash
pip install -e ".[dev]"
pytest -q

# Firmware: build and flash over ST-Link (ICD code is generated during the build)
pio run -d firmware -t upload

# Ground station (starts FlightGear + QGroundControl, then a free flight or a scenario)
python gcs/app.py
```

The FlightGear generic-protocol files in `flightgear/` must be copied into FlightGear's
`Protocol/` folder; see `flightgear/README.md`. Paths to a local FlightGear install are set per
aircraft in `aircraft/<name>.yaml` (`%USERPROFILE%` is expanded).

Raw flight logs (`data/hil`, `data/sil`, …) are large and not committed; campaign summaries and
figures are. Every SIL/HIL flight writes its own log, so the analysis scripts work on new flights.

## Stack

`C` · `STM32F411` · `STM32Cube` · `PlatformIO` · `Python` · `FlightGear / JSBSim` · `MAVLink` · `QGroundControl` · `PyQt6` · `pytest`

## License

[MIT](LICENSE)

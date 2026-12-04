# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Firmware for a two-wheeled self-balancing robot: an Adafruit Feather ESP32 V2 running the Arduino framework, with an LSM9DS1 IMU on I2C, two DC motors driven through H-bridges (IN1/IN2 direction pins plus LEDC PWM), quadrature-style wheel encoders on interrupts, and a FastLED status LED.

## Git

Commit and push whenever you want, without asking, and do it often: after each
working step rather than in one large batch.

## Current firmware (Rust)

The robot runs the Rust firmware in `firmware/` (ESP-IDF, see its README), with
hardware-independent, host-tested logic in `balance-core/`, a web remote in
`web/` and tools in `tools/`. See `README.md` for the commands.

- Install on the robot only while it is idle and lying down. Send it commands
  that move the motors only when the user says they are ready, with a timed
  `session <seconds>`.
- Never print or commit `firmware/wifi.env`. The repository and the web page are
  public.
- Do not trust the simulation's ranking of controller gains; change little at a
  time and try it on the robot.

The rest of this file describes the old C++ firmware, kept for reference.

## Commands (PlatformIO)

```bash
pio run                    # build (env: featheresp32)
pio run -t upload          # flash the board
pio device monitor         # serial monitor, 115200 baud, echo on, LF line endings
pio run -t upload -t monitor
```

There are no tests (`test/` only has the PlatformIO placeholder README) and no lint config. `build_flags = -w` suppresses all compiler warnings, so a clean build doesn't mean warning-free code.

Header case: the files are `src/wheel.h` / `src/wheel.cpp`, but most sources `#include "Wheel.h"`. That only resolves on a case-insensitive filesystem. Keep it in mind if a build fails on a case-sensitive one.

## Architecture

Almost everything lives in header-only classes under `src/`, wired together as globals in `src/main.cpp`. Reusable pieces are in `lib/`, which PlatformIO picks up as local libraries (`lib_ldf_mode = chain+`), so they're included with `<...>`.

### Timing and dual-core split

The loop rates are `#define`s in `src/Constants.h` (`FREQ_*_HZ`, which give the `INTERVAL_*_MICROS` values), and every loop runs on `sstaub/Ticker` instances:

- **Core 0, priority task** (`priorityLoop`, made with `xTaskCreatePinnedToCore`, priority 10): `measureLoop` (wheel encoders and the IMU read plus attitude estimate, 250 Hz) and `control` (`RollController`, 25 Hz).
- **Arduino `loop()`** (core 1 by default): serial telemetry (`log` at 20 Hz, `logMeta` at 1 Hz), `GlobalTicker::updateAll()`, and `CommandHandler::update()`.

Ticker objects only fire when `update()` is called, so a new periodic job has to be updated from one of these two loops. `GlobalTicker` (src/GlobalTicker.h) registers itself in a static list that `loop()` updates. `Sequence` uses it to run time-scheduled steps, for example the enable/disable sequence for the roll controller. Data is shared between the two cores through plain globals and members, with no locking.

Every loop records its own period with a `Timer`, and those periods are logged under the "Timing" group.

### Control chain

`InertialMeasurementUnit` reads the raw accelerometer and gyro values and feeds them to `AttitudeEstimator` (lib, a third-party estimator in `namespace stateestimation`). It publishes `roll`, `pitch` and `yaw` in degrees. The axes are remapped: `roll = -eulerPitch`.

`RollController` runs a `MiniPID` on `imu->roll` against a setpoint and passes the output to `Movement::setPower`. It shuts off when |roll| goes over `ROLL_CONTROLLER_SHUTOFF`.

`Movement` combines power and a differential into the two `Motor`s. The left motor is negated.

`Motor` maps a power in [-1, 1] (with a deadzone) to direction pins plus LEDC PWM: 12-bit, about 20 kHz.

`Wheel` measures encoder speed and smooths it with a `FilterChain` from `lib/Filters`.

`WheelSpeedController`, `WheelAccelSpeedController` and `BalanceController` are older or alternative controllers that are currently unused or commented out in `main.cpp`. `BalanceController` and `WheelAccelSpeedController` still use the old `lib/Logger` API.

### Telemetry (Serial Studio format)

`lib/AdvancedLogger` is the active logging system. `SerialAdvancedDataLogger` (a `MainAdvancedDataLogger`) owns named groups made with `createLogger(name[, widget])`. Each component registers variables as lambdas: `addDouble(name, unit, [widget,] fn)`.

- `log()` prints one CSV frame of every variable, in registration order, wrapped in `/* ... */`.
- `logMeta()` prints a JSON project description (groups, datasets, `%N` indices, widgets), also wrapped in `/* ... */`.

The `%N` indices depend on registration order, so the order loggers and variables are created in (mostly in constructors of globals in `main.cpp`) decides the frame layout. `lib/Logger` (`DataLogger` / `SerialDataLogger`) is the older logging API.

### Serial commands

`lib/Commands/CommandHandler.h` reads newline-terminated, space-separated commands from `Serial`: at most 5 args, 50 chars each. They're registered in `setup()`:

- `test-motors`
- `set-motors <percent>`
- `enable-roll-controll <P> <I> <D>`: sets the PID gains and runs the roll-control `Sequence` (it enables after 1 s and disables after 30 s).

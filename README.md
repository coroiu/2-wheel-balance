# Two-wheeled balancing robot

An Adafruit Feather ESP32 V2 with an LSM9DS1 IMU, two geared DC motors with
encoders, and firmware written in Rust on ESP-IDF. It balances untethered and is
driven with a gamepad from a web page over Bluetooth LE.

**Web remote:** <https://coroiu.github.io/2-wheel-balance/>

| Directory       | Contents                                                      |
|-----------------|---------------------------------------------------------------|
| `firmware/`     | ESP32 programs; [README](firmware/README.md) with measurements |
| `balance-core/` | Hardware-independent control logic, tests and a simulation    |
| `web/`          | The remote page; [README](web/README.md) with the protocol     |
| `tools/`        | Install over USB or Wi-Fi, run, record telemetry              |
| `data/`         | Recordings from the robot                                     |
| `src/`, `lib/`  | The original C++ firmware (PlatformIO), kept for reference    |

## Driving it

1. Open the web remote in Chrome on Android, enter the robot token and press
   **Connect**.
2. Press **A** to arm, then stand the robot upright until it takes over.
3. **RT** drives forward, **LT** reverses, the **left stick** turns. **B** stops
   the motors. **Y** toggles returning to its position after pushes.

The button on the board also starts and stops it, without the page. Speed and
turn limits are sliders on the page. Leave room: from 1 m/s it takes about a
metre to stop (simulated).

## Working on it

```bash
(cd balance-core && cargo test --release)   # control logic and simulation
(cd web && node --test)                     # web remote
. ~/export-esp.sh                           # ESP toolchain, once per shell
tools/flash.sh wifi                         # install on the robot, lying down
tools/robot.py console --seconds 60         # watch telemetry over Wi-Fi
```

Wi-Fi name, password and robot token go in `firmware/wifi.env` (copy
`wifi.env.example`); it is not committed. The token travels unencrypted over both
Wi-Fi and Bluetooth, so use it only where you trust who is listening.

Pushes to `master` that touch `web/` publish the page.

## Known limits and ideas

- It still drifts a little, and drives backward more weakly than forward at low
  speed. Gearbox slack and friction are the suspects; the simulation does not
  model them well enough to tune from.
- The top wheel speed (about 2.2 m/s) is extrapolated from a ramp to 30% duty
  with the wheels off the ground. Measuring it would show whether the 1.3 m/s
  drive limit can be raised.
- Nothing arbitrates between a Wi-Fi and a Bluetooth client driving at once.
- Position hold survives a reconnect, while the page assumes it is off.
- Instruction RAM is nearly full; moving Wi-Fi code out of it would free some.

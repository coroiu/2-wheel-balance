# Rust firmware (ESP-IDF)

Rewrite of the C++ firmware in `../src`, for the Adafruit Feather ESP32 V2.
Hardware-independent logic lives in `../balance-core`.

```bash
. ~/export-esp.sh                          # once per shell
cargo run --release --bin imu-readout      # build, flash, monitor
(cd ../balance-core && cargo test)         # host tests and simulation
../tools/serial.py /dev/cu.usbserial-XXXX --seconds 10
```

Tools: `cargo install espup espflash ldproxy`, then `espup install --targets esp32`.

| Program       | Purpose                                                        |
|---------------|----------------------------------------------------------------|
| `i2c-scan`    | Lists I2C devices and checks the IMU identity registers        |
| `imu-readout` | Raw IMU data and tilt estimates at 20 Hz                       |
| `motor-ramp`  | Finds breakaway and stop duty; compares PWM frequency and decay |
| `balance`     | 200 Hz balance controller, disarmed until `arm`                |

## Hardware

- Adafruit Feather ESP32 V2 (ESP32 rev 3.0, 8 MB flash)
- LSM9DS1 on I2C (SDA 22, SCL 20). GPIO2 must be high.
- SparkFun TB6612FNG-style driver. Right (USB end) IN1/IN2/PWM:
  12/27/33. Left (IMU end): 32/15/13. The old C++ names these the other way.
- Encoders: right 7/21, left 37/8.
- 3S LiPo.

The wheel axle runs along the IMU's Y axis, so tilt is a rotation about Y.
Forward (positive tilt) is away from the "DANKY" label.

## Hand tilt test (2026-12-04)

- Gyro Y has the opposite sign to the accelerometer-derived angle. With the sign
  corrected, the two agree within a few percent over large swings.
- While shaken by hand, accelerometer-only tilt was off by about 11 degrees RMS.
  Replaying the recording (20 Hz samples) with the filter: 3.1 at a 0.5 s time
  constant, 1.7 at 1 s, 0.9 at 2 s.
- Gyro bias moved by about 0.25 dps during the test.
- Held where it felt balanced, the robot read between -2 and +2 degrees.
- Recording: `~/code/2-wheel-balance-backup/tilt-test-2026-12-04.csv`.
- Retest with the corrected sign and a 1.5 s time constant: during hand shaking
  the accelerometer was off by 18 degrees RMS and the filter by 1.3, measured
  against the integrated gyro (`tilt-test2-2026-12-04.csv`).

## Measured on the board (USB power only, 2026-12-04)

- IMU answers at 0x6B (accel/gyro, ID 0x68) and 0x1E (magnetometer, ID 0x3D).
- Sampling holds 200 Hz; the longest interval seen while balancing code ran
  was about 5.2 ms.
- Gyro bias is roughly (1.8, 0.5, 0.9) dps and shifts a few tenths between
  boots. One boot gave about (4.7, -4.5, 5.1), which went wrong 0.6 s later.
  The cause is unknown. Calibration now waits 1 s and needs two agreeing
  windows; 12 of 12 restarts after that change left under 0.05 dps residual.
- At rest, gyro-only integration drifted under 1 degree per minute.
- Encoders gave no stray edges with the wheels still.

## Motors (battery, wheels off the ground)

- Right motor, 20 kHz, brake decay: forward as commanded, breakaway about 0.04
  duty, stops about 0.02, speed linear in duty up to 0.30. Its encoder had no
  invalid transitions and counts down going forward. Data:
  `../data/ramp-right-fwd-20khz-brake.csv`.
- The old `src/wheel.cpp` copies channel A into the previous B reading, which
  would corrupt its direction detection.

## Controller

A DC motor command mostly sets wheel speed, but catching a fall takes
acceleration, so the integral of tilt error (`ka`) is a main term. In
`balance-core/tests/simulation.rs`, tilt PD without it fell. The plant there is
guessed. With a 0.7 m/s top speed some plant variants still fall, so retune
after measuring the motors.

The original flash contents are backed up outside the repo, in
`~/code/2-wheel-balance-backup/`. Restore with
`espflash write-bin 0x0 <file>`.

## Not yet verified on the robot

- Left motor direction (`LEFT_SIGN` in `src/motors.rs`)
- Motor friction values and all controller gains (simulation only)
- Whether the driver's STBY pin is tied high

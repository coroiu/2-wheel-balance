# Rust firmware (ESP-IDF)

Rewrite of the C++ firmware in `../src`, for the Adafruit Feather ESP32 V2.
Hardware-independent logic lives in `../balance-core`.

```bash
. ~/export-esp.sh                          # once per shell
cargo run --release --bin imu-readout      # build, flash over USB, monitor
(cd ../balance-core && cargo test)         # host tests and simulation
../tools/serial.py /dev/cu.usbserial-XXXX --seconds 10
../tools/flash.sh usb /dev/cu.usbserial-XXXX   # install balance with OTA slots
../tools/flash.sh wifi                         # update balance over Wi-Fi
../tools/robot.py run                          # balance until Ctrl-C
../tools/robot.py console --send "2:session 55" --seconds 60
```

Tools: `cargo install espup espflash ldproxy`, then `espup install --targets esp32`.

## Wi-Fi

Copy `wifi.env.example` to `wifi.env` and fill it in; the values are built into
the firmware. Only `balance` has networking, so flashing another program means
going back over USB afterwards. The protocol is described in `src/net.rs`.

- If the connected client armed the robot, it stops when the connection closes
  or is silent for 2 s. Just watching does not affect a button session.
- Updates are refused while the motors run.
- A new image that cannot get online within 60 s is rolled back. It is confirmed
  8 s after getting online, so that a crash soon after Bluetooth starts also
  rolls it back. Another update is refused until then.
- The token travels unencrypted: trusted networks only.

## Bluetooth

`balance` also offers the Nordic UART Service as `danky`, for the web remote;
the protocol is in `../web/README.md`, and `src/ble.rs` implements it. It needs
only `ROBOT_TOKEN` and no pairing. The token is readable by anyone listening
within radio range.

- It starts once Wi-Fi is up, or after the first failed attempt to connect.
- One Bluetooth client at a time, beside one network client. Both feed the same
  command queue and receive all output, including each other's replies. Either
  can stop the robot. Losing one stops it only if that connection armed it, even
  if the other has armed it since. Two clients driving at once take turns line by
  line.
- Telemetry is thinned to about 17 rows a second.
- After a crash, watchdog or brownout reset the next boot has no Bluetooth, so
  that a fault in it cannot block updates. Reset or power cycle to get it back.
- A network client is told on connecting: `# ble <state>, free heap ...`.
- While a Bluetooth client is connected, lost Wi-Fi is retried only every 15 s.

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

- Both motors drive forward for a positive command. With brake decay they break
  away at 0.03-0.04 duty, stop at 0.02-0.03, and speed is linear in duty up to
  0.30, the same in both directions.
- PWM at 1, 5 and 20 kHz behaved the same with brake decay (right wheel).
- Coast decay (PWM on the IN pins) is far worse: no motion up to 0.30 at 20 kHz,
  breakaway 0.21 at 1 kHz. Keep brake decay at 20 kHz.
- Encoders: a handful of invalid transitions in one of the first runs, none in
  the batch. Forward counts up on the left and down on the right.
- Data: `../data/ramp-*.csv`. Not yet measured under load.
- Ten hand turns gave 4082 (left) and 4088 (right) counts: 408.5 per
  revolution. Wheel diameter 68.5 mm.
- Extrapolated top speed with no load: about 2.2 m/s.
- The old `src/wheel.cpp` copies channel A into the previous B reading, which
  would corrupt its direction detection.

## Controller

The controller outputs a wheel speed, and the motor duty follows from the
measured top speed, friction compensation and encoder feedback. Catching a fall
takes acceleration, so the integral of tilt error (`ka`) is a main term: in an
earlier version of `balance-core/tests/simulation.rs`, tilt PD without it fell.
The current gains keep all tested plant variants up in simulation. The pendulum
length, motor lag and friction under load are still guesses.

Pushed, it settles roughly where it ends up. `hold on` makes it return instead:
the balance point is learned from wheel speed, and learning at full rate adds up
to remembering position.

A more aggressive tuning from the simulation (`kp 0.09, kd 0.006, ka 0.6, kv 8,
ki 1.5`, learning paused during pushes) was much worse on the robot: it
oscillated with duty at the limit and drove 1.5 m after engaging
(`../data/balance-untethered-2.csv`). It was reverted. The simulation lacks
something that matters, so do not trust its gain rankings until it reproduces
that run.

The accelerometer angle is corrected for the robot's own acceleration, from the
wheel speed and gyro (`MotionCorrection`). Without it the tilt estimate was off
by up to about 4 degrees during hard corrections, and the robot rolled slowly
forward and then snapped back about every 5 s
(`../data/balance-untethered-3.csv`). Replayed on that recording and the first
untethered one, the correction brings disagreement with the gyro over 1 s from
0.77 and 0.54 degrees RMS to about 0.68 and 0.40 with the sensor swing included,
down from 1.78 and 0.87 without any correction. The simulation already modelled
this error but did not reproduce that cycle, and with the correction it keeps
moving after a push for the longer pendulum, so something is still missing,
probably gearbox slack.

With the correction it stood still for half a minute at a time, but drifted at
about 0.1 m/s after pushes, because rolling during the push moved the learned
balance point, and hard pushes ran into the duty limit of 0.6
(`../data/balance-untethered-4.csv`). Learning now pauses for 1.5 s after a high
tilt rate, and the limits were raised.

`balance` stops itself beyond 35 degrees of tilt or 3 m of travel, and caps
duty at 0.9 until told otherwise (`limit`). `arm` and `session <seconds>` also
limit each run to 120 s; `session` without a duration, and the button, do not.

A software restart or panic does not reset the PWM hardware, which could keep
driving the motors and used to hang the next boot. `Board::take` resets it
first. After that fix, 8 restarts and 4 network updates ran without a fault.

A second startup hang showed up with a later build: after some network updates
it stuck in the first duty update after configuring a PWM channel (interrupt
watchdog), and rolled back. `Board::take` no longer updates a channel straight
after configuring it and pauses 3 ms between setup steps. After that, 7 network
updates and 4 restarts ran without a fault.

## Driving

`drive <speed> <turn>` in m/s, limited to 1.3 and 0.4 (`balance-core/src/drive.rs`).
A request lapses after 0.4 s, so a lost connection leaves the robot balancing.
Speed changes are eased in at 1.5 m/s² (0.5 at first, which felt like lag).
While driving, the lean asked for counts the speed as at most 0.4 m/s off, so
that high requests do not tip it over. In simulation drives up to 1.3 m/s stay
upright on motors with 1.8-2.4 m/s top speed; 1.5 fell on the weakest. The
user then drove this build from the web remote and was very pleased; the speeds
reached were not recorded. Turning adds to the left wheel and takes
from the right, using only the duty that balancing leaves. While driving, the
balance point is not learned and the travel limit does not apply. A balance
point error of e degrees shows up as a speed error of about e/6 m/s.

    tools/robot.py console --seconds 8 --drive 2:1.5:0.15:0 --log drive.log

The first real move (0.15 m/s for 1.5 s, `../data/balance-drive-1.csv`) covered
only about 4 cm during the command: the 0.9 degree lean it asked for did not
overcome friction and gear slack. While driving, extra lean now builds up at
6 degrees per metre the robot falls behind, up to 3 degrees, and is released
within a fraction of a second afterwards. In simulation 3 s at 0.2 m/s covers
about 0.75 m. On the robot the same move then covered 0.20 m during the command
but coasted on to 0.67 m (`../data/balance-drive-2.csv`), so the extra lean now
also brakes after driving, until the wheels are nearly still or for 2 s. With
that it covered 0.16 m during the command and 0.42 m by the end, but the same
move backward only reached -0.05 m/s (`../data/balance-drive-4.csv`), so the
extra lean now builds twice as fast (12 degrees per metre, `drivegain`), which
reached -0.12 m/s (`../data/balance-drive-5.csv`). A 1 s turn at 0.08 m/s moved
the wheels only 0.019 m apart and back (`../data/balance-turn-1.csv`), so a
turn that falls short is now pushed harder (`turngain`). That turned the robot,
which then rolled forward 0.6 m (`../data/balance-turn-2.csv`), so turning now
holds the speed and brakes afterwards like driving does. It still crept on after
braking (`../data/balance-turn-3.csv`, about 0.6 m) while the balance point was
relearned; relearning about three times faster cut that to 0.44 m
(`../data/balance-turn-4.csv`). That rate is now the default, and once
undisturbed the robot also leans gently back toward where it came to rest
(2 degrees per metre). Pushes still leave it where it ends up. On the robot it
still drifts a little.

## Untethered runs (2026-12-04)

On a power bank with position holding (the only behaviour then), it balanced for
over a minute at a time and recovered from pushes that sent it 0.4-0.7 m,
usually settling in 3-6 s (`../data/balance-untethered-1.csv`).

## Button and LED

The Feather's user button starts a session, or stops whatever is armed.

| LED    | Meaning                               |
|--------|---------------------------------------|
| off    | idle                                  |
| blue   | calibrating the gyro, do not touch    |
| yellow | armed: stand it upright to engage     |
| green  | motors live                           |
| purple | receiving new firmware                |
| red    | IMU fault                             |

The original flash contents are backed up outside the repo, in
`~/code/2-wheel-balance-backup/`. Restore with
`espflash write-bin 0x0 <file>`.

## Direction check (2026-12-04)

Held in the air with speed proportional to tilt, both wheels chased the fall
both ways, and measured wheel speed followed the target
(`../data/balance-direction-check-air.csv`).

## First floor runs (2026-12-04)

With the simulation gains, starting trim 0.5 and duty capped at 0.6, telemetry
shows two runs of 24 s and 29 s (`../data/balance-floor-1.csv`). The first
ended at the travel limit after drifting back while the trim adapted; the second
ended when the two-minute session expired. Trim settled near 4.5 degrees, tilt
stayed within about 1 degree of it, and duty stayed under 0.25. The user confirmed
it balanced by itself. The stiff USB cable nudges it back and forth.

## Not yet verified on the robot

- Motor friction and top wheel speed under load; the gains started from the
  simulation and were adjusted only a little on the robot
- Whether the driver's STBY pin is tied high

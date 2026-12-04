//! Balance controller. Starts disarmed.
//!
//! Commands: `arm`, `stop`, `gains <kp> <kd> <ka> <kv> <ki>`, `trim <deg>`,
//! `friction <duty> <smoothing>`. After `arm`, hold the robot upright until the
//! motors engage.

use std::time::{Duration, Instant};

use balance_core::balance::{Controller, Gains, State, Supervisor, INITIAL_GAINS};
use balance_core::motor::Compensation;
use balance_core::tilt::{accel_angle_deg, ComplementaryFilter, FILTER_TIME_CONSTANT_S};
use balance_firmware::board::Board;
use balance_firmware::{console, lsm9ds1};

const PERIOD: Duration = Duration::from_millis(5);
/// Where the robot was held when it felt balanced, within a degree or two.
const INITIAL_TRIM_DEG: f32 = 0.5;

fn parse<const N: usize>(words: &[&str]) -> Option<[f32; N]> {
    let values: Vec<f32> = words
        .iter()
        .filter_map(|w| w.parse().ok())
        .filter(|v: &f32| v.is_finite())
        .collect();
    (words.len() == N).then(|| values.try_into().ok()).flatten()
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    let mut board = Board::take()?;
    lsm9ds1::init(&mut board.i2c)?;

    let bias = lsm9ds1::calibrate_gyro(&mut board.i2c)?;

    let commands = console::commands()?;
    let telemetry = console::telemetry()?;
    console::prioritize_current_task();

    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let mut controller = Controller::new(INITIAL_GAINS, INITIAL_TRIM_DEG);
    let mut supervisor = Supervisor::default();
    let mut compensation = Compensation {
        kinetic_duty: 0.10,
        smoothing: 0.03,
    };
    let mut last = Instant::now();
    let mut next = last;
    let mut count = 0u32;
    let mut max_dt = 0.0f32;
    let _ = telemetry.send("state,angle,rate,command,duty,trim,speed,max_dt_ms".into());

    loop {
        while let Ok(line) = commands.try_recv() {
            let words: Vec<&str> = line.split_whitespace().collect();
            let mut accepted = true;
            match words.split_first() {
                Some((&"arm", [])) => {
                    controller.reset();
                    supervisor.arm();
                }
                Some((&"gains", rest)) => match parse::<5>(rest) {
                    Some([kp, kd, ka, kv, ki]) => controller.gains = Gains { kp, kd, ka, kv, ki },
                    None => accepted = false,
                },
                Some((&"trim", rest)) => match parse::<1>(rest) {
                    Some([trim]) => controller.trim_deg = trim.clamp(-10.0, 10.0),
                    None => accepted = false,
                },
                Some((&"friction", rest)) => match parse::<2>(rest) {
                    Some([duty, smoothing]) => {
                        compensation = Compensation {
                            kinetic_duty: duty.clamp(0.0, 0.6),
                            smoothing: smoothing.clamp(0.0, 0.5),
                        }
                    }
                    None => accepted = false,
                },
                // Anything unrecognised also stops the motors.
                _ => {
                    supervisor.disarm();
                    accepted = words.as_slice() == ["stop"];
                }
            }
            let verdict = if accepted { "ok" } else { "rejected" };
            let _ = telemetry.try_send(format!("# {verdict}: {line}"));
        }

        let reading = lsm9ds1::read_accel(&mut board.i2c)
            .and_then(|a| Ok((a, lsm9ds1::read_gyro(&mut board.i2c)?)));
        let (a, g) = match reading {
            Ok(reading) => reading,
            Err(error) => {
                board.motors.stop()?;
                supervisor.disarm();
                let _ = telemetry.try_send(format!("# imu error: {error}"));
                std::thread::sleep(Duration::from_millis(100));
                continue;
            }
        };
        let now = Instant::now();
        let dt = (now - last).as_secs_f32();
        last = now;
        max_dt = max_dt.max(dt);

        let rate = lsm9ds1::tilt_rate(g, bias);
        let angle = filter.update(rate, accel_angle_deg(a[0], a[2]), dt);

        let before = supervisor.state();
        let state = supervisor.update(angle - controller.trim_deg, dt);
        let (command, duty) = if state == State::Running {
            if before != State::Running {
                controller.reset();
            }
            let command = controller.update(angle, rate, dt);
            (command, compensation.duty(command))
        } else {
            (0.0, 0.0)
        };
        if let Err(error) = board.motors.set(duty, duty) {
            supervisor.disarm();
            let _ = board.motors.stop();
            let _ = telemetry.try_send(format!("# motor error: {error}"));
        }

        count += 1;
        if count % 10 == 0 {
            let _ = telemetry.try_send(format!(
                "{state:?},{angle:.2},{rate:.2},{command:.3},{duty:.3},{:.2},{:.3},{:.2}",
                controller.trim_deg,
                controller.speed_estimate,
                max_dt * 1000.0
            ));
            max_dt = 0.0;
        }

        next += PERIOD;
        match next.checked_duration_since(Instant::now()) {
            Some(wait) => std::thread::sleep(wait),
            None => {
                next = Instant::now();
                // Let lower priority tasks run even when overloaded.
                std::thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

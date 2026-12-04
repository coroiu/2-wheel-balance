//! Balance controller. Starts disarmed.
//!
//! Commands: `arm`, `session` (re-arm after every stop for five minutes), `stop`, `gains <kp> <kd> <ka> <kv> <ki> <kx>`, `trim <deg>`,
//! `friction <duty> <smoothing>`, `limit <duty>`. After `arm`, hold the robot upright until the
//! motors engage.

use std::sync::atomic::Ordering::SeqCst;
use std::time::{Duration, Instant};

use balance_core::balance::{Controller, Gains, State, Supervisor, INITIAL_GAINS};
use balance_core::motor::{speed_duty, Compensation, FREE_FRICTION};
use balance_core::odometry::Odometry;
use balance_core::tilt::{accel_angle_deg, ComplementaryFilter, FILTER_TIME_CONSTANT_S};
use balance_firmware::board::Board;
use balance_firmware::encoders;
use balance_firmware::{console, lsm9ds1, net};

const PERIOD: Duration = Duration::from_millis(5);
const SESSION: Duration = Duration::from_secs(300);
/// Pause before re-arming within a session.
const REARM_DELAY: Duration = Duration::from_secs(2);
/// Stop if the robot gets this far from where it started.
const MAX_TRAVEL_M: f32 = 1.5;
/// Duty cap for early trials; raise with `limit`.
const INITIAL_DUTY_LIMIT: f32 = 0.6;
/// Where the controller's balance point settled on the floor.
const INITIAL_TRIM_DEG: f32 = 4.3;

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

    encoders::start()?;
    let (command_sender, commands) = console::commands()?;
    if let Some(modem) = board.modem.take() {
        net::start(modem, command_sender)?;
    }
    let bias = lsm9ds1::calibrate_gyro(&mut board.i2c)?;

    let telemetry = console::telemetry()?;
    console::prioritize_current_task();

    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let mut controller = Controller::new(INITIAL_GAINS, INITIAL_TRIM_DEG);
    let mut supervisor = Supervisor::default();
    let mut compensation = FREE_FRICTION;
    let mut duty_limit = INITIAL_DUTY_LIMIT;
    let mut odometry = Odometry::default();
    let mut session_end: Option<Instant> = None;
    let mut disarmed_since = Instant::now();
    let mut last = Instant::now();
    let mut next = last;
    let mut count = 0u32;
    let mut max_dt = 0.0f32;
    let _ = telemetry
        .send("state,angle,rate,target_mps,duty,trim,speed_mps,position_m,max_dt_ms".into());

    loop {
        while let Ok(line) = commands.try_recv() {
            let words: Vec<&str> = line.split_whitespace().collect();
            let mut accepted = true;
            match words.split_first() {
                Some((&"arm", [])) => {
                    controller.reset();
                    supervisor.arm();
                }
                Some((&"session", [])) => {
                    session_end = Some(Instant::now() + SESSION);
                    controller.reset();
                    supervisor.arm();
                }
                Some((&"gains", rest)) => match parse::<6>(rest) {
                    Some([kp, kd, ka, kv, ki, kx]) => {
                        controller.gains = Gains {
                            kp,
                            kd,
                            ka,
                            kv,
                            ki,
                            kx,
                        }
                    }
                    None => accepted = false,
                },
                Some((&"trim", rest)) => match parse::<1>(rest) {
                    Some([trim]) => controller.trim_deg = trim.clamp(-10.0, 10.0),
                    None => accepted = false,
                },
                Some((&"limit", rest)) => match parse::<1>(rest) {
                    Some([limit]) => duty_limit = limit.clamp(0.0, 1.0),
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
                    session_end = None;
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
                session_end = None;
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

        // The right encoder counts down going forward.
        let counts = (encoders::LEFT.counts().position - encoders::RIGHT.counts().position) as f32;
        odometry.update(counts / 2.0, angle, dt);

        match session_end {
            Some(end) if now >= end => {
                session_end = None;
                supervisor.disarm();
                let _ = telemetry.try_send("# session over".into());
            }
            Some(_) if supervisor.state() == State::Disarmed => {
                if now - disarmed_since >= REARM_DELAY {
                    supervisor.arm();
                }
            }
            _ => {}
        }
        if supervisor.state() != State::Disarmed {
            disarmed_since = now;
        }

        if net::UPDATING.load(SeqCst) {
            session_end = None;
            supervisor.disarm();
        }

        let before = supervisor.state();
        let mut state = supervisor.update(angle - controller.trim_deg, dt);
        if state == State::Running && before != State::Running {
            controller.reset();
            odometry.reset_position();
        }
        if state == State::Running && odometry.position_m.abs() > MAX_TRAVEL_M {
            supervisor.disarm();
            state = State::Disarmed;
            let _ = telemetry.try_send("# stopped: travelled too far".into());
        }
        net::MOTORS_IDLE.store(state != State::Running, SeqCst);
        let (target, duty) = if state == State::Running {
            let target =
                controller.update(angle, rate, odometry.speed_mps, odometry.position_m, dt);
            let duty = speed_duty(&compensation, target, odometry.speed_mps);
            (target, duty.clamp(-duty_limit, duty_limit))
        } else {
            (0.0, 0.0)
        };
        if let Err(error) = board.motors.set(duty, duty) {
            supervisor.disarm();
            let _ = board.motors.stop();
            let _ = telemetry.try_send(format!("# motor error: {error}"));
        }

        count += 1;
        if count % 4 == 0 {
            let _ = telemetry.try_send(format!(
                "{state:?},{angle:.2},{rate:.2},{target:.3},{duty:.3},{:.2},{:.3},{:.3},{:.2}",
                controller.trim_deg,
                odometry.speed_mps,
                odometry.position_m,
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

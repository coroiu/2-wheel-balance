//! Balance controller. Starts disarmed.
//!
//! Commands: `arm` (one run), `session [seconds]` (re-arm after every stop,
//! without time limits unless a duration is given), `stop`,
//! `gains <kp> <kd> <ka> <kv> <ki> <kx>`, `trim <deg>`,
//! `friction <duty> <smoothing>`, `limit <duty>`, `hold on|off` (return after
//! being pushed; off at startup), `drive <m/s> <turn m/s>` (lapses unless
//! repeated; turning speeds up the left wheel and slows the right), `drivegain <deg/m>`, `turngain <1/s>`, `version`, `reboot`.
//! The Feather's user button
//! starts an unlimited session, or stops whatever is armed. The LED colours are
//! listed in `led::Status`.

use std::sync::atomic::Ordering::SeqCst;
use std::time::{Duration, Instant};

use balance_core::balance::{Controller, Gains, State, Supervisor, INITIAL_GAINS, MAX_RUN_S};
use balance_core::drive::{wheel_duties, Drive};
use balance_core::motor::{Compensation, FREE_FRICTION};
use balance_core::odometry::Odometry;
use balance_core::tilt::{
    accel_angle_deg, ComplementaryFilter, MotionCorrection, FILTER_TIME_CONSTANT_S,
};
use balance_firmware::board::Board;
use balance_firmware::encoders;
use balance_firmware::led::Status;
use balance_firmware::{console, lsm9ds1, net};

const PERIOD: Duration = Duration::from_millis(5);
/// How long since the last change before the button is read again.
const DEBOUNCE: Duration = Duration::from_millis(30);
/// Pause before re-arming within a session.
const REARM_DELAY: Duration = Duration::from_secs(2);
/// Without position holding, coming to rest for this long moves the origin.
const REST_SPEED_MPS: f32 = 0.05;
const REST_TIME_S: f32 = 1.0;
/// Stop if the robot gets this far from its origin: where it engaged or, without
/// position holding, where it last came to rest.
const MAX_TRAVEL_M: f32 = 3.0;
/// Duty cap for early trials; raise with `limit`.
const INITIAL_DUTY_LIMIT: f32 = 0.9;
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
    board.led.show(Status::Calibrating)?;
    let bias = lsm9ds1::calibrate_gyro(&mut board.i2c)?;

    let telemetry = console::telemetry()?;
    console::prioritize_current_task();

    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let mut controller = Controller::new(INITIAL_GAINS, INITIAL_TRIM_DEG);
    let mut supervisor = Supervisor::default();
    let mut compensation = FREE_FRICTION;
    let mut duty_limit = INITIAL_DUTY_LIMIT;
    let mut odometry = Odometry::default();
    let mut correction = MotionCorrection::default();
    let mut drive = Drive::default();
    // Half the difference between the wheels, left minus right.
    let mut turning = Odometry::default();
    // `Some` while in a session, holding its end if it has one.
    let mut session: Option<Option<Instant>> = None;
    let mut resting_s = 0.0f32;
    let mut button_down = false;
    let mut button_changed = Instant::now();
    let mut disarmed_since = Instant::now();
    let mut last = Instant::now();
    let mut next = last;
    let mut count = 0u32;
    let mut max_dt = 0.0f32;
    let _ = telemetry.send(
        "state,angle,rate,target_mps,duty,trim,speed_mps,position_m,max_dt_ms,drive_mps,turn_mps"
            .into(),
    );

    loop {
        while let Ok(line) = commands.try_recv() {
            let words: Vec<&str> = line.split_whitespace().collect();
            // Arrives many times a second, so it is not acknowledged.
            if let Some((&"drive", rest)) = words.split_first() {
                match parse::<2>(rest) {
                    Some([speed, turn]) => drive.request(speed, turn),
                    None => {
                        let _ = telemetry.try_send(format!("# rejected: {line}"));
                    }
                }
                continue;
            }
            // Answered without touching anything.
            if words == ["version"] {
                let _ = telemetry.try_send(format!("# version {}", env!("BUILD_VERSION")));
                continue;
            }
            let mut accepted = true;
            match words.split_first() {
                Some((&"arm", [])) => {
                    controller.reset();
                    supervisor.set_run_limit(Some(MAX_RUN_S));
                    supervisor.arm();
                }
                Some((&"session", rest)) => {
                    let seconds = parse::<1>(rest).map(|[s]| s.clamp(0.0, 3600.0));
                    if rest.is_empty() || seconds.is_some() {
                        session =
                            Some(seconds.map(|s| Instant::now() + Duration::from_secs_f32(s)));
                        controller.reset();
                        supervisor.set_run_limit(seconds.map(|_| MAX_RUN_S));
                        supervisor.arm();
                    } else {
                        accepted = false;
                    }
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
                Some((&"turngain", rest)) => match parse::<1>(rest) {
                    Some([gain]) => drive.turn_ki = gain.clamp(0.0, 30.0),
                    None => accepted = false,
                },
                Some((&"drivegain", rest)) => match parse::<1>(rest) {
                    Some([gain]) => controller.drive_ki = gain.clamp(0.0, 40.0),
                    None => accepted = false,
                },
                Some((&"trim", rest)) => match parse::<1>(rest) {
                    Some([trim]) => controller.trim_deg = trim.clamp(-10.0, 10.0),
                    None => accepted = false,
                },
                // For testing that the firmware survives a software restart.
                Some((&"reboot", [])) => {
                    board.motors.stop()?;
                    unsafe { esp_idf_svc::sys::esp_restart() }
                }
                Some((&"hold", &[mode @ ("on" | "off")])) => {
                    controller.hold_position = mode == "on";
                    odometry.reset_position();
                }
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
                    session = None;
                    supervisor.disarm();
                    accepted = words.as_slice() == ["stop"];
                }
            }
            let verdict = if accepted { "ok" } else { "rejected" };
            let _ = telemetry.try_send(format!("# {verdict}: {line}"));
        }

        // Writing flash stalls the processor, so do nothing but stay stopped.
        if net::UPDATING.load(SeqCst) {
            session = None;
            supervisor.disarm();
            board.motors.stop()?;
            board.led.show(Status::Updating)?;
            net::MOTORS_IDLE.store(true, SeqCst);
            std::thread::sleep(Duration::from_millis(20));
            continue;
        }

        let reading = lsm9ds1::read_accel(&mut board.i2c)
            .and_then(|a| Ok((a, lsm9ds1::read_gyro(&mut board.i2c)?)));
        let (a, g) = match reading {
            Ok(reading) => reading,
            Err(error) => {
                board.motors.stop()?;
                supervisor.disarm();
                session = None;
                board.led.show(Status::Fault)?;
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
        let accel_angle =
            accel_angle_deg(a[0], a[2]) + correction.update(odometry.speed_mps, rate, dt);
        let angle = filter.update(rate, accel_angle, dt);

        // The right encoder counts down going forward.
        let left = encoders::LEFT.counts().position as f32;
        let right = -encoders::RIGHT.counts().position as f32;
        odometry.update((left + right) / 2.0, angle, dt);
        // Tilting moves both wheels alike, so it cancels here.
        turning.update((left - right) / 2.0, 0.0, dt);

        let pressed = board.button.is_low();
        if pressed != button_down && now - button_changed >= DEBOUNCE {
            button_down = pressed;
            button_changed = now;
            if pressed {
                if session.is_some() || supervisor.state() != State::Disarmed {
                    session = None;
                    supervisor.disarm();
                    let _ = telemetry.try_send("# button: stop".into());
                } else {
                    session = Some(None);
                    controller.reset();
                    supervisor.set_run_limit(None);
                    supervisor.arm();
                    let _ = telemetry.try_send("# button: session".into());
                }
            }
        }

        match session {
            Some(Some(end)) if now >= end => {
                session = None;
                supervisor.disarm();
                let _ = telemetry.try_send("# session over".into());
            }
            Some(_)
                if supervisor.state() == State::Disarmed && now - disarmed_since >= REARM_DELAY =>
            {
                supervisor.arm();
            }
            _ => {}
        }

        if supervisor.state() != State::Disarmed {
            disarmed_since = now;
        }

        let before = supervisor.state();
        let mut state = supervisor.update(angle - controller.trim_deg, dt);
        if state != State::Running || before != State::Running {
            // Never set off the moment it engages.
            drive.reset();
        }
        drive.update(dt);
        if state == State::Running && before != State::Running {
            controller.reset();
            odometry.reset_position();
        }
        if odometry.speed_mps.abs() < REST_SPEED_MPS {
            resting_s += dt;
        } else {
            resting_s = 0.0;
        }
        // Driving is meant to travel, so the limit counts from where it ends.
        if drive.is_active() || (!controller.hold_position && resting_s >= REST_TIME_S) {
            odometry.reset_position();
        }
        if state == State::Running && odometry.position_m.abs() > MAX_TRAVEL_M {
            supervisor.disarm();
            state = State::Disarmed;
            let _ = telemetry.try_send("# stopped: travelled too far".into());
        }
        net::MOTORS_IDLE.store(state != State::Running, SeqCst);
        let status = if state == State::Running {
            Status::Running
        } else if state == State::Waiting || session.is_some() {
            Status::Armed
        } else {
            Status::Idle
        };
        board.led.show(status)?;
        let (target, duties) = if state == State::Running {
            controller.drive_mps = drive.speed_mps;
            controller.turning = drive.turn_mps != 0.0;
            let target =
                controller.update(angle, rate, odometry.speed_mps, odometry.position_m, dt);
            let turn = drive.boosted_turn(turning.speed_mps, dt);
            let duties = wheel_duties(
                &compensation,
                duty_limit,
                target,
                odometry.speed_mps,
                turn,
                turning.speed_mps,
            );
            (target, duties)
        } else {
            (0.0, (0.0, 0.0))
        };
        if let Err(error) = board.motors.set(duties.0, duties.1) {
            supervisor.disarm();
            let _ = board.motors.stop();
            let _ = telemetry.try_send(format!("# motor error: {error}"));
        }

        count += 1;
        if count % 4 == 0 {
            let _ = telemetry.try_send(format!(
                "{state:?},{angle:.2},{rate:.2},{target:.3},{:.3},{:.2},{:.3},{:.3},{:.2},{:.3},{:.3}",
                (duties.0 + duties.1) / 2.0,
                controller.trim_deg,
                odometry.speed_mps,
                odometry.position_m,
                max_dt * 1000.0,
                drive.speed_mps,
                turning.speed_mps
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

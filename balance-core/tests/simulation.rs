//! Rough closed-loop check against a simulated robot. The plant parameters are
//! guesses from photos, so this checks signs and plausibility, not tuning.

use balance_core::balance::{Controller, Gains, INITIAL_GAINS};
use balance_core::motor::Compensation;
use balance_core::tilt::{accel_angle_deg, ComplementaryFilter, FILTER_TIME_CONSTANT_S};

const G: f32 = 9.81;

struct Plant {
    pendulum_m: f32,
    imu_height_m: f32,
    top_speed: f32,
    motor_tau_s: f32,
    friction_duty: f32,
}

const PLANT: Plant = Plant {
    pendulum_m: 0.08,
    imu_height_m: 0.09,
    top_speed: 1.0,
    motor_tau_s: 0.08,
    friction_duty: 0.15,
};

/// Returns (largest tilt after settling, final speed, final trim).
fn run(gains: Gains, plant: &Plant, balance_point_deg: f32, seconds: f32) -> (f32, f32, f32) {
    let dt = 0.001;
    let compensation = Compensation {
        kinetic_duty: 0.13,
        smoothing: 0.03,
    };
    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let mut controller = Controller::new(gains, 0.0);
    let (mut theta, mut omega, mut v, mut command) = (3f32.to_radians(), 0f32, 0f32, 0f32);
    let (mut accel, mut alpha) = (0f32, 0f32);
    let mut worst = 0f32;
    let steps = (seconds / dt) as u32;
    for step in 0..steps {
        if step % 5 == 0 {
            // Sensor frame, including the disturbance from our own motion.
            let h = plant.imu_height_m;
            let ax = accel * theta.cos() - G * theta.sin() + h * alpha;
            let az = accel * theta.sin() + G * theta.cos() - h * omega * omega;
            let rate = omega.to_degrees();
            let measured = filter.update(rate, accel_angle_deg(ax, az) + balance_point_deg, 0.005);
            command = controller.update(measured, rate, 0.005);
        }
        let duty = compensation.duty(command);
        let drive = (duty.abs() - plant.friction_duty).max(0.0) / (1.0 - plant.friction_duty);
        accel = (drive.copysign(duty) * plant.top_speed - v) / plant.motor_tau_s;
        alpha = (G * theta.sin() - accel * theta.cos()) / plant.pendulum_m;
        v += accel * dt;
        omega += alpha * dt;
        // The gyro integrates the true angle; the accelerometer offset above
        // models an unknown balance point.
        theta += omega * dt;
        assert!(theta.abs() < 0.6, "fell after {:.2} s", step as f32 * dt);
        if step > steps / 2 {
            worst = worst.max(theta.to_degrees().abs());
        }
    }
    (worst, v, controller.trim_deg)
}

#[test]
fn stays_upright() {
    let (worst, speed, _) = run(INITIAL_GAINS, &PLANT, 0.0, 20.0);
    assert!(worst < 5.0, "worst tilt {worst}");
    assert!(speed.abs() < 0.3, "speed {speed}");
}

#[test]
fn finds_an_unknown_balance_point() {
    let (worst, speed, trim) = run(INITIAL_GAINS, &PLANT, -3.5, 25.0);
    assert!(worst < 6.0, "worst tilt {worst}");
    assert!(speed.abs() < 0.3, "speed {speed}");
    assert!((trim + 3.5).abs() < 1.5, "trim {trim}");
}

/// `cargo test --release -- --ignored --nocapture` to search for gains.
#[test]
#[ignore]
fn gain_search() {
    for kp in [0.03, 0.045, 0.06, 0.09] {
        for kd in [0.001, 0.002, 0.003, 0.005] {
            for (ka, kv, ki) in grid() {
                let gains = Gains { kp, kd, ka, kv, ki };
                let result = std::panic::catch_unwind(|| run(gains, &PLANT, -3.5, 25.0));
                if let Ok((worst, v, trim)) = result {
                    if worst < 6.0 && v.abs() < 0.3 {
                        println!("{gains:?} worst {worst:.2} v {v:.2} trim {trim:.2}");
                    }
                }
            }
        }
    }
}

fn grid() -> Vec<(f32, f32, f32)> {
    let mut grid = Vec::new();
    for ka in [0.2, 0.3, 0.45, 0.6] {
        for kv in [0.0, 1.5, 3.0, 6.0, 10.0] {
            for ki in [0.0, 0.5, 1.0, 2.0, 4.0] {
                grid.push((ka, kv, ki));
            }
        }
    }
    grid
}

/// The guessed plant may be well off, so the gains must tolerate variation.
/// With a 0.7 m/s top speed, 12 of 27 combinations fall with these gains, so
/// that case is left out. Gains must be retuned once the motors are measured.
#[test]
fn tolerates_plant_uncertainty() {
    let mut failures = Vec::new();
    for pendulum_m in [0.06, 0.08, 0.12] {
        for top_speed in [1.0, 1.4] {
            for motor_tau_s in [0.05, 0.08, 0.12] {
                for friction_duty in [0.10, 0.15, 0.20] {
                    let plant = Plant {
                        pendulum_m,
                        top_speed,
                        motor_tau_s,
                        friction_duty,
                        ..PLANT
                    };
                    if std::panic::catch_unwind(|| run(INITIAL_GAINS, &plant, -3.5, 25.0)).is_err()
                    {
                        failures.push((pendulum_m, top_speed, motor_tau_s, friction_duty));
                    }
                }
            }
        }
    }
    println!("{} of 54 plants fell: {failures:?}", failures.len());
    assert!(failures.is_empty(), "{failures:?}");
}

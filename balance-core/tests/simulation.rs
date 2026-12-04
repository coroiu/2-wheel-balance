//! Rough closed-loop check against a simulated robot. Top speed, friction and
//! encoder resolution come from measurements; the pendulum length, motor lag
//! and friction under load are guesses.

use balance_core::balance::{Controller, Gains, INITIAL_GAINS};
use balance_core::motor::{speed_duty, FREE_FRICTION};
use balance_core::odometry::{metres_per_count, Odometry, WHEEL_DIAMETER_M};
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
    top_speed: 2.2,
    motor_tau_s: 0.08,
    friction_duty: 0.06,
};

/// Returns (largest tilt after settling, final speed, final trim).
fn run(gains: Gains, plant: &Plant, balance_point_deg: f32, seconds: f32) -> (f32, f32, f32) {
    let dt = 0.001;
    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let mut controller = Controller::new(gains, 0.0);
    let (mut theta, mut omega, mut v, mut command) = (3f32.to_radians(), 0f32, 0f32, 0f32);
    let (mut accel, mut alpha) = (0f32, 0f32);
    let mut worst = 0f32;
    let mut odometry = Odometry::default();
    let mut x = 0f32;
    let steps = (seconds / dt) as u32;
    for step in 0..steps {
        if step % 5 == 0 {
            // Sensor frame, including the disturbance from our own motion.
            let h = plant.imu_height_m;
            let ax = accel * theta.cos() - G * theta.sin() + h * alpha;
            let az = accel * theta.sin() + G * theta.cos() - h * omega * omega;
            let rate = omega.to_degrees();
            let measured = filter.update(rate, accel_angle_deg(ax, az) + balance_point_deg, 0.005);
            // The encoders see the wheels relative to the tilting body.
            let relative = x - theta * WHEEL_DIAMETER_M / 2.0;
            let counts = (relative / metres_per_count()).floor();
            odometry.update(counts, measured, 0.005);
            command = controller.update(
                measured,
                rate,
                odometry.speed_mps,
                odometry.position_m,
                0.005,
            );
        }
        let duty = speed_duty(&FREE_FRICTION, command, odometry.speed_mps);
        let drive = (duty.abs() - plant.friction_duty).max(0.0) / (1.0 - plant.friction_duty);
        let wheel = v - omega * WHEEL_DIAMETER_M / 2.0;
        accel = (drive.copysign(duty) * plant.top_speed - wheel) / plant.motor_tau_s;
        alpha = (G * theta.sin() - accel * theta.cos()) / plant.pendulum_m;
        v += accel * dt;
        x += v * dt;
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

/// The guessed plant may be well off, so the gains must tolerate variation.
#[test]
fn tolerates_plant_uncertainty() {
    let mut failures = Vec::new();
    for pendulum_m in [0.06, 0.08, 0.12] {
        for top_speed in [1.6, 2.0, 2.4] {
            for motor_tau_s in [0.05, 0.08, 0.12] {
                for friction_duty in [0.03, 0.08, 0.15] {
                    let plant = Plant {
                        pendulum_m,
                        top_speed,
                        motor_tau_s,
                        friction_duty,
                        ..PLANT
                    };
                    if attempt(INITIAL_GAINS, &plant).is_none() {
                        failures.push((pendulum_m, top_speed, motor_tau_s, friction_duty));
                    }
                }
            }
        }
    }
    println!("{} of 81 plants fell: {failures:?}", failures.len());
    assert!(failures.is_empty(), "{failures:?}");
}

/// `cargo test --release -- --ignored --nocapture` to search for gains. Ranks
/// by how many plant variants stay up, then by tilt and drift on the nominal one.
#[test]
#[ignore]
fn gain_search() {
    std::panic::set_hook(Box::new(|_| {}));
    let mut results = Vec::new();
    for kp in [0.03, 0.045, 0.06, 0.09] {
        for kd in [0.001, 0.003, 0.006] {
            for ka in [0.2, 0.3, 0.45, 0.7] {
                for kv in [3.0, 6.0, 10.0, 15.0] {
                    for ki in [0.5, 1.0, 2.0, 4.0] {
                        for kx in [0.0, 3.0, 8.0] {
                            let gains = Gains {
                                kp,
                                kd,
                                ka,
                                kv,
                                ki,
                                kx,
                            };
                            let Some(nominal) = attempt(gains, &PLANT) else {
                                continue;
                            };
                            let mut survived = 0;
                            for pendulum_m in [0.06, 0.12] {
                                for top_speed in [1.6, 2.4] {
                                    for motor_tau_s in [0.05, 0.12] {
                                        for friction_duty in [0.03, 0.15] {
                                            let plant = Plant {
                                                pendulum_m,
                                                top_speed,
                                                motor_tau_s,
                                                friction_duty,
                                                ..PLANT
                                            };
                                            survived += u32::from(attempt(gains, &plant).is_some());
                                        }
                                    }
                                }
                            }
                            let score = nominal.0 + 5.0 * nominal.1.abs();
                            results.push((survived, score, nominal, gains));
                        }
                    }
                }
            }
        }
    }
    results.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.total_cmp(&b.1)));
    for r in results.iter().take(15) {
        println!("{}/16 (worst, speed, trim) {:.2?} {:?}", r.0, r.2, r.3);
    }
}

fn attempt(gains: Gains, plant: &Plant) -> Option<(f32, f32, f32)> {
    std::panic::catch_unwind(|| run(gains, plant, -3.5, 25.0)).ok()
}

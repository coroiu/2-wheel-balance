//! Rough closed-loop check against a simulated robot. Top speed, friction and
//! encoder resolution come from measurements; the pendulum length, motor lag
//! and friction under load are guesses.

use balance_core::balance::{Controller, Gains, FREE_TRIM_FRACTION, INITIAL_GAINS};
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
    let mut controller = Controller::new(gains, 0.0);
    controller.hold_position = true;
    let result = simulate(controller, plant, balance_point_deg, seconds, None);
    (result.worst_deg, result.speed, result.trim)
}

/// A shove on the body: an instant change of tilt rate.
struct Push {
    at_s: f32,
    rate_dps: f32,
}

#[allow(dead_code)]
struct Outcome {
    worst_deg: f32,
    speed: f32,
    trim: f32,
    /// After the push: time until the wheels stay slow.
    settle_s: f32,
    /// After the push: furthest and final distance from where it was pushed.
    furthest_m: f32,
    final_m: f32,
}

fn simulate(
    mut controller: Controller,
    plant: &Plant,
    balance_point_deg: f32,
    seconds: f32,
    push: Option<Push>,
) -> Outcome {
    let dt = 0.001;
    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let (mut theta, mut omega, mut v, mut command) = (3f32.to_radians(), 0f32, 0f32, 0f32);
    let (mut accel, mut alpha) = (0f32, 0f32);
    let mut worst = 0f32;
    let mut odometry = Odometry::default();
    let mut x = 0f32;
    let steps = (seconds / dt) as u32;
    let (mut origin, mut furthest, mut last_fast) = (0f32, 0f32, 0f32);
    let push_step = push.as_ref().map(|p| (p.at_s / dt) as u32);
    for step in 0..steps {
        if Some(step) == push_step {
            omega += push.as_ref().map_or(0.0, |p| p.rate_dps.to_radians());
            origin = x;
        }
        if let Some(pushed_at) = push_step.filter(|p| step >= *p) {
            furthest = furthest.max((x - origin).abs());
            if v.abs() > 0.05 {
                last_fast = (step - pushed_at) as f32 * dt;
            }
        }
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
        if step > steps / 2 && push_step.is_none() {
            worst = worst.max(theta.to_degrees().abs());
        }
    }
    Outcome {
        worst_deg: worst,
        speed: v,
        trim: controller.trim_deg,
        settle_s: last_fast,
        furthest_m: furthest,
        final_m: x - origin,
    }
}

fn pushed(gains: Gains, hold: bool, fraction: f32, rate_dps: f32) -> Option<Outcome> {
    std::panic::catch_unwind(|| {
        let mut controller = Controller::new(gains, 0.0);
        controller.hold_position = hold;
        controller.free_trim_fraction = fraction;
        let push = Push {
            at_s: 15.0,
            rate_dps,
        };
        simulate(controller, &PLANT, -3.5, 40.0, Some(push))
    })
    .ok()
}

#[test]
fn stays_where_pushed_unless_holding_position() {
    let plant = &fitted_plants()[3];
    let run = |hold| {
        let mut controller = Controller::new(INITIAL_GAINS, 0.0);
        controller.hold_position = hold;
        let push = Push {
            at_s: 15.0,
            rate_dps: 150.0,
        };
        simulate(controller, plant, -3.5, 40.0, Some(push))
    };
    let (free, held) = (run(false), run(true));
    println!("free {} held {}", free.final_m, held.final_m);
    assert!(held.final_m.abs() < 0.1, "held {}", held.final_m);
    assert!(
        free.final_m.abs() > 2.0 * held.final_m.abs(),
        "free {}",
        free.final_m
    );
}

#[test]
#[ignore]
fn push_study() {
    std::panic::set_hook(Box::new(|_| {}));
    let show = |name: &str, gains: Gains, hold: bool, fraction: f32| {
        for rate in [-150.0, 150.0] {
            match pushed(gains, hold, fraction, rate) {
                Some(o) => println!(
                    "{name:20} push {rate:5.0}: settle {:5.2}s furthest {:.2} final {:5.2}",
                    o.settle_s, o.furthest_m, o.final_m
                ),
                None => println!("{name:20} push {rate:5.0}: fell"),
            }
        }
    };
    show("hold", INITIAL_GAINS, true, 0.15);
    for fraction in [0.0, 0.1, 0.15, 0.3] {
        show(&format!("free {fraction}"), INITIAL_GAINS, false, fraction);
    }
    for kv in [3.0, 4.0, 8.0, 10.0] {
        let gains = Gains {
            kv,
            ..INITIAL_GAINS
        };
        show(&format!("free kv {kv}"), gains, false, 0.15);
    }
    for ka in [0.3, 0.7] {
        let gains = Gains {
            ka,
            ..INITIAL_GAINS
        };
        show(&format!("free ka {ka}"), gains, false, 0.15);
    }
    for kp in [0.045, 0.09] {
        let gains = Gains {
            kp,
            ..INITIAL_GAINS
        };
        show(&format!("free kp {kp}"), gains, false, 0.15);
    }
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

/// Plants matching the motor fit from the robot's recordings (lag about 0.16 s,
/// top speed 2.4 m/s, friction 0.045), over a range of pendulum lengths.
fn fitted_plants() -> Vec<Plant> {
    let mut plants = Vec::new();
    for pendulum_m in [0.08, 0.11, 0.15] {
        for motor_tau_s in [0.12, 0.2] {
            plants.push(Plant {
                pendulum_m,
                motor_tau_s,
                top_speed: 2.4,
                friction_duty: 0.045,
                ..PLANT
            });
        }
    }
    plants
}

/// Mean settle time, worst settle time, mean furthest distance and mean distance
/// rolled back after pushes. `None` if any plant falls.
fn push_score(gains: Gains, fraction: f32) -> Option<[f32; 4]> {
    let plants = fitted_plants();
    let mut sum = [0f32; 4];
    for plant in &plants {
        for rate_dps in [-150.0, 150.0] {
            let o = std::panic::catch_unwind(|| {
                let mut controller = Controller::new(gains, 0.0);
                controller.free_trim_fraction = fraction;
                let push = Push {
                    at_s: 15.0,
                    rate_dps,
                };
                simulate(controller, plant, -3.5, 35.0, Some(push))
            })
            .ok()?;
            sum[0] += o.settle_s;
            sum[1] = sum[1].max(o.settle_s);
            sum[2] += o.furthest_m;
            sum[3] += o.furthest_m - o.final_m.abs();
        }
    }
    let n = 2.0 * plants.len() as f32;
    Some([sum[0] / n, sum[1], sum[2] / n, sum[3] / n])
}

#[test]
fn pushes_die_out_on_the_fitted_plants() {
    let [mean, worst, far, back] = push_score(INITIAL_GAINS, FREE_TRIM_FRACTION).expect("fell");
    assert!(mean < 4.0 && worst < 6.0, "settle {mean} {worst}");
    assert!(far < 0.3 && back < 0.1, "distance {far} back {back}");
}

#[test]
#[ignore]
fn push_search() {
    std::panic::set_hook(Box::new(|_| {}));
    println!(
        "RESULT current: {:.2?}",
        push_score(INITIAL_GAINS, FREE_TRIM_FRACTION)
    );
    let mut results = Vec::new();
    for kp in [0.06, 0.075, 0.09] {
        for kd in [0.003, 0.006, 0.01] {
            for ka in [0.45, 0.6, 0.8] {
                for kv in [6.0, 7.0, 8.0] {
                    for ki in [1.5, 2.0, 3.0] {
                        for fraction in [0.3, 0.6, 1.0] {
                            let gains = Gains {
                                kp,
                                kd,
                                ka,
                                kv,
                                ki,
                                kx: 0.0,
                            };
                            if let Some(r) = push_score(gains, fraction) {
                                let cost = r[0] + 0.5 * r[1] + 3.0 * r[2] + 8.0 * r[3];
                                results.push((cost, r, gains, fraction));
                            }
                        }
                    }
                }
            }
        }
    }
    results.sort_by(|a, b| a.0.total_cmp(&b.0));
    println!(
        "RESULT (mean settle, worst settle, furthest, back) of {} stable",
        results.len()
    );
    for r in results.iter().take(12) {
        println!("RESULT {:.2?} {:?} fraction {}", r.1, r.2, r.3);
    }
}

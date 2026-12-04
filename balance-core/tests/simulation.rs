//! Rough closed-loop check against a simulated robot. Top speed, friction and
//! encoder resolution come from measurements; the pendulum length, motor lag
//! and friction under load are guesses.

use balance_core::balance::{Controller, Gains, FREE_TRIM_FRACTION, INITIAL_GAINS};
use balance_core::drive::Drive;
use balance_core::motor::{speed_duty, FREE_FRICTION};
use balance_core::odometry::{metres_per_count, Odometry, WHEEL_DIAMETER_M};
use balance_core::tilt::{
    accel_angle_deg, ComplementaryFilter, MotionCorrection, FILTER_TIME_CONSTANT_S,
};

const G: f32 = 9.81;

struct Plant {
    pendulum_m: f32,
    imu_height_m: f32,
    top_speed: f32,
    motor_tau_s: f32,
    friction_duty: f32,
    /// Whether the firmware removes wheel acceleration from the accelerometer.
    correct_motion: bool,
}

const PLANT: Plant = Plant {
    pendulum_m: 0.08,
    imu_height_m: 0.09,
    top_speed: 2.2,
    motor_tau_s: 0.08,
    friction_duty: 0.06,
    correct_motion: true,
};

/// Returns (largest tilt after settling, final speed, final trim).
fn run(gains: Gains, plant: &Plant, balance_point_deg: f32, seconds: f32) -> (f32, f32, f32) {
    let mut controller = Controller::new(gains, 0.0);
    controller.hold_position = true;
    let result = simulate(controller, plant, balance_point_deg, seconds, None, None);
    (result.worst_deg, result.speed, result.trim)
}

/// A remote control request, repeated like the real thing.
struct DriveRequest {
    from_s: f32,
    until_s: f32,
    speed_mps: f32,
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
    /// Distance covered since the drive request began.
    driven_m: f32,
}

fn simulate(
    mut controller: Controller,
    plant: &Plant,
    balance_point_deg: f32,
    seconds: f32,
    push: Option<Push>,
    drive_request: Option<DriveRequest>,
) -> Outcome {
    let mut drive = Drive::default();
    let mut driven_from = 0f32;
    let dt = 0.001;
    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);
    let (mut theta, mut omega, mut v, mut command) = (3f32.to_radians(), 0f32, 0f32, 0f32);
    let (mut accel, mut alpha) = (0f32, 0f32);
    let mut worst = 0f32;
    let mut odometry = Odometry::default();
    let mut correction = MotionCorrection::default();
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
        if let Some(r) = &drive_request {
            let t = step as f32 * dt;
            if step == (r.from_s / dt) as u32 {
                driven_from = x;
            }
            if step % 100 == 0 && t >= r.from_s && t < r.until_s {
                drive.request(r.speed_mps, 0.0);
            }
        }
        if step % 5 == 0 {
            drive.update(0.005);
            controller.drive_mps = drive.speed_mps;
            // Sensor frame, including the disturbance from our own motion.
            let h = plant.imu_height_m;
            let ax = accel * theta.cos() - G * theta.sin() + h * alpha;
            let az = accel * theta.sin() + G * theta.cos() - h * omega * omega;
            let rate = omega.to_degrees();
            let mut accel_angle = accel_angle_deg(ax, az) + balance_point_deg;
            let removed = correction.update(odometry.speed_mps, rate, 0.005);
            if plant.correct_motion {
                accel_angle += removed;
            }
            let measured = filter.update(rate, accel_angle, 0.005);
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
        driven_m: x - driven_from,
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
        simulate(controller, &PLANT, -3.5, 40.0, Some(push), None)
    })
    .ok()
}

#[test]
fn stays_where_pushed_unless_holding_position() {
    let free = pushed(INITIAL_GAINS, false, FREE_TRIM_FRACTION, 150.0).expect("fell");
    let held = pushed(INITIAL_GAINS, true, FREE_TRIM_FRACTION, 150.0).expect("fell");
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

#[test]
#[ignore]
fn correction_study() {
    std::panic::set_hook(Box::new(|_| {}));
    let aggressive = Gains {
        kp: 0.09,
        kd: 0.006,
        ka: 0.6,
        kv: 8.0,
        ki: 1.5,
        kx: 0.0,
    };
    for (name, gains) in [("current", INITIAL_GAINS), ("aggressive", aggressive)] {
        for correct_motion in [false, true] {
            for imu_height_m in [0.05, 0.09, 0.13] {
                for pendulum_m in [0.08, 0.15] {
                    let plant = Plant {
                        correct_motion,
                        imu_height_m,
                        pendulum_m,
                        motor_tau_s: 0.16,
                        top_speed: 2.4,
                        friction_duty: 0.045,
                    };
                    let result = std::panic::catch_unwind(|| {
                        let push = Push {
                            at_s: 15.0,
                            rate_dps: 150.0,
                        };
                        let c = Controller::new(gains, 0.0);
                        simulate(c, &plant, -3.5, 40.0, Some(push), None)
                    });
                    let text = match result {
                        Ok(o) => format!(
                            "settle {:5.2} furthest {:.2} final {:5.2}",
                            o.settle_s, o.furthest_m, o.final_m
                        ),
                        Err(_) => "fell".into(),
                    };
                    println!("RESULT {name:10} corrected {correct_motion:5} h {imu_height_m} l {pendulum_m}: {text}");
                }
            }
        }
    }
}

#[test]
fn drives_about_as_far_as_asked_and_stops() {
    for plant in &fitted_plants_for_driving() {
        for speed_mps in [-0.2, 0.2] {
            let mut controller = Controller::new(INITIAL_GAINS, -3.5);
            controller.free_trim_fraction = FREE_TRIM_FRACTION;
            let request = DriveRequest {
                from_s: 15.0,
                until_s: 18.0,
                speed_mps,
            };
            let o = simulate(controller, plant, -3.5, 30.0, None, Some(request));
            println!(
                "drive {speed_mps}: covered {:.2} m, speed {:.3}",
                o.driven_m, o.speed
            );
            // With the balance point half a degree wrong.
            for off in [-0.5, 0.5] {
                let mut c = Controller::new(INITIAL_GAINS, -3.5 + off);
                c.free_trim_fraction = FREE_TRIM_FRACTION;
                let request = DriveRequest {
                    from_s: 15.0,
                    until_s: 18.0,
                    speed_mps,
                };
                let w = simulate(c, plant, -3.5, 30.0, None, Some(request));
                println!(
                    "drive {speed_mps} trim off {off}: covered {:.2} m, speed {:.3}",
                    w.driven_m, w.speed
                );
            }
            // Three seconds at 0.2 m/s, plus easing in and any leftover drift.
            let covered = o.driven_m * speed_mps.signum();
            assert!(covered > 0.3 && covered < 1.1, "covered {covered}");
            assert!(o.speed.abs() < 0.1, "speed {}", o.speed);
        }
    }
}

fn fitted_plants_for_driving() -> Vec<Plant> {
    [0.08, 0.11, 0.15]
        .into_iter()
        .map(|pendulum_m| Plant {
            pendulum_m,
            motor_tau_s: 0.16,
            top_speed: 2.4,
            friction_duty: 0.045,
            ..PLANT
        })
        .collect()
}

/// Fast drives on plants with less top speed than measured with the wheels in
/// the air, as under load or on a flat battery.
#[test]
fn fast_drives_stay_upright_and_stop() {
    for speed_mps in [0.5, 1.0, 1.3, -1.3] {
        for top_speed in [1.8, 2.1, 2.4] {
            for plant in fitted_plants_for_driving() {
                let plant = Plant { top_speed, ..plant };
                let drive = |seconds| {
                    let request = DriveRequest {
                        from_s: 10.0,
                        until_s: 13.0,
                        speed_mps,
                    };
                    let controller = Controller::new(INITIAL_GAINS, -3.5);
                    simulate(controller, &plant, -3.5, seconds, None, Some(request))
                };
                let (end, later) = (drive(13.0), drive(20.0));
                let reached = end.speed / speed_mps;
                let stopping = (later.driven_m - end.driven_m).abs();
                println!(
                    "fast {speed_mps} top {top_speed} l {}: reached {reached:.2}, stopping {stopping:.2} m",
                    plant.pendulum_m
                );
                assert!(reached > 0.6, "reached {reached}");
                assert!(stopping < 2.0, "stopping {stopping}");
            }
        }
    }
}

//! Balance controller. Outputs a wheel speed.
//!
//! The motors are close to speed sources, but catching a fall takes wheel
//! acceleration. The integral of the tilt error is therefore a main term, not a
//! slow correction: tilt PD alone cannot hold even a constant lean.

#[derive(Clone, Copy, Debug)]
pub struct Gains {
    /// m/s per degree of tilt error.
    pub kp: f32,
    /// m/s per degree per second.
    pub kd: f32,
    /// m/s per degree-second of accumulated tilt error.
    pub ka: f32,
    /// Degrees of target lean per m/s of wheel speed.
    pub kv: f32,
    /// Degrees per second of trim change per m/s of wheel speed.
    pub ki: f32,
    /// Degrees of target lean per metre from the starting point.
    pub kx: f32,
}

/// From the search in `tests/simulation.rs`. Not tuned on the robot.
pub const INITIAL_GAINS: Gains = Gains {
    kp: 0.06,
    kd: 0.003,
    ka: 0.45,
    kv: 6.0,
    ki: 2.0,
    kx: 0.0,
};

pub const MAX_SPEED_MPS: f32 = 2.0;
pub const FREE_TRIM_FRACTION: f32 = 1.0;
/// Degrees of lean per metre back toward where it came to rest, when not holding
/// position. Counters creeping while the balance point is still being relearned.
const STAY_KX: f32 = 2.0;
const MAX_STAY_LEAN_DEG: f32 = 1.5;
const MAX_TRIM_DEG: f32 = 10.0;
/// Without position holding, the balance point is learned at the full rate only
/// for this long after engaging.
const SETTLE_IN_S: f32 = 4.0;
const MAX_LEAN_DEG: f32 = 6.0;
/// A tilt rate that means the robot is being pushed or is recovering from it.
/// Standing or drifting, it stays well below this.
const PUSH_RATE_DPS: f32 = 40.0;
/// How long after that the balance point is left alone.
const PUSH_PAUSE_S: f32 = 1.5;

/// Extra lean per metre that driving falls behind. The lean from `kv` alone is
/// too small at low speeds to overcome friction and slack in the gears.
pub const DRIVE_KI: f32 = 12.0;
const MAX_DRIVE_LEAN_DEG: f32 = 3.0;
/// After driving, the extra lean keeps working to stop until the wheels are this
/// slow, for at most `BRAKE_TIME_S`. Without it the robot coasts a long way.
const BRAKED_SPEED_MPS: f32 = 0.03;
const BRAKE_TIME_S: f32 = 2.0;
/// While driving or braking, the lean from `kv` treats the speed as at most this
/// far off. A bigger lean than the wheels can chase tips the robot over.
const MAX_DRIVE_ERROR_MPS: f32 = 0.4;
/// How fast that extra lean goes away after driving.
const DRIVE_LEAN_RELEASE_S: f32 = 0.2;

pub struct Controller {
    pub gains: Gains,
    /// Estimated balance point.
    pub trim_deg: f32,
    /// Return to where it was after being pushed. Learning the balance point
    /// from wheel speed adds up to remembering position, so without this the
    /// learning is slowed right down once settled.
    pub hold_position: bool,
    /// Fraction of `ki` used once settled, without position holding.
    pub free_trim_fraction: f32,
    /// Degrees of extra lean per metre that driving falls behind.
    pub drive_ki: f32,
    /// Set while turning, which unsettles the robot like driving does: it is
    /// held to `drive_mps` and braked afterwards in the same way.
    pub turning: bool,
    /// Wheel speed to settle at: zero to stand still.
    pub drive_mps: f32,
    /// Extra lean built up while driving and braking.
    drive_lean_deg: f32,
    /// Time left to brake after driving.
    brake_s: f32,
    was_maneuvering: bool,
    /// How far it has rolled since it was last disturbed.
    strayed_m: f32,
    /// Contribution of the integrated tilt error to the output.
    integral: f32,
    elapsed_s: f32,
    /// Time since the tilt rate was last high.
    calm_s: f32,
}

impl Controller {
    pub fn new(gains: Gains, trim_deg: f32) -> Self {
        Self {
            gains,
            trim_deg,
            hold_position: false,
            free_trim_fraction: FREE_TRIM_FRACTION,
            drive_ki: DRIVE_KI,
            turning: false,
            drive_mps: 0.0,
            drive_lean_deg: 0.0,
            brake_s: 0.0,
            was_maneuvering: false,
            strayed_m: 0.0,
            integral: 0.0,
            elapsed_s: 0.0,
            calm_s: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.turning = false;
        self.drive_mps = 0.0;
        self.drive_lean_deg = 0.0;
        self.brake_s = 0.0;
        self.was_maneuvering = false;
        self.strayed_m = 0.0;
        self.integral = 0.0;
        self.elapsed_s = 0.0;
        self.calm_s = 0.0;
    }

    /// Returns the wheel speed to drive at, in m/s.
    pub fn update(
        &mut self,
        angle_deg: f32,
        rate_dps: f32,
        wheel_speed_mps: f32,
        position_m: f32,
        dt: f32,
    ) -> f32 {
        let g = self.gains;
        self.elapsed_s += dt;
        let driving = self.turning || self.drive_mps != 0.0;
        if driving {
            self.brake_s = BRAKE_TIME_S;
        } else if wheel_speed_mps.abs() < BRAKED_SPEED_MPS {
            self.brake_s = 0.0;
        } else {
            self.brake_s = (self.brake_s - dt).max(0.0);
        }
        let braking = !driving && self.brake_s > 0.0;
        // Once a drive or turn has been braked, it counts as undisturbed at once.
        let just_braked = self.was_maneuvering && !driving && !braking;
        self.was_maneuvering = driving || braking;
        if just_braked {
            self.calm_s = PUSH_PAUSE_S;
        } else if driving || braking || rate_dps.abs() > PUSH_RATE_DPS {
            self.calm_s = 0.0;
        } else {
            self.calm_s += dt;
        }
        let learning = if driving || braking {
            0.0
        } else if self.hold_position || self.elapsed_s < SETTLE_IN_S {
            g.ki
        } else if self.calm_s >= PUSH_PAUSE_S {
            g.ki * self.free_trim_fraction
        } else {
            // Rolling while being pushed or driven says nothing about the
            // balance point, and learning from it makes the robot drift
            // afterwards.
            0.0
        };
        self.trim_deg =
            (self.trim_deg - learning * wheel_speed_mps * dt).clamp(-MAX_TRIM_DEG, MAX_TRIM_DEG);
        // Braking starts from scratch rather than unwinding lean that was still
        // pushing the way the robot is rolling.
        if braking && self.drive_lean_deg * wheel_speed_mps > 0.0 {
            self.drive_lean_deg = 0.0;
        }
        self.drive_lean_deg = if driving || braking {
            (self.drive_lean_deg + self.drive_ki * (self.drive_mps - wheel_speed_mps) * dt)
                .clamp(-MAX_DRIVE_LEAN_DEG, MAX_DRIVE_LEAN_DEG)
        } else {
            self.drive_lean_deg * DRIVE_LEAN_RELEASE_S / (DRIVE_LEAN_RELEASE_S + dt)
        };
        let mut speed_error = wheel_speed_mps - self.drive_mps;
        if driving || braking {
            speed_error = speed_error.clamp(-MAX_DRIVE_ERROR_MPS, MAX_DRIVE_ERROR_MPS);
        }
        let lean = (-g.kv * speed_error - g.kx * position_m).clamp(-MAX_LEAN_DEG, MAX_LEAN_DEG);
        let disturbed = driving || braking || self.calm_s < PUSH_PAUSE_S;
        self.strayed_m = if disturbed || self.hold_position {
            0.0
        } else {
            self.strayed_m + wheel_speed_mps * dt
        };
        let stay = (-STAY_KX * self.strayed_m).clamp(-MAX_STAY_LEAN_DEG, MAX_STAY_LEAN_DEG);
        let error = angle_deg - (self.trim_deg + lean + self.drive_lean_deg + stay);
        self.integral = (self.integral + g.ka * error * dt).clamp(-MAX_SPEED_MPS, MAX_SPEED_MPS);
        (g.kp * error + g.kd * rate_dps + self.integral).clamp(-MAX_SPEED_MPS, MAX_SPEED_MPS)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Disarmed,
    /// Waiting for the robot to be held upright.
    Waiting,
    Running,
}

/// Decides when the motors may run.
pub struct Supervisor {
    state: State,
    elapsed_s: f32,
    run_limit_s: Option<f32>,
}

pub const ARM_WINDOW_DEG: f32 = 4.0;
pub const ARM_HOLD_S: f32 = 0.5;
pub const TRIP_ANGLE_DEG: f32 = 35.0;
pub const MAX_RUN_S: f32 = 120.0;

impl Default for Supervisor {
    fn default() -> Self {
        Self {
            state: State::Disarmed,
            elapsed_s: 0.0,
            run_limit_s: Some(MAX_RUN_S),
        }
    }
}

impl Supervisor {
    pub fn state(&self) -> State {
        self.state
    }

    /// `None` lets a run go on until something else stops it.
    pub fn set_run_limit(&mut self, limit_s: Option<f32>) {
        self.run_limit_s = limit_s;
    }

    pub fn arm(&mut self) {
        self.enter(State::Waiting);
    }

    pub fn disarm(&mut self) {
        self.enter(State::Disarmed);
    }

    fn enter(&mut self, state: State) {
        self.state = state;
        self.elapsed_s = 0.0;
    }

    /// `error_deg` is the distance from the balance point.
    pub fn update(&mut self, error_deg: f32, dt: f32) -> State {
        match self.state {
            State::Disarmed => {}
            State::Waiting => {
                if error_deg.abs() <= ARM_WINDOW_DEG {
                    self.elapsed_s += dt;
                    if self.elapsed_s >= ARM_HOLD_S {
                        self.enter(State::Running);
                    }
                } else {
                    self.elapsed_s = 0.0;
                }
            }
            State::Running => {
                self.elapsed_s += dt;
                let expired = self
                    .run_limit_s
                    .is_some_and(|limit| self.elapsed_s >= limit);
                if error_deg.is_nan() || error_deg.abs() >= TRIP_ANGLE_DEG || expired {
                    self.disarm();
                }
            }
        }
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn remembers_where_it_stopped_until_pushed() {
        let mut c = Controller::new(INITIAL_GAINS, 0.0);
        for _ in 0..1000 {
            c.update(0.0, 0.0, 0.0, 0.0, 0.005);
        }
        for _ in 0..200 {
            c.update(0.0, 0.0, 0.1, 0.0, 0.005);
        }
        assert!((c.strayed_m - 0.1).abs() < 1e-3, "{}", c.strayed_m);
        c.update(0.0, 100.0, 0.5, 0.0, 0.005);
        assert_eq!(c.strayed_m, 0.0);
    }

    #[test]
    fn turning_holds_the_robot_in_place() {
        let mut c = Controller::new(INITIAL_GAINS, 0.0);
        c.turning = true;
        // Rolling forward during a turn: lean back against it.
        for _ in 0..100 {
            c.update(0.0, 0.0, 0.1, 0.0, 0.005);
        }
        assert!(c.drive_lean_deg < -0.5, "{}", c.drive_lean_deg);
        assert_eq!(c.trim_deg, 0.0);
    }

    #[test]
    fn driving_leans_further_while_stalled_and_lets_go_after() {
        let mut c = Controller::new(INITIAL_GAINS, 0.0);
        c.drive_mps = 0.15;
        // Stalled: upright and not moving although asked to.
        for _ in 0..200 {
            c.update(0.0, 0.0, 0.0, 0.0, 0.005);
        }
        assert!(c.drive_lean_deg > 1.6, "{}", c.drive_lean_deg);
        // Released while still rolling: it leans back against the motion.
        c.drive_mps = 0.0;
        for _ in 0..100 {
            c.update(0.0, 0.0, 0.15, 0.0, 0.005);
        }
        assert!(c.drive_lean_deg < -0.4, "{}", c.drive_lean_deg);
        // Stopped.
        for _ in 0..300 {
            c.update(0.0, 0.0, 0.0, 0.0, 0.005);
        }
        assert!(c.drive_lean_deg.abs() < 0.01, "{}", c.drive_lean_deg);
        assert_eq!(c.trim_deg, 0.0);
    }

    #[test]
    fn a_push_does_not_move_the_balance_point() {
        let mut c = Controller::new(INITIAL_GAINS, 3.0);
        for _ in 0..1000 {
            c.update(3.0, 0.0, 0.0, 0.0, 0.005);
        }
        // Shoved, then rolling for a second.
        c.update(3.0, 100.0, -0.5, 0.0, 0.005);
        for _ in 0..200 {
            c.update(3.0, 0.0, -0.5, 0.0, 0.005);
        }
        assert_eq!(c.trim_deg, 3.0);
        // Still rolling well after the push: that is learned from.
        for _ in 0..400 {
            c.update(3.0, 0.0, -0.5, 0.0, 0.005);
        }
        assert!(c.trim_deg > 3.2, "{}", c.trim_deg);
    }

    #[test]
    fn leaning_forward_drives_forward() {
        let mut c = Controller::new(INITIAL_GAINS, 0.0);
        assert!(c.update(5.0, 0.0, 0.0, 0.0, 0.005) > 0.0);
    }

    #[test]
    fn supervisor_arms_only_when_upright_and_trips() {
        let mut s = Supervisor::default();
        assert_eq!(s.update(0.0, 1.0), State::Disarmed);
        s.arm();
        assert_eq!(s.update(20.0, 1.0), State::Waiting);
        assert_eq!(s.update(1.0, 0.3), State::Waiting);
        assert_eq!(s.update(1.0, 0.3), State::Running);
        assert_eq!(s.update(f32::NAN, 0.005), State::Disarmed);
    }

    #[test]
    fn run_limit_is_optional() {
        for (limit, expected) in [(Some(1.0), State::Disarmed), (None, State::Running)] {
            let mut s = Supervisor::default();
            s.set_run_limit(limit);
            s.arm();
            s.update(0.0, 1.0);
            assert_eq!(s.update(0.0, 1000.0), expected);
        }
    }
}

//! Balance controller without wheel feedback.
//!
//! A DC motor command mostly sets wheel speed, but catching a fall takes wheel
//! acceleration. The integral of the tilt error is therefore a main term, not a
//! slow correction: tilt PD alone cannot hold even a constant lean.

#[derive(Clone, Copy, Debug)]
pub struct Gains {
    /// Command per degree of tilt error.
    pub kp: f32,
    /// Command per degree per second.
    pub kd: f32,
    /// Command per degree-second of accumulated tilt error.
    pub ka: f32,
    /// Degrees of target lean per unit of estimated speed.
    pub kv: f32,
    /// Degrees per second of trim change per unit of estimated speed.
    pub ki: f32,
}

/// Starting values from the simulation in `tests/simulation.rs`. Not tuned on
/// the robot.
pub const INITIAL_GAINS: Gains = Gains {
    kp: 0.06,
    kd: 0.003,
    ka: 0.45,
    kv: 10.0,
    ki: 1.0,
};

/// The motor speed lags the command by roughly this long.
const SPEED_TIME_CONSTANT_S: f32 = 0.1;
const MAX_TRIM_DEG: f32 = 10.0;
const MAX_LEAN_DEG: f32 = 6.0;

pub struct Controller {
    pub gains: Gains,
    /// Estimated balance point.
    pub trim_deg: f32,
    /// Low-passed command, standing in for wheel speed.
    pub speed_estimate: f32,
    /// Contribution of the integrated tilt error to the command.
    integral: f32,
}

impl Controller {
    pub fn new(gains: Gains, trim_deg: f32) -> Self {
        Self {
            gains,
            trim_deg,
            speed_estimate: 0.0,
            integral: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.speed_estimate = 0.0;
        self.integral = 0.0;
    }

    pub fn update(&mut self, angle_deg: f32, rate_dps: f32, dt: f32) -> f32 {
        self.trim_deg = (self.trim_deg - self.gains.ki * self.speed_estimate * dt)
            .clamp(-MAX_TRIM_DEG, MAX_TRIM_DEG);
        let lean = (-self.gains.kv * self.speed_estimate).clamp(-MAX_LEAN_DEG, MAX_LEAN_DEG);
        let error = angle_deg - (self.trim_deg + lean);
        self.integral = (self.integral + self.gains.ka * error * dt).clamp(-1.0, 1.0);
        let command =
            (self.gains.kp * error + self.gains.kd * rate_dps + self.integral).clamp(-1.0, 1.0);
        self.speed_estimate +=
            (command - self.speed_estimate) * (dt / (SPEED_TIME_CONSTANT_S + dt));
        command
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
}

pub const ARM_WINDOW_DEG: f32 = 4.0;
pub const ARM_HOLD_S: f32 = 0.5;
pub const TRIP_ANGLE_DEG: f32 = 35.0;
pub const MAX_RUN_S: f32 = 30.0;

impl Default for Supervisor {
    fn default() -> Self {
        Self {
            state: State::Disarmed,
            elapsed_s: 0.0,
        }
    }
}

impl Supervisor {
    pub fn state(&self) -> State {
        self.state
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
                if error_deg.is_nan()
                    || error_deg.abs() >= TRIP_ANGLE_DEG
                    || self.elapsed_s >= MAX_RUN_S
                {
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
    fn leaning_forward_drives_forward() {
        let mut c = Controller::new(INITIAL_GAINS, 0.0);
        assert!(c.update(5.0, 0.0, 0.005) > 0.0);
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
}

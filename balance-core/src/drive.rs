//! Remote driving requests: limited, eased in and short lived, so that a lost
//! connection leaves the robot balancing in place.

use crate::motor::{speed_duty, Compensation};

/// The wheels manage about 2.2 m/s unloaded, and balancing needs the rest. In
/// simulation 1.5 m/s fell on the weakest motors; 1.3 did not.
pub const MAX_DRIVE_MPS: f32 = 1.3;
/// Speed added to one wheel and taken from the other.
pub const MAX_TURN_MPS: f32 = 0.4;
/// A request lapses unless repeated within this.
pub const REQUEST_LIFETIME_S: f32 = 0.4;
const DRIVE_SLEW_MPS2: f32 = 1.5;
const TURN_SLEW_MPS2: f32 = 2.0;
/// Extra turn per second for each m/s the wheels fall short. Turning has to
/// overcome gear slack and tyre scrub, which the plain command does not.
pub const TURN_KI: f32 = 5.0;
const MAX_TURN_BOOST_MPS: f32 = 0.5;

pub struct Drive {
    /// See `TURN_KI`.
    pub turn_ki: f32,
    boost_mps: f32,
    wanted_speed: f32,
    wanted_turn: f32,
    remaining_s: f32,
    /// Forward speed to hold now.
    pub speed_mps: f32,
    /// Turning now. Positive turns right: the left wheel runs faster.
    pub turn_mps: f32,
}

impl Default for Drive {
    fn default() -> Self {
        Self {
            turn_ki: TURN_KI,
            boost_mps: 0.0,
            wanted_speed: 0.0,
            wanted_turn: 0.0,
            remaining_s: 0.0,
            speed_mps: 0.0,
            turn_mps: 0.0,
        }
    }
}

fn approach(value: f32, wanted: f32, step: f32) -> f32 {
    value + (wanted - value).clamp(-step, step)
}

impl Drive {
    pub fn request(&mut self, speed_mps: f32, turn_mps: f32) {
        self.wanted_speed = speed_mps.clamp(-MAX_DRIVE_MPS, MAX_DRIVE_MPS);
        self.wanted_turn = turn_mps.clamp(-MAX_TURN_MPS, MAX_TURN_MPS);
        self.remaining_s = REQUEST_LIFETIME_S;
    }

    /// Forgets everything at once.
    pub fn reset(&mut self) {
        *self = Self {
            turn_ki: self.turn_ki,
            ..Self::default()
        };
    }

    pub fn update(&mut self, dt: f32) {
        self.remaining_s = (self.remaining_s - dt).max(0.0);
        if self.remaining_s == 0.0 {
            self.wanted_speed = 0.0;
            self.wanted_turn = 0.0;
        }
        self.speed_mps = approach(self.speed_mps, self.wanted_speed, DRIVE_SLEW_MPS2 * dt);
        self.turn_mps = approach(self.turn_mps, self.wanted_turn, TURN_SLEW_MPS2 * dt);
    }

    /// The turn to hand to `wheel_duties`: the request, pushed harder while the
    /// wheels fall short of it.
    pub fn boosted_turn(&mut self, measured_turn_mps: f32, dt: f32) -> f32 {
        if self.turn_mps == 0.0 {
            self.boost_mps = 0.0;
        } else {
            self.boost_mps = (self.boost_mps
                + self.turn_ki * (self.turn_mps - measured_turn_mps) * dt)
                .clamp(-MAX_TURN_BOOST_MPS, MAX_TURN_BOOST_MPS);
        }
        self.turn_mps + self.boost_mps
    }

    pub fn is_active(&self) -> bool {
        self.speed_mps != 0.0 || self.turn_mps != 0.0
    }
}

/// Duty for the left and right motor. `target` and `measured` are the mean
/// wheel speed that balances; the turns are half the difference between the
/// wheels, left minus right. Balancing comes first: turning only gets the duty
/// that is left below `limit`.
pub fn wheel_duties(
    compensation: &Compensation,
    limit: f32,
    target_mps: f32,
    measured_mps: f32,
    turn_mps: f32,
    measured_turn_mps: f32,
) -> (f32, f32) {
    let wheel = |side: f32| {
        speed_duty(
            compensation,
            target_mps + side * turn_mps,
            measured_mps + side * measured_turn_mps,
        )
    };
    let (left, right) = (wheel(1.0), wheel(-1.0));
    let common = ((left + right) / 2.0).clamp(-limit, limit);
    let room = (limit - common.abs()).max(0.0);
    let difference = ((left - right) / 2.0).clamp(-room, room);
    (common + difference, common - difference)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::FREE_FRICTION;

    fn run(drive: &mut Drive, seconds: f32) {
        for _ in 0..(seconds / 0.005).round() as u32 {
            drive.update(0.005);
        }
    }

    #[test]
    fn eases_in_limits_and_lapses() {
        let mut d = Drive::default();
        d.request(5.0, -5.0);
        run(&mut d, 0.1);
        assert!((d.speed_mps - 0.15).abs() < 1e-3, "{}", d.speed_mps);
        for _ in 0..20 {
            d.request(5.0, -5.0);
            run(&mut d, 0.1);
        }
        assert_eq!(d.speed_mps, MAX_DRIVE_MPS);
        assert_eq!(d.turn_mps, -MAX_TURN_MPS);
        // No more requests.
        run(&mut d, 2.0);
        assert!(!d.is_active());
    }

    #[test]
    fn a_stuck_turn_is_pushed_harder_until_released() {
        let mut d = Drive::default();
        d.request(0.0, 0.1);
        let mut turn = 0.0;
        for _ in 0..60 {
            d.update(0.005);
            turn = d.boosted_turn(0.0, 0.005);
        }
        assert!(turn > 0.2, "{turn}");
        run(&mut d, 1.0);
        assert_eq!(d.boosted_turn(0.0, 0.005), 0.0);
    }

    #[test]
    fn turning_never_takes_duty_from_balancing() {
        let straight = wheel_duties(&FREE_FRICTION, 0.9, 0.5, 0.5, 0.0, 0.0);
        assert_eq!(straight.0, straight.1);
        let (left, right) = wheel_duties(&FREE_FRICTION, 0.9, 0.0, 0.0, 0.2, 0.0);
        assert!(left > 0.0 && right < 0.0);
        // Saturated: both wheels give everything to balancing.
        let (left, right) = wheel_duties(&FREE_FRICTION, 0.9, 3.0, 0.0, 0.2, 0.0);
        assert_eq!((left, right), (0.9, 0.9));
        // A wheel that lags is helped.
        let (left, right) = wheel_duties(&FREE_FRICTION, 0.9, 0.3, 0.3, 0.0, -0.1);
        assert!(left > right);
    }
}

//! Remote driving requests: limited, eased in and short lived, so that a lost
//! connection leaves the robot balancing in place.

use crate::motor::{speed_duty, Compensation};

pub const MAX_DRIVE_MPS: f32 = 0.4;
/// Speed added to one wheel and taken from the other.
pub const MAX_TURN_MPS: f32 = 0.2;
/// A request lapses unless repeated within this.
pub const REQUEST_LIFETIME_S: f32 = 0.4;
const DRIVE_SLEW_MPS2: f32 = 0.5;
const TURN_SLEW_MPS2: f32 = 1.0;

#[derive(Default)]
pub struct Drive {
    wanted_speed: f32,
    wanted_turn: f32,
    remaining_s: f32,
    /// Forward speed to hold now.
    pub speed_mps: f32,
    /// Turning now. Positive turns right: the left wheel runs faster.
    pub turn_mps: f32,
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
        *self = Self::default();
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
        assert!((d.speed_mps - 0.05).abs() < 1e-3, "{}", d.speed_mps);
        for _ in 0..20 {
            d.request(5.0, -5.0);
            run(&mut d, 0.1);
        }
        assert_eq!(d.speed_mps, MAX_DRIVE_MPS);
        assert_eq!(d.turn_mps, -MAX_TURN_MPS);
        // No more requests.
        run(&mut d, 1.5);
        assert!(!d.is_active());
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

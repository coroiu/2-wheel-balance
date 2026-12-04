//! From wheel speed command to motor duty.

/// Extrapolated from ramps up to 0.30 duty with the wheels in the air: about
/// 1200 counts per second at 0.30. Lower under load and on a flatter battery.
pub const TOP_SPEED_MPS: f32 = 2.2;

/// Measured with the wheels in the air.
pub const FREE_FRICTION: Compensation = Compensation {
    kinetic_duty: 0.025,
    smoothing: 0.02,
};

/// Extra drive per unit of speed error.
const SPEED_GAIN: f32 = 0.5;

/// Duty that should make the wheels run at `target` m/s.
pub fn speed_duty(compensation: &Compensation, target_mps: f32, measured_mps: f32) -> f32 {
    let drive = target_mps + SPEED_GAIN * (target_mps - measured_mps);
    compensation.duty(drive / TOP_SPEED_MPS)
}

#[derive(Clone, Copy, Debug)]
pub struct Compensation {
    /// Duty needed to keep the motor turning.
    pub kinetic_duty: f32,
    /// Commands smaller than this are ramped in linearly, so the output does
    /// not jump when the command changes sign.
    pub smoothing: f32,
}

impl Compensation {
    /// Maps a command in -1..=1 to a signed duty in -1..=1.
    pub fn duty(&self, command: f32) -> f32 {
        if !command.is_finite() || command == 0.0 {
            return 0.0;
        }
        let magnitude = command.abs().min(1.0);
        let ramp = if self.smoothing > 0.0 {
            (magnitude / self.smoothing).min(1.0)
        } else {
            1.0
        };
        let duty = self.kinetic_duty * ramp + (1.0 - self.kinetic_duty) * magnitude;
        duty.min(1.0).copysign(command)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const C: Compensation = Compensation {
        kinetic_duty: 0.2,
        smoothing: 0.05,
    };

    #[test]
    fn endpoints_and_symmetry() {
        assert_eq!(C.duty(0.0), 0.0);
        assert!((C.duty(1.0) - 1.0).abs() < 1e-6);
        assert!((C.duty(-0.5) + C.duty(0.5)).abs() < 1e-6);
        assert_eq!(C.duty(f32::NAN), 0.0);
    }

    #[test]
    fn continuous_through_zero() {
        assert!(C.duty(0.001) < 0.01);
        assert!(C.duty(0.05) > 0.2);
    }
}

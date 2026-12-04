//! Wheel travel and speed from the encoders.

/// Measured by turning each wheel ten times by hand: 4082 and 4088 counts.
pub const COUNTS_PER_REV: f32 = 408.5;
pub const WHEEL_DIAMETER_M: f32 = 0.0685;

const SPEED_TIME_CONSTANT_S: f32 = 0.03;

pub fn metres_per_count() -> f32 {
    std::f32::consts::PI * WHEEL_DIAMETER_M / COUNTS_PER_REV
}

#[derive(Default)]
pub struct Odometry {
    previous: Option<f32>,
    pub position_m: f32,
    pub speed_mps: f32,
}

impl Odometry {
    /// `counts` is the mean of both encoders, positive forward. The encoders
    /// measure the wheels relative to the body, so the tilt is added back.
    pub fn update(&mut self, counts: f32, tilt_deg: f32, dt: f32) {
        let travel = counts * metres_per_count() + tilt_deg.to_radians() * WHEEL_DIAMETER_M / 2.0;
        if let Some(previous) = self.previous {
            let delta = travel - previous;
            self.position_m += delta;
            if dt > 0.0 {
                let k = dt / (SPEED_TIME_CONSTANT_S + dt);
                self.speed_mps += (delta / dt - self.speed_mps) * k;
            }
        }
        self.previous = Some(travel);
    }

    /// Makes the current position the origin.
    pub fn reset_position(&mut self) {
        self.position_m = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_revolution_per_second() {
        let mut o = Odometry::default();
        for n in 0..=200 {
            o.update(n as f32 * COUNTS_PER_REV / 200.0, 0.0, 0.005);
        }
        let circumference = std::f32::consts::PI * WHEEL_DIAMETER_M;
        assert!((o.position_m - circumference).abs() < 1e-4);
        assert!((o.speed_mps - circumference).abs() < 1e-3);
    }

    #[test]
    fn tilting_on_still_wheels_is_not_travel() {
        let mut o = Odometry::default();
        o.update(0.0, 0.0, 0.005);
        // The body pitches 36 degrees; relative to it the wheels turn back.
        o.update(-COUNTS_PER_REV / 10.0, 36.0, 0.005);
        assert!(o.position_m.abs() < 1e-5);
    }
}

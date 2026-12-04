//! Single-axis tilt estimation.

/// Tilt from gravity alone. Only correct while the robot is not accelerating.
/// `ax` and `az` are in any common unit.
pub fn accel_angle_deg(ax: f32, az: f32) -> f32 {
    (-ax).atan2(az).to_degrees()
}

/// Gyro bias measurement. Restarts itself if the robot moves.
pub struct BiasCalibrator {
    samples: u32,
    max_spread: f32,
    count: u32,
    sum: f32,
    min: f32,
    max: f32,
}

impl BiasCalibrator {
    pub fn new(samples: u32, max_spread: f32) -> Self {
        Self {
            samples,
            max_spread,
            count: 0,
            sum: 0.0,
            min: f32::MAX,
            max: f32::MIN,
        }
    }

    /// Returns the bias once enough still samples have been seen.
    pub fn add(&mut self, rate: f32) -> Option<f32> {
        self.min = self.min.min(rate);
        self.max = self.max.max(rate);
        if self.max - self.min > self.max_spread {
            *self = Self::new(self.samples, self.max_spread);
            return None;
        }
        self.sum += rate;
        self.count += 1;
        (self.count >= self.samples).then(|| self.sum / self.count as f32)
    }
}

/// Three-axis bias, accepted only when two consecutive still windows agree.
/// A single quiet window has been seen to give a bias several degrees per
/// second off on this robot.
pub struct GyroCalibrator {
    axes: [BiasCalibrator; 3],
    window: [Option<f32>; 3],
    previous: Option<[f32; 3]>,
    tolerance: f32,
}

impl GyroCalibrator {
    pub fn new(samples: u32, max_spread: f32, tolerance: f32) -> Self {
        Self {
            axes: std::array::from_fn(|_| BiasCalibrator::new(samples, max_spread)),
            window: [None; 3],
            previous: None,
            tolerance,
        }
    }

    pub fn add(&mut self, rates: [f32; 3]) -> Option<[f32; 3]> {
        let mut restarted = false;
        for (n, rate) in rates.into_iter().enumerate() {
            let before = self.axes[n].count;
            let result = self.axes[n].add(rate);
            restarted |= result.is_none() && self.axes[n].count <= before;
            self.window[n] = result;
        }
        if restarted {
            self.restart_window();
            self.previous = None;
            return None;
        }
        let [Some(x), Some(y), Some(z)] = self.window else {
            return None;
        };
        let current = [x, y, z];
        let agrees = self
            .previous
            .is_some_and(|p| (0..3).all(|n| (p[n] - current[n]).abs() <= self.tolerance));
        self.restart_window();
        self.previous = Some(current);
        agrees.then_some(current)
    }

    fn restart_window(&mut self) {
        for axis in &mut self.axes {
            *axis = BiasCalibrator::new(axis.samples, axis.max_spread);
        }
        self.window = [None; 3];
    }
}

/// Chosen from a recording of the robot being shaken by hand.
pub const FILTER_TIME_CONSTANT_S: f32 = 1.5;

pub struct ComplementaryFilter {
    time_constant_s: f32,
    angle: Option<f32>,
}

impl ComplementaryFilter {
    pub fn new(time_constant_s: f32) -> Self {
        Self {
            time_constant_s,
            angle: None,
        }
    }

    pub fn update(&mut self, rate_dps: f32, accel_angle_deg: f32, dt: f32) -> f32 {
        let angle = match self.angle {
            None => accel_angle_deg,
            Some(previous) => {
                let k = self.time_constant_s / (self.time_constant_s + dt);
                k * (previous + rate_dps * dt) + (1.0 - k) * accel_angle_deg
            }
        };
        self.angle = Some(angle);
        angle
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn leaning_forward_is_positive() {
        let theta = 10f32.to_radians();
        assert!((accel_angle_deg(-theta.sin(), theta.cos()) - 10.0).abs() < 1e-3);
    }

    #[test]
    fn calibrator_restarts_on_motion() {
        let mut c = BiasCalibrator::new(3, 1.0);
        assert_eq!(c.add(0.5), None);
        assert_eq!(c.add(20.0), None);
        assert_eq!(c.add(0.5), None);
        assert_eq!(c.add(0.5), None);
        assert_eq!(c.add(0.5), Some(0.5));
    }

    #[test]
    fn needs_two_agreeing_windows() {
        let mut c = GyroCalibrator::new(2, 1.0, 0.3);
        let mut feed = |v: f32| c.add([v, 0.0, 0.0]);
        assert_eq!(feed(5.0), None);
        assert_eq!(feed(5.0), None);
        assert_eq!(feed(5.0), None);
        // Step to another level: restarts, so the first window is forgotten.
        assert_eq!(feed(2.0), None);
        assert_eq!(feed(2.0), None);
        assert_eq!(feed(2.0), None);
        assert_eq!(feed(2.0), None);
        assert_eq!(feed(2.0), Some([2.0, 0.0, 0.0]));
    }

    #[test]
    fn filter_follows_gyro_quickly_and_accel_slowly() {
        let mut f = ComplementaryFilter::new(0.5);
        f.update(0.0, 0.0, 0.005);
        // A short accelerometer disturbance barely moves the estimate.
        let mut angle = 0.0;
        for _ in 0..20 {
            angle = f.update(0.0, 20.0, 0.005);
        }
        assert!(angle < 4.0, "{angle}");
        // A real rotation is tracked immediately.
        let mut f = ComplementaryFilter::new(0.5);
        f.update(0.0, 0.0, 0.005);
        for n in 1..=20 {
            angle = f.update(100.0, 100.0 * 0.005 * n as f32, 0.005);
        }
        assert!((angle - 10.0).abs() < 0.01, "{angle}");
    }
}

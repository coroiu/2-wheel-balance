//! Motor friction measurement: ramp the duty up, then down, and note where the
//! wheel starts and stops turning.

/// Encoder edges per step that count as motion. Above the level of stray
/// triggers.
const MOTION_EDGES: u32 = 4;
/// Consecutive steps needed to accept a change.
const CONFIRM_STEPS: u32 = 2;

#[derive(Default, Debug, Clone, Copy)]
pub struct Result {
    pub breakaway: Option<f32>,
    pub stop: Option<f32>,
}

pub struct Ramp {
    max_duty: f32,
    increment: f32,
    duty: f32,
    rising: bool,
    streak: u32,
    pub result: Result,
}

impl Ramp {
    pub fn new(max_duty: f32, increment: f32) -> Self {
        Self {
            max_duty,
            increment,
            duty: 0.0,
            rising: true,
            streak: 0,
            result: Result::default(),
        }
    }

    pub fn duty(&self) -> f32 {
        self.duty
    }

    /// Takes the edges seen during the step at the current duty. Returns the
    /// next duty, or `None` when finished.
    pub fn advance(&mut self, edges: u32) -> Option<f32> {
        let moving = edges >= MOTION_EDGES;
        if self.rising {
            self.streak = if moving { self.streak + 1 } else { 0 };
            if self.streak == CONFIRM_STEPS && self.result.breakaway.is_none() {
                self.result.breakaway =
                    Some(self.duty - self.increment * (CONFIRM_STEPS - 1) as f32);
            }
            if self.duty + self.increment > self.max_duty + 1e-6 {
                self.rising = false;
                self.streak = 0;
            }
        } else {
            self.streak = if moving { 0 } else { self.streak + 1 };
            // A motor that never started cannot have a stopping point.
            let started = self.result.breakaway.is_some();
            if started && self.streak == CONFIRM_STEPS && self.result.stop.is_none() {
                self.result.stop = Some(self.duty + self.increment * (CONFIRM_STEPS - 1) as f32);
            }
        }
        if self.rising {
            self.duty += self.increment;
        } else {
            self.duty -= self.increment;
        }
        (self.duty > 1e-6).then_some(self.duty)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_that_never_moves_has_no_thresholds() {
        let mut ramp = Ramp::new(0.3, 0.01);
        while ramp.advance(0).is_some() {}
        assert_eq!(ramp.result.breakaway, None);
        assert_eq!(ramp.result.stop, None);
    }

    #[test]
    fn finds_hysteresis() {
        let mut ramp = Ramp::new(0.5, 0.01);
        let mut turning = false;
        let mut duty = ramp.duty();
        loop {
            // Breaks away at 0.30 and keeps turning down to 0.12.
            turning = duty > 0.295 || (turning && duty > 0.115);
            match ramp.advance(if turning { 20 } else { 1 }) {
                Some(next) => duty = next,
                None => break,
            }
        }
        assert!(
            (ramp.result.breakaway.unwrap() - 0.30).abs() < 0.005,
            "{:?}",
            ramp.result
        );
        assert!(
            (ramp.result.stop.unwrap() - 0.11).abs() < 0.005,
            "{:?}",
            ramp.result
        );
    }
}

//! TB6612FNG motor driver. All six inputs are PWM channels, so both ways of
//! switching the bridge can be compared.

use esp_idf_svc::hal::ledc::LedcDriver;
use esp_idf_svc::sys::{self, EspError};

/// What the bridge does while the PWM is off.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Decay {
    /// PWM on the PWM pin: motor shorted.
    Brake,
    /// PWM on the IN pins: motor floating.
    Coast,
}

pub struct Motor {
    pub in1: LedcDriver<'static>,
    pub in2: LedcDriver<'static>,
    pub pwm: LedcDriver<'static>,
}

impl Motor {
    /// `duty` is -1..=1.
    fn set(&mut self, duty: f32, decay: Decay) -> Result<(), EspError> {
        let max = self.pwm.get_max_duty();
        let magnitude = (duty.abs().min(1.0) * max as f32) as u32;
        let (in1, in2, pwm) = if magnitude == 0 {
            (0, 0, 0)
        } else {
            let (level, enable) = match decay {
                Decay::Brake => (max, magnitude),
                Decay::Coast => (magnitude, max),
            };
            if duty > 0.0 {
                (level, 0, enable)
            } else {
                (0, level, enable)
            }
        };
        self.in1.set_duty(in1)?;
        self.in2.set_duty(in2)?;
        self.pwm.set_duty(pwm)
    }
}

/// Maps "positive is forward" to each motor's direction. Left and right are as
/// seen facing forward. The right sign is checked on the robot; the left one is
/// derived from the old firmware and not yet checked.
pub const LEFT_SIGN: f32 = -1.0;
pub const RIGHT_SIGN: f32 = 1.0;

pub struct Motors {
    pub left: Motor,
    pub right: Motor,
    pub decay: Decay,
}

impl Motors {
    pub fn set(&mut self, left: f32, right: f32) -> Result<(), EspError> {
        let left = self.left.set(left * LEFT_SIGN, self.decay);
        let right = self.right.set(right * RIGHT_SIGN, self.decay);
        left.and(right)
    }

    pub fn stop(&mut self) -> Result<(), EspError> {
        self.set(0.0, 0.0)
    }

    /// All channels share LEDC low speed timer 0.
    pub fn set_frequency(&mut self, hz: u32) -> Result<(), EspError> {
        EspError::convert(unsafe {
            sys::ledc_set_freq(
                sys::ledc_mode_t_LEDC_LOW_SPEED_MODE,
                sys::ledc_timer_t_LEDC_TIMER_0,
                hz,
            )
        })
    }
}

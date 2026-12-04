//! Wiring of the robot (Adafruit Feather ESP32 V2).

use esp_idf_svc::hal::gpio::{AnyOutputPin, Input, Output, PinDriver, Pull};
use esp_idf_svc::hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_svc::hal::ledc::{config::TimerConfig, LedcDriver, LedcTimerDriver, Resolution};
use esp_idf_svc::hal::modem::Modem;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::units::FromValueType;

use crate::led::{Status, StatusLed};
use crate::motors::{Decay, Motor, Motors};

pub const DEFAULT_PWM_HZ: u32 = 20_000;

pub struct Board {
    pub led: StatusLed,
    /// The user button, low while pressed.
    pub button: PinDriver<'static, Input>,
    /// Taken by `net::start`.
    pub modem: Option<Modem<'static>>,
    pub i2c: I2cDriver<'static>,
    /// Stopped until a program sets them.
    pub motors: Motors,
    _i2c_power: PinDriver<'static, Output>,
}

impl Board {
    pub fn take() -> anyhow::Result<Self> {
        // A software restart or panic leaves the PWM hardware running: it can
        // keep driving the motors, and reconfiguring it mid-update hangs until
        // power is cycled. Reset it before anything else.
        unsafe {
            esp_idf_svc::sys::periph_module_enable(
                esp_idf_svc::sys::periph_module_t_PERIPH_LEDC_MODULE,
            );
            esp_idf_svc::sys::periph_module_reset(
                esp_idf_svc::sys::periph_module_t_PERIPH_LEDC_MODULE,
            );
        }
        settle_pwm();
        let p = Peripherals::take()?;
        let pins = p.pins;

        let config = TimerConfig::new()
            .frequency(DEFAULT_PWM_HZ.Hz())
            .resolution(Resolution::Bits11);
        let timer = std::sync::Arc::new(LedcTimerDriver::new(p.ledc.timer0, &config)?);
        settle_pwm();
        macro_rules! channel {
            ($channel:ident, $pin:ident) => {{
                // Starts at zero duty. Do not update it again straight away:
                // two updates within one PWM period can leave the ESP32 waiting
                // forever for the first to take effect.
                let driver = LedcDriver::new(p.ledc.$channel, timer.clone(), pins.$pin)?;
                settle_pwm();
                driver
            }};
        }
        let motors = Motors {
            right: Motor {
                in1: channel!(channel0, gpio12),
                in2: channel!(channel1, gpio27),
                pwm: channel!(channel2, gpio33),
            },
            left: Motor {
                in1: channel!(channel3, gpio32),
                in2: channel!(channel4, gpio15),
                pwm: channel!(channel5, gpio13),
            },
            decay: Decay::Brake,
        };

        // NEOPIXEL_I2C_POWER must be high on the Feather ESP32 V2.
        let mut i2c_power = PinDriver::output(AnyOutputPin::from(pins.gpio2))?;
        i2c_power.set_high()?;
        std::thread::sleep(std::time::Duration::from_millis(50));

        let config = I2cConfig::new().baudrate(400.kHz().into());
        let i2c = I2cDriver::new(p.i2c0, pins.gpio22, pins.gpio20, &config)?;

        let mut led = StatusLed::new(pins.gpio0)?;
        led.show(Status::Idle)?;
        // GPIO38 has an external pull-up on the board and no internal ones.
        let button = PinDriver::input(pins.gpio38, Pull::Floating)?;

        Ok(Self {
            led,
            button,
            modem: Some(p.modem),
            i2c,
            motors,
            _i2c_power: i2c_power,
        })
    }
}

/// Lets the PWM hardware run for many periods after a change.
fn settle_pwm() {
    std::thread::sleep(std::time::Duration::from_millis(3));
}

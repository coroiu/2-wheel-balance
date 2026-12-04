//! The Feather's NeoPixel (GPIO0), showing what the robot is about to do.

use esp_idf_svc::hal::gpio::OutputPin;
use esp_idf_svc::hal::rmt::config::{TransmitConfig, TxChannelConfig};
use esp_idf_svc::hal::rmt::encoder::{BytesEncoder, BytesEncoderConfig};
use esp_idf_svc::hal::rmt::{PinState, Pulse, PulseTicks, Symbol, TxChannelDriver};
use esp_idf_svc::hal::units::FromValueType;
use esp_idf_svc::sys::EspError;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Off: the motors will not start.
    Idle,
    /// Blue: measuring the gyro, do not touch.
    Calibrating,
    /// Yellow: armed. Standing the robot upright starts the motors.
    Armed,
    /// Green: the motors are live.
    Running,
    /// Purple: receiving new firmware.
    Updating,
    /// Red: the IMU is not answering.
    Fault,
}

impl Status {
    fn rgb(self) -> [u8; 3] {
        match self {
            Status::Idle => [0, 0, 0],
            Status::Calibrating => [0, 0, 40],
            Status::Armed => [40, 24, 0],
            Status::Running => [0, 40, 0],
            Status::Updating => [24, 0, 40],
            Status::Fault => [40, 0, 0],
        }
    }
}

pub struct StatusLed {
    channel: TxChannelDriver<'static>,
    encoder: BytesEncoder,
    shown: Option<Status>,
}

impl StatusLed {
    pub fn new(pin: impl OutputPin + 'static) -> Result<Self, EspError> {
        let channel = TxChannelDriver::new(
            pin,
            &TxChannelConfig {
                resolution: 10.MHz().into(),
                ..Default::default()
            },
        )?;
        // WS2812 bit timing in 100 ns ticks.
        let bit = |high: u16, low: u16| -> Result<Symbol, EspError> {
            Ok(Symbol::new(
                Pulse::new(PinState::High, PulseTicks::new(high)?),
                Pulse::new(PinState::Low, PulseTicks::new(low)?),
            ))
        };
        let encoder = BytesEncoder::with_config(&BytesEncoderConfig {
            bit0: bit(4, 8)?,
            bit1: bit(8, 4)?,
            msb_first: true,
            ..Default::default()
        })?;
        Ok(Self {
            channel,
            encoder,
            shown: None,
        })
    }

    /// Only transmits on a change, which takes some tens of microseconds.
    pub fn show(&mut self, status: Status) -> Result<(), EspError> {
        if self.shown != Some(status) {
            let [r, g, b] = status.rgb();
            self.channel.send_and_wait(
                &mut self.encoder,
                &[g, r, b],
                &TransmitConfig::default(),
            )?;
            self.shown = Some(status);
        }
        Ok(())
    }
}

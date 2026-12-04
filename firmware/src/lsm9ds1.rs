//! Minimal LSM9DS1 accelerometer + gyroscope driver.

use balance_core::tilt::GyroCalibrator;
use esp_idf_svc::hal::delay::{FreeRtos, TickType};
use esp_idf_svc::hal::i2c::I2cDriver;
use esp_idf_svc::sys::EspError;

pub const AG_ADDR: u8 = 0x6B;
pub const MAG_ADDR: u8 = 0x1E;
pub const WHO_AM_I: u8 = 0x0F;
pub const AG_ID: u8 = 0x68;
pub const MAG_ID: u8 = 0x3D;

const CTRL_REG1_G: u8 = 0x10;
const OUT_X_G: u8 = 0x18;
const CTRL_REG6_XL: u8 = 0x20;
const CTRL_REG8: u8 = 0x22;
const OUT_X_XL: u8 = 0x28;

/// 500 dps full scale.
const GYRO_DPS_PER_LSB: f32 = 0.0175;
/// 2 g full scale.
const ACCEL_G_PER_LSB: f32 = 0.000_061;

pub fn read_registers(
    i2c: &mut I2cDriver,
    addr: u8,
    reg: u8,
    buf: &mut [u8],
) -> Result<(), EspError> {
    i2c.write_read(addr, &[reg], buf, TickType::new_millis(20).ticks())
}

fn write_register(i2c: &mut I2cDriver, reg: u8, value: u8) -> Result<(), EspError> {
    i2c.write(AG_ADDR, &[reg, value], TickType::new_millis(20).ticks())
}

fn read_vector(i2c: &mut I2cDriver, reg: u8, scale: f32) -> Result<[f32; 3], EspError> {
    let mut b = [0u8; 6];
    read_registers(i2c, AG_ADDR, reg, &mut b)?;
    Ok(std::array::from_fn(|n| {
        f32::from(i16::from_le_bytes([b[2 * n], b[2 * n + 1]])) * scale
    }))
}

pub fn init(i2c: &mut I2cDriver) -> anyhow::Result<()> {
    let mut id = [0u8];
    read_registers(i2c, AG_ADDR, WHO_AM_I, &mut id)?;
    anyhow::ensure!(id[0] == AG_ID, "unexpected WHO_AM_I 0x{:02x}", id[0]);

    write_register(i2c, CTRL_REG8, 0x05)?; // software reset
    FreeRtos::delay_ms(20);
    write_register(i2c, CTRL_REG8, 0x44)?; // block data update, auto-increment
    write_register(i2c, CTRL_REG1_G, 0xA8)?; // 476 Hz, 500 dps
    write_register(i2c, CTRL_REG6_XL, 0xA0)?; // 476 Hz, 2 g
    FreeRtos::delay_ms(100);
    Ok(())
}

/// Measures the gyro bias, waiting as long as it takes for the robot to be still.
pub fn calibrate_gyro(i2c: &mut I2cDriver) -> Result<[f32; 3], EspError> {
    println!("# measuring gyro bias, keep the robot still");
    FreeRtos::delay_ms(1000); // the gyro settles for a while after init
    let mut calibrator = GyroCalibrator::new(200, 3.0, 0.3);
    let mut samples = 0u32;
    loop {
        if let Some(bias) = calibrator.add(read_gyro(i2c)?) {
            println!(
                "# gyro bias dps: {:.3} {:.3} {:.3}",
                bias[0], bias[1], bias[2]
            );
            return Ok(bias);
        }
        samples += 1;
        if samples % 1000 == 0 {
            println!("# still waiting for a stable gyro");
        }
        FreeRtos::delay_ms(5);
    }
}

/// Angular rate in degrees per second, sensor axes.
pub fn read_gyro(i2c: &mut I2cDriver) -> Result<[f32; 3], EspError> {
    read_vector(i2c, OUT_X_G, GYRO_DPS_PER_LSB)
}

/// Tilt rate in dps, positive leaning forward, from a bias-corrected reading.
///
/// Measured on the robot: gyro Y has the opposite sign to the angle that
/// `accel_angle_deg` gets from the accelerometer.
pub fn tilt_rate(gyro: [f32; 3], bias: [f32; 3]) -> f32 {
    -(gyro[1] - bias[1])
}

/// Acceleration in g, sensor axes.
pub fn read_accel(i2c: &mut I2cDriver) -> Result<[f32; 3], EspError> {
    read_vector(i2c, OUT_X_XL, ACCEL_G_PER_LSB)
}

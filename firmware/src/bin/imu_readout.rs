//! Prints raw IMU data and tilt estimates at 20 Hz, sampling at 200 Hz.
//!
//! The axle runs along the sensor's Y axis, so tilt is a rotation about Y.
//! The gx..gz columns are sensor axes; the angles use `lsm9ds1::tilt_rate`.

use std::time::{Duration, Instant};

use balance_core::tilt::{accel_angle_deg, ComplementaryFilter, FILTER_TIME_CONSTANT_S};
use balance_firmware::{board::Board, console, lsm9ds1};

const PERIOD: Duration = Duration::from_millis(5);

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    let mut board = Board::take()?;
    lsm9ds1::init(&mut board.i2c)?;

    let bias = lsm9ds1::calibrate_gyro(&mut board.i2c)?;
    println!("t,ax,ay,az,gx,gy,gz,acc_deg,gyro_deg,filt_deg,max_dt_ms");
    let telemetry = console::telemetry()?;
    console::prioritize_current_task();
    let mut filter = ComplementaryFilter::new(FILTER_TIME_CONSTANT_S);

    let start = Instant::now();
    let mut last = start;
    let mut next = start;
    let mut gyro_only: Option<f32> = None;
    let mut max_dt = 0.0f32;
    let mut count = 0u32;

    loop {
        let a = lsm9ds1::read_accel(&mut board.i2c)?;
        let mut g = lsm9ds1::read_gyro(&mut board.i2c)?;
        for n in 0..3 {
            g[n] -= bias[n];
        }
        let now = Instant::now();
        let dt = (now - last).as_secs_f32();
        last = now;

        let rate = lsm9ds1::tilt_rate(g, [0.0; 3]); // bias already removed
        let acc_deg = accel_angle_deg(a[0], a[2]);
        let filt_deg = filter.update(rate, acc_deg, dt);
        let gyro_deg = match gyro_only {
            None => acc_deg,
            Some(angle) => {
                max_dt = max_dt.max(dt);
                angle + rate * dt
            }
        };
        gyro_only = Some(gyro_deg);

        count += 1;
        if count % 10 == 0 {
            let _ = telemetry.try_send(format!(
                "{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}",
                start.elapsed().as_secs_f32(),
                a[0],
                a[1],
                a[2],
                g[0],
                g[1],
                g[2],
                acc_deg,
                gyro_deg,
                filt_deg,
                max_dt * 1000.0
            ));
            max_dt = 0.0;
        }

        next += PERIOD;
        match next.checked_duration_since(Instant::now()) {
            Some(wait) => std::thread::sleep(wait),
            None => next = Instant::now(),
        }
    }
}

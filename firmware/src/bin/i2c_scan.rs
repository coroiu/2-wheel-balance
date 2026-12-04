use balance_firmware::{board::Board, lsm9ds1};
use esp_idf_svc::hal::delay::{FreeRtos, TickType};

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    let mut board = Board::take()?;

    loop {
        println!("--- I2C scan");
        for addr in 0x08u8..0x78 {
            if board
                .i2c
                .write(addr, &[], TickType::new_millis(10).ticks())
                .is_ok()
            {
                println!("device at 0x{addr:02x}");
            }
        }
        for (name, addr, expected) in [
            ("accel/gyro", lsm9ds1::AG_ADDR, lsm9ds1::AG_ID),
            ("magnetometer", lsm9ds1::MAG_ADDR, lsm9ds1::MAG_ID),
        ] {
            let mut id = [0u8];
            match lsm9ds1::read_registers(&mut board.i2c, addr, lsm9ds1::WHO_AM_I, &mut id) {
                Ok(()) => println!(
                    "{name} WHO_AM_I 0x{:02x} (expected 0x{expected:02x})",
                    id[0]
                ),
                Err(e) => println!("{name} WHO_AM_I failed: {e}"),
            }
        }
        FreeRtos::delay_ms(3000);
    }
}

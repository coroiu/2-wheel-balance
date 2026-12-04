//! Wheel encoders on GPIO interrupts. They are poor, so use the counts to
//! detect motion rather than to measure it.

use std::ffi::c_void;
use std::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering::Relaxed};

use balance_core::encoder::{encode, step};
use esp_idf_svc::sys::{self, EspError};

pub struct Encoder {
    pin_a: i32,
    pin_b: i32,
    state: AtomicU8,
    position: AtomicI32,
    edges: AtomicU32,
    invalid: AtomicU32,
}

#[derive(Clone, Copy, Default)]
pub struct Counts {
    pub position: i32,
    pub edges: u32,
    pub invalid: u32,
}

impl Encoder {
    const fn new(pin_a: i32, pin_b: i32) -> Self {
        Self {
            pin_a,
            pin_b,
            state: AtomicU8::new(0),
            position: AtomicI32::new(0),
            edges: AtomicU32::new(0),
            invalid: AtomicU32::new(0),
        }
    }

    fn read_state(&self) -> u8 {
        unsafe {
            encode(
                sys::gpio_get_level(self.pin_a) != 0,
                sys::gpio_get_level(self.pin_b) != 0,
            )
        }
    }

    pub fn counts(&self) -> Counts {
        Counts {
            position: self.position.load(Relaxed),
            edges: self.edges.load(Relaxed),
            invalid: self.invalid.load(Relaxed),
        }
    }
}

/// Counts up when driving forward.
pub static LEFT: Encoder = Encoder::new(37, 8);
/// Counts down when driving forward.
pub static RIGHT: Encoder = Encoder::new(7, 21);

unsafe extern "C" fn on_edge(argument: *mut c_void) {
    let encoder = &*(argument as *const Encoder);
    let next = encoder.read_state();
    match step(encoder.state.swap(next, Relaxed), next) {
        Some(0) => {}
        Some(change) => {
            encoder.position.fetch_add(i32::from(change), Relaxed);
            encoder.edges.fetch_add(1, Relaxed);
        }
        None => {
            encoder.invalid.fetch_add(1, Relaxed);
        }
    }
}

pub fn start() -> Result<(), EspError> {
    unsafe {
        EspError::convert(sys::gpio_install_isr_service(0))?;
        for encoder in [&LEFT, &RIGHT] {
            for pin in [encoder.pin_a, encoder.pin_b] {
                EspError::convert(sys::gpio_reset_pin(pin))?;
                EspError::convert(sys::gpio_set_direction(
                    pin,
                    sys::gpio_mode_t_GPIO_MODE_INPUT,
                ))?;
                // gpio_reset_pin enables a pull-up where the pin has one.
                if pin < 34 {
                    EspError::convert(sys::gpio_set_pull_mode(
                        pin,
                        sys::gpio_pull_mode_t_GPIO_FLOATING,
                    ))?;
                }
            }
            encoder.state.store(encoder.read_state(), Relaxed);
            for pin in [encoder.pin_a, encoder.pin_b] {
                EspError::convert(sys::gpio_set_intr_type(
                    pin,
                    sys::gpio_int_type_t_GPIO_INTR_ANYEDGE,
                ))?;
                let argument = encoder as *const Encoder as *mut c_void;
                EspError::convert(sys::gpio_isr_handler_add(pin, Some(on_edge), argument))?;
                EspError::convert(sys::gpio_intr_enable(pin))?;
            }
        }
    }
    Ok(())
}

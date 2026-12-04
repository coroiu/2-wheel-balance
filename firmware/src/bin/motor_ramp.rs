//! Motor friction measurement over serial.
//!
//! Commands: `ramp left|right fwd|rev`, `freq <hz>`, `decay brake|coast`,
//! `max <duty>`, `watch`, `stop`. Lift the wheels off the ground first.

use std::sync::mpsc::Receiver;
use std::time::Duration;

use balance_core::ramp::Ramp;
use balance_firmware::board::Board;
use balance_firmware::console;
use balance_firmware::encoders::{self, Encoder};
use balance_firmware::motors::{Decay, Motors};

const STEP: Duration = Duration::from_millis(150);
const INCREMENT: f32 = 0.01;

fn run(
    motors: &mut Motors,
    commands: &Receiver<String>,
    left: bool,
    sign: f32,
    max: f32,
) -> anyhow::Result<()> {
    let encoder: &Encoder = if left {
        &encoders::LEFT
    } else {
        &encoders::RIGHT
    };
    let mut ramp = Ramp::new(max, INCREMENT);
    let mut duty = ramp.duty();
    println!("duty,edges,invalid,position");
    loop {
        let signed = duty * sign;
        if left {
            motors.set(signed, 0.0)?;
        } else {
            motors.set(0.0, signed)?;
        }
        let before = encoder.counts();
        // Any input aborts.
        if commands.recv_timeout(STEP).is_ok() {
            println!("# aborted");
            return Ok(());
        }
        let after = encoder.counts();
        let edges = after.edges - before.edges;
        println!(
            "{signed:.2},{edges},{},{}",
            after.invalid - before.invalid,
            after.position - before.position
        );
        match ramp.advance(edges) {
            Some(next) => duty = next,
            None => break,
        }
    }
    println!(
        "# breakaway {:?} stop {:?}",
        ramp.result.breakaway, ramp.result.stop
    );
    Ok(())
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    let mut board = Board::take()?;
    encoders::start()?;
    let (_, commands) = console::commands()?;
    let mut max = 0.6f32;
    println!("# motor ramp ready: ramp left|right fwd|rev, freq <hz>, decay brake|coast, max <duty>, stop");

    loop {
        let line = commands.recv()?;
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["ramp", side @ ("left" | "right"), direction @ ("fwd" | "rev")] => {
                let sign = if *direction == "fwd" { 1.0 } else { -1.0 };
                let result = run(&mut board.motors, &commands, *side == "left", sign, max);
                board.motors.stop()?;
                result?;
            }
            ["freq", hz] => match hz.parse::<u32>() {
                Ok(hz @ 100..=39_000) => {
                    board.motors.set_frequency(hz)?;
                    println!("# pwm {hz} Hz");
                }
                _ => println!("# frequency must be 100..39000"),
            },
            ["decay", mode @ ("brake" | "coast")] => {
                board.motors.decay = if *mode == "brake" {
                    Decay::Brake
                } else {
                    Decay::Coast
                };
                println!("# decay {:?}", board.motors.decay);
            }
            ["max", value] => match value.parse::<f32>() {
                Ok(value) if (0.05..=1.0).contains(&value) => {
                    max = value;
                    println!("# max duty {max}");
                }
                _ => println!("# max must be 0.05..1"),
            },
            // Prints encoder positions until the next input.
            ["watch"] => {
                println!("left,right,left_invalid,right_invalid");
                let start = (encoders::LEFT.counts(), encoders::RIGHT.counts());
                while commands.recv_timeout(Duration::from_millis(500)).is_err() {
                    let (left, right) = (encoders::LEFT.counts(), encoders::RIGHT.counts());
                    println!(
                        "{},{},{},{}",
                        left.position - start.0.position,
                        right.position - start.1.position,
                        left.invalid - start.0.invalid,
                        right.invalid - start.1.invalid
                    );
                }
            }
            ["stop"] => board.motors.stop()?,
            _ => println!("# unknown command: {line}"),
        }
    }
}

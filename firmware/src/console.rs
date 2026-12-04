//! Serial commands in and telemetry out, each on its own thread so the control
//! loop never waits for the UART.

use std::io::{Read, Write};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};
use std::time::Duration;

/// Newline-terminated lines from the serial port.
pub fn commands() -> anyhow::Result<Receiver<String>> {
    let (sender, receiver) = sync_channel(8);
    std::thread::Builder::new()
        .stack_size(4096)
        .spawn(move || {
            let mut line = Vec::new();
            let mut chunk = [0u8; 32];
            loop {
                match std::io::stdin().read(&mut chunk) {
                    Ok(n) if n > 0 => {
                        for &byte in &chunk[..n] {
                            if byte == b'\n' || byte == b'\r' {
                                if !line.is_empty() {
                                    let text = String::from_utf8_lossy(&line).into_owned();
                                    let _ = sender.try_send(text);
                                    line.clear();
                                }
                            } else if line.len() < 80 {
                                line.push(byte);
                            }
                        }
                    }
                    _ => std::thread::sleep(Duration::from_millis(20)),
                }
            }
        })?;
    Ok(receiver)
}

/// Lines sent here are printed in the background. Use `try_send` from time
/// critical code, which drops the line if the port cannot keep up.
pub fn telemetry() -> anyhow::Result<SyncSender<String>> {
    let (sender, receiver) = sync_channel::<String>(16);
    std::thread::Builder::new()
        .stack_size(4096)
        .spawn(move || {
            for line in receiver {
                let mut out = std::io::stdout();
                let _ = writeln!(out, "{line}");
                let _ = out.flush();
            }
        })?;
    Ok(sender)
}

/// Raises the calling task above the console threads.
pub fn prioritize_current_task() {
    unsafe { esp_idf_svc::sys::vTaskPrioritySet(std::ptr::null_mut(), 10) }
}

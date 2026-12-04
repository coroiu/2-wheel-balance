//! Commands in and telemetry out, over serial, the network and Bluetooth. Each
//! side has its own thread so the control loop never waits.

use std::io::{ErrorKind, Read, Write};
use std::net::TcpStream;
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The authenticated network client, which receives telemetry. Shared rather
/// than cloned: lwIP sockets cannot be duplicated.
pub static NETWORK_CLIENT: Mutex<Option<Arc<TcpStream>>> = Mutex::new(None);

/// Command lines from the serial port. The sender lets other sources add theirs.
pub fn commands() -> anyhow::Result<(SyncSender<String>, Receiver<String>)> {
    let (sender, receiver) = sync_channel(8);
    let serial = sender.clone();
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
                                    let _ = serial.try_send(text);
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
    Ok((sender, receiver))
}

/// Lines sent here are printed in the background. Use `try_send` from time
/// critical code, which drops the line if the output cannot keep up.
pub fn telemetry() -> anyhow::Result<SyncSender<String>> {
    let (sender, receiver) = sync_channel::<String>(32);
    std::thread::Builder::new()
        .stack_size(4096)
        .spawn(move || {
            for line in receiver {
                // First, as it never waits for its link.
                crate::ble::publish(&line);
                let mut out = std::io::stdout();
                let _ = writeln!(out, "{line}");
                let _ = out.flush();
                if let Ok(mut client) = NETWORK_CLIENT.lock() {
                    if let Some(stream) = client.as_mut() {
                        let mut writer: &TcpStream = stream;
                        if let Err(error) = writer.write_all(format!("{line}\n").as_bytes()) {
                            // A slow link, common while Bluetooth shares the
                            // radio, only costs this line.
                            if !matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut)
                            {
                                *client = None;
                            }
                        }
                    }
                }
            }
        })?;
    Ok(sender)
}

/// Raises the calling task above the console threads.
pub fn prioritize_current_task() {
    unsafe { esp_idf_svc::sys::vTaskPrioritySet(std::ptr::null_mut(), 10) }
}

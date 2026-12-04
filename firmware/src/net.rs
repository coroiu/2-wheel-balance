//! Wi-Fi, remote control and firmware updates. Also decides when Bluetooth
//! (`ble`) starts, as the two share the radio.
//!
//! - UDP broadcast on `BEACON_PORT` announces the robot.
//! - TCP `CONTROL_PORT`: `auth <token>`, then command lines. Silence for
//!   `HEARTBEAT` ends the connection; send `ping` to keep it open. If the client
//!   had armed the robot, that also stops it.
//! - TCP `UPDATE_PORT`: `ota <token> <length>`, then the application image.
//!
//! Network and Bluetooth clients can be connected at the same time. Their
//! commands go into one queue, both receive all output, and each stops the robot
//! when lost only if it armed it.
//!
//! The token travels unencrypted, so use this only on a trusted network.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::mpsc::SyncSender;
use std::sync::Arc;
use std::time::{Duration, Instant};

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::Modem;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::ota::{EspOta, SlotState};
use esp_idf_svc::sys;
use esp_idf_svc::wifi::{AuthMethod, BlockingWifi, ClientConfiguration, Configuration, EspWifi};

use crate::ble;
use crate::console::NETWORK_CLIENT;

const SSID: &str = env!("WIFI_SSID");
const PASSWORD: &str = env!("WIFI_PASS");
const TOKEN: &str = env!("ROBOT_TOKEN");

pub const BEACON_PORT: u16 = 47800;
pub const CONTROL_PORT: u16 = 47801;
pub const UPDATE_PORT: u16 = 47802;

const HEARTBEAT: Duration = Duration::from_secs(2);
/// A new firmware that cannot get online within this is rolled back.
const CONFIRM_DEADLINE: Duration = Duration::from_secs(60);
/// How long a new firmware must run with Wi-Fi and Bluetooth before it is
/// confirmed. A crash until then rolls it back.
const CONFIRM_SETTLE: Duration = Duration::from_secs(8);

/// Set while an update is being written. The motors must stay off.
pub static UPDATING: AtomicBool = AtomicBool::new(false);
/// Maintained by the control loop.
pub static MOTORS_IDLE: AtomicBool = AtomicBool::new(true);

/// Starts networking and Bluetooth in the background, if credentials were built
/// in. Bluetooth only needs the token.
pub fn start(modem: Modem<'static>, commands: SyncSender<String>) -> anyhow::Result<()> {
    if TOKEN.is_empty() {
        println!("# network disabled: fill in firmware/wifi.env and rebuild");
        return Ok(());
    }
    if SSID.is_empty() {
        println!("# wifi disabled: fill in firmware/wifi.env and rebuild");
        start_bluetooth(&commands);
        return Ok(());
    }
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || {
            if let Err(error) = run(modem, commands.clone()) {
                println!("# network failed: {error}");
                start_bluetooth(&commands);
            }
        })?;
    Ok(())
}

/// Starts Bluetooth, if it has not been. Failing leaves Wi-Fi as it is.
fn start_bluetooth(commands: &SyncSender<String>) {
    if let Err(error) = ble::start(commands.clone()) {
        println!("# ble not started: {error}");
    }
}

/// Reconnecting scans all channels, which gets in the way of Bluetooth.
fn retry_pause() -> Duration {
    Duration::from_secs(if ble::in_use() { 15 } else { 3 })
}

fn unconfirmed() -> bool {
    EspOta::new()
        .and_then(|ota| ota.get_running_slot())
        .is_ok_and(|slot| slot.state == SlotState::Unverified)
}

fn run(modem: Modem<'static>, commands: SyncSender<String>) -> anyhow::Result<()> {
    let started = Instant::now();
    let pending = unconfirmed();
    let events = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;
    let mut wifi = BlockingWifi::wrap(EspWifi::new(modem, events.clone(), Some(nvs))?, events)?;
    wifi.set_configuration(&Configuration::Client(ClientConfiguration {
        ssid: SSID
            .try_into()
            .map_err(|_| anyhow::anyhow!("SSID too long"))?,
        password: PASSWORD
            .try_into()
            .map_err(|_| anyhow::anyhow!("password too long"))?,
        auth_method: if PASSWORD.is_empty() {
            AuthMethod::None
        } else {
            AuthMethod::WPA2Personal
        },
        ..Default::default()
    }))?;
    wifi.start()?;
    // Power saving adds large and uneven latency. ESP-IDF 5.5 allows it to stay
    // off beside Bluetooth, though the two then take turns on the radio.
    sys::esp!(unsafe { sys::esp_wifi_set_ps(sys::wifi_ps_type_t_WIFI_PS_NONE) })?;

    while let Err(error) = wifi.connect().and_then(|()| wifi.wait_netif_up()) {
        println!("# wifi: {error}, retrying");
        let _ = wifi.disconnect();
        if pending && started.elapsed() > CONFIRM_DEADLINE {
            unsafe { sys::esp_restart() }
        }
        // Away from the network, Bluetooth is the only remote control.
        start_bluetooth(&commands);
        std::thread::sleep(retry_pause());
    }
    let address = wifi.wifi().sta_netif().get_ip_info()?.ip;
    println!("# wifi connected: {address}");

    let control = TcpListener::bind(("0.0.0.0", CONTROL_PORT))?;
    let update = TcpListener::bind(("0.0.0.0", UPDATE_PORT))?;
    let network_commands = commands.clone();
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || serve_control(control, network_commands))?;
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || serve_updates(update))?;
    start_bluetooth(&commands);
    let mut confirm_at = pending.then(|| Instant::now() + CONFIRM_SETTLE);
    let mut reconnect_at = Instant::now();

    let beacon = UdpSocket::bind(("0.0.0.0", 0))?;
    beacon.set_broadcast(true)?;
    loop {
        let _ = beacon.send_to(b"danky", ("255.255.255.255", BEACON_PORT));
        let connected = wifi.is_connected().unwrap_or(false);
        if !connected && Instant::now() >= reconnect_at {
            let _ = wifi.connect().and_then(|()| wifi.wait_netif_up());
            reconnect_at = Instant::now() + retry_pause();
        }
        // Confirmed only once online with everything running.
        if confirm_at.is_some_and(|at| Instant::now() >= at) {
            if connected {
                // Fails while an update attempt holds `EspOta`: try again.
                match EspOta::new().and_then(|mut ota| ota.mark_running_slot_valid()) {
                    Ok(()) => {
                        println!("# new firmware confirmed");
                        confirm_at = None;
                    }
                    Err(error) => println!("# confirming firmware: {error}"),
                }
            } else if started.elapsed() > CONFIRM_DEADLINE {
                unsafe { sys::esp_restart() }
            }
        }
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn read_line(reader: &mut impl BufRead) -> Option<String> {
    let mut line = String::new();
    let read = reader.take(128).read_line(&mut line).ok()?;
    (read > 0 && line.ends_with('\n')).then(|| line.trim().to_owned())
}

/// Serves one controlling client at a time.
fn serve_control(listener: TcpListener, commands: SyncSender<String>) {
    for stream in listener.incoming().flatten() {
        if let Err(error) = control_session(stream, &commands) {
            println!("# control connection: {error}");
        }
    }
}

fn control_session(stream: TcpStream, commands: &SyncSender<String>) -> anyhow::Result<()> {
    stream.set_read_timeout(Some(HEARTBEAT))?;
    stream.set_write_timeout(Some(Duration::from_millis(200)))?;
    stream.set_nodelay(true)?;
    let stream = Arc::new(stream);
    let mut reader = BufReader::new(&*stream);
    anyhow::ensure!(
        read_line(&mut reader).is_some_and(|line| line == format!("auth {TOKEN}")),
        "wrong token"
    );
    // Before telemetry can write to the same socket.
    let mut writer: &TcpStream = &stream;
    let _ = writer.write_all(format!("{}\n", ble::report()).as_bytes());
    if let Ok(mut client) = NETWORK_CLIENT.lock() {
        *client = Some(stream.clone());
    }
    // Only a client that armed the robot takes it down with it, so that merely
    // watching does not end a session started with the button.
    let mut armed_it = false;
    while let Some(line) = read_line(&mut reader) {
        // `auth` is never passed on: replies would echo the token.
        if line != "ping" && !line.starts_with("auth ") {
            armed_it |= line == "arm" || line.starts_with("session");
            let _ = commands.try_send(line);
        }
    }
    // Lost or silent: stop. `send` waits so that this cannot be dropped.
    if armed_it {
        let _ = commands.send("stop".into());
    }
    if let Ok(mut client) = NETWORK_CLIENT.lock() {
        *client = None;
    }
    Ok(())
}

fn serve_updates(listener: TcpListener) {
    for mut stream in listener.incoming().flatten() {
        match receive_update(&stream) {
            Ok(()) => {
                let _ = stream.write_all(b"ok, restarting\n");
                drop(stream);
                std::thread::sleep(Duration::from_millis(500));
                unsafe { sys::esp_restart() }
            }
            Err(error) => {
                println!("# update failed: {error}");
                let _ = stream.write_all(format!("error: {error}\n").as_bytes());
                UPDATING.store(false, SeqCst);
            }
        }
    }
}

fn receive_update(stream: &TcpStream) -> anyhow::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(10)))?;
    let mut reader = BufReader::new(stream);
    let header = read_line(&mut reader).ok_or_else(|| anyhow::anyhow!("no header"))?;
    let mut words = header.split(' ');
    anyhow::ensure!(
        words.next() == Some("ota") && words.next() == Some(TOKEN),
        "wrong token"
    );
    let length: usize = words.next().unwrap_or_default().parse()?;
    anyhow::ensure!((1..=0x30_0000).contains(&length), "bad length");

    // Checked before `UPDATING` is set, which would stop the motors and drop a
    // balancing robot.
    anyhow::ensure!(MOTORS_IDLE.load(SeqCst), "motors are running");
    UPDATING.store(true, SeqCst);
    // Give the control loop time to see it, in case it was just engaging.
    std::thread::sleep(Duration::from_millis(100));

    println!("# receiving {length} bytes of firmware");
    let mut ota = EspOta::new()?;
    let mut update = ota.initiate_update()?;
    let mut buffer = vec![0u8; 4096];
    let mut remaining = length;
    while remaining > 0 {
        let wanted = remaining.min(buffer.len());
        let n = reader.read(&mut buffer[..wanted])?;
        anyhow::ensure!(n > 0, "connection closed early");
        update.write(&buffer[..n])?;
        remaining -= n;
    }
    // Verifies the image before selecting it for the next boot.
    update.complete()?;
    Ok(())
}

//! Wi-Fi, remote control and firmware updates.
//!
//! - UDP broadcast on `BEACON_PORT` announces the robot.
//! - TCP `CONTROL_PORT`: `auth <token>`, then command lines. Silence for
//!   `HEARTBEAT` ends the connection; send `ping` to keep it open. If the client
//!   had armed the robot, that also stops it.
//! - TCP `UPDATE_PORT`: `ota <token> <length>`, then the application image.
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

/// Set while an update is being written. The motors must stay off.
pub static UPDATING: AtomicBool = AtomicBool::new(false);
/// Maintained by the control loop.
pub static MOTORS_IDLE: AtomicBool = AtomicBool::new(true);

/// Starts networking in the background, if credentials were built in.
pub fn start(modem: Modem<'static>, commands: SyncSender<String>) -> anyhow::Result<()> {
    if SSID.is_empty() || TOKEN.is_empty() {
        println!("# network disabled: fill in firmware/wifi.env and rebuild");
        return Ok(());
    }
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || {
            if let Err(error) = run(modem, commands) {
                println!("# network failed: {error}");
            }
        })?;
    Ok(())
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
    // Power saving adds large and uneven latency.
    sys::esp!(unsafe { sys::esp_wifi_set_ps(sys::wifi_ps_type_t_WIFI_PS_NONE) })?;

    while let Err(error) = wifi.connect().and_then(|()| wifi.wait_netif_up()) {
        println!("# wifi: {error}, retrying");
        let _ = wifi.disconnect();
        if pending && started.elapsed() > CONFIRM_DEADLINE {
            unsafe { sys::esp_restart() }
        }
        std::thread::sleep(Duration::from_secs(3));
    }
    let address = wifi.wifi().sta_netif().get_ip_info()?.ip;
    println!("# wifi connected: {address}");

    let control = TcpListener::bind(("0.0.0.0", CONTROL_PORT))?;
    let update = TcpListener::bind(("0.0.0.0", UPDATE_PORT))?;
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || serve_control(control, commands))?;
    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || serve_updates(update))?;
    if pending {
        EspOta::new()?.mark_running_slot_valid()?;
        println!("# new firmware confirmed");
    }

    let beacon = UdpSocket::bind(("0.0.0.0", 0))?;
    beacon.set_broadcast(true)?;
    loop {
        let _ = beacon.send_to(b"danky", ("255.255.255.255", BEACON_PORT));
        if !wifi.is_connected().unwrap_or(false) {
            let _ = wifi.connect().and_then(|()| wifi.wait_netif_up());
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
    if let Ok(mut client) = NETWORK_CLIENT.lock() {
        *client = Some(stream.clone());
    }
    // Only a client that armed the robot takes it down with it, so that merely
    // watching does not end a session started with the button.
    let mut armed_it = false;
    while let Some(line) = read_line(&mut reader) {
        if line != "ping" {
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

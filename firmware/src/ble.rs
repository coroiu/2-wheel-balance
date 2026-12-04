//! Remote control over Bluetooth LE: the Nordic UART Service, as used by the web
//! remote. The protocol is described in `web/README.md` and its rules live in
//! `balance_core::remote`. One client at a time, without pairing.
//!
//! The NimBLE callbacks only update shared state. A thread on core 0 hands
//! commands to the control loop, sends output and drops lost clients. The
//! control loop itself never touches anything here.
//!
//! The token travels unencrypted, to whoever listens within radio range.

use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::mpsc::{SyncSender, TrySendError};
use std::sync::{Condvar, LazyLock, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use balance_core::outbox::Outbox;
use balance_core::remote::{Commands, Event, Session};
use esp32_nimble::utilities::BleUuid;
use esp32_nimble::{uuid128, BLEAdvertisementData, BLEDevice, NimbleProperties};
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::sys;

const TOKEN: &str = env!("ROBOT_TOKEN");
const NAME: &str = "danky";
const SERVICE: BleUuid = uuid128!("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
/// Written by the client.
const RECEIVE: BleUuid = uuid128!("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
/// Notified by the robot.
const TRANSMIT: BleUuid = uuid128!("6e400003-b5a3-f393-e0a9-e50e24dcca9e");

/// Makes notifications of up to 244 bytes, the most the web remote writes back.
const PREFERRED_MTU: u16 = 247;
/// Time for a last message to leave before disconnecting.
const FAREWELL_MS: u64 = 300;
const RETRY_MS: u64 = 1000;
/// Starting without enough memory can hang or abort, so do not try with less.
const MIN_FREE_HEAP: u32 = 60_000;

struct Link {
    handle: u16,
    /// Tells connections apart when a handle is used again.
    id: u32,
    session: Session,
    outbox: Outbox,
    /// When to disconnect.
    drop_at: Option<u64>,
}

#[derive(Default)]
struct Shared {
    link: Option<Link>,
    /// Outlives the link, so that a final `stop` is still delivered.
    commands: Commands,
    connections: u32,
    /// There is news for the sending thread.
    woken: bool,
}

impl Shared {
    fn wake(&mut self) {
        self.woken = true;
        WAKE.notify_one();
    }
}

static SHARED: LazyLock<Mutex<Shared>> = LazyLock::new(Mutex::default);
static WAKE: Condvar = Condvar::new();
/// Whether a client is authenticated.
static IN_USE: AtomicBool = AtomicBool::new(false);
static STARTED: AtomicBool = AtomicBool::new(false);
static STATE: Mutex<&str> = Mutex::new("off");

fn shared() -> MutexGuard<'static, Shared> {
    SHARED
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn now_ms() -> u64 {
    static START: LazyLock<Instant> = LazyLock::new(Instant::now);
    START.elapsed().as_millis() as u64
}

fn set_state(state: &'static str) {
    if let Ok(mut current) = STATE.lock() {
        *current = state;
    }
}

/// A line describing Bluetooth and memory, for clients without a serial port.
pub fn report() -> String {
    let state = STATE.lock().map(|s| *s).unwrap_or("unknown");
    let (free, lowest) = unsafe {
        (
            sys::esp_get_free_internal_heap_size(),
            sys::esp_get_minimum_free_heap_size(),
        )
    };
    format!("# ble {state}, free heap {free}, lowest {lowest}")
}

/// Whether a Bluetooth client is controlling or watching.
pub fn in_use() -> bool {
    IN_USE.load(SeqCst)
}

/// Offers an output line to the client, if there is one. Never blocks for long,
/// but is not meant for the control loop.
pub fn publish(line: &str) {
    if !in_use() {
        return;
    }
    let mut shared = shared();
    if let Some(link) = &mut shared.link {
        if link.session.is_authenticated() {
            link.outbox.push(line, now_ms());
            shared.wake();
        }
    }
}

/// Why not to start, if there is a reason.
fn refusal() -> Option<&'static str> {
    // After a crash the next boot goes without, so that a fault in Bluetooth
    // cannot keep the robot from being updated over Wi-Fi.
    let reason = unsafe { sys::esp_reset_reason() };
    let crashed = [
        sys::esp_reset_reason_t_ESP_RST_PANIC,
        sys::esp_reset_reason_t_ESP_RST_INT_WDT,
        sys::esp_reset_reason_t_ESP_RST_TASK_WDT,
        sys::esp_reset_reason_t_ESP_RST_WDT,
        sys::esp_reset_reason_t_ESP_RST_BROWNOUT,
    ]
    .contains(&reason);
    if crashed {
        Some("off after a crash")
    } else if unsafe { sys::esp_get_free_internal_heap_size() } < MIN_FREE_HEAP {
        Some("off, too little memory")
    } else {
        None
    }
}

/// Starts Bluetooth in the background, the first time it is called.
pub fn start(commands: SyncSender<String>) -> anyhow::Result<()> {
    if TOKEN.is_empty() || STARTED.swap(true, SeqCst) {
        return Ok(());
    }
    if let Some(refusal) = refusal() {
        set_state(refusal);
        println!("{}", report());
        return Ok(());
    }
    set_state("starting");
    // Core 0 holds the radio stacks; core 1 is left to the control loop.
    ThreadSpawnConfiguration {
        pin_to_core: Some(Core::Core0),
        priority: 5,
        ..Default::default()
    }
    .set()?;
    let thread = std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || match set_up() {
            Ok(transmit) => {
                set_state("ready");
                println!("{}", report());
                serve(transmit, commands);
            }
            Err(error) => {
                set_state("failed");
                println!("# ble failed: {error}");
            }
        });
    ThreadSpawnConfiguration::default().set()?;
    thread?;
    Ok(())
}

/// Brings up the service and starts advertising. Returns the handle to notify.
fn set_up() -> anyhow::Result<u16> {
    let device = BLEDevice::take();
    device.set_preferred_mtu(PREFERRED_MTU)?;
    BLEDevice::set_device_name(NAME)?;

    let server = device.get_server();
    server.on_connect(|server, connection| {
        connected(connection.conn_handle());
        // 15-30 ms interval and a 4 s supervision timeout. Only a request.
        let _ = server.update_conn_params(connection.conn_handle(), 12, 24, 0, 400);
    });
    server.on_disconnect(|connection, _| disconnected(connection.conn_handle()));
    let service = server.create_service(SERVICE);
    let receive = service.lock().create_characteristic(
        RECEIVE,
        NimbleProperties::WRITE | NimbleProperties::WRITE_NO_RSP,
    );
    receive
        .lock()
        .on_write(|write| received(write.desc().conn_handle(), write.recv_data()));
    service
        .lock()
        .create_characteristic(TRANSMIT, NimbleProperties::NOTIFY);
    server.start()?;

    // Notifications are sent directly, to see when the stack cannot take them.
    let (service_uuid, transmit_uuid) = (
        sys::ble_uuid_any_t::from(SERVICE),
        sys::ble_uuid_any_t::from(TRANSMIT),
    );
    let mut transmit = 0;
    let result = unsafe {
        sys::ble_gatts_find_chr(
            &service_uuid.u,
            &transmit_uuid.u,
            std::ptr::null_mut(),
            &mut transmit,
        )
    };
    anyhow::ensure!(result == 0, "no characteristic handle: {result}");

    let advertising = device.get_advertising();
    advertising.lock().set_data(
        BLEAdvertisementData::new()
            .name(NAME)
            .add_service_uuid(SERVICE),
    )?;
    advertising.lock().start()?;
    Ok(transmit)
}

fn connected(handle: u16) {
    let mut guard = shared();
    let shared = &mut *guard;
    // In case a disconnection went unreported.
    if let Some(link) = &mut shared.link {
        link.session.end(&mut shared.commands);
    }
    shared.connections = shared.connections.wrapping_add(1);
    shared.link = Some(Link {
        handle,
        id: shared.connections,
        session: Session::new(now_ms()),
        outbox: Outbox::default(),
        drop_at: None,
    });
    IN_USE.store(false, SeqCst);
    println!("# ble client connected");
}

fn disconnected(handle: u16) {
    let mut guard = shared();
    let shared = &mut *guard;
    if let Some(mut link) = shared.link.take_if(|link| link.handle == handle) {
        link.session.end(&mut shared.commands);
        IN_USE.store(false, SeqCst);
        println!("# ble client disconnected");
        shared.wake();
    }
}

fn received(handle: u16, bytes: &[u8]) {
    let mut guard = shared();
    let shared = &mut *guard;
    let Some(link) = shared.link.as_mut().filter(|link| link.handle == handle) else {
        return;
    };
    let now = now_ms();
    match link
        .session
        .receive(bytes, TOKEN, now, &mut shared.commands)
    {
        Some(Event::Authenticated) => {
            println!("# ble client authenticated");
        }
        Some(Event::Rejected) => {
            link.outbox.push("# rejected: auth", now);
            link.drop_at = Some(now + FAREWELL_MS);
        }
        None => {}
    }
    IN_USE.store(link.session.is_authenticated(), SeqCst);
    shared.wake();
}

enum Sent {
    /// There may be more.
    Piece,
    Nothing,
    /// The stack is behind.
    Busy,
}

fn serve(transmit: u16, commands: SyncSender<String>) -> ! {
    let mut check_advertising = 0;
    loop {
        let now = now_ms();
        let mut guard = shared();
        let state = &mut *guard;
        let mut drop_handle = None;
        if let Some(link) = &mut state.link {
            if link.session.is_expired(now) {
                println!("# ble client silent");
                link.session.end(&mut state.commands);
                IN_USE.store(false, SeqCst);
                link.drop_at = Some(now);
            }
            if link.drop_at.is_some_and(|at| now >= at) {
                // Repeated until the disconnection is reported.
                link.drop_at = Some(now + RETRY_MS);
                drop_handle = Some(link.handle);
            }
        }
        // What the control loop cannot take yet stays queued.
        while let Some(line) = state.commands.front() {
            match commands.try_send(line.to_owned()) {
                Err(TrySendError::Full(_)) => break,
                Ok(()) | Err(TrySendError::Disconnected(_)) => state.commands.pop(),
            }
        }
        let waiting_commands = !state.commands.is_empty();
        let idle = state.link.is_none();
        drop(guard);

        if let Some(handle) = drop_handle {
            let result = unsafe {
                sys::ble_gap_terminate(handle, sys::ble_error_codes_BLE_ERR_REM_USER_CONN_TERM as _)
            };
            if result == sys::BLE_HS_ENOTCONN as i32 {
                disconnected(handle);
            }
        }
        // Advertising resumes on disconnection; this covers the cases where that
        // fails, such as a connection that never got established.
        if idle && now >= check_advertising {
            check_advertising = now + RETRY_MS;
            let mut advertising = BLEDevice::take().get_advertising().lock();
            if !advertising.is_advertising() {
                let _ = advertising.start();
            }
        }

        let wait = match send_piece(transmit) {
            Sent::Piece => continue,
            Sent::Busy => 10,
            Sent::Nothing if waiting_commands => 5,
            Sent::Nothing => 50,
        };
        if let Ok((mut guard, _)) =
            WAKE.wait_timeout_while(shared(), Duration::from_millis(wait), |s| !s.woken)
        {
            guard.woken = false;
        }
    }
}

/// Notifies the client of the next piece of output.
fn send_piece(transmit: u16) -> Sent {
    // Keep most buffers free: output queued in the stack only gets older.
    let behind = unsafe { sys::os_msys_num_free() * 3 < sys::os_msys_count() * 2 };
    let (handle, id, piece) = {
        let mut guard = shared();
        let Some(link) = &mut guard.link else {
            return Sent::Nothing;
        };
        let mtu = unsafe { sys::ble_att_mtu(link.handle) };
        if mtu <= 3 {
            return Sent::Nothing;
        }
        let Some(piece) = link.outbox.piece(usize::from(mtu - 3)) else {
            return Sent::Nothing;
        };
        (link.handle, link.id, piece.to_vec())
    };
    if behind {
        return Sent::Busy;
    }
    // Not under the lock: the stack may be running one of the callbacks.
    let result = unsafe {
        let buffer = sys::ble_hs_mbuf_from_flat(piece.as_ptr().cast(), piece.len() as u16);
        if buffer.is_null() {
            return Sent::Busy;
        }
        // Frees the buffer whether or not it succeeds.
        sys::ble_gatts_notify_custom(handle, transmit, buffer)
    };
    if result != 0 {
        return Sent::Busy;
    }
    if let Some(link) = shared().link.as_mut().filter(|link| link.id == id) {
        link.outbox.advance(piece.len());
    }
    Sent::Piece
}

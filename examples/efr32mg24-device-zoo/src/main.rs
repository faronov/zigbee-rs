//! zigbee-rs device zoo on an EFR32MG24 router (composition root): the
//! rarer device kinds of `apps/device-zoo`, one per endpoint, on an xG24
//! Explorer Kit EK2703A (default) or a BRD4187 radio board on a BRD4001A
//! WSTK (`--features wstk-brd4187`), as a routing node.
//!
//! Two sets (exactly one): `actuators` (default) — window covering,
//! thermostat, door lock, fan, metering plug on endpoints 1–5; `sensors` —
//! smoke alarm, CO alarm, air quality sensor, remote on endpoints 1–4.
//! The devices behave (the covering's motor travels, the thermostat heats
//! its room, the plug draws power), a demo timeline raises the alarms and
//! presses the remote now and then, and:
//!
//! - the board's VCOM (115 200 8N1) carries the logs (the zoo's, and the
//!   stack's warnings; `verbose on` adds the stack's INFO lines) and takes
//!   console commands (`help`, `status`, `smoke 1`, `remote toggle`,
//!   `temp 23.5`, `cover 40`, `join`…; `device_zoo::console`);
//! - BTN0 presses the remote's toggle (sensors) or switches the plug
//!   (actuators); BTN1 raises/clears the smoke alarm (sensors) or locks and
//!   unlocks the lock (actuators); LED0 shows the plug or an alarm, LED1 the
//!   lock locked or the covering moving.
//!
//! The IAS zones keep their enrolment (CIE, ZoneID, ZoneState and the
//! CIE's endpoint) across resets in the router's settings journal
//! (`products/efr32mg24` `ROUTER_SETTINGS`), for the network the stack
//! resumes; a Leave forgets it.
//!
//! The rest is the router example's: the pure-Rust Series 2 radio as a
//! parent MAC, `router_app::ParentRouterApp` with its journals, network
//! steering at start and 5 min after a Leave (or at `join`), a fatal fault
//! ends in a reset that records its cause.

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

#[cfg(not(any(feature = "ek2703a", feature = "wstk-brd4187")))]
compile_error!("select a board: feature `ek2703a` or `wstk-brd4187`");
#[cfg(all(feature = "ek2703a", feature = "wstk-brd4187"))]
compile_error!("select one board");
#[cfg(not(any(feature = "actuators", feature = "sensors")))]
compile_error!("select a device set: feature `actuators` or `sensors`");
#[cfg(all(feature = "actuators", feature = "sensors"))]
compile_error!("select one device set (a router has 8 endpoints)");

use core::cell::RefCell;
use core::fmt::Write;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::interrupt::Mutex;
use device_zoo::console::{self, Command, LineBuffer};
use device_zoo::{CIE_ENDPOINT, Kind, To, Zoo};
use efr32mg24_product as product;
use efr32s2_hal::gpio::{Input, Pin, PushPull};
use efr32s2_hal::usart::host::HostUart;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant};
use product::board::resources::BoardResources;
use product::fatal::Fatal;
use product::router::{RECOMMISSION_AFTER_LEAVE_MS, ROUTER_POLICY};
use product::stores::{self, Opened};
use router_app::{
    DiagnosticEvent, Diagnostics, NodeArchetype, ParentRouterApp, PersistentApsTables,
    PersistentChildren, RouterAppError, RouterParts, RouterStatus, StackEventSummary, StatusSink,
    StepEvents, Supervisor,
};
use static_cell::StaticCell;
use zigbee_mac::efr32s2::{EFR32S2_ROUTER_PENDING_RX, Efr32s2RadioPhy, Efr32s2RouterMac};
use zigbee_runtime::ias_zone_store::IasZonePersistence;
use zigbee_runtime::{
    ZigbeeDevice, node::ZigbeeNode, power::PowerMode, profile::ApplicationProfile, role::Router,
};
use zigbee_types::ChannelMask;
use zigbee_zcl::clusters::basic::PowerSource;

#[allow(unused_imports)]
use efr32s2_hal::vectors::__INTERRUPTS;

type Mac = Efr32s2RouterMac<{ product::TX_POWER_DBM }>;
type Parts = RouterParts<LogStatus, ResetSupervisor, LogDiagnostics>;
type App = ParentRouterApp<
    'static,
    Mac,
    stores::SecurityStore,
    Zoo,
    stores::ChildStore,
    LogStatus,
    ResetSupervisor,
    LogDiagnostics,
    router_app::NoObserver,
    PersistentApsTables<stores::ApsTableStore>,
>;

/// The IAS zones' enrolments (CIE, ZoneID, ZoneState, CIE endpoint) in
/// the router's settings journal, across resets (ZCL r8 §8.2.2.2.3).
type IasStore = IasZonePersistence<stores::RouterSettingsStore>;

#[cfg(feature = "actuators")]
const KINDS: &[Kind] = &device_zoo::ACTUATORS;
#[cfg(feature = "sensors")]
const KINDS: &[Kind] = &device_zoo::SENSORS;

#[cfg(all(feature = "ek2703a", feature = "actuators"))]
const MODEL: &str = "EK2703A-Zoo-Actuators";
#[cfg(all(feature = "ek2703a", feature = "sensors"))]
const MODEL: &str = "EK2703A-Zoo-Sensors";
#[cfg(all(feature = "wstk-brd4187", feature = "actuators"))]
const MODEL: &str = "BRD4187-Zoo-Actuators";
#[cfg(all(feature = "wstk-brd4187", feature = "sensors"))]
const MODEL: &str = "BRD4187-Zoo-Sensors";

const ARCHETYPE: NodeArchetype = NodeArchetype::ParentRouter;
const SUMMARY_PERIOD: Duration = Duration::from_secs(60);
/// The VCOM's rate (the BRD4001A's board controller takes no other).
const VCOM_BAUD: u32 = 115_200;
/// A button counts as pressed after this long low.
const DEBOUNCE_MS: u64 = 40;

static HOST: Mutex<RefCell<Option<HostUart>>> = Mutex::new(RefCell::new(None));
/// The stack's INFO logs too (a line per frame: the console would drown).
static VERBOSE: AtomicBool = AtomicBool::new(false);

/// Queue bytes for the VCOM (the interrupt-driven 2 KiB ring; dropped
/// when full, never blocking the radio's loop).
fn host_write(bytes: &[u8]) {
    cortex_m::interrupt::free(|cs| {
        if let Ok(mut host) = HOST.borrow(cs).try_borrow_mut()
            && let Some(uart) = host.as_mut()
        {
            let _ = uart.try_write(bytes);
        }
    });
}

fn host_read(buf: &mut [u8]) -> usize {
    cortex_m::interrupt::free(|cs| {
        HOST.borrow(cs)
            .borrow_mut()
            .as_mut()
            .map_or(0, |uart| uart.read(buf))
    })
}

/// Let the transmit ring drain (before a reset): its 2 KiB take ~180 ms
/// at 115 200; bounded by spins, not the time driver (a panic may come
/// before it runs). Needs interrupts enabled (thread mode).
fn host_flush() {
    for _ in 0..4_000_000u32 {
        let idle = cortex_m::interrupt::free(|cs| {
            HOST.borrow(cs)
                .try_borrow()
                .map_or(true, |host| host.as_ref().is_none_or(|uart| uart.tx_idle()))
        });
        if idle {
            break;
        }
    }
}

struct HostLogger;

impl log::Log for HostLogger {
    fn enabled(&self, metadata: &log::Metadata<'_>) -> bool {
        metadata.level() <= log::Level::Warn
            || VERBOSE.load(Ordering::Relaxed)
            || metadata.target().starts_with("efr32mg24_device_zoo")
            || metadata.target().starts_with("device_zoo")
    }
    fn log(&self, record: &log::Record<'_>) {
        if !self.enabled(record.metadata()) {
            return;
        }
        let mut line = heapless::String::<192>::new();
        let _ = write!(
            line,
            "{:>8} {:5} {}",
            Instant::now().as_millis(),
            record.level(),
            record.args()
        );
        host_write(line.as_bytes());
        host_write(b"\r\n");
    }
    fn flush(&self) {}
}

static LOGGER: HostLogger = HostLogger;

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    let mut line = heapless::String::<192>::new();
    let _ = write!(line, "PANIC {}\r\n", info.message());
    host_write(line.as_bytes());
    host_flush();
    product::fatal::reset(Fatal::Panic)
}

efr32s2_hal::stack_limit_and_hard_fault!(hard_fault);

extern "C" fn hard_fault(_pc: u32, _lr: u32) -> ! {
    product::fatal::reset(Fatal::HardFault)
}

fn halt() -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

/// An active-low button, debounced; one event per press.
struct Button {
    pin: Pin<Input>,
    low_since: Option<Instant>,
    fired: bool,
}

impl Button {
    fn new(pin: Pin<Input>) -> Self {
        Self {
            pin,
            low_since: None,
            fired: false,
        }
    }

    fn pressed(&mut self) -> bool {
        if self.pin.is_high() {
            self.low_since = None;
            self.fired = false;
            return false;
        }
        let since = *self.low_since.get_or_insert_with(Instant::now);
        if !self.fired && since.elapsed().as_millis() >= DEBOUNCE_MS {
            self.fired = true;
            return true;
        }
        false
    }
}

fn set_led(led: &mut Pin<PushPull>, on: bool) {
    if on {
        led.set_high();
    } else {
        led.set_low();
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // Keep the Gecko ApplicationProperties record in the image.
    let _ =
        unsafe { core::ptr::read_volatile(&product::gecko::APPLICATION_PROPERTIES.struct_version) };
    let (cause, raw) = efr32s2_hal::reset::take_reset_cause();
    let previous = product::fatal::take_previous(cause);
    let BoardResources {
        clocks,
        host_uart,
        radio,
        rtcc,
        wdog: _,
        flash,
        leds,
        buttons,
        ..
    } = BoardResources::take().unwrap_or_else(|| halt());
    if product::board::init_clocks(clocks).is_err() {
        halt()
    }
    // The host UART's bounded waits read the TIMER0 time base: an
    // unclocked TIMER0 read bus-faults (a boot loop before any log).
    efr32s2_hal::delay::enable_cycle_counter();
    let Ok(rtcc) = rtcc.start() else { halt() };
    efr32s2_hal::time_driver::init(rtcc);
    let Ok(uart) = host_uart.open(VCOM_BAUD) else {
        halt()
    };
    cortex_m::interrupt::free(|cs| HOST.borrow(cs).replace(Some(uart)));
    // SAFETY: called once before anything logs.
    unsafe { log::set_logger_racy(&LOGGER) }.ok();
    log::set_max_level(log::LevelFilter::Info);
    log::info!(
        "[ZOO] {MODEL} on {} ({}), TX {} dBm, reset {cause:?} ({raw:#x})",
        product::BOARD_NAME,
        product::board::MCU_PART,
        product::TX_POWER_DBM
    );
    if let Some(fatal) = previous {
        log::warn!("[ZOO] previous reset: fatal {fatal:?}");
    }
    let capacity = efr32s2_hal::flash::device_flash_capacity();
    if capacity != product::layout::FLASH_SIZE as usize {
        log::error!("[ZOO] DEVINFO flash size {capacity} B, product needs 1536 KiB");
        halt()
    }

    let (app, ias) = compose(radio, flash);
    let resumed = resumable_network(app);
    if let Err(error) = app.initialize().await {
        fatal(app.parts_mut(), error);
    }
    restore_zones(app, ias, resumed);
    for (ep, kind) in app.node().profile().endpoints() {
        log::info!("[ZOO] endpoint {ep}: {}", kind.name());
    }
    log_help();
    let (btn0, btn1) = buttons.into_inputs();
    let mut buttons = [Button::new(btn0), Button::new(btn1)];
    let (mut led0, mut led1) = leds.into_outputs();
    let mut lines = LineBuffer::default();
    let mut awaiting_since: Option<Instant> = None;
    let mut ias_failed = false;
    let mut next_summary = Instant::now() + SUMMARY_PERIOD;
    loop {
        // Re-arm commissioning automatically some time after a Leave.
        if app.awaiting_commissioning_request() {
            let since = *awaiting_since.get_or_insert_with(Instant::now);
            if since.elapsed().as_millis() >= RECOMMISSION_AFTER_LEAVE_MS {
                app.request_commissioning();
                awaiting_since = None;
            }
        } else {
            awaiting_since = None;
        }
        let events = match app.step().await {
            Ok(events) => events,
            Err(error) => fatal(app.parts_mut(), error),
        };
        persist_zones(app, ias, &events, &mut ias_failed);
        if let Err(fault) = product::fatal::check_platform() {
            platform_fatal(app.parts_mut(), fault);
        }

        let zoo = app.node_mut().profile_mut();
        zoo.tick(Instant::now().as_millis());
        for (i, b) in buttons.iter_mut().enumerate() {
            if b.pressed() {
                log::info!("[ZOO] BTN{i}");
                zoo.button(i as u8);
            }
        }
        let (on0, on1) = zoo.indicators();
        set_led(&mut led0, on0);
        set_led(&mut led1, on1);
        let mut rx = [0u8; 32];
        let n = host_read(&mut rx);
        for &byte in &rx[..n] {
            if let Some(line) = lines.feed(byte) {
                run_command(app, line);
            }
        }
        send_outgoing(app).await;

        if Instant::now() >= next_summary {
            next_summary += SUMMARY_PERIOD;
            log_summary(app);
        }
    }
}

/// The network the stack resumes from its security journal, read before
/// it starts: only that network's IAS enrolments are restored (never after
/// a fresh join, even to the same extended PAN ID).
#[inline(never)]
fn resumable_network(app: &mut App) -> Option<[u8; 8]> {
    app.node_mut()
        .load_security_state()
        .ok()
        .flatten()
        .filter(|state| state.commissioned)
        .map(|state| state.extended_pan_id)
}

#[inline(never)]
fn restore_zones(app: &mut App, ias: &mut IasStore, resumed: Option<[u8; 8]>) {
    let (device, zoo) = app.node_mut().device_and_profile_mut();
    match ias.restore(device, resumed, &mut zoo.ias_zones_mut()) {
        Ok(0) if ias.restore_pending() => log::info!("[ZOO] IAS enrolment awaits the rejoin"),
        Ok(0) => {}
        Ok(zones) => log::info!("[ZOO] IAS enrolment restored: {zones} zone(s)"),
        Err(error) => log::warn!("[ZOO] IAS enrolment not restored: {error:?}"),
    }
}

/// Learn the CIE's endpoint from this step's frames, forget the
/// enrolments after a Leave, and store them when they changed.
#[inline(never)]
fn persist_zones(app: &mut App, ias: &mut IasStore, events: &StepEvents, failed: &mut bool) {
    let (device, zoo) = app.node_mut().device_and_profile_mut();
    let mut zones = zoo.ias_zones_mut();
    for event in events.iter() {
        ias.observe(device, event, &mut zones);
    }
    match ias.sync(device, &mut zones) {
        Ok(stored) => {
            if stored {
                log::info!("[ZOO] IAS enrolment stored");
            }
            *failed = false;
        }
        // Retried every step; logged once.
        Err(error) if !*failed => {
            log::warn!("[ZOO] IAS enrolment not stored: {error:?}");
            *failed = true;
        }
        Err(_) => {}
    }
}

/// The console's commands, a log line each (a line holds 192 bytes).
fn log_help() {
    for part in console::HELP.split(" | ") {
        log::info!("[ZOO] help: {part}");
    }
}

fn run_command(app: &mut App, line: &str) {
    let cmd = match console::parse(line) {
        Ok(cmd) => cmd,
        Err(e) => {
            log::warn!("[ZOO] {line:?}: {e:?} (help: commands)");
            return;
        }
    };
    match cmd {
        Command::Help => log_help(),
        Command::Status => {
            log_summary(app);
            app.node().profile().log_status();
        }
        Command::Verbose(on) => {
            VERBOSE.store(on, Ordering::Relaxed);
            log::info!("[ZOO] stack logs {}", if on { "on" } else { "off" });
        }
        Command::Join => {
            let armed = app.request_commissioning();
            log::info!(
                "[ZOO] network steering {}",
                if armed { "requested" } else { "not needed" }
            );
        }
        cmd => {
            if app.node_mut().profile_mut().apply(cmd) {
                log::info!("[ZOO] ok: {line}");
            } else {
                log::warn!("[ZOO] {line:?}: no such device on this node");
            }
        }
    }
}

/// The zoo's commands: remote presses to their bindings (the coordinator
/// without any), the IAS zones' enrolment and notifications unicast to
/// their CIE (the coordinator while no CIE is known); kept while not
/// joined.
async fn send_outgoing(app: &mut App) {
    let node = app.node_mut();
    while node.device().is_joined() {
        let Some(out) = node.profile_mut().pop_outgoing() else {
            break;
        };
        let device = node.device_mut();
        let sent = match out.to {
            To::Bound => {
                device
                    .send_bound_cluster_command(
                        out.endpoint,
                        out.cluster,
                        out.server_to_client,
                        out.command,
                        &out.payload,
                    )
                    .await
            }
            To::Cie { .. } | To::Coordinator => {
                let (ieee, endpoint) = match out.to {
                    To::Cie { ieee, endpoint } => (ieee, endpoint),
                    _ => (
                        u64::from_le_bytes(device.aps().aib().aps_trust_center_address),
                        CIE_ENDPOINT,
                    ),
                };
                device
                    .send_cluster_command_to(
                        ieee,
                        endpoint,
                        out.endpoint,
                        out.cluster,
                        out.server_to_client,
                        out.command,
                        &out.payload,
                    )
                    .await
            }
        };
        if let Err(error) = sent {
            log::warn!(
                "[ZOO] ep{} cluster {:#06x} command {:#04x}: {error:?}",
                out.endpoint,
                out.cluster,
                out.command
            );
        }
    }
}

/// Build MAC, device (one endpoint per zoo kind), stores, app and the IAS
/// enrolment store into static storage.
#[inline(never)]
fn compose(
    radio: efr32s2_hal::radio::RadioToken,
    flash: efr32s2_hal::flash::Efr32s2Flash,
) -> (&'static mut App, &'static mut IasStore) {
    let mac: Mac = Efr32s2RadioPhy::new(radio)
        .map_err(|error| log::error!("[ZOO] radio init failed: {error:?}"))
        .and_then(|phy| {
            phy.into_parent_mac()
                .map_err(|error| log::error!("[ZOO] MAC init failed: {error:?}"))
        })
        .unwrap_or_else(|()| halt());
    let ieee = mac.pib().extended_address();
    if ieee == [0; 8] || ieee == [0xFF; 8] {
        log::error!("[ZOO] no valid DEVINFO EUI-64");
        halt()
    }

    static SECURITY: StaticCell<stores::SecurityStore> = StaticCell::new();
    static PROFILE: StaticCell<Zoo> = StaticCell::new();
    static DEVICE: StaticCell<ZigbeeDevice<Mac, Router>> = StaticCell::new();
    static APP: StaticCell<App> = StaticCell::new();
    static GP_STORE: StaticCell<stores::GreenPowerStore> = StaticCell::new();
    static IAS: StaticCell<IasStore> = StaticCell::new();

    let zoo = PROFILE.init(Zoo::new(KINDS).unwrap_or_else(|error| {
        log::error!("[ZOO] composition: {error:?}");
        halt()
    }));
    let mut builder = ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .manufacturer(product::MANUFACTURER)
        .model(MODEL)
        .power_source(PowerSource::MainsSinglePhase)
        .channels(ChannelMask::ALL_2_4GHZ);
    for (ep, kind) in zoo.endpoints() {
        builder = builder.endpoint(ep, zoo.profile_id(), kind.device_id(), |e| {
            zoo.configure(ep, e)
        });
    }
    let device = builder.build_router_into(DEVICE.uninit());

    let (stores, opened) = stores::open(flash, product::ROLE_TAG).unwrap_or_else(|error| {
        log::error!("[ZOO] journals failed to open: {error:?}");
        halt()
    });
    match opened {
        Opened::Existing => log::info!("[ZOO] journals preserved"),
        Opened::Fresh => log::warn!("[ZOO] blank NV erased; fresh join required"),
        Opened::Foreign(page) => log::warn!(
            "[ZOO] foreign data at {:#010X}: NV erased; fresh join required",
            page.address
        ),
        Opened::RoleChanged => log::warn!("[ZOO] journal of another role: keys cleared"),
    }
    let stores::Stores {
        security,
        children,
        green_power,
        aps_tables,
        identity: _,
        settings,
    } = stores;
    let security = SECURITY.init(security);
    match device.reset_security_state_if_identity_changed(security, ieee) {
        Ok(true) => log::warn!("[ZOO] IEEE changed: network state cleared"),
        Ok(false) => {}
        Err(error) => {
            log::error!("[ZOO] identity guard failed: {error:?}");
            halt()
        }
    }
    let node = ZigbeeNode::new(device, security, zoo);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(children),
        PersistentApsTables::new(aps_tables),
        &ROUTER_POLICY,
        RouterParts::new(LogStatus::default(), ResetSupervisor, LogDiagnostics),
    )
    .unwrap_or_else(|error| {
        log::error!("[ZOO] invalid composition: {error:?}");
        halt()
    });
    app.set_green_power_store(GP_STORE.init(green_power));
    (APP.init(app), IAS.init(IasZonePersistence::new(settings)))
}

#[inline(never)]
fn log_summary(app: &App) {
    let device = app.node().device();
    let nwk = device.bdb().zdo().nwk();
    log::info!(
        "[ZOO] joined {} neighbours {} children {} routes {}",
        device.is_joined(),
        nwk.neighbor_table().len(),
        nwk.neighbor_table().children().count(),
        nwk.routing_table().len()
    );
}

#[derive(Default)]
struct LogStatus {
    last: Option<RouterStatus>,
}

impl StatusSink for LogStatus {
    fn set(&mut self, status: RouterStatus) {
        if self.last != Some(status) {
            self.last = Some(status);
            log::info!("[ZOO] status {status:?}");
        }
    }
}

struct LogDiagnostics;

impl Diagnostics for LogDiagnostics {
    fn record(&mut self, event: DiagnosticEvent) {
        match event {
            DiagnosticEvent::NetworkReady {
                short_address,
                channel,
                pan_id,
                ..
            } => log::info!(
                "[ZOO] router online: addr=0x{short_address:04X} ch={channel} pan=0x{pan_id:04X}"
            ),
            DiagnosticEvent::StartFailed { error } => {
                log::warn!("[ZOO] commissioning/resume failed: {error:?}")
            }
            DiagnosticEvent::StackEvent(StackEventSummary::DeviceAnnounced {
                short_address,
                ..
            }) => log::info!("[ZOO] device announce 0x{short_address:04X}"),
            DiagnosticEvent::Fatal(error) => log::error!("[ZOO] fatal: {error:?}"),
            other => log::info!("[ZOO] {other:?}"),
        }
    }
}

struct ResetSupervisor;

impl Supervisor for ResetSupervisor {
    fn heartbeat(&mut self) {}

    fn max_wait_ms(&self) -> Option<u32> {
        None
    }

    /// Only called after an unrecoverable router-app error.
    fn reset(&mut self) -> ! {
        host_flush();
        product::fatal::reset(Fatal::Application)
    }
}

fn fatal(parts: &mut Parts, error: RouterAppError) -> ! {
    parts.diagnostics.record(DiagnosticEvent::Fatal(error));
    parts.status.set(RouterStatus::Fault {
        archetype: ARCHETYPE,
    });
    parts.supervisor.reset()
}

/// A product fatal fault: log it, let the UART finish, then reset with the
/// cause recorded for the next boot.
fn platform_fatal(parts: &mut Parts, fault: Fatal) -> ! {
    log::error!("[ZOO] fatal: {fault:?}; controlled reset");
    parts.status.set(RouterStatus::Fault {
        archetype: ARCHETYPE,
    });
    host_flush();
    product::fatal::reset(fault)
}

const _: () = assert!(EFR32S2_ROUTER_PENDING_RX >= 4);

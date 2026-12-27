//! zigbee-rs ZRHP v1 network co-processor (composition root).
//!
//! Brings up the clock, the host transport (USB-Serial-JTAG, or UART with
//! DMA receive on the Thread Border Router board), the radio as a parent
//! MAC and the product's NV journals, composes the Trust Center
//! coordinator with them (`ncp_coordinator_app::setup`), then runs the NCP
//! loop (`ncp_coordinator_app::serve`): service the host link, run queued
//! stack operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`). This file keeps the chip-specific parts: the
//! peripherals, the boot checks, the radio diagnostics and the reset.
//!
//! The coordinator runs the Green Power combo (Proxy Basic, sink and
//! TempMaster; spec 7.11) with its tables in the `zbnv` GP journal; the
//! host selects the sink authority (`GP_SINK_CONFIG`).
//!
//! Logs go only to the ZRHP LOG endpoint: when USB-Serial-JTAG carries
//! ZRHP no console may share it (spec 11.2). A panic resets the chip.
//!
//! Before the stack is composed, the product platform reads the identity
//! item and runs the `otadata` boot check: a persisted IEEE override
//! (`SYS_SET_IEEE`, spec 9.4 rule 7) becomes `MacExtendedAddress` and the
//! active IEEE everywhere; an image on trial (`FW_ACTIVATE`, spec 7.9) must
//! get `FW_CONFIRM` within the trial window or is rolled back.
//!
//! This file is also the source of the ESP32-S31 image
//! (`examples/esp32s31-ncp`, feature `esp32s31`, esp-hal 1.2 train), which
//! differs only in its reset-cause names and its session-cookie source.

#![no_std]
#![no_main]

extern crate alloc;

esp_bootloader_esp_idf::esp_app_desc!();

use core::convert::Infallible;
use core::future::Future;
use core::mem::MaybeUninit;
use core::ops::ControlFlow;
use core::pin::Pin;
use core::task::{Context, Poll};

use embassy_time::{Duration, Instant, Timer};
use esp32_zigbee_devkit_product::executor::block_on;
use esp32_zigbee_ncp_product as product;
use ncp_coordinator_app::setup::{
    self, ComposeError, CoordinatorConfig, CoordinatorMac, CoordinatorParts, CoordinatorSlots,
    CoordinatorStores,
};
use ncp_coordinator_app::{
    LogRing, Ncp, NcpClock, NcpHooks, NcpIdentity, NcpLoop, PlatformRequest, RingLogger,
};
use product::flash_size::FlashVerdict;
use product::platform::{BootOutcome, EspPlatform, TrialPoll};
use product::stores;
use router_app::PersistentApsTables;
#[cfg(feature = "transport-uart")]
use static_cell::ConstStaticCell;
use static_cell::StaticCell;
use zigbee_mac::esp::EspRouterMac;
use zigbee_mac::{PibAttribute, PibValue};

type Mac = EspRouterMac<'static>;
/// The app lives in its own static storage, constructed in place; the port
/// only borrows it (no app-sized value ever crosses the stack).
type App = setup::AppOf<'static, Parts>;
type Port = setup::PortOf<'static, Parts>;
type Loop =
    NcpLoop<'static, LOG_RECORDS, product::host::Host, &'static mut App, EspPlatform, Clock>;

const LOG_RECORDS: usize = 16;
static LOG: LogRing<LOG_RECORDS> = LogRing::new();
static LOGGER: RingLogger<LOG_RECORDS, Clock> = RingLogger::new(&LOG);

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: product::MANUFACTURER,
    model: product::MODEL,
    policy: &product::POLICY,
};

/// Version word `0xMMmmrrrr` of this image (`FW_*` downgrade policy and
/// `FW_GET_SLOTS`), from the same `CARGO_PKG_VERSION` the app descriptor
/// and `SYS_GET_INFO.fw_version` carry.
const FW_VERSION: u32 = product::fw::parse_version(env!("CARGO_PKG_VERSION").as_bytes());

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    lab::panic(info);
    esp_hal::system::software_reset()
}

/// The embassy time base (SYSTIMER).
struct Clock;

impl NcpClock for Clock {
    fn now_us() -> u64 {
        Instant::now().as_micros()
    }
    fn now_ms() -> u32 {
        Instant::now().as_millis() as u32
    }
}

fn now_us() -> u64 {
    Instant::now().as_micros()
}

fn now_ms() -> u64 {
    Instant::now().as_millis()
}

fn halt() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/// `EVT_NCP_READY.reset_reason` from the chip's reset cause.
#[cfg(not(feature = "esp32s31"))]
fn reset_reason() -> u8 {
    use esp_hal::rtc_cntl::SocResetReason as R;
    match esp_hal::system::reset_reason() {
        Some(R::ChipPowerOn) => 1,
        Some(R::CoreSw | R::Cpu0Sw) => 2,
        // Debug-module (JTAG) and USB-Serial-JTAG DTR/RTS resets: host request.
        Some(R::CoreUsbUart | R::CoreUsbJtag) => 7,
        Some(
            R::CoreMwdt0
            | R::CoreMwdt1
            | R::CoreRtcWdt
            | R::Cpu0Mwdt0
            | R::Cpu0Mwdt1
            | R::Cpu0RtcWdt
            | R::SysRtcWdt
            | R::SysSuperWdt,
        ) => 3,
        Some(R::SysBrownOut) => 4,
        _ => 0,
    }
}

/// `EVT_NCP_READY.reset_reason` from the chip's reset cause: the ESP32-S31
/// names of esp-hal 1.2.3, mapped as on the H2/C6.
#[cfg(feature = "esp32s31")]
fn reset_reason() -> u8 {
    use esp_hal::rtc_cntl::SocResetReason as R;
    match esp_hal::system::reset_reason() {
        Some(R::ChipPowerOn) => 1,
        Some(R::CoreSw | R::CpuSw) => 2,
        // USB-Serial-JTAG DTR/RTS and USB-JTAG resets: host request.
        Some(R::CoreUsbUart | R::CoreUsbJtag) => 7,
        Some(
            R::CoreMwdt0
            | R::CoreMwdt1
            | R::CoreRwdt
            | R::CpuMwdt
            | R::CpuRwdt
            | R::SysRwdt
            | R::SysSuperWdt,
        ) => 3,
        Some(R::SysBrownOut) => 4,
        _ => 0,
    }
}

/// ESP32-S31 session cookie (spec 5.5): esp-hal 1.2.3 has no `TrngSource`
/// for the S31 and never starts its TRNG, so the generator is started with
/// zigbee-mac's ESP-IDF `rng_ll_enable` sequence (the radio does the same
/// later) and a word is taken once two in a row differ and it is not 0. A
/// generator that never varies is logged and its last word used (made
/// non-zero): the cookie then repeats across boots, and the radio's RNG
/// start-up test refuses formation and keys (fail-closed).
#[cfg(feature = "esp32s31")]
fn session_cookie() -> u32 {
    zigbee_mac::esp::enable_s31_trng();
    let rng = esp_hal::rng::Rng::new();
    let mut previous = rng.random();
    for _ in 0..64 {
        let word = rng.random();
        if word != previous && word != 0 {
            return word;
        }
        previous = word;
    }
    log::error!(
        "hardware RNG repeats 0x{:08x}: session cookie not random",
        previous
    );
    previous | 1
}

mod lab;

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    lab::boot();
    // zigbee-mac's esp-radio driver allocates its receive queue. The heap
    // lives in the RAM the 2nd-stage bootloader used (`dram2_seg`: H2
    // 0x4083EFD0..0x4084FEE0, C6 0x4086E610..0x4087E610), free once the app
    // runs, so the main stack keeps the room the GP combo's tables took
    // (`tools/esp32-ncp-stack-gate.py`). Not yet booted on hardware.
    esp_alloc::heap_allocator!(#[unsafe(link_section = ".dram2_uninit")] size: 32768);
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(log::LevelFilter::Info);
    esp32_zigbee_devkit_product::time_driver::init(peripherals.SYSTIMER);

    // Identity item and otadata boot check, before the radio and the
    // stack exist (the check may program otadata).
    static PLATFORM: StaticCell<EspPlatform> = StaticCell::new();
    let (platform, boot) = boot_platform();
    // The first boot of a new image reports `reset_reason` 5.
    let trial = matches!(boot, BootOutcome::Trial { .. });
    match boot {
        BootOutcome::RolledBack { slot } => {
            log::error!("unconfirmed image rolled back to slot {}", slot);
            esp_hal::system::software_reset()
        }
        BootOutcome::Trial { slot } => log::warn!("slot {} on trial: FW_CONFIRM required", slot),
        _ => {}
    }
    let platform = PLATFORM.init(platform);

    let verdict: FlashVerdict = product::flash::flash_verdict(&product::layout::ACTIVE);
    // Session cookie (spec 5.5: a new random one at every boot). Before the
    // radio runs, the RNG is only pseudo-random unless an entropy source
    // feeds it: the SAR ADC's noise while the cookie is drawn (the NCP has
    // no other use for the ADC or the RNG peripheral).
    #[cfg(feature = "esp32s31")]
    let cookie = session_cookie();
    #[cfg(not(feature = "esp32s31"))]
    let cookie = {
        let source = esp_hal::rng::TrngSource::new(peripherals.RNG, peripherals.ADC1);
        let cookie = loop {
            // `Trng` exists while the source does; the plain RNG otherwise.
            let value = match esp_hal::rng::Trng::try_new() {
                Ok(trng) => trng.random(),
                Err(_) => esp_hal::rng::Rng::new().random(),
            };
            if value != 0 {
                break value;
            }
        };
        drop(source);
        cookie
    };

    #[cfg(feature = "transport-usj")]
    let host = usj_host(peripherals.USB_DEVICE);
    #[cfg(feature = "transport-uart")]
    let host = uart_host(
        peripherals.UART0,
        peripherals.GPIO24,
        peripherals.GPIO23,
        #[cfg(feature = "rtscts-reserved-lines")]
        peripherals.GPIO4,
        #[cfg(feature = "rtscts-reserved-lines")]
        peripherals.GPIO5,
        // ZBBridge-PR2: RTS on GPIO11 (to S3 GPIO16), CTS on GPIO12.
        #[cfg(feature = "zbbridge-pr2")]
        peripherals.GPIO11,
        #[cfg(feature = "zbbridge-pr2")]
        peripherals.GPIO12,
        peripherals.UHCI0,
        peripherals.DMA_CH0,
    );

    let mut parts = Parts {
        radio: Some((peripherals.IEEE802154, peripherals.AES)),
        ieee_override: platform.boot_ieee_override(),
        factory_ieee: [0; 8],
    };
    let port = compose(&mut parts);
    // A journal pre-erase masks interrupts: only while the radio is idle.
    port.set_radio_idle_check(radio_idle);
    platform.set_factory_ieee(parts.factory_ieee);
    platform.attach_mac_counters(mac_counters);
    #[cfg(feature = "pta")]
    attach_pta(
        platform,
        peripherals.GPIO0,
        peripherals.GPIO1,
        peripherals.GPIO2,
        peripherals.GPIO3,
    );
    let identity = NcpIdentity {
        build_id: BUILD_ID,
        flash_size: verdict.reported_size(),
        reset_reason: if trial { 5 } else { reset_reason() },
        stack_allowed: verdict.stack_allowed(),
        ..NcpIdentity::coordinator(
            env!("CARGO_PKG_VERSION"),
            product::CHIP,
            product::BOARD_NAME,
            product::PRODUCT_NAME,
        )
    };
    log::info!(
        "{} {} on {}",
        product::MODEL,
        identity.fw_version,
        product::BOARD_NAME
    );
    if !verdict.stack_allowed() {
        log::error!(
            "partition table larger than the fitted flash: {:?}",
            verdict
        );
    }
    static NCP: StaticCell<Ncp<LOG_RECORDS>> = StaticCell::new();
    let ncp = setup::new_ncp(NCP.uninit(), identity, cookie, now_us());
    lab::stage(9);
    serve(NcpLoop::new(ncp, host, port, platform, &LOG))
}

/// Run the NCP loop. A separate frame: the root future (moved into the
/// executor) is not part of `main`'s frame under the composition steps.
#[inline(never)]
fn serve(ncp: Loop) -> ! {
    match block_on(ncp.run(&mut Hooks)) {}
}

/// The USB-Serial-JTAG host link in static storage (its own frame).
#[cfg(feature = "transport-usj")]
#[inline(never)]
fn usj_host(usb: esp_hal::peripherals::USB_DEVICE<'static>) -> &'static mut product::host::Host {
    static HOST: StaticCell<product::host::Host> = StaticCell::new();
    HOST.init(product::host::Host::new(usb).unwrap_or_else(|| halt()))
}

/// The UART host link with DMA receive in static storage (its own frame;
/// the DMA memory is a zero-initialized static, never a stack value).
#[cfg(feature = "transport-uart")]
#[inline(never)]
fn uart_host(
    uart0: esp_hal::peripherals::UART0<'static>,
    tx: esp_hal::peripherals::GPIO24<'static>,
    rx: esp_hal::peripherals::GPIO23<'static>,
    #[cfg(feature = "rtscts-reserved-lines")] rts: esp_hal::peripherals::GPIO4<'static>,
    #[cfg(feature = "rtscts-reserved-lines")] cts: esp_hal::peripherals::GPIO5<'static>,
    #[cfg(feature = "zbbridge-pr2")] rts: esp_hal::peripherals::GPIO11<'static>,
    #[cfg(feature = "zbbridge-pr2")] cts: esp_hal::peripherals::GPIO12<'static>,
    uhci: esp_hal::peripherals::UHCI0<'static>,
    dma: esp_hal::peripherals::DMA_CH0<'static>,
) -> &'static mut product::host::Host {
    use esp_serial_stream::uart::{LineConfig, UartDmaMemory, UartDmaStream, UartPort};
    let line = LineConfig {
        baud: product::transport::UART_DEFAULT_BAUD,
        flow_control: product::transport::UART_DEFAULT_FLOW,
    };
    let config = esp_hal::uart::Config::default().with_baudrate(line.baud);
    let uart = esp_thread_br_h2::thread_br_h2_uart(
        uart0,
        tx,
        rx,
        #[cfg(any(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
        rts,
        #[cfg(any(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
        cts,
        config,
    )
    .unwrap_or_else(|_| halt());
    static MEMORY: ConstStaticCell<UartDmaMemory> = ConstStaticCell::new(UartDmaMemory::new());
    let stream = UartDmaStream::new(uart, UartPort::Uart0, uhci, dma, 0, MEMORY.take(), line)
        .unwrap_or_else(|_| halt());
    static HOST: StaticCell<product::host::Host> = StaticCell::new();
    HOST.init(product::host::Host::new(stream))
}

/// The radio and the `zbnv` journals as the coordinator's parts.
struct Parts {
    radio: Option<(
        esp_hal::peripherals::IEEE802154<'static>,
        esp_hal::peripherals::AES<'static>,
    )>,
    /// The persisted identity item, applied before anything reads the
    /// MAC's extended address.
    ieee_override: Option<[u8; 8]>,
    /// The eFuse EUI-64 (written by [`radio_mac`]).
    factory_ieee: [u8; 8],
}

/// The security journal of another role image could not be cleared.
#[derive(Debug)]
struct RoleTagError;

impl CoordinatorParts for Parts {
    type Mac = Mac;
    type Security = stores::SecurityStore;
    type Children = stores::ChildStore;
    type TrustCenter = stores::TrustCenterStore;
    type ApsTables = PersistentApsTables<stores::ApsTableStore>;
    type GreenPower = stores::GreenPowerStore;
    type Error = RoleTagError;

    fn mac(&mut self) -> CoordinatorMac<Mac> {
        let Some((radio, aes)) = self.radio.take() else {
            halt()
        };
        radio_mac(radio, aes, self.ieee_override, &mut self.factory_ieee)
    }

    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<stores::SecurityStore>,
    ) -> Result<&'s mut stores::SecurityStore, RoleTagError> {
        Ok(slot.write(stores::security_store()))
    }

    /// Persisted keys/counters may never be resumed by another role image.
    fn check_security(&mut self, security: &mut stores::SecurityStore) -> Result<(), RoleTagError> {
        match security.select_role_tag(product::ROLE_TAG) {
            Ok(_) => Ok(()),
            Err(_) => Err(RoleTagError),
        }
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        stores::ChildStore,
        stores::TrustCenterStore,
        PersistentApsTables<stores::ApsTableStore>,
        stores::GreenPowerStore,
    > {
        CoordinatorStores {
            children: stores::child_store(),
            trust_center: stores::trust_center_store(),
            aps_tables: PersistentApsTables::new(stores::aps_table_store()),
            // GP combo: Proxy and Sink Tables in the `zbnv` GP journal.
            green_power: stores::green_power_store(),
        }
    }
}

/// Radio, stores, device and Trust Center coordinator in static storage,
/// each built in place in its own step (boot stack budget, see
/// `tools/esp32-ncp-stack-gate.py`, chain `boot`).
#[inline(never)]
fn compose(parts: &mut Parts) -> &'static mut Port {
    static PROFILE: StaticCell<setup::NcpProfile> = StaticCell::new();
    static DEVICE: StaticCell<zigbee_runtime::ZigbeeDevice<Mac, zigbee_runtime::role::Router>> =
        StaticCell::new();
    static SECURITY: StaticCell<stores::SecurityStore> = StaticCell::new();
    static APP: StaticCell<App> = StaticCell::new();
    static GP_STORE: StaticCell<stores::GreenPowerStore> = StaticCell::new();
    static PORT: StaticCell<Port> = StaticCell::new();
    let slots = CoordinatorSlots {
        profile: PROFILE.uninit(),
        device: DEVICE.uninit(),
        security: SECURITY.uninit(),
        app: APP.uninit(),
        green_power: GP_STORE.uninit(),
        port: PORT.uninit(),
    };
    match setup::compose(slots, parts, &CONFIG, Clock::now_ms) {
        Ok(port) => port,
        Err(error) => {
            if matches!(
                error,
                ComposeError::SecurityGuard(_) | ComposeError::Parts(RoleTagError)
            ) {
                log::error!("security journal guard failed");
            }
            halt()
        }
    }
}

/// The radio as a parent MAC with the AES engine and the IEEE override,
/// and the active IEEE. A separate frame: the PHY and MAC temporaries of
/// the conversion are released before the device is assembled.
#[inline(never)]
fn radio_mac(
    radio: esp_hal::peripherals::IEEE802154<'static>,
    aes: esp_hal::peripherals::AES<'static>,
    ieee_override: Option<[u8; 8]>,
    factory_ieee: &mut [u8; 8],
) -> CoordinatorMac<Mac> {
    let ieee802154 = esp_radio::ieee802154::Ieee802154::new(radio);
    let mut phy =
        zigbee_mac::esp::EspRadioPhy::new(ieee802154, esp_radio::ieee802154::Config::default());
    log::info!(
        "[RADIO] RSSI compensation {} dB",
        phy.rssi_compensation_db()
    );
    if phy.install_aes_engine(aes).is_err() {
        halt()
    }
    let Ok(mut mac) = phy.into_parent_mac() else {
        halt()
    };
    // The eFuse EUI-64, before the override replaces it.
    *factory_ieee = mac.pib().extended_address();
    if let Some(ieee) = ieee_override
        && mac
            .set_pib(
                PibAttribute::MacExtendedAddress,
                PibValue::ExtendedAddress(ieee),
            )
            .is_err()
    {
        halt()
    }
    // The active IEEE: the override, else the factory eFuse EUI-64.
    let ieee = mac.pib().extended_address();
    CoordinatorMac { mac, ieee }
}

/// The chip side of the NCP loop: radio and link diagnostics, the firmware
/// trial window, PTA, the reset.
struct Hooks;

impl NcpHooks<Loop> for Hooks {
    /// The chip resets instead of stopping the loop.
    type Stop = Infallible;

    /// The host transport's receive interrupt signals `host_wake` (the
    /// product's `host::Host` registers it with `esp-serial-stream`).
    const HOST_WAKE: bool = true;

    fn poll(&mut self, ncp: &mut Loop) -> ControlFlow<Infallible> {
        lab::tick(ncp.host);
        lab::stall(now_us());
        #[cfg(feature = "cpu-lab")]
        lab::cpu(now_us(), ncp.port.app().maintenance_counters().maintenance);
        radio_watch(now_us());
        radio_stats(now_us());
        phy_track_log(now_us());
        #[cfg(feature = "transport-uart")]
        uart_stats(now_us(), ncp.host);
        // Trial window without FW_CONFIRM: the previous image is selected
        // (or the next boot's check selects it); restart into it.
        if let TrialPoll::Expired { .. } = ncp.platform.poll_trial(now_ms()) {
            esp_hal::system::software_reset();
        }
        // PTA fails closed: a coexistence-library request the OS adapter
        // could not honour stops the arbiter until reboot (spec 11.5).
        #[cfg(feature = "pta")]
        ncp.platform.poll_coex();
        ControlFlow::Continue(())
    }

    async fn request(
        &mut self,
        _ncp: &mut Loop,
        request: PlatformRequest,
    ) -> ControlFlow<Infallible> {
        // Mode 1 (ROM download) is entered by the host through the USJ
        // DTR/RTS lines or the board's BOOT line; both modes reboot.
        let PlatformRequest::Reset { .. } = request;
        esp_hal::system::software_reset();
    }

    async fn idle(&mut self, max_us: u64) {
        Nap::new(max_us).await
    }
}

/// Sleep until a timer or any interrupt (USB/UART receive) wakes the CPU.
struct Nap {
    timer: Timer,
    polled: bool,
}

impl Nap {
    fn new(us: u64) -> Self {
        Self {
            timer: Timer::after(Duration::from_micros(us)),
            polled: false,
        }
    }
}

impl Future for Nap {
    type Output = ();
    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        if self.polled {
            return Poll::Ready(());
        }
        self.polled = true;
        match Pin::new(&mut self.timer).poll(cx) {
            Poll::Ready(()) => Poll::Ready(()),
            Poll::Pending => Poll::Pending,
        }
    }
}

/// Identity item and otadata boot check (its own frame: the FW engine and
/// the journals are large and must not be inlined into `main`).
#[inline(never)]
fn boot_platform() -> (EspPlatform, BootOutcome) {
    product::platform::boot(FW_VERSION, now_ms())
}

/// The Thread BR board's PTA lines, disabled until the host sets
/// `coex_enable` (spec 11.5).
#[cfg(feature = "pta")]
#[inline(never)]
fn attach_pta(
    platform: &mut EspPlatform,
    request: esp_hal::peripherals::GPIO0<'static>,
    grant: esp_hal::peripherals::GPIO1<'static>,
    priority: esp_hal::peripherals::GPIO2<'static>,
    tx_line: esp_hal::peripherals::GPIO3<'static>,
) {
    static PTA: StaticCell<product::pta::Pta<'static>> = StaticCell::new();
    platform.attach_coex(PTA.init(product::pta::Pta::new(request, grant, priority, tx_line)));
}

/// Reports a radio driver that stays out of "receiving, nothing pending"
/// (a stalled state machine refuses every transmission as busy) and the
/// stalled automatic ACKs the driver's watchdog left. State in statics, so
/// the root future does not carry it. Its own frame: the log formatting
/// stays out of the root future's poll frame (stack gate `serve` chain).
#[inline(never)]
/// The radio is receiving with no interrupt work pending: a journal
/// pre-erase (interrupts masked for ~30 ms) cannot cut an automatic ACK.
fn radio_idle() -> bool {
    let (state, events, _, _) = esp_radio::ieee802154::debug_state();
    state == 1 && events == 0
}

/// Parent radio counters once a minute when they changed (LOG endpoint):
/// children's Data Requests (polls), Frame Pending ACKs and transmissions.
/// Out of line: its formatting frame stays off the serve loop's stack.
#[inline(never)]
fn radio_stats(now_us: u64) {
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
    use portable_atomic::AtomicU64;
    const PERIOD_US: u64 = 60_000_000;
    static NEXT_US: AtomicU64 = AtomicU64::new(PERIOD_US);
    static LAST_POLLS: AtomicU32 = AtomicU32::new(0);
    static LAST_TX: AtomicU32 = AtomicU32::new(0);
    if now_us < NEXT_US.load(Relaxed) {
        return;
    }
    NEXT_US.store(now_us + PERIOD_US, Relaxed);
    let stats = zigbee_mac::esp::parent_stats();
    let polls = LAST_POLLS.swap(stats.data_requests, Relaxed) != stats.data_requests;
    let tx = LAST_TX.swap(stats.raw_tx, Relaxed) != stats.raw_tx;
    if polls || tx {
        log::info!(
            "[RADIO] data-req {} fp-acks {} tx {} acked-tx {} no-ack {} tx-err {}",
            stats.data_requests,
            stats.frame_pending_acks,
            stats.raw_tx,
            stats.acked_tx,
            stats.tx_no_ack,
            stats.tx_errors
        );
    }
}

/// PHY temperature tracking (ESP-IDF's 1 s PLL/TX-gain correction, see
/// `zigbee_mac::esp::phy_track_stats`) 60 s after boot and then every
/// 10 minutes (LOG endpoint): calls, deferrals (radio busy when due), the
/// last and longest call and the largest delay past the due time. Out of
/// line for the same reason as `radio_stats`.
#[inline(never)]
fn phy_track_log(now_us: u64) {
    use core::sync::atomic::Ordering::Relaxed;
    use portable_atomic::AtomicU64;
    const FIRST_US: u64 = 60_000_000;
    const PERIOD_US: u64 = 600_000_000;
    static NEXT_US: AtomicU64 = AtomicU64::new(FIRST_US);
    if now_us < NEXT_US.load(Relaxed) {
        return;
    }
    NEXT_US.store(now_us + PERIOD_US, Relaxed);
    let stats = zigbee_mac::esp::phy_track_stats();
    log::info!(
        "[RADIO] phy-track {} deferred {} last {} us max {} us late-max {} us",
        stats.tracks,
        stats.deferred,
        stats.last_us,
        stats.max_us,
        stats.max_late_us
    );
}

/// `DIAG_GET_COUNTERS` MAC group (`product::radio::MacCounters` order).
fn mac_counters() -> product::radio::MacCounters {
    let stats = zigbee_mac::esp::parent_stats();
    [
        stats.raw_tx,
        stats.acked_tx,
        stats.tx_no_ack,
        stats.tx_errors,
        stats.tx_deferred,
        stats.data_requests,
        stats.frame_pending_acks,
        esp_radio::ieee802154::tx_ack_recoveries(),
        stats.rx_dropped,
        stats.cca_busy,
        stats.cca_failed,
        stats.cca_gave_up,
    ]
}

/// Host UART counters once a minute when the receive side saw faults
/// (LOG endpoint): line errors (framing/parity/glitch) and overflows (FIFO
/// overflow or DMA restart: bytes lost). With RTS/CTS both stay 0.
#[cfg(feature = "transport-uart")]
#[inline(never)]
fn uart_stats(now_us: u64, host: &product::host::Host) {
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
    use portable_atomic::AtomicU64;
    const PERIOD_US: u64 = 60_000_000;
    static NEXT_US: AtomicU64 = AtomicU64::new(PERIOD_US);
    static LAST_FAULTS: AtomicU32 = AtomicU32::new(0);
    if now_us < NEXT_US.load(Relaxed) {
        return;
    }
    NEXT_US.store(now_us + PERIOD_US, Relaxed);
    let c = host.counters();
    let faults = c.rx_line_errors.wrapping_add(c.rx_overflow);
    if LAST_FAULTS.swap(faults, Relaxed) != faults {
        log::info!(
            "[UART] rx {} tx {} line-errors {} overflow {}",
            c.rx_bytes,
            c.tx_bytes,
            c.rx_line_errors,
            c.rx_overflow
        );
    }
}

#[inline(never)]
fn radio_watch(now_us: u64) {
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};
    use portable_atomic::AtomicU64;
    const STALL_US: u64 = 200_000;
    static SINCE_US: AtomicU64 = AtomicU64::new(0);
    static REPORTED: AtomicBool = AtomicBool::new(false);
    static RECOVERIES: AtomicU32 = AtomicU32::new(0);
    let recoveries = esp_radio::ieee802154::tx_ack_recoveries();
    if recoveries != RECOVERIES.swap(recoveries, Relaxed) {
        log::warn!(
            "[RADIO] the driver left a stall ({} since boot)",
            recoveries
        );
    }
    let state = esp_radio::ieee802154::debug_state();
    let (driver, events, _, _) = state;
    if driver == 1 && events == 0 {
        if REPORTED.swap(false, Relaxed) {
            log::warn!("[RADIO] receiving again: {:?}", state);
        }
        SINCE_US.store(0, Relaxed);
        return;
    }
    let since = match SINCE_US.load(Relaxed) {
        0 => {
            SINCE_US.store(now_us.max(1), Relaxed);
            now_us
        }
        since => since,
    };
    if !REPORTED.load(Relaxed) && now_us.saturating_sub(since) > STALL_US {
        REPORTED.store(true, Relaxed);
        log::error!(
            "[RADIO] stalled {} ms: (state, events, rx_state, queued) = {:?}",
            (now_us - since) / 1000,
            state
        );
    }
}

/// `SYS_GET_INFO.build_id`: the first 8 bytes of the source commit, which
/// the release workflow passes as `ZRHP_BUILD_ID` (16 hex digits); zero in
/// other builds.
const BUILD_ID: [u8; 8] = match option_env!("ZRHP_BUILD_ID") {
    Some(hex) => parse_build_id(hex.as_bytes()),
    None => [0; 8],
};

const fn parse_build_id(hex: &[u8]) -> [u8; 8] {
    const fn nibble(c: u8) -> u8 {
        match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            b'A'..=b'F' => c - b'A' + 10,
            _ => panic!("ZRHP_BUILD_ID: not a hex digit"),
        }
    }
    assert!(hex.len() == 16, "ZRHP_BUILD_ID: expected 16 hex digits");
    let mut id = [0; 8];
    let mut i = 0;
    while i < 8 {
        id[i] = nibble(hex[2 * i]) << 4 | nibble(hex[2 * i + 1]);
        i += 1;
    }
    id
}

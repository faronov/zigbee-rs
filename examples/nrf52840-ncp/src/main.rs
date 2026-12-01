//! zigbee-rs ZRHP v1 network co-processor for nRF52840 boards
//! (composition root): the nRF52840 DK over its J-Link VCOM (default) or
//! its "nRF USB" port (`dk-usb`), the Nordic PCA10059 dongle
//! (`pca10059`), the Makerdiary MDK dongle (`mdk-dongle`) and
//! nice!nano-compatible ProMicro boards (`promicro`), the dongles over USB
//! CDC-ACM.
//!
//! Brings up the clocks, the watchdog, the host transport
//! (`products/nrf52840-ncp` transport policy), the interrupt-driven radio
//! as a parent MAC with PAN-coordinator support and Nordic ECB AES, the
//! product's NV journals and the Trust Center coordinator with the Green
//! Power combo, then runs the NCP loop: service the host link, run queued
//! stack operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`).
//!
//! The host link carries only ZRHP: logs go to the ZRHP LOG endpoint. The
//! reset handler paints the main stack (cortex-m-rt `paint-stack`); the
//! boot log and `DIAG_GET_COUNTERS` (0x0709/0x070A) report how deep it was
//! used. A panic or a HardFault records its cause and resets
//! (`product::fatal`), so the next `EVT_NCP_READY` reports `reset_reason`
//! 6. `SYS_RESET` mode 1 reboots into the board's resident bootloader when
//! it has a software entry (`product::system`). `FW_*` is not built in:
//! images are installed by J-Link (DK), UF2 or nRF5 SDK DFU (dongles).

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
// The NCP service and Trust Center step futures nest deeply.
#![recursion_limit = "256"]

use embassy_executor::Spawner;
use embassy_nrf::interrupt::{self, InterruptExt, Priority};
use embassy_nrf::{bind_interrupts, peripherals, rng};
use embassy_time::{Duration, Instant, Ticker, Timer};
use ncp_coordinator_app::log_ring::level_code;
use ncp_coordinator_app::platform::{NcpPlatform, PaintedStack};
use ncp_coordinator_app::tc::TcPort;
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity, PlatformRequest};
use nrf52840_ncp_product as product;
use product::fatal::Fatal;
use product::platform::{NrfPlatform, RadioCounters};
use product::stores::{self, Opened};
use router_app::{
    NoDiagnostics, NoStatus, NoSupervisor, PersistentApsTables, PersistentChildren, RouterParts,
    TrustCenterCoordinatorApp,
};
use static_cell::StaticCell;
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_mac::nrf::{NrfEcbToken, NrfIsrRadioPhy, NrfRadioIrq};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::builder::DeviceBuilder;
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_types::ChannelMask;
use zigbee_zcl::DeviceId;
use zigbee_zcl::clusters::basic::PowerSource;

#[cfg(not(feature = "usb"))]
bind_interrupts!(struct Irqs {
    RADIO => NrfRadioIrq;
    RNG => rng::InterruptHandler<peripherals::RNG>;
    UARTE0 => product::uarte::HostUartIrq;
});

#[cfg(feature = "usb")]
bind_interrupts!(struct Irqs {
    RADIO => NrfRadioIrq;
    RNG => rng::InterruptHandler<peripherals::RNG>;
    USBD => embassy_nrf::usb::InterruptHandler<peripherals::USBD>;
    CLOCK_POWER => embassy_nrf::usb::vbus_detect::InterruptHandler;
});

// POWER keeps RAM-bank power settings across a soft reset: power every
// bank before cortex-m-rt initialises .data/.bss (as the nRF52840 router).
core::arch::global_asm!(
    ".section .text.__pre_init",
    ".global __pre_init",
    ".thumb_func",
    "__pre_init:",
    "ldr r0, =0x40000904",
    "mvn r1, #0",
    "str r1, [r0, #0x00]",
    "str r1, [r0, #0x10]",
    "str r1, [r0, #0x20]",
    "str r1, [r0, #0x30]",
    "str r1, [r0, #0x40]",
    "str r1, [r0, #0x50]",
    "str r1, [r0, #0x60]",
    "str r1, [r0, #0x70]",
    "str r1, [r0, #0x80]",
    "bx lr",
);

type Phy = radio::Phy;
type Mac = radio::Mac;
type Profile = DeviceProfile<RangeExtender>;
type App = TrustCenterCoordinatorApp<
    'static,
    Mac,
    stores::SecurityStore,
    Profile,
    stores::ChildStore,
    stores::TrustCenterStore,
    NoStatus,
    NoSupervisor,
    NoDiagnostics,
    router_app::NoObserver,
    PersistentApsTables<stores::ApsTableStore>,
>;
/// The app lives in its own static storage, constructed in place; the port
/// only borrows it.
type Port = TcPort<&'static mut App>;

#[cfg(not(feature = "usb"))]
type Host = product::transport::Host;
#[cfg(feature = "usb")]
type Host = product::usb::UsbHost;

/// Release board ID of this image (`tools/ncp-release/nrf_release.py`).
#[cfg(feature = "dk")]
const BOARD_ID: &str = "dk";
#[cfg(feature = "dk-usb")]
const BOARD_ID: &str = "dk-usb";
#[cfg(feature = "pca10059")]
const BOARD_ID: &str = "pca10059";
#[cfg(feature = "mdk-dongle")]
const BOARD_ID: &str = "mdk-dongle";
#[cfg(feature = "mdk-dongle-open")]
const BOARD_ID: &str = "mdk-dongle-open";
#[cfg(feature = "promicro")]
const BOARD_ID: &str = "promicro";

/// Image identity for the release tooling (version, build ID, board).
#[used]
#[unsafe(link_section = ".rodata.zrhp_image_info")]
static IMAGE_INFO: product::ImageInfo =
    product::ImageInfo::new(env!("CARGO_PKG_VERSION"), BOARD_ID);

const LOG_RECORDS: usize = 16;
static LOG: LogRing<LOG_RECORDS> = LogRing::new();

struct RingLogger;

impl log::Log for RingLogger {
    fn enabled(&self, metadata: &log::Metadata<'_>) -> bool {
        level_code(metadata.level()) <= LOG.level()
    }
    fn log(&self, record: &log::Record<'_>) {
        LOG.push(clock_ms(), level_code(record.level()), *record.args());
    }
    fn flush(&self) {}
}

static LOGGER: RingLogger = RingLogger;

fn clock_ms() -> u32 {
    Instant::now().as_millis() as u32
}

fn now_us() -> u64 {
    Instant::now().as_micros()
}

/// Stop: interrupts masked, the host sees no further frames. Used only for
/// boot failures the NCP cannot report (the LOG endpoint needs a session).
/// The watchdog, where it runs, then resets the chip.
fn halt() -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    product::fatal::reset(Fatal::Panic)
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_frame: &cortex_m_rt::ExceptionFrame) -> ! {
    product::fatal::reset(Fatal::HardFault)
}

/// Feed the watchdog while the executor runs (a busy-looping main task
/// starves this task and ends in a watchdog reset).
#[embassy_executor::task]
async fn watchdog() {
    let mut ticker = Ticker::every(Duration::from_millis(500));
    loop {
        product::system::feed_watchdog();
        ticker.next().await;
    }
}

#[cfg(feature = "usb")]
#[embassy_executor::task]
async fn usb_device(device: embassy_usb::UsbDevice<'static, product::usb::UsbDriver>) {
    product::usb::run_device(device).await
}

#[cfg(feature = "usb")]
#[embassy_executor::task]
async fn usb_rx(receiver: embassy_usb::class::cdc_acm::Receiver<'static, product::usb::UsbDriver>) {
    product::usb::pump_rx(receiver).await
}

#[cfg(feature = "usb")]
#[embassy_executor::task]
async fn usb_tx(sender: embassy_usb::class::cdc_acm::Sender<'static, product::usb::UsbDriver>) {
    product::usb::pump_tx(sender).await
}

fn radio_counters() -> RadioCounters {
    let counters = zigbee_mac::nrf::radio_counters();
    RadioCounters {
        tx_started: counters.tx_frames.wrapping_add(counters.tx_busy),
        tx_no_ack: counters.tx_no_ack,
        frame_pending_acks: counters.acks_frame_pending,
    }
}

fn clock_config() -> embassy_nrf::config::Config {
    let mut config = embassy_nrf::config::Config::default();
    // HFXO for the 802.15.4 radio; LFCLK synthesized from it (the
    // dongles fit no 32.768 kHz crystal; an NCP is mains powered).
    config.hfclk_source = embassy_nrf::config::HfclkSource::ExternalXtal;
    config.lfclk_source = embassy_nrf::config::LfclkSource::Synthesized;
    let (reg0, reg1) = product::system::DCDC;
    config.dcdc = embassy_nrf::config::DcdcConfig {
        reg0,
        reg0_voltage: None,
        reg1,
    };
    config.time_interrupt_priority = Priority::P2;
    config
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Keep the image identity record in the image.
    let _ = unsafe { core::ptr::read_volatile(&IMAGE_INFO.magic[0]) };
    let previous = product::fatal::take_previous();
    let resetreas = product::reset::take();
    #[cfg(feature = "promicro")]
    // SAFETY: first thing at boot, before any peripheral the S140 uses.
    if unsafe { product::board::disable_softdevice() } != 0 {
        halt()
    }
    let p = embassy_nrf::init(clock_config());
    // SAFETY: called once before anything logs.
    unsafe { log::set_logger_racy(&LOGGER) }.ok();
    log::set_max_level(log::LevelFilter::Info);
    // Before the journals open: a blank or foreign NV region is erased
    // page by page (the windows feed the watchdog between pages).
    let _watchdog = product::system::start_watchdog(p.WDT);
    spawner.must_spawn(watchdog());

    #[cfg(not(feature = "usb"))]
    let host = {
        let pins = product::board::vcom_pins(p.P0_06, p.P0_08, p.P0_05, p.P0_07);
        let line = product::transport::UART_DEFAULT;
        let uart = product::uarte::HostUart::new(
            p.UARTE0,
            p.TIMER1,
            p.PPI_CH0,
            Irqs,
            pins.txd,
            pins.rxd,
            pins.rts,
            pins.cts,
            product::uarte::LineConfig {
                baud: line.baud,
                flow_control: line.flow_control,
            },
        )
        .unwrap_or_else(|_| halt());
        product::transport::Host::new(uart)
    };
    let ieee_factory = NrfIsrRadioPhy::<peripherals::RNG>::read_ficr_ieee();
    #[cfg(feature = "usb")]
    let host = {
        use embassy_nrf::usb::Driver;
        use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
        let driver = Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));
        interrupt::USBD.set_priority(Priority::P3);
        interrupt::CLOCK_POWER.set_priority(Priority::P3);
        let parts = product::usb::build(
            driver,
            product::MODEL,
            product::usb::serial_number(ieee_factory),
        );
        spawner.must_spawn(usb_device(parts.device));
        spawner.must_spawn(usb_rx(parts.receiver));
        spawner.must_spawn(usb_tx(parts.sender));
        product::usb::UsbHost
    };
    static HOST: StaticCell<Host> = StaticCell::new();
    let host = HOST.init(host);

    let mut rng = rng::Rng::new(p.RNG, Irqs);
    interrupt::RNG.set_priority(Priority::P3);
    let cookie = loop {
        let mut bytes = [0u8; 4];
        rng.blocking_fill_bytes(&mut bytes);
        let value = u32::from_le_bytes(bytes);
        if value != 0 {
            break value;
        }
    };
    let phy = NrfIsrRadioPhy::new(
        p.RADIO, p.TIMER0, p.PPI_CH20, p.PPI_CH26, p.PPI_CH27, Irqs, rng,
    );
    let phy = with_fem!(phy, p);
    let (port, opened) = compose(phy, product::flash::Flash::new(p.NVMC));
    if let Some(fatal) = previous {
        log::error!("previous reset: fatal {:?}", fatal);
    }
    match opened {
        Opened::Existing => log::info!("NV journals preserved"),
        Opened::Fresh => log::warn!("blank NV (no valid journal): erased"),
        Opened::Foreign(page) => log::warn!(
            "foreign data at {:#010X} (first word {:#010X}): NV region erased",
            page.address,
            page.first_word
        ),
        Opened::RoleChanged => log::warn!("journal of another role: keys cleared"),
    }
    let ncp_identity = NcpIdentity {
        fw_version: env!("CARGO_PKG_VERSION"),
        build_id: product::BUILD_ID,
        chip: product::CHIP,
        chip_rev: chip_revision(),
        flash_size: product::layout::FLASH_SIZE,
        board: product::BOARD_NAME,
        product: product::PRODUCT_NAME,
        reset_reason: product::reset::zrhp_reset_reason(resetreas, previous.is_some()),
        key_export: true,
        max_children: zigbee_runtime::child_store::MAX_PERSISTED_CHILDREN as u32,
        max_tc_devices: zigbee_bdb::trust_center::MAX_TRUST_CENTER_DEVICES as u32,
        stack_allowed: true,
    };
    log::info!(
        "{} {} on {} (RESETREAS {:#X}), TX {} dBm, IEEE {:016X}",
        product::MODEL,
        ncp_identity.fw_version,
        product::BOARD_NAME,
        resetreas,
        product::platform::TX_POWER_DBM,
        u64::from_le_bytes(ieee_factory),
    );
    static NCP: StaticCell<Ncp<LOG_RECORDS>> = StaticCell::new();
    static PORT: StaticCell<Port> = StaticCell::new();
    let ncp = new_ncp(NCP.uninit(), ncp_identity, cookie);
    let platform = NrfPlatform::new(Some(radio_counters), Some(painted_stack()));
    if let Some(stack) = platform.stack_usage() {
        log::info!(
            "stack: {} of {} B used by the boot",
            stack.high_water,
            stack.size
        );
    }
    run(ncp, host, PORT.init(port), platform).await
}

/// The main stack cortex-m-rt painted at reset (`_stack_end` ..
/// `_stack_start`, above `.uninit`).
fn painted_stack() -> PaintedStack {
    unsafe extern "C" {
        static _stack_end: u32;
        static _stack_start: u32;
    }
    // SAFETY: the linker symbols bound the main stack, which the reset
    // handler painted (`paint-stack`) and which stays mapped SRAM.
    unsafe {
        PaintedStack::new(
            core::ptr::addr_of!(_stack_end),
            core::ptr::addr_of!(_stack_start),
        )
    }
}

/// `FICR.INFO.VARIANT` (e.g. "AAD0" = 0x41414430), low half: the build
/// code letter and digit.
fn chip_revision() -> u16 {
    const FICR_INFO_VARIANT: usize = 0x1000_0104;
    // SAFETY: read-only factory information register.
    let variant = unsafe { core::ptr::read_volatile(FICR_INFO_VARIANT as *const u32) };
    variant as u16
}

/// Radio, stores, device and Trust Center coordinator in static storage.
///
/// Each large object is constructed in its own non-inlined step, directly
/// in static storage where its constructor allows it, so no step's
/// temporaries stack on another's (boot stack budget:
/// `tools/nrf52840-ncp-stack-gate.args`).
#[inline(never)]
fn compose(phy: Phy, flash: product::flash::Flash) -> (Port, Opened) {
    static PROFILE: StaticCell<Profile> = StaticCell::new();
    let profile = PROFILE.init(DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::COMBINED_INTERFACE,
        RangeExtender,
    ));
    let (device, ieee) = compose_device(phy, profile);
    let (security, journals, opened) = compose_security(device, flash, ieee);
    let app = compose_app(ZigbeeNode::new(device, security, profile), journals);
    (TcPort::new(app, ieee, clock_ms), opened)
}

/// The coordinator device, built in place around the parent MAC, and its
/// IEEE address.
#[inline(never)]
fn compose_device(
    phy: Phy,
    profile: &Profile,
) -> (&'static mut ZigbeeDevice<Mac, Router>, [u8; 8]) {
    static DEVICE: StaticCell<ZigbeeDevice<Mac, Router>> = StaticCell::new();
    let mut ieee = [0; 8];
    let device = device_builder(phy, profile, &mut ieee).build_coordinator_into(DEVICE.uninit());
    (device, ieee)
}

/// The radio with hardware AES as a parent MAC. A separate frame: the PHY
/// and MAC temporaries are released before the device is assembled.
#[inline(never)]
fn radio_mac(mut phy: Phy) -> Mac {
    let Some(aes) = NrfEcbToken::take() else {
        halt()
    };
    // NWK/APS AES-128 on the ECB (startup known-answer tests).
    if radio::install_aes(&mut phy, aes).is_err() {
        halt()
    }
    phy.into_parent_mac().unwrap_or_else(|_| halt())
}

/// The configured device builder around the parent MAC; `ieee` receives
/// the MAC's IEEE address (FICR `DEVICEID`).
#[inline(never)]
fn device_builder(phy: Phy, profile: &Profile, ieee: &mut [u8; 8]) -> DeviceBuilder<Mac> {
    let mac = radio_mac(phy);
    *ieee = mac.pib().extended_address();
    if *ieee == [0; 8] || *ieee == [0xFF; 8] {
        halt()
    }
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .manufacturer(product::MANUFACTURER)
        .model(product::MODEL)
        .power_source(PowerSource::MainsSinglePhase)
        .channels(ChannelMask::ALL_2_4GHZ)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
}

/// The NV journals under the product's opening policy: the security
/// journal opened in its static storage and guarded against another
/// EUI-64, and the token for the other journals.
#[inline(never)]
fn compose_security(
    device: &mut ZigbeeDevice<Mac, Router>,
    flash: product::flash::Flash,
    ieee: [u8; 8],
) -> (&'static mut stores::SecurityStore, stores::Journals, Opened) {
    static SECURITY: StaticCell<stores::SecurityStore> = StaticCell::new();
    let (security, journals, opened) =
        stores::open(flash, product::ROLE_TAG, SECURITY.uninit()).unwrap_or_else(|_| halt());
    // Persisted keys/counters may never be resumed under another EUI-64.
    if device
        .reset_security_state_if_identity_changed(security, ieee)
        .is_err()
    {
        halt()
    }
    (security, journals, opened)
}

/// The Trust Center coordinator app, constructed in its static storage,
/// with the GP combo's journal.
#[inline(never)]
fn compose_app(
    node: ZigbeeNode<'static, Mac, stores::SecurityStore, Profile, Router>,
    journals: stores::Journals,
) -> &'static mut App {
    static APP: StaticCell<App> = StaticCell::new();
    let stores::JournalSet {
        trust_center,
        children,
        green_power,
        aps_tables,
    } = journals.open();
    let app = TrustCenterCoordinatorApp::new_with_aps_tables_into(
        APP.uninit(),
        node,
        PersistentChildren::new(children),
        PersistentApsTables::new(aps_tables),
        trust_center,
        &product::POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap_or_else(|_| halt());
    static GP_STORE: StaticCell<stores::GreenPowerStore> = StaticCell::new();
    app.set_green_power_store(GP_STORE.init(green_power));
    app
}

/// The NCP in static storage (its own frame).
#[inline(never)]
fn new_ncp(
    slot: &'static mut core::mem::MaybeUninit<Ncp<LOG_RECORDS>>,
    identity: NcpIdentity,
    cookie: u32,
) -> &'static mut Ncp<LOG_RECORDS> {
    Ncp::new_into(slot, identity, cookie, now_us())
}

async fn run(
    ncp: &mut Ncp<LOG_RECORDS>,
    host: &mut Host,
    port: &mut Port,
    mut platform: NrfPlatform,
) -> ! {
    loop {
        if let Some(PlatformRequest::Reset { mode }) =
            ncp.service_with(now_us(), host, port, &mut platform, &LOG)
        {
            // The response went out with the request; let it drain. USB:
            // the pump task needs the executor, so yield while waiting.
            let started = Instant::now();
            while !host.tx_idle() && started.elapsed().as_millis() < 50 {
                Timer::after_micros(200).await;
            }
            if mode == 1 {
                product::system::reboot_to_bootloader();
            }
            product::system::system_reset();
        }
        while ncp.drive_with(port, &mut platform, now_us).await {
            ncp.service_with(now_us(), host, port, &mut platform, &LOG);
        }
        let dropped = zigbee_runtime::host_passthrough::take_dropped();
        if dropped != 0 {
            ncp.note_indications_dropped(dropped);
        }
        if port.running() {
            // Bounded by the 2 ms receive slice of `product::POLICY`.
            if let Err(error) = port.step().await {
                log::error!("stack step failed: {:?}", error);
            }
        } else {
            // The host link's interrupts do not wake this task: poll it at
            // least every millisecond.
            let until = ncp
                .next_deadline()
                .map_or(1_000, |at| at.saturating_sub(now_us()));
            Timer::after_micros(until.clamp(100, 1_000)).await;
        }
    }
}

/// Radio and MAC types, with or without the AT2401C front end.
mod radio {
    use embassy_nrf::peripherals::RNG;
    use zigbee_mac::nrf::{NrfAesError, NrfEcbToken, NrfIsrRadioPhy};

    #[cfg(not(feature = "fem-at2401c"))]
    pub type Phy = NrfIsrRadioPhy<'static, RNG>;
    #[cfg(not(feature = "fem-at2401c"))]
    pub type Mac = zigbee_mac::nrf::NrfRouterMac<'static, RNG>;

    #[cfg(feature = "fem-at2401c")]
    pub type Phy = zigbee_mac::nrf::NrfFemPhy<'static, NrfIsrRadioPhy<'static, RNG>>;
    #[cfg(feature = "fem-at2401c")]
    pub type Mac = zigbee_mac::nrf::NrfFemRouterMac<'static, RNG>;

    #[cfg(not(feature = "fem-at2401c"))]
    pub fn install_aes(phy: &mut Phy, aes: NrfEcbToken) -> Result<(), NrfAesError> {
        phy.install_aes_engine(aes)
    }

    #[cfg(feature = "fem-at2401c")]
    pub fn install_aes(phy: &mut Phy, aes: NrfEcbToken) -> Result<(), NrfAesError> {
        phy.inner_mut().install_aes_engine(aes)
    }
}

/// Without a front end: the radio at the product's default output.
#[cfg(not(feature = "fem-at2401c"))]
macro_rules! with_fem {
    ($phy:ident, $p:ident) => {{
        $phy.with_default_tx_power(product::platform::TX_POWER_DBM)
            .unwrap_or_else(|_| halt())
    }};
}
#[cfg(not(feature = "fem-at2401c"))]
use with_fem;

#[cfg(feature = "fem-at2401c")]
mod fem;
#[cfg(feature = "fem-at2401c")]
use fem::with_fem;

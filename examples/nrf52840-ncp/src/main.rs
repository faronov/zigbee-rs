//! zigbee-rs ZRHP v1 network co-processor for nRF52840 boards
//! (composition root): the nRF52840 DK over its J-Link VCOM (default) or
//! its "nRF USB" port (`dk-usb`), the Geniatech GTW360 gateway over the
//! UART to its i.MX6ULL (`gtw360`; `gtw360-mcuboot` behind the MCUboot of
//! devbis/nrf-ncp), the Nordic PCA10059 dongle
//! (`pca10059`), the Makerdiary MDK dongle (`mdk-dongle`) and
//! nice!nano-compatible ProMicro boards (`promicro`), the dongles over USB
//! CDC-ACM.
//!
//! Brings up the clocks, the watchdog, the host transport
//! (`products/nrf52840-ncp` transport policy), the interrupt-driven radio
//! as a parent MAC with PAN-coordinator support and Nordic ECB AES and the
//! product's NV journals, composes the Trust Center coordinator with the
//! Green Power combo from them (`ncp_coordinator_app::setup`), then runs
//! the NCP loop (`ncp_coordinator_app::serve`): service the host link, run
//! queued stack operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`).
//!
//! The host link carries only ZRHP: logs go to the ZRHP LOG endpoint. The
//! reset handler paints the main stack (cortex-m-rt `paint-stack`); the
//! boot log and `DIAG_GET_COUNTERS` (0x0709/0x070A) report how deep it was
//! used. A panic or a HardFault records its cause and resets
//! (`product::fatal`), so the next `EVT_NCP_READY` reports `reset_reason`
//! 6. `SYS_RESET` mode 1 reboots into the board's resident bootloader when
//! it has a software entry (`product::system`). `FW_*` is not built in:
//! images are installed by J-Link (DK), SWD (GTW360), UF2 or nRF5 SDK DFU
//! (dongles). On the PCA10059 the LEDs show the NCP status and radio activity
//! (`product::status_led`; seen on a PCA10059).

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
// The NCP service and Trust Center step futures nest deeply.
#![recursion_limit = "256"]

use core::convert::Infallible;
use core::mem::MaybeUninit;
use core::ops::ControlFlow;
use embassy_executor::Spawner;
use embassy_nrf::interrupt::{self, InterruptExt, Priority};
use embassy_nrf::{bind_interrupts, peripherals, rng};

use embassy_time::{Duration, Instant, Ticker, Timer};
use ncp_coordinator_app::platform::{NcpPlatform, PaintedStack};
use ncp_coordinator_app::setup::{
    self, CoordinatorConfig, CoordinatorMac, CoordinatorParts, CoordinatorSlots, CoordinatorStores,
};
use ncp_coordinator_app::{
    LogRing, Ncp, NcpClock, NcpHooks, NcpIdentity, NcpLoop, PlatformRequest, RingLogger,
};
use nrf52840_ncp_product as product;
use product::fatal::Fatal;
use product::platform::{NrfPlatform, RadioCounters};
use product::stores::{self, Opened};
use router_app::PersistentApsTables;
use static_cell::StaticCell;
use zigbee_mac::nrf::{NrfEcbToken, NrfIsrRadioPhy, NrfRadioIrq};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::role::Router;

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

/// Behind MCUboot, which leaves VTOR at its own vector table: ours, before
/// anything can fault.
#[cfg(feature = "gtw360-mcuboot")]
macro_rules! pre_init_vtor {
    () => {
        "ldr r0, =0xE000ED08
         ldr r1, =__vector_table
         str r1, [r0]
         dsb
         isb"
    };
}
#[cfg(not(feature = "gtw360-mcuboot"))]
macro_rules! pre_init_vtor {
    () => {
        ""
    };
}

/// The end of `__pre_init`: with a front end, a tail call (no stack yet)
/// that drives its control lines low (`fem_lines_low`, `fem.rs`).
#[cfg(feature = "fem-at2401c")]
macro_rules! pre_init_tail {
    () => {
        "b fem_lines_low"
    };
}
#[cfg(not(feature = "fem-at2401c"))]
macro_rules! pre_init_tail {
    () => {
        "bx lr"
    };
}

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
    pre_init_vtor!(),
    pre_init_tail!(),
);

type Phy = radio::Phy;
type Mac = radio::Mac;
/// The app lives in its own static storage, constructed in place; the port
/// only borrows it.
type App = setup::AppOf<'static, Parts>;
type Port = setup::PortOf<'static, Parts>;
type Loop<'r> = NcpLoop<'r, LOG_RECORDS, Host, &'static mut App, NrfPlatform, Clock>;

#[cfg(not(feature = "usb"))]
type Host = product::transport::Host;
#[cfg(feature = "usb")]
type Host = product::usb::UsbHost;

/// Release board ID of this image (`tools/ncp-release/nrf_release.py`).
#[cfg(feature = "dk")]
const BOARD_ID: &str = "dk";
#[cfg(feature = "dk-usb")]
const BOARD_ID: &str = "dk-usb";
#[cfg(feature = "gtw360")]
const BOARD_ID: &str = "gtw360";
#[cfg(feature = "gtw360-mcuboot")]
const BOARD_ID: &str = "gtw360-mcuboot";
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
static LOGGER: RingLogger<LOG_RECORDS, Clock> = RingLogger::new(&LOG);

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: product::MANUFACTURER,
    model: product::MODEL,
    policy: &product::POLICY,
};

/// The embassy time base (RTC1).
struct Clock;

impl NcpClock for Clock {
    fn now_us() -> u64 {
        Instant::now().as_micros()
    }
    fn now_ms() -> u32 {
        Instant::now().as_millis() as u32
    }
}

/// Stop: interrupts masked, the host sees no further frames. Used only for
/// boot failures the NCP cannot report (the LOG endpoint needs a session).
/// The watchdog, where it runs, then resets the chip.
fn halt() -> ! {
    radio::shutdown();
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    radio::shutdown();
    product::fatal::reset(Fatal::Panic)
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_frame: &cortex_m_rt::ExceptionFrame) -> ! {
    radio::shutdown();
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
        frames: counters.rx_frames.wrapping_add(counters.tx_frames),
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
    #[cfg(feature = "gtw360-mcuboot")]
    // SAFETY: first thing in main; `__pre_init` has set VTOR.
    unsafe {
        product::mcuboot::take_over()
    };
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
        #[cfg(not(feature = "gtw360-board"))]
        let pins = product::board::vcom_pins(p.P0_06, p.P0_08, p.P0_05, p.P0_07);
        #[cfg(feature = "gtw360-board")]
        let pins = product::board::host_uart_pins(p.P0_14, p.P0_16);
        let line = product::transport::UART_DEFAULT;
        let uart = product::uarte::HostUart::new(
            p.UARTE0,
            p.TIMER1,
            p.PPI_CH0,
            Irqs,
            pins.into(),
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
    // The parts are scoped to the composition: they never live in the main
    // task's future.
    let (port, opened) = {
        let mut parts = Parts {
            phy: Some(phy),
            flash: Some(product::flash::Flash::new(p.NVMC)),
            journals: None,
            opened: Opened::Existing,
        };
        (compose(&mut parts), parts.opened)
    };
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
        build_id: product::BUILD_ID,
        chip_rev: chip_revision(),
        flash_size: product::layout::FLASH_SIZE,
        reset_reason: product::reset::zrhp_reset_reason(resetreas, previous.is_some()),
        ..NcpIdentity::coordinator(
            env!("CARGO_PKG_VERSION"),
            product::CHIP,
            product::BOARD_NAME,
            product::PRODUCT_NAME,
        )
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
    let ncp = setup::new_ncp(NCP.uninit(), ncp_identity, cookie, Clock::now_us());
    let mut platform = NrfPlatform::new(Some(radio_counters), Some(painted_stack()));
    if let Some(stack) = platform.stack_usage() {
        log::info!(
            "stack: {} of {} B used by the boot",
            stack.high_water,
            stack.size
        );
    }
    #[cfg(feature = "pca10059")]
    let leds = product::status_led::StatusLeds::new(p.P0_06, p.P0_08, p.P1_09, p.P0_12);
    #[cfg(not(feature = "pca10059"))]
    let leds = product::status_led::StatusLeds;
    let mut hooks = Hooks { leds };
    // Polled through a `dyn Future`: the loop's root future keeps a poll
    // function of its own (the stack gate's `serve` chain) instead of being
    // merged into the main task's.
    let serve = core::pin::pin!(NcpLoop::new(ncp, host, port, &mut platform, &LOG).run(&mut hooks));
    let serve: core::pin::Pin<&mut dyn core::future::Future<Output = core::convert::Infallible>> =
        serve;
    match serve.await {}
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

/// The radio and the NV journals as the coordinator's parts.
struct Parts {
    phy: Option<Phy>,
    flash: Option<product::flash::Flash>,
    /// The other journals, once the security journal is open.
    journals: Option<stores::Journals>,
    /// How the product's opening policy found the NV region.
    opened: Opened,
}

/// The NV journals could not be opened.
#[derive(Debug)]
struct JournalError;

impl CoordinatorParts for Parts {
    type Mac = Mac;
    type Security = stores::SecurityStore;
    type Children = stores::ChildStore;
    type TrustCenter = stores::TrustCenterStore;
    type ApsTables = PersistentApsTables<stores::ApsTableStore>;
    type GreenPower = stores::GreenPowerStore;
    type Error = JournalError;

    fn mac(&mut self) -> CoordinatorMac<Mac> {
        radio_mac(self.phy.take().unwrap_or_else(|| halt()))
    }

    /// The NV journals under the product's opening policy: the security
    /// journal opened in its slot, the token for the others kept.
    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<stores::SecurityStore>,
    ) -> Result<&'s mut stores::SecurityStore, JournalError> {
        let flash = self.flash.take().ok_or(JournalError)?;
        let (security, journals, opened) =
            stores::open(flash, product::ROLE_TAG, slot).map_err(|_| JournalError)?;
        self.journals = Some(journals);
        self.opened = opened;
        Ok(security)
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        stores::ChildStore,
        stores::TrustCenterStore,
        PersistentApsTables<stores::ApsTableStore>,
        stores::GreenPowerStore,
    > {
        let Some(journals) = self.journals.take() else {
            halt()
        };
        let stores::JournalSet {
            trust_center,
            children,
            green_power,
            aps_tables,
        } = journals.open();
        CoordinatorStores {
            children,
            trust_center,
            aps_tables: PersistentApsTables::new(aps_tables),
            green_power,
        }
    }
}

/// Radio, stores, device and Trust Center coordinator in static storage,
/// each built in place in its own step (boot stack budget:
/// `tools/nrf52840-ncp-stack-gate.args`, chain `boot`).
#[inline(never)]
fn compose(parts: &mut Parts) -> &'static mut Port {
    static PROFILE: StaticCell<setup::NcpProfile> = StaticCell::new();
    static DEVICE: StaticCell<ZigbeeDevice<Mac, Router>> = StaticCell::new();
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
    setup::compose(slots, parts, &CONFIG, Clock::now_ms).unwrap_or_else(|_| halt())
}

/// The radio with hardware AES as a parent MAC, and its IEEE address
/// (FICR `DEVICEID`). A separate frame: the PHY and MAC temporaries are
/// released before the device is assembled.
#[inline(never)]
fn radio_mac(mut phy: Phy) -> CoordinatorMac<Mac> {
    let Some(aes) = NrfEcbToken::take() else {
        halt()
    };
    // NWK/APS AES-128 on the ECB (startup known-answer tests).
    if radio::install_aes(&mut phy, aes).is_err() {
        halt()
    }
    let mac = phy.into_parent_mac().unwrap_or_else(|_| halt());
    let ieee = mac.pib().extended_address();
    CoordinatorMac { mac, ieee }
}

/// The chip side of the NCP loop: the reset (the watchdog is fed by its
/// own task) and the board's status light (`product::status_led`).
struct Hooks {
    leds: product::status_led::StatusLeds,
}

impl<'r> NcpHooks<Loop<'r>> for Hooks {
    /// The chip resets instead of stopping the loop.
    type Stop = Infallible;

    const STATUS: bool = product::status_led::ENABLED;

    fn poll(&mut self, _ncp: &mut Loop<'r>) -> ControlFlow<Infallible> {
        if product::status_led::ENABLED {
            self.leds.render(Clock::now_ms());
        }
        ControlFlow::Continue(())
    }

    fn status(&mut self, status: ncp_coordinator_app::NcpStatus) {
        self.leds.set_status(status);
    }

    fn radio_activity(&mut self) {
        self.leds.radio_activity();
    }

    async fn request(
        &mut self,
        ncp: &mut Loop<'r>,
        request: PlatformRequest,
    ) -> ControlFlow<Infallible> {
        let PlatformRequest::Reset { mode } = request;
        // The response went out with the request; let it drain. USB: the
        // pump task needs the executor, so yield while waiting.
        let started = Instant::now();
        while !ncp.host.tx_idle()
            && started.elapsed().as_millis() < product::transport::RESET_DRAIN_MS
        {
            Timer::after_micros(200).await;
        }
        radio::shutdown();
        if mode == 1 {
            product::system::reboot_to_bootloader();
        }
        product::system::system_reset();
    }

    async fn idle(&mut self, max_us: u64) {
        // The host link's interrupts do not wake this task: poll it at
        // least every millisecond.
        Timer::after_micros(max_us).await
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

    /// Before every reset and halt: the front end's PA and LNA off and the
    /// RADIO disabled, whatever it was doing. The radio is unusable
    /// afterwards.
    #[cfg(feature = "fem-at2401c")]
    pub fn shutdown() {
        cortex_m::interrupt::disable();
        zigbee_mac::nrf::nrf_fem_shutdown();
    }

    #[cfg(not(feature = "fem-at2401c"))]
    pub fn shutdown() {}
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

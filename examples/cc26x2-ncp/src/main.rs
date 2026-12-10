//! zigbee-rs ZRHP v1 network co-processor for CC2652P7 radios behind a
//! UART bridge: USB dongles and the RF-BM-2652P4I radio of HMG-01 Plus /
//! UZG-01 class gateways (composition root).
//!
//! Brings up trim and clocks, the host UART (the board's UART bridge,
//! `products/cc26x2-ncp` transport policy), the RF core as a parent MAC
//! with PAN-coordinator support and the product's NV journals, composes the
//! Trust Center coordinator with the Green Power combo from them
//! (`ncp_coordinator_app::setup`), then runs the NCP loop
//! (`ncp_coordinator_app::serve`): service the host link, run queued stack
//! operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`).
//!
//! The UART carries only ZRHP: logs go to the ZRHP LOG endpoint. A panic
//! or a fault resets the chip. Firmware updates go through the serial ROM
//! bootloader (CCFG backdoor kept enabled); `FW_*` is not built in. The
//! reset handler paints the main stack (cortex-m-rt `paint-stack`); the
//! boot log and `DIAG_GET_COUNTERS` (0x0709/0x070A) report how deep it was
//! used.

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
// The NCP service and Trust Center step futures nest deeply.
#![recursion_limit = "256"]

use cc26x2_dongle::BoardResources;
use cc26x2_hal::chip::Identity;
use cc26x2_hal::reset::{ResetSource, system_reset};
use cc26x2_ncp_product as product;
use core::convert::Infallible;
use core::mem::MaybeUninit;
use core::ops::ControlFlow;

use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use ncp_coordinator_app::platform::NcpPlatform;
use ncp_coordinator_app::setup::{
    self, CoordinatorConfig, CoordinatorMac, CoordinatorParts, CoordinatorSlots, CoordinatorStores,
};
use ncp_coordinator_app::{
    LogRing, NcpClock, NcpHooks, NcpIdentity, NcpLoop, PlatformRequest, RingLogger,
};
use product::platform::{Cc26x2Platform, PaintedStack};
use product::stores::{self, Opened};
use product::transport::Host;
use router_app::PersistentApsTables;
use static_cell::StaticCell;
use zigbee_mac::cc26x2::{Cc26x2RadioPhy, Cc26x2RouterMac};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::role::Router;

#[allow(unused_imports)]
use cc26x2_hal::vectors::__INTERRUPTS;

type Mac = Cc26x2RouterMac<{ product::TX_POWER_DBM }>;
/// The app lives in its own static storage, constructed in place; the port
/// only borrows it.
type App = setup::AppOf<'static, Parts>;
type Port = setup::PortOf<'static, Parts>;
type Loop<'r> = NcpLoop<'r, LOG_RECORDS, Host, &'static mut App, Cc26x2Platform, Clock>;

const LOG_RECORDS: usize = 16;
static LOG: LogRing<LOG_RECORDS> = LogRing::new();
static LOGGER: RingLogger<LOG_RECORDS, Clock> = RingLogger::new(&LOG);

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: product::MANUFACTURER,
    model: product::MODEL,
    policy: &product::POLICY,
};

/// The embassy time base (RTC).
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
fn halt() -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo<'_>) -> ! {
    system_reset()
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_frame: &cortex_m_rt::ExceptionFrame) -> ! {
    system_reset()
}

/// `EVT_NCP_READY.reset_reason` (spec 7.1) from `RESETCTL.RESET_SRC`. The
/// RESET pin of a USB dongle is the bridge's DTR/RTS circuit: a host
/// request.
fn reset_reason(source: ResetSource) -> u8 {
    match source {
        ResetSource::PowerOn => 1,
        ResetSource::SystemReset | ResetSource::WarmReset => 2,
        ResetSource::VddsLoss | ResetSource::VddrLoss => 4,
        ResetSource::ClockLoss => 6,
        ResetSource::Pin => 7,
    }
}

/// Resources after clocks and time are running.
struct Started {
    identity: Identity,
    host: Host,
    radio: cc26x2_dongle::BoardRadio,
    trng: cc26x2_hal::trng::TrngToken,
    crypto: cc26x2_hal::crypto::CryptoToken,
    flash: cc26x2_hal::flash::Flash,
}

/// Trim, time driver, XOSC_HF, LF clock and the host UART.
#[inline(never)]
fn start() -> Started {
    let trim = cc26x2_hal::setup::trim_device();
    let BoardResources {
        host_uart,
        radio,
        rtc,
        trng,
        crypto,
        flash,
    } = BoardResources::take().unwrap_or_else(|| halt());
    // SAFETY: called once before anything logs.
    unsafe { log::set_logger_racy(&LOGGER) }.ok();
    log::set_max_level(log::LevelFilter::Info);
    cc26x2_hal::time_driver::init(rtc);
    let identity = Identity::read();
    if trim.is_err() || cc26x2_hal::setup::start_xosc_hf().is_err() {
        halt()
    }
    // XOSC_LF, or RCOSC_LF when the crystal does not qualify in time.
    match cc26x2_hal::setup::start_lf_clock(cc26x2_hal::setup::XOSC_LF_TIMEOUT_MS) {
        Ok(lf) => log::info!("LF clock {:?}", lf),
        Err(_) => halt(),
    }
    let uart = host_uart
        .open(product::transport::UART_DEFAULT_BAUD)
        .unwrap_or_else(|_| halt());
    Started {
        identity,
        host: Host::new(uart),
        radio,
        trng,
        crypto,
        flash,
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // Keep the product CCFG in the image.
    let _ = unsafe { core::ptr::read_volatile(&product::ccfg::CCFG[0]) };
    let reset = ResetSource::read();
    let Started {
        identity,
        host,
        radio,
        trng,
        crypto,
        flash,
    } = start();
    static HOST: StaticCell<Host> = StaticCell::new();
    let host = HOST.init(host);

    let mut trng = cc26x2_hal::trng::Trng::new(trng).unwrap_or_else(|_| halt());
    let cookie = loop {
        let mut bytes = [0u8; 4];
        let _ = trng.fill(&mut bytes);
        let value = u32::from_le_bytes(bytes);
        if value != 0 {
            break value;
        }
    };
    // The parts are scoped to the composition: they never live in the main
    // task's future.
    let (port, opened) = {
        let mut parts = Parts {
            radio: Some((radio, trng, crypto)),
            eui64: identity.eui64,
            flash: Some(flash),
            journals: None,
            opened: Opened::Existing,
        };
        (compose(&mut parts), parts.opened)
    };
    match opened {
        Opened::Existing => log::info!("NV journals preserved"),
        Opened::Fresh => log::warn!("blank/foreign NV erased"),
        Opened::RoleChanged => log::warn!("journal of another role: keys cleared"),
    }
    let ncp_identity = NcpIdentity {
        chip_rev: u16::from(identity.pg_rev),
        flash_size: identity.flash_size as u32,
        reset_reason: reset_reason(reset),
        ..NcpIdentity::coordinator(
            env!("CARGO_PKG_VERSION"),
            product::CHIP,
            product::BOARD_NAME,
            product::PRODUCT_NAME,
        )
    };
    log::info!(
        "{} {} on {} ({:?})",
        product::MODEL,
        ncp_identity.fw_version,
        product::BOARD_NAME,
        reset
    );
    static NCP: StaticCell<ncp_coordinator_app::Ncp<LOG_RECORDS>> = StaticCell::new();
    let ncp = setup::new_ncp(NCP.uninit(), ncp_identity, cookie, Clock::now_us());
    let mut platform = Cc26x2Platform::new(Some(painted_stack()));
    if let Some(stack) = platform.stack_usage() {
        log::info!(
            "stack: {} of {} B used by the boot",
            stack.high_water,
            stack.size
        );
    }
    match NcpLoop::new(ncp, host, port, &mut platform, &LOG)
        .run(&mut Hooks)
        .await {}
}

/// The main stack cortex-m-rt painted at reset (`_stack_end` .. `_stack_start`).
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

/// The RF core, the CRYPTO engine and the NV journals as the coordinator's
/// parts.
struct Parts {
    radio: Option<(
        cc26x2_dongle::BoardRadio,
        cc26x2_hal::trng::Trng,
        cc26x2_hal::crypto::CryptoToken,
    )>,
    eui64: [u8; 8],
    flash: Option<cc26x2_hal::flash::Flash>,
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
        let Some((radio, trng, crypto)) = self.radio.take() else {
            halt()
        };
        radio_mac(radio, trng, crypto, self.eui64)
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

/// Radio, stores, device and Trust Center coordinator in static storage.
///
/// Each large object is constructed in place in its own non-inlined step
/// of the shared composition, so no step's temporaries stack on another's
/// and no app-sized value crosses the stack. The boot stack budget is
/// checked by `tools/esp32-ncp-stack-gate.py` with
/// `tools/cc26x2-ncp-stack-gate.args` (chain `boot`).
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

/// The radio as a parent MAC with the CRYPTO engine, and its IEEE address.
/// A separate frame: the PHY and MAC temporaries of the conversion are
/// released before the device is assembled.
#[inline(never)]
fn radio_mac(
    radio: cc26x2_dongle::BoardRadio,
    trng: cc26x2_hal::trng::Trng,
    crypto: cc26x2_hal::crypto::CryptoToken,
    eui64: [u8; 8],
) -> CoordinatorMac<Mac> {
    let radio = radio.init(product::TX_POWER_DBM).unwrap_or_else(|_| halt());
    let mut phy = Cc26x2RadioPhy::new(radio, trng, eui64).unwrap_or_else(|_| halt());
    // NWK/APS AES-128 on the CRYPTO engine (no software AES in the image).
    if phy.install_aes_engine(crypto).is_err() {
        halt()
    }
    let mac = phy.into_parent_mac().unwrap_or_else(|_| halt());
    let ieee = mac.pib().extended_address();
    CoordinatorMac { mac, ieee }
}

/// The chip side of the NCP loop: the reset.
struct Hooks;

impl<'r> NcpHooks<Loop<'r>> for Hooks {
    /// The chip resets instead of stopping the loop.
    type Stop = Infallible;

    async fn request(
        &mut self,
        _ncp: &mut Loop<'r>,
        request: PlatformRequest,
    ) -> ControlFlow<Infallible> {
        // Mode 1 (ROM bootloader) is entered by the host through the
        // bridge's DTR/RTS lines, or on a gateway by its ESP32 (BSL and
        // RESET GPIOs; CCFG backdoor DIO15); both modes reboot.
        let PlatformRequest::Reset { .. } = request;
        system_reset();
    }

    async fn idle(&mut self, max_us: u64) {
        // The UART receive interrupt does not wake this task: poll the
        // ring at least every millisecond.
        Timer::after_micros(max_us).await
    }
}

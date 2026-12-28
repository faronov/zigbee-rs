//! zigbee-rs ZRHP v1 network co-processor for EFR32MG24 boards
//! (composition root): the RF-BM-MG24B1 dev board (default), the SONOFF
//! Dongle-M (`--features sonoff-dongle-m`) or a BRD4187 radio board on a
//! BRD4001A WSTK (`--features wstk-brd4187`, host link on the WSTK VCOM).
//!
//! Brings up the HFXO, the SYSRTC time base and the host USART
//! (`products/efr32mg24` transport policy), the radio as a parent MAC
//! with PAN-coordinator support and the product's NV journals, composes the
//! Trust Center coordinator with the Green Power combo from them
//! (`ncp_coordinator_app::setup`), then runs the NCP loop
//! (`ncp_coordinator_app::serve`): service the host link, run queued stack
//! operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`).
//!
//! The UART carries only ZRHP: logs go to the ZRHP LOG endpoint. A panic,
//! a HardFault or a poisoned Secure Engine (the TRNG, the NCP's only
//! entropy source) ends in a reset that records its cause, so the next
//! `EVT_NCP_READY` reports `reset_reason` 6 (fatal) rather than 2, the
//! answer to a host `SYS_RESET` (`product::fatal`). The poisoned engine is
//! also logged, with a bounded window for the host to read it.
//! Firmware updates go through the resident Gecko bootloader: `SYS_RESET`
//! mode 1 reboots into it (GBL over XMODEM at 115 200); `FW_*` is not
//! built in.
//!
//! Status: ran on the BRD4187A (WSTK VCOM, 115 200) against `hubctl`. The
//! RF-BM-MG24B1 image uses the 10 dBm PA tables verified on an EK2703A and
//! has not run. The Dongle-M image uses the stock image's 38.4 MHz PHY
//! (`efr32s2-hal` `hfxo-38m4hz`) and is packaged for its stock Gecko
//! bootloader; it has not run on a unit (first HIL pending, see
//! `efr32s2-hal/src/radio/xg24.rs` and the platform guide).

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
// The NCP service and Trust Center step futures nest deeply.
#![recursion_limit = "256"]

use core::convert::Infallible;
use core::mem::MaybeUninit;
use core::ops::ControlFlow;

use efr32mg24_product as product;
use efr32s2_hal::reset::take_reset_cause;
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use ncp_coordinator_app::setup::{
    self, CoordinatorConfig, CoordinatorMac, CoordinatorParts, CoordinatorSlots, CoordinatorStores,
};
use ncp_coordinator_app::{
    LogRing, NcpClock, NcpHooks, NcpIdentity, NcpLoop, PlatformRequest, RingLogger,
};
use product::board::resources::BoardResources;
use product::fatal::Fatal;
use product::platform::Mg24Platform;
use product::stores::{self, Opened};
use product::transport::Host;
use router_app::PersistentApsTables;
use static_cell::StaticCell;
use zigbee_mac::efr32s2::{Efr32s2RadioPhy, Efr32s2RouterMac};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::role::Router;

#[allow(unused_imports)]
use efr32s2_hal::vectors::__INTERRUPTS;

type Mac = Efr32s2RouterMac<{ product::TX_POWER_DBM }>;
/// The app lives in its own static storage, constructed in place; the port
/// only borrows it.
type App = setup::AppOf<'static, Parts>;
type Port = setup::PortOf<'static, Parts>;
type Loop<'r> = NcpLoop<'r, LOG_RECORDS, Host, &'static mut App, Mg24Platform, Clock>;

/// ZRHP build record: `tools/efr32-gbl` patches the build ID into the
/// packaged image and its GBL metadata (spec 7.9, Gecko bootloader path).
#[used]
#[unsafe(link_section = ".rodata.zrhp_build_info")]
static BUILD_INFO: product::gecko::BuildInfo =
    product::gecko::BuildInfo::new(env!("CARGO_PKG_VERSION"));

const LOG_RECORDS: usize = 16;
static LOG: LogRing<LOG_RECORDS> = LogRing::new();
static LOGGER: RingLogger<LOG_RECORDS, Clock> = RingLogger::new(&LOG);
/// How long a fatal fault is served to the host before the reset.
const FATAL_REPORT_MS: u64 = 100;

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: product::MANUFACTURER,
    model: product::MODEL,
    policy: &product::POLICY,
};

/// The embassy time base (SYSRTC).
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
    product::fatal::reset(Fatal::Panic)
}

efr32s2_hal::stack_limit_and_hard_fault!(hard_fault);

extern "C" fn hard_fault(_pc: u32, _lr: u32) -> ! {
    product::fatal::reset(Fatal::HardFault)
}

/// Resources after clocks and time are running.
struct Started {
    host: Host,
    radio: efr32s2_hal::radio::RadioToken,
    flash: efr32s2_hal::flash::Efr32s2Flash,
}

/// HFXO, SYSRTC time driver and the host UART.
#[inline(never)]
fn start() -> Started {
    let BoardResources {
        clocks,
        host_uart,
        radio,
        rtcc,
        wdog: _,
        flash,
        ..
    } = BoardResources::take().unwrap_or_else(|| halt());
    // SAFETY: called once before anything logs.
    unsafe { log::set_logger_racy(&LOGGER) }.ok();
    log::set_max_level(log::LevelFilter::Info);
    if product::board::init_clocks(clocks).is_err() {
        halt()
    }
    // The TIMER0 time base must run before anything reads it (the session
    // cookie below); an unclocked TIMER0 read bus-faults (hardware-observed
    // on the BRD4187A: HardFault, fatal reset, boot loop).
    efr32s2_hal::delay::enable_cycle_counter();
    let rtcc = rtcc.start().unwrap_or_else(|_| halt());
    efr32s2_hal::time_driver::init(rtcc);
    // The journals sit at the top of 1536 KiB: refuse a smaller part.
    if efr32s2_hal::flash::device_flash_capacity() != product::layout::FLASH_SIZE as usize {
        halt()
    }
    let uart = host_uart
        .open(product::transport::UART_DEFAULT_BAUD)
        .unwrap_or_else(|_| halt());
    Started {
        host: Host::new(uart),
        radio,
        flash,
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // Keep the Gecko ApplicationProperties record in the image.
    let _ =
        unsafe { core::ptr::read_volatile(&product::gecko::APPLICATION_PROPERTIES.struct_version) };
    let (cause, _raw) = take_reset_cause();
    let previous = product::fatal::take_previous(cause);
    let Started { host, radio, flash } = start();
    static HOST: StaticCell<Host> = StaticCell::new();
    let host = HOST.init(host);
    if let Some(fatal) = previous {
        log::error!("previous reset: fatal {:?}", fatal);
    }

    let (ieee_factory, eui_source) = efr32s2_hal::devinfo::ieee_address();
    // What entropy there is without the SE TRNG (unproven on hardware,
    // and a boot-time failure would leave the NCP without a session): the
    // EUI-64 and the HFXO/LFRCO start-up timing, nearly the same on every
    // boot. Taken here, before the journals' work blurs the timing.
    let entropy = u32::from_le_bytes([
        ieee_factory[0],
        ieee_factory[1],
        ieee_factory[2],
        ieee_factory[3],
    ]) ^ efr32s2_hal::delay::cycles()
        ^ efr32s2_hal::rtcc::now().rotate_left(16);
    // The parts are scoped to the composition: they never live in the main
    // task's future.
    let (port, opened, mut identity) = {
        let mut parts = Parts {
            radio: Some(radio),
            flash: Some(flash),
            stores: None,
            identity: None,
            opened: Opened::Existing,
        };
        let port = compose(&mut parts);
        let Some(identity) = parts.identity.take() else {
            halt()
        };
        (port, parts.opened, identity)
    };
    // Session cookie (spec 5.5): the boot counter in the identity window
    // makes it change at every boot.
    let boot = ncp_coordinator_app::boot::draw(&mut identity, entropy);
    if boot.unrecorded {
        log::warn!("boot counter not recorded: session cookie from start-up timing only");
    }
    let cookie = boot.cookie;
    match opened {
        Opened::Existing => log::info!("NV journals preserved"),
        Opened::Fresh => log::warn!("blank NV (no valid journal): erased, identity kept"),
        Opened::Foreign(page) => log::warn!(
            "{} at {:#010X} (first word {:#010X}): NV window erased",
            if page.nvm3 {
                "NVM3 (stock EmberZNet)"
            } else {
                "foreign data"
            },
            page.address,
            page.first_word
        ),
        Opened::RoleChanged => log::warn!("journal of another role: keys cleared"),
    }
    let ncp_identity = NcpIdentity {
        build_id: BUILD_INFO.build_id(),
        flash_size: product::layout::FLASH_SIZE,
        reset_reason: product::fatal::zrhp_reset_reason(cause, previous),
        ..NcpIdentity::coordinator(
            env!("CARGO_PKG_VERSION"),
            product::CHIP,
            product::BOARD_NAME,
            product::PRODUCT_NAME,
        )
    };
    log::info!(
        "{} {} on {} ({:?}), boot {}",
        product::MODEL,
        ncp_identity.fw_version,
        product::BOARD_NAME,
        cause,
        boot.boots
    );
    // The first run on a new board reads the crystal tuning and identity
    // sources here (ZRHP LOG endpoint).
    let (ctune, ctune_source) = product::board::hfxo_ctune_with_source();
    log::info!(
        "HFXO {} Hz CTUNE {} ({:?}), TX {} dBm, IEEE {:016X} ({:?})",
        product::board::HCLK_HZ,
        ctune,
        ctune_source,
        product::TX_POWER_DBM,
        u64::from_le_bytes(ieee_factory),
        eui_source
    );
    static NCP: StaticCell<ncp_coordinator_app::Ncp<LOG_RECORDS>> = StaticCell::new();
    let ncp = setup::new_ncp(NCP.uninit(), ncp_identity, cookie, Clock::now_us());
    let mut platform = Mg24Platform::default();
    match NcpLoop::new(ncp, host, port, &mut platform, &LOG)
        .run(&mut Hooks)
        .await {}
}

/// The radio and the NV journals as the coordinator's parts.
struct Parts {
    radio: Option<efr32s2_hal::radio::RadioToken>,
    flash: Option<efr32s2_hal::flash::Efr32s2Flash>,
    /// The journals other than the security journal, once opened.
    stores: Option<JournalStores>,
    /// The boot counter (session cookie), read after the composition.
    identity: Option<stores::IdentityStore>,
    /// How the product's opening policy found the NV window.
    opened: Opened,
}

/// [`stores::Stores`] less the security and identity journals.
struct JournalStores {
    trust_center: stores::TrustCenterStore,
    children: stores::ChildStore,
    green_power: stores::GreenPowerStore,
    aps_tables: stores::ApsTableStore,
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
        let Some(radio) = self.radio.take() else {
            halt()
        };
        radio_mac(radio)
    }

    /// Every journal of this role under the product's opening policy; the
    /// security journal goes to its slot, the others wait in `stores`.
    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<stores::SecurityStore>,
    ) -> Result<&'s mut stores::SecurityStore, JournalError> {
        let flash = self.flash.take().ok_or(JournalError)?;
        let (stores, opened) = stores::open(flash, product::ROLE_TAG).map_err(|_| JournalError)?;
        let stores::Stores {
            security,
            trust_center,
            children,
            green_power,
            aps_tables,
            identity,
        } = stores;
        self.stores = Some(JournalStores {
            trust_center,
            children,
            green_power,
            aps_tables,
        });
        self.identity = Some(identity);
        self.opened = opened;
        Ok(slot.write(security))
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        stores::ChildStore,
        stores::TrustCenterStore,
        PersistentApsTables<stores::ApsTableStore>,
        stores::GreenPowerStore,
    > {
        let Some(JournalStores {
            trust_center,
            children,
            green_power,
            aps_tables,
        }) = self.stores.take()
        else {
            halt()
        };
        CoordinatorStores {
            children,
            trust_center,
            aps_tables: PersistentApsTables::new(aps_tables),
            green_power,
        }
    }
}

/// Radio, stores, device and Trust Center coordinator in static storage,
/// each built in place in its own step of the shared composition.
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

/// The radio as a parent MAC, and its IEEE address. Fails on an xG24 board
/// that names no crystal (`Unsupported`): the NCP stops.
#[inline(never)]
fn radio_mac(radio: efr32s2_hal::radio::RadioToken) -> CoordinatorMac<Mac> {
    let mac: Mac = Efr32s2RadioPhy::new(radio)
        .ok()
        .and_then(|phy| phy.into_parent_mac().ok())
        .unwrap_or_else(|| halt());
    let ieee = mac.pib().extended_address();
    CoordinatorMac { mac, ieee }
}

/// The chip side of the NCP loop: the Secure Engine check, the reset into
/// the application or the Gecko bootloader.
struct Hooks;

impl<'r> NcpHooks<Loop<'r>> for Hooks {
    /// The chip resets instead of stopping the loop.
    type Stop = Infallible;

    /// After every stack step: a poisoned Secure Engine never recovers
    /// without a reset, and the NCP cannot form or key a network without
    /// it.
    fn poll(&mut self, ncp: &mut Loop<'r>) -> ControlFlow<Infallible> {
        if let Err(fatal) = product::fatal::check_platform() {
            fatal_reset(ncp, fatal)
        }
        ControlFlow::Continue(())
    }

    async fn request(
        &mut self,
        ncp: &mut Loop<'r>,
        request: PlatformRequest,
    ) -> ControlFlow<Infallible> {
        let PlatformRequest::Reset { mode } = request;
        // The response went out with the request; let it drain.
        let drained = Instant::now();
        while !ncp.host.tx_idle() && drained.elapsed().as_millis() < 50 {}
        if mode == 1 {
            // Gecko bootloader (GBL over XMODEM at 115 200).
            efr32s2_hal::gecko_bootloader::reboot_to_bootloader();
        }
        efr32s2_hal::reset::system_reset();
    }

    async fn idle(&mut self, max_us: u64) {
        // The USART receive interrupt does not wake this task: poll the
        // ring at least every millisecond.
        Timer::after_micros(max_us).await
    }
}

/// Report `fatal` on the LOG endpoint, serve the host link for a bounded
/// window so a connected host can read it, then record it and reset.
/// Requests that arrive in the window die with the reset.
#[inline(never)]
fn fatal_reset(ncp: &mut Loop<'_>, fatal: Fatal) -> ! {
    log::error!("fatal: {:?}; controlled reset", fatal);
    let started = Instant::now();
    while started.elapsed().as_millis() < FATAL_REPORT_MS {
        let _ = ncp.service();
    }
    let drained = Instant::now();
    while !ncp.host.tx_idle() && drained.elapsed().as_millis() < 50 {}
    product::fatal::reset(fatal)
}

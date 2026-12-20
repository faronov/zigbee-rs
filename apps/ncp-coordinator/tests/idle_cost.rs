//! What an idle in-process NCP costs per second (issue #115): the composed
//! Trust Center coordinator (`setup::compose`, the security journal on a
//! RAM flash, as the hub's in-process NCP) behind the NCP loop
//! (`serve::NcpLoop`), network formed, nothing joined, nothing received.
//!
//! The mock MAC's clock moves only by the receive waits, so one simulated
//! second is the slices the loop waited plus nothing for the CPU: the pass
//! count per simulated second is the pass rate of a CPU that costs nothing,
//! the upper bound of the real one. The test counts, per idle second:
//!
//! * loop passes and stack steps;
//! * the stack's time-driven maintenance runs (the runtime tick, table
//!   aging, persistence checks; `router_app::MaintenanceCounters`);
//!
//! with and without a host transport that signals `host_wake`
//! (`NcpHooks::HOST_WAKE`), and asserts the bounds the loop must keep (the
//! regression guard). The
//! `#[ignore]`d `idle_cost_report` also measures the host CPU time per pass
//! (release build: `cargo test --release --test idle_cost -- --ignored
//! --nocapture`), a relative figure for comparing builds on one machine.

use std::cell::RefCell;
use std::convert::Infallible;
use std::mem::MaybeUninit;
use std::ops::ControlFlow;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use embedded_storage::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};
use ncp_coordinator_app::serve::{NcpClock, NcpHooks, NcpLoop};
use ncp_coordinator_app::setup::{
    self, AppOf, CoordinatorConfig, CoordinatorMac, CoordinatorParts, CoordinatorSlots,
    CoordinatorStores, NcpProfile, PortOf,
};
use ncp_coordinator_app::tc::TcApp;
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity, NcpPlatform, PlatformRequest};
use router_app::{PersistentApsTables, RouterPolicy};
use zigbee_mac::PlatformServices as _;
use zigbee_mac::mock::MockMac;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::aps_table_store::RamApsTableStore;
use zigbee_runtime::child_store::RamChildTableStore;
use zigbee_runtime::gp_store::RamGpProxyStore;
use zigbee_runtime::role::Router;
use zigbee_runtime::security_journal::SecurityStateJournal;
use zigbee_runtime::trust_center_store::RamTrustCenterDeviceStore;
use zigbee_zrhp::codec::{Bytes8, Rest};
use zigbee_zrhp::msg::ids;
use zigbee_zrhp::msg::network::NwkForm;
use zigbee_zrhp::msg::system::{SysEcho, SysNegotiateReq};

mod support;
use support::{Host, Pipe};

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];

/// The ESP32 NCP images' and the in-process hub's policy before #115:
/// 2 ms receive windows, maintenance after every window.
static BEFORE: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 2_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 0,
};

/// The NCP products' policy: 2 ms windows while the stack has work, the
/// time-driven maintenance every 250 ms while it idles.
static IDLE: RouterPolicy = RouterPolicy {
    idle_maintenance_ms: 250,
    ..BEFORE
};

/// NCP-loop time, kept equal to the mock MAC's clock by the hooks.
static NOW_US: AtomicU64 = AtomicU64::new(1_000);

struct SimClock;

impl NcpClock for SimClock {
    fn now_us() -> u64 {
        NOW_US.load(Ordering::Relaxed)
    }
}

/// A NOR flash in RAM (erased = 0xFF, writes only clear bits).
struct RamFlash(Vec<u8>);

#[derive(Debug)]
struct FlashError;

impl NorFlashError for FlashError {
    fn kind(&self) -> NorFlashErrorKind {
        NorFlashErrorKind::Other
    }
}

impl ErrorType for RamFlash {
    type Error = FlashError;
}

impl ReadNorFlash for RamFlash {
    const READ_SIZE: usize = 1;
    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), FlashError> {
        let start = offset as usize;
        let data = self.0.get(start..start + bytes.len()).ok_or(FlashError)?;
        bytes.copy_from_slice(data);
        Ok(())
    }
    fn capacity(&self) -> usize {
        self.0.len()
    }
}

impl NorFlash for RamFlash {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = 4096;
    fn erase(&mut self, from: u32, to: u32) -> Result<(), FlashError> {
        self.0
            .get_mut(from as usize..to as usize)
            .ok_or(FlashError)?
            .fill(0xFF);
        Ok(())
    }
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), FlashError> {
        let start = offset as usize;
        let data = self
            .0
            .get_mut(start..start + bytes.len())
            .ok_or(FlashError)?;
        for (cell, byte) in data.iter_mut().zip(bytes) {
            *cell &= byte;
        }
        Ok(())
    }
}

/// The hub's security journal geometry: two 16 KiB sectors.
const SECTOR: usize = 16 * 1024;
type Journal = SecurityStateJournal<RamFlash, SECTOR>;

struct Parts {
    policy: &'static RouterPolicy,
}

impl CoordinatorParts for Parts {
    type Mac = MockMac;
    type Security = Journal;
    type Children = RamChildTableStore;
    type TrustCenter = RamTrustCenterDeviceStore;
    type ApsTables = PersistentApsTables<RamApsTableStore>;
    type GreenPower = RamGpProxyStore;
    type Error = Infallible;

    fn mac(&mut self) -> CoordinatorMac<MockMac> {
        let mut mac = MockMac::new(IEEE);
        // Nothing is ever received: every wait runs its full slice.
        mac.set_rx_delay_us(u32::MAX);
        mac.add_energy(zigbee_mac::EdValue {
            channel: 15,
            energy: 10,
        });
        CoordinatorMac { mac, ieee: IEEE }
    }

    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<Journal>,
    ) -> Result<&'s mut Journal, Infallible> {
        let flash = RamFlash(vec![0xFF; 2 * SECTOR]);
        Ok(slot.write(Journal::new_with_sector_size(flash, 0, SECTOR as u32)))
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        RamChildTableStore,
        RamTrustCenterDeviceStore,
        PersistentApsTables<RamApsTableStore>,
        RamGpProxyStore,
    > {
        CoordinatorStores {
            children: RamChildTableStore::new(),
            trust_center: RamTrustCenterDeviceStore::new(),
            aps_tables: PersistentApsTables::new(RamApsTableStore::new()),
            green_power: RamGpProxyStore::new(),
        }
    }
}

struct Storage {
    profile: MaybeUninit<NcpProfile>,
    device: MaybeUninit<ZigbeeDevice<MockMac, Router>>,
    security: MaybeUninit<Journal>,
    app: MaybeUninit<AppOf<'static, Parts>>,
    green_power: MaybeUninit<RamGpProxyStore>,
    port: MaybeUninit<PortOf<'static, Parts>>,
    ncp: MaybeUninit<Ncp<8>>,
}

fn compose(
    policy: &'static RouterPolicy,
) -> (&'static mut PortOf<'static, Parts>, &'static mut Ncp<8>) {
    let storage: &'static mut Storage = Box::leak(Box::new(Storage {
        profile: MaybeUninit::uninit(),
        device: MaybeUninit::uninit(),
        security: MaybeUninit::uninit(),
        app: MaybeUninit::uninit(),
        green_power: MaybeUninit::uninit(),
        port: MaybeUninit::uninit(),
        ncp: MaybeUninit::uninit(),
    }));
    let slots = CoordinatorSlots {
        profile: &mut storage.profile,
        device: &mut storage.device,
        security: &mut storage.security,
        app: &mut storage.app,
        green_power: &mut storage.green_power,
        port: &mut storage.port,
    };
    let mut parts = Parts { policy };
    let config = CoordinatorConfig {
        manufacturer: "zigbee-rs",
        model: "idle-cost",
        policy: parts.policy,
    };
    let port = setup::compose(slots, &mut parts, &config, SimClock::now_ms)
        .unwrap_or_else(|_| panic!("composition failed"));
    let identity = NcpIdentity {
        flash_size: 4 * 1024 * 1024,
        reset_reason: 1,
        ..NcpIdentity::coordinator("test", 1, "pipe", "test")
    };
    let ncp = setup::new_ncp(&mut storage.ncp, identity, 0xC0FF_EE01, SimClock::now_us());
    (port, ncp)
}

#[derive(Default)]
struct TestPlatform;

impl NcpPlatform for TestPlatform {}

type Loop<'r, A> = NcpLoop<'r, 8, Pipe, A, TestPlatform, SimClock>;

/// The host lives in the hooks. Every pass the NCP clock follows the mock
/// MAC's (moved by the receive waits); a stopped stack's idle advances it.
/// `WAKE`: the transport signals `host_wake` (`NcpHooks::HOST_WAKE`).
struct Hooks<const WAKE: bool> {
    host: RefCell<Host>,
    passes: u64,
    /// `poll` signals `host_wake` once, as a reset request or host bytes
    /// arriving just after the hooks looked would.
    signal_in_poll: bool,
}

fn mac_now<A: TcApp>(lp: &Loop<'_, A>) -> u32 {
    lp.port.app().device().mac().monotonic_micros()
}

impl<'r, A: TcApp, const WAKE: bool> NcpHooks<Loop<'r, A>> for Hooks<WAKE> {
    type Stop = Infallible;

    const HOST_WAKE: bool = WAKE;

    fn poll(&mut self, lp: &mut Loop<'r, A>) -> ControlFlow<Infallible> {
        self.passes += 1;
        let now = u64::from(mac_now(lp)).max(NOW_US.load(Ordering::Relaxed));
        NOW_US.store(now, Ordering::Relaxed);
        self.host.get_mut().pump(now, lp.host);
        if core::mem::take(&mut self.signal_in_poll) {
            ncp_coordinator_app::host_wake::signal();
        }
        ControlFlow::Continue(())
    }

    async fn request(
        &mut self,
        _lp: &mut Loop<'r, A>,
        _r: PlatformRequest,
    ) -> ControlFlow<Infallible> {
        ControlFlow::Continue(())
    }

    async fn idle(&mut self, max_us: u64) {
        NOW_US.fetch_add(max_us, Ordering::Relaxed);
    }
}

async fn passes<A: TcApp, const W: bool>(lp: &mut Loop<'_, A>, hooks: &mut Hooks<W>, count: usize) {
    for _ in 0..count {
        let _ = lp.pass(hooks).await;
    }
}

/// Bring the host session up and form the network.
async fn bring_up_and_form<A: TcApp, const W: bool>(lp: &mut Loop<'_, A>, hooks: &mut Hooks<W>) {
    passes(lp, hooks, 8).await;
    let host = hooks.host.get_mut();
    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"idle"),
    });
    passes(lp, hooks, 8).await;
    assert_eq!(hooks.host.get_mut().response(negotiate).status(), 0);
    let form = hooks.host.get_mut().request(&NwkForm {
        channel_mask: 1 << 15,
        pan_id: 0xFFFF,
        ext_pan_id: [0; 8],
        network_key: [0; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    });
    passes(lp, hooks, 16).await;
    assert_eq!(hooks.host.get_mut().response(form).status(), 0);
    assert!(lp.port.running());
    // Settle: formation's own follow-up work (first ticks, announcements).
    passes(lp, hooks, 200).await;
}

/// One measured idle window.
#[derive(Debug)]
struct IdleWindow {
    simulated_us: u64,
    passes: u64,
    maintenance: router_app::MaintenanceCounters,
    host_ns: u128,
}

impl IdleWindow {
    fn per_second(&self, count: u64) -> f64 {
        count as f64 * 1e6 / self.simulated_us as f64
    }
}

/// Run the loop idle for `seconds` simulated seconds.
async fn idle<A: TcApp, const W: bool>(
    lp: &mut Loop<'_, A>,
    hooks: &mut Hooks<W>,
    seconds: u32,
) -> IdleWindow {
    let start_us = u64::from(mac_now(lp));
    let start_passes = hooks.passes;
    let start = lp.port.app().maintenance_counters();
    let started = Instant::now();
    while u64::from(mac_now(lp)) - start_us < u64::from(seconds) * 1_000_000 {
        let _ = lp.pass(hooks).await;
    }
    let host_ns = started.elapsed().as_nanos();
    IdleWindow {
        simulated_us: u64::from(mac_now(lp)) - start_us,
        passes: hooks.passes - start_passes,
        maintenance: lp.port.app().maintenance_counters().since(&start),
        host_ns,
    }
}

/// The clock and `host_wake` are process-wide: one measurement at a time.
static SERIAL: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn measure<const WAKE: bool>(policy: &'static RouterPolicy, seconds: u32) -> IdleWindow {
    let _serial = SERIAL
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    // A new composition's mock MAC starts at 0; so does the loop's clock.
    NOW_US.store(0, Ordering::Relaxed);
    let (port, ncp) = compose(policy);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform;
    let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = Hooks::<WAKE> {
        host: RefCell::new(Host::new(SimClock::now_us())),
        passes: 0,
        signal_in_poll: false,
    };
    pollster::block_on(async {
        bring_up_and_form(&mut lp, &mut hooks).await;
        let window = idle(&mut lp, &mut hooks, seconds).await;
        // The host link still answers at once after the idle window.
        let echo = hooks.host.get_mut().request(&SysEcho {
            data: Rest(b"ping"),
        });
        passes(&mut lp, &mut hooks, 4).await;
        assert_eq!(hooks.host.get_mut().response(echo).payload, b"\x00ping");
        window
    })
}

/// Idle, the stack's time-driven maintenance runs once per 250 ms (plus the
/// receive window of the step that runs it), not after every window.
fn assert_idle(window: &IdleWindow, max_passes: f64) {
    let maintenance = window.per_second(u64::from(window.maintenance.maintenance));
    assert!(
        (3.7..=4.1).contains(&maintenance),
        "{maintenance:.1} maintenance runs/s idle ({window:?})"
    );
    let passes = window.per_second(window.passes);
    assert!(passes <= max_passes, "{passes:.0} passes/s ({window:?})");
    assert_eq!(window.passes, u64::from(window.maintenance.steps));
}

/// Without a host wake-up the loop still services the host every 2 ms.
#[test]
fn idle_maintenance_is_rate_limited_without_a_host_wake_up() {
    let window = measure::<false>(&IDLE, 10);
    assert_idle(&window, 1e6 / 2_000.0 + 5.0);
    assert!(window.per_second(window.passes) >= 450.0, "{window:?}");
}

/// With one, an idle window lasts until the next maintenance or the host
/// link's next deadline (its 500 ms keepalive): a handful of passes a
/// second.
#[test]
fn idle_windows_end_at_the_maintenance_with_a_host_wake_up() {
    let window = measure::<true>(&IDLE, 10);
    assert_idle(&window, 10.0);
}

/// A formed, idle loop with a host transport that signals `host_wake`,
/// handed to `test` (the composition is leaked, as in [`measure`]).
fn with_idle_loop(
    test: impl FnOnce(&mut Loop<'_, &'static mut AppOf<'static, Parts>>, &mut Hooks<true>),
) {
    let _serial = SERIAL
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    NOW_US.store(0, Ordering::Relaxed);
    let (port, ncp) = compose(&IDLE);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform;
    let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = Hooks::<true> {
        host: RefCell::new(Host::new(SimClock::now_us())),
        passes: 0,
        signal_in_poll: false,
    };
    pollster::block_on(async {
        bring_up_and_form(&mut lp, &mut hooks).await;
        idle(&mut lp, &mut hooks, 2).await;
    });
    test(&mut lp, &mut hooks);
}

/// An unsolicited frame (an event: no host bytes come in to wake the
/// loop) that the transport took only in part (USB-Serial-JTAG takes 64
/// bytes per write; here 4): nothing signals when it can take more, so the
/// loop keeps servicing the link every `HOST_POLL_US` until the frame is
/// out, instead of idling until the link's retransmission deadline.
#[test]
fn a_frame_the_transport_took_in_part_is_finished_without_waiting() {
    use ncp_coordinator_app::port::CoordinatorPort as _;
    with_idle_loop(|lp, hooks| {
        lp.host.write_limit = Some(4);
        pollster::block_on(lp.port.permit_join(30, 0x0000)).unwrap();
        let start = mac_now(lp);
        // When the pass that wrote the frame's last bytes started (its own
        // receive window follows the write).
        let mut took = None;
        for _ in 0..200 {
            let pass_start = mac_now(lp).wrapping_sub(start);
            let _ = pollster::block_on(lp.pass(hooks));
            hooks.host.get_mut().pump(SimClock::now_us(), lp.host);
            if hooks
                .host
                .get_mut()
                .event(ids::EVT_PERMIT_JOIN_STATE)
                .is_some()
            {
                took = Some(pass_start);
                break;
            }
        }
        let took = took.expect("never delivered");
        assert!(took <= 15_000, "written out after {took} us");
    });
}

/// A wake-up signalled while the hooks run (a reset request just after
/// they looked for one) survives into the pass's receive window, which it
/// ends: the loop clears `host_wake` before the hooks and the transport,
/// not after them. (The mock MAC's wait completes at once, so the signal
/// is still pending after the pass.)
#[test]
fn a_wake_up_during_the_hooks_reaches_the_coming_window() {
    with_idle_loop(|lp, hooks| {
        hooks.signal_in_poll = true;
        let _ = pollster::block_on(lp.pass(hooks));
        assert!(
            ncp_coordinator_app::host_wake::pending(),
            "the wake-up was cleared after the hooks signalled it"
        );
        // The next pass clears it before anything looks.
        let _ = pollster::block_on(lp.pass(hooks));
        assert!(!ncp_coordinator_app::host_wake::pending());
    });
}

/// One measurement: [`measure`] with or without a host wake-up.
type Measure = fn(&'static RouterPolicy, u32) -> IdleWindow;

/// `cargo test --release --test idle_cost -- --ignored --nocapture`
#[test]
#[ignore = "benchmark report"]
fn idle_cost_report() {
    println!(
        "{:>9} {:>8} {:>5} {:>9} {:>9} {:>9} {:>12} {:>14}",
        "slice_us",
        "idle_ms",
        "wake",
        "passes/s",
        "steps/s",
        "maint/s",
        "host_us/pass",
        "host_ms/idle_s"
    );
    let runs: [(&RouterPolicy, bool, Measure); 3] = [
        (&BEFORE, false, measure::<false>),
        (&IDLE, false, measure::<false>),
        (&IDLE, true, measure::<true>),
    ];
    for (policy, wake, run) in runs {
        let window = run(policy, 60);
        let passes_s = window.per_second(window.passes);
        let steps_s = window.per_second(u64::from(window.maintenance.steps));
        let maint_s = window.per_second(u64::from(window.maintenance.maintenance));
        let per_pass_us = window.host_ns as f64 / 1e3 / window.passes as f64;
        let per_idle_s_ms = window.host_ns as f64 / 1e6 / (window.simulated_us as f64 / 1e6);
        println!(
            "{:>9} {:>8} {:>5} {:>9.1} {:>9.1} {:>9.2} {:>12.2} {:>14.2}",
            policy.max_receive_slice_us,
            policy.idle_maintenance_ms,
            wake,
            passes_s,
            steps_s,
            maint_s,
            per_pass_us,
            per_idle_s_ms
        );
    }
}

#[test]
#[ignore = "profiling aid"]
fn idle_profile_loop() {
    for _ in 0..8 {
        let window = measure::<false>(&IDLE, 4_000);
        println!("{window:?}");
    }
}

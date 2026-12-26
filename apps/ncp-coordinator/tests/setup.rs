//! The reusable NCP setup (`setup::compose`, `setup::compose_scoped`) and
//! loop (`serve::NcpLoop`) composed in process: the Trust Center
//! coordinator on a mock MAC with RAM stores in caller-owned slots, the NCP
//! loop with test hooks, and the zigbee-zrhp host link on the other end of
//! an in-memory pipe (no serial link), as a hub that runs the NCP in its
//! own firmware composes it. The scoped form is torn down after each
//! session (and after every failed composition) and composed again in the
//! same slots; drop-tracking store wrappers prove nothing leaks or drops
//! twice. The test hooks opt into status indication and record what the
//! loop reports.

use std::cell::Cell;
use std::mem::MaybeUninit;
use std::ops::ControlFlow;
use std::sync::Arc;
use std::sync::atomic::{AtomicIsize, Ordering};

use ncp_coordinator_app::platform::{FwBegin, FwImage, PlatformError};
use ncp_coordinator_app::serve::{NcpClock, NcpHooks, NcpLoop};
use ncp_coordinator_app::setup::{
    self, AppOf, ComposeError, CoordinatorConfig, CoordinatorMac, CoordinatorParts,
    CoordinatorSlots, CoordinatorStores, NcpProfile, PortOf,
};
use ncp_coordinator_app::tc::{TcApp, TcPort};
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity, NcpPlatform, NcpStatus, PlatformRequest};
use router_app::{PersistentApsTables, RouterPolicy};
use zigbee_mac::mock::MockMac;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::aps_table_store::RamApsTableStore;
use zigbee_runtime::child_store::{
    ChildStoreError, ChildTableStore, PersistentChildTable, RamChildTableStore,
};
use zigbee_runtime::gp_store::{
    GpProxyStore, GpStoreError, PersistentGpProxyTable, RamGpProxyStore,
};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::{
    PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore,
    ReplayCounterTombstone, SecurityStateStore, SecurityStoreError,
};
use zigbee_runtime::trust_center_store::RamTrustCenterDeviceStore;
use zigbee_zrhp::codec::{Bytes8, Rest};
use zigbee_zrhp::msg::backup::{BkpRestoreAbort, BkpRestoreBegin, BkpRestoreBeginRsp};
use zigbee_zrhp::msg::firmware::FwBegin as FwBeginReq;
use zigbee_zrhp::msg::ids;
use zigbee_zrhp::msg::network::{EvtNetworkState, NwkForm, NwkPermitJoin};
use zigbee_zrhp::msg::system::{
    EvtFatal, EvtNcpReady, EvtStackFailing, SysEcho, SysNegotiateReq, SysReset,
};
use zigbee_zrhp::types::Endpoint;

mod support;
use support::{Host, Pipe};

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000,
    join_retry_initial_ms: 10,
    join_retry_max_ms: 100,
    secure_rejoin_failure_limit: 2,
    idle_maintenance_ms: 250,
};

/// Refused by the coordinator app (`RouterAppError::InvalidPolicy`).
static INVALID_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 0,
    join_retry_initial_ms: 0,
    join_retry_max_ms: 0,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 250,
};

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: "zigbee-rs",
    model: "test-ncp",
    policy: &POLICY,
};

thread_local! {
    /// Simulated time, advanced by the test hooks. Each test has its own: they
    /// run in parallel, on a thread each.
    static NOW_US: Cell<u64> = const { Cell::new(1_000) };
}

fn advance(us: u64) -> u64 {
    NOW_US.set(NOW_US.get() + us);
    NOW_US.get()
}

struct SimClock;

impl NcpClock for SimClock {
    fn now_us() -> u64 {
        NOW_US.get()
    }
}

/// Counts the live values of the tracked stores of one test.
#[derive(Clone, Default)]
struct Live(Arc<AtomicIsize>);

impl Live {
    fn count(&self) -> isize {
        self.0.load(Ordering::SeqCst)
    }
}

/// A store that counts itself in `Live` while it exists.
struct Tracked<S> {
    inner: S,
    live: Live,
    /// `load` fails (the security journal guard then fails).
    fail_load: bool,
}

impl<S> Tracked<S> {
    fn new(inner: S, live: &Live) -> Self {
        live.0.fetch_add(1, Ordering::SeqCst);
        Self {
            inner,
            live: live.clone(),
            fail_load: false,
        }
    }
}

impl<S> Drop for Tracked<S> {
    fn drop(&mut self) {
        let before = self.live.0.fetch_sub(1, Ordering::SeqCst);
        assert!(before > 0, "a tracked store dropped twice");
    }
}

impl SecurityStateStore for Tracked<RamSecurityStateStore> {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        if self.fail_load {
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.load()
    }
    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.inner.store(state)
    }
    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.inner.visit_replay_counters(visitor)
    }
    fn commit_replay_counter(
        &mut self,
        replay: PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        self.inner.commit_replay_counter(replay)
    }
    fn tombstone_replay_counters(
        &mut self,
        tombstone: ReplayCounterTombstone,
    ) -> Result<(), SecurityStoreError> {
        self.inner.tombstone_replay_counters(tombstone)
    }
}

impl ChildTableStore for Tracked<RamChildTableStore> {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        self.inner.load()
    }
    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        self.inner.store(table)
    }
}

impl GpProxyStore for Tracked<RamGpProxyStore> {
    fn load_into(&mut self, snapshot: &mut PersistentGpProxyTable) -> Result<bool, GpStoreError> {
        self.inner.load_into(snapshot)
    }
    fn store(&mut self, snapshot: &PersistentGpProxyTable) -> Result<(), GpStoreError> {
        self.inner.store(snapshot)
    }
}

/// Which step of a composition fails.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fail {
    None,
    /// The MAC reports an all-ones IEEE (after the device is built).
    Ieee,
    /// `open_security` refuses (nothing written to the slot).
    OpenSecurity,
    /// The identity guard cannot read the security journal.
    Guard,
    /// The product's own check refuses.
    Check,
    /// The coordinator app refuses its policy (after the stores opened).
    App,
}

/// A product with RAM stores: the MAC reports `ieee`; the security store
/// starts as `security`; `fail` selects a failing step.
struct RamParts {
    ieee: [u8; 8],
    security: Option<RamSecurityStateStore>,
    fail: Fail,
    live: Live,
    steps: Vec<&'static str>,
}

impl RamParts {
    fn new(ieee: [u8; 8]) -> Self {
        Self::failing(ieee, Fail::None, &Live::default())
    }

    fn failing(ieee: [u8; 8], fail: Fail, live: &Live) -> Self {
        Self {
            ieee: if fail == Fail::Ieee { [0xFF; 8] } else { ieee },
            security: Some(RamSecurityStateStore::new()),
            fail,
            live: live.clone(),
            steps: Vec::new(),
        }
    }

    fn config(&self) -> CoordinatorConfig {
        CoordinatorConfig {
            policy: if self.fail == Fail::App {
                &INVALID_POLICY
            } else {
                &POLICY
            },
            ..CONFIG
        }
    }
}

impl CoordinatorParts for RamParts {
    type Mac = MockMac;
    type Security = Tracked<RamSecurityStateStore>;
    type Children = Tracked<RamChildTableStore>;
    type TrustCenter = RamTrustCenterDeviceStore;
    type ApsTables = PersistentApsTables<RamApsTableStore>;
    type GreenPower = Tracked<RamGpProxyStore>;
    type Error = &'static str;

    fn mac(&mut self) -> CoordinatorMac<MockMac> {
        self.steps.push("mac");
        let mut mac = MockMac::new(self.ieee);
        mac.set_rx_delay_us(u32::MAX);
        mac.add_energy(zigbee_mac::EdValue {
            channel: 15,
            energy: 10,
        });
        CoordinatorMac {
            mac,
            ieee: self.ieee,
        }
    }

    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<Tracked<RamSecurityStateStore>>,
    ) -> Result<&'s mut Tracked<RamSecurityStateStore>, &'static str> {
        self.steps.push("security");
        if self.fail == Fail::OpenSecurity {
            return Err("journal");
        }
        let mut store = Tracked::new(self.security.take().ok_or("opened twice")?, &self.live);
        store.fail_load = self.fail == Fail::Guard;
        Ok(slot.write(store))
    }

    fn check_security(
        &mut self,
        _security: &mut Tracked<RamSecurityStateStore>,
    ) -> Result<(), &'static str> {
        self.steps.push("check");
        if self.fail == Fail::Check {
            Err("role tag")
        } else {
            Ok(())
        }
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        Tracked<RamChildTableStore>,
        RamTrustCenterDeviceStore,
        PersistentApsTables<RamApsTableStore>,
        Tracked<RamGpProxyStore>,
    > {
        self.steps.push("stores");
        CoordinatorStores {
            children: Tracked::new(RamChildTableStore::new(), &self.live),
            trust_center: RamTrustCenterDeviceStore::new(),
            aps_tables: PersistentApsTables::new(RamApsTableStore::new()),
            green_power: Tracked::new(RamGpProxyStore::new(), &self.live),
        }
    }
}

/// The composition root's storage (here leaked heap memory; a `StaticCell`
/// or a `#[link_section]` static on firmware).
struct Storage {
    profile: MaybeUninit<NcpProfile>,
    device: MaybeUninit<ZigbeeDevice<MockMac, Router>>,
    security: MaybeUninit<Tracked<RamSecurityStateStore>>,
    app: MaybeUninit<AppOf<'static, RamParts>>,
    green_power: MaybeUninit<Tracked<RamGpProxyStore>>,
    port: MaybeUninit<PortOf<'static, RamParts>>,
    ncp: MaybeUninit<Ncp<8>>,
}

fn storage() -> &'static mut Storage {
    Box::leak(Box::new(Storage {
        profile: MaybeUninit::uninit(),
        device: MaybeUninit::uninit(),
        security: MaybeUninit::uninit(),
        app: MaybeUninit::uninit(),
        green_power: MaybeUninit::uninit(),
        port: MaybeUninit::uninit(),
        ncp: MaybeUninit::uninit(),
    }))
}

impl Storage {
    /// The coordinator slots and the dispatcher's slot.
    fn split(
        &'static mut self,
    ) -> (
        CoordinatorSlots<'static, RamParts>,
        &'static mut MaybeUninit<Ncp<8>>,
    ) {
        (
            CoordinatorSlots {
                profile: &mut self.profile,
                device: &mut self.device,
                security: &mut self.security,
                app: &mut self.app,
                green_power: &mut self.green_power,
                port: &mut self.port,
            },
            &mut self.ncp,
        )
    }
}

fn identity() -> NcpIdentity {
    NcpIdentity {
        flash_size: 4 * 1024 * 1024,
        reset_reason: 1,
        ..NcpIdentity::coordinator("test", 1, "pipe", "test")
    }
}

/// The permanent composition (as the NCP images use it).
fn compose(
    storage: &'static mut Storage,
    parts: &mut RamParts,
) -> Result<(&'static mut PortOf<'static, RamParts>, &'static mut Ncp<8>), ComposeError<&'static str>>
{
    let (slots, ncp) = storage.split();
    let port = setup::compose(slots, parts, &parts.config(), SimClock::now_ms)?;
    let ncp = setup::new_ncp(ncp, identity(), 0xC0FF_EE01, SimClock::now_us());
    Ok((port, ncp))
}

/// No platform services; a radio frame counter the test moves.
#[derive(Default)]
struct TestPlatform {
    frames: Option<u32>,
}

impl NcpPlatform for TestPlatform {
    fn radio_frames(&self) -> Option<u32> {
        self.frames
    }

    fn fw_supported(&self) -> bool {
        true
    }

    fn fw_begin(&mut self, _image: &FwImage) -> Result<FwBegin, PlatformError> {
        Ok(FwBegin {
            max_chunk: 512,
            slot: 1,
        })
    }

    fn fw_abort(&mut self) -> Result<(), PlatformError> {
        Ok(())
    }
}

type Loop<'r, A> = NcpLoop<'r, 8, Pipe, A, TestPlatform, SimClock>;

/// The host side of the in-process link lives in the hooks: every pass
/// advances the clock by 1 ms and pumps the pipe. A `SYS_RESET` stops the
/// loop (`stop_on_reset`) or is only recorded.
struct TestHooks {
    host: Host,
    requests: Vec<PlatformRequest>,
    idles: u32,
    stop_on_reset: bool,
    /// Every `NcpHooks::status` call.
    statuses: Vec<NcpStatus>,
    /// `NcpHooks::radio_activity` calls.
    activity: u32,
}

impl TestHooks {
    fn new(stop_on_reset: bool) -> Self {
        Self {
            host: Host::new(SimClock::now_us()),
            requests: Vec::new(),
            idles: 0,
            stop_on_reset,
            statuses: Vec::new(),
            activity: 0,
        }
    }
}

impl<'r, A: TcApp> NcpHooks<Loop<'r, A>> for TestHooks {
    type Stop = PlatformRequest;

    fn poll(&mut self, ncp: &mut Loop<'r, A>) -> ControlFlow<PlatformRequest> {
        let now = advance(1_000);
        self.host.pump(now, ncp.host);
        ControlFlow::Continue(())
    }

    async fn request(
        &mut self,
        ncp: &mut Loop<'r, A>,
        request: PlatformRequest,
    ) -> ControlFlow<PlatformRequest> {
        self.requests.push(request);
        // The response went out with the request.
        self.host.pump(SimClock::now_us(), ncp.host);
        if self.stop_on_reset {
            ControlFlow::Break(request)
        } else {
            ControlFlow::Continue(())
        }
    }

    async fn idle(&mut self, max_us: u64) {
        assert!((100..=1_000).contains(&max_us));
        self.idles += 1;
        advance(max_us);
    }

    const STATUS: bool = true;

    fn status(&mut self, status: NcpStatus) {
        self.statuses.push(status);
    }

    fn radio_activity(&mut self) {
        self.activity += 1;
    }
}

async fn passes<A: TcApp>(lp: &mut Loop<'_, A>, hooks: &mut TestHooks, count: usize) {
    for _ in 0..count {
        assert!(lp.pass(hooks).await.is_continue());
    }
}

/// Session bring-up and a request round trip; returns the NCP's cookie as
/// `EVT_NCP_READY` reported it.
async fn bring_up<A: TcApp>(lp: &mut Loop<'_, A>, hooks: &mut TestHooks) -> u32 {
    passes(lp, hooks, 8).await;
    let ready: EvtNcpReady = hooks
        .host
        .event(ids::EVT_NCP_READY)
        .expect("EVT_NCP_READY")
        .event();
    assert_eq!(ready.network_state, 0);
    let negotiate = hooks.host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"in-proc"),
    });
    passes(lp, hooks, 8).await;
    assert_eq!(hooks.host.response(negotiate).status(), 0);
    let echo = hooks.host.request(&SysEcho {
        data: Rest(b"ping"),
    });
    passes(lp, hooks, 8).await;
    assert_eq!(hooks.host.response(echo).payload, b"\x00ping");
    ready.ncp_cookie
}

/// Formation as a queued operation; afterwards every pass steps the stack.
async fn form<A: TcApp>(lp: &mut Loop<'_, A>, hooks: &mut TestHooks) {
    let form = hooks.host.request(&NwkForm {
        channel_mask: 1 << 15,
        pan_id: 0xFFFF,
        ext_pan_id: [0; 8],
        network_key: [0; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    });
    passes(lp, hooks, 8).await;
    assert_eq!(hooks.host.response(form).status(), 0);
    let state: EvtNetworkState = hooks
        .host
        .event(ids::EVT_NETWORK_STATE)
        .expect("EVT_NETWORK_STATE")
        .event();
    assert_eq!((state.state, state.req_tid), (2, form));
    assert!(lp.port.running());
    let idles = hooks.idles;
    passes(lp, hooks, 4).await;
    assert_eq!(hooks.idles, idles, "a running stack is stepped, not idled");
}

#[test]
fn composed_ncp_serves_a_host_session_formation_and_reset() {
    let mut parts = RamParts::new(IEEE);
    let (port, ncp) = compose(storage(), &mut parts).unwrap();
    assert_eq!(parts.steps, ["mac", "security", "check", "stores"]);
    assert!(!port.running(), "the host starts the stack");

    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform::default();
    let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = TestHooks::new(false);
    pollster::block_on(async {
        assert_eq!(bring_up(&mut lp, &mut hooks).await, 0xC0FF_EE01);
        assert!(hooks.idles > 0, "a stopped stack idles between passes");
        form(&mut lp, &mut hooks).await;

        // SYS_RESET: answered, then handed to the platform hook once due;
        // a hook that does not stop the loop gets it again each pass.
        let reset = hooks.host.request(&SysReset {
            mode: 0,
            confirm: 0,
        });
        for _ in 0..400 {
            passes(&mut lp, &mut hooks, 1).await;
            if !hooks.requests.is_empty() {
                break;
            }
        }
        assert_eq!(hooks.requests, [PlatformRequest::Reset { mode: 0 }]);
        assert_eq!(hooks.host.response(reset).status(), 0);
        passes(&mut lp, &mut hooks, 1).await;
        assert_eq!(hooks.requests.len(), 2, "still due");
    });
}

/// The mock fails a window that should deliver a frame and has none.
fn break_radio<A: TcApp<Mac = MockMac>>(lp: &mut Loop<'_, A>, broken: bool) {
    let mac = lp.port.app_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(if broken { 0 } else { u32::MAX });
}

/// A radio that stays broken: every step fails, but the NCP answers. The host
/// is told, then the NCP asks for the reboot of a `SYS_RESET`; a host session
/// alone does not end that, and a failure that ends does.
#[test]
fn a_stack_that_keeps_failing_is_reported_and_restarted() {
    let mut parts = RamParts::new(IEEE);
    let (port, ncp) = compose(storage(), &mut parts).unwrap();
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform::default();
    let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = TestHooks::new(false);
    pollster::block_on(async {
        bring_up(&mut lp, &mut hooks).await;
        form(&mut lp, &mut hooks).await;
        break_radio(&mut lp, true);
        passes(&mut lp, &mut hooks, 9_000).await;
        break_radio(&mut lp, false);
        passes(&mut lp, &mut hooks, 12_000).await;
        assert!(hooks.host.event(ids::EVT_STACK_FAILING).is_none());

        break_radio(&mut lp, true);
        passes(&mut lp, &mut hooks, 11_000).await;
        let failing: EvtStackFailing = hooks
            .host
            .event(ids::EVT_STACK_FAILING)
            .expect("EVT_STACK_FAILING")
            .event();
        assert!((10_000..11_000).contains(&failing.since_ms));
        assert_eq!(failing.restart_ms, 60_000 - failing.since_ms);
        assert!(hooks.host.event(ids::EVT_FATAL).is_none());

        passes(&mut lp, &mut hooks, 49_200).await;
        let fatal = hooks.host.event(ids::EVT_FATAL).expect("EVT_FATAL");
        assert_eq!(fatal.event::<EvtFatal<'_>>().kind, 2);
        assert!(hooks.requests.is_empty(), "the event goes first");
        passes(&mut lp, &mut hooks, 1_000).await;
        assert_eq!(hooks.requests[0], PlatformRequest::Reset { mode: 0 });
        assert!(hooks.host.event(ids::EVT_STACK_FAILING).is_none(), "once");
    });
}

/// The transfer may be the repair, and it takes longer than a minute: the
/// restart waits for its end, the warning does not.
#[test]
fn a_failing_stack_does_not_cut_off_a_firmware_transfer_or_a_restore() {
    for restore in [false, true] {
        let mut parts = RamParts::new(IEEE);
        let (port, ncp) = compose(storage(), &mut parts).unwrap();
        let log = LogRing::<8>::new();
        let mut pipe = Pipe::default();
        let mut platform = TestPlatform::default();
        let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
        let mut hooks = TestHooks::new(false);
        pollster::block_on(async {
            bring_up(&mut lp, &mut hooks).await;
            form(&mut lp, &mut hooks).await;
            break_radio(&mut lp, true);
            let begin = if restore {
                hooks.host.request(&BkpRestoreBegin {
                    flags: 0,
                    nwk_margin: 0,
                    aps_margin: 0,
                    expected_records: 0,
                })
            } else {
                hooks.host.request(&FwBeginReq {
                    image_size: 1_000_000,
                    format: 1,
                    sha256: [0; 32],
                    version: 2,
                    flags: 0,
                })
            };
            passes(&mut lp, &mut hooks, 65_000).await;
            let begin = hooks.host.response(begin);
            assert_eq!(begin.status(), 0);
            assert!(hooks.host.event(ids::EVT_STACK_FAILING).is_some());
            assert!(hooks.host.event(ids::EVT_FATAL).is_none());
            assert!(hooks.requests.is_empty());

            let end = if restore {
                let txn = begin.body::<BkpRestoreBeginRsp>().txn;
                hooks.host.request(&BkpRestoreAbort { txn })
            } else {
                hooks.host.request_empty(ids::FW_ABORT, Endpoint::Bulk)
            };
            passes(&mut lp, &mut hooks, 600).await;
            assert_eq!(hooks.host.response(end).status(), 0);
            assert!(hooks.host.event(ids::EVT_FATAL).is_some());
            assert_eq!(hooks.requests[0], PlatformRequest::Reset { mode: 0 });
        });
    }
}

/// Status indication: the loop reports each status change once (the
/// first pass too) and radio activity per pass in which the platform's frame
/// counter moved; permit join overrides the running network, and a host
/// that restarts is no session until it negotiates again.
#[test]
fn the_loop_reports_status_changes_and_radio_activity() {
    use NcpStatus::{HostNoNetwork, NetworkUp, NoHost, PermitJoin};
    let mut parts = RamParts::new(IEEE);
    let (port, ncp) = compose(storage(), &mut parts).unwrap();
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform { frames: Some(7) };
    let mut lp: Loop<'_, _> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = TestHooks::new(false);
    pollster::block_on(async {
        passes(&mut lp, &mut hooks, 1).await;
        assert_eq!(hooks.statuses, [NoHost], "reported at the first pass");
        assert_eq!(hooks.activity, 0, "the first count is the baseline");

        bring_up(&mut lp, &mut hooks).await;
        assert_eq!(hooks.statuses, [NoHost, HostNoNetwork]);
        form(&mut lp, &mut hooks).await;
        assert_eq!(hooks.statuses, [NoHost, HostNoNetwork, NetworkUp]);
        assert_eq!(lp.status(), NetworkUp);

        // One activity call per pass in which the counter moved.
        passes(&mut lp, &mut hooks, 2).await;
        assert_eq!(hooks.activity, 0);
        lp.platform.frames = Some(9);
        passes(&mut lp, &mut hooks, 2).await;
        assert_eq!(hooks.activity, 1);
        lp.platform.frames = Some(10);
        passes(&mut lp, &mut hooks, 1).await;
        assert_eq!(hooks.activity, 2);

        let mut permit = async |duration_s| {
            let tid = hooks.host.request(&NwkPermitJoin {
                duration_s,
                target: 0x0000,
                flags: 0,
            });
            passes(&mut lp, &mut hooks, 8).await;
            assert_eq!(hooks.host.response(tid).status(), 0);
        };
        permit(60).await;
        permit(0).await;
        assert_eq!(
            hooks.statuses,
            [NoHost, HostNoNetwork, NetworkUp, PermitJoin, NetworkUp]
        );

        // The host restarts: a new link, not negotiated yet.
        hooks.host = Host::new(SimClock::now_us());
        passes(&mut lp, &mut hooks, 8).await;
        assert!(hooks.host.event(ids::EVT_NCP_READY).is_some());
        assert_eq!(hooks.statuses.last(), Some(&NoHost));
        let negotiate = hooks.host.request(&SysNegotiateReq {
            major_min: 1,
            major_max: 1,
            host_caps: 0,
            name: Bytes8(b"in-proc"),
        });
        passes(&mut lp, &mut hooks, 8).await;
        assert_eq!(hooks.host.response(negotiate).status(), 0);
        assert_eq!(
            hooks.statuses[5..],
            [NoHost, NetworkUp],
            "the network stayed up"
        );
    });
}

/// One scoped session over the same slots: compose, bring the session up
/// (forming a network when `form_network`), run until the host's
/// `SYS_RESET` stops the loop, tear down. Returns the session's cookie.
fn scoped_session(
    slots: &mut CoordinatorSlots<'static, RamParts>,
    ncp_slot: &mut MaybeUninit<Ncp<8>>,
    parts: &mut RamParts,
    cookie: u32,
    form_network: bool,
) -> Result<u32, ComposeError<&'static str>> {
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = TestPlatform::default();
    let config = parts.config();
    pollster::block_on(setup::compose_scoped(
        slots,
        parts,
        &config,
        SimClock::now_ms,
        async |port| {
            assert!(!port.running());
            // A new session: a new dispatcher in the same slot.
            let ncp = setup::new_ncp(ncp_slot, identity(), cookie, SimClock::now_us());
            let mut hooks = TestHooks::new(true);
            let mut lp = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
            let seen = bring_up(&mut lp, &mut hooks).await;
            if form_network {
                form(&mut lp, &mut hooks).await;
            }
            let reset = hooks.host.request(&SysReset {
                mode: 0,
                confirm: 0,
            });
            let stop = lp.run(&mut hooks).await;
            assert_eq!(stop, PlatformRequest::Reset { mode: 0 });
            assert_eq!(hooks.host.response(reset).status(), 0);
            seen
        },
    ))
}

#[test]
fn a_scoped_ncp_stops_on_sys_reset_tears_down_and_composes_again() {
    let live = Live::default();
    let (mut slots, ncp_slot) = storage().split();

    // First session: a network formed, then SYS_RESET stops the loop and
    // the composition is torn down: every store dropped exactly once.
    let mut parts = RamParts::failing(IEEE, Fail::None, &live);
    let cookie = scoped_session(&mut slots, ncp_slot, &mut parts, 0x5E55_0001, true).unwrap();
    assert_eq!(cookie, 0x5E55_0001);
    assert_eq!(parts.steps, ["mac", "security", "check", "stores"]);
    assert_eq!(live.count(), 0, "teardown dropped every store");

    // Second session in the same slots, with a new radio and stores: the
    // host sees a new NCP (new cookie, network down) and the session works.
    let mut parts = RamParts::failing(IEEE, Fail::None, &live);
    let cookie = scoped_session(&mut slots, ncp_slot, &mut parts, 0x5E55_0002, false).unwrap();
    assert_eq!(cookie, 0x5E55_0002);
    assert_eq!(live.count(), 0);
}

#[test]
fn a_failed_composition_drops_what_it_built_and_the_slots_stay_reusable() {
    let live = Live::default();
    let (mut slots, ncp_slot) = storage().split();
    for (fail, steps) in [
        (Fail::Ieee, &["mac"][..]),
        (Fail::OpenSecurity, &["mac", "security"][..]),
        (Fail::Guard, &["mac", "security"][..]),
        (Fail::Check, &["mac", "security", "check"][..]),
        (Fail::App, &["mac", "security", "check", "stores"][..]),
    ] {
        let mut parts = RamParts::failing(IEEE, fail, &live);
        let error = scoped_session(&mut slots, ncp_slot, &mut parts, 1, false)
            .expect_err("the composition fails");
        match fail {
            Fail::Ieee => assert!(matches!(error, ComposeError::InvalidIeee)),
            Fail::OpenSecurity => assert!(matches!(error, ComposeError::Parts("journal"))),
            Fail::Guard => assert!(matches!(error, ComposeError::SecurityGuard(_))),
            Fail::Check => assert!(matches!(error, ComposeError::Parts("role tag"))),
            Fail::App => assert!(matches!(error, ComposeError::App(_))),
            Fail::None => unreachable!(),
        }
        assert_eq!(parts.steps, steps, "{fail:?}");
        assert_eq!(live.count(), 0, "{fail:?}: what was built is dropped");

        // The same slots compose and serve again.
        let mut parts = RamParts::failing(IEEE, Fail::None, &live);
        scoped_session(&mut slots, ncp_slot, &mut parts, 2, false).unwrap();
        assert_eq!(live.count(), 0, "{fail:?}: the next session tore down");
    }

    // The permanent composition drops a partial one too.
    let mut parts = RamParts::failing(IEEE, Fail::Check, &live);
    let error = compose(storage(), &mut parts).err().expect("refused");
    assert!(matches!(error, ComposeError::Parts("role tag")));
    assert_eq!(live.count(), 0);
}

#[test]
fn compose_refuses_an_unusable_ieee() {
    for ieee in [[0; 8], [0xFF; 8]] {
        let mut parts = RamParts::new(ieee);
        let error = compose(storage(), &mut parts).err().expect("refused");
        assert!(matches!(error, ComposeError::InvalidIeee), "{error:?}");
        assert_eq!(parts.steps, ["mac"]);
    }
}

#[test]
fn compose_clears_keys_of_another_ieee() {
    // Keys persisted under another EUI-64 are never resumed.
    let mut foreign = RamSecurityStateStore::new();
    let mut state = PersistentSecurityState::empty();
    state.ieee_address = [0xAA; 8];
    state.network_key = [0x5A; 16];
    state.global_counter_limit = 0x4000;
    foreign.store(&state).unwrap();
    let mut parts = RamParts::new(IEEE);
    parts.security = Some(foreign);
    let (port, _ncp) = compose(storage(), &mut parts).unwrap();
    let port: &mut TcPort<_> = port;
    let (_, security) = TcApp::device_and_store_mut(port.app_mut());
    let kept = security.load().unwrap().expect("counter bounds kept");
    assert_eq!(kept.ieee_address, [0; 8]);
    assert_ne!(kept.network_key, [0x5A; 16]);
    assert_eq!(kept.global_counter_limit, 0x4000);
}

//! The reusable NCP setup (`setup::compose`) and loop (`serve::NcpLoop`)
//! composed in process: the Trust Center coordinator on a mock MAC with RAM
//! stores in caller-owned slots, the NCP loop with test hooks, and the
//! zigbee-zrhp host link on the other end of an in-memory pipe (no serial
//! link), as a hub that runs the NCP in its own firmware composes it.

use std::mem::MaybeUninit;
use std::sync::atomic::{AtomicU64, Ordering};

use ncp_coordinator_app::serve::{NcpClock, NcpHooks, NcpLoop};
use ncp_coordinator_app::setup::{
    self, AppOf, ComposeError, CoordinatorConfig, CoordinatorMac, CoordinatorParts,
    CoordinatorSlots, CoordinatorStores, NcpProfile, PortOf,
};
use ncp_coordinator_app::tc::TcApp;
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity, NoPlatform, PlatformRequest};
use router_app::{PersistentApsTables, RouterPolicy};
use zigbee_mac::mock::MockMac;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::aps_table_store::RamApsTableStore;
use zigbee_runtime::child_store::RamChildTableStore;
use zigbee_runtime::gp_store::RamGpProxyStore;
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::{
    PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
};
use zigbee_runtime::trust_center_store::RamTrustCenterDeviceStore;
use zigbee_zrhp::codec::{Bytes8, Rest};
use zigbee_zrhp::msg::ids;
use zigbee_zrhp::msg::network::{EvtNetworkState, NwkForm};
use zigbee_zrhp::msg::system::{EvtNcpReady, SysEcho, SysNegotiateReq, SysReset};

mod support;
use support::{Host, Pipe};

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000,
    join_retry_initial_ms: 10,
    join_retry_max_ms: 100,
    secure_rejoin_failure_limit: 2,
};

const CONFIG: CoordinatorConfig = CoordinatorConfig {
    manufacturer: "zigbee-rs",
    model: "test-ncp",
    policy: &POLICY,
};

/// Simulated time: the test hooks advance it.
static NOW_US: AtomicU64 = AtomicU64::new(1_000);

struct SimClock;

impl NcpClock for SimClock {
    fn now_us() -> u64 {
        NOW_US.load(Ordering::Relaxed)
    }
}

/// A product with RAM stores: the MAC reports `ieee`; the security store
/// starts as `security`; `refuse_check` fails the product's own check.
struct RamParts {
    ieee: [u8; 8],
    security: Option<RamSecurityStateStore>,
    refuse_check: bool,
    steps: Vec<&'static str>,
}

impl RamParts {
    fn new(ieee: [u8; 8]) -> Self {
        Self {
            ieee,
            security: Some(RamSecurityStateStore::new()),
            refuse_check: false,
            steps: Vec::new(),
        }
    }
}

impl<'a> CoordinatorParts<'a> for RamParts {
    type Mac = MockMac;
    type Security = RamSecurityStateStore;
    type Children = RamChildTableStore;
    type TrustCenter = RamTrustCenterDeviceStore;
    type ApsTables = PersistentApsTables<RamApsTableStore>;
    type GreenPower = RamGpProxyStore;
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

    fn open_security(
        &mut self,
        slot: &'a mut MaybeUninit<RamSecurityStateStore>,
    ) -> Result<&'a mut RamSecurityStateStore, &'static str> {
        self.steps.push("security");
        Ok(slot.write(self.security.take().ok_or("opened twice")?))
    }

    fn check_security(
        &mut self,
        _security: &mut RamSecurityStateStore,
    ) -> Result<(), &'static str> {
        self.steps.push("check");
        if self.refuse_check {
            Err("role tag")
        } else {
            Ok(())
        }
    }

    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<
        RamChildTableStore,
        RamTrustCenterDeviceStore,
        PersistentApsTables<RamApsTableStore>,
        RamGpProxyStore,
    > {
        self.steps.push("stores");
        CoordinatorStores {
            children: RamChildTableStore::new(),
            trust_center: RamTrustCenterDeviceStore::new(),
            aps_tables: PersistentApsTables::new(RamApsTableStore::new()),
            green_power: RamGpProxyStore::new(),
        }
    }
}

/// The composition root's storage (here leaked heap memory; a `StaticCell`
/// or a `#[link_section]` static on firmware).
struct Storage {
    profile: MaybeUninit<NcpProfile>,
    device: MaybeUninit<ZigbeeDevice<MockMac, Router>>,
    security: MaybeUninit<RamSecurityStateStore>,
    app: MaybeUninit<AppOf<'static, RamParts>>,
    green_power: MaybeUninit<RamGpProxyStore>,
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

fn compose(
    storage: &'static mut Storage,
    parts: &mut RamParts,
) -> Result<(&'static mut PortOf<'static, RamParts>, &'static mut Ncp<8>), ComposeError<&'static str>>
{
    let slots = CoordinatorSlots {
        profile: &mut storage.profile,
        device: &mut storage.device,
        security: &mut storage.security,
        app: &mut storage.app,
        green_power: &mut storage.green_power,
        port: &mut storage.port,
    };
    let port = setup::compose(slots, parts, &CONFIG, SimClock::now_ms)?;
    let identity = NcpIdentity {
        flash_size: 4 * 1024 * 1024,
        reset_reason: 1,
        ..NcpIdentity::coordinator("test", 1, "pipe", "test")
    };
    let ncp = setup::new_ncp(&mut storage.ncp, identity, 0xC0FF_EE01, SimClock::now_us());
    Ok((port, ncp))
}

type Loop<'r> = NcpLoop<'r, 8, Pipe, &'static mut AppOf<'static, RamParts>, NoPlatform, SimClock>;

/// The host side of the in-process link lives in the hooks: every pass
/// advances the clock by 1 ms and pumps the pipe.
struct TestHooks {
    host: Host,
    requests: Vec<PlatformRequest>,
    idles: u32,
}

impl<'r> NcpHooks<Loop<'r>> for TestHooks {
    fn poll(&mut self, ncp: &mut Loop<'r>) {
        let now = NOW_US.fetch_add(1_000, Ordering::Relaxed) + 1_000;
        self.host.pump(now, ncp.host);
    }

    async fn request(&mut self, ncp: &mut Loop<'r>, request: PlatformRequest) {
        self.requests.push(request);
        // The response went out with the request.
        self.host.pump(SimClock::now_us(), ncp.host);
    }

    async fn idle(&mut self, max_us: u64) {
        assert!((100..=1_000).contains(&max_us));
        self.idles += 1;
        NOW_US.fetch_add(max_us, Ordering::Relaxed);
    }
}

fn passes(lp: &mut Loop<'_>, hooks: &mut TestHooks, count: usize) {
    for _ in 0..count {
        pollster::block_on(lp.pass(hooks));
    }
}

#[test]
fn composed_ncp_serves_a_host_session_formation_and_reset() {
    let mut parts = RamParts::new(IEEE);
    let (port, ncp) = compose(storage(), &mut parts).unwrap();
    assert_eq!(parts.steps, ["mac", "security", "check", "stores"]);
    assert!(!port.running(), "the host starts the stack");

    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut platform = NoPlatform;
    let mut lp: Loop<'_> = NcpLoop::new(ncp, &mut pipe, port, &mut platform, &log);
    let mut hooks = TestHooks {
        host: Host::new(SimClock::now_us()),
        requests: Vec::new(),
        idles: 0,
    };

    // Session bring-up: EVT_NCP_READY first, then SYS_NEGOTIATE.
    passes(&mut lp, &mut hooks, 8);
    let ready: EvtNcpReady = hooks
        .host
        .event(ids::EVT_NCP_READY)
        .expect("EVT_NCP_READY")
        .event();
    assert_eq!(ready.ncp_cookie, 0xC0FF_EE01);
    assert_eq!(ready.network_state, 0);
    assert!(hooks.idles > 0, "a stopped stack idles between passes");
    let negotiate = hooks.host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"in-proc"),
    });
    passes(&mut lp, &mut hooks, 8);
    assert_eq!(hooks.host.response(negotiate).status(), 0);

    // A request round trip.
    let echo = hooks.host.request(&SysEcho {
        data: Rest(b"ping"),
    });
    passes(&mut lp, &mut hooks, 8);
    assert_eq!(hooks.host.response(echo).payload, b"\x00ping");

    // Formation runs as a queued operation; then every pass steps the
    // stack instead of idling.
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
    passes(&mut lp, &mut hooks, 8);
    assert_eq!(hooks.host.response(form).status(), 0);
    let state: EvtNetworkState = hooks
        .host
        .event(ids::EVT_NETWORK_STATE)
        .expect("EVT_NETWORK_STATE")
        .event();
    assert_eq!((state.state, state.req_tid), (2, form));
    assert!(lp.port.running());
    let idles = hooks.idles;
    passes(&mut lp, &mut hooks, 4);
    assert_eq!(hooks.idles, idles, "a running stack is stepped, not idled");

    // SYS_RESET: answered, then handed to the platform hook once due.
    let reset = hooks.host.request(&SysReset {
        mode: 0,
        confirm: 0,
    });
    for _ in 0..400 {
        passes(&mut lp, &mut hooks, 1);
        if !hooks.requests.is_empty() {
            break;
        }
    }
    assert_eq!(hooks.requests, [PlatformRequest::Reset { mode: 0 }]);
    assert_eq!(hooks.host.response(reset).status(), 0);
}

#[test]
fn compose_refuses_an_unusable_ieee_before_opening_stores() {
    for ieee in [[0; 8], [0xFF; 8]] {
        let mut parts = RamParts::new(ieee);
        let error = compose(storage(), &mut parts).err().expect("refused");
        assert!(matches!(error, ComposeError::InvalidIeee), "{error:?}");
        assert_eq!(parts.steps, ["mac"]);
    }
}

#[test]
fn compose_clears_keys_of_another_ieee_and_reports_product_checks() {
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
    let (_, security) = TcApp::device_and_store_mut(port.app_mut());
    let kept = security.load().unwrap().expect("counter bounds kept");
    assert_eq!(kept.ieee_address, [0; 8]);
    assert_ne!(kept.network_key, [0x5A; 16]);
    assert_eq!(kept.global_counter_limit, 0x4000);

    // The product's own check runs after the guard and fails the compose.
    let mut parts = RamParts::new(IEEE);
    parts.refuse_check = true;
    let error = compose(storage(), &mut parts).err().expect("refused");
    assert!(
        matches!(error, ComposeError::Parts("role tag")),
        "{error:?}"
    );
    assert_eq!(parts.steps, ["mac", "security", "check"]);
}

//! Idle steps (`idle-maintenance`, `RouterPolicy::idle_maintenance_ms`): a
//! joined parent router that receives nothing and holds no timed work runs
//! its maintenance once per idle interval, and any activity (a received
//! frame, a request from the composition root) or timed work (an APS ACK
//! wait) returns it to a maintenance after every receive window at once.

use core::future::Future;
use core::task::{Context, Poll, Waker};

use router_app::{
    MAX_IDLE_MAINTENANCE_MS, NoDiagnostics, NoStatus, NoSupervisor, ParentRouterApp,
    PersistentChildren, RouterAppError, RouterParts, RouterPolicy,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_mac::PlatformServices;
use zigbee_mac::mock::MockMac;
use zigbee_mac::primitives::{
    MacCommandEvent, MacFrame, McpsDataIndication, MlmeBeaconRequestIndication,
};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::child_store::RamChildTableStore;
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::{
    PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
};
use zigbee_types::{MacAddress, PanId, ShortAddress};
use zigbee_zcl::DeviceId;

const LOCAL_IEEE: [u8; 8] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
const EXTENDED_PAN_ID: [u8; 8] = [0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE];
const PAN_ID: u16 = 0x1A62;
const SHORT_ADDRESS: u16 = 0x3344;

/// 20 ms windows, maintenance every 250 ms while idle.
static IDLE_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 20_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 250,
};

/// The same windows, maintenance after every one (the default).
static EVERY_STEP_POLICY: RouterPolicy = RouterPolicy {
    idle_maintenance_ms: 0,
    ..IDLE_POLICY
};

static TOO_COARSE_POLICY: RouterPolicy = RouterPolicy {
    idle_maintenance_ms: MAX_IDLE_MAINTENANCE_MS + 1,
    ..IDLE_POLICY
};

type Profile = DeviceProfile<RangeExtender>;

fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = std::pin::pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

fn profile() -> Profile {
    DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::RANGE_EXTENDER,
        RangeExtender,
    )
}

fn device(profile: &mut Profile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    // Nothing arrives unless a test queues it: every window runs to its end.
    mac.set_rx_delay_us(u32::MAX);
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build_router()
}

/// A commissioned router: `initialize` resumes it on its network.
fn security() -> RamSecurityStateStore {
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = EXTENDED_PAN_ID;
    state.pan_id = PAN_ID;
    state.short_address = SHORT_ADDRESS;
    state.ieee_address = LOCAL_IEEE;
    state.channel = 15;
    state.depth = 1;
    state.parent_address = 0x0000;
    state.update_id_valid = true;
    state.network_key = [0x42; 16];
    state.global_counter_limit = 0x400;
    state.tclk_present = true;
    state.trust_center_address = [0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x00, 0x01];
    state.trust_center_link_key = [0x5A; 16];
    state.tclk_counter_limit = 0x400;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    store
}

type App<'a> = ParentRouterApp<
    'a,
    MockMac,
    RamSecurityStateStore,
    Profile,
    RamChildTableStore,
    NoStatus,
    NoSupervisor,
    NoDiagnostics,
>;

/// Run `test` against an initialized parent router under `policy`.
fn with_router(policy: &'static RouterPolicy, test: impl FnOnce(&mut App<'_>)) {
    let mut profile = profile();
    let mut device = device(&mut profile);
    let mut security = security();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        policy,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    #[cfg(feature = "green-power")]
    app.set_green_power_store(Box::leak(Box::new(
        zigbee_runtime::gp_store::RamGpProxyStore::new(),
    )));
    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    test(&mut app);
}

fn now_us(app: &App<'_>) -> u32 {
    app.node().device().mac().monotonic_micros()
}

/// Step until `duration_us` of mock time passed; returns the steps.
fn run_for(app: &mut App<'_>, duration_us: u32) -> u32 {
    let start = now_us(app);
    let mut steps = 0;
    while now_us(app).wrapping_sub(start) < duration_us {
        block_on(app.step()).unwrap();
        steps += 1;
    }
    steps
}

/// Step until the router is quiescent and has just run its idle
/// maintenance: the next step is an idle one with a whole interval ahead.
fn settle(app: &mut App<'_>) {
    let mut idle_seen = false;
    for _ in 0..200 {
        block_on(app.step()).unwrap();
        if app.last_step_idle() {
            idle_seen = true;
        } else if idle_seen {
            return;
        }
    }
    panic!("never idle: {:?}", app.maintenance_counters());
}

fn frame_from_neighbour() -> McpsDataIndication {
    // Not a valid NWK frame: the stack drops it, but it was received.
    let payload = MacFrame::from_slice(&[0x08, 0x00, 0xFF, 0xFF]).unwrap();
    McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(0x1234)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 200,
        payload,
        security_use: false,
    }
}

#[test]
fn an_idle_router_runs_its_maintenance_once_per_interval() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        let before = app.maintenance_counters();
        let steps = run_for(app, 2_000_000);
        let work = app.maintenance_counters().since(&before);
        assert_eq!(work.steps, steps);
        // One maintenance every 250 ms, after a 20 ms window of its own
        // step; between two, one idle window until it is due (the policy's
        // slice bounds only the windows of steps with work).
        assert!((7..=9).contains(&work.maintenance), "{work:?}");
        assert!((14..=18).contains(&steps), "{steps} steps");
    });
}

#[test]
fn without_an_interval_every_step_runs_the_maintenance() {
    with_router(&EVERY_STEP_POLICY, |app| {
        let before = app.maintenance_counters();
        let steps = run_for(app, 1_000_000);
        let work = app.maintenance_counters().since(&before);
        assert_eq!(work.maintenance, steps);
        assert!(!app.last_step_idle());
    });
}

#[test]
fn a_received_frame_runs_the_maintenance_at_once() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        app.node_mut()
            .device_mut()
            .mac_mut()
            .enqueue_rx(frame_from_neighbour());
        // The frame arrives 1 ms into the idle window.
        app.node_mut().device_mut().mac_mut().set_rx_delay_us(1_000);
        let before = app.maintenance_counters();
        let start = now_us(app);
        block_on(app.step()).unwrap();
        assert_eq!(app.node().device().mac().queued_rx(), 0);
        assert_eq!(now_us(app).wrapping_sub(start), 1_000);
        assert!(!app.last_step_idle());
        assert_eq!(app.maintenance_counters().since(&before).maintenance, 1);

        // It left no timed work: the next window is idle again, until the
        // maintenance (which ran at the frame) is due.
        app.node_mut()
            .device_mut()
            .mac_mut()
            .set_rx_delay_us(u32::MAX);
        let start = now_us(app);
        block_on(app.step()).unwrap();
        assert!(app.last_step_idle());
        assert_eq!(now_us(app).wrapping_sub(start), 250_000);
    });
}

#[test]
fn a_request_from_the_composition_root_runs_the_maintenance_at_once() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        app.note_activity();
        let before = app.maintenance_counters();
        block_on(app.step()).unwrap();
        assert!(!app.last_step_idle());
        assert_eq!(app.maintenance_counters().since(&before).maintenance, 1);
    });
}

#[test]
fn timed_work_keeps_the_maintenance_after_every_window() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        // An acknowledged transmission waits for its APS ACK: its retries
        // are due long before the next idle maintenance would run.
        app.note_activity();
        app.node_mut().device_mut().aps_mut().register_ack_pending(
            7,
            0x1234,
            &[0x40, 0x00, 0x06, 0x00],
        );
        assert!(app.node().device().has_timed_work());
        let before = app.maintenance_counters();
        let steps = run_for(app, 1_000_000);
        assert_eq!(app.maintenance_counters().since(&before).maintenance, steps);
        assert!(!app.last_step_idle());
    });
}

#[test]
fn the_wait_limit_bounds_every_window() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        app.limit_next_wait(Some(3_000));
        let start = now_us(app);
        block_on(app.step()).unwrap();
        assert!(app.last_step_idle());
        assert_eq!(now_us(app).wrapping_sub(start), 3_000);
        // Without a limit the idle window runs until the maintenance is due.
        app.limit_next_wait(None);
        let start = now_us(app);
        block_on(app.step()).unwrap();
        assert!(app.last_step_idle());
        assert_eq!(now_us(app).wrapping_sub(start), 250_000 - 3_000);
    });
}

#[test]
fn an_interval_beyond_the_table_aging_second_is_refused() {
    let mut profile = profile();
    let mut device = device(&mut profile);
    let mut security = security();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let result = ParentRouterApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        &TOO_COARSE_POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    );
    assert!(matches!(result, Err(RouterAppError::InvalidPolicy)));
    assert!(IDLE_POLICY.is_valid());
}

/// A composition root whose host link is due now (`limit_next_wait(0)`,
/// e.g. through a firmware transfer) still drains the radio and services
/// the MAC parent commands on every step, without blocking.
#[test]
fn a_zero_wait_limit_still_drains_the_radio_and_serves_parent_commands() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        app.limit_next_wait(Some(0));
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(frame_from_neighbour());
        mac.enqueue_command_event(MacCommandEvent::BeaconRequest(
            MlmeBeaconRequestIndication {
                destination_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                lqi: 200,
                security_use: false,
            },
        ));
        let start = now_us(app);
        block_on(app.step()).unwrap();
        assert_eq!(now_us(app), start, "never blocks");
        assert_eq!(app.node().device().mac().queued_rx(), 0, "drained");
        assert_eq!(
            app.node().device().mac().queued_command_events(),
            0,
            "Beacon Request serviced"
        );
    });
}

/// The runtime tick ages permit joining (and every other second-granular
/// timer) in whole seconds: an idle window ends at the tick's next second,
/// so the countdown and its expiry are processed on time (within one
/// window), not up to an idle interval late.
#[test]
fn permit_joining_ages_on_whole_seconds_while_idle() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        block_on(app.node_mut().device_mut().permit_joining(4)).unwrap();
        app.note_activity();
        let remaining = |app: &App<'_>| {
            let nib = app.node().device().aps().nwk().nib();
            if nib.permit_joining {
                nib.permit_joining_duration
            } else {
                0
            }
        };
        let mut last = remaining(app);
        let mut changes = Vec::new();
        let start = now_us(app);
        while last != 0 && now_us(app).wrapping_sub(start) < 6_000_000 {
            block_on(app.step()).unwrap();
            let now = remaining(app);
            if now != last {
                changes.push(now_us(app));
                last = now;
            }
        }
        assert_eq!(last, 0, "closed");
        assert_eq!(changes.len(), 4, "{changes:?}");
        // One second apart, give or take one 20 ms window.
        for pair in changes.windows(2) {
            let apart = pair[1].wrapping_sub(pair[0]);
            assert!(
                apart.abs_diff(1_000_000) <= IDLE_POLICY.max_receive_slice_us,
                "{changes:?}"
            );
        }
    });
}

/// Timed work created outside a step without a note from the composition
/// root (here an APS ACK wait) is read from the stack at the next step:
/// the idle period ends there, not at the next maintenance.
#[test]
fn timed_work_created_between_steps_ends_the_idle_period_at_once() {
    with_router(&IDLE_POLICY, |app| {
        settle(app);
        app.node_mut().device_mut().aps_mut().register_ack_pending(
            7,
            0x1234,
            &[0x40, 0x00, 0x06, 0x00],
        );
        let before = app.maintenance_counters();
        block_on(app.step()).unwrap();
        assert!(!app.last_step_idle());
        assert_eq!(app.maintenance_counters().since(&before).maintenance, 1);
    });
}

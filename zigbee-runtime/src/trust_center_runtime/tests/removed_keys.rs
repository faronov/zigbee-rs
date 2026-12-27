//! A key provisioned again goes on counting (builds with a counter per key).

use super::*;
use crate::security_store::{
    PersistentReplayCounter, PersistentSecurityState, ReplayCounterTombstone, SecurityStoreError,
};

const KEY: [u8; 16] = [0x5D; 16];

/// Counts what is written to the security record.
#[derive(Default)]
struct CountedSecurityStore {
    inner: RamSecurityStateStore,
    stores: usize,
}

impl SecurityStateStore for CountedSecurityStore {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        self.inner.load()
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.stores += 1;
        self.inner.store(state)
    }

    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.inner.visit_replay_counters(visitor)
    }

    fn tombstone_replay_counters(
        &mut self,
        tombstone: ReplayCounterTombstone,
    ) -> Result<(), SecurityStoreError> {
        self.inner.tombstone_replay_counters(tombstone)
    }
}

fn range<S: TrustCenterDeviceStore>(
    runtime: &TrustCenterRuntime<S>,
    address: &IeeeAddress,
) -> (u32, u32) {
    let stored = runtime.live_state().unwrap().device(address).unwrap();
    (
        stored.outgoing_frame_counter,
        stored.outgoing_frame_counter_limit,
    )
}

/// The device is removed after several reservations, the coordinator restarts,
/// and the same key is provisioned again: its counters start where the last
/// range ended. A device with a lower limit is removed without a write.
#[test]
fn a_key_provisioned_again_starts_above_its_last_range() {
    let (mut device, inner) = coordinator_with_security_store();
    let mut security_store = CountedSecurityStore { inner, stores: 0 };
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
    for address in [CHILD_A, CHILD_B] {
        runtime
            .provision_link_key(&mut device, address, KEY)
            .unwrap();
    }
    assert_eq!(range(&runtime, &CHILD_A), (0, APS_COUNTER_RESERVATION));
    for _ in 0..3 {
        let live = device
            .aps_mut()
            .security_mut()
            .find_key_mut(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        live.set_outgoing_frame_counter(live.outgoing_frame_counter_limit() - 1);
        runtime
            .ensure_counter_available(&mut device, &CHILD_A)
            .unwrap();
    }
    let (_, limit) = range(&runtime, &CHILD_A);
    assert_eq!(limit, 4 * APS_COUNTER_RESERVATION);

    let written = security_store.stores;
    for address in [CHILD_A, CHILD_B] {
        runtime
            .retain_removed_key_limit(&mut security_store, &address)
            .unwrap();
        assert!(runtime.forget_device(&mut device, address).unwrap());
    }
    assert_eq!(security_store.stores, written + 1, "only a higher limit");

    let saved = runtime.store_mut().load().unwrap().unwrap();
    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&saved).unwrap();
    let mut device = restored_coordinator(&mut security_store.inner);
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
    runtime
        .provision_link_key(&mut device, CHILD_A, KEY)
        .unwrap();
    assert_eq!(
        range(&runtime, &CHILD_A),
        (limit, limit + APS_COUNTER_RESERVATION)
    );
    let live = device
        .aps()
        .security()
        .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(live.outgoing_frame_counter(), limit);
}

/// A reset keeps the highest limit of all devices, their pending keys
/// included, also of a runtime that did not start. The security record has it
/// while the devices are still there.
#[test]
fn all_limits_are_kept_before_the_table_goes() {
    for started in [true, false] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        for address in [CHILD_A, CHILD_B] {
            runtime
                .provision_link_key(&mut device, address, KEY)
                .unwrap();
        }
        let mut state = runtime.live_state().unwrap().clone();
        state.device_mut(&CHILD_B).unwrap().pending_link_key = Some(PendingTrustCenterLinkKey {
            key: [0x77; 16],
            outgoing_frame_counter: 0x2000,
            outgoing_frame_counter_limit: 0x2400,
            transported: false,
        });
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&state).unwrap();
        let mut runtime = TrustCenterRuntime::new(store);
        if started {
            runtime.state.copy_from(&state);
            runtime.live = true;
        }
        runtime.retain_all_key_limits(&mut security_store).unwrap();
        let record = security_store.load().unwrap().unwrap();
        assert!(record.commissioned);
        assert_eq!(record.ended_networks_aps_limit(), 0x2400);
        assert_eq!(runtime.live_state().is_some(), started);
        assert_eq!(runtime.store_mut().load().unwrap().unwrap(), state);
    }
}

/// The same without a restart, and without a call to keep the limit.
#[test]
fn a_key_provisioned_again_goes_on_counting_in_the_same_run() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    for start in [0, APS_COUNTER_RESERVATION, 2 * APS_COUNTER_RESERVATION] {
        runtime
            .provision_link_key(&mut device, CHILD_A, KEY)
            .unwrap();
        assert_eq!(range(&runtime, &CHILD_A).0, start);
        assert!(runtime.forget_device(&mut device, CHILD_A).unwrap());
    }
}

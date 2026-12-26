//! Formation, typed startup, resume and identity-change handling.

use super::*;

#[cfg(any(not(feature = "end-device"), feature = "router"))]
#[test]
fn trust_center_key_replacement_retries_an_exact_shared_key_tombstone() {
    const PARTNER: [u8; 8] = [0x31; 8];
    const APPLICATION_PARTNER: [u8; 8] = [0x32; 8];
    const OLD_KEY: [u8; 16] = zigbee_aps::security::DEFAULT_TC_LINK_KEY;
    const NEW_KEY: [u8; 16] = [0x83; 16];

    let mut device = ZigbeeDevice::builder(MockMac::new([
        0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46,
    ]))
    .build_coordinator();
    for (partner_address, key_type, key) in [
        (
            PARTNER,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            OLD_KEY,
        ),
        (
            APPLICATION_PARTNER,
            zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
            OLD_KEY,
        ),
    ] {
        device
            .aps_mut()
            .security_mut()
            .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address,
                key,
                key_type,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
    }

    let retired =
        PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
            zigbee_aps::security::ApsKeyOrigin::KeyPair {
                partner: PARTNER,
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            },
            PARTNER,
            &OLD_KEY,
            9,
        ));
    let retained_pair =
        PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
            zigbee_aps::security::ApsKeyOrigin::KeyPair {
                partner: APPLICATION_PARTNER,
                key_type: zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
            },
            APPLICATION_PARTNER,
            &OLD_KEY,
            11,
        ));
    let retained_global =
        PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
            zigbee_aps::security::ApsKeyOrigin::PreconfiguredGlobal,
            PARTNER,
            &OLD_KEY,
            13,
        ));
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    for replay in [retired, retained_pair, retained_global] {
        store.commit_replay_counter(replay).unwrap();
    }
    device
        .aps_mut()
        .security_mut()
        .add_key(zigbee_aps::security::ApsLinkKeyEntry {
            partner_address: PARTNER,
            key: NEW_KEY,
            key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    store.fail_tombstone = true;
    assert_eq!(
        device.tombstone_retired_trust_center_link_key_replay_counters(&mut store),
        Err(SecurityStoreError::Hardware)
    );
    let mut retained = heapless::Vec::<PersistentReplayCounter, 4>::new();
    store
        .visit_replay_counters(&mut |replay| retained.push(replay).unwrap())
        .unwrap();
    assert!(retained.contains(&retired));
    assert!(retained.contains(&retained_pair));
    assert!(retained.contains(&retained_global));

    assert_eq!(
        device
            .tombstone_retired_trust_center_link_key_replay_counters(&mut store)
            .unwrap(),
        1
    );
    retained.clear();
    store
        .visit_replay_counters(&mut |replay| retained.push(replay).unwrap())
        .unwrap();
    assert!(!retained.contains(&retired));
    assert!(retained.contains(&retained_pair));
    assert!(retained.contains(&retained_global));
}

#[cfg(any(not(feature = "end-device"), feature = "router"))]
#[test]
fn fresh_coordinator_formation_is_committed_with_reserved_security() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    let mut device = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
        .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
        .build_coordinator();
    let mut store = RamSecurityStateStore::new();

    assert_eq!(
        block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
        ShortAddress::COORDINATOR.0
    );
    assert!(device.is_joined());
    assert_eq!(device.device_type(), DeviceType::Coordinator);
    assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);
    assert_eq!(
        device.channel(),
        15,
        "formation selects the quietest channel"
    );

    let active_key = device
        .bdb()
        .zdo()
        .nwk()
        .security()
        .active_key()
        .expect("formation installs a network key");
    let active_key_bytes = active_key.key;
    let active_key_sequence = active_key.seq_number;
    let nib = device.bdb().zdo().nwk().nib();
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.commissioned);
    assert!(persisted.is_coordinator_network());
    assert_eq!(persisted.pan_id, nib.pan_id.0);
    assert_eq!(persisted.channel, nib.logical_channel);
    assert_eq!(persisted.extended_pan_id, nib.extended_pan_id);
    assert_eq!(persisted.network_key, active_key_bytes);
    assert_eq!(persisted.key_sequence, active_key_sequence);
    assert_eq!(
        persisted.global_counter_limit,
        nib.outgoing_frame_counter_limit
    );
    assert!(
        nib.outgoing_frame_counter < nib.outgoing_frame_counter_limit,
        "formation must install the durable reservation before success"
    );
    assert!(!persisted.tclk_present);
    assert!(!persisted.legacy_default_tclk);
    assert_eq!(persisted.validate(), Ok(()));

    assert_eq!(
        block_on(device.mac_mut().mlme_get(PibAttribute::MacShortAddress)).unwrap(),
        PibValue::ShortAddress(ShortAddress::COORDINATOR)
    );
    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacAssociatedPanCoord)
        )
        .unwrap(),
        PibValue::Bool(false)
    );
}

/// A PAN coordinator never rejoins: a rejoin armed in memory (nothing
/// arms one on a coordinator; its journal record cannot carry one) is
/// dropped by the next tick, and a queued Rejoin action is refused. The
/// coordinator stays on its network; the rejoin sequence is not part of
/// its tick.
#[cfg(any(not(feature = "end-device"), feature = "router"))]
#[test]
fn coordinator_tick_drops_a_pending_rejoin_and_refuses_rejoin_actions() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    let mut device = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
        .channels(ChannelMask(1u32 << 15))
        .build_coordinator();
    let mut store = RamSecurityStateStore::new();
    assert_eq!(
        block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
        ShortAddress::COORDINATOR.0
    );
    let mut rejoin_record = store.load().unwrap().unwrap();
    rejoin_record.rejoin_pending = true;
    assert_eq!(
        rejoin_record.validate(),
        Err(SecurityStoreError::Corrupt),
        "a coordinator record never carries a pending rejoin"
    );

    device.secure_rejoin_retry_at = Some(crate::SecureRejoinRetry::Due);
    let result =
        block_on(device.tick_with_coordinator_security_store(0, &mut [], &mut store)).unwrap();
    assert!(!matches!(
        result,
        crate::event_loop::TickResult::Event(
            crate::event_loop::StackEvent::Joined { .. }
                | crate::event_loop::StackEvent::CommissioningComplete { .. }
        )
    ));
    assert!(!device.secure_rejoin_pending());
    assert!(device.is_joined());
    assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);

    device.user_action(crate::UserAction::Rejoin);
    let result =
        block_on(device.tick_with_coordinator_security_store(0, &mut [], &mut store)).unwrap();
    assert!(matches!(result, crate::event_loop::TickResult::Idle));
    assert!(!device.secure_rejoin_pending());
    assert!(device.is_joined());
    assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);
    assert!(!store.load().unwrap().unwrap().rejoin_pending);
}

#[test]
fn persisted_coordinator_restart_preserves_pan_key_and_counter_floors() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const PAN_ID: u16 = 0x2A2A;
    const CHANNEL: u8 = 20;
    const NETWORK_KEY: [u8; 16] = [0xA5; 16];
    const GLOBAL_FLOOR: u32 = 0x800;
    const TCLK_FLOOR: u32 = 0x600;
    const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = [0xCC; 8];
    state.pan_id = PAN_ID;
    state.short_address = ShortAddress::COORDINATOR.0;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = CHANNEL;
    state.depth = 0;
    state.parent_address = 0xFFFF;
    state.update_id = 9;
    state.update_id_valid = true;
    state.network_key = NETWORK_KEY;
    state.key_sequence = 7;
    state.global_counter_limit = GLOBAL_FLOOR;
    state.tclk_counter_limit = TCLK_FLOOR;
    assert_eq!(state.validate(), Ok(()));

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut mac = MockMac::new(IEEE_ADDRESS);
    block_on(mac.mlme_set(
        PibAttribute::MacCoordShortAddress,
        PibValue::ShortAddress(ShortAddress(0x1234)),
    ))
    .unwrap();
    block_on(mac.mlme_set(PibAttribute::MacAssociatedPanCoord, PibValue::Bool(true))).unwrap();
    block_on(mac.mlme_set(PibAttribute::MacAssociationPermit, PibValue::Bool(true))).unwrap();
    let mut device = ZigbeeDevice::builder(mac).build_coordinator();

    assert_eq!(
        block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
        ShortAddress::COORDINATOR.0
    );
    assert!(device.is_joined());
    assert!(device.mac().tx_history().is_empty());
    assert_eq!(device.pan_id(), PAN_ID);
    assert_eq!(device.channel(), CHANNEL);
    let nib = device.bdb().zdo().nwk().nib();
    assert_eq!(nib.extended_pan_id, state.extended_pan_id);
    assert_eq!(nib.nwk_update_id(), Some(9));
    assert_eq!(nib.parent_address, ShortAddress(0xFFFF));
    assert_eq!(nib.outgoing_frame_counter, GLOBAL_FLOOR);
    assert_eq!(nib.outgoing_frame_counter_limit, GLOBAL_FLOOR + RESERVATION);
    assert_eq!(
        device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .map(|entry| (entry.key, entry.seq_number)),
        Some((NETWORK_KEY, 7))
    );

    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.pan_id, PAN_ID);
    assert_eq!(persisted.channel, CHANNEL);
    assert_eq!(persisted.network_key, NETWORK_KEY);
    assert_eq!(persisted.key_sequence, 7);
    assert_eq!(persisted.global_counter_limit, GLOBAL_FLOOR + RESERVATION);
    assert_eq!(
        persisted.tclk_counter_limit, TCLK_FLOOR,
        "a coordinator has no self-TCLK range to consume on reboot"
    );

    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacCoordShortAddress)
        )
        .unwrap(),
        PibValue::ShortAddress(ShortAddress(0xFFFF))
    );
    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacAssociatedPanCoord)
        )
        .unwrap(),
        PibValue::Bool(false)
    );
    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacAssociationPermit)
        )
        .unwrap(),
        PibValue::Bool(false)
    );
    assert_eq!(
        block_on(device.mac_mut().mlme_get(PibAttribute::MacRxOnWhenIdle)).unwrap(),
        PibValue::Bool(true)
    );
    assert_eq!(
        device.bdb().zdo().aps().aib().aps_trust_center_address,
        IEEE_ADDRESS
    );
    assert!(device.bdb().zdo().aps().aib().aps_designated_coordinator);
}

#[cfg(any(not(feature = "end-device"), feature = "router"))]
#[test]
fn distributed_router_formation_and_restart_preserve_the_security_model() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x44, 0x49, 0x53, 0x54, 0x52, 0x30, 0x31];
    let mut first = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
        .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
        .build_router();
    first
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .security_mut()
        .set_distributed_security_link_key(
            zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
    let mut store = RamSecurityStateStore::new();

    assert_eq!(
        block_on(first.start_or_resume_distributed_network_with_security_store(&mut store))
            .unwrap(),
        ShortAddress::COORDINATOR.0
    );
    let first_key = first.bdb().zdo().nwk().security().active_key().unwrap().key;
    let first_pan = first.bdb().zdo().nwk().nib().pan_id;
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.is_distributed_network_owner());
    assert_eq!(persisted.trust_center_address, [0xFF; 8]);
    assert_eq!(
        persisted.node_join_link_key_type,
        zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey
    );

    let old_floor = persisted.global_counter_limit;
    let mut restarted = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
        .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
        .build_router();
    restarted
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .security_mut()
        .set_distributed_security_link_key(
            zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
    assert_eq!(
        block_on(restarted.start_or_resume_distributed_network_with_security_store(&mut store))
            .unwrap(),
        ShortAddress::COORDINATOR.0
    );
    assert_eq!(restarted.bdb().zdo().nwk().nib().pan_id, first_pan);
    assert_eq!(
        restarted
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .key,
        first_key
    );
    assert_eq!(
        restarted.bdb().zdo().aps().aib().aps_trust_center_address,
        [0xFF; 8]
    );
    assert_eq!(
        restarted.bdb().attributes().node_join_link_key_type,
        zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey
    );
    assert_eq!(
        restarted.bdb().zdo().nwk().nib().outgoing_frame_counter,
        old_floor
    );
}

#[test]
fn typed_startup_paths_reject_the_wrong_network_kind_without_counter_mutation() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const GLOBAL_FLOOR: u32 = 0x800;
    const TCLK_FLOOR: u32 = 0x600;

    let mut coordinator_state = PersistentSecurityState::empty();
    coordinator_state.commissioned = true;
    coordinator_state.extended_pan_id = [0xCC; 8];
    coordinator_state.pan_id = 0x2A2A;
    coordinator_state.short_address = ShortAddress::COORDINATOR.0;
    coordinator_state.ieee_address = IEEE_ADDRESS;
    coordinator_state.channel = 20;
    coordinator_state.depth = 0;
    coordinator_state.parent_address = 0xFFFF;
    coordinator_state.update_id_valid = true;
    coordinator_state.network_key = [0xA5; 16];
    coordinator_state.global_counter_limit = GLOBAL_FLOOR;
    coordinator_state.tclk_counter_limit = TCLK_FLOOR;
    coordinator_state.validate().unwrap();

    let mut coordinator_store = RamSecurityStateStore::new();
    coordinator_store.store(&coordinator_state).unwrap();
    let mut router = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_router();
    assert_eq!(
        block_on(router.start_or_resume_steering_with_security_store(&mut coordinator_store)),
        Err(crate::event_loop::StartError::PersistenceFailed(
            crate::security_store::SecurityStoreError::Corrupt
        ))
    );
    assert_eq!(
        coordinator_store.load().unwrap().unwrap(),
        coordinator_state,
        "steering startup must reject a coordinator record before reserving counters"
    );

    let mut router_state = coordinator_state;
    router_state.short_address = 0x3344;
    router_state.depth = 1;
    router_state.parent_address = ShortAddress::COORDINATOR.0;
    router_state.tclk_present = true;
    router_state.trust_center_address = [0x11; 8];
    router_state.trust_center_link_key = [0x22; 16];
    router_state.validate().unwrap();
    let mut router_store = RamSecurityStateStore::new();
    router_store.store(&router_state).unwrap();
    let mut coordinator = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS)).build_coordinator();
    assert_eq!(
        block_on(coordinator.start_or_resume_coordinator_with_security_store(&mut router_store)),
        Err(crate::event_loop::StartError::PersistenceFailed(
            crate::security_store::SecurityStoreError::Corrupt
        ))
    );
    assert_eq!(
        router_store.load().unwrap().unwrap(),
        router_state,
        "coordinator startup must reject a router record before reserving counters"
    );

    let mut wrong_device_store = RamSecurityStateStore::new();
    let mut ordinary_router = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_router();
    assert_eq!(
        block_on(
            ordinary_router
                .start_or_resume_coordinator_with_security_store(&mut wrong_device_store)
        ),
        Err(crate::event_loop::StartError::CommissioningFailed(
            zigbee_bdb::BdbStatus::NotPermitted
        ))
    );
    assert!(wrong_device_store.load().unwrap().is_none());
}

#[test]
fn legacy_startup_still_dispatches_to_coordinator_resume() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = [0xAB; 8];
    state.pan_id = 0x4321;
    state.short_address = ShortAddress::COORDINATOR.0;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 0;
    state.parent_address = 0xFFFF;
    state.update_id_valid = true;
    state.network_key = [0x5A; 16];
    state.global_counter_limit = 0x400;
    state.validate().unwrap();

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_coordinator();
    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
        ShortAddress::COORDINATOR.0
    );
    assert_eq!(device.pan_id(), state.pan_id);
    assert!(device.is_joined());
}

#[test]
fn a_sensor_role_never_acts_as_a_parent() {
    // The parent operational surface (announce_parent, save/restore child
    // table, permit_joining, service_parent_commands) is now bounded on the
    // typed `ParentRole`, so a leaf `EndDevice` cannot even *name* it — the
    // calls that previously had to be proven inert at runtime no longer
    // compile on a sensor. The `compile_fail` doctest on `ZigbeeDevice`
    // covers that; here we confirm the sensor still builds and its joined
    // tick emits no parent traffic.
    let mut sensor = ZigbeeDevice::builder(MockMac::new([9; 8]))
        .device_type(DeviceType::EndDevice)
        .build();

    // A populated store is irrelevant to a sensor: it owns no child table
    // API to load it through, and its tick performs no parent maintenance.
    let mut store = crate::child_store::RamChildTableStore::new();
    let mut table = crate::child_store::PersistentChildTable::new([0x0Au8; 8]);
    table
        .push(crate::child_store::PersistentChild {
            ieee_address: [1; 8],
            short_address: 0x1234,
            rx_on_when_idle: false,
            security_capable: true,
            is_router: false,
            end_device_timeout: 8,
            removal_pending: false,
            removal_attempts: 0,
            reassignment_address: None,
            departure_pending: false,
        })
        .unwrap();
    store.store(&table).unwrap();
    assert!(store.load().unwrap().is_some());

    // The sensor is not a parent: the Parent Announce and child-table
    // persistence helpers are bounded on `ParentRole`, so it cannot even
    // name them, and its tick transmits nothing.
    block_on(sensor.tick(1, &mut []));
    assert!(sensor.mac().tx_history().is_empty());
}

#[test]
fn resume_restores_parent_address_into_mac_pib() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const PARENT_ADDRESS: ShortAddress = ShortAddress(0x3344);
    let mac = MockMac::new(IEEE_ADDRESS);
    let mut device = ZigbeeDevice::builder(mac)
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = [1; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 1;
    state.parent_address = PARENT_ADDRESS.0;
    state.network_key = [2; 16];
    state.global_counter_limit = 0x400;
    state.tclk_present = true;
    state.trust_center_address = [3; 8];
    state.trust_center_link_key = [4; 16];
    state.tclk_counter_limit = 0x400;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
        state.short_address
    );
    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacCoordShortAddress)
        )
        .unwrap(),
        PibValue::ShortAddress(PARENT_ADDRESS)
    );
    assert_eq!(
        block_on(
            device
                .mac_mut()
                .mlme_get(PibAttribute::MacAssociatedPanCoord)
        )
        .unwrap(),
        PibValue::Bool(true)
    );
    assert!(device.is_joined());
    assert!(device.bdb.is_on_network());
    device.bdb.zdo_mut().nwk_mut().set_joined(false);
    assert!(
        !device.is_joined(),
        "runtime join state must reflect operational NWK connectivity"
    );
    assert!(
        device.bdb.is_on_network(),
        "losing the parent must not erase commissioned credentials"
    );

    let mut pending_state = state;
    pending_state.rejoin_pending = true;
    let mut pending_store = RamSecurityStateStore::new();
    pending_store.store(&pending_state).unwrap();
    let mut pending_device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(
        pending_device
            .restore_security_state(&mut pending_store)
            .unwrap()
    );
    assert!(pending_device.secure_rejoin_pending());
    assert!(!pending_device.is_joined());
    block_on(pending_device.leave()).unwrap();
    assert!(!pending_device.secure_rejoin_pending());
    assert!(!pending_device.bdb.is_on_network());

    let mut reboot_store = RamSecurityStateStore::new();
    reboot_store.store(&pending_state).unwrap();
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(matches!(
        block_on(rebooted.start_or_resume_with_security_store(&mut reboot_store)),
        Err(crate::event_loop::StartError::CommissioningFailed(_))
    ));
    assert!(
        !rebooted.is_joined(),
        "persisted rejoin-pending state must not silently resume"
    );
    assert!(reboot_store.load().unwrap().unwrap().rejoin_pending);
}

/// An ESP32-C6/H2 upgraded from the legacy `LogStructuredNv` persistence
/// keeps its network: the migrated record is commissioned but has no
/// persisted unique Trust Center link key. The recoverable post-reboot
/// path therefore uses the default global key, drawn from the NWK counter
/// space, without fabricating a Trust Center identity.
#[test]
fn legacy_default_tclk_state_resumes_on_the_previous_network() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const FLOOR: u32 = 0x2400;
    const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.legacy_default_tclk = true;
    state.extended_pan_id = [0xAA; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 2;
    state.parent_address = 0x0001;
    state.update_id = 7;
    state.update_id_valid = true;
    state.network_key = [0xCC; 16];
    state.key_sequence = 3;
    state.global_counter_limit = FLOOR;
    state.tclk_counter_limit = FLOOR;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
        state.short_address,
        "a migrated installation must resume, not re-commission"
    );
    assert!(device.is_joined());
    assert_eq!(device.pan_id(), 0x1234);
    assert_eq!(device.channel(), 15);
    assert_eq!(
        device
            .bdb
            .zdo()
            .nwk()
            .security()
            .active_key()
            .map(|key| (key.key, key.seq_number)),
        Some(([0xCC; 16], 3)),
        "the previous network key must survive the format switch"
    );

    // Fresh ranges are reserved from both persisted floors, and committed,
    // before any secured frame can be sent.
    let reserved = store.load().unwrap().unwrap();
    assert!(reserved.commissioned);
    assert!(reserved.legacy_default_tclk);
    assert!(!reserved.tclk_present);
    assert_eq!(reserved.global_counter_limit, FLOOR + RESERVATION);
    assert_eq!(reserved.tclk_counter_limit, FLOOR + RESERVATION);
    let nib = device.bdb.zdo().nwk().nib();
    assert_eq!(
        nib.nwk_update_id(),
        Some(7),
        "a record that marks its update state valid restores it as \
         authoritative"
    );
    assert!(
        (FLOOR..nib.outgoing_frame_counter_limit).contains(&nib.outgoing_frame_counter),
        "the live counter resumes inside the fresh reservation (the resume \
         Device_annce consumes from it) and never below the persisted floor"
    );
    assert_eq!(nib.outgoing_frame_counter_limit, FLOOR + RESERVATION);

    // No Trust Center identity or key is fabricated: APS link-key traffic
    // falls back to the default global key over the NWK counter space.
    assert_eq!(device.bdb.zdo().aps().security().key_count(), 0);
    assert_eq!(
        device.bdb.zdo().aps().aib().aps_trust_center_address,
        [0; 8]
    );

    // A missing unique TCLK is a supported state, not corruption, and the
    // NWK reservation still extends at the low-water mark.
    assert!(!device.refresh_security_state(&mut store).unwrap());
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .outgoing_frame_counter = FLOOR + RESERVATION - 1;
    assert!(device.refresh_security_state(&mut store).unwrap());
    let extended = store.load().unwrap().unwrap();
    assert_eq!(extended.global_counter_limit, FLOOR + 2 * RESERVATION);
    assert_eq!(
        extended.tclk_counter_limit,
        FLOOR + RESERVATION,
        "there is no unique-TCLK counter in flight to extend"
    );
    assert_eq!(
        device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
        FLOOR + 2 * RESERVATION
    );

    // Rebooting on the committed record stays on the same network.
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert_eq!(
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap(),
        state.short_address
    );
    assert_eq!(rebooted.pan_id(), 0x1234);
}

/// A record migrated from a persistence format that never stored
/// `NwkUpdateId` restores as *unknown*, and stays unknown across further
/// persistence — the reboot must not be able to promote the placeholder
/// into an authoritative `0`, which would make every beacon advertising
/// `0x81..=0xFF` look stale and strand the device off its own network.
/// R22 §2.4.3.3.9: a channel change accepted from `Mgmt_NWK_Update_req`
/// is durable as soon as it is accepted (a reboot inside the delivery
/// interval resumes on the new channel) and stays durable after the
/// switch; an unjoined NIB (scan, rejoin) is never persisted.
#[test]
fn an_accepted_channel_change_is_persisted_ahead_of_the_switch() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x47];
    const FLOOR: u32 = 0x2400;

    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.legacy_default_tclk = true;
    state.extended_pan_id = [0xAA; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 2;
    state.parent_address = 0x0001;
    state.update_id = 4;
    state.update_id_valid = true;
    state.network_key = [0xCC; 16];
    state.key_sequence = 3;
    state.global_counter_limit = FLOOR;
    state.tclk_counter_limit = FLOOR;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(device.restore_security_state(&mut store).unwrap());
    device.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert!(!device.refresh_security_state(&mut store).unwrap());

    // Accepted (the ZDO handler arms the switch and adopts the ID).
    {
        let nwk = device.bdb.zdo_mut().nwk_mut();
        nwk.arm_channel_change(20);
        nwk.nib_mut().set_nwk_update_id(5);
    }
    assert!(device.refresh_security_state(&mut store).unwrap());
    let persisted = store.load().unwrap().unwrap();
    assert_eq!((persisted.channel, persisted.update_id), (20, 5));
    assert_eq!(device.bdb.zdo().nwk().nib().logical_channel, 15);

    // What a reboot before the switch would resume from.
    let before_switch = store.load().unwrap().unwrap();

    // The switch itself, after nwkNetworkBroadcastDeliveryTime.
    let nwk = device.bdb.zdo_mut().nwk_mut();
    nwk.mac_mut()
        .set_time_micros(zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US);
    block_on(nwk.process_pending_end_device_lifecycle());
    assert_eq!(nwk.nib().logical_channel, 20);
    assert!(!device.refresh_security_state(&mut store).unwrap());
    assert_eq!(store.load().unwrap().unwrap().channel, 20);

    // An unjoined NIB (a rejoin scan moving the channel) is not adopted.
    let nwk = device.bdb.zdo_mut().nwk_mut();
    nwk.set_joined(false);
    nwk.nib_mut().logical_channel = 25;
    assert!(!device.refresh_security_state(&mut store).unwrap());
    assert_eq!(store.load().unwrap().unwrap().channel, 20);

    // A reboot inside the delivery interval resumes on the new channel.
    let mut early = RamSecurityStateStore::new();
    early.store(&before_switch).unwrap();
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(rebooted.restore_security_state(&mut early).unwrap());
    assert_eq!(rebooted.bdb.zdo().nwk().nib().logical_channel, 20);
}

#[test]
fn an_unknown_persisted_update_id_restores_and_persists_as_unknown() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const FLOOR: u32 = 0x2400;
    const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.legacy_default_tclk = true;
    state.extended_pan_id = [0xAA; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 2;
    state.parent_address = 0x0001;
    // The migrated record carries no update state at all.
    state.update_id = 0;
    state.update_id_valid = false;
    state.network_key = [0xCC; 16];
    state.key_sequence = 3;
    state.global_counter_limit = FLOOR;
    state.tclk_counter_limit = FLOOR;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(device.restore_security_state(&mut store).unwrap());

    let nib = device.bdb.zdo().nwk().nib();
    assert_eq!(
        nib.nwk_update_id(),
        None,
        "an unknown persisted update state must never restore as a known 0"
    );
    assert!(!nib.update_id_valid);
    assert_eq!(
        nib.pan_id.0, 0x1234,
        "the rest of the record still restored"
    );

    // Rejoin parent selection therefore rejects nothing as stale.
    assert_eq!(
        device
            .bdb
            .zdo()
            .nwk()
            .rejoin_parent_criteria()
            .nwk_update_id,
        None
    );

    // Further persistence keeps it unknown rather than writing a known 0.
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .outgoing_frame_counter = FLOOR + RESERVATION - 1;
    assert!(device.refresh_security_state(&mut store).unwrap());
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.update_id, 0);
    assert!(!persisted.update_id_valid);

    // A reboot on that record is still unknown, not a known 0.
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(rebooted.restore_security_state(&mut store).unwrap());
    assert_eq!(rebooted.bdb.zdo().nwk().nib().nwk_update_id(), None);

    // Once the network's update state is genuinely learned — a rejoin or
    // an accepted `Mgmt_NWK_Update` — it is adopted durably.
    rebooted
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .set_nwk_update_id(0x90);
    assert!(rebooted.refresh_security_state(&mut store).unwrap());
    let learned = store.load().unwrap().unwrap();
    assert_eq!(learned.update_id, 0x90);
    assert!(learned.update_id_valid);
}

#[test]
fn staged_network_key_rotation_survives_reboot_and_switch() {
    staged_rotation_survives_reboot_and_switch(4);
}

/// A Trust Center that gave up a rotation skips its sequence. Routers and end
/// devices refused to store the switch, at every boot again.
#[test]
fn a_rotation_that_skips_a_sequence_survives_reboot_and_switch() {
    staged_rotation_survives_reboot_and_switch(5);
}

fn staged_rotation_survives_reboot_and_switch(next_sequence: u8) {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const FLOOR: u32 = 0x2400;
    const NEXT_KEY: [u8; 16] = [0xDD; 16];

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.legacy_default_tclk = true;
    state.extended_pan_id = [0xAA; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.network_key = [0xCC; 16];
    state.key_sequence = 3;
    state.global_counter_limit = FLOOR;
    state.tclk_counter_limit = FLOOR;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    assert!(device.restore_security_state(&mut store).unwrap());

    {
        let nwk = device.bdb.zdo_mut().nwk_mut();
        assert!(
            nwk.security_mut()
                .stage_network_key(NEXT_KEY, next_sequence)
        );
    }
    assert!(device.refresh_security_state(&mut store).unwrap());
    let staged = store.load().unwrap().unwrap();
    assert_eq!(staged.network_key, [0xCC; 16]);
    assert_eq!(staged.key_sequence, 3);
    assert!(staged.staged_network_key_present);
    assert_eq!(staged.staged_network_key, NEXT_KEY);
    assert_eq!(staged.staged_key_sequence, next_sequence);

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(rebooted.restore_security_state(&mut store).unwrap());
    assert_eq!(
        rebooted
            .bdb
            .zdo()
            .nwk()
            .security()
            .staged_key()
            .unwrap()
            .key,
        NEXT_KEY
    );
    {
        let nwk = rebooted.bdb.zdo_mut().nwk_mut();
        assert!(nwk.security_mut().activate_network_key(next_sequence));
        nwk.nib_mut().active_key_seq_number = next_sequence;
    }
    assert!(rebooted.refresh_security_state(&mut store).unwrap());
    let switched = store.load().unwrap().unwrap();
    assert_eq!(switched.network_key, NEXT_KEY);
    assert_eq!(switched.key_sequence, next_sequence);
    assert!(switched.staged_network_key_present);
    assert_eq!(switched.staged_network_key, [0xCC; 16]);
    assert_eq!(switched.staged_key_sequence, 3);
    assert!(switched.secondary_network_key_is_previous);

    let mut switched_reboot = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    assert!(switched_reboot.restore_security_state(&mut store).unwrap());
    let security = switched_reboot.bdb.zdo().nwk().security();
    assert_eq!(security.active_key().unwrap().key, NEXT_KEY);
    assert_eq!(security.secondary_key().unwrap().key, [0xCC; 16]);
    assert!(security.staged_key().is_none());
}

/// If the Trust Center later transports a unique link key to a migrated
/// node, the APS layer installs it with an outgoing counter of zero and no
/// reservation. That must become durable before it is used, and the
/// transitional marker must go away with it.
#[test]
fn a_runtime_trust_center_key_is_adopted_into_the_durable_store() {
    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const TC_ADDRESS: [u8; 8] = [0x11; 8];
    const FLOOR: u32 = 0x2400;
    const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.legacy_default_tclk = true;
    state.extended_pan_id = [0xAA; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.network_key = [0xCC; 16];
    state.global_counter_limit = FLOOR;
    state.tclk_counter_limit = FLOOR;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    assert!(device.restore_security_state(&mut store).unwrap());

    // What `Apsde::handle_transport_key` stages for durable adoption.
    device
        .bdb
        .zdo_mut()
        .aps_mut()
        .security_mut()
        .add_key(zigbee_aps::security::ApsLinkKeyEntry {
            partner_address: TC_ADDRESS,
            key: [0xDD; 16],
            key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0,
            incoming_frame_counter: 7,
            incoming_frame_counter_valid: true,
        })
        .unwrap();

    assert!(device.refresh_security_state(&mut store).unwrap());
    let adopted = store.load().unwrap().unwrap();
    assert!(adopted.commissioned);
    assert!(adopted.tclk_present);
    assert!(
        !adopted.legacy_default_tclk,
        "the transitional marker retires once a real key exists"
    );
    assert_eq!(adopted.trust_center_address, TC_ADDRESS);
    assert_eq!(adopted.trust_center_link_key, [0xDD; 16]);
    assert_eq!(adopted.tclk_incoming_counter, 7);
    assert!(adopted.tclk_incoming_counter_valid);
    // Continues above the migrated floor, never from the live zero.
    assert_eq!(
        adopted.tclk_counter_limit,
        FLOOR + RESERVATION + RESERVATION
    );

    let entry = device
        .bdb
        .zdo()
        .aps()
        .security()
        .find_key(
            &TC_ADDRESS,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
        )
        .expect("adopted key stays installed");
    assert_eq!(entry.outgoing_frame_counter, FLOOR + RESERVATION);
    assert_eq!(
        entry.outgoing_frame_counter_limit,
        adopted.tclk_counter_limit
    );

    // Steady state afterwards: nothing left to persist, and the record now
    // validates as an ordinary commissioned network.
    assert!(!device.refresh_security_state(&mut store).unwrap());
    assert_eq!(adopted.validate(), Ok(()));

    device
        .bdb
        .zdo_mut()
        .aps_mut()
        .security_mut()
        .add_key(zigbee_aps::security::ApsLinkKeyEntry {
            partner_address: TC_ADDRESS,
            key: [0xEE; 16],
            key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    assert!(device.refresh_security_state(&mut store).unwrap());
    let replaced = store.load().unwrap().unwrap();
    assert_eq!(replaced.trust_center_link_key, [0xEE; 16]);
    assert_eq!(
        replaced.tclk_counter_limit,
        adopted.tclk_counter_limit + RESERVATION
    );
    let live = device
        .bdb
        .zdo()
        .aps()
        .security()
        .find_key(
            &TC_ADDRESS,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
        )
        .unwrap();
    assert_eq!(live.outgoing_frame_counter, adopted.tclk_counter_limit);
    assert_eq!(
        live.outgoing_frame_counter_limit,
        replaced.tclk_counter_limit
    );
}

#[test]
fn factory_reset_clears_credentials_and_preserves_counter_bounds() {
    let mut device = ZigbeeDevice::builder(MockMac::new([0x99; 8]))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = [0x11; 8];
    state.pan_id = 0x1234;
    state.short_address = 0x5678;
    state.ieee_address = [0x99; 8];
    state.network_key = [0xA5; 16];
    state.staged_network_key_present = true;
    state.staged_network_key = [0xC3; 16];
    state.tclk_present = true;
    state.trust_center_address = [0x22; 8];
    state.trust_center_link_key = [0x5A; 16];
    state.rejoin_pending = true;
    state.global_counter_limit = 0x2A400;
    state.tclk_counter_limit = 0x4804;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    device.factory_reset_security_state(&mut store).unwrap();

    let mut expected = PersistentSecurityState::empty();
    expected.global_counter_limit = state.global_counter_limit;
    expected.tclk_counter_limit = state.tclk_counter_limit;
    assert_eq!(store.load().unwrap(), Some(expected));
}

#[test]
fn identity_change_clears_credentials_and_preserves_counter_bounds() {
    const CURRENT_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x99];
    const OLD_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];

    let mut device = ZigbeeDevice::builder(MockMac::new(CURRENT_IEEE))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.ieee_address = OLD_IEEE;
    state.network_key = [0xA5; 16];
    state.trust_center_link_key = [0x5A; 16];
    state.global_counter_limit = 0x2400;
    state.tclk_counter_limit = 0x1800;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    assert!(
        device
            .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
            .unwrap()
    );
    let reset = store.load().unwrap().unwrap();
    assert!(!reset.commissioned);
    assert_eq!(reset.ieee_address, [0; 8]);
    assert_eq!(reset.network_key, [0; 16]);
    assert_eq!(reset.trust_center_link_key, [0; 16]);
    assert_eq!(reset.global_counter_limit, 0x2400);
    assert_eq!(reset.tclk_counter_limit, 0x1800);
    assert!(
        !device
            .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
            .unwrap()
    );
}

#[test]
fn matching_configured_identity_preserves_commissioned_state_before_start() {
    const CURRENT_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x99];

    let mut device = ZigbeeDevice::builder(MockMac::new(CURRENT_IEEE))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.ieee_address = CURRENT_IEEE;
    state.network_key = [0xA5; 16];
    state.global_counter_limit = 0x2400;

    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    assert!(
        !device
            .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
            .unwrap()
    );
    assert_eq!(store.load().unwrap(), Some(state));
}

#[test]
fn durable_router_resume_does_not_reannounce_or_rejoin() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
        OUR_SHORT
    );
    assert!(device.mac().tx_history().is_empty());
    assert!(device.is_joined());
}

#[test]
fn factory_reset_clears_live_security_and_preserves_counter_bounds() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let preserved = store.load().unwrap().unwrap();

    assert!(device.bdb().zdo().nwk().security().active_key().is_some());
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
    let _ = device.remote_reporting.record(1, 0x0402);
    assert_eq!(device.remote_reporting_cluster_count(1), 1);

    block_on(device.factory_reset_with_security_store(&mut store)).unwrap();

    assert!(!device.is_joined());
    assert!(!device.bdb().is_on_network());
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
    assert!(device.bdb().zdo().nwk().security().active_key().is_none());
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
    let reset = store.load().unwrap().unwrap();
    assert!(!reset.commissioned);
    assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
    assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
}

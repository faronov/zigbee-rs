//! Reporting persistence, factory reset and replay-floor durability.

use super::*;

/// Reporting persistence restores only on the same joined network and
/// writes only when the engine configuration changed.
#[test]
fn reporting_persistence_restores_matching_network_and_writes_on_change() {
    use crate::reporting_store::{RamReportingStore, ReportingPersistence};
    use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};

    let temperature = |max_interval| ReportingConfig {
        direction: ReportDirection::Send,
        attribute_id: zigbee_zcl::AttributeId(0),
        data_type: zigbee_zcl::data_types::ZclDataType::I16,
        min_interval: 30,
        max_interval,
        reportable_change: Some(zigbee_zcl::data_types::ZclValue::I16(50)),
    };
    let max_interval = |device: &ZigbeeDevice<MockMac>| {
        device
            .reporting()
            .get_config(1, 0x0402, ReportDirection::Send, zigbee_zcl::AttributeId(0))
            .unwrap()
            .max_interval
    };

    let mut unjoined = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut persistence = ReportingPersistence::new(RamReportingStore::new());
    assert_eq!(persistence.restore(&mut unjoined), Ok(0));
    assert_eq!(persistence.sync(&mut unjoined), Ok(false));
    assert_eq!(unjoined.joined_extended_pan_id(), None);

    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut security)).unwrap();
    assert_eq!(device.joined_extended_pan_id(), Some([1; 8]));

    // Product defaults: nothing stored yet, nothing written.
    device
        .reporting_mut()
        .configure_for_cluster(1, 0x0402, temperature(300))
        .unwrap();
    assert_eq!(persistence.restore(&mut device), Ok(0));
    assert_eq!(persistence.sync(&mut device), Ok(false));

    // A coordinator Configure Reporting is written exactly once.
    device
        .reporting_mut()
        .configure_for_cluster(1, 0x0402, temperature(900))
        .unwrap();
    assert_eq!(persistence.sync(&mut device), Ok(true));
    assert_eq!(persistence.sync(&mut device), Ok(false));
    assert_eq!(persistence.store_mut().writes, 1);

    // After a reboot the defaults are replaced by the stored value.
    let store = core::mem::take(persistence.store_mut());
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(rebooted.start_or_resume_with_security_store(&mut security)).unwrap();
    rebooted
        .reporting_mut()
        .configure_for_cluster(1, 0x0402, temperature(300))
        .unwrap();
    let mut persistence = ReportingPersistence::new(store);
    assert_eq!(persistence.restore(&mut rebooted), Ok(1));
    assert_eq!(max_interval(&rebooted), 900);
    assert_eq!(persistence.sync(&mut rebooted), Ok(false));

    // A snapshot from another network is never applied.
    let store = core::mem::take(persistence.store_mut());
    let mut foreign_state = commissioned_state();
    foreign_state.extended_pan_id = [2; 8];
    let mut foreign_security = RamSecurityStateStore::new();
    foreign_security.store(&foreign_state).unwrap();
    let mut foreign = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(foreign.start_or_resume_with_security_store(&mut foreign_security)).unwrap();
    foreign
        .reporting_mut()
        .configure_for_cluster(1, 0x0402, temperature(300))
        .unwrap();
    let mut persistence = ReportingPersistence::new(store);
    assert_eq!(persistence.restore(&mut foreign), Ok(0));
    assert_eq!(max_interval(&foreign), 300);
}

/// Poll Control values a coordinator changed are persisted with the
/// reporting snapshot, restored on the same network only and refused if
/// outside the product's limits.
#[test]
fn reporting_persistence_carries_poll_control_values() {
    use crate::reporting_store::{RamReportingStore, ReportingPersistence};
    use zigbee_zcl::clusters::Cluster;
    use zigbee_zcl::clusters::poll_control::{
        ATTR_CHECK_IN_INTERVAL, PollControlCluster, PollControlConfig, PollControlState,
    };
    use zigbee_zcl::data_types::ZclValue;

    const PRODUCT: PollControlConfig = PollControlConfig {
        check_in_interval: 14400,
        long_poll_interval: 120,
        short_poll_interval: 1,
        fast_poll_timeout: 40,
        check_in_interval_min: 480,
        long_poll_interval_min: 120,
        fast_poll_timeout_max: 240,
        long_poll_interval_max: 240,
        check_in_response_timeout: 32,
    };
    let joined = |security: &mut RamSecurityStateStore| {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(security)).unwrap();
        device
    };
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_state()).unwrap();

    let mut device = joined(&mut security);
    let mut poll = PollControlCluster::with_config(PRODUCT);
    let mut persistence = ReportingPersistence::new(RamReportingStore::new());
    assert_eq!(
        persistence.restore_with(&mut device, Some(&mut poll)),
        Ok(0)
    );
    // Defaults are not written; a coordinator write is, once.
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(false)
    );
    poll.attributes_mut()
        .set(ATTR_CHECK_IN_INTERVAL, ZclValue::U32(7200))
        .unwrap();
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(true)
    );
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(false)
    );
    let changed = poll.state();

    // Reboot on the same network: restored.
    let store = core::mem::take(persistence.store_mut());
    let mut rebooted = joined(&mut security);
    let mut fresh = PollControlCluster::with_config(PRODUCT);
    let mut persistence = ReportingPersistence::new(store);
    assert_eq!(
        persistence.restore_with(&mut rebooted, Some(&mut fresh)),
        Ok(0)
    );
    assert_eq!(fresh.state(), changed);
    assert_eq!(
        persistence.sync_with(&mut rebooted, Some(&mut fresh)),
        Ok(false)
    );

    // A product with tighter limits refuses the stored state.
    let store = core::mem::take(persistence.store_mut());
    let mut rebooted = joined(&mut security);
    let mut strict = PollControlCluster::with_config(PollControlConfig {
        check_in_interval_min: 9600,
        ..PRODUCT
    });
    let mut persistence = ReportingPersistence::new(store);
    persistence
        .restore_with(&mut rebooted, Some(&mut strict))
        .unwrap();
    assert_eq!(strict.state().check_in_interval, 14400);

    // Another network: not applied.
    let store = core::mem::take(persistence.store_mut());
    let mut foreign_state = commissioned_state();
    foreign_state.extended_pan_id = [2; 8];
    let mut foreign_security = RamSecurityStateStore::new();
    foreign_security.store(&foreign_state).unwrap();
    let mut foreign = joined(&mut foreign_security);
    let mut other = PollControlCluster::with_config(PRODUCT);
    let mut persistence = ReportingPersistence::new(store);
    persistence
        .restore_with(&mut foreign, Some(&mut other))
        .unwrap();
    assert_eq!(
        other.state(),
        PollControlState {
            check_in_interval: 14400,
            long_poll_interval: 120,
            short_poll_interval: 1,
            fast_poll_timeout: 40,
        }
    );
}

/// A sensor that boots while its parent is away starts on the product's
/// defaults, but the rejoin brings back what the hub had configured instead
/// of storing the defaults over it. A leave gives the stored settings up.
#[test]
fn reporting_waits_for_the_rejoin_after_a_boot_without_a_parent() {
    use crate::reporting_store::{RamReportingStore, ReportingPersistence};
    use zigbee_zcl::clusters::Cluster;
    use zigbee_zcl::clusters::poll_control::{ATTR_CHECK_IN_INTERVAL, PollControlCluster};
    use zigbee_zcl::data_types::{ZclDataType, ZclValue};
    use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};

    let configure = |device: &mut ZigbeeDevice<MockMac>, max_interval| {
        let config = ReportingConfig {
            direction: ReportDirection::Send,
            attribute_id: zigbee_zcl::AttributeId(0),
            data_type: ZclDataType::I16,
            min_interval: 30,
            max_interval,
            reportable_change: Some(ZclValue::I16(50)),
        };
        device
            .reporting_mut()
            .configure_for_cluster(1, 0x0402, config)
            .unwrap();
    };
    let max_interval = |device: &ZigbeeDevice<MockMac>| {
        let (_, _, config) = device.reporting().configs().next().unwrap();
        config.max_interval
    };

    // The hub's settings are stored while joined.
    let mut device = resumed_device(DeviceType::EndDevice);
    let mut poll = PollControlCluster::new();
    configure(&mut device, 300);
    let mut persistence = ReportingPersistence::new(RamReportingStore::new());
    persistence
        .restore_with(&mut device, Some(&mut poll))
        .unwrap();
    configure(&mut device, 900);
    poll.attributes_mut()
        .set(ATTR_CHECK_IN_INTERVAL, ZclValue::U32(7_200))
        .unwrap();
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(true)
    );
    let configured = poll.state();

    // Boot into a pending rejoin with no parent in range.
    let mut state = commissioned_state();
    state.rejoin_pending = true;
    let boot = |persistence: &mut ReportingPersistence<RamReportingStore>| {
        let mut security = RamSecurityStateStore::new();
        security.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        assert!(block_on(device.start_or_resume_with_security_store(&mut security)).is_err());
        assert!(!device.is_joined());
        configure(&mut device, 300);
        let mut poll = PollControlCluster::new();
        let mut rebooted = ReportingPersistence::new(core::mem::take(persistence.store_mut()));
        assert_eq!(rebooted.restore_with(&mut device, Some(&mut poll)), Ok(0));
        assert_eq!(rebooted.sync_with(&mut device, Some(&mut poll)), Ok(false));
        (device, poll, rebooted)
    };
    let (mut device, mut poll, mut persistence) = boot(&mut persistence);
    assert_eq!(max_interval(&device), 300);

    // The rejoin succeeds.
    device.bdb.attributes_mut().node_is_on_a_network = true;
    device.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(false)
    );
    assert_eq!(max_interval(&device), 900);
    assert_eq!(poll.state(), configured);
    assert_eq!(persistence.store_mut().writes, 1);

    // Same boot, but the device leaves and is commissioned again.
    let (mut device, mut poll, mut persistence) = boot(&mut persistence);
    block_on(device.leave()).unwrap();
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(false)
    );
    device.bdb.zdo_mut().nwk_mut().nib_mut().extended_pan_id = state.extended_pan_id;
    device.bdb.attributes_mut().node_is_on_a_network = true;
    device.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert_eq!(
        persistence.sync_with(&mut device, Some(&mut poll)),
        Ok(true)
    );
    assert_eq!(max_interval(&device), 300);
}

/// `factory_reset(None)` — what `UserAction::FactoryReset` runs from the
/// plain tick loop — tears down exactly as much as the store-backed reset,
/// marks the state dirty, and never lets the outgoing NWK counter regress.
#[test]
fn factory_reset_without_store_clears_network_state_and_keeps_counter_floor() {
    let mut store = RamSecurityStateStore::new();
    let mut device = device_with_pending_binding_response(&mut store);
    device.queue_global_response(0x0000, 1, 1, 0x0006, 7, 0x01, &[0x00]);
    assert!(!device.pending_responses.is_empty());
    device.clear_state_dirty();
    let floor = device.bdb().zdo().nwk().nib().outgoing_frame_counter;
    assert!(floor > 0);

    block_on(device.factory_reset(None));

    assert!(!device.binding_persistence_pending());
    assert!(device.pending_responses.is_empty());
    assert!(device.state_dirty());
    assert!(!device.is_joined());
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
    assert!(device.bdb().zdo().aps().binding_table().is_empty());
    let nib = device.bdb().zdo().nwk().nib();
    assert_eq!(nib.outgoing_frame_counter, floor);
    assert_eq!(
        nib.outgoing_frame_counter_limit, floor,
        "no frame may be secured before a new reservation"
    );
}

#[test]
fn store_backed_factory_reset_drops_pending_binding_response() {
    let mut store = RamSecurityStateStore::new();
    let mut device = device_with_pending_binding_response(&mut store);
    let floor = device.bdb().zdo().nwk().nib().outgoing_frame_counter;

    block_on(device.factory_reset_with_security_store(&mut store)).unwrap();

    assert!(!device.binding_persistence_pending());
    assert!(!device.state_dirty());
    assert!(device.bdb().zdo().nwk().nib().outgoing_frame_counter >= floor);
    assert!(!store.load().unwrap().unwrap().commissioned);
}

/// Legacy NV loses every network item except the outgoing-counter floor.
#[test]
fn legacy_nv_factory_reset_keeps_the_frame_counter_floor() {
    use crate::nv_storage::{NvItemId, NvStorage};
    let mut nv = crate::nv_storage::RamNvStorage::new();
    nv.write(NvItemId::NwkFrameCounter, &0x1234u32.to_le_bytes())
        .unwrap();
    nv.write(NvItemId::BdbNodeIsOnNetwork, &[1]).unwrap();
    nv.write(NvItemId::NwkKey, &NETWORK_KEY).unwrap();
    let mut device = resumed_device(DeviceType::EndDevice);

    block_on(device.factory_reset(Some(&mut nv)));

    let mut buf = [0u8; 16];
    assert_eq!(nv.read(NvItemId::NwkFrameCounter, &mut buf), Ok(4));
    assert_eq!(&buf[..4], &0x1234u32.to_le_bytes());
    assert!(nv.read(NvItemId::BdbNodeIsOnNetwork, &mut buf).is_err());
    assert!(nv.read(NvItemId::NwkKey, &mut buf).is_err());
}

#[test]
fn nwk_replay_floor_is_ram_only_monotonic_in_a_boot_and_forgotten_on_reboot() {
    const FRAME_COUNTER: u32 = 0x1234;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    store.store_calls = 0;
    store.replay_calls = 0;

    let data = |counter| {
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &[0xFF],
            counter,
            true,
        )
    };
    assert!(
        block_on(device.process_incoming_with_security_store(
            &indication(data(FRAME_COUNTER)),
            &mut [],
            &mut store,
        ))
        .unwrap()
        .is_none()
    );
    // Accepting a NWK frame touches no persistent storage.
    assert_eq!(store.replay_calls, 0);
    assert_eq!(store.store_calls, 0);
    assert!(
        !device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, FRAME_COUNTER)
    );

    // Within the boot the RAM floor is authoritative: equal and older
    // counters are rejected.
    for stale in [FRAME_COUNTER, FRAME_COUNTER - 1] {
        block_on(device.process_incoming_with_security_store(
            &indication(data(stale)),
            &mut [],
            &mut store,
        ))
        .unwrap();
    }
    assert_eq!(device.nwk_rx_security_stats().replay_rejections, 2);
    assert_eq!(store.replay_calls, 0);
    let mut persisted = 0;
    store
        .visit_replay_counters(&mut |_| persisted += 1)
        .unwrap();
    assert_eq!(persisted, 0);

    // A reboot forgets the NWK floor; the same counter is accepted again
    // (the documented trade-off shared with other Zigbee stacks).
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    assert!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .security()
            .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, FRAME_COUNTER)
    );
    block_on(rebooted.process_incoming_with_security_store(
        &indication(data(FRAME_COUNTER)),
        &mut [],
        &mut store,
    ))
    .unwrap();
    assert_eq!(rebooted.nwk_rx_security_stats().replay_rejections, 0);
    assert_eq!(store.replay_calls, 0);
}

#[test]
fn reboot_forgets_nwk_floors_but_restores_aps_floors() {
    const NWK_COUNTER: u32 = 0x40;
    const APS_COUNTER: u32 = 0x2345;
    const OTHER_DEVICE: [u8; 8] = [0x77; 8];

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    store.replay_calls = 0;

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
    block_on(device.process_incoming_with_security_store(
        &indication(nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            NWK_COUNTER,
            true,
        )),
        &mut [],
        &mut store,
    ))
    .unwrap();
    // Exactly one durable append: the APS TCLK floor.
    assert_eq!(store.replay_calls, 1);
    let mut persisted = heapless::Vec::<PersistentReplayCounter, 4>::new();
    store
        .visit_replay_counters(&mut |replay| persisted.push(replay).unwrap())
        .unwrap();
    assert_eq!(persisted.len(), 1);
    assert!(matches!(persisted[0], PersistentReplayCounter::Aps(_)));

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    assert!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .security()
            .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, NWK_COUNTER),
        "NWK floors are RAM-only"
    );
    assert!(
        !rebooted.bdb().zdo().aps().security().check_frame_counter(
            &COORDINATOR_IEEE,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            APS_COUNTER
        ),
        "APS floors stay durable"
    );
}

#[test]
fn aps_tclk_replay_floor_survives_restart_and_precedes_dispatch() {
    const APS_COUNTER: u32 = 0x2345;
    const OTHER_DEVICE: [u8; 8] = [0x77; 8];

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    assert!(
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap()
        .is_none()
    );

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    let restored = rebooted
        .bdb()
        .zdo()
        .aps()
        .security()
        .find_key(
            &COORDINATOR_IEEE,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
        )
        .unwrap();
    assert!(restored.incoming_frame_counter_valid);
    assert_eq!(restored.incoming_frame_counter, APS_COUNTER);

    // A fresh NWK counter lets the frame reach APS, where the persisted
    // TCLK floor rejects the repeated APS nonce before command dispatch.
    let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
    let replay = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        2,
        true,
    );
    assert!(
        block_on(rebooted.process_incoming_with_security_store(
            &indication(replay),
            &mut [],
            &mut store,
        ))
        .unwrap()
        .is_none()
    );
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap()
            .incoming_frame_counter,
        APS_COUNTER
    );

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x32, APS_COUNTER + 1);
    let newer = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        3,
        true,
    );
    assert!(
        block_on(rebooted.process_incoming_with_security_store(
            &indication(newer),
            &mut [],
            &mut store,
        ))
        .unwrap()
        .is_none()
    );
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap()
            .incoming_frame_counter,
        APS_COUNTER + 1
    );
}

#[cfg(feature = "router")]
#[test]
fn durable_security_indication_precedes_replay_commit_and_ack() {
    const APS_FRAME_COUNTER: u32 = 0x3456;
    const CHILD: [u8; 8] = [0x77; 8];

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.bdb.zdo_mut().nwk_mut().nib_mut().permit_joining = true;
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .handle_child_association(
            CHILD,
            zigbee_mac::CapabilityInfo {
                device_type_ffd: false,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    device.mac_mut().clear_tx_history();

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(CHILD, 0x41, APS_FRAME_COUNTER);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();
    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::ApsSecurityIndication(
            zigbee_aps::apsme::ApsmeSecurityIndication::RemoveDevice(_)
        ))
    ));
    assert!(device.security_indication_persistence_pending());
    assert!(device.mac().tx_history().is_empty());
    assert_ne!(
        device
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap()
            .incoming_frame_counter,
        APS_FRAME_COUNTER
    );

    let replay = device.pending_security_indication_replay().unwrap();
    store
        .commit_replay_counter(PersistentReplayCounter::Aps(replay))
        .unwrap();
    block_on(device.complete_security_indication_persistence());
    assert_eq!(device.mac().tx_history().len(), 1);
    assert_eq!(
        device
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap()
            .incoming_frame_counter,
        APS_FRAME_COUNTER
    );

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    rebooted.mac_mut().clear_tx_history();
    let (aps_payload, aps_len) = tc_remove_device_aps_payload(CHILD, 0x41, APS_FRAME_COUNTER);
    let replayed = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        2,
        true,
    );
    assert!(
        block_on(rebooted.process_incoming_with_security_store(
            &indication(replayed),
            &mut [],
            &mut store,
        ))
        .unwrap()
        .is_none()
    );
    assert_eq!(
        rebooted.mac().tx_history().len(),
        1,
        "an authenticated replay is dropped but re-acknowledged after reboot"
    );
    assert!(!rebooted.security_indication_persistence_pending());
}

#[cfg(feature = "router")]
#[test]
fn replay_persistence_failure_prevents_ack_and_application_side_effects() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .endpoint(
            1,
            0x0104,
            zigbee_zcl::DeviceId::MAINS_POWER_OUTLET,
            |endpoint| endpoint.cluster_server(zigbee_zcl::ClusterId::ON_OFF),
        )
        .build_router();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    store.fail_replay = true;

    let mut on_off = zigbee_zcl::clusters::on_off::OnOffCluster::new();
    zigbee_zcl::clusters::Cluster::handle_command(
        &mut on_off,
        zigbee_zcl::clusters::on_off::CMD_ON,
        &[],
    )
    .unwrap();
    let request = zigbee_zcl::frame::ZclFrame::new_cluster_specific(
        0x52,
        zigbee_zcl::clusters::on_off::CMD_OFF,
        zigbee_zcl::ClusterDirection::ClientToServer,
        false,
    );
    let mut zcl = [0u8; 16];
    let zcl_len = request.serialize(&mut zcl).unwrap();
    // NWK floors are RAM-only, so the durable replay commit that gates
    // the side effects belongs to the APS (TCLK) security of the frame.
    let aps = tclk_secured_unicast_payload(
        1,
        1,
        zigbee_zcl::ClusterId::ON_OFF.0,
        0x0104,
        0x21,
        0x77,
        &zcl[..zcl_len],
    );
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        aps.as_slice(),
        9,
        true,
    );
    let mut clusters = [crate::ClusterRef {
        endpoint: 1,
        cluster: &mut on_off,
    }];

    assert!(matches!(
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut clusters,
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));
    assert!(on_off.is_on(), "ZCL dispatch must wait for replay commit");
    assert!(
        device.mac().tx_history().is_empty(),
        "APS ACK and Default Response must not precede replay durability"
    );
    assert_eq!(store.replay_calls, 1);
    let mut persisted = 0;
    store
        .visit_replay_counters(&mut |_| persisted += 1)
        .unwrap();
    assert_eq!(persisted, 0);
}

#[test]
fn secured_rejoin_keeps_its_nwk_floor_in_ram_without_a_replay_append() {
    const REJOIN_COUNTER: u32 = 0x55;
    const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(REJOIN_COUNTER, NEW_SHORT, 0),
        ShortAddress(OUR_SHORT),
    ));
    // A failing replay append is never reached: the rejoin response
    // floor is RAM-only.
    store.fail_replay = true;
    store.replay_calls = 0;

    assert_eq!(
        block_on(device.secure_rejoin_with_security_store(&mut store)).unwrap(),
        NEW_SHORT.0
    );
    assert!(device.is_joined());
    assert!(!store.load().unwrap().unwrap().rejoin_pending);
    assert_eq!(store.replay_calls, 0);
    let mut persisted = 0;
    store
        .visit_replay_counters(&mut |_| persisted += 1)
        .unwrap();
    assert_eq!(persisted, 0);
    let security = device.bdb().zdo().nwk().security();
    assert!(security.has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE));
    assert!(!security.check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, REJOIN_COUNTER));
    assert!(security.check_frame_counter_for_key(
        &COORDINATOR_IEEE,
        KEY_SEQUENCE,
        REJOIN_COUNTER + 1
    ));
}

#[test]
fn network_key_epoch_keeps_live_nwk_floors_until_the_transition_commits() {
    const NEXT_KEY: [u8; 16] = [0x3C; 16];
    const NEXT_SEQUENCE: u8 = KEY_SEQUENCE + 1;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let data = |counter| {
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &[0xFF],
            counter,
            true,
        )
    };
    let transport_key = |nwk_counter, aps_counter| {
        let (aps, aps_len) =
            network_transport_key_aps_payload(NEXT_KEY, NEXT_SEQUENCE, [4; 16], aps_counter);
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps[..aps_len],
            nwk_counter,
            true,
        )
    };
    block_on(device.process_incoming_with_security_store(
        &indication(data(0x100)),
        &mut [],
        &mut store,
    ))
    .unwrap();

    // A key update whose snapshot cannot be committed fails closed and
    // keeps the live NWK floor of the active epoch.
    store.fail_staged_network_key = Some(NEXT_KEY);
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(
            &indication(transport_key(0x101, 8)),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));
    assert!(!store.load().unwrap().unwrap().staged_network_key_present);
    // Further receive stays fenced until the snapshot commits.
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(
            &indication(data(0x103)),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));
    assert!(
        !device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, 0x101)
    );

    // The committed update opens a fresh domain for the new sequence and
    // still keeps the active domain's floor.
    store.fail_staged_network_key = None;
    block_on(device.process_incoming_with_security_store(
        &indication(transport_key(0x102, 9)),
        &mut [],
        &mut store,
    ))
    .unwrap();
    block_on(device.process_incoming_with_security_store(
        &indication(data(0x101)),
        &mut [],
        &mut store,
    ))
    .unwrap();
    assert_eq!(device.nwk_rx_security_stats().replay_rejections, 1);
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.staged_network_key_present);
    assert_eq!(persisted.staged_network_key, NEXT_KEY);
    let security = device.bdb().zdo().nwk().security();
    assert!(!security.check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, 0x102));
    assert!(!security.has_frame_counter_for_key(&COORDINATOR_IEEE, NEXT_SEQUENCE));

    // Activating the new key retains the previous key's floor; a later
    // key that displaces the previous key retires its RAM domain.
    let nwk = device.bdb.zdo_mut().nwk_mut();
    assert!(nwk.switch_active_network_key(NEXT_SEQUENCE));
    assert!(
        nwk.security()
            .has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE)
    );
    assert!(
        nwk.security_mut()
            .stage_network_key([0x4D; 16], NEXT_SEQUENCE + 1)
    );
    assert!(
        !nwk.security()
            .has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE)
    );
    assert_eq!(store.replay_calls, 1, "only the APS Transport-Key floor");
}

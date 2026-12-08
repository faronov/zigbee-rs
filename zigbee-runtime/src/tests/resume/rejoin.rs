//! Secured and Trust Center rejoin and their fallback policy.

use super::*;

#[test]
fn persisted_centralized_rejoin_falls_back_to_trust_center_rejoin() {
    const CURRENT_KEY: [u8; 16] = [0x9A; 16];
    const CURRENT_SEQUENCE: u8 = 5;
    const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

    let mut state = commissioned_state();
    state.rejoin_pending = true;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x55, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
        NEW_SHORT,
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too
    // (MockMac pops with swap_remove: the last entry is delivered second).
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x65, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    let result = block_on(device.start_or_resume_with_security_store(&mut store));
    assert_eq!(
        result,
        Ok(NEW_SHORT.0),
        "diagnostics={:?}, tx={}, active_key={:?}",
        device.steering_diagnostics(),
        device.mac().tx_history().len(),
        device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .map(|entry| (entry.seq_number, entry.key))
    );
    assert!(device.is_joined());
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.commissioned);
    assert!(!persisted.rejoin_pending);
    assert_eq!(persisted.short_address, NEW_SHORT.0);
    assert_eq!(persisted.network_key, CURRENT_KEY);
    assert_eq!(persisted.key_sequence, CURRENT_SEQUENCE);
    assert_eq!(persisted.trust_center_link_key, [4; 16]);
    assert_eq!(persisted.tclk_incoming_counter, 7);
    assert!(persisted.tclk_incoming_counter_valid);

    let history = device.mac().tx_history();
    assert!(history.len() >= 4);
    // Secured stage on the last channel, secured widened stage, then
    // the unsecured Trust Center rejoin request.
    for secured in &history[..2] {
        let (secured_request, _) =
            zigbee_nwk::frames::NwkHeader::parse(secured.payload.as_slice()).unwrap();
        assert!(secured_request.frame_control.security);
    }
    let (tc_request, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[2].payload.as_slice()).unwrap();
    assert!(!tc_request.frame_control.security);
    assert_eq!(
        device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .key,
        CURRENT_KEY
    );
}

#[test]
fn application_secure_rejoin_falls_back_to_trust_center_rejoin() {
    // `ZigbeeNode::secure_rejoin()` is what applications call after a
    // Leave-with-rejoin or a lost parent. It used to stop after the
    // secured attempt, so a device that missed a key rotation could only
    // recover through the runtime's own retry timer.
    use crate::node::ZigbeeNode;
    use crate::profile::{DeviceProfile, RangeExtender};

    const CURRENT_KEY: [u8; 16] = [0x9C; 16];
    const CURRENT_SEQUENCE: u8 = 5;
    const NEW_SHORT: ShortAddress = ShortAddress(0x6791);

    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    device.mac_mut().add_beacon(rejoin_beacon());
    // The parent refuses the secured rejoin (stale key) ...
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x57, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    // ... and accepts the Trust Center rejoin with the current key.
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
        NEW_SHORT,
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too
    // (MockMac pops with swap_remove: the last entry is delivered second).
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x67, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    let mut profile = DeviceProfile::new(
        1,
        zigbee_aps::PROFILE_HOME_AUTOMATION,
        zigbee_zcl::DeviceId::RANGE_EXTENDER,
        RangeExtender,
    );
    let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    assert_eq!(block_on(node.secure_rejoin()), Ok(NEW_SHORT.0));

    assert!(device.is_joined());
    let history = device.mac().tx_history();
    // Secured stage on the last channel, secured widened stage, then
    // the unsecured Trust Center rejoin request.
    for secured in &history[..2] {
        let (secured_request, _) =
            zigbee_nwk::frames::NwkHeader::parse(secured.payload.as_slice()).unwrap();
        assert!(secured_request.frame_control.security);
    }
    let (tc_request, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[2].payload.as_slice()).unwrap();
    assert!(!tc_request.frame_control.security);
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.network_key, CURRENT_KEY);
    assert_eq!(persisted.short_address, NEW_SHORT.0);
    assert!(!persisted.rejoin_pending);
}

#[test]
fn application_secure_rejoin_never_falls_back_on_distributed_networks() {
    use crate::node::ZigbeeNode;
    use crate::profile::{DeviceProfile, RangeExtender};

    let mut state = commissioned_state();
    state.node_join_link_key_type =
        zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
    state.tclk_present = false;
    state.trust_center_address = [0xFF; 8];
    state.trust_center_link_key = [0; 16];
    state.tclk_counter_limit = 0;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x58, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    let mut profile = DeviceProfile::new(
        1,
        zigbee_aps::PROFILE_HOME_AUTOMATION,
        zigbee_zcl::DeviceId::RANGE_EXTENDER,
        RangeExtender,
    );
    let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    assert!(matches!(
        block_on(node.secure_rejoin()),
        Err(crate::event_loop::StartError::CommissioningFailed(_))
    ));
    assert_eq!(device.mac().tx_history().len(), 1);
}

#[test]
fn requested_trust_center_rejoin_skips_the_secured_attempt() {
    use crate::node::ZigbeeNode;
    use crate::profile::{DeviceProfile, RangeExtender};
    const CURRENT_KEY: [u8; 16] = [0x9A; 16];
    const CURRENT_SEQUENCE: u8 = 5;
    const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let limit_before = store.load().unwrap().unwrap().global_counter_limit;
    device.mac_mut().clear_tx_history();
    device.mac_mut().add_beacon(rejoin_beacon());
    // MockMac pops with swap_remove: the response, then the key.
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
        NEW_SHORT,
    ));

    let mut profile = DeviceProfile::new(
        1,
        zigbee_aps::PROFILE_HOME_AUTOMATION,
        zigbee_zcl::DeviceId::RANGE_EXTENDER,
        RangeExtender,
    );
    let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    assert_eq!(block_on(node.trust_center_rejoin()), Ok(NEW_SHORT.0));

    let history = device.mac().tx_history();
    let (request, _) = zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert!(
        !request.frame_control.security,
        "the first frame must be the unsecured Trust Center rejoin request"
    );
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.short_address, NEW_SHORT.0);
    assert_eq!(persisted.network_key, CURRENT_KEY);
    assert!(
        persisted.global_counter_limit > limit_before,
        "the rejoin must reserve a fresh outgoing counter window"
    );
}

#[test]
fn requested_trust_center_rejoin_is_refused_on_distributed_networks() {
    let mut state = distributed_rejoin_state();
    state.rejoin_pending = false;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();

    assert_eq!(
        block_on(device.trust_center_rejoin_only_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::CommissioningFailed(
            zigbee_bdb::BdbStatus::NotPermitted
        ))
    );
    assert!(device.mac().tx_history().is_empty());
}

#[test]
fn every_scheduled_rejoin_attempt_transmits_after_a_failed_one() {
    // Regression: a failed attempt rolled `node_is_on_a_network` back,
    // and every later attempt ended in NotOnNetwork without a scan.
    let mut store = RamSecurityStateStore::new();
    store.store(&distributed_rejoin_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    for counter in [0x56, 0x57] {
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(counter, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
    }
    assert!(matches!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::CommissioningFailed(_))
    ));
    assert_eq!(device.mac().tx_history().len(), 2);

    for counter in [0x58, 0x59] {
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(counter, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
    }
    assert!(matches!(
        block_on(device.rejoin_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::CommissioningFailed(
            zigbee_bdb::BdbStatus::SteeringFailure
        ))
    ));
    assert_eq!(
        device.mac().tx_history().len(),
        4,
        "the retry must scan and send both secured stages again"
    );
    assert!(store.load().unwrap().unwrap().rejoin_pending);
}

#[test]
fn widened_secured_stage_finds_a_parent_on_another_channel() {
    const NEW_SHORT: ShortAddress = ShortAddress(0x4321);
    let mut store = RamSecurityStateStore::new();
    store.store(&distributed_rejoin_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    // The network moved from the stored channel 15 to channel 20.
    let mut moved = rejoin_beacon();
    moved.channel = 20;
    device.mac_mut().add_beacon(moved);
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x56, NEW_SHORT, 0),
        ShortAddress(OUR_SHORT),
    ));
    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Ok(NEW_SHORT.0)
    );
    // The last-channel stage heard nothing and sent nothing: the first
    // transmission is the widened stage's secured Rejoin Request
    // (followed by Device_annce and the end-device timeout request).
    let (first, _) =
        zigbee_nwk::frames::NwkHeader::parse(device.mac().tx_history()[0].payload.as_slice())
            .unwrap();
    assert!(first.frame_control.security);
    assert_eq!(
        first.frame_control.frame_type,
        zigbee_nwk::frames::NwkFrameType::Command as u8
    );
    assert_eq!(device.channel(), 20);
}

#[test]
fn distributed_persisted_rejoin_never_uses_trust_center_fallback() {
    let mut state = commissioned_state();
    state.rejoin_pending = true;
    state.node_join_link_key_type =
        zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
    state.tclk_present = false;
    state.trust_center_address = [0xFF; 8];
    state.trust_center_link_key = [0; 16];
    state.tclk_counter_limit = 0;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x56, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too.
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x66, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    assert!(matches!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::CommissioningFailed(_))
    ));
    // Current-channel then widened secured stage; never unsecured.
    assert_eq!(device.mac().tx_history().len(), 2);
    for frame in device.mac().tx_history() {
        let (request, _) = zigbee_nwk::frames::NwkHeader::parse(frame.payload.as_slice()).unwrap();
        assert!(request.frame_control.security);
    }
    assert!(store.load().unwrap().unwrap().rejoin_pending);
}

#[test]
fn trust_center_rejoin_persists_current_key_before_device_announce() {
    const CURRENT_KEY: [u8; 16] = [0x9B; 16];
    const NEW_SHORT: ShortAddress = ShortAddress(0x6790);

    let mut state = commissioned_state();
    state.rejoin_pending = true;
    let mut store = FailingReplayStore::new();
    store.store(&state).unwrap();
    store.fail_network_key = Some(CURRENT_KEY);
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x57, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 6),
        NEW_SHORT,
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too
    // (MockMac pops with swap_remove: the last entry is delivered second).
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x67, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::PersistenceFailed(
            SecurityStoreError::Hardware
        ))
    );
    assert_eq!(
        device.mac().tx_history().len(),
        3,
        "Device_annce must wait for the current key and counter reservation"
    );
    assert!(!device.is_joined());
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.network_key, NETWORK_KEY);
    assert!(persisted.rejoin_pending);

    store.fail_network_key = None;
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    rebooted.mac_mut().add_beacon(rejoin_beacon());
    rebooted.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x69, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    rebooted.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 6),
        NEW_SHORT,
    ));
    rebooted.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    rebooted.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x6A, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    assert_eq!(
        block_on(rebooted.start_or_resume_with_security_store(&mut store)),
        Ok(NEW_SHORT.0),
        "a Transport-Key whose snapshot failed must remain acceptable after reboot"
    );
    assert_eq!(store.load().unwrap().unwrap().network_key, CURRENT_KEY);
}

#[test]
fn trust_center_rejoin_snapshot_survives_power_loss_before_replay_completion() {
    const CURRENT_KEY: [u8; 16] = [0x9C; 16];
    const NEW_SHORT: ShortAddress = ShortAddress(0x6791);
    const TRANSPORT_COUNTER: u32 = 7;

    let mut state = commissioned_state();
    state.rejoin_pending = true;
    let mut store = FailingReplayStore::new();
    store.store(&state).unwrap();
    store.persist_then_fail_network_key = Some(CURRENT_KEY);

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x59, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 7),
        NEW_SHORT,
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too
    // (MockMac pops with swap_remove: the last entry is delivered second).
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x69, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Err(crate::event_loop::StartError::PersistenceFailed(
            SecurityStoreError::Hardware
        ))
    );
    assert!(!device.is_joined());

    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.network_key, CURRENT_KEY);
    assert_eq!(persisted.key_sequence, 7);
    assert_eq!(persisted.short_address, NEW_SHORT.0);
    assert_eq!(persisted.tclk_incoming_counter, TRANSPORT_COUNTER);
    assert!(persisted.tclk_incoming_counter_valid);
    assert!(persisted.rejoin_pending);

    let replay_calls_before_reboot = store.replay_calls;
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    assert!(
        rebooted
            .restore_steering_security_state(&mut store)
            .unwrap()
    );
    let restored_tclk = rebooted
        .bdb()
        .zdo()
        .aps()
        .security()
        .find_key(
            &COORDINATOR_IEEE,
            zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
        )
        .unwrap();
    assert_eq!(restored_tclk.incoming_frame_counter, TRANSPORT_COUNTER);
    assert!(restored_tclk.incoming_frame_counter_valid);

    let duplicate = rejoin_indication(
        trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 7),
        NEW_SHORT,
    );
    assert!(
        block_on(rebooted.process_incoming_with_security_store(&duplicate, &mut [], &mut store,))
            .unwrap()
            .is_none()
    );
    assert_eq!(
        store.replay_calls, replay_calls_before_reboot,
        "the restored Transport-Key replay must not create another durable delta"
    );
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .key,
        CURRENT_KEY
    );
    assert!(rebooted.pending_network_key_replay().is_none());
}

#[test]
fn trust_center_rejoin_migrates_legacy_default_tclk_with_replay_floor() {
    const CURRENT_KEY: [u8; 16] = [0x9D; 16];
    const NEW_SHORT: ShortAddress = ShortAddress(0x6792);

    let mut state = commissioned_state();
    state.rejoin_pending = true;
    state.tclk_present = false;
    state.legacy_default_tclk = true;
    state.trust_center_address = [0; 8];
    state.trust_center_link_key = [0; 16];
    state.tclk_incoming_counter = 0;
    state.tclk_incoming_counter_valid = false;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    device.mac_mut().add_beacon(rejoin_beacon());
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x5A, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        trust_center_rejoin_transport_key_with_link_key(
            NEW_SHORT,
            CURRENT_KEY,
            8,
            zigbee_aps::security::DEFAULT_TC_LINK_KEY,
        ),
        NEW_SHORT,
    ));
    device.mac_mut().enqueue_rx(rejoin_indication(
        unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
        ShortAddress(OUR_SHORT),
    ));
    // The widened secured stage of the same attempt is refused too
    // (MockMac pops with swap_remove: the last entry is delivered second).
    device.mac_mut().enqueue_rx(rejoin_indication(
        secured_rejoin_response(0x6A, ShortAddress(OUR_SHORT), 1),
        ShortAddress(OUR_SHORT),
    ));

    assert_eq!(
        block_on(device.start_or_resume_with_security_store(&mut store)),
        Ok(NEW_SHORT.0)
    );
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.tclk_present);
    assert!(!persisted.legacy_default_tclk);
    assert_eq!(persisted.trust_center_address, COORDINATOR_IEEE);
    assert_eq!(
        persisted.trust_center_link_key,
        zigbee_aps::security::DEFAULT_TC_LINK_KEY
    );
    assert_eq!(persisted.tclk_incoming_counter, 7);
    assert!(persisted.tclk_incoming_counter_valid);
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
        7
    );
}

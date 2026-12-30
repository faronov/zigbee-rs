//! Network-key rotation across restarts.

use super::*;

#[test]
fn idle_poll_does_not_rewrite_the_trust_center_journal() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    let stores_after_initialize = runtime.store().stores;

    block_on(device.mac_mut().delay_micros(1_000_000));
    block_on(runtime.poll(&mut device)).unwrap();

    assert_eq!(runtime.store().stores, stores_after_initialize);
}

#[test]
fn poll_clock_handles_u32_monotonic_wrap() {
    let mut device = coordinator();
    device.mac_mut().set_time_micros(u32::MAX - 500_000);
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();

    block_on(device.mac_mut().delay_micros(1_000_000));
    block_on(runtime.poll(&mut device)).unwrap();

    assert_eq!(runtime.residual_us, 0);
    assert_eq!(
        runtime.last_poll_us,
        u32::MAX.saturating_sub(500_000).wrapping_add(1_000_000)
    );
}

#[test]
fn broadcast_network_key_rotation_switches_only_after_distribution_is_durable() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let old_sequence = device
        .aps()
        .nwk()
        .security()
        .active_key()
        .unwrap()
        .seq_number;
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let target = begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    assert_eq!(
        runtime.prepare_network_key_rotation(&mut device),
        Err(TrustCenterRuntimeError::NetworkKeyRotationInProgress)
    );

    device.mac_mut().clear_tx_history();
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(device.mac().tx_history().len(), 2);
    let first = device.mac().tx_history()[0].payload.as_slice();
    let second = device.mac().tx_history()[1].payload.as_slice();
    assert_eq!(u16::from_le_bytes([first[2], first[3]]), 0xFFFF);
    assert_eq!(u16::from_le_bytes([second[2], second[3]]), 0xFFFD);
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Activating
    );
    assert_eq!(
        device
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        old_sequence,
        "the coordinator remains on the old key until Switch-Key is sent"
    );

    assert!(runtime.activate_pending_network_key(&mut device).unwrap());
    assert!(device.refresh_security_state(&mut security_store).unwrap());
    runtime
        .complete_network_key_rotation(&mut device, &mut security_store)
        .unwrap();
    assert!(runtime.network_key_rotation().is_none());
    assert_eq!(device.aps().nwk().nib().active_key_seq_number, target);
    let persisted = security_store.load().unwrap().unwrap();
    assert_eq!(persisted.key_sequence, target);
    assert!(persisted.staged_network_key_present);
    assert_eq!(persisted.staged_key_sequence, old_sequence);
    assert!(persisted.secondary_network_key_is_previous);
}

/// No phase of a rotation goes on before its broadcast was sent: with the
/// channel busy nobody has the new key, or nobody knows of the switch.
#[test]
fn a_busy_channel_stops_a_key_rotation_in_each_phase() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    // A router that would relay it: the NWK repeats its own broadcasts then.
    let nwk = device.aps_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_A, ShortAddress(0x3344), true, true, true, 8));
    begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    let active = |device: &ZigbeeDevice<MockMac>| {
        let security = device.aps().nwk().security();
        security.active_key().unwrap().seq_number
    };
    let old = active(&device);
    let polls_with_a_busy_channel =
        |runtime: &mut TrustCenterRuntime<CountingStore>, device: &mut ZigbeeDevice<MockMac>| {
            let phase = runtime.network_key_rotation().unwrap().phase;
            let stores = runtime.store().stores;
            device.mac_mut().clear_tx_history();
            device.mac_mut().set_busy_channel(u32::MAX);
            for _ in 0..3 {
                let _ = block_on(runtime.poll(device));
                assert_eq!(runtime.network_key_rotation().unwrap().phase, phase);
            }
            assert!(device.mac().tx_history().is_empty());
            assert_eq!(runtime.store().stores, stores, "nothing persisted");
            assert_eq!(active(device), old);
            device.mac_mut().set_busy_channel(0);
        };

    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Distributing
    );
    polls_with_a_busy_channel(&mut runtime, &mut device);
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );

    let grace_us = NETWORK_KEY_PROPAGATION_DELAY_US.max(device.network_key_forwarding_window_us());
    block_on(device.mac_mut().delay_micros(grace_us));
    device.mac_mut().set_busy_channel(u32::MAX);
    let _ = block_on(runtime.poll(&mut device));
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Switching
    );
    polls_with_a_busy_channel(&mut runtime, &mut device);
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Activating
    );
}

#[test]
fn populated_network_restarts_propagation_wait_after_reboot() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_require_key_exchange = false;
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    device.mac_mut().clear_tx_history();
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
    assert_eq!(
        device.mac().tx_history().len(),
        1,
        "no immediate Switch-Key"
    );
    block_on(
        device
            .mac_mut()
            .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US - 1),
    );
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );

    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store
        .store(&runtime.store_mut().load().unwrap().unwrap())
        .unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
    assert!(rebooted.mac().tx_history().is_empty());
    block_on(
        rebooted
            .mac_mut()
            .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US),
    );
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Activating
    );
    assert_eq!(rebooted.mac().tx_history().len(), 1);
}

#[test]
fn unicast_rotation_requires_known_roles_and_skips_end_devices() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_require_key_exchange = false;
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
    device.refresh_security_state(&mut security_store).unwrap();
    assert_eq!(
        runtime.commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast),
        Err(TrustCenterRuntimeError::RouterListIncomplete)
    );
    assert!(runtime.network_key_rotation().is_none());
    runtime
        .handle_device_announce(&device, CHILD_A, short, 0x80)
        .unwrap();
    runtime
        .commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast)
        .unwrap();
    device.mac_mut().clear_tx_history();
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(
        device.mac().tx_history().is_empty(),
        "R22 unicast policy targets routers only"
    );
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
}

#[test]
fn switching_phase_reboots_before_local_activation_and_resends_switch_key() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let old_sequence = device
        .aps()
        .nwk()
        .security()
        .active_key()
        .unwrap()
        .seq_number;
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let target = begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    let mut switching = runtime.store_mut().load().unwrap().unwrap();
    switching.set_rotation(Some(NetworkKeyRotation {
        target_sequence: target,
        phase: NetworkKeyRotationPhase::Switching,
        method: NetworkKeyUpdateMethod::Broadcast,
    }));
    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&switching).unwrap();

    let mut rebooted = restored_coordinator(&mut security_store);
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store)).unwrap();
    assert_eq!(rebooted.mac().tx_history().len(), 1);
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Activating
    );
    assert_eq!(
        rebooted
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        old_sequence
    );
}

#[test]
fn unicast_rotation_resumes_per_device_progress_after_transport_failure_and_reboot() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_require_key_exchange = false;
    let child_a_short = add_child(&mut device, CHILD_A);
    let child_b_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_a_short);
    join(&mut runtime, &mut device, CHILD_B, child_b_short);
    runtime
        .handle_device_announce(&device, CHILD_A, child_a_short, 0x8E)
        .unwrap();
    runtime
        .handle_device_announce(&device, CHILD_B, child_b_short, 0x8E)
        .unwrap();
    let target = begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Unicast,
    );

    device.mac_mut().clear_tx_history();
    device.mac_mut().set_tx_failures(1);
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(matches!(
        runtime.last_transport_error(),
        Some(TrustCenterRuntimeError::Aps(_))
    ));
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .devices()
            .iter()
            .all(|stored| !stored.new_network_key_delivered)
    );

    block_on(runtime.poll(&mut device)).unwrap();
    let after_first = runtime.store_mut().load().unwrap().unwrap();
    assert!(
        runtime.pending_delivery.is_none(),
        "R22 Transport-Key does not request APS ACK"
    );
    assert_eq!(
        after_first
            .devices()
            .iter()
            .filter(|stored| stored.new_network_key_delivered)
            .count(),
        1
    );

    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&after_first).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    restore_child_at(&mut rebooted, CHILD_A, child_a_short);
    restore_child_at(&mut rebooted, CHILD_B, child_b_short);
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert_eq!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .devices()
            .iter()
            .filter(|stored| stored.new_network_key_delivered)
            .count(),
        2
    );
    let after_second = runtime.store_mut().load().unwrap().unwrap();
    assert_eq!(
        after_second
            .devices()
            .iter()
            .filter(|stored| stored.new_network_key_delivered)
            .count(),
        2
    );

    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
    block_on(
        rebooted
            .mac_mut()
            .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US),
    );
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::Activating
    );
    runtime.activate_pending_network_key(&mut rebooted).unwrap();
    rebooted
        .refresh_security_state(&mut security_store)
        .unwrap();
    runtime
        .complete_network_key_rotation(&mut rebooted, &mut security_store)
        .unwrap();
    assert_eq!(
        rebooted
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        target
    );
}

#[test]
fn activating_phase_survives_reboot_before_and_after_the_security_checkpoint() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let target = begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    block_on(runtime.poll(&mut device)).unwrap();
    let activating = runtime.store_mut().load().unwrap().unwrap();

    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&activating).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert!(runtime.activate_pending_network_key(&mut rebooted).unwrap());
    assert!(
        rebooted
            .refresh_security_state(&mut security_store)
            .unwrap()
    );

    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&activating).unwrap();
    let mut checkpointed_reboot = restored_coordinator(&mut security_store);
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize(&mut checkpointed_reboot)).unwrap();
    assert!(
        !runtime
            .activate_pending_network_key(&mut checkpointed_reboot)
            .unwrap()
    );
    runtime
        .complete_network_key_rotation(&mut checkpointed_reboot, &mut security_store)
        .unwrap();
    assert_eq!(
        checkpointed_reboot
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        target
    );
}

#[test]
fn rotation_cooldown_uses_completion_time_across_clock_wrap() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let advance = u32::MAX - device.mac().monotonic_micros() - 4_000_000;
    block_on(device.mac_mut().delay_micros(advance));
    begin_rotation(
        &mut runtime,
        &mut device,
        &mut security_store,
        NetworkKeyUpdateMethod::Broadcast,
    );
    block_on(runtime.poll(&mut device)).unwrap();
    runtime.activate_pending_network_key(&mut device).unwrap();
    device.refresh_security_state(&mut security_store).unwrap();
    runtime
        .complete_network_key_rotation(&mut device, &mut security_store)
        .unwrap();
    runtime.residual_us = 999_999;

    let cooldown_us = u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000;
    block_on(device.mac_mut().delay_micros(cooldown_us - 1));
    assert_eq!(
        runtime.prepare_network_key_rotation(&mut device),
        Err(TrustCenterRuntimeError::NetworkKeyRotationCooldown)
    );
    block_on(device.mac_mut().delay_micros(1));
    assert!(runtime.prepare_network_key_rotation(&mut device).is_ok());
}

#[test]
fn rotation_sequence_wraps_from_255_to_zero() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    {
        let nwk = device.aps_mut().nwk_mut();
        nwk.security_mut().set_network_key([0xA5; 16], 0xFF);
        nwk.nib_mut().active_key_seq_number = 0xFF;
    }
    assert!(device.refresh_security_state(&mut security_store).unwrap());
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();

    let cooldown_us = u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000;
    block_on(device.mac_mut().delay_micros(cooldown_us));
    assert_eq!(
        runtime.prepare_network_key_rotation(&mut device).unwrap(),
        0
    );
}

#[test]
fn failed_intent_commit_leaves_a_recoverable_orphaned_staged_key() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
    assert!(device.refresh_security_state(&mut security_store).unwrap());
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        runtime.commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Broadcast),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    let durable = runtime.store_mut().inner.load().unwrap().unwrap();
    assert!(durable.rotation().is_none());

    let mut store = RamTrustCenterDeviceStore::new();
    store.store(&durable).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    let mut runtime = TrustCenterRuntime::new(store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert!(runtime.has_orphaned_network_key_preparation(&rebooted));
    assert_eq!(
        runtime.prepare_network_key_rotation(&mut rebooted).unwrap(),
        target
    );
}

#[test]
fn configured_period_marks_rotation_due_without_rewriting_the_store() {
    let mut device = coordinator();
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_network_key_update_period = 1;
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    let stores = runtime.store().stores;
    block_on(device.mac_mut().delay_micros(60_000_000));
    block_on(runtime.poll(&mut device)).unwrap();

    assert!(runtime.network_key_rotation_due(&device));
    assert_eq!(runtime.store().stores, stores);
}

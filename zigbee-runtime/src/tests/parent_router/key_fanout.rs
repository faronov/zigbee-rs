//! Network-key fan-out to sleepy children and its durable activation.

use super::*;

#[test]
fn local_tc_key_fanout_waits_for_checkpoint_poll_and_full_window() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    store.fail_snapshot = true;
    assert!(device.begin_network_key_forwarding(&mut store).is_err());
    block_on(device.service_parent_commands());
    assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
    store.fail_snapshot = false;
    assert!(device.begin_network_key_forwarding(&mut store).unwrap());
    block_on(device.service_parent_commands());
    let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    assert!(device.mac().tx_history().is_empty());
    assert!(!device.network_key_distribution_window_complete(1));

    // A missing MAC ACK keeps the same transaction available.
    device.mac_mut().set_tx_failures(1);
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(device.service_parent_commands()).failures, 1);
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(device.service_parent_commands()).failures, 0);
    assert!(
        !device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    block_on(device.service_parent_commands());
    assert!(
        !device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind),
        "MAC delivery, not enqueue, stops this child's retries"
    );
    assert!(
        !device.network_key_distribution_window_complete(1),
        "local child success cannot shorten remote parents' distribution window"
    );
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        crate::NETWORK_KEY_DISTRIBUTION_WINDOW_US,
    ));
    assert!(device.network_key_distribution_window_complete(1));
}

#[test]
fn local_tc_fanout_recovers_orphaned_intent_without_tc_journal() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    let mut children = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut children).unwrap();
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    device.refresh_security_state(&mut store).unwrap();
    assert!(
        !store
            .load()
            .unwrap()
            .unwrap()
            .network_key_forwarding_pending
    );
    assert!(device.begin_network_key_forwarding(&mut store).unwrap());
    let snapshot = store.load().unwrap().unwrap();
    assert!(snapshot.network_key_forwarding_pending);
    assert!(device.mac().tx_history().is_empty());

    // Crash after the forwarding write-ahead snapshot but BEFORE a TC
    // rotation-intent commit: deliberately create no TC journal at all.
    // Restoring only security and child journals must recover local fanout.
    let mut rebooted = centralized_coordinator();
    assert!(rebooted.restore_security_state(&mut store).unwrap());
    rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
    rebooted.restore_child_table(&mut children).unwrap();
    block_on(rebooted.service_parent_commands());
    let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
    assert!(
        rebooted
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    assert!(rebooted.mac().tx_history().is_empty());
    rebooted
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
    assert_eq!(rebooted.mac().tx_history().len(), 1);
    let tx = rebooted.mac().tx_history()[0].payload.as_slice();
    let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
    let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
    assert!(aux.frame_counter >= snapshot.global_counter_limit);
}

#[test]
fn local_tc_fanout_repeated_arming_preserves_restored_window_and_delivery() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    let mut children = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut children).unwrap();
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    assert!(device.begin_network_key_forwarding(&mut store).unwrap());

    let mut rebooted = centralized_coordinator();
    rebooted
        .set_network_key_forwarding_max_poll_interval_us(1_000)
        .unwrap();
    assert!(rebooted.restore_security_state(&mut store).unwrap());
    rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
    rebooted.restore_child_table(&mut children).unwrap();
    block_on(rebooted.service_parent_commands());
    rebooted
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
    assert_eq!(rebooted.mac().tx_history().len(), 1);

    // The initializer restores replay floors then calls begin again.
    // Neither checkpoint/re-arm may restart the restored window or lose
    // the already-delivered child bit, even when no snapshot write is due.
    block_on(zigbee_mac::PlatformServices::delay_micros(
        rebooted.mac_mut(),
        1_999,
    ));
    rebooted.restore_incoming_replay_state(&mut store).unwrap();
    assert!(rebooted.begin_network_key_forwarding(&mut store).unwrap());
    assert!(!rebooted.network_key_distribution_window_complete(1));
    block_on(rebooted.service_parent_commands());
    assert!(!rebooted.bdb.zdo().nwk().indirect_queue().has_pending(child));
    assert_eq!(rebooted.mac().tx_history().len(), 1);

    block_on(zigbee_mac::PlatformServices::delay_micros(
        rebooted.mac_mut(),
        1,
    ));
    assert!(rebooted.network_key_distribution_window_complete(1));
    assert!(rebooted.begin_network_key_forwarding(&mut store).unwrap());
    assert!(rebooted.network_key_distribution_window_complete(1));
    block_on(rebooted.service_parent_commands());
    assert!(!rebooted.bdb.zdo().nwk().indirect_queue().has_pending(child));
    assert_eq!(rebooted.mac().tx_history().len(), 1);
}

#[test]
fn parent_poll_requires_durable_fresh_counter_reservation() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    device.begin_network_key_forwarding(&mut store).unwrap();
    block_on(device.service_parent_commands());
    let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    let old_limit = store.load().unwrap().unwrap().global_counter_limit;
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .outgoing_frame_counter = old_limit;

    // The queued ciphertext is not permission to reuse its earlier counter.
    // Even an unguarded caller must fail closed at the actual child poll.
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(device.service_parent_commands()).failures, 1);
    assert!(device.mac().tx_history().is_empty());
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );

    store.fail_snapshot = true;
    assert_eq!(
        device.refresh_security_state(&mut store),
        Err(crate::SecurityStoreError::Hardware)
    );
    assert_eq!(
        store.load().unwrap().unwrap().global_counter_limit,
        old_limit
    );
    assert_eq!(
        device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
        old_limit
    );
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(device.service_parent_commands()).failures, 1);
    assert!(device.mac().tx_history().is_empty());
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );

    store.fail_snapshot = false;
    assert!(device.refresh_security_state(&mut store).unwrap());
    let new_limit = store.load().unwrap().unwrap().global_counter_limit;
    assert!(new_limit > old_limit);
    assert_eq!(
        device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
        new_limit
    );
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    // The production receive path surrounds RX with the same parent loop.
    assert!(matches!(
        block_on(device.receive_timeout(0)),
        Err(MacError::NoData)
    ));
    assert_eq!(device.mac().tx_history().len(), 1);
    assert!(
        !device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );
    let tx = device.mac().tx_history()[0].payload.as_slice();
    let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
    let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
    assert!((old_limit..new_limit).contains(&aux.frame_counter));
    assert_eq!(aux.key_seq_number, 0);
}

#[test]
fn remote_key_descriptor_controls_durable_fanout_after_restart() {
    for (destination, forward) in [(ROUTER_IEEE, false), ([0xFF; 8], true)] {
        let mut device = centralized_router();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        let incoming = remote_network_key_update(destination);
        block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store))
            .unwrap();
        let snapshot = store.load().unwrap().unwrap();
        assert!(snapshot.staged_network_key_present);
        assert_eq!(snapshot.network_key_forwarding_pending, forward);
        let mut rebooted = centralized_router();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        block_on(rebooted.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert_eq!(
            rebooted
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind),
            forward
        );
        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(rebooted.service_parent_commands());
        assert_eq!(rebooted.mac().tx_history().len(), usize::from(forward));
    }
}

#[test]
fn fanout_profile_policy_expires_before_poll_and_survives_clock_wrap() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    assert!(
        device
            .set_network_key_forwarding_max_poll_interval_us(0)
            .is_err()
    );
    assert!(
        device
            .set_network_key_forwarding_max_poll_interval_us(u32::MAX)
            .is_err()
    );
    device
        .set_network_key_forwarding_max_poll_interval_us(1_000)
        .unwrap();
    assert_eq!(device.network_key_forwarding_window_us(), 2_000);
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        u32::MAX - 1_000,
    ));
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    device.begin_network_key_forwarding(&mut store).unwrap();
    assert!(
        device
            .set_network_key_forwarding_max_poll_interval_us(2_000)
            .is_err()
    );
    block_on(device.service_parent_commands());
    assert!(device.bdb.zdo().nwk().indirect_queue().has_pending(child));
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        1_999,
    ));
    assert!(!device.network_key_distribution_window_complete(1));
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        1,
    ));
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    block_on(device.service_parent_commands());
    assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
    assert!(
        device.mac().tx_history().is_empty(),
        "expired key must not be delivered to a polling child"
    );
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        u32::MAX - 1_999,
    ));
    block_on(device.service_parent_commands());
    assert!(
        device.network_key_distribution_window_complete(1),
        "expiry must latch across a full clock wrap"
    );
    assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
    assert!(core::mem::size_of::<crate::ParentNetworkKeyForwarding>() <= 36);
}

#[test]
fn fanout_activation_and_reboot_keep_previous_key_receive_only() {
    let mut device = centralized_coordinator();
    let child = authorized_sleepy_child(&mut device);
    let mut children = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut children).unwrap();
    let mut store = forwarding_store(&mut device);
    assert!(
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key([0x66; 16], 1)
    );
    device.begin_network_key_forwarding(&mut store).unwrap();
    block_on(device.service_parent_commands());
    {
        let nwk = device.bdb.zdo_mut().nwk_mut();
        assert!(nwk.security_mut().activate_network_key(1));
        nwk.nib_mut().active_key_seq_number = 1;
    }
    device.refresh_security_state(&mut store).unwrap();
    let snapshot = store.load().unwrap().unwrap();
    assert!(snapshot.secondary_network_key_is_previous);
    assert!(snapshot.network_key_forwarding_pending);
    assert_eq!(snapshot.staged_network_key, NETWORK_KEY);

    // Deliver the already queued old-key ciphertext after activation; NWK
    // must rebuild under the new active key, not transmit the previous key.
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    block_on(device.service_parent_commands());
    assert_eq!(device.mac().tx_history().len(), 1);
    let tx = device.mac().tx_history()[0].payload.as_slice();
    let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
    let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
    assert_eq!(aux.key_seq_number, 1);

    let mut rebooted = centralized_coordinator();
    rebooted.restore_security_state(&mut store).unwrap();
    rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
    rebooted.restore_child_table(&mut children).unwrap();
    block_on(rebooted.service_parent_commands());
    assert!(
        rebooted
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1))
    );
    assert!(
        !rebooted
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(0))
    );
}

#[test]
fn parent_poll_cannot_bypass_a_failed_activation_snapshot() {
    // NWK replay floors are RAM-only, so the activation snapshot is the
    // only durable checkpoint that can fail on this path.
    let mut device = centralized_router();
    let child = authorized_sleepy_child(&mut device);
    let mut children = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut children).unwrap();
    let mut store = forwarding_store(&mut device);
    let incoming = remote_network_key_update([0xFF; 8]);
    block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store)).unwrap();
    block_on(device.service_parent_commands());
    let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
    assert!(
        device
            .bdb
            .zdo()
            .nwk()
            .has_pending_indirect_kind(child, kind)
    );

    // The initial broadcast was legitimately relayed under the old key.
    device.mac_mut().clear_tx_history();

    // An authenticated frame under the staged key implicitly activates
    // it. The unknown APS command has no unrelated application effect.
    let mut tc = centralized_coordinator();
    {
        let nwk = tc.bdb.zdo_mut().nwk_mut();
        nwk.security_mut().set_network_key([0x66; 16], 1);
        nwk.nib_mut().active_key_seq_number = 1;
        nwk.nib_mut().ieee_address = TC_IEEE;
        nwk.update_neighbor_address(ROUTER, ROUTER_IEEE);
        block_on(nwk.nlde_data_request(ROUTER, 5, &[1, 51, 0xFF], true, false)).unwrap();
    }
    let incoming = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: MacFrame::from_slice(tc.mac().tx_history().last().unwrap().payload.as_slice())
            .unwrap(),
        security_use: false,
    };
    store.fail_snapshot = true;
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store,)),
        Err(crate::SecurityStoreError::Hardware)
    ));
    assert_eq!(device.bdb.zdo().nwk().nib().active_key_seq_number, 1);
    assert_eq!(store.load().unwrap().unwrap().key_sequence, 0);
    let counter = device.bdb.zdo().nwk().nib().outgoing_frame_counter;

    // Neither retrying a failed checkpoint nor using a store-free
    // parent loop may clear the pending receive-activation fence.
    for retry_checkpoint in [false, true] {
        if retry_checkpoint {
            store.fail_snapshot = false;
            device.refresh_security_state(&mut store).unwrap();
        }
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(device.service_parent_commands()).failures, 1);
        assert!(device.mac().tx_history().is_empty());
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        assert_eq!(device.bdb.zdo().nwk().nib().outgoing_frame_counter, counter);
    }

    // Reboot uses the committed active key, durable child membership
    // and a new counter range, never the queued old-key ciphertext.
    let reserved_floor = store.load().unwrap().unwrap().global_counter_limit;
    let mut rebooted = centralized_router();
    rebooted.restore_security_state(&mut store).unwrap();
    rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
    rebooted.restore_child_table(&mut children).unwrap();
    rebooted.refresh_security_state(&mut store).unwrap();
    rebooted
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
    assert_eq!(rebooted.mac().tx_history().len(), 1);
    let tx = rebooted.mac().tx_history()[0].payload.as_slice();
    let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
    let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
    assert_eq!(aux.key_seq_number, 1);
    assert!(aux.frame_counter >= reserved_floor);
}

#[test]
fn high_security_transport_stops_fanout_durably_without_installing_unsupported_key() {
    let mut device = centralized_router();
    let child = authorized_sleepy_child(&mut device);
    let mut store = forwarding_store(&mut device);
    let incoming = remote_network_key_update([0xFF; 8]);
    block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store)).unwrap();
    block_on(device.service_parent_commands());
    assert!(device.bdb.zdo().nwk().indirect_queue().has_pending(child));

    let mut tc = centralized_coordinator();
    tc.bdb.zdo_mut().nwk_mut().nib_mut().ieee_address = TC_IEEE;
    tc.bdb.zdo_mut().nwk_mut().nib_mut().outgoing_frame_counter = 50;
    tc.bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(ROUTER, ROUTER_IEEE);
    let mut frame = [0; 37];
    frame[0] = 1; // APS command, no ACK and no APS encryption
    frame[1] = 50;
    frame[2] = 5; // Transport-Key
    frame[3] = 5; // Unsupported legacy high-security Network Key
    frame[4..20].fill(0x77);
    frame[20] = 2;
    frame[29..37].copy_from_slice(&TC_IEEE);
    block_on(
        tc.bdb
            .zdo_mut()
            .nwk_mut()
            .nlde_data_request(ROUTER, 5, &frame, true, false),
    )
    .unwrap();
    let incoming = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: zigbee_mac::MacFrame::from_slice(
            tc.mac().tx_history().last().unwrap().payload.as_slice(),
        )
        .unwrap(),
        security_use: false,
    };
    store.fail_snapshot = true;
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store)),
        Err(crate::SecurityStoreError::Hardware)
    ));
    // Even a failed supersession checkpoint must stop the live old queue.
    block_on(device.service_parent_commands());
    assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
    store.fail_snapshot = false;
    device.refresh_security_state(&mut store).unwrap();
    assert!(
        !store
            .load()
            .unwrap()
            .unwrap()
            .network_key_forwarding_pending
    );
    assert!(device.bdb.zdo().nwk().security().key_by_seq(2).is_none());
    let mut rebooted = centralized_router();
    rebooted.restore_security_state(&mut store).unwrap();
    rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert!(!rebooted.network_key_distribution_window_complete(1));
    assert!(!rebooted.prune_network_key_forwarding());
}

#[test]
fn remote_parent_key_snapshot_precedes_aps_replay_and_reboot_recovers_fanout() {
    for fail_snapshot in [true, false] {
        let mut device = centralized_router();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        store.fail_snapshot = fail_snapshot;
        store.fail_aps_replay = !fail_snapshot;
        // NWK unicast with a zero descriptor is intentionally distinct
        // from router-addressed unicast. Keep APS encryption here to
        // exercise the key/intent-before-APS-replay crash boundary.
        let incoming = remote_network_key_update([0; 8]);
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store,)),
            Err(crate::SecurityStoreError::Hardware)
        ));
        assert_eq!(store.aps_replay_attempts, usize::from(!fail_snapshot));
        assert_eq!(
            store
                .inner
                .load()
                .unwrap()
                .unwrap()
                .staged_network_key_present,
            !fail_snapshot
        );
        assert!(device.mac().tx_history().is_empty());
        assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));

        store.fail_snapshot = false;
        store.fail_aps_replay = false;
        let mut rebooted = centralized_router();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        block_on(rebooted.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert_eq!(
            rebooted
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind),
            !fail_snapshot,
            "a durable key alone recovers forwarding even if its APS replay append failed"
        );
        if !fail_snapshot {
            rebooted
                .mac_mut()
                .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
            block_on(rebooted.service_parent_commands());
            assert!(
                !rebooted
                    .bdb
                    .zdo()
                    .nwk()
                    .has_pending_indirect_kind(child, kind)
            );
            assert_eq!(rebooted.mac().tx_history().len(), 1);
        }
    }
}

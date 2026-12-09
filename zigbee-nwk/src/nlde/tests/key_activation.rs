//! Network-key selection, staged-key activation and its persistence barrier.

use super::*;

#[cfg(feature = "router")]
#[test]
fn empty_source_route_delivers_directly_to_the_destination() {
    let sr = crate::frames::SourceRoute {
        relay_count: 0,
        relay_index: 0,
        relay_list: heapless::Vec::new(),
    };
    assert_eq!(
        process_source_route(&sr, OUR_ADDR, ShortAddress(0x2222)),
        Ok((ShortAddress(0x2222), 0))
    );
}

#[test]
fn secured_transmissions_name_the_sequence_of_the_key_actually_used() {
    // The NIB copy drifts (as public `nib_mut()` access allows); every
    // secured sender must still name the active key entry's sequence.
    let check = |nwk: &NwkLayer<MockMac>, index: usize| {
        let bytes = nwk.mac.tx_history()[index].payload.as_slice();
        let (_, header_len) = NwkHeader::parse(bytes).unwrap();
        let (aux, _) = crate::security::NwkSecurityHeader::parse(&bytes[header_len..]).unwrap();
        assert_eq!(aux.key_seq_number, KEY_SEQ);
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        receiver.joined = true;
        assert!(block_on(receiver.process_incoming_nwk_frame(bytes, 42)).is_some());
    };

    let mut sender = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    sender.nib.active_key_seq_number = KEY_SEQ.wrapping_add(9);
    block_on(sender.nlde_data_request(OUR_ADDR, 5, &[0xAB], true, false)).unwrap();
    check(&sender, 0);

    let mut leaver = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    leaver.nib.active_key_seq_number = KEY_SEQ.wrapping_add(9);
    block_on(leaver.nlme_leave(false)).unwrap();
    let (_, header_len) = NwkHeader::parse(leaver.mac.tx_history()[0].payload.as_slice()).unwrap();
    let (aux, _) = crate::security::NwkSecurityHeader::parse(
        &leaver.mac.tx_history()[0].payload.as_slice()[header_len..],
    )
    .unwrap();
    assert_eq!(aux.key_seq_number, KEY_SEQ);
}

#[test]
fn incoming_frames_must_name_the_network_key_with_the_extended_nonce() {
    let header = frame(NwkFrameType::Data, ORIGIN, OUR_ADDR);
    let on_air = frame_with_network_key(&header, &[0xCA, 0xFE], NETWORK_KEY, KEY_SEQ, 10);
    let (_, header_len) = NwkHeader::parse(&on_air).unwrap();
    // Key identifier 0 (data/link key), 2 (key-transport), and the
    // extended nonce cleared, each with an otherwise valid frame.
    for tamper in [
        |sc: u8| sc & !0x18,
        |sc: u8| (sc & !0x18) | 0x10,
        |sc: u8| sc & !0x20,
    ] {
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        let mut bad = on_air.clone();
        bad[header_len] = tamper(bad[header_len]);
        assert!(block_on(receiver.process_incoming_nwk_frame(&bad, 42)).is_none());
        assert_eq!(receiver.rx_security_stats.security_header_parse_failures, 1);
        assert_eq!(receiver.rx_security_stats.decrypt_failures, 0);
        // Nothing was committed, so the genuine frame still authenticates.
        assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_some());
    }
}

#[test]
fn staged_newer_key_activates_on_authenticated_data_including_sequence_wrap() {
    for (active, staged) in [(3, 4), (255, 0)] {
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        receiver.security.set_network_key(NETWORK_KEY, active);
        receiver.nib.active_key_seq_number = active;
        assert!(receiver.security.stage_network_key([0x42; 16], staged));
        let on_air = frame_with_network_key(
            &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
            &[0xCA, 0xFE],
            [0x42; 16],
            staged,
            10,
        );
        assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_some());
        assert_eq!(receiver.security.active_key().unwrap().seq_number, staged);
        assert_eq!(receiver.nib.active_key_seq_number, staged);
        assert!(receiver.security.staged_key().is_none());
        assert_eq!(
            receiver.security.secondary_key().unwrap().seq_number,
            active
        );
        assert!(
            !receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, staged, 10)
        );

        // Retained old-key traffic remains readable, but never reverses
        // the switch, even after a duplicate Transport-Key delivery.
        for restage in [false, true] {
            if restage {
                assert!(receiver.security.stage_network_key(NETWORK_KEY, active));
            }
            let previous = frame_with_network_key(
                &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
                &[0xAB],
                NETWORK_KEY,
                active,
                20 + u32::from(restage),
            );
            assert!(block_on(receiver.process_incoming_nwk_frame(&previous, 42)).is_some());
            assert_eq!(receiver.security.active_key().unwrap().seq_number, staged);
            assert_eq!(receiver.nib.active_key_seq_number, staged);
            assert!(receiver.security.staged_key().is_none());
        }
    }
}

#[test]
fn switch_key_retransmission_cannot_reactivate_previous_key_or_release_activation_barrier() {
    for (active, newer) in [(3, 4), (255, 0)] {
        for received_activation in [false, true] {
            let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
            receiver.security.set_network_key(NETWORK_KEY, active);
            receiver.nib.active_key_seq_number = active;
            receiver
                .security
                .commit_frame_counter_for_key(&ORIGIN_IEEE, active, 100);
            assert!(receiver.security.stage_network_key([0x42; 16], newer));
            if received_activation {
                receiver.set_lifecycle_persistence_enabled(true);
                let on_air = frame_with_network_key(
                    &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
                    &[0xAB],
                    [0x42; 16],
                    newer,
                    10,
                );
                assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_some());
            } else {
                assert!(receiver.switch_active_network_key(newer));
            }

            // A duplicate Switch-Key can target the now-retained key,
            // with or without a retransmitted old Transport-Key first.
            for restage in [false, true] {
                if restage {
                    assert!(receiver.security.stage_network_key(NETWORK_KEY, active));
                }
                assert!(!receiver.switch_active_network_key(active));
                assert!(receiver.switch_active_network_key(newer));
                assert_eq!(receiver.nib.active_key_seq_number, newer);
                assert_eq!(receiver.security.active_key().unwrap().seq_number, newer);
                assert_eq!(
                    receiver.security.secondary_key().unwrap().seq_number,
                    active
                );
                assert!(receiver.security.staged_key().is_none());
                assert!(
                    !receiver
                        .security
                        .check_frame_counter_for_key(&ORIGIN_IEEE, active, 100)
                );
                assert_eq!(receiver.security.activation_pending, received_activation);
            }

            if received_activation {
                assert_eq!(
                    receiver.pending_lifecycle_replay().unwrap().1,
                    NwkLifecyclePersistence::SecurityState
                );
                assert!(
                    receiver
                        .security
                        .check_frame_counter_for_key(&ORIGIN_IEEE, newer, 10)
                );
                block_on(receiver.complete_lifecycle_persistence());
                assert!(!receiver.security.activation_pending);
                assert!(
                    !receiver
                        .security
                        .check_frame_counter_for_key(&ORIGIN_IEEE, newer, 10)
                );
            }
        }
    }
}

#[test]
fn bad_mic_or_replayed_staged_key_never_activates_or_commits_a_floor() {
    for replayed in [false, true] {
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let mut on_air = frame_with_network_key(
            &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
            &[0xAB],
            [0x42; 16],
            KEY_SEQ + 1,
            10,
        );
        if replayed {
            receiver
                .security
                .commit_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10);
        } else {
            *on_air.last_mut().unwrap() ^= 1;
        }
        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("a rejected frame must not reach replay persistence");
        assert!(
            block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
                &on_air,
                42,
                None,
                &mut commit,
            ))
            .is_none()
        );
        assert_eq!(receiver.security.active_key().unwrap().seq_number, KEY_SEQ);
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ);
        assert_eq!(
            receiver.security.staged_key().unwrap().seq_number,
            KEY_SEQ + 1
        );
        assert!(receiver.pending_lifecycle_replay().is_none());
        assert_eq!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10),
            !replayed,
        );
    }
}

#[test]
fn activated_local_data_requires_security_snapshot_but_can_become_child_owned() {
    let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
        &[0xAB],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    receiver.set_lifecycle_persistence_enabled(true);
    let mut commit = |_| panic!("activation must persist its snapshot before replay");
    assert!(
        block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
            &on_air,
            42,
            None,
            &mut commit,
        ))
        .is_some()
    );
    assert_eq!(
        receiver.pending_lifecycle_replay().unwrap().1,
        NwkLifecyclePersistence::SecurityState,
    );
    assert!(
        receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
    receiver.classify_pending_lifecycle_replay(NwkLifecyclePersistence::ChildState);
    assert_eq!(
        receiver.pending_lifecycle_replay().unwrap().1,
        NwkLifecyclePersistence::ChildState,
    );
    block_on(receiver.complete_lifecycle_persistence());
    assert!(
        !receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
}

#[test]
fn rejected_frame_admission_never_activates_a_staged_key() {
    for rejected in 0..4 {
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let mut header = frame(NwkFrameType::Data, ORIGIN, OUR_ADDR);
        match rejected {
            0 => header.frame_control.frame_type = 3,
            1 => header.dst_addr = ShortAddress(0xFFFE),
            2 => header.dst_addr = FAR,
            _ => {
                header.src_addr = OUR_ADDR;
                header.src_ieee = Some(ORIGIN_IEEE);
                header.frame_control.src_ieee_present = true;
                header.frame_control.frame_type = 3;
            }
        }
        let on_air = frame_with_network_key(&header, &[0xAB], [0x42; 16], KEY_SEQ + 1, 10);
        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("a rejected frame cannot commit replay");
        assert!(
            block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
                &on_air,
                42,
                None,
                &mut commit,
            ))
            .is_none()
        );
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ);
        assert!(!receiver.security.activation_pending);
        assert!(receiver.pending_lifecycle_replay().is_none());
        assert!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );
    }
}

#[test]
fn failed_replay_hook_does_not_activate_or_consume_the_staged_keys_floor() {
    let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
        &[0xAB],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    let mut commit = |_| false;
    assert!(
        block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
            &on_air,
            42,
            None,
            &mut commit,
        ))
        .is_none()
    );
    assert_eq!(receiver.security.active_key().unwrap().seq_number, KEY_SEQ);
    assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ);
    assert!(
        receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_some());
    assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
}

#[test]
fn activation_abort_preserves_floor_and_cannot_bypass_the_snapshot_on_retry() {
    let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
        &[0xAB],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    for _ in 0..2 {
        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("retry must still checkpoint before replay");
        assert!(
            block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
                &on_air,
                42,
                None,
                &mut commit,
            ))
            .is_some()
        );
        assert_eq!(
            receiver.pending_lifecycle_replay().unwrap().1,
            NwkLifecyclePersistence::SecurityState,
        );
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
        receiver.abort_lifecycle_persistence();
        // Completing a transaction that was aborted cannot release the
        // activation fence, nor can disabling durability for a retry.
        block_on(receiver.complete_lifecycle_persistence());
        receiver.set_lifecycle_persistence_enabled(false);
        assert!(receiver.security.activation_pending);
        assert!(receiver.pending_lifecycle_replay().is_none());
        assert!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );
        assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
        assert_eq!(
            block_on(receiver.nlde_data_request(ORIGIN, 5, &[0x01], true, false)).err(),
            Some(NwkStatus::NotPermitted),
        );
        assert!(receiver.mac.tx_history().is_empty());
    }
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_some());
    block_on(receiver.complete_lifecycle_persistence());
    assert!(!receiver.security.activation_pending);
    assert!(
        !receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
    assert!(block_on(receiver.nlde_data_request(ORIGIN, 5, &[0x01], true, false)).is_ok());
}

#[test]
fn activated_parent_leave_keeps_its_security_persistence_precedence() {
    let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    receiver.nib.parent_address = ORIGIN;
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Command, ORIGIN, OUR_ADDR),
        &[NwkCommandId::Leave as u8, 0x40],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert!(matches!(
        receiver.take_command_outcome(),
        Some(NwkCommandOutcome::LeaveRequested { .. })
    ));
    receiver.classify_pending_lifecycle_replay(NwkLifecyclePersistence::ChildState);
    assert_eq!(
        receiver.pending_lifecycle_replay().unwrap().1,
        NwkLifecyclePersistence::SecurityState
    );
    assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
    assert!(
        receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
}

#[test]
fn activation_from_ordinary_command_or_self_conflict_requires_a_security_snapshot() {
    for self_conflict in [false, true] {
        let mut receiver = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let mut header = frame(NwkFrameType::Command, ORIGIN, OUR_ADDR);
        if self_conflict {
            header.src_addr = OUR_ADDR;
            header.src_ieee = Some(ORIGIN_IEEE);
            header.frame_control.src_ieee_present = true;
        }
        let on_air = frame_with_network_key(
            &header,
            &[NwkCommandId::EdTimeoutResponse as u8, 0, 0],
            [0x42; 16],
            KEY_SEQ + 1,
            10,
        );
        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("activation must not commit replay before its snapshot");
        assert!(
            block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
                &on_air,
                42,
                None,
                &mut commit,
            ))
            .is_none()
        );
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
        assert_eq!(
            receiver.security.active_key().unwrap().seq_number,
            KEY_SEQ + 1
        );
        assert_eq!(
            receiver.pending_lifecycle_replay().unwrap().1,
            NwkLifecyclePersistence::SecurityState
        );
        assert!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );
        assert_eq!(receiver.take_command_outcome().is_some(), self_conflict);
    }
}

#[test]
#[cfg(feature = "router")]
fn storeless_activation_relays_with_the_new_key_and_nib_sequence() {
    for dst in [ShortAddress::BROADCAST, FAR] {
        let mut receiver = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
        receiver.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let on_air = frame_with_network_key(
            &frame(NwkFrameType::Data, ORIGIN, dst),
            &[0xAB],
            [0x42; 16],
            KEY_SEQ + 1,
            10,
        );
        let _ = block_on(receiver.process_incoming_nwk_frame(&on_air, 42));
        send_scheduled_relays(&mut receiver);
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
        assert!(!receiver.security.activation_pending);
        assert!(receiver.pending_lifecycle_replay().is_none());
        assert_eq!(receiver.mac.tx_history().len(), 1);
        let (_, aux, payload) =
            decrypt_recorded_with_key(&recorded_frame(&receiver, 0), &[0x42; 16]);
        assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
        assert_eq!(payload.as_slice(), &[0xAB]);
    }
}

#[test]
#[cfg(feature = "router")]
fn activated_child_leave_still_waits_for_the_child_store() {
    let mut receiver = parent_with_sleepy_child();
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Command, ORIGIN, OUR_ADDR),
        &[NwkCommandId::Leave as u8, 0],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert!(matches!(
        receiver.take_command_outcome(),
        Some(NwkCommandOutcome::DeviceLeft { .. })
    ));
    receiver.classify_pending_lifecycle_replay(NwkLifecyclePersistence::SecurityState);
    assert_eq!(
        receiver.pending_lifecycle_replay().unwrap().1,
        NwkLifecyclePersistence::ChildState
    );
    assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
    assert!(
        receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
}

#[test]
#[cfg(feature = "router")]
fn activation_defers_broadcast_and_unicast_relays_until_durable_completion() {
    for dst in [ShortAddress::BROADCAST, ShortAddress(0xFFFB), FAR] {
        let mut receiver = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
        receiver.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let header = frame(NwkFrameType::Data, ORIGIN, dst);
        let on_air = frame_with_network_key(&header, &[0xAB], [0x42; 16], KEY_SEQ + 1, 10);
        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("no replay commit before the security snapshot");
        let indication = block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
            &on_air,
            42,
            Some(PEER),
            &mut commit,
        ));
        assert_eq!(indication.is_some(), dst == ShortAddress::BROADCAST);
        assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ + 1);
        assert_eq!(
            receiver.pending_lifecycle_replay().unwrap().1,
            NwkLifecyclePersistence::SecurityState
        );
        assert!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );
        assert!(!receiver.btr.is_duplicate(ORIGIN, header.seq_number));
        assert!(receiver.mac.tx_history().is_empty());
        assert_eq!(receiver.nib.outgoing_frame_counter, 0);
        assert_eq!(
            receiver
                .pending_lifecycle_relay
                .as_ref()
                .unwrap()
                .previous_hop,
            PEER
        );
        assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
        send_scheduled_relays(&mut receiver);
        assert!(receiver.mac.tx_history().is_empty());

        // Simulates the owner having committed snapshot, child state
        // (if any), and replay floor; only this call may release the relay.
        block_on(receiver.complete_lifecycle_persistence());
        send_scheduled_relays(&mut receiver);
        assert_eq!(receiver.mac.tx_history().len(), 1);
        assert_eq!(
            tx_short_dst(&receiver.mac.tx_history()[0]),
            Some(if dst == FAR {
                NEXT_HOP
            } else {
                ShortAddress::BROADCAST
            })
        );
        let (relayed, aux, payload) =
            decrypt_recorded_with_key(&recorded_frame(&receiver, 0), &[0x42; 16]);
        assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
        assert_eq!(aux.source_address, RELAY_IEEE);
        assert_eq!(payload.as_slice(), &[0xAB]);
        assert_eq!(relayed.radius, header.radius - 1);
        assert_eq!(relayed.src_addr, ORIGIN);
        assert_eq!(relayed.dst_addr, dst);
        assert!(
            !receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );
        assert_eq!(
            receiver.btr.is_duplicate(ORIGIN, header.seq_number),
            dst != FAR
        );
        block_on(receiver.complete_lifecycle_persistence());
        send_scheduled_relays(&mut receiver);
        assert_eq!(receiver.mac.tx_history().len(), 1);
    }
}

#[test]
#[cfg(feature = "router")]
fn activation_abort_discards_deferred_relay_without_poisoning_btr_or_replay() {
    for dst in [ShortAddress::BROADCAST, FAR] {
        let mut receiver = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
        receiver.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
        assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        let header = frame(NwkFrameType::Data, ORIGIN, dst);
        let on_air = frame_with_network_key(&header, &[0xAB], [0x42; 16], KEY_SEQ + 1, 10);
        receiver.set_lifecycle_persistence_enabled(true);
        let _ = block_on(receiver.process_incoming_nwk_frame(&on_air, 42));
        receiver.abort_lifecycle_persistence();
        assert!(receiver.pending_lifecycle_relay.is_none());
        block_on(receiver.complete_lifecycle_persistence());
        send_scheduled_relays(&mut receiver);
        assert!(receiver.mac.tx_history().is_empty());
        assert_eq!(receiver.nib.outgoing_frame_counter, 0);
        assert!(!receiver.btr.is_duplicate(ORIGIN, header.seq_number));
        assert!(
            receiver
                .security
                .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
        );

        receiver.set_lifecycle_persistence_enabled(true);
        let mut commit = |_| panic!("a failed activation must not take the replay fast path");
        let _ = block_on(receiver.process_incoming_nwk_frame_from_with_replay_commit(
            &on_air,
            42,
            None,
            &mut commit,
        ));
        assert!(receiver.mac.tx_history().is_empty());
        block_on(receiver.complete_lifecycle_persistence());
        send_scheduled_relays(&mut receiver);
        assert_eq!(receiver.mac.tx_history().len(), 1);
    }
}

#[test]
#[cfg(feature = "router")]
fn btr_duplicate_with_staged_key_does_not_activate_it() {
    let mut receiver = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let header = frame(NwkFrameType::Data, ORIGIN, ShortAddress::BROADCAST);
    let on_air = frame_with_network_key(&header, &[0xAB], [0x42; 16], KEY_SEQ + 1, 10);
    receiver.btr.record(ORIGIN, header.seq_number);
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(receiver.nib.active_key_seq_number, KEY_SEQ);
    assert_eq!(receiver.security.active_key().unwrap().seq_number, KEY_SEQ);
    assert!(receiver.pending_lifecycle_replay().is_none());
    assert!(
        receiver
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
    assert!(receiver.mac.tx_history().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn activated_route_record_appends_this_hop_only_after_completion() {
    let mut receiver = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    receiver.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Command, ORIGIN, FAR),
        &[NwkCommandId::RouteRecord as u8, 0],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert!(receiver.mac.tx_history().is_empty());
    assert_eq!(
        receiver.pending_lifecycle_replay().unwrap().1,
        NwkLifecyclePersistence::SecurityState
    );
    block_on(receiver.complete_lifecycle_persistence());
    let (_, aux, payload) = decrypt_recorded_with_key(&recorded_frame(&receiver, 0), &[0x42; 16]);
    assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
    assert_eq!(route_record_relays(&payload).as_slice(), &[OUR_ADDR]);
}

#[test]
#[cfg(feature = "router")]
fn activated_unicast_is_not_exposed_to_a_sleepy_child_before_completion() {
    let mut receiver = parent_with_sleepy_child();
    assert!(receiver.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let on_air = frame_with_network_key(
        &frame(NwkFrameType::Data, PEER, ORIGIN),
        &[0xAB],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    receiver.set_lifecycle_persistence_enabled(true);
    assert!(block_on(receiver.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert!(!receiver.indirect_queue().has_pending(ORIGIN));
    assert!(receiver.mac.indirect_pending_history().is_empty());
    assert!(receiver.mac.tx_history().is_empty());
    block_on(receiver.complete_lifecycle_persistence());
    assert!(receiver.indirect_queue().has_pending(ORIGIN));
    assert_eq!(
        receiver.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, ORIGIN), true)),
    );
    assert!(receiver.mac.tx_history().is_empty());
}

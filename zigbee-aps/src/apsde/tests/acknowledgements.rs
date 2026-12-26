//! APS acknowledgements and the retransmission table.

use super::*;

/// R22 §2.2.4.1.3 and §2.2.5.1.1.5: an APS *command* frame that requests an
/// acknowledgement is acknowledged like any other APS frame, and the ACK
/// uses the command format — no endpoints, cluster or profile identifier.
///
/// Generic R22 conformance, not a workaround: in the 2026-08-09 ZiGate
/// v3.23 capture every Transport-Key and Confirm-Key carries
/// `ack_request = 0`, so that coordinator never waited on this ACK. Other
/// coordinators do set the bit.
#[test]
#[cfg(feature = "router")]
fn an_acknowledged_aps_command_queues_a_command_format_ack() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let global_key = *aps.security().default_tc_link_key();

    let tc_security = crate::security::ApsSecurity::new();
    let mut confirm_key = [0u8; 11];
    confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    confirm_key[1] = 0x00;
    confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
    confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &global_key,
        &TC_IEEE,
        0x21,
        0x0000_0300,
        crate::security::KEY_ID_DATA_KEY,
        true,
        &confirm_key,
        &mut frame,
    )
    .unwrap();

    let mut buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        )
        .is_none()
    );

    let pending = aps
        .pending_aps_ack
        .clone()
        .expect("an APS command frame that requests an ACK must be acknowledged");
    assert!(
        pending.command,
        "the ACK for a command frame uses the command acknowledgement format"
    );
    assert_eq!(pending.dst_addr, ShortAddress::COORDINATOR);
    assert_eq!(pending.aps_counter, 0x21);

    // …and it is actually put on the air, clearing the pending slot.
    aps.nwk_mut().mac_mut().clear_tx_history();
    assert!(block_on(aps.send_pending_aps_ack()).is_ok());
    assert!(aps.pending_aps_ack.is_none());
    assert_eq!(
        aps.nwk().mac().tx_history().len(),
        1,
        "the command acknowledgement must be transmitted"
    );
}

/// An APS command frame that does not request an acknowledgement must not
/// generate one — the extra unicast would be pure air time.
#[test]
#[cfg(feature = "router")]
fn an_unacknowledged_aps_command_queues_no_ack() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let global_key = *aps.security().default_tc_link_key();

    let tc_security = crate::security::ApsSecurity::new();
    let mut confirm_key = [0u8; 11];
    confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    confirm_key[1] = 0x00;
    confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
    confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &global_key,
        &TC_IEEE,
        0x22,
        0x0000_0400,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &confirm_key,
        &mut frame,
    )
    .unwrap();

    let mut buf = ApsFrameBuffer::new();
    let _ = aps.process_incoming_aps_frame(
        &frame[..len],
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(TC_IEEE)),
        &mut buf,
    );
    assert!(aps.pending_aps_ack.is_none());
}

/// The acknowledgement is network-secured, so it cannot be produced before
/// a network key is active. The Transport-Key that delivers that very key
/// must therefore never leave a pending ACK behind for a later frame to
/// flush with a stale APS counter.
#[test]
#[cfg(feature = "router")]
fn an_aps_command_before_the_network_key_queues_no_ack() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
    nwk.set_joined(true);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = LOCAL_SHORT;
        nib.parent_address = ShortAddress::COORDINATOR;
        nib.ieee_address = LOCAL_IEEE;
    }
    let mut aps = ApsLayer::new(nwk);
    assert!(aps.nwk().security().active_key().is_none());

    let tc_security = crate::security::ApsSecurity::new();
    let transport_key_key =
        crate::security::derive_key_transport_key(aps.security().default_tc_link_key());
    let mut transport_key = [0u8; 35];
    transport_key[0] = crate::frames::ApsCommandId::TransportKey as u8;
    transport_key[1] = 0x01;
    transport_key[2..18].copy_from_slice(&TEST_NETWORK_KEY);
    transport_key[18] = 0;
    transport_key[19..27].copy_from_slice(&LOCAL_IEEE);
    transport_key[27..35].copy_from_slice(&TC_IEEE);
    let mut frame = [0u8; 96];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &transport_key_key,
        &TC_IEEE,
        0x07,
        0x0000_0100,
        crate::security::KEY_ID_KEY_TRANSPORT,
        true,
        &transport_key,
        &mut frame,
    )
    .unwrap();

    let mut buf = ApsFrameBuffer::new();
    let _ = aps.process_incoming_aps_frame(
        &frame[..len],
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(false, None),
        &mut buf,
    );
    assert!(
        aps.pending_aps_ack.is_none(),
        "an ACK that cannot be network-secured must not be queued"
    );
}

/// R22 §2.2.4.1.3: a duplicate unicast data frame is discarded *after* its
/// acknowledgement is regenerated. A duplicate only exists because the
/// sender did not see the first ACK, so answering with silence keeps it
/// retransmitting until its own budget runs out.
#[test]
#[cfg(feature = "router")]
fn a_duplicate_data_frame_is_still_acknowledged() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: true,
            extended_header: false,
        },
        dst_endpoint: Some(0x00),
        group_address: None,
        cluster_id: Some(0x0004),
        profile_id: Some(0x0000),
        src_endpoint: Some(0x00),
        aps_counter: 0x77,
        extended_header: None,
    };
    let mut frame = [0u8; 32];
    let header_len = header.serialize(&mut frame);
    frame[header_len..header_len + 4].copy_from_slice(&[0x11, 0x11, 0x11, 0x01]);
    let len = header_len + 4;

    let mut buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        )
        .is_some(),
        "the first copy is dispatched"
    );
    let first = aps.pending_aps_ack.clone().expect("first copy is acked");
    assert_eq!(first.aps_counter, 0x77);
    assert!(!first.command);
    aps.pending_aps_ack = None;

    let mut buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        )
        .is_none(),
        "a duplicate is not dispatched a second time"
    );
    let repeat = aps
        .pending_aps_ack
        .clone()
        .expect("a duplicate must still be acknowledged");
    assert_eq!(repeat.aps_counter, 0x77);
    assert_eq!(repeat.dst_addr, ShortAddress::COORDINATOR);
    assert!(!repeat.command);
}

/// An APS retransmission repeats the original *unicast* (R22 §2.2.5.2.2):
/// the destination travels with the frame so a retry can never be turned
/// into a network-wide broadcast.
#[test]
#[cfg(feature = "router")]
fn an_aps_retransmission_keeps_its_unicast_destination() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
        .expect("a free ACK slot");

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    let retransmissions = aps.age_ack_table();
    assert_eq!(retransmissions.len(), 1);
    assert_eq!(retransmissions[0].dst_addr, ShortAddress(0x1234));
    assert_eq!(retransmissions[0].frame.as_slice(), &[0xAA, 0xBB, 0xCC]);
}

/// `adaptive-indirect`: an acknowledged unicast to a sleepy child waits
/// for the child's indirect hold plus `apscAckWaitDuration` before the
/// retry, so a retry never sits in the indirect queue beside the copy the
/// child has not polled yet. Mains destinations keep the plain window.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_sleepy_child_gets_its_indirect_hold_added_to_the_ack_wait() {
    const CHILD: ShortAddress = ShortAddress(0x3D7A);
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(
        aps.nwk_mut()
            .restore_child([0x60; 8], CHILD, false, true, false, 8)
    );
    // A child restored after a reboot is held at the conservative bound
    // (its End Device Timeout, capped) until its long poll is relearned.
    let hold_secs = aps.nwk().sleepy_child_hold_secs(CHILD).unwrap();
    assert_eq!(hold_secs, zigbee_nwk::poll_estimate::MAX_HOLD_SECS);
    let hold_us = u32::from(hold_secs) * 1_000_000;
    aps.register_ack_pending(0x42, CHILD.0, &[0xAA])
        .expect("a free ACK slot");
    aps.register_ack_pending(0x43, 0x1234, &[0xBB])
        .expect("a free ACK slot");

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    let due = aps.age_ack_table();
    assert_eq!(due.len(), 1, "only the mains destination is due");
    assert_eq!(due[0].dst_addr, ShortAddress(0x1234));

    // The mains retry restarts its own 1.5 s windows meanwhile.
    let due_for = |aps: &mut ApsLayer<MockMac>, dst| {
        aps.age_ack_table()
            .iter()
            .any(|retry| retry.dst_addr == dst)
    };
    advance_aps_clock(&mut aps, hold_us - 1);
    assert!(!due_for(&mut aps, CHILD));
    advance_aps_clock(&mut aps, 1);
    assert!(due_for(&mut aps, CHILD));
}

/// The frame queued for a sleepy child goes with the child: the retry leaves
/// at once, the way the child has now, and waits as for any sleepy device.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_frame_for_a_child_that_moved_is_sent_again_at_once() {
    const CHILD: ShortAddress = ShortAddress(0x3D7A);
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(
        aps.nwk_mut()
            .restore_child([0x60; 8], CHILD, false, true, false, 8)
    );
    aps.register_ack_pending(0x42, CHILD.0, &[0xAA])
        .expect("a free ACK slot");
    assert!(aps.age_ack_table().is_empty());
    aps.nwk_mut().note_child_rejoined_elsewhere(&[0x60; 8]);
    assert_eq!(aps.age_ack_table().len(), 1);
    assert!(aps.age_ack_table().is_empty());
    let wait = crate::APS_ACK_WAIT_DURATION_US + crate::REMOTE_INDIRECT_HOLD_US;
    advance_aps_clock(&mut aps, wait - 1);
    assert!(aps.age_ack_table().is_empty());
    advance_aps_clock(&mut aps, 1);
    assert_eq!(aps.age_ack_table().len(), 1);
}

/// `adaptive-indirect`: an extended-timeout send (ZRHP `tx_options` bit5)
/// to a sleepy device behind another parent waits that parent's default
/// 7.68 s transaction lifetime longer; the flag covers one transaction.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn an_extended_timeout_send_waits_for_the_remote_parent_hold() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.set_extended_timeout(true);
    aps.register_ack_pending(0x42, 0x4444, &[0xAA])
        .expect("a free ACK slot");
    aps.register_ack_pending(0x43, 0x5555, &[0xBB])
        .expect("a free ACK slot");

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    let due = aps.age_ack_table();
    assert_eq!(due.len(), 1, "the flag applied to the first send only");
    assert_eq!(due[0].dst_addr, ShortAddress(0x5555));
    let due_for = |aps: &mut ApsLayer<MockMac>, dst| {
        aps.age_ack_table()
            .iter()
            .any(|retry| retry.dst_addr == ShortAddress(dst))
    };
    advance_aps_clock(&mut aps, crate::REMOTE_INDIRECT_HOLD_US - 1);
    assert!(!due_for(&mut aps, 0x4444));
    advance_aps_clock(&mut aps, 1);
    assert!(due_for(&mut aps, 0x4444));
}

/// A burst of acknowledged unicasts — a ZDO interview answers several in a
/// row — must not lose retry tracking for the newest frame just because
/// older transmissions are still inside their acknowledgement window.
#[test]
#[cfg(feature = "router")]
fn a_full_ack_table_reuses_the_longest_waiting_slot() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    let capacity = crate::APS_ACK_TABLE_SIZE;

    // Fill the table, each entry 100 ms apart and all still well inside
    // their window.
    for slot in 0..capacity {
        assert_eq!(
            aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8]),
            Some(slot)
        );
        advance_aps_clock(&mut aps, 100_000);
    }

    // One more: it takes the oldest slot, and the oldest frame is gone.
    let reused = aps
        .register_ack_pending(0xEE, 0x2222, &[0xEE])
        .expect("the newest transmission is always tracked");
    assert_eq!(reused, 0, "the longest-waiting entry is the one reused");
    assert!(
        !aps.confirm_ack(0x1000, 0),
        "the evicted transmission is no longer tracked"
    );
    assert!(
        aps.confirm_ack(0x2222, 0xEE),
        "the newest transmission is tracked"
    );
    assert!(
        aps.confirm_ack(0x1000 + capacity as u16 - 1, capacity as u8 - 1),
        "the other in-flight transmissions are untouched"
    );
}

/// A pinned entry (a host's acknowledged unicast) is never evicted: the
/// host would hear NOT_DELIVERED for a frame that may still arrive. With
/// every entry pinned, a further transaction is left untracked instead.
#[test]
#[cfg(feature = "router")]
fn pinned_entries_are_never_evicted() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let capacity = crate::APS_ACK_TABLE_SIZE;
    aps.set_pin_next_ack(true);
    for slot in 0..capacity - 1 {
        aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
            .expect("room");
        advance_aps_clock(&mut aps, 1_000);
    }
    aps.set_pin_next_ack(false);
    // The last entry is the stack's own, and the newest.
    aps.register_ack_pending(0xE0, 0x2000, &[0xE0])
        .expect("room");
    assert_eq!(aps.ack_slots_free(), 0);
    // Full: the stack's own frame is evicted, although the pinned ones
    // waited longer.
    let reused = aps.register_ack_pending(0xE1, 0x2001, &[0xE1]).unwrap();
    assert_eq!(reused, capacity - 1);
    assert!(!aps.confirm_ack(0x2000, 0xE0), "the unpinned entry went");
    // Every entry pinned: nothing is evicted, the newcomer is untracked.
    aps.set_pin_next_ack(true);
    assert!(
        aps.confirm_ack(0x2001, 0xE1),
        "acknowledged: its slot is free"
    );
    aps.register_ack_pending(0xE2, 0x2002, &[0xE2])
        .expect("free slot");
    aps.set_pin_next_ack(false);
    assert_eq!(aps.register_ack_pending(0xE3, 0x2003, &[0xE3]), None);
    aps.set_pin_next_ack(true);
    assert_eq!(aps.register_ack_pending(0xE4, 0x2004, &[0xE4]), None);
    aps.set_pin_next_ack(false);
    for slot in 0..capacity - 1 {
        assert!(
            aps.confirm_ack(0x1000 + slot as u16, slot as u8),
            "pinned entry {slot} kept"
        );
    }
    assert!(aps.confirm_ack(0x2002, 0xE2));
}

/// `ack_slots_free` counts the transactions still waiting for an ACK; an
/// acknowledged one frees its slot at once, and reusing that slot keeps
/// its handle answerable.
#[test]
#[cfg(feature = "router")]
fn acknowledged_entries_free_their_slot_at_once() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let capacity = crate::APS_ACK_TABLE_SIZE;
    assert_eq!(aps.ack_slots_free(), capacity);
    for slot in 0..capacity {
        aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
            .expect("room");
    }
    assert_eq!(aps.ack_slots_free(), 0);
    let handle = aps.ack_handle(0x1000, 0).unwrap();
    assert!(aps.confirm_ack(0x1000, 0));
    assert_eq!(aps.ack_slots_free(), 1);
    // The confirmed slot is reused before any maintenance pass, without
    // evicting a waiting transaction.
    assert_eq!(aps.register_ack_pending(0xEE, 0x2222, &[0xEE]), Some(0));
    assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Confirmed));
    for slot in 1..capacity {
        assert!(aps.confirm_ack(0x1000 + slot as u16, slot as u8));
    }
    assert!(aps.confirm_ack(0x2222, 0xEE));
}

/// Router builds track eight acknowledged unicasts. If all eight become
/// due in the same maintenance pass, every one must be returned without
/// silently consuming retry budgets for entries beyond a smaller output
/// queue.
#[test]
#[cfg(feature = "router")]
fn every_due_ack_entry_is_returned_for_retransmission() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let capacity = crate::APS_ACK_TABLE_SIZE;

    for slot in 0..capacity {
        aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
            .expect("the router ACK table has room");
    }

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    let retransmissions = aps.age_ack_table();
    assert_eq!(retransmissions.len(), capacity);
    for (slot, retransmission) in retransmissions.iter().enumerate() {
        assert_eq!(retransmission.dst_addr, ShortAddress(0x1000 + slot as u16));
        assert_eq!(retransmission.frame.as_slice(), &[slot as u8]);
    }
}

/// `apscAckWaitDuration` (R22 Table 2-24) is a *time*, not a call count.
/// Maintenance runs far more often than once per acknowledgement window —
/// on a sleepy build it can run every few milliseconds — and every one of
/// those calls used to consume a retry, so a single unicast put four
/// copies on the air back to back and then gave up within tens of
/// milliseconds, long before any acknowledgement could arrive.
#[test]
#[cfg(feature = "router")]
fn no_retransmission_happens_before_the_ack_wait_duration() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
        .expect("a free ACK slot");

    // 20 ms of maintenance ticks all the way up to the window edge.
    let mut elapsed = 0u32;
    while elapsed + 20_000 < crate::APS_ACK_WAIT_DURATION_US {
        assert!(
            aps.age_ack_table().is_empty(),
            "no retry may be sent {elapsed} us into the acknowledgement window"
        );
        advance_aps_clock(&mut aps, 20_000);
        elapsed += 20_000;
    }
    // Still one tick short of the full window.
    assert!(aps.age_ack_table().is_empty());

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - elapsed);
    assert_eq!(
        aps.age_ack_table().len(),
        1,
        "exactly one retry is due once the full window has elapsed"
    );
}

/// Each successive retry gets its own full `apscAckWaitDuration`, and the
/// entry is only abandoned one further window after the last retry. With
/// `apscMaxFrameRetries = 3` that is four windows of tracking in total.
#[test]
#[cfg(feature = "router")]
fn successive_retransmissions_each_wait_a_full_ack_window() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
        .expect("a free ACK slot");

    for retry in 1..=3 {
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
        assert!(
            aps.age_ack_table().is_empty(),
            "retry {retry} must not start before its own full window"
        );
        advance_aps_clock(&mut aps, 1);
        let retransmissions = aps.age_ack_table();
        assert_eq!(
            retransmissions.len(),
            1,
            "retry {retry} is due exactly once"
        );
        assert_eq!(retransmissions[0].dst_addr, ShortAddress(0x1234));
    }

    // The retry budget is spent; the entry still waits one last window
    // before it is abandoned.
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
    assert!(aps.age_ack_table().is_empty());
    advance_aps_clock(&mut aps, 1);
    assert!(
        aps.age_ack_table().is_empty(),
        "an exhausted entry times out instead of retransmitting again"
    );
    assert!(
        aps.take_ack_status(0x42).is_none(),
        "the timed-out entry has been released"
    );
}

/// Both ends of one acknowledged command, a Toggle: whatever copies and
/// acknowledgements are lost, it is delivered once, and the sender claims a
/// delivery only if there was one. With maintenance once a second the last
/// copy leaves 6 s after the first. Every copy keeps the radius asked for.
#[test]
#[cfg(feature = "router")]
fn a_repeated_command_is_delivered_once_whatever_is_lost() {
    for period_us in [100_000, 1_000_000] {
        for lost in 0..=u8::MAX {
            let mut sender = aps_node(DeviceType::Router, LOCAL_SHORT);
            let mut receiver = aps_node(DeviceType::Router, PEER_SHORT);
            for (aps, peer) in [(&mut sender, PEER_SHORT), (&mut receiver, LOCAL_SHORT)] {
                aps.nwk_mut().update_neighbor_address(peer, [0x33; 8]);
            }
            let mut request = secured_request(
                ApsAddressMode::Short,
                ApsAddress::Short(PEER_SHORT),
                &[0x01, 0x2A, 0x02],
            );
            request.tx_options.security_enabled = false;
            request.radius = 5;
            block_on(sender.apsde_data_request(&request)).unwrap();
            let mut copy = Some(nwk_payload(sender.nwk().mac().tx_history().last().unwrap()));
            let (mut on_air, mut arrived, mut deliveries) = (0, 0, 0);
            let mut arrives = || {
                on_air += 1;
                lost & 1 << (on_air - 1) == 0
            };
            while sender.has_pending_ack() {
                if let Some(frame) = copy.take()
                    && arrives()
                {
                    arrived += 1;
                    let mut buf = ApsFrameBuffer::new();
                    deliveries += usize::from(
                        receiver
                            .process_incoming_aps_frame(
                                &frame,
                                LOCAL_SHORT,
                                PEER_SHORT,
                                200,
                                IncomingNwkSecurity::new(true, Some(LOCAL_IEEE)),
                                &mut buf,
                            )
                            .is_some(),
                    );
                    receiver.complete_data_persistence();
                    block_on(receiver.send_pending_aps_ack()).unwrap();
                    let ack = nwk_payload(receiver.nwk().mac().tx_history().last().unwrap());
                    if arrives() {
                        sender.process_incoming_aps_frame(
                            &ack,
                            PEER_SHORT,
                            LOCAL_SHORT,
                            200,
                            IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
                            &mut buf,
                        );
                        continue;
                    }
                }
                advance_aps_clock(&mut sender, period_us);
                advance_aps_clock(&mut receiver, period_us);
                copy = sender.age_ack_table().pop().map(|retry| {
                    assert_eq!(retry.radius, 5);
                    retry.frame
                });
            }
            assert_eq!(deliveries, arrived.min(1), "lost {lost:08b}");
            if sender.consecutive_ack_failures() == 0 {
                assert_eq!(deliveries, 1, "lost {lost:08b}");
            }
        }
    }
}

/// Unicasts that exhaust every retry count as end-to-end failures until
/// an APS ACK proves delivery again (parent-loss evidence for a SED).
#[test]
#[cfg(feature = "router")]
fn exhausted_acknowledged_unicasts_count_until_an_ack_arrives() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    for counter in [0x40, 0x41] {
        aps.register_ack_pending(counter, 0x0000, &[0xAA])
            .expect("a free ACK slot");
        for _ in 0..=3 {
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
            let _ = aps.age_ack_table();
        }
    }
    assert_eq!(aps.consecutive_ack_failures(), 2);

    aps.register_ack_pending(0x42, 0x0000, &[0xAA])
        .expect("a free ACK slot");
    assert!(aps.confirm_ack(0x0000, 0x42));
    assert_eq!(aps.consecutive_ack_failures(), 0);

    aps.register_ack_pending(0x43, 0x0000, &[0xAA])
        .expect("a free ACK slot");
    for _ in 0..=3 {
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let _ = aps.age_ack_table();
    }
    assert_eq!(aps.consecutive_ack_failures(), 1);
    aps.clear_ack_failures();
    assert_eq!(aps.consecutive_ack_failures(), 0);
}

/// A concentrator coordinator whose APS-acknowledged unicast runs out of
/// retries schedules a repair MTORR (one minimum interval after the
/// previous one) instead of leaving a router that may be cut off from it
/// until the next discovery period.
#[test]
#[cfg(feature = "ncp-capacity")]
fn an_exhausted_unicast_schedules_a_concentrator_repair() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.nwk_mut().nib_mut().parent_address = ShortAddress::BROADCAST;
    aps.nwk_mut()
        .configure_concentrator(Some(zigbee_nwk::routing::ConcentratorConfig::new(
            zigbee_nwk::routing::ConcentratorType::HighRam,
        )))
        .unwrap();
    block_on(aps.nwk_mut().process_pending_routing());
    assert_eq!(aps.nwk().concentrator_stats().mtorr_sent, 1, "startup");

    aps.register_ack_pending(0x40, 0x1234, &[0xAA])
        .expect("a free ACK slot");
    for _ in 0..=3 {
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let _ = aps.age_ack_table();
    }
    assert_eq!(aps.consecutive_ack_failures(), 1);
    aps.nwk_mut().tick_router_maintenance(10);
    block_on(aps.nwk_mut().process_pending_routing());
    assert_eq!(
        aps.nwk().concentrator_stats().mtorr_sent,
        2,
        "the repair, 10 s after startup rather than 60 s"
    );
}

/// An acknowledgement that arrives inside the wait window ends the
/// transmission: no retry is ever put on the air and the slot is freed.
#[test]
#[cfg(feature = "router")]
fn an_acknowledgement_inside_the_window_cancels_the_retransmission() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
        .expect("a free ACK slot");

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US / 2);
    assert!(aps.confirm_ack(0x1234, 0x42));

    assert!(
        aps.age_ack_table().is_empty(),
        "an acknowledged frame is never retransmitted"
    );
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US * 4);
    assert!(
        aps.age_ack_table().is_empty(),
        "and it stays silent once the window it would have used has passed"
    );
    assert!(
        aps.take_ack_status(0x42).is_none(),
        "the acknowledged entry has been released"
    );
}

/// A confirmed transmission must free its ACK-table slot. The table holds
/// four entries on a sensor build, so leaving confirmed entries active
/// would permanently exhaust it after the first handful of acknowledged
/// unicasts and silently stop tracking everything sent afterwards.
#[test]
#[cfg(feature = "router")]
fn a_confirmed_transmission_frees_its_ack_slot() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    let capacity = crate::APS_ACK_TABLE_SIZE;

    for round in 0..(capacity * 3) {
        let counter = round as u8;
        assert!(
            aps.register_ack_pending(counter, 0x0000, &[0xDE, 0xAD])
                .is_some(),
            "slot {round} must be available once earlier transmissions are confirmed"
        );
        assert!(aps.confirm_ack(0x0000, counter));
        assert!(
            aps.age_ack_table().is_empty(),
            "a confirmed transmission is never retransmitted"
        );
    }
}

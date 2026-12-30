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
    advance_aps_clock(&mut aps, 10_000_000);
    let poll = MacAddress::Short(TEST_PAN, CHILD);
    block_on(aps.nwk_mut().service_child_data_request(poll)).unwrap();
    advance_aps_clock(&mut aps, hold_us - 10_000_000 - 1);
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

/// A router next to the always-on device `CHILD_SHORT`.
#[cfg(feature = "router")]
fn node_next_to_a_device() -> ApsLayer<MockMac> {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    aps
}

/// A unicast to `CHILD_SHORT` without APS security.
#[cfg(feature = "router")]
fn unicast(aps: &mut ApsLayer<MockMac>, ack_request: bool) -> Result<u8, ApsStatus> {
    let mut request = secured_request(
        ApsAddressMode::Short,
        ApsAddress::Short(CHILD_SHORT),
        &SECURED_PAYLOAD,
    );
    request.tx_options.security_enabled = false;
    request.tx_options.ack_request = ack_request;
    block_on(aps.apsde_data_request(&request)).map(|confirm| confirm.aps_counter)
}

/// The runtime's APS maintenance after one more `apscAckWaitDuration`: the
/// frames that were due.
#[cfg(feature = "router")]
fn repeats_after_a_wait(aps: &mut ApsLayer<MockMac>) -> usize {
    advance_aps_clock(aps, crate::APS_ACK_WAIT_DURATION_US);
    let due = aps.age_ack_table();
    for retry in &due {
        let sent =
            block_on(
                aps.nwk_mut()
                    .nlde_data_request(retry.dst_addr, 5, &retry.frame, true, true),
            );
        if !matches!(sent, Err(zigbee_nwk::NwkStatus::ChannelAccessFailure)) {
            aps.note_repeat_on_air(retry);
        }
    }
    due.len()
}

/// The channel stayed busy and the MAC gave the frame up: the normal repeat
/// sends it, with and without APS security, and its ACK completes it.
#[test]
#[cfg(feature = "router")]
fn an_acknowledged_unicast_given_up_on_a_busy_channel_is_repeated() {
    for secured in [false, true] {
        let mut aps = if secured {
            secured_unicast_node(0x1000).0
        } else {
            node_next_to_a_device()
        };
        aps.nwk_mut().mac_mut().clear_tx_history();
        aps.nwk_mut().mac_mut().set_busy_channel(1);
        let counter = if secured {
            send_secured_unicast(&mut aps)
        } else {
            unicast(&mut aps, true).expect("APS repeats it")
        };
        assert!(aps.nwk().mac().tx_history().is_empty());
        assert!(aps.has_pending_ack());

        assert_eq!(repeats_after_a_wait(&mut aps), 1);
        assert_eq!(aps.nwk().mac().tx_history().len(), 1);
        assert!(aps.confirm_ack_with_security(CHILD_SHORT.0, counter, secured));
        assert_eq!(repeats_after_a_wait(&mut aps), 0);
    }
}

/// A channel that stays busy: the frame ends like any unacknowledged one,
/// after its three repeats, and leaves its place in the table. It was never on
/// air, so its missing ACK says nothing about the parent. One repeat on air is
/// enough, and it does.
#[test]
#[cfg(feature = "router")]
fn a_unicast_on_a_channel_that_stays_busy_ends_without_an_ack() {
    for (busy, failures, unsent) in [(u32::MAX, 0, 1), (3, 1, 0)] {
        let mut aps = node_next_to_a_device();
        aps.nwk_mut().mac_mut().set_busy_channel(busy);
        let slots = aps.ack_slots_free();
        let counter = unicast(&mut aps, true).expect("APS repeats it");
        let handle = aps.ack_handle(CHILD_SHORT.0, counter).expect("tracked");
        assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Pending));
        for _ in 0..3 {
            assert_eq!(repeats_after_a_wait(&mut aps), 1);
        }
        assert_eq!(repeats_after_a_wait(&mut aps), 0);
        assert_eq!(aps.ack_status(handle), None, "no ACK");
        assert_eq!(aps.consecutive_ack_failures(), failures);
        assert_eq!(aps.unsent_unicasts(), unsent);
        assert_eq!(aps.ack_slots_free(), slots);
    }
}

/// With a full table a frame the channel had no room for is refused and takes
/// no place from a frame that waits for its ACK; nor does a later frame take
/// the place of one that still has to be sent.
#[test]
#[cfg(feature = "router")]
fn a_unicast_that_was_never_on_air_evicts_nobody_and_is_not_evicted() {
    let mut aps = node_next_to_a_device();
    aps.nwk_mut().mac_mut().set_busy_channel(1);
    let unsent = unicast(&mut aps, true).expect("APS repeats it");
    let unsent = aps.ack_handle(CHILD_SHORT.0, unsent).expect("tracked");
    let others: heapless::Vec<_, { crate::APS_ACK_TABLE_SIZE }> = (1..crate::APS_ACK_TABLE_SIZE)
        .map(|number| {
            aps.register_ack_pending(number as u8, 0x5555, &[0xAA])
                .expect("a free ACK slot");
            aps.ack_handle(0x5555, number as u8).expect("tracked")
        })
        .collect();

    aps.nwk_mut().mac_mut().set_busy_channel(1);
    assert_eq!(unicast(&mut aps, true), Err(ApsStatus::RouteError));
    for handle in others.iter().chain([&unsent]) {
        assert_eq!(aps.ack_status(*handle), Some(crate::ApsAckStatus::Pending));
    }

    // One that was sent takes the longest-waiting place, but not this one.
    let sent = unicast(&mut aps, true).expect("sent");
    assert!(aps.ack_handle(CHILD_SHORT.0, sent).is_some());
    assert_eq!(aps.ack_status(unsent), Some(crate::ApsAckStatus::Pending));
    assert_eq!(aps.ack_status(others[0]), None);
}

/// Without an APS ACK request nobody would repeat it, and a next hop that did
/// not answer is no busy channel: the error comes at once, as ever.
#[test]
#[cfg(feature = "router")]
fn a_send_that_nobody_repeats_fails_at_once() {
    let mut aps = node_next_to_a_device();
    aps.nwk_mut().mac_mut().set_busy_channel(1);
    assert_eq!(unicast(&mut aps, false), Err(ApsStatus::RouteError));
    aps.nwk_mut().mac_mut().set_tx_failures(2);
    assert_eq!(unicast(&mut aps, true), Err(ApsStatus::RouteError));
    assert!(!aps.has_pending_ack());

    // No place left in the table: it cannot be repeated either.
    aps.set_pin_next_ack(true);
    for number in 0..crate::APS_ACK_TABLE_SIZE {
        aps.register_ack_pending(number as u8, 0x5555, &[0xAA])
            .expect("a free ACK slot");
    }
    aps.set_pin_next_ack(false);
    aps.nwk_mut().mac_mut().set_tx_failures(0);
    aps.nwk_mut().mac_mut().set_busy_channel(1);
    assert_eq!(unicast(&mut aps, true), Err(ApsStatus::RouteError));
}

/// A router with the sleepy child `SLEEPY` as a restart leaves it: its frames
/// are held for `MAX_HOLD_SECS`, however often it polls.
#[cfg(feature = "adaptive-indirect")]
fn parent_of_a_sleepy_child() -> ApsLayer<MockMac> {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(
        aps.nwk_mut()
            .restore_child([0x60; 8], SLEEPY, false, true, false, 8)
    );
    aps
}

#[cfg(feature = "adaptive-indirect")]
const SLEEPY: ShortAddress = ShortAddress(0x3D7A);

/// An acknowledged unicast to `SLEEPY`; its APS counter.
#[cfg(feature = "adaptive-indirect")]
fn send_to_sleepy(aps: &mut ApsLayer<MockMac>) -> u8 {
    let mut request = secured_request(
        ApsAddressMode::Short,
        ApsAddress::Short(SLEEPY),
        &SECURED_PAYLOAD,
    );
    request.tx_options.security_enabled = false;
    block_on(aps.apsde_data_request(&request))
        .expect("queued for the child")
        .aps_counter
}

/// A poll of `SLEEPY` (or its MAC taking the next frame), handled as by the
/// runtime. Whether it got a frame.
#[cfg(feature = "adaptive-indirect")]
fn sleepy_polls(aps: &mut ApsLayer<MockMac>, poll: impl Into<zigbee_nwk::ChildPoll>) -> bool {
    let outcome = block_on(aps.nwk_mut().service_child_data_request(poll));
    aps.note_child_poll_serviced();
    matches!(outcome, Ok(zigbee_nwk::ChildPollOutcome::Delivered { .. }))
}

/// `secs` seconds of the runtime: the NWK queue ages, due frames are queued
/// again. There is never a second copy of a frame. The repeats queued.
#[cfg(feature = "adaptive-indirect")]
fn seconds_pass(aps: &mut ApsLayer<MockMac>, secs: u32) -> usize {
    let mut repeats = 0;
    for _ in 0..secs {
        advance_aps_clock(aps, 1_000_000);
        aps.nwk_mut().tick_router_maintenance(1);
        repeats += repeat_due(aps).len();
        assert!(aps.nwk().indirect_queue().pending_count(SLEEPY) <= 1);
    }
    repeats
}

/// The runtime's APS maintenance: queue what is due again. The APS counters.
#[cfg(feature = "adaptive-indirect")]
fn repeat_due(aps: &mut ApsLayer<MockMac>) -> heapless::Vec<u8, 8> {
    let mut counters = heapless::Vec::new();
    for retry in aps.age_ack_table() {
        let (header, _) = ApsHeader::parse(&retry.frame).unwrap();
        counters.push(header.aps_counter).unwrap();
        block_on(
            aps.nwk_mut()
                .nlde_data_request(retry.dst_addr, 5, &retry.frame, true, true),
        )
        .unwrap();
    }
    counters
}

#[cfg(feature = "adaptive-indirect")]
const POLL: MacAddress = MacAddress::Short(TEST_PAN, SLEEPY);

/// The hold is for a child that has not polled yet. Once it took the frame,
/// its APS ACK is due within `apscAckWaitDuration`; the repeat is held again
/// until it is taken, too. The transaction keeps its three repeats.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn the_ack_wait_starts_when_the_sleepy_child_takes_the_frame() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    for copy in 0..4 {
        advance_aps_clock(&mut aps, 20_000_000);
        assert!(repeat_due(&mut aps).is_empty(), "copy {copy} is still held");
        assert!(sleepy_polls(&mut aps, POLL));
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
        assert!(repeat_due(&mut aps).is_empty(), "copy {copy} waits");
        assert_eq!(aps.consecutive_ack_failures(), 0);
        advance_aps_clock(&mut aps, 1);
        let due = repeat_due(&mut aps);
        if copy < 3 {
            assert_eq!(due.as_slice(), &[counter]);
        } else {
            assert!(due.is_empty());
        }
    }
    assert_eq!(aps.consecutive_ack_failures(), 1);
    assert!(!sleepy_polls(&mut aps, POLL), "nothing is left to take");
}

/// A child that goes on polling while its APS ACK is on the way gets no copy
/// for that: at most the normal repeats, `apscAckWaitDuration` apart.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_child_that_polls_on_gets_only_the_normal_repeats() {
    let mut aps = parent_of_a_sleepy_child();
    send_to_sleepy(&mut aps);
    let mut taken = heapless::Vec::<u32, 8>::new();
    for poll in 0..80 {
        if sleepy_polls(&mut aps, POLL) {
            taken.push(poll * 250).unwrap();
        }
        advance_aps_clock(&mut aps, 250_000);
        repeat_due(&mut aps);
    }
    assert_eq!(taken.as_slice(), &[0, 1_500, 3_000, 4_500], "milliseconds");
}

/// Two frames for one child: only the wait of the one it took starts anew.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_frame_still_queued_keeps_its_wait_when_another_is_taken() {
    let mut aps = parent_of_a_sleepy_child();
    let first = send_to_sleepy(&mut aps);
    let second = send_to_sleepy(&mut aps);
    assert!(sleepy_polls(&mut aps, POLL));

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[first]);
    assert_eq!(aps.nwk().indirect_queue().pending_count(SLEEPY), 2);

    // The second frame, then the repeat of the first.
    assert!(sleepy_polls(&mut aps, POLL));
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[second]);
}

/// A MAC that keeps the frames for its children itself (STM32WB) takes one
/// before the child polls: the hold goes on.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_handoff_does_not_start_the_ack_wait() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    let handoff = zigbee_nwk::ChildPoll::handoff(POLL);
    assert!(sleepy_polls(&mut aps, handoff));
    let hold_us = u32::from(zigbee_nwk::poll_estimate::MAX_HOLD_SECS) * 1_000_000;
    advance_aps_clock(&mut aps, 10_000_000);
    assert!(!sleepy_polls(&mut aps, POLL), "its MAC has the frame");
    let rest_us = hold_us - 10_000_000 + crate::APS_ACK_WAIT_DURATION_US;
    advance_aps_clock(&mut aps, rest_us - 1);
    assert!(repeat_due(&mut aps).is_empty());
    advance_aps_clock(&mut aps, 1);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[counter]);
}

/// A frame that a child did not fetch in the longest hold is sent again only
/// if the child may still come: one that polls every two minutes, but not one
/// that was not heard since a restart, or not for longer than it ever took.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn only_a_child_that_still_polls_gets_a_frame_it_did_not_fetch_again() {
    let hold_us = u32::from(zigbee_nwk::poll_estimate::MAX_HOLD_SECS) * 1_000_000;
    let window_us = hold_us + crate::APS_ACK_WAIT_DURATION_US;

    let mut aps = parent_of_a_sleepy_child();
    send_to_sleepy(&mut aps);
    advance_aps_clock(&mut aps, window_us);
    assert!(repeat_due(&mut aps).is_empty(), "never heard");
    assert_eq!(aps.consecutive_ack_failures(), 1, "the outcome is known");
    assert!(!sleepy_polls(&mut aps, POLL), "nothing is left to take");

    advance_aps_clock(&mut aps, 120_000_000);
    assert!(!sleepy_polls(&mut aps, POLL));
    let counter = send_to_sleepy(&mut aps);
    advance_aps_clock(&mut aps, window_us);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[counter]);
    advance_aps_clock(&mut aps, 120_000_000 - window_us);
    assert!(sleepy_polls(&mut aps, POLL), "at its next poll");
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[counter], "a lost ACK");

    // Its battery is empty.
    advance_aps_clock(&mut aps, window_us);
    repeat_due(&mut aps);
    advance_aps_clock(&mut aps, window_us);
    assert!(repeat_due(&mut aps).is_empty(), "silent for over 151 s");
}

/// A child that took the frame and is then no child any more (it moved): the
/// frame did not go with the queue, so it waits for its ACK. The repeat then
/// waits as for any sleepy device.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_frame_taken_before_the_child_left_waits_for_its_ack() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    assert!(sleepy_polls(&mut aps, POLL));
    assert!(aps.nwk_mut().remove_child_by_short(SLEEPY).is_some());

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
    assert!(aps.age_ack_table().is_empty());
    advance_aps_clock(&mut aps, 1);
    let due = aps.age_ack_table();
    assert_eq!(due.len(), 1);
    assert_eq!(
        ApsHeader::parse(&due[0].frame).unwrap().0.aps_counter,
        counter
    );
    let wait = crate::APS_ACK_WAIT_DURATION_US + crate::REMOTE_INDIRECT_HOLD_US;
    advance_aps_clock(&mut aps, wait - 1);
    assert!(aps.age_ack_table().is_empty());
    advance_aps_clock(&mut aps, 1);
    assert_eq!(aps.age_ack_table().len(), 1);
}

/// The parent learns at the delivery that the child polls seldom: the repeats
/// are held longer from then on, and wait as long. None is queued beside
/// another, and the transaction ends only after the last one was taken.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_repeat_waits_as_long_as_it_is_held_when_the_hold_grew() {
    let mut aps = parent_of_a_sleepy_child();
    sleepy_polls(&mut aps, POLL);
    seconds_pass(&mut aps, 7);
    sleepy_polls(&mut aps, POLL);
    assert_eq!(aps.nwk().sleepy_child_hold_secs(SLEEPY), Some(9));

    seconds_pass(&mut aps, 25);
    send_to_sleepy(&mut aps);
    assert_eq!(seconds_pass(&mut aps, 8), 0);
    assert!(sleepy_polls(&mut aps, POLL));
    assert_eq!(aps.nwk().sleepy_child_hold_secs(SLEEPY), Some(42));

    // From here it polls every 33 s and never acknowledges.
    for repeat in 1..=3 {
        assert_eq!(seconds_pass(&mut aps, 33), 1, "repeat {repeat}");
        assert_eq!(aps.consecutive_ack_failures(), 0);
        assert!(sleepy_polls(&mut aps, POLL), "repeat {repeat} is taken");
    }
    assert_eq!(seconds_pass(&mut aps, 1), 0);
    assert_eq!(aps.consecutive_ack_failures(), 0);
    seconds_pass(&mut aps, 1);
    assert_eq!(aps.consecutive_ack_failures(), 1);
}

/// The other way round: the repeats of a child that polls often again do not
/// wait for the long hold of the first transmission.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_repeat_waits_only_as_long_as_it_is_held_when_the_hold_shrank() {
    let mut aps = parent_of_a_sleepy_child();
    sleepy_polls(&mut aps, POLL);
    seconds_pass(&mut aps, 33);
    for _ in 0..299 {
        sleepy_polls(&mut aps, POLL);
        seconds_pass(&mut aps, 2);
    }
    send_to_sleepy(&mut aps);
    assert_eq!(aps.nwk().sleepy_child_hold_secs(SLEEPY), Some(42));
    seconds_pass(&mut aps, 2);
    // Ten minutes without a long pause.
    assert!(sleepy_polls(&mut aps, POLL));
    assert_eq!(aps.nwk().sleepy_child_hold_secs(SLEEPY), Some(8));

    // It polls no more: 1.5 s, then three times 8 s in the queue and 1.5 s.
    assert_eq!(seconds_pass(&mut aps, 29), 3);
    assert_eq!(aps.consecutive_ack_failures(), 0);
    seconds_pass(&mut aps, 4);
    assert_eq!(aps.consecutive_ack_failures(), 1);
}

/// A child that left and came back while its frame was repeated: the repeat is
/// held for it again, and waits as long.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_repeat_for_a_child_that_came_back_waits_as_long_as_it_is_held() {
    let mut aps = parent_of_a_sleepy_child();
    send_to_sleepy(&mut aps);
    assert!(aps.nwk_mut().remove_child_by_short(SLEEPY).is_some());
    // Sent the way the child has now.
    assert_eq!(aps.age_ack_table().len(), 1);
    assert!(
        aps.nwk_mut()
            .restore_child([0x60; 8], SLEEPY, false, true, false, 8)
    );
    assert_eq!(seconds_pass(&mut aps, 10), 1, "after the remote wait");
    assert_eq!(seconds_pass(&mut aps, 60), 0, "it waits for a poll");
    assert_eq!(aps.nwk().indirect_queue().pending_count(SLEEPY), 1);
}

/// The APS ACK comes when the repeat is already queued: the child gets nothing
/// at its next poll, and is not told that something waits.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_late_ack_takes_the_queued_repeat_back() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    assert!(sleepy_polls(&mut aps, POLL));
    assert_eq!(seconds_pass(&mut aps, 2), 1);
    assert!(aps.nwk().mac().frame_pending(POLL));

    assert!(aps.confirm_ack(SLEEPY.0, counter));
    assert!(!aps.nwk().mac().frame_pending(POLL));
    assert!(!sleepy_polls(&mut aps, POLL));

    // Only its own copy: another frame stays, and stays announced.
    let first = send_to_sleepy(&mut aps);
    send_to_sleepy(&mut aps);
    assert!(aps.confirm_ack(SLEEPY.0, first));
    assert!(aps.nwk().mac().frame_pending(POLL));
    assert_eq!(aps.nwk().indirect_queue().pending_count(SLEEPY), 1);
}

/// An APS counter names a transaction: it is not given out again while a frame
/// with it waits for its ACK or for the child's poll, however many frames go
/// out meanwhile.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn the_counter_of_an_open_transaction_is_not_given_out_again() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    let given_out =
        |aps: &mut ApsLayer<MockMac>| (0..256).any(|_| aps.next_aps_counter() == counter);
    assert!(!given_out(&mut aps), "queued");
    assert!(sleepy_polls(&mut aps, POLL));
    assert!(!given_out(&mut aps), "taken");
    assert!(aps.confirm_ack(SLEEPY.0, counter));
    assert!(given_out(&mut aps), "over");
}

/// The frame was taken, but the radio's Frame Pending could not be cleared:
/// the wait for its ACK starts all the same.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_taken_frame_counts_when_frame_pending_cannot_be_cleared() {
    let mut aps = parent_of_a_sleepy_child();
    let counter = send_to_sleepy(&mut aps);
    aps.nwk_mut().mac_mut().set_frame_pending_clear_failures(1);
    assert!(!sleepy_polls(&mut aps, POLL), "an error is returned");
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert_eq!(repeat_due(&mut aps).as_slice(), &[counter]);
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

/// The address of a child is in conflict and it gets another one; the old one
/// goes to a new device. What was sent to the first is not for the second.
#[test]
#[cfg(feature = "router")]
fn a_frame_is_not_sent_again_to_the_next_owner_of_the_address() {
    const FORMER: [u8; 8] = [0x60; 8];
    const NEXT: [u8; 8] = [0x61; 8];
    const ADDRESS: ShortAddress = ShortAddress(0x3D7A);
    for (listens, taken) in [(true, true), (true, false), (false, true), (false, false)] {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let nwk = aps.nwk_mut();
        assert!(nwk.restore_child(FORMER, ADDRESS, listens, true, false, 8));
        let handle = aps
            .register_ack_pending(0x42, ADDRESS.0, &[0xAA])
            .and_then(|_| aps.ack_handle(ADDRESS.0, 0x42));
        let handle = handle.expect("a free ACK slot");
        let nwk = aps.nwk_mut();
        assert!(nwk.reassign_child_address(ADDRESS, ShortAddress(0x5B00), FORMER));
        if taken {
            assert!(nwk.restore_child(NEXT, ADDRESS, true, true, false, 8));
        }
        for _ in 0..40 {
            assert!(aps.age_ack_table().is_empty(), "{listens} {taken}");
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        }
        assert_eq!(aps.ack_status(handle), None, "not acknowledged");
        assert_eq!(aps.consecutive_ack_failures(), 0, "no fault of a route");
    }
}

/// The same for a device somewhere in the network. One that announces itself
/// again at its address, or that nothing was heard of, gets its retries.
#[test]
#[cfg(feature = "router")]
fn only_a_device_that_kept_its_address_gets_the_retries() {
    const DEVICE: [u8; 8] = [0x60; 8];
    const ADDRESS: ShortAddress = ShortAddress(0x3D7A);
    /// The addresses heard of afterwards, and whose they are.
    type Heard<'a> = &'a [(u16, [u8; 8])];
    let cases: [(Heard, usize); 5] = [
        (&[], 1),
        (&[(ADDRESS.0, DEVICE)], 1),
        (&[(0x5B00, [0x61; 8])], 1),
        (&[(0x5B00, DEVICE)], 0),
        (&[(ADDRESS.0, [0x61; 8])], 0),
    ];
    for (heard, retries) in cases {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.nwk_mut().update_address_map(ADDRESS, DEVICE);
        aps.register_ack_pending(0x42, ADDRESS.0, &[0xAA])
            .expect("a free ACK slot");
        for (address, ieee) in heard {
            let nwk = aps.nwk_mut();
            nwk.update_address_map(ShortAddress(*address), *ieee);
        }
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert_eq!(aps.age_ack_table().len(), retries, "{heard:x?}");
    }

    // Whose address it was is not known: the retry goes out as ever.
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.register_ack_pending(0x42, ADDRESS.0, &[0xAA])
        .expect("a free ACK slot");
    aps.nwk_mut().update_address_map(ADDRESS, DEVICE);
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert_eq!(aps.age_ack_table().len(), 1);
}

/// A group or broadcast frame asks nobody for an ACK, whatever its request
/// says: every receiver would answer, and without an answer the whole network
/// would get it three more times (R22 §2.2.5.1.1.5).
#[test]
fn a_group_or_broadcast_frame_asks_for_no_ack() {
    for (mode, address) in [
        (ApsAddressMode::Group, ApsAddress::Group(0x4321)),
        (
            ApsAddressMode::Short,
            ApsAddress::Short(ShortAddress::BROADCAST_RX_ON_WHEN_IDLE),
        ),
    ] {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let mut request = secured_request(mode, address, &SECURED_PAYLOAD);
        request.tx_options.security_enabled = false;
        request.tx_options.ack_request = true;
        block_on(aps.apsde_data_request(&request)).expect("sent");
        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (header, _) = ApsHeader::parse(&nwk_payload(&history[0])).unwrap();
        assert!(!header.frame_control.ack_request);
        assert!(!aps.has_pending_ack());
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(aps.age_ack_table().is_empty(), "sent once");
    }
}

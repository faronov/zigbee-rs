//! Rejoin, indirect delivery, child authentication, End Device Timeout
//! requests and the child table.

use super::*;

#[test]
#[cfg(feature = "router")]
fn unsecured_rejoin_is_the_only_local_unsecured_command_exception() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    }
    .to_byte();
    let request = rejoin_request_on_air(OUR_ADDR, 1, false, ORIGIN_IEEE, ORIGIN_IEEE, capability);
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);

    assert!(block_on(parent.process_incoming_nwk_frame_from(&request, 42, Some(ORIGIN))).is_none());
    assert_eq!(
        parent.take_command_outcome(),
        Some(NwkCommandOutcome::ChildRejoinRequest {
            src: ORIGIN,
            ieee: ORIGIN_IEEE,
            capability_info: capability,
            secured: false,
        })
    );

    let wrong_radius =
        rejoin_request_on_air(OUR_ADDR, 2, false, ORIGIN_IEEE, ORIGIN_IEEE, capability);
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&wrong_radius, 42, Some(ORIGIN))).is_none()
    );
    assert_eq!(parent.take_command_outcome(), None);

    let mut unsecured_leave = [0u8; 128];
    let mut leave_header = frame(NwkFrameType::Command, ORIGIN, OUR_ADDR);
    leave_header.radius = 1;
    leave_header.src_ieee = Some(ORIGIN_IEEE);
    leave_header.frame_control.src_ieee_present = true;
    let leave_len = encode(
        &leave_header,
        &[NwkCommandId::Leave as u8, 0],
        &mut unsecured_leave,
    );
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(
            &unsecured_leave[..leave_len],
            42,
            Some(ORIGIN),
        ))
        .is_none()
    );
    assert_eq!(parent.take_command_outcome(), None);
}

#[test]
#[cfg(feature = "router")]
fn secured_rejoin_requires_the_header_and_security_source_ieees_to_match() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    }
    .to_byte();
    let request = rejoin_request_on_air(OUR_ADDR, 1, true, ORIGIN_IEEE, RELAY_IEEE, capability);
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, DEST_IEEE);

    assert!(block_on(parent.process_incoming_nwk_frame_from(&request, 42, Some(ORIGIN))).is_none());
    assert_eq!(parent.rx_security_stats().decrypt_successes, 1);
    assert_eq!(parent.take_command_outcome(), None);
}

#[test]
#[cfg(feature = "router")]
fn a_rejoin_request_is_never_relayed() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    }
    .to_byte();
    let request = rejoin_request_on_air(FAR, 5, true, ORIGIN_IEEE, ORIGIN_IEEE, capability);
    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    assert!(block_on(relay.process_incoming_nwk_frame_from(&request, 42, Some(ORIGIN))).is_none());
    assert!(relay.mac.tx_history().is_empty());
    assert_eq!(relay.take_command_outcome(), None);
}

#[test]
#[cfg(feature = "router")]
fn indirect_rejoin_response_reports_its_delivery_kind() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    let assigned = ShortAddress(0x1235);

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );

    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::RejoinResponse,
        }
    );
}

#[test]
#[cfg(feature = "router")]
fn pending_indirect_kind_check_distinguishes_queued_from_expired_rejoin_response() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);

    assert!(!parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, ORIGIN, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );
    assert!(parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
    assert!(!parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::Data));

    parent.tick_router_maintenance(7);
    assert!(parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
    parent.tick_router_maintenance(1);
    assert!(!parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, ORIGIN, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );
    assert!(parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
    assert_eq!(parent.indirect_queue().pending_count(ORIGIN), 1);
}

#[test]
#[cfg(feature = "router")]
fn cancelling_rejoin_response_preserves_unrelated_indirect_data() {
    let mut parent = parent_with_sleepy_child();
    let mut data = [0u8; MAX_NWK_FRAME];
    let data_len = encode(
        &frame(NwkFrameType::Data, OUR_ADDR, ORIGIN),
        &[0xAA, 0xBB],
        &mut data,
    );

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, ORIGIN, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );
    parent
        .enqueue_indirect_for_child(ORIGIN, &data[..data_len])
        .unwrap();
    let pending_updates = parent.mac.indirect_pending_history().len();

    assert_eq!(parent.cancel_indirect_rejoin_response(ORIGIN), Ok(true));
    assert_eq!(parent.indirect_queue().pending_count(ORIGIN), 1);
    assert!(!parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
    assert!(parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::Data));
    assert_eq!(
        parent.mac.indirect_pending_history().len(),
        pending_updates,
        "unrelated queued data keeps Frame Pending armed"
    );

    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );
    assert_eq!(
        parent.mac.tx_history()[0].payload.as_slice(),
        &data[..data_len]
    );
}

#[test]
#[cfg(feature = "router")]
fn cancelling_only_indirect_rejoin_response_disarms_frame_pending() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, ORIGIN, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );
    let pending_updates = parent.mac.indirect_pending_history().len();

    assert_eq!(parent.cancel_indirect_rejoin_response(ORIGIN), Ok(true));
    assert!(!parent.indirect_queue().has_pending(ORIGIN));
    assert_eq!(
        parent.mac.indirect_pending_history().len(),
        pending_updates + 1
    );
    assert_eq!(
        parent.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, ORIGIN), false))
    );

    assert_eq!(parent.cancel_indirect_rejoin_response(ORIGIN), Ok(false));
    assert_eq!(
        parent.mac.indirect_pending_history().len(),
        pending_updates + 1,
        "a no-op cancellation must not touch MAC state"
    );
}

#[test]
#[cfg(feature = "router")]
fn failed_frame_pending_disarm_does_not_restore_cancelled_rejoin_response() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, ORIGIN, 0, false, false,)),
        Ok(RejoinResponseDelivery::Indirect)
    );
    parent.mac.set_frame_pending_clear_failures(1);
    assert_eq!(
        parent.cancel_indirect_rejoin_response(ORIGIN),
        Err(zigbee_mac::MacError::Other)
    );
    assert!(!parent.has_pending_indirect_kind(ORIGIN, crate::IndirectFrameKind::RejoinResponse));
}

#[test]
#[cfg(feature = "router")]
fn conflicting_sleepy_rejoin_response_is_sent_directly() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    parent.update_neighbor_address(ORIGIN, [0xEE; 8]);
    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability.to_byte(), false)
        .expect("the child is admitted");
    assert_ne!(assigned, ORIGIN, "the old address was already occupied");

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, false, false,)),
        Ok(RejoinResponseDelivery::Direct)
    );
    assert!(!parent.indirect_queue().has_pending(ORIGIN));
    let record = &parent.mac.tx_history()[0];
    assert!(!record.indirect);
    assert_eq!(tx_short_dst(record), Some(ORIGIN));
    let bytes = record.payload.as_slice();
    let (header, consumed) = NwkHeader::parse(bytes).expect("the response parses");
    assert_eq!(header.dst_addr, ORIGIN);
    assert_eq!(header.dst_ieee, Some(ORIGIN_IEEE));
    // R22 §3.4.7.2: the parent's own IEEE address is in the header.
    assert!(header.frame_control.src_ieee_present);
    assert_eq!(header.src_addr, OUR_ADDR);
    assert_eq!(header.src_ieee, Some(parent.nib.ieee_address));
    assert_eq!(header.radius, 1);
    assert!(!header.frame_control.security);
    assert_eq!(
        &bytes[consumed..],
        &[
            NwkCommandId::RejoinResponse as u8,
            assigned.0 as u8,
            (assigned.0 >> 8) as u8,
            0,
        ]
    );
}

#[test]
#[cfg(feature = "router")]
fn rejected_rejoin_type_change_preserves_the_existing_child() {
    let end_device = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let router = CapabilityInfo {
        device_type_ffd: true,
        mains_powered: true,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(ORIGIN_IEEE, end_device.to_byte())
        .unwrap();
    assert!(parent.authorize_child(child));
    parent.nib.permit_joining = false;

    assert_eq!(
        parent.handle_child_rejoin(child, ORIGIN_IEEE, router.to_byte(), false),
        Err(NwkStatus::NotPermitted)
    );
    let entry = parent.neighbors.find_by_ieee(&ORIGIN_IEEE).unwrap();
    assert_eq!(entry.network_address, child);
    assert_eq!(
        entry.device_type,
        crate::neighbor::NeighborDeviceType::EndDevice
    );
    assert_eq!(entry.relationship, crate::neighbor::Relationship::Child);
}

#[test]
#[cfg(feature = "router")]
fn announced_sibling_association_reuses_one_neighbor_entry() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    assert_eq!(parent.neighbors.len(), 1);

    let child = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    assert_ne!(child, ORIGIN);
    assert_eq!(parent.neighbors.len(), 1);
    let entry = parent.neighbors.find_by_ieee(&ORIGIN_IEEE).unwrap();
    assert_eq!(
        entry.relationship,
        crate::neighbor::Relationship::UnauthenticatedChild
    );
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(child));
}

#[test]
#[cfg(feature = "router")]
fn repeated_association_requires_fresh_network_key_proof() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    assert!(parent.authorize_child(child));
    assert!(parent.indirect.enqueue(child, &[0xAA]));
    parent.routing.update_route(child, child, 1).unwrap();
    parent
        .security_mut()
        .commit_frame_counter_for_key(&ORIGIN_IEEE, 0, 100);
    assert!(
        !parent
            .security()
            .check_frame_counter_for_key(&ORIGIN_IEEE, 0, 0)
    );

    let again = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    assert_ne!(
        again, child,
        "nothing sent to the former address reaches it"
    );
    assert_eq!(
        parent.handle_child_association(ORIGIN_IEEE, capability.to_byte()),
        Ok(again),
        "a repeated request belongs to the same join"
    );
    assert!(!parent.child_is_authorized(&ORIGIN_IEEE));
    assert!(!parent.indirect.has_pending(child));
    assert!(parent.routing.get_entry(child).is_none());
    assert!(
        parent
            .security()
            .check_frame_counter_for_key(&ORIGIN_IEEE, 0, 0)
    );
}

#[test]
#[cfg(feature = "router")]
fn announced_sibling_can_perform_a_secured_rejoin() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);

    assert_eq!(
        parent.handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability.to_byte(), true),
        Ok(ORIGIN)
    );
    assert_eq!(parent.neighbors.len(), 1);
    let entry = parent.neighbors.find_by_ieee(&ORIGIN_IEEE).unwrap();
    assert_eq!(entry.relationship, crate::neighbor::Relationship::Child);
}

#[test]
#[cfg(feature = "router")]
fn unsecured_child_rejoin_clears_stale_replay_state() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    parent
        .security_mut()
        .commit_frame_counter_for_key(&ORIGIN_IEEE, 0, 100);

    assert_eq!(
        parent.handle_child_rejoin(child, ORIGIN_IEEE, capability.to_byte(), false),
        Ok(child)
    );
    assert!(
        parent
            .security()
            .check_frame_counter_for_key(&ORIGIN_IEEE, 0, 0)
    );
}

#[test]
#[cfg(feature = "router")]
fn secured_child_rejoin_preserves_authenticated_replay_state() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    parent
        .security_mut()
        .commit_frame_counter_for_key(&ORIGIN_IEEE, 0, 100);

    assert_eq!(
        parent.handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability.to_byte(), true),
        Ok(ORIGIN)
    );
    assert!(
        !parent
            .security()
            .check_frame_counter_for_key(&ORIGIN_IEEE, 0, 1)
    );
}

#[test]
#[cfg(feature = "router")]
fn rejected_sleepy_rejoin_cannot_clear_another_childs_queue() {
    const VICTIM_IEEE: [u8; 8] = [0xEE; 8];
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, VICTIM_IEEE);
    let victim = parent.neighbors.find_by_short_mut(ORIGIN).unwrap();
    victim.relationship = crate::neighbor::Relationship::Child;
    victim.rx_on_when_idle = false;
    let mut queued = [0; MAX_NWK_FRAME];
    let queued_len = encode(
        &frame(NwkFrameType::Data, OUR_ADDR, ORIGIN),
        &[0xAA, 0xBB],
        &mut queued,
    );
    assert!(parent.indirect.enqueue(ORIGIN, &queued[..queued_len]));

    assert_eq!(
        block_on(parent.send_rejoin_response(
            ORIGIN,
            ORIGIN_IEEE,
            ShortAddress(0xFFFF),
            0x02,
            false,
            false,
        )),
        Ok(RejoinResponseDelivery::Direct)
    );
    assert_eq!(
        parent.indirect.peek(ORIGIN).unwrap().as_slice(),
        &queued[..queued_len]
    );

    let outcome = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)))
        .expect("the victim's queued frame is still deliverable");
    assert_eq!(
        outcome,
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );
    assert_eq!(
        parent.mac.tx_history()[1].payload.as_slice(),
        &queued[..queued_len]
    );
}

/// `adaptive-indirect`: a child that long-polls every 30 s finds a frame
/// queued right after its poll still waiting at the next one (the
/// default 8 s lifetime would have dropped it), and an unretrieved frame
/// is still released once the learned hold has passed.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_long_polling_child_keeps_its_frame_until_the_next_poll() {
    use zigbee_mac::PlatformServices;

    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    let child = parent.neighbors.find_by_short_mut(ORIGIN).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.rx_on_when_idle = false;
    let poll = |parent: &mut NwkLayer<MockMac>| {
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap()
    };
    assert_eq!(
        parent.sleepy_child_hold_secs(ORIGIN),
        Some(crate::poll_estimate::DEFAULT_HOLD_SECS)
    );
    assert_eq!(parent.sleepy_child_hold_secs(OUR_ADDR), None);
    assert_eq!(poll(&mut parent), crate::ChildPollOutcome::NoData);
    block_on(parent.mac.delay_micros(30_000_000));
    assert_eq!(poll(&mut parent), crate::ChildPollOutcome::NoData);
    assert_eq!(parent.sleepy_child_hold_secs(ORIGIN), Some(38));

    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xAA], false, false)).unwrap();
    for _ in 0..30 {
        assert!(parent.indirect.age().is_empty());
    }
    assert_eq!(
        poll(&mut parent),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );

    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xBB], false, false)).unwrap();
    for _ in 0..37 {
        assert!(parent.indirect.age().is_empty());
    }
    assert_eq!(parent.indirect.age().as_slice(), &[ORIGIN]);
    assert!(!parent.indirect.has_pending(ORIGIN));
}

/// `adaptive-indirect` after a parent reboot: nothing is known of a
/// restored sleepy child's polling, so its frames are held up to its End
/// Device Timeout (capped at 64 s) until it is heard to long-poll again.
/// A frame queued right after the restore (an NCP host's Leave, say)
/// waits for the child's 30 s poll instead of expiring after 8 s.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn a_restored_sleepy_child_keeps_its_frame_until_its_next_long_poll() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 14));
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, true, true, true, 8));
    assert_eq!(
        parent.sleepy_child_hold_secs(ORIGIN),
        Some(crate::poll_estimate::MAX_HOLD_SECS)
    );
    assert_eq!(parent.sleepy_child_hold_secs(RESTORED_CHILD), None, "rx-on");
    // A short End Device Timeout bounds the seed (enum 0 = 10 s).
    assert!(parent.restore_child([0x5A; 8], ShortAddress(0x0501), false, true, false, 0));
    assert_eq!(
        parent.sleepy_child_hold_secs(ShortAddress(0x0501)),
        Some(10)
    );

    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xAA], false, false)).unwrap();
    for _ in 0..30 {
        assert!(parent.indirect.age().is_empty());
    }
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );
}

/// A frame queued after the parent's auto-ACK told the polling child "no
/// data" (Frame Pending = 0) is not sent in reply to that poll — the
/// child has turned its receiver off, its radio would acknowledge the
/// frame and its stack drop it (an ESP32-C6 lost its first Confirm-Key
/// and every End Device Timeout Response this way). It goes out at the
/// next poll, whose ACK carries Frame Pending.
#[test]
#[cfg(feature = "router")]
fn a_poll_acked_without_frame_pending_leaves_the_frame_for_the_next_poll() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    let child = parent.neighbors.find_by_short_mut(ORIGIN).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.rx_on_when_idle = false;
    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xAA], false, false)).unwrap();

    let stale_poll = crate::ChildPoll {
        source: MacAddress::Short(PAN, ORIGIN),
        destination: None,
        acked_without_frame_pending: true,
        ack_frame_pending: Some(false),
        handoff: false,
    };
    assert_eq!(
        block_on(parent.service_child_data_request(stale_poll)).unwrap(),
        crate::ChildPollOutcome::NoData
    );
    assert!(parent.mac.tx_history().is_empty());
    assert!(parent.indirect.has_pending(ORIGIN));
    assert_ne!(
        parent.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, ORIGIN), false)),
        "Frame Pending stays armed for the next poll"
    );

    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );
    assert_eq!(tx_frame(&parent.mac.tx_history()[0]).1, 0xAA);
}

#[test]
#[cfg(feature = "router")]
fn indirect_delivery_advertises_each_additional_queued_frame() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    let child = parent.neighbors.find_by_short_mut(ORIGIN).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.rx_on_when_idle = false;
    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xAA], false, false)).unwrap();
    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xBB], false, false)).unwrap();

    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: true,
            kind: crate::IndirectFrameKind::Data,
        }
    );
    assert_eq!(tx_frame(&parent.mac.tx_history()[0]).1, 0xAA);
    assert!(parent.mac.tx_history()[0].frame_pending);

    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind: crate::IndirectFrameKind::Data,
        }
    );
    assert_eq!(tx_frame(&parent.mac.tx_history()[1]).1, 0xBB);
    assert!(!parent.mac.tx_history()[1].frame_pending);
}

#[test]
#[cfg(feature = "router")]
fn secured_rejoin_response_matches_the_requests_security_state() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability.to_byte(), true)
        .unwrap();

    assert_eq!(
        block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, true, true,)),
        Ok(RejoinResponseDelivery::Direct)
    );
    let recorded = recorded_frame(&parent, 0);
    let (header, _, payload) = decrypt_recorded(&recorded);
    assert!(header.frame_control.security);
    assert_eq!(header.dst_addr, ORIGIN);
    assert_eq!(header.dst_ieee, Some(ORIGIN_IEEE));
    assert!(header.frame_control.src_ieee_present);
    assert_eq!(header.src_ieee, Some(RELAY_IEEE));
    assert_eq!(header.radius, 1);
    assert_eq!(
        payload.as_slice(),
        &[
            NwkCommandId::RejoinResponse as u8,
            assigned.0 as u8,
            (assigned.0 >> 8) as u8,
            0,
        ]
    );
}

#[test]
#[cfg(feature = "router")]
fn matching_nwk_security_proof_authorizes_a_provisional_child() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    assert!(!parent.child_is_authorized(&ORIGIN_IEEE));

    let mut unsecured = [0u8; 128];
    let unsecured_len = encode(
        &frame(NwkFrameType::Data, child, OUR_ADDR),
        &[0x55],
        &mut unsecured,
    );
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(
            &unsecured[..unsecured_len],
            42,
            Some(child),
        ))
        .is_none()
    );
    assert!(!parent.child_is_authorized(&ORIGIN_IEEE));

    let mut sender = secured_node(DeviceType::EndDevice, child, ORIGIN_IEEE);
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: true,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: false,
            end_device_initiator: true,
        },
        dst_addr: OUR_ADDR,
        src_addr: child,
        radius: 1,
        seq_number: 1,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut frame = [0u8; 128];
    let len = sender
        .build_nwk_frame(&header, &[0xAA], &mut frame)
        .unwrap();

    assert!(matches!(
        block_on(parent.process_incoming_nwk_frame_from(&frame[..len], 42, Some(child),)),
        Some(NwkIndication::Owned(_))
    ));
    assert!(parent.child_is_authorized(&ORIGIN_IEEE));
}

#[test]
#[cfg(feature = "router")]
fn unauthenticated_child_timeout_clears_routes_and_pending_data() {
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    };
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(ORIGIN_IEEE, capability.to_byte())
        .unwrap();
    parent.routing.update_route(child, child, 1).unwrap();
    parent.enqueue_indirect_for_child(child, &[0xAA]).unwrap();

    parent.tick_router_maintenance(10);

    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), None);
    assert!(!parent.indirect_queue().has_pending(child));
    assert!(parent.routing.get_entry(child).is_none());
    assert_eq!(
        parent.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), false))
    );
}

#[test]
#[cfg(feature = "router")]
fn an_unauthenticated_child_announced_elsewhere_is_dropped_at_once() {
    // STM32WB55 field case: the joiner missed our late imm-ACKs, joined
    // through another parent and announced itself there, while its MAC
    // had still acknowledged our Association Response. The provisional
    // child under our address must not linger for the timeout.
    for rx_on_when_idle in [true, false] {
        let capability = CapabilityInfo {
            device_type_ffd: rx_on_when_idle,
            mains_powered: rx_on_when_idle,
            rx_on_when_idle,
            security_capable: true,
            allocate_address: true,
        };
        let mut parent = node(DeviceType::Router, OUR_ADDR);
        parent.nib.permit_joining = true;
        let stale = parent
            .handle_child_association(ORIGIN_IEEE, capability.to_byte())
            .unwrap();
        parent.routing.update_route(stale, stale, 1).unwrap();
        parent.routing.update_route(FAR, stale, 2).unwrap();
        if !rx_on_when_idle {
            parent.enqueue_indirect_for_child(stale, &[0xAA]).unwrap();
        }
        let elsewhere = ShortAddress(if stale.0 == 0x4321 { 0x4322 } else { 0x4321 });

        parent.note_announced_address(elsewhere, ORIGIN_IEEE);

        assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), None);
        assert!(parent.neighbors.find_by_short(stale).is_none());
        assert!(!parent.indirect_queue().has_pending(stale));
        assert!(parent.routing.get_entry(stale).is_none());
        assert_eq!(parent.routing.next_hop(FAR), None);
        assert_eq!(parent.find_short_by_ieee(&ORIGIN_IEEE), Some(elsewhere));
        assert_eq!(
            parent.mac.indirect_pending_history().last(),
            Some(&(MacAddress::Short(PAN, stale), false))
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn stochastic_child_addresses_are_always_allocated_unicast_values() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    for seed in 0..=u16::MAX {
        let ieee = [seed as u8, (seed >> 8) as u8, 1, 2, 3, 4, 5, 6];
        let address = parent.assign_child_address(&ieee);
        assert!(
            (0x0001..=0xFFF7).contains(&address.0),
            "assigned reserved address 0x{:04X}",
            address.0
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn tagged_key_forwarding_waits_for_activation_commit_and_retries_with_fresh_counters() {
    let mut parent = parent_with_sleepy_child();
    block_on(parent.send_network_key_update_to_child(ORIGIN, &[0xCA, 0xFE], KEY_SEQ + 1)).unwrap();
    let kind = crate::IndirectFrameKind::NetworkKeyUpdate(KEY_SEQ + 1);
    assert!(parent.has_pending_indirect_kind(ORIGIN, kind));
    assert!(parent.mac.tx_history().is_empty());
    assert!(parent.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let incoming = frame_with_network_key(
        &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
        &[0x01],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    parent.set_lifecycle_persistence_enabled(true);
    assert!(block_on(parent.process_incoming_nwk_frame(&incoming, 42)).is_some());
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
        Err(zigbee_mac::MacError::SecurityError)
    );
    assert!(parent.has_pending_indirect_kind(ORIGIN, kind));
    assert!(parent.mac.tx_history().is_empty());
    block_on(parent.complete_lifecycle_persistence());
    parent.mac.set_tx_failures(1);
    assert!(block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).is_err());
    assert!(parent.has_pending_indirect_kind(ORIGIN, kind));
    let next_counter = parent.nib.outgoing_frame_counter;
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
        Ok(crate::ChildPollOutcome::Delivered {
            child: ORIGIN,
            more_pending: false,
            kind
        })
    );
    let transmitted = recorded_frame(&parent, parent.mac.tx_history().len() - 1);
    let (header, aux, payload) = decrypt_recorded_with_key(&transmitted, &[0x42; 16]);
    assert_eq!(header.src_addr, OUR_ADDR);
    assert_eq!(header.dst_addr, ORIGIN);
    assert_eq!(aux.source_address, RELAY_IEEE);
    assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
    assert_eq!(aux.frame_counter, next_counter);
    assert_eq!(payload.as_slice(), &[0xCA, 0xFE]);
    assert!(!parent.has_pending_indirect_kind(ORIGIN, kind));
}

#[test]
#[cfg(feature = "router")]
fn tagged_key_forwarding_rejects_provisional_children_without_consuming_counters() {
    let mut parent = parent_with_sleepy_child();
    parent
        .neighbors
        .find_by_short_mut(ORIGIN)
        .unwrap()
        .relationship = crate::neighbor::Relationship::UnauthenticatedChild;
    let counter = parent.nib.outgoing_frame_counter;
    assert_eq!(
        block_on(parent.send_network_key_update_to_child(ORIGIN, &[0xCA], KEY_SEQ + 1)).err(),
        Some(NwkStatus::UnknownDevice)
    );
    assert_eq!(parent.nib.outgoing_frame_counter, counter);
    assert!(!parent.indirect_queue().has_pending(ORIGIN));
    assert!(parent.mac.tx_history().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn indirect_counter_exhaustion_never_sends_queued_ciphertext() {
    let mut parent = parent_with_sleepy_child();
    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xCA], true, false)).unwrap();
    let next = parent.nib.outgoing_frame_counter;
    assert!(parent.nib.set_frame_counter_reservation(next, next));
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
        Err(zigbee_mac::MacError::SecurityError)
    );
    assert!(parent.indirect_queue().has_pending(ORIGIN));
    assert!(parent.mac.tx_history().is_empty());
    assert!(parent.nib.set_frame_counter_reservation(next, next + 1));
    block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap();
    assert_eq!(
        decrypt_recorded(&recorded_frame(&parent, 0))
            .1
            .frame_counter,
        next
    );
}

#[test]
#[cfg(feature = "router")]
fn indirect_dequeue_resecures_previous_key_with_current_reserved_counter() {
    for (previous, current) in [(KEY_SEQ, KEY_SEQ + 1), (255, 0)] {
        let mut parent = parent_with_sleepy_child();
        parent.security.set_network_key(NETWORK_KEY, previous);
        parent.nib.active_key_seq_number = previous;
        block_on(parent.nlde_data_request(ORIGIN, 5, &[0xCA, 0xFE], true, false)).unwrap();
        let queued = parent.indirect.peek(ORIGIN).unwrap();
        let (_, header_len) = NwkHeader::parse(queued.as_slice()).unwrap();
        let (_, old_aux, _) = decrypt_recorded(queued.as_slice());
        assert_eq!(old_aux.key_seq_number, previous);
        assert!(parent.mac.tx_history().is_empty());

        // A failed attempt before rotation must not pin the next poll
        // to old ciphertext or reuse that attempt's reserved counter.
        parent
            .security
            .commit_frame_counter_for_key(&RELAY_IEEE, previous, u32::MAX - 1);
        parent.mac.set_tx_failures(1);
        assert_eq!(
            block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
            Err(zigbee_mac::MacError::NoAck)
        );
        assert_eq!(parent.nib.outgoing_frame_counter, old_aux.frame_counter + 2);
        assert_eq!(
            parent.indirect.peek(ORIGIN).unwrap().as_slice(),
            queued.as_slice()
        );
        assert!(parent.mac.tx_history().is_empty());

        assert!(parent.security.stage_network_key([0x42; 16], current));
        assert!(parent.switch_active_network_key(current));
        assert!(
            parent
                .nib
                .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 2)
        );
        assert_eq!(
            block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
            Ok(crate::ChildPollOutcome::Delivered {
                child: ORIGIN,
                more_pending: false,
                kind: crate::IndirectFrameKind::Data,
            })
        );

        let transmitted = recorded_frame(&parent, 0);
        let (_, aux, payload) = decrypt_recorded_with_key(&transmitted, &[0x42; 16]);
        assert_eq!(&transmitted[..header_len], &queued.as_slice()[..header_len]);
        assert_eq!(aux.source_address, RELAY_IEEE);
        assert_eq!(aux.key_seq_number, current);
        assert_eq!(aux.frame_counter, RESERVED_FLOOR);
        assert_eq!(payload.as_slice(), &[0xCA, 0xFE]);
        assert_eq!(parent.nib.outgoing_frame_counter, RESERVED_FLOOR + 1);
        assert!(!parent.indirect.has_pending(ORIGIN));
        assert_eq!(
            parent.security.secondary_key().unwrap().seq_number,
            previous
        );
        assert_eq!(parent.rx_security_stats().secured_frames, 0);
        assert!(
            parent
                .security
                .check_frame_counter_for_key(&RELAY_IEEE, current, 0)
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn indirect_activation_abort_keeps_queue_and_replay_uncommitted_until_retry() {
    let mut parent = parent_with_sleepy_child();
    block_on(parent.nlde_data_request(ORIGIN, 1, &[0xCA], true, false)).unwrap();
    let queued = parent.indirect.peek(ORIGIN).unwrap();
    let outgoing = parent.nib.outgoing_frame_counter;
    assert!(parent.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    let incoming = frame_with_network_key(
        &frame(NwkFrameType::Data, ORIGIN, OUR_ADDR),
        &[0x01],
        [0x42; 16],
        KEY_SEQ + 1,
        10,
    );
    parent.set_lifecycle_persistence_enabled(true);
    assert!(block_on(parent.process_incoming_nwk_frame(&incoming, 42)).is_some());
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
        Err(zigbee_mac::MacError::SecurityError)
    );
    parent.abort_lifecycle_persistence();
    block_on(parent.complete_lifecycle_persistence());
    // Neither an empty completion, a duplicate Switch-Key, nor toggling
    // the NIB policy flag may expose previously encrypted queued traffic.
    assert!(parent.switch_active_network_key(KEY_SEQ + 1));
    parent.nib.security_enabled = false;
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
        Err(zigbee_mac::MacError::SecurityError)
    );
    assert_eq!(
        parent.indirect.peek(ORIGIN).unwrap().as_slice(),
        queued.as_slice()
    );
    assert!(parent.mac.tx_history().is_empty());
    assert_eq!(parent.nib.outgoing_frame_counter, outgoing);
    assert!(
        parent
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );

    parent.nib.security_enabled = true;
    parent.set_lifecycle_persistence_enabled(true);
    assert!(block_on(parent.process_incoming_nwk_frame(&incoming, 42)).is_some());
    block_on(parent.complete_lifecycle_persistence());
    assert!(
        !parent
            .security
            .check_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ + 1, 10)
    );
    block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap();
    let (_, aux, payload) = decrypt_recorded_with_key(&recorded_frame(&parent, 0), &[0x42; 16]);
    assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
    assert_eq!(aux.frame_counter, outgoing);
    assert_eq!(payload.as_slice(), &[0xCA]);
}

#[test]
#[cfg(feature = "router")]
fn indirect_refresh_failures_never_send_or_consume_queued_transaction() {
    for fault in 0..5 {
        let mut parent = parent_with_sleepy_child();
        block_on(parent.nlde_data_request(ORIGIN, 1, &[0xCA], true, false)).unwrap();
        let mut queued: heapless::Vec<u8, MAX_NWK_FRAME> =
            heapless::Vec::from_slice(parent.indirect.peek(ORIGIN).unwrap().as_slice()).unwrap();
        let outgoing = parent.nib.outgoing_frame_counter;
        assert!(parent.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
        assert!(parent.switch_active_network_key(KEY_SEQ + 1));
        match fault {
            0 => *queued.last_mut().unwrap() ^= 0x80, // Corrupt MIC.
            1 => {
                // Next update evicts the retained old decrypting key.
                assert!(parent.security.stage_network_key([0x63; 16], KEY_SEQ + 2));
            }
            2 => {
                parent.security.clear_network_keys();
                parent.nib.security_enabled = false;
            }
            3 => parent.nib.active_key_seq_number = KEY_SEQ, // Inconsistent key/NIB.
            _ => queued.truncate(7),                         // Malformed NWK header.
        }
        parent.indirect.complete_one(ORIGIN).unwrap();
        parent.enqueue_indirect_for_child(ORIGIN, &queued).unwrap();
        assert_eq!(
            block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))),
            Err(zigbee_mac::MacError::SecurityError),
            "fault {fault}"
        );
        assert_eq!(
            parent.indirect.peek(ORIGIN).unwrap().as_slice(),
            queued.as_slice()
        );
        assert_eq!(parent.nib.outgoing_frame_counter, outgoing);
        assert!(parent.mac.tx_history().is_empty());
        assert_eq!(parent.rx_security_stats().secured_frames, 0);
        assert_eq!(
            parent.mac.indirect_pending_history().last(),
            Some(&(MacAddress::Short(PAN, ORIGIN), true))
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn indirect_refresh_preserves_extended_header_source_route_and_payload() {
    let mut parent = parent_with_sleepy_child();
    let mut header = frame(NwkFrameType::Data, FAR, ORIGIN);
    header.frame_control.security = true;
    header.frame_control.src_ieee_present = true;
    header.frame_control.dst_ieee_present = true;
    header.frame_control.source_route = true;
    header.src_ieee = Some(DEST_IEEE);
    header.dst_ieee = Some(ORIGIN_IEEE);
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 16,
        relay_index: 0,
        relay_list: heapless::Vec::from_slice(&[OUR_ADDR; 16]).unwrap(),
    });
    let mut queued = [0; MAX_NWK_FRAME];
    let len = parent
        .build_nwk_frame(&header, &[0xCA; 32], &mut queued)
        .unwrap();
    let (_, header_len) = NwkHeader::parse(&queued[..len]).unwrap();
    parent
        .enqueue_indirect_for_child(ORIGIN, &queued[..len])
        .unwrap();
    assert!(parent.security.stage_network_key([0x42; 16], KEY_SEQ + 1));
    assert!(parent.switch_active_network_key(KEY_SEQ + 1));
    // An already-secured transaction stays secured even if the policy
    // flag changes after it was enqueued.
    parent.nib.security_enabled = false;
    block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap();
    let transmitted = recorded_frame(&parent, 0);
    assert_eq!(&transmitted[..header_len], &queued[..header_len]);
    let (_, aux, payload) = decrypt_recorded_with_key(&transmitted, &[0x42; 16]);
    assert_eq!(aux.key_seq_number, KEY_SEQ + 1);
    assert_eq!(aux.source_address, RELAY_IEEE);
    assert_eq!(payload.as_slice(), &[0xCA; 32]);
}

#[test]
#[cfg(feature = "router")]
fn ed_timeout_request_from_an_authenticated_child_is_accepted_and_answered_indirectly() {
    let mut parent = parent_with_sleepy_child();
    let request = ed_timeout_request_on_air(OUR_ADDR, true, ORIGIN_IEEE, ORIGIN_IEEE, 14, 0);

    assert!(block_on(parent.process_incoming_nwk_frame_from(&request, 42, Some(ORIGIN))).is_none());
    assert_eq!(
        parent.take_command_outcome(),
        Some(NwkCommandOutcome::EndDeviceTimeoutRequest {
            src: ORIGIN,
            ieee: ORIGIN_IEEE,
            requested_timeout: 14,
        })
    );

    block_on(parent.respond_to_end_device_timeout_request(ORIGIN, ORIGIN_IEEE, 14))
        .expect("the response is queued");

    // The accepted timeout is recorded and the deadline re-armed to it.
    let entry = parent.neighbor_table().find_by_short(ORIGIN).unwrap();
    assert_eq!(entry.end_device_timeout, 14);
    assert_eq!(
        entry.keepalive_remaining_secs,
        crate::frames::ed_timeout_enum_to_seconds(14).unwrap()
    );

    // A sleepy child receives the response indirectly on its next poll,
    // through the parent queue with Frame Pending armed.
    assert!(parent.indirect_queue().has_pending(ORIGIN));
    assert_eq!(
        parent.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, ORIGIN), true))
    );
    parent.mac.clear_tx_history();
    let outcome = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)))
        .expect("the poll delivers the response");
    assert!(matches!(outcome, crate::ChildPollOutcome::Delivered { .. }));

    let record = &parent.mac.tx_history()[0];
    assert!(record.indirect, "a sleepy child response is indirect");
    let (header, _) = NwkHeader::parse(record.payload.as_slice()).expect("the response parses");
    assert_eq!(header.dst_addr, ORIGIN);
    assert_eq!(header.dst_ieee, Some(ORIGIN_IEEE));
    // R22 §3.4.12.2: the issuing parent's IEEE address is mandatory.
    assert!(header.frame_control.src_ieee_present);
    assert_eq!(header.src_ieee, Some(parent.nib.ieee_address));
    assert_eq!(
        decrypted_command_body(record.payload.as_slice()).as_slice(),
        &[
            NwkCommandId::EdTimeoutResponse as u8,
            crate::frames::ED_TIMEOUT_STATUS_SUCCESS,
            crate::frames::PARENT_INFO_MASK,
        ]
    );
}

#[test]
#[cfg(feature = "router")]
fn ed_timeout_request_rejects_reserved_byte_and_undefined_enum() {
    // A fresh parent per frame keeps each request at frame counter zero
    // without tripping the replay filter.
    let mut reserved = parent_with_sleepy_child();
    assert_ed_request_refused(
        &mut reserved,
        &ed_timeout_request_on_air(OUR_ADDR, true, ORIGIN_IEEE, ORIGIN_IEEE, 8, 0x01),
    );

    let mut undefined = parent_with_sleepy_child();
    assert_ed_request_refused(
        &mut undefined,
        &ed_timeout_request_on_air(OUR_ADDR, true, ORIGIN_IEEE, ORIGIN_IEEE, 15, 0x00),
    );
}

#[test]
#[cfg(feature = "router")]
fn ed_timeout_request_rejects_a_spoofed_source_identity() {
    // The auxiliary-header (authenticated) IEEE is the child's, but the
    // NWK header claims a different one.
    let mut parent = parent_with_sleepy_child();
    assert_ed_request_refused(
        &mut parent,
        &ed_timeout_request_on_air(OUR_ADDR, true, DEST_IEEE, ORIGIN_IEEE, 8, 0x00),
    );
}

#[test]
#[cfg(feature = "router")]
fn ed_timeout_request_from_an_unknown_device_is_ignored() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert_ed_request_refused(
        &mut parent,
        &ed_timeout_request_on_air(OUR_ADDR, true, ORIGIN_IEEE, ORIGIN_IEEE, 8, 0x00),
    );
}

#[test]
#[cfg(feature = "router")]
fn ed_timeout_request_from_a_non_child_network_member_is_ignored() {
    // ORIGIN is a known, authenticated network member — but a sibling, not
    // a child of this parent. It must not be able to rewrite child state.
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    parent.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    assert_ed_request_refused(
        &mut parent,
        &ed_timeout_request_on_air(OUR_ADDR, true, ORIGIN_IEEE, ORIGIN_IEEE, 8, 0x00),
    );
}

#[test]
#[cfg(feature = "router")]
fn an_unsupported_enum_is_refused_and_an_rx_on_child_is_answered_directly() {
    // rx-on end-device child at ORIGIN.
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    parent.nib.permit_joining = true;
    let capability = CapabilityInfo {
        device_type_ffd: false,
        mains_powered: true,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    };
    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability.to_byte(), true)
        .expect("the child is admitted");
    assert_eq!(assigned, ORIGIN);

    // A value outside 0..=14 exercises the deterministic INCORRECT_VALUE
    // fallback to the default enumeration.
    block_on(parent.respond_to_end_device_timeout_request(ORIGIN, ORIGIN_IEEE, 15))
        .expect("the refusal is transmitted");

    let entry = parent.neighbor_table().find_by_short(ORIGIN).unwrap();
    assert_eq!(
        entry.end_device_timeout,
        crate::frames::ED_TIMEOUT_ENUM_DEFAULT
    );

    // rx-on child → a direct response, nothing queued indirectly.
    assert!(!parent.indirect_queue().has_pending(ORIGIN));
    let record = &parent.mac.tx_history()[0];
    assert!(!record.indirect, "an rx-on child response is direct");
    assert_eq!(
        decrypted_command_body(record.payload.as_slice()).as_slice(),
        &[
            NwkCommandId::EdTimeoutResponse as u8,
            crate::frames::ED_TIMEOUT_STATUS_INCORRECT_VALUE,
            crate::frames::PARENT_INFO_MASK,
        ]
    );
}

#[test]
#[cfg(feature = "router")]
fn respond_to_ed_timeout_request_rejects_an_evicted_child() {
    // If the child is gone by the async response step, no frame is sent.
    let mut parent = parent_with_sleepy_child();
    parent.remove_neighbor(ORIGIN);
    assert_eq!(
        block_on(parent.respond_to_end_device_timeout_request(ORIGIN, ORIGIN_IEEE, 8)),
        Err(NwkStatus::UnknownDevice)
    );
    assert!(parent.mac.tx_history().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn a_mac_poll_refreshes_an_end_device_child_deadline() {
    let mut parent = parent_with_sleepy_child();
    let window = crate::frames::ed_timeout_enum_to_seconds(crate::frames::ED_TIMEOUT_ENUM_DEFAULT)
        .unwrap() as u16;
    // Age almost to the deadline without evicting.
    assert!(parent.age_end_device_children(window - 2).is_empty());
    // A MAC Data Poll is an advertised keepalive and re-arms the deadline.
    let _ = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)));
    assert_eq!(
        parent
            .neighbor_table()
            .find_by_short(ORIGIN)
            .unwrap()
            .keepalive_remaining_secs,
        crate::frames::ed_timeout_enum_to_seconds(crate::frames::ED_TIMEOUT_ENUM_DEFAULT).unwrap(),
        "a MAC Data Poll re-arms the deadline"
    );
    // Without the poll this much aging would have evicted the child; it
    // survives because the poll refreshed it.
    assert!(parent.age_end_device_children(window - 1).is_empty());
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_some());
}

#[test]
#[cfg(feature = "router")]
fn end_device_children_age_out_and_are_cleaned_up() {
    let mut parent = parent_with_sleepy_child();
    // Queue an indirect frame so eviction has coupled state to clean.
    parent.enqueue_indirect_for_child(ORIGIN, &[0xAB]).unwrap();
    assert!(parent.indirect_queue().has_pending(ORIGIN));

    // Age just short of the default deadline: still present.
    let window = crate::frames::ed_timeout_enum_to_seconds(crate::frames::ED_TIMEOUT_ENUM_DEFAULT)
        .unwrap() as u16;
    // (The default enumeration's window fits in u16.)
    let evicted = parent.age_end_device_children(window - 1);
    assert!(evicted.is_empty());
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_some());

    // One more second past the deadline evicts it and cleans coupled state.
    let evicted = parent.age_end_device_children(1);
    assert_eq!(evicted.as_slice(), &[ORIGIN]);
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_none());
    assert!(!parent.indirect_queue().has_pending(ORIGIN));
    assert_eq!(
        parent.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, ORIGIN), false)),
    );
}

#[test]
#[cfg(feature = "router")]
fn an_end_device_resume_never_ages_children() {
    // Aging is a parent-only concern; an end device returns nothing.
    let mut end_device = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert!(end_device.age_end_device_children(u16::MAX).is_empty());
}

/// A parent vouches for a child outside the stack (backup, durable
/// table) only while its End Device Timeout has not provably elapsed,
/// even before an aging pass charged the elapsed time; the aging pass
/// stays the only removal path.
#[test]
#[cfg(feature = "router")]
fn a_child_past_its_deadline_is_not_live_before_the_aging_pass() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    parent.mac.set_time_micros(5_000_000);
    // Restored with enumeration 0 (10 s), not heard yet.
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 0));
    assert_eq!(live_children(&parent).as_slice(), &[ORIGIN]);

    // 9 s later, no aging pass: within its window.
    parent.mac.set_time_micros(14_000_000);
    assert_eq!(live_children(&parent).as_slice(), &[ORIGIN]);
    // A MAC Data Poll re-arms it; the time before it is not counted
    // against the new window.
    let _ = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)));
    parent.mac.set_time_micros(23_000_000);
    assert_eq!(live_children(&parent).as_slice(), &[ORIGIN]);

    // Its window elapses without an aging pass: no longer vouched for,
    // but still in the table until the pass evicts it.
    parent.mac.set_time_micros(24_500_000);
    assert!(live_children(&parent).is_empty());
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_some());
    assert_eq!(parent.age_end_device_children(11).as_slice(), &[ORIGIN]);
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_none());
}

/// An aging pass charges every countdown up to now: the estimate starts
/// again from zero, so nothing is charged twice.
#[test]
#[cfg(feature = "router")]
fn an_aging_pass_resets_the_uncharged_time() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 1));
    // 100 s pass and are charged by the pass: 20 s of the 2 min left.
    parent.mac.set_time_micros(100_000_000);
    assert!(parent.age_end_device_children(100).is_empty());
    parent.mac.set_time_micros(119_000_000);
    assert_eq!(live_children(&parent).as_slice(), &[ORIGIN]);
    parent.mac.set_time_micros(120_000_000);
    assert!(live_children(&parent).is_empty());
}

/// Only authenticated children are vouched for; a router child until it
/// is stale and silent (the condition router-child aging evicts it on).
#[test]
#[cfg(feature = "router")]
fn provisional_and_stale_router_children_are_not_live() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, true, true, true, 8));
    assert_eq!(live_children(&parent).as_slice(), &[ORIGIN, RESTORED_CHILD]);

    parent
        .neighbors
        .find_by_short_mut(ORIGIN)
        .unwrap()
        .relationship = crate::neighbor::Relationship::UnauthenticatedChild;
    assert_eq!(live_children(&parent).as_slice(), &[RESTORED_CHILD]);

    let router = parent.neighbors.find_by_short_mut(RESTORED_CHILD).unwrap();
    router.awaiting_link_status = false;
    router.link_status_age = crate::neighbor::ROUTER_AGE_LIMIT + 1;
    router.age = crate::ROUTER_CHILD_SILENCE_SECS - 1;
    assert_eq!(
        live_children(&parent).as_slice(),
        &[RESTORED_CHILD],
        "stale but not silent long enough"
    );
    parent
        .neighbors
        .find_by_short_mut(RESTORED_CHILD)
        .unwrap()
        .age = crate::ROUTER_CHILD_SILENCE_SECS;
    assert!(live_children(&parent).is_empty());
}

#[test]
#[cfg(feature = "router")]
fn restore_child_reinstalls_authenticated_children_unconfirmed() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    // An end-device child and a router child.
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, true, true, true, 8));

    let end_device = parent.neighbor_table().find_by_short(ORIGIN).unwrap();
    assert_eq!(
        end_device.relationship,
        crate::neighbor::Relationship::Child
    );
    assert!(
        !end_device.keepalive_confirmed,
        "a restored child has not been heard from yet"
    );
    assert_eq!(
        end_device.keepalive_remaining_secs,
        crate::frames::ed_timeout_enum_to_seconds(8).unwrap(),
        "an end-device child's deadline is re-armed to a full window"
    );
    let router_child = parent
        .neighbor_table()
        .find_by_short(RESTORED_CHILD)
        .unwrap();
    assert_eq!(
        router_child.keepalive_remaining_secs, 0,
        "a router child does not use the End Device Timeout deadline"
    );

    // R22 §2.4.3.1.12 announces only Device Type == ZigBee End Device
    // (0x02); the restored router child is deliberately excluded.
    let ieees: heapless::Vec<IeeeAddress, 8> = parent.authenticated_child_ieees();
    assert_eq!(ieees.as_slice(), &[ORIGIN_IEEE]);
    assert!(
        !ieees.contains(&RESTORED_CHILD_IEEE),
        "a router child is never named in a Parent Announce"
    );

    // An end device never restores children or announces them.
    let mut end = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert!(!end.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    assert!(end.authenticated_child_ieees::<8>().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn parent_annce_keeps_confirmed_children_and_yields_unconfirmed_ones() {
    let mut parent = parent_with_sleepy_child(); // ORIGIN is confirmed (live rejoin)
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, false, true, false, 14));

    let outcome = parent.apply_parent_annce(&[ORIGIN_IEEE, RESTORED_CHILD_IEEE]);
    assert_eq!(
        outcome.kept.as_slice(),
        &[ORIGIN_IEEE],
        "a child we actively parent is defended and reported"
    );
    assert_eq!(
        outcome.dropped.as_slice(),
        &[RESTORED_CHILD],
        "an unconfirmed restored child yields to the announcer"
    );
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_some());
    assert!(
        parent
            .neighbor_table()
            .find_by_short(RESTORED_CHILD)
            .is_none()
    );

    // An unrelated IEEE that we do not parent is neither kept nor dropped.
    let outcome = parent.apply_parent_annce(&[[0x99; 8]]);
    assert!(outcome.kept.is_empty() && outcome.dropped.is_empty());
}

#[test]
#[cfg(feature = "router")]
fn a_parent_annce_never_touches_a_router_child() {
    // R22 §2.4.4.2.22 processes only Device Type == ZigBee End Device
    // (0x02). A router child that is announced by someone else must be
    // neither defended nor evicted.
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, true, true, true, 8));

    let outcome = parent.apply_parent_annce(&[RESTORED_CHILD_IEEE]);
    assert!(
        outcome.kept.is_empty() && outcome.dropped.is_empty(),
        "a router child is outside Parent Announce reconciliation"
    );
    assert!(
        parent
            .neighbor_table()
            .find_by_short(RESTORED_CHILD)
            .is_some(),
        "an unconfirmed router child survives a Parent Announce"
    );

    // The same rule applies to the response path.
    assert!(
        parent
            .remove_children_by_ieee(&[RESTORED_CHILD_IEEE])
            .is_empty()
    );
    assert!(
        parent
            .neighbor_table()
            .find_by_short(RESTORED_CHILD)
            .is_some()
    );
}

#[test]
#[cfg(feature = "router")]
fn parent_annce_construction_marks_every_end_device_child_and_chunks_them() {
    let mut parent = parent_with_sleepy_child();
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, false, true, false, 8));
    // A router child is never part of the announcement.
    assert!(parent.restore_child([0x5A; 8], ShortAddress(0x0501), true, true, true, 8));

    assert!(!parent.has_parent_annce_pending());
    assert_eq!(
        parent.mark_parent_annce_pending(),
        2,
        "both end-device children are marked; the router child is not"
    );
    assert!(parent.has_parent_annce_pending());

    // One child per chunk: two chunks, then nothing left.
    let first = parent.take_parent_annce_chunk::<1>();
    assert_eq!(first.len(), 1);
    assert!(parent.has_parent_annce_pending());
    let second = parent.take_parent_annce_chunk::<1>();
    assert_eq!(second.len(), 1);
    assert!(!parent.has_parent_annce_pending());
    assert!(parent.take_parent_annce_chunk::<4>().is_empty());

    let announced = [first[0], second[0]];
    assert!(announced.contains(&ORIGIN_IEEE));
    assert!(announced.contains(&RESTORED_CHILD_IEEE));
    assert!(!announced.contains(&[0x5A; 8]));
}

#[test]
#[cfg(feature = "router")]
fn a_keepalive_removes_a_child_from_a_not_yet_sent_parent_annce_message() {
    // R22 §2.4.3.1.12: "If the device must send multiple Parent_annce
    // messages but receives a keepalive from an end device before it has
    // sent the Parent_Annce message, it shall not include that device in
    // the message."
    let mut parent = parent_with_sleepy_child();
    assert!(parent.restore_child(RESTORED_CHILD_IEEE, RESTORED_CHILD, false, true, false, 8));
    assert_eq!(parent.mark_parent_annce_pending(), 2);

    // First message carries one child; the other is still outstanding.
    let first = parent.take_parent_annce_chunk::<1>();
    assert_eq!(first.len(), 1);
    let remaining = if first[0] == ORIGIN_IEEE {
        (RESTORED_CHILD, RESTORED_CHILD_IEEE)
    } else {
        (ORIGIN, ORIGIN_IEEE)
    };

    // A poll from the outstanding child arrives before the next message.
    let _ = block_on(parent.service_child_data_request(MacAddress::Short(PAN, remaining.0)));

    assert!(
        !parent.has_parent_annce_pending(),
        "a keepalive clears the outstanding announcement for that child"
    );
    let second = parent.take_parent_annce_chunk::<4>();
    assert!(
        !second.contains(&remaining.1),
        "the child that kept alive is excluded from the additional message"
    );
    assert!(second.is_empty());
}

/// A MAC that holds indirect frames itself asks for the next one without
/// having heard the child: the frame goes out as for a poll, but the child is
/// not kept alive by what is sent to it. A real poll does what it always did.
#[test]
#[cfg(feature = "router")]
fn only_a_poll_keeps_a_child_alive_not_a_handoff() {
    let source = MacAddress::Short(PAN, ORIGIN);
    for (poll, heard) in [
        (crate::ChildPoll::from(source), true),
        (crate::ChildPoll::handoff(source), false),
    ] {
        let mut parent = parent_with_sleepy_child();
        let full = parent
            .neighbor_table()
            .find_by_short(ORIGIN)
            .unwrap()
            .keepalive_remaining_secs;
        maintain(&mut parent, 60);
        assert_eq!(parent.mark_parent_annce_pending(), 1);
        #[cfg(feature = "host-passthrough")]
        while parent.take_host_poll().is_some() {}
        block_on(parent.nlde_data_request(ORIGIN, 1, &[1, 2], false, false)).unwrap();
        parent.mac.clear_tx_history();

        assert!(matches!(
            block_on(parent.service_child_data_request(poll)).unwrap(),
            crate::ChildPollOutcome::Delivered { child: ORIGIN, .. }
        ));

        assert_eq!(parent.mac.tx_history().len(), 1);
        assert!(parent.mac.tx_history()[0].indirect);
        let child = parent.neighbor_table().find_by_short(ORIGIN).unwrap();
        assert_eq!(child.keepalive_remaining_secs == full, heard);
        assert_eq!(!parent.has_parent_annce_pending(), heard);
        #[cfg(feature = "host-passthrough")]
        assert_eq!(parent.take_host_poll().is_some(), heard);
    }
}

#[test]
#[cfg(feature = "router")]
fn an_orphan_is_realigned_only_when_it_is_an_authenticated_child() {
    let parent = parent_with_sleepy_child();
    assert_eq!(parent.orphan_child_short(&ORIGIN_IEEE), Some(ORIGIN));

    // A device we have never parented is not our child.
    assert_eq!(parent.orphan_child_short(&[0x99; 8]), None);

    // A provisionally admitted child has not proven network-key
    // possession, so it must associate rather than be realigned.
    let mut provisional = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    provisional
        .handle_child_association(RESTORED_CHILD_IEEE, 0x80)
        .ok();
    provisional.nib_mut().permit_joining = true;
    let assigned = provisional
        .handle_child_association(RESTORED_CHILD_IEEE, 0x80)
        .expect("provisional admission");
    assert!(provisional.child_is_unauthenticated(assigned));
    assert_eq!(provisional.orphan_child_short(&RESTORED_CHILD_IEEE), None);
    assert!(provisional.authorize_child(assigned));
    assert_eq!(
        provisional.orphan_child_short(&RESTORED_CHILD_IEEE),
        Some(assigned),
        "an authorized child is realigned to the address we already hold"
    );

    // An end device has no children and never answers an orphan.
    let end = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert_eq!(end.orphan_child_short(&ORIGIN_IEEE), None);

    // A router that is not joined cannot realign anyone onto its network.
    let mut unjoined = parent_with_sleepy_child();
    unjoined.set_joined(false);
    assert_eq!(unjoined.orphan_child_short(&ORIGIN_IEEE), None);
}

#[test]
#[cfg(feature = "router")]
fn the_child_table_fingerprint_tracks_every_persisted_field() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let empty = parent.child_table_fingerprint();
    assert_eq!(empty, 0, "no children hashes to the empty-table value");

    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    let one = parent.child_table_fingerprint();
    assert_ne!(one, empty, "an admission changes the fingerprint");
    assert_eq!(
        parent.child_table_fingerprint(),
        one,
        "an unchanged table keeps its fingerprint"
    );

    // A negotiated End Device Timeout is persisted, so it must move the
    // fingerprint.
    block_on(parent.respond_to_end_device_timeout_request(ORIGIN, ORIGIN_IEEE, 14)).unwrap();
    let renegotiated = parent.child_table_fingerprint();
    assert_ne!(renegotiated, one);

    // A keepalive is *not* persisted, so it must not move it.
    let _ = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)));
    assert_eq!(parent.child_table_fingerprint(), renegotiated);

    // Eviction returns to the empty-table fingerprint.
    assert_eq!(parent.remove_children_by_ieee(&[ORIGIN_IEEE]).len(), 1);
    assert_eq!(parent.child_table_fingerprint(), empty);

    // A non-routing device has no child table to persist.
    let end = secured_node(DeviceType::EndDevice, OUR_ADDR, RELAY_IEEE);
    assert_eq!(end.child_table_fingerprint(), 0);
}

#[test]
#[cfg(feature = "router")]
fn parent_annce_confirms_a_child_after_a_keepalive() {
    // A restored (unconfirmed) child that then polls becomes confirmed and
    // is thereafter defended rather than yielded.
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    let _ = block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN)));

    let outcome = parent.apply_parent_annce(&[ORIGIN_IEEE]);
    assert_eq!(outcome.kept.as_slice(), &[ORIGIN_IEEE]);
    assert!(outcome.dropped.is_empty());
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_some());
}

#[test]
#[cfg(feature = "router")]
fn parent_annce_rsp_relinquishes_moved_children() {
    let mut parent = parent_with_sleepy_child();
    let dropped = parent.remove_children_by_ieee(&[ORIGIN_IEEE]);
    assert_eq!(dropped.as_slice(), &[ORIGIN]);
    assert!(parent.neighbor_table().find_by_short(ORIGIN).is_none());
    // An IEEE we do not parent is ignored.
    assert!(parent.remove_children_by_ieee(&[[0x99; 8]]).is_empty());
}

// ── Network co-processor departures (`host-passthrough`) ────────

/// A child's Leave indication is recorded with its IEEE and rejoin bit,
/// an aged-out child with its timeout cause; the queue is bounded and
/// counts what it drops.
#[test]
#[cfg(all(feature = "router", feature = "host-passthrough"))]
fn departures_are_recorded_for_the_host() {
    use crate::host_events::{HOST_DEPARTURE_QUEUE_LEN, NwkDeparture, NwkDepartureCause};

    let mut parent = parent_with_sleepy_child();
    assert_eq!(parent.take_host_departure(), None);
    let rejoin_leave = frame_with_network_key(
        &frame(NwkFrameType::Command, ORIGIN, OUR_ADDR),
        &[NwkCommandId::Leave as u8, 1 << 5],
        NETWORK_KEY,
        KEY_SEQ,
        10,
    );
    let _ = block_on(parent.process_incoming_nwk_frame(&rejoin_leave, 42));
    assert!(matches!(
        parent.take_command_outcome(),
        Some(NwkCommandOutcome::DeviceLeft { .. })
    ));
    assert_eq!(
        parent.take_host_departure(),
        Some(NwkDeparture {
            short_address: ORIGIN,
            ieee_address: Some(ORIGIN_IEEE),
            child: true,
            cause: NwkDepartureCause::Leave { rejoin: true },
        })
    );
    assert_eq!(parent.take_host_departure(), None);

    let mut parent = parent_with_sleepy_child();
    parent.update_address_map(ORIGIN, ORIGIN_IEEE);
    let window = crate::frames::ed_timeout_enum_to_seconds(crate::frames::ED_TIMEOUT_ENUM_DEFAULT)
        .unwrap() as u16;
    assert!(parent.age_end_device_children(window - 1).is_empty());
    assert_eq!(parent.take_host_departure(), None);
    assert_eq!(parent.age_end_device_children(1).as_slice(), &[ORIGIN]);
    assert_eq!(
        parent.take_host_departure(),
        Some(NwkDeparture {
            short_address: ORIGIN,
            ieee_address: Some(ORIGIN_IEEE),
            child: true,
            cause: NwkDepartureCause::ChildTimedOut,
        })
    );

    for _ in 0..HOST_DEPARTURE_QUEUE_LEN + 3 {
        parent.host_note_aged(&[ORIGIN]);
    }
    assert_eq!(parent.take_host_departures_dropped(), 3);
    assert_eq!(parent.take_host_departures_dropped(), 0);
    parent.clear_host_departures();
    assert_eq!(parent.take_host_departure(), None);
}

/// Every poll of a child is recorded with its ACK's Frame Pending as
/// the MAC reported it; polls from non-children are not. The queue keeps
/// the newest polls and counts the ones it dropped.
#[test]
#[cfg(all(feature = "router", feature = "host-passthrough"))]
fn child_polls_are_recorded_for_the_host() {
    use crate::host_events::{HOST_POLL_QUEUE_LEN, NwkChildPoll};

    let mut parent = parent_with_sleepy_child();
    let source = MacAddress::Short(PAN, ORIGIN);
    let poll = |acked_without_frame_pending, ack_frame_pending| crate::ChildPoll {
        source,
        destination: None,
        acked_without_frame_pending,
        ack_frame_pending,
        handoff: false,
    };
    // The exact value is passed on as is, also for a mark the MAC does
    // not vouch for (FP = 0 mark, value unknown).
    for (acked_without, exact) in [(true, Some(false)), (false, Some(true)), (true, None)] {
        let _ = block_on(parent.service_child_data_request(poll(acked_without, exact)));
    }
    let recorded: heapless::Vec<_, 4> = core::iter::from_fn(|| parent.take_host_poll()).collect();
    assert_eq!(
        recorded
            .iter()
            .map(|poll| (poll.short_address, poll.ack_frame_pending))
            .collect::<heapless::Vec<_, 4>>(),
        [(ORIGIN, Some(false)), (ORIGIN, Some(true)), (ORIGIN, None)]
    );

    // Not a child of this node.
    let stranger = MacAddress::Short(PAN, ShortAddress(0x5A5A));
    let _ = block_on(parent.service_child_data_request(stranger));
    assert_eq!(parent.take_host_poll(), None);

    for index in 0..HOST_POLL_QUEUE_LEN + 2 {
        parent.host_note_poll(&source, Some(index % 2 == 0));
    }
    assert_eq!(parent.take_host_polls_dropped(), 2);
    assert_eq!(parent.take_host_polls_dropped(), 0);
    assert_eq!(
        parent.take_host_poll(),
        Some(NwkChildPoll {
            short_address: ORIGIN,
            ack_frame_pending: Some(true),
        }),
        "the two oldest were dropped"
    );
    parent.clear_host_departures();
    assert_eq!(parent.take_host_poll(), None);
}

// ── Polls of devices that are not this parent's children (R22 §3.6.10.4) ──

/// A poll from `source` whose ACK carried Frame Pending as the parent's MAC
/// had it set, as a radio that reports it does.
#[cfg(feature = "router")]
fn polled(parent: &mut NwkLayer<MockMac>, source: MacAddress) -> crate::ChildPollOutcome {
    let pending = parent.mac.frame_pending(source);
    block_on(parent.service_child_data_request(crate::ChildPoll {
        source,
        destination: Some(MacAddress::Short(PAN, parent.nib.network_address)),
        acked_without_frame_pending: !pending,
        ack_frame_pending: Some(pending),
        handoff: false,
    }))
    .unwrap()
}

/// A parent whose network has been up for longer than the quiet time.
#[cfg(feature = "router")]
fn settled_parent(device_type: DeviceType) -> NwkLayer<MockMac> {
    let mut parent = secured_node(device_type, OUR_ADDR, RELAY_IEEE);
    maintain(&mut parent, 180);
    parent
}

#[cfg(feature = "router")]
const POLLER: MacAddress = MacAddress::Short(PAN, ORIGIN);

#[cfg(feature = "router")]
const LEAVE_SENT: crate::ChildPollOutcome = crate::ChildPollOutcome::Delivered {
    child: ORIGIN,
    more_pending: false,
    kind: crate::IndirectFrameKind::Leave,
};

/// The Leave a parent sends to a device it does not know.
#[cfg(feature = "router")]
fn leave_for_a_stray(parent: &mut NwkLayer<MockMac>) -> heapless::Vec<u8, 128> {
    assert_eq!(
        polled(parent, POLLER),
        crate::ChildPollOutcome::UnknownChild
    );
    assert_eq!(polled(parent, POLLER), LEAVE_SENT);
    recorded_frame(parent, parent.mac.tx_history().len() - 1)
}

#[test]
#[cfg(feature = "router")]
fn an_unknown_poller_is_asked_to_rejoin_once_its_receiver_is_on() {
    for device_type in [DeviceType::Coordinator, DeviceType::Router] {
        let mut parent = settled_parent(device_type);
        parent.nib.permit_joining = false;

        // Its first poll was acknowledged with "no data": it sleeps already.
        assert_eq!(
            polled(&mut parent, POLLER),
            crate::ChildPollOutcome::UnknownChild
        );
        assert!(parent.mac.tx_history().is_empty());
        assert_eq!(
            parent.nib.outgoing_frame_counter, 0,
            "no counter for a frame that is not sent"
        );
        assert!(parent.mac.frame_pending(POLLER));

        // However long it sleeps, the next poll fetches the Leave.
        maintain(&mut parent, 600);
        assert_eq!(polled(&mut parent, POLLER), LEAVE_SENT);
        let (header, aux, payload) = decrypt_recorded(&recorded_frame(&parent, 0));
        assert_eq!((header.dst_addr, header.src_addr), (ORIGIN, OUR_ADDR));
        assert_eq!(header.radius, 1, "R22 §3.4.4.2");
        assert_eq!(header.src_ieee, Some(RELAY_IEEE));
        assert_eq!(header.dst_ieee, None, "R22 §3.6.10.4.1");
        assert_eq!(aux.source_address, RELAY_IEEE);
        assert_eq!(
            payload.as_slice(),
            [NwkCommandId::Leave as u8, leave_request(true).serialize()]
        );
        assert_eq!(parent.nib.outgoing_frame_counter, 1);

        // Then it is left alone for a while, whatever it does.
        for _ in 0..50 {
            assert_eq!(
                polled(&mut parent, POLLER),
                crate::ChildPollOutcome::UnknownChild
            );
        }
        assert!(!parent.mac.frame_pending(POLLER));
        assert_eq!(parent.mac.tx_history().len(), 1);
        assert_eq!(parent.nib.outgoing_frame_counter, 1);
    }
}

/// The Leave ends the device's stay with this parent only: it asks for a
/// rejoin, with the network key and the counters it has.
#[test]
#[cfg(feature = "router")]
fn an_end_device_obeys_that_leave_and_keeps_its_key_and_counters() {
    let mut parent = settled_parent(DeviceType::Coordinator);
    let leave = leave_for_a_stray(&mut parent);

    let mut device = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    device.nib.parent_address = OUR_ADDR;
    device.nib.outgoing_frame_counter = 77;
    assert!(block_on(device.process_incoming_nwk_frame(&leave, 42)).is_none());
    assert_eq!(
        device.take_command_outcome(),
        Some(NwkCommandOutcome::LeaveRequested {
            src: OUR_ADDR,
            rejoin: true,
            remove_children: false,
        })
    );
    assert_eq!(
        device.security.active_key().map(|key| key.key),
        Some(NETWORK_KEY)
    );
    assert_eq!(device.nib.network_address, ORIGIN);
    assert_eq!(device.nib.outgoing_frame_counter, 77);
}

/// A lost Leave (no MAC ACK) is repeated at the next poll.
#[test]
#[cfg(feature = "router")]
fn a_leave_the_device_did_not_acknowledge_is_sent_again() {
    let mut parent = settled_parent(DeviceType::Router);
    polled(&mut parent, POLLER);
    parent.mac.set_tx_failures(1);
    let lost = crate::ChildPoll {
        ack_frame_pending: Some(true),
        ..POLLER.into()
    };
    assert!(block_on(parent.service_child_data_request(lost)).is_err());
    assert!(parent.mac.frame_pending(POLLER));
    assert_eq!(polled(&mut parent, POLLER), LEAVE_SENT);
}

/// Children, also those still joining, other neighbors, association polls,
/// other networks and a parent that is not on a secured network: no Leave,
/// and no Frame Pending.
#[test]
#[cfg(feature = "router")]
fn only_unknown_devices_of_the_running_secured_network_are_asked_to_rejoin() {
    let quiet = |mut parent: NwkLayer<MockMac>, source: MacAddress, what: &str| {
        for _ in 0..4 {
            let outcome = polled(&mut parent, source);
            assert!(outcome != LEAVE_SENT, "{what}");
            assert!(!parent.mac.frame_pending(source), "{what}");
        }
        assert!(parent.mac.tx_history().is_empty(), "{what}");
    };
    let parent = || settled_parent(DeviceType::Coordinator);

    let mut child = parent();
    assert!(child.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 8));
    quiet(child, POLLER, "a child");

    let mut joining = parent();
    joining.nib.permit_joining = true;
    let assigned = joining
        .handle_child_association(ORIGIN_IEEE, 0x80)
        .expect("associated");
    assert!(joining.child_is_unauthenticated(assigned));
    quiet(
        joining,
        MacAddress::Short(PAN, assigned),
        "a device without the network key yet",
    );

    let mut rejoining = parent();
    rejoining.nib.permit_joining = true;
    let assigned = rejoining
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, 0x80, false)
        .expect("a Trust Center rejoin");
    quiet(
        rejoining,
        MacAddress::Short(PAN, assigned),
        "a Trust Center rejoin in progress",
    );

    let mut router = parent();
    router.routing.update_route(ORIGIN, ORIGIN, 1).unwrap();
    neighbour_with_cost(&mut router, ORIGIN, 1);
    quiet(router, POLLER, "a neighbor router");

    let mut elsewhere = parent();
    elsewhere.routing.update_route(ORIGIN, PEER, 2).unwrap();
    quiet(elsewhere, POLLER, "a device behind another router");

    let mut crowded = parent();
    for index in 0..crate::neighbor::MAX_NEIGHBORS as u16 {
        let entry = crate::neighbor::NeighborEntry::new_from_annce(
            ShortAddress(0x7000 + index),
            [index as u8 + 1; 8],
        );
        crowded.neighbors.add_or_update(entry).unwrap();
    }
    crowded.update_address_map(ORIGIN, ORIGIN_IEEE);
    quiet(
        crowded,
        POLLER,
        "perhaps a router the full table has no room for",
    );

    quiet(
        parent(),
        MacAddress::Extended(PAN, ORIGIN_IEEE),
        "an association poll",
    );
    quiet(
        parent(),
        MacAddress::Short(PanId(0x4321), ORIGIN),
        "another PAN",
    );
    quiet(
        parent(),
        MacAddress::Short(PAN, ShortAddress(0xFFFE)),
        "no address",
    );
    let mut open = node(DeviceType::Router, OUR_ADDR);
    maintain(&mut open, 180);
    quiet(open, POLLER, "no security");
    let mut down = parent();
    down.joined = false;
    quiet(down, POLLER, "a network that is not up");
}

/// A device armed for the Leave that rejoins on its own gets its Rejoin
/// Response at that poll, and is a child afterwards.
#[test]
#[cfg(feature = "router")]
fn a_device_that_rejoins_on_its_own_gets_no_leave() {
    let mut parent = settled_parent(DeviceType::Coordinator);
    polled(&mut parent, POLLER);

    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, 0x80, true)
        .expect("a secured rejoin while joining is closed");
    assert_eq!(assigned, ORIGIN, "it keeps its address");
    block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, true, false)).unwrap();
    assert!(matches!(
        polled(&mut parent, POLLER),
        crate::ChildPollOutcome::Delivered {
            kind: crate::IndirectFrameKind::RejoinResponse,
            ..
        }
    ));
    for _ in 0..4 {
        assert_eq!(polled(&mut parent, POLLER), crate::ChildPollOutcome::NoData);
    }
    assert!(!parent.mac.frame_pending(POLLER));
}

/// A rejoin ends the pause: lost once more, the device is told at once.
#[test]
#[cfg(feature = "router")]
fn a_device_lost_again_after_its_rejoin_does_not_wait_out_the_old_pause() {
    let mut parent = settled_parent(DeviceType::Coordinator);
    leave_for_a_stray(&mut parent);
    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, 0x80, true)
        .unwrap();
    block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, true, false)).unwrap();
    polled(&mut parent, POLLER);

    assert_eq!(parent.remove_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));
    leave_for_a_stray(&mut parent);
}

/// The radio's Frame Pending table is for the children: with it full, a
/// device that is no child gives up its entry.
#[test]
#[cfg(feature = "router")]
fn a_child_takes_the_frame_pending_entry_of_an_unknown_device() {
    let mut parent = settled_parent(DeviceType::Router);
    parent.mac.set_frame_pending_slots(1);
    assert!(parent.restore_child(DEST_IEEE, PEER, false, true, false, 8));
    polled(&mut parent, POLLER);
    assert!(parent.mac.frame_pending(POLLER));

    parent.enqueue_indirect_for_child(PEER, &[1, 2, 3]).unwrap();
    assert!(parent.mac.frame_pending(MacAddress::Short(PAN, PEER)));
    assert!(!parent.mac.frame_pending(POLLER));
    // And it cannot take the child's.
    polled(&mut parent, POLLER);
    assert!(parent.mac.frame_pending(MacAddress::Short(PAN, PEER)));
    assert!(!parent.mac.frame_pending(POLLER));
    // Nor can another child: its frame is refused, not left in the queue.
    assert!(parent.restore_child(ORIGIN_IEEE, FAR, false, true, false, 8));
    assert_eq!(
        parent.enqueue_indirect_for_child(FAR, &[4]),
        Err(NwkStatus::FrameNotBuffered)
    );
    assert!(!parent.indirect_queue().has_pending(FAR));
}

/// A lost child may be in the address map (its End Device Timeout Request
/// names it): that alone does not make it another device.
#[test]
#[cfg(feature = "router")]
fn a_lost_child_in_the_address_map_is_asked_to_rejoin() {
    let mut parent = settled_parent(DeviceType::Coordinator);
    parent.update_address_map(ORIGIN, ORIGIN_IEEE);
    leave_for_a_stray(&mut parent);
}

/// The Leave names no IEEE address, so a router with the short address of a
/// lost child would obey it: none is sent before the routers around are
/// known, nor while an address conflict is being resolved.
#[test]
#[cfg(feature = "router")]
fn no_leave_until_the_neighbors_are_known() {
    let silent = |parent: &mut NwkLayer<MockMac>| {
        let sent = parent.mac.tx_history().len();
        for _ in 0..3 {
            polled(parent, POLLER);
        }
        assert_eq!(parent.mac.tx_history().len(), sent);
        assert!(!parent.mac.frame_pending(POLLER));
    };
    // The network has just started; time before that does not count.
    let mut parent = secured_node(DeviceType::Coordinator, OUR_ADDR, RELAY_IEEE);
    parent.joined = false;
    maintain(&mut parent, 600);
    parent.joined = true;
    maintain(&mut parent, 179);
    silent(&mut parent);
    maintain(&mut parent, 1);
    leave_for_a_stray(&mut parent);

    // Another network, or the same one restored.
    let mut parent = settled_parent(DeviceType::Coordinator);
    parent.clear_child_table();
    silent(&mut parent);

    // Two devices claim one address.
    let mut parent = settled_parent(DeviceType::Coordinator);
    parent.update_address_map(ORIGIN, DEST_IEEE);
    parent.note_address_information(ORIGIN, ORIGIN_IEEE);
    silent(&mut parent);
    maintain(&mut parent, 180);
    leave_for_a_stray(&mut parent);
}

/// The Leave of a child that was removed on purpose, but never took it, does
/// not ask it back. A device that joined at that address since is not meant.
#[test]
#[cfg(feature = "router")]
fn a_removed_child_is_told_to_leave_for_good() {
    let rejoin = |frame: &[u8]| {
        let (_, _, payload) = decrypt_recorded(frame);
        assert_eq!(payload[0], NwkCommandId::Leave as u8);
        payload[1] & 0x20 != 0
    };
    let removed = || {
        let mut parent = settled_parent(DeviceType::Coordinator);
        parent.note_undelivered_removal(ORIGIN);
        parent
    };

    let mut parent = removed();
    assert!(!rejoin(&leave_for_a_stray(&mut parent)));
    // Still so if it did not obey.
    maintain(&mut parent, 60);
    assert!(!rejoin(&leave_for_a_stray(&mut parent)));

    // It joined again at another address, and another device got the old one.
    let mut parent = removed();
    parent.update_address_map(ORIGIN, ORIGIN_IEEE);
    parent.update_address_map(PEER, ORIGIN_IEEE);
    assert!(rejoin(&leave_for_a_stray(&mut parent)));
    // A device announced itself there.
    let mut parent = removed();
    parent.rx_authenticated = true;
    parent.note_announced_address(ORIGIN, DEST_IEEE);
    assert!(rejoin(&leave_for_a_stray(&mut parent)));
    // It came back as a child, and was lost.
    let mut parent = removed();
    let assigned = parent
        .handle_child_rejoin(ORIGIN, ORIGIN_IEEE, 0x80, true)
        .unwrap();
    block_on(parent.send_rejoin_response(ORIGIN, ORIGIN_IEEE, assigned, 0, true, false)).unwrap();
    polled(&mut parent, POLLER);
    parent.remove_child_by_ieee(&ORIGIN_IEEE);
    assert!(rejoin(&leave_for_a_stray(&mut parent)));
    // Another network.
    let mut parent = removed();
    parent.clear_child_table();
    maintain(&mut parent, 180);
    assert!(rejoin(&leave_for_a_stray(&mut parent)));
    // Eight later removals: the oldest is not remembered.
    let mut parent = removed();
    for index in 0..8 {
        parent.note_undelivered_removal(ShortAddress(0x6000 + index));
    }
    assert!(rejoin(&leave_for_a_stray(&mut parent)));
}

/// A refused rejoin leaves the device a stranger: its pause goes on, and its
/// Frame Pending entry is still known and given back.
#[test]
#[cfg(feature = "router")]
fn a_refused_rejoin_keeps_the_pause_and_the_frame_pending_entry() {
    let refuse = |parent: &mut NwkLayer<MockMac>| {
        block_on(parent.send_rejoin_response(
            ORIGIN,
            ORIGIN_IEEE,
            ShortAddress(0xFFFF),
            0x01,
            true,
            false,
        ))
        .unwrap();
    };
    let mut parent = settled_parent(DeviceType::Coordinator);
    leave_for_a_stray(&mut parent);
    refuse(&mut parent);
    let sent = parent.mac.tx_history().len();
    for _ in 0..5 {
        polled(&mut parent, POLLER);
    }
    assert_eq!(parent.mac.tx_history().len(), sent, "the pause goes on");

    let mut parent = settled_parent(DeviceType::Coordinator);
    polled(&mut parent, POLLER);
    refuse(&mut parent);
    parent.clear_child_table();
    assert!(!parent.mac.frame_pending(POLLER), "not leaked");
}

/// The MAC's entry stays the device's until the MAC has cleared it.
#[test]
#[cfg(feature = "router")]
fn frame_pending_that_could_not_be_cleared_is_cleared_later() {
    let mut parent = settled_parent(DeviceType::Router);
    parent.mac.set_frame_pending_slots(1);
    assert!(parent.restore_child(DEST_IEEE, PEER, false, true, false, 8));
    polled(&mut parent, POLLER);
    parent.mac.set_frame_pending_clear_failures(1);
    assert!(parent.enqueue_indirect_for_child(PEER, &[1]).is_err());
    assert!(parent.mac.frame_pending(POLLER));
    parent.enqueue_indirect_for_child(PEER, &[1]).unwrap();
    assert!(!parent.mac.frame_pending(POLLER));
}

/// A MAC clears Frame Pending for its current PAN only.
#[test]
#[cfg(feature = "router")]
fn a_pan_id_change_leaves_no_frame_pending_entry_behind() {
    let mut parent = settled_parent(DeviceType::Router);
    polled(&mut parent, POLLER);
    assert!(parent.mac.frame_pending(POLLER));
    block_on(parent.apply_pan_id(PanId(0x4321))).unwrap();
    assert!(!parent.mac.frame_pending(POLLER));
    assert_eq!(parent.nib.pan_id, PanId(0x4321));
}

/// Heard because the receiver is promiscuous: another parent's child.
#[test]
#[cfg(feature = "router")]
fn a_poll_to_another_parent_is_not_answered() {
    let mut parent = settled_parent(DeviceType::Router);
    for armed in [false, true, true] {
        let outcome = block_on(parent.service_child_data_request(crate::ChildPoll {
            destination: Some(MacAddress::Short(PAN, PEER)),
            ack_frame_pending: Some(armed),
            ..POLLER.into()
        }));
        assert_eq!(outcome, Ok(crate::ChildPollOutcome::UnknownChild));
    }
    assert!(parent.mac.tx_history().is_empty());
    assert!(!parent.mac.frame_pending(POLLER));
}

// ── R22 §3.6.2.3: a child that uses another router now ───

/// A data frame of `ORIGIN` as `hop` puts it on air.
#[cfg(feature = "router")]
fn child_data(hop: &mut NwkLayer<MockMac>, dst: ShortAddress, seq: u8) -> heapless::Vec<u8, 128> {
    let mut header = frame(NwkFrameType::Data, ORIGIN, dst);
    header.seq_number = seq;
    let mut plain = [0u8; 128];
    let len = encode(&header, &[seq], &mut plain);
    secure_as(hop, &plain[..len])
}

/// The router next to the parent, and the child itself.
#[cfg(feature = "router")]
fn other_router_and_child() -> (NwkLayer<MockMac>, NwkLayer<MockMac>) {
    (
        secured_node(DeviceType::Router, NEXT_HOP, DEST_IEEE),
        secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE),
    )
}

#[cfg(feature = "router")]
fn receive(parent: &mut NwkLayer<MockMac>, frame: &[u8], hop: ShortAddress) {
    let _ = block_on(parent.process_incoming_nwk_frame_from(frame, 200, Some(hop)));
}

/// The child's report arrives through another router: its queued frame does
/// not wait for a poll that never comes, and the next one is not queued.
#[test]
#[cfg(feature = "router")]
fn a_child_whose_frame_comes_through_another_router_is_given_up() {
    let mut parent = parent_with_sleepy_child();
    let (mut other, mut child) = other_router_and_child();
    receive(&mut parent, &child_data(&mut child, OUR_ADDR, 20), ORIGIN);
    neighbour_with_cost(&mut parent, NEXT_HOP, 1);
    parent.routing.update_route(ORIGIN, NEXT_HOP, 2).unwrap();
    block_on(parent.nlde_data_request(ORIGIN, 5, &[1], true, true)).unwrap();
    assert!(parent.indirect.has_pending(ORIGIN));

    receive(&mut parent, &child_data(&mut other, OUR_ADDR, 21), NEXT_HOP);
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), None);
    assert!(!parent.indirect.has_pending(ORIGIN));

    parent.mac.clear_tx_history();
    block_on(parent.nlde_data_request(ORIGIN, 5, &[2], true, true)).unwrap();
    let sent = parent.mac.tx_history();
    assert_eq!(tx_short_dst(sent.last().unwrap()), Some(NEXT_HOP));
}

/// Which frames through another router count, `silent` seconds after the
/// child's last frame (sequence number 250) came directly.
#[test]
#[cfg(feature = "router")]
fn a_late_or_repeated_frame_does_not_give_up_a_child() {
    const EVERYBODY: ShortAddress = ShortAddress(0xFFFF);
    for (rx_on, dst, seq, silent, gone, what) in [
        (false, FAR, 251, 0, true, "a newer frame"),
        (
            false,
            FAR,
            3,
            0,
            true,
            "a newer frame, the number has wrapped",
        ),
        (false, EVERYBODY, 251, 0, true, "a newer broadcast"),
        (false, FAR, 250, 0, false, "our own relay of it, in a loop"),
        (false, FAR, 240, 0, false, "a frame of its time elsewhere"),
        (false, FAR, 240, 9, false, "the same, very late"),
        (false, FAR, 240, 10, true, "nothing is under way that long"),
        (true, FAR, 251, 0, true, "a newer frame, receiver on"),
        (true, EVERYBODY, 251, 60, false, "we missed its own copy"),
    ] {
        let mut parent = parent_with_sleepy_child();
        parent
            .neighbors
            .find_by_short_mut(ORIGIN)
            .unwrap()
            .rx_on_when_idle = rx_on;
        let (mut other, mut child) = other_router_and_child();
        receive(&mut parent, &child_data(&mut child, FAR, 250), ORIGIN);
        parent.tick_router_maintenance(silent);
        receive(&mut parent, &child_data(&mut other, dst, seq), NEXT_HOP);
        assert_eq!(
            parent.known_child_by_ieee(&ORIGIN_IEEE).is_none(),
            gone,
            "{what}"
        );
    }

    // A Route Record in the child's name has a number of the router that made
    // it: it says nothing about the child, however long that was silent.
    let mut parent = parent_with_sleepy_child();
    let (mut other, _) = other_router_and_child();
    parent.tick_router_maintenance(60);
    let mut header = frame(NwkFrameType::Command, ORIGIN, FAR);
    header.seq_number = 251;
    let mut plain = [0u8; 128];
    let record = [NwkCommandId::RouteRecord as u8, 1, 0x02, 0x00];
    let len = encode(&header, &record, &mut plain);
    let on_air = secure_as(&mut other, &plain[..len]);
    receive(&mut parent, &on_air, NEXT_HOP);
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));

    // A poll is a sign of life as well.
    let mut parent = parent_with_sleepy_child();
    let (mut other, mut child) = other_router_and_child();
    receive(&mut parent, &child_data(&mut child, FAR, 250), ORIGIN);
    parent.tick_router_maintenance(60);
    polled(&mut parent, MacAddress::Short(PAN, ORIGIN));
    receive(&mut parent, &child_data(&mut other, FAR, 240), NEXT_HOP);
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));
}

/// Two routers of this stack and a child that goes to the other one and
/// comes back: at every time one of them, and only one, has it. The late
/// copy of a frame from its time there changes nothing.
#[test]
#[cfg(feature = "router")]
fn a_child_that_comes_back_is_kept() {
    let rejoin = |parent: &mut NwkLayer<MockMac>| {
        let capability = sleepy_end_device_capability().to_byte();
        assert_eq!(
            parent.handle_child_rejoin(ORIGIN, ORIGIN_IEEE, capability, true),
            Ok(ORIGIN)
        );
    };
    let has = |parent: &NwkLayer<MockMac>| parent.known_child_by_ieee(&ORIGIN_IEEE).is_some();

    // A short stay elsewhere that the parent did not notice.
    let mut parent = parent_with_sleepy_child();
    let (mut other, mut child) = other_router_and_child();
    receive(&mut parent, &child_data(&mut child, FAR, 10), ORIGIN);
    rejoin(&mut parent);
    receive(&mut parent, &child_data(&mut other, FAR, 13), NEXT_HOP);
    assert!(has(&parent), "13 is of the time before the rejoin");

    let mut first = parent_with_sleepy_child();
    let (mut second, mut child) = other_router_and_child();
    let announce =
        |child: &mut NwkLayer<MockMac>, seq| child_data(child, ShortAddress(0xFFFD), seq);
    receive(&mut first, &announce(&mut child, 10), ORIGIN);

    rejoin(&mut second);
    receive(&mut second, &announce(&mut child, 12), ORIGIN);
    send_scheduled_relays(&mut second);
    let relayed = recorded_frame(&second, 0);
    receive(&mut first, &relayed, NEXT_HOP);
    assert!(!has(&first) && has(&second));
    let late = child_data(&mut second, OUR_ADDR, 13);

    rejoin(&mut first);
    receive(&mut first, &late, NEXT_HOP);
    assert!(has(&first), "before its first frame here");
    receive(&mut first, &announce(&mut child, 15), ORIGIN);
    receive(&mut first, &child_data(&mut second, OUR_ADDR, 14), NEXT_HOP);
    assert!(has(&first), "after its first frame here");
    first.mac.clear_tx_history();
    send_scheduled_relays(&mut first);
    for index in 0..first.mac.tx_history().len() {
        receive(&mut second, &recorded_frame(&first, index), OUR_ADDR);
    }
    assert!(has(&first) && !has(&second));
}

/// A child restored from flash has not been heard since: any frame of it
/// through another router says that it moved while this one was off.
#[test]
#[cfg(feature = "router")]
fn a_restored_child_that_moved_is_given_up() {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(parent.restore_child(ORIGIN_IEEE, ORIGIN, false, true, false, 14));
    let stored = parent.child_table_fingerprint();
    let (mut other, _) = other_router_and_child();
    receive(&mut parent, &child_data(&mut other, FAR, 1), NEXT_HOP);
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), None);
    assert_ne!(parent.child_table_fingerprint(), stored, "to be saved");
}

/// Device_annce with the address the child got elsewhere, and of a child
/// whose receiver is on. A frame with the child's address but another
/// device's identity is an address conflict, no move.
#[test]
#[cfg(feature = "router")]
fn an_announcement_through_another_router_gives_up_the_child() {
    const NEW: ShortAddress = ShortAddress(0x1357);
    for (rx_on, address, silent, gone) in [
        (false, NEW, 0, true),
        (true, NEW, 10, true),
        (true, NEW, 0, true),
        (true, ORIGIN, 10, true),
        (true, ORIGIN, 0, false),
    ] {
        let mut parent = parent_with_sleepy_child();
        parent
            .neighbors
            .find_by_short_mut(ORIGIN)
            .unwrap()
            .rx_on_when_idle = rx_on;
        let (mut other, mut child) = other_router_and_child();
        receive(&mut parent, &child_data(&mut child, FAR, 20), ORIGIN);
        parent.tick_router_maintenance(silent);
        let mut header = frame(NwkFrameType::Data, address, ShortAddress(0xFFFD));
        header.seq_number = 21;
        let mut plain = [0u8; 128];
        let len = encode(&header, &[0], &mut plain);
        let on_air = secure_as(&mut other, &plain[..len]);
        receive(&mut parent, &on_air, NEXT_HOP);
        parent.note_announced_address(address, ORIGIN_IEEE);
        assert_eq!(
            parent.known_child_by_ieee(&ORIGIN_IEEE).is_none(),
            gone,
            "{rx_on} {address:?} {silent}"
        );
    }

    // Also where no address conflicts are looked for.
    use crate::nib::AddressAssignMethod::{Stochastic, TreeBased};
    for method in [Stochastic, TreeBased] {
        let mut parent = parent_with_sleepy_child();
        parent.nib.address_assign = method;
        let (mut other, _) = other_router_and_child();
        parent.tick_router_maintenance(60);
        let mut header = frame(NwkFrameType::Data, ORIGIN, FAR);
        header.src_ieee = Some(MOVED_IEEE);
        header.frame_control.src_ieee_present = true;
        let mut plain = [0u8; 128];
        let len = encode(&header, &[0], &mut plain);
        let on_air = secure_as(&mut other, &plain[..len]);
        receive(&mut parent, &on_air, NEXT_HOP);
        assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));
    }
}

/// Process a NWK Leave indication of `sender` from the address `src`.
#[cfg(feature = "router")]
fn leave_of(
    parent: &mut NwkLayer<MockMac>,
    sender: &mut NwkLayer<MockMac>,
    src: ShortAddress,
) -> Option<NwkCommandOutcome> {
    let mut payload = [0u8; 32];
    let len = command_payload(
        NwkCommandId::Leave,
        &[LEAVE_INDICATION.serialize()],
        &mut payload,
    );
    let mut plain = [0u8; 128];
    let header = frame(NwkFrameType::Command, src, OUR_ADDR);
    let plain_len = encode(&header, &payload[..len], &mut plain);
    let bytes = secure_as(sender, &plain[..plain_len]);
    assert!(block_on(parent.process_incoming_nwk_frame_from(&bytes, 200, Some(src))).is_none());
    parent.take_command_outcome()
}

/// A child leaves on its own while frames wait for it, one of them a Leave:
/// the next child with that address gets none of them.
#[test]
#[cfg(feature = "router")]
fn nothing_queued_for_a_child_that_left_reaches_the_next_one_with_its_address() {
    const NEXT_IEEE: IeeeAddress = [0x7E; 8];
    let mut parent = parent_with_sleepy_child();
    block_on(parent.send_leave_request(ORIGIN, false, false)).unwrap();
    parent.enqueue_indirect_for_child(ORIGIN, &[0xAA]).unwrap();
    assert!(parent.mac.frame_pending(MacAddress::Short(PAN, ORIGIN)));

    let mut child = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    assert_eq!(
        leave_of(&mut parent, &mut child, ORIGIN),
        Some(NwkCommandOutcome::DeviceLeft {
            src: ORIGIN,
            ieee: ORIGIN_IEEE
        })
    );
    assert!(!parent.indirect.has_pending(ORIGIN));
    assert!(!parent.mac.frame_pending(MacAddress::Short(PAN, ORIGIN)));

    let capability = sleepy_end_device_capability().to_byte();
    let assigned = parent.handle_child_rejoin(ORIGIN, NEXT_IEEE, capability, true);
    assert_eq!(assigned, Ok(ORIGIN));
    parent.mac.clear_tx_history();
    assert_eq!(
        block_on(parent.service_child_data_request(MacAddress::Short(PAN, ORIGIN))).unwrap(),
        crate::ChildPollOutcome::NoData
    );
    assert_eq!(parent.known_child_by_ieee(&NEXT_IEEE), Some(ORIGIN));
}

/// The Leave of the device that had the address before does not remove the
/// child that has it now, nor its route.
#[test]
#[cfg(feature = "router")]
fn a_late_leave_of_the_previous_owner_of_an_address_changes_nothing() {
    const PREVIOUS_IEEE: IeeeAddress = [0x7E; 8];
    let mut parent = parent_with_sleepy_child();
    parent.routing.update_route(FAR, ORIGIN, 1).unwrap();
    let mut previous = secured_node(DeviceType::EndDevice, ORIGIN, PREVIOUS_IEEE);
    let outcome = leave_of(&mut parent, &mut previous, ORIGIN);
    assert!(!matches!(
        outcome,
        Some(NwkCommandOutcome::DeviceLeft { .. })
    ));
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));
    assert_eq!(parent.routing.next_hop(FAR), Some(ORIGIN));
}

/// A Leave goes one hop and names its sender (R22 §3.4.4.2): one that another
/// router passed on without that is no word of the child.
#[test]
#[cfg(feature = "router")]
fn a_leave_passed_on_without_its_sender_removes_nobody() {
    let mut parent = parent_with_sleepy_child();
    let mut relay = secured_node(DeviceType::Router, NEXT_HOP, [0x7E; 8]);
    let mut payload = [0u8; 32];
    let leave = [LEAVE_INDICATION.serialize()];
    let len = command_payload(NwkCommandId::Leave, &leave, &mut payload);
    let mut plain = [0u8; 128];
    let header = frame(NwkFrameType::Command, ORIGIN, OUR_ADDR);
    let plain_len = encode(&header, &payload[..len], &mut plain);
    let bytes = secure_as(&mut relay, &plain[..plain_len]);
    let _ = block_on(parent.process_incoming_nwk_frame_from(&bytes, 200, Some(NEXT_HOP)));
    assert_eq!(parent.take_command_outcome(), None);
    assert_eq!(parent.known_child_by_ieee(&ORIGIN_IEEE), Some(ORIGIN));
}

/// A device rejoins from the address of a child: it is answered, and gets
/// another address, instead of the child.
#[test]
#[cfg(feature = "router")]
fn a_rejoin_from_the_address_of_a_child_is_no_conflict_of_the_child() {
    let mut parent = parent_with_sleepy_child();
    let capability = sleepy_end_device_capability().to_byte();
    let request = rejoin_request_on_air(OUR_ADDR, 1, true, [0x7E; 8], [0x7E; 8], capability);
    let _ = block_on(parent.process_incoming_nwk_frame_from(&request, 42, Some(ORIGIN)));
    let outcome = parent.take_command_outcome();
    assert!(
        matches!(outcome, Some(NwkCommandOutcome::ChildRejoinRequest { .. })),
        "{outcome:?}"
    );
}

/// What waits for a child at its old address goes with that address.
#[test]
#[cfg(feature = "router")]
fn a_new_child_address_leaves_nothing_queued_at_the_old_one() {
    let mut parent = parent_with_sleepy_child();
    parent.enqueue_indirect_for_child(ORIGIN, &[0xAA]).unwrap();
    assert!(parent.reassign_child_address(ORIGIN, FAR, ORIGIN_IEEE));
    assert!(!parent.indirect.has_pending(ORIGIN));
    assert!(!parent.mac.frame_pending(MacAddress::Short(PAN, ORIGIN)));
}

/// Only an acknowledged APS unicast of this device whose reception the child's
/// radio acknowledged is reported as taken, with or without NWK security: not
/// one relayed for another device, not a fragment or a frame without an ACK
/// request, not one its MAC took over before the poll.
#[test]
#[cfg(feature = "adaptive-indirect")]
fn only_an_own_unicast_the_child_acknowledged_is_reported_as_taken() {
    // Frame control, endpoint, cluster, profile, endpoint, counter.
    let unicast = |control| [control, 1, 6, 0, 4, 1, 1, 0x5A, 9];
    let poll = crate::ChildPoll::from(MacAddress::Short(PAN, ORIGIN));
    let handoff = crate::ChildPoll::handoff(MacAddress::Short(PAN, ORIGIN));
    let taken = Some((ORIGIN, 0x5A));
    for (control, secured, request, expected) in [
        (0x40, true, poll, taken),
        (0x40, false, poll, taken),
        (0x60, true, poll, taken), // APS security
        (0x40, true, handoff, None),
        (0x00, true, poll, None), // no ACK request
        (0xC0, true, poll, None), // extended header
        (0x48, true, poll, None), // broadcast
        (0x42, true, poll, None), // an APS ACK
    ] {
        let mut parent = parent_with_sleepy_child();
        block_on(parent.nlde_data_request(ORIGIN, 1, &unicast(control), secured, false)).unwrap();
        assert!(matches!(
            block_on(parent.service_child_data_request(request)).unwrap(),
            crate::ChildPollOutcome::Delivered { .. }
        ));
        assert_eq!(parent.take_fetched_unicast(), expected, "0x{control:02X}");
        assert_eq!(parent.take_fetched_unicast(), None, "reported once");
    }

    // Relayed: the counter is the originator's.
    let mut parent = parent_with_sleepy_child();
    let mut data = [0u8; MAX_NWK_FRAME];
    let len = encode(
        &frame(NwkFrameType::Data, FAR, ORIGIN),
        &unicast(0x40),
        &mut data,
    );
    parent
        .enqueue_indirect_for_child(ORIGIN, &data[..len])
        .unwrap();
    block_on(parent.service_child_data_request(poll)).unwrap();
    assert_eq!(parent.take_fetched_unicast(), None);

    // Not acknowledged by the child's radio: reported with the poll that
    // succeeds, also when Frame Pending cannot be cleared then.
    block_on(parent.nlde_data_request(ORIGIN, 1, &unicast(0x40), true, false)).unwrap();
    parent.mac.set_tx_failures(1);
    assert!(block_on(parent.service_child_data_request(poll)).is_err());
    assert_eq!(parent.take_fetched_unicast(), None);
    parent.mac.set_frame_pending_clear_failures(1);
    assert!(block_on(parent.service_child_data_request(poll)).is_err());
    assert_eq!(parent.take_fetched_unicast(), taken);
}

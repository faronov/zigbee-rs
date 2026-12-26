//! Route Request forwarding, route records, source routes and reserved
//! addresses.

use super::*;

// ── NWK command propagation policy ───────────────────────

#[test]
#[cfg(feature = "router")]
fn a_broadcast_route_request_is_never_relayed_verbatim() {
    use crate::frames::RouteRequest;

    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    // Nothing known about the RREQ target, so this router must propagate
    // the discovery rather than answer it.
    let rreq = RouteRequest {
        command_options: 0x00,
        route_request_id: 9,
        dst_addr: FAR,
        path_cost: 3,
        dst_ieee: None,
    };
    let mut body = [0u8; 16];
    let body_len = rreq.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteRequest, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(
        nwk.mac.tx_history().is_empty(),
        "the generic broadcast relay must not flood a verbatim copy of the RREQ"
    );
    assert_eq!(
        nwk.pending_rreq_forwards.len(),
        1,
        "propagation is owned by the RREQ handler"
    );
    // Unknown neighbour → the default link cost of 7 is added to the
    // originator's cost.
    assert_eq!(nwk.pending_rreq_forwards[0].path_cost, 3 + 7);

    block_on(nwk.process_pending_routing());
    assert!(
        nwk.mac.tx_history().is_empty() && nwk.mac.monotonic_micros() == 0,
        "the forward is scheduled, never waited for in line"
    );
    drain_scheduled_broadcasts(&mut nwk);

    assert_eq!(
        nwk.mac.tx_history().len(),
        3,
        "the handler emits the original relay plus two R22 retries"
    );
    assert!(
        (512_000..=764_000).contains(&nwk.mac.monotonic_micros()),
        "2*R[2,128] ms jitter plus two 254 ms retry intervals"
    );
    assert_eq!(
        nwk.mac.tx_history()[0].payload.as_slice(),
        nwk.mac.tx_history()[1].payload.as_slice(),
        "a retry reuses the same NWK/security transaction"
    );
    assert_eq!(
        nwk.mac.tx_history()[1].payload.as_slice(),
        nwk.mac.tx_history()[2].payload.as_slice()
    );
    assert_eq!(
        nwk.mac.tx_history()[0].handle,
        nwk.mac.tx_history()[2].handle,
        "all MAC retries belong to one request"
    );
    assert_eq!(
        tx_short_dst(&nwk.mac.tx_history()[0]),
        Some(ShortAddress::BROADCAST)
    );
    let bytes = nwk.mac.tx_history()[0].payload.as_slice();
    let (forwarded_header, consumed) = NwkHeader::parse(bytes).expect("the forward parses");
    assert_eq!(bytes[consumed], NwkCommandId::RouteRequest as u8);
    assert_eq!(
        forwarded_header.src_addr, PEER,
        "a forwarded RREQ stays the originator's broadcast"
    );
    assert_eq!(
        forwarded_header.seq_number, 7,
        "the originator's NWK sequence number is preserved for the BTR"
    );
    assert_eq!(
        forwarded_header.radius, 4,
        "the received radius is decremented, never reset"
    );
    let propagated =
        RouteRequest::parse(&bytes[consumed + 1..]).expect("the forwarded RREQ parses");
    assert_eq!(propagated.route_request_id, 9);
    assert_eq!(propagated.dst_addr, FAR);
    assert_eq!(
        propagated.path_cost,
        3 + 7,
        "the forward carries our accumulated path cost, not the originator's"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_storeless_router_relays_the_r22_broadcast_command_set_once() {
    let status_body = [
        crate::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
        (FAR.0 & 0xFF) as u8,
        (FAR.0 >> 8) as u8,
    ];

    let mut report = PanIdConflictReport {
        epid: EPID,
        pan_ids: heapless::Vec::new(),
    };
    report.pan_ids.push(PAN).unwrap();
    let mut report_body = [0u8; 32];
    let report_len = report.serialize(&mut report_body).unwrap();

    let update = PanIdUpdate {
        epid: EPID,
        update_id: 8,
        new_pan_id: PanId(0xBEEF),
    };
    let mut update_body = [0u8; PanIdUpdate::WIRE_SIZE];
    let update_len = update.serialize(&mut update_body).unwrap();

    for (command, body) in [
        (NwkCommandId::NetworkStatus, &status_body[..]),
        (NwkCommandId::NetworkReport, &report_body[..report_len]),
        (NwkCommandId::NetworkUpdate, &update_body[..update_len]),
    ] {
        let mut router = node(DeviceType::Router, OUR_ADDR);
        router.nib.extended_pan_id = EPID;
        router.nib.nwk_manager_addr = PEER;
        router.nib.set_nwk_update_id(7);

        let mut payload = [0u8; 32];
        let payload_len = command_payload(command, body, &mut payload);
        let mut buf = [0u8; 128];
        let len = encode(
            &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
            &payload[..payload_len],
            &mut buf,
        );

        assert!(
            block_on(router.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
            "{command:?} is handled inside NWK",
        );
        send_scheduled_relays(&mut router);
        assert_eq!(
            router.mac.tx_history().len(),
            1,
            "a generic router must relay {command:?} without parent state",
        );
        assert!(
            router.pending_lifecycle_replay().is_none(),
            "the storeless path must not depend on lifecycle persistence",
        );

        let record = &router.mac.tx_history()[0];
        assert_eq!(tx_short_dst(record), Some(ShortAddress::BROADCAST));
        let bytes = record.payload.as_slice();
        let (relayed, consumed) = NwkHeader::parse(bytes).expect("the relay parses");
        assert_eq!(relayed.src_addr, PEER);
        assert_eq!(relayed.dst_addr, ShortAddress::BROADCAST);
        assert_eq!(relayed.radius, 4, "the relay decrements the radius");
        assert_eq!(bytes[consumed], command as u8);

        assert!(block_on(router.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
        send_scheduled_relays(&mut router);
        assert_eq!(
            router.mac.tx_history().len(),
            1,
            "the broadcast transaction record suppresses the duplicate",
        );
    }
}

/// Soak regression: an authenticated sleepy end device child sent a
/// Network Status 0x0D naming its parent router's address right after
/// rejoining, and the router renumbered itself. An end device is never
/// the reporter R22 §3.6.1.9.3 lets move a router, so the report must
/// change nothing and must not schedule lifecycle persistence; the same
/// report from a router still does both.
#[test]
#[cfg(feature = "router")]
fn an_end_device_child_cannot_renumber_its_parent_with_a_conflict_status() {
    let body = [
        crate::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
        (OUR_ADDR.0 & 0xFF) as u8,
        (OUR_ADDR.0 >> 8) as u8,
    ];
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::NetworkStatus, &body, &mut payload);

    for reporter_type in [
        crate::neighbor::NeighborDeviceType::EndDevice,
        crate::neighbor::NeighborDeviceType::Router,
    ] {
        for dst in [ShortAddress::BROADCAST_RX_ON_WHEN_IDLE, OUR_ADDR] {
            let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
            router.set_lifecycle_persistence_enabled(true);
            let mut entry = crate::neighbor::NeighborEntry::new_from_annce(ORIGIN, ORIGIN_IEEE);
            entry.device_type = reporter_type;
            if reporter_type == crate::neighbor::NeighborDeviceType::EndDevice {
                entry.relationship = crate::neighbor::Relationship::Child;
            }
            router.neighbors.add_or_update(entry).unwrap();

            let on_air = frame_with_network_key(
                &frame(NwkFrameType::Command, ORIGIN, dst),
                &payload[..payload_len],
                NETWORK_KEY,
                KEY_SEQ,
                50,
            );
            assert!(block_on(router.process_incoming_nwk_frame(&on_air, 42)).is_none());

            if reporter_type == crate::neighbor::NeighborDeviceType::EndDevice {
                assert_eq!(router.take_command_outcome(), None, "dst=0x{:04X}", dst.0);
                assert_eq!(router.nib.network_address, OUR_ADDR);
                assert!(
                    router.pending_lifecycle_replay().is_none(),
                    "an ignored report must not demand a persistence snapshot",
                );
            } else {
                assert_eq!(
                    router.take_command_outcome(),
                    Some(NwkCommandOutcome::AddressConflict {
                        previous: OUR_ADDR,
                        resolution: crate::conflict::AddressConflictResolution::NewLocalAddress,
                    }),
                    "dst=0x{:04X}",
                    dst.0,
                );
                assert_eq!(
                    router.pending_lifecycle_replay().map(|(_, kind)| kind),
                    Some(NwkLifecyclePersistence::SecurityState),
                );
            }
        }
    }
}

#[test]
#[cfg(feature = "router")]
fn a_network_update_from_a_non_manager_is_not_relayed() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.extended_pan_id = EPID;
    router.nib.nwk_manager_addr = FAR;
    router.nib.set_nwk_update_id(7);

    let update = PanIdUpdate {
        epid: EPID,
        update_id: 8,
        new_pan_id: PanId(0xBEEF),
    };
    let mut body = [0u8; PanIdUpdate::WIRE_SIZE];
    let body_len = update.serialize(&mut body).unwrap();
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::NetworkUpdate, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(router.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(
        router.mac.tx_history().is_empty(),
        "a non-manager must not inject a relayed network transition",
    );
    assert_eq!(router.nib.nwk_update_id(), Some(7));
    assert!(router.pending_pan_id().is_none());
}

#[test]
#[cfg(feature = "router")]
fn a_failed_manager_update_send_leaves_the_transition_uncommitted() {
    let mut manager = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    manager.nib.logical_channel = 15;
    manager.nib.extended_pan_id = EPID;
    manager.nib.nwk_manager_addr = ShortAddress::COORDINATOR;
    manager.nib.set_nwk_update_id(0xFF);

    let mut report = PanIdConflictReport {
        epid: EPID,
        pan_ids: heapless::Vec::new(),
    };
    report.pan_ids.push(PAN).unwrap();
    let mut body = [0u8; 32];
    let body_len = report.serialize(&mut body).unwrap();
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::NetworkReport, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(manager.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    send_scheduled_relays(&mut manager);
    assert_eq!(
        manager.nib.nwk_update_id(),
        Some(0xFF),
        "preparing the outbound command must not advance nwkUpdateId",
    );
    assert_eq!(manager.nib.pan_id, PAN);
    assert_eq!(manager.nib.logical_channel, 15);
    let staged_pan = manager
        .pending_pan_id()
        .expect("the selected PAN is retained for retry and persistence");
    assert!(manager.pan_id_update_broadcast_pending());

    // Discard the correctly relayed incoming Network Report so the next
    // history entry can only be the manager's outbound Network Update.
    manager.mac.clear_tx_history();
    manager.mac.set_tx_failures(1);
    block_on(manager.process_pending_routing());

    assert!(manager.mac.tx_history().is_empty());
    assert_eq!(manager.nib.nwk_update_id(), Some(0xFF));
    assert_eq!(manager.nib.pan_id, PAN);
    assert_eq!(manager.nib.logical_channel, 15);
    assert_eq!(manager.pending_pan_id(), Some(staged_pan));
    assert!(
        manager.pan_id_update_broadcast_pending(),
        "the unchanged transition remains retryable",
    );

    // Even if the provisional timer has elapsed, the transition is not
    // eligible until the outbound command is accepted.
    block_on(
        manager
            .mac
            .delay_micros(crate::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1),
    );
    manager.mac.set_tx_failures(1);
    block_on(manager.process_pending_routing());
    assert_eq!(manager.nib.nwk_update_id(), Some(0xFF));
    assert_eq!(manager.nib.pan_id, PAN);
    assert_eq!(manager.nib.logical_channel, 15);
    assert_eq!(manager.pending_pan_id(), Some(staged_pan));
    assert!(manager.pan_id_update_broadcast_pending());

    block_on(manager.process_pending_routing());

    assert_eq!(
        manager.nib.nwk_update_id(),
        Some(0),
        "the accepted send advances the serial number across wrap",
    );
    assert_eq!(manager.nib.pan_id, PAN);
    assert_eq!(manager.nib.logical_channel, 15);
    let pending_pan = manager
        .pending_pan_id()
        .expect("the delivery timer is re-armed after the successful send");
    assert!(!manager.pan_id_update_broadcast_pending());

    let bytes = manager.mac.tx_history()[0].payload.as_slice();
    let (header, consumed) = NwkHeader::parse(bytes).expect("the update parses");
    assert_eq!(header.dst_addr, ShortAddress::BROADCAST);
    assert_eq!(bytes[consumed], NwkCommandId::NetworkUpdate as u8);
    let sent = PanIdUpdate::parse(&bytes[consumed + 1..]).expect("the update payload is valid");
    assert_eq!(sent.update_id, 0);
    assert_eq!(sent.new_pan_id, pending_pan);
}

#[test]
#[cfg(feature = "router")]
fn a_restored_unsent_manager_update_uses_the_next_update_id() {
    let mut manager = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    manager.nib.extended_pan_id = EPID;
    manager.nib.nwk_manager_addr = ShortAddress::COORDINATOR;
    manager.nib.set_nwk_update_id(7);
    let new_pan = PanId(0xBEEF);

    assert!(
        manager.restore_pending_pan_id_update(new_pan, true),
        "the persisted transition is valid",
    );
    block_on(
        manager
            .mac
            .delay_micros(crate::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1),
    );
    manager.mac.set_tx_failures(1);
    block_on(manager.process_pending_routing());

    assert_eq!(manager.nib.nwk_update_id(), Some(7));
    assert_eq!(manager.nib.pan_id, PAN);
    assert_eq!(manager.pending_pan_id(), Some(new_pan));
    assert!(manager.pan_id_update_broadcast_pending());

    block_on(manager.process_pending_routing());

    assert_eq!(manager.nib.nwk_update_id(), Some(8));
    assert_eq!(manager.nib.pan_id, PAN);
    assert!(!manager.pan_id_update_broadcast_pending());
    let bytes = manager.mac.tx_history()[0].payload.as_slice();
    let (_, consumed) = NwkHeader::parse(bytes).expect("the update parses");
    let sent = PanIdUpdate::parse(&bytes[consumed + 1..]).expect("the payload is valid");
    assert_eq!(sent.update_id, 8);
    assert_eq!(sent.new_pan_id, new_pan);

    block_on(
        manager
            .mac
            .delay_micros(crate::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1),
    );
    block_on(manager.process_pending_routing());
    assert_eq!(manager.nib.pan_id, new_pan);
}

#[test]
#[cfg(feature = "router")]
fn a_broadcast_link_status_is_handled_without_any_relay_transmission() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.update_neighbor_address(PEER, [0x0B; 8]);
    // One entry naming us, with incoming cost 3 (low nibble bits 0..2).
    let body = [
        0x01u8,
        (OUR_ADDR.0 & 0xFF) as u8,
        (OUR_ADDR.0 >> 8) as u8,
        0x03,
    ];
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::LinkStatus, &body, &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert_eq!(
        nwk.neighbors
            .find_by_short(PEER)
            .expect("neighbour is present")
            .outgoing_cost,
        3,
        "local dispatch of the command is preserved"
    );
    assert!(
        nwk.mac.tx_history().is_empty(),
        "Link Status is link-local: a router must never flood a neighbour's"
    );

    block_on(nwk.process_pending_routing());
    assert!(
        nwk.mac.tx_history().is_empty(),
        "and nothing is queued for later transmission either"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_broadcast_data_frame_is_still_rebroadcast_after_commands_stopped_being() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST),
        &[0x55],
        &mut buf,
    );

    assert!(matches!(
        block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)),
        Some(NwkIndication::Borrowed(_))
    ));
    send_scheduled_relays(&mut nwk);
    assert_eq!(nwk.mac.tx_history().len(), 1);
    let (rebroadcast, _) = tx_frame(&nwk.mac.tx_history()[0]);
    assert_eq!(
        rebroadcast.frame_control.frame_type,
        NwkFrameType::Data as u8
    );
    assert_eq!(rebroadcast.radius, 4);
}

// ── Network membership gates forwarding ──────────────────

#[test]
#[cfg(feature = "router")]
fn an_unjoined_router_neither_relays_nor_burns_a_reserved_frame_counter() {
    let on_air = secured_frame_on_air(FAR, &[0xDE, 0xAD]);

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    // Never joined, or told to leave: the routing state is still in place
    // but this device is no longer a member of the network.
    relay.set_joined(false);
    assert!(!relay.can_route());

    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());

    assert!(
        relay.mac.tx_history().is_empty(),
        "an unjoined router must not transmit on behalf of the network"
    );
    assert_eq!(
        relay.nib.outgoing_frame_counter, RESERVED_FLOOR,
        "a relay that never happens must not burn durable counter space"
    );
    assert_eq!(
        relay.rx_security_stats().decrypt_successes,
        0,
        "the frame is dropped before CCM* runs on it"
    );
    assert_eq!(relay.nib.outgoing_frame_counter, RESERVED_FLOOR);

    // Rejoining restores forwarding without any other change.
    relay.set_joined(true);
    assert!(relay.can_route());
    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(relay.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&relay.mac.tx_history()[0]), Some(NEXT_HOP));
}

#[test]
#[cfg(feature = "router")]
fn an_unjoined_router_neither_rebroadcasts_broadcasts_nor_propagates_route_requests() {
    use crate::frames::RouteRequest;

    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.set_joined(false);

    let mut data = [0u8; 128];
    let data_len = encode(
        &frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST),
        &[0x55],
        &mut data,
    );
    // Reception still works — a rejoining device has to hear the network.
    // What it must not do is carry the frame any further.
    assert!(matches!(
        block_on(nwk.process_incoming_nwk_frame(&data[..data_len], 42)),
        Some(NwkIndication::Borrowed(_))
    ));
    assert!(
        nwk.mac.tx_history().is_empty(),
        "an unjoined router must not rebroadcast"
    );

    let rreq = RouteRequest {
        command_options: 0x00,
        route_request_id: 9,
        dst_addr: FAR,
        path_cost: 3,
        dst_ieee: None,
    };
    let mut body = [0u8; 16];
    let body_len = rreq.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteRequest, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, ShortAddress::BROADCAST),
        &payload[..payload_len],
        &mut buf,
    );
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(
        nwk.pending_rreq_forwards.is_empty(),
        "an unjoined router must not queue a RREQ forward"
    );
    block_on(nwk.process_pending_routing());
    assert!(
        nwk.mac.tx_history().is_empty(),
        "and nothing reaches the air on the next maintenance pass"
    );
}

#[test]
#[cfg(feature = "router")]
fn locally_originated_data_for_a_sleeping_child_is_buffered() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.permit_joining = true;
    let child = nwk
        .handle_child_association([7u8; 8], 0x80)
        .expect("the child associates");

    assert!(block_on(nwk.nlde_data_request(child, 5, &[0x01], false, false)).is_ok());
    assert!(nwk.mac.tx_history().is_empty());
    assert!(nwk.indirect_queue().has_pending(child));
    assert_eq!(
        nwk.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), true))
    );
}

#[test]
#[cfg(feature = "router")]
fn relaying_to_a_sleeping_child_buffers_and_arms_frame_pending() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.permit_joining = true;
    // Capability information without the rx-on-when-idle bit: a real
    // sleeping end device that joined through us.
    let child = nwk
        .handle_child_association([7u8; 8], 0x80)
        .expect("the child associates");
    let header = frame(NwkFrameType::Data, PEER, child);
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x01], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(
        nwk.mac.tx_history().is_empty(),
        "a sleeping child cannot receive a direct relay"
    );
    assert!(
        nwk.indirect_queue().has_pending(child),
        "the frame must remain queued until the child polls"
    );
    assert_eq!(
        nwk.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), true))
    );
}
// ── Route Request propagation across routers ─────────────

#[test]
#[cfg(feature = "router")]
fn a_forwarded_route_request_keeps_the_originators_header_and_decrements_the_radius() {
    // A originated the discovery; B transmitted the copy we hear. Only B
    // is our neighbour — A may be several hops away.
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 2);
    let on_air = rreq_on_air(ORIGIN, 0x5A, 5, &standard_rreq(9, NEXT_HOP, 3));

    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);

    assert_eq!(
        router.mac.tx_history().len(),
        3,
        "the request is relayed once and retried twice"
    );
    let (header, forwarded) = parse_rreq(router.mac.tx_history()[0].payload.as_slice());
    assert_eq!(
        header.src_addr, ORIGIN,
        "the forward stays A's broadcast, not a new one of ours"
    );
    assert_eq!(
        header.seq_number, 0x5A,
        "A's NWK sequence number is preserved so receivers can suppress duplicates"
    );
    assert_eq!(
        header.radius, 4,
        "the received radius is decremented, never reset to the broadcast default"
    );
    assert_eq!(header.frame_control.frame_type, NwkFrameType::Command as u8);
    assert_eq!(forwarded.route_request_id, 9);
    assert_eq!(forwarded.dst_addr, NEXT_HOP);
    assert_eq!(
        forwarded.path_cost,
        3 + 2,
        "only the path cost changes: the previous hop's cost plus our link"
    );
    assert_eq!(
        router.routing.next_hop(ORIGIN),
        Some(PEER),
        "the reverse route to the originator points at the previous hop"
    );
}

#[test]
#[cfg(feature = "router")]
fn an_equal_cost_route_request_copy_is_admitted_but_a_costlier_return_is_suppressed() {
    let mut first = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut first, PEER, 1);
    let on_air = rreq_on_air(ORIGIN, 0x5A, 5, &standard_rreq(9, NEXT_HOP, 0));
    assert!(block_on(first.process_incoming_nwk_frame_from(&on_air, 42, Some(PEER))).is_none());
    block_on(first.process_pending_routing());
    drain_scheduled_broadcasts(&mut first);
    let forwarded = next_transmission(&first, &mut 0).expect("the first router forwards");

    // The next router hears an equal-cost retry through another neighbour.
    // R22 drops only a strictly greater path cost, so both copies relay.
    let mut second = node(DeviceType::Router, FAR);
    neighbour_with_cost(&mut second, OUR_ADDR, 1);
    neighbour_with_cost(&mut second, NEXT_HOP, 1);
    assert!(
        block_on(second.process_incoming_nwk_frame_from(&forwarded, 42, Some(OUR_ADDR))).is_none()
    );
    block_on(second.process_pending_routing());
    drain_scheduled_broadcasts(&mut second);
    assert_eq!(second.mac.tx_history().len(), 3);
    assert!(
        !second.btr.is_duplicate(ORIGIN, 0x5A),
        "Route Requests use their discovery record so a better alternate path remains admissible"
    );
    assert!(
        block_on(second.process_incoming_nwk_frame_from(&forwarded, 42, Some(NEXT_HOP))).is_none()
    );
    block_on(second.process_pending_routing());
    drain_scheduled_broadcasts(&mut second);

    assert_eq!(
        second.mac.tx_history().len(),
        6,
        "an equal-cost alternate copy is relayed with its two retries"
    );

    // Once that forward returns to the first router its accumulated cost
    // is greater, so it cannot restart the flood.
    let costlier_return = recorded_frame(&second, 3);
    assert!(
        block_on(first.process_incoming_nwk_frame_from(costlier_return.as_slice(), 42, Some(FAR),))
            .is_none()
    );
    block_on(first.process_pending_routing());
    drain_scheduled_broadcasts(&mut first);
    assert_eq!(first.mac.tx_history().len(), 3);
}

#[test]
#[cfg(feature = "router")]
fn two_routers_do_not_ping_pong_a_costlier_route_request() {
    let mut b = node(DeviceType::Router, OUR_ADDR);
    let mut c = node(DeviceType::Router, FAR);
    neighbour_with_cost(&mut b, ORIGIN, 1);
    neighbour_with_cost(&mut b, FAR, 1);
    neighbour_with_cost(&mut c, OUR_ADDR, 1);

    // A's request reaches B first.
    let a_request = rreq_on_air(ORIGIN, 0x11, 8, &standard_rreq(4, NEXT_HOP, 0));
    assert!(block_on(b.process_incoming_nwk_frame_from(&a_request, 42, Some(ORIGIN))).is_none());
    block_on(b.process_pending_routing());
    drain_scheduled_broadcasts(&mut b);
    assert_eq!(b.mac.tx_history().len(), 3);

    // One of B's relays reaches C and is forwarded with a strictly larger
    // path cost. When that copy returns to B it is rejected.
    let from_b = recorded_frame(&b, 0);
    let _ = block_on(c.process_incoming_nwk_frame_from(from_b.as_slice(), 42, Some(OUR_ADDR)));
    block_on(c.process_pending_routing());
    drain_scheduled_broadcasts(&mut c);
    assert_eq!(c.mac.tx_history().len(), 3);
    let from_c = recorded_frame(&c, 0);
    let _ = block_on(b.process_incoming_nwk_frame_from(from_c.as_slice(), 42, Some(FAR)));
    block_on(b.process_pending_routing());
    drain_scheduled_broadcasts(&mut b);

    assert_eq!(
        b.mac.tx_history().len(),
        3,
        "the costlier returning copy does not restart B's relay"
    );
}

#[test]
#[cfg(feature = "router")]
fn many_to_one_routes_point_at_the_previous_hop_on_every_hop() {
    // First hop: the concentrator's own broadcast.
    let mut first = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut first, CONCENTRATOR, 1);
    let on_air = rreq_on_air(CONCENTRATOR, 0x21, 5, &many_to_one_rreq(3, 0));
    assert!(
        block_on(first.process_incoming_nwk_frame_from(&on_air, 42, Some(CONCENTRATOR))).is_none()
    );
    block_on(first.process_pending_routing());
    drain_scheduled_broadcasts(&mut first);

    let entry = first
        .routing
        .get_entry(CONCENTRATOR)
        .expect("the concentrator route is installed");
    assert_eq!(entry.next_hop, CONCENTRATOR, "one hop away: direct");
    assert!(entry.many_to_one);
    assert!(entry.route_record_required, "low-RAM concentrator");

    // Second hop: the same request, heard from the first router.
    let forwarded = next_transmission(&first, &mut 0).expect("the first router forwards");
    let (header, _) = parse_rreq(&forwarded);
    assert_eq!(
        header.src_addr, CONCENTRATOR,
        "the forward still names the concentrator as NWK source"
    );

    let mut second = node(DeviceType::Router, FAR);
    neighbour_with_cost(&mut second, OUR_ADDR, 1);
    assert!(
        block_on(second.process_incoming_nwk_frame_from(&forwarded, 42, Some(OUR_ADDR))).is_none()
    );

    let entry = second
        .routing
        .get_entry(CONCENTRATOR)
        .expect("the second hop installs a concentrator route too");
    assert_eq!(
        entry.next_hop, OUR_ADDR,
        "traffic to the concentrator goes through the router we heard it from, \
         not straight at the concentrator's address"
    );
    assert!(entry.many_to_one);
}

#[test]
#[cfg(feature = "router")]
fn a_route_reply_goes_to_the_previous_hop_and_names_the_original_originator() {
    use crate::frames::RouteReply;

    // We are the destination of a discovery that A started and B relayed.
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    let on_air = rreq_on_air(ORIGIN, 0x33, 5, &standard_rreq(6, OUR_ADDR, 4));

    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 42, Some(PEER))).is_none());

    assert_eq!(router.pending_route_replies.len(), 1);
    assert_eq!(router.pending_route_replies[0].next_hop, PEER);
    assert_eq!(router.pending_route_replies[0].originator, ORIGIN);
    assert_eq!(
        router.routing.next_hop(ORIGIN),
        Some(PEER),
        "the reverse route the reply follows points at the previous hop"
    );
    assert!(
        router.pending_rreq_forwards.is_empty(),
        "a request we can answer is not propagated further"
    );

    block_on(router.process_pending_routing());

    let replies: std::vec::Vec<_> = router
        .mac
        .tx_history()
        .iter()
        .filter(|record| tx_short_dst(record) == Some(PEER))
        .collect();
    assert_eq!(
        replies.len(),
        1,
        "exactly one RREP is unicast to the previous hop"
    );
    let bytes = replies[0].payload.as_slice();
    let (header, consumed) = NwkHeader::parse(bytes).expect("the reply parses");
    assert_eq!(
        header.dst_addr, PEER,
        "the reply is addressed to the previous hop"
    );
    assert_eq!(bytes[consumed], NwkCommandId::RouteReply as u8);
    let reply = RouteReply::parse(&bytes[consumed + 1..]).expect("the RREP parses");
    assert_eq!(
        reply.originator, ORIGIN,
        "the reply still names the device that started the discovery"
    );
    assert_eq!(reply.responder, OUR_ADDR);
    assert_eq!(reply.route_request_id, 6);
}

#[test]
#[cfg(feature = "router")]
fn a_route_request_received_with_radius_one_is_handled_but_never_forwarded() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, CONCENTRATOR, 1);
    let on_air = rreq_on_air(CONCENTRATOR, 0x44, 1, &many_to_one_rreq(5, 0));

    assert!(
        block_on(router.process_incoming_nwk_frame_from(&on_air, 42, Some(CONCENTRATOR))).is_none()
    );

    assert!(
        router.routing.get_entry(CONCENTRATOR).is_some(),
        "the last hop still installs its own route to the concentrator"
    );
    assert!(
        router.pending_rreq_forwards.is_empty(),
        "a request received with radius 1 has reached the bound the originator set"
    );
    block_on(router.process_pending_routing());
    assert!(
        router.mac.tx_history().is_empty(),
        "and nothing reaches the air on the next maintenance pass"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_repeated_route_request_cannot_replace_a_better_route_or_restart_propagation() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 2);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);

    let first = rreq_on_air(CONCENTRATOR, 0x51, 5, &many_to_one_rreq(7, 0));
    assert!(block_on(router.process_incoming_nwk_frame_from(&first, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        PEER
    );
    assert_eq!(router.mac.tx_history().len(), 3);
    assert_eq!(
        router.rreq_records.recorded_cost(CONCENTRATOR, 7),
        Some(2),
        "the best cost this discovery arrived with is remembered"
    );

    // The originator retried with a fresh NWK sequence number, so the
    // broadcast transaction record cannot suppress it — but the path it
    // travelled is worse, so it must change nothing.
    let worse = rreq_on_air(CONCENTRATOR, 0x52, 5, &many_to_one_rreq(7, 5));
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&worse, 255, Some(NEXT_HOP))).is_none()
    );
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        PEER,
        "a worse copy of the same discovery must not overwrite the installed route"
    );
    assert_eq!(
        router.mac.tx_history().len(),
        3,
        "and it must not be propagated a second time"
    );

    // A strictly better path is adopted and relayed with two retries.
    let better = rreq_on_air(CONCENTRATOR, 0x53, 5, &many_to_one_rreq(7, 0));
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&better, 255, Some(NEXT_HOP))).is_none()
    );
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        NEXT_HOP,
        "a strictly cheaper path replaces the installed next hop"
    );
    assert_eq!(router.mac.tx_history().len(), 6);
    assert_eq!(router.rreq_records.recorded_cost(CONCENTRATOR, 7), Some(1));
}

// ── Route Record path recording ──────────────────────────

#[test]
#[cfg(feature = "router")]
fn an_automatic_route_record_uses_the_counter_before_its_data_frame() {
    let mut origin = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    assert!(
        origin
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    origin
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            CONCENTRATOR,
            1,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();

    block_on(origin.nlde_data_request(CONCENTRATOR, 5, &[0xAB], true, false))
        .expect("Route Record and data are transmitted");

    assert_eq!(origin.mac.tx_history().len(), 2);
    let (_, route_record_aux, route_record) = decrypt_recorded(&recorded_frame(&origin, 0));
    let (_, data_aux, data) = decrypt_recorded(&recorded_frame(&origin, 1));
    assert_eq!(route_record[0], NwkCommandId::RouteRecord as u8);
    assert_eq!(data.as_slice(), &[0xAB]);
    assert_eq!(route_record_aux.frame_counter, RESERVED_FLOOR);
    assert_eq!(data_aux.frame_counter, RESERVED_FLOOR + 1);
    assert!(
        !origin
            .routing
            .get_entry(CONCENTRATOR)
            .unwrap()
            .route_record_required,
        "a high-RAM concentrator caches the successfully sent record"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_low_ram_concentrator_gets_a_route_record_before_every_data_frame() {
    let mut origin = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    assert!(
        origin
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    origin
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            CONCENTRATOR,
            1,
            crate::routing::ConcentratorType::LowRam,
        )
        .unwrap();

    for payload in [[0xA1], [0xA2]] {
        block_on(origin.nlde_data_request(CONCENTRATOR, 5, &payload, true, false))
            .expect("each data frame follows its Route Record");
    }

    assert_eq!(origin.mac.tx_history().len(), 4);
    for (index, counter) in (RESERVED_FLOOR..RESERVED_FLOOR + 4).enumerate() {
        let (_, aux, payload) = decrypt_recorded(&recorded_frame(&origin, index));
        assert_eq!(aux.frame_counter, counter);
        if index % 2 == 0 {
            assert_eq!(payload[0], NwkCommandId::RouteRecord as u8);
        }
    }
    assert!(
        origin
            .routing
            .get_entry(CONCENTRATOR)
            .unwrap()
            .route_record_required,
        "low-RAM concentrators require a record for the next frame too"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_parent_originates_a_child_route_record_before_relaying_mtor_data() {
    let child_ieee = [0xA5; 8];
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association(child_ieee, 0x80)
        .expect("the child associates");
    parent
        .neighbors
        .find_by_short_mut(child)
        .expect("the child is present")
        .relationship = crate::neighbor::Relationship::Child;
    parent
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();

    let header = frame(NwkFrameType::Data, child, CONCENTRATOR);
    let mut bytes = [0u8; 128];
    let len = encode(&header, &[0xAA], &mut bytes);
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&bytes[..len], 255, Some(child),))
            .is_none()
    );

    assert_eq!(
        parent.mac.tx_history().len(),
        2,
        "the child Route Record precedes the relayed data"
    );
    let route_record = parent.mac.tx_history()[0].payload.as_slice();
    let (route_record_header, consumed) =
        NwkHeader::parse(route_record).expect("the Route Record parses");
    assert_eq!(route_record_header.src_addr, child);
    assert_eq!(route_record_header.src_ieee, Some(child_ieee));
    assert_eq!(route_record_header.dst_addr, CONCENTRATOR);
    assert_eq!(
        route_record_relays(&route_record[consumed..]).as_slice(),
        [OUR_ADDR].as_slice(),
        "the parent is the first relay in the child's record"
    );

    let data = parent.mac.tx_history()[1].payload.as_slice();
    let (data_header, data_consumed) = NwkHeader::parse(data).expect("the data parses");
    assert_eq!(data_header.src_addr, child);
    assert_eq!(&data[data_consumed..], &[0xAA]);

    parent.mac.clear_tx_history();
    parent
        .neighbors
        .find_by_short_mut(child)
        .expect("the child is present")
        .device_type = crate::neighbor::NeighborDeviceType::Router;
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&bytes[..len], 255, Some(child),))
            .is_none()
    );
    assert_eq!(
        parent.mac.tx_history().len(),
        1,
        "a router child originates its own Route Record"
    );

    parent.mac.clear_tx_history();
    parent.mac.set_tx_failures(1);
    let entry = parent
        .neighbors
        .find_by_short_mut(child)
        .expect("the child is present");
    entry.device_type = crate::neighbor::NeighborDeviceType::EndDevice;
    // As after the next MTORR: the child's record is due again.
    entry.route_recorded = false;
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&bytes[..len], 255, Some(child),))
            .is_none()
    );
    assert_eq!(
        parent.mac.tx_history().len(),
        1,
        "a failed child Route Record does not discard the relayed data"
    );
    let relayed_data = parent.mac.tx_history()[0].payload.as_slice();
    let (relayed_header, relayed_consumed) =
        NwkHeader::parse(relayed_data).expect("the relayed data parses");
    assert_eq!(relayed_header.src_addr, child);
    assert_eq!(&relayed_data[relayed_consumed..], &[0xAA]);
}

#[test]
#[cfg(feature = "router")]
fn a_high_ram_concentrator_gets_one_child_route_record_per_mtorr() {
    let (mut parent, child) =
        parent_with_end_device_child(crate::routing::ConcentratorType::HighRam);

    assert_eq!(
        relay_child_frame(&mut parent, child, 1),
        1,
        "the first frame is recorded"
    );
    assert_eq!(
        relay_child_frame(&mut parent, child, 2),
        0,
        "the concentrator keeps the path: no record before later frames"
    );
    assert_eq!(relay_child_frame(&mut parent, child, 3), 0);

    // The next MTORR (here a high-RAM one through the same neighbour)
    // asks for every path again (CCB 1487).
    let mut mtorr = many_to_one_rreq(9, 0);
    mtorr.command_options = crate::routing::ConcentratorType::HighRam.rreq_options();
    let on_air = rreq_on_air(CONCENTRATOR, 0x61, 5, &mtorr);
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&on_air, 255, Some(NEXT_HOP))).is_none()
    );
    block_on(parent.process_pending_routing());
    drain_scheduled_broadcasts(&mut parent);
    assert_eq!(
        relay_child_frame(&mut parent, child, 4),
        1,
        "recorded again after the MTORR"
    );
    assert_eq!(relay_child_frame(&mut parent, child, 5), 0);

    // A child that associates again (a new entry) is recorded at once.
    parent.mac.clear_tx_history();
    let again = parent
        .handle_child_association([0xA5; 8], 0x80)
        .expect("the child associates again");
    let entry = parent.neighbors.find_by_short_mut(again).unwrap();
    entry.relationship = crate::neighbor::Relationship::Child;
    entry.device_type = crate::neighbor::NeighborDeviceType::EndDevice;
    assert_eq!(relay_child_frame(&mut parent, again, 6), 1);
}

#[test]
#[cfg(feature = "router")]
fn a_low_ram_concentrator_gets_a_child_route_record_before_every_frame() {
    let (mut parent, child) =
        parent_with_end_device_child(crate::routing::ConcentratorType::LowRam);
    for seq in 1..=3 {
        assert_eq!(
            relay_child_frame(&mut parent, child, seq),
            1,
            "a low-RAM concentrator keeps no path"
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_route_record_appends_each_router_exactly_once() {
    const RELAY_B: ShortAddress = FAR;

    // The device whose path is being recorded starts with an empty list.
    let mut origin = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    origin
        .routing
        .update_route(CONCENTRATOR, OUR_ADDR, 2)
        .unwrap();
    block_on(origin.send_route_record(CONCENTRATOR, &[]))
        .expect("the originator sends its Route Record");
    let originated = recorded_frame(&origin, 0);
    let (_, _, payload) = decrypt_recorded(&originated);
    assert!(
        route_record_relays(&payload).is_empty(),
        "the originator records no relays of its own"
    );

    // First intermediate router.
    let mut relay_a = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay_a
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    relay_a
        .routing
        .update_route(CONCENTRATOR, RELAY_B, 1)
        .unwrap();
    assert!(
        block_on(relay_a.process_incoming_nwk_frame_from(&originated, 42, Some(ORIGIN))).is_none()
    );
    assert_eq!(
        relay_a.rx_security_stats().decrypt_successes,
        1,
        "the record is authenticated before this router extends it"
    );
    assert_eq!(relay_a.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&relay_a.mac.tx_history()[0]), Some(RELAY_B));

    let from_a = recorded_frame(&relay_a, 0);
    let (header_a, aux_a, payload_a) = decrypt_recorded(&from_a);
    assert_eq!(
        header_a.src_addr, ORIGIN,
        "the record still names the device whose path it describes"
    );
    assert_eq!(header_a.dst_addr, CONCENTRATOR);
    assert_eq!(header_a.radius, 9, "the relay decrements the radius");
    assert_eq!(
        aux_a.source_address, RELAY_IEEE,
        "NWK security is hop by hop: the relay re-encrypts with its own IEEE address"
    );
    assert_eq!(
        aux_a.frame_counter, RESERVED_FLOOR,
        "and spends its own durably reserved counter"
    );
    assert_eq!(
        route_record_relays(&payload_a).as_slice(),
        [OUR_ADDR].as_slice(),
        "the first router appended itself exactly once"
    );

    // Second intermediate router.
    let mut relay_b = secured_node(DeviceType::Router, RELAY_B, DEST_IEEE);
    relay_b
        .routing
        .update_route(CONCENTRATOR, CONCENTRATOR, 1)
        .unwrap();
    assert!(
        block_on(relay_b.process_incoming_nwk_frame_from(&from_a, 42, Some(OUR_ADDR))).is_none()
    );
    assert_eq!(
        relay_b.rx_security_stats().decrypt_successes,
        1,
        "the next hop authenticates the re-encrypted command"
    );
    assert_eq!(relay_b.mac.tx_history().len(), 1);
    assert_eq!(
        tx_short_dst(&relay_b.mac.tx_history()[0]),
        Some(CONCENTRATOR)
    );

    let from_b = recorded_frame(&relay_b, 0);
    let (_, _, payload_b) = decrypt_recorded(&from_b);
    assert_eq!(
        route_record_relays(&payload_b).as_slice(),
        [OUR_ADDR, RELAY_B].as_slice(),
        "every router appears exactly once, in the order the record travelled"
    );

    // The concentrator consumes the final record into source-route state.
    #[cfg(feature = "concentrator")]
    {
        const CONCENTRATOR_IEEE: IeeeAddress = [0xD0; 8];
        let mut concentrator =
            secured_node(DeviceType::Coordinator, CONCENTRATOR, CONCENTRATOR_IEEE);
        concentrator
            .configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
                crate::routing::ConcentratorType::HighRam,
            )))
            .unwrap();
        assert!(
            block_on(concentrator.process_incoming_nwk_frame_from(&from_b, 42, Some(RELAY_B)))
                .is_none()
        );
        assert_eq!(concentrator.rx_security_stats().decrypt_successes, 1);
        assert!(
            concentrator.mac.tx_history().is_empty(),
            "the record stops at the device it was addressed to"
        );
        assert_eq!(
            concentrator.source_route_table.lookup(ORIGIN),
            Some([OUR_ADDR, RELAY_B].as_slice()),
            "the stored path is destination-nearest first"
        );
        assert_eq!(
            concentrator.routing.next_hop(ORIGIN),
            Some(RELAY_B),
            "and the routing table names that same first hop"
        );
        assert_eq!(
            concentrator.source_route_table.lookup(OUR_ADDR),
            Some([RELAY_B].as_slice()),
            "the destination-nearest intermediary gets the remaining suffix"
        );
        assert_eq!(
            concentrator.source_route_table.lookup(RELAY_B),
            Some([].as_slice()),
            "the concentrator-nearest relay is stored as a direct route"
        );
        assert_eq!(concentrator.routing.next_hop(OUR_ADDR), Some(RELAY_B));
        assert_eq!(concentrator.routing.next_hop(RELAY_B), Some(RELAY_B));
    }
}

#[test]
#[cfg(feature = "router")]
fn a_route_record_relay_failure_is_silent() {
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    relay
        .routing
        .update_route(CONCENTRATOR, NEXT_HOP, 1)
        .unwrap();
    relay.mac.set_tx_failures(1);
    let header = frame(NwkFrameType::Command, ORIGIN, CONCENTRATOR);
    let payload = [NwkCommandId::RouteRecord as u8, 0];

    assert_eq!(
        block_on(relay.relay_route_record(&header, &payload)).unwrap_err(),
        NwkStatus::RouteError
    );
    assert!(
        relay.pending_route_errors.is_empty(),
        "R22 forbids a Network Status response to a failed Route Record"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_source_routed_return_clears_only_a_cached_route_record_requirement() {
    for (concentrator_type, remains_required) in [
        (crate::routing::ConcentratorType::HighRam, false),
        (crate::routing::ConcentratorType::LowRam, true),
    ] {
        let mut relay = node(DeviceType::Router, OUR_ADDR);
        relay
            .routing
            .update_route_many_to_one(CONCENTRATOR, PEER, 1, concentrator_type)
            .unwrap();

        let mut header = frame(NwkFrameType::Data, CONCENTRATOR, FAR);
        header.frame_control.source_route = true;
        let mut relay_list = heapless::Vec::new();
        relay_list.push(OUR_ADDR).unwrap();
        header.source_route = Some(crate::frames::SourceRoute {
            relay_count: 1,
            relay_index: 0,
            relay_list,
        });

        block_on(relay.relay_frame_source_routed(&header, &[0x01], 4)).unwrap();
        assert_eq!(
            relay
                .routing
                .get_entry(CONCENTRATOR)
                .unwrap()
                .route_record_required,
            remains_required
        );
    }
}

#[test]
#[cfg(feature = "concentrator")]
fn a_route_record_longer_than_this_device_can_store_is_refused_not_truncated() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    let relays = crate::routing::MAX_SOURCE_ROUTE_RELAYS + 1;
    let mut body = [0u8; 1 + 2 * (crate::routing::MAX_SOURCE_ROUTE_RELAYS + 1)];
    body[0] = relays as u8;
    for i in 0..relays {
        body[1 + i * 2] = (i + 1) as u8;
    }
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteRecord, &body, &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, CONCENTRATOR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(concentrator.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(
        concentrator.source_route_table.lookup(PEER).is_none(),
        "a path this device cannot hold must not be stored with its tail cut off"
    );
    assert_eq!(concentrator.routing.next_hop(PEER), None);
}

// ── Source routing from a concentrator ───────────────────

#[test]
#[cfg(feature = "concentrator")]
fn a_source_routed_frame_walks_the_relay_list_from_its_last_entry() {
    // The path a Route Record established: destination-nearest first,
    // concentrator-nearest last.
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.start_concentrator(crate::routing::ConcentratorType::LowRam, 60, 5);
    concentrator
        .source_route_table
        .insert(FAR, &[NEXT_HOP, OUR_ADDR]);
    concentrator.routing.update_route(FAR, OUR_ADDR, 2).unwrap();

    block_on(concentrator.nlde_data_request(FAR, 5, &[0xAB], false, false))
        .expect("the concentrator sends over its stored path");

    assert_eq!(concentrator.mac.tx_history().len(), 1);
    assert_eq!(
        tx_short_dst(&concentrator.mac.tx_history()[0]),
        Some(OUR_ADDR),
        "the first hop is the last entry, closest to the concentrator"
    );
    let originated = recorded_frame(&concentrator, 0);
    let (header, _) = NwkHeader::parse(&originated).expect("the originated frame parses");
    let sr = header
        .source_route
        .as_ref()
        .expect("the frame carries its path");
    assert_eq!(sr.relay_count, 2);
    assert_eq!(
        sr.relay_index, 1,
        "the index names the relay that carries the frame next"
    );

    // First relay: hands it on, decrementing the index.
    let mut first = node(DeviceType::Router, OUR_ADDR);
    assert!(block_on(first.process_incoming_nwk_frame(&originated, 42)).is_none());
    assert_eq!(first.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&first.mac.tx_history()[0]), Some(NEXT_HOP));
    let at_second = recorded_frame(&first, 0);
    let (header, _) = NwkHeader::parse(&at_second).expect("the relayed frame parses");
    assert_eq!(header.radius, 4);
    assert_eq!(header.source_route.as_ref().unwrap().relay_index, 0);

    // Last relay: the list is exhausted, so the destination is next.
    let mut second = node(DeviceType::Router, NEXT_HOP);
    assert!(block_on(second.process_incoming_nwk_frame(&at_second, 42)).is_none());
    assert_eq!(second.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&second.mac.tx_history()[0]), Some(FAR));
    let at_destination = recorded_frame(&second, 0);
    let (header, _) = NwkHeader::parse(&at_destination).expect("the last hop parses");
    assert_eq!(
        header.source_route.as_ref().unwrap().relay_index,
        0,
        "the last relay leaves the index at zero for the destination hop"
    );

    // The destination delivers it instead of relaying it again.
    let mut destination = node(DeviceType::Router, FAR);
    match block_on(destination.process_incoming_nwk_frame(&at_destination, 42)) {
        Some(NwkIndication::Borrowed(data)) => {
            assert_eq!(data.src_addr, CONCENTRATOR);
            assert_eq!(data.payload, &[0xAB]);
        }
        other => panic!("expected local delivery, got {other:?}"),
    }
    assert!(destination.mac.tx_history().is_empty());
}

#[test]
#[cfg(feature = "concentrator")]
fn a_stored_path_with_no_relays_is_sent_straight_to_the_destination() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.start_concentrator(crate::routing::ConcentratorType::LowRam, 60, 5);
    // A Route Record from a direct neighbour lists no relays at all.
    concentrator.source_route_table.insert(FAR, &[]);
    concentrator.routing.update_route(FAR, FAR, 1).unwrap();

    block_on(concentrator.nlde_data_request(FAR, 5, &[0xAB], false, false))
        .expect("a neighbour needs no source route");

    assert_eq!(concentrator.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&concentrator.mac.tx_history()[0]), Some(FAR));
    let originated = recorded_frame(&concentrator, 0);
    let (header, _) = NwkHeader::parse(&originated).expect("the originated frame parses");
    assert!(
        !header.frame_control.source_route,
        "an empty path attaches no source route subframe"
    );
    assert!(header.source_route.is_none());
}

// ── Broadcast address classification ─────────────────────

#[test]
#[cfg(feature = "router")]
fn reserved_and_unassigned_destinations_are_neither_delivered_nor_relayed() {
    for dst in [0xFFF8u16, 0xFFF9, 0xFFFA, 0xFFFE] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        let mut buf = [0u8; 128];
        let len = encode(
            &frame(NwkFrameType::Data, PEER, ShortAddress(dst)),
            &[0x55],
            &mut buf,
        );

        assert!(
            block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
            "0x{dst:04X} names no device and no broadcast group"
        );
        send_scheduled_relays(&mut nwk);
        assert!(
            nwk.mac.tx_history().is_empty(),
            "0x{dst:04X} must be neither rebroadcast nor relayed"
        );
        assert!(
            !nwk.btr.is_duplicate(PEER, 7),
            "0x{dst:04X} must not enter the broadcast transaction record"
        );

        // Control: the genuine broadcast carrying the same source and
        // sequence number is still delivered and rebroadcast.
        let len = encode(
            &frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST),
            &[0x55],
            &mut buf,
        );
        assert!(matches!(
            block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)),
            Some(NwkIndication::Borrowed(_))
        ));
        send_scheduled_relays(&mut nwk);
        assert_eq!(nwk.mac.tx_history().len(), 1);
    }
}

#[test]
#[cfg(feature = "router")]
fn every_defined_broadcast_address_is_still_rebroadcast() {
    for (dst, delivered) in [
        (0xFFFFu16, true),
        (0xFFFD, true),
        (0xFFFC, true),
        (0xFFFB, false),
    ] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        let mut buf = [0u8; 128];
        let len = encode(
            &frame(NwkFrameType::Data, PEER, ShortAddress(dst)),
            &[0x55],
            &mut buf,
        );

        let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));
        send_scheduled_relays(&mut nwk);
        assert_eq!(
            indication.is_some(),
            delivered,
            "0x{dst:04X} local delivery follows the addressed device set"
        );
        assert_eq!(
            nwk.mac.tx_history().len(),
            1,
            "0x{dst:04X} is a defined broadcast and is carried further"
        );
        assert!(
            nwk.btr.is_duplicate(PEER, 7),
            "0x{dst:04X} is recorded so its duplicates are suppressed"
        );
    }
}

#[test]
fn sending_to_a_reserved_address_is_refused_instead_of_broadcast() {
    for dst in [0xFFF8u16, 0xFFF9, 0xFFFA, 0xFFFE] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        let result = block_on(nwk.nlde_data_request(ShortAddress(dst), 5, &[0x01], false, true));

        assert_eq!(
            result.err(),
            Some(NwkStatus::InvalidParameter),
            "0x{dst:04X} is not a destination this stack can send to"
        );
        assert!(nwk.mac.tx_history().is_empty());
        assert!(
            !nwk.routing.has_active_discovery(ShortAddress(dst)),
            "and it must not start a route discovery either"
        );
    }
}

// ── Route discovery startup failures ─────────────────────

#[test]
#[cfg(feature = "router")]
fn a_route_request_that_cannot_be_secured_leaves_no_discovery_behind() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    // A secured network, but this device holds no network key yet.
    nwk.nib.security_enabled = true;

    assert_eq!(
        block_on(nwk.discover_route(FAR)).err(),
        Some(NwkStatus::NoKey)
    );
    assert!(nwk.mac.tx_history().is_empty());
    assert!(
        !nwk.routing.has_active_discovery(FAR),
        "a discovery that never reached the air must not suppress the retry"
    );

    // The immediate retry is allowed, and reaches the air once the key is
    // installed.
    nwk.security.set_network_key(NETWORK_KEY, KEY_SEQ);
    nwk.nib.active_key_seq_number = KEY_SEQ;
    assert!(nwk.nib.set_frame_counter_reservation(0, RESERVED_FLOOR));
    assert!(block_on(nwk.discover_route(FAR)).is_ok());
    assert_eq!(nwk.mac.tx_history().len(), 1);
    assert!(nwk.routing.has_active_discovery(FAR));
}

#[test]
#[cfg(feature = "router")]
fn a_route_request_without_counter_space_leaves_no_discovery_behind() {
    let mut nwk = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    // A reservation with nothing left in it.
    assert!(
        nwk.nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR)
    );

    assert_eq!(
        block_on(nwk.discover_route(FAR)).err(),
        Some(NwkStatus::MaxFrmCounterReached)
    );
    assert!(nwk.mac.tx_history().is_empty());
    assert_eq!(
        nwk.nib.outgoing_frame_counter, RESERVED_FLOOR,
        "a request that is never transmitted must not burn counter space"
    );
    assert!(
        !nwk.routing.has_active_discovery(FAR),
        "and it must not leave a discovery record blocking the retry"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_transmitted_route_request_keeps_its_discovery_and_suppresses_a_retry() {
    let mut nwk = node(DeviceType::Coordinator, CONCENTRATOR);
    nwk.nib.parent_address = ShortAddress(0xFFFF);

    assert!(block_on(nwk.discover_route(FAR)).is_ok());
    assert_eq!(nwk.mac.tx_history().len(), 1);
    assert!(
        nwk.routing.has_active_discovery(FAR),
        "a request that went out is waited for"
    );

    // A data request for the same destination rides the outstanding
    // discovery instead of flooding a second one.
    assert_eq!(
        block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, true)).err(),
        Some(NwkStatus::RouteDiscoveryFailed)
    );
    assert_eq!(
        nwk.mac.tx_history().len(),
        1,
        "an outstanding discovery must not be restarted per frame"
    );
}

// ── Alternate Route Request copies ───────────────────────

#[test]
#[cfg(feature = "router")]
fn an_alternate_route_request_copy_is_judged_on_cost_not_on_the_broadcast_record() {
    const THIRD_HOP: ShortAddress = ShortAddress(0x6666);

    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 5);
    neighbour_with_cost(&mut router, THIRD_HOP, 5);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);

    // One discovery, heard through three different neighbours: same
    // originator, same NWK sequence number, same request ID. The broadcast
    // transaction record cannot tell these copies apart at all.
    let on_air = rreq_on_air(CONCENTRATOR, 0x60, 5, &many_to_one_rreq(3, 0));

    // The first copy installs the route it arrived over.
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        PEER
    );
    assert_eq!(router.mac.tx_history().len(), 3);
    assert_eq!(router.rreq_records.recorded_cost(CONCENTRATOR, 3), Some(5));

    // The same neighbor's MAC retry is not a new equal-cost path and must
    // not start another three-transmission propagation round.
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.mac.tx_history().len(),
        3,
        "same-neighbor retries are suppressed by the discovery record"
    );

    // R22 admits an equal-cost copy and updates the sender address.
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(THIRD_HOP))).is_none()
    );
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        THIRD_HOP,
        "an equal-cost copy updates the recorded sender"
    );
    assert_eq!(
        router.mac.tx_history().len(),
        6,
        "and is relayed with the required retries"
    );

    // Interleaved retries from the first equal-cost neighbor remain
    // suppressed after the alternate neighbor was accepted.
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.mac.tx_history().len(),
        6,
        "all previously accepted equal-cost senders remain deduplicated"
    );

    // A strictly cheaper copy is adopted and propagated once more — the
    // case the broadcast transaction record used to hide.
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(NEXT_HOP))).is_none()
    );
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        NEXT_HOP,
        "a strictly better path reaches the cost comparison and wins"
    );
    assert_eq!(router.mac.tx_history().len(), 9);
    assert_eq!(router.rreq_records.recorded_cost(CONCENTRATOR, 3), Some(1));

    // And a worse copy after that is still refused.
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.routing.get_entry(CONCENTRATOR).unwrap().next_hop,
        NEXT_HOP
    );
    assert_eq!(router.mac.tx_history().len(), 9);

    assert!(
        !router.btr.is_duplicate(CONCENTRATOR, 0x60),
        "route requests are deduplicated by their own record, not by the BTR"
    );
}

#[test]
#[cfg(feature = "concentrator")]
fn a_secured_route_request_forward_authenticates_at_the_next_router() {
    // The concentrator's own secured many-to-one request, produced by the
    // real transmit path.
    let mut concentrator = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    concentrator.start_concentrator(crate::routing::ConcentratorType::LowRam, 60, 5);
    block_on(concentrator.send_many_to_one_rreq()).expect("the concentrator sends its RREQ");
    let originated = recorded_frame(&concentrator, 0);
    let (originated_header, _) = NwkHeader::parse(&originated).expect("the RREQ parses");
    assert!(originated_header.frame_control.security);

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    neighbour_with_cost(&mut relay, ORIGIN, 1);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    assert!(
        block_on(relay.process_incoming_nwk_frame_from(&originated, 42, Some(ORIGIN))).is_none()
    );
    block_on(relay.process_pending_routing());
    drain_scheduled_broadcasts(&mut relay);
    assert_eq!(
        relay.rx_security_stats().decrypt_successes,
        1,
        "the request is authenticated before it is acted upon"
    );
    assert_eq!(relay.mac.tx_history().len(), 3);

    let forwarded = recorded_frame(&relay, 0);
    let (header, consumed) = NwkHeader::parse(&forwarded).expect("the forward parses");
    assert_eq!(
        header.src_addr, ORIGIN,
        "a secured forward is still the originator's broadcast"
    );
    assert_eq!(
        header.seq_number, originated_header.seq_number,
        "the originator's sequence number survives re-encryption"
    );
    assert_eq!(header.radius, originated_header.radius - 1);
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&forwarded[consumed..])
        .expect("the forward carries a fresh auxiliary header");
    assert_eq!(
        aux.source_address, RELAY_IEEE,
        "NWK security is hop by hop: the relay signs with its own IEEE address"
    );
    assert_eq!(
        aux.frame_counter, RESERVED_FLOOR,
        "and spends its own durably reserved counter"
    );

    // The next router downstream authenticates and installs its own route.
    let mut next = secured_node(DeviceType::Router, FAR, DEST_IEEE);
    neighbour_with_cost(&mut next, OUR_ADDR, 1);
    assert!(
        block_on(next.process_incoming_nwk_frame_from(&forwarded, 42, Some(OUR_ADDR))).is_none()
    );
    assert_eq!(
        next.rx_security_stats().decrypt_successes,
        1,
        "the re-secured forward decrypts at the next hop"
    );
    assert_eq!(
        next.routing
            .get_entry(ORIGIN)
            .expect("the concentrator route is installed downstream")
            .next_hop,
        OUR_ADDR,
        "the downstream route points at the relay, not at the concentrator"
    );
}

/// Two high-RAM concentrators: both learn the child's path. The mark of the
/// child does not tell them apart, so a record goes before every frame.
#[test]
#[cfg(feature = "router")]
fn every_concentrator_gets_the_route_record_of_a_child() {
    const SECOND: ShortAddress = ShortAddress(0x0C0C);
    let (mut parent, child) =
        parent_with_end_device_child(crate::routing::ConcentratorType::HighRam);
    parent
        .routing
        .update_route_many_to_one(
            SECOND,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert_eq!(relay_child_frame(&mut parent, child, 1), 1);
    parent.mac.clear_tx_history();
    let mut header = frame(NwkFrameType::Data, child, SECOND);
    header.seq_number = 2;
    let mut bytes = [0u8; 128];
    let len = encode(&header, &[2], &mut bytes);
    let _ = block_on(parent.process_incoming_nwk_frame_from(&bytes[..len], 255, Some(child)));
    let (record, command) = tx_frame(&parent.mac.tx_history()[0]);
    assert_eq!(command, NwkCommandId::RouteRecord as u8);
    assert_eq!((record.src_addr, record.dst_addr), (child, SECOND));
}

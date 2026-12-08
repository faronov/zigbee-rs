//! Link Status, unroutable unicasts, relay failures, secured relaying and
//! replay-table limits.

use super::*;

#[test]
#[cfg(feature = "router")]
fn link_status_from_an_unknown_router_creates_a_neighbour_with_its_cost() {
    // Two routers that have never met: B advertises A (incoming cost 2).
    let mut a = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut b = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
    neighbour_with_cost(&mut b, OUR_ADDR, 2);
    block_on(b.send_link_status()).expect("B sends its link status");
    let on_air = recorded_frame(&b, 0);

    assert!(block_on(a.process_incoming_nwk_frame_from(&on_air, 220, Some(NEXT_HOP))).is_none());

    let learned = a
        .neighbors
        .find_by_short(NEXT_HOP)
        .expect("R22 §3.6.3.4.2: the sender's entry is created");
    assert_eq!(learned.ieee_address, [0x44; 8]);
    assert!(learned.is_router());
    assert_eq!(learned.outgoing_cost, 2, "B's view of the link to A");
    assert_eq!(learned.incoming_cost, 1, "A's own LQI estimate");
    assert_eq!(learned.link_status_age, 0);

    // A now advertises B in its own Link Status.
    block_on(a.send_link_status()).expect("A sends its link status");
    let (_, _, payload) = decrypt_recorded(&recorded_frame(&a, 0));
    let report = crate::frames::LinkStatusReport::parse(&payload[1..]).expect("parses");
    assert_eq!(report.incoming_cost_for(NEXT_HOP), Some(1));
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_link_status_teaches_nothing() {
    let mut a = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut b = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
    neighbour_with_cost(&mut b, OUR_ADDR, 2);
    block_on(b.send_link_status()).expect("B sends its link status");
    let on_air = recorded_frame(&b, 0);

    // Claimed to have arrived through PEER: not B's one-hop report.
    let _ = block_on(a.process_incoming_nwk_frame_from(&on_air, 220, Some(PEER)));

    assert!(
        a.neighbors
            .find_by_short(NEXT_HOP)
            .is_none_or(|entry| entry.outgoing_cost == 0)
    );
}

#[test]
#[cfg(feature = "router")]
fn every_frame_from_a_neighbour_refreshes_its_lqi_and_incoming_cost() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.update_neighbor_address(PEER, [0x33; 8]);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0x01],
        &mut buf,
    );

    let _ = block_on(router.process_incoming_nwk_frame(&buf[..len], 220));
    let entry = router.neighbors.find_by_short(PEER).unwrap();
    assert_eq!(entry.lqi, 220);
    assert_eq!(entry.incoming_cost, 1);

    for _ in 0..20 {
        let _ = block_on(router.process_incoming_nwk_frame(&buf[..len], 40));
    }
    let entry = router.neighbors.find_by_short(PEER).unwrap();
    assert!(
        entry.lqi <= 50,
        "the average follows the link: {}",
        entry.lqi
    );
    assert_eq!(entry.incoming_cost, 7);
}

#[test]
#[cfg(feature = "router")]
fn a_direct_data_frame_from_a_stranger_does_not_create_a_neighbour() {
    // It may be somebody else's end device; only router evidence counts.
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut stranger = secured_node(DeviceType::EndDevice, PEER, [0x33; 8]);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0x01],
        &mut buf,
    );
    let secured = secure_as(&mut stranger, &buf[..len]);

    assert!(block_on(router.process_incoming_nwk_frame(&secured, 220)).is_some());
    assert!(router.neighbors.find_by_short(PEER).is_none());
}

#[test]
#[cfg(feature = "router")]
fn link_status_is_handled_internally_without_a_lifecycle_outcome() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.neighbors
        .add_or_update(crate::neighbor::NeighborEntry::new_from_annce(
            PEER, [0x0B; 8],
        ))
        .unwrap();
    // One entry naming us, with incoming cost 3 (R22 Figure 3-23 bits 0-2),
    // flagged as both the first and the last frame of the sender's list.
    let body = [
        0x61u8,
        (OUR_ADDR.0 & 0xFF) as u8,
        (OUR_ADDR.0 >> 8) as u8,
        0x03,
    ];
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::LinkStatus, &body, &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(
            NwkFrameType::Command,
            PEER,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        ),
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
        "the link cost update is applied inside the NWK layer"
    );
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "link maintenance is not a lifecycle outcome"
    );
    assert!(nwk.is_joined());
}

#[test]
fn a_command_outcome_never_survives_the_next_frame() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    let leave = crate::frames::LeaveCommand {
        remove_children: false,
        request: true,
        rejoin: true,
    };
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, ShortAddress(0x0000), OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    // The caller deliberately does not collect the outcome here.
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    // An unrelated data frame must clear it rather than let a stale Leave
    // be attributed to this frame.
    let mut data = [0u8; 128];
    let data_len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0x42],
        &mut data,
    );
    let indication = block_on(nwk.process_incoming_nwk_frame(&data[..data_len], 42));

    assert!(matches!(indication, Some(NwkIndication::Borrowed(_))));
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "an uncollected outcome must not leak into a later frame"
    );
}

// ── Route failure and discovery fallback ─────────────────

#[test]
#[cfg(feature = "router")]
fn unroutable_unicast_starts_one_route_discovery() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress(0x0000));
    nwk.nib.parent_address = ShortAddress(0xFFFF);

    let first = block_on(nwk.nlde_data_request(FAR, 30, &[0x01, 0x02], false, true));
    assert_eq!(first.err(), Some(NwkStatus::RouteDiscoveryFailed));

    let requests: std::vec::Vec<_> = nwk
        .mac
        .tx_history()
        .iter()
        .map(tx_frame)
        .filter(|(header, cmd)| {
            header.frame_control.frame_type == NwkFrameType::Command as u8
                && *cmd == NwkCommandId::RouteRequest as u8
        })
        .collect();
    assert_eq!(
        requests.len(),
        1,
        "one RREQ is broadcast for the missing route"
    );
    assert!(nwk.routing.has_active_discovery(FAR));

    let second = block_on(nwk.nlde_data_request(FAR, 30, &[0x03], false, true));
    assert_eq!(second.err(), Some(NwkStatus::RouteDiscoveryFailed));
    assert_eq!(
        nwk.mac.tx_history().len(),
        1,
        "an outstanding discovery must not be restarted per frame"
    );
}

#[test]
fn unroutable_unicast_without_discovery_permission_reports_the_route_error() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress(0x0000));
    nwk.nib.parent_address = ShortAddress(0xFFFF);

    let result = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, false));

    assert_eq!(result.err(), Some(NwkStatus::RouteError));
    assert!(nwk.mac.tx_history().is_empty());
    assert!(!nwk.routing.has_active_discovery(FAR));
}

#[test]
fn unroutable_unicast_does_not_consume_a_reserved_frame_counter() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress(0x0000));
    nwk.nib.parent_address = ShortAddress(0xFFFF);
    nwk.nib.security_enabled = true;
    nwk.security.set_network_key([0xAA; 16], 0);
    assert!(nwk.nib.set_frame_counter_reservation(10, 20));

    let result = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], true, false));

    assert_eq!(result.err(), Some(NwkStatus::RouteError));
    assert_eq!(
        nwk.nib.outgoing_frame_counter, 10,
        "a frame that is never transmitted must not burn counter space"
    );
}

#[test]
fn end_devices_fall_back_to_the_parent_instead_of_discovering_routes() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);

    let confirm = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, true))
        .expect("end devices always route through the parent");
    assert_eq!(confirm.status, NwkStatus::Success);
    assert_eq!(
        tx_short_dst(&nwk.mac.tx_history()[0]),
        Some(ShortAddress(0x0000))
    );
}

#[test]
#[cfg(feature = "router")]
fn relay_failure_removes_the_route_and_queues_a_network_status() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    let header = frame(NwkFrameType::Data, PEER, FAR);
    nwk.handle_relay_failure(&header, NEXT_HOP, false);

    assert_eq!(nwk.routing.next_hop(FAR), None);
    assert_eq!(nwk.pending_route_errors.len(), 1);
    assert_eq!(nwk.pending_route_errors[0].destination, PEER);
    assert_eq!(nwk.pending_route_errors[0].failed_destination, FAR);
    assert_eq!(nwk.pending_route_errors[0].next_hop, None);
}

#[test]
#[cfg(feature = "router")]
fn an_mtor_link_failure_is_reported_to_the_concentrator_via_another_router() {
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    relay
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    neighbour_with_cost(&mut relay, PEER, 1);
    relay.mac.set_tx_failures(1);
    let header = frame(NwkFrameType::Data, ORIGIN, CONCENTRATOR);

    assert_eq!(
        block_on(relay.relay_frame(&header, &[0xAA], ORIGIN)).unwrap_err(),
        NwkStatus::RouteError
    );
    assert!(relay.routing.has_failed_many_to_one(CONCENTRATOR));
    assert_eq!(relay.pending_route_errors.len(), 1);
    let pending = &relay.pending_route_errors[0];
    assert_eq!(
        pending.status_code,
        crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE
    );
    assert_eq!(pending.destination, CONCENTRATOR);
    assert_eq!(pending.failed_destination, ORIGIN);
    assert_eq!(pending.next_hop, Some(PEER));

    block_on(relay.process_pending_routing());
    assert_eq!(relay.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&relay.mac.tx_history()[0]), Some(PEER));
    let bytes = relay.mac.tx_history()[0].payload.as_slice();
    let (status_header, consumed) = NwkHeader::parse(bytes).unwrap();
    assert_eq!(status_header.dst_addr, CONCENTRATOR);
    assert_eq!(bytes[consumed], NwkCommandId::NetworkStatus as u8);
    let status = crate::frames::NetworkStatusCommand::parse(&bytes[consumed + 1..]).unwrap();
    assert_eq!(
        status.status_code,
        crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE
    );
    assert_eq!(status.destination, ORIGIN);

    assert_eq!(
        block_on(relay.nlde_data_request(CONCENTRATOR, 5, &[0x01], false, true,)).unwrap_err(),
        NwkStatus::RouteError,
        "a failed MTOR route is not automatically rediscovered"
    );
    assert_eq!(
        relay.mac.tx_history().len(),
        1,
        "no ordinary RREQ is emitted for the failed MTOR route"
    );

    relay
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            1,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert!(
        !relay.routing.has_failed_many_to_one(CONCENTRATOR),
        "a new MTOR request replaces the failed-route tombstone"
    );
    block_on(relay.nlde_data_request(CONCENTRATOR, 5, &[0x02], false, true))
        .expect("the replacement MTOR route is usable");
    assert_eq!(
        relay.mac.tx_history().len(),
        3,
        "the replacement path emits its required Route Record, then the data"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_source_route_failure_queues_status_0x0b_back_to_the_originator() {
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    relay.update_neighbor_address(CONCENTRATOR, [0xA5; 8]);
    relay.routing.update_route(CONCENTRATOR, PEER, 1).unwrap();
    relay.mac.set_tx_failures(1);

    let mut header = frame(NwkFrameType::Data, CONCENTRATOR, FAR);
    header.frame_control.source_route = true;
    let mut relay_list = heapless::Vec::new();
    relay_list.push(OUR_ADDR).unwrap();
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 1,
        relay_index: 0,
        relay_list,
    });

    assert_eq!(
        block_on(relay.relay_frame_source_routed(&header, &[0x02], 4)).unwrap_err(),
        NwkStatus::RouteError
    );
    assert_eq!(relay.pending_route_errors.len(), 1);
    assert_eq!(
        relay.pending_route_errors[0].status_code,
        crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE
    );
    assert_eq!(relay.pending_route_errors[0].destination, CONCENTRATOR);
    assert_eq!(relay.pending_route_errors[0].failed_destination, FAR);
    assert_eq!(relay.pending_route_errors[0].next_hop, None);

    block_on(relay.process_pending_routing());
    let bytes = relay.mac.tx_history()[0].payload.as_slice();
    let (status_header, consumed) = NwkHeader::parse(bytes).unwrap();
    assert_eq!(status_header.dst_addr, CONCENTRATOR);
    assert_eq!(status_header.dst_ieee, Some([0xA5; 8]));
    let status = crate::frames::NetworkStatusCommand::parse(&bytes[consumed + 1..]).unwrap();
    assert_eq!(
        status.status_code,
        crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE
    );
    assert_eq!(status.destination, FAR);
}

#[test]
#[cfg(feature = "router")]
fn an_mtor_failure_status_without_a_route_uses_a_random_router_neighbor() {
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    relay.nib.parent_address = ShortAddress::BROADCAST;
    neighbour_with_cost(&mut relay, PEER, 1);
    let header = frame(NwkFrameType::Command, ORIGIN, CONCENTRATOR);
    let status = crate::frames::NetworkStatusCommand {
        status_code: crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
        destination: FAR,
    };
    let mut body = [0u8; 4];
    let body_len = status.serialize(&mut body);
    let mut payload = [0u8; 5];
    payload[0] = NwkCommandId::NetworkStatus as u8;
    payload[1..1 + body_len].copy_from_slice(&body[..body_len]);

    block_on(relay.relay_frame(&header, &payload[..1 + body_len], NEXT_HOP)).unwrap();

    assert_eq!(relay.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&relay.mac.tx_history()[0]), Some(PEER));
}

#[test]
#[cfg(feature = "concentrator")]
fn source_route_statuses_invalidate_cached_return_paths() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);

    for status_code in [
        crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE,
        crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
    ] {
        concentrator.source_route_table.insert(FAR, &[PEER]);
        concentrator.routing.update_route(FAR, PEER, 1).unwrap();
        let status = crate::frames::NetworkStatusCommand {
            status_code,
            destination: FAR,
        };
        let mut payload = [0u8; 4];
        let len = status.serialize(&mut payload);

        concentrator.handle_network_status(PEER, &payload[..len]);

        assert!(concentrator.source_route_table.lookup(FAR).is_none());
        assert!(concentrator.routing.get_entry(FAR).is_none());
    }
}

#[test]
#[cfg(feature = "router")]
fn expired_route_discoveries_allow_a_retry() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress(0x0000));
    nwk.nib.parent_address = ShortAddress(0xFFFF);
    assert!(block_on(nwk.discover_route(FAR)).is_ok());
    assert!(nwk.routing.has_active_discovery(FAR));

    block_on(
        nwk.mac
            .delay_micros(crate::routing::ROUTE_DISCOVERY_TIMEOUT_US + 1),
    );
    nwk.tick_router_maintenance(1);

    assert!(
        !nwk.routing.has_active_discovery(FAR),
        "a discovery that never produced a reply must be retryable"
    );
}

#[test]
#[cfg(not(feature = "router"))]
fn builds_without_the_router_feature_do_not_forward_traffic() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x01], &mut buf);

    assert!(!nwk.can_route());
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(
        nwk.mac.tx_history().is_empty(),
        "routing tables have zero capacity without the router feature, so \
         forwarding must be refused instead of storming the network"
    );
}

#[test]
#[cfg(not(feature = "router"))]
fn builds_without_the_router_feature_report_route_errors_instead_of_discovering() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress(0x0000));
    nwk.nib.parent_address = ShortAddress(0xFFFF);

    let result = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, true));

    assert_eq!(result.err(), Some(NwkStatus::RouteError));
    assert_eq!(
        block_on(nwk.discover_route(FAR)).err(),
        Some(NwkStatus::InvalidRequest)
    );
    assert!(nwk.mac.tx_history().is_empty());
}

// ── Secured relay (hop-by-hop NWK security) ──────────────

#[test]
#[cfg(feature = "router")]
fn a_secured_unicast_relay_is_rebuilt_and_re_encrypted_for_the_next_hop() {
    let on_air = secured_frame_on_air(FAR, &[0xDE, 0xAD, 0xBE, 0xEF]);
    let (origin_header, _) = NwkHeader::parse(&on_air).expect("originator frame parses");

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());

    assert_eq!(
        relay.rx_security_stats().decrypt_successes,
        1,
        "a relay authenticates the frame before forwarding it"
    );
    assert_eq!(relay.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&relay.mac.tx_history()[0]), Some(NEXT_HOP));
    let relayed = recorded_frame(&relay, 0);
    let (relayed_header, consumed) = NwkHeader::parse(&relayed).expect("relayed frame parses");

    // Everything but the radius is preserved end to end.
    assert_eq!(relayed_header.dst_addr, FAR);
    assert_eq!(
        relayed_header.src_addr, ORIGIN,
        "the relay preserves the originator"
    );
    assert_eq!(
        relayed_header.seq_number, origin_header.seq_number,
        "the relay preserves the NWK sequence number"
    );
    assert_eq!(relayed_header.radius, origin_header.radius - 1);
    assert!(relayed_header.frame_control.security);

    // The relay owns the security applied to its own transmission.
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&relayed[consumed..])
        .expect("the relay writes its own auxiliary header");
    assert_eq!(
        aux.source_address, RELAY_IEEE,
        "the auxiliary header carries the relaying device's IEEE address"
    );
    assert_eq!(
        aux.frame_counter, RESERVED_FLOOR,
        "the relay allocates a fresh counter from its durable reservation"
    );
    assert_eq!(relay.nib.outgoing_frame_counter, RESERVED_FLOOR + 1);
    assert_ne!(
        &relayed[consumed..],
        &on_air[consumed..],
        "the original ciphertext and MIC must never be copied through"
    );

    // The next hop authenticates and decrypts what the relay produced.
    let mut destination = secured_node(DeviceType::Router, FAR, DEST_IEEE);
    match block_on(destination.process_incoming_nwk_frame(&relayed, 42)) {
        Some(NwkIndication::Owned(data)) => {
            assert_eq!(data.payload.as_slice(), &[0xDE, 0xAD, 0xBE, 0xEF]);
            assert_eq!(data.src_addr, ORIGIN);
            assert!(data.security_use);
        }
        other => panic!("the relayed frame must authenticate at the next hop, got {other:?}"),
    }
    assert_eq!(destination.rx_security_stats().decrypt_failures, 0);
}

#[test]
#[cfg(feature = "router")]
fn mutating_a_secured_header_without_re_encrypting_fails_at_the_next_hop() {
    // This is the copy-through relay the shared frame builder replaces:
    // the NWK header is CCM* additional authenticated data, so editing the
    // radius in place while keeping the original ciphertext and MIC breaks
    // authentication at the very next hop.
    let mut on_air = secured_frame_on_air(FAR, &[0x33, 0x44]);
    const RADIUS_OFFSET: usize = 6;
    on_air[RADIUS_OFFSET] -= 1;

    let mut destination = secured_node(DeviceType::Router, FAR, DEST_IEEE);
    assert!(block_on(destination.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(destination.rx_security_stats().decrypt_failures, 1);
}

#[test]
#[cfg(feature = "router")]
fn a_secured_broadcast_is_authenticated_once_then_rebroadcast_and_delivered() {
    let on_air = secured_frame_on_air(ShortAddress::BROADCAST, &[0x5A, 0xA5]);

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );

    match block_on(relay.process_incoming_nwk_frame(&on_air, 42)) {
        Some(NwkIndication::Owned(data)) => {
            assert_eq!(
                data.payload.as_slice(),
                &[0x5A, 0xA5],
                "the local copy is plaintext"
            );
            assert!(data.security_use);
        }
        other => panic!("expected local delivery of the broadcast, got {other:?}"),
    }
    send_scheduled_relays(&mut relay);
    assert_eq!(
        relay.rx_security_stats().decrypt_successes,
        1,
        "one authentication covers both the rebroadcast and the local copy"
    );
    assert_eq!(
        relay.mac.tx_history().len(),
        1,
        "the broadcast is rebroadcast exactly once"
    );
    assert_eq!(
        tx_short_dst(&relay.mac.tx_history()[0]),
        Some(ShortAddress::BROADCAST)
    );

    let rebroadcast = recorded_frame(&relay, 0);
    let (header, consumed) = NwkHeader::parse(&rebroadcast).expect("rebroadcast parses");
    assert_eq!(header.radius, 4);
    assert_eq!(header.src_addr, ORIGIN);
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&rebroadcast[consumed..])
        .expect("the rebroadcast carries a fresh auxiliary header");
    assert_eq!(aux.source_address, RELAY_IEEE);
    assert_eq!(aux.frame_counter, RESERVED_FLOOR);

    // A neighbour of the relay authenticates the rebroadcast.
    let mut listener = secured_node(DeviceType::Router, ShortAddress(0x6666), DEST_IEEE);
    match block_on(listener.process_incoming_nwk_frame(&rebroadcast, 42)) {
        Some(NwkIndication::Owned(data)) => {
            assert_eq!(data.payload.as_slice(), &[0x5A, 0xA5]);
            assert_eq!(data.src_addr, ORIGIN);
        }
        other => panic!("the rebroadcast must authenticate at the next hop, got {other:?}"),
    }

    // The incoming counter was committed, so the very same frame is now a
    // replay — and nothing further goes on air.
    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    send_scheduled_relays(&mut relay);
    assert_eq!(relay.rx_security_stats().replay_rejections, 1);
    assert_eq!(relay.mac.tx_history().len(), 1);
}

#[test]
#[cfg(feature = "router")]
fn a_router_evicts_only_stale_floors_of_non_parent_non_child_sources() {
    let on_air = secured_frame_on_air(ShortAddress::BROADCAST, &[0x5A, 0xA5]);
    let mut router = secured_node(DeviceType::Router, ShortAddress(0x6666), DEST_IEEE);
    fill_replay_table(&mut router);
    for (short, ieee, relationship) in [
        (0x0001, [1u8; 8], crate::neighbor::Relationship::Parent),
        (0x0002, [2u8; 8], crate::neighbor::Relationship::Child),
    ] {
        let mut entry = crate::neighbor::NeighborEntry::new_from_annce(ShortAddress(short), ieee);
        entry.relationship = relationship;
        entry.active = true;
        router.neighbors.add_or_update(entry).unwrap();
    }
    // The parent and child have been silent for hours; every other
    // source was heard just now.
    router.tick_router_maintenance(u16::MAX);
    for i in 2..crate::security::MAX_FRAME_COUNTER_ENTRIES {
        assert!(
            router
                .security
                .commit_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ, 101)
        );
    }

    // Nothing is evictable: the new source is refused as table-full, not
    // as a replay, and the protected floors survive.
    assert!(block_on(router.process_incoming_nwk_frame(&on_air, 42)).is_none());
    let stats = router.rx_security_stats();
    assert_eq!(stats.replay_table_full, 1);
    assert_eq!(stats.replay_rejections, 0);
    assert_eq!(stats.decrypt_successes, 0);
    assert!(router.security.has_frame_counter_for_key(&[1; 8], KEY_SEQ));
    assert!(router.security.has_frame_counter_for_key(&[2; 8], KEY_SEQ));

    // After the stale timeout the other sources become evictable and the
    // newcomer is admitted, still without touching the parent or child.
    router.tick_router_maintenance(crate::security::DEFAULT_REPLAY_STALE_SECS);
    assert!(block_on(router.process_incoming_nwk_frame(&on_air, 42)).is_some());
    assert_eq!(router.rx_security_stats().decrypt_successes, 1);
    assert!(
        router
            .security
            .has_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ)
    );
    assert!(router.security.has_frame_counter_for_key(&[1; 8], KEY_SEQ));
    assert!(router.security.has_frame_counter_for_key(&[2; 8], KEY_SEQ));

    // The newcomer's floor is now authoritative: the same frame replays.
    assert!(block_on(router.process_incoming_nwk_frame(&on_air, 42)).is_none());
    let stats = router.rx_security_stats();
    assert_eq!(stats.replay_rejections, 1);
    assert_eq!(stats.replay_table_full, 1);
}

#[test]
#[cfg(not(feature = "router"))]
fn an_end_device_refuses_a_new_source_when_its_replay_table_is_full() {
    const DEVICE: ShortAddress = ShortAddress(0x6666);
    let mut origin = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    block_on(origin.nlde_data_request(DEVICE, 5, &[0x5A, 0xA5], true, false))
        .expect("the originator secures and sends the frame");
    let on_air = recorded_frame(&origin, 0);
    let mut device = secured_node(DeviceType::EndDevice, DEVICE, [0xC0; 8]);
    fill_replay_table(&mut device);
    device.tick_end_device_maintenance(u16::MAX);

    assert!(block_on(device.process_incoming_nwk_frame(&on_air, 42)).is_none());
    let stats = device.rx_security_stats();
    assert_eq!(stats.replay_table_full, 1);
    assert_eq!(stats.replay_rejections, 0);
    for i in 0..crate::security::MAX_FRAME_COUNTER_ENTRIES {
        assert!(
            !device
                .security
                .check_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ, 100)
        );
    }
}

#[test]
#[cfg(not(feature = "router"))]
fn an_end_device_admits_its_parent_into_a_full_replay_table() {
    let (mut device, on_air) = end_device_with_parent(ORIGIN_IEEE);
    fill_replay_table(&mut device);

    assert!(block_on(device.process_incoming_nwk_frame(&on_air, 42)).is_some());
    let stats = device.rx_security_stats();
    assert_eq!(stats.decrypt_successes, 1);
    assert_eq!(stats.replay_table_full, 0);
    // The earliest-admitted other floor made room; the rest survive.
    assert!(!device.security.has_frame_counter_for_key(&[1; 8], KEY_SEQ));
    for i in 1..crate::security::MAX_FRAME_COUNTER_ENTRIES {
        assert!(
            device
                .security
                .has_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ)
        );
    }
    // The parent's floor is authoritative: the same frame now replays.
    assert!(block_on(device.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(device.rx_security_stats().replay_rejections, 1);
}

#[test]
#[cfg(not(feature = "router"))]
fn an_end_device_keeps_the_parent_slot_from_other_senders() {
    let (mut device, on_air) = end_device_with_parent([0xAB; 8]);
    for i in 0..crate::security::MAX_FRAME_COUNTER_ENTRIES - 1 {
        assert!(
            device
                .security
                .commit_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ, 100)
        );
    }

    // ORIGIN is not the parent, and only the parent's slot is left.
    assert!(block_on(device.process_incoming_nwk_frame(&on_air, 42)).is_none());
    let stats = device.rx_security_stats();
    assert_eq!(stats.replay_table_full, 1);
    assert_eq!(stats.replay_rejections, 0);
    assert_eq!(stats.decrypt_successes, 0);
    assert!(
        !device
            .security
            .has_frame_counter_for_key(&ORIGIN_IEEE, KEY_SEQ)
    );
    for i in 0..crate::security::MAX_FRAME_COUNTER_ENTRIES - 1 {
        assert!(
            device
                .security
                .has_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ)
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn a_late_secured_rebroadcast_without_origin_ieee_is_not_an_address_conflict() {
    let on_air = secured_frame_on_air(ShortAddress::BROADCAST, &[0x5A, 0xA5]);
    let (origin_header, _) = NwkHeader::parse(&on_air).expect("originated frame parses");
    assert_eq!(origin_header.src_addr, ORIGIN);
    assert_eq!(
        origin_header.src_ieee, None,
        "ordinary originated data carries no explicit NWK source IEEE"
    );

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    let _ = block_on(relay.process_incoming_nwk_frame(&on_air, 42));
    send_scheduled_relays(&mut relay);
    let rebroadcast = recorded_frame(&relay, 0);
    let (relayed_header, consumed) = NwkHeader::parse(&rebroadcast).expect("rebroadcast parses");
    assert_eq!(relayed_header.src_addr, ORIGIN);
    assert_eq!(relayed_header.src_ieee, None);
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&rebroadcast[consumed..])
        .expect("rebroadcast carries relay security");
    assert_eq!(
        aux.source_address, RELAY_IEEE,
        "the hop security identity is the relay, not the NWK originator"
    );

    let mut origin = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    block_on(
        origin
            .mac_mut()
            .delay_micros(crate::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1),
    );
    assert!(
        block_on(origin.process_incoming_nwk_frame_from(&rebroadcast, 42, Some(OUR_ADDR),))
            .is_none()
    );
    assert_eq!(
        origin.take_command_outcome(),
        None,
        "a relay's auxiliary IEEE is not source-address conflict evidence"
    );
    assert_eq!(
        origin.nib().network_address,
        ORIGIN,
        "the legitimate rebroadcast cannot move the local address"
    );
}

#[test]
#[cfg(feature = "router")]
fn an_explicit_different_origin_ieee_still_reports_a_self_address_conflict() {
    let mut impostor = secured_node(DeviceType::Router, ORIGIN, DEST_IEEE);
    let mut header = frame(NwkFrameType::Data, ORIGIN, ShortAddress::BROADCAST);
    header.frame_control.security = true;
    header.frame_control.src_ieee_present = true;
    header.src_ieee = Some(DEST_IEEE);
    let mut frame_bytes = [0u8; 128];
    let frame_len = impostor
        .build_nwk_frame(&header, &[0xC1, 0xA4], &mut frame_bytes)
        .expect("the conflicting originated frame builds");

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    let _ = block_on(relay.process_incoming_nwk_frame(&frame_bytes[..frame_len], 42));
    send_scheduled_relays(&mut relay);
    let rebroadcast = recorded_frame(&relay, 0);
    let (relayed_header, consumed) = NwkHeader::parse(&rebroadcast).expect("rebroadcast parses");
    assert_eq!(relayed_header.src_addr, ORIGIN);
    assert_eq!(relayed_header.src_ieee, Some(DEST_IEEE));
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&rebroadcast[consumed..])
        .expect("rebroadcast carries relay security");
    assert_eq!(aux.source_address, RELAY_IEEE);

    let mut local = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    assert!(
        block_on(local.process_incoming_nwk_frame_from(&rebroadcast, 42, Some(OUR_ADDR),))
            .is_none()
    );
    assert_eq!(
        local.take_command_outcome(),
        Some(NwkCommandOutcome::AddressConflict {
            previous: ORIGIN,
            resolution: crate::conflict::AddressConflictResolution::NewLocalAddress,
        }),
        "an authenticated explicit NWK origin identity retains conflict detection"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_forged_relay_neither_commits_the_replay_counter_nor_reaches_the_next_hop() {
    let mut on_air = secured_frame_on_air(FAR, &[0x11, 0x22]);
    let mic_byte = on_air.len() - 1;
    on_air[mic_byte] ^= 0xFF;

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(relay.rx_security_stats().decrypt_failures, 1);
    assert!(
        relay.mac.tx_history().is_empty(),
        "a frame that fails its MIC must never be relayed"
    );

    // The rejected frame must not have advanced the replay window: the
    // genuine frame carrying the same counter still authenticates.
    on_air[mic_byte] ^= 0xFF;
    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(relay.rx_security_stats().decrypt_successes, 1);
    assert_eq!(relay.rx_security_stats().replay_rejections, 0);
    assert_eq!(
        relay.mac.tx_history().len(),
        1,
        "the genuine frame is relayed"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_secured_relay_without_counter_space_is_refused_instead_of_malformed() {
    let on_air = secured_frame_on_air(FAR, &[0x01, 0x02]);
    let (header, _) = NwkHeader::parse(&on_air).expect("originator frame parses");

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    // The durable reservation is already spent: no counter may be issued.
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR)
    );
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert!(
        relay.mac.tx_history().is_empty(),
        "a relay that cannot be secured must not go on air"
    );
    assert_eq!(
        block_on(relay.relay_frame(&header, &[0x01, 0x02], header.src_addr)).unwrap_err(),
        NwkStatus::MaxFrmCounterReached,
    );
}

#[test]
#[cfg(feature = "router")]
fn a_router_without_the_network_key_cannot_relay_secured_traffic() {
    let on_air = secured_frame_on_air(FAR, &[0x01, 0x02]);

    let mut relay = node(DeviceType::Router, OUR_ADDR);
    relay.nib.ieee_address = RELAY_IEEE;
    relay.nib.security_enabled = true;
    relay.routing.update_route(FAR, NEXT_HOP, 1).unwrap();

    assert!(block_on(relay.process_incoming_nwk_frame(&on_air, 42)).is_none());
    assert_eq!(relay.rx_security_stats().missing_keys, 1);
    assert!(
        relay.mac.tx_history().is_empty(),
        "an unauthenticated frame must not be forwarded"
    );
}

#[test]
#[cfg(feature = "router")]
fn secured_non_parent_traffic_does_not_clear_the_provisional_parent_gate() {
    let on_air = secured_frame_on_air(OUR_ADDR, &[0x01, 0x02]);
    let mut device = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    device.nib.parent_address = PEER;
    device.nib.parent_link_provisional = true;
    device.update_neighbor_address(ORIGIN, ORIGIN_IEEE);

    let _ = block_on(device.process_incoming_nwk_frame(&on_air, 42));
    assert!(device.nib.parent_link_provisional);
}

#[test]
#[cfg(feature = "router")]
fn secured_selected_parent_traffic_clears_the_provisional_parent_gate() {
    let on_air = secured_frame_on_air(OUR_ADDR, &[0x01, 0x02]);
    let mut device = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    device.nib.parent_address = ORIGIN;
    device.nib.parent_link_provisional = true;
    device.update_neighbor_address(ORIGIN, ORIGIN_IEEE);

    let _ = block_on(device.process_incoming_nwk_frame(&on_air, 42));
    assert!(!device.nib.parent_link_provisional);
}

/// The parent added at association with an unknown IEEE address (the MAC
/// reported no coordinator extended address) is learned from its first
/// secured frame: the gate clears and the IEEE is the frame's security
/// source, not 00…00.
#[test]
#[cfg(feature = "router")]
fn a_parent_of_unknown_ieee_proves_itself_and_is_learned() {
    let on_air = secured_frame_on_air(OUR_ADDR, &[0x01, 0x02]);
    let mut device = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    device.nib.parent_address = ORIGIN;
    device.nib.parent_link_provisional = true;
    device.update_neighbor_address(ORIGIN, [0; 8]);
    assert_eq!(device.find_ieee_by_short(ORIGIN), None, "00…00 is unknown");

    let _ = block_on(device.process_incoming_nwk_frame(&on_air, 42));
    assert!(!device.nib.parent_link_provisional);
    assert_eq!(device.find_ieee_by_short(ORIGIN), Some(ORIGIN_IEEE));
}

#[test]
#[cfg(feature = "router")]
fn a_neighbour_of_unknown_ieee_defers_to_the_address_map() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.update_neighbor_address(PEER, [0xFF; 8]);
    assert_eq!(nwk.find_ieee_by_short(PEER), None);
    nwk.note_announced_address(PEER, [0x33; 8]);
    assert_eq!(nwk.find_ieee_by_short(PEER), Some([0x33; 8]));
}

#[test]
#[cfg(feature = "router")]
fn unsecured_commands_are_not_relayed_on_a_secured_network() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.security_enabled = true;
    nwk.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    let leave = crate::frames::LeaveCommand {
        remove_children: true,
        request: true,
        rejoin: false,
    };
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, FAR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(
        nwk.mac.tx_history().is_empty(),
        "a forged unsecured command must not be carried further into the network"
    );
}

#[test]
#[cfg(feature = "router")]
fn an_unsecured_broadcast_is_dropped_on_a_secured_network_without_poisoning_the_btr() {
    let genuine = secured_frame_on_air(ShortAddress::BROADCAST, &[0x5A, 0xA5]);
    let (genuine_header, _) = NwkHeader::parse(&genuine).expect("originator frame parses");

    let mut relay = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        relay
            .nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );

    // A forged, unsecured copy of the same broadcast: same originator,
    // same sequence number, so accepting it would both launder it into
    // the network and suppress the genuine frame that follows.
    let mut forged = frame(NwkFrameType::Data, ORIGIN, ShortAddress::BROADCAST);
    forged.seq_number = genuine_header.seq_number;
    forged.radius = genuine_header.radius;
    let mut buf = [0u8; 128];
    let len = encode(&forged, &[0xDE, 0xAD], &mut buf);

    assert!(
        block_on(relay.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
        "an unsecured broadcast is not delivered on a secured network"
    );
    send_scheduled_relays(&mut relay);
    assert!(
        relay.mac.tx_history().is_empty(),
        "an unsecured broadcast must never be rebroadcast"
    );
    assert_eq!(
        relay.rx_security_stats().secured_frames,
        0,
        "the forged frame never reached the CCM* path"
    );

    // The genuine secured broadcast still works: it is delivered locally,
    // rebroadcast once, and it is the first frame to spend the durable
    // outgoing counter reservation — the forged one burned nothing.
    match block_on(relay.process_incoming_nwk_frame(&genuine, 42)) {
        Some(NwkIndication::Owned(data)) => {
            assert_eq!(data.payload.as_slice(), &[0x5A, 0xA5]);
            assert!(data.security_use);
        }
        other => panic!("expected local delivery of the secured broadcast, got {other:?}"),
    }
    send_scheduled_relays(&mut relay);
    assert_eq!(
        relay.mac.tx_history().len(),
        1,
        "the genuine broadcast is rebroadcast exactly once"
    );
    let rebroadcast = recorded_frame(&relay, 0);
    let (header, consumed) = NwkHeader::parse(&rebroadcast).expect("rebroadcast parses");
    assert_eq!(header.src_addr, ORIGIN);
    assert_eq!(header.seq_number, genuine_header.seq_number);
    let (aux, _) = crate::security::NwkSecurityHeader::parse(&rebroadcast[consumed..])
        .expect("the rebroadcast carries a fresh auxiliary header");
    assert_eq!(
        aux.frame_counter, RESERVED_FLOOR,
        "no outgoing frame counter was spent on the forged broadcast"
    );
}

#[test]
fn a_node_holding_the_network_key_drops_every_unsecured_data_frame() {
    // Once a network key is active on a network with NWK security, an
    // unsecured NWK data frame is discarded — unicast and broadcast
    // alike, whatever APS frame type or APS security it carries — and is
    // neither delivered nor relayed. Covered for end devices and, with
    // the `router` feature, routers.
    let roles: &[DeviceType] = if cfg!(feature = "router") {
        &[DeviceType::EndDevice, DeviceType::Router]
    } else {
        &[DeviceType::EndDevice]
    };
    for &device_type in roles {
        let mut nwk = secured_node(device_type, OUR_ADDR, RELAY_IEEE);
        for (dst, aps) in [
            (OUR_ADDR, &[0x00, 0x02][..]),             // APS data
            (OUR_ADDR, &[0x01, 0x05][..]),             // APS command
            (OUR_ADDR, &[0x21, 0x05][..]),             // APS-secured APS command
            (ShortAddress(0x3333), &[0x00, 0x02][..]), // unicast for another node
            (ShortAddress(0xFFFF), &[0x01, 0x05][..]), // broadcast APS command
        ] {
            let mut buf = [0u8; 128];
            let len = encode(&frame(NwkFrameType::Data, PEER, dst), aps, &mut buf);
            assert!(
                block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
                "{device_type:?} accepted unsecured data {aps:02X?} to 0x{:04X}",
                dst.0
            );
        }
        assert!(
            nwk.mac.tx_history().is_empty(),
            "{device_type:?} relayed or answered an unsecured data frame"
        );
    }
}

#[test]
fn before_a_network_key_only_an_unsecured_aps_command_unicast_is_admitted() {
    // Without an active network key the only unsecured NWK data a device
    // with NWK security enabled accepts is a unicast APS command (the
    // pre-key Transport-Key); APS enforces the per-command policy.
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.nib.security_enabled = true;
    assert!(nwk.security.active_key().is_none());

    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0x21, 0x05],
        &mut buf,
    );
    match block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)) {
        Some(NwkIndication::Borrowed(data)) => {
            assert_eq!(data.payload, &[0x21, 0x05]);
            assert!(!data.security_use);
        }
        other => panic!("expected the pre-key APS command, got {other:?}"),
    }

    for (dst, aps) in [
        (OUR_ADDR, &[0x00, 0x02][..]),             // APS data
        (OUR_ADDR, &[0x02][..]),                   // APS ACK
        (OUR_ADDR, &[][..]),                       // empty APDU
        (ShortAddress(0xFFFF), &[0x01, 0x05][..]), // broadcast command
    ] {
        let len = encode(&frame(NwkFrameType::Data, PEER, dst), aps, &mut buf);
        assert!(
            block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
            "pre-key node accepted unsecured {aps:02X?} to 0x{:04X}",
            dst.0
        );
    }
}

#[test]
fn unsecured_data_is_still_delivered_when_nwk_security_is_disabled() {
    // nwkSecurityLevel = 0 networks (and the window in which a joining or
    // Trust-Center-rejoining device has NWK security disabled) still
    // receive unsecured data unchanged.
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    assert!(!nwk.nib.security_enabled);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0x00, 0x02],
        &mut buf,
    );
    match block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)) {
        Some(NwkIndication::Borrowed(data)) => {
            assert_eq!(data.payload, &[0x00, 0x02]);
            assert!(!data.security_use);
        }
        other => panic!("expected local delivery on an unsecured network, got {other:?}"),
    }
}

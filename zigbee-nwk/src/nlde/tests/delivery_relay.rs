//! Many-to-one routes, local delivery, unicast relay and broadcast
//! scheduling.

use super::*;

#[test]
#[cfg(feature = "concentrator")]
fn concentrator_options_and_mtor_destinations_match_r22() {
    assert_eq!(
        crate::routing::ConcentratorType::HighRam.rreq_options(),
        0x08
    );
    assert_eq!(
        crate::routing::ConcentratorType::LowRam.rreq_options(),
        0x10
    );
    assert_eq!(
        crate::routing::ConcentratorType::from_rreq_options(0x08),
        Some(crate::routing::ConcentratorType::HighRam)
    );
    assert_eq!(
        crate::routing::ConcentratorType::from_rreq_options(0x10),
        Some(crate::routing::ConcentratorType::LowRam)
    );
    assert_eq!(
        crate::routing::ConcentratorType::from_rreq_options(0x18),
        None,
        "many-to-one value three is reserved"
    );

    for (concentrator_type, expected_options) in [
        (crate::routing::ConcentratorType::HighRam, 0x08),
        (crate::routing::ConcentratorType::LowRam, 0x10),
    ] {
        let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
        concentrator.start_concentrator(concentrator_type, 0, 5);
        block_on(concentrator.process_pending_routing());

        assert_eq!(
            concentrator.mac.tx_history().len(),
            1,
            "an originated MTOR request is transmitted once"
        );
        assert_eq!(
            tx_short_dst(&concentrator.mac.tx_history()[0]),
            Some(ShortAddress::BROADCAST)
        );
        let (header, rreq) = parse_rreq(concentrator.mac.tx_history()[0].payload.as_slice());
        assert_eq!(header.dst_addr, ShortAddress(0xFFFC));
        assert_eq!(rreq.dst_addr, ShortAddress(0xFFFC));
        assert_eq!(rreq.command_options, expected_options);

        concentrator.tick_router_maintenance(1);
        block_on(concentrator.process_pending_routing());
        assert_eq!(
            concentrator.mac.tx_history().len(),
            1,
            "discovery time zero is startup/explicit only"
        );
    }
}

#[test]
#[cfg(feature = "concentrator")]
fn startup_mtor_remains_pending_until_the_concentrator_is_joined() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.joined = false;
    concentrator.start_concentrator(crate::routing::ConcentratorType::HighRam, 0, 5);

    block_on(concentrator.process_pending_routing());
    assert!(concentrator.mac.tx_history().is_empty());

    concentrator.joined = true;
    block_on(concentrator.process_pending_routing());
    assert_eq!(concentrator.mac.tx_history().len(), 1);
}

#[test]
#[cfg(feature = "router")]
fn mtor_uses_the_worse_of_incoming_and_outgoing_link_costs() {
    for (outgoing_cost, lqi, expected_link_cost) in [(5, 180, 5), (2, 75, 5), (1, 220, 1)] {
        let mut router = node(DeviceType::Router, OUR_ADDR);
        neighbour_with_cost(&mut router, CONCENTRATOR, outgoing_cost);
        let on_air = rreq_on_air(CONCENTRATOR, 0x31, 5, &many_to_one_rreq(4, 3));

        assert!(
            block_on(router.process_incoming_nwk_frame_from(&on_air, lqi, Some(CONCENTRATOR),))
                .is_none()
        );
        assert_eq!(
            router
                .routing
                .get_entry(CONCENTRATOR)
                .expect("the MTOR route is installed")
                .path_cost,
            3 + expected_link_cost
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn mtor_without_link_status_yet_uses_the_incoming_link_estimate() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.update_neighbor_address(CONCENTRATOR, [0xC0; 8]);
    let neighbor = router.neighbors.find_by_short_mut(CONCENTRATOR).unwrap();
    neighbor.device_type = crate::neighbor::NeighborDeviceType::Router;
    neighbor.outgoing_cost = 0;
    // LQI 120 → incoming link cost 3.
    let on_air = rreq_on_air(CONCENTRATOR, 0x32, 5, &many_to_one_rreq(5, 0));

    assert!(
        block_on(router.process_incoming_nwk_frame_from(&on_air, 120, Some(CONCENTRATOR),))
            .is_none()
    );
    let route = router
        .routing
        .get_entry(CONCENTRATOR)
        .expect("the many-to-one route is installed");
    assert_eq!(route.next_hop, CONCENTRATOR);
    assert_eq!(route.path_cost, 3);
    assert_eq!(router.pending_rreq_forwards.len(), 1);
}

#[test]
#[cfg(feature = "router")]
fn mtor_from_an_unknown_relaying_router_teaches_a_neighbour_and_a_route() {
    // The concentrator is two hops away; NEXT_HOP rebroadcasts its MTORR
    // and has never been heard before.
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut rebroadcaster = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
    let on_air = rreq_on_air(CONCENTRATOR, 0x32, 5, &many_to_one_rreq(5, 2));
    let secured = secure_as(&mut rebroadcaster, &on_air);

    assert!(
        block_on(router.process_incoming_nwk_frame_from(&secured, 220, Some(NEXT_HOP))).is_none()
    );

    let neighbor = router
        .neighbors
        .find_by_short(NEXT_HOP)
        .expect("an authenticated relaying router becomes a neighbour");
    assert_eq!(neighbor.ieee_address, [0x44; 8]);
    assert!(neighbor.is_router());
    assert_eq!(neighbor.incoming_cost, 1);
    let route = router
        .routing
        .get_entry(CONCENTRATOR)
        .expect("the many-to-one route is installed");
    assert_eq!(route.next_hop, NEXT_HOP);
    assert_eq!(route.path_cost, 3);
    assert!(
        router.neighbors.find_by_short(CONCENTRATOR).is_none(),
        "the concentrator itself is not one hop away"
    );
}

#[test]
#[cfg(feature = "router")]
fn reserved_or_malformed_mtor_requests_are_not_installed_or_forwarded() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, CONCENTRATOR, 1);

    let mut reserved = many_to_one_rreq(6, 0);
    reserved.command_options = 0x18;
    let reserved = rreq_on_air(CONCENTRATOR, 0x33, 5, &reserved);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&reserved, 255, Some(CONCENTRATOR),))
            .is_none()
    );

    let mut malformed = many_to_one_rreq(7, 0);
    malformed.dst_addr = CONCENTRATOR;
    let malformed = rreq_on_air(CONCENTRATOR, 0x34, 5, &malformed);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&malformed, 255, Some(CONCENTRATOR),))
            .is_none()
    );

    assert!(router.routing.get_entry(CONCENTRATOR).is_none());
    assert!(router.pending_rreq_forwards.is_empty());
}

#[test]
#[cfg(feature = "router")]
fn a_full_routing_table_prevents_mtor_propagation() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    for index in 0..crate::routing::MAX_ROUTES {
        router
            .routing
            .update_route(ShortAddress(0x1000 + index as u16), NEXT_HOP, index as u8)
            .unwrap();
    }
    neighbour_with_cost(&mut router, CONCENTRATOR, 1);
    let on_air = rreq_on_air(CONCENTRATOR, 0x35, 5, &many_to_one_rreq(8, 0));

    assert!(
        block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(CONCENTRATOR),))
            .is_none()
    );
    assert!(router.routing.get_entry(CONCENTRATOR).is_none());
    assert!(
        router.pending_rreq_forwards.is_empty(),
        "a request without routing-table state must not be propagated"
    );
    assert_eq!(
        router.rreq_records.recorded_cost(CONCENTRATOR, 8),
        None,
        "routing capacity requires both the discovery record and route entry"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_full_route_request_table_refuses_another_discovery() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    for index in 0..crate::routing::MAX_RREQ_RECORDS {
        assert!(router.rreq_records.admit(
            ShortAddress(0x1000 + index as u16),
            index as u8,
            PEER,
            1,
        ));
    }

    assert!(
        !router.rreq_records.admit(CONCENTRATOR, 0xA5, NEXT_HOP, 1),
        "a live discovery record must not be evicted to admit a ninth request"
    );
    assert_eq!(router.rreq_records.recorded_cost(CONCENTRATOR, 0xA5), None);
}

#[test]
#[cfg(feature = "concentrator")]
fn route_and_source_route_ages_use_elapsed_seconds() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    router.source_route_table.insert(PEER, &[NEXT_HOP]);

    router.tick_router_maintenance(7);

    assert_eq!(router.routing.get_entry(FAR).unwrap().age, 7);
    assert_eq!(router.source_route_table.entry_age(PEER), Some(7));
}

/// Source routes age out like normal routes: one that keeps carrying
/// frames, or that a new Route Record re-learns, stays; an idle one is
/// retired after ROUTE_EXPIRY_SECS so a device that left stops holding
/// an entry.
#[test]
#[cfg(feature = "concentrator")]
fn idle_source_routes_expire_while_used_or_rerecorded_ones_stay() {
    use crate::routing::ROUTE_EXPIRY_SECS;
    const RERECORDED: ShortAddress = ShortAddress(0x5A5A);
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.start_concentrator(crate::routing::ConcentratorType::LowRam, 0, 5);
    concentrator
        .source_route_table
        .insert(FAR, &[NEXT_HOP, OUR_ADDR]);
    concentrator.routing.update_route(FAR, OUR_ADDR, 2).unwrap();
    concentrator.source_route_table.insert(PEER, &[OUR_ADDR]);
    concentrator
        .source_route_table
        .insert(RERECORDED, &[OUR_ADDR]);

    concentrator.tick_router_maintenance(ROUTE_EXPIRY_SECS - 100);
    block_on(concentrator.nlde_data_request(FAR, 5, &[0xAB], false, false))
        .expect("the acknowledged source-routed frame refreshes its path");
    assert!(
        !concentrator.mac.tx_history()[0].payload.is_empty(),
        "the frame went out"
    );
    concentrator
        .source_route_table
        .insert(RERECORDED, &[NEXT_HOP, OUR_ADDR]);
    concentrator.tick_router_maintenance(200);

    assert!(concentrator.source_route_table.lookup(FAR).is_some());
    assert_eq!(
        concentrator.source_route_table.lookup(RERECORDED),
        Some(&[NEXT_HOP, OUR_ADDR][..]),
        "a Route Record restarts the age"
    );
    assert!(
        concentrator.source_route_table.lookup(PEER).is_none(),
        "a source route unused for ROUTE_EXPIRY_SECS is retired"
    );

    concentrator.tick_router_maintenance(ROUTE_EXPIRY_SECS + 1);
    assert!(concentrator.source_route_table.is_empty());
}

/// R22 §3.6.3.5.2 (CCB 1487; R23 drops "otherwise it remains
/// unchanged"): every accepted many-to-one Route Request arms the Route
/// Record, also over an unchanged path, so a high-RAM concentrator that
/// lost its source routes relearns them with its next MTORR. A high-RAM
/// requirement clears after one record; a low-RAM one never does.
#[test]
#[cfg(feature = "router")]
fn every_mtorr_rearms_the_route_record_also_over_an_unchanged_path() {
    let mut routing = crate::routing::RoutingTable::new();
    let required = |routing: &crate::routing::RoutingTable| {
        routing
            .get_entry(CONCENTRATOR)
            .unwrap()
            .route_record_required
    };
    routing
        .update_route_many_to_one(
            CONCENTRATOR,
            PEER,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert!(required(&routing), "a new path");
    routing.clear_route_record_required(CONCENTRATOR);
    assert!(!required(&routing), "high-RAM: one record per MTORR");

    routing
        .update_route_many_to_one(
            CONCENTRATOR,
            PEER,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert!(required(&routing), "the next MTORR over the same path");
    routing.clear_route_record_required(CONCENTRATOR);

    routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            1,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert!(required(&routing), "a changed path");

    routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            1,
            crate::routing::ConcentratorType::LowRam,
        )
        .unwrap();
    routing.clear_route_record_required(CONCENTRATOR);
    assert!(required(&routing), "low-RAM: a record before every frame");
}

// ── Local delivery versus relay ──────────────────────────

#[test]
fn tick_end_device_maintenance_ages_the_neighbour_cache() {
    // The role-independent common maintenance path ages the neighbour cache
    // once per elapsed second — the LRU input a non-routing end device
    // still needs — without touching any router maintenance state.
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.update_neighbor_address(PEER, [0xAB; 8]);
    assert_eq!(
        nwk.neighbor_table().find_by_ieee(&[0xAB; 8]).unwrap().age,
        0
    );

    nwk.tick_end_device_maintenance(7);

    assert_eq!(
        nwk.neighbor_table().find_by_ieee(&[0xAB; 8]).unwrap().age,
        7,
        "each elapsed second ages the neighbour cache exactly once"
    );
}

#[test]
fn local_delivery_reports_the_nwk_header_extended_source() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut header = frame(NwkFrameType::Data, PEER, OUR_ADDR);
    header.frame_control.src_ieee_present = true;
    header.src_ieee = Some([0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0xAB], &mut buf);

    match block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)) {
        Some(NwkIndication::Borrowed(data)) => {
            assert_eq!(
                data.src_ieee,
                Some([0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]),
                "the end-to-end originator comes from the NWK header"
            );
            assert_eq!(data.security_source, None);
        }
        other => panic!("expected local delivery, got {other:?}"),
    }

    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0xAB],
        &mut buf,
    );
    match block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)) {
        Some(NwkIndication::Borrowed(data)) => assert_eq!(data.src_ieee, None),
        other => panic!("expected local delivery, got {other:?}"),
    }
}

#[test]
fn unicast_addressed_to_us_is_delivered_locally_and_not_relayed() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, OUR_ADDR),
        &[0xAB, 0xCD],
        &mut buf,
    );

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));

    match indication {
        Some(NwkIndication::Borrowed(data)) => {
            assert_eq!(data.src_addr, PEER);
            assert_eq!(data.dst_addr, OUR_ADDR);
            assert_eq!(data.payload, &[0xAB, 0xCD]);
            assert_eq!(data.lqi, 42);
            assert!(!data.security_use);
        }
        other => panic!("expected local delivery, got {other:?}"),
    }
    assert!(
        nwk.mac.tx_history().is_empty(),
        "a frame addressed to us must never be relayed"
    );
}

#[test]
#[cfg(feature = "router")]
fn unicast_for_another_device_is_relayed_with_decremented_radius() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    let mut buf = [0u8; 128];
    let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x01], &mut buf);

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));

    assert!(
        indication.is_none(),
        "relayed frames are not delivered locally"
    );
    assert_eq!(nwk.mac.tx_history().len(), 1);
    let record = &nwk.mac.tx_history()[0];
    assert_eq!(tx_short_dst(record), Some(NEXT_HOP));
    let (relayed, _) = tx_frame(record);
    assert_eq!(relayed.dst_addr, FAR);
    assert_eq!(relayed.src_addr, PEER, "relay must preserve the originator");
    assert_eq!(relayed.radius, 4);
}

#[test]
fn end_devices_never_relay_traffic_for_other_devices() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.routing.update_route(FAR, NEXT_HOP, 1).ok();
    let mut buf = [0u8; 128];
    let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x01], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(nwk.mac.tx_history().is_empty());
    assert!(!nwk.can_route());
}

#[test]
fn self_originated_frames_are_dropped_before_relay() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, OUR_ADDR, ShortAddress::BROADCAST),
        &[0x01],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(
        nwk.mac.tx_history().is_empty(),
        "our own broadcast must not be echoed back into the network"
    );
}

#[test]
fn inter_pan_frames_are_not_handed_to_the_upper_layer() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::InterPan, PEER, OUR_ADDR),
        &[0x01],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
}

#[test]
#[cfg(feature = "router")]
fn inter_pan_and_reserved_unicasts_are_dropped_before_the_relay() {
    for frame_type in [NwkFrameType::InterPan as u8, RESERVED_FRAME_TYPE] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        nwk.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
        let mut header = frame(NwkFrameType::Data, PEER, FAR);
        header.frame_control.frame_type = frame_type;
        let mut buf = [0u8; 128];
        let len = encode(&header, &[0x42], &mut buf);

        assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
        assert!(
            nwk.mac.tx_history().is_empty(),
            "frame type {frame_type} must never be relayed"
        );

        // Control: the very same setup does relay a NWK Data frame, so
        // the silence above is the frame type check and not the route.
        let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x42], &mut buf);
        assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
        assert_eq!(nwk.mac.tx_history().len(), 1);
    }
}

#[test]
#[cfg(feature = "router")]
fn inter_pan_and_reserved_broadcasts_are_neither_recorded_nor_rebroadcast() {
    for frame_type in [NwkFrameType::InterPan as u8, RESERVED_FRAME_TYPE] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        let mut header = frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST);
        header.frame_control.frame_type = frame_type;
        let mut buf = [0u8; 128];
        let len = encode(&header, &[0x55], &mut buf);

        assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
        send_scheduled_relays(&mut nwk);
        assert!(
            nwk.mac.tx_history().is_empty(),
            "frame type {frame_type} must never be rebroadcast"
        );

        // The BTR was not poisoned: a genuine Data broadcast carrying the
        // same source and sequence number is still accepted and relayed.
        let genuine = frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST);
        assert_eq!(genuine.seq_number, header.seq_number);
        let len = encode(&genuine, &[0x55], &mut buf);
        assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_some());
        send_scheduled_relays(&mut nwk);
        assert_eq!(nwk.mac.tx_history().len(), 1);
    }
}

// ── Broadcast eligibility and BTR ────────────────────────

#[test]
#[cfg(feature = "router")]
fn source_routed_frames_follow_the_relay_list() {
    const NEXT_RELAY: ShortAddress = ShortAddress(0x5555);

    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut header = frame(NwkFrameType::Data, PEER, FAR);
    header.frame_control.source_route = true;
    // Ordered destination-nearest first. The index points at this device,
    // so forwarding decrements it to the next relay toward the destination.
    let mut relay_list = heapless::Vec::new();
    relay_list.push(NEXT_RELAY).unwrap();
    relay_list.push(OUR_ADDR).unwrap();
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 2,
        relay_index: 1,
        relay_list,
    });
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x42], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert_eq!(nwk.mac.tx_history().len(), 1);
    let record = &nwk.mac.tx_history()[0];
    assert_eq!(tx_short_dst(record), Some(NEXT_RELAY));
    let (relayed, _) = tx_frame(record);
    assert_eq!(relayed.radius, 4);
    assert_eq!(
        relayed
            .source_route
            .expect("relay list is preserved")
            .relay_index,
        0,
        "the relay index decrements one hop toward the destination"
    );
}

#[test]
#[cfg(feature = "router")]
fn broadcast_is_rebroadcast_once_and_duplicates_are_suppressed() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST),
        &[0x55],
        &mut buf,
    );

    let first = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));
    send_scheduled_relays(&mut nwk);
    assert!(matches!(first, Some(NwkIndication::Borrowed(_))));
    assert_eq!(
        nwk.mac.tx_history().len(),
        1,
        "broadcast is rebroadcast once"
    );
    let (rebroadcast, _) = tx_frame(&nwk.mac.tx_history()[0]);
    assert_eq!(rebroadcast.radius, 4);
    assert_eq!(
        tx_short_dst(&nwk.mac.tx_history()[0]),
        Some(ShortAddress::BROADCAST)
    );

    let second = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));
    send_scheduled_relays(&mut nwk);
    assert!(
        second.is_none(),
        "BTR must suppress the duplicate broadcast"
    );
    assert_eq!(
        nwk.mac.tx_history().len(),
        1,
        "a duplicate broadcast must not be rebroadcast again"
    );
}

#[test]
fn broadcast_with_expired_radius_is_delivered_but_not_rebroadcast() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let mut header = frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST);
    header.radius = 1;
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x55], &mut buf);

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));

    assert!(matches!(indication, Some(NwkIndication::Borrowed(_))));
    assert!(nwk.mac.tx_history().is_empty());
}

#[test]
fn router_broadcast_reaches_routers_but_not_end_devices() {
    const ALL_ROUTERS: ShortAddress = ShortAddress(0xFFFC);

    let mut router = node(DeviceType::Router, OUR_ADDR);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, PEER, ALL_ROUTERS),
        &[0x77],
        &mut buf,
    );
    assert!(matches!(
        block_on(router.process_incoming_nwk_frame(&buf[..len], 42)),
        Some(NwkIndication::Borrowed(_))
    ));

    let mut coordinator = node(DeviceType::Coordinator, ShortAddress(0x0000));
    assert!(matches!(
        block_on(coordinator.process_incoming_nwk_frame(&buf[..len], 42)),
        Some(NwkIndication::Borrowed(_))
    ));

    let mut end_device = node(DeviceType::EndDevice, OUR_ADDR);
    assert!(
        block_on(end_device.process_incoming_nwk_frame(&buf[..len], 42)).is_none(),
        "0xFFFC is addressed to routers and the coordinator only"
    );
}

#[test]
fn rx_on_when_idle_broadcast_is_delivered_to_end_devices() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.set_rx_on_when_idle(false);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(
            NwkFrameType::Data,
            PEER,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        ),
        &[0x99],
        &mut buf,
    );

    assert!(
        matches!(
            block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)),
            Some(NwkIndication::Borrowed(_))
        ),
        "sleepy sensors receive 0xFFFD broadcasts from the parent's indirect queue"
    );
}

// ── NWK command dispatch ─────────────────────────────────

#[test]
#[cfg(feature = "router")]
fn route_request_for_us_queues_a_route_reply_that_is_sent_on_maintenance() {
    use crate::frames::RouteRequest;

    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let rreq = RouteRequest {
        command_options: 0x00,
        route_request_id: 9,
        dst_addr: OUR_ADDR,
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

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));
    assert!(
        indication.is_none(),
        "routing commands are consumed by the NWK layer"
    );
    assert_eq!(nwk.pending_route_replies.len(), 1);
    assert_eq!(
        nwk.routing.next_hop(PEER),
        Some(PEER),
        "the reverse route to the originator is installed"
    );

    nwk.mac.clear_tx_history();
    block_on(nwk.process_pending_routing());

    let replies: std::vec::Vec<_> = nwk
        .mac
        .tx_history()
        .iter()
        .filter(|r| tx_short_dst(r) == Some(PEER))
        .map(tx_frame)
        .filter(|(header, cmd)| {
            header.frame_control.frame_type == NwkFrameType::Command as u8
                && *cmd == NwkCommandId::RouteReply as u8
        })
        .collect();
    assert_eq!(
        replies.len(),
        1,
        "exactly one RREP is unicast to 0x{:04X}",
        PEER.0
    );
}

#[test]
#[cfg(feature = "router")]
fn route_reply_installs_the_discovered_route() {
    use crate::frames::RouteReply;

    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.routing
        .add_discovery(crate::routing::RouteDiscovery {
            request_id: 9,
            originator: OUR_ADDR,
            destination: FAR,
            sender: OUR_ADDR,
            forward_cost: 0,
            residual_cost: 0xFF,
            timestamp: 0,
            active: true,
        })
        .unwrap();
    let rrep = RouteReply {
        command_options: 0x00,
        route_request_id: 9,
        originator: OUR_ADDR,
        responder: FAR,
        path_cost: 4,
        originator_ieee: None,
        responder_ieee: None,
    };
    let mut body = [0u8; 32];
    let body_len = rrep.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteReply, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(nwk.routing.next_hop(FAR), Some(PEER));
    assert!(
        nwk.pending_route_replies.is_empty(),
        "a reply addressed to us is not forwarded further"
    );
}

#[test]
fn a_multicast_frame_is_never_taken_for_a_unicast_to_a_matching_address() {
    for device_type in [DeviceType::EndDevice, DeviceType::Router] {
        let mut nwk = node(device_type, OUR_ADDR);
        // The group ID numerically equals our own short address.
        let bytes = multicast_to(OUR_ADDR);
        assert!(block_on(nwk.process_incoming_nwk_frame(&bytes, 200)).is_none());
        assert!(nwk.mac.tx_history().is_empty());
    }
}

#[test]
#[cfg(feature = "router")]
fn a_router_never_unicasts_a_multicast_frame_to_its_group_id() {
    const GROUP: ShortAddress = ShortAddress(0x4321);
    let mut router = node(DeviceType::Router, OUR_ADDR);
    // A neighbour and a route that happen to match the group ID, and a
    // parent to fall back on.
    neighbour_with_cost(&mut router, GROUP, 1);
    router.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    let bytes = multicast_to(GROUP);
    assert!(block_on(router.process_incoming_nwk_frame(&bytes, 200)).is_none());
    block_on(router.process_pending_routing());
    assert!(
        router.mac.tx_history().is_empty(),
        "the frame is neither unicast to the group ID nor handed to the parent"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_full_broadcast_transaction_table_drops_the_new_broadcast() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    for seq in 0..crate::routing::MAX_BTR as u8 {
        assert!(router.btr.record(ORIGIN, seq));
    }
    assert!(
        !router.btr.record(PEER, 0),
        "a full table refuses a new entry"
    );

    let bytes = broadcast_from(PEER, 0x80, 5);
    assert!(
        block_on(router.process_incoming_nwk_frame(&bytes, 200)).is_none(),
        "a broadcast that cannot be recorded is dropped"
    );
    assert!(router.mac.tx_history().is_empty(), "and not relayed");
    for seq in 0..crate::routing::MAX_BTR as u8 {
        assert!(
            router.btr.is_duplicate(ORIGIN, seq),
            "live transactions are never evicted"
        );
    }
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_broadcast_is_jittered_within_nwkc_max_broadcast_jitter() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    let mut delays = heapless::Vec::<u32, 8>::new();
    for seq in 0..8u8 {
        let start = router.mac.monotonic_micros();
        let bytes = broadcast_from(PEER, seq, 5);
        assert!(block_on(router.process_incoming_nwk_frame(&bytes, 200)).is_some());
        assert_eq!(
            router.mac.monotonic_micros(),
            start,
            "the receive path never waits out the jitter itself"
        );
        assert_eq!(router.mac.tx_history().len(), usize::from(seq));
        send_scheduled_relays(&mut router);
        assert_eq!(router.mac.tx_history().len(), usize::from(seq) + 1);
        let delay = router.mac.monotonic_micros().wrapping_sub(start);
        assert!(delay < crate::conflict::MAX_BROADCAST_JITTER_US);
        delays.push(delay).unwrap();
    }
    assert!(
        delays.iter().any(|d| *d != delays[0]),
        "the relay delay is randomised: {delays:?}"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_broadcast_is_retransmitted_until_every_router_neighbour_relays_it() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let bytes = broadcast_from(PEER, 0x21, 5);
    assert!(block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER))).is_some());
    send_scheduled_relays(&mut router);
    assert_eq!(router.mac.tx_history().len(), 1, "relayed once");

    // Inside nwkPassiveAckTimeout nothing is repeated.
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 1);

    // NEXT_HOP stays silent: once the window closes the frame is repeated.
    pass_time(&mut router, 500_001);
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 2, "one retransmission");
    assert_eq!(
        recorded_frame(&router, 1),
        recorded_frame(&router, 0),
        "the retransmission is the same broadcast"
    );

    // NEXT_HOP's relay is the passive acknowledgement.
    let mut relayed = frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST);
    relayed.seq_number = 0x21;
    relayed.radius = 4;
    let mut buf = [0u8; 128];
    let len = encode(&relayed, &[0xB0], &mut buf);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&buf[..len], 200, Some(NEXT_HOP)))
            .is_none(),
        "the neighbour's copy is a duplicate"
    );
    pass_time(&mut router, 500_001);
    block_on(router.process_pending_routing());
    assert_eq!(
        router.mac.tx_history().len(),
        2,
        "acknowledged — no more retries"
    );
    assert!(router.broadcast_tx.entries.is_empty());
}

#[test]
#[cfg(feature = "router")]
fn broadcast_retransmissions_stop_at_nwk_max_broadcast_retries() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let bytes = broadcast_from(PEER, 0x22, 5);
    block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    for _ in 0..6 {
        pass_time(&mut router, 500_001);
        block_on(router.process_pending_routing());
    }
    assert_eq!(
        router.mac.tx_history().len(),
        1 + usize::from(router.nib.max_broadcast_retries),
    );
    assert!(router.broadcast_tx.entries.is_empty());
}

/// A broadcast the channel had no room for fails at once and is not sent later:
/// its sender goes on only when it was heard (a new channel, a new key).
#[test]
#[cfg(feature = "router")]
fn an_own_broadcast_on_a_busy_channel_fails_and_is_not_kept() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    router.mac.set_busy_channel(1);
    let sent =
        block_on(router.nlde_data_request(ShortAddress::BROADCAST, 5, &[1, 2], false, false));
    assert_eq!(sent.err(), Some(NwkStatus::ChannelAccessFailure));
    assert!(router.broadcast_tx.entries.is_empty());
}

/// The Route Record that goes before a frame to the concentrator found a busy
/// channel: nothing was sent, the route stands, and the next attempt sends the
/// record and then the frame.
#[test]
#[cfg(feature = "router")]
fn a_route_record_on_a_busy_channel_is_sent_with_the_next_attempt() {
    use crate::routing::ConcentratorType::HighRam;
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.parent_address = ShortAddress::BROADCAST;
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    router
        .routing
        .update_route_many_to_one(CONCENTRATOR, NEXT_HOP, 1, HighRam)
        .unwrap();
    let send = |router: &mut NwkLayer<MockMac>| {
        block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).map(drop)
    };
    router.mac.set_busy_channel(1);
    assert_eq!(send(&mut router), Err(NwkStatus::ChannelAccessFailure));
    assert!(router.mac.tx_history().is_empty());
    assert_eq!(router.routing.next_hop(CONCENTRATOR), Some(NEXT_HOP));
    assert!(router.pending_route_errors.is_empty());

    assert_eq!(send(&mut router), Ok(()));
    let types: heapless::Vec<u8, 4> = router
        .mac
        .tx_history()
        .iter()
        .map(|tx| {
            NwkHeader::parse(tx.payload.as_slice())
                .unwrap()
                .0
                .frame_control
                .frame_type
        })
        .collect();
    assert_eq!(
        types.as_slice(),
        &[NwkFrameType::Command as u8, NwkFrameType::Data as u8]
    );
}

#[test]
#[cfg(feature = "router")]
fn a_broadcast_nobody_will_relay_is_not_retransmitted() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    // Relayed with radius 1: no neighbour may carry it further.
    let bytes = broadcast_from(PEER, 0x23, 2);
    block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    // Only the router neighbour it came from exists.
    let mut lone = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut lone, PEER, 1);
    let bytes = broadcast_from(PEER, 0x24, 5);
    block_on(lone.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    for nwk in [&mut router, &mut lone] {
        pass_time(nwk, 500_001);
        block_on(nwk.process_pending_routing());
        assert_eq!(nwk.mac.tx_history().len(), 1);
    }
}

#[test]
#[cfg(feature = "router")]
fn frames_received_while_a_relay_waits_out_its_jitter_are_processed() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let start = router.mac.monotonic_micros();

    let first = broadcast_from(PEER, 0x31, 5);
    assert!(block_on(router.process_incoming_nwk_frame_from(&first, 200, Some(PEER))).is_some());
    // The relay is pending; the receive path returned at once and the
    // next frames are handled before anything goes on air.
    let unicast = data_for_us(0x32);
    match block_on(router.process_incoming_nwk_frame_from(&unicast, 200, Some(PEER))) {
        Some(NwkIndication::Borrowed(data)) => assert_eq!(data.payload, &[0xD0, 0x32]),
        other => panic!("a frame for us is delivered while a relay is pending: {other:?}"),
    }
    let second = broadcast_from(NEXT_HOP, 0x33, 5);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&second, 200, Some(NEXT_HOP))).is_some()
    );
    assert_eq!(
        router.mac.monotonic_micros(),
        start,
        "no receive call waited"
    );
    assert!(router.mac.tx_history().is_empty());
    assert_eq!(router.broadcast_tx.entries.len(), 2);

    // Both relays go on air once their jitter has elapsed.
    send_scheduled_relays(&mut router);
    assert!(
        router.mac.monotonic_micros().wrapping_sub(start)
            < crate::conflict::MAX_BROADCAST_JITTER_US
    );
    let sources: heapless::Vec<ShortAddress, 2> = router
        .mac
        .tx_history()
        .iter()
        .map(|record| tx_frame(record).0.src_addr)
        .collect();
    assert_eq!(sources.len(), 2);
    assert!(sources.contains(&PEER) && sources.contains(&NEXT_HOP));

    // A frame received while the passive-acknowledgement window is open
    // is processed too, and the retries still follow on schedule: each
    // relay heard from only one of the two router neighbours is repeated
    // once the window closes.
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&data_for_us(0x34), 200, Some(PEER)))
            .is_some()
    );
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 2);
    pass_time(&mut router, 500_001);
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 4, "one retry per relay");
}

#[test]
#[cfg(feature = "router")]
fn route_request_retries_keep_their_interval_while_frames_are_received() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    let on_air = rreq_on_air(CONCENTRATOR, 0x41, 5, &many_to_one_rreq(2, 0));
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    let start = router.mac.monotonic_micros();
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.monotonic_micros(), start);
    assert!(router.mac.tx_history().is_empty());
    let deadline = router.broadcast_tx.entries[0]
        .deadline_us
        .wrapping_sub(start);
    assert!(
        (4_000..=256_000).contains(&deadline),
        "2*R[2,128] ms jitter, got {deadline} us"
    );

    // Frames keep being processed while the forward waits.
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&data_for_us(1), 200, Some(PEER)))
            .is_some()
    );
    send_scheduled_relays(&mut router);
    assert_eq!(router.mac.tx_history().len(), 1);
    assert_eq!(router.mac.monotonic_micros().wrapping_sub(start), deadline);

    for copy in 2..=3 {
        // Not a microsecond early, even with traffic in between...
        pass_time(&mut router, crate::nwk_commands::RREQ_RETRY_INTERVAL_US - 1);
        assert!(
            block_on(router.process_incoming_nwk_frame_from(
                &data_for_us(copy as u8),
                200,
                Some(PEER)
            ))
            .is_some()
        );
        block_on(router.process_pending_routing());
        assert_eq!(router.mac.tx_history().len(), copy - 1);
        // ...and due at nwkcRREQRetryInterval.
        pass_time(&mut router, 1);
        block_on(router.process_pending_routing());
        assert_eq!(router.mac.tx_history().len(), copy);
    }
    let history = router.mac.tx_history();
    assert!(
        history.iter().all(|record| {
            record.payload.as_slice() == history[0].payload.as_slice()
                && record.handle == history[0].handle
        }),
        "every copy is the same frame and MAC transaction"
    );
    assert!(router.broadcast_tx.entries.is_empty(), "retries exhausted");
    pass_time(&mut router, 1_000_000);
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 3);
}

#[test]
#[cfg(feature = "router")]
fn a_full_broadcast_schedule_drops_a_new_relay_but_never_an_unsent_one() {
    use crate::routing::MAX_PENDING_BROADCASTS;

    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    for seq in 0..MAX_PENDING_BROADCASTS as u8 {
        let bytes = broadcast_from(PEER, seq, 5);
        block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    }
    assert_eq!(router.broadcast_tx.entries.len(), MAX_PENDING_BROADCASTS);

    // Every entry still waits for its first transmission: the new relay
    // is refused rather than displacing one of them.
    let overflow = broadcast_from(PEER, 0x80, 5);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&overflow, 200, Some(PEER))).is_some(),
        "local delivery does not depend on the relay"
    );
    assert_eq!(router.broadcast_tx.entries.len(), MAX_PENDING_BROADCASTS);
    assert!(
        router.broadcast_tx.entries.iter().all(|e| e.seq != 0x80),
        "the overflowing relay is not scheduled"
    );
    send_scheduled_relays(&mut router);
    assert_eq!(router.mac.tx_history().len(), MAX_PENDING_BROADCASTS);

    // Now every entry has been on air and only waits for passive
    // acknowledgement: a new relay displaces one of those retries.
    let fresh = broadcast_from(PEER, 0x81, 5);
    block_on(router.process_incoming_nwk_frame_from(&fresh, 200, Some(PEER)));
    assert_eq!(router.broadcast_tx.entries.len(), MAX_PENDING_BROADCASTS);
    assert!(
        router
            .broadcast_tx
            .entries
            .iter()
            .any(|e| e.seq == 0x81 && !e.sent)
    );
    send_scheduled_relays(&mut router);
    assert_eq!(router.mac.tx_history().len(), MAX_PENDING_BROADCASTS + 1);
    let (relayed, _) = tx_frame(router.mac.tx_history().last().unwrap());
    assert_eq!(relayed.seq_number, 0x81);
}

#[test]
#[cfg(feature = "router")]
fn an_unsent_broadcast_displaces_ordinary_retries_before_route_request_retries() {
    use crate::routing::{BroadcastTxTable, MAX_PENDING_BROADCASTS, PendingBroadcast};
    let entry = |seq: u8, sent: bool, rreq: bool| PendingBroadcast {
        src: PEER,
        seq,
        frame: heapless::Vec::new(),
        retries_left: 2,
        deadline_us: 0,
        sent,
        rreq,
        handle: 0,
        heard: Default::default(),
    };
    let mut table = BroadcastTxTable::new();
    assert!(table.schedule(entry(0, true, true)));
    assert!(table.schedule(entry(1, true, false)));
    for seq in 2..MAX_PENDING_BROADCASTS as u8 {
        assert!(table.schedule(entry(seq, false, false)));
    }
    assert!(
        !table.schedule(entry(0x40, true, false)),
        "a transmitted broadcast never displaces anything"
    );
    assert!(table.can_schedule());
    assert!(table.schedule(entry(0x41, false, false)));
    assert!(
        table.entries.iter().all(|e| e.seq != 1),
        "the ordinary retry goes first"
    );
    assert!(table.schedule(entry(0x42, false, true)));
    assert!(
        table.entries.iter().all(|e| e.seq != 0),
        "then the Route Request retry"
    );
    assert!(!table.can_schedule(), "only unsent broadcasts are left");
    assert!(!table.schedule(entry(0x43, false, false)));
    assert_eq!(table.entries.len(), MAX_PENDING_BROADCASTS);
}

#[test]
#[cfg(feature = "router")]
fn a_route_request_waits_in_its_queue_while_the_schedule_is_full() {
    use crate::routing::MAX_PENDING_BROADCASTS;

    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    for seq in 0..MAX_PENDING_BROADCASTS as u8 {
        let bytes = broadcast_from(PEER, seq, 5);
        block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    }
    let on_air = rreq_on_air(CONCENTRATOR, 0x51, 5, &many_to_one_rreq(4, 0));
    block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER)));
    assert_eq!(router.pending_rreq_forwards.len(), 1);

    let counter = router.nib.outgoing_frame_counter;
    block_on(router.process_pending_routing());
    assert_eq!(
        router.pending_rreq_forwards.len(),
        1,
        "the forward stays queued instead of being dropped"
    );
    assert_eq!(router.nib.outgoing_frame_counter, counter);

    // The relays go out; with every router neighbour heard they need no
    // retries and free their entries, so the request is scheduled next.
    send_scheduled_relays(&mut router);
    assert!(router.broadcast_tx.entries.is_empty());
    block_on(router.process_pending_routing());
    assert!(router.pending_rreq_forwards.is_empty());
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(sent_route_requests(&router), 3);
}

/// A dense mesh: one discovery reaches this router over four router
/// neighbours with the same accumulated cost, each copy handled by its own
/// receive/maintenance pass as on hardware. The copies describe one
/// forward — a broadcast byte-identical to the one already waiting — so
/// they take one schedule entry, and a ZDO broadcast arriving in the
/// middle of the flood is still relayed.
#[test]
#[cfg(feature = "router")]
fn equal_cost_copies_of_one_route_request_share_one_scheduled_forward() {
    const NEIGHBOURS: [ShortAddress; 4] = [
        ShortAddress(0x5101),
        ShortAddress(0x5102),
        ShortAddress(0x5103),
        ShortAddress(0x5104),
    ];
    let mut router = node(DeviceType::Router, OUR_ADDR);
    for neighbour in NEIGHBOURS {
        neighbour_with_cost(&mut router, neighbour, 1);
    }
    let on_air = rreq_on_air(ORIGIN, 0x30, 5, &standard_rreq(7, FAR, 1));
    for neighbour in NEIGHBOURS {
        assert!(
            block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(neighbour)))
                .is_none()
        );
        block_on(router.process_pending_routing());
    }
    assert_eq!(
        scheduled_route_requests(&router),
        1,
        "one discovery takes one schedule entry"
    );
    assert!(router.pending_rreq_forwards.is_empty());
    assert_eq!(
        router
            .routing
            .find_discovery_for(ORIGIN, 7)
            .map(|d| d.sender),
        Some(NEIGHBOURS[3]),
        "each equal-cost copy still updates the discovery sender"
    );

    // NWK_addr_req from another device in the middle of the flood.
    let zdo = broadcast_from(PEER, 0x80, 5);
    assert!(block_on(router.process_incoming_nwk_frame_from(&zdo, 200, Some(PEER))).is_some());
    assert!(
        router
            .broadcast_tx
            .entries
            .iter()
            .any(|e| e.src == PEER && e.seq == 0x80),
        "the ordinary relay finds room"
    );

    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        sent_route_requests(&router),
        3,
        "one forward with its nwkcRREQRetries copies"
    );
    // The ZDO relay is retransmitted nwkMaxBroadcastRetries times: none of
    // the router neighbours is heard relaying it.
    assert_eq!(
        router.mac.tx_history().len(),
        3 + 1 + usize::from(router.nib.max_broadcast_retries),
        "plus the ZDO relay"
    );
}

/// R22 §3.6.3.5.2: "Implementers may choose to discard route request
/// command frames awaiting retransmission in the case that a frame with
/// the same source and route request identifier arrives with a lower path
/// cost." The cheaper copy replaces the forward instead of adding another
/// one, both before its first transmission and during its retries.
#[test]
#[cfg(feature = "router")]
fn a_cheaper_route_request_copy_replaces_the_forward_awaiting_transmission() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 5);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);

    // Replaced before its first transmission.
    let first = rreq_on_air(ORIGIN, 0x31, 5, &standard_rreq(8, FAR, 1));
    block_on(router.process_incoming_nwk_frame_from(&first, 255, Some(PEER)));
    block_on(router.process_pending_routing());
    assert_eq!(scheduled_route_requests(&router), 1);
    block_on(router.process_incoming_nwk_frame_from(&first, 255, Some(NEXT_HOP)));
    block_on(router.process_pending_routing());
    assert_eq!(scheduled_route_requests(&router), 1, "replaced, not added");
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        forwarded_rreq_costs(&router).as_slice(),
        &[2, 2, 2],
        "only the cheaper copy goes on air"
    );

    // Replaced while its retries are still pending.
    let second = rreq_on_air(ORIGIN, 0x32, 5, &standard_rreq(9, FAR, 1));
    block_on(router.process_incoming_nwk_frame_from(&second, 255, Some(PEER)));
    block_on(router.process_pending_routing());
    send_scheduled_relays(&mut router);
    assert_eq!(
        forwarded_rreq_costs(&router).len(),
        4,
        "the costlier copy went out once"
    );
    block_on(router.process_incoming_nwk_frame_from(&second, 255, Some(NEXT_HOP)));
    block_on(router.process_pending_routing());
    assert_eq!(scheduled_route_requests(&router), 1);
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        forwarded_rreq_costs(&router).as_slice(),
        &[2, 2, 2, 6, 2, 2, 2],
        "its remaining retries are discarded for the cheaper forward"
    );
}

/// Route Request forwards wait in their own queue; an ordinary relay has
/// none. Forwards therefore never take the last schedule entry.
#[test]
#[cfg(feature = "router")]
fn route_request_forwards_leave_an_entry_for_an_ordinary_relay() {
    use crate::routing::MAX_PENDING_BROADCASTS;
    const ORIGINATORS: [ShortAddress; 4] = [
        ShortAddress(0x6001),
        ShortAddress(0x6002),
        ShortAddress(0x6003),
        ShortAddress(0x6004),
    ];
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    for (index, originator) in ORIGINATORS.iter().enumerate() {
        let on_air = rreq_on_air(*originator, 0x40, 5, &standard_rreq(index as u8, FAR, 1));
        block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER)));
    }
    assert_eq!(router.pending_rreq_forwards.len(), ORIGINATORS.len());
    block_on(router.process_pending_routing());
    assert_eq!(
        scheduled_route_requests(&router),
        MAX_PENDING_BROADCASTS - 1
    );
    assert_eq!(
        router.pending_rreq_forwards.len(),
        1,
        "one forward keeps waiting"
    );

    let zdo = broadcast_from(NEXT_HOP, 0x81, 5);
    block_on(router.process_incoming_nwk_frame_from(&zdo, 200, Some(NEXT_HOP)));
    assert!(
        router
            .broadcast_tx
            .entries
            .iter()
            .any(|e| e.src == NEXT_HOP && e.seq == 0x81),
        "the relay takes the entry the forwards left free"
    );

    for _ in 0..8 {
        drain_scheduled_broadcasts(&mut router);
        block_on(router.process_pending_routing());
    }
    assert!(router.pending_rreq_forwards.is_empty());
    assert_eq!(sent_route_requests(&router), 3 * ORIGINATORS.len());
}

/// R22 §3.6.5: retransmission continues only while a router neighbour has
/// not relayed the broadcast. Once every one has, the entry is released
/// at once instead of being held until nwkPassiveAckTimeout.
#[test]
#[cfg(feature = "router")]
fn a_broadcast_is_released_as_soon_as_every_router_neighbour_relayed_it() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let bytes = broadcast_from(PEER, 0x22, 5);
    block_on(router.process_incoming_nwk_frame_from(&bytes, 200, Some(PEER)));
    send_scheduled_relays(&mut router);
    assert_eq!(
        router.broadcast_tx.entries.len(),
        1,
        "NEXT_HOP is still owed"
    );

    let mut relayed = frame(NwkFrameType::Data, PEER, ShortAddress::BROADCAST);
    relayed.seq_number = 0x22;
    relayed.radius = 4;
    let mut buf = [0u8; 128];
    let len = encode(&relayed, &[0xB0], &mut buf);
    block_on(router.process_incoming_nwk_frame_from(&buf[..len], 200, Some(NEXT_HOP)));
    assert!(
        router.broadcast_tx.entries.is_empty(),
        "the last passive acknowledgement completes the broadcast"
    );
    pass_time(&mut router, 2_000_000);
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 1, "never retransmitted");
}

#[test]
#[cfg(feature = "router")]
fn a_routers_own_broadcast_is_acknowledged_by_its_neighbours_relay() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    block_on(router.nlde_data_request(ShortAddress::BROADCAST, 5, &[0x01], false, false))
        .expect("broadcast sent");
    assert_eq!(router.mac.tx_history().len(), 1);
    let own = recorded_frame(&router, 0);
    let (mut header, consumed) = NwkHeader::parse(&own).unwrap();
    header.radius -= 1;
    let mut buf = [0u8; 128];
    let len = encode(&header, &own[consumed..], &mut buf);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&buf[..len], 200, Some(PEER))).is_none()
    );
    pass_time(&mut router, 500_001);
    block_on(router.process_pending_routing());
    assert_eq!(
        router.mac.tx_history().len(),
        1,
        "PEER relayed it — no retry"
    );

    // Without that relay the router repeats its own broadcast.
    block_on(router.nlde_data_request(ShortAddress::BROADCAST, 5, &[0x02], false, false))
        .expect("broadcast sent");
    pass_time(&mut router, 500_001);
    block_on(router.process_pending_routing());
    assert_eq!(router.mac.tx_history().len(), 3);
}

/// GP 1.1 A.3.6.3.3: a broadcast sent under a Green Power alias carries
/// the GPD's alias address, so the own-source filter cannot recognise a
/// neighbour's relay of it. The originating router records the alias
/// transaction in its BTT, so that relay is a duplicate and the passive
/// acknowledgement of our forward (R22 §3.6.5): it is neither delivered,
/// relayed again nor answered with a retransmission.
#[test]
#[cfg(all(feature = "router", feature = "green-power"))]
fn a_neighbours_relay_of_an_alias_broadcast_is_its_passive_ack() {
    const ALIAS: ShortAddress = ShortAddress(0x3E41);
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    router.set_tx_alias(ALIAS, 0x6E);
    block_on(router.nlde_data_request(
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        30,
        &[0x01],
        false,
        false,
    ))
    .expect("alias broadcast sent");
    assert_eq!(router.mac.tx_history().len(), 1);
    assert!(router.btr.is_duplicate(ALIAS, 0x6E));

    let own = recorded_frame(&router, 0);
    let (mut header, consumed) = NwkHeader::parse(&own).unwrap();
    assert_eq!((header.src_addr, header.seq_number), (ALIAS, 0x6E));
    header.radius -= 1;
    let mut buf = [0u8; 128];
    let len = encode(&header, &own[consumed..], &mut buf);
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&buf[..len], 200, Some(PEER))).is_none(),
        "our own forward is not delivered back to the GP proxy"
    );
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        router.mac.tx_history().len(),
        1,
        "PEER relayed it: no echo relay and no retransmission"
    );
}

/// Everything `router` has put on air since `seen`, as `neighbour` receives
/// it: the NWK sequence numbers of the frames it accepts.
#[cfg(feature = "router")]
fn accepted_by(
    neighbour: &mut NwkLayer<MockMac>,
    router: &NwkLayer<MockMac>,
    seen: usize,
) -> std::vec::Vec<u8> {
    (seen..router.mac.tx_history().len())
        .filter_map(|index| {
            let on_air = recorded_frame(router, index);
            let seq = NwkHeader::parse(&on_air).unwrap().0.seq_number;
            block_on(neighbour.process_incoming_nwk_frame_from(&on_air, 200, Some(OUR_ADDR)))
                .map(|_| seq)
        })
        .collect()
}

/// Two routers of this stack: relays wait out a random jitter and overtake
/// each other, and the router sends other frames in between. A neighbour
/// refuses a frame counter below the last one it has seen, so each frame gets
/// its counter as it goes on air: whatever the order, all of them arrive.
#[test]
#[cfg(feature = "router")]
fn relays_that_overtake_each_other_reach_a_neighbour() {
    let mut overtaken = 0;
    for round in 0..8u8 {
        let mut origin = secured_node(DeviceType::Router, PEER, DEST_IEEE);
        let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
        let mut neighbour = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
        neighbour_with_cost(&mut router, NEXT_HOP, 1);
        let seqs = [round * 4, round * 4 + 1, round * 4 + 2];
        for seq in seqs {
            let on_air = secure_as(&mut origin, &broadcast_from(PEER, seq, 5));
            let taken = block_on(router.process_incoming_nwk_frame_from(&on_air, 200, Some(PEER)));
            assert!(taken.is_some());
        }
        block_on(router.nlde_data_request(NEXT_HOP, 5, &[1], true, false)).unwrap();
        drain_scheduled_broadcasts(&mut router);
        let accepted = accepted_by(&mut neighbour, &router, 0);
        assert_eq!(accepted.len(), 4, "round {round}");
        overtaken += usize::from(!accepted[1..].is_sorted());
        for seq in seqs {
            assert!(accepted.contains(&seq));
        }
    }
    assert!(overtaken > 0, "no relay has overtaken another one");
}

/// A repeat is for the neighbour that missed the first copy. It has heard
/// newer frames of this router since.
#[test]
#[cfg(feature = "router")]
fn a_repeated_broadcast_reaches_a_neighbour_that_missed_the_first_copy() {
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut neighbour = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let everybody = ShortAddress::BROADCAST_RX_ON_WHEN_IDLE;
    block_on(router.nlde_data_request(everybody, 5, &[7], true, false)).unwrap();
    let missed = NwkHeader::parse(&recorded_frame(&router, 0)).unwrap().0;
    block_on(router.nlde_data_request(NEXT_HOP, 5, &[1], true, false)).unwrap();
    assert_eq!(accepted_by(&mut neighbour, &router, 1).len(), 1);
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(
        accepted_by(&mut neighbour, &router, 2),
        [missed.seq_number],
        "taken from the first repeat, the others are duplicates"
    );
}

/// The same for the repeats of an originated Route Request: the destination
/// answers. One that could not be sent is not repeated.
#[test]
#[cfg(feature = "router")]
fn a_repeated_route_request_is_answered() {
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut destination = secured_node(DeviceType::Router, FAR, [0x22; 8]);
    neighbour_with_cost(&mut destination, OUR_ADDR, 1);
    router.mac.set_busy_channel(1);
    assert!(block_on(router.discover_route(FAR)).is_err());
    assert!(router.broadcast_tx.entries.is_empty());

    block_on(router.discover_route(FAR)).unwrap();
    router.routing.update_route(PEER, FAR, 1).unwrap();
    block_on(router.nlde_data_request(PEER, 5, &[1], true, false)).unwrap();
    let newer = recorded_frame(&router, 1);
    let _ = block_on(destination.process_incoming_nwk_frame_from(&newer, 200, Some(OUR_ADDR)));
    destination.pending_route_replies.clear();
    drain_scheduled_broadcasts(&mut router);
    assert_eq!(router.mac.tx_history().len(), 2 + 3);
    accepted_by(&mut destination, &router, 2);
    assert_eq!(destination.pending_route_replies.len(), 1);
}

/// A dense mesh: the repeats stop when all routers around have been heard. As
/// soon as eight have, the missing ones get one more copy. A router that
/// stopped sending Link Status is not waited for.
#[test]
#[cfg(feature = "router")]
fn a_router_that_missed_a_broadcast_gets_a_copy_in_a_dense_mesh() {
    for (routers, relaying, gone, copies) in [
        (9, 9, 0, 1),
        (10, 9, 0, 2),
        (10, 9, 1, 1),
        (9, 7, 0, 4),
        (32, 31, 0, 2),
    ] {
        let mut router = node(DeviceType::Router, OUR_ADDR);
        let address = |index: u16| ShortAddress(0x5000 + index);
        for index in 0..routers {
            router.update_neighbor_address(address(index), [index as u8 + 1; 8]);
            let entry = router.neighbors.find_by_short_mut(address(index)).unwrap();
            entry.device_type = crate::neighbor::NeighborDeviceType::Router;
            if index >= routers - gone {
                entry.link_status_age = crate::neighbor::ROUTER_AGE_LIMIT + 1;
            }
        }
        for index in 0..relaying {
            let copy = broadcast_from(ORIGIN, 0x21, if index == 0 { 5 } else { 4 });
            let _ =
                block_on(router.process_incoming_nwk_frame_from(&copy, 200, Some(address(index))));
        }
        drain_scheduled_broadcasts(&mut router);
        assert_eq!(
            router.mac.tx_history().len(),
            copies,
            "{relaying} of {routers} routers heard, {gone} gone"
        );
    }
}

//! Next-hop choice, router-child links, route aging and address changes.

use super::*;

// ── Sleepy children versus announced neighbours ──────────

#[test]
#[cfg(feature = "router")]
fn an_announced_neighbour_is_relayed_directly_and_never_queued() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    // A Device_annce only carries the address pair, so the entry keeps the
    // default `rx_on_when_idle == false` — it is not a sleepy child of ours.
    nwk.update_neighbor_address(FAR, [9u8; 8]);
    let mut buf = [0u8; 128];
    let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x01], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert_eq!(nwk.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&nwk.mac.tx_history()[0]), Some(FAR));
    assert!(
        !nwk.indirect_queue().has_pending(FAR),
        "an announced neighbour must not be parked in the indirect queue"
    );
}

// ── Address map versus neighbor table (R22 §3.6.1.5) ─────

#[test]
#[cfg(feature = "router")]
fn an_announced_device_lands_in_the_address_map_not_the_neighbor_table() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let ieee = [9u8; 8];

    nwk.note_announced_address(FAR, ieee);

    assert!(
        nwk.neighbor_table().find_by_short(FAR).is_none(),
        "an announcing device may be any number of hops away"
    );
    assert_eq!(nwk.address_map().ieee_of(FAR), Some(ieee));
    assert_eq!(nwk.find_short_by_ieee(&ieee), Some(FAR));
    assert_eq!(nwk.find_ieee_by_short(FAR), Some(ieee));
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_source_ieee_never_makes_the_originator_a_neighbour() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.ieee_address = [0x11; 8];
    let mut header = frame(NwkFrameType::Data, FAR, OUR_ADDR);
    header.frame_control.src_ieee_present = true;
    header.src_ieee = Some([0x22; 8]);
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x01], &mut buf);

    // The frame was relayed to us by PEER: FAR is not one hop away.
    assert!(block_on(nwk.process_incoming_nwk_frame_from(&buf[..len], 42, Some(PEER))).is_some());

    assert!(nwk.neighbor_table().find_by_short(FAR).is_none());
    assert_eq!(nwk.find_ieee_by_short(FAR), Some([0x22; 8]));
}

#[test]
#[cfg(feature = "router")]
fn a_known_but_multi_hop_destination_is_discovered_not_sent_direct() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.parent_address = ShortAddress(0xFFFF);
    nwk.note_announced_address(FAR, [9u8; 8]);

    let result = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, true));

    assert_eq!(result.err(), Some(NwkStatus::RouteDiscoveryFailed));
    assert!(nwk.routing.has_active_discovery(FAR));
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(
        tx_short_dst(&history[0]),
        Some(ShortAddress::BROADCAST),
        "only the route request goes out; nothing is unicast to FAR"
    );
    assert_eq!(tx_frame(&history[0]).1, NwkCommandId::RouteRequest as u8);
}

#[test]
#[cfg(feature = "router")]
fn a_router_reaches_its_parent_before_relearning_it_as_a_neighbour() {
    // A restored router may not have its parent in the neighbor table yet;
    // the parent it joined through is still one hop away.
    let nwk = node(DeviceType::Router, OUR_ADDR);
    assert!(
        nwk.neighbor_table()
            .find_by_short(ShortAddress(0x0000))
            .is_none()
    );
    assert_eq!(
        nwk.resolve_next_hop(ShortAddress(0x0000)),
        Ok(ShortAddress(0x0000))
    );
    assert_eq!(nwk.resolve_next_hop(FAR), Err(NwkStatus::RouteError));
}

#[test]
#[cfg(feature = "router")]
fn a_weak_or_one_way_neighbour_yields_to_an_existing_route() {
    // (incoming LQI cost, outgoing Link Status cost) of a link that must
    // not carry unicasts directly: the hardware case (we hear the
    // coordinator at LQI ~31, it lists us), a neighbour that never listed
    // us, and one that reports the worst cost.
    for (lqi, outgoing) in [(31, 1), (220, 0), (220, 7), (25, 7)] {
        let coordinator = ShortAddress(0x0000);
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        nwk.nib.parent_address = ShortAddress(0xFFFF);
        neighbour_with_cost(&mut nwk, coordinator, 1);
        let neighbor = nwk.neighbors.find_by_short_mut(coordinator).unwrap();
        neighbor.lqi = lqi;
        neighbor.update_incoming_cost_from_lqi();
        neighbor.outgoing_cost = outgoing;
        nwk.routing.update_route(coordinator, NEXT_HOP, 2).unwrap();

        assert_eq!(
            nwk.resolve_next_hop(coordinator),
            Ok(NEXT_HOP),
            "lqi={lqi} outgoing={outgoing}"
        );
        block_on(nwk.nlde_data_request(coordinator, 30, &[0x01], false, true)).unwrap();
        let history = nwk.mac.tx_history();
        assert_eq!(history.len(), 1, "no RREQ: the route is known");
        assert_eq!(tx_short_dst(&history[0]), Some(NEXT_HOP));
    }
}

#[test]
#[cfg(feature = "router")]
fn a_bidirectional_neighbour_is_reached_directly() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut nwk, PEER, 3);
    nwk.routing.update_route(PEER, NEXT_HOP, 2).unwrap();

    assert_eq!(nwk.resolve_next_hop(PEER), Ok(PEER));
    block_on(nwk.nlde_data_request(PEER, 30, &[0x01], false, true)).unwrap();
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(PEER));
}

#[test]
#[cfg(feature = "router")]
fn an_end_device_child_is_always_reached_directly() {
    // R22 §3.6.3.3: an end-device child "shall" be routed directly, with
    // no Link Status and whatever its LQI.
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.update_neighbor_address(ORIGIN, ORIGIN_IEEE);
    let child = nwk.neighbors.find_by_short_mut(ORIGIN).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.device_type = crate::neighbor::NeighborDeviceType::EndDevice;
    child.rx_on_when_idle = true;
    child.lqi = 20;
    child.update_incoming_cost_from_lqi();
    child.outgoing_cost = 0;
    nwk.routing.update_route(ORIGIN, NEXT_HOP, 2).unwrap();

    assert_eq!(nwk.resolve_next_hop(ORIGIN), Ok(ORIGIN));
    block_on(nwk.nlde_data_request(ORIGIN, 30, &[0x01], false, true)).unwrap();
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 1, "a child never triggers route discovery");
    assert_eq!(tx_short_dst(&history[0]), Some(ORIGIN));
}

#[test]
#[cfg(feature = "router")]
fn a_weak_neighbour_without_a_route_carries_the_frame_while_discovering() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut nwk, PEER, 7);

    assert_eq!(nwk.resolve_next_hop(PEER), Ok(PEER), "best effort");
    block_on(nwk.nlde_data_request(PEER, 30, &[0x01], false, true))
        .expect("the frame is not dropped while the route is discovered");
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 2);
    // The RREQ precedes the data frame, so counters reach the air in order.
    assert_eq!(tx_short_dst(&history[0]), Some(ShortAddress::BROADCAST));
    assert_eq!(tx_frame(&history[0]).1, NwkCommandId::RouteRequest as u8);
    assert_eq!(tx_short_dst(&history[1]), Some(PEER));
    assert!(nwk.routing.has_active_discovery(PEER));

    block_on(nwk.nlde_data_request(PEER, 30, &[0x02], false, true)).unwrap();
    assert_eq!(route_request_count(&nwk), 1, "one discovery at a time");

    // Without permission to discover, the frame still goes best effort.
    let mut quiet = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut quiet, PEER, 7);
    block_on(quiet.nlde_data_request(PEER, 30, &[0x01], false, false)).unwrap();
    assert_eq!(route_request_count(&quiet), 0);
    assert_eq!(tx_short_dst(&quiet.mac.tx_history()[0]), Some(PEER));
}

#[test]
#[cfg(feature = "router")]
fn a_noack_penalises_the_link_and_retries_along_the_route() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut nwk, PEER, 2);
    nwk.routing.update_route(PEER, NEXT_HOP, 2).unwrap();
    nwk.mac.set_tx_failures(1);

    block_on(nwk.nlde_data_request(PEER, 30, &[0x01], false, true))
        .expect("the routing-table alternative delivers the frame");
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(NEXT_HOP));
    assert_eq!(
        nwk.neighbors.find_by_short(PEER).unwrap().outgoing_cost,
        0,
        "R22 §3.6.3.7: the failed link is no longer preferred"
    );
    assert_eq!(nwk.resolve_next_hop(PEER), Ok(NEXT_HOP));

    // The neighbour's next Link Status listing us restores the link.
    let mut payload = [0u8; 4];
    payload[0] = 0x61; // first + last frame, one entry
    payload[1..3].copy_from_slice(&OUR_ADDR.0.to_le_bytes());
    payload[3] = 0x22;
    nwk.handle_link_status(PEER, &payload);
    assert_eq!(nwk.resolve_next_hop(PEER), Ok(PEER));
}

#[test]
#[cfg(feature = "router")]
fn a_noack_without_an_alternative_starts_route_discovery() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut nwk, PEER, 2);
    nwk.mac.set_tx_failures(1);

    let result = block_on(nwk.nlde_data_request(PEER, 30, &[0x01], false, true));
    assert_eq!(result.err(), Some(NwkStatus::RouteError));
    assert_eq!(nwk.neighbors.find_by_short(PEER).unwrap().outgoing_cost, 0);

    // The penalised link no longer counts as confirmed: the next frame
    // discovers a route first and still goes out best effort.
    block_on(nwk.nlde_data_request(PEER, 30, &[0x02], false, true)).unwrap();
    assert!(nwk.routing.has_active_discovery(PEER));
    assert_eq!(route_request_count(&nwk), 1);
    let history = nwk.mac.tx_history();
    assert_eq!(tx_short_dst(history.last().unwrap()), Some(PEER));
}

#[test]
#[cfg(feature = "router")]
fn a_relay_noack_takes_the_route_before_reporting_a_failure() {
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut relay, PEER, 2);
    relay.routing.update_route(PEER, NEXT_HOP, 2).unwrap();
    relay.mac.set_tx_failures(1);

    let header = frame(NwkFrameType::Data, ORIGIN, PEER);
    block_on(relay.relay_frame(&header, &[0x01], ORIGIN)).expect("relayed via the route");
    let history = relay.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(NEXT_HOP));
    assert!(relay.pending_route_errors.is_empty(), "no Network Status");
    assert_eq!(
        relay.neighbors.find_by_short(PEER).unwrap().outgoing_cost,
        0
    );
}

#[test]
#[cfg(feature = "router")]
fn a_fresh_router_is_never_stranded_from_the_coordinator() {
    // The ESP32-H2 join failure: the discovered route to the TC failed
    // with a NoAck, its relay then reported "no route", and every
    // commissioning frame to 0x0000 (which may not discover) ended in
    // RouteError until Request-Key gave up.
    let coordinator = ShortAddress::COORDINATOR;
    let mut nwk = freshly_joined_router();
    nwk.routing.update_route(coordinator, NEXT_HOP, 7).unwrap();
    nwk.mac.set_tx_failures(1);

    block_on(nwk.nlde_data_request(coordinator, 30, &[0x01], false, false))
        .expect("the parent carries the frame the failed route could not");
    // The mock records delivered frames only: the route's NoAck left no
    // entry, the parent took the same frame.
    let sent: std::vec::Vec<_> = nwk.mac.tx_history().iter().map(tx_short_dst).collect();
    assert_eq!(sent, [Some(PARENT)]);

    // The relay's Network Status removes the route: the parent, the tree
    // hop towards the root, still reaches the coordinator.
    nwk.routing.remove(coordinator);
    assert_eq!(nwk.resolve_next_hop(coordinator), Ok(PARENT));
    nwk.mac.clear_tx_history();
    block_on(nwk.nlde_data_request(coordinator, 30, &[0x02], false, false)).unwrap();
    assert_eq!(tx_short_dst(&nwk.mac.tx_history()[0]), Some(PARENT));

    // A NoAck from the parent itself penalises it but cannot strand us.
    nwk.mac.set_tx_failures(1);
    assert_eq!(
        block_on(nwk.nlde_data_request(coordinator, 30, &[0x03], false, false)).err(),
        Some(NwkStatus::RouteError)
    );
    assert_eq!(nwk.resolve_next_hop(coordinator), Ok(PARENT));
    assert_eq!(nwk.resolve_next_hop(PARENT), Ok(PARENT));
    block_on(nwk.nlde_data_request(coordinator, 30, &[0x04], false, false)).unwrap();
    block_on(nwk.send_route_record(coordinator, &[]))
        .expect("NWK commands to the TC take the parent too");
    let history = nwk.mac.tx_history();
    assert_eq!(tx_short_dst(&history[history.len() - 2]), Some(PARENT));
    assert_eq!(tx_short_dst(history.last().unwrap()), Some(PARENT));
}

#[test]
#[cfg(feature = "router")]
fn the_parent_carries_coordinator_traffic_while_a_route_is_discovered() {
    let coordinator = ShortAddress::COORDINATOR;
    let mut nwk = freshly_joined_router();

    block_on(nwk.nlde_data_request(coordinator, 30, &[0x01], false, true))
        .expect("not dropped while discovering");
    let history = nwk.mac.tx_history();
    assert_eq!(history.len(), 2);
    assert_eq!(tx_frame(&history[0]).1, NwkCommandId::RouteRequest as u8);
    assert_eq!(tx_short_dst(&history[1]), Some(PARENT));
    assert!(nwk.routing.has_active_discovery(coordinator));

    // A broadcast (Device_annce, permit joining) is never "unconfirmed":
    // it neither discovers a route nor warns about a missing one.
    nwk.mac.clear_tx_history();
    for broadcast in [ShortAddress(0xFFFD), ShortAddress(0xFFFC)] {
        assert!(!nwk.direct_hop_unconfirmed(broadcast, ShortAddress::BROADCAST));
        block_on(nwk.nlde_data_request(broadcast, 30, &[0x02], false, true)).unwrap();
    }
    assert!(
        nwk.mac
            .tx_history()
            .iter()
            .all(|tx| tx_frame(tx).0.frame_control.frame_type == NwkFrameType::Data as u8)
    );
    // Only the coordinator, the root every parent leads to, falls back.
    assert_eq!(nwk.resolve_next_hop(FAR), Err(NwkStatus::RouteError));
    let mut orphan = node(DeviceType::Router, OUR_ADDR);
    orphan.nib.parent_address = ShortAddress(0xFFFF);
    assert_eq!(
        orphan.resolve_next_hop(coordinator),
        Err(NwkStatus::RouteError)
    );

    // A frame the parent relayed to us is never handed back to it.
    let mut relay = freshly_joined_router();
    let header = frame(NwkFrameType::Data, PEER, coordinator);
    assert_eq!(
        block_on(relay.relay_frame(&header, &[0xAA], PARENT)).err(),
        Some(NwkStatus::RouteError)
    );
    assert!(
        relay
            .mac
            .tx_history()
            .iter()
            .all(|tx| tx_frame(tx).0.frame_control.frame_type != NwkFrameType::Data as u8)
    );
}

#[test]
#[cfg(feature = "router")]
fn a_relay_prefers_the_route_over_a_one_way_neighbour() {
    // The hardware failure: relaying to the coordinator straight over a
    // link it never ACKs, while a many-to-one route via a good router
    // exists, ended in NoAck and Network Status storms.
    let coordinator = ShortAddress(0x0000);
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut relay, coordinator, 7);
    relay
        .routing
        .update_route_many_to_one(
            coordinator,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();

    let header = frame(NwkFrameType::Data, PEER, coordinator);
    block_on(relay.relay_frame(&header, &[0x01], PEER)).unwrap();
    let sent: std::vec::Vec<_> = relay.mac.tx_history().iter().map(tx_short_dst).collect();
    assert_eq!(sent.last(), Some(&Some(NEXT_HOP)));
    assert!(!sent.contains(&Some(coordinator)));
}

#[test]
#[cfg(feature = "router")]
fn a_router_relaying_to_an_unroutable_destination_discovers_or_reports() {
    // discover_route set: the relay starts discovery itself.
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    let mut header = frame(NwkFrameType::Data, PEER, FAR);
    header.frame_control.discover_route = 1;
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x01], &mut buf);
    assert!(block_on(relay.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(relay.routing.has_active_discovery(FAR));
    assert!(relay.pending_route_errors.is_empty());

    // discover_route clear: the originator learns there is no route.
    let mut relay = node(DeviceType::Router, OUR_ADDR);
    let len = encode(&frame(NwkFrameType::Data, PEER, FAR), &[0x01], &mut buf);
    assert!(block_on(relay.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert!(!relay.routing.has_active_discovery(FAR));
    assert!(
        relay
            .mac
            .tx_history()
            .iter()
            .all(|record| tx_short_dst(record) != Some(ShortAddress(0x0000))),
        "an unroutable relay never falls back to the parent"
    );
    assert_eq!(relay.pending_route_errors.len(), 1);
    assert_eq!(relay.pending_route_errors[0].destination, PEER);
    assert_eq!(relay.pending_route_errors[0].failed_destination, FAR);
    assert_eq!(
        relay.pending_route_errors[0].status_code,
        crate::frames::NetworkStatusCommand::NO_ROUTE_AVAILABLE
    );
}

#[test]
fn an_unauthenticated_announce_is_ignored_on_a_secured_network() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.security_enabled = true;

    nwk.note_announced_address(FAR, [9u8; 8]);

    assert_eq!(nwk.find_ieee_by_short(FAR), None);
    assert!(nwk.take_command_outcome().is_none());
}

#[test]
#[cfg(feature = "router")]
fn an_announce_never_rewrites_a_child_mapping() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.permit_joining = true;
    let child_ieee = [7u8; 8];
    let child = nwk
        .handle_child_association(child_ieee, 0x80)
        .expect("the child associates");
    // A provisional child announced elsewhere is dropped instead (see
    // `an_unauthenticated_child_announced_elsewhere_is_dropped_at_once`).
    assert!(nwk.authorize_child(child));

    nwk.note_announced_address(FAR, child_ieee);

    let entry = nwk
        .neighbor_table()
        .find_by_ieee(&child_ieee)
        .expect("the child stays in the neighbor table");
    assert_eq!(
        entry.network_address, child,
        "only join/rejoin/conflict processing may move a child"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_full_routing_table_reclaims_its_least_recently_used_idle_route() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    for index in 0..crate::routing::MAX_ROUTES as u16 {
        router
            .routing
            .update_route(ShortAddress(0x1000 + index), NEXT_HOP, 1)
            .unwrap();
        router.routing.age_by(1);
    }
    router
        .routing
        .age_by(crate::routing::ROUTE_EVICTION_MIN_AGE_SECS);
    // The oldest route is still carrying traffic; the second oldest is not.
    router.routing.note_used(ShortAddress(0x1000), NEXT_HOP);

    router
        .routing
        .update_route(FAR, PEER, 2)
        .expect("an idle Active route is reclaimed for a new one");
    assert_eq!(router.routing.next_hop(FAR), Some(PEER));
    assert_eq!(
        router.routing.next_hop(ShortAddress(0x1000)),
        Some(NEXT_HOP)
    );
    assert_eq!(
        router.routing.next_hop(ShortAddress(0x1001)),
        None,
        "the least recently used route made room"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_many_to_one_route_is_never_reclaimed_or_expired() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            1,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    for index in 1..crate::routing::MAX_ROUTES as u16 {
        router
            .routing
            .update_route(ShortAddress(0x1000 + index), NEXT_HOP, 1)
            .unwrap();
    }
    router.routing.age_by(u16::MAX);

    for index in 1..crate::routing::MAX_ROUTES as u16 {
        router
            .routing
            .update_route(ShortAddress(0x2000 + index), PEER, 1)
            .expect("idle normal routes make room");
    }
    assert!(
        router.routing.update_route(FAR, PEER, 1).is_err(),
        "neither the fresh routes nor the many-to-one route are displaced"
    );
    let concentrator = router
        .routing
        .get_entry(CONCENTRATOR)
        .expect("the many-to-one route is never displaced");
    assert!(concentrator.many_to_one);

    router.tick_router_maintenance(crate::routing::ROUTE_EXPIRY_SECS + 1);
    assert!(
        router.routing.get_entry(CONCENTRATOR).is_some(),
        "nor expired: only the concentrator's next MTOR refreshes it"
    );
    assert_eq!(router.routing.len(), 1, "every idle normal route expired");
}

#[test]
#[cfg(feature = "router")]
fn idle_routes_expire_while_routes_carrying_traffic_stay() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    router.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    router.routing.update_route(BEYOND, NEXT_HOP, 1).unwrap();

    router.tick_router_maintenance(crate::routing::ROUTE_EXPIRY_SECS - 100);
    block_on(router.nlde_data_request(FAR, 30, &[0x01], false, false))
        .expect("the acknowledged frame refreshes its route");
    router.tick_router_maintenance(200);

    assert_eq!(router.routing.next_hop(FAR), Some(NEXT_HOP));
    assert_eq!(
        router.routing.next_hop(BEYOND),
        None,
        "a route unused for ROUTE_EXPIRY_SECS is retired"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_unicast_refreshes_the_route_it_used() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    router.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    router.routing.age_by(500);

    let mut header = frame(NwkFrameType::Data, PEER, FAR);
    header.radius = 5;
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0xB0], &mut buf);
    let _ = block_on(router.process_incoming_nwk_frame(&buf[..len], 200));

    assert_eq!(tx_short_dst(&router.mac.tx_history()[0]), Some(NEXT_HOP));
    assert_eq!(router.routing.get_entry(FAR).unwrap().age, 0);
}

#[test]
#[cfg(feature = "router")]
fn a_noack_withdraws_a_router_childs_presumed_link() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);
    let child = parent.neighbors.find_by_short(STALE_CHILD).unwrap();
    assert!(
        child.is_confirmed_direct_hop(),
        "a fresh router child is a direct hop before its first Link Status"
    );

    let _ = parent.note_link_failure(FAR, STALE_CHILD);

    assert!(
        !parent
            .neighbors
            .find_by_short(STALE_CHILD)
            .unwrap()
            .is_confirmed_direct_hop(),
        "the NoAck penalty applies to a router child as well"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_router_childs_link_status_decides_whether_it_is_a_direct_hop() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);

    // A complete Link Status that does not list us: it does not hear us.
    let mut omits_us = [0u8; 4];
    omits_us[0] = 0x61;
    omits_us[1..3].copy_from_slice(&0x0001u16.to_le_bytes());
    omits_us[3] = 0x11;
    parent.handle_link_status(STALE_CHILD, &omits_us);
    assert!(
        !parent
            .neighbors
            .find_by_short(STALE_CHILD)
            .unwrap()
            .is_confirmed_direct_hop()
    );

    let mut lists_us = [0u8; 4];
    lists_us[0] = 0x61;
    lists_us[1..3].copy_from_slice(&OUR_ADDR.0.to_le_bytes());
    lists_us[3] = 0x22;
    parent.handle_link_status(STALE_CHILD, &lists_us);
    assert!(
        parent
            .neighbors
            .find_by_short(STALE_CHILD)
            .unwrap()
            .is_confirmed_direct_hop()
    );
}

#[test]
#[cfg(feature = "router")]
fn a_fresh_router_child_stays_a_direct_hop_only_within_its_link_status_allowance() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);
    let confirmed = |nwk: &NwkLayer<MockMac>| {
        nwk.neighbors
            .find_by_short(STALE_CHILD)
            .is_some_and(|child| child.is_confirmed_direct_hop())
    };

    let allowance =
        u16::from(crate::neighbor::ROUTER_AGE_LIMIT) * crate::neighbor::LINK_STATUS_PERIOD_SECS;
    let _ = maintain(&mut parent, allowance);
    assert!(
        confirmed(&parent),
        "no route discovery for a fresh router child"
    );
    let _ = maintain(&mut parent, crate::neighbor::LINK_STATUS_PERIOD_SECS);
    assert!(
        !confirmed(&parent),
        "R22 §3.6.3.4.3: its link is now unknown"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_silent_router_child_ages_out_with_its_routes() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);
    parent.routing.update_route(BEYOND, STALE_CHILD, 2).unwrap();

    let evicted = maintain(&mut parent, crate::ROUTER_CHILD_SILENCE_SECS - 1);
    assert!(evicted.is_empty());
    assert!(parent.neighbors.find_by_short(STALE_CHILD).is_some());

    let evicted = maintain(&mut parent, 1);
    assert_eq!(evicted.as_slice(), &[STALE_CHILD]);
    assert!(parent.neighbors.find_by_short(STALE_CHILD).is_none());
    assert_eq!(parent.routing.next_hop(BEYOND), None);
}

#[test]
#[cfg(feature = "router")]
fn a_router_child_that_keeps_transmitting_is_not_aged_out() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);
    for _ in 0..4 {
        let _ = maintain(&mut parent, crate::ROUTER_CHILD_SILENCE_SECS - 1);
        parent.neighbors.find_by_short_mut(STALE_CHILD).unwrap().age = 0;
    }
    assert!(parent.neighbors.find_by_short(STALE_CHILD).is_some());
}

#[test]
#[cfg(feature = "router")]
fn a_full_neighbour_table_reuses_a_stale_router_child() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    restored_router_child(&mut parent);
    for index in 1..crate::neighbor::MAX_NEIGHBORS as u16 {
        assert!(parent.restore_child(
            [0x10, index as u8, 0, 0, 0, 0, 0, 1],
            ShortAddress(0x6000 + index),
            false,
            true,
            false,
            crate::frames::ED_TIMEOUT_ENUM_DEFAULT,
        ));
    }
    assert!(!parent.neighbors.has_child_slot());

    for _ in 0..=crate::neighbor::ROUTER_AGE_LIMIT {
        parent.neighbors.age_router_link_status();
    }
    assert!(parent.neighbors.has_child_slot());
    let incoming = crate::neighbor::NeighborEntry::new_from_annce(FAR, [0x77; 8]);
    parent
        .neighbors
        .add_or_update(incoming)
        .expect("R22 §3.6.3.4.3: the stale router child's entry is reused");
    assert!(parent.neighbors.find_by_short(STALE_CHILD).is_none());
    assert!(parent.neighbors.find_by_short(FAR).is_some());
}

#[test]
#[cfg(feature = "router")]
fn a_leave_indication_purges_routes_to_and_through_the_leaver() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    router.routing.update_route(PEER, PEER, 1).unwrap();
    router.routing.update_route(FAR, PEER, 2).unwrap();
    router.routing.update_route(BEYOND, NEXT_HOP, 2).unwrap();

    let leave = crate::frames::LeaveCommand {
        remove_children: false,
        request: false,
        rejoin: false,
    };
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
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
    let _ = block_on(router.process_incoming_nwk_frame(&buf[..len], 200));

    assert_eq!(router.routing.next_hop(PEER), None);
    assert_eq!(router.routing.next_hop(FAR), None);
    assert_eq!(router.routing.next_hop(BEYOND), Some(NEXT_HOP));
}

#[test]
#[cfg(feature = "router")]
fn removing_a_departed_device_purges_its_routes() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.update_address_map(FAR, [0x22; 8]);
    router.routing.update_route(FAR, NEXT_HOP, 2).unwrap();
    router.routing.update_route(BEYOND, FAR, 3).unwrap();

    router.remove_neighbor(FAR);

    assert_eq!(router.routing.next_hop(FAR), None);
    assert_eq!(router.routing.next_hop(BEYOND), None);
}

#[test]
#[cfg(feature = "router")]
fn stochastic_child_addresses_are_random_across_rejoins() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    let ieee = [0x9A, 0x20, 1, 2, 3, 4, 5, 6];
    let mut drawn = heapless::Vec::<u16, 8>::new();
    for _ in 0..8 {
        drawn.push(parent.assign_child_address(&ieee).0).unwrap();
    }
    for (i, a) in drawn.iter().enumerate() {
        for b in &drawn[i + 1..] {
            assert!(
                a.abs_diff(*b) > 16,
                "R22 §3.6.1.7 requires random addresses, got {drawn:04X?}"
            );
        }
    }
}

#[test]
#[cfg(feature = "router")]
fn a_stochastic_child_address_avoids_addresses_already_in_use() {
    let ieee = [0x9A, 0x20, 1, 2, 3, 4, 5, 6];
    let first = node(DeviceType::Router, OUR_ADDR).assign_child_address(&ieee);

    let mut mapped = node(DeviceType::Router, OUR_ADDR);
    mapped.update_address_map(first, [0x33; 8]);
    assert_ne!(mapped.assign_child_address(&ieee), first);

    let mut routed = node(DeviceType::Router, OUR_ADDR);
    routed.routing.update_route(first, NEXT_HOP, 1).unwrap();
    assert_ne!(routed.assign_child_address(&ieee), first);

    let mut own = node(DeviceType::Router, OUR_ADDR);
    own.update_address_map(first, ieee);
    assert_eq!(
        own.assign_child_address(&ieee),
        first,
        "the child's own previous address is not a conflict"
    );
}

#[test]
#[cfg(feature = "router")]
fn one_hop_link_status_does_not_exhaust_the_broadcast_transaction_table() {
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    link_status_burst(&mut router, crate::routing::MAX_BTR as u16 + 4);
    assert!(!router.btr.is_full());

    let mut header = frame(NwkFrameType::Data, ORIGIN, ShortAddress::BROADCAST);
    header.seq_number = 0x42;
    header.radius = 5;
    let on_air = frame_with_network_key(&header, &[0xB0], NETWORK_KEY, KEY_SEQ, 10);
    assert!(
        block_on(router.process_incoming_nwk_frame(&on_air, 200)).is_some(),
        "a multi-hop broadcast is still admitted after a Link Status burst"
    );
    assert!(router.btr.is_duplicate(ORIGIN, 0x42));
}

#[test]
#[cfg(feature = "router")]
fn a_retransmitted_link_status_is_rejected_by_its_frame_counter() {
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut neighbour = secured_node(DeviceType::Router, NEXT_HOP, [0x44; 8]);
    neighbour_with_cost(&mut neighbour, OUR_ADDR, 1);
    block_on(neighbour.send_link_status()).unwrap();
    let on_air = recorded_frame(&neighbour, 0);

    let _ = block_on(router.process_incoming_nwk_frame_from(&on_air, 220, Some(NEXT_HOP)));
    router.neighbors.age_router_link_status();
    let _ = block_on(router.process_incoming_nwk_frame_from(&on_air, 220, Some(NEXT_HOP)));

    assert_eq!(
        router
            .neighbors
            .find_by_short(NEXT_HOP)
            .unwrap()
            .link_status_age,
        1,
        "the verbatim copy is not processed a second time"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_radius_one_broadcast_is_still_recorded() {
    let mut router = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    let mut header = frame(NwkFrameType::Data, ORIGIN, ShortAddress::BROADCAST);
    header.seq_number = 0x43;
    header.radius = 1;
    let on_air = frame_with_network_key(&header, &[0xB0], NETWORK_KEY, KEY_SEQ, 11);
    let _ = block_on(router.process_incoming_nwk_frame_from(&on_air, 200, Some(PEER)));
    assert!(router.btr.is_duplicate(ORIGIN, 0x43));
}

#[test]
#[cfg(feature = "router")]
fn a_router_child_announcing_a_new_address_is_retired_with_its_routes() {
    // ZBT-1 field state: former router child 0x2E4D rejoined elsewhere as
    // 0xD724, yet stayed a Child and the next hop of an Active route.
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    router_child(&mut nwk, MOVED_OLD, MOVED_IEEE);
    nwk.routing.update_route(BEYOND, MOVED_OLD, 3).unwrap();
    nwk.routing.update_route(MOVED_OLD, MOVED_OLD, 1).unwrap();
    nwk.routing.update_route(PEER, NEXT_HOP, 2).unwrap();

    nwk.note_announced_address(MOVED_NEW, MOVED_IEEE);

    assert!(
        nwk.neighbors.find_by_short(MOVED_OLD).is_none(),
        "R22 §2.4.3.1.11: the old short address no longer names the device"
    );
    assert_eq!(nwk.find_short_by_ieee(&MOVED_IEEE), Some(MOVED_NEW));
    assert_eq!(nwk.routing.next_hop(BEYOND), None, "next hop is gone");
    assert_eq!(nwk.routing.next_hop(MOVED_OLD), None);
    assert_eq!(nwk.routing.next_hop(PEER), Some(NEXT_HOP), "unrelated");
}

#[test]
#[cfg(feature = "router")]
fn the_new_address_of_a_known_router_is_learned_from_its_link_status() {
    // The Device_annce may be missed; the moved router's next
    // authenticated Link Status names the same IEEE at its new address.
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    router_child(&mut nwk, MOVED_OLD, MOVED_IEEE);
    nwk.routing.update_route(BEYOND, MOVED_OLD, 3).unwrap();

    let header = frame(NwkFrameType::Command, MOVED_NEW, ShortAddress(0xFFFC));
    nwk.observe_transmitting_neighbor(
        &header,
        MOVED_NEW,
        200,
        Some(MOVED_IEEE),
        Some(NwkCommandId::LinkStatus as u8),
    );

    assert!(nwk.neighbors.find_by_short(MOVED_OLD).is_none());
    let moved = nwk
        .neighbors
        .find_by_short(MOVED_NEW)
        .expect("the router is learned at its new address");
    assert_eq!(moved.ieee_address, MOVED_IEEE);
    assert_eq!(
        moved.relationship,
        crate::neighbor::Relationship::Sibling,
        "it joined through another parent"
    );
    assert_eq!(nwk.routing.next_hop(BEYOND), None);
}

#[test]
#[cfg(feature = "router")]
fn a_sibling_that_moves_takes_no_stale_route_along() {
    // ESP32-H2 field state: 0x2E4D kept as Sibling plus an Active route
    // 0x2E4D -> 0x2E4D after the device became 0xD724.
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.update_neighbor_address(MOVED_OLD, MOVED_IEEE);
    nwk.neighbors
        .find_by_short_mut(MOVED_OLD)
        .unwrap()
        .device_type = crate::neighbor::NeighborDeviceType::Router;
    nwk.routing.update_route(MOVED_OLD, MOVED_OLD, 1).unwrap();

    nwk.note_announced_address(MOVED_NEW, MOVED_IEEE);

    let moved = nwk.neighbors.find_by_ieee(&MOVED_IEEE).unwrap();
    assert_eq!(moved.network_address, MOVED_NEW);
    assert_eq!(nwk.routing.next_hop(MOVED_OLD), None);
}

#[test]
#[cfg(feature = "router")]
fn a_route_to_a_former_address_is_dropped_when_the_device_reannounces() {
    // TLSR field state: an Active route to 0x7E31, ZBT-1's previous
    // address, learned from its route request, outlived its rejoin as
    // 0x7E32.
    let old = ShortAddress(0x7E31);
    let new = ShortAddress(0x7E32);
    let ieee = [0x5A; 8];
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.update_address_map(old, ieee);
    nwk.routing.update_route(old, NEXT_HOP, 4).unwrap();

    nwk.note_announced_address(new, ieee);

    assert_eq!(nwk.routing.next_hop(old), None);
    assert_eq!(nwk.find_ieee_by_short(old), None);
    assert_eq!(nwk.find_short_by_ieee(&ieee), Some(new));
}

#[test]
#[cfg(feature = "router")]
fn an_originated_noack_drops_the_route_through_the_failed_hop() {
    // R22 §3.6.3.7.1: a router removes a routing-table entry whose link
    // failed; an originated frame must not keep a dead next hop Active.
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut nwk, NEXT_HOP, 2);
    nwk.routing.update_route(FAR, NEXT_HOP, 3).unwrap();
    nwk.mac.set_tx_failures(1);

    let result = block_on(nwk.nlde_data_request(FAR, 30, &[0x01], false, false));

    assert_eq!(result.err(), Some(NwkStatus::RouteError));
    assert_eq!(nwk.routing.next_hop(FAR), None);
}

#[test]
#[cfg(not(feature = "router"))]
fn an_end_device_announce_never_rewrites_the_parent_mapping() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    let parent_ieee = [0xAA; 8];
    let mut parent =
        crate::neighbor::NeighborEntry::new_from_annce(ShortAddress(0x0000), parent_ieee);
    parent.relationship = crate::neighbor::Relationship::Parent;
    parent.active = true;
    nwk.neighbors.add_or_update(parent).unwrap();

    nwk.note_announced_address(FAR, parent_ieee);

    assert_eq!(
        nwk.find_short_by_ieee(&parent_ieee),
        Some(ShortAddress(0x0000))
    );
}

#[test]
#[cfg(feature = "router")]
fn a_last_hop_source_route_to_a_sleeping_child_is_buffered_indirectly() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.permit_joining = true;
    // Capability information without the rx-on-when-idle bit: a real
    // sleeping end device that joined through us.
    let child = nwk
        .handle_child_association([7u8; 8], 0x80)
        .expect("the child associates");

    // A source route whose last relay is this device: the next hop is the
    // destination itself, i.e. the sleeping child.
    let mut header = frame(NwkFrameType::Data, PEER, child);
    header.frame_control.source_route = true;
    let mut relay_list = heapless::Vec::new();
    relay_list.push(OUR_ADDR).unwrap();
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 1,
        relay_index: 0,
        relay_list,
    });
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x01], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(
        nwk.mac.tx_history().is_empty(),
        "a sleeping child cannot receive a direct source-routed relay either"
    );
    assert!(
        nwk.indirect_queue().has_pending(child),
        "the source-routed frame must wait for the child's poll"
    );
    assert_eq!(
        nwk.mac.indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), true))
    );
}

#[test]
#[cfg(feature = "router")]
fn a_buffered_secured_source_route_reserves_one_frame_counter() {
    let mut nwk = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    assert!(
        nwk.nib
            .set_frame_counter_reservation(RESERVED_FLOOR, RESERVED_FLOOR + 8)
    );
    nwk.nib.permit_joining = true;
    let child = nwk
        .handle_child_association([7u8; 8], 0x80)
        .expect("the child associates");

    let mut header = frame(NwkFrameType::Data, PEER, child);
    header.frame_control.security = true;
    header.frame_control.source_route = true;
    let mut relay_list = heapless::Vec::new();
    relay_list.push(OUR_ADDR).unwrap();
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 1,
        relay_index: 0,
        relay_list,
    });

    assert!(block_on(nwk.relay_frame(&header, &[0x01], header.src_addr)).is_ok());
    assert!(nwk.mac.tx_history().is_empty());
    assert!(nwk.indirect_queue().has_pending(child));
    assert_eq!(
        nwk.nib.outgoing_frame_counter,
        RESERVED_FLOOR + 1,
        "the buffered secured frame owns its reserved outgoing counter"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_source_routed_relay_to_an_announced_neighbour_still_goes_out_directly() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    // A Device_annce only carries the address pair, so the entry keeps the
    // default `rx_on_when_idle == false`. It is a sibling, not our child,
    // and must still be relayed to directly.
    nwk.update_neighbor_address(FAR, [9u8; 8]);

    let mut header = frame(NwkFrameType::Data, PEER, FAR);
    header.frame_control.source_route = true;
    let mut relay_list = heapless::Vec::new();
    relay_list.push(OUR_ADDR).unwrap();
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 1,
        relay_index: 0,
        relay_list,
    });
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x01], &mut buf);

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert_eq!(nwk.mac.tx_history().len(), 1);
    assert_eq!(tx_short_dst(&nwk.mac.tx_history()[0]), Some(FAR));
    assert!(!nwk.indirect_queue().has_pending(FAR));
}

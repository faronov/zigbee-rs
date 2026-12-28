//! Route discovery replies, Network Status, Leave and End Device Timeout
//! responses.

use super::*;

#[test]
#[cfg(feature = "router")]
fn a_parent_answers_a_route_request_for_its_end_device_child() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association([0x5C; 8], 0x80)
        .expect("the end device joins");
    neighbour_with_cost(&mut parent, PEER, 1);

    let on_air = rreq_on_air(ORIGIN, 0x31, 5, &standard_rreq(0x2A, child, 3));
    assert!(block_on(parent.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(parent.process_pending_routing());

    let replies = sent_route_replies(&parent);
    assert_eq!(replies.len(), 1, "the parent answers for its child");
    let (mac_dst, header, rrep) = &replies[0];
    assert_eq!(
        *mac_dst, PEER,
        "the reply goes to the neighbour the request came from"
    );
    assert_eq!(header.dst_addr, PEER);
    assert_eq!(rrep.route_request_id, 0x2A, "the real request ID is echoed");
    assert_eq!(rrep.originator, ORIGIN);
    assert_eq!(
        rrep.responder, child,
        "the responder is the end-device child"
    );
    assert_eq!(rrep.path_cost, 0, "the reply starts with zero cost");
    assert_eq!(
        sent_route_requests(&parent),
        0,
        "an answered request is not propagated further"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_router_with_only_a_cached_route_forwards_instead_of_answering() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    router.routing.update_route(FAR, NEXT_HOP, 2).unwrap();

    let on_air = rreq_on_air(ORIGIN, 0x32, 5, &standard_rreq(0x11, FAR, 0));
    assert!(block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER))).is_none());
    block_on(router.process_pending_routing());
    drain_scheduled_broadcasts(&mut router);

    assert!(
        sent_route_replies(&router).is_empty(),
        "a cached route does not entitle a router to answer for the destination"
    );
    assert!(
        sent_route_requests(&router) > 0,
        "the request keeps flooding"
    );
    let (_, forwarded) = parse_rreq(&recorded_frame(&router, 0));
    assert_eq!(
        forwarded.path_cost, 1,
        "the forward carries the accumulated cost"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_route_reply_matching_no_discovery_is_dropped() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 1);
    let on_air = rreq_on_air(ORIGIN, 0x33, 5, &standard_rreq(9, FAR, 0));
    block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER)));
    block_on(router.process_pending_routing());
    let sent = router.mac.tx_history().len();

    // Same request ID, another originator; same originator, another ID.
    for rrep in [reply(9, CONCENTRATOR, FAR, 1), reply(10, ORIGIN, FAR, 1)] {
        let bytes = rrep_on_air(NEXT_HOP, OUR_ADDR, &rrep);
        assert!(
            block_on(router.process_incoming_nwk_frame_from(&bytes, 255, Some(NEXT_HOP))).is_none()
        );
        block_on(router.process_pending_routing());
    }

    assert_eq!(
        router.routing.next_hop(FAR),
        None,
        "no route from an unmatched reply"
    );
    assert_eq!(
        router.mac.tx_history().len(),
        sent,
        "and nothing is forwarded"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_relayed_route_reply_retraces_the_discovery_sender_with_accumulated_cost() {
    const DETOUR: ShortAddress = ShortAddress(0x5555);
    let mut router = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut router, PEER, 1);
    neighbour_with_cost(&mut router, NEXT_HOP, 2);
    let on_air = rreq_on_air(ORIGIN, 0x34, 5, &standard_rreq(9, FAR, 0));
    block_on(router.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER)));
    block_on(router.process_pending_routing());
    // Whatever the routing table says about the originator later, the
    // reply follows the path the request actually took.
    router.routing.update_route(ORIGIN, DETOUR, 1).unwrap();
    router.nib.parent_address = DETOUR;

    let bytes = rrep_on_air(NEXT_HOP, OUR_ADDR, &reply(9, ORIGIN, FAR, 4));
    assert!(
        block_on(router.process_incoming_nwk_frame_from(&bytes, 255, Some(NEXT_HOP))).is_none()
    );
    block_on(router.process_pending_routing());

    let entry = router
        .routing
        .get_entry(FAR)
        .expect("the forward route is installed");
    assert_eq!(entry.next_hop, NEXT_HOP);
    assert_eq!(
        entry.path_cost,
        4 + 2,
        "reply cost plus our link to its sender"
    );
    let replies = sent_route_replies(&router);
    assert_eq!(replies.len(), 1);
    let (mac_dst, _, rrep) = &replies[0];
    assert_eq!(
        *mac_dst, PEER,
        "the discovery entry's sender, not a route or the parent"
    );
    assert_eq!(rrep.route_request_id, 9);
    assert_eq!(rrep.originator, ORIGIN);
    assert_eq!(rrep.responder, FAR);
    assert_eq!(
        rrep.path_cost, 6,
        "the forwarded reply carries the accumulated cost"
    );
}

#[test]
#[cfg(feature = "router")]
fn the_originator_keeps_the_cheapest_route_reply() {
    let mut origin = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut origin, PEER, 1);
    neighbour_with_cost(&mut origin, NEXT_HOP, 1);
    let id = block_on(origin.discover_route(FAR)).expect("the discovery starts");

    let deliver = |nwk: &mut NwkLayer<MockMac>, from: ShortAddress, cost: u8| {
        let bytes = rrep_on_air(from, OUR_ADDR, &reply(id, OUR_ADDR, FAR, cost));
        assert!(block_on(nwk.process_incoming_nwk_frame_from(&bytes, 255, Some(from))).is_none());
    };
    deliver(&mut origin, PEER, 4);
    assert_eq!(origin.routing.next_hop(FAR), Some(PEER));
    assert_eq!(origin.routing.get_entry(FAR).unwrap().path_cost, 5);

    deliver(&mut origin, NEXT_HOP, 1);
    assert_eq!(
        origin.routing.next_hop(FAR),
        Some(NEXT_HOP),
        "a cheaper reply wins"
    );
    assert_eq!(origin.routing.get_entry(FAR).unwrap().path_cost, 2);

    deliver(&mut origin, PEER, 1);
    assert_eq!(
        origin.routing.next_hop(FAR),
        Some(NEXT_HOP),
        "an equal-cost later reply does not displace the accepted one"
    );
    deliver(&mut origin, PEER, 7);
    assert_eq!(origin.routing.next_hop(FAR), Some(NEXT_HOP));
    assert!(
        origin.pending_route_replies.is_empty(),
        "the originator forwards nothing"
    );
}

#[test]
#[cfg(feature = "router")]
fn send_route_reply_names_the_recorded_route_request_id() {
    let mut dest = node(DeviceType::Router, OUR_ADDR);
    assert_eq!(
        block_on(dest.send_route_reply(PEER, ORIGIN, 0)),
        Err(NwkStatus::InvalidRequest),
        "a reply with no discovery to answer cannot be correlated"
    );

    let on_air = rreq_on_air(ORIGIN, 0x35, 5, &standard_rreq(0x4D, OUR_ADDR, 0));
    block_on(dest.process_incoming_nwk_frame_from(&on_air, 255, Some(PEER)));
    dest.pending_route_replies.clear();
    block_on(dest.send_route_reply(PEER, ORIGIN, 0)).expect("the reply is sent");
    block_on(dest.send_route_reply_with_id(PEER, ORIGIN, 0x13, 0)).expect("sent");

    let replies = sent_route_replies(&dest);
    assert_eq!(replies.len(), 2);
    assert_eq!(replies[0].2.route_request_id, 0x4D);
    assert_eq!(replies[0].2.responder, OUR_ADDR);
    assert_eq!(replies[1].2.route_request_id, 0x13);
}

/// Four devices, one hop apart in a line: A — B — C ⇢ E, where E is a
/// sleepy end-device child of C and A cannot hear C.
#[test]
#[cfg(feature = "router")]
fn route_discovery_reaches_an_end_device_two_routers_away() {
    const A: ShortAddress = ShortAddress(0x000A);
    const B: ShortAddress = ShortAddress(0x000B);
    const C: ShortAddress = ShortAddress(0x000C);
    let named = |addr: ShortAddress, ieee: u8| {
        let mut nwk = node(DeviceType::Router, addr);
        nwk.nib.ieee_address = [ieee; 8];
        nwk
    };
    let (mut a, mut b, mut c) = (named(A, 0xA1), named(B, 0xB1), named(C, 0xC1));
    c.nib.permit_joining = true;
    let e = c
        .handle_child_association([0xE1; 8], 0x80)
        .expect("E joins C");

    // A floods the Route Request; only B hears it.
    let id = block_on(a.discover_route(e)).expect("A starts discovering E");
    let rreq = recorded_frame(&a, 0);
    assert!(block_on(b.process_incoming_nwk_frame_from(&rreq, 230, Some(A))).is_none());
    block_on(b.process_pending_routing());
    drain_scheduled_broadcasts(&mut b);

    // B's forward reaches C, which answers for its child.
    let forwarded = recorded_frame(&b, 0);
    assert_eq!(parse_rreq(&forwarded).1.path_cost, 1);
    assert!(block_on(c.process_incoming_nwk_frame_from(&forwarded, 230, Some(B))).is_none());
    block_on(c.process_pending_routing());
    drain_scheduled_broadcasts(&mut c);
    assert_eq!(
        sent_route_requests(&c),
        0,
        "C answers instead of flooding further"
    );
    let c_replies = sent_route_replies(&c);
    assert_eq!(c_replies.len(), 1);
    assert_eq!(c_replies[0].0, B);
    assert_eq!(c_replies[0].2.responder, e);
    assert_eq!(c_replies[0].2.route_request_id, id);

    // B carries the reply back to A, adding its link to C.
    let c_tx = c.mac.tx_history().len() - 1;
    let rrep = recorded_frame(&c, c_tx);
    assert!(block_on(b.process_incoming_nwk_frame_from(&rrep, 230, Some(C))).is_none());
    block_on(b.process_pending_routing());
    drain_scheduled_broadcasts(&mut b);
    assert_eq!(b.routing.next_hop(e), Some(C));
    let b_replies = sent_route_replies(&b);
    assert_eq!(b_replies.len(), 1);
    assert_eq!(b_replies[0].0, A);
    assert_eq!(b_replies[0].2.path_cost, 1);

    let b_tx = b.mac.tx_history().len() - 1;
    let rrep = recorded_frame(&b, b_tx);
    assert!(block_on(a.process_incoming_nwk_frame_from(&rrep, 230, Some(B))).is_none());
    assert_eq!(a.routing.next_hop(e), Some(B), "A routes to E through B");
    assert_eq!(a.routing.get_entry(e).unwrap().path_cost, 2);

    // Data now follows the discovered path hop by hop.
    let a_sent = a.mac.tx_history().len();
    block_on(a.nlde_data_request(e, 5, &[0xDA], false, false)).expect("A sends to E");
    let data_record = &a.mac.tx_history()[a_sent];
    assert_eq!(tx_short_dst(data_record), Some(B));
    let data = recorded_frame(&a, a_sent);
    let b_sent = b.mac.tx_history().len();
    assert!(block_on(b.process_incoming_nwk_frame_from(&data, 230, Some(A))).is_none());
    assert_eq!(tx_short_dst(&b.mac.tx_history()[b_sent]), Some(C));
    let relayed = recorded_frame(&b, b_sent);
    assert!(block_on(c.process_incoming_nwk_frame_from(&relayed, 230, Some(B))).is_none());
    assert!(
        c.indirect_queue().has_pending(e),
        "C holds the frame for its sleeping child"
    );
}

#[test]
#[cfg(feature = "router")]
fn network_status_removes_the_failed_route() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.routing.update_route(FAR, NEXT_HOP, 1).unwrap();
    let ns = crate::frames::NetworkStatusCommand {
        status_code: crate::frames::NetworkStatusCommand::NO_ROUTE_AVAILABLE,
        destination: FAR,
    };
    let mut body = [0u8; 4];
    let body_len = ns.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::NetworkStatus, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, PEER, OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(nwk.routing.next_hop(FAR), None);
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "routing maintenance stays inside the NWK layer"
    );
}

#[test]
fn leave_request_from_the_parent_is_reported_to_the_caller() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    let mut payload = [0u8; 32];
    let leave = crate::frames::LeaveCommand {
        remove_children: false,
        request: true,
        rejoin: true,
    };
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, ShortAddress(0x0000), OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));

    assert!(
        indication.is_none(),
        "a NWK command never surfaces as an NLDE-DATA indication"
    );
    assert_eq!(
        nwk.take_command_outcome(),
        Some(NwkCommandOutcome::LeaveRequested {
            src: ShortAddress(0x0000),
            rejoin: true,
            remove_children: false,
        })
    );
    assert!(!nwk.is_joined());
}

#[test]
fn leave_request_from_a_non_parent_is_ignored() {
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
        &frame(NwkFrameType::Command, PEER, OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "an unauthorized leave reports no lifecycle outcome"
    );
    assert!(nwk.is_joined());
}

#[test]
#[cfg(feature = "router")]
fn remove_children_leave_keeps_parent_online_for_the_cascade() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let leave = crate::frames::LeaveCommand {
        remove_children: true,
        request: true,
        rejoin: false,
    };
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, ShortAddress::COORDINATOR, OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(
        nwk.take_command_outcome(),
        Some(NwkCommandOutcome::LeaveRequested {
            src: ShortAddress::COORDINATOR,
            rejoin: false,
            remove_children: true,
        })
    );
    assert!(
        nwk.is_joined(),
        "the current key/network context is needed to send child Leave requests"
    );
}

#[test]
fn unsecured_commands_are_dropped_on_a_secured_network() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.nib.security_enabled = true;
    let leave = crate::frames::LeaveCommand {
        remove_children: false,
        request: true,
        rejoin: false,
    };
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, ShortAddress(0x0000), OUR_ADDR),
        &payload[..payload_len],
        &mut buf,
    );

    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "a forged unsecured leave reports no lifecycle outcome"
    );
    assert!(
        nwk.is_joined(),
        "a forged unsecured leave must not take the device off the network"
    );
}

#[test]
fn ed_timeout_success_stores_masked_parent_information() {
    let mut nwk = negotiating_end_device();
    // Trailing byte from a future revision must be ignored, not rejected.
    deliver_ed_timeout_response(
        &mut nwk,
        ShortAddress(0x0000),
        OUR_ADDR,
        &[0x00, 0xF3, 0x5A],
    );

    assert!(nwk.nib.parent_information_valid);
    assert_eq!(nwk.nib.parent_information, 0x03);
    assert_eq!(nwk.nib.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);
    assert_eq!(
        nwk.nib.requested_end_device_timeout,
        ED_TIMEOUT_ENUM_REQUESTED
    );
}

#[test]
fn ed_timeout_incorrect_value_lowers_only_to_the_default_floor() {
    let mut nwk = negotiating_end_device();
    // Establish prior valid parent information, then refuse a request.
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x00, 0x01]);
    assert!(nwk.nib.parent_information_valid);

    for _ in 0..(ED_TIMEOUT_ENUM_REQUESTED - ED_TIMEOUT_ENUM_DEFAULT + 3) {
        block_on(nwk.send_ed_timeout_request()).unwrap();
        deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x01, 0x02]);
    }

    assert_eq!(
        nwk.nib.requested_end_device_timeout, ED_TIMEOUT_ENUM_DEFAULT,
        "refusals must never walk below the default enumeration"
    );
    assert!(
        nwk.nib.parent_information_valid,
        "a refusal must not invalidate previously accepted parent information"
    );
    assert_eq!(
        nwk.nib.parent_information, 0x01,
        "a refusal must not overwrite prior valid parent information"
    );
}

#[test]
fn ed_timeout_unknown_status_changes_no_state() {
    let mut nwk = negotiating_end_device();
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x7F, 0x03]);

    assert!(!nwk.nib.parent_information_valid);
    assert_eq!(nwk.nib.parent_information, 0);
    assert_eq!(nwk.nib.end_device_timeout, ED_TIMEOUT_ENUM_DEFAULT);
    assert_eq!(
        nwk.nib.requested_end_device_timeout,
        ED_TIMEOUT_ENUM_REQUESTED
    );
}

#[test]
fn unsolicited_and_duplicate_ed_timeout_responses_are_ignored() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.nib.reset_end_device_timeout_negotiation();

    deliver_ed_timeout_response_with_seq(
        &mut nwk,
        ShortAddress(0x0000),
        OUR_ADDR,
        &[0x00, 0x03],
        1,
    );
    assert!(!nwk.nib.parent_information_valid);
    assert_eq!(nwk.nib.end_device_timeout_accepts, 0);

    block_on(nwk.send_ed_timeout_request()).unwrap();
    deliver_ed_timeout_response_with_seq(
        &mut nwk,
        ShortAddress(0x0000),
        OUR_ADDR,
        &[0x00, 0x01],
        2,
    );
    assert!(nwk.nib.parent_information_valid);
    assert_eq!(nwk.nib.parent_information, 0x01);
    assert_eq!(nwk.nib.end_device_timeout_accepts, 1);

    deliver_ed_timeout_response_with_seq(
        &mut nwk,
        ShortAddress(0x0000),
        OUR_ADDR,
        &[0x01, 0x02],
        3,
    );
    assert_eq!(nwk.nib.parent_information, 0x01);
    assert_eq!(nwk.nib.end_device_timeout_accepts, 1);
    assert_eq!(
        nwk.nib.requested_end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED,
        "a delayed duplicate must not ratchet the requested timeout"
    );
}

#[test]
fn ed_timeout_response_is_only_accepted_from_the_parent_to_this_node() {
    // Wrong source: a neighbour that is not the current parent.
    let mut nwk = negotiating_end_device();
    deliver_ed_timeout_response(&mut nwk, PEER, OUR_ADDR, &[0x00, 0x03]);
    assert!(!nwk.nib.parent_information_valid);

    // Wrong destination: a frame addressed elsewhere.
    let mut nwk = negotiating_end_device();
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), FAR, &[0x00, 0x03]);
    assert!(!nwk.nib.parent_information_valid);

    // No valid parent yet.
    let mut nwk = negotiating_end_device();
    nwk.nib.parent_address = ShortAddress(0xFFFF);
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0xFFFF), OUR_ADDR, &[0x00, 0x03]);
    assert!(!nwk.nib.parent_information_valid);

    // Truncated payload.
    let mut nwk = negotiating_end_device();
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x00]);
    assert!(!nwk.nib.parent_information_valid);
}

#[test]
fn ed_timeout_response_is_ignored_by_non_end_devices() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.reset_end_device_timeout_negotiation();
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x00, 0x03]);
    assert!(!nwk.nib.parent_information_valid);
}

#[test]
fn unsecured_ed_timeout_response_is_dropped_on_a_secured_network() {
    let mut nwk = negotiating_end_device();
    nwk.nib.security_enabled = true;
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x00, 0x03]);
    assert!(
        !nwk.nib.parent_information_valid,
        "the shared secured-command guard must run before the timeout state changes"
    );
}

#[test]
fn parent_leave_clears_the_end_device_timeout_negotiation() {
    let mut nwk = negotiating_end_device();
    deliver_ed_timeout_response(&mut nwk, ShortAddress(0x0000), OUR_ADDR, &[0x00, 0x03]);
    assert!(nwk.nib.parent_information_valid);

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
            ShortAddress(0x0000),
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        ),
        &payload[..payload_len],
        &mut buf,
    );
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());

    assert!(!nwk.nib.parent_information_valid);
    assert_eq!(nwk.nib.parent_information, 0);
    assert_eq!(nwk.nib.end_device_timeout, ED_TIMEOUT_ENUM_DEFAULT);
}

#[test]
fn parent_leave_indication_is_reported_and_clears_the_joined_state() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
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
            ShortAddress(0x0000),
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        ),
        &payload[..payload_len],
        &mut buf,
    );

    let indication = block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42));

    assert!(indication.is_none());
    assert_eq!(
        nwk.take_command_outcome(),
        Some(NwkCommandOutcome::ParentLeft {
            src: ShortAddress(0x0000)
        })
    );
    assert!(!nwk.is_joined());
}

/// R22 §3.6.1.10.3: a router does not depend on the device it joined
/// through. Its parent's Leave indication only removes that neighbour;
/// the router keeps its network and needs neither a rejoin nor a
/// persistence checkpoint. The departed parent's address may be reused,
/// so it no longer authorizes a Leave request.
#[test]
fn router_stays_joined_when_its_parent_leaves() {
    for rejoin in [false, true] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        nwk.nib.parent_address = PEER;
        let leave = crate::frames::LeaveCommand {
            rejoin,
            ..LEAVE_INDICATION
        };

        let (persistence, outcome) = deliver_leave(
            &mut nwk,
            PEER,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            leave,
        );

        assert_eq!(persistence, None);
        assert_eq!(outcome, None, "the router keeps its network");
        assert!(nwk.is_joined());
        assert_eq!(nwk.nib.parent_address, ShortAddress(0xFFFF));

        let (persistence, outcome) = deliver_leave(&mut nwk, PEER, OUR_ADDR, leave_request(false));
        assert_eq!(persistence, None);
        assert_eq!(outcome, None, "a reused parent address is not authority");
        assert!(nwk.is_joined());
    }
}

/// R22 §3.6.1.10.3: a router whose parent left *and* removed its
/// children leaves as well; the runtime turns that into a secured rejoin.
#[test]
fn router_leaves_when_its_parent_removes_its_children() {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    let leave = crate::frames::LeaveCommand {
        remove_children: true,
        ..LEAVE_INDICATION
    };

    let (persistence, outcome) = deliver_leave(
        &mut nwk,
        ShortAddress::COORDINATOR,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        leave,
    );

    assert_eq!(persistence, Some(NwkLifecyclePersistence::SecurityState));
    assert_eq!(
        outcome,
        Some(NwkCommandOutcome::ParentLeft {
            src: ShortAddress::COORDINATOR
        })
    );
    assert!(!nwk.is_joined());
}

/// A coordinator has no parent (`parent_address` 0xFFFF): a Leave
/// indication carrying that source address, even one removing children,
/// neither ends its membership nor asks the runtime for a rejoin, and a
/// Leave request is ignored (R22 §3.6.1.10.3.1).
#[test]
fn coordinator_has_no_parent_to_lose() {
    let mut nwk = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    nwk.nib.parent_address = ShortAddress(0xFFFF);
    let leave = crate::frames::LeaveCommand {
        remove_children: true,
        ..LEAVE_INDICATION
    };
    let (persistence, outcome) = deliver_leave(
        &mut nwk,
        ShortAddress(0xFFFF),
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        leave,
    );
    assert_eq!((persistence, outcome), (None, None));
    assert!(nwk.is_joined());

    let (persistence, outcome) = deliver_leave(
        &mut nwk,
        ShortAddress(0x1234),
        ShortAddress::COORDINATOR,
        leave_request(true),
    );
    assert_eq!((persistence, outcome), (None, None));
    assert!(nwk.is_joined());
}

/// An end device always needs a new parent once its parent left.
#[test]
fn end_device_parent_leave_is_classified_for_persistence() {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    let (persistence, outcome) = deliver_leave(
        &mut nwk,
        ShortAddress::COORDINATOR,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        LEAVE_INDICATION,
    );
    assert_eq!(persistence, Some(NwkLifecyclePersistence::SecurityState));
    assert!(matches!(
        outcome,
        Some(NwkCommandOutcome::ParentLeft { .. })
    ));
    assert!(!nwk.is_joined());
}

/// A router accepts a Leave request from the parent it joined through
/// and from the coordinator (the centralized Trust Center), with either
/// rejoin value; the rejoin bit is passed through unchanged.
#[test]
fn router_accepts_leave_requests_from_its_parent_or_the_coordinator() {
    for src in [PEER, ShortAddress::COORDINATOR] {
        for rejoin in [false, true] {
            let mut nwk = node(DeviceType::Router, OUR_ADDR);
            nwk.nib.parent_address = PEER;

            let (persistence, outcome) =
                deliver_leave(&mut nwk, src, OUR_ADDR, leave_request(rejoin));

            assert_eq!(persistence, Some(NwkLifecyclePersistence::SecurityState));
            assert_eq!(
                outcome,
                Some(NwkCommandOutcome::LeaveRequested {
                    src,
                    rejoin,
                    remove_children: false,
                })
            );
            assert!(!nwk.is_joined());
        }
    }
}

/// A Leave request that names its device is for that one only. Another device
/// with the same short address, which the frame reaches too, stays joined and
/// takes it for the address conflict it shows.
#[test]
fn a_leave_request_that_names_another_device_is_not_obeyed() {
    const OUR_IEEE: IeeeAddress = [0xA1; 8];
    for device_type in [DeviceType::Router, DeviceType::EndDevice] {
        for rejoin in [false, true] {
            for (named, ours) in [(OUR_IEEE, true), ([0xB2; 8], false)] {
                let mut nwk = node(device_type, OUR_ADDR);
                nwk.nib.parent_address = PEER;
                nwk.nib.ieee_address = OUR_IEEE;
                let mut header = frame(NwkFrameType::Command, PEER, OUR_ADDR);
                header.frame_control.dst_ieee_present = true;
                header.dst_ieee = Some(named);
                let (persistence, outcome) =
                    deliver_leave_with(&mut nwk, &header, leave_request(rejoin));
                assert_eq!(nwk.is_joined(), !ours);
                assert_eq!(persistence.is_some(), ours);
                assert_eq!(
                    matches!(outcome, Some(NwkCommandOutcome::LeaveRequested { .. })),
                    ours
                );
                assert_eq!(
                    matches!(outcome, Some(NwkCommandOutcome::AddressConflict { .. })),
                    !ours
                );
            }
        }
    }
}

/// Only the parent may ask an end device to leave (R22 §3.6.1.10.3.1),
/// and no device honours a Leave request from an unrelated router.
#[test]
fn leave_requests_from_outside_the_authorized_set_are_ignored() {
    for (device_type, src) in [
        (DeviceType::EndDevice, ShortAddress::COORDINATOR),
        (DeviceType::EndDevice, FAR),
        (DeviceType::Router, FAR),
    ] {
        let mut nwk = node(device_type, OUR_ADDR);
        nwk.nib.parent_address = PEER;
        let (persistence, outcome) = deliver_leave(&mut nwk, src, OUR_ADDR, leave_request(false));
        assert_eq!(persistence, None);
        assert_eq!(outcome, None);
        assert!(nwk.is_joined());
    }
}

/// R22 §3.6.1.10.3.1: a broadcast Leave request is dropped by every
/// device, and a coordinator drops any Leave request.
#[test]
fn broadcast_leave_requests_and_coordinator_leave_requests_are_ignored() {
    for dst in [
        ShortAddress::BROADCAST,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
    ] {
        let mut nwk = node(DeviceType::Router, OUR_ADDR);
        let (persistence, outcome) = deliver_leave(
            &mut nwk,
            ShortAddress::COORDINATOR,
            dst,
            leave_request(false),
        );
        assert_eq!(persistence, None);
        assert_eq!(outcome, None);
        assert!(nwk.is_joined());
    }

    let mut coordinator = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    coordinator.nib.parent_address = ShortAddress(0xFFFF);
    let (persistence, outcome) = deliver_leave(
        &mut coordinator,
        PEER,
        ShortAddress::COORDINATOR,
        leave_request(false),
    );
    assert_eq!(persistence, None);
    assert_eq!(outcome, None);
    assert!(coordinator.is_joined());
}

/// A reply whose route found no room sets no cost to beat: when there is
/// room again, the next reply is taken although it is worse.
#[test]
#[cfg(feature = "router")]
fn a_route_reply_without_room_does_not_shut_out_the_next_one() {
    let mut origin = node(DeviceType::Router, OUR_ADDR);
    neighbour_with_cost(&mut origin, PEER, 1);
    neighbour_with_cost(&mut origin, NEXT_HOP, 1);
    let id = block_on(origin.discover_route(FAR)).expect("the discovery starts");
    for index in 0..crate::routing::MAX_ROUTES as u16 {
        let _ = origin
            .routing
            .update_route(ShortAddress(0x1000 + index), PEER, 1);
    }
    let deliver = |nwk: &mut NwkLayer<MockMac>, from: ShortAddress, cost: u8| {
        let bytes = rrep_on_air(from, OUR_ADDR, &reply(id, OUR_ADDR, FAR, cost));
        let _ = block_on(nwk.process_incoming_nwk_frame_from(&bytes, 255, Some(from)));
    };
    deliver(&mut origin, PEER, 3);
    assert_eq!(origin.routing.next_hop(FAR), None, "the table is full");
    origin.routing.remove(ShortAddress(0x1000));
    deliver(&mut origin, NEXT_HOP, 4);
    assert_eq!(origin.routing.next_hop(FAR), Some(NEXT_HOP));
}

//! Originated route requests, join reports and the many-to-one
//! concentrator.

use super::*;

/// R22 §3.4.1.1/§3.4.1.2: a MAC broadcast to the NWK address of all
/// routers and the coordinator (0xFFFC), carrying the originator's IEEE
/// address; §3.4.1.3.1: the destination IEEE address the originator
/// knows; §3.6.3.5.1: path cost 0 and `nwkcInitialRREQRetries` (3)
/// repeats `nwkcRREQRetryInterval` apart, as the same frame and MAC
/// handle.
#[test]
#[cfg(feature = "router")]
fn an_originated_route_request_follows_r22() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    tc.nib.ieee_address = [0x4E, 0x3D, 0x2C, 0xFE, 0xFF, 0xF9, 0x55, 0x60];
    tc.update_address_map(BEHIND_PEER, BEHIND_PEER_IEEE);
    let id = block_on(tc.discover_route(BEHIND_PEER)).expect("the discovery starts");

    assert_eq!(
        tc.mac.tx_history().len(),
        1,
        "the first copy goes out at once"
    );
    let record = &tc.mac.tx_history()[0];
    assert_eq!(tx_short_dst(record), Some(ShortAddress::BROADCAST));
    assert!(!record.ack_requested);
    let handle = record.handle;
    let first = recorded_frame(&tc, 0);
    let (header, rreq) = parse_rreq(&first);
    assert_eq!(header.dst_addr, ShortAddress(0xFFFC));
    assert_eq!(header.src_addr, ShortAddress::COORDINATOR);
    assert_eq!(header.src_ieee, Some(tc.nib.ieee_address));
    assert_eq!(header.radius, 30);
    assert_eq!(header.frame_control.discover_route, 0);
    assert_eq!(rreq.route_request_id, id);
    assert_eq!(rreq.dst_addr, BEHIND_PEER);
    assert_eq!(rreq.path_cost, 0);
    assert_eq!(
        rreq.command_options, 0x20,
        "unicast, not many-to-one, destination IEEE address present"
    );
    assert_eq!(rreq.dst_ieee, Some(BEHIND_PEER_IEEE));

    let interval = crate::nwk_commands::RREQ_RETRY_INTERVAL_US;
    for sent in 1..=3 {
        pass_time(&mut tc, interval - 10_000);
        block_on(tc.service_broadcast_tx());
        assert_eq!(tc.mac.tx_history().len(), sent, "not before the interval");
        pass_time(&mut tc, 20_000);
        block_on(tc.service_broadcast_tx());
        assert_eq!(tc.mac.tx_history().len(), sent + 1, "repeat {sent}");
        let record = &tc.mac.tx_history()[sent];
        assert_eq!(tx_short_dst(record), Some(ShortAddress::BROADCAST));
        assert_eq!(record.handle, handle);
        assert_eq!(recorded_frame(&tc, sent), first, "the same frame");
    }
    drain_scheduled_broadcasts(&mut tc);
    assert_eq!(
        tc.mac.tx_history().len(),
        4,
        "nwkcInitialRREQRetries + 1 transmissions"
    );
}

#[test]
#[cfg(feature = "router")]
fn a_route_request_names_no_destination_ieee_it_does_not_know() {
    let mut origin = node(DeviceType::Router, OUR_ADDR);
    block_on(origin.discover_route(FAR)).expect("the discovery starts");
    let (header, rreq) = parse_rreq(&recorded_frame(&origin, 0));
    assert_eq!(header.dst_addr, ShortAddress(0xFFFC));
    assert_eq!(rreq.command_options, 0x00);
    assert_eq!(rreq.dst_ieee, None);
}

/// The field failure: the Trust Center's first unicast to a device that
/// just joined behind a router went out as a Route Request the parent
/// may not answer yet (R22 §4.6.3.2.1). With the parent's Update-Device
/// noted, it goes to the parent straight away.
#[test]
#[cfg(feature = "router")]
fn a_device_joined_through_a_neighbour_router_is_routed_through_it() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    neighbour_with_cost(&mut tc, PEER, 1);
    assert!(
        tc.neighbors
            .find_by_short(PEER)
            .unwrap()
            .is_confirmed_direct_hop()
    );
    assert!(tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), Some(PEER));
    assert_eq!(tc.find_ieee_by_short(BEHIND_PEER), Some(BEHIND_PEER_IEEE));

    block_on(tc.nlde_data_request(BEHIND_PEER, 30, &[0x00, 0x02], false, true))
        .expect("sent through the parent");
    drain_scheduled_broadcasts(&mut tc);
    assert_eq!(sent_route_requests(&tc), 0, "no route discovery");
    let history = tc.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(PEER));
    assert!(history[0].ack_requested);
    let (header, _) = tx_frame(&history[0]);
    assert_eq!(header.dst_addr, BEHIND_PEER);
    assert_eq!(header.frame_control.discover_route, 1);
}

/// A parent without a confirmed two-way link, or beyond one hop, is left
/// to route discovery; the Route Request then names the device's IEEE
/// address learned from the join.
#[test]
#[cfg(feature = "router")]
fn a_parent_without_a_confirmed_link_is_left_to_route_discovery() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    // Heard, but it has not reported hearing us (no outgoing cost).
    neighbour_with_cost(&mut tc, PEER, 0);
    assert!(!tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
    // Not a neighbour at all.
    let far_child = ShortAddress(0x372A);
    assert!(!tc.note_device_joined_through(far_child, [0x37; 8], NEXT_HOP));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), None);
    assert_eq!(tc.routing.next_hop(far_child), None);

    assert_eq!(
        block_on(tc.nlde_data_request(far_child, 30, &[0x00], false, true)).err(),
        Some(NwkStatus::RouteDiscoveryFailed)
    );
    let (header, rreq) = parse_rreq(&recorded_frame(&tc, 0));
    assert_eq!(header.dst_addr, ShortAddress(0xFFFC));
    assert_eq!(rreq.dst_addr, far_child);
    assert_eq!(rreq.dst_ieee, Some([0x37; 8]));
}

#[test]
#[cfg(feature = "router")]
fn a_join_report_leaves_own_children_many_to_one_routes_and_bad_input_alone() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    tc.nib.permit_joining = true;
    neighbour_with_cost(&mut tc, PEER, 1);
    let own_child = tc
        .handle_child_association([0xE1; 8], 0x80)
        .expect("a child of ours");
    assert!(!tc.note_device_joined_through(own_child, [0xE1; 8], PEER));
    assert_eq!(tc.routing.next_hop(own_child), None);

    for (device, ieee, parent) in [
        (ShortAddress::COORDINATOR, BEHIND_PEER_IEEE, PEER),
        (BEHIND_PEER, BEHIND_PEER_IEEE, ShortAddress::COORDINATOR),
        (BEHIND_PEER, BEHIND_PEER_IEEE, ShortAddress(0xFFFD)),
        (ShortAddress(0xFFFF), BEHIND_PEER_IEEE, PEER),
        (PEER, BEHIND_PEER_IEEE, PEER),
        (BEHIND_PEER, [0; 8], PEER),
        (BEHIND_PEER, [0xFF; 8], PEER),
    ] {
        assert!(
            !tc.note_device_joined_through(device, ieee, parent),
            "{device:?} through {parent:?}"
        );
    }
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), None);

    tc.routing
        .update_route_many_to_one(
            BEHIND_PEER,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    assert!(!tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), Some(NEXT_HOP));

    let mut end_device = node(DeviceType::EndDevice, OUR_ADDR);
    neighbour_with_cost(&mut end_device, PEER, 1);
    assert!(!end_device.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
}

#[test]
#[cfg(feature = "router")]
fn a_departure_drops_only_the_route_through_the_reporting_parent() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    neighbour_with_cost(&mut tc, PEER, 1);
    neighbour_with_cost(&mut tc, NEXT_HOP, 1);
    assert!(tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
    assert!(
        !tc.note_device_left_parent(BEHIND_PEER, NEXT_HOP),
        "another router's report"
    );
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), Some(PEER));

    // It rejoins through NEXT_HOP: the new parent's report replaces the
    // route, and the old parent's late departure report leaves it.
    assert!(tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, NEXT_HOP));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), Some(NEXT_HOP));
    assert!(!tc.note_device_left_parent(BEHIND_PEER, PEER));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), Some(NEXT_HOP));

    assert!(tc.note_device_left_parent(BEHIND_PEER, NEXT_HOP));
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), None);
}

/// A route through the parent is an ordinary one: when the parent stops
/// acknowledging, it is dropped and the next frame starts a discovery.
#[test]
#[cfg(feature = "router")]
fn a_route_through_a_silent_parent_falls_back_to_discovery() {
    let mut tc = node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    neighbour_with_cost(&mut tc, PEER, 1);
    assert!(tc.note_device_joined_through(BEHIND_PEER, BEHIND_PEER_IEEE, PEER));
    tc.mac.set_tx_failures(1);
    assert!(block_on(tc.nlde_data_request(BEHIND_PEER, 30, &[0x00], false, true)).is_err());
    assert_eq!(tc.routing.next_hop(BEHIND_PEER), None);
    tc.mac.clear_tx_history();
    assert_eq!(
        block_on(tc.nlde_data_request(BEHIND_PEER, 30, &[0x00], false, true)).err(),
        Some(NwkStatus::RouteDiscoveryFailed)
    );
    assert_eq!(sent_route_requests(&tc), 1);
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn route_records_reach_the_host_only_when_asked_for() {
    let mut concentrator = running_concentrator();
    accept_route_record(&mut concentrator, ORIGIN, &[PEER], PEER);
    assert!(
        host_route_records(&mut concentrator).is_empty(),
        "off by default"
    );
    assert_eq!(concentrator.take_host_route_record_counts(), (0, 0));

    concentrator.set_host_route_records(true);
    accept_route_record(&mut concentrator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert_eq!(
        host_route_records(&mut concentrator),
        [(FAR, std::vec![PEER, NEXT_HOP])],
        "relays in Route Record order: nearest the device first"
    );
    // A neighbour's record has no relays.
    accept_route_record(&mut concentrator, NEXT_HOP, &[], NEXT_HOP);
    assert_eq!(
        host_route_records(&mut concentrator),
        [(NEXT_HOP, std::vec![])]
    );

    concentrator.set_host_route_records(false);
    accept_route_record(&mut concentrator, ORIGIN, &[NEXT_HOP], NEXT_HOP);
    assert!(host_route_records(&mut concentrator).is_empty());
}

/// A coordinator that is no concentrator (never configured, or turned
/// off) drops a Route Record addressed to it, as a build without the
/// `concentrator` feature does: no source route, no route, no host
/// event. Turned on again, it keeps and reports records as before.
#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn a_coordinator_that_is_no_concentrator_drops_route_records() {
    let mut coordinator = node(DeviceType::Coordinator, CONCENTRATOR);
    coordinator.nib.ieee_address = CONCENTRATOR_IEEE;
    coordinator.nib.parent_address = ShortAddress::BROADCAST;
    coordinator.set_host_route_records(true);
    accept_route_record(&mut coordinator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert!(coordinator.source_route_table.lookup(FAR).is_none());
    assert!(coordinator.source_route_table.lookup(PEER).is_none());
    assert!(coordinator.routing.get_entry(FAR).is_none());
    assert!(host_route_records(&mut coordinator).is_empty());
    assert_eq!(coordinator.take_host_route_record_counts(), (0, 0));
    assert_eq!(coordinator.concentrator_stats().route_records, 0);

    let mut concentrator = running_concentrator();
    concentrator.set_host_route_records(true);
    concentrator.stop_concentrator();
    accept_route_record(&mut concentrator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert!(concentrator.source_route_table.lookup(FAR).is_none());
    assert!(
        host_route_records(&mut concentrator).is_empty(),
        "turned off: not reported (spec 7.2)"
    );

    concentrator
        .configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
            crate::routing::ConcentratorType::HighRam,
        )))
        .unwrap();
    accept_route_record(&mut concentrator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert!(concentrator.source_route_table.lookup(FAR).is_some());
    assert_eq!(
        host_route_records(&mut concentrator),
        [(FAR, std::vec![PEER, NEXT_HOP])]
    );
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn a_stopped_concentrator_forgets_its_paths() {
    let mut concentrator = running_concentrator();
    concentrator.set_host_route_records(true);
    accept_route_record(&mut concentrator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert!(concentrator.source_route_table.lookup(FAR).is_some());
    // Its record is still queued for the host when the concentrator stops.
    concentrator.stop_concentrator();
    assert!(
        concentrator.source_route_table.lookup(FAR).is_none(),
        "no stale source route"
    );
    assert!(
        host_route_records(&mut concentrator).is_empty(),
        "the queued record of the ended session is dropped"
    );
    // Reconfiguring a running concentrator keeps its paths.
    let config = crate::routing::ConcentratorConfig::new(crate::routing::ConcentratorType::HighRam);
    concentrator.configure_concentrator(Some(config)).unwrap();
    accept_route_record(&mut concentrator, FAR, &[PEER, NEXT_HOP], NEXT_HOP);
    assert_eq!(
        host_route_records(&mut concentrator),
        [(FAR, std::vec![PEER, NEXT_HOP])],
        "turned on again: the same path is new and reported at once"
    );
    concentrator.configure_concentrator(Some(config)).unwrap();
    assert!(concentrator.source_route_table.lookup(FAR).is_some());
    // Stopping one that is off already changes nothing.
    concentrator.stop_concentrator();
    concentrator.stop_concentrator();
    assert!(concentrator.source_route_table.lookup(FAR).is_none());
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn a_device_is_reported_once_per_discovery_period_unless_its_path_changes() {
    let mut concentrator = running_concentrator();
    concentrator.set_host_route_records(true);
    accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    assert_eq!(
        host_route_records(&mut concentrator).len(),
        1,
        "first record"
    );

    // The same path again within the 60 s discovery time: suppressed.
    for _ in 0..3 {
        concentrator_pass(&mut concentrator, 10);
        accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    }
    assert!(host_route_records(&mut concentrator).is_empty());
    assert_eq!(concentrator.take_host_route_record_counts(), (3, 0));

    // A new path is reported at once.
    accept_route_record(&mut concentrator, FAR, &[NEXT_HOP], NEXT_HOP);
    assert_eq!(
        host_route_records(&mut concentrator),
        [(FAR, std::vec![NEXT_HOP])]
    );

    // The same path once the discovery time passed since that report.
    concentrator_pass(&mut concentrator, 59);
    accept_route_record(&mut concentrator, FAR, &[NEXT_HOP], NEXT_HOP);
    assert!(host_route_records(&mut concentrator).is_empty());
    concentrator_pass(&mut concentrator, 1);
    accept_route_record(&mut concentrator, FAR, &[NEXT_HOP], NEXT_HOP);
    assert_eq!(host_route_records(&mut concentrator).len(), 1);

    // A report the host did not get makes the next record due.
    accept_route_record(&mut concentrator, FAR, &[NEXT_HOP], NEXT_HOP);
    assert!(host_route_records(&mut concentrator).is_empty());
    concentrator.host_route_record_unsent(FAR);
    accept_route_record(&mut concentrator, FAR, &[NEXT_HOP], NEXT_HOP);
    assert_eq!(host_route_records(&mut concentrator).len(), 1);
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn without_periodic_mtorrs_the_report_interval_is_sixty_seconds() {
    let mut concentrator = running_concentrator();
    let mut config =
        crate::routing::ConcentratorConfig::new(crate::routing::ConcentratorType::HighRam);
    config.max_interval_secs = 0;
    concentrator.configure_concentrator(Some(config)).unwrap();
    concentrator.set_host_route_records(true);
    accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    concentrator_pass(&mut concentrator, 59);
    accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    concentrator_pass(&mut concentrator, 1);
    accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    assert_eq!(host_route_records(&mut concentrator).len(), 2);
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn a_relay_path_learned_from_another_record_is_reported_with_its_own_record() {
    let mut concentrator = running_concentrator();
    concentrator.set_host_route_records(true);
    accept_route_record(&mut concentrator, PEER, &[NEXT_HOP], NEXT_HOP);
    assert_eq!(host_route_records(&mut concentrator).len(), 1);
    // FAR's record says PEER is reached directly now: PEER's own record,
    // with that same path, is still news to the host.
    accept_route_record(&mut concentrator, FAR, &[PEER], PEER);
    assert_eq!(host_route_records(&mut concentrator).len(), 1);
    accept_route_record(&mut concentrator, PEER, &[], PEER);
    assert_eq!(host_route_records(&mut concentrator), [(PEER, std::vec![])]);
}

#[test]
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn a_full_host_queue_drops_the_oldest_record_and_keeps_it_due() {
    let mut concentrator = running_concentrator();
    concentrator.set_host_route_records(true);
    let devices: std::vec::Vec<ShortAddress> = (0
        ..=crate::host_events::HOST_ROUTE_RECORD_QUEUE_LEN as u16)
        .map(|index| ShortAddress(0x2000 + index))
        .collect();
    for device in &devices {
        accept_route_record(&mut concentrator, *device, &[PEER], PEER);
    }
    let queued = host_route_records(&mut concentrator);
    assert_eq!(
        queued.len(),
        crate::host_events::HOST_ROUTE_RECORD_QUEUE_LEN
    );
    assert_eq!(queued[0].0, devices[1], "the oldest went");
    assert_eq!(concentrator.take_host_route_record_counts(), (0, 1));
    // The dropped device's next record is reported.
    accept_route_record(&mut concentrator, devices[0], &[PEER], PEER);
    assert_eq!(host_route_records(&mut concentrator).len(), 1);
    // Leaving the network forgets queued records.
    accept_route_record(&mut concentrator, ShortAddress(0x2100), &[PEER], PEER);
    concentrator.clear_host_departures();
    assert!(host_route_records(&mut concentrator).is_empty());
}

/// R22 §3.6.3.5.1: the startup MTORR is a many-to-one Route Request
/// (options 0x08 high-RAM), NWK and payload destination 0xFFFC,
/// `nwkConcentratorRadius` (0 = 30), path cost 0, a MAC broadcast sent
/// once. The next one follows `nwkConcentratorDiscoveryTime` (60 s)
/// later, with a new request ID.
#[test]
#[cfg(feature = "concentrator")]
fn a_concentrator_sends_its_mtorr_at_start_and_every_discovery_time() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.nib.ieee_address = CONCENTRATOR_IEEE;
    let config = crate::routing::ConcentratorConfig::new(crate::routing::ConcentratorType::HighRam);
    assert_eq!(
        (config.min_interval_secs, config.max_interval_secs),
        (10, 60)
    );
    assert_eq!(config.effective_radius(), 30);
    concentrator.configure_concentrator(Some(config)).unwrap();
    assert_eq!(concentrator.concentrator_config(), Some(config));
    block_on(concentrator.process_pending_routing());

    let history = concentrator.mac.tx_history();
    assert_eq!(history.len(), 1, "sent once: an MTORR is not retried");
    assert_eq!(tx_short_dst(&history[0]), Some(ShortAddress::BROADCAST));
    assert!(!history[0].ack_requested);
    let bytes = history[0].payload.as_slice();
    let (header, rreq) = parse_rreq(bytes);
    assert_eq!(header.dst_addr, ShortAddress(0xFFFC));
    assert_eq!(header.src_addr, CONCENTRATOR);
    assert_eq!(header.radius, 30);
    assert_eq!(header.src_ieee, Some(CONCENTRATOR_IEEE));
    let (_, consumed) = NwkHeader::parse(bytes).unwrap();
    assert_eq!(
        &bytes[consumed..],
        &[0x01, 0x08, rreq.route_request_id, 0xFC, 0xFF, 0x00],
        "command 0x01, many-to-one 1 (route record table), 0xFFFC, cost 0"
    );
    let first_id = rreq.route_request_id;

    for _ in 0..59 {
        concentrator_pass(&mut concentrator, 1);
    }
    assert_eq!(
        mtorrs(&concentrator),
        1,
        "nothing before the discovery time"
    );
    concentrator_pass(&mut concentrator, 1);
    assert_eq!(mtorrs(&concentrator), 2, "the periodic MTORR");
    let (_, rreq) = parse_rreq(&mtorr_frames(&concentrator)[1]);
    assert_ne!(rreq.route_request_id, first_id);
    assert_eq!(concentrator.concentrator_stats().mtorr_sent, 2);

    // Low-RAM: many-to-one value 2; an explicit radius is used as is.
    let mut low_ram = node(DeviceType::Coordinator, CONCENTRATOR);
    let mut config =
        crate::routing::ConcentratorConfig::new(crate::routing::ConcentratorType::LowRam);
    config.radius = 7;
    low_ram.configure_concentrator(Some(config)).unwrap();
    block_on(low_ram.process_pending_routing());
    let (header, rreq) = parse_rreq(low_ram.mac.tx_history()[0].payload.as_slice());
    assert_eq!((rreq.command_options, header.radius), (0x10, 7));
}

#[test]
#[cfg(feature = "concentrator")]
fn concentrator_configuration_is_validated_and_end_devices_refuse_it() {
    use crate::routing::{ConcentratorConfig, ConcentratorType};
    let mut end_device = node(DeviceType::EndDevice, OUR_ADDR);
    assert_eq!(
        end_device.configure_concentrator(Some(ConcentratorConfig::new(ConcentratorType::HighRam))),
        Err(NwkStatus::InvalidRequest)
    );
    assert_eq!(
        end_device.request_many_to_one_route_discovery(),
        Err(NwkStatus::InvalidRequest)
    );

    let mut coordinator = node(DeviceType::Coordinator, CONCENTRATOR);
    for (min, max) in [(0, 60), (30, 20)] {
        let mut config = ConcentratorConfig::new(ConcentratorType::HighRam);
        config.min_interval_secs = min;
        config.max_interval_secs = max;
        assert_eq!(
            coordinator.configure_concentrator(Some(config)),
            Err(NwkStatus::InvalidParameter),
            "min {min} max {max}"
        );
    }
    assert!(!coordinator.is_concentrator());
    assert_eq!(
        block_on(coordinator.send_many_to_one_rreq()),
        Err(NwkStatus::InvalidRequest),
        "only a concentrator originates MTORRs"
    );
    let mut startup_only = ConcentratorConfig::new(ConcentratorType::HighRam);
    startup_only.max_interval_secs = 0;
    coordinator
        .configure_concentrator(Some(startup_only))
        .unwrap();
    block_on(coordinator.process_pending_routing());
    assert_eq!(mtorrs(&coordinator), 1);
    concentrator_pass(&mut coordinator, 3600);
    assert_eq!(
        mtorrs(&coordinator),
        1,
        "discovery time 0: no periodic MTORR"
    );
    coordinator.request_many_to_one_route_discovery().unwrap();
    block_on(coordinator.process_pending_routing());
    assert_eq!(mtorrs(&coordinator), 2, "on request");

    coordinator.configure_concentrator(None).unwrap();
    assert!(!coordinator.is_concentrator());
    concentrator_pass(&mut coordinator, 3600);
    assert_eq!(mtorrs(&coordinator), 2, "stopped");
}

/// An MTORR that cannot go out (here: no network key) is retried one
/// minimum interval later, not on every routing pass.
#[test]
#[cfg(feature = "concentrator")]
fn a_failed_mtorr_is_retried_after_the_minimum_interval() {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.nib.security_enabled = true;
    concentrator
        .configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
            crate::routing::ConcentratorType::HighRam,
        )))
        .unwrap();
    assert_eq!(
        concentrator.concentrator.due(),
        Some(crate::routing::MtorrReason::Startup)
    );
    block_on(concentrator.process_pending_routing());
    assert!(concentrator.mac.tx_history().is_empty());
    assert_eq!(concentrator.concentrator.due(), None, "no tight retry loop");
    concentrator.tick_router_maintenance(9);
    assert_eq!(concentrator.concentrator.due(), None);
    concentrator.tick_router_maintenance(1);
    assert_eq!(
        concentrator.concentrator.due(),
        Some(crate::routing::MtorrReason::Startup)
    );
    assert_eq!(concentrator.concentrator_stats().mtorr_sent, 0);
}

/// Repairs: one Network Status 0x0B/0x0C report or one failed
/// source-routed transmission schedules an MTORR, which still waits for
/// the minimum interval (10 s) since the previous one.
#[test]
#[cfg(feature = "concentrator")]
fn route_errors_and_delivery_failures_trigger_a_repair_mtorr_after_the_minimum_interval() {
    let mut concentrator = running_concentrator();
    for (count, code) in [
        (
            1,
            crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
        ),
        (2, crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE),
    ] {
        concentrator.source_route_table.insert(FAR, &[PEER]);
        concentrator.handle_network_status(PEER, &network_status_body(code, FAR));
        assert!(
            concentrator.source_route_table.lookup(FAR).is_none(),
            "the broken path is forgotten"
        );
        assert_eq!(concentrator.concentrator_stats().route_errors, count);
    }
    concentrator_pass(&mut concentrator, 9);
    assert_eq!(
        mtorrs(&concentrator),
        0,
        "the minimum interval holds the repair"
    );
    concentrator_pass(&mut concentrator, 1);
    assert_eq!(mtorrs(&concentrator), 1, "both reports' single repair");
    concentrator.mac.clear_tx_history();
    concentrator_pass(&mut concentrator, 59);
    assert_eq!(mtorrs(&concentrator), 0, "the repair restarted the period");
    concentrator_pass(&mut concentrator, 1);
    assert_eq!(mtorrs(&concentrator), 1, "the periodic one");
    concentrator.mac.clear_tx_history();

    // A report long after the previous MTORR is repaired at once.
    concentrator_pass(&mut concentrator, 30);
    concentrator.handle_network_status(
        PEER,
        &network_status_body(
            crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
            PEER,
        ),
    );
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 1, "a 0x0C 30 s after the last MTORR");
    concentrator.mac.clear_tx_history();

    // One failed source-routed transmission is enough.
    concentrator_pass(&mut concentrator, 10);
    neighbour_with_cost(&mut concentrator, NEXT_HOP, 1);
    concentrator
        .source_route_table
        .insert(FAR, &[PEER, NEXT_HOP]);
    concentrator.mac.set_tx_failures(1);
    assert_eq!(
        block_on(concentrator.nlde_data_request(FAR, 30, &[0xAB], false, false)).err(),
        Some(NwkStatus::RouteError)
    );
    assert!(concentrator.source_route_table.lookup(FAR).is_none());
    let stats = concentrator.concentrator_stats();
    assert_eq!((stats.delivery_failures, stats.source_routed_tx), (1, 1));
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 1, "the delivery failure's repair");
}

/// The soak case: two routers whose many-to-one routes failed report one
/// 0x0C each and stay cut off; the periodic MTORR that would have
/// reinstalled their routes is lost on air. With route errors repaired
/// one by one, the routers do not wait for the next period.
#[test]
#[cfg(feature = "concentrator")]
fn two_cut_off_routers_get_their_repair_before_the_next_period() {
    let mut concentrator = running_concentrator();
    concentrator_pass(&mut concentrator, 40);
    for router in [PEER, NEXT_HOP] {
        concentrator.handle_network_status(
            router,
            &network_status_body(
                crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
                router,
            ),
        );
    }
    block_on(concentrator.process_pending_routing());
    assert_eq!(
        mtorrs(&concentrator),
        1,
        "repaired 40 s after the last MTORR, not 20 s later"
    );
}

/// An APS-acknowledged unicast out of retries counts toward the repair
/// (EmberZNet counts APS delivery failures), except one to this
/// concentrator's own end-device child, which no many-to-one route
/// serves. It is not a source-route delivery failure.
#[test]
#[cfg(feature = "concentrator")]
fn an_aps_delivery_failure_schedules_a_repair_unless_to_an_end_device_child() {
    let mut concentrator = running_concentrator();
    concentrator_pass(&mut concentrator, 20);
    const CHILD: ShortAddress = ShortAddress(0x7A7A);
    concentrator.update_neighbor_address(CHILD, [0x7A; 8]);
    let child = concentrator.neighbors.find_by_short_mut(CHILD).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.device_type = crate::neighbor::NeighborDeviceType::EndDevice;
    concentrator.note_aps_delivery_failure(CHILD);
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 0, "an end-device child is no reason");

    concentrator.note_aps_delivery_failure(FAR);
    assert_eq!(
        concentrator.concentrator_stats().delivery_failures,
        0,
        "not a source-routed frame lost at its first relay"
    );
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 1, "the APS failure's repair");
}

/// A router that is no concentrator ignores APS delivery failures.
#[test]
#[cfg(feature = "concentrator")]
fn an_aps_delivery_failure_is_nothing_without_a_concentrator() {
    let mut router = node(DeviceType::Router, PEER);
    router.note_aps_delivery_failure(FAR);
    router.tick_router_maintenance(60);
    block_on(router.process_pending_routing());
    assert_eq!(mtorrs(&router), 0);
}

/// A unicast to a destination several hops away with neither a source
/// route nor a route is a Route Record miss. After a quiet period (only
/// periodic MTORRs, no miss) it gets its repair MTORR a minimum interval
/// later; for the next discovery period no miss, for that destination or
/// any other, schedules another. A destination that already triggered a
/// repair does not trigger again until it records a path. A destination
/// with a route is no miss.
#[test]
#[cfg(feature = "concentrator")]
fn a_route_record_miss_after_a_quiet_period_gets_one_repair_mtorr() {
    let mut concentrator = running_concentrator();
    let miss = |concentrator: &mut NwkLayer<MockMac>, destination| {
        assert_eq!(
            block_on(concentrator.nlde_data_request(destination, 30, &[1], false, false)).err(),
            Some(NwkStatus::RouteError)
        );
    };
    concentrator_pass(&mut concentrator, 60);
    assert_eq!(
        mtorrs(&concentrator),
        1,
        "the periodic MTORR, no miss before it"
    );
    concentrator.mac.clear_tx_history();

    concentrator_pass(&mut concentrator, 5);
    miss(&mut concentrator, FAR);
    assert_eq!(concentrator.concentrator_stats().route_record_misses, 1);
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 0, "5 s after the last MTORR");
    concentrator_pass(&mut concentrator, 5);
    assert_eq!(mtorrs(&concentrator), 1, "the miss's repair, 10 s after it");
    let stats = concentrator.concentrator_stats();
    assert_eq!(stats.mtorr_sent, 3, "startup, periodic, repair");

    // For the next discovery period no miss schedules a repair, for FAR
    // (remembered) or for another destination (the miss window).
    for _ in 0..5 {
        concentrator_pass(&mut concentrator, 10);
        miss(&mut concentrator, FAR);
        miss(&mut concentrator, ORIGIN);
    }
    concentrator_pass(&mut concentrator, 9);
    assert_eq!(mtorrs(&concentrator), 1, "no MTORR storm");
    concentrator_pass(&mut concentrator, 1);
    assert_eq!(
        mtorrs(&concentrator),
        2,
        "the periodic one, 60 s after the repair"
    );
    assert_eq!(concentrator.concentrator_stats().route_record_misses, 11);
    assert!(concentrator.concentrator.miss_suppressed(FAR));
    assert!(!concentrator.concentrator.miss_suppressed(ORIGIN));

    // FAR's Route Record clears its suppression (and ends its misses).
    let record = route_record_on_air(FAR, &[PEER]);
    assert!(
        block_on(concentrator.process_incoming_nwk_frame_from(&record, 200, Some(PEER))).is_none()
    );
    assert_eq!(concentrator.concentrator_stats().route_records, 1);
    assert!(!concentrator.concentrator.miss_suppressed(FAR));

    // A destination with a route (discovered, or through the parent that
    // reported its join) is no miss.
    concentrator.routing.update_route(ORIGIN, PEER, 2).unwrap();
    block_on(concentrator.nlde_data_request(ORIGIN, 30, &[1], false, false)).unwrap();
    assert_eq!(concentrator.concentrator_stats().route_record_misses, 11);
}

/// Review finding on #44: with more destinations missing in rotation than
/// the miss memory holds, every eviction re-armed a repair, so the
/// minimum interval alone paced MTORRs (one every 10 s, and a Route
/// Record from every router after each). As a class, misses now never
/// add to the periodic rate: rotating through
/// `CONCENTRATOR_MISS_MEMORY + 1` and 30 destinations for 20 minutes
/// leaves MTORRs at least `max_interval_secs` apart after the startup one.
#[test]
#[cfg(feature = "concentrator")]
fn misses_in_rotation_never_add_mtorrs_to_the_periodic_rate() {
    for destinations in [crate::routing::CONCENTRATOR_MISS_MEMORY as u16 + 1, 30] {
        let mut concentrator = running_concentrator();
        let max = concentrator
            .concentrator_config()
            .unwrap()
            .max_interval_secs;
        let mut sent_at = std::vec::Vec::new();
        for second in 1..=1200u16 {
            let destination = ShortAddress(0x2000 + second % destinations);
            if miss_then_pass(&mut concentrator, destination) {
                sent_at.push(second);
            }
        }
        assert!(
            concentrator.concentrator_stats().route_record_misses >= 1200,
            "every unicast missed"
        );
        assert!(!sent_at.is_empty());
        assert!(sent_at[0] >= max, "{destinations}: {sent_at:?}");
        for pair in sent_at.windows(2) {
            assert!(
                pair[1] - pair[0] >= max,
                "{destinations} destinations: MTORRs at {sent_at:?}"
            );
        }
        assert!(sent_at.len() <= usize::from(1200 / max), "{sent_at:?}");
    }
}

/// A host's startup burst right after the network starts (every device
/// missing at once) adds no MTORR to the startup one: that MTORR already
/// re-armed every router's Route Record. The next MTORR is the periodic
/// one; with periodic MTORRs off, one repair at most per 60 s.
#[test]
#[cfg(feature = "concentrator")]
fn a_startup_burst_of_misses_adds_no_mtorr_to_the_startup_one() {
    let mut concentrator = running_concentrator();
    for index in 0..40 {
        assert!(!miss_then_pass(
            &mut concentrator,
            ShortAddress(0x3000 + index)
        ));
    }
    for _ in 40..59 {
        assert!(!miss_then_pass(&mut concentrator, ShortAddress(0x3001)));
    }
    assert!(
        miss_then_pass(&mut concentrator, ShortAddress(0x3002)),
        "the periodic one"
    );
    assert_eq!(concentrator.concentrator_stats().mtorr_sent, 2);

    let mut startup_only = node(DeviceType::Coordinator, CONCENTRATOR);
    startup_only.nib.parent_address = ShortAddress::BROADCAST;
    let mut config =
        crate::routing::ConcentratorConfig::new(crate::routing::ConcentratorType::HighRam);
    config.max_interval_secs = 0;
    startup_only.configure_concentrator(Some(config)).unwrap();
    block_on(startup_only.process_pending_routing());
    let mut sent_at = std::vec::Vec::new();
    for second in 1..=600u16 {
        if miss_then_pass(&mut startup_only, ShortAddress(0x3000 + second % 30)) {
            sent_at.push(second);
        }
    }
    // Discovery time 0: misses still get repairs, one per default
    // period at most.
    assert!(sent_at.len() >= 9, "{sent_at:?}");
    assert!(sent_at[0] >= crate::routing::CONCENTRATOR_MAX_INTERVAL_SECS);
    for pair in sent_at.windows(2) {
        assert!(
            pair[1] - pair[0] >= crate::routing::CONCENTRATOR_MAX_INTERVAL_SECS,
            "{sent_at:?}"
        );
    }
}

/// The Route Record a concentrator receives (R22 §3.6.3.5.4) becomes the
/// source route of its next unicast (§3.6.3.3.1): relay count 2, index 1,
/// relays closest to the destination first, sent to the last relay, with
/// no route discovery. Every intermediary gets the suffix of the path.
#[test]
#[cfg(feature = "concentrator")]
fn a_recorded_path_source_routes_the_next_unicast_without_discovery() {
    let mut concentrator = running_concentrator();
    neighbour_with_cost(&mut concentrator, NEXT_HOP, 1);
    let record = route_record_on_air(ORIGIN, &[PEER, NEXT_HOP]);
    assert!(
        block_on(concentrator.process_incoming_nwk_frame_from(&record, 200, Some(NEXT_HOP)))
            .is_none()
    );
    assert_eq!(
        concentrator.source_route_table().lookup(ORIGIN),
        Some([PEER, NEXT_HOP].as_slice())
    );
    assert_eq!(
        concentrator.source_route_table().lookup(PEER),
        Some([NEXT_HOP].as_slice())
    );

    block_on(concentrator.nlde_data_request(ORIGIN, 30, &[0xAB], false, true)).unwrap();
    assert_eq!(sent_route_requests(&concentrator), 0, "no route discovery");
    let history = concentrator.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(NEXT_HOP));
    let (header, _) = NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert!(header.frame_control.source_route);
    let sr = header.source_route.unwrap();
    assert_eq!((sr.relay_count, sr.relay_index), (2, 1));
    assert_eq!(sr.relay_list.as_slice(), [PEER, NEXT_HOP].as_slice());
    let stats = concentrator.concentrator_stats();
    assert_eq!((stats.route_records, stats.source_routed_tx), (1, 1));
    assert_eq!(stats.route_record_misses, 0);
}

/// Precedence: a direct link beats a source route; a recorded path beats
/// a route; a join report through another parent drops the older path
/// (its route through the new parent is used, no miss); the next Route
/// Record beats that route again; a departure report through the last
/// relay drops the path.
#[test]
#[cfg(feature = "concentrator")]
fn source_routes_rank_below_direct_links_and_yield_to_newer_join_reports() {
    let mut concentrator = running_concentrator();
    neighbour_with_cost(&mut concentrator, PEER, 1);
    neighbour_with_cost(&mut concentrator, NEXT_HOP, 1);

    // A confirmed neighbour is reached directly, whatever path it recorded.
    concentrator.source_route_table.insert(PEER, &[NEXT_HOP]);
    block_on(concentrator.nlde_data_request(PEER, 30, &[1], false, true)).unwrap();
    let (header, _) =
        NwkHeader::parse(concentrator.mac.tx_history()[0].payload.as_slice()).unwrap();
    assert_eq!(tx_short_dst(&concentrator.mac.tx_history()[0]), Some(PEER));
    assert!(header.source_route.is_none());
    concentrator.mac.clear_tx_history();

    // ORIGIN recorded a path behind FAR and NEXT_HOP, then rejoins
    // through PEER: the join report drops the old path.
    concentrator
        .source_route_table
        .insert(ORIGIN, &[FAR, NEXT_HOP]);
    concentrator
        .routing
        .update_route(ORIGIN, NEXT_HOP, 2)
        .unwrap();
    assert!(concentrator.note_device_joined_through(ORIGIN, ORIGIN_IEEE, PEER));
    assert!(concentrator.source_route_table.lookup(ORIGIN).is_none());
    block_on(concentrator.nlde_data_request(ORIGIN, 30, &[2], false, true)).unwrap();
    let history = concentrator.mac.tx_history();
    assert_eq!(
        tx_short_dst(&history[0]),
        Some(PEER),
        "through the new parent"
    );
    assert!(
        NwkHeader::parse(history[0].payload.as_slice())
            .unwrap()
            .0
            .source_route
            .is_none()
    );
    assert_eq!(sent_route_requests(&concentrator), 0);
    assert_eq!(concentrator.concentrator_stats().route_record_misses, 0);
    concentrator.mac.clear_tx_history();

    // Its parent's Route Record for it (the parent is its only relay).
    let record = route_record_on_air(ORIGIN, &[PEER]);
    assert!(
        block_on(concentrator.process_incoming_nwk_frame_from(&record, 200, Some(PEER))).is_none()
    );
    block_on(concentrator.nlde_data_request(ORIGIN, 30, &[3], false, true)).unwrap();
    let (header, _) =
        NwkHeader::parse(concentrator.mac.tx_history()[0].payload.as_slice()).unwrap();
    assert_eq!(
        header.source_route.map(|sr| sr.relay_list),
        Some(heapless::Vec::from_slice(&[PEER]).unwrap())
    );

    // A repeated report through the same parent keeps the path; that
    // parent's departure report drops it.
    assert!(concentrator.note_device_joined_through(ORIGIN, ORIGIN_IEEE, PEER));
    assert_eq!(
        concentrator.source_route_table.lookup(ORIGIN),
        Some([PEER].as_slice())
    );
    concentrator.note_device_left_parent(ORIGIN, PEER);
    assert!(concentrator.source_route_table.lookup(ORIGIN).is_none());
}

/// A path that would not fit the frame is skipped for that frame only: a
/// full-size payload falls back to the route instead of failing.
#[test]
#[cfg(feature = "concentrator")]
fn a_source_route_that_does_not_fit_the_frame_falls_back_to_the_route() {
    let mut concentrator = running_concentrator();
    neighbour_with_cost(&mut concentrator, NEXT_HOP, 1);
    concentrator
        .source_route_table
        .insert(FAR, &[ORIGIN, PEER, NEXT_HOP]);
    concentrator.routing.update_route(FAR, NEXT_HOP, 3).unwrap();

    // 8 header + 2 + 3 × 2 subframe + 100 = 116, the most a MAC frame holds.
    block_on(concentrator.nlde_data_request(FAR, 30, &[0x5A; 100], false, false)).unwrap();
    // One byte more: sent without the subframe, over the route.
    block_on(concentrator.nlde_data_request(FAR, 30, &[0x5A; 101], false, false)).unwrap();

    let history = concentrator.mac.tx_history();
    let (fits, _) = NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    let (too_long, _) = NwkHeader::parse(history[1].payload.as_slice()).unwrap();
    assert_eq!(history[0].payload_len, 116);
    assert!(fits.source_route.is_some());
    assert!(too_long.source_route.is_none());
    assert_eq!(tx_short_dst(&history[1]), Some(NEXT_HOP));
    assert_eq!(
        concentrator.source_route_table.lookup(FAR).map(<[_]>::len),
        Some(3),
        "the path is kept for the frames that fit"
    );
}

/// End to end with four NWK layers (concentrator ← R1 ← R2 ← end device):
/// R1 and R2 install many-to-one routes from the MTORR and forward it;
/// R2 sends its own Route Record and one for its end-device child, R1
/// appends itself to both; the concentrator then source-routes to the end
/// device over R1 and R2 without a route discovery, R1 decrements the
/// relay index, R2 delivers to its child. The next MTORR re-arms R2's
/// Route Record (CCB 1487).
#[test]
#[cfg(feature = "concentrator")]
fn mtorr_and_route_records_let_a_concentrator_source_route_two_relays_deep() {
    const R1: ShortAddress = OUR_ADDR;
    const R2: ShortAddress = NEXT_HOP;
    const ED_IEEE: IeeeAddress = [0xED; 8];
    fn relay(to: &mut NwkLayer<MockMac>, bytes: &[u8], from: ShortAddress) {
        assert!(block_on(to.process_incoming_nwk_frame_from(bytes, 220, Some(from))).is_none());
    }
    fn take(
        nwk: &mut NwkLayer<MockMac>,
    ) -> std::vec::Vec<(Option<ShortAddress>, heapless::Vec<u8, 128>)> {
        let frames = nwk
            .mac
            .tx_history()
            .iter()
            .map(|record| {
                (
                    tx_short_dst(record),
                    heapless::Vec::from_slice(record.payload.as_slice()).unwrap(),
                )
            })
            .collect();
        nwk.mac.clear_tx_history();
        frames
    }

    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.nib.parent_address = ShortAddress::BROADCAST;
    let mut r1 = node(DeviceType::Router, R1);
    let mut r2 = node(DeviceType::Router, R2);
    r2.nib.parent_address = R1;
    neighbour_with_cost(&mut concentrator, R1, 1);
    neighbour_with_cost(&mut r1, CONCENTRATOR, 1);
    neighbour_with_cost(&mut r1, R2, 1);
    neighbour_with_cost(&mut r2, R1, 1);
    r2.nib.permit_joining = true;
    // Receiver on when idle (0x08), address allocation (0x80).
    let ed = r2.handle_child_association(ED_IEEE, 0x88).unwrap();
    r2.neighbors.find_by_short_mut(ed).unwrap().relationship = crate::neighbor::Relationship::Child;

    // MTORR: concentrator → R1 → R2.
    concentrator
        .configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
            crate::routing::ConcentratorType::HighRam,
        )))
        .unwrap();
    block_on(concentrator.process_pending_routing());
    let mtorr = take(&mut concentrator).remove(0).1;
    relay(&mut r1, &mtorr, CONCENTRATOR);
    block_on(r1.process_pending_routing());
    send_scheduled_relays(&mut r1);
    let forwarded = take(&mut r1).remove(0);
    assert_eq!(forwarded.0, Some(ShortAddress::BROADCAST));
    relay(&mut r2, &forwarded.1, R1);
    for (router, next_hop) in [(&r1, CONCENTRATOR), (&r2, R1)] {
        let route = router.routing.get_entry(CONCENTRATOR).unwrap();
        assert!(route.many_to_one && route.route_record_required);
        assert_eq!(route.next_hop, next_hop);
    }

    // R2's own report: Route Record first, then the data.
    block_on(r2.nlde_data_request(CONCENTRATOR, 30, &[0x01], false, true)).unwrap();
    // Its end-device child's report: R2 records on the child's behalf.
    let mut child_frame = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, ed, CONCENTRATOR),
        &[0x02],
        &mut child_frame,
    );
    relay(&mut r2, &child_frame[..len], ed);
    let from_r2 = take(&mut r2);
    assert_eq!(from_r2.len(), 4, "record, data, child record, child data");
    for (dst, bytes) in &from_r2 {
        assert_eq!(*dst, Some(R1));
        relay(&mut r1, bytes, R2);
    }
    let from_r1 = take(&mut r1);
    assert_eq!(from_r1.len(), 4);
    for (dst, bytes) in &from_r1 {
        assert_eq!(*dst, Some(CONCENTRATOR));
        let _ = block_on(concentrator.process_incoming_nwk_frame_from(bytes, 220, Some(R1)));
    }
    assert_eq!(concentrator.concentrator_stats().route_records, 2);
    assert_eq!(
        concentrator.source_route_table().lookup(R2),
        Some([R1].as_slice())
    );
    assert_eq!(
        concentrator.source_route_table().lookup(ed),
        Some([R2, R1].as_slice()),
        "R2 then R1, the order the record travelled"
    );
    assert!(
        !r2.routing
            .get_entry(CONCENTRATOR)
            .unwrap()
            .route_record_required,
        "high-RAM: one record per MTORR"
    );

    // Concentrator → end device, source-routed through R1 and R2.
    block_on(concentrator.nlde_data_request(ed, 30, &[0xAB], false, true)).unwrap();
    assert_eq!(sent_route_requests(&concentrator), 0, "no route discovery");
    let (dst, bytes) = take(&mut concentrator).remove(0);
    assert_eq!(dst, Some(R1));
    relay(&mut r1, &bytes, CONCENTRATOR);
    let (dst, bytes) = take(&mut r1).remove(0);
    assert_eq!(dst, Some(R2));
    assert_eq!(
        NwkHeader::parse(&bytes)
            .unwrap()
            .0
            .source_route
            .unwrap()
            .relay_index,
        0
    );
    relay(&mut r2, &bytes, R1);
    let (dst, bytes) = take(&mut r2).remove(0);
    assert_eq!(dst, Some(ed), "R2 delivers to its child");
    let (header, consumed) = NwkHeader::parse(&bytes).unwrap();
    assert_eq!((header.src_addr, header.dst_addr), (CONCENTRATOR, ed));
    assert_eq!(&bytes[consumed..], &[0xAB]);

    // The next MTORR re-arms R2's Route Record over the unchanged path.
    concentrator_pass(&mut concentrator, 60);
    let mtorr = mtorr_frames(&concentrator).remove(0);
    relay(&mut r1, &mtorr, CONCENTRATOR);
    r1.mac.clear_tx_history();
    block_on(r1.process_pending_routing());
    send_scheduled_relays(&mut r1);
    let forwarded = mtorr_frames(&r1).remove(0);
    relay(&mut r2, &forwarded, R1);
    assert!(
        r2.routing
            .get_entry(CONCENTRATOR)
            .unwrap()
            .route_record_required
    );
}

/// R22 §3.6.3.3.2: a relay whose end-device child is the destination
/// delivers to it directly even while the list still names relays.
#[test]
#[cfg(feature = "router")]
fn a_relay_hands_a_source_routed_frame_straight_to_its_end_device_child() {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent.handle_child_association([0xED; 8], 0x88).unwrap();
    parent
        .neighbors
        .find_by_short_mut(child)
        .unwrap()
        .relationship = crate::neighbor::Relationship::Child;
    let mut header = frame(NwkFrameType::Data, CONCENTRATOR, child);
    header.frame_control.source_route = true;
    header.source_route = Some(crate::frames::SourceRoute {
        relay_count: 2,
        relay_index: 1,
        relay_list: heapless::Vec::from_slice(&[NEXT_HOP, OUR_ADDR]).unwrap(),
    });

    block_on(parent.relay_frame_source_routed(&header, &[0x01], 4)).unwrap();
    assert_eq!(tx_short_dst(&parent.mac.tx_history()[0]), Some(child));
}

/// A router whose own frame fails on its many-to-one route reports it to
/// the concentrator (Network Status 0x0C naming itself, through a random
/// other router neighbour, R22 §3.6.3.7.1), so the concentrator can
/// repair it before the next periodic MTORR.
#[test]
#[cfg(feature = "router")]
fn a_routers_own_many_to_one_failure_is_reported_to_the_concentrator() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.parent_address = ShortAddress::BROADCAST;
    neighbour_with_cost(&mut router, PEER, 1);
    router
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    router.routing.clear_route_record_required(CONCENTRATOR);
    router.mac.set_tx_failures(1);

    assert_eq!(
        block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).err(),
        Some(NwkStatus::RouteError)
    );
    assert!(router.routing.has_failed_many_to_one(CONCENTRATOR));
    block_on(router.process_pending_routing());
    let history = router.mac.tx_history();
    assert_eq!(history.len(), 1);
    assert_eq!(tx_short_dst(&history[0]), Some(PEER));
    let (header, command) = tx_frame(&history[0]);
    assert_eq!(command, NwkCommandId::NetworkStatus as u8);
    assert_eq!(header.dst_addr, CONCENTRATOR);
    let bytes = history[0].payload.as_slice();
    let (_, consumed) = NwkHeader::parse(bytes).unwrap();
    let status = crate::frames::NetworkStatusCommand::parse(&bytes[consumed + 1..]).unwrap();
    assert_eq!(
        (status.status_code, status.destination),
        (
            crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
            OUR_ADDR
        )
    );

    // The same when the Route Record before the data fails.
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.parent_address = ShortAddress::BROADCAST;
    neighbour_with_cost(&mut router, PEER, 1);
    router
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    router.mac.set_tx_failures(1);
    assert!(block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).is_err());
    assert_eq!(router.pending_route_errors.len(), 1);
    assert_eq!(router.pending_route_errors[0].next_hop, Some(PEER));
}

/// A failed many-to-one route blocks rediscovery (R22 §3.6.3.7.1) only
/// until MANY_TO_ONE_TOMBSTONE_SECS pass without a new MTORR: a
/// concentrator that stopped (its host turned it off) must not leave the
/// router unable to reach it until a restart.
#[test]
#[cfg(feature = "router")]
fn a_failed_many_to_one_route_stops_blocking_discovery_after_the_tombstone_time() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.parent_address = ShortAddress::BROADCAST;
    router
        .routing
        .update_route_many_to_one(
            CONCENTRATOR,
            NEXT_HOP,
            2,
            crate::routing::ConcentratorType::HighRam,
        )
        .unwrap();
    router.routing.remove(CONCENTRATOR);
    assert!(router.routing.has_failed_many_to_one(CONCENTRATOR));
    assert_eq!(
        block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).err(),
        Some(NwkStatus::RouteError)
    );
    assert_eq!(sent_route_requests(&router), 0);

    router.tick_router_maintenance(crate::routing::MANY_TO_ONE_TOMBSTONE_SECS);
    assert!(router.routing.has_failed_many_to_one(CONCENTRATOR));
    router.tick_router_maintenance(1);
    assert!(!router.routing.has_failed_many_to_one(CONCENTRATOR));
    assert_eq!(
        block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).err(),
        Some(NwkStatus::RouteDiscoveryFailed)
    );
    assert_eq!(sent_route_requests(&router), 1, "an ordinary discovery");
}

#[test]
#[cfg(feature = "concentrator")]
fn a_network_reset_forgets_every_source_route() {
    let mut concentrator = running_concentrator();
    concentrator.source_route_table.insert(FAR, &[PEER]);
    concentrator.nlme_reset(false).unwrap();
    assert!(concentrator.source_route_table().is_empty());
}

/// A router without the `concentrator` feature refuses to become one
/// (explicitly, not silently) and keeps no source routes, but still
/// answers MTORRs and relays source-routed frames (tests above).
#[test]
#[cfg(all(feature = "router", not(feature = "concentrator")))]
fn a_router_without_the_concentrator_feature_refuses_to_be_one() {
    let mut router = node(DeviceType::Router, OUR_ADDR);
    const { assert!(!crate::routing::CONCENTRATOR_SUPPORTED) };
    const { assert!(crate::routing::MAX_SOURCE_ROUTES == 0) };
    assert_eq!(
        router.configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
            crate::routing::ConcentratorType::HighRam,
        ))),
        Err(NwkStatus::InvalidRequest)
    );
    assert_eq!(router.configure_concentrator(None), Ok(()));
    assert_eq!(
        block_on(router.send_many_to_one_rreq()),
        Err(NwkStatus::InvalidRequest)
    );
    assert!(router.mac.tx_history().is_empty());
}

/// A busy channel says nothing about the next hop: no route is given up and
/// nobody is told of a failure; the next frame goes out as before.
#[test]
#[cfg(feature = "router")]
fn a_busy_channel_leaves_every_route_in_place() {
    use crate::routing::ConcentratorType::HighRam;
    for many_to_one in [true, false] {
        for relayed in [true, false] {
            for record in [true, false] {
                let mut router = node(DeviceType::Router, OUR_ADDR);
                router.nib.parent_address = ShortAddress::BROADCAST;
                neighbour_with_cost(&mut router, NEXT_HOP, 1);
                neighbour_with_cost(&mut router, PEER, 1);
                let destination = CONCENTRATOR;
                if many_to_one {
                    router
                        .routing
                        .update_route_many_to_one(destination, NEXT_HOP, 2, HighRam)
                        .unwrap();
                    if !record {
                        router.routing.clear_route_record_required(destination);
                    }
                } else {
                    router
                        .routing
                        .update_route(destination, NEXT_HOP, 2)
                        .unwrap();
                }
                let send = |router: &mut NwkLayer<MockMac>| {
                    if relayed {
                        let mut bytes = [0u8; 128];
                        let header = frame(NwkFrameType::Data, PEER, destination);
                        let len = encode(&header, &[1], &mut bytes);
                        let _ = block_on(router.process_incoming_nwk_frame_from(
                            &bytes[..len],
                            200,
                            Some(PEER),
                        ));
                    } else {
                        let _ =
                            block_on(router.nlde_data_request(destination, 5, &[1], false, false));
                    }
                };
                router.mac.set_busy_channel(1);
                send(&mut router);
                assert_eq!(router.routing.next_hop(destination), Some(NEXT_HOP));
                assert!(router.pending_route_errors.is_empty());
                send(&mut router);
                let sent = router.mac.tx_history().last().unwrap();
                assert_eq!(tx_short_dst(sent), Some(NEXT_HOP));
            }
        }
    }
}

/// The same for a concentrator's source route.
#[test]
#[cfg(feature = "concentrator")]
fn a_busy_channel_leaves_a_source_route_in_place() {
    let mut concentrator = running_concentrator();
    neighbour_with_cost(&mut concentrator, PEER, 1);
    concentrator.source_route_table.insert(FAR, &[PEER]);
    concentrator.mac.set_busy_channel(1);
    let result = block_on(concentrator.nlde_data_request(FAR, 5, &[1], false, false));
    assert_eq!(result.err(), Some(NwkStatus::ChannelAccessFailure));
    assert!(concentrator.source_route_table.lookup(FAR).is_some());
    concentrator.mac.set_tx_failures(1);
    assert!(block_on(concentrator.nlde_data_request(FAR, 5, &[1], false, false)).is_err());
    assert!(concentrator.source_route_table.lookup(FAR).is_none());
}

/// The concentrator is a neighbour, and one frame to it was lost. Its next
/// Link Status proves the link, so neither this router nor its children wait
/// for the next many-to-one Route Request.
#[test]
#[cfg(feature = "router")]
fn a_failed_many_to_one_route_does_not_block_a_neighbour() {
    use crate::routing::ConcentratorType::HighRam;
    let mut router = node(DeviceType::Router, OUR_ADDR);
    router.nib.parent_address = ShortAddress::BROADCAST;
    neighbour_with_cost(&mut router, CONCENTRATOR, 1);
    router
        .routing
        .update_route_many_to_one(CONCENTRATOR, CONCENTRATOR, 1, HighRam)
        .unwrap();
    router.routing.clear_route_record_required(CONCENTRATOR);
    router.mac.set_tx_failures(1);
    let send = |router: &mut NwkLayer<MockMac>| {
        block_on(router.nlde_data_request(CONCENTRATOR, 30, &[1], false, true)).map(drop)
    };
    assert_eq!(send(&mut router), Err(NwkStatus::RouteError));
    assert!(router.routing.has_failed_many_to_one(CONCENTRATOR));
    assert_eq!(
        send(&mut router),
        Err(NwkStatus::RouteError),
        "the link is unconfirmed now"
    );

    neighbour_with_cost(&mut router, CONCENTRATOR, 1);
    assert_eq!(send(&mut router), Ok(()));
    let mut bytes = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Data, FAR, CONCENTRATOR),
        &[1],
        &mut bytes,
    );
    router.mac.clear_tx_history();
    let _ = block_on(router.process_incoming_nwk_frame_from(&bytes[..len], 200, Some(FAR)));
    assert_eq!(
        tx_short_dst(&router.mac.tx_history()[0]),
        Some(CONCENTRATOR)
    );
}

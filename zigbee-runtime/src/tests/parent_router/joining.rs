//! Beacons, association, parent commands, relaying and APS tables.

use super::*;

#[test]
fn a_joined_relay_tick_runs_routing_but_not_parent_maintenance() {
    // A relay routes (permit-join expiry / router maintenance run) but is
    // not a parent: it never services MAC parent commands, ages children,
    // or sends a Parent Announce. This is the routing/parent split enforced
    // by the typed role rather than the `router` feature alone.
    let mut relay = relay();
    {
        let nib = relay.bdb_mut().zdo_mut().aps_mut().nwk_mut().nib_mut();
        nib.permit_joining = true;
        nib.permit_joining_duration = 1;
    }
    relay.mac_mut().enqueue_command_event(beacon_request());
    // A relay's role state is the zero-sized `NonParentState`, and the
    // Parent Announce schedule/transmit helpers are bounded on
    // `ParentRole`, so the type system already forbids a relay from ever
    // scheduling (or servicing) a Parent Announce.
    relay.mac_mut().clear_tx_history();

    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(relay.tick(1, &mut clusters));

    // Routing maintenance ran: the finite permit window expired.
    assert!(
        !relay.bdb().zdo().aps().nwk().nib().permit_joining,
        "a relay runs permit-join expiry (routing maintenance)"
    );
    // Parent-command servicing did NOT run: the queued beacon request is
    // left untouched (no beacon response emitted).
    assert!(
        relay.mac().beacon_responses().is_empty(),
        "a relay never services MAC parent commands"
    );
    // No parent broadcast (Parent Announce) went out on the tick.
    assert!(
        relay.mac().tx_history().is_empty(),
        "a relay emits no parent broadcast on the tick"
    );
}

#[test]
fn beacon_uses_nib_capacity_and_join_state() {
    let mut device = router();
    {
        let nib = device.bdb_mut().zdo_mut().aps_mut().nwk_mut().nib_mut();
        nib.max_routers = 0;
        nib.max_children = 1;
    }
    open_for_joining(&mut device, 0xFF);
    device.mac_mut().enqueue_command_event(beacon_request());
    assert_eq!(block_on(device.service_parent_commands()).processed, 1);

    let response = &device.mac().beacon_responses()[0];
    let beacon = parse_zigbee_beacon(response.beacon_payload.as_slice());
    assert_eq!(beacon.protocol_id, 0);
    assert_eq!(beacon.stack_profile, 2);
    assert_eq!(beacon.protocol_version, 2);
    assert!(!beacon.router_capacity);
    assert!(beacon.end_device_capacity);
    assert_eq!(beacon.device_depth, 3);
    assert_eq!(beacon.extended_pan_id, [0xA5; 8]);
    assert_eq!(beacon.tx_offset, [0xFF; 3]);
    assert_eq!(beacon.update_id, 7);
    assert!(response.association_permit);

    let _ = associate_sleepy_child(&mut device);
    device.mac_mut().enqueue_command_event(beacon_request());
    block_on(device.service_parent_commands());
    let full = device.mac().beacon_responses().last().unwrap();
    let full_payload = parse_zigbee_beacon(full.beacon_payload.as_slice());
    assert!(!full_payload.end_device_capacity);
    assert!(!full.association_permit);
}

#[test]
fn association_is_accepted_or_denied_by_policy_and_capacity() {
    let mut accepted = router();
    let short = associate_sleepy_child(&mut accepted);
    assert_ne!(short, ShortAddress(0xFFFF));
    assert_eq!(
        accepted
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        Some(short)
    );

    let mut closed = router();
    closed
        .mac_mut()
        .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
    block_on(closed.service_parent_commands());
    assert_eq!(
        closed.mac().association_responses()[0].status,
        AssociationStatus::PanAccessDenied
    );

    let mut full = router();
    full.bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .max_children = 0;
    open_for_joining(&mut full, 0xFF);
    full.mac_mut()
        .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
    block_on(full.service_parent_commands());
    assert_eq!(
        full.mac().association_responses()[0].status,
        AssociationStatus::PanAtCapacity
    );

    let mut invalid = router();
    open_for_joining(&mut invalid, 0xFF);
    let mut capabilities = sleepy_child_capabilities();
    capabilities.allocate_address = false;
    invalid
        .mac_mut()
        .enqueue_command_event(association_request(CHILD_IEEE, capabilities));
    block_on(invalid.service_parent_commands());
    assert_eq!(
        invalid.mac().association_responses()[0].status,
        AssociationStatus::PanAccessDenied
    );
}

#[test]
fn tick_expires_finite_permit_but_not_indefinite_permit() {
    let mut finite = router();
    open_for_joining(&mut finite, 2);
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(finite.tick(1, &mut clusters));
    assert!(finite.mac().association_permit());
    block_on(finite.tick(1, &mut clusters));
    assert!(!finite.mac().association_permit());
    assert!(!finite.bdb().zdo().aps().nwk().nib().permit_joining);

    let mut indefinite = router();
    open_for_joining(&mut indefinite, 0xFF);
    block_on(indefinite.tick(u16::MAX, &mut clusters));
    assert!(indefinite.mac().association_permit());
    assert_eq!(
        indefinite
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .nib()
            .permit_joining_duration,
        0xFF
    );
}

#[test]
fn child_poll_sends_one_frame_and_tracks_remaining_pending_data() {
    let mut device = router();
    let child = associate_sleepy_child(&mut device);
    {
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        // Queue real NWK frames: the poll path now validates/refreshes
        // queued security instead of blindly transmitting arbitrary bytes.
        block_on(nwk.nlde_data_request(child, 1, &[1, 2], false, false)).unwrap();
        block_on(nwk.nlde_data_request(child, 1, &[3, 4], false, false)).unwrap();
    }
    device.mac_mut().clear_tx_history();
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    block_on(device.service_parent_commands());

    assert_eq!(device.mac().tx_history().len(), 1);
    assert!(device.mac().tx_history()[0].indirect);
    let first = device.mac().tx_history()[0].payload.as_slice();
    let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(first).unwrap();
    assert_eq!(&first[header_len..], &[1, 2]);
    assert_eq!(
        device.mac().indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), true))
    );

    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    block_on(device.service_parent_commands());
    assert_eq!(device.mac().tx_history().len(), 2);
    assert_eq!(
        device.mac().indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), false))
    );
}

/// The runtime passes both kinds of request on: the frame goes out either way,
/// only the poll is a sign of life.
#[test]
fn a_poll_and_a_handoff_both_send_the_frame_but_only_the_poll_is_a_keepalive() {
    const CHILD: ShortAddress = ShortAddress(0x2233);
    for heard in [true, false] {
        let mut device = router();
        authenticated_sleepy_child(&mut device, CHILD);
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        block_on(nwk.nlde_data_request(CHILD, 1, &[1, 2], false, false)).unwrap();
        assert_eq!(nwk.mark_parent_annce_pending(), 1);
        device.mac_mut().clear_tx_history();
        let source = MacAddress::Short(PAN, CHILD);
        device.mac_mut().enqueue_command_event(if heard {
            data_request(source)
        } else {
            MacCommandEvent::IndirectHandoff(source)
        });
        block_on(device.service_parent_commands());

        assert_eq!(device.mac().tx_history().len(), 1);
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        assert_eq!(!nwk.has_parent_annce_pending(), heard);
    }
}

#[test]
fn unknown_and_extended_polls_do_not_dequeue_nwk_indirect_data() {
    let mut device = router();
    let child = associate_sleepy_child(&mut device);
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .enqueue_indirect_for_child(child, &[9])
        .unwrap();
    device.mac_mut().clear_tx_history();
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, ShortAddress(0x7788))));
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Extended(PAN, CHILD_IEEE)));
    block_on(device.service_parent_commands());
    assert!(device.mac().tx_history().is_empty());
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(child)
    );
}

#[test]
fn expired_indirect_transaction_clears_frame_pending() {
    let mut device = router();
    let child = associate_sleepy_child(&mut device);
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .enqueue_indirect_for_child(child, &[9])
        .unwrap();
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(device.tick(8, &mut clusters));

    assert!(
        !device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(child)
    );
    assert_eq!(
        device.mac().indirect_pending_history().last(),
        Some(&(MacAddress::Short(PAN, child), false))
    );
}

#[test]
fn command_drain_is_bounded_to_four_events() {
    let mut device = router();
    for _ in 0..5 {
        device.mac_mut().enqueue_command_event(beacon_request());
    }
    let first = block_on(device.service_parent_commands());
    assert_eq!(first.processed, 4);
    assert_eq!(device.mac().beacon_responses().len(), 4);
    let second = block_on(device.service_parent_commands());
    assert_eq!(second.processed, 1);
    assert_eq!(device.mac().beacon_responses().len(), 5);
}

#[test]
fn update_device_waits_for_association_response_delivery() {
    let mut device = centralized_router();
    open_for_joining(&mut device, 0xFF);

    block_on(
        device.handle_parent_command(association_request(CHILD_IEEE, sleepy_child_capabilities())),
    )
    .unwrap();
    let response = device.mac().association_responses()[0].clone();
    assert!(
        device.mac().tx_history().is_empty(),
        "queueing the Association Response must not notify the Trust Center"
    );
    assert!(
        !device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .child_is_authorized(&CHILD_IEEE)
    );

    let step = block_on(device.service_parent_commands());
    assert_eq!(step.processed, 1);
    assert_eq!(step.failures, 0);
    assert_eq!(
        device.mac().tx_history().len(),
        2,
        "the global TC key produces encrypted and NWK-only Update-Device copies"
    );
    assert_eq!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        Some(response.short_address)
    );
}

#[test]
fn coordinator_admits_its_child_without_sending_update_device_to_itself() {
    let mut device = centralized_coordinator();
    open_for_joining(&mut device, 0xFF);

    block_on(
        device.handle_parent_command(association_request(CHILD_IEEE, sleepy_child_capabilities())),
    )
    .unwrap();
    let response = device.mac().association_responses()[0].clone();
    let step = block_on(device.service_parent_commands());

    assert_eq!(step.failures, 0);
    assert!(
        device.mac().tx_history().is_empty(),
        "the local Trust Center must not send Update-Device to itself"
    );
    assert_eq!(
        device.take_pending_security_indication(),
        Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(
            zigbee_aps::apsme::ApsmeUpdateDeviceIndication {
                source_address: ROUTER_IEEE,
                device_address: CHILD_IEEE,
                device_short_address: response.short_address,
                status: zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }
        ))
    );
}

#[test]
fn failed_association_response_delivery_rolls_back_a_provisional_child() {
    let mut device = centralized_router();
    open_for_joining(&mut device, 0xFF);
    block_on(
        device.handle_parent_command(association_request(CHILD_IEEE, sleepy_child_capabilities())),
    )
    .unwrap();
    let response = device.mac().association_responses()[0].clone();

    assert_eq!(
        block_on(
            device.handle_parent_command(MacCommandEvent::AssociationResponseDelivery(
                MlmeAssociateResponseDelivery {
                    device_address: CHILD_IEEE,
                    short_address: response.short_address,
                    status: AssociationStatus::Success,
                    result: Err(MacError::NoAck),
                },
            ),)
        ),
        Err(MacError::NoAck)
    );
    assert_eq!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        None
    );
}

#[test]
fn sleepy_rejoin_notifies_the_trust_center_only_after_the_response_poll() {
    let mut device = centralized_router();
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .permit_joining = true;
    let old_address = ShortAddress(0x3344);

    block_on(device.handle_child_rejoin_request(
        old_address,
        CHILD_IEEE,
        sleepy_child_capabilities().to_byte(),
        false,
    ));
    assert!(device.mac().tx_history().is_empty());
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(old_address)
    );
    assert_eq!(device.pending_child_update_count(), 1);

    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, old_address)));
    let step = block_on(device.service_parent_commands());
    assert_eq!(step.processed, 1);
    assert_eq!(step.failures, 0);
    assert_eq!(device.pending_child_update_count(), 0);
    let history = device.mac().tx_history();
    assert_eq!(history.len(), 3);
    assert!(history[0].indirect);
    let response = history[0].payload.as_slice();
    let (header, consumed) = zigbee_nwk::frames::NwkHeader::parse(response).unwrap();
    assert_eq!(header.dst_addr, old_address);
    assert!(!header.frame_control.security);
    assert_eq!(
        &response[consumed..],
        &[
            zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
            old_address.0 as u8,
            (old_address.0 >> 8) as u8,
            0,
        ]
    );
}

#[test]
fn distributed_security_rejects_an_unsecured_trust_center_rejoin() {
    let mut device = router();
    let old_address = ShortAddress(0x4455);
    let mut capability = sleepy_child_capabilities();
    capability.rx_on_when_idle = true;

    block_on(device.handle_child_rejoin_request(
        old_address,
        CHILD_IEEE,
        capability.to_byte(),
        false,
    ));

    assert_eq!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        None
    );
    let history = device.mac().tx_history();
    assert_eq!(history.len(), 1);
    let response = history[0].payload.as_slice();
    let (_, consumed) = zigbee_nwk::frames::NwkHeader::parse(response).unwrap();
    assert_eq!(
        &response[consumed..],
        &[
            zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
            0xFF,
            0xFF,
            0x02,
        ]
    );
}

#[test]
fn distributed_parent_transports_the_network_key_after_association() {
    let mut device = router();
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .security_mut()
        .set_distributed_security_link_key(
            zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
    {
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        let nib = nwk.nib_mut();
        nib.ieee_address = ROUTER_IEEE;
        nib.security_enabled = true;
        nib.active_key_seq_number = 0;
        nib.outgoing_frame_counter_limit = 0x400;
    }
    open_for_joining(&mut device, 0xFF);
    let mut capability = sleepy_child_capabilities();
    capability.rx_on_when_idle = true;
    device
        .mac_mut()
        .enqueue_command_event(association_request(CHILD_IEEE, capability));

    let step = block_on(device.service_parent_commands());
    assert_eq!(step.processed, 2);
    assert_eq!(step.failures, 0);
    let record = device
        .mac()
        .tx_history()
        .last()
        .expect("distributed Transport-Key is transmitted");
    let on_air = record.payload.as_slice();
    let (nwk_header, nwk_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
    assert!(!nwk_header.frame_control.security);

    let aps_frame = &on_air[nwk_len..];
    let (aps_header, aps_len) = zigbee_aps::frames::ApsHeader::parse(aps_frame).unwrap();
    assert!(aps_header.frame_control.security);
    let (security_header, security_len) =
        zigbee_aps::security::ApsSecurityHeader::parse(&aps_frame[aps_len..]).unwrap();
    assert_eq!(security_header.source_address, Some(ROUTER_IEEE));
    let aad_len = aps_len + security_len;
    let mut aad = [0u8; 32];
    aad[..aad_len].copy_from_slice(&aps_frame[..aad_len]);
    aad[aps_len] = (aad[aps_len] & !0x07) | zigbee_aps::security::SEC_LEVEL_ENC_MIC_32;
    let transport_key = zigbee_aps::security::derive_key_transport_key(
        &zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
    );
    let command = zigbee_aps::security::ApsSecurity::new()
        .decrypt(
            &aad[..aad_len],
            &aps_frame[aad_len..],
            &transport_key,
            &security_header,
        )
        .expect("distributed Transport-Key authenticates");
    assert_eq!(
        command[0],
        zigbee_aps::frames::ApsCommandId::TransportKey as u8
    );
    assert_eq!(command[1], 0x01);
    assert_eq!(&command[19..27], &CHILD_IEEE);
    assert_eq!(&command[27..35], &[0xFF; 8]);
}

#[test]
fn runtime_forwards_a_tunneled_apdu_unchanged_to_a_sleepy_child() {
    let mut device = centralized_router();
    {
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        nwk.nib_mut().permit_joining = true;
        nwk.handle_child_association(CHILD_IEEE, sleepy_child_capabilities().to_byte())
            .unwrap();
    }
    let child = device
        .bdb()
        .zdo()
        .aps()
        .nwk()
        .known_child_by_ieee(&CHILD_IEEE)
        .unwrap();

    let embedded_header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Command as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: true,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: None,
        group_address: None,
        cluster_id: None,
        profile_id: None,
        src_endpoint: None,
        aps_counter: 7,
        extended_header: None,
    };
    let mut embedded = [0u8; 64];
    let embedded_header_len = embedded_header.serialize(&mut embedded);
    let embedded_security = zigbee_aps::security::ApsSecurityHeader {
        security_control: (zigbee_aps::security::KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
        frame_counter: 9,
        source_address: Some(TC_IEEE),
        key_seq_number: None,
    };
    let embedded_security_len = embedded_security.serialize(&mut embedded[embedded_header_len..]);
    let embedded_len = embedded_header_len + embedded_security_len + 5;
    embedded[embedded_header_len + embedded_security_len..embedded_len]
        .copy_from_slice(&[1, 2, 3, 4, 5]);

    let outer_header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Command as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: None,
        group_address: None,
        cluster_id: None,
        profile_id: None,
        src_endpoint: None,
        aps_counter: 8,
        extended_header: None,
    };
    let mut outer = [0u8; 96];
    let outer_header_len = outer_header.serialize(&mut outer);
    outer[outer_header_len] = zigbee_aps::frames::ApsCommandId::Tunnel as u8;
    outer[outer_header_len + 1..outer_header_len + 9].copy_from_slice(&CHILD_IEEE);
    outer[outer_header_len + 9..outer_header_len + 9 + embedded_len]
        .copy_from_slice(&embedded[..embedded_len]);
    let outer_len = outer_header_len + 9 + embedded_len;

    let nwk_header = zigbee_nwk::frames::NwkHeader {
        frame_control: zigbee_nwk::frames::NwkFrameControl {
            frame_type: zigbee_nwk::frames::NwkFrameType::Data as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: true,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: false,
            end_device_initiator: false,
        },
        dst_addr: ROUTER,
        src_addr: ShortAddress::COORDINATOR,
        radius: 5,
        seq_number: 9,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut nwk_frame = [0u8; 128];
    let nwk_header_len = nwk_header.serialize(&mut nwk_frame);
    let nwk_security = zigbee_nwk::security::NwkSecurityHeader {
        security_control: zigbee_nwk::security::NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: 1,
        source_address: TC_IEEE,
        key_seq_number: 0,
    };
    let nwk_security_len = nwk_security.serialize(&mut nwk_frame[nwk_header_len..]);
    let aad_len = nwk_header_len + nwk_security_len;
    let ciphertext = zigbee_nwk::security::NwkSecurity::new()
        .encrypt(
            &nwk_frame[..aad_len],
            &outer[..outer_len],
            &NETWORK_KEY,
            &nwk_security,
        )
        .unwrap();
    nwk_frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
    nwk_frame[nwk_header_len] &= !0x07;
    let frame_len = aad_len + ciphertext.len();
    let indication = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: MacFrame::from_slice(&nwk_frame[..frame_len]).unwrap(),
        security_use: false,
    };

    let mut clusters: [ClusterRef<'_>; 0] = [];
    assert!(block_on(device.process_incoming(&indication, &mut clusters)).is_none());
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(child)
    );

    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
    block_on(device.service_parent_commands());
    let record = &device.mac().tx_history()[0];
    assert!(record.indirect);
    let bytes = record.payload.as_slice();
    let (forward_header, consumed) = zigbee_nwk::frames::NwkHeader::parse(bytes).unwrap();
    assert!(!forward_header.frame_control.security);
    assert_eq!(&bytes[consumed..], &embedded[..embedded_len]);
}

// ── APS binding/group persistence ───────────────────────

#[test]
fn aps_tables_are_network_bound_and_persisted_only_when_dirty() {
    use crate::aps_table_store::{ApsTableStore, ApsTableStoreError, RamApsTableStore};
    use zigbee_aps::binding::BindingEntry;

    let mut device = centralized_router();
    let mut store = RamApsTableStore::new();

    assert!(device.aps_tables_dirty());
    assert!(device.save_aps_tables_if_dirty(&mut store).unwrap());
    assert!(!device.aps_tables_dirty());
    assert!(!device.save_aps_tables_if_dirty(&mut store).unwrap());

    let aps = device.bdb_mut().zdo_mut().aps_mut();
    aps.binding_table_mut()
        .add(BindingEntry::unicast(ROUTER_IEEE, 1, 0x0006, CHILD_IEEE, 1))
        .unwrap();
    assert!(aps.group_table_mut().add_group(0x1234, 1));
    assert!(device.aps_tables_dirty());
    assert!(device.save_aps_tables_if_dirty(&mut store).unwrap());
    assert_eq!(
        store.load().unwrap().unwrap().bindings().len(),
        1,
        "the whole binding table is stored"
    );

    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_aps_tables(&mut store).unwrap(), 2);
    assert!(!rebooted.aps_tables_dirty());
    assert_eq!(rebooted.bdb().zdo().aps().binding_table().len(), 1);
    assert!(
        rebooted
            .bdb()
            .zdo()
            .aps()
            .group_table()
            .is_member(0x1234, 1)
    );

    let mut foreign = centralized_router();
    foreign
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .extended_pan_id = [0x5C; 8];
    assert_eq!(
        foreign.restore_aps_tables(&mut store),
        Err(ApsTableStoreError::ForeignNetwork)
    );
    assert!(foreign.bdb().zdo().aps().binding_table().is_empty());

    rebooted.clear_persisted_aps_tables(&mut store).unwrap();
    assert!(rebooted.bdb().zdo().aps().binding_table().is_empty());
    assert!(rebooted.bdb().zdo().aps().group_table().is_empty());
    assert!(store.load().unwrap().unwrap().is_empty());
    assert!(!rebooted.aps_tables_dirty());
}

#[test]
fn application_link_keys_reserve_before_use_and_skip_old_ranges_on_restore() {
    use crate::aps_table_store::{ApsTableStore, RamApsTableStore};
    use zigbee_aps::security::{ApsKeyOrigin, ApsKeyType, ApsLinkKeyEntry, ApsReplayCounter};

    let partner = [0xA6; 8];
    let key = [0x5D; 16];
    let mut device = centralized_router();
    device
        .aps_mut()
        .security_mut()
        .add_key(ApsLinkKeyEntry {
            partner_address: partner,
            key,
            key_type: ApsKeyType::ApplicationLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    let mut store = RamApsTableStore::new();

    device.save_aps_tables(&mut store).unwrap();
    let live = device
        .aps()
        .security()
        .find_key(&partner, ApsKeyType::ApplicationLinkKey)
        .unwrap();
    assert_eq!(live.outgoing_frame_counter, 0);
    assert_eq!(live.outgoing_frame_counter_limit, 0x400);
    assert_eq!(
        store.load().unwrap().unwrap().application_keys()[0].outgoing_frame_counter_limit,
        0x400
    );

    let live = device
        .aps_mut()
        .security_mut()
        .find_key_mut(&partner, ApsKeyType::ApplicationLinkKey)
        .unwrap();
    live.outgoing_frame_counter = 0x3F0;
    live.incoming_frame_counter = 17;
    live.incoming_frame_counter_valid = true;
    assert!(device.aps_tables_dirty());
    device.save_aps_tables(&mut store).unwrap();
    let live = device
        .aps()
        .security()
        .find_key(&partner, ApsKeyType::ApplicationLinkKey)
        .unwrap();
    assert_eq!(live.outgoing_frame_counter, 0x400);
    assert_eq!(live.outgoing_frame_counter_limit, 0x800);

    let mut replay_store = RamSecurityStateStore::new();
    let mut replay_state = PersistentSecurityState::empty();
    replay_state.commissioned = true;
    replay_state.extended_pan_id = device.bdb().zdo().nwk().nib().extended_pan_id;
    replay_state.ieee_address = device.bdb().zdo().nwk().nib().ieee_address;
    replay_store.store(&replay_state).unwrap();
    replay_store
        .commit_replay_counter(PersistentReplayCounter::Aps(
            ApsReplayCounter::from_verified(
                ApsKeyOrigin::KeyPair {
                    partner,
                    key_type: ApsKeyType::ApplicationLinkKey,
                },
                partner,
                &key,
                23,
            ),
        ))
        .unwrap();

    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_aps_tables(&mut store).unwrap(), 1);
    let snapshot_restored = rebooted
        .aps()
        .security()
        .find_key(&partner, ApsKeyType::ApplicationLinkKey)
        .unwrap();
    assert_eq!(snapshot_restored.key, key);
    assert_eq!(snapshot_restored.outgoing_frame_counter, 0x800);
    assert_eq!(snapshot_restored.outgoing_frame_counter_limit, 0xC00);
    assert_eq!(snapshot_restored.incoming_frame_counter, 17);
    assert!(snapshot_restored.incoming_frame_counter_valid);
    assert_eq!(
        rebooted
            .restore_incoming_replay_state(&mut replay_store)
            .unwrap(),
        1
    );
    let replay_restored = rebooted
        .aps()
        .security()
        .find_key(&partner, ApsKeyType::ApplicationLinkKey)
        .unwrap();
    assert_eq!(replay_restored.incoming_frame_counter, 23);
    assert!(replay_restored.incoming_frame_counter_valid);
    assert_eq!(
        store.load().unwrap().unwrap().application_keys()[0].outgoing_frame_counter_limit,
        0xC00
    );
}

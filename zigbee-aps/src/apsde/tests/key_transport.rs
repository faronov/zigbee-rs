//! Tunnelling, Transport Key acceptance, distributed security and Switch
//! Key.

use super::*;

#[test]
#[cfg(feature = "router")]
fn coordinator_handles_its_child_update_locally_without_air_traffic() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;

    aps.indicate_local_update_device(
        CHILD_IEEE,
        CHILD_SHORT,
        crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
    )
    .unwrap();

    assert!(aps.nwk().mac().tx_history().is_empty());
    assert_eq!(
        aps.take_pending_security_indication(),
        Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
            crate::apsme::ApsmeUpdateDeviceIndication {
                source_address: LOCAL_IEEE,
                device_address: CHILD_IEEE,
                device_short_address: CHILD_SHORT,
                status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }
        ))
    );
}

#[test]
#[cfg(feature = "router")]
fn tunneled_aps_frame_is_forwarded_unchanged_and_without_nwk_security() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::Router);
    nwk.set_joined(true);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = LOCAL_SHORT;
        nib.ieee_address = LOCAL_IEEE;
        nib.permit_joining = true;
    }
    let child = nwk
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: false,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let mut aps = ApsLayer::new(nwk);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;

    let command = [crate::frames::ApsCommandId::TransportKey as u8, 0x01, 0xA5];
    let transport_key =
        crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
    let mut embedded = [0u8; 80];
    let embedded_len = build_tc_secured_command_frame(
        &aps.security,
        &transport_key,
        &TC_IEEE,
        1,
        2,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut embedded,
    )
    .unwrap();
    let mut tunnel_data = [0u8; 88];
    tunnel_data[..8].copy_from_slice(&CHILD_IEEE);
    tunnel_data[8..8 + embedded_len].copy_from_slice(&embedded[..embedded_len]);

    aps.handle_tunnel(
        &tunnel_data[..8 + embedded_len],
        ShortAddress::COORDINATOR,
        true,
        false,
    );
    let tunnel = aps.take_pending_tunnel().expect("the Tunnel is accepted");
    assert_eq!(tunnel.frame(), &embedded[..embedded_len]);
    block_on(aps.forward_tunnel(&tunnel)).unwrap();
    assert!(aps.nwk().indirect_queue().has_pending(child));

    block_on(
        aps.nwk_mut()
            .service_child_data_request(MacAddress::Short(TEST_PAN, child)),
    )
    .unwrap();
    let record = &aps.nwk().mac().tx_history()[0];
    let bytes = record.payload.as_slice();
    let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(bytes).unwrap();
    assert!(!nwk_header.frame_control.security);
    assert_eq!(&bytes[nwk_header_len..], &embedded[..embedded_len]);
}

#[test]
#[cfg(feature = "router")]
fn transport_key_requires_authenticated_trust_center_security() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = LOCAL_SHORT;
        nib.parent_address = ShortAddress::COORDINATOR;
        nib.ieee_address = LOCAL_IEEE;
    }
    let mut aps = ApsLayer::new(nwk);
    let transported_key = [0xA5; 16];
    let command = network_key_command(transported_key, 7, LOCAL_IEEE);
    let unsecured = unsecured_command_frame(&command, 1);
    let mut decrypted = ApsFrameBuffer::new();

    let _ = aps.process_incoming_aps_frame(
        &unsecured,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    assert!(aps.nwk().security().active_key().is_none());

    let transport_key =
        crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
    let mut secured = [0u8; 80];
    let secured_len = build_tc_secured_command_frame(
        &aps.security,
        &transport_key,
        &TC_IEEE,
        2,
        1,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    let _ = aps.process_incoming_aps_frame(
        &secured[..secured_len],
        CHILD_SHORT,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );

    let active = aps.nwk().security().active_key().unwrap();
    assert_eq!(active.key, transported_key);
    assert_eq!(active.seq_number, 7);
    assert_eq!(aps.aib().aps_trust_center_address, TC_IEEE);
    assert_eq!(
        aps.take_network_key_join_method(),
        Some(crate::NetworkKeyJoinMethod::CentralizedPreconfiguredGlobal)
    );
}

#[test]
fn distributed_network_key_is_accepted_only_from_the_associated_parent() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = LOCAL_SHORT;
        nib.parent_address = CHILD_SHORT;
        nib.ieee_address = LOCAL_IEEE;
    }
    let mut aps = ApsLayer::new(nwk);
    aps.security_mut()
        .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
    let transported_key = [0xD7; 16];
    let command = network_key_command_from(transported_key, 4, LOCAL_IEEE, BROADCAST_IEEE);
    let transport_key = crate::security::derive_key_transport_key(
        &crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
    );
    let mut secured = [0u8; 80];
    let secured_len = build_tc_secured_command_frame(
        &aps.security,
        &transport_key,
        &PARENT_IEEE,
        2,
        1,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    let mut decrypted = ApsFrameBuffer::new();

    aps.process_incoming_aps_frame(
        &secured[..secured_len],
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    assert!(aps.nwk().security().active_key().is_none());

    let secured_len = build_tc_secured_command_frame(
        &aps.security,
        &transport_key,
        &PARENT_IEEE,
        3,
        2,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    aps.process_incoming_aps_frame(
        &secured[..secured_len],
        CHILD_SHORT,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    assert_eq!(
        aps.nwk().security().active_key().map(|entry| entry.key),
        Some(transported_key)
    );
    assert_eq!(aps.aib().aps_trust_center_address, BROADCAST_IEEE);
    assert_eq!(
        aps.take_network_key_join_method(),
        Some(crate::NetworkKeyJoinMethod::DistributedSecurityGlobal)
    );
}

#[test]
fn distributed_network_key_rejects_transport_under_the_wrong_global_key() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = LOCAL_SHORT;
        nib.parent_address = CHILD_SHORT;
        nib.ieee_address = LOCAL_IEEE;
    }
    let mut aps = ApsLayer::new(nwk);
    aps.security_mut()
        .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
    let transported_key = [0xD8; 16];
    let command = network_key_command_from(transported_key, 5, LOCAL_IEEE, BROADCAST_IEEE);
    let wrong_transport_key =
        crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
    let mut secured = [0u8; 80];
    let secured_len = build_tc_secured_command_frame(
        &aps.security,
        &wrong_transport_key,
        &PARENT_IEEE,
        2,
        1,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    let mut decrypted = ApsFrameBuffer::new();

    aps.process_incoming_aps_frame(
        &secured[..secured_len],
        CHILD_SHORT,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );

    assert!(aps.nwk().security().active_key().is_none());
    assert!(aps.take_network_key_join_method().is_none());
    assert_ne!(aps.aib().aps_trust_center_address, BROADCAST_IEEE);
}

#[test]
#[cfg(feature = "router")]
fn distributed_network_rejects_network_key_update_and_switch_key() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
    let update = unsecured_command_frame(
        &network_key_command([0xC8; 16], 1, BROADCAST_NETWORK_KEY_DESTINATION),
        3,
    );
    let mut decrypted = ApsFrameBuffer::new();

    aps.process_incoming_aps_frame(
        &update,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
        &mut decrypted,
    );
    assert!(aps.nwk().security().key_by_seq(1).is_none());

    aps.nwk_mut()
        .security_mut()
        .stage_network_key([0xB9; 16], 1);
    let switch = unsecured_command_frame(&[crate::frames::ApsCommandId::SwitchKey as u8, 1], 4);
    aps.process_incoming_aps_frame(
        &switch,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
        &mut decrypted,
    );
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
    assert_eq!(aps.nwk().nib().active_key_seq_number, 0);
}

#[test]
#[cfg(feature = "router")]
fn distributed_network_rejects_trust_center_key_management_commands() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
    let mut decrypted = ApsFrameBuffer::new();

    let request = unsecured_command_frame(
        &[
            crate::frames::ApsCommandId::RequestKey as u8,
            crate::apsme::ApsRequestKeyType::TrustCenterLink as u8,
        ],
        5,
    );
    aps.process_incoming_aps_frame(
        &request,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some(TC_IEEE)),
        &mut decrypted,
    );

    let mut transport_key = [0u8; 34];
    transport_key[0] = crate::frames::ApsCommandId::TransportKey as u8;
    transport_key[1] = WIRE_KEY_TYPE_TC_LINK;
    transport_key[2..18].copy_from_slice(&[0xA7; 16]);
    transport_key[18..26].copy_from_slice(&LOCAL_IEEE);
    transport_key[26..34].copy_from_slice(&TC_IEEE);
    let transport = unsecured_command_frame(&transport_key, 6);
    aps.process_incoming_aps_frame(
        &transport,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some(TC_IEEE)),
        &mut decrypted,
    );

    assert!(aps.take_pending_security_indication().is_none());
    assert!(
        aps.security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .is_none()
    );
}

#[test]
#[cfg(feature = "router")]
fn public_default_key_cannot_override_an_installed_unique_tc_key() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let public_key = *aps.security.default_tc_link_key();
    aps.security
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: [0x77; 16],
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let command = network_key_command([0xE8; 16], 9, LOCAL_IEEE);
    let mut forged = [0u8; 80];
    let forged_len = build_tc_secured_command_frame(
        &aps.security,
        &public_key,
        &TC_IEEE,
        6,
        1,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut forged,
    )
    .unwrap();
    let mut decrypted = ApsFrameBuffer::new();
    let _ = aps.process_incoming_aps_frame(
        &forged[..forged_len],
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );

    assert!(aps.nwk().security().key_by_seq(9).is_none());
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
}

#[test]
#[cfg(feature = "router")]
fn authenticated_broadcast_network_key_is_staged_until_switch_key() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let next_key = [0xB6; 16];
    let transport = unsecured_command_frame(
        &network_key_command(next_key, 1, BROADCAST_NETWORK_KEY_DESTINATION),
        3,
    );
    let mut decrypted = ApsFrameBuffer::new();

    let _ = aps.process_incoming_aps_frame(
        &transport,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some([0x44; 8])),
        &mut decrypted,
    );
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
    assert_eq!(aps.nwk().security().key_by_seq(1).unwrap().key, next_key);

    let forged = unsecured_command_frame(
        &network_key_command([0xC7; 16], 2, BROADCAST_NETWORK_KEY_DESTINATION),
        4,
    );
    let _ = aps.process_incoming_aps_frame(
        &forged,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    assert!(aps.nwk().security().key_by_seq(2).is_none());

    let switch = unsecured_command_frame(&[crate::frames::ApsCommandId::SwitchKey as u8, 1], 5);
    let _ = aps.process_incoming_aps_frame(
        &switch,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);

    let _ = aps.process_incoming_aps_frame(
        &switch,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some([0x44; 8])),
        &mut decrypted,
    );
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);
    assert_eq!(aps.nwk().nib().active_key_seq_number, 1);
}

/// Finding F11: once a unique Trust Center link key is installed, a
/// Switch-Key APS-secured with the well-known global key must be
/// rejected; the same command under the unique key, or NWK-only
/// secured from the Trust Center, is accepted.
#[test]
#[cfg(feature = "router")]
fn switch_key_secured_with_the_global_key_is_rejected_after_unique_key() {
    let security = |aps_secured, default_key| IncomingCommandSecurity {
        nwk_secured: true,
        nwk_source: Some(TC_IEEE),
        nwk_originator: Some(TC_IEEE),
        aps_secured,
        aps_source: aps_secured.then_some(TC_IEEE),
        aps_key_identifier: aps_secured.then_some(crate::security::KEY_ID_DATA_KEY),
        aps_used_default_link_key: default_key,
        aps_used_distributed_link_key: false,
    };
    let node = || {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: [0x5A; 16],
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        assert!(
            aps.nwk_mut()
                .security_mut()
                .stage_network_key([0xB6; 16], 1)
        );
        aps
    };

    let mut aps = node();
    aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(true, true));
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);

    let mut aps = node();
    aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(true, false));
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);

    let mut aps = node();
    aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(false, false));
    assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);
}

#[test]
#[cfg(feature = "router")]
fn parent_network_key_copy_preserves_zero_destination_and_tc_source() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    aps.nwk_mut().nib_mut().permit_joining = true;
    let child = aps
        .nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: false,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    assert!(aps.nwk_mut().authorize_child(child));
    assert!(
        aps.nwk_mut()
            .security_mut()
            .stage_network_key([0xB6; 16], 1)
    );
    block_on(aps.forward_network_key_update(child, &CHILD_IEEE, 1)).unwrap();
    assert!(
        aps.nwk().mac().tx_history().is_empty(),
        "enqueue is not delivery"
    );
    assert!(matches!(
        block_on(
            aps.nwk_mut()
                .service_child_data_request(zigbee_types::MacAddress::Short(TEST_PAN, child))
        ),
        Ok(zigbee_nwk::ChildPollOutcome::Delivered {
            kind: zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1),
            ..
        })
    ));
    let tx = aps.nwk().mac().tx_history().last().unwrap();
    let (nwk_header, len) = zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
    assert_eq!(nwk_header.src_addr, LOCAL_SHORT);
    assert_eq!(nwk_header.dst_addr, child);
    let (aux, _) =
        zigbee_nwk::security::NwkSecurityHeader::parse(&tx.payload.as_slice()[len..]).unwrap();
    assert_eq!(aux.source_address, LOCAL_IEEE);
    assert_eq!(aux.key_seq_number, 0);
    let frame = nwk_payload(tx);
    let (header, header_len) = ApsHeader::parse(&frame).unwrap();
    assert!(!header.frame_control.security);
    assert!(!header.frame_control.ack_request);
    assert_eq!(
        &frame[header_len..],
        &network_key_command([0xB6; 16], 1, BROADCAST_NETWORK_KEY_DESTINATION)
    );
}

#[test]
#[cfg(feature = "router")]
fn parent_network_key_receive_exception_is_zero_destination_and_parent_only() {
    let parent = ShortAddress(0x1122);
    for (src, destination, tc, authenticated, accepted) in [
        (parent, [0; 8], TC_IEEE, true, true),
        (ShortAddress(0x1123), [0; 8], TC_IEEE, true, false),
        (parent, LOCAL_IEEE, TC_IEEE, true, false),
        (parent, [0; 8], [0x99; 8], true, false),
        (parent, [0; 8], TC_IEEE, false, false),
        (parent, [0xFF; 8], TC_IEEE, true, false),
    ] {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.nwk_mut().nib_mut().parent_address = parent;
        let frame =
            unsecured_command_frame(&network_key_command_from([0xB6; 16], 1, destination, tc), 1);
        let _ = aps.process_incoming_aps_frame(
            &frame,
            src,
            LOCAL_SHORT,
            100,
            IncomingNwkSecurity::new(authenticated, authenticated.then_some([0x44; 8])),
            &mut ApsFrameBuffer::new(),
        );
        assert_eq!(aps.nwk().security().staged_key().is_some(), accepted);
    }
}

#[test]
#[cfg(feature = "router")]
fn unsupported_initial_high_security_key_leaves_join_state_unchanged() {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::Router);
    nwk.nib_mut().ieee_address = LOCAL_IEEE;
    let mut aps = ApsLayer::new(nwk);
    let original_tc = aps.aib().aps_trust_center_address;
    aps.network_key_persistence_enabled = true;
    let mut transport = network_key_command([0xC7; 16], 1, LOCAL_IEEE);
    transport[1] = 0x05;
    aps.handle_transport_key(
        &transport[1..],
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: false,
            nwk_source: None,
            nwk_originator: None,
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_TRANSPORT),
            aps_used_default_link_key: true,
            aps_used_distributed_link_key: false,
        },
    );
    assert_eq!(aps.aib().aps_trust_center_address, original_tc);
    assert!(aps.nwk().security().active_key().is_none());
    assert!(aps.nwk().security().staged_key().is_none());
    assert!(aps.network_key_join_method.is_none());
    assert!(aps.network_key_forwarding_intent().is_none());
    assert!(!aps.pending_network_key_persistence);
}

#[test]
#[cfg(feature = "router")]
fn later_network_key_transport_supersedes_only_after_descriptor_authentication() {
    for (key_type, destination, authenticated, expected) in [
        (1, LOCAL_IEEE, true, crate::NetworkKeyForwardingIntent::Stop),
        (
            1,
            [0; 8],
            true,
            crate::NetworkKeyForwardingIntent::Forward(2),
        ),
        (5, [0; 8], true, crate::NetworkKeyForwardingIntent::Stop),
        (
            5,
            [0; 8],
            false,
            crate::NetworkKeyForwardingIntent::Forward(1),
        ),
    ] {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let first = network_key_command([0xB6; 16], 1, [0; 8]);
        let mut security = IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: false,
            aps_source: None,
            aps_key_identifier: None,
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        };
        aps.handle_transport_key(&first[1..], ShortAddress::COORDINATOR, security);
        assert_eq!(
            aps.network_key_forwarding_intent(),
            Some(crate::NetworkKeyForwardingIntent::Forward(1))
        );
        let mut later = network_key_command([0xC7; 16], 2, destination);
        later[1] = key_type;
        security.nwk_secured = authenticated;
        aps.handle_transport_key(&later[1..], ShortAddress::COORDINATOR, security);
        assert_eq!(aps.network_key_forwarding_intent(), Some(expected));
        if key_type == 5 {
            assert!(
                aps.nwk().security().key_by_seq(2).is_none(),
                "unsupported high-security keys must not be installed as standard keys"
            );
        }
    }
}

#[test]
#[cfg(feature = "router")]
fn all_ones_network_key_destination_is_not_a_broadcast_update() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let transport = unsecured_command_frame(&network_key_command([0xC7; 16], 2, BROADCAST_IEEE), 4);
    let mut decrypted = ApsFrameBuffer::new();

    let _ = aps.process_incoming_aps_frame(
        &transport,
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        42,
        IncomingNwkSecurity::new(true, Some(TC_IEEE)),
        &mut decrypted,
    );

    assert!(aps.nwk().security().key_by_seq(2).is_none());
}

/// R21+ §4.7.3.6: a Confirm-Key only proves possession of the **unique**
/// Trust Center link key. A Confirm-Key secured with the global
/// ZigBeeAlliance09 key — which every Zigbee device on earth knows — proves
/// nothing, so it must not be accepted *and* must not be counted as a
/// rejection either: the BDB exchange reads the rejection counter as a
/// hard failure that leaves the network, and anyone could forge this frame.
#[test]
#[cfg(feature = "router")]
fn confirm_key_secured_with_the_global_key_is_ignored() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let global_key = *aps.security().default_tc_link_key();
    // Even if the global key has been materialized as a per-TC table entry
    // (for example by a pre-R21 compatibility path), it is not unique and
    // must never authenticate Confirm-Key.
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: global_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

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
        false,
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
    let stats = aps.security_handshake_stats();
    assert_eq!(
        stats.confirm_key_successes, 0,
        "a global-key Confirm-Key must never be accepted"
    );
    assert_eq!(
        stats.confirm_key_received, 0,
        "and it is not part of the exchange at all"
    );
    assert_eq!(
        stats.confirm_key_rejections, 0,
        "counting it as a rejection would let anyone force a leave"
    );
    assert_eq!(stats.confirm_key_ignored, 1, "it is visible as ignored");
}

/// A forged Confirm-Key with no APS security at all must be inert. Before
/// the authentication gate it incremented both `confirm_key_received` and
/// `confirm_key_rejections`, which the BDB exchange reads as "the Trust
/// Center refused the key" — a hard failure that leaves the network.
#[test]
#[cfg(feature = "router")]
fn an_unauthenticated_confirm_key_cannot_move_the_exchange_counters() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: UNIQUE_TCLK,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let mut command = [0u8; 11];
    command[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    command[1] = 0x01; // a refusal — the dangerous one to forge
    command[2] = WIRE_KEY_TYPE_TC_LINK;
    command[3..11].copy_from_slice(&LOCAL_IEEE);
    let frame = unsecured_command_frame(&command, 0x51);

    let mut buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        )
        .is_none()
    );
    let stats = aps.security_handshake_stats();
    assert_eq!(stats.confirm_key_received, 0);
    assert_eq!(stats.confirm_key_rejections, 0);
    assert_eq!(stats.confirm_key_successes, 0);
    assert_eq!(stats.confirm_key_ignored, 1);
}

/// A malformed Confirm-Key is equally inert, and a well-formed one for
/// *another* device is not this device's business either.
#[test]
#[cfg(feature = "router")]
fn a_malformed_or_foreign_confirm_key_is_ignored() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: UNIQUE_TCLK,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    let tc_security = crate::security::ApsSecurity::new();

    // Truncated payload.
    let truncated = [
        crate::frames::ApsCommandId::ConfirmKey as u8,
        0x00,
        WIRE_KEY_TYPE_TC_LINK,
    ];
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &UNIQUE_TCLK,
        &TC_IEEE,
        0x31,
        0x0000_0500,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &truncated,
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

    // Well-formed, authenticated, but confirming somebody else's key.
    let mut foreign = [0u8; 11];
    foreign[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    foreign[1] = 0x00;
    foreign[2] = WIRE_KEY_TYPE_TC_LINK;
    foreign[3..11].copy_from_slice(&CHILD_IEEE);
    let mut foreign_frame = [0u8; 64];
    let foreign_len = build_tc_secured_command_frame(
        &tc_security,
        &UNIQUE_TCLK,
        &TC_IEEE,
        0x32,
        0x0000_0600,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &foreign,
        &mut foreign_frame,
    )
    .unwrap();
    let mut foreign_buf = ApsFrameBuffer::new();
    let _ = aps.process_incoming_aps_frame(
        &foreign_frame[..foreign_len],
        ShortAddress::COORDINATOR,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(TC_IEEE)),
        &mut foreign_buf,
    );

    let stats = aps.security_handshake_stats();
    assert_eq!(stats.confirm_key_received, 0);
    assert_eq!(stats.confirm_key_rejections, 0);
    assert_eq!(stats.confirm_key_successes, 0);
    assert_eq!(stats.confirm_key_ignored, 2);
}

/// The other half of the gate: an **authenticated** refusal under the
/// negotiated unique Trust Center link key is still a real rejection, and
/// still reaches the BDB exchange's hard-failure path.
#[test]
#[cfg(feature = "router")]
fn an_authenticated_unique_key_confirm_key_rejection_is_counted() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: UNIQUE_TCLK,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let tc_security = crate::security::ApsSecurity::new();
    let mut confirm_key = [0u8; 11];
    confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    confirm_key[1] = 0xAD; // an explicit refusal
    confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
    confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &UNIQUE_TCLK,
        &TC_IEEE,
        0x41,
        0x0000_0700,
        crate::security::KEY_ID_DATA_KEY,
        false,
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
    let stats = aps.security_handshake_stats();
    assert_eq!(stats.confirm_key_received, 1);
    assert_eq!(stats.confirm_key_rejections, 1);
    assert_eq!(stats.confirm_key_successes, 0);
    assert_eq!(stats.confirm_key_ignored, 0);
    assert_eq!(stats.last_confirm_key_status, 0xAD);
}

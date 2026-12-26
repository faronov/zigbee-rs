//! Confirm Key, Update Device, Request Key and Verify Key handling.

use super::*;

#[test]
// Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
// them (see the `global_aps_counter_*` tests).
#[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
fn confirm_key_success_uses_the_candidate_key_and_resets_only_a_stale_floor() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut().nib_mut().permit_joining = true;
    aps.nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: true,
                security_capable: false,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let candidate_key = [0x6B; 16];
    // The previous key's committed floor is carried into the candidate.
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: [0x6A; 16],
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x1000,
            outgoing_frame_counter_limit: 0x2400,
            incoming_frame_counter: 77,
            incoming_frame_counter_valid: true,
        })
        .unwrap();
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: candidate_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x2000,
            outgoing_frame_counter_limit: 0x2400,
            incoming_frame_counter: 77,
            incoming_frame_counter_valid: true,
        })
        .unwrap();

    block_on(aps.send_confirm_key(&CHILD_IEEE, ApsStatus::Success as u8, WIRE_KEY_TYPE_TC_LINK))
        .unwrap();

    let frame = nwk_payload(&aps.nwk().mac().tx_history()[0]);
    let (header, _) = ApsHeader::parse(&frame).unwrap();
    assert!(header.frame_control.security);
    assert!(!header.frame_control.ack_request);
    let command = aps_command(&frame, &candidate_key);
    assert_eq!(
        command.as_slice(),
        &[
            crate::frames::ApsCommandId::ConfirmKey as u8,
            ApsStatus::Success as u8,
            WIRE_KEY_TYPE_TC_LINK,
            CHILD_IEEE[0],
            CHILD_IEEE[1],
            CHILD_IEEE[2],
            CHILD_IEEE[3],
            CHILD_IEEE[4],
            CHILD_IEEE[5],
            CHILD_IEEE[6],
            CHILD_IEEE[7],
        ]
    );
    let entry = aps
        .security()
        .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.outgoing_frame_counter, 0x2001);
    assert_eq!(entry.incoming_frame_counter, 0);
    assert!(!entry.incoming_frame_counter_valid);

    // Finding F9: once a frame has been verified under the confirmed
    // key, a later Confirm-Key for the same key must not lower the floor.
    aps.security_mut().commit_frame_counter(
        &CHILD_IEEE,
        crate::security::ApsKeyType::TrustCenterLinkKey,
        90,
    );
    block_on(aps.send_confirm_key(&CHILD_IEEE, ApsStatus::Success as u8, WIRE_KEY_TYPE_TC_LINK))
        .unwrap();
    let entry = aps
        .security()
        .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.incoming_frame_counter, 90);
    assert!(entry.incoming_frame_counter_valid);
}

/// Finding F9: a Confirm-Key for a key whose replay floor was committed
/// under that same key (e.g. re-verification after a TC reboot restored
/// the key table) keeps the floor.
#[test]
#[cfg(feature = "router")]
fn confirm_key_for_an_unchanged_key_keeps_the_replay_floor() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    let key = [0x6B; 16];
    let entry = crate::security::ApsLinkKeyEntry {
        partner_address: CHILD_IEEE,
        key,
        key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
        outgoing_frame_counter: 0x2000,
        outgoing_frame_counter_limit: 0x2400,
        incoming_frame_counter: 77,
        incoming_frame_counter_valid: true,
    };
    aps.security_mut().add_key(entry.clone()).unwrap();
    // Re-installing the same key value does not make the floor stale.
    aps.security_mut().add_key(entry).unwrap();
    block_on(aps.send_confirm_key_to(
        CHILD_SHORT,
        &CHILD_IEEE,
        ApsStatus::Success as u8,
        WIRE_KEY_TYPE_TC_LINK,
    ))
    .unwrap();
    let entry = aps
        .security()
        .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.incoming_frame_counter, 77);
    assert!(entry.incoming_frame_counter_valid);
}

#[test]
#[cfg(feature = "router")]
fn confirm_key_failure_without_a_key_is_aps_unsecured() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut().nib_mut().permit_joining = true;
    aps.nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: true,
                security_capable: false,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();

    block_on(aps.send_confirm_key(
        &CHILD_IEEE,
        ApsStatus::SecurityFail as u8,
        WIRE_KEY_TYPE_TC_LINK,
    ))
    .unwrap();

    let frame = nwk_payload(&aps.nwk().mac().tx_history()[0]);
    let (header, _) = ApsHeader::parse(&frame).unwrap();
    assert!(!header.frame_control.security);
    assert_eq!(
        aps_command(&frame, &[0u8; 16]).as_slice(),
        &[
            crate::frames::ApsCommandId::ConfirmKey as u8,
            ApsStatus::SecurityFail as u8,
            WIRE_KEY_TYPE_TC_LINK,
            CHILD_IEEE[0],
            CHILD_IEEE[1],
            CHILD_IEEE[2],
            CHILD_IEEE[3],
            CHILD_IEEE[4],
            CHILD_IEEE[5],
            CHILD_IEEE[6],
            CHILD_IEEE[7],
        ]
    );
}

#[test]
#[cfg(feature = "router")]
fn initial_network_key_is_tunneled_through_a_remote_parent() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut().nib_mut().permit_joining = true;
    let parent_short = aps
        .nwk_mut()
        .handle_child_association(
            PARENT_IEEE,
            CapabilityInfo {
                device_type_ffd: true,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: false,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let child_key = [0x6C; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: child_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x3000,
            outgoing_frame_counter_limit: 0x3400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    let network_key = [0xA6; 16];

    block_on(aps.send_initial_network_key(&PARENT_IEEE, CHILD_SHORT, &CHILD_IEEE, &network_key, 9))
        .unwrap();

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let (nwk_header, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert_eq!(nwk_header.dst_addr, parent_short);
    assert!(nwk_header.frame_control.security);
    let outer_frame = nwk_payload(&history[0]);
    let (outer_header, _) = ApsHeader::parse(&outer_frame).unwrap();
    assert!(!outer_header.frame_control.security);
    assert!(!outer_header.frame_control.ack_request);
    let outer_command = aps_command(&outer_frame, &[0u8; 16]);
    assert_eq!(outer_command[0], crate::frames::ApsCommandId::Tunnel as u8);
    assert_eq!(&outer_command[1..9], &CHILD_IEEE);

    let tunneled = &outer_command[9..];
    let (inner_header, _) = ApsHeader::parse(tunneled).unwrap();
    assert!(inner_header.frame_control.security);
    assert!(!inner_header.frame_control.ack_request);
    let transport_key = crate::security::derive_key_transport_key(&child_key);
    let inner_command = aps_command(tunneled, &transport_key);
    assert_eq!(
        inner_command[0],
        crate::frames::ApsCommandId::TransportKey as u8
    );
    assert_eq!(inner_command[1], WIRE_KEY_TYPE_NETWORK);
    assert_eq!(&inner_command[2..18], &network_key);
    assert_eq!(inner_command[18], 9);
    assert_eq!(&inner_command[19..27], &CHILD_IEEE);
    assert_eq!(&inner_command[27..35], &LOCAL_IEEE);
}

#[test]
#[cfg(feature = "router")]
fn apsme_link_key_transport_requires_a_durable_counter_reservation() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.nwk_mut().nib_mut().permit_joining = true;
    aps.nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: true,
                security_capable: false,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let key = [0xB7; 16];

    assert_eq!(
        block_on(
            aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                dst_address: CHILD_IEEE,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                key,
                key_seq_number: 0,
                link_key_counter_reservation: None,
            })
        ),
        ApsStatus::InvalidParameter
    );
    assert!(aps.nwk().mac().tx_history().is_empty());
    assert!(crate::apsme::ApsFrameCounterReservation::new(0x2000, 0x2000).is_none());

    let reservation = crate::apsme::ApsFrameCounterReservation::new(0x2000, 0x2400).unwrap();
    assert_eq!(
        block_on(
            aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                dst_address: CHILD_IEEE,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                key,
                key_seq_number: 0,
                link_key_counter_reservation: Some(reservation),
            })
        ),
        ApsStatus::Success
    );
    assert_eq!(aps.nwk().mac().tx_history().len(), 1);
    let entry = aps
        .security()
        .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.key, key);
    assert_eq!(entry.outgoing_frame_counter, 0x2000);
    assert_eq!(entry.outgoing_frame_counter_limit, 0x2400);
}

#[test]
#[cfg(feature = "router")]
fn apsme_broadcast_key_rotation_uses_nwk_security_and_requested_sequence() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    let next_key = [0xB4; 16];
    assert_eq!(
        block_on(
            aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                dst_address: BROADCAST_IEEE,
                key_type: crate::security::ApsKeyType::NetworkKey,
                key: next_key,
                key_seq_number: 7,
                link_key_counter_reservation: None,
            })
        ),
        ApsStatus::Success
    );

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let (nwk_header, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert_eq!(nwk_header.dst_addr, ShortAddress::BROADCAST);
    assert!(nwk_header.frame_control.security);
    let transport = nwk_payload(&history[0]);
    let command = aps_command(&transport, &[0; 16]);
    assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
    assert_eq!(command[1], 0x01);
    assert_eq!(&command[2..18], &next_key);
    assert_eq!(command[18], 7);
    assert_eq!(&command[19..27], &BROADCAST_NETWORK_KEY_DESTINATION);

    assert_eq!(
        block_on(aps.apsme_switch_key(&crate::apsme::ApsmeSwitchKeyRequest {
            dst_address: BROADCAST_IEEE,
            key_seq_number: 7,
        })),
        ApsStatus::Success
    );
    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 2);
    let (switch_nwk_header, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[1].payload.as_slice()).unwrap();
    assert_eq!(
        switch_nwk_header.dst_addr,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE
    );
    let switch = nwk_payload(&history[1]);
    assert_eq!(
        aps_command(&switch, &[0; 16]).as_slice(),
        &[crate::frames::ApsCommandId::SwitchKey as u8, 7]
    );
}

#[test]
#[cfg(feature = "router")]
fn unicast_switch_key_neither_requests_ack_nor_retransmits() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    let key = [0x77; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    block_on(aps.send_switch_key(CHILD_SHORT, &CHILD_IEEE, 7)).unwrap();
    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let (nwk, _) = zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert_eq!(nwk.dst_addr, CHILD_SHORT);
    assert!(nwk.frame_control.security);
    let frame = nwk_payload(&history[0]);
    let (header, _) = ApsHeader::parse(&frame).unwrap();
    assert!(header.frame_control.security);
    assert!(!header.frame_control.ack_request);
    assert_eq!(
        aps_command(&frame, &key).as_slice(),
        &[crate::frames::ApsCommandId::SwitchKey as u8, 7]
    );
    assert!(aps.ack_handle(CHILD_SHORT.0, header.aps_counter).is_none());
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert!(aps.age_ack_table().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn global_and_unique_update_device_variants_follow_security_policy() {
    let expected = [
        crate::frames::ApsCommandId::UpdateDevice as u8,
        CHILD_IEEE[0],
        CHILD_IEEE[1],
        CHILD_IEEE[2],
        CHILD_IEEE[3],
        CHILD_IEEE[4],
        CHILD_IEEE[5],
        CHILD_IEEE[6],
        CHILD_IEEE[7],
        CHILD_SHORT.0 as u8,
        (CHILD_SHORT.0 >> 8) as u8,
        crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8,
    ];

    let mut global = aps_node(DeviceType::Router, LOCAL_SHORT);
    global.aib_mut().aps_trust_center_address = TC_IEEE;
    block_on(global.send_update_device(
        &CHILD_IEEE,
        CHILD_SHORT,
        crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
    ))
    .unwrap();
    let history = global.nwk().mac().tx_history();
    assert_eq!(
        history.len(),
        2,
        "global keys send both interoperable copies"
    );
    let encrypted = nwk_payload(&history[0]);
    let plain = nwk_payload(&history[1]);
    assert_eq!(
        aps_command(&encrypted, global.security.default_tc_link_key()).as_slice(),
        expected
    );
    assert_eq!(aps_command(&plain, &[0; 16]).as_slice(), expected);

    let unique_key = [0x77; 16];
    let mut unique = aps_node(DeviceType::Router, LOCAL_SHORT);
    unique.aib_mut().aps_trust_center_address = TC_IEEE;
    unique
        .security
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: unique_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    block_on(unique.send_update_device(
        &CHILD_IEEE,
        CHILD_SHORT,
        crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
    ))
    .unwrap();
    let history = unique.nwk().mac().tx_history();
    assert_eq!(history.len(), 1, "a unique key needs no NWK-only copy");
    assert_eq!(
        aps_command(&nwk_payload(&history[0]), &unique_key).as_slice(),
        expected
    );
}

#[test]
#[cfg(feature = "router")]
fn update_device_copies_neither_request_ack_nor_retransmit() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;

    block_on(aps.send_update_device(
        &CHILD_IEEE,
        CHILD_SHORT,
        crate::apsme::ApsUpdateDeviceStatus::DeviceLeft,
    ))
    .unwrap();
    let history = aps.nwk().mac().tx_history();
    assert_eq!(
        history.len(),
        2,
        "the global-key compatibility copy remains"
    );

    let secured = nwk_payload(&history[0]);
    let plain = nwk_payload(&history[1]);
    let (secured_header, _) = ApsHeader::parse(&secured).unwrap();
    let (plain_header, _) = ApsHeader::parse(&plain).unwrap();
    assert!(!secured_header.frame_control.ack_request);
    assert!(!plain_header.frame_control.ack_request);
    assert!(
        aps.ack_handle(ShortAddress::COORDINATOR.0, secured_header.aps_counter)
            .is_none()
    );
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert!(aps.age_ack_table().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn cancelled_ack_handle_cannot_clear_a_reused_counter_transaction() {
    let (mut aps, _) = secured_unicast_node(0x1000);
    let counter = send_secured_unicast(&mut aps);
    let stale = aps.ack_handle(CHILD_SHORT.0, counter).unwrap();
    aps.cancel_all_ack_tracking();
    assert_eq!(aps.ack_status(stale), None);

    aps.aps_counter = Some(stale.aps_counter());
    let counter = send_secured_unicast(&mut aps);
    let current = aps.ack_handle(CHILD_SHORT.0, counter).unwrap();
    assert_eq!(current.destination(), stale.destination());
    assert_eq!(current.aps_counter(), stale.aps_counter());
    assert_ne!(current, stale);

    assert!(aps.confirm_ack_with_security(current.destination().0, current.aps_counter(), true));
    aps.clear_ack_status(stale);
    assert_eq!(
        aps.ack_status(current),
        Some(crate::ApsAckStatus::Confirmed),
        "a stale reset-era handle must not clear the new transaction"
    );
}

#[test]
#[cfg(feature = "router")]
fn replayed_secured_ack_cannot_confirm_reused_counter_after_wrap() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let link_key = [0x6C; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: link_key,
            key_type: crate::security::ApsKeyType::ApplicationLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let aps_counter = 0xFE;
    let old_ack = secured_command_ack_frame(&link_key, &CHILD_IEEE, aps_counter, 0x0000_0100);

    aps.register_ack_pending(aps_counter, CHILD_SHORT.0, &[0x01])
        .expect("the old transaction is tracked");
    let old_handle = aps
        .ack_handle(CHILD_SHORT.0, aps_counter)
        .expect("the old transaction has a handle");
    let mut scratch = ApsFrameBuffer::new();
    aps.process_incoming_aps_frame(
        &old_ack,
        CHILD_SHORT,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert_eq!(
        aps.ack_status(old_handle),
        Some(crate::ApsAckStatus::Confirmed)
    );
    aps.clear_ack_status(old_handle);

    // Advance the one-octet APS sequence through a complete wrap, then
    // reuse the same (destination, APS counter) correlation tuple.
    aps.aps_counter = Some(aps_counter.wrapping_add(1));
    for _ in 0..u8::MAX {
        let _ = aps.next_aps_counter();
    }
    let reused_counter = aps.next_aps_counter();
    assert_eq!(reused_counter, aps_counter);
    aps.register_ack_pending(reused_counter, CHILD_SHORT.0, &[0x02])
        .expect("the newer transaction is tracked");
    let current_handle = aps
        .ack_handle(CHILD_SHORT.0, reused_counter)
        .expect("the newer transaction has a distinct handle");
    assert_ne!(current_handle, old_handle);

    // Replaying the old secured ACK must stop at the replay gate. It may
    // not correlate with, confirm, or later remove the newer transaction.
    let mut replay_scratch = ApsFrameBuffer::new();
    aps.process_incoming_aps_frame(
        &old_ack,
        CHILD_SHORT,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut replay_scratch,
    );
    assert_eq!(
        aps.ack_status(current_handle),
        Some(crate::ApsAckStatus::Pending)
    );

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    let retransmissions = aps.age_ack_table();
    assert_eq!(
        retransmissions.len(),
        1,
        "the replayed ACK must not remove the newer transaction"
    );

    let fresh_ack = secured_command_ack_frame(&link_key, &CHILD_IEEE, reused_counter, 0x0000_0101);
    let mut fresh_scratch = ApsFrameBuffer::new();
    aps.process_incoming_aps_frame(
        &fresh_ack,
        CHILD_SHORT,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut fresh_scratch,
    );
    assert_eq!(
        aps.ack_status(current_handle),
        Some(crate::ApsAckStatus::Confirmed),
        "a fresh accepted secured ACK still completes the transaction"
    );
}

/// Finding F5: a NWK-only-secured Update-Device relayed over several hops
/// carries the relay's IEEE address in the NWK auxiliary header. The
/// reported source must be the originating router named by the NWK
/// header source, never the last hop; an unidentifiable originator is
/// ignored rather than attributed to the relay.
#[test]
#[cfg(feature = "router")]
fn nwk_only_update_device_source_is_the_nwk_originator_not_the_last_hop() {
    let mut command = [0u8; 12];
    command[0] = crate::frames::ApsCommandId::UpdateDevice as u8;
    command[1..9].copy_from_slice(&CHILD_IEEE);
    command[9..11].copy_from_slice(&CHILD_SHORT.0.to_le_bytes());
    command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
    let expected = |source_address| {
        Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
            crate::apsme::ApsmeUpdateDeviceIndication {
                source_address,
                device_address: CHILD_IEEE,
                device_short_address: CHILD_SHORT,
                status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            },
        ))
    };
    let tc = || {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps
    };
    let mut scratch = ApsFrameBuffer::new();

    // Originator unknown: the relay must not be blamed or trusted.
    let mut aps = tc();
    aps.nwk_mut()
        .update_neighbor_address(ShortAddress(0x6677), UPDATE_RELAY);
    aps.process_incoming_aps_frame(
        &unsecured_command_frame(&command, 1),
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
        &mut scratch,
    );
    assert_eq!(aps.take_pending_security_indication(), None);

    // Originator resolved from the NWK source short address.
    let mut aps = tc();
    aps.nwk_mut()
        .update_neighbor_address(ShortAddress(0x4455), UPDATE_ORIGINATOR);
    aps.process_incoming_aps_frame(
        &unsecured_command_frame(&command, 1),
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
        &mut scratch,
    );
    assert_eq!(
        aps.take_pending_security_indication(),
        expected(UPDATE_ORIGINATOR)
    );

    // Originator supplied from the NWK header extended source.
    let mut aps = tc();
    aps.process_incoming_aps_frame(
        &unsecured_command_frame(&command, 1),
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)).with_originator(UPDATE_ORIGINATOR),
        &mut scratch,
    );
    assert_eq!(
        aps.take_pending_security_indication(),
        expected(UPDATE_ORIGINATOR)
    );
}

/// Deliver one command from `CHILD_IEEE` to the Trust Center, APS-secured with
/// the default link key or with NWK security only.
#[cfg(feature = "router")]
fn command_to_trust_center(
    aps: &mut ApsLayer<MockMac>,
    counter: u32,
    command: &[u8],
    aps_secured: bool,
) -> Option<crate::apsme::ApsmeSecurityIndication> {
    let mut buf = [0u8; 100];
    let frame: &[u8] = if aps_secured {
        let len = build_tc_secured_command_frame(
            aps.security(),
            aps.security().default_tc_link_key(),
            &CHILD_IEEE,
            counter as u8,
            counter,
            crate::security::KEY_ID_DATA_KEY,
            false,
            command,
            &mut buf,
        )
        .unwrap();
        &buf[..len]
    } else {
        &unsecured_command_frame(command, counter as u8)
    };
    aps.process_incoming_aps_frame(
        frame,
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)).with_originator(CHILD_IEEE),
        &mut ApsFrameBuffer::new(),
    );
    let indication = aps.take_pending_security_indication();
    aps.complete_security_indication_persistence();
    indication
}

/// Joiner Encapsulation TLV with a Fragmentation Parameters TLV.
#[cfg(feature = "router")]
const JOINER_TLVS: [u8; 9] = [72, 6, 71, 4, 0x34, 0x12, 0x01, 0x80, 0x00];

/// R23 §4.4.11.2.5: an R23 parent appends the TLVs of an R23 joiner to
/// Update-Device. The 11 octets of R22 are taken as before, and so is the
/// longer command if the rest is well-formed TLVs (Annex I.2). It says nothing
/// about who may send the command.
#[test]
#[cfg(feature = "router")]
fn update_device_may_carry_well_formed_joiner_tlvs() {
    use crate::apsme::{
        ApsUpdateDeviceStatus, ApsmeSecurityIndication, ApsmeUpdateDeviceIndication,
    };

    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    let joiner = [0x4A; 8];
    let mut legacy = std::vec![crate::frames::ApsCommandId::UpdateDevice as u8];
    legacy.extend_from_slice(&joiner);
    legacy.extend_from_slice(&[0x78, 0x56, 0x01]);
    let expected = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
        source_address: CHILD_IEEE,
        device_address: joiner,
        device_short_address: ShortAddress(0x5678),
        status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
    });
    let with = |tlvs: &[u8]| [&legacy[..], tlvs].concat();

    let mut counter = 0;
    let mut deliver = |aps: &mut ApsLayer<MockMac>, command: &[u8], aps_secured| {
        counter += 1;
        command_to_trust_center(aps, counter, command, aps_secured)
    };
    for aps_secured in [false, true] {
        for tlvs in [
            &[][..],
            &JOINER_TLVS,
            // Unknown tags, and Manufacturer Specific TLVs, which may repeat.
            &[200, 0, 1, 64, 1, 0x34, 0x12, 64, 1, 0x34, 0x12],
        ] {
            let indication = deliver(&mut aps, &with(tlvs), aps_secured);
            assert_eq!(indication.as_ref(), Some(&expected), "{tlvs:?}");
        }

        let truncated = (1..JOINER_TLVS.len()).map(|length| &JOINER_TLVS[..length]);
        let malformed = [
            // One octet too many.
            &[72, 6, 71, 4, 0x34, 0x12, 0x01, 0x80, 0x00, 0x00][..],
            // The TLV inside ends beyond the one around it.
            &[72, 5, 71, 4, 0x34, 0x12, 0x01, 0x80],
            // The same tag twice, outside and inside.
            &[200, 0, 1, 200, 0, 1],
            &[72, 5, 200, 0, 1, 200, 0, 1],
            // An encapsulation TLV in another one.
            &[72, 4, 73, 2, 200, 0, 1],
        ];
        for tlvs in truncated.chain(malformed) {
            let ignored = aps.security_handshake_stats().security_commands_ignored;
            assert!(
                deliver(&mut aps, &with(tlvs), aps_secured).is_none(),
                "{tlvs:?}"
            );
            assert_eq!(
                aps.security_handshake_stats().security_commands_ignored,
                ignored + 1
            );
        }
        let short = &legacy[..legacy.len() - 1];
        assert!(deliver(&mut aps, short, aps_secured).is_none());
    }

    // A device with its own link key has to use it, with TLVs or without.
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: [0x5A; 16],
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    for tlvs in [&[][..], &JOINER_TLVS] {
        assert!(deliver(&mut aps, &with(tlvs), false).is_none());
    }
}

/// No other command has an extension: each keeps its one length.
#[test]
#[cfg(feature = "router")]
fn other_security_commands_keep_their_fixed_length() {
    use crate::frames::ApsCommandId;

    let mut trust_center = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    trust_center.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    let mut request = std::vec![ApsCommandId::RequestKey as u8, 0x02];
    request.extend_from_slice(&[0x4A; 8]);
    let verify = build_verify_key_command(&CHILD_IEEE, WIRE_KEY_TYPE_TC_LINK, &[0xA5; 16]);
    let mut counter = 0;
    let mut deliver = |command: &[u8], aps_secured| {
        counter += 1;
        command_to_trust_center(&mut trust_center, counter, command, aps_secured).is_some()
    };
    for (command, aps_secured) in [
        (&[ApsCommandId::RequestKey as u8, 0x04][..], true),
        (&request, true),
        (&verify, false),
    ] {
        assert!(deliver(command, aps_secured));
        assert!(!deliver(&command[..command.len() - 1], aps_secured));
        assert!(!deliver(&[command, &JOINER_TLVS].concat(), aps_secured));
    }

    // Remove-Device goes from the Trust Center to a router.
    let mut router = aps_node(DeviceType::Router, ShortAddress(0x1234));
    router.aib_mut().aps_trust_center_address = CHILD_IEEE;
    let mut remove = std::vec![ApsCommandId::RemoveDevice as u8];
    remove.extend_from_slice(&LOCAL_IEEE);
    let mut counter = 0;
    let mut removed = |command: &[u8]| {
        counter += 1;
        let mut buf = [0u8; 100];
        let len = build_tc_secured_command_frame(
            router.security(),
            router.security().default_tc_link_key(),
            &CHILD_IEEE,
            counter as u8,
            counter,
            crate::security::KEY_ID_DATA_KEY,
            false,
            command,
            &mut buf,
        )
        .unwrap();
        router.process_incoming_aps_frame(
            &buf[..len],
            ShortAddress::COORDINATOR,
            ShortAddress(0x1234),
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)).with_originator(CHILD_IEEE),
            &mut ApsFrameBuffer::new(),
        );
        core::mem::take(&mut router.pending_local_remove_device)
    };
    assert!(!removed(&remove[..remove.len() - 1]));
    assert!(!removed(&[&remove[..], &JOINER_TLVS].concat()));
    assert!(removed(&remove));
}

#[test]
#[cfg(feature = "router")]
fn update_device_indication_rejects_reserved_status_and_own_identity() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut()
        .update_neighbor_address(ShortAddress(0x4455), UPDATE_ORIGINATOR);
    let mut command = [0u8; 12];
    command[0] = crate::frames::ApsCommandId::UpdateDevice as u8;
    command[1..9].copy_from_slice(&CHILD_IEEE);
    command[9..11].copy_from_slice(&CHILD_SHORT.0.to_le_bytes());
    command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
    let mut scratch = ApsFrameBuffer::new();

    let frame = unsecured_command_frame(&command, 1);
    aps.process_incoming_aps_frame(
        &frame,
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
        &mut scratch,
    );
    assert_eq!(
        aps.take_pending_security_indication(),
        Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
            crate::apsme::ApsmeUpdateDeviceIndication {
                source_address: UPDATE_ORIGINATOR,
                device_address: CHILD_IEEE,
                device_short_address: CHILD_SHORT,
                status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }
        ))
    );
    aps.complete_security_indication_persistence();

    command[11] = 0x05;
    let frame = unsecured_command_frame(&command, 2);
    aps.process_incoming_aps_frame(
        &frame,
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
        &mut scratch,
    );
    assert!(aps.take_pending_security_indication().is_none());

    command[1..9].copy_from_slice(&LOCAL_IEEE);
    command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
    let frame = unsecured_command_frame(&command, 3);
    aps.process_incoming_aps_frame(
        &frame,
        ShortAddress(0x4455),
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
        &mut scratch,
    );
    assert!(aps.take_pending_security_indication().is_none());
    assert_eq!(aps.security_handshake_stats().security_commands_ignored, 2);
}

#[test]
#[cfg(feature = "router")]
fn request_key_requires_aps_data_key_security_and_valid_type() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
    let mut scratch = ApsFrameBuffer::new();

    let frame = unsecured_command_frame(&command, 1);
    aps.process_incoming_aps_frame(
        &frame,
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert!(aps.take_pending_security_indication().is_none());

    let mut secured = [0u8; 80];
    let secured_len = build_tc_secured_command_frame(
        aps.security(),
        aps.security().default_tc_link_key(),
        &CHILD_IEEE,
        2,
        1,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    aps.process_incoming_aps_frame(
        &secured[..secured_len],
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert_eq!(
        aps.take_pending_security_indication(),
        Some(crate::apsme::ApsmeSecurityIndication::RequestKey(
            crate::apsme::ApsmeRequestKeyIndication {
                source_address: CHILD_IEEE,
                key_type: crate::apsme::ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }
        ))
    );

    let invalid = [crate::frames::ApsCommandId::RequestKey as u8, 0x01];
    let invalid_len = build_tc_secured_command_frame(
        aps.security(),
        aps.security().default_tc_link_key(),
        &CHILD_IEEE,
        3,
        2,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &invalid,
        &mut secured,
    )
    .unwrap();
    aps.process_incoming_aps_frame(
        &secured[..invalid_len],
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert!(aps.take_pending_security_indication().is_none());
}

#[test]
#[cfg(feature = "router")]
fn verify_key_must_be_aps_unsecured_and_bind_its_declared_source() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    let hash = [0xA5; 16];
    let command = build_verify_key_command(&CHILD_IEEE, WIRE_KEY_TYPE_TC_LINK, &hash);
    let mut scratch = ApsFrameBuffer::new();

    let frame = unsecured_command_frame(&command, 1);
    aps.process_incoming_aps_frame(
        &frame,
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert_eq!(
        aps.take_pending_security_indication(),
        Some(crate::apsme::ApsmeSecurityIndication::VerifyKey(
            crate::apsme::ApsmeVerifyKeyIndication {
                source_address: CHILD_IEEE,
                key_type: WIRE_KEY_TYPE_TC_LINK,
                hash,
            }
        ))
    );

    let mut secured = [0u8; 80];
    let secured_len = build_tc_secured_command_frame(
        aps.security(),
        aps.security().default_tc_link_key(),
        &CHILD_IEEE,
        2,
        1,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &command,
        &mut secured,
    )
    .unwrap();
    aps.process_incoming_aps_frame(
        &secured[..secured_len],
        CHILD_SHORT,
        ShortAddress::COORDINATOR,
        200,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut scratch,
    );
    assert!(aps.take_pending_security_indication().is_none());
}

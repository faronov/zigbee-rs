//! Incoming replay windows, group and alias delivery, retransmission
//! counters, fragment reassembly and received-security reporting.

use super::*;

/// End-to-end cover for the extracted `aps_decrypt_incoming` /
/// `decrypt_into` phase: a real CCM*-secured APS command must decrypt and
/// be acted on exactly once, and its frame counter must be committed only
/// after the MIC verifies so an identical replay is refused before any
/// second decryption. This pins the R22 "replay-check before decrypt,
/// commit once after MIC" ordering that the phase extraction must preserve.
#[test]
#[cfg(feature = "router")]
fn secured_aps_command_decrypts_once_then_rejects_the_replay() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let link_key = [0x7A; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: link_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    // The Trust Center encrypts a Confirm-Key command (status SUCCESS,
    // TC-link key type, addressed to us) with the shared link key.
    let tc_security = crate::security::ApsSecurity::new();
    let mut confirm_key = [0u8; 11];
    confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
    confirm_key[1] = 0x00;
    confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
    confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &tc_security,
        &link_key,
        &TC_IEEE,
        0x11,
        0x0000_0100,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &confirm_key,
        &mut frame,
    )
    .unwrap();
    let nwk_security = IncomingNwkSecurity::new(true, Some(TC_IEEE));

    // First delivery decrypts, dispatches Confirm-Key and commits 0x100.
    let mut buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            nwk_security,
            &mut buf,
        )
        .is_none()
    );
    assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
    assert_eq!(aps.security_handshake_stats().confirm_key_successes, 1);
    // Finding F14: the decrypted command plaintext is wiped after use.
    assert_eq!(buf.len, 0);
    assert!(buf.data.iter().all(|byte| *byte == 0));
    let entry = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert!(entry.incoming_frame_counter_valid);
    assert_eq!(entry.incoming_frame_counter, 0x0000_0100);

    // The identical frame replays counter 0x100: the pre-decrypt replay
    // check drops it, so Confirm-Key is not processed a second time and the
    // committed counter is untouched.
    let mut replay_buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            nwk_security,
            &mut replay_buf,
        )
        .is_none()
    );
    assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
    let after = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(after.incoming_frame_counter, 0x0000_0100);

    // A forged frame at a higher counter but with a corrupted MIC must fail
    // the MIC and must NOT advance the committed counter.
    let mut forged = [0u8; 64];
    let forged_len = build_tc_secured_command_frame(
        &tc_security,
        &link_key,
        &TC_IEEE,
        0x12,
        0x0000_0200,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &confirm_key,
        &mut forged,
    )
    .unwrap();
    forged[forged_len - 1] ^= 0xFF;
    let mut forged_buf = ApsFrameBuffer::new();
    assert!(
        aps.process_incoming_aps_frame(
            &forged[..forged_len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            nwk_security,
            &mut forged_buf,
        )
        .is_none()
    );
    assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
    let unchanged = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(unchanged.incoming_frame_counter, 0x0000_0100);
}

#[test]
fn authenticated_remove_device_targeting_self_is_role_independent() {
    let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let link_key = [0x6A; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key: link_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let mut command = [0u8; 9];
    command[0] = crate::frames::ApsCommandId::RemoveDevice as u8;
    command[1..].copy_from_slice(&LOCAL_IEEE);
    let mut frame = [0u8; 64];
    let len = build_tc_secured_command_frame(
        &crate::security::ApsSecurity::new(),
        &link_key,
        &TC_IEEE,
        0x21,
        0x100,
        crate::security::KEY_ID_DATA_KEY,
        true,
        &command,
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
    assert!(aps.take_local_remove_device());
    assert!(
        !aps.take_local_remove_device(),
        "the request is consumed once"
    );
}

/// R22 §4.4.1: the incoming (replay) frame counter belongs to the
/// *key-pair entry*, not to the peer. A partner that holds only an
/// application link key used to be checked against a Trust Center entry
/// that does not exist, so every counter was accepted and every commit was
/// a no-op — the frames had no replay protection at all.
#[test]
#[cfg(feature = "router")]
fn an_application_link_key_has_its_own_replay_window() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let app_key = [0xB2; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: app_key,
            key_type: crate::security::ApsKeyType::ApplicationLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    let payload = [0x18, 0x07, 0x0B];
    assert!(
        deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x0000_0100, &payload),
        ),
        "a frame secured with the installed application link key is accepted"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
        (0x0000_0100, true),
        "the counter is committed to the application key-pair entry"
    );

    // A replayed security counter under a *fresh* APS counter bypasses
    // duplicate rejection, so only the key-pair replay window can stop it.
    assert!(
        !deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x02, 0x0000_0100, &payload),
        ),
        "a replayed APS frame counter is rejected"
    );
    assert!(
        !deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x03, 0x0000_0050, &payload),
        ),
        "an older APS frame counter is rejected"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
        (0x0000_0100, true),
        "a rejected replay never advances the window"
    );

    assert!(
        deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x04, 0x0000_0101, &payload),
        ),
        "forward progress is still accepted"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
        (0x0000_0101, true),
    );
}

/// Two key-pair entries for the same partner are two security contexts
/// with two independent counter spaces. Advancing one must neither admit
/// a replay under the other nor suppress its legitimate lower counters.
#[test]
#[cfg(feature = "router")]
fn distinct_key_pair_entries_keep_independent_replay_windows() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let tc_key = [0xA1; 16];
    let app_key = [0xB2; 16];
    for (key, key_type) in [
        (tc_key, crate::security::ApsKeyType::TrustCenterLinkKey),
        (app_key, crate::security::ApsKeyType::ApplicationLinkKey),
    ] {
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key,
                key_type,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
    }

    let payload = [0x18, 0x07, 0x0B];
    assert!(
        deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x0000_0200, &payload),
        ),
        "the application link key decrypts even though the TC entry is tried first"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
        (0x0000_0200, true),
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
        (0, false),
        "the Trust Center window is untouched by application-key traffic"
    );

    // Far below the application key's window, yet perfectly valid for the
    // Trust Center key-pair entry's own window.
    assert!(
        deliver_secured_data(
            &mut aps,
            &secured_data_frame(&tc_key, &CHILD_IEEE, 0x02, 0x0000_0010, &payload),
        ),
        "the Trust Center key has an independent counter space"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
        (0x0000_0010, true),
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
        (0x0000_0200, true),
        "and committing it leaves the application window alone"
    );

    assert!(
        !deliver_secured_data(
            &mut aps,
            &secured_data_frame(&tc_key, &CHILD_IEEE, 0x03, 0x0000_0010, &payload),
        ),
        "the Trust Center window still rejects its own replay"
    );
    assert_eq!(
        incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
        (0x0000_0010, true),
    );
}

/// Finding F8: an APS-secured unicast to a device without a key-pair
/// entry must fail instead of silently using the well-known
/// preconfigured global key ("ZigBeeAlliance09"), which offers no
/// confidentiality.
#[test]
#[cfg(feature = "router")]
fn secured_unicast_without_link_key_fails_instead_of_using_the_global_key() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib.aps_trust_center_address = [0x11; 8];
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    let request = secured_request(
        ApsAddressMode::Short,
        ApsAddress::Short(CHILD_SHORT),
        &SECURED_PAYLOAD,
    );
    let result = block_on(aps.apsde_data_request(&request));
    assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
    assert!(aps.nwk().mac().tx_history().is_empty());

    // Unknown IEEE address: no key can be selected either.
    let request = secured_request(
        ApsAddressMode::Short,
        ApsAddress::Short(ShortAddress(0x4321)),
        &SECURED_PAYLOAD,
    );
    let result = block_on(aps.apsde_data_request(&request));
    assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
    assert!(aps.nwk().mac().tx_history().is_empty());
}

/// R22 §2.2.4.1.1: a group-addressed APS frame is carried as a NWK
/// broadcast to the rx-on-when-idle devices (0xFFFD), never to 0xFFFF.
#[test]
#[cfg(feature = "router")]
fn group_frames_are_nwk_broadcast_to_rx_on_when_idle_devices() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let request = ApsdeDataRequest {
        dst_addr_mode: ApsAddressMode::Group,
        dst_address: ApsAddress::Group(0x0B84),
        dst_endpoint: 0xFF,
        profile_id: 0x0104,
        cluster_id: 0x0006,
        src_endpoint: 0x01,
        payload: &[0x01, 0x00, 0x02],
        tx_options: ApsTxOptions {
            use_nwk_key: true,
            ..ApsTxOptions::default()
        },
        radius: 0,
        alias_src_addr: None,
        alias_seq: None,
    };
    block_on(aps.apsde_data_request(&request)).unwrap();
    let sent = &aps.nwk().mac().tx_history()[0];
    let frame = sent.payload.as_slice();
    assert_eq!(
        u16::from_le_bytes([frame[2], frame[3]]),
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE.0,
        "NWK destination"
    );
    assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), LOCAL_SHORT.0);
}

/// Finding F8: APS security is end-to-end with a pairwise key and is
/// never applied to group or broadcast frames (R22 §4.4.1).
#[test]
#[cfg(feature = "router")]
fn secured_group_and_broadcast_requests_are_rejected() {
    let (mut aps, _) = secured_unicast_node(0x1000);
    for (mode, address) in [
        (ApsAddressMode::Group, ApsAddress::Group(0x0001)),
        (
            ApsAddressMode::Short,
            ApsAddress::Short(ShortAddress(0xFFFD)),
        ),
    ] {
        let request = secured_request(mode, address, &SECURED_PAYLOAD);
        let result = block_on(aps.apsde_data_request(&request));
        assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
    }
    assert!(aps.nwk().mac().tx_history().is_empty());
}

#[test]
#[cfg(feature = "router")]
fn provisional_parent_blocks_application_traffic_but_allows_zdo_proof() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.nwk_mut().nib_mut().parent_link_provisional = true;

    let application = ApsdeDataRequest {
        dst_addr_mode: ApsAddressMode::Short,
        dst_address: ApsAddress::Short(ShortAddress::COORDINATOR),
        dst_endpoint: 1,
        profile_id: 0x0104,
        cluster_id: 0x0006,
        src_endpoint: 1,
        payload: &[0x01],
        tx_options: ApsTxOptions::default(),
        radius: 0,
        alias_src_addr: None,
        alias_seq: None,
    };
    assert!(matches!(
        block_on(aps.apsde_data_request(&application)),
        Err(ApsStatus::SecurityFail)
    ));
    assert!(aps.nwk().mac().tx_history().is_empty());

    let zdo = ApsdeDataRequest {
        dst_addr_mode: ApsAddressMode::Short,
        dst_address: ApsAddress::Short(ShortAddress::COORDINATOR),
        dst_endpoint: 0,
        profile_id: 0x0000,
        cluster_id: 0x0002,
        src_endpoint: 0,
        payload: &[0x42],
        tx_options: ApsTxOptions {
            use_nwk_key: true,
            ..ApsTxOptions::default()
        },
        radius: 0,
        alias_src_addr: None,
        alias_seq: None,
    };
    block_on(aps.apsde_data_request(&zdo)).unwrap();
    assert_eq!(aps.nwk().mac().tx_history().len(), 1);
}

/// GP 1.1 A.3.6.3.3: a GP Notification tunnelled with an alias carries
/// the alias as NWK source address and sequence number, while this
/// device's NIB address and sequence counter are left untouched and the
/// alias is consumed by that one frame.
#[test]
#[cfg(all(feature = "router", feature = "green-power"))]
fn gp_alias_replaces_nwk_source_and_sequence_for_one_frame() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.nwk_mut().nib_mut().sequence_number = 0x10;
    let request = gp_alias_request(
        ApsAddressMode::Group,
        ApsAddress::Group(0x0B84),
        ApsTxOptions {
            use_nwk_key: true,
            ..ApsTxOptions::default()
        },
    );
    let own_counter = aps.next_aps_counter().wrapping_add(1);
    let confirm = block_on(aps.apsde_data_request(&request)).unwrap();
    let frame = aps.nwk().mac().tx_history()[0].payload.as_slice();
    assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), 0x5AA5);
    assert_eq!(frame[7], 0x37);
    assert_eq!(aps.nwk().nib().network_address, LOCAL_SHORT);
    assert_eq!(aps.nwk().nib().sequence_number, 0x10);
    // GP 1.1.2 A.3.6.3.3.2: the APS counter equals the alias sequence
    // number and this device's own APS counter is not consumed.
    assert_eq!(confirm.aps_counter, 0x37);
    assert_eq!(aps.aps_counter, Some(own_counter));

    // The next ordinary frame uses this device's own identity again.
    let mut plain = gp_alias_request(
        ApsAddressMode::Group,
        ApsAddress::Group(0x0B84),
        ApsTxOptions {
            use_nwk_key: true,
            ..ApsTxOptions::default()
        },
    );
    plain.alias_src_addr = None;
    plain.alias_seq = None;
    let plain_confirm = block_on(aps.apsde_data_request(&plain)).unwrap();
    assert_eq!(plain_confirm.aps_counter, own_counter);
    let frame = aps.nwk().mac().tx_history()[1].payload.as_slice();
    assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), LOCAL_SHORT.0);
    assert_eq!(frame[7], 0x10);
    assert_eq!(aps.nwk().nib().sequence_number, 0x11);
}

/// An alias may not be combined with APS ACK, APS security or a missing
/// alias sequence: those would bind the frame to an identity the alias
/// does not own.
#[test]
#[cfg(all(feature = "router", feature = "green-power"))]
fn gp_alias_rejects_ack_security_and_partial_alias() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let unicast = (
        ApsAddressMode::Short,
        ApsAddress::Short(ShortAddress(0x0000)),
    );
    for options in [
        ApsTxOptions {
            ack_request: true,
            ..ApsTxOptions::default()
        },
        ApsTxOptions {
            security_enabled: true,
            ..ApsTxOptions::default()
        },
    ] {
        let request = gp_alias_request(unicast.0, unicast.1, options);
        assert_eq!(
            block_on(aps.apsde_data_request(&request)).unwrap_err(),
            ApsStatus::IllegalRequest
        );
    }
    let mut partial = gp_alias_request(unicast.0, unicast.1, ApsTxOptions::default());
    partial.alias_seq = None;
    assert_eq!(
        block_on(aps.apsde_data_request(&partial)).unwrap_err(),
        ApsStatus::IllegalRequest
    );
    assert!(aps.nwk().mac().tx_history().is_empty());
}

/// R22 §4.4.1.1 forbids reusing an APS frame counter with the same key,
/// and this stack's own receive path (and any conformant peer) drops a
/// repeated one as a replay. A secured unicast that lost its first copy
/// therefore could never be acknowledged while the retry replayed the
/// stored ciphertext. Every retry must instead be encrypted again under
/// the next counter of the same key-pair entry, with the APS header — and
/// with it the APS counter the acknowledgement is keyed on — unchanged.
#[test]
#[cfg(feature = "router")]
fn every_secured_retransmission_uses_a_fresh_frame_counter() {
    let (mut aps, link_key) = secured_unicast_node(0x1000);
    let aps_counter = send_secured_unicast(&mut aps);

    let original = nwk_payload(&aps.nwk().mac().tx_history()[0]);
    let (original_header, original_security, original_payload) =
        secured_data_parts(&original, &link_key);
    assert_eq!(original_payload.as_slice(), &SECURED_PAYLOAD);
    let mut previous_frame = original.clone();

    for retry in 1..=3u32 {
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let retransmissions = aps.age_ack_table();
        assert_eq!(retransmissions.len(), 1, "retry {retry} is due");
        assert_eq!(retransmissions[0].dst_addr, CHILD_SHORT);

        let frame = retransmissions[0].frame.clone();
        let (header, security_header, payload) = secured_data_parts(&frame, &link_key);
        assert_eq!(
            header, original_header,
            "retry {retry} repeats the original APS header, including its APS counter"
        );
        assert_eq!(
            security_header.frame_counter,
            original_security.frame_counter + retry,
            "retry {retry} draws a fresh APS frame counter"
        );
        assert_eq!(
            security_header.source_address, original_security.source_address,
            "the CCM* nonce source is unchanged"
        );
        assert_eq!(
            payload.as_slice(),
            &SECURED_PAYLOAD,
            "retry {retry} re-encrypts the same plaintext with a valid MIC"
        );
        assert_ne!(
            frame.as_slice(),
            previous_frame.as_slice(),
            "retry {retry} must not put the same nonce and ciphertext on the air again"
        );
        previous_frame = frame;
    }

    assert!(
        !aps.confirm_ack(CHILD_SHORT.0, aps_counter),
        "an unsecured ACK cannot complete an APS-secured transmission"
    );
    assert!(
        aps.confirm_ack_with_security(CHILD_SHORT.0, aps_counter, true),
        "the retries stay part of the same APS transaction"
    );
}

/// A retry can only be re-secured while the key-pair entry still exists
/// and its durably reserved counter range still has room. Neither may
/// degrade into replaying the previous ciphertext: the retry is dropped
/// and the transaction released instead.
#[test]
// Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
// them (see the `global_aps_counter_*` tests).
#[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
fn a_retransmission_is_dropped_when_no_fresh_counter_can_be_reserved() {
    // Reservation of exactly one counter: the original send consumes it.
    let (mut aps, _link_key) = secured_unicast_node(1);
    let aps_counter = send_secured_unicast(&mut aps);

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert!(
        aps.age_ack_table().is_empty(),
        "an exhausted counter reservation must not replay the secured frame"
    );
    assert!(
        aps.take_ack_status(aps_counter).is_none(),
        "the transaction is released instead of retrying with stale security"
    );

    // Same for a key-pair entry that disappeared (Remove-Device, re-key).
    let (mut aps, _link_key) = secured_unicast_node(0x1000);
    let aps_counter = send_secured_unicast(&mut aps);
    assert!(
        aps.security_mut()
            .remove_key(&CHILD_IEEE, crate::security::ApsKeyType::ApplicationLinkKey)
    );
    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert!(
        aps.age_ack_table().is_empty(),
        "a removed key-pair entry must not fall back to another key"
    );
    assert!(aps.take_ack_status(aps_counter).is_none());
}

#[test]
#[cfg(feature = "router")]
fn application_key_load_uses_derived_key_without_ack_or_retransmission() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    let tclk = [0xD4; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: tclk,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    let application_key = [0xE5; 16];
    let partner = [0xA7; 8];

    block_on(aps.send_application_link_key_to(
        CHILD_SHORT,
        &CHILD_IEEE,
        &partner,
        &application_key,
        true,
    ))
    .unwrap();

    let derived = crate::security::derive_key_load_key(&tclk);
    let original = nwk_payload(&aps.nwk().mac().tx_history()[0]);
    let (original_header, _, original_payload) = secured_command_parts(&original, &derived);
    let (original_header, _) = ApsHeader::parse(&original_header).unwrap();
    assert!(!original_header.frame_control.ack_request);
    assert_eq!(
        original_payload[0],
        crate::frames::ApsCommandId::TransportKey as u8
    );

    advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
    assert!(aps.age_ack_table().is_empty());
    assert!(
        aps.ack_handle(CHILD_SHORT.0, original_header.aps_counter)
            .is_none()
    );
}

/// R22 §2.2.8.4.5.2: every block of a fragmented transaction carries the
/// same APS counter, so blocks after the first must not be discarded as
/// duplicates, and blocks are placed by number, not by arrival order.
#[test]
#[cfg(feature = "router")]
fn fragments_sharing_one_counter_reassemble_in_block_order() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    // The ACK is unicast back to the sender; a router only transmits to a
    // known next hop (R22 §3.6.3.3), so the sender must be a neighbour.
    aps.nwk_mut().update_neighbor_address(PEER_SHORT, [0x33; 8]);
    aps.aib_mut().aps_max_window_size = 8;
    let counter = 0x42;
    assert!(
        deliver(
            &mut aps,
            &data_frame(counter, Some((FRAG_SUBSEQUENT, 2)), true, b"CC")
        )
        .is_none()
    );
    assert!(
        aps.pending_aps_ack.is_none(),
        "block 2 of an unknown-size window is not ACKed yet"
    );
    assert!(
        deliver(
            &mut aps,
            &data_frame(counter, Some((FRAG_SUBSEQUENT, 1)), true, b"BBB")
        )
        .is_none()
    );
    let asdu = deliver(
        &mut aps,
        &data_frame(counter, Some((FRAG_FIRST, 3)), true, b"A"),
    )
    .expect("the final block delivers the ASDU");
    assert_eq!(asdu.as_slice(), b"ABBBCC");

    let ack = aps
        .pending_aps_ack
        .clone()
        .expect("the transaction is acknowledged");
    assert_eq!(ack.aps_counter, counter);
    assert_eq!(
        ack.fragment,
        Some(crate::fragment::FragmentAck {
            fragmentation: FRAG_FIRST,
            window_start: 0,
            bitfield: 0xFF,
        })
    );

    // On air: ACK frame with extended header, block number and bitfield.
    block_on(aps.send_pending_aps_ack()).unwrap();
    let history = aps.nwk().mac().tx_history();
    let frame = nwk_payload(history.last().unwrap());
    assert_eq!(
        frame.as_slice(),
        &[
            0x82, 0x02, 0x06, 0x00, 0x04, 0x01, 0x01, 0x42, 0x01, 0x00, 0xFF
        ],
        "ACK: FC(ack|ext) dst-ep cluster profile src-ep counter | ext-FC block bitfield"
    );
}

/// A block retransmitted after the transaction completed (its final ACK
/// was lost) is acknowledged again — never delivered twice.
#[test]
#[cfg(feature = "router")]
fn a_block_repeated_after_completion_is_reacknowledged_not_redelivered() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(deliver(&mut aps, &data_frame(9, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
    let last = data_frame(9, Some((FRAG_SUBSEQUENT, 1)), true, b"B");
    assert_eq!(deliver(&mut aps, &last).unwrap().as_slice(), b"AB");
    aps.complete_data_persistence();
    aps.pending_aps_ack = None;

    assert!(deliver(&mut aps, &last).is_none());
    let ack = aps
        .pending_aps_ack
        .clone()
        .expect("the repeat is re-acknowledged");
    assert_eq!(ack.fragment.map(|f| f.bitfield), Some(0xFF));
    assert!(deliver(&mut aps, &data_frame(9, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
}

/// A fragment that is not an acknowledged unicast is dropped.
#[test]
#[cfg(feature = "router")]
fn unacknowledged_fragments_are_dropped() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(deliver(&mut aps, &data_frame(3, Some((FRAG_FIRST, 2)), false, b"A")).is_none());
    assert!(
        deliver(
            &mut aps,
            &data_frame(3, Some((FRAG_SUBSEQUENT, 1)), false, b"B")
        )
        .is_none()
    );
    assert_eq!(aps.fragment_rx().active_sessions(), 0);
}

/// A frame whose durable commit was aborted must be accepted when the
/// sender retries it — not ACKed and dropped as a duplicate.
#[test]
#[cfg(feature = "router")]
fn an_aborted_data_frame_is_accepted_on_retry() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let frame = data_frame(0x55, None, true, b"payload");
    assert!(deliver(&mut aps, &frame).is_some());
    aps.abort_data_persistence();
    assert!(
        deliver(&mut aps, &frame).is_some(),
        "the retry is delivered"
    );
    aps.complete_data_persistence();
    assert!(deliver(&mut aps, &frame).is_none(), "now it is a duplicate");
}

/// The same for the block that completed a fragmented transaction.
#[test]
#[cfg(feature = "router")]
fn an_aborted_final_fragment_is_accepted_on_retry() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    assert!(deliver(&mut aps, &data_frame(7, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
    aps.complete_data_persistence();
    let last = data_frame(7, Some((FRAG_SUBSEQUENT, 1)), true, b"B");
    assert!(deliver(&mut aps, &last).is_some());
    aps.abort_data_persistence();
    assert_eq!(deliver(&mut aps, &last).unwrap().as_slice(), b"AB");
    aps.complete_data_persistence();
    assert!(deliver(&mut aps, &last).is_none());
}

/// `apsDuplicateRejectionTimeout` is in milliseconds of real time: no
/// number of maintenance calls expires an entry early, and the entry
/// expires that long after the last copy even without any maintenance call.
#[test]
#[cfg(feature = "router")]
fn duplicate_rejection_expires_by_elapsed_time_not_call_count() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let timeout_ms = u32::from(aps.aib().aps_duplicate_rejection_timeout);
    assert!(aps.admit_frame(0x1234, 1, 6).is_some());
    for _ in 0..10_000 {
        aps.age_dup_table();
    }
    assert!(aps.admit_frame(0x1234, 1, 6).is_none());
    advance_aps_clock(&mut aps, timeout_ms * 1000 - 1);
    assert!(aps.admit_frame(0x1234, 1, 6).is_none());
    // That copy may be followed by another one.
    advance_aps_clock(&mut aps, 1);
    assert!(aps.admit_frame(0x1234, 1, 6).is_none());
    advance_aps_clock(&mut aps, timeout_ms * 1000);
    assert!(
        aps.admit_frame(0x1234, 1, 6).is_some(),
        "expired without age_dup_table"
    );
}

/// R22 §2.2.4.1.2: a group-addressed frame is discarded unless a local
/// endpoint is a member; members are reported for fan-out.
#[test]
#[cfg(feature = "router")]
fn group_frames_require_local_membership() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Group as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: None,
        group_address: Some(0x4321),
        cluster_id: Some(0x0006),
        profile_id: Some(0x0104),
        src_endpoint: Some(0x01),
        aps_counter: 1,
        extended_header: None,
    };
    let mut frame = [0u8; 16];
    let len = header.serialize(&mut frame);
    frame[len] = 0x01;
    assert!(deliver(&mut aps, &frame[..=len]).is_none(), "not a member");
    assert!(aps.group_member_endpoints(0x4321).is_empty());

    aps.group_table_mut().add_group(0x4321, 3);
    aps.group_table_mut().add_group(0x4321, 5);
    frame[len - 1] = 2; // fresh APS counter
    let mut buf = ApsFrameBuffer::new();
    let indication = aps
        .process_incoming_aps_frame(
            &frame[..=len],
            PEER_SHORT,
            ShortAddress(0xFFFF),
            200,
            IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
            &mut buf,
        )
        .expect("member group frame is delivered");
    assert_eq!(indication.dst_address, ApsAddress::Group(0x4321));
    assert_eq!(indication.dst_endpoint, 0xFF);
    assert_eq!(aps.group_member_endpoints(0x4321), &[3, 5]);
}

// ── Network co-processor receive metadata (`host-passthrough`) ─────

/// The host learns whether a data frame was APS-secured, and with which
/// kind of link key, separately from NWK security.
#[test]
#[cfg(all(feature = "router", feature = "host-passthrough"))]
fn last_rx_security_reports_aps_security_and_the_key_source() {
    use crate::{ApsRxKeySource, ApsRxSecurity};
    let (mut aps, app_key) = secured_unicast_node(0x1000);
    assert_eq!(aps.last_rx_security(), ApsRxSecurity::default());

    let payload = [0x18, 0x07, 0x0B];
    assert!(deliver_secured_data(
        &mut aps,
        &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x100, &payload),
    ));
    assert_eq!(
        aps.last_rx_security(),
        ApsRxSecurity {
            aps_secured: true,
            key_source: ApsRxKeySource::Application,
        }
    );

    let tc_key = [0xD4; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: tc_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x1000,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    assert!(deliver_secured_data(
        &mut aps,
        &secured_data_frame(&tc_key, &CHILD_IEEE, 0x02, 0x200, &payload),
    ));
    assert_eq!(
        aps.last_rx_security().key_source,
        ApsRxKeySource::UniqueTrustCenter
    );

    // NWK-only security: not APS-secured, no key source.
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: Some(0x01),
        group_address: None,
        cluster_id: Some(0x0006),
        profile_id: Some(0x0104),
        src_endpoint: Some(0x01),
        aps_counter: 0x03,
        extended_header: None,
    };
    let mut frame = [0u8; 32];
    let len = header.serialize(&mut frame);
    frame[len] = 0x42;
    assert!(deliver_secured_data(&mut aps, &frame[..len + 1]));
    assert_eq!(aps.last_rx_security(), ApsRxSecurity::default());

    assert_eq!(
        ApsRxKeySource::from_origin(
            Some(crate::security::ApsKeyOrigin::PreconfiguredGlobal),
            false
        ),
        ApsRxKeySource::GlobalTrustCenter
    );
    assert_eq!(
        ApsRxKeySource::from_origin(
            Some(crate::security::ApsKeyOrigin::KeyPair {
                partner: CHILD_IEEE,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            }),
            true
        ),
        ApsRxKeySource::GlobalTrustCenter,
        "a key-pair partner verified with the default key is global"
    );
}

/// The handle of an acknowledged unicast resolves to `Confirmed` when the
/// APS ACK arrives, and to `None` once its retries are exhausted.
#[test]
#[cfg(all(feature = "router", feature = "host-passthrough"))]
fn last_ack_handle_tracks_the_ack_outcome_of_the_last_request() {
    let (mut aps, _) = secured_unicast_node(0x1000);
    assert_eq!(aps.last_ack_handle(), None);

    let acked = send_secured_unicast(&mut aps);
    let handle = aps.last_ack_handle().expect("tracked");
    assert_eq!(
        (handle.destination(), handle.aps_counter()),
        (CHILD_SHORT, acked)
    );
    assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Pending));
    assert!(aps.confirm_ack_with_security(CHILD_SHORT.0, acked, true));
    assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Confirmed));
    aps.clear_ack_status(handle);
    assert_eq!(aps.ack_status(handle), None);

    let lost = send_secured_unicast(&mut aps);
    let handle = aps.last_ack_handle().expect("tracked");
    assert_eq!(handle.aps_counter(), lost);
    // apscMaxFrameRetries (3) retries, then one more window.
    for _ in 0..4 {
        assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Pending));
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let _ = aps.age_ack_table();
    }
    assert_eq!(aps.ack_status(handle), None, "retries exhausted");
    assert_eq!(aps.last_ack_handle(), None);
}

/// A sender that restarted uses its APS counters again. Another message with
/// the counter of a completed one is no repeat of it: another first block or
/// block count starts a new reassembly, also in the middle of one.
#[test]
#[cfg(feature = "router")]
fn another_fragmented_message_with_the_same_counter_is_delivered() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let mut send = |fragment, payload: &[u8]| {
        aps.pending_aps_ack = None;
        let delivered = deliver(&mut aps, &data_frame(7, Some(fragment), true, payload));
        aps.complete_data_persistence();
        (delivered, aps.pending_aps_ack.is_some())
    };
    assert_eq!(send((FRAG_FIRST, 2), b"A"), (None, true));
    assert_eq!(send((FRAG_SUBSEQUENT, 1), b"B").0.unwrap(), b"AB");
    for (fragment, payload) in [((FRAG_FIRST, 2), b"A"), ((FRAG_SUBSEQUENT, 1), b"B")] {
        assert_eq!(send(fragment, payload), (None, true), "a repeat");
    }
    assert_eq!(send((FRAG_FIRST, 2), b"C"), (None, true));
    assert_eq!(send((FRAG_SUBSEQUENT, 1), b"B").0.unwrap(), b"CB");
    assert_eq!(send((FRAG_FIRST, 3), b"C"), (None, true));
    assert_eq!(send((FRAG_SUBSEQUENT, 1), b"D"), (None, true));
    // The sender restarts before the last block.
    assert_eq!(send((FRAG_FIRST, 3), b"E"), (None, true));
    assert_eq!(send((FRAG_SUBSEQUENT, 2), b"G"), (None, false));
    assert_eq!(send((FRAG_SUBSEQUENT, 1), b"F"), (None, true));
    assert_eq!(send((FRAG_SUBSEQUENT, 2), b"G").0.unwrap(), b"EFG");
}

/// The same for single frames: a repeat is the same frame. Two values of one
/// command that a weak checksum takes for equal, and the same content for
/// another endpoint, cluster, profile or from another endpoint are delivered.
#[test]
#[cfg(feature = "router")]
fn another_frame_with_the_same_counter_is_delivered() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let first = data_frame(7, None, true, &[0x01, 0x00, 0x00, 0x64, 0x00, 0x00]);
    let mut frames = std::vec![
        first.clone(),
        data_frame(7, None, true, &[0x01, 0x00, 0x00, 0x65, 0x20, 0x00]),
    ];
    // Destination endpoint, cluster, profile, source endpoint.
    for index in [1, 2, 4, 6] {
        let mut other = first.clone();
        other[index] += 1;
        frames.push(other);
    }
    for (index, frame) in frames.iter().enumerate() {
        assert!(deliver(&mut aps, frame).is_some(), "{index}");
        aps.complete_data_persistence();
    }
    for frame in &frames {
        assert!(deliver(&mut aps, frame).is_none());
    }
}

/// The parent of a sleepy device keeps a frame for it until it polls, and the
/// sender adds that time to its acknowledgement wait: the repeat of a frame
/// whose acknowledgement was lost comes 12 s after it.
#[test]
#[cfg(feature = "router")]
fn a_sleepy_device_recognises_a_repeat_that_waited_at_its_parent() {
    for (rx_on, delivered) in [(false, false), (true, true)] {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.nwk_mut().set_rx_on_when_idle(rx_on);
        let toggle = data_frame(7, None, true, &[0x01, 0x05, 0x02]);
        assert!(deliver(&mut aps, &toggle).is_some());
        advance_aps_clock(&mut aps, 12_000_000);
        assert_eq!(deliver(&mut aps, &toggle).is_some(), delivered);
    }
}

/// With window 1 a block before block 0 cannot be kept: it takes no
/// reassembly session either.
#[test]
#[cfg(feature = "router")]
fn a_block_that_is_not_stored_opens_no_session() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    for counter in 0..8 {
        let block = data_frame(counter, Some((FRAG_SUBSEQUENT, 1)), true, b"B");
        assert!(deliver(&mut aps, &block).is_none());
    }
    assert_eq!(aps.fragment_rx().active_sessions(), 0);
}

/// Undoing the reception of one frame leaves that of another one with the
/// same counter alone.
#[test]
#[cfg(feature = "router")]
fn an_aborted_frame_does_not_undo_another_one_with_its_counter() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let committed = data_frame(7, None, true, b"A");
    let aborted = data_frame(7, None, true, b"B");
    assert!(deliver(&mut aps, &committed).is_some());
    aps.complete_data_persistence();
    assert!(deliver(&mut aps, &aborted).is_some());
    aps.abort_data_persistence();
    assert!(deliver(&mut aps, &committed).is_none());
    assert!(deliver(&mut aps, &aborted).is_some());
}

/// A restart does not bring the same APS counters again: the first one depends
/// on the time of the first frame.
#[test]
#[cfg(feature = "router")]
fn the_aps_counter_starts_at_another_value_after_a_restart() {
    let mut seen = [false; 256];
    for start_us in 0..64 {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        advance_aps_clock(&mut aps, 3_000_000 + start_us);
        let first = aps.next_aps_counter();
        assert_eq!(aps.next_aps_counter(), first.wrapping_add(1));
        seen[usize::from(first)] = true;
    }
    assert!(seen.iter().filter(|seen| **seen).count() > 32);
}

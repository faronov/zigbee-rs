//! Status mapping, command frame formats, outgoing frame counters and key
//! transport frames.

use super::*;

/// The status values of Zigbee R22 Table 2-27, and the NWK route
/// statuses an APSDE-DATA.confirm passes through (R22 2.2.4.1.2).
#[test]
fn aps_status_values_follow_r22_table_2_27() {
    let table = [
        (ApsStatus::Success, 0x00),
        (ApsStatus::AsduTooLong, 0xA0),
        (ApsStatus::DefragDeferred, 0xA1),
        (ApsStatus::DefragUnsupported, 0xA2),
        (ApsStatus::IllegalRequest, 0xA3),
        (ApsStatus::InvalidBinding, 0xA4),
        (ApsStatus::InvalidGroup, 0xA5),
        (ApsStatus::InvalidParameter, 0xA6),
        (ApsStatus::NoAck, 0xA7),
        (ApsStatus::NoBoundDevice, 0xA8),
        (ApsStatus::NoShortAddress, 0xA9),
        (ApsStatus::NotSupported, 0xAA),
        (ApsStatus::SecuredLinkKey, 0xAB),
        (ApsStatus::SecuredNwkKey, 0xAC),
        (ApsStatus::SecurityFail, 0xAD),
        (ApsStatus::TableFull, 0xAE),
        (ApsStatus::Unsecured, 0xAF),
        (ApsStatus::UnsupportedAttribute, 0xB0),
        (
            ApsStatus::RouteDiscoveryFailed,
            NwkStatus::RouteDiscoveryFailed as u8,
        ),
        (ApsStatus::RouteError, NwkStatus::RouteError as u8),
    ];
    for (status, value) in table {
        assert_eq!(status as u8, value, "{status:?}");
    }
}

#[test]
fn nlde_failures_map_to_aps_confirm_statuses() {
    let cases = [
        (NwkStatus::RouteDiscoveryFailed, 0xD0),
        (NwkStatus::RouteError, 0xD1),
        (NwkStatus::FrameTooLong, ApsStatus::AsduTooLong as u8),
        (NwkStatus::InvalidRequest, ApsStatus::IllegalRequest as u8),
        (NwkStatus::FrameNotBuffered, ApsStatus::NoAck as u8),
    ];
    for (nwk, aps) in cases {
        assert_eq!(nwk_status_to_aps(nwk) as u8, aps, "{nwk:?}");
    }
}

#[test]
fn verify_key_command_uses_spec_field_order() {
    let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
    let hash = [
        0x1A, 0xB1, 0x28, 0xDF, 0x16, 0x39, 0xA1, 0x24, 0x6A, 0xAB, 0xA7, 0x2A, 0x6A, 0x55, 0x91,
        0x24,
    ];

    assert_eq!(
        build_verify_key_command(&ieee, 0x04, &hash),
        [
            0x0F, 0x04, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02, 0x1A, 0xB1, 0x28, 0xDF,
            0x16, 0x39, 0xA1, 0x24, 0x6A, 0xAB, 0xA7, 0x2A, 0x6A, 0x55, 0x91, 0x24,
        ]
    );
}

#[test]
fn request_key_frame_matches_telink_data_key_security() {
    let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
    let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
    let security = crate::security::ApsSecurity::new();
    let mut frame = [0u8; 80];

    let len = build_tc_secured_command_frame(
        &security,
        security.default_tc_link_key(),
        &ieee,
        0x5A,
        0x0506_0708,
        crate::security::KEY_ID_DATA_KEY,
        false,
        &command,
        &mut frame,
    )
    .unwrap();

    assert_eq!(
        &frame[..len],
        &[
            0x21, 0x5A, 0x20, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
            0x02, 0x14, 0x4D, 0xE4, 0x98, 0x93, 0x4A,
        ]
    );

    assert_secured_command_round_trip(
        &security,
        security.default_tc_link_key(),
        crate::security::KEY_ID_DATA_KEY,
        &frame[..len],
        &command,
    );
}

#[test]
fn request_key_frame_matches_key_load_security() {
    let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
    let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
    let security = crate::security::ApsSecurity::new();
    let key = crate::security::derive_key_load_key(security.default_tc_link_key());
    let mut frame = [0u8; 80];

    let len = build_tc_secured_command_frame(
        &security,
        &key,
        &ieee,
        0x5A,
        0x0506_0708,
        crate::security::KEY_ID_KEY_LOAD,
        false,
        &command,
        &mut frame,
    )
    .unwrap();

    assert_eq!(
        &frame[..len],
        &[
            0x21, 0x5A, 0x38, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
            0x02, 0xE4, 0xCF, 0x3E, 0x3F, 0xED, 0x1E,
        ]
    );

    assert_secured_command_round_trip(
        &security,
        &key,
        crate::security::KEY_ID_KEY_LOAD,
        &frame[..len],
        &command,
    );
}

#[test]
fn request_key_frame_matches_key_transport_security() {
    let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
    let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
    let security = crate::security::ApsSecurity::new();
    let key = crate::security::derive_key_transport_key(security.default_tc_link_key());
    let mut frame = [0u8; 80];

    let len = build_tc_secured_command_frame(
        &security,
        &key,
        &ieee,
        0x5A,
        0x0506_0708,
        crate::security::KEY_ID_KEY_TRANSPORT,
        false,
        &command,
        &mut frame,
    )
    .unwrap();

    assert_eq!(
        &frame[..len],
        &[
            0x21, 0x5A, 0x30, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
            0x02, 0x8C, 0xE2, 0x6A, 0x40, 0xE2, 0xAE,
        ]
    );

    assert_secured_command_round_trip(
        &security,
        &key,
        crate::security::KEY_ID_KEY_TRANSPORT,
        &frame[..len],
        &command,
    );
}

#[test]
fn confirm_key_command_uses_spec_field_order() {
    let destination = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
    let mut command = [0u8; 10];
    command[0] = 0x00;
    command[1] = WIRE_KEY_TYPE_TC_LINK;
    command[2..].copy_from_slice(&destination);

    assert_eq!(
        parse_confirm_key_command(&command),
        Some(ConfirmKeyCommand {
            status: 0x00,
            key_type: WIRE_KEY_TYPE_TC_LINK,
            destination,
        })
    );
    assert_eq!(parse_confirm_key_command(&command[..9]), None);
}

#[test]
fn unique_trust_center_link_key_replaces_global_key() {
    let trust_center = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF0, 0x01, 0x02];
    let unique_key = [0xA5; 16];
    let mut security = crate::security::ApsSecurity::new();
    security
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: trust_center,
            key: unique_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: 0x400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    assert_eq!(trust_center_link_key(&security, &trust_center), unique_key);
    assert_eq!(
        trust_center_link_key(&security, &[0xBB; 8]),
        *security.default_tc_link_key()
    );
}

#[test]
#[cfg(feature = "global-aps-counter")]
fn global_aps_counter_refuses_every_secured_send_until_installed() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.security_mut().clear_global_outgoing_counter();
    aps.nwk_mut()
        .nib_mut()
        .set_frame_counter_reservation(0x2000, 0x2400);
    aps.security_mut()
        .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
        .unwrap();
    // Neither a unique key nor the preconfigured global key may fall back
    // to a per-key or the NWK counter.
    assert!(
        aps.next_key_pair_material(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
            .is_none()
    );
    assert!(aps.next_default_tc_link_key_frame_counter().is_none());
    assert_eq!(aps.nwk().nib().outgoing_frame_counter, 0x2000);
}

#[test]
#[cfg(feature = "global-aps-counter")]
fn global_aps_counter_is_shared_by_every_key_and_leaves_per_key_counters_alone() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.security_mut().clear_global_outgoing_counter();
    aps.nwk_mut()
        .nib_mut()
        .set_frame_counter_reservation(0x2000, 0x2400);
    let default_key = *aps.security().default_tc_link_key();
    aps.security_mut()
        .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
        .unwrap();
    aps.security_mut()
        .add_key(global_test_entry([0x22; 8], default_key))
        .unwrap();
    assert!(
        aps.security_mut()
            .set_global_outgoing_counter(0x9000, 0x9400)
    );

    let unique = aps
        .next_key_pair_material(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    let global = aps
        .next_key_pair_material(&[0x22; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    let preconfigured = aps.next_default_tc_link_key_frame_counter().unwrap();
    assert_eq!(
        (unique.frame_counter, global.frame_counter, preconfigured),
        (0x9000, 0x9001, 0x9002)
    );
    // The NWK counter and the per-key entries are untouched.
    assert_eq!(aps.nwk().nib().outgoing_frame_counter, 0x2000);
    let entry = aps
        .security()
        .find_key(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.outgoing_frame_counter, 0x100);
    // A key-pair entry that does not exist still gets no counter.
    assert!(
        aps.next_key_pair_material(&[0x33; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
            .is_none()
    );
    assert_eq!(
        aps.security().global_outgoing_counter(),
        Some(crate::security::GlobalApsCounter {
            current: 0x9003,
            limit: 0x9400
        })
    );
}

#[test]
#[cfg(feature = "global-aps-counter")]
fn global_aps_counter_never_reaches_its_limit_and_only_moves_forward() {
    let mut security = crate::security::ApsSecurity::new();
    security
        .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
        .unwrap();
    assert!(security.set_global_outgoing_counter(10, 12));
    let tclk = crate::security::ApsKeyType::TrustCenterLinkKey;
    assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(10));
    assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(11));
    assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), None);
    // Lowering either bound is refused; extending works.
    assert!(!security.set_global_outgoing_counter(11, 0x500));
    assert!(!security.set_global_outgoing_counter(12, 11));
    assert!(!security.set_global_outgoing_counter(13, 12));
    assert!(security.set_global_outgoing_counter(12, 0x40C));
    assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(12));
    // Leaving the network drops the reservation.
    security.clear_keys();
    assert_eq!(security.global_outgoing_counter(), None);
    assert_eq!(security.next_global_frame_counter(), None);
}

#[test]
// Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
// them (see the `global_aps_counter_*` tests).
#[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
fn installed_default_tc_keys_share_the_durable_global_counter() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    let first = [0x11; 8];
    let second = [0x22; 8];
    let default_key = *aps.security().default_tc_link_key();
    aps.nwk_mut()
        .nib_mut()
        .set_frame_counter_reservation(0x2000, 0x2400);
    for partner in [first, second] {
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: partner,
                key: default_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x100,
                outgoing_frame_counter_limit: 0x500,
                incoming_frame_counter: 7,
                incoming_frame_counter_valid: true,
            })
            .unwrap();
    }

    let first_material = aps
        .next_key_pair_material(&first, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    let second_material = aps
        .next_key_pair_material(&second, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();

    assert_eq!(first_material.frame_counter, 0x2000);
    assert_eq!(second_material.frame_counter, 0x2001);
    assert_eq!(
        first_material.origin,
        crate::security::ApsKeyOrigin::PreconfiguredGlobal
    );
    assert_eq!(
        second_material.origin,
        crate::security::ApsKeyOrigin::PreconfiguredGlobal
    );
    for partner in [first, second] {
        let entry = aps
            .security()
            .find_key(&partner, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.outgoing_frame_counter, 0x100);
        assert_eq!(entry.incoming_frame_counter, 7);
    }
}

#[test]
#[cfg(feature = "router")]
fn trust_center_key_install_carries_the_outgoing_counter_forward() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.nwk_mut().nib_mut().outgoing_frame_counter = 0x1234;

    let unique_key = [0xA5; 16];
    let mut transport_key = [0u8; 33];
    transport_key[0] = WIRE_KEY_TYPE_TC_LINK;
    transport_key[1..17].copy_from_slice(&unique_key);
    transport_key[17..25].copy_from_slice(&LOCAL_IEEE);
    transport_key[25..33].copy_from_slice(&TC_IEEE);

    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: true,
            aps_used_distributed_link_key: false,
        },
    );

    let entry = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.key, unique_key);
    assert_eq!(entry.outgoing_frame_counter, 0x1234);
}

#[test]
#[cfg(feature = "router")]
fn trust_center_key_reinstall_never_regresses_existing_counters() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    aps.nwk_mut().nib_mut().outgoing_frame_counter = 0x1200;
    let key = [0xA5; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x1400,
            outgoing_frame_counter_limit: 0x1800,
            incoming_frame_counter: 0x2200,
            incoming_frame_counter_valid: true,
        })
        .unwrap();

    let mut transport_key = [0u8; 33];
    transport_key[0] = WIRE_KEY_TYPE_TC_LINK;
    transport_key[1..17].copy_from_slice(&key);
    transport_key[17..25].copy_from_slice(&LOCAL_IEEE);
    transport_key[25..33].copy_from_slice(&TC_IEEE);
    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        },
    );

    let entry = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(entry.outgoing_frame_counter, 0x1400);
    assert_eq!(entry.incoming_frame_counter, 0x2200);
    assert!(entry.incoming_frame_counter_valid);
}

#[test]
#[cfg(feature = "router")]
fn duplicate_application_transport_key_preserves_existing_counters() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.set_application_link_key_installation_enabled(true);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let application_key = [0xA3; 16];
    let partner = [0x44; 8];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: partner,
            key: application_key,
            key_type: crate::security::ApsKeyType::ApplicationLinkKey,
            outgoing_frame_counter: 0x1800,
            outgoing_frame_counter_limit: 0x1C00,
            incoming_frame_counter: 0x2200,
            incoming_frame_counter_valid: true,
        })
        .unwrap();
    let mut transport_key = [0u8; 26];
    transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
    transport_key[1..17].copy_from_slice(&application_key);
    transport_key[17..25].copy_from_slice(&partner);
    transport_key[25] = 1;

    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        },
    );

    let entry = aps
        .security()
        .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
        .unwrap();
    assert_eq!(entry.outgoing_frame_counter, 0x1800);
    assert_eq!(entry.outgoing_frame_counter_limit, 0x1C00);
    assert_eq!(entry.incoming_frame_counter, 0x2200);
    assert!(entry.incoming_frame_counter_valid);
    assert!(!aps.application_key_persistence_pending());
}

/// Finding F12: an application link key naming an unassigned,
/// broadcast or the local IEEE address as partner is ignored.
#[test]
#[cfg(feature = "router")]
fn application_transport_key_rejects_invalid_partner_addresses() {
    for partner in [[0u8; 8], [0xFF; 8], LOCAL_IEEE] {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.set_application_link_key_installation_enabled(true);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let mut transport_key = [0u8; 26];
        transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
        transport_key[1..17].copy_from_slice(&[0xA3; 16]);
        transport_key[17..25].copy_from_slice(&partner);
        transport_key[25] = 1;
        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );
        assert!(
            aps.security()
                .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
                .is_none(),
            "partner {partner:02X?} must be rejected"
        );
        assert!(!aps.application_key_persistence_pending());
    }

    // A valid partner is still installed.
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.set_application_link_key_installation_enabled(true);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let mut transport_key = [0u8; 26];
    transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
    transport_key[1..17].copy_from_slice(&[0xA3; 16]);
    transport_key[17..25].copy_from_slice(&[0x44; 8]);
    transport_key[25] = 1;
    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        },
    );
    assert!(
        aps.security()
            .find_key(&[0x44; 8], crate::security::ApsKeyType::ApplicationLinkKey)
            .is_some()
    );
}

#[test]
#[cfg(feature = "router")]
fn application_transport_key_is_disabled_without_durable_table_ownership() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let partner = [0x44; 8];
    let mut transport_key = [0u8; 26];
    transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
    transport_key[1..17].copy_from_slice(&[0xA3; 16]);
    transport_key[17..25].copy_from_slice(&partner);
    transport_key[25] = 1;

    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        },
    );

    assert!(
        aps.security()
            .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
            .is_none()
    );
    assert!(!aps.application_key_persistence_pending());
}

#[test]
#[cfg(feature = "router")]
fn new_application_transport_key_requires_a_durable_commit() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.set_application_link_key_installation_enabled(true);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let partner = [0x44; 8];
    let mut transport_key = [0u8; 26];
    transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
    transport_key[1..17].copy_from_slice(&[0xA3; 16]);
    transport_key[17..25].copy_from_slice(&partner);
    transport_key[25] = 1;

    aps.handle_transport_key(
        &transport_key,
        ShortAddress::COORDINATOR,
        IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured: true,
            aps_source: Some(TC_IEEE),
            aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
            aps_used_default_link_key: false,
            aps_used_distributed_link_key: false,
        },
    );

    assert!(aps.application_key_persistence_pending());
    assert_eq!(
        aps.security()
            .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
            .unwrap()
            .key,
        [0xA3; 16]
    );
    aps.complete_application_key_persistence();
    assert!(!aps.application_key_persistence_pending());
}

#[test]
#[cfg(feature = "router")]
fn tc_verify_key_is_aps_unsecured_and_does_not_consume_the_tclk_counter() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    assert_eq!(
        block_on(aps.send_tc_verify_key(ShortAddress::COORDINATOR)),
        Err(ApsStatus::SecurityFail)
    );
    assert!(aps.nwk().mac().tx_history().is_empty());

    let key = [0xA5; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: TC_IEEE,
            key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x1234,
            // Verify-Key must still send at the limit because it has no
            // APS auxiliary security header and spends no TCLK counter.
            outgoing_frame_counter_limit: 0x1234,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    block_on(aps.send_tc_verify_key(ShortAddress::COORDINATOR)).unwrap();
    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let (nwk_header, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert!(nwk_header.frame_control.security);

    let frame = nwk_payload(&history[0]);
    let (header, header_len) = ApsHeader::parse(&frame).unwrap();
    assert_eq!(header_len, 2);
    assert_eq!(frame[0], 0x01);
    assert_eq!(
        ApsFrameType::from_u8(header.frame_control.frame_type),
        Some(ApsFrameType::Command)
    );
    assert_eq!(
        ApsDeliveryMode::from_u8(header.frame_control.delivery_mode),
        Some(ApsDeliveryMode::Unicast)
    );
    assert!(!header.frame_control.security);
    assert!(!header.frame_control.ack_request);
    let hash = crate::security::derive_verify_key_hash(&key);
    assert_eq!(
        &frame[header_len..],
        &build_verify_key_command(&LOCAL_IEEE, WIRE_KEY_TYPE_TC_LINK, &hash)
    );
    assert_eq!(frame.len(), 28);

    let key_entry = aps
        .security()
        .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert_eq!(key_entry.outgoing_frame_counter, 0x1234);
    assert_eq!(
        aps.security_handshake_stats().last_verify_key_frame_counter,
        0
    );
    assert_eq!(
        aps.security_handshake_stats().last_verify_key_trust_center,
        TC_IEEE
    );
    assert_eq!(aps.security_handshake_stats().verify_key_sent, 1);
}

#[test]
#[cfg(feature = "router")]
fn network_transport_key_has_the_complete_descriptor_and_real_aps_security() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.nwk_mut().nib_mut().permit_joining = true;
    let child = aps
        .nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let transported_key = [0xA5; 16];

    block_on(aps.send_transport_key(child, &CHILD_IEEE, 0x01, &transported_key, 7, &LOCAL_IEEE))
        .unwrap();

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let on_air = history[0].payload.as_slice();
    let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
    assert!(
        !nwk_header.frame_control.security,
        "the joining child does not know the NWK key yet"
    );
    let aps_frame = &on_air[nwk_header_len..];
    let (aps_header, aps_header_len) = ApsHeader::parse(aps_frame).unwrap();
    assert!(!aps_header.frame_control.ack_request);
    let (security_header, _) =
        crate::security::ApsSecurityHeader::parse(&aps_frame[aps_header_len..]).unwrap();
    assert_eq!(
        crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
        crate::security::KEY_ID_KEY_TRANSPORT
    );
    let transport_key =
        crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
    let command = aps_command(aps_frame, &transport_key);
    assert_eq!(command.len(), 35);
    assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
    assert_eq!(command[1], 0x01);
    assert_eq!(&command[2..18], &transported_key);
    assert_eq!(command[18], 7);
    assert_eq!(&command[19..27], &CHILD_IEEE);
    assert_eq!(&command[27..35], &LOCAL_IEEE);
}

#[test]
#[cfg(feature = "router")]
fn distributed_network_transport_uses_the_global_key_and_ff_source_descriptor() {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
    aps.security_mut()
        .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
    aps.nwk_mut().nib_mut().permit_joining = true;
    let child = aps
        .nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: false,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let transported_key = [0xD5; 16];

    block_on(aps.send_distributed_network_key(child, &CHILD_IEEE, &transported_key, 3)).unwrap();

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let on_air = history[0].payload.as_slice();
    let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
    assert!(!nwk_header.frame_control.security);
    let aps_frame = &on_air[nwk_header_len..];
    let (_aps_header, aps_header_len) = ApsHeader::parse(aps_frame).unwrap();
    let (security_header, _) =
        crate::security::ApsSecurityHeader::parse(&aps_frame[aps_header_len..]).unwrap();
    assert_eq!(security_header.source_address, Some(LOCAL_IEEE));
    let transport_key = crate::security::derive_key_transport_key(
        &crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
    );
    let command = aps_command(aps_frame, &transport_key);
    assert_eq!(&command[2..18], &transported_key);
    assert_eq!(command[18], 3);
    assert_eq!(&command[19..27], &CHILD_IEEE);
    assert_eq!(&command[27..35], &BROADCAST_IEEE);
}

#[test]
#[cfg(feature = "router")]
fn remove_device_is_data_key_secured_and_names_the_target() {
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
    let parent_key = [0x6A; 16];
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: PARENT_IEEE,
            key: parent_key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x1000,
            outgoing_frame_counter_limit: 0x1400,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();

    block_on(aps.send_remove_device(&PARENT_IEEE, &CHILD_IEEE)).unwrap();

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 1);
    let (nwk_header, _) =
        zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
    assert_eq!(nwk_header.dst_addr, parent_short);
    assert!(nwk_header.frame_control.security);
    let frame = nwk_payload(&history[0]);
    let (header, header_len) = ApsHeader::parse(&frame).unwrap();
    assert!(header.frame_control.security);
    assert!(!header.frame_control.ack_request);
    let (security_header, _) =
        crate::security::ApsSecurityHeader::parse(&frame[header_len..]).unwrap();
    assert_eq!(
        crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
        crate::security::KEY_ID_DATA_KEY
    );
    let command = aps_command(&frame, &parent_key);
    assert_eq!(command[0], crate::frames::ApsCommandId::RemoveDevice as u8);
    assert_eq!(&command[1..], &CHILD_IEEE);
}

#[test]
#[cfg(feature = "router")]
fn application_key_transport_names_the_other_endpoint_and_is_not_installed_at_the_tc() {
    let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
    aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
    aps.nwk_mut().nib_mut().permit_joining = true;
    let child_short = aps
        .nwk_mut()
        .handle_child_association(
            CHILD_IEEE,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let parent_short = aps
        .nwk_mut()
        .handle_child_association(
            PARENT_IEEE,
            CapabilityInfo {
                device_type_ffd: true,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let child_tclk = [0x71; 16];
    let parent_tclk = [0x72; 16];
    for (address, key) in [(CHILD_IEEE, child_tclk), (PARENT_IEEE, parent_tclk)] {
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: address,
                key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x100,
                outgoing_frame_counter_limit: 0x500,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
    }
    let application_key = [0xA3; 16];

    block_on(aps.send_application_link_key(&CHILD_IEEE, &PARENT_IEEE, &application_key, true))
        .unwrap();
    block_on(aps.send_application_link_key(&PARENT_IEEE, &CHILD_IEEE, &application_key, false))
        .unwrap();

    let history = aps.nwk().mac().tx_history();
    assert_eq!(history.len(), 2);
    for (record, short, base_key, partner, initiator) in [
        (&history[0], child_short, child_tclk, PARENT_IEEE, 1u8),
        (&history[1], parent_short, parent_tclk, CHILD_IEEE, 0u8),
    ] {
        let (nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(record.payload.as_slice()).unwrap();
        assert_eq!(nwk_header.dst_addr, short);
        assert!(nwk_header.frame_control.security);
        let frame = nwk_payload(record);
        let (aps_header, _) = ApsHeader::parse(&frame).unwrap();
        assert!(aps_header.frame_control.security);
        assert!(!aps_header.frame_control.ack_request);
        let key_load = crate::security::derive_key_load_key(&base_key);
        let command = aps_command(&frame, &key_load);
        assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
        assert_eq!(command[1], WIRE_KEY_TYPE_APPLICATION_LINK);
        assert_eq!(&command[2..18], &application_key);
        assert_eq!(&command[18..26], &partner);
        assert_eq!(command[26], initiator);
    }
    assert!(
        aps.security()
            .key_table()
            .iter()
            .all(|entry| entry.key_type != crate::security::ApsKeyType::ApplicationLinkKey)
    );
}

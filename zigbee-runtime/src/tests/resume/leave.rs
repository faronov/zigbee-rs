//! Leave, Mgmt_Leave and Trust Center Remove-Device handling.

use super::*;

#[test]
fn secured_mgmt_leave_clears_persisted_credentials() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
    let _ = device.remote_reporting.record(1, 0x0402);
    assert_eq!(device.remote_reporting_cluster_count(1), 1);
    let preserved = store.load().unwrap().unwrap();

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
    assert!(!device.is_joined());
    let reset = store.load().unwrap().unwrap();
    assert!(!reset.commissioned);
    assert_eq!(reset.ieee_address, [0; 8]);
    assert_eq!(reset.network_key, [0; 16]);
    assert_eq!(reset.trust_center_link_key, [0; 16]);
    assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
    assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
}

/// A Leave without rejoin forgets the Trust Center, so the next
/// network's Trust Center (another IEEE) can hand over its key. The old
/// address used to survive the Leave: every Transport-Key from the new
/// Trust Center was rejected as unauthenticated until a reboot (EK2703A
/// Router removed from one network and joined to another).
#[test]
fn mgmt_leave_without_rejoin_accepts_another_trust_center() {
    const OTHER_TC: [u8; 8] = [0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x00];
    const OTHER_KEY: [u8; 16] = [0xC3; 16];
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    assert_eq!(
        device.bdb().zdo().aps().aib().aps_trust_center_address,
        COORDINATOR_IEEE
    );

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(false, false);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();
    assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
    let aib = device.bdb().zdo().aps().aib();
    assert_eq!(aib.aps_trust_center_address, [0; 8]);
    assert!(!aib.aps_designated_coordinator);

    // Another network's Trust Center sends the network key, protected
    // with the global link key, as during a join.
    let link_key = *device.bdb().zdo().aps().security().default_tc_link_key();
    let (aps, aps_len) =
        network_transport_key_aps_payload_from(OTHER_KEY, 3, link_key, 9, OTHER_TC);
    let mut decrypted = zigbee_aps::apsde::ApsFrameBuffer::new();
    let _ = device.bdb.zdo_mut().aps_mut().process_incoming_aps_frame(
        &aps[..aps_len],
        ShortAddress::COORDINATOR,
        ShortAddress(OUR_SHORT),
        200,
        zigbee_aps::apsde::IncomingNwkSecurity::new(false, None),
        &mut decrypted,
    );
    let active = device.bdb().zdo().aps().nwk().security().active_key();
    assert_eq!(active.map(|k| (k.key, k.seq_number)), Some((OTHER_KEY, 3)));
    assert_eq!(
        device.bdb().zdo().aps().aib().aps_trust_center_address,
        OTHER_TC
    );
}

#[test]
fn trust_center_remove_device_commits_reset_before_ack_and_leave() {
    const APS_COUNTER: u8 = 0x47;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    let preserved = store.load().unwrap().unwrap();

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(IEEE_ADDRESS, APS_COUNTER, 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store_deferred_reset(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::LeaveRequested)
    ));
    assert!(!device.is_joined());
    assert!(!device.bdb().is_on_network());
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
    let reset = store.load().unwrap().unwrap();
    assert!(!reset.commissioned);
    assert_eq!(reset.network_key, [0; 16]);
    assert_eq!(reset.trust_center_link_key, [0; 16]);
    assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
    assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);

    let history = device.mac().tx_history();
    assert_eq!(history.len(), 2, "APS ACK must precede the NWK Leave");
    let ack = decrypt_outbound_nwk_payload(&history[0].payload);
    let (ack_header, _) = zigbee_aps::frames::ApsHeader::parse(&ack).expect("APS ACK parses");
    assert_eq!(
        zigbee_aps::frames::ApsFrameType::from_u8(ack_header.frame_control.frame_type),
        Some(zigbee_aps::frames::ApsFrameType::Ack)
    );
    assert_eq!(ack_header.aps_counter, APS_COUNTER);

    let leave = decrypt_outbound_nwk_payload(&history[1].payload);
    assert_eq!(leave[0], zigbee_nwk::frames::NwkCommandId::Leave as u8);
    let leave = zigbee_nwk::frames::LeaveCommand::parse(&leave[1..]).unwrap();
    assert!(!leave.request);
    assert!(!leave.rejoin);
}

#[test]
fn trust_center_remove_device_sends_nothing_when_reset_persistence_fails() {
    const APS_COUNTER: u8 = 0x48;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    store.fail_factory_new = true;

    let (aps_payload, aps_len) = tc_remove_device_aps_payload(IEEE_ADDRESS, APS_COUNTER, 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    assert!(matches!(
        block_on(device.process_incoming_with_security_store_deferred_reset(
            &indication(frame),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));

    assert!(device.mac().tx_history().is_empty());
    assert!(device.is_joined());
    assert!(store.load().unwrap().unwrap().commissioned);
}

#[test]
fn deferred_mgmt_leave_commits_reset_before_response() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    let preserved = store.load().unwrap().unwrap();

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store_deferred_reset(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
    assert!(!device.is_joined());
    let reset = store.load().unwrap().unwrap();
    assert!(!reset.commissioned);
    assert_eq!(reset.network_key, [0; 16]);
    assert_eq!(reset.trust_center_link_key, [0; 16]);
    assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
    assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
    assert_eq!(device.bdb().zdo().diagnostics().response_successes, 1);
}

#[test]
fn deferred_mgmt_leave_sends_no_response_when_reset_persistence_fails() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = FailingReplayStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    store.fail_factory_new = true;

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    assert!(matches!(
        block_on(device.process_incoming_with_security_store_deferred_reset(
            &indication(frame),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));

    assert!(device.mac().tx_history().is_empty());
    assert!(device.is_joined());
    assert!(store.load().unwrap().unwrap().commissioned);
}

#[test]
fn secured_mgmt_leave_rejoin_flag_requests_secure_rejoin() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert!(!device.is_joined());
    assert!(device.secure_rejoin_pending());
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.commissioned);
    assert!(persisted.rejoin_pending);
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
}

/// A parent can age out a new child and send NWK Leave(rejoin) before the
/// initial commissioning committed (seen on hardware with a Silabs parent
/// while the unique-TCLK exchange was still running). There is no
/// commissioned network to rejoin: the join is abandoned as a failed
/// commissioning instead of failing persistence.
#[test]
fn leave_with_rejoin_before_commissioning_committed_abandons_the_join() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let mut store = RamSecurityStateStore::new();
    let mut uncommitted = commissioned_state();
    uncommitted.commissioned = false;
    store.store(&uncommitted).unwrap();
    let counter_before = device.bdb().zdo().nwk().nib().outgoing_frame_counter;
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(true),
        1,
        true,
    );

    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::CommissioningComplete { success: false })
    ));
    assert!(!device.is_joined());
    assert!(!device.secure_rejoin_pending());
    assert!(device.bdb().zdo().nwk().security().active_key().is_none());
    assert!(device.bdb().zdo().nwk().nib().outgoing_frame_counter >= counter_before);
    let persisted = store.load().unwrap().unwrap();
    assert!(!persisted.commissioned);
    assert!(!persisted.rejoin_pending);
    assert!(persisted.global_counter_limit >= uncommitted.global_counter_limit);
}

#[test]
fn failed_leave_notification_still_clears_local_security_state() {
    let mut device = resumed_device(DeviceType::EndDevice);
    device.mac_mut().set_tx_failures(1);

    block_on(device.leave()).unwrap();

    assert!(!device.is_joined());
    assert!(device.bdb().zdo().nwk().security().active_key().is_none());
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
}

/// An energy scan is asked for in one network and must not go on in another.
#[test]
#[cfg(any(not(feature = "end-device"), feature = "router"))]
fn a_requested_energy_scan_ends_with_the_network() {
    // Without a network: the storeless tick, the one of the products, and a
    // Leave that is followed by a new join before any tick.
    for how in ["tick", "store tick", "leave"] {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        // All channels, five times, 507 ms each.
        let request = [0x01, 0x00, 0xF8, 0xFF, 0x07, 5, 5];
        let payload = aps_unicast_payload(0, 0, 0x0038, 0x0000, 1, &request);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &payload,
            1,
            true,
        );
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert!(device.bdb().zdo().energy_scan_active(), "{how}");
        match how {
            "leave" => block_on(device.leave()).unwrap(),
            _ => device.bdb.zdo_mut().nwk_mut().set_joined(false),
        }
        match how {
            "tick" => {
                block_on(device.tick(0, &mut []));
            }
            "store tick" => {
                let tick =
                    device.tick_with_steering_security_store_deferred_reset(0, &mut [], &mut store);
                block_on(tick).unwrap();
            }
            _ => {}
        }
        assert!(!device.bdb().zdo().energy_scan_active(), "{how}");
    }
}

#[test]
fn secured_parent_leave_still_drives_rejoin_through_the_shared_nwk_path() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(true),
        1,
        true,
    );

    let event = block_on(device.process_incoming(&indication(frame), &mut []));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert!(!device.is_joined());
    assert!(device.secure_rejoin_pending());
    assert_eq!(
        device.nwk_rx_security_stats().decrypt_successes,
        1,
        "the shared NWK path owns decryption and counter commits"
    );
}

#[test]
fn secured_leave_without_rejoin_reports_a_leave_request() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(false),
        1,
        true,
    );

    let event = block_on(device.process_incoming(&indication(frame), &mut []));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::LeaveRequested)
    ));
    assert!(!device.is_joined());
    assert!(!device.secure_rejoin_pending());
}

#[test]
fn nwk_leave_with_rejoin_clears_remote_reporting_immediately() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let _ = device.remote_reporting.record(1, 0x0402);
    assert_eq!(device.remote_reporting_cluster_count(1), 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(true),
        1,
        true,
    );

    let event = block_on(device.process_incoming(&indication(frame), &mut []));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    // Cleared immediately on the accepted inbound leave, before any later
    // rejoin/lifecycle action.
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
}

#[test]
fn nwk_leave_without_rejoin_clears_remote_reporting_immediately() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let _ = device.remote_reporting.record(1, 0x0402);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(false),
        1,
        true,
    );

    let event = block_on(device.process_incoming(&indication(frame), &mut []));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::LeaveRequested)
    ));
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
}

#[test]
fn parent_leave_clears_remote_reporting_immediately() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let _ = device.remote_reporting.record(1, 0x0402);
    assert_eq!(device.remote_reporting_cluster_count(1), 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &parent_leave_command(),
        1,
        true,
    );

    let event = block_on(device.process_incoming(&indication(frame), &mut []));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
}

#[test]
fn secured_mgmt_leave_rejoin_clears_remote_reporting_immediately() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    let _ = device.remote_reporting.record(1, 0x0402);
    assert_eq!(device.remote_reporting_cluster_count(1), 1);

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    // The Mgmt_Leave rejoin transition drops the interview record without
    // waiting for the later `mark_left`.
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
}

#[test]
fn accepted_mgmt_leave_rejoin_survives_response_tx_failure() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    let _ = device.remote_reporting.record(1, 0x0402);
    // Fail the Mgmt_Leave_rsp transmission. The accepted request must
    // still clear interview state and enter the requested rejoin path.
    device.mac_mut().set_tx_failures(1);

    let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    let event = block_on(device.process_incoming_with_security_store(
        &indication(frame),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert!(!device.is_joined());
    assert!(device.secure_rejoin_pending());
    assert_eq!(device.remote_reporting_cluster_count(1), 0);
    assert_eq!(device.bdb().zdo().diagnostics().response_failures, 1);
}

#[test]
fn unsecured_leave_is_ignored_on_a_secured_network() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &leave_command(true),
        1,
        false,
    );

    assert!(block_on(device.process_incoming(&indication(frame), &mut [])).is_none());
    assert!(device.is_joined());
}

/// A resumed network narrows the search to its channel. That ends with a Leave
/// or a factory reset: the device has to find a network elsewhere, on any channel of its
/// product and on no other.
#[test]
fn a_restarted_device_that_left_searches_on_all_channels_of_its_product() {
    use zigbee_mac::primitives::{PanDescriptor, SuperframeSpec, ZigbeeBeaconPayload};
    use zigbee_types::{ChannelMask, MacAddress, PanId};

    const LIMITED: ChannelMask = ChannelMask(1 << 15 | 1 << 20);
    for (channels, there, found) in [
        (None, 20, true),
        (None, 25, true),
        (Some(LIMITED), 20, true),
        (Some(LIMITED), 25, false),
    ] {
        for way in 0..4 {
            let mut builder = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS));
            if let Some(channels) = channels {
                builder = builder.channels(channels);
            }
            let mut device = builder.build();
            let mut store = RamSecurityStateStore::new();
            store.store(&commissioned_state()).unwrap();
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
            assert_eq!(
                device.bdb().attributes().primary_channel_set,
                ChannelMask(1 << 15),
                "the network's own channel"
            );

            match way {
                0 => {
                    block_on(device.factory_reset(None));
                    store = RamSecurityStateStore::new();
                }
                1 => block_on(device.factory_reset_with_security_store(&mut store)).unwrap(),
                2 => block_on(device.local_factory_reset_with_security_store(&mut store)).unwrap(),
                _ => {
                    block_on(device.leave()).unwrap();
                    store = RamSecurityStateStore::new();
                }
            }
            device.mac_mut().add_beacon(PanDescriptor {
                channel: there,
                coord_address: MacAddress::Short(PanId(0x4321), COORDINATOR),
                superframe_spec: SuperframeSpec {
                    association_permit: true,
                    pan_coordinator: true,
                    ..Default::default()
                },
                lqi: 200,
                security_use: false,
                zigbee_beacon: ZigbeeBeaconPayload {
                    protocol_id: 0,
                    stack_profile: 2,
                    protocol_version: 2,
                    router_capacity: true,
                    device_depth: 0,
                    end_device_capacity: true,
                    extended_pan_id: [9; 8],
                    tx_offset: [0xFF; 3],
                    update_id: 0,
                },
            });
            // Nobody answers the join. That it was tried is enough.
            assert!(block_on(device.start_or_resume_with_security_store(&mut store)).is_err());
            let seen = device.steering_diagnostics();
            assert_eq!(
                (seen.networks_discovered > 0, seen.join_attempts > 0),
                (found, found),
                "{channels:?}, channel {there}, way {way}"
            );
        }
    }
}

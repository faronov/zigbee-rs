//! Replay, PAN-ID transitions, address conflicts, fragmentation and
//! relaying.

use super::*;

#[test]
fn replayed_secured_frames_are_rejected_once_the_counter_is_committed() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let payload = [0x00u8, 0x01, 0x02];
    let first = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &payload,
        7,
        true,
    );
    let replay = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &payload,
        7,
        true,
    );

    let _ = block_on(device.process_incoming(&indication(first), &mut []));
    assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 1);

    let _ = block_on(device.process_incoming(&indication(replay), &mut []));
    assert_eq!(
        device.nwk_rx_security_stats().replay_rejections,
        1,
        "a committed frame counter must reject the replay"
    );
    assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 1);
}

#[test]
fn provisional_parent_proof_is_persisted_across_reboot() {
    let mut state = commissioned_state();
    state.parent_link_provisional = true;
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    assert!(device.bdb().zdo().nwk().nib().parent_link_provisional);

    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &[0x00, 0x01],
        1,
        true,
    );
    block_on(device.process_incoming_with_security_store(&indication(frame), &mut [], &mut store))
        .unwrap();
    assert!(!store.load().unwrap().unwrap().parent_link_provisional);

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    assert!(!rebooted.bdb().zdo().nwk().nib().parent_link_provisional);
}

#[cfg(feature = "router")]
#[test]
fn failed_pan_transition_snapshot_leaves_the_update_retriable() {
    const NEW_PAN_ID: u16 = 0x4567;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = FailingReplayStore::new();
    store.inner.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    store.replay_calls = 0;
    store.fail_pending_pan_id = Some(NEW_PAN_ID);

    let command = network_update_command(NEW_PAN_ID, 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        &command,
        1,
        true,
    );
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));
    assert_eq!(store.load().unwrap().unwrap().pending_pan_id, None);
    assert_eq!(
        device
            .bdb()
            .zdo()
            .nwk()
            .pending_pan_id_update()
            .map(|pan_id| pan_id.0),
        Some(NEW_PAN_ID),
        "the authenticated update remains staged for an explicit retry"
    );
    assert_eq!(store.replay_calls, 0);
    assert!(
        device.mac().tx_history().is_empty(),
        "the update must not be relayed before the transition is durable"
    );

    store.fail_pending_pan_id = None;
    let retry = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        &command,
        1,
        true,
    );
    block_on(device.process_incoming_with_security_store(&indication(retry), &mut [], &mut store))
        .unwrap();
    assert_eq!(
        store.load().unwrap().unwrap().pending_pan_id,
        Some(NEW_PAN_ID)
    );
    // The NWK floor is a RAM-only authority; only the transition is
    // written.
    assert_eq!(store.replay_calls, 0);
}

#[cfg(feature = "router")]
#[test]
fn persisted_pan_transition_recovers_after_power_cut_before_completion() {
    const NEW_PAN_ID: u16 = 0x4567;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = FailingReplayStore::new();
    store.inner.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    store.replay_calls = 0;
    store.persist_then_fail_pending_pan_id = Some(NEW_PAN_ID);

    let command = network_update_command(NEW_PAN_ID, 1);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        &command,
        2,
        true,
    );
    assert!(matches!(
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        )),
        Err(SecurityStoreError::Hardware)
    ));
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.pending_pan_id, Some(NEW_PAN_ID));
    assert_eq!(persisted.update_id, 1);
    assert!(persisted.update_id_valid);
    assert_eq!(store.replay_calls, 0);
    assert!(
        device.mac().tx_history().is_empty(),
        "a failed transition checkpoint must not leak the relay"
    );

    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .pending_pan_id_update()
            .map(|pan_id| pan_id.0),
        Some(NEW_PAN_ID)
    );
    rebooted.mac_mut().clear_tx_history();
    store.replay_calls = 0;

    let retry = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
        &command,
        2,
        true,
    );
    block_on(rebooted.process_incoming_with_security_store(
        &indication(retry),
        &mut [],
        &mut store,
    ))
    .unwrap();
    // The NWK floor was RAM-only, so the reboot forgot it and the
    // authenticated retry is accepted without any replay append.
    assert_eq!(store.replay_calls, 0);
    // The released relay waits out its broadcast jitter on the schedule.
    block_on(zigbee_mac::PlatformServices::delay_micros(
        rebooted.mac_mut(),
        zigbee_nwk::conflict::MAX_BROADCAST_JITTER_US,
    ));
    block_on(rebooted.bdb.zdo_mut().nwk_mut().process_pending_routing());
    assert!(
        !rebooted.mac().tx_history().is_empty(),
        "the idempotent retry may relay only after the transition is durable"
    );

    block_on(zigbee_mac::PlatformServices::delay_micros(
        rebooted.mac_mut(),
        zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
    ));
    block_on(rebooted.tick_with_security_store(9, &mut [], &mut store)).unwrap();
    assert_eq!(rebooted.pan_id(), NEW_PAN_ID);
    let applied = store.load().unwrap().unwrap();
    assert_eq!(applied.pan_id, NEW_PAN_ID);
    assert_eq!(applied.pending_pan_id, None);
    assert!(!applied.pending_pan_id_broadcast);

    let mut second_reboot = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    block_on(second_reboot.start_or_resume_with_security_store(&mut store)).unwrap();
    assert_eq!(second_reboot.pan_id(), NEW_PAN_ID);
    assert_eq!(
        second_reboot.bdb().zdo().nwk().pending_pan_id_update(),
        None
    );
}

#[test]
fn end_device_persists_a_wrap_aware_network_update_before_replay_and_reboot() {
    const NEW_PAN_ID: u16 = 0x4567;

    let mut state = commissioned_state();
    state.update_id = 0xFF;
    state.update_id_valid = true;
    let mut store = FailingReplayStore::new();
    store.inner.store(&state).unwrap();

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    // NWK replay floors are RAM-only: a failing replay append is never
    // reached and cannot block the update.
    store.fail_replay = true;

    let command = network_update_command(NEW_PAN_ID, 0);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST,
        &command,
        3,
        true,
    );
    block_on(device.process_incoming_with_security_store(&indication(frame), &mut [], &mut store))
        .unwrap();

    // Receipt is authenticated, then the update-id and delayed PAN
    // transition are atomically visible in the state record.
    let persisted = store.load().unwrap().unwrap();
    assert_eq!(persisted.update_id, 0);
    assert!(persisted.update_id_valid);
    assert_eq!(persisted.pan_id, state.pan_id);
    assert_eq!(persisted.pending_pan_id, Some(NEW_PAN_ID));
    assert_eq!(store.replay_calls, 0);
    assert!(
        device.mac().tx_history().is_empty(),
        "an end device does not relay the update",
    );

    // A power cut before the delayed transition restores it. The NWK
    // floor was RAM-only, so the authenticated retry with the same
    // counter is accepted after the reboot without treating the
    // persisted update ID as stale.
    let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
    assert_eq!(rebooted.pan_id(), state.pan_id);
    assert_eq!(rebooted.bdb().zdo().nwk().nib().nwk_update_id(), Some(0),);
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .pending_pan_id_update()
            .map(|pan_id| pan_id.0),
        Some(NEW_PAN_ID),
    );

    store.fail_replay = false;
    let retry = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress::BROADCAST,
        &command,
        3,
        true,
    );
    block_on(rebooted.process_incoming_with_security_store(
        &indication(retry),
        &mut [],
        &mut store,
    ))
    .unwrap();

    block_on(zigbee_mac::PlatformServices::delay_micros(
        rebooted.mac_mut(),
        zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
    ));
    block_on(rebooted.tick_with_security_store(1, &mut [], &mut store)).unwrap();
    assert_eq!(rebooted.pan_id(), NEW_PAN_ID);
    let applied = store.load().unwrap().unwrap();
    assert_eq!(applied.pan_id, NEW_PAN_ID);
    assert_eq!(applied.pending_pan_id, None);
}

#[test]
fn end_device_announces_an_authenticated_local_conflict_before_rejoin() {
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();

    let event = block_on(device.process_incoming_with_security_store(
        &indication(local_address_conflict_frame(4)),
        &mut [],
        &mut store,
    ))
    .unwrap();

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert!(
        store.load().unwrap().unwrap().rejoin_pending,
        "the rejoin intent is durable before the announcement is released",
    );
    let mut replay_count = 0;
    store
        .visit_replay_counters(&mut |_| replay_count += 1)
        .unwrap();
    assert_eq!(replay_count, 0, "incoming NWK replay floors are RAM-only");
    assert_eq!(device.mac().tx_history().len(), 1);
    let (header, _) =
        zigbee_nwk::frames::NwkHeader::parse(device.mac().tx_history()[0].payload.as_slice())
            .expect("the secured conflict status has an NWK header");
    assert_eq!(header.dst_addr, ShortAddress::BROADCAST_RX_ON_WHEN_IDLE);
}

#[cfg(feature = "router")]
#[test]
fn late_rebroadcast_does_not_break_secured_active_ep_or_on_off_responses() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .endpoint(
            1,
            0x0104,
            zigbee_zcl::DeviceId::MAINS_POWER_OUTLET,
            |endpoint| endpoint.cluster_server(zigbee_zcl::ClusterId::ON_OFF),
        )
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();

    // A neighbour has re-secured a broadcast originated by this device:
    // the end-to-end NWK source is our short address, no source IEEE was
    // present in that header, and the auxiliary source names the relay.
    block_on(zigbee_mac::PlatformServices::delay_micros(
        device.mac_mut(),
        zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
    ));
    let rebroadcast = nwk_frame_from(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        NEIGHBOUR_IEEE,
        ShortAddress::BROADCAST,
        &[0xAA],
        0x31,
        true,
    );
    assert!(
        block_on(device.process_incoming(&indication_from(rebroadcast, NEIGHBOUR), &mut [],))
            .is_none()
    );
    assert_eq!(
        device.bdb().zdo().nwk().nib().network_address,
        ShortAddress(OUR_SHORT),
        "the relay security identity must not move the plug's address"
    );
    device.mac_mut().clear_tx_history();

    // Secured Active_EP_req traverses MAC → NWK → APS → ZDO and produces
    // the secured response Zigbee2MQTT waits for during interview.
    let active_ep_request = aps_unicast_payload(
        0,
        0,
        zigbee_zdo::ACTIVE_EP_REQ,
        zigbee_zdo::ZDP_PROFILE_ID,
        0x20,
        &[0x41, OUR_SHORT as u8, (OUR_SHORT >> 8) as u8],
    );
    let active_ep_frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        active_ep_request.as_slice(),
        1,
        true,
    );
    assert!(block_on(device.process_incoming(&indication(active_ep_frame), &mut [])).is_none());
    {
        let response = decrypt_outbound_nwk_payload(
            &device
                .mac()
                .tx_history()
                .last()
                .expect("Active_EP_rsp was transmitted")
                .payload,
        );
        let (aps, consumed) = zigbee_aps::frames::ApsHeader::parse(&response)
            .expect("Active_EP_rsp APS header parses");
        assert_eq!(aps.cluster_id, Some(zigbee_zdo::ACTIVE_EP_RSP));
        assert_eq!(aps.src_endpoint, Some(0));
        assert_eq!(aps.dst_endpoint, Some(0));
        // A Green Power router also lists endpoint 242.
        let endpoints: &[u8] = if cfg!(feature = "green-power") {
            &[1, 242]
        } else {
            &[1]
        };
        let response = &response[consumed..];
        assert_eq!(
            response[..5],
            [
                0x41,
                0x00,
                OUR_SHORT as u8,
                (OUR_SHORT >> 8) as u8,
                endpoints.len() as u8
            ]
        );
        assert_eq!(&response[5..], endpoints);
    }
    device.mac_mut().clear_tx_history();

    // A secured genOnOff.off reaches endpoint 1, changes the actuator, and
    // emits the command-0x0B Success Default Response expected by ZiGate.
    let mut on_off = zigbee_zcl::clusters::on_off::OnOffCluster::new();
    zigbee_zcl::clusters::Cluster::handle_command(
        &mut on_off,
        zigbee_zcl::clusters::on_off::CMD_ON,
        &[],
    )
    .unwrap();
    let zcl_request = zigbee_zcl::frame::ZclFrame::new_cluster_specific(
        0x52,
        zigbee_zcl::clusters::on_off::CMD_OFF,
        zigbee_zcl::ClusterDirection::ClientToServer,
        false,
    );
    let mut zcl_bytes = [0u8; 16];
    let zcl_len = zcl_request.serialize(&mut zcl_bytes).unwrap();
    let on_off_request = aps_unicast_payload(
        1,
        1,
        zigbee_zcl::ClusterId::ON_OFF.0,
        0x0104,
        0x21,
        &zcl_bytes[..zcl_len],
    );
    let on_off_frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        on_off_request.as_slice(),
        2,
        true,
    );
    {
        let mut clusters = [crate::ClusterRef {
            endpoint: 1,
            cluster: &mut on_off,
        }];
        assert!(
            block_on(device.process_incoming(&indication(on_off_frame), &mut clusters)).is_some()
        );
        block_on(device.flush_pending_responses());
    }
    assert!(!on_off.is_on());

    let response = decrypt_outbound_nwk_payload(
        &device
            .mac()
            .tx_history()
            .last()
            .expect("On/Off Default Response was transmitted")
            .payload,
    );
    let (aps, consumed) =
        zigbee_aps::frames::ApsHeader::parse(&response).expect("On/Off APS header parses");
    assert_eq!(aps.cluster_id, Some(zigbee_zcl::ClusterId::ON_OFF.0));
    assert_eq!(aps.src_endpoint, Some(1));
    assert_eq!(aps.dst_endpoint, Some(1));
    let zcl = zigbee_zcl::frame::ZclFrame::parse(&response[consumed..])
        .expect("On/Off Default Response parses");
    assert_eq!(zcl.header.seq_number, 0x52);
    assert_eq!(zcl.header.command_id.0, 0x0B);
    assert_eq!(
        zcl.header.direction(),
        zigbee_zcl::ClusterDirection::ServerToClient
    );
    assert_eq!(zcl.payload.as_slice(), &[0x00, 0x00]);
}

/// The interview's Simple_Desc_req for endpoint 242: a Green Power router
/// answers with its proxy or combo role, any other router has no such endpoint.
#[cfg(feature = "router")]
#[test]
fn simple_desc_for_endpoint_242_describes_the_green_power_role() {
    let mut device = resumed_router();
    device.mac_mut().clear_tx_history();
    let request = aps_unicast_payload(
        0,
        0,
        zigbee_zdo::SIMPLE_DESC_REQ,
        zigbee_zdo::ZDP_PROFILE_ID,
        0x20,
        &[0x42, OUR_SHORT as u8, (OUR_SHORT >> 8) as u8, 242],
    );
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        request.as_slice(),
        1,
        true,
    );
    assert!(block_on(device.process_incoming(&indication(frame), &mut [])).is_none());
    let response = decrypt_outbound_nwk_payload(&device.mac().tx_history().last().unwrap().payload);
    let (aps, consumed) = zigbee_aps::frames::ApsHeader::parse(&response).unwrap();
    assert_eq!(aps.cluster_id, Some(zigbee_zdo::SIMPLE_DESC_RSP));

    // status, length, then endpoint, profile, device, version, clusters.
    let (status, descriptor): (u8, &[u8]) = if cfg!(feature = "green-power-sink") {
        let combo = &[242, 0xE0, 0xA1, 0x66, 0x00, 0, 1, 0x21, 0x00, 1, 0x21, 0x00];
        (0x00, combo)
    } else if cfg!(feature = "green-power") {
        (0x00, &[242, 0xE0, 0xA1, 0x61, 0x00, 0, 0, 1, 0x21, 0x00])
    } else {
        (0x82, &[])
    };
    let response = &response[consumed..];
    assert_eq!(
        response[..5],
        [
            0x42,
            status,
            OUR_SHORT as u8,
            (OUR_SHORT >> 8) as u8,
            descriptor.len() as u8
        ]
    );
    assert_eq!(&response[5..], descriptor);
}

#[cfg(feature = "router")]
#[test]
fn oversized_router_send_is_fragmented_and_reports_its_delivery() {
    let mut device = resumed_router();
    let zcl: [u8; 150] = core::array::from_fn(|index| index as u8);

    block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl))
        .expect("an oversized unicast is accepted for fragmented delivery");
    let history = device.mac().tx_history();
    assert_eq!(history.len(), 1, "only the first window is sent");
    let first = outbound_aps_header(&history[0].payload);
    assert!(first.frame_control.ack_request);
    let ext = first
        .extended_header
        .expect("fragments carry an extended header");
    assert_eq!(ext.fragmentation, zigbee_aps::frames::FRAG_FIRST);
    assert_eq!(
        ext.block_number, 3,
        "the first block carries the block count"
    );
    let counter = first.aps_counter;
    assert!(device.take_fragmented_send_confirm().is_none());

    let mut nwk_counter = 0x100;
    for block in 0..3u8 {
        device.mac_mut().clear_tx_history();
        nwk_counter += 1;
        let ack = fragment_ack_frame(counter, block, 0x01, nwk_counter);
        assert!(block_on(device.process_incoming(&indication(ack), &mut [])).is_none());
        let history = device.mac().tx_history();
        if block < 2 {
            // Processing the ACK sends the next block immediately rather
            // than waiting for maintenance.
            assert_eq!(history.len(), 1, "block {} follows the ACK", block + 1);
            let next = outbound_aps_header(&history[0].payload);
            assert_eq!(next.aps_counter, counter);
            assert_eq!(next.extended_header.unwrap().block_number, block + 1);
            assert!(device.take_fragmented_send_confirm().is_none());
        } else {
            assert!(history.is_empty());
        }
    }

    let confirm = device
        .take_fragmented_send_confirm()
        .expect("the final ACK completes the transaction");
    assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
    assert_eq!(confirm.aps_counter, counter);
    assert!(device.take_fragmented_send_confirm().is_none());
}

#[cfg(feature = "router")]
#[test]
fn unacknowledged_fragmented_send_reports_no_ack_from_maintenance() {
    let mut device = resumed_router();
    let zcl = [0x5A; 150];
    block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl)).unwrap();
    assert_eq!(device.mac().tx_history().len(), 1, "one block at a time");

    // Block 0 and its repeats, then the whole message as often.
    let mut confirm = None;
    for _ in 0..2 * (1 + zigbee_aps::fragment::APSC_MAX_FRAME_RETRIES) {
        assert!(confirm.is_none());
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            zigbee_aps::APS_ACK_WAIT_DURATION_US,
        ));
        block_on(device.run_aps_maintenance());
        confirm = device.take_fragmented_send_confirm();
    }
    assert_eq!(
        confirm
            .expect("maintenance reports the failed transaction")
            .status,
        zigbee_aps::ApsStatus::NoAck
    );
    assert!(!device.aps().fragmented_tx_active());
}

/// Builds without the router feature carry no APS fragmentation: an
/// oversized send is refused instead of being truncated.
#[cfg(not(feature = "router"))]
#[test]
fn oversized_send_without_fragmentation_is_refused() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let zcl = [0x5A; 150];
    assert_eq!(
        block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl)),
        Err(crate::event_loop::SendError::Aps(
            zigbee_aps::ApsStatus::AsduTooLong
        ))
    );
    assert!(device.mac().tx_history().is_empty());
}

/// R22 §3.6.1.9.2: two routers have the same address and one of them moves. Its
/// `Device_annce` names the address it has now, so the others learn it and find
/// no second conflict. One with the old address would claim the address of the
/// other router again; this stack drops it, as it does not name its sender.
#[cfg(feature = "router")]
#[test]
fn a_router_that_moved_does_not_announce_the_address_it_gave_up() {
    use zigbee_nwk::frames::{NetworkStatusCommand, NwkCommandId, NwkFrameType, NwkHeader};

    const OTHER_IEEE: [u8; 8] = [0x33; 8];
    const WITNESS: ShortAddress = ShortAddress(0x4444);
    let old = ShortAddress(OUR_SHORT);
    let router = |address: ShortAddress, ieee| {
        let mut state = commissioned_state();
        state.short_address = address.0;
        state.ieee_address = ieee;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(ieee))
            .device_type(DeviceType::Router)
            .build_router();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        device
    };
    let mut moving = router(old, IEEE_ADDRESS);
    let mut other = router(old, OTHER_IEEE);
    let mut witness = router(WITNESS, [0x44; 8]);
    let nwk = witness.bdb.zdo_mut().nwk_mut();
    nwk.update_neighbor_address(old, OTHER_IEEE);
    let nwk = moving.bdb.zdo_mut().nwk_mut();
    nwk.update_neighbor_address(NEIGHBOUR, NEIGHBOUR_IEEE);

    let [low, high] = old.0.to_le_bytes();
    let conflict = [
        NwkCommandId::NetworkStatus as u8,
        NetworkStatusCommand::ADDRESS_CONFLICT,
        low,
        high,
    ];
    let conflict = nwk_frame_from(
        NwkFrameType::Command,
        NEIGHBOUR,
        NEIGHBOUR_IEEE,
        ShortAddress(0xFFFD),
        &conflict,
        31,
        true,
    );
    block_on(moving.process_incoming(&indication_from(conflict, NEIGHBOUR), &mut []));
    let new = moving.bdb().zdo().nwk().nib().network_address;
    assert_ne!(new, old);

    let announcement = &moving.mac().tx_history().last().unwrap().payload;
    let payload = decrypt_outbound_nwk_payload(announcement);
    let mut identity = [0; 10];
    identity[..2].copy_from_slice(&new.0.to_le_bytes());
    identity[2..].copy_from_slice(&IEEE_ADDRESS);
    assert!(
        payload.windows(10).any(|bytes| bytes == identity),
        "another address is announced: {payload:02x?}"
    );
    let announcement = announcement.as_slice();
    for device in [&mut other, &mut witness] {
        let address = device.bdb().zdo().nwk().nib().network_address;
        let frame = zigbee_mac::MacFrame::from_slice(announcement).unwrap();
        block_on(device.process_incoming(&indication_from(frame, new), &mut []));
        // Time for the jitter of a conflict that was found.
        for _ in 0..3 {
            block_on(zigbee_mac::PlatformServices::delay_micros(
                device.mac_mut(),
                1_000_000,
            ));
            block_on(device.tick(1, &mut []));
        }
        let nwk = device.bdb().zdo().nwk();
        assert_eq!(nwk.nib().network_address, address, "no second conflict");
        assert_eq!(nwk.find_ieee_by_short(new), Some(IEEE_ADDRESS));
        for sent in device.mac().tx_history() {
            let (header, _) = NwkHeader::parse(sent.payload.as_slice()).unwrap();
            let payload = decrypt_outbound_nwk_payload(&sent.payload);
            assert!(
                header.frame_control.frame_type != NwkFrameType::Command as u8
                    || payload[0] != NwkCommandId::NetworkStatus as u8,
                "the announcement is a conflict: {payload:02x?}"
            );
        }
    }
    let known = witness.bdb().zdo().nwk().find_ieee_by_short(old);
    assert_eq!(known, Some(OTHER_IEEE));
}

// Relaying needs the router routing/BTR/source-route tables, which are
// compiled to zero capacity without `zigbee-nwk/router`. Run with
// `cargo test -p zigbee-runtime --features router`.
#[cfg(feature = "router")]
#[test]
fn router_relays_traffic_for_other_devices_and_delivers_its_own_locally() {
    let mut device = resumed_router();
    // The destination must be routable: a one-hop neighbour here. (An
    // unknown destination is never forwarded to the parent as a guess.)
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(NEIGHBOUR, [9u8; 8]);

    // Addressed to another device: authenticated first, then forwarded
    // toward the next hop under freshly applied NWK security.
    let relayed = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        NEIGHBOUR,
        &[0xAA, 0xBB],
        11,
        true,
    );
    assert!(block_on(device.process_incoming(&indication(relayed), &mut [])).is_none());
    {
        let history = device.mac_mut().tx_history();
        assert_eq!(history.len(), 1, "a unicast for another device is relayed");
        let bytes = history[0].payload.as_slice();
        let (header, consumed) =
            zigbee_nwk::frames::NwkHeader::parse(bytes).expect("relayed frame parses");
        assert_eq!(
            header.dst_addr, NEIGHBOUR,
            "relay preserves the destination"
        );
        assert_eq!(
            header.src_addr, COORDINATOR,
            "relay preserves the originator"
        );
        assert_eq!(header.radius, 4, "relay decrements the radius");
        assert!(header.frame_control.security);
        assert!(matches!(
            history[0].dst,
            zigbee_types::MacAddress::Short(_, NEIGHBOUR)
        ));

        // The mutated header is CCM* additional authenticated data, so the
        // relay must re-secure the frame under its own identity instead of
        // forwarding the originator's ciphertext and MIC.
        let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[consumed..])
            .expect("the relay writes its own auxiliary header");
        assert_eq!(aux.source_address, IEEE_ADDRESS);
        assert_ne!(
            aux.frame_counter, 11,
            "the relay allocates its own durable frame counter"
        );
    }
    assert_eq!(
        device.nwk_rx_security_stats().decrypt_successes,
        1,
        "a relayed frame is authenticated before it is forwarded"
    );

    device.mac_mut().clear_tx_history();

    // Addressed to us: delivered upwards, never relayed.
    let local = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &[0xAA, 0xBB],
        12,
        true,
    );
    let _ = block_on(device.process_incoming(&indication(local), &mut []));
    assert!(
        device.mac_mut().tx_history().is_empty(),
        "a frame addressed to us must not be relayed"
    );
    assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 2);
}

// Relaying needs the router routing/BTR/source-route tables, which are
// compiled to zero capacity without `zigbee-nwk/router`. Run with
// `cargo test -p zigbee-runtime --features router`.
#[cfg(feature = "router")]
#[test]
fn router_relays_to_an_announced_neighbour_instead_of_queueing_it() {
    let mut device = resumed_router();
    // A Device_annce only carries the address pair, so the neighbour entry
    // keeps the default `rx_on_when_idle == false`. It is not a child of
    // ours and must not be treated as a sleeping one: nothing drains the
    // indirect queue, so buffering here would blackhole the traffic.
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(NEIGHBOUR, [9u8; 8]);

    let relayed = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        NEIGHBOUR,
        &[0xAA, 0xBB],
        11,
        true,
    );
    assert!(block_on(device.process_incoming(&indication(relayed), &mut [])).is_none());

    assert!(
        !device
            .bdb
            .zdo()
            .nwk()
            .indirect_queue()
            .has_pending(NEIGHBOUR),
        "an announced neighbour must not be parked in an undrainable queue"
    );
    let history = device.mac_mut().tx_history();
    assert_eq!(history.len(), 1, "the frame is relayed directly");
    assert!(matches!(
        history[0].dst,
        zigbee_types::MacAddress::Short(_, NEIGHBOUR)
    ));
}

#[test]
fn router_resume_restarts_router_operation() {
    let device = resumed_router();

    assert_eq!(
        block_on(
            device
                .bdb
                .zdo()
                .nwk()
                .mac()
                .mlme_get(PibAttribute::MacRxOnWhenIdle)
        )
        .unwrap(),
        PibValue::Bool(true),
        "a resumed router must restart MAC router operation"
    );
}

#[test]
fn a_router_that_cannot_start_is_reported_instead_of_half_joined() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();

    // NLME-START-ROUTER refuses a device that is not on a network.
    assert_eq!(
        block_on(device.restore_router_operation()),
        Err(crate::event_loop::StartError::InitFailed),
        "an unsupported router start must not be silently ignored"
    );
    assert!(!device.is_joined());
}

/// R22 §3.6.1.9.3: "If the conflict is detected on a ZigBee end device ...
/// the device shall perform a rejoin to obtain a new address." An end
/// device therefore reports a rejoin rather than picking an address, and
/// keeps the one it has until the rejoin assigns another.
#[test]
fn an_announced_conflict_on_our_own_address_makes_an_end_device_rejoin() {
    let mut device = resumed_device(DeviceType::EndDevice);
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(COORDINATOR, COORDINATOR_IEEE);

    let status = [
        zigbee_nwk::frames::NwkCommandId::NetworkStatus as u8,
        zigbee_nwk::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
        (OUR_SHORT & 0xFF) as u8,
        (OUR_SHORT >> 8) as u8,
    ];
    let event = block_on(device.process_incoming(
        &indication(nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(0xFFFD),
            &status,
            33,
            true,
        )),
        &mut [],
    ));

    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::RejoinRequested)
    ));
    assert_eq!(
        device.bdb().zdo().nwk().nib().network_address.0,
        OUR_SHORT,
        "an end device keeps its address until the rejoin assigns one",
    );
    assert!(
        device.mac().tx_history().is_empty(),
        "an end device never announces another device's conflict",
    );
}

/// R22 §3.6.1.9.3: a Network Status naming this device's own address makes
/// a stochastically addressed router pick a new one, announce it with a
/// `Device_annce`, and persist it — no rejoin, and no leave event.
#[cfg(feature = "router")]
#[test]
fn an_announced_conflict_on_our_own_address_moves_a_router_and_is_persisted() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(NEIGHBOUR, NEIGHBOUR_IEEE);

    let status = [
        zigbee_nwk::frames::NwkCommandId::NetworkStatus as u8,
        zigbee_nwk::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
        (OUR_SHORT & 0xFF) as u8,
        (OUR_SHORT >> 8) as u8,
    ];
    let event = block_on(device.process_incoming(
        &indication_from(
            nwk_frame_from(
                zigbee_nwk::frames::NwkFrameType::Command,
                NEIGHBOUR,
                NEIGHBOUR_IEEE,
                ShortAddress(0xFFFD),
                &status,
                31,
                true,
            ),
            NEIGHBOUR,
        ),
        &mut [],
    ));

    assert!(
        event.is_none(),
        "a router resolves its own conflict without leaving the network",
    );
    let assigned = device.bdb().zdo().nwk().nib().network_address;
    assert_ne!(
        assigned.0, OUR_SHORT,
        "the conflicting address was given up"
    );
    assert!(assigned.0 < 0xFFF8);
    assert!(
        device.is_joined(),
        "resolving an address conflict is not a leave",
    );

    // R22 §3.6.1.9.2 requires a Device_annce (or a route discovery) before
    // anything else is sent under the new address.
    assert!(
        !device.mac().tx_history().is_empty(),
        "the new address is announced",
    );

    // The durable record must follow, or a silent resume would come back
    // on the address that was in conflict.
    device.refresh_security_state(&mut store).unwrap();
    assert_eq!(store.load().unwrap().unwrap().short_address, assigned.0);
}

// Relaying needs the router routing/BTR/source-route tables, which are
// compiled to zero capacity without `zigbee-nwk/router`. Run with
// `cargo test -p zigbee-runtime --features router`.
#[cfg(feature = "router")]
#[test]
fn a_relayed_many_to_one_request_routes_through_the_transmitting_neighbour() {
    use zigbee_nwk::frames::{NwkCommandId, RouteRequest};

    let mut device = resumed_router();

    // R22 §3.6.3.5.2: a many-to-one request from a neighbour whose
    // outgoing cost is unknown is discarded, because the reverse direction
    // of that link has never been demonstrated. The neighbour's Link
    // Status is what establishes it (§3.6.3.4.2), so it comes first — as
    // it does on a real network.
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .update_neighbor_address(NEIGHBOUR, NEIGHBOUR_IEEE);
    let link_status = [
        NwkCommandId::LinkStatus as u8,
        // First and last frame, one entry: our address at incoming cost 1.
        0x61,
        (OUR_SHORT & 0xFF) as u8,
        (OUR_SHORT >> 8) as u8,
        0x01,
    ];
    assert!(
        block_on(device.process_incoming(
            &indication_from(
                nwk_frame_from(
                    zigbee_nwk::frames::NwkFrameType::Command,
                    NEIGHBOUR,
                    NEIGHBOUR_IEEE,
                    ShortAddress(0xFFFC),
                    &link_status,
                    20,
                    true,
                ),
                NEIGHBOUR,
            ),
            &mut []
        ))
        .is_none()
    );
    assert_eq!(
        device
            .bdb
            .zdo()
            .nwk()
            .neighbor_table()
            .find_by_short(NEIGHBOUR)
            .expect("the neighbour is known")
            .outgoing_cost,
        1,
        "the Link Status establishes the reverse link cost",
    );

    // The concentrator (our coordinator) originated this many-to-one
    // request; the NWK header still names it several hops later. The
    // frame reached us from NEIGHBOUR, and that is the only device the
    // route to the concentrator may go through.
    let rreq = RouteRequest {
        command_options: zigbee_nwk::routing::ConcentratorType::LowRam.rreq_options(),
        route_request_id: 3,
        dst_addr: ShortAddress(0xFFFC),
        path_cost: 1,
        dst_ieee: None,
    };
    let mut command = [0u8; 16];
    command[0] = NwkCommandId::RouteRequest as u8;
    let len = 1 + rreq.serialize(&mut command[1..]);
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(0xFFFC),
        &command[..len],
        21,
        true,
    );

    assert!(
        block_on(device.process_incoming(&indication_from(frame, NEIGHBOUR), &mut [])).is_none()
    );

    let entry = device
        .bdb
        .zdo()
        .nwk()
        .routing_table()
        .get_entry(COORDINATOR)
        .expect("the many-to-one route is installed");
    assert_eq!(
        entry.next_hop, NEIGHBOUR,
        "the runtime carries the MAC previous hop into the NWK layer"
    );
    assert!(entry.many_to_one);

    // And the forwarded copy is still the concentrator's own broadcast.
    // The forward is scheduled, not waited for: maintenance passes put it
    // on air after its 2*R[2,128] ms jitter and repeat it twice at the
    // 254 ms retry interval.
    block_on(device.bdb.zdo_mut().nwk_mut().process_pending_routing());
    assert!(device.mac().tx_history().is_empty());
    for _ in 0..3 {
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            256_000,
        ));
        block_on(device.bdb.zdo_mut().nwk_mut().process_pending_routing());
    }
    let history = device.mac_mut().tx_history();
    assert_eq!(
        history.len(),
        3,
        "the request is relayed once and retried twice"
    );
    let (header, consumed) = zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice())
        .expect("the forward parses");
    assert_eq!(header.src_addr, COORDINATOR);
    assert_eq!(header.radius, 4, "the received radius is decremented");
    assert!(header.frame_control.security);
    let (aux, aux_len) =
        zigbee_nwk::security::NwkSecurityHeader::parse(&history[0].payload.as_slice()[consumed..])
            .expect("the forward carries a fresh auxiliary header");
    assert_eq!(aux_len, zigbee_nwk::security::NWK_AUX_HEADER_LEN);
    assert_eq!(
        aux.source_address, IEEE_ADDRESS,
        "NWK security is hop by hop: this relay signs the forward itself"
    );
    assert_ne!(
        aux.frame_counter, 21,
        "and spends its own durable counter, not the concentrator's"
    );
}

/// R22 §2.2.4.1.3 / §2.2.5.1.1.5: an APS *command* frame that requests an
/// acknowledgement is acknowledged, and Tunnel is such a command. The
/// Tunnel path returns early from the receive routine — it forwards the
/// embedded key to the joining child instead of producing a data
/// indication — so the acknowledgement the APS layer queued has to be
/// flushed on that path too. Leaving it in the single pending slot would
/// either drop it or spend it on the APS counter of an unrelated later
/// frame, and the Trust Center would keep retransmitting the tunnelled
/// key through us.
#[test]
#[cfg(feature = "router")]
fn a_tunnelled_key_that_requests_an_ack_is_acknowledged_and_still_forwarded() {
    use zigbee_aps::frames::{
        ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
    };
    use zigbee_aps::security::{ApsSecurityHeader, KEY_ID_KEY_TRANSPORT};
    use zigbee_mac::CapabilityInfo;

    const CHILD_IEEE: [u8; 8] = [0x33; 8];
    const TUNNEL_APS_COUNTER: u8 = 0x37;

    let mut device = resumed_router();

    // The joining child the Trust Center is tunnelling a key to.
    let child = {
        let nwk = device.bdb.zdo_mut().aps_mut().nwk_mut();
        nwk.nib_mut().permit_joining = true;
        nwk.handle_child_association(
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
        .expect("the child associates")
    };

    // The tunnelled payload: an APS-secured, key-transport-keyed command
    // from the Trust Center. Only its header is inspected on this hop —
    // the child owns the decryption — so the ciphertext is opaque here.
    let embedded_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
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
        aps_counter: 0x12,
        extended_header: None,
    };
    let embedded_security = ApsSecurityHeader {
        security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
        frame_counter: 7,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut embedded = [0u8; 64];
    let mut embedded_len = embedded_header.serialize(&mut embedded);
    embedded_len += embedded_security.serialize(&mut embedded[embedded_len..]);
    embedded[embedded_len..embedded_len + 8].copy_from_slice(&[0xAB; 8]);
    embedded_len += 8;

    // The outer Tunnel command, unsecured at the APS layer as R22 requires
    // and asking for an acknowledgement.
    let tunnel_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: true,
            extended_header: false,
        },
        dst_endpoint: None,
        group_address: None,
        cluster_id: None,
        profile_id: None,
        src_endpoint: None,
        aps_counter: TUNNEL_APS_COUNTER,
        extended_header: None,
    };
    let mut aps_frame = [0u8; 96];
    let mut aps_len = tunnel_header.serialize(&mut aps_frame);
    aps_frame[aps_len] = ApsCommandId::Tunnel as u8;
    aps_len += 1;
    aps_frame[aps_len..aps_len + 8].copy_from_slice(&CHILD_IEEE);
    aps_len += 8;
    aps_frame[aps_len..aps_len + embedded_len].copy_from_slice(&embedded[..embedded_len]);
    aps_len += embedded_len;

    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_frame[..aps_len],
        31,
        true,
    );
    device.mac_mut().clear_tx_history();

    assert!(block_on(device.process_incoming(&indication(frame), &mut [])).is_none());

    // The tunnelled key still reaches the sleepy child's indirect queue.
    assert!(
        device.bdb.zdo().nwk().indirect_queue().has_pending(child),
        "the Tunnel must still be forwarded to the joining child"
    );

    // …and the acknowledgement went out. The child's copy is deliberately
    // *not* NWK-secured and is held for its next poll, so the one frame on
    // the air here is the acknowledgement to the Trust Center.
    let history = device.mac_mut().tx_history();
    assert_eq!(
        history.len(),
        1,
        "the Tunnel command must be acknowledged exactly once"
    );
    let bytes = history[0].payload.as_slice();
    let (nwk_header, nwk_consumed) =
        zigbee_nwk::frames::NwkHeader::parse(bytes).expect("the acknowledgement parses");
    assert_eq!(nwk_header.dst_addr, COORDINATOR);
    assert!(nwk_header.frame_control.security);
    let (aux, aux_len) = zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[nwk_consumed..])
        .expect("the acknowledgement is NWK-secured");
    let aad_len = nwk_consumed + aux_len;
    // Zigbee transmits security level 0 but authenticates the real level 5.
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[nwk_consumed] = (aad[nwk_consumed] & !0x07) | 0x05;
    let plaintext = zigbee_nwk::security::NwkSecurity::new()
        .decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &aux)
        .expect("the acknowledgement decrypts under the network key");
    let (ack, _) = ApsHeader::parse(&plaintext).expect("the APS acknowledgement parses");
    assert_eq!(ack.frame_control.frame_type, ApsFrameType::Ack as u8);
    assert!(
        ack.frame_control.ack_format,
        "an APS command is acknowledged in the command format"
    );
    assert_eq!(
        ack.aps_counter, TUNNEL_APS_COUNTER,
        "the acknowledgement echoes the Tunnel's own APS counter"
    );
}

#[test]
fn a_resumed_end_device_listens_between_operations_unless_it_is_sleepy() {
    let (sleepy, _store) = resumed_sleepy_end_device(commissioned_state(), 1_000);

    for (device, rx_on_when_idle) in [
        (resumed_device(DeviceType::EndDevice), true),
        (sleepy, false),
    ] {
        let mac = device.bdb.zdo().nwk().mac();
        assert_eq!(
            block_on(mac.mlme_get(PibAttribute::MacRxOnWhenIdle)).unwrap(),
            PibValue::Bool(rx_on_when_idle)
        );
    }
}

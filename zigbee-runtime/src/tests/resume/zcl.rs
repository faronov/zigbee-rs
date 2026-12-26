//! Attribute reports, group delivery, IAS Zone and Scenes.

use super::*;

/// Due reports larger than one frame are split into several whole-record
/// Report Attributes frames instead of being truncated or dropped.
#[test]
fn wide_reports_split_across_frames() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let store = wide_report_store(&mut device);

    assert!(block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    let history = device.mac().tx_history();
    assert_eq!(history.len(), 2, "four 34-byte records need two frames");
    assert!(history.iter().all(|tx| tx.payload_len <= 127));

    // Everything was sent, so nothing is due until a value changes.
    device.mac_mut().clear_tx_history();
    assert!(!block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    assert!(device.mac().tx_history().is_empty());
}

/// A report that APS never accepted stays pending instead of being marked
/// as reported and lost until the value changes again.
#[test]
fn failed_report_send_keeps_records_pending() {
    let mut device = resumed_device(DeviceType::EndDevice);
    let store = wide_report_store(&mut device);

    device.mac_mut().set_tx_failures(u32::MAX);
    assert!(!block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));

    device.mac_mut().set_tx_failures(0);
    device.mac_mut().clear_tx_history();
    assert!(block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    assert_eq!(device.mac().tx_history().len(), 2);
}

/// Reports follow the node's source bindings: a binding to the Trust
/// Center goes to 0x0000, one to a known device goes to its short
/// address, and a group binding is groupcast.
#[test]
fn reports_go_to_every_bound_destination() {
    use zigbee_aps::binding::BindingEntry;

    let mut device = resumed_device(DeviceType::EndDevice);
    let store = wide_report_store(&mut device);
    let tc = device.bdb().zdo().aps().aib().aps_trust_center_address;
    let peer = [0x42; 8];
    let zdo = device.bdb_mut().zdo_mut();
    zdo.nwk_mut().update_address_map(ShortAddress(0x1234), peer);
    let table = zdo.aps_mut().binding_table_mut();
    for entry in [
        BindingEntry::unicast(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, tc, 1),
        BindingEntry::unicast(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, peer, 3),
        BindingEntry::group(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, 0x4321),
        BindingEntry::unicast(IEEE_ADDRESS, 1, 0x0006, peer, 3),
    ] {
        table.add(entry).unwrap();
    }

    assert!(block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    let mut dsts: heapless::Vec<u16, 8> = heapless::Vec::new();
    for tx in device.mac().tx_history() {
        let (header, _) = zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
        if !dsts.contains(&header.dst_addr.0) {
            dsts.push(header.dst_addr.0).unwrap();
        }
    }
    dsts.sort_unstable();
    assert_eq!(dsts.len(), 3, "destinations: {dsts:?}");
    assert_eq!(dsts[..2], [0x0000, 0x1234]);
    assert!(dsts[2] >= 0xFFF8, "group binding is groupcast");
    assert_eq!(
        device.mac().tx_history().len(),
        6,
        "two frames per destination"
    );
}

/// Every binding of the table is a destination, for reports and for
/// commands such as the Poll Control Check-in.
#[test]
fn a_long_list_of_bindings_is_served_to_the_end() {
    use zigbee_aps::binding::BindingEntry;

    let mut device = resumed_device(DeviceType::EndDevice);
    let store = wide_report_store(&mut device);
    let zdo = device.bdb_mut().zdo_mut();
    for n in 0..7u8 {
        let peer = [0x40 + n; 8];
        zdo.nwk_mut()
            .update_address_map(ShortAddress(0x1000 + u16::from(n)), peer);
        zdo.aps_mut()
            .binding_table_mut()
            .add(BindingEntry::unicast(
                IEEE_ADDRESS,
                1,
                REPORT_TEST_CLUSTER,
                peer,
                1,
            ))
            .unwrap();
    }
    let take_destinations = |device: &mut ZigbeeDevice<MockMac>| -> heapless::Vec<u16, 32> {
        let destinations = device
            .mac()
            .tx_history()
            .iter()
            .map(|tx| {
                let (h, _) = zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
                h.dst_addr.0
            })
            .collect();
        device.mac_mut().clear_tx_history();
        destinations
    };
    let bound = [0x1000, 0x1001, 0x1002, 0x1003, 0x1004, 0x1005, 0x1006];

    assert!(block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    let reports = take_destinations(&mut device);
    assert_eq!(reports.len(), 14, "two frames per destination");
    assert_eq!(reports[..7], bound);
    assert_eq!(reports[7..], bound);

    block_on(device.send_bound_cluster_command(1, REPORT_TEST_CLUSTER, true, 0x00, &[])).unwrap();
    assert_eq!(take_destinations(&mut device)[..], bound);
}

/// A command addressed to a node's IEEE address goes unicast to that node
/// alone, whatever the bindings of its cluster: the Trust Center's address
/// to the coordinator, another node's to its network address, and an
/// address the node does not know nowhere.
#[test]
fn cluster_commands_go_to_the_ieee_address_given() {
    use zigbee_aps::binding::BindingEntry;

    let mut device = resumed_device(DeviceType::EndDevice);
    let tc = device.bdb().zdo().aps().aib().aps_trust_center_address;
    let peer = [0x42; 8];
    let zdo = device.bdb_mut().zdo_mut();
    zdo.nwk_mut().update_address_map(ShortAddress(0x1234), peer);
    zdo.aps_mut()
        .binding_table_mut()
        .add(BindingEntry::unicast(IEEE_ADDRESS, 1, 0x0500, peer, 3))
        .unwrap();
    let dsts = |device: &ZigbeeDevice<MockMac>| -> heapless::Vec<u16, 4> {
        device
            .mac()
            .tx_history()
            .iter()
            .map(|tx| {
                let (h, _) = zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
                h.dst_addr.0
            })
            .collect()
    };

    let send = |device: &mut ZigbeeDevice<MockMac>, ieee: [u8; 8]| {
        block_on(device.send_cluster_command_to(
            u64::from_le_bytes(ieee),
            1,
            1,
            0x0500,
            true,
            0x00,
            &[0x01, 0x00, 0x00, 0x00, 0x00, 0x00],
        ))
    };
    assert!(send(&mut device, tc).is_ok());
    assert_eq!(
        dsts(&device).as_slice(),
        &[0x0000],
        "the CIE, not the binding"
    );
    device
        .bdb_mut()
        .zdo_mut()
        .nwk_mut()
        .mac_mut()
        .clear_tx_history();
    assert!(send(&mut device, peer).is_ok());
    assert_eq!(dsts(&device).as_slice(), &[0x1234]);
    device
        .bdb_mut()
        .zdo_mut()
        .nwk_mut()
        .mac_mut()
        .clear_tx_history();
    assert!(matches!(
        send(&mut device, [0x99; 8]),
        Err(crate::event_loop::SendError::Aps(
            zigbee_aps::ApsStatus::NoShortAddress
        ))
    ));
    assert!(device.mac().tx_history().is_empty());
}

/// Not being joined must not consume due reports.
#[test]
fn reports_are_not_consumed_while_not_joined() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let store = wide_report_store(&mut device);
    assert!(!block_on(device.check_and_send_cluster_reports(
        1,
        REPORT_TEST_CLUSTER,
        &store
    )));
    assert!(device.mac().tx_history().is_empty());
    let mut due = heapless::Vec::new();
    device
        .reporting
        .check_and_collect_dyn(1, REPORT_TEST_CLUSTER, &store, &mut due);
    assert_eq!(due.len(), 4, "every record must still be due");
}

/// A group-addressed frame is delivered to every local endpoint that is a
/// member of the group — and only those — and, being groupcast, elicits
/// no Default Response.
#[test]
fn group_frames_fan_out_to_member_endpoints_without_responses() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::TEMPERATURE_SENSOR, |endpoint| {
            endpoint.cluster_server(crate::ClusterId::IDENTIFY)
        })
        .endpoint(2, 0x0104, crate::DeviceId::THERMOSTAT, |endpoint| {
            endpoint.cluster_server(crate::ClusterId::IDENTIFY)
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    {
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        for (group, endpoint) in [(0x0007, 1), (0x0007, 2), (0x0008, 2)] {
            let confirm = aps.apsme_add_group(&zigbee_aps::apsme::ApsmeAddGroupRequest {
                group_address: group,
                endpoint,
            });
            assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
        }
    }
    let zero = Some(zigbee_zcl::data_types::ZclValue::U16(0));
    let five = Some(zigbee_zcl::data_types::ZclValue::U16(5));

    // Group 0x0008: endpoint 2 only.
    let event =
        block_on(device.process_incoming(&indication(group_identify_frame(0x0008, 1, 1)), &mut []));
    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::CommandReceived { endpoint: 2, .. })
    ));
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), five);
    assert!(device.pending_responses.is_empty());

    // Group 0x0007: both member endpoints.
    device.reset_identify_clusters();
    let _ =
        block_on(device.process_incoming(&indication(group_identify_frame(0x0007, 2, 2)), &mut []));
    assert_eq!(identify_time(&device, 1), five);
    assert_eq!(identify_time(&device, 2), five);
    assert!(device.pending_responses.is_empty());

    // Group 0x0009: no member endpoint, nothing is delivered.
    device.reset_identify_clusters();
    let event =
        block_on(device.process_incoming(&indication(group_identify_frame(0x0009, 3, 3)), &mut []));
    assert!(event.is_none());
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), zero);
    assert!(device.pending_responses.is_empty());
}

/// An accepted unicast APS data frame marks inbound activity for a
/// sleepy application's poll policy; a group frame, an APS
/// acknowledgement and a replayed frame do not.
#[test]
fn only_accepted_unicast_aps_data_marks_inbound_activity() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::TEMPERATURE_SENSOR, |endpoint| {
            endpoint.cluster_server(crate::ClusterId::IDENTIFY)
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let confirm = device.bdb_mut().zdo_mut().aps_mut().apsme_add_group(
        &zigbee_aps::apsme::ApsmeAddGroupRequest {
            group_address: 0x0007,
            endpoint: 1,
        },
    );
    assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
    assert!(!device.power_mut().take_inbound_unicast());

    let _ =
        block_on(device.process_incoming(&indication(group_identify_frame(0x0007, 1, 1)), &mut []));
    assert!(!device.power_mut().take_inbound_unicast(), "group frame");

    // APS data acknowledgement of an unknown transaction.
    let ack = [0x02, 0x01, 0x03, 0x00, 0x04, 0x01, 0x01, 0x33];
    let _ = block_on(device.process_incoming(
        &indication(nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &ack,
            2,
            true,
        )),
        &mut [],
    ));
    assert!(!device.power_mut().take_inbound_unicast(), "APS ACK");

    let identify = || {
        cluster_command_frame_from(
            (COORDINATOR, COORDINATOR_IEEE),
            1,
            crate::ClusterId::IDENTIFY.0,
            0x01, // Identify Query
            &[],
            0x44,
        )
    };
    let _ = block_on(device.process_incoming(&indication(identify()), &mut []));
    assert!(device.power_mut().take_inbound_unicast(), "unicast request");
    assert!(!device.power_mut().take_inbound_unicast(), "taken once");
    // The same frame again is a NWK replay.
    let _ = block_on(device.process_incoming(&indication(identify()), &mut []));
    assert!(!device.power_mut().take_inbound_unicast(), "replay");
}

/// A Zone Enroll Response enrolls the IAS Zone only when it comes from
/// the CIE written to `IAS_CIE_Address` (ZCL r8 §8.2.2.3.1).
#[test]
fn ias_zone_enrolls_only_on_a_response_from_its_cie() {
    use zigbee_zcl::clusters::ias_zone::{
        CMD_ZONE_ENROLL_RESPONSE, IasZoneCluster, ZONE_TYPE_CONTACT_SWITCH,
    };

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::IAS_ZONE, |endpoint| {
            endpoint.cluster_server(crate::ClusterId::IAS_ZONE)
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let mut zone = IasZoneCluster::new(ZONE_TYPE_CONTACT_SWITCH);
    zone.set_cie_address(u64::from_le_bytes(COORDINATOR_IEEE));
    let enroll = |device: &mut ZigbeeDevice<MockMac>,
                  zone: &mut IasZoneCluster,
                  source: (ShortAddress, [u8; 8]),
                  counter: u8| {
        let mut clusters = [crate::ClusterRef {
            endpoint: 1,
            cluster: zone,
        }];
        let frame = cluster_command_frame_from(
            source,
            1,
            crate::ClusterId::IAS_ZONE.0,
            CMD_ZONE_ENROLL_RESPONSE.0,
            &[0x00, 0x07], // Success, ZoneID 7
            counter,
        );
        block_on(device.process_incoming(&indication(frame), &mut clusters));
    };

    // Another node of the network is not the CIE.
    enroll(&mut device, &mut zone, (ShortAddress(0x2345), [0x77; 8]), 1);
    assert!(!zone.is_enrolled(), "only the CIE may enroll the zone");

    enroll(&mut device, &mut zone, (COORDINATOR, COORDINATOR_IEEE), 2);
    assert!(zone.is_enrolled());
    assert_eq!(zone.get_zone_id(), 7);
}

/// A ZCL frame to IAS Zone endpoint 1 from the coordinator's endpoint
/// `src_ep`; `zcl_fc` 0x00 is a global, 0x01 a cluster-specific command
/// (client to server).
fn ias_frame_from(
    src_ep: u8,
    zcl_fc: u8,
    command: u8,
    args: &[u8],
    counter: u8,
) -> zigbee_mac::MacFrame {
    let mut payload: heapless::Vec<u8, 40> = heapless::Vec::new();
    let [cluster_lo, cluster_hi] = crate::ClusterId::IAS_ZONE.0.to_le_bytes();
    payload
        .extend_from_slice(&[
            0x00, 1, cluster_lo, cluster_hi, 0x04, 0x01, src_ep, counter, zcl_fc, counter, command,
        ])
        .unwrap();
    payload.extend_from_slice(args).unwrap();
    nwk_frame_from(
        zigbee_nwk::frames::NwkFrameType::Data,
        COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(OUR_SHORT),
        &payload,
        u32::from(counter),
        true,
    )
}

/// ZCL r8 §8.2.2.2.3: the zone keeps its CIE, ZoneID and ZoneState across
/// a cold restart without a new write or enroll response, on the network
/// it enrolled in only; a Leave forgets it; the CIE's endpoint (here 2,
/// not the usual 1) is learnt from its write and kept; a replaced CIE
/// un-enrolls the zone.
#[test]
fn ias_zone_enrolment_survives_a_restart_and_is_forgotten_on_leave() {
    use crate::ias_zone_store::IasZonePersistence;
    use crate::settings_journal::RamSettingsStore;
    use zigbee_zcl::clusters::Cluster;
    use zigbee_zcl::clusters::ias_zone::{
        ATTR_IAS_CIE_ADDRESS, CMD_ZONE_ENROLL_RESPONSE, IasZoneCluster, ZONE_TYPE_FIRE_SENSOR,
    };

    const CIE_EP: u8 = 2;
    let cie = u64::from_le_bytes(COORDINATOR_IEEE);
    let boot = |security: &mut RamSecurityStateStore| {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::IAS_ZONE, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::IAS_ZONE)
            })
            .build();
        let resumed = security
            .load()
            .unwrap()
            .filter(|state| state.commissioned)
            .map(|state| state.extended_pan_id);
        block_on(device.start_or_resume_with_security_store(security)).unwrap();
        (device, resumed)
    };
    let receive = |device: &mut ZigbeeDevice<MockMac>,
                   zone: &mut IasZoneCluster,
                   persistence: &mut IasZonePersistence<RamSettingsStore>,
                   frame| {
        let mut clusters = [crate::ClusterRef {
            endpoint: 1,
            cluster: zone,
        }];
        let event = block_on(device.process_incoming(&indication(frame), &mut clusters));
        persistence.observe(device, &event.expect("an event"), &mut [(1, zone)]);
    };
    let mut write_cie = [0x10, 0x00, 0xF0, 0, 0, 0, 0, 0, 0, 0, 0];
    write_cie[3..].copy_from_slice(&cie.to_le_bytes());

    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_state()).unwrap();
    let (mut device, resumed) = boot(&mut security);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(RamSettingsStore::new());
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));

    // The CIE writes its address from endpoint 2 and enrolls the zone.
    receive(
        &mut device,
        &mut zone,
        &mut persistence,
        ias_frame_from(CIE_EP, 0x00, 0x02, &write_cie, 1),
    );
    assert_eq!(zone.get_cie_address(), cie);
    assert_eq!(zone.cie_endpoint(), Some(CIE_EP));
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    receive(
        &mut device,
        &mut zone,
        &mut persistence,
        ias_frame_from(CIE_EP, 0x01, CMD_ZONE_ENROLL_RESPONSE.0, &[0x00, 0x17], 2),
    );
    assert!(zone.is_enrolled());
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    assert_eq!(persistence.store_mut().writes(), 2);

    // Cold restart: enrolled again from flash, nothing rewritten.
    let store = core::mem::take(persistence.store_mut());
    let (rebooted, resumed) = boot(&mut security);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(store);
    assert_eq!(
        persistence.restore(&rebooted, resumed, &mut [(1, &mut zone)]),
        Ok(1)
    );
    assert!(zone.is_enrolled());
    assert_eq!(zone.get_zone_id(), 0x17);
    assert!(zone.is_from_cie(cie));
    assert_eq!(zone.cie_endpoint(), Some(CIE_EP));
    assert_eq!(
        persistence.sync(&rebooted, &mut [(1, &mut zone)]),
        Ok(false)
    );
    assert_eq!(persistence.store_mut().writes(), 2);

    // Not a resumed network (a fresh join to the same extended PAN ID):
    // nothing is applied, and the stale record is replaced.
    let store = core::mem::take(persistence.store_mut());
    let (fresh, _) = boot(&mut security);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(store);
    assert_eq!(
        persistence.restore(&fresh, None, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert!(!zone.is_enrolled());
    assert_eq!(persistence.sync(&fresh, &mut [(1, &mut zone)]), Ok(true));
    assert_eq!(persistence.store_mut().writes(), 3);

    // Enrolled again; then the node leaves: the enrolment is forgotten in
    // RAM and in flash.
    let mut store = core::mem::take(persistence.store_mut());
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    zone.attributes_mut()
        .set(
            ATTR_IAS_CIE_ADDRESS,
            zigbee_zcl::data_types::ZclValue::IeeeAddr(cie),
        )
        .unwrap();
    zone.handle_enroll_response_from(cie, &[0x00, 0x17])
        .unwrap();
    let mut persistence = IasZonePersistence::new(core::mem::take(&mut store));
    let (mut device, resumed) = boot(&mut security);
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    block_on(device.factory_reset_with_security_store(&mut security)).unwrap();
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    assert!(!zone.is_enrolled());
    assert_eq!(zone.get_cie_address(), 0);
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    let store = core::mem::take(persistence.store_mut());
    security.store(&commissioned_state()).unwrap();
    let (rebooted, resumed) = boot(&mut security);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(store);
    assert_eq!(
        persistence.restore(&rebooted, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert!(!zone.is_enrolled());
}

/// A replaced CIE (another `IAS_CIE_Address` written) un-enrolls the zone
/// and the change is persisted; a record of another network is never
/// applied; a node with more zones than one record holds is refused.
#[test]
fn ias_zone_persistence_follows_a_cie_replacement() {
    use crate::ias_zone_store::{IasZonePersistence, IasZoneStoreError, MAX_PERSISTED_IAS_ZONES};
    use crate::settings_journal::RamSettingsStore;
    use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, ZONE_TYPE_CO_SENSOR};

    let cie = u64::from_le_bytes(COORDINATOR_IEEE);
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_state()).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    block_on(device.start_or_resume_with_security_store(&mut security)).unwrap();
    let resumed = Some(commissioned_state().extended_pan_id);

    let mut zone = IasZoneCluster::new(ZONE_TYPE_CO_SENSOR);
    zone.set_cie_address(cie);
    zone.handle_enroll_response_from(cie, &[0x00, 3]).unwrap();
    let mut persistence = IasZonePersistence::new(RamSettingsStore::new());
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(4, &mut zone)]),
        Ok(0)
    );
    assert_eq!(persistence.sync(&device, &mut [(4, &mut zone)]), Ok(true));
    zone.set_cie_address(cie ^ 1);
    assert!(!zone.is_enrolled());
    assert_eq!(persistence.sync(&device, &mut [(4, &mut zone)]), Ok(true));
    let mut rebooted = IasZoneCluster::new(ZONE_TYPE_CO_SENSOR);
    let store = core::mem::take(persistence.store_mut());
    let mut persistence = IasZonePersistence::new(store);
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(4, &mut rebooted)]),
        Ok(1)
    );
    assert_eq!(rebooted.get_cie_address(), cie ^ 1);
    assert!(!rebooted.is_enrolled());

    // Another network's record is not applied.
    let store = core::mem::take(persistence.store_mut());
    let mut persistence = IasZonePersistence::new(store);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_CO_SENSOR);
    assert_eq!(
        persistence.restore(&device, Some([2; 8]), &mut [(4, &mut zone)]),
        Ok(0)
    );
    assert_eq!(zone.get_cie_address(), 0);

    // Too many zones for one record.
    let mut zones: [IasZoneCluster; MAX_PERSISTED_IAS_ZONES + 1] =
        core::array::from_fn(|_| IasZoneCluster::new(ZONE_TYPE_CO_SENSOR));
    let mut slots: heapless::Vec<(u8, &mut IasZoneCluster), 8> = zones
        .iter_mut()
        .enumerate()
        .map(|(i, zone)| (i as u8 + 1, zone))
        .collect();
    assert_eq!(
        persistence.restore(&device, resumed, &mut slots),
        Err(IasZoneStoreError::TooManyZones)
    );
}

/// A settings store holding the enrolment of zone 1 (ZoneID 0x17, CIE
/// endpoint 2) made on `commissioned_state()`'s network.
fn stored_ias_enrolment() -> crate::settings_journal::RamSettingsStore {
    use crate::ias_zone_store::IasZonePersistence;
    use crate::settings_journal::RamSettingsStore;
    use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, ZONE_TYPE_FIRE_SENSOR};

    let cie = u64::from_le_bytes(COORDINATOR_IEEE);
    let device = resumed_device(DeviceType::EndDevice);
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    zone.set_cie_address(cie);
    zone.set_cie_endpoint(2);
    zone.handle_enroll_response_from(cie, &[0x00, 0x17])
        .unwrap();
    let mut persistence = IasZonePersistence::new(RamSettingsStore::new());
    let resumed = Some(commissioned_state().extended_pan_id);
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    assert_eq!(persistence.store_mut().writes(), 1);
    core::mem::take(persistence.store_mut())
}

/// A node rebooted into a pending secure rejoin: the stack holds the
/// resumed network's credentials but is not joined, and the extended PAN
/// ID the stack resumed.
fn rejoin_pending_boot() -> (ZigbeeDevice<MockMac>, Option<zigbee_types::IeeeAddress>) {
    let mut state = commissioned_state();
    state.rejoin_pending = true;
    let mut security = RamSecurityStateStore::new();
    security.store(&state).unwrap();
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    assert!(device.restore_security_state(&mut security).unwrap());
    assert!(device.secure_rejoin_pending());
    assert!(!device.is_joined());
    (device, Some(state.extended_pan_id))
}

/// A node that boots into a pending secure rejoin keeps its stored IAS
/// enrolment untouched while it is not joined, and gets it back when the
/// rejoin to the same network succeeds, without rewriting the record.
#[test]
fn ias_zone_enrolment_waits_for_a_pending_secure_rejoin() {
    use crate::ias_zone_store::IasZonePersistence;
    use crate::settings_journal::SettingsStore;
    use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, ZONE_TYPE_FIRE_SENSOR};

    let mut store = stored_ias_enrolment();
    let stored = store.load().unwrap();
    let (mut device, resumed) = rejoin_pending_boot();
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(store);
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert!(persistence.restore_pending());
    assert!(!zone.is_enrolled());

    // Rejoin attempts fail for a while: the record is never replaced.
    for _ in 0..3 {
        assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    }
    assert!(persistence.restore_pending());
    assert_eq!(persistence.store_mut().writes(), 1);
    assert_eq!(persistence.store_mut().load().unwrap(), stored);

    // The rejoin to the same network succeeds: enrolled again, record kept.
    device.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert!(device.is_joined());
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    assert!(!persistence.restore_pending());
    assert!(zone.is_enrolled());
    assert_eq!(zone.get_zone_id(), 0x17);
    assert!(zone.is_from_cie(u64::from_le_bytes(COORDINATOR_IEEE)));
    assert_eq!(zone.cie_endpoint(), Some(2));
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    assert_eq!(persistence.store_mut().writes(), 1);
    assert_eq!(persistence.store_mut().load().unwrap(), stored);
}

/// A node that boots into a pending secure rejoin but ends up on another
/// network (its NIB extended PAN ID replaced) drops the pending record:
/// it is not applied, then or on a later return to the old network.
#[test]
fn ias_zone_pending_enrolment_is_dropped_on_another_network() {
    use crate::ias_zone_store::{IAS_ZONE_RECORD_FORMAT, IasZonePersistence};
    use crate::settings_journal::SettingsStore;
    use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, ZONE_TYPE_FIRE_SENSOR};

    let (mut device, resumed) = rejoin_pending_boot();
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(stored_ias_enrolment());
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert!(persistence.restore_pending());

    device.bdb.zdo_mut().nwk_mut().nib_mut().extended_pan_id = [2; 8];
    device.bdb.zdo_mut().nwk_mut().set_joined(true);
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    assert!(!persistence.restore_pending());
    assert!(!zone.is_enrolled());
    assert_eq!(zone.get_cie_address(), 0);
    let record = persistence.store_mut().load().unwrap().unwrap();
    assert_eq!(record.as_slice(), &[IAS_ZONE_RECORD_FORMAT]);

    // Back on the old network's extended PAN ID: nothing comes back.
    device.bdb.zdo_mut().nwk_mut().nib_mut().extended_pan_id = resumed.unwrap();
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    assert!(!zone.is_enrolled());
    assert_eq!(persistence.store_mut().writes(), 2);
}

/// A Leave while the rejoin is pending drops the pending record and
/// erases the stored enrolment.
#[test]
fn ias_zone_pending_enrolment_is_dropped_on_leave() {
    use crate::ias_zone_store::{IAS_ZONE_RECORD_FORMAT, IasZonePersistence};
    use crate::settings_journal::SettingsStore;
    use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, ZONE_TYPE_FIRE_SENSOR};

    let (mut device, resumed) = rejoin_pending_boot();
    let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
    let mut persistence = IasZonePersistence::new(stored_ias_enrolment());
    assert_eq!(
        persistence.restore(&device, resumed, &mut [(1, &mut zone)]),
        Ok(0)
    );
    assert!(persistence.restore_pending());
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));

    block_on(device.leave()).unwrap();
    assert!(!device.bdb.is_on_network());
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(true));
    assert!(!persistence.restore_pending());
    assert!(!zone.is_enrolled());
    let record = persistence.store_mut().load().unwrap().unwrap();
    assert_eq!(record.as_slice(), &[IAS_ZONE_RECORD_FORMAT]);
    assert_eq!(persistence.sync(&device, &mut [(1, &mut zone)]), Ok(false));
    assert_eq!(persistence.store_mut().writes(), 2);
}

/// Store Scene captures the endpoint's On/Off state and Recall Scene
/// restores it, for a group the endpoint joined over ZCL; a group the
/// endpoint is not a member of is refused (ZCL r8 §3.7.2.4).
#[test]
#[cfg(feature = "groups")]
fn scenes_store_and_recall_the_endpoint_state_for_member_groups() {
    use zigbee_zcl::clusters::Cluster;
    use zigbee_zcl::clusters::groups::{CMD_ADD_GROUP, GroupsCluster};
    use zigbee_zcl::clusters::on_off::{ATTR_ON_OFF, CMD_OFF, CMD_ON, OnOffCluster};
    use zigbee_zcl::clusters::scenes::{CMD_RECALL_SCENE, CMD_STORE_SCENE, ScenesCluster};
    use zigbee_zcl::data_types::ZclValue;

    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
            endpoint
                .cluster_server(crate::ClusterId::IDENTIFY)
                .cluster_server(crate::ClusterId::GROUPS)
                .cluster_server(crate::ClusterId::SCENES)
                .cluster_server(crate::ClusterId::ON_OFF)
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let mut groups = GroupsCluster::new();
    let mut scenes = ScenesCluster::new();
    let mut on_off = OnOffCluster::new();
    let mut counter = 1u8;
    let mut send = |device: &mut ZigbeeDevice<MockMac>,
                    groups: &mut GroupsCluster,
                    scenes: &mut ScenesCluster,
                    on_off: &mut OnOffCluster,
                    cluster: u16,
                    command: u8,
                    args: &[u8]| {
        let mut clusters = [
            crate::ClusterRef {
                endpoint: 1,
                cluster: groups,
            },
            crate::ClusterRef {
                endpoint: 1,
                cluster: scenes,
            },
            crate::ClusterRef {
                endpoint: 1,
                cluster: on_off,
            },
        ];
        let frame = if cluster == crate::ClusterId::GROUPS.0 {
            groups_command_frame(1, command, Some(0x0010), counter, u32::from(counter))
        } else {
            cluster_command_frame(1, cluster, command, args, counter)
        };
        counter += 1;
        block_on(device.process_incoming(&indication(frame), &mut clusters));
    };
    let on = |cluster: &OnOffCluster| cluster.attributes().get(ATTR_ON_OFF).cloned();
    let scenes_id = crate::ClusterId::SCENES.0;
    let on_off_id = crate::ClusterId::ON_OFF.0;

    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        crate::ClusterId::GROUPS.0,
        CMD_ADD_GROUP.0,
        &[],
    );
    assert_eq!(device.bdb.zdo().aps().group_member_endpoints(0x0010), &[1]);

    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        on_off_id,
        CMD_ON.0,
        &[],
    );
    assert_eq!(on(&on_off), Some(ZclValue::Bool(true)));
    // Store scene 3 of group 0x0010 while on.
    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        scenes_id,
        CMD_STORE_SCENE.0,
        &[0x10, 0x00, 0x03],
    );
    assert_eq!(scenes.scene_count(), 1);

    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        on_off_id,
        CMD_OFF.0,
        &[],
    );
    assert_eq!(on(&on_off), Some(ZclValue::Bool(false)));
    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        scenes_id,
        CMD_RECALL_SCENE.0,
        &[0x10, 0x00, 0x03],
    );
    assert_eq!(
        on(&on_off),
        Some(ZclValue::Bool(true)),
        "Recall Scene restores the stored On/Off state"
    );

    // Group 0x0011 has no member endpoint here: nothing is stored.
    send(
        &mut device,
        &mut groups,
        &mut scenes,
        &mut on_off,
        scenes_id,
        CMD_STORE_SCENE.0,
        &[0x11, 0x00, 0x04],
    );
    assert_eq!(scenes.scene_count(), 1);
}

/// End to end: Add Group received over ZCL puts the endpoint into the
/// APS group table, so APS stops dropping that group and the runtime
/// fans the frame out to the member endpoint only; Remove Group and
/// Remove All Groups take it out again.
#[test]
#[cfg(feature = "groups")]
fn zcl_group_membership_drives_aps_group_delivery() {
    use zigbee_zcl::clusters::groups::{
        CMD_ADD_GROUP, CMD_REMOVE_ALL_GROUPS, CMD_REMOVE_GROUP, GroupsCluster,
    };
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
            endpoint
                .cluster_server(crate::ClusterId::IDENTIFY)
                .cluster_server(crate::ClusterId::GROUPS)
        })
        .endpoint(2, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
            endpoint
                .cluster_server(crate::ClusterId::IDENTIFY)
                .cluster_server(crate::ClusterId::GROUPS)
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    let mut groups_1 = GroupsCluster::new();
    let mut groups_2 = GroupsCluster::new();
    let zero = Some(zigbee_zcl::data_types::ZclValue::U16(0));
    let five = Some(zigbee_zcl::data_types::ZclValue::U16(5));
    let mut counter = 1u8;
    let mut send = |device: &mut ZigbeeDevice<MockMac>,
                    groups_1: &mut GroupsCluster,
                    groups_2: &mut GroupsCluster,
                    frame: &dyn Fn(u8) -> zigbee_mac::MacFrame| {
        let mut clusters = [
            crate::ClusterRef {
                endpoint: 1,
                cluster: groups_1,
            },
            crate::ClusterRef {
                endpoint: 2,
                cluster: groups_2,
            },
        ];
        let frame = frame(counter);
        counter += 1;
        block_on(device.process_incoming(&indication(frame), &mut clusters))
    };

    // Before any Add Group, APS has no member endpoint: dropped.
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        group_identify_frame(0x0010, n, u32::from(n))
    });
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), zero);

    // Add Group 0x0010 on endpoint 2 via ZCL.
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        groups_command_frame(2, CMD_ADD_GROUP.0, Some(0x0010), n, u32::from(n))
    });
    assert_eq!(
        device.bdb.zdo().aps().group_member_endpoints(0x0010),
        &[2],
        "a successful Add Group populates the APS group table"
    );

    // Group 0x0010 reaches endpoint 2 only.
    device.reset_identify_clusters();
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        group_identify_frame(0x0010, n, u32::from(n))
    });
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), five);

    // A group no endpoint belongs to is dropped.
    device.reset_identify_clusters();
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        group_identify_frame(0x0011, n, u32::from(n))
    });
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), zero);

    // Remove Group: the group is dropped again.
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        groups_command_frame(2, CMD_REMOVE_GROUP.0, Some(0x0010), n, u32::from(n))
    });
    assert!(
        device
            .bdb
            .zdo()
            .aps()
            .group_member_endpoints(0x0010)
            .is_empty()
    );
    device.reset_identify_clusters();
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        group_identify_frame(0x0010, n, u32::from(n))
    });
    assert_eq!(identify_time(&device, 2), zero);

    // Remove All Groups on endpoint 1 leaves endpoint 2 a member.
    for endpoint in [1, 2] {
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            groups_command_frame(endpoint, CMD_ADD_GROUP.0, Some(0x0020), n, u32::from(n))
        });
    }
    assert_eq!(
        device.bdb.zdo().aps().group_member_endpoints(0x0020),
        &[1, 2]
    );
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        groups_command_frame(1, CMD_REMOVE_ALL_GROUPS.0, None, n, u32::from(n))
    });
    assert_eq!(device.bdb.zdo().aps().group_member_endpoints(0x0020), &[2]);
    device.reset_identify_clusters();
    send(&mut device, &mut groups_1, &mut groups_2, &|n| {
        group_identify_frame(0x0020, n, u32::from(n))
    });
    assert_eq!(identify_time(&device, 1), zero);
    assert_eq!(identify_time(&device, 2), five);
}

/// Without the `groups` feature nothing would mirror Groups-cluster
/// membership into the APS group table, so a Groups server is refused
/// rather than advertised and silently never receiving a groupcast.
#[test]
#[cfg(not(feature = "groups"))]
fn groups_and_scenes_servers_are_refused_without_the_groups_feature() {
    let device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
            endpoint
                .cluster_server(crate::ClusterId::IDENTIFY)
                .cluster_server(crate::ClusterId::GROUPS)
                .cluster_server(crate::ClusterId::SCENES)
        })
        .build();
    let servers = &device.endpoints[0].server_clusters;
    assert!(servers.contains(&crate::ClusterId::IDENTIFY));
    assert!(!servers.contains(&crate::ClusterId::GROUPS));
    assert!(!servers.contains(&crate::ClusterId::SCENES));
}

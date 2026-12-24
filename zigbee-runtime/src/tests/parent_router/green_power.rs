//! Green Power proxy, TempMaster and combo paths.

use super::*;

/// GP TempMaster end to end (`green-power-bidirectional`): the sink's GP
/// Response appoints this router TempMaster for a bidirectional GPD
/// (zigpy sends a Commissioning Reply this way); the GPD's next rxAfterTx
/// Commissioning GPDF triggers the queued GPDF, transmitted with timed
/// TX gpTxOffset (20 ms) after the end of the received frame, once.
#[cfg(feature = "green-power-bidirectional")]
#[test]
fn gp_tempmaster_answers_rx_after_tx_at_the_tx_offset() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};
    use zigbee_gp::cluster::{Response, client_cmd};
    use zigbee_gp::types::GpdId;

    const SRC: u32 = 0x1234_5678;
    // Commissioning Reply options: none of PAN ID / key / ... present.
    const REPLY: [u8; 1] = [0x00];
    // Unprotected Data GPDF, NWK FC extension, rxAfterTx, SrcID,
    // Commissioning (0xE0): device 0x02, options RxOnCapability.
    const COMMISSIONING: [u8; 9] = [0x8C, 0x40, 0x78, 0x56, 0x34, 0x12, 0xE0, 0x02, 0x02];
    const RX_END_US: u32 = 4_000_000;

    // One sink for the whole test: its NWK frame counter must advance.
    let mut sink = centralized_coordinator();
    let mut gp_response = |temp_master: u16| {
        let channel = 15;
        let response = Response {
            gpd_id: GpdId::SrcId(SRC),
            transmit_on_endpoint_match: false,
            temp_master_short: temp_master,
            temp_master_tx_channel: channel - 11,
            command_id: 0xF0,
            payload: &REPLY,
        };
        let mut zcl = [0u8; 64];
        zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
        let len = 3 + response.encode(&mut zcl[3..]).unwrap();
        block_on(
            sink.bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Short,
                    dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint: 242,
                    payload: &zcl[..len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                sink.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        }
    };
    // A joined router's NIB carries the channel of its PIB.
    let joined_router = || {
        let mut router = centralized_router();
        router.bdb.zdo_mut().nwk_mut().nib_mut().logical_channel = 15;
        router
    };
    let gpdf = |mac_seq: u8| McpsDataIndication {
        src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        lqi: 180,
        payload: MacFrame::from_slice(&COMMISSIONING)
            .unwrap()
            .with_mac_sequence(mac_seq)
            .with_rx_end_us(RX_END_US),
        security_use: false,
    };

    // Without timed TX the proxy is unidirectional: the Response is
    // refused and nothing is sent into the window.
    let mut router = joined_router();
    router.mac_mut().set_time_micros(RX_END_US + 900);
    let response = gp_response(ROUTER.0);
    assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
    assert!(block_on(router.process_incoming(&gpdf(1), &mut [])).is_none());
    assert!(!router.gp_proxy().bidirectional());

    let mut router = joined_router();
    router.mac_mut().set_timed_tx(true);
    router.mac_mut().set_time_micros(RX_END_US + 900);
    // A Response appointing another proxy queues nothing.
    let other = gp_response(0x5B1C);
    assert!(block_on(router.process_incoming(&other, &mut [])).is_none());
    assert!(block_on(router.process_incoming(&gpdf(1), &mut [])).is_none());
    assert!(router.mac().timed_tx_history().is_empty());

    let response = gp_response(ROUTER.0);
    assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
    assert!(router.gp_proxy().bidirectional());
    router.mac_mut().set_time_micros(RX_END_US + 900);
    assert!(block_on(router.process_incoming(&gpdf(2), &mut [])).is_none());
    let sent = router.mac().timed_tx_history();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].at_us, RX_END_US + 20_000);
    // MAC: data, short broadcast destination, no source, no ACK request.
    assert_eq!(&sent[0].frame[..2], &[0x01, 0x08]);
    assert_eq!(&sent[0].frame[3..7], &[0xFF; 4]);
    let reply = zigbee_gp::frame::parse(&sent[0].frame[7..], sent[0].frame[2], None).unwrap();
    assert!(reply.header.to_gpd);
    assert!(!reply.header.rx_after_tx);
    assert_eq!(reply.header.gpd_id, Some(GpdId::SrcId(SRC)));
    assert_eq!(reply.clear_command_id(), Some(0xF0));
    assert_eq!(&sent[0].frame[sent[0].frame.len() - REPLY.len()..], &REPLY);

    // The queued GPDF is sent once; the next window gets nothing.
    router.mac_mut().set_time_micros(RX_END_US + 900);
    assert!(block_on(router.process_incoming(&gpdf(3), &mut [])).is_none());
    assert_eq!(router.mac().timed_tx_history().len(), 1);

    // A missed instant is reported by the MAC and not retried.
    let response = gp_response(ROUTER.0);
    assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
    router.mac_mut().set_timed_tx(false);
    router.mac_mut().set_time_micros(RX_END_US + 900);
    assert!(block_on(router.process_incoming(&gpdf(4), &mut [])).is_none());
    assert_eq!(router.mac().timed_tx_history().len(), 1);
}

/// GP Channel Configuration delivery off the operational channel
/// (`green-power-full-proxy`, GP 1.1 A.3.9.1 step 8): the TempMaster
/// tunes the radio to the GPD's transmit channel, answers its Channel
/// Request there and returns to the operational channel.
#[cfg(feature = "green-power-full-proxy")]
#[test]
fn gp_tempmaster_delivers_channel_configuration_on_the_transmit_channel() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};
    use zigbee_gp::cluster::{Response, client_cmd};
    use zigbee_gp::types::GpdId;
    use zigbee_mac::{PibAttribute, PibValue};

    const OPERATIONAL: u8 = 15;
    const TRANSMIT: u8 = 20;
    // Basic Channel Configuration: operational channel 15.
    const CONFIGURATION: [u8; 1] = [0x10 | (OPERATIONAL - 11)];
    // Maintenance GPDF without extension: Channel Request (0xE3).
    const CHANNEL_REQUEST: [u8; 3] = [0x0D, 0xE3, 0x99];
    const RX_END_US: u32 = 4_000_000;

    let mut sink = centralized_coordinator();
    let response = Response {
        gpd_id: GpdId::SrcId(0),
        transmit_on_endpoint_match: false,
        temp_master_short: ROUTER.0,
        temp_master_tx_channel: TRANSMIT - 11,
        command_id: 0xF3,
        payload: &CONFIGURATION,
    };
    let mut zcl = [0u8; 64];
    zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
    let len = 3 + response.encode(&mut zcl[3..]).unwrap();
    block_on(
        sink.bdb
            .zdo_mut()
            .aps_mut()
            .apsde_data_request(&ApsdeDataRequest {
                dst_addr_mode: ApsAddressMode::Short,
                dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                dst_endpoint: 242,
                profile_id: 0xA1E0,
                cluster_id: 0x0021,
                src_endpoint: 242,
                payload: &zcl[..len],
                tx_options: ApsTxOptions {
                    use_nwk_key: true,
                    ..ApsTxOptions::default()
                },
                radius: 0,
                alias_src_addr: None,
                alias_seq: None,
            }),
    )
    .unwrap();
    let response = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
        lqi: 200,
        payload: MacFrame::from_slice(sink.mac().tx_history().last().unwrap().payload.as_slice())
            .unwrap(),
        security_use: false,
    };
    let channel_request = McpsDataIndication {
        src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        lqi: 180,
        payload: MacFrame::from_slice(&CHANNEL_REQUEST)
            .unwrap()
            .with_mac_sequence(7)
            .with_rx_end_us(RX_END_US),
        security_use: false,
    };

    let mut router = centralized_router();
    router.bdb.zdo_mut().nwk_mut().nib_mut().logical_channel = OPERATIONAL;
    router.mac_mut().set_timed_tx(true);
    let radio_channel = |router: &mut ZigbeeDevice<MockMac, _>| {
        let mac: &mut MockMac = router.mac_mut();
        match block_on(mac.mlme_get(PibAttribute::PhyCurrentChannel)) {
            Ok(PibValue::U8(channel)) => channel,
            other => panic!("{other:?}"),
        }
    };
    block_on(
        router
            .mac_mut()
            .mlme_set(PibAttribute::PhyCurrentChannel, PibValue::U8(OPERATIONAL)),
    )
    .unwrap();

    assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
    assert_eq!(router.gp_next_wait_us(), Some(0));
    block_on(router.gp_poll());
    assert_eq!(radio_channel(&mut router), TRANSMIT);

    router.mac_mut().set_time_micros(RX_END_US + 900);
    assert!(block_on(router.process_incoming(&channel_request, &mut [])).is_none());
    let sent = router.mac().timed_tx_history();
    assert_eq!(sent.len(), 1);
    assert_eq!(&sent[0].frame[7..], &[0x0D, 0xF3, CONFIGURATION[0]]);
    assert_eq!(radio_channel(&mut router), OPERATIONAL);
}

/// GP Proxy Basic end to end: a sink's GP Pairing arrives over the
/// secured NWK, a paired L3 GPDF is tunnelled as a groupcast GP
/// Notification under the GPD alias, a replay is rejected, and the
/// persisted Proxy Table restores the entry, its group and its counter.
#[cfg(feature = "green-power")]
#[test]
fn gp_proxy_tunnels_paired_gpdf_and_restores_its_table() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};
    use zigbee_gp::cluster::{Notification, Pairing, PairingSink, client_cmd, server_cmd};
    use zigbee_gp::types::{CommunicationMode, GpdId, KeyType, SecurityLevel};

    const SRC: u32 = 0x8765_4321;
    const GROUP: u16 = 0x0B84;
    const KEY: [u8; 16] = [
        0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xCE,
        0xCF,
    ];
    // GP 1.1 A.1.5.5.4: L3, shared key, frame counter 2, Off (0x20).
    const L3_GPDF: [u8; 15] = [
        0x8C, 0x18, 0x21, 0x43, 0x65, 0x87, 0x02, 0x00, 0x00, 0x00, 0x83, 0xCA, 0x43, 0x24, 0xDD,
    ];
    const GPDF_MAC_SEQ: u8 = 0x20;

    let gpdf = || McpsDataIndication {
        src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        lqi: 180,
        payload: MacFrame::from_slice(&L3_GPDF)
            .unwrap()
            .with_mac_sequence(GPDF_MAC_SEQ),
        security_use: false,
    };

    // The sink (as ZHA does) pairs the GPD for commissioned groupcast.
    let mut sink = centralized_coordinator();
    sink.bdb
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .ieee_address = TC_IEEE;
    let pairing = Pairing {
        gpd_id: GpdId::SrcId(SRC),
        add_sink: true,
        remove_gpd: false,
        communication_mode: CommunicationMode::CommissionedGroupcast,
        gpd_fixed: false,
        mac_seq_cap: true,
        security_level: SecurityLevel::Encrypted,
        key_type: KeyType::GpdGroupKey,
        sink: PairingSink::Group(GROUP),
        device_id: Some(0x02),
        frame_counter: Some(1),
        key: Some(KEY),
        assigned_alias: None,
        groupcast_radius: None,
    };
    let mut zcl = [0u8; 64];
    zcl[..3].copy_from_slice(&[0x19, 0x42, client_cmd::PAIRING]);
    let len = 3 + pairing.encode(&mut zcl[3..]).unwrap();
    block_on(
        sink.bdb
            .zdo_mut()
            .aps_mut()
            .apsde_data_request(&ApsdeDataRequest {
                dst_addr_mode: ApsAddressMode::Short,
                dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                dst_endpoint: 242,
                profile_id: 0xA1E0,
                cluster_id: 0x0021,
                src_endpoint: 242,
                payload: &zcl[..len],
                tx_options: ApsTxOptions {
                    use_nwk_key: true,
                    ..ApsTxOptions::default()
                },
                radius: 0,
                alias_src_addr: None,
                alias_seq: None,
            }),
    )
    .unwrap();
    let pairing_frame = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
        lqi: 200,
        payload: MacFrame::from_slice(sink.mac().tx_history().last().unwrap().payload.as_slice())
            .unwrap(),
        security_use: false,
    };

    let mut router = centralized_router();
    assert!(block_on(router.process_incoming(&pairing_frame, &mut [])).is_none());
    assert_eq!(router.gp_proxy().entries().len(), 1);
    assert!(
        router
            .bdb
            .zdo()
            .aps()
            .group_member_endpoints(GROUP)
            .contains(&242)
    );

    // A paired GPDF is tunnelled after the tunnelling delay.
    router.mac_mut().clear_tx_history();
    assert!(block_on(router.process_incoming(&gpdf(), &mut [])).is_none());
    block_on(router.mac_mut().delay_micros(150_000));
    block_on(router.gp_poll());
    let history = router.mac().tx_history();
    assert_eq!(history.len(), 1);
    let nwk = history[0].payload.as_slice();
    // Secured NWK data frame under the GPD alias.
    assert_eq!(nwk[1] & 0x02, 0x02);
    assert_eq!(u16::from_le_bytes([nwk[4], nwk[5]]), SRC as u16);
    assert_eq!(nwk[7], GPDF_MAC_SEQ.wrapping_sub(9));

    // The sink decrypts a GP Notification for the GPD.
    let nwk_frame: heapless::Vec<u8, 128> = heapless::Vec::from_slice(nwk).unwrap();
    let indication = block_on(
        sink.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .process_incoming_nwk_frame(&nwk_frame, 200),
    );
    let Some(zigbee_nwk::nlde::NwkIndication::Owned(aps)) = indication else {
        panic!("sink must decrypt the tunnelled frame");
    };
    assert_eq!(aps.src_addr, ShortAddress(SRC as u16));
    // APS group frame: FC, group, cluster, profile, src EP, counter.
    // GP 1.1.2 A.3.6.3.3.2: the APS counter equals the alias NWK
    // sequence number.
    assert_eq!(aps.payload[8], GPDF_MAC_SEQ.wrapping_sub(9));
    let zcl = &aps.payload[9..];
    assert_eq!(zcl[2], server_cmd::NOTIFICATION);
    let decoded = Notification::decode(&zcl[3..]).unwrap();
    assert_eq!(decoded.gpd_id, GpdId::SrcId(SRC));
    assert_eq!(decoded.frame_counter, 2);
    assert_eq!(decoded.command_id, 0x20);

    // Replays are dropped, also after the duplicate window.
    router.mac_mut().clear_tx_history();
    block_on(router.mac_mut().delay_micros(3_000_000));
    assert!(block_on(router.process_incoming(&gpdf(), &mut [])).is_none());
    block_on(router.mac_mut().delay_micros(150_000));
    block_on(router.gp_poll());
    assert!(router.mac().tx_history().is_empty());

    // The table survives a reboot with its group and its frame counter.
    // An Off command is an event: its counter was written exactly, so
    // the restore floor is the counter itself (no frame accepted twice,
    // none lost).
    let mut store = crate::gp_store::RamGpProxyStore::new();
    assert!(router.save_gp_proxy_table_if_dirty(&mut store).unwrap());
    assert!(!router.save_gp_proxy_table_if_dirty(&mut store).unwrap());
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_gp_proxy_table(&mut store).unwrap(), 1);
    assert!(rebooted.gp_proxy().entries()[0].counter_exact());
    assert_eq!(rebooted.gp_proxy().entries()[0].frame_counter, 2);
    assert!(
        rebooted
            .bdb
            .zdo()
            .aps()
            .group_member_endpoints(GROUP)
            .contains(&242)
    );
    assert!(block_on(rebooted.process_incoming(&gpdf(), &mut [])).is_none());
    block_on(rebooted.mac_mut().delay_micros(150_000));
    block_on(rebooted.gp_poll());
    assert!(rebooted.mac().tx_history().is_empty());

    // A snapshot from another network is refused.
    let mut foreign = centralized_router();
    foreign
        .bdb
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .extended_pan_id = [0x5A; 8];
    assert_eq!(
        foreign.restore_gp_proxy_table(&mut store),
        Err(crate::gp_store::GpStoreError::ForeignNetwork)
    );
    assert!(foreign.gp_proxy().entries().is_empty());
}

/// After a rejoin into the same network the live Proxy Table is the newer one.
/// The router restores after every network activation.
#[cfg(feature = "green-power")]
#[test]
fn a_rejoin_keeps_the_live_proxy_table() {
    use zigbee_gp::proxy::{DEFAULT_COUNTER_PERSIST_STRIDE, ProxyEntry, SinkGroup};
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

    const GROUP: u16 = 0x0B84;
    let entry = |src_id, group: Option<u16>| {
        let mut entry = ProxyEntry::new(GpdId::SrcId(src_id));
        entry.derived_group = group.is_none();
        if let Some(group) = group {
            entry.groups.push(SinkGroup { group, alias: None }).unwrap();
        }
        entry.security_level = SecurityLevel::Encrypted;
        entry.key_type = KeyType::IndividualKey;
        entry.key = Some([0xA5; 16]);
        entry.frame_counter = 10;
        entry
    };
    let mut journal = crate::gp_store::GpProxyJournal::<_, 4096>::new(
        crate::gp_store::tests::MockFlash::new(),
        0,
        4096,
    );
    let mut router = centralized_router();
    assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
    router.gp_proxy_mut().restore(entry(1, None)).unwrap();
    router.gp_proxy_mut().mark_dirty();
    assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
    let stored = router.gp_proxy().entries()[0].frame_counter;

    // A pairing that nobody has saved yet, and a group table from before it.
    router
        .gp_proxy_mut()
        .restore(entry(2, Some(GROUP)))
        .unwrap();
    router.gp_proxy_mut().mark_dirty();
    assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(2));
    assert_eq!(router.gp_proxy().entries().len(), 2);
    // The counter of the quiet one was not skipped ahead.
    assert_eq!(router.gp_proxy().entries()[0].frame_counter, stored);
    let aps = router.bdb.zdo().aps();
    assert!(aps.group_member_endpoints(GROUP).contains(&242));
    // And the journal has it now.
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_gp_proxy_table(&mut journal), Ok(2));
    assert_eq!(
        rebooted.gp_proxy().entries()[0].frame_counter,
        stored + DEFAULT_COUNTER_PERSIST_STRIDE - 1
    );

    // The last pairing was removed and that is not saved: it stays removed.
    router.gp_proxy_mut().clear();
    assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
    assert!(router.gp_proxy().entries().is_empty());
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_gp_proxy_table(&mut journal), Ok(0));
}

#[cfg(feature = "green-power")]
fn paired_switch(src_id: u32) -> zigbee_gp::proxy::ProxyEntry {
    let mut entry = zigbee_gp::proxy::ProxyEntry::new(zigbee_gp::types::GpdId::SrcId(src_id));
    entry.derived_group = true;
    entry
}

/// The ways into another network that skip every teardown: the live tables are
/// still those of the old one, stored, not stored, or half of both.
#[cfg(feature = "green-power")]
#[test]
fn a_live_proxy_table_never_moves_to_another_network() {
    use crate::gp_store::{GpProxyJournal, GpProxyStore, GpStoreError, PersistentGpProxyTable};

    const OTHER: IeeeAddress = [0x77; 8];
    for (stored, unsaved) in [(true, true), (true, false), (false, true)] {
        let mut journal =
            GpProxyJournal::<_, 4096>::new(crate::gp_store::tests::MockFlash::new(), 0, 4096);
        let mut router = centralized_router();
        let home = router.bdb.zdo().nwk().nib().extended_pan_id;
        assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
        if stored {
            router.gp_proxy_mut().restore(paired_switch(1)).unwrap();
            router.gp_proxy_mut().mark_dirty();
            assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
        }
        if unsaved {
            router.gp_proxy_mut().restore(paired_switch(2)).unwrap();
            router.gp_proxy_mut().mark_dirty();
        }

        let nib = router.bdb.zdo_mut().nwk_mut().nib_mut();
        nib.extended_pan_id = OTHER;
        // Not before the owner is known, either.
        if unsaved {
            assert_eq!(
                router.save_gp_proxy_table_if_dirty(&mut journal),
                Err(GpStoreError::ForeignNetwork)
            );
        }
        let mut snapshot = PersistentGpProxyTable::default();
        assert_eq!(journal.load_into(&mut snapshot), Ok(stored));
        assert!(!stored || snapshot.extended_pan_id() == home);

        if stored {
            assert_eq!(
                router.restore_gp_proxy_table(&mut journal),
                Err(GpStoreError::ForeignNetwork)
            );
            assert!(router.gp_proxy().entries().is_empty());
            router.clear_persisted_gp_proxy_table(&mut journal).unwrap();
        } else {
            assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
        }
        assert!(router.gp_proxy().entries().is_empty());

        // The new network's own table lives on from here.
        router.gp_proxy_mut().restore(paired_switch(3)).unwrap();
        router.gp_proxy_mut().mark_dirty();
        assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(1));
        assert_eq!(journal.load_into(&mut snapshot), Ok(true));
        assert_eq!((snapshot.extended_pan_id(), snapshot.len()), (OTHER, 1));
    }
}

/// Leave and factory reset clear the live tables before the flash. If that fails,
/// no later network gets the old pairings.
#[cfg(feature = "green-power")]
#[test]
fn a_failed_clear_brings_no_pairing_into_the_next_network() {
    use crate::gp_store::{GpProxyJournal, GpStoreError};

    for factory_reset in [false, true] {
        for same_network in [false, true] {
            let mut journal =
                GpProxyJournal::<_, 4096>::new(crate::gp_store::tests::MockFlash::new(), 0, 4096);
            let mut router = centralized_router();
            let home = router.bdb.zdo().nwk().nib().extended_pan_id;
            assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
            router.gp_proxy_mut().restore(paired_switch(1)).unwrap();
            router.gp_proxy_mut().mark_dirty();
            assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());

            if factory_reset {
                block_on(router.factory_reset(None));
            } else {
                block_on(router.leave()).unwrap();
            }
            assert!(router.gp_proxy().entries().is_empty());
            let mut flash = journal.into_storage();
            flash.programs_left = Some(0);
            let mut journal = GpProxyJournal::<_, 4096>::new(flash, 0, 4096);
            assert_eq!(
                router.clear_persisted_gp_proxy_table(&mut journal),
                Err(GpStoreError::Hardware)
            );
            let mut flash = journal.into_storage();
            flash.programs_left = None;
            let mut journal = GpProxyJournal::<_, 4096>::new(flash, 0, 4096);

            let nib = router.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.extended_pan_id = if same_network { home } else { [0x77; 8] };
            let expected = if same_network {
                Ok(0)
            } else {
                Err(GpStoreError::ForeignNetwork)
            };
            assert_eq!(router.restore_gp_proxy_table(&mut journal), expected);
            assert!(router.gp_proxy().entries().is_empty());
        }
    }
}

/// The tables are empty after a read error. The next attempt must not take that
/// for the newer state and store it.
#[cfg(feature = "green-power")]
#[test]
fn a_read_error_does_not_wipe_the_stored_proxy_table() {
    use crate::gp_store::{GpProxyJournal, GpStoreError};

    let mut journal =
        GpProxyJournal::<_, 4096>::new(crate::gp_store::tests::MockFlash::new(), 0, 4096);
    let mut router = centralized_router();
    assert_eq!(router.restore_gp_proxy_table(&mut journal), Ok(0));
    router.gp_proxy_mut().restore(paired_switch(1)).unwrap();
    router.gp_proxy_mut().mark_dirty();
    assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());

    let mut flash = journal.into_storage();
    flash.unreadable = true;
    let mut journal = GpProxyJournal::<_, 4096>::new(flash, 0, 4096);
    let mut rebooted = centralized_router();
    assert_eq!(
        rebooted.restore_gp_proxy_table(&mut journal),
        Err(GpStoreError::Hardware)
    );
    let mut flash = journal.into_storage();
    flash.unreadable = false;
    let mut journal = GpProxyJournal::<_, 4096>::new(flash, 0, 4096);
    assert_eq!(rebooted.restore_gp_proxy_table(&mut journal), Ok(1));
}

/// Proxy attributes are the GP cluster's client side: a request for them
/// goes server to client, the answer client to server. It goes to the
/// endpoint that asked: a hub reads from its own.
#[cfg(feature = "green-power")]
#[test]
fn gp_proxy_attribute_answers_go_client_to_server() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};

    // One pair for both requests: the NWK frame counters must advance.
    let mut reader = centralized_coordinator();
    let mut router = centralized_router();
    let mut ask = |src_endpoint: u8, zcl: &[u8]| {
        block_on(
            reader
                .bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Short,
                    dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint,
                    payload: zcl,
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        let request = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                reader.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        };
        router.mac_mut().clear_tx_history();
        block_on(router.process_incoming(&request, &mut []));
        block_on(router.gp_poll());
        let sent: heapless::Vec<u8, 128> =
            heapless::Vec::from_slice(router.mac().tx_history().last().unwrap().payload.as_slice())
                .unwrap();
        let nwk = reader.bdb.zdo_mut().aps_mut().nwk_mut();
        let Some(zigbee_nwk::nlde::NwkIndication::Owned(aps)) =
            block_on(nwk.process_incoming_nwk_frame(&sent, 200))
        else {
            panic!("the answer must decrypt");
        };
        // APS unicast: FC, endpoint, cluster, profile, endpoint, counter.
        assert_eq!((aps.payload[1], aps.payload[6]), (src_endpoint, 242));
        heapless::Vec::<u8, 128>::from_slice(&aps.payload[8..]).unwrap()
    };
    // Read gppFunctionality; write it (read-only).
    let read = ask(1, &[0x08, 0x51, 0x00, 0x16, 0x00]);
    assert_eq!(read[..6], [0x10, 0x51, 0x01, 0x16, 0x00, 0x00]);
    let written = ask(1, &[0x08, 0x52, 0x02, 0x16, 0x00, 0x1B, 0, 0, 0, 0]);
    assert_eq!(written[..], [0x10, 0x52, 0x04, 0x88, 0x16, 0x00]);
    // Another node's Green Power endpoint gets its answer there.
    let read = ask(242, &[0x08, 0x53, 0x00, 0x16, 0x00]);
    assert_eq!(read[..6], [0x10, 0x53, 0x01, 0x16, 0x00, 0x00]);
    // The sink's attributes: gpsFunctionality, read and (read-only) written.
    #[cfg(feature = "green-power-sink")]
    {
        let read = ask(1, &[0x00, 0x54, 0x00, 0x06, 0x00]);
        assert_eq!(read[..6], [0x18, 0x54, 0x01, 0x06, 0x00, 0x00]);
        let written = ask(1, &[0x00, 0x55, 0x02, 0x06, 0x00, 0x1B, 0, 0, 0, 0]);
        assert_eq!(written[..], [0x18, 0x55, 0x04, 0x88, 0x06, 0x00]);
    }
}

/// Combo as its own TempMaster (`green-power-sink` +
/// `green-power-bidirectional`): the sink hears a bidirectional GPD's
/// Commissioning GPDF directly and answers with a GP Response appointing
/// this node; the GPD's next rxAfterTx GPDF must get the Commissioning
/// Reply by timed TX, also when another sink (zigpy) answers the same
/// GPDF with a Response appointing another proxy in between.
#[cfg(all(feature = "green-power-sink", feature = "green-power-bidirectional"))]
#[test]
fn gp_combo_is_its_own_temp_master_for_direct_bidirectional_commissioning() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};
    use zigbee_gp::cluster::{Response, client_cmd};
    use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
    use zigbee_gp::frame::{FrameType, GpdfParams};
    use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

    const SRC: u32 = 0x6A2B_3E41;
    const KEY: [u8; 16] = [0x5D; 16];
    const RX_END_US: u32 = 4_000_000;
    let gpd = GpdId::SrcId(SRC);
    let commissioning = |mac_seq: u8| {
        let wrapped = security::wrap_key(
            &mut MockMac::new([0; 8]),
            &DEFAULT_TC_LINK_KEY,
            &gpd,
            Direction::FromGpd,
            0,
            &KEY,
        )
        .unwrap();
        let p = CommissioningPayload {
            device_id: 0x33,
            mac_seq_num_capability: false,
            rx_on_capability: true,
            pan_id_request: false,
            security_key_request: false,
            fixed_location: true,
            security: Some(CommissioningSecurity {
                level: SecurityLevel::Encrypted,
                key_type: KeyType::IndividualKey,
                key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                outgoing_counter: Some(6000),
            }),
            app_info: None,
        };
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        let mut raw = [0u8; 127];
        let len = security::build_gpdf(
            &mut MockMac::new([0; 8]),
            None,
            &GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(SRC),
                security_level: SecurityLevel::None,
                individual_key: false,
                rx_after_tx: true,
                to_gpd: false,
                frame_counter: 0,
            },
            mac_seq,
            0xE0,
            &b[..n],
            &mut raw,
        )
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&raw[7..len])
                .unwrap()
                .with_mac_sequence(mac_seq)
                .with_rx_end_us(RX_END_US),
            security_use: false,
        }
    };
    // zigpy's GP Response for the same GPD, appointing `temp_master`.
    let mut coordinator = centralized_coordinator();
    let mut zigpy_response = |temp_master: u16| {
        let response = Response {
            gpd_id: gpd,
            transmit_on_endpoint_match: false,
            temp_master_short: temp_master,
            temp_master_tx_channel: 15 - 11,
            command_id: 0xF0,
            payload: &[0x00],
        };
        let mut zcl = [0u8; 64];
        zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
        let len = 3 + response.encode(&mut zcl[3..]).unwrap();
        block_on(
            coordinator
                .bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Short,
                    dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint: 242,
                    payload: &zcl[..len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                coordinator
                    .mac()
                    .tx_history()
                    .last()
                    .unwrap()
                    .payload
                    .as_slice(),
            )
            .unwrap(),
            security_use: false,
        }
    };

    for zigpy_in_between in [None, Some(0x4A76u16), Some(ROUTER.0)] {
        let mut router = gp_combo_router();
        router.mac_mut().set_timed_tx(true);
        router.gp_sink_enter_commissioning(true).unwrap();
        block_on(router.gp_poll());
        router.mac_mut().clear_tx_history();

        // First Commissioning GPDF: nothing queued yet; the sink answers.
        router.mac_mut().set_time_micros(RX_END_US + 900);
        assert!(block_on(router.process_incoming(&commissioning(1), &mut [])).is_none());
        assert!(router.mac().timed_tx_history().is_empty());
        block_on(router.gp_poll());
        assert!(
            router.gp_proxy().bidirectional(),
            "case {zigpy_in_between:?}: the combo must be a TempMaster"
        );
        if let Some(temp_master) = zigpy_in_between {
            let response = zigpy_response(temp_master);
            block_on(router.process_incoming(&response, &mut []));
        }

        // The GPD retries; the Commissioning Reply goes out in its window,
        // before the stack decrypts anything (the sink unwraps the GPD
        // key of this Commissioning GPDF only after the TX).
        router.mac_mut().set_time_micros(RX_END_US + 900);
        let keyings = router.mac().aes_keyings();
        block_on(router.process_incoming(&commissioning(2), &mut []));
        assert!(
            router.mac().aes_keyings() > keyings,
            "the sink processes the GPDF"
        );
        let sent = router.mac().timed_tx_history();
        assert_eq!(
            sent.len(),
            1,
            "case {zigpy_in_between:?}: Commissioning Reply in the window"
        );
        assert_eq!(sent[0].at_us, RX_END_US + 20_000);
        assert_eq!(
            sent[0].aes_keyings_before, keyings,
            "case {zigpy_in_between:?}: the reply must leave before the sink's work"
        );
        let reply = zigbee_gp::frame::parse(&sent[0].frame[7..], sent[0].frame[2], None).unwrap();
        assert!(reply.header.to_gpd);
        assert_eq!(reply.header.gpd_id, Some(gpd));
        assert_eq!(reply.clear_command_id(), Some(0xF0));
    }
}

/// The Commissioning Reply is armed in the radio as soon as the sink
/// queues it; the radio sends it gpTxOffset after the GPD's next
/// Commissioning GPDF however late the task handles that GPDF, and the
/// task then neither sends it again nor keeps it queued. Seen on
/// hardware 2026-11-17: the task saw triggers 68–173 ms late.
#[cfg(all(feature = "green-power-sink", feature = "green-power-bidirectional"))]
#[test]
fn gp_combo_radio_sends_the_armed_reply_however_late_the_task_is() {
    use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
    use zigbee_gp::frame::{FrameType, GpdfParams};
    use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

    const SRC: u32 = 0x6A2B_3E41;
    const KEY: [u8; 16] = [0x5D; 16];
    let gpd = GpdId::SrcId(SRC);
    // Unprotected Commissioning GPDF carrying a TC-LK-protected key, as
    // the MG22 sends it: (MAC frame, indication).
    let commissioning = |mac_seq: u8, rx_end_us: u32| {
        let wrapped = security::wrap_key(
            &mut MockMac::new([0; 8]),
            &DEFAULT_TC_LINK_KEY,
            &gpd,
            Direction::FromGpd,
            0,
            &KEY,
        )
        .unwrap();
        let p = CommissioningPayload {
            device_id: 0x33,
            mac_seq_num_capability: false,
            rx_on_capability: true,
            pan_id_request: false,
            security_key_request: false,
            fixed_location: true,
            security: Some(CommissioningSecurity {
                level: SecurityLevel::Encrypted,
                key_type: KeyType::IndividualKey,
                key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                outgoing_counter: Some(6000),
            }),
            app_info: None,
        };
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        let mut raw = [0u8; 127];
        let len = security::build_gpdf(
            &mut MockMac::new([0; 8]),
            None,
            &GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(SRC),
                security_level: SecurityLevel::None,
                individual_key: false,
                rx_after_tx: true,
                to_gpd: false,
                frame_counter: 0,
            },
            mac_seq,
            0xE0,
            &b[..n],
            &mut raw,
        )
        .unwrap();
        let indication = McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&raw[7..len])
                .unwrap()
                .with_mac_sequence(mac_seq)
                .with_rx_end_us(rx_end_us),
            security_use: false,
        };
        (
            heapless::Vec::<u8, 127>::from_slice(&raw[..len]).unwrap(),
            indication,
        )
    };

    for radio_first in [true, false] {
        let mut router = gp_combo_router();
        router.mac_mut().set_timed_tx(true);
        router.mac_mut().set_gp_reply_radio(true);
        router.gp_sink_enter_commissioning(true).unwrap();
        block_on(router.gp_poll());
        assert!(router.mac().armed_gp_reply().is_none());

        // First attempt: the sink answers; the reply is armed at once.
        router.mac_mut().set_time_micros(1_000_000);
        let (_, first) = commissioning(1, 1_000_000);
        block_on(router.process_incoming(&first, &mut []));
        block_on(router.gp_poll());
        let (armed_src, armed, offset) = router.mac().armed_gp_reply().unwrap();
        assert_eq!((armed_src, offset), (SRC, 20_000));
        let reply = zigbee_gp::frame::parse(&armed[7..], armed[2], None).unwrap();
        assert!(reply.header.to_gpd && !reply.header.rx_after_tx);
        assert_eq!(reply.header.gpd_id, Some(gpd));
        assert_eq!(reply.header.security_level, SecurityLevel::None);
        assert_eq!(reply.clear_command_id(), Some(0xF0));
        let armed = heapless::Vec::<u8, 127>::from_slice(armed).unwrap();

        // Second attempt, 500 ms later; the task sees it 150 ms late.
        let rx_end = 1_500_000;
        let (mac_frame, second) = commissioning(2, rx_end);
        router.mac_mut().set_time_micros(rx_end + 150_000);
        if radio_first {
            assert!(
                router
                    .mac_mut()
                    .radio_receive_gp_trigger(&mac_frame, rx_end)
            );
            block_on(router.process_incoming(&second, &mut []));
        } else {
            // The task was quick; the radio still sends at the instant.
            block_on(router.process_incoming(&second, &mut []));
            assert!(
                router
                    .mac_mut()
                    .radio_receive_gp_trigger(&mac_frame, rx_end)
            );
        }
        assert!(
            router.mac().timed_tx_history().is_empty(),
            "radio_first {radio_first}: the task must not send the reply again"
        );
        let sent = router.mac().gp_reply_history();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].at_us, rx_end + 20_000);
        assert_eq!(sent[0].frame, armed);

        // The sink answered the second attempt too (a GPD that missed the
        // reply retries; one that got it sends Success instead): its new
        // reply is armed, with the next MAC sequence number, and serves
        // the third attempt — again from the radio only.
        block_on(router.gp_poll());
        let (_, rearmed, _) = router.mac().armed_gp_reply().unwrap();
        assert_eq!(rearmed[2], armed[2].wrapping_add(1));
        assert_eq!(rearmed[3..], armed[3..]);
        let (mac_frame, third) = commissioning(3, 2_000_000);
        router.mac_mut().set_time_micros(2_000_900);
        block_on(router.process_incoming(&third, &mut []));
        assert!(
            router
                .mac_mut()
                .radio_receive_gp_trigger(&mac_frame, 2_000_000)
        );
        assert!(router.mac().timed_tx_history().is_empty());
        assert_eq!(router.mac().gp_reply_history().len(), 2);
        // Two replies have not reached the GPD: the sink gives other
        // forwarders time to offer themselves before it answers again.
        router.mac_mut().set_time_micros(2_200_000);
        block_on(router.gp_poll());
        // Removing the GPD or closing the window withdraws the reply from
        // the radio at once: a repeated Commissioning gets none.
        assert!(router.mac().armed_gp_reply().is_some());
        if radio_first {
            router.gp_sink_remove(&gpd);
        } else {
            router.gp_sink_exit_commissioning();
            block_on(router.gp_poll());
        }
        assert!(router.mac().armed_gp_reply().is_none());
        block_on(router.gp_poll());
        assert!(router.mac().armed_gp_reply().is_none());
        // Leaving the network disarms the radio.
        router.gp_sink_enter_commissioning(true).unwrap();
        router.mac_mut().set_time_micros(3_000_000);
        let (_, fourth) = commissioning(4, 3_000_000);
        block_on(router.process_incoming(&fourth, &mut []));
        block_on(router.gp_poll());
        assert!(router.mac().armed_gp_reply().is_some());
        let _ = block_on(router.leave());
        block_on(router.gp_poll());
        assert!(router.mac().armed_gp_reply().is_none());
    }
}

/// GP Combo end to end (`green-power-sink`): sink commissioning mode,
/// a GPD Commissioning GPDF heard directly, the Sink Table entry and GP
/// Pairing, a secured Toggle GPDF that toggles the local On/Off cluster,
/// a replay rejected, a GP Notification from another proxy toggling it
/// back, that proxy's duplicate dropped, and a reboot through the GP
/// journal that keeps the entry and its counter floor.
#[cfg(feature = "green-power-sink")]
#[test]
fn gp_combo_commissions_a_switch_and_toggles_the_local_light() {
    use zigbee_aps::ApsTxOptions;
    use zigbee_aps::apsde::ApsdeDataRequest;
    use zigbee_aps::{ApsAddress, ApsAddressMode};
    use zigbee_gp::cluster::{Notification, Pairing, ProxyInfo, client_cmd, server_cmd};
    use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
    use zigbee_gp::frame::{FrameType, GpdfParams};
    use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
    use zigbee_gp::sink::SinkEvent;
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel, derive_alias};
    use zigbee_zcl::clusters::on_off::OnOffCluster;

    const SRC: u32 = 0x7C1D_3E41;
    const KEY: [u8; 16] = [
        0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xCE,
        0xCF,
    ];
    let gpd = GpdId::SrcId(SRC);
    let alias = derive_alias(&gpd);

    // A GPDF as the MAC hands it up: NWK bytes, MAC sequence number.
    // MockMac provides the software AES.
    let mut aes = MockMac::new([0; 8]);
    let mut gpdf = |level: SecurityLevel, counter: u32, command: u8, payload: &[u8]| {
        let mut raw = [0u8; 127];
        let n = security::build_gpdf(
            &mut aes,
            level.is_protected().then_some(&KEY),
            &GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(SRC),
                security_level: level,
                individual_key: level.is_protected(),
                rx_after_tx: false,
                to_gpd: false,
                frame_counter: counter,
            },
            counter as u8,
            command,
            payload,
            &mut raw,
        )
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&raw[7..n])
                .unwrap()
                .with_mac_sequence(counter as u8),
            security_use: false,
        }
    };
    let commissioning = {
        let wrapped = security::wrap_key(
            &mut MockMac::new([0; 8]),
            &DEFAULT_TC_LINK_KEY,
            &gpd,
            Direction::FromGpd,
            0,
            &KEY,
        )
        .unwrap();
        let p = CommissioningPayload {
            device_id: 0x02,
            mac_seq_num_capability: true,
            rx_on_capability: false,
            pan_id_request: false,
            security_key_request: false,
            fixed_location: true,
            security: Some(CommissioningSecurity {
                level: SecurityLevel::Encrypted,
                key_type: KeyType::IndividualKey,
                key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                outgoing_counter: Some(10),
            }),
            app_info: None,
        };
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        gpdf(SecurityLevel::None, 1, 0xE0, &b[..n])
    };

    let mut router = gp_combo_router();
    let mut on_off = OnOffCluster::new();
    let process = |router: &mut ZigbeeDevice<MockMac, Router>,
                   on_off: &mut OnOffCluster,
                   frame: &McpsDataIndication| {
        let mut clusters = [crate::ClusterRef {
            endpoint: 1,
            cluster: on_off,
        }];
        block_on(router.process_incoming(frame, &mut clusters))
    };

    // Button: sink commissioning mode, proxies told by broadcast.
    router.gp_sink_enter_commissioning(true).unwrap();
    assert_eq!(router.gp_next_wait_us(), Some(0));
    block_on(router.gp_poll());
    assert_eq!(router.mac().tx_history().len(), 1);

    // The GPD's Commissioning GPDF, heard directly.
    router.mac_mut().clear_tx_history();
    assert!(process(&mut router, &mut on_off, &commissioning).is_none());
    let entry = &router.gp_sink().entries()[0];
    assert_eq!(entry.gpd_id, gpd);
    assert_eq!(entry.key, Some(KEY));
    assert_eq!(entry.frame_counter, 10);
    assert!(!router.gp_sink().in_commissioning_mode());
    assert!(
        router
            .bdb
            .zdo()
            .aps()
            .group_member_endpoints(alias)
            .contains(&242)
    );
    // Our proxy did not tunnel the GPDF to us (it is not in proxy
    // commissioning mode); the sink broadcasts GP Pairing, the alias
    // Device_annce and GP Proxy Commissioning Mode (exit).
    block_on(router.gp_poll());
    assert_eq!(router.mac().tx_history().len(), 3);
    assert!(router.gp_proxy().entries().is_empty());
    let mut coordinator = centralized_coordinator();
    let decrypt = |coordinator: &mut ZigbeeDevice<MockMac, Router>, nwk: &[u8]| {
        let nwk_frame: heapless::Vec<u8, 128> = heapless::Vec::from_slice(nwk).unwrap();
        match block_on(
            coordinator
                .bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .process_incoming_nwk_frame(&nwk_frame, 200),
        ) {
            Some(zigbee_nwk::nlde::NwkIndication::Owned(aps)) => aps,
            other => panic!("undecodable frame {other:?}"),
        }
    };
    let pairing = decrypt(
        &mut coordinator,
        router.mac().tx_history()[0].payload.as_slice(),
    );
    // APS data broadcast to endpoint 242: FC, dst EP, cluster, profile,
    // src EP, counter; then ZCL server → client.
    let zcl = &pairing.payload[8..];
    assert_eq!(zcl[0] & 0x08, 0x08);
    assert_eq!(zcl[2], client_cmd::PAIRING);
    let p = Pairing::decode(&zcl[3..]).unwrap();
    assert_eq!(p.gpd_id, gpd);
    assert!(p.add_sink);
    assert_eq!(p.key, Some(KEY));
    let mut commissioned = false;
    while let Some(event) = router.gp_sink_take_event() {
        commissioned |= matches!(event, SinkEvent::Commissioned { .. });
    }
    assert!(commissioned);

    // A secured Toggle switches the local light on.
    assert!(!on_off.is_on());
    let toggle = gpdf(SecurityLevel::Encrypted, 11, 0x22, &[]);
    let event = process(&mut router, &mut on_off, &toggle);
    assert!(on_off.is_on());
    assert!(matches!(
        event,
        Some(crate::event_loop::StackEvent::CommandReceived {
            endpoint: 1,
            source_endpoint: 242,
            command_id: 0x02,
            ..
        })
    ));
    // No ZCL response to the locally delivered command goes on air.
    router.mac_mut().clear_tx_history();
    block_on(router.gp_poll());
    assert!(router.mac().tx_history().is_empty());
    // The repeated copy and a later replay are rejected.
    assert!(process(&mut router, &mut on_off, &toggle).is_none());
    block_on(router.mac_mut().delay_micros(3_000_000));
    assert!(process(&mut router, &mut on_off, &toggle).is_none());
    assert!(on_off.is_on());

    // Another proxy tunnels the next Toggle as a groupcast GP
    // Notification to the derived group.
    let notification = Notification {
        gpd_id: gpd,
        also_unicast: false,
        also_derived_group: true,
        also_commissioned_group: false,
        security_level: SecurityLevel::Encrypted,
        key_type: KeyType::IndividualKey,
        rx_after_tx: false,
        tx_queue_full: false,
        bidirectional_cap: false,
        frame_counter: 12,
        command_id: 0x22,
        payload: Some(&[]),
        proxy_info: ProxyInfo::None,
    };
    let mut zcl = [0u8; 64];
    zcl[..3].copy_from_slice(&[0x11, 0x21, server_cmd::NOTIFICATION]);
    let len = 3 + notification.encode(&mut zcl[3..]).unwrap();
    let mut tunnel = || {
        block_on(
            coordinator
                .bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Group,
                    dst_address: ApsAddress::Group(alias),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint: 242,
                    payload: &zcl[..len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                coordinator
                    .mac()
                    .tx_history()
                    .last()
                    .unwrap()
                    .payload
                    .as_slice(),
            )
            .unwrap(),
            security_use: false,
        }
    };
    let first = tunnel();
    assert!(process(&mut router, &mut on_off, &first).is_some());
    assert!(!on_off.is_on());
    // The same GPDF tunnelled again (another copy) is dropped.
    let second = tunnel();
    process(&mut router, &mut on_off, &second);
    assert!(!on_off.is_on());
    assert_eq!(router.gp_sink().entries()[0].frame_counter, 12);

    // The Sink Table survives a reboot through the GP journal. Toggles
    // are events: their counter is written exactly (the full record,
    // then a counter record re-asserting the exact mode), so the first
    // press after a reboot is accepted.
    let mut journal = crate::gp_store::GpProxyJournal::<_, 4096>::new(
        crate::gp_store::tests::MockFlash::new(),
        0,
        4096,
    );
    assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
    let mut rebooted = gp_combo_router();
    assert_eq!(rebooted.restore_gp_proxy_table(&mut journal).unwrap(), 1);
    let restored = &rebooted.gp_sink().entries()[0];
    assert_eq!(restored.key, Some(KEY));
    assert!(restored.counter_exact());
    assert_eq!(restored.frame_counter, 12);
    assert!(
        rebooted
            .bdb
            .zdo()
            .aps()
            .group_member_endpoints(alias)
            .contains(&242)
    );
    let mut light = OnOffCluster::new();
    assert!(process(&mut rebooted, &mut light, &toggle).is_none());
    assert!(!light.is_on());
    // The very next press is accepted and journalled (a compact counter
    // record); a second reboot keeps it exactly.
    let fresh = gpdf(SecurityLevel::Encrypted, 13, 0x22, &[]);
    assert!(process(&mut rebooted, &mut light, &fresh).is_some());
    assert!(light.is_on());
    assert!(rebooted.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
    let mut again = gp_combo_router();
    assert_eq!(again.restore_gp_proxy_table(&mut journal).unwrap(), 1);
    assert_eq!(again.gp_sink().entries()[0].frame_counter, 13);
    assert!(process(&mut again, &mut light, &fresh).is_none());
}

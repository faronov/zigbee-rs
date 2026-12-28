//! Runtime exposures behind the NCP (`host-passthrough`): indication
//! metadata, device events, deferred APS ACK confirms and host endpoints,
//! with the real Trust Center coordinator on a mock MAC.
//!
//! The host indication queue is process-wide, so the tests run one at a time
//! (`SERIAL`).

use std::collections::VecDeque;
use std::sync::Mutex;

use ncp_coordinator_app::port::{
    CoordinatorPort, DataConfirm, DataRequest, Destination, DeviceEvent, FormParams, OpError,
    joined, key_source, left,
};
use ncp_coordinator_app::serve::HOST_POLL_US;
use ncp_coordinator_app::tc::{TcApp, TcPort};
use ncp_coordinator_app::transport::{HostTransport, TransportInfo};
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity};
use router_app::{
    NoDiagnostics, NoStatus, NoSupervisor, PersistentChildren, RouterParts, RouterPolicy,
    TrustCenterCoordinatorApp,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_aps::frames::{ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader};
use zigbee_aps::security::{
    ApsKeyType, ApsLinkKeyEntry, ApsSecurity, ApsSecurityHeader, DEFAULT_TC_LINK_KEY,
    KEY_ID_DATA_KEY, KEY_ID_KEY_TRANSPORT, SEC_LEVEL_ENC_MIC_32, derive_key_transport_key,
};
use zigbee_mac::mock::MockMac;
use zigbee_mac::primitives::{
    AssociationStatus, MacFrame, McpsDataIndication, MlmeAssociateIndication,
    MlmeAssociateResponseDelivery, MlmeDataRequestIndication,
};
use zigbee_mac::{CapabilityInfo, MacCommandEvent, PlatformServices};
use zigbee_nwk::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::child_store::{ChildTableStore, MAX_PERSISTED_CHILDREN, RamChildTableStore};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::RamSecurityStateStore;
use zigbee_runtime::trust_center_store::RamTrustCenterDeviceStore;
use zigbee_types::{ChannelMask, MacAddress, PanId, ShortAddress};
use zigbee_zcl::DeviceId;
use zigbee_zrhp::codec::{Bytes8, List};
use zigbee_zrhp::frame::TX_BUFFER_LEN;
use zigbee_zrhp::link::{Link, LinkConfig, LinkEvent};
use zigbee_zrhp::msg::data::{ApsDataRequest, ApsDst, EvtApsDataConfirm};
use zigbee_zrhp::msg::diag::{
    DiagGetCounters, DiagGetCountersRsp, DiagGetSourceRoutes, DiagGetSourceRoutesRsp,
};
use zigbee_zrhp::msg::network::{
    AckFramePending, EvtChildPoll, EvtDeviceJoined, EvtPermitJoinState, EvtRouteRecord,
    NwkAddEndpoint, NwkConcentrator, NwkLeaveReset, NwkPermitJoin, NwkSetManufacturerCode,
};
use zigbee_zrhp::msg::security::SecSetInstallKey;
use zigbee_zrhp::msg::system::{
    ConfigValue, SysEcho, SysGetConfig, SysGetConfigRsp, SysNegotiateReq, SysNegotiateRsp,
    SysSetConfig, SysSetConfigRsp, capacity, caps, config, host_caps,
};
use zigbee_zrhp::msg::{Batch, Kind, MsgHeader, RawMessage, ids};
use zigbee_zrhp::queue::EndpointQueues;
use zigbee_zrhp::types::{Ieee, Status};

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];
const PEER_IEEE: [u8; 8] = [0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8];
const IEEE_B: [u8; 8] = [0xB1, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8];

static SERIAL: Mutex<()> = Mutex::new(());

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000,
    join_retry_initial_ms: 10,
    join_retry_max_ms: 100,
    secure_rejoin_failure_limit: 2,
    idle_maintenance_ms: 250,
};

type Profile = DeviceProfile<RangeExtender>;

fn profile() -> Profile {
    DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::COMBINED_INTERFACE,
        RangeExtender,
    )
}

fn device(profile: &Profile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(IEEE);
    mac.set_rx_delay_us(u32::MAX);
    mac.add_energy(zigbee_mac::EdValue {
        channel: 15,
        energy: 10,
    });
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .channels(ChannelMask(1 << 15))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build_coordinator()
}

fn clock_ms() -> u32 {
    0
}

fn ncp_chosen() -> FormParams {
    FormParams {
        channel_mask: 1 << 15,
        pan_id: 0xFFFF,
        ext_pan_id: [0; 8],
        network_key: [0; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    }
}

/// A formed Trust Center coordinator behind a `TcPort`, receiving frames
/// queued on its mock MAC.
macro_rules! formed_port {
    ($port:ident) => {
        let mut security = RamSecurityStateStore::new();
        let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
        let mut profile = profile();
        let mut device = device(&profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(RamChildTableStore::new()),
            RamTrustCenterDeviceStore::new(),
            &POLICY,
            RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
        )
        .unwrap();
        // The NCP's Green Power sink journals its table (spec 7.11).
        app.set_green_power_store(&mut gp_store);
        let mut $port = TcPort::new(app, IEEE, clock_ms);
        pollster::block_on($port.form(ncp_chosen())).unwrap();
        while $port.take_device_event().is_some() {}
    };
}

fn mac<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>) -> &mut MockMac {
    port.app_mut().device_mut().mac_mut()
}

fn steps<A: TcApp>(port: &mut TcPort<A>, count: usize) {
    for _ in 0..count {
        pollster::block_on(port.step()).unwrap();
    }
}

fn pan<A: TcApp>(port: &TcPort<A>) -> PanId {
    PanId(port.info().pan_id)
}

/// A NWK frame secured with the network key, as `source` sends it.
fn secured_nwk_frame(
    key: &[u8; 16],
    frame_type: NwkFrameType,
    source: (ShortAddress, [u8; 8]),
    destination: ShortAddress,
    frame_counter: u32,
    payload: &[u8],
) -> MacFrame {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: frame_type as u8,
            protocol_version: 0x02,
            security: true,
            ..Default::default()
        },
        dst_addr: destination,
        src_addr: source.0,
        radius: 5,
        seq_number: frame_counter as u8,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    let security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: source.1,
        key_seq_number: 0,
    };
    let security_len = security_header.serialize(&mut bytes[header_len..]);
    let aad_len = header_len + security_len;
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], payload, key, &security_header)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

/// An APS unicast data frame (endpoint 1 → 1, On/Off), APS-secured with
/// `link_key` when given.
fn aps_data_frame(
    aps_counter: u8,
    link_key: Option<(&[u8; 16], [u8; 8], u32)>,
    payload: &[u8],
) -> Vec<u8> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: link_key.is_some(),
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(0x0006),
        profile_id: Some(PROFILE_HOME_AUTOMATION),
        src_endpoint: Some(1),
        aps_counter,
        ..Default::default()
    };
    let mut aps = [0u8; 96];
    let header_len = header.serialize(&mut aps);
    let Some((key, source, frame_counter)) = link_key else {
        aps[header_len..header_len + payload.len()].copy_from_slice(payload);
        return aps[..header_len + payload.len()].to_vec();
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter,
        source_address: Some(source),
        key_seq_number: None,
    };
    let security_len = security_header.serialize(&mut aps[header_len..]);
    let aad_len = header_len + security_len;
    let mut authenticated = [0u8; 32];
    authenticated[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated[header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(&authenticated[..aad_len], payload, key, &security_header)
        .unwrap();
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    aps[..aad_len + encrypted.len()].to_vec()
}

/// The APS ACK `source` sends for a data frame the NCP sent to it.
fn aps_ack_frame(aps_counter: u8) -> Vec<u8> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Ack as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(0x0006),
        profile_id: Some(PROFILE_HOME_AUTOMATION),
        src_endpoint: Some(1),
        aps_counter,
        ..Default::default()
    };
    let mut aps = [0u8; 16];
    let len = header.serialize(&mut aps);
    aps[..len].to_vec()
}

fn receive<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    last_hop: ShortAddress,
    rssi_dbm: i8,
    frame: MacFrame,
) {
    let pan = pan(port);
    // The mock delivers a queued frame after `rx_delay`; otherwise (u32::MAX)
    // every receive slice times out.
    mac(port).set_rx_delay_us(0);
    mac(port).enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(pan, last_hop),
        dst_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
        lqi: 200,
        payload: frame.with_rssi_dbm(rssi_dbm),
        security_use: false,
    });
    steps(port, 1);
    mac(port).set_rx_delay_us(u32::MAX);
    steps(port, 1);
}

fn network_key<A: TcApp>(port: &TcPort<A>) -> [u8; 16] {
    port.network_key(0).expect("formed").0
}

/// Associate an rx-on end device with the NCP through the MAC.
fn associate<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, ieee: [u8; 8]) -> ShortAddress {
    associate_as(
        port,
        ieee,
        CapabilityInfo {
            device_type_ffd: false,
            mains_powered: true,
            rx_on_when_idle: true,
            security_capable: true,
            allocate_address: true,
        },
    )
}

/// Associate a device with `capability` with the NCP through the MAC.
fn associate_as<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    ieee: [u8; 8],
    capability: CapabilityInfo,
) -> ShortAddress {
    pollster::block_on(port.permit_join(60, 0x0000)).unwrap();
    associate_while_open(port, ieee, capability)
}

/// Associate a device with the NCP through the MAC while joining is open
/// (opened by the host).
fn associate_while_open<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    ieee: [u8; 8],
    capability: CapabilityInfo,
) -> ShortAddress {
    let pan = pan(port);
    mac(port).enqueue_command_event(MacCommandEvent::AssociationRequest(
        MlmeAssociateIndication {
            device_address: ieee,
            coordinator_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
            capability_info: capability,
            lqi: 180,
            security_use: false,
        },
    ));
    steps(port, 2);
    let response = mac(port)
        .association_responses()
        .last()
        .expect("association response")
        .clone();
    assert_eq!(response.status, AssociationStatus::Success);
    // The mock MAC delivers the response itself (AssociationResponseDelivery).
    steps(port, 4);
    response.short_address
}

#[test]
fn indications_carry_the_last_hop_rssi_and_aps_security() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    while port.take_indication().is_some() {}
    let key = network_key(&port);
    let peer = (ShortAddress(0x1234), PEER_IEEE);

    // NWK-secured only.
    let aps = aps_data_frame(0x10, None, &[0x01, 0x02, 0x00]);
    receive(
        &mut port,
        ShortAddress(0x5678),
        -57,
        secured_nwk_frame(&key, NwkFrameType::Data, peer, ShortAddress(0), 0x100, &aps),
    );
    let indication = port.take_indication().expect("indication");
    assert_eq!(
        (
            indication.src_nwk,
            indication.last_hop_nwk,
            indication.dst_ep
        ),
        (0x1234, 0x5678, 1)
    );
    assert_eq!(indication.rssi, -57);
    assert!(indication.nwk_secured);
    assert!(!indication.aps_secured);
    assert_eq!(indication.key_source, key_source::NONE);

    // APS-secured with the device's unique Trust Center link key.
    let link_key = [0x5A; 16];
    port.app_mut()
        .device_mut()
        .aps_mut()
        .security_mut()
        .add_key(ApsLinkKeyEntry::new(
            PEER_IEEE,
            link_key,
            ApsKeyType::TrustCenterLinkKey,
            0,
            0x1000,
            0,
            false,
        ))
        .unwrap();
    let aps = aps_data_frame(
        0x11,
        Some((&link_key, PEER_IEEE, 0x20)),
        &[0x01, 0x03, 0x01],
    );
    receive(
        &mut port,
        ShortAddress(0x1234),
        -71,
        secured_nwk_frame(&key, NwkFrameType::Data, peer, ShortAddress(0), 0x101, &aps),
    );
    let indication = port.take_indication().expect("APS-secured indication");
    assert_eq!(indication.asdu.as_slice(), &[0x01, 0x03, 0x01]);
    assert_eq!(indication.rssi, -71);
    assert!(indication.nwk_secured && indication.aps_secured);
    assert_eq!(indication.key_source, key_source::UNIQUE_TRUST_CENTER);
    assert_eq!(port.take_indication(), None);
}

#[test]
fn joins_departures_and_aged_children_are_device_events() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);

    // Association to the NCP: the Trust Center admits it.
    let child = associate(&mut port, PEER_IEEE);
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            nwk: child.0,
            ieee: PEER_IEEE,
            parent_nwk: 0x0000,
            join_type: joined::JOIN_ASSOCIATION,
            capability: 0x80 | 0x40 | 0x08 | 0x04,
            decision: joined::ADMITTED,
            install_key: false,
        })
    );

    steps(&mut port, 10);
    assert_eq!(port.take_device_event(), None, "one decision per join");
    // The child announces a Leave with the rejoin bit: one event, not a
    // second one when the Trust Center processes the local Update-Device.
    let leave = [NwkCommandId::Leave as u8, 1 << 5];
    receive(
        &mut port,
        child,
        -60,
        secured_nwk_frame(
            &key,
            NwkFrameType::Command,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x10,
            &leave,
        ),
    );
    steps(&mut port, 6);
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Left {
            nwk: child.0,
            ieee: PEER_IEEE,
            flags: left::FLAG_REJOIN,
            reason: left::REASON_LEAVE,
        })
    );
    steps(&mut port, 10);
    assert_eq!(
        port.app().tc_ieee_by_short(child.0),
        None,
        "the Trust Center processed the departure"
    );
    assert_eq!(port.take_device_event(), None);

    // A sleepy child that stops polling ages out (End Device Timeout
    // enumeration 0: 10 s).
    let sleepy = ShortAddress(0x3344);
    let sleepy_ieee = [0xB1; 8];
    {
        let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
        assert!(nwk.restore_child(sleepy_ieee, sleepy, false, true, false, 0));
        nwk.update_address_map(sleepy, sleepy_ieee);
    }
    for _ in 0..12 {
        pollster::block_on(mac(&mut port).delay_micros(1_000_000));
        steps(&mut port, 1);
    }
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Left {
            nwk: sleepy.0,
            ieee: sleepy_ieee,
            flags: 0,
            reason: left::REASON_CHILD_TIMEOUT,
        })
    );
}

/// A NWK Rejoin Request (R22 3.4.6) from `source`, secured with the
/// network key, to the parent at `0x0000`.
fn secured_rejoin_request(
    key: &[u8; 16],
    source: (ShortAddress, [u8; 8]),
    frame_counter: u32,
    capability: u8,
) -> MacFrame {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            security: true,
            src_ieee_present: true,
            ..Default::default()
        },
        dst_addr: ShortAddress(0),
        src_addr: source.0,
        radius: 1,
        seq_number: frame_counter as u8,
        dst_ieee: None,
        src_ieee: Some(source.1),
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    let security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: source.1,
        key_seq_number: 0,
    };
    let security_len = security_header.serialize(&mut bytes[header_len..]);
    let aad_len = header_len + security_len;
    let payload = [NwkCommandId::RejoinRequest as u8, capability];
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], &payload, key, &security_header)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

/// Seconds of the parent's maintenance clock.
fn seconds<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, secs: u16) {
    let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
    nwk.tick_router_maintenance(secs);
}

/// The Leave commands sent to `device` since the history was cleared.
fn leaves_to<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    key: &[u8; 16],
    device: ShortAddress,
) -> Vec<u8> {
    mac(port)
        .tx_history()
        .iter()
        .filter(|tx| matches!(tx.dst, MacAddress::Short(_, dst) if dst == device))
        .map(|tx| decrypt_sent(key, tx.payload.as_slice()).1)
        .filter(|command| command[0] == NwkCommandId::Leave as u8)
        .map(|command| command[1])
        .collect()
}

fn is_child<A: TcApp>(port: &TcPort<A>, ieee: &[u8; 8]) -> bool {
    let nwk = port.app().device().aps().nwk();
    nwk.known_child_by_ieee(ieee).is_some()
}

/// `device` sends a secured Rejoin Request while joining is closed, fetches
/// the answer and is admitted.
fn rejoins<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    key: &[u8; 16],
    device: ShortAddress,
    counter: u32,
) {
    receive(
        port,
        device,
        -48,
        secured_rejoin_request(key, (device, PEER_IEEE), counter, 0x80 | 0x40),
    );
    child_polled(port, device, Some(true));
    steps(port, 8);
    let Some(DeviceEvent::Joined {
        nwk,
        ieee,
        join_type,
        decision,
        ..
    }) = port.take_device_event()
    else {
        panic!("it rejoined");
    };
    assert_eq!((nwk, ieee), (device.0, PEER_IEEE));
    assert_eq!(
        (join_type, decision),
        (joined::JOIN_SECURED_REJOIN, joined::ADMITTED)
    );
}

/// A sleepy device whose parent was replaced by this NCP, restored without
/// its child entry: its polls are answered with a Leave that asks it to
/// rejoin, and its secured rejoin is admitted while joining is closed.
#[test]
fn a_device_the_restore_did_not_list_as_a_child_comes_back_by_itself() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let device = ShortAddress(0x3C5B);
    mac(&mut port).clear_tx_history();

    // Not before the routers around are known.
    for _ in 0..3 {
        child_polled(&mut port, device, Some(true));
        steps(&mut port, 4);
    }
    assert_eq!(sent_to(&mut port, device), 0);

    seconds(&mut port, 180);
    child_polled(&mut port, device, Some(false));
    steps(&mut port, 4);
    assert_eq!(sent_to(&mut port, device), 0, "its receiver is off");
    child_polled(&mut port, device, Some(true));
    steps(&mut port, 4);
    // Rejoin (bit 5) and request (bit 6), not remove children (bit 7).
    assert_eq!(leaves_to(&mut port, &key, device), [0x60]);
    assert_eq!(port.take_device_event(), None, "not a departure");

    rejoins(&mut port, &key, device, 0x2000);

    // A child now: its polls are served, no further Leave.
    let sent = sent_to(&mut port, device);
    for _ in 0..4 {
        child_polled(&mut port, device, Some(false));
        steps(&mut port, 2);
    }
    assert_eq!(sent_to(&mut port, device), sent);
}

/// A child removed on purpose that slept through all Leave requests: when it
/// polls again its removal is completed, it is not asked back. Coming back
/// by itself it is a child like any other.
#[test]
fn a_removed_child_that_missed_its_leave_is_not_invited_back() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let device = ShortAddress(0x3C5B);
    seconds(&mut port, 180);
    rejoins(&mut port, &key, device, 0x2000);

    assert_eq!(port.remove_child(PEER_IEEE), Ok(true));
    for _ in 0..10 {
        steps(&mut port, 4);
        seconds(&mut port, 8);
    }
    assert!(!is_child(&port, &PEER_IEEE), "given up");
    while port.take_device_event().is_some() {}
    mac(&mut port).clear_tx_history();

    child_polled(&mut port, device, Some(false));
    steps(&mut port, 4);
    child_polled(&mut port, device, Some(true));
    steps(&mut port, 4);
    assert_eq!(leaves_to(&mut port, &key, device), [0x40], "no rejoin");

    rejoins(&mut port, &key, device, 0x3000);
    assert!(is_child(&port, &PEER_IEEE));
}

/// The restored-network case seen on hardware: a sleepy child restored
/// into the child table without a Trust Center record or key (an EZSP
/// backup) rejoins secured with the network key while joining is closed.
/// The Trust Center admits it (it proved the network key) and it stays a
/// child, instead of the removal that dropped it.
#[test]
fn a_restored_child_without_a_key_is_admitted_on_its_secured_rejoin() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let child = ShortAddress(0x3C5B);
    {
        let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
        assert!(nwk.restore_child(PEER_IEEE, child, false, true, false, 8));
        nwk.update_address_map(child, PEER_IEEE);
    }
    assert!(port.app().tc_table().device(&PEER_IEEE).is_none());

    // Capability: security capable, allocate address; sleepy RFD.
    receive(
        &mut port,
        child,
        -48,
        secured_rejoin_request(&key, (child, PEER_IEEE), 0x2000, 0x80 | 0x40),
    );
    // It polls for the Rejoin Response (indirect: the Trust Center hears
    // of the rejoin once it is delivered).
    let pan = pan(&port);
    mac(&mut port).enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
        source_address: MacAddress::Short(pan, child),
        destination_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
        lqi: 180,
        security_use: false,
        acked_without_frame_pending: false,
        ack_frame_pending: None,
    }));
    steps(&mut port, 8);
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            nwk: child.0,
            ieee: PEER_IEEE,
            parent_nwk: 0x0000,
            join_type: joined::JOIN_SECURED_REJOIN,
            capability: 0x80 | 0x40,
            decision: joined::ADMITTED,
            install_key: false,
        })
    );
    steps(&mut port, 10);
    assert_eq!(port.take_device_event(), None, "not removed afterwards");
    assert!(
        port.app()
            .device()
            .aps()
            .nwk()
            .neighbor_table()
            .children()
            .any(|entry| entry.ieee_address == PEER_IEEE && entry.network_address == child),
        "still a child at its address"
    );
    let record = *port.app().tc_table().device(&PEER_IEEE).expect("known");
    assert!(
        !record.link_key_known(),
        "its key is unknown, not the global one"
    );
    assert_eq!(port.app().tc_ieee_by_short(child.0), Some(PEER_IEEE));

    // Network-level membership only: its NWK-secured frames are served,
    // but a frame APS-secured with the default global key is not accepted
    // from it (APS does not fall back to that key for it).
    while port.take_indication().is_some() {}
    let plain = aps_data_frame(0x30, None, &[0x01, 0x02, 0x00]);
    receive(
        &mut port,
        child,
        -50,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x2001,
            &plain,
        ),
    );
    assert!(port.take_indication().is_some_and(|i| !i.aps_secured));
    let global = aps_data_frame(
        0x31,
        Some((&DEFAULT_TC_LINK_KEY, PEER_IEEE, 0x40)),
        &[0x01, 0x03, 0x00],
    );
    receive(
        &mut port,
        child,
        -50,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x2002,
            &global,
        ),
    );
    assert_eq!(port.take_indication(), None);
}

/// The Dongle Max capture of a sleepy child's secured rejoin (hil107):
///
/// 1. Rejoin Request (NWK-secured) from 0x3C5B, MAC-ACKed;
/// 2. its Data Requests 4 and 6.5 ms later are acknowledged with Frame
///    Pending = 0: the Rejoin Response is queued only ~15 ms after the
///    request, so the child turns its receiver off;
/// 3. the NCP then served the *stale* first poll and sent the response 12 ms
///    after that ACK. The child's radio acknowledged it while idle and its
///    stack dropped it (a receiver that is off hears nothing); later polls
///    found nothing, the child timed out after ~0.45 s and retried, and the
///    Trust Center had already reported the rejoin admitted.
///
/// A poll acknowledged without Frame Pending must leave the frame queued
/// (armed) for the next poll, whose ACK carries Frame Pending = 1 and which
/// the child listens after.
#[test]
fn a_rejoin_response_queued_after_a_poll_was_acked_waits_for_the_next_poll() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let pan = pan(&port);
    let child = ShortAddress(0x3C5B);
    {
        let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
        assert!(nwk.restore_child(PEER_IEEE, child, false, true, false, 8));
        nwk.update_address_map(child, PEER_IEEE);
    }
    // A poll as the parent's MAC reports it, with its ACK's Frame Pending.
    let poll = |port: &mut TcPort<_>, acked_frame_pending: bool| {
        mac(port).enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
            source_address: MacAddress::Short(pan, child),
            destination_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
            lqi: 180,
            security_use: false,
            acked_without_frame_pending: !acked_frame_pending,
            ack_frame_pending: Some(acked_frame_pending),
        }));
    };
    let to_child = |port: &mut TcPort<_>| {
        mac(port)
            .tx_history()
            .iter()
            .filter(|tx| tx.dst == MacAddress::Short(pan, child))
            .count()
    };
    fn queued<A: TcApp>(port: &mut TcPort<A>, child: ShortAddress) -> usize {
        port.app_mut()
            .device_mut()
            .aps_mut()
            .nwk_mut()
            .indirect_queue()
            .pending_count(child)
    }
    mac(&mut port).clear_tx_history();

    // (1) + (2): the request; the response is queued; then the stack
    // serves a poll that the radio had acknowledged before the response
    // existed (FP = 0).
    receive(
        &mut port,
        child,
        -33,
        secured_rejoin_request(&key, (child, PEER_IEEE), 1227, 0x80),
    );
    assert_eq!(queued(&mut port, child), 1, "the Rejoin Response is queued");
    poll(&mut port, false);
    steps(&mut port, 4);
    assert_eq!(to_child(&mut port), 0, "nothing after an ACK without FP");
    assert_eq!(queued(&mut port, child), 1, "the Rejoin Response waits");
    assert!(
        mac(&mut port)
            .indirect_pending_history()
            .iter()
            .rev()
            .find(|(address, _)| *address == MacAddress::Short(pan, child))
            .is_some_and(|(_, armed)| *armed),
        "Frame Pending stays armed for the next poll"
    );
    assert_eq!(port.take_device_event(), None, "not delivered yet");

    // (3): the next poll is acknowledged with FP = 1 and gets the response.
    poll(&mut port, true);
    steps(&mut port, 4);
    assert_eq!(to_child(&mut port), 1, "delivered at the next poll");
    assert_eq!(queued(&mut port, child), 0);
    let response: Vec<u8> = mac(&mut port)
        .tx_history()
        .iter()
        .find(|tx| tx.dst == MacAddress::Short(pan, child))
        .map(|tx| tx.payload.as_slice().to_vec())
        .unwrap();
    let (header, _) = NwkHeader::parse(&response).unwrap();
    assert_eq!(header.frame_control.frame_type, NwkFrameType::Command as u8);
    assert_eq!(header.dst_ieee, Some(PEER_IEEE));
    // The Trust Center hears of the rejoin once the response is delivered.
    steps(&mut port, 6);
    assert!(matches!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            nwk: 0x3C5B,
            join_type: joined::JOIN_SECURED_REJOIN,
            decision: joined::ADMITTED,
            ..
        })
    ));
    // The child is an authenticated child (the secured rejoin proved the
    // network key): it never expires as unauthenticated.
    assert!(
        port.app()
            .device()
            .aps()
            .nwk()
            .neighbor_table()
            .children()
            .any(|entry| entry.network_address == child
                && entry.relationship == zigbee_nwk::neighbor::Relationship::Child)
    );
    // Its Device_annce (broadcast through its parent, the NCP) reaches the
    // host as an indication (spec 7.4: forwarded unchanged), with the
    // last hop's RSSI.
    while port.take_indication().is_some() {}
    let annce = device_annce_frame(&key, child, PEER_IEEE, 0x80, 1228);
    receive(&mut port, child, -22, annce);
    steps(&mut port, 4);
    let indication = port.take_indication().expect("Device_annce for the host");
    assert_eq!(
        (
            indication.cluster,
            indication.profile,
            indication.dst_ep,
            indication.dst_mode,
            indication.dst
        ),
        (0x0013, 0, 0, 0x0F, 0xFFFD)
    );
    assert_eq!(indication.src_ieee, Some(PEER_IEEE));
    assert!(!indication.handled_by_ncp);
    assert_eq!(indication.rssi, -22);
    assert_eq!(&indication.asdu[1..3], &child.0.to_le_bytes());
}

/// A ZDO Device_annce (`0x0013`) from `child`, NWK-broadcast to `0xFFFD`
/// through its parent.
fn device_annce_frame(
    key: &[u8; 16],
    child: ShortAddress,
    ieee: [u8; 8],
    capability: u8,
    frame_counter: u32,
) -> MacFrame {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Broadcast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(0),
        cluster_id: Some(0x0013),
        profile_id: Some(0),
        src_endpoint: Some(0),
        aps_counter: 0x44,
        ..Default::default()
    };
    let mut aps = [0u8; 64];
    let len = header.serialize(&mut aps);
    let mut payload = vec![0x21];
    payload.extend_from_slice(&child.0.to_le_bytes());
    payload.extend_from_slice(&ieee);
    payload.push(capability);
    aps[len..len + payload.len()].copy_from_slice(&payload);
    secured_nwk_frame(
        key,
        NwkFrameType::Data,
        (child, ieee),
        ShortAddress(0xFFFD),
        frame_counter,
        &aps[..len + payload.len()],
    )
}

#[test]
fn ack_request_confirms_wait_for_the_aps_ack_outcome() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let child = associate(&mut port, PEER_IEEE);
    while port.take_device_event().is_some() {}

    let request = |req_tid, tx_options| DataRequest {
        req_tid,
        dst: Destination::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0006,
        tx_options,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x01, 0x07, 0x02]).unwrap(),
    };

    // Without ack_request: confirmed at once.
    let confirm = pollster::block_on(port.send(&request(1, 0))).unwrap();
    assert!(!confirm.deferred());
    assert_eq!(port.take_data_confirm(), None);

    // With it: deferred until the APS ACK, while the stack keeps stepping.
    let confirm = pollster::block_on(port.send(&request(2, 0x01))).unwrap();
    assert!(confirm.deferred());
    assert_eq!(confirm.dst_nwk, child.0);
    steps(&mut port, 2);
    assert_eq!(port.take_data_confirm(), None, "no ACK yet");
    receive(
        &mut port,
        child,
        -50,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x20,
            &aps_ack_frame(confirm.aps_counter),
        ),
    );
    let done = port.take_data_confirm().expect("ACK outcome");
    assert_eq!(done.req_tid, 2);
    assert_eq!(
        done.confirm,
        DataConfirm {
            zb_status: 0,
            aps_counter: confirm.aps_counter,
            dst_nwk: child.0,
            flags: DataConfirm::FLAG_ACK_RECEIVED,
        }
    );

    // No ACK: the APS retries run out (apscMaxFrameRetries windows).
    let confirm = pollster::block_on(port.send(&request(3, 0x01))).unwrap();
    assert!(confirm.deferred());
    for _ in 0..4 {
        assert_eq!(port.take_data_confirm(), None);
        pollster::block_on(mac(&mut port).delay_micros(zigbee_aps::APS_ACK_WAIT_DURATION_US));
        steps(&mut port, 2);
    }
    let done = port.take_data_confirm().expect("NO_ACK outcome");
    assert_eq!(done.req_tid, 3);
    assert_eq!((done.confirm.zb_status, done.confirm.flags), (0xA7, 0));
    assert_eq!(port.take_data_confirm(), None);

    // A pending send fails when the network is reset.
    let confirm = pollster::block_on(port.send(&request(4, 0x01))).unwrap();
    assert!(confirm.deferred());
    pollster::block_on(port.leave_reset(false)).unwrap();
    let done = port.take_data_confirm().expect("reset outcome");
    assert_eq!((done.req_tid, done.confirm.zb_status), (4, 0xA7));
}

/// `zb_status` uses the R22 values: APS Table 2-27 for APS outcomes, and the
/// NLDE-DATA.confirm status for a route failure (R22 2.2.4.1.2).
#[test]
fn data_confirm_statuses_follow_r22() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let request = |req_tid, dst| DataRequest {
        req_tid,
        dst,
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0006,
        tx_options: 0,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x01, 0x07, 0x02]).unwrap(),
    };
    let zb_status = |result| match result {
        Ok(confirm) => confirm,
        Err(OpError::Zigbee(status)) => status,
        Err(other) => panic!("not a Zigbee outcome: {other:?}"),
    };

    // An IEEE destination missing from the address map: NO_SHORT_ADDRESS.
    let unknown_ieee = pollster::block_on(port.send(&request(1, Destination::Ieee([0xC3; 8]))))
        .map(|confirm| confirm.zb_status);
    assert_eq!(zb_status(unknown_ieee), 0xA9);

    // A unicast nobody routes: NWK ROUTE_DISCOVERY_FAILED, passed through.
    let unroutable = pollster::block_on(port.send(&request(2, Destination::Nwk(0x7777))))
        .map(|confirm| confirm.zb_status);
    assert_eq!(zb_status(unroutable), 0xD0);
}

/// Spec 7.3 `tx_options` bit5 / sleepy children: a read sent right after a
/// 30 s long-polling child's poll stays queued until its next poll, and the
/// confirm waits for the APS ACK that follows — instead of NO_ACK after the
/// fixed ~6 s of APS retries while the frame expired in the 8 s queue.
#[test]
fn a_long_polling_sleepy_child_is_reached_at_its_next_poll() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let pan = pan(&port);
    let child = ShortAddress(0x3344);
    let child_ieee = [0xB1; 8];
    {
        let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
        assert!(nwk.restore_child(child_ieee, child, false, true, false, 8));
        nwk.update_address_map(child, child_ieee);
    }
    let poll = |port: &mut TcPort<_>| {
        mac(port).enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
            source_address: MacAddress::Short(pan, child),
            destination_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
            lqi: 180,
            security_use: false,
            acked_without_frame_pending: false,
            ack_frame_pending: None,
        }));
        steps(port, 1);
    };
    let wait_secs = |port: &mut TcPort<_>, secs: u32| {
        for _ in 0..secs {
            pollster::block_on(mac(port).delay_micros(1_000_000));
            steps(port, 1);
        }
    };
    // Two long polls teach the NCP the child's 30 s interval.
    poll(&mut port);
    wait_secs(&mut port, 30);
    poll(&mut port);

    let request = DataRequest {
        req_tid: 7,
        dst: Destination::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0000,
        tx_options: 0x21,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x00, 0x01, 0x00, 0x04, 0x00]).unwrap(),
    };
    let to_child = |port: &mut TcPort<_>| {
        mac(port)
            .tx_history()
            .iter()
            .filter(|tx| tx.dst == MacAddress::Short(pan, child))
            .count()
    };
    let sent = to_child(&mut port);
    let confirm = pollster::block_on(port.send(&request)).unwrap();
    assert!(confirm.deferred());
    wait_secs(&mut port, 29);
    assert_eq!(port.take_data_confirm(), None, "still waiting for the poll");
    assert_eq!(
        to_child(&mut port),
        sent,
        "nothing went to the child before its poll"
    );

    poll(&mut port);
    let delivered_indirect = mac(&mut port).tx_history().last().unwrap().indirect;
    assert_eq!(to_child(&mut port), sent + 1, "delivered at the poll");
    assert!(delivered_indirect, "as the indirect transaction");
    assert_eq!(
        port.app_mut()
            .device_mut()
            .aps_mut()
            .nwk_mut()
            .indirect_queue()
            .pending_count(child),
        0,
        "and no APS retry was queued beside it"
    );
    receive(
        &mut port,
        child,
        -60,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, child_ieee),
            ShortAddress(0),
            0x30,
            &aps_ack_frame(confirm.aps_counter),
        ),
    );
    let done = port.take_data_confirm().expect("ACK outcome");
    assert_eq!(done.req_tid, 7);
    assert_eq!(done.confirm.zb_status, 0);
    assert_eq!(done.confirm.flags, DataConfirm::FLAG_ACK_RECEIVED);
}

/// The channel is busy when the host's unicast to an always-on device goes
/// out: the NCP repeats it, and the host waits for the APS outcome. Without an
/// ACK request nobody would repeat it, and the host is told at once.
#[test]
fn a_unicast_on_a_busy_channel_is_repeated_for_the_host() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let device = ShortAddress(0x3344);
    let device_ieee = [0xB1; 8];
    let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
    assert!(nwk.restore_child(device_ieee, device, true, true, false, 8));
    let mut request = DataRequest {
        req_tid: 7,
        dst: Destination::Nwk(device.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0006,
        tx_options: 0x00,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x01, 0x01, 0x02]).unwrap(),
    };
    let sent = sent_to(&mut port, device);
    mac(&mut port).set_busy_channel(1);
    assert_eq!(
        pollster::block_on(port.send(&request)).unwrap_err(),
        OpError::Zigbee(0xD1)
    );

    request.tx_options = 0x01;
    mac(&mut port).set_busy_channel(1);
    let confirm = pollster::block_on(port.send(&request)).unwrap();
    assert!(confirm.deferred());
    assert_eq!(sent_to(&mut port, device), sent, "nothing went on air");
    run_seconds(&mut port, 2);
    assert_eq!(sent_to(&mut port, device), sent + 1, "the repeat");
    assert_eq!(port.take_data_confirm(), None);
    receive(
        &mut port,
        device,
        -60,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (device, device_ieee),
            ShortAddress(0),
            0x30,
            &aps_ack_frame(confirm.aps_counter),
        ),
    );
    let done = port.take_data_confirm().expect("the outcome");
    assert_eq!(done.confirm.flags, DataConfirm::FLAG_ACK_RECEIVED);

    // Busy for good: no refusal, but no ACK.
    mac(&mut port).set_busy_channel(u32::MAX);
    assert!(pollster::block_on(port.send(&request)).unwrap().deferred());
    run_seconds(&mut port, 9);
    let done = port.take_data_confirm().expect("the outcome");
    assert_eq!(done.confirm.zb_status, 0xA7, "NO_ACK");
    let aps = port.app_mut().device_mut().aps_mut();
    assert_eq!(
        (aps.consecutive_ack_failures(), aps.unsent_unicasts()),
        (0, 1)
    );

    // Only the last repeat went out: NO_ACK, and the device did not answer.
    mac(&mut port).set_busy_channel(3);
    assert!(pollster::block_on(port.send(&request)).unwrap().deferred());
    run_seconds(&mut port, 9);
    let done = port.take_data_confirm().expect("the outcome");
    assert_eq!(done.confirm.zb_status, 0xA7, "NO_ACK");
    let aps = port.app_mut().device_mut().aps_mut();
    assert_eq!(
        (aps.consecutive_ack_failures(), aps.unsent_unicasts()),
        (1, 1)
    );
}

/// Spec 7.3, sleepy children: once the child took the frame, the plain
/// `apscAckWaitDuration` counts, also in the first minutes after a restart,
/// when a frame that waits is held for up to 64 s. The host waited over four
/// minutes for the outcome before.
#[test]
fn the_outcome_is_known_soon_after_a_sleepy_child_took_the_frame() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let child = sleepy_child(&mut port, 0x3344, [0xB1; 8]);
    let sent = sent_to(&mut port, child);
    let request = DataRequest {
        req_tid: 7,
        dst: Destination::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0000,
        tx_options: 0x21,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x00, 0x01, 0x00, 0x04, 0x00]).unwrap(),
    };
    assert!(pollster::block_on(port.send(&request)).unwrap().deferred());
    // It polls every second, and none of its APS ACKs arrives.
    let mut done = None;
    let mut secs = 0;
    while done.is_none() && secs < 30 {
        child_polled(&mut port, child, None);
        run_seconds(&mut port, 1);
        done = port.take_data_confirm();
        secs += 1;
    }
    assert_eq!(done.expect("the outcome").confirm.zb_status, 0xA7, "NO_ACK");
    assert!(secs <= 13, "after {secs} s");
    assert_eq!(
        sent_to(&mut port, child),
        sent + 4,
        "one frame, three repeats"
    );
}

/// After a restart, requests to children that do not poll any more take every
/// transaction of the host and every place in the queue, for the time one
/// frame is held (65.5 s), and no longer: four times that before. Then a child
/// that polls is served again.
#[test]
fn children_that_do_not_poll_block_the_others_for_one_hold_only() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let request = |child: ShortAddress| DataRequest {
        req_tid: child.0,
        dst: Destination::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0000,
        tx_options: 0x01,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x00, 0x01, 0x00, 0x04, 0x00]).unwrap(),
    };
    let child = sleepy_child(&mut port, 0x3344, [0xB1; 8]);
    let slots = port.ack_slots_available().unwrap();
    // Two requests for each of them.
    let silent: Vec<ShortAddress> = (0..slots as u8 / 2)
        .map(|n| sleepy_child(&mut port, 0x4000 + u16::from(n), [0xC0 + n; 8]))
        .collect();
    for silent in silent.iter().chain(&silent) {
        assert!(
            pollster::block_on(port.send(&request(*silent)))
                .unwrap()
                .deferred()
        );
    }
    let mut secs = 0;
    let mut outcomes = 0;
    while port.ack_slots_available() != Some(slots) && secs < 300 {
        child_polled(&mut port, child, None);
        run_seconds(&mut port, 1);
        secs += 1;
        while let Some(done) = port.take_data_confirm() {
            assert_eq!(done.confirm.zb_status, 0xA7, "NO_ACK");
            outcomes += 1;
        }
    }
    assert!((65..=67).contains(&secs), "after {secs} s");
    assert_eq!(outcomes, slots);
    mac(&mut port).clear_tx_history();
    pollster::block_on(port.send(&request(child))).unwrap();
    child_polled(&mut port, child, None);
    run_seconds(&mut port, 1);
    assert_eq!(sent_to(&mut port, child), 1);
}

// ── The host side (ZRHP over an in-memory pipe) ────────────────────

#[derive(Default)]
struct Pipe {
    to_ncp: VecDeque<u8>,
    to_host: Vec<u8>,
}

impl HostTransport for Pipe {
    fn read(&mut self, buf: &mut [u8]) -> usize {
        let n = buf.len().min(self.to_ncp.len());
        for slot in &mut buf[..n] {
            *slot = self.to_ncp.pop_front().unwrap();
        }
        n
    }
    fn write(&mut self, data: &[u8]) -> usize {
        self.to_host.extend_from_slice(data);
        data.len()
    }
    fn info(&self) -> TransportInfo {
        TransportInfo {
            kind: 1,
            baud: 0,
            flow_control: false,
        }
    }
}

#[derive(Debug, Clone)]
struct Received {
    kind: Kind,
    msg_id: u16,
    tid: u16,
    payload: Vec<u8>,
}

impl Received {
    fn raw(&self) -> RawMessage<'_> {
        RawMessage {
            header: MsgHeader {
                kind: self.kind,
                retry: false,
                msg_id: self.msg_id,
                tid: self.tid,
                len: self.payload.len() as u16,
            },
            payload: &self.payload,
        }
    }
}

struct Host {
    link: Link<32, 32>,
    queues: EndpointQueues<4096>,
    tid: u16,
    inbox: Vec<Received>,
}

impl Host {
    fn new(now: u64) -> Self {
        let mut link = Link::new(LinkConfig::desktop_host(), 0x1A2B_3C4D);
        link.open(now, zigbee_zrhp::frame::ResetReason::HostOpen);
        Self {
            link,
            queues: EndpointQueues::new(),
            tid: 0,
            inbox: Vec::new(),
        }
    }

    fn request<'a, T: zigbee_zrhp::codec::Wire<'a> + zigbee_zrhp::msg::MessageDef>(
        &mut self,
        body: &T,
    ) -> u16 {
        self.tid += 1;
        self.queues.request(self.tid, body).unwrap();
        self.tid
    }

    fn pump(&mut self, now: u64, pipe: &mut Pipe) {
        let bytes = std::mem::take(&mut pipe.to_host);
        let mut offset = 0;
        loop {
            offset += self.link.push_rx(&bytes[offset..], now);
            while let Some(event) = self.link.poll_event() {
                if let LinkEvent::Data { payload, .. } = event {
                    for message in Batch::parse(payload).unwrap().iter() {
                        self.inbox.push(Received {
                            kind: message.header.kind,
                            msg_id: message.header.msg_id,
                            tid: message.header.tid,
                            payload: message.payload.to_vec(),
                        });
                    }
                }
            }
            if offset >= bytes.len() {
                break;
            }
        }
        let mut tx = [0u8; TX_BUFFER_LEN];
        while let Some(n) = self.link.poll_transmit(now, &mut self.queues, &mut tx) {
            pipe.to_ncp.extend(&tx[..n]);
        }
    }

    fn status(&mut self, tid: u16) -> u8 {
        self.response(tid).payload[0]
    }

    fn response(&mut self, tid: u16) -> Received {
        let index = self
            .inbox
            .iter()
            .position(|m| m.kind == Kind::Response && m.tid == tid)
            .unwrap_or_else(|| panic!("no response to tid {tid}: {:?}", self.inbox));
        self.inbox.remove(index)
    }

    fn event(&mut self, msg_id: u16) -> Option<Received> {
        let index = self
            .inbox
            .iter()
            .position(|m| m.kind == Kind::Event && m.msg_id == msg_id)?;
        Some(self.inbox.remove(index))
    }
}

fn identity() -> NcpIdentity {
    NcpIdentity {
        fw_version: "test",
        build_id: [0; 8],
        chip: 1,
        chip_rev: 0,
        flash_size: 4 * 1024 * 1024,
        board: "pipe",
        product: "test",
        reset_reason: 1,
        key_export: true,
        max_children: 64,
        max_tc_devices: 256,
        stack_allowed: true,
    }
}

struct Session {
    ncp: Ncp<8>,
    host: Host,
    pipe: Pipe,
    log: LogRing<8>,
    now: u64,
    /// The negotiated `{id, value}` capacities.
    capacities: Vec<(u8, u32)>,
}

impl Session {
    fn negotiated<A: TcApp>(port: &mut TcPort<A>) -> Self {
        Self::negotiated_with(port, 0).0
    }

    /// A session negotiated with `host_caps`; also returns the `ncp_caps`.
    fn negotiated_with<A: TcApp>(port: &mut TcPort<A>, host_caps: u64) -> (Self, u64) {
        let now = 1_000;
        let mut session = Self {
            ncp: Ncp::new(identity(), 0xC0FF_EE02, now),
            host: Host::new(now),
            pipe: Pipe::default(),
            log: LogRing::new(),
            now,
            capacities: Vec::new(),
        };
        let negotiate = session.host.request(&SysNegotiateReq {
            major_min: 1,
            major_max: 1,
            host_caps,
            name: Bytes8(b"pipe-host"),
        });
        session.exchange(port);
        let index = session
            .host
            .inbox
            .iter()
            .position(|m| m.kind == Kind::Response && m.tid == negotiate)
            .unwrap();
        let response = session.host.inbox.remove(index);
        let negotiated: SysNegotiateRsp = response
            .raw()
            .decode_response::<SysNegotiateRsp>()
            .unwrap()
            .body
            .unwrap();
        assert_eq!(negotiated.capacity(8), Some(8), "max_host_endpoints");
        session.capacities = negotiated
            .capacities
            .iter()
            .map(|capacity| (capacity.id, capacity.value))
            .collect();
        (session, negotiated.ncp_caps)
    }

    fn exchange<A: TcApp>(&mut self, port: &mut TcPort<A>) {
        for _ in 0..8 {
            self.now += 1_000;
            self.host.pump(self.now, &mut self.pipe);
            assert!(
                self.ncp
                    .service(self.now, &mut self.pipe, port, &self.log)
                    .is_none()
            );
            let mut drove = false;
            while pollster::block_on(self.ncp.drive(port, || 0)) {
                drove = true;
            }
            // As the serve loop does without a host wake-up: host work ends
            // the idle period, and the host is polled every `HOST_POLL_US`.
            if self.ncp.take_host_activity() || drove {
                port.note_activity();
            }
            port.limit_next_wait(Some(HOST_POLL_US as u32));
            if port.running() {
                pollster::block_on(port.step()).unwrap();
            }
            self.ncp.service(self.now, &mut self.pipe, port, &self.log);
            self.host.pump(self.now, &mut self.pipe);
        }
    }
}

fn add_endpoint(ep: u8, in_clusters: &[u16]) -> NwkAddEndpoint<'_> {
    NwkAddEndpoint {
        ep,
        profile: PROFILE_HOME_AUTOMATION,
        device_id: 0x0005,
        version: 1,
        in_clusters: List::new(in_clusters),
        out_clusters: List::new(&[]),
    }
}

fn zdo_endpoints<A: TcApp>(port: &TcPort<A>) -> Vec<u8> {
    port.app()
        .device()
        .bdb()
        .zdo()
        .endpoints()
        .iter()
        .map(|descriptor| descriptor.endpoint)
        .collect()
}

#[test]
fn host_endpoints_are_registered_with_the_zdo_server_and_cleared() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(
        zdo_endpoints(&port),
        [1, 242],
        "the product profile's endpoint and the NCP's Green Power combo"
    );

    // Endpoint 1 replaces the profile's; 2..=8 are added; a 9th is refused.
    let clusters = [0x0000, 0x0006];
    let mut tids = Vec::new();
    for ep in 1..=9 {
        tids.push(session.host.request(&add_endpoint(ep, &clusters)));
    }
    let invalid = session.host.request(&add_endpoint(0, &clusters));
    let too_many = session.host.request(&add_endpoint(242, &[0; 17]));
    let again = session.host.request(&add_endpoint(3, &[0x0300]));
    session.exchange(&mut port);
    for (ep, tid) in (1..=9).zip(tids) {
        let expected = if ep == 9 {
            Status::NoSpace
        } else {
            Status::Success
        };
        assert_eq!(session.host.status(tid), expected.to_u8(), "endpoint {ep}");
    }
    assert_eq!(
        session.host.status(invalid),
        Status::InvalidParameter.to_u8()
    );
    assert_eq!(
        session.host.status(too_many),
        Status::InvalidParameter.to_u8()
    );
    assert_eq!(session.host.status(again), Status::Success.to_u8());
    assert_eq!(zdo_endpoints(&port), [1, 242, 2, 3, 4, 5, 6, 7, 8]);
    let zdo = port.app().device().bdb().zdo();
    assert_eq!(zdo.find_endpoint(1).unwrap().device_id, 0x0005);
    assert_eq!(zdo.find_endpoint(3).unwrap().input_clusters, [0x0300]);

    // NWK_LEAVE_RESET keeping registrations (flags bit1), then without.
    let keep = session.host.request(&NwkLeaveReset { flags: 0x02 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(keep), Status::Success.to_u8());
    assert_eq!(zdo_endpoints(&port), [1, 242, 2, 3, 4, 5, 6, 7, 8]);
    let clear = session.host.request(&NwkLeaveReset { flags: 0 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(clear), Status::Success.to_u8());
    assert_eq!(zdo_endpoints(&port), [242], "the NCP keeps its own");
}

fn manufacturer_code<A: TcApp>(port: &TcPort<A>) -> u16 {
    port.app()
        .device()
        .bdb()
        .zdo()
        .node_descriptor()
        .manufacturer_code
}

/// `NWK_SET_MANUFACTURER_CODE` sets the code the NCP's ZDO server answers
/// a `Node_Desc_req` with (LUMI devices check it while they join); it is
/// volatile and survives `NWK_LEAVE_RESET`.
#[test]
fn the_manufacturer_code_is_the_node_descriptor_s() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(manufacturer_code(&port), 0x0000, "the image's");

    let lumi = session
        .host
        .request(&NwkSetManufacturerCode { code: 0x115F });
    session.exchange(&mut port);
    assert_eq!(session.host.status(lumi), Status::Success.to_u8());
    assert_eq!(manufacturer_code(&port), 0x115F);
    let descriptor = *port.app().device().bdb().zdo().node_descriptor();
    let mut wire = [0u8; 13];
    descriptor.serialize(&mut wire).unwrap();
    assert_eq!(wire[3..5], [0x5F, 0x11], "Node_Desc_rsp carries it");

    let keep = session.host.request(&NwkLeaveReset { flags: 0x02 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(keep), Status::Success.to_u8());
    assert_eq!(manufacturer_code(&port), 0x115F);

    let back = session
        .host
        .request(&NwkSetManufacturerCode { code: 0x0000 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(back), Status::Success.to_u8());
    assert_eq!(manufacturer_code(&port), 0x0000);
}

#[test]
fn the_host_receives_the_deferred_confirm_after_the_aps_ack() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let child = associate(&mut port, PEER_IEEE);
    let mut session = Session::negotiated(&mut port);

    let mut request = ApsDataRequest {
        dst: ApsDst::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0006,
        tx_options: 0x01,
        radius: 0,
        non_member_radius: 0,
        priority: 1,
        relays: None,
        alias: None,
        asdu: &[0x01, 0x08, 0x02],
    };
    let acked = session.host.request(&request);
    session.exchange(&mut port);
    assert_eq!(session.host.status(acked), Status::Success.to_u8());
    assert!(
        session.host.event(ids::EVT_APS_DATA_CONFIRM).is_none(),
        "the confirm waits for the APS ACK"
    );
    // The frame is NWK-encrypted on air: take its APS counter from the
    // NCP's ACK tracking.
    let aps_counter = port
        .app()
        .device()
        .aps()
        .last_ack_handle()
        .expect("the unicast awaits its ACK")
        .aps_counter();
    receive(
        &mut port,
        child,
        -50,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x30,
            &aps_ack_frame(aps_counter),
        ),
    );
    session.exchange(&mut port);
    let confirm = session
        .host
        .event(ids::EVT_APS_DATA_CONFIRM)
        .expect("EVT_APS_DATA_CONFIRM");
    let confirm: EvtApsDataConfirm = confirm.raw().decode().unwrap();
    assert_eq!(
        (
            confirm.req_tid,
            confirm.status,
            confirm.zb_status,
            confirm.flags
        ),
        (acked, 0, 0, 0x01)
    );
    assert_eq!(confirm.aps_counter, aps_counter);

    // Without ack_request the confirm follows the transmission.
    request.tx_options = 0;
    let plain = session.host.request(&request);
    session.exchange(&mut port);
    assert_eq!(session.host.status(plain), Status::Success.to_u8());
    let confirm = session.host.event(ids::EVT_APS_DATA_CONFIRM).unwrap();
    let confirm: EvtApsDataConfirm = confirm.raw().decode().unwrap();
    assert_eq!((confirm.req_tid, confirm.flags), (plain, 0));
}

/// More acknowledged unicasts to a sleepy child than the APS ACK table tracks
/// for the host: the excess is answered `BUSY` at once (nothing is evicted,
/// so no accepted request ends `NOT_DELIVERED` while its frame may still be
/// delivered), the accepted ones go out in order, and once their ACKs are
/// in the refused ones fit again. Before the fix the NCP accepted 16 against
/// an 8-entry table and evicted the oldest (hub HIL, ncp-v0.1.4-rc.1).
#[test]
fn acked_unicasts_beyond_the_ack_table_are_busy_never_evicted() {
    use ncp_coordinator_app::ncp::MAX_APS_INFLIGHT;
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let child = sleepy_child(&mut port, 0x3C5B, PEER_IEEE);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(port.ack_slots_available(), Some(MAX_APS_INFLIGHT));

    let request = ApsDataRequest {
        dst: ApsDst::Nwk(child.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0000,
        tx_options: 0x01,
        radius: 0,
        non_member_radius: 0,
        priority: 1,
        relays: None,
        alias: None,
        asdu: &[0x00, 0x01, 0x00, 0x04, 0x00],
    };
    let total = MAX_APS_INFLIGHT + 4;
    let tids: Vec<u16> = (0..total).map(|_| session.host.request(&request)).collect();
    session.exchange(&mut port);
    let statuses: Vec<u8> = tids.iter().map(|&tid| session.host.status(tid)).collect();
    let mut expected = vec![Status::Success.to_u8(); MAX_APS_INFLIGHT];
    expected.extend([Status::Busy.to_u8(); 4]);
    assert_eq!(
        statuses, expected,
        "the first {MAX_APS_INFLIGHT} accepted, the rest BUSY"
    );
    assert!(
        session.host.event(ids::EVT_APS_DATA_CONFIRM).is_none(),
        "every accepted request still awaits its APS ACK"
    );
    assert_eq!(port.ack_slots_available(), Some(0));
    assert_eq!(
        port.app().device().aps().ack_slots_free(),
        zigbee_aps::APS_ACK_STACK_RESERVE,
        "the stack keeps its reserve"
    );

    // The child's APS ACKs, newest first: each is matched by its counter.
    let last = port
        .app()
        .device()
        .aps()
        .last_ack_handle()
        .expect("tracked")
        .aps_counter();
    let first = last.wrapping_sub(MAX_APS_INFLIGHT as u8 - 1);
    for (index, offset) in (0..MAX_APS_INFLIGHT as u8).rev().enumerate() {
        receive(
            &mut port,
            child,
            -50,
            secured_nwk_frame(
                &key,
                NwkFrameType::Data,
                (child, PEER_IEEE),
                ShortAddress(0),
                0x40 + index as u32,
                &aps_ack_frame(first.wrapping_add(offset)),
            ),
        );
    }
    session.exchange(&mut port);
    let mut confirms = Vec::new();
    while let Some(event) = session.host.event(ids::EVT_APS_DATA_CONFIRM) {
        confirms.push(event.raw().decode::<EvtApsDataConfirm>().unwrap());
    }
    assert_eq!(confirms.len(), MAX_APS_INFLIGHT);
    for confirm in &confirms {
        let position = tids.iter().position(|&tid| tid == confirm.req_tid).unwrap();
        assert_eq!(
            (confirm.status, confirm.zb_status, confirm.flags),
            (0, 0, 0x01),
            "request {position} delivered, never NOT_DELIVERED"
        );
        // Sent in the order accepted: the APS counters follow the requests.
        assert_eq!(confirm.aps_counter, first.wrapping_add(position as u8));
    }

    // The table is free again: the refused requests fit now.
    assert_eq!(port.ack_slots_available(), Some(MAX_APS_INFLIGHT));
    let retry = session.host.request(&request);
    session.exchange(&mut port);
    assert_eq!(session.host.status(retry), Status::Success.to_u8());
}

/// `EVT_PERMIT_JOIN_STATE` (7.2): opening, re-arming (here by the stack,
/// as a `Mgmt_Permit_Joining_req` from the network does), expiry and every
/// `NWK_PERMIT_JOIN` are reported; the per-second countdown is not.
#[test]
fn permit_join_state_follows_open_rearm_and_expiry() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    let states = |session: &mut Session| -> Vec<u8> {
        let mut out = Vec::new();
        while let Some(event) = session.host.event(ids::EVT_PERMIT_JOIN_STATE) {
            out.push(
                event
                    .raw()
                    .decode::<EvtPermitJoinState>()
                    .unwrap()
                    .remaining_s,
            );
        }
        out
    };
    assert_eq!(states(&mut session), [0u8; 0], "closed: nothing to report");

    let open = session.host.request(&NwkPermitJoin {
        duration_s: 5,
        target: 0x0000,
        flags: 0,
    });
    session.exchange(&mut port);
    assert_eq!(session.host.status(open), Status::Success.to_u8());
    assert_eq!(states(&mut session), [5]);

    // Counting down: silent.
    for _ in 0..2 {
        pollster::block_on(mac(&mut port).delay_micros(1_000_000));
        session.exchange(&mut port);
    }
    assert!(port.permit_join_remaining_s() < 5);
    assert_eq!(states(&mut session), [0u8; 0]);

    // Re-armed outside NWK_PERMIT_JOIN (a Mgmt_Permit_Joining_req).
    pollster::block_on(port.permit_join(30, 0x0000)).unwrap();
    session.exchange(&mut port);
    assert_eq!(states(&mut session), [30]);

    // Expiry.
    for _ in 0..32 {
        pollster::block_on(mac(&mut port).delay_micros(1_000_000));
        session.exchange(&mut port);
    }
    assert_eq!(port.permit_join_remaining_s(), 0);
    assert_eq!(states(&mut session), [0]);

    // A host close while closed still answers with the state.
    let close = session.host.request(&NwkPermitJoin {
        duration_s: 0,
        target: 0x0000,
        flags: 0,
    });
    session.exchange(&mut port);
    assert_eq!(session.host.status(close), Status::Success.to_u8());
    assert_eq!(states(&mut session), [0]);

    // A new session learns an open window once.
    pollster::block_on(port.permit_join(60, 0x0000)).unwrap();
    let mut again = Session::negotiated(&mut port);
    again.exchange(&mut port);
    let reported = states(&mut again);
    assert_eq!(reported.len(), 1);
    assert!(reported[0] > 50);
}

/// A backup and `TBL_READ` vouch only for authenticated children. A device
/// that associated to the NCP but has not proved the network key yet (a
/// provisional child, which ages out after 10 s) is not exported with a
/// child block: a restore would otherwise install it as an authenticated
/// child with a full End Device Timeout window. Its first secured frame
/// makes it a child, exported with the default timeout.
#[test]
fn a_provisional_child_is_not_exported_as_a_child() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let child = associate(&mut port, PEER_IEEE);
    assert!(
        port.app()
            .device()
            .aps()
            .nwk()
            .child_is_unauthenticated(child),
        "no network-key proof yet"
    );
    let view = (0..)
        .map_while(|index| port.device(index))
        .find(|view| view.ieee == PEER_IEEE);
    assert!(
        view.is_none_or(|view| view.child.is_none()),
        "a provisional child is not vouched for: {view:?}"
    );

    // Its first NWK-secured frame proves the key.
    let aps = aps_data_frame(0x20, None, &[0x01, 0x02, 0x00]);
    receive(
        &mut port,
        child,
        -50,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (child, PEER_IEEE),
            ShortAddress(0),
            0x30,
            &aps,
        ),
    );
    assert!(
        !port
            .app()
            .device()
            .aps()
            .nwk()
            .child_is_unauthenticated(child)
    );
    let view = (0..)
        .map_while(|index| port.device(index))
        .find(|view| view.ieee == PEER_IEEE)
        .expect("an authenticated child is listed");
    assert_eq!(view.nwk, Some(child.0));
    assert_eq!(
        view.child,
        Some((
            0x80 | 0x40 | 0x08 | 0x04,
            zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT
        ))
    );
}

// ── EVT_CHILD_POLL (spec 7.2) ───────────────────────────────────────

/// A sleepy end-device child of the NCP (as a restore leaves it).
fn sleepy_child<A: TcApp>(port: &mut TcPort<A>, short: u16, ieee: [u8; 8]) -> ShortAddress {
    let child = ShortAddress(short);
    let nwk = port.app_mut().device_mut().aps_mut().nwk_mut();
    assert!(nwk.restore_child(ieee, child, false, true, false, 8));
    child
}

/// A MAC Data Request of `child` as the parent's MAC reports it: `ack` the
/// Frame Pending of its ACK, `None` when the MAC does not report it.
fn child_polled<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    child: ShortAddress,
    ack: Option<bool>,
) {
    let pan = pan(port);
    mac(port).enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
        source_address: MacAddress::Short(pan, child),
        destination_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
        lqi: 180,
        security_use: false,
        acked_without_frame_pending: ack == Some(false),
        ack_frame_pending: ack,
    }));
}

fn child_poll_events(session: &mut Session) -> Vec<EvtChildPoll> {
    let mut out = Vec::new();
    while let Some(event) = session.host.event(ids::EVT_CHILD_POLL) {
        out.push(event.raw().decode::<EvtChildPoll>().unwrap());
    }
    out
}

/// `(nwk, ack_frame_pending bits, unreported)` of each report.
fn poll_reports(session: &mut Session) -> Vec<(u16, u8, u16)> {
    child_poll_events(session)
        .iter()
        .map(|event| {
            (
                event.nwk,
                event.ack_frame_pending().bits(),
                event.unreported,
            )
        })
        .collect()
}

/// `child_poll_events`, `child_polls_coalesced`, `child_polls_dropped`.
fn child_poll_counters(session: &mut Session, port: &mut TcPort<impl TcApp>) -> [u32; 3] {
    let tid = session.host.request(&DiagGetCounters { group_mask: 0x40 });
    session.exchange(port);
    let response = session.host.response(tid);
    let counters: DiagGetCountersRsp = response
        .raw()
        .decode_response::<DiagGetCountersRsp>()
        .unwrap()
        .body
        .unwrap();
    let value = |id| {
        counters
            .counters
            .iter()
            .find(|counter| counter.id == id)
            .map(|counter| counter.value)
            .unwrap_or_else(|| panic!("counter {id:#06x}"))
    };
    [value(0x0706), value(0x0707), value(0x0708)]
}

/// An opted-in host learns of a child's polls with the child's IEEE and its
/// ACK's Frame Pending: the first at once, then at most one per
/// `child_poll_interval_ms`, except when the Frame Pending decision
/// changes; `unreported` counts what was coalesced in between.
#[test]
fn child_polls_reach_an_opted_in_host_rate_limited_per_child() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let child = sleepy_child(&mut port, 0x3C5B, PEER_IEEE);
    let other = sleepy_child(&mut port, 0x3C4D, IEEE_B);
    let (mut session, ncp_caps) = Session::negotiated_with(&mut port, host_caps::CHILD_POLL_EVENTS);
    assert_ne!(ncp_caps & caps::CHILD_POLL_EVENTS, 0);

    child_polled(&mut port, child, Some(false));
    session.exchange(&mut port);
    let events = child_poll_events(&mut session);
    assert_eq!(
        events,
        [EvtChildPoll::new(
            0x3C5B,
            Some(Ieee(PEER_IEEE)),
            AckFramePending::Clear,
            0
        )]
    );

    // Within the interval: coalesced, until the Frame Pending changes.
    child_polled(&mut port, child, Some(false));
    child_polled(&mut port, child, Some(false));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), []);
    child_polled(&mut port, child, Some(true));
    child_polled(&mut port, child, Some(true));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), [(0x3C5B, 1, 2)]);

    // A radio that does not report its ACK's decision; children are
    // limited independently.
    child_polled(&mut port, other, None);
    session.exchange(&mut port);
    let events = child_poll_events(&mut session);
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].known_ieee(), Some(Ieee(IEEE_B)));
    assert_eq!(events[0].ack_frame_pending(), AckFramePending::Unknown);
    assert_eq!(events[0].flags, 2);

    // The interval (default 2 s) elapses.
    session.now += 2_000_000;
    child_polled(&mut port, child, Some(true));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), [(0x3C5B, 1, 1)]);

    // `child_poll_interval_ms` (250..=60000, u16).
    let set = |session: &mut Session, value: &[u8]| {
        session.host.request(&SysSetConfig {
            values: List::new(&[ConfigValue {
                id: config::CHILD_POLL_INTERVAL_MS,
                value: Bytes8(value),
            }]),
        })
    };
    let short = set(&mut session, &100u16.to_le_bytes());
    let odd = set(&mut session, &[0xFA, 0x00, 0x00]);
    let ok = set(&mut session, &250u16.to_le_bytes());
    let get = session.host.request(&SysGetConfig {
        ids: List::new(&[config::CHILD_POLL_INTERVAL_MS]),
    });
    session.exchange(&mut port);
    let statuses = |session: &mut Session, tid| -> Vec<Status> {
        let response = session.host.response(tid);
        let response: SysSetConfigRsp = response
            .raw()
            .decode_response::<SysSetConfigRsp>()
            .unwrap()
            .body
            .unwrap();
        response
            .results
            .iter()
            .map(|result| result.status)
            .collect()
    };
    assert_eq!(statuses(&mut session, short), [Status::InvalidParameter]);
    assert_eq!(statuses(&mut session, odd), [Status::InvalidParameter]);
    assert_eq!(statuses(&mut session, ok), [Status::Success]);
    let response = session.host.response(get);
    let read: SysGetConfigRsp = response
        .raw()
        .decode_response::<SysGetConfigRsp>()
        .unwrap()
        .body
        .unwrap();
    let item = read.items.iter().next().unwrap();
    assert_eq!(
        (item.status, item.value.0),
        (Status::Success, &[0xFA, 0x00][..])
    );

    session.now += 250_000;
    child_polled(&mut port, child, Some(true));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), [(0x3C5B, 1, 0)]);

    // Reported, coalesced, dropped.
    assert_eq!(child_poll_counters(&mut session, &mut port), [5, 3, 0]);
}

/// Without the host's opt-in (`host_caps` bit 4) the NCP still announces the
/// capability but sends nothing and counts nothing; polls from before a
/// session that opts in are not reported late.
#[test]
fn child_polls_stay_off_unless_the_host_opts_in() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let child = sleepy_child(&mut port, 0x3C5B, PEER_IEEE);
    let (mut session, ncp_caps) = Session::negotiated_with(&mut port, 0);
    assert_ne!(ncp_caps & caps::CHILD_POLL_EVENTS, 0, "capability present");

    child_polled(&mut port, child, Some(true));
    session.exchange(&mut port);
    child_polled(&mut port, child, Some(false));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), []);
    assert_eq!(child_poll_counters(&mut session, &mut port), [0, 0, 0]);

    // A stack step without a service pass in between leaves the poll
    // queued in the stack; the next pass discards it.
    child_polled(&mut port, child, Some(true));
    steps(&mut port, 4);
    let (mut session, _) = Session::negotiated_with(&mut port, host_caps::CHILD_POLL_EVENTS);
    assert_eq!(poll_reports(&mut session), [], "no stale report");
    child_polled(&mut port, child, Some(true));
    session.exchange(&mut port);
    assert_eq!(poll_reports(&mut session), [(0x3C5B, 1, 0)]);
}

/// The global bucket (16 reports, then one per 100 ms) bounds a burst of
/// first polls from many children; a dropped report is retried at the
/// child's next poll and carries the lost poll in `unreported`.
#[test]
fn child_polls_are_capped_globally() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let children: Vec<ShortAddress> = (0..20u16)
        .map(|index| {
            let mut ieee = PEER_IEEE;
            ieee[0] = index as u8;
            sleepy_child(&mut port, 0x2000 + index, ieee)
        })
        .collect();
    let (mut session, _) = Session::negotiated_with(&mut port, host_caps::CHILD_POLL_EVENTS);

    // Batches the mock MAC's command queue holds; 4 × 8 ms < 100 ms.
    for batch in children.chunks(5) {
        for &child in batch {
            child_polled(&mut port, child, Some(false));
        }
        session.exchange(&mut port);
    }
    let reported = poll_reports(&mut session);
    assert_eq!(reported.len(), 16);
    assert!(
        reported
            .iter()
            .all(|&(_, ack, unreported)| ack == 0 && unreported == 0)
    );
    assert_eq!(child_poll_counters(&mut session, &mut port), [16, 0, 4]);

    // Ten tokens later the four dropped children report, each with the
    // lost poll.
    session.now += 1_000_000;
    let late: Vec<u16> = children[16..].iter().map(|child| child.0).collect();
    for &child in &children[16..] {
        child_polled(&mut port, child, Some(false));
    }
    session.exchange(&mut port);
    let reported = poll_reports(&mut session);
    assert_eq!(
        reported,
        late.iter().map(|&nwk| (nwk, 0, 1)).collect::<Vec<_>>()
    );
}

// ── Legacy devices: no link-key exchange (config `tc_require_key_exchange`) ──

/// A Tuya-style router (its EUI-64, on-air byte order).
const ROUTER_IEEE: [u8; 8] = [0xB5, 0xB4, 0xB3, 0xB2, 0xB1, 0x38, 0xC1, 0xA4];
/// A SONOFF SNZB-01 (Z-Stack HA 1.2): it never requests a link key.
const LEGACY_IEEE: [u8; 8] = [0x5D, 0x5C, 0x5B, 0x5A, 0x00, 0x4B, 0x12, 0x00];

/// An APS command from `router` to the NCP, APS-secured with `link_key`
/// (data key, extended nonce) and NWK-secured with the network key.
fn router_aps_command(
    key: &[u8; 16],
    router: (ShortAddress, [u8; 8]),
    link_key: &[u8; 16],
    counter: u32,
    command: &[u8],
) -> MacFrame {
    router_aps_command_as(key, router, router.1, link_key, counter, command)
}

/// [`router_aps_command`] whose APS security header names `claimed` as the
/// sender.
fn router_aps_command_as(
    key: &[u8; 16],
    router: (ShortAddress, [u8; 8]),
    claimed: [u8; 8],
    link_key: &[u8; 16],
    counter: u32,
    command: &[u8],
) -> MacFrame {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ..Default::default()
        },
        aps_counter: counter as u8,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter: counter,
        source_address: Some(claimed),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let header_len = header.serialize(&mut aps);
    let security_len = security_header.serialize(&mut aps[header_len..]);
    let aad_len = header_len + security_len;
    let mut authenticated = [0u8; 32];
    authenticated[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated[header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(
            &authenticated[..aad_len],
            command,
            link_key,
            &security_header,
        )
        .unwrap();
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    secured_nwk_frame(
        key,
        NwkFrameType::Data,
        router,
        ShortAddress(0),
        counter,
        &aps[..aad_len + encrypted.len()],
    )
}

/// Nothing a device sends ends the coordinator's network: no Leave, no command
/// in the coordinator's own name (it has no link key with itself, so one would
/// pass under the well-known key), no claim on the address 0x0000.
#[test]
fn no_frame_from_a_device_ends_the_network() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let router = (admitted_router(&mut port), ROUTER_IEEE);
    let child = associate(&mut port, LEGACY_IEEE);
    let key = network_key(&port);
    let (own, pan) = (port.ieee(), port.info().pan_id);

    let named = |counter, command: &[u8]| {
        router_aps_command_as(&key, router, own, &DEFAULT_TC_LINK_KEY, counter, command)
    };
    let nwk_command = |counter, command: &[u8]| {
        secured_nwk_frame(
            &key,
            NwkFrameType::Command,
            router,
            ShortAddress::COORDINATOR,
            counter,
            command,
        )
    };
    let mut left = vec![0x06]; // Update-Device: "device left"
    left.extend_from_slice(&LEGACY_IEEE);
    left.extend_from_slice(&child.0.to_le_bytes());
    left.push(0x02);
    let mut remove = vec![0x07]; // Remove-Device
    remove.extend_from_slice(&own);
    let frames = [
        (
            "NWK Leave request",
            nwk_command(1000, &[NwkCommandId::Leave as u8, 1 << 6]),
        ),
        ("own Remove-Device", named(1001, &remove)),
        ("own Update-Device", named(1002, &left)),
        (
            "address conflict on 0x0000",
            nwk_command(1003, &[NwkCommandId::NetworkStatus as u8, 0x0D, 0, 0]),
        ),
        (
            "announcement of 0x0000",
            relayed_device_annce(&key, router, [0xAB; 8], ShortAddress::COORDINATOR, 1004),
        ),
    ];
    for (name, frame) in frames {
        let sent = mac(&mut port).tx_history().len();
        receive(&mut port, router.0, -40, frame);
        steps(&mut port, 5);
        assert!(
            port.app().tc_table().device(&LEGACY_IEEE).is_some(),
            "{name}: device lost"
        );
        assert!(port.running(), "{name}");
        assert_eq!(
            port.state(),
            ncp_coordinator_app::port::NetworkState::Up,
            "{name}"
        );
        assert_eq!(
            (port.info().pan_id, network_key(&port)),
            (pan, key),
            "{name}"
        );
        assert!(
            mac(&mut port).tx_history()[sent..]
                .iter()
                .all(|tx| tx.payload.as_slice()[0] & 0x07 != 3),
            "{name}: the coordinator asked to join"
        );
    }
    // It still serves: the next admission works.
    associate(&mut port, [0xCD; 8]);
}

/// The router's Update-Device "standard device unsecured join" for
/// `device` at `short`, secured with the global key the router (itself a
/// legacy-admitted device) holds.
fn update_device_join(
    key: &[u8; 16],
    router: (ShortAddress, [u8; 8]),
    device: [u8; 8],
    short: ShortAddress,
    counter: u32,
) -> MacFrame {
    let mut command = [0u8; 12];
    command[0] = 0x06; // Update-Device
    command[1..9].copy_from_slice(&device);
    command[9..11].copy_from_slice(&short.0.to_le_bytes());
    command[11] = 0x01; // standard device unsecured join
    router_aps_command(key, router, &DEFAULT_TC_LINK_KEY, counter, &command)
}

/// The Device_annce of `device` (at `short`, behind `router`) as the
/// router relays it: NWK source the device, re-secured by the router.
fn relayed_device_annce(
    key: &[u8; 16],
    router: (ShortAddress, [u8; 8]),
    device: [u8; 8],
    short: ShortAddress,
    counter: u32,
) -> MacFrame {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Broadcast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(0),
        cluster_id: Some(0x0013),
        profile_id: Some(0),
        src_endpoint: Some(0),
        aps_counter: counter as u8,
        ..Default::default()
    };
    let mut aps = [0u8; 64];
    let len = header.serialize(&mut aps);
    let mut payload = vec![0x21];
    payload.extend_from_slice(&short.0.to_le_bytes());
    payload.extend_from_slice(&device);
    payload.push(0x80); // sleepy RFD
    aps[len..len + payload.len()].copy_from_slice(&payload);
    secured_nwk_frame(
        key,
        NwkFrameType::Data,
        (short, router.1),
        ShortAddress(0xFFFD),
        counter,
        &aps[..len + payload.len()],
    )
}

/// Run the NCP for `secs` seconds of radio time, a step per second.
fn run_seconds<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, secs: u32) {
    for _ in 0..secs {
        pollster::block_on(mac(port).delay_micros(1_000_000));
        steps(port, 1);
    }
}

/// Unicast frames the NCP sent to `short` (a Remove-Device for a child of
/// the router would be one).
fn sent_to<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, short: ShortAddress) -> usize {
    mac(port)
        .tx_history()
        .iter()
        .filter(|record| matches!(record.dst, MacAddress::Short(_, dst) if dst == short))
        .count()
}

/// A router admitted by the NCP, with its own announcement processed.
fn admitted_router<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>) -> ShortAddress {
    let key = network_key(port);
    let router = associate_as(
        port,
        ROUTER_IEEE,
        CapabilityInfo {
            device_type_ffd: true,
            mains_powered: true,
            rx_on_when_idle: true,
            security_capable: true,
            allocate_address: true,
        },
    );
    let annce = device_annce_frame(&key, router, ROUTER_IEEE, 0x8E, 0x100);
    receive(port, router, -40, annce);
    steps(port, 4);
    while port.take_device_event().is_some() {}
    router
}

fn tc_require_key_exchange(session: &mut Session, port: &mut TcPort<impl TcApp>) -> Option<u8> {
    let get = session.host.request(&SysGetConfig {
        ids: List::new(&[config::TC_REQUIRE_KEY_EXCHANGE]),
    });
    session.exchange(port);
    let response = session.host.response(get);
    let read: SysGetConfigRsp = response
        .raw()
        .decode_response::<SysGetConfigRsp>()
        .unwrap()
        .body
        .unwrap();
    let item = read.items.iter().next().unwrap();
    (item.status == Status::Success).then(|| item.value.0[0])
}

fn set_tc_require_key_exchange(
    session: &mut Session,
    port: &mut TcPort<impl TcApp>,
    value: &[u8],
) -> Status {
    let set = session.host.request(&SysSetConfig {
        values: List::new(&[ConfigValue {
            id: config::TC_REQUIRE_KEY_EXCHANGE,
            value: Bytes8(value),
        }]),
    });
    session.exchange(port);
    let response = session.host.response(set);
    let response: SysSetConfigRsp = response
        .raw()
        .decode_response::<SysSetConfigRsp>()
        .unwrap()
        .body
        .unwrap();
    response.results.iter().next().unwrap().status
}

/// The field failure: a SONOFF SNZB-01 (Z-Stack HA 1.2) joins through a
/// Tuya router, announces itself and then only polls its parent. By
/// default the NCP reports it admitted at once and authorized at its
/// announcement, keeps it past `bdbTrustCenterNodeJoinTimeout` without
/// sending its parent anything (no Remove-Device), and exports it with
/// the global key.
#[test]
fn a_legacy_device_behind_a_router_is_admitted_and_kept_by_default() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(
        tc_require_key_exchange(&mut session, &mut port),
        Some(0),
        "legacy devices are admitted by default"
    );
    let key = network_key(&port);
    let router = admitted_router(&mut port);
    let legacy = ShortAddress(0x23D9);

    receive(
        &mut port,
        router,
        -60,
        update_device_join(&key, (router, ROUTER_IEEE), LEGACY_IEEE, legacy, 0x200),
    );
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            nwk: legacy.0,
            ieee: LEGACY_IEEE,
            parent_nwk: router.0,
            join_type: joined::JOIN_ASSOCIATION,
            capability: 0,
            decision: joined::ADMITTED,
            install_key: false,
        }),
        "reported at the Trust Center decision, not after a key exchange"
    );
    assert!(sent_to(&mut port, router) >= 1, "the tunnelled network key");
    receive(
        &mut port,
        router,
        -60,
        relayed_device_annce(&key, (router, ROUTER_IEEE), LEGACY_IEEE, legacy, 0x201),
    );
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Authorized {
            nwk: legacy.0,
            ieee: LEGACY_IEEE,
            result: 0,
            link_key_type: 0,
        }),
        "its announcement proves it holds the network key"
    );

    mac(&mut port).clear_tx_history();
    run_seconds(&mut port, 40);
    assert_eq!(port.take_device_event(), None, "not removed");
    assert_eq!(sent_to(&mut port, router), 0, "no Remove-Device");
    let record = *port
        .app()
        .tc_table()
        .device(&LEGACY_IEEE)
        .expect("admitted");
    assert_eq!(record.link_key, DEFAULT_TC_LINK_KEY);
    assert_eq!(record.join_timeout_remaining_secs, 0);

    // A backup carries it with the global key (origin 0, provisional).
    let view = (0..)
        .map_while(|index| port.device(index))
        .find(|view| view.ieee == LEGACY_IEEE)
        .expect("exported");
    assert_eq!(view.nwk, Some(legacy.0));
    let link = view.link.expect("link block");
    assert_eq!(
        (link.key, link.origin, link.attrs),
        (DEFAULT_TC_LINK_KEY, 0, 0)
    );
}

/// NWK command frames the NCP flooded beyond one hop (Route Requests; a
/// Link Status has radius 1).
fn route_discovery_broadcasts<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>) -> usize {
    mac(port)
        .tx_history()
        .iter()
        .filter(|record| {
            let (header, _) = NwkHeader::parse(record.payload.as_slice()).expect("NWK frame");
            header.frame_control.frame_type == NwkFrameType::Command as u8
                && header.dst_addr.0 >= 0xFFFC
                && header.radius > 1
        })
        .count()
}

/// `Mgmt_NWK_Update_req` for energy scans (R22 2.4.3.3.9), asked of the NCP
/// by a router: every report comes, a request in the pause is refused, and
/// the next one after it is served. Afterwards the NCP can idle again.
#[test]
fn requested_energy_scans_are_reported_and_leave_the_ncp_idle() {
    const TABLE_FULL: u8 = 0x8C;
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    mac(&mut port).add_energy(zigbee_mac::EdValue {
        channel: 20,
        energy: 77,
    });
    let key = network_key(&port);
    let router = admitted_router(&mut port);

    fn run_while<A: TcApp<Mac = MockMac>>(
        port: &mut TcPort<A>,
        condition: fn(&ZigbeeDevice<MockMac, Router>) -> bool,
    ) {
        let mut count = 0;
        while condition(port.app_mut().device_mut()) {
            steps(port, 1);
            count += 1;
            assert!(count < 20_000, "it never ends");
        }
    }
    let request = |tsn: u8| {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ..Default::default()
            },
            dst_endpoint: Some(0),
            cluster_id: Some(0x0038),
            profile_id: Some(0),
            src_endpoint: Some(0),
            aps_counter: tsn,
            ..Default::default()
        };
        let mut aps = [0u8; 32];
        let len = header.serialize(&mut aps);
        // Two scans of the channels 15 and 20.
        aps[len..len + 7].copy_from_slice(&[tsn, 0x00, 0x80, 0x10, 0x00, 3, 2]);
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (router, ROUTER_IEEE),
            ShortAddress::COORDINATOR,
            0x200 + u32::from(tsn),
            &aps[..len + 7],
        )
    };
    run_while(&mut port, |device| device.has_timed_work());
    for tsn in [1, 3] {
        mac(&mut port).clear_tx_history();
        receive(&mut port, router, -40, request(tsn));
        run_while(&mut port, |device| device.bdb().zdo().energy_scan_active());
        receive(&mut port, router, -40, request(tsn + 1));
        run_while(&mut port, |device| device.has_timed_work());

        // Nobody acknowledges the answers: each is repeated.
        let mut answers = Vec::new();
        for record in mac(&mut port).tx_history() {
            let (header, plain) = decrypt_sent(&key, record.payload.as_slice());
            if header.frame_control.frame_type != NwkFrameType::Data as u8 {
                continue;
            }
            let (header, len) = ApsHeader::parse(&plain).unwrap();
            let answer = (header.aps_counter, plain[len..].to_vec());
            if header.cluster_id == Some(0x8038) && !answers.contains(&answer) {
                answers.push(answer);
            }
        }
        let answers: Vec<_> = answers.into_iter().map(|(_, asdu)| asdu).collect();
        let report = [tsn, 0, 0x00, 0x80, 0x10, 0, 0, 0, 0, 0, 2, 10, 77].to_vec();
        let refused = [tsn + 1, TABLE_FULL, 0, 0, 0, 0, 0, 0, 0, 0, 0].to_vec();
        assert_eq!(answers, [report.clone(), report, refused]);

        // The pause.
        run_seconds(&mut port, 6);
    }
}

/// The field capture (NCP 0.1.4): the host interviewed a device the moment
/// `EVT_DEVICE_JOINED` arrived, and its `Node_Desc_req` became a Route
/// Request that the device's parent may not answer while the device is an
/// unauthenticated child (R22 §4.6.3.2.1). No reply came, and the request
/// failed with ROUTE_DISCOVERY_FAILED. Now the parent's Update-Device routes
/// the device through that parent: the request goes there at once, NWK
/// addressed to the device, with no route discovery.
#[test]
fn the_first_unicast_to_a_device_behind_a_router_goes_through_its_parent() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let router = admitted_router(&mut port);
    let legacy = ShortAddress(0x23D9);
    receive(
        &mut port,
        router,
        -60,
        update_device_join(&key, (router, ROUTER_IEEE), LEGACY_IEEE, legacy, 0x200),
    );
    assert!(matches!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            decision: joined::ADMITTED,
            ..
        })
    ));
    mac(&mut port).clear_tx_history();

    let node_desc_req = DataRequest {
        req_tid: 1,
        dst: Destination::Nwk(legacy.0),
        dst_ep: 0,
        src_ep: 0,
        profile: 0x0000,
        cluster: 0x0002,
        tx_options: 0,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x01, 0xD9, 0x23]).unwrap(),
    };
    let confirm = pollster::block_on(port.send(&node_desc_req)).expect("sent");
    assert_eq!(confirm.zb_status, 0, "not ROUTE_DISCOVERY_FAILED (0xD0)");
    steps(&mut port, 2);

    assert_eq!(route_discovery_broadcasts(&mut port), 0, "no Route Request");
    let history = mac(&mut port).tx_history();
    let to_router: Vec<_> = history
        .iter()
        .filter(|record| matches!(record.dst, MacAddress::Short(_, dst) if dst == router))
        .collect();
    assert_eq!(to_router.len(), 1, "the request, to the parent");
    let (header, _) = NwkHeader::parse(to_router[0].payload.as_slice()).unwrap();
    assert_eq!(header.dst_addr, legacy);
    assert_eq!(header.src_addr, ShortAddress::COORDINATOR);
}

/// A destination without a route is still found by route discovery: the
/// NCP floods one Route Request to 0xFFFC (R22 §3.4.1.2) and repeats it
/// `nwkcInitialRREQRetries` times (§3.6.3.5.1): the same request, each time
/// with a frame counter of its own, or neighbours that heard a frame in between
/// would refuse the repeat (§4.3.1.2). The request itself fails at once with
/// ROUTE_DISCOVERY_FAILED; the host retries.
#[test]
fn a_unicast_without_a_route_floods_repeated_route_requests_to_0xfffc() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let device = ShortAddress(0x69F5);
    mac(&mut port).clear_tx_history();
    let request = DataRequest {
        req_tid: 2,
        dst: Destination::Nwk(device.0),
        dst_ep: 0,
        src_ep: 0,
        profile: 0x0000,
        cluster: 0x0002,
        tx_options: 0,
        radius: 0,
        asdu: heapless::Vec::from_slice(&[0x01, 0xF5, 0x69]).unwrap(),
    };
    let status = match pollster::block_on(port.send(&request)) {
        Ok(confirm) => confirm.zb_status,
        Err(OpError::Zigbee(status)) => status,
        Err(other) => panic!("not a Zigbee outcome: {other:?}"),
    };
    assert_eq!(status, 0xD0, "ROUTE_DISCOVERY_FAILED while the route forms");
    // nwkcRREQRetryInterval is 254 ms: step the NCP more often than that.
    for _ in 0..8 {
        pollster::block_on(mac(&mut port).delay_micros(300_000));
        steps(&mut port, 1);
    }
    let rreqs: Vec<_> = mac(&mut port)
        .tx_history()
        .iter()
        .filter_map(|record| {
            let bytes = record.payload.as_slice();
            let (header, length) = NwkHeader::parse(bytes)?;
            let (security, _) = NwkSecurityHeader::parse(&bytes[length..])?;
            (header.frame_control.frame_type == NwkFrameType::Command as u8 && header.radius > 1)
                .then_some((
                    record.dst,
                    header.dst_addr,
                    header.seq_number,
                    security.frame_counter,
                ))
        })
        .collect();
    // A concentrator image also announces itself at its first step: one
    // many-to-one Route Request, a frame of its own.
    let discovery = rreqs[0].2;
    let counters: Vec<_> = rreqs
        .iter()
        .filter(|(_, _, seq, _)| *seq == discovery)
        .map(|(_, _, _, counter)| *counter)
        .collect();
    assert_eq!(
        counters.len(),
        4,
        "nwkcInitialRREQRetries + 1 transmissions of the same request"
    );
    assert!(counters.is_sorted_by(|a, b| a < b), "{counters:?}");
    let concentrator = port.concentrator().expect("setting").mode != 0;
    assert_eq!(
        rreqs.len(),
        4 + usize::from(concentrator),
        "and the startup MTORR of a concentrator"
    );
    for (mac_dst, nwk_dst, _, _) in &rreqs {
        assert_eq!(
            *mac_dst,
            MacAddress::Short(pan(&port), ShortAddress::BROADCAST)
        );
        assert_eq!(*nwk_dst, ShortAddress(0xFFFC));
    }
}

/// `tc_require_key_exchange` 1 restores the BDB behaviour: a device that
/// does not complete the exchange is removed through its parent. The
/// setting survives a wipe and a new formation (until the NCP reboots),
/// and devices admitted before stay.
#[test]
fn the_host_can_require_the_key_exchange() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    let key = network_key(&port);
    let router = admitted_router(&mut port);
    let legacy = ShortAddress(0x23D9);
    receive(
        &mut port,
        router,
        -60,
        update_device_join(&key, (router, ROUTER_IEEE), LEGACY_IEEE, legacy, 0x200),
    );
    // It uses the network key it was sent (its announcement): a member.
    receive(
        &mut port,
        router,
        -60,
        relayed_device_annce(&key, (router, ROUTER_IEEE), LEGACY_IEEE, legacy, 0x201),
    );
    while port.take_device_event().is_some() {}

    assert_eq!(
        set_tc_require_key_exchange(&mut session, &mut port, &[2]),
        Status::InvalidParameter
    );
    assert_eq!(
        set_tc_require_key_exchange(&mut session, &mut port, &[1]),
        Status::Success
    );
    assert_eq!(tc_require_key_exchange(&mut session, &mut port), Some(1));
    while port.take_device_event().is_some() {}

    let strict = ShortAddress(0x372A);
    receive(
        &mut port,
        router,
        -60,
        update_device_join(&key, (router, ROUTER_IEEE), IEEE_B, strict, 0x210),
    );
    assert!(matches!(
        port.take_device_event(),
        Some(DeviceEvent::Joined {
            decision: joined::ADMITTED,
            ..
        })
    ));
    mac(&mut port).clear_tx_history();
    run_seconds(&mut port, 20);
    assert_eq!(
        port.take_device_event(),
        Some(DeviceEvent::Left {
            nwk: strict.0,
            ieee: IEEE_B,
            flags: left::FLAG_REMOVED_BY_TC,
            reason: left::REASON_TC_REMOVAL,
        })
    );
    assert!(
        sent_to(&mut port, router) >= 1,
        "Remove-Device to the parent"
    );
    assert!(port.app().tc_table().device(&IEEE_B).is_none());
    assert!(
        port.app().tc_table().device(&LEGACY_IEEE).is_some(),
        "admitted before: kept"
    );

    // A wipe resets the BDB attributes; the NCP keeps the host's choice.
    let leave = session.host.request(&NwkLeaveReset { flags: 0 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(leave), 0);
    pollster::block_on(port.form(ncp_chosen())).unwrap();
    steps(&mut port, 1);
    assert!(
        port.app()
            .device()
            .bdb()
            .attributes()
            .trust_center_require_key_exchange
    );
    assert_eq!(
        set_tc_require_key_exchange(&mut session, &mut port, &[0]),
        Status::Success
    );
    steps(&mut port, 1);
    assert!(
        !port
            .app()
            .device()
            .bdb()
            .attributes()
            .trust_center_require_key_exchange
    );
}

// ── Concentrator: MTORR, Route Records, source routing (spec 7.1 0x000D) ──

/// Router R2 behind the router the NCP admitted (R1), and R2's end-device
/// child.
const R2: ShortAddress = ShortAddress(0x5D11);
const ED: ShortAddress = ShortAddress(0x6A2E);

/// A NWK-secured frame the NCP transmitted: its header and plaintext.
fn decrypt_sent(key: &[u8; 16], bytes: &[u8]) -> (NwkHeader, Vec<u8>) {
    let (header, header_len) = NwkHeader::parse(bytes).expect("NWK frame");
    let (aux, aux_len) = NwkSecurityHeader::parse(&bytes[header_len..]).expect("secured");
    let aad_len = header_len + aux_len;
    let mut aad = bytes[..aad_len].to_vec();
    aad[header_len] = (aad[header_len] & !0x07) | 0x05;
    let plain = NwkSecurity::new()
        .decrypt(&aad, &bytes[aad_len..], key, &aux)
        .expect("decrypts with the network key");
    (header, plain.to_vec())
}

/// The NCP's many-to-one Route Requests in its MAC history.
fn sent_mtorrs<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, key: &[u8; 16]) -> Vec<Vec<u8>> {
    mac(port)
        .tx_history()
        .iter()
        .filter_map(|record| {
            let (header, _) = NwkHeader::parse(record.payload.as_slice())?;
            if header.frame_control.frame_type != NwkFrameType::Command as u8 {
                return None;
            }
            let (_, plain) = decrypt_sent(key, record.payload.as_slice());
            (plain[0] == NwkCommandId::RouteRequest as u8 && (plain[1] >> 3) & 0x03 != 0)
                .then_some(plain)
        })
        .collect()
}

fn concentrator_config(session: &mut Session, port: &mut TcPort<impl TcApp>) -> Vec<u8> {
    let get = session.host.request(&SysGetConfig {
        ids: List::new(&[config::CONCENTRATOR]),
    });
    session.exchange(port);
    let response = session.host.response(get);
    let read: SysGetConfigRsp = response
        .raw()
        .decode_response::<SysGetConfigRsp>()
        .unwrap()
        .body
        .unwrap();
    let item = read.items.iter().next().unwrap();
    assert_eq!(item.status, Status::Success);
    item.value.0.to_vec()
}

fn set_concentrator_config(
    session: &mut Session,
    port: &mut TcPort<impl TcApp>,
    value: &[u8],
) -> Status {
    let set = session.host.request(&SysSetConfig {
        values: List::new(&[ConfigValue {
            id: config::CONCENTRATOR,
            value: Bytes8(value),
        }]),
    });
    session.exchange(port);
    let response = session.host.response(set);
    let response: SysSetConfigRsp = response
        .raw()
        .decode_response::<SysSetConfigRsp>()
        .unwrap()
        .body
        .unwrap();
    response.results.iter().next().unwrap().status
}

fn nwk_counter(session: &mut Session, port: &mut TcPort<impl TcApp>, id: u16) -> u32 {
    let tid = session.host.request(&DiagGetCounters { group_mask: 0x04 });
    session.exchange(port);
    let response = session.host.response(tid);
    let counters: DiagGetCountersRsp = response
        .raw()
        .decode_response::<DiagGetCountersRsp>()
        .unwrap()
        .body
        .unwrap();
    counters
        .counters
        .iter()
        .find(|counter| counter.id == id)
        .map(|counter| counter.value)
        .unwrap_or_else(|| panic!("counter {id:#06x}"))
}

/// A host request to the end device (no relays from the host), confirmed
/// on transmission.
fn on_off_to(dst: ShortAddress) -> ApsDataRequest<'static> {
    ApsDataRequest {
        dst: ApsDst::Nwk(dst.0),
        dst_ep: 1,
        src_ep: 1,
        profile: PROFILE_HOME_AUTOMATION,
        cluster: 0x0006,
        tx_options: 0,
        radius: 0,
        non_member_radius: 0,
        priority: 1,
        relays: None,
        alias: None,
        asdu: &[0x01, 0x21, 0x02],
    }
}

/// Coordinator (NCP) → R1 → R2 → end device, over the host link. The NCP
/// announces itself as a high-RAM concentrator at its first step (an MTORR
/// to 0xFFFC, R22 §3.6.3.5.1). R2 relays its end device's report to the NCP
/// over its many-to-one route and sends a Route Record on the child's
/// behalf first, which R1 extends (§3.6.3.5.4). The host's next unicast to
/// the end device then leaves the NCP once, source-routed (relay count 2,
/// index 1, R2 then R1, MAC destination R1, §3.6.3.3.1), with no Route
/// Request; `DIAG_GET_SOURCE_ROUTES` shows the paths and the NWK counters
/// count it. Config `concentrator` (0x000D) turns it off and on again, and
/// `NWK_CONCENTRATOR` sets the same.
#[test]
fn a_recorded_two_relay_path_carries_the_hosts_unicast_without_route_discovery() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let (mut session, ncp_caps) = Session::negotiated_with(&mut port, 0);
    assert_ne!(ncp_caps & caps::CONCENTRATOR, 0, "MTORR origination");
    let default = concentrator_config(&mut session, &mut port);
    if cfg!(feature = "compact") {
        assert_eq!(default, [0, 10, 0, 60, 0, 0], "off on the compact tier");
        assert_eq!(
            set_concentrator_config(&mut session, &mut port, &[2]),
            Status::Success
        );
    } else {
        assert_eq!(default, [2, 10, 0, 60, 0, 0], "high-RAM, 10 s / 60 s");
    }
    let r1 = admitted_router(&mut port);
    steps(&mut port, 2);

    // One startup MTORR: high-RAM (many-to-one 1), to 0xFFFC, radius 30.
    let mtorrs = sent_mtorrs(&mut port, &key);
    assert_eq!(mtorrs.len(), 1, "the startup MTORR, sent once");
    assert_eq!(&mtorrs[0][..2], &[0x01, 0x08]);
    assert_eq!(&mtorrs[0][3..], &[0xFC, 0xFF, 0x00]);
    let pan_id = pan(&port);
    let (mac_dst, bytes) = mac(&mut port)
        .tx_history()
        .iter()
        .find(|record| {
            NwkHeader::parse(record.payload.as_slice()).is_some_and(|(header, _)| {
                header.frame_control.frame_type == NwkFrameType::Command as u8
            }) && decrypt_sent(&key, record.payload.as_slice()).1 == mtorrs[0]
        })
        .map(|record| (record.dst, record.payload.as_slice().to_vec()))
        .unwrap();
    assert_eq!(mac_dst, MacAddress::Short(pan_id, ShortAddress::BROADCAST));
    let (header, _) = NwkHeader::parse(&bytes).unwrap();
    assert_eq!((header.dst_addr, header.radius), (ShortAddress(0xFFFC), 30));

    // R2's Route Record for its child (relays R2, then R1 appended), then
    // the child's report, both as R1 relays them.
    let mut route_record = vec![NwkCommandId::RouteRecord as u8, 2];
    route_record.extend_from_slice(&R2.0.to_le_bytes());
    route_record.extend_from_slice(&r1.0.to_le_bytes());
    receive(
        &mut port,
        r1,
        -55,
        secured_nwk_frame(
            &key,
            NwkFrameType::Command,
            (ED, ROUTER_IEEE),
            ShortAddress::COORDINATOR,
            0x300,
            &route_record,
        ),
    );
    receive(
        &mut port,
        r1,
        -55,
        secured_nwk_frame(
            &key,
            NwkFrameType::Data,
            (ED, ROUTER_IEEE),
            ShortAddress::COORDINATOR,
            0x301,
            &aps_data_frame(0x41, None, &[0x18, 0x01, 0x0A, 0x00, 0x00, 0x10, 0x01]),
        ),
    );
    session.exchange(&mut port);
    assert!(
        session.host.event(ids::EVT_APS_DATA_INDICATION).is_some(),
        "the report reached the host"
    );

    // The host's unicast to the end device: one frame, source-routed.
    mac(&mut port).clear_tx_history();
    let tid = session.host.request(&on_off_to(ED));
    session.exchange(&mut port);
    assert_eq!(session.host.status(tid), Status::Success.to_u8());
    let confirm: EvtApsDataConfirm = session
        .host
        .event(ids::EVT_APS_DATA_CONFIRM)
        .expect("EVT_APS_DATA_CONFIRM")
        .raw()
        .decode()
        .unwrap();
    assert_eq!((confirm.req_tid, confirm.status), (tid, 0));
    assert_eq!(route_discovery_broadcasts(&mut port), 0, "no Route Request");
    let to_ed: Vec<(MacAddress, Vec<u8>)> = mac(&mut port)
        .tx_history()
        .iter()
        .filter(|record| {
            NwkHeader::parse(record.payload.as_slice())
                .is_some_and(|(header, _)| header.dst_addr == ED)
        })
        .map(|record| (record.dst, record.payload.as_slice().to_vec()))
        .collect();
    assert_eq!(to_ed.len(), 1);
    assert_eq!(to_ed[0].0, MacAddress::Short(pan_id, r1), "first hop R1");
    let (header, _) = NwkHeader::parse(&to_ed[0].1).unwrap();
    assert!(header.frame_control.source_route);
    let path = header.source_route.expect("source-route subframe");
    assert_eq!((path.relay_count, path.relay_index), (2, 1));
    assert_eq!(path.relay_list.as_slice(), [R2, r1].as_slice());

    // DIAG_GET_SOURCE_ROUTES: path order from the coordinator.
    let tid = session.host.request(&DiagGetSourceRoutes { start: 0 });
    session.exchange(&mut port);
    let response = session.host.response(tid);
    let routes: DiagGetSourceRoutesRsp = response
        .raw()
        .decode_response::<DiagGetSourceRoutesRsp>()
        .unwrap()
        .body
        .unwrap();
    let routes: Vec<(u16, Vec<u16>)> = routes
        .entries
        .iter()
        .map(|route| (route.dst, route.relays.iter().collect()))
        .collect();
    assert_eq!(
        routes,
        [(ED.0, vec![r1.0, R2.0]), (R2.0, vec![r1.0]), (r1.0, vec![])]
    );
    assert_eq!(nwk_counter(&mut session, &mut port, 0x0307), 1, "MTORRs");
    assert_eq!(
        nwk_counter(&mut session, &mut port, 0x0308),
        1,
        "Route Records"
    );
    assert_eq!(
        nwk_counter(&mut session, &mut port, 0x0309),
        1,
        "source-routed"
    );
    assert_eq!(nwk_counter(&mut session, &mut port, 0x030A), 0, "no miss");

    // Off (config 0x000D, mode only): the next unicast is routed by next
    // hop, still without discovery; the intervals are kept.
    assert_eq!(
        set_concentrator_config(&mut session, &mut port, &[0]),
        Status::Success
    );
    assert_eq!(
        concentrator_config(&mut session, &mut port),
        [0, 10, 0, 60, 0, 0]
    );
    mac(&mut port).clear_tx_history();
    let tid = session.host.request(&on_off_to(ED));
    session.exchange(&mut port);
    assert_eq!(session.host.status(tid), Status::Success.to_u8());
    let (header, _) = NwkHeader::parse(
        mac(&mut port)
            .tx_history()
            .iter()
            .find(|record| {
                NwkHeader::parse(record.payload.as_slice())
                    .is_some_and(|(header, _)| header.dst_addr == ED)
            })
            .expect("sent")
            .payload
            .as_slice(),
    )
    .unwrap();
    assert!(header.source_route.is_none(), "no source routing when off");
    assert!(sent_mtorrs(&mut port, &key).is_empty());

    // Invalid settings are refused and change nothing.
    for value in [
        &[3][..],
        &[2, 1, 0, 60, 0, 0],
        &[2, 10, 0, 5, 0, 0],
        &[2, 10],
    ] {
        assert_eq!(
            set_concentrator_config(&mut session, &mut port, value),
            Status::InvalidParameter,
            "{value:02X?}"
        );
    }
    assert_eq!(concentrator_config(&mut session, &mut port)[0], 0);

    // NWK_CONCENTRATOR: low-RAM, 15 s / 120 s, radius 10. Turning it on
    // announces the concentrator at once.
    let tid = session.host.request(&NwkConcentrator {
        mode: 1,
        min_s: 15,
        max_s: 120,
        radius: 10,
    });
    session.exchange(&mut port);
    assert_eq!(session.host.status(tid), Status::Success.to_u8());
    assert_eq!(
        concentrator_config(&mut session, &mut port),
        [1, 15, 0, 120, 0, 10]
    );
    let mtorrs = sent_mtorrs(&mut port, &key);
    assert_eq!(mtorrs.len(), 1);
    assert_eq!(mtorrs[0][1], 0x10, "many-to-one 2: no route record table");
}

/// Every (re)start of a network announces the concentrator: a wipe and a
/// new formation send a new startup MTORR at the first step, without
/// waiting for the 60 s period.
#[test]
fn a_new_network_announces_the_concentrator_again() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    port.set_concentrator(ncp_coordinator_app::port::ConcentratorSetting {
        mode: 2,
        min_s: 10,
        max_s: 60,
        radius: 0,
    })
    .unwrap();
    steps(&mut port, 2);
    let key = network_key(&port);
    assert_eq!(sent_mtorrs(&mut port, &key).len(), 1);

    pollster::block_on(port.leave_reset(false)).unwrap();
    pollster::block_on(port.form(ncp_chosen())).unwrap();
    mac(&mut port).clear_tx_history();
    steps(&mut port, 2);
    let key = network_key(&port);
    assert_eq!(
        sent_mtorrs(&mut port, &key).len(),
        1,
        "the new network's MTORR"
    );
}

/// `(src_nwk, src_ieee, relays)` of every `EVT_ROUTE_RECORD` received.
fn route_record_events(session: &mut Session) -> Vec<(ShortAddress, [u8; 8], Vec<u16>)> {
    let mut out = Vec::new();
    while let Some(event) = session.host.event(ids::EVT_ROUTE_RECORD) {
        let event: EvtRouteRecord = event.raw().decode().unwrap();
        out.push((
            ShortAddress(event.src_nwk),
            event.src_ieee.0,
            event.relays.iter().collect(),
        ));
    }
    out
}

/// `route_record_events`, `route_records_suppressed`,
/// `route_records_dropped` (0x070B..=0x070D).
fn route_record_counters(session: &mut Session, port: &mut TcPort<impl TcApp>) -> [u32; 3] {
    let tid = session.host.request(&DiagGetCounters { group_mask: 0x40 });
    session.exchange(port);
    let response = session.host.response(tid);
    let counters: DiagGetCountersRsp = response
        .raw()
        .decode_response::<DiagGetCountersRsp>()
        .unwrap()
        .body
        .unwrap();
    let value = |id| {
        counters
            .counters
            .iter()
            .find(|counter| counter.id == id)
            .map(|counter| counter.value)
            .unwrap_or_else(|| panic!("counter {id:#06x}"))
    };
    [value(0x070B), value(0x070C), value(0x070D)]
}

/// A Route Record of `source` with `relays` (Route Record order), as the
/// NCP's neighbour `last_hop` hands it on.
fn route_record_from<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    key: &[u8; 16],
    last_hop: ShortAddress,
    source: ShortAddress,
    relays: &[ShortAddress],
    frame_counter: u32,
) {
    let mut payload = vec![NwkCommandId::RouteRecord as u8, relays.len() as u8];
    for relay in relays {
        payload.extend_from_slice(&relay.0.to_le_bytes());
    }
    receive(
        port,
        last_hop,
        -55,
        secured_nwk_frame(
            key,
            NwkFrameType::Command,
            (source, ROUTER_IEEE),
            ShortAddress::COORDINATOR,
            frame_counter,
            &payload,
        ),
    );
}

/// An opted-in host (`host_caps` bit5) gets `EVT_ROUTE_RECORD` for the
/// Route Records the NCP accepts as a concentrator: the relays in Route
/// Record order, the device's IEEE when the NCP knows it, at most one per
/// device per discovery period (60 s) unless its path changed; the ones
/// held back are counted. A host that did not opt in gets none.
#[test]
fn route_records_reach_an_opted_in_host_once_per_device_and_period() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let key = network_key(&port);
    let (mut session, ncp_caps) =
        Session::negotiated_with(&mut port, host_caps::ROUTE_RECORD_EVENTS);
    assert_ne!(ncp_caps & caps::ROUTE_RECORD_EVENTS, 0, "capability bit 26");
    if cfg!(feature = "compact") {
        assert_eq!(
            set_concentrator_config(&mut session, &mut port, &[2]),
            Status::Success
        );
    }
    let r1 = admitted_router(&mut port);
    steps(&mut port, 2);

    // The end device behind R2 and R1: relays nearest the device first.
    route_record_from(&mut port, &key, r1, ED, &[R2, r1], 0x300);
    session.exchange(&mut port);
    assert_eq!(
        route_record_events(&mut session),
        [(ED, [0; 8], vec![R2.0, r1.0])],
        "an IEEE the NCP does not know is sent as zero"
    );
    // R1's own record: a neighbour, no relays, its IEEE known.
    route_record_from(&mut port, &key, r1, r1, &[], 0x301);
    session.exchange(&mut port);
    assert_eq!(
        route_record_events(&mut session),
        [(r1, ROUTER_IEEE, vec![])]
    );

    // The same path within the period: held back, counted.
    route_record_from(&mut port, &key, r1, ED, &[R2, r1], 0x302);
    session.exchange(&mut port);
    assert!(route_record_events(&mut session).is_empty());
    assert_eq!(route_record_counters(&mut session, &mut port), [2, 1, 0]);

    // A new path at once.
    route_record_from(&mut port, &key, r1, ED, &[r1], 0x303);
    session.exchange(&mut port);
    assert_eq!(
        route_record_events(&mut session),
        [(ED, [0; 8], vec![r1.0])]
    );

    // The same path once the period passed.
    run_seconds(&mut port, 61);
    route_record_from(&mut port, &key, r1, ED, &[r1], 0x304);
    session.exchange(&mut port);
    assert_eq!(route_record_events(&mut session).len(), 1);
    assert_eq!(route_record_counters(&mut session, &mut port), [4, 1, 0]);

    // A host that does not opt in: the capability is still announced, no
    // events, nothing counted.
    let (mut plain, ncp_caps) = Session::negotiated_with(&mut port, 0);
    assert_ne!(ncp_caps & caps::ROUTE_RECORD_EVENTS, 0);
    route_record_from(&mut port, &key, r1, ED, &[R2, r1], 0x305);
    plain.exchange(&mut port);
    assert!(route_record_events(&mut plain).is_empty());
    assert_eq!(route_record_counters(&mut plain, &mut port), [0, 0, 0]);
}

// ── Install-code admission keys (SEC_SET_INSTALL_KEY, spec 7.5) ──────

/// The key the host derived from the Silicon Labs example install code
/// (zigbee-crypto vector).
const INSTALL_KEY: [u8; 16] = [
    0xFA, 0x80, 0x81, 0xCA, 0xAA, 0x41, 0xD5, 0xAD, 0xE9, 0xB5, 0x65, 0x87, 0x99, 0x26, 0x8B, 0x88,
];
const IEEE_C: [u8; 8] = [0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8];

fn rx_on_end_device() -> CapabilityInfo {
    CapabilityInfo {
        device_type_ffd: false,
        mains_powered: true,
        rx_on_when_idle: true,
        security_capable: true,
        allocate_address: true,
    }
}

fn set_install_key(
    session: &mut Session,
    port: &mut TcPort<impl TcApp>,
    ieee: [u8; 8],
    key: [u8; 16],
    ttl_s: u32,
) -> u8 {
    let tid = session.host.request(&SecSetInstallKey {
        ieee: Ieee(ieee),
        key,
        ttl_s,
    });
    session.exchange(port);
    session.host.status(tid)
}

fn permit_join(
    session: &mut Session,
    port: &mut TcPort<impl TcApp>,
    duration_s: u8,
    flags: u8,
) -> u8 {
    let tid = session.host.request(&NwkPermitJoin {
        duration_s,
        target: 0x0000,
        flags,
    });
    session.exchange(port);
    session.host.status(tid)
}

/// The security / TC counters (`0x05xx`).
fn security_counters(session: &mut Session, port: &mut TcPort<impl TcApp>) -> Vec<(u16, u32)> {
    let tid = session.host.request(&DiagGetCounters { group_mask: 0x10 });
    session.exchange(port);
    let response = session.host.response(tid);
    let counters: DiagGetCountersRsp = response
        .raw()
        .decode_response::<DiagGetCountersRsp>()
        .unwrap()
        .body
        .unwrap();
    counters
        .counters
        .iter()
        .map(|counter| (counter.id, counter.value))
        .collect()
}

/// Every `EVT_DEVICE_JOINED` the host received, as `(ieee, decision)`.
fn joined_events(session: &mut Session) -> Vec<([u8; 8], u8)> {
    let mut out = Vec::new();
    while let Some(event) = session.host.event(ids::EVT_DEVICE_JOINED) {
        let event = event.raw().decode::<EvtDeviceJoined>().unwrap();
        out.push((event.ieee.0, event.decision));
    }
    out
}

/// The APS Transport-Key commands the NCP sent (APS frames secured with a
/// key-transport key), oldest first.
fn transport_key_frames(mac: &MockMac) -> Vec<Vec<u8>> {
    mac.tx_history()
        .iter()
        .filter_map(|tx| {
            let frame = tx.payload.as_slice();
            let (nwk, nwk_len) = NwkHeader::parse(frame)?;
            if nwk.frame_control.frame_type != NwkFrameType::Data as u8 {
                return None;
            }
            let aps = &frame[nwk_len..];
            let (header, header_len) = ApsHeader::parse(aps)?;
            if header.frame_control.frame_type != ApsFrameType::Command as u8
                || !header.frame_control.security
            {
                return None;
            }
            let (security, _) = ApsSecurityHeader::parse(&aps[header_len..])?;
            (ApsSecurityHeader::key_identifier(security.security_control) == KEY_ID_KEY_TRANSPORT)
                .then(|| aps.to_vec())
        })
        .collect()
}

/// The APS command of `frame` decrypted with the key-transport key derived
/// from `link_key`; `None` when it does not authenticate under it.
fn open_transport_key(frame: &[u8], link_key: &[u8; 16]) -> Option<Vec<u8>> {
    let (_, header_len) = ApsHeader::parse(frame)?;
    let (security, security_len) = ApsSecurityHeader::parse(&frame[header_len..])?;
    let aad_len = header_len + security_len;
    let mut aad = frame[..aad_len].to_vec();
    aad[header_len] |= SEC_LEVEL_ENC_MIC_32;
    ApsSecurity::new()
        .decrypt(
            &aad,
            &frame[aad_len..],
            &derive_key_transport_key(link_key),
            &security,
        )
        .map(|plain| plain.to_vec())
}

/// Capability bit 27 and capacity 22; every status of
/// `SEC_SET_INSTALL_KEY`; entries are RAM only and dropped by
/// `NWK_LEAVE_RESET`.
#[test]
fn install_keys_are_advertised_and_every_status_is_answered() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let (mut session, ncp_caps) = Session::negotiated_with(&mut port, 0);
    assert_ne!(ncp_caps & caps::INSTALL_KEYS, 0);
    assert_ne!(ncp_caps & caps::INSTALL_CODES, 0);
    assert!(
        session
            .capacities
            .contains(&(capacity::INSTALL_KEY_TABLE, 8))
    );

    // INVALID_PARAMETER: reserved IEEEs, a lifetime beyond 24 h, an
    // all-zero key to add.
    for (ieee, key, ttl_s) in [
        ([0; 8], INSTALL_KEY, 60),
        ([0xFF; 8], INSTALL_KEY, 60),
        ([0xFF; 8], [0; 16], 0),
        (PEER_IEEE, INSTALL_KEY, 86_401),
        (PEER_IEEE, [0; 16], 60),
    ] {
        assert_eq!(
            set_install_key(&mut session, &mut port, ieee, key, ttl_s),
            Status::InvalidParameter.to_u8(),
            "{ieee:02X?} {ttl_s}"
        );
    }
    // Removing an absent entry succeeds (the key is ignored).
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, [0; 16], 0),
        Status::Success.to_u8()
    );
    // Eight entries, the longest lifetime included; the ninth is NO_SPACE.
    let ieee = |index: u8| [0x5E, index, 0x5E, 0x5E, 0x5E, 0x5E, 0x5E, 0x5E];
    for index in 0..8 {
        assert_eq!(
            set_install_key(
                &mut session,
                &mut port,
                ieee(index),
                [index + 1; 16],
                86_400
            ),
            Status::Success.to_u8()
        );
    }
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, INSTALL_KEY, 60),
        Status::NoSpace.to_u8()
    );
    // Replace and remove on a full table.
    assert_eq!(
        set_install_key(&mut session, &mut port, ieee(2), INSTALL_KEY, 120),
        Status::Success.to_u8()
    );
    assert_eq!(
        set_install_key(&mut session, &mut port, ieee(3), [0; 16], 0),
        Status::Success.to_u8()
    );
    let table = port.app().tc_table();
    assert_eq!(table.install_keys().count(), 7);
    let replaced = table.install_key(&ieee(2)).unwrap();
    assert_eq!(replaced.key(), &INSTALL_KEY);
    assert!(replaced.remaining_secs <= 120);
    assert!(table.install_key(&ieee(3)).is_none());
    // Nothing reaches the Trust Center's device table.
    assert_eq!(table.devices().count(), 0);

    // An install-codes-only window and the entries end with the network.
    assert_eq!(
        permit_join(&mut session, &mut port, 60, 0x03),
        Status::Success.to_u8()
    );
    assert!(port.install_codes_only());
    let leave = session.host.request(&NwkLeaveReset { flags: 0 });
    session.exchange(&mut port);
    assert_eq!(session.host.status(leave), Status::Success.to_u8());
    assert_eq!(port.app().tc_table().install_keys().count(), 0);
    assert!(!port.install_codes_only());
    // INVALID_STATE without a network.
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, INSTALL_KEY, 60),
        Status::InvalidState.to_u8()
    );
    // A new network starts without entries.
    pollster::block_on(port.form(ncp_chosen())).unwrap();
    assert_eq!(port.app().tc_table().install_keys().count(), 0);
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, INSTALL_KEY, 60),
        Status::Success.to_u8()
    );
}

/// A device joining through the MAC with an admission entry gets the
/// network key under the key-transport key of its install-code key: the
/// frame does not authenticate under the well-known key.
/// A host that derived a wrong install key: the joiner cannot decrypt its
/// Transport-Key and never announces itself. The NCP (default: no
/// link-key exchange required) sends the key again only until the join
/// timeout, then removes the admission (`EVT_DEVICE_LEFT` removed by the
/// Trust Center); nothing is resent afterwards.
#[test]
fn a_wrong_install_key_join_is_resent_only_until_the_join_timeout() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(tc_require_key_exchange(&mut session, &mut port), Some(0));
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, [0x77; 16], 600),
        Status::Success.to_u8()
    );
    assert_eq!(
        permit_join(&mut session, &mut port, 60, 0x01),
        Status::Success.to_u8()
    );
    mac(&mut port).clear_tx_history();
    let child = associate_while_open(&mut port, PEER_IEEE, rx_on_end_device());
    while port.take_device_event().is_some() {}
    run_seconds(&mut port, 60);
    let sent = transport_key_frames(mac(&mut port)).len();
    let timeout = u32::from(
        port.app()
            .device()
            .bdb()
            .attributes()
            .trust_center_node_join_timeout,
    );
    assert!(
        (2..=1 + timeout as usize / 5).contains(&sent),
        "{sent} Transport-Keys within a {timeout} s join timeout"
    );
    let mut left = false;
    while let Some(event) = port.take_device_event() {
        if let DeviceEvent::Left {
            nwk, ieee, flags, ..
        } = event
        {
            assert_eq!((nwk, ieee), (child.0, PEER_IEEE));
            assert_ne!(flags & left::FLAG_REMOVED_BY_TC, 0);
            left = true;
        }
    }
    assert!(left, "the admission is removed");
    assert!(port.app().tc_table().device(&PEER_IEEE).is_none());

    mac(&mut port).clear_tx_history();
    run_seconds(&mut port, 120);
    assert!(transport_key_frames(mac(&mut port)).is_empty());
}

/// `ieee` associates at the MAC and fetches the answer 0.7 s later, as a
/// sleepy device does: only then the Trust Center hears of it. A step every
/// tenth of a second; returns its address after a second.
fn associate_slowly<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, ieee: [u8; 8]) -> ShortAddress {
    let pan = pan(port);
    mac(port).hold_association_deliveries(true);
    mac(port).enqueue_command_event(MacCommandEvent::AssociationRequest(
        MlmeAssociateIndication {
            device_address: ieee,
            coordinator_address: MacAddress::Short(pan, ShortAddress::COORDINATOR),
            capability_info: rx_on_end_device(),
            lqi: 180,
            security_use: false,
        },
    ));
    for tenth in 0..10 {
        if tenth == 7 {
            let response = mac(port).association_responses().last().unwrap().clone();
            assert_eq!(response.status, AssociationStatus::Success);
            mac(port).enqueue_command_event(MacCommandEvent::AssociationResponseDelivery(
                MlmeAssociateResponseDelivery {
                    device_address: ieee,
                    short_address: response.short_address,
                    status: response.status,
                    result: Ok(()),
                },
            ));
        }
        steps(port, 1);
        pollster::block_on(mac(port).delay_micros(100_000));
    }
    let response = mac(port).association_responses().last().unwrap();
    response.short_address
}

/// NWK Leave commands the NCP sent since the history was cleared.
fn sent_leaves<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, key: &[u8; 16]) -> usize {
    mac(port)
        .tx_history()
        .iter()
        .filter(|tx| {
            NwkHeader::parse(tx.payload.as_slice()).is_some_and(|(header, _)| {
                header.frame_control.security
                    && header.frame_control.frame_type == NwkFrameType::Command as u8
                    && decrypt_sent(key, tx.payload.as_slice()).1[0] == NwkCommandId::Leave as u8
            })
        })
        .count()
}

/// zigbee-rs#160: a joiner that never used its network key associates again
/// around the 15 s deadline of that attempt. The deadline ends the first
/// attempt only: the second is admitted, stays, and has its own deadline.
/// Another joiner that fails meanwhile is removed at its own time.
#[test]
fn a_join_deadline_ends_only_its_own_attempt() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    for finishes in [true, false] {
        // The second association, in tenths of a second after the first.
        for tenths in 100..=165 {
            let case = format!("again after {tenths} tenths, finishes {finishes}");
            formed_port!(port);
            let key = network_key(&port);
            pollster::block_on(port.permit_join(200, 0x0000)).unwrap();
            associate_slowly(&mut port, PEER_IEEE);
            associate_slowly(&mut port, IEEE_B);
            for _ in 20..tenths {
                pollster::block_on(mac(&mut port).delay_micros(100_000));
                steps(&mut port, 1);
            }
            mac(&mut port).clear_tx_history();
            let second = associate_slowly(&mut port, PEER_IEEE);
            assert!(
                !transport_key_frames(mac(&mut port)).is_empty(),
                "{case}: the second attempt gets the network key"
            );
            if finishes {
                receive(
                    &mut port,
                    second,
                    -40,
                    device_annce_frame(&key, second, PEER_IEEE, 0x8C, 1),
                );
            }
            run_seconds(&mut port, 11);
            let record = port.app().tc_table().device(&PEER_IEEE).copied();
            assert_eq!(
                record.map(|record| record.short_address),
                Some(second),
                "{case}: still admitted, 12 s after its association"
            );
            assert!(
                port.app().tc_table().device(&IEEE_B).is_none(),
                "{case}: the other joiner's deadline expired"
            );
            run_seconds(&mut port, 30);
            assert_eq!(
                port.app().tc_table().device(&PEER_IEEE).is_some(),
                finishes,
                "{case}: 42 s after its association"
            );
            assert_eq!(is_child(&port, &PEER_IEEE), finishes, "{case}");
            assert_eq!(sent_leaves(&mut port, &key), 0, "{case}");
        }
    }
}

/// An unsecured NWK Rejoin Request, the start of a Trust Center rejoin.
fn trust_center_rejoin_request(source: (ShortAddress, [u8; 8]), capability: u8) -> MacFrame {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            src_ieee_present: true,
            ..Default::default()
        },
        dst_addr: ShortAddress(0),
        src_addr: source.0,
        radius: 1,
        seq_number: 0x5A,
        dst_ieee: None,
        src_ieee: Some(source.1),
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 64];
    let len = header.serialize(&mut bytes);
    bytes[len..len + 2].copy_from_slice(&[NwkCommandId::RejoinRequest as u8, capability]);
    MacFrame::from_slice(&bytes[..len + 2]).unwrap()
}

/// The host removes a child and the device starts a Trust Center rejoin
/// before it saw the Leave: it goes, with joining closed or open. It gets no
/// network key once its record is forgotten too, as the hub does with every
/// removal; until then an open window still admits it to its old membership.
#[test]
fn a_trust_center_rejoin_does_not_undo_the_hosts_removal() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    for joining_open in [false, true] {
        for forgotten in [false, true] {
            let case = format!("joining open {joining_open}, record forgotten {forgotten}");
            formed_port!(port);
            let key = network_key(&port);
            let child = associate(&mut port, PEER_IEEE);
            receive(
                &mut port,
                child,
                -40,
                device_annce_frame(&key, child, PEER_IEEE, 0x8C, 1),
            );
            run_seconds(&mut port, 20);
            assert!(is_child(&port, &PEER_IEEE), "{case}");
            assert!(port.app().tc_table().device(&PEER_IEEE).is_some());
            pollster::block_on(port.permit_join(if joining_open { 200 } else { 0 }, 0)).unwrap();
            mac(&mut port).clear_tx_history();

            assert_eq!(port.remove_child(PEER_IEEE), Ok(true));
            if forgotten {
                assert_eq!(port.forget_device(PEER_IEEE), Ok(true));
            }
            receive(
                &mut port,
                child,
                -40,
                trust_center_rejoin_request((child, PEER_IEEE), 0xCC),
            );
            run_seconds(&mut port, 60);
            assert!(!is_child(&port, &PEER_IEEE), "{case}");
            assert_eq!(sent_leaves(&mut port, &key), 1, "{case}");
            if forgotten || !joining_open {
                assert!(transport_key_frames(mac(&mut port)).is_empty(), "{case}");
            }
        }
    }
}

#[test]
fn an_install_key_join_transports_the_network_key_under_it() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    let key = network_key(&port);
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, INSTALL_KEY, 600),
        Status::Success.to_u8()
    );
    assert_eq!(
        permit_join(&mut session, &mut port, 60, 0x01),
        Status::Success.to_u8()
    );
    mac(&mut port).clear_tx_history();
    let child = associate_while_open(&mut port, PEER_IEEE, rx_on_end_device());

    let frames = transport_key_frames(mac(&mut port));
    assert_eq!(frames.len(), 1, "one Transport-Key");
    assert!(open_transport_key(&frames[0], &DEFAULT_TC_LINK_KEY).is_none());
    let command = open_transport_key(&frames[0], &INSTALL_KEY).expect("install-key protected");
    assert_eq!(command[0], 0x05, "Transport-Key");
    assert_eq!(command[1], 0x01, "standard network key");
    assert_eq!(&command[2..18], &key);
    assert_eq!(&command[19..27], &PEER_IEEE);

    let device = *port.app().tc_table().device(&PEER_IEEE).unwrap();
    assert_eq!(device.link_key, INSTALL_KEY);
    // Application-provisioned: without its entry the key admits no
    // install-codes-only association.
    assert_eq!(
        device.key_origin,
        zigbee_bdb::trust_center::TrustCenterKeyOrigin::ApplicationProvisioned
    );
    assert_eq!(device.short_address, child);
    assert!(
        port.app()
            .tc_table()
            .install_key(&PEER_IEEE)
            .unwrap()
            .admitted
    );

    session.exchange(&mut port);
    assert_eq!(joined_events(&mut session), [(PEER_IEEE, joined::ADMITTED)]);
    let counters = security_counters(&mut session, &mut port);
    assert!(counters.contains(&(0x0501, 1)), "{counters:04X?}");
    assert!(counters.contains(&(0x0506, 1)), "{counters:04X?}");

    // Without an entry the next device joins on the well-known key; it is
    // not counted as an install-key join.
    mac(&mut port).clear_tx_history();
    associate_while_open(&mut port, IEEE_B, rx_on_end_device());
    let frames = transport_key_frames(mac(&mut port));
    assert_eq!(frames.len(), 1);
    assert!(open_transport_key(&frames[0], &DEFAULT_TC_LINK_KEY).is_some());
    session.exchange(&mut port);
    let counters = security_counters(&mut session, &mut port);
    assert!(counters.contains(&(0x0501, 2)), "{counters:04X?}");
    assert!(counters.contains(&(0x0506, 1)), "{counters:04X?}");
}

/// `NWK_PERMIT_JOIN` flags bit1: a device without an admission entry is
/// refused, one with an entry admitted; the policy ends with an accepted
/// request without bit1 and when the window expires.
#[test]
fn an_install_codes_only_window_admits_only_install_code_joins() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    assert_eq!(
        set_install_key(&mut session, &mut port, PEER_IEEE, INSTALL_KEY, 600),
        Status::Success.to_u8()
    );
    assert_eq!(
        permit_join(&mut session, &mut port, 60, 0x03),
        Status::Success.to_u8()
    );
    assert!(port.install_codes_only());

    mac(&mut port).clear_tx_history();
    associate_while_open(&mut port, IEEE_B, rx_on_end_device());
    assert!(
        transport_key_frames(mac(&mut port)).is_empty(),
        "no key sent"
    );
    assert!(port.app().tc_table().device(&IEEE_B).is_none());
    associate_while_open(&mut port, PEER_IEEE, rx_on_end_device());
    let frames = transport_key_frames(mac(&mut port));
    assert_eq!(frames.len(), 1);
    assert!(open_transport_key(&frames[0], &INSTALL_KEY).is_some());
    session.exchange(&mut port);
    assert_eq!(
        joined_events(&mut session),
        [(IEEE_B, joined::DENIED), (PEER_IEEE, joined::ADMITTED)]
    );
    let counters = security_counters(&mut session, &mut port);
    for expected in [(0x0501, 1), (0x0502, 1), (0x0506, 1)] {
        assert!(counters.contains(&expected), "{counters:04X?}");
    }

    // An accepted NWK_PERMIT_JOIN without bit1 ends the policy; joining
    // stays open to any device.
    assert_eq!(
        permit_join(&mut session, &mut port, 60, 0x01),
        Status::Success.to_u8()
    );
    assert!(!port.install_codes_only());
    mac(&mut port).clear_tx_history();
    associate_while_open(&mut port, IEEE_C, rx_on_end_device());
    let frames = transport_key_frames(mac(&mut port));
    assert_eq!(frames.len(), 1);
    assert!(open_transport_key(&frames[0], &DEFAULT_TC_LINK_KEY).is_some());
    session.exchange(&mut port);
    assert_eq!(joined_events(&mut session), [(IEEE_C, joined::ADMITTED)]);

    // An install-codes-only window ends when joining closes on the NCP.
    assert_eq!(
        permit_join(&mut session, &mut port, 2, 0x03),
        Status::Success.to_u8()
    );
    assert!(port.install_codes_only());
    for _ in 0..4 {
        pollster::block_on(mac(&mut port).delay_micros(1_000_000));
        session.exchange(&mut port);
    }
    assert_eq!(port.permit_join_remaining_s(), 0);
    assert!(!port.install_codes_only());
    // So does closing it, and a window with bit1 and duration 0 is closed.
    assert_eq!(
        permit_join(&mut session, &mut port, 30, 0x02),
        Status::Success.to_u8()
    );
    assert!(port.install_codes_only());
    assert_eq!(
        permit_join(&mut session, &mut port, 0, 0x02),
        Status::Success.to_u8()
    );
    assert!(!port.install_codes_only());
    assert_eq!(port.permit_join_remaining_s(), 0);
}

/// A port without admission keys (an NCP image without `INSTALL_KEYS`):
/// only the required `CoordinatorPort` methods, delegated to the real one.
struct NoInstallKeys<'p, A: TcApp>(&'p mut TcPort<A>);

impl<A: TcApp> CoordinatorPort for NoInstallKeys<'_, A> {
    fn ieee(&self) -> [u8; 8] {
        self.0.ieee()
    }
    fn state(&self) -> ncp_coordinator_app::port::NetworkState {
        self.0.state()
    }
    fn info(&self) -> ncp_coordinator_app::port::NetworkInfo {
        self.0.info()
    }
    fn frame_counters(&self) -> ncp_coordinator_app::port::FrameCounters {
        self.0.frame_counters()
    }
    fn network_key(&self, which: u8) -> Option<([u8; 16], u8)> {
        self.0.network_key(which)
    }
    fn permit_join_remaining_s(&self) -> u8 {
        self.0.permit_join_remaining_s()
    }
    fn take_indication(&mut self) -> Option<ncp_coordinator_app::port::Indication> {
        self.0.take_indication()
    }
    fn take_device_event(&mut self) -> Option<DeviceEvent> {
        self.0.take_device_event()
    }
    async fn init(&mut self, nwk_fc_floor: u32, aps_fc_floor: u32) -> Result<(), OpError> {
        self.0.init(nwk_fc_floor, aps_fc_floor).await
    }
    async fn form(&mut self, params: FormParams) -> Result<(), OpError> {
        self.0.form(params).await
    }
    async fn permit_join(&mut self, duration_s: u8, target: u16) -> Result<(), OpError> {
        self.0.permit_join(duration_s, target).await
    }
    async fn send(&mut self, request: &DataRequest) -> Result<DataConfirm, OpError> {
        self.0.send(request).await
    }
    async fn leave_reset(&mut self, announce_leave: bool) -> Result<(), OpError> {
        self.0.leave_reset(announce_leave).await
    }
}

/// Without the capability `SEC_SET_INSTALL_KEY` and an install-codes-only
/// `NWK_PERMIT_JOIN` are `UNSUPPORTED_COMMAND`: never a window without the
/// restriction asked for.
#[test]
fn without_install_keys_the_commands_are_unsupported() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut host = Host::new(1_000);
    let mut pipe = Pipe::default();
    let log = LogRing::<8>::new();
    let mut ncp = Ncp::<8>::new(identity(), 0xC0FF_EE03, 1_000);
    let mut now = 1_000;
    let mut exchange = |host: &mut Host, port: &mut TcPort<_>| {
        for _ in 0..8 {
            now += 1_000;
            host.pump(now, &mut pipe);
            let mut limited = NoInstallKeys(port);
            ncp.service(now, &mut pipe, &mut limited, &log);
            while pollster::block_on(ncp.drive(&mut limited, || 0)) {}
            ncp.service(now, &mut pipe, &mut limited, &log);
            host.pump(now, &mut pipe);
        }
    };
    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"pipe-host"),
    });
    exchange(&mut host, &mut port);
    let response = host.response(negotiate);
    let negotiated: SysNegotiateRsp = response
        .raw()
        .decode_response::<SysNegotiateRsp>()
        .unwrap()
        .body
        .unwrap();
    assert_eq!(negotiated.ncp_caps & caps::INSTALL_KEYS, 0);
    assert_eq!(negotiated.capacity(capacity::INSTALL_KEY_TABLE), Some(0));

    let set = host.request(&SecSetInstallKey {
        ieee: Ieee(PEER_IEEE),
        key: INSTALL_KEY,
        ttl_s: 60,
    });
    let only = host.request(&NwkPermitJoin {
        duration_s: 60,
        target: 0x0000,
        flags: 0x03,
    });
    exchange(&mut host, &mut port);
    assert_eq!(host.status(set), Status::UnsupportedCommand.to_u8());
    assert_eq!(host.status(only), Status::UnsupportedCommand.to_u8());
    assert_eq!(port.permit_join_remaining_s(), 0, "joining stays closed");
    assert_eq!(port.app().tc_table().install_keys().count(), 0);
}

/// A System request that changes what the stack does (`SYS_SET_CONFIG`
/// `concentrator`: an immediate MTORR) is host activity: the next stack
/// step runs its maintenance at once, not an idle interval later. Session
/// and diagnostics requests are not.
#[test]
fn stack_settings_on_the_system_endpoint_are_host_activity() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let mut session = Session::negotiated(&mut port);
    let serve = |session: &mut Session, port: &mut TcPort<_>| {
        for _ in 0..4 {
            session.now += 1_000;
            session.host.pump(session.now, &mut session.pipe);
            session
                .ncp
                .service(session.now, &mut session.pipe, port, &session.log);
        }
        session.ncp.take_host_activity()
    };
    let _ = serve(&mut session, &mut port);

    let echo = session.host.request(&SysEcho {
        data: zigbee_zrhp::codec::Rest(b"ping"),
    });
    assert!(!serve(&mut session, &mut port), "SYS_ECHO is not activity");
    let _ = session.host.response(echo);

    let set = session.host.request(&SysSetConfig {
        values: List::new(&[ConfigValue {
            id: config::CONCENTRATOR,
            value: Bytes8(&[2]),
        }]),
    });
    assert!(
        serve(&mut session, &mut port),
        "the concentrator setting is"
    );
    let _ = session.host.response(set);
}

/// `TBL_PUSH` with `LINK_KEY_BATCH`: a key the Trust Center of the backup
/// negotiated stays one (its device pairs again with the global key, #158),
/// any other is the host's; its incoming floor goes with it. A device the
/// NCP knows with another key keeps it; that, an address given twice, a
/// malformed key and a full table are told apart.
#[test]
fn pushed_link_keys_keep_what_they_were() {
    use zigbee_bdb::trust_center::{
        MAX_TRUST_CENTER_DEVICES, TrustCenterKeyAttributes as Attributes,
        TrustCenterKeyOrigin as Origin,
    };
    use zigbee_zrhp::msg::tables::{TblPush, TblPushRsp};
    use zigbee_zrhp::records::{DeviceRecord, LinkBlock, Record, record_type};

    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let (mut session, ncp_caps) = Session::negotiated_with(&mut port, 0);
    assert_ne!(ncp_caps & caps::LINK_KEY_BATCH, 0);
    let ieee = |i: usize| [i as u8, (i >> 8) as u8, 0x55, 0x66, 0x77, 0x88, 0x99, 0xD0];
    let record = |i: usize, key: [u8; 16], origin: u8, attrs: u8| {
        Record::Device(DeviceRecord {
            ieee: Ieee(ieee(i)),
            nwk: 0xFFFF,
            flags: 0,
            child: None,
            link: Some(LinkBlock {
                key,
                key_seq: 0,
                attrs,
                origin,
                tx_counter: 0,
                rx_floor: 50_000,
            }),
        })
    };
    let mut push = |port: &mut TcPort<_>, records: &[Record<'static>]| -> Vec<Status> {
        let tid = session.host.request(&TblPush {
            table: record_type::DEVICE,
            flags: 0,
            records: List::new(records),
        });
        session.exchange(port);
        let response = session.host.response(tid);
        let response = response.raw().decode_response::<TblPushRsp>().unwrap();
        let results = response.body.unwrap().results;
        results.iter().map(|result| result.status).collect()
    };
    let own = [0x42; 16];
    let results = push(
        &mut port,
        &[
            record(0, own, 2, 2),
            record(1, own, 4, 2),
            record(2, own, 1, 1),
            record(3, own, 3, 2),
            record(4, own, 0, 2),
            record(5, DEFAULT_TC_LINK_KEY, 0, 0),
            record(6, own, 2, 7),
        ],
    );
    assert_eq!(results[..6], [Status::Success; 6]);
    assert_eq!(results[6], Status::InvalidParameter);
    fn known<A: TcApp>(port: &TcPort<A>, ieee: [u8; 8]) -> Option<(Origin, Attributes)> {
        let device = port.app().tc_table().device(&ieee)?;
        Some((device.key_origin, device.key_attributes))
    }
    let expected_0 = Some((Origin::GeneratedUnique, Attributes::Verified));
    let expected = [
        expected_0,
        Some((Origin::EzspHashed, Attributes::Verified)),
        Some((Origin::InstallCode, Attributes::Unverified)),
        Some((Origin::ApplicationProvisioned, Attributes::Provisional)),
        Some((Origin::ApplicationProvisioned, Attributes::Provisional)),
        Some((Origin::DefaultGlobal, Attributes::Provisional)),
        None,
    ];
    for (i, expected) in expected.into_iter().enumerate() {
        assert_eq!(known(&port, ieee(i)), expected, "device {i}");
    }
    assert_eq!(port.device(0).unwrap().link.unwrap().rx_floor, 50_000);
    let results = push(
        &mut port,
        &[
            record(0, own, 1, 0),
            record(1, [0x43; 16], 2, 2),
            record(6, own, 2, 2),
            record(6, own, 2, 2),
        ],
    );
    assert_eq!(
        results,
        [
            Status::Success,
            Status::Conflict,
            Status::Success,
            Status::AlreadyExists
        ]
    );
    assert_eq!(known(&port, ieee(0)), expected_0);
    assert_eq!(port.device(1).unwrap().link.unwrap().key, own);
    let mut next = 7;
    while next + 8 <= MAX_TRUST_CENTER_DEVICES {
        let records: Vec<_> = (next..next + 8).map(|i| record(i, own, 2, 2)).collect();
        assert_eq!(push(&mut port, &records), [Status::Success; 8]);
        next += 8;
    }
    // One place is left: the second device of the request has none.
    let records = [record(next, own, 2, 2), record(next + 1, own, 2, 2)];
    assert_eq!(
        push(&mut port, &records),
        [Status::Success, Status::NoSpace]
    );
}

/// The coordinator has more places for neighbors than its child journal has
/// records: what does not fit is given up in the live table too, a departure
/// first, instead of being taken for saved.
#[test]
fn a_departure_the_child_journal_cannot_hold_is_given_up() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    formed_port!(port);
    let device = port.app_mut().device_mut();
    let nwk = device.aps_mut().nwk_mut();
    for index in 1..=2u8 {
        let short = ShortAddress(0x2000 + u16::from(index));
        assert!(nwk.neighbor_table_mut().note_departed([index; 8], short));
    }
    for index in 1..MAX_PERSISTED_CHILDREN as u8 {
        let short = ShortAddress(0x3000 + u16::from(index));
        assert!(nwk.restore_child([0x80 | index; 8], short, true, true, false, 8));
    }
    let mut store = RamChildTableStore::new();
    assert_eq!(device.save_child_table_if_dirty(&mut store), Ok(true));
    let stored = store.load().unwrap().unwrap();
    let unreported = stored.children().filter(|child| child.departure_pending);
    assert_eq!(
        (stored.len(), unreported.count()),
        (MAX_PERSISTED_CHILDREN, 1)
    );
    let live = device.aps().nwk().neighbor_table();
    assert_eq!(live.children().count(), MAX_PERSISTED_CHILDREN - 1);
    assert_eq!(live.departed().count(), 1);
}

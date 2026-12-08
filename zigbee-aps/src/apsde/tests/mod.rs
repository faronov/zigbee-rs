//! APSDE tests on the mock MAC. Shared fixtures and frame builders live here;
//! the tests are grouped by topic in the submodules.

use super::*;
#[cfg(feature = "router")]
use crate::frames::{FRAG_FIRST, FRAG_SUBSEQUENT};

#[cfg(feature = "router")]
use core::future::Future;
#[cfg(feature = "router")]
use core::task::{Context, Poll, Waker};
#[cfg(feature = "router")]
use std::sync::Arc;
#[cfg(feature = "router")]
use std::task::Wake;
#[cfg(feature = "router")]
use zigbee_mac::CapabilityInfo;
use zigbee_mac::mock::MockMac;
#[cfg(feature = "router")]
use zigbee_mac::mock::TxRecord;
use zigbee_nwk::{DeviceType, NwkLayer};
#[cfg(feature = "router")]
use zigbee_types::MacAddress;
use zigbee_types::PanId;

const TEST_PAN: PanId = PanId(0x1234);
const TEST_NETWORK_KEY: [u8; 16] = [0x31; 16];
const LOCAL_IEEE: IeeeAddress = [0x10; 8];
const TC_IEEE: IeeeAddress = [0x20; 8];
#[cfg(feature = "router")]
const CHILD_IEEE: IeeeAddress = [0x30; 8];
const PARENT_IEEE: IeeeAddress = [0x40; 8];
#[cfg(feature = "router")]
const UNIQUE_TCLK: crate::security::AesKey = [0x5C; 16];
const LOCAL_SHORT: ShortAddress = ShortAddress(0x1111);
const CHILD_SHORT: ShortAddress = ShortAddress(0x2222);

#[cfg(feature = "router")]
struct NoopWake;

#[cfg(feature = "router")]
impl Wake for NoopWake {
    fn wake(self: Arc<Self>) {}
}

#[cfg(feature = "router")]
fn block_on<F: Future>(future: F) -> F::Output {
    let waker = Waker::from(Arc::new(NoopWake));
    let mut context = Context::from_waker(&waker);
    let mut future = std::pin::pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
        std::thread::yield_now();
    }
}

/// Advance the mock platform's monotonic clock.
///
/// `MockMac::delay_micros` is the mock's clock source, so this is the same
/// time base [`ApsLayer::age_ack_table`] reads — the test never pokes a
/// private counter.
#[cfg(feature = "router")]
fn advance_aps_clock(aps: &mut ApsLayer<MockMac>, micros: u32) {
    use zigbee_mac::PlatformServices;
    block_on(aps.nwk_mut().mac_mut().delay_micros(micros));
}

fn aps_node(device_type: DeviceType, address: ShortAddress) -> ApsLayer<MockMac> {
    let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), device_type);
    nwk.set_joined(true);
    {
        let nib = nwk.nib_mut();
        nib.pan_id = TEST_PAN;
        nib.network_address = address;
        nib.parent_address = ShortAddress::COORDINATOR;
        nib.ieee_address = LOCAL_IEEE;
        nib.security_enabled = true;
        nib.active_key_seq_number = 0;
        nib.outgoing_frame_counter_limit = 0x1000;
    }
    nwk.security_mut().set_network_key(TEST_NETWORK_KEY, 0);
    #[allow(unused_mut)]
    let mut aps = ApsLayer::new(nwk);
    // With `global-aps-counter` APS security needs the coordinator's
    // durable reservation; tests stand in for it.
    #[cfg(feature = "global-aps-counter")]
    assert!(aps.security_mut().set_global_outgoing_counter(0, 0x1000));
    aps
}

#[cfg(feature = "router")]
fn unsecured_command_frame(command: &[u8], aps_counter: u8) -> heapless::Vec<u8, 128> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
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
        aps_counter,
        extended_header: None,
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    frame[header_len..header_len + command.len()].copy_from_slice(command);
    heapless::Vec::from_slice(&frame[..header_len + command.len()]).unwrap()
}

#[cfg(feature = "router")]
fn secured_command_ack_frame(
    key: &crate::security::AesKey,
    source: &IeeeAddress,
    aps_counter: u8,
    frame_counter: u32,
) -> heapless::Vec<u8, 128> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Ack as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: true,
            security: true,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: None,
        group_address: None,
        cluster_id: None,
        profile_id: None,
        src_endpoint: None,
        aps_counter,
        extended_header: None,
    };
    let security_header = crate::security::ApsSecurityHeader {
        security_control: (crate::security::KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter,
        source_address: Some(*source),
        key_seq_number: None,
    };

    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security_header_len = security_header.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_header_len;
    let mut authenticated_header = [0u8; 32];
    authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
    authenticated_header[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
    let mic = crate::security::ApsSecurity::new()
        .encrypt(&authenticated_header[..aad_len], &[], key, &security_header)
        .expect("peer authenticates the APS ACK");
    frame[aad_len..aad_len + mic.len()].copy_from_slice(&mic);
    heapless::Vec::from_slice(&frame[..aad_len + mic.len()]).unwrap()
}

#[cfg(feature = "router")]
fn network_key_command(key: [u8; 16], sequence: u8, destination: IeeeAddress) -> [u8; 35] {
    network_key_command_from(key, sequence, destination, TC_IEEE)
}

fn network_key_command_from(
    key: [u8; 16],
    sequence: u8,
    destination: IeeeAddress,
    source: IeeeAddress,
) -> [u8; 35] {
    let mut command = [0u8; 35];
    command[0] = crate::frames::ApsCommandId::TransportKey as u8;
    command[1] = 0x01;
    command[2..18].copy_from_slice(&key);
    command[18] = sequence;
    command[19..27].copy_from_slice(&destination);
    command[27..35].copy_from_slice(&source);
    command
}

#[cfg(feature = "router")]
fn nwk_payload(record: &TxRecord) -> heapless::Vec<u8, 128> {
    let bytes = record.payload.as_slice();
    let (header, header_len) =
        zigbee_nwk::frames::NwkHeader::parse(bytes).expect("NWK frame parses");
    if !header.frame_control.security {
        return heapless::Vec::from_slice(&bytes[header_len..]).unwrap();
    }
    let (security_header, security_header_len) =
        zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[header_len..])
            .expect("NWK security header parses");
    let aad_len = header_len + security_header_len;
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[header_len] = (aad[header_len] & !0x07) | 0x05;
    zigbee_nwk::security::NwkSecurity::new()
        .decrypt(
            &aad[..aad_len],
            &bytes[aad_len..],
            &TEST_NETWORK_KEY,
            &security_header,
        )
        .expect("NWK payload decrypts")
}

#[cfg(feature = "router")]
fn aps_command(frame: &[u8], key: &crate::security::AesKey) -> heapless::Vec<u8, 128> {
    let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
    assert_eq!(
        ApsFrameType::from_u8(header.frame_control.frame_type),
        Some(ApsFrameType::Command)
    );
    if !header.frame_control.security {
        return heapless::Vec::from_slice(&frame[header_len..]).unwrap();
    }
    let (security_header, security_header_len) =
        crate::security::ApsSecurityHeader::parse(&frame[header_len..])
            .expect("APS security header parses");
    let aad_len = header_len + security_header_len;
    let mut aad = [0u8; 32];
    aad[..aad_len].copy_from_slice(&frame[..aad_len]);
    aad[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
    crate::security::ApsSecurity::new()
        .decrypt(&aad[..aad_len], &frame[aad_len..], key, &security_header)
        .expect("APS command decrypts")
}

fn assert_secured_command_round_trip(
    security: &crate::security::ApsSecurity,
    key: &crate::security::AesKey,
    expected_key_identifier: u8,
    frame: &[u8],
    command: &[u8],
) {
    let (_, header_len) = ApsHeader::parse(frame).unwrap();
    let (security_header, security_header_len) =
        crate::security::ApsSecurityHeader::parse(&frame[header_len..]).unwrap();
    assert_eq!(
        crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
        expected_key_identifier
    );
    assert!(security_header.source_address.is_some());

    let aad_len = header_len + security_header_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
    authenticated_header[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
    let plaintext = security
        .decrypt(
            &authenticated_header[..aad_len],
            &frame[aad_len..],
            key,
            &security_header,
        )
        .unwrap();
    assert_eq!(plaintext.as_slice(), command);
}

#[cfg(feature = "global-aps-counter")]
fn global_test_entry(partner: [u8; 8], key: [u8; 16]) -> crate::security::ApsLinkKeyEntry {
    crate::security::ApsLinkKeyEntry {
        partner_address: partner,
        key,
        key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
        outgoing_frame_counter: 0x100,
        outgoing_frame_counter_limit: 0x500,
        incoming_frame_counter: 0,
        incoming_frame_counter_valid: false,
    }
}

#[cfg(feature = "router")]
const UPDATE_ORIGINATOR: IeeeAddress = [0x44; 8];
#[cfg(feature = "router")]
const UPDATE_RELAY: IeeeAddress = [0x55; 8];

// ── APS replay scoping and secured-retry re-encryption ─────────

/// Build an APS-secured *data* frame as a peer would send it, with an
/// extended nonce carrying `src_ieee` (R22 §4.5.1) so the receiver can
/// resolve the key-pair entry without a neighbour lookup.
#[cfg(feature = "router")]
fn secured_data_frame(
    key: &crate::security::AesKey,
    src_ieee: &IeeeAddress,
    aps_counter: u8,
    frame_counter: u32,
    payload: &[u8],
) -> heapless::Vec<u8, 128> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: true,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: Some(0x01),
        group_address: None,
        cluster_id: Some(0x0402),
        profile_id: Some(0x0104),
        src_endpoint: Some(0x01),
        aps_counter,
        extended_header: None,
    };
    let security_header = crate::security::ApsSecurityHeader {
        security_control: crate::security::ApsSecurityHeader::APS_DEFAULT_EXT_NONCE,
        frame_counter,
        source_address: Some(*src_ieee),
        key_seq_number: None,
    };

    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security_header_len = security_header.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_header_len;
    let encrypted = crate::security::ApsSecurity::new()
        .encrypt(&frame[..aad_len], payload, key, &security_header)
        .expect("peer encrypts the frame");
    frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    heapless::Vec::from_slice(&frame[..aad_len + encrypted.len()]).unwrap()
}

#[cfg(feature = "router")]
fn deliver_secured_data(aps: &mut ApsLayer<MockMac>, frame: &[u8]) -> bool {
    let mut buf = ApsFrameBuffer::new();
    aps.process_incoming_aps_frame(
        frame,
        CHILD_SHORT,
        LOCAL_SHORT,
        180,
        IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
        &mut buf,
    )
    .is_some()
}

#[cfg(feature = "router")]
fn incoming_counter(aps: &ApsLayer<MockMac>, key_type: crate::security::ApsKeyType) -> (u32, bool) {
    let entry = aps
        .security()
        .find_key(&CHILD_IEEE, key_type)
        .expect("the key-pair entry is installed");
    (
        entry.incoming_frame_counter,
        entry.incoming_frame_counter_valid,
    )
}

/// Send one APS-secured, acknowledged unicast and return the layer plus
/// the plaintext payload used.
#[cfg(feature = "router")]
fn secured_unicast_node(limit: u32) -> (ApsLayer<MockMac>, crate::security::AesKey) {
    let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
    let link_key = [0xC3; 16];
    aps.nwk_mut()
        .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
    aps.security_mut()
        .add_key(crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key: link_key,
            key_type: crate::security::ApsKeyType::ApplicationLinkKey,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: limit,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        })
        .unwrap();
    (aps, link_key)
}

#[cfg(feature = "router")]
const SECURED_PAYLOAD: [u8; 5] = [0x01, 0x02, 0x03, 0x04, 0x05];

#[cfg(feature = "router")]
fn send_secured_unicast(aps: &mut ApsLayer<MockMac>) -> u8 {
    let request = ApsdeDataRequest {
        dst_addr_mode: ApsAddressMode::Short,
        dst_address: ApsAddress::Short(CHILD_SHORT),
        dst_endpoint: 0x01,
        profile_id: 0x0104,
        cluster_id: 0x0006,
        src_endpoint: 0x01,
        payload: &SECURED_PAYLOAD,
        tx_options: ApsTxOptions {
            security_enabled: true,
            use_nwk_key: true,
            ack_request: true,
            fragmentation_permitted: false,
            include_extended_nonce: true,
        },
        radius: 0,
        alias_src_addr: None,
        alias_seq: None,
    };
    block_on(aps.apsde_data_request(&request))
        .expect("the secured unicast is sent")
        .aps_counter
}

#[cfg(feature = "router")]
fn secured_request<'a>(
    mode: ApsAddressMode,
    address: ApsAddress,
    payload: &'a [u8],
) -> ApsdeDataRequest<'a> {
    ApsdeDataRequest {
        dst_addr_mode: mode,
        dst_address: address,
        dst_endpoint: 0x01,
        profile_id: 0x0104,
        cluster_id: 0x0006,
        src_endpoint: 0x01,
        payload,
        tx_options: ApsTxOptions {
            security_enabled: true,
            use_nwk_key: true,
            ack_request: true,
            fragmentation_permitted: false,
            include_extended_nonce: true,
        },
        radius: 0,
        alias_src_addr: None,
        alias_seq: None,
    }
}

#[cfg(feature = "green-power")]
fn gp_alias_request(
    mode: ApsAddressMode,
    address: ApsAddress,
    tx_options: ApsTxOptions,
) -> ApsdeDataRequest<'static> {
    ApsdeDataRequest {
        dst_addr_mode: mode,
        dst_address: address,
        dst_endpoint: 242,
        profile_id: 0xA1E0,
        cluster_id: 0x0021,
        src_endpoint: 242,
        payload: &[0x19, 0x01, 0x00, 0x08, 0x00],
        tx_options,
        radius: 0,
        alias_src_addr: Some(ShortAddress(0x5AA5)),
        alias_seq: Some(0x37),
    }
}

/// Split a secured APS frame into (header bytes, security header,
/// decrypted payload), verifying the MIC with `key`.
#[cfg(feature = "router")]
fn secured_data_parts(
    frame: &[u8],
    key: &crate::security::AesKey,
) -> (
    heapless::Vec<u8, 32>,
    crate::security::ApsSecurityHeader,
    heapless::Vec<u8, 128>,
) {
    let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
    assert!(header.frame_control.security, "the frame is APS-secured");
    let (security_header, security_header_len) =
        crate::security::ApsSecurityHeader::parse(&frame[header_len..])
            .expect("APS auxiliary header parses");
    let aad_len = header_len + security_header_len;
    let payload = crate::security::ApsSecurity::new()
        .decrypt(&frame[..aad_len], &frame[aad_len..], key, &security_header)
        .expect("the MIC verifies and the payload decrypts");
    (
        heapless::Vec::from_slice(&frame[..header_len]).unwrap(),
        security_header,
        payload,
    )
}

#[cfg(feature = "router")]
fn secured_command_parts(
    frame: &[u8],
    key: &crate::security::AesKey,
) -> (
    heapless::Vec<u8, 32>,
    crate::security::ApsSecurityHeader,
    heapless::Vec<u8, 128>,
) {
    let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
    assert_eq!(header.frame_control.frame_type, ApsFrameType::Command as u8);
    let (security_header, security_header_len) =
        crate::security::ApsSecurityHeader::parse(&frame[header_len..])
            .expect("APS auxiliary header parses");
    let aad_len = header_len + security_header_len;
    let mut aad = [0u8; 32];
    aad[..aad_len].copy_from_slice(&frame[..aad_len]);
    aad[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
    let payload = crate::security::ApsSecurity::new()
        .decrypt(&aad[..aad_len], &frame[aad_len..], key, &security_header)
        .expect("the command MIC verifies and its payload decrypts");
    (
        heapless::Vec::from_slice(&frame[..header_len]).unwrap(),
        security_header,
        payload,
    )
}

// ── Fragmentation, duplicate rejection and group filtering ──────────

#[cfg(feature = "router")]
const PEER_SHORT: ShortAddress = ShortAddress(0x3333);

/// Unsecured unicast data frame, optionally a fragment.
#[cfg(feature = "router")]
fn data_frame(
    aps_counter: u8,
    fragment: Option<(u8, u8)>,
    ack_request: bool,
    payload: &[u8],
) -> heapless::Vec<u8, 128> {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request,
            extended_header: fragment.is_some(),
        },
        dst_endpoint: Some(0x01),
        group_address: None,
        cluster_id: Some(0x0006),
        profile_id: Some(0x0104),
        src_endpoint: Some(0x02),
        aps_counter,
        extended_header: fragment.map(|(fragmentation, block_number)| ApsExtendedHeader {
            fragmentation,
            block_number,
            ack_bitfield: None,
        }),
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    frame[header_len..header_len + payload.len()].copy_from_slice(payload);
    heapless::Vec::from_slice(&frame[..header_len + payload.len()]).unwrap()
}

/// Feed a frame and return the delivered payload, if any.
#[cfg(feature = "router")]
fn deliver(aps: &mut ApsLayer<MockMac>, frame: &[u8]) -> Option<heapless::Vec<u8, 256>> {
    let mut buf = ApsFrameBuffer::new();
    aps.process_incoming_aps_frame(
        frame,
        PEER_SHORT,
        LOCAL_SHORT,
        200,
        IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
        &mut buf,
    )
    .map(|indication| heapless::Vec::from_slice(indication.payload).unwrap())
}

#[cfg(feature = "router")]
mod acknowledgements;
mod key_transport;
mod outgoing_security;
mod receive;
#[cfg(feature = "router")]
mod trust_center_commands;

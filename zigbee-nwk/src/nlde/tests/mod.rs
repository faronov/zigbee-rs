//! NLDE tests on the mock MAC. Shared fixtures and frame builders live here;
//! the tests are grouped by topic in the submodules.

use super::*;
use crate::frames::{
    ED_TIMEOUT_ENUM_DEFAULT, ED_TIMEOUT_ENUM_REQUESTED, NwkFrameControl, NwkFrameType, NwkHeader,
};
#[cfg(feature = "router")]
use crate::frames::{PanIdConflictReport, PanIdUpdate};
use crate::{DeviceType, NwkLayer};
use core::future::Future;
use core::task::{Context, Poll, Waker};
use std::sync::Arc;
use std::task::Wake;
#[cfg(feature = "router")]
use zigbee_mac::CapabilityInfo;
#[cfg(feature = "router")]
use zigbee_mac::PlatformServices;
use zigbee_mac::mock::MockMac;
#[cfg(feature = "router")]
use zigbee_types::IeeeAddress;
use zigbee_types::{MacAddress, PanId, ShortAddress};

const OUR_ADDR: ShortAddress = ShortAddress(0x1111);
const PEER: ShortAddress = ShortAddress(0x3333);
const FAR: ShortAddress = ShortAddress(0x2222);
const NEXT_HOP: ShortAddress = ShortAddress(0x4444);
const PAN: PanId = PanId(0x1234);
#[cfg(feature = "router")]
const EPID: IeeeAddress = [0xE0; 8];

struct NoopWake;

impl Wake for NoopWake {
    fn wake(self: Arc<Self>) {}
}

/// Minimal executor: every MockMac primitive completes without yielding.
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

/// Let every scheduled broadcast that is still waiting out its jitter go
/// on air — and nothing else: retransmissions that fall due later stay
/// pending.
#[cfg(feature = "router")]
fn send_scheduled_relays(nwk: &mut NwkLayer<MockMac>) {
    let now = nwk.mac.monotonic_micros();
    let latest = nwk
        .broadcast_tx
        .entries
        .iter()
        .filter(|e| !e.sent)
        .map(|e| e.deadline_us.wrapping_sub(now))
        .filter(|remaining| (*remaining as i32) >= 0)
        .max();
    if let Some(remaining) = latest {
        block_on(nwk.mac.delay_micros(remaining));
    }
    block_on(nwk.service_broadcast_tx());
}

/// Run the broadcast schedule to completion: every jittered relay, every
/// Route Request retry and every passive-acknowledgement retransmission.
#[cfg(feature = "router")]
fn drain_scheduled_broadcasts(nwk: &mut NwkLayer<MockMac>) {
    for _ in 0..64 {
        let now = nwk.mac.monotonic_micros();
        let Some(next) = nwk
            .broadcast_tx
            .entries
            .iter()
            .map(|e| e.deadline_us.wrapping_sub(now))
            .map(|remaining| if (remaining as i32) < 0 { 0 } else { remaining })
            .min()
        else {
            return;
        };
        block_on(nwk.mac.delay_micros(next));
        block_on(nwk.service_broadcast_tx());
    }
    panic!("broadcast schedule never drained");
}

fn node(device_type: DeviceType, addr: ShortAddress) -> NwkLayer<MockMac> {
    let mut nwk = NwkLayer::new(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]), device_type);
    nwk.joined = true;
    nwk.nib.network_address = addr;
    nwk.nib.pan_id = PAN;
    nwk.nib.parent_address = ShortAddress(0x0000);
    nwk.nib.security_enabled = false;
    nwk
}

fn frame(frame_type: NwkFrameType, src: ShortAddress, dst: ShortAddress) -> NwkHeader {
    NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: frame_type as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: false,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: false,
            end_device_initiator: false,
        },
        dst_addr: dst,
        src_addr: src,
        radius: 5,
        seq_number: 7,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    }
}

fn encode(header: &NwkHeader, payload: &[u8], buf: &mut [u8; 128]) -> usize {
    let hdr_len = header.serialize(buf);
    buf[hdr_len..hdr_len + payload.len()].copy_from_slice(payload);
    hdr_len + payload.len()
}

fn command_payload(id: NwkCommandId, body: &[u8], out: &mut [u8; 32]) -> usize {
    out[0] = id as u8;
    out[1..1 + body.len()].copy_from_slice(body);
    1 + body.len()
}

fn tx_short_dst(record: &zigbee_mac::mock::TxRecord) -> Option<ShortAddress> {
    match record.dst {
        MacAddress::Short(_, addr) => Some(addr),
        _ => None,
    }
}

/// Returns `(nwk_header, first payload byte)` of a recorded transmission.
#[cfg(feature = "router")]
fn tx_frame(record: &zigbee_mac::mock::TxRecord) -> (NwkHeader, u8) {
    let bytes = record.payload.as_slice();
    let (header, consumed) = NwkHeader::parse(bytes).expect("recorded frame parses");
    (header, bytes[consumed])
}

// ── Secured multi-hop helpers ────────────────────────────

const NETWORK_KEY: crate::security::AesKey = [0x21; 16];
const KEY_SEQ: u8 = 3;
const ORIGIN: ShortAddress = ShortAddress(0x7777);
const ORIGIN_IEEE: IeeeAddress = [0xA0; 8];
const RELAY_IEEE: IeeeAddress = [0xB0; 8];
#[cfg(feature = "router")]
const DEST_IEEE: IeeeAddress = [0xC0; 8];
/// Floor of the relaying device's durable outgoing-counter reservation.
const RESERVED_FLOOR: u32 = 0x0100;

/// A joined device on a NWK-secured network holding the shared key.
fn secured_node(
    device_type: DeviceType,
    addr: ShortAddress,
    ieee: IeeeAddress,
) -> NwkLayer<MockMac> {
    let mut nwk = node(device_type, addr);
    nwk.nib.ieee_address = ieee;
    nwk.nib.security_enabled = true;
    nwk.nib.active_key_seq_number = KEY_SEQ;
    nwk.security.set_network_key(NETWORK_KEY, KEY_SEQ);
    assert!(nwk.nib.set_frame_counter_reservation(0, RESERVED_FLOOR));
    nwk
}

/// Re-secure a plaintext on-air frame as `transmitter` would send it:
/// NWK security is hop by hop, so the auxiliary header names the
/// transmitter, not the NWK source.
#[cfg(feature = "router")]
fn secure_as(transmitter: &mut NwkLayer<MockMac>, plain: &[u8]) -> heapless::Vec<u8, 128> {
    let (mut header, consumed) = NwkHeader::parse(plain).expect("plain frame parses");
    header.frame_control.security = true;
    let mut bytes = [0; 128];
    let len = transmitter
        .build_nwk_frame(&header, &plain[consumed..], &mut bytes)
        .expect("the transmitter secures the frame");
    heapless::Vec::from_slice(&bytes[..len]).unwrap()
}

fn frame_with_network_key(
    header: &NwkHeader,
    payload: &[u8],
    key: crate::security::AesKey,
    sequence: u8,
    counter: u32,
) -> heapless::Vec<u8, 128> {
    let mut sender = secured_node(DeviceType::EndDevice, header.src_addr, ORIGIN_IEEE);
    sender.security.set_network_key(key, sequence);
    sender.nib.active_key_seq_number = sequence;
    assert!(
        sender
            .nib
            .set_frame_counter_reservation(counter, counter + 1)
    );
    let mut header = header.clone();
    header.frame_control.security = true;
    let mut bytes = [0; 128];
    let len = sender
        .build_nwk_frame(&header, payload, &mut bytes)
        .unwrap();
    heapless::Vec::from_slice(&bytes[..len]).unwrap()
}

/// Copy a recorded transmission out of the mock MAC history.
fn recorded_frame(nwk: &NwkLayer<MockMac>, index: usize) -> heapless::Vec<u8, 128> {
    heapless::Vec::from_slice(nwk.mac.tx_history()[index].payload.as_slice())
        .expect("recorded frame fits")
}

/// The exact bytes an originator puts on air for `dst`, produced by the
/// real transmit path rather than by a hand-rolled test encoder.
#[cfg(feature = "router")]
fn secured_frame_on_air(dst: ShortAddress, payload: &[u8]) -> heapless::Vec<u8, 128> {
    let mut origin = secured_node(DeviceType::Router, ORIGIN, ORIGIN_IEEE);
    if dst.0 < 0xFFF8 {
        // Reach the destination through the device under test.
        origin.routing.update_route(dst, OUR_ADDR, 1).unwrap();
    }
    block_on(origin.nlde_data_request(dst, 5, payload, true, false))
        .expect("the originator secures and sends the frame");
    recorded_frame(&origin, 0)
}

// ── Route Request propagation helpers ────────────────────

/// The concentrator that originates many-to-one Route Requests.
#[cfg(feature = "router")]
const CONCENTRATOR: ShortAddress = ShortAddress(0x0000);

#[cfg(feature = "router")]
fn standard_rreq(id: u8, dst: ShortAddress, path_cost: u8) -> crate::frames::RouteRequest {
    crate::frames::RouteRequest {
        command_options: 0x00,
        route_request_id: id,
        dst_addr: dst,
        path_cost,
        dst_ieee: None,
    }
}

/// A many-to-one Route Request from a low-RAM concentrator (bit 3 set).
#[cfg(feature = "router")]
fn many_to_one_rreq(id: u8, path_cost: u8) -> crate::frames::RouteRequest {
    crate::frames::RouteRequest {
        command_options: crate::routing::ConcentratorType::LowRam.rreq_options(),
        route_request_id: id,
        dst_addr: ShortAddress(0xFFFC),
        path_cost,
        dst_ieee: None,
    }
}

/// The bytes a Route Request travels in: an unsecured NWK command
/// broadcast whose header names the *originator*, not the transmitter.
#[cfg(feature = "router")]
fn rreq_on_air(
    originator: ShortAddress,
    seq: u8,
    radius: u8,
    rreq: &crate::frames::RouteRequest,
) -> heapless::Vec<u8, 128> {
    let destination = if ((rreq.command_options >> 3) & 0x03) != 0 {
        ShortAddress(0xFFFC)
    } else {
        ShortAddress::BROADCAST
    };
    let mut header = frame(NwkFrameType::Command, originator, destination);
    header.seq_number = seq;
    header.radius = radius;
    let mut body = [0u8; 16];
    let body_len = rreq.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteRequest, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(&header, &payload[..payload_len], &mut buf);
    heapless::Vec::from_slice(&buf[..len]).expect("the frame fits")
}

/// Header and Route Request carried by an unsecured recorded transmission.
#[cfg(feature = "router")]
fn parse_rreq(bytes: &[u8]) -> (NwkHeader, crate::frames::RouteRequest) {
    let (header, consumed) = NwkHeader::parse(bytes).expect("the forwarded frame parses");
    assert_eq!(
        bytes[consumed],
        NwkCommandId::RouteRequest as u8,
        "the forwarded frame is a Route Request"
    );
    let rreq = crate::frames::RouteRequest::parse(&bytes[consumed + 1..]).expect("the RREQ parses");
    (header, rreq)
}

/// Decrypt a recorded secured NWK frame with the shared network key.
///
/// Returns `(header, auxiliary header, plaintext NWK payload)`.
#[cfg(feature = "router")]
fn decrypt_recorded(
    bytes: &[u8],
) -> (
    NwkHeader,
    crate::security::NwkSecurityHeader,
    heapless::Vec<u8, MAX_NWK_FRAME>,
) {
    decrypt_recorded_with_key(bytes, &NETWORK_KEY)
}

#[cfg(feature = "router")]
fn decrypt_recorded_with_key(
    bytes: &[u8],
    key: &crate::security::AesKey,
) -> (
    NwkHeader,
    crate::security::NwkSecurityHeader,
    heapless::Vec<u8, MAX_NWK_FRAME>,
) {
    let (header, consumed) = NwkHeader::parse(bytes).expect("the frame parses");
    let (aux, aux_len) = crate::security::NwkSecurityHeader::parse(&bytes[consumed..])
        .expect("the frame carries an auxiliary header");
    let aad_len = consumed + aux_len;
    let mut aad = [0u8; MAX_NWK_AAD];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[consumed] = (aad[consumed] & !0x07) | 0x05;
    let plaintext = crate::security::NwkSecurity::new()
        .decrypt(&aad[..aad_len], &bytes[aad_len..], key, &aux)
        .expect("the recorded frame decrypts under the shared network key");
    (header, aux, plaintext)
}

/// Relay list carried by a Route Record command payload.
#[cfg(feature = "router")]
fn route_record_relays(payload: &[u8]) -> heapless::Vec<ShortAddress, 8> {
    assert_eq!(payload[0], NwkCommandId::RouteRecord as u8);
    let count = payload[1] as usize;
    assert_eq!(payload.len(), 2 + count * 2);
    let mut relays = heapless::Vec::new();
    for i in 0..count {
        let offset = 2 + i * 2;
        relays
            .push(ShortAddress(u16::from_le_bytes([
                payload[offset],
                payload[offset + 1],
            ])))
            .expect("the recorded path fits");
    }
    relays
}

/// Copy the next unread transmission out of a router's MAC history.
#[cfg(feature = "router")]
fn next_transmission(nwk: &NwkLayer<MockMac>, seen: &mut usize) -> Option<heapless::Vec<u8, 128>> {
    let history = nwk.mac.tx_history();
    if history.len() <= *seen {
        return None;
    }
    let bytes =
        heapless::Vec::from_slice(history[*seen].payload.as_slice()).expect("the frame fits");
    *seen += 1;
    Some(bytes)
}

/// Register a neighbour with an explicit link cost.
///
/// The IEEE address is the one that device actually uses in these tests, so
/// a frame from it is consistent with the neighbour table and does not look
/// like an R22 §3.6.1.9.2 address conflict.
#[cfg(feature = "router")]
fn neighbour_with_cost(nwk: &mut NwkLayer<MockMac>, addr: ShortAddress, cost: u8) {
    let ieee = match addr {
        ORIGIN => ORIGIN_IEEE,
        OUR_ADDR => RELAY_IEEE,
        other => [other.0 as u8; 8],
    };
    nwk.update_neighbor_address(addr, ieee);
    let neighbor = nwk
        .neighbors
        .find_by_short_mut(addr)
        .expect("the neighbour was just added");
    neighbor.device_type = crate::neighbor::NeighborDeviceType::Router;
    neighbor.outgoing_cost = cost;
    neighbor.lqi = match cost {
        1 => 220,
        2 => 180,
        3 => 125,
        5 => 75,
        _ => 25,
    };
    neighbor.update_incoming_cost_from_lqi();
}

/// The 2-bit frame type field has one value with no meaning in this
/// stack (0b10). It parses like any other header, so it has to be
/// refused explicitly.
#[cfg(feature = "router")]
const RESERVED_FRAME_TYPE: u8 = 0b10;

// ── NWK multicast (R22 §3.6.6) ───────────────────────────

fn multicast_to(group: ShortAddress) -> heapless::Vec<u8, 128> {
    let mut header = frame(NwkFrameType::Data, PEER, group);
    header.frame_control.multicast = true;
    header.multicast_control = Some(0x09); // non-member mode, radius 1
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0x6D], &mut buf);
    heapless::Vec::from_slice(&buf[..len]).expect("the frame fits")
}

// ── Broadcast delivery (R22 §3.6.5) ──────────────────────

#[cfg(feature = "router")]
fn broadcast_from(src: ShortAddress, seq: u8, radius: u8) -> heapless::Vec<u8, 128> {
    let mut header = frame(NwkFrameType::Data, src, ShortAddress::BROADCAST);
    header.seq_number = seq;
    header.radius = radius;
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0xB0], &mut buf);
    heapless::Vec::from_slice(&buf[..len]).expect("the frame fits")
}

#[cfg(feature = "router")]
fn pass_time(nwk: &mut NwkLayer<MockMac>, micros: u32) {
    block_on(nwk.mac.delay_micros(micros));
}

/// A unicast Data frame addressed to this router.
#[cfg(feature = "router")]
fn data_for_us(seq: u8) -> heapless::Vec<u8, 128> {
    let mut header = frame(NwkFrameType::Data, PEER, OUR_ADDR);
    header.seq_number = seq;
    let mut buf = [0u8; 128];
    let len = encode(&header, &[0xD0, seq], &mut buf);
    heapless::Vec::from_slice(&buf[..len]).expect("the frame fits")
}

/// Scheduled Route Request forwards, sent or not.
#[cfg(feature = "router")]
fn scheduled_route_requests(nwk: &NwkLayer<MockMac>) -> usize {
    nwk.broadcast_tx.entries.iter().filter(|e| e.rreq).count()
}

/// Route Requests the device put on air, with their path costs.
#[cfg(feature = "router")]
fn forwarded_rreq_costs(nwk: &NwkLayer<MockMac>) -> heapless::Vec<u8, 16> {
    let mut costs = heapless::Vec::new();
    for record in nwk.mac.tx_history() {
        let bytes = record.payload.as_slice();
        let (_, consumed) = NwkHeader::parse(bytes).expect("recorded frame parses");
        if bytes[consumed] == NwkCommandId::RouteRequest as u8 {
            let (_, rreq) = parse_rreq(bytes);
            let _ = costs.push(rreq.path_cost);
        }
    }
    costs
}

// ── Route Reply correlation (R22 §3.6.3.5) ───────────────

/// The bytes of a Route Reply unicast from `transmitter` to `receiver`.
#[cfg(feature = "router")]
fn rrep_on_air(
    transmitter: ShortAddress,
    receiver: ShortAddress,
    rrep: &crate::frames::RouteReply,
) -> heapless::Vec<u8, 128> {
    let mut body = [0u8; 32];
    let body_len = rrep.serialize(&mut body);
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::RouteReply, &body[..body_len], &mut payload);
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, transmitter, receiver),
        &payload[..payload_len],
        &mut buf,
    );
    heapless::Vec::from_slice(&buf[..len]).expect("the frame fits")
}

#[cfg(feature = "router")]
fn reply(
    id: u8,
    originator: ShortAddress,
    responder: ShortAddress,
    cost: u8,
) -> crate::frames::RouteReply {
    crate::frames::RouteReply {
        command_options: 0,
        route_request_id: id,
        originator,
        responder,
        path_cost: cost,
        originator_ieee: None,
        responder_ieee: None,
    }
}

/// Every Route Reply a node transmitted: `(MAC destination, NWK header,
/// reply)`.
#[cfg(feature = "router")]
fn sent_route_replies(
    nwk: &NwkLayer<MockMac>,
) -> heapless::Vec<(ShortAddress, NwkHeader, crate::frames::RouteReply), 8> {
    let mut out = heapless::Vec::new();
    for record in nwk.mac.tx_history() {
        let bytes = record.payload.as_slice();
        let (header, consumed) = NwkHeader::parse(bytes).expect("recorded frame parses");
        if header.frame_control.frame_type != NwkFrameType::Command as u8
            || bytes[consumed] != NwkCommandId::RouteReply as u8
        {
            continue;
        }
        let rrep = crate::frames::RouteReply::parse(&bytes[consumed + 1..])
            .expect("the recorded RREP parses");
        let _ = out.push((tx_short_dst(record).expect("short MAC dst"), header, rrep));
    }
    out
}

#[cfg(feature = "router")]
fn sent_route_requests(nwk: &NwkLayer<MockMac>) -> usize {
    nwk.mac
        .tx_history()
        .iter()
        .filter(|record| {
            let bytes = record.payload.as_slice();
            let (header, consumed) = NwkHeader::parse(bytes).expect("recorded frame parses");
            header.frame_control.frame_type == NwkFrameType::Command as u8
                && bytes[consumed] == NwkCommandId::RouteRequest as u8
        })
        .count()
}

/// Deliver a NWK End Device Timeout Response (0x0C) from `src` to `dst`.
fn deliver_ed_timeout_response(
    nwk: &mut NwkLayer<MockMac>,
    src: ShortAddress,
    dst: ShortAddress,
    body: &[u8],
) {
    deliver_ed_timeout_response_with_seq(nwk, src, dst, body, 7);
}

fn deliver_ed_timeout_response_with_seq(
    nwk: &mut NwkLayer<MockMac>,
    src: ShortAddress,
    dst: ShortAddress,
    body: &[u8],
    sequence: u8,
) {
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::EdTimeoutResponse, body, &mut payload);
    let mut buf = [0u8; 128];
    let mut header = frame(NwkFrameType::Command, src, dst);
    header.seq_number = sequence;
    let len = encode(&header, &payload[..payload_len], &mut buf);
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    assert_eq!(
        nwk.take_command_outcome(),
        None,
        "the timeout negotiation is NIB state, not a lifecycle outcome"
    );
}

fn negotiating_end_device() -> NwkLayer<MockMac> {
    let mut nwk = node(DeviceType::EndDevice, OUR_ADDR);
    nwk.nib.reset_end_device_timeout_negotiation();
    block_on(nwk.send_ed_timeout_request()).unwrap();
    nwk
}

/// Deliver one unsecured NWK Leave command and return the lifecycle
/// persistence it was classified for and the outcome it produced.
fn deliver_leave(
    nwk: &mut NwkLayer<MockMac>,
    src: ShortAddress,
    dst: ShortAddress,
    leave: crate::frames::LeaveCommand,
) -> (Option<NwkLifecyclePersistence>, Option<NwkCommandOutcome>) {
    deliver_leave_with(nwk, &frame(NwkFrameType::Command, src, dst), leave)
}

fn deliver_leave_with(
    nwk: &mut NwkLayer<MockMac>,
    header: &NwkHeader,
    leave: crate::frames::LeaveCommand,
) -> (Option<NwkLifecyclePersistence>, Option<NwkCommandOutcome>) {
    let mut payload = [0u8; 32];
    let payload_len = command_payload(NwkCommandId::Leave, &[leave.serialize()], &mut payload);
    let persistence = nwk.classify_lifecycle_command(header, &payload[..payload_len]);
    let mut buf = [0u8; 128];
    let len = encode(header, &payload[..payload_len], &mut buf);
    assert!(block_on(nwk.process_incoming_nwk_frame(&buf[..len], 42)).is_none());
    (persistence, nwk.take_command_outcome())
}

const LEAVE_INDICATION: crate::frames::LeaveCommand = crate::frames::LeaveCommand {
    remove_children: false,
    request: false,
    rejoin: false,
};

const fn leave_request(rejoin: bool) -> crate::frames::LeaveCommand {
    crate::frames::LeaveCommand {
        remove_children: false,
        request: true,
        rejoin,
    }
}

/// Fill `nwk`'s RAM replay table with floors for sources `[1; 8]` ..
/// `[MAX; 8]` under the shared key.
fn fill_replay_table(nwk: &mut NwkLayer<MockMac>) {
    for i in 0..crate::security::MAX_FRAME_COUNTER_ENTRIES {
        assert!(
            nwk.security
                .commit_frame_counter_for_key(&[i as u8 + 1; 8], KEY_SEQ, 100)
        );
    }
}

/// An end device at 0x6666 whose parent is `parent_ieee`, plus a frame
/// secured by `ORIGIN_IEEE` for it.
#[cfg(not(feature = "router"))]
fn end_device_with_parent(parent_ieee: IeeeAddress) -> (NwkLayer<MockMac>, std::vec::Vec<u8>) {
    const DEVICE: ShortAddress = ShortAddress(0x6666);
    let mut origin = secured_node(DeviceType::EndDevice, ORIGIN, ORIGIN_IEEE);
    block_on(origin.nlde_data_request(DEVICE, 5, &[0x5A, 0xA5], true, false))
        .expect("the originator secures and sends the frame");
    let on_air = recorded_frame(&origin, 0);
    let mut device = secured_node(DeviceType::EndDevice, DEVICE, [0xC0; 8]);
    let mut parent = crate::neighbor::NeighborEntry::new_from_annce(ORIGIN, parent_ieee);
    parent.relationship = crate::neighbor::Relationship::Parent;
    parent.active = true;
    device.neighbors.add_or_update(parent).unwrap();
    (device, on_air.to_vec())
}

// ── Direct next hop only over a usable link (R22 §3.6.3.3/§3.6.3.4) ──

/// The RREQs a device put on air.
#[cfg(feature = "router")]
fn route_request_count(nwk: &NwkLayer<MockMac>) -> usize {
    nwk.mac
        .tx_history()
        .iter()
        .filter(|record| {
            let (header, cmd) = tx_frame(record);
            header.frame_control.frame_type == NwkFrameType::Command as u8
                && cmd == NwkCommandId::RouteRequest as u8
        })
        .count()
}

/// A router that has just joined through `PARENT`: the parent is its only
/// neighbour and has sent no Link Status yet (outgoing cost unknown).
#[cfg(feature = "router")]
fn freshly_joined_router() -> NwkLayer<MockMac> {
    let mut nwk = node(DeviceType::Router, OUR_ADDR);
    nwk.nib.parent_address = PARENT;
    neighbour_with_cost(&mut nwk, PARENT, 0);
    let parent = nwk.neighbors.find_by_short_mut(PARENT).unwrap();
    parent.relationship = crate::neighbor::Relationship::Parent;
    parent.lqi = 180;
    parent.update_incoming_cost_from_lqi();
    nwk
}

#[cfg(feature = "router")]
const PARENT: ShortAddress = ShortAddress(0x1C2D);

/// A router child at `addr` that has been silent long enough to be
/// stale is not distinguishable from a live one here; the relationship
/// is what matters.
#[cfg(feature = "router")]
fn router_child(nwk: &mut NwkLayer<MockMac>, addr: ShortAddress, ieee: IeeeAddress) {
    nwk.update_neighbor_address(addr, ieee);
    let child = nwk.neighbors.find_by_short_mut(addr).unwrap();
    child.relationship = crate::neighbor::Relationship::Child;
    child.device_type = crate::neighbor::NeighborDeviceType::Router;
    child.rx_on_when_idle = true;
    child.lqi = 159;
    child.update_incoming_cost_from_lqi();
}

// ── Route aging, router-child staleness, Leave purge, stochastic
//    addresses and broadcast-transaction admission ─────────────

#[cfg(feature = "router")]
const STALE_CHILD: ShortAddress = ShortAddress(0x5A5A);
#[cfg(feature = "router")]
const STALE_CHILD_IEEE: IeeeAddress = [0x5A; 8];

/// A router child installed the way a reboot restores it.
#[cfg(feature = "router")]
fn restored_router_child(nwk: &mut NwkLayer<MockMac>) {
    assert!(nwk.restore_child(
        STALE_CHILD_IEEE,
        STALE_CHILD,
        true,
        true,
        true,
        crate::frames::ED_TIMEOUT_ENUM_DEFAULT,
    ));
}

/// Run the parent maintenance pass the runtime runs, one second at a time.
#[cfg(feature = "router")]
fn maintain(nwk: &mut NwkLayer<MockMac>, secs: u16) -> heapless::Vec<ShortAddress, 32> {
    let mut evicted = heapless::Vec::new();
    for _ in 0..secs {
        nwk.tick_router_maintenance(1);
        for child in nwk.age_end_device_children(1) {
            let _ = evicted.push(child);
        }
    }
    evicted
}

/// Secured Link Status frames from `count` distinct router neighbours,
/// each heard directly from its originator.
#[cfg(feature = "router")]
fn link_status_burst(router: &mut NwkLayer<MockMac>, count: u16) {
    for index in 0..count {
        let address = ShortAddress(0x3000 + index);
        let mut neighbour = secured_node(
            DeviceType::Router,
            address,
            [0x30, index as u8, 0, 0, 0, 0, 0, 2],
        );
        neighbour_with_cost(&mut neighbour, OUR_ADDR, 1);
        block_on(neighbour.send_link_status()).expect("the neighbour sends link status");
        let on_air = recorded_frame(&neighbour, 0);
        let _ = block_on(router.process_incoming_nwk_frame_from(&on_air, 220, Some(address)));
        assert!(router.neighbors.find_by_short(address).is_some());
    }
}

#[cfg(feature = "router")]
const MOVED_OLD: ShortAddress = ShortAddress(0x2E4D);
#[cfg(feature = "router")]
const MOVED_NEW: ShortAddress = ShortAddress(0xD724);
#[cfg(feature = "router")]
const MOVED_IEEE: IeeeAddress = [0x05, 0x04, 0x03, 0x02, 0x01, 0x38, 0xC1, 0xA4];
#[cfg(feature = "router")]
const BEYOND: ShortAddress = ShortAddress(0x6F5A);

/// Relays a data frame of `child` to the concentrator and returns how
/// many of the frames the parent sent were Route Records.
#[cfg(feature = "router")]
fn relay_child_frame(parent: &mut NwkLayer<MockMac>, child: ShortAddress, seq: u8) -> usize {
    parent.mac.clear_tx_history();
    let mut header = frame(NwkFrameType::Data, child, CONCENTRATOR);
    header.seq_number = seq;
    let mut bytes = [0u8; 128];
    let len = encode(&header, &[seq], &mut bytes);
    assert!(
        block_on(parent.process_incoming_nwk_frame_from(&bytes[..len], 255, Some(child))).is_none()
    );
    let sent = parent.mac.tx_history();
    let data = sent.last().unwrap().payload.as_slice();
    let (last, consumed) = NwkHeader::parse(data).expect("the relayed data parses");
    assert_eq!(last.src_addr, child);
    assert_eq!(&data[consumed..], &[seq]);
    sent.len() - 1
}

/// A parent and its end-device child behind a many-to-one route of
/// `kind`, the concentrator's neighbour as next hop.
#[cfg(feature = "router")]
fn parent_with_end_device_child(
    kind: crate::routing::ConcentratorType,
) -> (NwkLayer<MockMac>, ShortAddress) {
    let mut parent = node(DeviceType::Router, OUR_ADDR);
    parent.nib.permit_joining = true;
    let child = parent
        .handle_child_association([0xA5; 8], 0x80)
        .expect("the child associates");
    let entry = parent
        .neighbors
        .find_by_short_mut(child)
        .expect("the child is present");
    entry.relationship = crate::neighbor::Relationship::Child;
    entry.device_type = crate::neighbor::NeighborDeviceType::EndDevice;
    neighbour_with_cost(&mut parent, NEXT_HOP, 1);
    parent
        .routing
        .update_route_many_to_one(CONCENTRATOR, NEXT_HOP, 2, kind)
        .unwrap();
    (parent, child)
}

#[cfg(feature = "router")]
fn rejoin_request_on_air(
    dst: ShortAddress,
    radius: u8,
    secured: bool,
    header_ieee: IeeeAddress,
    security_ieee: IeeeAddress,
    capability_info: u8,
) -> heapless::Vec<u8, 128> {
    let mut sender = secured_node(DeviceType::EndDevice, ORIGIN, security_ieee);
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: secured,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: true,
            end_device_initiator: true,
        },
        dst_addr: dst,
        src_addr: ORIGIN,
        radius,
        seq_number: 0x5A,
        dst_ieee: None,
        src_ieee: Some(header_ieee),
        multicast_control: None,
        source_route: None,
    };
    let mut frame = [0u8; 128];
    let len = sender
        .build_nwk_frame(
            &header,
            &[NwkCommandId::RejoinRequest as u8, capability_info],
            &mut frame,
        )
        .expect("the request frame builds");
    heapless::Vec::from_slice(&frame[..len]).unwrap()
}

// ── R22 End Device Timeout Request server ────────────────

/// The exact bytes a child puts on air for an End Device Timeout Request
/// (0x0B), produced by the real transmit path of a secured node standing
/// in for the child rather than a hand-rolled encoder.
#[cfg(feature = "router")]
fn ed_timeout_request_on_air(
    dst: ShortAddress,
    secured: bool,
    header_ieee: IeeeAddress,
    security_ieee: IeeeAddress,
    requested_timeout: u8,
    ed_config: u8,
) -> heapless::Vec<u8, 128> {
    let mut child = secured_node(DeviceType::EndDevice, ORIGIN, security_ieee);
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: secured,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: true,
            end_device_initiator: false,
        },
        dst_addr: dst,
        src_addr: ORIGIN,
        radius: 1,
        seq_number: 0x33,
        dst_ieee: None,
        src_ieee: Some(header_ieee),
        multicast_control: None,
        source_route: None,
    };
    let mut frame = [0u8; 128];
    let len = child
        .build_nwk_frame(
            &header,
            &[
                NwkCommandId::EdTimeoutRequest as u8,
                requested_timeout,
                ed_config,
            ],
            &mut frame,
        )
        .expect("the request frame builds");
    heapless::Vec::from_slice(&frame[..len]).unwrap()
}

#[cfg(feature = "router")]
fn sleepy_end_device_capability() -> CapabilityInfo {
    CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    }
}

/// A router parent that already holds `ORIGIN_IEEE` at `ORIGIN` as a
/// secured, authenticated sleepy end-device child.
#[cfg(feature = "router")]
fn parent_with_sleepy_child() -> NwkLayer<MockMac> {
    let mut parent = secured_node(DeviceType::Router, OUR_ADDR, RELAY_IEEE);
    parent.nib.permit_joining = true;
    let assigned = parent
        .handle_child_rejoin(
            ORIGIN,
            ORIGIN_IEEE,
            sleepy_end_device_capability().to_byte(),
            true,
        )
        .expect("the child is admitted");
    assert_eq!(assigned, ORIGIN, "the requested address is free");
    parent
}

/// Decrypt a recorded secured NWK command back to its plaintext body.
#[cfg(feature = "router")]
fn decrypted_command_body(frame: &[u8]) -> heapless::Vec<u8, MAX_NWK_FRAME> {
    decrypt_recorded(frame).2
}

#[cfg(feature = "router")]
fn assert_ed_request_refused(parent: &mut NwkLayer<MockMac>, frame: &[u8]) {
    assert!(block_on(parent.process_incoming_nwk_frame_from(frame, 42, Some(ORIGIN))).is_none());
    assert_eq!(parent.take_command_outcome(), None);
    assert!(
        parent.mac.tx_history().is_empty(),
        "a refused request must never draw a response"
    );
}

#[cfg(feature = "router")]
fn live_children(parent: &NwkLayer<MockMac>) -> heapless::Vec<ShortAddress, 4> {
    parent
        .live_children()
        .map(|entry| entry.network_address)
        .collect()
}

// ── R22 child restore + Parent Announce ──────────────────

#[cfg(feature = "router")]
const RESTORED_CHILD: ShortAddress = FAR;
#[cfg(feature = "router")]
const RESTORED_CHILD_IEEE: IeeeAddress = [0xC7; 8];

// ── Route discovery toward devices behind another parent ──

/// A SONOFF SNZB-01 (the field device) behind the router `PEER`.
#[cfg(feature = "router")]
const BEHIND_PEER: ShortAddress = ShortAddress(0x23D9);
#[cfg(feature = "router")]
const BEHIND_PEER_IEEE: IeeeAddress = [0x5D, 0x5C, 0x5B, 0x5A, 0x00, 0x4B, 0x12, 0x00];

// ── Concentrator operation (R22 §3.6.3.5.1, §3.6.3.5.4, §3.6.3.3.1) ──

#[cfg(feature = "concentrator")]
const CONCENTRATOR_IEEE: IeeeAddress = [0xC0; 8];

/// A coordinator running as a high-RAM concentrator with the default
/// (EmberZNet-equivalent) schedule, its startup MTORR already sent.
#[cfg(feature = "concentrator")]
fn running_concentrator() -> NwkLayer<MockMac> {
    let mut concentrator = node(DeviceType::Coordinator, CONCENTRATOR);
    concentrator.nib.ieee_address = CONCENTRATOR_IEEE;
    concentrator.nib.parent_address = ShortAddress::BROADCAST;
    concentrator
        .configure_concentrator(Some(crate::routing::ConcentratorConfig::new(
            crate::routing::ConcentratorType::HighRam,
        )))
        .unwrap();
    block_on(concentrator.process_pending_routing());
    assert_eq!(mtorrs(&concentrator), 1, "the startup MTORR");
    concentrator.mac.clear_tx_history();
    concentrator
}

/// Many-to-one Route Requests in a device's transmit history.
#[cfg(feature = "concentrator")]
fn mtorrs(nwk: &NwkLayer<MockMac>) -> usize {
    nwk.mac
        .tx_history()
        .iter()
        .filter(|record| {
            let bytes = record.payload.as_slice();
            let (_, consumed) = NwkHeader::parse(bytes).expect("recorded frame parses");
            bytes[consumed] == NwkCommandId::RouteRequest as u8
                && crate::frames::RouteRequest::parse(&bytes[consumed + 1..])
                    .is_some_and(|rreq| (rreq.command_options >> 3) & 0x03 != 0)
        })
        .count()
}

/// The request IDs of the MTORRs in a device's transmit history (Link
/// Status frames go out in between).
#[cfg(feature = "concentrator")]
fn mtorr_frames(nwk: &NwkLayer<MockMac>) -> std::vec::Vec<heapless::Vec<u8, 128>> {
    nwk.mac
        .tx_history()
        .iter()
        .filter_map(|record| {
            let bytes = record.payload.as_slice();
            let (_, consumed) = NwkHeader::parse(bytes)?;
            (bytes[consumed] == NwkCommandId::RouteRequest as u8
                && crate::frames::RouteRequest::parse(&bytes[consumed + 1..])
                    .is_some_and(|rreq| (rreq.command_options >> 3) & 0x03 != 0))
            .then(|| heapless::Vec::from_slice(bytes).unwrap())
        })
        .collect()
}

/// One routing pass `secs` seconds later.
#[cfg(feature = "concentrator")]
fn concentrator_pass(nwk: &mut NwkLayer<MockMac>, secs: u16) {
    nwk.tick_router_maintenance(secs);
    block_on(nwk.process_pending_routing());
}

#[cfg(feature = "concentrator")]
fn network_status_body(status_code: u8, destination: ShortAddress) -> heapless::Vec<u8, 4> {
    let status = crate::frames::NetworkStatusCommand {
        status_code,
        destination,
    };
    let mut body = [0u8; 4];
    let len = status.serialize(&mut body);
    heapless::Vec::from_slice(&body[..len]).unwrap()
}

/// An unsecured Route Record from `source` whose `relays` were appended
/// on the way, as the last relay hands it to the concentrator.
#[cfg(feature = "concentrator")]
fn route_record_on_air(source: ShortAddress, relays: &[ShortAddress]) -> heapless::Vec<u8, 128> {
    let mut body = [0u8; 17];
    body[0] = relays.len() as u8;
    for (index, relay) in relays.iter().enumerate() {
        body[1 + 2 * index..3 + 2 * index].copy_from_slice(&relay.0.to_le_bytes());
    }
    let mut payload = [0u8; 32];
    let payload_len = command_payload(
        NwkCommandId::RouteRecord,
        &body[..1 + 2 * relays.len()],
        &mut payload,
    );
    let mut buf = [0u8; 128];
    let len = encode(
        &frame(NwkFrameType::Command, source, CONCENTRATOR),
        &payload[..payload_len],
        &mut buf,
    );
    heapless::Vec::from_slice(&buf[..len]).unwrap()
}

/// Feed a Route Record from `source` with `relays` (Route Record order)
/// to `concentrator`, from its neighbour `last_hop`.
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn accept_route_record(
    concentrator: &mut NwkLayer<MockMac>,
    source: ShortAddress,
    relays: &[ShortAddress],
    last_hop: ShortAddress,
) {
    let record = route_record_on_air(source, relays);
    assert!(
        block_on(concentrator.process_incoming_nwk_frame_from(&record, 200, Some(last_hop)))
            .is_none()
    );
}

/// `(source, relays)` of the host Route Records queued so far.
#[cfg(all(feature = "concentrator", feature = "host-passthrough"))]
fn host_route_records(
    concentrator: &mut NwkLayer<MockMac>,
) -> std::vec::Vec<(ShortAddress, std::vec::Vec<ShortAddress>)> {
    core::iter::from_fn(|| concentrator.take_host_route_record())
        .map(|record| (record.source, record.relays.to_vec()))
        .collect()
}

/// Send one unicast that misses (no source route, no route) to
/// `destination`, then run a one-second routing pass. Returns whether an
/// MTORR went out in that pass.
#[cfg(feature = "concentrator")]
fn miss_then_pass(concentrator: &mut NwkLayer<MockMac>, destination: ShortAddress) -> bool {
    let before = concentrator.concentrator_stats().mtorr_sent;
    assert_eq!(
        block_on(concentrator.nlde_data_request(destination, 30, &[1], false, false)).err(),
        Some(NwkStatus::RouteError)
    );
    concentrator_pass(concentrator, 1);
    // The mock MAC keeps 16 frames; only the counters matter here.
    concentrator.mac.clear_tx_history();
    concentrator.concentrator_stats().mtorr_sent != before
}

#[cfg(feature = "router")]
mod children;
mod commands;
#[cfg(feature = "router")]
mod concentrator;
mod delivery_relay;
mod key_activation;
mod next_hop;
mod relay_security;
mod route_discovery;

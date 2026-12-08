//! End-to-end runtime tests on the mock MAC: formation, resume, rejoin,
//! leave, security persistence, ZCL delivery and the End Device Timeout
//! client. Shared fixtures and frame builders live here.

use core::future::Future;
use core::task::{Context, Poll, Waker};

use super::ZigbeeDevice;
use crate::child_store::ChildTableStore;
use crate::role::Router;
use crate::security_store::{
    PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore,
    ReplayCounterTombstone, SecurityStateStore, SecurityStoreError,
};
use zigbee_mac::mock::MockMac;
use zigbee_mac::{EdValue, MacDriver, PibAttribute, PibValue};
use zigbee_nwk::DeviceType;
#[cfg(any(not(feature = "end-device"), feature = "router"))]
use zigbee_types::ChannelMask;
use zigbee_types::ShortAddress;

fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = std::pin::pin!(future);

    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
        std::thread::yield_now();
    }
}

fn coordinator_mac(ieee_address: [u8; 8]) -> MockMac {
    let mut mac = MockMac::new(ieee_address);
    mac.add_energy(EdValue {
        channel: 11,
        energy: 90,
    });
    mac.add_energy(EdValue {
        channel: 15,
        energy: 20,
    });
    mac
}

struct FailingReplayStore {
    inner: RamSecurityStateStore,
    fail_replay: bool,
    fail_tombstone: bool,
    fail_network_key: Option<[u8; 16]>,
    fail_staged_network_key: Option<[u8; 16]>,
    persist_then_fail_network_key: Option<[u8; 16]>,
    fail_pending_pan_id: Option<u16>,
    persist_then_fail_pending_pan_id: Option<u16>,
    fail_factory_new: bool,
    store_calls: usize,
    replay_calls: usize,
}

impl FailingReplayStore {
    const fn new() -> Self {
        Self {
            inner: RamSecurityStateStore::new(),
            fail_replay: false,
            fail_tombstone: false,
            fail_network_key: None,
            fail_staged_network_key: None,
            persist_then_fail_network_key: None,
            fail_pending_pan_id: None,
            persist_then_fail_pending_pan_id: None,
            fail_factory_new: false,
            store_calls: 0,
            replay_calls: 0,
        }
    }
}

impl SecurityStateStore for FailingReplayStore {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        self.inner.load()
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.store_calls = self.store_calls.saturating_add(1);
        if self
            .fail_network_key
            .is_some_and(|network_key| state.network_key == network_key)
            || self.fail_staged_network_key.is_some_and(|network_key| {
                state.staged_network_key_present && state.staged_network_key == network_key
            })
            || self
                .fail_pending_pan_id
                .is_some_and(|pan_id| state.pending_pan_id == Some(pan_id))
            || (self.fail_factory_new && !state.commissioned)
        {
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.store(state)?;
        if self.persist_then_fail_network_key == Some(state.network_key) {
            self.persist_then_fail_network_key = None;
            return Err(SecurityStoreError::Hardware);
        }
        if self
            .persist_then_fail_pending_pan_id
            .is_some_and(|pan_id| state.pending_pan_id == Some(pan_id))
        {
            self.persist_then_fail_pending_pan_id = None;
            return Err(SecurityStoreError::Hardware);
        }
        Ok(())
    }

    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.inner.visit_replay_counters(visitor)
    }

    fn commit_replay_counter(
        &mut self,
        replay: PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        self.replay_calls = self.replay_calls.saturating_add(1);
        if self.fail_replay {
            Err(SecurityStoreError::Hardware)
        } else {
            self.inner.commit_replay_counter(replay)
        }
    }

    fn tombstone_replay_counters(
        &mut self,
        tombstone: ReplayCounterTombstone,
    ) -> Result<(), SecurityStoreError> {
        if self.fail_tombstone {
            self.fail_tombstone = false;
            Err(SecurityStoreError::Hardware)
        } else {
            self.inner.tombstone_replay_counters(tombstone)
        }
    }
}

// ── Shared NWK receive path ──────────────────────────────

const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
const COORDINATOR_IEEE: [u8; 8] = [0x11; 8];
const NETWORK_KEY: [u8; 16] = [2; 16];
const KEY_SEQUENCE: u8 = 0;
const OUR_SHORT: u16 = 0x5678;
const COORDINATOR: ShortAddress = ShortAddress(0x0000);
// Only the router relay tests, which need `zigbee-nwk/router`, name a
// neighbour that is neither us nor our parent.
#[cfg(feature = "router")]
const NEIGHBOUR: ShortAddress = ShortAddress(0x2222);
#[cfg(feature = "router")]
const NEIGHBOUR_IEEE: [u8; 8] = [0x22; 8];

fn commissioned_state() -> PersistentSecurityState {
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = [1; 8];
    state.pan_id = 0x1234;
    state.short_address = OUR_SHORT;
    state.ieee_address = IEEE_ADDRESS;
    state.channel = 15;
    state.depth = 1;
    state.parent_address = COORDINATOR.0;
    state.network_key = NETWORK_KEY;
    state.key_sequence = KEY_SEQUENCE;
    state.global_counter_limit = 0x400;
    state.tclk_present = true;
    state.trust_center_address = COORDINATOR_IEEE;
    state.trust_center_link_key = [4; 16];
    state.tclk_counter_limit = 0x400;
    state
}

fn resumed_device(device_type: DeviceType) -> ZigbeeDevice<MockMac> {
    assert_eq!(device_type, DeviceType::EndDevice);
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
    device
}

fn resumed_router() -> ZigbeeDevice<MockMac, Router> {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    device.mac_mut().clear_tx_history();
    device
}

/// A secured ZDP Bind_req binding cluster 0x0006 on endpoint 1 to the
/// coordinator's endpoint 1.
fn bind_req_aps_payload() -> ([u8; 48], usize) {
    let header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: Some(0),
        group_address: None,
        cluster_id: Some(0x0021),
        profile_id: Some(zigbee_zdo::ZDP_PROFILE_ID),
        src_endpoint: Some(0),
        aps_counter: 2,
        extended_header: None,
    };
    let mut payload = [0u8; 48];
    let mut len = header.serialize(&mut payload);
    payload[len] = 0x21; // TSN
    len += 1;
    payload[len..len + 8].copy_from_slice(&IEEE_ADDRESS);
    len += 8;
    payload[len] = 1; // source endpoint
    payload[len + 1..len + 3].copy_from_slice(&0x0006u16.to_le_bytes());
    payload[len + 3] = 0x03; // 64-bit destination + endpoint
    len += 4;
    payload[len..len + 8].copy_from_slice(&COORDINATOR_IEEE);
    len += 8;
    payload[len] = 1; // destination endpoint
    (payload, len + 1)
}

/// A device holding a prepared (not yet committed) Bind response.
fn device_with_pending_binding_response(
    store: &mut RamSecurityStateStore,
) -> ZigbeeDevice<MockMac> {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(store)).unwrap();
    device.set_binding_persistence_enabled(true);
    let (aps_payload, aps_len) = bind_req_aps_payload();
    let frame = nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps_payload[..aps_len],
        1,
        true,
    );
    block_on(device.process_incoming_with_security_store(&indication(frame), &mut [], store))
        .unwrap();
    assert!(device.binding_persistence_pending());
    device
}

fn distributed_rejoin_state() -> PersistentSecurityState {
    let mut state = commissioned_state();
    state.rejoin_pending = true;
    state.node_join_link_key_type =
        zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
    state.tclk_present = false;
    state.trust_center_address = [0xFF; 8];
    state.trust_center_link_key = [0; 16];
    state.tclk_counter_limit = 0;
    state
}

// ── NWK security is mandatory once a network key is active ───────
//
// A joined and authenticated device on a network with a non-zero
// nwkSecurityLevel discards every NWK data frame whose security
// sub-field is clear. APS security does not substitute for it.

fn persisted_replay_count(store: &mut RamSecurityStateStore) -> usize {
    let mut count = 0;
    store
        .visit_replay_counters(&mut |_| count += 1)
        .expect("RAM store visits");
    count
}

/// Build the NWK frame a coordinator would put on air, secured with the
/// restored network key exactly like `nlde_data_request` does.
fn nwk_frame(
    frame_type: zigbee_nwk::frames::NwkFrameType,
    dst: ShortAddress,
    payload: &[u8],
    frame_counter: u32,
    secured: bool,
) -> zigbee_mac::MacFrame {
    nwk_frame_from(
        frame_type,
        COORDINATOR,
        COORDINATOR_IEEE,
        dst,
        payload,
        frame_counter,
        secured,
    )
}

/// Build an authenticated NWK data frame whose destination identity
/// conflicts with this device's short address.
fn local_address_conflict_frame(frame_counter: u32) -> zigbee_mac::MacFrame {
    use zigbee_nwk::frames::{NwkFrameControl, NwkHeader};
    use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: zigbee_nwk::frames::NwkFrameType::Data as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: true,
            source_route: false,
            dst_ieee_present: true,
            src_ieee_present: false,
            end_device_initiator: false,
        },
        dst_addr: ShortAddress(OUR_SHORT),
        src_addr: COORDINATOR,
        radius: 1,
        seq_number: frame_counter as u8,
        dst_ieee: Some([0xA5; 8]),
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let security = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: COORDINATOR_IEEE,
        key_seq_number: KEY_SEQUENCE,
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security_len = security.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_len;
    let ciphertext = NwkSecurity::new()
        .encrypt(&frame[..aad_len], &[0xA5], &NETWORK_KEY, &security)
        .expect("test frame encrypts");
    frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
    frame[header_len] &= !0x07;
    zigbee_mac::MacFrame::from_slice(&frame[..aad_len + ciphertext.len()]).expect("test frame fits")
}

/// The same frame, originated by an explicit device rather than by the
/// coordinator — a Link Status, say, which describes its sender's own
/// links and can only come from a neighbour.
#[allow(clippy::too_many_arguments)]
fn nwk_frame_from(
    frame_type: zigbee_nwk::frames::NwkFrameType,
    src: ShortAddress,
    src_ieee: [u8; 8],
    dst: ShortAddress,
    payload: &[u8],
    frame_counter: u32,
    secured: bool,
) -> zigbee_mac::MacFrame {
    use zigbee_nwk::frames::{NwkFrameControl, NwkHeader};
    use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: frame_type as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: secured,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: false,
            end_device_initiator: false,
        },
        dst_addr: dst,
        src_addr: src,
        radius: 5,
        seq_number: frame_counter as u8,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };

    let mut buf = [0u8; 128];
    let hdr_len = header.serialize(&mut buf);
    let total = if secured {
        let sec_hdr = NwkSecurityHeader {
            security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter,
            source_address: src_ieee,
            key_seq_number: KEY_SEQUENCE,
        };
        let sec_len = sec_hdr.serialize(&mut buf[hdr_len..]);
        let aad_len = hdr_len + sec_len;
        let ciphertext = NwkSecurity::new()
            .encrypt(&buf[..aad_len], payload, &NETWORK_KEY, &sec_hdr)
            .expect("test frame encrypts");
        buf[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        // Zigbee transmits zero in the OTA security-level bits.
        buf[hdr_len] &= !0x07;
        aad_len + ciphertext.len()
    } else {
        buf[hdr_len..hdr_len + payload.len()].copy_from_slice(payload);
        hdr_len + payload.len()
    };

    zigbee_mac::MacFrame::from_slice(&buf[..total]).expect("frame fits")
}

fn network_update_command(new_pan_id: u16, update_id: u8) -> [u8; 13] {
    use zigbee_nwk::frames::{NwkCommandId, PanIdUpdate};

    let mut payload = [0u8; 13];
    payload[0] = NwkCommandId::NetworkUpdate as u8;
    PanIdUpdate {
        epid: [1; 8],
        update_id,
        new_pan_id: zigbee_types::PanId(new_pan_id),
    }
    .serialize(&mut payload[1..])
    .expect("PAN identifier update fits");
    payload
}

fn secured_rejoin_response(
    frame_counter: u32,
    new_address: ShortAddress,
    status: u8,
) -> zigbee_mac::MacFrame {
    use zigbee_nwk::frames::{NwkFrameControl, NwkFrameType, NwkHeader};
    use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 2,
            discover_route: 0,
            multicast: false,
            security: true,
            source_route: false,
            dst_ieee_present: true,
            src_ieee_present: true,
            end_device_initiator: false,
        },
        dst_addr: ShortAddress(OUR_SHORT),
        src_addr: COORDINATOR,
        radius: 1,
        seq_number: frame_counter as u8,
        dst_ieee: Some(IEEE_ADDRESS),
        src_ieee: Some(COORDINATOR_IEEE),
        multicast_control: None,
        source_route: None,
    };
    let security = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: COORDINATOR_IEEE,
        key_seq_number: KEY_SEQUENCE,
    };
    let plaintext = [
        zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
        new_address.0 as u8,
        (new_address.0 >> 8) as u8,
        status,
    ];
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security_len = security.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_len;
    let ciphertext = NwkSecurity::new()
        .encrypt(&frame[..aad_len], &plaintext, &NETWORK_KEY, &security)
        .unwrap();
    frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
    frame[header_len] &= !0x07;
    zigbee_mac::MacFrame::from_slice(&frame[..aad_len + ciphertext.len()]).unwrap()
}

fn unsecured_rejoin_response(
    current_address: ShortAddress,
    new_address: ShortAddress,
) -> zigbee_mac::MacFrame {
    use zigbee_nwk::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 2,
            discover_route: 0,
            multicast: false,
            security: false,
            source_route: false,
            dst_ieee_present: true,
            src_ieee_present: true,
            end_device_initiator: false,
        },
        dst_addr: current_address,
        src_addr: COORDINATOR,
        radius: 1,
        seq_number: 0x43,
        dst_ieee: Some(IEEE_ADDRESS),
        src_ieee: Some(COORDINATOR_IEEE),
        multicast_control: None,
        source_route: None,
    };
    let payload = [
        NwkCommandId::RejoinResponse as u8,
        new_address.0 as u8,
        (new_address.0 >> 8) as u8,
        0,
    ];
    let mut frame = [0u8; 64];
    let header_len = header.serialize(&mut frame);
    frame[header_len..header_len + payload.len()].copy_from_slice(&payload);
    zigbee_mac::MacFrame::from_slice(&frame[..header_len + payload.len()]).unwrap()
}

fn trust_center_rejoin_transport_key(
    destination: ShortAddress,
    network_key: [u8; 16],
    key_sequence: u8,
) -> zigbee_mac::MacFrame {
    trust_center_rejoin_transport_key_with_link_key(destination, network_key, key_sequence, [4; 16])
}

/// An APS Transport-Key carrying a standard network key, secured with
/// the key-transport key derived from `link_key`.
fn network_transport_key_aps_payload(
    network_key: [u8; 16],
    key_sequence: u8,
    link_key: [u8; 16],
    frame_counter: u32,
) -> ([u8; 96], usize) {
    network_transport_key_aps_payload_from(
        network_key,
        key_sequence,
        link_key,
        frame_counter,
        COORDINATOR_IEEE,
    )
}

/// [`network_transport_key_aps_payload`] from the Trust Center
/// `tc_ieee` (descriptor source and APS auxiliary-header source).
fn network_transport_key_aps_payload_from(
    network_key: [u8; 16],
    key_sequence: u8,
    link_key: [u8; 16],
    frame_counter: u32,
    tc_ieee: [u8; 8],
) -> ([u8; 96], usize) {
    use zigbee_aps::frames::{
        ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
    };
    use zigbee_aps::security::{
        ApsSecurity, ApsSecurityHeader, KEY_ID_KEY_TRANSPORT, SEC_LEVEL_ENC_MIC_32,
        derive_key_transport_key,
    };

    let mut command = [0u8; 35];
    command[0] = ApsCommandId::TransportKey as u8;
    command[1] = 0x01;
    command[2..18].copy_from_slice(&network_key);
    command[18] = key_sequence;
    command[19..27].copy_from_slice(&IEEE_ADDRESS);
    command[27..35].copy_from_slice(&tc_ieee);

    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ..Default::default()
        },
        aps_counter: 0x31,
        ..Default::default()
    };
    let aps_security = ApsSecurityHeader {
        security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
        frame_counter,
        source_address: Some(tc_ieee),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let aps_header_len = aps_header.serialize(&mut aps);
    let aps_security_len = aps_security.serialize(&mut aps[aps_header_len..]);
    let aps_aad_len = aps_header_len + aps_security_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aps_aad_len].copy_from_slice(&aps[..aps_aad_len]);
    authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(
            &authenticated_header[..aps_aad_len],
            &command,
            &derive_key_transport_key(&link_key),
            &aps_security,
        )
        .unwrap();
    aps[aps_aad_len..aps_aad_len + encrypted.len()].copy_from_slice(&encrypted);
    (aps, aps_aad_len + encrypted.len())
}

fn trust_center_rejoin_transport_key_with_link_key(
    destination: ShortAddress,
    network_key: [u8; 16],
    key_sequence: u8,
    link_key: [u8; 16],
) -> zigbee_mac::MacFrame {
    use zigbee_nwk::frames::{NwkFrameControl, NwkFrameType, NwkHeader};

    let (aps, aps_len) = network_transport_key_aps_payload(network_key, key_sequence, link_key, 7);

    let nwk_header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 2,
            security: false,
            ..Default::default()
        },
        dst_addr: destination,
        src_addr: COORDINATOR,
        radius: 5,
        seq_number: 0x32,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut frame = [0u8; 128];
    let nwk_header_len = nwk_header.serialize(&mut frame);
    frame[nwk_header_len..nwk_header_len + aps_len].copy_from_slice(&aps[..aps_len]);
    zigbee_mac::MacFrame::from_slice(&frame[..nwk_header_len + aps_len]).unwrap()
}

fn rejoin_beacon() -> zigbee_mac::primitives::PanDescriptor {
    zigbee_mac::primitives::PanDescriptor {
        channel: 15,
        coord_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), COORDINATOR),
        superframe_spec: zigbee_mac::primitives::SuperframeSpec {
            beacon_order: 15,
            superframe_order: 15,
            final_cap_slot: 15,
            battery_life_ext: false,
            pan_coordinator: true,
            association_permit: false,
        },
        lqi: 250,
        security_use: false,
        zigbee_beacon: zigbee_mac::primitives::ZigbeeBeaconPayload {
            protocol_id: 0,
            stack_profile: 2,
            protocol_version: 2,
            router_capacity: true,
            device_depth: 0,
            end_device_capacity: true,
            extended_pan_id: [1; 8],
            tx_offset: [0xFF; 3],
            update_id: 0,
        },
    }
}

fn rejoin_indication(
    payload: zigbee_mac::MacFrame,
    destination: ShortAddress,
) -> zigbee_mac::McpsDataIndication {
    zigbee_mac::McpsDataIndication {
        src_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), COORDINATOR),
        dst_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), destination),
        lqi: 250,
        payload,
        security_use: true,
    }
}

fn indication(payload: zigbee_mac::MacFrame) -> zigbee_mac::McpsDataIndication {
    zigbee_mac::McpsDataIndication {
        src_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), COORDINATOR),
        dst_address: zigbee_types::MacAddress::Short(
            zigbee_types::PanId(0x1234),
            ShortAddress(OUR_SHORT),
        ),
        lqi: 200,
        payload,
        security_use: false,
    }
}

/// The same indication, but transmitted by `previous_hop` rather than
/// directly by the NWK source.
#[cfg(feature = "router")]
fn indication_from(
    payload: zigbee_mac::MacFrame,
    previous_hop: ShortAddress,
) -> zigbee_mac::McpsDataIndication {
    let mut indication = indication(payload);
    indication.src_address =
        zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), previous_hop);
    indication
}

fn aps_unicast_payload(
    dst_endpoint: u8,
    src_endpoint: u8,
    cluster_id: u16,
    profile_id: u16,
    aps_counter: u8,
    payload: &[u8],
) -> heapless::Vec<u8, 128> {
    let header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: true,
            extended_header: false,
        },
        dst_endpoint: Some(dst_endpoint),
        group_address: None,
        cluster_id: Some(cluster_id),
        profile_id: Some(profile_id),
        src_endpoint: Some(src_endpoint),
        aps_counter,
        extended_header: None,
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    frame[header_len..header_len + payload.len()].copy_from_slice(payload);
    heapless::Vec::from_slice(&frame[..header_len + payload.len()]).unwrap()
}

/// An APS data frame from the Trust Center secured with its link key, so
/// that accepting it requires a durable APS replay floor.
#[cfg(feature = "router")]
#[allow(clippy::too_many_arguments)]
fn tclk_secured_unicast_payload(
    dst_endpoint: u8,
    src_endpoint: u8,
    cluster_id: u16,
    profile_id: u16,
    aps_counter: u8,
    frame_counter: u32,
    payload: &[u8],
) -> heapless::Vec<u8, 128> {
    use zigbee_aps::security::{
        ApsSecurity, ApsSecurityHeader, KEY_ID_DATA_KEY, SEC_LEVEL_ENC_MIC_32,
    };

    let header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: true,
            ack_request: true,
            extended_header: false,
        },
        dst_endpoint: Some(dst_endpoint),
        group_address: None,
        cluster_id: Some(cluster_id),
        profile_id: Some(profile_id),
        src_endpoint: Some(src_endpoint),
        aps_counter,
        extended_header: None,
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security_len = security_header.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_len;
    let mut aad = [0u8; 32];
    aad[..aad_len].copy_from_slice(&frame[..aad_len]);
    aad[header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(&aad[..aad_len], payload, &[4; 16], &security_header)
        .expect("APS data encrypts");
    frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    heapless::Vec::from_slice(&frame[..aad_len + encrypted.len()]).unwrap()
}

fn decrypt_outbound_nwk_payload(frame: &zigbee_mac::MacFrame) -> heapless::Vec<u8, 128> {
    let bytes = frame.as_slice();
    let (header, header_len) =
        zigbee_nwk::frames::NwkHeader::parse(bytes).expect("outbound NWK frame parses");
    assert!(header.frame_control.security);
    let (security, security_len) =
        zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[header_len..])
            .expect("outbound NWK security header parses");
    let aad_len = header_len + security_len;
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[header_len] = (aad[header_len] & !0x07) | 0x05;
    zigbee_nwk::security::NwkSecurity::new()
        .decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &security)
        .expect("outbound NWK frame authenticates")
}

fn tc_remove_device_aps_payload(
    target: [u8; 8],
    aps_counter: u8,
    frame_counter: u32,
) -> ([u8; 64], usize) {
    use zigbee_aps::frames::{
        ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
    };
    use zigbee_aps::security::{
        ApsSecurity, ApsSecurityHeader, KEY_ID_DATA_KEY, SEC_LEVEL_ENC_MIC_32,
    };

    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: true,
            ack_request: true,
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
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut frame = [0u8; 64];
    let header_len = header.serialize(&mut frame);
    let security_len = security_header.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_len;
    let mut aad = [0u8; 16];
    aad[..aad_len].copy_from_slice(&frame[..aad_len]);
    aad[header_len] |= SEC_LEVEL_ENC_MIC_32;
    let mut command = [0u8; 9];
    command[0] = ApsCommandId::RemoveDevice as u8;
    command[1..].copy_from_slice(&target);
    let encrypted = ApsSecurity::new()
        .encrypt(&aad[..aad_len], &command, &[4; 16], &security_header)
        .expect("Remove-Device encrypts");
    frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    (frame, aad_len + encrypted.len())
}

fn leave_command(rejoin: bool) -> [u8; 2] {
    [
        zigbee_nwk::frames::NwkCommandId::Leave as u8,
        zigbee_nwk::frames::LeaveCommand {
            remove_children: false,
            request: true,
            rejoin,
        }
        .serialize(),
    ]
}

/// A parent leaving of its own accord (`request = false`), which the NWK
/// layer surfaces as [`NwkCommandOutcome::ParentLeft`] rather than a
/// requested leave.
fn parent_leave_command() -> [u8; 2] {
    [
        zigbee_nwk::frames::NwkCommandId::Leave as u8,
        zigbee_nwk::frames::LeaveCommand {
            remove_children: false,
            request: false,
            rejoin: false,
        }
        .serialize(),
    ]
}

fn mgmt_leave_aps_payload(remove_children: bool, rejoin: bool) -> ([u8; 32], usize) {
    let header = zigbee_aps::frames::ApsHeader {
        frame_control: zigbee_aps::frames::ApsFrameControl {
            frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
            delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: false,
        },
        dst_endpoint: Some(0),
        group_address: None,
        cluster_id: Some(zigbee_zdo::MGMT_LEAVE_REQ),
        profile_id: Some(zigbee_zdo::ZDP_PROFILE_ID),
        src_endpoint: Some(0),
        aps_counter: 1,
        extended_header: None,
    };
    let mut payload = [0u8; 32];
    let header_len = header.serialize(&mut payload);
    payload[header_len] = 0x42;
    payload[header_len + 9] = (u8::from(remove_children) << 6) | (u8::from(rejoin) << 7);
    (payload, header_len + 10)
}

/// Group-addressed APS data frame (`delivery mode = group`) carrying a
/// ZCL Identify command with default responses enabled.
fn group_identify_frame(group: u16, aps_counter: u8, frame_counter: u32) -> zigbee_mac::MacFrame {
    let [glo, ghi] = group.to_le_bytes();
    let payload = [
        0x0C, // APS FC: data frame, group delivery
        glo,
        ghi,
        0x03,
        0x00, // Identify cluster
        0x04,
        0x01, // HA profile
        0x01, // source endpoint
        aps_counter,
        0x01, // ZCL FC: cluster-specific, client→server, DR enabled
        0x42, // ZCL sequence
        0x00, // Identify
        0x05,
        0x00, // IdentifyTime = 5 s
    ];
    nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(0xFFFF),
        &payload,
        frame_counter,
        true,
    )
}

fn identify_time(
    device: &ZigbeeDevice<MockMac>,
    endpoint: u8,
) -> Option<zigbee_zcl::data_types::ZclValue> {
    let clusters: [crate::ClusterRef<'_>; 0] = [];
    device
        .with_cluster(endpoint, crate::ClusterId::IDENTIFY, &clusters, |cluster| {
            cluster
                .attributes()
                .get(zigbee_zcl::AttributeId(0x0000))
                .cloned()
        })
        .flatten()
}

const REPORT_TEST_CLUSTER: u16 = 0xFC10;

/// Four 30-character string attributes, each configured to report on
/// change: 34 bytes per record, so at most two fit one APS payload.
fn wide_report_store(
    device: &mut ZigbeeDevice<MockMac>,
) -> zigbee_zcl::attribute::AttributeStore<4> {
    use zigbee_zcl::attribute::{AttributeAccess, AttributeDefinition, AttributeStore};
    use zigbee_zcl::data_types::{ZclDataType, ZclValue};
    use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};

    let mut store = AttributeStore::new();
    for id in 0..4u16 {
        let mut text = heapless::Vec::new();
        for n in 0..30u8 {
            text.push(b'a' + (n + id as u8) % 26).unwrap();
        }
        store
            .register(
                AttributeDefinition {
                    id: zigbee_zcl::AttributeId(id),
                    data_type: ZclDataType::CharString,
                    access: AttributeAccess::ReadOnly,
                    name: "wide",
                },
                ZclValue::CharString(text),
            )
            .unwrap();
        device
            .reporting
            .configure_for_cluster(
                1,
                REPORT_TEST_CLUSTER,
                ReportingConfig {
                    direction: ReportDirection::Send,
                    attribute_id: zigbee_zcl::AttributeId(id),
                    data_type: ZclDataType::CharString,
                    min_interval: 0,
                    max_interval: 0,
                    reportable_change: None,
                },
            )
            .unwrap();
    }
    store
}

/// Unicast Groups-cluster command to `endpoint` (APS unicast, ZCL
/// cluster-specific client→server).
#[cfg(feature = "groups")]
fn groups_command_frame(
    endpoint: u8,
    command: u8,
    group: Option<u16>,
    aps_counter: u8,
    frame_counter: u32,
) -> zigbee_mac::MacFrame {
    let mut payload: heapless::Vec<u8, 32> = heapless::Vec::new();
    payload
        .extend_from_slice(&[
            0x00, // APS FC: data frame, unicast
            endpoint,
            0x04,
            0x00, // Groups cluster
            0x04,
            0x01, // HA profile
            0x01, // source endpoint
            aps_counter,
            0x01, // ZCL FC: cluster-specific, client→server
            aps_counter,
            command,
        ])
        .unwrap();
    if let Some(group) = group {
        payload.extend_from_slice(&group.to_le_bytes()).unwrap();
    }
    if command == zigbee_zcl::clusters::groups::CMD_ADD_GROUP.0 {
        payload.push(0x00).unwrap(); // empty group name
    }
    nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &payload,
        frame_counter,
        true,
    )
}

/// A unicast cluster-specific command to `endpoint` on `cluster`.
#[cfg(feature = "groups")]
fn cluster_command_frame(
    endpoint: u8,
    cluster: u16,
    command: u8,
    args: &[u8],
    counter: u8,
) -> zigbee_mac::MacFrame {
    cluster_command_frame_from(
        (COORDINATOR, COORDINATOR_IEEE),
        endpoint,
        cluster,
        command,
        args,
        counter,
    )
}

/// A unicast cluster-specific command from `source` (short, IEEE) to
/// `endpoint` on `cluster`.
fn cluster_command_frame_from(
    source: (ShortAddress, [u8; 8]),
    endpoint: u8,
    cluster: u16,
    command: u8,
    args: &[u8],
    counter: u8,
) -> zigbee_mac::MacFrame {
    let mut payload: heapless::Vec<u8, 32> = heapless::Vec::new();
    let [cluster_lo, cluster_hi] = cluster.to_le_bytes();
    payload
        .extend_from_slice(&[
            0x00, // APS FC: data frame, unicast
            endpoint, cluster_lo, cluster_hi, 0x04, 0x01, // HA profile
            0x01, // source endpoint
            counter, 0x01, // ZCL FC: cluster-specific, client→server
            counter, command,
        ])
        .unwrap();
    payload.extend_from_slice(args).unwrap();
    nwk_frame_from(
        zigbee_nwk::frames::NwkFrameType::Data,
        source.0,
        source.1,
        ShortAddress(OUR_SHORT),
        &payload,
        u32::from(counter),
        true,
    )
}

/// The APS header of an outbound unicast data frame.
#[cfg(feature = "router")]
fn outbound_aps_header(frame: &zigbee_mac::MacFrame) -> zigbee_aps::frames::ApsHeader {
    let aps = decrypt_outbound_nwk_payload(frame);
    zigbee_aps::frames::ApsHeader::parse(&aps)
        .expect("outbound APS frame parses")
        .0
}

/// A windowed APS acknowledgement from the coordinator (R22 §2.2.5.1.8).
#[cfg(feature = "router")]
fn fragment_ack_frame(
    aps_counter: u8,
    window_start: u8,
    bitfield: u8,
    nwk_counter: u32,
) -> zigbee_mac::MacFrame {
    use zigbee_aps::frames::{
        ApsDeliveryMode, ApsExtendedHeader, ApsFrameControl, ApsFrameType, ApsHeader,
    };
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Ack as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: false,
            ack_request: false,
            extended_header: true,
        },
        dst_endpoint: Some(1),
        group_address: None,
        cluster_id: Some(0x0000),
        profile_id: Some(0x0104),
        src_endpoint: Some(1),
        aps_counter,
        extended_header: Some(ApsExtendedHeader {
            fragmentation: zigbee_aps::frames::FRAG_FIRST,
            block_number: window_start,
            ack_bitfield: Some(bitfield),
        }),
    };
    let mut aps = [0u8; 32];
    let len = header.serialize(&mut aps);
    nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Data,
        ShortAddress(OUR_SHORT),
        &aps[..len],
        nwk_counter,
        true,
    )
}

// ── R22 End Device Timeout client lifecycle ──────────────

use zigbee_nwk::frames::{
    ED_TIMEOUT_ENUM_DEFAULT, ED_TIMEOUT_ENUM_REQUESTED, NwkCommandId, ed_timeout_enum_to_seconds,
};

/// Payloads of every End Device Timeout Request (0x0B) this device sent.
///
/// Transmissions on a commissioned network are NWK-secured, so the frame
/// is decrypted with the same network key the test installed before the
/// command body is inspected.
fn ed_timeout_requests<R: crate::role::DeviceRole>(
    device: &ZigbeeDevice<MockMac, R>,
) -> std::vec::Vec<[u8; 2]> {
    device
        .mac()
        .tx_history()
        .iter()
        .filter_map(|record| {
            let frame = record.payload.as_slice();
            let (header, header_len) = zigbee_nwk::frames::NwkHeader::parse(frame)?;
            let body = if header.frame_control.security {
                let (sec_hdr, sec_len) =
                    zigbee_nwk::security::NwkSecurityHeader::parse(&frame[header_len..])?;
                let aad_len = header_len + sec_len;
                let mut aad = [0u8; 64];
                aad[..aad_len].copy_from_slice(&frame[..aad_len]);
                // The over-the-air security level bits are zero; the AAD
                // uses the real level, exactly like the receive path.
                aad[header_len] = (aad[header_len] & !0x07) | 0x05;
                zigbee_nwk::security::NwkSecurity::new().decrypt(
                    &aad[..aad_len],
                    &frame[aad_len..],
                    &NETWORK_KEY,
                    &sec_hdr,
                )?
            } else {
                let mut plain = heapless::Vec::<u8, 128>::new();
                plain.extend_from_slice(frame.get(header_len..)?).ok()?;
                plain
            };
            if body.first().copied()? != NwkCommandId::EdTimeoutRequest as u8 {
                return None;
            }
            Some([*body.get(1)?, *body.get(2)?])
        })
        .collect()
}

/// Commissioned record whose stored negotiation matches `(info, valid)`.
fn negotiated_state(parent_information: u8, valid: bool, timeout: u8) -> PersistentSecurityState {
    let mut state = commissioned_state();
    state.parent_information = parent_information;
    state.parent_information_valid = valid;
    state.end_device_timeout = timeout;
    state
}

fn resumed_end_device(
    state: PersistentSecurityState,
) -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    (device, store)
}

/// A resumed *sleepy* end device whose automatic poll cadence is
/// `poll_interval_ms`, so `run_sleepy_poll` polls on the application (not
/// forced-keepalive) path once the interval elapses.
fn resumed_sleepy_end_device(
    state: PersistentSecurityState,
    poll_interval_ms: u32,
) -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::EndDevice)
        .power_mode(crate::power::PowerMode::Sleepy {
            poll_interval_ms,
            wake_duration_ms: 0,
        })
        .build();
    let mut store = RamSecurityStateStore::new();
    store.store(&state).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
    (device, store)
}

/// A secured NWK End Device Timeout Response from the coordinator.
fn ed_timeout_response(status: u8, parent_info: u8, counter: u32) -> zigbee_mac::MacFrame {
    nwk_frame(
        zigbee_nwk::frames::NwkFrameType::Command,
        ShortAddress(OUR_SHORT),
        &[NwkCommandId::EdTimeoutResponse as u8, status, parent_info],
        counter,
        true,
    )
}

/// Current neighbour-cache age for the entry with this IEEE address.
fn neighbour_age(device: &ZigbeeDevice<MockMac>, ieee: &[u8; 8]) -> Option<u16> {
    device
        .bdb
        .zdo()
        .nwk()
        .neighbor_table()
        .find_by_ieee(ieee)
        .map(|entry| entry.age)
}

mod end_device_timeout;
mod formation_resume;
mod leave;
mod network;
mod nwk_security;
mod persistence;
mod rejoin;
mod zcl;

//! Parent (router/coordinator) role tests on the mock MAC. Shared fixtures
//! and frame builders live here.

use super::child_store::{
    ChildStoreError, ChildTableStore, PersistentChildTable, RamChildTableStore,
};
use super::role::Router;
use super::security_store::{
    PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
};
use super::{ClusterRef, ZigbeeDevice};
use core::future::Future;
use core::task::{Context, Poll, Waker};
use zigbee_mac::frames::parse_zigbee_beacon;
use zigbee_mac::mock::MockMac;
use zigbee_mac::{
    AssociationStatus, CapabilityInfo, MacCommandEvent, MacDriver, MacError, MacFrame,
    McpsDataIndication, MlmeAssociateIndication, MlmeAssociateResponseDelivery,
    MlmeBeaconRequestIndication, MlmeDataRequestIndication, PlatformServices,
};
use zigbee_nwk::DeviceType;
use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

const PAN: PanId = PanId(0x1234);
const ROUTER: ShortAddress = ShortAddress(0x0001);
const CHILD_IEEE: IeeeAddress = [0x22; 8];
const ROUTER_IEEE: IeeeAddress = [1, 2, 3, 4, 5, 6, 7, 8];
const TC_IEEE: IeeeAddress = [0x44; 8];
const NETWORK_KEY: [u8; 16] = [0x55; 16];

#[derive(Default)]
struct FailingChildStore {
    inner: RamChildTableStore,
    fail_writes: bool,
}

impl ChildTableStore for FailingChildStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        self.inner.load()
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        if self.fail_writes {
            return Err(ChildStoreError::Hardware);
        }
        self.inner.store(table)
    }
}

fn staged_remote_departure() -> (ZigbeeDevice<MockMac, Router>, FailingChildStore) {
    let mut device = centralized_router();
    let child = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, child);
    let mut store = FailingChildStore::default();
    device.save_child_table(&mut store).unwrap();
    device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(child);
    block_on(
        device.dispatch_parent_nwk_outcome(super::ParentNwkOutcome::DeviceLeft {
            src: child,
            ieee: CHILD_IEEE,
        }),
    );
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    device.mac_mut().clear_tx_history();
    (device, store)
}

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

fn router() -> ZigbeeDevice<MockMac, Router> {
    let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE))
        .device_type(DeviceType::Router)
        .build_router();
    device.bdb_mut().attributes_mut().node_is_on_a_network = true;
    {
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = [0xFF; 8];
        let nwk = aps.nwk_mut();
        nwk.set_joined(true);
        let nib = nwk.nib_mut();
        nib.pan_id = PAN;
        nib.network_address = ROUTER;
        nib.extended_pan_id = [0xA5; 8];
        nib.depth = 3;
        // A router on a network holds an authoritative update state.
        nib.set_nwk_update_id(7);
    }
    device
}

fn centralized_router() -> ZigbeeDevice<MockMac, Router> {
    let mut device = router();
    // A joined router's MAC PIB carries macPANId / macShortAddress /
    // phyCurrentChannel (start/resume writes them). The parent-side MAC
    // primitives that must name the network — the Coordinator Realignment
    // in particular — read them from the PIB, so the test router mirrors
    // the resumed state instead of only setting the NIB.
    {
        let mac = device.mac_mut();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(PAN),
        ))
        .unwrap();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ROUTER),
        ))
        .unwrap();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(15),
        ))
        .unwrap();
    }
    let aps = device.bdb_mut().zdo_mut().aps_mut();
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let nwk = aps.nwk_mut();
    nwk.security_mut().set_network_key(NETWORK_KEY, 0);
    let nib = nwk.nib_mut();
    nib.ieee_address = ROUTER_IEEE;
    nib.parent_address = ShortAddress::COORDINATOR;
    nib.security_enabled = true;
    nib.active_key_seq_number = 0;
    nib.outgoing_frame_counter_limit = 0x400;
    device
}

fn centralized_coordinator() -> ZigbeeDevice<MockMac, Router> {
    let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE)).build_coordinator();
    device.bdb_mut().attributes_mut().node_is_on_a_network = true;
    {
        let mac = device.mac_mut();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(PAN),
        ))
        .unwrap();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress::COORDINATOR),
        ))
        .unwrap();
        block_on(mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(15),
        ))
        .unwrap();
    }
    let aps = device.bdb_mut().zdo_mut().aps_mut();
    aps.aib_mut().aps_trust_center_address = ROUTER_IEEE;
    let nwk = aps.nwk_mut();
    nwk.set_joined(true);
    nwk.security_mut().set_network_key(NETWORK_KEY, 0);
    let nib = nwk.nib_mut();
    nib.pan_id = PAN;
    nib.network_address = ShortAddress::COORDINATOR;
    nib.extended_pan_id = [0xA5; 8];
    nib.ieee_address = ROUTER_IEEE;
    nib.depth = 0;
    nib.security_enabled = true;
    nib.active_key_seq_number = 0;
    nib.outgoing_frame_counter_limit = 0x400;
    nib.set_nwk_update_id(7);
    device
}

struct KeyForwardingStore {
    inner: RamSecurityStateStore,
    fail_snapshot: bool,
    fail_aps_replay: bool,
    aps_replay_attempts: usize,
}

impl SecurityStateStore for KeyForwardingStore {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, super::SecurityStoreError> {
        self.inner.load()
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), super::SecurityStoreError> {
        if self.fail_snapshot && state.staged_network_key_present {
            return Err(super::SecurityStoreError::Hardware);
        }
        self.inner.store(state)
    }

    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), super::SecurityStoreError> {
        self.inner.visit_replay_counters(visitor)
    }

    fn commit_replay_counter(
        &mut self,
        replay: PersistentReplayCounter,
    ) -> Result<(), super::SecurityStoreError> {
        assert!(
            !matches!(replay, PersistentReplayCounter::Nwk(_)),
            "NWK replay floors are RAM-only"
        );
        if matches!(replay, PersistentReplayCounter::Aps(_)) {
            self.aps_replay_attempts += 1;
            assert!(
                self.inner.load()?.unwrap().staged_network_key_present,
                "the key snapshot must commit before the APS replay floor"
            );
            if self.fail_aps_replay {
                return Err(super::SecurityStoreError::Hardware);
            }
        }
        self.inner.commit_replay_counter(replay)
    }
}

fn forwarding_store(device: &mut ZigbeeDevice<MockMac, Router>) -> KeyForwardingStore {
    let nwk = device.bdb.zdo().nwk();
    let nib = nwk.nib();
    let mut snapshot = PersistentSecurityState::empty();
    snapshot.commissioned = true;
    snapshot.legacy_default_tclk = nwk.device_type() != DeviceType::Coordinator;
    snapshot.extended_pan_id = nib.extended_pan_id;
    snapshot.pan_id = nib.pan_id.0;
    snapshot.short_address = nib.network_address.0;
    snapshot.ieee_address = nib.ieee_address;
    snapshot.channel = 15;
    snapshot.depth = nib.depth;
    snapshot.parent_address = nib.parent_address.0;
    snapshot.network_key = NETWORK_KEY;
    snapshot.global_counter_limit = nib.outgoing_frame_counter_limit;
    snapshot.tclk_counter_limit = nib.outgoing_frame_counter_limit;
    let mut inner = RamSecurityStateStore::new();
    inner.store(&snapshot).unwrap();
    KeyForwardingStore {
        inner,
        fail_snapshot: false,
        fail_aps_replay: false,
        aps_replay_attempts: 0,
    }
}

fn authorized_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>) -> ShortAddress {
    let child = associate_sleepy_child(device);
    assert!(device.bdb.zdo_mut().nwk_mut().authorize_child(child));
    device.mac_mut().clear_tx_history();
    child
}

fn remote_network_key_update(destination: IeeeAddress) -> McpsDataIndication {
    let mut tc = centralized_coordinator();
    {
        let aps = tc.bdb.zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.nwk_mut().nib_mut().ieee_address = TC_IEEE;
        aps.nwk_mut().update_neighbor_address(ROUTER, ROUTER_IEEE);
    }
    block_on(tc.bdb.zdo_mut().aps_mut().send_transport_key(
        ROUTER,
        &destination,
        1,
        &[0x66; 16],
        1,
        &TC_IEEE,
    ))
    .unwrap();
    McpsDataIndication {
        src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: zigbee_mac::MacFrame::from_slice(
            tc.mac().tx_history().last().unwrap().payload.as_slice(),
        )
        .unwrap(),
        security_use: false,
    }
}

/// A joined router with an On/Off light endpoint 1, as a GP combo.
#[cfg(feature = "green-power-sink")]
fn gp_combo_router() -> ZigbeeDevice<MockMac, Router> {
    let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE))
        .device_type(DeviceType::Router)
        .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
            endpoint.cluster_server(crate::ClusterId::ON_OFF)
        })
        .build_router();
    device.bdb_mut().attributes_mut().node_is_on_a_network = true;
    let aps = device.bdb_mut().zdo_mut().aps_mut();
    aps.aib_mut().aps_trust_center_address = TC_IEEE;
    let nwk = aps.nwk_mut();
    nwk.set_joined(true);
    nwk.security_mut().set_network_key(NETWORK_KEY, 0);
    let nib = nwk.nib_mut();
    nib.pan_id = PAN;
    nib.network_address = ROUTER;
    nib.extended_pan_id = [0xA5; 8];
    nib.depth = 3;
    nib.set_nwk_update_id(7);
    nib.ieee_address = ROUTER_IEEE;
    nib.parent_address = ShortAddress::COORDINATOR;
    nib.security_enabled = true;
    nib.active_key_seq_number = 0;
    nib.outgoing_frame_counter_limit = 0x400;
    nib.logical_channel = 15;
    device
        .gp_sink_mut()
        .set_config(zigbee_gp::sink::SinkConfig {
            endpoint: Some(1),
            ..zigbee_gp::sink::SinkConfig::default()
        });
    device
}

fn beacon_request() -> MacCommandEvent {
    MacCommandEvent::BeaconRequest(MlmeBeaconRequestIndication {
        destination_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        lqi: 200,
        security_use: false,
    })
}

/// A joined forwarding-only [`RelayRouter`], mirroring [`router`] but
/// retaining no child lifecycle state. MockMac supplies the parent MAC
/// capability required for Router advertising.
fn relay() -> ZigbeeDevice<MockMac, super::role::RelayRouter> {
    let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE)).build_relay();
    device.bdb_mut().attributes_mut().node_is_on_a_network = true;
    {
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = [0xFF; 8];
        let nwk = aps.nwk_mut();
        nwk.set_joined(true);
        let nib = nwk.nib_mut();
        nib.pan_id = PAN;
        nib.network_address = ROUTER;
        nib.extended_pan_id = [0xA5; 8];
        nib.depth = 3;
        // A router on a network holds an authoritative update state.
        nib.set_nwk_update_id(7);
    }
    device
}

fn association_request(ieee: IeeeAddress, capability_info: CapabilityInfo) -> MacCommandEvent {
    MacCommandEvent::AssociationRequest(MlmeAssociateIndication {
        device_address: ieee,
        coordinator_address: MacAddress::Short(PAN, ROUTER),
        capability_info,
        lqi: 180,
        security_use: false,
    })
}

fn sleepy_child_capabilities() -> CapabilityInfo {
    CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    }
}

fn orphan_notification(orphan: IeeeAddress) -> MacCommandEvent {
    MacCommandEvent::OrphanNotification(zigbee_mac::MlmeOrphanIndication {
        orphan_address: orphan,
        destination_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
        lqi: 160,
        security_use: false,
    })
}

fn data_request(source_address: MacAddress) -> MacCommandEvent {
    MacCommandEvent::DataRequest(MlmeDataRequestIndication {
        source_address,
        destination_address: MacAddress::Short(PAN, ROUTER),
        lqi: 170,
        security_use: false,
        acked_without_frame_pending: false,
        ack_frame_pending: None,
    })
}

fn open_for_joining(device: &mut ZigbeeDevice<MockMac, Router>, duration: u8) {
    block_on(device.permit_joining(duration)).unwrap();
}

fn associate_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>) -> ShortAddress {
    open_for_joining(device, 0xFF);
    device
        .mac_mut()
        .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
    assert_eq!(block_on(device.service_parent_commands()).processed, 2);
    let response = device.mac().association_responses().last().unwrap();
    assert_eq!(response.status, AssociationStatus::Success);
    response.short_address
}

// ── R22 End Device Timeout server + persistence (runtime) ─

/// Build a secured NWK command frame sent by an authenticated child to the
/// router, produced with the shared network key like real over-the-air
/// traffic.
fn child_secured_command(
    child: ShortAddress,
    command: &[u8],
    frame_counter: u32,
) -> McpsDataIndication {
    let header = zigbee_nwk::frames::NwkHeader {
        frame_control: zigbee_nwk::frames::NwkFrameControl {
            frame_type: zigbee_nwk::frames::NwkFrameType::Command as u8,
            protocol_version: 0x02,
            discover_route: 0,
            multicast: false,
            security: true,
            source_route: false,
            dst_ieee_present: false,
            src_ieee_present: true,
            end_device_initiator: false,
        },
        dst_addr: ROUTER,
        src_addr: child,
        radius: 1,
        seq_number: frame_counter as u8,
        dst_ieee: None,
        src_ieee: Some(CHILD_IEEE),
        multicast_control: None,
        source_route: None,
    };
    let mut frame = [0u8; 128];
    let header_len = header.serialize(&mut frame);
    let security = zigbee_nwk::security::NwkSecurityHeader {
        security_control: zigbee_nwk::security::NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: CHILD_IEEE,
        key_seq_number: 0,
    };
    let security_len = security.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_len;
    let ciphertext = zigbee_nwk::security::NwkSecurity::new()
        .encrypt(&frame[..aad_len], command, &NETWORK_KEY, &security)
        .unwrap();
    frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
    frame[header_len] &= !0x07;
    let frame_len = aad_len + ciphertext.len();
    McpsDataIndication {
        src_address: MacAddress::Short(PAN, child),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: MacFrame::from_slice(&frame[..frame_len]).unwrap(),
        security_use: false,
    }
}

/// Admit `CHILD_IEEE` at `child` as a secured, authenticated sleepy child.
fn authenticated_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>, child: ShortAddress) {
    let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
    let assigned = nwk
        .handle_child_rejoin(
            child,
            CHILD_IEEE,
            sleepy_child_capabilities().to_byte(),
            true,
        )
        .expect("the child is admitted");
    assert_eq!(assigned, child);
    nwk.neighbor_table_mut().child_returned(&CHILD_IEEE);
}

mod child_transactions;
mod children;
#[cfg(feature = "green-power")]
mod green_power;
mod joining;
mod key_fanout;
mod new_address;

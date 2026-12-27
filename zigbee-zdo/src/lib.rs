//! Zigbee PRO R22 ZDO (Zigbee Device Object) / ZDP (Zigbee Device Profile).
//!
//! This crate implements the ZDO layer sitting on top of APS endpoint 0.
//! It handles device and service discovery, binding management, network
//! management, and the Device_annce broadcast.
//!
//! # Architecture
//! ```text
//! ┌─────────────────────────────────────────┐
//! │  Application / ZCL / BDB                │
//! └───────────────┬─────────────────────────┘
//! ┌───────────────┴─────────────────────────┐
//! │  ZDO Layer (this crate)                 │
//! │  ├── descriptors   — node/power/simple  │
//! │  ├── discovery     — addr/desc/EP/match │
//! │  ├── binding_mgmt  — bind/unbind        │
//! │  ├── network_mgmt  — mgmt LQI/RTG/…    │
//! │  ├── device_announce                    │
//! │  └── handler       — ZDP dispatcher     │
//! └───────────────┬─────────────────────────┘
//!                 │  APS endpoint 0
//! ┌───────────────┴─────────────────────────┐
//! │  APS Layer (zigbee-aps)                 │
//! └─────────────────────────────────────────┘
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

pub mod binding_mgmt;
pub mod descriptors;
pub mod device_announce;
pub mod discovery;
#[cfg(any(not(feature = "end-device"), feature = "router"))]
mod energy_scan;
pub mod handler;
pub mod network_mgmt;
pub mod parent_annce;

use zigbee_aps::ApsLayer;
use zigbee_aps::binding::BindingEntry;
use zigbee_mac::MacDriver;
use zigbee_nwk::nlme::{JoinMethod, NetworkDescriptor};
use zigbee_nwk::{NwkLayer, NwkStatus};
use zigbee_types::{ChannelMask, IeeeAddress, ShortAddress};

use crate::binding_mgmt::{BindReq, BindTarget};
use crate::descriptors::{NodeDescriptor, PowerDescriptor, SimpleDescriptor};

// ── Well-known ZDP constants ────────────────────────────────────

/// ZDO endpoint — all ZDP traffic is carried on APS endpoint 0.
pub const ZDO_ENDPOINT: u8 = 0x00;

/// Zigbee Device Profile identifier.
pub const ZDP_PROFILE_ID: u16 = 0x0000;

/// Broadcast address for RxOnWhenIdle devices (used for Device_annce).
pub const BROADCAST_RX_ON_IDLE: u16 = 0xFFFD;

/// Broadcast address for all routers and the coordinator.
///
/// R22 §2.4.3.1.12 requires `Parent_annce` to use this address: only devices
/// with a child table act on it, and an end device that receives one drops it.
pub const BROADCAST_ROUTERS: u16 = 0xFFFC;

// ── ZDP cluster identifiers ────────────────────────────────────

// Device and service discovery
pub const NWK_ADDR_REQ: u16 = 0x0000;
pub const NWK_ADDR_RSP: u16 = 0x8000;
pub const IEEE_ADDR_REQ: u16 = 0x0001;
pub const IEEE_ADDR_RSP: u16 = 0x8001;
pub const NODE_DESC_REQ: u16 = 0x0002;
pub const NODE_DESC_RSP: u16 = 0x8002;
pub const POWER_DESC_REQ: u16 = 0x0003;
pub const POWER_DESC_RSP: u16 = 0x8003;
pub const SIMPLE_DESC_REQ: u16 = 0x0004;
pub const SIMPLE_DESC_RSP: u16 = 0x8004;
pub const ACTIVE_EP_REQ: u16 = 0x0005;
pub const ACTIVE_EP_RSP: u16 = 0x8005;
pub const MATCH_DESC_REQ: u16 = 0x0006;
pub const MATCH_DESC_RSP: u16 = 0x8006;
pub const DEVICE_ANNCE: u16 = 0x0013;

// Binding management
pub const BIND_REQ: u16 = 0x0021;
pub const BIND_RSP: u16 = 0x8021;
pub const UNBIND_REQ: u16 = 0x0022;
pub const UNBIND_RSP: u16 = 0x8022;

// Network management
pub const MGMT_LQI_REQ: u16 = 0x0031;
pub const MGMT_LQI_RSP: u16 = 0x8031;
pub const MGMT_RTG_REQ: u16 = 0x0032;
pub const MGMT_RTG_RSP: u16 = 0x8032;
pub const MGMT_BIND_REQ: u16 = 0x0033;
pub const MGMT_BIND_RSP: u16 = 0x8033;
pub const MGMT_LEAVE_REQ: u16 = 0x0034;
pub const MGMT_LEAVE_RSP: u16 = 0x8034;
pub const MGMT_PERMIT_JOINING_REQ: u16 = 0x0036;
pub const MGMT_PERMIT_JOINING_RSP: u16 = 0x8036;
pub const MGMT_NWK_UPDATE_REQ: u16 = 0x0038;
pub const MGMT_NWK_UPDATE_RSP: u16 = 0x8038;

/// R22 Parent Announce (a router announces the children it parents).
pub const PARENT_ANNCE: u16 = 0x001F;
/// R22 Parent Announce Response (children the responder is keeping).
pub const PARENT_ANNCE_RSP: u16 = 0x801F;

/// Legacy module re-exporting cluster IDs for backwards compatibility.
pub mod cluster_id {
    pub use super::{
        ACTIVE_EP_REQ, ACTIVE_EP_RSP, BIND_REQ, BIND_RSP, DEVICE_ANNCE, MATCH_DESC_REQ,
        MATCH_DESC_RSP, MGMT_LEAVE_REQ, MGMT_PERMIT_JOINING_REQ, MGMT_PERMIT_JOINING_RSP,
        SIMPLE_DESC_REQ, SIMPLE_DESC_RSP, UNBIND_REQ, UNBIND_RSP,
    };
}

// ── ZDP response status codes (Zigbee spec Table 2-138) ────────

/// ZDP status returned in every ZDP response frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ZdpStatus {
    Success = 0x00,
    InvRequestType = 0x80,
    DeviceNotFound = 0x81,
    InvalidEp = 0x82,
    NotActive = 0x83,
    NotSupported = 0x84,
    Timeout = 0x85,
    NoMatch = 0x86,
    /// R22 Table 2-138 `TABLE_FULL` (0x8C). `0x87` is reserved.
    TableFull = 0x8C,
    /// Also the answer to a request the policy of the Trust Center denies: its
    /// APS-internal status values are no ZDP ones.
    NotAuthorized = 0x8D,
    NoEntry = 0x88,
    NoDescriptor = 0x89,
    /// APS status returned when remote Trust Center policy changes are disabled.
    IllegalRequest = 0xA3,
    /// R22 §4.7.3.2 status for a TC-significant request while whitelist mode is active.
    TrustCenterPolicyNotSupported = 0xAA,
}

impl ZdpStatus {
    /// Parse a ZDP status byte.  Returns `None` for unknown codes.
    pub fn from_u8(val: u8) -> Option<Self> {
        match val {
            0x00 => Some(Self::Success),
            0x80 => Some(Self::InvRequestType),
            0x81 => Some(Self::DeviceNotFound),
            0x82 => Some(Self::InvalidEp),
            0x83 => Some(Self::NotActive),
            0x84 => Some(Self::NotSupported),
            0x85 => Some(Self::Timeout),
            0x86 => Some(Self::NoMatch),
            0x88 => Some(Self::NoEntry),
            0x89 => Some(Self::NoDescriptor),
            0x8C => Some(Self::TableFull),
            0x8D => Some(Self::NotAuthorized),
            0xA3 => Some(Self::IllegalRequest),
            0xAA => Some(Self::TrustCenterPolicyNotSupported),
            _ => None,
        }
    }
}

/// Backwards-compatible alias.
pub type ZdoStatus = ZdpStatus;

impl From<NwkStatus> for ZdpStatus {
    fn from(s: NwkStatus) -> Self {
        match s {
            NwkStatus::Success => ZdpStatus::Success,
            NwkStatus::NoNetworks => ZdpStatus::DeviceNotFound,
            NwkStatus::NotPermitted => ZdpStatus::NotSupported,
            NwkStatus::InvalidRequest => ZdpStatus::InvRequestType,
            NwkStatus::NeighborTableFull => ZdpStatus::TableFull,
            _ => ZdpStatus::NotActive,
        }
    }
}

/// Runtime counters for ZDO request handling and response transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ZdoDiagnostics {
    pub indications: u32,
    pub node_desc_requests: u32,
    pub active_ep_requests: u32,
    pub simple_desc_requests: u32,
    pub response_attempts: u32,
    pub response_successes: u32,
    pub response_failures: u32,
    pub last_cluster: u16,
    pub last_response_cluster: u16,
}

// ── ZDO error type ──────────────────────────────────────────────

/// Errors originating from the ZDO layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZdoError {
    /// Serialization buffer is too small for the frame.
    BufferTooSmall,
    /// Input data is shorter than required by the frame format.
    InvalidLength,
    /// A parsed field contains an invalid / reserved value.
    InvalidData,
    /// The underlying APS layer returned an error.
    ApsError(zigbee_aps::ApsStatus),
    /// An internal fixed-capacity table is full.
    TableFull,
}

// ── The ZDO layer ───────────────────────────────────────────────

/// Maximum application endpoints retained in the local descriptor registry.
///
/// `compact-single-endpoint` is a product-topology choice, not a Zigbee role:
/// it keeps room for the selected application endpoint plus one spare.
#[cfg(feature = "compact-single-endpoint")]
pub const MAX_LOCAL_ENDPOINTS: usize = 2;
#[cfg(all(
    not(feature = "compact-single-endpoint"),
    feature = "constrained-memory"
))]
pub const MAX_LOCAL_ENDPOINTS: usize = 4;
#[cfg(all(
    not(feature = "compact-single-endpoint"),
    not(feature = "constrained-memory")
))]
pub const MAX_LOCAL_ENDPOINTS: usize = 32;

// ── ZDP frame budget ────────────────────────────────────────────

/// IEEE 802.15.4 `aMaxPhyPacketSize`.
const PHY_MAX_PACKET_SIZE: usize = 127;
/// Intra-PAN MAC data frame with short source and destination addresses:
/// frame control (2) + sequence (1) + PAN ID (2) + dst (2) + src (2) + FCS (2).
const MAC_SHORT_DATA_OVERHEAD: usize = 11;
/// NWK data header without optional fields (R22 3.3.1): frame control (2) +
/// dst (2) + src (2) + radius (1) + sequence (1).
const NWK_DATA_HEADER_LEN: usize = 8;
/// NWK MIC at the mandatory security level 5 (MIC-32).
const NWK_MIC_LEN: usize = 4;
/// APS unicast data header (R22 2.2.5.1): frame control (1) + dst endpoint
/// (1) + cluster (2) + profile (2) + src endpoint (1) + APS counter (1).
const APS_UNICAST_DATA_HEADER_LEN: usize = 8;

/// Largest ZDP ASDU (transaction sequence number included) that fits one
/// unfragmented NWK-secured APS unicast without NWK source routing.
///
/// ZDP never uses APS security or APS fragmentation, so the budget is the PHY
/// packet minus the MAC, NWK (header, auxiliary security header, MIC) and APS
/// unicast data overhead: `127 - 11 - 8 - 14 - 4 - 8 = 82`.
pub const ZDP_MAX_PAYLOAD: usize = PHY_MAX_PACKET_SIZE
    - MAC_SHORT_DATA_OVERHEAD
    - NWK_DATA_HEADER_LEN
    - zigbee_nwk::security::NWK_AUX_HEADER_LEN
    - NWK_MIC_LEN
    - APS_UNICAST_DATA_HEADER_LEN;

/// Worst-case NWK source-route subframe (relay count + relay index + relay
/// list) a concentrator adds to a unicast data frame.
pub const ZDP_SOURCE_ROUTE_RESERVE: usize = 2 + 2 * zigbee_nwk::routing::MAX_SOURCE_ROUTE_RELAYS;

const _: () = assert!(ZDP_MAX_PAYLOAD == 82);

/// Largest ZDP ASDU (transaction sequence number included) any single
/// unfragmented frame this stack can receive may carry: an unsecured NWK
/// frame (`nwkSecurityLevel = 0` networks are supported) has no auxiliary
/// header or MIC, so `127 - 11 - 8 - 8 = 100`. Every secured frame, and every
/// response this node transmits ([`ZDP_MAX_PAYLOAD`]), is smaller.
pub const ZDP_MAX_RX_PAYLOAD: usize = PHY_MAX_PACKET_SIZE
    - MAC_SHORT_DATA_OVERHEAD
    - NWK_DATA_HEADER_LEN
    - APS_UNICAST_DATA_HEADER_LEN;

const _: () = assert!(ZDP_MAX_RX_PAYLOAD == 100);

/// Zigbee Device Object layer, generic over the MAC driver.
///
/// Owns the APS layer and all ZDO-local state (descriptors, endpoint
/// registry, address caches, etc.).
pub struct ZdoLayer<M: MacDriver> {
    /// Underlying APS layer.
    aps: ApsLayer<M>,
    /// ZDP transaction-sequence-number counter.
    seq: u8,
    /// Whether `seq` has been seeded from per-device entropy.
    seq_seeded: bool,
    /// Registered application endpoints with their simple descriptors.
    endpoints: heapless::Vec<SimpleDescriptor, MAX_LOCAL_ENDPOINTS>,
    /// This node's node descriptor.
    node_descriptor: NodeDescriptor,
    /// This node's power descriptor.
    power_descriptor: PowerDescriptor,
    /// Cached local IEEE (extended) address.
    local_ieee_addr: IeeeAddress,
    /// Pending ZDP request-response table for TSN correlation.
    pending_responses: [PendingZdpResponse; MAX_PENDING_ZDP],
    /// Whether this Trust Center accepts remote TC-significant permit-join changes.
    trust_center_allow_remote_policy_change: bool,
    /// Whether the Trust Center currently restricts admission to its whitelist.
    trust_center_use_whitelist: bool,
    /// Accepted TC policy update for the owning BDB layer to consume.
    pending_trust_center_allow_joins: Option<bool>,
    /// `apsParentAnnounceTimer` (R22 Table 2-24, AIB id 0xCE): seconds left
    /// before the next `Parent_annce` broadcast, `0` when not running.
    ///
    /// Only a router/coordinator ever runs this timer, so it is gated on the
    /// `router` feature and a leaf build's `ZdoLayer` keeps its previous size.
    #[cfg(feature = "router")]
    parent_annce_timer_secs: u16,
    /// Whether the current timer belongs to an already-constructed,
    /// potentially multi-frame Parent Announce sequence.
    #[cfg(feature = "router")]
    parent_annce_sequence_active: bool,
    /// The energy scan a `Mgmt_NWK_Update_req` asked for.
    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    energy_scans: energy_scan::EnergyScans,
    diagnostics: ZdoDiagnostics,
}

/// Maximum concurrent pending ZDP requests.
const MAX_PENDING_ZDP: usize = 4;

/// A pending ZDP request awaiting its response.
#[derive(Clone)]
struct PendingZdpResponse {
    active: bool,
    tsn: u8,
    /// Expected response cluster ID.
    rsp_cluster: u16,
    /// Destination the request was sent to. A unicast request only accepts
    /// a response from that node; a broadcast request accepts any responder.
    peer: ShortAddress,
    /// Response payload (copied when received).
    payload: heapless::Vec<u8, 128>,
    /// Whether the response has been received.
    completed: bool,
    /// Collection window for one-to-many responses such as Parent Announce.
    ///
    /// Zero for the ordinary single-response requests managed by their caller.
    remaining_secs: u16,
}

impl Default for PendingZdpResponse {
    fn default() -> Self {
        Self {
            active: false,
            tsn: 0,
            rsp_cluster: 0,
            peer: ShortAddress::BROADCAST,
            payload: heapless::Vec::new(),
            completed: false,
            remaining_secs: 0,
        }
    }
}

impl<M: MacDriver> ZdoLayer<M> {
    /// Create a new ZDO layer wrapping the given APS layer.
    #[inline(never)]
    pub fn new(aps: ApsLayer<M>) -> Self {
        Self {
            aps,
            seq: 0,
            seq_seeded: false,
            endpoints: heapless::Vec::new(),
            node_descriptor: NodeDescriptor::default(),
            power_descriptor: PowerDescriptor::default(),
            local_ieee_addr: [0u8; 8],
            pending_responses: core::array::from_fn(|_| PendingZdpResponse::default()),
            trust_center_allow_remote_policy_change: false,
            trust_center_use_whitelist: false,
            pending_trust_center_allow_joins: None,
            #[cfg(feature = "router")]
            parent_annce_timer_secs: 0,
            #[cfg(feature = "router")]
            parent_annce_sequence_active: false,
            #[cfg(any(not(feature = "end-device"), feature = "router"))]
            energy_scans: Default::default(),
            diagnostics: ZdoDiagnostics::default(),
        }
    }

    /// Construct a ZDO layer directly into caller-provided storage.
    ///
    /// # Safety
    /// `slot` must point to valid, properly aligned, uninitialized storage for `Self`.
    #[inline(never)]
    pub unsafe fn write_into(slot: *mut Self, mac: M, device_type: zigbee_nwk::DeviceType) {
        unsafe {
            ApsLayer::write_into(core::ptr::addr_of_mut!((*slot).aps), mac, device_type);
            core::ptr::addr_of_mut!((*slot).seq).write(0);
            core::ptr::addr_of_mut!((*slot).seq_seeded).write(false);
            core::ptr::addr_of_mut!((*slot).endpoints).write(heapless::Vec::new());
            core::ptr::addr_of_mut!((*slot).node_descriptor).write(NodeDescriptor::default());
            core::ptr::addr_of_mut!((*slot).power_descriptor).write(PowerDescriptor::default());
            core::ptr::addr_of_mut!((*slot).local_ieee_addr).write([0u8; 8]);
            core::ptr::addr_of_mut!((*slot).pending_responses)
                .write(core::array::from_fn(|_| PendingZdpResponse::default()));
            core::ptr::addr_of_mut!((*slot).trust_center_allow_remote_policy_change).write(false);
            core::ptr::addr_of_mut!((*slot).trust_center_use_whitelist).write(false);
            core::ptr::addr_of_mut!((*slot).pending_trust_center_allow_joins).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).parent_annce_timer_secs).write(0);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).parent_annce_sequence_active).write(false);
            #[cfg(any(not(feature = "end-device"), feature = "router"))]
            core::ptr::addr_of_mut!((*slot).energy_scans).write(Default::default());
            core::ptr::addr_of_mut!((*slot).diagnostics).write(ZdoDiagnostics::default());
        }
    }

    // ── ZDP sequence number ─────────────────────────────────

    /// Allocate the next ZDP transaction-sequence number (wrapping).
    ///
    /// The first number is seeded from the IEEE address and the monotonic
    /// clock so that a rebooted node does not replay the transaction numbers
    /// of its previous run, which a peer could otherwise correlate with a
    /// stale outstanding request.
    pub fn next_seq(&mut self) -> u8 {
        if !self.seq_seeded {
            self.seq_seeded = true;
            let micros = self.aps.nwk().mac().monotonic_micros();
            let ieee = &self.aps.nwk().nib().ieee_address;
            // Little-endian EUI-64: the low bytes are the device-specific
            // serial, the high bytes the (shared) OUI.
            self.seq ^=
                (micros ^ (micros >> 8) ^ (micros >> 16)) as u8 ^ ieee[0] ^ ieee[1].rotate_left(4);
        }
        let s = self.seq;
        self.seq = self.seq.wrapping_add(1);
        s
    }

    /// Synchronize the Trust Center policy used by incoming Mgmt_Permit_Joining requests.
    pub fn set_trust_center_permit_joining_policy(
        &mut self,
        allow_remote_policy_change: bool,
        use_whitelist: bool,
    ) {
        self.trust_center_allow_remote_policy_change = allow_remote_policy_change;
        self.trust_center_use_whitelist = use_whitelist;
    }

    /// Take an accepted remote update to `trust_center_allow_joins`.
    pub fn take_trust_center_allow_joins_update(&mut self) -> Option<bool> {
        self.pending_trust_center_allow_joins.take()
    }

    // ── Pending ZDP request-response ────────────────────────

    /// Register a pending request sent to `peer`, returns the slot index.
    fn register_pending(&mut self, tsn: u8, rsp_cluster: u16, peer: ShortAddress) -> Option<usize> {
        for (i, slot) in self.pending_responses.iter_mut().enumerate() {
            if !slot.active {
                slot.active = true;
                slot.tsn = tsn;
                slot.rsp_cluster = rsp_cluster;
                slot.peer = peer;
                slot.payload.clear();
                slot.completed = false;
                slot.remaining_secs = 0;
                return Some(i);
            }
        }
        None
    }

    /// Try to deliver an incoming ZDP response to a pending request.
    /// Returns true if the response was consumed.
    ///
    /// This legacy entry point correlates on cluster and TSN only; frames
    /// received from the network must use [`Self::deliver_response_from`] so
    /// a third node cannot complete a unicast request by guessing its TSN.
    pub fn deliver_response(&mut self, cluster: u16, tsn: u8, payload: &[u8]) -> bool {
        self.deliver_response_from(None, cluster, tsn, payload)
    }

    /// Deliver a ZDP response received from `source` (when known).
    ///
    /// A request that was unicast to a node only accepts a response whose NWK
    /// source is that node; a broadcast request accepts any responder.
    pub fn deliver_response_from(
        &mut self,
        source: Option<ShortAddress>,
        cluster: u16,
        tsn: u8,
        payload: &[u8],
    ) -> bool {
        for slot in &mut self.pending_responses {
            let peer_matches = match source {
                Some(source) => !crate::handler::is_unicast_short(slot.peer) || slot.peer == source,
                None => true,
            };
            if slot.active
                && !slot.completed
                && slot.rsp_cluster == cluster
                && slot.tsn == tsn
                && peer_matches
            {
                slot.payload.clear();
                for &b in payload {
                    let _ = slot.payload.push(b);
                }
                slot.completed = true;
                return true;
            }
        }
        false
    }

    /// Check if a pending request at the given slot has completed and take the result.
    pub fn take_response(&mut self, slot: usize) -> Option<heapless::Vec<u8, 128>> {
        if slot < MAX_PENDING_ZDP && self.pending_responses[slot].completed {
            self.pending_responses[slot].active = false;
            self.pending_responses[slot].completed = false;
            self.pending_responses[slot].remaining_secs = 0;
            let payload = self.pending_responses[slot].payload.clone();
            self.pending_responses[slot].payload.clear();
            Some(payload)
        } else {
            None
        }
    }

    /// Cancel a pending request slot.
    pub fn cancel_pending(&mut self, slot: usize) {
        if slot < MAX_PENDING_ZDP {
            self.pending_responses[slot].active = false;
            self.pending_responses[slot].completed = false;
            self.pending_responses[slot].remaining_secs = 0;
        }
    }

    /// Release every pending request slot.
    ///
    /// Used by commissioning resets (factory reset, leave, steering restart):
    /// responses to requests issued on a previous network must never be
    /// matched against new requests, and an abandoned request must not keep
    /// one of the few slots allocated forever.
    pub fn cancel_all_pending(&mut self) {
        for slot in 0..MAX_PENDING_ZDP {
            self.cancel_pending(slot);
        }
    }

    /// Number of currently allocated pending request slots.
    pub fn pending_count(&self) -> usize {
        self.pending_responses
            .iter()
            .filter(|slot| slot.active)
            .count()
    }

    /// Route an incoming ZDP response into the pending client-request table.
    pub fn deliver_client_response(
        &mut self,
        indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
    ) -> bool {
        if indication.dst_endpoint != ZDO_ENDPOINT
            || indication.profile_id != ZDP_PROFILE_ID
            || indication.payload.is_empty()
        {
            return false;
        }

        let source = match indication.src_address {
            zigbee_aps::ApsAddress::Short(source) => Some(source),
            _ => None,
        };
        self.deliver_response_from(
            source,
            indication.cluster_id,
            indication.payload[0],
            &indication.payload[1..],
        )
    }

    // ── Layer access ────────────────────────────────────────

    /// Immutable reference to the underlying APS layer.
    pub fn aps(&self) -> &ApsLayer<M> {
        &self.aps
    }

    /// Mutable reference to the underlying APS layer.
    pub fn aps_mut(&mut self) -> &mut ApsLayer<M> {
        &mut self.aps
    }

    /// Shortcut: immutable reference to the NWK layer.
    pub fn nwk(&self) -> &NwkLayer<M> {
        self.aps.nwk()
    }

    /// Shortcut: mutable reference to the NWK layer.
    pub fn nwk_mut(&mut self) -> &mut NwkLayer<M> {
        self.aps.nwk_mut()
    }

    pub fn diagnostics(&self) -> ZdoDiagnostics {
        self.diagnostics
    }

    // ── Endpoint registry ───────────────────────────────────

    /// Register an application endpoint with its simple descriptor.
    ///
    /// An endpoint that is already registered gets the new descriptor in
    /// place, so `Active_EP_rsp` never lists a number twice. `TableFull` when
    /// a new endpoint does not fit [`MAX_LOCAL_ENDPOINTS`].
    pub fn register_endpoint(&mut self, desc: SimpleDescriptor) -> Result<(), ZdpStatus> {
        match self
            .endpoints
            .iter_mut()
            .find(|registered| registered.endpoint == desc.endpoint)
        {
            Some(registered) => {
                *registered = desc;
                Ok(())
            }
            None => self.endpoints.push(desc).map_err(|_| ZdpStatus::TableFull),
        }
    }

    /// Return the list of registered simple descriptors.
    pub fn endpoints(&self) -> &[SimpleDescriptor] {
        &self.endpoints
    }

    /// Backwards-compatible alias for [`Self::endpoints`].
    pub fn local_descriptors(&self) -> &[SimpleDescriptor] {
        &self.endpoints
    }

    /// Find a registered simple descriptor by endpoint number.
    pub fn find_endpoint(&self, ep: u8) -> Option<&SimpleDescriptor> {
        self.endpoints.iter().find(|d| d.endpoint == ep)
    }

    /// Backwards-compatible alias for [`Self::find_endpoint`].
    pub fn get_local_descriptor(&self, endpoint: u8) -> Option<&SimpleDescriptor> {
        self.find_endpoint(endpoint)
    }

    // ── Node / power descriptors ────────────────────────────

    pub fn set_node_descriptor(&mut self, desc: NodeDescriptor) {
        self.node_descriptor = desc;
    }
    pub fn node_descriptor(&self) -> &NodeDescriptor {
        &self.node_descriptor
    }

    pub fn set_power_descriptor(&mut self, desc: PowerDescriptor) {
        self.power_descriptor = desc;
    }
    pub fn power_descriptor_mut(&mut self) -> &mut PowerDescriptor {
        &mut self.power_descriptor
    }
    pub fn power_descriptor(&self) -> &PowerDescriptor {
        &self.power_descriptor
    }

    // ── Local addresses ─────────────────────────────────────

    /// This node's short address. The NIB has the only copy: it changes also
    /// without a join, when an address conflict is resolved.
    pub fn local_nwk_addr(&self) -> ShortAddress {
        self.nwk().nib().network_address
    }

    pub fn set_local_ieee_addr(&mut self, addr: IeeeAddress) {
        self.local_ieee_addr = addr;
    }
    pub fn local_ieee_addr(&self) -> IeeeAddress {
        self.local_ieee_addr
    }

    // ── Internal helpers used by handler / device_announce ───

    /// Send a ZDP frame (unicast to `dst`).
    ///
    /// A unicast ZDP frame — request *and* response alike — is transmitted
    /// with an APS acknowledgement requested (R22 §2.4.1.2): ZDP has no
    /// application-level retry of its own, so the APS retry is what carries a
    /// descriptor or management response through a transient route failure.
    /// Broadcasts are never acknowledged; `send_zdp_broadcast` routes through
    /// here with a broadcast address and must not set the bit.
    async fn send_zdp_unicast(
        &mut self,
        dst: ShortAddress,
        cluster_id: u16,
        payload: &[u8],
    ) -> Result<(), ZdoError> {
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode, ApsTxOptions};

        let req = ApsdeDataRequest {
            dst_addr_mode: ApsAddressMode::Short,
            dst_address: ApsAddress::Short(dst),
            dst_endpoint: ZDO_ENDPOINT,
            profile_id: ZDP_PROFILE_ID,
            cluster_id,
            src_endpoint: ZDO_ENDPOINT,
            payload,
            tx_options: ApsTxOptions {
                use_nwk_key: true,
                ack_request: crate::handler::is_unicast_short(dst),
                ..ApsTxOptions::default()
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };
        self.aps
            .apsde_data_request(&req)
            .await
            .map(|_| ())
            .map_err(ZdoError::ApsError)
    }

    /// Send a ZDP broadcast frame (to 0xFFFD — RxOnWhenIdle devices).
    async fn send_zdp_broadcast(
        &mut self,
        cluster_id: u16,
        payload: &[u8],
    ) -> Result<(), ZdoError> {
        self.send_zdp_broadcast_to(BROADCAST_RX_ON_IDLE, cluster_id, payload)
            .await
    }

    /// Send a ZDP broadcast frame to an explicit broadcast address.
    ///
    /// Each ZDP broadcast has a *normative* destination — `Device_annce` uses
    /// 0xFFFD while `Parent_annce` must use 0xFFFC (R22 §2.4.3.1.12) — so the
    /// address is a parameter rather than a single stack-wide default.
    async fn send_zdp_broadcast_to(
        &mut self,
        destination: u16,
        cluster_id: u16,
        payload: &[u8],
    ) -> Result<(), ZdoError> {
        self.send_zdp_unicast(ShortAddress(destination), cluster_id, payload)
            .await
    }

    // ── ZDP outgoing request helpers (used by BDB / app) ────

    /// Broadcast Device_annce (ZDP cluster 0x0013) after joining.
    ///
    /// Provided for backwards compatibility — prefer
    /// [`Self::send_device_annce`] for the full implementation.
    pub async fn device_annce(
        &mut self,
        nwk_addr: ShortAddress,
        ieee_addr: IeeeAddress,
    ) -> Result<(), ZdpStatus> {
        let mut buf = [0u8; 12]; // TSN(1) + NWK_addr(2) + IEEE_addr(8) + Cap(1)
        buf[0] = self.next_seq();
        buf[1..3].copy_from_slice(&nwk_addr.0.to_le_bytes());
        buf[3..11].copy_from_slice(&ieee_addr);
        buf[11] = self.node_descriptor.mac_capabilities;
        log::debug!(
            "[ZDO] Device_annce nwk=0x{:04X} ieee={:02X?}",
            nwk_addr.0,
            ieee_addr,
        );
        self.send_zdp_broadcast(DEVICE_ANNCE, &buf)
            .await
            .map_err(|_| ZdpStatus::NotActive)
    }

    /// Send a unicast ZDP request whose first byte is reserved for the TSN
    /// and register it for response correlation.
    ///
    /// The pending slot is released again if the request cannot be sent, so a
    /// failed transmission never leaks one of the [`MAX_PENDING_ZDP`] slots.
    async fn start_request(
        &mut self,
        dst: ShortAddress,
        request_cluster: u16,
        response_cluster: u16,
        frame: &mut [u8],
    ) -> Result<(usize, u8), ZdpStatus> {
        let tsn = self.next_seq();
        frame[0] = tsn;
        let slot = self
            .register_pending(tsn, response_cluster, dst)
            .ok_or(ZdpStatus::TableFull)?;
        log::debug!(
            "[ZDO] request cluster=0x{:04X} dst=0x{:04X} tsn={}",
            request_cluster,
            dst.0,
            tsn
        );
        if self
            .send_zdp_unicast(dst, request_cluster, frame)
            .await
            .is_err()
        {
            self.cancel_pending(slot);
            return Err(ZdpStatus::NotActive);
        }
        Ok((slot, tsn))
    }

    /// Start a Node_Desc request and return its pending-response slot.
    pub async fn start_node_desc_req(&mut self, dst: ShortAddress) -> Result<usize, ZdpStatus> {
        let mut buf = [0u8; 3];
        buf[1..3].copy_from_slice(&dst.0.to_le_bytes());
        self.start_request(dst, NODE_DESC_REQ, NODE_DESC_RSP, &mut buf)
            .await
            .map(|(slot, _)| slot)
    }

    /// Send Mgmt_Permit_Joining_req (ZDP cluster 0x0036).
    pub async fn mgmt_permit_joining_req(
        &mut self,
        dst: ShortAddress,
        duration: u8,
        tc_significance: bool,
    ) -> Result<(), ZdpStatus> {
        let mut buf = [0u8; 4]; // TSN(1) + duration(1) + tc_sig(1)
        buf[0] = self.next_seq();
        buf[1] = duration;
        buf[2] = if tc_significance { 1 } else { 0 };
        log::debug!(
            "[ZDO] Mgmt_Permit_Joining_req dst=0x{:04X} dur={} tc={}",
            dst.0,
            duration,
            tc_significance,
        );
        self.send_zdp_unicast(dst, MGMT_PERMIT_JOINING_REQ, &buf[..3])
            .await
            .map_err(|_| ZdpStatus::NotActive)
    }

    /// Request a Simple_Desc from a remote node.
    ///
    /// **Legacy**: asynchronous ZDO response delivery cannot complete inside
    /// this one-shot call, so it returns `Timeout`. New callers must use
    /// [`Self::start_simple_desc_req`] plus [`Self::take_response`] instead.
    #[deprecated(note = "use start_simple_desc_req plus take_response")]
    pub async fn simple_desc_req(
        &mut self,
        dst: ShortAddress,
        endpoint: u8,
    ) -> Result<descriptors::SimpleDescriptor, ZdpStatus> {
        let (slot, _) = self.start_simple_desc_req(dst, endpoint).await?;
        self.cancel_pending(slot);
        Err(ZdpStatus::Timeout)
    }

    /// Start an event-driven Simple_Desc_req and return its pending-response
    /// slot and transaction-sequence number.
    ///
    /// Unlike [`Self::simple_desc_req`], this does not block waiting for the
    /// response: the caller polls [`Self::take_response`] on the returned slot
    /// (and must [`Self::cancel_pending`] it on timeout) from its own bounded
    /// tick/poll step, so normal ZDO/ZCL traffic keeps flowing while the
    /// asynchronous `Simple_Desc_rsp` is in flight.
    pub async fn start_simple_desc_req(
        &mut self,
        dst: ShortAddress,
        endpoint: u8,
    ) -> Result<(usize, u8), ZdpStatus> {
        let mut buf = [0u8; 4]; // TSN(1) + NWK_addr(2) + endpoint(1)
        buf[1..3].copy_from_slice(&dst.0.to_le_bytes());
        buf[3] = endpoint;
        self.start_request(dst, SIMPLE_DESC_REQ, SIMPLE_DESC_RSP, &mut buf)
            .await
    }

    /// Start an event-driven IEEE_addr_req (resolve NWK address → IEEE
    /// address) and return its pending-response slot and transaction-sequence
    /// number.
    ///
    /// Always requests [`crate::discovery::RequestType::Single`] — Finding &
    /// Binding and other callers only need the address of the single queried
    /// device, never its associated-device list.
    pub async fn start_ieee_addr_req(
        &mut self,
        dst: ShortAddress,
    ) -> Result<(usize, u8), ZdpStatus> {
        // TSN(1) + NWK_addr_of_interest(2) + request_type(1) + start_index(1)
        let mut buf = [0u8; 5];
        buf[1..3].copy_from_slice(&dst.0.to_le_bytes());
        buf[3] = crate::discovery::RequestType::Single as u8;
        buf[4] = 0; // start_index — unused for a Single request
        self.start_request(dst, IEEE_ADDR_REQ, IEEE_ADDR_RSP, &mut buf)
            .await
    }

    /// Return the transaction-sequence number registered for a pending
    /// request slot, if any. Primarily useful for tests that need to build a
    /// matching response frame for an event-driven request.
    pub fn pending_tsn(&self, slot: usize) -> Option<u8> {
        if slot < MAX_PENDING_ZDP && self.pending_responses[slot].active {
            Some(self.pending_responses[slot].tsn)
        } else {
            None
        }
    }

    /// Start an event-driven Active_EP_req and return its pending-response
    /// slot and transaction-sequence number.
    pub async fn start_active_ep_req(
        &mut self,
        dst: ShortAddress,
    ) -> Result<(usize, u8), ZdpStatus> {
        let mut buf = [0u8; 3]; // TSN(1) + NWK_addr_of_interest(2)
        buf[1..3].copy_from_slice(&dst.0.to_le_bytes());
        self.start_request(dst, ACTIVE_EP_REQ, ACTIVE_EP_RSP, &mut buf)
            .await
    }

    /// Request active endpoints from a remote node.
    ///
    /// **Legacy**: the response arrives asynchronously and cannot complete
    /// inside this one-shot call, so the request is sent, its pending slot is
    /// released and `Timeout` is returned. Use [`Self::start_active_ep_req`]
    /// plus [`Self::take_response`] instead.
    #[deprecated(note = "use start_active_ep_req plus take_response")]
    pub async fn active_ep_req(
        &mut self,
        dst: ShortAddress,
    ) -> Result<heapless::Vec<u8, 32>, ZdpStatus> {
        let (slot, _) = self.start_active_ep_req(dst).await?;
        self.cancel_pending(slot);
        Err(ZdpStatus::Timeout)
    }

    /// Start an event-driven Bind_req (0x0021) and return its pending-response
    /// slot and transaction-sequence number. The `Bind_rsp` status byte is
    /// returned by [`Self::take_response`].
    pub async fn start_bind_req(
        &mut self,
        dst: ShortAddress,
        request: &BindReq,
    ) -> Result<(usize, u8), ZdpStatus> {
        self.start_binding_req(dst, BIND_REQ, BIND_RSP, request)
            .await
    }

    /// Start an event-driven Unbind_req (0x0022) and return its
    /// pending-response slot and transaction-sequence number.
    pub async fn start_unbind_req(
        &mut self,
        dst: ShortAddress,
        request: &BindReq,
    ) -> Result<(usize, u8), ZdpStatus> {
        self.start_binding_req(dst, UNBIND_REQ, UNBIND_RSP, request)
            .await
    }

    async fn start_binding_req(
        &mut self,
        dst: ShortAddress,
        request_cluster: u16,
        response_cluster: u16,
        request: &BindReq,
    ) -> Result<(usize, u8), ZdpStatus> {
        let mut buf = [0u8; 1 + 21]; // TSN(1) + largest Bind_req payload
        let len = request
            .serialize(&mut buf[1..])
            .map_err(|_| ZdpStatus::InvRequestType)?;
        self.start_request(dst, request_cluster, response_cluster, &mut buf[..1 + len])
            .await
    }

    /// Create a binding on a remote device via Bind_req (0x0021).
    ///
    /// Fire-and-forget: the request carries the complete R22 2.4.3.2.2
    /// payload (including `DstAddrMode`, `DstAddress` and `DstEndp`) but no
    /// response slot is held, because this signature cannot hand one back.
    /// Use [`Self::start_bind_req`] to observe the `Bind_rsp` status.
    pub async fn bind_req(
        &mut self,
        dst: ShortAddress,
        entry: &BindingEntry,
    ) -> Result<(), ZdpStatus> {
        let (slot, _) = self
            .start_bind_req(dst, &bind_req_from_entry(entry))
            .await?;
        self.cancel_pending(slot);
        Ok(())
    }

    /// Remove a binding on a remote device via Unbind_req (0x0022).
    ///
    /// Fire-and-forget like [`Self::bind_req`]; use
    /// [`Self::start_unbind_req`] to observe the `Unbind_rsp` status.
    pub async fn unbind_req(
        &mut self,
        dst: ShortAddress,
        entry: &BindingEntry,
    ) -> Result<(), ZdpStatus> {
        let (slot, _) = self
            .start_unbind_req(dst, &bind_req_from_entry(entry))
            .await?;
        self.cancel_pending(slot);
        Ok(())
    }

    /// Start an event-driven Match_Desc_req and return its pending-response
    /// slot and transaction-sequence number.
    ///
    /// Returns `InvRequestType` when the cluster lists cannot fit one ZDP
    /// frame ([`ZDP_MAX_PAYLOAD`]).
    pub async fn start_match_desc_req(
        &mut self,
        dst: ShortAddress,
        profile_id: u16,
        input_clusters: &[u16],
        output_clusters: &[u16],
    ) -> Result<(usize, u8), ZdpStatus> {
        // TSN(1) + addr(2) + profile(2) + in count(1) + out count(1) + lists
        let len = 7 + 2 * (input_clusters.len() + output_clusters.len());
        if len > ZDP_MAX_PAYLOAD {
            return Err(ZdpStatus::InvRequestType);
        }
        let mut buf = [0u8; ZDP_MAX_PAYLOAD];
        buf[1..3].copy_from_slice(&dst.0.to_le_bytes());
        buf[3..5].copy_from_slice(&profile_id.to_le_bytes());
        let mut off = 5;
        for list in [input_clusters, output_clusters] {
            buf[off] = list.len() as u8;
            off += 1;
            for &c in list {
                buf[off..off + 2].copy_from_slice(&c.to_le_bytes());
                off += 2;
            }
        }
        self.start_request(dst, MATCH_DESC_REQ, MATCH_DESC_RSP, &mut buf[..off])
            .await
    }

    /// Send Match_Desc_req to discover endpoints with matching clusters.
    ///
    /// **Legacy**: like [`Self::active_ep_req`], this releases its pending
    /// slot and returns `Timeout`. Use [`Self::start_match_desc_req`] instead.
    #[deprecated(note = "use start_match_desc_req plus take_response")]
    pub async fn match_desc_req(
        &mut self,
        dst: ShortAddress,
        profile_id: u16,
        input_clusters: &[u16],
        output_clusters: &[u16],
    ) -> Result<heapless::Vec<u8, 32>, ZdpStatus> {
        let (slot, _) = self
            .start_match_desc_req(dst, profile_id, input_clusters, output_clusters)
            .await?;
        self.cancel_pending(slot);
        Err(ZdpStatus::Timeout)
    }

    // ── NWK primitive wrappers ──────────────────────────────

    /// Discover available networks (wraps NLME-NETWORK-DISCOVERY).
    pub async fn nlme_network_discovery(
        &mut self,
        channel_mask: ChannelMask,
        scan_duration: u8,
    ) -> Result<heapless::Vec<NetworkDescriptor, 16>, ZdpStatus> {
        self.nwk_mut()
            .nlme_network_discovery(channel_mask, scan_duration)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Join a network (wraps NLME-JOIN with association method).
    pub async fn nlme_join(
        &mut self,
        network: &NetworkDescriptor,
    ) -> Result<ShortAddress, ZdpStatus> {
        self.nwk_mut()
            .nlme_join_association(network)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Rejoin an existing network using the stored NWK key (wraps NLME-JOIN with Rejoin method).
    pub async fn nlme_rejoin(
        &mut self,
        network: &NetworkDescriptor,
    ) -> Result<ShortAddress, ZdpStatus> {
        self.nwk_mut()
            .nlme_join(network, JoinMethod::Rejoin)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Rejoin with a durable incoming NWK replay commit hook.
    pub async fn nlme_rejoin_with_replay_commit<F>(
        &mut self,
        network: &NetworkDescriptor,
        replay_commit: &mut F,
    ) -> Result<ShortAddress, ZdpStatus>
    where
        F: FnMut(zigbee_nwk::security::NwkReplayCounter) -> bool,
    {
        self.nwk_mut()
            .nlme_join_with_replay_commit(network, JoinMethod::Rejoin, replay_commit)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Rejoin a centralized network without NWK security so the Trust Center
    /// can authorize the node and transport the current network key.
    pub async fn nlme_trust_center_rejoin(
        &mut self,
        network: &NetworkDescriptor,
    ) -> Result<ShortAddress, ZdpStatus> {
        let mut volatile_commit = |_| true;
        self.nlme_trust_center_rejoin_with_replay_commit(network, &mut volatile_commit)
            .await
    }

    /// Trust Center rejoin with a durable incoming NWK replay commit hook.
    ///
    /// Takes the same commit hook as [`Self::nlme_rejoin_with_replay_commit`]
    /// so both rejoin flavours resolve to one `join_via_rejoin`
    /// monomorphization instead of two, and so a Rejoin Response that does
    /// arrive NWK-secured commits its counter durably on this path too.
    pub async fn nlme_trust_center_rejoin_with_replay_commit<F>(
        &mut self,
        network: &NetworkDescriptor,
        replay_commit: &mut F,
    ) -> Result<ShortAddress, ZdpStatus>
    where
        F: FnMut(zigbee_nwk::security::NwkReplayCounter) -> bool,
    {
        self.nwk_mut()
            .nlme_join_with_replay_commit(network, JoinMethod::TrustCenterRejoin, replay_commit)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Form a new network — coordinator only (wraps NLME-NETWORK-FORMATION).
    pub async fn nlme_network_formation(
        &mut self,
        channel_mask: ChannelMask,
        scan_duration: u8,
    ) -> Result<(), ZdpStatus> {
        self.nwk_mut()
            .nlme_network_formation(channel_mask, scan_duration)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Open or close permit joining (wraps NLME-PERMIT-JOINING).
    pub async fn nlme_permit_joining(&mut self, duration: u8) -> Result<(), ZdpStatus> {
        self.nwk_mut()
            .nlme_permit_joining(duration)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Start router operation (wraps NLME-START-ROUTER).
    pub async fn nlme_start_router(&mut self) -> Result<(), ZdpStatus> {
        self.nwk_mut()
            .nlme_start_router()
            .await
            .map_err(ZdpStatus::from)
    }

    /// Leave the current network (wraps NLME-LEAVE).
    ///
    /// Sends a secured NWK Leave command and disassociates. `rejoin` selects
    /// whether the device intends to rejoin, which decides how much of the NIB
    /// survives the leave.
    pub async fn nlme_leave(&mut self, rejoin: bool) -> Result<(), ZdpStatus> {
        self.nwk_mut()
            .nlme_leave(rejoin)
            .await
            .map_err(ZdpStatus::from)
    }

    /// Reset the stack (wraps NLME-RESET).
    pub fn nlme_reset(&mut self, warm_start: bool) -> Result<(), ZdpStatus> {
        self.nwk_mut()
            .nlme_reset(warm_start)
            .map_err(ZdpStatus::from)
    }
}

/// Convert an APS binding entry into the ZDP Bind_req/Unbind_req payload.
fn bind_req_from_entry(entry: &BindingEntry) -> BindReq {
    let dst = match entry.dst {
        zigbee_aps::binding::BindingDst::Group(group) => BindTarget::Group(group),
        zigbee_aps::binding::BindingDst::Unicast {
            dst_addr,
            dst_endpoint,
        } => BindTarget::Unicast {
            dst_addr,
            dst_endpoint,
        },
    };
    BindReq {
        src_addr: entry.src_addr,
        src_endpoint: entry.src_endpoint,
        cluster_id: entry.cluster_id,
        dst,
    }
}

/// Endpoints registered at run time by a network co-processor host
/// (`host-passthrough`). They share the registry of the compile-time
/// endpoints, so the ZDO server answers `Active_EP_req`, `Simple_Desc_req`
/// and `Match_Desc_req` over both.
#[cfg(feature = "host-passthrough")]
impl<M: MacDriver> ZdoLayer<M> {
    /// Register `desc`, replacing the endpoint with the same number in place
    /// (its position in `Active_EP_rsp` is kept). Returns the replaced
    /// descriptor; `TableFull` when a new endpoint does not fit.
    pub fn upsert_endpoint(
        &mut self,
        desc: SimpleDescriptor,
    ) -> Result<Option<SimpleDescriptor>, ZdpStatus> {
        match self
            .endpoints
            .iter_mut()
            .find(|registered| registered.endpoint == desc.endpoint)
        {
            Some(registered) => Ok(Some(core::mem::replace(registered, desc))),
            None => self.register_endpoint(desc).map(|()| None),
        }
    }

    /// Remove endpoint `endpoint` from the registry; returns its descriptor.
    pub fn unregister_endpoint(&mut self, endpoint: u8) -> Option<SimpleDescriptor> {
        let index = self
            .endpoints
            .iter()
            .position(|registered| registered.endpoint == endpoint)?;
        Some(self.endpoints.remove(index))
    }
}

#[cfg(test)]
mod capacity_tests {
    use super::*;
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;

    fn descriptor(endpoint: u8) -> SimpleDescriptor {
        SimpleDescriptor {
            endpoint,
            profile_id: 0x0104,
            device_id: 0x0302,
            device_version: 1,
            input_clusters: heapless::Vec::new(),
            output_clusters: heapless::Vec::new(),
        }
    }

    fn zdo() -> ZdoLayer<MockMac> {
        let nwk = NwkLayer::new(MockMac::new([0x11; 8]), DeviceType::EndDevice);
        ZdoLayer::new(ApsLayer::new(nwk))
    }

    #[test]
    fn capacity_features_select_the_smallest_requested_table() {
        let expected = if cfg!(feature = "compact-single-endpoint") {
            2
        } else if cfg!(feature = "constrained-memory") {
            4
        } else {
            32
        };
        assert_eq!(MAX_LOCAL_ENDPOINTS, expected);
    }

    #[test]
    fn local_endpoint_overflow_is_explicit() {
        let mut zdo = zdo();
        for endpoint in 1..=MAX_LOCAL_ENDPOINTS {
            assert_eq!(zdo.register_endpoint(descriptor(endpoint as u8)), Ok(()));
        }
        assert_eq!(
            zdo.register_endpoint(descriptor(240)),
            Err(ZdpStatus::TableFull)
        );
    }

    #[test]
    fn registering_an_endpoint_again_replaces_it_in_place() {
        let mut zdo = zdo();
        for endpoint in 1..=MAX_LOCAL_ENDPOINTS {
            zdo.register_endpoint(descriptor(endpoint as u8)).unwrap();
        }
        let mut replacement = descriptor(1);
        replacement.device_id = 0x0061;
        assert_eq!(zdo.register_endpoint(replacement.clone()), Ok(()));
        assert_eq!(zdo.endpoints().len(), MAX_LOCAL_ENDPOINTS);
        assert_eq!(zdo.endpoints()[0], replacement);
    }

    #[test]
    #[cfg(feature = "host-passthrough")]
    fn host_endpoints_replace_in_place_and_unregister() {
        let mut zdo = zdo();
        assert_eq!(zdo.register_endpoint(descriptor(1)), Ok(()));
        assert_eq!(zdo.upsert_endpoint(descriptor(2)), Ok(None));
        let mut replacement = descriptor(1);
        replacement.device_id = 0x0005;
        replacement.input_clusters.push(0x0006).unwrap();
        let replaced = zdo.upsert_endpoint(replacement.clone()).unwrap();
        assert_eq!(replaced.map(|desc| desc.device_id), Some(0x0302));
        let order: heapless::Vec<u8, 4> = zdo.endpoints().iter().map(|d| d.endpoint).collect();
        assert_eq!(order.as_slice(), &[1, 2], "replaced in place");
        assert_eq!(zdo.find_endpoint(1), Some(&replacement));
        assert_eq!(zdo.unregister_endpoint(1).map(|d| d.endpoint), Some(1));
        assert_eq!(zdo.unregister_endpoint(1), None);
        assert_eq!(zdo.endpoints().len(), 1);
    }
}

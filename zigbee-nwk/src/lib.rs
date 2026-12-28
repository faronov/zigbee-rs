//! Zigbee PRO R22 Network (NWK) Layer.
//!
//! This crate implements the NWK layer of the Zigbee stack, providing:
//! - Network discovery, formation, join, and leave
//! - NWK frame construction and parsing
//! - Neighbor and routing tables
//! - NWK data service (NLDE-DATA)
//! - NWK security (encryption/decryption of NWK frames)
//!
//! # Architecture
//! ```text
//! ┌──────────────────────────────────────┐
//! │  APS Layer (zigbee-aps)              │
//! └──────────────┬───────────────────────┘
//!                │ NLDE-DATA / NLME-*
//! ┌──────────────┴───────────────────────┐
//! │  NWK Layer (this crate)              │
//! │  ├── nlme: management primitives     │
//! │  ├── nlde: data service              │
//! │  ├── nib: network information base   │
//! │  ├── frames: NWK frame codec         │
//! │  ├── neighbor: neighbor table        │
//! │  ├── routing: tree + AODV routing    │
//! │  └── security: NWK encryption        │
//! └──────────────┬───────────────────────┘
//!                │ MacDriver trait
//! ┌──────────────┴───────────────────────┐
//! │  MAC Layer (zigbee-mac)              │
//! └──────────────────────────────────────┘
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

#[cfg(test)]
extern crate std;

pub mod address_map;
pub mod conflict;
pub mod frames;
pub mod indirect;
pub mod neighbor;
pub mod nib;
pub mod nlde;
pub mod nlme;
pub mod nwk_commands;
#[cfg(feature = "adaptive-indirect")]
pub mod poll_estimate;
pub mod routing;
pub mod security;

use zigbee_mac::{AddressMode, CapabilityInfo, MacDriver, MacError, McpsDataRequest, TxOptions};
use zigbee_types::{IeeeAddress, MacAddress, ShortAddress};

const UNAUTHENTICATED_CHILD_TIMEOUT_SECS: u16 = 10;

/// How long a frame may still be under way in the network: a broadcast
/// transaction lives 9 s (`nwkNetworkBroadcastDeliveryTime`), a frame waiting
/// for a route discovery or a poll no longer.
#[cfg(feature = "router")]
const LATE_FRAME_SECS: u16 = 10;

/// Seconds a stale router child (no Link Status for more than
/// `nwkRouterAgeLimit` periods) must also have been completely silent before
/// it is aged out: `(nwkRouterAgeLimit + 1) × nwkLinkStatusPeriod`, so a router
/// child that is still transmitting is never removed, and a freshly admitted
/// one always gets its full Link Status allowance first.
pub const ROUTER_CHILD_SILENCE_SECS: u16 =
    (neighbor::ROUTER_AGE_LIMIT as u16 + 1) * neighbor::LINK_STATUS_PERIOD_SECS;

/// NWK layer status codes (Zigbee spec Table 3-70)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NwkStatus {
    Success = 0x00,
    InvalidParameter = 0xC1,
    InvalidRequest = 0xC2,
    NotPermitted = 0xC3,
    StartupFailure = 0xC4,
    AlreadyPresent = 0xC5,
    SyncFailure = 0xC6,
    NeighborTableFull = 0xC7,
    UnknownDevice = 0xC8,
    UnsupportedAttribute = 0xC9,
    NoNetworks = 0xCA,
    MaxFrmCounterReached = 0xCC,
    NoKey = 0xCD,
    BadCcmOutput = 0xCE,
    RouteDiscoveryFailed = 0xD0,
    RouteError = 0xD1,
    BtTableFull = 0xD2,
    FrameNotBuffered = 0xD3,
    FrameTooLong = 0xD4,
    /// The channel stayed busy and the MAC gave the frame up
    /// (CHANNEL_ACCESS_FAILURE, IEEE 802.15.4). Mostly it never went on air;
    /// an earlier attempt without a MAC ACK may have.
    ChannelAccessFailure = 0xE1,
}

/// Device type in the Zigbee network
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceType {
    Coordinator,
    Router,
    EndDevice,
}

/// Available child slots advertised in Zigbee beacon capacity bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChildCapacity {
    pub router: bool,
    pub end_device: bool,
}

/// Result of applying an incoming R22 Parent Announce to the child table.
///
/// `kept` names confirmed children this device keeps and reports back in a
/// Parent Announce Response; `dropped` names unconfirmed children this device
/// evicted because the announcer's live claim won.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ParentAnnceOutcome {
    /// Authenticated children this device is actively parenting and keeps.
    pub kept: heapless::Vec<IeeeAddress, { neighbor::MAX_NEIGHBORS }>,
    /// Short addresses of children this device evicted (they moved away).
    pub dropped: heapless::Vec<ShortAddress, { neighbor::MAX_NEIGHBORS }>,
}

/// The APS counter in `payload` if it is an unfragmented APS unicast that asks
/// for an acknowledgement (R22 §2.2.5.1: frame control, destination endpoint,
/// cluster, profile, source endpoint, counter).
#[cfg(feature = "adaptive-indirect")]
fn acknowledged_unicast(payload: &[u8]) -> Option<u8> {
    // Frame type, delivery mode, ACK request, extended header.
    const FIELDS: u8 = 0b1100_1111;
    const ACK_REQUEST: u8 = 0b0100_0000;
    (payload.first()? & FIELDS == ACK_REQUEST)
        .then(|| payload.get(7).copied())
        .flatten()
}

/// One physical MAC Data Request from a possible child, as the MAC reported
/// it ([`zigbee_mac::MlmeDataRequestIndication`]), or a [`Self::handoff`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChildPoll {
    pub source: MacAddress,
    /// Whom the device polls, where the MAC reports it. A parent that listens
    /// promiscuously hears the polls to other parents too.
    pub destination: Option<MacAddress>,
    /// The ACK to this poll carried Frame Pending = 0: the child turned its
    /// receiver off, so the poll is not answered with data (the frame stays
    /// queued, Frame Pending armed, for the next poll).
    pub acked_without_frame_pending: bool,
    /// Frame Pending of the ACK to this poll where the MAC knows it exactly
    /// ([`zigbee_mac::MlmeDataRequestIndication::ack_frame_pending`]).
    pub ack_frame_pending: Option<bool>,
    /// Nothing was heard from the device ([`Self::handoff`]).
    pub handoff: bool,
}

impl ChildPoll {
    /// The MAC holds indirect frames itself and takes the next one for
    /// `child` ([`zigbee_mac::MacCommandEvent::IndirectHandoff`]). The frame is
    /// passed on as for a poll, but the child is not taken for alive.
    pub fn handoff(child: MacAddress) -> Self {
        Self {
            handoff: true,
            ..Self::from(child)
        }
    }
}

/// A poll whose ACK did not say "no data" (or whose MAC does not report it).
impl From<MacAddress> for ChildPoll {
    fn from(source: MacAddress) -> Self {
        Self {
            source,
            destination: None,
            acked_without_frame_pending: false,
            ack_frame_pending: None,
            handoff: false,
        }
    }
}

impl From<&zigbee_mac::MlmeDataRequestIndication> for ChildPoll {
    fn from(indication: &zigbee_mac::MlmeDataRequestIndication) -> Self {
        Self {
            source: indication.source_address,
            destination: Some(indication.destination_address),
            acked_without_frame_pending: indication.acked_without_frame_pending,
            ack_frame_pending: indication.ack_frame_pending,
            handoff: false,
        }
    }
}

/// Result of servicing one MAC Data Request from a possible child.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChildPollOutcome {
    /// Extended-address polls are reserved for the MAC-owned Association
    /// Response transaction and are intentionally not drained here.
    AssociationResponsePoll,
    /// The source is no child of this parent. As soon as its receiver is on,
    /// it is sent a Leave that asks it to rejoin (R22 §3.6.10.4), reported as
    /// [`Self::Delivered`] with [`IndirectFrameKind::Leave`].
    UnknownChild,
    NoData,
    Delivered {
        child: ShortAddress,
        more_pending: bool,
        kind: IndirectFrameKind,
    },
}

/// Runtime meaning attached to one volatile indirect transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IndirectFrameKind {
    Data,
    #[cfg(feature = "router")]
    NetworkKeyUpdate(u8),
    ChildUpdate,
    /// A NWK Rejoin Response delivered only after the child polls.
    RejoinResponse,
    /// An unsolicited NWK Rejoin Response that carries out
    /// [`neighbor::ChildTxn::Move`]: the child has its new address with it.
    AddressChange,
    Leave,
}

/// How a Rejoin Response was delivered to the requesting child.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RejoinResponseDelivery {
    Direct,
    Indirect,
}

/// How a Leave request was delivered to a child.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaveRequestDelivery {
    Direct,
    Indirect,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NwkRxSecurityStats {
    pub secured_frames: u32,
    pub security_header_parse_failures: u32,
    pub missing_keys: u32,
    pub replay_rejections: u32,
    /// New sources refused because the RAM replay table had no room (not a
    /// replay): see `docs/book/src/advanced/nv-storage.md`.
    pub replay_table_full: u32,
    pub decrypt_successes: u32,
    pub decrypt_failures: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RejoinDiagnostics {
    pub stage: u8,
    pub candidate_attempts: u8,
    pub tx_attempts: u8,
    pub poll_attempts: u8,
    pub rx_frames: u8,
    pub last_status: u8,
    pub last_parent: u16,
    pub no_ack_failures: u8,
    pub channel_access_failures: u8,
    pub other_tx_failures: u8,
}

/// NLME-NWK-STATUS.indication (R22 §3.2.2.30): a network-layer status
/// reported to the next higher layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NlmeNwkStatusIndication {
    /// Status code from R22 Table 3-51 (the Network Status command codes).
    pub status: u8,
    /// The network address the status refers to.
    pub network_addr: ShortAddress,
}

/// The NWK layer — owns all NWK state and the MAC driver.
///
/// Generic over:
/// - `M`: MAC driver implementation (ESP, nRF, mock, etc.)
///
/// # Usage
/// ```rust,no_run,ignore
/// use zigbee_nwk::NwkLayer;
/// use zigbee_mac::mock::MockMac;
///
/// let mac = MockMac::new([1,2,3,4,5,6,7,8]);
/// let mut nwk = NwkLayer::new(mac, DeviceType::EndDevice);
///
/// A deferred route reply or route-reply-forward to be sent asynchronously.
#[derive(Debug, Clone)]
pub struct PendingRouteReply {
    /// Short address to send the RREP toward
    pub next_hop: ShortAddress,
    /// Originator of the original RREQ
    pub originator: ShortAddress,
    /// Responder (the node that can reach the destination)
    pub responder: ShortAddress,
    /// Accumulated path cost
    pub path_cost: u8,
    /// Route request ID from the original RREQ
    pub route_request_id: u8,
}

/// A deferred RREQ rebroadcast (queued from sync handler, sent async).
///
/// Retained for API compatibility. Route Request propagation no longer
/// *rebroadcasts* a locally originated copy: it forwards the originator's
/// frame, which needs the original NWK header as well, so the queue holds a
/// crate-private `QueuedRreqForward` instead.
#[derive(Debug, Clone)]
pub struct PendingRreqRebroadcast {
    pub command_options: u8,
    pub route_request_id: u8,
    pub dst_addr: ShortAddress,
    pub path_cost: u8,
}

/// A Route Request this device has accepted for propagation, queued from the
/// synchronous command handler and forwarded on the next maintenance pass.
///
/// A forwarded RREQ is the *originator's* broadcast carried one hop further,
/// not a new one of ours. Everything that identifies the broadcast — the NWK
/// source address, the NWK sequence number and the end-device-initiator bit —
/// is preserved, only the radius (decremented) and the RREQ path cost change,
/// and the frame is re-secured hop by hop with this device's own IEEE address
/// and durable frame counter. Re-originating it instead would defeat every
/// receiver's broadcast transaction record and let two routers pass the same
/// discovery back and forth forever.
#[derive(Debug, Clone)]
#[cfg_attr(not(feature = "router"), allow(dead_code))]
pub(crate) struct QueuedRreqForward {
    /// Frame control of the received frame — protocol version, discover-route
    /// bits, security flag and the end-device-initiator bit are preserved.
    pub(crate) frame_control: frames::NwkFrameControl,
    /// Broadcast address the originator used (0xFFFC, 0xFFFD, 0xFFFF...).
    pub(crate) dst_addr: ShortAddress,
    /// NWK source address of the originator — never this device.
    pub(crate) originator: ShortAddress,
    /// Originator's IEEE address, when the received header carried one.
    pub(crate) src_ieee: Option<IeeeAddress>,
    /// The originator's NWK sequence number, preserved for BTR suppression.
    pub(crate) seq_number: u8,
    /// Radius to send with — already decremented from the received radius.
    pub(crate) radius: u8,
    /// RREQ command options (many-to-one bits, destination IEEE flag).
    pub(crate) command_options: u8,
    pub(crate) route_request_id: u8,
    /// RREQ destination (the concentrator for a many-to-one request).
    pub(crate) rreq_dst: ShortAddress,
    pub(crate) rreq_dst_ieee: Option<IeeeAddress>,
    /// Accumulated path cost including our link from the previous hop.
    pub(crate) path_cost: u8,
}

/// A deferred Network Status (route error) to be sent asynchronously.
#[derive(Debug, Clone)]
pub struct PendingNetworkStatus {
    /// Destination address in the Network Status NWK header.
    pub destination: ShortAddress,
    /// Status code (e.g., 0x00 = no route available)
    pub status_code: u8,
    /// Destination-address field in the Network Status command payload.
    pub failed_destination: ShortAddress,
    /// Explicit MAC next hop. Many-to-one failures are injected through a
    /// random router neighbor rather than resolved through the failed route.
    pub next_hop: Option<ShortAddress>,
}

/// An address-conflict broadcast waiting out its R22 §3.6.1.9.3 jitter.
///
/// The broadcast is cancelled if an identical Network Status (same status code
/// and same offending address) is received during the delay, so a conflict
/// observed by several routers produces one broadcast rather than a storm.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingAddressConflict {
    /// Offending 16-bit address carried in the command payload.
    pub(crate) address: ShortAddress,
    /// Monotonic microsecond timestamp at which the broadcast may go out.
    pub(crate) send_after_us: u32,
}

/// A channel change accepted from the network manager, waiting out
/// `nwkNetworkBroadcastDeliveryTime` before the radio is retuned
/// (R22 §2.4.3.3.9).
#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingChannelChange {
    pub(crate) channel: u8,
    /// Monotonic microsecond timestamp at which the channel changes.
    pub(crate) apply_at_us: u32,
}

/// A PAN identifier update accepted from the network manager, waiting out
/// `nwkNetworkBroadcastDeliveryTime` before it is applied (R22 §3.6.1.13.3).
#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingPanIdUpdate {
    pub(crate) new_pan_id: zigbee_types::PanId,
    /// Monotonic microsecond timestamp at which the new PAN ID takes effect.
    pub(crate) apply_at_us: u32,
}

/// ```rust,ignore
/// # async fn example<M: zigbee_mac::MacDriver>(
/// #     nwk: &mut NwkLayer<M>,
/// # ) -> Result<(), zigbee_nwk::NwkStatus> {
/// // Discover networks
/// let networks = nwk.nlme_network_discovery(ChannelMask::ALL_2_4GHZ, 3).await?;
///
/// // Join best network
/// nwk.nlme_join(&networks[0]).await?;
/// # Ok(())
/// # }
/// ```
pub struct NwkLayer<M: MacDriver> {
    mac: M,
    nib: nib::Nib,
    neighbors: neighbor::NeighborTable,
    /// `nwkAddressMap`: IEEE ↔ short pairs for devices anywhere in the
    /// network. Never consulted as evidence that a device is one hop away.
    address_map: address_map::AddressMap,
    routing: routing::RoutingTable,
    btr: routing::BtrTable,
    security: security::NwkSecurity,
    rx_security_stats: NwkRxSecurityStats,
    rejoin_diagnostics: RejoinDiagnostics,
    device_type: DeviceType,
    joined: bool,
    /// Whether this device listens when idle.
    /// true = non-sleepy (RFD/FFD that stays awake)
    /// false = sleepy end device (polls parent for data)
    rx_on_when_idle: bool,
    /// Pending route replies to be sent asynchronously.
    #[cfg(feature = "router")]
    pending_route_replies: heapless::Vec<PendingRouteReply, 4>,
    #[cfg(not(feature = "router"))]
    pending_route_replies: heapless::Vec<PendingRouteReply, 0>,
    /// Route Requests accepted for propagation (queued from the sync handler,
    /// forwarded async by [`NwkLayer::process_pending_routing`]).
    #[cfg(feature = "router")]
    pending_rreq_forwards: heapless::Vec<QueuedRreqForward, 4>,
    #[cfg(not(feature = "router"))]
    pending_rreq_forwards: heapless::Vec<QueuedRreqForward, 0>,
    /// Route requests already acted upon, keyed by originator and request ID.
    #[cfg(feature = "router")]
    rreq_records: routing::RreqRecordTable,
    /// Relayed and own broadcasts waiting for their jitter, passive
    /// acknowledgement or retry deadline (R22 §3.6.5, §3.6.3.5.2).
    #[cfg(feature = "router")]
    broadcast_tx: routing::BroadcastTxTable,
    /// Pending Network Status (route error) notifications.
    #[cfg(feature = "router")]
    pending_route_errors: heapless::Vec<PendingNetworkStatus, 4>,
    #[cfg(not(feature = "router"))]
    pending_route_errors: heapless::Vec<PendingNetworkStatus, 0>,
    /// Indirect frame queue for sleeping end device children.
    indirect: indirect::IndirectQueue,
    /// Observed poll intervals of sleepy children (indirect hold).
    #[cfg(feature = "adaptive-indirect")]
    poll_estimates: poll_estimate::PollEstimates,
    /// [`Self::take_fetched_unicast`].
    #[cfg(feature = "adaptive-indirect")]
    fetched_unicast: Option<(ShortAddress, u8)>,
    /// Devices that poll this parent without being its children.
    #[cfg(feature = "router")]
    stray_polls: stray_poll::StrayPolls,
    /// Link status periodic timer counter (seconds).
    link_status_counter: u16,
    /// Flag: link status should be sent in next async context.
    link_status_due: bool,
    /// Many-to-one concentrator: `nwkIsConcentrator`, the MTORR schedule
    /// and its repair triggers (R22 §3.6.3.5.1).
    concentrator: routing::Concentrator,
    /// Source route table — stores full relay paths from Route Records.
    source_route_table: routing::SourceRouteTable,
    /// Address-conflict broadcasts waiting out their R22 §3.6.1.9.3 jitter.
    ///
    /// A router/coordinator can queue foreign conflicts, while every device
    /// including an end device queues a conflict on its own address. A leaf
    /// needs room for exactly its one mandatory announcement.
    #[cfg(feature = "router")]
    pending_conflicts: heapless::Vec<PendingAddressConflict, 4>,
    #[cfg(not(feature = "router"))]
    pending_conflicts: heapless::Vec<PendingAddressConflict, 1>,
    /// PAN identifier update accepted from the network manager and waiting out
    /// `nwkNetworkBroadcastDeliveryTime` (R22 §3.6.1.13.3).
    pending_pan_id_update: Option<PendingPanIdUpdate>,
    /// Channel change accepted from the network manager's
    /// `Mgmt_NWK_Update_req` and waiting out `nwkNetworkBroadcastDeliveryTime`
    /// (R22 §2.4.3.3.9).
    pending_channel_change: Option<PendingChannelChange>,
    /// A Network Update the network manager owes the network after accepting a
    /// PAN identifier conflict report, broadcast on the next async pass.
    pending_pan_id_broadcast: Option<frames::PanIdUpdate>,
    /// NLME-NWK-STATUS.indication waiting for the next higher layer.
    #[cfg(feature = "router")]
    pending_nwk_status: Option<NlmeNwkStatusIndication>,
    /// Enable side-effect-first replay ordering for durable lifecycle frames.
    lifecycle_persistence_enabled: bool,
    /// Verified replay floor held until the owning journal is durable.
    pending_lifecycle_replay: Option<(security::NwkReplayCounter, nlde::NwkLifecyclePersistence)>,
    /// Broadcast transaction record entry held with the replay floor.
    pending_lifecycle_btr: Option<(ShortAddress, u8)>,
    /// One broadcast/unicast relay held until lifecycle and replay durability.
    #[cfg(feature = "router")]
    pending_lifecycle_relay: Option<nlde::PendingLifecycleRelay>,
    /// Seconds elapsed in the current `nwkLinkStatusPeriod` interval, used to
    /// age router neighbors (R22 §3.6.3.4.3).
    link_status_age_counter: u16,
    /// MAC clock (µs) at or after which every armed End Device Timeout
    /// countdown was last brought up to date: the last aging pass that
    /// charged elapsed time, or the last (re)arm of any child's countdown.
    /// The time since it is a lower bound of what no countdown has been
    /// charged yet (see [`Self::child_is_live`]).
    #[cfg(feature = "router")]
    child_countdown_mark_us: u32,
    /// Counter for stochastic child address assignment.
    next_child_addr_offset: u16,
    /// Lifecycle outcome of the NWK command in the frame being processed,
    /// collected with [`take_command_outcome`](Self::take_command_outcome);
    /// reset at the start of every `process_incoming_nwk_frame` call.
    pending_command_outcome: Option<nlde::NwkCommandOutcome>,
    host_events: host_events::HostNwkEvents,
    /// Whether the frame currently being processed carried a verified identity
    /// — it passed NWK CCM*, or the network runs without NWK security at all.
    ///
    /// Reset per frame alongside [`Self::pending_command_outcome`], and read by
    /// the layers above (ZDO `Device_annce`) inside the same receive pass, so
    /// an unauthenticated frame can never be treated as evidence of an address
    /// conflict.
    pub(crate) rx_authenticated: bool,
    /// NWK sequence number of the authenticated frame being processed when
    /// another router sent it on for its NWK source.
    #[cfg(feature = "router")]
    pub(crate) rx_relayed: Option<u8>,
    /// One-shot Green Power alias (GP 1.1 A.3.6.3.3) applied to the next
    /// `nlde_data_request` only: NWK source address and sequence number are
    /// replaced, while NIB address, sequence and NWK security frame counter
    /// stay those of this device.
    #[cfg(feature = "green-power")]
    tx_alias: Option<(ShortAddress, u8)>,
}

impl<M: MacDriver> NwkLayer<M> {
    /// Create a new NWK layer with the given MAC driver.
    #[inline(never)]
    pub fn new(mac: M, device_type: DeviceType) -> Self {
        // Default: FFD/Router always rx_on, EndDevice defaults to true (non-sleepy)
        let rx_on_when_idle = true;
        Self {
            mac,
            nib: nib::Nib::new(),
            neighbors: neighbor::NeighborTable::new(),
            address_map: address_map::AddressMap::new(),
            routing: routing::RoutingTable::new(),
            btr: routing::BtrTable::new(),
            security: security::NwkSecurity::new(),
            rx_security_stats: NwkRxSecurityStats::default(),
            rejoin_diagnostics: RejoinDiagnostics::default(),
            device_type,
            joined: false,
            rx_on_when_idle,
            #[cfg(feature = "router")]
            pending_route_replies: heapless::Vec::new(),
            #[cfg(not(feature = "router"))]
            pending_route_replies: heapless::Vec::new(),
            #[cfg(feature = "router")]
            pending_rreq_forwards: heapless::Vec::new(),
            #[cfg(not(feature = "router"))]
            pending_rreq_forwards: heapless::Vec::new(),
            #[cfg(feature = "router")]
            rreq_records: routing::RreqRecordTable::new(),
            #[cfg(feature = "router")]
            broadcast_tx: routing::BroadcastTxTable::new(),
            #[cfg(feature = "router")]
            pending_route_errors: heapless::Vec::new(),
            #[cfg(not(feature = "router"))]
            pending_route_errors: heapless::Vec::new(),
            indirect: indirect::IndirectQueue::new(),
            #[cfg(feature = "adaptive-indirect")]
            poll_estimates: poll_estimate::PollEstimates::new(),
            #[cfg(feature = "adaptive-indirect")]
            fetched_unicast: None,
            #[cfg(feature = "router")]
            stray_polls: stray_poll::StrayPolls::new(),
            link_status_counter: 0,
            link_status_due: false,
            concentrator: routing::Concentrator::new(),
            source_route_table: routing::SourceRouteTable::new(),
            pending_conflicts: heapless::Vec::new(),
            pending_pan_id_update: None,
            pending_channel_change: None,
            pending_pan_id_broadcast: None,
            #[cfg(feature = "router")]
            pending_nwk_status: None,
            lifecycle_persistence_enabled: false,
            pending_lifecycle_replay: None,
            pending_lifecycle_btr: None,
            #[cfg(feature = "router")]
            pending_lifecycle_relay: None,
            link_status_age_counter: 0,
            #[cfg(feature = "router")]
            child_countdown_mark_us: 0,
            next_child_addr_offset: 1,
            pending_command_outcome: None,
            host_events: host_events::HostNwkEvents::new(),
            rx_authenticated: false,
            #[cfg(feature = "router")]
            rx_relayed: None,
            #[cfg(feature = "green-power")]
            tx_alias: None,
        }
    }

    /// Construct a NWK layer directly into caller-provided storage.
    ///
    /// The tables are built one at a time ([`zigbee_types::init_field`],
    /// [`neighbor::NeighborTable::write_empty`]), so no table leaves a
    /// temporary in this frame: the composition roots build the stack in
    /// static storage at boot, under every frame above this one.
    ///
    /// # Safety
    /// `slot` must point to valid, properly aligned, uninitialized storage for `Self`.
    #[inline(never)]
    pub unsafe fn write_into(slot: *mut Self, mac: M, device_type: DeviceType) {
        use zigbee_types::init_field;
        unsafe {
            core::ptr::addr_of_mut!((*slot).mac).write(mac);
            core::ptr::addr_of_mut!((*slot).nib).write(nib::Nib::new());
            neighbor::NeighborTable::write_empty(core::ptr::addr_of_mut!((*slot).neighbors));
            init_field(
                core::ptr::addr_of_mut!((*slot).address_map),
                address_map::AddressMap::new,
            );
            core::ptr::addr_of_mut!((*slot).routing).write(routing::RoutingTable::new());
            core::ptr::addr_of_mut!((*slot).btr).write(routing::BtrTable::new());
            init_field(
                core::ptr::addr_of_mut!((*slot).security),
                security::NwkSecurity::new,
            );
            core::ptr::addr_of_mut!((*slot).rx_security_stats).write(NwkRxSecurityStats::default());
            core::ptr::addr_of_mut!((*slot).rejoin_diagnostics).write(RejoinDiagnostics::default());
            core::ptr::addr_of_mut!((*slot).device_type).write(device_type);
            core::ptr::addr_of_mut!((*slot).joined).write(false);
            core::ptr::addr_of_mut!((*slot).rx_on_when_idle).write(true);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_route_replies).write(heapless::Vec::new());
            #[cfg(not(feature = "router"))]
            core::ptr::addr_of_mut!((*slot).pending_route_replies).write(heapless::Vec::new());
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_rreq_forwards).write(heapless::Vec::new());
            #[cfg(not(feature = "router"))]
            core::ptr::addr_of_mut!((*slot).pending_rreq_forwards).write(heapless::Vec::new());
            #[cfg(feature = "router")]
            init_field(
                core::ptr::addr_of_mut!((*slot).rreq_records),
                routing::RreqRecordTable::new,
            );
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).broadcast_tx).write(routing::BroadcastTxTable::new());
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_route_errors).write(heapless::Vec::new());
            #[cfg(not(feature = "router"))]
            core::ptr::addr_of_mut!((*slot).pending_route_errors).write(heapless::Vec::new());
            init_field(
                core::ptr::addr_of_mut!((*slot).indirect),
                indirect::IndirectQueue::new,
            );
            #[cfg(feature = "adaptive-indirect")]
            init_field(
                core::ptr::addr_of_mut!((*slot).poll_estimates),
                poll_estimate::PollEstimates::new,
            );
            #[cfg(feature = "adaptive-indirect")]
            core::ptr::addr_of_mut!((*slot).fetched_unicast).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).stray_polls).write(stray_poll::StrayPolls::new());
            core::ptr::addr_of_mut!((*slot).link_status_counter).write(0);
            core::ptr::addr_of_mut!((*slot).link_status_due).write(false);
            core::ptr::addr_of_mut!((*slot).concentrator).write(routing::Concentrator::new());
            init_field(
                core::ptr::addr_of_mut!((*slot).source_route_table),
                routing::SourceRouteTable::new,
            );
            core::ptr::addr_of_mut!((*slot).pending_conflicts).write(heapless::Vec::new());
            core::ptr::addr_of_mut!((*slot).pending_pan_id_update).write(None);
            core::ptr::addr_of_mut!((*slot).pending_channel_change).write(None);
            core::ptr::addr_of_mut!((*slot).pending_pan_id_broadcast).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_nwk_status).write(None);
            core::ptr::addr_of_mut!((*slot).lifecycle_persistence_enabled).write(false);
            core::ptr::addr_of_mut!((*slot).pending_lifecycle_replay).write(None);
            core::ptr::addr_of_mut!((*slot).pending_lifecycle_btr).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_lifecycle_relay).write(None);
            core::ptr::addr_of_mut!((*slot).link_status_age_counter).write(0);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).child_countdown_mark_us).write(0);
            core::ptr::addr_of_mut!((*slot).next_child_addr_offset).write(1);
            core::ptr::addr_of_mut!((*slot).pending_command_outcome).write(None);
            init_field(
                core::ptr::addr_of_mut!((*slot).host_events),
                host_events::HostNwkEvents::new,
            );
            core::ptr::addr_of_mut!((*slot).rx_authenticated).write(false);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).rx_relayed).write(None);
            #[cfg(feature = "green-power")]
            core::ptr::addr_of_mut!((*slot).tx_alias).write(None);
        }
    }

    /// Set rx_on_when_idle (call before joining).
    /// false = sleepy end device (must poll parent for indirect frames).
    /// true = device listens continuously (default for Efekta sensor).
    pub fn set_rx_on_when_idle(&mut self, rx_on: bool) {
        self.rx_on_when_idle = rx_on;
    }

    /// Get rx_on_when_idle setting.
    pub fn rx_on_when_idle(&self) -> bool {
        self.rx_on_when_idle
    }

    pub fn rejoin_diagnostics(&self) -> RejoinDiagnostics {
        self.rejoin_diagnostics
    }

    pub fn reset_rejoin_diagnostics(&mut self) {
        self.rejoin_diagnostics = RejoinDiagnostics::default();
    }

    /// Get reference to the NIB.
    /// Arm a one-shot Green Power alias for the next NLDE-DATA.request
    /// (GP 1.1 A.3.6.3.3): that frame carries `alias_addr`/`alias_seq` as its
    /// NWK source address and sequence number. The alias is consumed by the
    /// next request whatever its outcome; the NIB is not modified.
    #[cfg(feature = "green-power")]
    pub fn set_tx_alias(&mut self, alias_addr: ShortAddress, alias_seq: u8) {
        self.tx_alias = Some((alias_addr, alias_seq));
    }

    pub fn nib(&self) -> &nib::Nib {
        &self.nib
    }

    /// Get mutable reference to the NIB.
    pub fn nib_mut(&mut self) -> &mut nib::Nib {
        &mut self.nib
    }

    /// Whether this device has joined a network.
    pub fn is_joined(&self) -> bool {
        self.joined
    }

    /// Set the joined flag (used during silent resume after NV restore).
    pub fn set_joined(&mut self, joined: bool) {
        self.joined = joined;
    }

    /// Take the lifecycle outcome of the NWK command just processed.
    ///
    /// Call this immediately after [`process_incoming_nwk_frame`] — that call
    /// clears the slot on entry and sets it only for the frame it processed,
    /// so a stale Leave can never be attributed to a later frame.
    ///
    /// Routing and neighbour maintenance commands (RREQ, RREP, Route Record,
    /// Link Status, Network Status) are handled entirely inside the NWK layer
    /// and never produce an outcome here. Only commands that change this
    /// device's network lifecycle do, and the NWK layer has already applied
    /// the network-level effect (including dropping the joined flag) after
    /// validating security and parent authorization.
    ///
    /// [`process_incoming_nwk_frame`]: Self::process_incoming_nwk_frame
    pub fn take_command_outcome(&mut self) -> Option<nlde::NwkCommandOutcome> {
        self.pending_command_outcome.take()
    }

    /// Collect the pending NLME-NWK-STATUS.indication, if any.
    ///
    /// Currently raised with status
    /// [`frames::NetworkStatusCommand::NETWORK_ADDRESS_UPDATE`] when
    /// [`Self::assign_new_local_address`] resolved a conflict on this
    /// router's own address (R22 §3.6.1.9.3); the next higher layer answers
    /// it by announcing the new address with a `Device_annce`.
    #[cfg(feature = "router")]
    pub fn take_nwk_status_indication(&mut self) -> Option<NlmeNwkStatusIndication> {
        self.pending_nwk_status.take()
    }

    /// Get the device type.
    pub fn device_type(&self) -> DeviceType {
        self.device_type
    }

    /// Whether this build and device type may forward traffic for other nodes.
    ///
    /// Routing needs the `router` feature: without it the routing, broadcast
    /// transaction (BTR), source-route and indirect tables are compiled to
    /// zero capacity, so a device could neither suppress broadcast duplicates
    /// nor remember a next hop. Relaying in that configuration would produce
    /// unbounded rebroadcast storms, so forwarding is refused outright instead
    /// of being attempted with tables that cannot hold state.
    ///
    /// Routing also requires membership of the network. A device that has not
    /// joined yet — or that was told to leave — has no PAN ID, no network
    /// address and no key material it may legitimately act under, so relaying,
    /// rebroadcasting and route discovery are all refused. Otherwise a
    /// commissioning or orphaned router would transmit on behalf of a network
    /// it is not part of and burn durably reserved outgoing frame counters
    /// doing it.
    pub fn can_route(&self) -> bool {
        cfg!(feature = "router") && self.device_type != DeviceType::EndDevice && self.joined
    }

    /// Get reference to the MAC driver.
    pub fn mac(&self) -> &M {
        &self.mac
    }

    /// Get mutable reference to the MAC driver.
    pub fn mac_mut(&mut self) -> &mut M {
        &mut self.mac
    }

    /// Get reference to the NWK security context.
    pub fn security(&self) -> &security::NwkSecurity {
        &self.security
    }

    /// Get mutable reference to the NWK security context.
    pub fn security_mut(&mut self) -> &mut security::NwkSecurity {
        &mut self.security
    }

    /// Activate a staged, strictly newer key and update the NIB sequence used
    /// in outgoing auxiliary security headers as one operation.
    /// Repeating the active sequence succeeds; retained previous keys cannot
    /// roll back either the active key or the NIB sequence.
    pub fn switch_active_network_key(&mut self, sequence: u8) -> bool {
        if !self.security.activate_network_key(sequence) {
            return false;
        }
        self.nib.active_key_seq_number = sequence;
        true
    }

    /// Receive-side key adoption keeps the active key and NIB sequence paired.
    /// Call only after admission, MIC verification and replay checking.
    fn activate_received_network_key(&mut self, sequence: u8) {
        if self.security.activate_received_key(sequence) {
            self.nib.active_key_seq_number = sequence;
            self.security.activation_pending |= self.lifecycle_persistence_enabled;
        }
    }

    /// Decrypt/verify a NWK frame with this layer's platform AES provider
    /// (the owned MAC), keyed by the caller-supplied network `key`.
    ///
    /// Front-ends that perform NWK receive processing directly (e.g. BDB
    /// steering re-decrypting a captured frame) use this instead of
    /// `security().decrypt(...)` so CCM* runs on the platform's AES backend
    /// — hardware where available — while keeping the exclusive engine
    /// ownership inside the MAC. Internally this is a disjoint-field borrow
    /// of `security` and `mac`. Returns `None` on a MIC mismatch or a
    /// hardware AES failure (no software fall-back).
    pub fn decrypt_nwk_frame(
        &mut self,
        nwk_header: &[u8],
        ciphertext: &[u8],
        key: &security::AesKey,
        security_header: &security::NwkSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        self.security
            .decrypt_with(&mut self.mac, nwk_header, ciphertext, key, security_header)
    }

    pub fn rx_security_stats(&self) -> NwkRxSecurityStats {
        self.rx_security_stats
    }

    /// Mutable security telemetry for stack front-ends that perform NWK
    /// receive processing directly.
    pub fn rx_security_stats_mut(&mut self) -> &mut NwkRxSecurityStats {
        &mut self.rx_security_stats
    }

    /// Read-only access to the neighbor table.
    pub fn neighbor_table(&self) -> &neighbor::NeighborTable {
        &self.neighbors
    }

    /// Mutable access to the neighbor table, for what a parent still has to
    /// do for its children ([`neighbor::ChildTxn`]).
    pub fn neighbor_table_mut(&mut self) -> &mut neighbor::NeighborTable {
        &mut self.neighbors
    }

    /// Remove a device that sent a NWK Leave indication.
    ///
    /// Every route to or through the departed address goes with it: once the
    /// address map entry is gone, a later Device_annce reusing the address
    /// can no longer be matched to these routes and purge them.
    pub fn remove_neighbor(&mut self, address: ShortAddress) {
        self.forget_child(address);
        self.address_map.remove(address);
        #[cfg(feature = "router")]
        self.forget_routes_for(address);
    }

    /// Drop every normal route to or through `address` and its source route
    /// (R22 §3.6.1.10: a device that has left no longer owns its address).
    #[cfg(feature = "router")]
    pub(crate) fn forget_routes_for(&mut self, address: ShortAddress) {
        self.routing.remove_through(address);
        self.source_route_table.remove(address);
    }

    /// Read-only access to the routing table.
    pub fn routing_table(&self) -> &routing::RoutingTable {
        &self.routing
    }

    /// Read-only access to the NWK address map (`nwkAddressMap`).
    pub fn address_map(&self) -> &address_map::AddressMap {
        &self.address_map
    }

    /// Look up a short address by IEEE address: one-hop neighbors first, then
    /// the network-wide address map.
    pub fn find_short_by_ieee(&self, ieee: &IeeeAddress) -> Option<ShortAddress> {
        self.neighbors
            .find_by_ieee(ieee)
            .map(|e| e.network_address)
            .or_else(|| self.address_map.short_of(ieee))
    }

    /// Look up an IEEE address by short address: one-hop neighbors first, then
    /// the network-wide address map. A neighbor whose IEEE address is not
    /// known yet (all zeros or all ones: a parent added at association when
    /// the MAC did not report the coordinator's extended address) is no
    /// answer.
    pub fn find_ieee_by_short(&self, short: ShortAddress) -> Option<IeeeAddress> {
        self.neighbors
            .find_by_short(short)
            .map(|e| e.ieee_address)
            .filter(|ieee| *ieee != [0; 8] && *ieee != [0xFF; 8])
            .or_else(|| self.address_map.ieee_of(short))
    }

    /// Whether `address`, which was the one of `owner`, belongs to another
    /// device now, or to nobody because `owner` is known at another one. What
    /// was for `owner` must not go there any more. `false` as long as nothing
    /// speaks against it: a device that moved to another parent keeps its
    /// address.
    #[cfg(feature = "router")]
    pub fn address_was_given_up(&self, address: ShortAddress, owner: &IeeeAddress) -> bool {
        match self.find_ieee_by_short(address) {
            Some(present) => present != *owner,
            None => self.find_short_by_ieee(owner).is_some(),
        }
    }

    /// Record an IEEE ↔ short pairing in the NWK address map.
    ///
    /// This is the right sink for identity learned about a device that may be
    /// any number of hops away (a `Device_annce`, a relayed frame's source
    /// IEEE address). On a routing build it never creates a neighbor table
    /// entry, so it can never make a multi-hop device look directly
    /// reachable. An existing non-parent/non-child neighbor entry for the same
    /// IEEE address follows the device to its new short address; parent and
    /// end-device child entries are only changed through join, rejoin,
    /// conflict processing and End Device Timeout aging.
    ///
    /// A device seen under a new short address no longer owns its previous
    /// one (R22 §2.4.3.1.11): every route to or through the previous address
    /// is dropped, and a router child — whose address only changes when it
    /// rejoins elsewhere or resolves a conflict itself (§3.6.1.9.3) — stops
    /// being our child. Its next Link Status relearns it as a neighbor.
    ///
    /// A build without the `router` feature sends every unicast to its parent
    /// and never routes on its neighbor table, so its small neighbor cache
    /// keeps doubling as the identity cache (no separate map is linked). The
    /// parent mapping is still never rewritten from here.
    pub fn update_address_map(&mut self, nwk_addr: ShortAddress, ieee_addr: IeeeAddress) {
        #[cfg(feature = "router")]
        {
            if let Some(previous) = self
                .find_short_by_ieee(&ieee_addr)
                .filter(|previous| *previous != nwk_addr)
            {
                self.stray_polls.forget_removed(previous);
                use neighbor::Relationship::{Child, Parent, UnauthenticatedChild};
                let relation = self
                    .neighbors
                    .find_by_ieee(&ieee_addr)
                    .map(|entry| (entry.relationship, entry.is_router()));
                if matches!(relation, Some((UnauthenticatedChild, _))) {
                    // The device now holds a network address it was not
                    // given by us: its association with this router never
                    // completed (e.g. it missed our ACKs and joined through
                    // another parent, even though its MAC acknowledged our
                    // Association Response). Drop the provisional child at
                    // once instead of waiting for the unauthenticated-child
                    // timeout, so frames for the stale address stop being
                    // queued or routed to it.
                    self.remove_unauthenticated_child(&ieee_addr, previous);
                    self.routing.remove_through(previous);
                } else if !matches!(
                    relation,
                    Some((Parent | UnauthenticatedChild, _) | (Child, false))
                ) {
                    if relation == Some((Child, true)) {
                        self.forget_child(previous);
                    }
                    self.routing.remove_through(previous);
                }
            }
            self.address_map.update(nwk_addr, ieee_addr);
            if let Some(entry) = self.neighbors.find_by_ieee_mut(&ieee_addr)
                && !matches!(
                    entry.relationship,
                    neighbor::Relationship::Parent
                        | neighbor::Relationship::Child
                        | neighbor::Relationship::UnauthenticatedChild
                )
            {
                entry.network_address = nwk_addr;
            }
        }
        #[cfg(not(feature = "router"))]
        {
            if self.neighbors.parent().is_some_and(|parent| {
                parent.network_address == nwk_addr || parent.ieee_address == ieee_addr
            }) {
                return;
            }
            self.update_neighbor_address(nwk_addr, ieee_addr);
        }
    }

    /// Insert or refresh a **one-hop neighbor** entry for `nwk_addr`.
    ///
    /// Only call this for a device known to be directly reachable (it creates
    /// a neighbor table entry used for direct MAC delivery). Identity learned
    /// about a possibly remote device — e.g. from a `Device_annce` — belongs
    /// in the address map: use [`Self::note_announced_address`] or
    /// [`Self::update_address_map`].
    pub fn update_neighbor_address(&mut self, nwk_addr: ShortAddress, ieee_addr: IeeeAddress) {
        // Try to update existing entry by NWK addr or IEEE addr
        for entry in self.neighbors.iter_mut_all() {
            if entry.network_address == nwk_addr || entry.ieee_address == ieee_addr {
                entry.network_address = nwk_addr;
                entry.ieee_address = ieee_addr;
                return;
            }
        }
        // Not found — add a new entry via add_or_update
        let mut entry = neighbor::NeighborEntry::new_from_annce(nwk_addr, ieee_addr);
        entry.active = true;
        let _ = self.neighbors.add_or_update(entry);
    }

    /// Commit a parent-selected replacement address while preserving the
    /// child's authenticated relationship and timeout state. `false`, and
    /// nothing changed: no such child, or the new address is not free.
    ///
    /// The child has the address already, so a router heard there meanwhile is
    /// no neighbor any more: its next frame is an address conflict.
    pub fn reassign_child_address(
        &mut self,
        old_address: ShortAddress,
        new_address: ShortAddress,
        ieee_address: IeeeAddress,
    ) -> bool {
        if self
            .neighbors
            .find_by_short(new_address)
            .is_some_and(|entry| entry.relationship == neighbor::Relationship::Sibling)
        {
            self.neighbors.remove(new_address);
        }
        if new_address == old_address || self.child_address_taken(new_address, &ieee_address) {
            return false;
        }
        let Some(entry) = self.neighbors.find_by_short_mut(old_address) else {
            return false;
        };
        if entry.ieee_address != ieee_address
            || !matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
        {
            return false;
        }
        entry.network_address = new_address;
        entry.set_txn(neighbor::ChildTxn::None);
        // What waits at the old address is not for its next owner.
        self.release_child_address(old_address);
        self.routing.remove(old_address);
        self.address_map.update(new_address, ieee_address);
        true
    }

    /// Record a `Device_annce`-style statement of identity and act on any
    /// address conflict it reveals.
    ///
    /// R22 §2.4.4.1.? has every device update its address map from a
    /// `Device_annce`, and §3.6.1.9.2 makes the same announcement one of the
    /// places an address conflict becomes visible. A conflicting announcement
    /// does *not* overwrite the mapping this device already holds: the conflict
    /// is announced instead, and whichever device has to move announces its new
    /// address afterwards.
    ///
    /// The resulting lifecycle outcome is parked for the layer above, which
    /// collects it with [`take_command_outcome`](Self::take_command_outcome)
    /// exactly as it does for a NWK command.
    ///
    /// The announcement only ever updates the address map: a device that
    /// announces itself may be any number of hops away, so on a routing build
    /// it never becomes a neighbor table entry, and it never rewrites a
    /// parent or child mapping (see [`Self::update_address_map`]).
    ///
    /// On a secured network an announcement that arrived unauthenticated is
    /// ignored entirely: an unsecured unicast is accepted so pre-key
    /// commissioning traffic can arrive, and a device with no keys must be
    /// able neither to poison the address map nor to make anybody change
    /// address or rejoin. The private `rx_authenticated` flag describes the
    /// frame this announcement was carried in — ZDO processing runs inside
    /// the same receive pass that set it.
    pub fn note_announced_address(&mut self, address: ShortAddress, ieee: IeeeAddress) {
        if self.nib.security_enabled && !self.rx_authenticated {
            return;
        }
        // A device that joined, there or here: not one that has yet to leave.
        #[cfg(feature = "router")]
        self.stray_polls.forget_removed(address);
        // An end device announces itself after a join or rejoin. If its
        // receiver is on, only the direct copy may have been missed, unless
        // it names an address it got elsewhere.
        #[cfg(feature = "router")]
        if self.rx_relayed.is_some()
            && let Some(entry) = self.neighbors.find_by_ieee(&ieee)
        {
            let sequence = self
                .rx_relayed
                .filter(|_| !entry.rx_on_when_idle || entry.network_address != address);
            self.release_moved_child(entry.network_address, sequence);
        }
        if let conflict::AddressCheck::Conflict { outcome } =
            self.note_address_information(address, ieee)
        {
            if let Some(outcome) = outcome {
                self.record_command_outcome(outcome);
            }
            return;
        }
        if nlde::is_unicast_address(address) {
            self.update_address_map(address, ieee);
        }
    }

    /// Age the neighbour cache on a non-routing end device.
    ///
    /// A router ages the same table inside [`tick_router_maintenance`]; a
    /// sleepy end device runs no router maintenance, so this preserves the LRU
    /// eviction ordering of its small neighbour cache without linking the
    /// routing / BTR / indirect / link-status subgraph. Aging is applied once
    /// per elapsed second to match the router path exactly.
    ///
    /// [`tick_router_maintenance`]: Self::tick_router_maintenance
    pub fn tick_end_device_maintenance(&mut self, elapsed_secs: u16) {
        for _ in 0..elapsed_secs {
            self.neighbors.age_tick();
        }
        #[cfg(feature = "router")]
        self.security.age_replay_floors(elapsed_secs);
    }

    /// Periodic router maintenance — call every second from the runtime tick.
    ///
    /// Ages BTR and indirect queues, triggers periodic link status broadcasts,
    /// expires stale routing entries, and schedules concentrator RREQs.
    pub fn tick_router_maintenance(&mut self, elapsed_secs: u16) {
        // Age BTR entries, route-request forwarding records and the indirect
        // queue. A forwarding record must outlive its BTR entry, so both are
        // aged on the same tick.
        for _ in 0..elapsed_secs {
            self.btr.age();
            #[cfg(feature = "router")]
            {
                self.rreq_records.age();
            }
            self.neighbors.age_tick();
            let expired_children = self.indirect.age();
            for child in expired_children {
                if !self.indirect.has_pending(child) {
                    let _ = self.mac.set_indirect_data_pending(
                        MacAddress::Short(self.nib.pan_id, child),
                        false,
                    );
                }
            }
            let unauthorized = self
                .neighbors
                .expire_unauthenticated(UNAUTHENTICATED_CHILD_TIMEOUT_SECS);
            for child in unauthorized {
                self.routing.remove(child);
                self.release_child_address(child);
                log::warn!("[NWK] Unauthenticated child 0x{:04X} expired", child.0);
            }
        }

        // Replay-floor silence feeds stale-floor eviction (router only).
        #[cfg(feature = "router")]
        self.security.age_replay_floors(elapsed_secs);
        #[cfg(feature = "router")]
        if self.can_route() {
            self.stray_polls.age(elapsed_secs);
        } else {
            self.stray_polls.hold_off();
        }

        // Route ages are wall-clock seconds, not maintenance-call counts.
        self.routing.age_by(elapsed_secs);
        #[cfg(not(feature = "router"))]
        self.source_route_table.age_by(elapsed_secs);
        // Unused routes are retired so destinations that left or moved stop
        // occupying the table; routes in use are refreshed on every
        // acknowledged hop (`RoutingTable::note_used`). Source routes follow
        // the same policy, refreshed by each Route Record and each frame they
        // carry (`SourceRouteTable::note_used`).
        #[cfg(feature = "router")]
        {
            self.routing.expire_stale(crate::routing::ROUTE_EXPIRY_SECS);
            self.source_route_table
                .age_and_expire(elapsed_secs, crate::routing::ROUTE_EXPIRY_SECS);
        }

        // Fail route discoveries that never produced a Route Reply so a later
        // data request may retry instead of being suppressed forever.
        if self.can_route() {
            let now = self.mac.monotonic_micros();
            self.routing
                .expire_discoveries(crate::routing::ROUTE_DISCOVERY_TIMEOUT_US, now);
        }

        // Periodic link status for routers/coordinators
        if self.device_type != DeviceType::EndDevice && self.joined {
            self.link_status_counter = self.link_status_counter.saturating_add(elapsed_secs);
            if self.link_status_counter >= neighbor::LINK_STATUS_PERIOD_SECS {
                self.link_status_counter = 0;
                self.link_status_due = true;
            }
            // R22 §3.6.3.4.3: a router neighbor's age counts whole
            // nwkLinkStatusPeriod intervals, and its outgoing cost is
            // discarded once nwkRouterAgeLimit of them pass without a Link
            // Status. Counted separately from the second-resolution `age`
            // field, which drives eviction ordering and provisional-child
            // expiry.
            self.link_status_age_counter =
                self.link_status_age_counter.saturating_add(elapsed_secs);
            while self.link_status_age_counter >= neighbor::LINK_STATUS_PERIOD_SECS {
                self.link_status_age_counter -= neighbor::LINK_STATUS_PERIOD_SECS;
                self.neighbors.age_router_link_status();
            }
        }

        // Many-to-one Route Request schedule: the periodic and repair MTORRs
        // fall due on elapsed seconds (`process_pending_routing` sends them).
        self.concentrator.tick(elapsed_secs);
    }

    /// Whether a link status broadcast is due (set by tick, cleared after send).
    pub fn link_status_due(&self) -> bool {
        self.link_status_due
    }

    /// Clear the link status due flag after sending.
    pub fn clear_link_status_due(&mut self) {
        self.link_status_due = false;
    }
    /// Whether NWK holds work with a deadline shorter than its
    /// seconds-granular maintenance: queued relays and broadcast retries,
    /// route discoveries, Route Replies/Requests/Network Status to send, a
    /// due Link Status or MTORR, frames queued for children, a pending
    /// address-conflict, PAN ID or channel change, or receive-side
    /// lifecycle state awaiting its commit.
    ///
    /// A router whose NWK (and the layers above) holds none of these may run
    /// its time-driven maintenance at a coarser idle rate: everything else
    /// NWK maintains is aged in whole seconds from a monotonic clock. Cost:
    /// one pass over the route-discovery and indirect tables.
    pub fn has_timed_work(&self) -> bool {
        #[cfg(feature = "router")]
        let router_work = !self.broadcast_tx.entries.is_empty()
            || self.pending_nwk_status.is_some()
            || self.pending_lifecycle_relay.is_some();
        #[cfg(not(feature = "router"))]
        let router_work = false;
        router_work
            || self.link_status_due
            || !self.pending_route_replies.is_empty()
            || !self.pending_rreq_forwards.is_empty()
            || !self.pending_route_errors.is_empty()
            || !self.pending_conflicts.is_empty()
            || self.pending_pan_id_update.is_some()
            || self.pending_channel_change.is_some()
            || self.pending_pan_id_broadcast.is_some()
            || self.pending_lifecycle_replay.is_some()
            || self.pending_lifecycle_btr.is_some()
            || self.pending_command_outcome.is_some()
            || self.concentrator.immediate_pending()
            || self.routing.discoveries().next().is_some()
            || self.indirect.pending_children().next().is_some()
    }

    /// Read-only access to the indirect frame queue.
    pub fn indirect_queue(&self) -> &indirect::IndirectQueue {
        &self.indirect
    }

    /// Whether one child currently has a queued indirect transaction of the given kind.
    ///
    /// Delivered, cancelled, and expired transactions are not reported.
    #[must_use]
    pub fn has_pending_indirect_kind(&self, child: ShortAddress, kind: IndirectFrameKind) -> bool {
        self.indirect.has_pending_kind(child, kind)
    }

    /// Cancel only one class of queued transaction for a child.
    ///
    /// The queue entry is removed before synchronizing the MAC pending bit, so
    /// a failed backend update can cause only a harmless empty poll, never
    /// delivery of an obsolete lifecycle command.
    pub fn cancel_pending_indirect_kind(
        &mut self,
        child: ShortAddress,
        kind: IndirectFrameKind,
    ) -> Result<bool, MacError> {
        if !self.indirect.remove_kind(child, kind) {
            return Ok(false);
        }
        let more_pending = self.indirect.has_pending(child);
        if !more_pending {
            self.mac
                .set_indirect_data_pending(MacAddress::Short(self.nib.pan_id, child), false)?;
        }
        Ok(true)
    }

    /// Cancel queued indirect Rejoin Responses for one child.
    ///
    /// Other indirect transaction kinds remain queued.
    pub fn cancel_indirect_rejoin_response(
        &mut self,
        child: ShortAddress,
    ) -> Result<bool, MacError> {
        self.cancel_pending_indirect_kind(child, IndirectFrameKind::RejoinResponse)
    }

    /// Enable concentrator mode with a single interval (periodic many-to-one
    /// RREQ broadcasts every `interval_secs`, `0` for startup/explicit only).
    ///
    /// Shorthand for [`Self::configure_concentrator`] with the default repair
    /// policy; the minimum interval is the default or `interval_secs`,
    /// whichever is shorter. A device that cannot be a concentrator (an end
    /// device, a build without the `router` feature) logs and stays none.
    pub fn start_concentrator(
        &mut self,
        concentrator_type: routing::ConcentratorType,
        interval_secs: u16,
        radius: u8,
    ) {
        let mut config = routing::ConcentratorConfig::new(concentrator_type);
        config.max_interval_secs = interval_secs;
        if interval_secs != 0 {
            config.min_interval_secs = config.min_interval_secs.min(interval_secs);
        }
        config.radius = radius;
        if let Err(status) = self.configure_concentrator(Some(config)) {
            log::warn!("[NWK] Cannot start a concentrator: {:?}", status);
        }
    }

    /// Become a many-to-one concentrator with `config`, or stop being one
    /// (`None`) (R22 §3.6.3.5.1, `nwkIsConcentrator`).
    ///
    /// Starting (or changing the configuration) schedules the startup MTORR
    /// for the next routing pass once the device is joined. Stopping keeps the
    /// source routes already learned until they age out, but no new unicast
    /// is source-routed.
    ///
    /// `InvalidRequest` on an end device or a build without the
    /// `concentrator` feature; `InvalidParameter` for an inconsistent
    /// configuration ([`routing::ConcentratorConfig::is_valid`]).
    pub fn configure_concentrator(
        &mut self,
        config: Option<routing::ConcentratorConfig>,
    ) -> Result<(), NwkStatus> {
        #[cfg(feature = "concentrator")]
        {
            let Some(config) = config else {
                if self.concentrator.config().is_some() {
                    log::info!("[NWK] Concentrator mode disabled");
                    // The source routes, and the Route Records still queued
                    // for a host, belong to the session that ends: unused
                    // while it is off (no source routing, no records kept),
                    // and a concentrator turned on again starts from the
                    // paths its own MTORRs bring in.
                    self.source_route_table.clear();
                    #[cfg(feature = "host-passthrough")]
                    self.forget_host_route_records();
                }
                self.concentrator.stop();
                return Ok(());
            };
            if self.device_type == DeviceType::EndDevice {
                return Err(NwkStatus::InvalidRequest);
            }
            if !config.is_valid() {
                return Err(NwkStatus::InvalidParameter);
            }
            self.concentrator.start(config);
            log::info!(
                "[NWK] Concentrator mode enabled ({:?}, MTORR every {}..{} s, radius {})",
                config.kind,
                config.min_interval_secs,
                config.max_interval_secs,
                config.effective_radius(),
            );
            Ok(())
        }
        #[cfg(not(feature = "concentrator"))]
        match config {
            None => Ok(()),
            Some(_) => Err(NwkStatus::InvalidRequest),
        }
    }

    /// Disable concentrator mode.
    pub fn stop_concentrator(&mut self) {
        let _ = self.configure_concentrator(None);
    }

    /// Whether this device is operating as a concentrator.
    pub fn is_concentrator(&self) -> bool {
        self.concentrator.config().is_some()
    }

    /// The concentrator configuration in force, `None` when this device is
    /// no concentrator.
    pub fn concentrator_config(&self) -> Option<routing::ConcentratorConfig> {
        self.concentrator.config()
    }

    /// Concentrator counters (MTORRs, Route Records, source-routed frames,
    /// misses, route errors, delivery failures).
    pub fn concentrator_stats(&self) -> routing::ConcentratorStats {
        self.concentrator.stats()
    }

    /// Zero the concentrator counters.
    pub fn reset_concentrator_stats(&mut self) {
        self.concentrator.reset_stats();
    }

    /// An APS-acknowledged unicast to `destination` ran out of APS retries.
    ///
    /// A concentrator counts it toward a repair MTORR
    /// ([`routing::Concentrator::note_aps_delivery_failure`]) unless
    /// `destination` is its own end-device child: that child's frames reach
    /// this device without any many-to-one route, so no MTORR helps it.
    pub fn note_aps_delivery_failure(&mut self, destination: ShortAddress) {
        #[cfg(feature = "concentrator")]
        {
            let own_end_device_child = self.neighbors.find_by_short(destination).is_some_and(|n| {
                matches!(
                    n.relationship,
                    neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
                ) && !n.is_router()
            });
            if !own_end_device_child {
                self.concentrator.note_aps_delivery_failure();
            }
        }
        #[cfg(not(feature = "concentrator"))]
        let _ = destination;
    }

    /// Send a many-to-one Route Request at the next routing pass, regardless
    /// of the minimum interval (NLME-ROUTE-DISCOVERY.request with
    /// `DstAddrMode` 0x00, R22 §3.6.3.5.1). Used when the network (re)starts.
    /// `InvalidRequest` when this device is no concentrator.
    pub fn request_many_to_one_route_discovery(&mut self) -> Result<(), NwkStatus> {
        #[cfg(feature = "concentrator")]
        if self.concentrator.config().is_some() {
            self.concentrator.request(routing::MtorrReason::Requested);
            return Ok(());
        }
        Err(NwkStatus::InvalidRequest)
    }

    /// The concentrator's source routes (R22 Table 3-59 route record table):
    /// relays in wire order, closest to the destination first.
    pub fn source_route_table(&self) -> &routing::SourceRouteTable {
        &self.source_route_table
    }

    /// Return whether router and end-device child slots remain.
    pub fn child_capacity(&self) -> ChildCapacity {
        if !self.can_route() || !self.neighbors.has_child_slot() {
            return ChildCapacity {
                router: false,
                end_device: false,
            };
        }
        let mut routers = 0usize;
        let mut end_devices = 0usize;
        for child in self.neighbors.children() {
            match child.device_type {
                neighbor::NeighborDeviceType::Router => routers += 1,
                neighbor::NeighborDeviceType::EndDevice => end_devices += 1,
                _ => {}
            }
        }
        let total_capacity = routers + end_devices < usize::from(self.nib.max_children);
        ChildCapacity {
            router: total_capacity
                && self.nib.depth < self.nib.max_depth
                && routers < usize::from(self.nib.max_routers),
            end_device: total_capacity,
        }
    }

    /// Resolve a MAC short source to a child admitted through this parent.
    pub fn known_child_short(&self, source: &MacAddress) -> Option<ShortAddress> {
        let MacAddress::Short(pan_id, address) = source else {
            return None;
        };
        if *pan_id != self.nib.pan_id || address.0 >= 0xFFF8 {
            return None;
        }
        self.neighbors.find_by_short(*address).and_then(|entry| {
            matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
            .then_some(*address)
        })
    }

    pub fn known_child_by_ieee(&self, ieee: &IeeeAddress) -> Option<ShortAddress> {
        self.neighbors.find_by_ieee(ieee).and_then(|entry| {
            matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
            .then_some(entry.network_address)
        })
    }

    /// Remove one current child and all coupled runtime state.
    ///
    /// Used after a parent has completed the Trust Center's Remove-Device
    /// transaction. Returns the child's short address when a live relationship
    /// was evicted.
    pub fn remove_child_by_ieee(&mut self, ieee: &IeeeAddress) -> Option<ShortAddress> {
        let short = self.neighbors.find_by_ieee(ieee).and_then(|entry| {
            matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
            .then_some(entry.network_address)
        })?;
        self.evict_child(short, ieee);
        Some(short)
    }

    /// The removed child that had the address `short` never took its Leave
    /// request. If it polls again its removal is completed, instead of asking
    /// it back (see `stray_poll`). Volatile: after a restart of this parent it
    /// is a lost child like any other.
    pub fn note_undelivered_removal(&mut self, short: ShortAddress) {
        #[cfg(feature = "router")]
        self.stray_polls.note_removed(short);
        #[cfg(not(feature = "router"))]
        let _ = short;
    }

    /// Remove one current child after its indirect Leave transaction was
    /// acknowledged by the MAC.
    pub fn remove_child_by_short(&mut self, short: ShortAddress) -> Option<IeeeAddress> {
        let ieee = self.neighbors.find_by_short(short).and_then(|entry| {
            matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
            .then_some(entry.ieee_address)
        })?;
        self.evict_child(short, &ieee);
        Some(ieee)
    }

    pub fn child_security_capable(&self, ieee: &IeeeAddress) -> Option<bool> {
        self.neighbors
            .find_by_ieee(ieee)
            .map(|entry| entry.security_capable)
    }

    pub fn child_rx_on_when_idle(&self, ieee: &IeeeAddress) -> Option<bool> {
        self.neighbors
            .find_by_ieee(ieee)
            .map(|entry| entry.rx_on_when_idle)
    }

    pub fn child_is_authorized(&self, ieee: &IeeeAddress) -> bool {
        self.neighbors
            .find_by_ieee(ieee)
            .is_some_and(|entry| entry.relationship == neighbor::Relationship::Child)
    }

    pub fn child_is_unauthenticated(&self, address: ShortAddress) -> bool {
        self.neighbors
            .find_by_short(address)
            .is_some_and(|entry| entry.relationship == neighbor::Relationship::UnauthenticatedChild)
    }

    /// Remove a child only while it is still awaiting network-key proof.
    pub fn remove_unauthenticated_child(
        &mut self,
        ieee: &IeeeAddress,
        address: ShortAddress,
    ) -> bool {
        let removable = self.neighbors.find_by_ieee(ieee).is_some_and(|entry| {
            entry.network_address == address
                && entry.relationship == neighbor::Relationship::UnauthenticatedChild
        });
        if !removable {
            return false;
        }
        self.routing.remove(address);
        self.forget_child(address);
        true
    }

    /// Mark a provisionally admitted child as authorized after it proves
    /// possession of the active network key.
    pub fn authorize_child(&mut self, address: ShortAddress) -> bool {
        let Some(entry) = self.neighbors.find_by_short_mut(address) else {
            return false;
        };
        if entry.relationship != neighbor::Relationship::UnauthenticatedChild {
            // One that is back has its address now.
            if entry.relationship == neighbor::Relationship::Child {
                entry.authenticated();
            }
            return false;
        }
        entry.authenticated();
        entry.age = 0;
        // A key-proving frame is live evidence of the child, so it counts as
        // confirmed for Parent Announce ownership decisions.
        entry.keepalive_confirmed = true;
        // An end-device child now counts against the R22 End Device Timeout:
        // arm its deadline so it is aged out unless it keeps alive.
        if entry.device_type == neighbor::NeighborDeviceType::EndDevice {
            entry.refresh_end_device_timeout();
            self.mark_child_countdowns();
        }
        true
    }

    /// Record that `device` (`device_ieee`) has just joined or rejoined
    /// through the router `parent`, as that parent's authenticated
    /// Update-Device tells the Trust Center (R22 §4.6.3.2.1, §4.6.3.2.2),
    /// and route to it through that parent.
    ///
    /// The Trust Center already reaches a new device through its parent:
    /// the network key is tunnelled there. A Route Request for the new
    /// address cannot be answered yet. Until the child proves the network
    /// key (relationship 0x05, "unauthenticated child") its parent "shall
    /// not forward messages to a child device, or respond to ZDO requests or
    /// NWK command requests on that child's behalf" (§4.6.3.2.1), and a
    /// parent that already relayed that discovery does not answer it later.
    /// A host that interviews the device at the join decision would
    /// otherwise lose its first unicasts to a discovery nobody answers (field
    /// capture: a SONOFF SNZB-01 behind Tuya and other routers).
    ///
    /// The identity is recorded in the address map (so a later Route Request
    /// can carry the destination IEEE address). The route is installed only
    /// when `parent` is a router neighbour with a confirmed two-way link
    /// ([`NeighborEntry::is_confirmed_direct_hop`]): the parent then delivers
    /// to its own child (§3.6.3.3) as soon as it may. A parent further away
    /// is left to route discovery, because a relay without a route of its
    /// own would not discover one for a frame it did not originate
    /// (§3.6.3.5.1). An existing many-to-one route is never replaced, and a
    /// device this node holds as its own child is left alone.
    ///
    /// The route is an ordinary routing-table entry: a MAC failure toward
    /// the parent, a Network Status from it, a Route Reply or a later
    /// Update-Device replace it, and it ages out like a discovered one.
    ///
    /// A concentrator's source route to `device` that does not end at
    /// `parent` describes where the device was before this join, so it is
    /// dropped whether or not the route is installed: the join report is the
    /// newer evidence. The device's next Route Record, sent with its first
    /// upstream frame through its new parent, records the new path, which
    /// then takes precedence over this route again (see the precedence in
    /// `NwkLayer::originated_source_route`).
    ///
    /// Returns whether a route through `parent` was installed.
    ///
    /// [`NeighborEntry::is_confirmed_direct_hop`]: neighbor::NeighborEntry::is_confirmed_direct_hop
    #[cfg(feature = "router")]
    pub fn note_device_joined_through(
        &mut self,
        device: ShortAddress,
        device_ieee: IeeeAddress,
        parent: ShortAddress,
    ) -> bool {
        let own = self.nib.network_address;
        if !self.can_route()
            || !crate::nlde::is_unicast_address(device)
            || !crate::nlde::is_unicast_address(parent)
            || device == own
            || parent == own
            || device == parent
            || device_ieee == [0; 8]
            || device_ieee == [0xFF; 8]
        {
            return false;
        }
        self.update_address_map(device, device_ieee);
        #[cfg(feature = "concentrator")]
        if self
            .source_route_table
            .lookup(device)
            .is_some_and(|relays| relays.first() != Some(&parent))
        {
            self.source_route_table.remove(device);
        }
        if self.neighbors.find_by_short(device).is_some_and(|entry| {
            matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            )
        }) {
            return false;
        }
        let Some(link_cost) = self
            .neighbors
            .find_by_short(parent)
            .filter(|entry| entry.is_router() && entry.is_confirmed_direct_hop())
            .map(|entry| entry.incoming_cost.max(entry.outgoing_cost))
        else {
            return false;
        };
        if self
            .routing
            .get_entry(device)
            .is_some_and(|route| route.many_to_one)
        {
            return false;
        }
        // The parent's link plus its own one hop to the child, whose cost
        // this device cannot measure.
        let installed = self
            .routing
            .update_route(device, parent, link_cost.saturating_add(1))
            .is_ok();
        if installed {
            log::info!(
                "[NWK] 0x{:04X} joined through 0x{:04X}: routed through its parent",
                device.0,
                parent.0,
            );
        }
        installed
    }

    /// The router another device's authenticated Update-Device names reports
    /// that `ieee` rejoined through it with the network key.
    ///
    /// The report has no sequence number of the device, so it counts only for
    /// a child that has not been heard for a while; the announcement and the
    /// frames that follow it decide the rest ([`Self::release_moved_child`]).
    #[cfg(feature = "router")]
    pub fn note_child_rejoined_elsewhere(&mut self, ieee: &IeeeAddress) {
        if let Some(short) = self.known_child_by_ieee(ieee) {
            self.release_moved_child(short, None);
        }
    }

    /// Give up the end-device child `short`, for which another router speaks
    /// (R22 §3.6.2.3), unless it is still ours. Returns whether it is gone.
    ///
    /// Otherwise its frames would wait here, where it no longer polls, until
    /// its End Device Timeout.
    ///
    /// A frame of the time before the child came (back) to this parent, or a
    /// copy of one this parent sent on itself, can arrive late. So the report
    /// counts if
    /// - the child sent the frame after the last one heard from it directly
    ///   (`sequence`, its NWK sequence number, is newer), or
    /// - nothing was heard from it directly, poll or frame, for as long as an
    ///   old frame may still be under way, or since this parent's restart.
    ///
    /// A child given up by mistake polls on and is asked to rejoin
    /// (`stray_poll`). Its replay floor stays, and so does a route the new
    /// parent has reported.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(crate) fn release_moved_child(
        &mut self,
        short: ShortAddress,
        sequence: Option<u8>,
    ) -> bool {
        let Some(entry) = self.neighbors.find_by_short(short).filter(|entry| {
            entry.relationship == neighbor::Relationship::Child
                && entry.device_type == neighbor::NeighborDeviceType::EndDevice
        }) else {
            return false;
        };
        let last = entry.link_status_age;
        let newer =
            last != 0 && sequence.is_some_and(|new| (new.max(1).wrapping_sub(last) as i8) > 0);
        if entry.keepalive_confirmed && entry.age < LATE_FRAME_SECS && !newer {
            return false;
        }
        log::info!("[NWK] Child 0x{:04X} moved to another parent", short.0);
        if self.routing.next_hop(short) == Some(short) {
            self.routing.remove(short);
        }
        self.forget_child(short);
        true
    }

    /// `parent` reported that `device` left (Update-Device "device left"):
    /// drop a normal route to it through that parent, and a source route
    /// whose last relay is that parent. Returns whether a route was dropped.
    #[cfg(feature = "router")]
    pub fn note_device_left_parent(&mut self, device: ShortAddress, parent: ShortAddress) -> bool {
        #[cfg(feature = "concentrator")]
        if self
            .source_route_table
            .lookup(device)
            .is_some_and(|relays| relays.first() == Some(&parent))
        {
            self.source_route_table.remove(device);
        }
        let through_parent = self
            .routing
            .get_entry(device)
            .is_some_and(|route| route.next_hop == parent && !route.many_to_one);
        if through_parent {
            self.routing.remove(device);
        }
        through_parent
    }

    /// Refresh the R22 End Device Timeout deadline of a directly-attached
    /// authenticated end-device child, keyed by short address.
    ///
    /// No-op unless this device can route and `address` is one of its
    /// authenticated end-device children. Used by the MAC Data Poll keepalive
    /// and the End Device Timeout Request keepalive.
    pub(crate) fn refresh_child_keepalive_by_short(&mut self, address: ShortAddress) {
        if !self.can_route() {
            return;
        }
        if let Some(entry) = self.neighbors.find_by_short_mut(address)
            && entry.relationship == neighbor::Relationship::Child
            && entry.device_type == neighbor::NeighborDeviceType::EndDevice
        {
            entry.refresh_end_device_timeout();
            entry.age = 0;
            entry.keepalive_confirmed = true;
            // R22 §2.4.3.1.12: a keepalive received before an outstanding
            // Parent_annce message has been sent excludes this child from it.
            #[cfg(feature = "router")]
            {
                entry.parent_annce_pending = false;
            }
            self.mark_child_countdowns();
        }
    }

    /// R22 secured-traffic keepalive.
    ///
    /// A NWK frame that passes CCM* authentication and whose auxiliary-header
    /// source IEEE matches a directly-attached authenticated end-device child
    /// (by **both** IEEE and short address) proves that child is alive, so its
    /// End Device Timeout deadline is refreshed. Keyed on the authenticated
    /// identity, so an unsecured or wrongly-sourced frame can never refresh a
    /// child it does not actually originate from. Covers relayed child data
    /// and secured child NWK commands as well as frames addressed to us.
    #[cfg(feature = "router")]
    fn refresh_child_keepalive_secured(
        &mut self,
        src: ShortAddress,
        security_source: IeeeAddress,
        sequence: u8,
    ) {
        if !self.can_route() {
            return;
        }
        if let Some(entry) = self.neighbors.find_by_short_mut(src)
            && entry.relationship == neighbor::Relationship::Child
            && entry.device_type == neighbor::NeighborDeviceType::EndDevice
            && entry.ieee_address == security_source
        {
            entry.link_status_age = sequence.max(1);
            entry.refresh_end_device_timeout();
            entry.age = 0;
            entry.keepalive_confirmed = true;
            // R22 §2.4.3.1.12 keepalive exclusion (see the poll path above).
            #[cfg(feature = "router")]
            {
                entry.parent_annce_pending = false;
            }
            self.mark_child_countdowns();
        }
    }

    /// Age directly-attached authenticated end-device children by the R22 End
    /// Device Timeout and evict any whose deadline has elapsed.
    ///
    /// Returns the short addresses of evicted children so the caller can drop
    /// coupled state it owns (for example a deferred Update-Device). Aging uses
    /// saturating subtraction on a `u32` second counter, so a multi-day
    /// enumeration can neither overflow nor wrap. Eviction cleans the coupled
    /// indirect queue, routing entry, replay counters and MAC Frame Pending
    /// state consistently, mirroring the provisional-child expiry path.
    ///
    /// Router children are aged out here too: one that has missed more than
    /// `nwkRouterAgeLimit` Link Status periods (R22 §3.6.3.4.3) and has not
    /// been heard at all for [`ROUTER_CHILD_SILENCE_SECS`] is removed with
    /// every route to or through it. Its replay counters are kept: unlike an
    /// end device it may still be routing elsewhere in the network.
    pub fn age_end_device_children(
        &mut self,
        elapsed_secs: u16,
    ) -> heapless::Vec<ShortAddress, { neighbor::MAX_NEIGHBORS }> {
        let mut evicted = heapless::Vec::new();
        if !self.can_route() || elapsed_secs == 0 {
            return evicted;
        }
        #[cfg(feature = "router")]
        {
            for entry in self.neighbors.iter() {
                if entry.is_stale_router_child() && entry.age >= ROUTER_CHILD_SILENCE_SECS {
                    let _ = evicted.push(entry.network_address);
                }
            }
            for &short in evicted.iter() {
                self.forget_child(short);
                self.routing.remove_through(short);
                self.source_route_table.remove(short);
                log::warn!(
                    "[NWK] Router child 0x{:04X} aged out (no Link Status, R22 §3.6.3.4.3)",
                    short.0
                );
            }
        }
        let elapsed = u32::from(elapsed_secs);
        // Every countdown is charged up to now (the caller's whole seconds
        // never exceed the time that actually elapsed).
        self.mark_child_countdowns();
        let mut expired: heapless::Vec<(ShortAddress, IeeeAddress), { neighbor::MAX_NEIGHBORS }> =
            heapless::Vec::new();
        for entry in self.neighbors.iter_mut_all() {
            if entry.relationship != neighbor::Relationship::Child
                || entry.device_type != neighbor::NeighborDeviceType::EndDevice
            {
                continue;
            }
            entry.keepalive_remaining_secs = entry.keepalive_remaining_secs.saturating_sub(elapsed);
            if entry.keepalive_remaining_secs == 0 {
                let _ = expired.push((entry.network_address, entry.ieee_address));
            }
        }
        for (short, ieee) in expired {
            self.evict_child(short, &ieee);
            let _ = evicted.push(short);
            log::warn!(
                "[NWK] End-device child 0x{:04X} aged out (R22 End Device Timeout)",
                short.0
            );
        }
        crate::host_events::host_event!(self.host_note_aged(&evicted));
        evicted
    }

    /// Record that every armed End Device Timeout countdown is up to date
    /// as of now (an aging pass charged the elapsed time, or a countdown
    /// was just (re)armed). Moving the mark forward only ever lowers
    /// [`Self::child_is_live`]'s estimate, so a spurious call is harmless.
    #[cfg(feature = "router")]
    fn mark_child_countdowns(&mut self) {
        self.child_countdown_mark_us = self.mac.monotonic_micros();
    }

    /// A non-routing build has no children to age.
    #[cfg(not(feature = "router"))]
    fn mark_child_countdowns(&mut self) {}

    /// Whole seconds that no End Device Timeout countdown has been charged
    /// yet: a lower bound, because every countdown was last brought up to
    /// date at or before the mark, and the wrapping microsecond clock can
    /// only under-count a gap longer than its period (≈ 71.6 min).
    fn uncharged_child_countdown_secs(&self) -> u32 {
        #[cfg(feature = "router")]
        {
            self.mac
                .monotonic_micros()
                .wrapping_sub(self.child_countdown_mark_us)
                / 1_000_000
        }
        #[cfg(not(feature = "router"))]
        {
            0
        }
    }

    /// Whether this parent may vouch for `entry` as its child outside the
    /// running stack — in a backup export, `TBL_READ` or the durable child
    /// table — even before the next aging pass has run.
    ///
    /// Only an authenticated [`Child`] qualifies; a provisional
    /// (unauthenticated) child has not proved the network key. An end-device
    /// child is live while its End Device Timeout countdown exceeds the time
    /// not yet charged to it ([`Self::age_end_device_children`] would evict
    /// it otherwise); a router child until it is stale and silent, the
    /// condition router-child aging evicts it on. Never a reason to evict:
    /// the aging pass remains the only removal path (with its coupled-state
    /// cleanup and host departure event).
    ///
    /// [`Child`]: neighbor::Relationship::Child
    pub fn child_is_live(&self, entry: &neighbor::NeighborEntry) -> bool {
        if !entry.active || entry.relationship != neighbor::Relationship::Child {
            return false;
        }
        match entry.device_type {
            neighbor::NeighborDeviceType::EndDevice => {
                entry.keepalive_remaining_secs > self.uncharged_child_countdown_secs()
            }
            #[cfg(feature = "router")]
            _ if entry.is_stale_router_child() => entry.age < ROUTER_CHILD_SILENCE_SECS,
            _ => true,
        }
    }

    /// The children [`Self::child_is_live`] vouches for, in table order.
    pub fn live_children(&self) -> impl Iterator<Item = &neighbor::NeighborEntry> {
        self.neighbors
            .iter()
            .filter(move |entry| self.child_is_live(entry))
    }

    /// Re-install an authenticated child from durable persistence (reboot).
    ///
    /// Restores the neighbour entry as an authenticated [`Child`] with the
    /// persisted identity, capability and accepted End Device Timeout
    /// enumeration, and re-arms an end-device child's deadline to the full
    /// window of that enumeration (the live countdown is deliberately not
    /// persisted, so a restored child is granted a fresh full window to prove
    /// liveness). Returns whether the child was installed.
    ///
    /// [`Child`]: neighbor::Relationship::Child
    ///
    /// Out of line with `adaptive-indirect` (the NCP): its network
    /// activation runs it once per restored child beside a deeper journal
    /// path, so the inlined poll-estimate seed would deepen that frame.
    #[cfg_attr(feature = "adaptive-indirect", inline(never))]
    pub fn restore_child(
        &mut self,
        ieee: IeeeAddress,
        short: ShortAddress,
        rx_on_when_idle: bool,
        security_capable: bool,
        is_router: bool,
        end_device_timeout: u8,
    ) -> bool {
        if !self.can_route()
            || end_device_timeout > frames::ED_TIMEOUT_ENUM_MAX
            || !(0x0001..=0xFFF7).contains(&short.0)
            || short == self.nib.network_address
            || ieee == [0u8; 8]
        {
            return false;
        }
        let device_type = if is_router {
            neighbor::NeighborDeviceType::Router
        } else {
            neighbor::NeighborDeviceType::EndDevice
        };
        let mut entry = neighbor::NeighborEntry {
            ieee_address: ieee,
            network_address: short,
            device_type,
            rx_on_when_idle,
            security_capable,
            relationship: neighbor::Relationship::Child,
            lqi: 0xFF,
            // R22 §3.6.1.5: the outgoing cost is the neighbor's own
            // measurement and stays unknown until a Link Status naming
            // this device arrives (§3.6.3.4.2).
            incoming_cost: neighbor::link_cost_from_lqi(0xFF),
            outgoing_cost: 0,
            link_status_age: 0,
            depth: self.nib.depth.saturating_add(1),
            permit_joining: false,
            age: 0,
            end_device_timeout,
            keepalive_remaining_secs: 0,
            // Restored from flash — not yet heard from this power cycle.
            keepalive_confirmed: false,
            #[cfg(feature = "router")]
            parent_annce_pending: false,
            #[cfg(feature = "router")]
            awaiting_link_status: is_router,
            #[cfg(feature = "router")]
            route_recorded: false,
            #[cfg(feature = "router")]
            child_txn: neighbor::ChildTxn::None,
            active: true,
        };
        if device_type == neighbor::NeighborDeviceType::EndDevice {
            entry.refresh_end_device_timeout();
        }
        let installed = self.neighbors.add_or_update(entry).is_ok();
        self.neighbors.child_returned(&ieee);
        // Its window starts now (not heard yet this power cycle).
        self.mark_child_countdowns();
        // Nothing is known of a restored sleepy child's polling this power
        // cycle: hold its frames up to its End Device Timeout until a long
        // poll is measured again (see `poll_estimate`).
        #[cfg(feature = "adaptive-indirect")]
        if installed && !rx_on_when_idle && !is_router {
            self.seed_restored_child_poll(short);
        }
        installed
    }

    /// Out of line so the restore loop's frame does not grow.
    #[cfg(feature = "adaptive-indirect")]
    #[inline(never)]
    fn seed_restored_child_poll(&mut self, short: ShortAddress) {
        let now_us = self.mac.monotonic_micros();
        self.poll_estimates.seed(short, now_us);
    }

    /// Remove a child and every piece of coupled per-child state consistently.
    ///
    /// Cleans the indirect queue, routing entry, replay counters and MAC Frame
    /// Pending flag before dropping the neighbour, so no stale transaction,
    /// route or counter can outlive the child. Shared by End Device Timeout
    /// aging and Parent Announce pruning.
    fn evict_child(&mut self, short: ShortAddress, ieee: &IeeeAddress) {
        self.routing.remove(short);
        self.security.clear_frame_counters_for_source(ieee);
        self.forget_child(short);
    }

    /// The part of [`Self::evict_child`] every way to lose a child shares:
    /// its queued frames and its neighbour entry.
    fn forget_child(&mut self, short: ShortAddress) {
        self.release_child_address(short);
        self.neighbors.remove(short);
    }

    /// A child gives up the address `short`: nothing queued for it may reach
    /// the next device that polls from there.
    fn release_child_address(&mut self, short: ShortAddress) {
        self.indirect.remove_all(short);
        #[cfg(feature = "adaptive-indirect")]
        self.poll_estimates.forget(short);
        let _ = self
            .mac
            .set_indirect_data_pending(MacAddress::Short(self.nib.pan_id, short), false);
    }

    /// Remove every child relationship and its coupled runtime state.
    ///
    /// Used when the current network membership is abandoned. This does not
    /// depend on `can_route()`: Leave/factory reset may already have cleared
    /// the joined flag before the product invalidates its durable child table.
    pub fn clear_child_table(&mut self) {
        let mut children: heapless::Vec<(ShortAddress, IeeeAddress), { neighbor::MAX_NEIGHBORS }> =
            heapless::Vec::new();
        for entry in self.neighbors.iter() {
            if matches!(
                entry.relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            ) {
                let _ = children.push((entry.network_address, entry.ieee_address));
            }
        }
        for (short, ieee) in children {
            self.evict_child(short, &ieee);
        }
        self.neighbors.clear_departed();
        #[cfg(feature = "router")]
        self.end_stray_polls();
    }

    /// Collect the IEEE addresses of every authenticated **end-device** child
    /// of this parent.
    ///
    /// R22 §2.4.3.1.12 builds the Parent Announce from neighbour table entries
    /// whose Device Type is ZigBee End Device (0x02) only: a router child has
    /// its own child table and is never reconciled this way. Empty on a
    /// non-routing device.
    pub fn authenticated_child_ieees<const N: usize>(&self) -> heapless::Vec<IeeeAddress, N> {
        let mut out = heapless::Vec::new();
        if !self.can_route() {
            return out;
        }
        for entry in self.neighbors.iter() {
            if entry.relationship == neighbor::Relationship::Child
                && entry.device_type == neighbor::NeighborDeviceType::EndDevice
                && out.push(entry.ieee_address).is_err()
            {
                break;
            }
        }
        out
    }

    /// "Construct the message" step of R22 §2.4.3.1.12: mark every
    /// authenticated end-device child as still to be announced.
    ///
    /// The spec is explicit that Keepalive Received is *not* considered at
    /// construction time, so every end-device child is marked regardless of
    /// whether it has been heard from. Returns how many children were marked;
    /// `0` means the constructed message would have `NumberOfChildren == 0`
    /// and must be discarded rather than sent.
    #[cfg(feature = "router")]
    pub fn mark_parent_annce_pending(&mut self) -> usize {
        if !self.can_route() {
            return 0;
        }
        let mut marked = 0;
        for entry in self.neighbors.iter_mut_all() {
            let announceable = entry.relationship == neighbor::Relationship::Child
                && entry.device_type == neighbor::NeighborDeviceType::EndDevice;
            entry.parent_annce_pending = announceable;
            if announceable {
                marked += 1;
            }
        }
        marked
    }

    /// A non-routing build has no child table to announce.
    #[cfg(not(feature = "router"))]
    pub fn mark_parent_annce_pending(&mut self) -> usize {
        0
    }

    /// Whether any end-device child still has to be named in a Parent Announce.
    #[cfg(feature = "router")]
    pub fn has_parent_annce_pending(&self) -> bool {
        self.neighbors
            .iter()
            .any(|entry| entry.parent_annce_pending)
    }

    /// A non-routing build never has an outstanding Parent Announce.
    #[cfg(not(feature = "router"))]
    pub fn has_parent_annce_pending(&self) -> bool {
        false
    }

    /// Take up to `N` children still awaiting announcement, clearing their
    /// pending flags.
    ///
    /// Each call yields the payload of exactly one `Parent_annce` broadcast;
    /// R22 requires a fresh jittered `apsParentAnnounceTimer` before each
    /// additional message, which the caller enforces.
    #[cfg(feature = "router")]
    pub fn take_parent_annce_chunk<const N: usize>(&mut self) -> heapless::Vec<IeeeAddress, N> {
        let mut chunk = heapless::Vec::new();
        if !self.can_route() {
            return chunk;
        }
        for entry in self.neighbors.iter_mut_all() {
            if !entry.parent_annce_pending {
                continue;
            }
            if chunk.push(entry.ieee_address).is_err() {
                break;
            }
            entry.parent_annce_pending = false;
        }
        chunk
    }

    /// A non-routing build never announces a child.
    #[cfg(not(feature = "router"))]
    pub fn take_parent_annce_chunk<const N: usize>(&mut self) -> heapless::Vec<IeeeAddress, N> {
        heapless::Vec::new()
    }

    /// Drop every outstanding Parent Announce obligation.
    ///
    /// Used when the announcement sequence is abandoned (leave, factory reset,
    /// or a fresh construction superseding an unfinished one).
    pub fn clear_parent_annce_pending(&mut self) {
        #[cfg(feature = "router")]
        for entry in self.neighbors.iter_mut_all() {
            entry.parent_annce_pending = false;
        }
    }

    /// Apply an incoming R22 Parent Announce to this parent's child table.
    ///
    /// R22 §2.4.4.2.22 "Effect on Receipt": each announced Extended Address is
    /// looked up in the neighbour table and only an entry whose Device Type is
    /// ZigBee End Device (0x02) is processed. A router child is never
    /// reconciled this way, so a Parent Announce can never dislodge a router
    /// child.
    ///
    /// For each matching end-device child:
    /// - Keepalive Received TRUE — this device is actively parenting the child,
    ///   so the relationship is kept unmodified and the child is returned in
    ///   `kept` for the `Parent_annce_rsp` that makes the announcer prune its
    ///   stale copy;
    /// - Keepalive Received FALSE — the entry is removed (with all coupled
    ///   state) and returned in `dropped`.
    ///
    /// [`keepalive_confirmed`](neighbor::NeighborEntry::keepalive_confirmed) is
    /// this stack's Keepalive Received: a child restored from flash starts
    /// FALSE, so it yields to whichever parent actually keeps it alive, while
    /// neither router drops a child it is genuinely serving after a
    /// simultaneous reboot.
    pub fn apply_parent_annce(&mut self, announced: &[IeeeAddress]) -> ParentAnnceOutcome {
        let mut outcome = ParentAnnceOutcome::default();
        if !self.can_route() {
            return outcome;
        }
        for ieee in announced {
            let (short, confirmed) = match self.neighbors.find_by_ieee(ieee) {
                Some(entry)
                    if entry.relationship == neighbor::Relationship::Child
                        && entry.device_type == neighbor::NeighborDeviceType::EndDevice =>
                {
                    (entry.network_address, entry.keepalive_confirmed)
                }
                _ => continue,
            };
            if confirmed {
                let _ = outcome.kept.push(*ieee);
            } else {
                self.evict_child(short, ieee);
                let _ = outcome.dropped.push(short);
                log::info!(
                    "[NWK] Parent Announce: yielding unconfirmed child 0x{:04X}",
                    short.0
                );
            }
        }
        outcome
    }

    /// Drop children named in a Parent Announce Response.
    ///
    /// R22 §2.4.4.2.22 "Effect on Receipt" of `Parent_annce_rsp`: delete the
    /// neighbour table entry for each named Extended Address whose Device Type
    /// is ZigBee End Device (0x02); any other entry is left untouched. The
    /// responder is actively parenting these children, so this device (which
    /// announced them) relinquishes its stale records. Returns the evicted
    /// short addresses so the caller can drop coupled runtime state.
    pub fn remove_children_by_ieee(
        &mut self,
        ieees: &[IeeeAddress],
    ) -> heapless::Vec<ShortAddress, { neighbor::MAX_NEIGHBORS }> {
        let mut dropped = heapless::Vec::new();
        if !self.can_route() {
            return dropped;
        }
        for ieee in ieees {
            let short = match self.neighbors.find_by_ieee(ieee) {
                Some(entry)
                    if entry.relationship == neighbor::Relationship::Child
                        && entry.device_type == neighbor::NeighborDeviceType::EndDevice =>
                {
                    entry.network_address
                }
                _ => continue,
            };
            self.evict_child(short, ieee);
            let _ = dropped.push(short);
        }
        dropped
    }

    /// R22 §3.6.1.4.3.2 parent orphan procedure — resolve an orphan's extended
    /// address to the network address this device already holds for it.
    ///
    /// "The NLME shall first determine whether the orphaned device is its
    /// child. This is accomplished by comparing the extended address of the
    /// orphaned device with the addresses of its children, as recorded in its
    /// neighbor table. If a match is found … the NLME shall obtain the
    /// corresponding 16-bit network address and include it in its subsequent
    /// orphan response … If an address match is not found … the procedure
    /// shall be terminated without indication to the higher layer."
    ///
    /// The match is deliberately narrow:
    /// - only a joined router/coordinator answers at all;
    /// - only an **authenticated** [`Child`](neighbor::Relationship::Child) is
    ///   a child — a provisional
    ///   [`UnauthenticatedChild`](neighbor::Relationship::UnauthenticatedChild)
    ///   has not proven network-key possession and must complete association
    ///   instead of being realigned;
    /// - the stored short address must still be a usable unicast address that
    ///   is not this device's own.
    ///
    /// Everything else — including a child table entry restored from corrupt
    /// or foreign persistence, which never reaches the neighbour table — yields
    /// `None` and therefore no coordinator realignment.
    pub fn orphan_child_short(&self, orphan: &IeeeAddress) -> Option<ShortAddress> {
        if !self.can_route() || !self.joined {
            return None;
        }
        let entry = self.neighbors.find_by_ieee(orphan)?;
        if entry.relationship != neighbor::Relationship::Child {
            return None;
        }
        let short = entry.network_address;
        if !(0x0001..=0xFFF7).contains(&short.0) || short == self.nib.network_address {
            return None;
        }
        Some(short)
    }

    /// Order-independent fingerprint of this device's authenticated child
    /// table, covering exactly the fields the durable child store persists.
    ///
    /// The runtime compares this against the fingerprint of the last committed
    /// snapshot to decide whether a save is needed, which cannot miss a
    /// mutation the way instrumenting every admission/eviction/address-change
    /// call site could. `0` on a device with no children (and on any
    /// non-routing device), which is also the fingerprint of a stored empty
    /// table.
    pub fn child_table_fingerprint(&self) -> u32 {
        use neighbor::{ChildTxn, Relationship};

        let mut accumulator = 0u32;
        if !self.can_route() {
            return accumulator;
        }
        for entry in self.neighbors.iter().chain(self.neighbors.departed()) {
            // What `ChildTxn` adds to the record: its kind, and a value.
            let (short, txn) = match (entry.relationship, entry.txn()) {
                (_, ChildTxn::Left { short, .. }) => (short, (1, 0)),
                (Relationship::Child, ChildTxn::None) => (entry.network_address, (0, 0)),
                (Relationship::Child, ChildTxn::Move { new }) => {
                    (entry.network_address, (2, new.0))
                }
                (Relationship::Child, ChildTxn::Remove { attempts, .. }) => {
                    (entry.network_address, (3, u16::from(attempts)))
                }
                _ => continue,
            };
            // FNV-1a over the persisted fields, summed so the result does not
            // depend on neighbour table slot order.
            let mut hash = 0x811C_9DC5u32;
            let mut mix = |byte: u8| {
                hash ^= u32::from(byte);
                hash = hash.wrapping_mul(0x0100_0193);
            };
            for byte in entry.ieee_address {
                mix(byte);
            }
            for byte in short.0.to_le_bytes() {
                mix(byte);
            }
            mix(u8::from(entry.rx_on_when_idle));
            mix(u8::from(entry.security_capable));
            mix(u8::from(entry.is_router()));
            mix(entry.end_device_timeout);
            if txn.0 != 0 {
                mix(txn.0);
                for byte in txn.1.to_le_bytes() {
                    mix(byte);
                }
            }
            accumulator = accumulator.wrapping_add(hash);
        }
        accumulator
    }

    /// Queue one already-built NWK frame for a sleepy child and arm the MAC
    /// Frame Pending state atomically from the caller's perspective.
    pub fn enqueue_indirect_for_child(
        &mut self,
        child: ShortAddress,
        frame: &[u8],
    ) -> Result<(), NwkStatus> {
        self.enqueue_tagged_indirect_for_child(child, frame, IndirectFrameKind::Data)
            .map(|_| ())
    }

    pub(crate) fn enqueue_tagged_indirect_for_child(
        &mut self,
        child: ShortAddress,
        frame: &[u8],
        kind: IndirectFrameKind,
    ) -> Result<usize, NwkStatus> {
        let is_sleepy_child = self.neighbors.find_by_short(child).is_some_and(|entry| {
            !entry.rx_on_when_idle
                && matches!(
                    entry.relationship,
                    neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
                )
        });
        if !is_sleepy_child {
            return Err(NwkStatus::UnknownDevice);
        }
        let slot = self.queue_indirect(child, frame, kind)?;
        #[cfg(feature = "adaptive-indirect")]
        if let Some(hold) = self.sleepy_child_hold_secs(child) {
            self.indirect.set_ttl(slot, hold);
        }
        Ok(slot)
    }

    /// Queue `frame` until `child` polls and set the MAC's Frame Pending for
    /// it, or do neither. Returns the slot. If the radio's Frame Pending table
    /// is full, a device that is no child gives up its entry.
    #[inline(never)]
    pub(crate) fn queue_indirect(
        &mut self,
        child: ShortAddress,
        frame: &[u8],
        kind: IndirectFrameKind,
    ) -> Result<usize, NwkStatus> {
        let slot = self
            .indirect
            .enqueue_tagged_with_slot(child, frame, kind)
            .ok_or(NwkStatus::FrameNotBuffered)?;
        let address = MacAddress::Short(self.nib.pan_id, child);
        let armed = self.mac.set_indirect_data_pending(address, true);
        #[cfg(feature = "router")]
        let armed = armed.or_else(|_| {
            self.release_stray_polls(1);
            self.mac.set_indirect_data_pending(address, true)
        });
        if armed.is_err() {
            self.indirect.remove_slot(slot);
            return Err(NwkStatus::FrameNotBuffered);
        }
        Ok(slot)
    }

    /// Seconds a data frame for `child` stays queued (`adaptive-indirect`):
    /// up to the child's next expected poll, bounded by its End Device
    /// Timeout. `None` when `child` is not a sleepy child of this parent
    /// (its frames are sent directly).
    #[cfg(feature = "adaptive-indirect")]
    pub fn sleepy_child_hold_secs(&self, child: ShortAddress) -> Option<u8> {
        let entry = self.neighbors.find_by_short(child).filter(|entry| {
            !entry.rx_on_when_idle
                && matches!(
                    entry.relationship,
                    neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
                )
        })?;
        let timeout_secs =
            frames::ed_timeout_enum_to_seconds(entry.end_device_timeout).unwrap_or(10);
        Some(self.poll_estimates.hold_secs(child, timeout_secs))
    }

    /// Whether the sleepy `child` has stopped polling, as far as this parent
    /// can tell ([`poll_estimate::PollEstimates::is_silent`]).
    #[cfg(feature = "adaptive-indirect")]
    pub fn sleepy_child_is_silent(&self, child: ShortAddress) -> bool {
        self.poll_estimates
            .is_silent(child, self.mac.monotonic_micros())
    }

    /// The child and the APS counter of the frame it took with the poll just
    /// serviced, when that is an unfragmented, acknowledged APS unicast of this
    /// device and the child's radio acknowledged it. `None` for anything else:
    /// a frame relayed for another device, a NWK command, a frame that was only
    /// handed on ([`ChildPoll::handoff`]), a failed transmission.
    #[cfg(feature = "adaptive-indirect")]
    pub fn take_fetched_unicast(&mut self) -> Option<(ShortAddress, u8)> {
        self.fetched_unicast.take()
    }

    /// Whether an acknowledged APS unicast of this device with `counter` waits
    /// for the poll of a child.
    #[cfg(feature = "adaptive-indirect")]
    pub fn holds_unicast(&self, counter: u8) -> bool {
        self.indirect.has_aps_counter(counter)
    }

    /// Drop the copy of an acknowledged APS unicast that still waits for the
    /// poll of `child`: its transaction is over.
    #[cfg(feature = "adaptive-indirect")]
    pub fn drop_held_unicast(&mut self, child: ShortAddress, counter: u8) {
        if self.indirect.remove_aps_counter(child, counter) && !self.indirect.has_pending(child) {
            // Should it fail, the child polls once for nothing.
            let _ = self
                .mac
                .set_indirect_data_pending(MacAddress::Short(self.nib.pan_id, child), false);
        }
    }

    /// Service at most one queued transaction for one physical child poll.
    ///
    /// Extended-source Data Requests are left to the MAC's retained
    /// Association Response transaction. A failed data transmission leaves
    /// the NWK entry queued and Frame Pending armed for a fresh poll.
    /// Secured frames are refreshed under the active key and a fresh reserved
    /// counter on every attempt, including retries after a key switch.
    /// Security/persistence failures return `SecurityError` without dequeuing
    /// or transmitting; only ciphertext for this attempt survives the await.
    /// A poll acknowledged with Frame Pending = 0
    /// ([`ChildPoll::acked_without_frame_pending`]) gets no frame.
    pub async fn service_child_data_request(
        &mut self,
        poll: impl Into<ChildPoll>,
    ) -> Result<ChildPollOutcome, MacError> {
        let poll = poll.into();
        #[cfg(feature = "adaptive-indirect")]
        {
            self.fetched_unicast = None;
        }
        let ChildPoll {
            source,
            acked_without_frame_pending,
            ..
        } = poll;
        if matches!(source, MacAddress::Extended(_, _)) {
            return Ok(ChildPollOutcome::AssociationResponsePoll);
        }
        let MacAddress::Short(pan_id, child) = source else {
            return Ok(ChildPollOutcome::AssociationResponsePoll);
        };
        if pan_id != self.nib.pan_id {
            return Ok(ChildPollOutcome::UnknownChild);
        }
        let mut refreshed = [0u8; nlde::MAX_NWK_FRAME];
        let stray = self.known_child_short(&source).is_none() && !self.indirect.has_pending(child);
        let (kind, len) = if stray {
            #[cfg(feature = "router")]
            let leave = self.stray_poll_leave(child, &poll, &mut refreshed);
            #[cfg(not(feature = "router"))]
            let leave = None;
            let Some(len) = leave else {
                return Ok(ChildPollOutcome::UnknownChild);
            };
            (IndirectFrameKind::Leave, len)
        } else {
            if !poll.handoff {
                // R22 MAC Data Poll keepalive: a poll from a directly-attached
                // authenticated end-device child refreshes its End Device Timeout
                // deadline, whether or not any indirect data is waiting. Advertised
                // to the child through `PARENT_INFO_MAC_DATA_POLL_KEEPALIVE`.
                self.refresh_child_keepalive_by_short(child);
                #[cfg(feature = "adaptive-indirect")]
                self.poll_estimates
                    .note_poll(child, self.mac.monotonic_micros());
                crate::host_events::host_event!(
                    self.host_note_poll(&source, poll.ack_frame_pending)
                );
            }
            // The ACK to this poll said "no data" (the frame was queued after
            // the hardware acknowledged it), so the child has turned its
            // receiver off: a frame sent now is acknowledged by its radio and
            // dropped by its stack. It stays queued, Frame Pending armed, for
            // the next poll.
            if acked_without_frame_pending {
                return Ok(ChildPollOutcome::NoData);
            }
            let Some(frame) = self.indirect.peek(child) else {
                self.mac.set_indirect_data_pending(source, false)?;
                return Ok(ChildPollOutcome::NoData);
            };
            let len = self
                .refresh_indirect_frame(frame.as_slice(), &mut refreshed)
                .map_err(|error| {
                    log::warn!("[NWK] Cannot refresh indirect security: {:?}", error);
                    MacError::SecurityError
                })?;
            (frame.kind(), len)
        };
        let more_pending = self.indirect.pending_count(child) > 1;

        let result = self
            .mac
            .mcps_indirect_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: source,
                payload: &refreshed[..len],
                msdu_handle: self.nib.next_seq(),
                tx_options: TxOptions {
                    ack_tx: true,
                    frame_pending: more_pending,
                    indirect: true,
                    ..Default::default()
                },
            })
            .await;
        if let Err(error) = result {
            let _ = self.mac.set_indirect_data_pending(source, true);
            return Err(error);
        }

        #[cfg(feature = "router")]
        if stray {
            self.stray_polls.leave_sent(child);
        }
        #[cfg(feature = "adaptive-indirect")]
        if !poll.handoff {
            let counter = self.indirect.next_aps_counter(child);
            self.fetched_unicast = counter.map(|counter| (child, counter));
        }
        let remaining_pending = self.indirect.complete_one(child).unwrap_or(false);
        debug_assert_eq!(remaining_pending, more_pending);
        self.mac
            .set_indirect_data_pending(source, remaining_pending)?;
        #[cfg(feature = "router")]
        if stray {
            self.stray_polls.set_armed(child, false);
        }
        Ok(ChildPollOutcome::Delivered {
            child,
            more_pending: remaining_pending,
            kind,
        })
    }

    /// Assign a short address to a new child device using stochastic
    /// addressing (R22 §3.6.1.7): a random value in `0x0001..=0xFFF7`.
    ///
    /// The draw uses the NWK timing mixer
    /// ([`routing::routing_random_sample`]) seeded with the microsecond
    /// arrival time of the request, the child's IEEE address and a draw
    /// counter. Stochastic addressing needs addresses that do not repeat or
    /// run sequentially across rejoins and reboots, not secrecy — collisions
    /// are still detected and resolved by R22 §3.6.1.9 — so, as for routing
    /// jitter, this avoids linking a platform entropy harvester and DRBG
    /// (software AES on TLSR8258) into router images.
    ///
    /// Draws that collide with an address this device already knows to be in
    /// use — its own, its parent's, any neighbor's, an address-map entry for
    /// another device, or a routed destination — are rejected. After a
    /// bounded number of draws the last candidate is returned and the
    /// caller's own neighbor-table check decides.
    pub fn assign_child_address(&mut self, child_ieee: &IeeeAddress) -> ShortAddress {
        let ieee_mix = child_ieee.iter().fold(0u32, |acc, &b| {
            acc.rotate_left(5) ^ u32::from(b).wrapping_mul(0x9E37_79B9)
        });
        let mut candidate = ShortAddress(0x0001);
        for _ in 0..16 {
            let mixed = routing::routing_random_sample(
                self.mac.monotonic_micros()
                    ^ ieee_mix
                    ^ u32::from(self.next_child_addr_offset).wrapping_mul(0x85EB_CA6B),
            );
            let sample = (mixed ^ (mixed >> 16)) as u16;
            self.next_child_addr_offset = self.next_child_addr_offset.wrapping_add(1);
            candidate = ShortAddress(sample % 0xFFF7 + 1);
            if !self.child_address_in_use(candidate, child_ieee) {
                break;
            }
        }
        candidate
    }

    /// Whether the child `ieee` must not have `address`: this device or
    /// another one has a claim on it. The one rule for every address a child
    /// asks for, keeps, is given or polls from.
    pub(crate) fn child_address_claimed(&self, address: ShortAddress, ieee: &IeeeAddress) -> bool {
        address == self.nib.network_address || self.neighbors.address_spoken_for(address, ieee)
    }

    /// Whether `ieee` cannot get `address`: it is claimed, or the answer to
    /// the rejoin of a device that polls from there, but got another address,
    /// is still waiting.
    pub fn child_address_taken(&self, address: ShortAddress, ieee: &IeeeAddress) -> bool {
        self.child_address_claimed(address, ieee)
            || (self.indirect.has_pending(address)
                && self.neighbors.find_by_short(address).is_none())
    }

    /// Whether `address` is known to belong to a device other than `ieee`.
    fn child_address_in_use(&self, address: ShortAddress, ieee: &IeeeAddress) -> bool {
        address == self.nib.network_address
            || address == self.nib.parent_address
            || self.child_address_taken(address, ieee)
            || self
                .address_map
                .ieee_of(address)
                .is_some_and(|owner| owner != *ieee)
            || self.routing.next_hop(address).is_some()
    }

    /// Handle a child association request (called by the runtime when MAC
    /// delivers an association indication from a joining device).
    ///
    /// Returns the assigned short address on success.
    pub fn handle_child_association(
        &mut self,
        child_ieee: IeeeAddress,
        capability_info: u8,
    ) -> Result<ShortAddress, NwkStatus> {
        if !self.joined {
            return Err(NwkStatus::InvalidRequest);
        }
        if self.device_type == DeviceType::EndDevice {
            return Err(NwkStatus::InvalidRequest);
        }
        if !self.nib.permit_joining {
            return Err(NwkStatus::NotPermitted);
        }
        // The Association Response needs a Frame Pending entry of its own.
        #[cfg(feature = "router")]
        self.release_stray_polls(usize::MAX);

        let capability_info = CapabilityInfo::from_byte(capability_info);
        if !capability_info.allocate_address
            || (capability_info.device_type_ffd && !capability_info.rx_on_when_idle)
        {
            return Err(NwkStatus::NotPermitted);
        }

        let existing_neighbor = self
            .neighbors
            .find_by_ieee(&child_ieee)
            .map(|entry| (entry.network_address, entry.relationship));
        if existing_neighbor
            .is_some_and(|(_, relationship)| relationship == neighbor::Relationship::Parent)
        {
            return Err(NwkStatus::NotPermitted);
        }

        let capacity = if existing_neighbor.is_some() {
            let mut routers = 0usize;
            let mut end_devices = 0usize;
            for child in self.neighbors.children() {
                if Some(child.network_address) == existing_neighbor.map(|entry| entry.0) {
                    continue;
                }
                match child.device_type {
                    neighbor::NeighborDeviceType::Router => routers += 1,
                    neighbor::NeighborDeviceType::EndDevice => end_devices += 1,
                    _ => {}
                }
            }
            let total_capacity = routers + end_devices < usize::from(self.nib.max_children);
            ChildCapacity {
                router: total_capacity
                    && self.nib.depth < self.nib.max_depth
                    && routers < usize::from(self.nib.max_routers),
                end_device: total_capacity,
            }
        } else {
            self.child_capacity()
        };
        if (capability_info.device_type_ffd && !capacity.router)
            || (!capability_info.device_type_ffd && !capacity.end_device)
        {
            return Err(NwkStatus::NeighborTableFull);
        }

        // Determine child type from capability info.
        let is_ffd = capability_info.device_type_ffd;
        let rx_on = capability_info.rx_on_when_idle;
        let dev_type = if is_ffd {
            neighbor::NeighborDeviceType::Router
        } else {
            neighbor::NeighborDeviceType::EndDevice
        };

        // A device that pairs again is a new one: a removal of its former
        // membership ends, as in the Trust Center, and it gets another
        // address, so that nothing on its way to the former one (a Mgmt_Leave
        // repeated by the APS, say) reaches it. Only the repeated request of a
        // join that is not finished gets the same address again.
        let mut same_join = false;
        if let Some(entry) = self.neighbors.find_by_ieee_mut(&child_ieee) {
            let removal = matches!(entry.txn(), neighbor::ChildTxn::Remove { .. });
            if removal {
                entry.set_txn(neighbor::ChildTxn::None);
            }
            same_join =
                !removal && entry.relationship == neighbor::Relationship::UnauthenticatedChild;
        }
        let assigned_addr = if let Some((address, _)) = existing_neighbor
            && same_join
            && (0x0001..=0xFFF7).contains(&address.0)
            && !self.child_address_taken(address, &child_ieee)
        {
            address
        } else {
            let mut assigned_addr = None;
            for _ in 0..=neighbor::MAX_NEIGHBORS {
                let candidate = self.assign_child_address(&child_ieee);
                let former = existing_neighbor.is_some_and(|(address, _)| address == candidate);
                if !former && !self.child_address_taken(candidate, &child_ieee) {
                    assigned_addr = Some(candidate);
                    break;
                }
            }
            assigned_addr.ok_or(NwkStatus::NeighborTableFull)?
        };

        // Add to neighbor table as child
        let entry = neighbor::NeighborEntry {
            ieee_address: child_ieee,
            network_address: assigned_addr,
            device_type: dev_type,
            rx_on_when_idle: rx_on,
            security_capable: capability_info.security_capable,
            relationship: neighbor::Relationship::UnauthenticatedChild,
            lqi: 0xFF,
            // R22 §3.6.1.5: the outgoing cost is the neighbor's own
            // measurement and stays unknown until a Link Status naming
            // this device arrives (§3.6.3.4.2).
            incoming_cost: neighbor::link_cost_from_lqi(0xFF),
            outgoing_cost: 0,
            link_status_age: 0,
            depth: self.nib.depth + 1,
            permit_joining: false,
            age: 0,
            // A fresh associating child starts at the R22 default timeout and
            // is aged by the provisional-child timer until it authenticates;
            // the End Device Timeout deadline is armed at authorization.
            end_device_timeout: frames::ED_TIMEOUT_ENUM_DEFAULT,
            keepalive_remaining_secs: 0,
            keepalive_confirmed: false,
            #[cfg(feature = "router")]
            parent_annce_pending: false,
            #[cfg(feature = "router")]
            awaiting_link_status: dev_type == neighbor::NeighborDeviceType::Router,
            #[cfg(feature = "router")]
            route_recorded: false,
            #[cfg(feature = "router")]
            child_txn: neighbor::ChildTxn::None,
            active: true,
        };

        self.neighbors
            .add_or_update(entry)
            .map_err(|_| NwkStatus::NeighborTableFull)?;
        self.security.clear_frame_counters_for_source(&child_ieee);
        if let Some((previous_address, _)) = existing_neighbor {
            self.indirect.remove_all(previous_address);
            self.routing.remove(previous_address);
            let _ = self.mac.set_indirect_data_pending(
                MacAddress::Short(self.nib.pan_id, previous_address),
                false,
            );
        }

        log::info!(
            "[NWK] Child associated: IEEE={:02X?} → addr=0x{:04X} type={:?}",
            &child_ieee[..4],
            assigned_addr.0,
            dev_type,
        );

        Ok(assigned_addr)
    }

    /// Admit a device that sent a NWK Rejoin Request.
    ///
    /// A secured rejoin is authorized by successful NWK authentication.
    /// An unsecured Trust Center rejoin remains provisional until the child
    /// receives the current network key and sends a secured frame.
    pub fn handle_child_rejoin(
        &mut self,
        requested_address: ShortAddress,
        child_ieee: IeeeAddress,
        capability_info: u8,
        secured: bool,
    ) -> Result<ShortAddress, NwkStatus> {
        if !self.can_route() {
            return Err(NwkStatus::InvalidRequest);
        }

        let capability_info = CapabilityInfo::from_byte(capability_info);
        if capability_info.device_type_ffd && !capability_info.rx_on_when_idle {
            return Err(NwkStatus::NotPermitted);
        }
        let requested_type = if capability_info.device_type_ffd {
            neighbor::NeighborDeviceType::Router
        } else {
            neighbor::NeighborDeviceType::EndDevice
        };

        // The address of a departure not reported yet: the journal has it for
        // this device until it is here for good.
        let previous = self
            .neighbors
            .departed()
            .find(|entry| entry.ieee_address == child_ieee)
            .and_then(|entry| match entry.txn() {
                neighbor::ChildTxn::Left { short, .. } => Some(short),
                _ => None,
            });
        // A router that comes (back) to this parent from the neighborhood
        // cannot keep an address that is spoken for here.
        if let Some(existing) = self.neighbors.find_by_ieee(&child_ieee).filter(|entry| {
            entry.relationship != neighbor::Relationship::Sibling
                || (previous.is_none()
                    && !self.child_address_taken(entry.network_address, &child_ieee))
        }) {
            let existing_address = existing.network_address;
            let existing_type = existing.device_type;
            let existing_relationship = existing.relationship;
            if !matches!(
                existing_relationship,
                neighbor::Relationship::Child
                    | neighbor::Relationship::UnauthenticatedChild
                    | neighbor::Relationship::Sibling
            ) {
                return Err(NwkStatus::NotPermitted);
            }
            let was_child = matches!(
                existing_relationship,
                neighbor::Relationship::Child | neighbor::Relationship::UnauthenticatedChild
            );
            if (!was_child || existing_type != requested_type)
                && !secured
                && !self.nib.permit_joining
            {
                return Err(NwkStatus::NotPermitted);
            }

            let mut routers = 0usize;
            let mut end_devices = 0usize;
            for child in self.neighbors.children() {
                if child.network_address == existing_address {
                    continue;
                }
                match child.device_type {
                    neighbor::NeighborDeviceType::Router => routers += 1,
                    neighbor::NeighborDeviceType::EndDevice => end_devices += 1,
                    _ => {}
                }
            }
            if routers + end_devices >= usize::from(self.nib.max_children)
                || (requested_type == neighbor::NeighborDeviceType::Router
                    && (self.nib.depth >= self.nib.max_depth
                        || routers >= usize::from(self.nib.max_routers)))
            {
                return Err(NwkStatus::NeighborTableFull);
            }

            {
                let entry = self
                    .neighbors
                    .find_by_ieee_mut(&child_ieee)
                    .expect("the child entry still exists");
                entry.device_type = requested_type;
                entry.rx_on_when_idle = capability_info.rx_on_when_idle;
                entry.security_capable = capability_info.security_capable;
                if secured {
                    entry.relationship = neighbor::Relationship::Child;
                } else {
                    entry.relationship = neighbor::Relationship::UnauthenticatedChild;
                }
                entry.age = 0;
                // Its sequence numbers may start anew.
                entry.link_status_age = 0;
                // A secured rejoin re-authenticates the child, so its R22 End
                // Device Timeout deadline is armed afresh here. A provisional
                // (unsecured) rejoin waits for network-key proof, exactly like
                // a first association.
                if secured && requested_type == neighbor::NeighborDeviceType::EndDevice {
                    entry.refresh_end_device_timeout();
                }
                entry.keepalive_confirmed = secured;
            }
            // It is told its old address now, and does not have to poll there.
            let _ = self
                .cancel_pending_indirect_kind(existing_address, IndirectFrameKind::AddressChange);
            self.mark_child_countdowns();
            if !secured {
                self.security.clear_frame_counters_for_source(&child_ieee);
                self.indirect.remove_all(existing_address);
                self.routing.remove(existing_address);
                let _ = self.mac.set_indirect_data_pending(
                    MacAddress::Short(self.nib.pan_id, existing_address),
                    false,
                );
            }
            return Ok(existing_address);
        }

        // A known child may perform a Trust Center rejoin while joining is
        // closed. A new unsecured device is admitted only while permit joining
        // is active; the Trust Center still makes the authorization decision.
        if !secured && !self.nib.permit_joining {
            return Err(NwkStatus::NotPermitted);
        }

        let capacity = self.child_capacity();
        if (capability_info.device_type_ffd && !capacity.router)
            || (!capability_info.device_type_ffd && !capacity.end_device)
        {
            return Err(NwkStatus::NeighborTableFull);
        }

        let requested_address = previous.unwrap_or(requested_address);
        let requested_is_usable = (0x0001..=0xFFF7).contains(&requested_address.0)
            && !self.child_address_taken(requested_address, &child_ieee);
        let assigned_address = if requested_is_usable {
            requested_address
        } else {
            let mut assigned = None;
            for _ in 0..=neighbor::MAX_NEIGHBORS {
                let candidate = self.assign_child_address(&child_ieee);
                if !self.child_address_taken(candidate, &child_ieee) {
                    assigned = Some(candidate);
                    break;
                }
            }
            assigned.ok_or(NwkStatus::NeighborTableFull)?
        };

        let mut entry = neighbor::NeighborEntry {
            ieee_address: child_ieee,
            network_address: assigned_address,
            device_type: requested_type,
            rx_on_when_idle: capability_info.rx_on_when_idle,
            security_capable: capability_info.security_capable,
            relationship: if secured {
                neighbor::Relationship::Child
            } else {
                neighbor::Relationship::UnauthenticatedChild
            },
            lqi: 0xFF,
            // R22 §3.6.1.5: the outgoing cost is the neighbor's own
            // measurement and stays unknown until a Link Status naming
            // this device arrives (§3.6.3.4.2).
            incoming_cost: neighbor::link_cost_from_lqi(0xFF),
            outgoing_cost: 0,
            link_status_age: 0,
            depth: self.nib.depth.saturating_add(1),
            permit_joining: false,
            age: 0,
            end_device_timeout: frames::ED_TIMEOUT_ENUM_DEFAULT,
            keepalive_remaining_secs: 0,
            // A secured rejoin is a live admission; a provisional (unsecured)
            // one is not confirmed until it proves the network key.
            keepalive_confirmed: secured,
            #[cfg(feature = "router")]
            parent_annce_pending: false,
            #[cfg(feature = "router")]
            awaiting_link_status: requested_type == neighbor::NeighborDeviceType::Router,
            #[cfg(feature = "router")]
            route_recorded: false,
            #[cfg(feature = "router")]
            child_txn: neighbor::ChildTxn::None,
            active: true,
        };
        // A secured rejoin authenticates the child immediately, so arm its R22
        // End Device Timeout deadline now. An unsecured rejoin stays
        // provisional and is armed only once it proves the network key.
        if secured && requested_type == neighbor::NeighborDeviceType::EndDevice {
            entry.refresh_end_device_timeout();
            self.mark_child_countdowns();
        }
        self.neighbors
            .add_or_update(entry)
            .map_err(|_| NwkStatus::NeighborTableFull)?;
        if !secured {
            self.security.clear_frame_counters_for_source(&child_ieee);
        }
        Ok(assigned_address)
    }
}

/// Coordinator NCP table sizes (`ncp-capacity`, ZRHP spec 8.2/8.9).
#[cfg(all(test, feature = "ncp-capacity", not(feature = "ncp-capacity-compact")))]
mod ncp_capacity_tests {
    use super::*;
    use crate::neighbor::{NeighborEntry, NeighborTable, Relationship};

    #[test]
    fn tables_have_the_coordinator_ncp_capacities() {
        assert_eq!(neighbor::MAX_NEIGHBORS, 96);
        assert_eq!(address_map::MAX_ADDRESS_MAP_ENTRIES, 512);
        assert_eq!(routing::MAX_SOURCE_ROUTES, 128);
        assert_eq!(indirect::MAX_INDIRECT, 16);
        assert_eq!(security::MAX_FRAME_COUNTER_ENTRIES, 128);
        // 64 children plus room for router neighbors; every neighbor (and a
        // margin) has an NWK replay floor that is never displaced.
        assert_eq!(nib::Nib::new().max_children, 64);
        const { assert!(neighbor::MAX_NEIGHBORS >= 64 + 32) };
        const { assert!(security::MAX_FRAME_COUNTER_ENTRIES > neighbor::MAX_NEIGHBORS) };
    }

    #[test]
    fn the_neighbor_table_holds_64_children_and_32_routers() {
        let mut table = NeighborTable::new();
        for index in 0..neighbor::MAX_NEIGHBORS as u16 {
            let [lo, hi] = index.to_le_bytes();
            let mut entry = NeighborEntry::new_from_annce(
                ShortAddress(0x1000 + index),
                [lo, hi, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5],
            );
            entry.relationship = if index < 64 {
                Relationship::Child
            } else {
                Relationship::Sibling
            };
            assert!(table.add_or_update(entry).is_ok(), "slot {index}");
        }
        assert_eq!(table.len(), neighbor::MAX_NEIGHBORS);
        assert_eq!(table.children().count(), 64);
        assert!(table.find_by_short(ShortAddress(0x1000 + 95)).is_some());
    }

    #[test]
    fn the_source_route_cache_keeps_128_destinations() {
        let mut table = routing::SourceRouteTable::new();
        for index in 0..routing::MAX_SOURCE_ROUTES as u16 {
            table.insert(ShortAddress(0x2000 + index), &[ShortAddress(index + 1)]);
        }
        for index in 0..routing::MAX_SOURCE_ROUTES as u16 {
            assert_eq!(
                table.lookup(ShortAddress(0x2000 + index)),
                Some(&[ShortAddress(index + 1)][..])
            );
        }
    }

    #[test]
    fn the_indirect_queue_buffers_16_frames() {
        let mut queue = indirect::IndirectQueue::new();
        for index in 0..indirect::MAX_INDIRECT as u16 {
            assert!(queue.enqueue(ShortAddress(0x3000 + index), &[0x41, 0x88]));
        }
        assert!(!queue.enqueue(ShortAddress(0x4000), &[0x41, 0x88]));
    }
}

/// Table capacity selection: `ncp` with the `ncp-capacity` feature (the
/// coordinator NCP, ZRHP spec 8.2/8.9), otherwise `default`. Only evaluated
/// in constant contexts.
pub(crate) const fn ncp_capacity(default: usize, ncp: usize) -> usize {
    if cfg!(feature = "ncp-capacity") {
        ncp
    } else {
        default
    }
}

/// Device departures for a network co-processor host (declared last: keeps
/// the line numbers above, which panic locations embed, unchanged).
pub mod host_events;

/// Polls of devices that are not this parent's children (declared last, as
/// above).
#[cfg(feature = "router")]
mod stray_poll;

/// Three-tier table capacity: `default`, `ncp` with `ncp-capacity`, and
/// `compact` with `ncp-capacity-compact` (a coordinator NCP on a part with
/// less RAM, e.g. the CC2652P7's 144 KiB). Only evaluated in constant
/// contexts (declared last: keeps the line numbers above unchanged).
pub(crate) const fn ncp_capacity_tier(default: usize, ncp: usize, compact: usize) -> usize {
    if cfg!(feature = "ncp-capacity-compact") {
        compact
    } else {
        ncp_capacity(default, ncp)
    }
}

/// Compact coordinator NCP table sizes (`ncp-capacity-compact`).
#[cfg(all(test, feature = "ncp-capacity-compact"))]
mod ncp_capacity_compact_tests {
    use super::*;
    use crate::neighbor::{NeighborEntry, NeighborTable, Relationship};

    #[test]
    fn tables_have_the_compact_capacities() {
        assert_eq!(neighbor::MAX_NEIGHBORS, 64);
        assert_eq!(address_map::MAX_ADDRESS_MAP_ENTRIES, 256);
        assert_eq!(routing::MAX_SOURCE_ROUTES, 64);
        assert_eq!(indirect::MAX_INDIRECT, 16);
        assert_eq!(security::MAX_FRAME_COUNTER_ENTRIES, 96);
        // 32 children plus 32 router neighbors; every neighbor (and a
        // margin) has an NWK replay floor that is never displaced.
        assert_eq!(nib::Nib::new().max_children, 32);
        const { assert!(neighbor::MAX_NEIGHBORS >= 32 + 32) };
        const { assert!(security::MAX_FRAME_COUNTER_ENTRIES > neighbor::MAX_NEIGHBORS) };
    }

    #[test]
    fn the_neighbor_table_holds_32_children_and_32_routers() {
        let mut table = NeighborTable::new();
        for index in 0..neighbor::MAX_NEIGHBORS as u16 {
            let [lo, hi] = index.to_le_bytes();
            let mut entry = NeighborEntry::new_from_annce(
                ShortAddress(0x1000 + index),
                [lo, hi, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5],
            );
            entry.relationship = if index < 32 {
                Relationship::Child
            } else {
                Relationship::Sibling
            };
            assert!(table.add_or_update(entry).is_ok(), "slot {index}");
        }
        assert_eq!(table.len(), neighbor::MAX_NEIGHBORS);
        assert_eq!(table.children().count(), 32);
    }
}

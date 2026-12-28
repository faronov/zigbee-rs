//! NLDE — NWK Layer Data Entity.
//!
//! Handles sending and receiving NWK data frames via the MAC layer.
//! - NLDE-DATA.request: send NWK data to a destination
//! - NLDE-DATA.indication: receive NWK data from the network
//! - Frame relay for routers/coordinators
//!
//! This file keeps the indication types and the source-route helpers; the
//! `impl NwkLayer` items are split by concern into child modules that
//! `use super::*`, so names resolve exactly as here:
//!
//! | Module | Concern |
//! |---|---|
//! | `data_request` | NLDE-DATA.request, direct/indirect delivery, parent responses |
//! | `receive` | parsing, replay admission/commit, authentication, local delivery |
//! | `relay` | unicast relay, source routes, route records, relay failures |
//! | `broadcast` | broadcast transaction table and rebroadcasts |
//! | `next_hop` | next-hop selection and link failures |
//! | `commands` | NWK command dispatch, Leave/Rejoin/ED Timeout, conflicts |
//! | `route_commands` | Route Request/Reply/Record, Link Status, Network Status |

use crate::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
use crate::{DeviceType, IndirectFrameKind, NwkLayer, NwkStatus, RejoinResponseDelivery};
use zigbee_mac::{AddressMode, MacDriver, McpsDataRequest, TxOptions};
use zigbee_types::*;

mod broadcast;
mod commands;
mod data_request;
mod next_hop;
mod receive;
mod relay;
mod route_commands;

/// NWK data indication — received NWK-level data.
#[derive(Debug)]
pub struct NldeDataIndication<'a> {
    pub dst_addr: ShortAddress,
    pub src_addr: ShortAddress,
    pub payload: &'a [u8],
    pub lqi: u8,
    pub security_use: bool,
    /// Auxiliary security header source: the device that applied NWK
    /// security, i.e. the **last hop** of a relayed frame.
    pub security_source: Option<IeeeAddress>,
    /// NWK header extended source (R22 §3.3.1.6): the end-to-end
    /// originator's IEEE address, present only when the frame control's
    /// extended-source bit was set.
    pub src_ieee: Option<IeeeAddress>,
}

/// Owned NWK data indication — for decrypted frames where payload is owned.
#[derive(Debug)]
pub struct NldeDataIndicationOwned {
    pub dst_addr: ShortAddress,
    pub src_addr: ShortAddress,
    pub payload: heapless::Vec<u8, 128>,
    pub lqi: u8,
    pub security_use: bool,
    /// Auxiliary security header source: the device that applied NWK
    /// security, i.e. the **last hop** of a relayed frame.
    pub security_source: Option<IeeeAddress>,
    /// NWK header extended source (R22 §3.3.1.6): the end-to-end
    /// originator's IEEE address, present only when the frame control's
    /// extended-source bit was set.
    pub src_ieee: Option<IeeeAddress>,
}

/// Result of processing an incoming NWK frame.
///
/// NWK commands never appear here: they are handled inside the NWK layer, and
/// the few that additionally change this device's network lifecycle are
/// reported out of band through
/// [`NwkLayer::take_command_outcome`](crate::NwkLayer::take_command_outcome).
#[derive(Debug)]
pub enum NwkIndication<'a> {
    /// Unsecured frame — payload borrows from MAC buffer
    Borrowed(NldeDataIndication<'a>),
    /// Decrypted frame — payload is owned
    Owned(NldeDataIndicationOwned),
}

/// NWK command outcomes that the layer above must act on.
///
/// The NWK layer applies the network-level effect itself (clearing the joined
/// flag, dropping the neighbour); the caller owns the policy that follows,
/// such as scheduling a secured rejoin or clearing persisted credentials.
///
/// Retrieved with
/// [`NwkLayer::take_command_outcome`](crate::NwkLayer::take_command_outcome)
/// immediately after `process_incoming_nwk_frame`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NwkCommandOutcome {
    /// An authorized Leave *request* was addressed to this device.
    LeaveRequested {
        /// Sender of the Leave command: our parent or, for a router, the
        /// coordinator (enforced on RX).
        src: ShortAddress,
        /// Rejoin bit: the device is expected to rejoin the same network.
        rejoin: bool,
        /// Remove-children bit from the Leave command.
        remove_children: bool,
    },
    /// Our parent announced that it is leaving the network, so connectivity
    /// must be re-established. Reported to an end device, and to a router
    /// only when the parent also removed its children; any other router
    /// stays joined.
    ParentLeft {
        /// Address of the parent that announced the leave.
        src: ShortAddress,
    },
    /// A directly attached child announced that it left the network.
    #[cfg(feature = "router")]
    DeviceLeft {
        /// Former short address of the child.
        src: ShortAddress,
        /// Durable child identity removed from the neighbor table.
        ieee: IeeeAddress,
    },
    /// A locally addressed Rejoin Request needs an asynchronous response and
    /// Trust Center notification from the runtime.
    #[cfg(feature = "router")]
    ChildRejoinRequest {
        src: ShortAddress,
        ieee: IeeeAddress,
        capability_info: u8,
        secured: bool,
    },
    /// A directly-attached authenticated child sent an End Device Timeout
    /// Request (0x0B). The runtime must apply the timeout policy and transmit
    /// the End Device Timeout Response (0x0C), which may be delivered
    /// indirectly to a sleepy child. The NWK layer has already checked that
    /// `src`/`ieee` name an authenticated child of this parent and that the
    /// frame was addressed to and authenticated for this device.
    #[cfg(feature = "router")]
    EndDeviceTimeoutRequest {
        /// Short address of the requesting child (validated as our child).
        src: ShortAddress,
        /// Authenticated IEEE identity of the requesting child.
        ieee: IeeeAddress,
        /// Requested Timeout Enumeration (already parsed to 0..=14).
        requested_timeout: u8,
    },
    /// The parent of this end device has given it a new short address
    /// (an unsolicited Rejoin Response, R22 §3.6.1.9.3). It is not used yet:
    /// see [`NwkLayer::set_local_address`](crate::NwkLayer::set_local_address).
    NewAddress { address: ShortAddress },
    /// An address conflict was detected on *this* device's own short address
    /// (R22 §3.6.1.9.2). The NWK layer has already informed the network where
    /// R22 requires it; the runtime owns the resolution, which either rejoins
    /// or applies a new locally chosen address with
    /// [`NwkLayer::assign_new_local_address`](crate::NwkLayer::assign_new_local_address)
    /// followed by persistence and a `Device_annce`.
    AddressConflict {
        /// The address that is in conflict — still this device's address until
        /// the resolution runs.
        previous: ShortAddress,
        /// How R22 §3.6.1.9.3 requires this device to obtain a new address.
        resolution: crate::conflict::AddressConflictResolution,
    },
    /// An address conflict was detected on the address of an end-device child
    /// of this device (R22 §3.6.1.9.3). The parent must pick a new address for
    /// the child and inform it with an unsolicited Rejoin Response.
    #[cfg(feature = "router")]
    ChildAddressConflict {
        /// The child's current (conflicting) short address.
        child: ShortAddress,
        /// The child's IEEE address, which does not change.
        ieee: IeeeAddress,
    },
}

/// Journal that must precede completion of a deferred NWK replay floor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NwkLifecyclePersistence {
    /// The security snapshot owns the mutation, including receive-side
    /// activation of a staged newer network key.
    SecurityState,
    /// The parent-owned durable child table owns the mutation. Any concurrent
    /// network-key activation still requires the security snapshot first.
    ChildState,
    /// A locally delivered APS frame is waiting for upper-layer routing to
    /// determine whether it is an ordinary frame or a lifecycle mutation.
    LocalData,
}

#[cfg(feature = "router")]
#[derive(Debug, Clone)]
pub(crate) struct PendingLifecycleRelay {
    pub(crate) header: NwkHeader,
    pub(crate) payload: heapless::Vec<u8, MAX_NWK_FRAME>,
    pub(crate) previous_hop: ShortAddress,
}

struct AuthenticatedNwkPayload {
    payload: heapless::Vec<u8, MAX_NWK_FRAME>,
    security_source: IeeeAddress,
    replay: crate::security::NwkReplayCounter,
}

/// NWK data confirm — result of NLDE-DATA.request.
#[derive(Debug)]
pub struct NldeDataConfirm {
    pub status: NwkStatus,
    pub nsdu_handle: u8,
}

/// Largest serialized NWK frame this stack builds, relays or accepts.
///
/// Bounds every heap-free frame buffer on the transmit and relay paths.
pub(crate) const MAX_NWK_FRAME: usize = 128;

/// Whether the MAC could not even send because the channel stayed busy. That
/// is no evidence against the next hop: its routes stay.
#[cfg(feature = "router")]
fn channel_busy<T>(result: &Result<T, zigbee_mac::MacError>) -> bool {
    matches!(result, Err(zigbee_mac::MacError::ChannelAccessFailure))
}

/// Largest NWK frame a MAC data frame carries: `aMaxPhyPacketSize` (127)
/// less a 9-byte header with short addresses and PAN ID compression and the
/// 2-byte FCS.
#[cfg(feature = "concentrator")]
const MAX_NWK_FRAME_ON_AIR: usize = 116;

/// NWK header without IEEE addresses, multicast control or source route.
#[cfg(feature = "concentrator")]
const NWK_BASE_HEADER_LEN: usize = 8;

/// MIC of ENC-MIC-32, the Zigbee NWK security level.
#[cfg(feature = "concentrator")]
const NWK_MIC_LEN: usize = 4;

/// Largest CCM* additional authenticated data block (NWK header || aux header).
///
/// A NWK header is at most 8 fixed bytes + two IEEE addresses + the multicast
/// control byte + a 16-relay source-route subframe (59 bytes), followed by the
/// 14-byte security auxiliary header. Sizing this buffer any smaller would
/// silently truncate the AAD of a source-routed frame and fail every MIC.
const MAX_NWK_AAD: usize = 80;

/// NWK payload of a received frame, after authentication.
///
/// Secured frames own their decrypted plaintext; unsecured frames borrow the
/// MAC buffer. Both are handed to the relay path and to local delivery as a
/// plain slice, so a secured frame is authenticated exactly once no matter how
/// many of those consumers run.
enum NwkPayload<'a> {
    Plain(&'a [u8]),
    Decrypted {
        payload: heapless::Vec<u8, MAX_NWK_FRAME>,
        security_source: IeeeAddress,
    },
}

impl NwkPayload<'_> {
    fn as_slice(&self) -> &[u8] {
        match self {
            Self::Plain(payload) => payload,
            Self::Decrypted { payload, .. } => payload.as_slice(),
        }
    }

    fn security_source(&self) -> Option<IeeeAddress> {
        match self {
            Self::Plain(_) => None,
            Self::Decrypted {
                security_source, ..
            } => Some(*security_source),
        }
    }
}

/// Whether `addr` is one of the NWK broadcast addresses this stack supports.
///
/// Zigbee PRO R22 3.6.5 defines exactly four broadcast destinations:
///
/// - `0xFFFF` — all devices,
/// - `0xFFFD` — all devices with the receiver on when idle,
/// - `0xFFFC` — all routers and the coordinator,
/// - `0xFFFB` — low-power routers.
///
/// `0xFFF8`–`0xFFFA` are reserved and `0xFFFE` is unassigned. Classifying the
/// whole `0xFFF8..=0xFFFF` range as broadcast — as this stack used to — hands
/// those undefined destinations to the upper layer, records them in the
/// broadcast transaction record (where they suppress a genuine broadcast that
/// shares a source and sequence number) and re-emits them as MAC broadcasts on
/// this device's behalf. Every broadcast decision therefore goes through this
/// one predicate.
pub(crate) const fn is_nwk_broadcast(addr: ShortAddress) -> bool {
    matches!(addr.0, 0xFFFF | 0xFFFD | 0xFFFC | 0xFFFB)
}

/// Whether `addr` can name an individual device.
///
/// `0x0000..=0xFFF7` is the unicast address space. Everything above it is
/// either a defined broadcast address or reserved, so it can never be a route
/// destination, a route discovery target or a previous hop.
pub(crate) const fn is_unicast_address(addr: ShortAddress) -> bool {
    addr.0 < 0xFFF8
}

/// Whether a neighbour's incoming NWK replay floor is protected: the parent
/// and authenticated children are never evicted and always have room
/// reserved.
#[cfg(feature = "router")]
fn is_replay_protected_neighbor(entry: &crate::neighbor::NeighborEntry) -> bool {
    matches!(
        entry.relationship,
        crate::neighbor::Relationship::Parent | crate::neighbor::Relationship::Child
    )
}

/// Whether the replay floor of `source` (auxiliary-header sender IEEE) is
/// protected; see [`is_replay_protected_neighbor`].
#[cfg(feature = "router")]
fn replay_protected(neighbors: &crate::neighbor::NeighborTable, source: &IeeeAddress) -> bool {
    neighbors
        .find_by_ieee(source)
        .is_some_and(is_replay_protected_neighbor)
}

/// Process a source route relay list to determine the next hop.
///
/// The relay closest to the destination is `relay_list[0]` and the relay
/// closest to the originator is the last entry. A Route Record arrives in
/// exactly that order for traffic sent back toward its originating device.
///
/// `relay_index` names the next relay. The originator initializes it to
/// `relay_count - 1`; each receiving relay decrements it before forwarding.
/// A relay that receives index zero forwards directly to the destination.
///
/// Returns `(next_hop, new_relay_index)`.
#[cfg(feature = "router")]
fn process_source_route(
    sr: &crate::frames::SourceRoute,
    our_addr: ShortAddress,
    dst_addr: ShortAddress,
) -> Result<(ShortAddress, u8), NwkStatus> {
    let idx = sr.relay_index as usize;

    // An empty relay list (accepted by the parser only with index 0) names
    // no relay: the destination is the next hop.
    if sr.relay_list.is_empty() {
        return Ok((dst_addr, 0));
    }

    // An index past the end cannot name a relay in this subframe.
    if idx >= sr.relay_list.len() {
        log::warn!(
            "[NWK] Source route relay_index {} out of bounds (len={})",
            idx,
            sr.relay_list.len(),
        );
        return Err(NwkStatus::InvalidParameter);
    }

    // Index zero is the final relay operation: the destination is next and
    // the index remains zero on that last hop.
    if idx == 0 {
        return Ok((dst_addr, 0));
    }

    // At every earlier hop the indexed relay must be this device. Searching
    // the list and resuming from another position is not a Zigbee operation
    // and can skip or repeat relays.
    if sr.relay_list[idx] != our_addr {
        log::warn!(
            "[NWK] Source route index {} names 0x{:04X}, not us 0x{:04X}",
            idx,
            sr.relay_list[idx].0,
            our_addr.0,
        );
        return Err(NwkStatus::InvalidParameter);
    }

    let next_index = idx - 1;
    Ok((sr.relay_list[next_index], next_index as u8))
}

#[cfg(test)]
mod tests;

//! Zigbee PRO R22 Application Support Sub-layer (APS).
//!
//! This crate implements the APS layer of the Zigbee stack, providing:
//! - APS frame construction and parsing
//! - APS Data Entity (APSDE-DATA) service
//! - APS Management Entity (APSME) — binding, group, key management
//! - APS Information Base (AIB)
//! - APS-level security (link key encryption)
//!
//! # Architecture
//! ```text
//! ┌──────────────────────────────────────┐
//! │  ZDO / ZCL / Application             │
//! └──────────────┬───────────────────────┘
//!                │ APSDE-DATA / APSME-*
//! ┌──────────────┴───────────────────────┐
//! │  APS Layer (this crate)              │
//! │  ├── apsde: data service             │
//! │  ├── apsme: management entity        │
//! │  ├── aib: APS information base       │
//! │  ├── frames: APS frame codec         │
//! │  ├── binding: binding table          │
//! │  ├── group: group table              │
//! │  └── security: APS encryption        │
//! └──────────────┬───────────────────────┘
//!                │ NLDE-DATA / NLME-*
//! ┌──────────────┴───────────────────────┐
//! │  NWK Layer (zigbee-nwk)              │
//! └──────────────────────────────────────┘
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

#[cfg(test)]
extern crate std;

pub mod aib;
pub mod apsde;
pub mod apsme;
pub mod binding;
pub mod fragment;
#[cfg(feature = "fragmentation")]
mod fragment_tx;
pub mod frames;
pub mod group;
pub mod security;

use zigbee_mac::MacDriver;
use zigbee_nwk::NwkLayer;

/// Volatile wipe of secret material (re-exported from `zigbee-crypto`).
pub(crate) use zigbee_crypto::zeroize;

/// Stack buffer holding secret material (plaintext keys, derived keys,
/// key-bearing command payloads) that is wiped on drop, on every return path.
pub(crate) struct Secret<const N: usize>(pub(crate) [u8; N]);

impl<const N: usize> Secret<N> {
    pub(crate) const fn zeroed() -> Self {
        Self([0u8; N])
    }
}

impl<const N: usize> Drop for Secret<N> {
    fn drop(&mut self) {
        zeroize(&mut self.0);
    }
}

impl<const N: usize> core::ops::Deref for Secret<N> {
    type Target = [u8; N];
    fn deref(&self) -> &[u8; N] {
        &self.0
    }
}

impl<const N: usize> core::ops::DerefMut for Secret<N> {
    fn deref_mut(&mut self) -> &mut [u8; N] {
        &mut self.0
    }
}

// ── Well-known endpoints ────────────────────────────────────────

/// ZDO endpoint (Zigbee Device Object)
pub const ZDO_ENDPOINT: u8 = 0x00;

/// Minimum application endpoint
pub const MIN_APP_ENDPOINT: u8 = 0x01;

/// Maximum application endpoint
pub const MAX_APP_ENDPOINT: u8 = 0xF0;

/// Broadcast endpoint — delivers to all active endpoints on a device
pub const BROADCAST_ENDPOINT: u8 = 0xFF;

// ── Well-known profile IDs ──────────────────────────────────────

/// Zigbee Device Profile (ZDP)
pub const PROFILE_ZDP: u16 = 0x0000;

/// Home Automation profile
pub const PROFILE_HOME_AUTOMATION: u16 = 0x0104;

/// Smart Energy profile
pub const PROFILE_SMART_ENERGY: u16 = 0x0109;

/// Zigbee Light Link (ZLL) profile
pub const PROFILE_ZLL: u16 = 0xC05E;

/// Wildcard profile — matches any profile
pub const PROFILE_WILDCARD: u16 = 0xFFFF;

// ── APS Status Codes (Zigbee spec R22 Table 2-27) ──────────────

/// APS layer status codes: the values of Zigbee R22 Table 2-27, plus the
/// NLDE-DATA.confirm route statuses that an APSDE-DATA.confirm passes
/// through (R22 2.2.4.1.2: "any status value returned from the
/// NLDE-DATA.confirm primitive").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ApsStatus {
    /// Request executed successfully
    Success = 0x00,
    /// A transmit request failed since the ASDU is too large and fragmentation
    /// is not supported
    AsduTooLong = 0xA0,
    /// A received fragmented frame could not be defragmented at the current
    /// time
    DefragDeferred = 0xA1,
    /// A received fragmented frame could not be defragmented since the device
    /// does not support fragmentation
    DefragUnsupported = 0xA2,
    /// A parameter value was out of range
    IllegalRequest = 0xA3,
    /// An APSME-UNBIND.request failed because the requested binding table
    /// entry was not found
    InvalidBinding = 0xA4,
    /// An APSME-REMOVE-GROUP.request was issued with a group identifier that
    /// does not appear in the group table
    InvalidGroup = 0xA5,
    /// A parameter value was invalid or out of range
    InvalidParameter = 0xA6,
    /// An APSDE-DATA.request requesting acknowledged transmission failed due
    /// to no acknowledgement being received
    NoAck = 0xA7,
    /// An APSDE-DATA.request with a destination addressing mode set to 0x00
    /// failed due to there being no devices bound to this device
    NoBoundDevice = 0xA8,
    /// An APSDE-DATA.request with a destination addressing mode set to 0x03
    /// failed due to no corresponding short (16-bit) address found in the
    /// address map table
    NoShortAddress = 0xA9,
    /// An APSDE-DATA.request with a destination addressing mode set to 0x00
    /// failed due to a binding table not being supported on the device
    NotSupported = 0xAA,
    /// An ASDU was received that was secured using a link key
    SecuredLinkKey = 0xAB,
    /// An ASDU was received that was secured using a network key
    SecuredNwkKey = 0xAC,
    /// An APSDE-DATA.request requesting security has resulted in an error
    /// during the corresponding security processing
    SecurityFail = 0xAD,
    /// An APSME-BIND.request or APSME-ADD-GROUP.request issued when the
    /// binding or group tables, respectively, were full
    TableFull = 0xAE,
    /// An ASDU was received without any security
    Unsecured = 0xAF,
    /// An APSME-GET.request or APSME-SET.request has been issued with an
    /// unknown attribute identifier
    UnsupportedAttribute = 0xB0,
    /// NLDE-DATA.confirm pass-through: route discovery for the destination
    /// failed (NWK `ROUTE_DISCOVERY_FAILED`)
    RouteDiscoveryFailed = 0xD0,
    /// NLDE-DATA.confirm pass-through: the frame could not be routed (NWK
    /// `ROUTE_ERROR`)
    RouteError = 0xD1,
}

// ── APS address modes ───────────────────────────────────────────

/// APS addressing modes (Zigbee spec Table 2-3)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ApsAddressMode {
    /// Indirect (via binding table)
    Indirect = 0x00,
    /// Group addressing (16-bit group address)
    Group = 0x01,
    /// Direct short (16-bit NWK address + endpoint)
    Short = 0x02,
    /// Direct extended (64-bit IEEE address + endpoint)
    Extended = 0x03,
}

// ── APS address ─────────────────────────────────────────────────

/// Destination/source address used in APS primitives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApsAddress {
    /// 16-bit NWK short address
    Short(zigbee_types::ShortAddress),
    /// 64-bit IEEE extended address
    Extended(zigbee_types::IeeeAddress),
    /// 16-bit group address
    Group(u16),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApsSecurityHandshakeStats {
    pub verify_key_sent: u32,
    /// Legacy APS security frame-counter diagnostic.
    ///
    /// R22 requires Verify-Key to be sent without APS encryption, so compliant
    /// transmissions leave this at zero and do not consume the Trust Center
    /// link key's outgoing security counter.
    pub last_verify_key_frame_counter: u32,
    pub last_verify_key_trust_center: zigbee_types::IeeeAddress,
    /// APS counter carried by the most recent Verify-Key transmission.
    ///
    /// This is the ordinary one-octet APS sequence counter, not an APS security
    /// frame counter. It is retained for wire diagnostics only; an
    /// acknowledgement of Verify-Key is never proof of link-key possession.
    pub last_verify_key_aps_counter: u8,
    pub confirm_key_received: u32,
    pub confirm_key_successes: u32,
    pub confirm_key_rejections: u32,
    /// Confirm-Key frames that did not authenticate as coming from the
    /// configured Trust Center under the unique Trust Center link key, or that
    /// were malformed or addressed elsewhere.
    ///
    /// Kept separate on purpose: the three counters above are read by the BDB
    /// key-exchange state machine as security predicates (a rejection leaves
    /// the network), so an unauthenticated frame must never move them. This
    /// one is pure diagnostics — a forged or stray Confirm-Key is visible
    /// without being able to influence commissioning.
    pub confirm_key_ignored: u32,
    pub last_confirm_key_status: u8,
    pub last_confirm_key_type: u8,
    pub last_confirm_key_key_identifier: u8,
    pub last_confirm_key_aps_secured: bool,
    pub last_confirm_key_nwk_secured: bool,
    pub last_confirm_key_source: u16,
    pub last_confirm_key_source_ieee: zigbee_types::IeeeAddress,
    pub last_confirm_key_destination: zigbee_types::IeeeAddress,
    /// Malformed or unauthenticated Trust Center command indications dropped
    /// before reaching the runtime.
    pub security_commands_ignored: u32,
    /// Valid indications dropped because the single upper-layer handoff slot
    /// was still occupied.
    pub security_indications_dropped: u32,
}

impl Default for ApsSecurityHandshakeStats {
    fn default() -> Self {
        Self {
            verify_key_sent: 0,
            last_verify_key_frame_counter: 0,
            last_verify_key_trust_center: [0u8; 8],
            last_verify_key_aps_counter: 0,
            confirm_key_received: 0,
            confirm_key_successes: 0,
            confirm_key_rejections: 0,
            confirm_key_ignored: 0,
            last_confirm_key_status: 0xFF,
            last_confirm_key_type: 0xFF,
            last_confirm_key_key_identifier: 0xFF,
            last_confirm_key_aps_secured: false,
            last_confirm_key_nwk_secured: false,
            last_confirm_key_source: 0xFFFF,
            last_confirm_key_source_ieee: [0u8; 8],
            last_confirm_key_destination: [0u8; 8],
            security_commands_ignored: 0,
            security_indications_dropped: 0,
        }
    }
}

/// Link-key regime that authenticated the initial Network-Key Transport-Key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NetworkKeyJoinMethod {
    /// Centralized network using the configured precommissioned global key.
    CentralizedPreconfiguredGlobal,
    /// Centralized network using a partner-specific preconfigured key entry.
    CentralizedKeyPair,
    /// Distributed network using the distributed-security global key.
    DistributedSecurityGlobal,
}

// ── TX Options ──────────────────────────────────────────────────

/// APSDE-DATA.request TX options bitfield.
#[derive(Debug, Clone, Copy, Default)]
pub struct ApsTxOptions {
    /// Use APS-level security (link key encryption)
    pub security_enabled: bool,
    /// Use NWK key (standard NWK encryption)
    pub use_nwk_key: bool,
    /// Request APS acknowledgement
    pub ack_request: bool,
    /// Enable fragmentation
    pub fragmentation_permitted: bool,
    /// Include extended nonce in APS security frame
    pub include_extended_nonce: bool,
}

// ── The APS Layer ───────────────────────────────────────────────

/// Pending APS ACK to be sent (queued during receive processing).
#[derive(Debug, Clone)]
pub struct PendingApsAck {
    pub dst_addr: zigbee_types::ShortAddress,
    pub dst_endpoint: u8,
    pub src_endpoint: u8,
    pub cluster_id: u16,
    pub profile_id: u16,
    pub aps_counter: u8,
    /// Acknowledgement-format sub-field (R22 §2.2.5.1.1.5).
    ///
    /// `true` acknowledges an APS *command* frame: the ACK carries neither
    /// endpoints nor cluster/profile identifiers. `false` acknowledges a data
    /// frame and echoes the addressing fields.
    pub command: bool,
    /// Windowed acknowledgement of a fragmented transaction
    /// (R22 §2.2.5.2.3): when `Some`, the ACK carries the extended header with
    /// the block number of the receive window and the ACK bitfield.
    pub fragment: Option<fragment::FragmentAck>,
    /// APS security of the acknowledged data frame. When `Some`, the ACK is
    /// APS-secured with the same key, so the sender can authenticate that the
    /// acknowledgement came from the key holder.
    pub aps_security: Option<security::ApsKeyOrigin>,
}

/// An APS unicast awaiting retransmission after its acknowledgement window.
///
/// Carries the destination alongside the frame so the retry repeats the
/// original *unicast* transmission (R22 §2.2.5.2.2).
#[derive(Debug, Clone)]
pub struct ApsRetransmission {
    pub dst_addr: zigbee_types::ShortAddress,
    /// NWK radius of the original transmission; 0: the default.
    pub radius: u8,
    pub frame: heapless::Vec<u8, 128>,
    /// The transaction it belongs to; `None` for a fragment.
    transaction: Option<ApsAckHandle>,
}

/// Stable identity of one acknowledged APS unicast.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApsAckHandle {
    dst_addr: u16,
    generation: u16,
    aps_counter: u8,
}

impl ApsAckHandle {
    const fn new(dst_addr: u16, aps_counter: u8, generation: u16) -> Self {
        Self {
            dst_addr,
            generation,
            aps_counter,
        }
    }

    pub const fn destination(self) -> zigbee_types::ShortAddress {
        zigbee_types::ShortAddress(self.dst_addr)
    }

    pub const fn aps_counter(self) -> u8 {
        self.aps_counter
    }
}

/// Current delivery state of an acknowledged APS unicast.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApsAckStatus {
    Pending,
    Confirmed,
}

/// APS Tunnel command awaiting hop-by-hop delivery to a joining child.
#[cfg(any(feature = "router", test))]
#[derive(Debug, Clone)]
pub struct PendingApsTunnel {
    pub destination: zigbee_types::IeeeAddress,
    frame: heapless::Vec<u8, 128>,
}

#[cfg(any(feature = "router", test))]
impl PendingApsTunnel {
    pub fn frame(&self) -> &[u8] {
        self.frame.as_slice()
    }
}

/// Maximum entries in APS duplicate rejection table
#[cfg(feature = "router")]
const APS_DUP_TABLE_SIZE: usize = 16;
#[cfg(not(feature = "router"))]
const APS_DUP_TABLE_SIZE: usize = 4;

/// Maximum entries in outbound APS ACK tracking table.
///
/// A coordinator NCP (`ncp-capacity`) tracks what its host may have in
/// flight plus [`APS_ACK_STACK_RESERVE`] for the stack's own acknowledged
/// frames (ZDO responses and the like): 20, or 12 on the compact tier.
#[cfg(all(feature = "ncp-capacity", not(feature = "ncp-capacity-compact")))]
const APS_ACK_TABLE_SIZE: usize = 20;
#[cfg(feature = "ncp-capacity-compact")]
const APS_ACK_TABLE_SIZE: usize = 12;
#[cfg(all(feature = "router", not(feature = "ncp-capacity")))]
const APS_ACK_TABLE_SIZE: usize = 8;
#[cfg(not(feature = "router"))]
const APS_ACK_TABLE_SIZE: usize = 4;

/// Entries of the outbound APS ACK table ([`ApsLayer::ack_slots_free`]).
pub const APS_ACK_TABLE_CAPACITY: usize = APS_ACK_TABLE_SIZE;
/// ACK-table entries a host-facing admission check leaves to the stack's own
/// acknowledged frames, so host traffic never forces the stack to evict.
pub const APS_ACK_STACK_RESERVE: usize = 4;
const _: () = assert!(APS_ACK_TABLE_SIZE >= APS_ACK_STACK_RESERVE);

/// `apscAckWaitDuration` — how long a transmitter waits for an APS
/// acknowledgement before retransmitting (R22 Table 2-24).
///
/// The normative value is `0.05 * 2 * nwkcMaxDepth` seconds. This stack's
/// `nwkcMaxDepth` is 15 (the `max_depth` default in [`zigbee_nwk::nib`]), so
/// the wait is 1.5 s.
///
/// It is expressed in microseconds because that is the unit of the stack's
/// only monotonic clock ([`zigbee_mac::PlatformServices::monotonic_micros`]).
/// Deriving the wait from that clock — rather than from how often the
/// application happens to call [`ApsLayer::age_ack_table`] — is what keeps the
/// retry interval identical on a 1 s router tick and on a sleepy device that
/// runs maintenance far more often.
pub const APS_ACK_WAIT_DURATION_US: u32 = 1_500_000;

/// Default indirect transaction lifetime of a remote parent
/// (`macTransactionPersistenceTime` 0x01F4 × aBaseSuperframeDuration), added
/// to the ACK wait of an extended-timeout send to a sleepy device that is not
/// our child (`adaptive-indirect`).
#[cfg(feature = "adaptive-indirect")]
pub const REMOTE_INDIRECT_HOLD_US: u32 = 7_680_000;

/// APS duplicate rejection entry (R22 §2.2.8.4.2).
///
/// Holds the source address, the APS counter and *timing information*: the
/// monotonic timestamp at which the frame was accepted. Expiry compares that
/// timestamp with `apsDuplicateRejectionTimeout` (milliseconds) on the
/// platform's monotonic clock, so it no longer depends on how often the
/// runtime happens to call [`ApsLayer::age_dup_table`].
#[derive(Debug, Clone, Copy)]
struct ApsDuplicateEntry {
    /// [`frame_fingerprint`] of the frame, or of the first block: a later
    /// message that has the same counter again is none of its repeats.
    fingerprint: u32,
    accepted_at_us: u32,
    src_addr: u16,
    aps_counter: u8,
    kind: DuplicateKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DuplicateKind {
    /// The slot is free.
    Free,
    Frame,
    /// A *completed fragmented* transaction: every later block with this
    /// (source, APS counter) is a retransmission caused by a lost
    /// acknowledgement (R22 §2.2.8.4.5.2).
    #[cfg_attr(not(feature = "fragmentation"), allow(dead_code))]
    Fragmented,
}

/// What a retransmission has in common with the original and hardly any other
/// frame: the APS header (delivery mode, endpoints or group, cluster, profile,
/// counter and, for a first block, the number of blocks) and the content.
pub(crate) fn frame_fingerprint(header: &[u8], payload: &[u8]) -> u32 {
    zigbee_types::crc32_update(zigbee_types::crc32_update(u32::MAX, header), payload)
}

/// Longest pause between two copies of one frame at a sleepy device: its
/// parent holds the first for up to [`MAX_HOLD_SECS`], the sender waits that
/// long and `apscAckWaitDuration` before it repeats it, and the repeat waits
/// for the next poll, which comes within the hold or finds nothing.
///
/// [`MAX_HOLD_SECS`]: zigbee_nwk::indirect::MAX_HOLD_SECS
const SLEEPY_REPEAT_US: u32 =
    APS_ACK_WAIT_DURATION_US + 2 * zigbee_nwk::indirect::MAX_HOLD_SECS as u32 * 1_000_000;

impl ApsDuplicateEntry {
    const fn empty() -> Self {
        Self {
            fingerprint: 0,
            accepted_at_us: 0,
            src_addr: 0,
            aps_counter: 0,
            kind: DuplicateKind::Free,
        }
    }
}

/// Reception state recorded for the frame currently awaiting an upper-layer
/// durable commit, so an abort can undo it (see
/// [`ApsLayer::abort_data_persistence`]).
#[derive(Debug, Clone, Copy)]
enum ApsRxRollback {
    /// Slot of the duplicate-rejection entry recorded for an accepted frame.
    Duplicate { slot: u8 },
    /// A fragment block recorded in an in-progress reassembly session, and
    /// the slot of the entry if it completed the transaction.
    #[cfg(feature = "fragmentation")]
    FragmentBlock {
        src_addr: u16,
        aps_counter: u8,
        block: u8,
        slot: Option<u8>,
    },
}

/// Tracks an outbound APS frame that requested an ACK.
#[derive(Debug, Clone)]
struct PendingApsAckEntry {
    /// Whether this slot is in use
    active: bool,
    /// Monotonic in-RAM identity that prevents a stale handle from matching a
    /// later transaction which reused the same destination and APS counter.
    generation: u16,
    /// APS counter of the sent frame
    aps_counter: u8,
    /// Destination short address
    dst_addr: u16,
    /// Whose address that was when the frame was sent. Nothing is repeated to
    /// another owner. `None`: not known.
    #[cfg(feature = "router")]
    owner: Option<zigbee_types::IeeeAddress>,
    /// Whether an ACK has been received
    confirmed: bool,
    /// Never evicted for another transaction ([`ApsLayer::set_pin_next_ack`]):
    /// a host's acknowledged unicast, whose outcome the host is waiting for.
    pinned: bool,
    /// At least one copy may have gone on air. `false` while the channel was
    /// busy at every attempt: then a missing ACK says nothing about the
    /// parent or the route.
    on_air: bool,
    /// Remaining retries (decremented each timeout tick)
    retries: u8,
    /// NWK radius of the retries; 0: the default.
    radius: u8,
    /// Monotonic microsecond timestamp of the transmission this entry is
    /// currently waiting on — the original send, or the most recent retry.
    ///
    /// A single `u32` per entry (16 bytes for the whole 4-entry sensor table)
    /// is what turns [`ApsLayer::age_ack_table`] from "retransmit on every
    /// call" into a real [`APS_ACK_WAIT_DURATION_US`] timer. Compared with the
    /// monotonic clock by wrapping subtraction, so a `u32` microsecond counter
    /// rolling over (every ~71.6 min) is handled without any extra state.
    waiting_since_us: u32,
    /// Frame bytes held for retransmission.
    ///
    /// For an unsecured frame these are the exact bytes that went out. For an
    /// APS-secured frame they are the *plaintext* form — APS header followed
    /// by the unencrypted payload — because every retry has to be secured
    /// again with a fresh frame counter (see [`PendingApsSecurity`]).
    original_frame: heapless::Vec<u8, 128>,
    /// APS security context of the original transmission, when it was secured.
    security: Option<PendingApsSecurity>,
    /// Acknowledgement wait of this transaction (`adaptive-indirect`).
    #[cfg(feature = "adaptive-indirect")]
    wait_us: u32,
    /// `wait_us` allows for the queue this node keeps for a sleepy child.
    #[cfg(feature = "adaptive-indirect")]
    queued_here: bool,
    /// The child took this transmission out of that queue at
    /// `waiting_since_us` ([`ApsLayer::note_child_poll_serviced`]).
    #[cfg(feature = "adaptive-indirect")]
    fetched: bool,
}

impl PendingApsAckEntry {
    /// How long each transmission of this transaction waits for its ACK.
    const fn wait_us(&self) -> u32 {
        #[cfg(feature = "adaptive-indirect")]
        {
            if self.fetched {
                APS_ACK_WAIT_DURATION_US
            } else {
                self.wait_us
            }
        }
        #[cfg(not(feature = "adaptive-indirect"))]
        {
            APS_ACK_WAIT_DURATION_US
        }
    }
}

/// Everything needed to re-secure an APS data retransmission.
///
/// Only APSDE data registers this context, using `APS_DEFAULT_EXT_NONCE`.
/// R22 security commands never enter the retransmission table.
///
/// R22 §4.4.1.1 derives the CCM* nonce from (source address, frame counter,
/// security control) and requires a frame counter never to be reused with the
/// same key. Re-sending the stored ciphertext therefore repeats a nonce, and
/// any receiver that implements APS replay protection correctly (including
/// this stack, see `ApsSecurity::check_frame_counter_for`) drops every retry —
/// so a secured unicast that lost its first copy could never be acknowledged.
/// Keeping the security context instead lets the retry be encrypted again with
/// the next counter of the *same key-pair entry*, while the APS header — and
/// with it the APS counter the acknowledgement and duplicate rejection are
/// keyed on (R22 §2.2.5.1.1.5) — is byte-identical.
#[derive(Debug, Clone, Copy)]
struct PendingApsSecurity {
    /// Key-pair entry (or preconfigured global key) that secured the frame.
    origin: security::ApsKeyOrigin,
    /// Local IEEE address that forms the CCM* nonce source address.
    src_ieee: zigbee_types::IeeeAddress,
    /// Length of the APS header prefix inside `original_frame`.
    header_len: u8,
}

/// Accepted parent Network-Key forwarding change awaiting a durable snapshot.
#[cfg(feature = "router")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NetworkKeyForwardingIntent {
    /// A later standard/high-security Network-Key transport superseded fanout.
    Stop,
    /// A standard Network-Key descriptor with an all-zero destination.
    Forward(u8),
}

/// The APS layer — owns the NWK layer and all APS state.
///
/// Generic over `M: MacDriver` (the hardware abstraction).
pub struct ApsLayer<M: MacDriver> {
    /// Underlying NWK layer
    nwk: NwkLayer<M>,
    /// APS Information Base
    aib: aib::Aib,
    /// Binding table
    binding_table: binding::BindingTable,
    /// Group table
    group_table: group::GroupTable,
    /// APS security material
    security: security::ApsSecurity,
    /// APS counter of the next outgoing frame, `None` before the first one
    aps_counter: Option<u8>,
    security_handshake_stats: ApsSecurityHandshakeStats,
    /// Pending APS ACK to send after processing incoming frame
    pending_aps_ack: Option<PendingApsAck>,
    /// Pending APS Tunnel payload to forward without NWK security.
    #[cfg(any(feature = "router", test))]
    pending_tunnel: Option<PendingApsTunnel>,
    /// Protection that authenticated the most recently installed initial NWK key.
    network_key_join_method: Option<NetworkKeyJoinMethod>,
    /// Parsed Trust Center / parent security command for the runtime.
    #[cfg(feature = "router")]
    pending_security_indication: Option<apsme::ApsmeSecurityIndication>,
    /// Its durable upper-layer mutation has not completed yet.
    #[cfg(feature = "router")]
    pending_security_indication_persistence: bool,
    /// APS replay floor held until that upper-layer mutation is durable.
    #[cfg(feature = "router")]
    pending_security_indication_replay: Option<security::ApsReplayCounter>,
    /// Authenticated Trust Center Remove-Device targeted at this device.
    pending_local_remove_device: bool,
    /// Whether Transport-Key may install an application link key.
    application_link_key_installation_enabled: bool,
    /// Whether a Network Transport-Key's replay floor awaits a snapshot.
    network_key_persistence_enabled: bool,
    /// A newly installed network key awaits that durable snapshot.
    pending_network_key_persistence: bool,
    /// Replay floor held until the network key snapshot is durable.
    pending_network_key_replay: Option<security::ApsReplayCounter>,
    #[cfg(feature = "router")]
    network_key_forwarding_intent: Option<NetworkKeyForwardingIntent>,
    /// A newly installed application link key awaits durable APS-table storage.
    pending_application_key_persistence: bool,
    /// Replay floor held until the corresponding application key is durable.
    pending_application_key_replay: Option<security::ApsReplayCounter>,
    /// Verified data-frame replay floor held for an upper-layer durable mutation.
    pending_data_replay: Option<security::ApsReplayCounter>,
    /// APS duplicate rejection table
    dup_table: [ApsDuplicateEntry; APS_DUP_TABLE_SIZE],
    /// Reception state to undo if the current frame's durable commit aborts.
    pending_rx_rollback: Option<ApsRxRollback>,
    /// Outgoing fragmented transaction (R22 §2.2.8.4.5.1).
    #[cfg(feature = "fragmentation")]
    fragment_tx: Option<fragment_tx::FragmentTxSession>,
    /// Final APSDE-DATA.confirm of the last fragmented transaction.
    fragment_tx_confirm: Option<apsde::ApsdeDataConfirm>,
    /// Outbound APS ACK tracking (frames awaiting ACK confirmation)
    ack_table: heapless::Vec<PendingApsAckEntry, APS_ACK_TABLE_SIZE>,
    /// Recently confirmed handles retained for durable upper-layer delivery.
    ack_completions: heapless::Vec<ApsAckHandle, APS_ACK_TABLE_SIZE>,
    /// Identity assigned to the next acknowledged outbound transaction.
    next_ack_generation: u16,
    /// Unicasts without an APS ACK after every retry since the last ACK.
    consecutive_ack_failures: u8,
    /// [`Self::unsent_unicasts`].
    unsent_unicasts: u8,
    /// The next acknowledged unicast goes to a sleepy destination (ZRHP
    /// `tx_options` bit5, `adaptive-indirect`).
    #[cfg(feature = "adaptive-indirect")]
    extended_timeout: bool,
    /// The next acknowledged unicast is pinned in the ACK table.
    pin_next_ack: bool,
    host_rx: HostRxSecurity,
    /// Fragment reassembly buffer for incoming fragmented frames
    fragment_rx: fragment::FragmentReassembly,
}

impl<M: MacDriver> ApsLayer<M> {
    /// Create a new APS layer wrapping the given NWK layer.
    #[inline(never)]
    pub fn new(nwk: NwkLayer<M>) -> Self {
        Self {
            nwk,
            aib: aib::Aib::new(),
            binding_table: binding::BindingTable::new(),
            group_table: group::GroupTable::new(),
            security: security::ApsSecurity::new(),
            aps_counter: None,
            security_handshake_stats: ApsSecurityHandshakeStats::default(),
            pending_aps_ack: None,
            #[cfg(any(feature = "router", test))]
            pending_tunnel: None,
            network_key_join_method: None,
            #[cfg(feature = "router")]
            pending_security_indication: None,
            #[cfg(feature = "router")]
            pending_security_indication_persistence: false,
            #[cfg(feature = "router")]
            pending_security_indication_replay: None,
            pending_local_remove_device: false,
            application_link_key_installation_enabled: false,
            network_key_persistence_enabled: false,
            pending_network_key_persistence: false,
            pending_network_key_replay: None,
            #[cfg(feature = "router")]
            network_key_forwarding_intent: None,
            pending_application_key_persistence: false,
            pending_application_key_replay: None,
            pending_data_replay: None,
            dup_table: [ApsDuplicateEntry::empty(); APS_DUP_TABLE_SIZE],
            pending_rx_rollback: None,
            #[cfg(feature = "fragmentation")]
            fragment_tx: None,
            fragment_tx_confirm: None,
            ack_table: heapless::Vec::new(),
            ack_completions: heapless::Vec::new(),
            consecutive_ack_failures: 0,
            unsent_unicasts: 0,
            #[cfg(feature = "adaptive-indirect")]
            extended_timeout: false,
            pin_next_ack: false,
            host_rx: HostRxSecurity::new(),
            next_ack_generation: 1,
            fragment_rx: fragment::FragmentReassembly::new(),
        }
    }

    /// Construct an APS layer directly into caller-provided storage.
    ///
    /// # Safety
    /// `slot` must point to valid, properly aligned, uninitialized storage for `Self`.
    #[inline(never)]
    pub unsafe fn write_into(slot: *mut Self, mac: M, device_type: zigbee_nwk::DeviceType) {
        use zigbee_types::init_field;
        unsafe {
            NwkLayer::write_into(core::ptr::addr_of_mut!((*slot).nwk), mac, device_type);
            core::ptr::addr_of_mut!((*slot).aib).write(aib::Aib::new());
            core::ptr::addr_of_mut!((*slot).binding_table).write(binding::BindingTable::new());
            core::ptr::addr_of_mut!((*slot).group_table).write(group::GroupTable::new());
            init_field(
                core::ptr::addr_of_mut!((*slot).security),
                security::ApsSecurity::new,
            );
            core::ptr::addr_of_mut!((*slot).aps_counter).write(None);
            core::ptr::addr_of_mut!((*slot).security_handshake_stats)
                .write(ApsSecurityHandshakeStats::default());
            core::ptr::addr_of_mut!((*slot).pending_aps_ack).write(None);
            #[cfg(any(feature = "router", test))]
            core::ptr::addr_of_mut!((*slot).pending_tunnel).write(None);
            core::ptr::addr_of_mut!((*slot).network_key_join_method).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_security_indication).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_security_indication_persistence).write(false);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).pending_security_indication_replay).write(None);
            core::ptr::addr_of_mut!((*slot).pending_local_remove_device).write(false);
            core::ptr::addr_of_mut!((*slot).application_link_key_installation_enabled).write(false);
            core::ptr::addr_of_mut!((*slot).network_key_persistence_enabled).write(false);
            core::ptr::addr_of_mut!((*slot).pending_network_key_persistence).write(false);
            core::ptr::addr_of_mut!((*slot).pending_network_key_replay).write(None);
            #[cfg(feature = "router")]
            core::ptr::addr_of_mut!((*slot).network_key_forwarding_intent).write(None);
            core::ptr::addr_of_mut!((*slot).pending_application_key_persistence).write(false);
            core::ptr::addr_of_mut!((*slot).pending_application_key_replay).write(None);
            core::ptr::addr_of_mut!((*slot).pending_data_replay).write(None);
            core::ptr::addr_of_mut!((*slot).dup_table)
                .write([ApsDuplicateEntry::empty(); APS_DUP_TABLE_SIZE]);
            core::ptr::addr_of_mut!((*slot).pending_rx_rollback).write(None);
            #[cfg(feature = "fragmentation")]
            core::ptr::addr_of_mut!((*slot).fragment_tx).write(None);
            core::ptr::addr_of_mut!((*slot).fragment_tx_confirm).write(None);
            init_field(
                core::ptr::addr_of_mut!((*slot).ack_table),
                heapless::Vec::new,
            );
            core::ptr::addr_of_mut!((*slot).ack_completions).write(heapless::Vec::new());
            core::ptr::addr_of_mut!((*slot).next_ack_generation).write(1);
            #[cfg(feature = "adaptive-indirect")]
            core::ptr::addr_of_mut!((*slot).extended_timeout).write(false);
            core::ptr::addr_of_mut!((*slot).pin_next_ack).write(false);
            core::ptr::addr_of_mut!((*slot).consecutive_ack_failures).write(0);
            core::ptr::addr_of_mut!((*slot).unsent_unicasts).write(0);
            core::ptr::addr_of_mut!((*slot).host_rx).write(HostRxSecurity::new());
            init_field(
                core::ptr::addr_of_mut!((*slot).fragment_rx),
                fragment::FragmentReassembly::new,
            );
        }
    }

    /// Get the next APS counter value (wrapping).
    ///
    /// It starts anywhere: a receiver that knew this device before its restart
    /// would take the same values for repeats. The start only has to differ
    /// from boot to boot, not be secret, so it comes from the NWK jitter mixer
    /// and the time of the first frame, and no platform entropy harvester is
    /// linked for it.
    pub fn next_aps_counter(&mut self) -> u8 {
        let counter = self.aps_counter.unwrap_or_else(|| {
            let now = self.nwk.mac().monotonic_micros();
            zigbee_nwk::routing::routing_random_sample(now) as u8
        });
        // A transaction with a sleepy child can outlast 255 other frames.
        #[cfg(feature = "adaptive-indirect")]
        let counter = (0..=u8::MAX)
            .map(|step| counter.wrapping_add(step))
            .find(|&counter| {
                !self.nwk.holds_unicast(counter)
                    && !self.ack_table.iter().any(|entry| {
                        entry.active && !entry.confirmed && entry.aps_counter == counter
                    })
            })
            .unwrap_or(counter);
        self.aps_counter = Some(counter.wrapping_add(1));
        counter
    }

    pub fn security_handshake_stats(&self) -> ApsSecurityHandshakeStats {
        self.security_handshake_stats
    }

    /// Take the link-key regime recorded by the initial Network-Key transport.
    pub fn take_network_key_join_method(&mut self) -> Option<NetworkKeyJoinMethod> {
        self.network_key_join_method.take()
    }

    /// Take an authenticated Remove-Device command addressed to this node.
    pub fn take_local_remove_device(&mut self) -> bool {
        core::mem::take(&mut self.pending_local_remove_device)
    }

    /// Enable or disable application-link-key installation by Transport-Key.
    ///
    /// It is disabled by default. A composition root enables it only when it
    /// owns durable APS key-table storage.
    pub fn set_application_link_key_installation_enabled(&mut self, enabled: bool) {
        self.application_link_key_installation_enabled = enabled;
    }

    pub fn set_network_key_persistence_enabled(&mut self, enabled: bool) {
        self.network_key_persistence_enabled = enabled;
        if !enabled {
            self.pending_network_key_persistence = false;
            self.pending_network_key_replay = None;
        }
    }

    pub const fn network_key_persistence_pending(&self) -> bool {
        self.pending_network_key_persistence
    }

    pub const fn pending_network_key_replay(&self) -> Option<security::ApsReplayCounter> {
        self.pending_network_key_replay
    }

    /// Inspect a received forwarding change without authorizing transmission.
    #[cfg(feature = "router")]
    pub const fn network_key_forwarding_intent(&self) -> Option<NetworkKeyForwardingIntent> {
        self.network_key_forwarding_intent
    }

    /// Request TC-local fanout of its staged zero-destination update.
    ///
    /// The runtime must checkpoint this intent with the key before sending.
    #[cfg(feature = "router")]
    pub fn request_network_key_forwarding(&mut self, sequence: u8) -> Result<(), ApsStatus> {
        if self.nwk.device_type() != zigbee_nwk::DeviceType::Coordinator
            || self.aib.aps_trust_center_address != self.nwk.nib().ieee_address
            || self
                .nwk
                .security()
                .staged_key()
                .is_none_or(|key| key.seq_number != sequence)
        {
            return Err(ApsStatus::InvalidParameter);
        }
        self.network_key_forwarding_intent = Some(NetworkKeyForwardingIntent::Forward(sequence));
        Ok(())
    }

    /// Complete only after the key and forwarding intent are durably stored.
    #[cfg(feature = "router")]
    pub fn complete_network_key_forwarding_checkpoint(&mut self) {
        self.network_key_forwarding_intent = None;
    }

    pub fn complete_network_key_persistence(&mut self) {
        if let Some(replay) = self.pending_network_key_replay.take() {
            self.security.commit_replay_counter(replay);
        }
        self.pending_network_key_persistence = false;
        self.network_key_persistence_enabled = false;
    }

    pub fn abort_network_key_persistence(&mut self) {
        self.pending_network_key_persistence = false;
        self.pending_network_key_replay = None;
        self.network_key_persistence_enabled = false;
    }

    pub const fn application_key_persistence_pending(&self) -> bool {
        self.pending_application_key_persistence
    }

    pub const fn pending_application_key_replay(&self) -> Option<security::ApsReplayCounter> {
        self.pending_application_key_replay
    }

    pub fn complete_application_key_persistence(&mut self) {
        if let Some(replay) = self.pending_application_key_replay.take() {
            self.security.commit_replay_counter(replay);
        }
        self.pending_application_key_persistence = false;
    }

    /// Drop every received frame's unfinished durable commit, with its
    /// acknowledgement. For leaving a network: none of them can be finished
    /// any more, and each would keep later frames out.
    pub fn abort_all_persistence(&mut self) {
        self.abort_data_persistence();
        self.abort_network_key_persistence();
        self.pending_application_key_persistence = false;
        self.pending_application_key_replay = None;
        #[cfg(feature = "router")]
        {
            self.pending_security_indication = None;
            self.pending_security_indication_persistence = false;
            self.pending_security_indication_replay = None;
        }
        self.discard_pending_aps_ack();
    }

    pub const fn pending_data_replay(&self) -> Option<security::ApsReplayCounter> {
        self.pending_data_replay
    }

    /// Apply the live floor only after the caller has committed the data-frame
    /// side effect and this replay counter. Does not release the pending ACK.
    pub fn complete_data_persistence(&mut self) {
        if let Some(replay) = self.pending_data_replay.take() {
            self.security.commit_replay_counter(replay);
        }
        self.pending_rx_rollback = None;
    }

    /// Abandon the current data frame's durable commit.
    ///
    /// The frame was not durably accepted, so everything reception recorded
    /// for it is undone as well: its duplicate-rejection entry (or its block in
    /// a reassembly session) is removed together with the deferred replay
    /// floor. Otherwise the sender's retransmission — the only way the frame
    /// can still be delivered — would be acknowledged and discarded as a
    /// duplicate.
    pub fn abort_data_persistence(&mut self) {
        self.pending_data_replay = None;
        match self.pending_rx_rollback.take() {
            Some(ApsRxRollback::Duplicate { slot }) => {
                self.dup_table[usize::from(slot)].kind = DuplicateKind::Free;
            }
            #[cfg(feature = "fragmentation")]
            Some(ApsRxRollback::FragmentBlock {
                src_addr,
                aps_counter,
                block,
                slot,
            }) => {
                if let Some(slot) = slot {
                    self.dup_table[usize::from(slot)].kind = DuplicateKind::Free;
                }
                self.fragment_rx
                    .rollback_block(src_addr, aps_counter, block);
            }
            None => {}
        }
    }

    /// `apsDuplicateRejectionTimeout` in microseconds of the monotonic clock,
    /// at least [`SLEEPY_REPEAT_US`] for a device that polls for its frames.
    fn duplicate_rejection_timeout_us(&self) -> u32 {
        let timeout = u32::from(self.aib.aps_duplicate_rejection_timeout) * 1000;
        if self.nwk.rx_on_when_idle() {
            timeout
        } else {
            timeout.max(SLEEPY_REPEAT_US)
        }
    }

    fn dup_entry_live(entry: &ApsDuplicateEntry, now: u32, timeout_us: u32) -> bool {
        entry.kind != DuplicateKind::Free && now.wrapping_sub(entry.accepted_at_us) < timeout_us
    }

    /// Look up a live duplicate-rejection entry: of the frame or first block
    /// with this fingerprint, or of any fragmented transaction (`None`).
    fn find_duplicate(
        &self,
        src_addr: u16,
        aps_counter: u8,
        kind: DuplicateKind,
        fingerprint: Option<u32>,
    ) -> Option<usize> {
        let now = self.nwk.mac().monotonic_micros();
        let timeout = self.duplicate_rejection_timeout_us();
        self.dup_table.iter().position(|entry| {
            Self::dup_entry_live(entry, now, timeout)
                && entry.src_addr == src_addr
                && entry.aps_counter == aps_counter
                && entry.kind == kind
                && fingerprint.is_none_or(|fingerprint| entry.fingerprint == fingerprint)
        })
    }

    /// Record an accepted transaction in the duplicate-rejection table,
    /// reusing an expired slot first and otherwise the oldest one. Returns the
    /// slot.
    fn record_duplicate(
        &mut self,
        src_addr: u16,
        aps_counter: u8,
        kind: DuplicateKind,
        fingerprint: u32,
    ) -> u8 {
        let now = self.nwk.mac().monotonic_micros();
        let timeout = self.duplicate_rejection_timeout_us();
        let (mut slot, mut oldest) = (0, 0);
        for (i, entry) in self.dup_table.iter().enumerate() {
            if !Self::dup_entry_live(entry, now, timeout) {
                slot = i;
                break;
            }
            let waited = now.wrapping_sub(entry.accepted_at_us);
            if waited >= oldest {
                (slot, oldest) = (i, waited);
            }
        }
        self.dup_table[slot] = ApsDuplicateEntry {
            fingerprint,
            accepted_at_us: now,
            src_addr,
            aps_counter,
            kind,
        };
        slot as u8
    }

    /// Record an unfragmented frame. `None`: it is a duplicate.
    ///
    /// An entry stays live for `apsDuplicateRejectionTimeout` milliseconds of
    /// the platform monotonic clock (R22 §2.2.8.4.2) after the last copy: its
    /// sender, which repeats it, may do so once more.
    pub(crate) fn admit_frame(
        &mut self,
        src_addr: u16,
        aps_counter: u8,
        fingerprint: u32,
    ) -> Option<u8> {
        let kind = DuplicateKind::Frame;
        if let Some(slot) = self.find_duplicate(src_addr, aps_counter, kind, Some(fingerprint)) {
            self.dup_table[slot].accepted_at_us = self.nwk.mac().monotonic_micros();
            return None;
        }
        Some(self.record_duplicate(src_addr, aps_counter, kind, fingerprint))
    }

    /// Whether APS holds work with a sub-second deadline: an acknowledged
    /// transmission waiting for its APS ACK (retries), a fragmented
    /// transaction in either direction, an APS ACK or a tunnelled command
    /// still to send, or received security state awaiting its commit.
    ///
    /// Duplicate-rejection entries do not count: lookups apply their
    /// deadline themselves ([`Self::age_dup_table`] only reclaims slots).
    pub fn has_timed_work(&self) -> bool {
        #[cfg(feature = "fragmentation")]
        let fragments = self.fragment_tx.is_some() || self.fragment_rx.active_sessions() != 0;
        #[cfg(not(feature = "fragmentation"))]
        let fragments = false;
        #[cfg(any(feature = "router", test))]
        let tunnel = self.pending_tunnel.is_some();
        #[cfg(not(any(feature = "router", test)))]
        let tunnel = false;
        #[cfg(feature = "router")]
        let indication = self.pending_security_indication.is_some()
            || self.pending_security_indication_persistence;
        #[cfg(not(feature = "router"))]
        let indication = false;
        fragments
            || tunnel
            || indication
            || self.pending_aps_ack.is_some()
            || self.pending_network_key_persistence
            || self.pending_application_key_persistence
            || self.pending_local_remove_device
            || self.ack_table.iter().any(|entry| entry.active)
    }

    /// Expire duplicate-rejection entries — and stale fragment reassembly
    /// sessions — by elapsed time.
    ///
    /// Timing is read from the platform monotonic clock
    /// ([`zigbee_mac::PlatformServices::monotonic_micros`], the same base as
    /// the ACK table), so the call frequency no longer matters: entries expire
    /// after `apsDuplicateRejectionTimeout` milliseconds whether this runs every
    /// 10 ms or every few seconds. Lookups apply the same deadline, so calling
    /// this only reclaims slots early.
    pub fn age_dup_table(&mut self) {
        let now = self.nwk.mac().monotonic_micros();
        let timeout = self.duplicate_rejection_timeout_us();
        for entry in self.dup_table.iter_mut() {
            if !Self::dup_entry_live(entry, now, timeout) {
                entry.kind = DuplicateKind::Free;
            }
        }
        #[cfg(feature = "fragmentation")]
        self.fragment_rx.expire(now);
    }

    /// Register an outbound frame for ACK tracking.
    ///
    /// The acknowledgement wait starts now: the entry records the monotonic
    /// timestamp of this transmission, and [`Self::age_ack_table`] refuses to
    /// retransmit until a full [`APS_ACK_WAIT_DURATION_US`] has elapsed since
    /// it.
    ///
    /// Returns the slot index. When every slot is occupied by a transmission
    /// still inside its acknowledgement window, the longest-waiting entry is
    /// reused (and logged) so the newest transmission is always the one that
    /// keeps its retries.
    pub fn register_ack_pending(
        &mut self,
        aps_counter: u8,
        dst_addr: u16,
        frame_bytes: &[u8],
    ) -> Option<usize> {
        self.register_ack_pending_inner(aps_counter, dst_addr, frame_bytes, None, true)
    }

    /// [`Self::register_ack_pending`] with everything about the first
    /// transmission.
    ///
    /// For an APS-secured frame, `frame_bytes` is the APS header followed by
    /// the *unencrypted* payload; `security` records the key-pair entry, nonce
    /// source and security-control byte the frame went out with, so
    /// [`Self::age_ack_table`] can encrypt each retry again under a fresh
    /// frame counter instead of replaying the original ciphertext.
    ///
    /// `on_air`: the frame was sent. One the channel had no room for only gets
    /// a free slot: it takes none from a frame that waits for its ACK.
    pub(crate) fn register_ack_pending_inner(
        &mut self,
        aps_counter: u8,
        dst_addr: u16,
        frame_bytes: &[u8],
        security: Option<PendingApsSecurity>,
        on_air: bool,
    ) -> Option<usize> {
        let generation = self.next_ack_generation;
        self.next_ack_generation = self.next_ack_generation.wrapping_add(1);
        if self.next_ack_generation == 0 {
            self.next_ack_generation = 1;
        }
        let now = self.nwk.mac().monotonic_micros();
        let pinned = self.pin_next_ack;
        #[cfg(feature = "router")]
        let owner = self
            .nwk
            .find_ieee_by_short(zigbee_types::ShortAddress(dst_addr));
        #[cfg(feature = "adaptive-indirect")]
        let wait_us = self.ack_wait_us(dst_addr);
        #[cfg(feature = "adaptive-indirect")]
        let queued_here = self
            .nwk
            .sleepy_child_hold_secs(zigbee_types::ShortAddress(dst_addr))
            .is_some();
        // Reuse an inactive slot, or one whose transaction is acknowledged:
        // its handle stays answerable through `ack_completions`.
        for (i, entry) in self.ack_table.iter_mut().enumerate() {
            if !entry.active || entry.confirmed {
                *entry = PendingApsAckEntry {
                    active: true,
                    generation,
                    aps_counter,
                    dst_addr,
                    #[cfg(feature = "router")]
                    owner,
                    confirmed: false,
                    pinned,
                    on_air,
                    retries: 3,
                    radius: 0,
                    waiting_since_us: now,
                    original_frame: heapless::Vec::new(),
                    security,
                    #[cfg(feature = "adaptive-indirect")]
                    wait_us,
                    #[cfg(feature = "adaptive-indirect")]
                    queued_here,
                    #[cfg(feature = "adaptive-indirect")]
                    fetched: false,
                };
                let _ = entry.original_frame.extend_from_slice(frame_bytes);
                return Some(i);
            }
        }
        // No inactive slot — try to push a new entry
        let idx = self.ack_table.len();
        let mut new_entry = PendingApsAckEntry {
            active: true,
            generation,
            aps_counter,
            dst_addr,
            #[cfg(feature = "router")]
            owner,
            confirmed: false,
            pinned,
            on_air,
            retries: 3,
            radius: 0,
            waiting_since_us: now,
            original_frame: heapless::Vec::new(),
            security,
            #[cfg(feature = "adaptive-indirect")]
            wait_us,
            #[cfg(feature = "adaptive-indirect")]
            queued_here,
            #[cfg(feature = "adaptive-indirect")]
            fetched: false,
        };
        let _ = new_entry.original_frame.extend_from_slice(frame_bytes);
        if self.ack_table.push(new_entry).is_ok() {
            return Some(idx);
        }
        if !on_air {
            log::warn!("[APS] ACK tracking table full, cannot repeat counter={aps_counter}");
            return None;
        }

        // Every slot is occupied by a transmission still inside its
        // acknowledgement window. Entries now live for up to four
        // `apscAckWaitDuration` windows instead of a handful of maintenance
        // calls, so a burst — a ZDO interview answers several unicast requests
        // in a row, and each one asks for an acknowledgement — can legitimately
        // fill a 4-slot sensor table. Reuse the entry that has been waiting
        // longest: it is the closest to timing out anyway, and dropping
        // tracking for the *newest* frame would silently disable retries for
        // exactly the traffic in flight.
        //
        // A pinned entry (a host's transaction) is never the victim: its
        // host would be told NOT_DELIVERED for a frame that may still be
        // delivered. Hosts are admitted against `ack_slots_free`, so this
        // only leaves the stack's own frame untracked when every entry is
        // pinned. One that was never on air stays, too: its repeats are its
        // only transmissions.
        let mut victim: Option<(usize, u32)> = None;
        #[cfg(not(feature = "adaptive-indirect"))]
        for (i, entry) in self.ack_table.iter().enumerate() {
            if entry.pinned || !entry.on_air {
                continue;
            }
            let waited = now.wrapping_sub(entry.waiting_since_us);
            if victim.is_none_or(|(_, longest)| waited > longest) {
                victim = Some((i, waited));
            }
        }
        // Waits differ per destination: the entry closest to its own
        // deadline is evicted, so a long wait for a sleepy child is not
        // always the first victim of a burst of mains-powered traffic.
        #[cfg(feature = "adaptive-indirect")]
        {
            let mut closest = u32::MAX;
            for (i, entry) in self.ack_table.iter().enumerate() {
                if entry.pinned || !entry.on_air {
                    continue;
                }
                let waited = now.wrapping_sub(entry.waiting_since_us);
                let remaining = entry.wait_us().saturating_sub(waited);
                if victim.is_none() || remaining < closest {
                    closest = remaining;
                    victim = Some((i, waited));
                }
            }
        }
        let Some((idx, waited)) = victim else {
            log::warn!("[APS] ACK tracking table full, cannot track counter={aps_counter}");
            return None;
        };
        log::warn!(
            "[APS] ACK table full — evicting counter={} (waited {} us) for counter={}",
            self.ack_table[idx].aps_counter,
            waited,
            aps_counter,
        );
        let entry = &mut self.ack_table[idx];
        *entry = PendingApsAckEntry {
            active: true,
            generation,
            aps_counter,
            dst_addr,
            #[cfg(feature = "router")]
            owner,
            confirmed: false,
            pinned,
            on_air,
            retries: 3,
            radius: 0,
            waiting_since_us: now,
            original_frame: heapless::Vec::new(),
            security,
            #[cfg(feature = "adaptive-indirect")]
            wait_us,
            #[cfg(feature = "adaptive-indirect")]
            queued_here,
            #[cfg(feature = "adaptive-indirect")]
            fetched: false,
        };
        let _ = entry.original_frame.extend_from_slice(frame_bytes);
        Some(idx)
    }

    /// Pin the next acknowledged unicast's ACK-table entry (`true`) so no
    /// later transaction evicts it; the caller resets it after the
    /// APSDE-DATA.request, as with [`Self::set_extended_timeout`]. A host
    /// interface sets it for the host's own acknowledged unicasts.
    pub fn set_pin_next_ack(&mut self, pin: bool) {
        self.pin_next_ack = pin;
    }

    /// ACK-table entries a new acknowledged unicast can take without
    /// evicting a transaction that still waits for its ACK.
    pub fn ack_slots_free(&self) -> usize {
        let waiting = self
            .ack_table
            .iter()
            .filter(|entry| entry.active && !entry.confirmed)
            .count();
        APS_ACK_TABLE_SIZE - waiting
    }

    #[cfg(all(test, feature = "router"))]
    pub(crate) fn ack_handle(&self, dst_addr: u16, aps_counter: u8) -> Option<ApsAckHandle> {
        self.ack_table.iter().find_map(|entry| {
            (entry.active && entry.aps_counter == aps_counter && entry.dst_addr == dst_addr)
                .then_some(ApsAckHandle::new(dst_addr, aps_counter, entry.generation))
        })
    }

    /// Acknowledged unicasts that failed end to end (no APS ACK after every
    /// retry) since the last APS ACK arrived or [`Self::clear_ack_failures`].
    /// Mark the next acknowledged unicast as addressed to a sleepy
    /// destination (ZRHP `tx_options` bit5); cleared once it is registered.
    #[cfg(feature = "adaptive-indirect")]
    pub fn set_extended_timeout(&mut self, extended: bool) {
        self.extended_timeout = extended;
    }

    /// Acknowledgement wait for one transmission to `dst_addr`
    /// (`adaptive-indirect`): `apscAckWaitDuration`, plus
    /// - for a sleepy child of this node, the time its frame stays in the
    ///   indirect queue — a retry is only sent once the previous copy was
    ///   delivered or expired, never queued beside it. From the delivery on
    ///   the plain wait counts ([`Self::note_child_poll_serviced`]);
    /// - for another sleepy destination (`set_extended_timeout`), the
    ///   default transaction persistence of its parent (7.68 s).
    #[cfg(feature = "adaptive-indirect")]
    fn ack_wait_us(&mut self, dst_addr: u16) -> u32 {
        let extended = core::mem::take(&mut self.extended_timeout);
        let hold_us = match self
            .nwk
            .sleepy_child_hold_secs(zigbee_types::ShortAddress(dst_addr))
        {
            Some(hold_secs) => u32::from(hold_secs) * 1_000_000,
            None if extended => REMOTE_INDIRECT_HOLD_US,
            None => 0,
        };
        APS_ACK_WAIT_DURATION_US + hold_us
    }

    /// A child's poll was serviced (`service_child_data_request`), whatever the
    /// outcome. If the child took an acknowledged unicast of this node
    /// (`take_fetched_unicast`: unfragmented, and its radio acknowledged it),
    /// `apscAckWaitDuration` starts now for that transaction: the rest of the
    /// hold was for a child that had not polled yet. One whose frame is still
    /// queued keeps its wait. Does nothing without `adaptive-indirect`.
    pub fn note_child_poll_serviced(&mut self) {
        #[cfg(feature = "adaptive-indirect")]
        if let Some((child, counter)) = self.nwk.take_fetched_unicast() {
            let now = self.nwk.mac().monotonic_micros();
            if let Some(entry) = self.ack_table.iter_mut().find(|entry| {
                entry.active
                    && !entry.confirmed
                    && entry.dst_addr == child.0
                    && entry.aps_counter == counter
            }) {
                entry.fetched = true;
                entry.waiting_since_us = now;
            }
        }
    }

    pub fn consecutive_ack_failures(&self) -> u8 {
        self.consecutive_ack_failures
    }

    /// Acknowledged unicasts that ended without an ACK because the channel was
    /// busy at every attempt (wraps). They are neither a delivery nor evidence
    /// against the parent, and do not count as [`Self::consecutive_ack_failures`].
    pub fn unsent_unicasts(&self) -> u8 {
        self.unsent_unicasts
    }

    /// `repeat` was handed to the NWK layer and may have gone on air: the
    /// result was anything but `ChannelAccessFailure`.
    pub fn note_repeat_on_air(&mut self, repeat: &ApsRetransmission) {
        let Some(handle) = repeat.transaction else {
            return;
        };
        if let Some(entry) = self.ack_table.iter_mut().find(|entry| {
            entry.active
                && entry.generation == handle.generation
                && entry.aps_counter == handle.aps_counter
                && entry.dst_addr == handle.dst_addr
        }) {
            entry.on_air = true;
        }
    }

    /// Forget accumulated end-to-end failures, e.g. after other evidence
    /// that the network delivers (an authenticated inbound frame, a rejoin).
    pub fn clear_ack_failures(&mut self) {
        self.consecutive_ack_failures = 0;
    }

    /// Whether an outbound unicast still needs its peer's acknowledgement.
    pub fn has_pending_ack(&self) -> bool {
        #[cfg(feature = "fragmentation")]
        if self.fragment_tx.is_some() {
            return true;
        }
        self.unicast_ack_pending()
    }

    /// Whether unfragmented unicasts wait for their acknowledgement and no
    /// fragmented transmission is in progress.
    pub fn awaits_unicast_ack_only(&self) -> bool {
        #[cfg(feature = "fragmentation")]
        if self.fragment_tx.is_some() {
            return false;
        }
        self.unicast_ack_pending()
    }

    fn unicast_ack_pending(&self) -> bool {
        self.ack_table
            .iter()
            .any(|entry| entry.active && !entry.confirmed)
    }

    /// Final APSDE-DATA.confirm of a fragmented transaction (R22
    /// §2.2.8.4.5.1): `SUCCESS` once every block was acknowledged, `NO_ACK`
    /// after `apscMaxFrameRetries` unanswered retries, `SECURITY_FAIL` if a
    /// block could not be secured. `None` while the transaction is in flight
    /// or when none was started. Taking the result clears it.
    pub fn take_fragmented_tx_confirm(&mut self) -> Option<apsde::ApsdeDataConfirm> {
        self.fragment_tx_confirm.take()
    }

    /// Deliver an incoming APS ACK. Returns true if matched a pending request.
    ///
    /// This entry point carries no security information, so it only
    /// completes transmissions that were not APS-secured; the receive path
    /// uses [`Self::confirm_ack_with_security`].
    pub fn confirm_ack(&mut self, src_addr: u16, aps_counter: u8) -> bool {
        self.confirm_ack_with_security(src_addr, aps_counter, false)
    }

    /// Deliver an incoming APS ACK whose APS security state is known.
    ///
    /// An APS-secured transmission is only completed by an APS-secured ACK:
    /// a device holding just the network key could otherwise forge the
    /// acknowledgement and suppress the retries of a link-key-protected
    /// frame.
    pub(crate) fn confirm_ack_with_security(
        &mut self,
        src_addr: u16,
        aps_counter: u8,
        aps_secured_ack: bool,
    ) -> bool {
        for entry in self.ack_table.iter_mut() {
            if entry.active
                && entry.aps_counter == aps_counter
                && entry.dst_addr == src_addr
                && !entry.confirmed
            {
                if entry.security.is_some() && !aps_secured_ack {
                    log::warn!(
                        "[APS] ignoring unsecured ACK for APS-secured counter={} from 0x{:04X}",
                        aps_counter,
                        src_addr,
                    );
                    return false;
                }
                entry.confirmed = true;
                // Its repeat may wait for the child's next poll.
                #[cfg(feature = "adaptive-indirect")]
                self.nwk
                    .drop_held_unicast(zigbee_types::ShortAddress(src_addr), aps_counter);
                self.consecutive_ack_failures = 0;
                let handle = ApsAckHandle::new(src_addr, aps_counter, entry.generation);
                if !self.ack_completions.contains(&handle) {
                    if self.ack_completions.is_full() {
                        self.ack_completions.remove(0);
                    }
                    self.ack_completions
                        .push(handle)
                        .expect("completion capacity checked above");
                }
                log::debug!(
                    "[APS] ACK confirmed counter={} from 0x{:04X}",
                    aps_counter,
                    src_addr,
                );
                return true;
            }
        }
        false
    }

    /// Observe an acknowledged unicast without consuming its delivery result.
    pub fn ack_status(&self, handle: ApsAckHandle) -> Option<ApsAckStatus> {
        if self.ack_completions.contains(&handle) {
            return Some(ApsAckStatus::Confirmed);
        }
        self.ack_table.iter().find_map(|entry| {
            (entry.active
                && entry.generation == handle.generation
                && entry.aps_counter == handle.aps_counter
                && entry.dst_addr == handle.dst_addr)
                .then_some(if entry.confirmed {
                    ApsAckStatus::Confirmed
                } else {
                    ApsAckStatus::Pending
                })
        })
    }

    /// Release ACK tracking after an upper-layer durable transaction records
    /// the delivery outcome.
    pub fn clear_ack_status(&mut self, handle: ApsAckHandle) {
        if let Some(index) = self
            .ack_completions
            .iter()
            .position(|completed| *completed == handle)
        {
            self.ack_completions.swap_remove(index);
        }
        if let Some(entry) = self.ack_table.iter_mut().find(|entry| {
            entry.active
                && entry.generation == handle.generation
                && entry.aps_counter == handle.aps_counter
                && entry.dst_addr == handle.dst_addr
        }) {
            entry.active = false;
            entry.original_frame.clear();
        }
    }

    /// Cancel every outbound ACK transaction and invalidate all outstanding
    /// handles. The generation counter deliberately continues across resets,
    /// so a later reuse of the same APS counter cannot match an old handle.
    pub fn cancel_all_ack_tracking(&mut self) {
        for entry in &mut self.ack_table {
            entry.active = false;
            entry.original_frame.clear();
        }
        self.ack_completions.clear();
    }

    /// Check if a specific APS counter has been ACK'd. Clears the slot if confirmed.
    pub fn take_ack_status(&mut self, aps_counter: u8) -> Option<bool> {
        for entry in self.ack_table.iter_mut() {
            if entry.active && entry.aps_counter == aps_counter {
                let confirmed = entry.confirmed;
                entry.active = false;
                return Some(confirmed);
            }
        }
        None
    }

    /// Age the ACK table. Returns frames that need retransmission.
    ///
    /// Retransmission is driven by *elapsed time*, not by call frequency: an
    /// unconfirmed entry is left alone until a full
    /// [`APS_ACK_WAIT_DURATION_US`] has passed since the transmission it is
    /// waiting on (R22 §2.2.5.2.2, `apscAckWaitDuration`). Only then does it
    /// consume one retry and return the original frame bytes together with the
    /// short address the frame was originally addressed to; the wait then
    /// restarts, so every successive retry gets its own full window. When the
    /// retries are exhausted, the entry is deactivated one further window
    /// later.
    ///
    /// This makes the behaviour identical whether the caller runs maintenance
    /// once a second or every few milliseconds. Without it, each maintenance
    /// call burned one retry, so a unicast that requested an acknowledgement
    /// put four copies of the same frame on the air back to back and then gave
    /// up long before any acknowledgement could arrive.
    ///
    /// The destination travels with the frame because an APS retransmission is
    /// a *unicast* repeat of the original transmission (R22 §2.2.5.2.2):
    /// re-sending it to a broadcast address would flood the network with a
    /// frame only one device is expecting, and the acknowledgement it is
    /// waiting for would still never arrive.
    ///
    /// An APS-secured frame is *re-secured*, never replayed: the retry is
    /// encrypted again under the next frame counter of the key-pair entry that
    /// secured the original (R22 §4.4.1.1 forbids reusing a counter, and a
    /// receiver enforcing replay protection drops a repeated one). The APS
    /// header — including the APS counter the acknowledgement is keyed on — is
    /// unchanged, so the transaction semantics are identical. If that key-pair
    /// entry is gone, or its durable counter reservation is exhausted, the
    /// retry is dropped and the entry released rather than sent with stale
    /// security.
    ///
    /// Nor is a frame repeated once its destination address was given up by
    /// the device it was for (an address conflict, a new pairing): the next
    /// owner of the address must not get it. The transaction ends without an
    /// ACK then, when its retry is due.
    pub fn age_ack_table(&mut self) -> heapless::Vec<ApsRetransmission, APS_ACK_TABLE_SIZE> {
        let now = self.nwk.mac().monotonic_micros();
        let mut due = heapless::Vec::<usize, APS_ACK_TABLE_SIZE>::new();
        for (index, entry) in self.ack_table.iter_mut().enumerate() {
            if !entry.active {
                continue;
            }
            if entry.confirmed {
                // The transmission is complete. Free the slot here: the table
                // is small (4 entries on a sensor build), and leaving confirmed
                // entries in place would permanently exhaust it after the first
                // handful of acknowledged unicasts, silently dropping ACK
                // tracking for everything sent afterwards.
                entry.active = false;
                entry.original_frame.clear();
                continue;
            }
            // Wrapping subtraction: the monotonic microsecond clock rolls over
            // every ~71.6 minutes, and only the difference matters.
            // A frame queued for a child that is no longer ours went with the
            // queue: send it again at once, the way the child has now. One
            // the child had taken before it left waits for its ACK.
            #[cfg(feature = "adaptive-indirect")]
            let left = entry.queued_here
                && self
                    .nwk
                    .sleepy_child_hold_secs(zigbee_types::ShortAddress(entry.dst_addr))
                    .is_none();
            #[cfg(feature = "adaptive-indirect")]
            let lost = left && !entry.fetched;
            #[cfg(feature = "adaptive-indirect")]
            if left {
                entry.queued_here = false;
                entry.wait_us = APS_ACK_WAIT_DURATION_US + REMOTE_INDIRECT_HOLD_US;
            }
            #[cfg(not(feature = "adaptive-indirect"))]
            let lost = false;
            if !lost && now.wrapping_sub(entry.waiting_since_us) < entry.wait_us() {
                continue;
            }
            // The address of a device that has another one now. Its host is
            // told that there was no ACK, but no route is at fault.
            #[cfg(feature = "router")]
            if let Some(owner) = &entry.owner
                && self
                    .nwk
                    .address_was_given_up(zigbee_types::ShortAddress(entry.dst_addr), owner)
            {
                log::warn!(
                    "[APS] 0x{:04X} was given up, counter={} ends",
                    entry.dst_addr,
                    entry.aps_counter,
                );
                entry.active = false;
                entry.original_frame.clear();
                #[cfg(feature = "adaptive-indirect")]
                self.nwk.drop_held_unicast(
                    zigbee_types::ShortAddress(entry.dst_addr),
                    entry.aps_counter,
                );
                continue;
            }
            // A child that has stopped polling: the last copy was held for its
            // whole time in vain. Three more would keep a place in the queue
            // and one of the host's transactions for minutes, from children
            // that do poll.
            #[cfg(feature = "adaptive-indirect")]
            if entry.queued_here
                && !entry.fetched
                && self
                    .nwk
                    .sleepy_child_is_silent(zigbee_types::ShortAddress(entry.dst_addr))
            {
                entry.retries = 0;
            }
            if entry.retries == 0 {
                log::warn!(
                    "[APS] ACK timeout counter={} dst=0x{:04X}",
                    entry.aps_counter,
                    entry.dst_addr,
                );
                entry.active = false;
                entry.original_frame.clear();
                #[cfg(feature = "adaptive-indirect")]
                self.nwk.drop_held_unicast(
                    zigbee_types::ShortAddress(entry.dst_addr),
                    entry.aps_counter,
                );
                if entry.on_air {
                    self.consecutive_ack_failures = self.consecutive_ack_failures.saturating_add(1);
                    // A concentrator repairs many-to-one routes on it.
                    self.nwk
                        .note_aps_delivery_failure(zigbee_types::ShortAddress(entry.dst_addr));
                } else {
                    self.unsent_unicasts = self.unsent_unicasts.wrapping_add(1);
                }
            } else {
                entry.retries = entry.retries.saturating_sub(1);
                entry.waiting_since_us = now;
                // The repeat is queued with the hold the child has now.
                #[cfg(feature = "adaptive-indirect")]
                {
                    entry.fetched = false;
                    if let Some(hold_secs) = self
                        .nwk
                        .sleepy_child_hold_secs(zigbee_types::ShortAddress(entry.dst_addr))
                    {
                        entry.queued_here = true;
                        entry.wait_us = APS_ACK_WAIT_DURATION_US + u32::from(hold_secs) * 1_000_000;
                    }
                }
                if !entry.original_frame.is_empty() {
                    log::debug!(
                        "[APS] Retransmit counter={} dst=0x{:04X} retries_left={}",
                        entry.aps_counter,
                        entry.dst_addr,
                        entry.retries,
                    );
                    due.push(index)
                        .expect("one due index per ACK table entry at most");
                }
            }
        }

        // Second pass: build the frames. Re-securing needs `&mut self`
        // (a fresh outgoing frame counter and the MAC's AES backend), so it
        // cannot run while the ACK table is borrowed above.
        let mut retransmit = heapless::Vec::<ApsRetransmission, APS_ACK_TABLE_SIZE>::new();
        for index in due {
            let dst_addr = zigbee_types::ShortAddress(self.ack_table[index].dst_addr);
            let radius = self.ack_table[index].radius;
            let transaction = Some(ApsAckHandle::new(
                dst_addr.0,
                self.ack_table[index].aps_counter,
                self.ack_table[index].generation,
            ));
            let Some(security) = self.ack_table[index].security else {
                let frame = self.ack_table[index].original_frame.clone();
                retransmit
                    .push(ApsRetransmission {
                        dst_addr,
                        radius,
                        frame,
                        transaction,
                    })
                    .expect("retransmission capacity matches the ACK table");
                continue;
            };
            let plaintext = self.ack_table[index].original_frame.clone();
            match self.resecure_retransmission(&security, &plaintext) {
                Some(frame) => {
                    retransmit
                        .push(ApsRetransmission {
                            dst_addr,
                            radius,
                            frame,
                            transaction,
                        })
                        .expect("retransmission capacity matches the ACK table");
                }
                None => {
                    log::error!(
                        "[APS] Cannot re-secure retransmission counter={} dst=0x{:04X}; dropping",
                        self.ack_table[index].aps_counter,
                        self.ack_table[index].dst_addr,
                    );
                    let entry = &mut self.ack_table[index];
                    entry.active = false;
                    entry.original_frame.clear();
                }
            }
        }

        // Fragmented transaction: run its acknowledgement timer and hand out
        // due blocks in the remaining capacity, so a maintenance loop that
        // only sends what this returns also drives fragmentation.
        #[cfg(feature = "fragmentation")]
        {
            self.poll_fragment_tx_timeout();
            while !retransmit.is_full() {
                let Some((dst_addr, _, radius, frame)) = self.next_due_fragment() else {
                    break;
                };
                retransmit
                    .push(ApsRetransmission {
                        dst_addr,
                        radius,
                        frame,
                        transaction: None,
                    })
                    .expect("capacity checked above");
            }
        }
        retransmit
    }

    /// Local endpoints that are members of `group_address`
    /// (R22 §2.2.4.1.2), in group-table order; empty when none.
    ///
    /// A group-addressed [`apsde::ApsdeDataIndication`] reports destination
    /// endpoint `0xFF`; the receiver must hand the ASDU to each endpoint
    /// returned here (and only those).
    pub fn group_member_endpoints(&self, group_address: u16) -> &[u8] {
        self.group_table
            .find(group_address)
            .map(|group| group.endpoint_list.as_slice())
            .unwrap_or(&[])
    }

    /// Reference to the underlying NWK layer.
    pub fn nwk(&self) -> &NwkLayer<M> {
        &self.nwk
    }

    /// Mutable reference to the underlying NWK layer.
    pub fn nwk_mut(&mut self) -> &mut NwkLayer<M> {
        &mut self.nwk
    }

    /// Reference to the APS Information Base.
    pub fn aib(&self) -> &aib::Aib {
        &self.aib
    }

    /// Mutable reference to the APS Information Base.
    pub fn aib_mut(&mut self) -> &mut aib::Aib {
        &mut self.aib
    }

    /// Reference to the binding table.
    pub fn binding_table(&self) -> &binding::BindingTable {
        &self.binding_table
    }

    /// Mutable reference to the binding table.
    pub fn binding_table_mut(&mut self) -> &mut binding::BindingTable {
        &mut self.binding_table
    }

    /// Reference to the group table.
    pub fn group_table(&self) -> &group::GroupTable {
        &self.group_table
    }

    /// Mutable reference to the group table.
    pub fn group_table_mut(&mut self) -> &mut group::GroupTable {
        &mut self.group_table
    }

    /// Reference to APS security state.
    pub fn security(&self) -> &security::ApsSecurity {
        &self.security
    }

    /// Mutable reference to APS security state.
    pub fn security_mut(&mut self) -> &mut security::ApsSecurity {
        &mut self.security
    }

    /// Reference to the fragment reassembly buffer.
    pub fn fragment_rx(&self) -> &fragment::FragmentReassembly {
        &self.fragment_rx
    }

    /// Mutable reference to the fragment reassembly buffer.
    pub fn fragment_rx_mut(&mut self) -> &mut fragment::FragmentReassembly {
        &mut self.fragment_rx
    }
}

/// APS security of a received data frame (`host-passthrough`).
#[cfg(feature = "host-passthrough")]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ApsRxSecurity {
    /// The frame was APS-secured (decrypted with a link key), independently
    /// of NWK security.
    pub aps_secured: bool,
    /// The link key that secured it.
    pub key_source: ApsRxKeySource,
}

/// Link key of an APS-secured data frame (ZRHP `key_source`).
#[cfg(feature = "host-passthrough")]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum ApsRxKeySource {
    /// Not APS-secured.
    #[default]
    None = 0,
    /// A preconfigured global link key (the well-known Trust Center link
    /// key or the distributed-security global key).
    GlobalTrustCenter = 1,
    /// A unique (key-pair entry) Trust Center link key.
    UniqueTrustCenter = 2,
    /// An application link key.
    Application = 3,
}

#[cfg(feature = "host-passthrough")]
impl ApsRxKeySource {
    /// Classify the key that verified a frame.
    pub fn from_origin(origin: Option<security::ApsKeyOrigin>, used_default_key: bool) -> Self {
        match origin {
            None => Self::None,
            Some(_) if used_default_key => Self::GlobalTrustCenter,
            Some(
                security::ApsKeyOrigin::PreconfiguredGlobal
                | security::ApsKeyOrigin::DistributedGlobal,
            ) => Self::GlobalTrustCenter,
            Some(security::ApsKeyOrigin::KeyPair {
                key_type: security::ApsKeyType::ApplicationLinkKey,
                ..
            }) => Self::Application,
            Some(security::ApsKeyOrigin::KeyPair { .. }) => Self::UniqueTrustCenter,
        }
    }
}

/// Per-layer `host-passthrough` receive metadata; zero-sized without it.
#[derive(Clone, Copy)]
struct HostRxSecurity {
    #[cfg(feature = "host-passthrough")]
    last: ApsRxSecurity,
}

impl HostRxSecurity {
    const fn new() -> Self {
        Self {
            #[cfg(feature = "host-passthrough")]
            last: ApsRxSecurity {
                aps_secured: false,
                key_source: ApsRxKeySource::None,
            },
        }
    }
}

/// Record the APS security of the data frame being delivered upward
/// (`host-passthrough`); without the feature no code is generated.
#[cfg(feature = "host-passthrough")]
macro_rules! host_rx_security {
    ($aps:ident, $origin:expr, $used_default:expr) => {
        $aps.host_rx.last = crate::ApsRxSecurity {
            aps_secured: $origin.is_some(),
            key_source: crate::ApsRxKeySource::from_origin($origin, $used_default),
        }
    };
}
#[cfg(not(feature = "host-passthrough"))]
macro_rules! host_rx_security {
    ($aps:ident, $origin:expr, $used_default:expr) => {};
}
pub(crate) use host_rx_security;

/// Network co-processor surface (`host-passthrough`).
#[cfg(feature = "host-passthrough")]
impl<M: MacDriver> ApsLayer<M> {
    /// APS security of the last data frame this layer delivered upward.
    /// Read it while handling that frame's indication.
    pub fn last_rx_security(&self) -> ApsRxSecurity {
        self.host_rx.last
    }

    /// Handle of the acknowledged unicast registered by the last
    /// [`Self::apsde_data_request`] with `ack_request`, while it is tracked.
    ///
    /// Poll it with [`Self::ack_status`]: `Confirmed` once the APS ACK
    /// arrived, `Pending` while retries remain, and `None` once the
    /// transaction ended without an ACK (retries exhausted, tracking evicted
    /// by a newer transaction, or cancelled). Release a confirmed handle with
    /// [`Self::clear_ack_status`].
    pub fn last_ack_handle(&self) -> Option<ApsAckHandle> {
        let generation = match self.next_ack_generation {
            1 => u16::MAX,
            next => next.wrapping_sub(1),
        };
        self.ack_table.iter().find_map(|entry| {
            (entry.active && entry.generation == generation).then_some(ApsAckHandle::new(
                entry.dst_addr,
                entry.aps_counter,
                generation,
            ))
        })
    }
}

#[cfg(test)]
mod write_into_tests {
    use super::*;
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;

    /// `write_into` writes every field: storage poisoned with 0xA5 reads back
    /// as a freshly constructed layer (a skipped field would keep the
    /// poison, which static storage would only hide by being zeroed).
    #[test]
    fn write_into_initializes_every_field_over_poisoned_storage() {
        let mut storage =
            std::boxed::Box::new(core::mem::MaybeUninit::<ApsLayer<MockMac>>::uninit());
        let aps = unsafe {
            core::ptr::write_bytes(
                storage.as_mut_ptr().cast::<u8>(),
                0xA5,
                core::mem::size_of::<ApsLayer<MockMac>>(),
            );
            ApsLayer::write_into(
                storage.as_mut_ptr(),
                MockMac::new([1; 8]),
                DeviceType::Router,
            );
            storage.assume_init_mut()
        };
        assert_eq!(aps.consecutive_ack_failures(), 0);
        assert_eq!(aps.aps_counter, None);
        assert!(aps.binding_table().is_empty());
        assert!(aps.group_table().is_empty());
        assert!(aps.security().key_table().is_empty());
        assert!(aps.take_network_key_join_method().is_none());
        assert!(!aps.take_local_remove_device());
        let nwk = aps.nwk();
        assert_eq!(nwk.device_type(), DeviceType::Router);
        assert!(!nwk.is_joined());
        assert!(nwk.rx_on_when_idle());
        assert!(nwk.neighbor_table().is_empty());
        assert!(nwk.address_map().is_empty());
        assert_eq!(nwk.indirect_queue().pending_children().count(), 0);
        unsafe { storage.assume_init_drop() };
    }
}

//! Production Trust Center policy, key-table, and durable transaction executor.
//!
//! This file keeps the runtime's types, errors and free helpers; the
//! `impl TrustCenterRuntime` items are split by concern into child modules
//! that `use super::*`, so names resolve exactly as here:
//!
//! | Module | Concern |
//! |---|---|
//! | `journal` | construction, global APS counter, journal commit/discard |
//! | `provisioning` | install codes, link keys, application-key policy |
//! | `lifecycle` | restore across the replay barrier, initialize, poll |
//! | `key_rotation` | network-key rotation, Device_annce |
//! | `requests` | Update Device, EZSP keys, Request/Verify Key, actions |
//! | `resume` | resuming journalled work after a restart |
//! | `table` | device table, checkpoints, counters, revocation |
//! | `delivery` | Confirm Key, removals, delivery bookkeeping |

use crate::role::Router;
use crate::security_store::{SecurityStateStore, SecurityStoreError};
use crate::trust_center_store::{
    NetworkKeyRotation, NetworkKeyRotationPhase, PendingApplicationLinkKey,
    PendingTrustCenterLinkKey, PendingUnknownRemoval, PersistentTrustCenterDevice,
    PersistentTrustCenterState, TrustCenterDeviceStore, TrustCenterStoreError,
};
use zigbee_aps::ApsStatus;
#[cfg(not(feature = "global-aps-counter"))]
use zigbee_aps::apsme::ApsFrameCounterReservation;
use zigbee_aps::apsme::{
    ApsmeRequestKeyIndication, ApsmeSecurityIndication, ApsmeUpdateDeviceIndication,
    ApsmeVerifyKeyIndication,
};
use zigbee_aps::security::{ApsKeyType, ApsLinkKeyEntry, DEFAULT_TC_LINK_KEY};
pub use zigbee_bdb::attributes::NetworkKeyUpdateMethod;
use zigbee_bdb::trust_center::{
    MAX_NETWORK_KEY_DELIVERIES, MAX_TRUST_CENTER_DEVICES, TrustCenterAction, TrustCenterError,
    TrustCenterPolicy, TrustCenterTable,
};
use zigbee_mac::MacDriver;
use zigbee_nwk::{DeviceType, NwkStatus};
use zigbee_types::{IeeeAddress, ShortAddress};

mod delivery;
mod journal;
mod key_rotation;
mod lifecycle;
mod provisioning;
#[cfg(not(feature = "global-aps-counter"))]
mod removed_keys;
mod requests;
mod resume;
mod table;

const APS_COUNTER_RESERVATION: u32 = 0x400;
const MICROS_PER_SECOND: u64 = 1_000_000;
const INITIAL_NETWORK_KEY_RETRY_US: u32 = 5_000_000;
// Product policy, not an R22-mandated switch delay.
const NETWORK_KEY_PROPAGATION_DELAY_US: u32 = 30_000_000;
type ZigbeeDevice<M> = crate::ZigbeeDevice<M, Router>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrustCenterDeliveryKind {
    ConfirmKey,
    RemoveDevice,
    ApplicationKeyInitiator,
    ApplicationKeyResponder,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PendingTrustCenterDelivery {
    kind: TrustCenterDeliveryKind,
    address: IeeeAddress,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DeliveryProgress {
    Ready,
    Submitted,
    Busy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrustCenterRuntimeError {
    NotCoordinator,
    NotJoined,
    MissingNetworkKey,
    EntropyUnavailable,
    CounterExhausted,
    KeyTableFull,
    NetworkKeyRotationInProgress,
    NetworkKeyRotationCooldown,
    NetworkKeyRotationNotPrepared,
    NetworkKeyActivationFailed,
    RouterListIncomplete,
    /// The AES engine failed on a key of the EZSP hashed root.
    KeyDerivationFailed,
    Store(TrustCenterStoreError),
    Policy(TrustCenterError),
    Aps(ApsStatus),
    Nwk(NwkStatus),
    Persistence(SecurityStoreError),
}

impl From<TrustCenterStoreError> for TrustCenterRuntimeError {
    fn from(error: TrustCenterStoreError) -> Self {
        Self::Store(error)
    }
}

impl From<TrustCenterError> for TrustCenterRuntimeError {
    fn from(error: TrustCenterError) -> Self {
        Self::Policy(error)
    }
}

impl From<SecurityStoreError> for TrustCenterRuntimeError {
    fn from(error: SecurityStoreError) -> Self {
        Self::Persistence(error)
    }
}

/// Most keys [`TrustCenterRuntime::restore_link_keys`] takes at once.
pub const MAX_RESTORED_TOGETHER: usize = 64;

/// A device's link key as a backup or the host carries it
/// ([`TrustCenterRuntime::restore_link_keys`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkKeyRestore {
    pub address: IeeeAddress,
    pub key: [u8; 16],
    pub origin: zigbee_bdb::trust_center::TrustCenterKeyOrigin,
    pub attributes: zigbee_bdb::trust_center::TrustCenterKeyAttributes,
    /// Parent and short address, where they are known.
    pub location: Option<(IeeeAddress, ShortAddress)>,
    /// The highest APS frame counter already received under this key, which
    /// can be 0: no frame at or below it is accepted. `None`: none was.
    pub incoming_floor: Option<u32>,
    /// Whether it is a router, where the backup says so (a child's).
    pub is_router: Option<bool>,
}

/// The network of [`TrustCenterRuntime::install_database`].
#[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InstalledNetwork {
    pub extended_pan_id: IeeeAddress,
    /// The first outgoing APS counter.
    pub aps_start: u32,
    /// The EZSP hashed link-key root.
    pub hashed_root: Option<zigbee_aps::security::AesKey>,
}

/// Owns the authoritative per-device Trust Center state for one Coordinator.
pub struct TrustCenterRuntime<S> {
    store: S,
    table: TrustCenterTable,
    /// Live state, mutated in place (never cloned: about 23 KiB with
    /// `ncp-capacity`). While `live`, it equals the last durably committed
    /// state: every mutation ends in [`Self::commit`], and an uncommitted
    /// one is dropped by [`Self::discard`].
    state: PersistentTrustCenterState,
    live: bool,
    last_poll_us: u32,
    residual_us: u64,
    network_key_update_elapsed_secs: u64,
    network_key_cooldown_started: Option<u32>,
    last_transport_error: Option<TrustCenterRuntimeError>,
    pending_delivery: Option<PendingTrustCenterDelivery>,
    pending_device_replay_tombstone: Option<IeeeAddress>,
    initialization_pending: bool,
    /// When each network key awaiting delivery was last sent (pacing):
    /// one per running delivery deadline of the table.
    initial_key_attempts: heapless::Vec<(IeeeAddress, u32), MAX_NETWORK_KEY_DELIVERIES>,
    network_key_propagation_started: Option<u32>,
    /// When the pending application link key was staged (or first seen
    /// after a reboot), for [`APPLICATION_LINK_KEY_TIMEOUT_SECS`].
    application_key_since: Option<u32>,
    /// Install-codes-only joining window ([`Self::set_install_codes_only`]):
    /// RAM only, ends when joining closes on this coordinator.
    install_codes_only: bool,
    /// No removed device's key was used with an outgoing counter at or above
    /// this one ([`Self::retain_removed_key_limit`]).
    #[cfg(not(feature = "global-aps-counter"))]
    removed_keys_limit: u32,
    /// Durable global APS reservations committed since construction.
    #[cfg(feature = "global-aps-counter")]
    global_aps_commits: u32,
    /// Decisions reported to a network co-processor host.
    #[cfg(feature = "host-passthrough")]
    host_events: HostEvents,
}

/// Remaining values below which the global APS reservation is extended
/// (`global-aps-counter`): half a reservation, so a burst between two polls
/// never reaches the limit in practice. If it does, sends are refused, never
/// a counter reused.
#[cfg(feature = "global-aps-counter")]
pub const GLOBAL_APS_LOW_WATER: u32 = APS_COUNTER_RESERVATION / 2;

/// State of the global outgoing APS counter for host checkpoints
/// (`EVT_FC_CHECKPOINT{domain = 2}`, `SEC_GET_FRAME_COUNTERS`).
#[cfg(feature = "global-aps-counter")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GlobalApsCheckpoint {
    /// Next value to use.
    pub current: u32,
    /// Durable, exclusive limit; no value at or above it was ever used.
    pub durable_limit: u32,
    /// Reservation commits since start (changes with every new limit).
    pub commits: u32,
}

/// A Trust Center decision for a network co-processor host
/// (`host-passthrough`, ZRHP `EVT_DEVICE_JOINED` / `EVT_DEVICE_LEFT`).
#[cfg(feature = "host-passthrough")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrustCenterHostEvent {
    /// An Update-Device join or rejoin (from a parent router, or from this
    /// coordinator for its own child) was decided.
    Joined {
        device_address: IeeeAddress,
        short_address: ShortAddress,
        /// The reporting parent; this coordinator's own IEEE for its child.
        parent_address: IeeeAddress,
        /// Unsecured join (association), secured rejoin, or Trust Center
        /// (unsecured) rejoin.
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
        /// Admitted (network key sent, or rejoin accepted); `false` when
        /// rejected or removed by policy.
        admitted: bool,
        /// An admitted association whose network key went out under the
        /// device's install-code admission key
        /// ([`TrustCenterRuntime::set_install_key`]).
        install_key: bool,
    },
    /// A parent reported, with Update-Device "device left", that the device
    /// left the network (this coordinator's own IEEE for its own child).
    Left {
        device_address: IeeeAddress,
        short_address: ShortAddress,
        parent_address: IeeeAddress,
    },
    /// The Trust Center removed an admitted device (Remove-Device or Leave
    /// request: a rejected rejoin, an expired join timeout, a failed key
    /// exchange).
    Removed {
        device_address: IeeeAddress,
        short_address: ShortAddress,
        parent_address: IeeeAddress,
    },
    /// Key establishment progressed: the device proved it holds the
    /// network key (its first authenticated Device_annce or Request-Key,
    /// whichever comes first; `result` 0), or answered the unique Trust
    /// Center link key's Verify-Key (`result` 1 verified, 2 failed). A
    /// legacy device that never starts the link-key exchange only gets
    /// `result` 0.
    Authorized {
        device_address: IeeeAddress,
        short_address: ShortAddress,
        result: u8,
        /// The device's key with the Trust Center is its own (`true`:
        /// unique, install-code or provisioned TCLK) or the global default
        /// TCLK.
        unique_link_key: bool,
    },
}

/// Trust Center host events held until the owner drains them.
#[cfg(feature = "host-passthrough")]
pub const TRUST_CENTER_HOST_EVENTS: usize = 8;

#[cfg(feature = "host-passthrough")]
struct HostEvents {
    queue: heapless::Deque<TrustCenterHostEvent, TRUST_CENTER_HOST_EVENTS>,
    dropped: u16,
}

#[cfg(feature = "host-passthrough")]
impl HostEvents {
    const fn new() -> Self {
        Self {
            queue: heapless::Deque::new(),
            dropped: 0,
        }
    }

    fn push(&mut self, event: TrustCenterHostEvent) {
        if self.queue.push_back(event).is_err() {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// `accepted`: a join was admitted, or a departure report accepted;
    /// `install_key`: admitted with an install-code admission key.
    fn update_device(
        &mut self,
        indication: ApsmeUpdateDeviceIndication,
        accepted: bool,
        install_key: bool,
    ) {
        let event = if indication.status == zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft {
            if !accepted {
                return;
            }
            TrustCenterHostEvent::Left {
                device_address: indication.device_address,
                short_address: indication.device_short_address,
                parent_address: indication.source_address,
            }
        } else {
            TrustCenterHostEvent::Joined {
                device_address: indication.device_address,
                short_address: indication.device_short_address,
                parent_address: indication.source_address,
                status: indication.status,
                admitted: accepted,
                install_key: accepted && install_key,
            }
        };
        self.push(event);
    }
}

#[cfg(feature = "host-passthrough")]
impl<S> TrustCenterRuntime<S> {
    /// Oldest Trust Center decision for the host (`host-passthrough`).
    pub fn take_host_event(&mut self) -> Option<TrustCenterHostEvent> {
        self.host_events.queue.pop_front()
    }

    /// Host events lost because the queue was full, since the last call.
    pub fn take_host_events_dropped(&mut self) -> u16 {
        core::mem::take(&mut self.host_events.dropped)
    }
}

/// How long the single pending application link key may wait for both
/// deliveries before it is dropped (the partners then ask again).
pub const APPLICATION_LINK_KEY_TIMEOUT_SECS: u32 = 60;

/// Pending-transaction flags of one device in `resume_pending`.
const PENDING_REMOVAL: u8 = 0x01;
const PENDING_NETWORK_KEY: u8 = 0x02;
const PENDING_LINK_KEY: u8 = 0x04;
const PENDING_CONFIRM_KEY: u8 = 0x08;

/// The live state, if any (a field-level borrow, so the other runtime
/// fields stay usable).
fn live_ref(state: &PersistentTrustCenterState, live: bool) -> Option<&PersistentTrustCenterState> {
    if live { Some(state) } else { None }
}

/// The live state for an in-place mutation, which must end in
/// `TrustCenterRuntime::commit`, or in `TrustCenterRuntime::discard` when
/// an error follows the first change.
fn live_mut(
    state: &mut PersistentTrustCenterState,
    live: bool,
) -> Result<&mut PersistentTrustCenterState, TrustCenterRuntimeError> {
    if live {
        Ok(state)
    } else {
        Err(TrustCenterRuntimeError::NotJoined)
    }
}

fn sync_live_counters<M: MacDriver>(
    state: &mut PersistentTrustCenterState,
    device: &ZigbeeDevice<M>,
) -> bool {
    let mut changed = false;
    for stored in state.devices_mut() {
        let Some(entry) = device
            .aps()
            .security()
            .find_key(&stored.device.ieee_address, ApsKeyType::TrustCenterLinkKey)
        else {
            continue;
        };
        #[cfg(not(feature = "global-aps-counter"))]
        {
            let limit = entry.outgoing_frame_counter_limit();
            let outgoing_frame_counter =
                entry.outgoing_frame_counter().min(limit.saturating_sub(1));
            if stored.outgoing_frame_counter != outgoing_frame_counter {
                stored.outgoing_frame_counter = outgoing_frame_counter;
                changed = true;
            }
            if stored.outgoing_frame_counter_limit != limit {
                stored.outgoing_frame_counter_limit = limit;
                changed = true;
            }
        }
        if stored.incoming_frame_counter != entry.incoming_frame_counter {
            stored.incoming_frame_counter = entry.incoming_frame_counter;
            changed = true;
        }
        if stored.incoming_frame_counter_valid != entry.incoming_frame_counter_valid {
            stored.incoming_frame_counter_valid = entry.incoming_frame_counter_valid;
            changed = true;
        }
    }
    changed
}

fn validate_coordinator<M: MacDriver>(
    device: &ZigbeeDevice<M>,
) -> Result<IeeeAddress, TrustCenterRuntimeError> {
    if device.device_type() != DeviceType::Coordinator {
        return Err(TrustCenterRuntimeError::NotCoordinator);
    }
    if !device.is_joined() {
        return Err(TrustCenterRuntimeError::NotJoined);
    }
    let extended_pan_id = device.aps().nwk().nib().extended_pan_id;
    if extended_pan_id == [0u8; 8] || extended_pan_id == [0xFFu8; 8] {
        return Err(TrustCenterRuntimeError::NotJoined);
    }
    Ok(extended_pan_id)
}

#[cfg(not(feature = "global-aps-counter"))]
fn reserve_restored_ranges(
    state: &mut PersistentTrustCenterState,
) -> Result<(), TrustCenterRuntimeError> {
    for stored in state.devices_mut() {
        let start = stored.outgoing_frame_counter_limit;
        stored.outgoing_frame_counter = start;
        stored.outgoing_frame_counter_limit = reserve_end(start)?;
        if let Some(pending) = stored.pending_link_key.as_mut() {
            let start = pending.outgoing_frame_counter_limit;
            pending.outgoing_frame_counter = start;
            pending.outgoing_frame_counter_limit = reserve_end(start)?;
        }
    }
    Ok(())
}

/// Lowest safe value of the global APS counter: at or above every value any
/// key could have used — the durable global limit (raised to the highest
/// per-key one of the journal when it was read), the per-key limits of the
/// application keys, the live global counter, and the NWK limit (the
/// preconfigured global keys used the NWK counter before migration).
#[cfg(feature = "global-aps-counter")]
fn global_aps_start<M: MacDriver>(
    state: &PersistentTrustCenterState,
    device: &ZigbeeDevice<M>,
) -> u32 {
    let mut start = state
        .global_aps_limit()
        .max(device.aps().security().noted_outgoing_limit());
    if let Some(live) = device.aps().security().global_outgoing_counter() {
        start = start.max(live.current);
    }
    start.max(device.aps().nwk().nib().outgoing_frame_counter_limit)
}

fn reserve_end(start: u32) -> Result<u32, TrustCenterRuntimeError> {
    start
        .checked_add(APS_COUNTER_RESERVATION)
        .ok_or(TrustCenterRuntimeError::CounterExhausted)
}

/// The device type of a restored child of this node, from the restored
/// child table (`location` names this node as its parent and the NWK holds
/// it as an authenticated child). It stands in for the type a Device_annce
/// would have taught the Trust Center: a restored member that has not
/// announced itself yet still counts as a member when a restart interrupts
/// the network-key delivery of its Trust Center rejoin
/// ([`TrustCenterRuntime::restore_before_replay`]). `None` for any other
/// device (its type is unknown until it announces itself).
fn restored_child_type<M: MacDriver>(
    device: &ZigbeeDevice<M>,
    address: &IeeeAddress,
    location: Option<(IeeeAddress, ShortAddress)>,
) -> Option<bool> {
    let nwk = device.aps().nwk();
    location
        .filter(|(parent, _)| *parent == nwk.nib().ieee_address)
        .and_then(|_| {
            nwk.neighbor_table().children().find(|entry| {
                entry.ieee_address == *address
                    && entry.relationship == zigbee_nwk::neighbor::Relationship::Child
            })
        })
        .map(|entry| entry.device_type == zigbee_nwk::neighbor::NeighborDeviceType::Router)
}

/// A device with an unknown key still gets an APS entry, under its private
/// key: without one, APS would fall back to the default global key for it
/// in both directions.
fn needs_private_key(entry: &zigbee_bdb::trust_center::TrustCenterDevice) -> bool {
    !entry.link_key_known() && (entry.link_key == [0; 16] || entry.link_key == DEFAULT_TC_LINK_KEY)
}

/// `EVT_DEVICE_AUTHORIZED.link_key_type`: the device was admitted under a
/// key of its own (install code, provisioned, generated, derived), not the
/// default global key.
#[cfg(feature = "host-passthrough")]
fn holds_unique_link_key(entry: &zigbee_bdb::trust_center::TrustCenterDevice) -> bool {
    entry.key_origin != zigbee_bdb::trust_center::TrustCenterKeyOrigin::DefaultGlobal
}

/// A key for a device whose real key is unknown: random, held by nobody
/// else, never exported or transported (`TrustCenterKeyOrigin::Unknown`).
fn private_unknown_key<M: MacDriver>(
    device: &mut ZigbeeDevice<M>,
) -> Result<[u8; 16], TrustCenterRuntimeError> {
    let mut key = [0u8; 16];
    device
        .mac_mut()
        .fill_random(&mut key)
        .map_err(|_| TrustCenterRuntimeError::EntropyUnavailable)?;
    if key == [0; 16] || key == DEFAULT_TC_LINK_KEY {
        return Err(TrustCenterRuntimeError::EntropyUnavailable);
    }
    Ok(key)
}

/// A network key still to be delivered gets its deadline again (the table
/// keeps it in RAM only): a whole join timeout from now, then the admission
/// ends as it would have.
///
/// A device with a verified key, or one whose device type is known, is a
/// member: it only stops being sent it. The type is known from its
/// announcement in its membership (a member's Trust Center rejoin keeps it, see
/// `upsert_table_device`) or, for a child of this node restored from a backup,
/// from the restored child table (`restored_child_type`). A new admission has
/// no known type and is removed at the deadline. (A restored device that is no
/// child of this node and has not announced itself yet, with a key that is not
/// verified, counts as a new admission here.)
///
/// Without a free place the key is not sent again
/// (`TrustCenterRuntime::resume_network_key` ends the intent).
fn rearm_network_key_delivery(
    table: &mut TrustCenterTable,
    stored: &PersistentTrustCenterDevice,
    join_timeout: u8,
) {
    if !stored.network_key_pending {
        return;
    }
    let member = stored.device.key_attributes
        == zigbee_bdb::trust_center::TrustCenterKeyAttributes::Verified
        || stored.is_router.is_some();
    if !table.arm_network_key_delivery(&stored.device.ieee_address, join_timeout, member) {
        log::warn!("[TC] No delivery deadline free for a restored network key");
    }
}

fn install_key<M: MacDriver>(
    device: &mut ZigbeeDevice<M>,
    stored: &PersistentTrustCenterDevice,
) -> Result<(), TrustCenterRuntimeError> {
    let mut key = stored.device.link_key;
    if needs_private_key(&stored.device) {
        // A journal entry without its private key (never written by this
        // runtime): a fresh one, for this boot only.
        key = private_unknown_key(device)?;
    }
    #[cfg(not(feature = "global-aps-counter"))]
    let mut outgoing = stored.outgoing_frame_counter;
    let mut incoming = stored
        .incoming_frame_counter_valid
        .then_some(stored.incoming_frame_counter);
    // The live counters run ahead of the stored ones until the next
    // checkpoint: the same key never goes back.
    if let Some(live) = device
        .aps()
        .security()
        .find_key(&stored.device.ieee_address, ApsKeyType::TrustCenterLinkKey)
        .filter(|live| live.key == key)
    {
        #[cfg(not(feature = "global-aps-counter"))]
        {
            let last = stored.outgoing_frame_counter_limit.saturating_sub(1);
            outgoing = outgoing.max(live.outgoing_frame_counter().min(last));
        }
        incoming = incoming.max(
            live.incoming_frame_counter_valid
                .then_some(live.incoming_frame_counter),
        );
    }
    #[cfg(not(feature = "global-aps-counter"))]
    let (current, limit) = {
        let reservation =
            ApsFrameCounterReservation::new(outgoing, stored.outgoing_frame_counter_limit)
                .ok_or(TrustCenterRuntimeError::CounterExhausted)?;
        (reservation.current(), reservation.limit())
    };
    #[cfg(feature = "global-aps-counter")]
    let (current, limit) = (0, 0);
    let entry = ApsLinkKeyEntry::new(
        stored.device.ieee_address,
        key,
        ApsKeyType::TrustCenterLinkKey,
        current,
        limit,
        incoming.unwrap_or(0),
        incoming.is_some(),
    );
    device
        .aps_mut()
        .security_mut()
        .add_key(entry)
        .map_err(|_| TrustCenterRuntimeError::KeyTableFull)
}

#[cfg(test)]
mod tests;

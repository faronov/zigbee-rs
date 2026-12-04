//! Production Trust Center policy, key-table, and durable transaction executor.

use crate::role::Router;
use crate::security_store::{SecurityStateStore, SecurityStoreError};
use crate::trust_center_store::{
    NetworkKeyRotation, NetworkKeyRotationPhase, PendingApplicationLinkKey,
    PendingTrustCenterLinkKey, PendingUnknownRemoval, PersistentTrustCenterDevice,
    PersistentTrustCenterState, TrustCenterDeviceStore, TrustCenterStoreError,
};
use zigbee_aps::ApsStatus;
use zigbee_aps::apsme::{
    ApsFrameCounterReservation, ApsmeRequestKeyIndication, ApsmeSecurityIndication,
    ApsmeUpdateDeviceIndication, ApsmeVerifyKeyIndication,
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

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    pub fn new(store: S) -> Self {
        Self {
            store,
            table: TrustCenterTable::new(),
            state: PersistentTrustCenterState::new([0; 8]),
            live: false,
            last_poll_us: 0,
            residual_us: 0,
            network_key_update_elapsed_secs: 0,
            network_key_cooldown_started: None,
            last_transport_error: None,
            pending_delivery: None,
            pending_device_replay_tombstone: None,
            initialization_pending: false,
            initial_key_attempts: heapless::Vec::new(),
            network_key_propagation_started: None,
            application_key_since: None,
            install_codes_only: false,
            #[cfg(feature = "global-aps-counter")]
            global_aps_commits: 0,
            #[cfg(feature = "host-passthrough")]
            host_events: HostEvents::new(),
        }
    }

    /// [`Self::new`] directly into caller-provided (normally static)
    /// storage: the device table and the persisted state (about 40 KiB
    /// together with `ncp-capacity`) are initialized in place instead of
    /// being built on the stack and moved.
    ///
    /// # Safety
    /// `slot` must point to valid, properly aligned, uninitialized storage for `Self`.
    pub unsafe fn write_into(slot: *mut Self, store: S) {
        // Every field is written below; a new field must be added there.
        let _exhaustive = |runtime: &Self| {
            let Self {
                store: _,
                table: _,
                state: _,
                live: _,
                last_poll_us: _,
                residual_us: _,
                network_key_update_elapsed_secs: _,
                network_key_cooldown_started: _,
                last_transport_error: _,
                pending_delivery: _,
                pending_device_replay_tombstone: _,
                initialization_pending: _,
                initial_key_attempts: _,
                network_key_propagation_started: _,
                application_key_since: _,
                install_codes_only: _,
                #[cfg(feature = "global-aps-counter")]
                    global_aps_commits: _,
                #[cfg(feature = "host-passthrough")]
                    host_events: _,
            } = runtime;
        };
        unsafe {
            core::ptr::addr_of_mut!((*slot).store).write(store);
            TrustCenterTable::write_into(core::ptr::addr_of_mut!((*slot).table));
            PersistentTrustCenterState::write_into(core::ptr::addr_of_mut!((*slot).state), [0; 8]);
            core::ptr::addr_of_mut!((*slot).live).write(false);
            core::ptr::addr_of_mut!((*slot).last_poll_us).write(0);
            core::ptr::addr_of_mut!((*slot).residual_us).write(0);
            core::ptr::addr_of_mut!((*slot).network_key_update_elapsed_secs).write(0);
            core::ptr::addr_of_mut!((*slot).network_key_cooldown_started).write(None);
            core::ptr::addr_of_mut!((*slot).last_transport_error).write(None);
            core::ptr::addr_of_mut!((*slot).pending_delivery).write(None);
            core::ptr::addr_of_mut!((*slot).pending_device_replay_tombstone).write(None);
            core::ptr::addr_of_mut!((*slot).initialization_pending).write(false);
            core::ptr::addr_of_mut!((*slot).initial_key_attempts).write(heapless::Vec::new());
            core::ptr::addr_of_mut!((*slot).network_key_propagation_started).write(None);
            core::ptr::addr_of_mut!((*slot).application_key_since).write(None);
            core::ptr::addr_of_mut!((*slot).install_codes_only).write(false);
            #[cfg(feature = "global-aps-counter")]
            core::ptr::addr_of_mut!((*slot).global_aps_commits).write(0);
            #[cfg(feature = "host-passthrough")]
            core::ptr::addr_of_mut!((*slot).host_events).write(HostEvents::new());
        }
    }

    /// The global outgoing APS counter, once a reservation is installed.
    #[cfg(feature = "global-aps-counter")]
    pub fn global_aps_counter<M: MacDriver>(
        &self,
        device: &ZigbeeDevice<M>,
    ) -> Option<GlobalApsCheckpoint> {
        let live = device.aps().security().global_outgoing_counter()?;
        let durable_limit = live_ref(&self.state, self.live)?.global_aps_limit();
        Some(GlobalApsCheckpoint {
            current: live.current,
            durable_limit,
            commits: self.global_aps_commits,
        })
    }

    /// The highest global outgoing APS counter any key may have used: the
    /// live state, or (closed runtime) the journal read in place into the
    /// state buffer, which stays closed. A caller that wipes and installs a
    /// network with the same keys (an NCP restore) floors the new counter
    /// here so no key/counter pair is reused. 0 without a journal.
    #[cfg(feature = "global-aps-counter")]
    pub fn outgoing_aps_bound<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
    ) -> Result<u32, TrustCenterRuntimeError> {
        if self.live {
            return Ok(global_aps_start(&self.state, device));
        }
        if self.store.load_into(&mut self.state)? {
            let bound = global_aps_start(&self.state, device);
            // Scratch only: initialization reloads and resets it.
            self.state.reset([0; 8]);
            Ok(bound)
        } else {
            self.state.reset([0; 8]);
            Ok(0)
        }
    }

    /// Raise the global outgoing APS counter to at least `floor` (a host
    /// checkpoint floor or a restore start) and durably reserve a range
    /// above it before any further APS-secured transmission.
    #[cfg(feature = "global-aps-counter")]
    pub fn raise_global_aps_floor<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        floor: u32,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let live = device.aps().security().global_outgoing_counter();
        let current = live.map_or(0, |counter| counter.current);
        if live.is_some() && floor <= current {
            return Ok(());
        }
        let state = live_ref(&self.state, self.live).ok_or(TrustCenterRuntimeError::NotJoined)?;
        let start = floor.max(current).max(state.global_aps_limit());
        self.commit_global_aps(device, start, reserve_end(start)?)
    }

    /// Keep a global APS reservation installed and ahead of use: re-install
    /// one from the durable limit if it was dropped, extend it when fewer
    /// than [`GLOBAL_APS_LOW_WATER`] values remain.
    #[cfg(feature = "global-aps-counter")]
    fn maintain_global_aps_reservation<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_ref(&self.state, self.live).ok_or(TrustCenterRuntimeError::NotJoined)?;
        match device.aps().security().global_outgoing_counter() {
            None => {
                let start = global_aps_start(state, device);
                self.commit_global_aps(device, start, reserve_end(start)?)
            }
            Some(counter)
                if counter.limit.saturating_sub(counter.current) <= GLOBAL_APS_LOW_WATER =>
            {
                let limit = reserve_end(counter.current)?.max(counter.limit);
                self.commit_global_aps(device, counter.current, limit)
            }
            Some(_) => Ok(()),
        }
    }

    /// Durably commit `limit`, then install `start..limit` as the live
    /// reservation. Nothing is installed if the commit fails.
    #[cfg(feature = "global-aps-counter")]
    fn commit_global_aps<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        start: u32,
        limit: u32,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        if !state.set_global_aps_limit(limit) {
            return Err(TrustCenterRuntimeError::CounterExhausted);
        }
        self.commit()?;
        self.global_aps_commits = self.global_aps_commits.wrapping_add(1);
        if !device
            .aps_mut()
            .security_mut()
            .set_global_outgoing_counter(start, limit)
        {
            return Err(TrustCenterRuntimeError::CounterExhausted);
        }
        Ok(())
    }

    #[cfg(test)]
    fn live_state(&self) -> Option<&PersistentTrustCenterState> {
        live_ref(&self.state, self.live)
    }

    pub const fn is_initialized(&self) -> bool {
        self.live && !self.initialization_pending
    }

    /// Durably commit the live state after an in-place mutation. A failed
    /// store re-synchronises the live state from the journal
    /// ([`Self::discard`]), so RAM never runs ahead of flash.
    fn commit(&mut self) -> Result<(), TrustCenterRuntimeError> {
        if let Err(error) = self.store.store(&self.state) {
            self.discard();
            return Err(error.into());
        }
        Ok(())
    }

    /// Drop an uncommitted in-place mutation of the live state by reloading
    /// the last durably committed state into it (in place). If that is not
    /// possible the runtime closes: it is not initialized until the next
    /// [`Self::initialize_with_security_store`] restores everything.
    fn discard(&mut self) {
        if !self.live {
            return;
        }
        let extended_pan_id = self.state.extended_pan_id();
        let reloaded = matches!(self.store.load_into(&mut self.state), Ok(true))
            && self.state.matches_network(&extended_pan_id);
        if !reloaded {
            log::error!("[TC] Trust Center state reload failed; re-initialization required");
            self.live = false;
        }
    }

    pub fn store(&self) -> &S {
        &self.store
    }

    /// Re-store the live state when the journal asks for it
    /// ([`TrustCenterDeviceStore::wants_compaction`]): the live state is
    /// the durable one (every mutation commits before it is published), so
    /// this only moves it into the pre-erased spare sector. Returns whether
    /// it stored. Call it only in a quiet window.
    #[cfg(feature = "journal-pre-erase")]
    pub fn compact_journal(&mut self) -> Result<bool, TrustCenterRuntimeError> {
        if !self.is_initialized() || !self.store.wants_compaction() {
            return Ok(false);
        }
        if let Err(error) = self.store.compact(&self.state) {
            self.discard();
            return Err(error.into());
        }
        Ok(true)
    }

    pub fn store_mut(&mut self) -> &mut S {
        &mut self.store
    }

    pub fn table(&self) -> &TrustCenterTable {
        &self.table
    }
    /// Provision and durably install an install-code-derived key before join.
    pub fn provision_install_code<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        install_code: &[u8],
    ) -> Result<[u8; 16], TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let key = self
            .table
            .provision_install_code(device.mac_mut(), address, install_code)?;
        self.upsert_table_device(device, &address, false)?;
        Ok(key)
    }

    /// Add, replace or (`ttl_secs` 0) remove the install-code admission key
    /// of `address` (ZRHP `SEC_SET_INSTALL_KEY`): while it exists, a MAC
    /// association of `address` is admitted with `key` instead of the
    /// well-known key
    /// ([`TrustCenterTable::set_install_key`](zigbee_bdb::trust_center::TrustCenterTable::set_install_key)).
    /// RAM only: a re-initialization, [`Self::clear`] and a reboot drop every
    /// entry. Needs the network up.
    pub fn set_install_key<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        address: IeeeAddress,
        key: [u8; 16],
        ttl_secs: u32,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        self.table.set_install_key(address, key, ttl_secs)?;
        // Never the key.
        if ttl_secs == 0 {
            log::info!("[TC] Install key for {:02X?} removed", address);
        } else {
            log::info!("[TC] Install key for {:02X?}: {} s", address, ttl_secs);
        }
        Ok(())
    }

    /// Open (`true`) or end the install-codes-only joining policy: while it
    /// is on and joining is open on this coordinator, a MAC association is
    /// admitted only for a device with an admission key
    /// ([`Self::set_install_key`]) or a key provisioned from an install code
    /// ([`TrustCenterInstallCodePolicy::Required`](zigbee_bdb::attributes::TrustCenterInstallCodePolicy::Required)
    /// for associations); rejoins are decided as before. It ends by itself
    /// once joining closes. Volatile: not a BDB attribute, not persisted.
    pub fn set_install_codes_only(&mut self, enabled: bool) {
        self.install_codes_only = enabled;
    }

    /// Whether the install-codes-only joining policy is on.
    pub const fn install_codes_only(&self) -> bool {
        self.install_codes_only
    }

    /// End the install-codes-only policy once joining is closed.
    fn end_closed_install_codes_window<M: MacDriver>(&mut self, device: &ZigbeeDevice<M>) {
        if self.install_codes_only && !device.aps().nwk().nib().permit_joining {
            log::info!("[TC] Joining closed: install-codes-only policy ended");
            self.install_codes_only = false;
        }
    }

    /// Provision an application-supplied unique TCLK before join.
    pub fn provision_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        key: [u8; 16],
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        self.table.provision_link_key(
            address,
            key,
            zigbee_bdb::trust_center::TrustCenterKeyOrigin::ApplicationProvisioned,
        )?;
        self.upsert_table_device(device, &address, false)
    }

    /// Restore a device's link key from a backup with its origin,
    /// verification state and location
    /// ([`zigbee_bdb::trust_center::TrustCenterTable::restore_link_key`]).
    pub fn restore_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        key: [u8; 16],
        origin: zigbee_bdb::trust_center::TrustCenterKeyOrigin,
        attributes: zigbee_bdb::trust_center::TrustCenterKeyAttributes,
        location: Option<(IeeeAddress, ShortAddress)>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        // A device restored without its key gets a private one (see
        // `TrustCenterKeyOrigin::Unknown`), never the caller's.
        let key = if origin == zigbee_bdb::trust_center::TrustCenterKeyOrigin::Unknown {
            private_unknown_key(device)?
        } else {
            key
        };
        self.table
            .restore_link_key(address, key, origin, attributes, location)?;
        let child_type = restored_child_type(device, &address, location);
        self.upsert_table_device_typed(device, &address, false, child_type)
    }

    /// Forget a device at the host's request (`TBL_INVALIDATE`, spec 8.3
    /// I5): its Trust Center record and unique link key are durably dropped
    /// without sending anything on air. `Ok(false)` when it was unknown.
    pub fn forget_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<bool, TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        if self.table.device(&address).is_none() {
            return Ok(false);
        }
        self.revoke(device, &address)?;
        Ok(true)
    }

    /// Add one directional application-link-key request pair to the durable allowlist.
    pub fn allow_application_key_request<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        initiator_address: IeeeAddress,
        responder_address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let state = live_mut(&mut self.state, self.live)?;
        // The entry is pushed before validation: drop it on a refusal.
        if let Err(error) =
            state.allow_application_key_request(initiator_address, responder_address)
        {
            self.discard();
            return Err(error.into());
        }
        self.commit()
    }

    /// Remove one directional pair from the durable application-key allowlist.
    pub fn deny_application_key_request<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        initiator_address: &IeeeAddress,
        responder_address: &IeeeAddress,
    ) -> Result<bool, TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let state = live_mut(&mut self.state, self.live)?;
        let removed = state.deny_application_key_request(initiator_address, responder_address);
        if removed {
            self.commit()?;
        }
        Ok(removed)
    }

    pub fn has_pending_transactions(&self) -> bool {
        live_ref(&self.state, self.live).is_some_and(|state| {
            state.rotation().is_some()
                || state.pending_application_key().is_some()
                || !state.pending_unknown_removals().is_empty()
                || state.devices().iter().any(|stored| {
                    stored.network_key_pending
                        || stored.pending_link_key.is_some()
                        || stored.confirm_key_pending.is_some()
                        || stored.removal_pending
                })
        })
    }

    pub const fn last_transport_error(&self) -> Option<TrustCenterRuntimeError> {
        self.last_transport_error
    }

    /// Return a TC removal that must be executed through the local parent's
    /// crash-safe child journal before the TC record is revoked.
    pub fn pending_local_child_removal<M: MacDriver>(
        &self,
        device: &ZigbeeDevice<M>,
    ) -> Option<IeeeAddress> {
        let local_ieee = device.aps().nwk().nib().ieee_address;
        live_ref(&self.state, self.live)
            .and_then(|state| {
                state.devices().iter().find_map(|stored| {
                    (stored.removal_pending
                        && stored.device.parent_address == local_ieee
                        && device
                            .aps()
                            .nwk()
                            .known_child_by_ieee(&stored.device.ieee_address)
                            .is_some())
                    .then_some(stored.device.ieee_address)
                })
            })
            .or_else(|| {
                live_ref(&self.state, self.live)?
                    .pending_unknown_removals()
                    .iter()
                    .find_map(|pending| {
                        (pending.parent_address == local_ieee
                            && device
                                .aps()
                                .nwk()
                                .known_child_by_ieee(&pending.device_address)
                                .is_some())
                        .then_some(pending.device_address)
                    })
            })
    }

    /// Restore the network-bound database, reserve fresh counter ranges, and
    /// install every live key without transmitting or accepting transactions.
    ///
    /// The caller must restore the durable replay journal and then call
    /// [`Self::resume_after_replay_restore`] before exposing the coordinator
    /// receive loop.
    fn restore_before_replay<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        // Close the barrier before the first fallible operation, including a
        // re-initialization of a previously live runtime. A partial key-table
        // restore must never be mistaken for a completed restore.
        self.initialization_pending = true;
        self.live = false;
        self.install_codes_only = false;
        self.cancel_delivery();
        self.initial_key_attempts.clear();
        self.network_key_propagation_started = None;
        let extended_pan_id = validate_coordinator(device)?;
        // Decode straight into the (not yet live) state: no by-value copy.
        if self.store.load_into(&mut self.state)? {
            if !self.state.matches_network(&extended_pan_id) {
                self.store.clear()?;
                self.state.reset(extended_pan_id);
            }
        } else {
            self.state.reset(extended_pan_id);
        }
        let state = &mut self.state;
        self.table.clear();
        let join_timeout = device.bdb().attributes().trust_center_node_join_timeout;
        for stored in state.devices() {
            self.table.restore_device(stored.device)?;
            if let Some(pending) = stored.pending_link_key {
                self.table.install_generated_trust_center_link_key(
                    stored.device.ieee_address,
                    pending.key,
                    stored.device.join_timeout_remaining_secs.max(1),
                )?;
            }
            // A network key still to be delivered gets its deadline again
            // (the table keeps it in RAM only): a whole join timeout from
            // the restart, then the admission ends as without the restart.
            // A device with a verified key, or one whose device type is
            // known, is a member: it only stops being sent it. The type is
            // known from its announcement in its membership (a member's
            // Trust Center rejoin keeps it, see `upsert_table_device`) or,
            // for a child of this node restored from a backup, from the
            // restored child table (`restored_child_type`). A new admission
            // has no known type and is removed at the deadline. (A restored
            // device that is no child of this node and has not announced
            // itself yet, with a key that is not verified, counts as a new
            // admission here.)
            // Without a free place the key is not sent again
            // ([`Self::resume_network_key`] ends the intent).
            if stored.network_key_pending {
                let member = stored.device.key_attributes
                    == zigbee_bdb::trust_center::TrustCenterKeyAttributes::Verified
                    || stored.is_router.is_some();
                if !self.table.arm_network_key_delivery(
                    &stored.device.ieee_address,
                    join_timeout,
                    member,
                ) {
                    log::warn!("[TC] No delivery deadline free for a restored network key");
                }
            }
        }
        reserve_restored_ranges(state)?;
        // Global APS counter: resume at (or migrate to) the highest value any
        // key could have used, reserved in the same atomic journal write as
        // the restored per-key ranges.
        #[cfg(feature = "global-aps-counter")]
        let global_start = {
            let start = global_aps_start(state, device);
            if !state.set_global_aps_limit(reserve_end(start)?) {
                return Err(TrustCenterRuntimeError::CounterExhausted);
            }
            start
        };
        self.store.store(state)?;
        for stored in state.devices() {
            install_key(device, stored)?;
        }
        #[cfg(feature = "global-aps-counter")]
        {
            self.global_aps_commits = self.global_aps_commits.wrapping_add(1);
            if !device
                .aps_mut()
                .security_mut()
                .set_global_outgoing_counter(global_start, state.global_aps_limit())
            {
                return Err(TrustCenterRuntimeError::CounterExhausted);
            }
        }
        self.live = true;
        self.last_poll_us = device.mac().monotonic_micros();
        self.residual_us = 0;
        self.network_key_update_elapsed_secs = 0;
        self.network_key_cooldown_started = device
            .aps()
            .nwk()
            .security()
            .secondary_key()
            .is_some()
            .then_some(self.last_poll_us);
        self.last_transport_error = None;
        Ok(())
    }

    /// Resume durable Trust Center transactions after replay floors have been
    /// re-applied against the restored per-device keys.
    async fn resume_after_replay_restore<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        if !self.live {
            return Err(TrustCenterRuntimeError::NotJoined);
        }
        if !self.initialization_pending {
            return Ok(());
        }
        // A successful pending Confirm-Key may represent a key replacement.
        // The composition root must first tombstone replay state against the
        // fully restored Trust Center key table, so initialization resumes all
        // other transactions but defers Confirm-Key transmission to `poll`.
        self.resume_pending(device, false).await?;
        self.initialization_pending = false;
        Ok(())
    }

    /// Restore all TC keys and reservations, re-apply the authoritative replay
    /// journal, then resume transactions. No await/transmit occurs before the
    /// replay barrier. Failure leaves `poll` and indications disabled.
    pub async fn initialize_with_security_store<M: MacDriver, R: SecurityStateStore>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        replay_store: &mut R,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.restore_before_replay(device)?;
        device.restore_incoming_replay_state(replay_store)?;
        if live_ref(&self.state, self.live)
            .and_then(PersistentTrustCenterState::rotation)
            .is_some_and(|rotation| {
                rotation.method == NetworkKeyUpdateMethod::Broadcast
                    && rotation.phase != NetworkKeyRotationPhase::Activating
            })
            && !device.begin_network_key_forwarding(replay_store)?
        {
            return Err(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared);
        }
        self.resume_after_replay_restore(device).await
    }

    // Unit fixtures without an external replay log still use the very same
    // initialization path. There is no journal-bypassing production API.
    #[cfg(test)]
    async fn initialize<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.initialize_with_security_store(
            device,
            &mut crate::security_store::RamSecurityStateStore::new(),
        )
        .await
    }

    pub fn clear<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        if let Some(state) = live_ref(&self.state, self.live) {
            for stored in state.devices() {
                device
                    .aps_mut()
                    .security_mut()
                    .remove_key(&stored.device.ieee_address, ApsKeyType::TrustCenterLinkKey);
            }
        }
        self.table.clear();
        self.live = false;
        self.install_codes_only = false;
        self.last_poll_us = 0;
        self.residual_us = 0;
        self.network_key_update_elapsed_secs = 0;
        self.network_key_cooldown_started = None;
        self.last_transport_error = None;
        self.pending_device_replay_tombstone = None;
        self.initialization_pending = false;
        self.initial_key_attempts.clear();
        self.network_key_propagation_started = None;
        self.cancel_delivery();
        #[cfg(feature = "host-passthrough")]
        {
            self.host_events = HostEvents::new();
        }
        self.store.clear()?;
        Ok(())
    }

    /// Execute one authenticated APS security command indication.
    pub async fn handle_indication<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        indication: ApsmeSecurityIndication,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        #[cfg(feature = "global-aps-counter")]
        self.maintain_global_aps_reservation(device)?;
        self.checkpoint_live_counters(device)?;
        let mut policy = TrustCenterPolicy::from_attributes(device.bdb().attributes());
        policy.allow_joins &= device.aps().nwk().nib().permit_joining;
        self.end_closed_install_codes_window(device);
        if self.install_codes_only
            && matches!(
                indication,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    status: zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                    ..
                })
            )
        {
            policy.install_codes = zigbee_bdb::attributes::TrustCenterInstallCodePolicy::Required;
        }
        match indication {
            ApsmeSecurityIndication::UpdateDevice(indication) => {
                self.handle_update_device(device, policy, indication)
                    .await?;
            }
            ApsmeSecurityIndication::RequestKey(indication) => {
                self.complete_initial_network_key(indication.source_address)?;
                self.handle_request_key(device, policy, indication).await?;
            }
            ApsmeSecurityIndication::VerifyKey(indication) => {
                self.handle_verify_key(device, indication).await?;
            }
            ApsmeSecurityIndication::RemoveDevice(indication) => {
                log::warn!(
                    "[TC] Ignoring unauthorized Remove-Device from {:02X?} for {:02X?}",
                    indication.source_address,
                    indication.child_address
                );
            }
        }
        self.checkpoint_live_counters(device)?;
        Ok(())
    }

    /// Advance Trust Center deadlines and retry crash-safe transactions.
    pub async fn poll<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        #[cfg(feature = "global-aps-counter")]
        self.maintain_global_aps_reservation(device)?;
        self.end_closed_install_codes_window(device);
        self.expire_application_link_key(device)?;
        self.resume_pending(device, true).await?;
        let now = device.mac().monotonic_micros();
        let delta = u64::from(now.wrapping_sub(self.last_poll_us));
        self.last_poll_us = now;
        if self.network_key_cooldown_started.is_some_and(|started| {
            now.wrapping_sub(started)
                >= u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000
        }) {
            self.network_key_cooldown_started = None;
        }
        self.residual_us = self.residual_us.saturating_add(delta);
        let elapsed_total_secs = self.residual_us / MICROS_PER_SECOND;
        self.residual_us %= MICROS_PER_SECOND;
        if live_ref(&self.state, self.live).is_some_and(|state| state.rotation().is_none()) {
            self.network_key_update_elapsed_secs = self
                .network_key_update_elapsed_secs
                .saturating_add(elapsed_total_secs);
        }
        let elapsed_secs = elapsed_total_secs.min(u64::from(u8::MAX)) as u8;
        if elapsed_secs != 0 {
            let policy = TrustCenterPolicy::from_attributes(device.bdb().attributes());
            let action = self.table.tick(policy, elapsed_secs);
            self.execute_action(device, action).await?;
            self.discard_abandoned_link_keys()?;
            self.checkpoint_table(device)?;
        }
        Ok(())
    }

    /// Whether the configured periodic key-update interval has elapsed.
    pub fn network_key_rotation_due<M: MacDriver>(&self, device: &ZigbeeDevice<M>) -> bool {
        let period_minutes = device
            .bdb()
            .attributes()
            .trust_center_network_key_update_period;
        period_minutes != 0
            && live_ref(&self.state, self.live).is_some_and(|state| state.rotation().is_none())
            && self.network_key_update_elapsed_secs >= u64::from(period_minutes).saturating_mul(60)
    }

    /// Return a staged next-sequence key that was durably checkpointed before
    /// the Trust Center transaction record could be committed.
    pub fn has_orphaned_network_key_preparation<M: MacDriver>(
        &self,
        device: &ZigbeeDevice<M>,
    ) -> bool {
        if live_ref(&self.state, self.live).is_none_or(|state| state.rotation().is_some()) {
            return false;
        }
        let security = device.aps().nwk().security();
        let Some(active) = security.active_key() else {
            return false;
        };
        security
            .staged_key()
            .is_some_and(|staged| staged.seq_number == active.seq_number.wrapping_add(1))
    }

    /// Stage the next sequential NWK key in RAM.
    ///
    /// The caller must checkpoint the security store before calling
    /// [`Self::commit_network_key_rotation`].
    pub fn prepare_network_key_rotation<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<u8, TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        if live_ref(&self.state, self.live).is_some_and(|state| state.rotation().is_some()) {
            return Err(TrustCenterRuntimeError::NetworkKeyRotationInProgress);
        }
        let active_sequence = device
            .aps()
            .nwk()
            .security()
            .active_key()
            .map(|entry| entry.seq_number)
            .ok_or(TrustCenterRuntimeError::MissingNetworkKey)?;
        let target_sequence = active_sequence.wrapping_add(1);
        if device
            .aps()
            .nwk()
            .security()
            .staged_key()
            .is_some_and(|entry| entry.seq_number == target_sequence)
        {
            return Ok(target_sequence);
        }

        // R22 4.7.3.10.6 recommends expiring the preceding broadcasts
        // before starting another update/switch pair. Restart this guard
        // after reboot, when the previous-key slot proves a prior switch.
        if let Some(started) = self.network_key_cooldown_started {
            let cooldown_us =
                u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000;
            if device.mac().monotonic_micros().wrapping_sub(started) < cooldown_us {
                return Err(TrustCenterRuntimeError::NetworkKeyRotationCooldown);
            }
            self.network_key_cooldown_started = None;
        }

        let mut key = [0u8; 16];
        device
            .mac_mut()
            .fill_random(&mut key)
            .map_err(|_| TrustCenterRuntimeError::EntropyUnavailable)?;
        if !device
            .aps_mut()
            .nwk_mut()
            .security_mut()
            .stage_network_key(key, target_sequence)
        {
            return Err(TrustCenterRuntimeError::NetworkKeyActivationFailed);
        }
        Ok(target_sequence)
    }

    /// Commit the durable Trust Center intent after the staged NWK key is
    /// already durable in the security journal.
    pub fn commit_network_key_rotation<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        target_sequence: u8,
        method: NetworkKeyUpdateMethod,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let state = live_mut(&mut self.state, self.live)?;
        if state.rotation().is_some() {
            return Err(TrustCenterRuntimeError::NetworkKeyRotationInProgress);
        }
        if method == NetworkKeyUpdateMethod::Unicast
            && state.devices().iter().any(|stored| {
                stored.device.short_address.0 < 0xFFF8
                    && !stored.removal_pending
                    && stored.device.link_key_known()
                    && stored.is_router.is_none()
            })
        {
            return Err(TrustCenterRuntimeError::RouterListIncomplete);
        }
        let security = device.aps().nwk().security();
        let active_sequence = security
            .active_key()
            .map(|entry| entry.seq_number)
            .ok_or(TrustCenterRuntimeError::MissingNetworkKey)?;
        if target_sequence != active_sequence.wrapping_add(1)
            || security
                .staged_key()
                .is_none_or(|entry| entry.seq_number != target_sequence)
        {
            return Err(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared);
        }
        state.set_rotation(Some(NetworkKeyRotation {
            phase: NetworkKeyRotationPhase::Distributing,
            method,
            target_sequence,
        }));
        self.commit()?;
        self.network_key_update_elapsed_secs = 0;
        self.network_key_cooldown_started = Some(device.mac().monotonic_micros());
        Ok(())
    }

    pub const fn network_key_rotation(&self) -> Option<NetworkKeyRotation> {
        if self.live {
            self.state.rotation()
        } else {
            None
        }
    }

    pub fn handle_device_announce<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        address: IeeeAddress,
        short_address: ShortAddress,
        capabilities: u8,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let state = live_mut(&mut self.state, self.live)?;
        let Some(stored) = state.device_mut(&address) else {
            log::debug!("[TC] Ignoring announcement from an unadmitted peer");
            return Ok(());
        };
        if stored.removal_pending || stored.device.short_address != short_address {
            log::warn!("[TC] Ignoring announcement with a stale or rejected location");
            return Ok(());
        }
        let is_router = Some(capabilities & 0x02 != 0);
        // An authenticated announcement is the device's first use of the
        // network key it was sent: tell the host that it holds it (the
        // device is admitted and can be interviewed). A legacy device that
        // never starts the link-key exchange gives no other signal.
        #[cfg(feature = "host-passthrough")]
        let delivered = stored.network_key_pending.then(|| {
            (
                stored.device.short_address,
                holds_unique_link_key(&stored.device),
            )
        });
        if stored.is_router != is_router || stored.network_key_pending {
            stored.is_router = is_router;
            stored.network_key_pending = false;
            self.commit()?;
        }
        self.table.note_network_key_delivered(&address);
        #[cfg(feature = "host-passthrough")]
        if let Some((short_address, unique_link_key)) = delivered {
            self.host_events.push(TrustCenterHostEvent::Authorized {
                device_address: address,
                short_address,
                result: 0,
                unique_link_key,
            });
        }
        self.initial_key_attempts
            .retain(|(peer, _)| *peer != address);
        Ok(())
    }

    pub fn pending_network_key_activation(&self) -> Option<u8> {
        live_ref(&self.state, self.live)?
            .rotation()
            .filter(|rotation| rotation.phase == NetworkKeyRotationPhase::Activating)
            .map(|rotation| rotation.target_sequence)
    }

    /// Activate the key selected by a durably recorded Switch-Key phase.
    ///
    /// The caller must checkpoint the security journal before completing the
    /// Trust Center transaction.
    pub fn activate_pending_network_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<bool, TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let target_sequence = self
            .pending_network_key_activation()
            .ok_or(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared)?;
        let nwk = device.aps_mut().nwk_mut();
        let already_active = nwk
            .security()
            .active_key()
            .is_some_and(|entry| entry.seq_number == target_sequence)
            && nwk.nib().active_key_seq_number == target_sequence;
        if already_active {
            return Ok(false);
        }
        if !nwk.switch_active_network_key(target_sequence) {
            return Err(TrustCenterRuntimeError::NetworkKeyActivationFailed);
        }
        Ok(true)
    }

    /// Clear the transaction only after the active key and NIB sequence have
    /// both been durably checkpointed by the caller.
    pub fn complete_network_key_rotation<M: MacDriver, R: SecurityStateStore>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        replay_store: &mut R,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let target_sequence = self
            .pending_network_key_activation()
            .ok_or(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared)?;
        let nwk = device.aps().nwk();
        if nwk
            .security()
            .active_key()
            .is_none_or(|entry| entry.seq_number != target_sequence)
            || nwk.nib().active_key_seq_number != target_sequence
        {
            return Err(TrustCenterRuntimeError::NetworkKeyActivationFailed);
        }
        // A sleepy peer may have stored the new key without seeing Switch-Key.
        // Retain the old key until the next staged update replaces its slot.
        // Its next authenticated new-key packet can activate the staged key.
        device.refresh_security_state(replay_store)?;
        let state = live_mut(&mut self.state, self.live)?;
        state.set_rotation(None);
        self.commit()?;
        self.network_key_update_elapsed_secs = 0;
        Ok(())
    }

    fn require_initialized_network<M: MacDriver>(
        &self,
        device: &ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let extended_pan_id = validate_coordinator(device)?;
        if live_ref(&self.state, self.live)
            .is_some_and(|state| state.matches_network(&extended_pan_id))
            && !self.initialization_pending
        {
            Ok(())
        } else {
            Err(TrustCenterRuntimeError::NotJoined)
        }
    }

    async fn handle_update_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        policy: TrustCenterPolicy,
        indication: ApsmeUpdateDeviceIndication,
    ) -> Result<(), TrustCenterRuntimeError> {
        let mut policy = policy;
        if indication.source_address != device.aps().nwk().nib().ieee_address
            && self
                .table
                .device(&indication.source_address)
                .is_none_or(|parent| !parent.link_key_known())
        {
            // Possession of shared network/commissioning material does not
            // make an unregistered forwarder an authoritative parent, nor
            // does a registration with an unknown key (anyone holding the
            // network key can get one with a secured rejoin).
            log::warn!("[TC] Ignoring Update-Device from an unregistered parent");
            return Ok(());
        }
        // A secured rejoin may register the device with an unknown key: its
        // private key is drawn first, so a missing entropy source denies the
        // rejoin instead of leaving a device without one.
        let private_key = if indication.status
            == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin
            && policy.admit_secured_rejoins
            && self
                .table
                .device(&indication.device_address)
                .is_none_or(needs_private_key)
        {
            match private_unknown_key(device) {
                Ok(key) => Some(key),
                Err(error) => {
                    log::warn!("[TC] No key for an unknown device: {error:?}");
                    policy.admit_secured_rejoins = false;
                    None
                }
            }
        } else {
            None
        };
        if indication.status == zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft
            && self
                .table
                .device(&indication.device_address)
                .is_some_and(|stored| {
                    stored.parent_address != [0; 8]
                        && (stored.parent_address != indication.source_address
                            || stored.short_address != indication.device_short_address)
                })
        {
            log::warn!("[TC] Ignoring DeviceLeft for a superseded parent/address");
            return Ok(());
        }
        // Do not admit a peer while a previously committed rejection is still
        // being delivered. Repeated updates refresh its parent, not its trust.
        if indication.status != zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft
            && live_ref(&self.state, self.live).is_some_and(|state| {
                state
                    .pending_unknown_removals()
                    .iter()
                    .any(|pending| pending.device_address == indication.device_address)
            })
        {
            #[cfg(feature = "host-passthrough")]
            self.host_events.update_device(indication, false, false);
            self.stage_unknown_removal(
                device,
                indication.source_address,
                indication.device_address,
            )?;
            let result = self.resume_unknown_removal(device).await;
            return self.defer_transport_error(result);
        }
        let action = match self.table.handle_update_device(policy, indication) {
            Ok(action) => action,
            Err(error) => {
                log::warn!(
                    "[TC] Rejected Update-Device for {:02X?}: {:?}",
                    indication.device_address,
                    error
                );
                #[cfg(feature = "host-passthrough")]
                self.host_events.update_device(indication, false, false);
                return Ok(());
            }
        };
        // An association admitted while the device has an admission key went
        // out under that key (the table uses an entry whenever one exists).
        let install_key = indication.status
            == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin
            && matches!(action, TrustCenterAction::TransportNetworkKey { .. })
            && self.table.install_key(&indication.device_address).is_some();
        if install_key {
            log::info!(
                "[TC] Admitting {:02X?} with its install key",
                indication.device_address
            );
        }
        #[cfg(feature = "host-passthrough")]
        self.host_events.update_device(
            indication,
            matches!(
                action,
                TrustCenterAction::TransportNetworkKey { .. }
                    | TrustCenterAction::None
                    | TrustCenterAction::RevokeDevice { .. }
            ),
            install_key,
        );
        self.follow_parent_route(device, &indication, &action);
        match action {
            TrustCenterAction::TransportNetworkKey { device_address, .. } => {
                self.upsert_table_device(device, &device_address, true)?;
                let result = self.resume_network_key(device, device_address).await;
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::None => {
                if let Some(entry) = self.table.device_mut(&indication.device_address) {
                    if let Some(key) = private_key
                        && needs_private_key(entry)
                    {
                        entry.link_key = key;
                    }
                    #[cfg(feature = "ncp-capacity")]
                    self.derive_unknown_ezsp_key(device, &indication.device_address)?;
                    self.upsert_table_device(device, &indication.device_address, false)?;
                }
            }
            other => self.execute_action(device, other).await?,
        }
        self.checkpoint_table(device)
    }

    /// A device admitted with an unknown link key gets the key an EmberZNet
    /// Trust Center in hashed mode gave it, when a restore kept that Trust
    /// Center's root ([`Self::set_ezsp_hashed_link_key_root`]).
    #[cfg(feature = "ncp-capacity")]
    fn derive_unknown_ezsp_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let Some(entry) = self
            .table
            .device(address)
            .filter(|entry| !entry.link_key_known())
            .copied()
        else {
            return Ok(());
        };
        let Some(key) = self.derive_ezsp_link_key(device, address) else {
            return Ok(());
        };
        let location =
            (entry.parent_address != [0; 8]).then_some((entry.parent_address, entry.short_address));
        self.table.restore_link_key(
            *address,
            key,
            zigbee_bdb::trust_center::TrustCenterKeyOrigin::EzspHashed,
            zigbee_bdb::trust_center::TrustCenterKeyAttributes::Verified,
            location,
        )?;
        // `restore_link_key` keeps the location only when given; restore the
        // join deadline as well (none for an admitted unknown key).
        if let Some(stored) = self.table.device_mut(address) {
            stored.join_timeout_remaining_secs = entry.join_timeout_remaining_secs;
        }
        Ok(())
    }

    /// The EZSP hashed link-key root kept from a restore.
    #[cfg(feature = "ncp-capacity")]
    pub fn ezsp_hashed_link_key_root(&self) -> Option<zigbee_aps::security::AesKey> {
        live_ref(&self.state, self.live).and_then(|state| state.ezsp_hashed_link_key_root())
    }

    /// Keep (`Some`) or forget the root key of the EmberZNet Trust Center
    /// whose network was restored (`stack_specific.ezsp.hashed_tclk`). It is
    /// persisted with the Trust Center table; devices registered without a
    /// key from then on get their derived key.
    #[cfg(feature = "ncp-capacity")]
    pub fn set_ezsp_hashed_link_key_root<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
        root: Option<zigbee_aps::security::AesKey>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let state = live_mut(&mut self.state, self.live)?;
        if state.ezsp_hashed_link_key_root() == root {
            return Ok(());
        }
        state.set_ezsp_hashed_link_key_root(root);
        self.commit()
    }

    /// The link key the EmberZNet Trust Center of a restored network gave
    /// `address`, derived with the platform AES engine; `None` without a
    /// root or on an AES failure.
    #[cfg(feature = "ncp-capacity")]
    pub fn derive_ezsp_link_key<M: MacDriver>(
        &self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Option<zigbee_aps::security::AesKey> {
        let root = self.ezsp_hashed_link_key_root()?;
        zigbee_aps::security::derive_ezsp_hashed_link_key_with(device.mac_mut(), &root, address)
    }

    async fn handle_request_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        mut policy: TrustCenterPolicy,
        indication: ApsmeRequestKeyIndication,
    ) -> Result<(), TrustCenterRuntimeError> {
        if indication.key_type == zigbee_aps::apsme::ApsRequestKeyType::TrustCenterLink
            && live_ref(&self.state, self.live)
                .and_then(|state| state.device(&indication.source_address))
                .is_some_and(|stored| stored.pending_link_key.is_some())
        {
            self.stage_trust_center_link_key(device, indication.source_address)?;
            let result = self
                .resume_trust_center_link_key(device, indication.source_address)
                .await;
            return self.defer_transport_error(result);
        }
        if indication.key_type == zigbee_aps::apsme::ApsRequestKeyType::ApplicationLink
            && policy.application_key_requests
                == zigbee_bdb::attributes::ApplicationLinkKeyRequestPolicy::AllowListOnly
        {
            let Some(responder_address) = indication.partner_address else {
                log::warn!(
                    "[TC] Rejected allowlisted Request-Key without a responder from {:02X?}",
                    indication.source_address
                );
                return Ok(());
            };
            let allowed = live_ref(&self.state, self.live).is_some_and(|state| {
                state
                    .application_key_request_allowed(&indication.source_address, &responder_address)
            });
            if !allowed {
                log::warn!(
                    "[TC] Rejected non-allowlisted application key pair {:02X?} -> {:02X?}",
                    indication.source_address,
                    responder_address
                );
                return Ok(());
            }
            policy.application_key_requests =
                zigbee_bdb::attributes::ApplicationLinkKeyRequestPolicy::AnyPair;
        }
        let local_ieee = device.aps().nwk().nib().ieee_address;
        let action = match self
            .table
            .handle_request_key(policy, indication, local_ieee)
        {
            Ok(action) => action,
            Err(error) => {
                log::warn!(
                    "[TC] Rejected Request-Key from {:02X?}: {:?}",
                    indication.source_address,
                    error
                );
                return Ok(());
            }
        };
        match action {
            TrustCenterAction::GenerateTrustCenterLinkKey { device_address } => {
                self.stage_trust_center_link_key(device, device_address)?;
                let result = self
                    .resume_trust_center_link_key(device, device_address)
                    .await;
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::GenerateApplicationLinkKey {
                initiator_address,
                responder_address,
            } => {
                self.stage_application_link_key(device, initiator_address, responder_address)?;
                let result = self.resume_application_link_key(device).await;
                self.defer_transport_error(result)?;
            }
            other => self.execute_action(device, other).await?,
        }
        Ok(())
    }
    async fn handle_verify_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        indication: ApsmeVerifyKeyIndication,
    ) -> Result<(), TrustCenterRuntimeError> {
        let action = match self.table.handle_verify_key(device.mac_mut(), indication) {
            Ok(action) => action,
            Err(error) => {
                log::warn!(
                    "[TC] Rejected Verify-Key from {:02X?}: {:?}",
                    indication.source_address,
                    error
                );
                return Ok(());
            }
        };
        self.execute_action(device, action).await
    }

    async fn execute_action<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        action: TrustCenterAction,
    ) -> Result<(), TrustCenterRuntimeError> {
        match action {
            TrustCenterAction::None => {}
            TrustCenterAction::TransportNetworkKey { device_address, .. } => {
                self.upsert_table_device(device, &device_address, true)?;
                let result = self.resume_network_key(device, device_address).await;
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::GenerateTrustCenterLinkKey { device_address } => {
                self.stage_trust_center_link_key(device, device_address)?;
                let result = self
                    .resume_trust_center_link_key(device, device_address)
                    .await;
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::GenerateApplicationLinkKey {
                initiator_address,
                responder_address,
            } => {
                self.stage_application_link_key(device, initiator_address, responder_address)?;
                let result = self.resume_application_link_key(device).await;
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::ConfirmKey {
                device_address,
                status,
            } => {
                self.commit_and_stage_confirm_key(device, device_address, status)?;
            }
            TrustCenterAction::RemoveDevice {
                parent_address,
                device_address,
                device_short_address,
            } => {
                let known = live_ref(&self.state, self.live)
                    .is_some_and(|state| state.device(&device_address).is_some());
                let result = if known {
                    self.stage_removal(
                        device,
                        device_address,
                        parent_address,
                        device_short_address,
                    )?;
                    #[cfg(feature = "host-passthrough")]
                    self.host_events.push(TrustCenterHostEvent::Removed {
                        device_address,
                        short_address: device_short_address,
                        parent_address,
                    });
                    self.resume_removal(device, device_address).await
                } else {
                    self.stage_unknown_removal(device, parent_address, device_address)?;
                    self.resume_unknown_removal(device).await
                };
                self.defer_transport_error(result)?;
            }
            TrustCenterAction::RevokeDevice { device_address } => {
                if let Some(stored) = live_ref(&self.state, self.live)
                    .and_then(|state| state.device(&device_address))
                    .copied()
                {
                    self.stage_removal(
                        device,
                        device_address,
                        stored.device.parent_address,
                        stored.device.short_address,
                    )?;
                }
                self.pending_device_replay_tombstone = Some(device_address);
            }
            TrustCenterAction::RejectedWithoutCommand { .. } => {}
            TrustCenterAction::NetworkKeyUndelivered { device_address } => {
                // A member's Trust Center rejoin that never used the key it
                // was sent: stop sending it (the device stays a member).
                log::warn!("[TC] Network key not delivered within the join timeout: resends end");
                self.end_network_key_resends(device_address)?;
            }
        }
        Ok(())
    }

    /// Stop sending `address` the network key: its delivery deadline expired
    /// for a member, or it has none (no place was free after a restart).
    /// The device record and its key stay.
    fn end_network_key_resends(
        &mut self,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        if let Some(stored) = state.device_mut(&address)
            && stored.network_key_pending
        {
            stored.network_key_pending = false;
            self.commit()?;
        }
        self.initial_key_attempts
            .retain(|(peer, _)| *peer != address);
        Ok(())
    }

    async fn send_remote_remove_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        parent_address: IeeeAddress,
        device_address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let local_ieee = device.aps().nwk().nib().ieee_address;
        if parent_address == local_ieee {
            return Err(TrustCenterRuntimeError::Policy(
                TrustCenterError::RequestNotPermitted,
            ));
        }
        self.ensure_counter_available(device, &parent_address)?;
        let parent_short = self.device_short(&parent_address)?;
        device
            .aps_mut()
            .send_remove_device_to(parent_short, &parent_address, &device_address)
            .await
            .map_err(TrustCenterRuntimeError::Aps)
    }

    fn stage_trust_center_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        let stored = state
            .device_mut(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        if let Some(pending) = stored.pending_link_key.as_mut() {
            pending.transported = false;
        } else {
            let mut key = [0u8; 16];
            device
                .mac_mut()
                .fill_random(&mut key)
                .map_err(|_| TrustCenterRuntimeError::EntropyUnavailable)?;
            let start = stored.outgoing_frame_counter_limit;
            let end = reserve_end(start)?;
            stored.pending_link_key = Some(PendingTrustCenterLinkKey {
                key,
                outgoing_frame_counter: start,
                outgoing_frame_counter_limit: end,
                transported: false,
            });
        }
        self.commit()?;
        Ok(())
    }

    fn stage_application_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        initiator_address: IeeeAddress,
        responder_address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        if let Some(pending) = state.pending_application_key() {
            if pending.initiator_address != initiator_address
                || pending.responder_address != responder_address
            {
                return Err(TrustCenterRuntimeError::Policy(
                    TrustCenterError::RequestNotPermitted,
                ));
            }
            return Ok(());
        }
        let mut key = [0u8; 16];
        device
            .mac_mut()
            .fill_random(&mut key)
            .map_err(|_| TrustCenterRuntimeError::EntropyUnavailable)?;
        state.set_pending_application_key(Some(PendingApplicationLinkKey {
            initiator_address,
            responder_address,
            key,
            delivered_to_initiator: false,
            delivered_to_responder: false,
        }));
        self.commit()?;
        self.application_key_since = Some(device.mac().monotonic_micros());
        Ok(())
    }

    /// Drop a pending application link key that could not be delivered to
    /// both partners within [`APPLICATION_LINK_KEY_TIMEOUT_SECS`] (counted
    /// from its staging, or from the first poll after a reboot): it is the
    /// only one, and while it is pending every other pair is refused.
    fn expire_application_link_key<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        if live_ref(&self.state, self.live)
            .and_then(PersistentTrustCenterState::pending_application_key)
            .is_none()
        {
            self.application_key_since = None;
            return Ok(());
        }
        let now = device.mac().monotonic_micros();
        let since = *self.application_key_since.get_or_insert(now);
        if u64::from(now.wrapping_sub(since))
            < u64::from(APPLICATION_LINK_KEY_TIMEOUT_SECS) * MICROS_PER_SECOND
        {
            return Ok(());
        }
        log::warn!("[TC] Application link key not delivered in time: dropped");
        self.drop_application_link_key()
    }

    fn drop_application_link_key(&mut self) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        state.set_pending_application_key(None);
        self.commit()?;
        self.application_key_since = None;
        if self.pending_delivery.is_some_and(|pending| {
            matches!(
                pending.kind,
                TrustCenterDeliveryKind::ApplicationKeyInitiator
                    | TrustCenterDeliveryKind::ApplicationKeyResponder
            )
        }) {
            self.cancel_delivery();
        }
        Ok(())
    }

    async fn resume_pending<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        resume_confirm_key: bool,
    ) -> Result<(), TrustCenterRuntimeError> {
        // One snapshot of the pending devices, in table order, taken before
        // any transaction runs (they may reorder or remove table entries).
        // It lives across awaits, so it is part of the caller's future: one
        // address plus flags per device, not one array per kind.
        let mut pending: heapless::Vec<(IeeeAddress, u8), MAX_TRUST_CENTER_DEVICES> =
            heapless::Vec::new();
        self.last_transport_error = None;
        if let Some(state) = live_ref(&self.state, self.live) {
            for stored in state.devices() {
                let flags = if stored.removal_pending {
                    PENDING_REMOVAL
                } else {
                    (if stored.network_key_pending {
                        PENDING_NETWORK_KEY
                    } else {
                        0
                    }) | (if stored.pending_link_key.is_some() {
                        PENDING_LINK_KEY
                    } else {
                        0
                    }) | (if stored.confirm_key_pending.is_some() {
                        PENDING_CONFIRM_KEY
                    } else {
                        0
                    })
                };
                if flags != 0 {
                    // Bounded by the device table: cannot fail.
                    let _ = pending.push((stored.device.ieee_address, flags));
                }
            }
        }
        for (address, flags) in pending.iter().copied() {
            if flags & PENDING_REMOVAL != 0 {
                let result = self.resume_removal(device, address).await;
                self.defer_transport_error(result)?;
            }
        }
        let result = self.resume_unknown_removal(device).await;
        self.defer_transport_error(result)?;
        for (address, flags) in pending.iter().copied() {
            if flags & PENDING_NETWORK_KEY != 0 {
                let result = self.resume_network_key(device, address).await;
                self.defer_transport_error(result)?;
            }
        }
        for (address, flags) in pending.iter().copied() {
            if flags & PENDING_LINK_KEY != 0 {
                let result = self.resume_trust_center_link_key(device, address).await;
                self.defer_transport_error(result)?;
            }
        }
        if resume_confirm_key {
            for (address, flags) in pending.iter().copied() {
                if flags & PENDING_CONFIRM_KEY != 0 {
                    let result = self.resume_confirm_key(device, address).await;
                    self.defer_transport_error(result)?;
                }
            }
        }
        let result = self.resume_application_link_key(device).await;
        self.defer_transport_error(result)?;
        let result = self.resume_network_key_rotation(device).await;
        self.defer_transport_error(result)
    }

    async fn resume_network_key_rotation<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        loop {
            let Some(rotation) =
                live_ref(&self.state, self.live).and_then(PersistentTrustCenterState::rotation)
            else {
                return Ok(());
            };
            match rotation.phase {
                NetworkKeyRotationPhase::Distributing => {
                    let key = device
                        .aps()
                        .nwk()
                        .security()
                        .key_by_seq(rotation.target_sequence)
                        .map(|entry| entry.key)
                        .ok_or(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared)?;
                    let local_ieee = device.aps().nwk().nib().ieee_address;
                    if rotation.method == NetworkKeyUpdateMethod::Broadcast {
                        device
                            .aps_mut()
                            .send_transport_key(
                                ShortAddress::BROADCAST,
                                &[0; 8],
                                0x01,
                                &key,
                                rotation.target_sequence,
                                &local_ieee,
                            )
                            .await
                            .map_err(TrustCenterRuntimeError::Aps)?;
                    } else if let Some(address) =
                        live_ref(&self.state, self.live).and_then(|state| {
                            state.devices().iter().find_map(|stored| {
                                // An unknown-key router shares no key to
                                // carry the new network key: it is skipped
                                // (broadcast distribution reaches it).
                                (stored.is_router == Some(true)
                                    && !stored.new_network_key_delivered
                                    && !stored.removal_pending
                                    && stored.device.link_key_known()
                                    && stored.device.short_address.0 < 0xFFF8)
                                    .then_some(stored.device.ieee_address)
                            })
                        })
                    {
                        self.ensure_counter_available(device, &address)?;
                        let destination = self.device_short(&address)?;
                        device
                            .aps_mut()
                            .send_transport_key(
                                destination,
                                &address,
                                0x01,
                                &key,
                                rotation.target_sequence,
                                &local_ieee,
                            )
                            .await
                            .map_err(TrustCenterRuntimeError::Aps)?;
                        self.checkpoint_live_counters(device)?;
                        let state = live_mut(&mut self.state, self.live)?;
                        // The flag is set before validation: drop it on a
                        // refusal.
                        if let Err(error) = state.mark_network_key_delivered(&address) {
                            self.discard();
                            return Err(error.into());
                        }
                        self.commit()?;
                        return Ok(());
                    }
                    self.set_network_key_rotation_phase(
                        NetworkKeyRotationPhase::WaitingForPropagation,
                    )?;
                    self.network_key_propagation_started = Some(device.mac().monotonic_micros());
                }
                NetworkKeyRotationPhase::WaitingForPropagation => {
                    let now = device.mac().monotonic_micros();
                    let started = *self.network_key_propagation_started.get_or_insert(now);
                    let has_peers = device
                        .aps()
                        .nwk()
                        .neighbor_table()
                        .children()
                        .next()
                        .is_some()
                        || live_ref(&self.state, self.live).is_some_and(|state| {
                            state.devices().iter().any(|stored| {
                                !stored.removal_pending && stored.device.short_address.0 < 0xFFF8
                            })
                        });
                    let grace_us = NETWORK_KEY_PROPAGATION_DELAY_US
                        .max(device.network_key_forwarding_window_us());
                    if has_peers && now.wrapping_sub(started) < grace_us {
                        return Ok(());
                    }
                    self.set_network_key_rotation_phase(NetworkKeyRotationPhase::Switching)?;
                }
                NetworkKeyRotationPhase::Switching => {
                    device
                        .aps_mut()
                        .send_switch_key(
                            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
                            &[0xFF; 8],
                            rotation.target_sequence,
                        )
                        .await
                        .map_err(TrustCenterRuntimeError::Aps)?;
                    self.set_network_key_rotation_phase(NetworkKeyRotationPhase::Activating)?;
                }
                NetworkKeyRotationPhase::Activating => return Ok(()),
            }
        }
    }

    fn set_network_key_rotation_phase(
        &mut self,
        phase: NetworkKeyRotationPhase,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        let rotation = state
            .rotation()
            .ok_or(TrustCenterRuntimeError::NetworkKeyRotationNotPrepared)?;
        state.set_rotation(Some(NetworkKeyRotation { phase, ..rotation }));
        self.commit()?;
        Ok(())
    }

    async fn resume_network_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let stored = *live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .ok_or(TrustCenterError::DeviceNotFound)?;
        if !stored.network_key_pending {
            return Ok(());
        }
        // A network key is sent only while its delivery deadline runs: the
        // table had no place for one after a restart (more were pending
        // than it holds), or it ended without a resend being stopped.
        if !self.table.network_key_delivery_pending(&address) {
            log::warn!("[TC] Network key without a delivery deadline: resends end");
            return self.end_network_key_resends(address);
        }
        // Restored neighbor authorization may belong to an earlier join.
        // Only a fresh authenticated announcement/security exchange closes
        // this intent; neither a cached neighbor nor a MAC poll proves receipt.
        let now = device.mac().monotonic_micros();
        if self.initial_key_attempts.iter().any(|(peer, sent)| {
            *peer == address && now.wrapping_sub(*sent) < INITIAL_NETWORK_KEY_RETRY_US
        }) {
            return Ok(());
        }
        self.ensure_counter_available(device, &address)?;
        let network_key = device
            .aps()
            .nwk()
            .security()
            .active_key()
            .cloned()
            .ok_or(TrustCenterRuntimeError::MissingNetworkKey)?;
        let local_ieee = device.aps().nwk().nib().ieee_address;
        let parent_short = if stored.device.parent_address == local_ieee {
            ShortAddress::COORDINATOR
        } else {
            self.device_short(&stored.device.parent_address)?
        };
        // Paced before the attempt: a failed send (the child expired, no
        // route) is retried after the same interval as an unanswered one,
        // not on every step.
        if let Some((_, sent)) = self
            .initial_key_attempts
            .iter_mut()
            .find(|(peer, _)| *peer == address)
        {
            *sent = now;
        } else {
            if self.initial_key_attempts.is_full() {
                // Only keys with a running delivery deadline are paced
                // (at most as many as the table has places); drop any
                // left behind by a path that ended one.
                let table = &self.table;
                self.initial_key_attempts
                    .retain(|(peer, _)| table.network_key_delivery_pending(peer));
            }
            self.initial_key_attempts
                .push((address, now))
                .map_err(|_| TrustCenterRuntimeError::Store(TrustCenterStoreError::Full))?;
        }
        device
            .aps_mut()
            .send_initial_network_key_to(
                parent_short,
                &stored.device.parent_address,
                stored.device.short_address,
                &address,
                &network_key.key,
                network_key.seq_number,
            )
            .await
            .map_err(TrustCenterRuntimeError::Aps)?;
        self.checkpoint_live_counters(device)?;
        Ok(())
    }

    /// Queue acceptance (including a remote parent's Tunnel acceptance) is
    /// not delivery. Only authenticated child traffic closes the durable intent.
    fn complete_initial_network_key(
        &mut self,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.table.note_network_key_delivered(&address);
        let state = live_mut(&mut self.state, self.live)?;
        if let Some(stored) = state.device_mut(&address)
            && stored.network_key_pending
        {
            stored.network_key_pending = false;
            #[cfg(feature = "host-passthrough")]
            let (short_address, unique_link_key) = (
                stored.device.short_address,
                holds_unique_link_key(&stored.device),
            );
            self.commit()?;
            #[cfg(feature = "host-passthrough")]
            self.host_events.push(TrustCenterHostEvent::Authorized {
                device_address: address,
                short_address,
                result: 0,
                unique_link_key,
            });
        }
        self.initial_key_attempts
            .retain(|(peer, _)| *peer != address);
        Ok(())
    }

    async fn resume_trust_center_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let stored = *live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let Some(pending) = stored.pending_link_key else {
            return Ok(());
        };
        if pending.transported {
            return Ok(());
        }
        self.ensure_counter_available(device, &address)?;
        let local_ieee = device.aps().nwk().nib().ieee_address;
        device
            .aps_mut()
            .send_transport_key(
                stored.device.short_address,
                &address,
                0x04,
                &pending.key,
                0,
                &local_ieee,
            )
            .await
            .map_err(TrustCenterRuntimeError::Aps)?;

        let join_timeout = device.bdb().attributes().trust_center_node_join_timeout;
        self.table
            .install_generated_trust_center_link_key(address, pending.key, join_timeout)?;
        let state = live_mut(&mut self.state, self.live)?;
        let stored = state
            .device_mut(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        stored
            .pending_link_key
            .as_mut()
            .ok_or(TrustCenterError::DeviceNotFound)?
            .transported = true;
        self.commit()?;
        Ok(())
    }

    async fn resume_application_link_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let Some(mut pending) = live_ref(&self.state, self.live)
            .and_then(PersistentTrustCenterState::pending_application_key)
        else {
            return Ok(());
        };
        // Both partners need a key shared with this Trust Center and an
        // address; otherwise the request can never complete.
        let reachable = |address: &IeeeAddress| {
            self.table
                .device(address)
                .is_some_and(|entry| entry.link_key_known() && entry.short_address.0 <= 0xFFF7)
        };
        if !reachable(&pending.initiator_address) || !reachable(&pending.responder_address) {
            log::warn!("[TC] Application link key partner unreachable: dropped");
            return self.drop_application_link_key();
        }
        if !pending.delivered_to_initiator {
            match self.delivery_progress(
                TrustCenterDeliveryKind::ApplicationKeyInitiator,
                pending.initiator_address,
            ) {
                DeliveryProgress::Busy => return Ok(()),
                DeliveryProgress::Submitted => {
                    pending.delivered_to_initiator = true;
                    let state = live_mut(&mut self.state, self.live)?;
                    state.set_pending_application_key(Some(pending));
                    self.commit()?;
                    self.cancel_delivery();
                }
                DeliveryProgress::Ready => {
                    self.ensure_counter_available(device, &pending.initiator_address)?;
                    let initiator_short = self.device_short(&pending.initiator_address)?;
                    device
                        .aps_mut()
                        .send_application_link_key_to(
                            initiator_short,
                            &pending.initiator_address,
                            &pending.responder_address,
                            &pending.key,
                            true,
                        )
                        .await
                        .map_err(TrustCenterRuntimeError::Aps)?;
                    self.start_delivery(
                        TrustCenterDeliveryKind::ApplicationKeyInitiator,
                        pending.initiator_address,
                    );
                    self.checkpoint_live_counters(device)?;
                    return Ok(());
                }
            }
        }
        if !pending.delivered_to_responder {
            match self.delivery_progress(
                TrustCenterDeliveryKind::ApplicationKeyResponder,
                pending.responder_address,
            ) {
                DeliveryProgress::Busy => return Ok(()),
                DeliveryProgress::Submitted => {
                    pending.delivered_to_responder = true;
                    let state = live_mut(&mut self.state, self.live)?;
                    state.set_pending_application_key(Some(pending));
                    self.commit()?;
                    self.cancel_delivery();
                }
                DeliveryProgress::Ready => {
                    self.ensure_counter_available(device, &pending.responder_address)?;
                    let responder_short = self.device_short(&pending.responder_address)?;
                    device
                        .aps_mut()
                        .send_application_link_key_to(
                            responder_short,
                            &pending.responder_address,
                            &pending.initiator_address,
                            &pending.key,
                            false,
                        )
                        .await
                        .map_err(TrustCenterRuntimeError::Aps)?;
                    self.start_delivery(
                        TrustCenterDeliveryKind::ApplicationKeyResponder,
                        pending.responder_address,
                    );
                    self.checkpoint_live_counters(device)?;
                    return Ok(());
                }
            }
        }
        let state = live_mut(&mut self.state, self.live)?;
        state.set_pending_application_key(None);
        self.commit()?;
        Ok(())
    }

    fn upsert_table_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
        network_key_pending: bool,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.upsert_table_device_typed(device, address, network_key_pending, None)
    }

    /// [`Self::upsert_table_device`] with the device type known from
    /// elsewhere than an announcement (`known_type`: a restored child's,
    /// [`restored_child_type`]), kept where no announced type is stored.
    fn upsert_table_device_typed<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
        network_key_pending: bool,
        known_type: Option<bool>,
    ) -> Result<(), TrustCenterRuntimeError> {
        if self.table.device(address).is_some_and(needs_private_key) {
            // Every path draws the private key before registering; a zero
            // key here would be a known one: drop the entry rather than keep
            // it (fail closed).
            match private_unknown_key(device) {
                Ok(key) => {
                    if let Some(entry) = self.table.device_mut(address) {
                        entry.link_key = key;
                    }
                }
                Err(error) => {
                    self.table.revoke(address);
                    return Err(error);
                }
            }
        }
        let table_device = *self
            .table
            .device(address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let state = live_mut(&mut self.state, self.live)?;
        if let Some(stored) = state.device_mut(address) {
            if stored.device.link_key != table_device.link_key {
                // Fallible part first: nothing is changed on an error.
                let start = stored.outgoing_frame_counter_limit;
                let limit = reserve_end(start)?;
                stored.outgoing_frame_counter = start;
                stored.outgoing_frame_counter_limit = limit;
                stored.incoming_frame_counter = 0;
                stored.incoming_frame_counter_valid = false;
                stored.pending_link_key = None;
                stored.confirm_key_pending = None;
            }
            stored.device = table_device;
            stored.network_key_pending |= network_key_pending;
            // A new admission's device type is learned again from its
            // announcement. A member's Trust Center rejoin keeps the type its
            // membership announced: after a restart before delivery that
            // still marks it a member ([`Self::restore_before_replay`]),
            // whose expired delivery only ends the resends.
            if network_key_pending && !self.table.network_key_delivery_for_member(address) {
                stored.is_router = None;
            } else if stored.is_router.is_none() {
                stored.is_router = known_type;
            }
        } else if let Err(error) = state.upsert(PersistentTrustCenterDevice {
            device: table_device,
            outgoing_frame_counter: 0,
            outgoing_frame_counter_limit: APS_COUNTER_RESERVATION,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
            network_key_pending,
            confirm_key_pending: None,
            removal_pending: false,
            new_network_key_delivered: false,
            is_router: known_type,
            pending_link_key: None,
        }) {
            // The device is pushed before validation: drop it on a refusal.
            self.discard();
            return Err(error.into());
        }
        if let Err(error) = self.commit() {
            // `commit` reloaded the durable state; realign the policy table
            // (a closed runtime rebuilds it on re-initialization).
            if self.live {
                self.restore_policy_device_from_state(address)?;
            }
            return Err(error);
        }
        if network_key_pending {
            self.initial_key_attempts
                .retain(|(peer, _)| peer != address);
        }
        self.install_live_key(device, *address)
    }

    /// `TrustCenterTable::tick` abandons an unfinished replacement key
    /// without removing the device: a voluntary re-key of an already
    /// verified device, or any exchange while
    /// `bdbTrustCenterRequireKeyExchange` is FALSE (the device keeps its
    /// admission key). Drop the persisted replacement as well so it is not
    /// resurrected on restore.
    fn discard_abandoned_link_keys(&mut self) -> Result<(), TrustCenterRuntimeError> {
        let Some(state) = live_mut(&mut self.state, self.live).ok() else {
            return Ok(());
        };
        let mut changed = false;
        for table_device in self.table.devices() {
            if self
                .table
                .has_pending_link_key_for(&table_device.ieee_address)
            {
                continue;
            }
            if let Some(stored) = state.device_mut(&table_device.ieee_address)
                && stored.confirm_key_pending.is_none()
                && stored.pending_link_key.is_some_and(|pending| {
                    pending.transported && pending.key != table_device.link_key
                })
            {
                stored.pending_link_key = None;
                stored.device = *table_device;
                changed = true;
            }
        }
        if changed {
            self.commit()?;
        }
        Ok(())
    }

    fn checkpoint_table<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        let mut changed = false;
        for table_device in self.table.devices() {
            if let Some(stored) = state.device_mut(&table_device.ieee_address) {
                if stored.pending_link_key.is_none() {
                    if stored.device != *table_device {
                        stored.device = *table_device;
                        changed = true;
                    }
                } else {
                    if stored.device.parent_address != table_device.parent_address {
                        stored.device.parent_address = table_device.parent_address;
                        changed = true;
                    }
                    if stored.device.short_address != table_device.short_address {
                        stored.device.short_address = table_device.short_address;
                        changed = true;
                    }
                    if stored.device.join_timeout_remaining_secs
                        != table_device.join_timeout_remaining_secs
                    {
                        stored.device.join_timeout_remaining_secs =
                            table_device.join_timeout_remaining_secs;
                        changed = true;
                    }
                }
            }
        }
        changed |= sync_live_counters(state, device);
        if changed {
            self.commit()?;
        }
        Ok(())
    }

    fn checkpoint_live_counters<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        if sync_live_counters(state, device) {
            self.commit()?;
        }
        Ok(())
    }

    /// One global reservation covers every key: per-key counters are unused.
    #[cfg(feature = "global-aps-counter")]
    fn ensure_counter_available<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        _address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.maintain_global_aps_reservation(device)
    }

    #[cfg(not(feature = "global-aps-counter"))]
    fn ensure_counter_available<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let exhausted = device
            .aps()
            .security()
            .find_key(address, ApsKeyType::TrustCenterLinkKey)
            .is_none_or(|entry| {
                entry.outgoing_frame_counter.saturating_add(1) >= entry.outgoing_frame_counter_limit
            });
        if exhausted {
            let state = live_mut(&mut self.state, self.live)?;
            let stored = state
                .device_mut(address)
                .ok_or(TrustCenterError::DeviceNotFound)?;
            // Fallible part first: nothing is changed on an error.
            let start = stored.outgoing_frame_counter_limit;
            let limit = reserve_end(start)?;
            stored.outgoing_frame_counter = start;
            stored.outgoing_frame_counter_limit = limit;
            self.commit()?;
            self.install_live_key(device, *address)?;
        }
        Ok(())
    }

    fn restore_policy_device_from_state(
        &mut self,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_ref(&self.state, self.live).ok_or(TrustCenterRuntimeError::NotJoined)?;
        if let Some(stored) = state.device(address) {
            self.table.restore_device(stored.device)?;
            if let Some(pending) = stored.pending_link_key {
                self.table.install_generated_trust_center_link_key(
                    *address,
                    pending.key,
                    stored.device.join_timeout_remaining_secs.max(1),
                )?;
            }
        } else {
            self.table.revoke(address);
        }
        Ok(())
    }

    fn install_live_key<M: MacDriver>(
        &self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let stored = live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .ok_or(TrustCenterError::DeviceNotFound)?;
        install_key(device, stored)
    }

    fn revoke<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let mut cancel_application_delivery = false;
        if let Ok(state) = live_mut(&mut self.state, self.live) {
            let mut changed = false;
            if state.pending_application_key().is_some_and(|pending| {
                pending.initiator_address == *address || pending.responder_address == *address
            }) {
                state.set_pending_application_key(None);
                cancel_application_delivery = true;
                changed = true;
            }
            changed |= state.remove_application_key_requests_for(address);
            changed |= state.remove(address);
            changed |= state.remove_unknown_removal(address);
            if changed {
                self.commit()?;
            }
        }
        if self.pending_delivery.is_some_and(|pending| {
            pending.address == *address
                || (pending.kind == TrustCenterDeliveryKind::RemoveDevice
                    && live_ref(&self.state, self.live).is_some_and(|state| {
                        state.pending_unknown_removals().iter().any(|removal| {
                            removal.parent_address == *address
                                && removal.device_address == pending.address
                        })
                    }))
                || (cancel_application_delivery
                    && matches!(
                        pending.kind,
                        TrustCenterDeliveryKind::ApplicationKeyInitiator
                            | TrustCenterDeliveryKind::ApplicationKeyResponder
                    ))
        }) {
            self.cancel_delivery();
        }
        self.table.revoke(address);
        self.initial_key_attempts
            .retain(|(peer, _)| peer != address);
        device
            .aps_mut()
            .security_mut()
            .remove_key(address, ApsKeyType::TrustCenterLinkKey);
        Ok(())
    }

    pub const fn pending_device_replay_tombstone(&self) -> Option<IeeeAddress> {
        self.pending_device_replay_tombstone
    }

    /// Finish a device revocation only after its replay domains were durably
    /// tombstoned by the caller.
    pub fn complete_pending_device_revocation<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        if self.pending_device_replay_tombstone != Some(address) {
            return Err(TrustCenterRuntimeError::Policy(
                TrustCenterError::RequestNotPermitted,
            ));
        }
        self.revoke(device, &address)?;
        self.pending_device_replay_tombstone = None;
        Ok(())
    }

    fn commit_and_stage_confirm_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        status: u8,
    ) -> Result<(), TrustCenterRuntimeError> {
        let table_device = *self
            .table
            .device(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let state = live_mut(&mut self.state, self.live)?;
        let stored = state
            .device_mut(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let previous_status = stored.confirm_key_pending;
        if status == 0 {
            if let Some(pending) = stored.pending_link_key {
                if !pending.transported || table_device.link_key != pending.key {
                    return Err(TrustCenterRuntimeError::Policy(
                        TrustCenterError::RequestNotPermitted,
                    ));
                }
                stored.device = table_device;
                stored.outgoing_frame_counter = pending.outgoing_frame_counter;
                stored.outgoing_frame_counter_limit = pending.outgoing_frame_counter_limit;
                stored.incoming_frame_counter = 0;
                stored.incoming_frame_counter_valid = false;
                stored.pending_link_key = None;
            } else if stored.device.link_key != table_device.link_key
                || table_device.key_attributes
                    != zigbee_bdb::trust_center::TrustCenterKeyAttributes::Verified
            {
                return Err(TrustCenterRuntimeError::Policy(
                    TrustCenterError::RequestNotPermitted,
                ));
            } else {
                stored.device = table_device;
            }
            stored.network_key_pending = false;
        }
        stored.confirm_key_pending = Some(status);
        if let Err(error) = self.commit() {
            // Verify-Key mutates the policy table first. Restore it too if
            // the verified key and response obligation cannot be committed
            // (`commit` reloaded the durable state; a closed runtime
            // rebuilds the table on re-initialization).
            if self.live {
                self.restore_policy_device_from_state(&address)?;
            }
            return Err(error);
        }
        if previous_status.is_some_and(|previous| previous != status)
            && self.pending_delivery.is_some_and(|pending| {
                pending.kind == TrustCenterDeliveryKind::ConfirmKey && pending.address == address
            })
        {
            self.cancel_delivery();
        }
        if status == 0 {
            self.install_live_key(device, address)?;
            self.initial_key_attempts
                .retain(|(peer, _)| *peer != address);
        }
        #[cfg(feature = "host-passthrough")]
        self.host_events.push(TrustCenterHostEvent::Authorized {
            device_address: address,
            short_address: table_device.short_address,
            result: if status == 0 { 1 } else { 2 },
            unique_link_key: true,
        });
        Ok(())
    }

    async fn resume_confirm_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let status = live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .and_then(|stored| stored.confirm_key_pending)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        match self.delivery_progress(TrustCenterDeliveryKind::ConfirmKey, address) {
            DeliveryProgress::Busy => return Ok(()),
            DeliveryProgress::Submitted => {
                let state = live_mut(&mut self.state, self.live)?;
                // Fallible lookup first: nothing is changed on an error.
                if state.device(&address).is_none() {
                    return Err(TrustCenterError::DeviceNotFound.into());
                }
                sync_live_counters(state, device);
                if let Some(stored) = state.device_mut(&address) {
                    stored.confirm_key_pending = None;
                }
                self.commit()?;
                self.cancel_delivery();
                return Ok(());
            }
            DeliveryProgress::Ready => {}
        }
        if status == 0 {
            self.ensure_counter_available(device, &address)?;
        }
        let destination_short = self.device_short(&address)?;
        device
            .aps_mut()
            .send_confirm_key_to(destination_short, &address, status, 0x04)
            .await
            .map_err(TrustCenterRuntimeError::Aps)?;
        self.start_delivery(TrustCenterDeliveryKind::ConfirmKey, address);
        self.checkpoint_live_counters(device)?;
        Ok(())
    }

    fn stage_removal<M: MacDriver>(
        &mut self,
        _device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        parent_address: IeeeAddress,
        short_address: ShortAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        let pending_application_key = state.pending_application_key();
        {
            let stored = state
                .device_mut(&address)
                .ok_or(TrustCenterError::DeviceNotFound)?;
            stored.device.parent_address = parent_address;
            stored.device.short_address = short_address;
            stored.network_key_pending = false;
            stored.pending_link_key = None;
            stored.confirm_key_pending = None;
            stored.removal_pending = true;
        }
        if state.pending_application_key().is_some_and(|pending| {
            pending.initiator_address == address || pending.responder_address == address
        }) {
            state.set_pending_application_key(None);
        }
        state.remove_application_key_requests_for(&address);
        self.commit()?;
        let cancel_delivery = self.pending_delivery.is_some_and(|pending| {
            pending.kind != TrustCenterDeliveryKind::RemoveDevice
                && (pending.address == address
                    || pending_application_key.is_some_and(|application| {
                        (application.initiator_address == address
                            || application.responder_address == address)
                            && matches!(
                                pending.kind,
                                TrustCenterDeliveryKind::ApplicationKeyInitiator
                                    | TrustCenterDeliveryKind::ApplicationKeyResponder
                            )
                    }))
        });
        if cancel_delivery {
            self.cancel_delivery();
        }
        Ok(())
    }

    async fn resume_removal<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let stored = *live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .ok_or(TrustCenterError::DeviceNotFound)?;
        if !stored.removal_pending {
            return Ok(());
        }
        if self.pending_device_replay_tombstone == Some(address) {
            return Ok(());
        }
        let local_ieee = device.aps().nwk().nib().ieee_address;
        if stored.device.parent_address == local_ieee {
            if device.aps().nwk().known_child_by_ieee(&address).is_some() {
                return Ok(());
            }
            self.pending_device_replay_tombstone = Some(address);
            return Ok(());
        }
        if live_ref(&self.state, self.live)
            .and_then(|state| state.device(&stored.device.parent_address))
            .is_none()
        {
            // Its parent was revoked first (removed, or reported gone): no
            // Remove-Device can be addressed to it any more (no short
            // address, no key). Revoke the device locally, as after a
            // submitted Remove-Device, rather than fail every poll (which
            // would stall the Trust Center's deadlines and retries behind
            // this removal).
            if self.pending_device_replay_tombstone.is_none() {
                log::warn!("[TC] Removal without its parent: revoked locally");
                self.pending_device_replay_tombstone = Some(address);
            }
            return Ok(());
        }
        match self.delivery_progress(TrustCenterDeliveryKind::RemoveDevice, address) {
            DeliveryProgress::Busy => Ok(()),
            DeliveryProgress::Submitted => {
                // Revocation is local TC policy, not proof that the child left.
                self.pending_device_replay_tombstone = Some(address);
                Ok(())
            }
            DeliveryProgress::Ready => {
                self.send_remote_remove_device(device, stored.device.parent_address, address)
                    .await?;
                self.start_delivery(TrustCenterDeliveryKind::RemoveDevice, address);
                self.checkpoint_live_counters(device)?;
                Ok(())
            }
        }
    }

    fn stage_unknown_removal<M: MacDriver>(
        &mut self,
        _device: &mut ZigbeeDevice<M>,
        parent_address: IeeeAddress,
        device_address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_mut(&mut self.state, self.live)?;
        let pending = PendingUnknownRemoval {
            parent_address,
            device_address,
        };
        if state.pending_unknown_removals().contains(&pending) {
            return Ok(());
        }
        // Refusals happen before any change. Publish only after the journal
        // commits: a failed commit reloads the durable state, so a later
        // poll never transmits a rejection whose write was lost.
        state.stage_unknown_removal(pending)?;
        self.commit()?;
        if self.pending_delivery.is_some_and(|delivery| {
            delivery.kind == TrustCenterDeliveryKind::RemoveDevice
                && delivery.address == device_address
        }) {
            // Submission to the old parent cannot complete the new send intent.
            self.cancel_delivery();
        }
        Ok(())
    }

    async fn resume_unknown_removal<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        let Some(pending) = live_ref(&self.state, self.live)
            .and_then(|state| state.pending_unknown_removals().first())
            .copied()
        else {
            return Ok(());
        };
        if self.pending_device_replay_tombstone.is_some() {
            return Ok(());
        }
        let local_ieee = device.aps().nwk().nib().ieee_address;
        if pending.parent_address == local_ieee {
            if device
                .aps()
                .nwk()
                .known_child_by_ieee(&pending.device_address)
                .is_some()
            {
                return Ok(());
            }
            self.pending_device_replay_tombstone = Some(pending.device_address);
            return Ok(());
        }
        if self.table.device(&pending.parent_address).is_none() {
            // A durably revoked parent has no delivery route/key left. The
            // peer stays unadmitted; retire its rejection rather than trying
            // to transmit through a nonexistent TC device record.
            self.pending_device_replay_tombstone = Some(pending.device_address);
            return Ok(());
        }
        match self.delivery_progress(
            TrustCenterDeliveryKind::RemoveDevice,
            pending.device_address,
        ) {
            DeliveryProgress::Busy => Ok(()),
            DeliveryProgress::Submitted => {
                self.pending_device_replay_tombstone = Some(pending.device_address);
                Ok(())
            }
            DeliveryProgress::Ready => {
                self.send_remote_remove_device(
                    device,
                    pending.parent_address,
                    pending.device_address,
                )
                .await?;
                self.start_delivery(
                    TrustCenterDeliveryKind::RemoveDevice,
                    pending.device_address,
                );
                self.checkpoint_live_counters(device)?;
                Ok(())
            }
        }
    }

    fn defer_transport_error(
        &mut self,
        result: Result<(), TrustCenterRuntimeError>,
    ) -> Result<(), TrustCenterRuntimeError> {
        match result {
            Ok(()) => Ok(()),
            Err(error @ (TrustCenterRuntimeError::Aps(_) | TrustCenterRuntimeError::Nwk(_))) => {
                log::warn!("Trust Center transaction deferred: {error:?}");
                self.last_transport_error = Some(error);
                Ok(())
            }
            Err(error) => Err(error),
        }
    }

    fn delivery_progress(
        &self,
        kind: TrustCenterDeliveryKind,
        address: IeeeAddress,
    ) -> DeliveryProgress {
        let Some(pending) = self.pending_delivery else {
            return DeliveryProgress::Ready;
        };
        if pending.kind != kind || pending.address != address {
            return DeliveryProgress::Busy;
        }
        DeliveryProgress::Submitted
    }

    fn start_delivery(&mut self, kind: TrustCenterDeliveryKind, address: IeeeAddress) {
        // R22 security commands use AR=0. This records only local NLDE
        // acceptance, including indirect enqueue, never peer installation.
        // Keep the marker until the journal commits so a failed write does
        // not cause another Confirm-Key request and reset replay state again.
        self.pending_delivery = Some(PendingTrustCenterDelivery { kind, address });
    }

    fn cancel_delivery(&mut self) {
        self.pending_delivery = None;
    }

    fn device_short(&self, address: &IeeeAddress) -> Result<ShortAddress, TrustCenterRuntimeError> {
        live_ref(&self.state, self.live)
            .and_then(|state| state.device(address))
            .map(|stored| stored.device.short_address)
            .ok_or_else(|| TrustCenterError::DeviceNotFound.into())
    }

    /// Keep the NWK route to a device in step with its parent's
    /// Update-Device: an admitted join or rejoin is routed through the
    /// reporting parent, which is where the Trust Center already sends the
    /// device its network key ([`zigbee_nwk::NwkLayer::note_device_joined_through`]);
    /// "device left" drops a route through that parent. A device that joined
    /// through this node is its child and needs neither.
    fn follow_parent_route<M: MacDriver>(
        &self,
        device: &mut ZigbeeDevice<M>,
        indication: &ApsmeUpdateDeviceIndication,
        action: &TrustCenterAction,
    ) {
        let nwk = device.aps().nwk();
        if indication.source_address == nwk.nib().ieee_address {
            return;
        }
        let Some(parent) = nwk
            .find_short_by_ieee(&indication.source_address)
            .or_else(|| self.device_short(&indication.source_address).ok())
        else {
            return;
        };
        let nwk = device.aps_mut().nwk_mut();
        if indication.status == zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft {
            nwk.note_device_left_parent(indication.device_short_address, parent);
        } else if matches!(
            action,
            TrustCenterAction::TransportNetworkKey { .. } | TrustCenterAction::None
        ) {
            nwk.note_device_joined_through(
                indication.device_short_address,
                indication.device_address,
                parent,
            );
        }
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
        let outgoing_frame_counter = entry
            .outgoing_frame_counter
            .min(entry.outgoing_frame_counter_limit.saturating_sub(1));
        if stored.outgoing_frame_counter != outgoing_frame_counter {
            stored.outgoing_frame_counter = outgoing_frame_counter;
            changed = true;
        }
        if stored.outgoing_frame_counter_limit != entry.outgoing_frame_counter_limit {
            stored.outgoing_frame_counter_limit = entry.outgoing_frame_counter_limit;
            changed = true;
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
/// key could have used — the durable global limit, every per-key
/// reservation in the journal and in the live APS key table (the per-key
/// counters before migration), the live global counter, and the NWK limit
/// (the preconfigured global keys used the NWK counter before migration).
#[cfg(feature = "global-aps-counter")]
fn global_aps_start<M: MacDriver>(
    state: &PersistentTrustCenterState,
    device: &ZigbeeDevice<M>,
) -> u32 {
    let mut start = state.global_aps_limit();
    for stored in state.devices() {
        start = start.max(stored.outgoing_frame_counter_limit);
        if let Some(pending) = stored.pending_link_key {
            start = start.max(pending.outgoing_frame_counter_limit);
        }
    }
    for entry in device.aps().security().key_table() {
        start = start.max(entry.outgoing_frame_counter_limit);
    }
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
    let reservation = ApsFrameCounterReservation::new(
        stored.outgoing_frame_counter,
        stored.outgoing_frame_counter_limit,
    )
    .ok_or(TrustCenterRuntimeError::CounterExhausted)?;
    let entry = ApsLinkKeyEntry {
        partner_address: stored.device.ieee_address,
        key,
        key_type: ApsKeyType::TrustCenterLinkKey,
        outgoing_frame_counter: reservation.current(),
        outgoing_frame_counter_limit: reservation.limit(),
        incoming_frame_counter: stored.incoming_frame_counter,
        incoming_frame_counter_valid: stored.incoming_frame_counter_valid,
    };
    device
        .aps_mut()
        .security_mut()
        .add_key(entry)
        .map_err(|_| TrustCenterRuntimeError::KeyTableFull)
}

#[cfg(test)]
mod tests {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    use super::*;
    use crate::security_store::{RamSecurityStateStore, SecurityStateStore};
    use crate::trust_center_store::{RamTrustCenterDeviceStore, TrustCenterDeviceStore};
    use zigbee_aps::apsme::{
        ApsRequestKeyType, ApsUpdateDeviceStatus, ApsmeRemoveDeviceIndication,
        ApsmeRequestKeyIndication, ApsmeUpdateDeviceIndication, ApsmeVerifyKeyIndication,
    };
    use zigbee_aps::security::{ApsKeyType, DEFAULT_TC_LINK_KEY, derive_verify_key_hash};
    use zigbee_bdb::trust_center::{TrustCenterKeyAttributes, TrustCenterKeyOrigin};
    use zigbee_mac::mock::MockMac;
    use zigbee_mac::{CapabilityInfo, EdValue, PlatformServices};
    use zigbee_types::ChannelMask;

    const TC: IeeeAddress = [0x10; 8];
    const CHILD_A: IeeeAddress = [0x21; 8];
    const CHILD_B: IeeeAddress = [0x22; 8];

    #[derive(Debug, Default)]
    struct CountingStore {
        inner: RamTrustCenterDeviceStore,
        stores: usize,
    }

    impl TrustCenterDeviceStore for CountingStore {
        fn load_into(
            &mut self,
            state: &mut PersistentTrustCenterState,
        ) -> Result<bool, TrustCenterStoreError> {
            self.inner.load_into(state)
        }

        fn store(
            &mut self,
            state: &PersistentTrustCenterState,
        ) -> Result<(), TrustCenterStoreError> {
            self.stores += 1;
            self.inner.store(state)
        }

        fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
            self.inner.clear()
        }
    }

    #[derive(Debug, Default)]
    struct FailingStore {
        inner: RamTrustCenterDeviceStore,
        fail_next_store: bool,
        fail_loads: bool,
    }

    impl TrustCenterDeviceStore for FailingStore {
        fn load_into(
            &mut self,
            state: &mut PersistentTrustCenterState,
        ) -> Result<bool, TrustCenterStoreError> {
            if self.fail_loads {
                // A reload that fails half way leaves `state` garbled.
                state.reset([0x5A; 8]);
                return Err(TrustCenterStoreError::Hardware);
            }
            self.inner.load_into(state)
        }

        fn store(
            &mut self,
            state: &PersistentTrustCenterState,
        ) -> Result<(), TrustCenterStoreError> {
            if self.fail_next_store {
                self.fail_next_store = false;
                return Err(TrustCenterStoreError::Hardware);
            }
            self.inner.store(state)
        }

        fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
            self.inner.clear()
        }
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

    fn coordinator_with_security_store() -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
        let mut mac = MockMac::new(TC);
        mac.add_energy(EdValue {
            channel: 11,
            energy: 80,
        });
        mac.add_energy(EdValue {
            channel: 15,
            energy: 10,
        });
        let mut device = crate::ZigbeeDevice::builder(mac)
            .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
            .build_coordinator();
        let mut security_store = RamSecurityStateStore::new();
        block_on(device.start_or_resume_coordinator_with_security_store(&mut security_store))
            .unwrap();
        device.bdb_mut().attributes_mut().trust_center_allow_joins = true;
        device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
        device.mac_mut().clear_tx_history();
        (device, security_store)
    }

    fn coordinator() -> ZigbeeDevice<MockMac> {
        coordinator_with_security_store().0
    }

    fn restored_coordinator(security_store: &mut RamSecurityStateStore) -> ZigbeeDevice<MockMac> {
        let mut device = crate::ZigbeeDevice::builder(MockMac::new(TC)).build_coordinator();
        block_on(device.start_or_resume_coordinator_with_security_store(security_store)).unwrap();
        device.bdb_mut().attributes_mut().trust_center_allow_joins = true;
        device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
        device.mac_mut().clear_tx_history();
        device
    }

    fn begin_rotation<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
        security_store: &mut RamSecurityStateStore,
        method: NetworkKeyUpdateMethod,
    ) -> u8 {
        let target = runtime.prepare_network_key_rotation(device).unwrap();
        assert!(device.refresh_security_state(security_store).unwrap());
        runtime
            .commit_network_key_rotation(device, target, method)
            .unwrap();
        target
    }

    fn add_child(device: &mut ZigbeeDevice<MockMac>, address: IeeeAddress) -> ShortAddress {
        device
            .aps_mut()
            .nwk_mut()
            .handle_child_association(
                address,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap()
    }

    /// Re-installs a child at the short address it held before a reboot,
    /// as a restored child table would. Child addresses are stochastic, so a
    /// fresh association after a reboot is not expected to reproduce them.
    fn restore_child_at(
        device: &mut ZigbeeDevice<MockMac>,
        address: IeeeAddress,
        short: ShortAddress,
    ) {
        assert!(device.aps_mut().nwk_mut().restore_child(
            address,
            short,
            true,
            true,
            false,
            zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT,
        ));
    }

    fn begin_join<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
        address: IeeeAddress,
        short: ShortAddress,
    ) {
        block_on(runtime.handle_indication(
            device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: address,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }),
        ))
        .unwrap();
    }

    fn join<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
        address: IeeeAddress,
        short: ShortAddress,
    ) {
        begin_join(runtime, device, address, short);
        assert!(device.aps_mut().nwk_mut().authorize_child(short));
        runtime
            .handle_device_announce(device, address, short, 0x8C)
            .unwrap();
        block_on(runtime.poll(device)).unwrap();
    }

    fn sleepy_capability() -> u8 {
        CapabilityInfo {
            device_type_ffd: false,
            mains_powered: false,
            rx_on_when_idle: false,
            security_capable: true,
            allocate_address: true,
        }
        .to_byte()
    }

    fn add_sleepy_child(device: &mut ZigbeeDevice<MockMac>, address: IeeeAddress) -> ShortAddress {
        device
            .aps_mut()
            .nwk_mut()
            .handle_child_association(address, sleepy_capability())
            .unwrap()
    }

    fn poll_child(device: &mut ZigbeeDevice<MockMac>, short: ShortAddress) {
        let pan = device.aps().nwk().nib().pan_id;
        device
            .mac_mut()
            .enqueue_command_event(zigbee_mac::MacCommandEvent::DataRequest(
                zigbee_mac::MlmeDataRequestIndication {
                    source_address: zigbee_types::MacAddress::Short(pan, short),
                    destination_address: zigbee_types::MacAddress::Short(
                        pan,
                        ShortAddress::COORDINATOR,
                    ),
                    lqi: 200,
                    security_use: false,
                    acked_without_frame_pending: false,
                    ack_frame_pending: None,
                },
            ));
        block_on(device.service_parent_commands());
    }

    /// A joiner that never uses its network key (it cannot decrypt the
    /// Transport-Key: a wrong install key; or it is gone) is sent it once
    /// per retry interval only until `bdbTrustCenterNodeJoinTimeout`, also
    /// when no link-key exchange is required; then its admission is
    /// removed and nothing more goes out, also after a restart, which
    /// starts a new, equally bounded deadline.
    #[test]
    fn an_undelivered_network_key_is_resent_only_until_the_join_timeout() {
        for restart in [false, true] {
            let (mut device, mut security_store) = coordinator_with_security_store();
            lenient(&mut device);
            device
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            let short = add_child(&mut device, CHILD_A);
            let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
            block_on(runtime.initialize(&mut device)).unwrap();
            device.mac_mut().clear_tx_history();
            begin_join(&mut runtime, &mut device, CHILD_A, short);
            let (mut device, mut runtime) = if restart {
                run_seconds(&mut runtime, &mut device, 8);
                let saved = runtime.store_mut().load().unwrap().unwrap();
                let mut reboot_store = RamTrustCenterDeviceStore::new();
                reboot_store.store(&saved).unwrap();
                let mut rebooted = restored_coordinator(&mut security_store);
                lenient(&mut rebooted);
                rebooted
                    .bdb_mut()
                    .attributes_mut()
                    .trust_center_node_join_timeout = 15;
                restore_child_at(&mut rebooted, CHILD_A, short);
                let mut runtime = TrustCenterRuntime::new(reboot_store);
                block_on(runtime.initialize(&mut rebooted)).unwrap();
                (rebooted, runtime)
            } else {
                (device, runtime)
            };
            run_seconds(&mut runtime, &mut device, 60);
            let sent = device.mac().tx_history().len();
            // The first send, then one every 5 s within the 15 s deadline.
            assert!(
                (2..=1 + 15 / 5).contains(&sent),
                "restart {restart}: {sent} Transport-Keys"
            );
            let pending = runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .is_some_and(|stored| stored.network_key_pending && !stored.removal_pending);
            assert!(!pending, "restart {restart}: the admission ended");
            assert!(runtime.table().device(&CHILD_A).is_none());
            device.mac_mut().clear_tx_history();
            run_seconds(&mut runtime, &mut device, 120);
            assert!(
                device.mac().tx_history().is_empty(),
                "restart {restart}: nothing is resent afterwards"
            );
        }
    }

    /// A child of this node restored from a backup with a key that is not
    /// verified (here the well-known one of a legacy device) has not
    /// announced itself to this Trust Center: the restored child table gives
    /// its device type. When its first rejoin after the restore is a Trust
    /// Center rejoin and the coordinator restarts before it uses the key, it
    /// stays a member: the resends end, its record and key stay.
    #[test]
    fn a_restored_child_rejoining_across_a_restart_stays_a_member() {
        for restart in [false, true] {
            let (mut device, mut security_store) = coordinator_with_security_store();
            lenient(&mut device);
            device
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            let short = ShortAddress(0x4C21);
            restore_child_at(&mut device, CHILD_A, short);
            let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
            block_on(runtime.initialize(&mut device)).unwrap();
            runtime
                .restore_link_key(
                    &mut device,
                    CHILD_A,
                    DEFAULT_TC_LINK_KEY,
                    zigbee_bdb::trust_center::TrustCenterKeyOrigin::DefaultGlobal,
                    zigbee_bdb::trust_center::TrustCenterKeyAttributes::Provisional,
                    Some((TC, short)),
                )
                .unwrap();
            let restored = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
            assert_eq!(
                restored.is_router,
                Some(false),
                "the restored child table's type (an end device)"
            );
            // A device that is no child of this node gets no type.
            runtime
                .restore_link_key(
                    &mut device,
                    CHILD_B,
                    DEFAULT_TC_LINK_KEY,
                    zigbee_bdb::trust_center::TrustCenterKeyOrigin::DefaultGlobal,
                    zigbee_bdb::trust_center::TrustCenterKeyAttributes::Provisional,
                    None,
                )
                .unwrap();
            assert_eq!(
                runtime
                    .live_state()
                    .unwrap()
                    .device(&CHILD_B)
                    .unwrap()
                    .is_router,
                None
            );

            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: TC,
                    device_address: CHILD_A,
                    device_short_address: short,
                    status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
                }),
            ))
            .unwrap();
            assert!(runtime.table().network_key_delivery_for_member(&CHILD_A));
            let (mut device, mut runtime) = if restart {
                run_seconds(&mut runtime, &mut device, 3);
                let saved = runtime.store_mut().load().unwrap().unwrap();
                let mut reboot_store = RamTrustCenterDeviceStore::new();
                reboot_store.store(&saved).unwrap();
                let mut rebooted = restored_coordinator(&mut security_store);
                lenient(&mut rebooted);
                rebooted
                    .bdb_mut()
                    .attributes_mut()
                    .trust_center_node_join_timeout = 15;
                restore_child_at(&mut rebooted, CHILD_A, short);
                let mut runtime = TrustCenterRuntime::new(reboot_store);
                block_on(runtime.initialize(&mut rebooted)).unwrap();
                assert!(
                    runtime.table().network_key_delivery_for_member(&CHILD_A),
                    "re-armed as a member"
                );
                (rebooted, runtime)
            } else {
                (device, runtime)
            };
            run_seconds(&mut runtime, &mut device, 60);
            let kept = *runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap_or_else(|| panic!("restart {restart}: the restored child was removed"));
            assert!(
                !kept.network_key_pending && !kept.removal_pending,
                "restart {restart}"
            );
            assert_eq!(kept.device.link_key, DEFAULT_TC_LINK_KEY);
            assert!(
                runtime.table().device(&CHILD_A).is_some(),
                "restart {restart}"
            );
        }
    }

    /// A member's Trust Center rejoin whose network key is never used only
    /// stops being sent it, also when the coordinator restarts before the
    /// key is delivered: its record and committed key stay (the type its
    /// membership announced marks it a member after the restart).
    #[test]
    fn an_undelivered_member_rejoin_survives_a_restart() {
        for restart in [false, true] {
            let (mut device, mut security_store) = coordinator_with_security_store();
            lenient(&mut device);
            device
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            let short = add_child(&mut device, CHILD_A);
            let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
            block_on(runtime.initialize(&mut device)).unwrap();
            join(&mut runtime, &mut device, CHILD_A, short);
            let member = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
            assert!(!member.network_key_pending && member.is_router.is_some());
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: TC,
                    device_address: CHILD_A,
                    device_short_address: short,
                    status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
                }),
            ))
            .unwrap();
            let stored = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
            assert!(stored.network_key_pending, "restart {restart}");
            assert_eq!(
                stored.is_router, member.is_router,
                "restart {restart}: the member keeps its announced type"
            );
            assert!(runtime.table().network_key_delivery_for_member(&CHILD_A));
            let (mut device, mut runtime) = if restart {
                run_seconds(&mut runtime, &mut device, 3);
                let saved = runtime.store_mut().load().unwrap().unwrap();
                let mut reboot_store = RamTrustCenterDeviceStore::new();
                reboot_store.store(&saved).unwrap();
                let mut rebooted = restored_coordinator(&mut security_store);
                lenient(&mut rebooted);
                rebooted
                    .bdb_mut()
                    .attributes_mut()
                    .trust_center_node_join_timeout = 15;
                restore_child_at(&mut rebooted, CHILD_A, short);
                let mut runtime = TrustCenterRuntime::new(reboot_store);
                block_on(runtime.initialize(&mut rebooted)).unwrap();
                assert!(
                    runtime.table().network_key_delivery_for_member(&CHILD_A),
                    "re-armed as a member"
                );
                (rebooted, runtime)
            } else {
                (device, runtime)
            };
            run_seconds(&mut runtime, &mut device, 60);
            let kept = *runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap_or_else(|| panic!("restart {restart}: the member was removed"));
            assert!(
                !kept.network_key_pending && !kept.removal_pending,
                "restart {restart}"
            );
            assert_eq!(kept.device.link_key, member.device.link_key);
            assert!(
                runtime.table().device(&CHILD_A).is_some(),
                "restart {restart}"
            );
            device.mac_mut().clear_tx_history();
            run_seconds(&mut runtime, &mut device, 60);
            assert!(
                device.mac().tx_history().is_empty(),
                "restart {restart}: nothing is resent afterwards"
            );
        }
    }

    /// More network keys pending after a restart than the table has
    /// delivery deadlines (state of an earlier image): those without one are
    /// not sent again, their intent ends at the first poll; the others keep
    /// their bounded deadline.
    #[test]
    fn a_restored_network_key_without_a_delivery_deadline_is_not_resent() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        let mut saved = runtime.store_mut().load().unwrap().unwrap();
        let template = *saved.device(&CHILD_A).unwrap();
        assert!(template.network_key_pending);
        let extra = |n: usize| [0x60, n as u8, 0, 0, 0, 0, 0, 0x22];
        for n in 0..MAX_NETWORK_KEY_DELIVERIES {
            let mut copy = template;
            copy.device.ieee_address = extra(n);
            saved.upsert(copy).unwrap();
        }
        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store.store(&saved).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        lenient(&mut rebooted);
        restore_child_at(&mut rebooted, CHILD_A, short);
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        let last = extra(MAX_NETWORK_KEY_DELIVERIES - 1);
        assert!(runtime.table().network_key_delivery_pending(&CHILD_A));
        assert!(!runtime.table().network_key_delivery_pending(&last));
        run_seconds(&mut runtime, &mut rebooted, 1);
        let state = runtime.live_state().unwrap();
        assert!(
            !state.device(&last).unwrap().network_key_pending,
            "no deadline: the intent ends"
        );
        assert!(state.device(&CHILD_A).unwrap().network_key_pending);
        run_seconds(&mut runtime, &mut rebooted, 60);
        rebooted.mac_mut().clear_tx_history();
        run_seconds(&mut runtime, &mut rebooted, 60);
        assert!(rebooted.mac().tx_history().is_empty(), "nothing is resent");
        let state = runtime.live_state().unwrap();
        assert!(
            state
                .devices()
                .iter()
                .all(|stored| !stored.network_key_pending || stored.removal_pending)
        );
    }

    #[test]
    fn initial_sleepy_key_intent_survives_queue_loss_and_mac_delivery() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        assert!(device.mac().tx_history().is_empty());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        block_on(runtime.poll(&mut device)).unwrap();
        let saved = runtime.store_mut().load().unwrap().unwrap();
        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store.store(&saved).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        // The child never received the key, so it returns by an unsecured
        // rejoin that keeps its address (child addresses are stochastic).
        assert_eq!(
            rebooted.aps_mut().nwk_mut().handle_child_rejoin(
                short,
                CHILD_A,
                sleepy_capability(),
                false
            ),
            Ok(short)
        );
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert!(rebooted.mac().tx_history().is_empty());

        poll_child(&mut rebooted, short);
        assert_eq!(rebooted.mac().tx_history().len(), 1);
        assert!(rebooted.mac().tx_history()[0].indirect);
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending,
            "even MAC delivery is not proof of key installation"
        );
        poll_child(&mut rebooted, short);
        assert_eq!(
            rebooted.mac().tx_history().len(),
            1,
            "ordinary polls do not multiply retries"
        );
        block_on(
            rebooted
                .mac_mut()
                .delay_micros(INITIAL_NETWORK_KEY_RETRY_US),
        );
        block_on(runtime.poll(&mut rebooted)).unwrap();
        poll_child(&mut rebooted, short);
        assert_eq!(
            rebooted.mac().tx_history().len(),
            2,
            "lost delivery is retried after a bounded interval"
        );

        assert!(rebooted.aps_mut().nwk_mut().authorize_child(short));
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        runtime
            .handle_device_announce(&rebooted, CHILD_A, short, 0x80)
            .unwrap();
        assert!(
            !runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
    }

    #[test]
    fn initial_key_intent_creation_failure_never_sends_or_admits() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: TC,
                    device_address: CHILD_A,
                    device_short_address: short,
                    status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                }),
            )),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        block_on(device.mac_mut().delay_micros(1_000_000));
        block_on(runtime.poll(&mut device)).unwrap();
        poll_child(&mut device, short);
        assert!(device.mac().tx_history().is_empty());
        assert!(runtime.table().device(&CHILD_A).is_none());
        assert!(runtime.live_state().unwrap().device(&CHILD_A).is_none());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .is_none()
        );
        assert!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .is_none()
        );
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        poll_child(&mut device, short);
        assert_eq!(device.mac().tx_history().len(), 1);
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
    }

    #[test]
    fn a_failed_commit_whose_reload_fails_closes_until_reinitialized() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        poll_child(&mut device, short);
        assert!(device.aps_mut().nwk_mut().authorize_child(short));
        runtime.store_mut().fail_next_store = true;
        runtime.store_mut().fail_loads = true;
        assert_eq!(
            runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        // The mutated live state could not be re-synchronised: the runtime
        // refuses everything instead of running ahead of flash.
        assert!(!runtime.is_initialized());
        assert!(runtime.live_state().is_none());
        assert_eq!(
            runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        // Re-initialization restores the durable (pre-failure) intent.
        runtime.store_mut().fail_loads = false;
        block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
        assert!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
    }

    #[test]
    fn write_into_constructs_the_new_runtime_in_place() {
        let mut storage =
            core::mem::MaybeUninit::<TrustCenterRuntime<RamTrustCenterDeviceStore>>::uninit();
        // Poison: nothing may be read before it is written.
        unsafe {
            storage.as_mut_ptr().write_bytes(0xA5, 1);
            TrustCenterRuntime::write_into(storage.as_mut_ptr(), RamTrustCenterDeviceStore::new());
        }
        let runtime = unsafe { storage.assume_init_mut() };
        assert!(!runtime.is_initialized());
        assert!(runtime.live_state().is_none());
        assert_eq!(runtime.table().devices().count(), 0);
        assert!(!runtime.has_pending_transactions());
        assert_eq!(runtime.last_transport_error(), None);
        assert_eq!(runtime.pending_device_replay_tombstone(), None);
        assert_eq!(runtime.state, PersistentTrustCenterState::new([0; 8]));
        let mut device = coordinator();
        block_on(runtime.initialize(&mut device)).unwrap();
        assert!(runtime.is_initialized());
        unsafe { storage.assume_init_drop() };
    }

    #[test]
    fn initial_key_completion_failure_keeps_live_and_durable_intent() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        poll_child(&mut device, short);
        assert!(device.aps_mut().nwk_mut().authorize_child(short));
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        runtime
            .handle_device_announce(&device, CHILD_A, short, 0x80)
            .unwrap();
        assert!(
            !runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
    }

    #[test]
    fn new_initial_key_intent_does_not_complete_from_restored_authorization() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        assert!(device.aps().nwk().child_is_authorized(&CHILD_A));
        assert!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        let store = core::mem::take(runtime.store_mut());

        let mut rebooted = restored_coordinator(&mut security_store);
        assert!(
            rebooted
                .aps_mut()
                .nwk_mut()
                .restore_child(CHILD_A, short, true, true, false, 8)
        );
        let mut runtime = TrustCenterRuntime::new(store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
        runtime
            .handle_device_announce(&rebooted, CHILD_A, short, 0x8C)
            .unwrap();
        assert!(
            !runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );
    }

    #[test]
    fn device_announce_completion_is_atomic_and_does_not_admit_unknown_peers() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        runtime.store_mut().fail_next_store = true;
        runtime
            .handle_device_announce(&device, CHILD_B, ShortAddress(0x1234), 0x8E)
            .unwrap();
        assert!(runtime.store().fail_next_store);
        assert!(runtime.live_state().unwrap().device(&CHILD_B).is_none());
        assert_eq!(
            runtime.handle_device_announce(&device, CHILD_A, short, 0x8E),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        let live = runtime.live_state().unwrap().device(&CHILD_A).unwrap();
        assert!(live.network_key_pending);
        assert_eq!(live.is_router, None);
        let durable = runtime.store_mut().load().unwrap().unwrap();
        assert!(durable.device(&CHILD_A).unwrap().network_key_pending);
        assert_eq!(durable.device(&CHILD_A).unwrap().is_router, None);
        runtime
            .handle_device_announce(&device, CHILD_A, short, 0x8E)
            .unwrap();
        let durable = runtime.store_mut().load().unwrap().unwrap();
        assert!(!durable.device(&CHILD_A).unwrap().network_key_pending);
        assert_eq!(durable.device(&CHILD_A).unwrap().is_router, Some(true));
    }

    #[test]
    fn remote_initial_key_waits_for_child_evidence_not_tunnel_delivery() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let parent = add_child(&mut device, CHILD_A);
        let child = ShortAddress(0x3344);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent);
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }),
        ))
        .unwrap();
        assert_eq!(device.mac().tx_history().len(), 1);
        let snapshot = runtime.store_mut().load().unwrap().unwrap();
        assert!(snapshot.device(&CHILD_B).unwrap().network_key_pending);

        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store.store(&snapshot).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        restore_child_at(&mut rebooted, CHILD_A, parent);
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert_eq!(
            rebooted.mac().tx_history().len(),
            1,
            "reboot resends the tunnel"
        );
        runtime
            .handle_device_announce(&rebooted, CHILD_B, parent, 0x80)
            .unwrap();
        assert!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_B)
                .unwrap()
                .network_key_pending
        );
        runtime
            .handle_device_announce(&rebooted, CHILD_B, child, 0x80)
            .unwrap();
        assert!(
            !runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_B)
                .unwrap()
                .network_key_pending
        );
    }

    fn complete_pending_submission<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
    ) {
        assert!(runtime.pending_delivery.is_some());
        block_on(runtime.poll(device)).unwrap();
        assert_security_commands_do_not_request_ack(device);
    }

    /// Run the Trust Center for `secs` seconds of radio time, one poll per
    /// second.
    fn run_seconds<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
        secs: u32,
    ) {
        for _ in 0..secs {
            block_on(device.mac_mut().delay_micros(1_000_000));
            block_on(runtime.poll(device)).unwrap();
        }
    }

    fn lenient(device: &mut ZigbeeDevice<MockMac>) {
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_require_key_exchange = false;
    }

    /// `CHILD_B` joins through the router `CHILD_A` (Update-Device, then
    /// the tunnelled network key) and announces itself; returns its
    /// address. `CHILD_A` must already be admitted.
    fn join_through_router<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &mut ZigbeeDevice<MockMac>,
    ) -> ShortAddress {
        let child = ShortAddress(0x23D9);
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }),
        ))
        .unwrap();
        assert_eq!(device.mac().tx_history().len(), 1, "the tunnelled key");
        runtime
            .handle_device_announce(device, CHILD_B, child, 0x80)
            .unwrap();
        device.mac_mut().clear_tx_history();
        child
    }

    /// `address` is admitted at `(parent, short)` on the default global key,
    /// with no exchange running, in the table, the APS key table and the
    /// journal alike.
    fn assert_admitted_on_the_global_key<S: TrustCenterDeviceStore>(
        runtime: &mut TrustCenterRuntime<S>,
        device: &ZigbeeDevice<MockMac>,
        address: IeeeAddress,
        (parent, short): (IeeeAddress, ShortAddress),
    ) {
        let entry = *runtime.table().device(&address).expect("still admitted");
        assert_eq!(
            (
                entry.parent_address,
                entry.short_address,
                entry.link_key,
                entry.key_origin,
                entry.key_attributes,
                entry.join_timeout_remaining_secs,
            ),
            (
                parent,
                short,
                DEFAULT_TC_LINK_KEY,
                TrustCenterKeyOrigin::DefaultGlobal,
                TrustCenterKeyAttributes::Provisional,
                0,
            )
        );
        assert!(!runtime.table().has_pending_link_key_for(&address));
        // APS secures what it sends to the device (a Transport-Key on a
        // Trust Center rejoin) with the global key the device holds.
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&address, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .key,
            DEFAULT_TC_LINK_KEY
        );
        let persisted = runtime.store_mut().load().unwrap().unwrap();
        let stored = persisted.device(&address).expect("journaled");
        assert_eq!(stored.device, entry);
        assert!(stored.pending_link_key.is_none());
        assert!(!stored.network_key_pending);
        assert!(!stored.removal_pending);
    }

    /// The field failure (a SONOFF SNZB-01 on Z-Stack HA 1.2 behind a Tuya
    /// router): a legacy device never requests a key. With
    /// `bdbTrustCenterRequireKeyExchange` FALSE it stays admitted on the
    /// global key past `bdbTrustCenterNodeJoinTimeout`, no Remove-Device
    /// goes to its parent, and it survives a coordinator reboot.
    #[test]
    fn a_legacy_device_behind_a_router_stays_admitted_without_a_key_exchange() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        let parent = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent);
        let child = join_through_router(&mut runtime, &mut device);
        #[cfg(feature = "host-passthrough")]
        while runtime.take_host_event().is_some() {}

        run_seconds(&mut runtime, &mut device, 40);
        assert!(
            device.mac().tx_history().is_empty(),
            "no Remove-Device to the parent"
        );
        #[cfg(feature = "host-passthrough")]
        assert_eq!(runtime.take_host_event(), None, "not removed");
        assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_B, (CHILD_A, child));

        // A coordinator reboot restores it as it was.
        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store
            .store(&runtime.store_mut().load().unwrap().unwrap())
            .unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        lenient(&mut rebooted);
        restore_child_at(&mut rebooted, CHILD_A, parent);
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store))
            .unwrap();
        run_seconds(&mut runtime, &mut rebooted, 40);
        assert!(rebooted.mac().tx_history().is_empty());
        assert_admitted_on_the_global_key(&mut runtime, &rebooted, CHILD_B, (CHILD_A, child));

        // Having missed a network-key switch it Trust-Center-rejoins: it is
        // admitted again and gets the network key (under the global key).
        block_on(runtime.handle_indication(
            &mut rebooted,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child,
                status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            }),
        ))
        .unwrap();
        assert_eq!(rebooted.mac().tx_history().len(), 1, "the tunnelled key");
        runtime
            .handle_device_announce(&rebooted, CHILD_B, child, 0x80)
            .unwrap();
        rebooted.mac_mut().clear_tx_history();
        run_seconds(&mut runtime, &mut rebooted, 20);
        assert!(rebooted.mac().tx_history().is_empty());
        assert_admitted_on_the_global_key(&mut runtime, &rebooted, CHILD_B, (CHILD_A, child));
    }

    /// The field capture: the host's first unicast to a device that just
    /// joined behind a router went out as a Route Request, which the parent
    /// may not answer while its child is unauthenticated (R22 §4.6.3.2.1).
    /// The parent's Update-Device now routes the device through that parent
    /// (where the network key was tunnelled), with its identity recorded;
    /// the parent's "device left" drops the route.
    #[test]
    fn a_device_behind_a_router_is_routed_through_the_reporting_parent() {
        let (mut device, _) = coordinator_with_security_store();
        lenient(&mut device);
        let parent = device
            .aps_mut()
            .nwk_mut()
            .handle_child_association(
                CHILD_A,
                CapabilityInfo {
                    device_type_ffd: true,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent);
        let next_hop = |device: &ZigbeeDevice<MockMac>, short| {
            device.aps().nwk().routing_table().next_hop(short)
        };

        let child = join_through_router(&mut runtime, &mut device);
        assert_eq!(next_hop(&device, child), Some(parent));
        assert_eq!(device.aps().nwk().find_ieee_by_short(child), Some(CHILD_B));

        let report = |status| {
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child,
                status,
            })
        };
        block_on(runtime.handle_indication(&mut device, report(ApsUpdateDeviceStatus::DeviceLeft)))
            .unwrap();
        assert_eq!(next_hop(&device, child), None, "gone: no route");

        // Its secured rejoin through the same parent routes it again.
        block_on(runtime.handle_indication(
            &mut device,
            report(ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin),
        ))
        .unwrap();
        assert_eq!(next_hop(&device, child), Some(parent));
    }

    /// The BDB default (`bdbTrustCenterRequireKeyExchange` TRUE) is
    /// unchanged: the same device is removed through its parent.
    #[test]
    fn the_bdb_default_still_removes_a_device_that_skips_the_exchange() {
        let (mut device, _) = coordinator_with_security_store();
        assert!(device.bdb().attributes().trust_center_require_key_exchange);
        let parent = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent);
        // The parent completes its own exchange.
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let key = runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap()
            .key;
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: CHILD_A,
                key_type: 0x04,
                hash: derive_verify_key_hash(&key),
            }),
        ))
        .unwrap();
        block_on(runtime.poll(&mut device)).unwrap();
        complete_pending_submission(&mut runtime, &mut device);
        join_through_router(&mut runtime, &mut device);
        #[cfg(feature = "host-passthrough")]
        while runtime.take_host_event().is_some() {}

        run_seconds(&mut runtime, &mut device, 20);
        assert_eq!(device.mac().tx_history().len(), 1, "Remove-Device");
        assert!(runtime.table().device(&CHILD_B).is_none());
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Removed {
                device_address: CHILD_B,
                parent_address: CHILD_A,
                ..
            })
        ));
    }

    /// Without a required exchange an R21 device still gets and verifies a
    /// unique key, exactly as before.
    #[test]
    fn an_r21_device_still_completes_the_exchange_when_it_is_optional() {
        let mut device = coordinator();
        lenient(&mut device);
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined { admitted: true, .. })
        ));
        // Its announcement proves it holds the network key.
        #[cfg(feature = "host-passthrough")]
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Authorized {
                device_address: CHILD_A,
                short_address: short,
                result: 0,
                unique_link_key: false,
            })
        );
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let pending = runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap();
        assert!(pending.transported);
        assert_ne!(pending.key, DEFAULT_TC_LINK_KEY);
        // The exchange has its deadline.
        assert_eq!(
            runtime
                .table()
                .device(&CHILD_A)
                .unwrap()
                .join_timeout_remaining_secs,
            15
        );
        run_seconds(&mut runtime, &mut device, 5);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: CHILD_A,
                key_type: 0x04,
                hash: derive_verify_key_hash(&pending.key),
            }),
        ))
        .unwrap();
        block_on(runtime.poll(&mut device)).unwrap();
        complete_pending_submission(&mut runtime, &mut device);
        let entry = *runtime.table().device(&CHILD_A).unwrap();
        assert_eq!(
            (
                entry.link_key,
                entry.key_origin,
                entry.key_attributes,
                entry.join_timeout_remaining_secs
            ),
            (
                pending.key,
                TrustCenterKeyOrigin::GeneratedUnique,
                TrustCenterKeyAttributes::Verified,
                0
            )
        );
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .key,
            pending.key
        );
        #[cfg(feature = "host-passthrough")]
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Authorized {
                device_address: CHILD_A,
                short_address: short,
                result: 1,
                unique_link_key: true,
            })
        );
        run_seconds(&mut runtime, &mut device, 30);
        assert_eq!(runtime.table().device(&CHILD_A), Some(&entry));
    }

    /// A device that starts the exchange (Request-Key, the key goes out)
    /// and never verifies it keeps the key it was admitted with: the
    /// replacement is dropped (in the journal too), the device is not
    /// removed, and a later exchange starts afresh.
    #[test]
    fn an_abandoned_exchange_keeps_the_device_on_its_admission_key() {
        let mut device = coordinator();
        lenient(&mut device);
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        let request_key = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        });
        block_on(runtime.handle_indication(&mut device, request_key)).unwrap();
        let abandoned = runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap();
        assert!(abandoned.transported);
        assert!(runtime.table().has_pending_link_key_for(&CHILD_A));
        #[cfg(feature = "host-passthrough")]
        while runtime.take_host_event().is_some() {}
        device.mac_mut().clear_tx_history();

        run_seconds(&mut runtime, &mut device, 30);
        assert!(device.mac().tx_history().is_empty(), "no Remove-Device");
        #[cfg(feature = "host-passthrough")]
        assert_eq!(runtime.take_host_event(), None, "not removed");
        assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_A, (TC, short));
        // Its Verify-Key for the abandoned key proves nothing now.
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: CHILD_A,
                key_type: 0x04,
                hash: derive_verify_key_hash(&abandoned.key),
            }),
        ))
        .unwrap();
        assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_A, (TC, short));

        // A later Request-Key gets a fresh key, not the abandoned one.
        block_on(runtime.handle_indication(&mut device, request_key)).unwrap();
        let fresh = runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap();
        assert!(fresh.transported);
        assert_ne!(fresh.key, abandoned.key);
    }

    /// A durable removal whose parent was revoked first (power lost between
    /// the two, or the parent's revocation completing while the
    /// Remove-Device could not be sent) is completed locally. It used to
    /// fail the Trust Center's start and every later poll.
    #[test]
    fn a_removal_whose_parent_is_gone_completes_locally() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        let parent = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent);
        join_through_router(&mut runtime, &mut device);
        let mut snapshot = runtime.store_mut().load().unwrap().unwrap();
        snapshot.device_mut(&CHILD_B).unwrap().removal_pending = true;
        assert!(snapshot.remove(&CHILD_A));
        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store.store(&snapshot).unwrap();

        let mut rebooted = restored_coordinator(&mut security_store);
        lenient(&mut rebooted);
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store))
            .unwrap();
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(CHILD_B));
        runtime
            .complete_pending_device_revocation(&mut rebooted, CHILD_B)
            .unwrap();
        assert!(runtime.table().device(&CHILD_B).is_none());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_B)
                .is_none()
        );
        assert!(rebooted.mac().tx_history().is_empty());
        run_seconds(&mut runtime, &mut rebooted, 5);
    }

    fn assert_security_commands_do_not_request_ack(device: &ZigbeeDevice<MockMac>) {
        use zigbee_aps::frames::{ApsFrameType, ApsHeader};
        use zigbee_nwk::frames::{NwkFrameType, NwkHeader};
        use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

        for record in device.mac().tx_history() {
            let bytes = record.payload.as_slice();
            let (nwk, header_len) = NwkHeader::parse(bytes).unwrap();
            if nwk.frame_control.frame_type != NwkFrameType::Data as u8 {
                continue;
            }
            let plaintext;
            let payload = if nwk.frame_control.security {
                let (security, security_len) =
                    NwkSecurityHeader::parse(&bytes[header_len..]).unwrap();
                let aad_len = header_len + security_len;
                let mut aad = bytes[..aad_len].to_vec();
                aad[header_len] = (aad[header_len] & !0x07) | 0x05;
                let key = device
                    .aps()
                    .nwk()
                    .security()
                    .key_by_seq(security.key_seq_number)
                    .unwrap();
                plaintext = NwkSecurity::new()
                    .decrypt(&aad, &bytes[aad_len..], &key.key, &security)
                    .unwrap();
                plaintext.as_slice()
            } else {
                &bytes[header_len..]
            };
            let (aps, _) = ApsHeader::parse(payload).unwrap();
            if aps.frame_control.frame_type == ApsFrameType::Command as u8 {
                assert!(!aps.frame_control.ack_request, "R22 4.4.10 requires AR=0");
            }
        }
    }

    #[test]
    fn unique_tclk_keeps_the_old_key_until_verify_and_survives_a_runtime_restart() {
        let mut device = coordinator();
        let child_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_short);
        device.mac_mut().clear_tx_history();

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let pending = runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap();
        assert!(pending.transported);
        assert_ne!(pending.key, DEFAULT_TC_LINK_KEY);
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .key,
            DEFAULT_TC_LINK_KEY,
            "the old key remains usable until Verify-Key succeeds"
        );

        let persisted = runtime.store_mut().load().unwrap().unwrap();
        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store.store(&persisted).unwrap();
        device.aps_mut().security_mut().clear_keys();
        device.mac_mut().clear_tx_history();
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize(&mut device)).unwrap();
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().link_key,
            DEFAULT_TC_LINK_KEY
        );
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .key,
            DEFAULT_TC_LINK_KEY
        );

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let resent = runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap();
        assert_eq!(resent.key, pending.key);
        assert!(resent.transported);
        device.mac_mut().clear_tx_history();

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: CHILD_A,
                key_type: 0x04,
                hash: derive_verify_key_hash(&pending.key),
            }),
        ))
        .unwrap();
        assert_eq!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending,
            Some(0)
        );
        block_on(runtime.poll(&mut device)).unwrap();
        let committed = runtime.store_mut().load().unwrap().unwrap();
        let committed = committed.device(&CHILD_A).unwrap();
        assert!(committed.pending_link_key.is_none());
        assert_eq!(committed.confirm_key_pending, Some(0));
        assert_eq!(committed.device.link_key, pending.key);
        assert_eq!(
            committed.device.key_origin,
            TrustCenterKeyOrigin::GeneratedUnique
        );
        assert_eq!(
            committed.device.key_attributes,
            TrustCenterKeyAttributes::Verified
        );
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .key,
            pending.key
        );
        complete_pending_submission(&mut runtime, &mut device);
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending
                .is_none()
        );

        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: CHILD_A,
                key_type: 0x04,
                hash: derive_verify_key_hash(&pending.key),
            }),
        ))
        .unwrap();
        block_on(runtime.poll(&mut device)).unwrap();
        assert_eq!(
            device.mac().tx_history().len(),
            1,
            "a repeated Verify-Key restages and resends Confirm-Key"
        );
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending,
            Some(0)
        );
        complete_pending_submission(&mut runtime, &mut device);
        let repeated = runtime.store_mut().load().unwrap().unwrap();
        let repeated = repeated.device(&CHILD_A).unwrap();
        assert!(repeated.pending_link_key.is_none());
        assert!(repeated.confirm_key_pending.is_none());
    }

    #[test]
    // Asserts a per-key reservation commit before Confirm-Key; with
    // `global-aps-counter` the global reservation covers it.
    #[cfg(not(feature = "global-aps-counter"))]
    fn confirm_key_send_intent_survives_reboot_and_completes_without_aps_ack() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let child_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_short);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let key = runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .pending_link_key
            .unwrap()
            .key;
        device.mac_mut().clear_tx_history();

        let verification = ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&key),
        };
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            block_on(runtime.handle_verify_key(&mut device, verification)),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().link_key,
            DEFAULT_TC_LINK_KEY
        );
        let unchanged = runtime.live_state().unwrap().device(&CHILD_A).unwrap();
        assert_eq!(unchanged.device.link_key, DEFAULT_TC_LINK_KEY);
        assert!(unchanged.pending_link_key.is_some());
        assert!(unchanged.confirm_key_pending.is_none());
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(
            runtime.store_mut().load().unwrap().as_ref(),
            runtime.live_state()
        );

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(verification),
        ))
        .unwrap();
        assert_eq!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending,
            Some(0)
        );
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            block_on(runtime.resume_confirm_key(&mut device, CHILD_A)),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert!(runtime.pending_delivery.is_some());
        assert_eq!(
            device.mac().tx_history().len(),
            1,
            "Confirm-Key submission precedes the failed counter checkpoint: {:?}, pending {:?}",
            runtime.last_transport_error(),
            runtime.pending_delivery
        );
        let live = device
            .aps_mut()
            .security_mut()
            .find_key_mut(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        live.incoming_frame_counter = 23;
        live.incoming_frame_counter_valid = true;
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            block_on(runtime.resume_confirm_key(&mut device, CHILD_A)),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert!(runtime.pending_delivery.is_some());
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .incoming_frame_counter,
            23,
            "bookkeeping retries must not repeat Confirm-Key's incoming-counter reset"
        );
        assert_eq!(
            device.mac().tx_history().len(),
            1,
            "failed send bookkeeping must not resend"
        );
        assert_security_commands_do_not_request_ack(&device);
        let durable = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(
            durable.device(&CHILD_A).unwrap().confirm_key_pending,
            Some(0)
        );

        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&durable).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        restore_child_at(&mut rebooted, CHILD_A, child_short);
        rebooted.mac_mut().clear_tx_history();
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert_eq!(
            rebooted.mac().tx_history().len(),
            1,
            "restart resends the durable Confirm-Key obligation: {:?}",
            runtime.last_transport_error()
        );
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending,
            Some(0)
        );

        complete_pending_submission(&mut runtime, &mut rebooted);
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .confirm_key_pending
                .is_none()
        );
    }

    #[test]
    fn remote_remove_device_revokes_after_local_submission_and_replay_tombstone() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let parent_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent_short);
        let child_short = ShortAddress(0x3344);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child_short,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }),
        ))
        .unwrap();
        device.mac_mut().clear_tx_history();

        runtime
            .stage_removal(&mut device, CHILD_B, CHILD_A, child_short)
            .unwrap();
        block_on(runtime.resume_removal(&mut device, CHILD_B)).unwrap();
        assert_eq!(device.mac().tx_history().len(), 1);
        let durable = runtime.store_mut().load().unwrap().unwrap();
        assert!(durable.device(&CHILD_B).unwrap().removal_pending);

        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&durable).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        restore_child_at(&mut rebooted, CHILD_A, parent_short);
        rebooted.mac_mut().clear_tx_history();
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert_eq!(
            rebooted.mac().tx_history().len(),
            1,
            "restart resends the uncommitted Remove-Device send intent: {:?}",
            runtime.last_transport_error()
        );
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_B)
                .unwrap()
                .removal_pending
        );

        complete_pending_submission(&mut runtime, &mut rebooted);
        let address = runtime.pending_device_replay_tombstone().unwrap();
        security_store
            .tombstone_replay_counters(crate::security_store::ReplayCounterTombstone::Device(
                address,
            ))
            .unwrap();
        runtime
            .complete_pending_device_revocation(&mut rebooted, address)
            .unwrap();
        let completed = runtime.store_mut().load().unwrap().unwrap();
        assert!(completed.device(&CHILD_B).is_none());
        assert!(completed.device(&CHILD_A).is_some());
    }

    #[test]
    fn application_key_broker_delivers_one_key_without_installing_it_at_the_tc() {
        let mut device = coordinator();
        let child_a_short = add_child(&mut device, CHILD_A);
        let child_b_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_a_short);
        join(&mut runtime, &mut device, CHILD_B, child_b_short);
        device.mac_mut().clear_tx_history();

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::ApplicationLink,
                partner_address: Some(CHILD_B),
            }),
        ))
        .unwrap();

        assert!(runtime.has_pending_transactions());
        assert_eq!(device.mac().tx_history().len(), 1);
        complete_pending_submission(&mut runtime, &mut device);
        assert_eq!(device.mac().tx_history().len(), 2);
        complete_pending_submission(&mut runtime, &mut device);
        assert!(!runtime.has_pending_transactions());
        assert!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::ApplicationLinkKey)
                .is_none()
        );
        assert!(
            device
                .aps()
                .security()
                .find_key(&CHILD_B, ApsKeyType::ApplicationLinkKey)
                .is_none()
        );
    }

    #[test]
    fn application_key_submission_failure_preserves_the_generation_and_progress() {
        let mut device = coordinator();
        let child_a_short = add_child(&mut device, CHILD_A);
        let child_b_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_a_short);
        join(&mut runtime, &mut device, CHILD_B, child_b_short);
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::ApplicationLink,
                partner_address: Some(CHILD_B),
            }),
        ))
        .unwrap();
        let generation = runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .unwrap()
            .key;

        for submitted in 1..=2 {
            assert_eq!(device.mac().tx_history().len(), submitted);
            runtime.store_mut().fail_next_store = true;
            assert_eq!(
                block_on(runtime.resume_application_link_key(&mut device)),
                Err(TrustCenterRuntimeError::Store(
                    TrustCenterStoreError::Hardware
                ))
            );
            assert_eq!(device.mac().tx_history().len(), submitted);
            let durable = runtime.store_mut().load().unwrap().unwrap();
            assert_eq!(runtime.live_state(), Some(&durable));
            assert_eq!(durable.pending_application_key().unwrap().key, generation);
            assert!(runtime.pending_delivery.is_some());
            block_on(runtime.resume_application_link_key(&mut device)).unwrap();
        }
        assert!(
            runtime
                .live_state()
                .unwrap()
                .pending_application_key()
                .is_none()
        );
        assert_eq!(device.mac().tx_history().len(), 2);
        assert_security_commands_do_not_request_ack(&device);
    }

    #[test]
    fn application_key_allowlist_is_directional_and_durable() {
        let mut device = coordinator();
        let child_a_short = add_child(&mut device, CHILD_A);
        let child_b_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_a_short);
        join(&mut runtime, &mut device, CHILD_B, child_b_short);
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_application_key_request_policy =
            zigbee_bdb::attributes::ApplicationLinkKeyRequestPolicy::AllowListOnly;
        device.mac_mut().clear_tx_history();

        let request = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::ApplicationLink,
            partner_address: Some(CHILD_B),
        });
        block_on(runtime.handle_indication(&mut device, request)).unwrap();
        assert!(device.mac().tx_history().is_empty());

        runtime
            .allow_application_key_request(&device, CHILD_A, CHILD_B)
            .unwrap();
        block_on(runtime.handle_indication(&mut device, request)).unwrap();
        assert_eq!(device.mac().tx_history().len(), 1);
        complete_pending_submission(&mut runtime, &mut device);
        assert_eq!(device.mac().tx_history().len(), 2);
        complete_pending_submission(&mut runtime, &mut device);
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .application_key_request_allowed(&CHILD_A, &CHILD_B)
        );

        device.mac_mut().clear_tx_history();
        let reverse = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_B,
            key_type: ApsRequestKeyType::ApplicationLink,
            partner_address: Some(CHILD_A),
        });
        block_on(runtime.handle_indication(&mut device, reverse)).unwrap();
        assert!(device.mac().tx_history().is_empty());
    }

    #[test]
    fn idle_poll_does_not_rewrite_the_trust_center_journal() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(CountingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        let stores_after_initialize = runtime.store().stores;

        block_on(device.mac_mut().delay_micros(1_000_000));
        block_on(runtime.poll(&mut device)).unwrap();

        assert_eq!(runtime.store().stores, stores_after_initialize);
    }

    #[test]
    fn poll_clock_handles_u32_monotonic_wrap() {
        let mut device = coordinator();
        block_on(
            device
                .mac_mut()
                .delay_micros(u32::MAX.saturating_sub(500_000)),
        );
        let mut runtime = TrustCenterRuntime::new(CountingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();

        block_on(device.mac_mut().delay_micros(1_000_000));
        block_on(runtime.poll(&mut device)).unwrap();

        assert_eq!(runtime.residual_us, 0);
        assert_eq!(
            runtime.last_poll_us,
            u32::MAX.saturating_sub(500_000).wrapping_add(1_000_000)
        );
    }

    #[test]
    fn broadcast_network_key_rotation_switches_only_after_distribution_is_durable() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let old_sequence = device
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number;
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let target = begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Broadcast,
        );
        assert_eq!(
            runtime.prepare_network_key_rotation(&mut device),
            Err(TrustCenterRuntimeError::NetworkKeyRotationInProgress)
        );

        device.mac_mut().clear_tx_history();
        block_on(runtime.poll(&mut device)).unwrap();
        assert_eq!(device.mac().tx_history().len(), 2);
        let first = device.mac().tx_history()[0].payload.as_slice();
        let second = device.mac().tx_history()[1].payload.as_slice();
        assert_eq!(u16::from_le_bytes([first[2], first[3]]), 0xFFFF);
        assert_eq!(u16::from_le_bytes([second[2], second[3]]), 0xFFFD);
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::Activating
        );
        assert_eq!(
            device
                .aps()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .seq_number,
            old_sequence,
            "the coordinator remains on the old key until Switch-Key is sent"
        );

        assert!(runtime.activate_pending_network_key(&mut device).unwrap());
        assert!(device.refresh_security_state(&mut security_store).unwrap());
        runtime
            .complete_network_key_rotation(&mut device, &mut security_store)
            .unwrap();
        assert!(runtime.network_key_rotation().is_none());
        assert_eq!(device.aps().nwk().nib().active_key_seq_number, target);
        let persisted = security_store.load().unwrap().unwrap();
        assert_eq!(persisted.key_sequence, target);
        assert!(persisted.staged_network_key_present);
        assert_eq!(persisted.staged_key_sequence, old_sequence);
        assert!(persisted.secondary_network_key_is_previous);
    }

    #[test]
    fn populated_network_restarts_propagation_wait_after_reboot() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_require_key_exchange = false;
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Broadcast,
        );
        device.mac_mut().clear_tx_history();
        block_on(runtime.poll(&mut device)).unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );
        assert_eq!(
            device.mac().tx_history().len(),
            1,
            "no immediate Switch-Key"
        );
        block_on(
            device
                .mac_mut()
                .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US - 1),
        );
        block_on(runtime.poll(&mut device)).unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );

        let mut reboot_store = RamTrustCenterDeviceStore::new();
        reboot_store
            .store(&runtime.store_mut().load().unwrap().unwrap())
            .unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        let mut runtime = TrustCenterRuntime::new(reboot_store);
        block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store))
            .unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );
        assert!(rebooted.mac().tx_history().is_empty());
        block_on(
            rebooted
                .mac_mut()
                .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US),
        );
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::Activating
        );
        assert_eq!(rebooted.mac().tx_history().len(), 1);
    }

    #[test]
    fn unicast_rotation_requires_known_roles_and_skips_end_devices() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_require_key_exchange = false;
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
        device.refresh_security_state(&mut security_store).unwrap();
        assert_eq!(
            runtime.commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast),
            Err(TrustCenterRuntimeError::RouterListIncomplete)
        );
        assert!(runtime.network_key_rotation().is_none());
        runtime
            .handle_device_announce(&device, CHILD_A, short, 0x80)
            .unwrap();
        runtime
            .commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast)
            .unwrap();
        device.mac_mut().clear_tx_history();
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(
            device.mac().tx_history().is_empty(),
            "R22 unicast policy targets routers only"
        );
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );
    }

    #[test]
    fn switching_phase_reboots_before_local_activation_and_resends_switch_key() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let old_sequence = device
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number;
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let target = begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Broadcast,
        );
        let mut switching = runtime.store_mut().load().unwrap().unwrap();
        switching.set_rotation(Some(NetworkKeyRotation {
            target_sequence: target,
            phase: NetworkKeyRotationPhase::Switching,
            method: NetworkKeyUpdateMethod::Broadcast,
        }));
        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&switching).unwrap();

        let mut rebooted = restored_coordinator(&mut security_store);
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store))
            .unwrap();
        assert_eq!(rebooted.mac().tx_history().len(), 1);
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::Activating
        );
        assert_eq!(
            rebooted
                .aps()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .seq_number,
            old_sequence
        );
    }

    #[test]
    fn unicast_rotation_resumes_per_device_progress_after_transport_failure_and_reboot() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_require_key_exchange = false;
        let child_a_short = add_child(&mut device, CHILD_A);
        let child_b_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_a_short);
        join(&mut runtime, &mut device, CHILD_B, child_b_short);
        runtime
            .handle_device_announce(&device, CHILD_A, child_a_short, 0x8E)
            .unwrap();
        runtime
            .handle_device_announce(&device, CHILD_B, child_b_short, 0x8E)
            .unwrap();
        let target = begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Unicast,
        );

        device.mac_mut().clear_tx_history();
        device.mac_mut().set_tx_failures(1);
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(matches!(
            runtime.last_transport_error(),
            Some(TrustCenterRuntimeError::Aps(_))
        ));
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .devices()
                .iter()
                .all(|stored| !stored.new_network_key_delivered)
        );

        block_on(runtime.poll(&mut device)).unwrap();
        let after_first = runtime.store_mut().load().unwrap().unwrap();
        assert!(
            runtime.pending_delivery.is_none(),
            "R22 Transport-Key does not request APS ACK"
        );
        assert_eq!(
            after_first
                .devices()
                .iter()
                .filter(|stored| stored.new_network_key_delivered)
                .count(),
            1
        );

        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&after_first).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        restore_child_at(&mut rebooted, CHILD_A, child_a_short);
        restore_child_at(&mut rebooted, CHILD_B, child_b_short);
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .devices()
                .iter()
                .filter(|stored| stored.new_network_key_delivered)
                .count(),
            2
        );
        let after_second = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(
            after_second
                .devices()
                .iter()
                .filter(|stored| stored.new_network_key_delivered)
                .count(),
            2
        );

        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );
        block_on(
            rebooted
                .mac_mut()
                .delay_micros(NETWORK_KEY_PROPAGATION_DELAY_US),
        );
        block_on(runtime.poll(&mut rebooted)).unwrap();
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::Activating
        );
        runtime.activate_pending_network_key(&mut rebooted).unwrap();
        rebooted
            .refresh_security_state(&mut security_store)
            .unwrap();
        runtime
            .complete_network_key_rotation(&mut rebooted, &mut security_store)
            .unwrap();
        assert_eq!(
            rebooted
                .aps()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .seq_number,
            target
        );
    }

    #[test]
    fn activating_phase_survives_reboot_before_and_after_the_security_checkpoint() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let target = begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Broadcast,
        );
        block_on(runtime.poll(&mut device)).unwrap();
        let activating = runtime.store_mut().load().unwrap().unwrap();

        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&activating).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert!(runtime.activate_pending_network_key(&mut rebooted).unwrap());
        assert!(
            rebooted
                .refresh_security_state(&mut security_store)
                .unwrap()
        );

        let mut trust_center_store = RamTrustCenterDeviceStore::new();
        trust_center_store.store(&activating).unwrap();
        let mut checkpointed_reboot = restored_coordinator(&mut security_store);
        let mut runtime = TrustCenterRuntime::new(trust_center_store);
        block_on(runtime.initialize(&mut checkpointed_reboot)).unwrap();
        assert!(
            !runtime
                .activate_pending_network_key(&mut checkpointed_reboot)
                .unwrap()
        );
        runtime
            .complete_network_key_rotation(&mut checkpointed_reboot, &mut security_store)
            .unwrap();
        assert_eq!(
            checkpointed_reboot
                .aps()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .seq_number,
            target
        );
    }

    #[test]
    fn rotation_cooldown_uses_completion_time_across_clock_wrap() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let advance = u32::MAX - device.mac().monotonic_micros() - 4_000_000;
        block_on(device.mac_mut().delay_micros(advance));
        begin_rotation(
            &mut runtime,
            &mut device,
            &mut security_store,
            NetworkKeyUpdateMethod::Broadcast,
        );
        block_on(runtime.poll(&mut device)).unwrap();
        runtime.activate_pending_network_key(&mut device).unwrap();
        device.refresh_security_state(&mut security_store).unwrap();
        runtime
            .complete_network_key_rotation(&mut device, &mut security_store)
            .unwrap();
        runtime.residual_us = 999_999;

        let cooldown_us = u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000;
        block_on(device.mac_mut().delay_micros(cooldown_us - 1));
        assert_eq!(
            runtime.prepare_network_key_rotation(&mut device),
            Err(TrustCenterRuntimeError::NetworkKeyRotationCooldown)
        );
        block_on(device.mac_mut().delay_micros(1));
        assert!(runtime.prepare_network_key_rotation(&mut device).is_ok());
    }

    #[test]
    fn rotation_sequence_wraps_from_255_to_zero() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        {
            let nwk = device.aps_mut().nwk_mut();
            nwk.security_mut().set_network_key([0xA5; 16], 0xFF);
            nwk.nib_mut().active_key_seq_number = 0xFF;
        }
        assert!(device.refresh_security_state(&mut security_store).unwrap());
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();

        let cooldown_us = u32::from(device.aps().nwk().nib().broadcast_delivery_time) * 1_000_000;
        block_on(device.mac_mut().delay_micros(cooldown_us));
        assert_eq!(
            runtime.prepare_network_key_rotation(&mut device).unwrap(),
            0
        );
    }

    #[test]
    fn failed_intent_commit_leaves_a_recoverable_orphaned_staged_key() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
        assert!(device.refresh_security_state(&mut security_store).unwrap());
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            runtime.commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Broadcast),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        let durable = runtime.store_mut().inner.load().unwrap().unwrap();
        assert!(durable.rotation().is_none());

        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&durable).unwrap();
        let mut rebooted = restored_coordinator(&mut security_store);
        let mut runtime = TrustCenterRuntime::new(store);
        block_on(runtime.initialize(&mut rebooted)).unwrap();
        assert!(runtime.has_orphaned_network_key_preparation(&rebooted));
        assert_eq!(
            runtime.prepare_network_key_rotation(&mut rebooted).unwrap(),
            target
        );
    }

    #[test]
    fn configured_period_marks_rotation_due_without_rewriting_the_store() {
        let mut device = coordinator();
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_network_key_update_period = 1;
        let mut runtime = TrustCenterRuntime::new(CountingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        let stores = runtime.store().stores;
        block_on(device.mac_mut().delay_micros(60_000_000));
        block_on(runtime.poll(&mut device)).unwrap();

        assert!(runtime.network_key_rotation_due(&device));
        assert_eq!(runtime.store().stores, stores);
    }

    #[test]
    fn authenticated_policy_denials_do_not_stop_the_trust_center() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let unknown = [0x99; 8];

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: unknown,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
                source_address: unknown,
                key_type: 0x04,
                hash: [0; 16],
            }),
        ))
        .unwrap();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RemoveDevice(ApsmeRemoveDeviceIndication {
                source_address: unknown,
                child_address: CHILD_A,
            }),
        ))
        .unwrap();

        assert!(!runtime.has_pending_transactions());
    }

    #[test]
    fn restore_barrier_blocks_pending_delivery_and_indications() {
        let mut device = coordinator();
        let child_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        begin_join(&mut runtime, &mut device, CHILD_A, child_short);
        let mut snapshot = runtime.store_mut().load().unwrap().unwrap();
        snapshot.device_mut(&CHILD_A).unwrap().network_key_pending = true;
        runtime.store_mut().store(&snapshot).unwrap();
        device.mac_mut().clear_tx_history();

        runtime.restore_before_replay(&mut device).unwrap();
        assert!(!runtime.is_initialized());
        assert_eq!(
            block_on(runtime.poll(&mut device)),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        assert_eq!(
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: TC,
                    device_address: CHILD_A,
                    device_short_address: child_short,
                    status: ApsUpdateDeviceStatus::DeviceLeft,
                }),
            )),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        assert!(device.mac().tx_history().is_empty());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .unwrap()
                .network_key_pending
        );

        device
            .restore_incoming_replay_state(&mut RamSecurityStateStore::new())
            .unwrap();
        block_on(runtime.resume_after_replay_restore(&mut device)).unwrap();
        assert!(runtime.is_initialized());
        assert!(!device.mac().tx_history().is_empty());
    }

    #[test]
    fn failed_restore_of_a_live_runtime_closes_the_barrier() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime.store_mut().fail_next_store = true;
        device.mac_mut().clear_tx_history();
        assert_eq!(
            runtime.restore_before_replay(&mut device),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert!(!runtime.is_initialized());
        assert_eq!(
            block_on(runtime.poll(&mut device)),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        assert_eq!(
            block_on(runtime.resume_after_replay_restore(&mut device)),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        assert!(device.mac().tx_history().is_empty());
        runtime.restore_before_replay(&mut device).unwrap();
        block_on(runtime.resume_after_replay_restore(&mut device)).unwrap();
        assert!(runtime.is_initialized());
    }

    #[test]
    fn duplicate_device_left_for_unknown_device_is_idempotent() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let unknown = [0x99; 8];

        for _ in 0..2 {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: TC,
                    device_address: unknown,
                    device_short_address: ShortAddress(0x4455),
                    status: ApsUpdateDeviceStatus::DeviceLeft,
                }),
            ))
            .unwrap();
            assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
            runtime
                .complete_pending_device_revocation(&mut device, unknown)
                .unwrap();
        }

        assert!(!runtime.has_pending_transactions());
    }

    /// A restored child without a link key (an EZSP backup lists only its
    /// address) rejoins its parent, the NCP, with a network-secured Rejoin
    /// Request: the Trust Center admits it, keeps it, and installs no key.
    #[test]
    fn a_secured_rejoin_of_a_restored_child_without_a_key_is_admitted_and_kept() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_A,
                admitted: true,
                ..
            })
        ));
        let entry = *runtime.table().device(&CHILD_A).unwrap();
        assert_eq!(entry.key_origin, TrustCenterKeyOrigin::Unknown);
        assert_eq!((entry.parent_address, entry.short_address), (TC, short));
        // Durable, without a removal or a key transport on the air.
        let stored = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(
            stored.device(&CHILD_A).unwrap().device.key_origin,
            TrustCenterKeyOrigin::Unknown
        );
        assert!(!runtime.has_pending_transactions());
        assert!(runtime.pending_delivery.is_none());
        assert!(device.mac().tx_history().is_empty());
        // No APS standing: a private key nobody else holds is installed, so
        // APS never falls back to the default global key for the device.
        let private = device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .expect("a private key")
            .key;
        assert_ne!(private, DEFAULT_TC_LINK_KEY);
        assert_ne!(private, [0; 16]);
        assert_eq!(private, entry.link_key);
        assert_eq!(stored.device(&CHILD_A).unwrap().device.link_key, private);
        // The child stays where it was, past any join deadline.
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(
            device
                .aps()
                .nwk()
                .neighbor_table()
                .children()
                .any(|child| child.ieee_address == CHILD_A)
        );
        assert!(runtime.table().device(&CHILD_A).is_some());
    }

    /// A device registered with an unknown key (anyone holding the network
    /// key can get there with a secured rejoin) is no parent: its
    /// Update-Devices neither move a known device nor report it gone.
    #[test]
    fn an_unknown_key_device_is_not_an_update_device_parent() {
        let mut device = coordinator();
        let victim_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_B, victim_short);
        let victim = *runtime.table().device(&CHILD_B).unwrap();
        let rogue_short = add_sleepy_child(&mut device, CHILD_A);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: rogue_short,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        assert!(!runtime.table().device(&CHILD_A).unwrap().link_key_known());
        #[cfg(feature = "host-passthrough")]
        while runtime.take_host_event().is_some() {}
        device.mac_mut().clear_tx_history();
        for (short, status) in [
            (0x5A5A, ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin),
            (0x5A5A, ApsUpdateDeviceStatus::DeviceLeft),
            (victim_short.0, ApsUpdateDeviceStatus::DeviceLeft),
        ] {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: CHILD_A,
                    device_address: CHILD_B,
                    device_short_address: ShortAddress(short),
                    status,
                }),
            ))
            .unwrap();
        }
        assert_eq!(runtime.table().device(&CHILD_B), Some(&victim));
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_B)
                .unwrap()
                .device,
            victim
        );
        #[cfg(feature = "host-passthrough")]
        assert_eq!(runtime.take_host_event(), None);
        assert!(device.mac().tx_history().is_empty());
    }

    /// Unicast network-key distribution needs a key shared with each
    /// router: an unknown-key device is skipped (never sent the key under
    /// its private or the global key) and does not block the router list.
    #[test]
    fn unicast_rotation_skips_unknown_key_devices() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
        device.refresh_security_state(&mut security_store).unwrap();
        // Its role is unknown, yet it does not hold up the router list.
        runtime
            .commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast)
            .unwrap();
        // Even announced as a router, it is not a target.
        runtime
            .handle_device_announce(&device, CHILD_A, short, 0x8E)
            .unwrap();
        device.mac_mut().clear_tx_history();
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(
            runtime.network_key_rotation().unwrap().phase,
            NetworkKeyRotationPhase::WaitingForPropagation
        );
    }

    /// An application key with an unknown-key partner could never reach it:
    /// the request is refused and nothing is staged.
    #[test]
    fn an_application_key_with_an_unknown_key_partner_is_refused() {
        let mut device = coordinator();
        let known = add_child(&mut device, CHILD_B);
        let unknown = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_B, known);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: unknown,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        device.mac_mut().clear_tx_history();
        for (source, partner) in [(CHILD_B, CHILD_A), (CHILD_A, CHILD_B)] {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                    source_address: source,
                    key_type: ApsRequestKeyType::ApplicationLink,
                    partner_address: Some(partner),
                }),
            ))
            .unwrap();
        }
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: CHILD_A,
                key_type: ApsRequestKeyType::TrustCenterLink,
                partner_address: None,
            }),
        ))
        .unwrap();
        let live = runtime.live_state().unwrap();
        assert!(live.pending_application_key().is_none());
        assert!(live.device(&CHILD_A).unwrap().pending_link_key.is_none());
        assert!(device.mac().tx_history().is_empty());
    }

    /// The single pending application key cannot hold every other pair off
    /// forever: undelivered after its timeout (counted again from the first
    /// poll after a reboot), it is dropped and another pair may ask.
    #[test]
    fn an_undeliverable_application_key_expires_even_across_a_reboot() {
        let mut device = coordinator();
        // No initial key exchange: the partners stay for the whole wait.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_require_key_exchange = false;
        let a = add_child(&mut device, CHILD_A);
        let b = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, a);
        join(&mut runtime, &mut device, CHILD_B, b);
        device.mac_mut().set_tx_failures(u32::MAX);
        let request = |source, partner| {
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: source,
                key_type: ApsRequestKeyType::ApplicationLink,
                partner_address: Some(partner),
            })
        };
        block_on(runtime.handle_indication(&mut device, request(CHILD_A, CHILD_B))).unwrap();
        assert!(
            runtime
                .live_state()
                .unwrap()
                .pending_application_key()
                .is_some()
        );
        // Reboot: the pending key is durable, its age is not.
        let durable = runtime.store_mut().load().unwrap().unwrap();
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&durable).unwrap();
        let mut runtime = TrustCenterRuntime::new(store);
        block_on(runtime.initialize(&mut device)).unwrap();
        block_on(runtime.poll(&mut device)).unwrap();
        for _ in 0..APPLICATION_LINK_KEY_TIMEOUT_SECS - 1 {
            block_on(device.mac_mut().delay_micros(1_000_000));
            block_on(runtime.poll(&mut device)).unwrap();
        }
        assert!(
            runtime
                .live_state()
                .unwrap()
                .pending_application_key()
                .is_some(),
            "still within its timeout"
        );
        block_on(device.mac_mut().delay_micros(2_000_000));
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(
            runtime
                .live_state()
                .unwrap()
                .pending_application_key()
                .is_none()
        );
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .pending_application_key()
                .is_none()
        );
        // Another pair is served again.
        block_on(runtime.handle_indication(&mut device, request(CHILD_B, CHILD_A))).unwrap();
        assert_eq!(
            runtime
                .live_state()
                .unwrap()
                .pending_application_key()
                .map(|pending| pending.initiator_address),
            Some(CHILD_B)
        );
    }

    /// A Trust Center rejoin would need the unknown key for the network key:
    /// refused without a command, and the restored child entry stays.
    #[test]
    fn a_refused_trust_center_rejoin_keeps_the_restored_child() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime
            .restore_link_key(
                &mut device,
                CHILD_A,
                [0; 16],
                TrustCenterKeyOrigin::Unknown,
                TrustCenterKeyAttributes::Verified,
                Some((TC, short)),
            )
            .unwrap();
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            }),
        ))
        .unwrap();
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_A,
                admitted: false,
                ..
            })
        ));
        assert!(runtime.pending_delivery.is_none());
        assert!(device.mac().tx_history().is_empty());
        assert!(runtime.table().device(&CHILD_A).is_some());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD_A)
                .is_some()
        );
        assert!(
            device
                .aps()
                .nwk()
                .neighbor_table()
                .children()
                .any(|child| child.ieee_address == CHILD_A)
        );
    }

    /// With the root of a restored EmberZNet network, a device admitted by a
    /// secured rejoin gets the key that Trust Center gave it, installed for
    /// APS, and the root survives a reboot with the table.
    #[cfg(feature = "ncp-capacity")]
    #[test]
    fn an_admitted_device_gets_its_ezsp_hashed_key_from_the_restored_root() {
        let mut device = coordinator();
        let short = add_sleepy_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let root = [0x3C; 16];
        runtime
            .set_ezsp_hashed_link_key_root(&device, Some(root))
            .unwrap();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        let expected = zigbee_aps::security::derive_ezsp_hashed_link_key(&root, &CHILD_A);
        let entry = *runtime.table().device(&CHILD_A).unwrap();
        assert_eq!(entry.key_origin, TrustCenterKeyOrigin::EzspHashed);
        assert_eq!(entry.key_attributes, TrustCenterKeyAttributes::Verified);
        assert_eq!(entry.link_key, expected);
        assert_eq!((entry.parent_address, entry.short_address), (TC, short));
        assert_eq!(entry.join_timeout_remaining_secs, 0);
        assert_eq!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .map(|key| key.key),
            Some(expected)
        );
        let stored = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(stored.ezsp_hashed_link_key_root(), Some(root));
        assert_eq!(stored.device(&CHILD_A).unwrap().device.link_key, expected);
        assert_eq!(
            runtime.derive_ezsp_link_key(&mut device, &CHILD_A),
            Some(expected)
        );
    }

    #[test]
    fn rejected_unknown_secured_rejoin_is_removed_without_a_device_record() {
        let mut device = coordinator();
        // The strict policy: no secured rejoin of a device not admitted.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_admit_secured_rejoins = false;
        let parent_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent_short);
        device.mac_mut().clear_tx_history();

        let unknown = [0x99; 8];
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: unknown,
                device_short_address: ShortAddress(0x4455),
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();

        assert!(runtime.table().device(&unknown).is_none());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&unknown)
                .is_none()
        );
        complete_pending_submission(&mut runtime, &mut device);
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
        runtime
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();
        assert!(!runtime.has_pending_transactions());
    }

    #[test]
    fn delayed_device_left_does_not_revoke_a_new_parent_or_address() {
        let mut device = coordinator();
        device.bdb_mut().attributes_mut().trust_center_allow_rejoins = true;
        let old_short = add_child(&mut device, CHILD_A);
        let parent_short = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(CountingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, old_short);
        join(&mut runtime, &mut device, CHILD_B, parent_short);
        device.aps_mut().nwk_mut().remove_neighbor(old_short);
        let new_short = ShortAddress(0x4455);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_B,
                device_address: CHILD_A,
                device_short_address: new_short,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().parent_address,
            CHILD_B
        );
        let stores = runtime.store().stores;
        for (parent, short) in [(TC, old_short), (CHILD_B, old_short)] {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: parent,
                    device_address: CHILD_A,
                    device_short_address: short,
                    status: ApsUpdateDeviceStatus::DeviceLeft,
                }),
            ))
            .unwrap();
            assert_eq!(runtime.pending_device_replay_tombstone(), None);
            assert_eq!(
                runtime.table().device(&CHILD_A).unwrap().short_address,
                new_short
            );
        }
        assert_eq!(runtime.store().stores, stores);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_B,
                device_address: CHILD_A,
                device_short_address: new_short,
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        ))
        .unwrap();
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(CHILD_A));
    }

    #[test]
    fn device_left_after_completed_revocation_does_not_rewrite_the_tc_store() {
        let mut device = coordinator();
        let child_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(CountingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_short);
        let left = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: child_short,
            status: ApsUpdateDeviceStatus::DeviceLeft,
        });
        block_on(runtime.handle_indication(&mut device, left)).unwrap();
        runtime
            .complete_pending_device_revocation(&mut device, CHILD_A)
            .unwrap();
        let stores = runtime.store().stores;
        for _ in 0..2 {
            block_on(runtime.handle_indication(&mut device, left)).unwrap();
            runtime
                .complete_pending_device_revocation(&mut device, CHILD_A)
                .unwrap();
        }
        assert_eq!(runtime.store().stores, stores);
        assert!(runtime.table().device(&CHILD_A).is_none());
        assert!(
            device
                .aps()
                .security()
                .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .is_none()
        );
    }

    #[test]
    fn rejected_unknown_rejoin_propagates_store_failure_before_transmit() {
        let mut device = coordinator();
        // The strict policy: no secured rejoin of a device not admitted.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_admit_secured_rejoins = false;
        let parent_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent_short);
        let unknown = [0x99; 8];
        let indication = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: unknown,
            device_short_address: ShortAddress(0x4455),
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        });
        runtime.store_mut().fail_next_store = true;
        device.mac_mut().clear_tx_history();
        assert_eq!(
            block_on(runtime.handle_indication(&mut device, indication)),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(device.mac().tx_history().is_empty());
        assert!(!runtime.has_pending_transactions());
        assert!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .pending_unknown_removals()
                .is_empty()
        );

        block_on(runtime.handle_indication(&mut device, indication)).unwrap();
        assert!(!device.mac().tx_history().is_empty());
        complete_pending_submission(&mut runtime, &mut device);
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            runtime.complete_pending_device_revocation(&mut device, unknown),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .pending_unknown_removals()
                .len(),
            1
        );
        // Retrying completion must retry the failed write, not silently clear
        // the in-memory transaction and claim success.
        runtime
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();
        assert!(!runtime.has_pending_transactions());
    }

    #[test]
    fn unknown_rejection_finishes_if_its_parent_is_revoked_before_send_commit() {
        let mut device = coordinator();
        // The strict policy: no secured rejoin of a device not admitted.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_admit_secured_rejoins = false;
        let parent_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent_short);
        let unknown = [0x99; 8];
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: unknown,
                device_short_address: ShortAddress(0x4455),
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        assert!(runtime.pending_delivery.is_some());
        device.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: parent_short,
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        ))
        .unwrap();
        runtime
            .complete_pending_device_revocation(&mut device, CHILD_A)
            .unwrap();
        assert!(
            runtime.pending_delivery.is_none(),
            "do not retransmit to a revoked parent"
        );
        block_on(runtime.poll(&mut device)).unwrap();
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
        runtime
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();
        assert!(!runtime.has_pending_transactions());
        assert!(device.mac().tx_history().is_empty());
    }

    #[test]
    fn unregistered_forwarder_cannot_admit_or_remove_devices() {
        let mut device = coordinator();
        let child_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, child_short);
        let before = runtime.store_mut().load().unwrap();
        for status in [
            ApsUpdateDeviceStatus::DeviceLeft,
            ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        ] {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address: [0x99; 8],
                    device_address: CHILD_A,
                    device_short_address: child_short,
                    status,
                }),
            ))
            .unwrap();
        }
        assert_eq!(runtime.store_mut().load().unwrap(), before);
        assert!(runtime.pending_device_replay_tombstone().is_none());
        assert!(!runtime.has_pending_transactions());
    }

    #[test]
    fn rejected_unknown_rejoin_survives_reboot_without_becoming_admitted() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        // The strict policy: no secured rejoin of a device not admitted.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_admit_secured_rejoins = false;
        let parent_short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, parent_short);
        let unknown = [0x99; 8];
        let update = ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: unknown,
            device_short_address: ShortAddress(0x4455),
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        };
        block_on(
            runtime.handle_indication(&mut device, ApsmeSecurityIndication::UpdateDevice(update)),
        )
        .unwrap();
        assert!(runtime.pending_delivery.is_some());
        let store = core::mem::take(runtime.store_mut());
        drop(runtime);
        drop(device); // Lose the volatile local-submission state.

        let mut device = restored_coordinator(&mut security_store);
        assert!(device.aps_mut().nwk_mut().restore_child(
            CHILD_A,
            parent_short,
            true,
            true,
            true,
            8
        ));
        let mut rebooted = TrustCenterRuntime::new(store);
        rebooted.restore_before_replay(&mut device).unwrap();
        device
            .restore_incoming_replay_state(&mut security_store)
            .unwrap();
        assert!(device.mac().tx_history().is_empty());
        block_on(rebooted.resume_after_replay_restore(&mut device)).unwrap();
        assert!(
            rebooted.pending_delivery.is_some(),
            "removal is resent after the restore barrier"
        );
        assert!(rebooted.table().device(&unknown).is_none());
        assert!(
            rebooted
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&unknown)
                .is_none()
        );

        // Even an otherwise-permitted new join cannot overtake removal at the
        // old parent and create an admitted entry while that command is live.
        block_on(rebooted.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                ..update
            }),
        ))
        .unwrap();
        assert!(rebooted.table().device(&unknown).is_none());
        complete_pending_submission(&mut rebooted, &mut device);
        rebooted
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();
        assert!(
            rebooted
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .pending_unknown_removals()
                .is_empty()
        );
    }

    #[cfg(feature = "global-aps-counter")]
    mod global_aps {
        use super::*;
        use crate::trust_center_store::PersistentTrustCenterDevice;
        use zigbee_bdb::trust_center::TrustCenterDevice;

        fn initialized<S: TrustCenterDeviceStore>(
            store: S,
            device: &mut ZigbeeDevice<MockMac>,
        ) -> TrustCenterRuntime<S> {
            let mut runtime = TrustCenterRuntime::new(store);
            block_on(runtime.initialize(device)).unwrap();
            runtime
        }

        fn take(device: &mut ZigbeeDevice<MockMac>, count: u32) -> u32 {
            let mut last = 0;
            for _ in 0..count {
                last = device
                    .aps_mut()
                    .security_mut()
                    .next_global_frame_counter()
                    .unwrap();
            }
            last
        }

        #[test]
        fn fresh_coordinator_reserves_above_the_nwk_limit_before_any_aps_send() {
            let mut device = coordinator();
            let nwk_limit = device.aps().nwk().nib().outgoing_frame_counter_limit;
            // Composed but not initialized: every APS-secured send is refused.
            assert_eq!(device.aps().security().global_outgoing_counter(), None);
            let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
            let checkpoint = runtime.global_aps_counter(&device).unwrap();
            assert_eq!(checkpoint.current, nwk_limit);
            assert_eq!(
                checkpoint.durable_limit,
                nwk_limit + APS_COUNTER_RESERVATION
            );
            assert_eq!(
                runtime
                    .store_mut()
                    .load()
                    .unwrap()
                    .unwrap()
                    .global_aps_limit(),
                checkpoint.durable_limit
            );
        }

        #[test]
        fn restart_resumes_at_the_durable_limit_and_never_reuses_a_value() {
            let (mut device, mut security_store) = coordinator_with_security_store();
            let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
            let used = take(&mut device, 10);
            let limit = runtime.global_aps_counter(&device).unwrap().durable_limit;
            let saved = runtime.store_mut().load().unwrap().unwrap();
            drop(runtime);
            let mut store = RamTrustCenterDeviceStore::new();
            store.store(&saved).unwrap();

            let mut rebooted = restored_coordinator(&mut security_store);
            let runtime = initialized(store, &mut rebooted);
            let checkpoint = runtime.global_aps_counter(&rebooted).unwrap();
            assert!(checkpoint.current >= limit && checkpoint.current > used);
            assert_eq!(
                checkpoint.durable_limit,
                checkpoint.current + APS_COUNTER_RESERVATION
            );
        }

        #[test]
        fn version_4_state_migrates_above_every_per_key_reservation() {
            let mut device = coordinator();
            let extended_pan_id = device.aps().nwk().nib().extended_pan_id;
            let mut state = PersistentTrustCenterState::new(extended_pan_id);
            state
                .upsert(PersistentTrustCenterDevice {
                    device: TrustCenterDevice {
                        ieee_address: CHILD_A,
                        parent_address: TC,
                        short_address: ShortAddress(0x1234),
                        link_key: [0x5A; 16],
                        key_origin: TrustCenterKeyOrigin::GeneratedUnique,
                        key_attributes: TrustCenterKeyAttributes::Verified,
                        join_timeout_remaining_secs: 0,
                        active: true,
                    },
                    outgoing_frame_counter: 0x7_0000,
                    outgoing_frame_counter_limit: 0x7_0400,
                    incoming_frame_counter: 3,
                    incoming_frame_counter_valid: true,
                    pending_link_key: None,
                    network_key_pending: false,
                    confirm_key_pending: None,
                    removal_pending: false,
                    new_network_key_delivered: false,
                    is_router: Some(false),
                })
                .unwrap();
            assert_eq!(state.global_aps_limit(), 0);
            let mut store = RamTrustCenterDeviceStore::new();
            store.store(&state).unwrap();

            let runtime = initialized(store, &mut device);
            let checkpoint = runtime.global_aps_counter(&device).unwrap();
            // The restore reserved a fresh per-key range above 0x70400; the
            // global counter starts above that too.
            assert!(checkpoint.current >= 0x7_0400 + APS_COUNTER_RESERVATION);
            let next = device
                .aps_mut()
                .security_mut()
                .next_frame_counter(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
                .unwrap();
            assert_eq!(next, checkpoint.current);
        }

        #[test]
        fn a_failed_reservation_commit_leaves_aps_sends_refused() {
            let mut device = coordinator();
            let mut runtime = TrustCenterRuntime::new(FailingStore {
                fail_next_store: true,
                ..FailingStore::default()
            });
            assert!(block_on(runtime.initialize(&mut device)).is_err());
            assert_eq!(device.aps().security().global_outgoing_counter(), None);
            assert_eq!(
                device.aps_mut().security_mut().next_global_frame_counter(),
                None
            );
        }

        #[test]
        fn poll_extends_the_reservation_before_it_runs_out() {
            let mut device = coordinator();
            let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
            let first = runtime.global_aps_counter(&device).unwrap();
            take(&mut device, APS_COUNTER_RESERVATION - GLOBAL_APS_LOW_WATER);
            block_on(runtime.poll(&mut device)).unwrap();
            let second = runtime.global_aps_counter(&device).unwrap();
            assert!(second.durable_limit > first.durable_limit);
            assert_eq!(second.commits, first.commits + 1);
            assert_eq!(
                second.durable_limit,
                second.current + APS_COUNTER_RESERVATION
            );
            // A dropped reservation (leave/clear of the key table) is
            // re-installed from the durable limit, never below it.
            device
                .aps_mut()
                .security_mut()
                .clear_global_outgoing_counter();
            block_on(runtime.poll(&mut device)).unwrap();
            let third = runtime.global_aps_counter(&device).unwrap();
            assert!(third.current >= second.durable_limit);
        }

        #[test]
        fn host_floors_only_raise_the_counter() {
            let mut device = coordinator();
            let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
            let before = runtime.global_aps_counter(&device).unwrap();
            runtime.raise_global_aps_floor(&mut device, 5).unwrap();
            assert_eq!(runtime.global_aps_counter(&device).unwrap(), before);
            runtime
                .raise_global_aps_floor(&mut device, 0x0100_0000)
                .unwrap();
            let raised = runtime.global_aps_counter(&device).unwrap();
            assert_eq!(raised.current, 0x0100_0000);
            assert_eq!(raised.durable_limit, 0x0100_0000 + APS_COUNTER_RESERVATION);
        }
    }

    /// `host-passthrough`: join decisions, departure reports and removals
    /// are queued for the network co-processor host.
    #[test]
    #[cfg(feature = "host-passthrough")]
    fn trust_center_decisions_are_reported_to_the_host() {
        let mut device = coordinator();
        // The strict policy: no secured rejoin of a device not admitted.
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_admit_secured_rejoins = false;
        let short_a = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        assert_eq!(runtime.take_host_event(), None);

        join(&mut runtime, &mut device, CHILD_A, short_a);
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_A,
                short_address: short_a,
                parent_address: TC,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                admitted: true,
                install_key: false,
            })
        );
        // Its authenticated announcement: it holds the network key.
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Authorized {
                device_address: CHILD_A,
                short_address: short_a,
                result: 0,
                unique_link_key: false,
            })
        );
        assert_eq!(runtime.take_host_event(), None);

        // An unknown device's secured rejoin through CHILD_A is refused.
        let unknown = [0x99; 8];
        let rejoin = ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: unknown,
            device_short_address: ShortAddress(0x4455),
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        };
        block_on(
            runtime.handle_indication(&mut device, ApsmeSecurityIndication::UpdateDevice(rejoin)),
        )
        .unwrap();
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: unknown,
                short_address: ShortAddress(0x4455),
                parent_address: CHILD_A,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
                admitted: false,
                install_key: false,
            })
        );
        complete_pending_submission(&mut runtime, &mut device);
        runtime
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();

        // A device that has not completed its admission and rejoins without
        // `allow_rejoins` is removed by the Trust Center.
        let short_b = ShortAddress(0x5566);
        begin_join(&mut runtime, &mut device, CHILD_B, short_b);
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined { admitted: true, .. })
        ));
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: short_b,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_B,
                admitted: false,
                ..
            })
        ));
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Removed {
                device_address: CHILD_B,
                short_address: short_b,
                parent_address: CHILD_A,
            })
        );

        // The coordinator reports its own child's departure.
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short_a,
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        ))
        .unwrap();
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Left {
                device_address: CHILD_A,
                short_address: short_a,
                parent_address: TC,
            })
        );
        assert_eq!(runtime.take_host_event(), None);
        assert_eq!(runtime.take_host_events_dropped(), 0);
    }

    /// The key of the Silicon Labs example install code (zigbee-crypto vector).
    const INSTALL_KEY: [u8; 16] = [
        0xFA, 0x80, 0x81, 0xCA, 0xAA, 0x41, 0xD5, 0xAD, 0xE9, 0xB5, 0x65, 0x87, 0x99, 0x26, 0x8B,
        0x88,
    ];

    fn live_tc_key(device: &ZigbeeDevice<MockMac>, address: &IeeeAddress) -> Option<[u8; 16]> {
        device
            .aps()
            .security()
            .find_key(address, ApsKeyType::TrustCenterLinkKey)
            .map(|entry| entry.key)
    }

    #[test]
    fn install_keys_are_ram_only_and_need_the_network() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        assert_eq!(
            runtime.set_install_key(&device, CHILD_A, INSTALL_KEY, 60),
            Err(TrustCenterRuntimeError::NotJoined)
        );
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime
            .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
            .unwrap();
        assert_eq!(
            runtime.set_install_key(&device, CHILD_B, [0; 16], 60),
            Err(TrustCenterRuntimeError::Policy(
                TrustCenterError::InvalidInstallKey
            ))
        );
        // Nothing reaches the durable state.
        let stored = runtime.store_mut().load().unwrap().unwrap();
        assert!(stored.device(&CHILD_A).is_none());

        // A re-initialization (a reboot, a restore) starts without entries.
        block_on(runtime.initialize(&mut device)).unwrap();
        assert_eq!(runtime.table().install_keys().count(), 0);

        // So does a Trust Center clear (a wipe), which ends the policy too.
        runtime
            .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
            .unwrap();
        runtime.set_install_codes_only(true);
        runtime.clear(&mut device).unwrap();
        assert_eq!(runtime.table().install_keys().count(), 0);
        assert!(!runtime.install_codes_only());
    }

    #[test]
    fn an_association_with_an_install_key_uses_it_and_it_expires() {
        let mut device = coordinator();
        let short_a = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime
            .set_install_key(&device, CHILD_A, INSTALL_KEY, 30)
            .unwrap();

        begin_join(&mut runtime, &mut device, CHILD_A, short_a);
        #[cfg(feature = "host-passthrough")]
        assert_eq!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_A,
                short_address: short_a,
                parent_address: TC,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                admitted: true,
                install_key: true,
            })
        );
        let entry = *runtime.table().device(&CHILD_A).unwrap();
        assert_eq!(entry.link_key, INSTALL_KEY);
        // An entry's key is application-provisioned: once the entry is gone
        // it admits no install-codes-only association.
        assert_eq!(
            entry.key_origin,
            TrustCenterKeyOrigin::ApplicationProvisioned
        );
        // The live APS key the network key goes out under, and the durable
        // record of the committed admission key.
        assert_eq!(live_tc_key(&device, &CHILD_A), Some(INSTALL_KEY));
        let stored = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(
            stored.device(&CHILD_A).unwrap().device.link_key,
            INSTALL_KEY
        );
        assert!(runtime.table().install_key(&CHILD_A).unwrap().admitted);
        // It used the network key (its announcement): delivered.
        assert!(device.aps_mut().nwk_mut().authorize_child(short_a));
        runtime
            .handle_device_announce(&device, CHILD_A, short_a, 0x8C)
            .unwrap();
        assert!(!runtime.table().network_key_delivery_pending(&CHILD_A));

        // The entry expires on the Trust Center's clock; the device stays.
        lenient(&mut device);
        run_seconds(&mut runtime, &mut device, 29);
        assert!(runtime.table().install_key(&CHILD_A).is_some());
        run_seconds(&mut runtime, &mut device, 1);
        assert!(runtime.table().install_key(&CHILD_A).is_none());
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().link_key,
            INSTALL_KEY
        );
        assert_eq!(live_tc_key(&device, &CHILD_A), Some(INSTALL_KEY));
    }

    #[test]
    fn the_install_codes_only_window_admits_only_install_code_joins() {
        let mut device = coordinator();
        lenient(&mut device);
        let legacy = [0x24; 8];
        let short_legacy = add_child(&mut device, legacy);
        let short_a = add_child(&mut device, CHILD_A);
        let short_b = add_child(&mut device, CHILD_B);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        // A legacy device admitted on the global key before the window.
        join(&mut runtime, &mut device, legacy, short_legacy);
        #[cfg(feature = "host-passthrough")]
        while runtime.take_host_event().is_some() {}

        runtime.set_install_codes_only(true);
        runtime
            .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
            .unwrap();
        begin_join(&mut runtime, &mut device, CHILD_B, short_b);
        assert!(runtime.table().device(&CHILD_B).is_none());
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_B,
                admitted: false,
                install_key: false,
                ..
            })
        ));
        begin_join(&mut runtime, &mut device, CHILD_A, short_a);
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().link_key,
            INSTALL_KEY
        );
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                device_address: CHILD_A,
                admitted: true,
                install_key: true,
                ..
            })
        ));

        // Rejoins are decided as before: the legacy device keeps its place.
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: legacy,
                device_short_address: short_legacy,
                status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            }),
        ))
        .unwrap();
        assert_eq!(
            runtime.table().device(&legacy).unwrap().key_origin,
            TrustCenterKeyOrigin::DefaultGlobal
        );
        #[cfg(feature = "host-passthrough")]
        assert!(matches!(
            runtime.take_host_event(),
            Some(TrustCenterHostEvent::Joined {
                admitted: true,
                install_key: false,
                ..
            })
        ));

        // The policy ends when joining closes; the next window is open to
        // any device.
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(runtime.install_codes_only());
        device.aps_mut().nwk_mut().nib_mut().permit_joining = false;
        block_on(runtime.poll(&mut device)).unwrap();
        assert!(!runtime.install_codes_only());
        device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
        begin_join(&mut runtime, &mut device, CHILD_B, short_b);
        assert_eq!(
            runtime.table().device(&CHILD_B).unwrap().link_key,
            DEFAULT_TC_LINK_KEY
        );
    }
}

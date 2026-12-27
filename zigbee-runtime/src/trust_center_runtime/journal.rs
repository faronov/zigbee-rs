//! Construction, the global APS frame-counter reservation, journal
//! commit/discard/compaction and store access.

use super::*;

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
            #[cfg(not(feature = "global-aps-counter"))]
            removed_keys_limit: 0,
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
                #[cfg(not(feature = "global-aps-counter"))]
                    removed_keys_limit: _,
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
            #[cfg(not(feature = "global-aps-counter"))]
            core::ptr::addr_of_mut!((*slot).removed_keys_limit).write(0);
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
    pub(super) fn maintain_global_aps_reservation<M: MacDriver>(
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
    pub(super) fn live_state(&self) -> Option<&PersistentTrustCenterState> {
        live_ref(&self.state, self.live)
    }

    pub const fn is_initialized(&self) -> bool {
        self.live && !self.initialization_pending
    }

    /// Whether a Trust Center transaction is under way with a deadline
    /// finer than the table's one-second aging: initialisation, a key
    /// delivery being paced or awaiting its confirm, a Network-Key rotation
    /// or propagation, an application link-key exchange, or a revocation
    /// whose replay tombstone is still owed.
    ///
    /// Retries of interrupted (crash-safe) per-device transactions do not
    /// count: [`Self::poll`] resumes them whenever it runs.
    pub fn has_timed_work(&self) -> bool {
        self.initialization_pending
            || self.pending_delivery.is_some()
            || self.pending_device_replay_tombstone.is_some()
            || !self.initial_key_attempts.is_empty()
            || self.network_key_propagation_started.is_some()
            || self.application_key_since.is_some()
            || live_ref(&self.state, self.live).is_some_and(|state| state.rotation().is_some())
    }

    /// Durably commit the live state after an in-place mutation. A failed
    /// store re-synchronises the live state from the journal
    /// ([`Self::discard`]), so RAM never runs ahead of flash.
    pub(super) fn commit(&mut self) -> Result<(), TrustCenterRuntimeError> {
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
    pub(super) fn discard(&mut self) {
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
}

//! The device table: upserts, abandoned keys, checkpoints, frame-counter
//! availability, live keys and revocation.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    pub(super) fn upsert_table_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
        network_key_pending: bool,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.upsert_table_device_typed(device, address, network_key_pending, false, None)
    }

    /// [`Self::upsert_table_device`] for a device that associated: a new
    /// admission, whose network key is to be sent. A removal still pending
    /// was the previous attempt's or membership's and ends. No rejoin does
    /// that: the device never left.
    pub(super) fn admit_associated_device<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.upsert_table_device_typed(device, address, true, true, None)?;
        if self.pending_device_replay_tombstone == Some(*address) {
            self.pending_device_replay_tombstone = None;
        }
        if self.pending_delivery.is_some_and(|pending| {
            pending.kind == TrustCenterDeliveryKind::RemoveDevice && pending.address == *address
        }) {
            self.cancel_delivery();
        }
        Ok(())
    }

    /// [`Self::upsert_table_device`] with the device type known from
    /// elsewhere than an announcement (`known_type`: a restored child's,
    /// [`restored_child_type`]), kept where no announced type is stored.
    /// `ends_removal`: see [`Self::admit_associated_device`].
    pub(super) fn upsert_table_device_typed<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
        network_key_pending: bool,
        ends_removal: bool,
        known_type: Option<bool>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.upsert_unstored(
            device,
            address,
            network_key_pending,
            ends_removal,
            known_type,
        )?;
        if let Err(error) = self.commit() {
            self.realign_after_failed_commit(device, address);
            return Err(error);
        }
        if network_key_pending {
            self.initial_key_attempts
                .retain(|(peer, _)| peer != address);
        }
        self.install_live_key(device, *address)
    }

    /// The live state's entry of [`Self::upsert_table_device_typed`]: the
    /// caller commits it before anything else happens, or drops it.
    pub(super) fn upsert_unstored<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
        network_key_pending: bool,
        ends_removal: bool,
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
        #[cfg(not(feature = "global-aps-counter"))]
        let new_key_start = self.new_key_start();
        let state = live_mut(&mut self.state, self.live)?;
        if let Some(stored) = state.device_mut(address) {
            if stored.device.link_key != table_device.link_key {
                #[cfg(not(feature = "global-aps-counter"))]
                {
                    // Fallible part first: nothing is changed on an error.
                    let start = stored.outgoing_frame_counter_limit;
                    let limit = reserve_end(start)?;
                    stored.outgoing_frame_counter = start;
                    stored.outgoing_frame_counter_limit = limit;
                }
                stored.incoming_frame_counter = 0;
                stored.incoming_frame_counter_valid = false;
                stored.pending_link_key = None;
                stored.confirm_key_pending = None;
            }
            stored.device = table_device;
            stored.network_key_pending |= network_key_pending;
            stored.removal_pending &= !ends_removal;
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
            #[cfg(not(feature = "global-aps-counter"))]
            outgoing_frame_counter: new_key_start,
            #[cfg(not(feature = "global-aps-counter"))]
            outgoing_frame_counter_limit: reserve_end(new_key_start)?,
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
            state.remove(address);
            return Err(error.into());
        }
        Ok(())
    }

    /// `TrustCenterTable::tick` abandons an unfinished replacement key
    /// without removing the device: a voluntary re-key of an already
    /// verified device, or any exchange while
    /// `bdbTrustCenterRequireKeyExchange` is FALSE (the device keeps its
    /// admission key). Drop the persisted replacement as well so it is not
    /// resurrected on restore.
    pub(super) fn discard_abandoned_link_keys(&mut self) -> Result<(), TrustCenterRuntimeError> {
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

    pub(super) fn checkpoint_table<M: MacDriver>(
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

    pub(super) fn checkpoint_live_counters<M: MacDriver>(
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
    pub(super) fn ensure_counter_available<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        _address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.maintain_global_aps_reservation(device)
    }

    #[cfg(not(feature = "global-aps-counter"))]
    pub(super) fn ensure_counter_available<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let exhausted = device
            .aps()
            .security()
            .find_key(address, ApsKeyType::TrustCenterLinkKey)
            .is_none_or(|entry| {
                entry.outgoing_frame_counter().saturating_add(1)
                    >= entry.outgoing_frame_counter_limit()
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

    /// After a failed [`Self::commit`], which reloaded what the journal
    /// has: the policy table and the live APS key follow it for `address`.
    /// The journal may have the new entry (it was written, only its check
    /// failed) or the old one. Where they cannot follow, the runtime closes;
    /// a closed one rebuilds everything on re-initialization.
    pub(super) fn realign_after_failed_commit<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) {
        if !self.live {
            return;
        }
        let known =
            live_ref(&self.state, self.live).is_some_and(|state| state.device(address).is_some());
        let aligned = self
            .restore_policy_device_from_state(address)
            .and_then(|()| {
                if known {
                    self.install_live_key(device, *address)
                } else {
                    device
                        .aps_mut()
                        .security_mut()
                        .remove_key(address, ApsKeyType::TrustCenterLinkKey);
                    Ok(())
                }
            });
        if let Err(error) = aligned {
            log::error!("[TC] Device not realigned with the journal: {error:?}");
            self.live = false;
        }
    }

    pub(super) fn restore_policy_device_from_state(
        &mut self,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let state = live_ref(&self.state, self.live).ok_or(TrustCenterRuntimeError::NotJoined)?;
        if let Some(stored) = state.device(address) {
            self.table.restore_device(stored.device)?;
            if stored.pending_link_key.is_some() {
                self.table.await_replacement_key(
                    *address,
                    stored.device.join_timeout_remaining_secs.max(1),
                )?;
            }
        } else {
            self.table.revoke(address);
        }
        Ok(())
    }

    pub(super) fn install_live_key<M: MacDriver>(
        &self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        let stored = live_ref(&self.state, self.live)
            .and_then(|state| state.device(&address))
            .ok_or(TrustCenterError::DeviceNotFound)?;
        install_key(device, stored)
    }

    pub(super) fn revoke<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: &IeeeAddress,
    ) -> Result<(), TrustCenterRuntimeError> {
        #[cfg(not(feature = "global-aps-counter"))]
        self.note_removed_key(address);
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
}

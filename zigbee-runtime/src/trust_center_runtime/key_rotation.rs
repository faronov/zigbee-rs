//! Network-key rotation: due check, preparation, commit, activation and
//! completion, and Device_annce handling.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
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
}

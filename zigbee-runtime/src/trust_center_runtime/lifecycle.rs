//! Restore across the replay barrier, initialization, clearing, indication
//! dispatch and the periodic poll.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    /// Restore the network-bound database, reserve fresh counter ranges, and
    /// install every live key without transmitting or accepting transactions.
    ///
    /// The caller must restore the durable replay journal and then call
    /// [`Self::resume_after_replay_restore`] before exposing the coordinator
    /// receive loop.
    pub(super) fn restore_before_replay<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        ended_networks_aps_limit: u32,
    ) -> Result<(), TrustCenterRuntimeError> {
        #[cfg(not(feature = "global-aps-counter"))]
        let _ = ended_networks_aps_limit;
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
                // The store below supersedes it. An erase before that could
                // bring back an older one with this extended PAN ID.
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
        // key could have used, also in a network before this one, reserved in the same atomic journal write as
        // the restored per-key ranges.
        #[cfg(feature = "global-aps-counter")]
        let global_start = {
            let start = global_aps_start(state, device).max(ended_networks_aps_limit);
            if !state.set_global_aps_limit(reserve_end(start)?) {
                return Err(TrustCenterRuntimeError::CounterExhausted);
            }
            start
        };
        self.store.store(state)?;
        for stored in state.devices() {
            // One device that cannot be reached any more, not a network that
            // does not start.
            if let Err(error) = install_key(device, stored) {
                log::error!(
                    "[TC] No link key for {:02X?}: {error:?}",
                    stored.device.ieee_address
                );
            }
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
    pub(super) async fn resume_after_replay_restore<M: MacDriver>(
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
        #[cfg(feature = "global-aps-counter")]
        let ended_networks = ended_networks_aps_limit(replay_store)?;
        // Each key has its own counter there.
        #[cfg(not(feature = "global-aps-counter"))]
        let ended_networks = 0;
        self.restore_before_replay(device, ended_networks)?;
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
    pub(super) async fn initialize<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.initialize_with_security_store(
            device,
            &mut crate::security_store::RamSecurityStateStore::new(),
        )
        .await
    }

    /// Forget the network and erase its durable database.
    pub fn clear<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.close(device);
        self.store.clear()?;
        Ok(())
    }

    /// Forget the network in RAM; its durable database stays.
    pub fn close<M: MacDriver>(&mut self, device: &mut ZigbeeDevice<M>) {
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
        // Deadlines that expired since the last poll expire first: a
        // Verify-Key (or any request) after its exchange's deadline meets
        // the expired exchange, however rarely the coordinator polled.
        self.age(device).await?;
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
        self.age(device).await
    }

    /// Microseconds until [`Self::poll`] next ages the table by a whole
    /// second, while a deadline it ages is running
    /// (`TrustCenterTable::has_running_deadline`); `None` otherwise. An
    /// idle coordinator bounds its receive window by it, so key-exchange,
    /// network-key delivery and install-key deadlines expire on time.
    pub fn next_aging_us(&self, now_us: u32) -> Option<u32> {
        if !self.live || !self.table.has_running_deadline() {
            return None;
        }
        let pending = self
            .residual_us
            .saturating_add(u64::from(now_us.wrapping_sub(self.last_poll_us)));
        Some(MICROS_PER_SECOND.saturating_sub(pending) as u32)
    }

    /// Age the table's deadlines by the whole seconds since the last aging
    /// and act on what expired.
    async fn age<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
    ) -> Result<(), TrustCenterRuntimeError> {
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
            let result = self.execute_action(device, action).await;
            self.defer_transport_error(result)?;
            self.discard_abandoned_link_keys()?;
            self.checkpoint_table(device)?;
        }
        Ok(())
    }
}

/// Its own frame: the security record stays out of the callers'.
#[cfg(feature = "global-aps-counter")]
#[inline(never)]
fn ended_networks_aps_limit<R: SecurityStateStore>(
    store: &mut R,
) -> Result<u32, TrustCenterRuntimeError> {
    Ok(store
        .load()?
        .map_or(0, |state| state.ended_networks_aps_limit()))
}

//! Secured and Trust Center rejoin, their fallback policy, and the persisted
//! rejoin location and retry schedule.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Re-establish the parent relationship with a secured NWK rejoin.
    ///
    /// Unlike [`Self::rejoin`], this performs the over-the-air Rejoin
    /// Request/Response exchange. Use it when a parent sends a Leave command
    /// with the rejoin bit set or when silent resume can no longer poll.
    #[inline(never)]
    pub async fn secure_rejoin(&mut self) -> Result<u16, event_loop::StartError> {
        let mut volatile_commit = |_| true;
        self.secure_rejoin_with_replay_commit(&mut volatile_commit)
            .await
    }

    /// Rejoin using the persisted security regime.
    ///
    /// R22 secure rejoin is always attempted first. A failed secure rejoin may
    /// fall back to an unsecured Trust Center rejoin only for a centralized
    /// network whose persisted Table 6 link-key type is centralized.
    pub async fn rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match Self::rejoin_fallback_policy(store)? {
            RejoinFallback::NotRejoinable => Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            )),
            RejoinFallback::SecureOnly => {
                await_in_place!(self.staged_secure_rejoin_with_security_store(store))
            }
            RejoinFallback::TrustCenterRejoin => {
                await_in_place!(self.secure_then_trust_center_rejoin_with_security_store(store))
            }
        }
    }

    /// One scheduled rejoin attempt's secured stages (R22 §3.6.1.4.2 / BDB
    /// §7.1): a secured rejoin on the last operating channel, then — only if
    /// that over-the-air exchange failed — a secured rejoin over the widened
    /// channel sets (all channels when the sets are the home channel).
    ///
    /// The stages share one await site so the secured-rejoin future is
    /// embedded once.
    async fn staged_secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut widened = false;
        loop {
            self.bdb.set_rejoin_scan_widened(widened);
            let result = await_in_place!(self.secure_rejoin_with_security_store(store));
            match result {
                Err(event_loop::StartError::CommissioningFailed(_)) if !widened => widened = true,
                other => return other,
            }
        }
    }

    /// Secured rejoin with the persisted fallback policy, for application
    /// driven recovery (Leave-with-rejoin, lost parent).
    ///
    /// Behaves like [`Self::rejoin_with_security_store`] for a commissioned
    /// centralized end device or router — a failed secured rejoin falls back
    /// to an unsecured Trust Center rejoin — but, unlike it, keeps the plain
    /// secured attempt (no fallback) for a distributed or self-formed network
    /// instead of rejecting the request.
    pub async fn secure_rejoin_with_fallback_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match Self::rejoin_fallback_policy(store)? {
            RejoinFallback::TrustCenterRejoin => {
                await_in_place!(self.secure_then_trust_center_rejoin_with_security_store(store))
            }
            RejoinFallback::NotRejoinable | RejoinFallback::SecureOnly => {
                await_in_place!(self.secure_rejoin_with_security_store(store))
            }
        }
    }

    /// Classify the persisted record without keeping it alive across the
    /// rejoin awaits (the full record would otherwise sit in every caller's
    /// future for the whole multi-second exchange).
    fn rejoin_fallback_policy<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<RejoinFallback, event_loop::StartError> {
        let state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        Ok(Self::classify_rejoin_fallback(&state))
    }

    fn classify_rejoin_fallback(state: &PersistentSecurityState) -> RejoinFallback {
        if !state.commissioned || state.is_formed_network() {
            RejoinFallback::NotRejoinable
        } else if state.node_join_link_key_type.is_distributed() {
            RejoinFallback::SecureOnly
        } else {
            RejoinFallback::TrustCenterRejoin
        }
    }

    /// Whether replay floors of a received frame can be committed durably.
    ///
    /// Between the network-security reservation and the Confirm-Key commit
    /// (the unique-TCLK exchange window) the persisted record is deliberately
    /// uncommissioned. The journal refuses replay floors for such a record
    /// and a reboot discards it in favour of fresh steering, so floors
    /// learned in that window can only be volatile. Treating the impossible
    /// durable commit as a failure fail-stopped a node whose parent
    /// re-delivered the join Transport-Key or relayed a broadcast while the
    /// exchange was still running. Every other state keeps the fail-closed
    /// durable requirement.
    pub(crate) fn replay_floors_can_be_durable<S: SecurityStateStore>(
        &self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        if !self.bdb.tclk_exchange_active() {
            return Ok(true);
        }
        Ok(store.load()?.is_none_or(|state| state.commissioned))
    }

    /// Load the persisted record, requiring it to exist and validate.
    ///
    /// Shared by every rejoin step so the store read, presence check and
    /// validation exist once per store type.
    #[inline(never)]
    pub(crate) fn load_valid_security_state<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<PersistentSecurityState, SecurityStoreError> {
        let state = store.load()?.ok_or(SecurityStoreError::NotFound)?;
        state.validate()?;
        Ok(state)
    }

    async fn secure_then_trust_center_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match await_in_place!(self.staged_secure_rejoin_with_security_store(store)) {
            // A Trust Center rejoin only helps when the network was heard
            // (the node may have missed a key update). With no beacon on any
            // channel a third scan would only lengthen the outage.
            Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NoScanResponse,
            )) => {
                return Err(event_loop::StartError::CommissioningFailed(
                    zigbee_bdb::BdbStatus::NoScanResponse,
                ));
            }
            // Only a failed over-the-air exchange may widen to the unsecured
            // Trust Center rejoin; persistence failures stop here.
            Err(event_loop::StartError::CommissioningFailed(status)) => {
                log::info!(
                    "[Runtime] Secured rejoin failed ({:?}); falling back to Trust Center rejoin",
                    status
                );
            }
            other => return other,
        }
        // The Trust Center rejoin scans the widened sets as well.
        self.bdb.set_rejoin_scan_widened(true);
        self.trust_center_rejoin_fallback_with_security_store(store)
            .await
    }

    /// Perform the unsecured Trust Center rejoin directly, without the
    /// secured attempt that normally precedes it.
    ///
    /// This is a maintenance/validation entry point for the centralized
    /// fallback path that
    /// [`Self::secure_rejoin_with_fallback_with_security_store`] only reaches
    /// after a secured rejoin has failed. It applies the same persisted
    /// policy, counter reservation and rollback as that fallback, and scans
    /// only the last operating channel. A record that does not permit an
    /// unsecured Trust Center rejoin (distributed security, self-formed or
    /// not commissioned) is rejected with
    /// [`BdbStatus::NotPermitted`](zigbee_bdb::BdbStatus::NotPermitted)
    /// before anything is transmitted.
    pub async fn trust_center_rejoin_only_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        if Self::rejoin_fallback_policy(store)? != RejoinFallback::TrustCenterRejoin {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.bdb.set_rejoin_scan_widened(false);
        await_in_place!(self.trust_center_rejoin_fallback_with_security_store(store))
    }

    async fn trust_center_rejoin_fallback_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        // Reload after the secured attempt: its failure path refreshed the
        // stored counters, and the record is only needed from here on.
        let state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        if Self::classify_rejoin_fallback(&state) != RejoinFallback::TrustCenterRejoin {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }
        // The secured attempt may have moved the MAC to a candidate channel.
        // Restore the persisted parent-facing PIB values before starting the
        // unsecured centralized fallback.
        self.configure_restored_network().await?;
        self.bdb.attributes_mut().node_is_on_a_network = true;
        self.trust_center_rejoin_with_security_store(store, &state)
            .await
    }

    async fn secure_rejoin_with_replay_commit<F>(
        &mut self,
        replay_commit: &mut F,
    ) -> Result<u16, event_loop::StartError>
    where
        F: FnMut(zigbee_nwk::security::NwkReplayCounter) -> bool,
    {
        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let result = match self
            .bdb
            .rejoin_previous_network_with_replay_commit(replay_commit)
            .await
        {
            Ok(()) => Ok(self.prepare_joined_identity()),
            Err(status) => Err(event_loop::StartError::CommissioningFailed(status)),
        };
        #[cfg(any(feature = "router", test))]
        let mut result = result;
        #[cfg(any(feature = "router", test))]
        {
            if result.is_ok()
                && let Err(error) = self.restore_router_operation().await
            {
                result = Err(error);
            }
        }
        if result.is_ok() {
            if let Err(error) = self.send_device_annce().await {
                log::warn!(
                    "[Runtime] Device_annce after secured rejoin failed: {:?}",
                    error
                );
            }
            R::ed_begin_negotiation(self).await;
            self.secure_rejoin_retry_at = None;
        } else {
            self.schedule_secure_rejoin_retry();
        }
        result
    }

    /// Resume MAC router operation after a resume or secured rejoin.
    ///
    /// Fresh BDB steering already issues NLME-START-ROUTER; the persisted
    /// resume and rejoin paths skip commissioning entirely, so the router has
    /// to be restarted here. End devices and coordinators are unaffected.
    ///
    /// A router that cannot start is reported as a start failure instead of
    /// being left half-operational: the device would otherwise look like a
    /// router to the network while never enabling its receiver or accepting
    /// children. On failure the joined flag is cleared so the stack stops
    /// transmitting as if it were on the network; the commissioned
    /// credentials are kept so the caller can retry a resume or fall back to
    /// steering.
    ///
    /// `StartError` deliberately gains no new variant here — downstream
    /// applications match it exhaustively — so the NWK status is logged and
    /// mapped onto [`event_loop::StartError::InitFailed`].
    #[cfg(any(feature = "router", test))]
    pub(crate) async fn restore_router_operation(&mut self) -> Result<(), event_loop::StartError> {
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Ok(());
        }
        match self.bdb.zdo_mut().nwk_mut().nlme_start_router().await {
            Ok(()) => {
                log::info!("[Runtime] Router operation restored after resume");
                Ok(())
            }
            Err(status) => {
                rt_trace!("[RT] start_router=err {:?}", status);
                log::error!(
                    "[Runtime] NLME-START-ROUTER failed after resume: {:?}",
                    status
                );
                self.bdb.zdo_mut().nwk_mut().set_joined(false);
                Err(event_loop::StartError::InitFailed)
            }
        }
    }

    /// Perform a secured NWK rejoin while preserving crash-safe counters and
    /// persisting any new short address or parent selected by the network.
    #[inline(never)]
    pub async fn secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.refresh_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        self.persist_rejoin_pending(store, true)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        // A previous failed attempt rolled the BDB "on a network" flag back;
        // the commissioned record just validated above is what authorizes
        // this attempt, as for the Trust Center fallback. Without this every
        // retry after the first failure ended in NotOnNetwork without
        // transmitting anything.
        self.bdb.attributes_mut().node_is_on_a_network = true;

        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        // Incoming NWK replay floors are RAM-only; the rejoin exchange only
        // records them in the NWK replay table.
        let rejoin = {
            let mut commit_replay = |_: zigbee_nwk::security::NwkReplayCounter| true;
            await_in_place!(
                self.bdb
                    .rejoin_previous_network_with_replay_commit(&mut commit_replay)
            )
        };
        if let Err(status) = rejoin {
            self.schedule_secure_rejoin_retry();
            self.refresh_security_state(store)
                .map_err(event_loop::StartError::PersistenceFailed)?;
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        let mut state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;

        // A secured rejoin re-selects a parent, so the negotiation the NWK
        // layer just reset (and whatever the new parent has already answered)
        // is committed together with the new parent address.
        Self::copy_rejoined_location(&mut state, self.bdb.zdo().nwk().nib());
        state.rejoin_pending = false;
        state.device_announce_pending = true;
        state.parent_link_provisional = false;
        if let Err(error) = store.store(&state) {
            self.bdb.zdo_mut().nwk_mut().set_joined(false);
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }

        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.device_announce_pending = true;
            nib.parent_link_provisional = false;
        }
        self.prepare_joined_identity();
        #[cfg(any(feature = "router", test))]
        {
            if let Err(error) = self.restore_router_operation().await {
                self.schedule_secure_rejoin_retry();
                return Err(error);
            }
        }
        self.flush_pending_device_announce_with_security_store(store)
            .await
            .map_err(event_loop::StartError::PersistenceFailed)?;
        R::ed_begin_negotiation(self).await;
        self.refresh_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;

        Ok(addr)
    }

    async fn trust_center_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        previous_state: &PersistentSecurityState,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let live_current = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        let live_limit = self.bdb.zdo().nwk().nib().outgoing_frame_counter_limit;
        self.set_network_key_persistence_enabled(true);

        let accepted = match self.bdb.trust_center_rejoin_previous_network().await {
            Err(status) => Err(event_loop::StartError::CommissioningFailed(status)),
            Ok(()) => match self.pending_network_key_replay() {
                None => Err(event_loop::StartError::PersistenceFailed(
                    SecurityStoreError::Corrupt,
                )),
                Some(replay) => self
                    .persist_trust_center_rejoin_network(store, replay)
                    .map_err(event_loop::StartError::PersistenceFailed),
            },
        };
        if let Err(error) = accepted {
            return Err(self.restore_after_failed_trust_center_rejoin(
                previous_state,
                live_current,
                live_limit,
                error,
            ));
        }
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        self.complete_network_key_persistence().await;

        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.device_announce_pending = true;
            nib.parent_link_provisional = true;
        }
        if let Err(error) = self.persist_rejoin_pending(store, false) {
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        self.prepare_joined_identity();
        #[cfg(any(feature = "router", test))]
        {
            if let Err(error) = self.restore_router_operation().await {
                self.schedule_secure_rejoin_retry();
                return Err(error);
            }
        }
        self.flush_pending_device_announce_with_security_store(store)
            .await
            .map_err(event_loop::StartError::PersistenceFailed)?;
        R::ed_begin_negotiation(self).await;
        if let Err(error) = self.refresh_security_state(store) {
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        Ok(addr)
    }

    /// Roll a failed Trust Center rejoin back to the persisted network
    /// security and arm the secured-rejoin retry. Returns the error to
    /// report: `error`, or the restore failure if the persisted record can no
    /// longer be installed (in which case no retry is scheduled).
    fn restore_after_failed_trust_center_rejoin(
        &mut self,
        previous_state: &PersistentSecurityState,
        live_current: u32,
        live_limit: u32,
        error: event_loop::StartError,
    ) -> event_loop::StartError {
        self.abort_network_key_persistence();
        if let Err(restore) =
            self.install_restored_network_security(previous_state, live_current, live_limit)
        {
            return event_loop::StartError::PersistenceFailed(restore);
        }
        // The BDB failure paths already left the NWK off-network; clearing
        // it again is idempotent and covers the post-accept failures.
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        self.schedule_secure_rejoin_retry();
        error
    }

    /// Copy the network position a successful rejoin selected from the NIB.
    ///
    /// Shared by the secured and Trust Center rejoin checkpoints. The NIB's
    /// own notion of `nwkUpdateId` validity is round-tripped: a rejoin that
    /// started from an unknown update state and has not yet learned one must
    /// not be persisted as an authoritative `0`.
    #[inline(never)]
    fn copy_rejoined_location(state: &mut PersistentSecurityState, nib: &zigbee_nwk::nib::Nib) {
        state.extended_pan_id = nib.extended_pan_id;
        state.pan_id = nib.pan_id.0;
        state.short_address = nib.network_address.0;
        state.channel = nib.logical_channel;
        state.depth = nib.depth;
        state.parent_address = nib.parent_address.0;
        match nib.nwk_update_id() {
            Some(update_id) => {
                state.update_id = update_id;
                state.update_id_valid = true;
            }
            None => {
                state.update_id = 0;
                state.update_id_valid = false;
            }
        }
        state.parent_information = nib.parent_information;
        state.parent_information_valid = nib.parent_information_valid;
        state.end_device_timeout = nib.end_device_timeout;
    }

    fn persist_trust_center_rejoin_network<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        replay: zigbee_aps::security::ApsReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        let mut state = Self::load_valid_security_state(store)?;
        if Self::classify_rejoin_fallback(&state) != RejoinFallback::TrustCenterRejoin
            || (!state.tclk_present && !state.legacy_default_tclk)
        {
            return Err(SecurityStoreError::Corrupt);
        }

        let (network_key, key_sequence) = self
            .bdb
            .zdo()
            .nwk()
            .security()
            .active_key()
            .map(|entry| (entry.key, entry.seq_number))
            .ok_or(SecurityStoreError::Corrupt)?;
        let nib = self.bdb.zdo().nwk().nib();
        let current = core::cmp::max(nib.outgoing_frame_counter, state.global_counter_limit);
        let limit = current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;

        Self::copy_rejoined_location(&mut state, nib);
        state.ieee_address = nib.ieee_address;
        state.network_key = network_key;
        state.key_sequence = key_sequence;
        state.staged_network_key_present = false;
        state.staged_network_key = [0; 16];
        state.staged_key_sequence = 0;
        state.secondary_network_key_is_previous = false;
        state.network_key_forwarding_pending = false;
        state.global_counter_limit = limit;
        state.rejoin_pending = true;
        state.device_announce_pending = true;
        state.parent_link_provisional = true;

        let mut legacy_tclk_install = None;
        if state.tclk_present {
            let tclk = self
                .bdb
                .zdo()
                .aps()
                .security()
                .find_key(
                    &state.trust_center_address,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .ok_or(SecurityStoreError::Corrupt)?;
            if tclk.key != state.trust_center_link_key
                || tclk.outgoing_frame_counter > state.tclk_counter_limit
            {
                return Err(SecurityStoreError::Corrupt);
            }
            if !matches!(
                replay.origin,
                zigbee_aps::security::ApsReplayOrigin::KeyPair {
                    partner,
                    key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                } if partner == state.trust_center_address
            ) {
                return Err(SecurityStoreError::Corrupt);
            }
            state.tclk_incoming_counter =
                core::cmp::max(tclk.incoming_frame_counter, replay.counter);
            state.tclk_incoming_counter_valid = true;
        } else {
            let trust_center_address = self.bdb.zdo().aps().aib().aps_trust_center_address;
            if !state.legacy_default_tclk
                || trust_center_address == [0u8; 8]
                || trust_center_address == [0xFFu8; 8]
                || !matches!(
                    replay.origin,
                    zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { source }
                        if source == trust_center_address
                )
            {
                return Err(SecurityStoreError::Corrupt);
            }
            let current = state.tclk_counter_limit;
            let tclk_limit = current
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?;
            state.tclk_present = true;
            state.legacy_default_tclk = false;
            state.trust_center_address = trust_center_address;
            state.trust_center_link_key = zigbee_aps::security::DEFAULT_TC_LINK_KEY;
            state.tclk_counter_limit = tclk_limit;
            state.tclk_incoming_counter = replay.counter;
            state.tclk_incoming_counter_valid = true;
            legacy_tclk_install = Some(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address: trust_center_address,
                key: zigbee_aps::security::DEFAULT_TC_LINK_KEY,
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: current,
                outgoing_frame_counter_limit: tclk_limit,
                incoming_frame_counter: replay.counter,
                incoming_frame_counter_valid: true,
            });
        }

        state.validate()?;
        if let Some(entry) = legacy_tclk_install {
            if self.bdb.zdo().aps().security().key_count()
                >= zigbee_aps::security::MAX_KEY_TABLE_ENTRIES
            {
                return Err(SecurityStoreError::Full);
            }
            store.store(&state)?;
            self.bdb
                .zdo_mut()
                .aps_mut()
                .security_mut()
                .add_key(entry)
                .map_err(|_| SecurityStoreError::Full)?;
        } else {
            store.store(&state)?;
        }
        let installed = self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(current, limit);
        debug_assert!(installed);
        Ok(())
    }

    /// Whether the pending secure rejoin may be attempted now.
    ///
    /// A concrete deadline is consumed (collapsed to
    /// [`SecureRejoinRetry::Due`]) the first time it is observed due, so a
    /// retry left pending for longer than half the 32-bit microsecond range
    /// (~35.8 min) can never alias back into the future.
    pub(crate) fn secure_rejoin_retry_due(&mut self) -> bool {
        match self.secure_rejoin_retry_at {
            None => false,
            Some(SecureRejoinRetry::Due) => true,
            Some(SecureRejoinRetry::At(deadline)) => {
                let now = self.bdb.zdo().nwk().mac().monotonic_micros();
                let due = now.wrapping_sub(deadline) < 0x8000_0000;
                if due {
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                }
                due
            }
        }
    }

    pub(crate) fn schedule_secure_rejoin_retry(&mut self) {
        let now = self.bdb.zdo().nwk().mac().monotonic_micros();
        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::At(
            now.wrapping_add(Self::SECURE_REJOIN_RETRY_DELAY_US),
        ));
    }
}

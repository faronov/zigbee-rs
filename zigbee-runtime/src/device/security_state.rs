//! Durable security state: key and NWK-lifecycle persistence hand-offs,
//! restoring commissioned credentials and replay floors from a
//! `SecurityStateStore`, retiring replay counters, and store-backed factory
//! reset.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Allow incoming APS Transport-Key to install application link keys.
    ///
    /// A composition root must enable this only when it owns durable APS-table
    /// storage and completes each pending mutation before processing another
    /// frame.
    #[cfg(feature = "application-link-key-installation")]
    pub fn set_application_link_key_installation_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .set_application_link_key_installation_enabled(enabled);
    }

    pub(crate) fn set_network_key_persistence_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .set_network_key_persistence_enabled(enabled);
    }

    pub(crate) fn pending_network_key_replay(
        &self,
    ) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_network_key_replay()
    }

    pub(crate) async fn complete_network_key_persistence(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_network_key_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    pub(crate) fn abort_network_key_persistence(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.abort_network_key_persistence();
        aps.discard_pending_aps_ack();
    }

    pub(crate) fn set_nwk_lifecycle_persistence_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .nwk_mut()
            .set_lifecycle_persistence_enabled(enabled);
    }

    pub fn pending_nwk_lifecycle_replay(
        &self,
    ) -> Option<(
        zigbee_nwk::security::NwkReplayCounter,
        zigbee_nwk::nlde::NwkLifecyclePersistence,
    )> {
        self.bdb.zdo().nwk().pending_lifecycle_replay()
    }

    /// Record a deferred NWK lifecycle floor in the RAM replay table and
    /// release its deferred effects. NWK floors are never persisted.
    pub(crate) async fn complete_pending_nwk_lifecycle_replay(&mut self) {
        if self.pending_nwk_lifecycle_replay().is_none() {
            return;
        }
        self.bdb
            .zdo_mut()
            .nwk_mut()
            .complete_lifecycle_persistence()
            .await;
    }

    pub(crate) fn abort_nwk_lifecycle_persistence(&mut self) {
        self.bdb.zdo_mut().nwk_mut().abort_lifecycle_persistence();
    }

    pub fn application_key_persistence_pending(&self) -> bool {
        self.bdb.zdo().aps().application_key_persistence_pending()
    }

    pub fn pending_application_key_replay(&self) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_application_key_replay()
    }

    /// Release a deferred APS acknowledgement after the application-key table
    /// was durably committed.
    pub async fn complete_application_key_persistence(&mut self) {
        if !self.application_key_persistence_pending() {
            return;
        }
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_application_key_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    #[cfg(feature = "router")]
    pub fn security_indication_persistence_pending(&self) -> bool {
        self.bdb
            .zdo()
            .aps()
            .security_indication_persistence_pending()
    }

    #[cfg(feature = "router")]
    pub fn pending_security_indication_replay(
        &self,
    ) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_security_indication_replay()
    }

    /// Release a deferred security-command acknowledgement after its
    /// upper-layer mutation and replay floor are both durable.
    #[cfg(feature = "router")]
    pub async fn complete_security_indication_persistence(&mut self) {
        if !self.security_indication_persistence_pending() {
            return;
        }
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_security_indication_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    pub(crate) fn load_commissioned_security_state<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        let Some(state) = store.load()? else {
            return Ok(None);
        };
        state.validate()?;
        if !state.commissioned {
            return Ok(None);
        }
        Ok(Some(state))
    }

    pub(crate) fn check_restored_ieee(
        &self,
        state: &PersistentSecurityState,
    ) -> Result<(), SecurityStoreError> {
        let configured_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if configured_ieee != [0; 8] && configured_ieee != state.ieee_address {
            return Err(SecurityStoreError::Corrupt);
        }
        Ok(())
    }

    pub(crate) fn install_restored_network_security(
        &mut self,
        state: &PersistentSecurityState,
        global_current: u32,
        global_limit: u32,
    ) -> Result<(), SecurityStoreError> {
        {
            let nwk = self.bdb.zdo_mut().nwk_mut();
            nwk.security_mut()
                .set_network_key(state.network_key, state.key_sequence);
            if state.staged_network_key_present {
                let restored = if state.secondary_network_key_is_previous {
                    nwk.security_mut().restore_previous_network_key(
                        state.staged_network_key,
                        state.staged_key_sequence,
                    )
                } else {
                    nwk.security_mut()
                        .stage_network_key(state.staged_network_key, state.staged_key_sequence)
                };
                if !restored {
                    return Err(SecurityStoreError::Corrupt);
                }
            }
            let nib = nwk.nib_mut();
            nib.extended_pan_id = state.extended_pan_id;
            nib.pan_id = PanId(state.pan_id);
            nib.network_address = ShortAddress(state.short_address);
            nib.ieee_address = state.ieee_address;
            nib.logical_channel = state.channel;
            nib.depth = state.depth;
            nib.parent_address = ShortAddress(state.parent_address);
            // Record version 4 stores `nwkUpdateId` validity explicitly, so a
            // record migrated from a format that never held the value (a
            // legacy log-structured NV region, say) restores as *unknown*
            // rather than as an authoritative `0`. Records written by
            // versions 1..=3 always decode as valid, so an existing
            // installation keeps the update state it had.
            nib.restore_nwk_update_id(if state.update_id_valid {
                Some(state.update_id)
            } else {
                None
            });
            nib.device_announce_pending = state.device_announce_pending;
            nib.parent_link_provisional = state.parent_link_provisional;
            nib.active_key_seq_number = state.key_sequence;
            nib.security_enabled = true;
            // The stored parent relationship is still in force after a silent
            // resume, so the negotiated keepalive method and timeout are
            // restored with it. A record that fails validation here has
            // already been rejected by `state.validate()`.
            if !nib.restore_end_device_timeout(
                state.parent_information,
                state.parent_information_valid,
                state.end_device_timeout,
            ) {
                return Err(SecurityStoreError::Corrupt);
            }
            if !nib.set_frame_counter_reservation(global_current, global_limit) {
                return Err(SecurityStoreError::Corrupt);
            }
        }
        if let Some(pending_pan_id) = state.pending_pan_id
            && !self.bdb.zdo_mut().nwk_mut().restore_pending_pan_id_update(
                PanId(pending_pan_id),
                state.pending_pan_id_broadcast,
            )
        {
            return Err(SecurityStoreError::Corrupt);
        }
        Ok(())
    }

    fn install_restored_trust_center_link_key(
        &mut self,
        state: &PersistentSecurityState,
        tclk_current: u32,
        tclk_limit: u32,
    ) -> Result<(), SecurityStoreError> {
        if state.tclk_present {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = state.trust_center_address;
            aps.security_mut()
                .add_key(zigbee_aps::security::ApsLinkKeyEntry::new(
                    state.trust_center_address,
                    state.trust_center_link_key,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                    tclk_current,
                    tclk_limit,
                    state.tclk_incoming_counter,
                    state.tclk_incoming_counter_valid,
                ))
                .map_err(|_| SecurityStoreError::Full)?;
        } else if cfg!(any(feature = "distributed-security", test))
            && state.node_join_link_key_type.is_distributed()
        {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = [0xFF; 8];
            aps.aib_mut().aps_designated_coordinator = false;
        }
        // Otherwise this is a `legacy_default_tclk` network (see
        // `PersistentSecurityState`): no unique Trust Center link key was ever
        // persisted, so none is invented here. APS link-key traffic falls back
        // to the default global key, which draws its outgoing counter from the
        // NWK reservation installed above, and the Trust Center address stays
        // unset until the network transports a real key.
        Ok(())
    }

    pub(crate) fn finish_restored_security_state(&mut self, state: &PersistentSecurityState) {
        self.bdb.attributes_mut().node_is_on_a_network = true;
        self.bdb.attributes_mut().node_join_link_key_type = state.node_join_link_key_type;
        self.bdb.attributes_mut().primary_channel_set = ChannelMask(1u32 << state.channel);
        self.bdb.attributes_mut().secondary_channel_set = ChannelMask(0);
        self.state_dirty = false;
        self.secure_rejoin_retry_at = state.rejoin_pending.then_some(SecureRejoinRetry::Due);
        #[cfg(feature = "router")]
        R::record_network_key_snapshot(self, state);
        #[cfg(feature = "router")]
        self.bdb
            .zdo_mut()
            .aps_mut()
            .complete_network_key_forwarding_checkpoint();
    }

    /// Restore only a non-coordinator commissioned network.
    ///
    /// This helper has no formed-PAN or coordinator Trust Center branch, so a
    /// steering startup future cannot pull coordinator persistence into a
    /// router or relay image.
    ///
    /// Kept out of line so the decoded `PersistentSecurityState` lives in this
    /// short synchronous frame instead of the caller's async poll frame, which
    /// stays live under the whole steering/rejoin chain (HW-04).
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub(crate) fn restore_steering_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator
            || state.is_formed_network()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        #[cfg(not(any(feature = "distributed-security", test)))]
        if state.node_join_link_key_type.is_distributed() {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        #[cfg(any(feature = "distributed-security", test))]
        let reserve_tclk = state.tclk_present || state.legacy_default_tclk;
        #[cfg(not(any(feature = "distributed-security", test)))]
        let reserve_tclk = true;
        let tclk_current = state.tclk_counter_limit;
        let tclk_limit = if reserve_tclk {
            tclk_current
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?
        } else {
            0
        };

        state.global_counter_limit = global_limit;
        if reserve_tclk {
            state.tclk_counter_limit = tclk_limit;
        }
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        self.install_restored_trust_center_link_key(&state, tclk_current, tclk_limit)?;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Restore only a commissioned coordinator PAN.
    #[cfg(any(feature = "router", test))]
    pub(crate) fn restore_coordinator_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator
            || !state.is_coordinator_network()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        // A coordinator has no self-TCLK counter space. Preserve any
        // historical floor (for a later role change/factory reset) but do not
        // consume a fresh range on every coordinator reboot.
        state.global_counter_limit = global_limit;
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = state.ieee_address;
        aps.aib_mut().aps_designated_coordinator = true;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Restore a fully commissioned network and reserve fresh counter ranges
    /// before any secured rejoin traffic can be sent.
    ///
    /// This compatibility entry point remains device-type aware. New typed
    /// application frontends should call the narrow steering or coordinator
    /// startup APIs instead so their async state machines remain disjoint.
    pub fn restore_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.restore_coordinator_security_state(store);
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(SecurityStoreError::Corrupt);
        }
        self.restore_steering_security_state(store)
    }

    /// Restore durable incoming APS replay floors whose key identities still
    /// match the live APS security material. Incoming NWK floors are RAM-only
    /// and start empty after a reboot.
    pub fn restore_incoming_replay_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        let mut restored = 0usize;
        store.visit_replay_counters(&mut |replay| {
            let accepted = match replay {
                // Incoming NWK floors are RAM-only and deliberately forgotten
                // across a reboot, even if a store still reports one.
                security_store::PersistentReplayCounter::Nwk(_) => false,
                security_store::PersistentReplayCounter::Aps(replay) => self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .security_mut()
                    .restore_replay_counter(replay),
            };
            if accepted {
                restored = restored.saturating_add(1);
            }
        })?;
        Ok(restored)
    }

    fn replay_counter_in_retirement_scope(
        replay: PersistentReplayCounter,
        scope: ReplayRetirementScope,
    ) -> bool {
        matches!(
            (replay, scope),
            (
                PersistentReplayCounter::Nwk(_),
                ReplayRetirementScope::Network
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::KeyPair {
                        key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                        ..
                    },
                    ..
                }),
                ReplayRetirementScope::TrustCenterLink,
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::KeyPair {
                        key_type: zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                        ..
                    },
                    ..
                }),
                ReplayRetirementScope::ApplicationLink,
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { .. }
                        | zigbee_aps::security::ApsReplayOrigin::DistributedGlobal { .. },
                    ..
                }),
                ReplayRetirementScope::GlobalAps,
            )
        )
    }

    fn replay_counter_key_is_live(&self, replay: PersistentReplayCounter) -> bool {
        match replay {
            PersistentReplayCounter::Nwk(replay) => self
                .bdb
                .zdo()
                .nwk()
                .security()
                .replay_counter_key_is_live(&replay),
            PersistentReplayCounter::Aps(replay) => self
                .bdb
                .zdo()
                .aps()
                .security()
                .replay_counter_key_is_live(&replay),
        }
    }

    fn tombstone_retired_replay_counters_in_scope<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        scope: ReplayRetirementScope,
    ) -> Result<usize, SecurityStoreError> {
        store.retain_replay_counters(&|replay| {
            !Self::replay_counter_in_retirement_scope(replay, scope)
                || self.replay_counter_key_is_live(replay)
        })
    }

    pub(crate) fn tombstone_retired_network_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(store, ReplayRetirementScope::Network)
    }

    pub(crate) fn tombstone_retired_trust_center_link_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(
            store,
            ReplayRetirementScope::TrustCenterLink,
        )
    }

    pub(crate) fn tombstone_retired_application_link_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(
            store,
            ReplayRetirementScope::ApplicationLink,
        )
    }

    pub(crate) fn tombstone_retired_global_aps_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(store, ReplayRetirementScope::GlobalAps)
    }

    pub(crate) fn tombstone_retired_security_state_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        // Coordinator per-device TCLKs are restored from the separate Trust
        // Center journal after the core security state. Their owner performs
        // this sweep once that table has been installed.
        #[cfg(any(feature = "router", test))]
        let retain_trust_center_link_keys =
            self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator;
        #[cfg(not(any(feature = "router", test)))]
        let retain_trust_center_link_keys = false;
        store.retain_replay_counters(&|replay| {
            let in_scope = match replay {
                PersistentReplayCounter::Nwk(_) => true,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { .. }
                        | zigbee_aps::security::ApsReplayOrigin::DistributedGlobal { .. },
                    ..
                }) => true,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::KeyPair {
                            key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                            ..
                        },
                    ..
                }) => !retain_trust_center_link_keys,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::KeyPair {
                            key_type:
                                zigbee_aps::security::ApsKeyType::ApplicationLinkKey
                                | zigbee_aps::security::ApsKeyType::TrustCenterMasterKey
                                | zigbee_aps::security::ApsKeyType::NetworkKey,
                            ..
                        },
                    ..
                }) => false,
            };
            !in_scope || self.replay_counter_key_is_live(replay)
        })?;
        Ok(())
    }

    /// Persist updated incoming counters and extend low outgoing reservations.
    ///
    /// Call before and after runtime operations that may send or accept secured
    /// frames. Storage is committed before in-memory limits are extended.
    pub fn refresh_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        const LOW_WATER: u32 = 32;

        /// The counter fields of the installed unique Trust Center link key.
        /// Copied out so the APS key table is not borrowed while the state is
        /// updated and committed.
        #[derive(Clone, Copy)]
        struct TclkCounters {
            outgoing: u32,
            limit: u32,
            incoming: u32,
            incoming_valid: bool,
        }

        let Some(mut state) = store.load()? else {
            return Ok(false);
        };
        state.validate()?;
        if !state.commissioned {
            return Ok(false);
        }
        let coordinator = state.is_coordinator_network();
        let device_coordinator =
            self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator;
        #[cfg(any(feature = "router", test))]
        if coordinator != device_coordinator {
            return Err(SecurityStoreError::Corrupt);
        }
        #[cfg(not(any(feature = "router", test)))]
        if coordinator || device_coordinator {
            return Err(SecurityStoreError::Corrupt);
        }

        let nwk = self.bdb.zdo().nwk();
        let nib = nwk.nib();
        let active_network_key = nwk
            .security()
            .active_key()
            .ok_or(SecurityStoreError::Corrupt)?;
        let staged_sequence = nwk.security().staged_key().map(|entry| entry.seq_number);
        let staged_network_key = nwk.security().secondary_key().map(|entry| {
            (
                entry.key,
                entry.seq_number,
                staged_sequence != Some(entry.seq_number),
            )
        });
        // R22 §3.6.1.13.3 makes the *short* PAN ID mutable at runtime: the
        // network manager can move the whole network off a conflicting one.
        // The extended PAN ID and the IEEE address stay the record's identity
        // anchors, so a short PAN ID that moved while they agree is adopted
        // below rather than read as a corrupt record.
        let pan_id_changed = nib.pan_id.0 != state.pan_id;
        if nib.ieee_address != state.ieee_address
            || nib.extended_pan_id != state.extended_pan_id
            || nib.outgoing_frame_counter > nib.outgoing_frame_counter_limit
            || nib.outgoing_frame_counter_limit != state.global_counter_limit
            || nib.active_key_seq_number != active_network_key.seq_number
        {
            return Err(SecurityStoreError::Corrupt);
        }
        // R22 §3.6.1.9.3 address conflict resolution can move this device's
        // own short address. Persisting the new one is what keeps a later
        // silent resume from restoring the address that was in conflict.
        let short_address_changed =
            nib.network_address.0 != state.short_address && nib.network_address.0 < 0xFFF8;
        let network_key_changed = state.network_key != active_network_key.key
            || state.key_sequence != active_network_key.seq_number;
        // Preserve zero-destination intent through activation, not through an
        // unrelated newly staged update. A received descriptor supplies fresh
        // intent below, committed atomically with its key.
        let same_forwarding_target = if state.secondary_network_key_is_previous {
            nwk.security().staged_key().is_none() && !network_key_changed
        } else {
            nwk.security()
                .staged_key()
                .or_else(|| nwk.security().active_key())
                .is_some_and(|key| {
                    key.seq_number == state.staged_key_sequence
                        && key.key == state.staged_network_key
                })
        };
        let old_forwarding_pending = state.network_key_forwarding_pending;
        state.network_key_forwarding_pending &=
            same_forwarding_target && staged_network_key.is_some() && R::IS_PARENT;
        #[cfg(feature = "router")]
        if let Some(intent) = self.bdb.zdo().aps().network_key_forwarding_intent() {
            state.network_key_forwarding_pending = R::IS_PARENT
                && match intent {
                    zigbee_aps::NetworkKeyForwardingIntent::Stop => false,
                    zigbee_aps::NetworkKeyForwardingIntent::Forward(sequence) => {
                        staged_sequence == Some(sequence)
                    }
                };
        }
        let forwarding_changed = old_forwarding_pending != state.network_key_forwarding_pending;
        if network_key_changed {
            state.network_key = active_network_key.key;
            state.key_sequence = active_network_key.seq_number;
        }
        let staged_key_changed = match staged_network_key {
            Some((key, sequence, is_previous)) => {
                let changed = !state.staged_network_key_present
                    || state.staged_network_key != key
                    || state.staged_key_sequence != sequence
                    || state.secondary_network_key_is_previous != is_previous;
                state.staged_network_key_present = true;
                state.staged_network_key = key;
                state.staged_key_sequence = sequence;
                state.secondary_network_key_is_previous = is_previous;
                changed
            }
            None => {
                let changed =
                    state.staged_network_key_present || state.secondary_network_key_is_previous;
                state.staged_network_key_present = false;
                state.staged_network_key = [0; 16];
                state.staged_key_sequence = 0;
                state.secondary_network_key_is_previous = false;
                changed
            }
        };

        // A device restored with an unknown `nwkUpdateId` — a migrated record,
        // say — learns one from its first successful rejoin or from an
        // accepted `Mgmt_NWK_Update`. Adopt that durably so the unknown state
        // is not re-read on every boot. The converse never happens here: an
        // unknown NIB value leaves the stored record untouched, so this path
        // can never promote a placeholder into an authoritative `0`.
        let update_id_changed = match nib.nwk_update_id() {
            Some(update_id) => {
                let changed = !state.update_id_valid || state.update_id != update_id;
                state.update_id = update_id;
                state.update_id_valid = true;
                changed
            }
            None => false,
        };
        // R22 §2.4.3.3.9: a channel change accepted from the network manager
        // (`Mgmt_NWK_Update_req`) is persisted as soon as it is accepted, the
        // pending channel ahead of the radio, so that a reboot inside
        // nwkNetworkBroadcastDeliveryTime resumes where the network goes.
        // Only a joined NIB is authoritative (scans and rejoins move it).
        let operating_channel = nwk.pending_channel_change().unwrap_or(nib.logical_channel);
        let channel_changed = nwk.is_joined()
            && (11..=26).contains(&operating_channel)
            && operating_channel != state.channel;
        if channel_changed {
            log::warn!(
                "[Runtime] Persisting channel change {} -> {}",
                state.channel,
                operating_channel,
            );
            state.channel = operating_channel;
        }
        let pending_pan_id = nwk.pending_pan_id_update().map(|pan_id| pan_id.0);
        let pending_pan_id_broadcast = nwk.pan_id_update_broadcast_pending();
        let nwk_lifecycle_changed = state.pending_pan_id != pending_pan_id
            || state.pending_pan_id_broadcast != pending_pan_id_broadcast
            || state.device_announce_pending != nib.device_announce_pending
            || state.parent_link_provisional != nib.parent_link_provisional;
        if nwk_lifecycle_changed {
            state.pending_pan_id = pending_pan_id;
            state.pending_pan_id_broadcast = pending_pan_id_broadcast;
            state.device_announce_pending = nib.device_announce_pending;
            state.parent_link_provisional = nib.parent_link_provisional;
        }

        // R22 End Device Timeout negotiation result. Persisting it is what
        // lets a silent resume pick the cheap MAC-poll keepalive instead of
        // renegotiating on every reboot; the NIB is authoritative here because
        // both the NWK receive path and a parent change write it directly.
        let end_device_timeout_changed = state.parent_information != nib.parent_information
            || state.parent_information_valid != nib.parent_information_valid
            || state.end_device_timeout != nib.end_device_timeout;
        if end_device_timeout_changed {
            state.parent_information = nib.parent_information;
            state.parent_information_valid = nib.parent_information_valid;
            state.end_device_timeout = nib.end_device_timeout;
        }
        if pan_id_changed {
            log::warn!(
                "[Runtime] Persisting PAN ID change 0x{:04X} -> 0x{:04X}",
                state.pan_id,
                nib.pan_id.0,
            );
            state.pan_id = nib.pan_id.0;
        }
        if short_address_changed {
            log::warn!(
                "[Runtime] Persisting short address change 0x{:04X} -> 0x{:04X}",
                state.short_address,
                nib.network_address.0,
            );
            state.short_address = nib.network_address.0;
        }

        // Set when a unique Trust Center link key transported at runtime is
        // adopted into the durable store below; the live APS entry then has to
        // start from the reserved floor rather than its counter of zero.
        let mut adopted_current: Option<u32> = None;

        let tclk = if coordinator {
            // The coordinator is the Trust Center and never adopts one of its
            // per-device child keys as a fictitious self-TCLK.
            None
        } else if state.tclk_present {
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
            if tclk.key != state.trust_center_link_key {
                let current = tclk.outgoing_frame_counter().max(state.tclk_counter_limit);
                let limit = current
                    .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                    .ok_or(SecurityStoreError::CounterExhausted)?;
                state.trust_center_link_key = tclk.key;
                state.tclk_counter_limit = limit;
                state.tclk_incoming_counter = tclk.incoming_frame_counter;
                state.tclk_incoming_counter_valid = tclk.incoming_frame_counter_valid;
                adopted_current = Some(current);
                Some(TclkCounters {
                    outgoing: current,
                    limit,
                    incoming: tclk.incoming_frame_counter,
                    incoming_valid: tclk.incoming_frame_counter_valid,
                })
            } else {
                #[cfg(not(feature = "global-aps-counter"))]
                let (outgoing, limit) = (
                    tclk.outgoing_frame_counter(),
                    tclk.outgoing_frame_counter_limit(),
                );
                // The key has no counter of its own: its range stays unused.
                #[cfg(feature = "global-aps-counter")]
                let (outgoing, limit) = (
                    state
                        .tclk_counter_limit
                        .saturating_sub(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE),
                    state.tclk_counter_limit,
                );
                if outgoing > limit || limit != state.tclk_counter_limit {
                    return Err(SecurityStoreError::Corrupt);
                }
                Some(TclkCounters {
                    outgoing,
                    limit,
                    incoming: tclk.incoming_frame_counter,
                    incoming_valid: tclk.incoming_frame_counter_valid,
                })
            }
        } else if cfg!(any(feature = "distributed-security", test))
            && state.node_join_link_key_type.is_distributed()
        {
            None
        } else {
            // A `legacy_default_tclk` network has no unique key to maintain:
            // the default global Trust Center link key draws from the NWK
            // counter space handled above, so there is no separate APS
            // reservation to extend. If the Trust Center transports a unique
            // key to such a node, though, the APS layer installs it with no
            // reservation and an outgoing counter of zero — a reboot would
            // replay it. Adopt it durably here instead, which also retires the
            // transitional representation.
            let adopted = self
                .bdb
                .zdo()
                .aps()
                .security()
                .key_table()
                .iter()
                .find(|entry| {
                    entry.key_type == zigbee_aps::security::ApsKeyType::TrustCenterLinkKey
                })
                .map(|entry| {
                    (
                        entry.partner_address,
                        entry.key,
                        entry.outgoing_frame_counter(),
                        entry.incoming_frame_counter,
                        entry.incoming_frame_counter_valid,
                    )
                });
            match adopted {
                Some((partner, key, outgoing, incoming, incoming_valid)) => {
                    let current = outgoing.max(state.tclk_counter_limit);
                    let limit = current
                        .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                        .ok_or(SecurityStoreError::CounterExhausted)?;
                    state.tclk_present = true;
                    state.legacy_default_tclk = false;
                    state.trust_center_address = partner;
                    state.trust_center_link_key = key;
                    state.tclk_counter_limit = limit;
                    state.tclk_incoming_counter = incoming;
                    state.tclk_incoming_counter_valid = incoming_valid;
                    state.validate()?;
                    adopted_current = Some(current);
                    Some(TclkCounters {
                        outgoing: current,
                        limit,
                        incoming,
                        incoming_valid,
                    })
                }
                None => None,
            }
        };

        let mut changed = adopted_current.is_some()
            || forwarding_changed
            || network_key_changed
            || staged_key_changed
            || update_id_changed
            || pan_id_changed
            || channel_changed
            || short_address_changed
            || nwk_lifecycle_changed
            || end_device_timeout_changed;
        let mut new_global_limit = nib.outgoing_frame_counter_limit;
        if nib
            .outgoing_frame_counter_limit
            .saturating_sub(nib.outgoing_frame_counter)
            <= LOW_WATER
        {
            new_global_limit = nib
                .outgoing_frame_counter_limit
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?;
            state.global_counter_limit = new_global_limit;
            changed = true;
        }

        let mut new_tclk_limit = state.tclk_counter_limit;
        if let Some(tclk) = tclk {
            if tclk.limit.saturating_sub(tclk.outgoing) <= LOW_WATER {
                new_tclk_limit = tclk
                    .limit
                    .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                    .ok_or(SecurityStoreError::CounterExhausted)?;
                state.tclk_counter_limit = new_tclk_limit;
                changed = true;
            }

            // Incoming replay floors are appended through
            // `commit_replay_counter` before any frame side effect. Keep the
            // full snapshot current when another mutation already requires a
            // checkpoint, but never rewrite it solely for an incoming frame.
            state.tclk_incoming_counter = tclk.incoming;
            state.tclk_incoming_counter_valid = tclk.incoming_valid;
        }

        if !changed {
            #[cfg(feature = "router")]
            R::record_network_key_snapshot(self, &state);
            #[cfg(feature = "router")]
            self.bdb
                .zdo_mut()
                .aps_mut()
                .complete_network_key_forwarding_checkpoint();
            return Ok(false);
        }
        store.store(&state)?;

        self.bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .outgoing_frame_counter_limit = new_global_limit;
        if tclk.is_some() {
            let entry = self
                .bdb
                .zdo_mut()
                .aps_mut()
                .security_mut()
                .find_key_mut(
                    &state.trust_center_address,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .ok_or(SecurityStoreError::Corrupt)?;
            entry.set_outgoing_frame_counter_limit(new_tclk_limit);
            if let Some(current) = adopted_current {
                entry.set_outgoing_frame_counter(current);
            }
        }
        #[cfg(feature = "router")]
        R::record_network_key_snapshot(self, &state);
        #[cfg(feature = "router")]
        self.bdb
            .zdo_mut()
            .aps_mut()
            .complete_network_key_forwarding_checkpoint();
        Ok(true)
    }

    /// Clear commissioned state while preserving outgoing counter bounds.
    pub fn factory_reset_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        let (global_counter_limit, tclk_counter_limit) = store
            .load()?
            .map(|state| (state.global_counter_limit, state.tclk_counter_limit))
            .unwrap_or((0, 0));
        let mut state = PersistentSecurityState::empty();
        state.global_counter_limit = global_counter_limit;
        state.tclk_counter_limit = tclk_counter_limit;
        store.store(&state)
    }

    /// Clear persisted network identity when firmware selects a different EUI.
    ///
    /// Outgoing counter reservations are preserved, so reflashing one board
    /// with a different device role cannot reuse a prior key/counter pair.
    pub fn reset_security_state_if_identity_changed<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        configured_ieee: IeeeAddress,
    ) -> Result<bool, SecurityStoreError> {
        let Some(state) = store.load()? else {
            return Ok(false);
        };
        if state.ieee_address == [0; 8] || state.ieee_address == configured_ieee {
            return Ok(false);
        }
        self.factory_reset_security_state(store)?;
        Ok(true)
    }

    /// Factory-reset the stack while retaining outgoing counter bounds that
    /// prevent key/counter reuse on a later commissioning attempt.
    pub async fn factory_reset_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_with_security_store_mode(store, true)
            .await
    }

    /// [`Self::factory_reset_with_security_store`] without transmitting the
    /// NWK Leave ([`zigbee_bdb::BdbLayer::factory_reset_locally`]): a host
    /// wipes its coordinator before a restore or a new network.
    pub async fn local_factory_reset_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_with_security_store_mode(store, false)
            .await
    }

    async fn factory_reset_with_security_store_mode<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        announce_leave: bool,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self.factory_reset_stack(announce_leave).await;
        // The reset state is already durable in `store`.
        self.state_dirty = false;
        result.map_err(event_loop::StartError::CommissioningFailed)
    }
}

//! Resuming journalled work after a restart: key rotation, network keys,
//! Trust Center and application link keys.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    pub(super) async fn resume_pending<M: MacDriver>(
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

    pub(super) async fn resume_network_key<M: MacDriver>(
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
        // The parent's record may be gone (removed, or it left): a delivery
        // that fails until the deadline ends it, like any other.
        let local_ieee = device.aps().nwk().nib().ieee_address;
        let parent_short = if stored.device.parent_address == local_ieee {
            ShortAddress::COORDINATOR
        } else {
            self.device_short(&stored.device.parent_address)?
        };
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
    pub(super) fn complete_initial_network_key(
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

    pub(super) async fn resume_trust_center_link_key<M: MacDriver>(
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

    pub(super) async fn resume_application_link_key<M: MacDriver>(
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
}

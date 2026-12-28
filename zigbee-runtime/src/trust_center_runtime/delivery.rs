//! Confirm Key staging, device removal (known and unknown peers) and
//! delivery bookkeeping.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    pub(super) fn commit_and_stage_confirm_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        address: IeeeAddress,
        status: u8,
    ) -> Result<(), TrustCenterRuntimeError> {
        let table_device = *self
            .table
            .device(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let local_ieee = device.aps().nwk().nib().ieee_address;
        let mut joined_elsewhere = false;
        let state = live_mut(&mut self.state, self.live)?;
        let stored = state
            .device_mut(&address)
            .ok_or(TrustCenterError::DeviceNotFound)?;
        let previous_status = stored.confirm_key_pending;
        if status == 0 {
            if let Some(pending) = stored.pending_link_key {
                if table_device.link_key != pending.key {
                    return Err(TrustCenterRuntimeError::Policy(
                        TrustCenterError::RequestNotPermitted,
                    ));
                }
                // An association takes the verified key away, so this is the
                // first proof of a new member. (A key that was sent and never
                // proved stays the same over an association.)
                joined_elsewhere = stored.device.key_attributes
                    != zigbee_bdb::trust_center::TrustCenterKeyAttributes::Verified
                    && stored.device.parent_address != [0; 8]
                    && stored.device.parent_address != local_ieee;
                stored.device = table_device;
                #[cfg(not(feature = "global-aps-counter"))]
                {
                    stored.outgoing_frame_counter = pending.outgoing_frame_counter;
                    stored.outgoing_frame_counter_limit = pending.outgoing_frame_counter_limit;
                }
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
        if joined_elsewhere {
            // Its NWK frame counter may have started again, and this device,
            // which was near it in its former membership, would refuse it.
            // Its other parent does not tell. Only this proof is new for
            // certain: the key would not wait for it, had it been heard
            // before. Any other frame can be an old one, repeated through that
            // parent. Before the commit: when that fails, the record can have
            // been written all the same, and the next proof is not the first.
            let nwk = device.aps_mut().nwk_mut();
            nwk.security_mut().clear_frame_counters_for_source(&address);
        }
        if let Err(error) = self.commit() {
            // Verify-Key mutates the policy table first.
            self.realign_after_failed_commit(device, &address);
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

    pub(super) async fn resume_confirm_key<M: MacDriver>(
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

    pub(super) fn stage_removal<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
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
        if let Err(error) = self.commit() {
            // An expired deadline has already taken the device out of the
            // policy table: it returns with a new deadline, and the removal
            // is tried again.
            self.realign_after_failed_commit(device, &address);
            let join_timeout = device.bdb().attributes().trust_center_node_join_timeout;
            if let Some(stored) =
                live_ref(&self.state, self.live).and_then(|state| state.device(&address))
            {
                rearm_network_key_delivery(&mut self.table, stored, join_timeout);
            }
            return Err(error);
        }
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

    pub(super) async fn resume_removal<M: MacDriver>(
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

    pub(super) fn stage_unknown_removal<M: MacDriver>(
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

    pub(super) async fn resume_unknown_removal<M: MacDriver>(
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

    /// Keep the failure of one device's transaction to that device: it is
    /// logged and retried, and the other devices' transactions and every
    /// deadline go on. Only a journal or network that cannot be worked with
    /// is an error of the Trust Center.
    pub(super) fn defer_transport_error(
        &mut self,
        result: Result<(), TrustCenterRuntimeError>,
    ) -> Result<(), TrustCenterRuntimeError> {
        match result {
            Ok(()) => Ok(()),
            Err(TrustCenterRuntimeError::Store(error)) if error != TrustCenterStoreError::Full => {
                Err(error.into())
            }
            Err(
                error @ (TrustCenterRuntimeError::Persistence(_)
                | TrustCenterRuntimeError::NotCoordinator
                | TrustCenterRuntimeError::NotJoined),
            ) => Err(error),
            Err(error) => {
                log::warn!("Trust Center transaction deferred: {error:?}");
                self.last_transport_error = Some(error);
                Ok(())
            }
        }
    }

    pub(super) fn delivery_progress(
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

    pub(super) fn start_delivery(&mut self, kind: TrustCenterDeliveryKind, address: IeeeAddress) {
        // R22 security commands use AR=0. This records only local NLDE
        // acceptance, including indirect enqueue, never peer installation.
        // Keep the marker until the journal commits so a failed write does
        // not cause another Confirm-Key request and reset replay state again.
        self.pending_delivery = Some(PendingTrustCenterDelivery { kind, address });
    }

    pub(super) fn cancel_delivery(&mut self) {
        self.pending_delivery = None;
    }

    pub(super) fn device_short(
        &self,
        address: &IeeeAddress,
    ) -> Result<ShortAddress, TrustCenterRuntimeError> {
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
    pub(super) fn follow_parent_route<M: MacDriver>(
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
            // A late report: the address, and the route, are another device's.
            if nwk
                .find_ieee_by_short(indication.device_short_address)
                .is_none_or(|owner| owner == indication.device_address)
            {
                nwk.note_device_left_parent(indication.device_short_address, parent);
            }
        } else if matches!(
            action,
            TrustCenterAction::TransportNetworkKey { .. } | TrustCenterAction::None
        ) {
            if indication.status
                == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin
            {
                nwk.note_child_rejoined_elsewhere(&indication.device_address);
            }
            nwk.note_device_joined_through(
                indication.device_short_address,
                indication.device_address,
                parent,
            );
        }
    }
}

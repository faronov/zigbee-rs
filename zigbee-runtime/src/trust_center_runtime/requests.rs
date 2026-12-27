//! Device requests: Update Device, EZSP-derived keys, Request/Verify Key,
//! policy actions, remote Remove Device and link-key staging.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
    pub(super) fn require_initialized_network<M: MacDriver>(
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

    pub(super) async fn handle_update_device<M: MacDriver>(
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
        // A device that is being removed gets no network key for a Trust
        // Center rejoin: its removal goes to where it is now.
        if indication.status
            == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin
            && live_ref(&self.state, self.live)
                .and_then(|state| state.device(&indication.device_address))
                .is_some_and(|stored| stored.removal_pending)
        {
            log::warn!("[TC] Trust Center rejoin of a device being removed: refused");
            #[cfg(feature = "host-passthrough")]
            self.host_events.update_device(indication, false, false);
            if self.pending_delivery.is_some_and(|delivery| {
                delivery.kind == TrustCenterDeliveryKind::RemoveDevice
                    && delivery.address == indication.device_address
            }) {
                // Sent to the old parent: it does not remove it here.
                self.cancel_delivery();
            }
            self.stage_removal(
                device,
                indication.device_address,
                indication.source_address,
                indication.device_short_address,
            )?;
            let result = self.resume_removal(device, indication.device_address).await;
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
                if indication.status
                    == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin
                {
                    self.admit_associated_device(device, &device_address)?;
                } else {
                    self.upsert_table_device(device, &device_address, true)?;
                }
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
                if indication.status
                    == zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin
                {
                    // Its parent decrypted the Rejoin Request: the device
                    // holds the network key an admission still waits for.
                    self.complete_initial_network_key(indication.device_address)?;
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

    pub(super) async fn handle_request_key<M: MacDriver>(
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

    pub(super) async fn handle_verify_key<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        indication: ApsmeVerifyKeyIndication,
    ) -> Result<(), TrustCenterRuntimeError> {
        // The key a device has to prove is in its own record only. A proof
        // counts while the key is still to be sent (again), too: it shows
        // that the device has it.
        let replacement = live_ref(&self.state, self.live)
            .and_then(|state| state.device(&indication.source_address))
            .and_then(|stored| stored.pending_link_key.as_ref())
            .map(|pending| &pending.key);
        let action = match self
            .table
            .handle_verify_key(device.mac_mut(), replacement, indication)
        {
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

    pub(super) async fn execute_action<M: MacDriver>(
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
    pub(super) fn end_network_key_resends(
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

    pub(super) async fn send_remote_remove_device<M: MacDriver>(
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
            #[cfg(not(feature = "global-aps-counter"))]
            let start = stored.outgoing_frame_counter_limit;
            #[cfg(not(feature = "global-aps-counter"))]
            let end = reserve_end(start)?;
            stored.pending_link_key = Some(PendingTrustCenterLinkKey {
                key,
                #[cfg(not(feature = "global-aps-counter"))]
                outgoing_frame_counter: start,
                #[cfg(not(feature = "global-aps-counter"))]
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
                // R22 4.4.5.2.3: a request that is not granted is dropped.
                log::warn!(
                    "[TC] Rejected Request-Key from {:02X?}: another pair is served",
                    initiator_address
                );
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
    pub(super) fn expire_application_link_key<M: MacDriver>(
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

    pub(super) fn drop_application_link_key(&mut self) -> Result<(), TrustCenterRuntimeError> {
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
}

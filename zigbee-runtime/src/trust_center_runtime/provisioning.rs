//! Install codes, provisioned and restored link keys, application-key
//! policy, and pending-work queries.

use super::*;

impl<S: TrustCenterDeviceStore> TrustCenterRuntime<S> {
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
    pub(super) fn end_closed_install_codes_window<M: MacDriver>(
        &mut self,
        device: &ZigbeeDevice<M>,
    ) {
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
        self.upsert_table_device_typed(device, &address, false, false, child_type)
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
}

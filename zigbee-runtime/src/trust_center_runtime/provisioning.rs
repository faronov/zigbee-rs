//! Install codes, provisioned and restored link keys, application-key
//! policy, and pending-work queries.

use super::*;

/// The extended PAN ID of a database without a network
/// ([`TrustCenterRuntime::retire_database`]).
#[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
const NO_NETWORK: IeeeAddress = *b"no-netwk";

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

    /// Set a device's link key with its origin, verification state and
    /// location, in place of the one it has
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

    /// Fill in the devices of a backup the table does not have, `count` of
    /// them (at most [`MAX_RESTORED_TOGETHER`]), with one journal store: a
    /// store writes the whole table, and the radio hears little meanwhile.
    ///
    /// A device that is known stays as it is: with the same key it counts as
    /// taken and nothing is written, with another one it is refused
    /// ([`TrustCenterError::DeviceKeyDiffers`]: it joined since). Only a key
    /// the table does not know ([`TrustCenterDevice::link_key_known`], a
    /// device that rejoined before its key came) is filled in.
    ///
    /// `key` gives each key by its place, more than once; `None` skips it.
    /// `taken` is told what became of each: one that is refused does not keep
    /// the others out. An error is the store's: none of those `taken` was not
    /// told about counts as taken. The journal may still have them (it was
    /// written, only its check failed); a repeated call finds them then.
    ///
    /// [`TrustCenterDevice::link_key_known`]: zigbee_bdb::trust_center::TrustCenterDevice::link_key_known
    pub fn restore_link_keys<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        count: usize,
        key: impl Fn(usize) -> Option<LinkKeyRestore>,
        mut taken: impl FnMut(usize, Result<(), TrustCenterRuntimeError>),
    ) -> Result<(), TrustCenterRuntimeError> {
        self.require_initialized_network(device)?;
        let count = count.min(MAX_RESTORED_TOGETHER);
        let mut unstored = 0u64;
        for index in 0..count {
            let Some(new) = key(index) else { continue };
            let twice = (0..index)
                .filter_map(&key)
                .any(|earlier| earlier.address == new.address);
            let filled = if twice {
                Err(TrustCenterError::DuplicateDevice.into())
            } else {
                self.fill_in_unstored(device, &new)
            };
            match filled {
                Ok(true) => unstored |= 1 << index,
                Ok(false) => taken(index, Ok(())),
                Err(error) => taken(index, Err(error)),
            }
        }
        if unstored == 0 {
            return Ok(());
        }
        let unstored = |index: &usize| unstored & (1 << index) != 0;
        if let Err(error) = self.commit() {
            for key in (0..count).filter(unstored).filter_map(&key) {
                self.realign_after_failed_commit(device, &key.address);
            }
            return Err(error);
        }
        for index in (0..count).filter(unstored) {
            if let Some(key) = key(index) {
                // Only a private key can be there: its counters are not this
                // key's.
                device
                    .aps_mut()
                    .security_mut()
                    .remove_key(&key.address, ApsKeyType::TrustCenterLinkKey);
                taken(index, self.install_live_key(device, key.address));
            }
        }
        Ok(())
    }

    /// Take the newest incoming counters into the durable database, before
    /// its network ends: those of the live keys, or without them those of
    /// the replay journal, which the end of the network clears.
    /// [`Self::raise_incoming_floors`] reads them for the next network.
    ///
    /// Only for a network that is in NV. When it did not start yet, its
    /// database is still a replacement: it takes the place of the one before.
    #[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
    pub fn keep_incoming_floors<M: MacDriver, R: SecurityStateStore>(
        &mut self,
        device: &ZigbeeDevice<M>,
        replay_store: &mut R,
    ) -> Result<(), TrustCenterRuntimeError> {
        use crate::security_store::PersistentReplayCounter;
        use zigbee_aps::security::{ApsKeyOrigin, ApsReplayCounter, ApsReplayOrigin};
        if self.live {
            return self.checkpoint_live_counters(device);
        }
        let mut raised = false;
        if self.store.load_into(&mut self.state)? {
            let state = &mut self.state;
            replay_store.visit_replay_counters(&mut |replay| {
                if let PersistentReplayCounter::Aps(replay) = replay
                    && let ApsReplayOrigin::KeyPair {
                        partner,
                        key_type: ApsKeyType::TrustCenterLinkKey,
                    } = replay.origin
                    && let Some(stored) = state.device_mut(&partner)
                    // Received under this very key.
                    && replay
                        == ApsReplayCounter::from_verified(
                            ApsKeyOrigin::KeyPair {
                                partner,
                                key_type: ApsKeyType::TrustCenterLinkKey,
                            },
                            partner,
                            &stored.device.link_key,
                            replay.counter,
                        )
                    && (!stored.incoming_frame_counter_valid
                        || stored.incoming_frame_counter < replay.counter)
                {
                    stored.incoming_frame_counter = replay.counter;
                    stored.incoming_frame_counter_valid = true;
                    raised = true;
                }
            })?;
            raised |= self.store.holds_replacement()?;
        }
        let stored = if raised {
            self.store.store(&self.state)
        } else {
            Ok(())
        };
        self.state.reset([0; 8]);
        stored.map_err(Into::into)
    }

    /// Raise the incoming floors of `keys` (device, key, floor) to those the
    /// last network that ran had for the same device with the same key, also
    /// after a replacement that never became one. A device without a key gets
    /// the one derived from `hashed_root`, and is compared by that. The
    /// runtime is closed.
    #[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
    pub fn raise_incoming_floors<'k, M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        hashed_root: Option<zigbee_aps::security::AesKey>,
        keys: impl Iterator<
            Item = (
                IeeeAddress,
                Option<zigbee_aps::security::AesKey>,
                &'k mut Option<u32>,
            ),
        >,
    ) -> Result<(), TrustCenterRuntimeError> {
        if self.live {
            return Err(TrustCenterError::RequestNotPermitted.into());
        }
        let mut raised = Ok(());
        if self.store.load_last_run_into(&mut self.state)? {
            for (address, key, floor) in keys {
                let Some(stored) = self.state.device(&address) else {
                    continue;
                };
                if !stored.incoming_frame_counter_valid || !stored.device.link_key_known() {
                    continue;
                }
                let key = match (key, hashed_root) {
                    (Some(key), _) => key,
                    (None, Some(root)) => {
                        let Some(key) = zigbee_aps::security::derive_ezsp_hashed_link_key_with(
                            device.mac_mut(),
                            &root,
                            &address,
                        ) else {
                            raised = Err(TrustCenterRuntimeError::KeyDerivationFailed);
                            break;
                        };
                        key
                    }
                    (None, None) => continue,
                };
                if stored.device.link_key == key {
                    *floor = (*floor).max(Some(stored.incoming_frame_counter));
                }
            }
        }
        self.state.reset([0; 8]);
        raised
    }

    /// While no network is in NV: puts an empty database that names no
    /// network over the one found there, with the limit of the outgoing APS
    /// counter. That one belongs to a network that ended or never came to be.
    /// It stays readable for [`Self::raise_incoming_floors`].
    ///
    /// This firmware never takes such a database over. Firmware up to NCP
    /// 0.1.13 can, for a new network with the same extended PAN ID, and it
    /// reads the limit nowhere else.
    #[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
    pub fn retire_database<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        aps_limit: u32,
    ) -> Result<(), TrustCenterRuntimeError> {
        self.close(device);
        let found = self.store.load_into(&mut self.state)?;
        let known = if found {
            self.state.global_aps_limit()
        } else {
            0
        };
        let limit = aps_limit.max(known);
        let retired = if found {
            self.state.matches_network(&NO_NETWORK) && known == limit
        } else {
            limit == 0
        };
        let stored = if retired {
            Ok(())
        } else {
            self.state.reset(NO_NETWORK);
            self.state.set_global_aps_limit(limit);
            self.store.store_replacement(&self.state)
        };
        self.state.reset([0; 8]);
        stored.map_err(Into::into)
    }

    /// Write the database of a network that is about to be installed (an NCP
    /// restore), with one store: what `network` says and `count` devices, as
    /// many as the table holds. The runtime is closed, before and after:
    /// it takes the database over when it is initialized on that network,
    /// as after a restart. The caller stores the network's own record last.
    ///
    /// `key` is as for [`Self::restore_link_keys`]. `taken` is called for each
    /// key with whether the device's key is known, or why it was refused. A
    /// device without a key gets the one derived from the hashed root. With an
    /// error nothing was taken.
    #[cfg(all(feature = "ncp-capacity", feature = "global-aps-counter"))]
    pub fn install_database<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        network: InstalledNetwork,
        count: usize,
        key: impl Fn(usize) -> Option<LinkKeyRestore>,
        mut taken: impl FnMut(usize, Result<bool, TrustCenterRuntimeError>),
    ) -> Result<(), TrustCenterRuntimeError> {
        use zigbee_bdb::trust_center::{TrustCenterKeyAttributes, TrustCenterKeyOrigin};
        if self.live {
            return Err(TrustCenterError::RequestNotPermitted.into());
        }
        self.table.clear();
        self.state.reset(network.extended_pan_id);
        self.state
            .set_ezsp_hashed_link_key_root(network.hashed_root);
        self.state.set_global_aps_limit(network.aps_start);
        // The entries are made as on a running one. No network runs: nothing
        // else uses the state before it is closed again.
        self.live = true;
        let mut derived_all = true;
        for index in 0..count {
            let Some(mut new) = key(index) else { continue };
            if new.origin == TrustCenterKeyOrigin::Unknown && network.hashed_root.is_some() {
                let Some(derived) = self.derive_ezsp_link_key(device, &new.address) else {
                    derived_all = false;
                    break;
                };
                new.key = derived;
                new.origin = TrustCenterKeyOrigin::EzspHashed;
                new.attributes = TrustCenterKeyAttributes::Verified;
            }
            // The table was empty: a device it has was given before.
            let filled = if self.table.device(&new.address).is_some() {
                Err(TrustCenterError::DuplicateDevice.into())
            } else {
                self.fill_in_unstored(device, &new)
            };
            taken(
                index,
                filled.map(|_| new.origin != TrustCenterKeyOrigin::Unknown),
            );
        }
        let stored = if derived_all {
            self.store
                .store_replacement(&self.state)
                .map_err(Into::into)
        } else {
            Err(TrustCenterRuntimeError::KeyDerivationFailed)
        };
        self.live = false;
        self.state.reset([0; 8]);
        self.table.clear();
        stored
    }

    /// One key of [`Self::restore_link_keys`] in the table and the live
    /// state, not stored yet; `false` when there is nothing to store. A
    /// refused one leaves both as they were.
    fn fill_in_unstored<M: MacDriver>(
        &mut self,
        device: &mut ZigbeeDevice<M>,
        key: &LinkKeyRestore,
    ) -> Result<bool, TrustCenterRuntimeError> {
        let address = &key.address;
        let unknown = key.origin == zigbee_bdb::trust_center::TrustCenterKeyOrigin::Unknown;
        if let Some(known) = self.table.device(address) {
            if unknown || (known.link_key_known() && known.link_key == key.key) {
                return Ok(false);
            }
            if known.link_key_known() {
                return Err(TrustCenterError::DeviceKeyDiffers.into());
            }
            if live_ref(&self.state, self.live)
                .and_then(|state| state.device(address))
                .is_some_and(|stored| stored.removal_pending)
            {
                return Err(TrustCenterError::RequestNotPermitted.into());
            }
        }
        // A device restored without its key gets a private one (see
        // `TrustCenterKeyOrigin::Unknown`), never the caller's.
        let value = if unknown {
            private_unknown_key(device)?
        } else {
            key.key
        };
        // A child is where the restored child table has it.
        let location = key.location.or_else(|| {
            let nwk = device.aps().nwk();
            nwk.live_children()
                .find(|child| child.ieee_address == *address)
                .map(|child| (nwk.nib().ieee_address, child.network_address))
        });
        self.table
            .restore_link_key(*address, value, key.origin, key.attributes, location)?;
        let child_type = key
            .is_router
            .or_else(|| restored_child_type(device, address, location));
        if let Err(error) = self.upsert_unstored(device, address, false, false, child_type) {
            self.restore_policy_device_from_state(address)?;
            return Err(error);
        }
        if let Some(stored) = live_mut(&mut self.state, self.live)?.device_mut(address)
            && !unknown
        {
            stored.incoming_frame_counter = key.incoming_floor.unwrap_or(0);
            stored.incoming_frame_counter_valid = key.incoming_floor.is_some();
        }
        Ok(true)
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

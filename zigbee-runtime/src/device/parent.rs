//! Parent (router/coordinator) role: permit joining, Parent_annce, the
//! persisted child table and its pending removal/reassignment/departure
//! intents, beacons and MAC parent commands, Update-Device notification of
//! the Trust Center, child rejoin, and NWK command outcomes.

use crate::*;

/// Parent-only operational API, available only on a router/parent-role device.
///
/// These operations are meaningless on a leaf end device, so they live behind
/// the [`ParentRole`](crate::role::ParentRole) bound instead of being exposed
/// as success-shaped no-ops on every device. A router-role device can only be
/// constructed from a [`ParentMacDriver`](zigbee_mac::ParentMacDriver) backend
/// (see [`DeviceBuilder::build_router`](crate::builder::DeviceBuilder::build_router)),
/// so reaching this API already implies genuine parent capability.
impl<M: MacDriver, R: crate::role::ParentRole> ZigbeeDevice<M, R> {
    /// Open or close child joining through this coordinator/router.
    ///
    /// `0` closes immediately, `0xFF` is indefinite, and `1..=254` is a
    /// duration in seconds aged by [`tick`](Self::tick).
    pub async fn permit_joining(&mut self, duration: u8) -> Result<(), zigbee_nwk::NwkStatus> {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nlme_permit_joining(duration)
            .await
    }

    /// Schedule the R22 Parent Announce for this router/coordinator's
    /// end-device children.
    ///
    /// Starts `apsParentAnnounceTimer` (10 s + 0..=10 s jitter, R22
    /// §2.4.3.1.12). The child list is built when that timer expires, and the
    /// joined tick performs the broadcast; a table larger than one frame arms a
    /// fresh jittered timer before each additional message. Fired automatically
    /// by [`restore_child_table`](Self::restore_child_table), so a product
    /// normally does not call this — it exists for a product that rebuilds its
    /// child table by some other means.
    ///
    /// Only available on a parent role, so a leaf device cannot emit it.
    pub fn announce_parent(&mut self) {
        // `apsParentAnnounceTimer` lives in the ZDO layer's `router` build; a
        // non-routing build has no child table to announce, so this is a
        // structural no-op there rather than a link error.
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().schedule_parent_annce();
    }

    /// Broadcast the Parent Announce immediately, bypassing
    /// `apsParentAnnounceTimer`.
    ///
    /// The jittered [`announce_parent`](Self::announce_parent) is the normative
    /// path; this is the un-jittered escape hatch for lab binaries and
    /// deterministic tests. Only available on a parent role.
    pub async fn announce_parent_now(&mut self) -> Result<(), zigbee_zdo::ZdoError> {
        self.send_parent_annce_inner().await
    }

    /// Drain a bounded number of already-received MAC parent-management events
    /// (beacon requests, association requests, child data requests).
    ///
    /// Only available on a parent role. A structural no-op until the device is
    /// a joined, child-capable parent.
    ///
    /// Persistent callers must [`refresh_security_state`](Self::refresh_security_state)
    /// before servicing each batch and propagate any storage error without
    /// entering this method. A secured indirect transmission consumes a fresh
    /// reserved NWK counter at the actual poll, not just when it is queued.
    /// This store-free primitive cannot extend reservations; exhaustion and
    /// uncheckpointed key activation fail closed in NWK without dequeueing.
    pub async fn service_parent_commands(&mut self) -> ParentCommandStep {
        self.service_parent_commands_inner().await
    }

    /// Snapshot this router/coordinator's authenticated child table into a
    /// durable [`ChildTableStore`](crate::child_store::ChildTableStore).
    ///
    /// Only available on a parent role — a leaf device has no children to
    /// persist.
    pub fn save_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        self.save_child_table_inner(store)?;
        self.mark_child_table_persisted();
        Ok(())
    }

    /// Replace the durable child table with an empty snapshot.
    ///
    /// A product must call this before recommissioning after Leave or factory
    /// reset. Extended-PAN-ID binding alone cannot distinguish two separate
    /// memberships in the same network, so retaining the old snapshot could
    /// re-admit former children and answer their orphan notifications with
    /// stale short addresses.
    pub fn clear_persisted_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().cancel_parent_annce();
        self.bdb.zdo_mut().nwk_mut().clear_child_table();
        store.store(&child_store::PersistentChildTable::default())?;
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_updates.clear();
        state.persisted_child_fingerprint = 0;
        state.child_table_persisted = true;
        state.pending_child_removal = false;
        state.delivered_child_leave = None;
        state.pending_child_reassignment = None;
        state.child_reassignment_pending = false;
        state.delivered_child_reassignment = None;
        state.pending_child_departure = None;
        state.child_departure_pending = false;
        state.child_departure_local_queued = false;
        state.child_departure_remote_submitted = None;
        state.pending_child_leave_cascade = None;
        state.child_leave_cascade_pending = false;
        Ok(())
    }

    /// Restore the authenticated child table from durable persistence.
    ///
    /// Only available on a parent role.
    pub fn restore_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, child_store::ChildStoreError> {
        self.restore_child_table_inner(store)
    }

    /// Whether a durable child Remove-Device transaction still needs service.
    pub fn child_removal_pending(&self) -> bool {
        R::parent_state(&self.role_state).pending_child_removal
    }

    /// Whether a durable child departure transaction still needs service.
    pub fn child_departure_pending(&self) -> bool {
        R::parent_state(&self.role_state).child_departure_pending
    }

    /// Durably accept a Trust Center Remove-Device command for one current
    /// child before attempting the NWK Leave transaction.
    ///
    /// Returns `Ok(true)` when a new transaction was staged and `Ok(false)`
    /// for an idempotent replay or a child that is no longer owned here.
    pub fn stage_child_removal<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        child_address: &IeeeAddress,
    ) -> Result<bool, child_store::ChildStoreError> {
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(child_address)
            .is_none()
        {
            return Ok(false);
        }
        let previous = store.load()?;
        let mut table = self.capture_child_table(previous.as_ref())?;
        if let Some(reassignment) = table.pending_reassignment()
            && reassignment.ieee_address == *child_address
        {
            self.bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .cancel_pending_indirect_kind(
                    ShortAddress(reassignment.short_address),
                    zigbee_nwk::IndirectFrameKind::RejoinResponse,
                )
                .map_err(|_| child_store::ChildStoreError::Hardware)?;
        }
        let staged = table.stage_removal(child_address)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        R::parent_state_mut(&mut self.role_state).pending_child_removal =
            table.pending_removal().is_some();
        if staged {
            R::parent_state_mut(&mut self.role_state).delivered_child_leave = None;
            R::parent_state_mut(&mut self.role_state).delivered_child_reassignment = None;
        }
        R::parent_state_mut(&mut self.role_state).child_reassignment_pending =
            table.pending_reassignment().is_some();
        Ok(staged)
    }

    /// Commit the child-address conflict intent selected by the receive path
    /// before any unsolicited Rejoin Response is allowed onto the wire.
    pub fn stage_pending_child_reassignment<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(pending) = R::parent_state(&self.role_state).pending_child_reassignment else {
            return Ok(false);
        };
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&pending.child_address)
            != Some(pending.old_short_address)
        {
            R::parent_state_mut(&mut self.role_state).pending_child_reassignment = None;
            return Ok(false);
        }
        let previous = store.load()?;
        let mut table = self.capture_child_table(previous.as_ref())?;
        let staged =
            table.stage_reassignment(&pending.child_address, pending.new_short_address.0)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_reassignment = None;
        state.child_reassignment_pending = table.pending_reassignment().is_some();
        if staged {
            state.delivered_child_reassignment = None;
        }
        Ok(staged)
    }

    /// Service one durable child-address conflict transaction.
    ///
    /// The child journal already contains the old and replacement addresses,
    /// so a reboot can retry the same unsolicited Rejoin Response without
    /// selecting a different address.
    pub async fn service_pending_child_reassignment<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildReassignmentOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_reassignment_pending {
            return Ok(child_store::ChildReassignmentOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_reassignment_pending = false;
            state.delivered_child_reassignment = None;
            return Ok(child_store::ChildReassignmentOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_reassignment().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_reassignment_pending = false;
            state.delivered_child_reassignment = None;
            return Ok(child_store::ChildReassignmentOutcome::None);
        };
        let Some(new_short_address) = pending.reassignment_address else {
            return Err(child_store::ChildStoreError::Corrupt);
        };
        let old_short_address = ShortAddress(pending.short_address);
        let new_short_address = ShortAddress(new_short_address);

        let delivered_indirect = R::parent_state(&self.role_state).delivered_child_reassignment
            == Some(old_short_address);
        let nwk = self.bdb.zdo().nwk();
        let current = nwk.known_child_by_ieee(&pending.ieee_address);
        let taken = nwk
            .neighbor_table()
            .find_by_short(new_short_address)
            .is_some();
        if current != Some(new_short_address) && (current != Some(old_short_address) || taken) {
            return self.withdraw_child_reassignment(store, &mut table, &pending);
        }
        if !delivered_indirect
            && self.bdb.zdo().nwk().has_pending_indirect_kind(
                old_short_address,
                zigbee_nwk::IndirectFrameKind::RejoinResponse,
            )
        {
            return Ok(child_store::ChildReassignmentOutcome::Pending {
                child_address: pending.ieee_address,
                old_short_address: old_short_address.0,
                new_short_address: new_short_address.0,
            });
        }
        let delivery = if delivered_indirect {
            zigbee_nwk::RejoinResponseDelivery::Indirect
        } else {
            match self
                .bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .send_rejoin_response(
                    old_short_address,
                    pending.ieee_address,
                    new_short_address,
                    0x00,
                    true,
                    pending.rx_on_when_idle,
                )
                .await
            {
                Ok(zigbee_nwk::RejoinResponseDelivery::Indirect) => {
                    return Ok(child_store::ChildReassignmentOutcome::Pending {
                        child_address: pending.ieee_address,
                        old_short_address: old_short_address.0,
                        new_short_address: new_short_address.0,
                    });
                }
                Ok(delivery) => delivery,
                // Sent four times by the MAC. Another attempt at every step
                // would go on for as long as the child does not answer.
                Err(_) if pending.rx_on_when_idle => {
                    return self.withdraw_child_reassignment(store, &mut table, &pending);
                }
                Err(error) => {
                    return Ok(child_store::ChildReassignmentOutcome::Retry {
                        child_address: pending.ieee_address,
                        old_short_address: old_short_address.0,
                        new_short_address: new_short_address.0,
                        error,
                    });
                }
            }
        };

        {
            let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
            if nwk.known_child_by_ieee(&pending.ieee_address) != Some(new_short_address)
                && !nwk.reassign_child_address(
                    old_short_address,
                    new_short_address,
                    pending.ieee_address,
                )
            {
                return self.withdraw_child_reassignment(store, &mut table, &pending);
            }
        }
        table.complete_reassignment(&pending.ieee_address)?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_reassignment_pending = table.pending_reassignment().is_some();
        state.delivered_child_reassignment = None;
        Ok(child_store::ChildReassignmentOutcome::Completed {
            child_address: pending.ieee_address,
            old_short_address: old_short_address.0,
            new_short_address: new_short_address.0,
            delivery,
        })
    }

    /// End a reassignment that cannot be carried out: the child keeps its
    /// address. A conflict that remains is reported, and staged, again.
    fn withdraw_child_reassignment<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        table: &mut child_store::PersistentChildTable,
        child: &child_store::PersistentChild,
    ) -> Result<child_store::ChildReassignmentOutcome, child_store::ChildStoreError> {
        log::warn!(
            "[Runtime] Address change of child 0x{:04X} withdrawn",
            child.short_address
        );
        table.withdraw_reassignment(&child.ieee_address);
        store.store(table)?;
        let short = ShortAddress(child.short_address);
        let nwk = self.bdb.zdo_mut().nwk_mut();
        // One that rejoins waits there for the answer.
        if nwk.known_child_by_ieee(&child.ieee_address) == Some(short) {
            let _ = nwk.cancel_indirect_rejoin_response(short);
        }
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_reassignment_pending = table.pending_reassignment().is_some();
        state.delivered_child_reassignment = None;
        Ok(child_store::ChildReassignmentOutcome::None)
    }

    /// Commit an authenticated child Leave as a durable DeviceLeft
    /// notification intent before releasing the incoming NWK replay.
    pub fn stage_pending_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(pending) = R::parent_state(&self.role_state).pending_child_departure else {
            return Ok(false);
        };
        let previous = store.load()?;
        let departed = previous
            .as_ref()
            .and_then(|table| table.child(&pending.child_address))
            .copied()
            .unwrap_or(child_store::PersistentChild {
                ieee_address: pending.child_address,
                short_address: pending.short_address.0,
                rx_on_when_idle: false,
                security_capable: true,
                is_router: false,
                end_device_timeout: child_store::DEFAULT_END_DEVICE_TIMEOUT,
                removal_pending: false,
                removal_attempts: 0,
                reassignment_address: None,
                departure_pending: false,
            });
        let mut table = self.capture_child_table(previous.as_ref())?;
        let staged = table.stage_departure(departed)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let previous_departure = previous
            .as_ref()
            .and_then(|table| table.pending_departure());
        let preserve_submission = previous_departure.is_some_and(|old| {
            table.pending_departure().is_some_and(|current| {
                old.ieee_address == current.ieee_address
                    && old.short_address == current.short_address
            })
        });
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_departure = None;
        state.child_departure_pending = table.pending_departure().is_some();
        if !preserve_submission {
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
        }
        Ok(staged)
    }

    /// Notify the Trust Center of one durably recorded child departure.
    ///
    /// The composition root must complete the incoming lifecycle replay barrier
    /// and retire the child's replay domains before calling this store-only API.
    /// Remote completion records successful local submission, not TC receipt.
    /// A failed completion write retains a volatile marker so retries within
    /// this boot only repeat the journal write; reboot may repeat submission.
    pub async fn service_pending_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildDepartureOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_departure_pending {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_departure().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        };

        // A new local membership supersedes an unsent departure. Persist the
        // current child instead of notifying the TC about its old incarnation.
        // It is not in the snapshot before it is authenticated: wait for that,
        // or for its end, without storing the same table at every step.
        let nwk = self.bdb.zdo().nwk();
        if nwk.known_child_by_ieee(&pending.ieee_address).is_some() {
            if !nwk.child_is_authorized(&pending.ieee_address) {
                return Ok(child_store::ChildDepartureOutcome::None);
            }
            table = self.capture_child_table(Some(&table))?;
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = table.pending_departure().is_some();
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        }

        if R::parent_state(&self.role_state).child_departure_local_queued {
            #[cfg(feature = "router")]
            let local_indication_pending = self.pending_security_indication.is_some();
            #[cfg(not(feature = "router"))]
            let local_indication_pending = false;
            if local_indication_pending {
                return Ok(child_store::ChildDepartureOutcome::PendingLocal {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                });
            }
            #[cfg(feature = "router")]
            {
                return match self.queue_local_update_device(
                    pending.ieee_address,
                    ShortAddress(pending.short_address),
                    zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                ) {
                    Ok(()) => Ok(child_store::ChildDepartureOutcome::PendingLocal {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                    }),
                    Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                        error,
                    }),
                };
            }
            #[cfg(not(feature = "router"))]
            {
                return Ok(child_store::ChildDepartureOutcome::Retry {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                    error: zigbee_aps::ApsStatus::InvalidParameter,
                });
            }
        }

        if R::parent_state(&self.role_state).child_departure_remote_submitted
            == Some(pending.ieee_address)
        {
            table.complete_departure(&pending.ieee_address)?;
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = table.pending_departure().is_some();
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::Completed {
                child_address: pending.ieee_address,
                short_address: pending.short_address,
            });
        }

        match self.trust_center_mode() {
            TrustCenterMode::Distributed => {
                table.complete_departure(&pending.ieee_address)?;
                store.store(&table)?;
                self.mark_child_table_persisted();
                let state = R::parent_state_mut(&mut self.role_state);
                state.child_departure_pending = table.pending_departure().is_some();
                state.child_departure_remote_submitted = None;
                Ok(child_store::ChildDepartureOutcome::Completed {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                })
            }
            TrustCenterMode::Unknown => Ok(child_store::ChildDepartureOutcome::Retry {
                child_address: pending.ieee_address,
                short_address: pending.short_address,
                error: zigbee_aps::ApsStatus::InvalidParameter,
            }),
            TrustCenterMode::Centralized if self.bdb.zdo().aps().is_trust_center() => {
                #[cfg(feature = "router")]
                {
                    match self.queue_local_update_device(
                        pending.ieee_address,
                        ShortAddress(pending.short_address),
                        zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                    ) {
                        Ok(()) => {
                            let state = R::parent_state_mut(&mut self.role_state);
                            state.child_departure_local_queued = true;
                            state.child_departure_remote_submitted = None;
                            Ok(child_store::ChildDepartureOutcome::PendingLocal {
                                child_address: pending.ieee_address,
                                short_address: pending.short_address,
                            })
                        }
                        Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                            child_address: pending.ieee_address,
                            short_address: pending.short_address,
                            error,
                        }),
                    }
                }
                #[cfg(not(feature = "router"))]
                {
                    Ok(child_store::ChildDepartureOutcome::Retry {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                        error: zigbee_aps::ApsStatus::InvalidParameter,
                    })
                }
            }
            TrustCenterMode::Centralized => match self
                .bdb
                .zdo_mut()
                .aps_mut()
                .send_update_device(
                    &pending.ieee_address,
                    ShortAddress(pending.short_address),
                    zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                )
                .await
            {
                Ok(()) => {
                    R::parent_state_mut(&mut self.role_state).child_departure_remote_submitted =
                        Some(pending.ieee_address);
                    table.complete_departure(&pending.ieee_address)?;
                    store.store(&table)?;
                    self.mark_child_table_persisted();
                    let state = R::parent_state_mut(&mut self.role_state);
                    state.child_departure_pending = table.pending_departure().is_some();
                    state.child_departure_remote_submitted = None;
                    Ok(child_store::ChildDepartureOutcome::Completed {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                    })
                }
                Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                    error,
                }),
            },
        }
    }

    /// Remove one local Trust Center child-departure record only after the
    /// composition root has durably applied its DeviceLeft indication and
    /// completed any deferred security replay/ACK persistence.
    pub fn complete_local_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        child_address: &IeeeAddress,
    ) -> Result<bool, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_departure_local_queued {
            return Ok(false);
        }
        #[cfg(feature = "router")]
        if self.pending_security_indication.is_some() {
            return Err(child_store::ChildStoreError::Corrupt);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(false);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_departure().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(false);
        };
        if pending.ieee_address != *child_address {
            return Err(child_store::ChildStoreError::Corrupt);
        }
        table.complete_departure(child_address)?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_departure_pending = table.pending_departure().is_some();
        state.child_departure_local_queued = false;
        state.child_departure_remote_submitted = None;
        Ok(true)
    }

    /// Commit a parent-directed remove-children Leave before transmitting any
    /// child Leave requests.
    pub fn stage_pending_child_leave_cascade<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(rejoin) = R::parent_state(&self.role_state).pending_child_leave_cascade else {
            return Ok(false);
        };
        let pending_departure = R::parent_state(&self.role_state).pending_child_departure;
        let previous = store.load()?;
        let previous_departure = previous
            .as_ref()
            .and_then(child_store::PersistentChildTable::pending_departure)
            .map(|child| child.ieee_address);
        let mut table = self.capture_child_table(previous.as_ref())?;
        let departure_staged = if let Some(pending) = pending_departure {
            let departed = previous
                .as_ref()
                .and_then(|snapshot| snapshot.child(&pending.child_address))
                .copied()
                .unwrap_or(child_store::PersistentChild {
                    ieee_address: pending.child_address,
                    short_address: pending.short_address.0,
                    rx_on_when_idle: false,
                    security_capable: true,
                    is_router: false,
                    end_device_timeout: child_store::DEFAULT_END_DEVICE_TIMEOUT,
                    removal_pending: false,
                    removal_attempts: 0,
                    reassignment_address: None,
                    departure_pending: false,
                });
            table.stage_departure(departed)?
        } else {
            false
        };
        let cascade_staged = table.stage_leave_cascade(rejoin)?;
        let staged = departure_staged || cascade_staged;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let current_departure = table.pending_departure().map(|child| child.ieee_address);
        let preserve_departure_delivery =
            previous_departure.is_some() && previous_departure == current_departure;
        {
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_leave_cascade = None;
            state.child_leave_cascade_pending = table.leave_cascade_pending();
            state.pending_child_removal = table.pending_removal().is_some();
            state.delivered_child_leave = None;
            state.pending_child_reassignment = None;
            state.child_reassignment_pending = table.pending_reassignment().is_some();
            state.delivered_child_reassignment = None;
            state.pending_child_departure = None;
            state.child_departure_pending = current_departure.is_some();
            if !preserve_departure_delivery {
                state.child_departure_local_queued = false;
                state.child_departure_remote_submitted = None;
            }
        }
        Ok(staged)
    }

    /// Service one bounded child Leave/eviction pass for a durable
    /// remove-children cascade.
    pub async fn service_pending_child_leave_cascade<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildLeaveCascadeOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_leave_cascade_pending {
            return Ok(child_store::ChildLeaveCascadeOutcome::None);
        }
        let _ = self.service_pending_child_removal(store).await?;
        let _ = self.service_pending_child_departure(store).await?;
        let Some(mut table) = store.load()? else {
            return Err(child_store::ChildStoreError::Corrupt);
        };
        if !table.leave_cascade_pending() {
            R::parent_state_mut(&mut self.role_state).child_leave_cascade_pending = false;
            return Ok(child_store::ChildLeaveCascadeOutcome::None);
        }
        if !table.is_empty() {
            return Ok(child_store::ChildLeaveCascadeOutcome::Progress);
        }
        let rejoin = table.leave_cascade_rejoin();
        table.complete_leave_cascade()?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_leave_cascade_pending = false;
        state.pending_child_removal = false;
        Ok(child_store::ChildLeaveCascadeOutcome::Completed { rejoin })
    }

    /// End a removal: evict the child if it is still one, and store that. One
    /// that never took its Leave gets it when it polls again.
    #[inline(never)]
    fn complete_child_removal<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        table: &mut child_store::PersistentChildTable,
        child_address: &IeeeAddress,
        short_address: ShortAddress,
        attempts: u8,
        delivered: bool,
    ) -> Result<child_store::ChildRemovalOutcome, child_store::ChildStoreError> {
        let nwk = self.bdb.zdo_mut().nwk_mut();
        nwk.remove_child_by_ieee(child_address);
        if !delivered {
            nwk.note_undelivered_removal(short_address);
        }
        if table.leave_cascade_pending() && self.trust_center_mode() == TrustCenterMode::Centralized
        {
            table.complete_removal_with_departure(child_address)?;
        } else {
            table.complete_removal(child_address)?;
        }
        store.store(table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_removal = table.pending_removal().is_some();
        state.delivered_child_leave = None;
        state.child_departure_pending = table.pending_departure().is_some();
        Ok(child_store::ChildRemovalOutcome::Completed {
            child_address: *child_address,
            short_address: short_address.0,
            attempts,
            delivered,
        })
    }

    /// Service at most one durable parent-side Remove-Device transaction.
    ///
    /// The NWK Leave request is protected by the active network key. Failed
    /// transmissions are committed and retried across reboots; after a bounded
    /// number of attempts the already-revoked child is evicted locally anyway.
    pub async fn service_pending_child_removal<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildRemovalOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).pending_child_removal {
            return Ok(child_store::ChildRemovalOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            R::parent_state_mut(&mut self.role_state).pending_child_removal = false;
            return Ok(child_store::ChildRemovalOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_removal().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_removal = false;
            state.delivered_child_leave = None;
            return Ok(child_store::ChildRemovalOutcome::None);
        };
        let child_address = pending.ieee_address;
        let live_short = self.bdb.zdo().nwk().known_child_by_ieee(&child_address);
        let Some(short_address) = live_short else {
            let state = R::parent_state_mut(&mut self.role_state);
            let delivered = state.delivered_child_leave == Some(child_address);
            let outcome = self.complete_child_removal(
                store,
                &mut table,
                &child_address,
                ShortAddress(pending.short_address),
                pending.removal_attempts,
                delivered,
            )?;
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_reassignment_pending = table.pending_reassignment().is_some();
            state.delivered_child_reassignment = None;
            return Ok(outcome);
        };

        if self
            .bdb
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(short_address)
        {
            return Ok(child_store::ChildRemovalOutcome::Pending {
                child_address,
                short_address: short_address.0,
                attempts: pending.removal_attempts,
            });
        }

        if pending.removal_attempts >= child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
            return self.complete_child_removal(
                store,
                &mut table,
                &child_address,
                short_address,
                pending.removal_attempts,
                false,
            );
        }

        let delivery = self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .send_leave_request(short_address, false, false)
            .await;
        let error = match delivery {
            Ok(zigbee_nwk::LeaveRequestDelivery::Direct) => {
                return self.complete_child_removal(
                    store,
                    &mut table,
                    &child_address,
                    short_address,
                    pending.removal_attempts.saturating_add(1),
                    true,
                );
            }
            Ok(zigbee_nwk::LeaveRequestDelivery::Indirect) => None,
            Err(error) => Some(error),
        };
        let attempts = table.record_removal_failure(&child_address)?;
        if error.is_some() && attempts >= child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
            return self.complete_child_removal(
                store,
                &mut table,
                &child_address,
                short_address,
                attempts,
                false,
            );
        }
        store.store(&table)?;
        self.mark_child_table_persisted();
        R::parent_state_mut(&mut self.role_state).pending_child_removal = true;
        let short_address = short_address.0;
        Ok(match error {
            None => child_store::ChildRemovalOutcome::Pending {
                child_address,
                short_address,
                attempts,
            },
            Some(error) => child_store::ChildRemovalOutcome::Retry {
                child_address,
                short_address,
                attempts,
                error,
            },
        })
    }

    /// Whether the live child table differs from the last snapshot committed
    /// to durable storage.
    ///
    /// Mirrors [`state_dirty`](Self::state_dirty) for the child table: a
    /// product checks it after `tick`/`process_incoming` and calls
    /// [`save_child_table_if_dirty`](Self::save_child_table_if_dirty). It
    /// becomes true on any change to the persisted fields — admission,
    /// authorization, rejoin with a new short address, End Device Timeout
    /// aging, leave, Parent Announce reconciliation or a restore — because it
    /// compares a fingerprint of the whole table rather than relying on each
    /// mutation site remembering to flag itself.
    pub fn child_table_dirty(&self) -> bool {
        let state = R::parent_state(&self.role_state);
        !state.child_table_persisted
            || state.persisted_child_fingerprint != self.bdb.zdo().nwk().child_table_fingerprint()
    }

    /// Persist the child table only when it actually changed.
    ///
    /// Returns `Ok(true)` when a snapshot was written, `Ok(false)` when the
    /// stored table was already current. This is the call a router product
    /// puts in its event loop: flash is only written on a real child lifecycle
    /// transition, never on every tick.
    pub fn save_child_table_if_dirty<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        if !self.child_table_dirty() {
            return Ok(false);
        }
        self.save_child_table_inner(store)?;
        self.mark_child_table_persisted();
        Ok(true)
    }

    /// Restore a distributed-security PAN formed by this router.
    #[cfg(any(feature = "router", test))]
    pub(crate) fn restore_distributed_network_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router
            || !state.is_distributed_network_owner()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        state.global_counter_limit = global_limit;
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = [0xFF; 8];
        aps.aib_mut().aps_designated_coordinator = false;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Record that the live child table is now the committed snapshot.
    fn mark_child_table_persisted(&mut self) {
        let fingerprint = self.bdb.zdo().nwk().child_table_fingerprint();
        let state = R::parent_state_mut(&mut self.role_state);
        state.persisted_child_fingerprint = fingerprint;
        state.child_table_persisted = true;
    }
}

/// Test-only accessors for the parent runtime state, so parent tests reach the
/// role-specific [`ParentState`](crate::role::ParentState) through the
/// [`ParentRole`](crate::role::ParentRole) accessors rather than a common
/// field (which no longer exists on a leaf/relay device).
#[cfg(all(test, feature = "router", not(feature = "global-aps-counter")))]
impl<M: MacDriver, R: crate::role::ParentRole> ZigbeeDevice<M, R> {
    /// Whether a R22 Parent Announce is currently scheduled
    /// (`apsParentAnnounceTimer` running).
    pub(crate) fn parent_annce_due(&self) -> bool {
        self.bdb.zdo().parent_annce_timer_secs() != 0
    }

    /// Schedule / cancel the Parent Announce (mirrors a post-restore state).
    pub(crate) fn set_parent_annce_due(&mut self, due: bool) {
        if due {
            self.bdb.zdo_mut().schedule_parent_annce();
        } else {
            self.bdb.zdo_mut().cancel_parent_annce();
        }
    }

    /// Number of queued deferred Trust Center Update-Device notifications.
    pub(crate) fn pending_child_update_count(&self) -> usize {
        R::parent_state(&self.role_state)
            .pending_child_updates
            .len()
    }
}

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Snapshot this router/coordinator's authenticated child table into a
    /// durable [`ChildTableStore`](crate::child_store::ChildTableStore).
    ///
    /// Persists every authenticated child (identity, short address,
    /// capability/configuration and accepted End Device Timeout enumeration)
    /// so a reboot can restore live child state before Parent Announce. An end
    /// device or non-routing build has no children and stores an empty table.
    ///
    /// This store is independent of the security journal: it never reads or
    /// writes NWK/APS frame counters, so persisting the child table can never
    /// disturb the crash-safe counter reservation.
    ///
    /// This is the private implementation. The public
    /// [`save_child_table`](Self::save_child_table) lives behind
    /// [`ParentRole`](crate::role::ParentRole) so a leaf device never exposes
    /// child-table persistence.
    fn capture_child_table(
        &mut self,
        previous: Option<&child_store::PersistentChildTable>,
    ) -> Result<child_store::PersistentChildTable, child_store::ChildStoreError> {
        use zigbee_nwk::neighbor::{NeighborDeviceType, Relationship};

        // The snapshot is bound to the network these children belong to, so a
        // later restore can reject a table left over from a previous network.
        let nwk = self.bdb.zdo().nwk();
        let extended_pan_id = nwk.nib().extended_pan_id;
        let mut table = child_store::PersistentChildTable::new(extended_pan_id);
        for entry in nwk.neighbor_table().iter() {
            if entry.relationship != Relationship::Child {
                continue;
            }
            let pending = previous
                .filter(|snapshot| snapshot.matches_network(&extended_pan_id))
                .and_then(|snapshot| snapshot.child(&entry.ieee_address))
                .filter(|child| !child.departure_pending);
            // A child past its End Device Timeout is not re-persisted as
            // live even before the aging pass evicts it (that pass still
            // reports it to the host). A child with a durable removal or
            // address-reassignment transaction keeps its record: that
            // transaction owns its eviction.
            let transaction = pending
                .is_some_and(|child| child.removal_pending || child.reassignment_address.is_some());
            if !nwk.child_is_live(entry) && !transaction {
                continue;
            }
            let child = child_store::PersistentChild {
                ieee_address: entry.ieee_address,
                short_address: entry.network_address.0,
                rx_on_when_idle: entry.rx_on_when_idle,
                security_capable: entry.security_capable,
                is_router: entry.device_type == NeighborDeviceType::Router,
                end_device_timeout: entry.end_device_timeout,
                removal_pending: pending.is_some_and(|child| child.removal_pending),
                removal_attempts: pending.map_or(0, |child| child.removal_attempts),
                // Only from the address it was staged for, and only to a free
                // one: no snapshot would be valid any more.
                reassignment_address: pending
                    .filter(|child| child.short_address == entry.network_address.0)
                    .and_then(|child| child.reassignment_address)
                    .filter(|new| {
                        let new = ShortAddress(*new);
                        nwk.neighbor_table().find_by_short(new).is_none()
                    }),
                departure_pending: pending.is_some_and(|child| child.departure_pending),
            };
            if table.push(child).is_err() {
                // The neighbour table cannot hold more children than the
                // persisted table, so this is unreachable, but never silently
                // drop children — report the overflow.
                return Err(child_store::ChildStoreError::Full);
            }
        }
        if let Some(previous) =
            previous.filter(|snapshot| snapshot.matches_network(&extended_pan_id))
        {
            for departed in previous.pending_departures() {
                if table.child(&departed.ieee_address).is_none() {
                    table.push(*departed)?;
                }
            }
            if previous.leave_cascade_pending() {
                table.stage_leave_cascade(previous.leave_cascade_rejoin())?;
            }
            // A child that keeps its address must not be told another one.
            for child in previous.children() {
                if child.reassignment_address.is_some()
                    && table.child(&child.ieee_address).is_some_and(|now| {
                        now.short_address == child.short_address
                            && now.reassignment_address.is_none()
                    })
                {
                    let _ = self
                        .bdb
                        .zdo_mut()
                        .nwk_mut()
                        .cancel_indirect_rejoin_response(ShortAddress(child.short_address));
                }
            }
        }
        Ok(table)
    }

    fn save_child_table_inner<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        let previous = store.load()?;
        let table = self.capture_child_table(previous.as_ref())?;
        store.store(&table)
    }

    /// Restore the authenticated child table from durable persistence.
    ///
    /// Must run **before** Parent Announce so the announced child list is
    /// authoritative. Re-installs each persisted child as an authenticated
    /// neighbour and re-arms an end-device child's End Device Timeout deadline
    /// to a fresh full window. Returns the number of children restored (`0` if
    /// nothing was persisted or this is not a routing device).
    ///
    /// A corrupt or unreadable store is surfaced as an error rather than
    /// silently treated as "no children", so a caller can distinguish "no
    /// child table yet" (`Ok(0)`) from a real persistence fault.
    ///
    /// This is the private implementation. The public
    /// [`restore_child_table`](Self::restore_child_table) lives behind
    /// [`ParentRole`](crate::role::ParentRole).
    fn restore_child_table_inner<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, child_store::ChildStoreError>
    where
        R: crate::role::ParentRole,
    {
        let Some(table) = store.load()? else {
            return Ok(0);
        };
        table.validate()?;
        if !self.bdb.zdo().nwk().can_route() {
            return Ok(0);
        }
        // A persisted table only describes children of the network it was
        // taken on. Restoring it onto a different (or not yet known) network
        // would install neighbours that are not this device's children, and
        // could then answer an orphan notification for a stranger, so a
        // mismatch is an explicit error rather than a silent partial restore.
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            log::warn!("[Runtime] Persisted child table belongs to another network — discarded");
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let mut restored = 0;
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        for child in table.children() {
            if child.departure_pending {
                continue;
            }
            if nwk.restore_child(
                child.ieee_address,
                ShortAddress(child.short_address),
                child.rx_on_when_idle,
                child.security_capable,
                child.is_router,
                child.end_device_timeout,
            ) {
                restored += 1;
            }
        }
        R::parent_state_mut(&mut self.role_state).pending_child_removal =
            table.pending_removal().is_some();
        R::parent_state_mut(&mut self.role_state).pending_child_reassignment = None;
        R::parent_state_mut(&mut self.role_state).child_reassignment_pending =
            table.pending_reassignment().is_some();
        R::parent_state_mut(&mut self.role_state).delivered_child_reassignment = None;
        R::parent_state_mut(&mut self.role_state).pending_child_departure = None;
        R::parent_state_mut(&mut self.role_state).child_departure_pending =
            table.pending_departure().is_some();
        R::parent_state_mut(&mut self.role_state).child_departure_local_queued = false;
        R::parent_state_mut(&mut self.role_state).child_departure_remote_submitted = None;
        R::parent_state_mut(&mut self.role_state).pending_child_leave_cascade = None;
        R::parent_state_mut(&mut self.role_state).child_leave_cascade_pending =
            table.leave_cascade_pending();
        // R22 §2.4.3.1.12 generating conditions: the device has rebooted and
        // is a joined, authenticated router/coordinator. Schedule the jittered
        // `apsParentAnnounceTimer` rather than announcing now; the child list
        // is built when it expires, so a child that (re)joins during the delay
        // is announced too. Scheduled even when nothing was restored, because
        // an empty constructed message is discarded at expiry anyway and a
        // child re-admitted meanwhile must still be reconciled.
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().schedule_parent_annce();
        // What is now live is exactly what is stored, so the table is not
        // dirty until something changes it.
        self.mark_child_table_persisted();
        log::info!("[Runtime] Restored {restored} children from durable child table");
        Ok(restored)
    }

    /// Broadcast a R22 Parent Announce for this router/coordinator's
    /// end-device children immediately, bypassing `apsParentAnnounceTimer`.
    ///
    /// Private implementation of the un-jittered transmit. Bounded on
    /// [`ParentRole`](crate::role::ParentRole), so a leaf device never links
    /// it.
    async fn send_parent_annce_inner(&mut self) -> Result<(), zigbee_zdo::ZdoError>
    where
        R: crate::role::ParentRole,
    {
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().cancel_parent_annce();
        self.bdb.zdo_mut().send_parent_annce().await
    }

    /// Age `apsParentAnnounceTimer` and broadcast one message when it expires.
    ///
    /// Dispatched from the joined tick only for a
    /// [`Router`](crate::role::Router) role (see
    /// [`DeviceRole::run_role_nwk_maintenance`](crate::role::DeviceRole::run_role_nwk_maintenance)),
    /// so a non-parent role never links the Parent Announce transmit code.
    ///
    /// The timer only advances once the network is actually up, so the R22
    /// "joined and authenticated" precondition holds at expiry rather than the
    /// announcement firing into a network this device has not rejoined yet.
    #[cfg(feature = "router")]
    pub(crate) async fn service_due_parent_annce(&mut self, elapsed_secs: u16)
    where
        R: crate::role::ParentRole,
    {
        if !self.is_joined() || !self.bdb.zdo().nwk().can_route() {
            return;
        }
        if !self.bdb.zdo_mut().tick_parent_annce_timer(elapsed_secs) {
            return;
        }
        if let Err(error) = self.bdb.zdo_mut().send_due_parent_annce().await {
            // Re-arm so a later tick retries once the path is up; the pending
            // per-child flags are untouched by a failed transmit.
            self.bdb.zdo_mut().schedule_parent_annce();
            log::warn!("[Runtime] Parent_annce send failed: {:?}", error);
        }
    }

    // ── MAC proxy ───────────────────────────────────────────

    pub(crate) fn parent_mode_active(&self) -> bool {
        // A device whose logical role is not a parent never serves children,
        // even if it is a routing FFD — this is the typed parent invariant.
        if !R::IS_PARENT {
            return false;
        }
        let nwk = self.bdb.zdo().aps().nwk();
        let capabilities = nwk.mac().capabilities();
        nwk.can_route()
            && match nwk.device_type() {
                zigbee_nwk::DeviceType::Coordinator => capabilities.coordinator,
                zigbee_nwk::DeviceType::Router => capabilities.router,
                zigbee_nwk::DeviceType::EndDevice => false,
            }
    }

    fn parent_beacon_response(&self) -> MlmeBeaconResponse {
        let nwk = self.bdb.zdo().aps().nwk();
        let nib = nwk.nib();
        let capacity = nwk.child_capacity();
        let mut nwk_info = u16::from(nib.stack_profile & 0x0F) | (2u16 << 4);
        if capacity.router {
            nwk_info |= 1 << 10;
        }
        nwk_info |= u16::from(nib.depth.min(15)) << 11;
        if capacity.end_device {
            nwk_info |= 1 << 15;
        }
        let mut bytes = [0u8; 15];
        bytes[0] = 0; // Zigbee protocol ID
        bytes[1..3].copy_from_slice(&nwk_info.to_le_bytes());
        bytes[3..11].copy_from_slice(&nib.extended_pan_id);
        bytes[11..14].fill(0xFF); // undefined TX offset in a non-beacon network
        bytes[14] = nib.update_id;

        let mut response =
            MlmeBeaconResponse::new(PibPayload::from_slice(&bytes).expect("fixed beacon payload"));
        response.pan_coordinator = nwk.device_type() == zigbee_nwk::DeviceType::Coordinator;
        response.association_permit =
            nib.permit_joining && (capacity.router || capacity.end_device);
        for child in nwk.indirect_queue().pending_children() {
            if !response.pending_short_addresses.contains(&child)
                && response.pending_short_addresses.push(child).is_err()
            {
                break;
            }
        }
        response
    }

    pub(crate) fn trust_center_mode(&self) -> TrustCenterMode {
        let address = self.bdb.zdo().aps().aib().aps_trust_center_address;
        if address == [0; 8] {
            TrustCenterMode::Unknown
        } else if address == [0xFF; 8] {
            TrustCenterMode::Distributed
        } else {
            TrustCenterMode::Centralized
        }
    }

    fn child_update_status(
        secured_rejoin: Option<bool>,
    ) -> zigbee_aps::apsme::ApsUpdateDeviceStatus {
        use zigbee_aps::apsme::ApsUpdateDeviceStatus;

        match secured_rejoin {
            None => ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            Some(true) => ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            Some(false) => ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
        }
    }

    async fn notify_trust_center_of_child(
        &mut self,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), zigbee_aps::ApsStatus> {
        match self.trust_center_mode() {
            TrustCenterMode::Distributed => {
                #[cfg(feature = "router")]
                {
                    if status
                        != zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin
                    {
                        return Ok(());
                    }
                    let (network_key, key_sequence) = self
                        .bdb
                        .zdo()
                        .aps()
                        .nwk()
                        .security()
                        .active_key()
                        .map(|entry| (entry.key, entry.seq_number))
                        .ok_or(zigbee_aps::ApsStatus::SecurityFail)?;
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .send_distributed_network_key(
                            device_short_address,
                            &device_address,
                            &network_key,
                            key_sequence,
                        )
                        .await
                }
                #[cfg(not(feature = "router"))]
                {
                    let _ = (device_address, device_short_address, status);
                    Err(zigbee_aps::ApsStatus::InvalidParameter)
                }
            }
            TrustCenterMode::Unknown => Err(zigbee_aps::ApsStatus::InvalidParameter),
            TrustCenterMode::Centralized => {
                if self.bdb.zdo().aps().is_trust_center() {
                    #[cfg(feature = "router")]
                    {
                        self.queue_local_update_device(device_address, device_short_address, status)
                    }
                    #[cfg(not(feature = "router"))]
                    {
                        Err(zigbee_aps::ApsStatus::InvalidParameter)
                    }
                } else {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .send_update_device(&device_address, device_short_address, status)
                        .await
                }
            }
        }
    }

    #[cfg(feature = "router")]
    fn queue_local_update_device(
        &mut self,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), zigbee_aps::ApsStatus> {
        if self.pending_security_indication.is_some() {
            return Err(zigbee_aps::ApsStatus::TableFull);
        }
        self.pending_security_indication =
            Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(
                zigbee_aps::apsme::ApsmeUpdateDeviceIndication {
                    source_address: self.bdb.zdo().aps().nwk().nib().ieee_address,
                    device_address,
                    device_short_address,
                    status,
                },
            ));
        Ok(())
    }

    fn prune_pending_child_updates(&mut self)
    where
        R: crate::role::ParentRole,
    {
        let now = self.bdb.zdo().nwk().mac().monotonic_micros();
        R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .retain(|pending| now.wrapping_sub(pending.expires_at_us) >= 0x8000_0000);
    }

    /// Drop runtime-owned state coupled to a child the NWK layer just evicted.
    ///
    /// The NWK layer already cleaned the neighbour entry, indirect queue,
    /// routing entry, replay counters and MAC Frame Pending for `child`; a
    /// deferred Trust Center Update-Device is the runtime's own coupled state,
    /// so it is dropped here to keep the two consistent. A child that later
    /// re-associates re-runs the notification from scratch.
    ///
    /// Only a parent evicts children, so this is compiled only in `router`
    /// builds; a sensor image never links End Device Timeout child eviction.
    #[cfg(feature = "router")]
    pub(crate) fn forget_evicted_child(&mut self, child: ShortAddress)
    where
        R: crate::role::ParentRole,
    {
        R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .retain(|pending| {
                pending.poll_address != child && pending.device_short_address != child
            });
    }

    #[cfg(feature = "router")]
    pub(crate) fn queue_pending_child_update(
        &mut self,
        poll_address: ShortAddress,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        self.prune_pending_child_updates();
        let expires_at_us = self
            .bdb
            .zdo()
            .nwk()
            .mac()
            .monotonic_micros()
            .wrapping_add(Self::PENDING_CHILD_UPDATE_TIMEOUT_US);
        let pending = PendingChildUpdate {
            poll_address,
            device_address,
            device_short_address,
            status,
            expires_at_us,
        };
        let updates = &mut R::parent_state_mut(&mut self.role_state).pending_child_updates;
        if let Some(existing) = updates.iter_mut().find(|existing| {
            existing.poll_address == poll_address || existing.device_address == device_address
        }) {
            *existing = pending;
            return Ok(());
        }
        updates
            .push(pending)
            .map_err(|_| MacError::TransactionOverflow)
    }

    pub(crate) async fn complete_pending_child_update(
        &mut self,
        poll_address: ShortAddress,
    ) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        self.prune_pending_child_updates();
        let Some(index) = R::parent_state(&self.role_state)
            .pending_child_updates
            .iter()
            .position(|pending| pending.poll_address == poll_address)
        else {
            return Ok(());
        };
        let pending = R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .swap_remove(index);
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&pending.device_address)
            != Some(pending.device_short_address)
        {
            log::warn!("[Runtime] Dropping Update-Device for superseded child membership");
            return Ok(());
        }
        self.notify_trust_center_of_child(
            pending.device_address,
            pending.device_short_address,
            pending.status,
        )
        .await
        .map_err(|_| MacError::SecurityError)
    }

    pub(crate) async fn handle_parent_command(
        &mut self,
        event: MacCommandEvent,
    ) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        match event {
            MacCommandEvent::BeaconRequest(_) => {
                let response = self.parent_beacon_response();
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_beacon_response(response)
                    .await
            }
            MacCommandEvent::AssociationRequest(indication) => {
                let (was_existing, association) = {
                    let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
                    let was_existing = nwk
                        .known_child_by_ieee(&indication.device_address)
                        .is_some();
                    let association = nwk.handle_child_association(
                        indication.device_address,
                        indication.capability_info.to_byte(),
                    );
                    (was_existing, association)
                };
                let (short_address, status) = match association {
                    Ok(address) => (address, AssociationStatus::Success),
                    Err(zigbee_nwk::NwkStatus::NeighborTableFull) => {
                        (ShortAddress(0xFFFF), AssociationStatus::PanAtCapacity)
                    }
                    Err(_) => (ShortAddress(0xFFFF), AssociationStatus::PanAccessDenied),
                };
                let response = MlmeAssociateResponse {
                    device_address: indication.device_address,
                    short_address,
                    status,
                };
                let result = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_associate_response(response)
                    .await;
                if result.is_err() && status == AssociationStatus::Success && !was_existing {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_neighbor(short_address);
                }
                result
            }
            MacCommandEvent::AssociationResponseDelivery(delivery) => {
                if delivery.status != AssociationStatus::Success {
                    return Ok(());
                }
                if let Err(error) = delivery.result {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_unauthenticated_child(
                            &delivery.device_address,
                            delivery.short_address,
                        );
                    return Err(error);
                }

                let status = Self::child_update_status(None);
                self.notify_trust_center_of_child(
                    delivery.device_address,
                    delivery.short_address,
                    status,
                )
                .await
                .map_err(|_| MacError::SecurityError)
            }
            request @ (MacCommandEvent::DataRequest(_) | MacCommandEvent::IndirectHandoff(_)) => {
                let poll = match &request {
                    MacCommandEvent::DataRequest(indication) => {
                        zigbee_nwk::ChildPoll::from(indication)
                    }
                    MacCommandEvent::IndirectHandoff(child) => {
                        zigbee_nwk::ChildPoll::handoff(*child)
                    }
                    _ => return Ok(()),
                };
                let outcome = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .service_child_data_request(poll)
                    .await?;
                if let zigbee_nwk::ChildPollOutcome::Delivered { child, kind, .. } = outcome {
                    match kind {
                        zigbee_nwk::IndirectFrameKind::ChildUpdate => {
                            self.complete_pending_child_update(child).await?;
                        }
                        zigbee_nwk::IndirectFrameKind::RejoinResponse => {
                            R::parent_state_mut(&mut self.role_state)
                                .delivered_child_reassignment = Some(child);
                            self.complete_pending_child_update(child).await?;
                        }
                        zigbee_nwk::IndirectFrameKind::Leave => {
                            let removed = self
                                .bdb
                                .zdo_mut()
                                .aps_mut()
                                .nwk_mut()
                                .remove_child_by_short(child);
                            if let Some(child_address) = removed {
                                R::parent_state_mut(&mut self.role_state).delivered_child_leave =
                                    Some(child_address);
                            }
                        }
                        zigbee_nwk::IndirectFrameKind::Data => {}
                        #[cfg(feature = "router")]
                        zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(sequence) => {
                            self.complete_child_network_key_forwarding(child, sequence);
                        }
                    }
                }
                Ok(())
            }
            MacCommandEvent::OrphanNotification(indication) => {
                // R22 §3.6.1.4.3.2 parent procedure. The NWK layer decides
                // whether the orphan is genuinely one of this device's
                // authenticated children; if it is not, the primitive is still
                // issued with `associated_member = false` so a backend can
                // observe the explicit "not my child" decision, and it
                // transmits nothing.
                let short_address = self
                    .bdb
                    .zdo()
                    .nwk()
                    .orphan_child_short(&indication.orphan_address);
                let response = MlmeOrphanResponse {
                    orphan_address: indication.orphan_address,
                    short_address: short_address.unwrap_or(ShortAddress(0xFFFF)),
                    associated_member: short_address.is_some(),
                };
                if let Some(short_address) = short_address {
                    log::info!(
                        "[Runtime] Orphan 0x{:04X} is our child — realigning",
                        short_address.0
                    );
                }
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_orphan_response(response)
                    .await
            }
        }
    }

    /// Drain a bounded number of already-received MAC management events.
    ///
    /// The zero-timeout poll never starts a long radio window. Limiting each
    /// call to four events prevents beacon/association traffic from starving
    /// normal MCPS data.
    ///
    /// Private implementation. The public
    /// [`service_parent_commands`](Self::service_parent_commands) is bounded on
    /// [`ParentRole`](crate::role::ParentRole); this inert helper is likewise
    /// parent-only and is dispatched into a router monomorphization by the
    /// static role hooks, so a non-parent role never links it. It is also a
    /// structural no-op whenever [`parent_mode_active`](Self::parent_mode_active)
    /// is false.
    pub(crate) async fn service_parent_commands_inner(&mut self) -> ParentCommandStep
    where
        R: crate::role::ParentRole,
    {
        let mut outcome = ParentCommandStep::default();
        if !self.parent_mode_active() {
            return outcome;
        }
        #[cfg(feature = "router")]
        await_out_of_line!(self.service_network_key_forwarding());
        self.prune_pending_child_updates();
        for _ in 0..Self::MAX_PARENT_COMMANDS_PER_STEP {
            // `mac_command_event_timeout` is fully inlined by LLVM (no own
            // symbol), so this bounded loop's resume dispatch would re-emit the
            // whole MAC command-event body at every resume edge.
            let event = await_out_of_line!(
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mac_command_event_timeout(0)
            );
            let event = match event {
                Ok(event) => event,
                Err(MacError::NoData | MacError::Unsupported) => break,
                Err(_) => {
                    outcome.failures = outcome.failures.saturating_add(1);
                    break;
                }
            };
            outcome.processed = outcome.processed.saturating_add(1);
            #[cfg(feature = "router")]
            self.prune_network_key_forwarding();
            // Outlined: this is awaited from inside a bounded loop, so the
            // coroutine's resume dispatch would otherwise re-emit the whole
            // parent-command body (association, child data request, beacon
            // request, deferred Update-Device completion) at every resume edge
            // of the loop. The macro pins the future in this frame — the loop
            // still holds exactly one copy of its state — while reaching its
            // poll code through a vtable, so the body is emitted once.
            if await_out_of_line!(self.handle_parent_command(event)).is_err() {
                outcome.failures = outcome.failures.saturating_add(1);
            }
        }
        outcome
    }

    // ── Incoming frame processing ───────────────────────────

    /// Answer a child's Rejoin Request and notify the Trust Center.
    ///
    /// Only a parent accepts children, so this is bounded on
    /// [`ParentRole`](crate::role::ParentRole) and compiled only in `router`
    /// builds. It is reached through the static role dispatch of
    /// [`ParentNwkOutcome::ChildRejoinRequest`], so a sensor/relay build
    /// neither observes it nor links this rejoin / Update-Device path.
    #[cfg(feature = "router")]
    pub(crate) async fn handle_child_rejoin_request(
        &mut self,
        request_address: ShortAddress,
        device_address: IeeeAddress,
        capability_info: u8,
        secured: bool,
    ) where
        R: crate::role::ParentRole,
    {
        let capability = CapabilityInfo::from_byte(capability_info);
        let trust_center_mode = self.trust_center_mode();
        let was_existing = self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&device_address)
            .is_some();
        let admission = if trust_center_mode == TrustCenterMode::Unknown
            || (!secured && trust_center_mode == TrustCenterMode::Distributed)
        {
            Err(zigbee_nwk::NwkStatus::NotPermitted)
        } else {
            self.bdb.zdo_mut().aps_mut().nwk_mut().handle_child_rejoin(
                request_address,
                device_address,
                capability_info,
                secured,
            )
        };
        let (assigned_address, rejoin_status) = match admission {
            Ok(address) => (address, 0x00),
            Err(zigbee_nwk::NwkStatus::NeighborTableFull) => (ShortAddress(0xFFFF), 0x01),
            Err(_) => (ShortAddress(0xFFFF), 0x02),
        };

        let delivery = self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .send_rejoin_response(
                request_address,
                device_address,
                assigned_address,
                rejoin_status,
                secured,
                capability.rx_on_when_idle,
            )
            .await;
        let delivery = match delivery {
            Ok(delivery) => delivery,
            Err(error) => {
                log::warn!(
                    "[Runtime] Rejoin Response to 0x{:04X} failed: {:?}",
                    request_address.0,
                    error
                );
                if rejoin_status == 0x00 && !was_existing {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_neighbor(assigned_address);
                }
                return;
            }
        };
        if rejoin_status != 0x00 || trust_center_mode != TrustCenterMode::Centralized {
            return;
        }

        let update_status = Self::child_update_status(Some(secured));
        match delivery {
            zigbee_nwk::RejoinResponseDelivery::Direct => {
                if let Err(error) = self
                    .notify_trust_center_of_child(device_address, assigned_address, update_status)
                    .await
                {
                    log::warn!("[Runtime] Rejoin Update-Device failed: {:?}", error);
                }
            }
            zigbee_nwk::RejoinResponseDelivery::Indirect => {
                if let Err(error) = self.queue_pending_child_update(
                    request_address,
                    device_address,
                    assigned_address,
                    update_status,
                ) {
                    log::warn!("[Runtime] Cannot defer Rejoin Update-Device: {:?}", error);
                    if !was_existing {
                        self.bdb
                            .zdo_mut()
                            .aps_mut()
                            .nwk_mut()
                            .remove_neighbor(assigned_address);
                    }
                }
            }
        }
    }

    /// Apply the runtime policy for a NWK command reported by the NWK layer.
    ///
    /// The NWK layer owns validation (security, addressing and parent
    /// authorization) and has already dropped its joined state. The runtime
    /// owns rejoin scheduling and the application-visible event.
    pub(crate) async fn handle_nwk_command_outcome(
        &mut self,
        command: zigbee_nwk::nlde::NwkCommandOutcome,
    ) -> Option<event_loop::StackEvent> {
        match command {
            zigbee_nwk::nlde::NwkCommandOutcome::ParentLeft { src } => {
                rt_trace!("[RT] parent_left src=0x{:04X}", src.0);
                log::warn!("[RX] Parent 0x{:04X} left the network", src.0);
                // The interview belongs to the network we just lost the parent
                // for; drop it now rather than waiting for the eventual
                // rejoin/leave lifecycle action, so a stale record can never be
                // read as "interview complete" during the rejoin window.
                self.remote_reporting.clear();
                self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                Some(event_loop::StackEvent::RejoinRequested)
            }
            zigbee_nwk::nlde::NwkCommandOutcome::LeaveRequested {
                src,
                rejoin,
                remove_children,
            } => {
                rt_trace!(
                    "[RT] leave src=0x{:04X} remove_children={} rejoin={}",
                    src.0,
                    remove_children,
                    rejoin
                );
                log::warn!(
                    "[RX] NWK Leave request from 0x{:04X} (remove_children={}, rejoin={})",
                    src.0,
                    remove_children,
                    rejoin
                );
                // Whether or not the coordinator asked us to rejoin, the
                // current network's interview is over; clear the remote
                // reporting record immediately on this accepted inbound leave
                // rather than deferring to a later `mark_left`/factory-reset.
                self.remote_reporting.clear();
                R::record_child_leave_cascade(self, rejoin, remove_children);
                if remove_children && R::IS_PARENT {
                    // The parent composition root owns the child journal. It
                    // will release this frame's replay floor after committing
                    // the cascade intent, service every child, then perform
                    // this device's own Leave/Rejoin.
                    return None;
                }
                if rejoin {
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    Some(event_loop::StackEvent::RejoinRequested)
                } else {
                    self.secure_rejoin_retry_at = None;
                    Some(event_loop::StackEvent::LeaveRequested)
                }
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
                src,
                ieee,
                capability_info,
                secured,
            } => {
                // Only a parent answers a child's Rejoin Request. Dispatched
                // statically through the role type so a relay (whose
                // `NwkLayer::can_route` is true) or an end device never answers
                // it and never materializes the rejoin / Update-Device future.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::ChildRejoinRequest {
                        src,
                        ieee,
                        capability_info,
                        secured,
                    },
                )
                .await;
                None
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::DeviceLeft { src, ieee } => {
                R::service_parent_nwk_outcome(self, ParentNwkOutcome::DeviceLeft { src, ieee })
                    .await;
                None
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::EndDeviceTimeoutRequest {
                src,
                ieee,
                requested_timeout,
            } => {
                // The NWK layer validated the request came from an
                // authenticated attached child; a parent applies the policy and
                // transmits the 0x0C response (indirectly for a sleepy child).
                // Dispatched statically through the role type so a relay/end
                // device never answers it and never links the End Device
                // Timeout *server*.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::EndDeviceTimeoutRequest {
                        src,
                        ieee,
                        requested_timeout,
                    },
                )
                .await;
                None
            }
            zigbee_nwk::nlde::NwkCommandOutcome::AddressConflict {
                previous,
                resolution,
            } => {
                self.resolve_local_address_conflict(previous, resolution)
                    .await
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::ChildAddressConflict { child, ieee } => {
                // R22 §3.6.1.9.3: only the parent of the conflicting child may
                // reassign it, so this goes through the parent role hook and is
                // never linked into a relay or end-device build.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::ChildAddressConflict { child, ieee },
                )
                .await;
                None
            }
        }
    }

    /// Apply R22 §3.6.1.9.3 to a conflict on this device's own short address.
    ///
    /// A device that must rejoin re-enters the network through the existing
    /// secured-rejoin path, which is also what clears the interview record. A
    /// stochastically addressed router instead picks a new address, announces
    /// it with a `Device_annce` as R22 §3.6.1.9.2 requires before it sends
    /// anything else, and lets the next persistence pass adopt it. If picking a
    /// new address fails there is no safe address left to operate under, so the
    /// device falls back to rejoining.
    async fn resolve_local_address_conflict(
        &mut self,
        previous: ShortAddress,
        resolution: zigbee_nwk::conflict::AddressConflictResolution,
    ) -> Option<event_loop::StackEvent> {
        log::warn!("[RX] Address conflict on our address 0x{:04X}", previous.0);
        // A coordinator has no parent: a rejoin would end its network.
        if resolution == zigbee_nwk::conflict::AddressConflictResolution::Keep {
            return None;
        }
        #[cfg(feature = "router")]
        if resolution == zigbee_nwk::conflict::AddressConflictResolution::NewLocalAddress {
            let assigned = self
                .bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .assign_new_local_address()
                .await;
            match assigned {
                Ok(address) => {
                    self.bdb
                        .zdo_mut()
                        .nwk_mut()
                        .nib_mut()
                        .device_announce_pending = true;
                    if self.pending_nwk_lifecycle_replay().is_none() {
                        match self.send_device_annce().await {
                            Ok(()) => {
                                self.bdb
                                    .zdo_mut()
                                    .nwk_mut()
                                    .nib_mut()
                                    .device_announce_pending = false;
                            }
                            Err(error) => {
                                log::warn!(
                                    "[Runtime] Device_annce after address change failed: {:?}",
                                    error
                                );
                            }
                        }
                    }
                    log::warn!(
                        "[Runtime] Short address 0x{:04X} replaced by 0x{:04X}",
                        previous.0,
                        address.0,
                    );
                    return None;
                }
                Err(error) => {
                    log::error!("[Runtime] Address conflict resolution failed: {:?}", error);
                }
            }
        }
        // Rejoin branch: an end device, a device whose address came from its
        // parent, or a router that could not pick a replacement.
        self.remote_reporting.clear();
        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
        Some(event_loop::StackEvent::RejoinRequested)
    }

    /// Perform a router's response to a parent-only NWK command outcome.
    ///
    /// Bounded on [`ParentRole`](crate::role::ParentRole) and reached only from
    /// [`Router`](crate::role::Router)'s
    /// [`service_parent_nwk_outcome`](crate::role::DeviceRole::service_parent_nwk_outcome)
    /// hook, so a relay/end device build neither observes nor links the child
    /// rejoin / Update-Device / End Device Timeout server subgraph.
    #[cfg(feature = "router")]
    pub(crate) async fn dispatch_parent_nwk_outcome(&mut self, outcome: ParentNwkOutcome)
    where
        R: crate::role::ParentRole,
    {
        match outcome {
            ParentNwkOutcome::ChildRejoinRequest {
                src,
                ieee,
                capability_info,
                secured,
            } => {
                self.handle_child_rejoin_request(src, ieee, capability_info, secured)
                    .await;
            }
            ParentNwkOutcome::EndDeviceTimeoutRequest {
                src,
                ieee,
                requested_timeout,
            } => {
                if let Err(error) = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .respond_to_end_device_timeout_request(src, ieee, requested_timeout)
                    .await
                {
                    log::warn!(
                        "[Runtime] ED Timeout Response to 0x{:04X} failed: {:?}",
                        src.0,
                        error
                    );
                }
            }
            ParentNwkOutcome::DeviceLeft { src, ieee } => {
                log::info!(
                    "[Runtime] Child 0x{:04X} ({:02X?}) left the network",
                    src.0,
                    ieee
                );
                let state = R::parent_state_mut(&mut self.role_state);
                if state.pending_child_departure.is_none() {
                    state.pending_child_departure = Some(PendingChildDeparture {
                        short_address: src,
                        child_address: ieee,
                    });
                }
            }
            ParentNwkOutcome::ChildAddressConflict { child, ieee } => {
                self.reassign_conflicting_child(child, ieee).await;
            }
        }
    }

    /// R22 §3.6.1.9.3 parent behavior for a child whose address is in conflict.
    ///
    /// The parent selects a new address but does not transmit yet. The product
    /// composition root first commits the intent to the child journal, then
    /// persists the incoming replay floor, and only then services the
    /// unsolicited Rejoin Response.
    #[cfg(feature = "router")]
    pub(crate) async fn reassign_conflicting_child(
        &mut self,
        child: ShortAddress,
        ieee: IeeeAddress,
    ) where
        R: crate::role::ParentRole,
    {
        if R::parent_state(&self.role_state)
            .pending_child_reassignment
            .is_some()
        {
            log::warn!("[Runtime] Child-address reassignment already pending");
            return;
        }
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        let Some(entry) = nwk.neighbor_table().find_by_short(child) else {
            return;
        };
        if entry.ieee_address != ieee {
            return;
        }
        let mut assigned = child;
        for _ in 0..32 {
            let candidate = nwk.assign_child_address(&ieee);
            if candidate != child && nwk.neighbor_table().find_by_short(candidate).is_none() {
                assigned = candidate;
                break;
            }
        }
        if assigned == child {
            log::warn!(
                "[Runtime] No alternative address for child 0x{:04X}",
                child.0
            );
            return;
        }
        log::warn!(
            "[Runtime] Reassigning conflicting child 0x{:04X} -> 0x{:04X}",
            child.0,
            assigned.0,
        );
        R::parent_state_mut(&mut self.role_state).pending_child_reassignment =
            Some(PendingChildReassignment {
                old_short_address: child,
                new_short_address: assigned,
                child_address: ieee,
            });
    }
}

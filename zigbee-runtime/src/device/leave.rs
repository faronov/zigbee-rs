//! Leaving the network and factory reset of the live stack state.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Leave the current Zigbee network.
    pub async fn leave(&mut self) -> Result<(), event_loop::StartError> {
        log::info!("[Runtime] Leaving network…");
        if self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nlme_leave(false)
            .await
            .is_err()
        {
            log::warn!("[Runtime] Leave notification failed; clearing local state");
            let _ = self.bdb.zdo_mut().nlme_reset(false);
        }
        self.mark_left();
        log::info!("[Runtime] Left network");
        Ok(())
    }

    pub(crate) fn mark_left(&mut self) {
        self.clear_network_runtime_state();
        self.state_dirty = true;
    }

    /// Drop an initial join that lost its network before commissioning
    /// committed, keeping the outgoing NWK counter as an exhausted floor
    /// (the same rule as [`factory_reset_stack`](Self::factory_reset_stack)).
    /// Whether the persisted record proves that no network was committed yet:
    /// none at all, or the staged record of an initial commissioning whose
    /// unique-TCLK exchange has not confirmed. A load error is not such
    /// proof (the caller keeps failing closed on it). Out of line: the loaded
    /// record stays in this frame.
    #[inline(never)]
    pub(crate) fn commissioning_uncommitted<S: SecurityStateStore>(store: &mut S) -> bool {
        store
            .load()
            .is_ok_and(|state| state.is_none_or(|state| !state.commissioned))
    }

    pub(crate) fn abandon_uncommitted_commissioning(&mut self) {
        let counter_floor = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        self.bdb.abandon_initial_commissioning();
        self.mark_left();
        let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
        if nib.outgoing_frame_counter < counter_floor {
            let installed = nib.set_frame_counter_reservation(counter_floor, counter_floor);
            debug_assert!(installed);
        }
    }

    /// Clear every piece of runtime state bound to the network being left.
    ///
    /// This is the single teardown shared by a local Leave, an accepted
    /// Mgmt_Leave / NWK Leave, and both factory-reset paths, so none of them
    /// can keep a stale binding response, deferred leave, queued ZCL response,
    /// APS persistence transaction, key, or rejoin timer behind.
    #[inline(never)]
    fn clear_network_runtime_state(&mut self) {
        self.binding_persistence.response = None;
        self.deferred_mgmt_leave = None;
        self.trust_center_removal_pending = false;
        #[cfg(feature = "router")]
        {
            self.pending_security_indication = None;
        }
        // Responses were addressed on the network being left.
        self.pending_responses.clear();
        self.cancel_energy_scan();
        self.bdb.attributes_mut().node_is_on_a_network = false;
        // A resumed network had narrowed the search to its own channel.
        self.bdb.restore_channel_sets();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.abort_all_persistence();
        aps.binding_table_mut().clear();
        aps.group_table_mut().clear();
        aps.security_mut().clear_keys();
        // The next network may have another Trust Center: a Leave without
        // rejoin (local, Mgmt_Leave, TC Remove-Device, failed TCLK exchange)
        // must not keep the old address (`Aib::forget_trust_center`).
        aps.aib_mut().forget_trust_center();
        self.reset_identify_clusters();
        // The interview belongs to the network that was just left; the next
        // coordinator re-runs it from scratch.
        self.remote_reporting.clear();
        self.reporting.network_left();
        self.secure_rejoin_retry_at = None;
        #[cfg(feature = "green-power")]
        self.green_power.clear();
        R::ed_reset(self);
    }

    /// Shared factory-reset core: BDB reset plus the full runtime teardown.
    ///
    /// NLME-RESET rebuilds the NIB, zeroing the outgoing NWK frame counter.
    /// The counter reached so far is reinstalled as an exhausted reservation
    /// (`current == limit`): nothing can be sent until commissioning reserves
    /// a new window, and that reservation starts at or above this floor
    /// (R22 §4.3.1.1 forbids reusing a counter value with a key), even when
    /// no durable security store backs the reset.
    #[inline(never)]
    pub(crate) async fn factory_reset_stack(
        &mut self,
        announce_leave: bool,
    ) -> Result<(), zigbee_bdb::BdbStatus> {
        let counter_floor = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        let result = if announce_leave {
            self.bdb.factory_reset().await
        } else {
            self.bdb.factory_reset_locally().await
        };
        self.clear_network_runtime_state();
        self.basic_cluster.reset_to_factory_defaults();
        let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
        if nib.outgoing_frame_counter < counter_floor {
            let installed = nib.set_frame_counter_reservation(counter_floor, counter_floor);
            debug_assert!(installed);
        }
        result
    }

    /// Factory reset: leave network, clear all state, wipe NV.
    ///
    /// After this the device is in a "fresh out of box" state and
    /// must be commissioned again. Runs the same teardown as
    /// [`factory_reset_with_security_store`](Self::factory_reset_with_security_store)
    /// and marks the state dirty so the application persists the reset.
    ///
    /// With legacy NV, every network item is removed except
    /// `NwkFrameCounter`, which is kept as the outgoing-counter floor so a
    /// later commissioning cannot reuse counter values.
    pub async fn factory_reset(&mut self, nv: Option<&mut dyn NvStorage>) {
        log::info!("[Runtime] Factory reset…");

        let _ = self.factory_reset_stack(true).await;

        // Clear NV storage if provided
        if let Some(nv) = nv {
            let items = [
                NvItemId::NwkPanId,
                NvItemId::NwkChannel,
                NvItemId::NwkShortAddress,
                NvItemId::NwkExtendedPanId,
                NvItemId::NwkIeeeAddress,
                NvItemId::NwkKey,
                NvItemId::NwkKeySeqNum,
                NvItemId::NwkDepth,
                NvItemId::NwkParentAddress,
                NvItemId::NwkUpdateId,
                NvItemId::BdbNodeIsOnNetwork,
                NvItemId::BdbCommissioningMode,
                NvItemId::BdbPrimaryChannelSet,
                NvItemId::BdbSecondaryChannelSet,
                NvItemId::BdbCommissioningGroupId,
                NvItemId::ApsBindingTable,
                NvItemId::ApsGroupTable,
            ];
            for id in &items {
                let _ = nv.delete(*id);
            }
        }

        self.state_dirty = true;
        log::info!("[Runtime] Factory reset complete");
    }
}

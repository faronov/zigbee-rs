//! Persistence of the APS binding and group tables.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    // ── NV Persistence ─────────────────────────────────────

    /// Whether the live APS binding/group tables differ from the last
    /// successfully loaded or stored snapshot.
    pub fn aps_tables_dirty(&self) -> bool {
        let dirty = !self.aps_tables_persisted
            || self.persisted_aps_table_fingerprint != self.live_aps_table_fingerprint();
        // The outgoing range of an application key is nearly used up.
        #[cfg(not(feature = "global-aps-counter"))]
        let dirty = dirty
            || self
                .bdb
                .zdo()
                .aps()
                .security()
                .key_table()
                .iter()
                .filter(|entry| {
                    entry.key_type == zigbee_aps::security::ApsKeyType::ApplicationLinkKey
                })
                .any(|entry| {
                    entry
                        .outgoing_frame_counter_limit()
                        .saturating_sub(entry.outgoing_frame_counter())
                        <= aps_table_store::APPLICATION_KEY_LOW_WATER
                });
        dirty
    }

    /// Persist the APS binding and group tables for the current network.
    // Out of line so the snapshot stays one frame-local instead of being
    // merged into the calling async state machine's poll frame (HW-04).
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn save_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), aps_table_store::ApsTableStoreError> {
        let aps = self.bdb.zdo().aps();
        let mut snapshot = aps_table_store::PersistentApsTables::default();
        snapshot.capture_with_security_into(
            self.bdb.zdo().nwk().nib().extended_pan_id,
            aps.binding_table(),
            aps.group_table(),
            aps.security(),
        )?;
        store.store(&snapshot)?;
        #[cfg(not(feature = "global-aps-counter"))]
        let aps = self.bdb.zdo_mut().aps_mut();
        #[cfg(not(feature = "global-aps-counter"))]
        for stored in snapshot.application_keys() {
            let entry = aps
                .security_mut()
                .find_key_mut(
                    &stored.partner_address,
                    zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                )
                .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?;
            if entry.key != stored.key {
                return Err(aps_table_store::ApsTableStoreError::Corrupt);
            }
            if entry.outgoing_frame_counter_limit() != stored.outgoing_frame_counter_limit {
                entry.set_outgoing_frame_counter(
                    stored
                        .outgoing_frame_counter_limit
                        .checked_sub(aps_table_store::APPLICATION_KEY_RESERVATION)
                        .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?,
                );
                entry.set_outgoing_frame_counter_limit(stored.outgoing_frame_counter_limit);
            }
        }
        self.mark_aps_tables_persisted();
        Ok(())
    }

    /// Persist APS binding/group tables only when their full fingerprint
    /// changed.
    ///
    /// Returns `Ok(true)` when a snapshot was written.
    pub fn save_aps_tables_if_dirty<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, aps_table_store::ApsTableStoreError> {
        if !self.aps_tables_dirty() {
            return Ok(false);
        }
        self.save_aps_tables(store)?;
        Ok(true)
    }

    /// Restore APS binding/group tables for the currently joined network.
    ///
    /// A non-empty snapshot from another Extended PAN ID is rejected instead
    /// of installing application state from an old membership.
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn restore_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, aps_table_store::ApsTableStoreError> {
        let mut snapshot = aps_table_store::PersistentApsTables::default();
        if !store.load_into(&mut snapshot)? {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.binding_table_mut().clear();
            aps.group_table_mut().clear();
            aps.security_mut().clear_application_link_keys();
            self.mark_aps_tables_persisted();
            return Ok(0);
        }
        snapshot.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !snapshot.is_empty() && !snapshot.matches_network(&extended_pan_id) {
            return Err(aps_table_store::ApsTableStoreError::ForeignNetwork);
        }

        for key in snapshot.application_keys_mut() {
            key.outgoing_frame_counter_limit = key
                .outgoing_frame_counter_limit
                .checked_add(aps_table_store::APPLICATION_KEY_RESERVATION)
                .ok_or(aps_table_store::ApsTableStoreError::CounterExhausted)?;
        }
        if !snapshot.application_keys().is_empty() {
            store.store(&snapshot)?;
        }
        let restored =
            snapshot.bindings().len() + snapshot.groups().len() + snapshot.application_keys().len();
        let aps = self.bdb.zdo_mut().aps_mut();
        // `snapshot` is consumed here: swapping moves the restored tables into
        // the live APS layer without a stack clone of either table (HW-04).
        let (bindings, groups) = snapshot.tables_mut();
        core::mem::swap(aps.binding_table_mut(), bindings);
        core::mem::swap(aps.group_table_mut(), groups);
        aps.security_mut().clear_application_link_keys();
        for stored in snapshot.application_keys() {
            #[cfg(feature = "global-aps-counter")]
            aps.security_mut()
                .note_outgoing_limit(stored.outgoing_frame_counter_limit);
            aps.security_mut()
                .add_key(zigbee_aps::security::ApsLinkKeyEntry::new(
                    stored.partner_address,
                    stored.key,
                    zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                    stored
                        .outgoing_frame_counter_limit
                        .checked_sub(aps_table_store::APPLICATION_KEY_RESERVATION)
                        .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?,
                    stored.outgoing_frame_counter_limit,
                    stored.incoming_frame_counter,
                    stored.incoming_frame_counter_valid,
                ))
                .map_err(|_| aps_table_store::ApsTableStoreError::Full)?;
        }
        self.mark_aps_tables_persisted();
        Ok(restored)
    }

    /// Clear both live and durable APS binding/group state.
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn clear_persisted_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), aps_table_store::ApsTableStoreError> {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.binding_table_mut().clear();
        aps.group_table_mut().clear();
        aps.security_mut().clear_application_link_keys();
        store.store(&aps_table_store::PersistentApsTables::new([0u8; 8]))?;
        self.mark_aps_tables_persisted();
        Ok(())
    }

    fn live_aps_table_fingerprint(&self) -> u32 {
        let aps = self.bdb.zdo().aps();
        aps_table_store::aps_table_fingerprint(
            self.bdb.zdo().nwk().nib().extended_pan_id,
            aps.binding_table(),
            aps.group_table(),
            aps.security(),
        )
    }

    fn mark_aps_tables_persisted(&mut self) {
        self.persisted_aps_table_fingerprint = self.live_aps_table_fingerprint();
        self.aps_tables_persisted = true;
    }
}

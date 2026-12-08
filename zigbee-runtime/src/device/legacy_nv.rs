//! Deprecated item-by-item `save_state`/`restore_state` persistence
//! (`legacy-nv`).

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Save critical network state to non-volatile storage.
    ///
    /// Call after: join, key update, bind/unbind, group changes, or before sleep.
    ///
    /// Every write error is returned; the record is only complete when this
    /// returns `Ok`. The NWK frame counter is persisted write-ahead: the stored
    /// value is a reservation limit that every counter the device can transmit
    /// stays below, and the live NIB reservation is only extended after that
    /// limit is durably written.
    ///
    /// This legacy item-by-item format is not crash-safe as a whole and does
    /// not persist the Trust Center link key, APS key table, bindings or
    /// groups. New secured devices must use `SecurityStateStore` and
    /// `start_or_resume_with_security_store()`.
    #[cfg(feature = "legacy-nv")]
    #[deprecated(
        note = "legacy NV does not persist TCLK/bindings; use SecurityStateStore with start_or_resume_with_security_store()"
    )]
    pub fn save_state(&mut self, nv: &mut dyn NvStorage) -> Result<(), crate::nv_storage::NvError> {
        // Write-ahead the frame counter first so a later item failure can never
        // leave the NIB transmitting above the durable limit.
        if let Some(key_entry) = self.bdb.zdo().nwk().security().active_key() {
            let (key, seq) = (key_entry.key, key_entry.seq_number);
            let nib = self.bdb.zdo().nwk().nib();
            let current = nib.outgoing_frame_counter;
            let limit = current
                .saturating_add(LEGACY_NV_FRAME_COUNTER_RESERVATION)
                .max(nib.outgoing_frame_counter_limit);
            nv.write(NvItemId::NwkFrameCounter, &limit.to_le_bytes())?;
            let extended = self
                .bdb
                .zdo_mut()
                .nwk_mut()
                .nib_mut()
                .set_frame_counter_reservation(current, limit);
            debug_assert!(extended);
            nv.write(NvItemId::NwkKey, &key)?;
            nv.write(NvItemId::NwkKeySeqNum, &[seq])?;
        }

        let nib = self.bdb.zdo().nwk().nib();
        // Network identity
        nv.write(NvItemId::NwkPanId, &nib.pan_id.0.to_le_bytes())?;
        nv.write(NvItemId::NwkChannel, &[nib.logical_channel])?;
        nv.write(
            NvItemId::NwkShortAddress,
            &nib.network_address.0.to_le_bytes(),
        )?;
        nv.write(NvItemId::NwkExtendedPanId, &nib.extended_pan_id)?;
        nv.write(NvItemId::NwkIeeeAddress, &nib.ieee_address)?;
        nv.write(NvItemId::NwkDepth, &[nib.depth])?;
        nv.write(
            NvItemId::NwkParentAddress,
            &nib.parent_address.0.to_le_bytes(),
        )?;
        // Only a known-good `nwkUpdateId` may be written. Persisting the
        // placeholder of an unknown state would let the next boot read back a
        // "known" 0 and start rejecting every beacon in 0x81..=0xFF as stale,
        // so the item is removed instead and the unknown state survives.
        match nib.nwk_update_id() {
            Some(update_id) => nv.write(NvItemId::NwkUpdateId, &[update_id])?,
            None => match nv.delete(NvItemId::NwkUpdateId) {
                Ok(()) | Err(crate::nv_storage::NvError::NotFound) => {}
                Err(error) => return Err(error),
            },
        }

        // BDB state
        let attributes = self.bdb.attributes();
        nv.write(
            NvItemId::BdbCommissioningMode,
            &[attributes.commissioning_mode.0],
        )?;
        nv.write(
            NvItemId::BdbPrimaryChannelSet,
            &attributes.primary_channel_set.0.to_le_bytes(),
        )?;
        nv.write(
            NvItemId::BdbSecondaryChannelSet,
            &attributes.secondary_channel_set.0.to_le_bytes(),
        )?;
        nv.write(
            NvItemId::BdbCommissioningGroupId,
            &attributes.commissioning_group_id.to_le_bytes(),
        )?;
        // Written last: a record interrupted part-way still restores as
        // "not on a network" (or as the previous complete record).
        let on_network: u8 = if self.bdb.is_on_network() { 1 } else { 0 };
        nv.write(NvItemId::BdbNodeIsOnNetwork, &[on_network])?;

        log::debug!(
            "[NV] Saved network state (PAN=0x{:04X}, ch={}, addr=0x{:04X})",
            nib.pan_id.0,
            nib.logical_channel,
            nib.network_address.0
        );
        Ok(())
    }

    /// Restore network state from non-volatile storage.
    ///
    /// Call on startup before `start()`. If state is found, the device can
    /// attempt rejoin instead of full commissioning.
    /// Returns `Ok(true)` if valid state was restored and `Ok(false)` when
    /// there is no complete on-network record.
    ///
    /// The stored frame counter is treated as a floor: the device resumes
    /// `LEGACY_NV_FRAME_COUNTER_MARGIN` above it (covering records written by
    /// the older format, which stored the live counter rather than a limit)
    /// and writes the new reservation limit back *before* installing it, so a
    /// reset between restore and the next save can never reuse a counter. If
    /// that write-ahead fails nothing is applied and the error is returned.
    ///
    /// This legacy format is not suitable for production secured restore; use
    /// `restore_security_state()` through
    /// `start_or_resume_with_security_store()` instead.
    #[cfg(feature = "legacy-nv")]
    #[deprecated(
        note = "legacy NV does not persist TCLK/bindings; use SecurityStateStore with start_or_resume_with_security_store()"
    )]
    pub fn restore_state(
        &mut self,
        nv: &mut dyn NvStorage,
    ) -> Result<bool, crate::nv_storage::NvError> {
        let mut buf = [0u8; 16];

        // Check if we have stored network state
        let on_network = match nv.read(NvItemId::BdbNodeIsOnNetwork, &mut buf) {
            Ok(1) => buf[0] != 0,
            _ => return Ok(false),
        };
        if !on_network {
            return Ok(false);
        }

        // Read and validate the whole record before touching the NIB.
        let pan_id = match nv.read(NvItemId::NwkPanId, &mut buf) {
            Ok(2) => PanId(u16::from_le_bytes([buf[0], buf[1]])),
            _ => return Ok(false),
        };
        let channel = match nv.read(NvItemId::NwkChannel, &mut buf) {
            Ok(1) => buf[0],
            _ => return Ok(false),
        };
        let short_addr = match nv.read(NvItemId::NwkShortAddress, &mut buf) {
            Ok(2) => ShortAddress(u16::from_le_bytes([buf[0], buf[1]])),
            _ => return Ok(false),
        };
        let mut epid = [0u8; 8];
        if nv.read(NvItemId::NwkExtendedPanId, &mut epid).is_err() {
            return Ok(false);
        }
        let depth = match nv.read(NvItemId::NwkDepth, &mut buf) {
            Ok(1) => buf[0],
            _ => 1,
        };
        let parent = match nv.read(NvItemId::NwkParentAddress, &mut buf) {
            Ok(2) => ShortAddress(u16::from_le_bytes([buf[0], buf[1]])),
            _ => ShortAddress(0x0000),
        };
        // A record written before this item existed — or one saved while the
        // update state was unknown — says nothing about the network's update
        // state. Restore "unknown" rather than a known 0.
        let update_id = match nv.read(NvItemId::NwkUpdateId, &mut buf) {
            Ok(1) => Some(buf[0]),
            _ => {
                log::debug!("[NV] No NwkUpdateId item — nwkUpdateId restored as unknown");
                None
            }
        };
        let mut ieee = None;
        let mut ieee_buf = [0u8; 8];
        if let Ok(8) = nv.read(NvItemId::NwkIeeeAddress, &mut ieee_buf) {
            ieee = Some(ieee_buf);
        }

        let mut network_key = None;
        let mut key_buf = [0u8; 16];
        if let Ok(16) = nv.read(NvItemId::NwkKey, &mut key_buf) {
            let seq = match nv.read(NvItemId::NwkKeySeqNum, &mut buf) {
                Ok(1) => buf[0],
                _ => 0,
            };
            // A key without its counter floor cannot be resumed safely.
            let stored = match nv.read(NvItemId::NwkFrameCounter, &mut buf) {
                Ok(4) => u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
                _ => return Ok(false),
            };
            let current = stored.saturating_add(LEGACY_NV_FRAME_COUNTER_MARGIN);
            let limit = current.saturating_add(LEGACY_NV_FRAME_COUNTER_RESERVATION);
            // Write-ahead: the new limit is durable before any counter below
            // it can be transmitted.
            nv.write(NvItemId::NwkFrameCounter, &limit.to_le_bytes())?;
            network_key = Some((key_buf, seq, current, limit, stored));
        }

        // Apply to NIB
        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.pan_id = pan_id;
            nib.logical_channel = channel;
            nib.network_address = short_addr;
            nib.extended_pan_id = epid;
            nib.depth = depth;
            nib.parent_address = parent;
            nib.restore_nwk_update_id(update_id);
            // Restore IEEE address (critical for NWK security headers)
            if let Some(ieee) = ieee {
                nib.ieee_address = ieee;
            }
        }

        if let Some((key, seq, current, limit, stored)) = network_key {
            self.bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .set_network_key(key, seq);
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.active_key_seq_number = seq;
            nib.security_enabled = true;
            let installed = nib.set_frame_counter_reservation(current, limit);
            debug_assert!(installed);
            log::info!(
                "[NV] Restored NWK key seq={}, fc={} (stored floor={}, limit={})",
                seq,
                current,
                stored,
                limit
            );
        }

        // Mark as on-network in BDB
        self.bdb.attributes_mut().node_is_on_a_network = true;

        // Restore BDB attributes
        if let Ok(1) = nv.read(NvItemId::BdbCommissioningMode, &mut buf) {
            self.bdb.attributes_mut().commissioning_mode = zigbee_bdb::CommissioningMode(buf[0]);
        }
        if let Ok(4) = nv.read(NvItemId::BdbPrimaryChannelSet, &mut buf) {
            self.bdb.attributes_mut().primary_channel_set =
                ChannelMask(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
        }
        if let Ok(4) = nv.read(NvItemId::BdbSecondaryChannelSet, &mut buf) {
            self.bdb.attributes_mut().secondary_channel_set =
                ChannelMask(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
        }
        if let Ok(2) = nv.read(NvItemId::BdbCommissioningGroupId, &mut buf) {
            self.bdb.attributes_mut().commissioning_group_id = u16::from_le_bytes([buf[0], buf[1]]);
        }

        log::info!(
            "[NV] Restored network state (PAN=0x{:04X}, ch={}, addr=0x{:04X})",
            pan_id.0,
            channel,
            short_addr.0
        );
        Ok(true)
    }
}

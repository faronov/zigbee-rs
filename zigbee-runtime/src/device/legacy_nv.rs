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

/// Legacy item-by-item NV persistence of `nwkUpdateId` (R22 §3.6.1.4.1).
///
/// The item is optional in that format: records written before it existed
/// carry no update state at all. Restoring such a record as a *known* `0`
/// would arm the rejoin staleness gate against a value the device never
/// learned, and every beacon in `0x81..=0xFF` would then look stale.
#[cfg(all(test, feature = "legacy-nv"))]
#[allow(deprecated)]
mod legacy_nv_update_id_tests {
    use super::ZigbeeDevice;
    use crate::nv_storage::{NvError, NvItemId, NvStorage, RamNvStorage};
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;

    const IEEE: [u8; 8] = [0x21; 8];

    fn new_device() -> ZigbeeDevice<MockMac> {
        ZigbeeDevice::builder(MockMac::new(IEEE))
            .device_type(DeviceType::EndDevice)
            .build()
    }

    /// A minimal legacy record that `restore_state` accepts, without the
    /// `NwkUpdateId` item.
    fn write_legacy_record(nv: &mut RamNvStorage) {
        nv.write(NvItemId::BdbNodeIsOnNetwork, &[1]).unwrap();
        nv.write(NvItemId::NwkPanId, &0x1A2Bu16.to_le_bytes())
            .unwrap();
        nv.write(NvItemId::NwkChannel, &[15]).unwrap();
        nv.write(NvItemId::NwkShortAddress, &0x4321u16.to_le_bytes())
            .unwrap();
        nv.write(NvItemId::NwkExtendedPanId, &[0xAA; 8]).unwrap();
        nv.write(NvItemId::NwkIeeeAddress, &IEEE).unwrap();
        nv.write(NvItemId::NwkDepth, &[1]).unwrap();
        nv.write(NvItemId::NwkParentAddress, &0x0000u16.to_le_bytes())
            .unwrap();
    }

    #[test]
    fn legacy_restore_without_the_item_leaves_the_update_id_unknown() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        assert!(!nv.exists(NvItemId::NwkUpdateId).unwrap());

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));

        let nib = device.bdb.zdo().nwk().nib();
        assert_eq!(
            nib.nwk_update_id(),
            None,
            "an absent NwkUpdateId item must restore as unknown, never as a known 0"
        );
        assert!(!nib.update_id_valid);

        // The rest of the record still restored.
        assert_eq!(nib.logical_channel, 15);
        assert_eq!(nib.network_address.0, 0x4321);
    }

    #[test]
    fn legacy_restore_with_the_item_marks_the_update_id_known() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0x2A));

        // Including a genuine, authoritative 0.
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0]).unwrap();
        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0));
    }

    /// A malformed item is not authoritative either.
    #[test]
    fn legacy_restore_ignores_a_wrong_length_item() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x07, 0x08]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), None);
    }

    #[test]
    fn saving_an_unknown_update_id_removes_the_item_instead_of_writing_zero() {
        let mut nv = RamNvStorage::new();
        // A stale item from a previous commissioning.
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), None);
        device.save_state(&mut nv).unwrap();

        assert!(
            !nv.exists(NvItemId::NwkUpdateId).unwrap(),
            "an unknown update state must not be persisted as a known value"
        );
    }

    #[test]
    fn saving_a_known_update_id_writes_the_item() {
        let mut nv = RamNvStorage::new();
        let mut device = new_device();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_nwk_update_id(0x2A);
        device.save_state(&mut nv).unwrap();

        let mut buf = [0u8; 4];
        assert_eq!(nv.read(NvItemId::NwkUpdateId, &mut buf).unwrap(), 1);
        assert_eq!(buf[0], 0x2A);
    }

    /// Save/reboot/restore round trip: an unknown state stays unknown across a
    /// reboot, and cannot be promoted to a known `0`.
    #[test]
    fn an_unknown_update_id_survives_a_save_and_restore_cycle_as_unknown() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0x2A));

        // Something clears the update state (a leave, say) and the record is
        // saved again.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .clear_nwk_update_id();
        write_legacy_record(&mut nv);
        device.save_state(&mut nv).unwrap();

        let mut rebooted = new_device();
        assert_eq!(rebooted.restore_state(&mut nv), Ok(true));
        assert_eq!(rebooted.bdb.zdo().nwk().nib().nwk_update_id(), None);
    }

    /// Fails every write to one item; everything else is RAM-backed.
    struct FailingItemNv {
        inner: RamNvStorage,
        fail: NvItemId,
    }

    impl NvStorage for FailingItemNv {
        fn read(&mut self, id: NvItemId, buf: &mut [u8]) -> Result<usize, NvError> {
            self.inner.read(id, buf)
        }
        fn write(&mut self, id: NvItemId, data: &[u8]) -> Result<(), NvError> {
            if id == self.fail {
                return Err(NvError::HardwareError);
            }
            self.inner.write(id, data)
        }
        fn delete(&mut self, id: NvItemId) -> Result<(), NvError> {
            self.inner.delete(id)
        }
        fn exists(&mut self, id: NvItemId) -> Result<bool, NvError> {
            self.inner.exists(id)
        }
        fn item_length(&mut self, id: NvItemId) -> Result<usize, NvError> {
            self.inner.item_length(id)
        }
        fn compact(&mut self) -> Result<(), NvError> {
            self.inner.compact()
        }
    }

    fn stored_counter(nv: &mut dyn NvStorage) -> u32 {
        let mut buf = [0u8; 4];
        assert_eq!(nv.read(NvItemId::NwkFrameCounter, &mut buf).unwrap(), 4);
        u32::from_le_bytes(buf)
    }

    fn write_secured_record(nv: &mut RamNvStorage, counter: u32) {
        write_legacy_record(nv);
        nv.write(NvItemId::NwkKey, &[0x5A; 16]).unwrap();
        nv.write(NvItemId::NwkKeySeqNum, &[3]).unwrap();
        nv.write(NvItemId::NwkFrameCounter, &counter.to_le_bytes())
            .unwrap();
    }

    #[test]
    fn restore_writes_the_counter_reservation_ahead_of_use() {
        let mut nv = RamNvStorage::new();
        write_secured_record(&mut nv, 500);

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        let nib = device.bdb.zdo().nwk().nib();
        let current = 500 + super::LEGACY_NV_FRAME_COUNTER_MARGIN;
        let limit = current + super::LEGACY_NV_FRAME_COUNTER_RESERVATION;
        assert_eq!(nib.outgoing_frame_counter, current);
        assert_eq!(nib.outgoing_frame_counter_limit, limit);
        assert_eq!(nib.active_key_seq_number, 3);
        // Durable before any counter of the reservation is used: a reset
        // right now resumes above every counter this boot can transmit.
        assert_eq!(stored_counter(&mut nv), limit);

        let mut rebooted = new_device();
        assert_eq!(rebooted.restore_state(&mut nv), Ok(true));
        assert!(rebooted.bdb.zdo().nwk().nib().outgoing_frame_counter >= limit);
    }

    #[test]
    fn a_failed_counter_write_ahead_restores_nothing() {
        let mut ram = RamNvStorage::new();
        write_secured_record(&mut ram, 500);
        let mut nv = FailingItemNv {
            inner: ram,
            fail: NvItemId::NwkFrameCounter,
        };

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Err(NvError::HardwareError));
        assert!(!device.bdb.is_on_network());
        assert_ne!(device.bdb.zdo().nwk().nib().network_address.0, 0x4321);
        assert_eq!(device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit, 0);
    }

    #[test]
    fn save_reports_write_errors_and_extends_only_a_durable_reservation() {
        let mut ram = RamNvStorage::new();
        write_secured_record(&mut ram, 500);
        let mut device = new_device();
        assert_eq!(device.restore_state(&mut ram), Ok(true));
        let before = device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit;
        // Consume most of the reservation.
        let current = before - 10;
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(current, before);

        let mut failing = FailingItemNv {
            inner: ram,
            fail: NvItemId::NwkFrameCounter,
        };
        assert_eq!(device.save_state(&mut failing), Err(NvError::HardwareError));
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            before,
            "a reservation must not grow past what is durably stored"
        );

        let mut ram = failing.inner;
        assert_eq!(device.save_state(&mut ram), Ok(()));
        let extended = current + super::LEGACY_NV_FRAME_COUNTER_RESERVATION;
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            extended
        );
        assert_eq!(stored_counter(&mut ram), extended);

        // Any later item failure is reported, not swallowed.
        let mut failing = FailingItemNv {
            inner: ram,
            fail: NvItemId::BdbNodeIsOnNetwork,
        };
        assert_eq!(device.save_state(&mut failing), Err(NvError::HardwareError));
    }
}

//! Network startup: steering, coordinator and distributed formation, the
//! store-backed fresh/resume entry points, plain rejoin, and restoring the
//! network after a reboot.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    // ── Network lifecycle ───────────────────────────────────

    /// Initialize and join a Zigbee network via BDB commissioning.
    ///
    /// Performs BDB initialize and the pre-network part of Network Steering.
    /// Returns the assigned short address once the network is up. The
    /// post-network unique Trust Center link-key exchange is advanced by
    /// [`Self::tick`], which emits `CommissioningComplete` on its terminal
    /// transition.
    #[inline(never)]
    pub async fn start(&mut self) -> Result<u16, event_loop::StartError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.start_coordinator_inner().await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.start_steering().await
    }

    /// Initialize and join a network through Network Steering only.
    ///
    /// This is the non-persistent counterpart of
    /// [`Self::start_or_resume_steering_with_security_store`]. It exists for
    /// legacy user-action ticks that do not carry a security store; persistent
    /// applications should use the store-backed startup API instead.
    #[inline(never)]
    pub async fn start_steering(&mut self) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        rt_trace!("[RT] start: init");
        let r = self.bdb.initialize();
        rt_trace!("[RT] bdb_init={}", if r.is_ok() { "ok" } else { "ERR" });
        if r.is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        rt_trace!("[RT] start: commission");
        let r = self.bdb.network_steering().await;
        rt_trace!("[RT] bdb_comm={}", if r.is_ok() { "ok" } else { "ERR" });
        if let Err(status) = r {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        rt_trace!("[RT] start: finish");
        self.finish_join().await
    }

    /// Initialize and form a coordinator PAN without a security store.
    ///
    /// Persistent coordinator applications should use
    /// [`Self::start_or_resume_coordinator_with_security_store`] so the network
    /// key and outgoing-counter reservation are committed before success.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_coordinator(&mut self) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.start_coordinator_inner().await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_coordinator_inner(&mut self) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        rt_trace!("[RT] start coordinator: init");
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        rt_trace!("[RT] start coordinator: form");
        self.bdb
            .network_formation()
            .await
            .map_err(event_loop::StartError::CommissioningFailed)?;
        self.finish_join().await
    }

    /// Initialize and form a distributed-security PAN as a Zigbee router.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_distributed_network(&mut self) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        self.bdb
            .network_formation()
            .await
            .map_err(event_loop::StartError::CommissioningFailed)?;
        self.finish_join().await
    }

    /// Initialize and join while durably reserving all security counters.
    ///
    /// The pre-network work (scan → join → initial Transport-Key → reserve
    /// network security → `Device_annce`) is awaited here. The post-network
    /// unique Trust Center link-key handshake is **not** awaited: on success
    /// the device is on the network and the caller must drive commissioning
    /// security to completion by calling [`Self::tick_with_security_store`]
    /// each tick/poll (GSDK network-steering / update-tc-link-key split).
    /// `CommissioningComplete { success: true }` is emitted from the tick loop
    /// only after Verify/Confirm (or a pre-R21 determination).
    #[inline(never)]
    pub async fn start_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        let r = self.bdb.initialize();
        if r.is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self
                .start_fresh_coordinator_with_security_store(store)
                .await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }

        self.start_fresh_steering_with_security_store(store).await
    }

    /// Join a new network through Network Steering with crash-safe security
    /// persistence.
    ///
    /// This future is intentionally unable to name Network Formation or any
    /// coordinator-only persistence operation. Router application frontends
    /// call it through [`Self::start_or_resume_steering_with_security_store`]
    /// so async lowering cannot merge coordinator formation into their startup
    /// state machine.
    #[inline(never)]
    async fn start_fresh_steering_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_steering_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    /// Form and persist a fresh coordinator PAN.
    ///
    /// Kept separate from Network Steering before async lowering so a router
    /// or relay composition that never calls this method cannot retain the
    /// formation future, coordinator entropy path, or formed-PAN persistence.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_fresh_coordinator_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_formation_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_fresh_distributed_network_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_formation_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    /// Resume a committed non-coordinator network when available, otherwise
    /// join a new one through Network Steering.
    ///
    /// This is the statically selected startup entry point for end devices,
    /// forwarding relays, and parent routers. Its body contains no Network
    /// Formation call and no formed-coordinator persistence path.
    #[inline(never)]
    pub async fn start_or_resume_steering_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        if self
            .restore_steering_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            if self.secure_rejoin_pending() {
                self.configure_restored_network().await?;
                return await_in_place!(self.rejoin_with_security_store(store));
            }
            let announce_pending = self.bdb.zdo().nwk().nib().device_announce_pending;
            let address = self.rejoin_mode(!announce_pending).await?;
            if announce_pending {
                self.flush_pending_device_announce_with_security_store(store)
                    .await
                    .map_err(event_loop::StartError::PersistenceFailed)?;
                R::ed_resume(self).await;
            }
            return Ok(address);
        }

        await_in_place!(self.start_fresh_steering_with_security_store(store))
    }

    /// Resume a committed coordinator PAN when available, otherwise form and
    /// persist a fresh one.
    ///
    /// Only parent-capable role types expose this public entry point. A
    /// [`Router`](crate::role::Router) configured as an ordinary router is
    /// rejected before any persisted record or formation state is touched.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_or_resume_coordinator_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.start_or_resume_coordinator_inner(store).await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_or_resume_coordinator_inner<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        if self
            .restore_coordinator_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            return self.resume_formed_network().await;
        }

        self.start_fresh_coordinator_with_security_store(store)
            .await
    }

    /// Resume a router-owned distributed PAN or form a fresh one.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_or_resume_distributed_network_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        if self
            .restore_distributed_network_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            return self.resume_formed_network().await;
        }
        self.start_fresh_distributed_network_with_security_store(store)
            .await
    }

    /// Resume a committed network when available, otherwise commission a new
    /// one while using the same durable security store.
    ///
    /// Like [`Self::start_with_security_store`], commissioning of a new network
    /// leaves the unique-TCLK handshake pending; drive it via
    /// [`Self::tick_with_security_store`].
    #[inline(never)]
    pub async fn start_or_resume_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.start_or_resume_coordinator_inner(store).await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.start_or_resume_steering_with_security_store(store)
            .await
    }

    pub(crate) fn prepare_joined_identity(&mut self) -> u16 {
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        let ieee = self.bdb.zdo().nwk().nib().ieee_address;
        log::info!("[Runtime] Joined network as 0x{:04X}", addr);

        self.bdb.zdo_mut().set_local_nwk_addr(ShortAddress(addr));
        self.bdb.zdo_mut().set_local_ieee_addr(ieee);

        self.state_dirty = !self.bdb.tclk_exchange_active();
        self.secure_rejoin_retry_at = None;
        addr
    }

    #[inline(never)]
    pub(crate) async fn finish_join(&mut self) -> Result<u16, event_loop::StartError> {
        let addr = self.prepare_joined_identity();
        // Single choke point for the R22 End Device Timeout negotiation: every
        // real join and secured rejoin passes through here, so the initial
        // request cannot be duplicated or forgotten by an individual entry
        // point. The silent persisted resume does *not* call this and uses
        // `resume_end_device_timeout` instead. Dispatched statically so only an
        // `EndDevice` runs (and links) the client negotiation.
        R::ed_begin_negotiation(self).await;
        Ok(addr)
    }

    /// Rejoin a previously-joined network using stored NWK credentials.
    ///
    /// Uses a silent resume approach: restores MAC-layer addresses (PAN ID,
    /// short address, channel) so the device can immediately start polling
    /// its parent and responding to frames without scanning, associating, or
    /// broadcasting Device_annce.
    ///
    /// This avoids the NWK Rejoin Request/Response exchange which some
    /// coordinators (e.g. ZHA/EZSP) handle unreliably. If the parent has
    /// disappeared, the caller should fall back to `start()` for a full
    /// BDB steering join.
    ///
    /// Call `restore_security_state()` first — it sets up NIB, security keys,
    /// and marks `node_is_on_a_network = true`.
    #[inline(never)]
    pub async fn rejoin(&mut self) -> Result<u16, event_loop::StartError> {
        self.rejoin_mode(true).await
    }

    async fn rejoin_mode(
        &mut self,
        resume_end_device: bool,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        log::info!("[Runtime] Resuming on previous network…");
        let addr = self.configure_restored_network().await?;

        // Mark as joined so NWK/ZDO accept frames
        self.bdb.zdo_mut().nwk_mut().set_joined(true);

        // A router must resume MAC router operation before announcing itself:
        // otherwise it advertises a routing device that never starts its
        // receiver or accepts children.
        #[cfg(any(feature = "router", test))]
        self.restore_router_operation().await?;

        // Silent resume keeps the stored parent relationship, so the cheapest
        // keepalive the parent advertised is enough to refresh the child
        // timer — no fresh negotiation is needed. Dispatched statically so only
        // an `EndDevice` runs (and links) the client resume.
        if resume_end_device {
            R::ed_resume(self).await;
        }

        self.state_dirty = true;
        self.secure_rejoin_retry_at = None;
        Ok(addr)
    }

    /// Restart a persisted coordinator PAN without creating a parent
    /// relationship or generating fresh security material.
    ///
    /// [`restore_security_state`](Self::restore_security_state) has already
    /// installed the persisted NWK key and reserved a fresh outgoing-counter
    /// range. This method restores only the MAC coordinator operation and
    /// local addresses. Joining is deliberately closed after reboot until the
    /// application explicitly opens it again.
    #[cfg(any(feature = "router", test))]
    async fn resume_formed_network(&mut self) -> Result<u16, event_loop::StartError> {
        let nib = self.bdb.zdo().nwk().nib();
        let addr = nib.network_address;
        let channel = nib.logical_channel;
        let pan_id = nib.pan_id;
        let parent = nib.parent_address;
        if addr != ShortAddress::COORDINATOR || nib.depth != 0 || parent != ShortAddress(0xFFFF) {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }

        log::info!(
            "[Runtime] Resuming formed PAN=0x{:04X} ch={}",
            pan_id.0,
            channel
        );

        let hw_ieee = match self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_get(zigbee_mac::PibAttribute::MacExtendedAddress)
            .await
        {
            Ok(zigbee_mac::PibValue::ExtendedAddress(address)) => address,
            _ => return Err(event_loop::StartError::InitFailed),
        };
        let restored_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if restored_ieee != [0; 8] && restored_ieee != hw_ieee {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }

        let mac = self.bdb.zdo_mut().nwk_mut().mac_mut();
        mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(channel),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(pan_id),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress::COORDINATOR),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress(0xFFFF)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordExtendedAddress,
            zigbee_mac::PibValue::ExtendedAddress([0; 8]),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociatedPanCoord,
            zigbee_mac::PibValue::Bool(false),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacRxOnWhenIdle,
            zigbee_mac::PibValue::Bool(true),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociationPermit,
            zigbee_mac::PibValue::Bool(false),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_start(zigbee_mac::MlmeStartRequest {
            pan_id,
            channel,
            beacon_order: 15,
            superframe_order: 15,
            pan_coordinator: true,
            battery_life_ext: false,
        })
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;

        {
            let nwk = self.bdb.zdo_mut().nwk_mut();
            nwk.nib_mut().ieee_address = hw_ieee;
            nwk.nib_mut().permit_joining = false;
            nwk.nib_mut().permit_joining_duration = 0;
            nwk.set_joined(true);
        }
        self.bdb
            .zdo_mut()
            .set_local_nwk_addr(ShortAddress::COORDINATOR);
        self.bdb.zdo_mut().set_local_ieee_addr(hw_ieee);
        self.state_dirty = true;
        self.secure_rejoin_retry_at = None;
        Ok(ShortAddress::COORDINATOR.0)
    }

    pub(crate) async fn configure_restored_network(
        &mut self,
    ) -> Result<u16, event_loop::StartError> {
        let nib = self.bdb.zdo().nwk().nib();
        let addr = nib.network_address.0;
        let channel = nib.logical_channel;
        let pan_id = nib.pan_id;
        let parent = nib.parent_address;
        let rx_on_when_idle = self.bdb.zdo().nwk().rx_on_when_idle();

        log::info!(
            "[Runtime] Resume: addr=0x{:04X} PAN=0x{:04X} ch={} parent=0x{:04X}",
            addr,
            pan_id.0,
            channel,
            parent.0
        );

        let mac = self.bdb.zdo_mut().nwk_mut().mac_mut();
        mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(channel),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(PanId(pan_id.0)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress(addr)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordShortAddress,
            zigbee_mac::PibValue::ShortAddress(parent),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociatedPanCoord,
            zigbee_mac::PibValue::Bool(true),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacRxOnWhenIdle,
            zigbee_mac::PibValue::Bool(rx_on_when_idle),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;

        let hw_ieee = match self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_get(zigbee_mac::PibAttribute::MacExtendedAddress)
            .await
        {
            Ok(zigbee_mac::PibValue::ExtendedAddress(address)) => address,
            _ => return Err(event_loop::StartError::InitFailed),
        };
        let restored_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if restored_ieee != [0; 8] && restored_ieee != hw_ieee {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }
        self.bdb.zdo_mut().nwk_mut().nib_mut().ieee_address = hw_ieee;
        self.bdb.zdo_mut().set_local_nwk_addr(ShortAddress(addr));
        self.bdb.zdo_mut().set_local_ieee_addr(hw_ieee);
        log::info!("[Runtime] NIB IEEE set from MAC: {:02X?}", hw_ieee);
        Ok(addr)
    }
}

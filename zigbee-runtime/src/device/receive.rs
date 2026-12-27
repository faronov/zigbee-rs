//! Receive path: MAC indication intake (`receive`, `poll`), the NWK -> APS
//! -> ZDO/ZCL processing of one frame with its replay commit, and the
//! synchronous non-generic helpers it is built from.

use crate::*;

/// Copy an NWK data indication's payload into the receive scratch and extract
/// its routing/security metadata.
///
/// Hoisted out of `process_incoming` as a plain **synchronous, non-generic**
/// helper — it never touches the `MacDriver`, so it is compiled once instead
/// of being monomorphised into every backend's async receive future, the same
/// codegen boundary the synchronous ZCL dispatcher relies on. The two
/// [`NwkIndication`](zigbee_nwk::nlde::NwkIndication) arms differ only in how
/// the payload is stored (borrowed from the MAC buffer vs owned after
/// decryption); folding them into a single copy+unpack removes the duplicated
/// arm from the receive future. Returns `None` when the frame carried no
/// NLDE-DATA payload (a dropped frame), matching the former inline `None` arm.
#[inline(never)]
fn unpack_nwk_indication(
    scratch_nwk: &mut [u8; 128],
    nwk_indication: Option<zigbee_nwk::nlde::NwkIndication<'_>>,
) -> Option<(
    ShortAddress,
    ShortAddress,
    bool,
    zigbee_aps::apsde::IncomingNwkSecurity,
    usize,
)> {
    let nwk = nwk_indication?;
    let (payload, dst, src, security_use, security_source, src_ieee): (
        &[u8],
        ShortAddress,
        ShortAddress,
        bool,
        Option<IeeeAddress>,
        Option<IeeeAddress>,
    ) = match &nwk {
        zigbee_nwk::nlde::NwkIndication::Borrowed(data) => (
            data.payload,
            data.dst_addr,
            data.src_addr,
            data.security_use,
            data.security_source,
            data.src_ieee,
        ),
        zigbee_nwk::nlde::NwkIndication::Owned(data) => (
            data.payload.as_slice(),
            data.dst_addr,
            data.src_addr,
            data.security_use,
            data.security_source,
            data.src_ieee,
        ),
    };
    let len = payload.len().min(scratch_nwk.len());
    scratch_nwk[..len].copy_from_slice(&payload[..len]);
    // The auxiliary security header names the last hop; the NWK header
    // extended source (when present) names the end-to-end originator that
    // APS must authenticate commands such as Update-Device against.
    let mut security = zigbee_aps::apsde::IncomingNwkSecurity::new(security_use, security_source);
    if let Some(originator) = src_ieee {
        security = security.with_originator(originator);
    }
    Some((dst, src, security_use, security, len))
}

/// Extract the APS routing metadata (destination endpoint, cluster and source
/// short address) from a parsed indication and emit the RX trace/log line.
///
/// Like [`unpack_nwk_indication`], this is a synchronous, non-generic step of
/// the receive path, so one `#[inline(never)]` copy is shared by every backend
/// instead of being inlined into each per-`MacDriver` receive future.
/// `profile_id` is only observed by the diagnostic lines, so it is consumed
/// here rather than returned.
#[inline(never)]
fn aps_route_metadata(
    aps_indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
) -> (u8, u16, u16) {
    let dst_ep = aps_indication.dst_endpoint;
    let cluster_id = aps_indication.cluster_id;
    let profile_id = aps_indication.profile_id;
    let src_addr = match aps_indication.src_address {
        ApsAddress::Short(a) => a.0,
        _ => 0,
    };

    rt_trace!(
        "[RT] aps dst_ep={} prof=0x{:04X} cluster=0x{:04X} src=0x{:04X} payload={}",
        dst_ep,
        profile_id,
        cluster_id,
        src_addr,
        aps_indication.payload.len()
    );
    log::info!(
        "[RX] APS dst_ep={} prof=0x{:04X} cluster=0x{:04X} src=0x{:04X} len={}",
        dst_ep,
        profile_id,
        cluster_id,
        src_addr,
        aps_indication.payload.len()
    );
    (dst_ep, cluster_id, src_addr)
}

fn is_device_announce_aps_frame(payload: &[u8]) -> bool {
    let Some((header, _)) = zigbee_aps::frames::ApsHeader::parse(payload) else {
        return false;
    };
    header.frame_control.frame_type == zigbee_aps::frames::ApsFrameType::Data as u8
        && header.dst_endpoint == Some(0)
        && header.cluster_id == Some(zigbee_zdo::DEVICE_ANNCE)
}

/// Validate the operational announcement, not the last relay's identity.
/// NWK authentication can be supplied by a router re-encrypting a broadcast.
fn authenticated_device_announcement(
    indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
    nwk_source: ShortAddress,
    nwk_authenticated: bool,
) -> Option<(IeeeAddress, ShortAddress, u8)> {
    if !nwk_authenticated
        || indication.cluster_id != zigbee_zdo::DEVICE_ANNCE
        || indication.profile_id != 0
        || indication.src_endpoint != 0
        || indication.dst_endpoint != 0
        || indication.payload.len() != 12
    {
        return None;
    }
    let payload = indication.payload;
    let short_address = ShortAddress(u16::from_le_bytes([payload[1], payload[2]]));
    let address: IeeeAddress = payload[3..11].try_into().ok()?;
    if short_address.0 >= 0xFFF8
        || short_address != nwk_source
        || address == [0; 8]
        || address == [0xFF; 8]
    {
        return None;
    }
    Some((address, short_address, payload[11]))
}

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Wait for an incoming MAC frame. Blocks until a frame arrives.
    ///
    /// Use with `select!` and a timer for non-blocking operation:
    /// ```rust,ignore
    /// select! {
    ///     frame = device.receive() => { device.process_incoming(&frame.unwrap()); }
    ///     _ = Timer::after(Duration::from_secs(1)) => { device.tick(1).await; }
    /// }
    /// ```
    pub async fn receive(&mut self) -> Result<McpsDataIndication, MacError> {
        // Parent RX slicing (interleaving MAC parent-command servicing with the
        // receive window) exists only in router builds. A non-routing device
        // waits on the MAC directly and never links the parent-command path.
        #[cfg(feature = "router")]
        if self.parent_mode_active() {
            return self.receive_timeout(Self::PARENT_RX_SLICE_US).await;
        }
        self.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .mcps_data_indication()
            .await
    }

    /// Wait for an incoming MAC frame for at most `timeout_us`.
    ///
    /// Parent-mode command servicing runs before and after the bounded RX
    /// window, matching [`Self::receive`] while allowing an application to
    /// shorten the slice when [`event_loop::TickResult::RunAgain`] requests an
    /// earlier runtime deadline. The parent servicing is dispatched statically
    /// through the role, so only a router monomorphization links (and runs) it.
    ///
    /// Persistent parents must [`refresh_security_state`](Self::refresh_security_state)
    /// immediately before this call and not enter RX if that checkpoint fails:
    /// either parent-service batch may transmit secured indirect data using a
    /// fresh reserved NWK counter. This method has no store and cannot reserve
    /// counters itself. Refreshing a reservation does not release a pending
    /// receive-side activation; its snapshot and replay commit remain required.
    ///
    /// With `host-wake`, [`host_wake::signal`](crate::host_wake::signal)
    /// ends the data-indication wait between the two parent batches early,
    /// as `MacError::NoData`, on a MAC whose wait may be dropped
    /// ([`MacDriver::data_indication_wait_cancel_safe`]).
    pub async fn receive_timeout(
        &mut self,
        timeout_us: u32,
    ) -> Result<McpsDataIndication, MacError> {
        // Parent-command servicing is dispatched statically through the role:
        // only a `Router` monomorphization materializes the servicing future,
        // and it self-gates on `parent_mode_active`. A relay/end device is a
        // compile-time no-op here, so no parent future is instantiated.
        R::run_role_parent_servicing(self).await;
        let mac = self.bdb.zdo_mut().aps_mut().nwk_mut().mac_mut();
        // An NCP's host link ends the idle wait between the two parent
        // batches early (`host_wake`): only this data-indication wait, never
        // a MAC procedure window, and only where dropping it is safe.
        #[cfg(feature = "host-wake")]
        let result = {
            let wake = mac.data_indication_wait_cancel_safe();
            let wait = mac.mcps_data_indication_service_timeout(timeout_us);
            crate::host_wake::UntilSignalled::new(wait, wake).await
        };
        #[cfg(not(feature = "host-wake"))]
        let result = mac.mcps_data_indication_service_timeout(timeout_us).await;
        R::run_role_parent_servicing(self).await;
        result
    }

    /// Poll the parent for pending data (Sleepy End Device).
    ///
    /// Sends a MAC Data Request to the coordinator/parent and returns
    /// any queued frame. Returns `None` if no data is pending.
    /// After calling this, feed the result into `process_incoming()`.
    ///
    /// A completed poll also refreshes the R22 End Device Timeout keepalive
    /// deadline — unless the parent advertised *only* End Device Timeout
    /// Request keepalive, in which case a poll does not reset its child timer
    /// and must not postpone the next request either.
    ///
    /// This is the joined device's poll ([`MacDriver::mlme_poll_joined`]):
    /// an empty answer is not repeated with the extended source address.
    /// Join and rejoin poll through BDB/NWK, which keep that fallback for
    /// frames a parent queues by EUI-64 (Rejoin Response, join
    /// Transport-Key); a parent that lost this child is recovered by the
    /// keepalive / End Device Timeout failure path and its secured rejoin.
    pub async fn poll(&mut self) -> Result<Option<McpsDataIndication>, MacError> {
        // Any application-driven parent poll also satisfies a pending forced
        // End Device Timeout poll. Clear that request before touching the MAC
        // so the following runtime tick cannot issue a duplicate poll.
        let _ = R::ed_take_forced_poll(self);
        let frame = match self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_poll_joined()
            .await
        {
            Ok(frame) => frame,
            Err(error) => {
                // The MAC now distinguishes an ACKed-but-empty poll (`Ok(None)`)
                // from a poll that exhausted retries with no MAC ACK (this
                // `Err`, e.g. `NoAck`): the parent is silent. Feed the bounded
                // consecutive-failure counter — this is the single choke point
                // every poll passes through (forced keepalive, automatic sleepy,
                // and application-driven OTA fast polls via the public API), so
                // a silently-stalled parent drives the existing storm-guarded
                // secure-rejoin recovery regardless of what issued the poll. The
                // hook is inert on non-end-device roles.
                log::debug!("[Runtime] Poll to parent failed: {:?}", error);
                // Pace the retry with a bounded back-off. Without this a
                // failed poll left `last_poll_ms` untouched, so every tick
                // re-polled immediately and the retry rate (and battery drain)
                // depended on the caller's tick rate — notably while a secure
                // rejoin is pending, when the failure counter stops advancing.
                self.power.record_failed_poll(self.power_now_ms);
                R::ed_note_forced_poll_result(self, Err(error));
                return Err(error);
            }
        };
        self.power.record_poll(self.power_now_ms);
        R::ed_note_poll(self);
        // An acknowledged poll (empty or not) proves the parent is reachable and
        // clears the consecutive-failure counter.
        R::ed_note_forced_poll_result(self, Ok(()));
        match frame {
            Some(frame) => {
                self.power.record_activity(self.power_now_ms);
                if self.bdb.zdo().nwk().mac().holds_received_data() {
                    self.power.poll_again(self.power_now_ms);
                }
                // Wrap the raw poll response in a McpsDataIndication.
                // The parent address comes from NIB; LQI is unknown from poll.
                let parent = self.bdb.zdo().nwk().nib().parent_address;
                let pan_id = self.bdb.zdo().nwk().nib().pan_id;
                let our_addr = self.bdb.zdo().nwk().nib().network_address;
                Ok(Some(McpsDataIndication {
                    src_address: zigbee_types::MacAddress::Short(pan_id, parent),
                    dst_address: zigbee_types::MacAddress::Short(pan_id, our_addr),
                    lqi: 0, // not available from poll
                    payload: frame,
                    security_use: false,
                }))
            }
            None => Ok(None),
        }
    }

    async fn send_pending_aps_ack_if_ready(&mut self) {
        if !self.defer_aps_ack {
            let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
        }
    }

    /// Process an incoming MAC frame through the full stack.
    ///
    /// MAC → NWK → APS → ZDO (endpoint 0) or ZCL (app endpoints).
    /// Async because ZDO handling sends responses directly through the stack.
    ///
    /// Pass registered cluster instances so the runtime can automatically:
    /// - Handle Read/Write/Discover Attributes using cluster attribute stores
    /// - Dispatch cluster-specific commands to `Cluster::handle_command()`
    /// - Sync Groups cluster actions to the APS group table
    #[inline(never)]
    pub async fn process_incoming(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
    ) -> Option<event_loop::StackEvent> {
        let mut volatile_commit = |_| true;
        let event = self
            .process_incoming_with_replay_commit(indication, clusters, &mut volatile_commit, true)
            .await;
        #[cfg(feature = "router")]
        self.service_fragmented_send().await;
        event
    }

    /// Send the next window of an in-flight fragmented transaction as soon as
    /// a received APS ACK released it (R22 §2.2.8.4.5), instead of waiting for
    /// the next maintenance tick, and collect its final confirm.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(crate) async fn service_fragmented_send(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        if aps.fragmented_tx_active() {
            aps.service_fragment_tx().await;
        }
        self.collect_fragmented_send_confirm();
    }

    /// Move a finished fragmented transaction's APSDE-DATA.confirm out of
    /// APS, logging its outcome.
    #[cfg(feature = "router")]
    pub(crate) fn collect_fragmented_send_confirm(&mut self) {
        let Some(confirm) = self.bdb.zdo_mut().aps_mut().take_fragmented_tx_confirm() else {
            return;
        };
        if confirm.status == zigbee_aps::ApsStatus::Success {
            log::info!(
                "[Runtime] Fragmented send counter={} delivered",
                confirm.aps_counter
            );
        } else {
            log::warn!(
                "[Runtime] Fragmented send counter={} failed: {:?}",
                confirm.aps_counter,
                confirm.status
            );
        }
        self.fragmented_send_confirm = Some(confirm);
    }

    /// Final delivery result of the last fragmented
    /// [`send_zcl_frame`](Self::send_zcl_frame): `SUCCESS` once every block
    /// was acknowledged, `NO_ACK` after the retries ran out. `None` while the
    /// transaction is in flight or after the result was taken.
    #[cfg(feature = "router")]
    pub fn take_fragmented_send_confirm(&mut self) -> Option<zigbee_aps::apsde::ApsdeDataConfirm> {
        self.fragmented_send_confirm.take()
    }

    pub(crate) async fn process_incoming_with_replay_commit<F>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        replay_commit: &mut F,
        release_local_conflict_announcement: bool,
    ) -> Option<event_loop::StackEvent>
    where
        F: FnMut(security_store::PersistentReplayCounter) -> bool,
    {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Dropping frame while a binding transaction is pending");
            return None;
        }
        let mac_payload = indication.payload.as_slice();

        // Green Power data frames (NWK protocol version 3) bypass the Zigbee
        // NWK layer, which only speaks protocol version 2.
        #[cfg(all(feature = "green-power", not(feature = "green-power-bidirectional")))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            self.gp_receive_gpdf(indication);
            // Combo: the sink's translation of a GPDF heard directly.
            #[cfg(feature = "green-power-sink")]
            return self.gp_sink_deliver(clusters);
            #[cfg(not(feature = "green-power-sink"))]
            return None;
        }
        // A bidirectional GPD listens gpTxOffset after this GPDF; the
        // TempMaster reply goes out from here, before any other work of the
        // event loop (persistence, reporting) can delay it.
        #[cfg(all(
            feature = "green-power-bidirectional",
            not(feature = "green-power-sink")
        ))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            if let Some(downlink) = self.gp_receive_gpdf_bidirectional(indication) {
                self.gp_send_downlink(downlink).await;
            }
            return None;
        }
        // Combo TempMaster: the reply goes out before the proxy and the sink
        // process the GPDF (the sink's commissioning work and its logging
        // cost more than the 20 ms gpTxOffset on hardware).
        #[cfg(all(feature = "green-power-bidirectional", feature = "green-power-sink"))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            if let Some(downlink) = self.gp_downlink_first(indication) {
                self.gp_send_downlink(downlink).await;
            }
            self.gp_receive_gpdf(indication);
            // Combo: the sink's translation of a GPDF heard directly.
            return self.gp_sink_deliver(clusters);
        }

        // NWK layer: header parsing, broadcast eligibility, BTR/relay for
        // routing devices, replay checks, decryption and NWK command
        // dispatch all live in the shared NWK implementation. The runtime
        // only routes the outcome onwards — it must not duplicate the
        // security-counter check/commit sequence.
        // The MAC source address is the neighbour that actually transmitted
        // this frame. NWK routing state is hop by hop — a propagated Route
        // Request still carries the *originator* in its NWK header — so the
        // previous hop has to travel with the frame into the NWK layer or the
        // next hops installed from it would name a device several hops away.
        let previous_hop = match indication.src_address {
            zigbee_types::MacAddress::Short(_, addr) if addr.0 < 0xFFF8 => Some(addr),
            // Extended or broadcast MAC source: unknown short address, so the
            // NWK layer falls back to the NWK source address.
            _ => None,
        };

        if previous_hop == Some(self.bdb.zdo().nwk().nib().parent_address) {
            R::ed_note_parent_heard(self);
        }

        let negotiates_timeout = self.negotiates_end_device_timeout();
        let timeout_before = negotiates_timeout.then(|| self.end_device_timeout_snapshot());

        let (nwk_indication, command_outcome) = {
            let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
            // Incoming NWK replay floors are RAM-only: the NWK replay table
            // records them and nothing is written to the security store.
            let mut commit = |_| true;
            let nwk_indication =
                await_out_of_line!(nwk.process_incoming_nwk_frame_from_with_replay_commit(
                    mac_payload,
                    indication.lqi,
                    previous_hop,
                    &mut commit,
                ));
            // Collected in the same borrow as the call that produced it: the
            // NWK layer clears this slot per frame, so nothing stale can leak
            // into a later frame.
            (nwk_indication, nwk.take_command_outcome())
        };

        // An End Device Timeout Response (0x0C) changes NIB state only and
        // deliberately reports no lifecycle outcome, so the client lifecycle
        // is driven from the before/after difference. This also covers the
        // negotiation reset a Leave performs. Dispatched statically so only an
        // `EndDevice` runs (and links) the client-side apply.
        if let Some(before) = timeout_before {
            R::ed_apply_timeout_change(self, before).await;
        }

        // NWK commands never carry an NLDE-DATA payload; a lifecycle outcome
        // is the whole result of the frame.
        if let Some(command) = command_outcome {
            let event = self.handle_nwk_command_outcome(command).await;
            // The storeless path commits the NWK replay floor immediately in
            // `process_incoming_nwk_frame_from_with_replay_commit`, so it may
            // release a pending local address-conflict announcement before the
            // rejoin event escapes. The store-backed caller defers the same
            // release until it has committed its snapshot and replay floor.
            if release_local_conflict_announcement
                && matches!(event, Some(event_loop::StackEvent::RejoinRequested))
            {
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .complete_pending_end_device_conflict_announcement()
                    .await;
            }
            return event;
        }

        let (dst, src, nwk_security, incoming_nwk_security, len) = {
            let scratch_nwk = unsafe { &mut *self.scratch.nwk.get() };
            match unpack_nwk_indication(scratch_nwk, nwk_indication) {
                Some(v) => v,
                None => {
                    rt_trace!("[RT] nwk_rx=dropped len={}", mac_payload.len());
                    return None;
                }
            }
        };

        let buf = unsafe { &*self.scratch.nwk.get() };
        let defer_device_announce_replay = is_device_announce_aps_frame(&buf[..len]);
        let defer_binding = self.defer_aps_ack
            && self.binding_persistence.enabled
            && binding_persistence::is_binding_request(&buf[..len]);

        rt_trace!(
            "[RT] nwk src=0x{:04X} dst=0x{:04X} sec={} len={}",
            src.0,
            dst.0,
            nwk_security as u8,
            len
        );
        log::info!(
            "[RX] NWK data src=0x{:04X} dst=0x{:04X} sec={} len={}",
            src.0,
            dst.0,
            nwk_security,
            len
        );

        if matches!(
            self.pending_nwk_lifecycle_replay(),
            Some((_, zigbee_nwk::nlde::NwkLifecyclePersistence::LocalData))
        ) && !defer_device_announce_replay
            && !defer_binding
        {
            self.complete_pending_nwk_lifecycle_replay().await;
        }

        // APS decryption buffer (for APS-secured frames like Transport Key)
        let aps_decrypt_buf = unsafe { &mut *self.scratch.aps.get() };

        // APS layer: parse APS header
        let received = {
            let aps = self.bdb.zdo_mut().aps_mut();
            let mut commit =
                |counter| replay_commit(security_store::PersistentReplayCounter::Aps(counter));
            let indication = aps.process_incoming_aps_frame_with_data_persistence(
                &buf[..len],
                src,
                dst,
                indication.lqi,
                incoming_nwk_security,
                aps_decrypt_buf,
                defer_binding,
                &mut commit,
            );
            #[cfg(feature = "router")]
            let tunnel = aps.take_pending_tunnel();
            #[cfg(feature = "router")]
            let security_indication = aps.take_pending_security_indication();
            let local_remove_device = aps.take_local_remove_device();
            #[cfg(feature = "router")]
            {
                (indication, tunnel, security_indication, local_remove_device)
            }
            #[cfg(not(feature = "router"))]
            {
                (indication, local_remove_device)
            }
        };
        #[cfg(feature = "router")]
        let (aps_indication, pending_tunnel, pending_security_indication, local_remove_device) =
            received;
        #[cfg(not(feature = "router"))]
        let (aps_indication, local_remove_device) = received;
        #[cfg(feature = "router")]
        if let Some(tunnel) = pending_tunnel {
            // A Tunnel command is an APS *command* frame like any other, so if
            // it asked for an acknowledgement the APS layer queued one. Flush
            // it before forwarding: the acknowledgement precedes the resulting
            // application action (R22 §2.2.5.1), and this path returns early,
            // so leaving the single pending-ACK slot occupied would either
            // acknowledge the Tunnel with the APS counter of an unrelated later
            // frame or drop the acknowledgement entirely — either way the Trust
            // Center keeps retransmitting the tunnelled key. `send_pending_aps_ack`
            // takes the slot, so this can never send it twice.
            self.send_pending_aps_ack_if_ready().await;
            if let Err(error) = self.bdb.zdo_mut().aps_mut().forward_tunnel(&tunnel).await {
                log::warn!("[Runtime] APS Tunnel forwarding failed: {:?}", error);
            }
            return None;
        }
        #[cfg(feature = "router")]
        if let Some(indication) = pending_security_indication {
            self.send_pending_aps_ack_if_ready().await;
            return Some(event_loop::StackEvent::ApsSecurityIndication(indication));
        }
        if local_remove_device {
            if self.defer_aps_ack {
                self.trust_center_removal_pending = true;
            } else {
                self.send_pending_aps_ack_if_ready().await;
                if self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .nlme_leave(false)
                    .await
                    .is_err()
                {
                    let _ = self.bdb.zdo_mut().nlme_reset(false);
                }
                self.mark_left();
            }
            return Some(event_loop::StackEvent::LeaveRequested);
        }
        let aps_indication = match aps_indication {
            Some(v) => v,
            None => {
                rt_trace!("[RT] aps_process=none");
                // An APS *command* frame never produces a data indication, and
                // neither does a duplicate that was dropped after its
                // acknowledgement was regenerated (R22 §2.2.4.1.3). Either way
                // the acknowledgement that was queued has to be flushed here or
                // it would be left for an unrelated later frame.
                self.send_pending_aps_ack_if_ready().await;
                return None;
            }
        };

        // Route by destination endpoint. Reading the metadata and emitting the
        // RX trace/log line is a synchronous, `MacDriver`-independent step, so
        // it runs in the shared `#[inline(never)]` `aps_route_metadata` helper
        // kept out of the per-backend receive future.
        let (dst_ep, cluster_id, src_addr) = aps_route_metadata(&aps_indication);
        // Network activity for a sleepy application's poll policy: an
        // accepted unicast APS data frame. APS acknowledgements, commands and
        // duplicates never reach this point; group and broadcast frames are
        // not a peer talking to this device.
        if dst.0 < 0xFFF8 {
            self.power.record_inbound_unicast();
        }

        // Send APS ACK now if the incoming frame requested one. This must happen for *every* endpoint (ZDO and application clusters alike),
        // not just for ZDO — otherwise the coordinator/TC retransmits ZCL Read Attributes (e.g. Basic Manufacturer/Model) until the ZHA
        // interview times out, leaving the device as `unk_manufacturer / unk_model` with empty endpoints. Spec: APS sub-layer ACKs precede any application-level response (ZB R22 §2.2.5.1).
        self.send_pending_aps_ack_if_ready().await;
        #[cfg(feature = "host-passthrough")]
        if self.host_passthrough_capture(&aps_indication, indication, src, nwk_security) {
            return None;
        }

        if dst_ep == 0x00 {
            if defer_binding {
                match self.bdb.zdo_mut().prepare_binding_response(&aps_indication) {
                    Ok(response) => self.binding_persistence.response = response,
                    Err(error) => log::warn!("[Runtime] Invalid binding request: {:?}", error),
                }
                return None;
            }
            let announced = authenticated_device_announcement(&aps_indication, src, nwk_security);
            // Proxies act on every authenticated Device_annce, including the
            // all-ones-IEEE announcements other proxies send for aliases.
            #[cfg(feature = "green-power")]
            if cluster_id == zigbee_zdo::DEVICE_ANNCE && nwk_security {
                self.gp_device_annce(aps_indication.payload);
            }
            if cluster_id == zigbee_zdo::DEVICE_ANNCE && announced.is_none() {
                return None;
            }
            // ZDO endpoint — dispatch to ZDP handler which sends responses
            // directly through the APS layer.
            rt_trace!(
                "[RT] zdo_req cluster=0x{:04X} from=0x{:04X} len={}",
                cluster_id,
                src_addr,
                aps_indication.payload.len()
            );
            log::info!(
                "[Runtime] ZDO request: cluster=0x{:04X} from 0x{:04X} len={}",
                cluster_id,
                src_addr,
                aps_indication.payload.len(),
            );
            if cluster_id == zigbee_zdo::MGMT_LEAVE_REQ
                && self.bdb.zdo().nwk().nib().security_enabled
                && !nwk_security
            {
                log::warn!("[Runtime] Ignoring unsecured Mgmt_Leave_req");
                return None;
            }
            // Classify Mgmt_Leave acceptance before attempting its response.
            // Response delivery is independent: a valid authorized local
            // leave remains accepted even when Mgmt_Leave_rsp cannot be sent.
            let accepted_mgmt_leave = if cluster_id == zigbee_zdo::MGMT_LEAVE_REQ {
                aps_indication.payload.get(1..).and_then(|payload| {
                    self.bdb
                        .zdo()
                        .classify_mgmt_leave_request(ShortAddress(src_addr), payload)
                        .ok()
                        .flatten()
                })
            } else {
                None
            };
            let defer_mgmt_leave_response = self.defer_aps_ack && accepted_mgmt_leave.is_some();
            if self.defer_aps_ack
                && let Some(request) = accepted_mgmt_leave
            {
                self.deferred_mgmt_leave = Some(DeferredMgmtLeave {
                    source: ShortAddress(src_addr),
                    transaction_sequence: aps_indication.payload[0],
                    request,
                });
            }
            if cluster_id == zigbee_zdo::MGMT_PERMIT_JOINING_REQ
                && self.bdb.zdo().nwk().nib().security_enabled
                && !nwk_security
            {
                log::warn!("[Runtime] Ignoring unsecured Mgmt_Permit_Joining_req");
                return None;
            }
            #[cfg(feature = "router")]
            {
                let (allow_remote_policy_change, use_whitelist) = {
                    let attributes = self.bdb.attributes();
                    (
                        attributes.trust_center_allow_remote_policy_change,
                        attributes.trust_center_use_whitelist,
                    )
                };
                self.bdb.zdo_mut().set_trust_center_permit_joining_policy(
                    allow_remote_policy_change,
                    use_whitelist,
                );
            }
            if !defer_mgmt_leave_response {
                match await_out_of_line!(self.bdb.zdo_mut().handle_indication(&aps_indication)) {
                    Ok(()) => {
                        rt_trace!("[RT] zdo_ok cluster=0x{:04X}", cluster_id);
                        log::info!("[Runtime] ZDO OK cluster=0x{:04X}", cluster_id);
                    }
                    Err(e) => {
                        rt_trace!("[RT] zdo_fail cluster=0x{:04X} err={:?}", cluster_id, e);
                        log::warn!("[Runtime] ZDO FAIL cluster=0x{:04X}: {:?}", cluster_id, e,);
                    }
                }
            }
            #[cfg(feature = "router")]
            {
                if let Some(allow_joins) = self.bdb.zdo_mut().take_trust_center_allow_joins_update()
                {
                    self.bdb.attributes_mut().trust_center_allow_joins = allow_joins;
                }
            }

            // Execute every accepted local Mgmt_Leave after its response
            // attempt, whether that attempt succeeded or failed.
            if let Some(request) = accepted_mgmt_leave {
                if defer_mgmt_leave_response {
                    return Some(if request.rejoin {
                        event_loop::StackEvent::RejoinRequested
                    } else {
                        event_loop::StackEvent::Left
                    });
                }
                if request.remove_children {
                    log::info!(
                        "[Runtime] Mgmt_Leave remove-children requested; local leave clears child state"
                    );
                }
                // The accepted request ends this network's interview
                // immediately. Clear before awaiting the leave notification so
                // neither a slow/failed transmission nor the later lifecycle
                // action can leave stale completion visible.
                self.remote_reporting.clear();
                log::info!("[Runtime] Executing NLME-LEAVE after Mgmt_Leave response attempt");
                let leave_result = await_out_of_line!(
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(request.rejoin)
                );
                if request.rejoin {
                    self.bdb.zdo_mut().nwk_mut().set_joined(false);
                    self.reset_identify_clusters();
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    return Some(event_loop::StackEvent::RejoinRequested);
                }
                if leave_result.is_err() {
                    log::warn!(
                        "[Runtime] Mgmt_Leave notification failed; clearing local NWK state"
                    );
                    let _ = self.bdb.zdo_mut().nlme_reset(false);
                }
                self.mark_left();
                return Some(event_loop::StackEvent::Left);
            }

            // A `Device_annce` can reveal an address conflict (R22 §3.6.1.9.2),
            // which the NWK layer parks as a lifecycle outcome exactly as a NWK
            // command does. Collect it here, after ZDO processing, so it is
            // resolved now rather than left in the slot for a later frame.
            if let Some(command) = self.bdb.zdo_mut().nwk_mut().take_command_outcome() {
                #[cfg(feature = "router")]
                let persistence = match command {
                    zigbee_nwk::nlde::NwkCommandOutcome::ChildAddressConflict { .. }
                    | zigbee_nwk::nlde::NwkCommandOutcome::DeviceLeft { .. } => {
                        zigbee_nwk::nlde::NwkLifecyclePersistence::ChildState
                    }
                    _ => zigbee_nwk::nlde::NwkLifecyclePersistence::SecurityState,
                };
                #[cfg(not(feature = "router"))]
                let persistence = zigbee_nwk::nlde::NwkLifecyclePersistence::SecurityState;
                self.bdb
                    .zdo_mut()
                    .nwk_mut()
                    .classify_pending_lifecycle_replay(persistence);
                return self.handle_nwk_command_outcome(command).await;
            }

            if defer_device_announce_replay {
                self.complete_pending_nwk_lifecycle_replay().await;
            }

            // The store-backed wrapper checkpoints security and propagates
            // replay-write failures before exposing this event to TC policy.
            // Admission and router-list journal updates remain outside ZDO.
            return announced.map(|(address, short_address, capabilities)| {
                event_loop::StackEvent::DeviceAnnounced {
                    address,
                    short_address,
                    capabilities,
                }
            });
        }

        // Application endpoint — local ZCL work runs in a synchronous,
        // `MacDriver`-independent dispatcher so the full ZCL command/attribute
        // engine is not monomorphised into every backend's async receive
        // future. It parses the ZCL frame, runs foundation and cluster-specific
        // handling against runtime-local state, and enqueues responses into the
        // shared pending-response queue (drained by `flush_pending_responses`).
        // The only `M`-generic side effects — APS group-table updates and the
        // Finding & Binding Identify collection — are returned as actions and
        // applied here, after the borrow of runtime-local state is released.
        #[cfg(feature = "green-power-sink")]
        self.green_power.set_rx_unicast(
            dst.0 < 0xFFF8 && aps_indication.dst_addr_mode != zigbee_aps::ApsAddressMode::Group,
        );
        #[cfg(feature = "green-power")]
        if self.gp_handle_aps(&aps_indication, src_addr, nwk_security) {
            // Combo: translated GPD commands from a GP Notification.
            #[cfg(feature = "green-power-sink")]
            return self.gp_sink_deliver(clusters);
            #[cfg(not(feature = "green-power-sink"))]
            return None;
        }
        self.dispatch_application_zcl(clusters, &aps_indication, dst_ep, cluster_id, src_addr, dst)
    }
}

#[cfg(test)]
mod receive_stage_helper_tests {
    use super::*;
    use zigbee_nwk::nlde::{NldeDataIndication, NldeDataIndicationOwned, NwkIndication};

    const DST: ShortAddress = ShortAddress(0x1234);
    const SRC: ShortAddress = ShortAddress(0xABCD);
    const SRC_IEEE: IeeeAddress = [1, 2, 3, 4, 5, 6, 7, 8];

    fn borrowed(payload: &[u8]) -> NwkIndication<'_> {
        NwkIndication::Borrowed(NldeDataIndication {
            dst_addr: DST,
            src_addr: SRC,
            payload,
            lqi: 200,
            security_use: true,
            security_source: Some(SRC_IEEE),
            src_ieee: None,
        })
    }

    fn owned(payload: &[u8]) -> NwkIndication<'static> {
        NwkIndication::Owned(NldeDataIndicationOwned {
            dst_addr: DST,
            src_addr: SRC,
            payload: heapless::Vec::from_slice(payload).unwrap(),
            lqi: 200,
            security_use: true,
            security_source: Some(SRC_IEEE),
            src_ieee: None,
        })
    }

    /// The `Borrowed` (unsecured, MAC-buffer) and `Owned` (decrypted) arms must
    /// stage identical scratch bytes and identical metadata — the whole point
    /// of folding the two former inline arms into one helper.
    #[test]
    fn borrowed_and_owned_unpack_identically() {
        let data = [0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02];
        let mut buf_b = [0u8; 128];
        let mut buf_o = [0u8; 128];

        let rb = unpack_nwk_indication(&mut buf_b, Some(borrowed(&data))).unwrap();
        let ro = unpack_nwk_indication(&mut buf_o, Some(owned(&data))).unwrap();

        assert_eq!(rb, ro);
        assert_eq!(
            rb,
            (
                DST,
                SRC,
                true,
                zigbee_aps::apsde::IncomingNwkSecurity::new(true, Some(SRC_IEEE)),
                data.len()
            )
        );
        assert_eq!(&buf_b[..data.len()], &data[..]);
        assert_eq!(buf_b, buf_o);
    }

    /// The NWK header extended source (the end-to-end originator) is handed
    /// to APS separately from the auxiliary-header last hop, so Update-Device
    /// and other originator-checked commands relayed through a router are
    /// attributed to the right device.
    #[test]
    fn nwk_header_extended_source_becomes_the_aps_originator() {
        const ORIGINATOR: IeeeAddress = [9, 9, 9, 9, 9, 9, 9, 9];
        let data = [0x01];
        let mut buf = [0u8; 128];
        let mut indication = borrowed(&data);
        if let NwkIndication::Borrowed(ind) = &mut indication {
            ind.src_ieee = Some(ORIGINATOR);
        }

        let (_, _, _, security, _) = unpack_nwk_indication(&mut buf, Some(indication)).unwrap();

        assert_eq!(
            security,
            zigbee_aps::apsde::IncomingNwkSecurity::new(true, Some(SRC_IEEE))
                .with_originator(ORIGINATOR)
        );
    }

    /// A payload larger than the 128-byte NWK scratch is clamped to the buffer
    /// capacity, exactly as the former inline `min(len, buf.len())` did.
    #[test]
    fn payload_is_truncated_to_scratch_capacity() {
        let data = [0x5A; 200];
        let mut buf = [0u8; 128];

        let r = unpack_nwk_indication(&mut buf, Some(borrowed(&data))).unwrap();

        assert_eq!(r.4, 128);
        assert_eq!(buf, [0x5A; 128]);
    }

    /// A frame that yielded no NLDE-DATA payload (the former inline `None` arm)
    /// stays a drop and leaves the scratch untouched.
    #[test]
    fn none_indication_yields_none() {
        let mut buf = [0u8; 128];
        assert!(unpack_nwk_indication(&mut buf, None).is_none());
        assert_eq!(buf, [0u8; 128]);
    }
}

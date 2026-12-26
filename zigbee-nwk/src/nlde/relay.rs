//! Unicast relaying: forwarding, source-routed frames, route records, and
//! relay failures with their Network Status reports.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Relay a NWK frame (router/coordinator duty).
    ///
    /// `payload` is the authenticated plaintext NWK payload produced by
    /// [`NwkLayer::authenticate_incoming`] (or the frame's own plaintext when
    /// it was unsecured). Secured frames are rebuilt and re-secured with this
    /// device's key material by [`NwkLayer::build_nwk_frame`]: the NWK header
    /// is CCM* additional authenticated data, so forwarding the original
    /// ciphertext under a mutated header would fail the MIC at the next hop.
    #[cfg(feature = "router")]
    pub(super) async fn relay_frame(
        &mut self,
        header: &NwkHeader,
        payload: &[u8],
        previous_hop: ShortAddress,
    ) -> Result<(), NwkStatus> {
        // Decrement radius
        let new_radius = header.radius.saturating_sub(1);
        if new_radius == 0 {
            return Ok(()); // TTL expired
        }

        // ── Source routing: use relay list instead of routing table ──
        if header.source_route.is_some() {
            return self
                .relay_frame_source_routed(header, payload, new_radius)
                .await;
        }

        let is_many_to_one_status = header.frame_control.frame_type == NwkFrameType::Command as u8
            && payload.first() == Some(&(NwkCommandId::NetworkStatus as u8))
            && crate::frames::NetworkStatusCommand::parse(payload.get(1..).unwrap_or_default())
                .is_some_and(|status| {
                    status.status_code
                        == crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE
                });
        let route_is_many_to_one = self
            .routing
            .get_entry(header.dst_addr)
            .is_some_and(|route| route.many_to_one);
        if self.awaits_many_to_one(header.dst_addr) && !is_many_to_one_status {
            return Err(NwkStatus::RouteError);
        }

        // Determine next hop for the final destination. A many-to-one failure
        // notification is the one exception: if the failed route is already
        // gone, R22 sends it through a random router neighbor.
        let next_hop = if is_many_to_one_status {
            match self.resolve_next_hop(header.dst_addr) {
                Ok(next_hop) => next_hop,
                Err(_) => self
                    .random_router_neighbor(Some(previous_hop), None)
                    .ok_or(NwkStatus::RouteError)?,
            }
        } else {
            // A frame is never handed back to the hop it came from: that is a
            // routing loop, and the parent standing in for a route to the
            // coordinator could otherwise bounce it until its radius ends.
            match self.resolve_next_hop(header.dst_addr) {
                Ok(next_hop) if next_hop != previous_hop => next_hop,
                result => {
                    self.handle_unroutable_relay(header).await;
                    return Err(result.err().unwrap_or(NwkStatus::RouteError));
                }
            }
        };

        // R22 §3.6.3.3: a relay without a routing-table entry discovers a
        // route when the frame allows it; this frame meanwhile takes the
        // best-effort direct hop.
        if header.frame_control.discover_route != 0
            && self.direct_hop_unconfirmed(header.dst_addr, next_hop)
            && !self.routing.has_active_discovery(header.dst_addr)
        {
            let _ = self.discover_route(header.dst_addr).await;
        }

        // A parent forwarding its direct end-device child's data over a
        // many-to-one route originates a Route Record on the child's behalf
        // before the data frame. The record starts with this parent as relay
        // and carries the child's short and IEEE identities in the NWK header.
        // A high-RAM concentrator keeps the path: one record per child until
        // the next MTORR (`NeighborEntry::route_recorded`); a low-RAM one
        // gets a record before every frame, and so do several, because the
        // child's mark does not say which of them has its path.
        if route_is_many_to_one
            && header.frame_control.frame_type == NwkFrameType::Data as u8
            && previous_hop == header.src_addr
        {
            let every_frame = self
                .routing
                .get_entry(header.dst_addr)
                .is_none_or(|route| route.route_record_every_frame)
                || self.routing.has_several_concentrators();
            let child_ieee = self
                .neighbors
                .find_by_short(header.src_addr)
                .filter(|neighbor| neighbor.relationship == crate::neighbor::Relationship::Child)
                .filter(|neighbor| {
                    neighbor.device_type == crate::neighbor::NeighborDeviceType::EndDevice
                })
                .filter(|neighbor| every_frame || !neighbor.route_recorded)
                .map(|neighbor| neighbor.ieee_address);
            if let Some(child_ieee) = child_ieee {
                match self
                    .send_route_record_from(
                        header.dst_addr,
                        header.src_addr,
                        child_ieee,
                        &[self.nib.network_address],
                    )
                    .await
                {
                    Ok(()) => {
                        if !every_frame
                            && let Some(child) = self.neighbors.find_by_short_mut(header.src_addr)
                        {
                            child.route_recorded = true;
                        }
                    }
                    // A failed Route Record is discarded silently at the
                    // protocol level (the next frame of the child tries
                    // again). The child's data remains an independent relay
                    // attempt and must not be lost with it.
                    Err(error) => log::warn!(
                        "[NWK] Child Route Record to 0x{:04X} failed: {:?}",
                        header.dst_addr.0,
                        error,
                    ),
                }
            }
        }

        // Rebuild the frame with the decremented radius
        let mut relay_header = header.clone();
        relay_header.radius = new_radius;
        let mut relay_buf = [0u8; MAX_NWK_FRAME];
        let total = self.build_nwk_frame(&relay_header, payload, &mut relay_buf)?;

        // Sleeping children receive one queued NWK frame after each matching
        // MAC Data Request. Queue first, then arm ACK Frame Pending; rollback
        // the exact slot if the MAC cannot remember this child.
        if self.is_sleepy_child(next_hop) {
            return self.enqueue_indirect_for_child(next_hop, &relay_buf[..total]);
        }

        let msdu_handle = self.nib.next_seq();
        let request = self.hop_request(next_hop, &relay_buf[..total], msdu_handle);
        let mut mac_result = self.mac.mcps_data(request).await.map(drop);

        // A failed link (R22 §3.6.3.7) is penalised, and a routing-table
        // alternative to a failed direct hop is tried before the originator
        // is told that there is no route.
        let mut failed_hop = next_hop;
        if !is_many_to_one_status
            && let Some(alternate) = self.noack_alternate(mac_result, header.dst_addr, next_hop)
            && alternate != previous_hop
        {
            let request = self.hop_request(alternate, &relay_buf[..total], msdu_handle);
            mac_result = self.mac.mcps_data(request).await.map(drop);
            failed_hop = alternate;
        }

        // ── Route repair: if MAC TX fails, handle relay failure ──
        if mac_result.is_err() && is_many_to_one_status {
            // A failed status relay is retried through another random router
            // neighbor. Never answer a failed Network Status with another
            // Network Status.
            if let Some(alternate) = self.random_router_neighbor(Some(previous_hop), Some(next_hop))
                && self
                    .mac
                    .mcps_data(McpsDataRequest {
                        src_addr_mode: AddressMode::Short,
                        dst_address: MacAddress::Short(self.nib.pan_id, alternate),
                        payload: &relay_buf[..total],
                        msdu_handle: self.nib.next_seq(),
                        tx_options: TxOptions {
                            ack_tx: true,
                            ..Default::default()
                        },
                    })
                    .await
                    .is_ok()
            {
                return Ok(());
            }
            return Err(NwkStatus::RouteError);
        }

        if mac_result.is_err() {
            if !channel_busy(&mac_result) {
                self.handle_relay_failure(header, failed_hop, false);
            }
            return Err(NwkStatus::RouteError);
        }

        // The hop acknowledged the frame: the route carrying it is in use.
        self.routing.note_used(header.dst_addr, failed_hop);
        Ok(())
    }

    /// R22 §3.6.3.3: a router asked to relay a unicast it has no route for
    /// initiates route discovery when the frame permits it; otherwise (or if
    /// discovery cannot start) it tells the originator with a Network Status
    /// "no route available" so the originator can repair the route itself.
    /// The frame is not buffered pending discovery; the originator's
    /// retransmission uses the repaired route.
    #[cfg(feature = "router")]
    async fn handle_unroutable_relay(&mut self, header: &NwkHeader) {
        let destination = header.dst_addr;
        if !is_unicast_address(destination) || header.src_addr == self.nib.network_address {
            return;
        }
        if header.frame_control.discover_route != 0
            && (self.routing.has_active_discovery(destination)
                || self.discover_route(destination).await.is_ok())
        {
            return;
        }
        let pending = crate::PendingNetworkStatus {
            destination: header.src_addr,
            status_code: crate::frames::NetworkStatusCommand::NO_ROUTE_AVAILABLE,
            failed_destination: destination,
            next_hop: None,
        };
        if self.pending_route_errors.push(pending).is_err() {
            log::warn!("[NWK] Network Status queue full");
        }
    }

    /// Refresh (or learn) the neighbour that transmitted an authenticated
    /// frame (R22 §3.6.1.5, §3.6.3.1).
    ///
    /// An existing entry folds the frame's LQI into its average and has its
    /// age reset. An unknown transmitter is only added when it is provably a
    /// router: it relayed or rebroadcast the frame (MAC source differs from
    /// the NWK source — only routers forward), or the frame is a Link Status,
    /// Route Request or Route Reply, which only routers send. Its IEEE
    /// address must be authenticated: NWK security is hop by hop, so the
    /// auxiliary header names the transmitter; on an unsecured network only
    /// a directly sent frame's source IEEE address can name it. A known IEEE
    /// address heard from another short address has moved there: it goes
    /// through [`crate::NwkLayer::update_address_map`], exactly like a
    /// `Device_annce`.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(super) fn observe_transmitting_neighbor(
        &mut self,
        header: &NwkHeader,
        hop: ShortAddress,
        lqi: u8,
        security_source: Option<IeeeAddress>,
        command_id: Option<u8>,
    ) {
        if !self.can_route() || !is_unicast_address(hop) || hop == self.nib.network_address {
            return;
        }
        if let Some(entry) = self.neighbors.find_by_short_mut(hop) {
            if security_source.is_none_or(|ieee| ieee == entry.ieee_address) {
                entry.observe_frame(lqi);
                entry.age = 0;
            }
            return;
        }
        let direct = hop == header.src_addr;
        let router_command = matches!(
            command_id.and_then(NwkCommandId::from_u8),
            Some(NwkCommandId::LinkStatus | NwkCommandId::RouteRequest | NwkCommandId::RouteReply)
        );
        if direct && !router_command {
            return;
        }
        let ieee = match security_source {
            Some(ieee) => ieee,
            None if !self.nib.security_enabled && direct => match header.src_ieee {
                Some(ieee) => ieee,
                None => return,
            },
            None => return,
        };
        if ieee == [0; 8] || ieee == [0xFF; 8] || ieee == self.nib.ieee_address {
            return;
        }
        if self.neighbors.find_by_ieee(&ieee).is_some() {
            // The authenticated transmitter now uses `hop`: the same IEEE
            // address announced there (R22 §2.4.3.1.11), so a missed
            // Device_annce does not leave a moved router behind.
            self.update_address_map(hop, ieee);
            if self.neighbors.find_by_ieee(&ieee).is_some() {
                return;
            }
        }
        let mut entry = crate::neighbor::NeighborEntry::new_from_annce(hop, ieee);
        entry.device_type = if hop == ShortAddress::COORDINATOR {
            crate::neighbor::NeighborDeviceType::Coordinator
        } else {
            crate::neighbor::NeighborDeviceType::Router
        };
        entry.rx_on_when_idle = true;
        entry.relationship = crate::neighbor::Relationship::Sibling;
        entry.observe_frame(lqi);
        if self.neighbors.add_or_update(entry).is_ok() {
            log::debug!("[NWK] Learned router neighbor 0x{:04X}", hop.0);
        }
    }

    /// Whether `addr` is a child of ours that sleeps, and therefore can only
    /// be reached through indirect (polled) delivery.
    ///
    /// [`crate::neighbor::NeighborEntry::new_from_annce`] leaves
    /// `rx_on_when_idle` false for every device that merely announced itself,
    /// so that flag alone would classify arbitrary siblings and unknown
    /// announced neighbours as sleepy children. Only a device that joined
    /// through us — where the capability information came from its own
    /// Association Request — is treated as one; everything else is relayed
    /// directly.
    #[cfg(feature = "router")]
    pub(super) fn is_sleepy_child(&self, addr: ShortAddress) -> bool {
        self.neighbors.find_by_short(addr).is_some_and(|neighbor| {
            !neighbor.rx_on_when_idle
                && matches!(
                    neighbor.relationship,
                    crate::neighbor::Relationship::Child
                        | crate::neighbor::Relationship::UnauthenticatedChild
                )
        })
    }

    /// Relay a frame using source routing (relay list in NWK header).
    #[cfg(feature = "router")]
    pub(super) async fn relay_frame_source_routed(
        &mut self,
        header: &NwkHeader,
        payload: &[u8],
        new_radius: u8,
    ) -> Result<(), NwkStatus> {
        let our_addr = self.nib.network_address;
        let sr = header
            .source_route
            .as_ref()
            .ok_or(NwkStatus::InvalidParameter)?;
        let previous_index = sr.relay_index;

        // Find next hop from source route relay list.
        // The relay list is destination-nearest first and `relay_index` names
        // this relay. Decrement it to advance toward the destination.
        let (mut next_hop, new_index) = process_source_route(sr, our_addr, header.dst_addr)?;
        // R22 §3.6.3.3.2: a relay whose end-device child is the destination
        // unicasts the frame to it, whatever relays the list still names (a
        // path recorded before the child moved under this parent).
        if next_hop != header.dst_addr && self.is_end_device_child(header.dst_addr) {
            next_hop = header.dst_addr;
        }

        // A source-routed response proves that a route-record-capable
        // concentrator has the reverse path. Clear the one-shot Route Record
        // requirement on the route back to that concentrator; low-RAM
        // concentrators keep it armed through `route_record_every_frame`.
        self.routing.clear_route_record_required(header.src_addr);

        // Build new header with updated source route. Both mutable fields are
        // applied before the frame is (re-)secured, because the header is part
        // of the CCM* authenticated data.
        let mut relay_header = header.clone();
        relay_header.radius = new_radius;
        if let Some(ref mut relay_sr) = relay_header.source_route {
            relay_sr.relay_index = new_index;
        }

        let mut relay_buf = [0u8; MAX_NWK_FRAME];
        let total = self.build_nwk_frame(&relay_header, payload, &mut relay_buf)?;

        if self.is_sleepy_child(next_hop) {
            return self.enqueue_indirect_for_child(next_hop, &relay_buf[..total]);
        }

        log::debug!(
            "[NWK] Source-route relay: next_hop=0x{:04X} index={}→{}",
            next_hop.0,
            previous_index,
            new_index,
        );

        let mac_result = self
            .mac
            .mcps_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: MacAddress::Short(self.nib.pan_id, next_hop),
                payload: &relay_buf[..total],
                msdu_handle: self.nib.next_seq(),
                tx_options: TxOptions {
                    ack_tx: true,
                    ..Default::default()
                },
            })
            .await;

        if mac_result.is_err() {
            if !channel_busy(&mac_result) {
                self.handle_relay_failure(header, next_hop, true);
            }
            return Err(NwkStatus::RouteError);
        }

        Ok(())
    }

    /// Relay a Route Record, appending this device to its relay list.
    ///
    /// A Route Record exists to record the path a device's traffic takes to a
    /// concentrator, which then source-routes back over it. Relaying it
    /// unchanged would hand the concentrator a path missing every router
    /// between the originator and itself, so each authenticated intermediate
    /// router appends its own short address and increments the relay count.
    ///
    /// `payload` is the authenticated plaintext NWK command payload —
    /// `[command id, relay count, relay addresses...]`. The rebuilt frame
    /// keeps the originator's NWK source address, destination and sequence
    /// number, decrements the radius and is re-secured hop by hop by
    /// [`NwkLayer::build_nwk_frame`] with this device's own IEEE address and a
    /// fresh durable frame counter, exactly like any other relay.
    #[cfg(feature = "router")]
    pub(super) async fn relay_route_record(
        &mut self,
        header: &NwkHeader,
        payload: &[u8],
    ) -> Result<(), NwkStatus> {
        let new_radius = header.radius.saturating_sub(1);
        if new_radius == 0 {
            return Ok(()); // TTL expired
        }

        // Skip the command identifier the caller matched on.
        let body = payload.get(1..).ok_or(NwkStatus::InvalidParameter)?;
        let relay_count = *body.first().ok_or(NwkStatus::InvalidParameter)? as usize;
        let listed_len = 1 + relay_count * 2;
        if body.len() < listed_len {
            log::warn!(
                "[NWK] RouteRecord from 0x{:04X} too short to extend: need {}, have {}",
                header.src_addr.0,
                listed_len,
                body.len(),
            );
            return Err(NwkStatus::InvalidParameter);
        }
        // A concentrator can only store, and only source-route over,
        // `MAX_SOURCE_ROUTE_RELAYS` hops. Extending a record beyond that would
        // deliver a path that has to be truncated — a source route over the
        // wrong hops — so the record is refused explicitly instead.
        if relay_count >= crate::routing::MAX_SOURCE_ROUTE_RELAYS {
            log::warn!(
                "[NWK] RouteRecord from 0x{:04X} already lists {} relays (max {}) — not extended",
                header.src_addr.0,
                relay_count,
                crate::routing::MAX_SOURCE_ROUTE_RELAYS,
            );
            return Err(NwkStatus::FrameTooLong);
        }

        // [command id, relay count, relays..., this device]
        let mut cmd = [0u8; 2 + 2 * crate::routing::MAX_SOURCE_ROUTE_RELAYS];
        let cmd_len = 2 + (relay_count + 1) * 2;
        if cmd_len > cmd.len() {
            return Err(NwkStatus::FrameTooLong);
        }
        cmd[0] = NwkCommandId::RouteRecord as u8;
        cmd[1] = (relay_count + 1) as u8;
        cmd[2..2 + relay_count * 2].copy_from_slice(&body[1..listed_len]);
        let our_addr = self.nib.network_address;
        cmd[cmd_len - 2] = (our_addr.0 & 0xFF) as u8;
        cmd[cmd_len - 1] = ((our_addr.0 >> 8) & 0xFF) as u8;

        let next_hop = self.resolve_next_hop(header.dst_addr)?;

        let mut relay_header = header.clone();
        relay_header.radius = new_radius;
        let mut relay_buf = [0u8; MAX_NWK_FRAME];
        let total = self.build_nwk_frame(&relay_header, &cmd[..cmd_len], &mut relay_buf)?;

        log::debug!(
            "[NWK] Route Record from 0x{:04X} extended to {} relays, on to 0x{:04X}",
            header.src_addr.0,
            relay_count + 1,
            next_hop.0,
        );

        let mac_result = self
            .mac
            .mcps_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: MacAddress::Short(self.nib.pan_id, next_hop),
                payload: &relay_buf[..total],
                msdu_handle: self.nib.next_seq(),
                tx_options: TxOptions {
                    ack_tx: true,
                    ..Default::default()
                },
            })
            .await;

        if mac_result.is_err() {
            // R22 requires Route Record relay failures to be discarded
            // silently: no Network Status is generated for this command.
            if !channel_busy(&mac_result) {
                self.routing.remove(header.dst_addr);
            }
            return Err(NwkStatus::RouteError);
        }

        Ok(())
    }

    /// Select a router neighbor for many-to-one failure recovery.
    #[cfg(feature = "router")]
    fn random_router_neighbor(
        &mut self,
        exclude_a: Option<ShortAddress>,
        exclude_b: Option<ShortAddress>,
    ) -> Option<ShortAddress> {
        let eligible = |neighbor: &&crate::neighbor::NeighborEntry| {
            neighbor.device_type == crate::neighbor::NeighborDeviceType::Router
                && neighbor.outgoing_cost != 0
                && Some(neighbor.network_address) != exclude_a
                && Some(neighbor.network_address) != exclude_b
        };
        let count = self.neighbors.iter().filter(eligible).count();
        if count == 0 {
            return None;
        }

        let sample = crate::routing::routing_random_sample(
            self.mac.monotonic_micros()
                ^ (u32::from(self.nib.network_address.0) << 16)
                ^ (u32::from(self.nib.sequence_number) << 8)
                ^ u32::from(exclude_a.unwrap_or(ShortAddress::BROADCAST).0)
                ^ u32::from(exclude_b.unwrap_or(ShortAddress::BROADCAST).0).rotate_left(11),
        ) as usize;
        self.neighbors
            .iter()
            .filter(eligible)
            .nth(sample % count)
            .map(|neighbor| neighbor.network_address)
    }

    /// Handle relay failure: retire the broken path and queue the R22 status.
    #[cfg(feature = "router")]
    pub(super) fn handle_relay_failure(
        &mut self,
        header: &NwkHeader,
        failed_next_hop: ShortAddress,
        source_routed: bool,
    ) {
        let failed_dest = header.dst_addr;
        let frame_source = header.src_addr;
        let many_to_one = !source_routed
            && self
                .routing
                .get_entry(failed_dest)
                .is_some_and(|route| route.many_to_one);
        log::warn!(
            "[NWK] Relay failure for dst=0x{:04X}, removing route",
            failed_dest.0,
        );

        // Remove the broken route
        self.routing.remove(failed_dest);

        if frame_source == self.nib.network_address {
            return;
        }

        let pending = if source_routed {
            crate::PendingNetworkStatus {
                destination: frame_source,
                status_code: crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE,
                failed_destination: failed_dest,
                next_hop: None,
            }
        } else if many_to_one {
            self.report_many_to_one_failure(failed_dest, frame_source, failed_next_hop);
            return;
        } else {
            crate::PendingNetworkStatus {
                destination: frame_source,
                status_code: crate::frames::NetworkStatusCommand::NO_ROUTE_AVAILABLE,
                failed_destination: failed_dest,
                next_hop: None,
            }
        };
        if self.pending_route_errors.push(pending).is_err() {
            log::warn!("[NWK] Network Status queue full");
        }
    }

    /// Queue the R22 §3.6.3.7.1 many-to-one route failure report: a Network
    /// Status 0x0C toward `concentrator` (the failed frame's NWK destination)
    /// naming `frame_source` (whose upstream path failed), unicast to a
    /// random router neighbour other than `failed_hop` and the frame's
    /// source. The concentrator counts it toward its repair MTORR.
    ///
    /// Also used when this router's *own* frame fails on its many-to-one
    /// route: otherwise the concentrator would only notice at its next
    /// periodic MTORR, and this router stays cut off from it until then.
    #[cfg(feature = "router")]
    pub(super) fn report_many_to_one_failure(
        &mut self,
        concentrator: ShortAddress,
        frame_source: ShortAddress,
        failed_hop: ShortAddress,
    ) {
        let Some(next_hop) = self.random_router_neighbor(Some(failed_hop), Some(frame_source))
        else {
            log::warn!(
                "[NWK] No alternate router neighbor for MTOR failure to 0x{:04X}",
                concentrator.0,
            );
            return;
        };
        let pending = crate::PendingNetworkStatus {
            destination: concentrator,
            status_code: crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE,
            failed_destination: frame_source,
            next_hop: Some(next_hop),
        };
        if self.pending_route_errors.push(pending).is_err() {
            log::warn!("[NWK] Network Status queue full");
        }
    }
}

//! Routing commands: Route Request/Reply, Route Record, Link Status and
//! Network Status.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Handle incoming Route Request (RREQ).
    ///
    /// `header` is the NWK header the request arrived with — for a request
    /// that has already crossed the mesh it still names the *originator*, not
    /// the neighbour that transmitted it. `prev_hop` is that neighbour, and it
    /// is the only address that may be installed as a next hop.
    ///
    /// Propagation forwards the originator's own broadcast: source address,
    /// sequence number and end-device-initiator bit are preserved, the radius
    /// is decremented, and only the RREQ path cost is updated. Re-originating
    /// the request with our address and a fresh sequence number would make it
    /// a new broadcast for every receiver's transaction record, so two routers
    /// would hand the same discovery back and forth without bound and the
    /// many-to-one next hops would form a cycle.
    #[cfg(feature = "router")]
    pub(super) fn handle_route_request(
        &mut self,
        header: &NwkHeader,
        prev_hop: ShortAddress,
        lqi: u8,
        payload: &[u8],
    ) {
        if !self.can_route() {
            // R22 §3.6.3.5.2: route discovery is a router and coordinator
            // procedure — a parent answers a route request on behalf of its end
            // device children. A device that cannot route has no route
            // discovery table to record the request in and no routing table to
            // install the result into, so it must not reply or propagate.
            return;
        }
        let originator = header.src_addr;
        let Some(rreq) = crate::frames::RouteRequest::parse(payload) else {
            log::warn!("[NWK] Malformed RREQ from 0x{:04X}", prev_hop.0);
            return;
        };

        let many_to_one_value = (rreq.command_options >> 3) & 0x03;
        if many_to_one_value == 3 {
            log::warn!("[NWK] Reserved MTOR option 3 from 0x{:04X}", originator.0,);
            return;
        }
        let concentrator_type =
            crate::routing::ConcentratorType::from_rreq_options(rreq.command_options);
        let is_many_to_one = concentrator_type.is_some();

        if is_many_to_one
            && (header.dst_addr != ShortAddress(0xFFFC)
                || rreq.dst_addr != ShortAddress(0xFFFC)
                || !is_unicast_address(originator))
        {
            log::warn!(
                "[NWK] Malformed MTOR RREQ from 0x{:04X}: nwk_dst=0x{:04X} payload_dst=0x{:04X}",
                originator.0,
                header.dst_addr.0,
                rreq.dst_addr.0,
            );
            return;
        }

        // Cost of the path the request travelled to reach us: what the
        // previous hop advertised plus our link from it.
        //
        // R22 §3.6.3.1: the link cost is estimated from the LQI of this very
        // frame; once the previous hop has reported its view of the link in a
        // Link Status (outgoing cost != 0) the worse of the two directions is
        // used, so a many-to-one route — which is used in the *opposite*
        // direction — never prefers a link the neighbour cannot hear well.
        // A request from a neighbour that has not exchanged Link Status yet
        // (e.g. a concentrator's first MTORR after boot) is accepted with the
        // incoming estimate instead of leaving the router without any route
        // to the concentrator until its next advertisement.
        let forward_cost = rreq
            .path_cost
            .saturating_add(self.received_link_cost(prev_hop, lqi));

        log::debug!(
            "[NWK] RREQ orig=0x{:04X} via 0x{:04X}: id={}, dst=0x{:04X}, cost={}→{}, m2o={}",
            originator.0,
            prev_hop.0,
            rreq.route_request_id,
            rreq.dst_addr.0,
            rreq.path_cost,
            forward_cost,
            is_many_to_one,
        );

        // One route discovery is identified by (originator, request ID) on
        // every hop it reaches. The broadcast transaction record cannot
        // distinguish alternate paths because all copies preserve the
        // originator's NWK sequence number. This record compares path cost and
        // immediate sender: R22 equal-cost alternate paths remain admissible,
        // while repeated MAC transmissions from one neighbor are suppressed.
        let improves = self
            .rreq_records
            .recorded_cost(originator, rreq.route_request_id)
            .is_none_or(|best| forward_cost < best);
        if !self
            .rreq_records
            .admit(originator, rreq.route_request_id, prev_hop, forward_cost)
        {
            log::debug!(
                "[NWK] RREQ id={} from 0x{:04X} via 0x{:04X} is not admissible (cost={})",
                rreq.route_request_id,
                originator.0,
                prev_hop.0,
                forward_cost,
            );
            return;
        }

        let our_addr = self.nib.network_address;

        // ── Many-to-one RREQ: install route to concentrator, forward, no RREP ──
        if is_many_to_one {
            let conc_type = concentrator_type.expect("validated MTOR option");

            // The route to the concentrator goes through the neighbour this
            // request was received from. Installing the RREQ's originator as
            // the next hop instead would name a device several hops away —
            // and, once the request is forwarded, our own upstream neighbour's
            // next hop would point back at us.
            if self
                .routing
                .update_route_many_to_one(originator, prev_hop, forward_cost, conc_type)
                .is_err()
            {
                log::warn!(
                    "[NWK] No routing-table capacity for MTOR concentrator 0x{:04X}",
                    originator.0,
                );
                self.rreq_records.remove(originator, rreq.route_request_id);
                return;
            }

            // CCB 1487 for the children too: every accepted MTORR asks for
            // a record of each end-device child's path again.
            for neighbor in self.neighbors.iter_mut_all() {
                neighbor.route_recorded = false;
            }

            log::info!(
                "[NWK] Many-to-one route installed: concentrator=0x{:04X} via 0x{:04X} (cost={})",
                originator.0,
                prev_hop.0,
                forward_cost,
            );

            self.queue_rreq_forward(header, &rreq, forward_cost, improves);
            return;
        }

        // ── Standard RREQ handling (R22 §3.6.3.5.2) ──
        //
        // Only the destination itself, or the parent of an end-device
        // destination, answers. A router that merely holds a (possibly stale)
        // route to the destination must keep flooding the request: replying
        // on the destination's behalf would make the originator trust a path
        // that nobody has confirmed end to end. Decided before the reverse
        // route below is installed, so a request naming its own originator as
        // the destination cannot be "answered" out of the entry this hop just
        // created for it.
        let answer = rreq.dst_addr == our_addr || self.is_end_device_child(rreq.dst_addr);

        // Reverse route toward the originator, used by later traffic to the
        // originator. The Route Reply itself retraces the discovery entry's
        // `sender`, not this route.
        let _ = self
            .routing
            .update_route(originator, prev_hop, forward_cost);

        // Route discovery table entry for (originator, request ID). Admission
        // above already rejected a costlier copy, so this copy is the best (or
        // an equal-cost alternative) heard so far: its sender becomes the hop
        // a Route Reply returns through.
        let now = self.mac.monotonic_micros();
        let recorded = match self
            .routing
            .find_discovery_for_mut(originator, rreq.route_request_id)
        {
            Some(disc) => {
                disc.sender = prev_hop;
                disc.forward_cost = forward_cost;
                true
            }
            None => self
                .routing
                .add_discovery(crate::routing::RouteDiscovery {
                    request_id: rreq.route_request_id,
                    originator,
                    destination: rreq.dst_addr,
                    sender: prev_hop,
                    forward_cost,
                    residual_cost: 0xFF,
                    timestamp: now,
                    active: true,
                })
                .is_ok(),
        };

        if answer {
            // The responder is the destination of the request — this device,
            // or the end-device child it answers for. The reply starts with
            // cost 0; every hop on the way back adds its own link cost.
            let _ = self.pending_route_replies.push(crate::PendingRouteReply {
                next_hop: prev_hop,
                originator,
                responder: rreq.dst_addr,
                path_cost: 0,
                route_request_id: rreq.route_request_id,
            });
            log::info!(
                "[NWK] RREQ id={} for 0x{:04X} answered — RREP queued toward 0x{:04X}",
                rreq.route_request_id,
                rreq.dst_addr.0,
                prev_hop.0,
            );
        } else if recorded {
            self.queue_rreq_forward(header, &rreq, forward_cost, improves);
        } else {
            // Without a discovery entry the Route Reply could not be carried
            // back through this device, so propagating the request would only
            // attract a reply that is dropped here.
            log::warn!(
                "[NWK] Route discovery table full — RREQ id={} from 0x{:04X} not propagated",
                rreq.route_request_id,
                originator.0,
            );
            self.rreq_records.remove(originator, rreq.route_request_id);
        }
    }

    /// Whether `addr` is one of this device's end-device children, for which
    /// it answers route requests (R22 §3.6.3.5.2).
    #[cfg(feature = "router")]
    pub(super) fn is_end_device_child(&self, addr: ShortAddress) -> bool {
        self.neighbors.find_by_short(addr).is_some_and(|n| {
            n.device_type == crate::neighbor::NeighborDeviceType::EndDevice
                && matches!(
                    n.relationship,
                    crate::neighbor::Relationship::Child
                        | crate::neighbor::Relationship::UnauthenticatedChild
                )
        })
    }

    /// Cost of the link a routing command was just received over: the
    /// estimate from this frame's LQI, or — once the neighbour has reported
    /// its own view in a Link Status — the worse of both directions
    /// (R22 §3.6.3.1).
    #[cfg(feature = "router")]
    fn received_link_cost(&self, prev_hop: ShortAddress, lqi: u8) -> u8 {
        let incoming_cost = crate::neighbor::link_cost_from_lqi(lqi);
        match self.neighbors.find_by_short(prev_hop) {
            Some(neighbor) if neighbor.outgoing_cost != 0 => {
                core::cmp::max(incoming_cost, neighbor.outgoing_cost)
            }
            _ => incoming_cost,
        }
    }

    /// Queue the originator's Route Request for one more hop.
    ///
    /// Refused for a device that may not forward at all, and for a request
    /// whose radius is exhausted: a frame received with radius 1 has reached
    /// the last hop the originator allowed, so forwarding it with radius 0
    /// would extend the flood past its bound.
    ///
    /// One discovery holds at most one forward. `improves` is whether this
    /// copy is cheaper than every copy admitted before it:
    ///
    /// * A cheaper copy discards the forward still queued, waiting out its
    ///   jitter or owing retries, and takes its place (R22 §3.6.3.5.2 "may
    ///   choose to discard route request command frames awaiting
    ///   retransmission ... with a lower path cost").
    /// * An equal-cost copy from another neighbour while a forward is still
    ///   pending would put the same originator header, sequence number and
    ///   path cost on air again: the pending forward already is that
    ///   broadcast. Receivers that heard it hold this router as an accepted
    ///   sender at that cost and would drop the repeat. The discovery entry
    ///   has already recorded the new sender, so the copy is merged into the
    ///   pending forward. With no forward pending it is propagated as R22
    ///   specifies.
    #[cfg(feature = "router")]
    fn queue_rreq_forward(
        &mut self,
        header: &NwkHeader,
        rreq: &crate::frames::RouteRequest,
        path_cost: u8,
        improves: bool,
    ) {
        if !self.can_route() {
            return;
        }
        if is_unicast_address(header.dst_addr) {
            // Route discovery is flooded, never carried on as a unicast. A
            // request addressed to this device alone stops here rather than
            // being re-emitted as a broadcast still naming us as destination.
            log::debug!(
                "[NWK] RREQ addressed to 0x{:04X} is not propagated",
                header.dst_addr.0,
            );
            return;
        }
        if header.radius <= 1 {
            log::debug!(
                "[NWK] RREQ from 0x{:04X} not forwarded: radius {} exhausted",
                header.src_addr.0,
                header.radius,
            );
            return;
        }

        let queued = crate::QueuedRreqForward {
            frame_control: header.frame_control,
            dst_addr: header.dst_addr,
            originator: header.src_addr,
            src_ieee: header.src_ieee,
            seq_number: header.seq_number,
            radius: header.radius - 1,
            command_options: rreq.command_options,
            route_request_id: rreq.route_request_id,
            rreq_dst: rreq.dst_addr,
            rreq_dst_ieee: rreq.dst_ieee,
            path_cost,
        };

        log::debug!(
            "[NWK] Forwarding RREQ id={} for 0x{:04X} (src=0x{:04X} seq={} radius={} cost={})",
            queued.route_request_id,
            queued.rreq_dst.0,
            queued.originator.0,
            queued.seq_number,
            queued.radius,
            queued.path_cost,
        );

        // Every copy of one discovery carries the originator's address and
        // NWK sequence number, so that pair names its scheduled forward.
        let queued_at = self.pending_rreq_forwards.iter().position(|q| {
            q.originator == queued.originator && q.route_request_id == queued.route_request_id
        });
        let scheduled_at = self
            .broadcast_tx
            .entries
            .iter()
            .position(|e| e.rreq && e.src == queued.originator && e.seq == queued.seq_number);
        if !improves && (queued_at.is_some() || scheduled_at.is_some()) {
            log::debug!(
                "[NWK] RREQ id={} from 0x{:04X} merged into its pending forward",
                queued.route_request_id,
                queued.originator.0,
            );
            return;
        }
        if let Some(index) = scheduled_at {
            self.broadcast_tx.entries.swap_remove(index);
        }
        if let Some(index) = queued_at {
            self.pending_rreq_forwards[index] = queued;
            return;
        }

        if self.pending_rreq_forwards.push(queued).is_err() {
            log::warn!(
                "[NWK] RREQ forward queue full — dropping request id={} from 0x{:04X}",
                rreq.route_request_id,
                header.src_addr.0,
            );
        }
    }

    /// Handle incoming Route Reply (RREP) per R22 §3.6.3.5.3.
    ///
    /// `prev_hop` is the neighbour that transmitted the reply — the next hop
    /// of the route being installed — and `lqi` the quality it was heard
    /// with. A reply is only meaningful against the route discovery entry for
    /// its (originator, route request ID): one with no matching discovery is
    /// dropped, and one whose accumulated cost is no better than a reply
    /// already accepted for that discovery is dropped too. A relaying router
    /// carries the reply back to the neighbour it heard the best copy of the
    /// request from, adding its own link cost on the way.
    #[cfg(feature = "router")]
    pub(super) fn handle_route_reply(&mut self, prev_hop: ShortAddress, lqi: u8, payload: &[u8]) {
        if !self.can_route() {
            // A Route Reply answers a Route Request, which only a router or the
            // coordinator originates (see `discover_route`), and it installs a
            // next hop into a routing table a non-routing build does not have.
            return;
        }
        let Some(rrep) = crate::frames::RouteReply::parse(payload) else {
            log::warn!("[NWK] Malformed RREP from 0x{:04X}", prev_hop.0);
            return;
        };

        let path_cost = rrep
            .path_cost
            .saturating_add(self.received_link_cost(prev_hop, lqi));

        log::debug!(
            "[NWK] RREP from 0x{:04X}: id={}, orig=0x{:04X}, resp=0x{:04X}, cost={}→{}",
            prev_hop.0,
            rrep.route_request_id,
            rrep.originator.0,
            rrep.responder.0,
            rrep.path_cost,
            path_cost,
        );

        let Some(disc) = self
            .routing
            .find_discovery_for_mut(rrep.originator, rrep.route_request_id)
        else {
            log::debug!(
                "[NWK] RREP id={} for originator 0x{:04X} matches no discovery — dropped",
                rrep.route_request_id,
                rrep.originator.0,
            );
            return;
        };
        if disc.destination != rrep.responder || path_cost >= disc.residual_cost {
            // A reply for another destination, or one no better than the reply
            // already accepted for this discovery.
            return;
        }
        let reply_hop = disc.sender;

        if self
            .routing
            .update_route(rrep.responder, prev_hop, path_cost)
            .is_err()
        {
            log::warn!(
                "[NWK] No routing-table capacity for 0x{:04X}",
                rrep.responder.0
            );
            return;
        }
        // Only an installed route sets the cost a later reply has to beat.
        if let Some(disc) = self
            .routing
            .find_discovery_for_mut(rrep.originator, rrep.route_request_id)
        {
            disc.residual_cost = path_cost;
        }

        if rrep.originator != self.nib.network_address {
            // The discovery entry stays active until it times out, so a
            // better reply arriving later can still replace this one.
            let _ = self.pending_route_replies.push(crate::PendingRouteReply {
                next_hop: reply_hop,
                originator: rrep.originator,
                responder: rrep.responder,
                path_cost,
                route_request_id: rrep.route_request_id,
            });
            log::debug!(
                "[NWK] Forwarding RREP toward originator 0x{:04X} via 0x{:04X} (cost={})",
                rrep.originator.0,
                reply_hop.0,
                path_cost,
            );
        } else {
            log::info!(
                "[NWK] Route discovered to 0x{:04X} via 0x{:04X} (cost={})",
                rrep.responder.0,
                prev_hop.0,
                path_cost,
            );
        }
    }

    /// Handle incoming Route Record.
    ///
    /// This is the concentrator end of the path every intermediate router
    /// appended itself to (see [`NwkLayer::relay_route_record`]). The record
    /// lists the relays in the order the frame travelled — closest to the
    /// originating device first — and this device sends in the opposite
    /// direction. That is already the source-route wire order: the relay
    /// closest to the destination is first and the relay closest to this
    /// concentrator is last. The source-route index starts at that last entry,
    /// while the regular routing-table next hop is the same last relay.
    #[cfg(feature = "concentrator")]
    pub(super) fn handle_route_record(&mut self, src: ShortAddress, payload: &[u8]) {
        if !self.can_route() {
            // A Route Record exists to fill a concentrator's source route
            // table, which only a routing device keeps.
            return;
        }
        // R22 §3.6.3.5: a Route Record gives a concentrator
        // (`nwkIsConcentrator` TRUE) the path it source-routes over
        // (§3.6.3.3.1). A device that is no concentrator now originates no
        // source-routed frame ([`Self::originated_source_route`]), so it has
        // no use for the path: a record still addressed to it follows a
        // router's many-to-one route from before the concentrator was turned
        // off. It is dropped, as a build without the `concentrator` feature
        // drops it: nothing is stored, routed or reported to the host (spec
        // 7.2), and a concentrator turned on again starts from the paths its
        // own MTORRs bring in, not from records of the time it was off.
        if self.concentrator.config().is_none() {
            return;
        }
        if payload.is_empty() {
            log::warn!("[NWK] Malformed RouteRecord from 0x{:04X}", src.0);
            return;
        }

        let relay_count = payload[0] as usize;
        let expected_len = 1 + relay_count * 2;
        if payload.len() < expected_len {
            log::warn!(
                "[NWK] RouteRecord too short from 0x{:04X}: need {}, have {}",
                src.0,
                expected_len,
                payload.len()
            );
            return;
        }
        // A path longer than this device can store cannot be source-routed
        // over: keeping the first hops of it would send over a path whose tail
        // is missing. Refuse the record rather than install a truncated one.
        if relay_count > crate::routing::MAX_SOURCE_ROUTE_RELAYS {
            log::warn!(
                "[NWK] RouteRecord from 0x{:04X} lists {} relays, more than the {} \
                 this device can source-route over",
                src.0,
                relay_count,
                crate::routing::MAX_SOURCE_ROUTE_RELAYS,
            );
            return;
        }

        // Parse the full relay list from the payload
        let mut relay_list: heapless::Vec<
            ShortAddress,
            { crate::routing::MAX_SOURCE_ROUTE_RELAYS },
        > = heapless::Vec::new();
        for i in 0..relay_count {
            let offset = 1 + i * 2;
            let addr = u16::from_le_bytes([payload[offset], payload[offset + 1]]);
            let _ = relay_list.push(ShortAddress(addr));
        }

        log::debug!(
            "[NWK] RouteRecord from 0x{:04X}: {} relays travelled {:?}",
            src.0,
            relay_count,
            relay_list.as_slice(),
        );

        // Store the full relay path in the source route table (for concentrator TX)
        #[cfg(feature = "host-passthrough")]
        let changed = self
            .source_route_table
            .path_differs(src, relay_list.as_slice());
        self.source_route_table.insert(src, relay_list.as_slice());
        self.concentrator.note_route_record(src);
        crate::host_events::host_event!(self.host_note_route_record(
            src,
            relay_list.as_slice(),
            changed
        ));

        // Also update the regular routing table with the relay closest to us.
        if let Some(first_hop) = relay_list.last().copied() {
            let _ = self.routing.update_route(src, first_hop, relay_count as u8);
        } else {
            // Direct neighbor, no relays
            let _ = self.routing.update_route(src, src, 0);
        }

        // R22 replaces source routes not only for the message source but also
        // for every intermediary relay. For relay `i`, the return path is the
        // suffix after that relay; an empty suffix means it is our direct
        // neighbor.
        for (index, relay) in relay_list.iter().copied().enumerate() {
            let suffix = &relay_list.as_slice()[index + 1..];
            // A relay's path learned from another device's record is new to
            // the host: the relay's own next Route Record is reported.
            #[cfg(feature = "host-passthrough")]
            let relay_changed = self.source_route_table.path_differs(relay, suffix);
            self.source_route_table.insert(relay, suffix);
            #[cfg(feature = "host-passthrough")]
            if relay_changed {
                self.source_route_table.mark_unreported(relay);
            }
            let next_hop = suffix.last().copied().unwrap_or(relay);
            let _ = self
                .routing
                .update_route(relay, next_hop, suffix.len() as u8);
        }
    }

    /// Handle an incoming Link Status command (R22 §3.6.3.4.2).
    ///
    /// The sender's neighbor table age is reset first, because the frame itself
    /// is the proof of life R22 ages routers against — that happens whether or
    /// not the frame says anything about us.
    ///
    /// The address range a frame covers is derived from its first and last
    /// entries together with the first-frame and last-frame flags. If our
    /// address falls outside that range this fragment simply does not describe
    /// us and is discarded. If it falls inside, our own entry decides the
    /// outgoing cost of the link to the sender: the incoming cost it reports if
    /// we are listed, and `0` — "no usable reverse cost" — if we are not.
    ///
    /// End devices do not process Link Status frames, and a build without the
    /// routing capability has no route decisions for a reverse link cost to
    /// feed, so the whole handler is compiled out of one
    /// ([`can_route`](crate::NwkLayer::can_route) is a compile-time `false`
    /// there).
    #[cfg(feature = "router")]
    pub(super) fn handle_link_status(&mut self, src: ShortAddress, payload: &[u8]) {
        if !self.can_route() {
            return;
        }
        let Some(report) = crate::frames::LinkStatusReport::parse(payload) else {
            log::warn!("[NWK] Malformed LinkStatus from 0x{:04X}", src.0);
            return;
        };

        let our_addr = self.nib.network_address;
        // The receive path has already learned an authenticated router sender
        // as a neighbour (R22 §3.6.3.4.2: "identified, or created").
        let Some(neighbor) = self.neighbors.find_by_short_mut(src) else {
            log::debug!("[NWK] LinkStatus from unknown neighbor 0x{:04X}", src.0);
            return;
        };
        if neighbor.device_type == crate::neighbor::NeighborDeviceType::Unknown {
            // Only routers send Link Status; an entry learned with an unknown
            // type (e.g. from a Device_annce) is a router after all.
            neighbor.device_type = if src == ShortAddress::COORDINATOR {
                crate::neighbor::NeighborDeviceType::Coordinator
            } else {
                crate::neighbor::NeighborDeviceType::Router
            };
        }
        // R22 §3.6.3.4.2: reset the age of the transmitting device's entry.
        neighbor.link_status_age = 0;
        neighbor.age = 0;

        if !report.covers(our_addr) {
            log::debug!(
                "[NWK] LinkStatus fragment from 0x{:04X} does not cover 0x{:04X}",
                src.0,
                our_addr.0,
            );
            return;
        }

        let outgoing_cost = report.incoming_cost_for(our_addr).unwrap_or(0);
        neighbor.outgoing_cost = outgoing_cost & 0x07;
        // A router child's own report now governs its link (R22 §3.6.3.4.2).
        neighbor.awaiting_link_status = false;
        log::debug!(
            "[NWK] LinkStatus from 0x{:04X}: {} entries, our outgoing cost {}",
            src.0,
            report.len(),
            outgoing_cost,
        );
    }

    /// Handle incoming Network Status command (route error notification).
    pub(super) fn handle_network_status(
        &mut self,
        src: ShortAddress,
        payload: &[u8],
    ) -> Option<NwkCommandOutcome> {
        let Some(ns) = crate::frames::NetworkStatusCommand::parse(payload) else {
            log::warn!("[NWK] Malformed NetworkStatus from 0x{:04X}", src.0);
            return None;
        };

        log::info!(
            "[NWK] NetworkStatus from 0x{:04X}: code={} dst=0x{:04X}",
            src.0,
            ns.status_code,
            ns.destination.0,
        );

        match ns.status_code {
            crate::frames::NetworkStatusCommand::NO_ROUTE_AVAILABLE
            | crate::frames::NetworkStatusCommand::TREE_LINK_FAILURE
            | crate::frames::NetworkStatusCommand::NON_TREE_LINK_FAILURE => {
                self.routing.remove(ns.destination);
            }
            // R22 §3.6.3.7.1: a relay could not forward a source-routed
            // frame of ours (0x0B), or `ns.destination`'s many-to-one route
            // to us failed (0x0C). Either path is broken: forget it, and let
            // the report trigger a repair MTORR (`route_error_threshold`, one
            // by default), which relearns every path at once.
            crate::frames::NetworkStatusCommand::SOURCE_ROUTE_FAILURE
            | crate::frames::NetworkStatusCommand::MANY_TO_ONE_ROUTE_FAILURE => {
                self.source_route_table.remove(ns.destination);
                self.routing.remove(ns.destination);
                self.concentrator.note_route_error();
            }
            // R22 §3.6.1.9.3 — the network is being told that two devices hold
            // the address in the destination field.
            crate::frames::NetworkStatusCommand::ADDRESS_CONFLICT => {
                return self.handle_network_status_address_conflict(src, ns.destination);
            }
            _ => {}
        }
        None
    }
}

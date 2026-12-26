//! Next-hop selection for unicasts: routes, source routes, neighbours and
//! link failures.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Resolve the MAC next hop for a given NWK destination.
    ///
    /// * An end device hands every frame — unicast or broadcast — to its
    ///   parent (R22 §3.6.3.3 / §3.6.5).
    /// * A router sends broadcasts as MAC broadcasts. A unicast goes, in order:
    ///   1. straight to a child, or to a neighbor whose link is known to work
    ///      in both directions ([`NeighborEntry::is_confirmed_direct_hop`],
    ///      R22 §3.6.3.3 "may route directly", §3.6.3.4);
    ///   2. along an active routing-table entry (§3.6.3.3 "shall");
    ///   3. best effort, straight to a neighbor heard over a weak, one-way or
    ///      not-yet-reported link, or to the parent we joined through. The
    ///      caller learns this through [`Self::direct_hop_unconfirmed`] and
    ///      starts route discovery so the next frame has a proper route;
    ///   4. for the coordinator only, through the parent
    ///      ([`Self::toward_root`], R22 §3.6.3.2), likewise best effort.
    /// * Anything else is unroutable (`RouteError`): the caller starts route
    ///   discovery or reports the failure. Knowing a device's address pair
    ///   (address map) is never evidence that it is one hop away, and
    ///   stochastic addressing has no tree to fall back on.
    ///
    /// [`NeighborEntry::is_confirmed_direct_hop`]: crate::neighbor::NeighborEntry::is_confirmed_direct_hop
    #[inline(never)]
    pub(crate) fn resolve_next_hop(
        &self,
        destination: ShortAddress,
    ) -> Result<ShortAddress, NwkStatus> {
        if is_nwk_broadcast(destination) {
            if self.device_type == DeviceType::EndDevice {
                return Ok(self.nib.parent_address);
            }
            return Ok(ShortAddress::BROADCAST);
        }
        // Reserved (0xFFF8..=0xFFFA) or unassigned (0xFFFE): neither a device
        // nor a broadcast group. Refuse explicitly instead of flooding an
        // undefined address as a MAC broadcast.
        if !is_unicast_address(destination) {
            return Err(NwkStatus::InvalidParameter);
        }
        if !cfg!(feature = "router") || self.device_type == DeviceType::EndDevice {
            let parent = self.nib.parent_address;
            return if is_unicast_address(parent) {
                Ok(parent)
            } else {
                Err(NwkStatus::RouteError)
            };
        }
        let neighbor = self.neighbors.find_by_short(destination);
        #[cfg(feature = "router")]
        if neighbor.is_some_and(crate::neighbor::NeighborEntry::is_confirmed_direct_hop) {
            return Ok(destination);
        }
        if let Some(next_hop) = self.routing.next_hop(destination) {
            return Ok(next_hop);
        }
        // Best effort: a neighbor we hear, or the parent we joined through (a
        // restored image may not have re-learned it yet), is still the best
        // path we have while a route is being discovered.
        if neighbor.is_some() || destination == self.nib.parent_address {
            return Ok(destination);
        }
        self.toward_root(destination).ok_or(NwkStatus::RouteError)
    }

    /// The source route a concentrator attaches to a unicast it originates
    /// (R22 §3.6.3.3.1), if any.
    ///
    /// Precedence of the ways this device reaches a destination it originates
    /// a unicast for:
    ///
    /// 1. a neighbour reached directly without further evidence (an
    ///    end-device child, or a link confirmed in both directions,
    ///    [`crate::neighbor::NeighborEntry::is_confirmed_direct_hop`]): never
    ///    source-routed (§3.6.3.3 "routed directly");
    /// 2. a source route from the destination's own Route Record: the path
    ///    its latest upstream frame actually took (§3.6.3.5.4). R22 consults
    ///    the source route table only without an ACTIVE route, but every
    ///    route this concentrator holds to such a destination is either the
    ///    next hop derived from that same Route Record or older evidence, and
    ///    a next-hop route only works if every relay holds its own route to
    ///    the destination, which relaying a Route Record does not give it;
    /// 3. the routing table: a discovered route, or the route through the
    ///    parent that reported a join ([`crate::NwkLayer::note_device_joined_through`],
    ///    which drops an older source route, so a newer join report beats an
    ///    older path and the next Route Record beats the join report);
    /// 4. route discovery.
    ///
    /// A path of no relays is sent directly. A source route that would not
    /// fit the frame (`2 + 2n` header bytes, R22 §3.3.1.9) is skipped for
    /// this frame, which then takes step 3 or 4: a full-size ASDU is never
    /// refused because a path was recorded.
    ///
    /// A destination several hops away with neither a source route nor a
    /// route is a Route Record miss: the concentrator schedules a repair
    /// MTORR so that its next upstream frame records its path.
    #[cfg(feature = "concentrator")]
    pub(super) fn originated_source_route(
        &mut self,
        destination: ShortAddress,
        payload_len: usize,
        secured: bool,
    ) -> Option<crate::frames::SourceRoute> {
        self.concentrator.config()?;
        if !is_unicast_address(destination) || destination == self.nib.network_address {
            return None;
        }
        let direct = self
            .neighbors
            .find_by_short(destination)
            .is_some_and(crate::neighbor::NeighborEntry::is_confirmed_direct_hop);
        if direct {
            return None;
        }
        let Some(relays) = self.source_route_table.lookup(destination) else {
            if self.routing.next_hop(destination).is_none() {
                self.concentrator.note_route_record_miss(destination);
            }
            return None;
        };
        if relays.is_empty() {
            return None;
        }
        let security_len = if secured {
            crate::security::NWK_AUX_HEADER_LEN + NWK_MIC_LEN
        } else {
            0
        };
        if NWK_BASE_HEADER_LEN + 2 + 2 * relays.len() + security_len + payload_len
            > MAX_NWK_FRAME_ON_AIR
        {
            log::debug!(
                "[NWK] {} B to 0x{:04X} does not fit with its {}-relay source route",
                payload_len,
                destination.0,
                relays.len(),
            );
            return None;
        }
        let mut relay_list = heapless::Vec::new();
        for addr in relays {
            let _ = relay_list.push(*addr);
        }
        Some(crate::frames::SourceRoute {
            relay_count: relay_list.len() as u8,
            relay_index: relay_list.len().saturating_sub(1) as u8,
            relay_list,
        })
    }

    /// The parent, as the tree next hop for a unicast to the coordinator.
    ///
    /// R22 §3.6.3.2: a destination that is not a descendant is reached
    /// through the parent. The coordinator, the root of the tree, is never a
    /// descendant, and the parent we joined through reached it when it
    /// relayed our authentication, so this holds under stochastic addressing
    /// as well. It keeps a router that has no usable route — a freshly
    /// joined one, or one whose only route just failed — able to reach the
    /// Trust Center (Request-Key, Verify-Key, Device_annce replies), and
    /// [`Self::direct_hop_unconfirmed`] still starts route discovery when the
    /// caller allows it. Any other unroutable destination stays unroutable,
    /// and a parent that is the coordinator itself adds nothing: the
    /// best-effort direct hop above already covers it, and a retry straight
    /// to it would reopen the one-way coordinator link.
    fn toward_root(&self, destination: ShortAddress) -> Option<ShortAddress> {
        let parent = self.nib.parent_address;
        (destination == ShortAddress::COORDINATOR
            && parent != destination
            && is_unicast_address(parent))
        .then_some(parent)
    }

    /// Whether `next_hop`, chosen by [`Self::resolve_next_hop`] for a unicast
    /// to `destination`, is only a best-effort hop: no routing-table entry
    /// backs it, and it is either the parent standing in for a route to the
    /// coordinator ([`Self::toward_root`]) or a direct link not known to work
    /// both ways.
    ///
    /// R22 §3.6.3.3: with no routing-table entry and route discovery allowed,
    /// a router initiates route discovery; meanwhile the frame may be
    /// delivered along the best path available, which is this neighbor.
    ///
    /// Only a neighbor known to be a router or coordinator qualifies: every
    /// routing device periodically reports its link costs (§3.6.3.4.1), so a
    /// missing, unusable or penalised outgoing cost is real evidence against
    /// the link. A neighbor of unknown type gives no such evidence and keeps
    /// the plain direct path.
    #[cfg(feature = "router")]
    pub(super) fn direct_hop_unconfirmed(
        &self,
        destination: ShortAddress,
        next_hop: ShortAddress,
    ) -> bool {
        self.device_type != DeviceType::EndDevice
            && self.routing.next_hop(destination).is_none()
            && if next_hop == destination {
                self.neighbors
                    .find_by_short(destination)
                    .is_some_and(|n| n.is_router() && !n.is_confirmed_direct_hop())
            } else {
                // Only the parent standing in for the coordinator; a
                // broadcast's MAC hop never names its destination either.
                destination == ShortAddress::COORDINATOR
            }
    }

    /// Whether a frame to `destination` has to wait for the next many-to-one
    /// Route Request of that concentrator: its route failed, and this layer
    /// does not discover one (R22 §3.6.3.7.1). A neighbour whose link works in
    /// both directions needs no route (§3.6.3.3).
    #[cfg(feature = "router")]
    pub(super) fn awaits_many_to_one(&self, destination: ShortAddress) -> bool {
        self.routing.has_failed_many_to_one(destination)
            && !self
                .neighbors
                .find_by_short(destination)
                .is_some_and(crate::neighbor::NeighborEntry::is_confirmed_direct_hop)
    }

    /// Record a unicast the MAC could not deliver to `failed_hop` after
    /// exhausting its own retries, and return another next hop for
    /// `destination`, if the routing table has one.
    ///
    /// R22 §3.6.3.7 requires a per-neighbor failure count and leaves the
    /// scheme to the implementer; one exhausted MAC retry sequence classifies
    /// the outgoing link as failed. The penalty clears the neighbor's
    /// outgoing cost (R22 Table 3-63: `0` = no outgoing cost available), so
    /// [`Self::resolve_next_hop`] stops preferring the link until the
    /// neighbor's next Link Status reports that it hears us again
    /// (§3.6.3.4.2). Children are reached only directly and keep their entry.
    ///
    /// A normal routing-table entry whose next hop failed is removed, as a
    /// relay does and as §3.6.3.7.1 has a router do on a link-failure
    /// Network Status; otherwise an originated frame would keep a dead next
    /// hop Active forever. Many-to-one routes keep their own failure path.
    #[cfg(feature = "router")]
    pub(crate) fn note_link_failure(
        &mut self,
        destination: ShortAddress,
        failed_hop: ShortAddress,
    ) -> Option<ShortAddress> {
        if self
            .routing
            .get_entry(destination)
            .is_some_and(|route| route.next_hop == failed_hop && !route.many_to_one)
        {
            self.routing.remove(destination);
        }
        // An end-device child is only ever reached through us, so a NoAck
        // says nothing about the link; its End Device Timeout governs it. A
        // router child loses the presumption its association gave it.
        if let Some(neighbor) = self.neighbors.find_by_short_mut(failed_hop)
            && (neighbor.is_router()
                || !matches!(
                    neighbor.relationship,
                    crate::neighbor::Relationship::Child
                        | crate::neighbor::Relationship::UnauthenticatedChild
                ))
        {
            neighbor.awaiting_link_status = false;
            log::warn!(
                "[NWK] Link to 0x{:04X} failed; ignoring it until its next Link Status",
                failed_hop.0
            );
            neighbor.outgoing_cost = 0;
        }
        let other = |hop: &ShortAddress| *hop != failed_hop;
        self.routing
            .next_hop(destination)
            .filter(other)
            .or_else(|| self.toward_root(destination).filter(other))
    }

    /// MAC request carrying one NWK frame to `hop`, acknowledged unless it
    /// is a broadcast.
    #[cfg(feature = "router")]
    pub(crate) fn hop_request<'a>(
        &self,
        hop: ShortAddress,
        frame: &'a [u8],
        msdu_handle: u8,
    ) -> McpsDataRequest<'a> {
        McpsDataRequest {
            src_addr_mode: AddressMode::Short,
            dst_address: MacAddress::Short(self.nib.pan_id, hop),
            payload: frame,
            msdu_handle,
            tx_options: TxOptions {
                ack_tx: hop != ShortAddress::BROADCAST,
                ..Default::default()
            },
        }
    }

    /// `result` is a MAC result reduced to `Result<(), MacError>`: it is
    /// `Copy`, so it does not keep a confirm alive across the retry's await.
    ///
    /// After a NoAck from `failed_hop`, mark the link as failed
    /// ([`Self::note_link_failure`], R22 §3.6.3.7) and name the
    /// routing-table alternative that should carry the same NWK frame once.
    /// The NWK header does not name the MAC next hop, so a secured frame is
    /// resent unchanged without another security counter.
    #[cfg(feature = "router")]
    pub(crate) fn noack_alternate(
        &mut self,
        result: Result<(), zigbee_mac::MacError>,
        destination: ShortAddress,
        failed_hop: ShortAddress,
    ) -> Option<ShortAddress> {
        if result != Err(zigbee_mac::MacError::NoAck) {
            return None;
        }
        let alternate = self.note_link_failure(destination, failed_hop)?;
        log::info!(
            "[NWK TX] dst=0x{:04X} retry via 0x{:04X}",
            destination.0,
            alternate.0
        );
        Some(alternate)
    }

    /// Send `frame` to `next_hop`; with `retry`, a NoAck is retried once
    /// along the routing-table alternative ([`Self::noack_alternate`]).
    ///
    /// The data path awaits only this future while its frame buffer is live,
    /// which keeps that buffer out of the state shared by all its await
    /// points. Returns the final MAC result and the hop that produced it.
    #[cfg(feature = "router")]
    pub(crate) async fn send_hop(
        &mut self,
        destination: ShortAddress,
        next_hop: ShortAddress,
        frame: &[u8],
        msdu_handle: u8,
        retry: bool,
    ) -> (Result<(), zigbee_mac::MacError>, ShortAddress) {
        let request = self.hop_request(next_hop, frame, msdu_handle);
        let mut result = self.mac.mcps_data(request).await.map(drop);
        let mut used_hop = next_hop;
        if retry && let Some(alternate) = self.noack_alternate(result, destination, next_hop) {
            let request = self.hop_request(alternate, frame, msdu_handle);
            result = self.mac.mcps_data(request).await.map(drop);
            used_hop = alternate;
        }
        if result.is_ok() {
            self.routing.note_used(destination, used_hop);
        }
        (result, used_hop)
    }
}

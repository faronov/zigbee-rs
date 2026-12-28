//! NWK command dispatch: lifecycle commands (Leave, Rejoin, End Device
//! Timeout), address conflicts, and command outcomes.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    // ── NWK Command Dispatch ─────────────────────────────────

    /// Dispatch an incoming NWK command frame to the appropriate handler.
    ///
    /// Routing and neighbour maintenance commands are handled entirely here.
    /// Commands that change the device's network lifecycle are reported back
    /// so the layer above can schedule a rejoin or update persistence.
    #[inline(never)]
    pub(super) fn dispatch_nwk_command(
        &mut self,
        header: &NwkHeader,
        prev_hop: ShortAddress,
        lqi: u8,
        secured: bool,
        security_source: Option<IeeeAddress>,
        payload: &[u8],
    ) -> Option<NwkCommandOutcome> {
        #[cfg(not(feature = "router"))]
        let _ = (prev_hop, lqi, security_source);
        let src = header.src_addr;
        let dst = header.dst_addr;
        if payload.is_empty() {
            log::warn!("[NWK] Empty NWK command payload from 0x{:04X}", src.0);
            return None;
        }

        let cmd_id_byte = payload[0];
        let cmd_payload = &payload[1..];

        // On a secured network every NWK command is NWK-encrypted. Accepting
        // an unsecured one would let any nearby device forge a Leave, a route
        // error or a link-status update.
        #[cfg(feature = "router")]
        let is_local_rejoin = cmd_id_byte == NwkCommandId::RejoinRequest as u8
            && dst == self.nib.network_address
            && self.can_route()
            && header.src_ieee.is_some();
        #[cfg(not(feature = "router"))]
        let is_local_rejoin = false;
        if self.nib.security_enabled && !secured && !is_local_rejoin {
            log::warn!(
                "[NWK] Dropping unsecured NWK command 0x{:02X} from 0x{:04X}",
                payload[0],
                src.0
            );
            return None;
        }

        match NwkCommandId::from_u8(cmd_id_byte) {
            Some(NwkCommandId::Leave) => {
                // Its source IEEE address is mandatory, and it goes one hop
                // (R22 §3.4.4.2). Without one the hop that secured it is the
                // sender; one that another router has passed on is nobody's.
                #[cfg(feature = "router")]
                let from_owner = self.find_ieee_by_short(src).is_none_or(|owner| {
                    header
                        .src_ieee
                        .or(security_source.filter(|_| prev_hop == src))
                        .map_or(prev_hop == src, |sender| sender == owner)
                });
                #[cfg(not(feature = "router"))]
                let from_owner = true;
                return self.handle_nwk_leave(header, from_owner, cmd_payload);
            }
            #[cfg(feature = "router")]
            Some(NwkCommandId::RouteRequest) => {
                self.handle_route_request(header, prev_hop, lqi, cmd_payload)
            }
            // A Route Reply installs a next hop, so it uses the neighbour the
            // frame came from. A Route Record names the *originating* device
            // whose path is being recorded, and a Link Status describes the
            // sender's own links: both stay keyed on the NWK source.
            #[cfg(feature = "router")]
            Some(NwkCommandId::RouteReply) => self.handle_route_reply(prev_hop, lqi, cmd_payload),
            // Only a concentrator keeps the paths Route Records report; any
            // other device drops one addressed to it (stale many-to-one
            // routes of a concentrator this build is not).
            #[cfg(feature = "concentrator")]
            Some(NwkCommandId::RouteRecord) => self.handle_route_record(src, cmd_payload),
            #[cfg(feature = "router")]
            // Link Status is a one-hop frame (radius 1): a copy that did not
            // come straight from its sender describes somebody else's links.
            Some(NwkCommandId::LinkStatus) if prev_hop == src => {
                self.handle_link_status(src, cmd_payload)
            }
            Some(NwkCommandId::NetworkStatus) => {
                return self.handle_network_status(src, cmd_payload);
            }
            // R22 §3.6.1.13.2: only the network manager acts on a report, and
            // the resulting Network Update is broadcast from the async path.
            // A report that produces nothing — a duplicate of one already being
            // acted on, a foreign network, a device that is not the manager —
            // must never clear an update that is still waiting to go out, or
            // the manager would change PAN ID without telling anyone.
            #[cfg(feature = "router")]
            Some(NwkCommandId::NetworkReport) => {
                self.queue_pan_id_update_from_report(cmd_payload);
            }
            // R22 §3.6.1.13.3: adopt the new PAN identifier after
            // nwkNetworkBroadcastDeliveryTime.
            Some(NwkCommandId::NetworkUpdate) => self.handle_network_update(src, cmd_payload),
            Some(NwkCommandId::EdTimeoutResponse) => {
                self.handle_ed_timeout_response(src, dst, cmd_payload)
            }
            #[cfg(feature = "router")]
            Some(NwkCommandId::EdTimeoutRequest) => {
                return self.handle_ed_timeout_request(
                    header,
                    secured,
                    security_source,
                    cmd_payload,
                );
            }
            #[cfg(feature = "router")]
            Some(NwkCommandId::RejoinRequest) => {
                return self.handle_rejoin_request(header, secured, security_source, cmd_payload);
            }
            Some(other) => {
                log::debug!(
                    "[NWK] Ignoring NWK command {:?} from 0x{:04X}",
                    other,
                    src.0
                );
            }
            None => {
                log::warn!(
                    "[NWK] Unknown NWK command ID 0x{:02X} from 0x{:04X}",
                    cmd_id_byte,
                    src.0
                );
            }
        }
        None
    }

    /// The new short address that this end device gets from its parent with a
    /// Rejoin Response it did not ask for, because its own is in conflict (R22
    /// §3.6.1.9.3). Anything else about such a command is ignored: it has to be
    /// the parent's own frame, for this device by both of its addresses, and
    /// secured with the active network key.
    pub(super) fn new_address_from_parent(
        &self,
        header: &NwkHeader,
        prev_hop: ShortAddress,
        security: crate::security::NwkReplayCounter,
        payload: &[u8],
    ) -> Option<ShortAddress> {
        let payload = payload.strip_prefix(&[NwkCommandId::RejoinResponse as u8])?;
        let response = crate::frames::RejoinResponse::parse(payload)?;
        let parent = header.src_addr;
        let address = response.short_address;
        (self.device_type == DeviceType::EndDevice
            && self.is_parent(parent)
            && prev_hop == parent
            && header.src_ieee == Some(security.source)
            && self
                .find_ieee_by_short(parent)
                .is_none_or(|ieee| ieee == security.source)
            && security.key_sequence == self.nib.active_key_seq_number
            && header.dst_addr == self.nib.network_address
            && header.dst_ieee == Some(self.nib.ieee_address)
            && response.rejoin_status == 0
            && address != header.dst_addr
            && address != parent
            && (0x0001..=0xFFF7).contains(&address.0))
        .then_some(address)
    }

    pub(super) fn classify_lifecycle_command(
        &self,
        header: &NwkHeader,
        payload: &[u8],
    ) -> Option<NwkLifecyclePersistence> {
        let src = header.src_addr;
        let command = NwkCommandId::from_u8(*payload.first()?)?;
        match command {
            NwkCommandId::NetworkReport | NwkCommandId::NetworkUpdate => {
                Some(NwkLifecyclePersistence::SecurityState)
            }
            NwkCommandId::Leave => {
                let leave = crate::frames::LeaveCommand::parse(payload.get(1..)?)?;
                if leave.request {
                    self.leave_request_authorized(header).then_some(
                        if leave.remove_children && self.can_route() {
                            NwkLifecyclePersistence::ChildState
                        } else {
                            NwkLifecyclePersistence::SecurityState
                        },
                    )
                } else if self.is_parent(src) {
                    self.parent_leave_ends_membership(leave.remove_children)
                        .then_some(NwkLifecyclePersistence::SecurityState)
                } else {
                    self.neighbors.find_by_short(src).and_then(|entry| {
                        matches!(
                            entry.relationship,
                            crate::neighbor::Relationship::Child
                                | crate::neighbor::Relationship::UnauthenticatedChild
                        )
                        .then_some(NwkLifecyclePersistence::ChildState)
                    })
                }
            }
            NwkCommandId::NetworkStatus => {
                let status = crate::frames::NetworkStatusCommand::parse(payload.get(1..)?)?;
                if status.status_code != crate::frames::NetworkStatusCommand::ADDRESS_CONFLICT {
                    return None;
                }
                // Mirrors the receive handler: an end device's report changes
                // nothing, so it must not schedule lifecycle persistence.
                #[cfg(feature = "router")]
                if self.address_conflict_reporter_is_end_device(src) {
                    return None;
                }
                if status.destination == self.nib.network_address {
                    Some(NwkLifecyclePersistence::SecurityState)
                } else {
                    self.neighbors
                        .find_by_short(status.destination)
                        .and_then(|entry| {
                            (entry.device_type == crate::neighbor::NeighborDeviceType::EndDevice
                                && matches!(
                                    entry.relationship,
                                    crate::neighbor::Relationship::Child
                                        | crate::neighbor::Relationship::UnauthenticatedChild
                                ))
                            .then_some(NwkLifecyclePersistence::ChildState)
                        })
                }
            }
            _ => None,
        }
    }

    // ── NWK Command Handlers ─────────────────────────────────

    /// Park a lifecycle outcome for the layer above, keeping the more urgent
    /// one when a single frame produces two.
    ///
    /// One frame can both reveal an address conflict and carry a command that
    /// reports something itself. There is one outcome slot per frame, so the
    /// events are ordered by how much of the device's membership they decide:
    /// losing the network outranks changing address, which outranks any
    /// per-child service action.
    pub(crate) fn record_command_outcome(&mut self, outcome: NwkCommandOutcome) {
        fn priority(outcome: &NwkCommandOutcome) -> u8 {
            match outcome {
                NwkCommandOutcome::LeaveRequested { .. } | NwkCommandOutcome::ParentLeft { .. } => {
                    3
                }
                NwkCommandOutcome::AddressConflict { .. }
                | NwkCommandOutcome::NewAddress { .. } => 2,
                #[cfg(feature = "router")]
                NwkCommandOutcome::ChildAddressConflict { .. }
                | NwkCommandOutcome::DeviceLeft { .. } => 1,
                #[cfg(feature = "router")]
                NwkCommandOutcome::ChildRejoinRequest { .. }
                | NwkCommandOutcome::EndDeviceTimeoutRequest { .. } => 0,
            }
        }
        let replace = self
            .pending_command_outcome
            .as_ref()
            .is_none_or(|existing| priority(&outcome) > priority(existing));
        if replace {
            self.pending_command_outcome = Some(outcome);
        }
    }

    /// R22 §3.6.1.9.2 detection on an authenticated received frame.
    ///
    /// Two statements of identity can appear in a NWK header:
    ///
    /// * the destination IEEE address, checked "even if it is the
    ///   0xff..ff address" — a frame addressed to our short address but to
    ///   another identity means two devices answer to it;
    /// * the source IEEE address, which travels end to end and is therefore
    ///   the identity a relayed frame still carries. On a frame received
    ///   straight from its originator the auxiliary security header names the
    ///   same device, so a disagreement there is a forged header rather than an
    ///   address conflict and is refused as evidence.
    #[inline(never)]
    pub(super) fn detect_frame_address_conflict(
        &mut self,
        header: &NwkHeader,
        addressed_to_us: bool,
        single_hop: bool,
        security_source: Option<IeeeAddress>,
    ) -> Option<NwkCommandOutcome> {
        if !self.joined || !self.address_conflict_detection_enabled() {
            return None;
        }
        // Before a network key is active an unsecured APS-command unicast is
        // still accepted on a secured network so that pre-key commissioning
        // traffic arrives, and its NWK header is plaintext a device with no
        // keys at all can write. Resolving a
        // conflict changes this device's own address or costs it a rejoin, so
        // only an authenticated header may claim one.
        if self.nib.security_enabled && security_source.is_none() {
            return None;
        }

        if addressed_to_us
            && let Some(dst_ieee) = header.dst_ieee
            && dst_ieee != self.nib.ieee_address
        {
            log::warn!(
                "[NWK] Frame for 0x{:04X} names another IEEE address",
                header.dst_addr.0,
            );
            return Some(self.detect_local_address_conflict());
        }

        if !cfg!(feature = "router") {
            // A non-routing build keeps no network-wide address map: it detects
            // a conflict on its *own* address (above, and from the network's
            // own R22 §3.6.1.9.3 announcement) and rejoins, which is the only
            // resolution R22 gives an end device.
            return None;
        }
        let src_ieee = header.src_ieee?;
        if single_hop && security_source.is_some_and(|source| source != src_ieee) {
            log::warn!(
                "[NWK] Ignoring inconsistent identity for 0x{:04X}",
                header.src_addr.0,
            );
            return None;
        }
        match self.note_address_information(header.src_addr, src_ieee) {
            crate::conflict::AddressCheck::Conflict { outcome } => outcome,
            crate::conflict::AddressCheck::Consistent => None,
        }
    }

    /// Detect an address conflict revealed by a frame that claims *our* short
    /// address as its source (R22 §3.6.1.9.2).
    ///
    /// Only an explicit origin identity in the NWK header may move this
    /// device's address. The auxiliary security source is hop-by-hop: a router
    /// legitimately re-securing our own broadcast names itself there while
    /// preserving our NWK source address. It therefore authenticates the frame
    /// but is not evidence that another device owns our short address.
    ///
    /// On a secured network the frame must additionally pass CCM*, so a forged
    /// header alone cannot push a device off its address. On an unsecured
    /// network the explicit NWK source IEEE is the only evidence available.
    #[inline(never)]
    pub(super) fn detect_self_addressed_conflict(
        &mut self,
        header: &NwkHeader,
        mac_payload: &[u8],
        consumed: usize,
    ) -> Option<(NwkCommandOutcome, Option<crate::security::NwkReplayCounter>)> {
        // Self-address conflicts take an early authentication path, but must
        // still obey the same type/destination admission as ordinary receive.
        if (header.frame_control.frame_type != NwkFrameType::Data as u8
            && header.frame_control.frame_type != NwkFrameType::Command as u8)
            || (!is_unicast_address(header.dst_addr) && !is_nwk_broadcast(header.dst_addr))
        {
            return None;
        }
        if !self.joined || !self.address_conflict_detection_enabled() {
            return None;
        }
        let src_ieee = header.src_ieee?;
        if src_ieee == self.nib.ieee_address {
            return None;
        }

        let replay = if self.nib.security_enabled {
            if !header.frame_control.security {
                return None;
            }
            // A frame that cannot be authenticated proves nothing at all.
            Some(
                self.authenticate_incoming(mac_payload, consumed, header.src_addr)?
                    .replay,
            )
        } else {
            None
        };

        Some((self.detect_local_address_conflict(), replay))
    }

    #[cfg(feature = "router")]
    fn handle_rejoin_request(
        &self,
        header: &NwkHeader,
        secured: bool,
        security_source: Option<IeeeAddress>,
        payload: &[u8],
    ) -> Option<NwkCommandOutcome> {
        if !self.can_route()
            || header.dst_addr != self.nib.network_address
            || header.radius != 1
            || !is_unicast_address(header.src_addr)
            || payload.len() != 1
        {
            log::warn!(
                "[NWK] Rejecting malformed Rejoin Request from 0x{:04X}",
                header.src_addr.0
            );
            return None;
        }
        if header
            .dst_ieee
            .is_some_and(|address| address != self.nib.ieee_address)
        {
            return None;
        }
        let ieee = header.src_ieee?;
        if secured && security_source != Some(ieee) {
            log::warn!("[NWK] Rejoin Request IEEE does not match its security source");
            return None;
        }

        Some(NwkCommandOutcome::ChildRejoinRequest {
            src: header.src_addr,
            ieee,
            capability_info: payload[0],
            secured,
        })
    }

    /// Handle incoming NWK End Device Timeout Request (0x0B) on a parent.
    ///
    /// The R22 server side. Accepted only when every one of these holds, so an
    /// arbitrary network member can never rewrite a child's timeout state:
    /// - this device can route (only a parent answers requests);
    /// - the frame was addressed directly to this parent's own short address
    ///   (and matching IEEE, if the sender included one);
    /// - the source is a real unicast address;
    /// - the reserved End Device Configuration byte is zero and the requested
    ///   enumeration is defined (0..=14) — enforced by the wire parser;
    /// - on a secured network the frame was NWK-authenticated (the shared
    ///   dispatcher guard) and its auxiliary-header source IEEE matches the
    ///   IEEE the sender advertised;
    /// - the sender is a directly-attached, **authenticated** child of this
    ///   parent whose stored IEEE matches that authenticated identity.
    ///
    /// The actual policy decision and the 0x0C transmission (which may be
    /// indirect for a sleepy child) are performed asynchronously by the layer
    /// above via [`NwkLayer::respond_to_end_device_timeout_request`], so this
    /// synchronous handler only validates and reports.
    #[cfg(feature = "router")]
    fn handle_ed_timeout_request(
        &self,
        header: &NwkHeader,
        secured: bool,
        security_source: Option<IeeeAddress>,
        payload: &[u8],
    ) -> Option<NwkCommandOutcome> {
        if !self.can_route() {
            return None;
        }
        if header.dst_addr != self.nib.network_address {
            return None;
        }
        if header
            .dst_ieee
            .is_some_and(|address| address != self.nib.ieee_address)
        {
            return None;
        }
        if !is_unicast_address(header.src_addr) {
            return None;
        }
        // On a secured network the request must be authenticated; the shared
        // dispatcher guard already enforced this, so a false `secured` here can
        // only occur on an unsecured network, where no authenticated child can
        // exist and the relationship check below fails anyway.
        if self.nib.security_enabled && !secured {
            return None;
        }
        let request = crate::frames::EdTimeoutRequest::parse(payload)?;

        // Authenticated identity of the sender: the NWK security source on a
        // secured network, otherwise the IEEE the sender embedded in the
        // header. Any embedded IEEE must agree with the authenticated one.
        let ieee = if secured {
            security_source?
        } else {
            header.src_ieee?
        };
        if header.src_ieee.is_some_and(|address| address != ieee) {
            log::warn!(
                "[NWK] ED Timeout Request IEEE does not match its security source (0x{:04X})",
                header.src_addr.0
            );
            return None;
        }

        // The sender must be a directly-attached authenticated child, matched
        // by both its short address and the authenticated IEEE. A provisional
        // (unauthenticated) child, a router, a sibling or an unknown device is
        // refused silently — no response is sent.
        let is_attached_child =
            self.neighbors
                .find_by_short(header.src_addr)
                .is_some_and(|entry| {
                    entry.relationship == crate::neighbor::Relationship::Child
                        && entry.ieee_address == ieee
                });
        if !is_attached_child {
            log::warn!(
                "[NWK] Ignoring ED Timeout Request from non-child 0x{:04X}",
                header.src_addr.0
            );
            return None;
        }

        Some(NwkCommandOutcome::EndDeviceTimeoutRequest {
            src: header.src_addr,
            ieee,
            requested_timeout: request.requested_timeout,
        })
    }

    /// Handle incoming NWK End Device Timeout Response (0x0C).
    ///
    /// Accepted only when every one of these holds:
    /// - this device is an end device (a router never negotiates a timeout
    ///   for itself);
    /// - the frame came from the current parent, and that parent address is a
    ///   real unicast address rather than the unassigned/broadcast range;
    /// - the frame was addressed to this device's own network address;
    /// - the shared secured-NWK-command guard in the dispatcher already
    ///   passed, so on a secured network the frame was NWK-decrypted.
    ///
    /// Without the source and destination checks any neighbour could shorten
    /// this device's keepalive interval or advertise a keepalive method the
    /// real parent does not implement, which would silently age the device out
    /// of its parent's child table.
    ///
    /// No [`NwkCommandOutcome`] is produced: the effect is entirely NIB state,
    /// which the layer above detects by comparing the negotiation fields
    /// around `process_incoming_nwk_frame`.
    fn handle_ed_timeout_response(&mut self, src: ShortAddress, dst: ShortAddress, payload: &[u8]) {
        if self.device_type != crate::DeviceType::EndDevice {
            return;
        }
        let parent = self.nib.parent_address;
        if !is_unicast_address(parent) || src != parent || dst != self.nib.network_address {
            log::warn!(
                "[NWK] Ignoring ED Timeout Response src=0x{:04X} dst=0x{:04X} (parent=0x{:04X})",
                src.0,
                dst.0,
                parent.0,
            );
            return;
        }
        let Some(response) = crate::frames::EdTimeoutResponse::parse(payload) else {
            log::warn!("[NWK] Malformed ED Timeout Response from 0x{:04X}", src.0);
            return;
        };

        match response.status {
            crate::frames::ED_TIMEOUT_STATUS_SUCCESS => {
                if !self.nib.take_end_device_timeout_response_pending() {
                    log::warn!(
                        "[NWK] Ignoring unsolicited ED Timeout Response from 0x{:04X}",
                        src.0
                    );
                    return;
                }
                self.nib.accept_end_device_timeout(response.parent_info);
                log::info!(
                    "[NWK] ED Timeout accepted: enum={} parent_info=0x{:02X}",
                    self.nib.end_device_timeout,
                    self.nib.parent_information,
                );
            }
            crate::frames::ED_TIMEOUT_STATUS_INCORRECT_VALUE => {
                if !self.nib.take_end_device_timeout_response_pending() {
                    log::warn!(
                        "[NWK] Ignoring unsolicited ED Timeout Response from 0x{:04X}",
                        src.0
                    );
                    return;
                }
                // A refusal carries no usable parent information, so any
                // previously validated advertisement stays untouched.
                let lowered = self.nib.lower_requested_end_device_timeout();
                if !lowered {
                    // Nothing left to ask for, but the parent did answer.
                    self.nib.settle_end_device_timeout();
                }
                log::warn!(
                    "[NWK] ED Timeout refused; requested enum now {} (lowered={})",
                    self.nib.requested_end_device_timeout,
                    lowered,
                );
            }
            other => {
                log::warn!("[NWK] Unknown ED Timeout Response status 0x{:02X}", other);
            }
        }
    }

    /// Whether a Leave *request* from `src` to `dst` may remove this device.
    ///
    /// R22 §3.6.1.10.3.1: a coordinator ignores Leave requests, as does any
    /// device for a broadcast one, so the request must be unicast to us. An
    /// end device accepts it only from its parent. A router may accept it
    /// without regard to the relationship; this stack narrows that to the
    /// parent it joined through or the coordinator, which is the Trust
    /// Center of a centralized network. The parent counts only while it is
    /// a unicast address: a router whose parent left has none.
    ///
    /// The request may name its device by the IEEE address, too (R22 §3.4.4.2).
    /// One for another device at the same short address is not ours; that both
    /// have it is an address conflict and is dealt with as such.
    fn leave_request_authorized(&self, header: &NwkHeader) -> bool {
        let src = header.src_addr;
        if self.device_type == DeviceType::Coordinator
            || header.dst_addr != self.nib.network_address
            || header
                .dst_ieee
                .is_some_and(|ieee| ieee != self.nib.ieee_address)
        {
            return false;
        }
        let parent = self.nib.parent_address;
        (is_unicast_address(parent) && src == parent)
            || (self.device_type == DeviceType::Router && src == ShortAddress::COORDINATOR)
    }

    /// Whether `src` is this device's parent. Only a unicast parent counts:
    /// a coordinator, or a router whose parent left, has none (0xFFFF), so a
    /// Leave indication with that source address cannot end its membership.
    fn is_parent(&self, src: ShortAddress) -> bool {
        is_unicast_address(self.nib.parent_address) && src == self.nib.parent_address
    }

    /// Whether our parent's Leave *indication* ends our own membership.
    ///
    /// R22 §3.6.1.10.3: an end device whose parent left must find a new
    /// parent. A router does not depend on the device it joined through and
    /// leaves only when that parent also removed its children; otherwise it
    /// just forgets the departed neighbour.
    fn parent_leave_ends_membership(&self, remove_children: bool) -> bool {
        self.device_type == DeviceType::EndDevice || remove_children
    }

    /// Handle incoming NWK Leave command.
    ///
    /// A Leave *request* is honoured only as described by
    /// [`Self::leave_request_authorized`]. A Leave *indication* (a device
    /// announcing that it left) is honoured when addressed to this device or
    /// to the rx-on-when-idle broadcast address.
    fn handle_nwk_leave(
        &mut self,
        header: &NwkHeader,
        from_owner: bool,
        payload: &[u8],
    ) -> Option<NwkCommandOutcome> {
        let (src, dst) = (header.src_addr, header.dst_addr);
        let Some(leave) = crate::frames::LeaveCommand::parse(payload) else {
            log::warn!("[NWK] Malformed Leave command from 0x{:04X}", src.0);
            return None;
        };

        log::info!(
            "[NWK] Leave from 0x{:04X} (remove_children={}, request={}, rejoin={})",
            src.0,
            leave.remove_children,
            leave.request,
            leave.rejoin
        );

        if leave.request {
            if !self.leave_request_authorized(header) {
                log::warn!(
                    "[NWK] Ignoring unauthorized leave request src=0x{:04X} dst=0x{:04X}",
                    src.0,
                    dst.0
                );
                return None;
            }
            // A parent asked to remove its children must keep the current
            // network/key context alive until each child Leave/eviction is
            // durably checkpointed. Leaf devices, and ordinary Leave requests,
            // stop using the network immediately.
            if !(leave.remove_children && self.can_route()) {
                self.joined = false;
            }
            // The parent relationship is over either way, so the R22 End
            // Device Timeout has to be renegotiated with whichever parent
            // accepts the device next.
            self.nib.reset_end_device_timeout_negotiation();
            self.nib.device_announce_pending = false;
            self.nib.parent_link_provisional = false;
            return Some(NwkCommandOutcome::LeaveRequested {
                src,
                rejoin: leave.rejoin,
                remove_children: leave.remove_children,
            });
        }

        if dst != self.nib.network_address && dst != ShortAddress::BROADCAST_RX_ON_WHEN_IDLE {
            return None;
        }
        // A late Leave of the device that had this address before.
        if !from_owner {
            log::warn!("[NWK] Leave from 0x{:04X} is not of its owner", src.0);
            return None;
        }
        crate::host_events::host_event!(self.host_note_leave(src, leave.rejoin));
        #[cfg(feature = "router")]
        let departing_child = self.neighbors.find_by_short(src).and_then(|entry| {
            matches!(
                entry.relationship,
                crate::neighbor::Relationship::Child
                    | crate::neighbor::Relationship::UnauthenticatedChild
            )
            .then_some(entry.ieee_address)
        });
        self.forget_child(src);
        // The departed device's address is free for reuse: routes to it or
        // through it are stale from now on.
        #[cfg(feature = "router")]
        self.forget_routes_for(src);
        if self.is_parent(src) {
            if !self.parent_leave_ends_membership(leave.remove_children) {
                // The router stays on the network with its keys and address.
                // The departed parent's address may be reassigned, so it must
                // no longer authorize Leave requests or serve as tree hop.
                log::info!(
                    "[NWK] Parent 0x{:04X} left; router stays joined without a parent",
                    src.0
                );
                self.nib.parent_address = ShortAddress(0xFFFF);
                self.nib.parent_link_provisional = false;
                return None;
            }
            self.joined = false;
            self.nib.reset_end_device_timeout_negotiation();
            self.nib.device_announce_pending = false;
            self.nib.parent_link_provisional = false;
            return Some(NwkCommandOutcome::ParentLeft { src });
        }
        #[cfg(feature = "router")]
        {
            departing_child.map(|ieee| NwkCommandOutcome::DeviceLeft { src, ieee })
        }
        #[cfg(not(feature = "router"))]
        {
            None
        }
    }
}

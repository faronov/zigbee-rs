//! NLDE-DATA.request: building and securing outgoing NWK frames, direct and
//! indirect (sleepy child) delivery, and the Rejoin / End Device Timeout
//! responses a parent sends.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Serialize `header` and `payload` into `buf`, applying NWK security when
    /// `header.frame_control.security` is set. Returns the frame length.
    ///
    /// This is the single frame builder behind the data service, the NWK
    /// command senders and the relay path. Every secured frame therefore gets:
    ///
    /// - the caller's header as CCM* additional authenticated data, so any
    ///   mutation (radius, source-route relay index) must already be applied —
    ///   security is computed over the header that actually goes on air;
    /// - an auxiliary header carrying *this* device's IEEE address and active
    ///   key sequence number, matching the hop-by-hop NWK security model;
    /// - a frame counter taken from the durable outgoing reservation, never a
    ///   counter reused from another device or another frame;
    /// - zeroed over-the-air security-level bits (spec §4.3.1.2), while CCM*
    ///   itself uses the real ENC-MIC-32 level.
    ///
    /// The key is resolved before a counter is drawn so a frame that cannot be
    /// encrypted never burns durably reserved counter space.
    /// The active network key together with its own sequence number.
    ///
    /// Every NWK-secured transmission takes both from this one entry so the
    /// auxiliary header's key sequence number always names the key CCM*
    /// actually used, whatever `nib.active_key_seq_number` holds.
    #[inline]
    pub(crate) fn active_tx_key(&self) -> Option<(crate::security::AesKey, u8)> {
        self.security
            .active_key()
            .map(|entry| (entry.key, entry.seq_number))
    }

    pub(crate) fn build_nwk_frame(
        &mut self,
        header: &NwkHeader,
        payload: &[u8],
        buf: &mut [u8; MAX_NWK_FRAME],
    ) -> Result<usize, NwkStatus> {
        let hdr_len = header.serialize(buf);

        if !header.frame_control.security {
            let end = hdr_len + payload.len();
            if end > buf.len() {
                return Err(NwkStatus::FrameTooLong);
            }
            buf[hdr_len..end].copy_from_slice(payload);
            return Ok(end);
        }

        // This also fences queued routing responses and upper-layer sends
        // while receive-side activation is waiting for durable completion.
        if self.security.activation_pending {
            return Err(NwkStatus::NotPermitted);
        }
        // The key and the sequence number named in the auxiliary header come
        // from the same active key entry, so they cannot diverge.
        let Some((key, key_seq_number)) = self.active_tx_key() else {
            log::warn!("[NWK] No active network key for encryption");
            return Err(NwkStatus::NoKey);
        };
        let sec_hdr = crate::security::NwkSecurityHeader {
            security_control: crate::security::NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter: self
                .nib
                .next_frame_counter()
                .ok_or(NwkStatus::MaxFrmCounterReached)?,
            source_address: self.nib.ieee_address,
            key_seq_number,
        };
        if hdr_len + crate::security::NWK_AUX_HEADER_LEN > buf.len() {
            return Err(NwkStatus::FrameTooLong);
        }
        let aad_len = hdr_len + sec_hdr.serialize(&mut buf[hdr_len..]);

        let Some(encrypted) =
            self.security
                .encrypt_with(&mut self.mac, &buf[..aad_len], payload, &key, &sec_hdr)
        else {
            log::warn!("[NWK] Encryption failed");
            return Err(NwkStatus::BadCcmOutput);
        };
        let end = aad_len + encrypted.len();
        if end > buf.len() {
            return Err(NwkStatus::FrameTooLong);
        }
        buf[aad_len..end].copy_from_slice(&encrypted);
        // Zigbee transmits zero in the over-the-air security-level bits.
        buf[hdr_len] &= !0x07;

        log::debug!(
            "[NWK TX] sec: fc={} key_seq={} ieee={:02X?}",
            sec_hdr.frame_counter,
            sec_hdr.key_seq_number,
            &sec_hdr.source_address[..4],
        );
        Ok(end)
    }

    /// Send NWK data to a destination address.
    ///
    /// This is the primary data service used by the APS layer above.
    /// It builds a NWK frame, determines the MAC next-hop, and sends via MAC.
    pub async fn nlde_data_request(
        &mut self,
        dst_addr: ShortAddress,
        radius: u8,
        payload: &[u8],
        security_enable: bool,
        discover_route: bool,
    ) -> Result<NldeDataConfirm, NwkStatus> {
        self.nlde_data_request_tagged(
            dst_addr,
            radius,
            payload,
            security_enable,
            discover_route,
            crate::IndirectFrameKind::Data,
        )
        .await
    }

    /// Queue a protected one-hop key update for an authorized sleepy child.
    #[cfg(feature = "router")]
    pub async fn send_network_key_update_to_child(
        &mut self,
        child: ShortAddress,
        payload: &[u8],
        sequence: u8,
    ) -> Result<NldeDataConfirm, NwkStatus> {
        if !self.can_route()
            || !self.is_sleepy_child(child)
            || !self
                .neighbors
                .find_by_short(child)
                .is_some_and(|entry| entry.relationship == crate::neighbor::Relationship::Child)
        {
            return Err(NwkStatus::UnknownDevice);
        }
        if !self.nib.security_enabled {
            return Err(NwkStatus::NoKey);
        }
        self.nlde_data_request_tagged(
            child,
            1,
            payload,
            true,
            false,
            crate::IndirectFrameKind::NetworkKeyUpdate(sequence),
        )
        .await
    }

    async fn nlde_data_request_tagged(
        &mut self,
        dst_addr: ShortAddress,
        radius: u8,
        payload: &[u8],
        security_enable: bool,
        discover_route: bool,
        kind: crate::IndirectFrameKind,
    ) -> Result<NldeDataConfirm, NwkStatus> {
        // Consume the one-shot alias first so it can never leak into a later
        // frame, whatever path this request takes.
        #[cfg(feature = "green-power")]
        let alias = self.tx_alias.take();
        #[cfg(not(feature = "router"))]
        let _ = kind;
        if !self.joined {
            log::warn!(
                "[NWK] nlde_data_request called but not joined! dst=0x{:04X}",
                dst_addr.0
            );
            return Err(NwkStatus::InvalidRequest);
        }
        #[cfg(feature = "router")]
        if self.awaits_many_to_one(dst_addr) {
            log::warn!(
                "[NWK] Failed many-to-one route to 0x{:04X} awaits a new MTOR discovery",
                dst_addr.0,
            );
            return Err(NwkStatus::RouteError);
        }

        // A concentrator sends over the path a Route Record established, when
        // it has one ([`Self::originated_source_route`] holds the precedence
        // rules). Zigbee stores the relay closest to the destination first and
        // the relay closest to this originator last. Therefore the source
        // route starts at `relay_count - 1` and each relay decrements the
        // index as the frame approaches the destination (see
        // [`process_source_route`]).
        #[cfg(feature = "concentrator")]
        let source_route_subframe = self.originated_source_route(
            dst_addr,
            payload.len(),
            security_enable && self.nib.security_enabled,
        );
        #[cfg(not(feature = "concentrator"))]
        let source_route_subframe: Option<crate::frames::SourceRoute> = None;
        let has_source_route = source_route_subframe.is_some();

        // Resolve the MAC next hop before allocating a sequence number or a
        // durably reserved security frame counter: a frame that cannot be
        // routed must not consume counter space that can never be reused.
        //
        // A source-routed frame goes to the relay named by its initial index;
        // only a frame without one consults the routing table, and only that
        // frame can therefore be unroutable.
        #[cfg(feature = "router")]
        let next_hop = match source_route_subframe
            .as_ref()
            .and_then(|sr| sr.relay_list.get(sr.relay_index as usize).copied())
        {
            Some(first_relay) => first_relay,
            None => match self.resolve_next_hop(dst_addr) {
                Ok(hop) => hop,
                Err(status) => {
                    return self
                        .handle_unroutable_destination(dst_addr, discover_route, status)
                        .await;
                }
            },
        };
        #[cfg(not(feature = "router"))]
        let next_hop = self.resolve_next_hop(dst_addr)?;

        // R22 §3.6.3.3: no routing-table entry backs a best-effort direct hop
        // (a weak, one-way, unreported or failed link), so this frame takes
        // it while route discovery looks for a usable path for the following
        // ones. The RREQ goes first, before this frame reserves its security
        // counter, so counters reach the air in order. After a NoAck without
        // an alternative the penalised link is unconfirmed, so the next frame
        // to this destination starts the discovery.
        #[cfg(feature = "router")]
        if !has_source_route && discover_route && self.direct_hop_unconfirmed(dst_addr, next_hop) {
            let _ = self
                .handle_unroutable_destination(dst_addr, true, NwkStatus::RouteError)
                .await;
        }

        // Auto Route Record: if the destination route requires one, transmit
        // it before reserving the data frame's security counter. Receivers
        // commit replay counters in transmission order, so building data
        // first would assign it N, send the Route Record as N+1, then have the
        // next hop reject the later data frame N as a replay.
        #[cfg(feature = "router")]
        if is_unicast_address(dst_addr) {
            let needs_rr = self
                .routing
                .get_entry(dst_addr)
                .map(|e| e.route_record_required)
                .unwrap_or(false);
            if needs_rr {
                log::debug!(
                    "[NWK] Sending Route Record to concentrator 0x{:04X}",
                    dst_addr.0
                );
                if let Err(status) = self.send_route_record(dst_addr, &[]).await {
                    // The record went nowhere: the many-to-one route failed
                    // at its first hop (R22 §3.6.3.7.1), as a data frame
                    // would have.
                    if status == NwkStatus::ChannelAccessFailure {
                        // The channel was busy: the route stands, and the
                        // record still comes before the next data frame.
                        return Err(status);
                    }
                    let failed_hop = self.routing.next_hop(dst_addr);
                    self.routing.remove(dst_addr);
                    if status == NwkStatus::RouteError
                        && let Some(failed_hop) = failed_hop
                    {
                        self.report_many_to_one_failure(
                            dst_addr,
                            self.nib.network_address,
                            failed_hop,
                        );
                    }
                    return Err(status);
                }
                self.routing.clear_route_record_required(dst_addr);
            }
        }
        #[cfg(not(feature = "green-power"))]
        let seq = self.nib.next_seq();
        #[cfg(feature = "green-power")]
        let seq = match alias {
            Some((_, alias_seq)) => alias_seq,
            None => self.nib.next_seq(),
        };

        // Build NWK header
        // Note: multicast flag is ONLY for group-addressed frames (via APS group delivery).
        // The defined broadcast addresses must NOT set the multicast flag.
        // End devices suppress route discovery (parent handles routing).

        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Data as u8,
                protocol_version: 0x02,
                discover_route: {
                    #[cfg(feature = "router")]
                    {
                        if discover_route && self.device_type != DeviceType::EndDevice {
                            1
                        } else {
                            0
                        }
                    }
                    #[cfg(not(feature = "router"))]
                    {
                        let _ = discover_route;
                        0
                    }
                },
                multicast: false,
                security: security_enable && self.nib.security_enabled,
                source_route: has_source_route,
                dst_ieee_present: false,
                src_ieee_present: false,
                end_device_initiator: false, // Maximise compatibility with older stacks
            },
            dst_addr,
            #[cfg(not(feature = "green-power"))]
            src_addr: self.nib.network_address,
            #[cfg(feature = "green-power")]
            src_addr: alias.map_or(self.nib.network_address, |(alias_addr, _)| alias_addr),
            radius,
            seq_number: seq,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: source_route_subframe,
        };

        // Serialize the frame, applying NWK security when the header asks for
        // it. The shared builder owns key selection, the durable frame-counter
        // reservation and CCM* so this path cannot drift from the command and
        // relay paths.
        let mut nwk_buf = [0u8; MAX_NWK_FRAME];
        let total_len = self.build_nwk_frame(&header, payload, &mut nwk_buf)?;

        // Locally originated traffic uses the same bounded indirect queue as
        // relayed traffic when its final destination is our sleepy child.
        #[cfg(feature = "router")]
        if !has_source_route && next_hop == dst_addr && self.is_sleepy_child(next_hop) {
            let _slot =
                self.enqueue_tagged_indirect_for_child(next_hop, &nwk_buf[..total_len], kind)?;
            #[cfg(feature = "adaptive-indirect")]
            self.indirect
                .set_aps_counter(_slot, crate::acknowledged_unicast(payload));
            return Ok(NldeDataConfirm {
                status: NwkStatus::Success,
                nsdu_handle: seq,
            });
        }

        log::info!(
            "[NWK TX] dst=0x{:04X} next_hop=0x{:04X} sec={} len={} hdr={:02X?}",
            dst_addr.0,
            next_hop.0,
            security_enable && self.nib.security_enabled,
            total_len,
            &nwk_buf[..core::cmp::min(8, total_len)],
        );
        // Send via MAC
        #[cfg(feature = "router")]
        let (mac_result, used_hop) = self
            .send_hop(
                dst_addr,
                next_hop,
                &nwk_buf[..total_len],
                seq,
                !has_source_route,
            )
            .await;
        #[cfg(not(feature = "router"))]
        let mac_result = self
            .mac
            .mcps_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: MacAddress::Short(self.nib.pan_id, next_hop),
                payload: &nwk_buf[..total_len],
                msdu_handle: seq,
                tx_options: TxOptions {
                    // Fix 9: No MAC ACK for broadcast
                    ack_tx: next_hop != ShortAddress::BROADCAST,
                    ..Default::default()
                },
            })
            .await;

        // R22 §3.6.5: a router keeps its own broadcast for passive
        // acknowledgement by its router neighbours, like a relayed one.
        #[cfg(feature = "router")]
        if mac_result.is_ok() && next_hop == ShortAddress::BROADCAST && self.can_route() {
            // An alias source (GP 1.1 A.3.6.3.3) escapes the own-source
            // receive filter. Recording the transaction makes a neighbour's
            // relay of it a BTT duplicate, i.e. its passive acknowledgement,
            // instead of a new broadcast we would deliver and relay again.
            #[cfg(feature = "green-power")]
            if alias.is_some() && !self.btr.record(header.src_addr, seq) {
                log::debug!(
                    "[NWK] BTT full: alias 0x{:04X} seq={} not recorded",
                    header.src_addr.0,
                    seq
                );
            }
            self.track_broadcast(&header, payload);
        }

        #[cfg(feature = "router")]
        if has_source_route {
            self.concentrator.note_source_routed();
        }
        if let Err(ref e) = mac_result {
            log::warn!("[NWK TX] MAC send failed: {:?}", e);
            #[cfg(feature = "router")]
            if !channel_busy(&mac_result) {
                if has_source_route {
                    // The first relay of the recorded path is gone: forget the
                    // path (the next frame falls back to the routing table or
                    // discovery) and let the concentrator relearn it.
                    self.source_route_table.remove(dst_addr);
                    self.routing.remove(dst_addr);
                    self.concentrator.note_delivery_failure();
                } else if self
                    .routing
                    .get_entry(dst_addr)
                    .is_some_and(|route| route.many_to_one)
                {
                    self.routing.remove(dst_addr);
                    self.report_many_to_one_failure(dst_addr, self.nib.network_address, used_hop);
                }
            }
        } else {
            // A source route that just carried a frame is in use.
            #[cfg(feature = "router")]
            if has_source_route {
                self.source_route_table.note_used(dst_addr);
            }
        }

        mac_result.map_err(|error| match error {
            zigbee_mac::MacError::ChannelAccessFailure => NwkStatus::ChannelAccessFailure,
            _ => NwkStatus::RouteError,
        })?;
        Ok(NldeDataConfirm {
            status: NwkStatus::Success,
            nsdu_handle: seq,
        })
    }

    /// Refresh a locally secured, queued NWK frame immediately before delivery.
    ///
    /// R22 4.7.3.10.6 permits receiving with the retained previous key, not
    /// transmitting with it. Even without a switch, an enqueue-time counter
    /// may be stale by the time the child polls. Authenticate the queued
    /// ciphertext without touching incoming replay state, then use the shared
    /// builder for the current key and a fresh durably reserved counter.
    ///
    /// The NWK header and APS payload are unchanged: this is neither another
    /// routing hop nor a new APS transaction. Missing/retired keys, bad MICs,
    /// exhausted reservations and pending activation all fail closed.
    pub(crate) fn refresh_indirect_frame(
        &mut self,
        frame: &[u8],
        output: &mut [u8; MAX_NWK_FRAME],
    ) -> Result<usize, NwkStatus> {
        if self.security.activation_pending {
            return Err(NwkStatus::NotPermitted);
        }
        if frame.len() > output.len() {
            return Err(NwkStatus::FrameTooLong);
        }
        let (header, header_len) = NwkHeader::parse(frame).ok_or(NwkStatus::InvalidRequest)?;
        if !header.frame_control.security {
            // Unsecured commissioning responses must stay unsecured.
            output[..frame.len()].copy_from_slice(frame);
            return Ok(frame.len());
        }
        let (security_header, aux_len) =
            crate::security::NwkSecurityHeader::parse(&frame[header_len..])
                .ok_or(NwkStatus::BadCcmOutput)?;
        if security_header.source_address != self.nib.ieee_address
            || !security_header.uses_network_key_with_extended_nonce()
        {
            // The queue holds frames already secured by this hop, not raw
            // received frames that would still need admission/replay checks.
            return Err(NwkStatus::BadCcmOutput);
        }
        if self
            .security
            .active_key()
            .is_none_or(|entry| entry.seq_number != self.nib.active_key_seq_number)
        {
            return Err(NwkStatus::NoKey);
        }
        let key = self
            .security
            .key_by_seq(security_header.key_seq_number)
            .ok_or(NwkStatus::NoKey)?
            .key;
        let aad_len = header_len + aux_len;
        if aad_len > MAX_NWK_AAD {
            return Err(NwkStatus::FrameTooLong);
        }
        let mut aad = [0u8; MAX_NWK_AAD];
        aad[..aad_len].copy_from_slice(&frame[..aad_len]);
        aad[header_len] = (aad[header_len] & !0x07) | 0x05;
        let plaintext = self
            .security
            .decrypt_with(
                &mut self.mac,
                &aad[..aad_len],
                &frame[aad_len..],
                &key,
                &security_header,
            )
            .ok_or(NwkStatus::BadCcmOutput)?;
        self.build_nwk_frame(&header, &plaintext, output)
    }

    /// Header of a NWK command from this parent to a device one hop away.
    ///
    /// The parent's own IEEE address rides in it: R22 §3.4.4.2 (Leave),
    /// §3.4.7.2 (Rejoin Response: the child ties the new parent's short
    /// address to its EUI), §3.4.12.2 (End Device Timeout Response) and
    /// §3.6.1.9.1 (every NWK command) ask for it.
    #[inline(never)]
    pub(crate) fn one_hop_command_header(
        &mut self,
        dst_addr: ShortAddress,
        dst_ieee: Option<IeeeAddress>,
        security: bool,
    ) -> NwkHeader {
        NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Command as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security,
                source_route: false,
                dst_ieee_present: dst_ieee.is_some(),
                src_ieee_present: true,
                end_device_initiator: false,
            },
            dst_addr,
            src_addr: self.nib.network_address,
            radius: 1,
            seq_number: self.nib.next_seq(),
            dst_ieee,
            src_ieee: Some(self.nib.ieee_address),
            multicast_control: None,
            source_route: None,
        }
    }

    /// Send a one-hop Rejoin Response using exactly the security state of the
    /// corresponding request.
    ///
    /// `request_address` remains the MAC/NWK destination even when the
    /// response assigns a different short address. Sleepy requesters poll
    /// using that old address until they receive the response.
    pub async fn send_rejoin_response(
        &mut self,
        request_address: ShortAddress,
        child_ieee: IeeeAddress,
        assigned_address: ShortAddress,
        status: u8,
        secured: bool,
        rx_on_when_idle: bool,
    ) -> Result<RejoinResponseDelivery, NwkStatus> {
        if !self.can_route() || !is_unicast_address(request_address) {
            return Err(NwkStatus::InvalidRequest);
        }

        // A device that polls from an address another one has, or is about to
        // get, cannot be told apart there: it gets its response at once.
        let indirect = !rx_on_when_idle
            && status == 0x00
            && !self.child_address_claimed(request_address, &child_ieee);
        let stale = [
            IndirectFrameKind::RejoinResponse,
            IndirectFrameKind::AddressChange,
        ];
        if indirect
            && self.indirect.is_full()
            && !stale
                .iter()
                .any(|&kind| self.indirect.has_pending_kind(request_address, kind))
        {
            return Err(NwkStatus::FrameNotBuffered);
        }

        let header = self.one_hop_command_header(request_address, Some(child_ieee), secured);
        let sequence = header.seq_number;
        let command = [
            NwkCommandId::RejoinResponse as u8,
            assigned_address.0 as u8,
            (assigned_address.0 >> 8) as u8,
            status,
        ];
        let mut frame = [0u8; MAX_NWK_FRAME];
        let frame_len = self.build_nwk_frame(&header, &command, &mut frame)?;

        if indirect {
            let kind = match self.neighbors.find_by_ieee(&child_ieee).map(|e| e.txn()) {
                Some(crate::neighbor::ChildTxn::Move { new }) if new == assigned_address => {
                    IndirectFrameKind::AddressChange
                }
                _ => IndirectFrameKind::RejoinResponse,
            };
            // A rejoining child may still poll with its previous address.
            // Replace only a stale Rejoin Response and preserve unrelated
            // application or lifecycle data already queued for the child.
            for kind in stale {
                self.indirect.remove_kind(request_address, kind);
            }
            self.queue_indirect(request_address, &frame[..frame_len], kind)?;
            // Frame Pending is the queued response's from here on.
            #[cfg(feature = "router")]
            self.stray_polls.forget(request_address);
            return Ok(RejoinResponseDelivery::Indirect);
        }

        self.mac
            .mcps_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: MacAddress::Short(self.nib.pan_id, request_address),
                payload: &frame[..frame_len],
                msdu_handle: sequence,
                tx_options: TxOptions {
                    ack_tx: true,
                    ..Default::default()
                },
            })
            .await
            .map_err(|_| NwkStatus::RouteError)?;
        Ok(RejoinResponseDelivery::Direct)
    }

    /// Apply the R22 End Device Timeout policy for a validated child request
    /// and transmit the End Device Timeout Response (0x0C).
    ///
    /// Called by the layer above for a
    /// [`NwkCommandOutcome::EndDeviceTimeoutRequest`]. The identity and
    /// authentication checks were already made by `handle_ed_timeout_request`;
    /// this re-validates that `child`/`child_ieee` still name an authenticated
    /// end-device child (the child table could have changed between receive and
    /// this async step) and then:
    /// - accepts every defined enumeration 0..=14 — this parent imposes no
    ///   tighter bound — recording it as the child's accepted timeout and
    ///   answering `SUCCESS`;
    /// - answers `INCORRECT_VALUE` and falls back to
    ///   [`crate::frames::ED_TIMEOUT_ENUM_DEFAULT`] for any other value (unreachable through
    ///   the strict wire parser, but kept as an explicit deterministic branch);
    /// - refreshes the child's deadline, because the request itself is an End
    ///   Device Timeout Request keepalive;
    /// - advertises both supported keepalive methods in `nwkParentInformation`.
    ///
    /// A sleepy child receives the response indirectly through the parent's
    /// queue on its next MAC Data Request; an rx-on child receives it directly.
    pub async fn respond_to_end_device_timeout_request(
        &mut self,
        child: ShortAddress,
        child_ieee: IeeeAddress,
        requested_timeout: u8,
    ) -> Result<(), NwkStatus> {
        use crate::frames::{
            ED_TIMEOUT_ENUM_DEFAULT, ED_TIMEOUT_STATUS_INCORRECT_VALUE, ED_TIMEOUT_STATUS_SUCCESS,
            PARENT_INFO_MASK, ed_timeout_enum_to_seconds,
        };

        if !self.can_route() {
            return Err(NwkStatus::InvalidRequest);
        }
        let rx_on_when_idle = match self.neighbors.find_by_short(child) {
            Some(entry)
                if entry.relationship == crate::neighbor::Relationship::Child
                    && entry.ieee_address == child_ieee =>
            {
                entry.rx_on_when_idle
            }
            _ => return Err(NwkStatus::UnknownDevice),
        };

        // Explicit supported-enumeration policy: accept all R22 values.
        let (status, accepted) = match ed_timeout_enum_to_seconds(requested_timeout) {
            Some(_) => (ED_TIMEOUT_STATUS_SUCCESS, requested_timeout),
            None => (ED_TIMEOUT_STATUS_INCORRECT_VALUE, ED_TIMEOUT_ENUM_DEFAULT),
        };

        if let Some(entry) = self.neighbors.find_by_short_mut(child) {
            entry.end_device_timeout = accepted;
            // The request is itself a keepalive, so re-arm the deadline from
            // the (possibly new) accepted enumeration.
            entry.refresh_end_device_timeout();
            entry.age = 0;
            entry.keepalive_confirmed = true;
            self.mark_child_countdowns();
        }

        // This parent implements both keepalive methods.
        let parent_info = PARENT_INFO_MASK;
        log::info!(
            "[NWK] ED Timeout {} for child 0x{:04X}: enum={} parent_info=0x{:02X}",
            if status == ED_TIMEOUT_STATUS_SUCCESS {
                "accepted"
            } else {
                "refused"
            },
            child.0,
            accepted,
            parent_info,
        );
        self.send_end_device_timeout_response(
            child,
            child_ieee,
            status,
            parent_info,
            rx_on_when_idle,
        )
        .await
    }

    /// Send a one-hop End Device Timeout Response (0x0C) to a child.
    ///
    /// Mirrors [`Self::send_rejoin_response`] delivery: a sleepy child's
    /// response is queued indirectly and armed with MAC Frame Pending so it is
    /// retrieved on the child's next Data Request without bypassing ACK/Frame
    /// Pending semantics; an rx-on child is sent the response directly.
    async fn send_end_device_timeout_response(
        &mut self,
        child: ShortAddress,
        child_ieee: IeeeAddress,
        status: u8,
        parent_info: u8,
        rx_on_when_idle: bool,
    ) -> Result<(), NwkStatus> {
        if !self.can_route() || !is_unicast_address(child) {
            return Err(NwkStatus::InvalidRequest);
        }

        let header =
            self.one_hop_command_header(child, Some(child_ieee), self.nib.security_enabled);
        let sequence = header.seq_number;
        let command = [NwkCommandId::EdTimeoutResponse as u8, status, parent_info];
        let mut frame = [0u8; MAX_NWK_FRAME];
        let frame_len = self.build_nwk_frame(&header, &command, &mut frame)?;

        if !rx_on_when_idle {
            // The response is keyed on the child's own short address so its
            // next poll retrieves it, exactly like the Rejoin Response path.
            self.queue_indirect(child, &frame[..frame_len], IndirectFrameKind::Data)?;
            return Ok(());
        }

        self.mac
            .mcps_data(McpsDataRequest {
                src_addr_mode: AddressMode::Short,
                dst_address: MacAddress::Short(self.nib.pan_id, child),
                payload: &frame[..frame_len],
                msdu_handle: sequence,
                tx_options: TxOptions {
                    ack_tx: true,
                    ..Default::default()
                },
            })
            .await
            .map_err(|_| NwkStatus::RouteError)?;
        Ok(())
    }

    /// Decide what to do with a unicast that currently has no next hop.
    ///
    /// Routing devices start an AODV route discovery so a retry (APS
    /// retransmission or the next report) can succeed, and report
    /// [`NwkStatus::RouteDiscoveryFailed`] for this attempt — the frame is not
    /// buffered, so the request still fails rather than silently succeeding.
    /// End devices and non-routing builds keep the original error.
    #[cfg(feature = "router")]
    async fn handle_unroutable_destination(
        &mut self,
        dst_addr: ShortAddress,
        discover_route: bool,
        status: NwkStatus,
    ) -> Result<NldeDataConfirm, NwkStatus> {
        if !discover_route || !is_unicast_address(dst_addr) || !self.can_route() {
            log::warn!("[NWK] No route to 0x{:04X}: {:?}", dst_addr.0, status);
            return Err(status);
        }

        if self.routing.has_active_discovery(dst_addr) {
            log::debug!(
                "[NWK] Route discovery already underway for 0x{:04X}",
                dst_addr.0
            );
            return Err(NwkStatus::RouteDiscoveryFailed);
        }

        match self.discover_route(dst_addr).await {
            Ok(request_id) => {
                log::info!(
                    "[NWK] No route to 0x{:04X}; started discovery (id={})",
                    dst_addr.0,
                    request_id
                );
            }
            Err(e) => {
                log::warn!(
                    "[NWK] Route discovery for 0x{:04X} could not be started: {:?}",
                    dst_addr.0,
                    e
                );
            }
        }
        Err(NwkStatus::RouteDiscoveryFailed)
    }
}

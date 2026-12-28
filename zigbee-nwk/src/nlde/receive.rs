//! Incoming NWK frames: parsing, replay admission and commit, NWK-lifecycle
//! persistence hand-offs, authentication, and local delivery.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Process incoming MAC data indication as a NWK frame.
    ///
    /// Parses the NWK header, authenticates the frame, and then either:
    /// - Delivers to the upper layer (if destined for us)
    /// - Handles it internally (NWK commands, optionally recording a
    ///   lifecycle outcome for
    ///   [`take_command_outcome`](crate::NwkLayer::take_command_outcome))
    /// - Relays the frame when we are a joined routing device: unicasts, NWK
    ///   Data broadcasts, and the R22 broadcast-command set that is relayed
    ///   unchanged (`NetworkStatus`, `NetworkReport`, and `NetworkUpdate`).
    ///   Commands with hop-specific semantics remain owned by their handlers.
    ///
    /// The pending command outcome is cleared on entry and set only by the
    /// frame being processed, so a stale outcome can never be observed after a
    /// later, unrelated frame.
    ///
    /// A secured frame is decrypted and MIC-checked *before* it is recorded in
    /// the broadcast transaction record, before any routing command takes
    /// effect and before it is relayed, and its incoming frame counter is
    /// committed exactly once. A broadcast that is both rebroadcast and
    /// delivered locally is therefore authenticated a single time.
    ///
    /// Two admission checks run ahead of all of that, on the header alone:
    /// a frame whose type is neither Data nor Command (Inter-PAN, reserved)
    /// is dropped, and on a secured network so is every unsecured NWK frame.
    /// None of them can reach the BTR, the relay path, a command handler or
    /// APS. The exceptions are a router-local unsecured Rejoin Request and,
    /// before any network key is active, a unicast APS command frame (the
    /// pre-key Transport-Key).
    pub async fn process_incoming_nwk_frame<'a>(
        &mut self,
        mac_payload: &'a [u8],
        lqi: u8,
    ) -> Option<NwkIndication<'a>> {
        let mut volatile_commit = |_| true;
        self.process_incoming_nwk_frame_from_with_replay_commit(
            mac_payload,
            lqi,
            None,
            &mut volatile_commit,
        )
        .await
    }

    /// Process an incoming NWK frame, naming the MAC device it arrived from.
    ///
    /// Identical to [`process_incoming_nwk_frame`](Self::process_incoming_nwk_frame)
    /// except that `prev_hop` carries the short address of the *immediate*
    /// transmitter (`McpsDataIndication::src_address`). Routing state is
    /// hop-by-hop: a Route Request keeps the originator in its NWK header all
    /// the way across the mesh, so the only address that may be installed as a
    /// next hop is the neighbour the frame was actually received from. A
    /// caller that cannot name it passes `None`, and the NWK source address is
    /// used instead — correct for a single-hop frame, and the behaviour of the
    /// two-argument entry point.
    pub async fn process_incoming_nwk_frame_from<'a>(
        &mut self,
        mac_payload: &'a [u8],
        lqi: u8,
        prev_hop: Option<ShortAddress>,
    ) -> Option<NwkIndication<'a>> {
        let mut volatile_commit = |_| true;
        self.process_incoming_nwk_frame_from_with_replay_commit(
            mac_payload,
            lqi,
            prev_hop,
            &mut volatile_commit,
        )
        .await
    }

    /// Enable lifecycle replay deferral for the next receive operation.
    /// Disabling deferral cannot bypass an uncheckpointed key activation.
    pub fn set_lifecycle_persistence_enabled(&mut self, enabled: bool) {
        self.lifecycle_persistence_enabled = enabled;
        if !enabled {
            self.pending_lifecycle_replay = None;
            self.pending_lifecycle_btr = None;
            #[cfg(feature = "router")]
            {
                self.pending_lifecycle_relay = None;
            }
        }
    }

    /// Verified replay floor waiting for its owning journal.
    ///
    /// Activated local data is exposed as `SecurityState` so an upper-layer
    /// ordinary-data fast path cannot commit replay before the key snapshot.
    /// Internally it remains reclassifiable (e.g. a child Parent Announce).
    pub const fn pending_lifecycle_replay(
        &self,
    ) -> Option<(crate::security::NwkReplayCounter, NwkLifecyclePersistence)> {
        match self.pending_lifecycle_replay {
            Some((replay, NwkLifecyclePersistence::LocalData))
                if self.security.activation_pending =>
            {
                Some((replay, NwkLifecyclePersistence::SecurityState))
            }
            pending => pending,
        }
    }

    /// Reclassify a deferred local data frame after upper-layer dispatch.
    pub fn classify_pending_lifecycle_replay(&mut self, kind: NwkLifecyclePersistence) {
        if let Some((replay, pending_kind)) = self.pending_lifecycle_replay
            && pending_kind == NwkLifecyclePersistence::LocalData
        {
            self.pending_lifecycle_replay = Some((replay, kind));
        }
    }

    /// Complete after the security snapshot, owning journal and durable replay
    /// floor have been committed, in that order. Only then release relays.
    pub async fn complete_lifecycle_persistence(&mut self) {
        if let Some((replay, _)) = self.pending_lifecycle_replay.take() {
            // Admission reserved this domain's slot; a failure is logged.
            let _ = self.commit_replay_floor(replay, None);
            self.security.activation_pending = false;
        }
        if let Some((source, sequence)) = self.pending_lifecycle_btr.take() {
            let _ = self.btr.record(source, sequence);
        }
        #[cfg(feature = "router")]
        {
            if let Some(relay) = self.pending_lifecycle_relay.take() {
                let result = if is_nwk_broadcast(relay.header.dst_addr) {
                    self.relay_broadcast(
                        &relay.header,
                        relay.payload.as_slice(),
                        relay.previous_hop,
                    )
                } else if relay.header.frame_control.frame_type == NwkFrameType::Command as u8
                    && relay.payload.first() == Some(&(NwkCommandId::RouteRecord as u8))
                {
                    self.relay_route_record(&relay.header, relay.payload.as_slice())
                        .await
                } else {
                    self.relay_frame(&relay.header, relay.payload.as_slice(), relay.previous_hop)
                        .await
                };
                if let Err(error) = result {
                    log::warn!(
                        "[NWK] Deferred relay from 0x{:04X} failed: {:?}",
                        relay.header.src_addr.0,
                        error
                    );
                }
            }
        }
        self.lifecycle_persistence_enabled = false;
    }

    /// Abandon an uncommitted replay floor after journal failure.
    ///
    /// An activated key stays transmit-gated: retry with persistence enabled
    /// and complete its snapshot/replay transaction, or restore the security
    /// context. Aborting never rolls back the active key or consumes a floor.
    pub fn abort_lifecycle_persistence(&mut self) {
        self.pending_lifecycle_replay = None;
        self.pending_lifecycle_btr = None;
        #[cfg(feature = "router")]
        {
            self.pending_lifecycle_relay = None;
        }
        self.lifecycle_persistence_enabled = false;
    }

    fn commit_incoming_replay(
        &mut self,
        replay: crate::security::NwkReplayCounter,
        replay_commit: &mut dyn FnMut(crate::security::NwkReplayCounter) -> bool,
    ) -> bool {
        if !replay_commit(replay) {
            log::error!("[NWK] Replay-counter commit hook refused the frame");
            return false;
        }
        self.commit_replay_floor(replay, None)
    }

    /// Record a verified incoming counter in the RAM-only replay authority.
    ///
    /// Admission already reserved room for a new domain, so this only fails
    /// if that invariant was broken; the floor is then reported and the frame
    /// refused rather than silently accepted without a floor.
    ///
    /// `rejoin_parent` names the new parent while a secure rejoin response is
    /// verified; otherwise an end device protects its current parent.
    pub(crate) fn commit_replay_floor(
        &mut self,
        replay: crate::security::NwkReplayCounter,
        rejoin_parent: Option<&IeeeAddress>,
    ) -> bool {
        #[cfg(feature = "router")]
        let recorded = {
            let _ = rejoin_parent;
            let neighbors = &self.neighbors;
            self.security.commit_frame_counter_for_key_protecting(
                &replay.source,
                replay.key_sequence,
                replay.counter,
                |source| replay_protected(neighbors, source),
            )
        };
        #[cfg(not(feature = "router"))]
        let recorded = {
            let parent = rejoin_parent
                .copied()
                .or_else(|| self.neighbors.parent().map(|entry| entry.ieee_address));
            self.security.commit_frame_counter_for_key_with_parent(
                &replay.source,
                replay.key_sequence,
                replay.counter,
                parent.as_ref(),
            )
        };
        if !recorded {
            self.rx_security_stats.replay_table_full =
                self.rx_security_stats.replay_table_full.wrapping_add(1);
            log::error!("[NWK] Replay floor could not be recorded");
        }
        recorded
    }

    /// Admission check for an incoming NWK frame counter, before MIC
    /// verification.
    ///
    /// A router may evict only stale floors of sources other than its parent
    /// and children, and outside a rejoin also keeps room for the parent and
    /// children that have no floor yet (a rejoin admits its new parent
    /// without that reservation). An end device keeps one slot for its
    /// parent — `rejoin_parent` during a secure rejoin, else the current
    /// parent — which may also replace the oldest other floor of a full
    /// table; other new sources need a free slot beyond that reservation.
    pub(crate) fn incoming_replay_admission(
        &self,
        source: &IeeeAddress,
        key_sequence: u8,
        counter: u32,
        rejoin_parent: Option<&IeeeAddress>,
    ) -> crate::security::ReplayAdmission {
        #[cfg(feature = "router")]
        {
            self.security.check_frame_counter_reserving(
                source,
                key_sequence,
                counter,
                || {
                    if rejoin_parent.is_none() {
                        self.replay_slots_reserved_for(source, key_sequence)
                    } else {
                        0
                    }
                },
                |protected| replay_protected(&self.neighbors, protected),
            )
        }
        #[cfg(not(feature = "router"))]
        {
            let parent =
                rejoin_parent.or_else(|| self.neighbors.parent().map(|entry| &entry.ieee_address));
            self.security
                .replay_admission(source, key_sequence, counter, parent)
        }
    }

    /// Replay-table slots a new domain from `source` must leave free.
    ///
    /// Floors of the parent and children (the links this device exists to
    /// serve) are never evicted, and they are protected by reservation too: a
    /// source that is neither may not take the slots still needed by a parent
    /// or child that has no floor under `key_sequence` yet.
    #[cfg(feature = "router")]
    fn replay_slots_reserved_for(&self, source: &IeeeAddress, key_sequence: u8) -> usize {
        if replay_protected(&self.neighbors, source) {
            return 0;
        }
        self.neighbors
            .iter()
            .filter(|entry| {
                is_replay_protected_neighbor(entry)
                    && !self
                        .security
                        .has_frame_counter_for_key(&entry.ieee_address, key_sequence)
            })
            .count()
    }

    fn defer_incoming_replay(
        &mut self,
        replay: crate::security::NwkReplayCounter,
        kind: NwkLifecyclePersistence,
    ) {
        self.pending_lifecycle_replay = Some((replay, kind));
    }

    /// Process one NWK frame with durable incoming replay ordering.
    ///
    /// Lifecycle mutations (including newer-key activation) defer their floor
    /// and relay until `complete_lifecycle_persistence`; other secured frames
    /// commit through the hook before relay, handling or local delivery.
    ///
    /// The commit hook is *type-erased*: this is the largest function in the
    /// receive path, and a generic parameter gives every distinct caller
    /// closure its own full copy of it (plus its own `aps_decrypt_incoming`).
    /// Receiving a frame is not latency-critical at the granularity of one
    /// indirect call per verified counter.
    pub async fn process_incoming_nwk_frame_from_with_replay_commit<'a>(
        &mut self,
        mac_payload: &'a [u8],
        lqi: u8,
        prev_hop: Option<ShortAddress>,
        replay_commit: &mut dyn FnMut(crate::security::NwkReplayCounter) -> bool,
    ) -> Option<NwkIndication<'a>> {
        if self.pending_lifecycle_replay.is_some() {
            log::error!("[NWK] Dropping frame while a lifecycle commit is pending");
            return None;
        }
        if self.security.activation_pending && !self.lifecycle_persistence_enabled {
            log::error!("[NWK] Key activation requires lifecycle persistence");
            return None;
        }
        // A command outcome describes exactly one frame. Clearing it before
        // any early return keeps an outcome from an earlier Leave from being
        // picked up after some later frame that reported nothing. The same
        // holds for the frame's authentication status, which the layers above
        // read while this frame is being delivered.
        self.pending_command_outcome = None;
        self.rx_authenticated = false;
        #[cfg(feature = "router")]
        {
            self.rx_relayed = None;
        }

        // Parse NWK header
        let (header, consumed) = NwkHeader::parse(mac_payload)?;

        let dst = header.dst_addr;
        let src = header.src_addr;

        // Never accept or relay a frame we originated: a neighbour's
        // rebroadcast of our own broadcast would otherwise be delivered to the
        // upper layer and rebroadcast again by us.
        //
        // A frame that carries our short address but somebody else's identity
        // is not ours at all: it is the R22 §3.6.1.9.2 evidence of an address
        // conflict on `nwkNetworkAddress`, checked here — the only point where
        // such a frame is still in hand — before the frame is dropped.
        if src == self.nib.network_address {
            if let Some((outcome, replay)) =
                self.detect_self_addressed_conflict(&header, mac_payload, consumed)
            {
                if let Some(replay) = replay {
                    if self.lifecycle_persistence_enabled {
                        self.activate_received_network_key(replay.key_sequence);
                        self.defer_incoming_replay(replay, NwkLifecyclePersistence::SecurityState);
                    } else if !self.commit_incoming_replay(replay, replay_commit) {
                        return None;
                    } else {
                        self.activate_received_network_key(replay.key_sequence);
                    }
                }
                self.record_command_outcome(outcome);
            } else {
                // A neighbour relaying our own broadcast is its passive
                // acknowledgement (R22 §3.6.5).
                #[cfg(feature = "router")]
                if is_nwk_broadcast(dst)
                    && let Some(hop) = prev_hop
                {
                    self.note_broadcast_relay(src, header.seq_number, hop);
                }
            }
            log::debug!(
                "[NWK] Dropping self-originated frame seq={}",
                header.seq_number
            );
            return None;
        }

        let frame_type = header.frame_control.frame_type;
        let is_command = frame_type == NwkFrameType::Command as u8;
        let is_data = frame_type == NwkFrameType::Data as u8;
        let secured = header.frame_control.security;

        // ── Frame type admission ──
        // Only NWK Data and NWK Command frames exist on this network. An
        // Inter-PAN or reserved frame type may still parse as a complete NWK
        // header, so it has to be refused *here* — before the BTR records it,
        // before it is relayed or rebroadcast on our behalf and before any
        // command dispatch — rather than at the local-delivery gate below,
        // which a frame addressed elsewhere never reaches.
        //
        // NWK multicast (R22 §3.6.6) is not supported: this stack runs with
        // nwkUseMulticast = FALSE and delivers APS group traffic as NWK
        // broadcasts. The destination of a multicast frame is a *group ID*,
        // never a device, so it must not be delivered as a unicast to a
        // device whose short address happens to match, nor relayed as a
        // unicast toward that "address" (or the parent): without member-mode
        // support the frame is dropped.
        if (!is_data && !is_command) || header.frame_control.multicast {
            log::debug!(
                "[NWK] Dropping unsupported NWK frame (type {}, multicast {}) from 0x{:04X}",
                frame_type,
                header.frame_control.multicast,
                src.0
            );
            return None;
        }

        let is_broadcast = is_nwk_broadcast(dst);

        // ── Undefined destination addresses ──
        // `0xFFF8..=0xFFFA` are reserved and `0xFFFE` is unassigned: they name
        // neither a device nor a broadcast group, so such a frame can be
        // neither delivered nor routed. It is dropped here — before the
        // broadcast transaction record, before the MAC-broadcast relay and
        // before the unicast relay — rather than being treated as a broadcast
        // because its value happens to sit above 0xFFF7.
        if !is_broadcast && !is_unicast_address(dst) {
            log::debug!(
                "[NWK] Dropping frame for undefined destination 0x{:04X} from 0x{:04X}",
                dst.0,
                src.0,
            );
            return None;
        }

        // ── Unsecured traffic on a secured network ──
        // Once the network key is in use every NWK command and every NWK
        // broadcast is NWK-encrypted, so an unsecured one is forged by
        // construction. Drop it before it can poison the BTR (which would
        // suppress the genuine secured broadcast carrying the same
        // source/sequence pair), before it is rebroadcast on our behalf — the
        // rebroadcast would be re-secured with *our* key material, laundering
        // an attacker's frame into the network and burning a durable outgoing
        // frame counter — and before it is acted upon.
        //
        // Unsecured NWK *data* is dropped too, unicast included: once a device
        // holds the network key, APS security does not stand in for NWK
        // security (R22 §4.3.1.2), so an unsecured unicast must not
        // reach ZDO/ZCL, advance an APS replay floor or be relayed. The only
        // unsecured data a device with NWK security enabled may still accept
        // is, before any network key is active, a unicast APS command (the
        // pre-key Transport-Key), whose per-command policy APS enforces. The
        // Trust Center rejoin clears the NWK key material and NWK security
        // before it waits for its Transport-Key, so that path never reaches
        // this gate with security enabled.
        let unsecured_pre_key_aps_command = is_data
            && !is_broadcast
            && self.security.active_key().is_none()
            && mac_payload
                .get(consumed)
                .is_some_and(|aps_fc| aps_fc & 0x03 == 0x01);
        #[cfg(feature = "router")]
        let unsecured_local_rejoin = !secured
            && is_command
            && !is_broadcast
            && dst == self.nib.network_address
            && self.can_route()
            && header.radius == 1
            && header.src_ieee.is_some()
            && header
                .dst_ieee
                .is_none_or(|address| address == self.nib.ieee_address)
            && mac_payload.get(consumed) == Some(&(NwkCommandId::RejoinRequest as u8));
        #[cfg(not(feature = "router"))]
        let unsecured_local_rejoin = false;
        if !secured
            && self.nib.security_enabled
            && !unsecured_local_rejoin
            && !unsecured_pre_key_aps_command
        {
            log::warn!(
                "[NWK] Dropping unsecured NWK {} from 0x{:04X}",
                if is_command { "command" } else { "data" },
                src.0
            );
            return None;
        }
        if !secured
            && self.nib.security_enabled
            && self.child_is_unauthenticated(src)
            && !unsecured_local_rejoin
        {
            log::warn!(
                "[NWK] Dropping unsecured traffic from provisional child 0x{:04X}",
                src.0
            );
            return None;
        }

        let is_for_us = if is_broadcast {
            self.broadcast_is_for_us(dst)
        } else {
            dst == self.nib.network_address
        };
        #[cfg(feature = "router")]
        let can_route = self.can_route();
        // Forwarding is bounded by the radius. Deciding this from the header
        // alone costs nothing and keeps sleepy devices from spending energy on
        // CCM* for a frame they would drop either way.
        #[cfg(feature = "router")]
        let may_forward = can_route && header.radius > 1;
        // A broadcast may need relaying even when its destination class is not
        // locally addressed to this router (for example 0xFFFB). The command
        // byte of a secured frame is ciphertext here, so authenticate first
        // and apply the exact R22 command classification below.
        #[cfg(feature = "router")]
        let may_relay = may_forward;
        #[cfg(feature = "router")]
        if !is_for_us && !may_relay {
            return None;
        }
        #[cfg(not(feature = "router"))]
        if !is_for_us {
            return None;
        }

        // ── Authentication first ──
        // The NWK header is CCM* additional authenticated data. Nothing may
        // record, mutate, relay or act on a secured frame before its MIC has
        // been verified, and the relay path below re-secures the frame with
        // our own key material rather than replaying the original ciphertext.
        let (payload, authenticated_replay) = if secured {
            let authenticated = self.authenticate_incoming(mac_payload, consumed, src)?;
            (
                NwkPayload::Decrypted {
                    payload: authenticated.payload,
                    security_source: authenticated.security_source,
                },
                Some(authenticated.replay),
            )
        } else {
            (NwkPayload::Plain(&mac_payload[consumed..]), None)
        };
        // A network without NWK security has no stronger evidence to offer, so
        // its plaintext headers are all the identity there is.
        self.rx_authenticated = !self.nib.security_enabled || payload.security_source().is_some();

        // ── R22 §3.6.1.9.2 address conflict detection ──
        // Runs on the authenticated frame only (see above) and records what it
        // finds as a command outcome for the runtime: resolving a conflict is
        // asynchronous work. Kept in one out-of-line helper so the receive
        // future itself does not grow.
        let conflict_outcome = self.detect_frame_address_conflict(
            &header,
            is_for_us && !is_broadcast,
            prev_hop.unwrap_or(src) == src,
            payload.security_source(),
        );

        // Two commands are not handled by the generic broadcast and relay
        // paths, so their identity is needed before either runs. The payload
        // is the authenticated plaintext, so this reads a command byte that
        // has already been proven to come from a holder of the network key.
        #[cfg(feature = "router")]
        let command_id = if is_command {
            payload.as_slice().first().copied()
        } else {
            None
        };
        #[cfg(feature = "router")]
        let is_route_request = command_id == Some(NwkCommandId::RouteRequest as u8);
        #[cfg(feature = "router")]
        let is_route_record = command_id == Some(NwkCommandId::RouteRecord as u8);
        #[cfg(feature = "router")]
        let is_rejoin_request = command_id == Some(NwkCommandId::RejoinRequest as u8);
        // The answer to a rejoin of a device that comes with the address of a
        // child gives it another one; the child keeps its own. There is one
        // outcome per frame, and that is the rejoin.
        #[cfg(feature = "router")]
        let conflict_outcome = conflict_outcome.filter(|outcome| {
            !(is_rejoin_request
                && is_for_us
                && matches!(outcome, NwkCommandOutcome::ChildAddressConflict { .. }))
        });
        #[cfg(feature = "router")]
        let relayable_broadcast = is_data || self.broadcast_command_is_relayable(src, command_id);

        // R22 §3.6.1.5 / §3.6.3.1: every authenticated frame refreshes the
        // transmitting neighbour's LQI average and incoming link cost; a
        // router heard for the first time becomes a neighbour.
        #[cfg(feature = "router")]
        if self.rx_authenticated {
            self.observe_transmitting_neighbor(
                &header,
                prev_hop.unwrap_or(src),
                lqi,
                payload.security_source(),
                command_id,
            );
        }

        // R22 §3.6.5: the BTT exists so a broadcast is processed and relayed
        // once. A secured radius-1 broadcast heard straight from its
        // originator (Link Status, one-hop announcements) is relayed by
        // nobody, and its only possible duplicate — a verbatim retransmission
        // — repeats the NWK frame counter that the replay check above already
        // rejects. Recording it anyway costs one entry per router neighbour
        // per nwkLinkStatusPeriod, which fills the table in a dense mesh and
        // then drops real multi-hop broadcasts. A radius-1 copy relayed by
        // another router carries that router's counter and is still recorded.
        #[cfg(feature = "router")]
        let records_broadcast = is_broadcast
            && can_route
            && !is_route_request
            && !(authenticated_replay.is_some()
                && header.radius <= 1
                && prev_hop.unwrap_or(src) == src);

        // Check a broadcast transaction before staging its replay. Recording
        // is delayed until the replay floor is durable, otherwise a failed
        // journal write would make the legitimate retransmission look like a
        // duplicate in this boot.
        #[cfg(feature = "router")]
        if is_broadcast && can_route && !is_route_request {
            if self.btr.is_duplicate(src, header.seq_number) {
                // A neighbour's copy of a broadcast we already handled is its
                // passive acknowledgement of our relay (R22 §3.6.5).
                self.note_broadcast_relay(src, header.seq_number, prev_hop.unwrap_or(src));
                log::debug!(
                    "[NWK] BTR dup: src=0x{:04X} seq={}",
                    src.0,
                    header.seq_number
                );
                return None;
            }
            if records_broadcast && self.btr.is_full() {
                // R22 §3.6.5: without room to record the transaction the new
                // broadcast is dropped; live entries are never evicted, or a
                // still-circulating broadcast would be accepted again.
                log::warn!(
                    "[NWK] Broadcast transaction table full — dropping src=0x{:04X} seq={}",
                    src.0,
                    header.seq_number
                );
                return None;
            }
        }

        // BTR admission has succeeded. Adoption must precede classification so
        // even an otherwise ordinary command or non-local relay acquires the
        // security-snapshot barrier. Authentication alone never commits replay.
        if self.lifecycle_persistence_enabled
            && let Some(replay) = authenticated_replay
        {
            self.activate_received_network_key(replay.key_sequence);
        }
        let new_address = authenticated_replay
            .filter(|_| is_for_us && is_command)
            .and_then(|replay| {
                let hop = prev_hop.unwrap_or(src);
                self.new_address_from_parent(&header, hop, replay, payload.as_slice())
            });
        let lifecycle_kind = if self.lifecycle_persistence_enabled {
            conflict_outcome
                .as_ref()
                .map(|outcome| match outcome {
                    #[cfg(feature = "router")]
                    NwkCommandOutcome::ChildAddressConflict { .. }
                    | NwkCommandOutcome::DeviceLeft { .. } => NwkLifecyclePersistence::ChildState,
                    _ => NwkLifecyclePersistence::SecurityState,
                })
                .or_else(|| {
                    (is_for_us && is_command)
                        .then(|| self.classify_lifecycle_command(&header, payload.as_slice()))
                        .flatten()
                })
                .or_else(|| new_address.map(|_| NwkLifecyclePersistence::SecurityState))
                .or_else(|| (is_for_us && is_data).then_some(NwkLifecyclePersistence::LocalData))
                .or_else(|| {
                    self.security
                        .activation_pending
                        .then_some(NwkLifecyclePersistence::SecurityState)
                })
        } else {
            None
        };

        if let Some(replay) = authenticated_replay {
            if let Some(kind) = lifecycle_kind {
                self.defer_incoming_replay(replay, kind);
                #[cfg(feature = "router")]
                if records_broadcast {
                    self.pending_lifecycle_btr = Some((src, header.seq_number));
                }
                #[cfg(feature = "router")]
                if may_forward
                    && ((is_broadcast && relayable_broadcast)
                        || (!is_broadcast && !is_for_us && !is_rejoin_request))
                {
                    let mut relay_payload = heapless::Vec::new();
                    if relay_payload.extend_from_slice(payload.as_slice()).is_ok() {
                        self.pending_lifecycle_relay = Some(PendingLifecycleRelay {
                            header: header.clone(),
                            payload: relay_payload,
                            previous_hop: prev_hop.unwrap_or(src),
                        });
                    }
                }
            } else if !self.commit_incoming_replay(replay, replay_commit) {
                return None;
            } else {
                self.activate_received_network_key(replay.key_sequence);
            }
        }

        #[cfg(feature = "router")]
        if records_broadcast && lifecycle_kind.is_none() {
            let _ = self.btr.record(src, header.seq_number);
        }

        if let Some(outcome) = conflict_outcome {
            self.record_command_outcome(outcome);
            if is_data {
                return None;
            }
        }

        #[cfg(feature = "router")]
        {
            if let Some(security_source) = payload.security_source()
                && !is_rejoin_request
                && self.find_ieee_by_short(src) == Some(security_source)
                && self.authorize_child(src)
            {
                log::info!(
                    "[NWK] Child 0x{:04X} proved possession of the network key",
                    src.0
                );
            }
        }
        if self.nib.parent_link_provisional
            && src == self.nib.parent_address
            && prev_hop.unwrap_or(src) == src
            && let Some(security_source) = payload.security_source()
        {
            let known_parent = self.find_ieee_by_short(src);
            if known_parent.is_none_or(|known| known == security_source) {
                if known_parent.is_none() {
                    self.update_neighbor_address(src, security_source);
                }
                self.nib.parent_link_provisional = false;
                log::info!(
                    "[NWK] Parent 0x{:04X} proved possession of the active network key",
                    src.0
                );
            }
        }
        // R22 secured-traffic keepalive: an authenticated frame from an
        // attached end-device child refreshes its End Device Timeout deadline.
        // Runs after `authorize_child` so a frame that both authenticates and
        // keeps alive is credited once, and before the relay branch so a
        // child's data relayed on to the coordinator still counts.
        #[cfg(feature = "router")]
        if let Some(security_source) = payload.security_source() {
            self.refresh_child_keepalive_secured(src, security_source, header.seq_number);
            self.note_relayed_source(&header, is_data, is_broadcast, security_source);
        }

        // ── Broadcast deduplication (BTR) ──
        //
        // Route Requests are deliberately exempt. Every copy of one discovery
        // carries the *originator's* source address and sequence number by
        // design, so the transaction record cannot tell an alternate path from
        // a duplicate: it would drop the copy that arrived over a cheaper route
        // before `handle_route_request` ever compared its cost, and a route
        // discovery would only ever learn the path that happened to arrive
        // first. `RreqRecordTable` owns this decision: it admits better paths
        // and equal-cost copies from another neighbor, but suppresses repeated
        // MAC transmissions from the same neighbor.
        // ── Broadcast relay (routers/coordinators rebroadcast) ──
        //
        // NWK Data broadcasts and the R22 relayable command set are propagated
        // unchanged. Other commands have hop-specific semantics: a Route
        // Request must be rebuilt by `handle_route_request` with our path cost,
        // a Route Reply travels hop by hop, and Link Status is link-local.
        // Local dispatch remains independent of this relay decision.
        #[cfg(feature = "router")]
        if is_broadcast
            && may_forward
            && relayable_broadcast
            && !(authenticated_replay.is_some() && lifecycle_kind.is_some())
        {
            let rebroadcast =
                self.relay_broadcast(&header, payload.as_slice(), prev_hop.unwrap_or(src));
            if let Err(e) = rebroadcast {
                log::warn!(
                    "[NWK] Rebroadcast of frame from 0x{:04X} failed: {:?}",
                    src.0,
                    e
                );
            }
        }

        #[cfg(feature = "router")]
        if !is_for_us {
            // Rejoin Requests are one-hop parent-selection commands and are
            // never routed beyond the prospective parent.
            if is_rejoin_request {
                return None;
            }
            // Not for us — relay unicast if we are a routing device. A
            // broadcast has already been rebroadcast above and must not be
            // sent a second time through the unicast relay.
            if !is_broadcast
                && may_forward
                && !(authenticated_replay.is_some() && lifecycle_kind.is_some())
            {
                // A Route Record is the one command that must not be carried
                // on unchanged: it exists to record the path it travels, so
                // this router appends itself to it (and re-secures it) instead
                // of relaying the originator's list verbatim.
                let relayed = if is_route_record {
                    self.relay_route_record(&header, payload.as_slice()).await
                } else {
                    self.relay_frame(
                        &header,
                        payload.as_slice(),
                        prev_hop.unwrap_or(header.src_addr),
                    )
                    .await
                };
                if let Err(e) = relayed {
                    log::debug!("[NWK] Relay to 0x{:04X} failed: {:?}", header.dst_addr.0, e);
                }
            }
            return None;
        }

        // NWK command frames are handled internally, not passed to APS. A
        // command never produces an NLDE-DATA indication; a lifecycle outcome
        // is parked for the caller to collect with `take_command_outcome`.
        if is_command {
            if let Some(address) = new_address {
                self.record_command_outcome(NwkCommandOutcome::NewAddress { address });
                return None;
            }
            // Hop-by-hop routing state is installed against the neighbour the
            // frame was received from, not against the NWK source, which for a
            // propagated Route Request is still the original originator many
            // hops away. Without a MAC source the frame can only have come
            // from its NWK source.
            let previous_hop = prev_hop
                .filter(|hop| is_unicast_address(*hop) && *hop != self.nib.network_address)
                .unwrap_or(src);
            if let Some(outcome) = self.dispatch_nwk_command(
                &header,
                previous_hop,
                lqi,
                secured,
                payload.security_source(),
                payload.as_slice(),
            ) {
                self.record_command_outcome(outcome);
            }
            return None;
        }

        match payload {
            NwkPayload::Plain(payload) => Some(NwkIndication::Borrowed(NldeDataIndication {
                dst_addr: dst,
                src_addr: src,
                payload,
                lqi,
                security_use: false,
                security_source: None,
                src_ieee: header.src_ieee,
            })),
            NwkPayload::Decrypted {
                payload,
                security_source,
            } => Some(NwkIndication::Owned(NldeDataIndicationOwned {
                dst_addr: dst,
                src_addr: src,
                payload,
                lqi,
                security_use: true,
                security_source: Some(security_source),
                src_ieee: header.src_ieee,
            })),
        }
    }

    /// Note whether another router sent an authenticated frame on for its NWK
    /// source, and give up an end-device child that uses that router now
    /// (R22 §3.6.2.3).
    ///
    /// The router is the one whose key material secured this hop. Broadcasts
    /// already recorded never get here (step 4). A sleepy child hands its
    /// broadcasts to its parent only; one whose receiver is on is heard by all
    /// routers around it, so its own copy may be the one that was missed: only
    /// its announcement counts ([`NwkLayer::note_announced_address`]). A Route
    /// Record has a sequence number of the router that made it, and the data
    /// frame it announces follows.
    #[cfg(feature = "router")]
    #[inline(never)]
    fn note_relayed_source(
        &mut self,
        header: &NwkHeader,
        is_data: bool,
        is_broadcast: bool,
        security_source: IeeeAddress,
    ) {
        let src = header.src_addr;
        if !is_data || self.find_ieee_by_short(src) == Some(security_source) {
            return;
        }
        self.rx_relayed = Some(header.seq_number);
        if self.neighbors.find_by_short(src).is_some_and(|entry| {
            !(is_broadcast && entry.rx_on_when_idle)
                && header
                    .src_ieee
                    .is_none_or(|ieee| ieee == entry.ieee_address)
        }) {
            self.release_moved_child(src, Some(header.seq_number));
        }
    }

    /// Verify and decrypt a secured incoming NWK frame.
    ///
    /// Returns the plaintext NWK payload, or `None` when the frame must be
    /// dropped. No key activation or replay commit occurs here: the caller
    /// first completes admission, then orders activation and replay against
    /// lifecycle persistence. A forged/replayed frame cannot reach that path.
    pub(super) fn authenticate_incoming(
        &mut self,
        mac_payload: &[u8],
        header_len: usize,
        src: ShortAddress,
    ) -> Option<AuthenticatedNwkPayload> {
        self.rx_security_stats.secured_frames =
            self.rx_security_stats.secured_frames.wrapping_add(1);

        let after_header = mac_payload.get(header_len..)?;
        // R22 §4.3.1.2 step 1: NWK frames are secured with the network key
        // (key identifier 1) and carry the extended nonce; anything else
        // (a link/transport key identifier, or a missing source address
        // the 14-byte auxiliary layout would otherwise misread) is rejected.
        let Some((sec_hdr, sec_consumed)) = crate::security::NwkSecurityHeader::parse(after_header)
            .filter(|(hdr, _)| hdr.uses_network_key_with_extended_nonce())
        else {
            self.rx_security_stats.security_header_parse_failures = self
                .rx_security_stats
                .security_header_parse_failures
                .wrapping_add(1);
            return None;
        };

        let Some(key) = self
            .security
            .key_by_seq(sec_hdr.key_seq_number)
            .map(|entry| entry.key)
        else {
            self.rx_security_stats.missing_keys =
                self.rx_security_stats.missing_keys.wrapping_add(1);
            return None;
        };

        log::debug!(
            "[NWK SEC] sc=0x{:02X} fc={} key_seq={}",
            sec_hdr.security_control,
            sec_hdr.frame_counter,
            sec_hdr.key_seq_number,
        );

        // Step 1: check the replay window WITHOUT committing. A new source
        // must also fit the non-evicting RAM replay table.
        match self.incoming_replay_admission(
            &sec_hdr.source_address,
            sec_hdr.key_seq_number,
            sec_hdr.frame_counter,
            None,
        ) {
            crate::security::ReplayAdmission::Fresh => {}
            crate::security::ReplayAdmission::Replay => {
                self.rx_security_stats.replay_rejections =
                    self.rx_security_stats.replay_rejections.wrapping_add(1);
                log::warn!("[NWK] Frame counter replay from 0x{:04X}", src.0);
                return None;
            }
            crate::security::ReplayAdmission::TableFull => {
                self.rx_security_stats.replay_table_full =
                    self.rx_security_stats.replay_table_full.wrapping_add(1);
                log::warn!(
                    "[NWK] Replay table full — refusing new source 0x{:04X}",
                    src.0
                );
                return None;
            }
        }

        // Step 2: rebuild the AAD (NWK header || auxiliary header) with the
        // ACTUAL security level (5), not the zero carried over the air.
        let aad_len = header_len + sec_consumed;
        if aad_len > MAX_NWK_AAD {
            // Truncating the AAD would silently fail every MIC check instead
            // of reporting that the header cannot be authenticated.
            log::warn!(
                "[NWK] NWK header too long to authenticate ({} bytes)",
                aad_len
            );
            self.rx_security_stats.security_header_parse_failures = self
                .rx_security_stats
                .security_header_parse_failures
                .wrapping_add(1);
            return None;
        }
        let mut aad_buf = [0u8; MAX_NWK_AAD];
        aad_buf[..aad_len].copy_from_slice(&mac_payload[..aad_len]);
        aad_buf[header_len] = (aad_buf[header_len] & !0x07) | 0x05;

        match self.security.decrypt_with(
            &mut self.mac,
            &aad_buf[..aad_len],
            &after_header[sec_consumed..],
            &key,
            &sec_hdr,
        ) {
            Some(plaintext) => {
                self.rx_security_stats.decrypt_successes =
                    self.rx_security_stats.decrypt_successes.wrapping_add(1);
                let replay = crate::security::NwkReplayCounter {
                    source: sec_hdr.source_address,
                    key_sequence: sec_hdr.key_seq_number,
                    key_fingerprint: zigbee_crypto::key_fingerprint(&key),
                    counter: sec_hdr.frame_counter,
                };
                log::debug!(
                    "[NWK] Decrypted frame from 0x{:04X} ({} bytes)",
                    src.0,
                    plaintext.len()
                );
                Some(AuthenticatedNwkPayload {
                    payload: plaintext,
                    security_source: sec_hdr.source_address,
                    replay,
                })
            }
            None => {
                self.rx_security_stats.decrypt_failures =
                    self.rx_security_stats.decrypt_failures.wrapping_add(1);
                log::warn!("[NWK] Decrypt/MIC failed from 0x{:04X}", src.0);
                // Do NOT commit the frame counter — the frame is forged.
                None
            }
        }
    }

    /// Whether a broadcast destination is addressed to this device.
    ///
    /// Zigbee PRO R22 §3.6.5 broadcast addresses:
    /// - `0xFFFF` — all devices
    /// - `0xFFFD` — all devices with receiver on when idle
    /// - `0xFFFC` — all routers and the coordinator
    /// - `0xFFFB` — low-power routers
    ///
    /// `0xFFFD` is accepted regardless of `rx_on_when_idle`: a frame that
    /// reached this device was either received with the radio on or handed
    /// over by the parent from its indirect queue, and sleepy sensors depend
    /// on seeing those ZDO broadcasts. `0xFFFB` and the reserved values are
    /// not claimed by this stack — they are still relayed by routers, but are
    /// not delivered locally.
    fn broadcast_is_for_us(&self, dst: ShortAddress) -> bool {
        match dst.0 {
            0xFFFF | 0xFFFD => true,
            0xFFFC => self.device_type != DeviceType::EndDevice,
            _ => false,
        }
    }

    /// Whether an authenticated broadcast NWK command is relayed unchanged.
    ///
    /// Route Request, Route Reply, Route Record and Link Status all have
    /// command-specific hop processing and are deliberately excluded. R22
    /// classifies Network Status, Network Report and Network Update as normal
    /// broadcast relays. A Network Update additionally keeps the same source
    /// authorization as local processing: only `nwkManagerAddr` may originate
    /// the network-wide transition.
    #[cfg(feature = "router")]
    fn broadcast_command_is_relayable(&self, src: ShortAddress, command_id: Option<u8>) -> bool {
        match command_id.and_then(NwkCommandId::from_u8) {
            Some(NwkCommandId::NetworkStatus | NwkCommandId::NetworkReport) => true,
            Some(NwkCommandId::NetworkUpdate) => src == self.nib.nwk_manager_addr,
            _ => false,
        }
    }
}

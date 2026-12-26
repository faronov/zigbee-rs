//! Broadcast relaying: the broadcast transaction table, jittered and
//! retransmitted rebroadcasts and passive acknowledgements.

use super::*;

impl<M: MacDriver> NwkLayer<M> {
    /// Relay a broadcast NWK frame via MAC broadcast with decremented radius.
    ///
    /// `payload` is the authenticated plaintext; a secured broadcast is
    /// re-secured with this device's own key material, exactly like a unicast
    /// relay, because the decremented radius is authenticated header data.
    ///
    /// R22 §3.6.5: the relay waits a random jitter of up to
    /// `nwkcMaxBroadcastJitter` first, so neighbours that heard the same copy
    /// do not collide, and is then tracked for passive acknowledgement —
    /// `previous_hop`, which transmitted it to us, already holds it.
    ///
    /// The frame is only scheduled: [`Self::service_broadcast_tx`] secures it
    /// and puts it on air once the jitter has elapsed, so the receive path
    /// never waits it out and keeps draining the radio in the meantime.
    #[cfg(feature = "router")]
    pub(super) fn relay_broadcast(
        &mut self,
        header: &NwkHeader,
        payload: &[u8],
        previous_hop: ShortAddress,
    ) -> Result<(), NwkStatus> {
        let new_radius = header.radius.saturating_sub(1);
        if new_radius == 0 {
            return Ok(());
        }
        if !self.broadcast_tx.can_schedule() {
            // Every entry is a broadcast still waiting for its own first
            // transmission.
            log::warn!(
                "[NWK] Broadcast schedule full ({} RREQ) — not relaying frame from 0x{:04X}",
                self.broadcast_tx.unsent_route_requests(),
                header.src_addr.0
            );
            return Err(NwkStatus::RouteError);
        }

        let mut relay_header = header.clone();
        relay_header.radius = new_radius;

        log::debug!(
            "[NWK] Relaying broadcast from 0x{:04X} (radius {} → {})",
            header.src_addr.0,
            header.radius,
            new_radius
        );

        let now = self.mac.monotonic_micros();
        let jitter = crate::routing::routing_random_sample(
            now ^ (u32::from(self.nib.network_address.0) << 16)
                ^ u32::from(header.src_addr.0)
                ^ (u32::from(header.seq_number) << 8),
        ) % crate::conflict::MAX_BROADCAST_JITTER_US;

        let retries_left = if new_radius > 1 {
            self.nib.max_broadcast_retries
        } else {
            0
        };
        let mut heard = crate::routing::HeardNeighbors::default();
        if let Some(slot) = self.neighbors.slot_of(previous_hop) {
            heard.insert(slot);
        }
        self.schedule_broadcast(
            crate::routing::PendingBroadcast {
                src: header.src_addr,
                seq: header.seq_number,
                frame: heapless::Vec::new(),
                retries_left,
                deadline_us: now.wrapping_add(jitter),
                sent: false,
                rreq: false,
                handle: 0,
                heard,
            },
            &relay_header,
            payload,
        )
    }

    /// Hold a broadcast in the transmission schedule; see
    /// [`crate::routing::BroadcastTxTable::schedule`]. `header` and `payload`
    /// are the frame as [`Self::build_nwk_frame`] takes it.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(crate) fn schedule_broadcast(
        &mut self,
        mut pending: crate::routing::PendingBroadcast,
        header: &NwkHeader,
        payload: &[u8],
    ) -> Result<(), NwkStatus> {
        let _ = pending.frame.resize_default(MAX_NWK_FRAME);
        let header_len = header.serialize(&mut pending.frame);
        pending.frame.truncate(header_len);
        if pending.frame.extend_from_slice(payload).is_err() {
            return Err(NwkStatus::FrameTooLong);
        }
        if self.broadcast_tx.schedule(pending) {
            Ok(())
        } else {
            Err(NwkStatus::RouteError)
        }
    }

    /// Keep a broadcast this router just put on air itself for passive
    /// acknowledgement and up to `nwkMaxBroadcastRetries` retransmissions
    /// (R22 §3.6.5).
    ///
    /// A frame sent with radius 1 is not relayed by anyone, so no
    /// acknowledgement can ever be heard for it and it is sent once.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(super) fn track_broadcast(&mut self, header: &NwkHeader, payload: &[u8]) {
        let heard = crate::routing::HeardNeighbors::default();
        if header.radius > 1
            && self.nib.max_broadcast_retries > 0
            && !self.all_router_neighbors_heard(&heard)
        {
            let deadline_us = self
                .mac
                .monotonic_micros()
                .wrapping_add(u32::from(self.nib.passive_ack_timeout) * 1_000);
            let _ = self.schedule_broadcast(
                crate::routing::PendingBroadcast {
                    src: header.src_addr,
                    seq: header.seq_number,
                    frame: heapless::Vec::new(),
                    retries_left: self.nib.max_broadcast_retries,
                    deadline_us,
                    sent: true,
                    rreq: false,
                    handle: 0,
                    heard,
                },
                header,
                payload,
            );
        }
    }

    /// Whether every rx-on-when-idle router neighbour is in `heard`. One that
    /// stopped sending Link Status is gone and not waited for.
    #[cfg(feature = "router")]
    fn all_router_neighbors_heard(&self, heard: &crate::routing::HeardNeighbors) -> bool {
        self.neighbors.slots().all(|(slot, n)| {
            !n.is_router()
                || n.relationship == crate::neighbor::Relationship::PreviousChild
                || n.link_status_age > crate::neighbor::ROUTER_AGE_LIMIT
                || heard.contains(slot)
        })
    }

    /// Record `by` relaying the broadcast (`src`, `seq`) as its passive
    /// acknowledgement (R22 §3.6.5).
    ///
    /// Once every router neighbour has been heard, a broadcast that has
    /// already made its mandatory first transmission owes no retransmission,
    /// so its schedule entry is released at once instead of at the end of the
    /// passive-acknowledgement window. A relay still waiting out its jitter
    /// keeps its entry, and Route Request forwards keep their fixed
    /// `nwkcRREQRetries` copies.
    #[cfg(feature = "router")]
    pub(super) fn note_broadcast_relay(&mut self, src: ShortAddress, seq: u8, by: ShortAddress) {
        let Some(slot) = self.neighbors.slot_of(by) else {
            return;
        };
        let entries = &mut self.broadcast_tx.entries;
        let Some(index) = entries.iter().position(|e| e.src == src && e.seq == seq) else {
            return;
        };
        let entry = &mut entries[index];
        entry.heard.insert(slot);
        if entry.sent
            && !entry.rreq
            && self.all_router_neighbors_heard(&self.broadcast_tx.entries[index].heard)
        {
            self.broadcast_tx.entries.swap_remove(index);
        }
    }

    /// Put due scheduled broadcasts on air (R22 §3.6.5, §3.6.3.5.2).
    ///
    /// * A relay whose jitter has elapsed is transmitted for the first time.
    /// * An ordinary broadcast whose passive-acknowledgement window closed
    ///   before every router neighbour was heard relaying it is retransmitted,
    ///   at most `nwkMaxBroadcastRetries` times, or once when
    ///   [`crate::routing::DENSE_PASSIVE_ACKS`] have been heard.
    /// * A forwarded Route Request is repeated `nwkcRREQRetries` times at
    ///   `nwkcRREQRetryInterval`, with the same MAC handle.
    ///
    /// Each copy is secured here, with the next frame counter.
    ///
    /// Called from [`NwkLayer::process_pending_routing`]; a transmission
    /// therefore happens at the first maintenance pass after its deadline,
    /// never before it, and the receive loop runs freely in between.
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(crate) async fn service_broadcast_tx(&mut self) {
        let mut index = 0;
        while index < self.broadcast_tx.entries.len() {
            let now = self.mac.monotonic_micros();
            let entry = &self.broadcast_tx.entries[index];
            if (now.wrapping_sub(entry.deadline_us) as i32) < 0 {
                index += 1;
                continue;
            }
            if entry.sent {
                if entry.retries_left == 0
                    || (!entry.rreq && self.all_router_neighbors_heard(&entry.heard))
                {
                    self.broadcast_tx.entries.swap_remove(index);
                    continue;
                }
                let entry = &mut self.broadcast_tx.entries[index];
                if !entry.rreq && entry.heard.count() >= crate::routing::DENSE_PASSIVE_ACKS {
                    entry.retries_left = 1;
                }
                entry.retries_left -= 1;
                log::debug!(
                    "[NWK] Retransmitting broadcast src=0x{:04X} seq={} ({} left)",
                    entry.src.0,
                    entry.seq,
                    entry.retries_left,
                );
            }
            let entry = &mut self.broadcast_tx.entries[index];
            // A Route Request keeps one MAC handle for all of its copies; an
            // ordinary broadcast takes a fresh one per transmission.
            if !(entry.rreq && entry.sent) {
                entry.handle = self.nib.next_seq();
            }
            entry.sent = true;
            let handle = entry.handle;
            let mut frame = [0u8; MAX_NWK_FRAME];
            match self.secure_scheduled(index, &mut frame) {
                Ok(len) => {
                    let request = self.hop_request(ShortAddress::BROADCAST, &frame[..len], handle);
                    if let Err(e) = self.mac.mcps_data(request).await {
                        log::warn!("[NWK] Scheduled broadcast transmission failed: {:?}", e);
                    }
                }
                Err(e) => log::warn!("[NWK] Scheduled broadcast not secured: {:?}", e),
            }
            let entry = &self.broadcast_tx.entries[index];
            if entry.retries_left == 0
                || (!entry.rreq && self.all_router_neighbors_heard(&entry.heard))
            {
                self.broadcast_tx.entries.swap_remove(index);
                continue;
            }
            let interval = if entry.rreq {
                crate::nwk_commands::RREQ_RETRY_INTERVAL_US
            } else {
                u32::from(self.nib.passive_ack_timeout) * 1_000
            };
            let deadline = self.mac.monotonic_micros().wrapping_add(interval);
            self.broadcast_tx.entries[index].deadline_us = deadline;
            index += 1;
        }
    }

    /// Build the next copy of a scheduled broadcast as it goes on air.
    #[cfg(feature = "router")]
    #[inline(never)]
    fn secure_scheduled(
        &mut self,
        index: usize,
        frame: &mut [u8; MAX_NWK_FRAME],
    ) -> Result<usize, NwkStatus> {
        let plain = self.broadcast_tx.entries[index].frame.clone();
        let (header, header_len) = NwkHeader::parse(&plain).ok_or(NwkStatus::InvalidRequest)?;
        self.build_nwk_frame(&header, &plain[header_len..], frame)
    }
}

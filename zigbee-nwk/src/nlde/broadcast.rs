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
    /// The frame is built (and its frame counter consumed) now, but only
    /// scheduled: [`Self::service_broadcast_tx`] puts it on air once the
    /// jitter has elapsed, so the receive path never waits it out and keeps
    /// draining the radio in the meantime.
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
            // transmission; building this one would only burn a counter.
            log::warn!(
                "[NWK] Broadcast schedule full ({} RREQ) — not relaying frame from 0x{:04X}",
                self.broadcast_tx.unsent_route_requests(),
                header.src_addr.0
            );
            return Err(NwkStatus::RouteError);
        }

        let mut relay_header = header.clone();
        relay_header.radius = new_radius;
        let mut relay_buf = [0u8; MAX_NWK_FRAME];
        let total = self.build_nwk_frame(&relay_header, payload, &mut relay_buf)?;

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
        let mut heard = heapless::Vec::new();
        let _ = heard.push(previous_hop);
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
            &relay_buf[..total],
        )
    }

    /// Hold `frame` in the broadcast transmission schedule; see
    /// [`crate::routing::BroadcastTxTable::schedule`].
    #[cfg(feature = "router")]
    #[inline(never)]
    pub(crate) fn schedule_broadcast(
        &mut self,
        mut pending: crate::routing::PendingBroadcast,
        frame: &[u8],
    ) -> Result<(), NwkStatus> {
        if pending.frame.extend_from_slice(frame).is_err() {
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
    pub(super) fn track_broadcast(&mut self, src: ShortAddress, seq: u8, frame: &[u8], radius: u8) {
        if radius > 1 && self.nib.max_broadcast_retries > 0 && !self.all_router_neighbors_heard(&[])
        {
            let deadline_us = self
                .mac
                .monotonic_micros()
                .wrapping_add(u32::from(self.nib.passive_ack_timeout) * 1_000);
            let _ = self.schedule_broadcast(
                crate::routing::PendingBroadcast {
                    src,
                    seq,
                    frame: heapless::Vec::new(),
                    retries_left: self.nib.max_broadcast_retries,
                    deadline_us,
                    sent: true,
                    rreq: false,
                    handle: 0,
                    heard: heapless::Vec::new(),
                },
                frame,
            );
        }
    }

    /// Whether every rx-on-when-idle router neighbour is in `heard`.
    #[cfg(feature = "router")]
    fn all_router_neighbors_heard(&self, heard: &[ShortAddress]) -> bool {
        heard.len() == crate::routing::MAX_PASSIVE_ACK_NEIGHBORS
            || self.neighbors.iter().all(|n| {
                !matches!(
                    n.device_type,
                    crate::neighbor::NeighborDeviceType::Router
                        | crate::neighbor::NeighborDeviceType::Coordinator
                ) || n.relationship == crate::neighbor::Relationship::PreviousChild
                    || heard.contains(&n.network_address)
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
        self.broadcast_tx.note_relay(src, seq, by);
        if let Some(index) = self
            .broadcast_tx
            .entries
            .iter()
            .position(|e| e.src == src && e.seq == seq && e.sent && !e.rreq)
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
    ///   at most `nwkMaxBroadcastRetries` times.
    /// * A forwarded Route Request is repeated `nwkcRREQRetries` times at
    ///   `nwkcRREQRetryInterval`, with the same frame and MAC handle.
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
            let frame = entry.frame.clone();
            let handle = entry.handle;
            if let Err(e) = self
                .mac
                .mcps_data(McpsDataRequest {
                    src_addr_mode: AddressMode::Short,
                    dst_address: MacAddress::Short(self.nib.pan_id, ShortAddress::BROADCAST),
                    payload: &frame,
                    msdu_handle: handle,
                    tx_options: TxOptions {
                        ack_tx: false, // No ACK for broadcast
                        ..Default::default()
                    },
                })
                .await
            {
                log::warn!("[NWK] Scheduled broadcast transmission failed: {:?}", e);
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
}

//! Incoming APS frames: decryption, replay commit, data persistence,
//! duplicate rejection, fragment reassembly and APS acknowledgements.

use super::*;

// ── APSDE-DATA service implementation ───────────────────────────

impl<M: MacDriver> ApsLayer<M> {
    /// Process an incoming APS frame.
    ///
    /// Parses the APS header from the NWK payload and returns an
    /// `ApsdeDataIndication` for the upper layer.
    pub fn process_incoming_aps_frame<'a>(
        &mut self,
        nwk_payload: &'a [u8],
        nwk_src: ShortAddress,
        nwk_dst: ShortAddress,
        lqi: u8,
        nwk_security: IncomingNwkSecurity,
        decrypted_buf: &'a mut ApsFrameBuffer,
    ) -> Option<ApsdeDataIndication<'a>> {
        let mut volatile_commit = |_| true;
        self.process_incoming_aps_frame_with_replay_commit(
            nwk_payload,
            nwk_src,
            nwk_dst,
            lqi,
            nwk_security,
            decrypted_buf,
            &mut volatile_commit,
        )
    }

    /// Process one APS frame while committing verified replay state before
    /// command dispatch, acknowledgement generation, or data delivery.
    #[allow(clippy::too_many_arguments)]
    pub fn process_incoming_aps_frame_with_replay_commit<'a>(
        &mut self,
        nwk_payload: &'a [u8],
        nwk_src: ShortAddress,
        nwk_dst: ShortAddress,
        lqi: u8,
        nwk_security: IncomingNwkSecurity,
        decrypted_buf: &'a mut ApsFrameBuffer,
        replay_commit: &mut dyn FnMut(crate::security::ApsReplayCounter) -> bool,
    ) -> Option<ApsdeDataIndication<'a>> {
        self.process_incoming_aps_frame_with_data_persistence(
            nwk_payload,
            nwk_src,
            nwk_dst,
            lqi,
            nwk_security,
            decrypted_buf,
            false,
            replay_commit,
        )
    }

    /// As above, optionally hold a data frame's verified APS replay floor.
    /// The caller must complete or abort data persistence before processing
    /// another frame and must not release the pending ACK before completion.
    #[allow(clippy::too_many_arguments)]
    pub fn process_incoming_aps_frame_with_data_persistence<'a>(
        &mut self,
        nwk_payload: &'a [u8],
        nwk_src: ShortAddress,
        nwk_dst: ShortAddress,
        lqi: u8,
        nwk_security: IncomingNwkSecurity,
        decrypted_buf: &'a mut ApsFrameBuffer,
        defer_data_replay: bool,
        replay_commit: &mut dyn FnMut(crate::security::ApsReplayCounter) -> bool,
    ) -> Option<ApsdeDataIndication<'a>> {
        aps_diag!("[APS] RX {} bytes", nwk_payload.len());
        if self.pending_data_replay.is_some() {
            log::error!("[APS] Dropping frame while a data-frame durable commit is pending");
            return None;
        }
        if self.pending_application_key_replay.is_some() {
            log::error!("[APS] Dropping frame while an application-key durable commit is pending");
            return None;
        }
        if self.pending_network_key_replay.is_some() {
            log::error!("[APS] Dropping frame while a network-key durable commit is pending");
            return None;
        }
        #[cfg(feature = "router")]
        if self.pending_security_indication_persistence {
            log::error!("[APS] Dropping frame while a security-command durable commit is pending");
            return None;
        }
        // The previous frame's durable outcome is settled once the caller
        // hands over the next one: its reception state is final.
        self.pending_rx_rollback = None;
        #[cfg(feature = "fragmentation")]
        self.fragment_rx.finalize_delivered();

        let (header, consumed) = ApsHeader::parse(nwk_payload)?;
        aps_diag!(
            "[APS] type={} sec={} consumed={}",
            header.frame_control.frame_type,
            header.frame_control.security,
            consumed
        );

        let aps_secured = header.frame_control.security;
        let after_header = &nwk_payload[consumed..];
        let mut used_decrypted_buf = false;
        let mut aps_security_source = None;
        let mut aps_key_identifier = None;
        let mut aps_used_default_link_key = false;
        let mut aps_used_distributed_link_key = false;
        let mut deferred_application_key_replay = None;
        let mut deferred_network_key_replay = None;
        #[cfg(feature = "router")]
        let mut deferred_security_indication_replay = None;
        let mut aps_replay_duplicate = false;
        let mut aps_key_origin = None;
        #[allow(unused_mut)]
        let mut data_ack_queued = false;

        // Phase 1: APS security decryption.
        //
        // The decrypt, replay check and key derivation are `MacDriver`-
        // independent, so they run in the non-generic `aps_decrypt_incoming`
        // helper (see its doc comment). The two `NwkLayer<M>`-derived inputs are
        // resolved here and handed in by value so the helper never sees `M`.
        if aps_secured {
            let nwk_src_ieee = self.nwk.find_ieee_by_short(nwk_src);
            let nwk_has_active_key = self.nwk.security().active_key().is_some();
            let own_address = self.nwk.nib().ieee_address;
            let tc_address = self.aib.aps_trust_center_address;
            let outcome = aps_decrypt_incoming(
                self.nwk.mac_mut(),
                &mut self.security,
                nwk_src_ieee,
                nwk_has_active_key,
                own_address,
                tc_address,
                nwk_payload,
                consumed,
                decrypted_buf,
                {
                    {
                        header.frame_control.frame_type == ApsFrameType::Command as u8
                            && self.application_link_key_installation_enabled
                    }
                },
                header.frame_control.frame_type == ApsFrameType::Command as u8
                    && self.network_key_persistence_enabled,
                cfg!(feature = "router")
                    && header.frame_control.frame_type == ApsFrameType::Command as u8,
                defer_data_replay && header.frame_control.frame_type == ApsFrameType::Data as u8,
                replay_commit,
            )?;
            used_decrypted_buf = true;
            aps_security_source = outcome.aps_security_source;
            aps_key_identifier = outcome.aps_key_identifier;
            aps_used_default_link_key = outcome.aps_used_default_link_key;
            aps_used_distributed_link_key = outcome.aps_used_distributed_link_key;
            deferred_application_key_replay = outcome.deferred_application_key_replay;
            deferred_network_key_replay = outcome.deferred_network_key_replay;
            self.pending_data_replay = outcome.deferred_data_replay;
            #[cfg(feature = "router")]
            {
                deferred_security_indication_replay = outcome.deferred_security_indication_replay;
            }
            aps_replay_duplicate = outcome.replay_duplicate;
            aps_key_origin = Some(outcome.key_origin);
        }

        // Phase 2: Frame type dispatch
        let ft = crate::frames::ApsFrameType::from_u8(header.frame_control.frame_type)?;
        match ft {
            ApsFrameType::Data => {
                // R22 §2.2.4.1.2: a group-addressed frame is only for this
                // device when at least one local endpoint is a member.
                if header.frame_control.delivery_mode == ApsDeliveryMode::Group as u8
                    && header
                        .group_address
                        .is_none_or(|group| self.group_table.find(group).is_none())
                {
                    log::debug!(
                        "[APS] dropping group frame for non-member group {:?}",
                        header.group_address
                    );
                    return None;
                }
                let fragmented = header
                    .extended_header
                    .as_ref()
                    .is_some_and(|ext| ext.fragmentation != FRAG_NONE);
                if fragmented {
                    // Fragment blocks share one APS counter, so duplicate
                    // rejection for them is block-aware and lives in the
                    // reassembly path (R22 §2.2.8.4.2 / §2.2.8.4.5.2).
                    #[cfg(feature = "fragmentation")]
                    {
                        self.receive_fragment(
                            &header,
                            &nwk_payload[..consumed],
                            nwk_src,
                            aps_replay_duplicate,
                            aps_key_origin,
                            used_decrypted_buf,
                            after_header,
                            decrypted_buf,
                        )?;
                        used_decrypted_buf = true;
                        data_ack_queued = true;
                    }
                    #[cfg(not(feature = "fragmentation"))]
                    {
                        log::warn!(
                            "[APS] dropping fragmented frame from 0x{:04X}: defragmentation \
                             unsupported",
                            nwk_src.0
                        );
                        return None;
                    }
                } else {
                    if aps_replay_duplicate {
                        self.queue_data_ack(&header, nwk_src, aps_key_origin);
                        return None;
                    }
                    let content = if used_decrypted_buf {
                        decrypted_buf.payload()
                    } else {
                        after_header
                    };
                    let fingerprint = crate::frame_fingerprint(&nwk_payload[..consumed], content);
                    let Some(slot) = self.admit_frame(nwk_src.0, header.aps_counter, fingerprint)
                    else {
                        log::info!(
                            "APS duplicate rejected: src=0x{:04X} counter={}",
                            nwk_src.0,
                            header.aps_counter
                        );
                        // R22 §2.2.4.1.3: a duplicate is discarded *after* the
                        // acknowledgement is regenerated. A duplicate only
                        // exists because the sender did not see the first ACK,
                        // so answering with silence guarantees it keeps
                        // retrying until its own APS retry budget runs out.
                        self.queue_data_ack(&header, nwk_src, aps_key_origin);
                        return None;
                    };
                    // Undone by `abort_data_persistence` if the upper layer
                    // cannot durably accept this frame, so its retry is
                    // delivered rather than ACKed and dropped.
                    self.pending_rx_rollback = Some(crate::ApsRxRollback::Duplicate { slot });
                }
            }
            ApsFrameType::Ack => {
                // A MIC-valid replay is still not an accepted APS frame. In
                // particular, the eight-bit APS counter may already have
                // wrapped and been reused by a newer outbound transaction;
                // correlating this old ACK would falsely complete that newer
                // transaction. Replay acceptance therefore precedes every
                // ACK semantic or transaction-table action.
                if aps_replay_duplicate {
                    return None;
                }
                if let Some(ext) = header.extended_header.as_ref()
                    && ext.fragmentation != FRAG_NONE
                {
                    #[cfg(feature = "fragmentation")]
                    self.handle_fragment_ack(nwk_src, header.aps_counter, ext, aps_secured);
                    return None;
                }
                if !self.confirm_ack_with_security(nwk_src.0, header.aps_counter, aps_secured) {
                    log::debug!(
                        "APS ACK received (counter={}) - no matching pending",
                        header.aps_counter
                    );
                }
                return None;
            }
            ApsFrameType::Command => {
                log::info!("[APS RX] APS Command frame, sec={}", aps_secured);
                // R22 §2.2.4.1.3/§2.2.5.1.1.5: an APS *command* frame that
                // requests an acknowledgement is acknowledged like any other
                // APS frame, using the command acknowledgement format (no
                // endpoints and no cluster/profile identifiers).
                //
                // This is generic R22 conformance, not a workaround for any
                // particular Trust Center: the 2026-08-09 ZiGate v3.23 capture
                // shows that coordinator sending every Transport-Key and
                // Confirm-Key with `ack_request = 0`, so it never waited for an
                // acknowledgement from us. Other coordinators do set the bit.
                //
                // The ACK is network-secured, so it is only queued once a
                // network key is active — the initial Transport-Key that
                // carries that key can never be acknowledged.
                if header.frame_control.ack_request
                    && header.frame_control.delivery_mode == ApsDeliveryMode::Unicast as u8
                    && self.nwk.security().active_key().is_some()
                {
                    self.pending_aps_ack = Some(PendingApsAck {
                        dst_addr: nwk_src,
                        dst_endpoint: 0,
                        src_endpoint: 0,
                        cluster_id: 0,
                        profile_id: 0,
                        aps_counter: header.aps_counter,
                        command: true,
                        fragment: None,
                        aps_security: None,
                    });
                }
                if aps_replay_duplicate {
                    return None;
                }
                let cmd_payload = if used_decrypted_buf {
                    &decrypted_buf.data[..decrypted_buf.len]
                } else {
                    after_header
                };
                if cmd_payload.is_empty() {
                    log::warn!("APS command frame with empty payload");
                    return None;
                }
                let cmd_id = cmd_payload[0];
                let cmd_data = &cmd_payload[1..];
                let command_security = IncomingCommandSecurity {
                    nwk_secured: nwk_security.secured,
                    nwk_source: nwk_security.source,
                    nwk_originator: self.nwk_originator(nwk_src, nwk_security),
                    aps_secured,
                    aps_source: aps_security_source,
                    aps_key_identifier,
                    aps_used_default_link_key,
                    aps_used_distributed_link_key,
                };
                aps_diag!("[APS] command ID={:02X} data={}", cmd_id, cmd_data.len());
                match crate::frames::ApsCommandId::from_u8(cmd_id) {
                    Some(crate::frames::ApsCommandId::TransportKey) => {
                        self.handle_transport_key(cmd_data, nwk_src, command_security);
                    }
                    Some(crate::frames::ApsCommandId::SwitchKey) => {
                        self.handle_switch_key(cmd_data, nwk_src, command_security);
                    }
                    #[cfg(feature = "router")]
                    Some(crate::frames::ApsCommandId::Tunnel) => {
                        self.handle_tunnel(cmd_data, nwk_src, nwk_security.secured, aps_secured);
                    }
                    #[cfg(feature = "router")]
                    Some(crate::frames::ApsCommandId::UpdateDevice) => {
                        self.handle_update_device(cmd_data, command_security);
                    }
                    Some(crate::frames::ApsCommandId::RemoveDevice) => {
                        self.handle_remove_device(cmd_data, command_security);
                    }
                    #[cfg(feature = "router")]
                    Some(crate::frames::ApsCommandId::RequestKey) => {
                        self.handle_request_key(cmd_data, command_security);
                    }
                    #[cfg(feature = "router")]
                    Some(crate::frames::ApsCommandId::VerifyKey) => {
                        self.handle_verify_key(cmd_data, command_security);
                    }
                    Some(crate::frames::ApsCommandId::ConfirmKey) => {
                        self.handle_confirm_key(
                            cmd_data,
                            nwk_src,
                            command_security,
                            aps_used_default_link_key,
                        );
                    }
                    #[cfg(not(feature = "router"))]
                    Some(
                        crate::frames::ApsCommandId::Tunnel
                        | crate::frames::ApsCommandId::UpdateDevice
                        | crate::frames::ApsCommandId::RequestKey
                        | crate::frames::ApsCommandId::VerifyKey,
                    ) => {
                        self.ignore_security_command();
                    }
                    None => {
                        log::debug!("Unknown APS command 0x{:02X}", cmd_id);
                    }
                }
                // Decrypted security commands carry key material (Transport-Key)
                // and are never delivered upward: wipe the plaintext now.
                if used_decrypted_buf {
                    decrypted_buf.clear();
                }
                if let Some(replay) = deferred_application_key_replay {
                    if self.pending_application_key_persistence {
                        self.pending_application_key_replay = Some(replay);
                    } else {
                        if !replay_commit(replay) {
                            log::error!("[APS] Durable replay-counter commit failed");
                            self.pending_aps_ack = None;
                            return None;
                        }
                        self.security.commit_replay_counter(replay);
                    }
                }
                if let Some(replay) = deferred_network_key_replay {
                    if self.pending_network_key_persistence {
                        self.pending_network_key_replay = Some(replay);
                    } else {
                        if !replay_commit(replay) {
                            log::error!("[APS] Durable replay-counter commit failed");
                            self.pending_aps_ack = None;
                            return None;
                        }
                        self.security.commit_replay_counter(replay);
                    }
                }
                #[cfg(feature = "router")]
                if let Some(replay) = deferred_security_indication_replay {
                    if self.pending_security_indication_persistence {
                        self.pending_security_indication_replay = Some(replay);
                    } else if !replay_commit(replay) {
                        log::error!("[APS] Durable replay-counter commit failed");
                        self.pending_aps_ack = None;
                        return None;
                    } else {
                        self.security.commit_replay_counter(replay);
                    }
                }
                return None;
            }
            ApsFrameType::InterPan => {
                log::debug!("Inter-PAN frame received");
                return None;
            }
        }

        // Generate APS ACK if requested (fragments queued their windowed ACK).
        if !data_ack_queued {
            self.queue_data_ack(&header, nwk_src, aps_key_origin);
        }

        crate::host_rx_security!(self, aps_key_origin, aps_used_default_link_key);
        let dm = crate::frames::ApsDeliveryMode::from_u8(header.frame_control.delivery_mode)?;
        let (dst_addr_mode, dst_address, dst_ep) = match dm {
            ApsDeliveryMode::Unicast | ApsDeliveryMode::Broadcast => (
                ApsAddressMode::Short,
                ApsAddress::Short(nwk_dst),
                header.dst_endpoint.unwrap_or(0),
            ),
            ApsDeliveryMode::Group => {
                let ga = header.group_address.unwrap_or(0);
                (ApsAddressMode::Group, ApsAddress::Group(ga), 0xFF)
            }
            ApsDeliveryMode::Indirect => (
                ApsAddressMode::Indirect,
                ApsAddress::Short(nwk_dst),
                header.dst_endpoint.unwrap_or(0),
            ),
        };

        let payload = if used_decrypted_buf {
            decrypted_buf.payload()
        } else {
            after_header
        };

        Some(ApsdeDataIndication {
            dst_addr_mode,
            dst_address,
            dst_endpoint: dst_ep,
            src_addr_mode: ApsAddressMode::Short,
            src_address: ApsAddress::Short(nwk_src),
            src_endpoint: header.src_endpoint.unwrap_or(0),
            profile_id: header.profile_id.unwrap_or(0),
            cluster_id: header.cluster_id.unwrap_or(0),
            payload,
            aps_counter: header.aps_counter,
            security_status: aps_secured || nwk_security.secured,
            lqi,
        })
    }

    /// Queue the data-format acknowledgement an incoming data frame asked for.
    ///
    /// Shared by the normal and duplicate reception paths so a retransmission
    /// is acknowledged exactly like the frame it repeats (R22 §2.2.4.1.3).
    /// Acknowledging is a *reception* acknowledgement, never acceptance: the
    /// frame may still be dropped as a duplicate, or fail application-level
    /// handling, after the acknowledgement is queued.
    ///
    /// An acknowledgement of an APS-secured data frame is APS-secured with the
    /// key that verified the frame (`aps_security`), so the originator can
    /// tell it apart from an acknowledgement forged by a device that only
    /// holds the network key.
    fn queue_data_ack(
        &mut self,
        header: &ApsHeader,
        nwk_src: ShortAddress,
        aps_security: Option<crate::security::ApsKeyOrigin>,
    ) {
        self.queue_data_ack_inner(header, nwk_src, aps_security, None);
    }

    fn queue_data_ack_inner(
        &mut self,
        header: &ApsHeader,
        nwk_src: ShortAddress,
        aps_security: Option<crate::security::ApsKeyOrigin>,
        fragment: Option<crate::fragment::FragmentAck>,
    ) {
        // Only an acknowledged unicast is ever acknowledged (R22 §2.2.4.1.3).
        if !header.frame_control.ack_request
            || header.frame_control.delivery_mode != ApsDeliveryMode::Unicast as u8
        {
            return;
        }
        self.pending_aps_ack = Some(PendingApsAck {
            dst_addr: nwk_src,
            dst_endpoint: header.src_endpoint.unwrap_or(0),
            src_endpoint: header.dst_endpoint.unwrap_or(0),
            cluster_id: header.cluster_id.unwrap_or(0),
            profile_id: header.profile_id.unwrap_or(0),
            aps_counter: header.aps_counter,
            command: false,
            fragment,
            aps_security,
        });
    }

    /// Feed one received fragment into reassembly (R22 §2.2.8.4.5.2).
    ///
    /// Returns `Some(())` once the transaction is complete and the ASDU — in
    /// block order — is in `decrypted_buf`; `None` while blocks are missing or
    /// when the fragment is dropped. The windowed acknowledgement R22 asks for
    /// is queued here.
    #[cfg(feature = "fragmentation")]
    #[allow(clippy::too_many_arguments)]
    fn receive_fragment(
        &mut self,
        header: &ApsHeader,
        header_bytes: &[u8],
        nwk_src: ShortAddress,
        replay_duplicate: bool,
        aps_security: Option<crate::security::ApsKeyOrigin>,
        block_in_decrypted_buf: bool,
        after_header: &[u8],
        decrypted_buf: &mut ApsFrameBuffer,
    ) -> Option<()> {
        let ext = header.extended_header?;
        // Fragmentation is only defined for acknowledged unicast
        // (R22 §2.2.8.4.5).
        if !header.frame_control.ack_request
            || header.frame_control.delivery_mode != ApsDeliveryMode::Unicast as u8
        {
            log::warn!(
                "[APS] dropping fragment from 0x{:04X}: not an acknowledged unicast",
                nwk_src.0
            );
            return None;
        }
        // A replayed APS frame counter is never a retransmission: every
        // retransmitted block is secured again under a fresh counter.
        if replay_duplicate {
            return None;
        }
        let src = nwk_src.0;
        let counter = header.aps_counter;
        let window_size = self.aib.aps_max_window_size;
        let block = if ext.fragmentation == crate::frames::FRAG_FIRST {
            0
        } else {
            ext.block_number
        };
        let payload: &[u8] = if block_in_decrypted_buf {
            &decrypted_buf.data[..decrypted_buf.len]
        } else {
            after_header
        };
        let first = ext.fragmentation == crate::frames::FRAG_FIRST;
        let fingerprint = if first {
            crate::frame_fingerprint(header_bytes, payload)
        } else {
            0
        };
        let completed = self.find_duplicate(src, counter, crate::DuplicateKind::Fragmented, None);
        let repeated = completed.is_some_and(|slot| {
            let entry = &mut self.dup_table[slot];
            if first && entry.fingerprint != fingerprint {
                // The first block of another message: the sender uses its
                // counters again. The blocks that follow belong to this one.
                entry.kind = crate::DuplicateKind::Free;
                return false;
            }
            entry.accepted_at_us = self.nwk.mac().monotonic_micros();
            true
        });
        if repeated {
            // The transaction was already delivered: the originator missed
            // the acknowledgement of this block's window, so repeat it
            // (R22 §2.2.4.1.3).
            let window_start = block - block % crate::fragment::clamp_window_size(window_size);
            self.queue_data_ack_inner(
                header,
                nwk_src,
                aps_security,
                Some(crate::fragment::FragmentAck {
                    fragmentation: ext.fragmentation,
                    window_start,
                    bitfield: 0xFF,
                }),
            );
            return None;
        }

        let src_ieee = self.nwk.find_ieee_by_short(nwk_src).and_then(nonzero_ieee);
        let now = self.nwk.mac().monotonic_micros();
        let outcome = self.fragment_rx.insert_block(
            now,
            window_size,
            src,
            src_ieee,
            counter,
            ext.fragmentation,
            ext.block_number,
            fingerprint,
            payload,
        );
        if block_in_decrypted_buf {
            // The block now lives in the reassembly session.
            decrypted_buf.clear();
        }
        let rollback = |slot| crate::ApsRxRollback::FragmentBlock {
            src_addr: src,
            aps_counter: counter,
            block,
            slot,
        };
        match outcome {
            crate::fragment::FragmentOutcome::Pending { ack, stored } => {
                if stored {
                    self.pending_rx_rollback = Some(rollback(None));
                }
                if ack.is_some() {
                    self.queue_data_ack_inner(header, nwk_src, aps_security, ack);
                }
                None
            }
            crate::fragment::FragmentOutcome::Complete { ack } => {
                let len = self.fragment_rx.take_reassembled(
                    src,
                    src_ieee,
                    counter,
                    &mut decrypted_buf.data,
                )?;
                decrypted_buf.len = len;
                let fingerprint = self.fragment_rx.delivered_fingerprint();
                let kind = crate::DuplicateKind::Fragmented;
                let slot = self.record_duplicate(src, counter, kind, fingerprint);
                self.pending_rx_rollback = Some(rollback(Some(slot)));
                self.queue_data_ack_inner(header, nwk_src, aps_security, Some(ack));
                log::debug!(
                    "[APS] reassembled {} octets from 0x{:04X} counter={}",
                    len,
                    src,
                    counter
                );
                Some(())
            }
            crate::fragment::FragmentOutcome::Rejected => {
                log::warn!(
                    "[APS] rejected fragment block {} from 0x{:04X} counter={}",
                    block,
                    src,
                    counter
                );
                None
            }
        }
    }

    /// Send a pending APS ACK if one is queued. Retain ownership on transport
    /// failure or cancellation so durable callers can retry before responding.
    pub async fn send_pending_aps_ack(&mut self) -> Result<(), ApsStatus> {
        let ack_info = match self.pending_aps_ack.clone() {
            Some(info) => info,
            None => return Ok(()),
        };

        let aps_secured = ack_info.aps_security.is_some() && !ack_info.command;
        let mut buf = [0u8; 16];
        let hdr_len = build_aps_ack_header(&ack_info, aps_secured).serialize(&mut buf);

        let secured_frame;
        let frame: &[u8] = match ack_info.aps_security {
            Some(origin) if aps_secured => {
                let src_ieee = self.nwk.nib().ieee_address;
                secured_frame = self
                    .secure_with_origin(&origin, src_ieee, &buf[..hdr_len], &[])
                    .ok_or(ApsStatus::SecurityFail)?;
                &secured_frame
            }
            _ => &buf[..hdr_len],
        };

        let radius = self.nwk.nib().max_depth.saturating_mul(2);
        self.nwk
            .nlde_data_request(ack_info.dst_addr, radius, frame, true, false)
            .await
            .map_err(|_| ApsStatus::NoAck)?;
        self.pending_aps_ack = None;

        log::debug!(
            "[APS] Sent ACK (counter={}) to 0x{:04X}",
            ack_info.aps_counter,
            ack_info.dst_addr.0
        );
        Ok(())
    }

    /// Whether the queued acknowledgement is the one of the data frame
    /// `aps_counter` from `source`. One that could not be sent stays queued,
    /// so it may be an older frame's.
    pub fn owes_aps_ack(&self, source: ShortAddress, aps_counter: u8) -> bool {
        self.pending_aps_ack.as_ref().is_some_and(|ack| {
            !ack.command && ack.dst_addr == source && ack.aps_counter == aps_counter
        })
    }

    /// Drop a queued incoming APS acknowledgement after durable processing failed.
    pub fn discard_pending_aps_ack(&mut self) {
        self.pending_aps_ack = None;
    }
}

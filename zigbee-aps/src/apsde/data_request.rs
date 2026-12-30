//! APSDE-DATA.request: APS header construction, security, fragmentation
//! and the acknowledgement table entry of each send.

use super::*;

// ── APSDE-DATA service implementation ───────────────────────────

impl<M: MacDriver> ApsLayer<M> {
    /// APSDE-DATA.request — transmit application data through APS.
    ///
    /// Builds an APS header, optionally encrypts with a link key, fragments
    /// if needed, serializes into NWK NSDUs, and calls `nlde_data_request`.
    pub async fn apsde_data_request(
        &mut self,
        req: &ApsdeDataRequest<'_>,
    ) -> Result<ApsdeDataConfirm, ApsStatus> {
        if self.nwk.nib().parent_link_provisional && req.src_endpoint != 0 {
            log::warn!(
                "[APS] Application traffic blocked until the rejoin parent proves NWK security"
            );
            return Err(ApsStatus::SecurityFail);
        }
        // Green Power alias transmission (GP 1.1 A.3.6.3.3) is only defined
        // for single unacknowledged NWK-secured frames: an APS ACK would be
        // addressed to the alias, and APS security/fragmentation bind the
        // frame to this device's own identity.
        #[cfg(feature = "green-power")]
        if req.alias_src_addr.is_some()
            && (req.alias_seq.is_none()
                || req.tx_options.ack_request
                || req.tx_options.security_enabled
                || req.payload.len() > APS_MAX_PAYLOAD)
        {
            return Err(ApsStatus::IllegalRequest);
        }
        // Determine NWK destination and APS delivery mode
        let (nwk_dst, delivery_mode) = match req.dst_addr_mode {
            ApsAddressMode::Short => {
                let addr = match req.dst_address {
                    ApsAddress::Short(a) => a,
                    _ => return Err(ApsStatus::InvalidParameter),
                };
                let mode = if addr.0 >= 0xFFF8 {
                    ApsDeliveryMode::Broadcast
                } else {
                    ApsDeliveryMode::Unicast
                };
                (addr, mode)
            }
            ApsAddressMode::Group => {
                let _group = match req.dst_address {
                    ApsAddress::Group(g) => g,
                    _ => return Err(ApsStatus::InvalidParameter),
                };
                // R22 §2.2.4.1.1: without NWK multicast a group-addressed
                // frame is a NWK broadcast to every rx-on-when-idle device
                // (0xFFFD), not to all devices including sleepy ones.
                (
                    ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
                    ApsDeliveryMode::Group,
                )
            }
            ApsAddressMode::Extended => {
                let ieee = match req.dst_address {
                    ApsAddress::Extended(addr) => addr,
                    _ => return Err(ApsStatus::InvalidParameter),
                };
                match self.nwk.find_short_by_ieee(&ieee) {
                    Some(short) => (short, ApsDeliveryMode::Unicast),
                    None => return Err(ApsStatus::NoShortAddress),
                }
            }
            ApsAddressMode::Indirect => {
                let ieee = self.nwk.nib().ieee_address;
                let has_binding = self
                    .binding_table
                    .find_by_source(&ieee, req.src_endpoint, req.cluster_id)
                    .next()
                    .is_some();
                if !has_binding {
                    return Err(ApsStatus::NoBoundDevice);
                }
                (ShortAddress::COORDINATOR, ApsDeliveryMode::Indirect)
            }
        };

        let radius = if req.radius == 0 {
            self.nwk.nib().max_depth.saturating_mul(2)
        } else {
            req.radius
        };

        // APS security is end-to-end with one partner's link key: it is never
        // applied to group or broadcast frames (R22 §4.4.1.1).
        if req.tx_options.security_enabled
            && matches!(
                delivery_mode,
                ApsDeliveryMode::Group | ApsDeliveryMode::Broadcast
            )
        {
            log::warn!("[APS] refusing APS security on a group/broadcast frame");
            return Err(ApsStatus::SecurityFail);
        }

        // R22 §2.2.8.4.5: an ASDU larger than one frame is fragmented when
        // the request permits it.
        if req.payload.len() > APS_MAX_PAYLOAD && req.tx_options.fragmentation_permitted {
            return self
                .send_fragmented_data(req, nwk_dst, delivery_mode, radius)
                .await;
        }

        // APS-level encryption
        if req.tx_options.security_enabled {
            let dst_ieee = self.nwk.find_ieee_by_short(nwk_dst);
            let material = self
                .next_aps_link_key_material(dst_ieee.as_ref(), nwk_dst)
                .ok_or(ApsStatus::SecurityFail)?;
            let src_ieee = self.nwk.nib().ieee_address;
            let sec_hdr = crate::security::ApsSecurityHeader {
                security_control: crate::security::ApsSecurityHeader::APS_DEFAULT_EXT_NONCE,
                frame_counter: material.frame_counter,
                source_address: Some(src_ieee),
                key_seq_number: None,
            };

            let aps_counter = self.next_aps_counter();
            let aps_header = self.build_data_header(delivery_mode, req, aps_counter, true, false);

            // The plaintext form — APS header followed by the payload — is
            // both what CCM* authenticates and what a retransmission has to be
            // re-secured from, so it is built once here.
            let mut plaintext = [0u8; 128];
            let aps_hdr_len = aps_header.serialize(&mut plaintext);
            let plaintext_len = aps_hdr_len + req.payload.len();
            if plaintext_len > plaintext.len() {
                return Err(ApsStatus::AsduTooLong);
            }
            plaintext[aps_hdr_len..plaintext_len].copy_from_slice(req.payload);

            let Some(frame) = self.assemble_secured_frame(
                &plaintext[..aps_hdr_len],
                &plaintext[aps_hdr_len..plaintext_len],
                &material.key,
                &sec_hdr,
            ) else {
                log::warn!("[APS] APS encryption failed");
                return Err(ApsStatus::SecurityFail);
            };

            let nwk_result = self
                .nwk
                .nlde_data_request(nwk_dst, radius, &frame, req.tx_options.use_nwk_key, true)
                .await;

            let sent = sent_or_repeated(nwk_result, req.tx_options.ack_request)?;
            if req.tx_options.ack_request {
                // Track the *plaintext* frame: a retry must be secured again
                // with a fresh counter, never replayed as the same nonce and
                // ciphertext.
                let entry = self.register_ack_pending_inner(
                    aps_counter,
                    nwk_dst.0,
                    &plaintext[..plaintext_len],
                    Some(PendingApsSecurity {
                        origin: material.origin,
                        src_ieee,
                        header_len: aps_hdr_len as u8,
                    }),
                    sent,
                );
                match entry {
                    Some(entry) => self.ack_table[entry].radius = radius,
                    None if !sent => return Err(ApsStatus::RouteError),
                    None => {}
                }
            }
            return Ok(ApsdeDataConfirm {
                status: ApsStatus::Success,
                dst_addr_mode: req.dst_addr_mode,
                dst_address: req.dst_address,
                dst_endpoint: req.dst_endpoint,
                src_endpoint: req.src_endpoint,
                aps_counter,
            });
        }

        // Normal (non-encrypted, non-fragmented) send
        // GP 1.1.2 A.3.6.3.3.2: an alias frame's APS counter has the same
        // value as its alias NWK sequence number, so every proxy tunnelling
        // the same GPDF sends an identical APS header; this device's own
        // counter is left untouched.
        #[cfg(feature = "green-power")]
        let aps_counter = match req.alias_src_addr.and(req.alias_seq) {
            Some(alias_seq) => alias_seq,
            None => self.next_aps_counter(),
        };
        #[cfg(not(feature = "green-power"))]
        let aps_counter = self.next_aps_counter();
        let aps_header = self.build_data_header(delivery_mode, req, aps_counter, false, false);

        let mut aps_buf = [0u8; 128];
        let hdr_len = aps_header.serialize(&mut aps_buf);
        let total_len = hdr_len + req.payload.len();
        if total_len > aps_buf.len() {
            return Err(ApsStatus::AsduTooLong);
        }
        aps_buf[hdr_len..total_len].copy_from_slice(req.payload);

        log::info!(
            "[APS TX] ep={}/{} cl=0x{:04X} prof=0x{:04X} cnt={} hdr={:02X?}",
            req.src_endpoint,
            req.dst_endpoint,
            req.cluster_id,
            req.profile_id,
            aps_counter,
            &aps_buf[..core::cmp::min(12, total_len)],
        );

        #[cfg(feature = "green-power")]
        if let Some((alias_addr, alias_seq)) = req.alias_src_addr.zip(req.alias_seq) {
            self.nwk.set_tx_alias(alias_addr, alias_seq);
        }
        let nwk_result = self
            .nwk
            .nlde_data_request(
                nwk_dst,
                radius,
                &aps_buf[..total_len],
                req.tx_options.use_nwk_key,
                true,
            )
            .await;

        let ack_request = aps_header.frame_control.ack_request;
        let sent = sent_or_repeated(nwk_result, ack_request)?;
        if ack_request {
            let frame = &aps_buf[..total_len];
            match self.register_ack_pending_inner(aps_counter, nwk_dst.0, frame, None, sent) {
                Some(entry) => self.ack_table[entry].radius = radius,
                None if !sent => return Err(ApsStatus::RouteError),
                None => {}
            }
        }
        Ok(ApsdeDataConfirm {
            status: ApsStatus::Success,
            dst_addr_mode: req.dst_addr_mode,
            dst_address: req.dst_address,
            dst_endpoint: req.dst_endpoint,
            src_endpoint: req.src_endpoint,
            aps_counter,
        })
    }

    /// Build a standard APS Data header.
    fn build_data_header(
        &self,
        delivery_mode: ApsDeliveryMode,
        req: &ApsdeDataRequest<'_>,
        aps_counter: u8,
        security: bool,
        extended_header: bool,
    ) -> ApsHeader {
        ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: delivery_mode as u8,
                ack_format: false,
                security,
                // Every receiver of a group or broadcast frame would have to
                // answer: none is asked to (R22 §2.2.5.1.1.5).
                ack_request: req.tx_options.ack_request
                    && !matches!(
                        delivery_mode,
                        ApsDeliveryMode::Group | ApsDeliveryMode::Broadcast
                    ),
                extended_header,
            },
            dst_endpoint: match delivery_mode {
                ApsDeliveryMode::Unicast | ApsDeliveryMode::Broadcast => Some(req.dst_endpoint),
                _ => None,
            },
            group_address: match delivery_mode {
                ApsDeliveryMode::Group => {
                    if let ApsAddress::Group(g) = req.dst_address {
                        Some(g)
                    } else {
                        None
                    }
                }
                _ => None,
            },
            cluster_id: Some(req.cluster_id),
            profile_id: Some(req.profile_id),
            src_endpoint: Some(req.src_endpoint),
            aps_counter,
            extended_header: None,
        }
    }

    /// Fragmented APSDE-DATA (R22 §2.2.8.4.5.1); see
    /// [`ApsLayer::start_fragmented_tx`]. Without the `fragmentation` feature
    /// an ASDU that does not fit one frame is refused with `ASDU_TOO_LONG`.
    async fn send_fragmented_data(
        &mut self,
        req: &ApsdeDataRequest<'_>,
        nwk_dst: ShortAddress,
        delivery_mode: ApsDeliveryMode,
        radius: u8,
    ) -> Result<ApsdeDataConfirm, ApsStatus> {
        #[cfg(feature = "fragmentation")]
        {
            self.start_fragmented_tx(req, nwk_dst, delivery_mode, radius)
                .await
        }
        #[cfg(not(feature = "fragmentation"))]
        {
            let _ = (req, nwk_dst, delivery_mode, radius);
            Err(ApsStatus::AsduTooLong)
        }
    }
}

/// What became of an APS frame handed to the NWK layer: sent (`true`), or not
/// sent because the channel stayed busy, while its repeats can still send it
/// (`false`). Only an acknowledged unicast has repeats.
fn sent_or_repeated(
    result: Result<zigbee_nwk::nlde::NldeDataConfirm, NwkStatus>,
    ack_request: bool,
) -> Result<bool, ApsStatus> {
    match result {
        Ok(_) => Ok(true),
        Err(NwkStatus::ChannelAccessFailure) if ack_request => {
            log::debug!("[APS] channel busy: the frame goes out with its repeats");
            Ok(false)
        }
        Err(error) => {
            log::warn!("APSDE-DATA.request failed: NWK error {:?}", error);
            Err(nwk_status_to_aps(error))
        }
    }
}

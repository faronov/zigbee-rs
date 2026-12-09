//! Outgoing APS security commands, Trust Center key transport, tunnelling
//! and the security-indication hand-off.

use super::*;

// ── APSDE-DATA service implementation ───────────────────────────

impl<M: MacDriver> ApsLayer<M> {
    async fn send_unsecured_aps_command(
        &mut self,
        dst: ShortAddress,
        cmd_payload: &[u8],
    ) -> Result<u8, ApsStatus> {
        let aps_counter = self.next_aps_counter();
        let aps_header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Command as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter,
            extended_header: None,
        };

        let mut frame = [0u8; 80];
        let header_len = aps_header.serialize(&mut frame);
        if header_len + cmd_payload.len() > frame.len() {
            return Err(ApsStatus::IllegalRequest);
        }
        frame[header_len..header_len + cmd_payload.len()].copy_from_slice(cmd_payload);
        let total = header_len + cmd_payload.len();
        let radius = self.nwk.nib().max_depth.saturating_mul(2);
        self.nwk
            .nlde_data_request(dst, radius, &frame[..total], true, false)
            .await
            .map_err(nwk_status_to_aps)?;
        Ok(aps_counter)
    }

    /// Notify the centralized Trust Center that a child joined, rejoined or left.
    ///
    /// A unique Trust Center link key requires APS encryption. With the
    /// preconfigured global key, Zigbee interoperability rules permit sending
    /// both the APS-encrypted and NWK-only forms.
    /// Security commands request no APS ACK and have no APS retransmission.
    /// Success means at least one applicable copy was accepted by the lower
    /// layer, not that the Trust Center received or processed the notification.
    pub async fn send_update_device(
        &mut self,
        device_address: &IeeeAddress,
        device_short_address: ShortAddress,
        status: crate::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), ApsStatus> {
        let trust_center = self.aib.aps_trust_center_address;
        if trust_center == [0u8; 8] || trust_center == [0xFFu8; 8] {
            return Err(ApsStatus::InvalidParameter);
        }
        if !self.nwk.nib().security_enabled {
            return Err(ApsStatus::SecurityFail);
        }

        let mut command = [0u8; 12];
        command[0] = crate::frames::ApsCommandId::UpdateDevice as u8;
        command[1..9].copy_from_slice(device_address);
        command[9..11].copy_from_slice(&device_short_address.0.to_le_bytes());
        command[11] = status as u8;

        let local_ieee = self.nwk.nib().ieee_address;
        let default_key = *self.security.default_tc_link_key();
        let has_unique_key = self
            .security
            .find_key(
                &trust_center,
                crate::security::ApsKeyType::TrustCenterLinkKey,
            )
            .is_some_and(|entry| entry.key != default_key);
        let material = self
            .next_current_tc_link_key_material()
            .ok_or(ApsStatus::SecurityFail)?;
        let encrypted = self
            .send_link_key_secured_command(
                ShortAddress::COORDINATOR,
                &local_ieee,
                &material.key,
                material.frame_counter,
                crate::security::KEY_ID_DATA_KEY,
                true,
                &command,
            )
            .await;

        if has_unique_key {
            return encrypted.map(|_| ());
        }

        let nwk_only = self
            .send_unsecured_aps_command(ShortAddress::COORDINATOR, &command)
            .await
            .map(|_| ());
        match (encrypted, nwk_only) {
            (Ok(_), Ok(())) => Ok(()),
            (Ok(_), Err(error)) => {
                log::warn!("[APS] NWK-only Update-Device copy failed: {error:?}");
                Ok(())
            }
            (Err(error), Ok(())) => {
                log::warn!("[APS] APS-secured Update-Device copy failed: {error:?}");
                Ok(())
            }
            (Err(_), Err(error)) => Err(error),
        }
    }

    /// Ask a parent/router to remove one of its children.
    ///
    /// R22 Table 4-7 requires APS encryption for Remove-Device under both
    /// unique and global Trust Center link keys.
    pub async fn send_remove_device(
        &mut self,
        parent_address: &IeeeAddress,
        child_address: &IeeeAddress,
    ) -> Result<(), ApsStatus> {
        if *parent_address == [0u8; 8]
            || *parent_address == BROADCAST_IEEE
            || *child_address == [0u8; 8]
            || *child_address == BROADCAST_IEEE
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let parent_short = self
            .nwk
            .find_short_by_ieee(parent_address)
            .ok_or(ApsStatus::NoShortAddress)?;
        self.send_remove_device_to(parent_short, parent_address, child_address)
            .await
    }

    /// Address-explicit form used by a Trust Center restoring its durable
    /// device database before the volatile NWK address map is repopulated.
    pub async fn send_remove_device_to(
        &mut self,
        parent_short: ShortAddress,
        parent_address: &IeeeAddress,
        child_address: &IeeeAddress,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center()
            || *parent_address == [0u8; 8]
            || *parent_address == BROADCAST_IEEE
            || *child_address == [0u8; 8]
            || *child_address == BROADCAST_IEEE
            || parent_short.0 == 0
            || parent_short.0 > 0xFFF7
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let mut command = [0u8; 9];
        command[0] = crate::frames::ApsCommandId::RemoveDevice as u8;
        command[1..].copy_from_slice(child_address);
        let local_ieee = self.nwk.nib().ieee_address;
        let material = self
            .next_installed_tc_link_key_material(parent_address)
            .ok_or(ApsStatus::SecurityFail)?;
        self.send_link_key_secured_command(
            parent_short,
            &local_ieee,
            &material.key,
            material.frame_counter,
            crate::security::KEY_ID_DATA_KEY,
            true,
            &command,
        )
        .await
        .map(|_| ())
    }

    /// Reply to Verify-Key.
    ///
    /// A successful response is protected by the verified key candidate.
    /// Failure without a matching key entry is sent APS-unencrypted, as
    /// required by R22 §4.4.8.1.3.
    pub async fn send_confirm_key(
        &mut self,
        destination: &IeeeAddress,
        status: u8,
        key_type: u8,
    ) -> Result<(), ApsStatus> {
        if *destination == [0u8; 8]
            || *destination == BROADCAST_IEEE
            || key_type != WIRE_KEY_TYPE_TC_LINK
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let destination_short = self
            .nwk
            .find_short_by_ieee(destination)
            .ok_or(ApsStatus::NoShortAddress)?;
        self.send_confirm_key_to(destination_short, destination, status, key_type)
            .await
    }

    /// Address-explicit form for a restored Trust Center device record.
    pub async fn send_confirm_key_to(
        &mut self,
        destination_short: ShortAddress,
        destination: &IeeeAddress,
        status: u8,
        key_type: u8,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center()
            || *destination == [0u8; 8]
            || *destination == BROADCAST_IEEE
            || key_type != WIRE_KEY_TYPE_TC_LINK
            || destination_short.0 == 0
            || destination_short.0 > 0xFFF7
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let mut command = [0u8; 11];
        command[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        command[1] = status;
        command[2] = key_type;
        command[3..].copy_from_slice(destination);

        let result = if status == ApsStatus::Success as u8 {
            let local_ieee = self.nwk.nib().ieee_address;
            let material = self
                .next_installed_tc_link_key_material(destination)
                .ok_or(ApsStatus::SecurityFail)?;
            self.send_link_key_secured_command(
                destination_short,
                &local_ieee,
                &material.key,
                material.frame_counter,
                crate::security::KEY_ID_DATA_KEY,
                true,
                &command,
            )
            .await
        } else {
            self.send_unsecured_aps_command(destination_short, &command)
                .await
        };

        // A floor committed under the confirmed key itself is kept: lowering
        // it would re-admit replays of frames already accepted with this key.
        // Only a floor inherited from the previous key value is reset.
        if result.is_ok() {
            self.security.reset_stale_incoming_floor(
                destination,
                crate::security::ApsKeyType::TrustCenterLinkKey,
            );
        }
        result.map(|_| ())
    }

    /// Deliver the initial network key either directly to a local child or in
    /// an APS Tunnel command through the joining child's parent.
    pub async fn send_initial_network_key(
        &mut self,
        parent_address: &IeeeAddress,
        child_short_address: ShortAddress,
        child_address: &IeeeAddress,
        network_key: &[u8; 16],
        key_sequence: u8,
    ) -> Result<(), ApsStatus> {
        let local_ieee = self.nwk.nib().ieee_address;
        let parent_short = if *parent_address == local_ieee {
            ShortAddress::COORDINATOR
        } else {
            self.nwk
                .find_short_by_ieee(parent_address)
                .ok_or(ApsStatus::NoShortAddress)?
        };
        self.send_initial_network_key_to(
            parent_short,
            parent_address,
            child_short_address,
            child_address,
            network_key,
            key_sequence,
        )
        .await
    }

    /// Address-explicit initial Network-Key transport for restored TC state.
    pub async fn send_initial_network_key_to(
        &mut self,
        parent_short: ShortAddress,
        parent_address: &IeeeAddress,
        child_short_address: ShortAddress,
        child_address: &IeeeAddress,
        network_key: &[u8; 16],
        key_sequence: u8,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center()
            || *child_address == [0u8; 8]
            || *child_address == BROADCAST_IEEE
            || child_short_address.0 == 0
            || child_short_address.0 > 0xFFF7
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let local_ieee = self.nwk.nib().ieee_address;
        if *parent_address == local_ieee {
            return self
                .send_transport_key(
                    child_short_address,
                    child_address,
                    WIRE_KEY_TYPE_NETWORK,
                    network_key,
                    key_sequence,
                    &local_ieee,
                )
                .await;
        }

        if parent_short.0 == 0 || parent_short.0 > 0xFFF7 {
            return Err(ApsStatus::InvalidParameter);
        }
        let material = self
            .next_installed_tc_link_key_material(child_address)
            .ok_or(ApsStatus::SecurityFail)?;
        let key_transport_key = crate::Secret(
            crate::security::derive_key_transport_key_with(self.nwk.mac_mut(), &material.key)
                .ok_or(ApsStatus::SecurityFail)?,
        );

        let mut transport_command = crate::Secret::<35>::zeroed();
        transport_command[0] = crate::frames::ApsCommandId::TransportKey as u8;
        transport_command[1] = WIRE_KEY_TYPE_NETWORK;
        transport_command[2..18].copy_from_slice(network_key);
        transport_command[18] = key_sequence;
        transport_command[19..27].copy_from_slice(child_address);
        transport_command[27..35].copy_from_slice(&local_ieee);

        let inner_counter = self.next_aps_counter();
        let mut tunneled_frame = [0u8; 64];
        let tunneled_len = build_tc_secured_command_frame_with(
            self.nwk.mac_mut(),
            &self.security,
            &key_transport_key,
            &local_ieee,
            inner_counter,
            material.frame_counter,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &transport_command[..],
            &mut tunneled_frame,
        )
        .ok_or(ApsStatus::SecurityFail)?;

        let mut tunnel_command = [0u8; 73];
        tunnel_command[0] = crate::frames::ApsCommandId::Tunnel as u8;
        tunnel_command[1..9].copy_from_slice(child_address);
        tunnel_command[9..9 + tunneled_len].copy_from_slice(&tunneled_frame[..tunneled_len]);
        self.send_unsecured_aps_command(parent_short, &tunnel_command[..9 + tunneled_len])
            .await
            .map(|_| ())
    }

    /// Transport an application link key to one endpoint of the requested
    /// pair. The descriptor names the *other* endpoint, never the Trust
    /// Center itself.
    pub async fn send_application_link_key(
        &mut self,
        destination: &IeeeAddress,
        partner: &IeeeAddress,
        key: &[u8; 16],
        initiator: bool,
    ) -> Result<(), ApsStatus> {
        if *destination == [0u8; 8]
            || *destination == BROADCAST_IEEE
            || *partner == [0u8; 8]
            || *partner == BROADCAST_IEEE
            || destination == partner
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let destination_short = self
            .nwk
            .find_short_by_ieee(destination)
            .ok_or(ApsStatus::NoShortAddress)?;
        self.send_application_link_key_to(destination_short, destination, partner, key, initiator)
            .await
    }

    /// Address-explicit application-key transport for a restored TC record.
    pub async fn send_application_link_key_to(
        &mut self,
        destination_short: ShortAddress,
        destination: &IeeeAddress,
        partner: &IeeeAddress,
        key: &[u8; 16],
        initiator: bool,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center()
            || *destination == [0u8; 8]
            || *destination == BROADCAST_IEEE
            || *partner == [0u8; 8]
            || *partner == BROADCAST_IEEE
            || destination == partner
            || destination_short.0 == 0
            || destination_short.0 > 0xFFF7
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let material = self
            .next_installed_tc_link_key_material(destination)
            .ok_or(ApsStatus::SecurityFail)?;
        let key_load_key = crate::Secret(
            crate::security::derive_key_load_key_with(self.nwk.mac_mut(), &material.key)
                .ok_or(ApsStatus::SecurityFail)?,
        );
        let mut command = crate::Secret::<27>::zeroed();
        command[0] = crate::frames::ApsCommandId::TransportKey as u8;
        command[1] = WIRE_KEY_TYPE_APPLICATION_LINK;
        command[2..18].copy_from_slice(key);
        command[18..26].copy_from_slice(partner);
        command[26] = u8::from(initiator);
        let local_ieee = self.nwk.nib().ieee_address;
        self.send_link_key_secured_command(
            destination_short,
            &local_ieee,
            &key_load_key,
            material.frame_counter,
            crate::security::KEY_ID_KEY_LOAD,
            true,
            &command[..],
        )
        .await
        .map(|_| ())
    }

    /// Whether this device is the configured centralized Trust Center.
    pub fn is_trust_center(&self) -> bool {
        centralized_trust_center(self.aib.aps_trust_center_address)
            == Some(self.nwk.nib().ieee_address)
    }

    /// Deliver an Update-Device indication locally when the Trust Center is
    /// itself the joining device's parent.
    #[cfg(feature = "router")]
    pub fn indicate_local_update_device(
        &mut self,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: crate::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center()
            || device_address == [0u8; 8]
            || device_address == [0xFFu8; 8]
            || device_address == self.nwk.nib().ieee_address
            || device_short_address.0 == 0
            || device_short_address.0 > 0xFFF7
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let indication = crate::apsme::ApsmeSecurityIndication::UpdateDevice(
            crate::apsme::ApsmeUpdateDeviceIndication {
                source_address: self.nwk.nib().ieee_address,
                device_address,
                device_short_address,
                status,
            },
        );
        if self.queue_security_indication(indication) {
            Ok(())
        } else {
            Err(ApsStatus::TableFull)
        }
    }

    /// Return and clear the parsed Trust Center / parent security indication.
    #[cfg(feature = "router")]
    pub fn take_pending_security_indication(
        &mut self,
    ) -> Option<crate::apsme::ApsmeSecurityIndication> {
        self.pending_security_indication.take()
    }

    /// Whether an upper layer must durably apply the returned security
    /// indication before its replay floor and incoming APS ACK may commit.
    #[cfg(feature = "router")]
    pub const fn security_indication_persistence_pending(&self) -> bool {
        self.pending_security_indication_persistence
    }

    #[cfg(feature = "router")]
    pub const fn pending_security_indication_replay(
        &self,
    ) -> Option<crate::security::ApsReplayCounter> {
        self.pending_security_indication_replay
    }

    /// Commit the volatile replay floor after the upper-layer journal write.
    #[cfg(feature = "router")]
    pub fn complete_security_indication_persistence(&mut self) {
        if let Some(replay) = self.pending_security_indication_replay.take() {
            self.security.commit_replay_counter(replay);
        }
        self.pending_security_indication_persistence = false;
    }

    /// Return and clear the APS Tunnel command captured during receive.
    #[cfg(any(feature = "router", test))]
    pub fn take_pending_tunnel(&mut self) -> Option<PendingApsTunnel> {
        self.pending_tunnel.take()
    }

    /// Forward one tunneled APS command to its joining child.
    ///
    /// The tunneled APDU remains APS-encrypted end to end. Only the outer
    /// Tunnel command used the active network key; the child-facing NWK frame
    /// must be unsecured because the child does not know that key yet.
    #[cfg(any(feature = "router", test))]
    pub async fn forward_tunnel(&mut self, tunnel: &PendingApsTunnel) -> Result<(), ApsStatus> {
        let destination = self
            .nwk
            .known_child_by_ieee(&tunnel.destination)
            .ok_or(ApsStatus::NoShortAddress)?;
        let radius = self.nwk.nib().max_depth.saturating_mul(2);
        self.nwk
            .nlde_data_request(destination, radius, tunnel.frame(), false, false)
            .await
            .map(|_| ())
            .map_err(nwk_status_to_aps)
    }

    /// Forward a committed update to one authenticated Rx-off child.
    ///
    /// R22 §4.4.2.3 and §4.4.10: the descriptor names the Trust Center, but
    /// this parent originates the unicast using NWK security only, with APS
    /// ACK-request zero. The runtime owns durable intent and the bounded
    /// distribution window. Queue admission is not a delivery confirmation;
    /// NWK reports the tagged transaction after an actual MAC data poll.
    #[cfg(feature = "router")]
    pub async fn forward_network_key_update(
        &mut self,
        child: ShortAddress,
        child_ieee: &IeeeAddress,
        sequence: u8,
    ) -> Result<(), ApsStatus> {
        let tc = centralized_trust_center(self.aib.aps_trust_center_address)
            .ok_or(ApsStatus::InvalidParameter)?;
        if self.nwk.known_child_by_ieee(child_ieee) != Some(child)
            || !self.nwk.child_is_authorized(child_ieee)
            || !self
                .nwk
                .neighbor_table()
                .children()
                .any(|entry| entry.network_address == child && !entry.rx_on_when_idle)
        {
            return Err(ApsStatus::InvalidParameter);
        }
        let entry = self
            .nwk
            .security()
            .staged_key()
            .or_else(|| self.nwk.security().active_key())
            .filter(|entry| entry.seq_number == sequence)
            .ok_or(ApsStatus::SecurityFail)?;
        let mut frame = [0u8; 37];
        // APS command header: unicast, unencrypted, ACK-request=0.
        frame[0] = ApsFrameType::Command as u8;
        frame[2] = crate::frames::ApsCommandId::TransportKey as u8;
        frame[3] = WIRE_KEY_TYPE_NETWORK;
        frame[4..20].copy_from_slice(&entry.key);
        frame[20] = sequence;
        // The NWK destination is this child, but R22 §4.4.2.3 preserves the
        // original zero descriptor destination and the originating TC source.
        frame[21..29].copy_from_slice(&BROADCAST_NETWORK_KEY_DESTINATION);
        frame[29..37].copy_from_slice(&tc);
        frame[1] = self.next_aps_counter();
        self.nwk
            .send_network_key_update_to_child(child, &frame, sequence)
            .await
            .map(|_| ())
            .map_err(nwk_status_to_aps)
    }

    /// Build and send an APSME-REQUEST-KEY to the Trust Center.
    ///
    /// After receiving the NWK key via Transport-Key, the device must request
    /// a unique TC link key. Z2M requires this within ~10s of joining.
    pub async fn send_request_key(&mut self, tc_addr: ShortAddress) -> Result<(), ApsStatus> {
        if centralized_trust_center(self.aib.aps_trust_center_address).is_none() {
            return Err(ApsStatus::InvalidParameter);
        }
        log::info!("[APS] Sending APSME-REQUEST-KEY to TC 0x{:04X}", tc_addr.0);
        let local_ieee = self.nwk.nib().ieee_address;
        let command = [
            crate::frames::ApsCommandId::RequestKey as u8, // 0x08
            0x04,                                          // key_type = TC Link Key
        ];
        let material = self
            .next_current_tc_link_key_material()
            .ok_or(ApsStatus::SecurityFail)?;
        self.send_link_key_secured_command(
            tc_addr,
            &local_ieee,
            &material.key,
            material.frame_counter,
            crate::security::KEY_ID_DATA_KEY,
            true,
            &command,
        )
        .await
        .map(|_aps_counter| ())
    }

    /// Build and send an APSME-TRANSPORT-KEY command frame.
    ///
    /// A router on a distributed-security network uses the product-specific
    /// distributed global link key and names the command source as
    /// `0xffffffffffffffff`, while the APS nonce still carries the router's
    /// real IEEE address.
    #[cfg(feature = "router")]
    pub async fn send_distributed_network_key(
        &mut self,
        child_short_address: ShortAddress,
        child_address: &IeeeAddress,
        network_key: &[u8; 16],
        key_sequence: u8,
    ) -> Result<(), ApsStatus> {
        if self.nwk.device_type() != zigbee_nwk::DeviceType::Router
            || self.aib.aps_trust_center_address != BROADCAST_IEEE
            || *child_address == [0u8; 8]
            || *child_address == BROADCAST_IEEE
            || self.nwk.known_child_by_ieee(child_address) != Some(child_short_address)
            || self.nwk.child_is_authorized(child_address)
        {
            return Err(ApsStatus::InvalidParameter);
        }

        let base_key = self
            .security
            .distributed_security_link_key()
            .copied()
            .ok_or(ApsStatus::SecurityFail)?;
        let key_transport_key =
            crate::security::derive_key_transport_key_with(self.nwk.mac_mut(), &base_key)
                .ok_or(ApsStatus::SecurityFail)?;
        let frame_counter = self
            .next_default_tc_link_key_frame_counter()
            .ok_or(ApsStatus::SecurityFail)?;
        let local_ieee = self.nwk.nib().ieee_address;

        let mut command = crate::Secret::<35>::zeroed();
        command[0] = crate::frames::ApsCommandId::TransportKey as u8;
        command[1] = WIRE_KEY_TYPE_NETWORK;
        command[2..18].copy_from_slice(network_key);
        command[18] = key_sequence;
        command[19..27].copy_from_slice(child_address);
        command[27..35].copy_from_slice(&BROADCAST_IEEE);

        self.send_link_key_secured_command(
            child_short_address,
            &local_ieee,
            &key_transport_key,
            frame_counter,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command[..],
        )
        .await
        .map(|_| ())
    }

    /// Build and send an APSME-TRANSPORT-KEY command frame.
    pub async fn send_transport_key(
        &mut self,
        dst: ShortAddress,
        dst_ieee: &IeeeAddress,
        key_type: u8,
        key: &[u8; 16],
        key_seq_number: u8,
        src_ieee: &IeeeAddress,
    ) -> Result<(), ApsStatus> {
        log::info!(
            "[APS] Sending Transport-Key to 0x{:04X} type={key_type}",
            dst.0
        );
        let mut payload = crate::Secret::<35>::zeroed();
        payload[0] = crate::frames::ApsCommandId::TransportKey as u8;
        payload[1] = key_type;
        payload[2..18].copy_from_slice(key);
        let broadcast_network_key = key_type == 0x01 && *dst_ieee == BROADCAST_IEEE;
        let payload_len = match key_type {
            0x01 => {
                payload[18] = key_seq_number;
                payload[19..27].copy_from_slice(if broadcast_network_key {
                    &BROADCAST_NETWORK_KEY_DESTINATION
                } else {
                    dst_ieee
                });
                payload[27..35].copy_from_slice(src_ieee);
                35
            }
            0x03 => {
                payload[18..26].copy_from_slice(dst_ieee);
                payload[26] = 0;
                27
            }
            0x04 => {
                payload[18..26].copy_from_slice(dst_ieee);
                payload[26..34].copy_from_slice(src_ieee);
                34
            }
            _ => return Err(ApsStatus::InvalidParameter),
        };
        if broadcast_network_key {
            if !self.is_trust_center() {
                return Err(ApsStatus::InvalidParameter);
            }
            return self
                .send_unsecured_aps_command(ShortAddress::BROADCAST, &payload[..payload_len])
                .await
                .map(|_| ());
        }

        let material = self
            .next_link_key_material_for(dst_ieee)
            .ok_or(ApsStatus::SecurityFail)?;
        let (security_key, key_identifier) = if key_type == 0x01 {
            (
                crate::Secret(
                    crate::security::derive_key_transport_key_with(
                        self.nwk.mac_mut(),
                        &material.key,
                    )
                    .ok_or(ApsStatus::SecurityFail)?,
                ),
                crate::security::KEY_ID_KEY_TRANSPORT,
            )
        } else {
            (
                crate::Secret(
                    crate::security::derive_key_load_key_with(self.nwk.mac_mut(), &material.key)
                        .ok_or(ApsStatus::SecurityFail)?,
                ),
                crate::security::KEY_ID_KEY_LOAD,
            )
        };
        let joining_child = key_type == 0x01
            && self.nwk.known_child_by_ieee(dst_ieee).is_some()
            && !self.nwk.child_is_authorized(dst_ieee);
        let local_ieee = self.nwk.nib().ieee_address;
        self.send_link_key_secured_command(
            dst,
            &local_ieee,
            &security_key,
            material.frame_counter,
            key_identifier,
            !joining_child,
            &payload[..payload_len],
        )
        .await
        .map(|_aps_counter| ())
    }

    /// Build and send an APSME-SWITCH-KEY command frame.
    pub async fn send_switch_key(
        &mut self,
        dst: ShortAddress,
        dst_ieee: &IeeeAddress,
        key_seq_number: u8,
    ) -> Result<(), ApsStatus> {
        if !self.is_trust_center() {
            return Err(ApsStatus::InvalidParameter);
        }
        log::info!(
            "[APS] Sending Switch-Key to 0x{:04X} seq={key_seq_number}",
            dst.0
        );
        // cmd_id(1) + key_seq(1)
        let payload = [crate::frames::ApsCommandId::SwitchKey as u8, key_seq_number];
        if *dst_ieee == BROADCAST_IEEE {
            return self
                .send_unsecured_aps_command(ShortAddress::BROADCAST_RX_ON_WHEN_IDLE, &payload)
                .await
                .map(|_| ());
        }
        let local_ieee = self.nwk.nib().ieee_address;
        let material = self
            .next_link_key_material_for(dst_ieee)
            .ok_or(ApsStatus::SecurityFail)?;
        self.send_link_key_secured_command(
            dst,
            &local_ieee,
            &material.key,
            material.frame_counter,
            crate::security::KEY_ID_DATA_KEY,
            true,
            &payload,
        )
        .await
        .map(|_aps_counter| ())
    }

    /// Build and send an APSME-VERIFY-KEY command frame.
    pub async fn send_verify_key(
        &mut self,
        dst: ShortAddress,
        src_ieee: &IeeeAddress,
        key_type: u8,
        hash: &[u8; 16],
    ) -> Result<(), ApsStatus> {
        log::info!(
            "[APS] Sending Verify-Key to 0x{:04X} type={key_type}",
            dst.0
        );
        let payload = build_verify_key_command(src_ieee, key_type, hash);
        // R22 §4.4.10 requires every APS command frame to clear ACK Request;
        // Confirm-Key, not an APS acknowledgement, carries the Trust Center's
        // verification result.
        let aps_counter = self.send_unsecured_aps_command(dst, &payload).await?;
        self.security_handshake_stats.last_verify_key_frame_counter = 0;
        self.security_handshake_stats.last_verify_key_aps_counter = aps_counter;
        self.security_handshake_stats.verify_key_sent = self
            .security_handshake_stats
            .verify_key_sent
            .wrapping_add(1);
        Ok(())
    }

    /// Send APSME-VERIFY-KEY using the installed per-device Trust Center link
    /// key. BDB calls this only after Transport-Key installed that exact key;
    /// falling back here would hash with the wrong security state. The
    /// resulting Verify-Key command itself is APS-unencrypted as required by
    /// R22.
    pub async fn send_tc_verify_key(&mut self, tc_addr: ShortAddress) -> Result<(), ApsStatus> {
        let local_ieee = self.nwk.nib().ieee_address;
        let tc_ieee =
            nonzero_ieee(self.aib.aps_trust_center_address).ok_or(ApsStatus::SecurityFail)?;
        let tc_key = self
            .security
            .find_key(&tc_ieee, crate::security::ApsKeyType::TrustCenterLinkKey)
            .map(|entry| entry.key)
            .ok_or(ApsStatus::SecurityFail)?;
        let hash = crate::security::derive_verify_key_hash_with(self.nwk.mac_mut(), &tc_key)
            .ok_or(ApsStatus::SecurityFail)?;
        self.security_handshake_stats.last_verify_key_trust_center = tc_ieee;
        self.send_verify_key(tc_addr, &local_ieee, WIRE_KEY_TYPE_TC_LINK, &hash)
            .await
    }
}

//! Incoming APS security commands: Confirm/Update Device/Remove Device/
//! Request/Verify/Switch Key, Transport Key and Tunnel.

use super::*;

// ── APSDE-DATA service implementation ───────────────────────────

/// Whether the JoinerTLVs an R23 parent appends to Update-Device (R23
/// §4.4.11.2.5) pass the general TLV rules (Annex I.2). Their content is not
/// used here.
#[cfg(feature = "router")]
fn joiner_tlvs_well_formed(tlvs: &[u8]) -> bool {
    if !complete_tlvs(tlvs, false) {
        return false;
    }
    let mut rest = tlvs;
    while let Some((tag, value, next)) = split_tlv(rest) {
        if is_encapsulation_tlv(tag) && !complete_tlvs(value, true) {
            return false;
        }
        rest = next;
    }
    true
}

/// Whether `tlvs` is nothing but complete TLVs, none of them twice except the
/// Manufacturer Specific one (Annex I.2.1). An encapsulation TLV may not
/// contain another one (Annex I.2.6).
#[cfg(feature = "router")]
fn complete_tlvs(tlvs: &[u8], encapsulated: bool) -> bool {
    const MANUFACTURER_SPECIFIC: u8 = 64;
    let mut seen = [0u8; 32];
    let mut rest = tlvs;
    while !rest.is_empty() {
        let Some((tag, _, next)) = split_tlv(rest) else {
            return false;
        };
        let (byte, bit) = (usize::from(tag / 8), 1 << (tag % 8));
        if seen[byte] & bit != 0 && tag != MANUFACTURER_SPECIFIC
            || encapsulated && is_encapsulation_tlv(tag)
        {
            return false;
        }
        seen[byte] |= bit;
        rest = next;
    }
    true
}

/// Tag, value and what follows of the first TLV; the length octet is one less
/// than the length of the value (Annex I.1).
#[cfg(feature = "router")]
fn split_tlv(tlvs: &[u8]) -> Option<(u8, &[u8], &[u8])> {
    let [tag, length, rest @ ..] = tlvs else {
        return None;
    };
    let (value, next) = rest.split_at_checked(usize::from(*length) + 1)?;
    Some((*tag, value, next))
}

/// Joiner Encapsulation and Beacon Appendix Encapsulation.
#[cfg(feature = "router")]
fn is_encapsulation_tlv(tag: u8) -> bool {
    matches!(tag, 72 | 73)
}

impl<M: MacDriver> ApsLayer<M> {
    /// Handle an incoming APS Confirm-Key command (R21+ §4.7.3.6).
    ///
    /// A Confirm-Key is the Trust Center's verdict on the unique Trust Center
    /// link key, and the BDB state machine treats that verdict as a security
    /// predicate: a rejection is a hard failure that leaves the network. So
    /// only a frame that *proves* it came from the Trust Center may move any
    /// of the exchange counters. That requires all of:
    ///
    /// - APS security applied, decrypted and MIC-verified with the Data key
    ///   identifier, and **not** under the globally known ZigBeeAlliance09 key
    ///   (a default-key Confirm-Key proves nothing and is never accepted);
    /// - the frame carried NWK security with an identified source, once a
    ///   network key is active;
    /// - the NWK source is the centralized Trust Center at 0x0000 and the APS
    ///   security source is the configured Trust Center IEEE address;
    /// - the payload parses, names the Trust Center link key type and is
    ///   addressed to this device's own IEEE address.
    ///
    /// Anything else — unsecured, forged, malformed, someone else's
    /// Confirm-Key — is counted in
    /// [`ApsSecurityHandshakeStats::confirm_key_ignored`] and otherwise has no
    /// effect. Without that separation an attacker who never held the unique
    /// key could forge a rejection and force this device off the network, and
    /// could equally suppress the acknowledgement-gated compatibility path by
    /// moving `confirm_key_received`.
    pub(super) fn handle_confirm_key(
        &mut self,
        data: &[u8],
        nwk_src: ShortAddress,
        security: IncomingCommandSecurity,
        aps_used_default_link_key: bool,
    ) {
        let Some(command) = parse_confirm_key_command(data) else {
            log::warn!(
                "[APS] ignoring malformed Confirm-Key from 0x{:04X}",
                nwk_src.0
            );
            self.note_ignored_confirm_key();
            return;
        };

        let authenticated = security.aps_secured
            && !aps_used_default_link_key
            && security.aps_key_identifier == Some(crate::security::KEY_ID_DATA_KEY)
            && nwk_src == ShortAddress::COORDINATOR
            // A Confirm-Key only ever arrives after the network key is in
            // place, so it must be NWK-secured by an identified sender too.
            // NWK security is hop by hop, so that sender is the last relay,
            // not necessarily the Trust Center — the APS MIC below is what
            // binds the frame to the Trust Center.
            && (security.nwk_authenticated() || self.nwk.security().active_key().is_none())
            && centralized_trust_center(self.aib.aps_trust_center_address).is_some()
            && security.aps_source == centralized_trust_center(self.aib.aps_trust_center_address)
            && command.key_type == WIRE_KEY_TYPE_TC_LINK
            && command.destination == self.nwk.nib().ieee_address;

        if !authenticated {
            log::warn!(
                "[APS] ignoring unauthenticated Confirm-Key from 0x{:04X} (aps_secured={} \
                 default_key={} key_id={:?})",
                nwk_src.0,
                security.aps_secured,
                aps_used_default_link_key,
                security.aps_key_identifier,
            );
            self.note_ignored_confirm_key();
            return;
        }

        let stats = &mut self.security_handshake_stats;
        stats.confirm_key_received = stats.confirm_key_received.wrapping_add(1);
        stats.last_confirm_key_source = nwk_src.0;
        stats.last_confirm_key_source_ieee = security.aps_source.unwrap_or([0u8; 8]);
        stats.last_confirm_key_key_identifier = security.aps_key_identifier.unwrap_or(0xFF);
        stats.last_confirm_key_aps_secured = security.aps_secured;
        stats.last_confirm_key_nwk_secured = security.nwk_secured;
        stats.last_confirm_key_status = command.status;
        stats.last_confirm_key_type = command.key_type;
        stats.last_confirm_key_destination = command.destination;

        if command.status == 0x00 {
            stats.confirm_key_successes = stats.confirm_key_successes.wrapping_add(1);
            log::info!("[APS] Confirm-Key SUCCESS from the Trust Center");
        } else {
            // An authenticated refusal under the negotiated unique key stays a
            // hard failure for the BDB exchange.
            stats.confirm_key_rejections = stats.confirm_key_rejections.wrapping_add(1);
            log::warn!(
                "[APS] Confirm-Key rejected by the Trust Center: status=0x{:02X}",
                command.status
            );
        }
    }

    /// Record a Confirm-Key that never authenticated, without touching any
    /// counter the BDB exchange reads.
    fn note_ignored_confirm_key(&mut self) {
        let stats = &mut self.security_handshake_stats;
        stats.confirm_key_ignored = stats.confirm_key_ignored.wrapping_add(1);
    }

    pub(super) fn ignore_security_command(&mut self) {
        self.security_handshake_stats.security_commands_ignored = self
            .security_handshake_stats
            .security_commands_ignored
            .saturating_add(1);
    }

    #[cfg(feature = "router")]
    pub(super) fn queue_security_indication(
        &mut self,
        indication: crate::apsme::ApsmeSecurityIndication,
    ) -> bool {
        #[cfg(feature = "router")]
        {
            if self.pending_security_indication.is_some() {
                self.security_handshake_stats.security_indications_dropped = self
                    .security_handshake_stats
                    .security_indications_dropped
                    .saturating_add(1);
                return false;
            }
            self.pending_security_indication = Some(indication);
            self.pending_security_indication_persistence = true;
            true
        }
        #[cfg(not(feature = "router"))]
        {
            let _ = indication;
            self.security_handshake_stats.security_indications_dropped = self
                .security_handshake_stats
                .security_indications_dropped
                .saturating_add(1);
            false
        }
    }

    fn authenticated_command_source(
        &mut self,
        security: IncomingCommandSecurity,
    ) -> Option<IeeeAddress> {
        // APS security authenticates the end-to-end command originator. NWK
        // security only proves that the last relay holds the network key, so
        // the auxiliary header source is a relay for any multi-hop frame; the
        // command source is the NWK header source (the originator).
        let source = if security.aps_secured {
            security.aps_source
        } else {
            security.nwk_originator
        };
        let Some(source) = source else {
            self.ignore_security_command();
            return None;
        };
        if !security.nwk_authenticated() || source == [0u8; 8] || source == [0xFFu8; 8] {
            self.ignore_security_command();
            return None;
        }
        Some(source)
    }

    /// IEEE address of the NWK originator (`nwk_src`): the NWK header
    /// extended source when supplied, otherwise the neighbour table entry for
    /// the short address, otherwise — for 0x0000 — the centralized Trust
    /// Center. `None` when the originator cannot be identified; the NWK
    /// auxiliary-header source (last hop) is never substituted.
    pub(super) fn nwk_originator(
        &self,
        nwk_src: ShortAddress,
        nwk_security: IncomingNwkSecurity,
    ) -> Option<IeeeAddress> {
        nwk_security
            .originator
            .or_else(|| self.nwk.find_ieee_by_short(nwk_src))
            .or_else(|| {
                (nwk_src == ShortAddress::COORDINATOR)
                    .then(|| centralized_trust_center(self.aib.aps_trust_center_address))
                    .flatten()
            })
            .and_then(nonzero_ieee)
            .filter(|address| *address != BROADCAST_IEEE)
    }

    fn has_unique_trust_center_link_key(&self, source: &IeeeAddress) -> bool {
        let default_key = *self.security.default_tc_link_key();
        self.security
            .find_key(source, crate::security::ApsKeyType::TrustCenterLinkKey)
            .is_some_and(|entry| entry.key != default_key)
    }

    fn valid_data_key_security(
        &mut self,
        source: IeeeAddress,
        security: IncomingCommandSecurity,
        aps_required: bool,
    ) -> bool {
        if !security.aps_secured {
            if aps_required {
                self.ignore_security_command();
                return false;
            }
            return true;
        }
        let valid = security.aps_source == Some(source)
            && security.aps_key_identifier == Some(crate::security::KEY_ID_DATA_KEY)
            && (!self.has_unique_trust_center_link_key(&source)
                || !security.aps_used_default_link_key);
        if !valid {
            self.ignore_security_command();
        }
        valid
    }

    #[cfg(feature = "router")]
    pub(super) fn handle_update_device(&mut self, data: &[u8], security: IncomingCommandSecurity) {
        if !self.is_trust_center() {
            self.ignore_security_command();
            return;
        }
        let Some(source_address) = self.authenticated_command_source(security) else {
            return;
        };
        let aps_required = self.has_unique_trust_center_link_key(&source_address);
        let well_formed =
            data.len() == 11 || data.len() > 11 && joiner_tlvs_well_formed(&data[11..]);
        if !self.valid_data_key_security(source_address, security, aps_required) || !well_formed {
            if !well_formed {
                self.ignore_security_command();
            }
            return;
        }

        let mut device_address = [0u8; 8];
        device_address.copy_from_slice(&data[..8]);
        let device_short_address = ShortAddress(u16::from_le_bytes([data[8], data[9]]));
        let Some(status) = crate::apsme::ApsUpdateDeviceStatus::from_u8(data[10]) else {
            self.ignore_security_command();
            return;
        };
        if device_address == [0u8; 8]
            || device_address == [0xFFu8; 8]
            || device_address == self.nwk.nib().ieee_address
            || device_short_address.0 == 0
            || device_short_address.0 > 0xFFF7
        {
            self.ignore_security_command();
            return;
        }

        self.queue_security_indication(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
            crate::apsme::ApsmeUpdateDeviceIndication {
                source_address,
                device_address,
                device_short_address,
                status,
            },
        ));
    }

    pub(super) fn handle_remove_device(&mut self, data: &[u8], security: IncomingCommandSecurity) {
        let Some(source_address) = self.authenticated_command_source(security) else {
            return;
        };
        let trust_center = self.aib.aps_trust_center_address;
        if data.len() != 8
            || source_address != trust_center
            || !self.valid_data_key_security(source_address, security, true)
        {
            if data.len() != 8 || source_address != trust_center {
                self.ignore_security_command();
            }
            return;
        }

        let mut child_address = [0u8; 8];
        child_address.copy_from_slice(data);
        if child_address == self.nwk.nib().ieee_address {
            self.pending_local_remove_device = true;
            return;
        }
        #[cfg(feature = "router")]
        {
            if self.nwk.known_child_by_ieee(&child_address).is_none() {
                self.ignore_security_command();
                return;
            }
            self.queue_security_indication(crate::apsme::ApsmeSecurityIndication::RemoveDevice(
                crate::apsme::ApsmeRemoveDeviceIndication {
                    source_address,
                    child_address,
                },
            ));
        }
        #[cfg(not(feature = "router"))]
        self.ignore_security_command();
    }

    #[cfg(feature = "router")]
    pub(super) fn handle_request_key(&mut self, data: &[u8], security: IncomingCommandSecurity) {
        if !self.is_trust_center() {
            self.ignore_security_command();
            return;
        }
        let Some(source_address) = self.authenticated_command_source(security) else {
            return;
        };
        if !self.valid_data_key_security(source_address, security, true) {
            return;
        }
        let Some(key_type) = data
            .first()
            .and_then(|value| crate::apsme::ApsRequestKeyType::from_u8(*value))
        else {
            self.ignore_security_command();
            return;
        };
        let partner_address = match key_type {
            crate::apsme::ApsRequestKeyType::TrustCenterLink if data.len() == 1 => None,
            crate::apsme::ApsRequestKeyType::ApplicationLink if data.len() == 9 => {
                let mut partner = [0u8; 8];
                partner.copy_from_slice(&data[1..9]);
                if partner == [0u8; 8] || partner == [0xFFu8; 8] {
                    self.ignore_security_command();
                    return;
                }
                Some(partner)
            }
            _ => {
                self.ignore_security_command();
                return;
            }
        };
        self.queue_security_indication(crate::apsme::ApsmeSecurityIndication::RequestKey(
            crate::apsme::ApsmeRequestKeyIndication {
                source_address,
                key_type,
                partner_address,
            },
        ));
    }

    #[cfg(feature = "router")]
    pub(super) fn handle_verify_key(&mut self, data: &[u8], security: IncomingCommandSecurity) {
        if !self.is_trust_center() {
            self.ignore_security_command();
            return;
        }
        if !security.nwk_authenticated()
            || security.aps_secured
            || data.len() != 25
            || data[0] != WIRE_KEY_TYPE_TC_LINK
        {
            self.ignore_security_command();
            return;
        }
        let mut declared_source = [0u8; 8];
        declared_source.copy_from_slice(&data[1..9]);
        if declared_source == [0; 8] || declared_source == BROADCAST_IEEE {
            self.ignore_security_command();
            return;
        }
        let mut hash = [0u8; 16];
        hash.copy_from_slice(&data[9..25]);
        self.queue_security_indication(crate::apsme::ApsmeSecurityIndication::VerifyKey(
            crate::apsme::ApsmeVerifyKeyIndication {
                // Verify-Key is NWK-only and can arrive through a relay.
                // The TC verifies the declared peer's key hash before admission.
                source_address: declared_source,
                key_type: data[0],
                hash,
            },
        ));
    }

    fn authenticated_trust_center_source(
        &self,
        src: ShortAddress,
        security: IncomingCommandSecurity,
    ) -> Option<IeeeAddress> {
        if security.aps_secured {
            let source = security.aps_source?;
            if let Some(configured) = centralized_trust_center(self.aib.aps_trust_center_address)
                && configured != source
            {
                return None;
            }
            return Some(source);
        }
        if src == ShortAddress::COORDINATOR && security.nwk_authenticated() {
            return centralized_trust_center(self.aib.aps_trust_center_address);
        }
        None
    }

    /// Handle an incoming APS Switch-Key command.
    ///
    /// Activates the network key with the specified sequence number.
    pub(super) fn handle_switch_key(
        &mut self,
        data: &[u8],
        src: ShortAddress,
        security: IncomingCommandSecurity,
    ) {
        if data.is_empty() {
            log::warn!("[APS] Switch-Key too short");
            return;
        }
        let trust_center = if self.aib.aps_trust_center_address == BROADCAST_IEEE
            || !security.nwk_authenticated()
        {
            None
        } else {
            self.authenticated_trust_center_source(src, security)
        };
        // R22 Table 4-6: APS encryption is not required, but extra APS
        // security is accepted only if it is a data key from the Trust Center
        // — never the well-known global key once a unique TC link key is
        // installed (the same rule as Remove-Device and Request-Key).
        let Some(trust_center) = trust_center else {
            log::warn!("[APS] rejecting unauthenticated Switch-Key command");
            self.ignore_security_command();
            return;
        };
        if !self.valid_data_key_security(trust_center, security, false) {
            log::warn!("[APS] rejecting Switch-Key secured with a non-data or global key");
            return;
        }
        let key_seq = data[0];
        if !self.nwk_mut().switch_active_network_key(key_seq) {
            log::warn!(
                "[APS] Switch-Key references unknown network key sequence {}",
                key_seq
            );
            return;
        }
        log::info!(
            "[APS] Switch-Key: activate key seq={} from 0x{:04X}",
            key_seq,
            src.0
        );
    }

    /// Handle an incoming APS Transport-Key command.
    ///
    /// Parses the key data and installs it into the appropriate security
    /// context (NWK key → NwkSecurity, link key → APS security table).
    pub(super) fn handle_transport_key(
        &mut self,
        data: &[u8],
        src: ShortAddress,
        security: IncomingCommandSecurity,
    ) {
        aps_diag!(
            "[APS] Transport-Key! {} bytes from 0x{:04X}",
            data.len(),
            src.0
        );
        if data.len() < 17 {
            aps_diag!("[APS] Transport-Key payload too short");
            return;
        }
        // Work on a local copy of the transported key and wipe it once the
        // command is handled, whichever branch returns (finding F14).
        let mut key = [0u8; 16];
        key.copy_from_slice(&data[1..17]);
        self.handle_transport_key_with(data, src, security, &key);
        zigbee_crypto::zeroize_key(&mut key);
    }

    fn handle_transport_key_with(
        &mut self,
        data: &[u8],
        src: ShortAddress,
        security: IncomingCommandSecurity,
        key: &crate::security::AesKey,
    ) {
        let key_type = data[0];
        aps_diag!("[APS] Transport-Key type={}", key_type);
        if self.nwk.security().active_key().is_some() && !security.nwk_authenticated() {
            log::warn!("[APS] rejecting Transport-Key without NWK authentication");
            return;
        }

        match key_type {
            0x01 | 0x05 => {
                // Standard / legacy high-security Network Key descriptor.
                if (security.aps_secured
                    && security.aps_key_identifier != Some(crate::security::KEY_ID_KEY_TRANSPORT))
                    || (!security.aps_secured && !security.nwk_authenticated())
                {
                    log::warn!("[APS] Transport-Key: invalid network-key protection");
                    return;
                }
                if data.len() < 34 {
                    log::warn!(
                        "[APS] Transport-Key: network-key descriptor too short ({} bytes)",
                        data.len()
                    );
                    return;
                }
                let key_seq = data[17];
                let mut destination_ieee = [0u8; 8];
                destination_ieee.copy_from_slice(&data[18..26]);
                let broadcast_update = destination_ieee == BROADCAST_NETWORK_KEY_DESTINATION;
                if destination_ieee != self.nwk.nib().ieee_address && !broadcast_update {
                    log::warn!("[APS] Transport-Key: network key is for another device");
                    return;
                }
                if broadcast_update
                    && (!security.nwk_authenticated() || self.nwk.security().active_key().is_none())
                {
                    log::warn!(
                        "[APS] Transport-Key: broadcast network-key update lacks NWK authentication"
                    );
                    return;
                }
                let mut tc_ieee = [0u8; 8];
                tc_ieee.copy_from_slice(&data[26..34]);
                let initial_key = self.nwk.security().active_key().is_none();
                if initial_key && key_type == 0x05 {
                    // There is no prior forwarding transaction to supersede.
                    // An unsupported initial key must not select a Trust Center
                    // or create a persistence obligation.
                    log::warn!("[APS] initial high-security Network Keys are unsupported");
                    return;
                }
                if !initial_key && self.aib.aps_trust_center_address == BROADCAST_IEEE {
                    log::warn!(
                        "[APS] Transport-Key: network-key updates are invalid in distributed security"
                    );
                    return;
                }
                let join_method = if tc_ieee == BROADCAST_IEEE {
                    if !initial_key
                        || broadcast_update
                        || !security.aps_secured
                        || !security.aps_used_distributed_link_key
                        || security.aps_used_default_link_key
                        || src != self.nwk.nib().parent_address
                    {
                        log::warn!(
                            "[APS] Transport-Key: invalid distributed-security key transport"
                        );
                        return;
                    }
                    self.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
                    Some(crate::NetworkKeyJoinMethod::DistributedSecurityGlobal)
                } else {
                    let Some(tc_ieee) = centralized_trust_center(tc_ieee) else {
                        log::warn!("[APS] Transport-Key: invalid Trust Center source");
                        return;
                    };
                    let Some(authenticated_tc) = self
                        .authenticated_trust_center_source(src, security)
                        .or_else(|| {
                            // A parent's child-facing update is a fresh NWK
                            // unicast, not an APS-authenticated TC-origin frame.
                            // Preserve the zero descriptor destination.
                            // This narrow interoperability exception is only
                            // for our configured parent and configured TC;
                            // arbitrary NWK origins cannot claim TC authority.
                            (!initial_key
                                && broadcast_update
                                && !security.aps_secured
                                && security.nwk_authenticated()
                                && src == self.nwk.nib().parent_address
                                && src.0 < 0xFFF8)
                                .then(|| {
                                    centralized_trust_center(self.aib.aps_trust_center_address)
                                })
                                .flatten()
                        })
                    else {
                        log::warn!("[APS] rejecting unauthenticated Transport-Key command");
                        return;
                    };
                    let source_mismatch =
                        security.aps_used_distributed_link_key || tc_ieee != authenticated_tc;
                    if source_mismatch {
                        log::warn!("[APS] Transport-Key: Trust Center source mismatch");
                        return;
                    }
                    self.aib_mut().aps_trust_center_address = tc_ieee;
                    initial_key.then_some(if security.aps_used_default_link_key {
                        crate::NetworkKeyJoinMethod::CentralizedPreconfiguredGlobal
                    } else {
                        crate::NetworkKeyJoinMethod::CentralizedKeyPair
                    })
                };
                // Any later authenticated standard/high-security Network-Key
                // transport supersedes the old forwarding transaction, even
                // if a new key cannot be installed. Never treat unsupported
                // high-security keys as standard Network Keys.
                #[cfg(feature = "router")]
                {
                    self.network_key_forwarding_intent =
                        Some(crate::NetworkKeyForwardingIntent::Stop);
                    if self.network_key_persistence_enabled {
                        self.pending_network_key_persistence = true;
                    }
                }
                if key_type == 0x05 {
                    log::warn!("[APS] high-security Network Keys are unsupported");
                    return;
                }
                aps_diag!("[APS] Installing NWK key seq={}", key_seq);
                if initial_key {
                    self.nwk_mut().security_mut().set_network_key(*key, key_seq);
                    let nib = self.nwk_mut().nib_mut();
                    nib.active_key_seq_number = key_seq;
                    nib.security_enabled = true;
                    self.network_key_join_method = join_method;
                    if self.network_key_persistence_enabled {
                        self.pending_network_key_persistence = true;
                    }
                    aps_diag!("[APS] NWK key installed");
                } else if !self
                    .nwk_mut()
                    .security_mut()
                    .stage_network_key(*key, key_seq)
                {
                    log::warn!(
                        "[APS] Transport-Key: sequence {} conflicts with the active key",
                        key_seq
                    );
                } else {
                    #[cfg(feature = "router")]
                    if broadcast_update {
                        self.network_key_forwarding_intent =
                            Some(crate::NetworkKeyForwardingIntent::Forward(key_seq));
                    }
                    if self.network_key_persistence_enabled {
                        self.pending_network_key_persistence = true;
                    }
                    aps_diag!("[APS] NWK key installed");
                }
            }
            0x03 => {
                // Application Link Key
                // Payload: key_type(1) + key(16) + partner_ieee(8) + initiator_flag(1)
                if !self.application_link_key_installation_enabled {
                    log::warn!(
                        "[APS] Transport-Key: application link keys require durable APS-table storage"
                    );
                    return;
                }
                let Some(authenticated_tc) = self.authenticated_trust_center_source(src, security)
                else {
                    log::warn!("[APS] rejecting unauthenticated Transport-Key command");
                    return;
                };
                if !security.aps_secured
                    || security.aps_key_identifier != Some(crate::security::KEY_ID_KEY_LOAD)
                    || centralized_trust_center(self.aib.aps_trust_center_address)
                        != Some(authenticated_tc)
                {
                    log::warn!("[APS] Transport-Key: invalid application-key protection");
                    return;
                }
                if data.len() < 26 {
                    log::warn!(
                        "[APS] Transport-Key: App Link Key too short ({} bytes)",
                        data.len()
                    );
                    return;
                }
                let mut partner_ieee = [0u8; 8];
                partner_ieee.copy_from_slice(&data[17..25]);
                // An application link key is pairwise with a real remote
                // device: never the unassigned or broadcast IEEE address, and
                // never this device itself.
                if partner_ieee == [0u8; 8]
                    || partner_ieee == BROADCAST_IEEE
                    || partner_ieee == self.nwk.nib().ieee_address
                {
                    log::warn!(
                        "[APS] Transport-Key: invalid application-key partner {:02X?}",
                        partner_ieee
                    );
                    self.ignore_security_command();
                    return;
                }
                log::info!(
                    "[APS] Transport-Key: App Link Key from 0x{:04X}, partner={:02X?}",
                    src.0,
                    partner_ieee,
                );
                if self
                    .security()
                    .find_key(
                        &partner_ieee,
                        crate::security::ApsKeyType::ApplicationLinkKey,
                    )
                    .is_some_and(|existing| existing.key == *key)
                {
                    log::info!(
                        "[APS] Duplicate application link key retained for partner {:02X?}",
                        partner_ieee
                    );
                    return;
                }
                let entry = crate::security::ApsLinkKeyEntry {
                    partner_address: partner_ieee,
                    key: *key,
                    key_type: crate::security::ApsKeyType::ApplicationLinkKey,
                    outgoing_frame_counter: 0,
                    outgoing_frame_counter_limit: 0,
                    incoming_frame_counter: 0,
                    incoming_frame_counter_valid: false,
                };
                match self.security_mut().add_key(entry) {
                    Ok(()) => {
                        self.pending_application_key_persistence = true;
                        log::info!(
                            "[APS] Application link key installed for partner {:02X?}",
                            partner_ieee
                        );
                    }
                    Err(_) => log::error!(
                        "[APS] Application link key table full for partner {:02X?}",
                        partner_ieee
                    ),
                }
            }
            0x04 => {
                // Trust Center Link Key
                // Payload: key_type(1) + key(16) + dest_ieee(8) + src_ieee(8)
                if self.aib.aps_trust_center_address == BROADCAST_IEEE {
                    log::warn!(
                        "[APS] Transport-Key: Trust Center keys are invalid in distributed security"
                    );
                    return;
                }
                let Some(authenticated_tc) = self.authenticated_trust_center_source(src, security)
                else {
                    log::warn!("[APS] rejecting unauthenticated Transport-Key command");
                    return;
                };
                if !security.aps_secured
                    || security.aps_key_identifier != Some(crate::security::KEY_ID_KEY_LOAD)
                {
                    log::warn!("[APS] Transport-Key: invalid Trust Center key protection");
                    return;
                }
                if data.len() < 33 {
                    log::warn!(
                        "[APS] Transport-Key: TC Link Key too short ({} bytes)",
                        data.len()
                    );
                    return;
                }
                let mut destination_ieee = [0u8; 8];
                destination_ieee.copy_from_slice(&data[17..25]);
                if destination_ieee != self.nwk.nib().ieee_address {
                    log::warn!("[APS] Transport-Key: TC Link Key is for a different destination");
                    return;
                }
                let mut tc_ieee = [0u8; 8];
                tc_ieee.copy_from_slice(&data[25..33]);
                let Some(tc_ieee) = centralized_trust_center(tc_ieee) else {
                    log::warn!("[APS] Transport-Key: TC Link Key has no source IEEE");
                    return;
                };
                if tc_ieee != authenticated_tc {
                    log::warn!("[APS] Transport-Key: TC source address mismatch");
                    return;
                }
                log::info!(
                    "[APS] Transport-Key: TC Link Key from 0x{:04X}, TC IEEE={:02X?}",
                    src.0,
                    tc_ieee,
                );
                self.aib_mut().aps_trust_center_address = tc_ieee;
                // ZHA's Ember Trust Center commonly returns its current TCLK
                // rather than generating a new key. Request-Key has already
                // advanced the TC's incoming APS counter, so restarting the
                // replacement entry at zero makes Verify-Key look like a
                // replay. Carry the per-peer counter forward across rekeys.
                let nwk_counter = self.nwk.nib().outgoing_frame_counter;
                let prior = self
                    .security
                    .find_key(&tc_ieee, crate::security::ApsKeyType::TrustCenterLinkKey)
                    .map(|entry| {
                        (
                            entry.key,
                            entry.outgoing_frame_counter,
                            entry.outgoing_frame_counter_limit,
                            entry.incoming_frame_counter,
                            entry.incoming_frame_counter_valid,
                        )
                    });
                let (
                    outgoing_frame_counter,
                    outgoing_frame_counter_limit,
                    incoming_frame_counter,
                    incoming_frame_counter_valid,
                ) = match prior {
                    Some((prior_key, outgoing, limit, incoming, valid)) if prior_key == *key => {
                        (outgoing, limit, incoming, valid)
                    }
                    _ => {
                        let current = nwk_counter;
                        (current, current, 0, false)
                    }
                };
                let entry = crate::security::ApsLinkKeyEntry {
                    partner_address: tc_ieee,
                    key: *key,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    outgoing_frame_counter,
                    outgoing_frame_counter_limit,
                    incoming_frame_counter,
                    incoming_frame_counter_valid,
                };
                if self.security_mut().add_key(entry).is_err() {
                    log::warn!("[APS] Transport-Key: APS key table is full");
                }
            }
            _ => {
                log::debug!("[APS] Transport-Key: unknown key_type=0x{:02X}", key_type,);
            }
        }
    }

    #[cfg(feature = "router")]
    pub(super) fn handle_tunnel(
        &mut self,
        data: &[u8],
        src: ShortAddress,
        nwk_security: bool,
        aps_secured: bool,
    ) {
        if !nwk_security || aps_secured || src != ShortAddress::COORDINATOR {
            log::warn!(
                "[APS] Rejecting Tunnel from 0x{:04X}: NWK security={} APS security={}",
                src.0,
                nwk_security,
                aps_secured
            );
            return;
        }
        if data.len() < 8 {
            log::warn!("[APS] Tunnel payload too short: {}", data.len());
            return;
        }

        let mut destination = [0u8; 8];
        destination.copy_from_slice(&data[..8]);
        if self.nwk.known_child_by_ieee(&destination).is_none() {
            log::warn!("[APS] Tunnel destination is not a child of this device");
            return;
        }

        let tunneled_frame = &data[8..];
        let Some((header, header_len)) = ApsHeader::parse(tunneled_frame) else {
            log::warn!("[APS] Tunnel contains a malformed APS frame");
            return;
        };
        if ApsFrameType::from_u8(header.frame_control.frame_type) != Some(ApsFrameType::Command)
            || !header.frame_control.security
        {
            log::warn!("[APS] Tunnel does not contain an APS-secured command");
            return;
        }
        let Some((security_header, security_header_len)) =
            crate::security::ApsSecurityHeader::parse(&tunneled_frame[header_len..])
        else {
            log::warn!("[APS] Tunnel contains a malformed APS security header");
            return;
        };
        let key_identifier =
            crate::security::ApsSecurityHeader::key_identifier(security_header.security_control);
        if key_identifier != crate::security::KEY_ID_KEY_TRANSPORT {
            log::warn!(
                "[APS] Tunnel contains embedded key identifier {}",
                key_identifier
            );
            return;
        }
        if security_header.source_address != Some(self.aib.aps_trust_center_address)
            || header_len + security_header_len + 5 > tunneled_frame.len()
        {
            log::warn!("[APS] Tunnel command has an invalid source or encrypted payload");
            return;
        }
        if self.pending_tunnel.is_some() {
            log::warn!("[APS] Tunnel slot already occupied");
            return;
        }
        let Ok(frame) = heapless::Vec::from_slice(tunneled_frame) else {
            log::warn!("[APS] Tunneled APS frame is too large");
            return;
        };
        self.pending_tunnel = Some(PendingApsTunnel { destination, frame });
    }
}

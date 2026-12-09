//! Link-key material and frame-counter selection for secured APS frames.

use super::*;

// ── APSDE-DATA service implementation ───────────────────────────

impl<M: MacDriver> ApsLayer<M> {
    #[cfg(not(feature = "global-aps-counter"))]
    pub(super) fn next_default_tc_link_key_frame_counter(&mut self) -> Option<u32> {
        // The preconfigured global TC link key uses the same persistent outgoing security counter as NWK security. This matches the Telink
        // stack and prevents Request-Key from restarting at zero after boot.
        self.nwk.nib_mut().next_frame_counter()
    }

    /// Key that must secure an APSDE-DATA frame to `destination`.
    ///
    /// R22 §4.4.1.1: outgoing APS data security uses the
    /// `apsDeviceKeyPairSet` entry of the destination; when there is none the
    /// request fails with a security error. The only exception is the Trust
    /// Center while this device still runs on the preconfigured global key
    /// (no unique key installed yet): that key *is* its Trust Center key-pair
    /// entry. A destination whose IEEE address is unknown never falls back to
    /// a global key.
    pub(crate) fn aps_data_key_origin(
        &self,
        destination: Option<&IeeeAddress>,
        nwk_destination: ShortAddress,
    ) -> Option<crate::security::ApsKeyOrigin> {
        let trust_center = centralized_trust_center(self.aib.aps_trust_center_address);
        // The centralized Trust Center sits at 0x0000; its key-pair entry is
        // usable even when no address-map entry resolves the short address.
        let resolved = destination
            .copied()
            .or_else(|| trust_center.filter(|_| nwk_destination == ShortAddress::COORDINATOR));
        let destination = resolved.as_ref();
        if let Some(destination) = destination
            && let Some(entry) = self.security.find_any_key(destination)
        {
            let key = entry.key;
            return Some(if key == *self.security.default_tc_link_key() {
                crate::security::ApsKeyOrigin::PreconfiguredGlobal
            } else if self
                .security
                .distributed_security_link_key()
                .is_some_and(|global| key == *global)
            {
                crate::security::ApsKeyOrigin::DistributedGlobal
            } else {
                crate::security::ApsKeyOrigin::KeyPair {
                    partner: *destination,
                    key_type: entry.key_type,
                }
            });
        }
        let to_trust_center = trust_center.is_some() && destination.copied() == trust_center;
        to_trust_center.then_some(crate::security::ApsKeyOrigin::PreconfiguredGlobal)
    }

    /// Reserve key and frame counter for an APS-secured data frame (see
    /// [`Self::aps_data_key_origin`]). `None` means no permitted key.
    pub(super) fn next_aps_link_key_material(
        &mut self,
        destination: Option<&IeeeAddress>,
        nwk_destination: ShortAddress,
    ) -> Option<OutgoingApsSecurity> {
        let origin = self.aps_data_key_origin(destination, nwk_destination)?;
        let key = self.security.key_for_origin(&origin)?;
        let frame_counter = self.next_frame_counter_for(&origin)?;
        Some(OutgoingApsSecurity {
            key,
            frame_counter,
            origin,
        })
    }

    pub(super) fn next_key_pair_material(
        &mut self,
        partner: &IeeeAddress,
        key_type: crate::security::ApsKeyType,
    ) -> Option<OutgoingApsSecurity> {
        let key = self.security.find_key(partner, key_type)?.key;
        if key == *self.security.default_tc_link_key() {
            return Some(OutgoingApsSecurity {
                key,
                frame_counter: self.next_default_tc_link_key_frame_counter()?,
                origin: crate::security::ApsKeyOrigin::PreconfiguredGlobal,
            });
        }
        if self
            .security
            .distributed_security_link_key()
            .is_some_and(|global| key == *global)
        {
            return Some(OutgoingApsSecurity {
                key,
                frame_counter: self.next_default_tc_link_key_frame_counter()?,
                origin: crate::security::ApsKeyOrigin::DistributedGlobal,
            });
        }

        Some(OutgoingApsSecurity {
            key,
            frame_counter: self.security.next_frame_counter(partner, key_type)?,
            origin: crate::security::ApsKeyOrigin::KeyPair {
                partner: *partner,
                key_type,
            },
        })
    }

    /// Reserve the next outgoing APS frame counter of `origin`.
    ///
    /// Returns `None` when the key-pair entry is gone or its durably reserved
    /// counter range is exhausted — never a reused counter.
    pub(crate) fn next_frame_counter_for(
        &mut self,
        origin: &crate::security::ApsKeyOrigin,
    ) -> Option<u32> {
        match origin {
            crate::security::ApsKeyOrigin::KeyPair { partner, key_type } => {
                self.security.next_frame_counter(partner, *key_type)
            }
            crate::security::ApsKeyOrigin::PreconfiguredGlobal
            | crate::security::ApsKeyOrigin::DistributedGlobal => {
                self.next_default_tc_link_key_frame_counter()
            }
        }
    }

    /// Re-secure an APS retransmission held as `header || plaintext payload`.
    ///
    /// Every retry is encrypted again with a *fresh* frame counter of the same
    /// key-pair entry, so no nonce and no ciphertext is ever repeated
    /// (R22 §4.4.1.1) and a receiver enforcing APS replay protection accepts
    /// the retry. The APS header — hence the APS counter the acknowledgement
    /// and duplicate rejection use — is copied through unchanged.
    pub(crate) fn resecure_retransmission(
        &mut self,
        security: &PendingApsSecurity,
        plaintext_frame: &[u8],
    ) -> Option<heapless::Vec<u8, 128>> {
        let header_len = usize::from(security.header_len);
        if header_len > plaintext_frame.len() {
            return None;
        }
        // Only APSDE data registers secured retries. Security commands have
        // AR=0, so key-transport/key-load derivation cannot occur here.
        let (header, payload) = plaintext_frame.split_at(header_len);
        self.secure_with_origin(&security.origin, security.src_ieee, header, payload)
    }

    /// Secure `header || payload` with the current key of `origin` and a
    /// fresh outgoing frame counter of that key, using the default extended
    /// nonce with `src_ieee` as the auxiliary-header source address.
    ///
    /// Shared by APS retransmissions and secured APS acknowledgements.
    #[inline(never)]
    pub(super) fn secure_with_origin(
        &mut self,
        origin: &crate::security::ApsKeyOrigin,
        src_ieee: IeeeAddress,
        header: &[u8],
        payload: &[u8],
    ) -> Option<heapless::Vec<u8, 128>> {
        let key = self.security.key_for_origin(origin)?;
        let frame_counter = self.next_frame_counter_for(origin)?;
        let sec_hdr = crate::security::ApsSecurityHeader {
            security_control: crate::security::ApsSecurityHeader::APS_DEFAULT_EXT_NONCE,
            frame_counter,
            source_address: Some(src_ieee),
            key_seq_number: None,
        };
        self.assemble_secured_frame(header, payload, &key, &sec_hdr)
    }

    /// Assemble one APS-secured frame: `header || auxiliary header ||
    /// CCM*(payload)`.
    ///
    /// The auxiliary header is serialized into the frame and authenticated in
    /// place, so the original send and every retransmission share a single
    /// emission of this assembly and of its CCM* call.
    #[inline(never)]
    pub(crate) fn assemble_secured_frame(
        &mut self,
        aps_header: &[u8],
        payload: &[u8],
        key: &crate::security::AesKey,
        sec_hdr: &crate::security::ApsSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        let mut frame = [0u8; 128];
        if aps_header.len() >= frame.len() {
            return None;
        }
        frame[..aps_header.len()].copy_from_slice(aps_header);
        let sec_hdr_len = sec_hdr.serialize(&mut frame[aps_header.len()..]);
        let aad_len = aps_header.len() + sec_hdr_len;
        let mut authenticated_header = [0u8; 64];
        authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
        authenticated_header[aps_header.len()] = (authenticated_header[aps_header.len()] & !0x07)
            | crate::security::SEC_LEVEL_ENC_MIC_32;
        let encrypted = self.security.encrypt_with(
            self.nwk.mac_mut(),
            &authenticated_header[..aad_len],
            payload,
            key,
            sec_hdr,
        )?;
        if aad_len + encrypted.len() > frame.len() {
            return None;
        }
        frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
        heapless::Vec::from_slice(&frame[..aad_len + encrypted.len()]).ok()
    }

    pub(super) fn next_current_tc_link_key_material(&mut self) -> Option<OutgoingApsSecurity> {
        if let Some(tc_ieee) = nonzero_ieee(self.aib.aps_trust_center_address)
            && self
                .security
                .find_key(&tc_ieee, crate::security::ApsKeyType::TrustCenterLinkKey)
                .is_some()
        {
            let material = self.next_key_pair_material(
                &tc_ieee,
                crate::security::ApsKeyType::TrustCenterLinkKey,
            )?;
            return Some(material);
        }

        Some(OutgoingApsSecurity {
            key: *self.security.default_tc_link_key(),
            frame_counter: self.next_default_tc_link_key_frame_counter()?,
            origin: crate::security::ApsKeyOrigin::PreconfiguredGlobal,
        })
    }

    pub(super) fn next_link_key_material_for(
        &mut self,
        partner: &IeeeAddress,
    ) -> Option<OutgoingApsSecurity> {
        if self
            .security
            .find_key(partner, crate::security::ApsKeyType::TrustCenterLinkKey)
            .is_some()
        {
            return self
                .next_key_pair_material(partner, crate::security::ApsKeyType::TrustCenterLinkKey);
        }
        Some(OutgoingApsSecurity {
            key: *self.security.default_tc_link_key(),
            frame_counter: self.next_default_tc_link_key_frame_counter()?,
            origin: crate::security::ApsKeyOrigin::PreconfiguredGlobal,
        })
    }

    pub(super) fn next_installed_tc_link_key_material(
        &mut self,
        partner: &IeeeAddress,
    ) -> Option<OutgoingApsSecurity> {
        self.next_key_pair_material(partner, crate::security::ApsKeyType::TrustCenterLinkKey)
    }

    /// Transmit an APS command secured with a link key.
    ///
    /// R22 4.4.10 security commands never request APS ACKs or register APS
    /// retransmissions. The return value identifies local submission only.
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn send_link_key_secured_command(
        &mut self,
        dst: ShortAddress,
        src_ieee: &IeeeAddress,
        link_key: &crate::security::AesKey,
        frame_counter: u32,
        key_identifier: u8,
        nwk_security: bool,
        command: &[u8],
    ) -> Result<u8, ApsStatus> {
        let aps_counter = self.next_aps_counter();
        let mut frame = [0u8; 80];
        let total = build_tc_secured_command_frame_with(
            self.nwk.mac_mut(),
            &self.security,
            link_key,
            src_ieee,
            aps_counter,
            frame_counter,
            key_identifier,
            false,
            command,
            &mut frame,
        )
        .ok_or(ApsStatus::SecurityFail)?;
        let radius = self.nwk.nib().max_depth.saturating_mul(2);

        self.nwk
            .nlde_data_request(dst, radius, &frame[..total], nwk_security, false)
            .await
            .map_err(|_| ApsStatus::NoAck)?;
        Ok(aps_counter)
    }
}

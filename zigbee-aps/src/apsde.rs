//! APSDE — APS Data Entity.
//!
//! Provides the APSDE-DATA service for sending and receiving application
//! data through the APS layer (Zigbee spec 2.2.4).
//!
//! - `APSDE-DATA.request`:    send data from upper layer to a peer
//! - `APSDE-DATA.confirm`:    transmission result
//! - `APSDE-DATA.indication`: received data delivered to upper layer

#[cfg(any(feature = "router", test))]
use crate::PendingApsTunnel;
use crate::frames::{
    ApsDeliveryMode, ApsExtendedHeader, ApsFrameControl, ApsFrameType, ApsHeader, FRAG_NONE,
};
use crate::{
    ApsAddress, ApsAddressMode, ApsLayer, ApsStatus, ApsTxOptions, PendingApsAck,
    PendingApsSecurity,
};
use zigbee_crypto::ForwardAesProvider;
#[cfg(test)]
use zigbee_crypto::SoftwareAesProvider;
use zigbee_mac::MacDriver;
use zigbee_nwk::NwkStatus;
use zigbee_types::{IeeeAddress, ShortAddress};

#[cfg(feature = "trace")]
macro_rules! aps_diag {
    ($($arg:tt)*) => {
        log::trace!($($arg)*);
    };
}
#[cfg(not(feature = "trace"))]
macro_rules! aps_diag {
    ($($arg:tt)*) => {};
}

/// Maximum APS payload size (bytes) before fragmentation is required.
/// Accounts for APS header + APS security overhead in the NWK frame.
pub const APS_MAX_PAYLOAD: usize = 80;

const WIRE_KEY_TYPE_NETWORK: u8 = 0x01;
const WIRE_KEY_TYPE_APPLICATION_LINK: u8 = 0x03;
const WIRE_KEY_TYPE_TC_LINK: u8 = 0x04;
const BROADCAST_IEEE: IeeeAddress = [0xFF; 8];
const BROADCAST_NETWORK_KEY_DESTINATION: IeeeAddress = [0; 8];

/// Link-key material reserved for one outgoing APS-secured frame.
///
/// The `origin` names the key-pair entry the counter was drawn from
/// (R22 `apsDeviceKeyPairSet`), so a retransmission can draw the *next*
/// counter from the same entry instead of repeating this one.
#[derive(Debug, Clone, Copy)]
struct OutgoingApsSecurity {
    key: crate::security::AesKey,
    frame_counter: u32,
    origin: crate::security::ApsKeyOrigin,
}

#[derive(Debug, Clone, Copy)]
struct IncomingCommandSecurity {
    nwk_secured: bool,
    /// Last hop that applied NWK security (auxiliary header source).
    nwk_source: Option<IeeeAddress>,
    /// End-to-end originator named by the NWK header source.
    nwk_originator: Option<IeeeAddress>,
    aps_secured: bool,
    aps_source: Option<IeeeAddress>,
    aps_key_identifier: Option<u8>,
    aps_used_default_link_key: bool,
    aps_used_distributed_link_key: bool,
}

impl IncomingCommandSecurity {
    fn nwk_authenticated(self) -> bool {
        self.nwk_secured && self.nwk_source.is_some()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ConfirmKeyCommand {
    status: u8,
    key_type: u8,
    destination: IeeeAddress,
}

/// APS acknowledgement header for a queued [`PendingApsAck`].
///
/// A command ACK carries no addressing fields and a data ACK echoes them
/// (R22 §2.2.5.1.1.5). Acknowledging a fragment adds the extended header with
/// the receive window's first block number and the ACK bitfield
/// (R22 §2.2.5.2.3).
fn build_aps_ack_header(ack: &PendingApsAck, aps_secured: bool) -> ApsHeader {
    let addressed = !ack.command;
    ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Ack as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: ack.command,
            security: aps_secured,
            ack_request: false,
            extended_header: ack.fragment.is_some(),
        },
        dst_endpoint: addressed.then_some(ack.dst_endpoint),
        group_address: None,
        cluster_id: addressed.then_some(ack.cluster_id),
        profile_id: addressed.then_some(ack.profile_id),
        src_endpoint: addressed.then_some(ack.src_endpoint),
        aps_counter: ack.aps_counter,
        extended_header: ack.fragment.map(|fragment| ApsExtendedHeader {
            fragmentation: fragment.fragmentation,
            block_number: fragment.window_start,
            ack_bitfield: Some(fragment.bitfield),
        }),
    }
}

fn parse_confirm_key_command(data: &[u8]) -> Option<ConfirmKeyCommand> {
    if data.len() < 10 {
        return None;
    }

    let mut destination = [0u8; 8];
    destination.copy_from_slice(&data[2..10]);
    Some(ConfirmKeyCommand {
        status: data[0],
        key_type: data[1],
        destination,
    })
}

#[cfg(test)]
fn trust_center_link_key(
    security: &crate::security::ApsSecurity,
    trust_center: &IeeeAddress,
) -> crate::security::AesKey {
    nonzero_ieee(*trust_center)
        .and_then(|address| {
            security
                .find_key(&address, crate::security::ApsKeyType::TrustCenterLinkKey)
                .map(|entry| entry.key)
        })
        .unwrap_or(*security.default_tc_link_key())
}

fn build_verify_key_command(src_ieee: &IeeeAddress, key_type: u8, hash: &[u8; 16]) -> [u8; 26] {
    let mut payload = [0u8; 26];
    payload[0] = crate::frames::ApsCommandId::VerifyKey as u8;
    payload[1] = key_type;
    payload[2..10].copy_from_slice(src_ieee);
    payload[10..26].copy_from_slice(hash);
    payload
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
fn build_tc_secured_command_frame(
    security: &crate::security::ApsSecurity,
    link_key: &crate::security::AesKey,
    src_ieee: &IeeeAddress,
    aps_counter: u8,
    frame_counter: u32,
    key_identifier: u8,
    ack_request: bool,
    command: &[u8],
    frame: &mut [u8],
) -> Option<usize> {
    // Software-AES wrapper (host tests) over the provider-keyed builder; the
    // embedded send path uses `_with` with the MAC.
    build_tc_secured_command_frame_with(
        &mut SoftwareAesProvider::new(),
        security,
        link_key,
        src_ieee,
        aps_counter,
        frame_counter,
        key_identifier,
        ack_request,
        command,
        frame,
    )
}

#[allow(clippy::too_many_arguments)]
fn build_tc_secured_command_frame_with<P: ForwardAesProvider>(
    provider: &mut P,
    security: &crate::security::ApsSecurity,
    link_key: &crate::security::AesKey,
    src_ieee: &IeeeAddress,
    aps_counter: u8,
    frame_counter: u32,
    key_identifier: u8,
    ack_request: bool,
    command: &[u8],
    frame: &mut [u8],
) -> Option<usize> {
    // APS command header (2 bytes) + Data-Key auxiliary header (13 bytes).
    if frame.len() < 15 {
        return None;
    }

    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_format: false,
            security: true,
            ack_request,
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

    // Trust Center commands carry the sender IEEE in the extended nonce so the
    // recipient can construct the CCM nonce before authentication completes.
    let security_header = crate::security::ApsSecurityHeader {
        security_control: (key_identifier << 3) | (1 << 5),
        frame_counter,
        source_address: Some(*src_ieee),
        key_seq_number: None,
    };

    let header_len = header.serialize(frame);
    let security_header_len = security_header.serialize(&mut frame[header_len..]);
    let aad_len = header_len + security_header_len;

    // Zigbee transmits security level 0, but CCM* authenticates the actual
    // level 5 value.
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
    authenticated_header[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
    let nonce_header = security_header.clone();
    let encrypted = security.encrypt_with(
        provider,
        &authenticated_header[..aad_len],
        command,
        link_key,
        &nonce_header,
    )?;

    if aad_len + encrypted.len() > frame.len() {
        return None;
    }
    frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    Some(aad_len + encrypted.len())
}

fn nonzero_ieee(address: IeeeAddress) -> Option<IeeeAddress> {
    (address != [0u8; 8]).then_some(address)
}

fn centralized_trust_center(address: IeeeAddress) -> Option<IeeeAddress> {
    nonzero_ieee(address).filter(|address| *address != BROADCAST_IEEE)
}

/// Attempt one APS CCM* decryption, copying the plaintext into `buf` on
/// success and returning whether the frame authenticated.
///
/// The incoming APS security path tries the same decryption up to four times
/// (patched vs. raw AAD × derived vs. raw Trust-Center link key). Each attempt
/// shares an identical tail — clamp the plaintext to the frame buffer, copy it
/// in and record its length. Folding that tail into one `#[inline(never)]`
/// helper emits the copy (and its `memcpy`) once per image instead of four
/// times. It is now generic over the [`ForwardAesProvider`] (so CCM* can use
/// a hardware AES backend) but is still a single function emitted once — a
/// firmware links exactly one MAC, hence one `P`. The replay check and the
/// single post-success frame-counter commit stay with the caller, so the R22
/// "commit only after MIC success, exactly once" ordering is untouched. A
/// hardware AES failure surfaces as a decrypt miss (returns `false`), never a
/// software fall-back.
#[inline(never)]
fn decrypt_into<P: ForwardAesProvider>(
    provider: &mut P,
    security: &crate::security::ApsSecurity,
    aad: &[u8],
    ciphertext: &[u8],
    key: &crate::security::AesKey,
    security_header: &crate::security::ApsSecurityHeader,
    buf: &mut ApsFrameBuffer,
) -> bool {
    let Some(plaintext) = security.decrypt_with(provider, aad, ciphertext, key, security_header)
    else {
        return false;
    };
    let pt_len = plaintext.len().min(buf.data.len());
    buf.data[..pt_len].copy_from_slice(&plaintext[..pt_len]);
    buf.len = pt_len;
    true
}

/// Result of the incoming APS security-decryption phase.
struct ApsDecryptOutcome {
    /// APS security source IEEE (auxiliary header, or the resolved fallback).
    aps_security_source: Option<IeeeAddress>,
    /// APS key identifier that selected the decryption key.
    aps_key_identifier: Option<u8>,
    /// Whether the frame was secured with the *global* default Trust Center
    /// link key (ZigBeeAlliance09) because no unique key is installed for the
    /// source, rather than with an established unique link key.
    aps_used_default_link_key: bool,
    /// Whether the frame authenticated with the configured distributed-
    /// security global link key.
    aps_used_distributed_link_key: bool,
    /// Application Transport-Key replay floor deferred until its key table
    /// mutation is durable.
    deferred_application_key_replay: Option<crate::security::ApsReplayCounter>,
    /// Network Transport-Key replay floor deferred until its network-security
    /// snapshot is durable.
    deferred_network_key_replay: Option<crate::security::ApsReplayCounter>,
    deferred_data_replay: Option<crate::security::ApsReplayCounter>,
    /// Trust Center / parent command replay floor deferred until its
    /// upper-layer transaction is durable.
    #[cfg(feature = "router")]
    deferred_security_indication_replay: Option<crate::security::ApsReplayCounter>,
    /// The frame authenticated but its counter was already durably accepted.
    replay_duplicate: bool,
    /// Key-pair entry (or global key) whose key verified the MIC.
    key_origin: crate::security::ApsKeyOrigin,
}

/// Verify and decrypt a secured incoming APS frame into `decrypted_buf`.
///
/// This is the synchronous APS security phase, lifted out of
/// [`ApsLayer::process_incoming_aps_frame`] so its auxiliary-header parse,
/// 64-byte AAD-patch buffer, key derivation and four decrypt attempts are
/// emitted once as an `#[inline(never)]` function. Keeping that scratch and
/// control flow out of the receive method shrinks the caller's stack frame
/// (the dominant cost of the `tloadr [pc]`-heavy TC32 codegen). It is generic
/// over the [`ForwardAesProvider`] so CCM* and AES-MMO key derivation can use
/// a hardware AES backend, but a firmware links exactly one MAC, so it is
/// still emitted once per image.
///
/// The two `NwkLayer<M>`-derived inputs (`nwk_src_ieee`, `nwk_has_active_key`)
/// are resolved by the caller so this helper never touches the generic NWK
/// layer; `provider` is the caller's MAC, handed in as a disjoint field
/// borrow. R22 replay ordering is preserved verbatim: the frame counter is
/// checked before any decryption and committed exactly once, only after a MIC
/// succeeds. Returns `None` to drop the frame (including on a hardware AES
/// failure — never a software fall-back).
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn aps_decrypt_incoming<P>(
    provider: &mut P,
    security: &mut crate::security::ApsSecurity,
    nwk_src_ieee: Option<IeeeAddress>,
    nwk_has_active_key: bool,
    tc_address: IeeeAddress,
    nwk_payload: &[u8],
    consumed: usize,
    decrypted_buf: &mut ApsFrameBuffer,
    defer_application_key_replay: bool,
    defer_network_key_replay: bool,
    defer_security_indication_replay: bool,
    defer_data_replay: bool,
    replay_commit: &mut dyn FnMut(crate::security::ApsReplayCounter) -> bool,
) -> Option<ApsDecryptOutcome>
where
    P: ForwardAesProvider,
{
    let after_header = &nwk_payload[consumed..];
    aps_diag!("[APS] secured payload has {} bytes", after_header.len());
    #[allow(clippy::question_mark)]
    let Some((mut sec_hdr, sec_consumed)) = crate::security::ApsSecurityHeader::parse(after_header)
    else {
        aps_diag!(
            "[APS] security header parse failed for {} bytes",
            after_header.len()
        );
        return None;
    };
    if sec_hdr.source_address.is_none() {
        // A frame without an extended nonce needs the sender IEEE resolved
        // locally: it selects the link key and forms the CCM* nonce. An entry
        // that only knows a short address reports an all-zero placeholder,
        // which names no device — accepting it would pick the wrong key and
        // build a wrong nonce, so fall through to the Trust Center address.
        sec_hdr.source_address = nwk_src_ieee
            .and_then(nonzero_ieee)
            .or_else(|| nonzero_ieee(tc_address));
    }
    let aps_security_source = sec_hdr.source_address;
    aps_diag!(
        "[APS] sec: ctrl={:02X} fc={} sc={} ct={}",
        sec_hdr.security_control,
        sec_hdr.frame_counter,
        sec_consumed,
        after_header.len() - sec_consumed
    );
    let ciphertext = &after_header[sec_consumed..];
    let aad_end = consumed + sec_consumed;
    // AAD must use the ACTUAL security level (5 = ENC-MIC-32), not the OTA value (0).
    // The sender computes CCM* with actual level, then zeroes it for transmission.
    // Copy AAD and patch the security control byte with actual level.
    let mut aad_buf_patched = [0u8; 64];
    let aad_len = aad_end.min(aad_buf_patched.len());
    aad_buf_patched[..aad_len].copy_from_slice(&nwk_payload[..aad_len]);
    // The security control byte is at offset `consumed` (first byte of aux header)
    aad_buf_patched[consumed] =
        (aad_buf_patched[consumed] & !0x07) | crate::security::SEC_LEVEL_ENC_MIC_32;
    let aad = &aad_buf_patched[..aad_len];

    let key_id = crate::security::ApsSecurityHeader::key_identifier(sec_hdr.security_control);
    let aps_key_identifier = Some(key_id);
    aps_diag!(
        "[APS] key_id={} aad_len={} ct_len={} src_ieee={}",
        key_id,
        aad_len,
        ciphertext.len(),
        sec_hdr.source_address.is_some() as u8,
    );

    if key_id != crate::security::KEY_ID_DATA_KEY
        && key_id != crate::security::KEY_ID_KEY_TRANSPORT
        && key_id != crate::security::KEY_ID_KEY_LOAD
    {
        log::warn!("[APS] Unsupported key_id={} in APS security", key_id);
        return None;
    }

    // Candidate key-pair entries (R22 `apsDeviceKeyPairSet`), most specific
    // first. The frame does not name the entry that secured it, so each
    // candidate carries its own replay window and its own key: the counter is
    // checked against the candidate *before* decrypting with it, and committed
    // to the candidate whose MIC verified. Binding the window to a fixed key
    // type instead left an application link key with no replay protection at
    // all (the Trust Center entry it checked did not exist, so every counter
    // was accepted and every commit was a no-op).
    let mut candidates: heapless::Vec<
        (crate::security::ApsKeyOrigin, crate::security::AesKey),
        { crate::security::MAX_KEY_PAIRS_PER_PARTNER },
    > = heapless::Vec::new();
    if let Some(address) = sec_hdr.source_address {
        for pair in security.key_pairs_for(&address) {
            let _ = candidates.push((
                crate::security::ApsKeyOrigin::KeyPair {
                    partner: address,
                    key_type: pair.key_type,
                },
                pair.key,
            ));
        }
    }
    if candidates.is_empty() {
        // Before the initial Network-Key transport the node does not know the
        // network security model, so it must be able to authenticate either
        // centralized or distributed commissioning.
        let _ = candidates.push((
            crate::security::ApsKeyOrigin::PreconfiguredGlobal,
            *security.default_tc_link_key(),
        ));
        if let Some(key) = security.distributed_security_link_key().copied() {
            let _ = candidates.push((crate::security::ApsKeyOrigin::DistributedGlobal, key));
        }
    }

    let aad_raw = &nwk_payload[..aad_end.min(nwk_payload.len())];
    let default_link_key = *security.default_tc_link_key();
    let replay_source = sec_hdr.source_address?;
    let mut accepted: Option<(
        crate::security::ApsReplayCounter,
        bool,
        bool,
        crate::security::ApsKeyOrigin,
    )> = None;
    for (origin, base_link_key) in candidates.iter().copied() {
        let replay = crate::security::ApsReplayCounter::from_verified(
            origin,
            replay_source,
            &base_link_key,
            sec_hdr.frame_counter,
        );
        let replay_duplicate = !security.check_replay_counter(&replay);
        if replay_duplicate {
            log::warn!(
                "[APS] Replay detected: frame counter {} from src",
                sec_hdr.frame_counter
            );
        }
        let uses_global_link_key = matches!(
            origin,
            crate::security::ApsKeyOrigin::PreconfiguredGlobal
                | crate::security::ApsKeyOrigin::DistributedGlobal
        );
        let uses_default_link_key =
            matches!(origin, crate::security::ApsKeyOrigin::PreconfiguredGlobal)
                || (matches!(origin, crate::security::ApsKeyOrigin::KeyPair { .. })
                    && base_link_key == default_link_key);
        if decrypt_with_link_key(
            provider,
            security,
            key_id,
            &base_link_key,
            uses_global_link_key,
            nwk_has_active_key,
            aad,
            aad_raw,
            ciphertext,
            &sec_hdr,
            decrypted_buf,
        ) {
            accepted = Some((replay, uses_default_link_key, replay_duplicate, origin));
            break;
        }
    }

    // `aps_diag!` compiles away without the `trace` feature, which is why this
    // reads like a bare `?` to clippy — the log line is the point.
    #[allow(clippy::question_mark)]
    let Some((replay, uses_default_link_key, replay_duplicate, key_origin)) = accepted else {
        aps_diag!(
            "[APS] decrypt ALL FAILED key_id={} ct_len={}",
            key_id,
            ciphertext.len()
        );
        return None;
    };
    let deferred_application_key_replay = (!replay_duplicate
        && defer_application_key_replay
        && decrypted_buf.len >= 2
        && decrypted_buf.data[0] == crate::frames::ApsCommandId::TransportKey as u8
        && decrypted_buf.data[1] == WIRE_KEY_TYPE_APPLICATION_LINK)
        .then_some(replay);
    let deferred_network_key_replay = (!replay_duplicate
        && defer_network_key_replay
        && decrypted_buf.len >= 2
        && decrypted_buf.data[0] == crate::frames::ApsCommandId::TransportKey as u8
        && matches!(decrypted_buf.data[1], WIRE_KEY_TYPE_NETWORK | 0x05))
    .then_some(replay);
    #[cfg(feature = "router")]
    let deferred_security_indication_replay = (!replay_duplicate
        && defer_security_indication_replay
        && decrypted_buf.len != 0
        && matches!(
            crate::frames::ApsCommandId::from_u8(decrypted_buf.data[0]),
            Some(
                crate::frames::ApsCommandId::UpdateDevice
                    | crate::frames::ApsCommandId::RemoveDevice
                    | crate::frames::ApsCommandId::RequestKey
                    | crate::frames::ApsCommandId::VerifyKey
            )
        ))
    .then_some(replay);
    #[cfg(not(feature = "router"))]
    let _ = defer_security_indication_replay;
    let application_replay_deferred = deferred_application_key_replay.is_some();
    let deferred_data_replay = (!replay_duplicate && defer_data_replay).then_some(replay);
    #[cfg(feature = "router")]
    let security_indication_replay_deferred = deferred_security_indication_replay.is_some();
    #[cfg(not(feature = "router"))]
    let security_indication_replay_deferred = false;
    if !replay_duplicate
        && !application_replay_deferred
        && deferred_network_key_replay.is_none()
        && !security_indication_replay_deferred
        && deferred_data_replay.is_none()
    {
        if !replay_commit(replay) {
            log::error!("[APS] Durable replay-counter commit failed");
            return None;
        }
        security.commit_replay_counter(replay);
    }

    Some(ApsDecryptOutcome {
        aps_security_source,
        aps_key_identifier,
        aps_used_default_link_key: uses_default_link_key,
        aps_used_distributed_link_key: {
            matches!(
                replay.origin,
                crate::security::ApsReplayOrigin::DistributedGlobal { .. }
            )
        },
        deferred_application_key_replay,
        deferred_network_key_replay,
        deferred_data_replay,
        #[cfg(feature = "router")]
        deferred_security_indication_replay,
        replay_duplicate,
        key_origin,
    })
}

/// Attempt every accepted CCM* variant for one candidate link key.
///
/// The ladder is the historical one, now applied per key-pair candidate:
/// derived key × {patched AAD, raw AAD}, then — only for a key-transport frame
/// still running under the global key on a node without an active network key
/// — the raw Trust Center key × {patched AAD, raw AAD}, because some stacks do
/// not derive the key-transport key. Returns whether a MIC verified; the
/// caller owns the replay check and the single post-success commit.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn decrypt_with_link_key<P: ForwardAesProvider>(
    provider: &mut P,
    security: &crate::security::ApsSecurity,
    key_id: u8,
    base_link_key: &crate::security::AesKey,
    uses_global_link_key: bool,
    nwk_has_active_key: bool,
    aad: &[u8],
    aad_raw: &[u8],
    ciphertext: &[u8],
    sec_hdr: &crate::security::ApsSecurityHeader,
    decrypted_buf: &mut ApsFrameBuffer,
) -> bool {
    let key = if key_id == crate::security::KEY_ID_KEY_TRANSPORT {
        match crate::security::derive_key_transport_key_with(provider, base_link_key) {
            Some(key) => key,
            None => return false,
        }
    } else if key_id == crate::security::KEY_ID_KEY_LOAD {
        match crate::security::derive_key_load_key_with(provider, base_link_key) {
            Some(key) => key,
            None => return false,
        }
    } else {
        *base_link_key
    };

    // Try decrypt with patched AAD (standard: OTA level→5).
    if decrypt_into(
        provider,
        security,
        aad,
        ciphertext,
        &key,
        sec_hdr,
        decrypted_buf,
    ) {
        aps_diag!("[APS] decrypt succeeded with patched AAD");
        return true;
    }

    // Fallback: try with un-patched AAD (original OTA security level)
    if decrypt_into(
        provider,
        security,
        aad_raw,
        ciphertext,
        &key,
        sec_hdr,
        decrypted_buf,
    ) {
        aps_diag!("[APS] decrypt succeeded with raw AAD");
        return true;
    }

    // Fallback for key-transport: try raw TC link key (some impls don't derive)
    if key_id == crate::security::KEY_ID_KEY_TRANSPORT
        && uses_global_link_key
        && !nwk_has_active_key
    {
        if decrypt_into(
            provider,
            security,
            aad,
            ciphertext,
            base_link_key,
            sec_hdr,
            decrypted_buf,
        ) {
            aps_diag!("[APS] key-transport decrypt succeeded with raw TC key");
            return true;
        }
        if decrypt_into(
            provider,
            security,
            aad_raw,
            ciphertext,
            base_link_key,
            sec_hdr,
            decrypted_buf,
        ) {
            aps_diag!("[APS] key-transport decrypt succeeded with raw TC key and raw AAD");
            return true;
        }
    }

    false
}

// ── APSDE-DATA.request ──────────────────────────────────────────

/// Parameters for APSDE-DATA.request (Zigbee spec Table 2-2).
#[derive(Debug)]
pub struct ApsdeDataRequest<'a> {
    /// Destination address mode
    pub dst_addr_mode: ApsAddressMode,
    /// Destination address (short, extended, or group)
    pub dst_address: ApsAddress,
    /// Destination endpoint (0x00-0xFF)
    pub dst_endpoint: u8,
    /// Profile identifier
    pub profile_id: u16,
    /// Cluster identifier
    pub cluster_id: u16,
    /// Source endpoint
    pub src_endpoint: u8,
    /// Application payload
    pub payload: &'a [u8],
    /// Transmission options
    pub tx_options: ApsTxOptions,
    /// NWK radius (0 = use NIB default)
    pub radius: u8,
    /// Alias source address (for ZDP commissioning, usually not used)
    pub alias_src_addr: Option<ShortAddress>,
    /// Alias sequence number
    pub alias_seq: Option<u8>,
}

// ── APSDE-DATA.confirm ──────────────────────────────────────────

/// Result of APSDE-DATA.request (Zigbee spec Table 2-4).
#[derive(Debug, Clone, Copy)]
pub struct ApsdeDataConfirm {
    /// Status of the transmission
    pub status: ApsStatus,
    /// Destination address mode
    pub dst_addr_mode: ApsAddressMode,
    /// Destination address
    pub dst_address: ApsAddress,
    /// Destination endpoint
    pub dst_endpoint: u8,
    /// Source endpoint
    pub src_endpoint: u8,
    /// APS counter used for this transmission
    pub aps_counter: u8,
}

// ── APSDE-DATA.indication ───────────────────────────────────────

/// Received data delivered to the upper layer (Zigbee spec Table 2-5).
#[derive(Debug)]
pub struct ApsdeDataIndication<'a> {
    /// Destination address mode
    pub dst_addr_mode: ApsAddressMode,
    /// Destination address
    pub dst_address: ApsAddress,
    /// Destination endpoint
    pub dst_endpoint: u8,
    /// Source address mode
    pub src_addr_mode: ApsAddressMode,
    /// Source address
    pub src_address: ApsAddress,
    /// Source endpoint
    pub src_endpoint: u8,
    /// Profile identifier
    pub profile_id: u16,
    /// Cluster identifier
    pub cluster_id: u16,
    /// Application payload
    pub payload: &'a [u8],
    /// APS counter
    pub aps_counter: u8,
    /// Whether the frame was secured at the APS level
    pub security_status: bool,
    /// Link quality indication from the MAC/NWK layer
    pub lqi: u8,
}

// ── APS frame buffer for parsed indication ──────────────────────

/// NWK authentication metadata accompanying an APS payload.
///
/// `source` is the IEEE address from the NWK auxiliary security header:
/// the device that applied NWK security, i.e. the **last hop** (every
/// relay re-secures the frame). The end-to-end originator is identified by
/// the NWK header source; supply its IEEE address with
/// [`Self::with_originator`] when the NWK header carried the extended source
/// (R22 §3.3.1.6). Without it, APS resolves the originator from the NWK
/// source short address.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct IncomingNwkSecurity {
    secured: bool,
    source: Option<IeeeAddress>,
    originator: Option<IeeeAddress>,
}

impl IncomingNwkSecurity {
    pub const fn new(secured: bool, source: Option<IeeeAddress>) -> Self {
        Self {
            secured,
            source,
            originator: None,
        }
    }

    /// Attach the originator's IEEE address taken from the NWK header
    /// extended source field (not the auxiliary security header).
    pub const fn with_originator(mut self, originator: IeeeAddress) -> Self {
        self.originator = Some(originator);
        self
    }
}

/// Capacity of [`ApsFrameBuffer`]: one decrypted frame, or — with the
/// `fragmentation` feature — the largest reassembled ASDU
/// ([`crate::fragment::APS_MAX_FRAGMENTED_ASDU`]), so a completed fragmented
/// transaction is never truncated on delivery.
pub const APS_FRAME_BUFFER_LEN: usize = crate::fragment::APS_MAX_FRAGMENTED_ASDU;

/// Internal buffer that owns the payload for a parsed APS indication.
///
/// Since `ApsdeDataIndication` borrows its payload, we need this to
/// hold the data while the upper layer processes it. Construct it with
/// [`ApsFrameBuffer::new`] (usable in `const` context): its capacity is
/// [`APS_FRAME_BUFFER_LEN`] and depends on the `fragmentation` feature.
pub struct ApsFrameBuffer {
    pub data: [u8; APS_FRAME_BUFFER_LEN],
    pub len: usize,
}

impl ApsFrameBuffer {
    pub const fn new() -> Self {
        Self {
            data: [0u8; APS_FRAME_BUFFER_LEN],
            len: 0,
        }
    }

    /// Wipe the buffer (it may hold decrypted key material).
    pub fn clear(&mut self) {
        crate::zeroize(&mut self.data);
        self.len = 0;
    }

    pub fn payload(&self) -> &[u8] {
        &self.data[..self.len]
    }
}

impl Default for ApsFrameBuffer {
    fn default() -> Self {
        Self::new()
    }
}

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

            return match nwk_result {
                Ok(_) => {
                    if req.tx_options.ack_request {
                        // Track the *plaintext* frame: a retry must be secured
                        // again with a fresh counter, never replayed as the
                        // same nonce and ciphertext.
                        self.register_secured_ack_pending(
                            aps_counter,
                            nwk_dst.0,
                            &plaintext[..plaintext_len],
                            PendingApsSecurity {
                                origin: material.origin,
                                src_ieee,
                                header_len: aps_hdr_len as u8,
                            },
                        );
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
                Err(nwk_err) => Err(nwk_status_to_aps(nwk_err)),
            };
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

        match nwk_result {
            Ok(_) => {
                if req.tx_options.ack_request {
                    self.register_ack_pending(aps_counter, nwk_dst.0, &aps_buf[..total_len]);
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
            Err(nwk_err) => {
                log::warn!("APSDE-DATA.request failed: NWK error {:?}", nwk_err);
                Err(nwk_status_to_aps(nwk_err))
            }
        }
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
                ack_request: req.tx_options.ack_request,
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
            let tc_address = self.aib.aps_trust_center_address;
            let outcome = aps_decrypt_incoming(
                self.nwk.mac_mut(),
                &mut self.security,
                nwk_src_ieee,
                nwk_has_active_key,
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
                    if self.is_aps_duplicate(nwk_src.0, header.aps_counter) {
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
                    }
                    // Undone by `abort_data_persistence` if the upper layer
                    // cannot durably accept this frame, so its retry is
                    // delivered rather than ACKed and dropped.
                    self.pending_rx_rollback = Some(crate::ApsRxRollback::Duplicate {
                        src_addr: nwk_src.0,
                        aps_counter: header.aps_counter,
                    });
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
        if let Some(index) = self.find_duplicate(src, counter, true) {
            // The transaction was already delivered: the originator missed
            // the final acknowledgement, so repeat it (R22 §2.2.4.1.3).
            let window_start = self.dup_table[index].fragment_window.unwrap_or(0);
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
        let window_size = self.aib.aps_max_window_size;
        let block = if ext.fragmentation == crate::frames::FRAG_FIRST {
            0
        } else {
            ext.block_number
        };
        let outcome = {
            let payload: &[u8] = if block_in_decrypted_buf {
                &decrypted_buf.data[..decrypted_buf.len]
            } else {
                after_header
            };
            self.fragment_rx.insert_block(
                now,
                window_size,
                src,
                src_ieee,
                counter,
                ext.fragmentation,
                ext.block_number,
                payload,
            )
        };
        if block_in_decrypted_buf {
            // The block now lives in the reassembly session.
            decrypted_buf.clear();
        }
        let rollback = crate::ApsRxRollback::FragmentBlock {
            src_addr: src,
            aps_counter: counter,
            block,
        };
        match outcome {
            crate::fragment::FragmentOutcome::Pending { ack, stored } => {
                if stored {
                    self.pending_rx_rollback = Some(rollback);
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
                self.record_duplicate(src, counter, Some(ack.window_start));
                self.pending_rx_rollback = Some(rollback);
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
    fn handle_confirm_key(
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

    fn ignore_security_command(&mut self) {
        self.security_handshake_stats.security_commands_ignored = self
            .security_handshake_stats
            .security_commands_ignored
            .saturating_add(1);
    }

    #[cfg(feature = "router")]
    fn queue_security_indication(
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
    fn nwk_originator(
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
    fn handle_update_device(&mut self, data: &[u8], security: IncomingCommandSecurity) {
        if !self.is_trust_center() {
            self.ignore_security_command();
            return;
        }
        let Some(source_address) = self.authenticated_command_source(security) else {
            return;
        };
        let aps_required = self.has_unique_trust_center_link_key(&source_address);
        if !self.valid_data_key_security(source_address, security, aps_required) || data.len() != 11
        {
            if data.len() != 11 {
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

    fn handle_remove_device(&mut self, data: &[u8], security: IncomingCommandSecurity) {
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
    fn handle_request_key(&mut self, data: &[u8], security: IncomingCommandSecurity) {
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
    fn handle_verify_key(&mut self, data: &[u8], security: IncomingCommandSecurity) {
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
    fn handle_switch_key(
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

    #[cfg(not(feature = "global-aps-counter"))]
    fn next_default_tc_link_key_frame_counter(&mut self) -> Option<u32> {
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
    fn next_aps_link_key_material(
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

    fn next_key_pair_material(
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
    fn secure_with_origin(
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

    fn next_current_tc_link_key_material(&mut self) -> Option<OutgoingApsSecurity> {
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

    fn next_link_key_material_for(&mut self, partner: &IeeeAddress) -> Option<OutgoingApsSecurity> {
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

    fn next_installed_tc_link_key_material(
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
    async fn send_link_key_secured_command(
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

    /// Drop a queued incoming APS acknowledgement after durable processing failed.
    pub fn discard_pending_aps_ack(&mut self) {
        self.pending_aps_ack = None;
    }

    /// Handle an incoming APS Transport-Key command.
    ///
    /// Parses the key data and installs it into the appropriate security
    /// context (NWK key → NwkSecurity, link key → APS security table).
    fn handle_transport_key(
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
    fn handle_tunnel(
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

/// Convert an NLDE-DATA.confirm failure to the APSDE-DATA.confirm status.
/// Route failures pass through with their NWK value (R22 2.2.4.1.2); the
/// remaining transmission failures report APS `NO_ACK`.
pub(crate) fn nwk_status_to_aps(nwk_err: NwkStatus) -> ApsStatus {
    match nwk_err {
        NwkStatus::FrameTooLong => ApsStatus::AsduTooLong,
        NwkStatus::InvalidRequest => ApsStatus::IllegalRequest,
        NwkStatus::RouteDiscoveryFailed => ApsStatus::RouteDiscoveryFailed,
        NwkStatus::RouteError => ApsStatus::RouteError,
        _ => ApsStatus::NoAck,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[cfg(feature = "router")]
    use crate::frames::{FRAG_FIRST, FRAG_SUBSEQUENT};

    /// The status values of Zigbee R22 Table 2-27, and the NWK route
    /// statuses an APSDE-DATA.confirm passes through (R22 2.2.4.1.2).
    #[test]
    fn aps_status_values_follow_r22_table_2_27() {
        let table = [
            (ApsStatus::Success, 0x00),
            (ApsStatus::AsduTooLong, 0xA0),
            (ApsStatus::DefragDeferred, 0xA1),
            (ApsStatus::DefragUnsupported, 0xA2),
            (ApsStatus::IllegalRequest, 0xA3),
            (ApsStatus::InvalidBinding, 0xA4),
            (ApsStatus::InvalidGroup, 0xA5),
            (ApsStatus::InvalidParameter, 0xA6),
            (ApsStatus::NoAck, 0xA7),
            (ApsStatus::NoBoundDevice, 0xA8),
            (ApsStatus::NoShortAddress, 0xA9),
            (ApsStatus::NotSupported, 0xAA),
            (ApsStatus::SecuredLinkKey, 0xAB),
            (ApsStatus::SecuredNwkKey, 0xAC),
            (ApsStatus::SecurityFail, 0xAD),
            (ApsStatus::TableFull, 0xAE),
            (ApsStatus::Unsecured, 0xAF),
            (ApsStatus::UnsupportedAttribute, 0xB0),
            (
                ApsStatus::RouteDiscoveryFailed,
                NwkStatus::RouteDiscoveryFailed as u8,
            ),
            (ApsStatus::RouteError, NwkStatus::RouteError as u8),
        ];
        for (status, value) in table {
            assert_eq!(status as u8, value, "{status:?}");
        }
    }

    #[test]
    fn nlde_failures_map_to_aps_confirm_statuses() {
        let cases = [
            (NwkStatus::RouteDiscoveryFailed, 0xD0),
            (NwkStatus::RouteError, 0xD1),
            (NwkStatus::FrameTooLong, ApsStatus::AsduTooLong as u8),
            (NwkStatus::InvalidRequest, ApsStatus::IllegalRequest as u8),
            (NwkStatus::FrameNotBuffered, ApsStatus::NoAck as u8),
        ];
        for (nwk, aps) in cases {
            assert_eq!(nwk_status_to_aps(nwk) as u8, aps, "{nwk:?}");
        }
    }

    #[cfg(feature = "router")]
    use core::future::Future;
    #[cfg(feature = "router")]
    use core::task::{Context, Poll, Waker};
    #[cfg(feature = "router")]
    use std::sync::Arc;
    #[cfg(feature = "router")]
    use std::task::Wake;
    #[cfg(feature = "router")]
    use zigbee_mac::CapabilityInfo;
    use zigbee_mac::mock::MockMac;
    #[cfg(feature = "router")]
    use zigbee_mac::mock::TxRecord;
    use zigbee_nwk::{DeviceType, NwkLayer};
    #[cfg(feature = "router")]
    use zigbee_types::MacAddress;
    use zigbee_types::PanId;

    const TEST_PAN: PanId = PanId(0x1234);
    const TEST_NETWORK_KEY: [u8; 16] = [0x31; 16];
    const LOCAL_IEEE: IeeeAddress = [0x10; 8];
    const TC_IEEE: IeeeAddress = [0x20; 8];
    #[cfg(feature = "router")]
    const CHILD_IEEE: IeeeAddress = [0x30; 8];
    const PARENT_IEEE: IeeeAddress = [0x40; 8];
    #[cfg(feature = "router")]
    const UNIQUE_TCLK: crate::security::AesKey = [0x5C; 16];
    const LOCAL_SHORT: ShortAddress = ShortAddress(0x1111);
    const CHILD_SHORT: ShortAddress = ShortAddress(0x2222);

    #[cfg(feature = "router")]
    struct NoopWake;

    #[cfg(feature = "router")]
    impl Wake for NoopWake {
        fn wake(self: Arc<Self>) {}
    }

    #[cfg(feature = "router")]
    fn block_on<F: Future>(future: F) -> F::Output {
        let waker = Waker::from(Arc::new(NoopWake));
        let mut context = Context::from_waker(&waker);
        let mut future = std::pin::pin!(future);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
            std::thread::yield_now();
        }
    }

    /// Advance the mock platform's monotonic clock.
    ///
    /// `MockMac::delay_micros` is the mock's clock source, so this is the same
    /// time base [`ApsLayer::age_ack_table`] reads — the test never pokes a
    /// private counter.
    #[cfg(feature = "router")]
    fn advance_aps_clock(aps: &mut ApsLayer<MockMac>, micros: u32) {
        use zigbee_mac::PlatformServices;
        block_on(aps.nwk_mut().mac_mut().delay_micros(micros));
    }

    fn aps_node(device_type: DeviceType, address: ShortAddress) -> ApsLayer<MockMac> {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), device_type);
        nwk.set_joined(true);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = address;
            nib.parent_address = ShortAddress::COORDINATOR;
            nib.ieee_address = LOCAL_IEEE;
            nib.security_enabled = true;
            nib.active_key_seq_number = 0;
            nib.outgoing_frame_counter_limit = 0x1000;
        }
        nwk.security_mut().set_network_key(TEST_NETWORK_KEY, 0);
        #[allow(unused_mut)]
        let mut aps = ApsLayer::new(nwk);
        // With `global-aps-counter` APS security needs the coordinator's
        // durable reservation; tests stand in for it.
        #[cfg(feature = "global-aps-counter")]
        assert!(aps.security_mut().set_global_outgoing_counter(0, 0x1000));
        aps
    }

    #[cfg(feature = "router")]
    fn unsecured_command_frame(command: &[u8], aps_counter: u8) -> heapless::Vec<u8, 128> {
        let header = ApsHeader {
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
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        frame[header_len..header_len + command.len()].copy_from_slice(command);
        heapless::Vec::from_slice(&frame[..header_len + command.len()]).unwrap()
    }

    #[cfg(feature = "router")]
    fn secured_command_ack_frame(
        key: &crate::security::AesKey,
        source: &IeeeAddress,
        aps_counter: u8,
        frame_counter: u32,
    ) -> heapless::Vec<u8, 128> {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Ack as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: true,
                security: true,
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
        let security_header = crate::security::ApsSecurityHeader {
            security_control: (crate::security::KEY_ID_DATA_KEY << 3) | (1 << 5),
            frame_counter,
            source_address: Some(*source),
            key_seq_number: None,
        };

        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security_header_len = security_header.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_header_len;
        let mut authenticated_header = [0u8; 32];
        authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
        authenticated_header[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
        let mic = crate::security::ApsSecurity::new()
            .encrypt(&authenticated_header[..aad_len], &[], key, &security_header)
            .expect("peer authenticates the APS ACK");
        frame[aad_len..aad_len + mic.len()].copy_from_slice(&mic);
        heapless::Vec::from_slice(&frame[..aad_len + mic.len()]).unwrap()
    }

    #[cfg(feature = "router")]
    fn network_key_command(key: [u8; 16], sequence: u8, destination: IeeeAddress) -> [u8; 35] {
        network_key_command_from(key, sequence, destination, TC_IEEE)
    }

    fn network_key_command_from(
        key: [u8; 16],
        sequence: u8,
        destination: IeeeAddress,
        source: IeeeAddress,
    ) -> [u8; 35] {
        let mut command = [0u8; 35];
        command[0] = crate::frames::ApsCommandId::TransportKey as u8;
        command[1] = 0x01;
        command[2..18].copy_from_slice(&key);
        command[18] = sequence;
        command[19..27].copy_from_slice(&destination);
        command[27..35].copy_from_slice(&source);
        command
    }

    #[cfg(feature = "router")]
    fn nwk_payload(record: &TxRecord) -> heapless::Vec<u8, 128> {
        let bytes = record.payload.as_slice();
        let (header, header_len) =
            zigbee_nwk::frames::NwkHeader::parse(bytes).expect("NWK frame parses");
        if !header.frame_control.security {
            return heapless::Vec::from_slice(&bytes[header_len..]).unwrap();
        }
        let (security_header, security_header_len) =
            zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[header_len..])
                .expect("NWK security header parses");
        let aad_len = header_len + security_header_len;
        let mut aad = [0u8; 64];
        aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
        aad[header_len] = (aad[header_len] & !0x07) | 0x05;
        zigbee_nwk::security::NwkSecurity::new()
            .decrypt(
                &aad[..aad_len],
                &bytes[aad_len..],
                &TEST_NETWORK_KEY,
                &security_header,
            )
            .expect("NWK payload decrypts")
    }

    #[cfg(feature = "router")]
    fn aps_command(frame: &[u8], key: &crate::security::AesKey) -> heapless::Vec<u8, 128> {
        let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
        assert_eq!(
            ApsFrameType::from_u8(header.frame_control.frame_type),
            Some(ApsFrameType::Command)
        );
        if !header.frame_control.security {
            return heapless::Vec::from_slice(&frame[header_len..]).unwrap();
        }
        let (security_header, security_header_len) =
            crate::security::ApsSecurityHeader::parse(&frame[header_len..])
                .expect("APS security header parses");
        let aad_len = header_len + security_header_len;
        let mut aad = [0u8; 32];
        aad[..aad_len].copy_from_slice(&frame[..aad_len]);
        aad[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
        crate::security::ApsSecurity::new()
            .decrypt(&aad[..aad_len], &frame[aad_len..], key, &security_header)
            .expect("APS command decrypts")
    }

    #[test]
    fn verify_key_command_uses_spec_field_order() {
        let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
        let hash = [
            0x1A, 0xB1, 0x28, 0xDF, 0x16, 0x39, 0xA1, 0x24, 0x6A, 0xAB, 0xA7, 0x2A, 0x6A, 0x55,
            0x91, 0x24,
        ];

        assert_eq!(
            build_verify_key_command(&ieee, 0x04, &hash),
            [
                0x0F, 0x04, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02, 0x1A, 0xB1, 0x28, 0xDF,
                0x16, 0x39, 0xA1, 0x24, 0x6A, 0xAB, 0xA7, 0x2A, 0x6A, 0x55, 0x91, 0x24,
            ]
        );
    }

    #[test]
    fn request_key_frame_matches_telink_data_key_security() {
        let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
        let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
        let security = crate::security::ApsSecurity::new();
        let mut frame = [0u8; 80];

        let len = build_tc_secured_command_frame(
            &security,
            security.default_tc_link_key(),
            &ieee,
            0x5A,
            0x0506_0708,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &command,
            &mut frame,
        )
        .unwrap();

        assert_eq!(
            &frame[..len],
            &[
                0x21, 0x5A, 0x20, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
                0x02, 0x14, 0x4D, 0xE4, 0x98, 0x93, 0x4A,
            ]
        );

        assert_secured_command_round_trip(
            &security,
            security.default_tc_link_key(),
            crate::security::KEY_ID_DATA_KEY,
            &frame[..len],
            &command,
        );
    }

    #[test]
    fn request_key_frame_matches_key_load_security() {
        let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
        let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
        let security = crate::security::ApsSecurity::new();
        let key = crate::security::derive_key_load_key(security.default_tc_link_key());
        let mut frame = [0u8; 80];

        let len = build_tc_secured_command_frame(
            &security,
            &key,
            &ieee,
            0x5A,
            0x0506_0708,
            crate::security::KEY_ID_KEY_LOAD,
            false,
            &command,
            &mut frame,
        )
        .unwrap();

        assert_eq!(
            &frame[..len],
            &[
                0x21, 0x5A, 0x38, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
                0x02, 0xE4, 0xCF, 0x3E, 0x3F, 0xED, 0x1E,
            ]
        );

        assert_secured_command_round_trip(
            &security,
            &key,
            crate::security::KEY_ID_KEY_LOAD,
            &frame[..len],
            &command,
        );
    }

    #[test]
    fn request_key_frame_matches_key_transport_security() {
        let ieee = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
        let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
        let security = crate::security::ApsSecurity::new();
        let key = crate::security::derive_key_transport_key(security.default_tc_link_key());
        let mut frame = [0u8; 80];

        let len = build_tc_secured_command_frame(
            &security,
            &key,
            &ieee,
            0x5A,
            0x0506_0708,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut frame,
        )
        .unwrap();

        assert_eq!(
            &frame[..len],
            &[
                0x21, 0x5A, 0x30, 0x08, 0x07, 0x06, 0x05, 0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55,
                0x02, 0x8C, 0xE2, 0x6A, 0x40, 0xE2, 0xAE,
            ]
        );

        assert_secured_command_round_trip(
            &security,
            &key,
            crate::security::KEY_ID_KEY_TRANSPORT,
            &frame[..len],
            &command,
        );
    }

    fn assert_secured_command_round_trip(
        security: &crate::security::ApsSecurity,
        key: &crate::security::AesKey,
        expected_key_identifier: u8,
        frame: &[u8],
        command: &[u8],
    ) {
        let (_, header_len) = ApsHeader::parse(frame).unwrap();
        let (security_header, security_header_len) =
            crate::security::ApsSecurityHeader::parse(&frame[header_len..]).unwrap();
        assert_eq!(
            crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
            expected_key_identifier
        );
        assert!(security_header.source_address.is_some());

        let aad_len = header_len + security_header_len;
        let mut authenticated_header = [0u8; 16];
        authenticated_header[..aad_len].copy_from_slice(&frame[..aad_len]);
        authenticated_header[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
        let plaintext = security
            .decrypt(
                &authenticated_header[..aad_len],
                &frame[aad_len..],
                key,
                &security_header,
            )
            .unwrap();
        assert_eq!(plaintext.as_slice(), command);
    }

    #[test]
    fn confirm_key_command_uses_spec_field_order() {
        let destination = [0x25, 0x24, 0x23, 0x22, 0x21, 0x4E, 0x55, 0x02];
        let mut command = [0u8; 10];
        command[0] = 0x00;
        command[1] = WIRE_KEY_TYPE_TC_LINK;
        command[2..].copy_from_slice(&destination);

        assert_eq!(
            parse_confirm_key_command(&command),
            Some(ConfirmKeyCommand {
                status: 0x00,
                key_type: WIRE_KEY_TYPE_TC_LINK,
                destination,
            })
        );
        assert_eq!(parse_confirm_key_command(&command[..9]), None);
    }

    #[test]
    fn unique_trust_center_link_key_replaces_global_key() {
        let trust_center = [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xF0, 0x01, 0x02];
        let unique_key = [0xA5; 16];
        let mut security = crate::security::ApsSecurity::new();
        security
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: trust_center,
                key: unique_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        assert_eq!(trust_center_link_key(&security, &trust_center), unique_key);
        assert_eq!(
            trust_center_link_key(&security, &[0xBB; 8]),
            *security.default_tc_link_key()
        );
    }

    #[cfg(feature = "global-aps-counter")]
    fn global_test_entry(partner: [u8; 8], key: [u8; 16]) -> crate::security::ApsLinkKeyEntry {
        crate::security::ApsLinkKeyEntry {
            partner_address: partner,
            key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x100,
            outgoing_frame_counter_limit: 0x500,
            incoming_frame_counter: 0,
            incoming_frame_counter_valid: false,
        }
    }

    #[test]
    #[cfg(feature = "global-aps-counter")]
    fn global_aps_counter_refuses_every_secured_send_until_installed() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.security_mut().clear_global_outgoing_counter();
        aps.nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(0x2000, 0x2400);
        aps.security_mut()
            .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
            .unwrap();
        // Neither a unique key nor the preconfigured global key may fall back
        // to a per-key or the NWK counter.
        assert!(
            aps.next_key_pair_material(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
                .is_none()
        );
        assert!(aps.next_default_tc_link_key_frame_counter().is_none());
        assert_eq!(aps.nwk().nib().outgoing_frame_counter, 0x2000);
    }

    #[test]
    #[cfg(feature = "global-aps-counter")]
    fn global_aps_counter_is_shared_by_every_key_and_leaves_per_key_counters_alone() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.security_mut().clear_global_outgoing_counter();
        aps.nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(0x2000, 0x2400);
        let default_key = *aps.security().default_tc_link_key();
        aps.security_mut()
            .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
            .unwrap();
        aps.security_mut()
            .add_key(global_test_entry([0x22; 8], default_key))
            .unwrap();
        assert!(
            aps.security_mut()
                .set_global_outgoing_counter(0x9000, 0x9400)
        );

        let unique = aps
            .next_key_pair_material(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        let global = aps
            .next_key_pair_material(&[0x22; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        let preconfigured = aps.next_default_tc_link_key_frame_counter().unwrap();
        assert_eq!(
            (unique.frame_counter, global.frame_counter, preconfigured),
            (0x9000, 0x9001, 0x9002)
        );
        // The NWK counter and the per-key entries are untouched.
        assert_eq!(aps.nwk().nib().outgoing_frame_counter, 0x2000);
        let entry = aps
            .security()
            .find_key(&[0x11; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.outgoing_frame_counter, 0x100);
        // A key-pair entry that does not exist still gets no counter.
        assert!(
            aps.next_key_pair_material(&[0x33; 8], crate::security::ApsKeyType::TrustCenterLinkKey)
                .is_none()
        );
        assert_eq!(
            aps.security().global_outgoing_counter(),
            Some(crate::security::GlobalApsCounter {
                current: 0x9003,
                limit: 0x9400
            })
        );
    }

    #[test]
    #[cfg(feature = "global-aps-counter")]
    fn global_aps_counter_never_reaches_its_limit_and_only_moves_forward() {
        let mut security = crate::security::ApsSecurity::new();
        security
            .add_key(global_test_entry([0x11; 8], [0xA1; 16]))
            .unwrap();
        assert!(security.set_global_outgoing_counter(10, 12));
        let tclk = crate::security::ApsKeyType::TrustCenterLinkKey;
        assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(10));
        assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(11));
        assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), None);
        // Lowering either bound is refused; extending works.
        assert!(!security.set_global_outgoing_counter(11, 0x500));
        assert!(!security.set_global_outgoing_counter(12, 11));
        assert!(!security.set_global_outgoing_counter(13, 12));
        assert!(security.set_global_outgoing_counter(12, 0x40C));
        assert_eq!(security.next_frame_counter(&[0x11; 8], tclk), Some(12));
        // Leaving the network drops the reservation.
        security.clear_keys();
        assert_eq!(security.global_outgoing_counter(), None);
        assert_eq!(security.next_global_frame_counter(), None);
    }

    #[test]
    // Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
    // them (see the `global_aps_counter_*` tests).
    #[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
    fn installed_default_tc_keys_share_the_durable_global_counter() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        let first = [0x11; 8];
        let second = [0x22; 8];
        let default_key = *aps.security().default_tc_link_key();
        aps.nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(0x2000, 0x2400);
        for partner in [first, second] {
            aps.security_mut()
                .add_key(crate::security::ApsLinkKeyEntry {
                    partner_address: partner,
                    key: default_key,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    outgoing_frame_counter: 0x100,
                    outgoing_frame_counter_limit: 0x500,
                    incoming_frame_counter: 7,
                    incoming_frame_counter_valid: true,
                })
                .unwrap();
        }

        let first_material = aps
            .next_key_pair_material(&first, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        let second_material = aps
            .next_key_pair_material(&second, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();

        assert_eq!(first_material.frame_counter, 0x2000);
        assert_eq!(second_material.frame_counter, 0x2001);
        assert_eq!(
            first_material.origin,
            crate::security::ApsKeyOrigin::PreconfiguredGlobal
        );
        assert_eq!(
            second_material.origin,
            crate::security::ApsKeyOrigin::PreconfiguredGlobal
        );
        for partner in [first, second] {
            let entry = aps
                .security()
                .find_key(&partner, crate::security::ApsKeyType::TrustCenterLinkKey)
                .unwrap();
            assert_eq!(entry.outgoing_frame_counter, 0x100);
            assert_eq!(entry.incoming_frame_counter, 7);
        }
    }

    #[test]
    #[cfg(feature = "router")]
    fn trust_center_key_install_carries_the_outgoing_counter_forward() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.nwk_mut().nib_mut().outgoing_frame_counter = 0x1234;

        let unique_key = [0xA5; 16];
        let mut transport_key = [0u8; 33];
        transport_key[0] = WIRE_KEY_TYPE_TC_LINK;
        transport_key[1..17].copy_from_slice(&unique_key);
        transport_key[17..25].copy_from_slice(&LOCAL_IEEE);
        transport_key[25..33].copy_from_slice(&TC_IEEE);

        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: true,
                aps_used_distributed_link_key: false,
            },
        );

        let entry = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.key, unique_key);
        assert_eq!(entry.outgoing_frame_counter, 0x1234);
    }

    #[test]
    #[cfg(feature = "router")]
    fn trust_center_key_reinstall_never_regresses_existing_counters() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.nwk_mut().nib_mut().outgoing_frame_counter = 0x1200;
        let key = [0xA5; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x1400,
                outgoing_frame_counter_limit: 0x1800,
                incoming_frame_counter: 0x2200,
                incoming_frame_counter_valid: true,
            })
            .unwrap();

        let mut transport_key = [0u8; 33];
        transport_key[0] = WIRE_KEY_TYPE_TC_LINK;
        transport_key[1..17].copy_from_slice(&key);
        transport_key[17..25].copy_from_slice(&LOCAL_IEEE);
        transport_key[25..33].copy_from_slice(&TC_IEEE);
        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );

        let entry = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.outgoing_frame_counter, 0x1400);
        assert_eq!(entry.incoming_frame_counter, 0x2200);
        assert!(entry.incoming_frame_counter_valid);
    }

    #[test]
    #[cfg(feature = "router")]
    fn duplicate_application_transport_key_preserves_existing_counters() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.set_application_link_key_installation_enabled(true);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let application_key = [0xA3; 16];
        let partner = [0x44; 8];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: partner,
                key: application_key,
                key_type: crate::security::ApsKeyType::ApplicationLinkKey,
                outgoing_frame_counter: 0x1800,
                outgoing_frame_counter_limit: 0x1C00,
                incoming_frame_counter: 0x2200,
                incoming_frame_counter_valid: true,
            })
            .unwrap();
        let mut transport_key = [0u8; 26];
        transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
        transport_key[1..17].copy_from_slice(&application_key);
        transport_key[17..25].copy_from_slice(&partner);
        transport_key[25] = 1;

        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );

        let entry = aps
            .security()
            .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
            .unwrap();
        assert_eq!(entry.outgoing_frame_counter, 0x1800);
        assert_eq!(entry.outgoing_frame_counter_limit, 0x1C00);
        assert_eq!(entry.incoming_frame_counter, 0x2200);
        assert!(entry.incoming_frame_counter_valid);
        assert!(!aps.application_key_persistence_pending());
    }

    /// Finding F12: an application link key naming an unassigned,
    /// broadcast or the local IEEE address as partner is ignored.
    #[test]
    #[cfg(feature = "router")]
    fn application_transport_key_rejects_invalid_partner_addresses() {
        for partner in [[0u8; 8], [0xFF; 8], LOCAL_IEEE] {
            let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
            aps.set_application_link_key_installation_enabled(true);
            aps.aib_mut().aps_trust_center_address = TC_IEEE;
            let mut transport_key = [0u8; 26];
            transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
            transport_key[1..17].copy_from_slice(&[0xA3; 16]);
            transport_key[17..25].copy_from_slice(&partner);
            transport_key[25] = 1;
            aps.handle_transport_key(
                &transport_key,
                ShortAddress::COORDINATOR,
                IncomingCommandSecurity {
                    nwk_secured: true,
                    nwk_source: Some(TC_IEEE),
                    nwk_originator: Some(TC_IEEE),
                    aps_secured: true,
                    aps_source: Some(TC_IEEE),
                    aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                    aps_used_default_link_key: false,
                    aps_used_distributed_link_key: false,
                },
            );
            assert!(
                aps.security()
                    .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
                    .is_none(),
                "partner {partner:02X?} must be rejected"
            );
            assert!(!aps.application_key_persistence_pending());
        }

        // A valid partner is still installed.
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.set_application_link_key_installation_enabled(true);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let mut transport_key = [0u8; 26];
        transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
        transport_key[1..17].copy_from_slice(&[0xA3; 16]);
        transport_key[17..25].copy_from_slice(&[0x44; 8]);
        transport_key[25] = 1;
        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );
        assert!(
            aps.security()
                .find_key(&[0x44; 8], crate::security::ApsKeyType::ApplicationLinkKey)
                .is_some()
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn application_transport_key_is_disabled_without_durable_table_ownership() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let partner = [0x44; 8];
        let mut transport_key = [0u8; 26];
        transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
        transport_key[1..17].copy_from_slice(&[0xA3; 16]);
        transport_key[17..25].copy_from_slice(&partner);
        transport_key[25] = 1;

        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );

        assert!(
            aps.security()
                .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
                .is_none()
        );
        assert!(!aps.application_key_persistence_pending());
    }

    #[test]
    #[cfg(feature = "router")]
    fn new_application_transport_key_requires_a_durable_commit() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.set_application_link_key_installation_enabled(true);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let partner = [0x44; 8];
        let mut transport_key = [0u8; 26];
        transport_key[0] = WIRE_KEY_TYPE_APPLICATION_LINK;
        transport_key[1..17].copy_from_slice(&[0xA3; 16]);
        transport_key[17..25].copy_from_slice(&partner);
        transport_key[25] = 1;

        aps.handle_transport_key(
            &transport_key,
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_LOAD),
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            },
        );

        assert!(aps.application_key_persistence_pending());
        assert_eq!(
            aps.security()
                .find_key(&partner, crate::security::ApsKeyType::ApplicationLinkKey)
                .unwrap()
                .key,
            [0xA3; 16]
        );
        aps.complete_application_key_persistence();
        assert!(!aps.application_key_persistence_pending());
    }

    #[test]
    #[cfg(feature = "router")]
    fn tc_verify_key_is_aps_unsecured_and_does_not_consume_the_tclk_counter() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        assert_eq!(
            block_on(aps.send_tc_verify_key(ShortAddress::COORDINATOR)),
            Err(ApsStatus::SecurityFail)
        );
        assert!(aps.nwk().mac().tx_history().is_empty());

        let key = [0xA5; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x1234,
                // Verify-Key must still send at the limit because it has no
                // APS auxiliary security header and spends no TCLK counter.
                outgoing_frame_counter_limit: 0x1234,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        block_on(aps.send_tc_verify_key(ShortAddress::COORDINATOR)).unwrap();
        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert!(nwk_header.frame_control.security);

        let frame = nwk_payload(&history[0]);
        let (header, header_len) = ApsHeader::parse(&frame).unwrap();
        assert_eq!(header_len, 2);
        assert_eq!(frame[0], 0x01);
        assert_eq!(
            ApsFrameType::from_u8(header.frame_control.frame_type),
            Some(ApsFrameType::Command)
        );
        assert_eq!(
            ApsDeliveryMode::from_u8(header.frame_control.delivery_mode),
            Some(ApsDeliveryMode::Unicast)
        );
        assert!(!header.frame_control.security);
        assert!(!header.frame_control.ack_request);
        let hash = crate::security::derive_verify_key_hash(&key);
        assert_eq!(
            &frame[header_len..],
            &build_verify_key_command(&LOCAL_IEEE, WIRE_KEY_TYPE_TC_LINK, &hash)
        );
        assert_eq!(frame.len(), 28);

        let key_entry = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(key_entry.outgoing_frame_counter, 0x1234);
        assert_eq!(
            aps.security_handshake_stats().last_verify_key_frame_counter,
            0
        );
        assert_eq!(
            aps.security_handshake_stats().last_verify_key_trust_center,
            TC_IEEE
        );
        assert_eq!(aps.security_handshake_stats().verify_key_sent, 1);
    }

    #[test]
    #[cfg(feature = "router")]
    fn network_transport_key_has_the_complete_descriptor_and_real_aps_security() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.nwk_mut().nib_mut().permit_joining = true;
        let child = aps
            .nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let transported_key = [0xA5; 16];

        block_on(aps.send_transport_key(
            child,
            &CHILD_IEEE,
            0x01,
            &transported_key,
            7,
            &LOCAL_IEEE,
        ))
        .unwrap();

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let on_air = history[0].payload.as_slice();
        let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
        assert!(
            !nwk_header.frame_control.security,
            "the joining child does not know the NWK key yet"
        );
        let aps_frame = &on_air[nwk_header_len..];
        let (aps_header, aps_header_len) = ApsHeader::parse(aps_frame).unwrap();
        assert!(!aps_header.frame_control.ack_request);
        let (security_header, _) =
            crate::security::ApsSecurityHeader::parse(&aps_frame[aps_header_len..]).unwrap();
        assert_eq!(
            crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
            crate::security::KEY_ID_KEY_TRANSPORT
        );
        let transport_key =
            crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
        let command = aps_command(aps_frame, &transport_key);
        assert_eq!(command.len(), 35);
        assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
        assert_eq!(command[1], 0x01);
        assert_eq!(&command[2..18], &transported_key);
        assert_eq!(command[18], 7);
        assert_eq!(&command[19..27], &CHILD_IEEE);
        assert_eq!(&command[27..35], &LOCAL_IEEE);
    }

    #[test]
    #[cfg(feature = "router")]
    fn distributed_network_transport_uses_the_global_key_and_ff_source_descriptor() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
        aps.security_mut()
            .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
        aps.nwk_mut().nib_mut().permit_joining = true;
        let child = aps
            .nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let transported_key = [0xD5; 16];

        block_on(aps.send_distributed_network_key(child, &CHILD_IEEE, &transported_key, 3))
            .unwrap();

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let on_air = history[0].payload.as_slice();
        let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
        assert!(!nwk_header.frame_control.security);
        let aps_frame = &on_air[nwk_header_len..];
        let (_aps_header, aps_header_len) = ApsHeader::parse(aps_frame).unwrap();
        let (security_header, _) =
            crate::security::ApsSecurityHeader::parse(&aps_frame[aps_header_len..]).unwrap();
        assert_eq!(security_header.source_address, Some(LOCAL_IEEE));
        let transport_key = crate::security::derive_key_transport_key(
            &crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
        let command = aps_command(aps_frame, &transport_key);
        assert_eq!(&command[2..18], &transported_key);
        assert_eq!(command[18], 3);
        assert_eq!(&command[19..27], &CHILD_IEEE);
        assert_eq!(&command[27..35], &BROADCAST_IEEE);
    }

    #[test]
    #[cfg(feature = "router")]
    fn remove_device_is_data_key_secured_and_names_the_target() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        let parent_short = aps
            .nwk_mut()
            .handle_child_association(
                PARENT_IEEE,
                CapabilityInfo {
                    device_type_ffd: true,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: false,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let parent_key = [0x6A; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: PARENT_IEEE,
                key: parent_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x1000,
                outgoing_frame_counter_limit: 0x1400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        block_on(aps.send_remove_device(&PARENT_IEEE, &CHILD_IEEE)).unwrap();

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert_eq!(nwk_header.dst_addr, parent_short);
        assert!(nwk_header.frame_control.security);
        let frame = nwk_payload(&history[0]);
        let (header, header_len) = ApsHeader::parse(&frame).unwrap();
        assert!(header.frame_control.security);
        assert!(!header.frame_control.ack_request);
        let (security_header, _) =
            crate::security::ApsSecurityHeader::parse(&frame[header_len..]).unwrap();
        assert_eq!(
            crate::security::ApsSecurityHeader::key_identifier(security_header.security_control),
            crate::security::KEY_ID_DATA_KEY
        );
        let command = aps_command(&frame, &parent_key);
        assert_eq!(command[0], crate::frames::ApsCommandId::RemoveDevice as u8);
        assert_eq!(&command[1..], &CHILD_IEEE);
    }

    #[test]
    #[cfg(feature = "router")]
    fn application_key_transport_names_the_other_endpoint_and_is_not_installed_at_the_tc() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        let child_short = aps
            .nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let parent_short = aps
            .nwk_mut()
            .handle_child_association(
                PARENT_IEEE,
                CapabilityInfo {
                    device_type_ffd: true,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let child_tclk = [0x71; 16];
        let parent_tclk = [0x72; 16];
        for (address, key) in [(CHILD_IEEE, child_tclk), (PARENT_IEEE, parent_tclk)] {
            aps.security_mut()
                .add_key(crate::security::ApsLinkKeyEntry {
                    partner_address: address,
                    key,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    outgoing_frame_counter: 0x100,
                    outgoing_frame_counter_limit: 0x500,
                    incoming_frame_counter: 0,
                    incoming_frame_counter_valid: false,
                })
                .unwrap();
        }
        let application_key = [0xA3; 16];

        block_on(aps.send_application_link_key(&CHILD_IEEE, &PARENT_IEEE, &application_key, true))
            .unwrap();
        block_on(aps.send_application_link_key(&PARENT_IEEE, &CHILD_IEEE, &application_key, false))
            .unwrap();

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 2);
        for (record, short, base_key, partner, initiator) in [
            (&history[0], child_short, child_tclk, PARENT_IEEE, 1u8),
            (&history[1], parent_short, parent_tclk, CHILD_IEEE, 0u8),
        ] {
            let (nwk_header, _) =
                zigbee_nwk::frames::NwkHeader::parse(record.payload.as_slice()).unwrap();
            assert_eq!(nwk_header.dst_addr, short);
            assert!(nwk_header.frame_control.security);
            let frame = nwk_payload(record);
            let (aps_header, _) = ApsHeader::parse(&frame).unwrap();
            assert!(aps_header.frame_control.security);
            assert!(!aps_header.frame_control.ack_request);
            let key_load = crate::security::derive_key_load_key(&base_key);
            let command = aps_command(&frame, &key_load);
            assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
            assert_eq!(command[1], WIRE_KEY_TYPE_APPLICATION_LINK);
            assert_eq!(&command[2..18], &application_key);
            assert_eq!(&command[18..26], &partner);
            assert_eq!(command[26], initiator);
        }
        assert!(
            aps.security()
                .key_table()
                .iter()
                .all(|entry| entry.key_type != crate::security::ApsKeyType::ApplicationLinkKey)
        );
    }

    #[test]
    // Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
    // them (see the `global_aps_counter_*` tests).
    #[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
    fn confirm_key_success_uses_the_candidate_key_and_resets_only_a_stale_floor() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        aps.nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: true,
                    security_capable: false,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let candidate_key = [0x6B; 16];
        // The previous key's committed floor is carried into the candidate.
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: [0x6A; 16],
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x1000,
                outgoing_frame_counter_limit: 0x2400,
                incoming_frame_counter: 77,
                incoming_frame_counter_valid: true,
            })
            .unwrap();
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: candidate_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x2000,
                outgoing_frame_counter_limit: 0x2400,
                incoming_frame_counter: 77,
                incoming_frame_counter_valid: true,
            })
            .unwrap();

        block_on(aps.send_confirm_key(
            &CHILD_IEEE,
            ApsStatus::Success as u8,
            WIRE_KEY_TYPE_TC_LINK,
        ))
        .unwrap();

        let frame = nwk_payload(&aps.nwk().mac().tx_history()[0]);
        let (header, _) = ApsHeader::parse(&frame).unwrap();
        assert!(header.frame_control.security);
        assert!(!header.frame_control.ack_request);
        let command = aps_command(&frame, &candidate_key);
        assert_eq!(
            command.as_slice(),
            &[
                crate::frames::ApsCommandId::ConfirmKey as u8,
                ApsStatus::Success as u8,
                WIRE_KEY_TYPE_TC_LINK,
                CHILD_IEEE[0],
                CHILD_IEEE[1],
                CHILD_IEEE[2],
                CHILD_IEEE[3],
                CHILD_IEEE[4],
                CHILD_IEEE[5],
                CHILD_IEEE[6],
                CHILD_IEEE[7],
            ]
        );
        let entry = aps
            .security()
            .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.outgoing_frame_counter, 0x2001);
        assert_eq!(entry.incoming_frame_counter, 0);
        assert!(!entry.incoming_frame_counter_valid);

        // Finding F9: once a frame has been verified under the confirmed
        // key, a later Confirm-Key for the same key must not lower the floor.
        aps.security_mut().commit_frame_counter(
            &CHILD_IEEE,
            crate::security::ApsKeyType::TrustCenterLinkKey,
            90,
        );
        block_on(aps.send_confirm_key(
            &CHILD_IEEE,
            ApsStatus::Success as u8,
            WIRE_KEY_TYPE_TC_LINK,
        ))
        .unwrap();
        let entry = aps
            .security()
            .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.incoming_frame_counter, 90);
        assert!(entry.incoming_frame_counter_valid);
    }

    /// Finding F9: a Confirm-Key for a key whose replay floor was committed
    /// under that same key (e.g. re-verification after a TC reboot restored
    /// the key table) keeps the floor.
    #[test]
    #[cfg(feature = "router")]
    fn confirm_key_for_an_unchanged_key_keeps_the_replay_floor() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut()
            .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
        let key = [0x6B; 16];
        let entry = crate::security::ApsLinkKeyEntry {
            partner_address: CHILD_IEEE,
            key,
            key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
            outgoing_frame_counter: 0x2000,
            outgoing_frame_counter_limit: 0x2400,
            incoming_frame_counter: 77,
            incoming_frame_counter_valid: true,
        };
        aps.security_mut().add_key(entry.clone()).unwrap();
        // Re-installing the same key value does not make the floor stale.
        aps.security_mut().add_key(entry).unwrap();
        block_on(aps.send_confirm_key_to(
            CHILD_SHORT,
            &CHILD_IEEE,
            ApsStatus::Success as u8,
            WIRE_KEY_TYPE_TC_LINK,
        ))
        .unwrap();
        let entry = aps
            .security()
            .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.incoming_frame_counter, 77);
        assert!(entry.incoming_frame_counter_valid);
    }

    #[test]
    #[cfg(feature = "router")]
    fn confirm_key_failure_without_a_key_is_aps_unsecured() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        aps.nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: true,
                    security_capable: false,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();

        block_on(aps.send_confirm_key(
            &CHILD_IEEE,
            ApsStatus::SecurityFail as u8,
            WIRE_KEY_TYPE_TC_LINK,
        ))
        .unwrap();

        let frame = nwk_payload(&aps.nwk().mac().tx_history()[0]);
        let (header, _) = ApsHeader::parse(&frame).unwrap();
        assert!(!header.frame_control.security);
        assert_eq!(
            aps_command(&frame, &[0u8; 16]).as_slice(),
            &[
                crate::frames::ApsCommandId::ConfirmKey as u8,
                ApsStatus::SecurityFail as u8,
                WIRE_KEY_TYPE_TC_LINK,
                CHILD_IEEE[0],
                CHILD_IEEE[1],
                CHILD_IEEE[2],
                CHILD_IEEE[3],
                CHILD_IEEE[4],
                CHILD_IEEE[5],
                CHILD_IEEE[6],
                CHILD_IEEE[7],
            ]
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn initial_network_key_is_tunneled_through_a_remote_parent() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        let parent_short = aps
            .nwk_mut()
            .handle_child_association(
                PARENT_IEEE,
                CapabilityInfo {
                    device_type_ffd: true,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: false,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let child_key = [0x6C; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: child_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0x3000,
                outgoing_frame_counter_limit: 0x3400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        let network_key = [0xA6; 16];

        block_on(aps.send_initial_network_key(
            &PARENT_IEEE,
            CHILD_SHORT,
            &CHILD_IEEE,
            &network_key,
            9,
        ))
        .unwrap();

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert_eq!(nwk_header.dst_addr, parent_short);
        assert!(nwk_header.frame_control.security);
        let outer_frame = nwk_payload(&history[0]);
        let (outer_header, _) = ApsHeader::parse(&outer_frame).unwrap();
        assert!(!outer_header.frame_control.security);
        assert!(!outer_header.frame_control.ack_request);
        let outer_command = aps_command(&outer_frame, &[0u8; 16]);
        assert_eq!(outer_command[0], crate::frames::ApsCommandId::Tunnel as u8);
        assert_eq!(&outer_command[1..9], &CHILD_IEEE);

        let tunneled = &outer_command[9..];
        let (inner_header, _) = ApsHeader::parse(tunneled).unwrap();
        assert!(inner_header.frame_control.security);
        assert!(!inner_header.frame_control.ack_request);
        let transport_key = crate::security::derive_key_transport_key(&child_key);
        let inner_command = aps_command(tunneled, &transport_key);
        assert_eq!(
            inner_command[0],
            crate::frames::ApsCommandId::TransportKey as u8
        );
        assert_eq!(inner_command[1], WIRE_KEY_TYPE_NETWORK);
        assert_eq!(&inner_command[2..18], &network_key);
        assert_eq!(inner_command[18], 9);
        assert_eq!(&inner_command[19..27], &CHILD_IEEE);
        assert_eq!(&inner_command[27..35], &LOCAL_IEEE);
    }

    #[test]
    #[cfg(feature = "router")]
    fn apsme_link_key_transport_requires_a_durable_counter_reservation() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.nwk_mut().nib_mut().permit_joining = true;
        aps.nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: true,
                    security_capable: false,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let key = [0xB7; 16];

        assert_eq!(
            block_on(
                aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                    dst_address: CHILD_IEEE,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    key,
                    key_seq_number: 0,
                    link_key_counter_reservation: None,
                })
            ),
            ApsStatus::InvalidParameter
        );
        assert!(aps.nwk().mac().tx_history().is_empty());
        assert!(crate::apsme::ApsFrameCounterReservation::new(0x2000, 0x2000).is_none());

        let reservation = crate::apsme::ApsFrameCounterReservation::new(0x2000, 0x2400).unwrap();
        assert_eq!(
            block_on(
                aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                    dst_address: CHILD_IEEE,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    key,
                    key_seq_number: 0,
                    link_key_counter_reservation: Some(reservation),
                })
            ),
            ApsStatus::Success
        );
        assert_eq!(aps.nwk().mac().tx_history().len(), 1);
        let entry = aps
            .security()
            .find_key(&CHILD_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(entry.key, key);
        assert_eq!(entry.outgoing_frame_counter, 0x2000);
        assert_eq!(entry.outgoing_frame_counter_limit, 0x2400);
    }

    #[test]
    #[cfg(feature = "router")]
    fn apsme_broadcast_key_rotation_uses_nwk_security_and_requested_sequence() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        let next_key = [0xB4; 16];
        assert_eq!(
            block_on(
                aps.apsme_transport_key(&crate::apsme::ApsmeTransportKeyRequest {
                    dst_address: BROADCAST_IEEE,
                    key_type: crate::security::ApsKeyType::NetworkKey,
                    key: next_key,
                    key_seq_number: 7,
                    link_key_counter_reservation: None,
                })
            ),
            ApsStatus::Success
        );

        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert_eq!(nwk_header.dst_addr, ShortAddress::BROADCAST);
        assert!(nwk_header.frame_control.security);
        let transport = nwk_payload(&history[0]);
        let command = aps_command(&transport, &[0; 16]);
        assert_eq!(command[0], crate::frames::ApsCommandId::TransportKey as u8);
        assert_eq!(command[1], 0x01);
        assert_eq!(&command[2..18], &next_key);
        assert_eq!(command[18], 7);
        assert_eq!(&command[19..27], &BROADCAST_NETWORK_KEY_DESTINATION);

        assert_eq!(
            block_on(aps.apsme_switch_key(&crate::apsme::ApsmeSwitchKeyRequest {
                dst_address: BROADCAST_IEEE,
                key_seq_number: 7,
            })),
            ApsStatus::Success
        );
        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 2);
        let (switch_nwk_header, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[1].payload.as_slice()).unwrap();
        assert_eq!(
            switch_nwk_header.dst_addr,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE
        );
        let switch = nwk_payload(&history[1]);
        assert_eq!(
            aps_command(&switch, &[0; 16]).as_slice(),
            &[crate::frames::ApsCommandId::SwitchKey as u8, 7]
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn unicast_switch_key_neither_requests_ack_nor_retransmits() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut()
            .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
        let key = [0x77; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        block_on(aps.send_switch_key(CHILD_SHORT, &CHILD_IEEE, 7)).unwrap();
        let history = aps.nwk().mac().tx_history();
        assert_eq!(history.len(), 1);
        let (nwk, _) = zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert_eq!(nwk.dst_addr, CHILD_SHORT);
        assert!(nwk.frame_control.security);
        let frame = nwk_payload(&history[0]);
        let (header, _) = ApsHeader::parse(&frame).unwrap();
        assert!(header.frame_control.security);
        assert!(!header.frame_control.ack_request);
        assert_eq!(
            aps_command(&frame, &key).as_slice(),
            &[crate::frames::ApsCommandId::SwitchKey as u8, 7]
        );
        assert!(aps.ack_handle(CHILD_SHORT.0, header.aps_counter).is_none());
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(aps.age_ack_table().is_empty());
    }

    #[test]
    #[cfg(feature = "router")]
    fn global_and_unique_update_device_variants_follow_security_policy() {
        let expected = [
            crate::frames::ApsCommandId::UpdateDevice as u8,
            CHILD_IEEE[0],
            CHILD_IEEE[1],
            CHILD_IEEE[2],
            CHILD_IEEE[3],
            CHILD_IEEE[4],
            CHILD_IEEE[5],
            CHILD_IEEE[6],
            CHILD_IEEE[7],
            CHILD_SHORT.0 as u8,
            (CHILD_SHORT.0 >> 8) as u8,
            crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8,
        ];

        let mut global = aps_node(DeviceType::Router, LOCAL_SHORT);
        global.aib_mut().aps_trust_center_address = TC_IEEE;
        block_on(global.send_update_device(
            &CHILD_IEEE,
            CHILD_SHORT,
            crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        ))
        .unwrap();
        let history = global.nwk().mac().tx_history();
        assert_eq!(
            history.len(),
            2,
            "global keys send both interoperable copies"
        );
        let encrypted = nwk_payload(&history[0]);
        let plain = nwk_payload(&history[1]);
        assert_eq!(
            aps_command(&encrypted, global.security.default_tc_link_key()).as_slice(),
            expected
        );
        assert_eq!(aps_command(&plain, &[0; 16]).as_slice(), expected);

        let unique_key = [0x77; 16];
        let mut unique = aps_node(DeviceType::Router, LOCAL_SHORT);
        unique.aib_mut().aps_trust_center_address = TC_IEEE;
        unique
            .security
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: unique_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        block_on(unique.send_update_device(
            &CHILD_IEEE,
            CHILD_SHORT,
            crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        ))
        .unwrap();
        let history = unique.nwk().mac().tx_history();
        assert_eq!(history.len(), 1, "a unique key needs no NWK-only copy");
        assert_eq!(
            aps_command(&nwk_payload(&history[0]), &unique_key).as_slice(),
            expected
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn update_device_copies_neither_request_ack_nor_retransmit() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;

        block_on(aps.send_update_device(
            &CHILD_IEEE,
            CHILD_SHORT,
            crate::apsme::ApsUpdateDeviceStatus::DeviceLeft,
        ))
        .unwrap();
        let history = aps.nwk().mac().tx_history();
        assert_eq!(
            history.len(),
            2,
            "the global-key compatibility copy remains"
        );

        let secured = nwk_payload(&history[0]);
        let plain = nwk_payload(&history[1]);
        let (secured_header, _) = ApsHeader::parse(&secured).unwrap();
        let (plain_header, _) = ApsHeader::parse(&plain).unwrap();
        assert!(!secured_header.frame_control.ack_request);
        assert!(!plain_header.frame_control.ack_request);
        assert!(
            aps.ack_handle(ShortAddress::COORDINATOR.0, secured_header.aps_counter)
                .is_none()
        );
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(aps.age_ack_table().is_empty());
    }

    #[test]
    #[cfg(feature = "router")]
    fn cancelled_ack_handle_cannot_clear_a_reused_counter_transaction() {
        let (mut aps, _) = secured_unicast_node(0x1000);
        let counter = send_secured_unicast(&mut aps);
        let stale = aps.ack_handle(CHILD_SHORT.0, counter).unwrap();
        aps.cancel_all_ack_tracking();
        assert_eq!(aps.ack_status(stale), None);

        aps.aps_counter = stale.aps_counter();
        let counter = send_secured_unicast(&mut aps);
        let current = aps.ack_handle(CHILD_SHORT.0, counter).unwrap();
        assert_eq!(current.destination(), stale.destination());
        assert_eq!(current.aps_counter(), stale.aps_counter());
        assert_ne!(current, stale);

        assert!(aps.confirm_ack_with_security(
            current.destination().0,
            current.aps_counter(),
            true
        ));
        aps.clear_ack_status(stale);
        assert_eq!(
            aps.ack_status(current),
            Some(crate::ApsAckStatus::Confirmed),
            "a stale reset-era handle must not clear the new transaction"
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn replayed_secured_ack_cannot_confirm_reused_counter_after_wrap() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let link_key = [0x6C; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: link_key,
                key_type: crate::security::ApsKeyType::ApplicationLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let aps_counter = 0xFE;
        let old_ack = secured_command_ack_frame(&link_key, &CHILD_IEEE, aps_counter, 0x0000_0100);

        aps.register_ack_pending(aps_counter, CHILD_SHORT.0, &[0x01])
            .expect("the old transaction is tracked");
        let old_handle = aps
            .ack_handle(CHILD_SHORT.0, aps_counter)
            .expect("the old transaction has a handle");
        let mut scratch = ApsFrameBuffer::new();
        aps.process_incoming_aps_frame(
            &old_ack,
            CHILD_SHORT,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert_eq!(
            aps.ack_status(old_handle),
            Some(crate::ApsAckStatus::Confirmed)
        );
        aps.clear_ack_status(old_handle);

        // Advance the one-octet APS sequence through a complete wrap, then
        // reuse the same (destination, APS counter) correlation tuple.
        aps.aps_counter = aps_counter.wrapping_add(1);
        for _ in 0..u8::MAX {
            let _ = aps.next_aps_counter();
        }
        let reused_counter = aps.next_aps_counter();
        assert_eq!(reused_counter, aps_counter);
        aps.register_ack_pending(reused_counter, CHILD_SHORT.0, &[0x02])
            .expect("the newer transaction is tracked");
        let current_handle = aps
            .ack_handle(CHILD_SHORT.0, reused_counter)
            .expect("the newer transaction has a distinct handle");
        assert_ne!(current_handle, old_handle);

        // Replaying the old secured ACK must stop at the replay gate. It may
        // not correlate with, confirm, or later remove the newer transaction.
        let mut replay_scratch = ApsFrameBuffer::new();
        aps.process_incoming_aps_frame(
            &old_ack,
            CHILD_SHORT,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut replay_scratch,
        );
        assert_eq!(
            aps.ack_status(current_handle),
            Some(crate::ApsAckStatus::Pending)
        );

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let retransmissions = aps.age_ack_table();
        assert_eq!(
            retransmissions.len(),
            1,
            "the replayed ACK must not remove the newer transaction"
        );

        let fresh_ack =
            secured_command_ack_frame(&link_key, &CHILD_IEEE, reused_counter, 0x0000_0101);
        let mut fresh_scratch = ApsFrameBuffer::new();
        aps.process_incoming_aps_frame(
            &fresh_ack,
            CHILD_SHORT,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut fresh_scratch,
        );
        assert_eq!(
            aps.ack_status(current_handle),
            Some(crate::ApsAckStatus::Confirmed),
            "a fresh accepted secured ACK still completes the transaction"
        );
    }

    #[cfg(feature = "router")]
    const UPDATE_ORIGINATOR: IeeeAddress = [0x44; 8];
    #[cfg(feature = "router")]
    const UPDATE_RELAY: IeeeAddress = [0x55; 8];

    /// Finding F5: a NWK-only-secured Update-Device relayed over several hops
    /// carries the relay's IEEE address in the NWK auxiliary header. The
    /// reported source must be the originating router named by the NWK
    /// header source, never the last hop; an unidentifiable originator is
    /// ignored rather than attributed to the relay.
    #[test]
    #[cfg(feature = "router")]
    fn nwk_only_update_device_source_is_the_nwk_originator_not_the_last_hop() {
        let mut command = [0u8; 12];
        command[0] = crate::frames::ApsCommandId::UpdateDevice as u8;
        command[1..9].copy_from_slice(&CHILD_IEEE);
        command[9..11].copy_from_slice(&CHILD_SHORT.0.to_le_bytes());
        command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
        let expected = |source_address| {
            Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
                crate::apsme::ApsmeUpdateDeviceIndication {
                    source_address,
                    device_address: CHILD_IEEE,
                    device_short_address: CHILD_SHORT,
                    status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                },
            ))
        };
        let tc = || {
            let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
            aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
            aps
        };
        let mut scratch = ApsFrameBuffer::new();

        // Originator unknown: the relay must not be blamed or trusted.
        let mut aps = tc();
        aps.nwk_mut()
            .update_neighbor_address(ShortAddress(0x6677), UPDATE_RELAY);
        aps.process_incoming_aps_frame(
            &unsecured_command_frame(&command, 1),
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
            &mut scratch,
        );
        assert_eq!(aps.take_pending_security_indication(), None);

        // Originator resolved from the NWK source short address.
        let mut aps = tc();
        aps.nwk_mut()
            .update_neighbor_address(ShortAddress(0x4455), UPDATE_ORIGINATOR);
        aps.process_incoming_aps_frame(
            &unsecured_command_frame(&command, 1),
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
            &mut scratch,
        );
        assert_eq!(
            aps.take_pending_security_indication(),
            expected(UPDATE_ORIGINATOR)
        );

        // Originator supplied from the NWK header extended source.
        let mut aps = tc();
        aps.process_incoming_aps_frame(
            &unsecured_command_frame(&command, 1),
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)).with_originator(UPDATE_ORIGINATOR),
            &mut scratch,
        );
        assert_eq!(
            aps.take_pending_security_indication(),
            expected(UPDATE_ORIGINATOR)
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn update_device_indication_rejects_reserved_status_and_own_identity() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut()
            .update_neighbor_address(ShortAddress(0x4455), UPDATE_ORIGINATOR);
        let mut command = [0u8; 12];
        command[0] = crate::frames::ApsCommandId::UpdateDevice as u8;
        command[1..9].copy_from_slice(&CHILD_IEEE);
        command[9..11].copy_from_slice(&CHILD_SHORT.0.to_le_bytes());
        command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
        let mut scratch = ApsFrameBuffer::new();

        let frame = unsecured_command_frame(&command, 1);
        aps.process_incoming_aps_frame(
            &frame,
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
            &mut scratch,
        );
        assert_eq!(
            aps.take_pending_security_indication(),
            Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
                crate::apsme::ApsmeUpdateDeviceIndication {
                    source_address: UPDATE_ORIGINATOR,
                    device_address: CHILD_IEEE,
                    device_short_address: CHILD_SHORT,
                    status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                }
            ))
        );
        aps.complete_security_indication_persistence();

        command[11] = 0x05;
        let frame = unsecured_command_frame(&command, 2);
        aps.process_incoming_aps_frame(
            &frame,
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
            &mut scratch,
        );
        assert!(aps.take_pending_security_indication().is_none());

        command[1..9].copy_from_slice(&LOCAL_IEEE);
        command[11] = crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin as u8;
        let frame = unsecured_command_frame(&command, 3);
        aps.process_incoming_aps_frame(
            &frame,
            ShortAddress(0x4455),
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(UPDATE_RELAY)),
            &mut scratch,
        );
        assert!(aps.take_pending_security_indication().is_none());
        assert_eq!(aps.security_handshake_stats().security_commands_ignored, 2);
    }

    #[test]
    #[cfg(feature = "router")]
    fn request_key_requires_aps_data_key_security_and_valid_type() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        let command = [crate::frames::ApsCommandId::RequestKey as u8, 0x04];
        let mut scratch = ApsFrameBuffer::new();

        let frame = unsecured_command_frame(&command, 1);
        aps.process_incoming_aps_frame(
            &frame,
            CHILD_SHORT,
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert!(aps.take_pending_security_indication().is_none());

        let mut secured = [0u8; 80];
        let secured_len = build_tc_secured_command_frame(
            aps.security(),
            aps.security().default_tc_link_key(),
            &CHILD_IEEE,
            2,
            1,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        aps.process_incoming_aps_frame(
            &secured[..secured_len],
            CHILD_SHORT,
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert_eq!(
            aps.take_pending_security_indication(),
            Some(crate::apsme::ApsmeSecurityIndication::RequestKey(
                crate::apsme::ApsmeRequestKeyIndication {
                    source_address: CHILD_IEEE,
                    key_type: crate::apsme::ApsRequestKeyType::TrustCenterLink,
                    partner_address: None,
                }
            ))
        );

        let invalid = [crate::frames::ApsCommandId::RequestKey as u8, 0x01];
        let invalid_len = build_tc_secured_command_frame(
            aps.security(),
            aps.security().default_tc_link_key(),
            &CHILD_IEEE,
            3,
            2,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &invalid,
            &mut secured,
        )
        .unwrap();
        aps.process_incoming_aps_frame(
            &secured[..invalid_len],
            CHILD_SHORT,
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert!(aps.take_pending_security_indication().is_none());
    }

    #[test]
    #[cfg(feature = "router")]
    fn verify_key_must_be_aps_unsecured_and_bind_its_declared_source() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        let hash = [0xA5; 16];
        let command = build_verify_key_command(&CHILD_IEEE, WIRE_KEY_TYPE_TC_LINK, &hash);
        let mut scratch = ApsFrameBuffer::new();

        let frame = unsecured_command_frame(&command, 1);
        aps.process_incoming_aps_frame(
            &frame,
            CHILD_SHORT,
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert_eq!(
            aps.take_pending_security_indication(),
            Some(crate::apsme::ApsmeSecurityIndication::VerifyKey(
                crate::apsme::ApsmeVerifyKeyIndication {
                    source_address: CHILD_IEEE,
                    key_type: WIRE_KEY_TYPE_TC_LINK,
                    hash,
                }
            ))
        );

        let mut secured = [0u8; 80];
        let secured_len = build_tc_secured_command_frame(
            aps.security(),
            aps.security().default_tc_link_key(),
            &CHILD_IEEE,
            2,
            1,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        aps.process_incoming_aps_frame(
            &secured[..secured_len],
            CHILD_SHORT,
            ShortAddress::COORDINATOR,
            200,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut scratch,
        );
        assert!(aps.take_pending_security_indication().is_none());
    }

    #[test]
    #[cfg(feature = "router")]
    fn coordinator_handles_its_child_update_locally_without_air_traffic() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;

        aps.indicate_local_update_device(
            CHILD_IEEE,
            CHILD_SHORT,
            crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        )
        .unwrap();

        assert!(aps.nwk().mac().tx_history().is_empty());
        assert_eq!(
            aps.take_pending_security_indication(),
            Some(crate::apsme::ApsmeSecurityIndication::UpdateDevice(
                crate::apsme::ApsmeUpdateDeviceIndication {
                    source_address: LOCAL_IEEE,
                    device_address: CHILD_IEEE,
                    device_short_address: CHILD_SHORT,
                    status: crate::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                }
            ))
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn tunneled_aps_frame_is_forwarded_unchanged_and_without_nwk_security() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::Router);
        nwk.set_joined(true);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = LOCAL_SHORT;
            nib.ieee_address = LOCAL_IEEE;
            nib.permit_joining = true;
        }
        let child = nwk
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: false,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        let mut aps = ApsLayer::new(nwk);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;

        let command = [crate::frames::ApsCommandId::TransportKey as u8, 0x01, 0xA5];
        let transport_key =
            crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
        let mut embedded = [0u8; 80];
        let embedded_len = build_tc_secured_command_frame(
            &aps.security,
            &transport_key,
            &TC_IEEE,
            1,
            2,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut embedded,
        )
        .unwrap();
        let mut tunnel_data = [0u8; 88];
        tunnel_data[..8].copy_from_slice(&CHILD_IEEE);
        tunnel_data[8..8 + embedded_len].copy_from_slice(&embedded[..embedded_len]);

        aps.handle_tunnel(
            &tunnel_data[..8 + embedded_len],
            ShortAddress::COORDINATOR,
            true,
            false,
        );
        let tunnel = aps.take_pending_tunnel().expect("the Tunnel is accepted");
        assert_eq!(tunnel.frame(), &embedded[..embedded_len]);
        block_on(aps.forward_tunnel(&tunnel)).unwrap();
        assert!(aps.nwk().indirect_queue().has_pending(child));

        block_on(
            aps.nwk_mut()
                .service_child_data_request(MacAddress::Short(TEST_PAN, child)),
        )
        .unwrap();
        let record = &aps.nwk().mac().tx_history()[0];
        let bytes = record.payload.as_slice();
        let (nwk_header, nwk_header_len) = zigbee_nwk::frames::NwkHeader::parse(bytes).unwrap();
        assert!(!nwk_header.frame_control.security);
        assert_eq!(&bytes[nwk_header_len..], &embedded[..embedded_len]);
    }

    #[test]
    #[cfg(feature = "router")]
    fn transport_key_requires_authenticated_trust_center_security() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = LOCAL_SHORT;
            nib.parent_address = ShortAddress::COORDINATOR;
            nib.ieee_address = LOCAL_IEEE;
        }
        let mut aps = ApsLayer::new(nwk);
        let transported_key = [0xA5; 16];
        let command = network_key_command(transported_key, 7, LOCAL_IEEE);
        let unsecured = unsecured_command_frame(&command, 1);
        let mut decrypted = ApsFrameBuffer::new();

        let _ = aps.process_incoming_aps_frame(
            &unsecured,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        assert!(aps.nwk().security().active_key().is_none());

        let transport_key =
            crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
        let mut secured = [0u8; 80];
        let secured_len = build_tc_secured_command_frame(
            &aps.security,
            &transport_key,
            &TC_IEEE,
            2,
            1,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        let _ = aps.process_incoming_aps_frame(
            &secured[..secured_len],
            CHILD_SHORT,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );

        let active = aps.nwk().security().active_key().unwrap();
        assert_eq!(active.key, transported_key);
        assert_eq!(active.seq_number, 7);
        assert_eq!(aps.aib().aps_trust_center_address, TC_IEEE);
        assert_eq!(
            aps.take_network_key_join_method(),
            Some(crate::NetworkKeyJoinMethod::CentralizedPreconfiguredGlobal)
        );
    }

    #[test]
    fn distributed_network_key_is_accepted_only_from_the_associated_parent() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = LOCAL_SHORT;
            nib.parent_address = CHILD_SHORT;
            nib.ieee_address = LOCAL_IEEE;
        }
        let mut aps = ApsLayer::new(nwk);
        aps.security_mut()
            .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
        let transported_key = [0xD7; 16];
        let command = network_key_command_from(transported_key, 4, LOCAL_IEEE, BROADCAST_IEEE);
        let transport_key = crate::security::derive_key_transport_key(
            &crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
        let mut secured = [0u8; 80];
        let secured_len = build_tc_secured_command_frame(
            &aps.security,
            &transport_key,
            &PARENT_IEEE,
            2,
            1,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        let mut decrypted = ApsFrameBuffer::new();

        aps.process_incoming_aps_frame(
            &secured[..secured_len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        assert!(aps.nwk().security().active_key().is_none());

        let secured_len = build_tc_secured_command_frame(
            &aps.security,
            &transport_key,
            &PARENT_IEEE,
            3,
            2,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        aps.process_incoming_aps_frame(
            &secured[..secured_len],
            CHILD_SHORT,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        assert_eq!(
            aps.nwk().security().active_key().map(|entry| entry.key),
            Some(transported_key)
        );
        assert_eq!(aps.aib().aps_trust_center_address, BROADCAST_IEEE);
        assert_eq!(
            aps.take_network_key_join_method(),
            Some(crate::NetworkKeyJoinMethod::DistributedSecurityGlobal)
        );
    }

    #[test]
    fn distributed_network_key_rejects_transport_under_the_wrong_global_key() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = LOCAL_SHORT;
            nib.parent_address = CHILD_SHORT;
            nib.ieee_address = LOCAL_IEEE;
        }
        let mut aps = ApsLayer::new(nwk);
        aps.security_mut()
            .set_distributed_security_link_key(crate::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY);
        let transported_key = [0xD8; 16];
        let command = network_key_command_from(transported_key, 5, LOCAL_IEEE, BROADCAST_IEEE);
        let wrong_transport_key =
            crate::security::derive_key_transport_key(aps.security.default_tc_link_key());
        let mut secured = [0u8; 80];
        let secured_len = build_tc_secured_command_frame(
            &aps.security,
            &wrong_transport_key,
            &PARENT_IEEE,
            2,
            1,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut secured,
        )
        .unwrap();
        let mut decrypted = ApsFrameBuffer::new();

        aps.process_incoming_aps_frame(
            &secured[..secured_len],
            CHILD_SHORT,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );

        assert!(aps.nwk().security().active_key().is_none());
        assert!(aps.take_network_key_join_method().is_none());
        assert_ne!(aps.aib().aps_trust_center_address, BROADCAST_IEEE);
    }

    #[test]
    #[cfg(feature = "router")]
    fn distributed_network_rejects_network_key_update_and_switch_key() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
        let update = unsecured_command_frame(
            &network_key_command([0xC8; 16], 1, BROADCAST_NETWORK_KEY_DESTINATION),
            3,
        );
        let mut decrypted = ApsFrameBuffer::new();

        aps.process_incoming_aps_frame(
            &update,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
            &mut decrypted,
        );
        assert!(aps.nwk().security().key_by_seq(1).is_none());

        aps.nwk_mut()
            .security_mut()
            .stage_network_key([0xB9; 16], 1);
        let switch = unsecured_command_frame(&[crate::frames::ApsCommandId::SwitchKey as u8, 1], 4);
        aps.process_incoming_aps_frame(
            &switch,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
            &mut decrypted,
        );
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
        assert_eq!(aps.nwk().nib().active_key_seq_number, 0);
    }

    #[test]
    #[cfg(feature = "router")]
    fn distributed_network_rejects_trust_center_key_management_commands() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = BROADCAST_IEEE;
        let mut decrypted = ApsFrameBuffer::new();

        let request = unsecured_command_frame(
            &[
                crate::frames::ApsCommandId::RequestKey as u8,
                crate::apsme::ApsRequestKeyType::TrustCenterLink as u8,
            ],
            5,
        );
        aps.process_incoming_aps_frame(
            &request,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut decrypted,
        );

        let mut transport_key = [0u8; 34];
        transport_key[0] = crate::frames::ApsCommandId::TransportKey as u8;
        transport_key[1] = WIRE_KEY_TYPE_TC_LINK;
        transport_key[2..18].copy_from_slice(&[0xA7; 16]);
        transport_key[18..26].copy_from_slice(&LOCAL_IEEE);
        transport_key[26..34].copy_from_slice(&TC_IEEE);
        let transport = unsecured_command_frame(&transport_key, 6);
        aps.process_incoming_aps_frame(
            &transport,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut decrypted,
        );

        assert!(aps.take_pending_security_indication().is_none());
        assert!(
            aps.security()
                .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
                .is_none()
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn public_default_key_cannot_override_an_installed_unique_tc_key() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let public_key = *aps.security.default_tc_link_key();
        aps.security
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: [0x77; 16],
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x400,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let command = network_key_command([0xE8; 16], 9, LOCAL_IEEE);
        let mut forged = [0u8; 80];
        let forged_len = build_tc_secured_command_frame(
            &aps.security,
            &public_key,
            &TC_IEEE,
            6,
            1,
            crate::security::KEY_ID_KEY_TRANSPORT,
            false,
            &command,
            &mut forged,
        )
        .unwrap();
        let mut decrypted = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            &forged[..forged_len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );

        assert!(aps.nwk().security().key_by_seq(9).is_none());
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
    }

    #[test]
    #[cfg(feature = "router")]
    fn authenticated_broadcast_network_key_is_staged_until_switch_key() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let next_key = [0xB6; 16];
        let transport = unsecured_command_frame(
            &network_key_command(next_key, 1, BROADCAST_NETWORK_KEY_DESTINATION),
            3,
        );
        let mut decrypted = ApsFrameBuffer::new();

        let _ = aps.process_incoming_aps_frame(
            &transport,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some([0x44; 8])),
            &mut decrypted,
        );
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);
        assert_eq!(aps.nwk().security().key_by_seq(1).unwrap().key, next_key);

        let forged = unsecured_command_frame(
            &network_key_command([0xC7; 16], 2, BROADCAST_NETWORK_KEY_DESTINATION),
            4,
        );
        let _ = aps.process_incoming_aps_frame(
            &forged,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        assert!(aps.nwk().security().key_by_seq(2).is_none());

        let switch = unsecured_command_frame(&[crate::frames::ApsCommandId::SwitchKey as u8, 1], 5);
        let _ = aps.process_incoming_aps_frame(
            &switch,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);

        let _ = aps.process_incoming_aps_frame(
            &switch,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some([0x44; 8])),
            &mut decrypted,
        );
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);
        assert_eq!(aps.nwk().nib().active_key_seq_number, 1);
    }

    /// Finding F11: once a unique Trust Center link key is installed, a
    /// Switch-Key APS-secured with the well-known global key must be
    /// rejected; the same command under the unique key, or NWK-only
    /// secured from the Trust Center, is accepted.
    #[test]
    #[cfg(feature = "router")]
    fn switch_key_secured_with_the_global_key_is_rejected_after_unique_key() {
        let security = |aps_secured, default_key| IncomingCommandSecurity {
            nwk_secured: true,
            nwk_source: Some(TC_IEEE),
            nwk_originator: Some(TC_IEEE),
            aps_secured,
            aps_source: aps_secured.then_some(TC_IEEE),
            aps_key_identifier: aps_secured.then_some(crate::security::KEY_ID_DATA_KEY),
            aps_used_default_link_key: default_key,
            aps_used_distributed_link_key: false,
        };
        let node = || {
            let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
            aps.aib_mut().aps_trust_center_address = TC_IEEE;
            aps.security_mut()
                .add_key(crate::security::ApsLinkKeyEntry {
                    partner_address: TC_IEEE,
                    key: [0x5A; 16],
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                    outgoing_frame_counter: 0,
                    outgoing_frame_counter_limit: 0x400,
                    incoming_frame_counter: 0,
                    incoming_frame_counter_valid: false,
                })
                .unwrap();
            assert!(
                aps.nwk_mut()
                    .security_mut()
                    .stage_network_key([0xB6; 16], 1)
            );
            aps
        };

        let mut aps = node();
        aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(true, true));
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 0);

        let mut aps = node();
        aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(true, false));
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);

        let mut aps = node();
        aps.handle_switch_key(&[1], ShortAddress::COORDINATOR, security(false, false));
        assert_eq!(aps.nwk().security().active_key().unwrap().seq_number, 1);
    }

    #[test]
    #[cfg(feature = "router")]
    fn parent_network_key_copy_preserves_zero_destination_and_tc_source() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.nwk_mut().nib_mut().permit_joining = true;
        let child = aps
            .nwk_mut()
            .handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: false,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        assert!(aps.nwk_mut().authorize_child(child));
        assert!(
            aps.nwk_mut()
                .security_mut()
                .stage_network_key([0xB6; 16], 1)
        );
        block_on(aps.forward_network_key_update(child, &CHILD_IEEE, 1)).unwrap();
        assert!(
            aps.nwk().mac().tx_history().is_empty(),
            "enqueue is not delivery"
        );
        assert!(matches!(
            block_on(
                aps.nwk_mut()
                    .service_child_data_request(zigbee_types::MacAddress::Short(TEST_PAN, child))
            ),
            Ok(zigbee_nwk::ChildPollOutcome::Delivered {
                kind: zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1),
                ..
            })
        ));
        let tx = aps.nwk().mac().tx_history().last().unwrap();
        let (nwk_header, len) =
            zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
        assert_eq!(nwk_header.src_addr, LOCAL_SHORT);
        assert_eq!(nwk_header.dst_addr, child);
        let (aux, _) =
            zigbee_nwk::security::NwkSecurityHeader::parse(&tx.payload.as_slice()[len..]).unwrap();
        assert_eq!(aux.source_address, LOCAL_IEEE);
        assert_eq!(aux.key_seq_number, 0);
        let frame = nwk_payload(tx);
        let (header, header_len) = ApsHeader::parse(&frame).unwrap();
        assert!(!header.frame_control.security);
        assert!(!header.frame_control.ack_request);
        assert_eq!(
            &frame[header_len..],
            &network_key_command([0xB6; 16], 1, BROADCAST_NETWORK_KEY_DESTINATION)
        );
    }

    #[test]
    #[cfg(feature = "router")]
    fn parent_network_key_receive_exception_is_zero_destination_and_parent_only() {
        let parent = ShortAddress(0x1122);
        for (src, destination, tc, authenticated, accepted) in [
            (parent, [0; 8], TC_IEEE, true, true),
            (ShortAddress(0x1123), [0; 8], TC_IEEE, true, false),
            (parent, LOCAL_IEEE, TC_IEEE, true, false),
            (parent, [0; 8], [0x99; 8], true, false),
            (parent, [0; 8], TC_IEEE, false, false),
            (parent, [0xFF; 8], TC_IEEE, true, false),
        ] {
            let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
            aps.aib_mut().aps_trust_center_address = TC_IEEE;
            aps.nwk_mut().nib_mut().parent_address = parent;
            let frame = unsecured_command_frame(
                &network_key_command_from([0xB6; 16], 1, destination, tc),
                1,
            );
            let _ = aps.process_incoming_aps_frame(
                &frame,
                src,
                LOCAL_SHORT,
                100,
                IncomingNwkSecurity::new(authenticated, authenticated.then_some([0x44; 8])),
                &mut ApsFrameBuffer::new(),
            );
            assert_eq!(aps.nwk().security().staged_key().is_some(), accepted);
        }
    }

    #[test]
    #[cfg(feature = "router")]
    fn unsupported_initial_high_security_key_leaves_join_state_unchanged() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::Router);
        nwk.nib_mut().ieee_address = LOCAL_IEEE;
        let mut aps = ApsLayer::new(nwk);
        let original_tc = aps.aib().aps_trust_center_address;
        aps.network_key_persistence_enabled = true;
        let mut transport = network_key_command([0xC7; 16], 1, LOCAL_IEEE);
        transport[1] = 0x05;
        aps.handle_transport_key(
            &transport[1..],
            ShortAddress::COORDINATOR,
            IncomingCommandSecurity {
                nwk_secured: false,
                nwk_source: None,
                nwk_originator: None,
                aps_secured: true,
                aps_source: Some(TC_IEEE),
                aps_key_identifier: Some(crate::security::KEY_ID_KEY_TRANSPORT),
                aps_used_default_link_key: true,
                aps_used_distributed_link_key: false,
            },
        );
        assert_eq!(aps.aib().aps_trust_center_address, original_tc);
        assert!(aps.nwk().security().active_key().is_none());
        assert!(aps.nwk().security().staged_key().is_none());
        assert!(aps.network_key_join_method.is_none());
        assert!(aps.network_key_forwarding_intent().is_none());
        assert!(!aps.pending_network_key_persistence);
    }

    #[test]
    #[cfg(feature = "router")]
    fn later_network_key_transport_supersedes_only_after_descriptor_authentication() {
        for (key_type, destination, authenticated, expected) in [
            (1, LOCAL_IEEE, true, crate::NetworkKeyForwardingIntent::Stop),
            (
                1,
                [0; 8],
                true,
                crate::NetworkKeyForwardingIntent::Forward(2),
            ),
            (5, [0; 8], true, crate::NetworkKeyForwardingIntent::Stop),
            (
                5,
                [0; 8],
                false,
                crate::NetworkKeyForwardingIntent::Forward(1),
            ),
        ] {
            let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
            aps.aib_mut().aps_trust_center_address = TC_IEEE;
            let first = network_key_command([0xB6; 16], 1, [0; 8]);
            let mut security = IncomingCommandSecurity {
                nwk_secured: true,
                nwk_source: Some(TC_IEEE),
                nwk_originator: Some(TC_IEEE),
                aps_secured: false,
                aps_source: None,
                aps_key_identifier: None,
                aps_used_default_link_key: false,
                aps_used_distributed_link_key: false,
            };
            aps.handle_transport_key(&first[1..], ShortAddress::COORDINATOR, security);
            assert_eq!(
                aps.network_key_forwarding_intent(),
                Some(crate::NetworkKeyForwardingIntent::Forward(1))
            );
            let mut later = network_key_command([0xC7; 16], 2, destination);
            later[1] = key_type;
            security.nwk_secured = authenticated;
            aps.handle_transport_key(&later[1..], ShortAddress::COORDINATOR, security);
            assert_eq!(aps.network_key_forwarding_intent(), Some(expected));
            if key_type == 5 {
                assert!(
                    aps.nwk().security().key_by_seq(2).is_none(),
                    "unsupported high-security keys must not be installed as standard keys"
                );
            }
        }
    }

    #[test]
    #[cfg(feature = "router")]
    fn all_ones_network_key_destination_is_not_a_broadcast_update() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let transport =
            unsecured_command_frame(&network_key_command([0xC7; 16], 2, BROADCAST_IEEE), 4);
        let mut decrypted = ApsFrameBuffer::new();

        let _ = aps.process_incoming_aps_frame(
            &transport,
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            42,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut decrypted,
        );

        assert!(aps.nwk().security().key_by_seq(2).is_none());
    }

    /// R21+ §4.7.3.6: a Confirm-Key only proves possession of the **unique**
    /// Trust Center link key. A Confirm-Key secured with the global
    /// ZigBeeAlliance09 key — which every Zigbee device on earth knows — proves
    /// nothing, so it must not be accepted *and* must not be counted as a
    /// rejection either: the BDB exchange reads the rejection counter as a
    /// hard failure that leaves the network, and anyone could forge this frame.
    #[test]
    #[cfg(feature = "router")]
    fn confirm_key_secured_with_the_global_key_is_ignored() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let global_key = *aps.security().default_tc_link_key();
        // Even if the global key has been materialized as a per-TC table entry
        // (for example by a pre-R21 compatibility path), it is not unique and
        // must never authenticate Confirm-Key.
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: global_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let tc_security = crate::security::ApsSecurity::new();
        let mut confirm_key = [0u8; 11];
        confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        confirm_key[1] = 0x00;
        confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
        confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &global_key,
            &TC_IEEE,
            0x21,
            0x0000_0300,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &confirm_key,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none()
        );
        let stats = aps.security_handshake_stats();
        assert_eq!(
            stats.confirm_key_successes, 0,
            "a global-key Confirm-Key must never be accepted"
        );
        assert_eq!(
            stats.confirm_key_received, 0,
            "and it is not part of the exchange at all"
        );
        assert_eq!(
            stats.confirm_key_rejections, 0,
            "counting it as a rejection would let anyone force a leave"
        );
        assert_eq!(stats.confirm_key_ignored, 1, "it is visible as ignored");
    }

    /// A forged Confirm-Key with no APS security at all must be inert. Before
    /// the authentication gate it incremented both `confirm_key_received` and
    /// `confirm_key_rejections`, which the BDB exchange reads as "the Trust
    /// Center refused the key" — a hard failure that leaves the network.
    #[test]
    #[cfg(feature = "router")]
    fn an_unauthenticated_confirm_key_cannot_move_the_exchange_counters() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: UNIQUE_TCLK,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let mut command = [0u8; 11];
        command[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        command[1] = 0x01; // a refusal — the dangerous one to forge
        command[2] = WIRE_KEY_TYPE_TC_LINK;
        command[3..11].copy_from_slice(&LOCAL_IEEE);
        let frame = unsecured_command_frame(&command, 0x51);

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame,
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none()
        );
        let stats = aps.security_handshake_stats();
        assert_eq!(stats.confirm_key_received, 0);
        assert_eq!(stats.confirm_key_rejections, 0);
        assert_eq!(stats.confirm_key_successes, 0);
        assert_eq!(stats.confirm_key_ignored, 1);
    }

    /// A malformed Confirm-Key is equally inert, and a well-formed one for
    /// *another* device is not this device's business either.
    #[test]
    #[cfg(feature = "router")]
    fn a_malformed_or_foreign_confirm_key_is_ignored() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: UNIQUE_TCLK,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        let tc_security = crate::security::ApsSecurity::new();

        // Truncated payload.
        let truncated = [
            crate::frames::ApsCommandId::ConfirmKey as u8,
            0x00,
            WIRE_KEY_TYPE_TC_LINK,
        ];
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &UNIQUE_TCLK,
            &TC_IEEE,
            0x31,
            0x0000_0500,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &truncated,
            &mut frame,
        )
        .unwrap();
        let mut buf = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        );

        // Well-formed, authenticated, but confirming somebody else's key.
        let mut foreign = [0u8; 11];
        foreign[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        foreign[1] = 0x00;
        foreign[2] = WIRE_KEY_TYPE_TC_LINK;
        foreign[3..11].copy_from_slice(&CHILD_IEEE);
        let mut foreign_frame = [0u8; 64];
        let foreign_len = build_tc_secured_command_frame(
            &tc_security,
            &UNIQUE_TCLK,
            &TC_IEEE,
            0x32,
            0x0000_0600,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &foreign,
            &mut foreign_frame,
        )
        .unwrap();
        let mut foreign_buf = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            &foreign_frame[..foreign_len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut foreign_buf,
        );

        let stats = aps.security_handshake_stats();
        assert_eq!(stats.confirm_key_received, 0);
        assert_eq!(stats.confirm_key_rejections, 0);
        assert_eq!(stats.confirm_key_successes, 0);
        assert_eq!(stats.confirm_key_ignored, 2);
    }

    /// The other half of the gate: an **authenticated** refusal under the
    /// negotiated unique Trust Center link key is still a real rejection, and
    /// still reaches the BDB exchange's hard-failure path.
    #[test]
    #[cfg(feature = "router")]
    fn an_authenticated_unique_key_confirm_key_rejection_is_counted() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: UNIQUE_TCLK,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let tc_security = crate::security::ApsSecurity::new();
        let mut confirm_key = [0u8; 11];
        confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        confirm_key[1] = 0xAD; // an explicit refusal
        confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
        confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &UNIQUE_TCLK,
            &TC_IEEE,
            0x41,
            0x0000_0700,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &confirm_key,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none()
        );
        let stats = aps.security_handshake_stats();
        assert_eq!(stats.confirm_key_received, 1);
        assert_eq!(stats.confirm_key_rejections, 1);
        assert_eq!(stats.confirm_key_successes, 0);
        assert_eq!(stats.confirm_key_ignored, 0);
        assert_eq!(stats.last_confirm_key_status, 0xAD);
    }

    /// R22 §2.2.4.1.3 and §2.2.5.1.1.5: an APS *command* frame that requests an
    /// acknowledgement is acknowledged like any other APS frame, and the ACK
    /// uses the command format — no endpoints, cluster or profile identifier.
    ///
    /// Generic R22 conformance, not a workaround: in the 2026-08-09 ZiGate
    /// v3.23 capture every Transport-Key and Confirm-Key carries
    /// `ack_request = 0`, so that coordinator never waited on this ACK. Other
    /// coordinators do set the bit.
    #[test]
    #[cfg(feature = "router")]
    fn an_acknowledged_aps_command_queues_a_command_format_ack() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let global_key = *aps.security().default_tc_link_key();

        let tc_security = crate::security::ApsSecurity::new();
        let mut confirm_key = [0u8; 11];
        confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        confirm_key[1] = 0x00;
        confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
        confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &global_key,
            &TC_IEEE,
            0x21,
            0x0000_0300,
            crate::security::KEY_ID_DATA_KEY,
            true,
            &confirm_key,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none()
        );

        let pending = aps
            .pending_aps_ack
            .clone()
            .expect("an APS command frame that requests an ACK must be acknowledged");
        assert!(
            pending.command,
            "the ACK for a command frame uses the command acknowledgement format"
        );
        assert_eq!(pending.dst_addr, ShortAddress::COORDINATOR);
        assert_eq!(pending.aps_counter, 0x21);

        // …and it is actually put on the air, clearing the pending slot.
        aps.nwk_mut().mac_mut().clear_tx_history();
        assert!(block_on(aps.send_pending_aps_ack()).is_ok());
        assert!(aps.pending_aps_ack.is_none());
        assert_eq!(
            aps.nwk().mac().tx_history().len(),
            1,
            "the command acknowledgement must be transmitted"
        );
    }

    /// An APS command frame that does not request an acknowledgement must not
    /// generate one — the extra unicast would be pure air time.
    #[test]
    #[cfg(feature = "router")]
    fn an_unacknowledged_aps_command_queues_no_ack() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let global_key = *aps.security().default_tc_link_key();

        let tc_security = crate::security::ApsSecurity::new();
        let mut confirm_key = [0u8; 11];
        confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        confirm_key[1] = 0x00;
        confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
        confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &global_key,
            &TC_IEEE,
            0x22,
            0x0000_0400,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &confirm_key,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(TC_IEEE)),
            &mut buf,
        );
        assert!(aps.pending_aps_ack.is_none());
    }

    /// The acknowledgement is network-secured, so it cannot be produced before
    /// a network key is active. The Transport-Key that delivers that very key
    /// must therefore never leave a pending ACK behind for a later frame to
    /// flush with a stale APS counter.
    #[test]
    #[cfg(feature = "router")]
    fn an_aps_command_before_the_network_key_queues_no_ack() {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::EndDevice);
        nwk.set_joined(true);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = TEST_PAN;
            nib.network_address = LOCAL_SHORT;
            nib.parent_address = ShortAddress::COORDINATOR;
            nib.ieee_address = LOCAL_IEEE;
        }
        let mut aps = ApsLayer::new(nwk);
        assert!(aps.nwk().security().active_key().is_none());

        let tc_security = crate::security::ApsSecurity::new();
        let transport_key_key =
            crate::security::derive_key_transport_key(aps.security().default_tc_link_key());
        let mut transport_key = [0u8; 35];
        transport_key[0] = crate::frames::ApsCommandId::TransportKey as u8;
        transport_key[1] = 0x01;
        transport_key[2..18].copy_from_slice(&TEST_NETWORK_KEY);
        transport_key[18] = 0;
        transport_key[19..27].copy_from_slice(&LOCAL_IEEE);
        transport_key[27..35].copy_from_slice(&TC_IEEE);
        let mut frame = [0u8; 96];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &transport_key_key,
            &TC_IEEE,
            0x07,
            0x0000_0100,
            crate::security::KEY_ID_KEY_TRANSPORT,
            true,
            &transport_key,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            &frame[..len],
            ShortAddress::COORDINATOR,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(false, None),
            &mut buf,
        );
        assert!(
            aps.pending_aps_ack.is_none(),
            "an ACK that cannot be network-secured must not be queued"
        );
    }

    /// R22 §2.2.4.1.3: a duplicate unicast data frame is discarded *after* its
    /// acknowledgement is regenerated. A duplicate only exists because the
    /// sender did not see the first ACK, so answering with silence keeps it
    /// retransmitting until its own budget runs out.
    #[test]
    #[cfg(feature = "router")]
    fn a_duplicate_data_frame_is_still_acknowledged() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: true,
                extended_header: false,
            },
            dst_endpoint: Some(0x00),
            group_address: None,
            cluster_id: Some(0x0004),
            profile_id: Some(0x0000),
            src_endpoint: Some(0x00),
            aps_counter: 0x77,
            extended_header: None,
        };
        let mut frame = [0u8; 32];
        let header_len = header.serialize(&mut frame);
        frame[header_len..header_len + 4].copy_from_slice(&[0x11, 0x11, 0x11, 0x01]);
        let len = header_len + 4;

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_some(),
            "the first copy is dispatched"
        );
        let first = aps.pending_aps_ack.clone().expect("first copy is acked");
        assert_eq!(first.aps_counter, 0x77);
        assert!(!first.command);
        aps.pending_aps_ack = None;

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none(),
            "a duplicate is not dispatched a second time"
        );
        let repeat = aps
            .pending_aps_ack
            .clone()
            .expect("a duplicate must still be acknowledged");
        assert_eq!(repeat.aps_counter, 0x77);
        assert_eq!(repeat.dst_addr, ShortAddress::COORDINATOR);
        assert!(!repeat.command);
    }

    /// An APS retransmission repeats the original *unicast* (R22 §2.2.5.2.2):
    /// the destination travels with the frame so a retry can never be turned
    /// into a network-wide broadcast.
    #[test]
    #[cfg(feature = "router")]
    fn an_aps_retransmission_keeps_its_unicast_destination() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
            .expect("a free ACK slot");

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let retransmissions = aps.age_ack_table();
        assert_eq!(retransmissions.len(), 1);
        assert_eq!(retransmissions[0].dst_addr, ShortAddress(0x1234));
        assert_eq!(retransmissions[0].frame.as_slice(), &[0xAA, 0xBB, 0xCC]);
    }

    /// `adaptive-indirect`: an acknowledged unicast to a sleepy child waits
    /// for the child's indirect hold plus `apscAckWaitDuration` before the
    /// retry, so a retry never sits in the indirect queue beside the copy the
    /// child has not polled yet. Mains destinations keep the plain window.
    #[test]
    #[cfg(feature = "adaptive-indirect")]
    fn a_sleepy_child_gets_its_indirect_hold_added_to_the_ack_wait() {
        const CHILD: ShortAddress = ShortAddress(0x3D7A);
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        assert!(
            aps.nwk_mut()
                .restore_child([0x60; 8], CHILD, false, true, false, 8)
        );
        // A child restored after a reboot is held at the conservative bound
        // (its End Device Timeout, capped) until its long poll is relearned.
        let hold_secs = aps.nwk().sleepy_child_hold_secs(CHILD).unwrap();
        assert_eq!(hold_secs, zigbee_nwk::poll_estimate::MAX_HOLD_SECS);
        let hold_us = u32::from(hold_secs) * 1_000_000;
        aps.register_ack_pending(0x42, CHILD.0, &[0xAA])
            .expect("a free ACK slot");
        aps.register_ack_pending(0x43, 0x1234, &[0xBB])
            .expect("a free ACK slot");

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let due = aps.age_ack_table();
        assert_eq!(due.len(), 1, "only the mains destination is due");
        assert_eq!(due[0].dst_addr, ShortAddress(0x1234));

        // The mains retry restarts its own 1.5 s windows meanwhile.
        let due_for = |aps: &mut ApsLayer<MockMac>, dst| {
            aps.age_ack_table()
                .iter()
                .any(|retry| retry.dst_addr == dst)
        };
        advance_aps_clock(&mut aps, hold_us - 1);
        assert!(!due_for(&mut aps, CHILD));
        advance_aps_clock(&mut aps, 1);
        assert!(due_for(&mut aps, CHILD));
    }

    /// `adaptive-indirect`: an extended-timeout send (ZRHP `tx_options` bit5)
    /// to a sleepy device behind another parent waits that parent's default
    /// 7.68 s transaction lifetime longer; the flag covers one transaction.
    #[test]
    #[cfg(feature = "adaptive-indirect")]
    fn an_extended_timeout_send_waits_for_the_remote_parent_hold() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.set_extended_timeout(true);
        aps.register_ack_pending(0x42, 0x4444, &[0xAA])
            .expect("a free ACK slot");
        aps.register_ack_pending(0x43, 0x5555, &[0xBB])
            .expect("a free ACK slot");

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let due = aps.age_ack_table();
        assert_eq!(due.len(), 1, "the flag applied to the first send only");
        assert_eq!(due[0].dst_addr, ShortAddress(0x5555));
        let due_for = |aps: &mut ApsLayer<MockMac>, dst| {
            aps.age_ack_table()
                .iter()
                .any(|retry| retry.dst_addr == ShortAddress(dst))
        };
        advance_aps_clock(&mut aps, crate::REMOTE_INDIRECT_HOLD_US - 1);
        assert!(!due_for(&mut aps, 0x4444));
        advance_aps_clock(&mut aps, 1);
        assert!(due_for(&mut aps, 0x4444));
    }

    /// A burst of acknowledged unicasts — a ZDO interview answers several in a
    /// row — must not lose retry tracking for the newest frame just because
    /// older transmissions are still inside their acknowledgement window.
    #[test]
    #[cfg(feature = "router")]
    fn a_full_ack_table_reuses_the_longest_waiting_slot() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        let capacity = crate::APS_ACK_TABLE_SIZE;

        // Fill the table, each entry 100 ms apart and all still well inside
        // their window.
        for slot in 0..capacity {
            assert_eq!(
                aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8]),
                Some(slot)
            );
            advance_aps_clock(&mut aps, 100_000);
        }

        // One more: it takes the oldest slot, and the oldest frame is gone.
        let reused = aps
            .register_ack_pending(0xEE, 0x2222, &[0xEE])
            .expect("the newest transmission is always tracked");
        assert_eq!(reused, 0, "the longest-waiting entry is the one reused");
        assert!(
            !aps.confirm_ack(0x1000, 0),
            "the evicted transmission is no longer tracked"
        );
        assert!(
            aps.confirm_ack(0x2222, 0xEE),
            "the newest transmission is tracked"
        );
        assert!(
            aps.confirm_ack(0x1000 + capacity as u16 - 1, capacity as u8 - 1),
            "the other in-flight transmissions are untouched"
        );
    }

    /// A pinned entry (a host's acknowledged unicast) is never evicted: the
    /// host would hear NOT_DELIVERED for a frame that may still arrive. With
    /// every entry pinned, a further transaction is left untracked instead.
    #[test]
    #[cfg(feature = "router")]
    fn pinned_entries_are_never_evicted() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let capacity = crate::APS_ACK_TABLE_SIZE;
        aps.set_pin_next_ack(true);
        for slot in 0..capacity - 1 {
            aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
                .expect("room");
            advance_aps_clock(&mut aps, 1_000);
        }
        aps.set_pin_next_ack(false);
        // The last entry is the stack's own, and the newest.
        aps.register_ack_pending(0xE0, 0x2000, &[0xE0])
            .expect("room");
        assert_eq!(aps.ack_slots_free(), 0);
        // Full: the stack's own frame is evicted, although the pinned ones
        // waited longer.
        let reused = aps.register_ack_pending(0xE1, 0x2001, &[0xE1]).unwrap();
        assert_eq!(reused, capacity - 1);
        assert!(!aps.confirm_ack(0x2000, 0xE0), "the unpinned entry went");
        // Every entry pinned: nothing is evicted, the newcomer is untracked.
        aps.set_pin_next_ack(true);
        assert!(
            aps.confirm_ack(0x2001, 0xE1),
            "acknowledged: its slot is free"
        );
        aps.register_ack_pending(0xE2, 0x2002, &[0xE2])
            .expect("free slot");
        aps.set_pin_next_ack(false);
        assert_eq!(aps.register_ack_pending(0xE3, 0x2003, &[0xE3]), None);
        aps.set_pin_next_ack(true);
        assert_eq!(aps.register_ack_pending(0xE4, 0x2004, &[0xE4]), None);
        aps.set_pin_next_ack(false);
        for slot in 0..capacity - 1 {
            assert!(
                aps.confirm_ack(0x1000 + slot as u16, slot as u8),
                "pinned entry {slot} kept"
            );
        }
        assert!(aps.confirm_ack(0x2002, 0xE2));
    }

    /// `ack_slots_free` counts the transactions still waiting for an ACK; an
    /// acknowledged one frees its slot at once, and reusing that slot keeps
    /// its handle answerable.
    #[test]
    #[cfg(feature = "router")]
    fn acknowledged_entries_free_their_slot_at_once() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let capacity = crate::APS_ACK_TABLE_SIZE;
        assert_eq!(aps.ack_slots_free(), capacity);
        for slot in 0..capacity {
            aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
                .expect("room");
        }
        assert_eq!(aps.ack_slots_free(), 0);
        let handle = aps.ack_handle(0x1000, 0).unwrap();
        assert!(aps.confirm_ack(0x1000, 0));
        assert_eq!(aps.ack_slots_free(), 1);
        // The confirmed slot is reused before any maintenance pass, without
        // evicting a waiting transaction.
        assert_eq!(aps.register_ack_pending(0xEE, 0x2222, &[0xEE]), Some(0));
        assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Confirmed));
        for slot in 1..capacity {
            assert!(aps.confirm_ack(0x1000 + slot as u16, slot as u8));
        }
        assert!(aps.confirm_ack(0x2222, 0xEE));
    }

    /// Router builds track eight acknowledged unicasts. If all eight become
    /// due in the same maintenance pass, every one must be returned without
    /// silently consuming retry budgets for entries beyond a smaller output
    /// queue.
    #[test]
    #[cfg(feature = "router")]
    fn every_due_ack_entry_is_returned_for_retransmission() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let capacity = crate::APS_ACK_TABLE_SIZE;

        for slot in 0..capacity {
            aps.register_ack_pending(slot as u8, 0x1000 + slot as u16, &[slot as u8])
                .expect("the router ACK table has room");
        }

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        let retransmissions = aps.age_ack_table();
        assert_eq!(retransmissions.len(), capacity);
        for (slot, retransmission) in retransmissions.iter().enumerate() {
            assert_eq!(retransmission.dst_addr, ShortAddress(0x1000 + slot as u16));
            assert_eq!(retransmission.frame.as_slice(), &[slot as u8]);
        }
    }

    /// `apscAckWaitDuration` (R22 Table 2-24) is a *time*, not a call count.
    /// Maintenance runs far more often than once per acknowledgement window —
    /// on a sleepy build it can run every few milliseconds — and every one of
    /// those calls used to consume a retry, so a single unicast put four
    /// copies on the air back to back and then gave up within tens of
    /// milliseconds, long before any acknowledgement could arrive.
    #[test]
    #[cfg(feature = "router")]
    fn no_retransmission_happens_before_the_ack_wait_duration() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
            .expect("a free ACK slot");

        // 20 ms of maintenance ticks all the way up to the window edge.
        let mut elapsed = 0u32;
        while elapsed + 20_000 < crate::APS_ACK_WAIT_DURATION_US {
            assert!(
                aps.age_ack_table().is_empty(),
                "no retry may be sent {elapsed} us into the acknowledgement window"
            );
            advance_aps_clock(&mut aps, 20_000);
            elapsed += 20_000;
        }
        // Still one tick short of the full window.
        assert!(aps.age_ack_table().is_empty());

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - elapsed);
        assert_eq!(
            aps.age_ack_table().len(),
            1,
            "exactly one retry is due once the full window has elapsed"
        );
    }

    /// Each successive retry gets its own full `apscAckWaitDuration`, and the
    /// entry is only abandoned one further window after the last retry. With
    /// `apscMaxFrameRetries = 3` that is four windows of tracking in total.
    #[test]
    #[cfg(feature = "router")]
    fn successive_retransmissions_each_wait_a_full_ack_window() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
            .expect("a free ACK slot");

        for retry in 1..=3 {
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
            assert!(
                aps.age_ack_table().is_empty(),
                "retry {retry} must not start before its own full window"
            );
            advance_aps_clock(&mut aps, 1);
            let retransmissions = aps.age_ack_table();
            assert_eq!(
                retransmissions.len(),
                1,
                "retry {retry} is due exactly once"
            );
            assert_eq!(retransmissions[0].dst_addr, ShortAddress(0x1234));
        }

        // The retry budget is spent; the entry still waits one last window
        // before it is abandoned.
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US - 1);
        assert!(aps.age_ack_table().is_empty());
        advance_aps_clock(&mut aps, 1);
        assert!(
            aps.age_ack_table().is_empty(),
            "an exhausted entry times out instead of retransmitting again"
        );
        assert!(
            aps.take_ack_status(0x42).is_none(),
            "the timed-out entry has been released"
        );
    }

    /// Unicasts that exhaust every retry count as end-to-end failures until
    /// an APS ACK proves delivery again (parent-loss evidence for a SED).
    #[test]
    #[cfg(feature = "router")]
    fn exhausted_acknowledged_unicasts_count_until_an_ack_arrives() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        for counter in [0x40, 0x41] {
            aps.register_ack_pending(counter, 0x0000, &[0xAA])
                .expect("a free ACK slot");
            for _ in 0..=3 {
                advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
                let _ = aps.age_ack_table();
            }
        }
        assert_eq!(aps.consecutive_ack_failures(), 2);

        aps.register_ack_pending(0x42, 0x0000, &[0xAA])
            .expect("a free ACK slot");
        assert!(aps.confirm_ack(0x0000, 0x42));
        assert_eq!(aps.consecutive_ack_failures(), 0);

        aps.register_ack_pending(0x43, 0x0000, &[0xAA])
            .expect("a free ACK slot");
        for _ in 0..=3 {
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
            let _ = aps.age_ack_table();
        }
        assert_eq!(aps.consecutive_ack_failures(), 1);
        aps.clear_ack_failures();
        assert_eq!(aps.consecutive_ack_failures(), 0);
    }

    /// A concentrator coordinator whose APS-acknowledged unicast runs out of
    /// retries schedules a repair MTORR (one minimum interval after the
    /// previous one) instead of leaving a router that may be cut off from it
    /// until the next discovery period.
    #[test]
    #[cfg(feature = "ncp-capacity")]
    fn an_exhausted_unicast_schedules_a_concentrator_repair() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.nwk_mut().nib_mut().parent_address = ShortAddress::BROADCAST;
        aps.nwk_mut()
            .configure_concentrator(Some(zigbee_nwk::routing::ConcentratorConfig::new(
                zigbee_nwk::routing::ConcentratorType::HighRam,
            )))
            .unwrap();
        block_on(aps.nwk_mut().process_pending_routing());
        assert_eq!(aps.nwk().concentrator_stats().mtorr_sent, 1, "startup");

        aps.register_ack_pending(0x40, 0x1234, &[0xAA])
            .expect("a free ACK slot");
        for _ in 0..=3 {
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
            let _ = aps.age_ack_table();
        }
        assert_eq!(aps.consecutive_ack_failures(), 1);
        aps.nwk_mut().tick_router_maintenance(10);
        block_on(aps.nwk_mut().process_pending_routing());
        assert_eq!(
            aps.nwk().concentrator_stats().mtorr_sent,
            2,
            "the repair, 10 s after startup rather than 60 s"
        );
    }

    /// An acknowledgement that arrives inside the wait window ends the
    /// transmission: no retry is ever put on the air and the slot is freed.
    #[test]
    #[cfg(feature = "router")]
    fn an_acknowledgement_inside_the_window_cancels_the_retransmission() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.register_ack_pending(0x42, 0x1234, &[0xAA, 0xBB, 0xCC])
            .expect("a free ACK slot");

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US / 2);
        assert!(aps.confirm_ack(0x1234, 0x42));

        assert!(
            aps.age_ack_table().is_empty(),
            "an acknowledged frame is never retransmitted"
        );
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US * 4);
        assert!(
            aps.age_ack_table().is_empty(),
            "and it stays silent once the window it would have used has passed"
        );
        assert!(
            aps.take_ack_status(0x42).is_none(),
            "the acknowledged entry has been released"
        );
    }

    /// A confirmed transmission must free its ACK-table slot. The table holds
    /// four entries on a sensor build, so leaving confirmed entries active
    /// would permanently exhaust it after the first handful of acknowledged
    /// unicasts and silently stop tracking everything sent afterwards.
    #[test]
    #[cfg(feature = "router")]
    fn a_confirmed_transmission_frees_its_ack_slot() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        let capacity = crate::APS_ACK_TABLE_SIZE;

        for round in 0..(capacity * 3) {
            let counter = round as u8;
            assert!(
                aps.register_ack_pending(counter, 0x0000, &[0xDE, 0xAD])
                    .is_some(),
                "slot {round} must be available once earlier transmissions are confirmed"
            );
            assert!(aps.confirm_ack(0x0000, counter));
            assert!(
                aps.age_ack_table().is_empty(),
                "a confirmed transmission is never retransmitted"
            );
        }
    }

    /// End-to-end cover for the extracted `aps_decrypt_incoming` /
    /// `decrypt_into` phase: a real CCM*-secured APS command must decrypt and
    /// be acted on exactly once, and its frame counter must be committed only
    /// after the MIC verifies so an identical replay is refused before any
    /// second decryption. This pins the R22 "replay-check before decrypt,
    /// commit once after MIC" ordering that the phase extraction must preserve.
    #[test]
    #[cfg(feature = "router")]
    fn secured_aps_command_decrypts_once_then_rejects_the_replay() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let link_key = [0x7A; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: link_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        // The Trust Center encrypts a Confirm-Key command (status SUCCESS,
        // TC-link key type, addressed to us) with the shared link key.
        let tc_security = crate::security::ApsSecurity::new();
        let mut confirm_key = [0u8; 11];
        confirm_key[0] = crate::frames::ApsCommandId::ConfirmKey as u8;
        confirm_key[1] = 0x00;
        confirm_key[2] = WIRE_KEY_TYPE_TC_LINK;
        confirm_key[3..11].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &tc_security,
            &link_key,
            &TC_IEEE,
            0x11,
            0x0000_0100,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &confirm_key,
            &mut frame,
        )
        .unwrap();
        let nwk_security = IncomingNwkSecurity::new(true, Some(TC_IEEE));

        // First delivery decrypts, dispatches Confirm-Key and commits 0x100.
        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                nwk_security,
                &mut buf,
            )
            .is_none()
        );
        assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
        assert_eq!(aps.security_handshake_stats().confirm_key_successes, 1);
        // Finding F14: the decrypted command plaintext is wiped after use.
        assert_eq!(buf.len, 0);
        assert!(buf.data.iter().all(|byte| *byte == 0));
        let entry = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert!(entry.incoming_frame_counter_valid);
        assert_eq!(entry.incoming_frame_counter, 0x0000_0100);

        // The identical frame replays counter 0x100: the pre-decrypt replay
        // check drops it, so Confirm-Key is not processed a second time and the
        // committed counter is untouched.
        let mut replay_buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                nwk_security,
                &mut replay_buf,
            )
            .is_none()
        );
        assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
        let after = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(after.incoming_frame_counter, 0x0000_0100);

        // A forged frame at a higher counter but with a corrupted MIC must fail
        // the MIC and must NOT advance the committed counter.
        let mut forged = [0u8; 64];
        let forged_len = build_tc_secured_command_frame(
            &tc_security,
            &link_key,
            &TC_IEEE,
            0x12,
            0x0000_0200,
            crate::security::KEY_ID_DATA_KEY,
            false,
            &confirm_key,
            &mut forged,
        )
        .unwrap();
        forged[forged_len - 1] ^= 0xFF;
        let mut forged_buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &forged[..forged_len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                nwk_security,
                &mut forged_buf,
            )
            .is_none()
        );
        assert_eq!(aps.security_handshake_stats().confirm_key_received, 1);
        let unchanged = aps
            .security()
            .find_key(&TC_IEEE, crate::security::ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(unchanged.incoming_frame_counter, 0x0000_0100);
    }

    #[test]
    fn authenticated_remove_device_targeting_self_is_role_independent() {
        let mut aps = aps_node(DeviceType::EndDevice, LOCAL_SHORT);
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let link_key = [0x6A; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: TC_IEEE,
                key: link_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let mut command = [0u8; 9];
        command[0] = crate::frames::ApsCommandId::RemoveDevice as u8;
        command[1..].copy_from_slice(&LOCAL_IEEE);
        let mut frame = [0u8; 64];
        let len = build_tc_secured_command_frame(
            &crate::security::ApsSecurity::new(),
            &link_key,
            &TC_IEEE,
            0x21,
            0x100,
            crate::security::KEY_ID_DATA_KEY,
            true,
            &command,
            &mut frame,
        )
        .unwrap();

        let mut buf = ApsFrameBuffer::new();
        assert!(
            aps.process_incoming_aps_frame(
                &frame[..len],
                ShortAddress::COORDINATOR,
                LOCAL_SHORT,
                180,
                IncomingNwkSecurity::new(true, Some(TC_IEEE)),
                &mut buf,
            )
            .is_none()
        );
        assert!(aps.take_local_remove_device());
        assert!(
            !aps.take_local_remove_device(),
            "the request is consumed once"
        );
    }

    // ── APS replay scoping and secured-retry re-encryption ─────────

    /// Build an APS-secured *data* frame as a peer would send it, with an
    /// extended nonce carrying `src_ieee` (R22 §4.5.1) so the receiver can
    /// resolve the key-pair entry without a neighbour lookup.
    #[cfg(feature = "router")]
    fn secured_data_frame(
        key: &crate::security::AesKey,
        src_ieee: &IeeeAddress,
        aps_counter: u8,
        frame_counter: u32,
        payload: &[u8],
    ) -> heapless::Vec<u8, 128> {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: true,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: Some(0x01),
            group_address: None,
            cluster_id: Some(0x0402),
            profile_id: Some(0x0104),
            src_endpoint: Some(0x01),
            aps_counter,
            extended_header: None,
        };
        let security_header = crate::security::ApsSecurityHeader {
            security_control: crate::security::ApsSecurityHeader::APS_DEFAULT_EXT_NONCE,
            frame_counter,
            source_address: Some(*src_ieee),
            key_seq_number: None,
        };

        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security_header_len = security_header.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_header_len;
        let encrypted = crate::security::ApsSecurity::new()
            .encrypt(&frame[..aad_len], payload, key, &security_header)
            .expect("peer encrypts the frame");
        frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
        heapless::Vec::from_slice(&frame[..aad_len + encrypted.len()]).unwrap()
    }

    #[cfg(feature = "router")]
    fn deliver_secured_data(aps: &mut ApsLayer<MockMac>, frame: &[u8]) -> bool {
        let mut buf = ApsFrameBuffer::new();
        aps.process_incoming_aps_frame(
            frame,
            CHILD_SHORT,
            LOCAL_SHORT,
            180,
            IncomingNwkSecurity::new(true, Some(CHILD_IEEE)),
            &mut buf,
        )
        .is_some()
    }

    #[cfg(feature = "router")]
    fn incoming_counter(
        aps: &ApsLayer<MockMac>,
        key_type: crate::security::ApsKeyType,
    ) -> (u32, bool) {
        let entry = aps
            .security()
            .find_key(&CHILD_IEEE, key_type)
            .expect("the key-pair entry is installed");
        (
            entry.incoming_frame_counter,
            entry.incoming_frame_counter_valid,
        )
    }

    /// R22 §4.4.1: the incoming (replay) frame counter belongs to the
    /// *key-pair entry*, not to the peer. A partner that holds only an
    /// application link key used to be checked against a Trust Center entry
    /// that does not exist, so every counter was accepted and every commit was
    /// a no-op — the frames had no replay protection at all.
    #[test]
    #[cfg(feature = "router")]
    fn an_application_link_key_has_its_own_replay_window() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let app_key = [0xB2; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: app_key,
                key_type: crate::security::ApsKeyType::ApplicationLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        let payload = [0x18, 0x07, 0x0B];
        assert!(
            deliver_secured_data(
                &mut aps,
                &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x0000_0100, &payload),
            ),
            "a frame secured with the installed application link key is accepted"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
            (0x0000_0100, true),
            "the counter is committed to the application key-pair entry"
        );

        // A replayed security counter under a *fresh* APS counter bypasses
        // duplicate rejection, so only the key-pair replay window can stop it.
        assert!(
            !deliver_secured_data(
                &mut aps,
                &secured_data_frame(&app_key, &CHILD_IEEE, 0x02, 0x0000_0100, &payload),
            ),
            "a replayed APS frame counter is rejected"
        );
        assert!(
            !deliver_secured_data(
                &mut aps,
                &secured_data_frame(&app_key, &CHILD_IEEE, 0x03, 0x0000_0050, &payload),
            ),
            "an older APS frame counter is rejected"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
            (0x0000_0100, true),
            "a rejected replay never advances the window"
        );

        assert!(
            deliver_secured_data(
                &mut aps,
                &secured_data_frame(&app_key, &CHILD_IEEE, 0x04, 0x0000_0101, &payload),
            ),
            "forward progress is still accepted"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
            (0x0000_0101, true),
        );
    }

    /// Two key-pair entries for the same partner are two security contexts
    /// with two independent counter spaces. Advancing one must neither admit
    /// a replay under the other nor suppress its legitimate lower counters.
    #[test]
    #[cfg(feature = "router")]
    fn distinct_key_pair_entries_keep_independent_replay_windows() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let tc_key = [0xA1; 16];
        let app_key = [0xB2; 16];
        for (key, key_type) in [
            (tc_key, crate::security::ApsKeyType::TrustCenterLinkKey),
            (app_key, crate::security::ApsKeyType::ApplicationLinkKey),
        ] {
            aps.security_mut()
                .add_key(crate::security::ApsLinkKeyEntry {
                    partner_address: CHILD_IEEE,
                    key,
                    key_type,
                    outgoing_frame_counter: 0,
                    outgoing_frame_counter_limit: 0x1000,
                    incoming_frame_counter: 0,
                    incoming_frame_counter_valid: false,
                })
                .unwrap();
        }

        let payload = [0x18, 0x07, 0x0B];
        assert!(
            deliver_secured_data(
                &mut aps,
                &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x0000_0200, &payload),
            ),
            "the application link key decrypts even though the TC entry is tried first"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
            (0x0000_0200, true),
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
            (0, false),
            "the Trust Center window is untouched by application-key traffic"
        );

        // Far below the application key's window, yet perfectly valid for the
        // Trust Center key-pair entry's own window.
        assert!(
            deliver_secured_data(
                &mut aps,
                &secured_data_frame(&tc_key, &CHILD_IEEE, 0x02, 0x0000_0010, &payload),
            ),
            "the Trust Center key has an independent counter space"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
            (0x0000_0010, true),
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::ApplicationLinkKey),
            (0x0000_0200, true),
            "and committing it leaves the application window alone"
        );

        assert!(
            !deliver_secured_data(
                &mut aps,
                &secured_data_frame(&tc_key, &CHILD_IEEE, 0x03, 0x0000_0010, &payload),
            ),
            "the Trust Center window still rejects its own replay"
        );
        assert_eq!(
            incoming_counter(&aps, crate::security::ApsKeyType::TrustCenterLinkKey),
            (0x0000_0010, true),
        );
    }

    /// Send one APS-secured, acknowledged unicast and return the layer plus
    /// the plaintext payload used.
    #[cfg(feature = "router")]
    fn secured_unicast_node(limit: u32) -> (ApsLayer<MockMac>, crate::security::AesKey) {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let link_key = [0xC3; 16];
        aps.nwk_mut()
            .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: link_key,
                key_type: crate::security::ApsKeyType::ApplicationLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: limit,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        (aps, link_key)
    }

    #[cfg(feature = "router")]
    const SECURED_PAYLOAD: [u8; 5] = [0x01, 0x02, 0x03, 0x04, 0x05];

    #[cfg(feature = "router")]
    fn send_secured_unicast(aps: &mut ApsLayer<MockMac>) -> u8 {
        let request = ApsdeDataRequest {
            dst_addr_mode: ApsAddressMode::Short,
            dst_address: ApsAddress::Short(CHILD_SHORT),
            dst_endpoint: 0x01,
            profile_id: 0x0104,
            cluster_id: 0x0006,
            src_endpoint: 0x01,
            payload: &SECURED_PAYLOAD,
            tx_options: ApsTxOptions {
                security_enabled: true,
                use_nwk_key: true,
                ack_request: true,
                fragmentation_permitted: false,
                include_extended_nonce: true,
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };
        block_on(aps.apsde_data_request(&request))
            .expect("the secured unicast is sent")
            .aps_counter
    }

    #[cfg(feature = "router")]
    fn secured_request<'a>(
        mode: ApsAddressMode,
        address: ApsAddress,
        payload: &'a [u8],
    ) -> ApsdeDataRequest<'a> {
        ApsdeDataRequest {
            dst_addr_mode: mode,
            dst_address: address,
            dst_endpoint: 0x01,
            profile_id: 0x0104,
            cluster_id: 0x0006,
            src_endpoint: 0x01,
            payload,
            tx_options: ApsTxOptions {
                security_enabled: true,
                use_nwk_key: true,
                ack_request: true,
                fragmentation_permitted: false,
                include_extended_nonce: true,
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        }
    }

    /// Finding F8: an APS-secured unicast to a device without a key-pair
    /// entry must fail instead of silently using the well-known
    /// preconfigured global key ("ZigBeeAlliance09"), which offers no
    /// confidentiality.
    #[test]
    #[cfg(feature = "router")]
    fn secured_unicast_without_link_key_fails_instead_of_using_the_global_key() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.aib.aps_trust_center_address = [0x11; 8];
        aps.nwk_mut()
            .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
        let request = secured_request(
            ApsAddressMode::Short,
            ApsAddress::Short(CHILD_SHORT),
            &SECURED_PAYLOAD,
        );
        let result = block_on(aps.apsde_data_request(&request));
        assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
        assert!(aps.nwk().mac().tx_history().is_empty());

        // Unknown IEEE address: no key can be selected either.
        let request = secured_request(
            ApsAddressMode::Short,
            ApsAddress::Short(ShortAddress(0x4321)),
            &SECURED_PAYLOAD,
        );
        let result = block_on(aps.apsde_data_request(&request));
        assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
        assert!(aps.nwk().mac().tx_history().is_empty());
    }

    /// R22 §2.2.4.1.1: a group-addressed APS frame is carried as a NWK
    /// broadcast to the rx-on-when-idle devices (0xFFFD), never to 0xFFFF.
    #[test]
    #[cfg(feature = "router")]
    fn group_frames_are_nwk_broadcast_to_rx_on_when_idle_devices() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let request = ApsdeDataRequest {
            dst_addr_mode: ApsAddressMode::Group,
            dst_address: ApsAddress::Group(0x0B84),
            dst_endpoint: 0xFF,
            profile_id: 0x0104,
            cluster_id: 0x0006,
            src_endpoint: 0x01,
            payload: &[0x01, 0x00, 0x02],
            tx_options: ApsTxOptions {
                use_nwk_key: true,
                ..ApsTxOptions::default()
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };
        block_on(aps.apsde_data_request(&request)).unwrap();
        let sent = &aps.nwk().mac().tx_history()[0];
        let frame = sent.payload.as_slice();
        assert_eq!(
            u16::from_le_bytes([frame[2], frame[3]]),
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE.0,
            "NWK destination"
        );
        assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), LOCAL_SHORT.0);
    }

    /// Finding F8: APS security is end-to-end with a pairwise key and is
    /// never applied to group or broadcast frames (R22 §4.4.1).
    #[test]
    #[cfg(feature = "router")]
    fn secured_group_and_broadcast_requests_are_rejected() {
        let (mut aps, _) = secured_unicast_node(0x1000);
        for (mode, address) in [
            (ApsAddressMode::Group, ApsAddress::Group(0x0001)),
            (
                ApsAddressMode::Short,
                ApsAddress::Short(ShortAddress(0xFFFD)),
            ),
        ] {
            let request = secured_request(mode, address, &SECURED_PAYLOAD);
            let result = block_on(aps.apsde_data_request(&request));
            assert_eq!(result.unwrap_err(), ApsStatus::SecurityFail);
        }
        assert!(aps.nwk().mac().tx_history().is_empty());
    }

    #[test]
    #[cfg(feature = "router")]
    fn provisional_parent_blocks_application_traffic_but_allows_zdo_proof() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.nwk_mut().nib_mut().parent_link_provisional = true;

        let application = ApsdeDataRequest {
            dst_addr_mode: ApsAddressMode::Short,
            dst_address: ApsAddress::Short(ShortAddress::COORDINATOR),
            dst_endpoint: 1,
            profile_id: 0x0104,
            cluster_id: 0x0006,
            src_endpoint: 1,
            payload: &[0x01],
            tx_options: ApsTxOptions::default(),
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };
        assert!(matches!(
            block_on(aps.apsde_data_request(&application)),
            Err(ApsStatus::SecurityFail)
        ));
        assert!(aps.nwk().mac().tx_history().is_empty());

        let zdo = ApsdeDataRequest {
            dst_addr_mode: ApsAddressMode::Short,
            dst_address: ApsAddress::Short(ShortAddress::COORDINATOR),
            dst_endpoint: 0,
            profile_id: 0x0000,
            cluster_id: 0x0002,
            src_endpoint: 0,
            payload: &[0x42],
            tx_options: ApsTxOptions {
                use_nwk_key: true,
                ..ApsTxOptions::default()
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };
        block_on(aps.apsde_data_request(&zdo)).unwrap();
        assert_eq!(aps.nwk().mac().tx_history().len(), 1);
    }

    #[cfg(feature = "green-power")]
    fn gp_alias_request(
        mode: ApsAddressMode,
        address: ApsAddress,
        tx_options: ApsTxOptions,
    ) -> ApsdeDataRequest<'static> {
        ApsdeDataRequest {
            dst_addr_mode: mode,
            dst_address: address,
            dst_endpoint: 242,
            profile_id: 0xA1E0,
            cluster_id: 0x0021,
            src_endpoint: 242,
            payload: &[0x19, 0x01, 0x00, 0x08, 0x00],
            tx_options,
            radius: 0,
            alias_src_addr: Some(ShortAddress(0x5AA5)),
            alias_seq: Some(0x37),
        }
    }

    /// GP 1.1 A.3.6.3.3: a GP Notification tunnelled with an alias carries
    /// the alias as NWK source address and sequence number, while this
    /// device's NIB address and sequence counter are left untouched and the
    /// alias is consumed by that one frame.
    #[test]
    #[cfg(all(feature = "router", feature = "green-power"))]
    fn gp_alias_replaces_nwk_source_and_sequence_for_one_frame() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        aps.nwk_mut().nib_mut().sequence_number = 0x10;
        let request = gp_alias_request(
            ApsAddressMode::Group,
            ApsAddress::Group(0x0B84),
            ApsTxOptions {
                use_nwk_key: true,
                ..ApsTxOptions::default()
            },
        );
        let aps_counter_before = aps.aps_counter;
        let confirm = block_on(aps.apsde_data_request(&request)).unwrap();
        let frame = aps.nwk().mac().tx_history()[0].payload.as_slice();
        assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), 0x5AA5);
        assert_eq!(frame[7], 0x37);
        assert_eq!(aps.nwk().nib().network_address, LOCAL_SHORT);
        assert_eq!(aps.nwk().nib().sequence_number, 0x10);
        // GP 1.1.2 A.3.6.3.3.2: the APS counter equals the alias sequence
        // number and this device's own APS counter is not consumed.
        assert_eq!(confirm.aps_counter, 0x37);
        assert_eq!(aps.aps_counter, aps_counter_before);

        // The next ordinary frame uses this device's own identity again.
        let mut plain = gp_alias_request(
            ApsAddressMode::Group,
            ApsAddress::Group(0x0B84),
            ApsTxOptions {
                use_nwk_key: true,
                ..ApsTxOptions::default()
            },
        );
        plain.alias_src_addr = None;
        plain.alias_seq = None;
        let plain_confirm = block_on(aps.apsde_data_request(&plain)).unwrap();
        assert_eq!(plain_confirm.aps_counter, aps_counter_before);
        let frame = aps.nwk().mac().tx_history()[1].payload.as_slice();
        assert_eq!(u16::from_le_bytes([frame[4], frame[5]]), LOCAL_SHORT.0);
        assert_eq!(frame[7], 0x10);
        assert_eq!(aps.nwk().nib().sequence_number, 0x11);
    }

    /// An alias may not be combined with APS ACK, APS security or a missing
    /// alias sequence: those would bind the frame to an identity the alias
    /// does not own.
    #[test]
    #[cfg(all(feature = "router", feature = "green-power"))]
    fn gp_alias_rejects_ack_security_and_partial_alias() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let unicast = (
            ApsAddressMode::Short,
            ApsAddress::Short(ShortAddress(0x0000)),
        );
        for options in [
            ApsTxOptions {
                ack_request: true,
                ..ApsTxOptions::default()
            },
            ApsTxOptions {
                security_enabled: true,
                ..ApsTxOptions::default()
            },
        ] {
            let request = gp_alias_request(unicast.0, unicast.1, options);
            assert_eq!(
                block_on(aps.apsde_data_request(&request)).unwrap_err(),
                ApsStatus::IllegalRequest
            );
        }
        let mut partial = gp_alias_request(unicast.0, unicast.1, ApsTxOptions::default());
        partial.alias_seq = None;
        assert_eq!(
            block_on(aps.apsde_data_request(&partial)).unwrap_err(),
            ApsStatus::IllegalRequest
        );
        assert!(aps.nwk().mac().tx_history().is_empty());
    }

    /// Split a secured APS frame into (header bytes, security header,
    /// decrypted payload), verifying the MIC with `key`.
    #[cfg(feature = "router")]
    fn secured_data_parts(
        frame: &[u8],
        key: &crate::security::AesKey,
    ) -> (
        heapless::Vec<u8, 32>,
        crate::security::ApsSecurityHeader,
        heapless::Vec<u8, 128>,
    ) {
        let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
        assert!(header.frame_control.security, "the frame is APS-secured");
        let (security_header, security_header_len) =
            crate::security::ApsSecurityHeader::parse(&frame[header_len..])
                .expect("APS auxiliary header parses");
        let aad_len = header_len + security_header_len;
        let payload = crate::security::ApsSecurity::new()
            .decrypt(&frame[..aad_len], &frame[aad_len..], key, &security_header)
            .expect("the MIC verifies and the payload decrypts");
        (
            heapless::Vec::from_slice(&frame[..header_len]).unwrap(),
            security_header,
            payload,
        )
    }

    #[cfg(feature = "router")]
    fn secured_command_parts(
        frame: &[u8],
        key: &crate::security::AesKey,
    ) -> (
        heapless::Vec<u8, 32>,
        crate::security::ApsSecurityHeader,
        heapless::Vec<u8, 128>,
    ) {
        let (header, header_len) = ApsHeader::parse(frame).expect("APS header parses");
        assert_eq!(header.frame_control.frame_type, ApsFrameType::Command as u8);
        let (security_header, security_header_len) =
            crate::security::ApsSecurityHeader::parse(&frame[header_len..])
                .expect("APS auxiliary header parses");
        let aad_len = header_len + security_header_len;
        let mut aad = [0u8; 32];
        aad[..aad_len].copy_from_slice(&frame[..aad_len]);
        aad[header_len] |= crate::security::SEC_LEVEL_ENC_MIC_32;
        let payload = crate::security::ApsSecurity::new()
            .decrypt(&aad[..aad_len], &frame[aad_len..], key, &security_header)
            .expect("the command MIC verifies and its payload decrypts");
        (
            heapless::Vec::from_slice(&frame[..header_len]).unwrap(),
            security_header,
            payload,
        )
    }

    /// R22 §4.4.1.1 forbids reusing an APS frame counter with the same key,
    /// and this stack's own receive path (and any conformant peer) drops a
    /// repeated one as a replay. A secured unicast that lost its first copy
    /// therefore could never be acknowledged while the retry replayed the
    /// stored ciphertext. Every retry must instead be encrypted again under
    /// the next counter of the same key-pair entry, with the APS header — and
    /// with it the APS counter the acknowledgement is keyed on — unchanged.
    #[test]
    #[cfg(feature = "router")]
    fn every_secured_retransmission_uses_a_fresh_frame_counter() {
        let (mut aps, link_key) = secured_unicast_node(0x1000);
        let aps_counter = send_secured_unicast(&mut aps);

        let original = nwk_payload(&aps.nwk().mac().tx_history()[0]);
        let (original_header, original_security, original_payload) =
            secured_data_parts(&original, &link_key);
        assert_eq!(original_payload.as_slice(), &SECURED_PAYLOAD);
        let mut previous_frame = original.clone();

        for retry in 1..=3u32 {
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
            let retransmissions = aps.age_ack_table();
            assert_eq!(retransmissions.len(), 1, "retry {retry} is due");
            assert_eq!(retransmissions[0].dst_addr, CHILD_SHORT);

            let frame = retransmissions[0].frame.clone();
            let (header, security_header, payload) = secured_data_parts(&frame, &link_key);
            assert_eq!(
                header, original_header,
                "retry {retry} repeats the original APS header, including its APS counter"
            );
            assert_eq!(
                security_header.frame_counter,
                original_security.frame_counter + retry,
                "retry {retry} draws a fresh APS frame counter"
            );
            assert_eq!(
                security_header.source_address, original_security.source_address,
                "the CCM* nonce source is unchanged"
            );
            assert_eq!(
                payload.as_slice(),
                &SECURED_PAYLOAD,
                "retry {retry} re-encrypts the same plaintext with a valid MIC"
            );
            assert_ne!(
                frame.as_slice(),
                previous_frame.as_slice(),
                "retry {retry} must not put the same nonce and ciphertext on the air again"
            );
            previous_frame = frame;
        }

        assert!(
            !aps.confirm_ack(CHILD_SHORT.0, aps_counter),
            "an unsecured ACK cannot complete an APS-secured transmission"
        );
        assert!(
            aps.confirm_ack_with_security(CHILD_SHORT.0, aps_counter, true),
            "the retries stay part of the same APS transaction"
        );
    }

    /// A retry can only be re-secured while the key-pair entry still exists
    /// and its durably reserved counter range still has room. Neither may
    /// degrade into replaying the previous ciphertext: the retry is dropped
    /// and the transaction released instead.
    #[test]
    // Per-key / NWK-shared counter semantics; `global-aps-counter` replaces
    // them (see the `global_aps_counter_*` tests).
    #[cfg(all(feature = "router", not(feature = "global-aps-counter")))]
    fn a_retransmission_is_dropped_when_no_fresh_counter_can_be_reserved() {
        // Reservation of exactly one counter: the original send consumes it.
        let (mut aps, _link_key) = secured_unicast_node(1);
        let aps_counter = send_secured_unicast(&mut aps);

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(
            aps.age_ack_table().is_empty(),
            "an exhausted counter reservation must not replay the secured frame"
        );
        assert!(
            aps.take_ack_status(aps_counter).is_none(),
            "the transaction is released instead of retrying with stale security"
        );

        // Same for a key-pair entry that disappeared (Remove-Device, re-key).
        let (mut aps, _link_key) = secured_unicast_node(0x1000);
        let aps_counter = send_secured_unicast(&mut aps);
        assert!(
            aps.security_mut()
                .remove_key(&CHILD_IEEE, crate::security::ApsKeyType::ApplicationLinkKey)
        );
        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(
            aps.age_ack_table().is_empty(),
            "a removed key-pair entry must not fall back to another key"
        );
        assert!(aps.take_ack_status(aps_counter).is_none());
    }

    #[test]
    #[cfg(feature = "router")]
    fn application_key_load_uses_derived_key_without_ack_or_retransmission() {
        let mut aps = aps_node(DeviceType::Coordinator, ShortAddress::COORDINATOR);
        aps.aib_mut().aps_trust_center_address = LOCAL_IEEE;
        aps.nwk_mut()
            .update_neighbor_address(CHILD_SHORT, CHILD_IEEE);
        let tclk = [0xD4; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: tclk,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        let application_key = [0xE5; 16];
        let partner = [0xA7; 8];

        block_on(aps.send_application_link_key_to(
            CHILD_SHORT,
            &CHILD_IEEE,
            &partner,
            &application_key,
            true,
        ))
        .unwrap();

        let derived = crate::security::derive_key_load_key(&tclk);
        let original = nwk_payload(&aps.nwk().mac().tx_history()[0]);
        let (original_header, _, original_payload) = secured_command_parts(&original, &derived);
        let (original_header, _) = ApsHeader::parse(&original_header).unwrap();
        assert!(!original_header.frame_control.ack_request);
        assert_eq!(
            original_payload[0],
            crate::frames::ApsCommandId::TransportKey as u8
        );

        advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
        assert!(aps.age_ack_table().is_empty());
        assert!(
            aps.ack_handle(CHILD_SHORT.0, original_header.aps_counter)
                .is_none()
        );
    }

    // ── Fragmentation, duplicate rejection and group filtering ──────────

    #[cfg(feature = "router")]
    const PEER_SHORT: ShortAddress = ShortAddress(0x3333);

    /// Unsecured unicast data frame, optionally a fragment.
    #[cfg(feature = "router")]
    fn data_frame(
        aps_counter: u8,
        fragment: Option<(u8, u8)>,
        ack_request: bool,
        payload: &[u8],
    ) -> heapless::Vec<u8, 128> {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request,
                extended_header: fragment.is_some(),
            },
            dst_endpoint: Some(0x01),
            group_address: None,
            cluster_id: Some(0x0006),
            profile_id: Some(0x0104),
            src_endpoint: Some(0x02),
            aps_counter,
            extended_header: fragment.map(|(fragmentation, block_number)| ApsExtendedHeader {
                fragmentation,
                block_number,
                ack_bitfield: None,
            }),
        };
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        frame[header_len..header_len + payload.len()].copy_from_slice(payload);
        heapless::Vec::from_slice(&frame[..header_len + payload.len()]).unwrap()
    }

    /// Feed a frame and return the delivered payload, if any.
    #[cfg(feature = "router")]
    fn deliver(aps: &mut ApsLayer<MockMac>, frame: &[u8]) -> Option<heapless::Vec<u8, 256>> {
        let mut buf = ApsFrameBuffer::new();
        aps.process_incoming_aps_frame(
            frame,
            PEER_SHORT,
            LOCAL_SHORT,
            200,
            IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
            &mut buf,
        )
        .map(|indication| heapless::Vec::from_slice(indication.payload).unwrap())
    }

    /// R22 §2.2.8.4.5.2: every block of a fragmented transaction carries the
    /// same APS counter, so blocks after the first must not be discarded as
    /// duplicates, and blocks are placed by number, not by arrival order.
    #[test]
    #[cfg(feature = "router")]
    fn fragments_sharing_one_counter_reassemble_in_block_order() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        // The ACK is unicast back to the sender; a router only transmits to a
        // known next hop (R22 §3.6.3.3), so the sender must be a neighbour.
        aps.nwk_mut().update_neighbor_address(PEER_SHORT, [0x33; 8]);
        let counter = 0x42;
        assert!(
            deliver(
                &mut aps,
                &data_frame(counter, Some((FRAG_SUBSEQUENT, 2)), true, b"CC")
            )
            .is_none()
        );
        assert!(
            aps.pending_aps_ack.is_none(),
            "block 2 of an unknown-size window is not ACKed yet"
        );
        assert!(
            deliver(
                &mut aps,
                &data_frame(counter, Some((FRAG_SUBSEQUENT, 1)), true, b"BBB")
            )
            .is_none()
        );
        let asdu = deliver(
            &mut aps,
            &data_frame(counter, Some((FRAG_FIRST, 3)), true, b"A"),
        )
        .expect("the final block delivers the ASDU");
        assert_eq!(asdu.as_slice(), b"ABBBCC");

        let ack = aps
            .pending_aps_ack
            .clone()
            .expect("the transaction is acknowledged");
        assert_eq!(ack.aps_counter, counter);
        assert_eq!(
            ack.fragment,
            Some(crate::fragment::FragmentAck {
                fragmentation: FRAG_FIRST,
                window_start: 0,
                bitfield: 0xFF,
            })
        );

        // On air: ACK frame with extended header, block number and bitfield.
        block_on(aps.send_pending_aps_ack()).unwrap();
        let history = aps.nwk().mac().tx_history();
        let frame = nwk_payload(history.last().unwrap());
        assert_eq!(
            frame.as_slice(),
            &[
                0x82, 0x02, 0x06, 0x00, 0x04, 0x01, 0x01, 0x42, 0x01, 0x00, 0xFF
            ],
            "ACK: FC(ack|ext) dst-ep cluster profile src-ep counter | ext-FC block bitfield"
        );
    }

    /// A block retransmitted after the transaction completed (its final ACK
    /// was lost) is acknowledged again — never delivered twice.
    #[test]
    #[cfg(feature = "router")]
    fn a_block_repeated_after_completion_is_reacknowledged_not_redelivered() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        assert!(deliver(&mut aps, &data_frame(9, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
        let last = data_frame(9, Some((FRAG_SUBSEQUENT, 1)), true, b"B");
        assert_eq!(deliver(&mut aps, &last).unwrap().as_slice(), b"AB");
        aps.complete_data_persistence();
        aps.pending_aps_ack = None;

        assert!(deliver(&mut aps, &last).is_none());
        let ack = aps
            .pending_aps_ack
            .clone()
            .expect("the repeat is re-acknowledged");
        assert_eq!(ack.fragment.map(|f| f.bitfield), Some(0xFF));
        assert!(deliver(&mut aps, &data_frame(9, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
    }

    /// A fragment that is not an acknowledged unicast is dropped.
    #[test]
    #[cfg(feature = "router")]
    fn unacknowledged_fragments_are_dropped() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        assert!(deliver(&mut aps, &data_frame(3, Some((FRAG_FIRST, 2)), false, b"A")).is_none());
        assert!(
            deliver(
                &mut aps,
                &data_frame(3, Some((FRAG_SUBSEQUENT, 1)), false, b"B")
            )
            .is_none()
        );
        assert_eq!(aps.fragment_rx().active_sessions(), 0);
    }

    /// A frame whose durable commit was aborted must be accepted when the
    /// sender retries it — not ACKed and dropped as a duplicate.
    #[test]
    #[cfg(feature = "router")]
    fn an_aborted_data_frame_is_accepted_on_retry() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let frame = data_frame(0x55, None, true, b"payload");
        assert!(deliver(&mut aps, &frame).is_some());
        aps.abort_data_persistence();
        assert!(
            deliver(&mut aps, &frame).is_some(),
            "the retry is delivered"
        );
        aps.complete_data_persistence();
        assert!(deliver(&mut aps, &frame).is_none(), "now it is a duplicate");
    }

    /// The same for the block that completed a fragmented transaction.
    #[test]
    #[cfg(feature = "router")]
    fn an_aborted_final_fragment_is_accepted_on_retry() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        assert!(deliver(&mut aps, &data_frame(7, Some((FRAG_FIRST, 2)), true, b"A")).is_none());
        aps.complete_data_persistence();
        let last = data_frame(7, Some((FRAG_SUBSEQUENT, 1)), true, b"B");
        assert!(deliver(&mut aps, &last).is_some());
        aps.abort_data_persistence();
        assert_eq!(deliver(&mut aps, &last).unwrap().as_slice(), b"AB");
        aps.complete_data_persistence();
        assert!(deliver(&mut aps, &last).is_none());
    }

    /// `apsDuplicateRejectionTimeout` is in milliseconds of real time: no
    /// number of maintenance calls expires an entry early, and the entry
    /// expires after the timeout even without any maintenance call.
    #[test]
    #[cfg(feature = "router")]
    fn duplicate_rejection_expires_by_elapsed_time_not_call_count() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let timeout_ms = u32::from(aps.aib().aps_duplicate_rejection_timeout);
        assert!(!aps.is_aps_duplicate(0x1234, 1));
        for _ in 0..10_000 {
            aps.age_dup_table();
        }
        assert!(aps.is_aps_duplicate(0x1234, 1));
        advance_aps_clock(&mut aps, timeout_ms * 1000 - 1);
        assert!(aps.is_aps_duplicate(0x1234, 1));
        advance_aps_clock(&mut aps, 1);
        assert!(
            !aps.is_aps_duplicate(0x1234, 1),
            "expired without age_dup_table"
        );
    }

    /// R22 §2.2.4.1.2: a group-addressed frame is discarded unless a local
    /// endpoint is a member; members are reported for fan-out.
    #[test]
    #[cfg(feature = "router")]
    fn group_frames_require_local_membership() {
        let mut aps = aps_node(DeviceType::Router, LOCAL_SHORT);
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Group as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: Some(0x4321),
            cluster_id: Some(0x0006),
            profile_id: Some(0x0104),
            src_endpoint: Some(0x01),
            aps_counter: 1,
            extended_header: None,
        };
        let mut frame = [0u8; 16];
        let len = header.serialize(&mut frame);
        frame[len] = 0x01;
        assert!(deliver(&mut aps, &frame[..=len]).is_none(), "not a member");
        assert!(aps.group_member_endpoints(0x4321).is_empty());

        aps.group_table_mut().add_group(0x4321, 3);
        aps.group_table_mut().add_group(0x4321, 5);
        frame[len - 1] = 2; // fresh APS counter
        let mut buf = ApsFrameBuffer::new();
        let indication = aps
            .process_incoming_aps_frame(
                &frame[..=len],
                PEER_SHORT,
                ShortAddress(0xFFFF),
                200,
                IncomingNwkSecurity::new(true, Some(PARENT_IEEE)),
                &mut buf,
            )
            .expect("member group frame is delivered");
        assert_eq!(indication.dst_address, ApsAddress::Group(0x4321));
        assert_eq!(indication.dst_endpoint, 0xFF);
        assert_eq!(aps.group_member_endpoints(0x4321), &[3, 5]);
    }

    // ── Network co-processor receive metadata (`host-passthrough`) ─────

    /// The host learns whether a data frame was APS-secured, and with which
    /// kind of link key, separately from NWK security.
    #[test]
    #[cfg(all(feature = "router", feature = "host-passthrough"))]
    fn last_rx_security_reports_aps_security_and_the_key_source() {
        use crate::{ApsRxKeySource, ApsRxSecurity};
        let (mut aps, app_key) = secured_unicast_node(0x1000);
        assert_eq!(aps.last_rx_security(), ApsRxSecurity::default());

        let payload = [0x18, 0x07, 0x0B];
        assert!(deliver_secured_data(
            &mut aps,
            &secured_data_frame(&app_key, &CHILD_IEEE, 0x01, 0x100, &payload),
        ));
        assert_eq!(
            aps.last_rx_security(),
            ApsRxSecurity {
                aps_secured: true,
                key_source: ApsRxKeySource::Application,
            }
        );

        let tc_key = [0xD4; 16];
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry {
                partner_address: CHILD_IEEE,
                key: tc_key,
                key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0x1000,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        assert!(deliver_secured_data(
            &mut aps,
            &secured_data_frame(&tc_key, &CHILD_IEEE, 0x02, 0x200, &payload),
        ));
        assert_eq!(
            aps.last_rx_security().key_source,
            ApsRxKeySource::UniqueTrustCenter
        );

        // NWK-only security: not APS-secured, no key source.
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: Some(0x01),
            group_address: None,
            cluster_id: Some(0x0006),
            profile_id: Some(0x0104),
            src_endpoint: Some(0x01),
            aps_counter: 0x03,
            extended_header: None,
        };
        let mut frame = [0u8; 32];
        let len = header.serialize(&mut frame);
        frame[len] = 0x42;
        assert!(deliver_secured_data(&mut aps, &frame[..len + 1]));
        assert_eq!(aps.last_rx_security(), ApsRxSecurity::default());

        assert_eq!(
            ApsRxKeySource::from_origin(
                Some(crate::security::ApsKeyOrigin::PreconfiguredGlobal),
                false
            ),
            ApsRxKeySource::GlobalTrustCenter
        );
        assert_eq!(
            ApsRxKeySource::from_origin(
                Some(crate::security::ApsKeyOrigin::KeyPair {
                    partner: CHILD_IEEE,
                    key_type: crate::security::ApsKeyType::TrustCenterLinkKey,
                }),
                true
            ),
            ApsRxKeySource::GlobalTrustCenter,
            "a key-pair partner verified with the default key is global"
        );
    }

    /// The handle of an acknowledged unicast resolves to `Confirmed` when the
    /// APS ACK arrives, and to `None` once its retries are exhausted.
    #[test]
    #[cfg(all(feature = "router", feature = "host-passthrough"))]
    fn last_ack_handle_tracks_the_ack_outcome_of_the_last_request() {
        let (mut aps, _) = secured_unicast_node(0x1000);
        assert_eq!(aps.last_ack_handle(), None);

        let acked = send_secured_unicast(&mut aps);
        let handle = aps.last_ack_handle().expect("tracked");
        assert_eq!(
            (handle.destination(), handle.aps_counter()),
            (CHILD_SHORT, acked)
        );
        assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Pending));
        assert!(aps.confirm_ack_with_security(CHILD_SHORT.0, acked, true));
        assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Confirmed));
        aps.clear_ack_status(handle);
        assert_eq!(aps.ack_status(handle), None);

        let lost = send_secured_unicast(&mut aps);
        let handle = aps.last_ack_handle().expect("tracked");
        assert_eq!(handle.aps_counter(), lost);
        // apscMaxFrameRetries (3) retries, then one more window.
        for _ in 0..4 {
            assert_eq!(aps.ack_status(handle), Some(crate::ApsAckStatus::Pending));
            advance_aps_clock(&mut aps, crate::APS_ACK_WAIT_DURATION_US);
            let _ = aps.age_ack_table();
        }
        assert_eq!(aps.ack_status(handle), None, "retries exhausted");
        assert_eq!(aps.last_ack_handle(), None);
    }
}

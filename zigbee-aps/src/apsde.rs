//! APSDE — APS Data Entity.
//!
//! Provides the APSDE-DATA service for sending and receiving application
//! data through the APS layer (Zigbee spec 2.2.4).
//!
//! - `APSDE-DATA.request`:    send data from upper layer to a peer
//! - `APSDE-DATA.confirm`:    transmission result
//! - `APSDE-DATA.indication`: received data delivered to upper layer
//!
//! This file keeps the service types, frame and security helpers; the
//! `impl ApsLayer` items are split by concern into child modules that
//! `use super::*`, so names resolve exactly as here:
//!
//! | Module | Concern |
//! |---|---|
//! | `data_request` | APSDE-DATA.request, security, fragmentation |
//! | `receive` | incoming frames, replay, duplicates, reassembly, APS acks |
//! | `incoming_commands` | received APS security commands, Transport Key, Tunnel |
//! | `outgoing_commands` | sent APS security commands and key transport |
//! | `key_material` | link-key material and frame-counter selection |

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

mod data_request;
mod incoming_commands;
mod key_material;
mod outgoing_commands;
mod receive;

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
    own_address: IeeeAddress,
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
    // A device never secures a frame for itself. The coordinator is its own
    // Trust Center and has no link key with itself, so a frame in its name
    // would pass under the well-known key with Trust Center authority.
    if sec_hdr.source_address == Some(own_address) {
        log::warn!("[APS] rejecting a secured frame in our own name");
        return None;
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

/// Convert an NLDE-DATA.confirm failure to the APSDE-DATA.confirm status.
/// Route failures pass through with their NWK value (R22 2.2.4.1.2); the
/// remaining transmission failures report APS `NO_ACK`.
pub(crate) fn nwk_status_to_aps(nwk_err: NwkStatus) -> ApsStatus {
    match nwk_err {
        NwkStatus::FrameTooLong => ApsStatus::AsduTooLong,
        NwkStatus::InvalidRequest => ApsStatus::IllegalRequest,
        NwkStatus::RouteDiscoveryFailed => ApsStatus::RouteDiscoveryFailed,
        NwkStatus::RouteError | NwkStatus::ChannelAccessFailure => ApsStatus::RouteError,
        _ => ApsStatus::NoAck,
    }
}

#[cfg(test)]
mod tests;

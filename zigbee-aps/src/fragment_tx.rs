//! Transmit side of APS fragmentation (Zigbee PRO R22 §2.2.8.4.5.1).
//!
//! One fragmented transaction is in flight at a time. Its blocks share one
//! APS counter; the first carries the total block count, later ones their
//! block number. The receiver acknowledges the blocks of its window
//! (`apsMaxWindowSize`), a constant of the profile that no frame carries. The
//! transaction is in one of two states:
//!
//! - **Normal**, window 1: one block is out. Its acknowledgement resets the
//!   retry counter and sends the next one. Without it the block is repeated
//!   every `apscAckWaitDuration`, at most `apscMaxFrameRetries` times.
//! - **Legacy**, for a receiver with a larger window (this stack up to NCP
//!   0.1.14 had 8): it says nothing to block 0 but waits for the rest of its
//!   window. So when all repeats of block 0 have stayed unanswered, the whole
//!   window is sent, and what is not acknowledged of it once per
//!   `apscAckWaitDuration`, again at most `apscMaxFrameRetries` times. This
//!   counter is never reset, and there is no way back.
//!
//! An acknowledgement counts for the blocks it names, never for those before
//! them. It is read by its own fragmentation sub-field, which repeats that of
//! the block it answers (R22 §2.2.5.2.3): only an answer to a *later* block
//! with block number 0 comes from a window larger than 1, and only then the
//! bitfield is more than the filling behind a window of 1.
//!
//! What an acknowledgement does not tell is a window of 2 to 7: the bits behind
//! it are filled with ones as well (R22 §2.2.8.4.5.2). With such a receiver a
//! block behind its window that is lost after such an acknowledgement stays
//! unnoticed.
//!
//! The transaction ends when every block is acknowledged, or with `NO_ACK`. It
//! takes at most `blocks * (1 + apscMaxFrameRetries) * apscAckWaitDuration`,
//! that is 6 s per block: 24 s for the 4 blocks of the longest message, 36 s
//! for the 6 blocks of one with APS security.
//!
//! The final result is reported by [`ApsLayer::take_fragmented_tx_confirm`].
//! An APS-secured transaction secures every block independently with a fresh
//! frame counter (R22 §4.4.1.1) and is only advanced by an APS-secured ACK.

use zigbee_mac::MacDriver;
use zigbee_types::{IeeeAddress, ShortAddress};

use crate::apsde::{ApsdeDataConfirm, ApsdeDataRequest};
use crate::fragment::{APS_MAX_FRAGMENT_BLOCKS, APS_MAX_FRAGMENTED_ASDU};
use crate::frames::{
    ApsDeliveryMode, ApsExtendedHeader, ApsFrameControl, ApsFrameType, ApsHeader, FRAG_FIRST,
    FRAG_SUBSEQUENT,
};
use crate::{APS_ACK_WAIT_DURATION_US, ApsLayer, ApsStatus};

/// ASDU octets per block of an unsecured fragmented transaction.
///
/// Header of a fragment: frame control, endpoints, cluster, profile, counter
/// and the two-octet extended header (10 octets) — 74 octets of APS frame,
/// which fits a NWK-secured unicast with room for NWK source-route and IEEE
/// address fields.
pub const APS_FRAGMENT_BLOCK_SIZE: usize = 64;
/// ASDU octets per block when each block also carries APS security
/// (14-octet auxiliary header with extended nonce + 4-octet MIC).
pub const APS_SECURED_FRAGMENT_BLOCK_SIZE: usize = 48;

/// APS security of a fragmented transaction.
#[derive(Debug, Clone, Copy)]
struct FragmentTxSecurity {
    origin: crate::security::ApsKeyOrigin,
    src_ieee: IeeeAddress,
}

/// State of the outgoing fragmented transaction.
pub(crate) struct FragmentTxSession {
    dst: ShortAddress,
    /// As in `PendingApsAckEntry`.
    #[cfg(feature = "router")]
    owner: Option<IeeeAddress>,
    confirm: ApsdeDataConfirm,
    dst_endpoint: u8,
    src_endpoint: u8,
    cluster_id: u16,
    profile_id: u16,
    radius: u8,
    use_nwk_key: bool,
    security: Option<FragmentTxSecurity>,
    payload: [u8; APS_MAX_FRAGMENTED_ASDU],
    len: u16,
    block_size: u8,
    total: u8,
    /// Bit *n* = block *n* acknowledged.
    acked: u16,
    /// Bit *n* = block *n* must be (re)sent.
    due: u16,
    retries: u8,
    max_retries: u8,
    /// See the module documentation.
    legacy: bool,
    /// Waiting for an acknowledgement since `waiting_since_us`.
    waiting: bool,
    waiting_since_us: u32,
}

impl FragmentTxSession {
    fn all_mask(&self) -> u16 {
        if self.total >= 16 {
            u16::MAX
        } else {
            (1u16 << self.total) - 1
        }
    }

    /// The blocks to send now: the lowest one without an acknowledgement, in
    /// the legacy state all of its window without one.
    fn unanswered(&self) -> u16 {
        let lowest = self.acked.trailing_ones();
        let window = if self.legacy {
            0xFF << (lowest & !7)
        } else {
            1 << lowest
        };
        window as u16 & self.all_mask() & !self.acked
    }

    fn block(&self, block: u8) -> &[u8] {
        let size = usize::from(self.block_size);
        let start = usize::from(block) * size;
        let end = (start + size).min(usize::from(self.len));
        &self.payload[start..end]
    }

    fn header(&self, block: u8) -> ApsHeader {
        ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: self.security.is_some(),
                ack_request: true,
                extended_header: true,
            },
            dst_endpoint: Some(self.dst_endpoint),
            group_address: None,
            cluster_id: Some(self.cluster_id),
            profile_id: Some(self.profile_id),
            src_endpoint: Some(self.src_endpoint),
            aps_counter: self.confirm.aps_counter,
            extended_header: Some(ApsExtendedHeader {
                fragmentation: if block == 0 {
                    FRAG_FIRST
                } else {
                    FRAG_SUBSEQUENT
                },
                block_number: if block == 0 { self.total } else { block },
                ack_bitfield: None,
            }),
        }
    }

    /// Apply an acknowledgement; see the module documentation.
    fn apply_ack(&mut self, fragmentation: u8, block_number: u8, bitfield: u8) {
        let whole_window = self.legacy && fragmentation == FRAG_SUBSEQUENT && block_number == 0;
        let named = if whole_window {
            u16::from(bitfield)
        } else {
            u16::from(bitfield & 1)
                .checked_shl(block_number.into())
                .unwrap_or(0)
        };
        let before = self.unanswered();
        let newly = named & before;
        if newly == 0 {
            return;
        }
        self.acked |= newly;
        self.due &= !newly;
        if !self.legacy {
            self.retries = 0;
            self.waiting = false;
        }
        // Without an answer for the rest of a window its blocks are still
        // under way; the timer, which runs on, sends them again.
        if whole_window || newly == before {
            self.due |= self.unanswered();
        }
    }

    /// `apscAckWaitDuration` has passed. Returns whether to go on.
    fn next_attempt(&mut self) -> bool {
        self.waiting = false;
        if self.retries < self.max_retries {
            self.retries += 1;
        } else if !self.legacy && self.acked == 0 {
            self.legacy = true;
            self.retries = 0;
        } else {
            return false;
        }
        self.due = self.unanswered();
        true
    }

    fn complete(&self) -> bool {
        self.acked == self.all_mask()
    }
}

impl<M: MacDriver> ApsLayer<M> {
    /// Start a fragmented APSDE-DATA transaction (R22 §2.2.8.4.5.1) and send
    /// its first block.
    ///
    /// Fragmentation is defined for acknowledged unicast only; anything else
    /// — and an ASDU beyond [`APS_MAX_FRAGMENTED_ASDU`] — is refused with
    /// `ASDU_TOO_LONG`. While a transaction is in flight a second one is
    /// refused with `INSUFFICIENT_SPACE`.
    ///
    /// `Ok` means the transaction was accepted and its first block handed to
    /// the NWK layer; the delivery result is reported later by
    /// [`Self::take_fragmented_tx_confirm`].
    pub(crate) async fn start_fragmented_tx(
        &mut self,
        req: &ApsdeDataRequest<'_>,
        nwk_dst: ShortAddress,
        delivery_mode: ApsDeliveryMode,
        radius: u8,
    ) -> Result<ApsdeDataConfirm, ApsStatus> {
        if delivery_mode != ApsDeliveryMode::Unicast
            || !req.tx_options.ack_request
            || req.payload.len() > APS_MAX_FRAGMENTED_ASDU
        {
            return Err(ApsStatus::AsduTooLong);
        }
        if self.fragment_tx.is_some() {
            // The single fragmented-transmission slot is taken.
            return Err(ApsStatus::TableFull);
        }
        let security = if req.tx_options.security_enabled {
            let dst_ieee = self.nwk.find_ieee_by_short(nwk_dst);
            let origin = self
                .aps_data_key_origin(dst_ieee.as_ref(), nwk_dst)
                .ok_or(ApsStatus::SecurityFail)?;
            Some(FragmentTxSecurity {
                origin,
                src_ieee: self.nwk.nib().ieee_address,
            })
        } else {
            None
        };
        let block_size = if security.is_some() {
            APS_SECURED_FRAGMENT_BLOCK_SIZE
        } else {
            APS_FRAGMENT_BLOCK_SIZE
        };
        let total = req.payload.len().div_ceil(block_size);
        if total > usize::from(APS_MAX_FRAGMENT_BLOCKS) || total < 2 {
            return Err(ApsStatus::AsduTooLong);
        }

        let aps_counter = self.next_aps_counter();
        let mut payload = [0u8; APS_MAX_FRAGMENTED_ASDU];
        payload[..req.payload.len()].copy_from_slice(req.payload);
        self.fragment_tx = Some(FragmentTxSession {
            dst: nwk_dst,
            #[cfg(feature = "router")]
            owner: self.nwk.find_ieee_by_short(nwk_dst),
            confirm: ApsdeDataConfirm {
                status: ApsStatus::Success,
                dst_addr_mode: req.dst_addr_mode,
                dst_address: req.dst_address,
                dst_endpoint: req.dst_endpoint,
                src_endpoint: req.src_endpoint,
                aps_counter,
            },
            dst_endpoint: req.dst_endpoint,
            src_endpoint: req.src_endpoint,
            cluster_id: req.cluster_id,
            profile_id: req.profile_id,
            radius,
            use_nwk_key: req.tx_options.use_nwk_key,
            security,
            payload,
            len: req.payload.len() as u16,
            block_size: block_size as u8,
            total: total as u8,
            acked: 0,
            due: 1,
            retries: 0,
            legacy: false,
            max_retries: self.aib.aps_max_frame_retries,
            waiting: false,
            waiting_since_us: self.nwk.mac().monotonic_micros(),
        });
        self.fragment_tx_confirm = None;

        // The first block must reach the NWK layer, otherwise the request
        // fails synchronously like an unfragmented one. On a busy channel the
        // acknowledgement timer sends it again, like a lost block.
        let Some((dst, use_nwk_key, radius, frame)) = self.next_due_fragment() else {
            self.drop_fragment_tx();
            return Err(ApsStatus::SecurityFail);
        };
        if let Err(error) = self
            .nwk
            .nlde_data_request(dst, radius, &frame, use_nwk_key, true)
            .await
            && error != zigbee_nwk::NwkStatus::ChannelAccessFailure
        {
            self.drop_fragment_tx();
            return Err(crate::apsde::nwk_status_to_aps(error));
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

    fn drop_fragment_tx(&mut self) {
        if let Some(mut session) = self.fragment_tx.take() {
            crate::zeroize(&mut session.payload);
        }
    }

    fn finish_fragment_tx(&mut self, status: ApsStatus) {
        if let Some(session) = self.fragment_tx.as_ref() {
            let mut confirm = session.confirm;
            confirm.status = status;
            log::debug!(
                "[APS frag] transaction counter={} to 0x{:04X} finished: {:?}",
                confirm.aps_counter,
                session.dst.0,
                status
            );
            self.fragment_tx_confirm = Some(confirm);
        }
        self.drop_fragment_tx();
    }

    /// Build the lowest due block and mark it sent. Starts the acknowledgement
    /// timer, unless it runs, once no block is left to send.
    pub(crate) fn next_due_fragment(
        &mut self,
    ) -> Option<(ShortAddress, bool, u8, heapless::Vec<u8, 128>)> {
        let session = self.fragment_tx.as_ref()?;
        if session.due == 0 {
            return None;
        }
        let block = session.due.trailing_zeros() as u8;
        let header = session.header(block);
        let security = session.security;
        let (dst, use_nwk_key, radius) = (session.dst, session.use_nwk_key, session.radius);
        let mut header_buf = [0u8; 16];
        let header_len = header.serialize(&mut header_buf);

        let frame = match security {
            None => {
                let session = self.fragment_tx.as_ref()?;
                let chunk = session.block(block);
                let mut frame = heapless::Vec::<u8, 128>::new();
                frame.extend_from_slice(&header_buf[..header_len]).ok()?;
                frame.extend_from_slice(chunk).ok()?;
                Some(frame)
            }
            Some(security) => {
                let mut chunk = [0u8; APS_SECURED_FRAGMENT_BLOCK_SIZE];
                let chunk_len = {
                    let block_data = self.fragment_tx.as_ref()?.block(block);
                    chunk[..block_data.len()].copy_from_slice(block_data);
                    block_data.len()
                };
                let frame =
                    self.secure_fragment(&header_buf[..header_len], &chunk[..chunk_len], &security);
                crate::zeroize(&mut chunk);
                frame
            }
        };
        let Some(frame) = frame else {
            // No key or counter left: the transaction cannot continue.
            log::error!("[APS frag] cannot secure block {}; aborting", block);
            self.finish_fragment_tx(ApsStatus::SecurityFail);
            return None;
        };

        let now = self.nwk.mac().monotonic_micros();
        let session = self.fragment_tx.as_mut()?;
        session.due &= !(1u16 << block);
        if session.due == 0 && !session.waiting {
            session.waiting = true;
            session.waiting_since_us = now;
        }
        Some((dst, use_nwk_key, radius, frame))
    }

    fn secure_fragment(
        &mut self,
        header: &[u8],
        chunk: &[u8],
        security: &FragmentTxSecurity,
    ) -> Option<heapless::Vec<u8, 128>> {
        let key = self.security.key_for_origin(&security.origin)?;
        let frame_counter = self.next_frame_counter_for(&security.origin)?;
        let sec_hdr = crate::security::ApsSecurityHeader {
            security_control: crate::security::ApsSecurityHeader::APS_DEFAULT_EXT_NONCE,
            frame_counter,
            source_address: Some(security.src_ieee),
            key_seq_number: None,
        };
        let mut key = key;
        let frame = self.assemble_secured_frame(header, chunk, &key, &sec_hdr);
        crate::zeroize(&mut key);
        frame
    }

    /// Send every due block, `apsInterframeDelay` apart.
    async fn send_due_fragments(&mut self) {
        while let Some((dst, use_nwk_key, radius, frame)) = {
            let pending = self
                .fragment_tx
                .as_ref()
                .is_some_and(|session| session.due != 0);
            if pending {
                let delay_us = u32::from(self.aib.aps_interframe_delay) * 1000;
                self.nwk.mac_mut().delay_micros(delay_us).await;
                self.next_due_fragment()
            } else {
                None
            }
        } {
            // A lost block is recovered by the acknowledgement timer.
            let _ = self
                .nwk
                .nlde_data_request(dst, radius, &frame, use_nwk_key, true)
                .await;
        }
    }

    /// Run the acknowledgement timer of the fragmented transaction.
    pub(crate) fn poll_fragment_tx_timeout(&mut self) {
        let now = self.nwk.mac().monotonic_micros();
        let Some(session) = self.fragment_tx.as_mut() else {
            return;
        };
        if !session.waiting || now.wrapping_sub(session.waiting_since_us) < APS_ACK_WAIT_DURATION_US
        {
            return;
        }
        #[cfg(feature = "router")]
        if let Some(owner) = &session.owner
            && self.nwk.address_was_given_up(session.dst, owner)
        {
            self.finish_fragment_tx(ApsStatus::NoAck);
            return;
        }
        if !session.next_attempt() {
            log::warn!(
                "[APS frag] no acknowledgement for counter={} after {} retries",
                session.confirm.aps_counter,
                session.retries
            );
            self.finish_fragment_tx(ApsStatus::NoAck);
        }
    }

    /// Handle an incoming windowed acknowledgement. Returns whether it
    /// belonged to the fragmented transaction in flight.
    pub(crate) fn handle_fragment_ack(
        &mut self,
        src: ShortAddress,
        aps_counter: u8,
        ext: &ApsExtendedHeader,
        aps_secured: bool,
    ) -> bool {
        let Some(session) = self.fragment_tx.as_mut() else {
            return false;
        };
        if session.dst != src || session.confirm.aps_counter != aps_counter {
            return false;
        }
        // An APS-secured transaction is only advanced by an ACK the partner
        // secured with the link key; anyone holding just the network key
        // could forge an unsecured one.
        if session.security.is_some() && !aps_secured {
            log::warn!("[APS frag] ignoring unsecured ACK for an APS-secured transaction");
            return true;
        }
        let Some(bitfield) = ext.ack_bitfield else {
            return true;
        };
        session.apply_ack(ext.fragmentation, ext.block_number, bitfield);
        if session.complete() {
            self.finish_fragment_tx(ApsStatus::Success);
        }
        true
    }

    /// Drive the fragmented transaction: run its acknowledgement timer and
    /// send due blocks `apsInterframeDelay` apart.
    ///
    /// Call after processing received frames and from periodic maintenance.
    /// [`Self::age_ack_table`] performs the same work without the
    /// inter-frame delay, returning the blocks for the caller to send.
    pub async fn service_fragment_tx(&mut self) {
        self.poll_fragment_tx_timeout();
        self.send_due_fragments().await;
    }

    /// Whether a fragmented transaction is in flight.
    pub fn fragmented_tx_active(&self) -> bool {
        self.fragment_tx.is_some()
    }
}

#[cfg(all(test, feature = "router"))]
mod tests {
    use super::*;
    use crate::apsde::{ApsFrameBuffer, IncomingNwkSecurity};
    use crate::{ApsAddress, ApsAddressMode, ApsTxOptions};
    use core::future::Future;
    use core::task::{Context, Poll, Waker};
    use std::sync::Arc;
    use std::task::Wake;
    use zigbee_mac::PlatformServices;
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::{DeviceType, NwkLayer};
    use zigbee_types::PanId;

    const LOCAL_IEEE: IeeeAddress = [0x10; 8];
    const PEER_IEEE: IeeeAddress = [0x60; 8];
    const LOCAL: ShortAddress = ShortAddress(0x1111);
    const PEER: ShortAddress = ShortAddress(0x0000);
    const NETWORK_KEY: [u8; 16] = [0x31; 16];

    struct NoopWake;
    impl Wake for NoopWake {
        fn wake(self: Arc<Self>) {}
    }

    fn block_on<F: Future>(future: F) -> F::Output {
        let waker = Waker::from(Arc::new(NoopWake));
        let mut context = Context::from_waker(&waker);
        let mut future = std::pin::pin!(future);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
        }
    }

    fn node() -> ApsLayer<MockMac> {
        let mut nwk = NwkLayer::new(MockMac::new(LOCAL_IEEE), DeviceType::Router);
        nwk.set_joined(true);
        {
            let nib = nwk.nib_mut();
            nib.pan_id = PanId(0x1234);
            nib.network_address = LOCAL;
            nib.parent_address = ShortAddress::COORDINATOR;
            nib.ieee_address = LOCAL_IEEE;
            nib.security_enabled = true;
            nib.outgoing_frame_counter_limit = 0x1000;
        }
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        #[allow(unused_mut)]
        let mut aps = ApsLayer::new(nwk);
        // `global-aps-counter`: stand in for the coordinator's reservation.
        #[cfg(feature = "global-aps-counter")]
        assert!(aps.security_mut().set_global_outgoing_counter(0, 0x1000));
        aps
    }

    fn options(security_enabled: bool, ack_request: bool) -> ApsTxOptions {
        ApsTxOptions {
            security_enabled,
            use_nwk_key: true,
            ack_request,
            fragmentation_permitted: true,
            include_extended_nonce: false,
        }
    }

    fn request<'a>(
        payload: &'a [u8],
        dst: ApsAddress,
        mode: ApsAddressMode,
        tx_options: ApsTxOptions,
    ) -> ApsdeDataRequest<'a> {
        ApsdeDataRequest {
            dst_addr_mode: mode,
            dst_address: dst,
            dst_endpoint: 1,
            profile_id: 0x0104,
            cluster_id: 0x0006,
            src_endpoint: 2,
            payload,
            tx_options,
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        }
    }

    /// APS frames (NWK payloads) of every transmission so far.
    fn sent_aps_frames(aps: &ApsLayer<MockMac>) -> std::vec::Vec<std::vec::Vec<u8>> {
        aps.nwk()
            .mac()
            .tx_history()
            .iter()
            .map(|record| {
                let bytes = record.payload.as_slice();
                let (header, header_len) = zigbee_nwk::frames::NwkHeader::parse(bytes).unwrap();
                assert!(header.frame_control.security);
                let (sec, sec_len) =
                    zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[header_len..]).unwrap();
                let aad_len = header_len + sec_len;
                let mut aad = [0u8; 64];
                aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
                aad[header_len] = (aad[header_len] & !0x07) | 0x05;
                zigbee_nwk::security::NwkSecurity::new()
                    .decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &sec)
                    .unwrap()
                    .to_vec()
            })
            .collect()
    }

    fn ack_frame(counter: u8, window_start: u8, bitfield: u8) -> heapless::Vec<u8, 32> {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Ack as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: true,
            },
            dst_endpoint: Some(2),
            group_address: None,
            cluster_id: Some(0x0006),
            profile_id: Some(0x0104),
            src_endpoint: Some(1),
            aps_counter: counter,
            extended_header: Some(ApsExtendedHeader {
                fragmentation: FRAG_FIRST,
                block_number: window_start,
                ack_bitfield: Some(bitfield),
            }),
        };
        let mut buf = [0u8; 32];
        let len = header.serialize(&mut buf);
        heapless::Vec::from_slice(&buf[..len]).unwrap()
    }

    fn receive(aps: &mut ApsLayer<MockMac>, frame: &[u8]) {
        let mut buf = ApsFrameBuffer::new();
        let _ = aps.process_incoming_aps_frame(
            frame,
            PEER,
            LOCAL,
            200,
            IncomingNwkSecurity::new(true, Some(PEER_IEEE)),
            &mut buf,
        );
    }

    fn advance(aps: &mut ApsLayer<MockMac>, micros: u32) {
        block_on(aps.nwk_mut().mac_mut().delay_micros(micros));
    }

    fn payload() -> [u8; 200] {
        core::array::from_fn(|index| index as u8)
    }

    /// The blocks as they go on air: one at a time, each after the
    /// acknowledgement of the one before, the last one confirms SUCCESS.
    #[test]
    fn blocks_follow_their_acknowledgements_and_complete_with_success() {
        let mut aps = node();
        let data = payload();
        let confirm = block_on(aps.apsde_data_request(&request(
            &data,
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(false, true),
        )))
        .unwrap();
        let counter = confirm.aps_counter;
        for block in 0..4u8 {
            assert!(aps.has_pending_ack());
            // Fragments are driven by the CPU, not by a parent poll.
            assert!(!aps.awaits_unicast_ack_only());
            assert!(aps.take_fragmented_tx_confirm().is_none());
            let frames = sent_aps_frames(&aps);
            assert_eq!(frames.len(), usize::from(block) + 1);
            let frame = frames.last().unwrap();
            // Frame control data|AR|ext, ..., counter, extended header: first
            // with the total, or subsequent with the number.
            assert_eq!(frame[0], 0xC0);
            let ext = if block == 0 { [0x01, 4] } else { [0x02, block] };
            assert_eq!(&frame[8..10], &ext);
            let start = usize::from(block) * 64;
            assert_eq!(&frame[10..], &data[start..(start + 64).min(200)]);
            receive(&mut aps, &ack_frame(counter, block, 0xFF));
            block_on(aps.service_fragment_tx());
        }
        let done = aps
            .take_fragmented_tx_confirm()
            .expect("transaction finished");
        assert_eq!(done.status, ApsStatus::Success);
        assert_eq!(done.aps_counter, counter);
        assert!(!aps.fragmented_tx_active());
        assert!(!aps.has_pending_ack());
        assert!(!aps.awaits_unicast_ack_only());
    }

    /// Without any acknowledgement: block 0 with all its repeats, then the
    /// whole message as often, for a receiver with a larger window. Then
    /// NO_ACK, 12 s after the start.
    #[test]
    fn missing_acknowledgements_retry_then_fail_with_no_ack() {
        let mut aps = node();
        let data = payload();
        block_on(aps.apsde_data_request(&request(
            &data,
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(false, true),
        )))
        .unwrap();
        for blocks in [1, 1, 1, 4, 4, 4, 4] {
            advance(&mut aps, APS_ACK_WAIT_DURATION_US - 1);
            assert!(aps.age_ack_table().is_empty());
            advance(&mut aps, 1);
            // The runtime maintenance path (age_ack_table) emits the retry.
            let retransmissions = aps.age_ack_table();
            assert_eq!(retransmissions.len(), blocks);
            assert_eq!(retransmissions[0].dst_addr, PEER);
            assert_eq!(&retransmissions[0].frame[8..10], &[0x01, 4], "block 0");
        }
        advance(&mut aps, APS_ACK_WAIT_DURATION_US);
        assert!(aps.age_ack_table().is_empty());
        let done = aps
            .take_fragmented_tx_confirm()
            .expect("transaction failed");
        assert_eq!(done.status, ApsStatus::NoAck);
    }

    /// The receiver got another address in the middle of the message: its
    /// blocks are not for the next owner of the old one.
    #[test]
    fn blocks_are_not_repeated_to_the_next_owner_of_the_address() {
        for taken in [false, true] {
            let mut aps = node();
            let child = ShortAddress(0x3D7A);
            let nwk = aps.nwk_mut();
            assert!(nwk.restore_child([0x61; 8], child, true, true, false, 8));
            let data = payload();
            block_on(aps.apsde_data_request(&request(
                &data,
                ApsAddress::Short(child),
                ApsAddressMode::Short,
                options(false, true),
            )))
            .unwrap();
            let nwk = aps.nwk_mut();
            assert!(nwk.reassign_child_address(child, ShortAddress(0x5B00), [0x61; 8]));
            if taken {
                assert!(nwk.restore_child([0x62; 8], child, true, true, false, 8));
            }
            advance(&mut aps, APS_ACK_WAIT_DURATION_US);
            assert!(aps.age_ack_table().is_empty(), "{taken}");
            let done = aps.take_fragmented_tx_confirm().expect("it has ended");
            assert_eq!(done.status, ApsStatus::NoAck);
        }
    }

    /// A busy channel at the first block: the transaction stays, and the
    /// timer sends the block again.
    #[test]
    fn a_first_block_on_a_busy_channel_is_sent_with_the_retries() {
        let mut aps = node();
        aps.nwk_mut().mac_mut().set_busy_channel(1);
        block_on(aps.apsde_data_request(&request(
            &payload(),
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(false, true),
        )))
        .unwrap();
        assert!(aps.nwk().mac().tx_history().is_empty());
        assert!(aps.fragmented_tx_active());
        advance(&mut aps, APS_ACK_WAIT_DURATION_US);
        let retries = aps.age_ack_table();
        assert_eq!(retries.len(), 1);
        assert_eq!(&retries[0].frame[8..10], &[0x01, 4], "block 0");
    }

    // ── Sender and receiver, every frame and acknowledgement at risk ──

    /// Largest number of blocks in the model: more than a window of 8.
    const MODEL_BLOCK_SIZE: u8 = 28;

    /// What happens to the frames on air, one after the other. [`Self::next`]
    /// goes through every combination with at most `faults` faults.
    struct Fates {
        fates: std::vec::Vec<u8>,
        used: usize,
        /// The first ones are the same in every run.
        fixed: usize,
        faults: usize,
    }

    impl Fates {
        /// How many microseconds later the copies of the next frame arrive:
        /// at once, never, after the next acknowledgement timeout, or both.
        fn arrivals(&mut self) -> &'static [u32] {
            const LATE: u32 = APS_ACK_WAIT_DURATION_US + 20_000;
            if self.used == self.fates.len() {
                self.fates.push(0);
            }
            self.used += 1;
            [&[0][..], &[], &[LATE], &[0, LATE]][usize::from(self.fates[self.used - 1])]
        }

        fn next(&mut self) -> bool {
            self.fates.truncate(self.used);
            self.used = 0;
            while self.fates.len() > self.fixed
                && let Some(fate) = self.fates.pop()
            {
                let free = &self.fates[self.fixed..];
                let before = free.iter().filter(|fate| **fate != 0).count();
                if fate < 3 && before < self.faults {
                    self.fates.push(fate + 1);
                    return true;
                }
            }
            false
        }
    }

    enum Receiver {
        /// This stack.
        Current(std::boxed::Box<ApsLayer<MockMac>>),
        /// This stack up to NCP 0.1.14.
        Former(Former),
    }

    /// Window 8: silent to a block as long as later ones of its window are
    /// missing. A completed message is remembered for 3 s.
    #[derive(Default)]
    struct Former {
        total: u8,
        received: u16,
        start: u8,
        progress_us: u32,
        completed: Option<(u8, u32)>,
    }

    impl Former {
        fn receive(&mut self, now: u32, ext: &ApsExtendedHeader) -> (bool, Option<(u8, u8)>) {
            let (block, total) = if ext.fragmentation == FRAG_FIRST {
                (0, ext.block_number)
            } else {
                (ext.block_number, 0)
            };
            if let Some((start, at)) = self.completed
                && now.wrapping_sub(at) < 3_000_000
            {
                return (false, Some((start, 0xFF)));
            }
            if self.received == 0 || now.wrapping_sub(self.progress_us) >= 6_000_000 {
                *self = Self {
                    progress_us: now,
                    ..Self::default()
                };
            }
            self.total = self.total.max(total);
            let has = |received: u16, block: u8| received & (1 << block) != 0;
            let end = |start: u8, total: u8| (start + 8).min(if total == 0 { 16 } else { total });
            if block < self.start {
                return (false, None);
            }
            if block >= self.start + 8 {
                if self.total == 0
                    || !(self.start..self.start + 8).all(|block| has(self.received, block))
                {
                    return (false, None);
                }
                self.start += 8;
            }
            if !has(self.received, block) {
                self.received |= 1 << block;
                self.progress_us = now;
            }
            let bitfield = (0..8).fold(0, |bits, bit| {
                let block = self.start + bit;
                let set = (self.total != 0 && block >= self.total) || has(self.received, block);
                bits | u8::from(set) << bit
            });
            let complete =
                self.total != 0 && (0..self.total).all(|block| has(self.received, block));
            let answers =
                (block + 1..end(self.start, self.total)).all(|later| has(self.received, later));
            let start = self.start;
            if complete {
                *self = Self {
                    completed: Some((start, now)),
                    ..Self::default()
                };
            }
            (complete, (complete || answers).then_some((start, bitfield)))
        }
    }

    impl Receiver {
        /// Offer one block: whether it delivered the message, and the block
        /// number and bitfield of the acknowledgement.
        fn receive(&mut self, frame: &[u8], now: u32, message: &[u8]) -> (bool, Option<(u8, u8)>) {
            let aps = match self {
                Self::Former(former) => {
                    let (header, _) = ApsHeader::parse(frame).unwrap();
                    return former.receive(now, &header.extended_header.unwrap());
                }
                Self::Current(aps) => aps,
            };
            aps.age_dup_table();
            aps.pending_aps_ack = None;
            let mut buf = ApsFrameBuffer::new();
            let delivered = aps
                .process_incoming_aps_frame(
                    frame,
                    PEER,
                    LOCAL,
                    200,
                    IncomingNwkSecurity::new(true, Some(PEER_IEEE)),
                    &mut buf,
                )
                .map(|indication| assert_eq!(indication.payload, message))
                .is_some();
            aps.complete_data_persistence();
            let ack = aps.pending_aps_ack.take().and_then(|ack| ack.fragment);
            (delivered, ack.map(|ack| (ack.window_start, ack.bitfield)))
        }
    }

    struct Outcome {
        status: ApsStatus,
        deliveries: usize,
        /// Of the sender's transaction.
        time_us: u32,
        blocks_on_air: usize,
    }

    /// One message of `blocks` blocks. The receiver gets the late copies that
    /// are still under way at the end as well.
    fn exchange(
        tx: &mut ApsLayer<MockMac>,
        rx: &mut Receiver,
        blocks: u8,
        fates: &mut Fates,
    ) -> Outcome {
        const ON_AIR_US: u32 = 5_000;
        let mut message = [0u8; APS_MAX_FRAGMENTED_ASDU];
        let length = usize::from(blocks) * usize::from(MODEL_BLOCK_SIZE);
        for (index, octet) in message.iter_mut().enumerate() {
            *octet = index as u8;
        }
        let message = &message[..length];
        // Nothing of the last run counts any more.
        advance(tx, 20_000_000);
        if let Receiver::Current(aps) = rx {
            advance(aps, 20_000_000);
        }
        tx.nwk_mut().mac_mut().clear_tx_history();
        block_on(tx.apsde_data_request(&request(
            &[0; 200],
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(false, true),
        )))
        .unwrap();
        let session = tx.fragment_tx.as_mut().unwrap();
        session.payload[..length].copy_from_slice(message);
        session.len = length as u16;
        session.block_size = MODEL_BLOCK_SIZE;
        session.total = blocks;
        session.due = 1;
        session.waiting = false;
        let counter = session.confirm.aps_counter;

        enum Frame {
            Block(heapless::Vec<u8, 128>),
            Ack(ApsExtendedHeader),
        }
        let start = tx.nwk().mac().monotonic_micros();
        let mut now = 0;
        let mut air: std::vec::Vec<(u32, Frame)> = std::vec::Vec::new();
        let (mut deliveries, mut blocks_on_air) = (0, 0);
        let mut end = None;
        loop {
            let mut sent_at = now;
            while let Some((_, _, _, frame)) = tx.next_due_fragment() {
                blocks_on_air += 1;
                for late in fates.arrivals() {
                    air.push((sent_at + ON_AIR_US + late, Frame::Block(frame.clone())));
                }
                sent_at += 10_000;
            }
            if let Some(confirm) = tx.take_fragmented_tx_confirm() {
                if confirm.status == ApsStatus::Success {
                    assert_ne!(deliveries, 0, "{:?}: success, not assembled", fates.fates);
                }
                end = Some((confirm.status, now));
            }
            let first = (0..air.len()).min_by_key(|index| air[*index].0);
            let timeout = tx
                .fragment_tx
                .as_ref()
                .filter(|session| session.waiting)
                .map(|session| {
                    session.waiting_since_us.wrapping_sub(start) + APS_ACK_WAIT_DURATION_US
                });
            let event = first.map(|index| air[index].0);
            let next = match (event, timeout) {
                (Some(event), Some(timeout)) => event.min(timeout),
                (Some(event), None) => event,
                (None, Some(timeout)) => timeout,
                (None, None) => break,
            };
            advance(tx, next - now);
            if let Receiver::Current(aps) = rx {
                advance(aps, next - now);
            }
            now = next;
            assert!(now < 100_000_000, "{:?}: no end", fates.fates);
            if event != Some(next) {
                tx.poll_fragment_tx_timeout();
                continue;
            }
            match air.remove(first.unwrap()).1 {
                Frame::Block(frame) => {
                    let (delivered, ack) = rx.receive(&frame, start.wrapping_add(now), message);
                    deliveries += usize::from(delivered);
                    let Some((block_number, bitfield)) = ack else {
                        continue;
                    };
                    let (header, _) = ApsHeader::parse(&frame).unwrap();
                    for late in fates.arrivals() {
                        let ack = ApsExtendedHeader {
                            fragmentation: header.extended_header.unwrap().fragmentation,
                            block_number,
                            ack_bitfield: Some(bitfield),
                        };
                        air.push((now + ON_AIR_US + late, Frame::Ack(ack)));
                    }
                }
                Frame::Ack(ack) => {
                    tx.handle_fragment_ack(PEER, counter, &ack, false);
                }
            }
        }
        let (status, time_us) = end.unwrap();
        Outcome {
            status,
            deliveries,
            time_us,
            blocks_on_air,
        }
    }

    fn model_node() -> ApsLayer<MockMac> {
        let mut aps = node();
        aps.nwk_mut().nib_mut().outgoing_frame_counter_limit = u32::MAX;
        aps
    }

    /// Every way to lose, delay past a timeout or repeat up to `faults` of the
    /// frames of one message, blocks and acknowledgements alike, after the
    /// `fixed` fates of the first ones. Always: the sender claims success only
    /// for a message that has arrived ([`exchange`]), and it ends within
    /// `1 + apscMaxFrameRetries` waits per block. With `arrives`: it arrives,
    /// and exactly once.
    fn check_all(mut rx: Receiver, blocks: u8, fixed: &[u8], faults: usize, arrives: bool) {
        let mut tx = model_node();
        let mut fates = Fates {
            fates: fixed.to_vec(),
            used: 0,
            fixed: fixed.len(),
            faults,
        };
        let longest = u32::from(blocks) * 4 * APS_ACK_WAIT_DURATION_US;
        loop {
            let outcome = exchange(&mut tx, &mut rx, blocks, &mut fates);
            let used = &fates.fates[..fates.used];
            assert!(outcome.time_us <= longest, "{blocks}: {used:?}");
            if arrives {
                let result = (outcome.status, outcome.deliveries);
                assert_eq!(result, (ApsStatus::Success, 1), "{blocks}: {used:?}");
            }
            if !fates.next() {
                break;
            }
        }
    }

    #[test]
    fn a_message_survives_every_combination_of_faults() {
        for (blocks, faults) in [(2, 3), (3, 3), (8, 2), (9, 2)] {
            let rx = || Receiver::Current(std::boxed::Box::new(model_node()));
            check_all(rx(), blocks, &[], faults, true);
            // All repeats of block 0, or all their acknowledgements, are lost
            // before: the receiver is taken for one with a larger window. It
            // does not acknowledge a block again once it has the next one, so
            // more than 8 blocks may fail; no message has more than 6.
            check_all(rx(), blocks, &[1; 4], 2, blocks <= 8);
            check_all(rx(), blocks, &[0, 1, 0, 1, 0, 1, 0, 1], 2, blocks <= 8);
        }
        let mut fates = Fates {
            fates: std::vec::Vec::new(),
            used: 0,
            fixed: 0,
            faults: 0,
        };
        let mut rx = Receiver::Current(std::boxed::Box::new(model_node()));
        let outcome = exchange(&mut model_node(), &mut rx, 9, &mut fates);
        assert_eq!((outcome.blocks_on_air, fates.used), (9, 18));
        assert!(outcome.time_us < APS_ACK_WAIT_DURATION_US);
    }

    /// The former version forgets a message after 3 s, so with three faults it
    /// may take a repeat for a new one, or not answer it any more.
    #[test]
    fn a_message_to_the_former_version_survives_every_combination_of_faults() {
        for (blocks, faults, arrives) in [
            (2, 2, true),
            (2, 3, false),
            (3, 2, true),
            (3, 3, false),
            (8, 2, true),
            (9, 2, true),
        ] {
            let rx = Receiver::Former(Former::default());
            check_all(rx, blocks, &[], faults, arrives);
        }
    }

    /// Fragmentation is only for acknowledged unicast (R22 §2.2.8.4.5).
    #[test]
    fn group_broadcast_and_unacknowledged_requests_are_too_long() {
        let mut aps = node();
        let data = payload();
        for (dst, mode, ack) in [
            (ApsAddress::Group(0x1234), ApsAddressMode::Group, false),
            (
                ApsAddress::Short(ShortAddress(0xFFFD)),
                ApsAddressMode::Short,
                false,
            ),
            (ApsAddress::Short(PEER), ApsAddressMode::Short, false),
        ] {
            assert_eq!(
                block_on(aps.apsde_data_request(&request(&data, dst, mode, options(false, ack))))
                    .err(),
                Some(ApsStatus::AsduTooLong)
            );
        }
        let oversize = [0u8; APS_MAX_FRAGMENTED_ASDU + 1];
        assert_eq!(
            block_on(aps.apsde_data_request(&request(
                &oversize,
                ApsAddress::Short(PEER),
                ApsAddressMode::Short,
                options(false, true),
            )))
            .err(),
            Some(ApsStatus::AsduTooLong)
        );
        assert!(aps.nwk().mac().tx_history().is_empty());
    }

    /// A second transaction while one is in flight is refused.
    #[test]
    fn only_one_fragmented_transaction_at_a_time() {
        let mut aps = node();
        let data = payload();
        let req = request(
            &data,
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(false, true),
        );
        block_on(aps.apsde_data_request(&req)).unwrap();
        assert_eq!(
            block_on(aps.apsde_data_request(&req)).err(),
            Some(ApsStatus::TableFull)
        );
    }

    /// Every block of an APS-secured transaction is secured on its own with
    /// a fresh frame counter, and an unsecured ACK cannot complete it.
    #[test]
    fn secured_blocks_use_fresh_counters_and_need_a_secured_ack() {
        let mut aps = node();
        let key = [0x77; 16];
        aps.aib_mut().aps_trust_center_address = PEER_IEEE;
        aps.nwk_mut().update_neighbor_address(PEER, PEER_IEEE);
        aps.security_mut()
            .add_key(crate::security::ApsLinkKeyEntry::new(
                PEER_IEEE,
                key,
                crate::security::ApsKeyType::TrustCenterLinkKey,
                10,
                1000,
                0,
                false,
            ))
            .unwrap();
        let data = payload();
        let confirm = block_on(aps.apsde_data_request(&request(
            &data,
            ApsAddress::Short(PEER),
            ApsAddressMode::Short,
            options(true, true),
        )))
        .unwrap();
        // Block 0 four times, then all five blocks.
        for _ in 0..4 {
            advance(&mut aps, APS_ACK_WAIT_DURATION_US);
            block_on(aps.service_fragment_tx());
        }
        let frames = sent_aps_frames(&aps);
        assert_eq!(frames.len(), 9, "200 octets in 48-octet secured blocks");
        let mut counters = std::vec::Vec::new();
        for frame in &frames {
            let (header, header_len) = ApsHeader::parse(frame).unwrap();
            assert!(header.frame_control.security);
            let (sec, _) = crate::security::ApsSecurityHeader::parse(&frame[header_len..]).unwrap();
            counters.push(sec.frame_counter);
        }
        counters.dedup();
        assert_eq!(counters.len(), 9, "no frame counter is reused");

        receive(&mut aps, &ack_frame(confirm.aps_counter, 0, 0xFF));
        assert!(aps.fragmented_tx_active(), "unsecured ACK is ignored");
    }
}

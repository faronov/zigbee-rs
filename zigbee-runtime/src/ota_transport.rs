//! OTA session transport — the network bookkeeping every platform needs.
//!
//! [`OtaManager`] owns the OTA cluster state machine:
//! which query/block/upgrade-end command to send next, how to parse the OTA
//! image header, and when a download is complete. It has no notion of the
//! network: it only queues a [`PendingOtaFrame`](crate::ota::PendingOtaFrame)
//! and reports [`StackEvent`]s for the caller to act on.
//!
//! [`OtaSession`] is the transport glue that turns that into a running
//! upgrade:
//! * remembering which server (short address + endpoint) is driving the
//!   current transfer, so a second server cannot interleave into it;
//! * accepting only an Image Notify to start a transfer with a new server;
//! * sending the manager's queued request via APS and putting it back for
//!   the next call if the parent was unreachable (OTA requests carry their
//!   own file offset, so a resend is idempotent);
//! * tracking whether a verified image is waiting for the application to
//!   checkpoint state before calling [`OtaSession::activate`].
//!
//! This is deliberately *only* the part that was byte-for-byte identical
//! between the EFR32MG1 and ESP32-C6 example applications. What stays out
//! of this type, and remains in each composition root:
//! * image parsing/validation and query/block/upgrade sequencing — owned by
//!   [`OtaManager`];
//! * physical storage, version policy, and boot selection — owned by each
//!   platform's [`FirmwareWriter`];
//! * *when* to react to a status — fast-poll window extensions, console
//!   logging, and the checkpoint-before-activate ordering remain product
//!   policy, so callers own their concrete [`OtaManager`].

use crate::ZigbeeDevice;
use crate::event_loop::StackEvent;
use crate::firmware_writer::{FirmwareError, FirmwareWriter};
use crate::ota::OtaManager;
use crate::role::DeviceRole;
use zigbee_mac::MacDriver;
use zigbee_types::ShortAddress;
use zigbee_zcl::ClusterId;
use zigbee_zcl::clusters::ota::{CMD_IMAGE_BLOCK_REQUEST, CMD_IMAGE_NOTIFY, OtaState};
use zigbee_zcl::frame::ZclFrameType;

/// Result of handing a [`StackEvent`] to [`OtaSession::handle_event`].
#[derive(Debug)]
pub enum OtaEventOutcome {
    /// The event was not OTA Upgrade cluster traffic for this session.
    NotOta,
    /// The event *was* OTA Upgrade cluster traffic, but this session
    /// declined to act on it: the endpoint didn't match, another server is
    /// already mid-transfer, or only an Image Notify may start a transfer
    /// with an unknown server. The caller should still treat the traffic as
    /// handled — do not fall through to other command handling — but there
    /// is no status to react to.
    ///
    /// Kept distinct from [`Self::Consumed`] because the two example
    /// platforms react differently to declined traffic (one extends its
    /// fast-poll window on any recognised OTA traffic, the other only once
    /// a request actually reaches the manager); that policy stays in each
    /// composition root.
    Ignored,
    /// The event reached the OTA manager. Carries the resulting status, if
    /// any, so the caller can react to it — for example to extend a
    /// fast-poll window or log progress.
    Consumed(Option<StackEvent>),
}

/// Network session bookkeeping for one OTA client endpoint.
///
/// Generic over the firmware writer `F` so the same type drives each product's
/// concrete [`OtaManager`].
#[derive(Debug, Default)]
pub struct OtaSession {
    /// (short address, endpoint) of the server driving the current transfer.
    server: Option<(u16, u8)>,
    /// Set when the transfer failed and the manager has to be reset once its
    /// last frame has been flushed.
    cleanup_pending: bool,
    /// Set when a verified image is waiting for the application's checkpoint.
    activation_pending: bool,
    /// Server whose offer is waiting for [`Self::accept_offer`]
    /// (`auto_accept = false` only).
    offer_server: Option<(u16, u8)>,
    /// Monotonic time (us) of the last block request.
    last_block_us: Option<u32>,
}

impl OtaSession {
    /// Create a new, idle session.
    pub const fn new() -> Self {
        Self {
            server: None,
            cleanup_pending: false,
            activation_pending: false,
            offer_server: None,
            last_block_us: None,
        }
    }

    /// Send a client-initiated Query Next Image Request to `server`
    /// (short address, endpoint), for example on a periodic schedule.
    ///
    /// Returns `None` without sending anything while a transfer or an
    /// unanswered query is in flight, so a periodic query never interleaves
    /// into a running download. The server's response is then accepted by
    /// [`Self::handle_event`] exactly like one that follows an Image Notify.
    pub async fn query_next_image<M: MacDriver, R: DeviceRole, F: FirmwareWriter>(
        &mut self,
        device: &mut ZigbeeDevice<M, R>,
        manager: &mut OtaManager<F>,
        server: (u16, u8),
    ) -> Option<StackEvent> {
        if self.server.is_some() || self.activation_pending || Self::is_active(manager) {
            return None;
        }
        self.server = Some(server);
        self.offer_server = None;
        let status = manager.start_query();
        self.note_status(&status);
        self.send_pending(device, manager).await;
        if manager.state() == OtaState::Idle {
            self.server = None;
        }
        status
    }

    /// Whether an offer reported by [`StackEvent::OtaImageAvailable`] is
    /// waiting for [`Self::accept_offer`] or [`Self::decline_offer`].
    pub fn offer_pending<F: FirmwareWriter>(&self, manager: &OtaManager<F>) -> bool {
        self.offer_server.is_some() && manager.offered_image().is_some()
    }

    /// Accept the image the server offered (`auto_accept = false`).
    ///
    /// Re-queries the server that made the offer; the download starts only
    /// if it offers exactly the same image again (see
    /// [`OtaManager::accept_ota`]). Returns `None` when no offer is pending
    /// or another server has started a transfer meanwhile.
    pub async fn accept_offer<M: MacDriver, R: DeviceRole, F: FirmwareWriter>(
        &mut self,
        device: &mut ZigbeeDevice<M, R>,
        manager: &mut OtaManager<F>,
    ) -> Option<StackEvent> {
        let server = self.offer_server.take()?;
        if manager.offered_image().is_none() || self.server.is_some_and(|busy| busy != server) {
            return None;
        }
        self.server = Some(server);
        let status = manager.accept_ota();
        self.note_status(&status);
        self.send_pending(device, manager).await;
        if manager.state() == OtaState::Idle {
            self.server = None;
        }
        status
    }

    /// Discard a pending offer, for example because product policy (a low
    /// battery) does not allow a download now. Nothing is sent; the server
    /// may offer the image again on the next query. A suspended download of
    /// an earlier session stays staged (see [`OtaManager::end_session`]).
    pub fn decline_offer<F: FirmwareWriter>(&mut self, manager: &mut OtaManager<F>) {
        if self.offer_server.take().is_some() && !Self::is_active(manager) {
            manager.end_session();
        }
    }

    /// Whether a verified image is waiting for the application to persist
    /// state before calling [`Self::activate`].
    pub const fn activation_pending(&self) -> bool {
        self.activation_pending
    }

    /// Whether a transfer is in flight (drives fast polling).
    pub fn is_active<F: FirmwareWriter>(manager: &OtaManager<F>) -> bool {
        matches!(
            manager.state(),
            OtaState::QuerySent
                | OtaState::Downloading { .. }
                | OtaState::Verifying
                | OtaState::WaitingActivate
        )
    }

    /// Handle a stack event that may be OTA Upgrade cluster traffic.
    ///
    /// `endpoint` is the local endpoint hosting the OTA client cluster.
    /// Returns [`OtaEventOutcome::NotOta`] if `event` was not addressed to
    /// the OTA Upgrade cluster at all, so the caller can keep matching on it
    /// for its own purposes.
    pub async fn handle_event<M: MacDriver, R: DeviceRole, F: FirmwareWriter>(
        &mut self,
        device: &mut ZigbeeDevice<M, R>,
        manager: &mut OtaManager<F>,
        endpoint: u8,
        event: &StackEvent,
    ) -> OtaEventOutcome {
        let StackEvent::CommandReceived {
            src_addr,
            source_endpoint,
            endpoint: dst_endpoint,
            cluster_id,
            frame_type,
            command_id,
            seq_number,
            payload,
            ..
        } = event
        else {
            return OtaEventOutcome::NotOta;
        };
        if *cluster_id != ClusterId::OTA_UPGRADE.0 {
            return OtaEventOutcome::NotOta;
        }
        if *frame_type != ZclFrameType::ClusterSpecific {
            return OtaEventOutcome::Ignored;
        }
        if *dst_endpoint != endpoint {
            return OtaEventOutcome::Ignored;
        }

        let sender = (*src_addr, *source_endpoint);
        match self.server {
            // Another server must not interleave into a running transfer.
            Some(server) if server != sender => return OtaEventOutcome::Ignored,
            // Only an Image Notify may start a transfer with a new server.
            None if *command_id != CMD_IMAGE_NOTIFY.0 => return OtaEventOutcome::Ignored,
            None => self.server = Some(sender),
            Some(_) => {}
        }

        if *command_id == CMD_IMAGE_NOTIFY.0 {
            // QueryJitter (ZCL r8 §11.13.3.4): respond only when a random
            // value in 1..=100 does not exceed the notify's jitter. Without
            // entropy the notify is answered, as if selected.
            let mut random = [0u8; 1];
            if device.mac_mut().fill_random(&mut random).is_ok() {
                let random = (u16::from(random[0]) * 100 / 256) as u8 + 1;
                manager.cluster_mut().set_notify_random(random);
            }
            if manager.state() == OtaState::QuerySent {
                manager.retry_query_on_notify(payload.as_slice());
                self.send_pending(device, manager).await;
                return OtaEventOutcome::Consumed(None);
            }
        }
        let status = manager.handle_incoming_with_sequence(
            *command_id,
            payload.as_slice(),
            Some(*seq_number),
            None,
        );
        self.note_status(&status);
        if matches!(status, Some(StackEvent::OtaImageAvailable { .. }))
            && manager.offered_image().is_some()
        {
            self.offer_server = Some(sender);
        }
        self.send_pending(device, manager).await;
        if manager.state() == OtaState::Idle {
            self.server = None;
        }
        OtaEventOutcome::Consumed(status)
    }

    /// Advance timers and flush any queued request. Returns the resulting
    /// status, if any, so the caller can react to it the same way as for
    /// [`Self::handle_event`] (a delayed activation counting down, or the
    /// upgrade completing, can both happen between incoming frames).
    pub async fn service<M: MacDriver, R: DeviceRole, F: FirmwareWriter>(
        &mut self,
        device: &mut ZigbeeDevice<M, R>,
        manager: &mut OtaManager<F>,
        elapsed_secs: u16,
    ) -> Option<StackEvent> {
        let status = manager.tick(elapsed_secs);
        self.note_status(&status);
        self.send_pending(device, manager).await;
        status
    }

    /// Activate a verified image after the application has persisted any
    /// state that must survive the reset into the staged image.
    pub fn activate<F: FirmwareWriter>(
        &mut self,
        manager: &mut OtaManager<F>,
    ) -> Result<(), FirmwareError> {
        self.activation_pending = false;
        let result = manager.activate();
        if result.is_err() {
            self.cleanup_pending = true;
        }
        result
    }

    /// Track the bookkeeping-relevant status: an aborted transfer needs
    /// cleanup once its last frame is flushed, and a verified image needs
    /// the application to checkpoint before activating.
    fn note_status(&mut self, status: &Option<StackEvent>) {
        match status {
            Some(StackEvent::OtaFailed) => self.cleanup_pending = true,
            Some(StackEvent::OtaComplete) => self.activation_pending = true,
            _ => {}
        }
    }

    async fn send_pending<M: MacDriver, R: DeviceRole, F: FirmwareWriter>(
        &mut self,
        device: &mut ZigbeeDevice<M, R>,
        manager: &mut OtaManager<F>,
    ) {
        let pending = manager.take_pending_frame();
        if let Some(frame) = pending {
            let Some((server, server_endpoint)) = self.server else {
                manager.end_session();
                self.cleanup_pending = false;
                return;
            };
            // A server that set a MinimumBlockPeriod gets its block requests
            // no closer than that: the next service call tries again.
            let block_request = frame.zcl_data.get(2) == Some(&CMD_IMAGE_BLOCK_REQUEST.0);
            let now = device.mac().monotonic_micros();
            let period_us = u32::from(manager.cluster().minimum_block_period_ms()) * 1_000;
            if block_request
                && self
                    .last_block_us
                    .is_some_and(|last| now.wrapping_sub(last) < period_us)
            {
                manager.requeue_pending_frame(frame);
                return;
            }
            if device
                .send_zcl_frame(
                    ShortAddress(server),
                    server_endpoint,
                    frame.endpoint,
                    frame.cluster_id,
                    frame.zcl_data.as_slice(),
                )
                .await
                .is_err()
            {
                // Requeue for the next call; the request carries its own
                // offset, so resending it cannot corrupt the download. The
                // manager's response timeout bounds the retries. Nothing
                // bounds them for the notice that the transfer failed: it is
                // sent once, and the session ends below either way.
                if !self.cleanup_pending {
                    if !manager.requeue_pending_frame(frame) {
                        manager.end_session();
                        self.server = None;
                    }
                    return;
                }
            } else if block_request {
                self.last_block_us = Some(now);
            }
        }
        if self.cleanup_pending {
            manager.end_session();
            self.server = None;
            self.cleanup_pending = false;
            self.activation_pending = false;
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::firmware_writer::MockFirmwareWriter;
    use crate::ota::OtaConfig;
    use crate::security_store::{
        PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
    };
    use core::future::Future;
    use core::task::{Context, Poll, Waker};
    use std::sync::Arc;
    use std::task::Wake;
    use zigbee_mac::PlatformServices;
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;
    use zigbee_zcl::clusters::ota::{
        CMD_IMAGE_BLOCK_RESPONSE, CMD_IMAGE_NOTIFY, CMD_QUERY_NEXT_IMAGE_RESPONSE,
        CMD_UPGRADE_END_RESPONSE,
    };

    pub(crate) const ENDPOINT: u8 = 1;
    pub(crate) const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const SERVER_A: (u16, u8) = (0x1111, 1);
    const SERVER_B: (u16, u8) = (0x2222, 1);

    struct NoopWake;
    impl Wake for NoopWake {
        fn wake(self: Arc<Self>) {}
    }

    pub(crate) fn block_on<F: Future>(future: F) -> F::Output {
        let waker = Waker::from(Arc::new(NoopWake));
        let mut context = Context::from_waker(&waker);
        let mut future = core::pin::pin!(future);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
            std::thread::yield_now();
        }
    }

    /// A joined end device with a MockMac, ready to send unicast ZCL frames
    /// to its parent — set up the same way as the runtime's own
    /// commissioning tests, by restoring a fabricated commissioned state
    /// instead of driving a real join handshake.
    fn joined_device() -> ZigbeeDevice<MockMac> {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut store = commissioned_store();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(device.is_joined(), "test harness device must be joined");
        device
    }

    pub(crate) fn commissioned_store() -> RamSecurityStateStore {
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [1; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 1;
        state.parent_address = 0x0000;
        state.network_key = [2; 16];
        state.global_counter_limit = 0x400;
        state.tclk_present = true;
        state.trust_center_address = [3; 8];
        state.trust_center_link_key = [4; 16];
        state.tclk_counter_limit = 0x400;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        store
    }

    pub(crate) fn manager(endpoint: u8) -> OtaManager<MockFirmwareWriter> {
        OtaManager::new(
            MockFirmwareWriter::new(4096),
            OtaConfig {
                manufacturer_code: 0x1234,
                image_type: 0x0001,
                current_version: 1,
                endpoint,
                block_size: 48,
                auto_accept: true,
                hardware_version: None,
            },
        )
    }

    pub(crate) fn command_event(
        server: (u16, u8),
        endpoint: u8,
        cluster_id: u16,
        command_id: u8,
        payload: &[u8],
    ) -> StackEvent {
        let mut buf = heapless::Vec::new();
        for &b in payload {
            let _ = buf.push(b);
        }
        StackEvent::CommandReceived {
            src_addr: server.0,
            source_endpoint: server.1,
            endpoint,
            cluster_id,
            frame_type: ZclFrameType::ClusterSpecific,
            command_id,
            seq_number: 0,
            payload: buf,
        }
    }

    pub(crate) fn image_notify(server: (u16, u8), endpoint: u8) -> StackEvent {
        // Payload type 0 (jitter only) always matches this device.
        command_event(
            server,
            endpoint,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_NOTIFY.0,
            &[],
        )
    }

    /// Build a minimal valid OTA file: 56B header + 6B UpgradeImage
    /// sub-element header + 2B firmware payload (64B total). The header's
    /// total image size matches the file length, as the OTA manager now
    /// rejects images whose header disagrees with the advertised size or
    /// that carry an empty UpgradeImage element.
    pub(crate) fn build_ota_file(mfg: u16, img_type: u16, version: u32) -> heapless::Vec<u8, 64> {
        let mut file = heapless::Vec::<u8, 64>::new();
        let push_bytes = |bytes: &[u8], file: &mut heapless::Vec<u8, 64>| {
            for &b in bytes {
                let _ = file.push(b);
            }
        };
        push_bytes(&0x0BEEF11Eu32.to_le_bytes(), &mut file); // magic
        push_bytes(&0x0100u16.to_le_bytes(), &mut file); // header version
        push_bytes(&56u16.to_le_bytes(), &mut file); // header length
        push_bytes(&0u16.to_le_bytes(), &mut file); // field control
        push_bytes(&mfg.to_le_bytes(), &mut file);
        push_bytes(&img_type.to_le_bytes(), &mut file);
        push_bytes(&version.to_le_bytes(), &mut file);
        push_bytes(&0x0002u16.to_le_bytes(), &mut file); // stack version
        for _ in 0..32 {
            let _ = file.push(0);
        } // header string
        push_bytes(&64u32.to_le_bytes(), &mut file); // total image size == file length
        push_bytes(&0x0000u16.to_le_bytes(), &mut file); // sub-element tag: UpgradeImage
        push_bytes(&2u32.to_le_bytes(), &mut file); // sub-element length: 2 bytes of firmware
        push_bytes(&[0xA5, 0x5A], &mut file); // firmware payload
        file
    }

    #[test]
    fn non_ota_events_are_not_consumed() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);

        let joined = StackEvent::Joined {
            short_address: 0x5678,
            channel: 15,
            pan_id: 0x1234,
        };
        assert!(matches!(
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &joined)),
            OtaEventOutcome::NotOta
        ));

        let other_cluster = command_event(SERVER_A, ENDPOINT, ClusterId::BASIC.0, 0x00, &[]);
        assert!(matches!(
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &other_cluster)),
            OtaEventOutcome::NotOta
        ));
        assert_eq!(
            mgr.state(),
            OtaState::Idle,
            "unrelated traffic must not touch the manager"
        );
    }

    #[test]
    fn ota_foundation_command_is_not_treated_as_image_notify() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let sent_before = device.mac_mut().tx_history().len();
        let mut event = command_event(
            SERVER_A,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_NOTIFY.0,
            &[0x02, 0x00],
        );
        let StackEvent::CommandReceived { frame_type, .. } = &mut event else {
            unreachable!();
        };
        *frame_type = ZclFrameType::Global;

        let outcome = block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));

        assert!(matches!(outcome, OtaEventOutcome::Ignored));
        assert_eq!(mgr.state(), OtaState::Idle);
        assert_eq!(device.mac_mut().tx_history().len(), sent_before);
    }

    #[test]
    fn traffic_for_a_different_endpoint_is_ignored() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let sent_before = device.mac_mut().tx_history().len();

        let event = image_notify(SERVER_A, ENDPOINT + 1);
        let outcome = block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        assert!(matches!(outcome, OtaEventOutcome::Ignored));
        assert_eq!(mgr.state(), OtaState::Idle);
        assert_eq!(device.mac_mut().tx_history().len(), sent_before);
    }

    #[test]
    fn image_notify_starts_a_query_and_records_the_server() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let sent_before = device.mac_mut().tx_history().len();

        let event = image_notify(SERVER_A, ENDPOINT);
        let outcome = block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        assert!(matches!(outcome, OtaEventOutcome::Consumed(None)));
        assert_eq!(mgr.state(), OtaState::QuerySent);
        assert!(OtaSession::is_active(&mgr));
        assert_eq!(
            device.mac_mut().tx_history().len(),
            sent_before + 1,
            "the query request must have been sent over the air"
        );
    }

    #[test]
    fn a_new_notify_retries_an_unanswered_query_once_without_extending_it() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let event = image_notify(SERVER_A, ENDPOINT);
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        let before = device.mac_mut().tx_history().len();
        block_on(session.service(&mut device, &mut mgr, 100));
        let invalid = command_event(
            SERVER_A,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_NOTIFY.0,
            &[0, 0],
        );
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &invalid));
        assert_eq!(device.mac_mut().tx_history().len(), before);
        for _ in 0..2 {
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        }
        assert_eq!(device.mac_mut().tx_history().len(), before + 1);
        assert!(matches!(
            block_on(session.service(&mut device, &mut mgr, 20)),
            Some(StackEvent::OtaFailed)
        ));
        assert_eq!(mgr.state(), OtaState::Idle);
    }

    /// A broadcast Image Notify with QueryJitter 1 is answered by about one
    /// client in a hundred (ZCL r8 §11.13.3.4): the session draws the
    /// client's random value from the platform RNG.
    #[test]
    fn image_notify_query_jitter_uses_the_platform_rng() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        // Payload type 0 with QueryJitter 1.
        let notify = command_event(
            SERVER_A,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_NOTIFY.0,
            &[0x00, 0x01],
        );
        let mut answered = 0;
        for _ in 0..20 {
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &notify));
            if mgr.state() == OtaState::QuerySent {
                answered += 1;
                mgr.abort();
            }
        }
        assert!(
            answered <= 1,
            "QueryJitter 1 answered {answered} of 20 notifies"
        );

        // QueryJitter 100 selects every client.
        let notify = command_event(
            SERVER_A,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_NOTIFY.0,
            &[0x00, 100],
        );
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &notify));
        assert_eq!(mgr.state(), OtaState::QuerySent);
    }

    #[test]
    fn a_second_server_cannot_interleave_into_a_running_transfer() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);

        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_A, ENDPOINT),
        ));
        let sent_before = device.mac_mut().tx_history().len();

        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_B, ENDPOINT),
        ));
        assert!(matches!(outcome, OtaEventOutcome::Ignored));
        assert_eq!(
            device.mac_mut().tx_history().len(),
            sent_before,
            "traffic from a second server must not be forwarded to the manager"
        );
        assert_eq!(mgr.state(), OtaState::QuerySent);
    }

    fn manual_manager(endpoint: u8) -> OtaManager<MockFirmwareWriter> {
        OtaManager::new(
            MockFirmwareWriter::new(4096),
            OtaConfig {
                manufacturer_code: 0x1234,
                image_type: 0x0001,
                current_version: 1,
                endpoint,
                block_size: 48,
                auto_accept: false,
                hardware_version: None,
            },
        )
    }

    fn query_response(server: (u16, u8), version: u32, size: u32) -> StackEvent {
        command_event(
            server,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
            &query_response_bytes(version, size),
        )
    }

    #[test]
    fn client_initiated_query_accepts_the_servers_response() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let sent_before = device.mac_mut().tx_history().len();

        let status = block_on(session.query_next_image(&mut device, &mut mgr, SERVER_A));
        assert!(status.is_none());
        assert_eq!(mgr.state(), OtaState::QuerySent);
        assert_eq!(device.mac_mut().tx_history().len(), sent_before + 1);

        // A second periodic query while one is outstanding sends nothing.
        assert!(block_on(session.query_next_image(&mut device, &mut mgr, SERVER_A)).is_none());
        assert_eq!(device.mac_mut().tx_history().len(), sent_before + 1);

        // Only the queried server's response is accepted.
        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_B, 2, 64),
        ));
        assert!(matches!(outcome, OtaEventOutcome::Ignored));
        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_A, 2, 64),
        ));
        assert!(matches!(
            outcome,
            OtaEventOutcome::Consumed(Some(StackEvent::OtaImageAvailable { version: 2, .. }))
        ));
        assert!(matches!(mgr.state(), OtaState::Downloading { .. }));
    }

    #[test]
    fn offers_wait_for_acceptance_and_can_be_declined() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manual_manager(ENDPOINT);

        block_on(session.query_next_image(&mut device, &mut mgr, SERVER_A));
        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_A, 2, 64),
        ));
        assert!(matches!(
            outcome,
            OtaEventOutcome::Consumed(Some(StackEvent::OtaImageAvailable { version: 2, .. }))
        ));
        assert_eq!(mgr.state(), OtaState::Idle);
        assert!(session.offer_pending(&mgr));

        session.decline_offer(&mut mgr);
        assert!(!session.offer_pending(&mgr));
        assert!(mgr.offered_image().is_none());
        let sent_before = device.mac_mut().tx_history().len();
        assert!(block_on(session.accept_offer(&mut device, &mut mgr)).is_none());
        assert_eq!(device.mac_mut().tx_history().len(), sent_before);
    }

    #[test]
    fn accepted_offer_requeries_the_offering_server_and_downloads() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manual_manager(ENDPOINT);

        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_A, ENDPOINT),
        ));
        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_A, 2, 64),
        ));
        assert!(session.offer_pending(&mgr));

        let sent_before = device.mac_mut().tx_history().len();
        assert!(block_on(session.accept_offer(&mut device, &mut mgr)).is_none());
        assert_eq!(mgr.state(), OtaState::QuerySent);
        assert_eq!(device.mac_mut().tx_history().len(), sent_before + 1);

        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_A, 2, 64),
        ));
        assert!(matches!(outcome, OtaEventOutcome::Consumed(None)));
        assert!(matches!(mgr.state(), OtaState::Downloading { .. }));
        assert!(!session.offer_pending(&mgr));
    }

    /// Build a Query Next Image Response advertising `total_size` bytes at
    /// `version`, ready to hand to [`command_event`].
    pub(crate) fn query_response_bytes(version: u32, total_size: u32) -> [u8; 13] {
        let mut resp = [0u8; 13];
        resp[0] = 0x00; // success
        resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
        resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
        resp[5..9].copy_from_slice(&version.to_le_bytes());
        resp[9..13].copy_from_slice(&total_size.to_le_bytes());
        resp
    }

    /// Build one Image Block Response carrying `chunk` at `offset`.
    ///
    /// `chunk` must be small enough that the 14-byte response header plus
    /// the chunk fits in the 64-byte [`StackEvent::CommandReceived`] payload
    /// — exactly the limit real hardware runs into, which is why an OTA
    /// image header (56B) plus its sub-element header (6B) is always
    /// delivered across at least two block responses in practice.
    pub(crate) fn block_response_event(
        server: (u16, u8),
        endpoint: u8,
        version: u32,
        offset: u32,
        chunk: &[u8],
    ) -> StackEvent {
        assert!(
            14 + chunk.len() <= 64,
            "chunk too large for a StackEvent payload"
        );
        let mut payload = [0u8; 64];
        payload[0] = 0x00; // success
        payload[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
        payload[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
        payload[5..9].copy_from_slice(&version.to_le_bytes());
        payload[9..13].copy_from_slice(&offset.to_le_bytes());
        payload[13] = chunk.len() as u8;
        payload[14..14 + chunk.len()].copy_from_slice(chunk);
        command_event(
            server,
            endpoint,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_BLOCK_RESPONSE.0,
            &payload[..14 + chunk.len()],
        )
    }

    /// Feed `ota_file` to `mgr` through `session` as a real server would:
    /// one image notify, a query response, then as many block responses as
    /// the 64-byte transport cap requires (mirroring block_size=48 in the
    /// product profiles). Returns once the transfer reaches `WaitingActivate`
    /// or fails.
    fn drive_download(
        session: &mut OtaSession,
        device: &mut ZigbeeDevice<MockMac>,
        mgr: &mut OtaManager<MockFirmwareWriter>,
        server: (u16, u8),
        ota_file: &[u8],
        version: u32,
    ) -> Option<StackEvent> {
        let total = ota_file.len() as u32;
        block_on(session.handle_event(device, mgr, ENDPOINT, &image_notify(server, ENDPOINT)));
        let outcome = block_on(session.handle_event(
            device,
            mgr,
            ENDPOINT,
            &command_event(
                server,
                ENDPOINT,
                ClusterId::OTA_UPGRADE.0,
                CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
                &query_response_bytes(version, total),
            ),
        ));
        assert!(
            matches!(
                outcome,
                OtaEventOutcome::Consumed(Some(StackEvent::OtaImageAvailable { .. }))
            ),
            "query response must start the download: {outcome:?}"
        );

        let mut offset = 0u32;
        const CHUNK: usize = 48;
        let mut last_status = None;
        while offset < total {
            let end = ((offset as usize) + CHUNK).min(ota_file.len());
            let chunk = &ota_file[offset as usize..end];
            let event = block_response_event(server, ENDPOINT, version, offset, chunk);
            let final_block = end == ota_file.len();
            let sent_before = device.mac_mut().tx_history().len();
            let outcome = block_on(session.handle_event(device, mgr, ENDPOINT, &event));
            let OtaEventOutcome::Consumed(status) = outcome else {
                panic!("block response must be consumed as OTA traffic");
            };
            if final_block && matches!(status, Some(StackEvent::OtaProgress { .. })) {
                assert_eq!(
                    device.mac_mut().tx_history().len(),
                    sent_before + 1,
                    "final block must send Upgrade End Request without a service tick"
                );
                assert_eq!(mgr.state(), OtaState::WaitingActivate);
            }
            last_status = status;
            offset = end as u32;
        }
        last_status
    }

    #[test]
    fn full_download_completes_and_defers_activation() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);

        let ota_file = build_ota_file(0x1234, 0x0001, 2);
        let last_status =
            drive_download(&mut session, &mut device, &mut mgr, SERVER_A, &ota_file, 2);
        assert!(
            matches!(last_status, Some(StackEvent::OtaProgress { .. })),
            "last status before the end request must be progress: {last_status:?}"
        );

        let mut end_resp = [0u8; 16];
        end_resp[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
        end_resp[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
        end_resp[4..8].copy_from_slice(&2u32.to_le_bytes());
        end_resp[8..12].copy_from_slice(&1000u32.to_le_bytes()); // current time
        end_resp[12..16].copy_from_slice(&0u32.to_le_bytes()); // upgrade now
        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &command_event(
                SERVER_A,
                ENDPOINT,
                ClusterId::OTA_UPGRADE.0,
                CMD_UPGRADE_END_RESPONSE.0,
                &end_resp,
            ),
        ));
        assert!(matches!(
            outcome,
            OtaEventOutcome::Consumed(Some(StackEvent::OtaComplete))
        ));
        assert!(
            session.activation_pending(),
            "activation must wait for the application to checkpoint state first"
        );

        // The application checkpoints here, then activates.
        assert!(session.activate(&mut mgr).is_ok());
        assert!(!session.activation_pending());
        assert!(mgr.writer().is_activated());
    }

    #[test]
    fn a_failed_transfer_is_cleaned_up_and_the_session_resets() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);

        // A file for a different manufacturer triggers a header validation
        // failure once enough of the header has been buffered.
        let ota_file = build_ota_file(0x9999, 0x0001, 2);
        let last_status =
            drive_download(&mut session, &mut device, &mut mgr, SERVER_A, &ota_file, 2);
        assert!(
            matches!(last_status, Some(StackEvent::OtaFailed)),
            "manufacturer mismatch must fail the transfer: {last_status:?}"
        );
        assert_eq!(
            mgr.state(),
            OtaState::Idle,
            "the session must flush the failure end request and abort back to idle"
        );

        // The session must accept a brand new server after the reset.
        let outcome = block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_B, ENDPOINT),
        ));
        assert!(matches!(outcome, OtaEventOutcome::Consumed(None)));
        assert_eq!(mgr.state(), OtaState::QuerySent);
    }

    /// The notice that a transfer failed is sent once: a server that cannot
    /// be reached any more does not keep the session, and another server may
    /// start one.
    #[test]
    fn a_failure_notice_that_cannot_be_sent_does_not_hold_the_session() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        // A file of another manufacturer fails once its header is complete.
        let ota_file = build_ota_file(0x9999, 0x0001, 2);
        for event in [
            image_notify(SERVER_A, ENDPOINT),
            query_response(SERVER_A, 2, ota_file.len() as u32),
            block_response_event(SERVER_A, ENDPOINT, 2, 0, &ota_file[..48]),
        ] {
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        }
        device.mac_mut().set_tx_failures(u32::MAX);
        let last = block_response_event(SERVER_A, ENDPOINT, 2, 48, &ota_file[48..]);
        let outcome = block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &last));
        assert!(matches!(
            outcome,
            OtaEventOutcome::Consumed(Some(StackEvent::OtaFailed))
        ));
        assert_eq!(mgr.state(), OtaState::Idle);

        device.mac_mut().set_tx_failures(0);
        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_B, ENDPOINT),
        ));
        assert_eq!(mgr.state(), OtaState::QuerySent);
    }

    /// A server that sets a MinimumBlockPeriod gets its block requests no
    /// closer than that, after WAIT_FOR_DATA and after every block.
    #[test]
    fn block_requests_keep_the_minimum_block_period() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manager(ENDPOINT);
        let ota_file = build_ota_file(0x1234, 0x0001, 2);
        for event in [
            image_notify(SERVER_A, ENDPOINT),
            query_response(SERVER_A, 2, ota_file.len() as u32),
        ] {
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
        }
        // Status WAIT_FOR_DATA, no wait, 1000 ms between requests.
        let mut wait = [0u8; 11];
        wait[0] = 0x97;
        wait[9..].copy_from_slice(&1_000u16.to_le_bytes());
        let mut wait = command_event(
            SERVER_A,
            ENDPOINT,
            ClusterId::OTA_UPGRADE.0,
            CMD_IMAGE_BLOCK_RESPONSE.0,
            &wait,
        );
        // It answers the first block request, the second one after the query.
        if let StackEvent::CommandReceived { seq_number, .. } = &mut wait {
            *seq_number = 1;
        }
        let block = block_response_event(SERVER_A, ENDPOINT, 2, 0, &ota_file[..48]);
        for event in [wait, block] {
            device.mac_mut().clear_tx_history();
            block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &event));
            for quarter in 1..=4 {
                assert!(device.mac().tx_history().is_empty(), "quarter {quarter}");
                block_on(device.mac_mut().delay_micros(250_000));
                block_on(session.service(&mut device, &mut mgr, u16::from(quarter == 4)));
            }
            assert_eq!(device.mac().tx_history().len(), 1);
        }
    }

    /// Offer, accept and start downloading `ota_file` from `server`.
    fn accept_and_start(
        session: &mut OtaSession,
        device: &mut ZigbeeDevice<MockMac>,
        mgr: &mut OtaManager<MockFirmwareWriter>,
        server: (u16, u8),
        total: u32,
    ) {
        block_on(session.handle_event(device, mgr, ENDPOINT, &image_notify(server, ENDPOINT)));
        let offer = query_response(server, 2, total);
        block_on(session.handle_event(device, mgr, ENDPOINT, &offer));
        assert!(session.offer_pending(mgr));
        block_on(session.accept_offer(device, mgr));
        block_on(session.handle_event(device, mgr, ENDPOINT, &offer));
    }

    /// The HIL failure: the server stops answering mid-download. The session
    /// must end (so a new Image Notify is accepted) while the manager keeps
    /// the staged prefix, and the next session for the same image continues
    /// where the previous one stopped.
    #[test]
    fn a_stalled_server_suspends_and_the_next_session_resumes() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manual_manager(ENDPOINT);
        let ota_file = build_ota_file(0x1234, 0x0001, 2);
        let total = ota_file.len() as u32;

        accept_and_start(&mut session, &mut device, &mut mgr, SERVER_A, total);
        assert!(matches!(
            mgr.state(),
            OtaState::Downloading { offset: 0, .. }
        ));
        let first = block_response_event(SERVER_A, ENDPOINT, 2, 0, &ota_file[..48]);
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &first));
        assert!(matches!(
            mgr.state(),
            OtaState::Downloading { offset: 48, .. }
        ));

        let mut status = None;
        let mut retries = 0;
        for _ in 0..120 {
            device.mac_mut().clear_tx_history();
            status = block_on(session.service(&mut device, &mut mgr, 1));
            retries += device.mac_mut().tx_history().len();
            if status.is_some() {
                break;
            }
        }
        assert!(matches!(status, Some(StackEvent::OtaFailed)));
        assert_eq!(
            retries, 25,
            "block request must be retried until the response timeout"
        );
        assert_eq!(mgr.state(), OtaState::Idle);
        assert!(
            !OtaSession::is_active(&mgr),
            "suspension returns to slow poll"
        );
        assert_eq!(mgr.suspended_download().map(|(_, offset)| offset), Some(48));

        // The server starts a new attempt for the same image.
        accept_and_start(&mut session, &mut device, &mut mgr, SERVER_A, total);
        assert!(matches!(
            mgr.state(),
            OtaState::Downloading { offset: 48, .. }
        ));
        let rest = block_response_event(SERVER_A, ENDPOINT, 2, 48, &ota_file[48..]);
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &rest));
        assert_eq!(mgr.state(), OtaState::WaitingActivate);
        assert_eq!(mgr.writer().data(), &[0xA5, 0x5A]);
    }

    /// Declining an offer for battery policy is not corruption: a suspended
    /// download stays staged.
    #[test]
    fn declining_an_offer_keeps_a_suspended_download() {
        let mut session = OtaSession::new();
        let mut device = joined_device();
        let mut mgr = manual_manager(ENDPOINT);
        let ota_file = build_ota_file(0x1234, 0x0001, 2);
        let total = ota_file.len() as u32;

        accept_and_start(&mut session, &mut device, &mut mgr, SERVER_A, total);
        let first = block_response_event(SERVER_A, ENDPOINT, 2, 0, &ota_file[..48]);
        block_on(session.handle_event(&mut device, &mut mgr, ENDPOINT, &first));
        while block_on(session.service(&mut device, &mut mgr, 10)).is_none() {}
        assert!(mgr.is_suspended());

        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &image_notify(SERVER_A, ENDPOINT),
        ));
        block_on(session.handle_event(
            &mut device,
            &mut mgr,
            ENDPOINT,
            &query_response(SERVER_A, 2, total),
        ));
        assert!(session.offer_pending(&mgr));
        session.decline_offer(&mut mgr);
        assert!(mgr.is_suspended());
        assert_eq!(mgr.suspended_download().map(|(_, offset)| offset), Some(48));
    }
}

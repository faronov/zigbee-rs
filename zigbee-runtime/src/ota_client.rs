//! Reusable Zigbee OTA client for products that stage images for a
//! bootloader through a [`FirmwareWriter`] (feature `ota`), for every device
//! role.
//!
//! [`ImageOtaClient`] queries the OTA server on a [`QuerySchedule`] while
//! joined, answers Image Notify, accepts an offer only when the product's
//! channel can install images, downloads through the
//! [`OtaSession`]/[`OtaManager`](crate::ota::OtaManager) of a [`WithOta`]
//! profile, activates the verified image and then resets into the
//! bootloader. [`ImageOtaClient::confirm_image`] confirms an installed image
//! on trial through the writer (the trial log of a zigbee-rs loader).
//!
//! The application owns *when*: it gives the client every stack event and
//! the elapsed time while joined, checkpoints the security state before
//! [`ImageOtaClient::activate`], and decides what proves an image on trial.
//! Nothing here knows about sleep: a sleepy application reads
//! [`ImageOtaClient::is_active`] for its fast poll. The product owns the
//! identity, the writer and its flash view, the reset function and whether
//! the installed loader can take images.

use zigbee_mac::MacDriver;
use zigbee_zcl::clusters::ota::CMD_IMAGE_NOTIFY;

use crate::event_loop::{StackEvent, is_ota_event};
use crate::firmware_writer::{FirmwareError, FirmwareWriter};
use crate::node::ZigbeeNode;
use crate::ota_transport::{OtaEventOutcome, OtaSession};
use crate::profile::{ApplicationProfile, WithOta};
use crate::role::DeviceRole;
use crate::security_store::SecurityStateStore;

/// Product-selected client timing and server.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaClientPolicy {
    /// Endpoint of the OTA Upgrade client cluster.
    pub endpoint: u8,
    /// `(short address, endpoint)` of the OTA server.
    pub server: (u16, u8),
    /// Joined seconds before the first Query Next Image.
    pub first_query_delay_secs: u32,
    /// Joined seconds between later queries.
    pub query_interval_secs: u32,
}

impl OtaClientPolicy {
    /// The coordinator's endpoint 1 (Zigbee2MQTT, ZHA), first query five
    /// minutes after joining, then daily.
    pub const fn coordinator(endpoint: u8) -> Self {
        Self {
            endpoint,
            server: (0x0000, 1),
            first_query_delay_secs: 300,
            query_interval_secs: 24 * 60 * 60,
        }
    }
}

/// Client-initiated Query Next Image schedule, in joined seconds (the
/// application only services OTA while joined).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QuerySchedule {
    remaining_secs: u32,
    interval_secs: u32,
}

impl QuerySchedule {
    pub const fn new(policy: &OtaClientPolicy) -> Self {
        Self {
            remaining_secs: policy.first_query_delay_secs,
            interval_secs: policy.query_interval_secs,
        }
    }

    /// Advance by `elapsed_secs`; `true` when a query is due, which restarts
    /// the interval.
    pub fn advance(&mut self, elapsed_secs: u16) -> bool {
        self.remaining_secs = self.remaining_secs.saturating_sub(u32::from(elapsed_secs));
        if self.remaining_secs == 0 {
            self.remaining_secs = self.interval_secs.max(1);
            true
        } else {
            false
        }
    }

    pub const fn remaining_secs(&self) -> u32 {
        self.remaining_secs
    }

    /// Put the next query off by `secs`.
    pub fn delay(&mut self, secs: u32) {
        self.remaining_secs = self.remaining_secs.saturating_add(secs);
    }
}

/// Result of one [`ImageOtaClient::handle_event`] or
/// [`ImageOtaClient::service`] call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaClientOutcome {
    /// The call produced OTA traffic or a status change.
    pub progressed: bool,
    /// The event was the server's answer to a request of this device: both
    /// have heard each other.
    pub answered: bool,
    /// A verified image waits for the application: checkpoint the security
    /// state, then call [`ImageOtaClient::activate`].
    pub activation_pending: bool,
}

/// OTA client over any [`WithOta`] profile: periodic queries, Image Notify,
/// the channel policy, activation and reset, and confirmation of an image on
/// trial.
pub struct ImageOtaClient {
    session: OtaSession,
    policy: OtaClientPolicy,
    schedule: QuerySchedule,
    /// Whether something installs staged images (for a zigbee-rs loader:
    /// it trusts one of the application's keys). Otherwise offers are
    /// declined and no query is sent.
    accepts_images: bool,
    last_percent: Option<u8>,
    /// Resets into the bootloader once the upgrade request is written.
    reset: fn() -> !,
}

impl ImageOtaClient {
    pub const fn new(policy: OtaClientPolicy, accepts_images: bool, reset: fn() -> !) -> Self {
        Self {
            session: OtaSession::new(),
            schedule: QuerySchedule::new(&policy),
            policy,
            accepts_images,
            last_percent: None,
            reset,
        }
    }

    pub const fn accepts_images(&self) -> bool {
        self.accepts_images
    }

    /// Change whether images are accepted (see [`Self::new`]), for example
    /// while the running image is on trial. Offers are then declined and the
    /// schedule sends no query.
    pub fn set_accepts_images(&mut self, accepts_images: bool) {
        self.accepts_images = accepts_images;
    }

    pub const fn schedule(&self) -> &QuerySchedule {
        &self.schedule
    }

    /// Put the next scheduled query off by `secs`, for example so that
    /// devices that start together do not query together.
    pub fn delay_next_query(&mut self, secs: u32) {
        self.schedule.delay(secs);
    }

    fn log_status(&mut self, status: Option<&StackEvent>) {
        match status {
            Some(StackEvent::OtaImageAvailable { version, size }) => {
                self.last_percent = None;
                log::info!("[ota] offer version=0x{version:08X} size={size}");
            }
            Some(StackEvent::OtaProgress { percent }) if self.last_percent != Some(*percent) => {
                self.last_percent = Some(*percent);
                log::info!("[ota] {percent}%");
            }
            Some(StackEvent::OtaDelayedActivation { delay_secs }) => {
                log::info!("[ota] activation delayed {delay_secs}s");
            }
            Some(StackEvent::OtaComplete) => {
                self.last_percent = None;
                log::info!("[ota] verified");
            }
            Some(StackEvent::OtaFailed) => {
                self.last_percent = None;
                log::warn!("[ota] failed");
            }
            _ => {}
        }
    }

    /// Whether an OTA session is in progress (query sent, download,
    /// verification, activation wait).
    pub fn is_active<P: ApplicationProfile, W: FirmwareWriter>(
        &self,
        profile: &WithOta<P, W>,
    ) -> bool {
        OtaSession::is_active(profile.ota())
    }

    /// Offer one stack event to the client. `None`: it is no OTA event, the
    /// application handles it.
    pub async fn handle_event<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
        event: &StackEvent,
    ) -> Option<OtaClientOutcome>
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        let (device, profile) = node.device_and_profile_mut();
        let manager = profile.ota_mut();
        let outcome = self
            .session
            .handle_event(device, manager, self.policy.endpoint, event)
            .await;
        // The session takes only a notify unasked.
        let answered = matches!(outcome, OtaEventOutcome::Consumed(_))
            && matches!(event, StackEvent::CommandReceived { command_id, .. }
                if *command_id != CMD_IMAGE_NOTIFY.0);
        let progressed = match outcome {
            OtaEventOutcome::NotOta if !is_ota_event(event) => return None,
            // A status event the transport itself raised earlier.
            OtaEventOutcome::NotOta => {
                self.log_status(Some(event));
                true
            }
            OtaEventOutcome::Ignored => false,
            OtaEventOutcome::Consumed(status) => {
                self.log_status(status.as_ref());
                true
            }
        };

        if self.session.offer_pending(manager) {
            if self.accepts_images {
                let status = self.session.accept_offer(device, manager).await;
                self.log_status(status.as_ref());
            } else {
                log::warn!("[ota] offer declined: no loader trusts this build's keys");
                self.session.decline_offer(manager);
            }
        }

        Some(OtaClientOutcome {
            progressed,
            answered,
            activation_pending: self.session.activation_pending()
                || matches!(event, StackEvent::OtaComplete),
        })
    }

    /// Advance the query schedule and the session by `elapsed_secs` and send
    /// what is due. Call it only while joined.
    pub async fn service<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
        elapsed_secs: u16,
    ) -> OtaClientOutcome
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        let (device, profile) = node.device_and_profile_mut();
        let manager = profile.ota_mut();
        let mut queried = false;
        if self.schedule.advance(elapsed_secs) && self.accepts_images {
            log::info!("[ota] query next image");
            self.session
                .query_next_image(device, manager, self.policy.server)
                .await;
            queried = OtaSession::is_active(manager);
        }
        let status = self.session.service(device, manager, elapsed_secs).await;
        self.log_status(status.as_ref());

        OtaClientOutcome {
            progressed: queried || status.is_some(),
            answered: false,
            activation_pending: self.session.activation_pending(),
        }
    }

    /// Query the server now, outside the schedule. Returns whether a session
    /// is running afterwards.
    pub async fn query_now<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
    ) -> bool
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        let (device, profile) = node.device_and_profile_mut();
        let manager = profile.ota_mut();
        self.session
            .query_next_image(device, manager, self.policy.server)
            .await;
        OtaSession::is_active(manager)
    }

    /// Activate the verified image and reset into the bootloader. The
    /// application has just checkpointed the security state. Returns only
    /// on failure: the running image stays.
    pub fn activate<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
    ) -> FirmwareError
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        // The writer writes the upgrade request; the bootloader installs on
        // reset.
        let manager = node.profile_mut().ota_mut();
        match self.session.activate(manager) {
            Ok(()) => {
                log::info!("[ota] activated, resetting into the bootloader");
                (self.reset)()
            }
            Err(error) => {
                log::warn!("[ota] activation failed: {error:?}");
                error
            }
        }
    }

    /// End the running session: the manager returns to idle (a suspended
    /// download stays resumable) and a half-finished activation request is
    /// dropped.
    pub fn abort<M, S, P, W, R>(&mut self, node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>)
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        node.profile_mut().ota_mut().end_session();
        self.session = OtaSession::new();
        self.last_percent = None;
    }

    /// Confirm the running image to the bootloader. `false` (a flash
    /// error): try again at the next proof.
    pub fn confirm_image<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
    ) -> bool
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        // One write into the primary slot's trial log while the installed
        // image is on trial; nothing for a confirmed or factory image.
        match node.profile_mut().ota_mut().writer_mut().confirm_image() {
            Ok(()) => {
                log::info!("[ota] image confirmed");
                true
            }
            Err(error) => {
                log::warn!("[ota] confirm failed: {error:?}");
                false
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ZigbeeDevice;
    use crate::firmware_writer::MockFirmwareWriter;
    use crate::ota_transport::tests::{
        ENDPOINT, IEEE_ADDRESS, block_on, block_response_event, build_ota_file, command_event,
        commissioned_store, image_notify, manager, query_response_bytes,
    };
    use crate::profile::{DeviceProfile, RangeExtender};
    use crate::role::{EndDevice, Router};
    use crate::security_store::RamSecurityStateStore;
    use core::mem::MaybeUninit;
    use std::boxed::Box;
    use std::vec::Vec;
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;
    use zigbee_zcl::ClusterId;
    use zigbee_zcl::clusters::ota::{CMD_QUERY_NEXT_IMAGE_RESPONSE, CMD_UPGRADE_END_RESPONSE};

    type Profile = WithOta<DeviceProfile<RangeExtender>, MockFirmwareWriter>;
    type Node<'a, R> = ZigbeeNode<'a, MockMac, RamSecurityStateStore, Profile, R>;

    const SERVER: (u16, u8) = (0x0000, 1);
    const POLICY: OtaClientPolicy = OtaClientPolicy::coordinator(ENDPOINT);

    fn reset() -> ! {
        panic!("reset into the bootloader")
    }

    /// Run `body` on a joined node of role `R` with an OTA client profile.
    fn with_node<R: DeviceRole>(
        mut device: ZigbeeDevice<MockMac, R>,
        body: impl FnOnce(&mut Node<'_, R>),
    ) {
        let mut store = commissioned_store();
        let mut slot = Box::new(MaybeUninit::<Profile>::uninit());
        let profile = WithOta::init(
            &mut slot,
            DeviceProfile::new(
                ENDPOINT,
                0x0104,
                zigbee_zcl::DeviceId::RANGE_EXTENDER,
                RangeExtender,
            ),
            manager(ENDPOINT),
        )
        .unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(device.is_joined());
        device.mac_mut().clear_tx_history();
        body(&mut ZigbeeNode::new(&mut device, &mut store, profile));
    }

    fn end_device() -> ZigbeeDevice<MockMac, EndDevice> {
        ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build()
    }

    fn router() -> ZigbeeDevice<MockMac, Router> {
        ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_router()
    }

    /// The ZCL frames the node has sent on the OTA cluster since the last
    /// call: `(destination, ZCL bytes)`.
    fn sent<R: DeviceRole>(node: &mut Node<'_, R>) -> Vec<(u16, Vec<u8>)> {
        use zigbee_nwk::{frames::NwkHeader, security};
        let mac = node.device_mut().mac_mut();
        let frames = mac
            .tx_history()
            .iter()
            .filter_map(|record| {
                let bytes = record.payload.as_slice();
                let (nwk, nwk_len) = NwkHeader::parse(bytes)?;
                let (header, len) = security::NwkSecurityHeader::parse(&bytes[nwk_len..])?;
                let mut aad = bytes[..nwk_len + len].to_vec();
                aad[nwk_len] = (aad[nwk_len] & !0x07) | 0x05;
                let aps = security::NwkSecurity::new().decrypt(
                    &aad,
                    &bytes[nwk_len + len..],
                    &[2; 16],
                    &header,
                )?;
                let (aps_header, aps_len) = zigbee_aps::frames::ApsHeader::parse(&aps)?;
                (aps_header.cluster_id == Some(ClusterId::OTA_UPGRADE.0))
                    .then(|| (nwk.dst_addr.0, aps[aps_len..].to_vec()))
            })
            .collect();
        mac.clear_tx_history();
        frames
    }

    fn ota_command(command: u8, payload: &[u8]) -> StackEvent {
        command_event(SERVER, ENDPOINT, ClusterId::OTA_UPGRADE.0, command, payload)
    }

    /// A whole upgrade from the client's own query to the activation; the
    /// frames sent.
    fn upgrade<R: DeviceRole>(device: ZigbeeDevice<MockMac, R>) -> Vec<(u16, Vec<u8>)> {
        let mut frames = Vec::new();
        with_node(device, |node| {
            let mut client = ImageOtaClient::new(POLICY, true, reset);
            let idle = block_on(client.service(node, 299));
            assert!(!idle.progressed && !client.is_active(node.profile()));
            assert!(sent(node).is_empty(), "nothing before the first delay");

            assert!(block_on(client.service(node, 1)).progressed);
            assert!(client.is_active(node.profile()));
            let file = build_ota_file(0x1234, 0x0001, 2);
            let offer = ota_command(
                CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
                &query_response_bytes(2, file.len() as u32),
            );
            assert!(
                block_on(client.handle_event(node, &offer))
                    .unwrap()
                    .answered
            );
            for (index, chunk) in file.chunks(48).enumerate() {
                let block = block_response_event(SERVER, ENDPOINT, 2, index as u32 * 48, chunk);
                let outcome = block_on(client.handle_event(node, &block)).unwrap();
                assert!(outcome.progressed && !outcome.activation_pending);
            }

            // Upgrade End Response: now.
            let mut end = [0u8; 16];
            end[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
            end[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
            end[4..8].copy_from_slice(&2u32.to_le_bytes());
            let end = ota_command(CMD_UPGRADE_END_RESPONSE.0, &end);
            let outcome = block_on(client.handle_event(node, &end)).unwrap();
            assert!(outcome.activation_pending);
            assert!(!node.profile().ota().writer().is_activated());
            // The application checkpoints here.
            let activation = std::panic::catch_unwind(core::panic::AssertUnwindSafe(|| {
                client.activate(node);
            }));
            assert!(activation.is_err(), "resets after the activation");
            assert!(node.profile().ota().writer().is_activated());
            frames = sent(node);
        });
        frames
    }

    #[test]
    fn a_router_upgrades_with_the_same_frames_as_an_end_device() {
        let frames = upgrade(end_device());
        // Query, two blocks (offsets 0 and 48), Upgrade End.
        let commands: Vec<_> = frames.iter().map(|(to, zcl)| (*to, zcl[2])).collect();
        assert_eq!(commands, [(0, 0x01), (0, 0x03), (0, 0x03), (0, 0x06)]);
        assert_eq!(frames[1].1[12..16], 0u32.to_le_bytes());
        assert_eq!(frames[2].1[12..16], 48u32.to_le_bytes());

        assert_eq!(upgrade(router()), frames);
    }

    #[test]
    fn a_build_that_no_loader_trusts_neither_queries_nor_downloads() {
        with_node(router(), |node| {
            let mut client = ImageOtaClient::new(POLICY, false, reset);
            assert!(!block_on(client.service(node, u16::MAX)).progressed);
            assert!(sent(node).is_empty());
        });
    }

    #[test]
    fn events_of_other_clusters_are_left_to_the_application() {
        with_node(end_device(), |node| {
            let mut client = ImageOtaClient::new(POLICY, true, reset);
            let basic = command_event(SERVER, ENDPOINT, ClusterId::BASIC.0, 0, &[]);
            assert_eq!(block_on(client.handle_event(node, &basic)), None);
            assert_eq!(
                block_on(client.handle_event(node, &StackEvent::ReportSent)),
                None
            );
        });
    }

    #[test]
    fn an_aborted_session_is_idle_and_can_start_again() {
        with_node(router(), |node| {
            let mut client = ImageOtaClient::new(POLICY, true, reset);
            let notify = image_notify(SERVER, ENDPOINT);
            let outcome = block_on(client.handle_event(node, &notify)).unwrap();
            assert!(outcome.progressed && !outcome.answered);
            assert!(client.is_active(node.profile()));
            client.abort(node);
            assert!(!client.is_active(node.profile()));
            sent(node);
            block_on(client.handle_event(node, &image_notify(SERVER, ENDPOINT))).unwrap();
            assert_eq!(sent(node).len(), 1);
        });
    }

    #[test]
    fn queries_after_the_first_delay_then_on_the_interval() {
        let policy = OtaClientPolicy::coordinator(1);
        let mut schedule = QuerySchedule::new(&policy);
        let mut due_at = Vec::new();
        let mut now = 0u32;
        for step in [30u16, 1, 250, 19, 7, 3_600, 30].iter().cycle().take(200) {
            now += u32::from(*step);
            if schedule.advance(*step) {
                due_at.push(now);
            }
        }
        assert_eq!(due_at[0], 300, "first query once 300 s have elapsed");
        for pair in due_at.windows(2) {
            let gap = pair[1] - pair[0];
            assert!(
                (policy.query_interval_secs..policy.query_interval_secs + 3_600).contains(&gap)
            );
        }
        let mut schedule = QuerySchedule::new(&policy);
        assert!(schedule.advance(u16::MAX));
        assert!(!schedule.advance(1));
    }

    #[test]
    fn zero_interval_does_not_query_every_call() {
        let policy = OtaClientPolicy {
            first_query_delay_secs: 0,
            query_interval_secs: 0,
            ..OtaClientPolicy::coordinator(1)
        };
        let mut schedule = QuerySchedule::new(&policy);
        assert!(schedule.advance(0));
        assert!(!schedule.advance(0));
        assert!(schedule.advance(1));
    }
}

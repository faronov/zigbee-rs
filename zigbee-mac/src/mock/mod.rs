//! Mock MAC backend for unit testing.
//!
//! Implements `MacDriver` with configurable responses — no hardware required.
//! Use this to test NWK, APS, ZCL, and BDB logic without a radio.

use crate::pib::{PibAttribute, PibPayload, PibValue};
use crate::primitives::*;
use crate::{MacCapabilities, MacDriver, MacError, PlatformServices};
use zigbee_types::*;

use heapless::Vec;

/// Configurable mock MAC for stack testing.
///
/// # Example
/// ```rust,no_run,ignore
/// let mut mock = MockMac::new([0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]);
///
/// // Pre-configure a beacon to be returned during scan
/// mock.add_beacon(PanDescriptor {
///     channel: 15,
///     coord_address: MacAddress::Short(PanId(0x1234), ShortAddress(0x0000)),
///     superframe_spec: SuperframeSpec::default(),
///     lqi: 200,
///     security_use: false,
///     zigbee_beacon: ZigbeeBeaconPayload { /* ... */ },
/// });
///
/// // Use mock with NWK layer
/// let nlme = Nlme::new(storage, mock);
/// ```
pub struct MockMac {
    // PIB state
    ieee_address: IeeeAddress,
    short_address: ShortAddress,
    pan_id: PanId,
    coord_short_address: ShortAddress,
    associated_pan_coord: bool,
    channel: u8,
    rx_on_when_idle: bool,
    association_permit: bool,
    auto_request: bool,
    dsn: u8,
    beacon_payload: PibPayload,
    tx_power: i8,
    promiscuous: bool,
    /// `MacDriver::rx_retransmissions_rejected` as reported.
    rx_retransmissions_rejected: Option<u32>,

    // Pre-configured responses
    scan_beacons: Vec<PanDescriptor, MAX_PAN_DESCRIPTORS>,
    scan_energy: Vec<EdValue, MAX_ED_VALUES>,
    associate_response: Option<MlmeAssociateConfirm>,
    poll_queue: Vec<MacFrame, 8>,
    /// See [`Self::enqueue_reply`].
    replies: Vec<MacFrame, 4>,

    // Recorded calls for assertions
    tx_history: Vec<TxRecord, 16>,
    /// Frames MLME-RESETs took out of `tx_history` since the last
    /// `clear_tx_history`.
    tx_history_before_reset: Vec<TxRecord, 16>,
    beacon_responses: Vec<MlmeBeaconResponse, 8>,
    association_responses: Vec<MlmeAssociateResponse, 8>,
    /// See [`Self::hold_association_deliveries`].
    association_deliveries_held: bool,
    orphan_responses: Vec<MlmeOrphanResponse, 8>,
    indirect_pending_history: Vec<(MacAddress, bool), 16>,
    /// Sources Frame Pending can be set for at once.
    frame_pending_slots: usize,
    frame_pending_clear_failures: usize,
    joined_polls: u32,
    rx_queue: Vec<McpsDataIndication, 8>,
    command_queue: Vec<MacCommandEvent, 8>,
    poll_count: u32,
    poll_delay_us: u32,
    time_micros: u32,
    /// See [`Self::set_clock_step_us`].
    clock_step_us: u32,
    clock_moved_us: core::cell::Cell<u32>,
    rx_delay_us: u32,
    /// Receives with a timeout that end early, as `NoData`, before
    /// anything else ([`Self::end_receives_early`]).
    early_receive_ends: u8,
    random_state: u32,
    tx_failures: u32,
    busy_channels: u32,
    poll_failures: u32,
    busy_polls: u32,
    #[cfg(feature = "timed-tx")]
    timed_tx: Option<bool>,
    #[cfg(feature = "timed-tx")]
    timed_tx_history: Vec<TimedTxRecord, 8>,
    /// Armed GP reply support and state (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    gp_reply: MockGpReply,
    /// AES keyings through [`zigbee_crypto::ForwardAesProvider`].
    aes_keyings: u32,
    /// AES operations left to fail.
    aes_failures: u32,
}

#[cfg(feature = "timed-tx")]
#[derive(Debug, Default)]
struct MockGpReply {
    supported: bool,
    armed: Option<(u32, Vec<u8, 127>, u32)>,
    outcome: Option<crate::gp_reply::GpReplyOutcome>,
    history: Vec<TimedTxRecord, 8>,
}

/// A frame sent with [`MacDriver::transmit_raw_at`] (`timed-tx`).
#[cfg(feature = "timed-tx")]
#[derive(Debug, Clone)]
pub struct TimedTxRecord {
    /// Complete MAC frame without FCS.
    pub frame: Vec<u8, 127>,
    /// Requested start instant.
    pub at_us: u32,
    /// Mock clock when the call was made.
    pub called_us: u32,
    /// AES keyings (see [`MockMac::aes_keyings`]) before the call: lets a
    /// test check that a timed reply went out before the stack decrypted
    /// anything else.
    pub aes_keyings_before: u32,
}

/// Record of a transmitted frame (for test assertions)
#[derive(Debug)]
pub struct TxRecord {
    pub dst: MacAddress,
    pub payload_len: usize,
    pub payload: MacFrame,
    pub handle: u8,
    pub ack_requested: bool,
    pub frame_pending: bool,
    pub indirect: bool,
}

impl MockMac {
    /// Create a new mock MAC with the given IEEE address.
    pub fn new(ieee_address: IeeeAddress) -> Self {
        let random_state = u32::from_le_bytes([
            ieee_address[0],
            ieee_address[1],
            ieee_address[2],
            ieee_address[3],
        ]) ^ u32::from_le_bytes([
            ieee_address[4],
            ieee_address[5],
            ieee_address[6],
            ieee_address[7],
        ]) ^ 0xA536_6B4D;
        Self {
            ieee_address,
            short_address: ShortAddress(0xFFFF),
            pan_id: PanId(0xFFFF),
            coord_short_address: ShortAddress(0xFFFF),
            associated_pan_coord: false,
            channel: 11,
            rx_on_when_idle: false,
            association_permit: false,
            auto_request: true,
            dsn: 0,
            beacon_payload: PibPayload::new(),
            tx_power: 0,
            promiscuous: false,
            rx_retransmissions_rejected: None,
            scan_beacons: Vec::new(),
            scan_energy: Vec::new(),
            associate_response: None,
            poll_queue: Vec::new(),
            replies: Vec::new(),
            tx_history: Vec::new(),
            tx_history_before_reset: Vec::new(),
            beacon_responses: Vec::new(),
            association_responses: Vec::new(),
            association_deliveries_held: false,
            orphan_responses: Vec::new(),
            indirect_pending_history: Vec::new(),
            frame_pending_slots: usize::MAX,
            frame_pending_clear_failures: 0,
            joined_polls: 0,
            rx_queue: Vec::new(),
            command_queue: Vec::new(),
            poll_count: 0,
            poll_delay_us: 0,
            time_micros: 0,
            clock_step_us: 0,
            clock_moved_us: core::cell::Cell::new(0),
            rx_delay_us: 0,
            early_receive_ends: 0,
            random_state: random_state.max(1),
            tx_failures: 0,
            busy_channels: 0,
            poll_failures: 0,
            busy_polls: 0,
            #[cfg(feature = "timed-tx")]
            timed_tx: None,
            #[cfg(feature = "timed-tx")]
            timed_tx_history: Vec::new(),
            #[cfg(feature = "timed-tx")]
            gp_reply: MockGpReply::default(),
            aes_keyings: 0,
            aes_failures: 0,
        }
    }

    /// Number of AES keys set up through this MAC's
    /// [`zigbee_crypto::ForwardAesProvider`] (one per CCM* operation).
    pub fn aes_keyings(&self) -> u32 {
        self.aes_keyings
    }

    /// Enable timed transmission (`timed-tx`). `meets_instants` is `true`
    /// for a radio that meets every instant; `false` makes every
    /// [`MacDriver::transmit_raw_at`] report a missed instant.
    #[cfg(feature = "timed-tx")]
    pub fn set_timed_tx(&mut self, meets_instants: bool) {
        self.timed_tx = Some(meets_instants);
    }

    /// Frames sent with [`MacDriver::transmit_raw_at`] (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    pub fn timed_tx_history(&self) -> &[TimedTxRecord] {
        &self.timed_tx_history
    }

    /// Let [`MacDriver::arm_gp_reply`] succeed (`timed-tx`), as on a radio
    /// that starts the reply from its own interrupts.
    #[cfg(feature = "timed-tx")]
    pub fn set_gp_reply_radio(&mut self, supported: bool) {
        self.gp_reply.supported = supported;
        if !supported {
            self.gp_reply.armed = None;
        }
    }

    /// The armed GP reply: SrcID, MAC frame without FCS, offset in µs.
    #[cfg(feature = "timed-tx")]
    pub fn armed_gp_reply(&self) -> Option<(u32, &[u8], u32)> {
        self.gp_reply
            .armed
            .as_ref()
            .map(|(src, frame, offset)| (*src, frame.as_slice(), *offset))
    }

    /// Simulate the radio's receive interrupt for `mac_frame` (MAC header
    /// on, no FCS) ending at `rx_end_us`: an armed reply it triggers is
    /// sent at `rx_end_us` + offset (recorded in
    /// [`Self::gp_reply_history`]), and disarmed. Returns whether it fired.
    #[cfg(feature = "timed-tx")]
    pub fn radio_receive_gp_trigger(&mut self, mac_frame: &[u8], rx_end_us: u32) -> bool {
        let Some((src_id, _, _)) = &self.gp_reply.armed else {
            return false;
        };
        if !crate::gp_reply::gpdf_triggers_reply(mac_frame, *src_id) {
            return false;
        }
        let (src_id, frame, offset_us) = self.gp_reply.armed.take().unwrap();
        let _ = self.gp_reply.history.push(TimedTxRecord {
            frame,
            at_us: rx_end_us.wrapping_add(offset_us),
            called_us: rx_end_us,
            aes_keyings_before: self.aes_keyings,
        });
        self.gp_reply.outcome = Some(crate::gp_reply::GpReplyOutcome {
            src_id,
            result: Ok(()),
            after_us: offset_us,
        });
        true
    }

    /// GP replies the simulated radio sent by itself (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    pub fn gp_reply_history(&self) -> &[TimedTxRecord] {
        &self.gp_reply.history
    }

    /// Set the mock clock.
    pub fn set_time_micros(&mut self, now_us: u32) {
        self.time_micros = now_us;
    }

    /// Let every read of the clock move it on by `step_us`, for code that
    /// polls it. By default it only moves with the MAC's waits.
    pub fn set_clock_step_us(&mut self, step_us: u32) {
        self.clock_step_us = step_us;
    }

    // ── Test setup methods ──────────────────────────────────

    /// Add a beacon that will be returned during active/passive scan.
    pub fn add_beacon(&mut self, pd: PanDescriptor) {
        let _ = self.scan_beacons.push(pd);
    }

    /// Add an energy measurement for ED scan.
    pub fn add_energy(&mut self, ed: EdValue) {
        let _ = self.scan_energy.push(ed);
    }

    /// Set the response that will be returned for MLME-ASSOCIATE.
    pub fn set_associate_response(&mut self, rsp: MlmeAssociateConfirm) {
        self.associate_response = Some(rsp);
    }

    /// Enqueue a frame that will be delivered via mcps_data_indication.
    /// Data indications queued and not yet received.
    pub fn queued_rx(&self) -> usize {
        self.rx_queue.len()
    }

    pub fn enqueue_rx(&mut self, ind: McpsDataIndication) {
        let _ = self.rx_queue.push(ind);
    }

    /// Enqueue a management/command event for `mac_command_event`.
    pub fn enqueue_command_event(&mut self, event: MacCommandEvent) {
        let _ = self.command_queue.push(event);
    }

    /// Command events not yet taken by `mac_command_event`.
    pub fn queued_command_events(&self) -> usize {
        self.command_queue.len()
    }

    /// What `MacDriver::rx_retransmissions_rejected` reports (`None`: a MAC
    /// that does not detect retransmissions, the default).
    pub fn set_rx_retransmissions_rejected(&mut self, rejected: Option<u32>) {
        self.rx_retransmissions_rejected = rejected;
    }

    /// Set the simulated delay before the next direct data indication.
    /// The next `count` receives with a timeout end at once as `NoData`
    /// (a MAC that ended the wait early for something else, as a parent's
    /// service window does for a queued MAC command).
    pub fn end_receives_early(&mut self, count: u8) {
        self.early_receive_ends = count;
    }

    pub fn set_rx_delay_us(&mut self, delay_us: u32) {
        self.rx_delay_us = delay_us;
    }

    /// Enqueue a frame that will be returned by the next MLME-POLL.
    pub fn enqueue_poll_response(&mut self, frame: MacFrame) {
        let _ = self.poll_queue.push(frame);
    }

    /// Queue `frame` as the poll response that a transmission brings: the
    /// first one for the next transmission, the second one for the one after.
    pub fn enqueue_reply(&mut self, frame: MacFrame) {
        let _ = self.replies.push(frame);
    }

    /// Frames still queued for later MLME-POLLs (see
    /// [`Self::enqueue_poll_response`]).
    pub fn queued_poll_responses(&self) -> usize {
        self.poll_queue.len()
    }

    /// Set the simulated delay before the next poll result.
    pub fn set_poll_delay_us(&mut self, delay_us: u32) {
        self.poll_delay_us = delay_us;
    }

    /// Fail the next `count` MCPS-DATA transmissions with `MacError::NoAck`.
    ///
    /// Models a parent that has gone out of range, so callers can exercise
    /// their bounded transmit-failure recovery without hardware.
    pub fn set_tx_failures(&mut self, count: u32) {
        self.tx_failures = count;
    }

    /// Fail the next `count` MCPS-DATA transmissions with
    /// `MacError::ChannelAccessFailure`: the frame was never on air.
    pub fn set_busy_channel(&mut self, count: u32) {
        self.busy_channels = count;
    }

    /// Polls issued through [`MacDriver::mlme_poll_joined`] (also counted
    /// by `poll_count`).
    pub fn joined_poll_count(&self) -> u32 {
        self.joined_polls
    }

    /// Fail the next `count` AES keyings: the cipher they return encrypts
    /// nothing.
    pub fn set_aes_failures(&mut self, count: u32) {
        self.aes_failures = count;
    }

    /// Fail the next `count` MLME-POLL requests with `MacError::NoAck`.
    pub fn set_poll_failures(&mut self, count: u32) {
        self.poll_failures = count;
    }

    /// Fail the next `count` MLME-POLL requests with
    /// `MacError::ChannelAccessFailure`: the Data Request was never on air.
    pub fn set_busy_polls(&mut self, count: u32) {
        self.busy_polls = count;
    }

    // ── Test assertion methods ──────────────────────────────

    /// Get all transmitted frames for verification.
    pub fn tx_history(&self) -> &[TxRecord] {
        &self.tx_history
    }

    /// Clear TX history (also [`Self::tx_history_before_reset`]).
    pub fn clear_tx_history(&mut self) {
        self.tx_history.clear();
        self.tx_history_before_reset.clear();
    }

    /// Frames that MLME-RESETs (which clear [`Self::tx_history`]) took out
    /// of the history since the last [`Self::clear_tx_history`], oldest
    /// first: e.g. a NWK Leave a factory reset sent just before resetting
    /// the MAC.
    pub fn tx_history_before_reset(&self) -> &[TxRecord] {
        &self.tx_history_before_reset
    }

    /// Number of MLME-POLL requests issued.
    pub fn poll_count(&self) -> u32 {
        self.poll_count
    }

    pub fn beacon_responses(&self) -> &[MlmeBeaconResponse] {
        &self.beacon_responses
    }

    pub fn association_responses(&self) -> &[MlmeAssociateResponse] {
        &self.association_responses
    }

    /// Whether Association Responses wait for the test to report their
    /// delivery ([`Self::enqueue_command_event`]), as for a sleepy device that
    /// has not polled yet, instead of being delivered at once.
    pub fn hold_association_deliveries(&mut self, hold: bool) {
        self.association_deliveries_held = hold;
    }

    /// Every MLME-ORPHAN.response this MAC was asked to emit, including the
    /// "not my child" decisions that transmit nothing.
    pub fn orphan_responses(&self) -> &[MlmeOrphanResponse] {
        &self.orphan_responses
    }

    pub fn indirect_pending_history(&self) -> &[(MacAddress, bool)] {
        &self.indirect_pending_history
    }

    /// Limit the sources Frame Pending can be set for at once, as a radio's
    /// source-match table does.
    pub fn set_frame_pending_slots(&mut self, slots: usize) {
        self.frame_pending_slots = slots;
    }

    /// Let the next `count` requests to clear Frame Pending fail.
    pub fn set_frame_pending_clear_failures(&mut self, count: usize) {
        self.frame_pending_clear_failures = count;
    }

    /// Whether Frame Pending is set for `source` now.
    pub fn frame_pending(&self, source: MacAddress) -> bool {
        self.indirect_pending_history
            .iter()
            .rev()
            .find(|(address, _)| *address == source)
            .is_some_and(|(_, pending)| *pending)
    }

    fn frame_pending_count(&self) -> usize {
        let history = &self.indirect_pending_history;
        (0..history.len())
            .filter(|&index| {
                let (address, pending) = history[index];
                pending && !history[index + 1..].iter().any(|(a, _)| *a == address)
            })
            .count()
    }

    pub fn association_permit(&self) -> bool {
        self.association_permit
    }
}

impl zigbee_crypto::ForwardAesProvider for MockMac {
    fn forward_cipher(
        &mut self,
        key: &zigbee_crypto::AesKey,
    ) -> impl zigbee_crypto::Aes128Forward + '_ {
        self.aes_keyings = self.aes_keyings.wrapping_add(1);
        let fails = self.aes_failures > 0;
        self.aes_failures = self.aes_failures.saturating_sub(1);
        MockAes {
            cipher: zigbee_crypto::SoftwareAes128::new(key),
            fails,
        }
    }
}

struct MockAes {
    cipher: zigbee_crypto::SoftwareAes128,
    fails: bool,
}

impl zigbee_crypto::Aes128Forward for MockAes {
    type Error = ();

    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), ()> {
        if self.fails {
            return Err(());
        }
        self.cipher.encrypt_block(block).map_err(|_| ())
    }
}

impl PlatformServices for MockMac {
    fn monotonic_micros(&self) -> u32 {
        let moved = self.clock_moved_us.get().wrapping_add(self.clock_step_us);
        self.clock_moved_us.set(moved);
        self.time_micros.wrapping_add(moved)
    }

    async fn delay_micros(&mut self, duration_us: u32) {
        self.time_micros = self.time_micros.wrapping_add(duration_us);
    }

    fn fill_random(&mut self, output: &mut [u8]) -> Result<(), MacError> {
        for chunk in output.chunks_mut(4) {
            let mut value = self.random_state;
            value ^= value << 13;
            value ^= value >> 17;
            value ^= value << 5;
            self.random_state = value.max(1);
            chunk.copy_from_slice(&value.to_le_bytes()[..chunk.len()]);
        }
        Ok(())
    }
}

impl MacDriver for MockMac {
    async fn mlme_scan(&mut self, req: MlmeScanRequest) -> Result<MlmeScanConfirm, MacError> {
        match req.scan_type {
            ScanType::Ed => {
                // aBaseSuperframeDuration * (2^n + 1) on each channel.
                let superframes = req.channel_mask.0.count_ones() * ((1 << req.scan_duration) + 1);
                self.time_micros = self.time_micros.wrapping_add(superframes * 15_360);
                Ok(MlmeScanConfirm {
                    scan_type: ScanType::Ed,
                    pan_descriptors: Vec::new(),
                    energy_list: self
                        .scan_energy
                        .iter()
                        .filter(|ed| req.channel_mask.0 & (1 << ed.channel) != 0)
                        .cloned()
                        .collect(),
                })
            }
            ScanType::Active | ScanType::Passive => {
                // Filter beacons by channel mask
                let mut pds = Vec::new();
                for pd in &self.scan_beacons {
                    if req
                        .channel_mask
                        .contains(Channel::from_number(pd.channel).unwrap_or(Channel::Ch11))
                    {
                        let _ = pds.push(pd.clone());
                    }
                }
                if pds.is_empty() {
                    return Err(MacError::NoBeacon);
                }
                Ok(MlmeScanConfirm {
                    scan_type: req.scan_type,
                    pan_descriptors: pds,
                    energy_list: Vec::new(),
                })
            }
            ScanType::Orphan => {
                // Orphan scan: return first beacon if any, else error
                if self.scan_beacons.is_empty() {
                    Err(MacError::NoBeacon)
                } else {
                    let mut pds = Vec::new();
                    let _ = pds.push(self.scan_beacons[0].clone());
                    Ok(MlmeScanConfirm {
                        scan_type: ScanType::Orphan,
                        pan_descriptors: pds,
                        energy_list: Vec::new(),
                    })
                }
            }
        }
    }

    async fn mlme_associate(
        &mut self,
        req: MlmeAssociateRequest,
    ) -> Result<MlmeAssociateConfirm, MacError> {
        self.channel = req.channel;
        self.pan_id = req.coord_address.pan_id();
        if let MacAddress::Short(_, coordinator) = req.coord_address {
            self.coord_short_address = coordinator;
        }

        match &self.associate_response {
            Some(rsp) => {
                let confirm = rsp.clone();
                if confirm.status == AssociationStatus::Success {
                    self.short_address = confirm.short_address;
                    self.associated_pan_coord = true;
                }
                Ok(confirm)
            }
            None => Err(MacError::NoAck),
        }
    }

    async fn mlme_associate_response(
        &mut self,
        rsp: MlmeAssociateResponse,
    ) -> Result<(), MacError> {
        if self.association_responses.is_full() || self.command_queue.is_full() {
            return Err(MacError::TransactionOverflow);
        }
        self.association_responses
            .push(rsp.clone())
            .map_err(|_| MacError::TransactionOverflow)?;
        if self.association_deliveries_held {
            return Ok(());
        }
        self.command_queue
            .push(MacCommandEvent::AssociationResponseDelivery(
                MlmeAssociateResponseDelivery {
                    device_address: rsp.device_address,
                    short_address: rsp.short_address,
                    status: rsp.status,
                    result: Ok(()),
                },
            ))
            .map_err(|_| MacError::TransactionOverflow)?;
        Ok(())
    }

    async fn mlme_orphan_response(&mut self, rsp: MlmeOrphanResponse) -> Result<(), MacError> {
        // Record the decision either way; only an associated member results in
        // a Coordinator Realignment on the air.
        let associated_member = rsp.associated_member;
        let orphan_address = rsp.orphan_address;
        let short_address = rsp.short_address;
        self.orphan_responses
            .push(rsp)
            .map_err(|_| MacError::TransactionOverflow)?;
        if !associated_member {
            return Ok(());
        }
        let frame = crate::frames::build_coordinator_realignment_orphan_response(
            self.dsn,
            self.pan_id,
            self.short_address,
            &self.ieee_address,
            self.channel,
            &orphan_address,
            short_address,
        )
        .map_err(|_| MacError::InvalidParameter)?;
        self.dsn = self.dsn.wrapping_add(1);
        let record = TxRecord {
            dst: MacAddress::Extended(PanId::BROADCAST, orphan_address),
            payload_len: frame.len(),
            payload: MacFrame::from_slice(&frame).ok_or(MacError::FrameTooLong)?,
            handle: 0,
            ack_requested: true,
            frame_pending: false,
            indirect: false,
        };
        self.tx_history
            .push(record)
            .map_err(|_| MacError::TransactionOverflow)
    }

    async fn mlme_beacon_response(&mut self, rsp: MlmeBeaconResponse) -> Result<(), MacError> {
        self.beacon_responses
            .push(rsp)
            .map_err(|_| MacError::TransactionOverflow)?;
        Ok(())
    }

    async fn mlme_disassociate(&mut self, _req: MlmeDisassociateRequest) -> Result<(), MacError> {
        self.short_address = ShortAddress(0xFFFF);
        self.pan_id = PanId(0xFFFF);
        self.coord_short_address = ShortAddress(0xFFFF);
        self.associated_pan_coord = false;
        Ok(())
    }

    fn mlme_reset(&mut self, set_default_pib: bool) -> Result<(), MacError> {
        if set_default_pib {
            self.short_address = ShortAddress(0xFFFF);
            self.pan_id = PanId(0xFFFF);
            self.coord_short_address = ShortAddress(0xFFFF);
            self.associated_pan_coord = false;
            self.channel = 11;
            self.rx_on_when_idle = false;
            self.association_permit = false;
            self.auto_request = true;
            self.dsn = 0;
        }
        for record in core::mem::take(&mut self.tx_history) {
            let _ = self.tx_history_before_reset.push(record);
        }
        self.beacon_responses.clear();
        self.association_responses.clear();
        self.orphan_responses.clear();
        self.indirect_pending_history.clear();
        self.command_queue.clear();
        Ok(())
    }

    async fn mlme_start(&mut self, req: MlmeStartRequest) -> Result<(), MacError> {
        self.pan_id = req.pan_id;
        self.channel = req.channel;
        Ok(())
    }

    async fn mlme_get(&self, attr: PibAttribute) -> Result<PibValue, MacError> {
        match attr {
            PibAttribute::MacShortAddress => Ok(PibValue::ShortAddress(self.short_address)),
            PibAttribute::MacPanId => Ok(PibValue::PanId(self.pan_id)),
            PibAttribute::MacExtendedAddress => Ok(PibValue::ExtendedAddress(self.ieee_address)),
            PibAttribute::MacCoordShortAddress => {
                Ok(PibValue::ShortAddress(self.coord_short_address))
            }
            PibAttribute::MacAssociatedPanCoord => Ok(PibValue::Bool(self.associated_pan_coord)),
            PibAttribute::MacRxOnWhenIdle => Ok(PibValue::Bool(self.rx_on_when_idle)),
            PibAttribute::MacAssociationPermit => Ok(PibValue::Bool(self.association_permit)),
            PibAttribute::MacAutoRequest => Ok(PibValue::Bool(self.auto_request)),
            PibAttribute::MacDsn => Ok(PibValue::U8(self.dsn)),
            PibAttribute::PhyCurrentChannel => Ok(PibValue::U8(self.channel)),
            PibAttribute::PhyTransmitPower => Ok(PibValue::I8(self.tx_power)),
            PibAttribute::PhyChannelsSupported => Ok(PibValue::U32(ChannelMask::ALL_2_4GHZ.0)),
            PibAttribute::MacPromiscuousMode => Ok(PibValue::Bool(self.promiscuous)),
            PibAttribute::MacBeaconPayload => Ok(PibValue::Payload(self.beacon_payload.clone())),
            _ => Ok(PibValue::U8(0)), // Default for unhandled attributes
        }
    }

    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue) -> Result<(), MacError> {
        match attr {
            PibAttribute::MacShortAddress => {
                self.short_address = value.as_short_address().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacPanId => {
                self.pan_id = value.as_pan_id().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacExtendedAddress => {
                let PibValue::ExtendedAddress(address) = value else {
                    return Err(MacError::InvalidParameter);
                };
                self.ieee_address = address;
            }
            PibAttribute::MacCoordShortAddress => {
                self.coord_short_address =
                    value.as_short_address().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacAssociatedPanCoord => {
                self.associated_pan_coord = value.as_bool().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacRxOnWhenIdle => {
                self.rx_on_when_idle = value.as_bool().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacAssociationPermit => {
                self.association_permit = value.as_bool().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacAutoRequest => {
                self.auto_request = value.as_bool().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::PhyCurrentChannel => {
                self.channel = value.as_u8().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::PhyTransmitPower => {
                if let PibValue::I8(p) = value {
                    self.tx_power = p;
                }
            }
            PibAttribute::MacPromiscuousMode => {
                self.promiscuous = value.as_bool().ok_or(MacError::InvalidParameter)?;
            }
            PibAttribute::MacBeaconPayload => {
                if let PibValue::Payload(p) = value {
                    self.beacon_payload = p;
                }
            }
            _ => {} // Silently accept other attributes
        }
        Ok(())
    }

    async fn mlme_poll(&mut self) -> Result<Option<MacFrame>, MacError> {
        self.poll_count = self.poll_count.wrapping_add(1);
        if self.busy_polls > 0 {
            self.busy_polls -= 1;
            return Err(MacError::ChannelAccessFailure);
        }
        if self.poll_failures > 0 {
            self.poll_failures -= 1;
            return Err(MacError::NoAck);
        }
        if self.poll_queue.is_empty() {
            Ok(None)
        } else {
            Ok(Some(self.poll_queue.remove(0)))
        }
    }

    async fn mlme_poll_joined(&mut self) -> Result<Option<MacFrame>, MacError> {
        self.joined_polls = self.joined_polls.wrapping_add(1);
        self.mlme_poll().await
    }

    fn holds_received_data(&self) -> bool {
        !self.poll_queue.is_empty()
    }

    async fn mlme_poll_timeout(&mut self, timeout_us: u32) -> Result<Option<MacFrame>, MacError> {
        if self.poll_delay_us >= timeout_us {
            self.poll_count = self.poll_count.wrapping_add(1);
            self.time_micros = self.time_micros.wrapping_add(timeout_us);
            return Ok(None);
        }
        self.time_micros = self.time_micros.wrapping_add(self.poll_delay_us);
        self.poll_delay_us = 0;
        self.mlme_poll().await
    }

    async fn mcps_data(&mut self, req: McpsDataRequest<'_>) -> Result<McpsDataConfirm, MacError> {
        let payload = MacFrame::from_slice(req.payload).ok_or(MacError::FrameTooLong)?;
        if self.busy_channels > 0 {
            self.busy_channels -= 1;
            return Err(MacError::ChannelAccessFailure);
        }
        if self.tx_failures > 0 {
            self.tx_failures -= 1;
            return Err(MacError::NoAck);
        }
        if !self.replies.is_empty() {
            let _ = self.poll_queue.push(self.replies.remove(0));
        }
        let record = TxRecord {
            dst: req.dst_address,
            payload_len: req.payload.len(),
            payload,
            handle: req.msdu_handle,
            ack_requested: req.tx_options.ack_tx,
            frame_pending: req.tx_options.frame_pending,
            indirect: req.tx_options.indirect,
        };
        let _ = self.tx_history.push(record);

        self.dsn = self.dsn.wrapping_add(1);

        Ok(McpsDataConfirm {
            msdu_handle: req.msdu_handle,
            timestamp: None,
        })
    }

    async fn mcps_data_indication(&mut self) -> Result<McpsDataIndication, MacError> {
        if self.rx_queue.is_empty() {
            // In a real impl this would block. Mock just returns error.
            return Err(MacError::Other);
        }
        // Pop from front (swap_remove from index 0)
        Ok(self.rx_queue.swap_remove(0))
    }

    async fn mcps_data_indication_timeout(
        &mut self,
        timeout_us: u32,
    ) -> Result<McpsDataIndication, MacError> {
        if self.early_receive_ends != 0 {
            self.early_receive_ends -= 1;
            self.time_micros = self.time_micros.wrapping_add(1);
            return Err(MacError::NoData);
        }
        // A frame already there (`rx_delay_us` 0) is returned also by a
        // non-blocking receive (`timeout_us` 0), as a radio's queue is.
        let arrived = self.rx_delay_us == 0 && !self.rx_queue.is_empty();
        if self.rx_delay_us >= timeout_us && !arrived {
            self.time_micros = self.time_micros.wrapping_add(timeout_us);
            return Err(MacError::NoData);
        }
        self.time_micros = self.time_micros.wrapping_add(self.rx_delay_us);
        self.rx_delay_us = 0;
        self.mcps_data_indication().await
    }

    async fn mac_command_event(&mut self) -> Result<MacCommandEvent, MacError> {
        if self.command_queue.is_empty() {
            Err(MacError::NoData)
        } else {
            Ok(self.command_queue.remove(0))
        }
    }

    fn set_indirect_data_pending(
        &mut self,
        child: MacAddress,
        pending: bool,
    ) -> Result<(), MacError> {
        if pending
            && !self.frame_pending(child)
            && self.frame_pending_count() >= self.frame_pending_slots
        {
            return Err(MacError::TransactionOverflow);
        }
        if !pending && self.frame_pending_clear_failures > 0 {
            self.frame_pending_clear_failures -= 1;
            return Err(MacError::Other);
        }
        let history = &mut self.indirect_pending_history;
        // A long run: only the last entry of each address tells its state.
        if history.is_full()
            && let Some(outdated) = (0..history.len()).find(|&index| {
                history[index + 1..]
                    .iter()
                    .any(|(a, _)| *a == history[index].0)
            })
        {
            history.remove(outdated);
        }
        history
            .push((child, pending))
            .map_err(|_| MacError::TransactionOverflow)
    }

    async fn mcps_indirect_data(
        &mut self,
        req: McpsDataRequest<'_>,
    ) -> Result<McpsDataConfirm, MacError> {
        if !req.tx_options.indirect {
            return Err(MacError::InvalidParameter);
        }
        self.mcps_data(req).await
    }

    #[cfg(feature = "timed-tx")]
    fn timed_tx_supported(&self) -> bool {
        self.timed_tx.is_some()
    }

    #[cfg(feature = "timed-tx")]
    async fn transmit_raw_at(&mut self, frame: &[u8], at_us: u32) -> Result<(), MacError> {
        let Some(meets_instants) = self.timed_tx else {
            return Err(MacError::Unsupported);
        };
        if !meets_instants {
            return Err(MacError::TransactionExpired);
        }
        let record = TimedTxRecord {
            frame: Vec::from_slice(frame).map_err(|_| MacError::FrameTooLong)?,
            at_us,
            called_us: self.time_micros,
            aes_keyings_before: self.aes_keyings,
        };
        self.timed_tx_history
            .push(record)
            .map_err(|_| MacError::TransactionOverflow)?;
        if (at_us.wrapping_sub(self.time_micros) as i32) > 0 {
            self.time_micros = at_us;
        }
        Ok(())
    }

    #[cfg(feature = "timed-tx")]
    fn arm_gp_reply(&mut self, src_id: u32, frame: &[u8], offset_us: u32) -> Result<(), MacError> {
        if !self.gp_reply.supported {
            return Err(MacError::Unsupported);
        }
        let frame = Vec::from_slice(frame).map_err(|_| MacError::FrameTooLong)?;
        self.gp_reply.armed = Some((src_id, frame, offset_us));
        Ok(())
    }

    #[cfg(feature = "timed-tx")]
    fn disarm_gp_reply(&mut self) {
        self.gp_reply.armed = None;
    }

    #[cfg(feature = "timed-tx")]
    fn take_gp_reply_outcome(&mut self) -> Option<crate::gp_reply::GpReplyOutcome> {
        self.gp_reply.outcome.take()
    }

    /// The mock's receive wait completes in one poll; nothing to cut.
    fn data_indication_wait_cancel_safe(&self) -> bool {
        true
    }

    fn rx_retransmissions_rejected(&self) -> Option<u32> {
        self.rx_retransmissions_rejected
    }

    fn capabilities(&self) -> MacCapabilities {
        MacCapabilities {
            coordinator: true,
            router: true,
            hardware_security: false,
            max_payload: 102,
            tx_power_min: TxPower(-20),
            tx_power_max: TxPower(20),
        }
    }
}

// The mock MAC overrides all parent-side primitives (beacon response,
// association response, orphan response, Frame Pending, indirect delivery and
// MAC command events), so it can back a router/parent role in host tests.
impl crate::ParentMacDriver for MockMac {}
impl crate::sealed::SealedParent for MockMac {}

//! Minimal hardware boundary for an IEEE 802.15.4 radio.

use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

/// Maximum MAC frame length excluding the two-byte FCS.
pub const MAX_PHY_FRAME_LEN: usize = 125;

/// PHY-level operation failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyError {
    /// A single clear-channel assessment found the channel busy.
    ChannelBusy,
    /// The requested channel is invalid or unsupported.
    InvalidChannel,
    /// The frame exceeds the IEEE 802.15.4 PSDU limit.
    FrameTooLong,
    /// The received frame failed its FCS check.
    CrcFailed,
    /// The radio peripheral, DMA engine, or calibration failed.
    Hardware,
    /// The operation is not implemented by this PHY.
    Unsupported,
    /// A timed transmission ([`RadioPhy::transmit_at`]) could not start at
    /// its instant: the instant had passed, or lay further ahead than the
    /// PHY waits. Nothing was sent.
    #[cfg(feature = "timed-tx")]
    Missed,
}

/// Address filter programmed into PHYs with hardware filtering or auto-ACK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyAddressFilter {
    pub pan_id: PanId,
    pub short_address: ShortAddress,
    pub extended_address: IeeeAddress,
}

/// Optional hardware features exposed to the software MAC.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PhyCapabilities {
    /// Matching ACK-request frames are acknowledged by hardware.
    pub hardware_auto_ack: bool,
    /// The PHY can discard frames that do not match the configured addresses.
    pub hardware_address_filter: bool,
    /// Minimum supported transmit power in dBm.
    pub tx_power_min: i8,
    /// Maximum supported transmit power in dBm.
    pub tx_power_max: i8,
}

/// How a `hardware_auto_ack` parent PHY reports the Frame Pending decision
/// of the ACK it sent to each MAC Data Request ([`RadioPhy::POLL_ACK_REPORT`]).
///
/// The parent MAC reports a decision only for a poll that requested an ACK,
/// named this node exactly, arrived with the address filter on (not
/// promiscuous) and that [`crate::ack_pending::data_request_source`]
/// recognises. A mark that may be wrong, even in a race, makes a PHY
/// [`Self::Unknown`]: a value is never reported as known when it can be
/// wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PollAckReport {
    /// Every poll's decision is unknown (marks still hold frames back).
    Unknown,
    /// A marked poll was acknowledged with Frame Pending = 0; an unmarked
    /// poll may have had either.
    MarkedClear,
    /// Every such poll it delivers is marked exactly: marked FP = 0,
    /// unmarked FP = 1. A poll whose decision the PHY lost is dropped, not
    /// delivered.
    Exact,
}

/// Matching Imm-Ack observed for an acknowledged transmission.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AckResult {
    /// Frame Pending bit of the received ACK.
    pub frame_pending: bool,
}

/// MAC PIB transmit parameters handed to a [`crate::FullTx`] PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxParams {
    pub max_csma_backoffs: u8,
    pub min_be: u8,
    pub max_be: u8,
    /// Retransmissions after the first attempt when an ACK is requested.
    pub max_frame_retries: u8,
}

/// FCS-validated MAC bytes received from the PHY: `data[..len]` contains the
/// MAC header and payload without the two-byte FCS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyRxFrame {
    data: [u8; MAX_PHY_FRAME_LEN],
    /// Length (bits 6..0) and [`Self::acked_without_frame_pending`] (bit 7,
    /// [`ACKED_WITHOUT_FP`]): the flag costs no byte in every receive queue.
    len: u8,
    /// IEEE 802.15.4 LQI normalized to `0..=255` (larger is better); backends
    /// with another hardware scale convert first, see [`crate::lqi`].
    pub lqi: u8,
    /// [`crate::PlatformServices::monotonic_micros`] at the last octet
    /// (`timed-tx`, [`RadioPhy::TIMED_TX`] PHYs; 0 otherwise). [`Self::set`]
    /// and [`Self::set_len`] clear it, so the PHY records it after them.
    #[cfg(feature = "timed-tx")]
    pub rx_end_us: u32,
    #[cfg(feature = "rx-rssi")]
    pub rssi_dbm: i8,
}

/// Bit 7 of [`PhyRxFrame`]'s length byte: [`PhyRxFrame::acked_without_frame_pending`].
const ACKED_WITHOUT_FP: u8 = 0x80;
const _: () = assert!(MAX_PHY_FRAME_LEN < ACKED_WITHOUT_FP as usize);

impl PhyRxFrame {
    /// An empty frame for fixed-capacity queues and lab receive buffers.
    pub const EMPTY: Self = Self {
        data: [0; MAX_PHY_FRAME_LEN],
        len: 0,
        lqi: 0,
        #[cfg(feature = "timed-tx")]
        rx_end_us: 0,
        #[cfg(feature = "rx-rssi")]
        rssi_dbm: RSSI_UNKNOWN_DBM,
    };

    pub fn from_slice(data: &[u8], lqi: u8) -> Result<Self, PhyError> {
        if data.len() > MAX_PHY_FRAME_LEN {
            return Err(PhyError::FrameTooLong);
        }

        let mut frame = Self {
            data: [0; MAX_PHY_FRAME_LEN],
            len: data.len() as u8,
            lqi,
            #[cfg(feature = "timed-tx")]
            rx_end_us: 0,
            #[cfg(feature = "rx-rssi")]
            rssi_dbm: RSSI_UNKNOWN_DBM,
        };
        frame.data[..data.len()].copy_from_slice(data);
        Ok(frame)
    }

    /// Overwrite this frame in place with `data` and `lqi`.
    ///
    /// Used by [`RadioPhy::receive`] implementations to fill the caller's
    /// buffer without building a temporary frame. On error the frame is left
    /// unchanged.
    pub fn set(&mut self, data: &[u8], lqi: u8) -> Result<(), PhyError> {
        if data.len() > MAX_PHY_FRAME_LEN {
            return Err(PhyError::FrameTooLong);
        }
        self.data[..data.len()].copy_from_slice(data);
        self.len = data.len() as u8;
        self.lqi = lqi;
        #[cfg(feature = "timed-tx")]
        {
            self.rx_end_us = 0;
        }
        Ok(())
    }

    /// Writable storage for a PHY that copies its received bytes in pieces
    /// (for example word by word from a FIFO). Commit them with
    /// [`Self::set_len`].
    pub fn buffer_mut(&mut self) -> &mut [u8; MAX_PHY_FRAME_LEN] {
        &mut self.data
    }

    /// Commit `len` bytes previously written through [`Self::buffer_mut`].
    pub fn set_len(&mut self, len: usize, lqi: u8) -> Result<(), PhyError> {
        if len > MAX_PHY_FRAME_LEN {
            return Err(PhyError::FrameTooLong);
        }
        self.len = len as u8;
        self.lqi = lqi;
        #[cfg(feature = "timed-tx")]
        {
            self.rx_end_us = 0;
        }
        Ok(())
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.data[..self.len()]
    }

    pub fn len(&self) -> usize {
        usize::from(self.len & !ACKED_WITHOUT_FP)
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The frame is a MAC Data Request that the PHY's hardware or interrupt
    /// auto-ACK acknowledged with Frame Pending = 0 (`hardware_auto_ack`
    /// PHYs that report it). The child turned its receiver off after that
    /// ACK (IEEE 802.15.4-2015 6.7.3), so this poll must not be answered
    /// with a frame queued since: it waits for the next poll, see
    /// [`crate::MlmeDataRequestIndication::acked_without_frame_pending`].
    pub const fn acked_without_frame_pending(&self) -> bool {
        self.len & ACKED_WITHOUT_FP != 0
    }

    /// Record [`Self::acked_without_frame_pending`]. [`Self::set`] and
    /// [`Self::set_len`] clear it, so the PHY records it after them.
    pub fn set_acked_without_frame_pending(&mut self, acked_without: bool) {
        if acked_without {
            self.len |= ACKED_WITHOUT_FP;
        } else {
            self.len &= !ACKED_WITHOUT_FP;
        }
    }
}

/// Single-radio IEEE 802.15.4 hardware interface.
///
/// This trait deliberately excludes PIB state, CSMA-CA backoff policy, scan
/// protocol, association, polling, and frame retries. Those belong in the
/// shared software MAC. Platform clock, delay, and entropy remain a separate
/// [`crate::PlatformServices`] bound on that software MAC.
///
/// # Optional hardware offload and policy hooks
///
/// The transmit path is selected by the required [`RadioPhy::Tx`] marker
/// type. Every other item after the required methods has a default that
/// preserves the pure-software behaviour. They are associated types,
/// constants or provided methods, never runtime flags or `dyn` dispatch, so a
/// PHY compiles to exactly the path it selects. See
/// `docs/book/src/advanced/soft-mac-porting.md` for the porting contract.
pub trait RadioPhy {
    /// Transmit-path offload level: [`crate::SoftwareTx`] (software CSMA-CA,
    /// ACK wait and retries), [`crate::AckWaitTx`] or [`crate::FullTx`].
    ///
    /// The software MAC selects its transmit path by this type, so only the
    /// selected path is compiled and its future is exactly as large as that
    /// path needs.
    type Tx: crate::TxOffload;

    /// How long a poll waits for the parent's indirect frame after an ACK
    /// with Frame Pending set, in microseconds.
    const POLL_RESPONSE_WAIT_US: u32 = 30_000;

    /// Data-poll response window in microseconds: how long
    /// [`SoftMacCore`](crate::SoftMacCore)'s data poll listens after an ACK
    /// with Frame Pending set.
    ///
    /// Defaults to [`Self::POLL_RESPONSE_WAIT_US`]. A backend may expose a
    /// product-configured value; association polls keep the constant.
    fn poll_response_wait_us(&self) -> u32 {
        Self::POLL_RESPONSE_WAIT_US
    }

    /// After a short-source Data Request returns no frame, repeat the poll
    /// once with the extended source address.
    ///
    /// Some parents (EmberZNet) queue a Rejoin Response or Transport-Key by
    /// the child's EUI-64, which only an extended-source Data Request
    /// retrieves. The second poll costs airtime on every poll, so it is
    /// opt-in per backend.
    const POLL_EXTENDED_FALLBACK: bool = false;

    /// `phyTransmitPower` (dBm) that an `MLME-RESET` with default PIB
    /// restores. The IEEE default is 0 dBm; a backend whose product range
    /// was characterised at a different default overrides it. The value
    /// must be inside the PHY's advertised TX power range.
    const DEFAULT_TX_POWER_DBM: i8 = 0;

    /// Return the optional hardware features implemented by this PHY.
    fn capabilities(&self) -> PhyCapabilities;

    /// Perform exactly one CCA and transmit one MAC frame if the channel is
    /// clear.
    ///
    /// `frame` excludes the FCS; the PHY must append it. A busy CCA is
    /// reported as [`PhyError::ChannelBusy`] so the software MAC can apply its
    /// own backoff and retry policy.
    async fn try_transmit(&mut self, frame: &[u8]) -> Result<(), PhyError>;

    /// Send an immediate ACK without CCA.
    ///
    /// The PHY owns the turnaround-critical path and must begin transmission
    /// within the IEEE 802.15.4 ACK timing window. A backend with hardware
    /// auto-ACK may return [`PhyError::Unsupported`]; the software MAC must not
    /// call this method when `hardware_auto_ack` is true.
    async fn send_ack(&mut self, sequence: u8, frame_pending: bool) -> Result<(), PhyError>;

    /// Receive one valid MAC frame within `timeout_us` into `frame`.
    ///
    /// Returns `Ok(true)` when `frame` holds a received frame and `Ok(false)`
    /// on timeout. The bytes exclude the FCS; the PHY must validate it before
    /// returning. Fill `frame` in place ([`PhyRxFrame::set`] or
    /// [`PhyRxFrame::buffer_mut`] + [`PhyRxFrame::set_len`]); its contents are
    /// unspecified unless this returns `Ok(true)`. `frame` is the software
    /// MAC's retained-frame slot, so the received bytes are never copied
    /// through the stack. Dropping this future before completion must leave
    /// the radio usable by subsequent PHY operations.
    async fn receive(&mut self, timeout_us: u32, frame: &mut PhyRxFrame) -> Result<bool, PhyError>;

    /// Select an IEEE 802.15.4 channel.
    fn set_channel(&mut self, channel: u8) -> Result<(), PhyError>;

    /// Set transmit power in dBm.
    fn set_tx_power(&mut self, dbm: i8) -> Result<(), PhyError>;

    /// Perform energy detection for `duration_us`.
    ///
    /// The result follows the IEEE 802.15.4 ED scale: 0 is the receiver floor,
    /// 255 is the maximum detectable energy, and larger values always mean
    /// more channel energy.
    async fn energy_detect(&mut self, duration_us: u32) -> Result<u8, PhyError>;

    /// Configure or disable hardware address filtering and auto-ACK matching.
    ///
    /// Software-only implementations may ignore `filter` when both related
    /// capability flags are false.
    fn set_address_filter(&mut self, filter: Option<PhyAddressFilter>) -> Result<(), PhyError>;

    /// [`crate::AckWaitTx`]: one CCA + TX, then wait for the matching
    /// Imm-Ack in the ISR / radio core.
    ///
    /// Returns `Ok(Some(ack))` for the matching ACK, `Ok(None)` when the ACK
    /// window closed without one, and [`PhyError::ChannelBusy`] for a busy
    /// CCA. Non-ACK frames received inside the window must stay available to
    /// later [`Self::receive`] calls (and be acknowledged by the PHY when
    /// `hardware_auto_ack` is set).
    async fn try_transmit_acknowledged(
        &mut self,
        _frame: &[u8],
    ) -> Result<Option<AckResult>, PhyError> {
        Err(PhyError::Unsupported)
    }

    /// [`crate::FullTx`]: complete unslotted CSMA-CA and, when
    /// `ack_requested`, ACK wait with up to `params.max_frame_retries`
    /// retransmissions.
    ///
    /// Returns `Ok(Some(ack))` for an acknowledged frame, `Ok(None)` for a
    /// sent frame without an ACK request **or** when every retransmission
    /// went unacknowledged (the software MAC distinguishes the two by
    /// `ack_requested`), and [`PhyError::ChannelBusy`] for a channel-access
    /// failure after `params.max_csma_backoffs`.
    async fn transmit_offloaded(
        &mut self,
        _frame: &[u8],
        _ack_requested: bool,
        _params: TxParams,
    ) -> Result<Option<AckResult>, PhyError> {
        Err(PhyError::Unsupported)
    }

    /// Arm or clear the Frame Pending bit that a **hardware / ISR**
    /// auto-ACK sends in reply to a Data Request from `source`.
    ///
    /// Called by a parent-role [`crate::SoftMacCore`] only when
    /// `capabilities().hardware_auto_ack` is set; software-ACK PHYs receive
    /// the bit as the `frame_pending` argument of [`Self::send_ack`] instead.
    /// A PHY whose table is full returns [`PhyError::Hardware`].
    fn set_ack_frame_pending(
        &mut self,
        _source: &MacAddress,
        _pending: bool,
    ) -> Result<(), PhyError> {
        Err(PhyError::Unsupported)
    }

    /// Forget every armed Frame Pending source (MLME-RESET).
    fn clear_ack_frame_pending(&mut self) {}

    /// How exactly this `hardware_auto_ack` PHY's marks
    /// ([`PhyRxFrame::acked_without_frame_pending`]) report each poll's ACK
    /// decision, for [`crate::MlmeDataRequestIndication::ack_frame_pending`].
    /// The software ACK path knows its own decision and ignores it.
    const POLL_ACK_REPORT: PollAckReport = PollAckReport::Unknown;

    /// Whether [`Self::transmit_at`] is implemented and every received
    /// frame carries [`PhyRxFrame::rx_end_us`] (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    const TIMED_TX: bool = false;

    /// Transmit one MAC frame (without FCS) so that its first preamble
    /// symbol goes on air at `at_us`
    /// ([`crate::PlatformServices::monotonic_micros`] time), without CCA and
    /// without waiting for an ACK (`timed-tx`).
    ///
    /// Used for transmissions into a receive window the peer opens at a
    /// fixed offset after its own frame, e.g. a Green Power proxy answering
    /// a GPD's `rxAfterTx` GPDF (GP 1.1 A.1.5.2.1, gpTxOffset). Returns
    /// [`PhyError::Missed`] without transmitting when `at_us` has already
    /// passed by more than the PHY's start tolerance or lies further ahead
    /// than it is prepared to wait; the PHY documents both bounds.
    /// [`PhyError::ChannelBusy`] when the radio itself refused until that
    /// tolerance passed.
    #[cfg(feature = "timed-tx")]
    async fn transmit_at(&mut self, _frame: &[u8], _at_us: u32) -> Result<(), PhyError> {
        Err(PhyError::Unsupported)
    }

    /// Arm `frame` (a MAC frame without FCS) to start `offset_us` after the
    /// end of the next received frame [`crate::gp_reply::gpdf_triggers_reply`]
    /// accepts for `src_id`, from the radio's own interrupts (`timed-tx`).
    /// Replaces an armed frame.
    #[cfg(feature = "timed-tx")]
    fn arm_gp_reply(
        &mut self,
        _src_id: u32,
        _frame: &[u8],
        _offset_us: u32,
    ) -> Result<(), PhyError> {
        Err(PhyError::Unsupported)
    }

    /// Cancel an armed reply (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    fn disarm_gp_reply(&mut self) {}

    /// Outcome of the last triggered reply, once (`timed-tx`).
    #[cfg(feature = "timed-tx")]
    fn take_gp_reply_outcome(&mut self) -> Option<crate::gp_reply::GpReplyOutcome> {
        None
    }

    /// Hand over the next received frame the PHY still holds, without
    /// waiting; `false` when there is none.
    ///
    /// For PHYs that acknowledge by themselves and may hear a frame outside
    /// [`Self::receive`]: its sender will not repeat it. The software MAC
    /// empties the PHY with this when a transmission begins, before and after
    /// each of its attempts and before [`Self::sleep`], and keeps the frames
    /// in its own queue. After `false` the PHY acknowledges nothing until the
    /// next operation starts, unless that leaves its frames alone.
    fn take_received(&mut self, _frame: &mut PhyRxFrame) -> bool {
        false
    }

    /// Whether the frames of [`Self::take_received`] wait in a queue that
    /// outlasts every operation. The software MAC then leaves them there
    /// while its own queue is full of acknowledged ones, and on an always-on
    /// device until a scan begins.
    fn queues_received(&self) -> bool {
        false
    }

    /// Follow `macRxOnWhenIdle`: keep the receiver (and its ISR receive /
    /// auto-ACK path) armed between MAC operations when `enabled`.
    ///
    /// Called whenever the PIB attribute changes and with every full
    /// configuration (construction, reset, [`Self::wake`]). PHYs that only
    /// receive inside [`Self::receive`] keep the no-op default.
    fn set_rx_on_when_idle(&mut self, _enabled: bool) {}

    /// The software MAC gave a frame up: every CSMA-CA attempt it may make
    /// ended in [`PhyError::ChannelBusy`]. For a backend's counters only.
    fn channel_access_failed(&mut self) {}

    /// Put the transceiver into its lowest-power idle state between
    /// sleepy-device poll windows. The next PHY operation, or
    /// [`Self::wake`], must make it usable again.
    fn sleep(&mut self) -> Result<(), PhyError> {
        Ok(())
    }

    /// Restore clocks, calibration and radio state after [`Self::sleep`] or a
    /// retained low-power mode. The software MAC re-applies channel, TX
    /// power and address filter afterwards.
    fn wake(&mut self) -> Result<(), PhyError> {
        Ok(())
    }

    /// `phyTransmitPower` (dBm) that an `MLME-RESET` with default PIB
    /// restores on this instance: [`Self::DEFAULT_TX_POWER_DBM`] unless the
    /// PHY's runtime configuration (an RF front-end module) defines it.
    fn default_tx_power_dbm(&self) -> i8 {
        Self::DEFAULT_TX_POWER_DBM
    }
}

#[cfg(all(
    feature = "timed-tx",
    any(
        test,
        feature = "esp32c6",
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32s31"
    )
))]
#[inline(always)]
pub(crate) fn transmit_with_deadline(
    start_at_us: u32,
    late_us: u32,
    mut now: impl FnMut() -> u32,
    mut transmit: impl FnMut() -> Result<(), PhyError>,
) -> Result<(), PhyError> {
    // A deadline that passes while the radio refuses as busy is a channel
    // access failure, not a late caller: the two need different fixes.
    let mut refused = false;
    loop {
        if now().wrapping_sub(start_at_us) as i32 > late_us as i32 {
            return Err(if refused {
                PhyError::ChannelBusy
            } else {
                PhyError::Missed
            });
        }
        match transmit() {
            Err(PhyError::ChannelBusy) => {
                refused = true;
                core::hint::spin_loop();
            }
            result => return result,
        }
    }
}

/// RSSI reported for a received frame whose PHY does not measure it
/// (`rx-rssi`): [`PhyRxFrame::rssi_dbm`] and `MacFrame::rssi_dbm` carry the
/// received signal strength of the frame in dBm, or this value.
///
/// Measured by the ESP32-C6/H2/C5 PHY (the RSSI byte the radio stores in
/// place of the FCS), the CC26x2 PHY (the RF core's RX entry) and the EFR32
/// Series 2 PHY (the RX trailer through the HAL); every other backend reports
/// this value.
#[cfg(feature = "rx-rssi")]
pub const RSSI_UNKNOWN_DBM: i8 = -128;

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(feature = "timed-tx")]
    #[test]
    fn timed_transmit_rejects_late_first_attempt() {
        assert_eq!(
            transmit_with_deadline(1_000, 300, || 1_301, || panic!("transmitted late")),
            Err(PhyError::Missed)
        );
    }

    #[cfg(feature = "timed-tx")]
    #[test]
    fn timed_transmit_rechecks_deadline_after_busy() {
        use core::cell::Cell;

        let attempts = Cell::new(0);
        let clock_reads = Cell::new(0);
        let result = transmit_with_deadline(
            1_000,
            300,
            || {
                let reads = clock_reads.get();
                clock_reads.set(reads + 1);
                if reads == 0 { 1_300 } else { 1_301 }
            },
            || {
                attempts.set(attempts.get() + 1);
                if attempts.get() == 1 {
                    Err(PhyError::ChannelBusy)
                } else {
                    Ok(())
                }
            },
        );
        // The radio refused until the deadline: reported as a busy channel.
        assert_eq!(result, Err(PhyError::ChannelBusy));
        assert_eq!(attempts.get(), 1);
    }

    #[cfg(feature = "timed-tx")]
    #[test]
    fn timed_transmit_allows_boundary_across_clock_wrap_and_preserves_errors() {
        use core::cell::Cell;

        let start = u32::MAX - 100;
        let attempts = Cell::new(0);
        assert_eq!(
            transmit_with_deadline(
                start,
                300,
                || start.wrapping_add(300),
                || {
                    attempts.set(attempts.get() + 1);
                    if attempts.get() == 1 {
                        Err(PhyError::ChannelBusy)
                    } else {
                        Ok(())
                    }
                },
            ),
            Ok(())
        );
        assert_eq!(attempts.get(), 2);
        assert_eq!(
            transmit_with_deadline(start, 300, || start, || Err(PhyError::Hardware)),
            Err(PhyError::Hardware)
        );
    }

    #[test]
    fn received_frame_owns_fcs_free_bytes() {
        let frame = PhyRxFrame::from_slice(&[0x61, 0x88, 0x2a], 173).unwrap();
        assert_eq!(frame.as_slice(), [0x61, 0x88, 0x2a]);
        assert_eq!(frame.len(), 3);
        assert_eq!(frame.lqi, 173);
    }

    /// The FP = 0 flag shares the length byte: lengths stay exact up to the
    /// longest frame, and refilling the frame clears the flag.
    #[test]
    fn the_poll_ack_flag_rides_in_the_length_byte() {
        let poll = [0x63, 0x88, 0x42, 0x62, 0x1A, 0x00, 0x00, 0x5B, 0x3C, 0x04];
        let mut frame = PhyRxFrame::from_slice(&poll, 200).unwrap();
        assert!(!frame.acked_without_frame_pending());
        frame.set_acked_without_frame_pending(true);
        assert!(frame.acked_without_frame_pending());
        assert_eq!(frame.as_slice(), poll);
        assert_eq!(frame.len(), poll.len());
        frame.set(&[0u8; MAX_PHY_FRAME_LEN], 10).unwrap();
        assert!(!frame.acked_without_frame_pending());
        frame.set_acked_without_frame_pending(true);
        assert_eq!(frame.len(), MAX_PHY_FRAME_LEN);
        frame.set_len(0, 0).unwrap();
        assert!(frame.is_empty() && !frame.acked_without_frame_pending());
        frame.set_acked_without_frame_pending(true);
        assert!(frame.is_empty());
        frame.set_acked_without_frame_pending(false);
        assert!(!frame.acked_without_frame_pending());
        // No byte for the flag: data, length and LQI only (receive queues
        // hold many frames; a TLSR8258 stack gate caught one more byte).
        if !cfg!(feature = "rx-rssi") && !cfg!(feature = "timed-tx") {
            assert_eq!(core::mem::size_of::<PhyRxFrame>(), MAX_PHY_FRAME_LEN + 2);
        }
    }

    #[test]
    fn received_frame_is_filled_in_place() {
        let mut frame = PhyRxFrame::from_slice(&[1, 2, 3, 4], 9).unwrap();
        frame.set(&[0x61, 0x88], 200).unwrap();
        assert_eq!((frame.as_slice(), frame.lqi), (&[0x61, 0x88][..], 200));
        assert_eq!(
            frame.set(&[0; MAX_PHY_FRAME_LEN + 1], 0),
            Err(PhyError::FrameTooLong)
        );
        assert_eq!((frame.as_slice(), frame.lqi), (&[0x61, 0x88][..], 200));

        frame.buffer_mut()[..3].copy_from_slice(&[7, 8, 9]);
        frame.set_len(3, 50).unwrap();
        assert_eq!((frame.as_slice(), frame.lqi), (&[7, 8, 9][..], 50));
        assert_eq!(
            frame.set_len(MAX_PHY_FRAME_LEN + 1, 0),
            Err(PhyError::FrameTooLong)
        );
    }

    #[test]
    fn received_frame_rejects_psdu_larger_than_125_bytes() {
        assert_eq!(
            PhyRxFrame::from_slice(&[0; MAX_PHY_FRAME_LEN + 1], 0),
            Err(PhyError::FrameTooLong)
        );
    }
}

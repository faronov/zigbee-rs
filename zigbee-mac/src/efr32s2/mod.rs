//! EFR32 Series 2 (EFR32MG21 / MG22 / MG24) [`RadioPhy`] for [`SoftMacCore`].
//!
//! The radio itself is `efr32s2_hal::radio`: a pure-Rust driver that programs
//! RAC/FRC/MODEM/AGC/SYNTH/BUFC directly from GSDK-verified register values
//! and replaces RAIL's sequencer microcode with CPU code. No RAIL library or
//! vendor blob is linked. This module only adapts that driver to the shared
//! software MAC:
//!
//! - **TX** — [`AckWaitTx`]: one CCA, TX and the ACK wait per attempt
//!   (`Radio::transmit_cca`); CSMA-CA backoff and retries stay in
//!   `SoftMacCore`.
//! - **ACK** — the HAL owns the Imm-Ack, so the PHY reports
//!   `hardware_auto_ack`:
//!   - end devices: the HAL acknowledges matching frames while
//!     [`RadioPhy::receive`] polls it (RX→TX turnaround ≈ 85 µs on xG22),
//!     always with Frame Pending clear;
//!   - parents ([`Efr32s2RouterMac`], HAL feature `isr-ack`): the `FRC`
//!     RX-done interrupt acknowledges every frame addressed to us within
//!     the turnaround window, also while the stack is busy elsewhere, and
//!     sets Frame Pending in the ACK to a Data Request whose source is in
//!     the HAL source-match table that `SoftMacCore` arms through
//!     [`RadioPhy::set_ack_frame_pending`] (single Frame Pending owner:
//!     [`Efr32s2RouterRole`] has no software pending table). A poll it
//!     acknowledged with FP = 0 reaches the MAC marked as such
//!     ([`PhyRxFrame::acked_without_frame_pending`]), so a frame queued
//!     after that ACK waits for the child's next poll.
//! - **RX** — polled from the executor (`yield_now`) inside the receive
//!   window. With `isr-ack` the interrupt also drops ACKs, frames for
//!   other nodes and frames it could not acknowledge in time, which keeps
//!   the (2 KiB) RX buffer drained between receive windows.
//! - **AES** — xG22: hardware only (`aes`, CRYPTOACC). The composition
//!   root installs the engine with `install_aes_engine` (on-silicon KAT);
//!   without it every CCM*/MMO request fails. No software AES is linked.
//!   xG21/xG24: software AES (`zigbee-crypto`) until the Secure Engine
//!   backends (branches `aes-hw-efr32mg21`/`-mg24`) are hardware-proven.
//!
//! Validation: on EFR32MG22 (WSTK + BRD4183A) the sleepy sensor joins ZHA,
//! is interviewed and reports through this PHY. On EFR32MG21 (Home Assistant
//! Connect ZBT-1) the HAL is lab-tested: raw TX/RX, beacons, CCA/ED and ACK
//! exchange with the ZHA coordinator.
//!
//! The board/product selects the default `phyTransmitPower` with the const
//! parameter of [`Efr32s2RadioPhy`] (e.g. a 20 dBm-capable xG21 module that
//! is certified for less).

#[cfg(feature = "efr32mg22")]
mod aes;

#[cfg(feature = "efr32mg22")]
pub use aes::{Efr32s2Aes128, Efr32s2AesError};

use efr32s2_hal::radio::{self, AckFilter, FpAddress, FpError, Radio, RadioError, RadioToken};
use embassy_futures::yield_now;
use embassy_time::{Duration, Instant, Timer};

use crate::pib::{MacPib, PibAttribute, PibValue};
use crate::{
    AckResult, AckWaitTx, MAX_PHY_FRAME_LEN, MacError, MacRole, Parent, PhyAddressFilter,
    PhyCapabilities, PhyError, PhyRxFrame, PlatformServices, RadioPhy, SoftMacCore,
};
use zigbee_types::{IeeeAddress, MacAddress};

const _: () = assert!(radio::MAX_FRAME == MAX_PHY_FRAME_LEN);

/// EFR32 Series 2 radio adapted to [`RadioPhy`].
///
/// `DEFAULT_TX_DBM` is the product's `phyTransmitPower` after construction
/// and after every MLME-RESET; it must lie in
/// [`radio::TX_POWER_RANGE_DBM`] (checked at compile time).
pub struct Efr32s2RadioPhy<const DEFAULT_TX_DBM: i8 = 0> {
    radio: Radio,
    ieee: IeeeAddress,
    rx_on_when_idle: bool,
    /// Set by [`RadioPhy::sleep`]; [`RadioPhy::wake`] then re-initializes
    /// the radio, which EM2 requires.
    asleep: bool,
    /// Most recent HAL error other than `NoAck`/`ChannelBusy` (diagnostics).
    last_error: Option<RadioError>,
    /// `RxRecoveries::restarts` that were logged.
    rx_restarts: u32,
    /// Hardware AES engine ([`Efr32s2RadioPhy::install_aes_engine`]); the
    /// only AES this PHY provides.
    #[cfg(all(feature = "efr32mg22", target_arch = "arm", target_os = "none"))]
    aes: Option<efr32s2_hal::crypto::AesEngine>,
}

/// The EFR32 Series 2 MAC: the shared software MAC over [`Efr32s2RadioPhy`].
pub type Efr32s2SoftMac<const DEFAULT_TX_DBM: i8 = 0> =
    SoftMacCore<Efr32s2RadioPhy<DEFAULT_TX_DBM>>;

/// Parent role of an EFR32 Series 2 router: eight queued MAC command events
/// and eight concurrent Association Response transactions. No software
/// Frame Pending table: the HAL source-match table
/// ([`radio::FP_TABLE_LEN`] short + extended addresses) is the only owner.
pub type Efr32s2RouterRole = Parent<8, 8, 0>;

/// Retained-RX depth of an always-on EFR32 Series 2 router: it hears child
/// and neighbour traffic between runtime receive calls.
pub const EFR32S2_ROUTER_PENDING_RX: usize = 8;

/// The EFR32 Series 2 router MAC: the shared software MAC in the parent role
/// over the interrupt-ACK PHY (HAL feature `isr-ack`).
pub type Efr32s2RouterMac<const DEFAULT_TX_DBM: i8 = 0> =
    SoftMacCore<Efr32s2RadioPhy<DEFAULT_TX_DBM>, Efr32s2RouterRole, EFR32S2_ROUTER_PENDING_RX>;

/// The factory IEEE address of this die, over-the-air byte order.
///
/// xG24: EmberZNet's precedence (`efr32s2_hal::devinfo::ieee_address`): the
/// `MFG_CUSTOM_EUI_64` token when programmed, else DEVINFO, so a stick
/// moved from its stock EmberZNet NCP keeps the coordinator IEEE its
/// devices know as the Trust Center. xG21/xG22 keep the DEVINFO EUI-64
/// their deployed images were commissioned with (switching would move the
/// IEEE of a unit with a custom token and reset its network state).
pub fn factory_ieee() -> IeeeAddress {
    #[cfg(feature = "efr32mg24")]
    {
        efr32s2_hal::devinfo::ieee_address().0
    }
    #[cfg(not(feature = "efr32mg24"))]
    {
        efr32s2_hal::devinfo::eui64()
    }
}

impl<const D: i8> Efr32s2RadioPhy<D> {
    /// Program the 802.15.4 PHY. The HFXO must already be running.
    ///
    /// Returns [`PhyError::Hardware`] if the radio does not come up.
    pub fn new(token: RadioToken) -> Result<Self, PhyError> {
        let radio = token.init().map_err(map_radio_error)?;
        Ok(Self {
            radio,
            ieee: factory_ieee(),
            rx_on_when_idle: false,
            asleep: false,
            last_error: None,
            rx_restarts: 0,
            #[cfg(all(feature = "efr32mg22", target_arch = "arm", target_os = "none"))]
            aes: None,
        })
    }

    /// The node's factory IEEE address ([`factory_ieee`]), over-the-air
    /// byte order.
    pub fn extended_address(&self) -> IeeeAddress {
        self.ieee
    }

    /// Counters of the interrupt Imm-Ack path (all zero without `isr-ack`).
    pub fn ack_stats(&self) -> radio::AckStats {
        self.radio.ack_stats()
    }

    /// Radio debug counters.
    pub fn radio_stats(&self) -> radio::RadioStats {
        self.radio.stats()
    }

    /// Most recent hardware-level radio error (not `NoAck`/`ChannelBusy`)
    /// and the current radio state machine state, for diagnostics.
    pub fn last_error(&self) -> (Option<RadioError>, radio::RacState) {
        (self.last_error, self.radio.rac_state())
    }

    fn fail(&mut self, error: RadioError) -> PhyError {
        if !matches!(error, RadioError::NoAck | RadioError::ChannelBusy) {
            self.last_error = Some(error);
            log::warn!(
                "efr32s2: {:?} (rac {:?}, synth {:?})",
                error,
                self.radio.rac_state(),
                radio::synth_diag()
            );
        }
        map_radio_error(error)
    }

    fn ensure_rx(&mut self) -> Result<(), PhyError> {
        if self.radio.is_rx_on() {
            Ok(())
        } else {
            self.radio.rx_on().map_err(|e| self.fail(e))
        }
    }

    /// Drop out of RX after an operation unless `macRxOnWhenIdle` is set.
    fn settle(&mut self) {
        let restarts = radio::rx_recoveries().restarts;
        if restarts != self.rx_restarts {
            self.rx_restarts = restarts;
            log::warn!("efr32s2: receiver hung, started again ({})", restarts);
        }
        if !self.rx_on_when_idle {
            self.radio.idle();
        }
    }
}

/// Initial PIB with the board TX power. A macro rather than a helper so the
/// PIB is built in place in the out-of-line constructors (a by-value
/// `Result<MacPib>` return costs a frame copy).
macro_rules! initial_pib {
    ($phy:expr, $d:expr) => {{
        const {
            assert!(
                $d >= radio::TX_POWER_RANGE_DBM.0 && $d <= radio::TX_POWER_RANGE_DBM.1,
                "default TX power outside the chip's PA range"
            )
        };
        let mut pib = MacPib::new($phy.ieee, 0, 0);
        pib.set(PibAttribute::PhyTransmitPower, PibValue::I8($d))
            .map_err(|_| MacError::InvalidParameter)?;
        pib
    }};
}

impl<const D: i8> Efr32s2RadioPhy<D> {
    /// Wrap in the shared software MAC. Kept out of line so the PHY and the
    /// MAC are not both live in the caller's frame.
    #[inline(never)]
    pub fn into_soft_mac(self) -> Result<Efr32s2SoftMac<D>, MacError> {
        let pib = initial_pib!(self, D);
        SoftMacCore::new(self, pib)
    }

    /// Wrap in the shared software MAC in a parent role, normally
    /// [`Efr32s2RouterMac`]. Kept out of line like
    /// [`Efr32s2RadioPhy::into_soft_mac`]. Needs the HAL's `isr-ack`
    /// feature (checked at compile time): a parent's Imm-Acks must carry
    /// Frame Pending and go out while the stack is busy.
    #[inline(never)]
    pub fn into_parent_mac<R: MacRole, const RX: usize>(
        self,
    ) -> Result<SoftMacCore<Self, R, RX>, MacError> {
        const {
            assert!(
                radio::ISR_ACK,
                "an EFR32 Series 2 parent MAC needs efr32s2-hal/isr-ack"
            )
        };
        let pib = initial_pib!(self, D);
        SoftMacCore::new_custom(self, pib)
    }
}

impl<const D: i8> RadioPhy for Efr32s2RadioPhy<D> {
    type Tx = AckWaitTx;

    /// Board-selected `phyTransmitPower` after construction and every
    /// MLME-RESET (the HAL itself powers up at 0 dBm).
    const DEFAULT_TX_POWER_DBM: i8 = D;

    /// EmberZNet parents may hold the indirect frame behind other traffic;
    /// same value as the hardware-proven nRF and PHY62x2 backends.
    const POLL_RESPONSE_WAIT_US: u32 = 1_500_000;
    /// EmberZNet parents queue Rejoin Response / Transport-Key by EUI-64.
    const POLL_EXTENDED_FALLBACK: bool = true;

    /// The `isr-ack` interrupt queues every Data Request it acknowledged
    /// with its ACK's Frame Pending bit (a frame it could not acknowledge in
    /// time is dropped, never delivered). Parents require `isr-ack`.
    const POLL_ACK_REPORT: crate::PollAckReport = if radio::ISR_ACK {
        crate::PollAckReport::Exact
    } else {
        crate::PollAckReport::Unknown
    };

    fn capabilities(&self) -> PhyCapabilities {
        PhyCapabilities {
            hardware_auto_ack: true,
            hardware_address_filter: false,
            tx_power_min: radio::TX_POWER_RANGE_DBM.0,
            tx_power_max: radio::TX_POWER_RANGE_DBM.1,
        }
    }

    async fn try_transmit(&mut self, frame: &[u8]) -> Result<(), PhyError> {
        // `transmit_cca` only waits for an ACK when the frame requests one;
        // the software MAC calls this path for frames that do not.
        let result = self.radio.transmit_cca(frame).map(|_| ());
        self.settle();
        result.map_err(|e| self.fail(e))
    }

    async fn try_transmit_acknowledged(
        &mut self,
        frame: &[u8],
    ) -> Result<Option<AckResult>, PhyError> {
        match self.radio.transmit_cca(frame) {
            Ok(outcome) => {
                let ack = outcome
                    .ack_frame_pending
                    .map(|frame_pending| AckResult { frame_pending });
                // A Frame Pending ACK is followed by a receive window: keep
                // the receiver on so the indirect frame is not missed.
                if !matches!(
                    ack,
                    Some(AckResult {
                        frame_pending: true
                    })
                ) {
                    self.settle();
                }
                Ok(ack)
            }
            Err(RadioError::NoAck) => {
                self.settle();
                Ok(None)
            }
            Err(error) => {
                self.settle();
                Err(self.fail(error))
            }
        }
    }

    /// Never called: the HAL owns the Imm-Ack (`hardware_auto_ack`).
    async fn send_ack(&mut self, _sequence: u8, _frame_pending: bool) -> Result<(), PhyError> {
        Err(PhyError::Unsupported)
    }

    async fn receive(&mut self, timeout_us: u32, frame: &mut PhyRxFrame) -> Result<bool, PhyError> {
        self.ensure_rx()?;
        let deadline = Instant::now() + Duration::from_micros(u64::from(timeout_us));
        loop {
            if let Some(rx) = self.radio.receive(frame.buffer_mut()) {
                frame.set_len(rx.len, rx.lqi)?;
                // The HAL's per-frame RSSI (the RX trailer, dBm): reported to
                // a ZRHP host with every indication (`rx-rssi`).
                crate::rx_rssi!(frame, rx.rssi_dbm);
                frame.set_acked_without_frame_pending(rx.acked_without_frame_pending);
                return Ok(true);
            }
            if Instant::now() >= deadline {
                self.settle();
                return Ok(false);
            }
            yield_now().await;
        }
    }

    fn set_channel(&mut self, channel: u8) -> Result<(), PhyError> {
        if self.radio.channel() == channel {
            return Ok(());
        }
        self.radio.set_channel(channel).map_err(|e| self.fail(e))
    }

    fn set_tx_power(&mut self, dbm: i8) -> Result<(), PhyError> {
        self.radio.set_tx_power_ddbm(i16::from(dbm) * 10);
        Ok(())
    }

    async fn energy_detect(&mut self, duration_us: u32) -> Result<u8, PhyError> {
        let rssi = self
            .radio
            .energy_detect(duration_us)
            .map_err(|e| self.fail(e))?;
        self.settle();
        Ok(rssi.map_or(0, crate::lqi::from_rssi_dbm))
    }

    fn set_address_filter(&mut self, filter: Option<PhyAddressFilter>) -> Result<(), PhyError> {
        self.radio.set_ack_filter(ack_filter(filter));
        Ok(())
    }

    /// Arm/clear the HAL source-match table the `isr-ack` interrupt reads.
    /// A full table is [`PhyError::Hardware`] (the core reports
    /// `TransactionOverflow`); without `isr-ack` the PHY has no table.
    fn set_ack_frame_pending(
        &mut self,
        source: &MacAddress,
        pending: bool,
    ) -> Result<(), PhyError> {
        let address = match *source {
            MacAddress::Short(_, short) => FpAddress::Short(short.0),
            MacAddress::Extended(_, ieee) => FpAddress::Extended(u64::from_le_bytes(ieee)),
        };
        self.radio
            .set_frame_pending(address, pending)
            .map_err(|error| match error {
                FpError::TableFull => PhyError::Hardware,
                FpError::InvalidAddress | FpError::Unsupported => PhyError::Unsupported,
            })
    }

    fn clear_ack_frame_pending(&mut self) {
        self.radio.clear_frame_pending();
    }

    fn set_rx_on_when_idle(&mut self, enabled: bool) {
        self.rx_on_when_idle = enabled;
        if enabled {
            // A failure here resurfaces on the next receive or transmit.
            let _ = self.radio.rx_on();
        } else {
            self.radio.idle();
        }
    }

    /// Radio idle. The platform may then enter EM2; [`RadioPhy::wake`]
    /// must run before the next radio operation.
    fn sleep(&mut self) -> Result<(), PhyError> {
        self.radio.idle();
        self.asleep = true;
        Ok(())
    }

    /// Re-initialize the radio after [`RadioPhy::sleep`] (`Radio::resume`,
    /// about 95 µs on xG22). EM2 keeps the PHY register file but the
    /// receiver stays dead without it (lab gate `s2-em2`); the VCO
    /// calibration cache, channel and TX power are kept.
    fn wake(&mut self) -> Result<(), PhyError> {
        if self.asleep {
            self.radio.resume().map_err(|e| self.fail(e))?;
            self.asleep = false;
        }
        if self.rx_on_when_idle {
            self.radio.rx_on().map_err(|e| self.fail(e))?;
        }
        Ok(())
    }
}

/// xG21/xG24: software AES until a Secure Engine backend is hardware-proven.
#[cfg(any(feature = "efr32mg21", feature = "efr32mg24"))]
impl<const D: i8> zigbee_crypto::ForwardAesProvider for Efr32s2RadioPhy<D> {}

impl<const D: i8> PlatformServices for Efr32s2RadioPhy<D> {
    fn monotonic_micros(&self) -> u32 {
        Instant::now().as_micros() as u32
    }

    async fn delay_micros(&mut self, duration_us: u32) {
        Timer::after_micros(u64::from(duration_us)).await;
    }

    /// xG24: Secure Engine TRNG; xG21/xG22: none (never the xorshift).
    fn fill_random(&mut self, output: &mut [u8]) -> Result<(), MacError> {
        fill_random(output)
    }
}

fn ack_filter(filter: Option<PhyAddressFilter>) -> AckFilter {
    match filter {
        None => AckFilter::default(),
        Some(f) => AckFilter {
            pan_id: Some(f.pan_id.0),
            // 0xFFFE: no short address yet; 0xFFFF: broadcast, never ACKed.
            short_address: (f.short_address.0 < 0xFFFE).then_some(f.short_address.0),
            extended_address: Some(u64::from_le_bytes(f.extended_address)),
        },
    }
}

fn map_radio_error(error: RadioError) -> PhyError {
    match error {
        RadioError::Unsupported => PhyError::Unsupported,
        RadioError::InvalidChannel => PhyError::InvalidChannel,
        RadioError::FrameTooLong => PhyError::FrameTooLong,
        RadioError::ChannelBusy => PhyError::ChannelBusy,
        RadioError::Shutdown
        | RadioError::SynthLock
        | RadioError::TxTimeout
        | RadioError::NoAck => PhyError::Hardware,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use efr32s2_hal::radio::needs_ack;
    use zigbee_types::{PanId, ShortAddress};

    fn filter(short: u16) -> AckFilter {
        ack_filter(Some(PhyAddressFilter {
            pan_id: PanId(0x5A3C),
            short_address: ShortAddress(short),
            extended_address: [0x0F, 0x0E, 0x0D, 0xFE, 0xFF, 0x81, 0x8E, 0x58],
        }))
    }

    #[test]
    fn promiscuous_filter_acknowledges_nothing() {
        let data = [0x61, 0x88, 0x10, 0x3C, 0x5A, 0x34, 0x12, 0x00, 0x00];
        assert!(!needs_ack(&data, &ack_filter(None)));
    }

    #[test]
    fn short_and_extended_destinations_are_acknowledged() {
        let to_short = [0x61, 0x88, 0x10, 0x3C, 0x5A, 0x34, 0x12, 0x00, 0x00];
        assert!(needs_ack(&to_short, &filter(0x1234)));
        assert!(!needs_ack(&to_short, &filter(0x4321)));

        // Association response style: extended destination, intra-PAN.
        let to_ext = [
            0x63, 0xCC, 0x11, 0x3C, 0x5A, 0x0F, 0x0E, 0x0D, 0xFE, 0xFF, 0x81, 0x8E, 0x58,
        ];
        assert!(needs_ack(&to_ext, &filter(0xFFFE)));
    }

    #[test]
    fn unassigned_short_address_is_never_matched() {
        let to_fffe = [0x61, 0x88, 0x10, 0x3C, 0x5A, 0xFE, 0xFF, 0x00, 0x00];
        assert!(!needs_ack(&to_fffe, &filter(0xFFFE)));
    }

    #[test]
    fn router_mac_is_a_hardware_ack_parent() {
        fn parent<T: crate::ParentMacDriver>() {}
        parent::<Efr32s2RouterMac<10>>();
    }

    #[test]
    fn radio_errors_map_to_phy_errors() {
        assert_eq!(
            map_radio_error(RadioError::ChannelBusy),
            PhyError::ChannelBusy
        );
        assert_eq!(
            map_radio_error(RadioError::Unsupported),
            PhyError::Unsupported
        );
        assert_eq!(map_radio_error(RadioError::SynthLock), PhyError::Hardware);
    }
}

// Entropy source per die (appended so the lines above, which end up in log
// and panic locations of the MG21/MG22 images, keep their numbers).

/// The HAL's xorshift is not cryptographic, and xG21/xG22 have no TRNG
/// driver yet: entropy is unavailable and callers fail explicitly.
#[cfg(not(feature = "efr32mg24"))]
#[inline(always)]
fn fill_random(_output: &mut [u8]) -> Result<(), MacError> {
    Err(MacError::Unsupported)
}

/// xG24: the Secure Engine TRNG over the SE mailbox (not yet run on
/// hardware); a mailbox error is reported, never replaced.
#[cfg(feature = "efr32mg24")]
fn fill_random(output: &mut [u8]) -> Result<(), MacError> {
    efr32s2_hal::se::fill_random(output).map_err(map_se_error)
}

/// Secure Engine TRNG failures as MAC errors. `Unsupported` stays reserved
/// for a build without an SE (the platform contract for "no entropy
/// source"). An SE that does not answer, refuses the mailbox or has a
/// poisoned mailbox is a hardware fault (`RadioError`, as a failed TRNG on
/// the CC26x2 backend); a non-OK SE result (refused command, failed health
/// test) is a failed security service; a mailbox held by another caller
/// is transient (`Other`). Whether a poisoned mailbox ends in a reset is
/// the product's policy (`efr32s2_hal::se::is_poisoned`).
#[cfg(feature = "efr32mg24")]
fn map_se_error(error: efr32s2_hal::se::SeError) -> MacError {
    use efr32s2_hal::se::SeError;
    match error {
        SeError::Busy => MacError::Other,
        SeError::Timeout | SeError::Poisoned | SeError::MailboxError => MacError::RadioError,
        SeError::Response(_) => MacError::SecurityError,
        SeError::Unavailable => MacError::Unsupported,
    }
}

#[cfg(all(test, feature = "efr32mg24"))]
mod se_tests {
    use super::*;
    use efr32s2_hal::se::SeError;

    #[test]
    fn se_errors_map_to_specific_mac_errors() {
        assert_eq!(map_se_error(SeError::Busy), MacError::Other);
        assert_eq!(map_se_error(SeError::Timeout), MacError::RadioError);
        assert_eq!(map_se_error(SeError::Poisoned), MacError::RadioError);
        assert_eq!(map_se_error(SeError::MailboxError), MacError::RadioError);
        assert_eq!(map_se_error(SeError::Response(5)), MacError::SecurityError);
        assert_eq!(map_se_error(SeError::Unavailable), MacError::Unsupported);
    }

    #[test]
    fn host_build_reports_no_entropy_source_and_publishes_nothing() {
        let mut out = [0xAAu8; 18];
        assert_eq!(fill_random(&mut out), Err(MacError::Unsupported));
        assert_eq!(out, [0; 18]);
    }
}

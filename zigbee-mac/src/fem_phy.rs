//! [`RadioPhy`] decorator for a PHY behind an RF front-end module.
//!
//! [`FemPhy`] keeps every value the stack exchanges with the PHY
//! antenna-referred ([`crate::fem`]) and brackets the PHY's operations with
//! the front end's power line; the platform's pin control is a
//! [`FemControl`] (nRF52: `nrf::NrfFem`).
//!
//! The decorator never switches the PA or LNA around a transmission, not
//! even a failed one: when an operation returns, the PHY may already be
//! receiving again (an ISR PHY restarts its receiver before the task sees
//! `ChannelBusy`), and a front end shut at that point leaves it deaf until
//! the next receiver start. A PHY that cuts a transmission short drops the
//! lines itself, between stopping the radio and restarting it.

use crate::fem::{FemParams, TxPowerSplit, split_tx_power};
use crate::pib::MacPib;
use crate::{
    AckResult, MacError, PhyAddressFilter, PhyCapabilities, PhyError, PhyRxFrame, PibAttribute,
    PibValue, PlatformServices, RadioPhy, TxParams,
};
use zigbee_crypto::ForwardAesProvider;
use zigbee_types::{IeeeAddress, MacAddress};

/// Pin control of one front-end module on the PHY `P`.
pub trait FemControl<P> {
    /// Transmit power steps of the radio (dBm), ascending.
    const TX_POWER_STEPS: &'static [i8];
    /// Units of [`RadioPhy::energy_detect`] per dB.
    const ED_UNITS_PER_DB: u8;

    fn params(&self) -> &FemParams;
    /// PHY-specific wiring (Imm-Ack PA enable, CCA threshold).
    fn attach(&mut self, phy: &mut P);
    /// Undo [`Self::attach`].
    fn detach(&mut self, phy: &mut P);
    /// The transmit power split the PHY was just asked to apply.
    fn tx_power_split(&mut self, split: TxPowerSplit);
    /// Assert the front end's power line (radio about to be used).
    /// Idempotent; PA and LNA stay under hardware control.
    fn power_up(&mut self);
    /// PA and LNA off, power line released. The radio is idle.
    fn power_down(&mut self);
}

/// A PHY with an attached front-end module (see the module docs).
pub struct FemPhy<P: RadioPhy, F: FemControl<P>> {
    pub(crate) phy: P,
    pub(crate) fem: F,
}

impl<P: RadioPhy, F: FemControl<P>> FemPhy<P, F> {
    /// Attach `fem` to `phy`, with the radio at the split of the default
    /// output: no transmission, however early, leaves the PA at the PHY's
    /// own start-up power.
    pub fn new(mut phy: P, mut fem: F) -> Self {
        fem.attach(&mut phy);
        let split = split_tx_power(
            fem.params().default_output_dbm,
            fem.params(),
            F::TX_POWER_STEPS,
        );
        // A PHY that refuses its own step reports it again, as an error,
        // when the MAC applies its PIB before the first operation.
        let _ = phy.set_tx_power(split.radio_dbm);
        Self { phy, fem }
    }

    pub fn inner(&self) -> &P {
        &self.phy
    }

    pub fn inner_mut(&mut self) -> &mut P {
        &mut self.phy
    }

    pub fn fem(&self) -> &F {
        &self.fem
    }

    /// MAC PIB starting at the front end's default (antenna-referred)
    /// output.
    #[cfg_attr(not(any(feature = "nrf52840", feature = "nrf52833")), allow(dead_code))]
    pub(crate) fn initial_pib(&self, ieee: IeeeAddress, seed: u32) -> Result<MacPib, MacError> {
        let mut pib = MacPib::new(ieee, seed as u8, (seed >> 8) as u8);
        pib.set(
            PibAttribute::PhyTransmitPower,
            PibValue::I8(self.fem.params().default_output_dbm),
        )
        .map_err(|_| MacError::InvalidParameter)?;
        Ok(pib)
    }
}

impl<P: RadioPhy, F: FemControl<P>> Drop for FemPhy<P, F> {
    fn drop(&mut self) {
        self.fem.detach(&mut self.phy);
    }
}

impl<P: RadioPhy, F: FemControl<P>> RadioPhy for FemPhy<P, F> {
    type Tx = P::Tx;

    const POLL_RESPONSE_WAIT_US: u32 = P::POLL_RESPONSE_WAIT_US;
    const POLL_EXTENDED_FALLBACK: bool = P::POLL_EXTENDED_FALLBACK;
    const DEFAULT_TX_POWER_DBM: i8 = P::DEFAULT_TX_POWER_DBM;
    const POLL_ACK_REPORT: crate::PollAckReport = P::POLL_ACK_REPORT;
    #[cfg(feature = "timed-tx")]
    const TIMED_TX: bool = P::TIMED_TX;

    fn poll_response_wait_us(&self) -> u32 {
        self.phy.poll_response_wait_us()
    }

    /// The PHY's capabilities with the antenna-referred TX power range.
    fn capabilities(&self) -> PhyCapabilities {
        let (tx_power_min, tx_power_max) = self.fem.params().output_range(F::TX_POWER_STEPS);
        PhyCapabilities {
            tx_power_min,
            tx_power_max,
            ..self.phy.capabilities()
        }
    }

    fn default_tx_power_dbm(&self) -> i8 {
        self.fem.params().default_output_dbm
    }

    async fn try_transmit(&mut self, frame: &[u8]) -> Result<(), PhyError> {
        self.fem.power_up();
        self.phy.try_transmit(frame).await
    }

    async fn send_ack(&mut self, sequence: u8, frame_pending: bool) -> Result<(), PhyError> {
        self.fem.power_up();
        self.phy.send_ack(sequence, frame_pending).await
    }

    async fn receive(&mut self, timeout_us: u32, frame: &mut PhyRxFrame) -> Result<bool, PhyError> {
        self.fem.power_up();
        self.phy.receive(timeout_us, frame).await
    }

    fn set_channel(&mut self, channel: u8) -> Result<(), PhyError> {
        self.phy.set_channel(channel)
    }

    /// `dbm` is the antenna output: capped and split between radio and PA.
    fn set_tx_power(&mut self, dbm: i8) -> Result<(), PhyError> {
        let split = split_tx_power(dbm, self.fem.params(), F::TX_POWER_STEPS);
        self.fem.tx_power_split(split);
        self.phy.set_tx_power(split.radio_dbm)
    }

    /// Antenna-referred energy: the LNA gain removed. Saturated readings
    /// (255) stay saturated.
    async fn energy_detect(&mut self, duration_us: u32) -> Result<u8, PhyError> {
        self.fem.power_up();
        let energy = self.phy.energy_detect(duration_us).await?;
        if energy == u8::MAX {
            return Ok(energy);
        }
        let gain = self.fem.params().rx_gain_db;
        Ok(energy.saturating_sub(gain.saturating_mul(F::ED_UNITS_PER_DB)))
    }

    fn set_address_filter(&mut self, filter: Option<PhyAddressFilter>) -> Result<(), PhyError> {
        self.phy.set_address_filter(filter)
    }

    async fn try_transmit_acknowledged(
        &mut self,
        frame: &[u8],
    ) -> Result<Option<AckResult>, PhyError> {
        self.fem.power_up();
        self.phy.try_transmit_acknowledged(frame).await
    }

    async fn transmit_offloaded(
        &mut self,
        frame: &[u8],
        ack_requested: bool,
        params: TxParams,
    ) -> Result<Option<AckResult>, PhyError> {
        self.fem.power_up();
        self.phy
            .transmit_offloaded(frame, ack_requested, params)
            .await
    }

    fn set_ack_frame_pending(
        &mut self,
        source: &MacAddress,
        pending: bool,
    ) -> Result<(), PhyError> {
        self.phy.set_ack_frame_pending(source, pending)
    }

    fn clear_ack_frame_pending(&mut self) {
        self.phy.clear_ack_frame_pending();
    }

    #[cfg(feature = "timed-tx")]
    async fn transmit_at(&mut self, frame: &[u8], at_us: u32) -> Result<(), PhyError> {
        self.fem.power_up();
        self.phy.transmit_at(frame, at_us).await
    }

    #[cfg(feature = "timed-tx")]
    fn arm_gp_reply(&mut self, src_id: u32, frame: &[u8], offset_us: u32) -> Result<(), PhyError> {
        self.phy.arm_gp_reply(src_id, frame, offset_us)
    }

    #[cfg(feature = "timed-tx")]
    fn disarm_gp_reply(&mut self) {
        self.phy.disarm_gp_reply();
    }

    #[cfg(feature = "timed-tx")]
    fn take_gp_reply_outcome(&mut self) -> Option<crate::gp_reply::GpReplyOutcome> {
        self.phy.take_gp_reply_outcome()
    }

    fn take_received(&mut self, frame: &mut PhyRxFrame) -> bool {
        self.phy.take_received(frame)
    }

    fn queues_received(&self) -> bool {
        self.phy.queues_received()
    }

    fn set_rx_on_when_idle(&mut self, enabled: bool) {
        self.fem.power_up();
        self.phy.set_rx_on_when_idle(enabled);
    }

    fn channel_access_failed(&mut self) {
        self.phy.channel_access_failed();
    }

    /// The PHY's sleep, then PA/LNA off and the power line released.
    fn sleep(&mut self) -> Result<(), PhyError> {
        let result = self.phy.sleep();
        self.fem.power_down();
        result
    }

    /// Power line asserted before the PHY restarts the receiver (its RX
    /// ramp-up covers the front end's power-up settle time).
    fn wake(&mut self) -> Result<(), PhyError> {
        self.fem.power_up();
        self.phy.wake()
    }
}

impl<P: RadioPhy + ForwardAesProvider, F: FemControl<P>> ForwardAesProvider for FemPhy<P, F> {
    fn forward_cipher(
        &mut self,
        key: &zigbee_crypto::AesKey,
    ) -> impl zigbee_crypto::Aes128Forward + '_ {
        self.phy.forward_cipher(key)
    }
}

impl<P: RadioPhy + PlatformServices, F: FemControl<P>> PlatformServices for FemPhy<P, F> {
    fn monotonic_micros(&self) -> u32 {
        self.phy.monotonic_micros()
    }

    async fn delay_micros(&mut self, duration_us: u32) {
        self.phy.delay_micros(duration_us).await;
    }

    fn fill_random(&mut self, output: &mut [u8]) -> Result<(), MacError> {
        self.phy.fill_random(output)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nrf_fem::{NRF_ED_UNITS_PER_DB, NRF_TX_POWER_STEPS};
    use core::cell::Cell;
    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Poll, Waker};

    fn ready<T>(future: impl Future<Output = T>) -> T {
        match pin!(future).poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(value) => value,
            Poll::Pending => panic!("mock PHY futures complete at once"),
        }
    }

    /// The antenna-side LNA line, as the ISR PHY and PPI drive it.
    #[derive(Default)]
    struct Lines {
        lna: Cell<bool>,
    }

    /// Behaves like the ISR PHY: a busy CCA has restarted the receiver (LNA
    /// on at RXREADY) by the time the task sees the error.
    struct Phy<'a> {
        lines: &'a Lines,
        tx_power: i8,
        transmit: Result<(), PhyError>,
        energy: u8,
    }

    impl RadioPhy for Phy<'_> {
        type Tx = crate::AckWaitTx;
        const POLL_RESPONSE_WAIT_US: u32 = 77;
        const POLL_EXTENDED_FALLBACK: bool = true;
        const POLL_ACK_REPORT: crate::PollAckReport = crate::PollAckReport::Exact;

        fn capabilities(&self) -> PhyCapabilities {
            PhyCapabilities {
                hardware_auto_ack: true,
                hardware_address_filter: true,
                tx_power_min: -20,
                tx_power_max: 8,
            }
        }
        async fn try_transmit(&mut self, _frame: &[u8]) -> Result<(), PhyError> {
            self.lines.lna.set(true);
            self.transmit
        }
        async fn try_transmit_acknowledged(
            &mut self,
            frame: &[u8],
        ) -> Result<Option<AckResult>, PhyError> {
            self.try_transmit(frame).await.map(|()| None)
        }
        async fn send_ack(&mut self, _: u8, _: bool) -> Result<(), PhyError> {
            Err(PhyError::Unsupported)
        }
        async fn receive(&mut self, _: u32, _: &mut PhyRxFrame) -> Result<bool, PhyError> {
            self.lines.lna.set(true);
            Ok(false)
        }
        fn set_channel(&mut self, _: u8) -> Result<(), PhyError> {
            Ok(())
        }
        fn set_tx_power(&mut self, dbm: i8) -> Result<(), PhyError> {
            self.tx_power = dbm;
            Ok(())
        }
        async fn energy_detect(&mut self, _: u32) -> Result<u8, PhyError> {
            Ok(self.energy)
        }
        fn set_address_filter(&mut self, _: Option<PhyAddressFilter>) -> Result<(), PhyError> {
            Ok(())
        }
    }

    struct Fem<'a> {
        lines: &'a Lines,
        params: FemParams,
        attached: &'a Cell<bool>,
        last: Option<TxPowerSplit>,
    }

    impl<P> FemControl<P> for Fem<'_> {
        const TX_POWER_STEPS: &'static [i8] = NRF_TX_POWER_STEPS;
        const ED_UNITS_PER_DB: u8 = NRF_ED_UNITS_PER_DB;

        fn params(&self) -> &FemParams {
            &self.params
        }
        fn attach(&mut self, _phy: &mut P) {
            self.attached.set(true);
        }
        fn detach(&mut self, _phy: &mut P) {
            self.attached.set(false);
        }
        fn tx_power_split(&mut self, split: TxPowerSplit) {
            self.last = Some(split);
        }
        fn power_up(&mut self) {}
        fn power_down(&mut self) {
            self.lines.lna.set(false);
        }
    }

    const PARAMS: FemParams = FemParams {
        tx_gain_db: 22,
        rx_gain_db: 5,
        pa_settle_us: 23,
        lna_settle_us: 5,
        max_output_dbm: 18,
        default_output_dbm: 6,
    };

    fn fem_phy<'a>(lines: &'a Lines, attached: &'a Cell<bool>) -> FemPhy<Phy<'a>, Fem<'a>> {
        let phy = Phy {
            lines,
            tx_power: 0,
            transmit: Ok(()),
            energy: 0,
        };
        FemPhy::new(
            phy,
            Fem {
                lines,
                params: PARAMS,
                attached,
                last: None,
            },
        )
    }

    /// A busy channel must not shut the front end the PHY is already
    /// receiving through.
    #[test]
    fn a_failed_transmission_leaves_the_running_receiver_its_lna() {
        let (lines, attached) = (Lines::default(), Cell::new(false));
        let mut phy = fem_phy(&lines, &attached);
        phy.phy.transmit = Err(PhyError::ChannelBusy);
        assert_eq!(ready(phy.try_transmit(&[0; 5])), Err(PhyError::ChannelBusy));
        assert!(lines.lna.get());
        assert_eq!(
            ready(phy.try_transmit_acknowledged(&[0; 5])),
            Err(PhyError::ChannelBusy)
        );
        assert!(lines.lna.get());
        phy.sleep().unwrap();
        assert!(!lines.lna.get());
    }

    /// The parent role reads these from the outer PHY.
    #[test]
    fn the_phys_poll_contract_is_kept() {
        fn contract<P: RadioPhy>(_: &P) -> (u32, bool, crate::PollAckReport) {
            (
                P::POLL_RESPONSE_WAIT_US,
                P::POLL_EXTENDED_FALLBACK,
                P::POLL_ACK_REPORT,
            )
        }
        let (lines, attached) = (Lines::default(), Cell::new(false));
        let phy = fem_phy(&lines, &attached);
        assert_eq!(contract(&phy), contract(phy.inner()));
        assert!(matches!(contract(&phy).2, crate::PollAckReport::Exact));
    }

    #[test]
    fn transmit_power_is_split_from_the_start_and_capped() {
        let (lines, attached) = (Lines::default(), Cell::new(false));
        let mut phy = fem_phy(&lines, &attached);
        // Attached: never at the radio's own 0 dBm (22 dBm at the antenna).
        assert_eq!(phy.phy.tx_power, -16);
        assert_eq!(phy.default_tx_power_dbm(), 6);
        let range = phy.capabilities();
        assert_eq!((range.tx_power_min, range.tx_power_max), (-18, 18));
        for requested in i8::MIN..=i8::MAX {
            phy.set_tx_power(requested).unwrap();
            assert!(phy.phy.tx_power + 22 <= 18);
            assert_eq!(phy.fem.last.unwrap().radio_dbm, phy.phy.tx_power);
        }
        let pib = phy.initial_pib([1; 8], 0).unwrap();
        assert!(matches!(
            pib.get(PibAttribute::PhyTransmitPower),
            PibValue::I8(6)
        ));
    }

    #[test]
    fn energy_is_antenna_referred() {
        let (lines, attached) = (Lines::default(), Cell::new(false));
        let mut phy = fem_phy(&lines, &attached);
        for (radio, antenna) in [(100, 80), (12, 0), (254, 234), (255, 255)] {
            phy.phy.energy = radio;
            assert_eq!(ready(phy.energy_detect(128)), Ok(antenna));
        }
    }

    #[test]
    fn dropping_detaches_the_front_end() {
        let (lines, attached) = (Lines::default(), Cell::new(false));
        let phy = fem_phy(&lines, &attached);
        assert!(attached.get());
        drop(phy);
        assert!(!attached.get());
    }
}

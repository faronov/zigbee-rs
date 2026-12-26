//! nRF52833/nRF52840 RF front-end module (external PA/LNA) control.
//!
//! [`NrfFem`] programs the PPI + GPIOTE plan of [`crate::nrf_fem`]: the PA
//! (CTX) and LNA (CRX) lines follow the RADIO's own events in hardware, so
//! their timing does not depend on interrupt latency or task scheduling.
//! The optional power-down / chip-enable line (CSD, PDN) is CPU-controlled:
//! it is asserted while the radio is in use and released when the PHY goes
//! to sleep.
//!
//! [`NrfFemPhy`] attaches a FEM to either nRF PHY (`NrfRadioPhy`,
//! `NrfIsrRadioPhy`) through the platform-independent decorator
//! [`crate::fem_phy::FemPhy`], so the PHYs themselves stay unchanged without
//! the feature. Through it
//!
//! * `phyTransmitPower` is antenna-referred: the radio is programmed with
//!   [`crate::fem::split_tx_power`]; the result is available from
//!   [`NrfFem::tx_power`] and logged;
//! * received LQI is derived from the antenna-referred level (LNA gain
//!   removed before the IEEE mapping, inside the PHY's receive path); the ISR
//!   PHY's energy CCA threshold is raised by the LNA gain, and its Imm-Ack
//!   switches the PA on at the TXEN instant (FORK of PPI channel 20);
//! * every forced disable inside a PHY (cancelled or timed-out transmission,
//!   stalled Imm-Ack, channel change) drops PA and LNA in software once the
//!   RADIO is DISABLED ([`lines_off`]), so the PA is never left on without a
//!   PHYEND;
//! * `sleep()` drops both lines and releases PDN; `wake()` and every
//!   transmit/receive assert PDN again;
//! * the RADIO gets Nordic's factory trims for a front end (configuration
//!   \[254\] / \[255\], [`crate::nrf_fem::fem_trim_writes`]) as soon as a PHY
//!   takes it over;
//! * [`nrf_fem_shutdown`] is the fatal-path shutdown (panic, HardFault,
//!   before a software reset).
//!
//! **Hardware status:** register plan host-tested; not yet run on a board
//! with a FEM. See `docs/book/src/platform-guides/nrf.md`.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use super::embassy_nrf::gpio::{AnyPin, Pin, Port};
use super::embassy_nrf::ppi::{AnyConfigurableChannel, Channel as _};
use super::embassy_nrf::{Peripheral, PeripheralRef, into_ref, peripherals};
use super::{NRF_PENDING_RX, NrfRadioPhy, RadioInstance, RngInstance};
use crate::fem::{FemConfigError, FemParams, TxPowerSplit, rx_level_at_antenna};
use crate::fem_phy::{FemControl, FemPhy};
use crate::nrf_fem::{
    FemLayout, FemPin, FemPlan, NRF_ED_UNITS_PER_DB, NRF_FEM_TIMING, NRF_TX_POWER_STEPS,
    PIN_CNF_OUTPUT, PPI_CHENCLR, PPI_CHENSET, fem_trim_writes, plan, shutdown_writes,
};
use crate::{EndDevice, MacError, PhyError, PlatformServices, RadioPhy, SoftMacCore};
use zigbee_crypto::ForwardAesProvider;

/// GPIOTE task that raises the PA (0 = no FEM attached).
static PA_ON_TASK: AtomicU32 = AtomicU32::new(0);
/// GPIOTE task that drops the PA (0 = no FEM attached).
static PA_OFF_TASK: AtomicU32 = AtomicU32::new(0);
/// GPIOTE task that drops the LNA (0 = none).
static LNA_OFF_TASK: AtomicU32 = AtomicU32::new(0);
/// PPI channels of the attached FEM (0 = no FEM attached).
static PPI_MASK: AtomicU32 = AtomicU32::new(0);
/// LNA gain removed from received levels.
static RX_GAIN_DB: AtomicU8 = AtomicU8::new(0);
/// One FEM per RADIO.
static ACTIVE: AtomicBool = AtomicBool::new(false);

#[inline(always)]
fn write(address: u32, value: u32) {
    // SAFETY: fixed, always-mapped GPIO/GPIOTE/PPI registers of the
    // nRF52833/nRF52840; the addresses come from a validated `FemPlan` whose
    // pins and channels are owned by the `NrfFem` (Embassy singletons).
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}

/// Nordic's configuration \[254\] / \[255\] ([`fem_trim_writes`]): the RADIO's
/// factory trims for a front end, where the chip has them. Both PHYs call it
/// when they take the RADIO over, which is after its only power cycle and
/// before it is first enabled.
pub(super) fn apply_fem_trims() {
    // SAFETY: `fem_trim_writes` reads three fixed, always-mapped FICR words.
    let read_ficr = |address: u32| unsafe { core::ptr::read_volatile(address as *const u32) };
    for (register, trim) in fem_trim_writes(read_ficr) {
        write(register, trim);
    }
}

/// Drop PA and LNA now (software). A no-op without an attached FEM.
///
/// Called by both PHYs once a forced disable has put the RADIO in DISABLED,
/// before anything starts it again: a transmission cut short has no PHYEND
/// to drop its PA. Never called while the receiver runs or ramps up: PPI
/// raises the LNA only at RXREADY, so the receiver would stay behind a shut
/// FEM until its next start.
pub(super) fn lines_off() {
    for task in [&PA_OFF_TASK, &LNA_OFF_TASK] {
        let address = task.load(Ordering::Relaxed);
        if address != 0 {
            write(address, 1);
        }
    }
}

/// Switch from LNA to PA now (software), for a transmission without CCA: PPI
/// does it at CCAIDLE. Call it at the TXEN instant; PHYEND drops the PA. A
/// no-op without an attached FEM.
pub(super) fn pa_on() {
    for task in [&LNA_OFF_TASK, &PA_ON_TASK] {
        let address = task.load(Ordering::Relaxed);
        if address != 0 {
            write(address, 1);
        }
    }
}

/// Fatal-path shutdown: detach the FEM lines from the RADIO's events, drop
/// PA and LNA, and disable the RADIO ([`shutdown_writes`]). A no-op without
/// an attached FEM.
///
/// For panic and HardFault handlers and before a software reset: call it
/// with interrupts masked, and do not use the radio afterwards. It takes no
/// lock and waits for nothing.
pub fn nrf_fem_shutdown() {
    let mask = PPI_MASK.load(Ordering::Relaxed);
    if mask == 0 {
        return;
    }
    for (address, value) in shutdown_writes(
        mask,
        PA_OFF_TASK.load(Ordering::Relaxed),
        LNA_OFF_TASK.load(Ordering::Relaxed),
    ) {
        write(address, value);
    }
}

/// Antenna-referred Nordic ED/LQI byte (1 dB units): the LNA gain removed.
#[inline]
pub(super) fn rx_level(radio_level: u8) -> u8 {
    rx_level_at_antenna(radio_level, RX_GAIN_DB.load(Ordering::Relaxed))
}

mod sealed {
    pub trait Sealed {}

    /// PHY-specific FEM wiring (ISR PHY: Imm-Ack PA fork, CCA threshold).
    pub trait Host {
        fn arm_fem(&mut self, _plan: &crate::nrf_fem::FemPlan, _rx_gain_db: u8) {}
        fn disarm_fem(&mut self) {}
    }
}

/// A GPIOTE channel singleton usable as a FEM line driver.
///
/// Implemented for `GPIOTE_CH0..GPIOTE_CH7`. Taking the singleton by value
/// reserves the channel at compile time: Embassy's GPIOTE driver (and any
/// other user) can no longer claim it.
pub trait FemGpioteChannel: sealed::Sealed + 'static {
    const NUMBER: u8;
}

macro_rules! gpiote_channel {
    ($($channel:ident = $number:expr),*) => {$(
        impl sealed::Sealed for peripherals::$channel {}
        impl FemGpioteChannel for peripherals::$channel {
            const NUMBER: u8 = $number;
        }
    )*};
}

gpiote_channel!(
    GPIOTE_CH0 = 0,
    GPIOTE_CH1 = 1,
    GPIOTE_CH2 = 2,
    GPIOTE_CH3 = 3,
    GPIOTE_CH4 = 4,
    GPIOTE_CH5 = 5,
    GPIOTE_CH6 = 6,
    GPIOTE_CH7 = 7
);

/// One FEM control pin and its active level.
pub struct FemLine<'d> {
    pin: PeripheralRef<'d, AnyPin>,
    active_high: bool,
}

impl<'d> FemLine<'d> {
    pub fn new(pin: impl Peripheral<P = impl Pin> + 'd, active_high: bool) -> Self {
        into_ref!(pin);
        Self {
            pin: pin.map_into(),
            active_high,
        }
    }

    fn spec(&self) -> FemPin {
        FemPin {
            port: if matches!(self.pin.port(), Port::Port0) {
                0
            } else {
                1
            },
            pin: self.pin.pin(),
            active_high: self.active_high,
        }
    }
}

/// An attached-ready FEM: lines, reserved channels and parameters.
pub struct NrfFem<'d> {
    plan: FemPlan,
    params: FemParams,
    tx_power: Option<TxPowerSplit>,
    powered: bool,
    _lines: [Option<PeripheralRef<'d, AnyPin>>; 3],
    _ppi: [Option<AnyConfigurableChannel>; 4],
}

impl<'d> NrfFem<'d> {
    /// Two-pin FEM (CTX = PA enable, CRX = LNA enable; AT2401C, RFX2401C,
    /// SKY66112-11 two-pin mode) with an optional CPU-controlled `pdn`
    /// (CSD / PDN / chip-enable) line. Takes two GPIOTE channels and four
    /// configurable PPI channels (0..=19).
    #[allow(clippy::too_many_arguments)]
    pub fn two_pin<A: FemGpioteChannel, B: FemGpioteChannel>(
        params: FemParams,
        ctx: FemLine<'d>,
        crx: FemLine<'d>,
        pdn: Option<FemLine<'d>>,
        _gpiote_ctx: A,
        _gpiote_crx: B,
        ppi: [AnyConfigurableChannel; 4],
    ) -> Result<Self, FemConfigError> {
        let layout = FemLayout::TwoPin {
            pa: ctx.spec(),
            lna: crx.spec(),
            gpiote_pa: A::NUMBER,
            gpiote_lna: B::NUMBER,
            ppi: ppi.each_ref().map(|channel| channel.number() as u8),
        };
        let [a, b, c, d] = ppi;
        Self::install(
            params,
            layout,
            [Some(ctx), Some(crx), pdn],
            [Some(a), Some(b), Some(c), Some(d)],
        )
    }

    /// PA-only FEM (one CTX line) with an optional `pdn` line. Takes one
    /// GPIOTE channel and three configurable PPI channels.
    pub fn single_pin<A: FemGpioteChannel>(
        params: FemParams,
        ctx: FemLine<'d>,
        pdn: Option<FemLine<'d>>,
        _gpiote_ctx: A,
        ppi: [AnyConfigurableChannel; 3],
    ) -> Result<Self, FemConfigError> {
        let layout = FemLayout::SinglePin {
            pa: ctx.spec(),
            gpiote_pa: A::NUMBER,
            ppi: ppi.each_ref().map(|channel| channel.number() as u8),
        };
        let [a, b, c] = ppi;
        Self::install(
            params,
            layout,
            [Some(ctx), pdn, None],
            [Some(a), Some(b), Some(c), None],
        )
    }

    fn install(
        params: FemParams,
        layout: FemLayout,
        lines: [Option<FemLine<'d>>; 3],
        ppi: [Option<AnyConfigurableChannel>; 4],
    ) -> Result<Self, FemConfigError> {
        params.validate(NRF_TX_POWER_STEPS, NRF_FEM_TIMING)?;
        // `lines` is [pa, lna, pdn] (two-pin) or [pa, pdn, -] (single-pin).
        let pdn_index = match layout {
            FemLayout::TwoPin { .. } => 2,
            FemLayout::SinglePin { .. } => 1,
        };
        let pdn = lines[pdn_index].as_ref().map(FemLine::spec);
        let plan = plan(layout, pdn)?;
        if ACTIVE.swap(true, Ordering::AcqRel) {
            return Err(FemConfigError::AlreadyActive);
        }

        write(PPI_CHENCLR, plan.channel_mask);
        for pin in &plan.pins {
            write(pin.inactive_register(), pin.mask());
            write(pin.pin_cnf_register(), PIN_CNF_OUTPUT);
        }
        for config in &plan.gpiote {
            write(config.register, config.value);
        }
        for link in &plan.links {
            write(link.eep_register(), link.eep);
            write(link.tep_register(), link.tep);
            write(link.fork_register(), link.fork);
        }
        PA_ON_TASK.store(plan.pa.on, Ordering::Relaxed);
        PA_OFF_TASK.store(plan.pa.off, Ordering::Relaxed);
        LNA_OFF_TASK.store(plan.lna.map_or(0, |lna| lna.off), Ordering::Relaxed);
        PPI_MASK.store(plan.channel_mask, Ordering::Relaxed);
        RX_GAIN_DB.store(params.rx_gain_db, Ordering::Relaxed);
        core::sync::atomic::compiler_fence(Ordering::SeqCst);
        write(PPI_CHENSET, plan.channel_mask);

        let mut fem = Self {
            plan,
            params,
            tx_power: None,
            powered: false,
            _lines: lines.map(|line| line.map(|line| line.pin)),
            _ppi: ppi,
        };
        fem.assert_pdn();
        log::info!(
            "[nRF FEM] PA +{} dB, LNA +{} dB, cap {} dBm, PPI mask {:#010x}",
            params.tx_gain_db,
            params.rx_gain_db,
            params.max_output_dbm,
            fem.plan.channel_mask
        );
        Ok(fem)
    }

    pub fn params(&self) -> &FemParams {
        &self.params
    }

    /// Last applied transmit power split (`None` before the MAC set one).
    pub fn tx_power(&self) -> Option<TxPowerSplit> {
        self.tx_power
    }

    /// Antenna-referred `(min, max)` transmit power in dBm.
    pub fn output_range(&self) -> (i8, i8) {
        self.params.output_range(NRF_TX_POWER_STEPS)
    }

    fn assert_pdn(&mut self) {
        if !self.powered {
            if let Some(pdn) = self.plan.pdn {
                write(pdn.active_register(), pdn.mask());
            }
            self.powered = true;
        }
    }

    fn release(&mut self) {
        lines_off();
        if let Some(pdn) = self.plan.pdn {
            write(pdn.inactive_register(), pdn.mask());
        }
        self.powered = false;
    }
}

impl Drop for NrfFem<'_> {
    fn drop(&mut self) {
        write(PPI_CHENCLR, self.plan.channel_mask);
        self.release();
        for link in &self.plan.links {
            write(link.eep_register(), 0);
            write(link.tep_register(), 0);
            write(link.fork_register(), 0);
        }
        // GPIOTE releases the pins; GPIO OUT already holds the inactive
        // level written at install time, so the lines do not glitch.
        for config in &self.plan.gpiote {
            write(config.register, 0);
        }
        PA_ON_TASK.store(0, Ordering::Relaxed);
        PA_OFF_TASK.store(0, Ordering::Relaxed);
        LNA_OFF_TASK.store(0, Ordering::Relaxed);
        PPI_MASK.store(0, Ordering::Relaxed);
        RX_GAIN_DB.store(0, Ordering::Relaxed);
        ACTIVE.store(false, Ordering::Release);
    }
}

impl<P: NrfFemHost> FemControl<P> for NrfFem<'_> {
    const TX_POWER_STEPS: &'static [i8] = NRF_TX_POWER_STEPS;
    const ED_UNITS_PER_DB: u8 = NRF_ED_UNITS_PER_DB;

    fn params(&self) -> &FemParams {
        &self.params
    }

    fn attach(&mut self, phy: &mut P) {
        phy.arm_fem(&self.plan, self.params.rx_gain_db);
    }

    fn detach(&mut self, phy: &mut P) {
        phy.disarm_fem();
    }

    fn tx_power_split(&mut self, split: TxPowerSplit) {
        self.tx_power = Some(split);
        log::info!(
            "[nRF FEM] TX power requested {} dBm{} -> radio {} dBm + PA {} dB = {} dBm at antenna",
            split.requested_dbm,
            if split.capped { " (capped)" } else { "" },
            split.radio_dbm,
            self.params.tx_gain_db,
            split.antenna_dbm
        );
    }

    /// Assert the PDN / chip-enable line (radio about to be used). The PA
    /// and LNA lines stay under PPI control. Idempotent.
    fn power_up(&mut self) {
        self.assert_pdn();
    }

    /// Radio idle for sleep: PA and LNA off, PDN released. The RADIO must
    /// already be DISABLED.
    fn power_down(&mut self) {
        self.release();
    }
}

// ── RadioPhy decorator ───────────────────────────────────────

/// An nRF PHY that can carry an [`NrfFem`]: `NrfRadioPhy` and
/// `NrfIsrRadioPhy`.
pub trait NrfFemHost: RadioPhy + ForwardAesProvider + PlatformServices + sealed::Host {}

impl<T: RadioInstance, R: RngInstance> sealed::Host for NrfRadioPhy<'_, T, R> {}
impl<T: RadioInstance, R: RngInstance> NrfFemHost for NrfRadioPhy<'_, T, R> {}

#[cfg(feature = "nrf-isr-phy")]
impl<R: RngInstance> sealed::Host for super::NrfIsrRadioPhy<'_, R> {
    fn arm_fem(&mut self, plan: &FemPlan, rx_gain_db: u8) {
        self.arm_fem(plan.ack_txen_fork(), rx_gain_db);
    }

    fn disarm_fem(&mut self) {
        self.disarm_fem();
    }
}
#[cfg(feature = "nrf-isr-phy")]
impl<R: RngInstance> NrfFemHost for super::NrfIsrRadioPhy<'_, R> {}

/// An nRF PHY with an attached RF front-end module (see the module docs).
///
/// Wrap the PHY after installing its AES engine and before building the
/// MAC; `into_soft_mac` / `into_parent_mac` start the MAC at the FEM's
/// [`FemParams::default_output_dbm`].
pub type NrfFemPhy<'d, P> = FemPhy<P, NrfFem<'d>>;

/// End-device MAC on the Embassy PHY with a FEM.
pub type NrfFemSoftMac<'a, T, R> =
    SoftMacCore<NrfFemPhy<'a, NrfRadioPhy<'a, T, R>>, EndDevice, NRF_PENDING_RX>;

/// Router MAC on the ISR PHY with a FEM.
#[cfg(feature = "nrf-isr-phy")]
pub type NrfFemRouterMac<'a, R> = SoftMacCore<
    NrfFemPhy<'a, super::NrfIsrRadioPhy<'a, R>>,
    super::NrfRouterRole,
    { super::NRF_ROUTER_PENDING_RX },
>;

/// End-device MAC on the ISR PHY with a FEM.
#[cfg(feature = "nrf-isr-phy")]
pub type NrfFemIsrSoftMac<'a, R> = SoftMacCore<
    NrfFemPhy<'a, super::NrfIsrRadioPhy<'a, R>>,
    EndDevice,
    { super::NRF_ROUTER_PENDING_RX },
>;

impl<'a, T: RadioInstance, R: RngInstance> NrfFemPhy<'a, NrfRadioPhy<'a, T, R>> {
    /// Build the end-device MAC (see `NrfRadioPhy::into_soft_mac`).
    #[inline(never)]
    pub fn into_soft_mac(mut self) -> Result<NrfFemSoftMac<'a, T, R>, MacError> {
        let seed = self.phy.random_u32();
        let pib = self.initial_pib(NrfRadioPhy::<T, R>::read_ficr_ieee(), seed)?;
        SoftMacCore::new_custom(self, pib)
    }

    /// `NrfRadioPhy::enter_low_power_idle` plus PA/LNA off and PDN release.
    pub fn enter_low_power_idle(&mut self) -> Result<(), PhyError> {
        let result = self.phy.enter_low_power_idle();
        self.fem.release();
        result
    }
}

#[cfg(feature = "nrf-isr-phy")]
impl<'a, R: RngInstance> NrfFemPhy<'a, super::NrfIsrRadioPhy<'a, R>> {
    /// Build the router MAC (see `NrfIsrRadioPhy::into_parent_mac`).
    #[inline(never)]
    pub fn into_parent_mac(mut self) -> Result<NrfFemRouterMac<'a, R>, MacError> {
        let seed = self.phy.random_u32();
        let pib = self.initial_pib(super::NrfIsrRadioPhy::<R>::read_ficr_ieee(), seed)?;
        SoftMacCore::new_custom(self, pib)
    }

    /// Build the always-on end-device MAC on the ISR PHY.
    #[inline(never)]
    pub fn into_soft_mac(mut self) -> Result<NrfFemIsrSoftMac<'a, R>, MacError> {
        let seed = self.phy.random_u32();
        let pib = self.initial_pib(super::NrfIsrRadioPhy::<R>::read_ficr_ieee(), seed)?;
        SoftMacCore::new_custom(self, pib)
    }

    /// The RADIO handler's diagnostic counters.
    pub fn counters(&self) -> super::NrfRadioCounters {
        self.phy.counters()
    }
}

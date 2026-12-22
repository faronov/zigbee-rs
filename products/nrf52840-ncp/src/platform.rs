//! Product services of the nRF52840 NCP behind
//! `ncp_coordinator_app::platform::NcpPlatform`: transmit power
//! (`NWK_SET_TX_POWER`, capability `TX_POWER`), the radio's energy/LQI
//! scales, the radio counters (`DIAG_GET_COUNTERS` group `0x02xx`) and the
//! main stack's high-water mark (group bit 6, `0x0709`/`0x070A`, from the
//! stack cortex-m-rt paints at reset) and the radio frame count of the
//! status light (`crate::status_led`). Everything else keeps the trait's
//! "unsupported" default.

use ncp_coordinator_app::platform::{NcpPlatform, PaintedStack, StackUsage};

/// nRF52840 `RADIO.TXPOWER` steps (PS 6.20.14.27), ascending. `-30` is a
/// deprecated alias of `-40` on the nRF52840 and is not offered.
pub const RADIO_TX_STEPS: [i8; 14] = [-40, -20, -16, -12, -8, -4, 0, 2, 3, 4, 5, 6, 7, 8];

/// Antenna-referred output range of the fitted RF path.
///
/// Without a front end: the radio itself, up to its +8 dBm maximum. On
/// the PCB antennas of these boards (DK, PCA10059 and MDK chip/PCB
/// antennas, about 0..2 dBi) +8 dBm conducted stays below the EU limit for
/// 802.15.4 (EN 300 328, 10 dBm/MHz EIRP power spectral density, about
/// 11.5 dBm EIRP for the 2 Mchip/s O-QPSK spectrum). With the AT2401C
/// (`fem-at2401c`: the DK add-on, the GTW360): the radio steps plus its
/// 22 dB PA, capped at [`fem::MAX_OUTPUT_DBM`], i.e. -18, +2 and +6 dBm; with
/// `fem-bench-power` also +10, +14 and +18 (-40 and -20 dBm are neighbouring
/// radio steps, so nothing lies between -18 and +2).
#[cfg(not(feature = "fem-at2401c"))]
pub const TX_POWER_RANGE_DBM: (i8, i8) = (-40, 8);
#[cfg(feature = "fem-at2401c")]
pub const TX_POWER_RANGE_DBM: (i8, i8) = (-40 + fem::TX_GAIN_DB as i8, fem::MAX_OUTPUT_DBM);

/// Default `phyTransmitPower` until the host sets another with
/// `NWK_SET_TX_POWER` (volatile; the host replays it after a reset): the top
/// of the range.
#[cfg(not(feature = "fem-at2401c"))]
pub const TX_POWER_DBM: i8 = 8;
#[cfg(feature = "fem-at2401c")]
pub const TX_POWER_DBM: i8 = fem::DEFAULT_OUTPUT_DBM;

/// Transmit-power policy of the AT2401C front-end variant. The board crate
/// describes the part (gains, timing); the product owns what may be
/// radiated. **Hardware-unverified:** no FEM board has run the NCP.
#[cfg(feature = "fem-at2401c")]
pub mod fem {
    /// AT2401C PA gain (dB), from the part's description.
    pub use at2401c::TX_GAIN_DB;
    /// Limit of every build that may be connected to an antenna, at the antenna
    /// port (dBm). It may not radiate more than 10 dBm in any 1 MHz
    /// (EN 300 328 V2.2.2, 4.3.2.3.3), about 11.5 dBm in all for this
    /// modulation, long before the 20 dBm total of 4.3.2.2.3. Neither the
    /// front end's real gain nor the gain of the antenna has been measured,
    /// on the GTW360 or on the DK's add-on module, so +6 dBm it is, one step
    /// below +10; raise it after a measurement of the radiated spectrum.
    pub const RADIATED_MAX_OUTPUT_DBM: i8 = 6;
    /// Limit of `fem-bench-power`, for a cable or a dummy load only: above the
    /// spectral density limit, so not to be radiated.
    pub const BENCH_MAX_OUTPUT_DBM: i8 = 18;
    /// Cap on the output at the antenna port (dBm), the advertised maximum.
    pub const MAX_OUTPUT_DBM: i8 = if cfg!(feature = "fem-bench-power") {
        BENCH_MAX_OUTPUT_DBM
    } else {
        RADIATED_MAX_OUTPUT_DBM
    };
    /// Output installed at start.
    pub const DEFAULT_OUTPUT_DBM: i8 = MAX_OUTPUT_DBM;
    const _: () = assert!(DEFAULT_OUTPUT_DBM <= MAX_OUTPUT_DBM && MAX_OUTPUT_DBM <= 20);
}

/// The antenna output a request of `dbm` produces: clamped to
/// [`TX_POWER_RANGE_DBM`] and rounded down to a step the radio (plus the
/// fixed PA gain, with a FEM) can produce.
pub fn tx_power_step(dbm: i8) -> i8 {
    let (min, max) = TX_POWER_RANGE_DBM;
    let target = dbm.clamp(min, max);
    #[cfg(feature = "fem-at2401c")]
    let gain = fem::TX_GAIN_DB as i8;
    #[cfg(not(feature = "fem-at2401c"))]
    let gain = 0i8;
    RADIO_TX_STEPS
        .iter()
        .rev()
        .map(|&step| step + gain)
        .find(|&output| output <= target)
        .unwrap_or(min)
}

/// `ED_RSSIOFFS` (PS 6.20.12.4): `P[dBm] = ED_RSSIOFFS + ED`.
const ED_RSSIOFFS: i16 = -92;

/// The received power an IEEE ED/LQI value (0..=255, `= ED * 4`
/// saturated, `zigbee_mac::lqi::nrf_from_hardware`) stands for.
pub fn nrf_scale_to_dbm(value: u8) -> i8 {
    (ED_RSSIOFFS + i16::from(value / 4)) as i8
}

/// Radio counters the platform reports, read at call time.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RadioCounters {
    /// Transmissions started (sent + refused by CCA).
    pub tx_started: u32,
    /// Acknowledged transmissions without an ACK.
    pub tx_no_ack: u32,
    /// Imm-Acks sent with Frame Pending set.
    pub frame_pending_acks: u32,
    /// Frames received (valid FCS) and transmitted, wrapping.
    pub frames: u32,
}

/// The nRF52840 NCP's [`NcpPlatform`].
pub struct NrfPlatform {
    counters: Option<fn() -> RadioCounters>,
    base: RadioCounters,
    stack: Option<PaintedStack>,
}

impl NrfPlatform {
    /// `counters` reads the radio driver's counters (none on the host);
    /// `stack` is the main stack painted at reset (none: no stack
    /// counters).
    pub fn new(counters: Option<fn() -> RadioCounters>, stack: Option<PaintedStack>) -> Self {
        let base = counters.map_or(RadioCounters::default(), |read| read());
        Self {
            counters,
            base,
            stack,
        }
    }
}

impl NcpPlatform for NrfPlatform {
    fn tx_power_step(&self, dbm: i8) -> Option<i8> {
        Some(tx_power_step(dbm))
    }

    fn energy_to_dbm(&self, energy: u8) -> i8 {
        nrf_scale_to_dbm(energy)
    }

    fn lqi_to_dbm(&self, lqi: u8) -> i8 {
        nrf_scale_to_dbm(lqi)
    }

    fn stack_usage(&self) -> Option<StackUsage> {
        self.stack.map(|stack| stack.usage())
    }

    /// `0x0201` `mac_tx`, `0x0203` `mac_tx_no_ack` and `0x0207`
    /// `frame_pending_acks` (spec 7.8); the RADIO handler keeps no
    /// ACK-request, error, deferral or Data Request counts.
    fn visit_counters(&self, group_mask: u8, sink: &mut dyn FnMut(u16, u32)) {
        if group_mask & 0x02 == 0 {
            return;
        }
        if let Some(read) = self.counters {
            let now = read();
            sink(0x0201, now.tx_started.wrapping_sub(self.base.tx_started));
            sink(0x0203, now.tx_no_ack.wrapping_sub(self.base.tx_no_ack));
            sink(
                0x0207,
                now.frame_pending_acks
                    .wrapping_sub(self.base.frame_pending_acks),
            );
        }
    }

    fn reset_counters(&mut self, group_mask: u8) {
        if group_mask & 0x02 != 0
            && let Some(read) = self.counters
        {
            self.base = read();
        }
    }

    /// Since boot, not relative to `DIAG_RESET_COUNTERS`.
    fn radio_frames(&self) -> Option<u32> {
        self.counters.map(|read| read().frames)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_power_is_a_step_inside_the_range() {
        let (min, max) = TX_POWER_RANGE_DBM;
        assert_eq!(tx_power_step(i8::MIN), min);
        assert_eq!(tx_power_step(i8::MAX), max);
        assert_eq!(tx_power_step(TX_POWER_DBM), TX_POWER_DBM);
        for dbm in i8::MIN..=i8::MAX {
            let step = tx_power_step(dbm);
            assert!((min..=max).contains(&step));
            assert!(step <= dbm.max(min), "{dbm} -> {step}");
            // Setting the applied value again changes nothing.
            assert_eq!(tx_power_step(step), step);
        }
    }

    #[test]
    #[cfg(not(feature = "fem-at2401c"))]
    fn radio_alone_reaches_8_dbm_in_radio_steps() {
        assert_eq!(tx_power_step(8), 8);
        assert_eq!(tx_power_step(1), 0);
        assert_eq!(tx_power_step(-1), -4);
        assert_eq!(tx_power_step(-30), -40);
        assert_eq!(TX_POWER_DBM, 8);
    }

    #[test]
    #[cfg(feature = "fem-at2401c")]
    fn front_end_output_steps_and_range() {
        let mut steps: Vec<i8> = (i8::MIN..=i8::MAX).map(tx_power_step).collect();
        steps.dedup();
        // What the host sees as the range, and typical requests.
        if cfg!(feature = "fem-bench-power") {
            assert_eq!(steps, [-18, 2, 6, 10, 14, 18]);
            assert_eq!(TX_POWER_RANGE_DBM, (-18, 18));
            assert_eq!(tx_power_step(20), 18);
            assert_eq!(TX_POWER_DBM, 18);
        } else {
            assert_eq!(steps, [-18, 2, 6]);
            assert_eq!(TX_POWER_RANGE_DBM, (-18, 6));
            assert_eq!(tx_power_step(20), 6);
            assert_eq!(TX_POWER_DBM, 6);
        }
        assert_eq!(tx_power_step(8), 6);
        assert_eq!(tx_power_step(0), -18);
    }

    #[test]
    fn energy_and_lqi_scale_inverts_ed_times_four() {
        assert_eq!(nrf_scale_to_dbm(0), -92);
        assert_eq!(nrf_scale_to_dbm(4 * 40), -52);
        assert_eq!(nrf_scale_to_dbm(255), -29);
    }

    #[test]
    fn counters_are_relative_to_the_last_reset() {
        static mut NOW: RadioCounters = RadioCounters {
            tx_started: 10,
            tx_no_ack: 1,
            frame_pending_acks: 2,
            frames: 30,
        };
        fn read() -> RadioCounters {
            // SAFETY: single-threaded test.
            unsafe { NOW }
        }
        let mut platform = NrfPlatform::new(Some(read), None);
        assert_eq!(platform.stack_usage(), None);
        unsafe {
            NOW.tx_started = 15;
        }
        let mut seen = Vec::new();
        platform.visit_counters(0x02, &mut |id, value| seen.push((id, value)));
        assert_eq!(seen, [(0x0201, 5), (0x0203, 0), (0x0207, 0)]);
        platform.reset_counters(0x02);
        seen.clear();
        platform.visit_counters(0x02, &mut |id, value| seen.push((id, value)));
        assert_eq!(seen, [(0x0201, 0), (0x0203, 0), (0x0207, 0)]);
        assert_eq!(platform.radio_frames(), Some(30), "not reset");
        seen.clear();
        platform.visit_counters(0x01, &mut |id, value| seen.push((id, value)));
        assert!(seen.is_empty());
    }

    #[test]
    fn stack_usage_reads_the_painted_stack() {
        let mut region = [ncp_coordinator_app::platform::STACK_PAINT; 16];
        region[12..].fill(0x2000_0000);
        let range = region.as_ptr_range();
        // SAFETY: `region` outlives `platform`.
        let stack = unsafe { PaintedStack::new(range.start, range.end) };
        let platform = NrfPlatform::new(None, Some(stack));
        assert_eq!(
            platform.stack_usage(),
            Some(StackUsage {
                high_water: 16,
                size: 64
            })
        );
    }
}

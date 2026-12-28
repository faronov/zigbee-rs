//! Energy detection from the AGC's RSSI register. No hardware access.
//!
//! IEEE 802.15.4 defines the energy of a channel, for a scan and for the CCA,
//! as the average received power over 8 symbol periods. The register is no
//! such average on every chip: on the EFR32MG24 it changes every 4 us, and
//! the highest of its readings is a spike that lasted that long.
//!
//! So the readings of 8 symbols are averaged, as power and not as dBm, and a
//! longer measurement reports the highest of its averages.

/// Power of 0..=9 dB in thousandths.
const DECIBELS: [u16; 10] = [1000, 1259, 1585, 1995, 2512, 3162, 3981, 5012, 6310, 7943];

/// Louder is not told apart, so that a sum of readings fits.
const LOUDEST_DBM: i8 = 10;

/// `dbm` as a power, linear; -128 dBm is 1000.
fn power(dbm: i8) -> u64 {
    let decibels = (i16::from(dbm.min(LOUDEST_DBM)) + 128) as u32;
    u64::from(DECIBELS[(decibels % 10) as usize]) * 10u64.pow(decibels / 10)
}

/// The dBm of a power from [`power`]'s range, rounded down. Short: a CCA ends
/// with it, and the transmission waits.
fn dbm(value: u64) -> i8 {
    let (mut unit, mut decibels) = (1u64, 0);
    while unit * 10_000 <= value {
        unit *= 10;
        decibels += 10;
    }
    let more = DECIBELS
        .iter()
        .rposition(|&tenth| unit * u64::from(tenth) <= value)
        .unwrap_or(0);
    (decibels + more as i16 - 128) as i8
}

/// A measurement in windows of `window` timer cycles.
pub(super) struct Energy {
    window: u32,
    /// Start, sum and number of readings of the window in progress.
    open: Option<(u32, u64, u32)>,
    /// The highest average of the finished windows.
    peak: Option<u64>,
}

impl Energy {
    pub(super) const fn new(window: u32) -> Self {
        Self {
            window,
            open: None,
            peak: None,
        }
    }

    /// One look at the register at `now` (a wrapping clock): `None` while it
    /// is not valid. A window begins with a valid reading.
    pub(super) fn reading(&mut self, now: u32, rssi_dbm: Option<i8>) {
        if self.open.is_none() && rssi_dbm.is_some() {
            self.open = Some((now, 0, 0));
        }
        let Some((begun, sum, count)) = &mut self.open else {
            return;
        };
        if let Some(rssi) = rssi_dbm {
            *sum = sum.saturating_add(power(rssi));
            *count += 1;
        }
        if now.wrapping_sub(*begun) >= self.window {
            let average = *sum / u64::from(*count);
            self.peak = Some(self.peak.map_or(average, |peak| peak.max(average)));
            self.open = None;
        }
    }

    /// Whether a window is in progress: the measurement goes on to its end.
    pub(super) const fn in_window(&self) -> bool {
        self.open.is_some()
    }

    /// The highest average in dBm, `None` without a finished window.
    pub(super) fn peak_dbm(&self) -> Option<i8> {
        self.peak.map(dbm)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WINDOW: u32 = 32;

    /// One reading per cycle, `WINDOW + 1` readings to a window.
    fn measure(begun: u32, readings: impl IntoIterator<Item = Option<i8>>) -> Energy {
        let mut energy = Energy::new(WINDOW);
        for (i, rssi) in readings.into_iter().enumerate() {
            energy.reading(begun.wrapping_add(i as u32), rssi);
        }
        energy
    }

    #[test]
    fn every_level_comes_back_as_it_was() {
        for level in i8::MIN..=LOUDEST_DBM {
            let energy = measure(0, [Some(level); 33]);
            assert_eq!(energy.peak_dbm(), Some(level));
        }
    }

    /// The same spike of one reading that decided a whole scan before.
    #[test]
    fn a_spike_counts_by_its_share_of_the_window() {
        let mut readings = [Some(-100); 33];
        readings[7] = Some(-40);
        // -40 dBm for 1/33 of the time.
        assert_eq!(measure(0, readings).peak_dbm(), Some(-56));
    }

    #[test]
    fn a_frame_in_half_the_window_is_three_decibels_weaker() {
        let readings = (0..33).map(|i| Some(if i < 17 { -100 } else { -60 }));
        assert_eq!(measure(0, readings).peak_dbm(), Some(-64));
    }

    #[test]
    fn the_highest_window_is_reported_also_when_the_clock_wraps() {
        let readings = [Some(-90); 33]
            .into_iter()
            .chain([Some(-50); 33])
            .chain([Some(-95); 33]);
        let energy = measure(u32::MAX - 40, readings);
        assert_eq!(energy.peak_dbm(), Some(-50));
        assert!(!energy.in_window());
    }

    #[test]
    fn a_window_begins_with_a_valid_reading_and_is_not_cut_short() {
        let mut energy = measure(0, [None; 20]);
        assert_eq!((energy.in_window(), energy.peak_dbm()), (false, None));
        energy.reading(20, Some(-80));
        energy.reading(30, None);
        assert_eq!((energy.in_window(), energy.peak_dbm()), (true, None));
        energy.reading(20 + WINDOW, None);
        assert_eq!((energy.in_window(), energy.peak_dbm()), (false, Some(-80)));
    }
}

//! The energy measurement of a scan (local patch `ieee802154-energy-detect`,
//! see `LOCAL-PATCHES.md`). No hardware access: product host tests source-link
//! this file.
//!
//! IEEE 802.15.4 defines a channel's energy as the average over 8 symbol
//! periods, and a scan reports the highest one of its time. So the radio
//! measures one such window after the other, each as an average. One long
//! measurement in its other mode reports the highest single sample instead: a
//! disturbance of a few microseconds hides the level of the channel.

/// One window, 128 us.
pub(crate) const WINDOW_SYMBOLS: u32 = 8;
const SYMBOL_US: u32 = 16;

/// A measurement in progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Scan {
    begun_us: u32,
    length_us: u32,
    peak: i8,
}

impl Scan {
    /// Measure for `symbols` from `now_us` (a wrapping clock) on.
    pub(crate) const fn begin(symbols: u32, now_us: u32) -> Self {
        Self {
            begun_us: now_us,
            length_us: symbols.saturating_mul(SYMBOL_US),
            peak: i8::MIN,
        }
    }

    /// A window with the average `rss` is over: `Some` highest one when the
    /// measurement is over, `None` when another window follows.
    pub(crate) fn window(&mut self, rss: i8, now_us: u32) -> Option<i8> {
        self.peak = self.peak.max(rss);
        (now_us.wrapping_sub(self.begun_us) >= self.length_us).then_some(self.peak)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_scan_reports_the_highest_window_of_its_whole_time() {
        for begun in [0u32, u32::MAX - 300] {
            let mut scan = Scan::begin(64, begun);
            // 1,024 us: windows of 128 us with 12 us between them.
            let mut levels = [-90i8, -88, -41, -90, -91, -90, -89, -90].into_iter();
            let mut now = begun;
            let mut windows = 0;
            let peak = loop {
                now = now.wrapping_add(140);
                windows += 1;
                if let Some(peak) = scan.window(levels.next().unwrap(), now) {
                    break peak;
                }
            };
            assert_eq!((peak, windows), (-41, 8));
        }
    }

    /// The shortest scan is one window, and the lowest level is reported too.
    #[test]
    fn one_window_is_enough() {
        let mut scan = Scan::begin(WINDOW_SYMBOLS, 5);
        assert_eq!(scan.window(i8::MIN, 5 + 128), Some(i8::MIN));
    }
}

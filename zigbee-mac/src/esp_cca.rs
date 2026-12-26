//! Clear channel assessment of the ESP32-H2/C6/C5/S31 802.15.4 radio: the
//! threshold per chip, and what the assessments refused.
//!
//! The radio measures the energy on the channel for 128 µs before an ordinary
//! frame and sends only when it is below the threshold. Without a clear channel
//! the frame is not sent: the software MAC backs off and gives it up after
//! `macMaxCSMABackoffs` (IEEE 802.15.4-2006 7.5.1.4).

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// Channel energy (dBm) from which the channel counts as busy: ESP-IDF's
/// default since v5.5.2, and the highest level IEEE 802.15.4-2006 6.9.9 allows
/// (10 dB above the required sensitivity of -85 dBm).
#[cfg(not(feature = "esp32h2"))]
pub(crate) const CCA_THRESHOLD_DBM: i8 = -75;
/// As on the other chips, but **not verified**: most ESP32-H2 parts report
/// received frames 10 dB too weak (`crate::esp_rssi`). If the radio's energy
/// measurement has the same offset, this is about -65 dBm at the antenna.
#[cfg(feature = "esp32h2")]
pub(crate) const CCA_THRESHOLD_DBM: i8 = -75;

/// Counters of the refused transmissions since boot (wrap at `u32::MAX`).
pub(crate) struct CcaCounters {
    busy: AtomicU32,
    failed: AtomicU32,
    gave_up: AtomicU32,
    /// The assessment refused the last transmission.
    refused: AtomicBool,
}

impl CcaCounters {
    pub(crate) const fn new() -> Self {
        Self {
            busy: AtomicU32::new(0),
            failed: AtomicU32::new(0),
            gave_up: AtomicU32::new(0),
            refused: AtomicBool::new(false),
        }
    }

    /// A transmission is handed to the radio.
    pub(crate) fn begin(&self) {
        self.refused.store(false, Ordering::Relaxed);
    }

    /// The channel was busy, or (`measured` false) the radio could not measure.
    pub(crate) fn refuse(&self, measured: bool) {
        let counter = if measured { &self.busy } else { &self.failed };
        counter.fetch_add(1, Ordering::Relaxed);
        self.refused.store(true, Ordering::Relaxed);
    }

    /// Whether the assessment refused the last transmission.
    pub(crate) fn refused(&self) -> bool {
        self.refused.load(Ordering::Relaxed)
    }

    /// The software MAC gave a frame up. Counted when its last attempt failed
    /// on the assessment, not on a radio that was busy itself.
    pub(crate) fn give_up(&self) {
        if self.refused() {
            self.gave_up.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// `(busy, failed, gave up)`.
    pub(crate) fn read(&self) -> (u32, u32, u32) {
        (
            self.busy.load(Ordering::Relaxed),
            self.failed.load(Ordering::Relaxed),
            self.gave_up.load(Ordering::Relaxed),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_given_up_counts_only_after_a_refused_assessment() {
        let cca = CcaCounters::new();
        // Four busy results and one failed measurement: the frame is given up.
        for measured in [true, true, false, true, true] {
            cca.begin();
            cca.refuse(measured);
        }
        cca.give_up();
        assert_eq!(cca.read(), (4, 1, 1));

        // Busy once, then the radio itself did not become free: not the
        // channel's fault.
        cca.begin();
        cca.refuse(true);
        cca.begin();
        assert!(!cca.refused());
        cca.give_up();
        assert_eq!(cca.read(), (5, 1, 1));
    }
}

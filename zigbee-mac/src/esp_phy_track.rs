//! PHY temperature tracking of the ESP32-C6/H2/C5 802.15.4 radio, scheduled
//! the way ESP-IDF schedules it.
//!
//! # What ESP-IDF does (v5.5.1, `components/esp_phy`)
//!
//! `esp_phy_enable()` starts a periodic `esp_timer`
//! (`CONFIG_ESP_PHY_PLL_TRACK_PERIOD_MS`, default 1000 ms) when the first
//! modem enables the PHY, and stops it when the last one disables it. The
//! callback runs in the `esp_timer` task, takes the PHY access lock (the
//! lock `esp_phy_enable`/`esp_phy_disable` hold) and calls
//! `phy_param_track_tot(en_wifi, en_ble_154)` from the PHY library, with
//! `en_ble_154` set while BLE or IEEE 802.15.4 has the PHY enabled.
//! `esp_phy_enable()` also tracks at once when the last track is older than
//! the period, because a light-sleeping device releases the PHY before the
//! timer ever fires. The 802.15.4 driver (`esp_ieee802154_dev.c`) does not
//! coordinate with it: it enables/disables the PHY around sleep
//! (`ieee802154_rf_enable`/`_disable`) and never calls the tracking itself.
//!
//! With `en_ble_154` the library (`phy_track.o` in `libphy.a`) reads the PHY
//! temperature sensor and corrects the RF PLL capacitor (`bt_track_pll_cap`
//! → `rfpll_cap_correct`) and the TX gain for temperature
//! (`bt_track_tx_power`). esp-radio and esp-phy never call it, so before
//! this module an image kept the PLL capacitor and TX gain of its boot-time
//! calibration however far the die temperature moved.
//!
//! # What this module decides
//!
//! [`Tracker`] is the host-testable schedule: the first track is due one
//! period after the radio was enabled (ESP-IDF's timer start), then one
//! period after the previous track. The PHY owner (`EspRadioPhy`) asks it
//! from task context only — while polling its receiver and right after
//! waking from retained light sleep (ESP-IDF's track on enable) — and runs a
//! due track only when the radio is receiving with nothing in flight: no
//! transmission or automatic ACK, no frame being received, no interrupt work
//! pending and no armed timed transmission. That is stricter than ESP-IDF,
//! whose timer tracks whatever the radio is doing. A due track that finds
//! the radio busy is deferred to the next poll; the statistics count the
//! deferrals and how late the tracks ran.

/// ESP-IDF's `CONFIG_ESP_PHY_PLL_TRACK_PERIOD_MS` default (1000 ms).
pub(crate) const PERIOD_US: u64 = 1_000_000;

/// PHY tracking counters since boot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhyTrackStats {
    /// `phy_param_track_tot` calls.
    pub tracks: u32,
    /// Due tracks put off because the radio was busy (one per poll).
    pub deferred: u32,
    /// Duration of the last call, in µs.
    pub last_us: u32,
    /// Longest call, in µs.
    pub max_us: u32,
    /// Largest delay of a track past its due time, in µs.
    pub max_late_us: u32,
}

impl PhyTrackStats {
    /// No track yet.
    pub const fn new() -> Self {
        Self {
            tracks: 0,
            deferred: 0,
            last_us: 0,
            max_us: 0,
            max_late_us: 0,
        }
    }
}

/// What to do at one opportunity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Decision {
    /// No track is due (or tracking is off).
    Idle,
    /// A track is due but the radio is busy: try at the next opportunity.
    Defer,
    /// Track now.
    Track,
}

/// The tracking schedule of one radio.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tracker {
    enabled: bool,
    /// Time of the last track, or of radio enable before the first one.
    last_us: u64,
    stats: PhyTrackStats,
}

impl Tracker {
    /// A radio whose PHY was enabled (and calibrated) at `enabled_at_us`.
    pub(crate) const fn new(enabled_at_us: u64) -> Self {
        Self {
            enabled: true,
            last_us: enabled_at_us,
            stats: PhyTrackStats::new(),
        }
    }

    /// Turn tracking off or back on (lab A/B comparisons only).
    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    /// Whether a track is due at `now_us` (monotonic, never wraps).
    pub(crate) fn due(&self, now_us: u64) -> bool {
        self.enabled && now_us.saturating_sub(self.last_us) >= PERIOD_US
    }

    /// The decision at `now_us`; `radio_idle` is only consulted when a
    /// track is due.
    pub(crate) fn decide(&self, now_us: u64, radio_idle: impl FnOnce() -> bool) -> Decision {
        if !self.due(now_us) {
            Decision::Idle
        } else if radio_idle() {
            Decision::Track
        } else {
            Decision::Defer
        }
    }

    /// A due track was put off.
    pub(crate) fn deferred(&mut self) {
        self.stats.deferred = self.stats.deferred.wrapping_add(1);
    }

    /// The track decided at `now_us` ran and took `took_us`.
    pub(crate) fn tracked(&mut self, now_us: u64, took_us: u32) {
        let late = now_us
            .saturating_sub(self.last_us)
            .saturating_sub(PERIOD_US);
        self.stats.max_late_us = self.stats.max_late_us.max(saturate_u32(late));
        self.stats.tracks = self.stats.tracks.wrapping_add(1);
        self.stats.last_us = took_us;
        self.stats.max_us = self.stats.max_us.max(took_us);
        self.last_us = now_us;
    }

    pub(crate) fn stats(&self) -> PhyTrackStats {
        self.stats
    }
}

fn saturate_u32(value: u64) -> u32 {
    u32::try_from(value).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_track_is_due_one_period_after_enable() {
        let tracker = Tracker::new(5_000);
        assert!(!tracker.due(5_000));
        assert!(!tracker.due(5_000 + PERIOD_US - 1));
        assert!(tracker.due(5_000 + PERIOD_US));
    }

    #[test]
    fn tracks_follow_each_other_one_period_apart() {
        let mut tracker = Tracker::new(0);
        tracker.tracked(PERIOD_US, 120);
        assert!(!tracker.due(2 * PERIOD_US - 1));
        assert!(tracker.due(2 * PERIOD_US));
        assert_eq!(tracker.stats().tracks, 1);
        assert_eq!(tracker.stats().max_late_us, 0);
    }

    #[test]
    fn a_busy_radio_defers_without_moving_the_schedule() {
        let mut tracker = Tracker::new(0);
        let mut asked = 0;
        assert_eq!(
            tracker.decide(PERIOD_US - 1, || {
                asked += 1;
                true
            }),
            Decision::Idle
        );
        assert_eq!(asked, 0, "the radio is not inspected before a track is due");
        assert_eq!(tracker.decide(PERIOD_US, || false), Decision::Defer);
        tracker.deferred();
        assert_eq!(tracker.decide(PERIOD_US + 200, || false), Decision::Defer);
        tracker.deferred();
        assert_eq!(tracker.decide(PERIOD_US + 400, || true), Decision::Track);
        tracker.tracked(PERIOD_US + 400, 90);
        let stats = tracker.stats();
        assert_eq!((stats.tracks, stats.deferred), (1, 2));
        assert_eq!(stats.max_late_us, 400);
        // The next period counts from the track, not from its due time.
        assert!(!tracker.due(2 * PERIOD_US + 399));
        assert!(tracker.due(2 * PERIOD_US + 400));
    }

    #[test]
    fn a_long_sleep_makes_one_track_due_at_wake() {
        // Retained light sleep: the PHY was off for a minute; ESP-IDF tracks
        // once when the PHY is enabled again, not once per missed period.
        let mut tracker = Tracker::new(0);
        tracker.tracked(PERIOD_US, 100);
        let wake = 61 * PERIOD_US;
        assert_eq!(tracker.decide(wake, || true), Decision::Track);
        tracker.tracked(wake, 100);
        assert!(!tracker.due(wake + 1));
        assert_eq!(tracker.stats().tracks, 2);
    }

    #[test]
    fn durations_keep_the_last_and_the_longest() {
        let mut tracker = Tracker::new(0);
        tracker.tracked(PERIOD_US, 300);
        tracker.tracked(2 * PERIOD_US, 120);
        let stats = tracker.stats();
        assert_eq!((stats.last_us, stats.max_us), (120, 300));
    }

    #[test]
    fn disabled_tracking_is_never_due() {
        let mut tracker = Tracker::new(0);
        tracker.set_enabled(false);
        assert_eq!(tracker.decide(10 * PERIOD_US, || true), Decision::Idle);
        tracker.set_enabled(true);
        assert_eq!(tracker.decide(10 * PERIOD_US, || true), Decision::Track);
    }

    #[test]
    fn a_clock_behind_the_schedule_is_not_due() {
        let tracker = Tracker::new(10 * PERIOD_US);
        assert!(!tracker.due(0));
    }
}

//! Energy detection on the 802.15.4 MAC, below the esp-radio driver.
//!
//! esp-radio 1.0.0-beta.1 has no energy-detect call. One measurement here
//! follows ESP-IDF's `ieee802154_energy_detect` (v5.5.1
//! `esp_ieee802154_dev.c`): STOP, ED_SCAN_DURATION, ED_START, wait for
//! ED_DONE, read `ED_SCAN_CFG.ed_rss`.
//!
//! Only call it through [`crate::radio::Radio::energy_detect`], which first
//! makes the driver idle on the channel: STOP must never cut an automatic
//! ACK the driver is waiting for. The measurement runs in a critical section
//! so the driver's `MODEM_ZB_MAC` handler cannot see (and clear) the
//! ED_DONE event, and the event is cleared before the section ends.

use esp_hal::peripherals::IEEE802154;
use esp_hal::time::{Duration, Instant};

use crate::radio;

/// `EVENT_STATUS` / `EVENT_EN` bit of a finished ED scan (esp-radio
/// `Event::EdDone`, ESP-IDF `IEEE802154_EVENT_ED_DONE`).
const EVENT_ED_DONE: u32 = 1 << 6;

/// Length of one measurement: 8 symbols (128 µs).
pub const SAMPLE_SYMBOLS: u32 = 8;

/// Guard for one measurement in the critical section.
const SAMPLE_TIMEOUT: Duration = Duration::from_millis(5);

/// Measure once on the channel the driver last loaded; `None` when ED_DONE
/// did not arrive within [`SAMPLE_TIMEOUT`].
pub fn sample() -> Option<i8> {
    let regs = IEEE802154::regs();
    critical_section::with(|_| {
        radio::stop();
        regs.event_status()
            .write(|w| unsafe { w.event_status().bits(EVENT_ED_DONE as u16) });
        let events_enabled = regs.event_en().read().event_en().bits();
        regs.event_en()
            .write(|w| unsafe { w.event_en().bits(events_enabled | EVENT_ED_DONE as u16) });
        regs.ed_scan_duration()
            .write(|w| unsafe { w.ed_scan_duration().bits(SAMPLE_SYMBOLS) });
        radio::set_command(radio::COMMAND_ED_START);

        let start = Instant::now();
        let done = loop {
            if u32::from(regs.event_status().read().event_status().bits()) & EVENT_ED_DONE != 0 {
                break true;
            }
            if start.elapsed() > SAMPLE_TIMEOUT {
                break false;
            }
        };
        let rss = regs.ed_scan_cfg().read().ed_rss().bits() as i8;
        radio::stop();
        regs.event_status()
            .write(|w| unsafe { w.event_status().bits(EVENT_ED_DONE as u16) });
        regs.event_en()
            .write(|w| unsafe { w.event_en().bits(events_enabled) });
        done.then_some(rss)
    })
}

/// Minimum, mean and maximum of `count` samples, about 1 ms apart.
#[derive(Clone, Copy, Debug, Default)]
pub struct Summary {
    pub samples: u16,
    pub timeouts: u16,
    pub min_dbm: i8,
    pub mean_dbm: i8,
    pub max_dbm: i8,
}

pub fn measure(count: u16) -> Summary {
    let mut summary = Summary {
        samples: 0,
        timeouts: 0,
        min_dbm: i8::MAX,
        mean_dbm: 0,
        max_dbm: i8::MIN,
    };
    let mut sum: i32 = 0;
    for _ in 0..count {
        match sample() {
            Some(dbm) => {
                summary.samples += 1;
                sum += i32::from(dbm);
                summary.min_dbm = summary.min_dbm.min(dbm);
                summary.max_dbm = summary.max_dbm.max(dbm);
            }
            None => summary.timeouts += 1,
        }
        let pause = Instant::now();
        while pause.elapsed() < Duration::from_millis(1) {}
    }
    if summary.samples > 0 {
        summary.mean_dbm = (sum / i32::from(summary.samples)) as i8;
    } else {
        summary.min_dbm = 0;
        summary.max_dbm = 0;
    }
    summary
}

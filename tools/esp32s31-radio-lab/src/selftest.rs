//! `selftest`: the radio checks that need no second device.
//!
//! What it proves and what it does not is listed in README.md ("Self-test");
//! reception and the hardware auto-ACK need a peer (the nRF52840 radio lab,
//! README.md "Two-radio checks").

use esp_hal::time::{Duration, Instant};
use radio_lab_protocol::{Hex, TxStatus};

use crate::radio::{self, Mode, Radio};

/// Samples per channel of the ED sweep.
const ED_SAMPLES: u16 = 16;
/// Plausible ED readings (dBm): the receiver floor is about -100 dBm, the
/// MAC's ED range ends at 0.
const ED_PLAUSIBLE: core::ops::RangeInclusive<i8> = -120..=10;
/// Energy-check attempts per channel before a busy channel counts as a
/// failure.
const TX_ATTEMPTS: u8 = 3;
/// PAN and short address nobody uses: a frame to them is never ACKed.
const NOBODY: u16 = 0x5a5a;

/// Minimum, mean and maximum of energy-detect samples about 1 ms apart.
#[derive(Clone, Copy, Debug, Default)]
pub struct EdSummary {
    pub samples: u16,
    /// Samples the driver refused or did not finish.
    pub failures: u16,
    pub min_dbm: i8,
    pub mean_dbm: i8,
    pub max_dbm: i8,
}

impl EdSummary {
    pub fn measure(radio: &mut Radio, count: u16) -> Self {
        let mut summary = Self {
            min_dbm: i8::MAX,
            max_dbm: i8::MIN,
            ..Self::default()
        };
        let mut sum: i32 = 0;
        for _ in 0..count {
            match radio.energy_detect_sample() {
                Ok(dbm) => {
                    summary.samples += 1;
                    sum += i32::from(dbm);
                    summary.min_dbm = summary.min_dbm.min(dbm);
                    summary.max_dbm = summary.max_dbm.max(dbm);
                }
                Err(_) => summary.failures += 1,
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
}

pub fn run(radio: &mut Radio, sequence: &mut u8) {
    let channel = radio.channel();
    let mode = radio.mode();
    let mut pass = 0u16;
    let mut fail = 0u16;
    let mut verdict = |ok: bool| {
        if ok {
            pass += 1;
        } else {
            fail += 1;
        }
        if ok { "ok" } else { "fail" }
    };

    let date = radio.mac_date();
    outln!(
        "selftest: mac_date: {:#010x} {}",
        date,
        verdict(date != 0 && date != u32::MAX)
    );

    // The PHY library's table: non-empty and ascending.
    let table = radio::tx_power_table();
    let ascending = table.windows(2).all(|pair| pair[0] < pair[1]);
    outln!(
        "selftest: txpower_table: {:?} {}",
        table,
        verdict(!table.is_empty() && ascending)
    );

    // ED with the receiver on: each sample goes through the driver, which
    // refuses while a frame is being received or acknowledged.
    if let Err(error) = radio.listen(Mode::Promiscuous) {
        outln!("selftest: listen: {error} {}", verdict(false));
    }
    for ch in radio_lab_protocol::MIN_CHANNEL..=radio_lab_protocol::MAX_CHANNEL {
        let summary = match radio.set_channel(ch) {
            Ok(()) => EdSummary::measure(radio, ED_SAMPLES),
            Err(_) => EdSummary {
                failures: ED_SAMPLES,
                ..EdSummary::default()
            },
        };
        let ok = summary.failures == 0
            && summary.samples == ED_SAMPLES
            && ED_PLAUSIBLE.contains(&summary.min_dbm)
            && ED_PLAUSIBLE.contains(&summary.max_dbm);
        outln!(
            "selftest: ed: channel: {} samples: {} failures: {} min: {} mean: {} max: {} {}",
            ch,
            summary.samples,
            summary.failures,
            summary.min_dbm,
            summary.mean_dbm,
            summary.max_dbm,
            verdict(ok)
        );
    }

    // One MAC beacon request (harmless, ignored by end devices) per channel,
    // after an energy check, retried on a busy channel.
    for ch in radio_lab_protocol::MIN_CHANNEL..=radio_lab_protocol::MAX_CHANNEL {
        let mut status = TxStatus::Error;
        let mut tries = 0;
        if radio.set_channel(ch).is_ok() {
            while tries < TX_ATTEMPTS {
                tries += 1;
                *sequence = sequence.wrapping_add(1);
                let frame = [0x03, 0x08, *sequence, 0xff, 0xff, 0xff, 0xff, 0x07];
                status = radio.transmit(&frame, true, false).status;
                if status != TxStatus::CcaBusy {
                    break;
                }
            }
        }
        outln!(
            "selftest: tx: channel: {} status: {} tries: {} {}",
            ch,
            status.as_str(),
            tries,
            verdict(status == TxStatus::Sent)
        );
    }

    // ACK-wait path: a data frame with AR set to an unused PAN/address ends
    // as no_ack after the software ACK window.
    let restored = radio.set_channel(channel);
    *sequence = sequence.wrapping_add(1);
    let [pan_lo, pan_hi] = NOBODY.to_le_bytes();
    let frame = [
        0x61, 0x88, *sequence, pan_lo, pan_hi, pan_lo, pan_hi, 0x00, 0x00, 0x00,
    ];
    let start = Instant::now();
    let outcome = radio.transmit(&frame, false, true);
    let elapsed = start.elapsed().as_micros();
    outln!(
        "selftest: ack_wait: frame: {} status: {} elapsed_us: {} {}",
        Hex(&frame),
        outcome.status.as_str(),
        elapsed,
        verdict(restored.is_ok() && outcome.status == TxStatus::NoAck)
    );

    match mode {
        Mode::Sleep => radio.sleep(),
        other => {
            let _ = radio.listen(other);
        }
    }
    outln!("selftest_done: pass: {pass} fail: {fail}");
}

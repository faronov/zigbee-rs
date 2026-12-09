//! `selftest`: the radio checks that need no second device.
//!
//! What it proves and what it does not is listed in README.md ("Self-test");
//! reception and the hardware auto-ACK need a peer (the nRF52840 radio lab,
//! README.md "Two-radio checks").

use esp_hal::time::Instant;
use esp_println::println;
use radio_lab_protocol::{Hex, TxStatus};

use crate::ed;
use crate::radio::{Mode, Radio};

/// Samples per channel of the ED sweep.
const ED_SAMPLES: u16 = 16;
/// Plausible ED readings (dBm): the receiver floor is about -100 dBm, the
/// MAC's ED range ends at 0.
const ED_PLAUSIBLE: core::ops::RangeInclusive<i8> = -120..=10;
/// CCA attempts per channel before a busy channel counts as a failure.
const TX_ATTEMPTS: u8 = 3;
/// PAN and short address nobody uses: a frame to them is never ACKed.
const NOBODY: u16 = 0x5a5a;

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
    println!(
        "selftest: mac_date: {:#010x} {}",
        date,
        verdict(date != 0 && date != u32::MAX)
    );

    // ED on every channel, with the receiver on (promiscuous) before and
    // after: each measurement idles the driver first.
    radio.listen(Mode::Promiscuous);
    for ch in radio_lab_protocol::MIN_CHANNEL..=radio_lab_protocol::MAX_CHANNEL {
        let (ok, line) = match radio.energy_detect(ch, ED_SAMPLES) {
            Ok(summary) => (
                summary.timeouts == 0
                    && summary.samples == ED_SAMPLES
                    && ED_PLAUSIBLE.contains(&summary.min_dbm)
                    && ED_PLAUSIBLE.contains(&summary.max_dbm),
                summary,
            ),
            Err(_) => (false, ed::Summary::default()),
        };
        println!(
            "selftest: ed: channel: {} samples: {} timeouts: {} min: {} mean: {} max: {} {}",
            ch,
            line.samples,
            line.timeouts,
            line.min_dbm,
            line.mean_dbm,
            line.max_dbm,
            verdict(ok)
        );
    }

    // One MAC beacon request (harmless, ignored by end devices) per channel,
    // with CCA, retried on a busy channel.
    for ch in radio_lab_protocol::MIN_CHANNEL..=radio_lab_protocol::MAX_CHANNEL {
        radio.set_channel(ch);
        let mut status = TxStatus::Error;
        let mut tries = 0;
        while tries < TX_ATTEMPTS {
            tries += 1;
            *sequence = sequence.wrapping_add(1);
            let frame = [0x03, 0x08, *sequence, 0xff, 0xff, 0xff, 0xff, 0x07];
            status = radio.transmit(&frame, true, false).status;
            if status != TxStatus::CcaBusy {
                break;
            }
        }
        println!(
            "selftest: tx: channel: {} status: {} tries: {} {}",
            ch,
            status.as_str(),
            tries,
            verdict(status == TxStatus::Sent)
        );
    }

    // ACK-wait path: a data frame with AR set to an unused PAN/address must
    // end as no_ack, after the MAC's ACK timeout rather than the driver's
    // 200 ms timer.
    radio.set_channel(channel);
    *sequence = sequence.wrapping_add(1);
    let [pan_lo, pan_hi] = NOBODY.to_le_bytes();
    let frame = [
        0x61, 0x88, *sequence, pan_lo, pan_hi, pan_lo, pan_hi, 0x00, 0x00, 0x00,
    ];
    let start = Instant::now().duration_since_epoch().as_micros();
    let outcome = radio.transmit(&frame, false, true);
    let elapsed = outcome.end_us.map_or(0, |end| end.saturating_sub(start));
    println!(
        "selftest: ack_wait: frame: {} status: {} abort_reason: {} elapsed_us: {} {}",
        Hex(&frame),
        outcome.status.as_str(),
        outcome.abort_reason,
        elapsed,
        verdict(outcome.status == TxStatus::NoAck)
    );

    radio.set_channel(channel);
    match mode {
        Mode::Sleep => radio.sleep(),
        other => radio.listen(other),
    }
    // Every reconfiguration above was a CCA-refused PIB reload; none may
    // have reached the air.
    let escapes = radio.pib_reload_escapes();
    println!(
        "selftest: pib_reload_escapes: {} {}",
        escapes,
        verdict(escapes == 0)
    );
    println!("selftest_done: pass: {pass} fail: {fail}");
}

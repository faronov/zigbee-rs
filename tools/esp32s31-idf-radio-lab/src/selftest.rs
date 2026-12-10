//! `selftest`: the checks that need no second radio, one `selftest:` line
//! each, ending with `selftest_done: pass: N fail: M` (README.md, "What each
//! command proves").

use radio_lab_protocol::{self as proto, Hex, TxStatus};

use crate::lab::{Lab, summary};

/// Samples per channel of the ED sweep.
const ED_SAMPLES: u16 = 16;
/// Plausible ED readings (dBm): the receiver floor is about -100 dBm.
const ED_PLAUSIBLE: core::ops::RangeInclusive<i8> = -100..=5;
/// CCA attempts per channel before a busy channel counts as a failure.
const TX_ATTEMPTS: u8 = 3;
/// PAN and short address nobody uses: a frame to them is never ACKed.
const NOBODY: u16 = 0x5a5a;

pub fn run(lab: &mut Lab) {
    if lab.phy().is_none() {
        outln!("selftest_done: pass: 0 fail: 1");
        return;
    }
    let channel = lab.channel;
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

    // IdfRadioPhy::new succeeded: callbacks registered, radio enabled, AES
    // KATs and RNG start-up test run. The power range is the PHY library's
    // table (bt_bb_get_tx_pwr_table).
    let caps = zigbee_mac::RadioPhy::capabilities(lab.phy().expect("checked above"));
    outln!(
        "selftest: txpower_range: {}..{} {}",
        caps.tx_power_min,
        caps.tx_power_max,
        verdict(caps.tx_power_min < caps.tx_power_max && caps.hardware_auto_ack)
    );

    let (aes_pass, aes_fail) = lab.aes();
    outln!("selftest: aes {}", verdict(aes_fail == 0 && aes_pass == 2));
    let rng = lab.rng(4);
    outln!("selftest: rng {}", verdict(rng));
    let eui = lab.eui64();
    outln!(
        "selftest: eui64 {}",
        verdict(eui.is_some_and(|e| e != [0; 8] && e != [0xff; 8]))
    );

    // ED with the receiver on.
    for ch in proto::MIN_CHANNEL..=proto::MAX_CHANNEL {
        let (values, failures) = match lab.set_channel(ch) {
            Ok(()) => lab.ed_samples(ED_SAMPLES),
            Err(_) => (Vec::new(), ED_SAMPLES),
        };
        let (min, mean, max) = summary(&values);
        let ok = failures == 0
            && values.len() == usize::from(ED_SAMPLES)
            && ED_PLAUSIBLE.contains(&min)
            && ED_PLAUSIBLE.contains(&max);
        outln!(
            "selftest: ed: channel: {} samples: {} failures: {} min: {} mean: {} max: {} {}",
            ch,
            values.len(),
            failures,
            min,
            mean,
            max,
            verdict(ok)
        );
    }

    // One MAC beacon request (ignored by end devices) per channel: CCA + TX
    // through try_transmit, retried on a busy channel.
    for ch in proto::MIN_CHANNEL..=proto::MAX_CHANNEL {
        let mut status = TxStatus::Error;
        let mut tries = 0;
        if lab.set_channel(ch).is_ok() {
            while tries < TX_ATTEMPTS {
                tries += 1;
                lab.sequence = lab.sequence.wrapping_add(1);
                let frame = [0x03, 0x08, lab.sequence, 0xff, 0xff, 0xff, 0xff, 0x07];
                status = lab.transmit_once(&frame, false);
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

    // Hardware ACK wait: AR data frame to an unused PAN/address ends as
    // no_ack (driver TX failed NO_ACK after its ACK timeout), with the
    // filter on (the driver receives ACKs only then).
    let restored = lab.set_channel(channel);
    let mode = lab.mode;
    if !matches!(mode, crate::lab::Mode::Filter(_)) {
        lab.mode = crate::lab::Mode::Filter(crate::lab::Filter {
            pan_id: 0xffff,
            short: 0xffff,
        });
        let _ = lab.apply_mode();
    }
    lab.sequence = lab.sequence.wrapping_add(1);
    let [pan_lo, pan_hi] = NOBODY.to_le_bytes();
    let frame = [
        0x61,
        0x88,
        lab.sequence,
        pan_lo,
        pan_hi,
        pan_lo,
        pan_hi,
        0x00,
        0x00,
        0x00,
    ];
    let start = crate::lab::now_us();
    let mut status = TxStatus::CcaBusy;
    for _ in 0..TX_ATTEMPTS {
        status = lab.transmit_once(&frame, true);
        if status != TxStatus::CcaBusy {
            break;
        }
    }
    let elapsed = crate::lab::now_us() - start;
    outln!(
        "selftest: ack_wait: frame: {} status: {} elapsed_us: {} {}",
        Hex(&frame),
        status.as_str(),
        elapsed,
        verdict(restored.is_ok() && status == TxStatus::NoAck)
    );
    lab.mode = mode;
    let _ = lab.apply_mode();

    let stats = esp_idf_radio::radio_stats();
    outln!(
        "selftest: handle_done_failed: {} tx_timeouts: {} ed_timeouts: {} {}",
        stats.handle_done_failed,
        stats.tx_timeouts,
        stats.ed_timeouts,
        verdict(stats.handle_done_failed == 0 && stats.tx_timeouts == 0 && stats.ed_timeouts == 0)
    );
    outln!("selftest_done: pass: {pass} fail: {fail}");
}

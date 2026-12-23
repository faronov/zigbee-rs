//! Replays and TempMaster choice, as seen on real networks: a proxy that
//! forwards a GPDF minutes late (Koenkk/zigbee2mqtt#33661), an old
//! Commissioning GPDF repeated while the window is open, and proxies that
//! forward first but cannot deliver the reply.

use super::*;
use crate::cluster::{GppGpdLink, ProxyInfo};
use crate::commissioning::CommissioningSecurity;
use zigbee_crypto::SoftwareAesProvider;

const GPD: GpdId = GpdId::SrcId(0x1234_5678);
const KEY: AesKey = [0xC5; 16];
const OTHER_KEY: AesKey = [0x3A; 16];
const OWN: u16 = 0x4A76;
/// The late copies of zigbee2mqtt#33661 came 136 to 202 s after the press.
const LATE_MS: u32 = 137_000;

type S = Sink<4, 4>;

fn sink() -> S {
    let mut s = S::new(SinkConfig {
        security_level: 0,
        exit_mode: exit_mode_attr::ON_WINDOW_EXPIRATION,
        commissioning_window_s: 600,
        ..SinkConfig::default()
    });
    s.set_own_address(OWN, [1, 2, 3, 4, 5, 6, 7, 8], 0x1A62);
    s.set_operational_channel(15);
    s.enter_commissioning(0, false).unwrap();
    s
}

/// A Commissioning payload; `security`: (level, key, outgoing counter).
fn commissioning(
    mac_seq_cap: bool,
    security: Option<(SecurityLevel, AesKey, Option<u32>)>,
) -> heapless::Vec<u8, 64> {
    let p = CommissioningPayload {
        device_id: 0x02,
        mac_seq_num_capability: mac_seq_cap,
        rx_on_capability: false,
        pan_id_request: false,
        security_key_request: false,
        fixed_location: false,
        security: security.map(|(level, key, outgoing_counter)| CommissioningSecurity {
            level,
            key_type: KeyType::IndividualKey,
            key: Some((key, None)),
            outgoing_counter,
        }),
        app_info: None,
    };
    let mut b = [0u8; 64];
    let n = p.encode(&mut b).unwrap();
    heapless::Vec::from_slice(&b[..n]).unwrap()
}

fn l3(key: AesKey, counter: u32) -> heapless::Vec<u8, 64> {
    commissioning(true, Some((SecurityLevel::Encrypted, key, Some(counter))))
}

/// A proxy: short address, bidirectional capability bit, GPP-GPD link.
#[derive(Clone, Copy)]
struct Proxy(u16, bool, u8);
const EXCELLENT: u8 = 0xE0;
const HIGH: u8 = 0xA0;
const POOR: u8 = 0x10;
const PROXY: Proxy = Proxy(0x1111, true, EXCELLENT);

fn send(s: &mut S, command_id: u8, payload: &[u8], now: u32) -> SinkOutcome {
    let command = ServerCommand {
        src_nwk: 0x1111,
        unicast: false,
        tsn: 1,
        command_id,
        payload,
    };
    s.on_server_command(&mut SoftwareAesProvider, &command, now)
        .unwrap()
        .1
        .unwrap()
}

/// `command` in a GP Commissioning Notification from `proxy`.
fn commission_via(
    s: &mut S,
    proxy: Proxy,
    counter: u32,
    rx_after_tx: bool,
    payload: &[u8],
    now: u32,
) -> SinkOutcome {
    let n = CommissioningNotification {
        gpd_id: GPD,
        rx_after_tx,
        security_level: SecurityLevel::None,
        key_type: KeyType::NoKey,
        security_failed: None,
        bidirectional_cap: proxy.1,
        frame_counter: counter,
        command_id: cmd::COMMISSIONING,
        payload: Some(payload),
        proxy_info: ProxyInfo::Link {
            gpp_short: proxy.0,
            link: GppGpdLink(proxy.2),
        },
    };
    let mut b = [0u8; 96];
    let len = n.encode(&mut b).unwrap();
    send(s, server_cmd::COMMISSIONING_NOTIFICATION, &b[..len], now)
}

/// `command` in a GP Notification at `level`.
fn notify(
    s: &mut S,
    level: SecurityLevel,
    counter: u32,
    command_id: u8,
    payload: &[u8],
    now: u32,
) -> SinkOutcome {
    let n = Notification {
        gpd_id: GPD,
        also_unicast: false,
        also_derived_group: false,
        also_commissioned_group: true,
        security_level: level,
        key_type: if level.is_protected() {
            KeyType::IndividualKey
        } else {
            KeyType::NoKey
        },
        rx_after_tx: false,
        tx_queue_full: true,
        bidirectional_cap: false,
        frame_counter: counter,
        command_id,
        payload: Some(payload),
        proxy_info: ProxyInfo::None,
    };
    let mut b = [0u8; 96];
    let len = n.encode(&mut b).unwrap();
    send(s, server_cmd::NOTIFICATION, &b[..len], now)
}

fn unsecured(mac_seq_cap: bool) -> S {
    let mut s = sink();
    assert_eq!(
        commission_via(
            &mut s,
            PROXY,
            1,
            false,
            &commissioning(mac_seq_cap, None),
            10
        ),
        SinkOutcome::Commissioned
    );
    s
}

fn failures(s: &mut S) -> heapless::Vec<SinkDrop, 4> {
    let mut v = heapless::Vec::new();
    while let Some(e) = s.take_event() {
        if let SinkEvent::CommissioningFailed { reason, .. } = e {
            v.push(reason).unwrap();
        }
    }
    v
}

/// TempMasters of the GP Responses the sink sends up to `now`.
fn temp_masters(s: &mut S, now: u32) -> heapless::Vec<u16, 4> {
    let mut v = heapless::Vec::new();
    while let Some(tx) = s.poll(now) {
        if let TxFrame::GpCommand {
            command_id: client_cmd::RESPONSE,
            payload,
        } = &tx.tx.frame
        {
            v.push(Response::decode(payload).unwrap().temp_master_short)
                .unwrap();
        }
    }
    v
}

const UNSECURED: SecurityLevel = SecurityLevel::None;
const TOGGLE: u8 = cmd::TOGGLE;

#[test]
fn a_late_copy_of_an_unsecured_press_is_a_duplicate() {
    for cap in [true, false] {
        let mut s = unsecured(cap);
        for (seq, command) in [(20, 0x69), (21, 0x6A)] {
            let at = 1_000 + seq;
            assert_eq!(
                notify(&mut s, UNSECURED, seq, command, &[2], at),
                SinkOutcome::PassedThrough
            );
        }
        for (seq, command) in [(20, 0x69), (21, 0x6A)] {
            assert_eq!(
                notify(&mut s, UNSECURED, seq, command, &[2], LATE_MS + seq),
                SinkOutcome::Dropped(SinkDrop::Duplicate),
                "capability {cap}, sequence number {seq}"
            );
        }
        // The next press is new.
        assert_eq!(
            notify(&mut s, UNSECURED, 22, 0x69, &[2], LATE_MS + 100),
            SinkOutcome::PassedThrough
        );
    }
}

/// A frame overtaken by a later one through another proxy was never seen:
/// it is late, not a duplicate.
#[test]
fn an_overtaken_unsecured_frame_is_not_a_duplicate() {
    let mut s = unsecured(true);
    for seq in [31, 30, 32] {
        assert_eq!(
            notify(&mut s, UNSECURED, seq, TOGGLE, &[], 1_000 + seq),
            SinkOutcome::PassedThrough
        );
    }
}

/// What the memory of an unsecured GPD leaves: another command with the
/// same sequence number, the same number after the memory moved on, and a
/// GPD silent for longer than the memory lasts are new frames.
#[test]
fn a_reused_sequence_number_is_a_new_frame() {
    let mut s = unsecured(true);
    let accepted = SinkOutcome::PassedThrough;
    assert_eq!(notify(&mut s, UNSECURED, 7, 0x20, &[], 1_000), accepted);
    assert_eq!(notify(&mut s, UNSECURED, 7, 0x21, &[], 9_000), accepted);
    // A full round of the 8-bit number.
    for i in 8..=(256 + 7) {
        let at = 10_000 + i * 2_100;
        assert_eq!(notify(&mut s, UNSECURED, i & 0xFF, 0x20, &[], at), accepted);
    }
    let last = 10_000 + (256 + 7) * 2_100;
    assert_eq!(
        notify(&mut s, UNSECURED, 7, 0x20, &[], last + 5_000),
        SinkOutcome::Dropped(SinkDrop::Duplicate)
    );
    let quiet = last + crate::dup::RECENT_TIMEOUT_MS;
    assert_eq!(notify(&mut s, UNSECURED, 7, 0x20, &[], quiet), accepted);
}

/// A GPD without the sequence number capability picks random numbers: only
/// its last few frames count, so few new presses are lost.
#[test]
fn a_random_sequence_number_is_remembered_briefly() {
    let mut s = unsecured(false);
    for seq in [200, 3, 90, 41, 77] {
        assert_eq!(
            notify(&mut s, UNSECURED, seq, TOGGLE, &[], 1_000 + seq),
            SinkOutcome::PassedThrough
        );
    }
    assert_eq!(
        notify(&mut s, UNSECURED, 200, TOGGLE, &[], 20_000),
        SinkOutcome::PassedThrough
    );
    assert_eq!(
        notify(&mut s, UNSECURED, 77, TOGGLE, &[], 30_000),
        SinkOutcome::Dropped(SinkDrop::Duplicate)
    );
}

#[test]
fn recommissioning_keeps_what_an_unsecured_gpd_sent() {
    let mut s = unsecured(true);
    notify(&mut s, UNSECURED, 20, TOGGLE, &[], 1_000);
    assert_eq!(
        commission_via(&mut s, PROXY, 21, false, &commissioning(true, None), 5_000),
        SinkOutcome::Commissioned
    );
    assert_eq!(
        notify(&mut s, UNSECURED, 20, TOGGLE, &[], LATE_MS),
        SinkOutcome::Dropped(SinkDrop::Duplicate)
    );
}

#[test]
fn a_late_copy_of_a_secured_press_is_stale() {
    let mut s = sink();
    commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 10);
    let level = SecurityLevel::Encrypted;
    assert_eq!(
        notify(&mut s, level, 11, 0x69, &[2], 1_000),
        SinkOutcome::PassedThrough
    );
    assert_eq!(
        notify(&mut s, level, 11, 0x69, &[2], LATE_MS),
        SinkOutcome::Dropped(SinkDrop::Stale)
    );
}

/// The replayed Commissioning GPDF of zigbee2mqtt#33661's proxies, or an
/// attacker's: the counter it carries is behind what the sink accepted.
#[test]
fn a_replayed_commissioning_does_not_lower_the_counter() {
    let mut s = sink();
    let old = l3(KEY, 10);
    commission_via(&mut s, PROXY, 1, false, &old, 10);
    let level = SecurityLevel::Encrypted;
    notify(&mut s, level, 200, TOGGLE, &[], 1_000);
    s.take_dirty();
    while s.poll(1_000).is_some() {}
    failures(&mut s);
    assert_eq!(
        commission_via(&mut s, PROXY, 1, false, &old, LATE_MS),
        SinkOutcome::Dropped(SinkDrop::Stale)
    );
    assert_eq!(s.entries()[0].frame_counter, 200);
    assert!(!s.take_dirty() && s.poll(LATE_MS).is_none());
    // Far behind: a GPD that lost its counter. The application learns why
    // it is refused (it has to be removed first).
    assert_eq!(&failures(&mut s)[..], &[SinkDrop::Stale]);
    // The recorded press of that time stays refused.
    assert_eq!(
        notify(&mut s, level, 150, TOGGLE, &[], LATE_MS + 100),
        SinkOutcome::Dropped(SinkDrop::Stale)
    );
}

/// Copies of one commissioning that arrive out of order are not a failed
/// commissioning.
#[test]
fn an_overtaken_commissioning_copy_is_not_reported() {
    let mut s = sink();
    commission_via(&mut s, PROXY, 2, false, &l3(KEY, 11), 10);
    assert_eq!(
        commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 60),
        SinkOutcome::Dropped(SinkDrop::Stale)
    );
    assert!(failures(&mut s).is_empty());
    // A later one refreshes the pairing.
    assert_eq!(
        commission_via(&mut s, PROXY, 3, false, &l3(KEY, 12), 120),
        SinkOutcome::Commissioned
    );
    assert_eq!(s.entries()[0].frame_counter, 12);
}

/// A Commissioning GPDF is not authenticated: it changes neither the key
/// nor the level of a paired GPD, and names no counter for free.
#[test]
fn a_commissioning_does_not_replace_a_key() {
    let level = SecurityLevel::Encrypted;
    for rx_after_tx in [false, true] {
        for (what, payload, refused) in [
            ("another key", l3(OTHER_KEY, 5_000), true),
            ("no security", commissioning(true, None), true),
            (
                "a lower level",
                commissioning(
                    true,
                    Some((SecurityLevel::FullCounterMic, KEY, Some(5_000))),
                ),
                true,
            ),
            (
                "no counter",
                commissioning(true, Some((level, KEY, None))),
                false,
            ),
        ] {
            let mut s = sink();
            commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 10);
            notify(&mut s, level, 200, TOGGLE, &[], 1_000);
            failures(&mut s);
            let outcome = commission_via(&mut s, PROXY, 9, rx_after_tx, &payload, 5_000);
            if refused {
                assert_eq!(
                    outcome,
                    SinkOutcome::Dropped(SinkDrop::SecurityMismatch),
                    "{what}"
                );
                assert_eq!(
                    &failures(&mut s)[..],
                    &[SinkDrop::SecurityMismatch],
                    "{what}"
                );
            }
            let e = &s.entries()[0];
            assert_eq!(
                (e.key, e.security_level, e.frame_counter),
                (Some(KEY), level, 200),
                "{what}, rxAfterTx {rx_after_tx}"
            );
            // Removing the GPD is the user's consent to a new key.
            assert!(s.remove(&GPD));
            assert_eq!(
                commission_via(&mut s, PROXY, 10, false, &l3(OTHER_KEY, 3), 9_000),
                SinkOutcome::Commissioned
            );
        }
    }
}

#[test]
fn an_unsecured_gpd_may_become_secured() {
    let mut s = unsecured(true);
    assert_eq!(
        commission_via(&mut s, PROXY, 2, false, &l3(KEY, 4), 5_000),
        SinkOutcome::Commissioned
    );
    assert_eq!(s.entries()[0].key, Some(KEY));
}

const ONE_WAY: Proxy = Proxy(0x2222, false, EXCELLENT);
const CAPABLE: Proxy = Proxy(0x3333, true, HIGH);
const WEAK: Proxy = Proxy(0x4444, true, POOR);

/// The first forwarder is not appointed for being first (GP 1.1.1
/// A.3.6.2.3): a proxy that says it can transmit to the GPD, then the best
/// link, within Dmax.
#[test]
fn the_reply_goes_to_the_best_proxy_that_can_transmit() {
    let payload = l3(KEY, 10);
    let mut s = sink();
    for (i, p) in [ONE_WAY, WEAK, CAPABLE].into_iter().enumerate() {
        let outcome = commission_via(&mut s, p, 3, true, &payload, 1_000 + 30 * i as u32);
        assert_eq!(
            outcome,
            if i == 0 {
                SinkOutcome::CommissioningReplySent
            } else {
                SinkOutcome::Dropped(SinkDrop::Duplicate)
            }
        );
        assert!(temp_masters(&mut s, 1_000 + 30 * i as u32).is_empty());
    }
    let due = s.next_deadline().unwrap();
    assert!(due <= 1_100, "{due}");
    assert_eq!(&temp_masters(&mut s, due)[..], &[CAPABLE.0]);
    assert!(temp_masters(&mut s, due + 1_000).is_empty());
}

#[test]
fn an_unbeatable_proxy_is_appointed_at_once() {
    let mut s = sink();
    commission_via(&mut s, PROXY, 3, true, &l3(KEY, 10), 1_000);
    assert_eq!(&temp_masters(&mut s, 1_000)[..], &[PROXY.0]);
}

/// Silicon Labs' Basic Proxy clears the bidirectional bit and still
/// delivers Commissioning Replies: alone, it is appointed.
#[test]
fn a_proxy_without_the_capability_bit_is_the_last_resort() {
    let mut s = sink();
    commission_via(&mut s, ONE_WAY, 3, true, &l3(KEY, 10), 1_000);
    assert_eq!(&temp_masters(&mut s, 1_100)[..], &[ONE_WAY.0]);
}

/// The reply goes out on the GPD's next frame. A GPD that asks once more
/// after that did not get it: another proxy's turn.
#[test]
fn a_proxy_that_does_not_deliver_is_replaced() {
    let mut s = sink();
    let mut appointed = heapless::Vec::<u16, 8>::new();
    for i in 0..6u32 {
        let at = 1_000 + 500 * i;
        for p in [WEAK, CAPABLE] {
            commission_via(&mut s, p, 3 + i, true, &l3(KEY, 10 + i), at);
        }
        for t in temp_masters(&mut s, at + 100) {
            appointed.push(t).unwrap();
        }
    }
    assert_eq!(
        &appointed[..],
        &[CAPABLE.0, CAPABLE.0, WEAK.0, WEAK.0, CAPABLE.0, CAPABLE.0]
    );
}

/// A commissioning without a key counts on the stored one: it does not get
/// to choose a counter for it either. A key the user entered may replace it.
#[cfg(feature = "key-provisioning")]
#[test]
fn a_commissioning_without_a_key_does_not_lower_the_counter() {
    let keyless = |counter| {
        let mut p = CommissioningPayload::decode(&l3(KEY, counter)).unwrap();
        p.security.as_mut().unwrap().key = None;
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        heapless::Vec::<u8, 64>::from_slice(&b[..n]).unwrap()
    };
    let mut s = sink();
    commission_via(&mut s, PROXY, 1, false, &l3(KEY, 200), 10);
    assert_eq!(
        commission_via(&mut s, PROXY, 2, false, &keyless(1), 5_000),
        SinkOutcome::Dropped(SinkDrop::Stale)
    );
    assert_eq!(s.entries()[0].frame_counter, 200);
    s.provision_oob_key(GPD, OTHER_KEY).unwrap();
    assert_eq!(
        commission_via(&mut s, PROXY, 3, false, &keyless(1), 9_000),
        SinkOutcome::Commissioned
    );
    let e = &s.entries()[0];
    assert_eq!((e.key, e.frame_counter), (Some(OTHER_KEY), 1));
}

/// A key this sink hands out replaces the known one only once the GPD
/// proves with its Success that it has it.
#[cfg(feature = "key-provisioning")]
#[test]
fn a_provided_key_needs_the_gpds_proof() {
    let request = |counter| {
        let mut p = CommissioningPayload::decode(&l3(KEY, counter)).unwrap();
        p.security_key_request = true;
        p.rx_on_capability = true;
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        heapless::Vec::<u8, 64>::from_slice(&b[..n]).unwrap()
    };
    let mut s = sink();
    commission_via(&mut s, PROXY, 1, false, &l3(KEY, 200), 10);
    s.set_shared_key(KeyType::GpdGroupKey, OTHER_KEY);
    assert_eq!(
        commission_via(&mut s, PROXY, 2, true, &request(1), 5_000),
        SinkOutcome::CommissioningReplySent
    );
    let e = &s.entries()[0];
    assert_eq!((e.key, e.frame_counter), (Some(KEY), 200));
}

/// Channel Requests elect their TempMaster the same way.
#[cfg(feature = "channel-request")]
#[test]
fn a_channel_configuration_goes_to_the_best_proxy() {
    let mut s = sink();
    for (i, p) in [ONE_WAY, CAPABLE].into_iter().enumerate() {
        let n = CommissioningNotification {
            gpd_id: GpdId::SrcId(0),
            rx_after_tx: true,
            security_level: SecurityLevel::None,
            key_type: KeyType::NoKey,
            security_failed: None,
            bidirectional_cap: p.1,
            frame_counter: 7,
            command_id: cmd::CHANNEL_REQUEST,
            payload: Some(&[0x94]),
            proxy_info: ProxyInfo::Link {
                gpp_short: p.0,
                link: GppGpdLink(p.2),
            },
        };
        let mut b = [0u8; 96];
        let len = n.encode(&mut b).unwrap();
        let id = server_cmd::COMMISSIONING_NOTIFICATION;
        send(&mut s, id, &b[..len], 1_000 + 30 * i as u32);
    }
    assert!(temp_masters(&mut s, 1_030).is_empty());
    assert_eq!(&temp_masters(&mut s, 1_100)[..], &[CAPABLE.0]);
}

/// This node hears the GPD but cannot transmit to it: a proxy's copy of
/// the same GPDF still finds the way.
#[test]
fn a_direct_frame_without_a_transmitter_leaves_the_proxies_copy() {
    let mut s = sink();
    let payload = l3(KEY, 10);
    let mut raw = [0u8; 127];
    let params = GpdfParams {
        frame_type: FrameType::Data,
        auto_commissioning: false,
        src_id: Some(0x1234_5678),
        security_level: SecurityLevel::None,
        individual_key: false,
        rx_after_tx: true,
        to_gpd: false,
        frame_counter: 0,
    };
    let aes = &mut SoftwareAesProvider;
    let len = security::build_gpdf(
        aes,
        None,
        &params,
        3,
        cmd::COMMISSIONING,
        &payload,
        &mut raw,
    )
    .unwrap();
    let mac = crate::frame::parse_mac(&raw[..len]).unwrap();
    let f = crate::frame::parse(&raw[mac.payload_offset..len], mac.seq, None).unwrap();
    assert_eq!(
        s.on_gpdf(aes, &f, 1_000),
        SinkOutcome::Dropped(SinkDrop::NoTempMaster)
    );
    assert_eq!(
        commission_via(&mut s, PROXY, 3, true, &payload, 1_040),
        SinkOutcome::CommissioningReplySent
    );
}

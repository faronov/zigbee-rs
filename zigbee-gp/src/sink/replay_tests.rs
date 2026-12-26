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

/// A frame of the GPD as this node hears it. `key`: its level 3 key and
/// whether it is an individual one.
struct Frame<'a> {
    key: Option<(AesKey, bool)>,
    counter: u32,
    seq: u8,
    rx_after_tx: bool,
    command_id: u8,
    payload: &'a [u8],
}

fn direct(s: &mut S, f: Frame<'_>, now: u32) -> SinkOutcome {
    let aes = &mut SoftwareAesProvider;
    let mut raw = [0u8; 127];
    let params = GpdfParams {
        frame_type: FrameType::Data,
        auto_commissioning: false,
        src_id: Some(0x1234_5678),
        security_level: match f.key {
            Some(_) => SecurityLevel::Encrypted,
            None => SecurityLevel::None,
        },
        individual_key: f.key.is_some_and(|(_, individual)| individual),
        rx_after_tx: f.rx_after_tx,
        to_gpd: false,
        frame_counter: f.counter,
    };
    let key = f.key.map(|(key, _)| key);
    let (seq, id) = (f.seq, f.command_id);
    let len =
        security::build_gpdf(aes, key.as_ref(), &params, seq, id, f.payload, &mut raw).unwrap();
    let mac = crate::frame::parse_mac(&raw[..len]).unwrap();
    let g = crate::frame::parse(&raw[mac.payload_offset..len], mac.seq, None).unwrap();
    s.on_gpdf(aes, &g, now)
}

fn pressed(key: AesKey, individual: bool, counter: u32, command_id: u8) -> Frame<'static> {
    Frame {
        key: Some((key, individual)),
        counter,
        seq: counter as u8,
        rx_after_tx: false,
        command_id,
        payload: &[],
    }
}

/// A repeated commissioning that only moves the counter on is kept over a
/// restart like any other frame, also right after a press, whose counter
/// was written exactly.
#[test]
fn a_refreshed_counter_survives_a_restart() {
    let level = SecurityLevel::Encrypted;
    let mut s = sink();
    commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 10);
    notify(&mut s, level, 11, TOGGLE, &[], 1_000);
    assert!(s.take_dirty());
    let mut stored = s.entries()[0].clone();
    assert!(stored.counter_exact());
    for (seq, counter) in [(2, 40), (3, 41), (4, 41), (5, 90)] {
        let now = 1_000 * seq;
        assert_eq!(
            commission_via(&mut s, PROXY, seq, false, &l3(KEY, counter), now),
            SinkOutcome::Commissioned
        );
        if s.take_dirty() {
            stored = s.entries()[0].clone();
        }
        let mut restarted = sink();
        restarted.restore(stored.clone()).unwrap();
        for replayed in [12, 30, counter] {
            assert_eq!(
                notify(&mut restarted, level, replayed, TOGGLE, &[], 10),
                SinkOutcome::Dropped(SinkDrop::Stale),
                "commissioned at {counter}, replayed {replayed}"
            );
        }
    }
}

/// A Commissioning command that names no counter leaves only the MAC
/// sequence number, which says nothing about the frame counter.
#[test]
fn a_sequence_number_is_no_frame_counter() {
    let level = SecurityLevel::Encrypted;
    let mut s = sink();
    commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 10);
    let no_counter = commissioning(true, Some((level, KEY, None)));
    assert_eq!(
        commission_via(&mut s, PROXY, 200, false, &no_counter, 5_000),
        SinkOutcome::Commissioned
    );
    assert_eq!(s.entries()[0].frame_counter, 10);
    assert_eq!(
        notify(&mut s, level, 11, TOGGLE, &[], 9_000),
        SinkOutcome::PassedThrough
    );
}

/// Removing a GPD ends its commissioning in progress as well: the Success
/// does not bring it back, and no reply goes out any more.
#[test]
fn a_removed_gpd_does_not_return_with_its_success() {
    for quietly in [false, true] {
        let mut s = sink();
        commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 10);
        commission_via(&mut s, PROXY, 2, true, &l3(KEY, 11), 5_000);
        assert!(if quietly {
            s.remove_quietly(&GPD)
        } else {
            s.remove(&GPD)
        });
        assert!(temp_masters(&mut s, 5_200).is_empty());
        assert_eq!(
            direct(&mut s, pressed(KEY, true, 12, cmd::SUCCESS), 5_500),
            SinkOutcome::Dropped(SinkDrop::AuthFailed)
        );
        assert!(s.entries().is_empty());
    }
}

/// A GPD that gets a new key of the kind it has: its Success under the new
/// key completes the commissioning, frames under the old one stay ordinary
/// traffic and prove nothing. Both heard directly and through a proxy.
#[cfg(feature = "key-provisioning")]
#[test]
fn a_new_key_of_the_same_kind_completes_with_its_own_success() {
    let edit = |payload: &[u8], f: &dyn Fn(&mut CommissioningPayload)| {
        let mut p = CommissioningPayload::decode(payload).unwrap();
        f(&mut p);
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        heapless::Vec::<u8, 64>::from_slice(&b[..n]).unwrap()
    };
    for (individual, tunnelled) in [(true, false), (true, true), (false, false), (false, true)] {
        let what = (individual, tunnelled);
        let key_type = if individual {
            KeyType::IndividualKey
        } else {
            KeyType::GpdGroupKey
        };
        let mut s = sink();
        let first = edit(&l3(KEY, 10), &|p| {
            p.security.as_mut().unwrap().key_type = key_type
        });
        commission_via(&mut s, PROXY, 1, false, &first, 10);
        // An individual key the user entered, or this sink's group key.
        let again = if individual {
            s.provision_oob_key(GPD, OTHER_KEY).unwrap();
            edit(&l3(KEY, 20), &|p| p.security.as_mut().unwrap().key = None)
        } else {
            s.set_shared_key(KeyType::GpdGroupKey, OTHER_KEY);
            edit(&l3(KEY, 20), &|p| p.security_key_request = true)
        };
        assert_eq!(
            commission_via(&mut s, PROXY, 2, true, &again, 5_000),
            SinkOutcome::CommissioningReplySent,
            "{what:?}"
        );
        failures(&mut s);
        // Both with the old key.
        let mut with_old_key = |counter, command_id, now| {
            if !tunnelled {
                return direct(&mut s, pressed(KEY, individual, counter, command_id), now);
            }
            let n = CommissioningNotification {
                gpd_id: GPD,
                rx_after_tx: false,
                security_level: SecurityLevel::Encrypted,
                key_type,
                security_failed: None,
                bidirectional_cap: true,
                frame_counter: counter,
                command_id,
                payload: Some(&[]),
                proxy_info: ProxyInfo::None,
            };
            let mut b = [0u8; 96];
            let len = n.encode(&mut b).unwrap();
            send(
                &mut s,
                server_cmd::COMMISSIONING_NOTIFICATION,
                &b[..len],
                now,
            )
        };
        assert_eq!(
            with_old_key(30, TOGGLE, 6_000),
            SinkOutcome::PassedThrough,
            "{what:?}"
        );
        assert_eq!(
            with_old_key(31, cmd::SUCCESS, 7_000),
            SinkOutcome::Dropped(SinkDrop::NoEntry),
            "{what:?}"
        );
        assert_eq!(s.entries()[0].key, Some(KEY), "{what:?}");

        let success = pressed(OTHER_KEY, individual, 32, cmd::SUCCESS);
        let outcome = if tunnelled {
            // The proxy knows the old key only and says so.
            let params = GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(0x1234_5678),
                security_level: SecurityLevel::Encrypted,
                individual_key: individual,
                rx_after_tx: false,
                to_gpd: false,
                frame_counter: 32,
            };
            let mut raw = [0u8; 127];
            let aes = &mut SoftwareAesProvider;
            let len = security::build_gpdf(
                aes,
                Some(&OTHER_KEY),
                &params,
                32,
                cmd::SUCCESS,
                &[],
                &mut raw,
            )
            .unwrap();
            let mac = crate::frame::parse_mac(&raw[..len]).unwrap();
            let g = crate::frame::parse(&raw[mac.payload_offset..len], mac.seq, None).unwrap();
            let n = CommissioningNotification {
                gpd_id: GPD,
                rx_after_tx: false,
                security_level: SecurityLevel::Encrypted,
                key_type,
                security_failed: g.mic.map(u32::from_le_bytes),
                bidirectional_cap: true,
                frame_counter: 32,
                command_id: g.payload[0],
                payload: Some(&g.payload[1..]),
                proxy_info: ProxyInfo::None,
            };
            let mut b = [0u8; 96];
            let len = n.encode(&mut b).unwrap();
            send(
                &mut s,
                server_cmd::COMMISSIONING_NOTIFICATION,
                &b[..len],
                8_000,
            )
        } else {
            direct(&mut s, success, 8_000)
        };
        assert_eq!(outcome, SinkOutcome::Commissioned, "{what:?}");
        let e = &s.entries()[0];
        assert_eq!(
            (e.key, e.key_type, e.frame_counter),
            (Some(OTHER_KEY), key_type, 32),
            "{what:?}"
        );
    }
}

/// This node and a proxy take turns as TempMaster: the reply waits in one
/// of the two queues, never in both.
#[cfg(feature = "proxy-bidirectional")]
#[test]
fn a_new_temp_master_leaves_one_reply_queued() {
    use crate::proxy::{Proxy as GpProxy, ProxyConfig};
    let mut s = sink();
    s.set_direct_bidirectional(true);
    let mut nodes = [OWN, CAPABLE.0].map(|nwk| {
        let mut p = GpProxy::<4, 4>::new(ProxyConfig::default());
        p.set_own_nwk(nwk);
        p.set_operational_channel(15);
        p.set_bidirectional_capable(true);
        p
    });
    let mut appointed = heapless::Vec::<u16, 8>::new();
    for i in 0..6u32 {
        let at = 1_000 + 500 * i;
        let payload = l3(KEY, 10 + i);
        let heard = Frame {
            key: None,
            counter: 0,
            seq: 3 + i as u8,
            rx_after_tx: true,
            command_id: cmd::COMMISSIONING,
            payload: &payload,
        };
        direct(&mut s, heard, at);
        commission_via(&mut s, CAPABLE, 3 + i, true, &payload, at);
        while let Some(tx) = s.poll(at + 100) {
            let TxFrame::GpCommand {
                command_id: id @ client_cmd::RESPONSE,
                payload,
            } = &tx.tx.frame
            else {
                continue;
            };
            let temp_master = Response::decode(payload).unwrap().temp_master_short;
            appointed.push(temp_master).unwrap();
            for (nwk, node) in [OWN, CAPABLE.0].into_iter().zip(&mut nodes) {
                node.on_client_command(OWN, *id, payload, at + 100, &mut None)
                    .unwrap();
                let mut b = [0u8; 127];
                let queued = node.radio_downlink(&mut SoftwareAesProvider, at + 100, 0, &mut b);
                assert_eq!(queued.is_some(), nwk == temp_master, "{nwk:04x} at {at}");
            }
        }
    }
    let (own, other) = (OWN, CAPABLE.0);
    assert_eq!(&appointed[..], &[own, own, other, other, own, own]);
}

/// The Sink Table as the runtime would find it in flash when it was last
/// dirty.
fn restarted(stored: &SinkEntry) -> S {
    let mut s = sink();
    s.restore(stored.clone()).unwrap();
    s
}

/// More presses than the exact budget, then a restart: once the switch was
/// quiet for a moment, or before a restart known ahead, no press is lost and
/// none is accepted twice.
#[test]
fn a_quiet_switch_loses_no_press_over_a_restart() {
    let level = SecurityLevel::Encrypted;
    for known_ahead in [false, true] {
        let mut s = sink();
        commission_via(&mut s, PROXY, 1, false, &l3(KEY, 100), 10);
        let (mut stored, mut writes) = (s.entries()[0].clone(), 0);
        for i in 1..=60 {
            assert_eq!(
                notify(&mut s, level, 100 + i, TOGGLE, &[], 1_000 + 200 * i),
                SinkOutcome::PassedThrough
            );
            if s.take_dirty() {
                stored = s.entries()[0].clone();
                writes += 1;
            }
        }
        assert!(!stored.counter_exact(), "the budget is used up");
        assert!(writes <= 18, "{writes}");
        assert_eq!(
            notify(&mut restarted(&stored), level, 161, TOGGLE, &[], 10),
            SinkOutcome::Dropped(SinkDrop::Stale),
            "a power loss in the burst"
        );
        if known_ahead {
            s.settle_all();
        } else {
            // The window's deadline is far away.
            for _ in 0..2 {
                let Some(at) = s.next_deadline().filter(|at| *at < 600_000) else {
                    break;
                };
                assert!(
                    (13_000 + crate::counter::SETTLE_MS..=73_000).contains(&at),
                    "{at}"
                );
                while s.poll(at).is_some() {}
            }
        }
        assert!(s.take_dirty());
        let mut s = restarted(&s.entries()[0]);
        for (counter, outcome) in [
            (160, SinkOutcome::Dropped(SinkDrop::Stale)),
            (161, SinkOutcome::PassedThrough),
        ] {
            assert_eq!(notify(&mut s, level, counter, TOGGLE, &[], 10), outcome);
        }
    }
}

/// A protected command of the GPD in a Commissioning Notification; `mic`:
/// the proxy could not verify it and passes on what it received.
fn late(
    s: &mut S,
    key: AesKey,
    counter: u32,
    command: &[u8],
    verified: bool,
    now: u32,
) -> SinkOutcome {
    let aes = &mut SoftwareAesProvider;
    let params = GpdfParams {
        frame_type: FrameType::Data,
        auto_commissioning: false,
        src_id: Some(0x1234_5678),
        security_level: SecurityLevel::Encrypted,
        individual_key: true,
        rx_after_tx: false,
        to_gpd: false,
        frame_counter: counter,
    };
    let mut raw = [0u8; 127];
    let len = security::build_gpdf(
        aes,
        Some(&key),
        &params,
        1,
        command[0],
        &command[1..],
        &mut raw,
    )
    .unwrap();
    let mac = crate::frame::parse_mac(&raw[..len]).unwrap();
    let g = crate::frame::parse(&raw[mac.payload_offset..len], mac.seq, None).unwrap();
    let sent = if verified { command } else { g.payload };
    let n = CommissioningNotification {
        gpd_id: GPD,
        rx_after_tx: false,
        security_level: SecurityLevel::Encrypted,
        key_type: KeyType::IndividualKey,
        security_failed: g.mic.filter(|_| !verified).map(u32::from_le_bytes),
        bidirectional_cap: true,
        frame_counter: counter,
        command_id: sent[0],
        payload: Some(&sent[1..]),
        proxy_info: ProxyInfo::None,
    };
    let mut b = [0u8; 96];
    let len = n.encode(&mut b).unwrap();
    send(s, server_cmd::COMMISSIONING_NOTIFICATION, &b[..len], now)
}

/// A keypad reports its battery right after its Commissioning. The sink has
/// left commissioning mode with the pairing, the proxy has not: the report
/// counts, under the rules for any frame of a paired GPD.
#[test]
fn a_report_right_after_the_pairing_counts() {
    // Battery voltage and percentage of cluster 0x0001.
    const REPORT: &[u8] = &[0xA0, 0x01, 0x00, 0x20, 0x00, 0x20, 0x1D];
    let dropped = SinkOutcome::Dropped;
    for verified in [true, false] {
        let mut s = sink();
        assert_eq!(
            late(&mut s, KEY, 11, REPORT, verified, 5),
            if verified {
                dropped(SinkDrop::NoEntry)
            } else {
                dropped(SinkDrop::AuthFailed)
            },
            "not paired"
        );
        commission_via(&mut s, PROXY, 1, false, &l3(KEY, 10), 2_100);
        s.exit_commissioning();
        while s.take_event().is_some() {}
        if !verified {
            assert_eq!(
                late(&mut s, OTHER_KEY, 11, REPORT, false, 2_110),
                dropped(SinkDrop::AuthFailed)
            );
        }
        assert_eq!(
            late(&mut s, KEY, 11, REPORT, verified, 2_120),
            SinkOutcome::PassedThrough
        );
        let Some(SinkEvent::GpdCommand {
            command_id,
            payload,
            ..
        }) = s.take_event()
        else {
            panic!("no report");
        };
        assert_eq!((command_id, &payload[..]), (REPORT[0], &REPORT[1..]));
        // Its copy, and any older frame later.
        assert_eq!(
            late(&mut s, KEY, 11, REPORT, verified, 2_130),
            dropped(SinkDrop::Duplicate)
        );
        for counter in [10, 11] {
            assert_eq!(
                late(&mut s, KEY, counter, REPORT, verified, 9_000),
                dropped(SinkDrop::Stale)
            );
        }
        // Commissioning still needs the open window, and an unprotected
        // frame is none of a protected GPD.
        let again = commission_via(&mut s, PROXY, 2, false, &l3(OTHER_KEY, 90), 20_000);
        assert_eq!(again, dropped(SinkDrop::NotCommissioning));
        let n = CommissioningNotification {
            gpd_id: GPD,
            rx_after_tx: false,
            security_level: SecurityLevel::None,
            key_type: KeyType::NoKey,
            security_failed: None,
            bidirectional_cap: true,
            frame_counter: 99,
            command_id: TOGGLE,
            payload: Some(&[]),
            proxy_info: ProxyInfo::None,
        };
        let mut b = [0u8; 64];
        let len = n.encode(&mut b).unwrap();
        assert_eq!(
            send(
                &mut s,
                server_cmd::COMMISSIONING_NOTIFICATION,
                &b[..len],
                30_000
            ),
            dropped(SinkDrop::SecurityMismatch)
        );
        assert_eq!(
            (s.entries()[0].key, s.entries()[0].frame_counter),
            (Some(KEY), 11)
        );
        // The next report is new.
        assert_eq!(
            late(&mut s, KEY, 12, REPORT, verified, 40_000),
            SinkOutcome::PassedThrough
        );
    }
}

/// A battery-less switch module in the field lists 17 commands; the length
/// of the list is an octet (GP 1.1.2 A.4.2.1.1.7). What follows the list is
/// read as before, and the switch is paired.
#[test]
fn a_gpd_that_lists_many_commands_is_paired() {
    let commands: [u8; 17] = [
        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x22, 0x60, 0x62, 0x63, 0x64, 0x65, 0x66,
        0x67, 0x68,
    ];
    let mut payload = l3(KEY, 200);
    payload[1] |= 0x04; // application information present
    // GPD commands, clusters (one server cluster).
    payload.extend_from_slice(&[0x0C, 17]).unwrap();
    payload.extend_from_slice(&commands).unwrap();
    payload.extend_from_slice(&[0x01, 0x06, 0x00]).unwrap();

    let info = CommissioningPayload::decode(&payload)
        .unwrap()
        .app_info
        .unwrap();
    assert_eq!(info.gpd_commands.unwrap(), commands[..16]);
    assert_eq!(info.clusters.unwrap().0, [0x0006]);

    let mut s = sink();
    assert_eq!(
        commission_via(&mut s, PROXY, 1, false, &payload, 10),
        SinkOutcome::Commissioned
    );
    let e = &s.entries()[0];
    assert_eq!((e.key, e.frame_counter), (Some(KEY), 200));

    // A list cut off by the end of the frame is malformed.
    assert!(CommissioningPayload::decode(&payload[..payload.len() - 4]).is_err());
}

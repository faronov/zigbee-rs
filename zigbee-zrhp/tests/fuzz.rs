//! Cheap fuzz-style robustness tests (spec 14.2 item 4) and message-layer
//! edge cases: random input never panics, work stays bounded, and malformed
//! batches are rejected atomically.

mod common;

use common::Rng;
use zigbee_zrhp::cobs::{self, Accumulator, Feed};
use zigbee_zrhp::codec::{Reader, Wire};
use zigbee_zrhp::frame::{self, MAX_ENCODED_FRAME, MAX_FRAME};
use zigbee_zrhp::link::{Link, LinkConfig};
use zigbee_zrhp::msg::{self, Batch, BatchError, BatchWriter, Kind, MsgHeader};
use zigbee_zrhp::records::{self, Record};
use zigbee_zrhp::{Status, frame::ResetReason};

fn random_bytes(rng: &mut Rng, max: usize) -> Vec<u8> {
    let n = rng.below(max as u64 + 1) as usize;
    (0..n).map(|_| rng.next() as u8).collect()
}

#[test]
fn cobs_roundtrip_random() {
    let mut rng = Rng(0x1234_5678);
    for _ in 0..5_000 {
        let mut raw = random_bytes(&mut rng, MAX_FRAME);
        // Bias towards zeros and long non-zero runs.
        if rng.chance(300_000) {
            raw.iter_mut()
                .for_each(|b| *b = if *b < 40 { 0 } else { *b });
        }
        let mut enc = vec![0u8; cobs::max_encoded_len(raw.len())];
        let n = cobs::encode(&raw, &mut enc).unwrap();
        assert!(n <= cobs::max_encoded_len(raw.len()));
        assert!(!enc[..n].contains(&0));
        let mut dec = enc[..n].to_vec();
        let m = cobs::decode_in_place(&mut dec).unwrap();
        assert_eq!(&dec[..m], &raw[..]);
    }
}

#[test]
fn decoders_never_panic_on_garbage() {
    let mut rng = Rng(0xDEAD_BEEF);
    let mut acc = Accumulator::<MAX_ENCODED_FRAME>::new();
    for _ in 0..20_000 {
        let data = random_bytes(&mut rng, 900);
        let mut buf = data.clone();
        let _ = cobs::decode_in_place(&mut buf);
        let _ = frame::parse(&data);
        let _ = frame::AckBody::parse(&data);
        let _ = frame::ResetBody::parse(&data);
        if let Ok(b) = Batch::parse(&data) {
            for m in b.iter() {
                let _ = m.decode::<msg::data::ApsDataRequest>();
                let _ = m.decode::<msg::data::EvtApsDataIndication>();
                let _ = m.decode::<msg::gp::EvtGpFrame>();
                let _ = m.decode_response::<msg::system::SysNegotiateRsp>();
                let _ = m.decode_response::<msg::tables::TblReadRsp>();
            }
        }
        let mut r = Reader::new(&data);
        while !r.is_empty() {
            if Record::read(&mut r).is_err() {
                break;
            }
        }
        let _ = records::verify_stream(&data);
        let _ = msg::backup::BkpRestorePut::read(&mut Reader::new(&data));
        let _ = msg::diag::DiagGetSourceRoutesRsp::read(&mut Reader::new(&data));
        for &b in &data {
            if let Feed::Frame(n) = acc.push(b) {
                assert!(n <= MAX_ENCODED_FRAME);
            }
        }
    }
}

#[test]
fn link_survives_garbage_storm() {
    let mut rng = Rng(42);
    let mut l = Link::<8, 8>::new(LinkConfig::ncp(), 0xC0FF_EE01);
    l.open(0, ResetReason::PowerOn);
    let mut out = [0u8; frame::TX_BUFFER_LEN];
    let mut now = 0;
    for _ in 0..2_000 {
        let data = random_bytes(&mut rng, 700);
        let mut off = 0;
        while off < data.len() {
            off += l.push_rx(&data[off..], now);
            while l.poll_event().is_some() {}
        }
        now += 1_000;
        let mut guard = 0;
        while l
            .poll_transmit(now, &mut zigbee_zrhp::queue::NoSource, &mut out)
            .is_some()
        {
            guard += 1;
            assert!(guard < 100);
        }
    }
    assert!(l.counters().rx_bad_frame > 0);
}

#[test]
fn batch_must_tile_exactly() {
    let mut buf = [0u8; 64];
    let mut w = BatchWriter::new(&mut buf);
    w.push_raw(Kind::Request, false, msg::ids::SYS_ECHO, 1, b"ab")
        .unwrap();
    w.push_raw(
        Kind::Event,
        false,
        msg::ids::EVT_FATAL,
        2,
        &[0, 0, 0, 0, 0, 0],
    )
    .unwrap();
    let good = w.written().to_vec();
    assert_eq!(Batch::parse(&good).unwrap().iter().count(), 2);
    // One byte short: the whole frame is rejected, nothing is dispatched.
    assert_eq!(
        Batch::parse(&good[..good.len() - 1]).unwrap_err(),
        BatchError::Truncated
    );
    // One extra byte.
    let mut long = good.clone();
    long.push(0);
    assert_eq!(Batch::parse(&long).unwrap_err(), BatchError::Truncated);
    // Reserved kind 3 and reserved flag bits.
    let mut k3 = good.clone();
    k3[0] = 0xC0;
    assert_eq!(Batch::parse(&k3).unwrap_err(), BatchError::ReservedKind);
    let mut rf = good.clone();
    rf[0] = 0x01;
    assert_eq!(Batch::parse(&rf).unwrap_err(), BatchError::ReservedFlags);
    assert_eq!(Batch::parse(&[]).unwrap_err(), BatchError::Empty);
}

#[test]
fn retry_flag_and_header_roundtrip() {
    let h = MsgHeader {
        kind: Kind::Request,
        retry: true,
        msg_id: 0x0201,
        tid: 0xBEEF,
        len: 3,
    };
    assert_eq!(MsgHeader::parse(&h.to_bytes()).unwrap(), h);
    assert_eq!(h.to_bytes()[0], 0x20);
}

#[test]
fn trailing_bytes_are_ignored_and_missing_fields_fail() {
    use msg::network::NwkPermitJoin;
    let mut buf = [0u8; 32];
    let mut w = BatchWriter::new(&mut buf);
    // Payload with one extra trailing byte (a field from a later minor).
    w.push_raw(
        Kind::Request,
        false,
        msg::ids::NWK_PERMIT_JOIN,
        7,
        &[0xFE, 0xFC, 0xFF, 0x01, 0x99],
    )
    .unwrap();
    let bytes = w.written().to_vec();
    let m = Batch::parse(&bytes).unwrap().iter().next().unwrap();
    let r: NwkPermitJoin = m.decode().unwrap();
    assert_eq!(
        r,
        NwkPermitJoin {
            duration_s: 254,
            target: 0xFFFC,
            flags: 1
        }
    );
    // Truncated payload → codec error (the NCP answers INVALID_PARAMETER).
    let mut buf = [0u8; 32];
    let mut w = BatchWriter::new(&mut buf);
    w.push_raw(
        Kind::Request,
        false,
        msg::ids::NWK_PERMIT_JOIN,
        8,
        &[0xFE, 0xFC],
    )
    .unwrap();
    let bytes = w.written().to_vec();
    let m = Batch::parse(&bytes).unwrap().iter().next().unwrap();
    assert!(m.decode::<NwkPermitJoin>().is_err());
}

#[test]
fn status_only_response_has_no_body() {
    use msg::security::SecGetNetworkKeyRsp;
    let mut buf = [0u8; 16];
    let mut w = BatchWriter::new(&mut buf);
    w.response_status(msg::ids::SEC_GET_NETWORK_KEY, 3, Status::AccessDenied)
        .unwrap();
    let bytes = w.written().to_vec();
    let m = Batch::parse(&bytes).unwrap().iter().next().unwrap();
    let r = m.decode_response::<SecGetNetworkKeyRsp>().unwrap();
    assert_eq!(r.status, Status::AccessDenied);
    assert!(r.body.is_none());
    for v in 0..=255u8 {
        assert_eq!(Status::from_u8(v).to_u8(), v);
    }
}

#[test]
fn message_size_limit_is_enforced() {
    let mut buf = [0u8; 700];
    let mut w = BatchWriter::new(&mut buf);
    assert!(
        w.push_raw(
            Kind::Event,
            false,
            0x0980,
            1,
            &[b'x'; msg::MAX_MESSAGE_PAYLOAD]
        )
        .is_ok()
    );
    assert_eq!(w.len(), frame::MAX_PAYLOAD);
    let mut w = BatchWriter::new(&mut buf);
    assert!(
        w.push_raw(
            Kind::Event,
            false,
            0x0980,
            1,
            &[b'x'; msg::MAX_MESSAGE_PAYLOAD + 1]
        )
        .is_err()
    );
    assert!(
        w.is_empty(),
        "failed push leaves the writer at the message boundary"
    );
}

#[test]
fn tid_allocator_skips_zero() {
    let mut t = msg::TidAllocator::new();
    let mut last = 0;
    for _ in 0..70_000 {
        let v = t.next_tid();
        assert_ne!(v, 0);
        last = v;
    }
    assert_eq!(last, (70_000u32 % 65_535) as u16);
}

/// Whole messages per endpoint, batched in order while they fit (a short
/// transmit arena gets fewer, or none).
#[derive(Default)]
struct Msgs(std::collections::VecDeque<(zigbee_zrhp::Endpoint, Vec<u8>)>);

impl zigbee_zrhp::queue::TxSource for Msgs {
    fn ready(&self, endpoint: zigbee_zrhp::Endpoint) -> bool {
        self.0.iter().any(|(e, _)| *e == endpoint)
    }
    fn fill(&mut self, endpoint: zigbee_zrhp::Endpoint, buf: &mut [u8]) -> usize {
        let mut n = 0;
        while let Some(i) = self.0.iter().position(|(e, _)| *e == endpoint) {
            let m = &self.0[i].1;
            if n + m.len() > buf.len() {
                break;
            }
            buf[n..n + m.len()].copy_from_slice(m);
            n += m.len();
            self.0.remove(i);
        }
        n
    }
}

/// One structured step of the link fuzz below.
enum Step {
    /// A new DATA frame (its seq and `ep_seq` are the sender model's next),
    /// lost on the way when `lost`.
    New {
        endpoint: u8,
        payload: Vec<u8>,
        lost: bool,
    },
    /// Resend a frame the link has not acknowledged yet (`pick` chooses
    /// which; even: the oldest), or a duplicate of an older one.
    Resend {
        pick: u32,
        duplicate: bool,
    },
    /// Acknowledge the link's DATA up to `behind` frames before its next
    /// seq, with a random SACK.
    Ack {
        behind: u8,
        sack: u32,
    },
    /// Messages for the link to send: endpoint and bytes.
    Send(Vec<(zigbee_zrhp::Endpoint, Vec<u8>)>),
    Advance(u64),
}

/// Random traffic for a link established with the harness peer: new DATA
/// frames for known and unknown endpoints with any payload length, some
/// lost, retransmissions and duplicates, ACK/SACK frames, messages for the
/// link to send and timer advances.
fn link_steps(rng: &mut Rng, n: usize) -> Vec<Step> {
    use zigbee_zrhp::Endpoint;
    let mut id = 0u32;
    (0..n)
        .map(|_| match rng.below(10) {
            0..=4 => {
                id += 1;
                let len = [4, 7, 40, 200, 640][rng.below(5) as usize];
                let mut payload: Vec<u8> = (0..len).map(|_| rng.next() as u8).collect();
                // A unique id first, so a delivered payload can be traced.
                payload[..4].copy_from_slice(&id.to_le_bytes());
                Step::New {
                    endpoint: [1u8, 2, 2, 3, 4, 0, 9][rng.below(7) as usize],
                    payload,
                    lost: rng.chance(150_000),
                }
            }
            5 | 6 => Step::Resend {
                pick: rng.next() as u32,
                duplicate: rng.chance(200_000),
            },
            7 => Step::Ack {
                behind: rng.below(5) as u8,
                sack: rng.next() as u32 & 0xF,
            },
            8 => Step::Send(
                (0..rng.below(4) + 1)
                    .map(|_| {
                        let ep = [Endpoint::Zigbee, Endpoint::System, Endpoint::Bulk]
                            [rng.below(3) as usize];
                        let len = [7, 7, 100, 300, 600][rng.below(5) as usize];
                        (ep, (0..len).map(|_| rng.next() as u8).collect())
                    })
                    .collect(),
            ),
            // Now and then a pause past the RTO: the link retransmits.
            _ if rng.chance(100_000) => Step::Advance(150_000),
            _ => Step::Advance(rng.below(3_000)),
        })
        .collect()
}

/// What a link delivered (endpoint, payload), what it sent (time, frame),
/// its `rx_overflow` and how many DATA frames it retransmitted.
type Outcome = (Vec<(u8, Vec<u8>)>, Vec<(u64, Vec<u8>)>, u32, usize);

/// Run `steps` on a link; returns what it delivered (endpoint, payload),
/// what it sent and its `rx_overflow`.
fn run_link_steps<
    const T: usize,
    const R: usize,
    TS: zigbee_zrhp::link::FrameStore,
    RS: zigbee_zrhp::link::FrameStore,
>(
    steps: &[Step],
) -> Outcome {
    use common::harness::{Rig, wire};
    let credits = [(1, 100), (2, 100), (3, 100)];
    let mut rig: Rig<T, R, TS, RS> = Rig::established(LinkConfig::ncp(), 8, &credits);
    let mut src = Msgs::default();
    // The sender model: every frame it produced, by seq.
    let mut history: Vec<(u8, u8, Vec<u8>)> = Vec::new();
    let mut ep_seq = [0u8; 16];
    let resend = |rig: &mut Rig<T, R, TS, RS>, i: usize, f: &(u8, u8, Vec<u8>)| {
        let h = rig.data_header(i as u8, f.0, f.1);
        rig.feed(&wire(&h, &f.2));
    };
    for step in steps {
        // Frames from the link's `ack` on are unacknowledged.
        let base = history.len() - (history.len() as u8).wrapping_sub(rig.link.rx_ack()) as usize;
        match step {
            Step::New {
                endpoint,
                payload,
                lost,
            } if history.len() - base < 8 => {
                let e = *endpoint as usize;
                let f = (*endpoint, ep_seq[e], payload.clone());
                ep_seq[e] = ep_seq[e].wrapping_add(1);
                if !lost {
                    resend(&mut rig, history.len(), &f);
                }
                history.push(f);
            }
            // A full window: the sender can only retransmit.
            Step::New { .. } => resend(&mut rig, base, &history[base].clone()),
            Step::Resend { pick, duplicate } => {
                let span = if *duplicate {
                    history.len()
                } else {
                    history.len() - base
                };
                if span > 0 {
                    let k = if pick % 2 == 0 {
                        0
                    } else {
                        *pick as usize % span
                    };
                    let i = if *duplicate { k } else { base + k };
                    resend(&mut rig, i, &history[i].clone());
                }
            }
            Step::Ack { behind, sack } => {
                let ack = rig.link.tx_next_seq().wrapping_sub(*behind);
                // Credit edges 100 frames past what the link has sent on
                // each endpoint (an edge is absolute: 1..=128 ahead).
                let credits: Vec<(u8, u8)> = (1..=3u8)
                    .map(|ep| {
                        let sent = rig
                            .sent
                            .iter()
                            .filter(|f| {
                                f.header.ftype == frame::FrameType::Data
                                    && f.header.endpoint == ep
                                    && !f.header.retx
                            })
                            .count();
                        (ep, (sent as u8).wrapping_add(100))
                    })
                    .collect();
                let f = rig.ack_frame(frame::FrameType::Ack, ack, *sack, 0, &credits);
                rig.feed(&f);
            }
            Step::Send(msgs) => {
                src.0.extend(msgs.iter().cloned());
                rig.drain_tx(&mut src);
            }
            Step::Advance(dt) => {
                let to = rig.now + dt;
                rig.advance(to, &mut src);
            }
        }
    }
    let delivered = rig
        .delivered
        .iter()
        .map(|(e, p)| (*e as u8, p.clone()))
        .collect();
    let sent = rig
        .sent
        .iter()
        .map(|s| (s.t, format!("{:?}{:?}", s.header, s.payload).into_bytes()))
        .collect();
    // Every retransmission carries the bytes of the frame's first copy
    // (same session, seq, endpoint and ep_seq), wherever the store moved
    // them in between.
    let mut first: std::collections::HashMap<(u8, u8), (u8, u8, Vec<u8>)> = Default::default();
    let mut retx = 0;
    for f in rig
        .sent
        .iter()
        .filter(|f| f.header.ftype == frame::FrameType::Data)
    {
        let h = &f.header;
        let copy = (h.endpoint, h.ep_seq, f.payload.clone());
        if h.retx {
            assert_eq!(
                first.get(&(h.epoch, h.seq)),
                Some(&copy),
                "retransmission of seq {}",
                h.seq
            );
            retx += 1;
        } else {
            first.insert((h.epoch, h.seq), copy);
        }
    }
    (delivered, sent, rig.link.counters().rx_overflow, retx)
}

#[test]
fn arena_links_match_slot_links_on_random_traffic() {
    use std::collections::BTreeMap;
    use zigbee_zrhp::link::{Arena, Slots};
    // ZRHP_FUZZ_SEEDS=100000 for a long run.
    let seeds: u64 = std::env::var("ZRHP_FUZZ_SEEDS").map_or(200, |v| v.parse().unwrap());
    let mut overflow = 0;
    let mut retransmitted = 0;
    for seed in 1..=seeds {
        let mut rng = Rng(seed * 0x9E37_79B9);
        let steps = link_steps(&mut rng, 400);
        let sent: BTreeMap<u32, Vec<u8>> = steps
            .iter()
            .filter_map(|s| match s {
                Step::New { payload, .. } => Some((
                    u32::from_le_bytes(payload[..4].try_into().unwrap()),
                    payload.clone(),
                )),
                _ => None,
            })
            .collect();
        let slots = run_link_steps::<8, 8, Slots<8>, Slots<8>>(&steps);
        // Arenas as large as the slots never run out of room: the same
        // events and the same bytes on the wire.
        let full = run_link_steps::<8, 8, Arena<5120>, Arena<5120>>(&steps);
        assert_eq!(slots, full, "seed {seed}");
        assert!(!slots.0.is_empty(), "seed {seed}: nothing delivered");
        // Small arenas drop out-of-order frames and transmit less at once,
        // but every delivered payload is intact and in endpoint order.
        let small = run_link_steps::<8, 8, Arena<700>, Arena<300>>(&steps);
        overflow += small.2;
        retransmitted += small.3;
        let mut last: BTreeMap<u8, u32> = BTreeMap::new();
        for (e, p) in &small.0 {
            let id = u32::from_le_bytes(p[..4].try_into().unwrap());
            assert_eq!(p, &sent[&id], "seed {seed}: payload {id}");
            let prev = last.insert(*e, id);
            assert!(prev.is_none_or(|q| q < id), "seed {seed}: order on ep {e}");
        }
    }
    assert!(overflow > 0, "the small receive arena never filled");
    assert!(
        retransmitted > 0,
        "the small transmit arena never retransmitted"
    );
}

//! Timed `TBL_PUSH` of made-up devices: how long the NCP's journal keeps it
//! from its other work.

use std::time::{Duration, Instant};

use zigbee_zrhp::codec::List;
use zigbee_zrhp::msg::data::{EvtApsDataConfirm, EvtApsDataIndication};
use zigbee_zrhp::msg::diag::{DiagGetCounters, DiagGetCountersRsp};
use zigbee_zrhp::msg::log::EvtLogRecord;
use zigbee_zrhp::msg::tables::{TableKey, TblInvalidate, TblPush, TblPushRsp};
use zigbee_zrhp::msg::{Kind, ids};
use zigbee_zrhp::records::{DeviceRecord, LinkBlock, Record, record_type};
use zigbee_zrhp::types::Ieee;

use crate::{ByteStream, Host, body, data_request};

fn made_up(index: usize) -> Ieee {
    // Locally administered: no real device has such an address.
    Ieee([
        index as u8,
        (index >> 8) as u8,
        0x55,
        0x50,
        0xFE,
        0xFF,
        0x5A,
        0xD2,
    ])
}

fn record(index: usize) -> Record<'static> {
    let mut key = [0x5A; 16];
    key[..2].copy_from_slice(&(index as u16).to_le_bytes());
    Record::Device(DeviceRecord {
        ieee: made_up(index),
        nwk: 0xFFFF,
        flags: 0,
        child: None,
        link: Some(LinkBlock {
            key,
            key_seq: 0,
            attrs: 2,
            origin: 2,
            tx_counter: 0,
            rx_floor: 0,
        }),
    })
}

fn numbers(spec: &str) -> Result<Vec<usize>, String> {
    spec.split(',')
        .map(|n| n.parse().map_err(|_| format!("{spec}: decimal numbers")))
        .collect()
}

/// The painted stack: `(high water, size)`.
fn stack<S: ByteStream>(host: &mut Host<S>) -> Result<(u32, u32), String> {
    let tid = host.request(&DiagGetCounters { group_mask: 0xFF });
    let rsp = host.response(tid)?;
    let counters: DiagGetCountersRsp = body(&rsp)?;
    let of = |id| {
        counters
            .counters
            .iter()
            .find(|c| c.id == id)
            .map_or(0, |c| c.value)
    };
    Ok((of(0x0709), of(0x070A)))
}

/// Reads of one device's Basic cluster, one at a time.
struct Reader {
    nwk: u16,
    seq: u8,
    open: Option<Read>,
    next: Instant,
    /// Answered by the device's Read Attributes response.
    answered: usize,
    /// Not taken by the NCP.
    refused: usize,
    /// Without the device's APS ACK.
    undelivered: usize,
    /// Without an answer after [`Self::TIMEOUT`], acknowledged or not.
    unanswered: usize,
    slowest: Duration,
}

struct Read {
    tid: u16,
    sent: Instant,
}

impl Reader {
    const PAUSE: Duration = Duration::from_millis(100);
    const TIMEOUT: Duration = Duration::from_secs(10);

    fn new(nwk: u16) -> Self {
        Self {
            nwk,
            seq: 0,
            open: None,
            next: Instant::now(),
            answered: 0,
            refused: 0,
            undelivered: 0,
            unanswered: 0,
            slowest: Duration::ZERO,
        }
    }

    fn done(&mut self) -> Duration {
        self.next = Instant::now() + Self::PAUSE;
        self.open
            .take()
            .map_or(Duration::ZERO, |read| read.sent.elapsed())
    }

    fn service<S: ByteStream>(&mut self, host: &mut Host<S>, started: Instant) {
        let at_ms = started.elapsed().as_millis();
        while let Some(at) = host.inbox.iter().position(|m| {
            m.kind == Kind::Event || (m.kind == Kind::Response && m.msg_id == ids::APS_DATA_REQUEST)
        }) {
            let message = host.inbox.remove(at);
            let mine = |tid: u16| self.open.as_ref().is_some_and(|read| read.tid == tid);
            if message.kind == Kind::Response {
                if mine(message.tid) && !message.status().is_success() {
                    self.refused += 1;
                    println!("  {at_ms:>7} ms: read refused: {:?}", message.status());
                    self.done();
                }
                continue;
            }
            match message.msg_id {
                ids::EVT_LOG_RECORD => {
                    if let Ok(log) = message.raw().decode::<EvtLogRecord>() {
                        println!(
                            "  NCP [{} ms] {}",
                            log.time_ms,
                            log.text.as_str().unwrap_or("")
                        );
                    }
                }
                ids::EVT_APS_DATA_CONFIRM => {
                    let Ok(confirm) = message.raw().decode::<EvtApsDataConfirm>() else {
                        continue;
                    };
                    if mine(confirm.req_tid) && confirm.status != 0 {
                        self.undelivered += 1;
                        println!(
                            "  {at_ms:>7} ms: read not delivered, status {} zb 0x{:02X} after {} ms",
                            confirm.status, confirm.zb_status, confirm.elapsed_ms
                        );
                        self.done();
                    }
                }
                ids::EVT_APS_DATA_INDICATION => {
                    // Read Attributes response of this read.
                    let answer = message
                        .raw()
                        .decode::<EvtApsDataIndication>()
                        .is_ok_and(|i| {
                            (i.src_nwk, i.cluster) == (self.nwk, 0x0000)
                                && matches!(i.asdu.0, [_, seq, 0x01, ..] if *seq == self.seq)
                        });
                    if answer && self.open.is_some() {
                        self.answered += 1;
                        let took = self.done();
                        self.slowest = self.slowest.max(took);
                    }
                }
                _ => {}
            }
        }
        if self
            .open
            .as_ref()
            .is_some_and(|read| read.sent.elapsed() > Self::TIMEOUT)
        {
            self.unanswered += 1;
            println!("  {at_ms:>7} ms: read not answered");
            self.done();
        }
        if self.open.is_none() && Instant::now() >= self.next {
            self.seq = self.seq.wrapping_add(1);
            let zcl = [0x00, self.seq, 0x00, 0x05, 0x00];
            let tid = data_request(host, self.nwk, 1, 1, 0x0104, 0x0000, &zcl);
            self.open = Some(Read {
                tid,
                sent: Instant::now(),
            });
        }
    }
}

/// Most made-up records of one request: 41 bytes each, 633 in a message.
const MAX_BATCH: usize = 15;

/// `--push N[,BATCH[,FIRST[,PAUSE_MS]]]`.
pub fn push<S: ByteStream>(
    host: &mut Host<S>,
    spec: &str,
    reader: Option<u16>,
) -> Result<(), String> {
    let spec = numbers(spec)?;
    let count = spec[0];
    let batch = spec.get(1).copied().unwrap_or(1);
    if count == 0 || !(1..=MAX_BATCH).contains(&batch) {
        return Err(format!(
            "--push: at least one device, 1 to {MAX_BATCH} a request"
        ));
    }
    let first = spec.get(2).copied().unwrap_or(0);
    let pause = Duration::from_millis(spec.get(3).copied().unwrap_or(0) as u64);
    println!("stack before (high water, size): {:?}", stack(host)?);
    let started = Instant::now();
    let mut reader = reader.map(Reader::new);
    let (mut accepted, mut times) = (0, Vec::new());
    let all: Vec<usize> = (first..first + count).collect();
    for chunk in all.chunks(batch) {
        let records: Vec<_> = chunk.iter().map(|&index| record(index)).collect();
        let sent = Instant::now();
        let tid = host.request(&TblPush {
            table: record_type::DEVICE,
            flags: 0,
            records: List::new(&records),
        });
        let rsp = loop {
            if let Some(at) = host
                .inbox
                .iter()
                .position(|m| m.kind == Kind::Response && m.tid == tid)
            {
                break host.inbox.remove(at);
            }
            if sent.elapsed() > Duration::from_secs(30) {
                return Err(format!("no answer to the push at device {}", chunk[0]));
            }
            if let Some(reader) = reader.as_mut() {
                reader.service(host, started);
            }
            host.round(Duration::from_millis(5))?;
        };
        let took = sent.elapsed();
        let pushed: TblPushRsp = body(&rsp)?;
        let good = pushed
            .results
            .iter()
            .filter(|r| r.status.is_success())
            .count();
        accepted += good;
        println!(
            "  {:>7} ms: devices {}..={} accepted {good} in {} ms",
            started.elapsed().as_millis(),
            chunk[0],
            chunk[chunk.len() - 1],
            took.as_millis()
        );
        times.push(took);
        let rest = Instant::now();
        while rest.elapsed() < pause {
            if let Some(reader) = reader.as_mut() {
                reader.service(host, started);
            }
            host.round(Duration::from_millis(5))?;
        }
    }
    let total = started.elapsed();
    times.sort();
    println!(
        "TBL_PUSH: {accepted} of {count} accepted in {} ms, batches of {batch}: median {} ms, slowest {} ms",
        total.as_millis(),
        times[times.len() / 2].as_millis(),
        times[times.len() - 1].as_millis()
    );
    if let Some(reader) = reader {
        println!(
            "reads meanwhile: {} answered (slowest {} ms), {} refused, {} not delivered, {} not answered",
            reader.answered,
            reader.slowest.as_millis(),
            reader.refused,
            reader.undelivered,
            reader.unanswered
        );
    }
    println!("stack after (high water, size): {:?}", stack(host)?);
    Ok(())
}

/// `--unpush N[,FIRST]`.
pub fn unpush<S: ByteStream>(host: &mut Host<S>, spec: &str) -> Result<(), String> {
    let spec = numbers(spec)?;
    let first = spec.get(1).copied().unwrap_or(0);
    let started = Instant::now();
    for index in first..first + spec[0] {
        let tid = host.request(&TblInvalidate {
            table: record_type::DEVICE,
            key: TableKey::Ieee(made_up(index)),
        });
        let rsp = host.response(tid)?;
        if !rsp.status().is_success() {
            return Err(format!(
                "TBL_INVALIDATE of device {index}: {:?}",
                rsp.status()
            ));
        }
    }
    println!(
        "TBL_INVALIDATE: {} devices in {} ms",
        spec[0],
        started.elapsed().as_millis()
    );
    Ok(())
}

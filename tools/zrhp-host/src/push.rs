//! Timed `TBL_PUSH` of made-up devices: how long the NCP's journal keeps it
//! from its other work.

use std::time::{Duration, Instant};

use zigbee_zrhp::codec::List;
use zigbee_zrhp::msg::data::EvtApsDataConfirm;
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
    open: Option<(u16, Instant)>,
    next: Instant,
    ok: usize,
    failed: usize,
    slowest: Duration,
}

impl Reader {
    const PAUSE: Duration = Duration::from_millis(100);

    fn service<S: ByteStream>(&mut self, host: &mut Host<S>, started: Instant) {
        while let Some(at) = host.inbox.iter().position(|m| m.kind == Kind::Event) {
            let event = host.inbox.remove(at);
            if event.msg_id == ids::EVT_LOG_RECORD
                && let Ok(log) = event.raw().decode::<EvtLogRecord>()
            {
                println!(
                    "  NCP [{} ms] {}",
                    log.time_ms,
                    log.text.as_str().unwrap_or("")
                );
            }
            if event.msg_id != ids::EVT_APS_DATA_CONFIRM {
                continue;
            }
            let Ok(confirm) = event.raw().decode::<EvtApsDataConfirm>() else {
                continue;
            };
            let Some((_, sent)) = self.open.filter(|(tid, _)| *tid == confirm.req_tid) else {
                continue;
            };
            self.open = None;
            self.next = Instant::now() + Self::PAUSE;
            self.slowest = self.slowest.max(sent.elapsed());
            if confirm.status == 0 {
                self.ok += 1;
            } else {
                self.failed += 1;
                println!(
                    "  {:>7} ms: read failed, status {} zb 0x{:02X} after {} ms",
                    started.elapsed().as_millis(),
                    confirm.status,
                    confirm.zb_status,
                    confirm.elapsed_ms
                );
            }
        }
        if self.open.is_none() && Instant::now() >= self.next {
            self.seq = self.seq.wrapping_add(1);
            let zcl = [0x00, self.seq, 0x00, 0x05, 0x00];
            let tid = data_request(host, self.nwk, 1, 1, 0x0104, 0x0000, &zcl);
            self.open = Some((tid, Instant::now()));
        }
    }
}

/// `--push N[,BATCH[,FIRST[,PAUSE_MS]]]`.
pub fn push<S: ByteStream>(
    host: &mut Host<S>,
    spec: &str,
    reader: Option<u16>,
) -> Result<(), String> {
    let spec = numbers(spec)?;
    let count = spec[0];
    let batch = spec.get(1).copied().unwrap_or(1).clamp(1, 16);
    let first = spec.get(2).copied().unwrap_or(0);
    let pause = Duration::from_millis(spec.get(3).copied().unwrap_or(0) as u64);
    println!("stack before (high water, size): {:?}", stack(host)?);
    let started = Instant::now();
    let mut reader = reader.map(|nwk| Reader {
        nwk,
        seq: 0,
        open: None,
        next: started,
        ok: 0,
        failed: 0,
        slowest: Duration::ZERO,
    });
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
            "reads meanwhile: {} answered, {} failed, slowest {} ms",
            reader.ok,
            reader.failed,
            reader.slowest.as_millis()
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

//! Host-side fixtures shared by the integration tests: the in-memory byte
//! pipe the NCP sees as its transport, and a zigbee-zrhp host link on its
//! other end.
#![allow(dead_code)]

use std::collections::VecDeque;

use ncp_coordinator_app::transport::{HostTransport, TransportInfo, UartChangeError};
use zigbee_zrhp::frame::TX_BUFFER_LEN;
use zigbee_zrhp::link::{Link, LinkConfig, LinkEvent};
use zigbee_zrhp::msg::{Batch, Kind, MsgHeader, RawMessage};
use zigbee_zrhp::queue::EndpointQueues;
use zigbee_zrhp::types::Endpoint;

#[derive(Default)]
pub struct Pipe {
    pub to_ncp: VecDeque<u8>,
    pub to_host: Vec<u8>,
    /// A UART link (`SYS_SET_UART` accepted) at this rate and flow control.
    pub uart: Option<(u32, bool)>,
    /// `apply_uart` answers `Busy` this many more times (a transfer still
    /// draining at the old rate).
    pub uart_busy: u8,
    /// Every applied `(baud, flow)`.
    pub uart_applied: Vec<(u32, bool)>,
    /// Bytes written before the last one was applied, not yet read.
    pub unread_at_apply: Vec<u8>,
    /// Reported as the transmit ring's unsent bytes.
    pub tx_pending: usize,
    /// The most bytes one `write` takes (USB-Serial-JTAG: 64), if any.
    pub write_limit: Option<usize>,
}

impl HostTransport for Pipe {
    fn read(&mut self, buf: &mut [u8]) -> usize {
        let n = buf.len().min(self.to_ncp.len());
        for slot in &mut buf[..n] {
            *slot = self.to_ncp.pop_front().unwrap();
        }
        n
    }
    fn write(&mut self, data: &[u8]) -> usize {
        let n = self
            .write_limit
            .map_or(data.len(), |limit| data.len().min(limit));
        self.to_host.extend_from_slice(&data[..n]);
        n
    }
    fn tx_backlog(&self) -> usize {
        self.tx_pending
    }
    fn info(&self) -> TransportInfo {
        match self.uart {
            Some((baud, flow_control)) => TransportInfo {
                kind: 2,
                baud,
                flow_control,
            },
            None => TransportInfo {
                kind: 1,
                baud: 0,
                flow_control: false,
            },
        }
    }
    fn check_uart(&self, _baud: u32, _flow: bool) -> Result<(), UartChangeError> {
        self.uart.map(|_| ()).ok_or(UartChangeError::Unsupported)
    }
    fn apply_uart(&mut self, baud: u32, flow: bool) -> Result<(), UartChangeError> {
        self.check_uart(baud, flow)?;
        if self.uart_busy > 0 {
            self.uart_busy -= 1;
            return Err(UartChangeError::Busy);
        }
        self.uart = Some((baud, flow));
        self.uart_applied.push((baud, flow));
        self.unread_at_apply.clone_from(&self.to_host);
        Ok(())
    }
}

/// One message the host received.
#[derive(Debug, Clone)]
pub struct Received {
    pub kind: Kind,
    pub msg_id: u16,
    pub tid: u16,
    pub payload: Vec<u8>,
}

impl Received {
    pub fn raw(&self) -> RawMessage<'_> {
        RawMessage {
            header: MsgHeader {
                kind: self.kind,
                retry: false,
                msg_id: self.msg_id,
                tid: self.tid,
                len: self.payload.len() as u16,
            },
            payload: &self.payload,
        }
    }

    pub fn status(&self) -> u8 {
        self.payload[0]
    }

    pub fn body<'a, T: zigbee_zrhp::codec::Wire<'a>>(&'a self) -> T {
        let response = self.raw().decode_response::<T>().unwrap();
        assert!(response.status.is_success(), "{:?}", response.status);
        response.body.unwrap()
    }

    pub fn event<'a, T: zigbee_zrhp::codec::Wire<'a>>(&'a self) -> T {
        self.raw().decode::<T>().unwrap()
    }
}

pub struct Host {
    pub link: Link<32, 32>,
    pub queues: EndpointQueues<4096>,
    pub tid: u16,
    pub inbox: Vec<Received>,
}

impl Host {
    pub fn new(now: u64) -> Self {
        Self::with_config(now, LinkConfig::desktop_host())
    }

    pub fn with_config(now: u64, config: LinkConfig) -> Self {
        let mut link = Link::new(config, 0x1A2B_3C4D);
        link.open(now, zigbee_zrhp::frame::ResetReason::HostOpen);
        Self {
            link,
            queues: EndpointQueues::new(),
            tid: 0,
            inbox: Vec::new(),
        }
    }

    pub fn request<'a, T: zigbee_zrhp::codec::Wire<'a> + zigbee_zrhp::msg::MessageDef>(
        &mut self,
        body: &T,
    ) -> u16 {
        self.tid += 1;
        self.queues.request(self.tid, body).unwrap();
        self.tid
    }

    pub fn request_empty(&mut self, msg_id: u16, endpoint: Endpoint) -> u16 {
        self.tid += 1;
        let tid = self.tid;
        self.queues
            .queue(endpoint)
            .raw(Kind::Request, msg_id, tid, &[])
            .unwrap();
        tid
    }

    pub fn pump(&mut self, now: u64, pipe: &mut Pipe) {
        let bytes = std::mem::take(&mut pipe.to_host);
        let mut offset = 0;
        loop {
            offset += self.link.push_rx(&bytes[offset..], now);
            while let Some(event) = self.link.poll_event() {
                if let LinkEvent::Data { payload, .. } = event {
                    for message in Batch::parse(payload).unwrap().iter() {
                        self.inbox.push(Received {
                            kind: message.header.kind,
                            msg_id: message.header.msg_id,
                            tid: message.header.tid,
                            payload: message.payload.to_vec(),
                        });
                    }
                }
            }
            if offset >= bytes.len() {
                break;
            }
        }
        let mut tx = [0u8; TX_BUFFER_LEN];
        while let Some(n) = self.link.poll_transmit(now, &mut self.queues, &mut tx) {
            pipe.to_ncp.extend(&tx[..n]);
        }
    }

    pub fn response(&mut self, tid: u16) -> Received {
        let index = self
            .inbox
            .iter()
            .position(|m| m.kind == Kind::Response && m.tid == tid)
            .unwrap_or_else(|| panic!("no response to tid {tid}: {:?}", self.inbox));
        self.inbox.remove(index)
    }

    pub fn event(&mut self, msg_id: u16) -> Option<Received> {
        let index = self
            .inbox
            .iter()
            .position(|m| m.kind == Kind::Event && m.msg_id == msg_id)?;
        Some(self.inbox.remove(index))
    }
}

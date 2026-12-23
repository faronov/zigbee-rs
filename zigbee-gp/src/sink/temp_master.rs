//! Which node delivers a GP Response to a bidirectional GPD (GP 1.1.1
//! A.3.6.2.3).
//!
//! The first proxy to forward a GPDF is often the wrong one: it may be one
//! that cannot transmit to the GPD. The sink collects the forwarders of the
//! same GPDF for Dmax and appoints, in this order, this node itself, a
//! proxy that announces the bidirectional capability, the best GPP-GPD
//! link, the lowest address.
//!
//! The capability bit is a preference, not a condition: Silicon Labs' Basic
//! Proxy (gecko_sdk `green-power-client.c`) clears it and still queues and
//! delivers Commissioning Replies, and some proxies that clear it cannot.
//! What a frame does not tell, the GPD's behaviour does: a TempMaster
//! transmits on the GPD's next frame, so a GPD that asks yet again was not
//! reached, and the next answer goes through another proxy.

use crate::cluster::ProxyInfo;

/// How long forwarders of one GPDF are collected: Dmax, the longest
/// tunnelling delay (gecko_sdk `GP_DMAX`).
pub const ELECTION_MS: u32 = 100;
/// A repeated request sooner than this after an appointment does not count
/// against the TempMaster: the GP Response may still be on its way.
const SETTLE_MS: u32 = 250;
/// TempMasters remembered as not delivering.
const MAX_FAILED: usize = 3;
const NOBODY: u16 = 0xFFFF;

/// A node that could transmit to the GPD.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Candidate {
    nwk: u16,
    own: bool,
    capable: bool,
    link: u8,
}

impl Candidate {
    /// This node, which heard the GPD directly.
    pub fn own(nwk: u16) -> Self {
        Self {
            nwk,
            own: true,
            capable: true,
            link: u8::MAX,
        }
    }

    /// The proxy a (Commissioning) Notification names.
    pub fn proxy(info: ProxyInfo, capable: bool) -> Option<Self> {
        let (nwk, link) = match info {
            ProxyInfo::Link { gpp_short, link } => (gpp_short, link.0),
            // A GP 1.0 distance is not comparable with a link quality.
            ProxyInfo::Distance { gpp_short, .. } => (gpp_short, 0),
            ProxyInfo::None => return None,
        };
        Some(Self {
            nwk,
            own: false,
            capable,
            link,
        })
    }

    /// No later forwarder can be preferred for more than its RSSI.
    fn unbeatable(&self) -> bool {
        self.own || self.capable && self.link >> 6 == 3
    }
}

/// An election in progress for the GPDF with frame counter `counter`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Election {
    counter: u32,
    best: Candidate,
    due_ms: u32,
}

/// The TempMaster of one GPD: the election of the current answer and what
/// became of the previous ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct TempMaster {
    election: Option<Election>,
    /// Appointed node, since when, requests repeated since.
    current: Option<(u16, u32, u8)>,
    failed: [u16; MAX_FAILED],
}

impl TempMaster {
    pub const fn new() -> Self {
        Self {
            election: None,
            current: None,
            failed: [NOBODY; MAX_FAILED],
        }
    }

    fn rank(&self, c: &Candidate) -> (bool, bool, bool, u8, u16) {
        (
            !self.failed.contains(&c.nwk),
            c.own,
            c.capable,
            c.link,
            NOBODY - c.nwk,
        )
    }

    /// The GPD asks (again), in the GPDF `counter` that `candidate`
    /// received. The answer goes out once [`Self::elected`] names a node.
    pub fn request(&mut self, counter: u32, candidate: Candidate, now_ms: u32) {
        if let Some((nwk, since, repeats)) = &mut self.current
            && now_ms.wrapping_sub(*since) >= SETTLE_MS
        {
            // The first repetition is the frame the reply was waiting for.
            *repeats += 1;
            if *repeats > 1 {
                self.failed.rotate_right(1);
                self.failed[0] = *nwk;
                self.current = None;
            }
        }
        let at_once = self.current.is_some()
            || candidate.unbeatable() && !self.failed.contains(&candidate.nwk);
        self.election = Some(Election {
            counter,
            best: candidate,
            due_ms: now_ms.wrapping_add(if at_once { 0 } else { ELECTION_MS }),
        });
    }

    /// Another forwarder of the GPDF `counter`.
    pub fn consider(&mut self, counter: u32, candidate: Candidate) {
        if let Some(e) = self.election
            && e.counter == counter
            && self.rank(&candidate) > self.rank(&e.best)
        {
            self.election = Some(Election {
                best: candidate,
                ..e
            });
        }
    }

    /// When the election in progress ends.
    pub fn deadline(&self) -> Option<u32> {
        self.election.map(|e| e.due_ms)
    }

    /// End an election that is due and return the TempMaster to appoint.
    pub fn elected(&mut self, now_ms: u32) -> Option<u16> {
        let e = self.election.filter(|e| super::due(now_ms, e.due_ms))?;
        self.election = None;
        if let Some((nwk, ..)) = self.current {
            return Some(nwk);
        }
        let nwk = e.best.nwk;
        for f in &mut self.failed {
            if *f == nwk {
                *f = NOBODY;
            }
        }
        self.current = Some((nwk, now_ms, 0));
        Some(nwk)
    }
}

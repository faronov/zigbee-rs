//! GPDF duplicate filtering (GP spec A.3.6.1.2).
//!
//! A GPDF is a duplicate if the same GPD sent a frame with the same MAC
//! sequence number (level 0) or security frame counter (levels 2/3) within
//! `gpDuplicateTimeout`. The filter is a fixed-size ring with wrapping
//! millisecond timestamps.
//!
//! [`RecentFrames`] is the sink's longer memory for unprotected GPDs, whose
//! late copies no frame counter exposes.

use crate::types::GpdId;

/// Default gpDuplicateTimeout in milliseconds.
pub const DUPLICATE_TIMEOUT_MS: u32 = 2_000;

#[derive(Debug, Clone, Copy)]
struct Entry {
    gpd: GpdId,
    counter: u32,
    seen_ms: u32,
}

/// Fixed-capacity duplicate filter.
#[derive(Debug)]
pub struct DuplicateFilter<const N: usize> {
    entries: [Option<Entry>; N],
    next: usize,
    timeout_ms: u32,
}

impl<const N: usize> Default for DuplicateFilter<N> {
    fn default() -> Self {
        Self::new(DUPLICATE_TIMEOUT_MS)
    }
}

impl<const N: usize> DuplicateFilter<N> {
    /// Create a filter with the given timeout.
    pub const fn new(timeout_ms: u32) -> Self {
        Self {
            entries: [None; N],
            next: 0,
            timeout_ms,
        }
    }

    fn expired(&self, e: &Entry, now_ms: u32) -> bool {
        now_ms.wrapping_sub(e.seen_ms) >= self.timeout_ms
    }

    /// Returns `true` if the frame is a duplicate; otherwise records it.
    ///
    /// `counter` is the security frame counter for protected frames or the
    /// MAC sequence number for unprotected frames.
    pub fn check_and_record(&mut self, gpd: &GpdId, counter: u32, now_ms: u32) -> bool {
        let mut free = None;
        for i in 0..N {
            match self.entries[i] {
                Some(e) if self.expired(&e, now_ms) => {
                    self.entries[i] = None;
                    free.get_or_insert(i);
                }
                Some(e) if e.gpd == *gpd && e.counter == counter => return true,
                Some(_) => {}
                None => {
                    free.get_or_insert(i);
                }
            }
        }
        if N == 0 {
            return false;
        }
        let slot = free.unwrap_or_else(|| {
            let s = self.next;
            self.next = (self.next + 1) % N;
            s
        });
        self.entries[slot] = Some(Entry {
            gpd: *gpd,
            counter,
            seen_ms: now_ms,
        });
        false
    }

    /// Forget all entries for a GPD (e.g. after decommissioning).
    pub fn forget(&mut self, gpd: &GpdId) {
        for e in self.entries.iter_mut() {
            if e.is_some_and(|e| e.gpd == *gpd) {
                *e = None;
            }
        }
    }
}

/// [`RecentFrames`] forgets a GPD that sent nothing new for this long.
pub const RECENT_TIMEOUT_MS: u32 = 600_000;
/// Frames remembered of a GPD with incremental MAC sequence numbers.
pub const RECENT_FRAMES: usize = 16;
/// Frames remembered of a GPD that picks its MAC sequence numbers at random:
/// each one costs a new, identical frame with a probability of 1/256.
pub const RECENT_RANDOM_FRAMES: usize = 4;

/// MAC sequence number, command, payload length, payload or its digest.
type RecentFrame = [u8; 6];

/// The last frames accepted from one unprotected GPD.
///
/// A proxy may forward a GPDF again minutes later (Koenkk/zigbee2mqtt#33661:
/// 136 to 202 s), long after gpDuplicateTimeout. A protected GPD's frame
/// counter exposes such a copy; an unprotected one has only the 8-bit MAC
/// sequence number. A frame is a copy if its sequence number and its
/// content equal those of one of the last frames accepted. The command and
/// up to three bytes of payload, which switches and dimmers send, are
/// compared as they are; of a longer payload the length and a 24-bit digest.
///
/// What cannot be told apart: a new frame with the content and sequence
/// number of a remembered one (a GPD that restarted its numbers) is taken
/// for a copy, and a copy is accepted once enough newer frames, a long
/// silence or a restart of the sink have displaced the original. A forged
/// or altered frame is accepted as always without security.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecentFrames {
    /// Newest first.
    frames: [RecentFrame; RECENT_FRAMES],
    len: u8,
    last_ms: u32,
}

impl Default for RecentFrames {
    fn default() -> Self {
        Self::new()
    }
}

impl RecentFrames {
    /// Nothing remembered.
    pub const fn new() -> Self {
        Self {
            frames: [[0; 6]; RECENT_FRAMES],
            len: 0,
            last_ms: 0,
        }
    }

    /// `true` if the frame is a copy of a remembered one; otherwise it is
    /// remembered. `incremental`: the GPD announced the MAC sequence number
    /// capability.
    pub fn check_and_record(
        &mut self,
        incremental: bool,
        mac_seq: u8,
        command_id: u8,
        payload: &[u8],
        now_ms: u32,
    ) -> bool {
        if now_ms.wrapping_sub(self.last_ms) >= RECENT_TIMEOUT_MS {
            self.len = 0;
        }
        let mut frame = [mac_seq, command_id, payload.len() as u8, 0, 0, 0];
        if payload.len() <= 3 {
            frame[3..3 + payload.len()].copy_from_slice(payload);
        } else {
            // FNV-1a, folded to 24 bits.
            let hash = payload.iter().fold(0x811C_9DC5u32, |h, b| {
                (h ^ u32::from(*b)).wrapping_mul(0x0100_0193)
            });
            frame[3..].copy_from_slice(&((hash >> 24) ^ hash).to_le_bytes()[..3]);
        }
        let depth = if incremental {
            RECENT_FRAMES
        } else {
            RECENT_RANDOM_FRAMES
        };
        if self.frames[..usize::from(self.len).min(depth)].contains(&frame) {
            return true;
        }
        self.frames.rotate_right(1);
        self.frames[0] = frame;
        self.len = (self.len + 1).min(RECENT_FRAMES as u8);
        self.last_ms = now_ms;
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_duplicates_within_timeout() {
        let mut f = DuplicateFilter::<4>::default();
        let g = GpdId::SrcId(1);
        assert!(!f.check_and_record(&g, 5, 0));
        assert!(f.check_and_record(&g, 5, 1999));
        assert!(!f.check_and_record(&g, 6, 10));
        assert!(!f.check_and_record(&GpdId::SrcId(2), 5, 10));
        assert!(!f.check_and_record(&g, 5, 2000));
    }

    #[test]
    fn wraps_time_and_evicts() {
        let mut f = DuplicateFilter::<2>::default();
        let g = GpdId::SrcId(1);
        assert!(!f.check_and_record(&g, 1, u32::MAX - 10));
        assert!(f.check_and_record(&g, 1, 100));
        assert!(!f.check_and_record(&g, 2, 100));
        assert!(!f.check_and_record(&g, 3, 100));
        // Oldest slot was overwritten; table holds at most N entries.
        assert_eq!(f.entries.iter().filter(|e| e.is_some()).count(), 2);
    }

    /// Frames that differ in their command or a short payload are never
    /// taken for copies, whatever the sequence number.
    #[test]
    fn different_short_frames_are_no_copies() {
        let frame = |f: &mut RecentFrames, command, payload: &[u8]| {
            f.check_and_record(true, 9, command, payload, 1)
        };
        // Move Up at rate 42, then Stop.
        let mut f = RecentFrames::new();
        assert!(!frame(&mut f, 0x30, &[42]));
        assert!(!frame(&mut f, 0x34, &[]));
        assert!(frame(&mut f, 0x30, &[42]));
        for command in 0..=255 {
            for byte in 0..=255 {
                let mut f = RecentFrames::new();
                assert!(!frame(&mut f, 0x30, &[42]));
                assert_eq!(
                    frame(&mut f, command, &[byte]),
                    (command, byte) == (0x30, 42)
                );
            }
        }
        // Lengths, and a payload that is only digested.
        let mut f = RecentFrames::new();
        for payload in [
            &[][..],
            &[0],
            &[0; 2],
            &[0; 3],
            &[0; 4],
            &[0; 5],
            &[0, 0, 0, 1],
        ] {
            assert!(!frame(&mut f, 0xA0, payload), "{payload:?}");
            assert!(frame(&mut f, 0xA0, payload), "{payload:?}");
        }
    }
}

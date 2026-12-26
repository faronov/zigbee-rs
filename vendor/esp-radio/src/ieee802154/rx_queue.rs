//! The driver's bounded receive queue and the slot for the Imm-Ack a
//! transmission waits for (local patches `ieee802154-rx-bound` and
//! `ieee802154-ack-slot`, see `LOCAL-PATCHES.md`). No hardware access:
//! product host tests source-link this file.

extern crate alloc;

use self::alloc::collections::VecDeque;

/// Received frames, oldest first, never more than the limit.
pub(crate) struct RxQueue<T> {
    frames: VecDeque<T>,
    limit: usize,
    dropped: u32,
}

impl<T> RxQueue<T> {
    pub(crate) const fn new(limit: usize) -> Self {
        Self {
            frames: VecDeque::new(),
            limit,
            dropped: 0,
        }
    }

    /// Set the limit and allocate room for it, so that the interrupt handler
    /// never grows the queue. Without the memory the limit is what fits.
    pub(crate) fn set_limit(&mut self, limit: usize) {
        if self.frames.capacity() < limit {
            let missing = limit - self.frames.len();
            let _ = self.frames.try_reserve_exact(missing);
        }
        self.limit = limit.min(self.frames.capacity());
    }

    /// Append `frame`; a full queue drops and counts it (`false`).
    pub(crate) fn push(&mut self, frame: T) -> bool {
        if self.frames.len() >= self.limit {
            self.dropped = self.dropped.wrapping_add(1);
            return false;
        }
        self.frames.push_back(frame);
        true
    }

    pub(crate) fn pop(&mut self) -> Option<T> {
        self.frames.pop_front()
    }

    /// Drop every frame behind the first `count`.
    pub(crate) fn keep_first(&mut self, count: usize) {
        self.frames.truncate(count);
    }

    pub(crate) fn len(&self) -> usize {
        self.frames.len()
    }

    pub(crate) fn is_full(&self) -> bool {
        self.frames.len() >= self.limit
    }

    /// Frames dropped on a full queue since boot (wraps).
    pub(crate) fn dropped(&self) -> u32 {
        self.dropped
    }
}

/// The Imm-Ack of the transmission in progress. It has a place of its own:
/// a full queue cannot lose it, and an acknowledgement received before the
/// transmission began cannot answer it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AckSlot {
    /// Nobody waits.
    Idle,
    /// The sequence number of the frame on the air.
    Waiting(u8),
    /// Its acknowledgement and that one's Frame Pending bit.
    Heard { frame_pending: bool },
}

impl AckSlot {
    /// A transmission begins: forget what was heard before it.
    pub(crate) fn begin(&mut self, sequence: Option<u8>) {
        *self = match sequence {
            Some(sequence) => Self::Waiting(sequence),
            None => Self::Idle,
        };
    }

    /// Whether the received MAC `frame` (FCS bytes included) is an Imm-Ack
    /// heard while a transmission waits for one: the awaited one is kept
    /// here, another exchange's is of no use. Neither belongs in the queue.
    pub(crate) fn offer(&mut self, frame: &[u8]) -> bool {
        let Self::Waiting(expected) = *self else {
            return false;
        };
        let &[fcf, _, sequence, _, _] = frame else {
            return false;
        };
        if fcf & 0x07 != 0x02 {
            return false;
        }
        if sequence == expected {
            *self = Self::Heard {
                frame_pending: fcf & 0x10 != 0,
            };
        }
        true
    }

    /// The Frame Pending bit of the awaited acknowledgement, once.
    pub(crate) fn take(&mut self) -> Option<bool> {
        let Self::Heard { frame_pending } = *self else {
            return None;
        };
        *self = Self::Idle;
        Some(frame_pending)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMIT: usize = 20;

    fn ack(sequence: u8, frame_pending: bool) -> [u8; 5] {
        // The radio replaced the FCS with RSSI and LQI.
        [0x02 | u8::from(frame_pending) << 4, 0, sequence, 0xB0, 9]
    }

    fn full() -> RxQueue<usize> {
        let mut queue = RxQueue::new(10);
        queue.set_limit(LIMIT);
        for frame in 0..LIMIT {
            assert!(queue.push(frame));
        }
        queue
    }

    #[test]
    fn a_full_queue_drops_counts_and_does_not_grow() {
        let mut queue = full();
        let capacity = queue.frames.capacity();
        assert!(queue.is_full());
        assert!(!queue.push(LIMIT));
        assert!(!queue.push(LIMIT + 1));
        assert_eq!((queue.len(), queue.dropped()), (LIMIT, 2));
        assert_eq!(queue.frames.capacity(), capacity);
        assert_eq!(queue.pop(), Some(0), "the oldest frames stay");
        assert!(queue.push(LIMIT + 2));
    }

    #[test]
    fn the_whole_limit_is_allocated_before_the_first_frame() {
        let mut queue = RxQueue::<[u8; 144]>::new(10);
        queue.set_limit(LIMIT);
        let capacity = queue.frames.capacity();
        assert!(capacity >= LIMIT);
        while queue.push([0; 144]) {}
        assert_eq!(queue.frames.capacity(), capacity);
    }

    #[test]
    fn a_limit_changed_with_frames_queued_keeps_them() {
        let mut queue = full();
        queue.set_limit(LIMIT + 5);
        assert!(queue.frames.capacity() >= LIMIT + 5);
        for frame in 0..5 {
            assert!(queue.push(frame));
        }
        assert!(!queue.push(5));
    }

    #[test]
    fn frames_behind_the_kept_ones_are_discarded() {
        let mut queue = full();
        queue.keep_first(2);
        assert_eq!((queue.pop(), queue.pop()), (Some(0), Some(1)));
        assert_eq!(queue.pop(), None);
        assert_eq!(queue.dropped(), 0, "a discard is not an overflow");
    }

    #[test]
    fn only_the_awaited_acknowledgement_is_taken() {
        let mut slot = AckSlot::Idle;
        assert!(!slot.offer(&ack(7, false)), "nobody waits");
        slot.begin(Some(7));
        assert!(slot.offer(&ack(8, false)), "another exchange's: dropped");
        assert_eq!(slot, AckSlot::Waiting(7));
        assert!(!slot.offer(&[0x41, 0x88, 7, 0xB0, 9]), "not an ACK");
        assert!(!slot.offer(&[0x02, 0, 7, 1, 2, 3]), "not an Imm-Ack");
        assert_eq!(slot.take(), None);
        assert!(slot.offer(&ack(7, true)));
        assert_eq!(slot.take(), Some(true));
        assert_eq!(slot.take(), None);
    }

    #[test]
    fn an_acknowledgement_heard_before_the_transmission_does_not_confirm_it() {
        let mut slot = AckSlot::Idle;
        slot.begin(Some(7));
        assert!(slot.offer(&ack(7, false)));
        // Not collected (its transmission was given up); the same sequence
        // number is used again.
        slot.begin(Some(7));
        assert_eq!(slot.take(), None);
        // An unacknowledged transmission waits for nothing.
        slot.begin(None);
        assert!(!slot.offer(&ack(7, false)));
        assert_eq!(slot.take(), None);
    }
}

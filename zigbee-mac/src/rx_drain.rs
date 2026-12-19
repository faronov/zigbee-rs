//! Draining a radio's receive queue past the records that are discarded
//! (the ESP32 PHYs: a malformed record, a Data Request whose ACK decision
//! is unknown). A discarded record is not "nothing queued": the records
//! behind it are taken at once, not after the next wake-up.

/// What taking one record from the radio's queue gave.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RxTake {
    /// A frame, delivered.
    Frame,
    /// A record taken and dropped: more may follow.
    Discarded,
    /// The queue is empty.
    Empty,
}

/// Records taken past discarded ones in one call: more than any ESP
/// radio queue holds (esp-radio: 20).
pub(crate) const MAX_DISCARDED: usize = 32;

/// Take records with `take` until one is a frame (`true`) or the queue is
/// empty (`false`), skipping discarded records (at most [`MAX_DISCARDED`]
/// of them: then `false`, and the caller's next probe goes on).
pub(crate) fn take_next(mut take: impl FnMut() -> RxTake) -> bool {
    for _ in 0..=MAX_DISCARDED {
        match take() {
            RxTake::Frame => return true,
            RxTake::Empty => return false,
            RxTake::Discarded => {}
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;

    use super::*;

    /// A queue of `records`; `taken` counts the takes.
    fn queue<'a>(records: &'a [RxTake], taken: &'a Cell<usize>) -> impl FnMut() -> RxTake + 'a {
        move || {
            let index = taken.get();
            taken.set(index + 1);
            records.get(index).copied().unwrap_or(RxTake::Empty)
        }
    }

    #[test]
    fn discarded_records_do_not_hide_the_frames_behind_them() {
        let taken = Cell::new(0);
        let records = [RxTake::Discarded, RxTake::Discarded, RxTake::Frame];
        assert!(take_next(queue(&records, &taken)));
        assert_eq!(taken.get(), 3);
    }

    #[test]
    fn an_empty_queue_and_one_emptied_by_discards_end_the_drain() {
        let taken = Cell::new(0);
        assert!(!take_next(queue(&[], &taken)));
        assert_eq!(taken.get(), 1);
        let taken = Cell::new(0);
        let records = [RxTake::Discarded, RxTake::Empty];
        assert!(!take_next(queue(&records, &taken)));
        assert_eq!(taken.get(), 2);
    }

    #[test]
    fn the_drain_is_bounded() {
        let taken = Cell::new(0);
        let records = [RxTake::Discarded; MAX_DISCARDED + 8];
        assert!(!take_next(queue(&records, &taken)));
        assert_eq!(taken.get(), MAX_DISCARDED + 1);
    }
}

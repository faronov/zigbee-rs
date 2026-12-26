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
/// radio queue holds (esp-radio: 32).
pub(crate) const MAX_DISCARDED: usize = 40;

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

/// Whether `frame` is a beacon heard on another channel than the one the
/// radio is tuned to: it completed after a scan left that channel (or was
/// queued before the scan). The MAC attributes a beacon to the channel it is
/// scanning, so this one is dropped instead of advertising its network on the
/// wrong channel. Other frames are for this device wherever they were heard.
pub(crate) fn late_beacon(frame: &[u8], heard_on: u8, tuned_to: u8) -> bool {
    heard_on != tuned_to && frame.first().is_some_and(|fcf| fcf & 0x07 == 0)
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
    fn a_beacon_of_the_channel_the_scan_left_is_not_the_next_channels() {
        // Beacon (FCF 0x8000) and data frame (0x8861).
        let (beacon, data) = ([0x00, 0x80, 9], [0x61, 0x88, 9]);
        assert!(late_beacon(&beacon, 11, 12));
        assert!(!late_beacon(&beacon, 12, 12));
        assert!(!late_beacon(&data, 11, 12), "ours from before the scan");
    }

    #[test]
    fn the_drain_is_bounded() {
        let taken = Cell::new(0);
        let records = [RxTake::Discarded; MAX_DISCARDED + 8];
        assert!(!take_next(queue(&records, &taken)));
        assert_eq!(taken.get(), MAX_DISCARDED + 1);
    }
}

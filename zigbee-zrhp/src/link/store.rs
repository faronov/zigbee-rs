//! Payload storage of one link direction.
//!
//! Transmit payloads stay stored until acknowledged (byte-identical
//! retransmission); received payloads are stored only while they wait for
//! an earlier frame of their endpoint (a frame deliverable on arrival is
//! lent straight from the COBS accumulator, see [`Link`](super::Link)).
//!
//! * [`Slots`] — one 640-byte region per window slot: storage never limits
//!   the window. The default.
//! * [`Arena`] — `B` bytes shared by the slots of the direction, allocated
//!   by length (first fit, compacted when fragmented). Smaller than
//!   [`Slots`] when frames are short; when it is full the sender waits for
//!   acknowledgements (counted as blocked by the window) and the receiver
//!   drops out-of-order frames unrecorded (counted in `rx_overflow`, the
//!   peer retransmits them).

use crate::frame::MAX_PAYLOAD;

mod sealed {
    pub trait Sealed {}
}

/// Payload bytes of one link direction: [`Slots`] or [`Arena`].
pub trait FrameStore: sealed::Sealed {
    /// Zeroed storage (`const`, so a link can live in a `static`).
    const EMPTY: Self;
    /// Size in bytes.
    const LEN: usize;
    /// One fixed region per slot (slot `i` at `i × 640`).
    #[doc(hidden)]
    const FIXED: bool;
    #[doc(hidden)]
    fn bytes(&self) -> &[u8];
    #[doc(hidden)]
    fn bytes_mut(&mut self) -> &mut [u8];
}

/// `N` fixed 640-byte regions, one per slot (`N` must be at least the
/// window of the direction).
pub struct Slots<const N: usize>([[u8; MAX_PAYLOAD]; N]);

impl<const N: usize> sealed::Sealed for Slots<N> {}

impl<const N: usize> FrameStore for Slots<N> {
    const EMPTY: Self = Self([[0; MAX_PAYLOAD]; N]);
    const LEN: usize = N * MAX_PAYLOAD;
    const FIXED: bool = true;
    fn bytes(&self) -> &[u8] {
        self.0.as_flattened()
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        self.0.as_flattened_mut()
    }
}

/// `B` bytes shared by every slot of the direction, allocated by frame
/// length. A transmit arena needs `B ≥ 640` (one full frame); a receive
/// arena may be smaller, even empty (no reordering: out-of-order frames are
/// then always retransmitted).
pub struct Arena<const B: usize>([u8; B]);

impl<const B: usize> sealed::Sealed for Arena<B> {}

impl<const B: usize> FrameStore for Arena<B> {
    const EMPTY: Self = Self([0; B]);
    const LEN: usize = B;
    const FIXED: bool = false;
    fn bytes(&self) -> &[u8] {
        &self.0
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.0
    }
}

/// A slot that may hold a payload extent in an [`Arena`].
pub(super) trait Extent {
    /// `(offset, length)` of the stored payload, `None` when the slot holds
    /// no bytes.
    fn extent(&self) -> Option<(usize, usize)>;
    fn set_off(&mut self, off: usize);
}

/// First offset at which `need` bytes fit between the stored extents.
pub(super) fn first_fit<S: Extent>(slots: &[S], cap: usize, need: usize) -> Option<usize> {
    let fits = |start: usize| {
        start + need <= cap
            && slots
                .iter()
                .filter_map(Extent::extent)
                .all(|(o, l)| start + need <= o || o + l <= start)
    };
    if fits(0) {
        return Some(0);
    }
    slots
        .iter()
        .filter_map(Extent::extent)
        .map(|(o, l)| o + l)
        .filter(|&start| fits(start))
        .min()
}

/// Bytes held by the stored extents.
pub(super) fn used<S: Extent>(slots: &[S]) -> usize {
    slots
        .iter()
        .filter_map(Extent::extent)
        .map(|(_, l)| l)
        .sum()
}

/// Move every stored extent down, in offset order, so the free bytes form
/// one run at the end. Returns where that run starts.
pub(super) fn compact<S: Extent>(slots: &mut [S], buf: &mut [u8]) -> usize {
    let mut cursor = 0;
    loop {
        // Extents below `cursor` are already placed; the others all start
        // at or above it (extents never overlap).
        let next = slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.extent().map(|(o, l)| (i, o, l)))
            .filter(|&(_, o, _)| o >= cursor)
            .min_by_key(|&(_, o, _)| o);
        let Some((i, o, l)) = next else {
            return cursor;
        };
        if o != cursor {
            buf.copy_within(o..o + l, cursor);
            slots[i].set_off(cursor);
        }
        cursor += l;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy)]
    struct E(Option<(usize, usize)>);

    impl Extent for E {
        fn extent(&self) -> Option<(usize, usize)> {
            self.0.filter(|&(_, l)| l > 0)
        }
        fn set_off(&mut self, off: usize) {
            if let Some((o, _)) = &mut self.0 {
                *o = off;
            }
        }
    }

    #[test]
    fn first_fit_uses_the_lowest_gap() {
        let s = [E(Some((10, 5))), E(None), E(Some((30, 10)))];
        assert_eq!(first_fit(&s, 64, 10), Some(0));
        assert_eq!(first_fit(&s, 64, 11), Some(15));
        assert_eq!(first_fit(&s, 64, 16), Some(40));
        assert_eq!(first_fit(&s, 64, 25), None);
        assert_eq!(first_fit(&s, 64, 0), Some(0));
        assert_eq!(used(&s), 15);
    }

    #[test]
    fn compact_keeps_order_and_bytes() {
        let mut buf = [0u8; 32];
        buf[4..7].copy_from_slice(b"abc");
        buf[12..14].copy_from_slice(b"de");
        buf[20..24].copy_from_slice(b"fghi");
        // Stored out of offset order, with a zero-length and an empty slot.
        let mut s = [
            E(Some((20, 4))),
            E(Some((9, 0))),
            E(Some((4, 3))),
            E(None),
            E(Some((12, 2))),
        ];
        assert_eq!(compact(&mut s, &mut buf), 9);
        assert_eq!(&buf[..9], b"abcdefghi");
        assert_eq!(s[2].0, Some((0, 3)));
        assert_eq!(s[4].0, Some((3, 2)));
        assert_eq!(s[0].0, Some((5, 4)));
        assert_eq!(first_fit(&s, 32, 23), Some(9));
        // Already compact: nothing moves.
        assert_eq!(compact(&mut s, &mut buf), 9);
        assert_eq!(&buf[..9], b"abcdefghi");
    }
}

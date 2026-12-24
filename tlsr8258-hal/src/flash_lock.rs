//! Which flash addresses may be changed: the chip's own lock bits, and the
//! window that a product sets for this driver.
//!
//! Pure logic behind a small trait, so host tests can run all of it.
//!
//! # Lock bits
//!
//! The lock bits of the status register are non-volatile. Another firmware may
//! leave them behind, and the chip then ignores every program and erase without
//! an error. The data sheets promise 100,000 erases for the array and say
//! nothing about the status register, and these parts have no volatile write
//! (`50h`). So it is written only when it is in the way, and never again.
//!
//! | JEDEC id | Parts | Bits | Source |
//! |---|---|---|---|
//! | `5E 32 14` | ZB25WD80B | BP2..BP0: from address 0 upwards | data sheet, table 6.2 |
//! | `C8 60 14` | GD25LD80E | the same; CMP turns it round | data sheet, tables 2 and 3 |
//! | `C8 60 14` | GD25LD80C | the same id, bit 5 reads as 0 | data sheet |

use core::ops::Range;

const SECTOR: u32 = 4096;
const CAPACITY: u32 = 0x10_0000;

/// Write in progress, write enable latch: read only.
const READ_ONLY: u8 = 0b0000_0011;
const BLOCK_PROTECT: u8 = 0b0001_1100;
const COMPLEMENT: u8 = 0b0010_0000;
/// With this bit the write protect pin decides, and nobody knows its level.
const PIN_PROTECT: u8 = 0b1000_0000;

/// Complement of "the lower 768 KiB".
const LOCK_UPPER_256K: u8 = COMPLEMENT | 0b0001_1000;
const UPPER_256K: u32 = 0xC_0000;

/// The status register of the fitted chip.
pub(crate) trait StatusRegister {
    type Error;

    fn jedec(&mut self) -> Result<[u8; 3], Self::Error>;
    fn status(&mut self) -> Result<u8, Self::Error>;
    /// An error if the supply is low, or cannot be measured.
    fn check_supply(&mut self) -> Result<(), Self::Error>;
    /// The non-volatile write.
    fn write_status(&mut self, value: u8) -> Result<(), Self::Error>;
}

/// What [`make_writable`] found, and did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum FlashLock {
    /// The range was writable already. Nothing was written.
    Fits,
    /// The range was locked, and is writable now.
    Opened,
    /// The range is locked, and the caller did not allow a write.
    Locked,
    /// The range is still locked after the attempt, or the write protect pin
    /// has a say.
    Refused,
    /// Not one of the chips above. Nothing was written, and nobody knows what
    /// is locked.
    UnknownChip([u8; 3]),
}

struct Chip {
    /// CMP exists. Revision C has the same id and does not take it.
    may_have_complement: bool,
}

impl Chip {
    const fn of(jedec: [u8; 3]) -> Option<Self> {
        match jedec {
            [0x5E, 0x32, 0x14] => Some(Self {
                may_have_complement: false,
            }),
            [0xC8, 0x60, 0x14] => Some(Self {
                may_have_complement: true,
            }),
            _ => None,
        }
    }

    /// The bits that this module may change.
    const fn lock_bits(&self) -> u8 {
        if self.may_have_complement {
            BLOCK_PROTECT | COMPLEMENT
        } else {
            BLOCK_PROTECT
        }
    }

    const fn locked(&self, status: u8) -> Range<u32> {
        let end = match (status & BLOCK_PROTECT) >> 2 {
            0 => 0,
            1 => 0xF_E000,
            2 => 0xF_C000,
            3 => 0xF_8000,
            4 => 0xF_0000,
            5 => 0xE_0000,
            6 => 0xC_0000,
            _ => CAPACITY,
        };
        if self.may_have_complement && status & COMPLEMENT != 0 {
            end..CAPACITY
        } else {
            0..end
        }
    }

    fn is_writable(&self, status: u8, range: &Range<u32>) -> bool {
        let locked = self.locked(status);
        locked.is_empty() || range.end <= locked.start || locked.end <= range.start
    }
}

/// Make `range` writable, if it is not and `may_write`.
///
/// One attempt: where the chip can do it and `range` allows it, the upper
/// 256 KiB are locked instead, which hold the factory data. If the chip does not
/// take that, everything is opened. So this writes the register twice at most,
/// and not at all if `range` is writable already.
pub(crate) fn make_writable<R: StatusRegister>(
    register: &mut R,
    range: Range<u32>,
    may_write: bool,
) -> Result<FlashLock, R::Error> {
    let jedec = register.jedec()?;
    let Some(chip) = Chip::of(jedec) else {
        return Ok(FlashLock::UnknownChip(jedec));
    };
    let mut status = register.status()?;
    if chip.is_writable(status, &range) {
        return Ok(FlashLock::Fits);
    }
    if status & PIN_PROTECT != 0 {
        return Ok(FlashLock::Refused);
    }
    if !may_write {
        return Ok(FlashLock::Locked);
    }
    let first = if chip.may_have_complement && range.end <= UPPER_256K {
        LOCK_UPPER_256K
    } else {
        0
    };
    for lock in [first, 0] {
        register.check_supply()?;
        register.write_status(status & !(chip.lock_bits() | READ_ONLY) | lock)?;
        status = register.status()?;
        if chip.is_writable(status, &range) {
            return Ok(FlashLock::Opened);
        }
        if first == 0 {
            break;
        }
    }
    Ok(FlashLock::Refused)
}

/// The only addresses that may be programmed or erased, as whole sectors:
/// first and end sector in one word. Zero means that no product has set one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct WriteWindow(u32);

impl WriteWindow {
    pub(crate) const fn from_word(word: u32) -> Self {
        Self(word)
    }

    pub(crate) const fn word(self) -> u32 {
        self.0
    }

    const fn range(self) -> Range<u32> {
        if self.0 == 0 {
            0..u32::MAX
        } else {
            (self.0 >> 16) * SECTOR..(self.0 & 0xFFFF) * SECTOR
        }
    }

    /// Whether `length` bytes from `address` may be changed.
    pub(crate) fn allows(self, address: u32, length: u32) -> bool {
        let Range { start, end } = self.range();
        address >= start && address.checked_add(length).is_some_and(|last| last <= end)
    }

    /// `window`, if it is made of whole sectors and lies within this one. A
    /// window only ever gets smaller.
    pub(crate) fn narrowed(self, window: Range<u32>) -> Option<Self> {
        let is_whole = window.start.is_multiple_of(SECTOR) && window.end.is_multiple_of(SECTOR);
        let fits = window.start < window.end
            && window.end / SECTOR <= 0xFFFF
            && self.allows(window.start, window.end - window.start);
        (is_whole && fits).then_some(Self(
            ((window.start / SECTOR) << 16) | (window.end / SECTOR),
        ))
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec;
    use std::vec::Vec;

    use super::*;

    const ZBIT: [u8; 3] = [0x5E, 0x32, 0x14];
    const GIGADEVICE: [u8; 3] = [0xC8, 0x60, 0x14];
    /// The journals of a plug, between its image and the factory data.
    const JOURNALS: Range<u32> = 0x6_4000..0x7_6000;
    /// What a firmware may leave: open for its own writes, and everything.
    const LEFT_LOCKED: [u8; 2] = [0x18, 0x1C];

    struct Fake {
        jedec: [u8; 3],
        status: u8,
        /// Bits that a write changes.
        takes: u8,
        supply: bool,
        writes: Vec<u8>,
    }

    impl Fake {
        fn new(jedec: [u8; 3], status: u8, takes: u8) -> Self {
            Self {
                jedec,
                status,
                takes,
                supply: true,
                writes: vec![],
            }
        }

        fn run(&mut self) -> Result<FlashLock, &'static str> {
            make_writable(self, JOURNALS, true)
        }
    }

    impl StatusRegister for Fake {
        type Error = &'static str;

        fn jedec(&mut self) -> Result<[u8; 3], Self::Error> {
            Ok(self.jedec)
        }

        fn status(&mut self) -> Result<u8, Self::Error> {
            Ok(self.status)
        }

        fn check_supply(&mut self) -> Result<(), Self::Error> {
            if self.supply { Ok(()) } else { Err("supply") }
        }

        fn write_status(&mut self, value: u8) -> Result<(), Self::Error> {
            assert!(self.supply);
            self.writes.push(value);
            self.status = self.status & !self.takes | value & self.takes;
            Ok(())
        }
    }

    /// The tables of the data sheets, copied here a second time.
    #[test]
    fn the_locked_range_is_the_one_in_the_data_sheets() {
        let lower = [
            (0x00, 0x00_0000),
            (0x04, 0x0F_E000),
            (0x08, 0x0F_C000),
            (0x0C, 0x0F_8000),
            (0x10, 0x0F_0000),
            (0x14, 0x0E_0000),
            (0x18, 0x0C_0000),
            (0x1C, 0x10_0000),
        ];
        for (bits, end) in lower {
            for jedec in [ZBIT, GIGADEVICE] {
                assert_eq!(Chip::of(jedec).unwrap().locked(bits), 0..end);
            }
            let turned = Chip::of(GIGADEVICE).unwrap().locked(bits | COMPLEMENT);
            assert_eq!(turned, end..0x10_0000);
            // Not a lock bit on the other one.
            let zbit = Chip::of(ZBIT).unwrap();
            assert_eq!(zbit.locked(bits | COMPLEMENT), 0..end);
        }
    }

    #[test]
    fn a_register_that_fits_is_never_written() {
        for (jedec, status) in [(ZBIT, 0x00), (GIGADEVICE, 0x00), (GIGADEVICE, 0x38)] {
            for extra in [0x00, 0x40, 0x80, 0xC0, 0x03] {
                let mut chip = Fake::new(jedec, status | extra, 0xFF);
                assert_eq!(chip.run(), Ok(FlashLock::Fits));
                assert!(chip.writes.is_empty());
            }
        }
    }

    #[test]
    fn the_factory_data_stays_locked_where_the_chip_can_do_it() {
        for left in LEFT_LOCKED {
            let mut chip = Fake::new(GIGADEVICE, left, 0x3C);
            assert_eq!(chip.run(), Ok(FlashLock::Opened));
            assert_eq!(chip.writes, [0x38]);
            assert_eq!(
                Chip::of(GIGADEVICE).unwrap().locked(0x38),
                0xC_0000..0x10_0000
            );
            // And that is the end of it.
            assert_eq!(chip.run(), Ok(FlashLock::Fits));
            assert_eq!(chip.writes.len(), 1);
        }
    }

    #[test]
    fn a_chip_without_the_complement_bit_is_opened_with_the_second_write() {
        for left in LEFT_LOCKED {
            let mut chip = Fake::new(GIGADEVICE, left, 0x1C);
            assert_eq!(chip.run(), Ok(FlashLock::Opened));
            assert_eq!(chip.writes, [0x38, 0x00]);
            assert_eq!(chip.run(), Ok(FlashLock::Fits));
            assert_eq!(chip.writes.len(), 2);
        }
        for left in LEFT_LOCKED {
            let mut chip = Fake::new(ZBIT, left, 0x1C);
            assert_eq!(chip.run(), Ok(FlashLock::Opened));
            assert_eq!(chip.writes, [0x00]);
        }
    }

    /// Bit 6 can be set once and for all, bit 7 hands over to a pin. A write
    /// repeats what is there. Zbit's bit 5 is not ours either.
    #[test]
    fn the_other_bits_keep_their_value() {
        for (jedec, extra) in [(ZBIT, 0x40), (ZBIT, 0x20), (ZBIT, 0x60), (GIGADEVICE, 0x40)] {
            for busy in [0x00, 0x03] {
                let mut chip = Fake::new(jedec, 0x1C | extra | busy, 0xFC);
                assert_eq!(chip.run(), Ok(FlashLock::Opened));
                let ours = Chip::of(jedec).unwrap().lock_bits();
                for value in &chip.writes {
                    assert_eq!(value & !ours, extra, "{value:#04x}");
                }
            }
        }
        for status in 0..=0xFF {
            for jedec in [ZBIT, GIGADEVICE] {
                let mut chip = Fake::new(jedec, status, 0xFF);
                let _ = chip.run();
                assert!(
                    chip.writes
                        .iter()
                        .all(|value| value & 0xC0 == status & 0xC0)
                );
                assert_eq!(chip.status & 0xC0, status & 0xC0);
            }
        }
    }

    #[test]
    fn a_refusal_ends_the_attempt() {
        for (jedec, most) in [(ZBIT, 1), (GIGADEVICE, 2)] {
            let mut chip = Fake::new(jedec, 0x1C, 0);
            assert_eq!(chip.run(), Ok(FlashLock::Refused));
            assert_eq!(chip.writes.len(), most);
        }
        // Not even an attempt if the pin has a say.
        for jedec in [ZBIT, GIGADEVICE] {
            let mut chip = Fake::new(jedec, 0x9C, 0xFF);
            assert_eq!(chip.run(), Ok(FlashLock::Refused));
            assert!(chip.writes.is_empty());
        }
    }

    #[test]
    fn nothing_is_written_without_permission_or_supply_or_to_a_stranger() {
        let mut chip = Fake::new(GIGADEVICE, 0x1C, 0xFF);
        assert_eq!(
            make_writable(&mut chip, JOURNALS, false),
            Ok(FlashLock::Locked)
        );
        chip.supply = false;
        assert_eq!(chip.run(), Err("supply"));
        assert!(chip.writes.is_empty());
        // The GD25Q80E has its lock bits elsewhere.
        for jedec in [[0xC8, 0x40, 0x14], [0x5E, 0x32, 0x13], [0xFF; 3], [0; 3]] {
            for status in [0x00, 0x1C] {
                let mut chip = Fake::new(jedec, status, 0xFF);
                assert_eq!(chip.run(), Ok(FlashLock::UnknownChip(jedec)));
                assert!(chip.writes.is_empty());
            }
        }
    }

    /// A range that reaches into the upper 256 KiB cannot keep them locked.
    #[test]
    fn a_high_range_opens_everything() {
        let mut chip = Fake::new(GIGADEVICE, 0x1C, 0x3C);
        let marker = 0xF_7000..0xF_8000;
        assert_eq!(
            make_writable(&mut chip, marker, true),
            Ok(FlashLock::Opened)
        );
        assert_eq!(chip.writes, [0x00]);
    }

    #[test]
    fn only_the_window_can_be_changed() {
        let open = WriteWindow::from_word(0);
        assert!(open.allows(0, 4096) && open.allows(0xF_F000, 4096));

        let plug = open.narrowed(JOURNALS).unwrap();
        let plug = WriteWindow::from_word(plug.word());
        for (address, length, allowed) in [
            // A bootloader, an image, the last byte before the window.
            (0x0_0000, 1, false),
            (0x0_7FFF, 1, false),
            (0x0_8000, 4096, false),
            (0x6_3FFF, 1, false),
            (0x6_3FFF, 2, false),
            (0x6_4000, 1, true),
            (0x6_4000, 0x1_2000, true),
            (0x6_4000, 0x1_2001, false),
            (0x7_5FFF, 1, true),
            (0x7_5FFF, 2, false),
            // Configuration and factory data.
            (0xD_8000, 1, false),
            (0xF_8000, 4096, false),
            (0xF_F000, 8, false),
            (u32::MAX, 1, false),
            (0x6_4000, u32::MAX, false),
        ] {
            assert_eq!(
                plug.allows(address, length),
                allowed,
                "{address:#x} {length:#x}"
            );
        }
    }

    /// The driver itself runs on the chip only. What it must keep: one function
    /// changes the array, and it asks the window first.
    #[test]
    fn the_driver_has_one_way_to_change_the_array() {
        let driver = include_str!("flash.rs");
        assert_eq!(
            driver.matches("write_command(").count(),
            2,
            "definition and one call"
        );
        let change = driver.split_once("unsafe fn change(").unwrap().1;
        let body = change.split_once("\n}\n").unwrap().0;
        let window = body.find("ensure_in_window(address, length)?;").unwrap();
        assert!(window < body.find("write_command(command, address, data)").unwrap());
        // And one function that writes the lock bits.
        assert_eq!(driver.matches("write_status_inner(").count(), 2);
        assert_eq!(
            driver.matches("send_command(FLASH_WRITE_ENABLE)").count(),
            2
        );
    }

    #[test]
    fn a_window_only_gets_smaller() {
        let plug = WriteWindow::from_word(0).narrowed(JOURNALS).unwrap();
        for wider in [0..0x10_0000, 0x6_3000..0x7_6000, 0x6_4000..0x7_7000] {
            assert_eq!(plug.narrowed(wider), None);
        }
        assert!(plug.narrowed(0x7_0000..0x7_2000).is_some());
        let open = WriteWindow::from_word(0);
        for odd in [
            0x100..0x2000,
            0x1000..0x2001,
            0x2000..0x2000,
            0x1000..0x1000_0000,
        ] {
            assert_eq!(open.narrowed(odd.clone()), None, "{odd:x?}");
        }
        // The first sector alone is not mistaken for "no window".
        let first = open.narrowed(0..0x1000).unwrap();
        assert!(first.allows(0, 4096) && !first.allows(0x1000, 1));
    }
}

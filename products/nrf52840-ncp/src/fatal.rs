//! Fatal-fault policy: record the cause, controlled reset.
//!
//! A panic or a HardFault records its [`Fatal`] cause in a three-word
//! record in `.uninit` RAM and resets the chip (`SYSRESETREQ`). SRAM keeps
//! its contents across a software reset, so the next boot takes the record
//! ([`take_previous`]): the NCP reports `EVT_NCP_READY.reset_reason` 6
//! (fatal) instead of 2 (software, which stays the answer to a host
//! `SYS_RESET`), and logs the cause.
//!
//! The record carries a magic and the complement of its code, so a
//! power-on (random SRAM) or a resident bootloader that used the same RAM
//! decodes as "no record": the fault is then reported as a plain software
//! reset, never invented.

/// A fault after which the image resets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fatal {
    /// The panic handler ran.
    Panic,
    /// The HardFault handler ran.
    HardFault,
}

/// Record magic ("ZRFT").
pub const MAGIC: u32 = u32::from_le_bytes(*b"ZRFT");

impl Fatal {
    pub const ALL: [Self; 2] = [Self::Panic, Self::HardFault];

    pub const fn code(self) -> u32 {
        match self {
            Self::Panic => 0x81,
            Self::HardFault => 0x82,
        }
    }

    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            0x81 => Some(Self::Panic),
            0x82 => Some(Self::HardFault),
            _ => None,
        }
    }
}

/// The retained record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct Record {
    pub magic: u32,
    pub code: u32,
    pub check: u32,
}

impl Record {
    pub const fn new(fatal: Fatal) -> Self {
        Self {
            magic: MAGIC,
            code: fatal.code(),
            check: !fatal.code(),
        }
    }

    /// The fault this record holds, if it is a valid one.
    pub const fn decode(&self) -> Option<Fatal> {
        if self.magic != MAGIC || self.check != !self.code {
            return None;
        }
        Fatal::from_code(self.code)
    }
}

#[cfg(target_os = "none")]
mod target {
    use super::*;
    use core::mem::MaybeUninit;

    #[unsafe(link_section = ".uninit.zrhp_fatal")]
    static mut RECORD: MaybeUninit<Record> = MaybeUninit::uninit();

    /// Take the record of the previous boot and clear it. Call once, early.
    pub fn take_previous() -> Option<Fatal> {
        // SAFETY: called once from `main` before any other user; the record
        // lives in `.uninit` (never initialised by start-up), any bit
        // pattern is a valid `Record` of three words.
        unsafe {
            let slot = &raw mut RECORD;
            let record = core::ptr::read_volatile(slot.cast::<Record>());
            core::ptr::write_volatile(
                slot.cast::<Record>(),
                Record {
                    magic: 0,
                    code: 0,
                    check: 0,
                },
            );
            record.decode()
        }
    }

    /// Record `fatal` and reset the chip. Usable from the panic and
    /// HardFault handlers: it masks interrupts, writes three SRAM words and
    /// requests `SYSRESETREQ`, nothing else.
    #[inline(never)]
    pub fn reset(fatal: Fatal) -> ! {
        cortex_m::interrupt::disable();
        // SAFETY: interrupts are masked; nothing else writes the record.
        unsafe {
            core::ptr::write_volatile((&raw mut RECORD).cast::<Record>(), Record::new(fatal));
        }
        cortex_m::asm::dsb();
        cortex_m::peripheral::SCB::sys_reset()
    }
}

#[cfg(target_os = "none")]
pub use target::{reset, take_previous};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn records_round_trip_and_garbage_decodes_as_none() {
        for fatal in Fatal::ALL {
            assert_eq!(Record::new(fatal).decode(), Some(fatal));
        }
        let mut record = Record::new(Fatal::Panic);
        record.check ^= 1;
        assert_eq!(record.decode(), None);
        assert_eq!(
            Record {
                magic: MAGIC,
                code: 0x80,
                check: !0x80
            }
            .decode(),
            None
        );
        assert_eq!(
            Record {
                magic: 0,
                code: 0,
                check: 0
            }
            .decode(),
            None
        );
    }
}

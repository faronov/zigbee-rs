//! Bounded NVMC windows for the NV journals, with partial page erase.
//!
//! A full NVMC page erase stalls every flash fetch for about 85 ms: no
//! interrupt runs meanwhile, so the radio cannot send an Imm-Ack and the
//! host UART's DMA ring cannot be re-armed. The windows erase a page in
//! [`PARTIAL_ERASE_MS`] slices (`ERASEPAGEPARTIAL`, nRF52840 PS 4.3.9.10):
//! between slices pending interrupts run, so the CPU never stalls longer
//! than one slice. A page counts as erased when the slices add up to
//! `t_ERASEPAGE` and it reads back blank; the watchdog is fed between
//! pages (`crate::system::feed_watchdog`).
//!
//! Word programs (`CONFIG.WEN`, 41 µs each, PS `t_WRITE`) stall only for
//! the word, so interrupts run between words.
//!
//! [`NvWindow`] rebases every access to `START` and rejects anything that
//! would leave `SIZE`. The windows are minted only by `crate::stores`, which
//! consumes the [`Flash`] handle first.

use core::marker::PhantomData;

use embassy_nrf::peripherals::NVMC;
use embedded_storage::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};

use crate::layout::PAGE_SIZE;

const NVMC_BASE: usize = 0x4001_E000;
const NVMC_READY: usize = NVMC_BASE + 0x400;
const NVMC_CONFIG: usize = NVMC_BASE + 0x504;
const NVMC_ERASEPAGEPARTIAL: usize = NVMC_BASE + 0x518;
const NVMC_ERASEPAGEPARTIALCFG: usize = NVMC_BASE + 0x51C;

const CONFIG_REN: u32 = 0;
const CONFIG_WEN: u32 = 1;
const CONFIG_EEN: u32 = 2;

/// Length of one partial-erase slice (the CPU stall bound while a journal
/// page is erased).
pub const PARTIAL_ERASE_MS: u32 = 2;
/// `t_ERASEPAGE` (nRF52840 PS, NVMC electrical specification: 85 ms) with
/// one slice of margin.
const ERASE_SLICES: u32 = 85 / PARTIAL_ERASE_MS + 1;
/// Extra slices granted to a page that does not read back blank yet,
/// before the erase fails.
const EXTRA_SLICES: u32 = 20;
/// Bound of a READY wait (one word program or one slice), in polls.
const READY_SPINS: u32 = 2_000_000;

/// Flash error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlashError {
    OutOfBounds,
    Unaligned,
    /// The NVMC never became ready, or a page did not erase.
    Hardware,
}

impl NorFlashError for FlashError {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Self::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Self::Unaligned => NorFlashErrorKind::NotAligned,
            Self::Hardware => NorFlashErrorKind::Other,
        }
    }
}

/// Exclusive ownership of the NVMC (the journals' only writer).
pub struct Flash {
    _nvmc: NVMC,
}

impl Flash {
    pub fn new(nvmc: NVMC) -> Self {
        Self { _nvmc: nvmc }
    }
}

fn reg_write(address: usize, value: u32) {
    // SAFETY: fixed NVMC registers; the single `Flash` owner (consumed by
    // `crate::stores::open`) is the only user, from the main task.
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}

fn ready() -> Result<(), FlashError> {
    for _ in 0..READY_SPINS {
        // SAFETY: read-only NVMC READY register.
        if unsafe { core::ptr::read_volatile(NVMC_READY as *const u32) } & 1 != 0 {
            return Ok(());
        }
    }
    Err(FlashError::Hardware)
}

/// Run `f` with `CONFIG = mode`, restoring read-only mode afterwards.
fn with_config<T>(mode: u32, f: impl FnOnce() -> Result<T, FlashError>) -> Result<T, FlashError> {
    ready()?;
    reg_write(NVMC_CONFIG, mode);
    let result = f();
    let idle = ready();
    reg_write(NVMC_CONFIG, CONFIG_REN);
    result.and_then(|value| idle.map(|()| value))
}

fn page_blank(address: u32) -> bool {
    let words = address as *const u32;
    // SAFETY: `address` is a page inside main flash (checked by the caller);
    // flash is memory mapped and readable.
    (0..PAGE_SIZE / 4).all(|i| unsafe { core::ptr::read_volatile(words.add(i)) } == u32::MAX)
}

/// Erase one page in [`PARTIAL_ERASE_MS`] slices.
fn erase_page(address: u32) -> Result<(), FlashError> {
    crate::system::feed_watchdog();
    if page_blank(address) {
        return Ok(());
    }
    with_config(CONFIG_EEN, || {
        reg_write(NVMC_ERASEPAGEPARTIALCFG, PARTIAL_ERASE_MS);
        for _ in 0..ERASE_SLICES {
            reg_write(NVMC_ERASEPAGEPARTIAL, address);
            ready()?;
        }
        Ok(())
    })?;
    let mut extra = 0;
    while !page_blank(address) {
        if extra == EXTRA_SLICES {
            return Err(FlashError::Hardware);
        }
        with_config(CONFIG_EEN, || {
            reg_write(NVMC_ERASEPAGEPARTIALCFG, PARTIAL_ERASE_MS);
            reg_write(NVMC_ERASEPAGEPARTIAL, address);
            ready()
        })?;
        extra += 1;
    }
    Ok(())
}

fn program(address: u32, bytes: &[u8]) -> Result<(), FlashError> {
    with_config(CONFIG_WEN, || {
        for (index, word) in bytes.chunks_exact(4).enumerate() {
            let value = u32::from_le_bytes([word[0], word[1], word[2], word[3]]);
            if value == u32::MAX {
                continue;
            }
            let target = (address as usize + 4 * index) as *mut u32;
            // SAFETY: a word-aligned address inside the caller's window,
            // with the NVMC in write mode.
            unsafe { core::ptr::write_volatile(target, value) };
            ready()?;
        }
        Ok(())
    })
}

/// A journal window `START..START + SIZE` of main flash.
pub struct NvWindow<const START: u32, const SIZE: usize> {
    _not_sync: PhantomData<*mut ()>,
}

impl<const START: u32, const SIZE: usize> NvWindow<START, SIZE> {
    const ALIGNED: () =
        assert!((START as usize).is_multiple_of(PAGE_SIZE) && SIZE.is_multiple_of(PAGE_SIZE));

    /// Mint a window.
    ///
    /// # Safety
    ///
    /// The window must be disjoint from every other flash user (the
    /// application, the kept bootloader regions, the other journals), and
    /// all windows must be driven from one execution context.
    pub(crate) unsafe fn new_unchecked() -> Self {
        let () = Self::ALIGNED;
        Self {
            _not_sync: PhantomData,
        }
    }

    fn bounds(offset: u32, length: usize) -> Result<u32, FlashError> {
        (offset as usize)
            .checked_add(length)
            .filter(|end| *end <= SIZE)
            .ok_or(FlashError::OutOfBounds)?;
        Ok(START + offset)
    }
}

impl<const START: u32, const SIZE: usize> ErrorType for NvWindow<START, SIZE> {
    type Error = FlashError;
}

impl<const START: u32, const SIZE: usize> ReadNorFlash for NvWindow<START, SIZE> {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        let address = Self::bounds(offset, bytes.len())?;
        for (index, byte) in bytes.iter_mut().enumerate() {
            // SAFETY: inside this window of memory-mapped flash.
            *byte = unsafe { core::ptr::read_volatile((address as usize + index) as *const u8) };
        }
        Ok(())
    }

    fn capacity(&self) -> usize {
        SIZE
    }
}

impl<const START: u32, const SIZE: usize> NorFlash for NvWindow<START, SIZE> {
    const WRITE_SIZE: usize = 4;
    const ERASE_SIZE: usize = PAGE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        if from > to {
            return Err(FlashError::OutOfBounds);
        }
        let start = Self::bounds(from, (to - from) as usize)?;
        if !(from as usize).is_multiple_of(PAGE_SIZE) || !(to as usize).is_multiple_of(PAGE_SIZE) {
            return Err(FlashError::Unaligned);
        }
        let mut page = start;
        while page < START + to {
            erase_page(page)?;
            page += PAGE_SIZE as u32;
        }
        Ok(())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        let address = Self::bounds(offset, bytes.len())?;
        if !offset.is_multiple_of(4) || !bytes.len().is_multiple_of(4) {
            return Err(FlashError::Unaligned);
        }
        program(address, bytes)
    }
}

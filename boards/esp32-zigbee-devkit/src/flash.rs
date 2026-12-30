//! Raw physical NOR flash access for the ESP32-C6/H2/C5/S31 Zigbee devkits.
//!
//! Wraps `esp_storage::FlashStorage`, the ROM SPI flash driver for the
//! module's flash (4 MiB on the C6/H2/C5 devkits, 16 MiB on the
//! ESP32-S31-WROOM-3). [`RawFlash`] is unbounded, partition-unaware
//! whole-chip access — the same role `efr32mg1-hal`'s `Efr32mg1Flash` plays
//! for the EFR32MG1 product. Partition layout, NV placement, and OTA slot
//! policy belong to the product crate that selects this board, not here.

#![cfg(target_os = "none")]

use embedded_storage::nor_flash::{ErrorType, MultiwriteNorFlash, NorFlash, ReadNorFlash};
use esp_storage::FlashStorage;

/// Total flash size fitted on the selected devkit.
#[cfg(not(feature = "esp32s31"))]
pub const FLASH_SIZE: u32 = 0x0040_0000;
/// Total flash size fitted on the ESP32-S31-Function-CoreBoard-1 (16 MiB
/// ESP32-S31-WROOM-3). The product may use less of it (its partition table).
#[cfg(feature = "esp32s31")]
pub const FLASH_SIZE: u32 = 0x0100_0000;
/// Flash sector (erase) size.
pub const SECTOR_SIZE: u32 = 4096;
/// Flash word (program) size.
pub const WORD_SIZE: u32 = 4;

/// Whole-chip raw flash access. No partition, NV, or OTA policy: callers pass
/// absolute chip addresses and get back exactly what the ROM SPI flash
/// routines return.
/// esp-storage 0.7 (C6/H2), 0.9 (C5) or 0.10 (S31); 0.9 and 0.10 borrow the
/// FLASH token.
#[cfg(not(any(feature = "esp32c5", feature = "esp32s31")))]
type Storage = FlashStorage;
#[cfg(any(feature = "esp32c5", feature = "esp32s31"))]
type Storage = FlashStorage<'static>;

#[cfg(not(feature = "esp32s31"))]
pub struct RawFlash {
    flash: Storage,
}

/// ESP32-S31: every view shares one esp-storage instance ([`shared`]).
///
/// The S31 is dual-core. esp-hal parks and gates the second core at start-up
/// and these images never start it, so esp-storage's default multi-core
/// strategy (`Error`: refuse a write or erase while the other core runs) is
/// kept.
#[cfg(feature = "esp32s31")]
pub struct RawFlash {
    _shared: (),
}

/// The one esp-storage 0.10 instance of the ESP32-S31 images.
///
/// esp-storage 0.10 sizes each `FlashStorage` with a hardware RDID command
/// on SPI1 when it is constructed, and documents that `new` may be called
/// only once. On the S31 that RDID is only valid before the application's
/// first ROM flash operation: on hardware it read `0x184046` (16 MiB) at
/// start-up, but after the persistence migration's reads it returned
/// unrelated bytes, the capacity became 0 and every access failed with
/// `OutOfBounds`.
///
/// So the instance is built once, at the first [`RawFlash::new`] (before
/// any flash access through this crate), its capacity is checked against
/// [`FLASH_SIZE`], and all views use it in turn. A view that finds it in
/// use (a nested call, or an interrupt during a flash operation) gets
/// [`BUSY`] instead of a second, racing instance. The other images keep
/// their per-view instances.
///
/// **Only NOR semantics are reachable.** esp-storage 0.10 also has inherent
/// `read`/`write` methods, and its `write` erases and rewrites each whole
/// 4 KiB sector. Method resolution prefers inherent methods over the
/// `embedded-storage` trait methods, so `flash.write(..)` on a
/// `FlashStorage` silently means that sector rewrite. Under a security
/// journal append, a rewrite would break the journal's power-loss
/// guarantee: an interrupted erase loses every record in the sector,
/// including the frame-counter reservations. So the instance never leaves
/// this module: [`with`] is private, and the only public operations are
/// [`read`], [`write`] and [`erase`], which call `read_nor`, `write_nor`
/// and `erase` by name. Do not add a public accessor to the instance.
#[cfg(feature = "esp32s31")]
mod shared {
    use core::cell::UnsafeCell;
    use core::sync::atomic::{AtomicU8, Ordering};

    use esp_storage::{FlashStorage, FlashStorageError};

    /// The shared instance is in use by another view.
    pub const BUSY: FlashStorageError = FlashStorageError::Other(-0x5331_0001);
    /// The detected flash size is not the fitted [`super::FLASH_SIZE`]; no
    /// access is made.
    pub const WRONG_CAPACITY: FlashStorageError = FlashStorageError::Other(-0x5331_0002);

    const UNINIT: u8 = 0;
    const IDLE: u8 = 1;
    const IN_USE: u8 = 2;
    const FAILED: u8 = 3;

    static STATE: AtomicU8 = AtomicU8::new(UNINIT);

    struct Slot(UnsafeCell<Option<FlashStorage<'static>>>);

    // SAFETY: the slot is written once (UNINIT -> IN_USE) and then accessed
    // only by the holder of `IN_USE`, which `STATE` hands out to one caller
    // at a time.
    unsafe impl Sync for Slot {}

    static SLOT: Slot = Slot(UnsafeCell::new(None));

    /// Build the instance if nobody has yet.
    pub fn init() {
        if STATE
            .compare_exchange(UNINIT, IN_USE, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return;
        }
        // SAFETY: nothing else in these images owns FLASH; this is the only
        // place that constructs the S31 esp-storage instance.
        let token = unsafe { esp_hal::peripherals::FLASH::steal() };
        // The one S31 esp-storage instance (tools/clippy-esp32s31 disallows
        // `FlashStorage::new` everywhere else).
        #[allow(clippy::disallowed_methods)]
        let storage = FlashStorage::new(token);
        if storage.capacity() != super::FLASH_SIZE as usize {
            STATE.store(FAILED, Ordering::Release);
            return;
        }
        // SAFETY: this caller holds IN_USE.
        unsafe { *SLOT.0.get() = Some(storage) };
        STATE.store(IDLE, Ordering::Release);
    }

    /// Whether the start-up RDID found the fitted [`super::FLASH_SIZE`]
    /// (builds the instance if nobody has yet).
    pub fn capacity_verified() -> bool {
        init();
        !matches!(STATE.load(Ordering::Acquire), FAILED | UNINIT)
    }

    /// NOR read (`read_nor`): no sector buffer, no erase.
    pub fn read(offset: u32, bytes: &mut [u8]) -> Result<(), FlashStorageError> {
        with(|flash| flash.read_nor(offset, bytes))
    }

    /// NOR program (`write_nor`): bits only go from 1 to 0, nothing else in
    /// the sector changes. Never esp-storage's inherent `write`.
    pub fn write(offset: u32, bytes: &[u8]) -> Result<(), FlashStorageError> {
        with(|flash| flash.write_nor(offset, bytes))
    }

    /// Sector erase of `from..to`, as `NorFlash::erase`.
    pub fn erase(from: u32, to: u32) -> Result<(), FlashStorageError> {
        with(|flash| flash.erase(from, to))
    }

    /// Run `operation` on the shared instance. Private: see the module
    /// documentation.
    fn with<R>(
        operation: impl FnOnce(&mut FlashStorage<'static>) -> Result<R, FlashStorageError>,
    ) -> Result<R, FlashStorageError> {
        init();
        match STATE.compare_exchange(IDLE, IN_USE, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => {}
            Err(FAILED) => return Err(WRONG_CAPACITY),
            Err(_) => return Err(BUSY),
        }
        // SAFETY: this caller holds IN_USE; `init` stored the instance
        // before publishing IDLE.
        let result = match unsafe { (*SLOT.0.get()).as_mut() } {
            Some(storage) => operation(storage),
            None => Err(WRONG_CAPACITY),
        };
        STATE.store(IDLE, Ordering::Release);
        result
    }
}

/// ESP32-S31: the fitted flash size, as esp-storage's start-up RDID found
/// it ([`shared`]): `Some(FLASH_SIZE)` when it matched, `None` when it did
/// not (every access then fails with `WRONG_CAPACITY`). Builds the shared
/// instance if nobody has yet. Products use it instead of issuing their own
/// RDID: on the S31 an RDID after the first ROM flash operation is not
/// reliable.
#[cfg(feature = "esp32s31")]
pub fn fitted_size() -> Option<u32> {
    shared::capacity_verified().then_some(FLASH_SIZE)
}

impl RawFlash {
    #[cfg(not(any(feature = "esp32c5", feature = "esp32s31")))]
    pub fn new() -> Self {
        Self {
            flash: FlashStorage::new(),
        }
    }

    /// esp-storage 0.9 (the ESP32-C5 release train) takes the FLASH
    /// peripheral token; 0.7 took none. The product opens several
    /// `RawFlash` views (journal, OTA writer, otadata) exactly as it did with
    /// 0.7, so the token is conjured per view: every operation is a blocking
    /// ROM SPI-flash call inside esp-storage's critical section, and the
    /// views are never used concurrently (single-core, no flash access from
    /// interrupts).
    #[cfg(feature = "esp32c5")]
    pub fn new() -> Self {
        // SAFETY: see above; the token carries no state, and nothing else
        // in these images owns FLASH.
        let token = unsafe { esp_hal::peripherals::FLASH::steal() };
        Self {
            flash: FlashStorage::new(token),
        }
    }

    /// Builds the shared esp-storage instance on the first call ([`shared`]).
    #[cfg(feature = "esp32s31")]
    pub fn new() -> Self {
        shared::init();
        Self { _shared: () }
    }
}

impl Default for RawFlash {
    fn default() -> Self {
        Self::new()
    }
}

// esp-storage 0.10 (ESP32-S31) implements these traits only with its
// opt-in `embedded-storage` feature, which 0.7/0.9 do not have: the S31 image
// enables it (with `esp32s31`), and the impls forward to its NOR methods
// (`read_nor`, `write_nor`, `erase`) with the same sizes and errors.
impl ErrorType for RawFlash {
    type Error = <Storage as ErrorType>::Error;
}

impl ReadNorFlash for RawFlash {
    const READ_SIZE: usize = Storage::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        #[cfg(feature = "esp32s31")]
        return shared::read(offset, bytes);
        #[cfg(not(feature = "esp32s31"))]
        self.flash.read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        FLASH_SIZE as usize
    }
}

impl NorFlash for RawFlash {
    const WRITE_SIZE: usize = Storage::WRITE_SIZE;
    const ERASE_SIZE: usize = Storage::ERASE_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        #[cfg(feature = "esp32s31")]
        return shared::erase(from, to);
        #[cfg(not(feature = "esp32s31"))]
        self.flash.erase(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        #[cfg(feature = "esp32s31")]
        return shared::write(offset, bytes);
        #[cfg(not(feature = "esp32s31"))]
        self.flash.write(offset, bytes)
    }
}

/// As esp-storage: the ROM routines program a word again without an erase.
impl MultiwriteNorFlash for RawFlash {}

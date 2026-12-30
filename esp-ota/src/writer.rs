//! [`FirmwareWriter`] implementation that stages a Zigbee OTA payload into the
//! inactive ESP-IDF application slot.
//!
//! # How an upgrade runs
//!
//! 1. Live MMU evidence identifies the executing application's slot. The other
//!    slot becomes the staging target. `otadata` is only a boot preference:
//!    the bootloader can fall back without rewriting it. Missing evidence is
//!    an explicit error, even when metadata is erased.
//! 2. [`FirmwareWriter::erase_slot`] is bookkeeping only. Erasing 1.9 MiB up
//!    front would hold a critical section for many seconds — `esp-storage`
//!    masks interrupts around every ROM flash call — and the radio would miss
//!    every parent poll in the meantime. Instead each 4 KiB sector is erased
//!    lazily, immediately before the first byte lands in it, which spreads the
//!    erase cost across the download at ~1 sector per 4 KiB of payload.
//! 3. Zigbee may deliver ragged blocks, but ESP flash programs 4-byte words.
//!    Sub-word tails are buffered in
//!    RAM until the next block completes the word; the final partial word is
//!    padded with `0xFF` — the erased value — so no byte of the image is ever
//!    altered and the padding lives past the end of the image.
//! 4. [`FirmwareWriter::verify`] re-reads and validates the complete ESP image
//!    structure, chip compatibility, XOR checksum and appended SHA-256.
//!    This is integrity checking, NOT secure-boot authentication. A refused
//!    image, and any transfer dropped through [`FirmwareWriter::abort`], has
//!    the slot's first sector erased so its ESP image magic is gone and the
//!    bootloader cannot fall back into it. A transfer the OTA runtime merely
//!    suspends (server abort, silence) keeps its staged data.
//! 5. [`FirmwareWriter::activate`] writes one 32-byte `ESP_OTA_IMG_NEW`
//!    `otadata` entry into the sector that does not hold the active entry and
//!    resets the chip. A power failure leaves the previous entry intact and
//!    never erases the executing firmware. An old preference may already refer
//!    to a failed image; it is not proof of which fallback the bootloader will
//!    try on the next reset.
//! 6. The new image runs under pending verification: [`check_boot`] runs once
//!    per boot, before the Zigbee stack, and [`confirm_boot`] marks the image
//!    `VALID` once it has proven network operation. A second boot without
//!    confirmation, or [`roll_back`] after the product's confirmation
//!    deadline, reselects the previous slot. See [`crate::otadata`] for the
//!    flash-level protocol. When an image counts as proven is the product's
//!    decision (`zigbee_runtime::image_trial`).
//!    No new image is staged while the running image is unconfirmed, because
//!    that would overwrite the rollback target.

use zigbee_runtime::firmware_writer::{FirmwareError, FirmwareWriter};

use crate::esp_image::{DIGEST_SIZE, ImageCompatibility, ImageReadError, verify_image};
use crate::layout::{
    OTA_SLOT_COUNT, OtaLayout, PARTITION_COUNT, PARTITION_ENTRY_SIZE, PARTITION_TABLE_OFFSET,
    PARTITION_TABLE_SIZE, SECTOR_SIZE, WORD_SIZE,
};
use crate::otadata::{
    Activation, BOOT_MARK, BOOT_MARK_OFFSET, BootAction, ENTRY_SIZE, OtaData, OtaDataError,
    OtaSelectEntry, SECTOR_COUNT,
};

pub use crate::running_image::RunningImageError;

/// Initialization failures are distinguishable before any erase/write occurs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaInitError {
    Flash(FirmwareError),
    RunningImage(RunningImageError),
    /// No public key was given ([`crate::signed_writer`]): every update
    /// would be refused after its download.
    NoTrustedKey,
}

impl From<FirmwareError> for OtaInitError {
    fn from(error: FirmwareError) -> Self {
        Self::Flash(error)
    }
}

impl From<RunningImageError> for OtaInitError {
    fn from(error: RunningImageError) -> Self {
        Self::RunningImage(error)
    }
}

/// Raw flash access needed to stage an image.
///
/// Deliberately narrower than `embedded-storage`: addresses are absolute flash
/// offsets, writes are word aligned and erases are whole sectors, which is what
/// both the ROM routines and the host mock implement.
pub trait OtaFlash {
    /// The product's flash layout. Implementations refuse a write or an
    /// erase outside [`OtaLayout::is_writable`].
    fn layout(&self) -> &'static OtaLayout;

    /// Actual executing-image evidence (e.g. live MMU translation), never an
    /// otadata preference, image-version comparison, or an assumed slot zero.
    /// The default deliberately disables OTA on backends without evidence.
    fn running_slot(&mut self) -> Result<u8, RunningImageError> {
        Err(RunningImageError::Unavailable)
    }

    /// Read actual silicon/eFuse revisions for image compatibility checks.
    fn image_compatibility(&mut self) -> Result<ImageCompatibility, FirmwareError> {
        Err(FirmwareError::HardwareError)
    }

    /// Read `buffer.len()` bytes starting at `address`.
    fn read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), FirmwareError>;

    /// Program `data` at `address`. Both must be [`WORD_SIZE`] aligned.
    ///
    /// A word can be programmed again without an erase, to clear more of its
    /// bits: [`check_boot`] marks the first boot of a new image that way.
    fn write(&mut self, address: u32, data: &[u8]) -> Result<(), FirmwareError>;

    /// Erase the 4 KiB sector starting at `address`.
    fn erase_sector(&mut self, address: u32) -> Result<(), FirmwareError>;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// No transfer in progress.
    Idle,
    /// Accepting blocks.
    Staging,
    /// Image checked against its own SHA-256, ready to activate.
    Verified,
    /// `otadata` programming has started; the slot may already be selected,
    /// so it is never discarded from here on.
    Activating,
}

/// Stages OTA payloads into the inactive `ota_0`/`ota_1` slot.
pub struct EspFirmwareWriter<F: OtaFlash> {
    flash: F,
    reset: fn() -> !,
    running_slot: u8,
    target_slot: u8,
    state: State,
    /// Payload bytes accepted from the OTA engine.
    written: u32,
    /// Payload bytes already programmed into flash.
    flushed: u32,
    /// Sub-word remainder waiting for the next block.
    tail: [u8; WORD_SIZE as usize],
    tail_len: usize,
    /// Number of leading sectors of the slot that have been erased.
    sectors_erased: u32,
    /// Set once the padded final word has been programmed.
    finalized: bool,
}

impl<F: OtaFlash> EspFirmwareWriter<F> {
    /// Create a writer using actual executing-image evidence, not `otadata`.
    /// Public only as [`unsigned_writer`] and [`crate::signed_writer`], so
    /// that a product cannot leave out the signature by accident.
    ///
    /// `reset` performs the software reset that hands control back to the
    /// bootloader; it is only called from [`FirmwareWriter::activate`], after
    /// the new `otadata` entry has been programmed and read back.
    pub(crate) fn new(mut flash: F, reset: fn() -> !) -> Result<Self, OtaInitError> {
        let running_slot = running_slot(&mut flash)?;
        let mut writer = Self {
            flash,
            reset,
            running_slot,
            target_slot: (running_slot + 1) % OTA_SLOT_COUNT,
            state: State::Idle,
            written: 0,
            flushed: 0,
            tail: [0xFF; WORD_SIZE as usize],
            tail_len: 0,
            sectors_erased: 0,
            finalized: false,
        };
        check_partition_table(&mut writer.flash)?;
        // Without the chip's revisions no image can be accepted: now, and not
        // after a download.
        writer.flash.image_compatibility()?;
        Ok(writer)
    }

    /// Slot the bootloader started this firmware from.
    pub fn running_slot(&self) -> u8 {
        self.running_slot
    }

    /// Slot the next update is staged into.
    pub fn target_slot(&self) -> u8 {
        self.target_slot
    }

    /// Payload bytes accepted so far.
    pub fn bytes_written(&self) -> u32 {
        self.written
    }

    /// Sectors erased so far in the staging slot.
    pub fn sectors_erased(&self) -> u32 {
        self.sectors_erased
    }

    /// Program the `otadata` entry that selects the staged slot.
    ///
    /// [`FirmwareWriter::activate`] is this plus a software reset; keeping them
    /// apart is what makes the activation path testable on the host.
    pub fn stage_activation(&mut self) -> Result<(), FirmwareError> {
        if self.state != State::Verified {
            return Err(FirmwareError::ActivateFailed);
        }

        self.check_running_image()
            .map_err(|_| FirmwareError::ActivateFailed)?;
        // Revalidate before committing boot preference, including flash errors
        // or corruption occurring after verify().
        self.verify_staged_image(None)?;
        let data = self.read_otadata()?;

        let activation = data
            .activation_for(self.target_slot)
            .map_err(|_| FirmwareError::ActivateFailed)?;
        self.state = State::Activating;
        program_entry(&mut self.flash, &activation)?;

        let confirmed = self.read_otadata()?;
        if confirmed.active_slot() != Some(self.target_slot) {
            return Err(FirmwareError::ActivateFailed);
        }

        log::info!(
            "[ESP OTA] otadata sector {} -> seq {} (slot {})",
            activation.sector,
            activation.entry.seq,
            self.target_slot
        );
        Ok(())
    }

    fn read_otadata(&mut self) -> Result<OtaData, FirmwareError> {
        read_otadata(&mut self.flash)
    }

    fn check_running_image(&mut self) -> Result<(), RunningImageError> {
        if self.flash.running_slot()? != self.running_slot {
            return Err(RunningImageError::Changed);
        }
        Ok(())
    }

    fn slot_base(&self) -> u32 {
        self.flash.layout().slot_offset(self.target_slot)
    }

    fn reset_staging(&mut self) {
        self.state = State::Idle;
        self.written = 0;
        self.flushed = 0;
        self.tail = [0xFF; WORD_SIZE as usize];
        self.tail_len = 0;
        self.sectors_erased = 0;
        self.finalized = false;
    }

    /// Drop the staged transfer and, if this transfer wrote into the slot,
    /// erase the slot's first sector so the ESP image magic is gone and no
    /// bootloader fallback can start a refused or partial image.
    ///
    /// Nothing is erased when this transfer never touched the slot (the slot
    /// may still hold the previous good image) or once activation has started
    /// (`otadata` may already select the slot). The bookkeeping is reset even
    /// if the erase fails; a second call is then a no-op.
    fn discard_staged(&mut self) -> Result<(), FirmwareError> {
        let invalidate = self.sectors_erased > 0 && self.state != State::Activating;
        let base = self.slot_base();
        self.reset_staging();
        if !invalidate {
            return Ok(());
        }
        let erased = self.flash.erase_sector(base);
        match erased {
            Ok(()) => log::info!("[ESP OTA] slot {} header erased", self.target_slot),
            Err(error) => log::error!(
                "[ESP OTA] slot {} header erase failed: {:?}",
                self.target_slot,
                error
            ),
        }
        erased
    }

    fn ensure_sector_erased(&mut self, sector: u32) -> Result<(), FirmwareError> {
        while self.sectors_erased <= sector {
            let address = self.slot_base() + self.sectors_erased * SECTOR_SIZE;
            self.flash.erase_sector(address)?;
            self.sectors_erased += 1;
        }
        Ok(())
    }

    /// Program word-aligned data at the current flush cursor, erasing sectors
    /// as they are reached.
    fn commit(&mut self, data: &[u8]) -> Result<(), FirmwareError> {
        debug_assert_eq!(data.len() % WORD_SIZE as usize, 0);
        debug_assert_eq!(self.flushed % WORD_SIZE, 0);

        let mut cursor = self.flushed;
        let mut rest = data;
        while !rest.is_empty() {
            let sector = cursor / SECTOR_SIZE;
            self.ensure_sector_erased(sector)?;
            let room = ((sector + 1) * SECTOR_SIZE - cursor) as usize;
            let take = room.min(rest.len());
            self.flash.write(self.slot_base() + cursor, &rest[..take])?;
            cursor += take as u32;
            rest = &rest[take..];
        }
        self.flushed = cursor;
        Ok(())
    }

    /// Program the last, partially filled word, padded with erased bytes.
    fn flush_tail(&mut self) -> Result<(), FirmwareError> {
        if self.tail_len > 0 {
            let mut word = [0xFFu8; WORD_SIZE as usize];
            word[..self.tail_len].copy_from_slice(&self.tail[..self.tail_len]);
            self.commit(&word)?;
            self.tail_len = 0;
        }
        self.finalized = true;
        Ok(())
    }

    /// Finish the transfer and check it; the caller discards on failure.
    fn check_staged(
        &mut self,
        expected_size: u32,
        expected_hash: Option<&[u8]>,
    ) -> Result<(), FirmwareError> {
        self.flush_tail()?;
        if self.written != expected_size {
            log::warn!(
                "[ESP OTA] size mismatch: staged {} bytes, expected {}",
                self.written,
                expected_size
            );
            return Err(FirmwareError::VerifyFailed);
        }
        self.verify_staged_image(expected_hash)
    }

    fn verify_staged_image(&mut self, expected_hash: Option<&[u8]>) -> Result<(), FirmwareError> {
        let compatibility = self.flash.image_compatibility()?;
        let base = self.slot_base();
        let digest = verify_image(self.written, base, compatibility, |offset, buffer| {
            self.flash.read(base + offset, buffer)
        })
        .map_err(|error| match error {
            ImageReadError::Read(error) => error,
            ImageReadError::Image(error) => {
                log::warn!("[ESP OTA] staged image rejected: {:?}", error);
                FirmwareError::VerifyFailed
            }
        })?;

        if let Some(expected) = expected_hash
            && (expected.len() != DIGEST_SIZE || expected != digest)
        {
            log::warn!("[ESP OTA] staged image does not match the expected hash");
            return Err(FirmwareError::VerifyFailed);
        }

        Ok(())
    }
}

/// A writer that accepts **every** intact image for this chip, from anyone who
/// can answer the device's OTA queries. For development, or where another
/// layer authenticates the image; otherwise use [`crate::signed_writer`].
///
/// `reset` performs the software reset into the new image.
pub fn unsigned_writer<F: OtaFlash>(
    flash: F,
    reset: fn() -> !,
) -> Result<EspFirmwareWriter<F>, OtaInitError> {
    EspFirmwareWriter::new(flash, reset)
}

/// Read-back of the verified staged image for the signed-envelope check
/// ([`crate::signed`]).
#[cfg(feature = "signed")]
impl<F: OtaFlash> mcuboot_image::StagedImage for EspFirmwareWriter<F> {
    fn read_staged(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), FirmwareError> {
        let length = u32::try_from(bytes.len()).map_err(|_| FirmwareError::OutOfRange)?;
        let end = offset
            .checked_add(length)
            .ok_or(FirmwareError::OutOfRange)?;
        // Only an image this writer staged and checked, and only its bytes.
        if self.state != State::Verified || end > self.written {
            return Err(FirmwareError::OutOfRange);
        }
        let base = self.slot_base();
        self.flash.read(base + offset, bytes)
    }
}

impl<F: OtaFlash> FirmwareWriter for EspFirmwareWriter<F> {
    /// Prepare for a download. No flash is erased here; see the module docs.
    fn erase_slot(&mut self) -> Result<(), FirmwareError> {
        self.reset_staging();
        self.check_running_image().map_err(|error| {
            log::error!("[ESP OTA] running-image evidence lost: {:?}", error);
            FirmwareError::HardwareError
        })?;
        if self.read_otadata()?.running_unconfirmed(self.running_slot) {
            // The other slot is the rollback target until this boot is
            // confirmed; staging would overwrite it.
            log::warn!("[ESP OTA] running image not yet confirmed; refusing to stage");
            return Err(FirmwareError::HardwareError);
        }
        self.state = State::Staging;
        log::info!(
            "[ESP OTA] staging into slot {} (running slot {})",
            self.target_slot,
            self.running_slot
        );
        Ok(())
    }

    fn write_block(&mut self, offset: u32, data: &[u8]) -> Result<(), FirmwareError> {
        if self.state != State::Staging || self.finalized {
            return Err(FirmwareError::WriteFailed);
        }
        if offset != self.written {
            // The OTA engine writes strictly sequentially; anything else means
            // a lost or reordered block and the staged image cannot be trusted.
            return Err(FirmwareError::WriteFailed);
        }
        let length = u32::try_from(data.len()).map_err(|_| FirmwareError::OutOfRange)?;
        let end = offset
            .checked_add(length)
            .ok_or(FirmwareError::OutOfRange)?;
        if end > self.slot_size() {
            return Err(FirmwareError::OutOfRange);
        }

        let mut rest = data;

        if self.tail_len > 0 {
            let take = (WORD_SIZE as usize - self.tail_len).min(rest.len());
            self.tail[self.tail_len..self.tail_len + take].copy_from_slice(&rest[..take]);
            self.tail_len += take;
            rest = &rest[take..];
            if self.tail_len == WORD_SIZE as usize {
                let word = self.tail;
                self.commit(&word)?;
                self.tail_len = 0;
            }
            // Otherwise the block ended inside the word; keep buffering.
        }

        if !rest.is_empty() {
            debug_assert_eq!(self.tail_len, 0);
            let whole = rest.len() - rest.len() % WORD_SIZE as usize;
            if whole > 0 {
                self.commit(&rest[..whole])?;
            }
            let remainder = &rest[whole..];
            self.tail[..remainder.len()].copy_from_slice(remainder);
            self.tail_len = remainder.len();
        }

        self.written = end;
        Ok(())
    }

    fn verify(
        &mut self,
        expected_size: u32,
        expected_hash: Option<&[u8]>,
    ) -> Result<(), FirmwareError> {
        if self.state != State::Staging {
            return Err(FirmwareError::VerifyFailed);
        }
        if let Err(error) = self.check_staged(expected_size, expected_hash) {
            // A refused download is discarded here, not left for abort().
            let _ = self.discard_staged();
            return Err(error);
        }
        self.state = State::Verified;
        log::info!(
            "[ESP OTA] slot {} verified ({} bytes)",
            self.target_slot,
            self.written
        );
        Ok(())
    }

    /// Select the staged slot and reboot into it. Does not return on hardware.
    fn activate(&mut self) -> Result<(), FirmwareError> {
        self.stage_activation()?;
        (self.reset)()
    }

    fn slot_size(&self) -> u32 {
        self.flash.layout().slot_size()
    }

    /// Discard the staged image: the slot's first sector is erased if this
    /// transfer wrote into it (see `discard_staged`). `otadata` is untouched,
    /// so the running slot stays selected. The OTA runtime does not call this
    /// when it suspends a transfer to resume later.
    fn abort(&mut self) -> Result<(), FirmwareError> {
        if self.state != State::Idle {
            log::info!("[ESP OTA] aborted after {} bytes", self.written);
        }
        self.discard_staged()
    }

    /// [`confirm_boot`]: the bootloader keeps the running image. The product
    /// calls it once the image has proven itself; without it the next reset
    /// goes back to the previous one.
    fn confirm_image(&mut self) -> Result<(), FirmwareError> {
        match confirm_boot(&mut self.flash) {
            Ok(_) => Ok(()),
            Err(BootCheckError::Flash(error)) => Err(error),
            Err(BootCheckError::RunningImage(_) | BootCheckError::OtaData(_)) => {
                Err(FirmwareError::HardwareError)
            }
        }
    }
}

// ── otadata access and boot verification ───────────────────────────────────

/// Read both redundant `otadata` entries.
pub fn read_otadata<F: OtaFlash>(flash: &mut F) -> Result<OtaData, FirmwareError> {
    let mut first = [0u8; ENTRY_SIZE];
    let mut second = [0u8; ENTRY_SIZE];
    let layout = flash.layout();
    flash.read(layout.otadata_sector_offset(0), &mut first)?;
    flash.read(layout.otadata_sector_offset(1), &mut second)?;
    Ok(OtaData::decode([&first, &second]))
}

/// Check that the flashed partition table is the product's [`OtaLayout`]:
/// every `otadata` and slot address comes from there, so another table on the
/// chip would send an update into the wrong partitions.
///
/// Further data partitions may follow the four. A further application
/// partition or a second `otadata` may not: the bootloader computes the slot
/// from the sequence number and the number of application slots, so it would
/// start another one than the one selected here.
pub fn check_partition_table<F: OtaFlash>(flash: &mut F) -> Result<(), FirmwareError> {
    let layout = flash.layout();
    let mut entry = [0u8; PARTITION_ENTRY_SIZE];
    for index in 0..PARTITION_COUNT {
        let address = PARTITION_TABLE_OFFSET + (index * PARTITION_ENTRY_SIZE) as u32;
        flash.read(address, &mut entry)?;
        if entry != layout.partition_entry(index) {
            log::error!(
                "[ESP OTA] partition table entry {} does not match the required OTA layout",
                index
            );
            return Err(FirmwareError::HardwareError);
        }
    }
    for index in PARTITION_COUNT..PARTITION_TABLE_SIZE as usize / PARTITION_ENTRY_SIZE {
        let address = PARTITION_TABLE_OFFSET + (index * PARTITION_ENTRY_SIZE) as u32;
        flash.read(address, &mut entry)?;
        // The table ends with its MD5 row or erased flash.
        if entry[..2] != layout.partition_entry(0)[..2] {
            break;
        }
        if matches!(entry[2..4], [0x00, _] | [0x01, 0x00]) {
            log::error!(
                "[ESP OTA] partition table entry {} is another application or otadata",
                index
            );
            return Err(FirmwareError::HardwareError);
        }
    }
    Ok(())
}

/// Erase one `otadata` sector, program `activation` and read it back.
///
/// The low-level step of [`EspFirmwareWriter::stage_activation`],
/// [`confirm_boot`] and [`roll_back`], for a product with its own staging.
pub fn program_entry<F: OtaFlash>(
    flash: &mut F,
    activation: &Activation,
) -> Result<(), FirmwareError> {
    if usize::from(activation.sector) >= SECTOR_COUNT {
        return Err(FirmwareError::OutOfRange);
    }
    let address = flash.layout().otadata_sector_offset(activation.sector);
    flash.erase_sector(address)?;
    flash.write(address, &activation.entry.encode())?;

    let mut readback = [0u8; ENTRY_SIZE];
    flash.read(address, &mut readback)?;
    if OtaSelectEntry::decode(&readback) != activation.entry {
        return Err(FirmwareError::ActivateFailed);
    }
    Ok(())
}

/// Result of the once-per-boot `otadata` check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootCheck {
    /// No unconfirmed image is running.
    Confirmed,
    /// This boot runs an unconfirmed image; call [`confirm_boot`] once it has
    /// proven network operation.
    PendingVerify {
        /// Slot of the unconfirmed image.
        slot: u8,
    },
    /// The previous boot of the unconfirmed image never confirmed; `slot`
    /// (the previous image) is selected again. The caller must reset.
    RolledBack {
        /// Slot the bootloader will start after the reset.
        slot: u8,
    },
    /// The bootloader fell back from an unconfirmed image to `slot`, which is
    /// now recorded as the confirmed boot preference.
    FallbackRecorded {
        /// Slot that is executing.
        slot: u8,
    },
}

/// Why a boot check, confirmation or rollback could not complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootCheckError {
    /// No executing-slot evidence: the check cannot know what it protects.
    RunningImage(RunningImageError),
    /// Flash, partition-table or read-back failure.
    Flash(FirmwareError),
    /// `otadata` cannot express the required selection.
    OtaData(OtaDataError),
}

impl From<RunningImageError> for BootCheckError {
    fn from(error: RunningImageError) -> Self {
        Self::RunningImage(error)
    }
}

impl From<FirmwareError> for BootCheckError {
    fn from(error: FirmwareError) -> Self {
        Self::Flash(error)
    }
}

impl From<OtaDataError> for BootCheckError {
    fn from(error: OtaDataError) -> Self {
        Self::OtaData(error)
    }
}

/// [`OtaFlash::running_slot`], refused when it is not one of the two slots.
pub fn running_slot<F: OtaFlash>(flash: &mut F) -> Result<u8, RunningImageError> {
    let running = flash.running_slot()?;
    if running >= OTA_SLOT_COUNT {
        return Err(RunningImageError::OutsideOtaSlots);
    }
    Ok(running)
}

fn running_otadata<F: OtaFlash>(flash: &mut F) -> Result<(u8, OtaData), BootCheckError> {
    let running = running_slot(flash)?;
    check_partition_table(flash)?;
    Ok((running, read_otadata(flash)?))
}

/// Program a rollback: select the previous slot first (after which a power
/// failure already boots it), then mark the abandoned entry `ABORTED`.
fn apply_rollback<F: OtaFlash>(
    flash: &mut F,
    select: &Activation,
    abandon: &Activation,
) -> Result<u8, BootCheckError> {
    program_entry(flash, select)?;
    let slot = read_otadata(flash)?.active_slot();
    let Some(slot) = slot.filter(|slot| select.entry.slot() == Some(*slot)) else {
        return Err(FirmwareError::ActivateFailed.into());
    };
    // Selection no longer depends on this rewrite: the new entry has the
    // higher sequence number. It only records the outcome for ESP-IDF tools.
    if let Err(error) = program_entry(flash, abandon) {
        log::warn!(
            "[ESP OTA] could not mark rolled-back image aborted: {:?}",
            error
        );
    }
    Ok(slot)
}

/// Run the once-per-boot pending-verification step. Call it before the
/// Zigbee stack starts; [`BootCheck::RolledBack`] requires a reset.
pub fn check_boot<F: OtaFlash>(flash: &mut F) -> Result<BootCheck, BootCheckError> {
    let (running, data) = running_otadata(flash)?;
    match data.boot_action(running)? {
        BootAction::None => Ok(BootCheck::Confirmed),
        BootAction::MarkBootAttempt { sector } => {
            // Only clears bits inside the unused `seq_label`; no erase.
            let entry = flash.layout().otadata_sector_offset(sector);
            flash.write(entry + BOOT_MARK_OFFSET, &BOOT_MARK)?;
            let marked = read_otadata(flash)?;
            match marked.active_entry() {
                Some((active, entry))
                    if active == sector && entry.boot_attempted() && entry.is_unconfirmed() =>
                {
                    Ok(BootCheck::PendingVerify { slot: running })
                }
                _ => Err(FirmwareError::ActivateFailed.into()),
            }
        }
        BootAction::RollBack { select, abandon } => {
            let slot = apply_rollback(flash, &select, &abandon)?;
            Ok(BootCheck::RolledBack { slot })
        }
        BootAction::AdoptRunning(adopt) => {
            program_entry(flash, &adopt)?;
            Ok(BootCheck::FallbackRecorded { slot: running })
        }
    }
}

/// Mark the running image `VALID`, cancelling rollback. Returns `true` when
/// an unconfirmed entry was rewritten and `false` when nothing was pending.
pub fn confirm_boot<F: OtaFlash>(flash: &mut F) -> Result<bool, BootCheckError> {
    let (running, data) = running_otadata(flash)?;
    let Some(confirmation) = data.confirmation(running) else {
        return Ok(false);
    };
    program_entry(flash, &confirmation)?;
    if read_otadata(flash)?.active_slot() != Some(running) {
        return Err(FirmwareError::ActivateFailed.into());
    }
    Ok(true)
}

/// Abandon the running unconfirmed image and reselect the previous slot.
/// Returns that slot, or `None` when the running image is already confirmed.
/// The caller must reset after `Some`.
pub fn roll_back<F: OtaFlash>(flash: &mut F) -> Result<Option<u8>, BootCheckError> {
    let (running, data) = running_otadata(flash)?;
    match data.rollback(running)? {
        Some(BootAction::RollBack { select, abandon }) => {
            apply_rollback(flash, &select, &abandon).map(Some)
        }
        _ => Ok(None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::esp_image::tests::{application as esp_image, compatibility, rehash};
    use crate::esp_image::{EXPECTED_CHIP_ID, HEADER_SIZE, IMAGE_MAGIC};
    use crate::layout::tests::LAYOUT;
    use crate::otadata::STATE_VALID;
    use crate::sha256::sha256;

    const FLASH_SIZE: u32 = 0x40_0000;
    const OTADATA_OFFSET: u32 = 0x9000;
    const OTA_0_OFFSET: u32 = 0x1_0000;
    const OTA_1_OFFSET: u32 = 0x20_0000;
    const OTA_SLOT_SIZE: u32 = 0x1F_0000;

    fn ota_slot_offset(slot: u8) -> u32 {
        LAYOUT.slot_offset(slot)
    }

    fn otadata_sector_offset(sector: u8) -> u32 {
        LAYOUT.otadata_sector_offset(sector)
    }

    /// NOR-like flash mock: bits only go 1 -> 0, writes are word aligned and
    /// every access is bounds checked against the partition table.
    struct MockFlash {
        data: Vec<u8>,
        erased: Vec<u32>,
        writes: Vec<(u32, usize)>,
        fail_write_at: Option<u32>,
        fail_erase_at: Option<u32>,
        running: Result<u8, RunningImageError>,
    }

    impl MockFlash {
        fn erased() -> Self {
            Self {
                data: vec![0xFF; FLASH_SIZE as usize],
                erased: Vec::new(),
                writes: Vec::new(),
                fail_write_at: None,
                fail_erase_at: None,
                running: Ok(0),
            }
        }

        fn new() -> Self {
            let mut flash = Self::erased();
            for index in 0..PARTITION_COUNT {
                let start = PARTITION_TABLE_OFFSET as usize + index * PARTITION_ENTRY_SIZE;
                flash.data[start..start + PARTITION_ENTRY_SIZE]
                    .copy_from_slice(&LAYOUT.partition_entry(index));
            }
            flash
        }

        fn with_otadata(seq: u32, sector: u8) -> Self {
            let mut flash = Self::new();
            let entry = OtaSelectEntry::new(seq, STATE_VALID).encode();
            let base = otadata_sector_offset(sector) as usize;
            flash.data[base..base + ENTRY_SIZE].copy_from_slice(&entry);
            flash
        }

        fn slice(&self, address: u32, len: usize) -> &[u8] {
            &self.data[address as usize..address as usize + len]
        }
    }

    impl OtaFlash for MockFlash {
        fn layout(&self) -> &'static OtaLayout {
            &LAYOUT
        }

        fn running_slot(&mut self) -> Result<u8, RunningImageError> {
            self.running
        }

        fn image_compatibility(&mut self) -> Result<ImageCompatibility, FirmwareError> {
            Ok(compatibility())
        }

        fn read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), FirmwareError> {
            let end = address as usize + buffer.len();
            assert!(end <= self.data.len(), "read out of flash");
            buffer.copy_from_slice(&self.data[address as usize..end]);
            Ok(())
        }

        fn write(&mut self, address: u32, data: &[u8]) -> Result<(), FirmwareError> {
            assert_eq!(
                address % WORD_SIZE,
                0,
                "unaligned write offset {address:#X}"
            );
            assert_eq!(data.len() % WORD_SIZE as usize, 0, "unaligned write length");
            assert!(
                LAYOUT.is_writable(address, data.len() as u32),
                "write outside the OTA partitions at {address:#X}"
            );
            if self.fail_write_at == Some(address) {
                return Err(FirmwareError::WriteFailed);
            }
            for (index, byte) in data.iter().enumerate() {
                let slot = &mut self.data[address as usize + index];
                assert_eq!(*slot, 0xFF, "write to un-erased byte at {address:#X}");
                *slot = *byte;
            }
            self.writes.push((address, data.len()));
            Ok(())
        }

        fn erase_sector(&mut self, address: u32) -> Result<(), FirmwareError> {
            assert_eq!(address % SECTOR_SIZE, 0, "unaligned erase");
            assert!(
                LAYOUT.is_writable(address, SECTOR_SIZE),
                "erase outside the OTA partitions at {address:#X}"
            );
            if self.fail_erase_at == Some(address) {
                return Err(FirmwareError::EraseFailed);
            }
            let start = address as usize;
            self.data[start..start + SECTOR_SIZE as usize].fill(0xFF);
            self.erased.push(address);
            Ok(())
        }
    }

    fn never_resets() -> ! {
        panic!("reset must not be called from a host test");
    }

    fn new_writer(flash: MockFlash) -> EspFirmwareWriter<MockFlash> {
        EspFirmwareWriter::new(flash, never_resets).expect("writer")
    }

    fn stage(
        writer: &mut EspFirmwareWriter<MockFlash>,
        image: &[u8],
        block: usize,
    ) -> Result<(), FirmwareError> {
        writer.erase_slot()?;
        let mut offset = 0u32;
        for chunk in image.chunks(block) {
            writer.write_block(offset, chunk)?;
            offset += chunk.len() as u32;
        }
        writer.verify(image.len() as u32, None)
    }

    #[test]
    fn actual_slot_zero_stages_into_slot_one() {
        let writer = new_writer(MockFlash::new());
        assert_eq!(writer.running_slot(), 0);
        assert_eq!(writer.target_slot(), 1);
        assert_eq!(writer.slot_size(), OTA_SLOT_SIZE);
    }

    #[test]
    fn rejects_flash_without_the_required_partition_table() {
        assert!(matches!(
            EspFirmwareWriter::new(MockFlash::erased(), never_resets),
            Err(OtaInitError::Flash(FirmwareError::HardwareError))
        ));
    }

    /// A row of another table behind the four, `index` rows after them.
    fn with_row(index: usize, magic: [u8; 2], kind: u8, subtype: u8) -> MockFlash {
        let mut flash = MockFlash::new();
        let start =
            PARTITION_TABLE_OFFSET as usize + (PARTITION_COUNT + index) * PARTITION_ENTRY_SIZE;
        flash.data[start..start + 4].copy_from_slice(&[magic[0], magic[1], kind, subtype]);
        flash
    }

    /// With a third application slot the bootloader computes another slot
    /// from the sequence number than this crate.
    #[test]
    fn refuses_a_further_application_partition() {
        const ROW: [u8; 2] = [0xAA, 0x50];
        const MD5: [u8; 2] = [0xEB, 0xEB];
        for (kind, subtype) in [(0x00, 0x12), (0x00, 0x00), (0x00, 0x20), (0x01, 0x00)] {
            let mut flash = with_row(0, ROW, kind, subtype);
            assert_eq!(
                check_partition_table(&mut flash),
                Err(FirmwareError::HardwareError)
            );
            assert!(EspFirmwareWriter::new(flash, never_resets).is_err());
        }
        // Data partitions may follow, and an application behind them is found.
        let mut flash = with_row(0, ROW, 0x01, 0x82);
        assert_eq!(check_partition_table(&mut flash), Ok(()));
        let start = PARTITION_TABLE_OFFSET as usize + (PARTITION_COUNT + 1) * PARTITION_ENTRY_SIZE;
        flash.data[start..start + 4].copy_from_slice(&[ROW[0], ROW[1], 0x00, 0x12]);
        assert_eq!(
            check_partition_table(&mut flash),
            Err(FirmwareError::HardwareError)
        );
        // The MD5 row ends the table: what follows it is not a row.
        let mut flash = with_row(0, MD5, 0xFF, 0xFF);
        flash.data[start..start + 4].copy_from_slice(&[ROW[0], ROW[1], 0x00, 0x12]);
        assert_eq!(check_partition_table(&mut flash), Ok(()));
        // A table without an end is read up to its last row and not further.
        let mut flash = MockFlash::new();
        let rows = PARTITION_TABLE_SIZE as usize / PARTITION_ENTRY_SIZE;
        for index in PARTITION_COUNT..=rows {
            let start = PARTITION_TABLE_OFFSET as usize + index * PARTITION_ENTRY_SIZE;
            let kind = u8::from(index < rows);
            flash.data[start..start + 4].copy_from_slice(&[ROW[0], ROW[1], kind, 0x82]);
        }
        assert_eq!(check_partition_table(&mut flash), Ok(()));
    }

    #[test]
    fn an_entry_is_programmed_only_into_otadata() {
        let mut flash = MockFlash::new();
        // Sector 7 is where the first application begins.
        for sector in [2, 7, u8::MAX] {
            let activation = Activation {
                sector,
                entry: OtaSelectEntry::new(1, STATE_VALID),
            };
            assert_eq!(
                program_entry(&mut flash, &activation),
                Err(FirmwareError::OutOfRange)
            );
        }
        assert!(flash.erased.is_empty());
        assert!(flash.writes.is_empty());
    }

    #[test]
    fn running_slot_one_stages_into_slot_zero() {
        let mut flash = MockFlash::new();
        flash.running = Ok(1); // evidence, even with ERASED metadata
        let writer = new_writer(flash);
        assert_eq!(writer.running_slot(), 1);
        assert_eq!(writer.target_slot(), 0);
    }

    #[test]
    fn writes_are_rejected_before_erase_slot() {
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            writer.write_block(0, &[1, 2, 3, 4]),
            Err(FirmwareError::WriteFailed)
        );
    }

    #[test]
    fn out_of_order_and_oversized_blocks_are_rejected() {
        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &[0u8; 48]).unwrap();

        assert_eq!(
            writer.write_block(0, &[0u8; 48]),
            Err(FirmwareError::WriteFailed),
            "replayed offset"
        );
        assert_eq!(
            writer.write_block(96, &[0u8; 48]),
            Err(FirmwareError::WriteFailed),
            "gap in the stream"
        );

        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &[0u8; 4]).unwrap();
        assert_eq!(
            writer.write_block(4, &vec![0u8; OTA_SLOT_SIZE as usize]),
            Err(FirmwareError::OutOfRange)
        );
    }

    #[test]
    fn ragged_blocks_are_reassembled_byte_exactly() {
        // ESP images are 16-byte aligned, but transport blocks need not be.
        let image = esp_image(EXPECTED_CHIP_ID, 501);
        let mut writer = new_writer(MockFlash::new());
        stage(&mut writer, &image, 47).expect("staged");

        let staged = writer.flash.slice(OTA_1_OFFSET, image.len());
        assert_eq!(staged, image.as_slice());

        // The padding of the final word never reaches beyond the image.
        let padding = writer.flash.slice(OTA_1_OFFSET + image.len() as u32, 4);
        assert!(padding.iter().all(|byte| *byte == 0xFF));
    }

    #[test]
    fn every_block_size_reproduces_the_image() {
        let image = esp_image(EXPECTED_CHIP_ID, 4096 + 7);
        for block in [1usize, 3, 4, 5, 48, 64, 1023, 4096] {
            let mut writer = new_writer(MockFlash::new());
            stage(&mut writer, &image, block).unwrap_or_else(|e| panic!("block {block}: {e:?}"));
            assert_eq!(
                writer.flash.slice(OTA_1_OFFSET, image.len()),
                image.as_slice(),
                "block size {block}"
            );
        }
    }

    #[test]
    fn sectors_are_erased_lazily_and_only_where_data_lands() {
        let image = esp_image(EXPECTED_CHIP_ID, 4096); // spans two sectors
        let mut writer = new_writer(MockFlash::new());

        writer.erase_slot().unwrap();
        assert!(
            writer.flash.erased.is_empty(),
            "erase_slot() must not touch flash"
        );

        writer.write_block(0, &image[..48]).unwrap();
        assert_eq!(writer.flash.erased, vec![OTA_1_OFFSET], "first sector only");

        let mut offset = 48u32;
        for chunk in image[48..].chunks(48) {
            writer.write_block(offset, chunk).unwrap();
            offset += chunk.len() as u32;
        }
        writer.verify(image.len() as u32, None).unwrap();

        let expected: Vec<u32> = (0..2).map(|i| OTA_1_OFFSET + i * SECTOR_SIZE).collect();
        assert_eq!(writer.flash.erased, expected);
        assert_eq!(writer.sectors_erased(), 2);
    }

    #[test]
    fn verify_rejects_size_mismatch_and_foreign_images() {
        let image = esp_image(EXPECTED_CHIP_ID, 200);

        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &image).unwrap();
        assert_eq!(
            writer.verify(image.len() as u32 + 1, None),
            Err(FirmwareError::VerifyFailed)
        );

        let foreign_chip = if EXPECTED_CHIP_ID == crate::esp_image::CHIP_ID_ESP32C6 {
            crate::esp_image::CHIP_ID_ESP32H2
        } else {
            crate::esp_image::CHIP_ID_ESP32C6
        };
        let foreign = esp_image(foreign_chip, 200);
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            stage(&mut writer, &foreign, 48),
            Err(FirmwareError::VerifyFailed)
        );

        let mut truncated = esp_image(EXPECTED_CHIP_ID, 200);
        truncated.truncate(HEADER_SIZE + DIGEST_SIZE - 1);
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            stage(&mut writer, &truncated, 48),
            Err(FirmwareError::VerifyFailed)
        );
    }

    #[test]
    fn verify_rejects_a_corrupted_payload() {
        let mut image = esp_image(EXPECTED_CHIP_ID, 300);
        let last = image.len() - DIGEST_SIZE - 1;
        image[last] ^= 0x01; // flip a payload bit, keep the stored digest

        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            stage(&mut writer, &image, 48),
            Err(FirmwareError::VerifyFailed)
        );
    }

    #[test]
    fn verify_honours_an_externally_supplied_hash() {
        let image = esp_image(EXPECTED_CHIP_ID, 128);
        let digest = sha256(&image[..image.len() - DIGEST_SIZE]);

        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &image).unwrap();
        assert!(writer.verify(image.len() as u32, Some(&digest)).is_ok());

        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &image).unwrap();
        assert_eq!(
            writer.verify(image.len() as u32, Some(&[0u8; 32])),
            Err(FirmwareError::VerifyFailed)
        );
    }

    #[test]
    fn activation_requires_a_verified_image() {
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed)
        );

        let image = esp_image(EXPECTED_CHIP_ID, 64);
        writer.erase_slot().unwrap();
        writer.write_block(0, &image).unwrap();
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed),
            "verify() has not run yet"
        );
    }

    #[test]
    fn activation_selects_the_staged_slot_without_touching_the_active_entry() {
        // Sector 0 holds the entry that boots slot 0.
        let flash = MockFlash::with_otadata(1, 0);
        let active_before = flash.slice(otadata_sector_offset(0), ENTRY_SIZE).to_vec();

        let image = esp_image(EXPECTED_CHIP_ID, 512);
        let mut writer = new_writer(flash);
        stage(&mut writer, &image, 48).unwrap();
        writer.stage_activation().unwrap();

        assert_eq!(
            writer.flash.slice(otadata_sector_offset(0), ENTRY_SIZE),
            active_before.as_slice(),
            "the active otadata entry must survive the activation"
        );

        let mut first = [0u8; ENTRY_SIZE];
        let mut second = [0u8; ENTRY_SIZE];
        first.copy_from_slice(writer.flash.slice(otadata_sector_offset(0), ENTRY_SIZE));
        second.copy_from_slice(writer.flash.slice(otadata_sector_offset(1), ENTRY_SIZE));
        let data = OtaData::decode([&first, &second]);
        assert_eq!(data.active_slot(), Some(1));
        assert_eq!(data.active_sector(), Some(1));
    }

    #[test]
    fn abort_leaves_the_active_slot_selected() {
        let flash = MockFlash::with_otadata(1, 0);
        let otadata_before = flash.slice(OTADATA_OFFSET, ENTRY_SIZE * 2).to_vec();

        let image = esp_image(EXPECTED_CHIP_ID, 4096);
        let mut writer = new_writer(flash);
        writer.erase_slot().unwrap();
        writer.write_block(0, &image[..2048]).unwrap();
        writer.abort().unwrap();

        assert_eq!(
            writer.flash.slice(OTADATA_OFFSET, ENTRY_SIZE * 2),
            otadata_before.as_slice(),
            "abort must not change the boot selection"
        );
        assert_eq!(writer.bytes_written(), 0);
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed)
        );

        // A fresh transfer works after an abort.
        stage(&mut writer, &image, 48).unwrap();
        assert_eq!(writer.flash.slice(OTA_1_OFFSET, image.len()), image);
    }

    /// The first sector of the target slot is erased, so no ESP image magic
    /// is left for a bootloader fallback.
    fn assert_header_erased(flash: &MockFlash) {
        assert_eq!(flash.erased.last(), Some(&OTA_1_OFFSET));
        assert!(
            flash
                .slice(OTA_1_OFFSET, SECTOR_SIZE as usize)
                .iter()
                .all(|byte| *byte == 0xFF),
            "refused image header left in the slot"
        );
    }

    #[test]
    fn refused_images_are_discarded_from_the_slot() {
        let image = esp_image(EXPECTED_CHIP_ID, 5000); // spans two sectors
        let mut corrupted = image.clone();
        corrupted[4500] ^= 1;
        /// Image, size reported to verify, expected hash.
        type Case<'a> = (&'a [u8], u32, Option<&'a [u8]>);
        let cases: [Case; 4] = [
            (&corrupted, corrupted.len() as u32, None),
            (&image, image.len() as u32 + 1, None),
            (&image, image.len() as u32, Some(&[0; 32])),
            (&image[..3], 3, None),
        ];
        for (data, size, hash) in cases {
            let flash = MockFlash::with_otadata(1, 0);
            let otadata_before = flash
                .slice(OTADATA_OFFSET, 2 * SECTOR_SIZE as usize)
                .to_vec();
            let mut writer = new_writer(flash);
            writer.erase_slot().unwrap();
            let mut offset = 0u32;
            for chunk in data.chunks(48) {
                writer.write_block(offset, chunk).unwrap();
                offset += chunk.len() as u32;
            }
            assert_eq!(writer.verify(size, hash), Err(FirmwareError::VerifyFailed));
            assert_header_erased(&writer.flash);
            assert_eq!(
                writer.flash.slice(OTADATA_OFFSET, 2 * SECTOR_SIZE as usize),
                otadata_before.as_slice(),
                "otadata untouched"
            );
            assert_eq!(writer.sectors_erased(), 0);
            assert_eq!(writer.bytes_written(), 0);
            assert_eq!(
                writer.stage_activation(),
                Err(FirmwareError::ActivateFailed)
            );
            // The runtime aborts after a failed verify; nothing is erased twice.
            let erases = writer.flash.erased.len();
            writer.abort().unwrap();
            assert_eq!(writer.flash.erased.len(), erases);
        }
    }

    #[test]
    fn abort_invalidates_a_partial_or_verified_download() {
        let image = esp_image(EXPECTED_CHIP_ID, 5000);
        // Partial download.
        let mut writer = new_writer(MockFlash::with_otadata(1, 0));
        writer.erase_slot().unwrap();
        writer.write_block(0, &image[..4200]).unwrap();
        assert_eq!(writer.sectors_erased(), 2);
        writer.abort().unwrap();
        assert_header_erased(&writer.flash);
        assert_eq!(writer.flash.erased.len(), 3);
        writer.abort().unwrap();
        assert_eq!(writer.flash.erased.len(), 3, "second abort is a no-op");

        // Verified but never activated (dropped by the OTA engine).
        let mut writer = new_writer(MockFlash::with_otadata(1, 0));
        stage(&mut writer, &image, 48).unwrap();
        writer.abort().unwrap();
        assert_header_erased(&writer.flash);
        assert_eq!(writer.read_otadata().unwrap().active_slot(), Some(0));
    }

    #[test]
    fn abort_before_any_write_keeps_the_previous_slot_contents() {
        let mut flash = MockFlash::with_otadata(1, 0);
        let base = OTA_1_OFFSET as usize;
        flash.data[base..base + 64].fill(0xA5);
        let mut writer = new_writer(flash);
        writer.abort().unwrap(); // idle
        writer.erase_slot().unwrap();
        writer.abort().unwrap(); // staging, nothing written
        writer.erase_slot().unwrap();
        writer.write_block(0, &[1, 2, 3]).unwrap(); // buffered sub-word tail
        writer.abort().unwrap();
        assert!(writer.flash.erased.is_empty());
        assert!(
            writer
                .flash
                .slice(OTA_1_OFFSET, 64)
                .iter()
                .all(|b| *b == 0xA5)
        );
    }

    #[test]
    fn abort_never_erases_once_activation_has_started() {
        let image = esp_image(EXPECTED_CHIP_ID, 512);
        // Successful activation (the reset did not happen on the host).
        let mut writer = new_writer(MockFlash::with_otadata(1, 0));
        stage(&mut writer, &image, 48).unwrap();
        writer.stage_activation().unwrap();
        let erases = writer.flash.erased.len();
        writer.abort().unwrap();
        assert_eq!(writer.flash.erased.len(), erases);
        assert_eq!(writer.flash.slice(OTA_1_OFFSET, image.len()), image);

        // otadata programming failed part-way: the slot may be selected.
        let mut flash = MockFlash::with_otadata(1, 0);
        flash.fail_write_at = Some(otadata_sector_offset(1));
        let mut writer = new_writer(flash);
        stage(&mut writer, &image, 48).unwrap();
        assert_eq!(writer.stage_activation(), Err(FirmwareError::WriteFailed));
        let erases = writer.flash.erased.len();
        writer.abort().unwrap();
        assert_eq!(writer.flash.erased.len(), erases);
        assert_eq!(writer.flash.slice(OTA_1_OFFSET, image.len()), image);
    }

    #[test]
    fn a_failed_discard_erase_is_reported_and_not_retried() {
        let image = esp_image(EXPECTED_CHIP_ID, 300);
        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &image).unwrap();
        writer.flash.fail_erase_at = Some(OTA_1_OFFSET);
        assert_eq!(writer.abort(), Err(FirmwareError::EraseFailed));
        assert_eq!(writer.bytes_written(), 0);
        assert_eq!(writer.abort(), Ok(()));
        // A verify failure keeps its own error even if the discard fails.
        let mut corrupted = image.clone();
        corrupted[200] ^= 1;
        writer.flash.fail_erase_at = None;
        writer.erase_slot().unwrap();
        writer.write_block(0, &corrupted).unwrap();
        writer.flash.fail_erase_at = Some(OTA_1_OFFSET);
        assert_eq!(
            writer.verify(corrupted.len() as u32, None),
            Err(FirmwareError::VerifyFailed)
        );
        assert_eq!(writer.sectors_erased(), 0);
    }

    #[test]
    fn the_running_slot_is_never_written() {
        let image = esp_image(EXPECTED_CHIP_ID, 8192);
        let mut writer = new_writer(MockFlash::with_otadata(1, 0)); // running slot 0
        stage(&mut writer, &image, 48).unwrap();
        writer.stage_activation().unwrap();

        for (address, length) in &writer.flash.writes {
            let within_running_slot =
                *address >= OTA_0_OFFSET && *address < OTA_0_OFFSET + OTA_SLOT_SIZE;
            assert!(
                !within_running_slot,
                "wrote {length} bytes into the running slot at {address:#X}"
            );
        }
        for address in &writer.flash.erased {
            assert!(
                !(*address >= OTA_0_OFFSET && *address < OTA_0_OFFSET + OTA_SLOT_SIZE),
                "erased the running slot at {address:#X}"
            );
        }
    }

    #[test]
    fn a_failing_flash_write_is_reported() {
        let mut flash = MockFlash::new();
        flash.fail_write_at = Some(OTA_1_OFFSET);
        let mut writer = new_writer(flash);
        writer.erase_slot().unwrap();
        assert_eq!(
            writer.write_block(0, &[0u8; 64]),
            Err(FirmwareError::WriteFailed)
        );
    }

    #[test]
    fn no_writes_are_accepted_after_verification() {
        let image = esp_image(EXPECTED_CHIP_ID, 100);
        let mut writer = new_writer(MockFlash::new());
        stage(&mut writer, &image, 48).unwrap();
        assert_eq!(
            writer.write_block(image.len() as u32, &[0u8; 4]),
            Err(FirmwareError::WriteFailed)
        );
    }

    #[test]
    fn bootloader_fallback_never_erases_the_executing_slot() {
        // IDF 5.5.1 can fail the preferred image and fall back WITHOUT
        // rewriting valid, non-erased otadata. Exercise both directions,
        // erased metadata, and a restart after activation without a reset.
        for actual in 0..2 {
            for preferred_seq in [None, Some(1), Some(2)] {
                let mut flash = match preferred_seq {
                    Some(seq) => MockFlash::with_otadata(seq, 0),
                    None => MockFlash::new(),
                };
                flash.running = Ok(actual);
                let base = ota_slot_offset(actual) as usize;
                flash.data[base..base + OTA_SLOT_SIZE as usize].fill(0xA5);
                let mut writer = new_writer(flash);
                assert_eq!(writer.running_slot(), actual);
                assert_eq!(writer.target_slot(), 1 - actual);
                let image = esp_image(EXPECTED_CHIP_ID, 8192);
                for _ in 0..2 {
                    stage(&mut writer, &image, 47).unwrap();
                    writer.stage_activation().unwrap();
                }
                assert!(
                    writer.flash.data[base..base + OTA_SLOT_SIZE as usize]
                        .iter()
                        .all(|byte| *byte == 0xA5)
                );
                for address in &writer.flash.erased {
                    assert!(!(*address >= base as u32 && *address < base as u32 + OTA_SLOT_SIZE));
                }
                for (address, _) in &writer.flash.writes {
                    assert!(!(*address >= base as u32 && *address < base as u32 + OTA_SLOT_SIZE));
                }
                assert_eq!(
                    writer.read_otadata().unwrap().active_slot(),
                    Some(1 - actual)
                );
            }
        }
    }

    #[test]
    fn missing_evidence_defaults_to_typed_failure_before_any_flash_access() {
        struct NoEvidence;
        impl OtaFlash for NoEvidence {
            fn layout(&self) -> &'static OtaLayout {
                &LAYOUT
            }

            fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), FirmwareError> {
                panic!("must fail before flash access");
            }
            fn write(&mut self, _: u32, _: &[u8]) -> Result<(), FirmwareError> {
                panic!("must never write");
            }
            fn erase_sector(&mut self, _: u32) -> Result<(), FirmwareError> {
                panic!("must never erase");
            }
        }
        assert!(matches!(
            EspFirmwareWriter::new(NoEvidence, never_resets),
            Err(OtaInitError::RunningImage(RunningImageError::Unavailable))
        ));
        // Known slot, but the default without the chip's revisions.
        struct NoRevisions(MockFlash);
        impl OtaFlash for NoRevisions {
            fn layout(&self) -> &'static OtaLayout {
                &LAYOUT
            }
            fn running_slot(&mut self) -> Result<u8, RunningImageError> {
                Ok(0)
            }
            fn read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), FirmwareError> {
                self.0.read(address, buffer)
            }
            fn write(&mut self, _: u32, _: &[u8]) -> Result<(), FirmwareError> {
                panic!("must never write");
            }
            fn erase_sector(&mut self, _: u32) -> Result<(), FirmwareError> {
                panic!("must never erase");
            }
        }
        assert!(matches!(
            EspFirmwareWriter::new(NoRevisions(MockFlash::new()), never_resets),
            Err(OtaInitError::Flash(_))
        ));
        let mut flash = MockFlash::new();
        flash.running = Ok(2);
        assert!(matches!(
            EspFirmwareWriter::new(flash, never_resets),
            Err(OtaInitError::RunningImage(
                RunningImageError::OutsideOtaSlots
            ))
        ));
    }

    #[test]
    fn lost_or_changed_running_evidence_fails_closed() {
        for evidence in [Err(RunningImageError::Unavailable), Ok(1)] {
            let mut writer = new_writer(MockFlash::new());
            writer.flash.running = evidence;
            assert_eq!(writer.erase_slot(), Err(FirmwareError::HardwareError));
            assert_eq!(
                writer.write_block(0, &[0; 4]),
                Err(FirmwareError::WriteFailed)
            );
            assert!(writer.flash.erased.is_empty());
            assert!(writer.flash.writes.is_empty());

            let mut writer = new_writer(MockFlash::new());
            stage(&mut writer, &esp_image(EXPECTED_CHIP_ID, 4), 48).unwrap();
            let erases = writer.flash.erased.len();
            let writes = writer.flash.writes.len();
            writer.flash.running = evidence;
            assert_eq!(
                writer.stage_activation(),
                Err(FirmwareError::ActivateFailed)
            );
            assert_eq!(writer.flash.erased.len(), erases);
            assert_eq!(writer.flash.writes.len(), writes);
        }
    }

    #[test]
    fn original_public_repro_cannot_verify_or_activate() {
        let mut image = vec![0; HEADER_SIZE + DIGEST_SIZE];
        image[0] = IMAGE_MAGIC;
        image[1] = 17;
        image[12..14].copy_from_slice(&EXPECTED_CHIP_ID.to_le_bytes());
        image[23] = 1;
        rehash(&mut image);
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            stage(&mut writer, &image, 48),
            Err(FirmwareError::VerifyFailed)
        );
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed)
        );
        assert_eq!(writer.read_otadata().unwrap().active_slot(), None);
        assert!(
            writer
                .flash
                .erased
                .iter()
                .all(|address| *address >= OTA_1_OFFSET)
        );
    }

    #[test]
    fn hash_correct_but_checksum_invalid_cannot_activate() {
        let mut image = esp_image(EXPECTED_CHIP_ID, 64);
        let checksum = image.len() - DIGEST_SIZE - 1;
        image[checksum] ^= 1;
        rehash(&mut image);
        let mut writer = new_writer(MockFlash::new());
        assert_eq!(
            stage(&mut writer, &image, 47),
            Err(FirmwareError::VerifyFailed)
        );
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed)
        );
        assert_eq!(writer.read_otadata().unwrap().active_slot(), None);
    }

    #[test]
    fn activation_rechecks_flash_integrity_after_verification() {
        let image = esp_image(EXPECTED_CHIP_ID, 64);
        let mut writer = new_writer(MockFlash::new());
        stage(&mut writer, &image, 48).unwrap();
        writer.flash.data[OTA_1_OFFSET as usize + 300] ^= 1;
        assert_eq!(writer.stage_activation(), Err(FirmwareError::VerifyFailed));
        assert_eq!(writer.read_otadata().unwrap().active_slot(), None);
    }

    #[test]
    fn partial_final_word_is_padded_but_not_accepted_as_an_image() {
        let mut writer = new_writer(MockFlash::new());
        writer.erase_slot().unwrap();
        writer.write_block(0, &[1, 2, 3]).unwrap();
        assert!(writer.flash.writes.is_empty());
        assert_eq!(writer.verify(3, None), Err(FirmwareError::VerifyFailed));
        // The padded word was programmed, then discarded with the refusal.
        assert_eq!(writer.flash.writes, vec![(OTA_1_OFFSET, 4)]);
        assert_header_erased(&writer.flash);
        assert_eq!(
            writer.stage_activation(),
            Err(FirmwareError::ActivateFailed)
        );
    }

    /// Stage and activate an image from `running`, then "reset" into it.
    fn upgraded_flash(running: u8) -> MockFlash {
        let mut flash = MockFlash::with_otadata(running as u32 + 1, 0);
        flash.running = Ok(running);
        let mut writer = new_writer(flash);
        stage(&mut writer, &esp_image(EXPECTED_CHIP_ID, 1024), 64).unwrap();
        writer.stage_activation().unwrap();
        let mut flash = writer.flash;
        assert_eq!(
            read_otadata(&mut flash)
                .unwrap()
                .active_entry()
                .unwrap()
                .1
                .state,
            crate::otadata::STATE_NEW,
            "staged images start unconfirmed"
        );
        flash.running = Ok(1 - running);
        flash.erased.clear();
        flash.writes.clear();
        flash
    }

    fn assert_no_slot_access(flash: &MockFlash) {
        let in_slot = |address: u32| {
            (OTA_0_OFFSET..OTA_0_OFFSET + OTA_SLOT_SIZE).contains(&address)
                || (OTA_1_OFFSET..OTA_1_OFFSET + OTA_SLOT_SIZE).contains(&address)
        };
        assert!(flash.erased.iter().all(|address| !in_slot(*address)));
        assert!(flash.writes.iter().all(|(address, _)| !in_slot(*address)));
    }

    #[test]
    fn confirmed_boot_never_writes_otadata() {
        for flash in [MockFlash::new(), MockFlash::with_otadata(1, 0)] {
            let mut flash = flash;
            assert_eq!(check_boot(&mut flash), Ok(BootCheck::Confirmed));
            assert_eq!(confirm_boot(&mut flash), Ok(false));
            assert_eq!(roll_back(&mut flash), Ok(None));
            assert!(flash.erased.is_empty() && flash.writes.is_empty());
        }
    }

    #[test]
    fn upgraded_image_is_pending_until_confirmed() {
        for running in 0..2 {
            let mut flash = upgraded_flash(running);
            let new_slot = 1 - running;
            assert_eq!(
                check_boot(&mut flash),
                Ok(BootCheck::PendingVerify { slot: new_slot })
            );
            assert!(flash.erased.is_empty(), "the boot mark needs no erase");
            assert_eq!(flash.writes.len(), 1);

            // The previous image is the rollback target: no staging over it.
            let mut writer = new_writer(flash);
            assert_eq!(writer.erase_slot(), Err(FirmwareError::HardwareError));
            let mut flash = writer.flash;

            assert_eq!(confirm_boot(&mut flash), Ok(true));
            let data = read_otadata(&mut flash).unwrap();
            let (_, entry) = data.active_entry().unwrap();
            assert_eq!(entry.state, STATE_VALID);
            assert_eq!(entry.slot(), Some(new_slot));
            assert_eq!(confirm_boot(&mut flash), Ok(false), "idempotent");

            // Later boots are plain confirmed boots, and OTA works again.
            assert_eq!(check_boot(&mut flash), Ok(BootCheck::Confirmed));
            assert_eq!(roll_back(&mut flash), Ok(None));
            assert_no_slot_access(&flash);
            let mut writer = new_writer(flash);
            assert_eq!(writer.erase_slot(), Ok(()));
        }
    }

    /// The path of a product without a policy of its own: the shared OTA
    /// client confirms through the writer.
    #[test]
    fn the_writer_confirms_the_running_image() {
        let mut writer = new_writer(MockFlash::new());
        stage(&mut writer, &esp_image(EXPECTED_CHIP_ID, 4), 48).unwrap();
        writer.stage_activation().unwrap();
        let mut flash = writer.flash;
        flash.running = Ok(1);
        assert!(matches!(
            check_boot(&mut flash),
            Ok(BootCheck::PendingVerify { .. })
        ));

        let mut writer = new_writer(flash);
        let sector = otadata_sector_offset(
            read_otadata(&mut writer.flash)
                .unwrap()
                .active_sector()
                .unwrap(),
        );
        writer.flash.fail_erase_at = Some(sector);
        assert_eq!(writer.confirm_image(), Err(FirmwareError::EraseFailed));
        writer.flash.fail_erase_at = None;
        assert_eq!(writer.confirm_image(), Ok(()));
        let erases = writer.flash.erased.len();
        assert_eq!(writer.confirm_image(), Ok(()), "again: nothing to do");
        assert_eq!(writer.flash.erased.len(), erases);

        // The next reset keeps the image.
        assert_eq!(check_boot(&mut writer.flash), Ok(BootCheck::Confirmed));

        writer.flash.running = Err(RunningImageError::Unavailable);
        assert_eq!(writer.confirm_image(), Err(FirmwareError::HardwareError));
    }

    #[test]
    fn unconfirmed_image_rolls_back_on_the_next_boot() {
        for running in 0..2 {
            let mut flash = upgraded_flash(running);
            let previous = flash
                .slice(ota_slot_offset(running), OTA_SLOT_SIZE as usize)
                .to_vec();
            assert!(matches!(
                check_boot(&mut flash),
                Ok(BootCheck::PendingVerify { .. })
            ));
            // Reset without confirmation (crash, watchdog, power loss).
            assert_eq!(
                check_boot(&mut flash),
                Ok(BootCheck::RolledBack { slot: running })
            );
            let data = read_otadata(&mut flash).unwrap();
            assert_eq!(data.active_slot(), Some(running));
            assert!(
                data.entries
                    .iter()
                    .any(|entry| entry.state == crate::otadata::STATE_ABORTED),
                "the abandoned entry is recorded as aborted"
            );
            assert_eq!(
                flash.slice(ota_slot_offset(running), OTA_SLOT_SIZE as usize),
                previous.as_slice()
            );
            assert_no_slot_access(&flash);

            // The bootloader starts the previous image, which is confirmed.
            flash.running = Ok(running);
            assert_eq!(check_boot(&mut flash), Ok(BootCheck::Confirmed));
            let mut writer = new_writer(flash);
            assert_eq!(writer.erase_slot(), Ok(()));
        }
    }

    #[test]
    fn confirmation_deadline_rolls_back_the_running_image() {
        let mut flash = upgraded_flash(0);
        assert!(matches!(
            check_boot(&mut flash),
            Ok(BootCheck::PendingVerify { slot: 1 })
        ));
        assert_eq!(roll_back(&mut flash), Ok(Some(0)));
        assert_eq!(read_otadata(&mut flash).unwrap().active_slot(), Some(0));
        assert_eq!(
            confirm_boot(&mut flash),
            Ok(false),
            "nothing left to confirm"
        );
        assert_no_slot_access(&flash);
    }

    #[test]
    fn bootloader_fallback_from_a_new_image_records_the_running_slot() {
        let mut flash = upgraded_flash(0);
        // The new slot-1 image failed bootloader validation; slot 0 runs.
        flash.running = Ok(0);
        assert_eq!(
            check_boot(&mut flash),
            Ok(BootCheck::FallbackRecorded { slot: 0 })
        );
        let data = read_otadata(&mut flash).unwrap();
        assert_eq!(data.active_slot(), Some(0));
        assert_eq!(data.active_entry().unwrap().1.state, STATE_VALID);
        assert_eq!(check_boot(&mut flash), Ok(BootCheck::Confirmed));
    }

    #[test]
    fn boot_check_requires_running_image_evidence_and_the_partition_table() {
        let mut flash = upgraded_flash(0);
        flash.running = Err(RunningImageError::Unavailable);
        assert_eq!(
            check_boot(&mut flash),
            Err(BootCheckError::RunningImage(RunningImageError::Unavailable))
        );
        flash.running = Ok(1);
        flash.data[PARTITION_TABLE_OFFSET as usize] ^= 0xFF;
        assert_eq!(
            check_boot(&mut flash),
            Err(BootCheckError::Flash(FirmwareError::HardwareError))
        );
        assert!(flash.erased.is_empty() && flash.writes.is_empty());
    }

    /// Explicit opt-in, never silently passes without a real generated file:
    /// ESP_OTA_TEST_IMAGE=/path/to/espflash-save-image.app.bin cargo test ... \
    ///   generated_application_image -- --ignored --nocapture
    #[test]
    #[ignore = "requires ESP_OTA_TEST_IMAGE: real espflash-generated application binary"]
    fn generated_application_image() {
        let path = std::env::var("ESP_OTA_TEST_IMAGE").expect("set ESP_OTA_TEST_IMAGE");
        let image = std::fs::read(&path).expect("read actual application image");
        for actual in 0..2 {
            let mut flash = MockFlash::with_otadata((2 - actual) as u32, 0);
            flash.running = Ok(actual);
            let mut writer = new_writer(flash);
            stage(&mut writer, &image, 48).expect("real image verifies");
            writer.stage_activation().expect("real image activates");
            assert_eq!(
                writer.flash.slice(ota_slot_offset(1 - actual), image.len()),
                image
            );
        }
        println!(
            "verified and activated {} bytes in both slots: {path}",
            image.len()
        );
    }

    /// Feature `signed`: the ESP image in a signed MCUboot envelope.
    #[cfg(feature = "signed")]
    mod signed {
        use super::*;
        use crate::signed::{SignedEspWriter, TRAILER_CAPACITY, signed_writer};
        use mcuboot_image::{ImageVersion, KeySet, TrustedKey};
        use p256::ecdsa::signature::hazmat::PrehashSigner;
        use p256::ecdsa::{Signature, SigningKey};

        fn signing_key(seed: u8) -> SigningKey {
            SigningKey::from_bytes(&sha256(&[seed]).into()).unwrap()
        }

        fn trusted(key: &SigningKey) -> KeySet {
            let point = key.verifying_key().to_encoded_point(false);
            let xy: [u8; 64] = point.as_bytes()[1..].try_into().unwrap();
            KeySet::new(Box::leak(Box::new([TrustedKey::new(xy)])))
        }

        /// `imgtool sign --header-size 0x20 --pad-header` around `image`.
        fn envelope(image: &[u8], version: (u8, u8, u16), key: &SigningKey) -> Vec<u8> {
            let mut out = Vec::new();
            out.extend_from_slice(&0x96F3_B83Du32.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes()); // load_addr
            out.extend_from_slice(&0x20u16.to_le_bytes()); // hdr_size
            out.extend_from_slice(&0u16.to_le_bytes()); // protect_tlv_size
            out.extend_from_slice(&(image.len() as u32).to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes()); // flags
            out.extend_from_slice(&[version.0, version.1]);
            out.extend_from_slice(&version.2.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes()); // build
            out.extend_from_slice(&0u32.to_le_bytes()); // pad
            out.extend_from_slice(image);
            let digest = sha256(&out);
            let signature: Signature = key.sign_prehash(&digest).unwrap();
            let der = signature.to_der();
            let key_hash = trusted(key).iter().next().unwrap().key_hash();
            let mut tlvs = Vec::new();
            for (kind, value) in [
                (0x10u16, &digest[..]),
                (0x01, &key_hash[..]),
                (0x22, der.as_bytes()),
            ] {
                tlvs.extend_from_slice(&kind.to_le_bytes());
                tlvs.extend_from_slice(&(value.len() as u16).to_le_bytes());
                tlvs.extend_from_slice(value);
            }
            out.extend_from_slice(&0x6907u16.to_le_bytes());
            out.extend_from_slice(&((tlvs.len() + 4) as u16).to_le_bytes());
            out.extend_from_slice(&tlvs);
            out
        }

        fn signed(keys: KeySet, running: (u8, u8, u16)) -> SignedEspWriter<MockFlash> {
            let running = ImageVersion::new(running.0, running.1, running.2, 0);
            signed_writer(MockFlash::with_otadata(1, 0), never_resets, keys, running)
                .expect("writer")
        }

        fn download(writer: &mut SignedEspWriter<MockFlash>, data: &[u8], block: usize) {
            writer.erase_slot().unwrap();
            let mut offset = 0;
            for chunk in data.chunks(block) {
                writer.write_block(offset, chunk).unwrap();
                offset += chunk.len() as u32;
            }
        }

        #[test]
        fn signed_envelope_stages_the_esp_image_and_activates() {
            let key = signing_key(1);
            let image = esp_image(EXPECTED_CHIP_ID, 3001);
            let file = envelope(&image, (1, 2, 0), &key);
            for block in [48, 7, 64] {
                let mut writer = signed(trusted(&key), (1, 1, 9));
                download(&mut writer, &file, block);
                assert_eq!(writer.activate(), Err(FirmwareError::ActivateFailed));
                writer.verify(file.len() as u32, None).unwrap();
                let base = ota_slot_offset(writer.inner().target_slot()) as usize;
                let flash = &writer.inner().flash;
                assert_eq!(&flash.data[base..base + image.len()], &image[..]);
                // Activation reaches the platform writer: it selects the slot
                // and resets.
                let reset = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let _ = writer.activate();
                }));
                assert!(reset.is_err(), "activation must reset");
                let selected = read_otadata(&mut writer.inner_mut().flash).unwrap();
                assert_eq!(selected.active_slot(), Some(writer.inner().target_slot()));
            }
        }

        #[test]
        fn unsigned_foreign_tampered_and_older_images_are_refused() {
            let key = signing_key(1);
            let image = esp_image(EXPECTED_CHIP_ID, 2000);

            // A bare ESP image (no envelope) fails at its first 32 bytes,
            // before anything is staged.
            let mut bare = signed(trusted(&key), (1, 0, 0));
            bare.erase_slot().unwrap();
            assert_eq!(
                bare.write_block(0, &image[..64]),
                Err(FirmwareError::VerifyFailed)
            );
            assert_eq!(bare.inner().bytes_written(), 0);

            // Signed by another key.
            let foreign = envelope(&image, (2, 0, 0), &signing_key(2));
            let mut writer = signed(trusted(&key), (1, 0, 0));
            download(&mut writer, &foreign, 64);
            assert_eq!(
                writer.verify(foreign.len() as u32, None),
                Err(FirmwareError::VerifyFailed)
            );
            assert_eq!(writer.activate(), Err(FirmwareError::ActivateFailed));
            // The ESP-valid but unsigned-by-us image is not left bootable.
            assert_header_erased(&writer.inner().flash);
            assert_eq!(
                read_otadata(&mut writer.inner_mut().flash)
                    .unwrap()
                    .active_slot(),
                Some(0)
            );

            // Older than the running image.
            let older = envelope(&image, (1, 0, 0), &key);
            let mut writer = signed(trusted(&key), (1, 0, 1));
            download(&mut writer, &older, 64);
            assert_eq!(
                writer.verify(older.len() as u32, None),
                Err(FirmwareError::VerifyFailed)
            );
            assert_header_erased(&writer.inner().flash);

            // A correctly re-hashed ESP image whose envelope signature no
            // longer matches: the ESP check passes, the envelope fails.
            let mut file = envelope(&image, (2, 0, 0), &key);
            file[0x20 + 100] ^= 1;
            rehash(&mut file[0x20..0x20 + image.len()]);
            let mut writer = signed(trusted(&key), (1, 0, 0));
            download(&mut writer, &file, 64);
            assert_eq!(
                writer.verify(file.len() as u32, None),
                Err(FirmwareError::VerifyFailed)
            );

            // A signed envelope around a broken ESP image: the ESP check
            // fails first.
            let mut broken = image.clone();
            broken[100] ^= 1;
            let file = envelope(&broken, (2, 0, 0), &key);
            let mut writer = signed(trusted(&key), (1, 0, 0));
            download(&mut writer, &file, 64);
            assert_eq!(
                writer.verify(file.len() as u32, None),
                Err(FirmwareError::VerifyFailed)
            );
        }

        #[test]
        fn a_writer_without_a_key_is_refused_at_the_start() {
            let writer = signed_writer(
                MockFlash::with_otadata(1, 0),
                never_resets,
                KeySet::new(&[]),
                ImageVersion::new(1, 0, 0, 0),
            );
            assert!(matches!(writer, Err(OtaInitError::NoTrustedKey)));
        }

        #[test]
        fn read_back_is_limited_to_the_verified_image() {
            use mcuboot_image::StagedImage;
            let image = esp_image(EXPECTED_CHIP_ID, 500);
            let mut inner = new_writer(MockFlash::with_otadata(1, 0));
            let mut byte = [0u8; 1];
            assert_eq!(
                inner.read_staged(0, &mut byte),
                Err(FirmwareError::OutOfRange)
            );
            stage(&mut inner, &image, 64).unwrap();
            inner
                .read_staged(image.len() as u32 - 1, &mut byte)
                .unwrap();
            assert_eq!(byte[0], *image.last().unwrap());
            assert_eq!(
                inner.read_staged(image.len() as u32, &mut byte),
                Err(FirmwareError::OutOfRange)
            );
            // An ECDSA P-256 envelope's TLVs fit the RAM trailer.
            let file = envelope(&image, (1, 0, 0), &signing_key(1));
            assert!(file.len() - 0x20 - image.len() <= TRAILER_CAPACITY);
        }
    }
}

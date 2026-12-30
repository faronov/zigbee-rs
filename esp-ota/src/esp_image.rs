//! Validation of unsigned, plaintext ESP-IDF application images.
//!
//! Format and compatibility rules follow ESP-IDF v5.5.1
//! `components/bootloader_support/src/{esp_image_format,bootloader_common_loader}.c`
//! and the C6/H2/C5 `soc.h` memory ranges; ESP-IDF v6.1.1 for the ESP32-S31
//! (`soc.h`, `ext_mem_defs.h`). Each chip's address map is a [`ChipMap`], the
//! same table as `partitions/esp_app_image.py`. This checks structure, segment bounds,
//! mapping alignment, application descriptor, revisions, XOR checksum and the
//! appended SHA-256. It is NOT signature verification, anti-rollback enforcement,
//! or proof that the program will run correctly. Signed/encrypted OTA payloads
//! and trailing data are not supported.

pub const HEADER_SIZE: usize = 24;
pub const DIGEST_SIZE: usize = 32;
pub const IMAGE_MAGIC: u8 = 0xE9;
pub const CHIP_ID_ESP32C6: u16 = 0x000D;
pub const CHIP_ID_ESP32H2: u16 = 0x0010;
/// ESP-IDF v5.5.1 `esp_app_format.h` `ESP_CHIP_ID_ESP32C5`.
pub const CHIP_ID_ESP32C5: u16 = 0x0017;
/// ESP-IDF v6.1.1 `esp_app_format.h` `ESP_CHIP_ID_ESP32S31`.
pub const CHIP_ID_ESP32S31: u16 = 0x0020;
pub const MAX_SEGMENTS: usize = 16;
pub const SEGMENT_HEADER_SIZE: usize = 8;
pub const APP_DESC_SIZE: usize = 256;
pub const APP_DESC_MAGIC: u32 = 0xABCD_5432;

#[cfg(feature = "esp32c6")]
pub const EXPECTED_CHIP_ID: u16 = CHIP_ID_ESP32C6;
#[cfg(feature = "esp32h2")]
pub const EXPECTED_CHIP_ID: u16 = CHIP_ID_ESP32H2;
#[cfg(feature = "esp32c5")]
pub const EXPECTED_CHIP_ID: u16 = CHIP_ID_ESP32C5;
#[cfg(feature = "esp32s31")]
pub const EXPECTED_CHIP_ID: u16 = CHIP_ID_ESP32S31;

/// Address map of one chip, as the second-stage bootloader checks it: the
/// Rust mirror of `ChipMap` in `partitions/esp_app_image.py` (without the
/// bootloader offset, which only the flashing tools need).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipMap {
    pub chip_id: u16,
    /// Virtual base of flash-mapped segments (SOC_MMU_FLASH_VADDR_BASE /
    /// SOC_MMU_IBUS_VADDR_BASE; instruction and data share it).
    pub flash_vaddr: u32,
    /// MMU entries (SOC_MMU_ENTRY_NUM): the mapped window is page size x this.
    pub mmu_entries: u32,
    /// Mappable flash pages (SOC_MMU_(FLASH_)MAX_PADDR_PAGE_NUM).
    pub flash_pages: u32,
    /// Loadable RAM, `[start, end)`: SOC_DRAM_LOW..SOC_DRAM_HIGH.
    pub ram: (u32, u32),
    /// Loadable RTC/LP RAM, `[start, end)`: SOC_RTC_DRAM_LOW..SOC_RTC_DRAM_HIGH.
    pub rtc_ram: (u32, u32),
}

impl ChipMap {
    /// Whether `load` is in the flash-mapped window for `page_size` pages.
    pub const fn mapped(&self, load: u32, page_size: u32) -> bool {
        load >= self.flash_vaddr && load - self.flash_vaddr < page_size * self.mmu_entries
    }
}

/// ESP-IDF v5.5.1 `soc.h` / `ext_mem_defs.h`.
pub const ESP32C6_MAP: ChipMap = ChipMap {
    chip_id: CHIP_ID_ESP32C6,
    flash_vaddr: 0x4200_0000,
    mmu_entries: 256,
    flash_pages: 256,
    ram: (0x4080_0000, 0x4088_0000),
    rtc_ram: (0x5000_0000, 0x5000_4000),
};
/// ESP-IDF v5.5.1 `soc.h` / `ext_mem_defs.h`.
pub const ESP32H2_MAP: ChipMap = ChipMap {
    chip_id: CHIP_ID_ESP32H2,
    flash_vaddr: 0x4200_0000,
    mmu_entries: 256,
    flash_pages: 256,
    ram: (0x4080_0000, 0x4085_0000),
    rtc_ram: (0x5000_0000, 0x5000_1000),
};
/// ESP-IDF v5.5.1 `soc/esp32c5/include/soc/soc.h`: SOC_DRAM_HIGH,
/// SOC_RTC_DRAM_HIGH. The C5 flash-mapped window (SOC_IROM_HIGH 0x4400_0000,
/// 512 entries) is wider than the 256-entry rule kept here as a
/// conservative bound (it covers the whole 4 MiB layout), as in the Python
/// map.
pub const ESP32C5_MAP: ChipMap = ChipMap {
    chip_id: CHIP_ID_ESP32C5,
    flash_vaddr: 0x4200_0000,
    mmu_entries: 256,
    flash_pages: 256,
    ram: (0x4080_0000, 0x4086_0000),
    rtc_ram: (0x5000_0000, 0x5000_4000),
};
/// ESP-IDF v6.1.1 `soc/esp32s31/include/soc/soc.h` (SOC_DRAM_*,
/// SOC_RTC_DRAM_*) and `ext_mem_defs.h` (SOC_MMU_FLASH_VADDR_BASE,
/// SOC_MMU_ENTRY_NUM, SOC_MMU_FLASH_MAX_PADDR_PAGE_NUM). The PSRAM window
/// (0x5000_0000) is not a load address: these images keep no segment in
/// PSRAM.
pub const ESP32S31_MAP: ChipMap = ChipMap {
    chip_id: CHIP_ID_ESP32S31,
    flash_vaddr: 0x4000_0000,
    mmu_entries: 1024,
    flash_pages: 32768,
    ram: (0x2F00_0000, 0x2F08_0000),
    rtc_ram: (0x2E00_0000, 0x2E00_8000),
};

/// The address map of `chip_id`. The C5 and S31 maps are compiled into their
/// own images (and host tests) only, so the C6/H2 code is unchanged.
pub const fn chip_map(chip_id: u16) -> Option<ChipMap> {
    match chip_id {
        CHIP_ID_ESP32C6 => Some(ESP32C6_MAP),
        CHIP_ID_ESP32H2 => Some(ESP32H2_MAP),
        #[cfg(any(test, feature = "esp32c5"))]
        CHIP_ID_ESP32C5 => Some(ESP32C5_MAP),
        #[cfg(any(test, feature = "esp32s31"))]
        CHIP_ID_ESP32S31 => Some(ESP32S31_MAP),
        _ => None,
    }
}

/// Actual hardware revision information, not the update's claimed revisions.
/// Revision encoding is `major * 100 + minor`, as in ESP-IDF.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageCompatibility {
    pub chip_id: u16,
    pub chip_revision: u16,
    pub efuse_block_revision: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageError {
    TooSmall,
    BadMagic,
    ChipMismatch { found: u16 },
    NoAppendedHash,
    NoSegments,
    TooManySegments,
    SegmentBounds,
    SegmentLength,
    LoadAddress,
    OverlappingSegments,
    MappingAlignment,
    EntryAddress,
    AppDescriptor,
    UnsupportedMmuPageSize,
    ChipRevision,
    EfuseBlockRevision,
    UnsupportedSecureVersion,
    ImageLength,
    Checksum,
    Hash,
}

/// Preserve flash I/O errors separately from malformed-image errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageReadError<E> {
    Read(E),
    Image(ImageError),
}

impl<E> From<ImageError> for ImageReadError<E> {
    fn from(value: ImageError) -> Self {
        Self::Image(value)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EspImageHeader {
    pub segment_count: u8,
    pub chip_id: u16,
    pub hash_appended: bool,
    pub entry_addr: u32,
    pub min_chip_revision: u16,
    pub max_chip_revision: u16,
}

fn u16_at(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap())
}

fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}

impl EspImageHeader {
    /// Parse only the header. A successful parse is NOT image validation.
    pub fn parse(header: &[u8; HEADER_SIZE], expected_chip_id: u16) -> Result<Self, ImageError> {
        if header[0] != IMAGE_MAGIC {
            return Err(ImageError::BadMagic);
        }
        if header[1] == 0 {
            return Err(ImageError::NoSegments);
        }
        if header[1] as usize > MAX_SEGMENTS {
            return Err(ImageError::TooManySegments);
        }
        let chip_id = u16_at(header, 12);
        if chip_id != expected_chip_id {
            return Err(ImageError::ChipMismatch { found: chip_id });
        }
        if header[23] != 1 {
            return Err(ImageError::NoAppendedHash);
        }
        Ok(Self {
            segment_count: header[1],
            chip_id,
            hash_appended: true,
            entry_addr: u32_at(header, 4),
            // IDF 5.5.1 uses the full revision, not deprecated byte 14.
            min_chip_revision: u16_at(header, 15),
            max_chip_revision: u16_at(header, 17),
        })
    }
}

pub const MIN_IMAGE_SIZE: u32 =
    ((HEADER_SIZE + SEGMENT_HEADER_SIZE + APP_DESC_SIZE + 16 + DIGEST_SIZE) & !15) as u32;

/// Candidate hash range only; call [`verify_image`] to establish the actual
/// image end by walking the segments and checksum trailer.
pub fn hashed_range(size: u32) -> Result<(u32, u32), ImageError> {
    if size < MIN_IMAGE_SIZE {
        return Err(ImageError::TooSmall);
    }
    Ok((0, size - DIGEST_SIZE as u32))
}

fn revision_allowed(actual: u16, min: u16, max: u16) -> bool {
    // IDF IS_FIELD_SET excludes both zero and 0xffff for the maximum.
    // Conservatively enforce max even on chips with an eFuse override.
    actual >= min && (max == 0 || max == u16::MAX || actual <= max)
}

#[derive(Clone, Copy, Default)]
struct Segment {
    start: u32,
    end: u32,
    data_offset: u32,
    mapped: bool,
}

/// Validate an entire staged application, reading offsets relative to its
/// beginning. `partition_offset` is its real physical flash offset.
///
/// Bounded memory (no allocation), at most 16 segments. Every read stays within
/// `size`; lengths and the hash position come from parsed structure, never
/// simply "the last 32 bytes". Standard espflash zero-address padding segments
/// and IDF zero-length segments are supported.
///
/// [`ImageCheck`] runs to completion; a caller that must keep servicing
/// something else (the NCP's host link) steps it instead.
pub fn verify_image<E>(
    size: u32,
    partition_offset: u32,
    compatibility: ImageCompatibility,
    mut read: impl FnMut(u32, &mut [u8]) -> Result<(), E>,
) -> Result<[u8; DIGEST_SIZE], ImageReadError<E>> {
    let mut check = ImageCheck::new(size, partition_offset, compatibility)?;
    loop {
        if let Some(digest) = check.step(u32::MAX, &mut read)? {
            return Ok(digest);
        }
    }
}

/// Where an [`ImageCheck`] is.
#[derive(Clone, Copy)]
enum Walk {
    /// Nothing read yet.
    Header,
    /// Before the header of segment `index`.
    SegmentHeader,
    /// In the current segment's data, which ends at `end`.
    SegmentData { end: u32 },
    /// Finished: the image's digest.
    Done([u8; DIGEST_SIZE]),
}

/// [`verify_image`] in steps of bounded work ([`ImageCheck::step`]): the
/// same checks in the same order, on the same reads, for a caller that
/// must not stop servicing its other duties for the whole image.
pub struct ImageCheck {
    partition_offset: u32,
    hash_end: u32,
    compatibility: ImageCompatibility,
    walk: Walk,
    header: Option<EspImageHeader>,
    chip: Option<ChipMap>,
    hasher: crate::sha256::Sha256,
    checksum: u8,
    cursor: u32,
    index: usize,
    page_size: u32,
    segments: [Segment; MAX_SEGMENTS],
    entry_found: bool,
}

impl ImageCheck {
    /// A check of the `size` bytes at `partition_offset`.
    pub fn new(
        size: u32,
        partition_offset: u32,
        compatibility: ImageCompatibility,
    ) -> Result<Self, ImageError> {
        let (_, hash_end) = hashed_range(size)?;
        partition_offset
            .checked_add(size)
            .ok_or(ImageError::ImageLength)?;
        Ok(Self {
            partition_offset,
            hash_end,
            compatibility,
            walk: Walk::Header,
            header: None,
            chip: None,
            hasher: crate::sha256::Sha256::new(),
            checksum: 0xEF,
            cursor: HEADER_SIZE as u32,
            index: 0,
            page_size: 0,
            segments: [Segment::default(); MAX_SEGMENTS],
            entry_found: false,
        })
    }

    /// Image bytes hashed so far (progress).
    pub fn position(&self) -> u32 {
        self.cursor
    }

    /// Continue for about `budget` bytes of segment data (headers and the
    /// trailer do not count; at least one read per call): the image's
    /// digest once the whole image verified, `None` while it continues.
    /// After an error the check is over.
    pub fn step<E>(
        &mut self,
        budget: u32,
        read: &mut impl FnMut(u32, &mut [u8]) -> Result<(), E>,
    ) -> Result<Option<[u8; DIGEST_SIZE]>, ImageReadError<E>> {
        let mut left = budget;
        loop {
            match self.walk {
                Walk::Done(digest) => return Ok(Some(digest)),
                Walk::Header => self.read_header(read)?,
                Walk::SegmentHeader => {
                    let count = self.header.map_or(0, |h| h.segment_count) as usize;
                    if self.index < count {
                        self.read_segment_header(read)?;
                    } else {
                        let digest = self.finish(read)?;
                        self.walk = Walk::Done(digest);
                        return Ok(Some(digest));
                    }
                }
                Walk::SegmentData { end } => {
                    if self.cursor >= end {
                        self.index += 1;
                        self.walk = Walk::SegmentHeader;
                        continue;
                    }
                    if left == 0 {
                        return Ok(None);
                    }
                    let mut buffer = [0; 256];
                    let take = (end - self.cursor).min(buffer.len() as u32).min(left) as usize;
                    read(self.cursor, &mut buffer[..take]).map_err(ImageReadError::Read)?;
                    for byte in &buffer[..take] {
                        self.checksum ^= byte;
                    }
                    self.hasher.update(&buffer[..take]);
                    self.cursor += take as u32;
                    left -= take as u32;
                }
            }
        }
    }

    fn read_header<E>(
        &mut self,
        read: &mut impl FnMut(u32, &mut [u8]) -> Result<(), E>,
    ) -> Result<(), ImageReadError<E>> {
        let mut raw_header = [0; HEADER_SIZE];
        read(0, &mut raw_header).map_err(ImageReadError::Read)?;
        let header = EspImageHeader::parse(&raw_header, self.compatibility.chip_id)?;
        let Some(chip) = chip_map(header.chip_id) else {
            return Err(ImageError::ChipMismatch {
                found: header.chip_id,
            }
            .into());
        };
        if !revision_allowed(
            self.compatibility.chip_revision,
            header.min_chip_revision,
            header.max_chip_revision,
        ) {
            return Err(ImageError::ChipRevision.into());
        }
        self.hasher.update(&raw_header);
        self.header = Some(header);
        self.chip = Some(chip);
        self.walk = Walk::SegmentHeader;
        Ok(())
    }

    fn read_segment_header<E>(
        &mut self,
        read: &mut impl FnMut(u32, &mut [u8]) -> Result<(), E>,
    ) -> Result<(), ImageReadError<E>> {
        let (Some(header), Some(chip)) = (self.header, self.chip) else {
            return Err(ImageError::SegmentBounds.into());
        };
        let index = self.index;
        let hash_end = self.hash_end;
        let partition_offset = self.partition_offset;
        let cursor = self.cursor;
        let data_offset = cursor
            .checked_add(SEGMENT_HEADER_SIZE as u32)
            .filter(|end| *end <= hash_end)
            .ok_or(ImageError::SegmentBounds)?;
        let mut raw = [0; SEGMENT_HEADER_SIZE];
        read(cursor, &mut raw).map_err(ImageReadError::Read)?;
        self.hasher.update(&raw);
        let load = u32_at(&raw, 0);
        let len = u32_at(&raw, 4);
        if !len.is_multiple_of(4) || len >= 0x100_0000 {
            return Err(ImageError::SegmentLength.into());
        }
        let end = data_offset
            .checked_add(len)
            .filter(|end| *end <= hash_end)
            .ok_or(ImageError::SegmentBounds)?;
        let load_end = load.checked_add(len).ok_or(ImageError::LoadAddress)?;

        if index == 0 {
            if len < APP_DESC_SIZE as u32 {
                return Err(ImageError::AppDescriptor.into());
            }
            let mut buffer = [0; 256];
            read(data_offset, &mut buffer).map_err(ImageReadError::Read)?;
            if u32_at(&buffer, 0) != APP_DESC_MAGIC {
                return Err(ImageError::AppDescriptor.into());
            }
            if u32_at(&buffer, 4) != 0 {
                return Err(ImageError::UnsupportedSecureVersion.into());
            }
            let min_block_revision = u16_at(&buffer, 176);
            // Unlike the chip minimum, IDF treats 0xffff as unset here.
            let min_block_revision = if min_block_revision == u16::MAX {
                0
            } else {
                min_block_revision
            };
            if !revision_allowed(
                self.compatibility.efuse_block_revision,
                min_block_revision,
                u16_at(&buffer, 178),
            ) {
                return Err(ImageError::EfuseBlockRevision.into());
            }
            self.page_size = match buffer[180] {
                // Legacy descriptors use the bootloader's default 64 KiB.
                0 | 16 => 65536,
                15 => 32768,
                14 => 16384,
                13 => 8192,
                _ => return Err(ImageError::UnsupportedMmuPageSize.into()),
            };
        }
        let page_size = self.page_size;
        let mapped = chip.mapped(load, page_size);
        if index == 0 && !mapped {
            return Err(ImageError::AppDescriptor.into());
        }
        // Padding (address 0) is included in both checksum and hash, not loaded.
        if load != 0 && len != 0 {
            let valid = if mapped {
                load_end <= chip.flash_vaddr + page_size * chip.mmu_entries
            } else {
                (load >= chip.ram.0 && load_end <= chip.ram.1)
                    || (load >= chip.rtc_ram.0 && load_end <= chip.rtc_ram.1)
            };
            if !valid || !load.is_multiple_of(4) {
                return Err(ImageError::LoadAddress.into());
            }
            if mapped
                && (load % page_size != (partition_offset + data_offset) % page_size
                    || partition_offset + end > page_size * chip.flash_pages)
            {
                return Err(ImageError::MappingAlignment.into());
            }
            for previous in &self.segments[..index] {
                if previous.start == 0 || previous.start == previous.end {
                    continue;
                }
                if load < previous.end && previous.start < load_end {
                    return Err(ImageError::OverlappingSegments.into());
                }
                // Disjoint byte ranges sharing an MMU page must agree on its
                // physical mapping, not just on their within-page alignment.
                if mapped
                    && previous.mapped
                    && load / page_size <= (previous.end - 1) / page_size
                    && previous.start / page_size <= (load_end - 1) / page_size
                    && (load as i64 - data_offset as i64)
                        != (previous.start as i64 - previous.data_offset as i64)
                {
                    return Err(ImageError::MappingAlignment.into());
                }
            }
            let executable_start = load + if index == 0 { APP_DESC_SIZE as u32 } else { 0 };
            self.entry_found |= header.entry_addr >= executable_start
                && header.entry_addr < load_end
                && header.entry_addr % 2 == 0;
        }
        self.segments[index] = Segment {
            start: load,
            end: load_end,
            data_offset,
            mapped,
        };
        self.cursor = data_offset;
        self.walk = Walk::SegmentData { end };
        Ok(())
    }

    fn finish<E>(
        &mut self,
        read: &mut impl FnMut(u32, &mut [u8]) -> Result<(), E>,
    ) -> Result<[u8; DIGEST_SIZE], ImageReadError<E>> {
        if !self.entry_found {
            return Err(ImageError::EntryAddress.into());
        }
        let cursor = self.cursor;
        // Checksum is the last byte of the next 16-byte block, including a whole
        // block when the last segment already ends on a 16-byte boundary.
        let digest_offset = cursor.checked_add(16).ok_or(ImageError::ImageLength)? & !15;
        if digest_offset != self.hash_end {
            return Err(ImageError::ImageLength.into());
        }
        let trailer_len = (digest_offset - cursor) as usize;
        let mut buffer = [0; 16];
        read(cursor, &mut buffer[..trailer_len]).map_err(ImageReadError::Read)?;
        if buffer[trailer_len - 1] != self.checksum {
            return Err(ImageError::Checksum.into());
        }
        self.hasher.update(&buffer[..trailer_len]);
        let digest = core::mem::take(&mut self.hasher).finalize();
        let mut stored = [0; DIGEST_SIZE];
        read(digest_offset, &mut stored).map_err(ImageReadError::Read)?;
        if digest != stored {
            return Err(ImageError::Hash.into());
        }
        Ok(digest)
    }
}

#[cfg(test)]
#[path = "esp_image_tests.rs"]
pub(crate) mod tests;

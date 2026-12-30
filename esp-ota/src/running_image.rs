//! Actual running-image evidence for C6/H2/C5/S31; never interpret otadata as
//! evidence.
//!
//! ESP32-S31 (`esp32s31`; ESP-IDF v6.1.1 `hal/esp32s31/include/hal/mmu_ll.h`
//! and `soc/esp32s31/include/soc/ext_mem_defs.h`): the flash MMU is in SPI0
//! (SPI_MEM_C); MMU_POWER_CTRL.MMU_PAGE_SIZE code 0/1/2/3 = 256/128/64/32 KiB
//! pages; SOC_MMU_ENTRY_NUM=1024 over the flash window at 0x4000_0000;
//! entry value: physical page in bits 0..10 (SOC_MMU_FLASH_VALID_VAL_MASK
//! 0x7ff), SOC_MMU_FLASH_VALID=BIT(12), SOC_MMU_FLASH_SENSITIVE=BIT(13); bit 11
//! and bits 14.. are reserved. PSRAM has its own MMU (SPI_MEM_S), so a flash
//! entry has no PSRAM bit. On hardware (esp32s31-mac-check) an image at
//! 0x10000 read page code 2 and raw entry 0x1001.
//!
//! ESP32-C5 (same sources, `esp32c5`): fixed 64 KiB pages (mmu_ll_get_page_size
//! has no register), SOC_MMU_ENTRY_NUM=512, SOC_MMU_ACCESS_SPIRAM=BIT(9),
//! SOC_MMU_VALID=BIT(10), SOC_MMU_SENSITIVE=BIT(11), value mask 0x1ff,
//! SOC_MMU_MAX_PADDR_PAGE_NUM=512; the SPI0 MMU_ITEM_CONTENT/INDEX registers
//! are at the same SPI0 offsets (+0x37c/+0x380).
//!
//! The registers are reached through the chip PAC's SPI0 register block
//! (`esp_hal::peripherals::SPI0::regs()`), not fixed addresses.
//!
//! Sources: ESP-IDF v5.5.1, for BOTH esp32c6 and esp32h2:
//! - components/hal/<chip>/include/hal/mmu_ll.h:
//!   mmu_ll_get_page_size, mmu_ll_get_entry_id, mmu_ll_check_entry_valid,
//!   mmu_ll_entry_id_to_paddr_base
//! - components/soc/<chip>/include/soc/ext_mem_defs.h:
//!   SOC_MMU_ENTRY_NUM=256, SOC_MMU_VALID=BIT(9), SOC_MMU_SENSITIVE=BIT(10),
//!   SOC_MMU_VALID_VAL_MASK=0x1ff, SOC_MMU_MAX_PADDR_PAGE_NUM=256,
//!   SOC_IRAM0_CACHE_ADDRESS_LOW=0x42000000
//! - components/soc/<chip>/register/soc/spi_mem_reg.h:
//!   SPI0 MMU_ITEM_CONTENT +0x37c, MMU_ITEM_INDEX +0x380,
//!   MMU_POWER_CTRL +0x384, PAGE_SIZE bits 3:4.
//!
//! Unlike esp-bootloader-esp-idf 0.4's booted_partition(), this does NOT assume
//! entry zero, a 64 KiB page, or a valid entry. It translates the address of a
//! function in this application's linked code. Identical images in both slots
//! are unambiguous with MMU evidence (descriptor comparisons alone are not).

#[cfg(any(target_os = "none", test))]
use crate::layout::OtaLayout;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunningImageError {
    /// Backend has no reliable current-image evidence.
    Unavailable,
    /// Evidence was in RAM/ROM or outside the configured flash mapping window.
    NotFlashMapped,
    /// MMU entry is invalid, reserved, or outside the physical flash.
    InvalidMapping,
    /// Raw flash OTA does not support encrypted flash.
    EncryptedFlash,
    /// Mapped address is not in either checked application partition.
    OutsideOtaSlots,
    /// Evidence changed during this boot/session. Do not touch flash.
    Changed,
}

#[cfg(any(
    test,
    all(
        target_os = "none",
        not(any(feature = "esp32c5", feature = "esp32s31"))
    )
))]
fn page_shift(page_code: u8) -> Result<u32, RunningImageError> {
    match page_code {
        0..=3 => Ok(16 - page_code as u32),
        _ => Err(RunningImageError::InvalidMapping),
    }
}

#[cfg(any(
    test,
    all(
        target_os = "none",
        not(any(feature = "esp32c5", feature = "esp32s31"))
    )
))]
fn entry_index(vaddr: u32, page_code: u8) -> Result<u32, RunningImageError> {
    let shift = page_shift(page_code)?;
    let linear = vaddr
        .checked_sub(0x4200_0000)
        .filter(|offset| *offset < (256 << shift))
        .ok_or(RunningImageError::NotFlashMapped)?;
    Ok(linear >> shift)
}

#[cfg(any(
    test,
    all(
        target_os = "none",
        not(any(feature = "esp32c5", feature = "esp32s31"))
    )
))]
fn mapped_slot(
    layout: &OtaLayout,
    vaddr: u32,
    page_code: u8,
    raw_entry: u32,
) -> Result<u8, RunningImageError> {
    entry_index(vaddr, page_code)?;
    let shift = page_shift(page_code)?;
    if raw_entry & (1 << 9) == 0 || raw_entry & !0x7ff != 0 {
        return Err(RunningImageError::InvalidMapping);
    }
    if raw_entry & (1 << 10) != 0 {
        return Err(RunningImageError::EncryptedFlash);
    }
    let physical_page = raw_entry & 0x1ff;
    // Follow mmu_ll_check_valid_paddr_region's documented physical-page bound,
    // even though the entry value mask has nine bits.
    if physical_page >= 256 {
        return Err(RunningImageError::InvalidMapping);
    }
    let physical = (physical_page << shift) | (vaddr & ((1 << shift) - 1));
    if physical >= layout.partitions().flash_size {
        return Err(RunningImageError::InvalidMapping);
    }
    layout
        .slot_of(physical)
        .ok_or(RunningImageError::OutsideOtaSlots)
}

/// ESP32-C5 entry: flash-mapped vaddr, 64 KiB page, 512 entries.
#[cfg(any(test, all(target_os = "none", feature = "esp32c5")))]
const C5_PAGE_SHIFT: u32 = 16;

#[cfg(any(test, all(target_os = "none", feature = "esp32c5")))]
fn c5_entry_index(vaddr: u32) -> Result<u32, RunningImageError> {
    let linear = vaddr
        .checked_sub(0x4200_0000)
        .filter(|offset| *offset < (512 << C5_PAGE_SHIFT))
        .ok_or(RunningImageError::NotFlashMapped)?;
    Ok(linear >> C5_PAGE_SHIFT)
}

#[cfg(any(test, all(target_os = "none", feature = "esp32c5")))]
fn c5_mapped_slot(layout: &OtaLayout, vaddr: u32, raw_entry: u32) -> Result<u8, RunningImageError> {
    c5_entry_index(vaddr)?;
    // VALID = BIT(10); no bits above SENSITIVE = BIT(11).
    if raw_entry & (1 << 10) == 0 || raw_entry & !0xfff != 0 {
        return Err(RunningImageError::InvalidMapping);
    }
    if raw_entry & (1 << 11) != 0 {
        return Err(RunningImageError::EncryptedFlash);
    }
    // ACCESS_SPIRAM = BIT(9): a PSRAM page is not application flash.
    if raw_entry & (1 << 9) != 0 {
        return Err(RunningImageError::InvalidMapping);
    }
    let physical_page = raw_entry & 0x1ff;
    let physical = (physical_page << C5_PAGE_SHIFT) | (vaddr & ((1 << C5_PAGE_SHIFT) - 1));
    if physical >= layout.partitions().flash_size {
        return Err(RunningImageError::InvalidMapping);
    }
    layout
        .slot_of(physical)
        .ok_or(RunningImageError::OutsideOtaSlots)
}

/// ESP32-S31 page shift for MMU_PAGE_SIZE `page_code` (256 KiB >> code).
#[cfg(any(test, all(target_os = "none", feature = "esp32s31")))]
fn s31_page_shift(page_code: u8) -> Result<u32, RunningImageError> {
    match page_code {
        0..=3 => Ok(18 - page_code as u32),
        _ => Err(RunningImageError::InvalidMapping),
    }
}

/// ESP32-S31 MMU entry of a flash-window vaddr: 1024 entries from 0x4000_0000.
#[cfg(any(test, all(target_os = "none", feature = "esp32s31")))]
fn s31_entry_index(vaddr: u32, page_code: u8) -> Result<u32, RunningImageError> {
    let shift = s31_page_shift(page_code)?;
    let linear = vaddr
        .checked_sub(0x4000_0000)
        .filter(|offset| *offset < (1024 << shift))
        .ok_or(RunningImageError::NotFlashMapped)?;
    Ok(linear >> shift)
}

#[cfg(any(test, all(target_os = "none", feature = "esp32s31")))]
fn s31_mapped_slot(
    layout: &OtaLayout,
    vaddr: u32,
    page_code: u8,
    raw_entry: u32,
) -> Result<u8, RunningImageError> {
    s31_entry_index(vaddr, page_code)?;
    let shift = s31_page_shift(page_code)?;
    // FLASH_VALID = BIT(12); bit 11 and everything above FLASH_SENSITIVE =
    // BIT(13) are reserved.
    if raw_entry & (1 << 12) == 0 || raw_entry & !0x37ff != 0 {
        return Err(RunningImageError::InvalidMapping);
    }
    if raw_entry & (1 << 13) != 0 {
        return Err(RunningImageError::EncryptedFlash);
    }
    let physical_page = raw_entry & 0x7ff;
    // A page outside the partition table's flash (the chip may have more)
    // is not application evidence. Computed in 64 bits: page 2047 at
    // 256 KiB pages lies past the 32-bit address range.
    let physical = (u64::from(physical_page) << shift) | u64::from(vaddr & ((1 << shift) - 1));
    if physical >= u64::from(layout.partitions().flash_size) {
        return Err(RunningImageError::InvalidMapping);
    }
    layout
        .slot_of(physical as u32)
        .ok_or(RunningImageError::OutsideOtaSlots)
}

/// Uses the normal `.text` placement of this function as the current-image
/// anchor. RAM-only builds fail closed. Reading the table never changes a
/// mapping; it temporarily changes and restores only the index selector.
#[cfg(all(
    target_os = "none",
    not(any(feature = "esp32c5", feature = "esp32s31"))
))]
#[inline(never)]
pub fn detect(layout: &OtaLayout) -> Result<u8, RunningImageError> {
    if esp_hal::efuse::Efuse::flash_encryption() {
        return Err(RunningImageError::EncryptedFlash);
    }
    let vaddr = detect as *const () as usize as u32;
    critical_section::with(|_| {
        // SPI0 (SPI_MEM) MMU registers of the selected chip's PAC: C6/H2
        // MMU_POWER_CTRL (+0x384, PAGE_SIZE bits 4:3), MMU_ITEM_INDEX
        // (+0x380) and MMU_ITEM_CONTENT (+0x37c). The index/content access is
        // serialized against interrupts on these single-core chips. No cache
        // disable, remap or flash operation occurs; esp-bootloader-esp-idf
        // 0.4.0 partitions.rs reads the same SPI0 block.
        let spi0 = esp_hal::peripherals::SPI0::regs();
        let selector = spi0.mmu_item_index().as_ptr();
        // SAFETY: word registers of the PAC's SPI0 block, read and written
        // volatile. `entry_index` bounds the index to the 256-entry table and
        // the previous selector is restored before leaving.
        unsafe {
            let power = spi0.mmu_power_ctrl().as_ptr().read_volatile();
            let page_code = ((power >> 3) & 3) as u8;
            let index = entry_index(vaddr, page_code)?;
            let saved = selector.read_volatile();
            selector.write_volatile(index);
            let raw = spi0.mmu_item_content().as_ptr().read_volatile();
            selector.write_volatile(saved);
            mapped_slot(layout, vaddr, page_code, raw)
        }
    })
}

/// ESP32-C5 variant of [`detect`]: no page-size register (fixed 64 KiB) and
/// the C5 entry format; esp-hal 1.1 `efuse::flash_encryption()`.
#[cfg(all(target_os = "none", feature = "esp32c5"))]
#[inline(never)]
pub fn detect(layout: &OtaLayout) -> Result<u8, RunningImageError> {
    if esp_hal::efuse::flash_encryption() {
        return Err(RunningImageError::EncryptedFlash);
    }
    let vaddr = detect as *const () as usize as u32;
    critical_section::with(|_| {
        // SPI0 (SPI_MEM) MMU registers of the esp32c5 PAC, as ESP-IDF v5.5.1
        // esp32c5 `spi_mem_reg.h`: MMU_ITEM_INDEX (+0x380) and
        // MMU_ITEM_CONTENT (+0x37c). Single core; the index selector is
        // restored. No cache disable, remap or flash operation.
        let spi0 = esp_hal::peripherals::SPI0::regs();
        let selector = spi0.mmu_item_index().as_ptr();
        // SAFETY: word registers of the PAC's SPI0 block, read and written
        // volatile. `c5_entry_index` bounds the index to the 512-entry table
        // and the previous selector is restored before leaving.
        unsafe {
            let index = c5_entry_index(vaddr)?;
            let saved = selector.read_volatile();
            selector.write_volatile(index);
            let raw = spi0.mmu_item_content().as_ptr().read_volatile();
            selector.write_volatile(saved);
            c5_mapped_slot(layout, vaddr, raw)
        }
    })
}

/// ESP32-S31 variant of [`detect`]: MMU page size from SPI0 (SPI_MEM_C)
/// MMU_POWER_CTRL, 1024 entries at 0x4000_0000 and the S31 flash entry
/// format; esp-hal 1.2 `efuse::flash_encryption()` (SPI_BOOT_CRYPT_CNT).
///
/// The S31 is dual-core. zigbee-rs never starts the second core (esp-hal
/// issue #6573: the second core faults during flash operations), so the
/// critical section is enough to keep the index selector consistent; no
/// other core reads the table through it.
#[cfg(all(target_os = "none", feature = "esp32s31"))]
#[inline(never)]
pub fn detect(layout: &OtaLayout) -> Result<u8, RunningImageError> {
    if esp_hal::efuse::flash_encryption() {
        return Err(RunningImageError::EncryptedFlash);
    }
    let vaddr = detect as *const () as usize as u32;
    critical_section::with(|_| {
        // SPI0 (SPI_MEM_C) MMU registers of the esp32s31 PAC:
        // MMU_POWER_CTRL.MMU_PAGE_SIZE, MMU_ITEM_INDEX and MMU_ITEM_CONTENT.
        // The index selector is restored. No cache disable, remap or flash
        // operation.
        let spi0 = esp_hal::peripherals::SPI0::regs();
        let page_code = spi0.mmu_power_ctrl().read().mmu_page_size().bits();
        let selector = spi0.mmu_item_index().as_ptr();
        // SAFETY: word registers of the PAC's SPI0 block, read and written
        // volatile. `s31_entry_index` bounds the index to the 1024-entry
        // table and the previous selector is restored before leaving.
        unsafe {
            let index = s31_entry_index(vaddr, page_code)?;
            let saved = selector.read_volatile();
            selector.write_volatile(index);
            let raw = spi0.mmu_item_content().as_ptr().read_volatile();
            selector.write_volatile(saved);
            s31_mapped_slot(layout, vaddr, page_code, raw)
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::OTA_SLOT_COUNT;
    use crate::layout::tests::{LAYOUT, SMALL_LAYOUT};

    #[test]
    fn s31_translates_every_page_size_and_refuses_encrypted_and_reserved() {
        check_s31(&LAYOUT);
        check_s31(&SMALL_LAYOUT);
    }

    fn check_s31(layout: &OtaLayout) {
        for code in 0..=3 {
            let shift = s31_page_shift(code).unwrap();
            for slot in 0..OTA_SLOT_COUNT {
                // Not entry zero: code may live many pages after the descriptor.
                let offset = 0x3_0122;
                let vaddr = 0x4000_0000 + offset;
                let physical = layout.slot_offset(slot) + offset;
                let raw = (1 << 12) | (physical >> shift);
                assert_eq!(s31_entry_index(vaddr, code), Ok(offset >> shift));
                assert_eq!(s31_mapped_slot(layout, vaddr, code, raw), Ok(slot));
                assert_eq!(
                    s31_mapped_slot(layout, vaddr, code, raw | (1 << 13)),
                    Err(RunningImageError::EncryptedFlash)
                );
                // Reserved bit 11 and bits 14.. are not a valid flash entry.
                for reserved in [1 << 11, 1 << 14, 1 << 31] {
                    assert_eq!(
                        s31_mapped_slot(layout, vaddr, code, raw | reserved),
                        Err(RunningImageError::InvalidMapping)
                    );
                }
                // The C5 valid bit (10) or the C6/H2 one (9) alone is not
                // valid on the S31.
                for other_valid in [1 << 10, 1 << 9] {
                    assert_eq!(
                        s31_mapped_slot(layout, vaddr, code, other_valid | (physical >> shift)),
                        Err(RunningImageError::InvalidMapping)
                    );
                }
            }
            // 1024 entries: the window ends at 0x4000_0000 + 1024 pages.
            let end = 0x4000_0000 + (1024 << shift);
            assert_eq!(s31_entry_index(end - 1, code), Ok(1023));
            assert_eq!(
                s31_entry_index(end, code),
                Err(RunningImageError::NotFlashMapped)
            );
        }
        assert_eq!(s31_page_shift(4), Err(RunningImageError::InvalidMapping));
        // Measured on an ESP32-S31-Function-CoreBoard-1: an image at 0x10000
        // read page code 2 (64 KiB) and raw entry 0x1001.
        assert_eq!(s31_mapped_slot(layout, 0x4000_0122, 2, 0x1001), Ok(0));
        // SRAM, below the window and the C6/H2/C5 flash base: the C5/C6
        // window base 0x4200_0000 is inside the S31 window (entry 512 at
        // 64 KiB), not outside it.
        assert_eq!(
            s31_mapped_slot(layout, 0x2F00_0000, 2, 0x1001),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(s31_entry_index(0x4200_0000, 2), Ok(512));
        // Page 0 is the bootloader / partition table, not an OTA slot.
        assert_eq!(
            s31_mapped_slot(layout, 0x4000_0000, 2, 0x1000),
            Err(RunningImageError::OutsideOtaSlots)
        );
        // Beyond the 4 MiB partition table (the chip has 16 MiB) and the
        // largest page number at 256 KiB pages (past 32-bit addresses).
        assert_eq!(
            s31_mapped_slot(layout, 0x4000_0000, 2, 0x1000 | 0x40),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            s31_mapped_slot(layout, 0x4000_0000, 0, 0x1000 | 0x7ff),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            s31_mapped_slot(layout, 0x4000_0122, 2, 0),
            Err(RunningImageError::InvalidMapping)
        );
    }

    #[test]
    fn c5_translates_flash_pages_and_refuses_psram_encrypted_and_invalid() {
        check_c5(&LAYOUT);
        check_c5(&SMALL_LAYOUT);
    }

    fn check_c5(layout: &OtaLayout) {
        for slot in 0..OTA_SLOT_COUNT {
            let offset = 0x3_0122;
            let vaddr = 0x4200_0000 + offset;
            let physical = layout.slot_offset(slot) + offset;
            let raw = (1 << 10) | (physical >> C5_PAGE_SHIFT);
            assert_eq!(c5_entry_index(vaddr), Ok(offset >> C5_PAGE_SHIFT));
            assert_eq!(c5_mapped_slot(layout, vaddr, raw), Ok(slot));
            // The same page through PSRAM is not application flash.
            assert_eq!(
                c5_mapped_slot(layout, vaddr, raw | (1 << 9)),
                Err(RunningImageError::InvalidMapping)
            );
            assert_eq!(
                c5_mapped_slot(layout, vaddr, raw | (1 << 11)),
                Err(RunningImageError::EncryptedFlash)
            );
            // The C6/H2 valid bit (9) alone is not valid on the C5.
            assert_eq!(
                c5_mapped_slot(layout, vaddr, (1 << 9) | (physical >> C5_PAGE_SHIFT)),
                Err(RunningImageError::InvalidMapping)
            );
        }
        // 512 x 64 KiB virtual window: 0x4400_0000 is outside.
        assert_eq!(
            c5_entry_index(0x4400_0000),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(c5_entry_index(0x43FF_FFFF), Ok(511));
        assert_eq!(
            c5_mapped_slot(layout, 0x4080_0000, 0x401),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(
            c5_mapped_slot(layout, 0x4200_0122, 0x1401),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            c5_mapped_slot(layout, 0x4200_0122, 0x440),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            c5_mapped_slot(layout, 0x4200_0000, 0x400),
            Err(RunningImageError::OutsideOtaSlots)
        );
    }

    #[test]
    fn translates_actual_code_page_with_documented_page_and_flash_bounds() {
        check_c6_h2(&LAYOUT);
        check_c6_h2(&SMALL_LAYOUT);
    }

    fn check_c6_h2(layout: &OtaLayout) {
        for code in 0..=3 {
            let shift = page_shift(code).unwrap();
            for slot in 0..OTA_SLOT_COUNT {
                // Not entry zero: code may live many pages after the descriptor.
                let offset = 0x3_0122;
                let vaddr = 0x4200_0000 + offset;
                let physical = layout.slot_offset(slot) + offset;
                let raw = (1 << 9) | (physical >> shift);
                assert_eq!(entry_index(vaddr, code), Ok(offset >> shift));
                let expected = if physical >> shift >= 256 {
                    // 8 KiB pages cannot address ota_1 under IDF's physical
                    // page bound. Do not silently mask away the upper bit.
                    Err(RunningImageError::InvalidMapping)
                } else {
                    Ok(slot)
                };
                assert_eq!(mapped_slot(layout, vaddr, code, raw), expected);
            }
        }
    }

    #[test]
    fn refuses_invalid_encrypted_out_of_range_and_non_application_evidence() {
        check_c6_h2_refusals(&LAYOUT);
        check_c6_h2_refusals(&SMALL_LAYOUT);
    }

    fn check_c6_h2_refusals(layout: &OtaLayout) {
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            mapped_slot(layout, 0x4080_0000, 0, 0x201),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(
            mapped_slot(layout, 0x4000_0000, 0, 0x201),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(
            mapped_slot(layout, 0x4300_0000, 0, 0x201),
            Err(RunningImageError::NotFlashMapped)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0000, 3, 0x201),
            Err(RunningImageError::OutsideOtaSlots)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0x601),
            Err(RunningImageError::EncryptedFlash)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0x3ff),
            Err(RunningImageError::InvalidMapping)
        );
        // A page behind the partition table's flash.
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0x240),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0xa01),
            Err(RunningImageError::InvalidMapping)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 0, 0x200),
            Err(RunningImageError::OutsideOtaSlots)
        );
        assert_eq!(
            mapped_slot(layout, 0x4200_0122, 4, 0x201),
            Err(RunningImageError::InvalidMapping)
        );
    }
}

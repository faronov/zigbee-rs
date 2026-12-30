//! [`OtaFlash`] on the chip: any NOR flash driver with absolute addresses,
//! the running slot from the flash MMU and the chip revision from the eFuses.

use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use zigbee_runtime::firmware_writer::FirmwareError;

use crate::esp_image::{EXPECTED_CHIP_ID, ImageCompatibility};
use crate::layout::{OtaLayout, SECTOR_SIZE, WORD_SIZE};
use crate::running_image::{self, RunningImageError};
use crate::writer::OtaFlash;

/// Whole-chip flash access of one product, restricted for writes and erases
/// to `otadata` and the two application slots of its [`OtaLayout`].
///
/// `F` is the product's flash driver, for example `esp_storage::FlashStorage`
/// with its features `bytewise-read` and `critical-section`. Only the
/// `embedded-storage` NOR trait methods are called: `FlashStorage` also has
/// inherent `read` and `write` methods, and that `write` rewrites whole
/// sectors.
pub struct EspOtaFlash<F> {
    flash: F,
    layout: &'static OtaLayout,
}

impl<F: NorFlash> EspOtaFlash<F> {
    /// `flash` takes absolute chip addresses, `layout` is the product's.
    pub fn new(flash: F, layout: &'static OtaLayout) -> Self {
        const {
            assert!(
                F::READ_SIZE == 1,
                "the flash driver must read single bytes (esp-storage: feature `bytewise-read`)"
            );
            assert!(
                (WORD_SIZE as usize).is_multiple_of(F::WRITE_SIZE)
                    && (SECTOR_SIZE as usize).is_multiple_of(F::ERASE_SIZE),
                "the flash driver must write 4 bytes and erase 4 KiB at a time"
            );
        }
        Self { flash, layout }
    }
}

impl<F: NorFlash> OtaFlash for EspOtaFlash<F> {
    fn layout(&self) -> &'static OtaLayout {
        self.layout
    }

    fn running_slot(&mut self) -> Result<u8, RunningImageError> {
        running_image::detect(self.layout)
    }

    #[cfg(not(any(feature = "esp32c5", feature = "esp32s31")))]
    fn image_compatibility(&mut self) -> Result<ImageCompatibility, FirmwareError> {
        use esp_hal::efuse::Efuse;
        let (major, minor) = Efuse::block_version();
        Ok(ImageCompatibility {
            chip_id: EXPECTED_CHIP_ID,
            chip_revision: Efuse::chip_revision(),
            efuse_block_revision: major as u16 * 100 + minor as u16,
        })
    }

    /// esp-hal 1.1/1.2 (ESP32-C5/S31): free functions instead of `Efuse::`;
    /// same `major * 100 + minor` encoding.
    #[cfg(any(feature = "esp32c5", feature = "esp32s31"))]
    fn image_compatibility(&mut self) -> Result<ImageCompatibility, FirmwareError> {
        let (major, minor) = esp_hal::efuse::block_version();
        Ok(ImageCompatibility {
            chip_id: EXPECTED_CHIP_ID,
            chip_revision: esp_hal::efuse::chip_revision().combined(),
            efuse_block_revision: major as u16 * 100 + minor as u16,
        })
    }

    fn read(&mut self, address: u32, buffer: &mut [u8]) -> Result<(), FirmwareError> {
        <F as ReadNorFlash>::read(&mut self.flash, address, buffer)
            .map_err(|_| FirmwareError::HardwareError)
    }

    fn write(&mut self, address: u32, data: &[u8]) -> Result<(), FirmwareError> {
        let length = u32::try_from(data.len()).map_err(|_| FirmwareError::OutOfRange)?;
        if !self.layout.is_writable(address, length) {
            return Err(FirmwareError::OutOfRange);
        }
        <F as NorFlash>::write(&mut self.flash, address, data)
            .map_err(|_| FirmwareError::WriteFailed)
    }

    fn erase_sector(&mut self, address: u32) -> Result<(), FirmwareError> {
        if !address.is_multiple_of(SECTOR_SIZE) || !self.layout.is_writable(address, SECTOR_SIZE) {
            return Err(FirmwareError::OutOfRange);
        }
        <F as NorFlash>::erase(&mut self.flash, address, address + SECTOR_SIZE)
            .map_err(|_| FirmwareError::EraseFailed)
    }
}

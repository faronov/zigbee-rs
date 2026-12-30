//! What a product outside this repository writes to get signed updates. It is
//! only compiled (`.github/workflows/ci.yml`, job `esp-ota-outside`).

#![no_std]
#![cfg(target_os = "none")]

use embedded_storage::nor_flash::MultiwriteNorFlash;
use esp_hal::system::software_reset;
use esp_ota::{
    BootCheck, EspOtaFlash, OtaInitError, OtaLayout, Partitions, SignedEspWriter, check_boot,
    image_version, signed_writer,
};
use mcuboot_image::KeySet;

/// This product's partition table.
pub static LAYOUT: OtaLayout = OtaLayout::new(Partitions {
    flash_size: 0x40_0000,
    otadata_offset: 0x9000,
    ota_0_offset: 0x1_0000,
    ota_1_offset: 0x1F_0000,
    ota_slot_size: 0x1E_0000,
    data_offset: 0x3D_0000,
    data_size: 0x3_0000,
    data_label: "zigbee",
});

/// Once per boot, then the writer for the OTA client. `flash` is the whole
/// chip, for example `esp_storage::FlashStorage`; `keys` are the product's own.
pub fn start<F: MultiwriteNorFlash>(
    flash: F,
    keys: KeySet,
    file_version: u32,
) -> Result<SignedEspWriter<EspOtaFlash<F>>, OtaInitError> {
    let mut flash = EspOtaFlash::new(flash, &LAYOUT);
    if let Ok(BootCheck::RolledBack { .. }) = check_boot(&mut flash) {
        software_reset();
    }
    signed_writer(flash, software_reset, keys, image_version(file_version))
}

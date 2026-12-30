//! The product's side of [`esp_ota`]: its flash driver with its partition
//! table. Staging, slot selection, trial boot and rollback are in that crate.

pub use esp_ota::{
    BootCheck, BootCheckError, OtaInitError, RunningImageError, check_boot, roll_back,
};

/// The board's whole-chip flash with this product's partition table.
pub type DevkitOtaFlash = esp_ota::EspOtaFlash<esp32_zigbee_devkit::flash::RawFlash>;

/// Open the on-board SPI flash for updates.
pub fn ota_flash() -> DevkitOtaFlash {
    esp_ota::EspOtaFlash::new(
        esp32_zigbee_devkit::flash::RawFlash::new(),
        &crate::layout::OTA_LAYOUT,
    )
}

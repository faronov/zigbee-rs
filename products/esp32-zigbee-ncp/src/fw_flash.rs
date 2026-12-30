//! The NCP's flash for `esp_ota`: whole-chip access through the ROM flash
//! driver with the partition table of [`crate::layout::ACTIVE`].
//!
//! ESP32-S31: through the board's shared NOR-only `RawFlash`, as the
//! journals (`crate::flash`); never a second esp-storage instance.

/// Whole-chip access: esp-storage 0.7 on the H2/C6, the board's `RawFlash`
/// on the ESP32-S31.
#[cfg(not(feature = "esp32s31"))]
type Raw = esp_storage::FlashStorage;
#[cfg(feature = "esp32s31")]
type Raw = esp32_zigbee_devkit::flash::RawFlash;

/// See the module documentation.
pub type NcpOtaFlash = esp_ota::EspOtaFlash<Raw>;

/// Open the on-board SPI flash for updates.
pub fn ncp_ota_flash() -> NcpOtaFlash {
    esp_ota::EspOtaFlash::new(Raw::new(), &crate::layout::OTA_LAYOUT)
}

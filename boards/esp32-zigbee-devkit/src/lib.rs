//! Shared board support for ESP32-C6, ESP32-H2, ESP32-C5 and ESP32-S31 Zigbee
//! development boards.
//!
//! This crate exposes only physical chip resources: the NOR flash
//! ([`flash`]) accessed through `esp_storage::FlashStorage` (4 MiB on the
//! C6/H2/C5 devkits, 16 MiB on the ESP32-S31-WROOM-3), and the WS2812-class
//! RGB LED fitted on GPIO8 of the ESP32-C6-DevKitC-1, ESP32-H2-DevKitM-1 and
//! Waveshare ESP32-H2-Zero, on GPIO27 of the ESP32-C5-DevKitC-1 and on
//! GPIO60 of the ESP32-S31-Function-CoreBoard-1 ([`status_led`]; the RMT
//! driver and its `zigbee-ws2812` encoder behind feature `status-led`, so
//! images without it link no RMT code). It has no
//! dependency on `zigbee-runtime` and owns no partition layout, NV placement,
//! OTA policy, or firmware identity — those are product concerns. See
//! `products/esp32-zigbee-devkit` for the product crate that builds on this
//! board and selects them.
//!
//! The per-chip differences at this layer are which `esp-storage` (and
//! `esp-hal`) release and chip feature is used, selected by the `esp32c6`/
//! `esp32h2`/`esp32c5`/`esp32s31` features, the fitted flash size and the
//! status LED pin.

#![cfg_attr(not(test), no_std)]

#[cfg(any(
    all(feature = "esp32c6", feature = "esp32h2"),
    all(feature = "esp32c6", feature = "esp32c5"),
    all(feature = "esp32h2", feature = "esp32c5"),
    all(feature = "esp32s31", feature = "esp32c6"),
    all(feature = "esp32s31", feature = "esp32h2"),
    all(feature = "esp32s31", feature = "esp32c5"),
))]
compile_error!("select exactly one of the esp32c6, esp32h2, esp32c5 or esp32s31 features");
#[cfg(not(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
)))]
compile_error!("select exactly one of the esp32c6, esp32h2, esp32c5 or esp32s31 features");
#[cfg(all(feature = "waveshare-h2-zero", not(feature = "esp32h2")))]
compile_error!("the Waveshare ESP32-H2-Zero carries an ESP32-H2: enable esp32h2");

#[cfg(target_os = "none")]
pub mod flash;
pub mod status_led;

/// The physical boards this crate describes. They share the chip
/// resources above and differ only in fitted parts (today: the byte order
/// of the status LED, `status_led::color_order`). [`BOARD`] is the one
/// selected by the features.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    /// Espressif ESP32-C6-DevKitC-1.
    EspressifC6DevKitC1,
    /// Espressif ESP32-H2-DevKitM-1.
    EspressifH2DevKitM1,
    /// Waveshare ESP32-H2-Zero.
    WaveshareH2Zero,
    /// Espressif ESP32-C5-DevKitC-1 (v1.2: WS2812 on GPIO27, BOOT on GPIO28).
    EspressifC5DevKitC1,
    /// Espressif ESP32-S31-Function-CoreBoard-1 (ESP32-S31-WROOM-3, 16 MiB
    /// flash: addressable RGB LED on GPIO60, BOOT on GPIO61).
    EspressifS31FunctionCoreBoard1,
}

/// The board this build is for: the Espressif devkit of the selected chip,
/// or the Waveshare ESP32-H2-Zero with feature `waveshare-h2-zero`.
pub const BOARD: Board = if cfg!(feature = "waveshare-h2-zero") {
    Board::WaveshareH2Zero
} else if cfg!(feature = "esp32c6") {
    Board::EspressifC6DevKitC1
} else if cfg!(feature = "esp32c5") {
    Board::EspressifC5DevKitC1
} else if cfg!(feature = "esp32s31") {
    Board::EspressifS31FunctionCoreBoard1
} else {
    Board::EspressifH2DevKitM1
};

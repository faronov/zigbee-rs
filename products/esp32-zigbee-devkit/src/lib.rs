//! Product configuration for the ESP32-C6/H2/C5/S31 Zigbee sensor firmware.
//!
//! Builds on the physical chip flash exposed by `esp32-zigbee-devkit` (the
//! board crate) and owns everything that crate deliberately does not:
//!
//! * [`storage`] — the Zigbee security-state journal, at the last 8 KiB of
//!   the physical flash chip (unchanged from before any partition table
//!   existed).
//! * [`migration`] — a one-time, crash-safe migration of that window from the
//!   legacy `LogStructuredNv` format to the security-state journal, so
//!   already-joined devices keep their network and never reuse a frame counter
//!   across the switch.
//! * [`profile`] — the endpoint/cluster profile this product selects, with
//!   OTA composed in only where a backend for it exists.
//! * [`chip_temperature`] — ESP-IDF-equivalent TSENS range selection and
//!   per-chip eFuse calibration for the on-die temperature source.
//! * [`pad_isolation`] — ESP-IDF-style isolation of the GPIO pads a product
//!   declares unused (ESP32-H2), for light-sleep current.
//!
//! Every supported chip owns a two-slot OTA partition table and firmware
//! writer:
//!
//! * [`layout`] — the 4 MiB partition table these boards are flashed with.
//! * [`otadata`] — ESP-IDF boot-slot selection records.
//! * [`esp_image`] — ESP application image header/chip-ID validation.
//! * [`sha256`] — SHA-256, used to verify a staged image before activation.
//! * [`ota`] — [`zigbee_runtime::firmware_writer::FirmwareWriter`] that stages
//!   an OTA payload into the inactive application slot, plus the
//!   pending-verification boot check, confirmation and rollback.
//! * [`ota_boot`] — when a freshly installed image counts as proven on the
//!   network, and the deadline after which it is rolled back.
//! * [`firmware`] — firmware version helpers shared by the OTA and Basic
//!   clusters.
//!
//! ESP32-C6, ESP32-H2, ESP32-C5 and ESP32-S31 use distinct OTA image types so
//! a coordinator cannot offer an application image for the wrong chip. The
//! C5 and S31 have no retained light sleep here (`light-sleep` is rejected).
//!
//! The ESP32-S31 uses the same 4 MiB partition table as the other chips on
//! its 16 MiB flash (the rest stays unused). It is dual-core; these images
//! run on core 0 only and never start core 1 (esp-hal issue #6573: the
//! second core faults during flash operations).
//!
//! Besides the sleepy sensor, the product owns two mains roles that share the
//! same partition table and security journal (separated by [`role`] tags):
//!
//! * [`end_device`] — always-on (RX-on-when-idle) End Device policy/profile.
//! * [`router`] — parent Router policy/profile plus the child-table and APS
//!   binding/group journals in the first 16 KiB of `zbnv`.
//! * [`status_led`] (feature `status-led`) — the status palette and the
//!   WS2812 [`router_app::StatusSink`] for those roles.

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
// The retained light-sleep boundary (`sleep::LightSleep`) is a per-chip port
// of ESP-IDF's PMU sequence; it exists for the C6 and H2 only.
#[cfg(all(feature = "esp32c5", feature = "light-sleep"))]
compile_error!("retained light sleep is not implemented for the ESP32-C5");
#[cfg(all(feature = "esp32s31", feature = "light-sleep"))]
compile_error!("retained light sleep is not implemented for the ESP32-S31");

#[cfg(all(target_os = "none", feature = "anomaly-record"))]
pub mod anomaly;
pub mod chip_temperature;
#[cfg(feature = "roles")]
pub mod end_device;
#[cfg(any(target_os = "none", test))]
pub mod executor;
#[cfg(all(target_os = "none", feature = "combo-light"))]
pub mod flash_timing;
#[cfg(all(
    target_os = "none",
    any(
        feature = "roles",
        feature = "reporting-persist",
        feature = "anomaly-record"
    )
))]
mod flash_window;
#[cfg(all(target_os = "none", feature = "identify-led"))]
pub mod identify_led;
pub mod migration;
#[cfg(feature = "esp32h2")]
pub mod pad_isolation;
#[cfg(feature = "sed")]
pub mod policy;
pub mod profile;
#[cfg(all(target_os = "none", feature = "reporting-persist"))]
pub mod reporting;
#[cfg(feature = "sed")]
pub mod reset_cause;
#[cfg(feature = "roles")]
pub mod router;
pub mod sleep;
#[cfg(feature = "status-led")]
pub mod status_led;
#[cfg(target_os = "none")]
pub mod storage;
#[cfg(any(target_os = "none", test))]
pub mod time_driver;
#[cfg(all(feature = "sed", any(target_os = "none", test)))]
pub mod wake;

#[cfg(test)]
#[path = "../../../vendor/esp-radio/src/ieee802154/suspend.rs"]
mod radio_suspend_tests;

#[cfg(test)]
#[path = "../../../vendor/esp-radio/src/ieee802154/fcf.rs"]
mod radio_fcf_tests;

#[cfg(test)]
#[path = "../../../vendor/esp-radio/src/ieee802154/rx_queue.rs"]
mod radio_rx_queue_tests;

#[cfg(test)]
#[path = "../../../vendor/esp-radio/src/ieee802154/stall.rs"]
mod radio_stall_tests;

#[cfg(test)]
#[path = "../../../vendor/esp-radio/src/ieee802154/energy.rs"]
mod radio_energy_tests;

#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod esp_image;
#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod firmware;
#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod layout;
#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod ota;
#[cfg(all(
    feature = "sed",
    any(
        feature = "esp32c6",
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32s31"
    )
))]
pub mod ota_boot;
#[cfg(all(
    feature = "sed",
    any(
        feature = "esp32c6",
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32s31"
    )
))]
pub mod ota_transport;
#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod otadata;
#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod sha256;
#[cfg(all(
    feature = "signed-ota",
    any(
        feature = "esp32c6",
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32s31"
    )
))]
pub mod signed_ota;

pub const MANUFACTURER: &str = "Zigbee-RS";
pub const DATE_CODE: &str = "20260403";
/// Endpoint hosting every application and OTA cluster.
pub const ENDPOINT: u8 = 1;

#[cfg(feature = "esp32c6")]
pub const MODEL: &str = "ESP32-C6-Sensor";
#[cfg(feature = "esp32h2")]
pub const MODEL: &str = "ESP32-H2-Sensor";
#[cfg(feature = "esp32c5")]
pub const MODEL: &str = "ESP32-C5-Sensor";
#[cfg(feature = "esp32s31")]
pub const MODEL: &str = "ESP32-S31-Sensor";

/// Model identifiers of the mains role images.
#[cfg(feature = "esp32c6")]
pub const ROUTER_MODEL: &str = "ESP32-C6-Router";
#[cfg(feature = "esp32c6")]
pub const END_DEVICE_MODEL: &str = "ESP32-C6-ED";
#[cfg(feature = "esp32h2")]
pub const ROUTER_MODEL: &str = "ESP32-H2-Router";
#[cfg(feature = "esp32h2")]
pub const END_DEVICE_MODEL: &str = "ESP32-H2-ED";
#[cfg(feature = "esp32c5")]
pub const ROUTER_MODEL: &str = "ESP32-C5-Router";
#[cfg(feature = "esp32c5")]
pub const END_DEVICE_MODEL: &str = "ESP32-C5-ED";
#[cfg(feature = "esp32s31")]
pub const ROUTER_MODEL: &str = "ESP32-S31-Router";
#[cfg(feature = "esp32s31")]
pub const END_DEVICE_MODEL: &str = "ESP32-S31-ED";

/// Security-journal role tags (`SecurityStateJournal::select_role_tag`).
///
/// All role images share one security journal so outgoing frame counters
/// stay monotonic across a reflash; the tag stops one role from resuming
/// another role's network state. The original sensor image predates the
/// tags and writes none; leave the network before returning to it from a
/// tagged role.
pub mod role {
    pub const ROUTER: u16 = 0x5201;
    pub const END_DEVICE: u16 = 0x5202;
}

/// Mains roles re-arm commissioning on their own this long after a Leave
/// (the BOOT button re-arms it immediately).
pub const RECOMMISSION_AFTER_LEAVE_MS: u64 = 5 * 60 * 1000;

/// Manufacturer code advertised in `QueryNextImageRequest` and stamped into
/// the OTA container by `tools/create-esp32-ota.py`. ZHA matches images on
/// this pair, so the two must stay in sync. The zigbee-rs manufacturer code (D8 of the zigbee-rs hub; not a CSA
/// assignment). Firmware before it used the placeholder `0x1234`: those
/// devices take only OTA files whose header carries `0x1234`, so the first
/// update to this firmware is packaged with `0x1234` (see the OTA tools'
/// legacy-manufacturer option).
pub const OTA_MANUFACTURER_CODE: u16 = 0x6D6B;
/// OTA image type assigned to the selected chip.
#[cfg(feature = "esp32c6")]
pub const OTA_IMAGE_TYPE: u16 = 0x0001;
/// Image type: 0x0002 = ESP32-H2 sensor.
#[cfg(feature = "esp32h2")]
pub const OTA_IMAGE_TYPE: u16 = 0x0002;
/// Image type: 0x0003 = ESP32-C5 sensor.
#[cfg(feature = "esp32c5")]
pub const OTA_IMAGE_TYPE: u16 = 0x0003;
/// Image type: 0x0004 = ESP32-S31 sensor.
#[cfg(feature = "esp32s31")]
pub const OTA_IMAGE_TYPE: u16 = 0x0004;
/// Hardware version reported to the OTA server.
pub const OTA_HARDWARE_VERSION: u16 = 1;

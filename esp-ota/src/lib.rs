//! Firmware updates on the ESP32-C6, H2, C5 and S31 with the ESP-IDF
//! bootloader: two application slots, `otadata`, and a way back to the
//! previous image.
//!
//! The crate knows the chip and the bootloader. It does not know the
//! product, which passes in:
//!
//! * its flash addresses, as one [`OtaLayout`] constant that agrees with its
//!   partition table;
//! * its flash driver, any `embedded-storage` NOR flash with absolute
//!   addresses whose words can be programmed again to clear more bits
//!   (`MultiwriteNorFlash`, as `esp_storage::FlashStorage`; [`EspOtaFlash`]);
//! * the public keys it trusts and the version it runs ([`signed_writer`]).
//!   **There is no default key.** Make your own, keep the private half out of
//!   the repository, and build in a second public key as a spare: a device
//!   that trusts only a lost key can be updated over USB alone.
//!
//! ```ignore
//! static LAYOUT: OtaLayout = OtaLayout::new(Partitions { /* your table */ });
//! static KEYS: [TrustedKey; 1] = [TrustedKey::new(/* your public key */)];
//!
//! // Once per boot, before the Zigbee stack starts.
//! let mut flash = EspOtaFlash::new(driver, &LAYOUT);
//! if let Ok(BootCheck::RolledBack { .. }) = check_boot(&mut flash) {
//!     software_reset();
//! }
//! // The writer for `zigbee_runtime::ota::OtaManager`.
//! let writer = signed_writer(flash, software_reset, KeySet::new(&KEYS), running)?;
//! ```
//!
//! * [`layout`]: the addresses, checked at compile time.
//! * [`writer`]: stages an image into the slot that is not running, selects
//!   it, and the check, confirmation and rollback of an image on trial. The
//!   module documentation describes a whole update.
//! * [`signed`] (feature `signed`, on by default): accepts only images in a
//!   signed MCUboot envelope. An update without a signature needs
//!   [`unsigned_writer`].
//! * [`otadata`]: the bootloader's slot selection records.
//! * [`esp_image`]: structure, chip and checksum of an application image.
//! * [`running_image`]: which slot is executing, from the flash MMU.
//!
//! This is not secure boot: the bootloader starts whatever is in the selected
//! slot, and USB, UART and JTAG accept any image.
//!
//! Exactly one chip feature (`esp32c6`, `esp32h2`, `esp32c5`, `esp32s31`) is
//! needed, on the host too.

#![cfg_attr(not(test), no_std)]

#[cfg(any(
    all(feature = "esp32c6", feature = "esp32h2"),
    all(feature = "esp32c6", feature = "esp32c5"),
    all(feature = "esp32h2", feature = "esp32c5"),
    all(feature = "esp32s31", feature = "esp32c6"),
    all(feature = "esp32s31", feature = "esp32h2"),
    all(feature = "esp32s31", feature = "esp32c5"),
    not(any(
        feature = "esp32c6",
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32s31"
    ))
))]
compile_error!("select exactly one of the esp32c6, esp32h2, esp32c5 or esp32s31 features");

#[cfg(all(
    any(target_os = "none", test),
    any(feature = "esp32c6", feature = "esp32h2")
))]
mod efuse;
pub mod esp_image;
#[cfg(target_os = "none")]
mod flash;
pub mod layout;
pub mod otadata;
pub mod running_image;
pub mod sha256;
#[cfg(feature = "signed")]
pub mod signed;
pub mod writer;

#[cfg(target_os = "none")]
pub use flash::EspOtaFlash;
pub use layout::{OtaLayout, Partitions};
pub use running_image::RunningImageError;
#[cfg(feature = "signed")]
pub use signed::{SignedEspWriter, image_version, signed_writer};
pub use writer::{
    BootCheck, BootCheckError, EspFirmwareWriter, OtaFlash, OtaInitError, check_boot, confirm_boot,
    roll_back, unsigned_writer,
};

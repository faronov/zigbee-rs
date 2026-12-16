//! zigbee-rs radio backend for ESP-IDF applications.
//!
//! This platform crate runs the zigbee-rs stack *inside* an ESP-IDF (`std`)
//! application, such as the zigbee-rs-hub ESP32-S31 image, instead of on
//! esp-hal. It implements zigbee-mac's [`zigbee_mac::RadioPhy`] together with
//! [`zigbee_mac::PlatformServices`] (time, delay, health-checked entropy) and
//! [`zigbee_crypto::ForwardAesProvider`] (hardware AES) over the ESP-IDF
//! v6.1.1 C API:
//!
//! | zigbee-rs | ESP-IDF |
//! |---|---|
//! | [`IdfRadioPhy`] (`RadioPhy`, [`zigbee_mac::AckWaitTx`]) | `esp_ieee802154_*` (`components/ieee802154`) |
//! | AES-128 for CCM*/MMO ([`IdfAesEngine`]) | `esp_aes_*` (`components/mbedtls/port`) |
//! | `fill_random` | `esp_fill_random` through zigbee-mac's RNG health test |
//! | `monotonic_micros` | `esp_timer_get_time` |
//! | `embassy-time` driver (module `time_driver`, feature `time-driver`) | `esp_timer` one-shot |
//!
//! Scan, association, polling, CSMA-CA backoff, retries, the parent role and
//! everything above the MAC are zigbee-rs's shared code
//! ([`zigbee_mac::SoftMacCore`] and up), exactly as on every other platform;
//! [`IdfRadioPhy::into_soft_mac`]/[`IdfRadioPhy::into_parent_mac`] build it.
//!
//! The crate is `no_std`, allocation-free, and depends on no `esp-idf-*`
//! crate: [`sys`] declares the C API by hand, so zigbee-rs CI never builds
//! ESP-IDF; the application links the symbols.
//!
//! # Interrupt context and memory placement
//!
//! The driver callbacks run in the 802.15.4 interrupt (and sometimes
//! synchronously inside driver calls). They do bounded work only: copy each
//! received frame into a fixed [`RX_RING_DEPTH`]-frame ring, return the
//! driver's buffer at once (`esp_ieee802154_receive_handle_done`), and
//! publish TX/ED results through atomics; no logging, allocation, waker or
//! lock. They live in `.iram1.*` sections and their data in `.dram1.*`
//! (internal RAM, never PSRAM or flash). ESP-IDF v6.1.1 allocates the
//! 802.15.4 interrupt without `ESP_INTR_FLAG_IRAM`, so it is held off while
//! the flash cache is disabled.
//!
//! The async PHY methods do not poll. A method that waits (receive, a TX
//! or ED result) parks its future until its deadline; a callback that
//! publishes the event the future waits for starts a zero-delay
//! `esp_timer` (ISR-safe), and that timer's callback wakes the future's
//! waker in the `esp_timer` task. An idle receiver costs one wake-up per
//! receive deadline instead of one every 200 µs ([`RadioStats::wakes`]
//! counts the event wake-ups).
//!
//! # ESP-IDF configuration (sdkconfig) the application must provide
//!
//! - `CONFIG_IEEE802154_ENABLED=y` (802.15.4 driver).
//! - `CONFIG_IEEE802154_PENDING_TABLE_SIZE` ≥ [`ACK_PENDING_SOURCES`] (64)
//!   for the parent/coordinator role (default 20: arming the 21st sleepy
//!   child fails as a transaction overflow).
//! - `CONFIG_IEEE802154_RX_BUFFER_SIZE`: default 20 is ample (each frame is
//!   copied out and returned in its callback).
//! - `CONFIG_IEEE802154_TIMING_OPTIMIZATION=y` (default): TX/RX/stop paths
//!   of the driver in IRAM.
//! - `CONFIG_IEEE802154_MULTI_PAN_ENABLE=n` (default): the PHY programs
//!   interface 0 only.
//! - `CONFIG_IEEE802154_CCA_MODE`/`CONFIG_IEEE802154_CCA_THRESHOLD`:
//!   defaults (energy above -75 dBm) are the CCA [`IdfRadioPhy`] performs
//!   before every transmission.
//! - `CONFIG_IEEE802154_SLEEP_ENABLE=n`, `CONFIG_PM_ENABLE` as the
//!   application needs; [`IdfRadioPhy`] keeps the receiver on for a
//!   coordinator and never relies on automatic light sleep.
//! - `CONFIG_MBEDTLS_HARDWARE_AES=y` and
//!   `CONFIG_MBEDTLS_AES_HW_SMALL_DATA_LEN_OPTIM=y` (defaults): single AES
//!   blocks in the engine's block mode without DMA bounce buffers.
//! - `CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD` is not needed (the
//!   `time-driver` and the wake timer use task dispatch).
//! - `CONFIG_ESP_TIMER_IN_IRAM=y` (default): `esp_timer_start_once`, which
//!   the callbacks call to wake a parked PHY, in IRAM.
//! - No other owner of the radio: OpenThread (`CONFIG_OPENTHREAD_ENABLED`)
//!   or ESP-IDF's Zigbee SDK must not enable 802.15.4.
//!
//! # Validation level
//!
//! Host-tested only (fake ESP-IDF C API, `cargo check` for
//! `riscv32imafc-unknown-none-elf`). Nothing here has run on an ESP32-S31
//! yet; see the ESP32 platform guide for the hardware gates.

#![cfg_attr(not(test), no_std)]
#![allow(async_fn_in_trait)]

mod aes;
mod pending;
mod radio;
mod shared;
pub mod sys;
#[cfg(any(test, feature = "time-driver"))]
pub mod time_driver;

#[cfg(test)]
mod fake;
#[cfg(test)]
mod tests;

pub use aes::{IdfAes128, IdfAesEngine, IdfAesError};
pub use pending::ACK_PENDING_SOURCES;
pub use radio::{
    DEFAULT_TX_POWER_DBM, IDF_PARENT_ASSOCIATIONS, IDF_PARENT_EVENTS, IDF_PENDING_RX, IdfParentMac,
    IdfRadioError, IdfRadioPhy, IdfSoftMac, RadioStats, factory_eui64, radio_stats,
};
pub use shared::RX_RING_DEPTH;
pub use zigbee_mac::esp_shared::EntropyFailure;

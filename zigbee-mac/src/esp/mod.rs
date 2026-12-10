//! ESP32 MAC backend (ESP32-C6 / ESP32-H2 / ESP32-C5).
//!
//! The ESP32-C6/H2/C5 IEEE 802.15.4 radio (`esp-radio::ieee802154`) is exposed
//! through the portable [`crate::RadioPhy`] contract ([`EspRadioPhy`]) and
//! driven by the shared [`crate::SoftMacCore`] end-device MAC
//! ([`EspSoftMac`]): scan, association, polling, CSMA-CA backoff and frame
//! retries are the same code every other software-MAC backend runs.
//!
//! # Supported chips
//! - ESP32-C6 (RISC-V, 2.4 GHz WiFi + BLE + 802.15.4)
//! - ESP32-H2 (RISC-V, BLE + 802.15.4)
//! - ESP32-C5 (RISC-V, dual-band WiFi 6 + BLE + 802.15.4; esp-hal 1.1 /
//!   esp-radio 0.18 train, same patched 802.15.4 driver as C6/H2, see
//!   `vendor/esp-radio-0.18/LOCAL-PATCHES.md`)
//!
//! # Features
//! - Hardware auto-ACK and address filtering, software ACK-wait window
//! - EUI-64 address from eFuse, as ESP-IDF `esp_read_mac(ESP_MAC_IEEE802154)`
//!   (see `crate::esp_identity`)
//! - Bounded, fail-closed hardware AES-128 for Zigbee security
//! - Hardware RNG service while the RF subsystem is active
//! - Retained light sleep through [`crate::RadioPhy::sleep`] / `wake`
//! - Parent/router role ([`EspRouterMac`], feature `esp-parent`): Frame
//!   Pending in the hardware auto-ACK from a bounded source table

/// Body of `EspRadioPhy::energy_detect`: the hardware ED scan with the
/// `energy-detect` feature (local esp-radio patch), otherwise unsupported.
/// A macro keeps the default build token-for-token unchanged.
#[cfg(feature = "energy-detect")]
macro_rules! energy_detect_body {
    ($phy:expr, $duration_us:expr) => {
        energy_detect($phy, $duration_us).await
    };
}
#[cfg(not(feature = "energy-detect"))]
macro_rules! energy_detect_body {
    ($phy:expr, $duration_us:expr) => {
        Err(PhyError::Unsupported)
    };
}

mod radio_phy;

use crate::esp_aes::{AesDriver, AesRegisters};

pub use crate::esp_aes::AesEngineError;
pub use crate::esp_phy_track::PhyTrackStats;
pub use esp_radio::ieee802154::SuspendError;
#[cfg(feature = "esp32s31")]
pub use radio_phy::enable_s31_trng;
pub use radio_phy::{
    DEFAULT_TX_POWER_DBM, ESP_PENDING_RX, EspRadioPhy, EspSoftMac, phy_track_stats,
};
#[cfg(feature = "esp-parent")]
pub use radio_phy::{
    ESP_ACK_PENDING_SOURCES, ESP_PARENT_ASSOCIATIONS, ESP_PARENT_EVENTS, EspParentStats,
    EspRouterMac, parent_stats,
};

const AES_WAIT_LIMIT: u32 = 100_000;

/// [`AesRegisters`] over the AES register block of the selected chip's PAC
/// (`esp_hal::peripherals::AES::regs()`), not a fixed base address.
///
/// The C6, H2 and C5 PACs share the typical-mode layout used here: `KEY_n`
/// (+0x00), `TEXT_IN_n` (+0x20), `TEXT_OUT_n` (+0x30), `MODE` (+0x40),
/// `ENDIAN` (+0x44), `TRIGGER` (+0x48) and `STATE` (+0x4c). Every access is
/// a full 32-bit volatile word, in the same order as ESP-IDF's typical-mode
/// `aes_ll_*` sequence. The PAC supplies each register's address and the
/// access itself stays a plain volatile word, so the generated code matches
/// the former fixed-address implementation.
struct EspAesRegisters;

#[cfg(not(feature = "esp32s31"))]
fn release_aes_coupled_reset() {
    // ESP-IDF's C6/H2/C5 `aes_ll_reset_register()` clears the Digital Signature
    // reset after resetting AES: the two blocks share reset logic, and AES can
    // otherwise remain held in reset even though its own clock guard is live.
    //
    // Use the HAL's chip-specific PAC accessor rather than a fixed PCR offset:
    // DS_CONF is at 0xe0 on C6 and 0xdc on H2 (C5: PCR, from its PAC).
    esp_hal::peripherals::SYSTEM::regs()
        .ds_conf()
        .modify(|_, w| w.ds_rst_en().clear_bit());
}

/// ESP32-S31: ESP-IDF v6.1.1 `esp_hal_security/esp32s31/include/hal/aes_ll.h`
/// `aes_ll_reset_register()` releases the parent crypto and the Digital
/// Signature resets in `HP_SYS_CLKRST.CRYPTO_CTRL0` after the AES reset,
/// "otherwise AES is held in reset". esp-hal's AES clock guard only toggles
/// `crypto_aes_rst_en`.
#[cfg(feature = "esp32s31")]
fn release_aes_coupled_reset() {
    esp_hal::peripherals::HP_SYS_CLKRST::regs()
        .crypto_ctrl0()
        .modify(|_, w| w.crypto_rst_en().clear_bit().crypto_ds_rst_en().clear_bit());
}

impl EspAesRegisters {
    #[inline(always)]
    fn read(register: *const u32) -> u32 {
        // SAFETY: `register` is a word of the PAC's AES register block, and
        // `EspAesEngine` retains the unique AES peripheral token (and with it
        // the AES clock and reset) while these registers are used.
        unsafe { register.read_volatile() }
    }

    #[inline(always)]
    fn write(register: *mut u32, value: u32) {
        // SAFETY: as in `read`. The values written are valid for each
        // register on C6, H2 and C5: KEY/TEXT_IN words take any value,
        // ENDIAN and MODE get 0 and TRIGGER gets 1.
        unsafe { register.write_volatile(value) }
    }

    /// Little-endian word `index` (0..4) of a 16-byte block.
    #[inline(always)]
    fn le_word(bytes: &[u8; 16], index: usize) -> u32 {
        let start = index * 4;
        u32::from_le_bytes([
            bytes[start],
            bytes[start + 1],
            bytes[start + 2],
            bytes[start + 3],
        ])
    }
}

impl AesRegisters for EspAesRegisters {
    fn state(&mut self) -> u32 {
        Self::read(esp_hal::peripherals::AES::regs().state().as_ptr()) & 0x03
    }

    fn configure_aes128_encrypt(&mut self) {
        let aes = esp_hal::peripherals::AES::regs();
        // ENDIAN 0 (little-endian words, the reset value), then MODE 0
        // (AES-128 encryption).
        Self::write(aes.endian().as_ptr(), 0);
        Self::write(aes.mode().as_ptr(), 0);
    }

    fn write_key(&mut self, key: &[u8; 16]) {
        let aes = esp_hal::peripherals::AES::regs();
        for index in 0..4 {
            Self::write(aes.key(index).as_ptr(), Self::le_word(key, index));
        }
    }

    fn write_input(&mut self, input: &[u8; 16]) {
        let aes = esp_hal::peripherals::AES::regs();
        for index in 0..4 {
            Self::write(aes.text_in(index).as_ptr(), Self::le_word(input, index));
        }
    }

    fn trigger(&mut self) {
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        Self::write(esp_hal::peripherals::AES::regs().trigger().as_ptr(), 1);
    }

    fn read_output(&mut self, output: &mut [u8; 16]) {
        let aes = esp_hal::peripherals::AES::regs();
        for index in 0..4 {
            let start = index * 4;
            output[start..start + 4]
                .copy_from_slice(&Self::read(aes.text_out(index).as_ptr()).to_le_bytes());
        }
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }
}

struct EspAesEngine<'d> {
    _peripheral: esp_hal::aes::Aes<'d>,
    driver: AesDriver<EspAesRegisters>,
}

impl<'d> EspAesEngine<'d> {
    fn new(peripheral: esp_hal::peripherals::AES<'d>) -> Result<Self, AesEngineError> {
        let peripheral = esp_hal::aes::Aes::new(peripheral);
        release_aes_coupled_reset();
        let mut driver = AesDriver::new(EspAesRegisters, AES_WAIT_LIMIT);
        driver.self_test()?;
        Ok(Self {
            _peripheral: peripheral,
            driver,
        })
    }

    fn encrypt_block(
        &mut self,
        key: &[u8; 16],
        block: &mut [u8; 16],
    ) -> Result<(), AesEngineError> {
        let input = *block;
        self.driver.encrypt(key, &input, block)
    }
}

struct EspHardwareAes128<'engine, 'peripheral> {
    engine: &'engine mut EspAesEngine<'peripheral>,
    key: zigbee_crypto::AesKey,
}

impl<'engine, 'peripheral> EspHardwareAes128<'engine, 'peripheral> {
    fn new(engine: &'engine mut EspAesEngine<'peripheral>, key: zigbee_crypto::AesKey) -> Self {
        Self { engine, key }
    }
}

impl zigbee_crypto::Aes128Forward for EspHardwareAes128<'_, '_> {
    type Error = AesEngineError;

    #[inline(always)]
    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
        self.engine.encrypt_block(&self.key, block)
    }
}

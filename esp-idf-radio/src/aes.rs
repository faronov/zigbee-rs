//! AES-128 for zigbee-rs CCM*/AES-MMO on ESP-IDF's AES driver.
//!
//! # Locking
//!
//! `esp_aes_crypt_ecb` (`mbedtls/port/aes/esp_aes.c`) takes the AES hardware
//! itself for every block: `esp_aes_acquire_hardware()` then
//! `esp_aes_release_hardware()`. On the ESP32-S31 (`SOC_AES_GDMA`) that is
//! `esp_crypto_sha_aes_lock_acquire()`, a blocking FreeRTOS lock shared with
//! SHA, so a block from the Zigbee task and the hub's TLS (mbedTLS uses the
//! same engine) serialise instead of corrupting each other; on chips without
//! AES DMA it is a spinlock with interrupts off for the ~200-cycle block.
//! The lock holder is the calling task, so AES must only be used from task
//! context, never from an interrupt (this crate never does).
//!
//! With `CONFIG_MBEDTLS_AES_HW_SMALL_DATA_LEN_OPTIM=y` (ESP-IDF default) a
//! single block runs in the engine's typical (block) mode on the caller's
//! buffers; without it, it goes through the AES DMA path, which bounces
//! buffers that are not DMA-capable through an allocation.
//!
//! The key is loaded into the context on every block (`esp_aes_setkey` is a
//! 16-byte copy), because `esp_aes_crypt_ecb` re-writes it to the hardware
//! on every call anyway: there is no stale-key state.
//!
//! # Fail-closed start-up
//!
//! [`IdfAesEngine::new`] runs the same two AES-128 known-answer tests as the
//! esp-hal backend (`zigbee_mac::esp_shared::AES_128_KATS`) and refuses an
//! engine that does not reproduce them.

use zigbee_mac::esp_shared::AES_128_KATS;

use crate::sys;

/// AES engine failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IdfAesError {
    /// `esp_aes_setkey` refused the key (its return code).
    SetKey(i32),
    /// `esp_aes_crypt_ecb` failed (its return code).
    Crypt(i32),
    /// Known-answer test `n` (1-based) produced a wrong ciphertext.
    KnownAnswerTestFailed(u8),
}

/// ESP-IDF's AES driver, verified by its start-up KATs.
pub struct IdfAesEngine {
    context: sys::EspAesContext,
}

impl IdfAesEngine {
    /// Initialise an `esp_aes_context` and run the start-up KATs.
    pub fn new() -> Result<Self, IdfAesError> {
        let mut engine = Self {
            context: sys::EspAesContext::ZEROED,
        };
        // SAFETY: a valid context; `esp_aes_init` only clears it.
        unsafe { sys::esp_aes_init(&mut engine.context) };
        engine.self_test()?;
        Ok(engine)
    }

    fn self_test(&mut self) -> Result<(), IdfAesError> {
        for (index, (key, plaintext, ciphertext)) in AES_128_KATS.iter().enumerate() {
            let mut output = [0u8; 16];
            self.encrypt(key, plaintext, &mut output)?;
            if output != *ciphertext {
                return Err(IdfAesError::KnownAnswerTestFailed(index as u8 + 1));
            }
        }
        Ok(())
    }

    /// AES-128 encrypt one block. `output` is written only on success.
    pub fn encrypt(
        &mut self,
        key: &[u8; 16],
        input: &[u8; 16],
        output: &mut [u8; 16],
    ) -> Result<(), IdfAesError> {
        // SAFETY: valid context and a 16-byte key.
        let result = unsafe { sys::esp_aes_setkey(&mut self.context, key.as_ptr(), 128) };
        if result != 0 {
            return Err(IdfAesError::SetKey(result));
        }
        // Separate input and output buffers (the driver's fault check reads
        // the input words before the engine writes the output).
        let mut block = [0u8; 16];
        // SAFETY: valid context, 16-byte input and output buffers.
        let result = unsafe {
            sys::esp_aes_crypt_ecb(
                &mut self.context,
                sys::ESP_AES_ENCRYPT,
                input.as_ptr(),
                block.as_mut_ptr(),
            )
        };
        if result != 0 {
            return Err(IdfAesError::Crypt(result));
        }
        *output = block;
        Ok(())
    }
}

impl Drop for IdfAesEngine {
    fn drop(&mut self) {
        // SAFETY: the context was initialised by `esp_aes_init`; `esp_aes_free`
        // zeroises it (key included).
        unsafe { sys::esp_aes_free(&mut self.context) };
    }
}

/// One CCM*/MMO key on the engine ([`zigbee_crypto::Aes128Forward`]).
pub struct IdfAes128<'engine> {
    engine: &'engine mut IdfAesEngine,
    key: zigbee_crypto::AesKey,
}

impl<'engine> IdfAes128<'engine> {
    pub(crate) fn new(engine: &'engine mut IdfAesEngine, key: zigbee_crypto::AesKey) -> Self {
        Self { engine, key }
    }
}

impl zigbee_crypto::Aes128Forward for IdfAes128<'_> {
    type Error = IdfAesError;

    fn encrypt_block(&mut self, block: &mut [u8; 16]) -> Result<(), Self::Error> {
        let input = *block;
        self.engine.encrypt(&self.key, &input, block)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake;
    use zigbee_crypto::Aes128Forward;

    #[test]
    fn start_up_kats_pass_through_the_idf_driver() {
        let _env = fake::Env::new();
        let mut engine = IdfAesEngine::new().unwrap();
        // init + 2 × (setkey + crypt_ecb).
        assert_eq!(fake::aes_calls(), (1, 2, 2));
        let mut block = [0x11; 16];
        let key = [0x22; 16];
        IdfAes128::new(&mut engine, key)
            .encrypt_block(&mut block)
            .unwrap();
        assert_eq!(block, fake::software_aes(&key, &[0x11; 16]));
        drop(engine);
        assert_eq!(fake::aes_frees(), 1);
    }

    #[test]
    fn a_wrong_ciphertext_refuses_the_engine() {
        let _env = fake::Env::new();
        fake::set_aes_corrupt(true);
        assert_eq!(
            IdfAesEngine::new().err(),
            Some(IdfAesError::KnownAnswerTestFailed(1))
        );
    }

    #[test]
    fn driver_errors_are_surfaced_and_leave_the_block_unchanged() {
        let _env = fake::Env::new();
        let mut engine = IdfAesEngine::new().unwrap();
        fake::set_aes_crypt_result(-0x21);
        let mut block = [0x33; 16];
        assert_eq!(
            IdfAes128::new(&mut engine, [0; 16]).encrypt_block(&mut block),
            Err(IdfAesError::Crypt(-0x21))
        );
        assert_eq!(block, [0x33; 16]);
        fake::set_aes_crypt_result(-0x21);
        assert_eq!(IdfAesEngine::new().err(), Some(IdfAesError::Crypt(-0x21)));
    }
}

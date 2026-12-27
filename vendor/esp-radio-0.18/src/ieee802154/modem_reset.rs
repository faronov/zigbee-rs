//! Reset of the modem before the first use (local patch
//! `ieee802154-modem-reset`, see `LOCAL-PATCHES.md`).
//!
//! A restart by software, a watchdog of the core or the USB port resets the
//! CPU and the digital core, but the radio keeps what the running receiver
//! left in it, and the PHY calibration of the next start then goes wrong: an
//! ESP32-H2 lost more than 25 dB of sensitivity until its next power cycle.
//! ESP-IDF resets the modem at each of its restarts
//! (`esp_system_reset_modules_on_exit`), esp-hal does not. Here it is done at
//! the start, so it also helps after an image or a loader that did not.

/// Reset every modem block, once per boot. Call before its clocks are set up.
///
/// Not in images that also have Wi-Fi or Bluetooth: they share the modem and
/// may be running already.
#[cfg(not(any(feature = "wifi", feature = "ble")))]
pub(super) fn reset_modem_once() {
    use core::sync::atomic::{AtomicBool, Ordering};

    static DONE: AtomicBool = AtomicBool::new(false);
    if DONE.load(Ordering::Relaxed) {
        return;
    }
    DONE.store(true, Ordering::Relaxed);

    // The registers and the order of ESP-IDF's `system_internal.c`: v5.5.1
    // for the C6, H2 and C5, master for the S31. The H2 has no reset of the
    // single blocks there.
    #[cfg(any(feature = "esp32c6", feature = "esp32c5", feature = "esp32s31"))]
    {
        use esp_hal::peripherals::{MODEM_LPCON, MODEM_SYSCON};
        #[cfg(feature = "esp32s31")]
        esp_hal::peripherals::HP_SYS_CLKRST::regs()
            .modem_conf()
            .modify(|_, w| w.modem_apb_clk_en().set_bit());
        let blocks = MODEM_SYSCON::regs().modem_rst_conf();
        // SAFETY: every bit of the register is the reset of one block.
        blocks.write(|w| unsafe { w.bits(u32::MAX) });
        blocks.write(|w| unsafe { w.bits(0) });
        let blocks = MODEM_LPCON::regs().rst_conf();
        // SAFETY: as above.
        blocks.write(|w| unsafe { w.bits(u32::MAX) });
        blocks.write(|w| unsafe { w.bits(0) });
    }

    #[cfg(any(feature = "esp32h2", feature = "esp32c5"))]
    let modem = esp_hal::peripherals::PCR::regs().modem_conf();
    #[cfg(feature = "esp32c6")]
    let modem = esp_hal::peripherals::PCR::regs().modem_apb_conf();
    #[cfg(feature = "esp32s31")]
    let modem = esp_hal::peripherals::HP_SYS_CLKRST::regs().modem_conf();
    #[cfg(any(
        feature = "esp32h2",
        feature = "esp32c5",
        feature = "esp32c6",
        feature = "esp32s31"
    ))]
    {
        modem.modify(|_, w| w.modem_rst_en().set_bit());
        modem.modify(|_, w| w.modem_rst_en().clear_bit());
    }
}

#[cfg(any(feature = "wifi", feature = "ble"))]
pub(super) fn reset_modem_once() {}

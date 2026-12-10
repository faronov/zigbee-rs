//! Console input polled from the USB-Serial-JTAG RX FIFO; output through
//! stdout (ESP-IDF's default VFS).
//!
//! The USB-Serial-JTAG driver is never installed: on the ESP32-S31 (ESP-IDF
//! v6.1.1, chip revision v0.0) `usb_serial_jtag_driver_install` put CPU0
//! into an interrupt storm and the interrupt watchdog reset the board on
//! every boot (zigbee-rs-hub, `firmware/espapp/src/console.rs`). Without
//! the driver the VFS cannot read without blocking, so the lab reads `EP1`
//! while `EP1_CONF.SERIAL_OUT_EP_DATA_AVAIL` is set, as the VFS's own
//! no-driver path does (ESP-IDF v6.1.1
//! `soc/esp32s31/register/soc/usb_serial_jtag_reg.h`, base
//! `DR_REG_USB_SERIAL_JTAG_BASE` 0x2039_1000), and the caller sleeps 20 ms
//! (or listens to the radio for 20 ms) when the FIFO is empty.

use std::io::Write;

/// `DR_REG_USB_SERIAL_JTAG_BASE` (ESP-IDF v6.1.1 `soc/esp32s31/register/soc/reg_base.h`).
const USB_SERIAL_JTAG_BASE: usize = 0x2039_1000;
/// `USB_SERIAL_JTAG_EP1_REG`: reading it pops one received byte.
const EP1: *const u32 = USB_SERIAL_JTAG_BASE as *const u32;
/// `USB_SERIAL_JTAG_EP1_CONF_REG`.
const EP1_CONF: *const u32 = (USB_SERIAL_JTAG_BASE + 0x4) as *const u32;
/// `USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL`.
const SERIAL_OUT_EP_DATA_AVAIL: u32 = 1 << 2;

/// One received byte, if the RX FIFO has one.
pub fn read_byte() -> Option<u8> {
    // SAFETY: word registers of the S31's USB-Serial-JTAG block, read
    // volatile; reading EP1 pops one byte. The lab thread is the only
    // reader (no driver is installed).
    unsafe {
        (EP1_CONF.read_volatile() & SERIAL_OUT_EP_DATA_AVAIL != 0)
            .then(|| (EP1.read_volatile() & 0xff) as u8)
    }
}

/// Write `text` and flush (stdout is line-buffered; echo has no newline).
pub fn out(text: &str) {
    let mut stdout = std::io::stdout();
    let _ = stdout.write_all(text.as_bytes());
    let _ = stdout.flush();
}

/// Write one line (`\n`; the VFS turns it into CRLF).
pub fn line(text: core::fmt::Arguments<'_>) {
    let mut stdout = std::io::stdout();
    let _ = writeln!(stdout, "{text}");
    let _ = stdout.flush();
}

macro_rules! outln {
    () => {
        $crate::console::out("\n")
    };
    ($($arg:tt)*) => {
        $crate::console::line(format_args!($($arg)*))
    };
}

//! Console output on USB-Serial/JTAG that does not drop lines under load.
//!
//! esp-println gives up on a full FIFO after a short busy-wait (50 000
//! iterations) and then drops everything until the FIFO drains. On the
//! ESP32-S31 at 320 MHz that is well under the host's 1 ms USB polling
//! interval, so bursts of `received:` lines were lost while the host was
//! reading: the counters went on, the lines did not appear. This writer
//! waits up to [`HOST_TIMEOUT`] per 64-byte packet for a host that is
//! reading. Once a wait has timed out (no host), it stops waiting and drops
//! output until the FIFO has room again, counting the dropped lines
//! ([`dropped_lines`]).

use core::cell::RefCell;
use core::fmt::{self, Write};
use core::sync::atomic::{AtomicU32, Ordering};

use critical_section::Mutex;
use esp_hal::Blocking;
use esp_hal::time::{Duration, Instant};
use esp_hal::usb::usb_serial_jtag::UsbSerialJtagTx;

/// Longest wait for the host to take one packet.
const HOST_TIMEOUT: Duration = Duration::from_millis(50);

static TX: Mutex<RefCell<Option<Writer>>> = Mutex::new(RefCell::new(None));
static DROPPED_LINES: AtomicU32 = AtomicU32::new(0);

struct Writer {
    tx: UsbSerialJtagTx<'static, Blocking>,
    /// The last wait timed out: do not wait again until the FIFO has room.
    host_absent: bool,
    /// Bytes dropped in the current line.
    dropping: bool,
}

impl Writer {
    fn put(&mut self, byte: u8) {
        if self.dropping {
            return;
        }
        let start = Instant::now();
        loop {
            match self.tx.write_byte_nb(byte) {
                Ok(()) => {
                    self.host_absent = false;
                    return;
                }
                Err(_) => {
                    let _ = self.tx.flush_tx_nb();
                    if self.host_absent || start.elapsed() > HOST_TIMEOUT {
                        self.host_absent = true;
                        self.dropping = true;
                        return;
                    }
                }
            }
        }
    }
}

impl Write for Writer {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        for byte in text.bytes() {
            self.put(byte);
        }
        Ok(())
    }
}

/// Take over the transmit half of USB-Serial/JTAG.
pub fn init(tx: UsbSerialJtagTx<'static, Blocking>) {
    critical_section::with(|cs| {
        TX.borrow(cs).replace(Some(Writer {
            tx,
            host_absent: false,
            dropping: false,
        }));
    });
}

/// Write one line (`args` and CR LF), flushing it to the host.
pub fn line(args: fmt::Arguments<'_>) {
    critical_section::with(|cs| {
        if let Some(writer) = TX.borrow(cs).borrow_mut().as_mut() {
            writer.dropping = false;
            let _ = writer.write_fmt(args);
            let _ = writer.write_str("\r\n");
            let _ = writer.tx.flush_tx_nb();
            if writer.dropping {
                DROPPED_LINES.fetch_add(1, Ordering::Relaxed);
            }
        }
    });
}

/// Write `args` without a line end (echo).
pub fn text(args: fmt::Arguments<'_>) {
    critical_section::with(|cs| {
        if let Some(writer) = TX.borrow(cs).borrow_mut().as_mut() {
            writer.dropping = false;
            let _ = writer.write_fmt(args);
            let _ = writer.tx.flush_tx_nb();
        }
    });
}

/// Lines (partly) dropped because no host was reading.
pub fn dropped_lines() -> u32 {
    DROPPED_LINES.load(Ordering::Relaxed)
}

/// `println!` on the console.
#[macro_export]
macro_rules! outln {
    () => { $crate::console::line(format_args!("")) };
    ($($arg:tt)*) => { $crate::console::line(format_args!($($arg)*)) };
}

/// `print!` on the console.
#[macro_export]
macro_rules! out {
    ($($arg:tt)*) => { $crate::console::text(format_args!($($arg)*)) };
}

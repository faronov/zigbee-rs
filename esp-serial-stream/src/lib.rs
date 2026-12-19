//! Non-blocking serial byte streams for the ESP32-H2/C6/S31 host links.
//!
//! Two transports carry a host protocol (ZRHP) between a Zigbee NCP and its
//! host, and both must keep the Zigbee loop running whatever the host does:
//!
//! * [`usj::UsjStream`] — USB-Serial-JTAG CDC-ACM. Interrupt-driven receive
//!   ring with USB NAK back-pressure, non-blocking IN FIFO writes, short
//!   packet at every burst end ([`usb_burst`]).
//! * [`uart::UartDmaStream`] — UART with UHCI GDMA receive (keeps receiving
//!   through flash-erase stalls with interrupts masked) and DMA transmit,
//!   optional RTS/CTS, runtime rate changes.
//!
//! Nothing here knows about frames: the streams move bytes, count line
//! faults and report USB line activity. Pin routing belongs to the board
//! crate; which transport an image uses is a product decision.
//!
//! Receive notification ([`set_rx_notify`]): both streams call a
//! product-registered function from their receive interrupt when host bytes
//! arrive (USJ: an OUT packet drained into the ring; UART: a receive DMA
//! descriptor closed at UART idle, the GDMA "successful EOF"), so a loop
//! waiting on something else (an NCP's radio receive window) can end its
//! wait at once instead of polling the stream.
//!
//! The pure parts ([`ring`], [`usb_burst`]) are host-tested. The drivers
//! exist only for the chip target and are build-checked; their behaviour on
//! hardware (USJ throughput and host-absent handling, UART DMA receive
//! under flash load, rate switching) is still an open hardware gate.
//!
//! ESP32-S31 (feature `esp32s31`, esp-hal 1.2): [`usj::UsjStream`] only.
//! Its USB_DEVICE registers have the same fields as the C6/H2's and esp-hal
//! 1.2.3 has the USB-Serial-JTAG driver for it (under `esp_hal::usb`); the
//! UHCI UART stream is not ported. Build-checked only.

#![cfg_attr(not(test), no_std)]

pub mod ring;
pub mod usb_burst;

use core::sync::atomic::{AtomicUsize, Ordering};

/// The registered receive notification (`fn()` as an address; 0: none).
static RX_NOTIFY: AtomicUsize = AtomicUsize::new(0);

/// Register `notify` (or remove it with `None`), called from the streams'
/// receive interrupts whenever host bytes arrived. It runs in interrupt
/// context: it must be short and must not block (set a flag, wake a task).
pub fn set_rx_notify(notify: Option<fn()>) {
    RX_NOTIFY.store(notify.map_or(0, |f| f as usize), Ordering::Release);
}

/// Call the registered receive notification, if any.
#[cfg_attr(not(target_os = "none"), allow(dead_code))]
pub(crate) fn notify_rx() {
    let address = RX_NOTIFY.load(Ordering::Acquire);
    if address != 0 {
        // SAFETY: only `set_rx_notify` stores a nonzero value, and it is a
        // `fn()` pointer.
        let notify: fn() = unsafe { core::mem::transmute::<usize, fn()>(address) };
        notify();
    }
}

#[cfg(test)]
mod notify_tests {
    use super::*;
    use std::sync::atomic::AtomicU32;

    static CALLS: AtomicU32 = AtomicU32::new(0);

    fn count() {
        CALLS.fetch_add(1, Ordering::SeqCst);
    }

    #[test]
    fn the_registered_notification_runs_until_removed() {
        notify_rx();
        assert_eq!(CALLS.load(Ordering::SeqCst), 0);
        set_rx_notify(Some(count));
        notify_rx();
        notify_rx();
        assert_eq!(CALLS.load(Ordering::SeqCst), 2);
        set_rx_notify(None);
        notify_rx();
        assert_eq!(CALLS.load(Ordering::SeqCst), 2);
    }
}

#[cfg(all(target_os = "none", any(feature = "esp32h2", feature = "esp32c6")))]
pub mod uart;
#[cfg(all(
    target_os = "none",
    any(feature = "esp32h2", feature = "esp32c6", feature = "esp32s31")
))]
pub mod usj;

#[cfg(any(
    all(feature = "esp32h2", feature = "esp32c6"),
    all(feature = "esp32h2", feature = "esp32s31"),
    all(feature = "esp32c6", feature = "esp32s31"),
))]
compile_error!("select at most one of the esp32h2, esp32c6 or esp32s31 features");

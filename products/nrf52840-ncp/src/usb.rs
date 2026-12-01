//! USB CDC-ACM host link (`transport-usb`): the nRF52840's USBD through
//! `embassy-usb`, bridged to the NCP's non-blocking byte stream by two
//! pipes.
//!
//! * [`pump_rx`] reads OUT packets into [`RX_PIPE`] and waits while the
//!   pipe is full, so the host is flow-controlled by USB NAKs and no byte is
//!   dropped (ZRHP credits bound what the host may send, spec 6.2).
//! * [`pump_tx`] sends [`TX_PIPE`] in 64-byte IN packets and ends a run
//!   whose last packet was full-sized with a zero-length packet, so the
//!   host's read completes (CDC-ACM bulk transfers end at a short packet).
//! * Output waits for a reader. A host that stops reading while its port
//!   is closed (Linux cdc-acm) issues no IN tokens, so the packet in hand
//!   and [`TX_PIPE`] are sent to the next host that opens the port (the
//!   NCP's writes stop once the pipe is full); that host's session
//!   handshake rejects them (spec 5.5: input flushed before `RESET_REQ`,
//!   frames of another session discarded). Queued output is dropped only
//!   when the device loses its configuration (USB reset, unplug).
//!
//! The composition root spawns [`run_device`], [`pump_rx`] and
//! [`pump_tx`] as executor tasks.

use embassy_nrf::peripherals::USBD;
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::{Builder, Config, UsbDevice};
use ncp_coordinator_app::transport::{HostTransport, TransportInfo};

pub type UsbDriver = Driver<'static, USBD, HardwareVbusDetect>;

/// Full-speed bulk packet size.
const PACKET: usize = 64;
/// Host → NCP bytes not yet read by the NCP.
pub const RX_PIPE_BYTES: usize = 4096;
/// NCP → host bytes not yet sent.
pub const TX_PIPE_BYTES: usize = 4096;

pub static RX_PIPE: Pipe<CriticalSectionRawMutex, RX_PIPE_BYTES> = Pipe::new();
pub static TX_PIPE: Pipe<CriticalSectionRawMutex, TX_PIPE_BYTES> = Pipe::new();

/// The USB device and the CDC-ACM halves.
pub struct UsbParts {
    pub device: UsbDevice<'static, UsbDriver>,
    pub sender: Sender<'static, UsbDriver>,
    pub receiver: Receiver<'static, UsbDriver>,
}

struct Storage {
    config_descriptor: [u8; 256],
    bos_descriptor: [u8; 64],
    msos_descriptor: [u8; 0],
    control: [u8; 64],
    state: State<'static>,
    serial: [u8; 16],
}

/// Build the CDC-ACM device. `serial` is the USB serial number (16 hex
/// digits of the factory EUI-64). Call once.
pub fn build(driver: UsbDriver, product: &'static str, serial: [u8; 16]) -> UsbParts {
    static mut STORAGE: Option<Storage> = None;
    // SAFETY: called once from `main` before the USB tasks run; the
    // storage is never touched again except through the `'static`
    // borrows handed to embassy-usb.
    let storage = unsafe {
        let slot = &mut *(&raw mut STORAGE);
        assert!(slot.is_none(), "usb::build called twice");
        slot.insert(Storage {
            config_descriptor: [0; 256],
            bos_descriptor: [0; 64],
            msos_descriptor: [],
            control: [0; 64],
            state: State::new(),
            serial,
        })
    };
    let serial = core::str::from_utf8(&storage.serial).unwrap_or("0000000000000000");
    let mut config = Config::new(crate::USB_VID, crate::USB_PID);
    config.manufacturer = Some(crate::MANUFACTURER);
    config.product = Some(product);
    config.serial_number = Some(serial);
    config.max_power = 100;
    config.max_packet_size_0 = 64;
    // Interface Association Descriptor (CDC control + data).
    config.device_class = 0xEF;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x01;
    config.composite_with_iads = true;
    let mut builder = Builder::new(
        driver,
        config,
        &mut storage.config_descriptor,
        &mut storage.bos_descriptor,
        &mut storage.msos_descriptor,
        &mut storage.control,
    );
    let class = CdcAcmClass::new(&mut builder, &mut storage.state, PACKET as u16);
    let (sender, receiver) = class.split();
    UsbParts {
        device: builder.build(),
        sender,
        receiver,
    }
}

/// Run the USB device (enumeration, control requests, suspend/resume).
pub async fn run_device(mut device: UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

/// Host → [`RX_PIPE`].
pub async fn pump_rx(mut receiver: Receiver<'static, UsbDriver>) -> ! {
    let mut packet = [0u8; PACKET];
    loop {
        receiver.wait_connection().await;
        while let Ok(count) = receiver.read_packet(&mut packet).await {
            RX_PIPE.write_all(&packet[..count]).await;
        }
    }
}

/// [`TX_PIPE`] → host.
pub async fn pump_tx(mut sender: Sender<'static, UsbDriver>) -> ! {
    let mut packet = [0u8; PACKET];
    loop {
        TX_PIPE.clear();
        sender.wait_connection().await;
        loop {
            let count = TX_PIPE.read(&mut packet).await;
            if sender.write_packet(&packet[..count]).await.is_err() {
                break;
            }
            if count == PACKET && TX_PIPE.is_empty() && sender.write_packet(&[]).await.is_err() {
                break;
            }
        }
    }
}

/// The NCP side of the pipes.
pub struct UsbHost;

impl HostTransport for UsbHost {
    fn read(&mut self, buf: &mut [u8]) -> usize {
        RX_PIPE.try_read(buf).unwrap_or(0)
    }

    fn write(&mut self, data: &[u8]) -> usize {
        TX_PIPE.try_write(data).unwrap_or(0)
    }

    fn tx_backlog(&self) -> usize {
        TX_PIPE.len()
    }

    fn info(&self) -> TransportInfo {
        crate::transport::USB_INFO
    }
}

impl UsbHost {
    /// Nothing queued (drain before a reset).
    pub fn tx_idle(&self) -> bool {
        TX_PIPE.is_empty()
    }
}

/// USB serial number: the factory EUI-64 as 16 upper-case hex digits.
pub fn serial_number(eui64: [u8; 8]) -> [u8; 16] {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut out = [0u8; 16];
    for (i, byte) in eui64.iter().rev().enumerate() {
        out[2 * i] = HEX[usize::from(byte >> 4)];
        out[2 * i + 1] = HEX[usize::from(byte & 0xF)];
    }
    out
}

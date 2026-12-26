//! Low-level [IEEE 802.15.4] driver for the ESP32-C6 and ESP32-H2.
//!
//! Implements the PHY/MAC layers of the IEEE 802.15.4 protocol stack, and
//! supports sending and receiving of raw frames.
//!
//! This module is intended to be used to implement support for higher-level
//! communication protocols, for example [esp-openthread].
//!
//! Note that this module currently requires you to enable the `unstable` feature
//! on `esp-hal`.
//!
//! NOTE: Coexistence with Wi-Fi or Bluetooth is currently not possible. If you do it anyway,
//! things will break.
//!
//! [IEEE 802.15.4]: https://en.wikipedia.org/wiki/IEEE_802.15.4
//! [esp-openthread]: https://github.com/esp-rs/esp-openthread

// esp-radio 0.18/1.0 port: the crate denies `missing_docs`; upstream's
// own `ieee802154/mod.rs` allows it the same way.
#![allow(missing_docs)]

use byte::{BytesExt, TryRead};
use esp_hal::peripherals::IEEE802154;
// esp-radio 0.18/1.0 port: the PHY guards moved from `esp_hal::clock` to `esp_phy`.
use esp_phy::{PhyClockGuard, PhyInitGuard};
use esp_sync::NonReentrantMutex;
use ieee802154::mac::{self, FooterMode, FrameSerDesContext};

use self::{
    frame::FRAME_SIZE,
    pib::{CONFIG_IEEE802154_CCA_THRESHOLD, IEEE802154_FRAME_EXT_ADDR_SIZE},
    raw::*,
};
pub use self::{
    frame::{Frame, ReceivedFrame},
    pib::{CcaMode, PendingMode},
    raw::RawReceived,
};
#[cfg(feature = "ieee802154-ack-pending")]
pub use self::raw::AckPendingFn;
#[cfg(feature = "ieee802154-triggered-tx")]
pub use self::raw::{TRIGGERED_LATE_US, TriggerFn, TriggeredOutcome};

mod cca;
mod fcf;
mod frame;
mod hal;
mod pib;
mod raw;
mod rx_queue;
#[cfg(feature = "ieee802154-triggered-tx")]
mod stall;
mod suspend;
pub use cca::CcaRefusal;
pub use suspend::SuspendError;

/// IEEE 802.15.4 errors
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The requested data is bigger than available range, and/or the offset is
    /// invalid.
    Incomplete,

    /// The requested data content is invalid.
    BadInput,
    /// A previous transmission or hardware ACK is still active.
    Busy,
    /// Resume the radio before transmitting.
    Sleeping,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Incomplete => write!(f, "Incomplete data."),
            Error::BadInput => write!(f, "Bad input data."),
            Error::Busy => write!(f, "Radio busy."),
            Error::Sleeping => write!(f, "Radio suspended."),
        }
    }
}

impl core::error::Error for Error {}

impl From<byte::Error> for Error {
    fn from(err: byte::Error) -> Self {
        match err {
            byte::Error::Incomplete | byte::Error::BadOffset(_) => Error::Incomplete,
            byte::Error::BadInput { .. } => Error::BadInput,
        }
    }
}

/// IEEE 802.15.4 driver configuration
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    pub auto_ack_tx: bool,
    pub auto_ack_rx: bool,
    pub enhance_ack_tx: bool,
    pub promiscuous: bool,
    pub coordinator: bool,
    pub rx_when_idle: bool,
    pub txpower: i8,
    pub channel: u8,
    pub cca_threshold: i8,
    pub cca_mode: CcaMode,
    pub pan_id: Option<u16>,
    pub short_addr: Option<u16>,
    pub ext_addr: Option<u64>,
    pub rx_queue_size: usize,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            auto_ack_tx: Default::default(),
            auto_ack_rx: Default::default(),
            enhance_ack_tx: Default::default(),
            promiscuous: Default::default(),
            coordinator: Default::default(),
            rx_when_idle: Default::default(),
            txpower: 10,
            channel: 15,
            cca_threshold: CONFIG_IEEE802154_CCA_THRESHOLD,
            cca_mode: CcaMode::Ed,
            pan_id: None,
            short_addr: None,
            ext_addr: None,
            rx_queue_size: 10,
        }
    }
}

/// IEEE 802.15.4 driver
#[derive(Debug)]
pub struct Ieee802154<'a> {
    _align: u32,
    transmit_buffer: [u8; FRAME_SIZE],
    radio: IEEE802154<'a>,
    _phy_clock_guard: PhyClockGuard<'a>,
    phy_init_guard: Option<PhyInitGuard<'a>>,
}

impl<'a> Ieee802154<'a> {
    /// Construct a new driver, enabling the IEEE 802.15.4 radio in the process
    ///
    /// NOTE: Coexistence with Wi-Fi or Bluetooth is currently not possible. If you do it anyway,
    /// things will break.
    pub fn new(mut radio: IEEE802154<'a>) -> Self {
        let (_phy_clock_guard, phy_init_guard) = esp_ieee802154_enable(&mut radio);
        Self {
            _align: 0,
            transmit_buffer: [0u8; FRAME_SIZE],
            radio,
            _phy_clock_guard,
            phy_init_guard: Some(phy_init_guard),
        }
    }

    /// Set the configuration for the driver
    pub fn set_config(&mut self, cfg: Config) {
        set_auto_ack_tx(cfg.auto_ack_tx);
        set_auto_ack_rx(cfg.auto_ack_rx);
        set_enhance_ack_tx(cfg.enhance_ack_tx);
        set_promiscuous(cfg.promiscuous);
        set_coordinator(cfg.coordinator);
        set_rx_when_idle(cfg.rx_when_idle);
        set_tx_power(cfg.txpower);
        set_channel(cfg.channel);
        set_cca_theshold(cfg.cca_threshold);
        set_cca_mode(cfg.cca_mode);

        if let Some(pan_id) = cfg.pan_id {
            set_panid(0, pan_id);
        }

        if let Some(short_addr) = cfg.short_addr {
            set_short_address(0, short_addr);
        }

        if let Some(ext_addr) = cfg.ext_addr {
            let mut address = [0u8; IEEE802154_FRAME_EXT_ADDR_SIZE];
            address.copy_from_slice(&ext_addr.to_be_bytes()); // LE or BE?

            set_extended_address(0, address);
        }

        raw::set_queue_size(cfg.rx_queue_size);
    }

    /// Start receiving frames
    pub fn start_receive(&mut self) {
        self.resume();
        ieee802154_receive();
    }

    /// Stop a quiet MAC, retaining its registers, software queues and configuration.
    ///
    /// A queued/raced receive, active TX/ACK, or pending interrupt vetoes sleep.
    /// On a veto the PHY remains enabled. CPU/top/modem register domains must
    /// remain retained until `resume`; this does not support reset-on-wake sleep.
    pub fn try_suspend(&mut self) -> Result<(), SuspendError> {
        self.try_suspend_with(false)
    }

    /// [`Self::try_suspend`] that first drops every queued received frame
    /// (local patch: a sleepy end device discards what it heard while it was
    /// not receiving, instead of vetoing sleep on it).
    pub fn try_suspend_discarding_received(&mut self) -> Result<(), SuspendError> {
        self.try_suspend_with(true)
    }

    #[inline(always)]
    fn try_suspend_with(&mut self, discard_queued: bool) -> Result<(), SuspendError> {
        if self.phy_init_guard.is_none() {
            return Ok(());
        }
        raw::try_suspend(discard_queued)?;
        self.phy_init_guard.take();
        Ok(())
    }

    /// Restore the PHY and receiver after retained sleep, including rejected sleep.
    pub fn resume(&mut self) {
        if self.phy_init_guard.is_none() {
            self.phy_init_guard = Some(esp_phy::enable_phy());
            raw::resume();
        }
    }

    /// Write the configuration set with [`Self::set_config`] to the radio
    /// registers now instead of at the next transmission (local patch, see
    /// LOCAL-PATCHES.md). `Error::Busy` while a TX, an automatic ACK, a
    /// receive or interrupt work is in progress; nothing is changed then.
    pub fn apply_config(&mut self) -> Result<(), Error> {
        raw::apply_pib()
    }

    /// Whether [`Self::transmit_raw`] would be accepted now (local patch):
    /// `Error::Busy` while a TX, an automatic ACK, a receive or interrupt
    /// work is in progress.
    pub fn can_transmit(&self) -> Result<(), Error> {
        raw::can_transmit()
    }

    /// Stop an outstanding application TX before its buffer can be reused.
    /// The caller must report this cancellation as a failed transmission.
    pub fn cancel_transmit(&mut self) {
        raw::cancel_transmit();
    }

    /// Return the raw data of a received frame
    pub fn raw_received(&mut self) -> Option<RawReceived> {
        raw::ensure_receive_enabled();
        ieee802154_poll()
    }

    /// Get a received frame, if available
    pub fn received(&mut self) -> Option<Result<ReceivedFrame, Error>> {
        raw::ensure_receive_enabled();
        if let Some(raw) = ieee802154_poll() {
            let maybe_decoded = if raw.data[0] as usize > raw.data.len() {
                // try to decode up to data.len()
                mac::Frame::try_read(&raw.data[1..][..raw.data.len()], FooterMode::Explicit)
            } else {
                mac::Frame::try_read(&raw.data[1..][..raw.data[0] as usize], FooterMode::Explicit)
            };

            let result = match maybe_decoded {
                Ok((decoded, _)) => {
                    // crc is not written to rx buffer
                    let rssi = if (raw.data[0] as usize > raw.data.len()) || (raw.data[0] == 0) {
                        raw.data[raw.data.len() - 1] as i8
                    } else {
                        raw.data[raw.data[0] as usize - 1] as i8
                    };

                    Ok(ReceivedFrame {
                        frame: Frame {
                            header: decoded.header,
                            content: decoded.content,
                            payload: decoded.payload.to_vec(),
                            footer: decoded.footer,
                        },
                        channel: raw.channel,
                        rssi,
                        lqi: rssi_to_lqi(rssi),
                    })
                }
                Err(err) => Err(err.into()),
            };

            Some(result)
        } else {
            None
        }
    }

    /// Transmit a frame
    pub fn transmit(&mut self, frame: &Frame) -> Result<(), Error> {
        raw::can_transmit()?;
        let frm = mac::Frame {
            header: frame.header,
            content: frame.content,
            payload: &frame.payload,
            footer: frame.footer,
        };

        let mut offset = 1usize;
        self.transmit_buffer
            .write_with(
                &mut offset,
                frm,
                &mut FrameSerDesContext::no_security(FooterMode::Explicit),
            )
            .unwrap();
        self.transmit_buffer[0] = (offset - 1) as u8;

        ieee802154_transmit(self.transmit_buffer.as_ptr(), false)
    }

    /// Transmit a raw frame
    pub fn transmit_raw(&mut self, frame: &[u8]) -> Result<(), Error> {
        self.transmit_raw_keeping(frame, false, usize::MAX, false)
    }

    /// [`Self::transmit_raw`] that first drops the received frames behind
    /// the first `keep_received` (local patch: a sleepy end device discards
    /// what it heard while it was not receiving). With `await_ack` the
    /// frame's Imm-Ack goes to [`Self::take_ack`], not into the receive
    /// queue. With `cca` the radio first assesses the channel for 128 µs
    /// (`Config::cca_mode`, `Config::cca_threshold`); when it does not send,
    /// the TX-done callback runs and [`Self::take_cca_refusal`] tells why.
    #[inline(always)]
    pub fn transmit_raw_keeping(
        &mut self,
        frame: &[u8],
        cca: bool,
        keep_received: usize,
        await_ack: bool,
    ) -> Result<(), Error> {
        raw::can_transmit()?;
        if frame.len() > self.transmit_buffer.len() - 1 {
            return Err(Error::Incomplete);
        }
        self.transmit_buffer[1..][..frame.len()].copy_from_slice(frame);
        self.transmit_buffer[0] = frame.len() as u8;

        let ack_sequence = if await_ack { frame.get(2).copied() } else { None };
        raw::transmit_keeping(
            self.transmit_buffer.as_ptr(),
            cca,
            keep_received,
            ack_sequence,
        )
    }

    /// The Frame Pending bit of the Imm-Ack that answered the last
    /// [`Self::transmit_raw_keeping`] with `await_ack`, once (local patch).
    /// Only an ACK received after that transmission began counts, and a full
    /// receive queue does not lose it. Restarts a receiver that a hardware
    /// abort left off, as [`Self::raw_received`] does.
    pub fn take_ack(&mut self) -> Option<bool> {
        raw::ensure_receive_enabled();
        raw::take_ack()
    }

    /// Why the clear channel assessment refused the last
    /// [`Self::transmit_raw_keeping`], once (local patch); `None` when the
    /// frame was sent.
    pub fn take_cca_refusal(&mut self) -> Option<CcaRefusal> {
        raw::take_cca_refusal()
    }

    /// Received frames waiting in the queue (local patch).
    pub fn received_queued(&self) -> usize {
        raw::queued()
    }

    /// Transmit a raw frame now, abandoning a frame that is being received
    /// (local patch, `ieee802154-rx-timestamp`): for transmissions at an
    /// instant without CSMA/CA (Green Power TempMaster). Refuses with
    /// [`Error::Busy`] only during an application TX, a hardware ACK or
    /// pending interrupt work.
    #[cfg(feature = "ieee802154-rx-timestamp")]
    #[inline(always)]
    pub fn transmit_raw_preempting_rx(&mut self, frame: &[u8]) -> Result<(), Error> {
        if frame.len() > self.transmit_buffer.len() - 1 {
            return Err(Error::Incomplete);
        }
        self.transmit_buffer[1..][..frame.len()].copy_from_slice(frame);
        self.transmit_buffer[0] = frame.len() as u8;
        raw::transmit_preempting_rx(self.transmit_buffer.as_ptr())
    }

    /// Arm a transmission of the raw MAC `frame` (without FCS) that the
    /// RX_DONE interrupt starts `delay_us` after the end of the first
    /// received frame `trigger` accepts, abandoning a reception then in
    /// progress (local patch `ieee802154-triggered-tx`, for a Green Power
    /// TempMaster: the reply must not wait for the task that processes the
    /// trigger). Replaces an armed frame; [`Error::Busy`] while a triggered
    /// transmission is counting down.
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub fn arm_triggered_tx(
        &mut self,
        frame: &[u8],
        trigger: raw::TriggerFn,
        delay_us: u32,
    ) -> Result<(), Error> {
        let mut buffer = [0u8; FRAME_SIZE];
        if frame.len() + 2 > FRAME_SIZE - 1 {
            return Err(Error::Incomplete);
        }
        buffer[0] = (frame.len() + 2) as u8;
        buffer[1..][..frame.len()].copy_from_slice(frame);
        raw::arm_triggered(&buffer[..frame.len() + 3], trigger, delay_us)
    }

    /// Cancel an armed (or counting down) triggered transmission.
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub fn disarm_triggered_tx(&mut self) {
        raw::disarm_triggered();
    }

    /// Whether a triggered transmission is counting down or on air. It is
    /// sent on the channel tuned at its instant: do not change it meanwhile.
    /// Never `true` for longer than its delay and 20 ms (local patch
    /// `ieee802154-triggered-watchdog`).
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub fn triggered_tx_active(&self) -> bool {
        raw::triggered_active()
    }

    /// Outcome of the last triggered transmission, once.
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub fn take_triggered_tx_outcome(&mut self) -> Option<raw::TriggeredOutcome> {
        raw::take_triggered_outcome()
    }

    /// Install the hook that decides the Frame Pending bit of every hardware
    /// auto-ACK (local patch). It runs in the RX_DONE interrupt, before the
    /// ACK is sent, with the received MAC frame (FCS bytes replaced by
    /// RSSI/LQI); it must be short and must not block.
    #[cfg(feature = "ieee802154-ack-pending")]
    pub fn set_ack_pending_fn(&mut self, hook: AckPendingFn) {
        raw::set_ack_pending_fn(Some(hook));
    }

    /// Remove the Frame Pending hook; auto-ACKs then carry Frame Pending = 0.
    #[cfg(feature = "ieee802154-ack-pending")]
    pub fn clear_ack_pending_fn(&mut self) {
        raw::set_ack_pending_fn(None);
    }

    /// Set the transmit done callback function.
    pub fn set_tx_done_callback(&mut self, callback: &'a mut (dyn FnMut() + Send)) {
        CALLBACKS.with(|cbs| {
            let cb: &'static mut (dyn FnMut() + Send) = unsafe { core::mem::transmute(callback) };
            cbs.tx_done = Some(cb);
        });
    }

    /// Clear the transmit done callback function.
    pub fn clear_tx_done_callback(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_done = None);
    }

    /// Set the receive available callback function.
    pub fn set_rx_available_callback(&mut self, callback: &'a mut (dyn FnMut() + Send)) {
        CALLBACKS.with(|cbs| {
            let cb: &'static mut (dyn FnMut() + Send) = unsafe { core::mem::transmute(callback) };
            cbs.rx_available = Some(cb);
        });
    }

    /// Clear the receive available callback function.
    pub fn clear_rx_available_callback(&mut self) {
        CALLBACKS.with(|cbs| cbs.rx_available = None);
    }

    /// Set the transmit done callback function.
    pub fn set_tx_done_callback_fn(&mut self, callback: fn()) {
        CALLBACKS.with(|cbs| cbs.tx_done_fn = Some(callback));
    }

    /// Clear the transmit done callback function.
    pub fn clear_tx_done_callback_fn(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_done_fn = None);
    }

    /// Set the receive available callback function.
    pub fn set_rx_available_callback_fn(&mut self, callback: fn()) {
        CALLBACKS.with(|cbs| cbs.rx_available_fn = Some(callback));
    }

    /// Clear the receive available callback function.
    pub fn clear_rx_available_callback_fn(&mut self) {
        CALLBACKS.with(|cbs| cbs.rx_available_fn = None);
    }
}

impl Drop for Ieee802154<'_> {
    fn drop(&mut self) {
        raw::shutdown();
        self.clear_tx_done_callback();
        self.clear_tx_done_callback_fn();
        self.clear_rx_available_callback();
        self.clear_rx_available_callback_fn();
        #[cfg(feature = "ieee802154-ack-pending")]
        self.clear_ack_pending_fn();
    }
}

/// Convert from RSSI (Received Signal Strength Indicator) to LQI (Link Quality
/// Indication)
///
/// RSSI is a measure of incoherent (raw) RF power in a channel. LQI is a
/// cumulative value used in multi-hop networks to assess the cost of a link.
pub fn rssi_to_lqi(rssi: i8) -> u8 {
    if rssi < -80 {
        0
    } else if rssi > -30 {
        0xff
    } else {
        let lqi_convert = ((rssi as u32).wrapping_add(80)) * 255;
        (lqi_convert / 50) as u8
    }
}

struct Callbacks {
    tx_done: Option<&'static mut (dyn FnMut() + Send)>,
    rx_available: Option<&'static mut (dyn FnMut() + Send)>,
    // TODO: remove these - Box<dyn FnMut> should be good enough
    tx_done_fn: Option<fn()>,
    rx_available_fn: Option<fn()>,
}

impl Callbacks {
    fn call_tx_done(&mut self) {
        if let Some(cb) = self.tx_done.as_mut() {
            cb();
        }
        if let Some(cb) = self.tx_done_fn.as_mut() {
            cb();
        }
    }

    fn call_rx_available(&mut self) {
        if let Some(cb) = self.rx_available.as_mut() {
            cb();
        }
        if let Some(cb) = self.rx_available_fn.as_mut() {
            cb();
        }
    }
}

static CALLBACKS: NonReentrantMutex<Callbacks> = NonReentrantMutex::new(Callbacks {
    tx_done: None,
    rx_available: None,
    tx_done_fn: None,
    rx_available_fn: None,
});

fn tx_done() {
    trace!("tx_done callback");

    CALLBACKS.with(|cbs| cbs.call_tx_done());
}

fn rx_available() {
    trace!("rx available callback");

    CALLBACKS.with(|cbs| cbs.call_rx_available());
}

/// Energy detection (local patch `ieee802154-energy-detect`, declared last).
#[cfg(feature = "ieee802154-energy-detect")]
impl Ieee802154<'_> {
    /// Start an energy-detect measurement of `duration_symbols` × 16 µs on
    /// the configured channel; poll [`Self::take_energy_detect`]. Reception
    /// stops for the measurement and resumes afterwards.
    pub fn start_energy_detect(&mut self, duration_symbols: u32) -> Result<(), Error> {
        raw::energy_detect::start(duration_symbols)
    }

    /// The completed measurement (the highest sample in dBm), once.
    pub fn take_energy_detect(&mut self) -> Option<i8> {
        raw::energy_detect::take()
    }

    /// Abandon an unfinished measurement and resume reception.
    pub fn cancel_energy_detect(&mut self) {
        raw::energy_detect::cancel()
    }
}

/// External (PTA) coexistence priorities of the radio (local patch
/// `ieee802154-extcoex`, declared last).
#[cfg(feature = "ieee802154-extcoex")]
pub use self::raw::extcoex::{CoexPriority, CoexPti, coex_pti, set_coex_pti};

/// The driver state a stalled radio is diagnosed from (local patch
/// `ieee802154-debug-state`, declared last): `(state, pending events,
/// hardware rx_state, queued frames)`; state 0 idle, 1 receive, 2 transmit,
/// 3 TX ACK, 4 sleep.
pub fn debug_state() -> (u8, u16, u8, u8) {
    raw::debug_state()
}

/// Received frames the full receive queue dropped since boot (local patch
/// `ieee802154-rx-bound`; wraps).
pub fn rx_dropped() -> u32 {
    raw::rx_dropped()
}

/// Stalls of an automatic ACK or a triggered transmission left since boot (local patch
/// `ieee802154-tx-ack-watchdog`, declared last).
#[cfg(feature = "ieee802154-tx-ack-watchdog")]
pub fn tx_ack_recoveries() -> u32 {
    raw::tx_ack_recoveries()
}

/// Transmissions the external arbiter refused (local patch
/// `ieee802154-extcoex`, declared last).
#[cfg(feature = "ieee802154-extcoex")]
pub use self::raw::coex_break::{CoexBreaks, coex_breaks, reset_coex_breaks};

/// Transmissions the external arbiter refused (local patch
/// `ieee802154-extcoex`, declared last).
#[cfg(feature = "ieee802154-extcoex")]
impl Ieee802154<'_> {
    /// Forget an earlier refusal; call before starting a transmission.
    pub fn clear_tx_coex_denied(&mut self) {
        raw::coex_break::clear_tx_denied()
    }

    /// Whether the transmission that just completed (its TX-done callback
    /// ran) was refused for lack of grant (`TxCoexBreak`) rather than sent.
    /// Reported once.
    pub fn take_tx_coex_denied(&mut self) -> bool {
        raw::coex_break::take_tx_denied()
    }
}

/// ESP32-S31 TX power (local patch `ieee802154-s31-txpower`, declared last):
/// the PHY library's dBm per `TXPOWER` register index, ascending, as
/// ESP-IDF v6.1.1 uses it to map a requested power (the highest index whose
/// power is not above the request). Empty if the library has no table.
#[cfg(esp32s31)]
pub fn tx_power_table() -> &'static [i8] {
    txpower::phy_table()
}

// Declared last to keep the port diff small (`ieee802154-s31-txpower`).
mod txpower;

//! The local IEEE 802.15.4 driver (`vendor/esp-radio-1.0`) behind the lab's
//! commands.
//!
//! The driver is the ESP32-C6/H2/C5 driver of zigbee-rs ported to esp-radio
//! 1.0 (vendor/esp-radio-1.0/LOCAL-PATCHES.md). It is used the way
//! `zigbee-mac`'s ESP backend uses it:
//! - configuration reaches the MAC at once (`apply_config`);
//! - the receiver is restarted only when the MAC is really idle;
//! - energy detection is a driver operation that refuses while the radio
//!   transmits, sends an automatic ACK or receives;
//! - an Imm-Ack is received like any frame and matched in a software
//!   window after the transmission;
//! - the driver has no CCA-gated transmission, so `cca` is an energy-detect
//!   sample taken just before the frame.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use esp_hal::peripherals::IEEE802154;
use esp_hal::time::{Duration, Instant};
use esp_radio::ieee802154::{Config, Error, Ieee802154};
use radio_lab_protocol::TxStatus;

/// Energy above this level makes the lab's `cca` report a busy channel
/// (ESP-IDF's default `CONFIG_IEEE802154_CCA_THRESHOLD`).
pub const CCA_THRESHOLD_DBM: i8 = -60;

/// Length of one energy-detect sample: 8 symbols (128 µs).
pub const ED_SAMPLE_SYMBOLS: u32 = 8;

/// Longest time the driver may refuse an operation as busy: a
/// maximum-length PPDU (4256 µs) and the Imm-Ack after it, rounded up
/// (zigbee-mac `BUSY_WAIT_US`).
const BUSY_WAIT: Duration = Duration::from_micros(6_000);

/// Safety bound for the TX-done interrupt (zigbee-mac `TX_DONE_TIMEOUT_US`).
const TX_DONE_TIMEOUT: Duration = Duration::from_micros(10_000);

/// Software ACK window after TX-done: aTurnaroundTime (192 µs) + the Imm-Ack
/// (352 µs) + interrupt margin (zigbee-mac `ACK_WINDOW_US`).
const ACK_WINDOW: Duration = Duration::from_micros(1_000);

/// Guard for one energy-detect sample.
const ED_TIMEOUT: Duration = Duration::from_millis(5);

/// Interval of [`Radio::service`].
const SERVICE_INTERVAL: Duration = Duration::from_millis(1);

/// Receive queue length handed to the driver.
const RX_QUEUE: usize = 16;

/// Receiver state the lab asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Radio suspended (`sleep`).
    Sleep,
    /// Every frame with a valid FCS, no ACKs sent (`receive`).
    Promiscuous,
    /// Address filter on and hardware auto-ACK for frames addressed to
    /// [`Filter`] (`filter <pan> <short>`).
    Filter(Filter),
}

/// Addresses of the hardware frame filter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter {
    pub pan_id: u16,
    pub short: u16,
    pub extended: u64,
}

static TX_DONE: AtomicBool = AtomicBool::new(false);
/// Frames the driver has queued (`rx_available` callbacks).
static RX_AVAILABLE: AtomicU32 = AtomicU32::new(0);

fn on_tx_done() {
    TX_DONE.store(true, Ordering::Release);
}

fn on_rx_available() {
    RX_AVAILABLE.fetch_add(1, Ordering::AcqRel);
}

fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

/// One frame taken from the driver's receive queue.
pub struct RxFrame {
    /// MPDU without FCS.
    pub mpdu: [u8; 127],
    pub len: usize,
    /// Raw RSSI byte the radio wrote over the first FCS octet, in dBm. The
    /// ESP32-S31 needs no compensation (ESP-IDF v6.1.1 `ieee802154_ll.h`
    /// `IEEE802154_RSSI_COMPENSATION_VALUE 0`).
    pub rssi_dbm: i8,
    pub time_us: u64,
}

impl RxFrame {
    pub fn mpdu(&self) -> &[u8] {
        &self.mpdu[..self.len]
    }

    fn is_ack_for(&self, sequence: u8) -> bool {
        radio_lab_protocol::is_ack_for(self.mpdu(), sequence)
    }
}

/// Result of one transmit attempt.
#[derive(Clone, Copy, Debug)]
pub struct TxOutcome {
    pub status: TxStatus,
    /// TX-done time (µs since boot); `None` when the frame never left.
    pub end_us: Option<u64>,
    /// Energy measured by the `cca` sample, when one was taken.
    pub cca_dbm: Option<i8>,
}

pub struct Radio {
    driver: Ieee802154<'static>,
    mode: Mode,
    channel: u8,
    power_dbm: i8,
    tx_buffer: [u8; 127],
    /// Frames taken from the driver inside an ACK window that were not the
    /// ACK, for [`Self::take_frame`].
    parked: heapless::Deque<RxFrame, 8>,
    rx_dropped: u32,
    last_service: Instant,
}

impl Radio {
    pub fn new(peripheral: IEEE802154<'static>, channel: u8, power_dbm: i8) -> Self {
        let mut driver = Ieee802154::new(peripheral);
        driver.set_tx_done_callback_fn(on_tx_done);
        driver.set_rx_available_callback_fn(on_rx_available);
        let mut radio = Self {
            driver,
            mode: Mode::Promiscuous,
            channel,
            power_dbm,
            tx_buffer: [0; 127],
            parked: heapless::Deque::new(),
            rx_dropped: 0,
            last_service: Instant::now(),
        };
        radio.sleep();
        radio
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    pub fn channel(&self) -> u8 {
        self.channel
    }

    pub fn power_dbm(&self) -> i8 {
        self.power_dbm
    }

    /// Frames lost because the lab's parking queue was full.
    pub fn rx_dropped(&self) -> u32 {
        self.rx_dropped
    }

    /// `MAC_DATE` register of the 802.15.4 MAC (hardware version stamp).
    pub fn mac_date(&self) -> u32 {
        IEEE802154::regs().mac_date().read().bits()
    }

    fn config(&self) -> Config {
        let filter = match self.mode {
            Mode::Filter(filter) => Some(filter),
            _ => None,
        };
        Config {
            auto_ack_tx: filter.is_some(),
            // Imm-Acks are received as frames and matched in software.
            auto_ack_rx: false,
            enhance_ack_tx: false,
            promiscuous: filter.is_none(),
            coordinator: false,
            rx_when_idle: true,
            txpower: self.power_dbm,
            channel: self.channel,
            pan_id: filter.map(|f| f.pan_id),
            short_addr: filter.map(|f| f.short),
            ext_addr: filter.map(|f| f.extended),
            rx_queue_size: RX_QUEUE,
            ..Config::default()
        }
    }

    /// Retry `operation` while the driver answers `Busy`, up to
    /// [`BUSY_WAIT`].
    fn while_busy<T>(
        &mut self,
        mut operation: impl FnMut(&mut Ieee802154<'static>) -> Result<T, Error>,
    ) -> Result<T, Error> {
        let start = Instant::now();
        loop {
            match operation(&mut self.driver) {
                Err(Error::Busy) if start.elapsed() < BUSY_WAIT => continue,
                other => return other,
            }
        }
    }

    /// Hand the configuration to the driver and write it to the MAC now.
    fn apply(&mut self) -> Result<(), Error> {
        let config = self.config();
        self.driver.set_config(config);
        self.while_busy(|driver| driver.apply_config())
    }

    pub fn set_channel(&mut self, channel: u8) -> Result<(), Error> {
        self.channel = channel;
        self.apply()
    }

    pub fn set_power(&mut self, dbm: i8) -> Result<(), Error> {
        self.power_dbm = dbm;
        self.apply()
    }

    /// Start (or reconfigure) the receiver in `mode`.
    pub fn listen(&mut self, mode: Mode) -> Result<(), Error> {
        self.mode = mode;
        let config = self.config();
        self.driver.set_config(config);
        // From sleep, `start_receive` resumes the PHY, loads the PIB and
        // starts the receiver; while receiving, `apply_config` reloads it.
        self.driver.start_receive();
        self.while_busy(|driver| driver.apply_config())
    }

    /// Suspend the radio, dropping frames it queued.
    pub fn sleep(&mut self) {
        self.mode = Mode::Sleep;
        let start = Instant::now();
        while self.driver.try_suspend_discarding_received().is_err() && start.elapsed() < BUSY_WAIT
        {
        }
        RX_AVAILABLE.store(0, Ordering::Release);
    }

    /// One energy-detect sample on the current channel. The driver refuses
    /// (`Busy`) while it transmits, sends an automatic ACK or receives;
    /// that is retried for [`BUSY_WAIT`]. A suspended radio is resumed for
    /// the sample and suspended again.
    pub fn energy_detect_sample(&mut self) -> Result<i8, Error> {
        let sleeping = self.mode == Mode::Sleep;
        if sleeping {
            self.driver.resume();
        }
        let result = self.ed_sample();
        if sleeping {
            self.sleep();
        }
        result
    }

    fn ed_sample(&mut self) -> Result<i8, Error> {
        self.while_busy(|driver| driver.start_energy_detect(ED_SAMPLE_SYMBOLS))?;
        let start = Instant::now();
        loop {
            if let Some(dbm) = self.driver.take_energy_detect() {
                return Ok(dbm);
            }
            if start.elapsed() > ED_TIMEOUT {
                self.driver.cancel_energy_detect();
                return Err(Error::Busy);
            }
        }
    }

    /// Poll the driver at most every [`SERVICE_INTERVAL`], as zigbee-mac's
    /// receive loop does: `raw_received` restarts a receiver that a
    /// hardware receive abort left stopped (only when the MAC is really
    /// idle), and a frame found is parked.
    pub fn service(&mut self) {
        if self.mode == Mode::Sleep || self.last_service.elapsed() < SERVICE_INTERVAL {
            return;
        }
        self.last_service = Instant::now();
        if let Some(frame) = self.poll_driver() {
            // The main loop is the only consumer; the interrupt only counts up.
            if RX_AVAILABLE.load(Ordering::Acquire) > 0 {
                RX_AVAILABLE.fetch_sub(1, Ordering::AcqRel);
            }
            if self.parked.push_back(frame).is_err() {
                self.rx_dropped = self.rx_dropped.wrapping_add(1);
            }
        }
    }

    /// Frames the driver or the ACK window has queued and not yet taken.
    pub fn rx_pending(&self) -> bool {
        !self.parked.is_empty() || RX_AVAILABLE.load(Ordering::Acquire) > 0
    }

    /// Take one received frame: parked ones first, then the driver's queue.
    pub fn take_frame(&mut self) -> Option<RxFrame> {
        if let Some(frame) = self.parked.pop_front() {
            return Some(frame);
        }
        if RX_AVAILABLE.load(Ordering::Acquire) == 0 {
            return None;
        }
        RX_AVAILABLE.fetch_sub(1, Ordering::AcqRel);
        self.poll_driver()
    }

    fn poll_driver(&mut self) -> Option<RxFrame> {
        let raw = self.driver.raw_received()?;
        // data[0] is the PHR (PSDU length including the FCS); the radio
        // replaces the FCS with RSSI (data[phr - 1]) and a quality byte
        // (data[phr]), and only queues frames whose FCS checked.
        let phr = usize::from(raw.data[0] & 0x7f);
        if phr < 3 || phr + 1 > raw.data.len() {
            return None;
        }
        let len = phr - 2;
        let mut mpdu = [0; 127];
        mpdu[..len].copy_from_slice(&raw.data[1..=len]);
        Some(RxFrame {
            mpdu,
            len,
            rssi_dbm: raw.data[phr - 1] as i8,
            time_us: now_us(),
        })
    }

    /// Send `psdu` (without FCS) once.
    ///
    /// - With `cca`, an energy-detect sample is taken first; above
    ///   [`CCA_THRESHOLD_DBM`] the frame is not sent (`cca_busy`). This is
    ///   not the MAC's atomic CCA: the frame starts some 100 µs later.
    /// - With `ack_wait`, frames received for [`ACK_WINDOW`] after TX-done
    ///   are searched for the Imm-Ack; others are kept for
    ///   [`Self::take_frame`].
    pub fn transmit(&mut self, psdu: &[u8], cca: bool, ack_wait: bool) -> TxOutcome {
        let mut cca_dbm = None;
        if cca {
            match self.energy_detect_sample() {
                Ok(dbm) if dbm > CCA_THRESHOLD_DBM => {
                    return TxOutcome {
                        status: TxStatus::CcaBusy,
                        end_us: None,
                        cca_dbm: Some(dbm),
                    };
                }
                Ok(dbm) => cca_dbm = Some(dbm),
                Err(_) => {
                    return TxOutcome {
                        status: TxStatus::Error,
                        end_us: None,
                        cca_dbm: None,
                    };
                }
            }
        }
        let len = psdu.len();
        self.tx_buffer[..len].copy_from_slice(psdu);
        // Two placeholder octets: the PHR counts the FCS the MAC appends.
        self.tx_buffer[len..len + 2].fill(0);
        TX_DONE.store(false, Ordering::Release);
        let frame = &self.tx_buffer[..len + 2];
        let start = Instant::now();
        let sent = loop {
            match self.driver.transmit_raw(frame) {
                Err(Error::Busy) if start.elapsed() < BUSY_WAIT => continue,
                other => break other,
            }
        };
        if sent.is_err() {
            return TxOutcome {
                status: TxStatus::Error,
                end_us: None,
                cca_dbm,
            };
        }
        let start = Instant::now();
        while !TX_DONE.load(Ordering::Acquire) {
            if start.elapsed() > TX_DONE_TIMEOUT {
                self.driver.cancel_transmit();
                return TxOutcome {
                    status: TxStatus::Error,
                    end_us: None,
                    cca_dbm,
                };
            }
        }
        let end_us = Some(now_us());
        if !ack_wait {
            return TxOutcome {
                status: TxStatus::Sent,
                end_us,
                cca_dbm,
            };
        }
        let sequence = psdu[2];
        let start = Instant::now();
        while start.elapsed() < ACK_WINDOW {
            if RX_AVAILABLE.load(Ordering::Acquire) == 0 {
                continue;
            }
            RX_AVAILABLE.fetch_sub(1, Ordering::AcqRel);
            let Some(frame) = self.poll_driver() else {
                continue;
            };
            if frame.is_ack_for(sequence) {
                return TxOutcome {
                    status: TxStatus::Acked,
                    end_us,
                    cca_dbm,
                };
            }
            if self.parked.push_back(frame).is_err() {
                self.rx_dropped = self.rx_dropped.wrapping_add(1);
            }
        }
        TxOutcome {
            status: TxStatus::NoAck,
            end_us,
            cca_dbm,
        }
    }
}

/// The ESP32-S31 TX power table of the PHY library (dBm per index).
pub fn tx_power_table() -> &'static [i8] {
    esp_radio::ieee802154::tx_power_table()
}

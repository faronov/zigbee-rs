//! The esp-radio IEEE 802.15.4 driver behind the lab's commands.
//!
//! esp-radio 1.0.0-beta.1's driver is used as published. It has no stop,
//! reconfigure or energy-detect call; [`Radio::reload_pib`] and
//! [`crate::ed`] work around that, each documented where it is done. Completion events come from the driver's callbacks (run in
//! the `MODEM_ZB_MAC` interrupt) through atomics.

use core::cell::Cell;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use critical_section::Mutex;
use esp_hal::peripherals::IEEE802154;
use esp_hal::time::{Duration, Instant};
use esp_radio::ieee802154::{CcaMode, Config, Ieee802154};
use radio_lab_protocol::TxStatus;

use crate::ed;

/// Lowest and highest TX power the driver maps (esp-radio's ESP32-C6
/// table, which it also uses for the S31: -15..20 dBm in 3 dB steps).
pub const MIN_TX_POWER_DBM: i8 = -15;
pub const MAX_TX_POWER_DBM: i8 = 20;

/// Longest wait for one transmit sequence. The driver's own ACK timer is
/// 200 ms (esp-radio `ACK_TIMEOUT_US`); a sequence that does not end within
/// this window is reported as `error`.
const TX_TIMEOUT: Duration = Duration::from_millis(300);

/// CCA threshold of a PIB reload ([`Radio::reload_pib`]): every channel is
/// busy at this level.
const PIB_RELOAD_CCA_THRESHOLD_DBM: i8 = -128;
/// Frame of a PIB reload, refused by CCA: a broadcast MAC beacon request.
const PIB_RELOAD_FRAME: [u8; 8] = [0x03, 0x08, 0x00, 0xff, 0xff, 0xff, 0xff, 0x07];
static PIB_RELOAD_ESCAPES: AtomicU32 = AtomicU32::new(0);

/// Receive queue length handed to the driver.
const RX_QUEUE: usize = 16;

/// Receiver state the lab asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Receiver off (`sleep`).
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

const TX_IDLE: u8 = 0;
const TX_PENDING: u8 = 1;
const TX_DONE: u8 = 2;
const TX_FAILED: u8 = 3;

static TX_STATE: AtomicU8 = AtomicU8::new(TX_IDLE);
/// `TX_STATUS.tx_abort_status` latched by the failure callback.
static TX_ABORT: AtomicU32 = AtomicU32::new(0);
/// Frames the driver queued (`rx_available` callbacks).
static RX_AVAILABLE: AtomicU32 = AtomicU32::new(0);
/// When the last transmit sequence ended (µs since boot).
static TX_END_US: Mutex<Cell<u64>> = Mutex::new(Cell::new(0));

// `TxAbortReason` values of the MAC (esp-radio `hal.rs`, ESP-IDF
// `ieee802154_ll_tx_abort_reason_t`).
const ABORT_RX_ACK_FIRST: u32 = 1;
const ABORT_RX_ACK_TIMEOUT: u32 = 16;
const ABORT_CCA_FAILED: u32 = 24;
const ABORT_CCA_BUSY: u32 = 25;

fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

fn on_tx_done() {
    critical_section::with(|cs| TX_END_US.borrow(cs).set(now_us()));
    TX_STATE.store(TX_DONE, Ordering::Release);
}

fn on_tx_failed() {
    // The driver calls back from its TX-abort handler before the next
    // operation starts, so the abort status is still the one of this
    // sequence. The 200 ms ACK timer path leaves it at RxAckTimeout or 0.
    let reason = u32::from(
        IEEE802154::regs()
            .tx_status()
            .read()
            .tx_abort_status()
            .bits(),
    );
    TX_ABORT.store(reason, Ordering::Relaxed);
    critical_section::with(|cs| TX_END_US.borrow(cs).set(now_us()));
    TX_STATE.store(TX_FAILED, Ordering::Release);
}

fn on_rx_available() {
    RX_AVAILABLE.fetch_add(1, Ordering::AcqRel);
}

/// One frame taken from the driver's receive queue.
pub struct RxFrame {
    /// MPDU without FCS.
    pub mpdu: [u8; 127],
    pub len: usize,
    /// Raw RSSI byte the radio wrote over the first FCS octet, in dBm,
    /// without the board's RSSI compensation.
    pub rssi_dbm: i8,
    pub channel: u8,
}

impl RxFrame {
    pub fn mpdu(&self) -> &[u8] {
        &self.mpdu[..self.len]
    }
}

/// Result of one transmit attempt.
#[derive(Clone, Copy, Debug)]
pub struct TxOutcome {
    pub status: TxStatus,
    /// Driver callback time (µs since boot); `None` on a timeout.
    pub end_us: Option<u64>,
    /// MAC TX abort reason, when the sequence failed.
    pub abort_reason: u32,
}

pub struct Radio {
    driver: Ieee802154<'static>,
    mode: Mode,
    channel: u8,
    power_dbm: i8,
    /// Whether the driver waits for an Imm-Ack after a frame with the AR
    /// bit (`Config::auto_ack_rx`).
    ack_wait: bool,
    tx_buffer: [u8; 127],
}

impl Radio {
    pub fn new(peripheral: IEEE802154<'static>, channel: u8, power_dbm: i8) -> Self {
        let mut driver = Ieee802154::new(peripheral);
        driver.set_tx_done_callback_fn(on_tx_done);
        driver.set_tx_failed_callback_fn(on_tx_failed);
        driver.set_rx_available_callback_fn(on_rx_available);
        let mut radio = Self {
            driver,
            mode: Mode::Sleep,
            channel,
            power_dbm,
            ack_wait: false,
            tx_buffer: [0; 127],
        };
        radio.reload_pib();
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
            auto_ack_rx: self.ack_wait,
            enhance_ack_tx: false,
            promiscuous: filter.is_none(),
            coordinator: false,
            rx_when_idle: self.mode != Mode::Sleep,
            txpower: self.power_dbm,
            channel: self.channel,
            pan_id: filter.map(|f| f.pan_id),
            short_addr: filter.map(|f| f.short),
            ext_addr: filter.map(|f| f.extended),
            rx_queue_size: RX_QUEUE,
            ..Config::default()
        }
    }

    /// Hand the configuration to the driver. The PIB reaches the MAC at the
    /// next operation the driver starts.
    fn apply(&mut self) {
        let config = self.config();
        self.driver.set_config(config);
    }

    pub fn set_channel(&mut self, channel: u8) {
        self.channel = channel;
        self.reload_pib();
    }

    pub fn set_power(&mut self, dbm: i8) {
        self.power_dbm = dbm;
        self.apply();
    }

    /// Start (or retune) the receiver in `mode`.
    pub fn listen(&mut self, mode: Mode) {
        self.mode = mode;
        self.reload_pib();
    }

    /// Receiver off: the PIB is reloaded with `rx_when_idle` cleared, which
    /// leaves the driver idle.
    pub fn sleep(&mut self) {
        self.mode = Mode::Sleep;
        self.reload_pib();
        RX_AVAILABLE.store(0, Ordering::Release);
    }

    /// Load the configuration into the MAC now and restart the receiver
    /// (or stop it in [`Mode::Sleep`]).
    ///
    /// esp-radio 1.0.0-beta.1 loads the PIB only when it starts an
    /// operation from a state other than receive: `start_receive` returns
    /// early while the driver receives, so a new channel or filter would
    /// not reach the MAC, and the driver has no stop call. A transmission
    /// does load it (`tx_init`: STOP, PIB update). So the PIB is loaded by a
    /// transmission that cannot leave the radio: CCA in energy mode with a
    /// threshold of -128 dBm, below any noise floor, aborts it as CCA busy.
    /// The driver then runs its next operation from the new PIB: the
    /// receiver, or idle. The real CCA threshold is back in the PIB for the
    /// next transmission, which loads it again. A dummy that was not refused
    /// is reported (it is a broadcast MAC beacon request).
    ///
    /// The dummy goes through the driver's own transmit path, so an
    /// automatic ACK in progress is never cut: the driver defers the
    /// transmission until the ACK is done. `true` when CCA refused it, i.e.
    /// the driver's next operation started from the new PIB.
    fn reload_pib(&mut self) -> bool {
        let config = self.config();
        self.driver.set_config(Config {
            cca_mode: CcaMode::Ed,
            cca_threshold: PIB_RELOAD_CCA_THRESHOLD_DBM,
            ..config
        });
        let outcome = self.send(&PIB_RELOAD_FRAME, true, false);
        self.driver.set_config(config);
        let refused = outcome.status == TxStatus::CcaBusy;
        if !refused {
            PIB_RELOAD_ESCAPES.fetch_add(1, Ordering::Relaxed);
        }
        refused
    }

    /// PIB reloads whose dummy frame was not refused by CCA (left the radio
    /// or failed otherwise).
    pub fn pib_reload_escapes(&self) -> u32 {
        PIB_RELOAD_ESCAPES.load(Ordering::Relaxed)
    }

    /// Energy detection on `channel` ([`crate::ed`]), then back to the
    /// previous channel and receiver state.
    ///
    /// The MAC is only driven directly while the driver is idle: first the
    /// PIB is reloaded with the receiver off (as [`Self::sleep`]), which
    /// waits for an automatic ACK in progress and leaves the driver idle on
    /// `channel`. Stopping the MAC under a running auto-ACK instead would
    /// leave esp-radio in its `TxAck` state for good (it only leaves it on
    /// ACK_TX_DONE). If the driver cannot be confirmed idle, nothing is
    /// measured.
    pub fn energy_detect(
        &mut self,
        channel: u8,
        samples: u16,
    ) -> Result<ed::Summary, &'static str> {
        let (mode, previous_channel) = (self.mode, self.channel);
        self.mode = Mode::Sleep;
        self.channel = channel;
        let idle = self.reload_pib();
        let summary = idle.then(|| ed::measure(samples));
        self.mode = mode;
        self.channel = previous_channel;
        self.reload_pib();
        summary.ok_or("the driver did not go idle; nothing measured")
    }

    /// Frames the driver has queued and not yet taken.
    pub fn rx_pending(&self) -> u32 {
        RX_AVAILABLE.load(Ordering::Acquire)
    }

    /// Take one queued frame. Only called after an `rx_available`
    /// callback: the driver's `raw_received` writes RX_START whenever it is
    /// called in its receive state, which would restart a reception in
    /// progress if it were polled in a loop.
    pub fn take_frame(&mut self) -> Option<RxFrame> {
        // The main loop is the only consumer; the interrupt only increments.
        if RX_AVAILABLE.load(Ordering::Acquire) == 0 {
            return None;
        }
        RX_AVAILABLE.fetch_sub(1, Ordering::AcqRel);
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
            channel: raw.channel,
        })
    }

    /// Send `psdu` (without FCS) once. With `cca` the MAC runs CCA first
    /// (energy above the driver's -60 dBm threshold aborts). With
    /// `ack_wait` the driver waits for the Imm-Ack; the frame must request
    /// one (AR bit), or the driver would not wait.
    pub fn transmit(&mut self, psdu: &[u8], cca: bool, ack_wait: bool) -> TxOutcome {
        if ack_wait != self.ack_wait {
            self.ack_wait = ack_wait;
            self.apply();
        }
        self.send(psdu, cca, ack_wait)
    }

    fn send(&mut self, psdu: &[u8], cca: bool, ack_wait: bool) -> TxOutcome {
        let len = psdu.len();
        self.tx_buffer[..len].copy_from_slice(psdu);
        // Two placeholder octets: the PHR the driver writes counts the FCS
        // that the MAC appends.
        self.tx_buffer[len..len + 2].fill(0);
        TX_ABORT.store(0, Ordering::Relaxed);
        TX_STATE.store(TX_PENDING, Ordering::Release);
        let start = Instant::now();
        // `transmit_raw` only fails for frames it cannot frame; the lengths
        // come from the protocol parser (1..=125 octets).
        if self
            .driver
            .transmit_raw(&self.tx_buffer[..len + 2], cca)
            .is_err()
        {
            TX_STATE.store(TX_IDLE, Ordering::Release);
            return TxOutcome {
                status: TxStatus::Error,
                end_us: None,
                abort_reason: 0,
            };
        }
        let state = loop {
            let state = TX_STATE.load(Ordering::Acquire);
            if state != TX_PENDING {
                break state;
            }
            if start.elapsed() > TX_TIMEOUT {
                break TX_PENDING;
            }
        };
        TX_STATE.store(TX_IDLE, Ordering::Release);
        let end_us = critical_section::with(|cs| TX_END_US.borrow(cs).get());
        let abort_reason = TX_ABORT.load(Ordering::Relaxed);
        let status = match state {
            TX_DONE if ack_wait => match self.driver.get_ack_frame() {
                Some(ack) if is_ack_for(&ack.data, psdu.get(2).copied()) => TxStatus::Acked,
                _ => TxStatus::Error,
            },
            TX_DONE => TxStatus::Sent,
            TX_FAILED => classify_abort(abort_reason, ack_wait),
            _ => TxStatus::Error,
        };
        TxOutcome {
            status,
            end_us: (state != TX_PENDING).then_some(end_us),
            abort_reason,
        }
    }
}

/// Map the MAC abort reason of a failed sequence to the protocol status.
fn classify_abort(reason: u32, ack_wait: bool) -> TxStatus {
    match reason {
        ABORT_CCA_FAILED | ABORT_CCA_BUSY => TxStatus::CcaBusy,
        // Every RX-ACK reason: the frame was on the air, no valid ACK.
        ABORT_RX_ACK_FIRST..=ABORT_RX_ACK_TIMEOUT if ack_wait => TxStatus::NoAck,
        // The driver's own 200 ms ACK timer leaves no abort reason.
        0 if ack_wait => TxStatus::NoAck,
        _ => TxStatus::Error,
    }
}

/// Whether the driver's ACK buffer (PHR first) holds an Imm-Ack for
/// `sequence`.
fn is_ack_for(raw: &[u8], sequence: Option<u8>) -> bool {
    let Some(sequence) = sequence else {
        return false;
    };
    let phr = usize::from(raw[0] & 0x7f);
    phr == 5 && radio_lab_protocol::is_ack_for(&raw[1..4], sequence)
}

const COMMAND_STOP: u8 = 0x45;
pub const COMMAND_ED_START: u8 = 0x44;

/// Write the MAC command register (`COMMAND.opcode`), as the driver's
/// `set_cmd`. Callers hold a critical section so the driver's interrupt
/// cannot interleave.
pub fn set_command(opcode: u8) {
    IEEE802154::regs()
        .command()
        .modify(|_, w| unsafe { w.opcode().bits(opcode) });
}

/// Stop whatever the MAC is doing (STOP), as the driver's
/// `stop_current_operation` does before it starts something else.
pub fn stop() {
    set_command(COMMAND_STOP);
}

//! [`IdfRadioPhy`]: zigbee-mac's [`RadioPhy`] over ESP-IDF's 802.15.4 driver.

use core::future::Future;
use core::num::NonZeroU32;
use core::pin::Pin;
use core::sync::atomic::{AtomicBool, Ordering};
use core::task::{Context, Poll};

use embassy_time::{Duration, Instant, Timer};
use zigbee_mac::esp_shared::{Entropy, EntropyFailure};
use zigbee_mac::{
    AckResult, AckWaitTx, EndDevice, MAX_PHY_FRAME_LEN, MacError, MacPib, Parent, PhyAddressFilter,
    PhyCapabilities, PhyError, PhyRxFrame, PibAttribute, PibValue, PlatformServices, PollAckReport,
    RadioPhy, SoftMacCore,
};
use zigbee_types::{IeeeAddress, MacAddress};

use crate::aes::{IdfAes128, IdfAesEngine, IdfAesError};
use crate::pending::PendingSources;
use crate::shared::{
    CALLBACKS, EVENT_ED, EVENT_RX, EVENT_TX, SHARED, TX_FRAME, TxOutcome, on_wake_timer,
};
use crate::sys;

/// `phyTransmitPower` after construction and MLME-RESET (dBm), as the
/// esp-hal ESP backend; clamped into the PHY library's table
/// ([`RadioPhy::default_tx_power_dbm`]).
pub const DEFAULT_TX_POWER_DBM: i8 = 10;

/// Bound on one transmission: CCA (128 µs) + a 133-octet PPDU (4256 µs) +
/// the hardware ACK wait (`esp_ieee802154_get_ack_timeout`, default
/// 1728 µs) is about 6.2 ms; the driver's own last-resort ACK timer is
/// 200 ms. A transmission without a result after this is aborted.
const TX_DONE_TIMEOUT_US: u64 = 20_000;

/// Margin after an energy-detect window for its ED_DONE interrupt.
const ED_DONE_MARGIN_US: u64 = 2_000;

/// Largest single ED measurement: the driver's ED duration register field is
/// 16 bits (`ieee802154_ll_set_ed_duration(uint16_t)`), in symbols.
const ED_MAX_SYMBOLS: u32 = u16::MAX as u32;

/// Retained-RX depth of the soft MAC built on this PHY.
pub const IDF_PENDING_RX: usize = zigbee_mac::soft_mac::DEFAULT_PENDING_RX;
/// Indication slots of [`IdfParentMac`].
pub const IDF_PARENT_EVENTS: usize = 8;
/// Concurrent associations of [`IdfParentMac`].
pub const IDF_PARENT_ASSOCIATIONS: usize = 8;

/// Shared software MAC (end-device role) on the ESP-IDF radio.
pub type IdfSoftMac = SoftMacCore<IdfRadioPhy, EndDevice, IDF_PENDING_RX>;

/// Shared software MAC (parent: router/coordinator role) on the ESP-IDF
/// radio. `PENDING = 0`: Frame Pending is owned by the driver's auto-ACK
/// source table (see [`crate::ACK_PENDING_SOURCES`]).
pub type IdfParentMac =
    SoftMacCore<IdfRadioPhy, Parent<IDF_PARENT_EVENTS, IDF_PARENT_ASSOCIATIONS, 0>, IDF_PENDING_RX>;

/// The one radio: the driver's callbacks have no context argument, so their
/// state is static and only one [`IdfRadioPhy`] may exist.
static TAKEN: AtomicBool = AtomicBool::new(false);

/// Why [`IdfRadioPhy::new`] failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IdfRadioError {
    /// An [`IdfRadioPhy`] already exists.
    AlreadyInUse,
    /// `esp_ieee802154_event_callback_list_register` failed: the radio is
    /// already enabled (by another owner, e.g. OpenThread).
    RegisterCallbacks(sys::EspErr),
    /// `esp_ieee802154_enable` failed.
    Enable(sys::EspErr),
    /// A configuration call failed.
    Configure(sys::EspErr),
    /// The AES engine failed its start-up test.
    Aes(IdfAesError),
    /// `esp_read_mac(ESP_MAC_IEEE802154)` failed.
    ReadMac(sys::EspErr),
    /// `esp_timer_create` failed for the wake timer (the callbacks' way to
    /// wake a parked PHY future).
    WakeTimer(sys::EspErr),
}

/// Free-running counters since [`IdfRadioPhy::new`] (wrap at `u32::MAX`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RadioStats {
    /// Frames copied into the receive ring.
    pub rx_frames: u32,
    /// Frames dropped because the ring was full (the stack fell behind).
    pub rx_ring_full: u32,
    /// Frames dropped as malformed (PHR below 3).
    pub rx_invalid: u32,
    /// `esp_ieee802154_receive_handle_done` refusals (should stay 0).
    pub handle_done_failed: u32,
    /// Transmissions handed to the driver.
    pub tx_started: u32,
    /// TX done callbacks.
    pub tx_done: u32,
    /// TX failed callbacks (busy CCA, no ACK, abort, coexistence).
    pub tx_failed: u32,
    /// Transmissions without any result within the bound, aborted.
    pub tx_timeouts: u32,
    /// Energy measurements without a result, abandoned.
    pub ed_timeouts: u32,
    /// Wake-ups of a parked PHY future started by a callback (the wake
    /// `esp_timer`), one per event the PHY was waiting for.
    pub wakes: u32,
    /// Wake-ups a callback could not start (should stay 0; the waiter then
    /// resumes at its deadline).
    pub wake_errors: u32,
}

/// Snapshot of [`RadioStats`].
pub fn radio_stats() -> RadioStats {
    let c = &SHARED.counters;
    let load = |counter: &core::sync::atomic::AtomicU32| counter.load(Ordering::Relaxed);
    RadioStats {
        rx_frames: load(&c.rx_frames),
        rx_ring_full: load(&c.rx_ring_full),
        rx_invalid: load(&c.rx_invalid),
        handle_done_failed: load(&c.handle_done_failed),
        tx_started: load(&c.tx_started),
        tx_done: load(&c.tx_done),
        tx_failed: load(&c.tx_failed),
        tx_timeouts: load(&c.tx_timeouts),
        ed_timeouts: load(&c.ed_timeouts),
        wakes: load(&c.wakes),
        wake_errors: load(&c.wake_errors),
    }
}

/// The factory EUI-64 in over-the-air order (as [`IeeeAddress`] holds it):
/// `esp_read_mac(ESP_MAC_IEEE802154)`, which ESP-IDF returns most significant
/// octet first, reversed. The same identity as the esp-hal backend's eFuse
/// read and ESP-IDF's Zigbee/Thread stacks.
pub fn factory_eui64() -> Result<IeeeAddress, IdfRadioError> {
    let mut mac = [0u8; 8];
    // SAFETY: an 8-byte buffer, as ESP_MAC_IEEE802154 requires.
    let result = unsafe { sys::esp_read_mac(mac.as_mut_ptr(), sys::ESP_MAC_IEEE802154) };
    if result != sys::ESP_OK {
        return Err(IdfRadioError::ReadMac(result));
    }
    mac.reverse();
    Ok(mac)
}

/// The PHY library's TX power table range (dBm), as ESP-IDF's
/// `IEEE802154_TXPOWER_VALUE_MIN/MAX` (`esp_ieee802154_pib.c`); an empty
/// table supports no setting.
fn tx_power_range() -> (i8, i8) {
    let mut length = 0u8;
    // SAFETY: the library writes the length and returns its static table.
    let table = unsafe { sys::bt_bb_get_tx_pwr_table(&mut length) };
    if table.is_null() || length == 0 {
        return (i8::MAX, i8::MIN);
    }
    // SAFETY: `length` entries at `table`, static.
    let table = unsafe { core::slice::from_raw_parts(table, usize::from(length)) };
    (table[0], table[usize::from(length) - 1])
}

/// [`DEFAULT_TX_POWER_DBM`] inside the table range (unchanged without a
/// table, where every power setting fails).
fn default_power((min, max): (i8, i8)) -> i8 {
    if min <= max {
        DEFAULT_TX_POWER_DBM.clamp(min, max)
    } else {
        DEFAULT_TX_POWER_DBM
    }
}

fn esp_ok(result: sys::EspErr) -> Result<(), sys::EspErr> {
    if result == sys::ESP_OK {
        Ok(())
    } else {
        Err(result)
    }
}

/// One 32-bit word of `esp_fill_random`.
fn random_word() -> u32 {
    let mut word = [0u8; 4];
    // SAFETY: a 4-byte buffer.
    unsafe { sys::esp_fill_random(word.as_mut_ptr().cast(), word.len()) };
    u32::from_le_bytes(word)
}

/// Create the wake `esp_timer` once (task context); it lives for the
/// program, like the callbacks that start it.
fn ensure_wake_timer() -> Result<(), sys::EspErr> {
    if !SHARED.wake_timer().is_null() {
        return Ok(());
    }
    let args = sys::EspTimerCreateArgs {
        callback: Some(on_wake_timer),
        arg: core::ptr::null_mut(),
        dispatch_method: sys::ESP_TIMER_TASK,
        name: c"zrs-radio".as_ptr(),
        skip_unhandled_events: false,
    };
    let mut handle: sys::EspTimerHandle = core::ptr::null_mut();
    // SAFETY: valid arguments; ESP-IDF copies them (the name is static).
    let result = unsafe { sys::esp_timer_create(&args, &mut handle) };
    if result != sys::ESP_OK || handle.is_null() {
        return Err(if result == sys::ESP_OK {
            sys::ESP_FAIL
        } else {
            result
        });
    }
    // Only the `TAKEN` owner gets here: no concurrent creation.
    SHARED.set_wake_timer(handle);
    Ok(())
}

/// Park until `ready()` holds (a callback for `event` wakes the future, see
/// `shared`'s module documentation) or `deadline` passes. `true`: ready.
/// No polling: between wake-ups the future is idle.
pub(crate) struct EventWait<F> {
    event: u32,
    ready: F,
    timer: Timer,
}

impl<F: FnMut() -> bool> EventWait<F> {
    pub(crate) fn new(event: u32, deadline: Instant, ready: F) -> Self {
        Self {
            event,
            ready,
            timer: Timer::at(deadline),
        }
    }
}

impl<F: FnMut() -> bool + Unpin> Future for EventWait<F> {
    type Output = bool;

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<bool> {
        let event = self.event;
        if (self.ready)() {
            SHARED.disarm_wait(event);
            return Poll::Ready(true);
        }
        SHARED.waker.register(cx.waker());
        SHARED.arm_wait(event);
        // Re-check after arming: an event published before the bit was set
        // started no wake-up.
        if (self.ready)() {
            SHARED.disarm_wait(event);
            return Poll::Ready(true);
        }
        if Pin::new(&mut self.timer).poll(cx).is_ready() {
            SHARED.disarm_wait(event);
            return Poll::Ready(false);
        }
        Poll::Pending
    }
}

impl<F> Drop for EventWait<F> {
    fn drop(&mut self) {
        SHARED.disarm_wait(self.event);
    }
}

/// Undoes a half-finished [`IdfRadioPhy::new`].
struct StartGuard {
    enabled: bool,
    registered: bool,
}

impl Drop for StartGuard {
    fn drop(&mut self) {
        // SAFETY: plain driver calls, in reverse order of `new`.
        unsafe {
            if self.enabled {
                let _ = sys::esp_ieee802154_disable();
            }
            if self.registered {
                let _ = sys::esp_ieee802154_event_callback_list_unregister();
            }
        }
        TAKEN.store(false, Ordering::Release);
    }
}

/// Aborts a transmission the driver has not finished when its future is
/// dropped, so the static TX buffer (read by the radio DMA) is free again.
struct TxInFlight;

impl Drop for TxInFlight {
    fn drop(&mut self) {
        if SHARED.tx_pending() {
            // Stops the current operation: the driver reports the frame as
            // failed (abort/no ACK) synchronously and the DMA stops.
            // SAFETY: plain driver call from task context.
            let _ = unsafe { sys::esp_ieee802154_receive() };
        }
        SHARED.end_tx();
    }
}

/// ESP-IDF IEEE 802.15.4 radio through the portable PHY contract.
///
/// - **TX**: one CCA + transmission (`esp_ieee802154_transmit(frame, true)`);
///   for frames requesting an ACK the radio waits for it in hardware
///   (auto-ACK RX) and the driver reports it with the TX result, so
///   [`RadioPhy::try_transmit_acknowledged`] is [`AckWaitTx`]: busy CCA →
///   [`PhyError::ChannelBusy`], no/invalid ACK → `Ok(None)`. The soft MAC
///   keeps CSMA-CA backoff and `macMaxFrameRetries`.
/// - **RX**: the driver keeps the receiver on between operations
///   (`rx_when_idle`) and auto-ACKs matching frames in hardware; the
///   callback copies each frame into a [`crate::RX_RING_DEPTH`]-frame ring.
/// - **Parent role**: Frame Pending of each auto-ACK from the driver's
///   source-match table (see [`crate::ACK_PENDING_SOURCES`]); each received
///   Data Request is marked with the Frame Pending the driver configured for
///   its ACK, which holds frames back but is reported as unknown
///   ([`PollAckReport::Unknown`]: an aborted ACK is delivered the same way).
/// - **Not supported** (explicit errors/defaults): timed transmission
///   (`timed-tx`'s `transmit_at`/GP triggered replies), software ACK
///   ([`RadioPhy::send_ack`]), acknowledged transmission in promiscuous mode
///   (the driver turns ACK reception off with the filter, so such frames
///   report no ACK).
pub struct IdfRadioPhy {
    aes: IdfAesEngine,
    entropy: Entropy,
    pending: PendingSources,
    tx_power: (i8, i8),
    promiscuous: bool,
    rx_on_when_idle: bool,
    /// `esp_ieee802154_sleep` was called; the next operation wakes it.
    asleep: bool,
    poll_response_wait_us: u32,
}

impl IdfRadioPhy {
    /// Take the radio: register the callbacks, enable 802.15.4, configure
    /// filtered mode with hardware auto-ACK, `rx_when_idle`, source-matched
    /// Frame Pending and the default TX power, run the AES KATs and the RNG
    /// start-up test, and start receiving.
    ///
    /// The radio must not be enabled by anyone else (OpenThread, an earlier
    /// owner): callbacks can only be registered while it is disabled.
    pub fn new() -> Result<Self, IdfRadioError> {
        if TAKEN.swap(true, Ordering::AcqRel) {
            return Err(IdfRadioError::AlreadyInUse);
        }
        let mut guard = StartGuard {
            enabled: false,
            registered: false,
        };
        let aes = IdfAesEngine::new().map_err(IdfRadioError::Aes)?;
        ensure_wake_timer().map_err(IdfRadioError::WakeTimer)?;
        SHARED.reset();
        // SAFETY: the callbacks and the statics they use live for the
        // program; the radio is disabled (checked by the driver).
        esp_ok(unsafe { sys::esp_ieee802154_event_callback_list_register(CALLBACKS) })
            .map_err(IdfRadioError::RegisterCallbacks)?;
        guard.registered = true;
        // SAFETY: plain driver call.
        esp_ok(unsafe { sys::esp_ieee802154_enable() }).map_err(IdfRadioError::Enable)?;
        guard.enabled = true;

        // With the RF enabled: ESP-IDF's condition for true random words
        // (`esp_random.h`; Programming Guide "Random Number Generation").
        let entropy = Entropy::start(random_word);
        if let Some(failure) = entropy.failed() {
            log::error!(
                "[IDF RADIO] hardware RNG failed its {} (0x{:08x} repeated): no keys, no formation until reset",
                failure.test(),
                failure.word()
            );
        }
        let tx_power = tx_power_range();
        let mut pending = PendingSources::new();
        // SAFETY: plain driver calls.
        unsafe {
            // Filtered mode: the soft MAC programs PAN ID and addresses
            // before its first operation. Promiscuous mode would turn the
            // hardware auto-ACK off (`esp_ieee802154_set_promiscuous`).
            esp_ok(sys::esp_ieee802154_set_promiscuous(false))
                .and(esp_ok(sys::esp_ieee802154_set_rx_when_idle(true)))
                .and(esp_ok(sys::esp_ieee802154_set_coordinator(false)))
                .and(esp_ok(sys::esp_ieee802154_set_pending_mode(
                    sys::AUTO_PENDING_ENABLE,
                )))
                .and(esp_ok(sys::esp_ieee802154_set_txpower(default_power(
                    tx_power,
                ))))
                .map_err(IdfRadioError::Configure)?;
        }
        pending.clear();
        // SAFETY: plain driver call.
        esp_ok(unsafe { sys::esp_ieee802154_receive() }).map_err(IdfRadioError::Configure)?;
        // Started: from here `Drop for IdfRadioPhy` releases the radio.
        core::mem::forget(guard);
        Ok(Self {
            aes,
            entropy,
            pending,
            tx_power,
            promiscuous: false,
            rx_on_when_idle: false,
            asleep: false,
            poll_response_wait_us: <Self as RadioPhy>::POLL_RESPONSE_WAIT_US,
        })
    }

    /// Override the data-poll response window (µs); see the esp-hal
    /// backend's method of the same name. Association polls keep the
    /// default.
    #[must_use]
    pub fn with_poll_response_wait_us(mut self, wait_us: NonZeroU32) -> Self {
        self.poll_response_wait_us = wait_us.get();
        self
    }

    /// The RNG health-test failure, if the RNG failed (keys are refused).
    pub fn entropy_failure(&self) -> Option<EntropyFailure> {
        self.entropy.failed()
    }

    /// Build the end-device [`IdfSoftMac`]: factory EUI-64, DSN/BSN seeded
    /// from the RNG, `phyTransmitPower` at [`RadioPhy::default_tx_power_dbm`].
    pub fn into_soft_mac(self) -> Result<IdfSoftMac, MacError> {
        let pib = self.initial_pib()?;
        SoftMacCore::new_custom(self, pib)
    }

    /// Build the parent (router/coordinator) [`IdfParentMac`] with an empty
    /// Frame Pending source table. A PAN coordinator additionally needs
    /// zigbee-mac's `pan-coordinator` feature.
    pub fn into_parent_mac(mut self) -> Result<IdfParentMac, MacError> {
        self.pending.clear();
        let pib = self.initial_pib()?;
        SoftMacCore::new_custom(self, pib)
    }

    fn initial_pib(&self) -> Result<MacPib, MacError> {
        let eui64 = factory_eui64().map_err(|_| MacError::RadioError)?;
        // DSN/BSN seeds are not key material (the esp-hal backend reads the
        // RNG unchecked for them too).
        // SAFETY: plain driver call.
        let seed = unsafe { sys::esp_random() };
        let mut pib = MacPib::new(eui64, seed as u8, (seed >> 8) as u8);
        pib.set(
            PibAttribute::PhyTransmitPower,
            PibValue::I8(self.default_tx_power_dbm()),
        )
        .map_err(|_| MacError::InvalidParameter)?;
        Ok(pib)
    }

    /// Make a pending PIB change (channel, promiscuous mode) take effect:
    /// `esp_ieee802154_receive` restarts reception when the driver has one
    /// pending and returns at once otherwise. A restart aborts a frame (or
    /// an auto-ACK) in progress, as any reconfiguration does.
    fn apply_rx_config(&mut self) -> Result<(), PhyError> {
        if self.asleep {
            // Applied by the operation that wakes the radio.
            return Ok(());
        }
        // SAFETY: plain driver call.
        esp_ok(unsafe { sys::esp_ieee802154_receive() }).map_err(|_| PhyError::Hardware)
    }

    fn ensure_awake(&mut self) -> Result<(), PhyError> {
        if self.asleep {
            self.asleep = false;
            // SAFETY: plain driver call.
            esp_ok(unsafe { sys::esp_ieee802154_receive() }).map_err(|_| PhyError::Hardware)?;
        }
        Ok(())
    }

    /// Move the oldest received frame into `frame`.
    fn take_frame(frame: &mut PhyRxFrame) -> bool {
        SHARED
            .pop_rx(|data, rssi_dbm, acked_with_fp| {
                // `from_slice` resets every optional field (RSSI, RX time),
                // whatever zigbee-mac features the application enabled.
                let Ok(mut received) =
                    PhyRxFrame::from_slice(data, zigbee_mac::lqi::from_rssi_dbm(rssi_dbm))
                else {
                    return false;
                };
                #[cfg(feature = "rx-rssi")]
                {
                    received.rssi_dbm = rssi_dbm;
                }
                // The Frame Pending the driver configured for this frame's
                // auto-ACK (`esp_ieee802154_frame_info_t::pending`): its
                // intent, not proof that the ACK went on air (see
                // `POLL_ACK_REPORT`). A poll marked FP = 0 waits for the
                // next poll, which is also right when its ACK was aborted:
                // the child repeats an unacknowledged poll.
                if zigbee_mac::ack_pending::data_request_source(data).is_some() {
                    received.set_acked_without_frame_pending(!acked_with_fp);
                }
                *frame = received;
                true
            })
            .unwrap_or(false)
    }

    /// One CCA + transmission; waits for the driver's result.
    async fn transmit_frame(&mut self, frame: &[u8]) -> Result<TxOutcome, PhyError> {
        if frame.len() > MAX_PHY_FRAME_LEN {
            return Err(PhyError::FrameTooLong);
        }
        // No transmission is in flight: every earlier one completed or was
        // aborted by its `TxInFlight` guard.
        // SAFETY: see above.
        unsafe { TX_FRAME.load(frame) };
        SHARED.begin_tx();
        let in_flight = TxInFlight;
        // SAFETY: `TX_FRAME` is static and holds `[PHR, frame]`.
        let result = unsafe { sys::esp_ieee802154_transmit(TX_FRAME.as_ptr(), true) };
        self.asleep = false;
        if result != sys::ESP_OK {
            drop(in_flight);
            return Err(PhyError::Hardware);
        }
        let deadline = Instant::now() + Duration::from_micros(TX_DONE_TIMEOUT_US);
        loop {
            // A radio that was receiving or sending an ACK fails the
            // transmission inside `esp_ieee802154_transmit` already.
            if let Some(outcome) = SHARED.tx_outcome() {
                drop(in_flight);
                return Ok(outcome);
            }
            if Instant::now() >= deadline {
                SHARED.counters.tx_timeouts.fetch_add(1, Ordering::Relaxed);
                log::warn!("[IDF RADIO] no TX result within 20 ms, aborting");
                drop(in_flight);
                // Retried by CSMA-CA, as the esp-hal backend's TX timeout.
                return Err(PhyError::ChannelBusy);
            }
            EventWait::new(EVENT_TX, deadline, || SHARED.tx_outcome().is_some()).await;
        }
    }

    /// One energy measurement of at most [`ED_MAX_SYMBOLS`], in dBm.
    async fn measure_energy(&mut self, symbols: u32) -> Result<i8, PhyError> {
        SHARED.begin_ed();
        // SAFETY: plain driver call.
        let result = unsafe { sys::esp_ieee802154_energy_detect(symbols) };
        self.asleep = false;
        if result != sys::ESP_OK {
            SHARED.end_ed();
            return Err(PhyError::Hardware);
        }
        let deadline =
            Instant::now() + Duration::from_micros(u64::from(symbols) * 16 + ED_DONE_MARGIN_US);
        loop {
            if let Some(dbm) = SHARED.ed_result() {
                SHARED.end_ed();
                return Ok(dbm);
            }
            if Instant::now() >= deadline {
                SHARED.end_ed();
                SHARED.counters.ed_timeouts.fetch_add(1, Ordering::Relaxed);
                // ED aborted or refused by coexistence (reported only through
                // the driver's weak `esp_ieee802154_ed_failed`): stop it and
                // receive again.
                // SAFETY: plain driver call.
                let _ = unsafe { sys::esp_ieee802154_receive() };
                return Err(PhyError::Hardware);
            }
            EventWait::new(EVENT_ED, deadline, || SHARED.ed_result().is_some()).await;
        }
    }
}

impl Drop for IdfRadioPhy {
    fn drop(&mut self) {
        // SAFETY: plain driver calls; no transmission is in flight (every
        // transmit future borrows `self`).
        unsafe {
            let _ = sys::esp_ieee802154_disable();
            let _ = sys::esp_ieee802154_event_callback_list_unregister();
        }
        TAKEN.store(false, Ordering::Release);
    }
}

fn tx_error(error: sys::TxError) -> PhyError {
    match error {
        // Busy CCA, a radio that was receiving or ACKing (reported as abort
        // without CCA, busy CCA with it), or the coexistence arbiter's
        // refusal: nothing went on air, CSMA-CA backs off.
        sys::TX_ERR_CCA_BUSY | sys::TX_ERR_ABORT | sys::TX_ERR_COEXIST => PhyError::ChannelBusy,
        // Hardware security is never used; anything else is unexpected.
        _ => PhyError::Hardware,
    }
}

impl RadioPhy for IdfRadioPhy {
    type Tx = AckWaitTx;

    /// As the esp-hal backend: the parent sends the buffered frame right
    /// after the Frame Pending ACK.
    const POLL_RESPONSE_WAIT_US: u32 = 250_000;
    const DEFAULT_TX_POWER_DBM: i8 = DEFAULT_TX_POWER_DBM;
    /// As the esp-hal backend: retrieve frames a parent queued by EUI-64.
    const POLL_EXTENDED_FALLBACK: bool = true;
    /// `Unknown`: each Data Request is marked with the Frame Pending the
    /// driver *configured* for its auto-ACK (`frame_info.pending`, set in
    /// `isr_handle_rx_done` before the ACK is sent), and the marks hold
    /// frames back, but they are not reported as the ACK's value.
    ///
    /// ESP-IDF v6.1.1 delivers the frame through the same `rx_done`
    /// callback, with the same `pending`, whether the ACK went out
    /// (`isr_handle_ack_tx_done`) or was abandoned: a TX-ACK timeout or
    /// coexistence break (`isr_handle_tx_ack_phase_rx_abort`), or
    /// `stop_tx_ack` when `esp_ieee802154_energy_detect`, `_sleep` or
    /// `_receive` with a pending PIB stops the radio mid-ACK. No callback
    /// tells the two apart (`tx_sfd_done` fires on the ACK's SFD, which an
    /// ACK broken later also sent, and carries the last TX frame, not the
    /// ACK). So a mark can be wrong ("acknowledged with FP = 0" for a poll
    /// that got no ACK), which excludes `MarkedClear` as well as `Exact`
    /// (`zigbee_mac::PollAckReport`).
    const POLL_ACK_REPORT: PollAckReport = PollAckReport::Unknown;

    fn poll_response_wait_us(&self) -> u32 {
        self.poll_response_wait_us
    }

    fn capabilities(&self) -> PhyCapabilities {
        PhyCapabilities {
            hardware_auto_ack: true,
            hardware_address_filter: true,
            tx_power_min: self.tx_power.0,
            tx_power_max: self.tx_power.1,
        }
    }

    fn default_tx_power_dbm(&self) -> i8 {
        default_power(self.tx_power)
    }

    /// One CCA + transmission. A frame that requests an ACK still waits
    /// for it in hardware; its absence does not fail this call (the frame
    /// was sent).
    async fn try_transmit(&mut self, frame: &[u8]) -> Result<(), PhyError> {
        match self.transmit_frame(frame).await? {
            TxOutcome::Done(_) => Ok(()),
            TxOutcome::Failed(sys::TX_ERR_NO_ACK | sys::TX_ERR_INVALID_ACK) => Ok(()),
            TxOutcome::Failed(error) => Err(tx_error(error)),
        }
    }

    /// ACKs are generated by the radio.
    async fn send_ack(&mut self, _sequence: u8, _frame_pending: bool) -> Result<(), PhyError> {
        Err(PhyError::Unsupported)
    }

    async fn receive(&mut self, timeout_us: u32, frame: &mut PhyRxFrame) -> Result<bool, PhyError> {
        self.ensure_awake()?;
        let deadline = Instant::now() + Duration::from_micros(timeout_us.into());
        loop {
            if Self::take_frame(frame) {
                return Ok(true);
            }
            if Instant::now() >= deadline {
                return Ok(false);
            }
            EventWait::new(EVENT_RX, deadline, || SHARED.rx_pending()).await;
        }
    }

    fn set_channel(&mut self, channel: u8) -> Result<(), PhyError> {
        // The driver `assert`s a valid channel.
        if !(11..=26).contains(&channel) {
            return Err(PhyError::InvalidChannel);
        }
        // SAFETY: plain driver call with a valid channel.
        esp_ok(unsafe { sys::esp_ieee802154_set_channel(channel) })
            .map_err(|_| PhyError::Hardware)?;
        self.apply_rx_config()
    }

    /// The driver maps the power onto the PHY library's table (the highest
    /// entry not above the request); applied from the next transmission.
    fn set_tx_power(&mut self, dbm: i8) -> Result<(), PhyError> {
        let (min, max) = self.tx_power;
        if !(min..=max).contains(&dbm) {
            return Err(PhyError::Unsupported);
        }
        // SAFETY: plain driver call.
        esp_ok(unsafe { sys::esp_ieee802154_set_txpower(dbm) }).map_err(|_| PhyError::Hardware)
    }

    /// ED over `duration_us` (at least 8 symbols) on the current channel:
    /// the driver's average-RSS measurement, in windows of at most 65 535
    /// symbols (its register width); the highest window is reported, on
    /// [`zigbee_mac::lqi::ed_from_dbm`]'s scale. Reception pauses for it.
    async fn energy_detect(&mut self, duration_us: u32) -> Result<u8, PhyError> {
        let mut remaining = (duration_us / 16).max(8);
        let mut level = 0u8;
        while remaining > 0 {
            let symbols = remaining.min(ED_MAX_SYMBOLS);
            let dbm = self.measure_energy(symbols).await?;
            level = level.max(zigbee_mac::lqi::ed_from_dbm(dbm));
            remaining -= symbols;
        }
        Ok(level)
    }

    /// Program PAN ID, short and extended address and filtered mode with
    /// hardware auto-ACK, or promiscuous mode (`None`), in which the driver
    /// turns auto-ACK TX and RX off (`esp_ieee802154_set_promiscuous`).
    fn set_address_filter(&mut self, filter: Option<PhyAddressFilter>) -> Result<(), PhyError> {
        // SAFETY: plain driver calls; the extended address is 8 octets in
        // over-the-air order, as `IeeeAddress` stores it and the driver
        // expects (`ieee802154_ll_set_multipan_ext_addr`).
        let result = unsafe {
            match &filter {
                None => esp_ok(sys::esp_ieee802154_set_promiscuous(true)),
                Some(filter) => esp_ok(sys::esp_ieee802154_set_panid(filter.pan_id.0))
                    .and(esp_ok(sys::esp_ieee802154_set_short_address(
                        filter.short_address.0,
                    )))
                    .and(esp_ok(sys::esp_ieee802154_set_extended_address(
                        filter.extended_address.as_ptr(),
                    )))
                    .and(esp_ok(sys::esp_ieee802154_set_promiscuous(false))),
            }
        };
        result.map_err(|_| PhyError::Hardware)?;
        self.promiscuous = filter.is_none();
        self.apply_rx_config()
    }

    /// One CCA + transmission with the hardware ACK wait.
    async fn try_transmit_acknowledged(
        &mut self,
        frame: &[u8],
    ) -> Result<Option<AckResult>, PhyError> {
        // A frame without a sequence number cannot request an ACK.
        let Some(&sequence) = frame.get(2) else {
            return Err(PhyError::Unsupported);
        };
        if !self.rx_on_when_idle {
            // Idle-RX discard, as the esp-hal backend: a receiver that was
            // really off while idle would not have heard these frames.
            SHARED.discard_rx();
        }
        match self.transmit_frame(frame).await? {
            TxOutcome::Done(Some(ack)) => Ok(zigbee_mac::frames::ack_info(&ack)
                .filter(|&(ack_sequence, _)| ack_sequence == sequence)
                .map(|(_, frame_pending)| AckResult { frame_pending })),
            // Sent, but no ACK was received (promiscuous mode turns ACK
            // reception off) or the driver had no buffer for it.
            TxOutcome::Done(None) => Ok(None),
            TxOutcome::Failed(sys::TX_ERR_NO_ACK | sys::TX_ERR_INVALID_ACK) => Ok(None),
            TxOutcome::Failed(error) => Err(tx_error(error)),
        }
    }

    fn set_ack_frame_pending(
        &mut self,
        source: &MacAddress,
        pending: bool,
    ) -> Result<(), PhyError> {
        self.pending.set(source, pending)
    }

    fn clear_ack_frame_pending(&mut self) {
        self.pending.clear();
    }

    /// Recorded for the idle-RX discard and the sleep veto; the driver's
    /// own `rx_when_idle` stays on (the receiver is turned off only by
    /// [`Self::sleep`]).
    fn set_rx_on_when_idle(&mut self, enabled: bool) {
        self.rx_on_when_idle = enabled;
    }

    /// `esp_ieee802154_sleep` (receiver and RF off). Vetoed with
    /// [`PhyError::ChannelBusy`] while `macRxOnWhenIdle` or promiscuous
    /// mode needs the receiver; frames received while idle are discarded.
    fn sleep(&mut self) -> Result<(), PhyError> {
        if self.rx_on_when_idle || self.promiscuous {
            return Err(PhyError::ChannelBusy);
        }
        SHARED.discard_rx();
        // SAFETY: plain driver call; no transmission is in flight.
        esp_ok(unsafe { sys::esp_ieee802154_sleep() }).map_err(|_| PhyError::Hardware)?;
        // Stopping the radio delivers a frame whose auto-ACK was on the air
        // (`stop_tx_ack`) from inside that call: idle reception as well.
        SHARED.discard_rx();
        self.asleep = true;
        Ok(())
    }

    /// Receive again (RF on); the soft MAC re-applies its configuration.
    fn wake(&mut self) -> Result<(), PhyError> {
        self.asleep = false;
        // SAFETY: plain driver call.
        esp_ok(unsafe { sys::esp_ieee802154_receive() }).map_err(|_| PhyError::Hardware)
    }
}

impl zigbee_crypto::ForwardAesProvider for IdfRadioPhy {
    fn forward_cipher(
        &mut self,
        key: &zigbee_crypto::AesKey,
    ) -> impl zigbee_crypto::Aes128Forward + '_ {
        IdfAes128::new(&mut self.aes, *key)
    }
}

impl PlatformServices for IdfRadioPhy {
    fn monotonic_micros(&self) -> u32 {
        // SAFETY: plain read of the ESP-IDF system timer.
        unsafe { sys::esp_timer_get_time() as u32 }
    }

    async fn delay_micros(&mut self, duration_us: u32) {
        Timer::after_micros(u64::from(duration_us)).await;
    }

    /// `esp_fill_random` words through the RNG health test; refused
    /// ([`MacError::SecurityError`]) after a failure, until reset.
    fn fill_random(&mut self, output: &mut [u8]) -> Result<(), MacError> {
        self.entropy.fill(output, random_word).map_err(|failure| {
            log::error!(
                "[IDF RADIO] hardware RNG failed its {} (0x{:08x} repeated): random bytes refused until reset",
                failure.test(),
                failure.word()
            );
            MacError::SecurityError
        })
    }
}

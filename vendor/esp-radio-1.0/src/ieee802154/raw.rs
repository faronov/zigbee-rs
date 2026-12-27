use esp_hal::{handler, interrupt::Priority, peripherals::IEEE802154};
// esp-radio 0.18/1.0 port: PHY guards come from `esp_phy`, the modem clock gate
// and the radio clock initialisation from this crate's `radio_clocks`, the
// coexistence bindings from `crate::sys` (as upstream 0.18 `raw.rs`).
use esp_phy::{PhyClockGuard, PhyInitGuard};
use esp_sync::NonReentrantMutex;

use crate::{
    radio_clocks::{clocks_ll::enable_ieee802154, init_radio_clocks},
    sys::include::{
        ieee802154_coex_event_t, ieee802154_coex_event_t_IEEE802154_IDLE,
        ieee802154_coex_event_t_IEEE802154_LOW, ieee802154_coex_event_t_IEEE802154_MIDDLE,
    },
};

use super::{
    cca::CcaRefusal,
    frame::{
        FRAME_SIZE, FRAME_VERSION_1, FRAME_VERSION_2, frame_get_version, frame_is_ack_required,
    },
    hal::*,
    pib::*,
    rx_queue::{AckSlot, RxQueue},
};

const PHY_ENABLE_VERSION_PRINT: u8 = 1;

static mut RX_BUFFER: [u8; FRAME_SIZE] = [0u8; FRAME_SIZE];

struct IeeeState {
    state: Ieee802154State,
    rx_queue: RxQueue<RawReceived>,
    ack: AckSlot,
    /// The clear channel assessment refused the last transmission.
    cca_refusal: Option<CcaRefusal>,
}

static STATE: NonReentrantMutex<IeeeState> = NonReentrantMutex::new(IeeeState {
    state: Ieee802154State::Idle,
    rx_queue: RxQueue::new(10),
    ack: AckSlot::Idle,
    cca_refusal: None,
});

/// Decides the Frame Pending bit of the hardware auto-ACK for one received
/// frame (local patch, see `LOCAL-PATCHES.md`). Runs in the RX_DONE
/// interrupt between the end of the frame and the ACK the hardware sends
/// `aTurnaroundTime` later, so it must be short and must not block.
#[cfg(feature = "ieee802154-ack-pending")]
pub type AckPendingFn = fn(&[u8]) -> bool;

#[cfg(feature = "ieee802154-ack-pending")]
static ACK_PENDING_FN: NonReentrantMutex<Option<AckPendingFn>> = NonReentrantMutex::new(None);

#[cfg(feature = "ieee802154-ack-pending")]
pub(crate) fn set_ack_pending_fn(hook: Option<AckPendingFn>) {
    // No register access here (the driver may already be shut down): the
    // RX_DONE handler rewrites the bit before every auto-ACK, `false` once
    // the hook is gone.
    ACK_PENDING_FN.with(|slot| *slot = hook);
}

/// ESP-IDF `ieee802154_ack_config_pending_bit()` equivalent for
/// `PendingMode::Enable`: before the hardware ACK leaves, program its Frame
/// Pending bit from the hook. Every auto-acknowledged frame rewrites the
/// bit, so a stale `true` never leaks into a later ACK.
///
/// `true`: the bit came too late, the ACK was already on the air (interrupts
/// masked by a flash erase). `events` is what the interrupt found.
#[cfg(feature = "ieee802154-ack-pending")]
fn config_ack_pending_bit(events: u16) -> bool {
    // SAFETY: RX_BUFFER is only written by the RX DMA, which is between
    // frames while RX_DONE is handled; this is the same read the queue push
    // below performs.
    let frame = unsafe {
        let buffer = &*core::ptr::addr_of!(RX_BUFFER);
        let len = usize::from(buffer[0]).min(FRAME_SIZE - 1);
        &buffer[1..][..len]
    };
    if !will_auto_send_ack(frame) {
        return false;
    }
    let pending = ACK_PENDING_FN.with(|slot| slot.is_some_and(|hook| hook(frame)));
    set_ack_frame_pending(pending);
    // Its start-of-frame delimiter comes before the bit.
    (events | self::events()) & (Event::TxSfdDone | Event::AckTxDone) != 0
}

unsafe extern "C" {
    fn bt_bb_v2_init_cmplx(print_version: u8); // from libbtbb.a

    fn bt_bb_set_zb_tx_on_delay(time: u16); // from libbtbb.a

    fn esp_coex_ieee802154_ack_pti_set(event: ieee802154_coex_event_t); // from ???

    fn esp_coex_ieee802154_txrx_pti_set(event: ieee802154_coex_event_t); // from ???
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Ieee802154State {
    Idle,
    Receive,
    Transmit,
    /// Assesses the channel and transmits if it is clear.
    TxCca,
    TxAck,
    Sleep,
}

#[allow(unused)]
#[derive(Debug, Clone, Copy, PartialEq)]
enum Ieee802154TxRxScene {
    Idle,
    Tx,
    Rx,
    TxAt,
    RxAt,
}

/// A raw payload received on some channel
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawReceived {
    /// Payload
    pub data: [u8; FRAME_SIZE],
    /// Receiver channel
    pub channel: u8,
    /// `esp_hal::time::Instant` microseconds when RX_DONE was handled
    /// (`ieee802154-rx-timestamp`): the end of the frame plus the interrupt
    /// latency.
    #[cfg(feature = "ieee802154-rx-timestamp")]
    pub timestamp_us: u64,
    /// The Frame Pending bit of this frame's automatic ACK is not the one
    /// the hook decided: the ACK had left before the hook ran, or the hook
    /// did not run (`ieee802154-ack-pending`).
    #[cfg(feature = "ieee802154-ack-pending")]
    pub ack_pending_unknown: bool,
}

#[cfg(feature = "ieee802154-rx-timestamp")]
#[inline(always)]
fn rx_timestamp_us() -> u64 {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_micros()
}

/// Decides, in the RX_DONE interrupt, whether a received frame (FCS bytes
/// replaced by RSSI/LQI) triggers the armed transmission (local patch
/// `ieee802154-triggered-tx`). Must be short and must not block.
#[cfg(feature = "ieee802154-triggered-tx")]
pub type TriggerFn = fn(&[u8]) -> bool;

/// What became of an armed transmission (`ieee802154-triggered-tx`).
#[cfg(feature = "ieee802154-triggered-tx")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggeredOutcome {
    /// Started `fired_after_us` after the triggering frame's RX_DONE.
    Sent { fired_after_us: u32 },
    /// The radio was transmitting or sending an ACK until the instant had
    /// passed by [`TRIGGERED_LATE_US`]; nothing was sent.
    Busy { fired_after_us: u32 },
    /// The trigger was handled `handled_after_us` after its RX_DONE, past
    /// the instant (interrupt latency); nothing was sent.
    Late { handled_after_us: u32 },
}

/// How late an armed transmission may still start (`ieee802154-triggered-tx`).
#[cfg(feature = "ieee802154-triggered-tx")]
pub const TRIGGERED_LATE_US: u32 = 300;

#[cfg(feature = "ieee802154-triggered-tx")]
#[derive(Clone, Copy, PartialEq, Eq)]
enum TriggeredPhase {
    Idle,
    /// Waiting for the trigger frame.
    Armed,
    /// Timer0 runs towards the instant (`esp_hal` microseconds).
    Waiting { rx_done_us: u64, target_us: u64 },
}

#[cfg(feature = "ieee802154-triggered-tx")]
struct Triggered {
    phase: TriggeredPhase,
    trigger: Option<TriggerFn>,
    /// From the trigger's RX_DONE time stamp to the TX command, µs.
    delay_us: u32,
    outcome: Option<TriggeredOutcome>,
    /// The triggered frame is on air: its TX_DONE is not reported to the
    /// thread, which may be waiting for a TX_DONE of its own.
    on_air: bool,
    /// When it was started (`esp_hal` microseconds).
    fired_us: u64,
}

#[cfg(feature = "ieee802154-triggered-tx")]
static TRIGGERED: NonReentrantMutex<Triggered> = NonReentrantMutex::new(Triggered {
    phase: TriggeredPhase::Idle,
    trigger: None,
    delay_us: 0,
    outcome: None,
    on_air: false,
    fired_us: 0,
});

/// Length-prefixed frame of the armed transmission; the TX DMA reads it.
#[cfg(feature = "ieee802154-triggered-tx")]
static mut TRIGGERED_BUFFER: [u8; FRAME_SIZE] = [0u8; FRAME_SIZE];

/// Arm a transmission of `frame` (length-prefixed PSDU, FCS included in the
/// length) that the RX_DONE interrupt starts `delay_us` after the end of
/// the first received frame `trigger` accepts. Replaces an armed frame;
/// refused with `Busy` while a triggered transmission is already counting
/// down.
#[cfg(feature = "ieee802154-triggered-tx")]
pub(crate) fn arm_triggered(frame: &[u8], trigger: TriggerFn, delay_us: u32) -> Result<(), super::Error> {
    if frame.len() > FRAME_SIZE {
        return Err(super::Error::Incomplete);
    }
    TRIGGERED.with(|t| {
        if matches!(t.phase, TriggeredPhase::Waiting { .. }) {
            return Err(super::Error::Busy);
        }
        // SAFETY: no triggered TX is counting down or on air (Idle/Armed),
        // so the DMA does not read the buffer; interrupts are masked while
        // `TRIGGERED` is held.
        unsafe {
            let buffer = &mut *core::ptr::addr_of_mut!(TRIGGERED_BUFFER);
            buffer[..frame.len()].copy_from_slice(frame);
        }
        t.trigger = Some(trigger);
        t.delay_us = delay_us;
        t.phase = TriggeredPhase::Armed;
        Ok(())
    })
}

/// Disarm; a countdown in progress is cancelled.
#[cfg(feature = "ieee802154-triggered-tx")]
pub(crate) fn disarm_triggered() {
    TRIGGERED.with(|t| {
        if matches!(t.phase, TriggeredPhase::Waiting { .. }) {
            set_cmd(Command::Timer0Stop);
            disable_events(Event::Timer0Overflow as u16);
            clear_events(Event::Timer0Overflow as u16);
        }
        t.phase = TriggeredPhase::Idle;
    });
}

/// Take the outcome of the last triggered transmission.
#[cfg(feature = "ieee802154-triggered-tx")]
pub(crate) fn take_triggered_outcome() -> Option<TriggeredOutcome> {
    TRIGGERED.with(|t| t.outcome.take())
}

/// A triggered transmission is counting down: thread-level transmissions
/// wait, so the radio is free at the instant.
#[cfg(feature = "ieee802154-triggered-tx")]
#[inline(always)]
fn triggered_waiting() -> bool {
    TRIGGERED.with(|t| matches!(t.phase, TriggeredPhase::Waiting { .. }))
}

#[cfg(not(feature = "ieee802154-triggered-tx"))]
#[inline(always)]
fn triggered_waiting() -> bool {
    false
}

/// RX_DONE: start the countdown when the armed trigger accepts `frame`.
#[cfg(feature = "ieee802154-triggered-tx")]
fn triggered_on_rx(frame: &[u8], rx_done_us: u64) {
    TRIGGERED.with(|t| {
        if t.phase != TriggeredPhase::Armed || !t.trigger.is_some_and(|hook| hook(frame)) {
            return;
        }
        let target_us = rx_done_us + u64::from(t.delay_us);
        let now = rx_timestamp_us();
        if now >= target_us {
            t.outcome = Some(TriggeredOutcome::Late {
                handled_after_us: (now - rx_done_us) as u32,
            });
            t.phase = TriggeredPhase::Idle;
            return;
        }
        IEEE802154::regs()
            .time(0)
            .threshold()
            .write(|w| unsafe { w.timer0_threshold().bits((target_us - now) as u32) });
        clear_events(Event::Timer0Overflow as u16);
        enable_events(Event::Timer0Overflow as u16);
        set_cmd(Command::Timer0Start);
        t.phase = TriggeredPhase::Waiting {
            rx_done_us,
            target_us,
        };
    });
}

/// Timer0 overflow: start the armed frame now, abandoning a reception (GP
/// TempMaster: no CSMA/CA); an own TX or ACK is waited for in short steps
/// until [`TRIGGERED_LATE_US`].
#[cfg(feature = "ieee802154-triggered-tx")]
fn triggered_fire() {
    set_cmd(Command::Timer0Stop);
    disable_events(Event::Timer0Overflow as u16);
    let mut notify = None;
    TRIGGERED.with(|t| {
        let TriggeredPhase::Waiting {
            rx_done_us,
            target_us,
        } = t.phase
        else {
            return;
        };
        let now = rx_timestamp_us();
        let fired_after_us = now.saturating_sub(rx_done_us) as u32;
        STATE.with(|state| match state.state {
            Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck | Ieee802154State::Sleep => {
                if now.saturating_sub(target_us) < u64::from(TRIGGERED_LATE_US) {
                    // Try again shortly.
                    IEEE802154::regs()
                        .time(0)
                        .threshold()
                        .write(|w| unsafe { w.timer0_threshold().bits(25) });
                    enable_events(Event::Timer0Overflow as u16);
                    set_cmd(Command::Timer0Start);
                    return;
                }
                t.outcome = Some(TriggeredOutcome::Busy { fired_after_us });
                t.phase = TriggeredPhase::Idle;
            }
            _ => {
                use super::suspend::Boundary;
                let mut boundary = SleepBoundary(state);
                boundary.stop();
                // A reception that completed during STOP is preserved.
                if boundary.finish_stop() {
                    notify = Some(Ieee802154State::Receive);
                }
                tx_init(core::ptr::addr_of!(TRIGGERED_BUFFER).cast());
                #[cfg(not(feature = "ieee802154-extcoex"))] ieee802154_set_txrx_pti(Ieee802154TxRxScene::Tx); #[cfg(feature = "ieee802154-extcoex")] ieee802154_set_txrx_pti(Ieee802154TxRxScene::TxAt);
                set_cmd(Command::TxStart);
                state.state = Ieee802154State::Transmit;
                #[cfg(not(feature = "ieee802154-extcoex"))] { t.outcome = Some(TriggeredOutcome::Sent { fired_after_us }); } #[cfg(feature = "ieee802154-extcoex")] coex_break::triggered_on_air(fired_after_us);
                t.on_air = true;
                t.fired_us = now;
                t.phase = TriggeredPhase::Idle;
            }
        });
    });
    if let Some(state) = notify {
        notify_state(state);
    }
}

/// TX_DONE of the triggered frame (consumed: the thread is not notified).
#[cfg(feature = "ieee802154-triggered-tx")]
fn triggered_tx_done() -> bool {
    TRIGGERED.with(|t| { #[cfg(feature = "ieee802154-extcoex")] coex_break::triggered_ended(t, true); core::mem::replace(&mut t.on_air, false) })
}

/// The triggered frame is counting down or on air.
#[cfg(feature = "ieee802154-triggered-tx")]
pub(crate) fn triggered_active() -> bool {
    recover_triggered();
    TRIGGERED.with(|t| t.on_air || matches!(t.phase, TriggeredPhase::Waiting { .. }))
}

/// Give up a countdown or a transmission whose interrupt did not come (local
/// patch `ieee802154-triggered-watchdog`). Nothing else would: every other
/// transmission is refused as busy meanwhile. Takes `STATE` itself.
#[cfg(feature = "ieee802154-triggered-tx")]
fn recover_triggered() {
    use super::stall::{Stalled, stalled};
    TRIGGERED.with(|t| {
        let target_us = match t.phase {
            TriggeredPhase::Waiting { target_us, .. } => Some(target_us),
            _ => None,
        };
        let fired_us = t.on_air.then_some(t.fired_us);
        let Some(stall) = stalled(target_us, fired_us, rx_timestamp_us()) else {
            return;
        };
        if events() != 0 {
            // The interrupt is only held back, by a flash erase.
            return;
        }
        match stall {
            Stalled::Countdown => {
                set_cmd(Command::Timer0Stop);
                disable_events(Event::Timer0Overflow as u16);
                t.phase = TriggeredPhase::Idle;
                t.outcome = Some(TriggeredOutcome::Busy {
                    fired_after_us: t.delay_us,
                });
            }
            Stalled::OnAir => {
                #[cfg(feature = "ieee802154-extcoex")]
                coex_break::triggered_ended(t, false);
                #[cfg(not(feature = "ieee802154-extcoex"))]
                if let Some(TriggeredOutcome::Sent { fired_after_us }) = t.outcome {
                    t.outcome = Some(TriggeredOutcome::Busy { fired_after_us });
                }
                t.on_air = false;
                STATE.with(|state| {
                    if state.state == Ieee802154State::Transmit {
                        set_cmd(Command::Stop);
                        clear_events(Event::TxDone | Event::TxAbort | Event::TxSfdDone);
                        abort_tx();
                        next_operation_inner(state);
                    }
                });
            }
        }
        #[cfg(feature = "ieee802154-tx-ack-watchdog")]
        tx_ack_watchdog::count();
    });
}

#[cfg(not(feature = "ieee802154-triggered-tx"))]
#[inline(always)]
fn recover_triggered() {}

pub(crate) fn esp_ieee802154_enable<'d>(
    radio: &mut IEEE802154<'d>,
) -> (PhyClockGuard<'d>, PhyInitGuard<'d>) {
    init_radio_clocks();
    let phy_clock_guard = esp_phy::enable_phy_clock();
    enable_ieee802154(true);

    let phy_init_guard = esp_phy::enable_phy();

    esp_btbb_enable();
    ieee802154_mac_init(radio);
    STATE.with(|state| {
        state.state = Ieee802154State::Idle;
        state.rx_queue.keep_first(0);
        state.ack = AckSlot::Idle;
    });

    info!("date={:x}", mac_date());
    (phy_clock_guard, phy_init_guard)
}

fn esp_btbb_enable() {
    unsafe { bt_bb_v2_init_cmplx(PHY_ENABLE_VERSION_PRINT) };
}

fn ieee802154_mac_init(radio: &IEEE802154<'_>) {
    // esp-radio 0.18/1.0 port: C5 and S31 share the C6 coexistence PTI
    // table fix-up (upstream 1.0: every chip with Wi-Fi).
    #[cfg(any(esp32c6, esp32c5, esp32s31))]
    unsafe {
        unsafe extern "C" {
            static mut coex_pti_tab_ptr: u32;
            static coex_pti_tab: u8;
        }

        // Manually set `coex_pti_tab_ptr` pointing to `coex_pti_tab`
        core::ptr::addr_of_mut!(coex_pti_tab_ptr).write_volatile(&coex_pti_tab as *const _ as u32);
    }

    ieee802154_pib_init();

    enable_events(Event::mask());
    disable_events(Event::Timer0Overflow | Event::Timer1Overflow);

    enable_tx_abort_events(
        TxAbortReason::RxAckTimeout
            | TxAbortReason::TxCoexBreak
            | TxAbortReason::TxSecurityError
            | TxAbortReason::CcaFailed
            | TxAbortReason::CcaBusy
            | TxAbortReason::TxStop,
    );
    enable_rx_abort_events(
        RxAbortReason::TxAckTimeout
            | RxAbortReason::TxAckCoexBreak
            | RxAbortReason::RxStop
            // Local patch `ieee802154-tx-ack-abort`: every way an automatic
            // ACK can end without AckTxDone must reach the handler.
            | RxAbortReason::TxAckStop,
    );

    #[cfg(not(feature = "ieee802154-extcoex"))] unsafe { esp_coex_ieee802154_ack_pti_set(ieee802154_coex_event_t_IEEE802154_MIDDLE) }; #[cfg(feature = "ieee802154-extcoex")] extcoex::apply_ack_pti();
    ieee802154_set_txrx_pti(Ieee802154TxRxScene::Idle);

    unsafe {
        bt_bb_set_zb_tx_on_delay(50); // set tx on delay for libbtbb.a
    }
    set_rx_on_delay(50);

    // memset(s_rx_frame, 0, sizeof(s_rx_frame));
    // s_ieee802154_state = IEEE802154_STATE_IDLE;

    // esp-radio 0.18/1.0 port: the peripheral binds and enables ZB_MAC.
    radio.bind_mac_interrupt(zb_mac_handler);
}

#[cfg(not(feature = "ieee802154-extcoex"))] fn ieee802154_set_txrx_pti(txrx_scene: Ieee802154TxRxScene) {
    match txrx_scene {
        Ieee802154TxRxScene::Idle => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_IDLE) };
        }
        Ieee802154TxRxScene::Tx | Ieee802154TxRxScene::Rx => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_LOW) };
        }
        Ieee802154TxRxScene::TxAt | Ieee802154TxRxScene::RxAt => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_MIDDLE) };
        }
    }
}

pub fn tx_init(frame: *const u8) {
    let tx_frame = frame;
    stop_current_operation();
    ieee802154_pib_update();
    ieee802154_sec_update();

    set_tx_addr(tx_frame);

    if true
    // ieee802154_frame_is_ack_required(frame)
    {
        // set rx pointer for ack frame
        set_next_rx_buffer(); #[cfg(feature = "ieee802154-extcoex")] extcoex::tx_stage();
    }
}

pub(crate) fn set_queue_size(rx_queue_size: usize) {
    STATE.with(|state| {
        state.rx_queue.set_limit(rx_queue_size);
    });
}

pub fn ieee802154_transmit(frame: *const u8, cca: bool) -> Result<(), super::Error> {
    transmit_keeping(frame, cca, usize::MAX, None)
}

/// Length of the clear channel assessment before a transmission, in symbols
/// (128 µs; IEEE 802.15.4 `phyCCADuration`, ESP-IDF `CCA_DETECTION_TIME`).
const CCA_DURATION_SYMBOLS: u32 = 8;

const _: () = assert!(
    CcaRefusal::BUSY == TxAbortReason::CcaBusy as u8
        && CcaRefusal::FAILED == TxAbortReason::CcaFailed as u8
);

/// [`ieee802154_transmit`] that first drops the received frames behind the
/// first `keep_queued`, and with `ack_sequence` waits for that Imm-Ack
/// ([`take_ack`]) (local patches, see LOCAL-PATCHES.md).
#[inline(always)]
pub(crate) fn transmit_keeping(
    frame: *const u8,
    cca: bool,
    keep_queued: usize,
    ack_sequence: Option<u8>,
) -> Result<(), super::Error> {
    transmit_inner(frame, cca, keep_queued, ack_sequence, false)
}

/// Transmit at once, abandoning a frame being received (local patch,
/// `ieee802154-rx-timestamp`): a Green Power TempMaster starts its frame at
/// an instant, without CSMA/CA (GP 1.1 A.1.5.2.2), as ESP-IDF's
/// `ieee802154_transmit` does (`stop_current_operation`). An application
/// TX, a hardware ACK and unprocessed interrupt work still refuse with
/// `Busy`; a reception that completes during the STOP is preserved (and
/// refuses with `Busy`) as in [`transmit_keeping`].
#[cfg(feature = "ieee802154-rx-timestamp")]
#[inline(always)]
pub(crate) fn transmit_preempting_rx(frame: *const u8) -> Result<(), super::Error> {
    transmit_inner(frame, false, usize::MAX, None, true)
}

#[inline(always)]
fn transmit_inner(
    frame: *const u8,
    cca: bool,
    keep_queued: usize,
    ack_sequence: Option<u8>,
    preempt_rx: bool,
) -> Result<(), super::Error> {
    use super::suspend::Boundary;
    recover_triggered();
    STATE.with(|state| {
        #[cfg(feature = "ieee802154-tx-ack-watchdog")] tx_ack_watchdog::recover(state); match state.state {
            Ieee802154State::Sleep => return Err(super::Error::Sleeping),
            Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck => return Err(super::Error::Busy),
            _ if events() != 0
                || (!preempt_rx && receive_in_progress())
                || rx_queue_blocks_tx(state)
                || triggered_waiting() =>
            {
                return Err(super::Error::Busy);
            }
            _ => {}
        }
        state.rx_queue.keep_first(keep_queued);
        let mut boundary = SleepBoundary(state);
        boundary.stop();
        if boundary.finish_stop() {
            boundary.resume_receive();
            return Err(super::Error::Busy);
        }
        // The receiver is off: an ACK heard from here on follows this frame.
        state.ack.begin(ack_sequence);
        state.cca_refusal = None;
        tx_init(frame);

        #[cfg(not(feature = "ieee802154-extcoex"))] ieee802154_set_txrx_pti(Ieee802154TxRxScene::Tx); #[cfg(feature = "ieee802154-extcoex")] ieee802154_set_txrx_pti(if preempt_rx { Ieee802154TxRxScene::TxAt } else { Ieee802154TxRxScene::Tx });

        if cca {
            // The radio measures, then sends or ends in TX_ABORT
            // (`cca_refused`) by itself. An energy detection left its own
            // settings in the registers.
            set_ed_duration(CCA_DURATION_SYMBOLS);
            set_ed_sample_mode(EdSampleMode::Avg);
            set_cmd(Command::CcaTxStart);
            state.state = Ieee802154State::TxCca;
        } else {
            set_cmd(Command::TxStart);
            state.state = Ieee802154State::Transmit;
        }
        Ok(())
    })
}

pub fn ieee802154_receive() -> i32 {
    STATE.with(|state| {
        if matches!(
            state.state,
            Ieee802154State::Receive
                | Ieee802154State::TxAck
                | Ieee802154State::Transmit
                | Ieee802154State::TxCca
                | Ieee802154State::Sleep
        ) {
            return;
        }
        rx_init();
        enable_rx();

        state.state = Ieee802154State::Receive;
    });

    0 // ESP-OK
}

/// Write the software PIB to the radio registers now (local patch, see
/// LOCAL-PATCHES.md, "Apply a changed configuration at once").
///
/// `ieee802154_receive()` returns early while the driver is already in
/// `Receive`, so after `set_config()` the address filter, PAN ID and
/// channel registers would only be written by the next `tx_init()`. ESP-IDF
/// v5.5.1 instead marks the PIB pending and re-runs `rx_init()` from
/// `ieee802154_receive()`. This is that re-initialisation with the TX/ACK
/// veto of the transmit path: an application TX, an automatic ACK, an
/// inbound frame or unprocessed interrupt work refuses with `Busy` and
/// leaves the hardware untouched. In `Receive` the radio is stopped first;
/// a frame that completed during the stop is preserved (`finish_stop`)
/// and the receiver is restarted with the new registers. `Sleep` is left
/// to `resume()`, which writes the PIB itself.
pub(crate) fn apply_pib() -> Result<(), super::Error> {
    use super::suspend::Boundary as _;

    STATE.with(|state| {
        match state.state {
            Ieee802154State::Sleep => return Ok(()),
            Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck => return Err(super::Error::Busy),
            // A triggered frame goes out with the configuration of its trigger.
            _ if events() != 0 || receive_in_progress() || triggered_waiting() => {
                return Err(super::Error::Busy);
            }
            _ => {}
        }
        if state.state == Ieee802154State::Receive {
            let mut boundary = SleepBoundary(state);
            boundary.stop();
            boundary.finish_stop();
            ieee802154_pib_update();
            boundary.resume_receive();
        } else {
            ieee802154_pib_update();
        }
        Ok(())
    })
}

fn receive_in_progress() -> bool {
    // ESP-IDF 5.5.1 ieee802154_ll_is_current_rx_frame.
    IEEE802154::regs().rx_status().read().rx_state().bits() > 1
}

/// Whether a full receive queue refuses transmission. Upstream esp-radio
/// refuses; ESP-IDF does not (a full RX path only drops further frames).
/// A router that is relaying a broadcast storm must still transmit, so the
/// local `ieee802154-tx-when-rx-full` patch removes the check.
#[inline(always)]
fn rx_queue_blocks_tx(state: &IeeeState) -> bool {
    !cfg!(feature = "ieee802154-tx-when-rx-full") && state.rx_queue.is_full()
}

pub(crate) fn can_transmit() -> Result<(), super::Error> {
    recover_triggered();
    STATE.with(|state| { #[cfg(feature = "ieee802154-tx-ack-watchdog")] tx_ack_watchdog::recover(state); match state.state {
        Ieee802154State::Sleep => Err(super::Error::Sleeping),
        Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck => Err(super::Error::Busy),
        _ if events() != 0 || receive_in_progress() => Err(super::Error::Busy),
        #[cfg(feature = "ieee802154-triggered-tx")]
        _ if triggered_waiting() => Err(super::Error::Busy),
        _ => Ok(()),
    }})
}

struct SleepBoundary<'a>(&'a mut IeeeState);

impl super::suspend::Boundary for SleepBoundary<'_> {
    fn busy(&self) -> bool {
        matches!(
            self.0.state,
            Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck
        ) || receive_in_progress()
    }

    fn queued(&self) -> bool {
        self.0.rx_queue.len() != 0
    }

    fn events_pending(&self) -> bool {
        events() != 0
    }

    fn stop(&mut self) {
        // ESP-IDF stop_rx: STOP first, then inspect completed RX.
        set_cmd(Command::Stop);
    }

    fn finish_stop(&mut self) -> bool {
        let stopped_events = events();
        let received = stopped_events & Event::RxDone != 0;
        if received {
            core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::Acquire);
            // STOP cut its automatic ACK off, if it asked for one.
            let _ = self.0.rx_queue.push(RawReceived {
                data: unsafe { RX_BUFFER },
                channel: freq_to_channel(freq()),
                #[cfg(feature = "ieee802154-rx-timestamp")]
                timestamp_us: rx_timestamp_us(),
                #[cfg(feature = "ieee802154-ack-pending")]
                ack_pending_unknown: true,
            });
            warn!("Radio quiesce veto: RX completed during STOP; automatic ACK may need retry");
        }
        clear_events(stopped_events);
        abort_rx();
        received
    }

    fn resume_receive(&mut self) {
        self.0.state = Ieee802154State::Receive;
        enable_rx();
    }

    fn suspend(&mut self) {
        disable_events(Event::mask());
        ieee802154_set_txrx_pti(Ieee802154TxRxScene::Idle);
        self.0.state = Ieee802154State::Sleep;
    }
}

pub(crate) fn try_suspend(discard_queued: bool) -> Result<(), super::SuspendError> {
    #[cfg(feature = "ieee802154-triggered-tx")]
    if triggered_waiting() {
        return Err(super::SuspendError::Busy);
    }
    STATE.with(|state| {
        if discard_queued {
            state.rx_queue.keep_first(0);
        }
        super::suspend::try_suspend(&mut SleepBoundary(state))
    })
}

pub(crate) fn resume() {
    STATE.with(|state| {
        if state.state == Ieee802154State::Sleep {
            ieee802154_pib_update();
            clear_events(events());
            enable_events(Event::mask());
            disable_events(Event::Timer0Overflow | Event::Timer1Overflow);
            state.state = Ieee802154State::Receive;
            enable_rx();
        }
    });
}

pub(crate) fn cancel_transmit() {
    STATE.with(|state| {
        if matches!(
            state.state,
            Ieee802154State::Transmit | Ieee802154State::TxCca
        ) {
            set_cmd(Command::Stop);
            clear_events(Event::TxDone | Event::TxAbort | Event::TxSfdDone);
            abort_tx();
            state.state = Ieee802154State::Receive;
            enable_rx();
        }
    });
    // A cancelled frame produces no TX_DONE.
    #[cfg(feature = "ieee802154-triggered-tx")]
    TRIGGERED.with(|t| { #[cfg(feature = "ieee802154-extcoex")] coex_break::triggered_ended(t, false); t.on_air = false });
}

pub(crate) fn shutdown() {
    STATE.with(|state| {
        set_cmd(Command::Stop);
        disable_events(Event::mask());
        clear_events(events());
        state.state = Ieee802154State::Sleep;
        state.rx_queue.keep_first(0);
    });
}

pub fn ieee802154_poll() -> Option<RawReceived> {
    STATE.with(|state| state.rx_queue.pop())
}

/// The Frame Pending bit of the Imm-Ack the last transmission waited for,
/// once ([`transmit_keeping`]).
pub(crate) fn take_ack() -> Option<bool> {
    STATE.with(|state| state.ack.take())
}

/// Why the clear channel assessment refused the last transmission, once.
pub(crate) fn take_cca_refusal() -> Option<CcaRefusal> {
    STATE.with(|state| state.cca_refusal.take())
}

/// Received frames queued now.
pub(crate) fn queued() -> usize {
    STATE.with(|state| state.rx_queue.len())
}

/// Received frames a full queue dropped since boot.
pub(crate) fn rx_dropped() -> u32 {
    STATE.with(|state| state.rx_queue.dropped())
}

fn rx_init() {
    stop_current_operation();
    ieee802154_pib_update();
}

fn enable_rx() {
    #[cfg(feature = "ieee802154-extcoex")] extcoex::rx_stage(); set_next_rx_buffer();
    ieee802154_set_txrx_pti(Ieee802154TxRxScene::Rx);

    set_cmd(Command::RxStart);

    // ieee802154_state = IEEE802154_STATE_RX;
}

fn stop_current_operation() {
    let events = events();
    set_cmd(Command::Stop);
    clear_events(events);
}

fn set_next_rx_buffer() {
    set_rx_addr(core::ptr::addr_of_mut!(RX_BUFFER).cast());
}

pub fn set_promiscuous(enable: bool) {
    ieee802154_pib_set_promiscuous(enable);
}

pub fn set_auto_ack_tx(enable: bool) {
    ieee802154_pib_set_auto_ack_tx(enable);
}

pub fn set_auto_ack_rx(enable: bool) {
    ieee802154_pib_set_auto_ack_rx(enable);
}

pub fn set_enhance_ack_tx(enable: bool) {
    ieee802154_pib_set_enhance_ack_tx(enable);
}

pub fn set_coordinator(enable: bool) {
    ieee802154_pib_set_coordinator(enable);
}

pub fn set_rx_when_idle(enable: bool) {
    ieee802154_pib_set_rx_when_idle(enable);
}

pub fn set_tx_power(power: i8) {
    ieee802154_pib_set_tx_power(power);
}

pub fn set_channel(channel: u8) {
    ieee802154_pib_set_channel(channel);
}

#[allow(unused)]
pub fn set_pending_mode(mode: PendingMode) {
    ieee802154_pib_set_pending_mode(mode);
}

#[allow(unused)]
pub fn set_multipan_enable(mask: u8) {
    set_multipan_enable_mask(mask);
}

pub fn set_short_address(index: u8, address: u16) {
    ieee802154_pib_set_short_address(index, address);
}

pub fn set_extended_address(index: u8, address: [u8; IEEE802154_FRAME_EXT_ADDR_SIZE]) {
    ieee802154_pib_set_extended_address(index, address);
}

pub fn set_cca_theshold(cca_threshold: i8) {
    ieee802154_pib_set_cca_theshold(cca_threshold);
}

pub fn set_cca_mode(mode: CcaMode) {
    ieee802154_pib_set_cca_mode(mode);
}

pub fn set_panid(index: u8, id: u16) {
    ieee802154_pib_set_panid(index, id);
}

#[inline(always)]
fn ieee802154_sec_update() {
    let is_security = false;
    set_transmit_security(is_security);
    // ieee802154_sec_clr_transmit_security();
}

fn next_operation_inner(state: &mut IeeeState) -> Ieee802154State {
    let prev_state = state.state;
    state.state = if ieee802154_pib_get_rx_when_idle() {
        enable_rx();
        Ieee802154State::Receive
    } else {
        Ieee802154State::Idle
    };

    prev_state
}

fn notify_state(state: Ieee802154State) {
    match state {
        Ieee802154State::Receive => super::rx_available(),
        Ieee802154State::Transmit | Ieee802154State::TxCca => super::tx_done(),
        Ieee802154State::TxAck => super::rx_available(),
        _ => (),
    }
}

fn next_operation() {
    let previous_operation = STATE.with(next_operation_inner);

    notify_state(previous_operation)
}

// FIXME: we shouldn't need this - we need to re-align the original driver with our port
pub(crate) fn ensure_receive_enabled() {
    // shouldn't be necessary but avoids a problem with rx stopping
    // unexpectedly when used together with BLE
    //
    // Local patch `ieee802154-tx-ack-abort`: never restart while an event is
    // pending or a frame is on the air. A pending RX_DONE means the hardware
    // is in its automatic-ACK turnaround; RxStart then aborts the ACK, and
    // an inbound frame would be cut off.
    recover_triggered();
    STATE.with(|state| {
        #[cfg(feature = "ieee802154-tx-ack-watchdog")] tx_ack_watchdog::recover(state); if state.state == Ieee802154State::Receive && events() == 0 && !receive_in_progress() {
            set_cmd(Command::RxStart);
        }
    });
}

/// Local patch `ieee802154-tx-ack-abort`: an automatic ACK that ends in a
/// receive abort (timeout, coexistence break or stop) produces no AckTxDone.
/// Leave `TxAck` as ESP-IDF 5.5.1 `isr_handle_rx_abort` does; otherwise the
/// state stays `TxAck`, every transmission is refused as busy and the
/// receiver is never restarted.
fn tx_ack_aborted(reason: u8) {
    if reason == RxAbortReason::TxAckTimeout as u8
        || reason == RxAbortReason::TxAckStop as u8
        || reason == RxAbortReason::TxAckCoexBreak as u8
    { #[cfg(feature = "ieee802154-extcoex")] coex_break::ack_tx_aborted(reason);
        let previous = STATE.with(|state| {
            if state.state == Ieee802154State::TxAck {
                next_operation_inner(state)
            } else {
                Ieee802154State::Idle
            }
        });
        notify_state(previous);
    }
}

/// TX_ABORT with the `tx_abort_status` `reason`, read before `abort_tx`
/// cleared it (local patch `ieee802154-cca`). When the clear channel
/// assessment refused the transmission it ends here, as in ESP-IDF v5.5.1
/// `isr_handle_tx_abort`.
fn cca_refused(reason: u8) {
    let Some(refusal) = CcaRefusal::from_abort(reason) else {
        return;
    };
    let previous = STATE.with(|state| {
        // A transmission without CCA (a timed Green Power reply) is not meant.
        if state.state != Ieee802154State::TxCca {
            return Ieee802154State::Idle;
        }
        state.cca_refusal = Some(refusal);
        end_refused_transmission(state)
    });
    notify_state(previous);
}

/// A transmission the radio refused is over: receive again. Returns the state
/// to notify.
fn end_refused_transmission(state: &mut IeeeState) -> Ieee802154State {
    // As `cancel_transmit`: stop whatever is left of the TX command before
    // the receiver restarts.
    set_cmd(Command::Stop);
    // No ACK can answer it.
    state.ack.begin(None);
    next_operation_inner(state)
}

#[handler(priority = Priority::Priority1)]
fn zb_mac_handler() {
    trace!("ZB_MAC interrupt");

    let events = events();
    clear_events(events);

    trace!("events = {:032b}", events);

    if events & Event::RxSfdDone != 0 {
        // IEEE802154_STATE_TX && IEEE802154_STATE_TX_CCA && IEEE802154_STATE_TX_ENH_ACK
        // for isr processing delay
        trace!("rx sfd done");
    }

    if events & Event::TxSfdDone != 0 {
        // IEEE802154_STATE_RX for isr processing delay, only 821
        // IEEE802154_STATE_TX_ACK for workaround jira ZB-81.
        trace!("tx sfd done");
    }

    if events & Event::TxDone != 0 {
        trace!("tx done");
        #[cfg(feature = "ieee802154-triggered-tx")]
        if triggered_tx_done() {
            STATE.with(next_operation_inner);
        } else {
            next_operation();
        }
        #[cfg(not(feature = "ieee802154-triggered-tx"))]
        next_operation();
    }

    let rx_abort = (events & Event::RxAbort != 0).then(rx_abort_reason);
    if rx_abort.is_some() {
        trace!("RxAbort");
        abort_rx();
    }

    #[cfg(feature = "ieee802154-triggered-tx")]
    if events & Event::Timer0Overflow != 0 {
        triggered_fire();
    }

    if events & Event::RxDone != 0 {
        trace!("rx done");
        #[cfg(feature = "ieee802154-rx-timestamp")]
        let timestamp_us = rx_timestamp_us();
        // First, before the queue push: the ACK leaves 192 µs after RX_DONE.
        #[cfg(feature = "ieee802154-ack-pending")]
        let ack_pending_unknown = config_ack_pending_bit(events);
        unsafe {
            trace!(
                "Received raw {:?}",
                crate::fmt::Bytes(&*core::ptr::addr_of!(RX_BUFFER))
            );
            let mut state_for_notify = Ieee802154State::Idle;
            STATE.with(|state| {
                let frm = if RX_BUFFER[0] >= FRAME_SIZE as u8 {
                    warn!("RX_BUFFER[0] {} is larger than frame size", RX_BUFFER[0]);
                    &RX_BUFFER[1..][..FRAME_SIZE - 1]
                } else {
                    &RX_BUFFER[1..][..RX_BUFFER[0] as usize]
                };
                if !state.ack.offer(frm)
                    && !state.rx_queue.push(RawReceived {
                        data: RX_BUFFER,
                        channel: freq_to_channel(freq()),
                        #[cfg(feature = "ieee802154-rx-timestamp")]
                        timestamp_us,
                        #[cfg(feature = "ieee802154-ack-pending")]
                        ack_pending_unknown,
                    })
                {
                    warn!("Receive queue full");
                }
                if will_auto_send_ack(frm) {
                    state.state = Ieee802154State::TxAck; #[cfg(feature = "ieee802154-extcoex")] extcoex::tx_stage(); #[cfg(feature = "ieee802154-tx-ack-watchdog")] tx_ack_watchdog::armed();
                } else if should_send_enhanced_ack(frm) {
                    // TODO
                } else {
                    state_for_notify = next_operation_inner(state)
                    // esp_ieee802154_coex_pti_set(IEEE802154_IDLE_RX);
                }
            });

            // After the frame is queued and the receiver restarted; a
            // triggering frame is broadcast, never auto-acknowledged.
            #[cfg(feature = "ieee802154-triggered-tx")]
            {
                let buffer = &*core::ptr::addr_of!(RX_BUFFER);
                let len = usize::from(buffer[0]).min(FRAME_SIZE - 1);
                triggered_on_rx(&buffer[1..][..len], timestamp_us);
            }

            notify_state(state_for_notify)
        }
    }

    if events & Event::AckRxDone != 0 {
        trace!("EventAckRxDone"); // ED_DONE is handled after this block (`ieee802154-energy-detect`).
    }

    if events & Event::AckTxDone != 0 {
        trace!("EventAckTxDone"); #[cfg(feature = "ieee802154-extcoex")] extcoex::rx_stage();
        next_operation();
    }

    // After RxDone, as in ESP-IDF v5.5.1 (`isr_handle_tx_ack_phase_rx_abort`):
    // the ACK may be the one RxDone has just begun to wait for.
    if let Some(reason) = rx_abort {
        tx_ack_aborted(reason);
    }

    if events & Event::TxAbort != 0 {
        trace!("TxAbort");
        let reason = tx_abort_reason();
        abort_tx();
        cca_refused(reason);
        #[cfg(feature = "ieee802154-extcoex")]
        coex_break::tx_aborted(reason);
    } #[cfg(feature = "ieee802154-energy-detect")] energy_detect::on_interrupt(events);
}

fn freq_to_channel(freq: u8) -> u8 {
    (freq - 3) / 5 + 11
}

fn will_auto_send_ack(frame: &[u8]) -> bool {
    frame_is_ack_required(frame) && frame_get_version(frame) <= FRAME_VERSION_1 && tx_auto_ack()
}

fn should_send_enhanced_ack(frame: &[u8]) -> bool {
    frame_is_ack_required(frame) && frame_get_version(frame) <= FRAME_VERSION_2 && tx_enhance_ack()
}

/// Energy detection (local patch `ieee802154-energy-detect`, declared last).
///
/// Ordering reference: ESP-IDF **v5.5.1** `esp_ieee802154_dev.c`
/// (`ieee802154_energy_detect`: stop the current operation, update the PIB,
/// `start_ed`; `isr_handle_ed_done` reads `ieee802154_ll_get_ed_rss`, then
/// `next_operation`). The caller owns the driver exclusively while a
/// measurement runs, so no transmission can start in the meantime.
#[cfg(feature = "ieee802154-energy-detect")]
pub(crate) mod energy_detect {
    use core::sync::atomic::{AtomicI8, AtomicU8, Ordering};

    use super::*;

    const IDLE: u8 = 0;
    const RUNNING: u8 = 1;
    const DONE: u8 = 2;

    static ED_STATE: AtomicU8 = AtomicU8::new(IDLE);
    static ED_RSS: AtomicI8 = AtomicI8::new(i8::MIN);

    /// Start one measurement of `duration_symbols` × 16 µs on the current
    /// channel. Refused while a transmission, ACK or reception is active.
    pub(crate) fn start(duration_symbols: u32) -> Result<(), crate::ieee802154::Error> {
        STATE.with(|state| match state.state {
            Ieee802154State::Sleep => Err(crate::ieee802154::Error::Sleeping),
            Ieee802154State::Transmit | Ieee802154State::TxCca | Ieee802154State::TxAck => {
                Err(crate::ieee802154::Error::Busy)
            }
            _ if events() != 0 || receive_in_progress() || triggered_waiting() => {
                Err(crate::ieee802154::Error::Busy)
            }
            _ => {
                stop_current_operation();
                ieee802154_pib_update();
                ED_STATE.store(RUNNING, Ordering::Release);
                set_ed_duration(duration_symbols);
                set_ed_sample_mode(EdSampleMode::Max);
                enable_events(Event::EdDone as u16);
                set_cmd(Command::EdStart);
                Ok(())
            }
        })
    }

    /// ZB_MAC interrupt part: latch the result and restart the receiver.
    pub(crate) fn on_interrupt(events: u16) {
        if events & Event::EdDone != 0 && ED_STATE.load(Ordering::Acquire) == RUNNING {
            ED_RSS.store(ed_rss(), Ordering::Relaxed);
            ED_STATE.store(DONE, Ordering::Release);
            STATE.with(next_operation_inner);
        }
    }

    /// The finished measurement in dBm, once.
    pub(crate) fn take() -> Option<i8> {
        ED_STATE
            .compare_exchange(DONE, IDLE, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| ED_RSS.load(Ordering::Relaxed))
    }

    /// Abandon a measurement that did not complete and resume reception.
    pub(crate) fn cancel() {
        if ED_STATE.swap(IDLE, Ordering::AcqRel) == RUNNING {
            STATE.with(|state| {
                stop_current_operation();
                next_operation_inner(state);
            });
        }
    }
}

/// Scene priority with configurable PTIs (local patch `ieee802154-extcoex`;
/// replaces the fixed-PTI function above, which is compiled out).
#[cfg(feature = "ieee802154-extcoex")]
fn ieee802154_set_txrx_pti(txrx_scene: Ieee802154TxRxScene) {
    let pti = extcoex::coex_pti();
    let priority = match txrx_scene {
        Ieee802154TxRxScene::Idle => pti.idle,
        Ieee802154TxRxScene::Tx => pti.tx,
        Ieee802154TxRxScene::Rx => pti.rx,
        Ieee802154TxRxScene::TxAt | Ieee802154TxRxScene::RxAt => pti.timed,
    };
    unsafe { esp_coex_ieee802154_txrx_pti_set(priority.event()) };
}

/// External (PTA) coexistence support of the 802.15.4 driver (local patch
/// `ieee802154-extcoex`, declared last so earlier line numbers are kept).
///
/// ESP-IDF **v5.5.1** reference: `components/ieee802154/driver/
/// esp_ieee802154_dev.c` (`extcoex_tx_stage_start`/`extcoex_rx_stage_start`
/// call sites, `CONFIG_ESP_COEX_EXTERNAL_COEXIST_ENABLE`) and
/// `esp_ieee802154_util.c` (`s_coex_config`, `ieee802154_set_txrx_pti`).
/// The functions are in the ESP32-H2/C6 `libcoexist.a` that `esp-wifi-sys`
/// already links (the H2 archive is byte-identical to ESP-IDF v5.5.1's).
/// Enabling the external arbiter itself (GPIO matrix, `esp_coex_external_*`)
/// is the application's job; this module only gives the radio the same
/// per-operation hooks and priorities as the ESP-IDF driver.
#[cfg(feature = "ieee802154-extcoex")]
pub(crate) mod extcoex {
    use core::sync::atomic::{AtomicU32, Ordering};

    // esp-radio 0.18/1.0 port: the coexistence bindings come from `crate::sys`.
    use crate::sys::include::{
        ieee802154_coex_event_t, ieee802154_coex_event_t_IEEE802154_HIGH,
        ieee802154_coex_event_t_IEEE802154_IDLE, ieee802154_coex_event_t_IEEE802154_LOW,
        ieee802154_coex_event_t_IEEE802154_MIDDLE,
    };

    unsafe extern "C" {
        // libcoexist.a (coexist_api.o): PTI offset 0 / 0xF of the external
        // arbiter for the coming TX / RX stage.
        fn esp_coex_ieee802154_extcoex_tx_stage();
        fn esp_coex_ieee802154_extcoex_rx_stage();
    }

    /// Coexistence priority of a radio operation
    /// (`ieee802154_coex_event_t`). The blob maps it through `coex_pti_tab`
    /// to the PTI the 802.15.4 MAC presents to the arbiter.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum CoexPriority {
        High,
        Middle,
        Low,
        Idle,
    }

    impl CoexPriority {
        pub(crate) const fn event(self) -> ieee802154_coex_event_t {
            match self {
                Self::High => ieee802154_coex_event_t_IEEE802154_HIGH,
                Self::Middle => ieee802154_coex_event_t_IEEE802154_MIDDLE,
                Self::Low => ieee802154_coex_event_t_IEEE802154_LOW,
                Self::Idle => ieee802154_coex_event_t_IEEE802154_IDLE,
            }
        }

        const fn bits(self) -> u32 {
            match self {
                Self::High => 0,
                Self::Middle => 1,
                Self::Low => 2,
                Self::Idle => 3,
            }
        }

        const fn from_bits(bits: u32) -> Self {
            match bits & 3 {
                0 => Self::High,
                1 => Self::Middle,
                2 => Self::Low,
                _ => Self::Idle,
            }
        }
    }

    /// Priorities per radio scene. `timed` covers transmissions started at
    /// an instant (`transmit_raw_preempting_rx` and the triggered reply,
    /// ESP-IDF's `TX_AT` scene); `ack` is the hardware automatic ACK.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct CoexPti {
        pub idle: CoexPriority,
        pub rx: CoexPriority,
        pub tx: CoexPriority,
        pub timed: CoexPriority,
        pub ack: CoexPriority,
    }

    impl CoexPti {
        /// ESP-IDF v5.5.1 defaults (`s_coex_config` and the MAC-init ACK
        /// PTI); also what the driver uses without this feature, except
        /// that timed transmissions there use the `tx` priority.
        pub const DEFAULT: Self = Self {
            idle: CoexPriority::Idle,
            rx: CoexPriority::Low,
            tx: CoexPriority::Low,
            timed: CoexPriority::Middle,
            ack: CoexPriority::Middle,
        };

        const fn pack(self) -> u32 {
            self.idle.bits()
                | self.rx.bits() << 2
                | self.tx.bits() << 4
                | self.timed.bits() << 6
                | self.ack.bits() << 8
        }

        const fn unpack(bits: u32) -> Self {
            Self {
                idle: CoexPriority::from_bits(bits),
                rx: CoexPriority::from_bits(bits >> 2),
                tx: CoexPriority::from_bits(bits >> 4),
                timed: CoexPriority::from_bits(bits >> 6),
                ack: CoexPriority::from_bits(bits >> 8),
            }
        }
    }

    static PTI: AtomicU32 = AtomicU32::new(CoexPti::DEFAULT.pack());

    /// The configured priorities.
    pub fn coex_pti() -> CoexPti {
        CoexPti::unpack(PTI.load(Ordering::Relaxed))
    }

    /// Set the priorities. The ACK PTI is written at once; the scene PTIs
    /// take effect at the next scene change (every TX start and receiver
    /// restart). Must not be called from the ZB_MAC interrupt.
    pub fn set_coex_pti(pti: CoexPti) {
        PTI.store(pti.pack(), Ordering::Relaxed);
        // The ACK and TX/RX PTIs share one register; the interrupt rewrites
        // the TX/RX field, so the read-modify-write runs with it masked.
        super::STATE.with(|_| apply_ack_pti());
    }

    pub(crate) fn apply_ack_pti() {
        unsafe { super::esp_coex_ieee802154_ack_pti_set(coex_pti().ack.event()) };
    }

    #[inline(always)]
    pub(crate) fn tx_stage() {
        unsafe { esp_coex_ieee802154_extcoex_tx_stage() };
    }

    #[inline(always)]
    pub(crate) fn rx_stage() {
        unsafe { esp_coex_ieee802154_extcoex_rx_stage() };
    }
}

/// Local patch `ieee802154-debug-state` (declared last): the driver state a
/// stalled radio is diagnosed from: `(state, pending events, hardware
/// rx_state, queued frames)`; state 0 idle, 1 receive, 2 transmit, 3 TX
/// ACK, 4 sleep.
pub(crate) fn debug_state() -> (u8, u16, u8, u8) {
    let pending = events();
    let rx_state = IEEE802154::regs().rx_status().read().rx_state().bits() as u8;
    STATE.with(|state| {
        let code = match state.state {
            Ieee802154State::Idle => 0,
            Ieee802154State::Receive => 1,
            Ieee802154State::Transmit | Ieee802154State::TxCca => 2,
            Ieee802154State::TxAck => 3,
            Ieee802154State::Sleep => 4,
        };
        (code, pending, rx_state, state.rx_queue.len() as u8)
    })
}

/// Local patch `ieee802154-tx-ack-watchdog` (declared last): RX_DONE of a
/// frame with the ACK-request bit enters `TxAck`, which only `AckTxDone` or
/// an RX abort leaves. When neither arrives (observed on an ESP32-H2
/// coordinator with a sleepy child: state `TxAck`, no event pending, the
/// receiver idle) every transmission is refused as busy and the receiver is
/// never restarted. A `TxAck` older than any automatic ACK (192 µs
/// turnaround + 352 µs frame), with nothing pending and nothing on the air,
/// is left like an aborted ACK.
#[cfg(feature = "ieee802154-tx-ack-watchdog")]
mod tx_ack_watchdog {
    use core::sync::atomic::{AtomicU32, Ordering};

    use super::{IeeeState, Ieee802154State};

    static SINCE_US: AtomicU32 = AtomicU32::new(0);
    static RECOVERED: AtomicU32 = AtomicU32::new(0);
    const LIMIT_US: u32 = 2_000;

    fn now_us() -> u32 {
        esp_hal::time::Instant::now()
            .duration_since_epoch()
            .as_micros() as u32
    }

    #[inline(always)]
    pub(super) fn armed() {
        SINCE_US.store(now_us(), Ordering::Relaxed);
    }

    pub(super) fn recover(state: &mut IeeeState) {
        if state.state == Ieee802154State::TxAck
            && super::events() == 0
            && !super::receive_in_progress()
            && now_us().wrapping_sub(SINCE_US.load(Ordering::Relaxed)) > LIMIT_US
        {
            count();
            super::next_operation_inner(state);
        }
    }

    /// A stall was left.
    pub(super) fn count() {
        RECOVERED.fetch_add(1, Ordering::Relaxed);
    }

    /// Stalls left since boot.
    pub(crate) fn recovered() -> u32 {
        RECOVERED.load(Ordering::Relaxed)
    }
}

/// Stalls of an automatic ACK or a triggered transmission that were left
/// (local patches `ieee802154-tx-ack-watchdog`,
/// `ieee802154-triggered-watchdog`).
#[cfg(feature = "ieee802154-tx-ack-watchdog")]
pub(crate) fn tx_ack_recoveries() -> u32 {
    tx_ack_watchdog::recovered()
}

/// Local patch `ieee802154-extcoex` (declared last): arbiter refusals
/// (coexistence-break aborts) are counted and end the operation they broke
/// off, as in ESP-IDF v5.5.1.
#[cfg(feature = "ieee802154-extcoex")]
pub(crate) mod coex_break {
    use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    /// Radio operations the external arbiter broke off, since boot or the
    /// last [`reset_coex_breaks`]. Counted in the ZB_MAC interrupt.
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    pub struct CoexBreaks {
        /// Transmissions aborted without grant (`TxCoexBreak`); each is
        /// reported to its caller as failed (thread transmission) or as
        /// [`super::TriggeredOutcome::Busy`] (triggered reply).
        pub tx: u32,
        /// ACK receptions after a transmission aborted (`RxAckCoexBreak`).
        pub ack_rx: u32,
        /// Automatic ACKs aborted (`TxAckCoexBreak`).
        pub ack_tx: u32,
    }

    static TX_BREAKS: AtomicU32 = AtomicU32::new(0);
    static ACK_RX_BREAKS: AtomicU32 = AtomicU32::new(0);
    static ACK_TX_BREAKS: AtomicU32 = AtomicU32::new(0);
    /// The thread's transmission ended in `TxCoexBreak` (read once by
    /// [`take_tx_denied`] after its TX-done notification).
    static TX_DENIED: AtomicBool = AtomicBool::new(false);
    /// `fired_after_us` of the triggered frame on air.
    #[cfg(feature = "ieee802154-triggered-tx")]
    static TRIGGERED_FIRED_AFTER_US: AtomicU32 = AtomicU32::new(0);

    /// The counters.
    pub fn coex_breaks() -> CoexBreaks {
        CoexBreaks {
            tx: TX_BREAKS.load(Ordering::Relaxed),
            ack_rx: ACK_RX_BREAKS.load(Ordering::Relaxed),
            ack_tx: ACK_TX_BREAKS.load(Ordering::Relaxed),
        }
    }

    /// Zero the counters.
    pub fn reset_coex_breaks() {
        TX_BREAKS.store(0, Ordering::Relaxed);
        ACK_RX_BREAKS.store(0, Ordering::Relaxed);
        ACK_TX_BREAKS.store(0, Ordering::Relaxed);
    }

    /// Whether the transmission that just reported TX-done was refused by
    /// the arbiter instead of sent; clears the flag.
    pub(crate) fn take_tx_denied() -> bool {
        TX_DENIED.swap(false, Ordering::AcqRel)
    }

    /// Clear the flag before a new transmission.
    pub(crate) fn clear_tx_denied() {
        TX_DENIED.store(false, Ordering::Release);
    }

    /// TX_ABORT with the hardware `tx_abort_status` `reason` (read before
    /// `abort_tx` cleared it). ESP-IDF v5.5.1 `isr_handle_tx_abort`: a
    /// `TxCoexBreak` fails the transmission (`ESP_IEEE802154_TX_ERR_COEXIST`)
    /// and starts the next operation; upstream esp-radio left the state in
    /// `Transmit` until the caller's TX-done timeout cancelled it (and a
    /// triggered reply never left it).
    pub(crate) fn tx_aborted(reason: u8) {
        if reason == super::TxAbortReason::RxAckCoexBreak as u8 {
            ACK_RX_BREAKS.fetch_add(1, Ordering::Relaxed);
            return;
        }
        if reason != super::TxAbortReason::TxCoexBreak as u8 {
            return;
        }
        TX_BREAKS.fetch_add(1, Ordering::Relaxed);
        #[cfg(feature = "ieee802154-triggered-tx")]
        if triggered_denied() {
            return;
        }
        let previous = super::STATE.with(|state| {
            if !matches!(
                state.state,
                super::Ieee802154State::Transmit | super::Ieee802154State::TxCca
            ) {
                return super::Ieee802154State::Idle;
            }
            TX_DENIED.store(true, Ordering::Release);
            super::end_refused_transmission(state)
        });
        super::notify_state(previous);
    }

    /// An automatic ACK ended in the RX abort `reason`.
    pub(crate) fn ack_tx_aborted(reason: u8) {
        if reason == super::RxAbortReason::TxAckCoexBreak as u8 {
            ACK_TX_BREAKS.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// The triggered frame went on air `fired_after_us` after its trigger;
    /// its outcome is published when the transmission ends, so a reply the
    /// arbiter breaks off is never reported `Sent`.
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub(super) fn triggered_on_air(fired_after_us: u32) {
        TRIGGERED_FIRED_AFTER_US.store(fired_after_us, Ordering::Relaxed);
    }

    /// The triggered frame on air ended: sent (`TX_DONE`) or cancelled.
    #[cfg(feature = "ieee802154-triggered-tx")]
    pub(super) fn triggered_ended(t: &mut super::Triggered, sent: bool) {
        if !t.on_air {
            return;
        }
        let fired_after_us = TRIGGERED_FIRED_AFTER_US.load(Ordering::Relaxed);
        t.outcome = Some(if sent {
            super::TriggeredOutcome::Sent { fired_after_us }
        } else {
            super::TriggeredOutcome::Busy { fired_after_us }
        });
    }

    /// `TxCoexBreak` of the triggered frame: report it `Busy` (nothing was
    /// sent) and restart the receiver without notifying the thread, as
    /// its TX_DONE would not have.
    #[cfg(feature = "ieee802154-triggered-tx")]
    fn triggered_denied() -> bool {
        super::TRIGGERED.with(|t| {
            if !t.on_air {
                return false;
            }
            triggered_ended(t, false);
            t.on_air = false;
            super::STATE.with(|state| {
                if state.state == super::Ieee802154State::Transmit {
                    super::set_cmd(super::Command::Stop);
                    super::next_operation_inner(state);
                }
            });
            true
        })
    }
}

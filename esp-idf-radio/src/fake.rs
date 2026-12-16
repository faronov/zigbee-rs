//! Host fakes of the ESP-IDF C API (`cfg(test)`).
//!
//! Each fake is a `#[no_mangle] extern "C"` function with the symbol name of
//! the declaration in [`crate::sys`], so the crate's real call sites link
//! against it; `fake!` checks at compile time that both signatures agree.
//! The radio model follows ESP-IDF v6.1.1's driver where the PHY depends on
//! it: callbacks from "interrupt" events delivered after the call returns,
//! synchronous TX failure inside `esp_ieee802154_transmit`, a TX abort by
//! `esp_ieee802154_receive`, driver receive buffers that must be returned,
//! and the source-match table's add/clear/reset semantics.

#![allow(clippy::missing_safety_doc)]

use std::collections::VecDeque;
use std::future::Future;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::task::{Context, Poll, Wake, Waker};

use crate::sys::{self, EspErr, EventCallbacks, FrameInfo, TxError};

/// Driver receive buffers (ESP-IDF: `CONFIG_IEEE802154_RX_BUFFER_SIZE`).
pub const RX_BUFFERS: usize = 4;
const RX_FRAME_SIZE: usize = 128;

/// One recorded driver call.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Call {
    Register,
    Unregister,
    Enable,
    Disable,
    SetChannel(u8),
    SetTxPower(i8),
    SetPromiscuous(bool),
    Sleep,
    Receive,
    /// `phr` (PSDU length, FCS included) and the MAC bytes before the FCS.
    Transmit {
        phr: u8,
        mac: Vec<u8>,
        cca: bool,
    },
    SetPanId(u16),
    SetShort(u16),
    SetExtended([u8; 8]),
    SetCoordinator(bool),
    SetPendingMode(u32),
    AddPending(Vec<u8>, bool),
    ClearPending(Vec<u8>, bool),
    ResetPending(bool),
    SetRxWhenIdle(bool),
    EnergyDetect(u32),
}

/// How the next `esp_ieee802154_transmit` ends.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TxScript {
    /// TX done from the interrupt, with this ACK frame (MAC bytes).
    Done(Option<Vec<u8>>),
    /// TX failed from the interrupt.
    Fail(TxError),
    /// TX failed synchronously inside `esp_ieee802154_transmit` (radio
    /// receiving or sending an ACK).
    SyncFail(TxError),
    /// No result ever (until aborted).
    Never,
}

#[derive(Debug, Clone)]
enum Event {
    Rx {
        psdu: Vec<u8>,
        rssi: i8,
        acked_with_fp: bool,
    },
    TxDone {
        frame: usize,
        ack: Option<Vec<u8>>,
    },
    TxFailed {
        frame: usize,
        error: TxError,
    },
    EdDone(i8),
}

/// The handle `esp_timer_create` returns for the time driver's timer.
const TIME_DRIVER_TIMER: usize = 1;
/// The handle it returns for the PHY's wake timer (`"zrs-radio"`).
const WAKE_TIMER: usize = 2;

struct State {
    time: u64,
    timer_armed_at: Option<u64>,
    /// The wake timer was started (`esp_timer_start_once(.., 0)`): its
    /// callback is due in the `esp_timer` task.
    wake_timer_armed: bool,
    wake_timer_starts: usize,
    callbacks: Option<EventCallbacks>,
    enabled: bool,
    register_result: EspErr,
    calls: Vec<Call>,
    tx_script: VecDeque<TxScript>,
    tx_in_flight: Option<usize>,
    /// A received frame whose auto-ACK is being sent (driver state
    /// `TX_ACK`): `(psdu, rssi, configured Frame Pending)`.
    in_tx_ack: Option<(Vec<u8>, i8, bool)>,
    ed_script: VecDeque<Option<i8>>,
    events: VecDeque<Event>,
    pending_table: Vec<(Vec<u8>, bool)>,
    pending_capacity: usize,
    buffer_in_use: [bool; RX_BUFFERS],
    handled: Vec<usize>,
    aes_counts: (usize, usize, usize, usize),
    aes_corrupt: bool,
    aes_crypt_result: i32,
    rng: u32,
    rng_stuck: Option<u32>,
    power_table: bool,
}

impl State {
    const fn new() -> Self {
        Self {
            time: 0,
            timer_armed_at: None,
            wake_timer_armed: false,
            wake_timer_starts: 0,
            callbacks: None,
            enabled: false,
            register_result: sys::ESP_OK,
            calls: Vec::new(),
            tx_script: VecDeque::new(),
            tx_in_flight: None,
            in_tx_ack: None,
            ed_script: VecDeque::new(),
            events: VecDeque::new(),
            pending_table: Vec::new(),
            pending_capacity: 20,
            buffer_in_use: [false; RX_BUFFERS],
            handled: Vec::new(),
            aes_counts: (0, 0, 0, 0),
            aes_corrupt: false,
            aes_crypt_result: 0,
            rng: 0x2545_F491,
            rng_stuck: None,
            power_table: true,
        }
    }
}

static LOCK: Mutex<()> = Mutex::new(());
static STATE: Mutex<State> = Mutex::new(State::new());

fn state() -> MutexGuard<'static, State> {
    STATE
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

struct Buffers {
    frames: *mut [u8; RX_FRAME_SIZE],
    infos: *mut FrameInfo,
}
// SAFETY: test-only, accessed under the test lock.
unsafe impl Send for Buffers {}
unsafe impl Sync for Buffers {}

fn buffers() -> &'static Buffers {
    static BUFFERS: OnceLock<Buffers> = OnceLock::new();
    BUFFERS.get_or_init(|| Buffers {
        frames: Box::leak(Box::new([[0u8; RX_FRAME_SIZE]; RX_BUFFERS])).as_mut_ptr(),
        infos: Box::leak(Box::new(
            [FrameInfo {
                pending: false,
                process: false,
                channel: 0,
                rssi: 0,
                lqi: 0,
                timestamp: 0,
                mpf_index: 0,
            }; RX_BUFFERS],
        ))
        .as_mut_ptr(),
    })
}

fn buffer_ptr(index: usize) -> *mut u8 {
    // SAFETY: `index < RX_BUFFERS`.
    unsafe { buffers().frames.add(index).cast() }
}

fn info_ptr(index: usize) -> *mut FrameInfo {
    // SAFETY: `index < RX_BUFFERS`.
    unsafe { buffers().infos.add(index) }
}

/// Serialises the tests (the radio state is global) and resets the fakes.
pub struct Env {
    _guard: MutexGuard<'static, ()>,
}

impl Env {
    #[allow(clippy::new_without_default)]
    pub fn new() -> Self {
        let guard = LOCK.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        *state() = State::new();
        for index in 0..RX_BUFFERS {
            // SAFETY: test-only buffers.
            unsafe {
                info_ptr(index).write(FrameInfo {
                    pending: false,
                    ..*info_ptr(index)
                })
            };
        }
        crate::time_driver::test_support::clear_queue();
        crate::time_driver::init().unwrap();
        Self { _guard: guard }
    }
}

// ── test controls ──────────────────────────────────────────────────────

pub fn calls() -> Vec<Call> {
    state().calls.clone()
}

pub fn clear_calls() {
    state().calls.clear();
}

pub fn set_register_result(result: EspErr) {
    state().register_result = result;
}

pub fn script_tx(script: TxScript) {
    state().tx_script.push_back(script);
}

pub fn script_ed(result: Option<i8>) {
    state().ed_script.push_back(result);
}

pub fn set_pending_capacity(capacity: usize) {
    state().pending_capacity = capacity;
}

pub fn pending_table() -> Vec<(Vec<u8>, bool)> {
    state().pending_table.clone()
}

pub fn handled() -> Vec<usize> {
    state().handled.clone()
}

pub fn buffers_in_use() -> usize {
    state().buffer_in_use.iter().filter(|used| **used).count()
}

pub fn info_pending(index: usize) -> bool {
    // SAFETY: test-only buffers.
    unsafe { (*info_ptr(index)).pending }
}

pub fn aes_calls() -> (usize, usize, usize) {
    let (init, setkey, crypt, _) = state().aes_counts;
    (init, setkey, crypt)
}

pub fn aes_frees() -> usize {
    state().aes_counts.3
}

pub fn set_aes_corrupt(corrupt: bool) {
    state().aes_corrupt = corrupt;
}

pub fn set_aes_crypt_result(result: i32) {
    state().aes_crypt_result = result;
}

pub fn set_rng_stuck(word: Option<u32>) {
    state().rng_stuck = word;
}

pub fn set_power_table(present: bool) {
    state().power_table = present;
}

pub fn software_aes(key: &[u8; 16], input: &[u8; 16]) -> [u8; 16] {
    use zigbee_crypto::Aes128Forward;
    let mut block = *input;
    let Ok(()) = zigbee_crypto::SoftwareAes128::new(key).encrypt_block(&mut block);
    block
}

pub fn now() -> u64 {
    state().time
}

pub fn set_time(time: u64) {
    state().time = time;
}

pub fn timer_armed_at() -> Option<u64> {
    state().timer_armed_at
}

/// How often a callback started the wake timer since [`Env::new`].
pub fn wake_timer_starts() -> usize {
    state().wake_timer_starts
}

/// Run the wake timer's callback as the `esp_timer` task would; false when
/// it was not started.
pub fn fire_wake_timer() -> bool {
    if !std::mem::take(&mut state().wake_timer_armed) {
        return false;
    }
    // SAFETY: the callback ignores its argument.
    unsafe { crate::shared::on_wake_timer(core::ptr::null_mut()) };
    true
}

/// Let time pass to the armed `esp_timer` alarm and run its callback.
pub fn advance_to_alarm() {
    let at = {
        let mut state = state();
        let at = state.timer_armed_at.take().expect("no esp_timer armed");
        state.time = state.time.max(at);
        at
    };
    let _ = at;
    crate::time_driver::test_support::fire_alarm();
}

/// A frame arrives (`mac` = MAC bytes without FCS); `configured_fp` is the
/// Frame Pending the driver configured for its auto-ACK
/// (`frame_info.pending`).
pub fn receive_frame(mac: &[u8], rssi: i8, configured_fp: bool) {
    state().events.push_back(Event::Rx {
        psdu: psdu_of(mac, rssi),
        rssi,
        acked_with_fp: configured_fp,
    });
}

/// How the driver abandons an auto-ACK in progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AckAbort {
    /// `IEEE802154_RX_ABORT_BY_TX_ACK_COEX_BREAK`: the coexistence arbiter
    /// took the radio during the ACK.
    CoexBreak,
    /// `IEEE802154_RX_ABORT_BY_TX_ACK_TIMEOUT`.
    AckTimeout,
}

/// A frame arrives whose auto-ACK, configured with Frame Pending
/// `configured_fp`, the driver then abandons in its interrupt
/// (`isr_handle_tx_ack_phase_rx_abort`): ESP-IDF v6.1.1 delivers it through
/// `rx_done` with exactly the arguments of an acknowledged frame
/// (`esp_ieee802154_dev.c`: `receive_done` with the same buffer and
/// `frame_info`, whose `pending` was set before the ACK), so the model is
/// the same event; `_reason` only names the case.
pub fn receive_frame_ack_aborted(mac: &[u8], rssi: i8, configured_fp: bool, _reason: AckAbort) {
    receive_frame(mac, rssi, configured_fp);
}

/// A frame arrives and its auto-ACK (Frame Pending `configured_fp`) is on
/// the air when the PHY next calls the driver: `esp_ieee802154_energy_detect`
/// or `_sleep` stop it (`stop_current_operation` → `stop_tx_ack`), which
/// delivers the frame synchronously, inside that call, ACK abandoned.
pub fn frame_in_tx_ack(mac: &[u8], rssi: i8, configured_fp: bool) {
    state().in_tx_ack = Some((psdu_of(mac, rssi), rssi, configured_fp));
}

fn psdu_of(mac: &[u8], rssi: i8) -> Vec<u8> {
    let mut psdu = vec![mac.len() as u8 + 2];
    psdu.extend_from_slice(mac);
    psdu.extend_from_slice(&[rssi as u8, 0x7F]);
    psdu
}

/// `stop_tx_ack`: deliver the frame being acknowledged, ACK abandoned.
fn stop_tx_ack() {
    let (held, callbacks) = {
        let mut state = state();
        (state.in_tx_ack.take(), state.callbacks)
    };
    if let (Some((psdu, rssi, configured_fp)), Some(callbacks)) = (held, callbacks) {
        let index = take_free_buffer(&mut state());
        write_buffer(index, &psdu, rssi, configured_fp);
        // SAFETY: the PHY's callback with a driver buffer.
        unsafe { (callbacks.rx_done_cb.unwrap())(buffer_ptr(index), info_ptr(index)) };
    }
}

/// A malformed frame with this PHR arrives.
pub fn receive_raw_phr(phr: u8) {
    let mut psdu = vec![phr];
    psdu.resize(usize::from(phr & 0x7f) + 1, 0);
    state().events.push_back(Event::Rx {
        psdu,
        rssi: -50,
        acked_with_fp: false,
    });
}

/// A TX done for a frame that is not the PHY's (with an ACK buffer).
pub fn foreign_tx_done(ack: Option<Vec<u8>>) {
    state().events.push_back(Event::TxDone { frame: 1, ack });
}

fn take_free_buffer(state: &mut State) -> usize {
    let index = state
        .buffer_in_use
        .iter()
        .position(|used| !used)
        .expect("all driver receive buffers in use: a callback did not return one");
    state.buffer_in_use[index] = true;
    index
}

fn write_buffer(index: usize, psdu: &[u8], rssi: i8, pending: bool) {
    // SAFETY: test-only buffers; `psdu.len() <= 128`.
    unsafe {
        let buffer = buffer_ptr(index);
        core::ptr::copy_nonoverlapping(psdu.as_ptr(), buffer, psdu.len());
        let info = info_ptr(index);
        (*info).rssi = rssi;
        // The driver sets `pending` only for auto-ACKed frames; a stale
        // value stays otherwise (the PHY must clear it).
        if pending {
            (*info).pending = true;
        }
    }
}

/// Deliver every queued "interrupt" event; false when there was none.
pub fn deliver_events() -> bool {
    let mut delivered = false;
    loop {
        let (event, callbacks) = {
            let mut state = state();
            let Some(event) = state.events.pop_front() else {
                return delivered;
            };
            (event, state.callbacks.expect("callbacks not registered"))
        };
        delivered = true;
        match event {
            Event::Rx {
                psdu,
                rssi,
                acked_with_fp,
            } => {
                let index = take_free_buffer(&mut state());
                write_buffer(index, &psdu, rssi, acked_with_fp);
                // SAFETY: the PHY's callback with a driver buffer.
                unsafe { (callbacks.rx_done_cb.unwrap())(buffer_ptr(index), info_ptr(index)) };
            }
            Event::TxDone { frame, ack } => {
                {
                    let mut state = state();
                    if state.tx_in_flight == Some(frame) {
                        state.tx_in_flight = None;
                    }
                }
                let (ack_ptr, info) = match ack {
                    Some(mac) => {
                        let index = take_free_buffer(&mut state());
                        let mut psdu = vec![mac.len() as u8 + 2];
                        psdu.extend_from_slice(&mac);
                        psdu.extend_from_slice(&[0xC0, 0x7F]);
                        write_buffer(index, &psdu, -64, false);
                        (buffer_ptr(index).cast_const(), info_ptr(index))
                    }
                    None => (core::ptr::null(), core::ptr::null_mut()),
                };
                // SAFETY: as above.
                unsafe { (callbacks.tx_done_cb.unwrap())(frame as *const u8, ack_ptr, info) };
            }
            Event::TxFailed { frame, error } => {
                {
                    let mut state = state();
                    if state.tx_in_flight == Some(frame) {
                        state.tx_in_flight = None;
                    }
                }
                // SAFETY: as above.
                unsafe { (callbacks.tx_failed_cb.unwrap())(frame as *const u8, error) };
            }
            Event::EdDone(power) => {
                // SAFETY: as above.
                unsafe { (callbacks.ed_done_cb.unwrap())(power) };
            }
        }
    }
}

/// A waker that records that it was woken.
#[derive(Default)]
pub struct Flag(AtomicBool);

impl Flag {
    pub fn take(&self) -> bool {
        self.0.swap(false, Ordering::SeqCst)
    }
}

impl Wake for Flag {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
    fn wake_by_ref(self: &Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
}

/// Polls of the last [`block_on`] (the first one included).
static POLLS: Mutex<usize> = Mutex::new(0);

pub fn last_polls() -> usize {
    *POLLS
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Run `future` to completion as an executor that parks: poll it, then let
/// the world run until it is **woken** — "interrupt" events first (the
/// callbacks), then the wake timer's callback (`esp_timer` task), then time
/// passing to the next `esp_timer` alarm — and only then poll it again. A
/// pending future that nothing wakes is a lost wake-up and panics.
pub fn block_on<F: Future>(future: F) -> F::Output {
    let flag = Arc::new(Flag::default());
    let waker = Waker::from(flag.clone());
    let mut future = pin!(future);
    let mut context = Context::from_waker(&waker);
    for polls in 1..1_000_000 {
        *POLLS
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = polls;
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
        while !flag.take() {
            if deliver_events() || fire_wake_timer() {
                continue;
            }
            if timer_armed_at().is_none() {
                panic!("future pending and nothing can wake it (lost wake-up)");
            }
            advance_to_alarm();
        }
    }
    panic!("future did not complete");
}

/// Poll `future` once (it must stay pending), then drop it.
pub fn poll_once_and_drop<F: Future>(future: F) {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    assert!(future.as_mut().poll(&mut context).is_pending());
}

// ── the fakes ──────────────────────────────────────────────────────────

/// Define a fake with the symbol name of the `sys` declaration and check
/// that both have the same type.
macro_rules! fake {
    (fn $name:ident($($arg:ident: $ty:ty),* $(,)?) -> $ret:ty $body:block) => {
        #[unsafe(no_mangle)]
        pub extern "C" fn $name($($arg: $ty),*) -> $ret $body
        const _: () = {
            let _: [unsafe extern "C" fn($($ty),*) -> $ret; 2] = [sys::$name, $name];
        };
    };
    (fn $name:ident($($arg:ident: $ty:ty),* $(,)?) $body:block) => {
        #[unsafe(no_mangle)]
        pub extern "C" fn $name($($arg: $ty),*) $body
        const _: () = {
            let _: [unsafe extern "C" fn($($ty),*); 2] = [sys::$name, $name];
        };
    };
}

fn record(call: Call) -> EspErr {
    state().calls.push(call);
    sys::ESP_OK
}

fake!(
    fn esp_ieee802154_enable() -> EspErr {
        let mut state = state();
        state.enabled = true;
        state.calls.push(Call::Enable);
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_disable() -> EspErr {
        let mut state = state();
        state.enabled = false;
        state.calls.push(Call::Disable);
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_set_channel(channel: u8) -> EspErr {
        assert!(
            (11..=26).contains(&channel),
            "the driver asserts on channel {channel}"
        );
        record(Call::SetChannel(channel))
    }
);
fake!(
    fn esp_ieee802154_set_txpower(power: i8) -> EspErr {
        record(Call::SetTxPower(power))
    }
);
fake!(
    fn esp_ieee802154_set_promiscuous(enable: bool) -> EspErr {
        record(Call::SetPromiscuous(enable))
    }
);
fake!(
    fn esp_ieee802154_sleep() -> EspErr {
        stop_tx_ack();
        record(Call::Sleep)
    }
);
fake!(
    fn esp_ieee802154_receive() -> EspErr {
        let (aborted, callbacks) = {
            let mut state = state();
            state.calls.push(Call::Receive);
            // Stopping a transmission reports it as failed, synchronously
            // (`stop_tx`/`stop_rx_ack`), and drops its queued result.
            let aborted = state.tx_in_flight.take();
            if let Some(frame) = aborted {
                state.events.retain(|event| {
                !matches!(event, Event::TxDone { frame: f, .. } | Event::TxFailed { frame: f, .. } if *f == frame)
            });
            }
            (aborted, state.callbacks)
        };
        if let (Some(frame), Some(callbacks)) = (aborted, callbacks) {
            // SAFETY: the PHY's callback.
            unsafe { (callbacks.tx_failed_cb.unwrap())(frame as *const u8, sys::TX_ERR_ABORT) };
        }
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_transmit(frame: *const u8, cca: bool) -> EspErr {
        // SAFETY: the PHY passes `[PHR, PSDU..]`.
        let (phr, mac) = unsafe {
            let phr = *frame;
            assert!(phr <= 127, "the driver asserts PHR <= 127");
            (
                phr,
                std::slice::from_raw_parts(frame.add(1), usize::from(phr) - 2).to_vec(),
            )
        };
        let (sync_fail, callbacks) = {
            let mut state = state();
            assert!(
                state.tx_in_flight.is_none(),
                "transmission while one is in flight"
            );
            state.calls.push(Call::Transmit { phr, mac, cca });
            let key = frame as usize;
            match state.tx_script.pop_front().unwrap_or(TxScript::Done(None)) {
                TxScript::Done(ack) => {
                    state.tx_in_flight = Some(key);
                    state.events.push_back(Event::TxDone { frame: key, ack });
                    (None, state.callbacks)
                }
                TxScript::Fail(error) => {
                    state.tx_in_flight = Some(key);
                    state
                        .events
                        .push_back(Event::TxFailed { frame: key, error });
                    (None, state.callbacks)
                }
                TxScript::SyncFail(error) => (Some(error), state.callbacks),
                TxScript::Never => {
                    state.tx_in_flight = Some(key);
                    (None, state.callbacks)
                }
            }
        };
        if let (Some(error), Some(callbacks)) = (sync_fail, callbacks) {
            // SAFETY: the PHY's callback, from "task context" as the driver does.
            unsafe { (callbacks.tx_failed_cb.unwrap())(frame, error) };
        }
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_set_panid(panid: u16) -> EspErr {
        record(Call::SetPanId(panid))
    }
);
fake!(
    fn esp_ieee802154_set_short_address(short_address: u16) -> EspErr {
        record(Call::SetShort(short_address))
    }
);
fake!(
    fn esp_ieee802154_set_extended_address(ext_addr: *const u8) -> EspErr {
        let mut octets = [0u8; 8];
        // SAFETY: 8 octets.
        unsafe { core::ptr::copy_nonoverlapping(ext_addr, octets.as_mut_ptr(), 8) };
        record(Call::SetExtended(octets))
    }
);
fake!(
    fn esp_ieee802154_set_coordinator(enable: bool) -> EspErr {
        record(Call::SetCoordinator(enable))
    }
);
fake!(
    fn esp_ieee802154_set_pending_mode(pending_mode: sys::PendingMode) -> EspErr {
        record(Call::SetPendingMode(pending_mode))
    }
);

fn address(addr: *const u8, is_short: bool) -> Vec<u8> {
    let len = if is_short { 2 } else { 8 };
    // SAFETY: the driver reads 2 or 8 octets.
    unsafe { std::slice::from_raw_parts(addr, len).to_vec() }
}

fake!(
    fn esp_ieee802154_add_pending_addr(addr: *const u8, is_short: bool) -> EspErr {
        let address = address(addr, is_short);
        let mut state = state();
        state
            .calls
            .push(Call::AddPending(address.clone(), is_short));
        let entry = (address, is_short);
        if state.pending_table.contains(&entry) {
            return sys::ESP_OK;
        }
        let used = state
            .pending_table
            .iter()
            .filter(|(_, short)| *short == is_short)
            .count();
        if used >= state.pending_capacity {
            // `ieee802154_add_pending_addr` returns ESP_FAIL when full.
            return sys::ESP_FAIL;
        }
        state.pending_table.push(entry);
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_clear_pending_addr(addr: *const u8, is_short: bool) -> EspErr {
        let address = address(addr, is_short);
        let mut state = state();
        state
            .calls
            .push(Call::ClearPending(address.clone(), is_short));
        let entry = (address, is_short);
        match state
            .pending_table
            .iter()
            .position(|existing| *existing == entry)
        {
            Some(index) => {
                state.pending_table.remove(index);
                sys::ESP_OK
            }
            None => sys::ESP_FAIL,
        }
    }
);
fake!(
    fn esp_ieee802154_reset_pending_table(is_short: bool) -> EspErr {
        let mut state = state();
        state.calls.push(Call::ResetPending(is_short));
        state.pending_table.retain(|(_, short)| *short != is_short);
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_set_rx_when_idle(enable: bool) -> EspErr {
        record(Call::SetRxWhenIdle(enable))
    }
);
fake!(
    fn esp_ieee802154_energy_detect(duration: u32) -> EspErr {
        stop_tx_ack();
        let mut state = state();
        state.calls.push(Call::EnergyDetect(duration));
        if let Some(power) = state.ed_script.pop_front().unwrap_or(Some(-90)) {
            state.events.push_back(Event::EdDone(power));
        }
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_receive_handle_done(frame: *const u8) -> EspErr {
        let mut state = state();
        match (0..RX_BUFFERS).find(|&index| buffer_ptr(index).cast_const() == frame) {
            Some(index) if state.buffer_in_use[index] => {
                state.buffer_in_use[index] = false;
                state.handled.push(frame as usize);
                sys::ESP_OK
            }
            _ => sys::ESP_FAIL,
        }
    }
);
fake!(
    fn esp_ieee802154_event_callback_list_register(cb_list: EventCallbacks) -> EspErr {
        let mut state = state();
        if state.enabled || state.register_result != sys::ESP_OK {
            return if state.enabled {
                sys::ESP_FAIL
            } else {
                state.register_result
            };
        }
        state.callbacks = Some(cb_list);
        state.calls.push(Call::Register);
        sys::ESP_OK
    }
);
fake!(
    fn esp_ieee802154_event_callback_list_unregister() -> EspErr {
        let mut state = state();
        if state.enabled {
            return sys::ESP_FAIL;
        }
        state.callbacks = None;
        state.calls.push(Call::Unregister);
        sys::ESP_OK
    }
);

static POWER_TABLE: [i8; 6] = [-24, -15, -6, 0, 9, 20];

fake!(
    fn bt_bb_get_tx_pwr_table(length: *mut u8) -> *const i8 {
        let present = state().power_table;
        // SAFETY: the caller's length byte.
        unsafe { *length = if present { POWER_TABLE.len() as u8 } else { 0 } };
        if present {
            POWER_TABLE.as_ptr()
        } else {
            core::ptr::null()
        }
    }
);

fake!(
    fn esp_aes_init(ctx: *mut sys::EspAesContext) {
        // SAFETY: a valid context.
        unsafe { ctx.write(sys::EspAesContext::ZEROED) };
        state().aes_counts.0 += 1;
    }
);
fake!(
    fn esp_aes_free(ctx: *mut sys::EspAesContext) {
        // SAFETY: a valid context.
        unsafe { ctx.write(sys::EspAesContext::ZEROED) };
        state().aes_counts.3 += 1;
    }
);
fake!(
    fn esp_aes_setkey(
        ctx: *mut sys::EspAesContext,
        key: *const u8,
        keybits: core::ffi::c_uint,
    ) -> core::ffi::c_int {
        if keybits != 128 {
            return -0x20;
        }
        // SAFETY: a valid context and a 16-byte key.
        unsafe {
            (*ctx).key_bytes = 16;
            core::ptr::copy_nonoverlapping(key, (*ctx).key.as_mut_ptr(), 16);
        }
        state().aes_counts.1 += 1;
        0
    }
);
fake!(
    fn esp_aes_crypt_ecb(
        ctx: *mut sys::EspAesContext,
        mode: core::ffi::c_int,
        input: *const u8,
        output: *mut u8,
    ) -> core::ffi::c_int {
        assert_eq!(mode, sys::ESP_AES_ENCRYPT);
        let (corrupt, result) = {
            let mut state = state();
            state.aes_counts.2 += 1;
            let result = core::mem::take(&mut state.aes_crypt_result);
            (state.aes_corrupt, result)
        };
        if result != 0 {
            return result;
        }
        // SAFETY: valid context and 16-byte buffers.
        unsafe {
            let context = &*ctx;
            let key: [u8; 16] = context.key[..16].try_into().unwrap();
            let mut block = [0u8; 16];
            core::ptr::copy_nonoverlapping(input, block.as_mut_ptr(), 16);
            let mut out = software_aes(&key, &block);
            if corrupt {
                out[0] ^= 1;
            }
            core::ptr::copy_nonoverlapping(out.as_ptr(), output, 16);
        }
        0
    }
);

fn next_random() -> u32 {
    let mut state = state();
    if let Some(word) = state.rng_stuck {
        return word;
    }
    let mut x = state.rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state.rng = x;
    x
}

fake!(
    fn esp_random() -> u32 {
        next_random()
    }
);
fake!(
    fn esp_fill_random(buf: *mut core::ffi::c_void, len: usize) {
        let buf = buf.cast::<u8>();
        for chunk_start in (0..len).step_by(4) {
            let word = next_random().to_le_bytes();
            for (offset, byte) in word.iter().enumerate().take(len - chunk_start) {
                // SAFETY: inside the caller's `len` bytes.
                unsafe { buf.add(chunk_start + offset).write(*byte) };
            }
        }
    }
);

/// Synthetic EUI-64 the fake reports (display order, most significant first).
pub const FAKE_EUI64_DISPLAY: [u8; 8] = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08];

fake!(
    fn esp_read_mac(mac: *mut u8, mac_type: core::ffi::c_uint) -> EspErr {
        assert_eq!(mac_type, sys::ESP_MAC_IEEE802154);
        // SAFETY: an 8-byte buffer.
        unsafe { core::ptr::copy_nonoverlapping(FAKE_EUI64_DISPLAY.as_ptr(), mac, 8) };
        sys::ESP_OK
    }
);

fake!(
    fn esp_timer_get_time() -> i64 {
        state().time as i64
    }
);
fake!(
    fn esp_timer_create(
        create_args: *const sys::EspTimerCreateArgs,
        out_handle: *mut sys::EspTimerHandle,
    ) -> EspErr {
        // SAFETY: valid arguments.
        unsafe {
            assert_eq!((*create_args).dispatch_method, sys::ESP_TIMER_TASK);
            assert!((*create_args).callback.is_some());
            let name = core::ffi::CStr::from_ptr((*create_args).name);
            let handle = if name == c"zrs-radio" {
                WAKE_TIMER
            } else {
                TIME_DRIVER_TIMER
            };
            *out_handle = handle as *mut core::ffi::c_void;
        }
        sys::ESP_OK
    }
);
fake!(
    fn esp_timer_start_once(timer: sys::EspTimerHandle, timeout_us: u64) -> EspErr {
        let mut state = state();
        if timer as usize == WAKE_TIMER {
            assert_eq!(timeout_us, 0, "the wake timer fires at once");
            if state.wake_timer_armed {
                return sys::ESP_ERR_INVALID_STATE;
            }
            state.wake_timer_armed = true;
            state.wake_timer_starts += 1;
            return sys::ESP_OK;
        }
        if state.timer_armed_at.is_some() {
            return sys::ESP_ERR_INVALID_STATE;
        }
        state.timer_armed_at = Some(state.time + timeout_us);
        sys::ESP_OK
    }
);
fake!(
    fn esp_timer_stop(timer: sys::EspTimerHandle) -> EspErr {
        assert_eq!(
            timer as usize, TIME_DRIVER_TIMER,
            "the wake timer is never stopped"
        );
        match state().timer_armed_at.take() {
            Some(_) => sys::ESP_OK,
            None => sys::ESP_ERR_INVALID_STATE,
        }
    }
);

//! State shared between the ESP-IDF 802.15.4 driver callbacks and the PHY.
//!
//! # Callback context
//!
//! ESP-IDF v6.1.1 calls the registered callbacks from its 802.15.4
//! interrupt handler (`ieee802154_isr`, `ieee802154/driver/esp_ieee802154_dev.c`)
//! and, for some events, synchronously from task context inside the driver's
//! own critical section: `esp_ieee802154_transmit` reports a radio that is
//! receiving or sending an ACK as TX failed before it returns
//! (`ieee802154_transmit`), and `esp_ieee802154_receive`/`transmit`/
//! `energy_detect`/`sleep` stop the current operation, which can deliver a
//! received frame or a TX result (`stop_current_operation`). Every producer
//! runs under the driver's spinlock (`ieee802154_enter_critical`), so the
//! callbacks never run concurrently with each other.
//!
//! The callbacks therefore do bounded work only: no logging, no allocation,
//! no waker, no lock. A received frame is copied into a fixed single-producer
//! single-consumer ring and handed straight back to the driver with
//! `esp_ieee802154_receive_handle_done`; TX and ED results are published
//! through atomics.
//!
//! # Waking the PHY
//!
//! A PHY method that waits (receive, TX result, ED result) parks its future
//! instead of polling: it registers its waker in [`Shared::waker`], sets its
//! event bit in `waiting` and checks its condition once more. A callback
//! that publishes an event whose bit is set clears the bit and starts the
//! wake `esp_timer` with a zero timeout (`esp_timer_start_once` is ISR-safe:
//! `portENTER_CRITICAL_SAFE`, and in IRAM with the default
//! `CONFIG_ESP_TIMER_IN_IRAM=y`). Its callback ([`on_wake_timer`]) runs in
//! the `esp_timer` task, task context, and wakes the waker there. A waker is
//! never called from the interrupt: a `Waker` may do anything (unpark a
//! thread, take a mutex), which an ISR must not.
//!
//! Lost wake-ups are excluded by two `SeqCst` fences: the callback
//! publishes, fences, then reads `waiting`; the PHY sets its bit, fences,
//! then re-checks its condition. Either the callback sees the bit, or the
//! PHY sees the event. A wake for a waiter that is already gone (its future
//! dropped or completed) only re-polls it.
//!
//! # IRAM / internal RAM
//!
//! The callbacks are placed in `.iram1.*` sections and the data they touch in
//! `.dram1.*` sections (ESP-IDF's `IRAM_ATTR`/`DRAM_ATTR` input sections,
//! which its linker fragments map to internal IRAM/DRAM, never to flash or
//! PSRAM). Helpers they use are `#[inline(always)]` and panic-free; atomics
//! and fences are native on the RISC-V `A` extension. Besides their state
//! they call `esp_ieee802154_receive_handle_done` and, for a waiter,
//! `esp_timer_start_once`.
//!
//! ESP-IDF v6.1.1 allocates the 802.15.4 interrupt without
//! `ESP_INTR_FLAG_IRAM` (`ieee802154_mac_init`: `esp_intr_alloc(.., 0, ..)`),
//! so the interrupt is held off while the flash cache is disabled and the
//! callbacks never run during a flash erase/write; `esp_ieee802154_receive_handle_done`,
//! which they call, is itself a flash function in v6.1.1 (not in the
//! component's `linker.lf` `noflash` list). The IRAM placement removes
//! cache-miss latency from the interrupt path and keeps the callbacks valid
//! if a later ESP-IDF makes the interrupt IRAM-safe; that change would also
//! require `receive_handle_done` in IRAM (`esp_timer_start_once` already is,
//! with `CONFIG_ESP_TIMER_IN_IRAM`). The wake timer's own callback runs in
//! the `esp_timer` task, which does not run while the cache is off either.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering, fence};
use core::task::Waker;

use zigbee_mac::MAX_PHY_FRAME_LEN;

use crate::sys;

/// Received frames the PHY can hold between two `receive` calls.
///
/// Each callback copies its frame here and returns the driver's buffer at
/// once, so ESP-IDF's own `CONFIG_IEEE802154_RX_BUFFER_SIZE` buffers only
/// cover interrupt latency and this ring is the effective receive queue: 32
/// frames (4 KiB of internal RAM), more than the esp-hal backend's 20-frame
/// radio queue, for a coordinator under broadcast bursts.
pub const RX_RING_DEPTH: usize = 32;
const RING_MASK: u32 = RX_RING_DEPTH as u32 - 1;
const _: () = assert!(RX_RING_DEPTH.is_power_of_two() && RX_RING_DEPTH <= 1 << 16);

/// Slot flag: the driver configured Frame Pending for its auto-ACK to this
/// frame (its intent; the ACK may have been abandoned).
const SLOT_ACKED_WITH_FP: u8 = 1;

#[repr(C)]
struct RxSlot {
    len: u8,
    rssi: i8,
    flags: u8,
    data: [u8; MAX_PHY_FRAME_LEN],
}

impl RxSlot {
    const EMPTY: Self = Self {
        len: 0,
        rssi: 0,
        flags: 0,
        data: [0; MAX_PHY_FRAME_LEN],
    };
}

// `tx_state` encoding: kind in bits 0..8, `esp_ieee802154_tx_error_t` in 8..16.
pub(crate) const TX_IDLE: u32 = 0;
pub(crate) const TX_PENDING: u32 = 1;
pub(crate) const TX_DONE: u32 = 2;
pub(crate) const TX_FAILED: u32 = 3;
// `tx_ack` encoding: frame control octets 0/1, sequence number, present flag.
const ACK_PRESENT: u32 = 1 << 24;
// `ed_state` encoding: kind in bits 0..8, power (dBm, i8) in 8..16.
pub(crate) const ED_IDLE: u32 = 0;
pub(crate) const ED_PENDING: u32 = 1;
pub(crate) const ED_DONE: u32 = 2;

/// Event bits of `Shared::waiting`: what the parked PHY future waits for.
pub(crate) const EVENT_RX: u32 = 1 << 0;
pub(crate) const EVENT_TX: u32 = 1 << 1;
pub(crate) const EVENT_ED: u32 = 1 << 2;

/// Free-running counters (wrap at `u32::MAX`), see [`crate::RadioStats`].
pub(crate) struct Counters {
    pub rx_frames: AtomicU32,
    pub rx_ring_full: AtomicU32,
    pub rx_invalid: AtomicU32,
    pub handle_done_failed: AtomicU32,
    pub tx_started: AtomicU32,
    pub tx_done: AtomicU32,
    pub tx_failed: AtomicU32,
    pub tx_timeouts: AtomicU32,
    pub ed_timeouts: AtomicU32,
    pub wakes: AtomicU32,
    pub wake_errors: AtomicU32,
}

impl Counters {
    const fn new() -> Self {
        Self {
            rx_frames: AtomicU32::new(0),
            rx_ring_full: AtomicU32::new(0),
            rx_invalid: AtomicU32::new(0),
            handle_done_failed: AtomicU32::new(0),
            tx_started: AtomicU32::new(0),
            tx_done: AtomicU32::new(0),
            tx_failed: AtomicU32::new(0),
            tx_timeouts: AtomicU32::new(0),
            ed_timeouts: AtomicU32::new(0),
            wakes: AtomicU32::new(0),
            wake_errors: AtomicU32::new(0),
        }
    }

    fn reset(&self) {
        for counter in [
            &self.rx_frames,
            &self.rx_ring_full,
            &self.rx_invalid,
            &self.handle_done_failed,
            &self.tx_started,
            &self.tx_done,
            &self.tx_failed,
            &self.tx_timeouts,
            &self.ed_timeouts,
            &self.wakes,
            &self.wake_errors,
        ] {
            counter.store(0, Ordering::Relaxed);
        }
    }
}

/// One waker slot, registered by the PHY owner and woken from the
/// `esp_timer` task (never from the interrupt). Lock-free: the
/// `futures`/`atomic-waker` algorithm (states `IDLE`, `REGISTERING`,
/// `WAKING`), so it needs no `critical-section` implementation.
pub(crate) struct AtomicWaker {
    state: AtomicU32,
    waker: UnsafeCell<Option<Waker>>,
}

const WAKER_IDLE: u32 = 0;
const WAKER_REGISTERING: u32 = 1;
const WAKER_WAKING: u32 = 2;

// SAFETY: `waker` is only accessed by the side that moved `state` from
// `WAKER_IDLE` (registering or waking), which excludes the other side.
unsafe impl Sync for AtomicWaker {}

impl AtomicWaker {
    pub(crate) const fn new() -> Self {
        Self {
            state: AtomicU32::new(WAKER_IDLE),
            waker: UnsafeCell::new(None),
        }
    }

    /// Store `waker` for the next [`Self::wake`] (replacing an older one).
    pub(crate) fn register(&self, waker: &Waker) {
        match self.state.compare_exchange(
            WAKER_IDLE,
            WAKER_REGISTERING,
            Ordering::Acquire,
            Ordering::Acquire,
        ) {
            Ok(_) => {
                // SAFETY: `REGISTERING` is held: no waking side touches the slot.
                let slot = unsafe { &mut *self.waker.get() };
                if !slot.as_ref().is_some_and(|old| old.will_wake(waker)) {
                    *slot = Some(waker.clone());
                }
                if self
                    .state
                    .compare_exchange(
                        WAKER_REGISTERING,
                        WAKER_IDLE,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    )
                    .is_err()
                {
                    // A wake came in while registering (state is now
                    // `REGISTERING | WAKING`): it could not take the waker,
                    // so wake it here.
                    let woken = slot.take();
                    self.state.swap(WAKER_IDLE, Ordering::AcqRel);
                    if let Some(woken) = woken {
                        woken.wake();
                    }
                }
            }
            // A wake is running right now: it may have taken the old waker
            // before this one arrived, so this poll must happen again.
            Err(WAKER_WAKING) => waker.wake_by_ref(),
            // `REGISTERING`: impossible with one registering owner (`&mut`
            // PHY); nothing to do.
            Err(_) => {}
        }
    }

    /// Wake (and forget) the registered waker, if any.
    pub(crate) fn wake(&self) {
        // Registering: `register` sees `WAKING` and wakes itself. Waking
        // already: that wake covers this one.
        if self.state.fetch_or(WAKER_WAKING, Ordering::AcqRel) == WAKER_IDLE {
            // SAFETY: `WAKING` is held: the registering side does not touch
            // the slot.
            let woken = unsafe { (*self.waker.get()).take() };
            self.state.fetch_and(!WAKER_WAKING, Ordering::Release);
            if let Some(woken) = woken {
                woken.wake();
            }
        }
    }
}

/// Everything the callbacks touch besides the TX frame buffer.
pub(crate) struct Shared {
    /// Consumer index (PHY, task context). Free-running.
    rx_head: AtomicU32,
    /// Producer index (callbacks). Free-running.
    rx_tail: AtomicU32,
    slots: UnsafeCell<[RxSlot; RX_RING_DEPTH]>,
    pub tx_state: AtomicU32,
    pub tx_ack: AtomicU32,
    pub ed_state: AtomicU32,
    /// `EVENT_*` bits a parked PHY future waits for (module documentation).
    waiting: AtomicU32,
    /// The wake `esp_timer` (created once by the PHY, never deleted).
    wake_timer: AtomicPtr<c_void>,
    /// The parked PHY future's waker (task context only: the PHY owner
    /// registers it, the wake timer's callback wakes it).
    pub waker: AtomicWaker,
    pub counters: Counters,
}

// SAFETY: `slots[i]` is written only by the single producer while
// `tail - head < RX_RING_DEPTH` says the consumer does not own it, and read
// only by the single consumer between its Acquire load of `rx_tail` and its
// Release store of `rx_head`. Producers are serialised by ESP-IDF's 802.15.4
// spinlock (module documentation); the consumer is the `&mut` PHY owner.
unsafe impl Sync for Shared {}

#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".dram1.zrs_idf_radio_shared")
)]
pub(crate) static SHARED: Shared = Shared::new();

/// The frame handed to `esp_ieee802154_transmit`: `[PHR, MAC frame.., FCS
/// space]`. Static, word-aligned internal RAM, because the radio's DMA reads
/// it until TX done/failed, which can outlive a dropped transmit future.
#[repr(C, align(4))]
pub(crate) struct TxFrame(UnsafeCell<[u8; MAX_PHY_FRAME_LEN + 3]>);

// SAFETY: written only by the PHY owner while no transmission is in flight
// (`TxInFlight` guarantees that), read by the radio DMA and compared by
// address only in the callbacks.
unsafe impl Sync for TxFrame {}

#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".dram1.zrs_idf_tx_frame")
)]
pub(crate) static TX_FRAME: TxFrame = TxFrame(UnsafeCell::new([0; MAX_PHY_FRAME_LEN + 3]));

impl TxFrame {
    #[inline(always)]
    pub(crate) fn as_ptr(&self) -> *mut u8 {
        self.0.get().cast()
    }

    /// Write `[PHR = len + 2, frame..]` (the radio appends the FCS).
    ///
    /// # Safety
    /// No transmission may be in flight (the DMA may still read the buffer).
    pub(crate) unsafe fn load(&self, frame: &[u8]) {
        debug_assert!(frame.len() <= MAX_PHY_FRAME_LEN);
        // SAFETY: the caller guarantees exclusive access (see above).
        let buffer = unsafe { &mut *self.0.get() };
        buffer[0] = frame.len() as u8 + 2;
        buffer[1..=frame.len()].copy_from_slice(frame);
    }
}

/// Outcome of one transmission as the callbacks reported it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum TxOutcome {
    /// TX done; `Some([fc0, fc1, seq])` when the driver delivered an ACK.
    Done(Option<[u8; 3]>),
    /// `esp_ieee802154_tx_error_t`.
    Failed(sys::TxError),
}

impl Shared {
    const fn new() -> Self {
        Self {
            rx_head: AtomicU32::new(0),
            rx_tail: AtomicU32::new(0),
            slots: UnsafeCell::new([RxSlot::EMPTY; RX_RING_DEPTH]),
            tx_state: AtomicU32::new(TX_IDLE),
            tx_ack: AtomicU32::new(0),
            ed_state: AtomicU32::new(ED_IDLE),
            waiting: AtomicU32::new(0),
            wake_timer: AtomicPtr::new(core::ptr::null_mut()),
            waker: AtomicWaker::new(),
            counters: Counters::new(),
        }
    }

    /// Forget everything. Only while no callback is registered.
    pub(crate) fn reset(&self) {
        self.rx_head.store(0, Ordering::Relaxed);
        self.rx_tail.store(0, Ordering::Release);
        self.tx_state.store(TX_IDLE, Ordering::Release);
        self.tx_ack.store(0, Ordering::Relaxed);
        self.ed_state.store(ED_IDLE, Ordering::Release);
        self.waiting.store(0, Ordering::Release);
        self.counters.reset();
    }

    /// The wake `esp_timer`, null before [`Self::set_wake_timer`].
    pub(crate) fn wake_timer(&self) -> sys::EspTimerHandle {
        self.wake_timer.load(Ordering::Acquire)
    }

    pub(crate) fn set_wake_timer(&self, timer: sys::EspTimerHandle) {
        self.wake_timer.store(timer, Ordering::Release);
    }

    // ── producer side (callbacks) ──────────────────────────────────────

    /// Copy the driver frame at `data` (`[PHR, MAC.., RSSI, LQI]`) into the
    /// ring. Never blocks: a full ring drops the new frame and counts it.
    ///
    /// # Safety
    /// `data` points to a driver receive buffer of at least `PHR & 0x7f + 1`
    /// bytes (at most 128); `info` is null or points to its frame info.
    #[inline(always)]
    unsafe fn push_rx(&self, data: *const u8, info: *mut sys::FrameInfo) {
        // SAFETY: `data` is a live driver buffer (caller).
        let phr = unsafe { data.read_volatile() } & 0x7f;
        // The radio stores RSSI and LQI in place of the two FCS octets.
        let Some(mac_len) = phr.checked_sub(2).filter(|&len| len >= 1) else {
            self.counters.rx_invalid.fetch_add(1, Ordering::Relaxed);
            return;
        };
        let (rssi, acked_with_fp) = if info.is_null() {
            (i8::MIN, false)
        } else {
            // SAFETY: `info` is the driver's frame info for this buffer.
            unsafe {
                let rssi = core::ptr::addr_of!((*info).rssi).read_volatile();
                let pending = core::ptr::addr_of!((*info).pending).read_volatile();
                // `pending` is the Frame Pending the driver configured for
                // this frame's auto-ACK (`isr_handle_rx_done`, before the ACK
                // is sent); the frame arrives here with it also when that
                // ACK was abandoned (TX-ACK timeout, coexistence break,
                // `stop_tx_ack`), so it is the driver's intent, not an
                // on-air fact (`IdfRadioPhy`'s `POLL_ACK_REPORT`). The driver
                // sets it only for frames it auto-ACKs and never clears it;
                // clear it so a later frame in this driver buffer that was
                // not ACKed does not inherit this decision.
                core::ptr::addr_of_mut!((*info).pending).write_volatile(false);
                (rssi, pending)
            }
        };

        let tail = self.rx_tail.load(Ordering::Relaxed);
        let head = self.rx_head.load(Ordering::Acquire);
        if tail.wrapping_sub(head) >= RX_RING_DEPTH as u32 {
            self.counters.rx_ring_full.fetch_add(1, Ordering::Relaxed);
            return;
        }
        // SAFETY: the slot at `tail` is free (checked above) and only this
        // (serialised) producer writes it; `mac_len <= 125` because
        // `phr <= 127`, so both copies stay in bounds.
        unsafe {
            let slot = self
                .slots
                .get()
                .cast::<RxSlot>()
                .add((tail & RING_MASK) as usize);
            let dst = core::ptr::addr_of_mut!((*slot).data).cast::<u8>();
            // Volatile byte copy: no `memcpy` call (which might live in
            // flash) and no bounds-check panic path.
            let mut index = 0;
            while index < usize::from(mac_len) {
                dst.add(index)
                    .write_volatile(data.add(1 + index).read_volatile());
                index += 1;
            }
            core::ptr::addr_of_mut!((*slot).len).write_volatile(mac_len);
            core::ptr::addr_of_mut!((*slot).rssi).write_volatile(rssi);
            core::ptr::addr_of_mut!((*slot).flags).write_volatile(if acked_with_fp {
                SLOT_ACKED_WITH_FP
            } else {
                0
            });
        }
        self.rx_tail.store(tail.wrapping_add(1), Ordering::Release);
        self.counters.rx_frames.fetch_add(1, Ordering::Relaxed);
        self.notify(EVENT_RX);
    }

    #[inline(always)]
    fn complete_tx(&self, word: u32) {
        // Only the transmission the PHY is waiting for completes; a stale
        // or foreign event finds no pending transmission and is ignored.
        if self
            .tx_state
            .compare_exchange(TX_PENDING, word, Ordering::Release, Ordering::Relaxed)
            .is_ok()
        {
            self.notify(EVENT_TX);
        }
    }

    #[inline(always)]
    fn complete_ed(&self, power: i8) {
        if self
            .ed_state
            .compare_exchange(
                ED_PENDING,
                ED_DONE | u32::from(power as u8) << 8,
                Ordering::Release,
                Ordering::Relaxed,
            )
            .is_ok()
        {
            self.notify(EVENT_ED);
        }
    }

    /// `event` was just published: if the PHY waits for it, start the wake
    /// timer (its callback wakes the PHY in task context). Bounded, no lock
    /// besides `esp_timer`'s ISR-safe spinlock.
    #[inline(always)]
    fn notify(&self, event: u32) {
        // Pairs with the fence in `arm_wait`: the event's publication is
        // ordered before this read of `waiting`.
        fence(Ordering::SeqCst);
        if self.waiting.load(Ordering::Relaxed) & event == 0
            || self.waiting.fetch_and(!event, Ordering::Relaxed) & event == 0
        {
            return;
        }
        let timer = self.wake_timer.load(Ordering::Relaxed);
        if timer.is_null() {
            self.counters.wake_errors.fetch_add(1, Ordering::Relaxed);
            return;
        }
        // SAFETY: a timer created by the PHY and never deleted. Armed
        // already (`ESP_ERR_INVALID_STATE`): a wake is on its way.
        match unsafe { sys::esp_timer_start_once(timer, 0) } {
            sys::ESP_OK => {
                self.counters.wakes.fetch_add(1, Ordering::Relaxed);
            }
            sys::ESP_ERR_INVALID_STATE => {}
            _ => {
                self.counters.wake_errors.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    // ── consumer side (PHY owner) ──────────────────────────────────────

    /// Hand the oldest received frame to `consume` as `(mac_bytes, rssi_dbm,
    /// acked_with_frame_pending)` and release its slot.
    pub(crate) fn pop_rx<R>(&self, consume: impl FnOnce(&[u8], i8, bool) -> R) -> Option<R> {
        let head = self.rx_head.load(Ordering::Relaxed);
        let tail = self.rx_tail.load(Ordering::Acquire);
        if head == tail {
            return None;
        }
        // SAFETY: `head != tail`: the producer published this slot (Acquire
        // above) and will not write it before `rx_head` moves past it.
        let slot = unsafe {
            &*self
                .slots
                .get()
                .cast::<RxSlot>()
                .add((head & RING_MASK) as usize)
        };
        let len = usize::from(slot.len).min(MAX_PHY_FRAME_LEN);
        let result = consume(
            &slot.data[..len],
            slot.rssi,
            slot.flags & SLOT_ACKED_WITH_FP != 0,
        );
        self.rx_head.store(head.wrapping_add(1), Ordering::Release);
        Some(result)
    }

    /// A received frame is waiting in the ring.
    pub(crate) fn rx_pending(&self) -> bool {
        self.rx_head.load(Ordering::Relaxed) != self.rx_tail.load(Ordering::Acquire)
    }

    /// The PHY is about to park for `event`: set its bit, then order that
    /// before the caller's re-check of the condition (pairs with the fence
    /// in `notify`).
    pub(crate) fn arm_wait(&self, event: u32) {
        self.waiting.fetch_or(event, Ordering::Relaxed);
        fence(Ordering::SeqCst);
    }

    /// The PHY no longer waits for `event`.
    pub(crate) fn disarm_wait(&self, event: u32) {
        self.waiting.fetch_and(!event, Ordering::Relaxed);
    }

    /// Drop every frame received so far (idle-RX discard).
    pub(crate) fn discard_rx(&self) {
        let tail = self.rx_tail.load(Ordering::Acquire);
        self.rx_head.store(tail, Ordering::Release);
    }

    /// Arm the TX result for a transmission about to start.
    pub(crate) fn begin_tx(&self) {
        self.tx_ack.store(0, Ordering::Relaxed);
        self.tx_state.store(TX_PENDING, Ordering::Release);
        self.counters.tx_started.fetch_add(1, Ordering::Relaxed);
    }

    /// The result of the transmission started by [`Self::begin_tx`], once
    /// the callbacks reported it.
    pub(crate) fn tx_outcome(&self) -> Option<TxOutcome> {
        let state = self.tx_state.load(Ordering::Acquire);
        match state & 0xff {
            TX_DONE => {
                let ack = self.tx_ack.load(Ordering::Relaxed);
                let [fc0, fc1, seq, _] = ack.to_le_bytes();
                Some(TxOutcome::Done(
                    (ack & ACK_PRESENT != 0).then_some([fc0, fc1, seq]),
                ))
            }
            TX_FAILED => Some(TxOutcome::Failed((state >> 8) & 0xff)),
            _ => None,
        }
    }

    pub(crate) fn tx_pending(&self) -> bool {
        self.tx_state.load(Ordering::Acquire) == TX_PENDING
    }

    pub(crate) fn end_tx(&self) {
        self.tx_state.store(TX_IDLE, Ordering::Release);
    }

    pub(crate) fn begin_ed(&self) {
        self.ed_state.store(ED_PENDING, Ordering::Release);
    }

    /// The ED result in dBm, once reported.
    pub(crate) fn ed_result(&self) -> Option<i8> {
        let state = self.ed_state.load(Ordering::Acquire);
        (state & 0xff == ED_DONE).then_some((state >> 8) as u8 as i8)
    }

    pub(crate) fn end_ed(&self) {
        self.ed_state.store(ED_IDLE, Ordering::Release);
    }
}

// ── callbacks ──────────────────────────────────────────────────────────

/// `rx_done_cb`: copy the frame, then return the driver's buffer.
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_rx_done")
)]
pub(crate) unsafe extern "C" fn on_rx_done(data: *mut u8, frame_info: *mut sys::FrameInfo) {
    if data.is_null() {
        return;
    }
    // SAFETY: ESP-IDF passes one of its receive buffers and its info.
    unsafe { SHARED.push_rx(data, frame_info) };
    // SAFETY: `data` is the buffer this callback received; the ring holds a
    // copy, so the driver may reuse it now.
    if unsafe { sys::esp_ieee802154_receive_handle_done(data) } != sys::ESP_OK {
        SHARED
            .counters
            .handle_done_failed
            .fetch_add(1, Ordering::Relaxed);
    }
}

/// `tx_done_cb`: record the ACK (if any), return its buffer, publish.
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_tx_done")
)]
pub(crate) unsafe extern "C" fn on_tx_done(
    frame: *const u8,
    ack: *const u8,
    _ack_frame_info: *mut sys::FrameInfo,
) {
    let mut ack_word = 0;
    if !ack.is_null() {
        // SAFETY: a driver receive buffer `[PHR, FC0, FC1, SEQ, ..]`; only
        // read past the PHR when the PHR says the octets are there.
        unsafe {
            if ack.read_volatile() & 0x7f >= 5 {
                ack_word = ACK_PRESENT
                    | u32::from(ack.add(1).read_volatile())
                    | u32::from(ack.add(2).read_volatile()) << 8
                    | u32::from(ack.add(3).read_volatile()) << 16;
            }
        }
        // SAFETY: the ACK occupies a driver receive buffer that must be
        // returned (`esp_ieee802154.h` `esp_ieee802154_transmit_done`).
        if unsafe { sys::esp_ieee802154_receive_handle_done(ack) } != sys::ESP_OK {
            SHARED
                .counters
                .handle_done_failed
                .fetch_add(1, Ordering::Relaxed);
        }
    }
    if frame != TX_FRAME.as_ptr().cast_const() {
        return;
    }
    SHARED.tx_ack.store(ack_word, Ordering::Relaxed);
    SHARED.complete_tx(TX_DONE);
    SHARED.counters.tx_done.fetch_add(1, Ordering::Relaxed);
}

/// `tx_failed_cb`.
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_tx_failed")
)]
pub(crate) unsafe extern "C" fn on_tx_failed(frame: *const u8, error: sys::TxError) {
    if frame != TX_FRAME.as_ptr().cast_const() {
        return;
    }
    SHARED.complete_tx(TX_FAILED | (error & 0xff) << 8);
    SHARED.counters.tx_failed.fetch_add(1, Ordering::Relaxed);
}

/// `ed_done_cb`: `power` in dBm.
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_ed_done")
)]
pub(crate) unsafe extern "C" fn on_ed_done(power: i8) {
    SHARED.complete_ed(power);
}

/// `rx_sfd_done_cb`: nothing to do (no RX time stamps without `timed-tx`).
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_rx_sfd")
)]
pub(crate) unsafe extern "C" fn on_rx_sfd_done() {}

/// `tx_sfd_done_cb`: nothing to do.
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_tx_sfd")
)]
pub(crate) unsafe extern "C" fn on_tx_sfd_done(_frame: *mut u8) {}

/// `enh_ack_generator_cb`: Zigbee PRO sends no 2015 frames, so no Enh-Ack is
/// generated; the driver then delivers the frame unacknowledged. (The weak
/// default would log from the interrupt.)
#[cfg_attr(
    any(target_arch = "riscv32", target_os = "espidf"),
    unsafe(link_section = ".iram1.zrs_idf_enh_ack")
)]
pub(crate) unsafe extern "C" fn on_enh_ack_generator(
    _frame: *mut u8,
    _frame_info: *mut sys::FrameInfo,
    _enhack_frame: *mut u8,
) -> sys::EspErr {
    sys::ESP_FAIL
}

/// The wake timer's callback (`esp_timer` task, task context; not an
/// interrupt callback, so neither IRAM nor bounded): wake the parked PHY.
pub(crate) unsafe extern "C" fn on_wake_timer(_arg: *mut c_void) {
    SHARED.waker.wake();
}

/// The callback list registered with `esp_ieee802154_event_callback_list_register`.
pub(crate) const CALLBACKS: sys::EventCallbacks = sys::EventCallbacks {
    rx_done_cb: Some(on_rx_done),
    rx_sfd_done_cb: Some(on_rx_sfd_done),
    tx_done_cb: Some(on_tx_done),
    tx_failed_cb: Some(on_tx_failed),
    tx_sfd_done_cb: Some(on_tx_sfd_done),
    ed_done_cb: Some(on_ed_done),
    enh_ack_generator_cb: Some(on_enh_ack_generator),
};

#[cfg(test)]
mod tests {
    use super::AtomicWaker;
    use crate::fake::Flag;
    use std::sync::Arc;
    use std::task::Waker;

    fn flag() -> (Arc<Flag>, Waker) {
        let flag = Arc::new(Flag::default());
        (flag.clone(), Waker::from(flag))
    }

    #[test]
    fn a_registered_waker_is_woken_once() {
        let slot = AtomicWaker::new();
        let (woken, waker) = flag();
        slot.wake();
        slot.register(&waker);
        assert!(!woken.take());
        slot.wake();
        assert!(woken.take());
        // Taken by the wake: a second wake finds nothing.
        slot.wake();
        assert!(!woken.take());
    }

    #[test]
    fn the_latest_registration_wins() {
        let slot = AtomicWaker::new();
        let (old, old_waker) = flag();
        let (new, new_waker) = flag();
        slot.register(&old_waker);
        slot.register(&new_waker);
        slot.wake();
        assert!(!old.take());
        assert!(new.take());
    }
}

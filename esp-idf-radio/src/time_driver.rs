//! `embassy-time` driver over ESP-IDF's `esp_timer` (feature `time-driver`).
//!
//! zigbee-rs's protocol crates and [`zigbee_mac::SoftMacCore`] need no
//! `embassy-time` at all: they use [`zigbee_mac::PlatformServices`]. This
//! crate's [`crate::IdfRadioPhy`] does, like the esp-hal ESP backend
//! (`embassy_time::Timer` for its receive/TX polling and
//! `PlatformServices::delay_micros`). An ESP-IDF application therefore needs
//! exactly one `embassy-time` driver: this one, or another (for example
//! esp-idf-svc's) with the feature off.
//!
//! - `now()` is `esp_timer_get_time()` (µs since boot, 64-bit, monotonic),
//!   so `TICK_HZ` must be 1 MHz.
//! - Wake-ups come from one `esp_timer` one-shot with `ESP_TIMER_TASK`
//!   dispatch: the callback runs in the `esp_timer` task (task context, not
//!   an interrupt), wakes every expired waker and re-arms for the next.
//! - Pending wake-ups live in a fixed [`QUEUE_LEN`]-entry table (no heap),
//!   protected by `critical-section` (the application provides the
//!   implementation, e.g. esp-idf-hal's). A waker already queued is updated
//!   in place; when the table is full, the entry that expires first is woken
//!   early and replaced, as embassy's generic queue does, so nothing is
//!   lost (an early wake-up only re-polls a future).
//!
//! Call [`init`] once, from task context, before the first timer is awaited:
//! it creates the `esp_timer` (ESP-IDF allocates it). Wake-ups scheduled
//! before `init` are kept and armed by it.

use core::cell::RefCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicPtr, Ordering};
use core::task::Waker;

use critical_section::Mutex;

use crate::sys;

/// Concurrent timers (pending `embassy_time::Timer`s across all tasks).
pub const QUEUE_LEN: usize = 16;

const _: () = assert!(
    embassy_time_driver::TICK_HZ == 1_000_000,
    "the esp_timer driver counts microseconds: embassy-time must use tick-hz-1_000_000"
);

/// Why [`init`] failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeDriverError(pub sys::EspErr);

struct Queue {
    entries: [Option<(u64, Waker)>; QUEUE_LEN],
}

impl Queue {
    const fn new() -> Self {
        Self {
            entries: [const { None }; QUEUE_LEN],
        }
    }

    /// Queue `waker` for `at`. Returns a waker to wake now (outside the
    /// critical section) when the table was full.
    fn schedule(&mut self, at: u64, waker: &Waker) -> Option<Waker> {
        if let Some((expires, _)) = self
            .entries
            .iter_mut()
            .flatten()
            .find(|(_, queued)| queued.will_wake(waker))
        {
            *expires = (*expires).min(at);
            return None;
        }
        if let Some(free) = self.entries.iter_mut().find(|entry| entry.is_none()) {
            *free = Some((at, waker.clone()));
            return None;
        }
        // Full: wake the entry that expires first now, reuse its slot.
        let soonest = self
            .entries
            .iter_mut()
            .min_by_key(|entry| entry.as_ref().map_or(u64::MAX, |(expires, _)| *expires))?;
        soonest
            .replace((at, waker.clone()))
            .map(|(_, evicted)| evicted)
    }

    /// Move the wakers expired at `now` into `expired`; returns the next
    /// expiry (`u64::MAX`: none).
    fn take_expired(&mut self, now: u64, expired: &mut [Option<Waker>; QUEUE_LEN]) -> u64 {
        let mut next = u64::MAX;
        for (entry, out) in self.entries.iter_mut().zip(expired.iter_mut()) {
            match entry {
                Some((expires, _)) if *expires <= now => {
                    *out = entry.take().map(|(_, waker)| waker);
                }
                Some((expires, _)) => next = next.min(*expires),
                None => {}
            }
        }
        next
    }

    fn next_expiry(&self) -> u64 {
        self.entries
            .iter()
            .flatten()
            .map(|(expires, _)| *expires)
            .min()
            .unwrap_or(u64::MAX)
    }
}

struct IdfTimeDriver {
    queue: Mutex<RefCell<Queue>>,
}

static TIMER: AtomicPtr<c_void> = AtomicPtr::new(core::ptr::null_mut());

embassy_time_driver::time_driver_impl!(static DRIVER: IdfTimeDriver = IdfTimeDriver {
    queue: Mutex::new(RefCell::new(Queue::new())),
});

fn now_us() -> u64 {
    // SAFETY: plain read of the ESP-IDF system timer; never negative.
    unsafe { sys::esp_timer_get_time() }.max(0) as u64
}

/// (Re)arm the one-shot for `next` (`u64::MAX`: disarm). Called inside the
/// critical section, so arming is serialised with queue updates.
fn arm(next: u64) {
    let timer = TIMER.load(Ordering::Acquire);
    if timer.is_null() {
        return;
    }
    // SAFETY: `timer` was created by `init` and is never deleted. Stopping a
    // timer that is not running returns ESP_ERR_INVALID_STATE, ignored.
    unsafe {
        let _ = sys::esp_timer_stop(timer);
        if next != u64::MAX {
            let delay = next.saturating_sub(now_us());
            // A failure would leave a waker unwoken: it cannot happen for a
            // valid, stopped timer (esp_timer.h: INVALID_ARG/STATE only).
            let result = sys::esp_timer_start_once(timer, delay);
            debug_assert_eq!(result, sys::ESP_OK);
        }
    }
}

/// `esp_timer` callback (esp_timer task): wake what expired, re-arm.
unsafe extern "C" fn on_alarm(_arg: *mut c_void) {
    let mut expired = [const { None }; QUEUE_LEN];
    critical_section::with(|cs| {
        let next = DRIVER
            .queue
            .borrow_ref_mut(cs)
            .take_expired(now_us(), &mut expired);
        arm(next);
    });
    for waker in expired.into_iter().flatten() {
        waker.wake();
    }
}

impl embassy_time_driver::Driver for IdfTimeDriver {
    fn now(&self) -> u64 {
        now_us()
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        let evicted = critical_section::with(|cs| {
            let mut queue = self.queue.borrow_ref_mut(cs);
            let evicted = queue.schedule(at, waker);
            arm(queue.next_expiry());
            evicted
        });
        if let Some(waker) = evicted {
            waker.wake();
        }
    }
}

/// Create the driver's `esp_timer` and arm it for anything already queued.
/// Idempotent; call from task context before awaiting the first timer.
pub fn init() -> Result<(), TimeDriverError> {
    if !TIMER.load(Ordering::Acquire).is_null() {
        return Ok(());
    }
    let args = sys::EspTimerCreateArgs {
        callback: Some(on_alarm),
        arg: core::ptr::null_mut(),
        dispatch_method: sys::ESP_TIMER_TASK,
        name: c"zrs-time".as_ptr(),
        skip_unhandled_events: false,
    };
    let mut handle: sys::EspTimerHandle = core::ptr::null_mut();
    // SAFETY: valid arguments; ESP-IDF copies them (the name is static).
    let result = unsafe { sys::esp_timer_create(&args, &mut handle) };
    if result != sys::ESP_OK || handle.is_null() {
        return Err(TimeDriverError(result));
    }
    if TIMER
        .compare_exchange(
            core::ptr::null_mut(),
            handle,
            Ordering::AcqRel,
            Ordering::Acquire,
        )
        .is_err()
    {
        // A concurrent `init` won; this extra timer is never started.
        return Ok(());
    }
    critical_section::with(|cs| arm(DRIVER.queue.borrow_ref(cs).next_expiry()));
    Ok(())
}

#[cfg(test)]
pub(crate) mod test_support {
    use super::*;

    /// Drop every queued waker (between tests).
    pub(crate) fn clear_queue() {
        critical_section::with(|cs| *DRIVER.queue.borrow_ref_mut(cs) = Queue::new());
    }

    /// Run the alarm callback as the esp_timer task would.
    pub(crate) fn fire_alarm() {
        // SAFETY: the callback ignores its argument.
        unsafe { on_alarm(core::ptr::null_mut()) };
    }

    pub(crate) fn queued() -> usize {
        critical_section::with(|cs| DRIVER.queue.borrow_ref(cs).entries.iter().flatten().count())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering as StdOrdering};
    use std::task::Wake;

    struct CountingWaker(AtomicUsize);

    impl Wake for CountingWaker {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, StdOrdering::SeqCst);
        }
        fn wake_by_ref(self: &Arc<Self>) {
            self.0.fetch_add(1, StdOrdering::SeqCst);
        }
    }

    fn counting() -> (Arc<CountingWaker>, Waker) {
        let counter = Arc::new(CountingWaker(AtomicUsize::new(0)));
        (counter.clone(), Waker::from(counter))
    }

    #[test]
    fn schedules_the_earliest_wake_and_wakes_at_expiry() {
        let _env = fake::Env::new();
        init().unwrap();
        fake::set_time(1_000);
        let (early, early_waker) = counting();
        let (late, late_waker) = counting();
        embassy_time_driver::schedule_wake(5_000, &late_waker);
        assert_eq!(fake::timer_armed_at(), Some(5_000));
        embassy_time_driver::schedule_wake(2_000, &early_waker);
        assert_eq!(fake::timer_armed_at(), Some(2_000));
        // The same waker again: updated in place, never queued twice.
        embassy_time_driver::schedule_wake(3_000, &early_waker);
        assert_eq!(test_support::queued(), 2);

        fake::advance_to_alarm();
        assert_eq!(early.0.load(StdOrdering::SeqCst), 1);
        assert_eq!(late.0.load(StdOrdering::SeqCst), 0);
        assert_eq!(fake::timer_armed_at(), Some(5_000));
        fake::advance_to_alarm();
        assert_eq!(late.0.load(StdOrdering::SeqCst), 1);
        assert_eq!(fake::timer_armed_at(), None);
        assert_eq!(embassy_time_driver::now(), 5_000);
    }

    #[test]
    fn a_full_queue_wakes_the_soonest_entry_early_instead_of_losing_one() {
        let _env = fake::Env::new();
        init().unwrap();
        let wakers: Vec<_> = (0..QUEUE_LEN).map(|_| counting()).collect();
        for (index, (_, waker)) in wakers.iter().enumerate() {
            embassy_time_driver::schedule_wake(10_000 + index as u64, waker);
        }
        let (extra, extra_waker) = counting();
        embassy_time_driver::schedule_wake(50_000, &extra_waker);
        // The soonest (10_000) was woken early; the new one is queued.
        assert_eq!(wakers[0].0.0.load(StdOrdering::SeqCst), 1);
        assert_eq!(test_support::queued(), QUEUE_LEN);
        fake::set_time(60_000);
        test_support::fire_alarm();
        assert_eq!(extra.0.load(StdOrdering::SeqCst), 1);
        assert!(
            wakers[1..]
                .iter()
                .all(|(count, _)| count.0.load(StdOrdering::SeqCst) == 1)
        );
        assert_eq!(test_support::queued(), 0);
    }

    #[test]
    fn a_past_deadline_fires_at_once() {
        let _env = fake::Env::new();
        init().unwrap();
        fake::set_time(9_000);
        let (count, waker) = counting();
        embassy_time_driver::schedule_wake(100, &waker);
        // Armed with a zero delay (start_once is relative).
        assert_eq!(fake::timer_armed_at(), Some(9_000));
        fake::advance_to_alarm();
        assert_eq!(count.0.load(StdOrdering::SeqCst), 1);
    }
}

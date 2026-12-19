//! Host-link wake-up of an idle receive wait (`host-wake`).
//!
//! A network co-processor services its host link between stack steps, and
//! an idle step spends almost all of its time in one bounded receive wait
//! ([`ZigbeeDevice::receive_timeout`](crate::ZigbeeDevice::receive_timeout)).
//! Without a wake-up, that wait's length is also the latency the host sees,
//! so NCPs used to keep it at about 2 ms and step the stack hundreds of
//! times a second while idle.
//!
//! With this module the host transport ends the wait instead:
//!
//! * the transport's receive interrupt, an in-process pipe's bell or another
//!   thread calls [`signal`] when host bytes arrive;
//! * a pending data-indication wait then completes at once as an ordinary
//!   "slice over" (`MacError::NoData`), and the NCP loop services the host;
//! * the loop calls [`clear`] before it reads the transport, so bytes that
//!   arrive after that read signal again (no wake-up is lost).
//!
//! The host link's own deadlines (a delayed ACK, a retransmission, a
//! keepalive) bound the window separately, per device
//! (`router_app` `limit_next_wait`).
//!
//! Only the data-indication wait between the two parent-command servicing
//! batches is ended, above the PHY: the MAC's own windows (an ACK wait, a
//! poll response, an association response) and parent servicing are never
//! cut, and a MAC backend whose wait is not safe to drop
//! ([`MacDriver::data_indication_wait_cancel_safe`]) always runs its window
//! to the end. The receive window can then be long (tens of milliseconds)
//! without adding host latency.
//!
//! Like [`host_passthrough`](crate::host_passthrough), this is a
//! process-wide singleton: an NCP image composes exactly one Zigbee device.
//!
//! [`MacDriver::data_indication_wait_cancel_safe`]: zigbee_mac::MacDriver::data_indication_wait_cancel_safe

use core::cell::RefCell;
use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll, Waker};

use critical_section::Mutex;
use zigbee_mac::{MacError, McpsDataIndication};

struct State {
    /// Host bytes arrived since the last [`clear`].
    signalled: bool,
    /// The task waiting in a receive window.
    waker: Option<Waker>,
}

static STATE: Mutex<RefCell<State>> = Mutex::new(RefCell::new(State {
    signalled: false,
    waker: None,
}));

/// Host bytes arrived: end the current (or next) idle receive wait at once.
///
/// Callable from any context: an interrupt handler, another thread, the
/// pipe's bell. Bounded work (one critical section and one waker call).
pub fn signal() {
    let waker = critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        state.signalled = true;
        state.waker.take()
    });
    if let Some(waker) = waker {
        waker.wake();
    }
}

/// Forget earlier signals. The NCP loop calls this right before it reads
/// the host transport: what arrives after the read signals again.
pub fn clear() {
    critical_section::with(|cs| STATE.borrow_ref_mut(cs).signalled = false);
}

/// Whether a signal is pending (since the last [`clear`]).
pub fn pending() -> bool {
    critical_section::with(|cs| STATE.borrow_ref(cs).signalled)
}

/// Ready once signalled; otherwise the current task is woken by [`signal`].
fn poll_signalled(cx: &mut Context<'_>) -> Poll<()> {
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        if state.signalled {
            return Poll::Ready(());
        }
        match &state.waker {
            Some(waker) if waker.will_wake(cx.waker()) => {}
            _ => state.waker = Some(cx.waker().clone()),
        }
        Poll::Pending
    })
}

/// A receive wait that a [`signal`] ends early (when `enabled`).
///
/// The wait is polled first, so a frame that is already queued is still
/// returned; only a wait that is pending on the radio is dropped, and then
/// completes as `Err(MacError::NoData)`, the normal end of a window.
pub(crate) struct UntilSignalled<F> {
    wait: F,
    enabled: bool,
}

impl<F> UntilSignalled<F> {
    pub(crate) const fn new(wait: F, enabled: bool) -> Self {
        Self { wait, enabled }
    }
}

impl<F> Future for UntilSignalled<F>
where
    F: Future<Output = Result<McpsDataIndication, MacError>>,
{
    type Output = F::Output;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // SAFETY: `wait` is structurally pinned (never moved out of `self`);
        // `enabled` is plain data.
        let this = unsafe { self.get_unchecked_mut() };
        let wait = unsafe { Pin::new_unchecked(&mut this.wait) };
        if let Poll::Ready(result) = wait.poll(cx) {
            return Poll::Ready(result);
        }
        if this.enabled && poll_signalled(cx).is_ready() {
            return Poll::Ready(Err(MacError::NoData));
        }
        Poll::Pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex as StdMutex;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::task::Wake;

    /// The module is a process-wide singleton: these tests take turns.
    static SERIAL: StdMutex<()> = StdMutex::new(());

    struct Count(AtomicUsize);

    impl Wake for Count {
        fn wake(self: std::sync::Arc<Self>) {
            self.0.fetch_add(1, Ordering::SeqCst);
        }
    }

    /// A wait that never completes on its own, counting its polls.
    struct Forever<'a>(&'a AtomicUsize);

    impl Future for Forever<'_> {
        type Output = Result<McpsDataIndication, MacError>;
        fn poll(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<Self::Output> {
            self.0.fetch_add(1, Ordering::SeqCst);
            Poll::Pending
        }
    }

    fn reset() {
        clear();
        critical_section::with(|cs| STATE.borrow_ref_mut(cs).waker = None);
    }

    #[test]
    fn a_signal_ends_a_pending_wait_as_no_data_and_wakes_the_task() {
        let _serial = SERIAL.lock().unwrap();
        reset();
        let counter = std::sync::Arc::new(Count(AtomicUsize::new(0)));
        let waker = Waker::from(counter.clone());
        let mut cx = Context::from_waker(&waker);
        let polls = AtomicUsize::new(0);
        let mut wait = core::pin::pin!(UntilSignalled::new(Forever(&polls), true));
        assert!(wait.as_mut().poll(&mut cx).is_pending());
        assert!(!pending());

        signal();
        assert_eq!(
            counter.0.load(Ordering::SeqCst),
            1,
            "the waiting task is woken"
        );
        assert!(matches!(
            wait.as_mut().poll(&mut cx),
            Poll::Ready(Err(MacError::NoData))
        ));
        assert_eq!(
            polls.load(Ordering::SeqCst),
            2,
            "the radio wait is polled first"
        );

        // Still signalled until the owner reads the transport.
        let mut next = core::pin::pin!(UntilSignalled::new(Forever(&polls), true));
        assert!(next.as_mut().poll(&mut cx).is_ready());
        clear();
        let mut after = core::pin::pin!(UntilSignalled::new(Forever(&polls), true));
        assert!(after.as_mut().poll(&mut cx).is_pending());
        reset();
    }

    #[test]
    fn a_disabled_wait_or_a_completed_frame_ignores_the_signal() {
        let _serial = SERIAL.lock().unwrap();
        reset();
        let waker = Waker::from(std::sync::Arc::new(Count(AtomicUsize::new(0))));
        let mut cx = Context::from_waker(&waker);
        signal();
        let polls = AtomicUsize::new(0);
        let mut wait = core::pin::pin!(UntilSignalled::new(Forever(&polls), false));
        assert!(wait.as_mut().poll(&mut cx).is_pending());

        let frame = core::future::ready(Ok(McpsDataIndication {
            src_address: zigbee_types::MacAddress::Short(
                zigbee_types::PanId(1),
                zigbee_types::ShortAddress(2),
            ),
            dst_address: zigbee_types::MacAddress::Short(
                zigbee_types::PanId(1),
                zigbee_types::ShortAddress(0),
            ),
            lqi: 0,
            payload: zigbee_mac::primitives::MacFrame::new(),
            security_use: false,
        }));
        let mut received = core::pin::pin!(UntilSignalled::new(frame, true));
        assert!(matches!(
            received.as_mut().poll(&mut cx),
            Poll::Ready(Ok(_))
        ));
        reset();
    }
}

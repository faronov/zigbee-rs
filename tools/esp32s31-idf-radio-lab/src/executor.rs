//! A single-thread `block_on` for the async `RadioPhy`: polls the future,
//! parks the thread while it is pending. `esp_idf_radio::time_driver`'s
//! `esp_timer` callback (the `esp_timer` task) wakes it through the waker,
//! which unparks this thread.

use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::thread::{self, Thread};

struct Unpark(Thread);

impl Wake for Unpark {
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.0.unpark();
    }
}

/// Runs futures on the thread that created it.
pub struct Executor {
    waker: Waker,
}

impl Executor {
    pub fn new() -> Self {
        Self {
            waker: Waker::from(Arc::new(Unpark(thread::current()))),
        }
    }

    pub fn block_on<F: Future>(&self, future: F) -> F::Output {
        let mut future = pin!(future);
        let mut context = Context::from_waker(&self.waker);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
            // A wake before the park makes it return at once.
            thread::park();
        }
    }
}

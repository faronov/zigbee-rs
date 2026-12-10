//! The NCP loop, platform-independent: service the host link, run the
//! queued stack operations, step the stack once the host has started it
//! (`NWK_INIT`/`NWK_FORM`), and idle until the next deadline otherwise.
//!
//! [`NcpLoop`] borrows the parts the composition root owns (the [`Ncp`],
//! the host transport, the coordinator port, the product platform and the
//! log ring); the platform-specific behaviour comes in through
//! [`NcpHooks`]: per-pass diagnostics and fault checks, carrying out a
//! [`PlatformRequest`] (reboot), and how to idle (timer, wait for an
//! interrupt, sleep a thread). [`NcpClock`] is the monotonic time base.
//!
//! Stopping: a hook ends the loop by returning
//! `ControlFlow::Break(stop)`, and [`NcpLoop::run`] returns `stop`. The NCP
//! images reset the chip inside the hook instead (their
//! [`NcpHooks::Stop`] is `Infallible`); an NCP running as a task of a
//! larger firmware stops on `SYS_RESET`, tears its composition down
//! ([`crate::setup::compose_scoped`]) and composes a new one with a new
//! [`Ncp`].
//!
//! The transport is any [`HostTransport`]: a UART or USB byte stream on the
//! NCP images, or an in-memory pipe when the host runs in the same
//! firmware (no serial link; the host side speaks ZRHP over the other end
//! of the pipe).

use core::marker::PhantomData;
use core::ops::ControlFlow;

use crate::log_ring::LogRing;
use crate::ncp::{Ncp, PlatformRequest};
use crate::platform::NcpPlatform;
use crate::tc::{TcApp, TcPort};
use crate::transport::HostTransport;

/// The monotonic time base of the NCP loop and the log ring. Static
/// functions, so every call is direct (the stack gates follow direct calls
/// only).
pub trait NcpClock {
    /// Microseconds since boot.
    fn now_us() -> u64;
    /// Milliseconds since boot, wrapping (log and indication timestamps).
    fn now_ms() -> u32 {
        (Self::now_us() / 1_000) as u32
    }
}

/// Platform behaviour of the NCP loop. `L` is the [`NcpLoop`] it runs in,
/// so a hook can reach the host link, the port and the platform.
#[allow(async_fn_in_trait)]
pub trait NcpHooks<L> {
    /// What [`NcpLoop::run`] returns when a hook stops it
    /// (`core::convert::Infallible` for a loop that never stops).
    type Stop;

    /// Top of every pass, before the host link is serviced: diagnostics,
    /// fault checks, trial windows. `Break` stops the loop. Default:
    /// nothing.
    fn poll(&mut self, _ncp: &mut L) -> ControlFlow<Self::Stop> {
        ControlFlow::Continue(())
    }

    /// The NCP asks for `request` (`SYS_RESET`); its response has been
    /// handed to the transport. Carry it out: reboot (does not return), or
    /// `Break` to stop the loop so the caller can tear the NCP down and
    /// start a new one. On `Continue` the request is handed out again on
    /// the next pass.
    async fn request(&mut self, ncp: &mut L, request: PlatformRequest) -> ControlFlow<Self::Stop>;

    /// Nothing to do: wait at most `max_us` (100 µs ..= 1 ms, earlier when
    /// a link deadline is due). Returning early (on any interrupt) is fine;
    /// the transport is polled again at once.
    async fn idle(&mut self, max_us: u64);
}

/// The body of [`NcpLoop::pass`], shared with [`NcpLoop::run`]; a hook's
/// `Break(stop)` returns `$stop(stop)`.
macro_rules! pass {
    ($loop:ident, $hooks:ident, $stop:expr) => {{
        if let ControlFlow::Break(stop) = $hooks.poll(&mut *$loop) {
            return $stop(stop);
        }
        if let Some(request) = $loop.service()
            && let ControlFlow::Break(stop) = $hooks.request(&mut *$loop, request).await
        {
            return $stop(stop);
        }
        while $loop
            .ncp
            .drive_with($loop.port, $loop.platform, K::now_us)
            .await
        {
            // A request that becomes due here is handed out again at the
            // next pass's service.
            let _ = $loop.service();
        }
        let dropped = zigbee_runtime::host_passthrough::take_dropped();
        if dropped != 0 {
            $loop.ncp.note_indications_dropped(dropped);
        }
        if $loop.port.running() {
            // Bounded by the product policy's receive slice.
            if let Err(error) = $loop.port.step().await {
                log::error!("stack step failed: {:?}", error);
            }
        } else {
            let until = $loop
                .ncp
                .next_deadline()
                .map_or(1_000, |at| at.saturating_sub(K::now_us()));
            $hooks.idle(until.clamp(100, 1_000)).await;
        }
    }};
}

/// The NCP loop's view of the composed NCP (see the module documentation).
pub struct NcpLoop<'r, const LOG_N: usize, T, A: TcApp, P, K> {
    pub ncp: &'r mut Ncp<LOG_N>,
    pub host: &'r mut T,
    pub port: &'r mut TcPort<A>,
    pub platform: &'r mut P,
    pub log: &'r LogRing<LOG_N>,
    clock: PhantomData<fn() -> K>,
}

impl<'r, const LOG_N: usize, T, A, P, K> NcpLoop<'r, LOG_N, T, A, P, K>
where
    T: HostTransport,
    A: TcApp,
    P: NcpPlatform,
    K: NcpClock,
{
    pub fn new(
        ncp: &'r mut Ncp<LOG_N>,
        host: &'r mut T,
        port: &'r mut TcPort<A>,
        platform: &'r mut P,
        log: &'r LogRing<LOG_N>,
    ) -> Self {
        Self {
            ncp,
            host,
            port,
            platform,
            log,
            clock: PhantomData,
        }
    }

    /// One non-blocking pass over the host link (receive, dispatch,
    /// transmit), as [`Ncp::service_with`].
    pub fn service(&mut self) -> Option<PlatformRequest> {
        self.ncp
            .service_with(K::now_us(), self.host, self.port, self.platform, self.log)
    }

    /// One pass of the loop: [`NcpHooks::poll`], the host link (a due
    /// request goes to [`NcpHooks::request`]), every queued stack operation
    /// with the link serviced after each, then one bounded stack step when
    /// the stack runs, or [`NcpHooks::idle`] until the next link deadline
    /// (at most 1 ms) when it does not. `Break` when a hook stopped it.
    pub async fn pass<H: NcpHooks<Self>>(&mut self, hooks: &mut H) -> ControlFlow<H::Stop> {
        pass!(self, hooks, ControlFlow::Break);
        ControlFlow::Continue(())
    }

    /// [`Self::pass`] until a hook stops the loop; returns the hook's
    /// value (never, for `Stop = Infallible`). The pass is expanded in this
    /// future rather than awaited as a nested one: the root future is on
    /// every stack chain of the NCP loop and lives in the executor's frame.
    pub async fn run<H: NcpHooks<Self>>(mut self, hooks: &mut H) -> H::Stop {
        let this = &mut self;
        loop {
            pass!(this, hooks, core::convert::identity);
        }
    }
}

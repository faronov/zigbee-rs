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
//! Status indication: a product with a status light sets
//! [`NcpHooks::STATUS`]; the loop then derives the [`NcpStatus`] after the
//! host link and the queued operations of every pass and reports changes
//! ([`NcpHooks::status`]) and radio activity ([`NcpHooks::radio_activity`],
//! from [`NcpPlatform::radio_frames`]). Without it the loop reads nothing.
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
use crate::port::CoordinatorPort;
use crate::stack_health::{Action, StackHealth};
use crate::status::NcpStatus;
use crate::tc::{TcApp, TcPort};
use crate::transport::HostTransport;
use router_app::RouterAppError;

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

    /// Whether the host transport calls [`crate::host_wake::signal`] when
    /// host bytes arrive (an in-process pipe's bell, a receive interrupt).
    /// Then an idle stack step's receive window lasts until its next
    /// maintenance or the host link's next deadline. `false` (default): the
    /// loop services the host at least every [`HOST_POLL_US`] while the
    /// stack idles, as with the 2 ms slice of a busy one.
    const HOST_WAKE: bool = false;

    /// Whether this product shows the NCP status ([`Self::status`],
    /// [`Self::radio_activity`]). `false` (default): the loop derives no
    /// status and reads no radio counter.
    const STATUS: bool = false;

    /// The NCP status changed (also reported at the first pass). Called
    /// from the loop, after the host link and the queued operations of a
    /// pass; must not block. Render time-based patterns (a blink) from
    /// [`Self::poll`]. Default: nothing.
    fn status(&mut self, _status: NcpStatus) {}

    /// The platform's radio frame counter ([`NcpPlatform::radio_frames`])
    /// moved since the last pass: at least one frame was received or
    /// transmitted. Same context as [`Self::status`]. Default: nothing.
    fn radio_activity(&mut self) {}
}

/// Longest idle receive window of a loop whose host transport does not
/// signal [`crate::host_wake`] ([`NcpHooks::HOST_WAKE`] `false`): the host
/// link is serviced at least this often (ZRHP `ack_delay` 1 ms, spec 5.8).
pub const HOST_POLL_US: u64 = 2_000;

/// The body of [`NcpLoop::pass`], shared with [`NcpLoop::run`]; a hook's
/// `Break(stop)` returns `$stop(stop)`.
macro_rules! pass {
    ($loop:ident, $hooks:ident, $stop:expr) => {{
        // Before anything this pass looks at (the hooks' reset requests, the
        // transport): whatever arrives after it signals again (`host_wake`),
        // and ends the coming receive window.
        zigbee_runtime::host_wake::clear();
        if let ControlFlow::Break(stop) = $hooks.poll(&mut *$loop) {
            return $stop(stop);
        }
        if let Some(request) = $loop.service()
            && let ControlFlow::Break(stop) = $hooks.request(&mut *$loop, request).await
        {
            return $stop(stop);
        }
        let mut drove = false;
        while $loop
            .ncp
            .drive_with($loop.port, $loop.platform, K::now_us)
            .await
        {
            drove = true;
            // A request that becomes due here is handed out again at the
            // next pass's service.
            let _ = $loop.service();
        }
        // A host request or a queued operation may have changed the stack
        // outside its step: the step runs its maintenance.
        if $loop.ncp.take_host_activity() || drove {
            $loop.port.note_activity();
        }
        if H::STATUS {
            $loop.indicate($hooks);
        }
        let dropped = zigbee_runtime::host_passthrough::take_dropped();
        if dropped != 0 {
            $loop.ncp.note_indications_dropped(dropped);
        }
        if $loop.port.running() {
            // Bounded by the product policy's receive slice (a step with
            // work), by the host link's next deadline and, without a host
            // wake-up, by how often the link must be serviced; with one,
            // host bytes end an idle window early.
            let deadline = $loop
                .ncp
                .next_deadline()
                .map(|at| at.saturating_sub(K::now_us()));
            // A frame the transport took only in part (USB: 64 bytes per
            // write), a burst not yet ended, or bytes still in its transmit
            // ring: nothing signals when it can take more, so the host link
            // is serviced every `HOST_POLL_US` until the output drained.
            let flushing = $loop.ncp.tx_flush_pending() || $loop.host.tx_backlog() != 0;
            let limit = if H::HOST_WAKE && !flushing {
                deadline
            } else {
                Some(deadline.map_or(HOST_POLL_US, |us| us.min(HOST_POLL_US)))
            }
            .map(|us| us.min(u64::from(u32::MAX)) as u32);
            $loop.port.limit_next_wait(limit);
            let result = $loop.port.step().await;
            $loop.stack_stepped(result);
        } else {
            $loop.health = StackHealth::new();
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
    /// Last status reported to [`NcpHooks::status`].
    status: Option<NcpStatus>,
    health: StackHealth,
    /// [`NcpPlatform::radio_frames`] at the last pass.
    radio_frames: Option<u32>,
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
            status: None,
            health: StackHealth::new(),
            radio_frames: None,
            clock: PhantomData,
        }
    }

    /// The status the NCP is in now (see [`crate::status`]).
    pub fn status(&self) -> NcpStatus {
        NcpStatus::derive(
            self.ncp.host_ready(),
            self.port.state(),
            self.port.permit_join_remaining_s(),
        )
    }

    /// Report a status change and radio activity to `hooks`
    /// ([`NcpHooks::STATUS`]).
    fn indicate<H: NcpHooks<Self>>(&mut self, hooks: &mut H) {
        let status = self.status();
        if self.status != Some(status) {
            self.status = Some(status);
            hooks.status(status);
        }
        if let Some(frames) = self.platform.radio_frames() {
            if self.radio_frames.is_some_and(|seen| seen != frames) {
                hooks.radio_activity();
            }
            self.radio_frames = Some(frames);
        }
    }

    /// Log a failed step (once a second), and tell the host about a stack
    /// that keeps failing, at last with a restart ([`StackHealth`]).
    fn stack_stepped(&mut self, result: Result<(), RouterAppError>) {
        let now_us = K::now_us();
        let step = self.port.last_step();
        let Err(error) = result else {
            self.health.succeeded(step, now_us);
            return;
        };
        let (log, action) = self.health.failed(
            step,
            now_us,
            self.ncp.host_ready(),
            self.ncp.transfer_open(now_us),
        );
        if log {
            log::error!("stack step failed: {:?}", error);
        }
        match action {
            Some(Action::Warn(failing)) => self.ncp.note_stack_failing(failing),
            Some(Action::Restart(failing)) => self.ncp.restart_failed_stack(failing, now_us),
            None => {}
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

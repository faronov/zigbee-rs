//! When a stack whose steps keep failing is reported, and restarted.
//!
//! One failed step is ordinary (a flash write that failed once), and the next
//! one may well repair it. An error that comes back at every step leaves an
//! NCP that answers its host and does nothing else, so after [`WARN_AFTER_MS`]
//! the host is told, and after [`RESTART_AFTER_MS`] the NCP restarts, at most
//! once in that time. The network and every store stay.
//!
//! The restart waits while the host transfers a firmware image or a restore:
//! that may be the repair, and it takes longer than the time between two
//! restarts.

/// Failing for this long is reported (`EVT_STACK_FAILING`).
pub const WARN_AFTER_MS: u32 = 10_000;
/// Failing for this long ends in `EVT_FATAL` and a restart.
pub const RESTART_AFTER_MS: u32 = 60_000;
/// No warning and no restart before this many failures: a rare kind of work
/// that failed once must not count as failing until it is due again.
const MIN_FAILURES: u32 = 5;
/// Steps without a failure for this long did all the periodic work again (the
/// longest period of a joined stack's step is the Trust Center's second).
const RECOVERED_AFTER_US: u64 = 10_000_000;
const LOG_PERIOD_US: u64 = 1_000_000;
/// A transfer the host has not gone on with for this long is abandoned.
const ABANDONED_AFTER_US: u64 = 600_000_000;

/// Whether a transfer whose last request came at `last_us` still goes on.
pub(crate) fn goes_on(last_us: u64, now_us: u64) -> bool {
    now_us.saturating_sub(last_us) < ABANDONED_AFTER_US
}

/// What one step did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// It only waited for a frame.
    pub idle: bool,
    /// It received a frame.
    pub received: bool,
}

/// How long, and how often, the stack failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Failing {
    pub since_ms: u32,
    pub failures: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Action {
    Warn(Failing),
    Restart(Failing),
}

/// The failures since the work that failed last succeeded.
#[derive(Debug, Clone, Copy)]
pub(crate) struct StackHealth {
    /// 0: not failing.
    failures: u32,
    first_us: u64,
    last_us: u64,
    logged_us: u64,
    /// Every failed step had received a frame.
    on_frames: bool,
    warned: bool,
}

impl StackHealth {
    pub(crate) const fn new() -> Self {
        Self {
            failures: 0,
            first_us: 0,
            last_us: 0,
            logged_us: 0,
            on_frames: true,
            warned: false,
        }
    }

    /// A step that succeeded ends the failure only when it did the work that
    /// failed: a frame for a failure on frames; otherwise the periodic work,
    /// which a stretch of steps without a failure is sure to contain.
    pub(crate) fn succeeded(&mut self, step: Step, now_us: u64) {
        let recovered = if self.on_frames {
            step.received
        } else {
            !step.idle && now_us.saturating_sub(self.last_us) >= RECOVERED_AFTER_US
        };
        if self.failures != 0 && recovered {
            *self = Self::new();
        }
    }

    /// Whether to log this failure, and what to do about it. Without a
    /// `host` there is no restart: the network would stay down until one
    /// starts it. Nor is there one during a `transfer`.
    pub(crate) fn failed(
        &mut self,
        step: Step,
        now_us: u64,
        host: bool,
        transfer: bool,
    ) -> (bool, Option<Action>) {
        if self.failures == 0 {
            self.first_us = now_us;
        }
        self.failures = self.failures.saturating_add(1);
        self.last_us = now_us;
        self.on_frames &= step.received;
        let log = self.failures == 1 || now_us.saturating_sub(self.logged_us) >= LOG_PERIOD_US;
        if log {
            self.logged_us = now_us;
        }
        let since_ms = u32::try_from(now_us.saturating_sub(self.first_us) / 1_000);
        let failing = Failing {
            since_ms: since_ms.unwrap_or(u32::MAX),
            failures: self.failures,
        };
        let action = if self.failures < MIN_FAILURES || !host {
            None
        } else if failing.since_ms >= RESTART_AFTER_MS && !transfer {
            Some(Action::Restart(failing))
        } else if failing.since_ms >= WARN_AFTER_MS && !self.warned {
            self.warned = true;
            Some(Action::Warn(failing))
        } else {
            None
        };
        (log, action)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000;
    const FRAME: Step = Step {
        idle: false,
        received: true,
    };
    const WORK: Step = Step {
        idle: false,
        received: false,
    };
    const IDLE: Step = Step {
        idle: true,
        received: false,
    };

    /// `failing` every second, `between` succeeding half a second later.
    fn run(failing: Step, between: Option<Step>, seconds: u64) -> std::vec::Vec<(u64, Action)> {
        let mut health = StackHealth::new();
        let mut actions = std::vec::Vec::new();
        for second in 0..=seconds {
            if let (_, Some(action)) = health.failed(failing, second * S, true, false) {
                actions.push((second, action));
            }
            if let Some(step) = between {
                health.succeeded(step, second * S + S / 2);
            }
        }
        actions
    }

    #[test]
    fn a_lasting_failure_is_reported_once_and_restarts_once_due() {
        let actions = run(WORK, None, 60);
        assert!(matches!(
            actions[..],
            [
                (
                    10,
                    Action::Warn(Failing {
                        since_ms: 10_000,
                        failures: 11
                    })
                ),
                (
                    60,
                    Action::Restart(Failing {
                        since_ms: 60_000,
                        failures: 61
                    })
                )
            ]
        ));
    }

    #[test]
    fn only_the_work_that_failed_ends_the_failure() {
        // The periodic work fails, frames go on being handled.
        assert_eq!(run(WORK, Some(FRAME), 60).len(), 2);
        assert_eq!(run(WORK, Some(IDLE), 60).len(), 2);
        assert_eq!(run(FRAME, Some(IDLE), 60).len(), 2);
        assert_eq!(run(FRAME, Some(WORK), 60).len(), 2);
        // One device's frame fails, the others' do not.
        assert_eq!(run(FRAME, Some(FRAME), 600), []);
    }

    #[test]
    fn a_recovered_stack_starts_a_new_count() {
        let mut health = StackHealth::new();
        for second in 0..50 {
            health.failed(WORK, second * S, true, false);
        }
        health.succeeded(WORK, 58 * S);
        assert!(health.failed(WORK, 58 * S, true, false).1.is_none());
        health.succeeded(WORK, 68 * S);
        for second in 70..79 {
            assert!(health.failed(WORK, second * S, true, false).1.is_none());
        }
    }

    #[test]
    fn rare_failures_and_a_missing_host_do_not_restart() {
        let mut health = StackHealth::new();
        for hour in 0..4 {
            assert_eq!(health.failed(FRAME, hour * 3_600 * S, true, false).1, None);
        }
        let mut health = StackHealth::new();
        for second in 0..600 {
            assert_eq!(health.failed(WORK, second * S, false, false).1, None);
        }
        // The host is back: it is told with the event, then the NCP restarts.
        assert!(matches!(
            health.failed(WORK, 600 * S, true, false).1,
            Some(Action::Restart(_))
        ));
    }

    #[test]
    fn a_transfer_is_abandoned_after_ten_minutes() {
        assert!(goes_on(S, 600 * S));
        assert!(!goes_on(S, 601 * S));
    }

    #[test]
    fn a_failure_in_every_pass_is_logged_once_a_second() {
        let mut health = StackHealth::new();
        let logged = (0..3_000u64)
            .filter(|ms| health.failed(WORK, ms * 1_000, true, false).0)
            .count();
        assert_eq!(logged, 3);
    }
}

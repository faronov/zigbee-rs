//! `EVT_ROUTE_RECORD` budget (spec 7.2).
//!
//! While a concentrator, the NCP stores the path of every Route Record it
//! accepts (zigbee-nwk). For a negotiated host that set `host_caps`
//! `ROUTE_RECORD_EVENTS`, the NWK layer also records them for the host, at
//! most one per device per discovery period unless the device's path
//! changed (`NwkLayer::set_host_route_records`; the report time lives in the
//! device's source-route entry). [`RouteRecordLimiter`] adds the global
//! budget: a token bucket of [`GLOBAL_BURST`] events refilled with one token
//! every [`GLOBAL_REFILL_MS`] (10 events/s sustained), the same as
//! `EVT_CHILD_POLL`'s and separate from it. A record without a token, or
//! without room in the ZIGBEE queue, is dropped and the device's next Route
//! Record is due again.

pub use crate::child_poll::{GLOBAL_BURST, GLOBAL_REFILL_MS};

/// See the module documentation.
#[derive(Debug)]
pub struct RouteRecordLimiter {
    enabled: bool,
    tokens: u8,
    refill_ms: u32,
}

impl Default for RouteRecordLimiter {
    fn default() -> Self {
        Self::new()
    }
}

impl RouteRecordLimiter {
    pub const fn new() -> Self {
        Self {
            enabled: false,
            tokens: GLOBAL_BURST,
            refill_ms: 0,
        }
    }

    /// The negotiated host consumes `EVT_ROUTE_RECORD`.
    pub const fn enabled(&self) -> bool {
        self.enabled
    }

    /// A new negotiation: enable or disable, full bucket.
    pub fn restart(&mut self, enabled: bool, now_ms: u32) {
        self.enabled = enabled;
        self.tokens = GLOBAL_BURST;
        self.refill_ms = now_ms;
    }

    /// Whether one due Route Record may be sent now. `room`: the event
    /// queue can take it.
    pub fn admit(&mut self, now_ms: u32, room: bool) -> bool {
        room && crate::child_poll::PollLimiter::take_token(
            &mut self.tokens,
            &mut self.refill_ms,
            now_ms,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_burst_then_one_record_per_refill_period() {
        let mut limiter = RouteRecordLimiter::new();
        limiter.restart(true, 1_000);
        for _ in 0..GLOBAL_BURST {
            assert!(limiter.admit(1_000, true));
        }
        assert!(!limiter.admit(1_000 + GLOBAL_REFILL_MS - 1, true));
        assert!(limiter.admit(1_000 + GLOBAL_REFILL_MS, true));
        assert!(!limiter.admit(1_000 + GLOBAL_REFILL_MS, true));
        // No room in the queue spends no token.
        assert!(!limiter.admit(1_000 + 3 * GLOBAL_REFILL_MS, false));
        assert!(limiter.admit(1_000 + 3 * GLOBAL_REFILL_MS, true));
        assert!(limiter.admit(1_000 + 3 * GLOBAL_REFILL_MS, true));
        // A new negotiation refills the bucket.
        limiter.restart(true, 2_000);
        for _ in 0..GLOBAL_BURST {
            assert!(limiter.admit(2_000, true));
        }
    }
}

//! OTA client of an always-on device (feature `ota`).
//!
//! [`RouterOta`] is an object of the composition root, not a part of the
//! application type: `main` calls [`RouterOta::after_step`] after every
//! `step()` of an [`AlwaysOnEndDeviceApp`](crate::AlwaysOnEndDeviceApp) or a
//! router application whose profile is a
//! [`WithOta`]. A product without OTA has nothing of it in its image.
//!
//! ```rust,ignore
//! let events = app.step().await?;
//! if ota.after_step(app.node_mut(), &events).await == OtaStep::RestartReady
//!     && product_may_restart_now()
//! {
//!     let prepared = app.prepare_restart().await?;
//!     // Returns only if the image could not be activated.
//!     let error = ota.restart(app.node_mut(), prepared);
//! }
//! ```
//!
//! The query schedule, the download and its retries are the shared
//! [`ImageOtaClient`]. This object adds what an always-on device needs:
//!
//! * a delay of the first query that differs from device to device, because
//!   mains-powered devices start together after a power failure;
//! * the moment of the restart. A verified image waits until the stack is
//!   quiet (no joining open, no transaction for a child or a peer), for a
//!   bounded time, and for as long as the product wants: nothing restarts
//!   until it calls [`RouterOta::restart`].
//!
//! With `idle-maintenance`, call `note_activity` after a step that did not
//! return [`OtaStep::Idle`]: the client may have sent a frame.

use zigbee_mac::MacDriver;
use zigbee_runtime::firmware_writer::{FirmwareError, FirmwareWriter};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::ota_client::{ImageOtaClient, OtaClientPolicy};
use zigbee_runtime::profile::{ApplicationProfile, WithOta};
use zigbee_runtime::role::DeviceRole;
use zigbee_runtime::security_store::SecurityStateStore;

use crate::StepEvents;

/// Product-selected timing of [`RouterOta`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RouterOtaPolicy {
    /// Endpoint, server and query schedule.
    pub client: OtaClientPolicy,
    /// The first query of a boot is up to this much later than
    /// [`OtaClientPolicy::first_query_delay_secs`], by an amount derived
    /// from the device's IEEE address.
    pub query_spread_secs: u16,
    /// Longest a verified image waits for a quiet stack before
    /// [`OtaStep::RestartReady`] is reported anyway.
    pub max_quiet_wait_secs: u16,
}

impl RouterOtaPolicy {
    /// [`OtaClientPolicy::coordinator`], the first query spread over ten
    /// minutes, at most one hour of waiting for a quiet stack.
    pub const fn coordinator(endpoint: u8) -> Self {
        Self {
            client: OtaClientPolicy::coordinator(endpoint),
            query_spread_secs: 600,
            max_quiet_wait_secs: 3_600,
        }
    }
}

/// What the OTA client is doing after one application step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OtaStep {
    /// No session.
    Idle,
    /// A query or a download is running, or a verified image waits for a
    /// quiet stack.
    Active,
    /// A verified image is staged and the stack is quiet. The product
    /// decides when to call `prepare_restart` and [`RouterOta::restart`]; it
    /// is reported again after every step until then.
    RestartReady,
}

/// Proof that the application saved what the next boot restores:
/// returned by `prepare_restart`, required by [`RouterOta::restart`].
#[derive(Debug)]
#[must_use = "pass it to RouterOta::restart"]
pub struct RestartPrepared(pub(crate) ());

/// OTA client of an always-on device; see the module documentation.
pub struct RouterOta {
    client: ImageOtaClient,
    policy: RouterOtaPolicy,
    /// Start of the second being counted (MAC µs), while joined.
    second_started_us: Option<u32>,
    /// The first query has been spread.
    spread: bool,
    /// How long a verified image has waited for the restart.
    waited_secs: Option<u32>,
}

impl RouterOta {
    /// `accepts_images`: whether something installs staged images (see
    /// [`ImageOtaClient::new`]); `reset` restarts into the bootloader.
    pub const fn new(policy: RouterOtaPolicy, accepts_images: bool, reset: fn() -> !) -> Self {
        Self {
            client: ImageOtaClient::new(policy.client, accepts_images, reset),
            policy,
            second_started_us: None,
            spread: false,
            waited_secs: None,
        }
    }

    /// Give the client the events of one application step, and send what is
    /// due. Call it after every step, also while the device is not joined.
    pub async fn after_step<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
        events: &StepEvents,
    ) -> OtaStep
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        if !node.device().is_joined() {
            // The schedule and the response timeout count joined time.
            self.second_started_us = None;
            return match self.waited_secs {
                Some(_) => OtaStep::Active,
                None => OtaStep::Idle,
            };
        }
        if !self.spread {
            self.spread = true;
            let ieee = node.device().bdb().zdo().nwk().nib().ieee_address;
            self.client
                .delay_next_query(spread_secs(&ieee, self.policy.query_spread_secs));
        }
        let elapsed_secs = self.elapsed_secs(node.device().mac().monotonic_micros());

        for event in events.iter() {
            self.client.handle_event(node, event).await;
        }
        // Once an image is verified, the client starts no other session
        // until the activation: a notify or a due query changes nothing.
        let outcome = self.client.service(node, elapsed_secs).await;
        if !outcome.activation_pending {
            self.waited_secs = None;
            return if self.client.is_active(node.profile()) {
                OtaStep::Active
            } else {
                OtaStep::Idle
            };
        }

        let waited = match self.waited_secs {
            Some(secs) => secs.saturating_add(elapsed_secs.into()),
            None => 0,
        };
        self.waited_secs = Some(waited);
        let device = node.device();
        let quiet = !device.has_timed_work() && !device.bdb().zdo().nwk().nib().permit_joining;
        if quiet || waited >= self.policy.max_quiet_wait_secs.into() {
            OtaStep::RestartReady
        } else {
            OtaStep::Active
        }
    }

    /// Activate the verified image and restart into the bootloader. Returns
    /// only if the activation failed: the running image stays, and a later
    /// session can try again.
    pub fn restart<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
        prepared: RestartPrepared,
    ) -> FirmwareError
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        let RestartPrepared(()) = prepared;
        self.client.activate(node)
    }

    /// Whole seconds since the last call, keeping the remainder.
    fn elapsed_secs(&mut self, now_us: u32) -> u16 {
        let started = self.second_started_us.unwrap_or(now_us);
        // At most 4,294 s: the MAC clock wraps.
        let secs = now_us.wrapping_sub(started) / 1_000_000;
        self.second_started_us = Some(started.wrapping_add(secs * 1_000_000));
        secs as u16
    }
}

/// A delay of `0..=spread_secs` that every device derives for itself. All
/// address bytes count: devices of one maker differ only in some of them.
fn spread_secs(ieee: &[u8; 8], spread_secs: u16) -> u32 {
    let hash = ieee.iter().fold(0x811C_9DC5u32, |hash, byte| {
        (hash ^ u32::from(*byte)).wrapping_mul(0x0100_0193)
    });
    // The low bits of this hash mix worst.
    (hash >> 8) % (u32::from(spread_secs) + 1)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::vec::Vec;

    #[test]
    fn devices_of_one_maker_query_at_different_times() {
        let mut delays: Vec<u32> = (0..100u8)
            .map(|serial| spread_secs(&[serial, 0x34, 0x12, 0xFE, 0xFF, 0xC2, 0xB1, 0xA2], 600))
            .collect();
        assert!(delays.iter().all(|delay| *delay <= 600));
        delays.sort_unstable();
        delays.dedup();
        assert!(delays.len() > 80, "only {} different delays", delays.len());
        assert!(delays[0] < 60 && delays[delays.len() - 1] > 540);
        assert_eq!(spread_secs(&[7; 8], 0), 0);
    }

    #[test]
    fn elapsed_seconds_keep_the_remainder_and_survive_the_clock_wrap() {
        fn reset() -> ! {
            unreachable!()
        }
        let mut ota = RouterOta::new(RouterOtaPolicy::coordinator(1), true, reset);
        let start = u32::MAX - 1_500_000;
        assert_eq!(ota.elapsed_secs(start), 0);
        assert_eq!(ota.elapsed_secs(start.wrapping_add(900_000)), 0);
        assert_eq!(ota.elapsed_secs(start.wrapping_add(1_900_000)), 1);
        assert_eq!(ota.elapsed_secs(start.wrapping_add(2_100_000)), 1);
        assert_eq!(ota.elapsed_secs(start.wrapping_add(62_000_000)), 60);
    }
}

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
//! # An image on trial
//!
//! After an update the bootloader starts the new image on trial, and the
//! previous one can come back. A product whose boot check says so calls
//! [`RouterOta::begin_trial`] once and acts on
//! [`RouterOta::trial_verdict`] after every step:
//!
//! ```rust,ignore
//! match ota.trial_verdict(product_works()) {
//!     TrialVerdict::Wait => {}
//!     TrialVerdict::Confirm => {
//!         ota.confirm_image(app.node_mut());
//!     }
//!     TrialVerdict::RollBack => product::roll_back_and_reset(),
//! }
//! ```
//!
//! The device asks the OTA server for a new image. An answer of any status
//! proves the whole path: keys, sending, routing and receiving. So does a
//! Default Response to any frame of this device, and a completed rejoin.
//! Hearing the network alone is weak evidence, because an image that cannot
//! transmit hears it too: it confirms only at the end of the window
//! ([`ImageTrial`]). Nothing confirms an image whose product check fails.
//!
//! Until the confirmation nothing is staged: the free slot may hold the
//! previous image. An offer is declined, and the server has to make it again.
//!
//! Every reset before the confirmation makes the previous image come back,
//! also a power failure. Keep
//! [`secure_rejoin_failure_limit`](crate::RouterPolicy::secure_rejoin_failure_limit)
//! at 0: a limit would erase the network state before the previous image
//! returns.
//!
//! With `idle-maintenance`, call `note_activity` after a step that did not
//! return [`OtaStep::Idle`]: the client may have sent a frame.

use zigbee_mac::MacDriver;
use zigbee_runtime::event_loop::StackEvent;
use zigbee_runtime::firmware_writer::{FirmwareError, FirmwareWriter};
use zigbee_runtime::image_trial::TrialEvidence;
pub use zigbee_runtime::image_trial::{ImageTrial, TrialVerdict};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::ota_client::{ImageOtaClient, OtaClientPolicy};
use zigbee_runtime::profile::{ApplicationProfile, WithOta};
use zigbee_runtime::role::DeviceRole;
use zigbee_runtime::security_store::SecurityStateStore;

use crate::StepEvents;

/// An image on trial asks the OTA server this long after the first joined
/// step, when the routes to it have had time to form.
const TRIAL_FIRST_QUERY_SECS: u16 = 5;
/// ... and again this long after a query without an answer.
const TRIAL_QUERY_INTERVAL_SECS: u16 = 60;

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
    /// A verified image is staged and the stack is quiet or its wait expired.
    /// Until then a busy step can return [`Self::Active`] again. The product
    /// decides when to call `prepare_restart` and [`RouterOta::restart`].
    RestartReady,
}

/// Proof that the application saved what the next boot restores:
/// returned by `prepare_restart`, required by [`RouterOta::restart`].
#[derive(Debug)]
#[must_use = "pass it to RouterOta::restart"]
pub struct RestartPrepared(pub(crate) ());

/// The running image is on trial.
struct Trial {
    window: ImageTrial,
    /// Time since the trial began.
    uptime_us: u64,
    last_us: Option<u32>,
    /// A completed exchange with the network was seen.
    proven: bool,
    was_unjoined: bool,
    /// Frames decrypted with the network key at the last step.
    decrypted: u32,
    next_query_secs: u16,
    /// What `auto_accept` and `accepts_images` were before the trial.
    held: Option<(bool, bool)>,
}

impl Trial {
    const fn new(window_ms: u64) -> Self {
        Self {
            window: ImageTrial::new(0, window_ms),
            uptime_us: 0,
            last_us: None,
            proven: false,
            was_unjoined: false,
            decrypted: 0,
            next_query_secs: TRIAL_FIRST_QUERY_SECS,
            held: None,
        }
    }

    /// Account for the time and the state of the network after one step.
    /// `decrypted`: frames decrypted with the network key since boot.
    fn advance(&mut self, now_us: u32, joined: bool, decrypted: u32) {
        let heard = core::mem::replace(&mut self.decrypted, decrypted) != decrypted;
        let last_us = self.last_us.replace(now_us).unwrap_or(now_us);
        self.uptime_us += u64::from(now_us.wrapping_sub(last_us));
        if !joined {
            self.window.observe(TrialEvidence::Withdrawn);
        } else if heard {
            // Joined in this step, and with an answer: over the air. A
            // stored network that is only resumed brings no frame with it.
            self.proven |= self.was_unjoined;
            self.window.observe(TrialEvidence::Weak);
        }
        self.was_unjoined = !joined;
    }

    /// Whether a query is due; it restarts the interval.
    fn query_due(&mut self, elapsed_secs: u16) -> bool {
        self.next_query_secs = self.next_query_secs.saturating_sub(elapsed_secs);
        let due = !self.proven && self.next_query_secs == 0;
        if due {
            self.next_query_secs = TRIAL_QUERY_INTERVAL_SECS;
        }
        due
    }

    fn verdict(&self, product_works: bool) -> TrialVerdict {
        if self.proven && product_works {
            return TrialVerdict::Confirm;
        }
        match self.window.poll(self.uptime_us / 1_000) {
            TrialVerdict::Confirm if !product_works => TrialVerdict::RollBack,
            verdict => verdict,
        }
    }
}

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
    trial: Option<Trial>,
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
            trial: None,
        }
    }

    /// The bootloader started this image on trial: collect evidence from
    /// now on, for `window_ms` (usually [`ImageTrial::WINDOW_MS`]).
    pub fn begin_trial(&mut self, window_ms: u64) {
        self.trial = Some(Trial::new(window_ms));
    }

    /// What to do with the image on trial; [`TrialVerdict::Wait`] without a
    /// trial. `product_works` is the product's own check, for example of a
    /// serial link: an image is confirmed only while it is `true`, and rolled
    /// back if it never was until the end of the window.
    pub fn trial_verdict(&self, product_works: bool) -> TrialVerdict {
        match &self.trial {
            Some(trial) => trial.verdict(product_works),
            None => TrialVerdict::Wait,
        }
    }

    /// Confirm the running image through the writer
    /// ([`FirmwareWriter::confirm_image`]) and end the trial. `false` (a
    /// flash error): the trial goes on, try again after a later step.
    pub fn confirm_image<M, S, P, W, R>(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>, R>,
    ) -> bool
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
        W: FirmwareWriter,
        R: DeviceRole,
    {
        let confirmed = self.client.confirm_image(node);
        if confirmed
            && let Some(trial) = self.trial.take()
            && let Some((auto_accept, accepts_images)) = trial.held
        {
            node.profile_mut().ota_mut().set_auto_accept(auto_accept);
            self.client.set_accepts_images(accepts_images);
        }
        confirmed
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
        let joined = node.device().is_joined();
        let now_us = node.device().mac().monotonic_micros();
        if let Some(trial) = &mut self.trial {
            let nwk = node.device().bdb().zdo().nwk();
            trial.advance(now_us, joined, nwk.rx_security_stats().decrypt_successes);
            if trial.held.is_none() {
                let manager = node.profile_mut().ota_mut();
                trial.held = Some((manager.auto_accept(), self.client.accepts_images()));
                manager.set_auto_accept(false);
                self.client.set_accepts_images(false);
            }
        }
        if !joined {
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
        let elapsed_secs = self.elapsed_secs(now_us);

        for event in events.iter() {
            let handled = self.client.handle_event(node, event).await;
            let answered = handled.is_some_and(|outcome| outcome.answered)
                || matches!(event, StackEvent::DefaultResponse { .. });
            if answered && let Some(trial) = &mut self.trial {
                trial.proven = true;
            }
        }
        if let Some(trial) = &mut self.trial
            && trial.query_due(elapsed_secs)
        {
            self.client.query_now(node).await;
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
    fn a_completed_rejoin_proves_the_image() {
        let mut trial = Trial::new(1_000);
        trial.advance(0, true, 3);
        assert_eq!(trial.verdict(true), TrialVerdict::Wait);
        trial.advance(400_000, false, 3);
        assert_eq!(trial.verdict(true), TrialVerdict::Wait);
        trial.advance(500_000, true, 4);
        assert_eq!(trial.verdict(true), TrialVerdict::Confirm);
        // The product's check counts all the same.
        assert_eq!(trial.verdict(false), TrialVerdict::Wait);
        trial.advance(1_000_000, true, 4);
        assert_eq!(trial.verdict(false), TrialVerdict::RollBack);
    }

    #[test]
    fn a_stored_network_resumed_at_the_second_attempt_proves_nothing() {
        let mut trial = Trial::new(1_000);
        trial.advance(0, false, 0);
        trial.advance(100_000, true, 0);
        // Heard later: a sign of life, no more.
        trial.advance(200_000, true, 1);
        assert_eq!(trial.verdict(true), TrialVerdict::Wait);
        trial.advance(1_000_000, true, 1);
        assert_eq!(trial.verdict(true), TrialVerdict::Confirm);
    }

    #[test]
    fn a_lost_network_withdraws_what_was_heard() {
        let mut trial = Trial::new(1_000);
        trial.advance(u32::MAX - 100, true, 1);
        trial.advance(500_000, false, 1);
        trial.advance(1_000_000, false, 1);
        assert_eq!(trial.verdict(true), TrialVerdict::RollBack);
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

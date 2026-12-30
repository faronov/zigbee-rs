//! [`OtaLifecycle`] of [`SensorApp`](crate::SensorApp) over the shared OTA
//! client (feature `ota`).
//!
//! The client itself, [`ImageOtaClient`], is platform- and role-independent
//! and lives in `zigbee-runtime`. This module only pairs it with the sleepy
//! sensor: `SensorApp` holds its fast poll while
//! [`OtaLifecycle::is_active`] reports a session, bounds the session with
//! [`RecoveryPolicy::max_ota_awake_ms`](crate::RecoveryPolicy::max_ota_awake_ms),
//! checkpoints the security state before the activation and decides what
//! confirms an image on trial.

use zigbee_mac::MacDriver;
use zigbee_runtime::event_loop::StackEvent;
use zigbee_runtime::firmware_writer::FirmwareWriter;
use zigbee_runtime::node::ZigbeeNode;
pub use zigbee_runtime::ota_client::{ImageOtaClient, OtaClientPolicy, QuerySchedule};
use zigbee_runtime::profile::{ApplicationProfile, WithOta};
use zigbee_runtime::security_store::SecurityStateStore;

use crate::ota::{OtaActivationOutcome, OtaEventOutcome, OtaLifecycle, OtaServiceOutcome};

impl<M, S, P, W> OtaLifecycle<M, S, WithOta<P, W>> for ImageOtaClient
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    W: FirmwareWriter,
{
    const ENABLED: bool = true;

    fn is_active(&self, profile: &WithOta<P, W>) -> bool {
        ImageOtaClient::is_active(self, profile)
    }

    fn next_deadline_ms(&self, _profile: &WithOta<P, W>) -> Option<u32> {
        // The query schedule and the manager count whole seconds of the
        // lifecycle's service calls; while a session is active SensorApp
        // already uses the fast-poll cadence.
        None
    }

    async fn handle_event(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>>,
        event: &StackEvent,
    ) -> OtaEventOutcome {
        match ImageOtaClient::handle_event(self, node, event).await {
            None => OtaEventOutcome::NotHandled,
            Some(outcome) => OtaEventOutcome::Handled {
                activation_pending: outcome.activation_pending,
            },
        }
    }

    async fn service(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>>,
        elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        let outcome = ImageOtaClient::service(self, node, elapsed_secs).await;
        OtaServiceOutcome {
            progressed: outcome.progressed,
            activation_pending: outcome.activation_pending,
        }
    }

    fn activate(&mut self, node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>>) -> OtaActivationOutcome {
        // Returns only when the activation failed.
        let _error = ImageOtaClient::activate(self, node);
        OtaActivationOutcome::Failed
    }

    fn abort(&mut self, node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>>) {
        ImageOtaClient::abort(self, node);
    }

    fn confirm_image(&mut self, node: &mut ZigbeeNode<'_, M, S, WithOta<P, W>>) -> bool {
        ImageOtaClient::confirm_image(self, node)
    }
}

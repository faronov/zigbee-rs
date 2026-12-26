//! Composition wrapper for a device, durable security store, and profile.

use crate::ZigbeeDevice;
use crate::event_loop::{StackEvent, StartError, TickResult};
use crate::profile::{ApplicationClusters, ApplicationProfile, ProfileError};
use crate::role::{DeviceRole, EndDevice};
use crate::security_store::{
    PersistentSecurityState, ReplayCounterTombstone, SecurityStateStore, SecurityStoreError,
};
use zigbee_mac::{MacDriver, McpsDataIndication};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeError {
    Profile(ProfileError),
    Persistence(SecurityStoreError),
}

impl From<ProfileError> for NodeError {
    fn from(error: ProfileError) -> Self {
        Self::Profile(error)
    }
}

impl From<SecurityStoreError> for NodeError {
    fn from(error: SecurityStoreError) -> Self {
        Self::Persistence(error)
    }
}

/// Owns the three objects every persistent Zigbee application needs.
///
/// Generic over the device's logical [`DeviceRole`] `R` (defaulting to
/// [`EndDevice`] so existing `ZigbeeNode<'_, M, S, P>` source is unchanged), so
/// a router product can compose a `ZigbeeDevice<M, Router>` without a bespoke
/// wrapper.
pub struct ZigbeeNode<'a, M, S, P, R = EndDevice>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    device: &'a mut ZigbeeDevice<M, R>,
    security_store: &'a mut S,
    profile: &'a mut P,
}

impl<'a, M, S, P, R> ZigbeeNode<'a, M, S, P, R>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    pub const fn new(
        device: &'a mut ZigbeeDevice<M, R>,
        security_store: &'a mut S,
        profile: &'a mut P,
    ) -> Self {
        Self {
            device,
            security_store,
            profile,
        }
    }

    pub const fn device(&self) -> &ZigbeeDevice<M, R> {
        self.device
    }

    pub fn device_mut(&mut self) -> &mut ZigbeeDevice<M, R> {
        self.device
    }

    pub const fn profile(&self) -> &P {
        self.profile
    }

    pub fn profile_mut(&mut self) -> &mut P {
        self.profile
    }

    /// Disjoint mutable access to the device and the profile.
    ///
    /// `device_mut()` and `profile_mut()` each reborrow the whole `self`, so
    /// a caller that needs both at once (for example, application code that
    /// hands an OTA transport helper both the device and the profile's OTA
    /// backend in the same call) cannot call them in the same expression.
    /// This splits the two fields explicitly instead.
    pub fn device_and_profile_mut(&mut self) -> (&mut ZigbeeDevice<M, R>, &mut P) {
        (self.device, self.profile)
    }

    /// Disjoint mutable access for lifecycle components that must commit an
    /// external key store and the security replay journal in one ordered
    /// transaction.
    pub fn device_and_security_store_mut(&mut self) -> (&mut ZigbeeDevice<M, R>, &mut S) {
        (self.device, self.security_store)
    }

    pub fn load_security_state(
        &mut self,
    ) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        self.security_store.load()
    }

    pub fn checkpoint_security(&mut self) -> Result<bool, SecurityStoreError> {
        self.device
            .refresh_security_state(&mut *self.security_store)
    }

    pub fn restore_replay_state(&mut self) -> Result<usize, SecurityStoreError> {
        self.device
            .restore_incoming_replay_state(&mut *self.security_store)
    }

    pub fn tombstone_replay_counters(
        &mut self,
        tombstone: ReplayCounterTombstone,
    ) -> Result<(), NodeError> {
        self.security_store
            .tombstone_replay_counters(tombstone)
            .map_err(NodeError::Persistence)
    }

    pub fn tombstone_retired_network_key_replay_counters(&mut self) -> Result<usize, NodeError> {
        self.device
            .tombstone_retired_network_key_replay_counters(&mut *self.security_store)
            .map_err(NodeError::Persistence)
    }

    pub fn tombstone_retired_trust_center_link_key_replay_counters(
        &mut self,
    ) -> Result<usize, NodeError> {
        self.device
            .tombstone_retired_trust_center_link_key_replay_counters(&mut *self.security_store)
            .map_err(NodeError::Persistence)
    }

    pub fn tombstone_retired_application_link_key_replay_counters(
        &mut self,
    ) -> Result<usize, NodeError> {
        self.device
            .tombstone_retired_application_link_key_replay_counters(&mut *self.security_store)
            .map_err(NodeError::Persistence)
    }

    pub fn tombstone_retired_global_aps_key_replay_counters(&mut self) -> Result<usize, NodeError> {
        self.device
            .tombstone_retired_global_aps_key_replay_counters(&mut *self.security_store)
            .map_err(NodeError::Persistence)
    }

    pub async fn complete_application_key_persistence(&mut self) -> Result<(), NodeError> {
        if let Some(replay) = self.device.pending_application_key_replay() {
            self.security_store
                .commit_replay_counter(crate::security_store::PersistentReplayCounter::Aps(replay))
                .map_err(NodeError::Persistence)?;
        }
        self.device.complete_application_key_persistence().await;
        Ok(())
    }

    /// Release a prepared binding response after the composition has saved
    /// the APS-table snapshot. Both replay floors and the ACK are ordered
    /// by the runtime's bounded binding transaction.
    pub async fn complete_binding_persistence(
        &mut self,
    ) -> Result<(), crate::binding_persistence::BindingPersistenceError> {
        self.device
            .complete_binding_persistence(&mut *self.security_store)
            .await
    }

    pub async fn complete_security_indication_persistence(&mut self) -> Result<(), NodeError> {
        #[cfg(feature = "router")]
        {
            if let Some(replay) = self.device.pending_security_indication_replay() {
                self.security_store
                    .commit_replay_counter(crate::security_store::PersistentReplayCounter::Aps(
                        replay,
                    ))
                    .map_err(NodeError::Persistence)?;
            }
            self.device.complete_security_indication_persistence().await;
        }
        Ok(())
    }

    pub async fn complete_child_nwk_lifecycle_persistence(&mut self) -> Result<(), NodeError> {
        #[cfg(feature = "router")]
        {
            let Some((_, kind)) = self.device.pending_nwk_lifecycle_replay() else {
                return Ok(());
            };
            if kind != zigbee_nwk::nlde::NwkLifecyclePersistence::ChildState {
                return Ok(());
            }
            // The child-state snapshot is the durable part; the NWK floor is
            // RAM-only.
            self.device
                .bdb_mut()
                .zdo_mut()
                .nwk_mut()
                .complete_lifecycle_persistence()
                .await;
        }
        Ok(())
    }

    pub fn start_or_resume(
        &mut self,
    ) -> impl core::future::Future<Output = Result<u16, StartError>> {
        #[cfg(any(feature = "router", test))]
        let future = self
            .device
            .start_or_resume_with_security_store(&mut *self.security_store);
        #[cfg(not(any(feature = "router", test)))]
        let future = self
            .device
            .start_or_resume_steering_with_security_store(&mut *self.security_store);
        future
    }

    /// Resume or freshly join a non-coordinator network through Network
    /// Steering only.
    ///
    /// Router and relay application frontends use this method instead of the
    /// legacy device-type-aware startup future so coordinator formation cannot
    /// become part of their async state machine.
    pub fn start_or_resume_steering(
        &mut self,
    ) -> impl core::future::Future<Output = Result<u16, StartError>> {
        self.device
            .start_or_resume_steering_with_security_store(&mut *self.security_store)
    }

    /// Resume or freshly form a coordinator PAN.
    ///
    /// Available only on the parent-capable runtime role; the method still
    /// rejects a [`Router`](crate::role::Router) configured as an ordinary
    /// router before touching coordinator startup state.
    #[cfg(any(feature = "router", test))]
    pub fn start_or_resume_coordinator(
        &mut self,
    ) -> impl core::future::Future<Output = Result<u16, StartError>>
    where
        R: crate::role::ParentRole,
    {
        self.device
            .start_or_resume_coordinator_with_security_store(&mut *self.security_store)
    }

    /// Resume or freshly form a distributed-security PAN as a router.
    #[cfg(any(feature = "router", test))]
    pub fn start_or_resume_distributed_network(
        &mut self,
    ) -> impl core::future::Future<Output = Result<u16, StartError>>
    where
        R: crate::role::ParentRole,
    {
        self.device
            .start_or_resume_distributed_network_with_security_store(&mut *self.security_store)
    }

    /// Recover the parent relationship of a commissioned device.
    ///
    /// Attempts the R22 secured rejoin first. On a centralized network a
    /// failed secured exchange falls back to an unsecured Trust Center rejoin
    /// (the same policy the runtime's own retry uses), so a device whose
    /// network key rotated while it was away can still recover. Distributed
    /// and self-formed networks keep the secured attempt only.
    pub async fn secure_rejoin(&mut self) -> Result<u16, StartError> {
        self.device
            .secure_rejoin_with_fallback_with_security_store(&mut *self.security_store)
            .await
    }

    /// Perform an unsecured Trust Center rejoin without a preceding secured
    /// attempt (centralized networks only); see
    /// [`ZigbeeDevice::trust_center_rejoin_only_with_security_store`].
    ///
    /// [`ZigbeeDevice::trust_center_rejoin_only_with_security_store`]:
    ///     crate::ZigbeeDevice::trust_center_rejoin_only_with_security_store
    pub async fn trust_center_rejoin(&mut self) -> Result<u16, StartError> {
        self.device
            .trust_center_rejoin_only_with_security_store(&mut *self.security_store)
            .await
    }

    pub async fn factory_reset(&mut self) -> Result<(), StartError> {
        self.device
            .factory_reset_with_security_store(&mut *self.security_store)
            .await
    }

    /// [`Self::factory_reset`] without transmitting the NWK Leave (see
    /// [`crate::ZigbeeDevice::local_factory_reset_with_security_store`]).
    pub async fn local_factory_reset(&mut self) -> Result<(), StartError> {
        self.device
            .local_factory_reset_with_security_store(&mut *self.security_store)
            .await
    }

    pub fn configure_default_reporting(&mut self) -> Result<(), ProfileError> {
        let Self {
            device, profile, ..
        } = self;
        profile.configure_default_reporting(device)
    }

    /// Configure the profile's default reporting again where it is due: for
    /// an attribute a client reverted to its default, and for all of them
    /// after the device left its network. Every tick and every received
    /// frame does it first.
    #[inline(never)]
    pub fn restore_default_reporting(&mut self) {
        if !self.device.reporting_mut().begin_defaults() {
            return;
        }
        // A full table (a client took the slot) leaves the attribute without
        // a configuration.
        if self.configure_default_reporting().is_err() {
            log::warn!("[Runtime] Default reporting not restored");
        }
        self.device.reporting_mut().end_defaults();
    }

    /// Number of reportable clusters this profile expects a remote client to
    /// configure during its interview.
    ///
    /// Forwarded from the profile so an application can compare it against
    /// [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count)
    /// without importing
    /// [`ApplicationProfile`].
    pub fn expected_report_clusters(&self) -> usize {
        self.profile.expected_report_clusters()
    }

    /// Number of this profile's expected reportable clusters a remote ZCL
    /// client has fully configured on the profile endpoint.
    ///
    /// Unrelated clusters retained by the generic remote-reporting state do not
    /// inflate this profile progress count. Counts only completed outbound
    /// Configure Reporting commands — never the defaults installed by
    /// [`configure_default_reporting`](Self::configure_default_reporting).
    pub fn remote_reporting_cluster_count(&self) -> usize {
        let mut expected = crate::profile::ExpectedReportClusters::new();
        self.profile.expected_report_cluster_ids(&mut expected);
        self.device
            .remote_reporting_coverage(self.profile.endpoint(), &expected)
    }

    /// Whether a remote client has configured reporting for *exactly* the
    /// set of clusters this profile expects during its interview.
    ///
    /// This checks exact membership of
    /// [`ApplicationProfile::expected_report_cluster_ids`]
    /// against the remote-reporting record, not a bare count: a coordinator
    /// that configured an unrelated cluster (or fewer than every required one)
    /// cannot satisfy completion, and a missing required cluster cannot be
    /// substituted by an unexpected one.
    ///
    /// This replaced the old `reporting_is_configured`, which counted the
    /// [`ReportingEngine`](zigbee_zcl::foundation::reporting::ReportingEngine)
    /// and therefore returned `true` for a device that had only configured
    /// its own defaults (including via an interview-timeout fallback).
    pub fn remote_reporting_is_complete(&self) -> bool {
        let mut expected = crate::profile::ExpectedReportClusters::new();
        self.profile.expected_report_cluster_ids(&mut expected);
        self.device
            .remote_reporting_covers(self.profile.endpoint(), &expected)
    }

    /// Whether a remote client fully configured reporting for `cluster_id` on
    /// this profile's endpoint.
    pub fn is_cluster_remotely_configured(&self, cluster_id: u16) -> bool {
        self.device
            .is_cluster_remotely_configured(self.profile.endpoint(), cluster_id)
    }

    /// Forget the remote interview record for a new commissioning/rejoin
    /// lifecycle.
    pub fn reset_remote_reporting(&mut self) {
        self.device.reset_remote_reporting();
    }

    pub async fn tick(&mut self, elapsed_secs: u16) -> Result<TickResult, NodeError> {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .tick_with_security_store(elapsed_secs, clusters.as_mut_slice(), *security_store)
            .await
            .map_err(NodeError::Persistence)
    }

    /// Tick a non-coordinator node with a steering-only pending-action path.
    pub async fn tick_steering(&mut self, elapsed_secs: u16) -> Result<TickResult, NodeError> {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .tick_with_steering_security_store(
                elapsed_secs,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }

    /// Steering-only tick that leaves a requested durable reset for the
    /// application composition root to commit.
    pub async fn tick_steering_deferred_reset(
        &mut self,
        elapsed_secs: u16,
    ) -> Result<TickResult, NodeError> {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        await_in_place!(device.tick_with_steering_security_store_deferred_reset(
            elapsed_secs,
            clusters.as_mut_slice(),
            *security_store,
        ))
        .map_err(NodeError::Persistence)
    }

    /// Tick a coordinator with a formation-only pending-action path.
    #[cfg(any(feature = "router", test))]
    pub async fn tick_coordinator(&mut self, elapsed_secs: u16) -> Result<TickResult, NodeError>
    where
        R: crate::role::ParentRole,
    {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .tick_with_coordinator_security_store(
                elapsed_secs,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }

    /// Coordinator tick that leaves a requested durable reset for the
    /// application composition root to commit.
    #[cfg(any(feature = "router", test))]
    pub async fn tick_coordinator_deferred_reset(
        &mut self,
        elapsed_secs: u16,
    ) -> Result<TickResult, NodeError>
    where
        R: crate::role::ParentRole,
    {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .tick_with_coordinator_security_store_deferred_reset(
                elapsed_secs,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }

    /// Tick a distributed-network owner with a formation-only pending-action
    /// path.
    #[cfg(any(feature = "router", test))]
    pub async fn tick_distributed_deferred_reset(
        &mut self,
        elapsed_secs: u16,
    ) -> Result<TickResult, NodeError>
    where
        R: crate::role::ParentRole,
    {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .tick_with_distributed_security_store_deferred_reset(
                elapsed_secs,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }

    pub async fn process_incoming(
        &mut self,
        indication: &McpsDataIndication,
    ) -> Result<Option<StackEvent>, NodeError> {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .process_incoming_with_security_store(
                indication,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }

    /// Process one frame while deferring application-owned cross-journal
    /// Leave/factory-reset cleanup to the composition root.
    ///
    /// The runtime still commits an accepted management Leave before releasing
    /// its ACK and response.
    pub async fn process_incoming_deferred_reset(
        &mut self,
        indication: &McpsDataIndication,
    ) -> Result<Option<StackEvent>, NodeError> {
        self.restore_default_reporting();
        let Self {
            device,
            security_store,
            profile,
        } = self;
        let mut clusters = ApplicationClusters::new();
        profile.collect_clusters(&mut clusters)?;
        device
            .process_incoming_with_security_store_deferred_reset(
                indication,
                clusters.as_mut_slice(),
                *security_store,
            )
            .await
            .map_err(NodeError::Persistence)
    }
}

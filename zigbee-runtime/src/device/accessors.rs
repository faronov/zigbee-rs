//! Read-mostly accessors and small state queries: identity, network
//! parameters, diagnostics, power, reporting coverage, and the layer
//! handles (`mac`, `aps`, `bdb`, `reporting`).

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    // ── User action API ─────────────────────────────────────

    /// Queue a user action (e.g., from a button press).
    /// Will be processed on the next call to `tick()`.
    pub fn user_action(&mut self, action: UserAction) {
        self.pending_action = Some(action);
    }

    /// Take the next parsed APSME security command awaiting Trust Center
    /// policy.
    #[cfg(feature = "router")]
    pub fn take_pending_security_indication(
        &mut self,
    ) -> Option<zigbee_aps::apsme::ApsmeSecurityIndication> {
        self.drop_obsolete_local_departure();
        self.pending_security_indication.take()
    }

    // ── Query state ─────────────────────────────────────────

    /// Whether the device is currently joined to a network.
    pub fn is_joined(&self) -> bool {
        self.bdb.is_on_network() && self.bdb.zdo().nwk().is_joined()
    }

    /// Protocol exchanges which must stay responsive instead of entering a
    /// long radio-off wait. Hardware queue/ACK quiescence is checked by the MAC.
    pub fn has_pending_protocol_work(&self) -> bool {
        self.has_pending_exchange_work() || self.bdb.zdo().aps().has_pending_ack()
    }

    /// Whether the only pending protocol work is waiting for APS
    /// acknowledgements of unicasts that are already on air.
    ///
    /// Such a wait needs no CPU between parent polls: the acknowledgement
    /// is queued at the parent and fetched by the next poll, and the APS
    /// retransmission timer runs on the monotonic clock
    /// ([`zigbee_aps::APS_ACK_WAIT_DURATION_US`]), so a sleepy device may
    /// light-sleep through it. A fragmented transmission, a key exchange, a
    /// rejoin, a user action or queued responses are not included.
    pub fn awaits_aps_ack_only(&self) -> bool {
        !self.has_pending_exchange_work() && self.bdb.zdo().aps().awaits_unicast_ack_only()
    }

    fn has_pending_exchange_work(&self) -> bool {
        self.bdb.tclk_exchange_active()
            || self.secure_rejoin_pending()
            || self.pending_action.is_some()
            || !self.pending_responses.is_empty()
            || R::ed_awaits_timeout_answer(self)
    }

    /// Request (or stop requesting) an APS acknowledgement on unicast
    /// attribute reports. Off by default. With it on, every unicast report
    /// is end-to-end evidence: a parent that MAC-acknowledges polls and
    /// frames but delivers nothing shows up in
    /// [`consecutive_aps_ack_failures`](Self::consecutive_aps_ack_failures).
    /// Group and broadcast destinations never request an ACK.
    pub fn set_report_aps_ack(&mut self, enabled: bool) {
        self.report_aps_ack = enabled;
    }

    /// Acknowledged unicasts that exhausted every APS retry since the last
    /// APS ACK arrived (or since [`clear_aps_ack_failures`](Self::clear_aps_ack_failures)).
    pub fn consecutive_aps_ack_failures(&self) -> u8 {
        self.bdb.zdo().aps().consecutive_ack_failures()
    }

    /// Forget accumulated end-to-end APS failures, e.g. after a rejoin.
    pub fn clear_aps_ack_failures(&mut self) {
        self.bdb.zdo_mut().aps_mut().clear_ack_failures();
    }

    /// Whether a coordinator-requested secure rejoin still needs retrying.
    pub fn secure_rejoin_pending(&self) -> bool {
        self.secure_rejoin_retry_at.is_some()
    }

    /// Whether the stack holds work with a deadline finer than the seconds
    /// its periodic maintenance ages tables in: APS ACK retries and
    /// fragmented transactions ([`ApsLayer::has_timed_work`]), NWK relays,
    /// broadcast retries, route discoveries and frames queued for children
    /// ([`NwkLayer::has_timed_work`]), a parent's staged child-table and
    /// Trust Center transactions, ZCL responses to send, a pending user
    /// action, a pending Device_annce, a Trust Center link-key exchange, a
    /// requested energy scan, security indications and key/binding persistence
    /// still to commit, or a secured rejoin to retry.
    ///
    /// While this is `false` (and nothing is received), a joined always-on
    /// node may run its tick at a coarse idle interval instead of after
    /// every receive window: the remaining maintenance (route, neighbour,
    /// child and indirect aging, permit-join and Link Status timers,
    /// duplicate-table reclaim) counts whole seconds of a monotonic clock.
    ///
    /// [`ApsLayer::has_timed_work`]: zigbee_aps::ApsLayer::has_timed_work
    /// [`NwkLayer::has_timed_work`]: zigbee_nwk::NwkLayer::has_timed_work
    pub fn has_timed_work(&self) -> bool {
        #[cfg(feature = "router")]
        let indication = self.pending_security_indication.is_some();
        #[cfg(not(feature = "router"))]
        let indication = false;
        let zdo = self.bdb.zdo();
        #[cfg(any(not(feature = "end-device"), feature = "router"))]
        let energy_scan = zdo.energy_scan_active();
        #[cfg(not(any(not(feature = "end-device"), feature = "router")))]
        let energy_scan = false;
        indication
            || energy_scan
            || self.pending_action.is_some()
            || !self.pending_responses.is_empty()
            || self.secure_rejoin_retry_at.is_some()
            || self.trust_center_removal_pending
            || self.deferred_mgmt_leave.is_some()
            || self.binding_persistence_pending()
            || self.application_key_persistence_pending()
            || self.bdb.tclk_exchange_active()
            || zdo.nwk().nib().device_announce_pending
            || zdo.aps().has_timed_work()
            || zdo.nwk().has_timed_work()
            || R::role_has_timed_work(self)
    }

    /// Whether MAC parent-command servicing (association, child data
    /// requests, beacon requests) handled an event since the last call;
    /// clears the flag. Always `false` for a role without children.
    pub fn take_parent_rx_activity(&mut self) -> bool {
        R::role_take_rx_activity(self)
    }

    /// The device's NWK short address (0xFFFF if not joined).
    pub fn short_address(&self) -> u16 {
        self.bdb.zdo().nwk().nib().network_address.0
    }

    /// The current operating channel (0 if not joined).
    pub fn channel(&self) -> u8 {
        self.bdb.zdo().nwk().nib().logical_channel
    }

    /// The current PAN ID (0xFFFF if not joined).
    pub fn pan_id(&self) -> u16 {
        self.bdb.zdo().nwk().nib().pan_id.0
    }

    /// The device type (coordinator / router / end device).
    pub fn device_type(&self) -> zigbee_nwk::DeviceType {
        self.bdb.zdo().nwk().device_type()
    }

    /// The configured application endpoints.
    pub fn endpoints(&self) -> &[EndpointConfig] {
        &self.endpoints
    }

    /// The manufacturer name.
    pub fn manufacturer_name(&self) -> &str {
        self.basic_cluster.manufacturer_name()
    }

    /// The model identifier.
    pub fn model_identifier(&self) -> &str {
        self.basic_cluster.model_identifier()
    }

    /// The configured channel mask.
    pub fn channel_mask(&self) -> ChannelMask {
        self.channel_mask
    }

    pub fn steering_diagnostics(&self) -> zigbee_bdb::SteeringDiagnostics {
        self.bdb.steering_diagnostics()
    }

    pub fn nwk_rx_security_stats(&self) -> zigbee_nwk::NwkRxSecurityStats {
        self.bdb.zdo().aps().nwk().rx_security_stats()
    }

    pub fn aps_security_handshake_stats(&self) -> zigbee_aps::ApsSecurityHandshakeStats {
        self.bdb.zdo().aps().security_handshake_stats()
    }

    pub fn zdo_diagnostics(&self) -> zigbee_zdo::ZdoDiagnostics {
        self.bdb.zdo().diagnostics()
    }

    /// The software build identifier.
    pub fn sw_build_id(&self) -> &str {
        self.basic_cluster.sw_build_id()
    }

    /// The date code (Basic cluster attribute).
    pub fn date_code(&self) -> &str {
        self.basic_cluster.date_code()
    }

    /// Access the power manager (for sleep decisions).
    pub fn power(&self) -> &PowerManager {
        &self.power
    }

    /// Access the power manager mutably.
    pub fn power_mut(&mut self) -> &mut PowerManager {
        &mut self.power
    }

    /// Whether this device is configured as a sleepy end device.
    pub fn is_sleepy(&self) -> bool {
        !matches!(self.power.mode(), power::PowerMode::AlwaysOn)
    }

    /// Whether the NWK/MAC association capability keeps the receiver on when
    /// idle.
    ///
    /// The builder couples [`power::PowerMode::AlwaysOn`] to this setting, so
    /// a mains-powered [`role::EndDevice`] is an
    /// always-on end device rather than a sleepy child. Exposed for
    /// composition frontends to validate that invariant before commissioning.
    pub fn rx_on_when_idle(&self) -> bool {
        self.bdb.zdo().nwk().rx_on_when_idle()
    }

    /// Whether [`tick`](Self::tick) owns sleepy-end-device parent polling.
    ///
    /// Applications that drain a bounded parent-poll window themselves must
    /// disable this through
    /// [`DeviceBuilder::automatic_polling`](crate::builder::DeviceBuilder::automatic_polling)
    /// so each indirect frame has exactly one poll owner.
    pub const fn automatic_polling_enabled(&self) -> bool {
        self.automatic_polling
    }

    /// Whether the network state has changed since last save.
    ///
    /// Check this after `tick()` returns — if true, call `save_state(nv)`
    /// and then `clear_state_dirty()` to persist the new state.
    pub fn state_dirty(&self) -> bool {
        self.state_dirty
    }

    /// Clear the dirty flag after saving state.
    pub fn clear_state_dirty(&mut self) {
        self.state_dirty = false;
    }

    // ── Reporting / Interview Detection ────────────────────

    /// Check whether this device has any reporting configuration for a
    /// specific cluster.
    ///
    /// This includes locally installed defaults, so it answers whether the
    /// reporting engine can produce reports for the cluster, not whether a
    /// remote client completed its interview. Use
    /// [`is_cluster_remotely_configured`](Self::is_cluster_remotely_configured)
    /// for remote Configure Reporting state.
    pub fn is_cluster_reporting_configured(&self, endpoint: u8, cluster_id: u16) -> bool {
        self.reporting.has_cluster_configured(endpoint, cluster_id)
    }

    /// Count how many distinct clusters have *any* reporting configuration on
    /// an endpoint.
    ///
    /// This includes the product's own defaults installed through
    /// [`ApplicationProfile::configure_default_reporting`](crate::profile::ApplicationProfile::configure_default_reporting),
    /// so it answers "will this device send reports?", **not** "has a remote
    /// client finished configuring us?". Use
    /// [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count)
    /// for interview completion.
    pub fn configured_cluster_count(&self, endpoint: u8) -> usize {
        self.reporting.configured_cluster_count(endpoint)
    }

    // ── Remote (client-configured) reporting ───────────────

    /// The clusters a remote ZCL client has successfully configured reporting
    /// for, tracked separately from local defaults.
    ///
    /// See [`crate::remote_reporting`] for the exact recording rule.
    pub const fn remote_reporting(&self) -> &remote_reporting::RemoteReportingState {
        &self.remote_reporting
    }

    /// Whether a remote client fully configured reporting for this cluster.
    ///
    /// `true` only after a non-empty, well-formed Configure Reporting command
    /// for `(endpoint, cluster_id)` made entirely of Send-direction records in
    /// which every record returned `Success`. A locally configured default
    /// never sets this.
    pub fn is_cluster_remotely_configured(&self, endpoint: u8, cluster_id: u16) -> bool {
        self.remote_reporting.contains(endpoint, cluster_id)
    }

    /// Number of distinct clusters a remote client configured on `endpoint`.
    ///
    /// This is generic diagnostic state and may include unrelated server
    /// clusters. Do not use a bare count comparison for profile interview
    /// completion; use [`remote_reporting_covers`](Self::remote_reporting_covers)
    /// with the profile's exact expected cluster IDs, or use
    /// [`ZigbeeNode::remote_reporting_is_complete`](crate::node::ZigbeeNode::remote_reporting_is_complete).
    pub fn remote_reporting_cluster_count(&self, endpoint: u8) -> usize {
        self.remote_reporting.cluster_count(endpoint)
    }

    /// Number of cluster IDs from `expected` that a remote client has fully
    /// configured for outbound reporting on `endpoint`.
    ///
    /// Unlike [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count),
    /// unrelated clusters retained by the generic state do not inflate this
    /// profile/application progress count.
    pub fn remote_reporting_coverage(&self, endpoint: u8, expected: &[u16]) -> usize {
        expected
            .iter()
            .filter(|&&cluster_id| self.remote_reporting.contains(endpoint, cluster_id))
            .count()
    }

    /// Whether a remote client has fully configured reporting for *every*
    /// cluster in `expected` on `endpoint`.
    ///
    /// Exact-membership interview completion: unlike a bare
    /// [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count)
    /// comparison, a coordinator that configured an unrelated cluster cannot
    /// substitute for a missing expected one. Applications built on the
    /// profile/node contract get this via
    /// [`ZigbeeNode::remote_reporting_is_complete`](crate::node::ZigbeeNode::remote_reporting_is_complete);
    /// this device-level entry point serves products that compose clusters
    /// directly and pass their own expected cluster-ID list.
    pub fn remote_reporting_covers(&self, endpoint: u8, expected: &[u16]) -> bool {
        self.remote_reporting_coverage(endpoint, expected) == expected.len()
    }

    /// Forget every remotely configured cluster.
    ///
    /// Network start, resume, secured rejoin, leave, and factory-reset paths
    /// clear this automatically. This explicit API is available to
    /// applications that begin an equivalent product-specific lifecycle
    /// outside those entry points.
    pub fn reset_remote_reporting(&mut self) {
        self.remote_reporting.clear();
    }

    // ── Reporting ───────────────────────────────────────────

    /// Access the reporting engine (e.g., to configure reports).
    pub fn reporting(&self) -> &ReportingEngine {
        &self.reporting
    }

    /// Mutable access to the reporting engine.
    pub fn reporting_mut(&mut self) -> &mut ReportingEngine {
        &mut self.reporting
    }

    /// Access the underlying MAC driver (e.g., for platform-specific power management).
    pub fn mac_mut(&mut self) -> &mut M {
        self.bdb.zdo_mut().nwk_mut().mac_mut()
    }

    /// Shared access to the APS layer for role-specific management services.
    pub fn aps(&self) -> &zigbee_aps::ApsLayer<M> {
        self.bdb.zdo().aps()
    }

    /// Mutable access to the APS layer for role-specific management services.
    pub fn aps_mut(&mut self) -> &mut zigbee_aps::ApsLayer<M> {
        self.bdb.zdo_mut().aps_mut()
    }

    /// Shared access to the underlying MAC driver.
    pub fn mac(&self) -> &M {
        self.bdb.zdo().nwk().mac()
    }

    // ── Layer access (for advanced use) ─────────────────────

    /// Access the BDB layer.
    pub fn bdb(&self) -> &BdbLayer<M> {
        &self.bdb
    }

    /// Mutable access to the BDB layer.
    pub fn bdb_mut(&mut self) -> &mut BdbLayer<M> {
        &mut self.bdb
    }
}

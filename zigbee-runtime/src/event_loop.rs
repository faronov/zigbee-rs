//! Event loop — drives the Zigbee stack processing pipeline.
//!
//! The event loop is the heartbeat of a Zigbee device. It:
//! 1. Processes pending user actions (join/leave)
//! 2. Ticks the ZCL reporting engine
//! 3. Sends any due attribute reports via APS→NWK→MAC
//! 4. Manages sleep/wake for end devices
//!
//! # Usage
//! The application drives the event loop by calling `tick()` periodically
//! and `receive()` + `process_incoming()` for incoming frames:
//!
//! ```rust,no_run,ignore
//! loop {
//!     match select(device.receive(), Timer::after(Duration::from_secs(10))).await {
//!         Either::First(Ok(frame)) => {
//!             if let Some(event) = device.process_incoming(&frame) {
//!                 handle_event(event);
//!             }
//!         }
//!         Either::First(Err(_)) => {} // MAC error
//!         Either::Second(_) => {
//!             // Timer fired — tick reporting and read sensor
//!             let result = device.tick(10).await;
//!             match result {
//!                 TickResult::Event(evt) => handle_event(evt),
//!                 _ => {}
//!             }
//!         }
//!     }
//! }
//! ```

use core::future::Future;

use zigbee_aps::apsde::ApsdeDataRequest;
use zigbee_aps::{ApsAddress, ApsAddressMode, ApsStatus, ApsTxOptions};
use zigbee_mac::MacDriver;
use zigbee_types::ShortAddress;
#[cfg(any(feature = "finding-binding", feature = "finding-binding-target"))]
use zigbee_zcl::clusters::Cluster;

use crate::UserAction;

fn advance_millis(now_ms: u32, elapsed_secs: u16) -> u32 {
    now_ms.wrapping_add((elapsed_secs as u32) * 1000)
}

pub(crate) fn automatic_poll_due(
    automatic_polling: bool,
    sleepy: bool,
    commissioning_active: bool,
    interval_due: bool,
) -> bool {
    automatic_polling && sleepy && (commissioning_active || interval_due)
}

/// Map a power-manager [`SleepDecision`](crate::power::SleepDecision) to the
/// [`TickResult`] returned by the joined tick.
///
/// Factored out (and kept non-generic) so the two joined-tick tails share one
/// behaviour: a routing role reaches it through the out-of-line
/// [`ZigbeeDevice::tick_power_state`], while a sleepy end device inlines it at
/// the single tail return of [`ZigbeeDevice::tick_joined`] (compile-time
/// `CAN_ROUTE` split) so the large `TickResult` is built straight into the
/// caller instead of copied back through an extra call frame.
#[inline]
pub(crate) fn sleep_decision_to_tick(decision: crate::power::SleepDecision) -> TickResult {
    match decision {
        crate::power::SleepDecision::StayAwake => TickResult::Idle,
        crate::power::SleepDecision::LightSleep(ms) => TickResult::RunAgain(ms),
        crate::power::SleepDecision::DeepSleep(ms) => TickResult::RunAgain(ms),
    }
}

/// Events that the stack can generate for the application.
#[derive(Debug)]
pub enum StackEvent {
    /// Device joined the network successfully.
    Joined {
        short_address: u16,
        channel: u8,
        pan_id: u16,
    },
    /// Device left the network.
    Left,
    /// Attribute report received from another device.
    AttributeReport {
        src_addr: u16,
        endpoint: u8,
        cluster_id: u16,
        attr_id: u16,
    },
    /// Command received from another device.
    CommandReceived {
        src_addr: u16,
        /// Remote APS endpoint that sent the command.
        source_endpoint: u8,
        /// Local endpoint that received the command.
        endpoint: u8,
        cluster_id: u16,
        /// Whether this is a ZCL foundation or cluster-specific command.
        frame_type: zigbee_zcl::frame::ZclFrameType,
        command_id: u8,
        /// ZCL sequence number (needed for response frames).
        seq_number: u8,
        payload: heapless::Vec<u8, 64>,
    },
    /// BDB commissioning completed.
    CommissioningComplete { success: bool },
    /// Default Response received from a remote device.
    DefaultResponse {
        src_addr: u16,
        endpoint: u8,
        cluster_id: u16,
        /// The command ID that this is responding to.
        command_id: u8,
        /// Status code from the remote device.
        status: u8,
    },
    /// A remote ZCL client successfully configured attribute reporting.
    ///
    /// Emitted **only** after a non-empty, well-formed global Configure
    /// Reporting (0x06, client→server) command made entirely of Send-direction
    /// records was fully processed and *every* status record returned
    /// `Success`. An empty or malformed command, a receive-only or mixed
    /// command, an unsupported or unreportable attribute, an invalid/disabled
    /// data type, a reporting-table capacity failure, or any other
    /// unsuccessful record still produces the generic
    /// [`CommandReceived`](Self::CommandReceived) event instead, so an
    /// application keying interview completion off this event can never count
    /// a rejected or inbound-reporting-only configuration.
    ///
    /// This is what "the remote client finished configuring reporting"
    /// actually means; it is unrelated to defaults the product configured for
    /// itself (see [`crate::remote_reporting`]).
    ReportingConfigured {
        src_addr: u16,
        /// Remote APS endpoint that sent the command.
        source_endpoint: u8,
        /// Local endpoint whose cluster was configured.
        endpoint: u8,
        cluster_id: u16,
        /// Distinct clusters a remote client has now configured on
        /// `endpoint`, including this one and any unrelated server clusters.
        /// This generic count is diagnostic only; profile completion must
        /// check the profile's exact expected cluster IDs.
        configured_clusters: usize,
    },
    /// Permit joining status changed.
    PermitJoinChanged { open: bool },
    /// A parsed APSME security command is ready for Trust Center policy.
    ///
    /// The APS layer has already authenticated the transport and validated
    /// the command's wire-level invariants. Coordinator policy decides the
    /// resulting admission, key, or removal action.
    ApsSecurityIndication(zigbee_aps::apsme::ApsmeSecurityIndication),
    /// A validated, NWK-authenticated Device_annce from an operational peer.
    DeviceAnnounced {
        address: zigbee_types::IeeeAddress,
        short_address: zigbee_types::ShortAddress,
        capabilities: u8,
    },
    /// Attribute report was sent successfully.
    ReportSent,
    /// OTA: New image available from server.
    OtaImageAvailable { version: u32, size: u32 },
    /// OTA: Download progress update.
    OtaProgress { percent: u8 },
    /// OTA: Image is verified and ready for application-controlled activation.
    OtaComplete,
    /// OTA: Upgrade failed.
    OtaFailed,
    /// OTA: Server requested delayed activation — reboot after `delay_secs`.
    OtaDelayedActivation { delay_secs: u32 },
    /// Basic cluster Reset to Factory Defaults: reset application attributes
    /// only; network state, frame counters, groups, and bindings stay intact.
    BasicResetToFactoryDefaults,
    /// NWK Leave command received from coordinator — device should rejoin.
    LeaveRequested,
    /// NWK Leave command explicitly requested a secured network rejoin.
    RejoinRequested,
}

/// Whether `event` belongs to the OTA client: a command of the OTA Upgrade
/// cluster or one of the OTA status events.
pub const fn is_ota_event(event: &StackEvent) -> bool {
    matches!(
        event,
        StackEvent::CommandReceived { cluster_id, .. }
            if *cluster_id == zigbee_zcl::ClusterId::OTA_UPGRADE.0
    ) || matches!(
        event,
        StackEvent::OtaImageAvailable { .. }
            | StackEvent::OtaProgress { .. }
            | StackEvent::OtaComplete
            | StackEvent::OtaFailed
            | StackEvent::OtaDelayedActivation { .. }
    )
}

/// Stack tick result — tells the application what to do next.
#[derive(Debug)]
pub enum TickResult {
    /// Nothing happened, consider sleeping.
    Idle,
    /// Event(s) occurred — process them.
    Event(StackEvent),
    /// Stack needs to run again soon (within ms).
    RunAgain(u32),
}

/// Errors from device start/join/leave operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartError {
    /// BDB initialization failed.
    InitFailed,
    /// BDB commissioning (steering/formation) failed, with BDB status code.
    CommissioningFailed(zigbee_bdb::BdbStatus),
    /// Durable security-state storage failed.
    PersistenceFailed(crate::security_store::SecurityStoreError),
}

/// Static fresh-start selection for pending user actions.
///
/// The marker is consumed by the store-backed tick before async lowering.
/// Typed router application frontends therefore materialize only their allowed
/// join future even though the legacy generic tick remains device-type aware.
pub(crate) trait ActionStartup<R: crate::role::DeviceRole> {
    /// Whether this startup path can recover by a secured NWK rejoin. A
    /// PAN coordinator has no parent to rejoin through: its tick never
    /// awaits the rejoin sequence, so that future (the deepest stack chain
    /// of the coordinator tick) is not linked into coordinator images.
    const REJOIN: bool = true;

    fn start<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = Result<u16, StartError>>;

    fn start_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore;

    /// The secured-rejoin recovery of the storeless tick. Selected through
    /// the marker, like the fresh start, so a path without rejoin
    /// ([`Self::REJOIN`] false) never instantiates the rejoin future: a
    /// const-false branch would not remove it, the coroutine keeps every
    /// await point it was written with.
    fn retry_rejoin<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = TickResult> {
        device.retry_secure_rejoin()
    }

    /// [`Self::retry_rejoin`] for the store-backed tick.
    fn retry_rejoin_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<TickResult, crate::security_store::SecurityStoreError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        device.retry_secure_rejoin_with_security_store(store)
    }
}

pub(crate) struct DynamicActionStartup;
pub(crate) struct SteeringActionStartup;
#[cfg(any(feature = "router", test))]
pub(crate) struct CoordinatorActionStartup;
#[cfg(any(feature = "router", test))]
pub(crate) struct DistributedActionStartup;

impl<R: crate::role::DeviceRole> ActionStartup<R> for DynamicActionStartup {
    fn start<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = Result<u16, StartError>> {
        device.start()
    }

    fn start_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        device.start_or_resume_with_security_store(store)
    }
}

impl<R: crate::role::DeviceRole> ActionStartup<R> for SteeringActionStartup {
    fn start<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = Result<u16, StartError>> {
        device.start_steering()
    }

    fn start_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        device.start_or_resume_steering_with_security_store(store)
    }
}

#[cfg(any(feature = "router", test))]
impl<R: crate::role::ParentRole> ActionStartup<R> for CoordinatorActionStartup {
    const REJOIN: bool = false;

    /// Never awaited (the callers check [`ActionStartup::REJOIN`] first);
    /// a ready future, so no rejoin code is linked into coordinator images.
    fn retry_rejoin<M: MacDriver>(
        _device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = TickResult> {
        core::future::ready(TickResult::Idle)
    }

    fn retry_rejoin_with_security_store<'a, M, S>(
        _device: &'a mut crate::ZigbeeDevice<M, R>,
        _store: &'a mut S,
    ) -> impl Future<Output = Result<TickResult, crate::security_store::SecurityStoreError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        core::future::ready(Ok(TickResult::Idle))
    }

    fn start<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = Result<u16, StartError>> {
        device.start_coordinator()
    }

    fn start_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        device.start_or_resume_coordinator_with_security_store(store)
    }
}

#[cfg(any(feature = "router", test))]
impl<R: crate::role::ParentRole> ActionStartup<R> for DistributedActionStartup {
    fn start<M: MacDriver>(
        device: &mut crate::ZigbeeDevice<M, R>,
    ) -> impl Future<Output = Result<u16, StartError>> {
        device.start_distributed_network()
    }

    fn start_with_security_store<'a, M, S>(
        device: &'a mut crate::ZigbeeDevice<M, R>,
        store: &'a mut S,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: crate::security_store::SecurityStateStore,
    {
        device.start_or_resume_distributed_network_with_security_store(store)
    }
}

/// Largest Report Attributes ZCL frame: one unfragmented APS payload.
const REPORT_FRAME_CAP: usize = zigbee_aps::apsde::APS_MAX_PAYLOAD;
/// Global frame, server→client, disable default response (ZCL r8 §2.4.1.1).
const REPORT_FRAME_CONTROL: u8 = 0x18;
/// Report Attributes (ZCL r8 §2.5.11).
const REPORT_ATTRIBUTES_COMMAND: u8 = 0x0A;

/// One resolved Report Attributes destination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ReportDestination {
    mode: ApsAddressMode,
    address: ApsAddress,
    endpoint: u8,
}

impl ReportDestination {
    /// Whether an APS acknowledgement may be requested (R22 §2.2.8.4.4:
    /// never for group or broadcast delivery).
    fn is_unicast(&self) -> bool {
        match (self.mode, self.address) {
            (ApsAddressMode::Extended, _) => true,
            (ApsAddressMode::Short, ApsAddress::Short(address)) => address.0 < 0xFFF8,
            _ => false,
        }
    }
}

/// Result of sending a set of collected attribute reports.
pub(crate) struct ReportSendOutcome {
    /// Report Attributes frames accepted by APS.
    pub(crate) frames_sent: usize,
    /// A record too large for any single frame was dropped.
    pub(crate) skipped_oversize: bool,
    /// First record not handed to APS and the error that stopped sending.
    pub(crate) failure: Option<(usize, SendError)>,
}

/// Errors returned while sending application ZCL traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SendError {
    /// The device has not joined a network yet.
    NotJoined,
    /// The ZCL frame could not be serialized.
    Serialization,
    /// The serialized payload exceeded the fixed ZCL frame capacity.
    PayloadTooLong,
    /// APS rejected or failed the data request.
    Aps(ApsStatus),
}

/// Run one iteration of the Zigbee stack event loop.
///
/// This is designed for cooperative async scheduling:
/// - Call `tick()` periodically from your main loop
/// - It processes pending user actions and generates reports
/// - Returns quickly, never blocks indefinitely
///
/// The `elapsed_secs` parameter tells the reporting engine how much time
/// has passed since the last tick. Use the actual timer interval.
///
/// Pass registered cluster instances so the runtime can automatically
/// send attribute reports when they are due.
pub async fn stack_tick<M: MacDriver, R: crate::role::DeviceRole>(
    device: &mut crate::ZigbeeDevice<M, R>,
    elapsed_secs: u16,
    clusters: &mut [crate::ClusterRef<'_>],
) -> TickResult {
    device.tick(elapsed_secs, clusters).await
}

impl<M: MacDriver, R: crate::role::DeviceRole> crate::ZigbeeDevice<M, R> {
    /// Tick the Zigbee stack — process pending actions, send reports.
    ///
    /// Call this periodically. `elapsed_secs` is the time since the last tick.
    /// Pass registered cluster instances for automatic attribute reporting.
    #[inline(never)]
    pub async fn tick(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [crate::ClusterRef<'_>],
    ) -> TickResult {
        self.tick_identify_clusters(elapsed_secs);
        if let Some(action) = self.pending_action.take() {
            return self.handle_action(action).await;
        }
        if self.secure_rejoin_retry_due() {
            return self.retry_secure_rejoin().await;
        }

        self.flush_pending_responses().await;
        if !self.is_joined() {
            self.cancel_energy_scan();
            return TickResult::Idle;
        }

        // Keep this path direct: another async wrapper adds several KiB of
        // transient stack on small Series-1 devices.
        self.run_aps_maintenance().await;
        self.run_nwk_maintenance(elapsed_secs).await;
        R::ed_advance_timers(self, elapsed_secs);

        self.reporting.tick(elapsed_secs);
        #[cfg(any(feature = "finding-binding", feature = "finding-binding-target"))]
        self.apply_fb_target_request();
        #[cfg(feature = "finding-binding")]
        self.run_finding_binding_tick(elapsed_secs).await;
        #[cfg(all(feature = "finding-binding-target", not(feature = "finding-binding")))]
        self.run_finding_binding_target_tick(elapsed_secs);
        self.send_due_reports(clusters).await;
        self.update_pending_tx_flag();

        // GSDK-style event-driven commissioning: advance the unique Trust
        // Center link-key handshake before normal tick result generation.
        // A terminal transition is returned immediately. If it is still in
        // progress, continue through polling and preserve any application event
        // produced there for this tick.
        #[cfg(feature = "centralized-tclk")]
        if self.bdb.tclk_exchange_active()
            && let Some(event) = self.advance_commissioning().await
        {
            return TickResult::Event(event);
        }

        let now_ms = self.advance_power_clock(elapsed_secs);
        // The poll runs first so an End Device Timeout Response that arrives
        // this tick cancels the response wait before it is serviced. Reached
        // through the role hook so a routing monomorphization never names the
        // poll future (and therefore never links the second receive path).
        let poll_event = R::ed_run_poll(self, now_ms, clusters).await;
        R::ed_service(self).await;

        let result = if let Some(event) = poll_event {
            TickResult::Event(event)
        } else {
            self.tick_power_state(now_ms)
        };
        self.commissioning_tick_hint(result)
    }

    /// Advance post-network commissioning without a durable security store.
    ///
    /// This is the platform-independent equivalent of GSDK's scheduled
    /// update-tc-link-key event: normal maintenance runs first, then exactly
    /// one bounded security step is performed before polling/result generation.
    /// Returns `Some` only for a terminal transition.
    #[cfg(feature = "centralized-tclk")]
    async fn advance_commissioning(&mut self) -> Option<StackEvent> {
        match self.bdb.advance_tclk_exchange(None).await {
            zigbee_bdb::TclkProgress::InProgress => None,
            zigbee_bdb::TclkProgress::Complete => {
                self.state_dirty = true;
                Some(StackEvent::CommissioningComplete { success: true })
            }
            zigbee_bdb::TclkProgress::Failed(_) => {
                self.mark_left();
                Some(StackEvent::CommissioningComplete { success: false })
            }
        }
    }

    /// Shorten a non-event tick result while commissioning security is running.
    ///
    /// The handshake advances one bounded step per tick, so the application must
    /// come back quickly; an application event is never replaced by the hint.
    pub(crate) fn commissioning_tick_hint(&self, result: TickResult) -> TickResult {
        if !self.bdb.tclk_exchange_active() {
            return result;
        }
        match result {
            TickResult::Event(_) => result,
            TickResult::RunAgain(ms) => TickResult::RunAgain(ms.min(Self::COMMISSIONING_POLL_MS)),
            _ => TickResult::RunAgain(Self::COMMISSIONING_POLL_MS),
        }
    }

    async fn retry_secure_rejoin(&mut self) -> TickResult {
        log::info!("[Runtime] Retrying secure rejoin");
        match self.secure_rejoin().await {
            Ok(addr) => TickResult::Event(StackEvent::Joined {
                short_address: addr,
                channel: self.channel(),
                pan_id: self.pan_id(),
            }),
            Err(_) => TickResult::Event(StackEvent::CommissioningComplete { success: false }),
        }
    }

    #[inline(never)]
    pub(crate) async fn flush_pending_responses(&mut self) {
        while let Some(resp) = self.pending_responses.pop() {
            rt_trace!(
                "[RT] zcl_tx dst=0x{:04X} src_ep={} dst_ep={} cluster=0x{:04X} len={}",
                resp.dst_addr.0,
                resp.src_endpoint,
                resp.dst_endpoint,
                resp.cluster_id,
                resp.zcl_data.len(),
            );
            log::info!(
                "[Runtime] Sending ZCL response: dst=0x{:04X} ep={} cluster=0x{:04X} len={}",
                resp.dst_addr.0,
                resp.dst_endpoint,
                resp.cluster_id,
                resp.zcl_data.len(),
            );
            if let Err(_e) = self
                .send_zcl_frame(
                    resp.dst_addr,
                    resp.dst_endpoint,
                    resp.src_endpoint,
                    resp.cluster_id,
                    &resp.zcl_data,
                )
                .await
            {
                rt_trace!(
                    "[RT] zcl_tx_err dst=0x{:04X} cluster=0x{:04X}",
                    resp.dst_addr.0,
                    resp.cluster_id,
                );
                log::warn!(
                    "[Runtime] ZCL response send failed: dst=0x{:04X} ep={} cluster=0x{:04X}",
                    resp.dst_addr.0,
                    resp.dst_endpoint,
                    resp.cluster_id,
                );
            } else {
                rt_trace!(
                    "[RT] zcl_tx_ok dst=0x{:04X} cluster=0x{:04X}",
                    resp.dst_addr.0,
                    resp.cluster_id,
                );
            }
        }
    }

    #[inline(never)]
    pub(crate) async fn run_aps_maintenance(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        let retransmit_frames = aps.age_ack_table();
        let default_radius = aps.nwk().nib().max_depth.saturating_mul(2);
        for retransmission in retransmit_frames.iter() {
            // An APS retry repeats the *original unicast* (R22 §2.2.5.2.2).
            // Broadcasting it instead would flood the network with a frame
            // only one device expects, and the acknowledgement being waited
            // for would still never arrive.
            let sent = aps
                .nwk_mut()
                .nlde_data_request(
                    retransmission.dst_addr,
                    match retransmission.radius {
                        0 => default_radius,
                        radius => radius,
                    },
                    &retransmission.frame,
                    true,
                    true,
                )
                .await;
            if !matches!(sent, Err(zigbee_nwk::NwkStatus::ChannelAccessFailure)) {
                aps.note_repeat_on_air(retransmission);
            }
        }
        aps.age_dup_table();
        // `age_ack_table` above also drives an in-flight fragmented
        // transaction; collect its final confirm once it finished.
        #[cfg(feature = "router")]
        self.collect_fragmented_send_confirm();
    }

    /// Drive periodic NWK maintenance for this device's role.
    ///
    /// All maintenance is now selected by *static dispatch* through
    /// [`DeviceRole::run_role_nwk_maintenance`](crate::role::DeviceRole::run_role_nwk_maintenance):
    /// - a leaf [`EndDevice`](crate::role::EndDevice) ages only its small
    ///   neighbour cache (no router/parent subgraph),
    /// - a [`RelayRouter`](crate::role::RelayRouter) runs routing-only
    ///   maintenance (permit-join expiry, router / link-status / route-table /
    ///   concentrator maintenance, pending routing TX),
    /// - a [`Router`](crate::role::Router) runs the full parent maintenance
    ///   sequence plus a due Parent Announce.
    ///
    /// Because the split is by role type, a non-parent monomorphization's `tick`
    /// future never contains the child-serving futures. The routing/parent
    /// bodies are additionally gated on the `router` capability feature, so a
    /// sensor build removes them from the image entirely.
    ///
    /// A requested energy scan goes on here, so that both tick bodies do it.
    #[inline(never)]
    pub(crate) async fn run_nwk_maintenance(&mut self, elapsed_secs: u16) {
        R::run_role_nwk_maintenance(self, elapsed_secs).await;
        #[cfg(any(not(feature = "end-device"), feature = "router"))]
        await_out_of_line!(self.bdb.zdo_mut().step_energy_scan());
    }

    /// Drop a requested energy scan: the network it was asked in is gone.
    pub(crate) fn cancel_energy_scan(&mut self) {
        #[cfg(any(not(feature = "end-device"), feature = "router"))]
        self.bdb.zdo_mut().cancel_energy_scan();
    }

    /// End-device neighbour-cache aging — the leaf role's only NWK maintenance.
    ///
    /// A routing device ages the same table inside
    /// [`NwkLayer::tick_router_maintenance`], so this runs *only* for the
    /// [`EndDevice`](crate::role::EndDevice) role (dispatched from
    /// [`DeviceRole::run_role_nwk_maintenance`](crate::role::DeviceRole::run_role_nwk_maintenance))
    /// to preserve the LRU eviction ordering of its small neighbour cache
    /// without linking the routing / BTR / indirect / link-status subgraph.
    ///
    /// [`NwkLayer::tick_router_maintenance`]: zigbee_nwk::NwkLayer::tick_router_maintenance
    #[inline]
    pub(crate) fn run_end_device_nwk_maintenance(&mut self, elapsed_secs: u16) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .tick_end_device_maintenance(elapsed_secs);
    }

    /// Forwarding-only (relay) NWK maintenance — the routing subset shared by a
    /// [`RelayRouter`](crate::role::RelayRouter) and a
    /// [`Router`](crate::role::Router).
    ///
    /// Runs permit-join expiry, router / link-status / route-table /
    /// concentrator maintenance and pending routing transmission, but **no**
    /// child End Device Timeout aging, MAC parent-command servicing or Parent
    /// Announce — a relay cannot accept or serve children. Present only in
    /// `router` builds; dispatched from
    /// [`DeviceRole::run_role_nwk_maintenance`](crate::role::DeviceRole::run_role_nwk_maintenance)
    /// for the [`RelayRouter`](crate::role::RelayRouter) role.
    #[cfg(feature = "router")]
    pub(crate) async fn run_relay_nwk_maintenance(&mut self, elapsed_secs: u16) {
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        let _ = nwk.tick_permit_joining(elapsed_secs).await;
        nwk.tick_router_maintenance(elapsed_secs);
        await_out_of_line!(nwk.process_pending_routing());
    }

    /// Parent/router periodic maintenance — present only in `router` builds and
    /// dispatched only for the [`Router`](crate::role::Router) parent role.
    ///
    /// This is verbatim the pre-split maintenance sequence (Parent Announce
    /// *sending* excepted — that runs immediately after this in the role
    /// dispatch), so a router/coordinator executes exactly the same work in the
    /// same order. It extends the routing subset with the parent-only steps:
    /// End Device Timeout child aging and coupled eviction cleanup, MAC
    /// parent-command servicing and Parent Announce transaction aging. A relay
    /// or sensor never runs (or links) any of it.
    #[cfg(feature = "router")]
    pub(crate) async fn run_parent_nwk_maintenance(&mut self, elapsed_secs: u16)
    where
        R: crate::role::ParentRole,
    {
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        let _ = nwk.tick_permit_joining(elapsed_secs).await;
        nwk.tick_router_maintenance(elapsed_secs);
        // R22 End Device Timeout aging: evict end-device children that stopped
        // keeping alive. The NWK layer cleans the indirect queue, routing,
        // replay counters and MAC Frame Pending for each one; the deferred
        // Update-Device is the runtime's own coupled state.
        nwk.age_end_device_children(elapsed_secs);
        await_out_of_line!(nwk.process_pending_routing());
        self.prune_pending_child_updates();
        let _ = await_out_of_line!(self.service_parent_commands_inner());
        self.bdb
            .zdo_mut()
            .tick_parent_annce_transactions(elapsed_secs);
    }

    #[cfg(any(feature = "finding-binding", feature = "finding-binding-target"))]
    #[inline(never)]
    pub(crate) fn apply_fb_target_request(&mut self) {
        if let Some((ep, time_secs)) = self.bdb.fb_target_request.take()
            && let Some(entry) = self
                .identify_clusters
                .iter_mut()
                .find(|entry| entry.endpoint == ep)
        {
            let _ = entry.cluster.attributes_mut().set(
                zigbee_zcl::AttributeId(0x0000),
                zigbee_zcl::data_types::ZclValue::U16(time_secs),
            );
            log::info!(
                "[Runtime] F&B target: set IdentifyTime={}s on ep {}",
                time_secs,
                ep,
            );
        }
    }

    #[cfg(feature = "finding-binding")]
    #[inline(never)]
    pub(crate) async fn run_finding_binding_tick(&mut self, elapsed_secs: u16) {
        let _ = self.bdb.tick_finding_binding(elapsed_secs).await;
    }

    #[cfg(all(feature = "finding-binding-target", not(feature = "finding-binding")))]
    #[inline(never)]
    pub(crate) fn run_finding_binding_target_tick(&mut self, elapsed_secs: u16) {
        let _ = self.bdb.tick_finding_binding_target(elapsed_secs);
    }

    #[inline(never)]
    pub(crate) async fn send_due_reports(&mut self, clusters: &[crate::ClusterRef<'_>]) {
        for cr in clusters.iter() {
            let ep = cr.endpoint;
            let cid = cr.cluster.cluster_id().0;
            self.check_and_send_cluster_reports(ep, cid, cr.cluster.attributes())
                .await;
        }
    }

    pub(crate) fn update_pending_tx_flag(&mut self) {
        self.power
            .set_pending_tx(!self.pending_responses.is_empty());
    }

    pub(crate) fn advance_power_clock(&mut self, elapsed_secs: u16) -> u32 {
        self.power_now_ms = advance_millis(self.power_now_ms, elapsed_secs);
        self.power_now_ms
    }

    #[inline(never)]
    pub(crate) async fn run_sleepy_poll(
        &mut self,
        now_ms: u32,
        clusters: &mut [crate::ClusterRef<'_>],
    ) -> Option<StackEvent> {
        // Only a role that has a parent to poll materializes this branch. A
        // router/relay keeps its receiver on and takes every frame through the
        // durable receive path, so compiling the branch out removes a whole
        // second copy of `process_incoming` (and its NWK/APS instantiations)
        // from every routing image instead of leaving it as unreachable code.
        if !R::POLLS_PARENT {
            return None;
        }
        // A forced poll fetches an indirect End Device Timeout Response (or a
        // command the parent queued while we slept) and deliberately bypasses
        // the automatic-polling and sleepy gates: it is a keepalive obligation,
        // not an application poll.
        let forced = R::ed_take_forced_poll(self);
        if forced
            || automatic_poll_due(
                self.automatic_polling,
                self.is_sleepy(),
                self.bdb.tclk_exchange_active(),
                self.power.should_poll(now_ms),
            )
        {
            let indication = self.poll().await;
            // Failure accounting and recovery now live in the single `poll()`
            // choke point (which also covers application-driven OTA fast polls
            // that call `poll()` directly), so this path only needs to consume a
            // delivered frame. `forced` still selects the keepalive poll cadence
            // in the gate above.
            if let Ok(Some(frame)) = indication {
                return self.process_incoming(&frame, clusters).await;
            }
        }
        None
    }

    /// Map the power manager's sleep decision to a [`TickResult`] for a routing
    /// role.
    ///
    /// A routing device's joined tick is a large standalone future, so keeping
    /// this an out-of-line call avoids growing it. A sleepy end device instead
    /// inlines the same decision at the single tail return in
    /// [`Self::tick_joined`] (selected by the `CAN_ROUTE` role constant), which
    /// lets the large `TickResult` be constructed directly into the caller
    /// rather than copied back through an extra call frame.
    #[inline(never)]
    pub(crate) fn tick_power_state(&mut self, now_ms: u32) -> TickResult {
        sleep_decision_to_tick(self.power.decide(now_ms))
    }

    /// Handle a user-initiated action.
    ///
    /// `Toggle` is resolved to the join or leave it means for the current
    /// membership state *before* the dispatch below, so `start()` and
    /// `leave()` are each awaited from exactly one place. An `.await` embeds
    /// the awaited future's state machine in this one, so a second textual
    /// copy of either call is a second copy of the whole join or leave
    /// sequence in flash.
    #[inline(never)]
    pub(crate) async fn handle_action(&mut self, action: UserAction) -> TickResult {
        self.handle_action_with::<DynamicActionStartup>(action)
            .await
    }

    /// Handle one action with a statically selected fresh-start path.
    #[inline(never)]
    pub(crate) async fn handle_action_with<A>(&mut self, action: UserAction) -> TickResult
    where
        A: ActionStartup<R>,
    {
        let action = match action {
            UserAction::Toggle if self.is_joined() => {
                log::info!("[Runtime] User action: Toggle → Leave");
                UserAction::Leave
            }
            UserAction::Toggle => {
                log::info!("[Runtime] User action: Toggle → Join");
                UserAction::Join
            }
            other => other,
        };
        match action {
            // `Toggle` cannot reach here — it was resolved above — and is
            // folded into the join arm rather than into an unreachable branch
            // so no panic path is linked for a state that cannot occur.
            UserAction::Join | UserAction::Toggle => {
                if A::REJOIN && self.secure_rejoin_pending() {
                    return A::retry_rejoin(self).await;
                }
                log::info!("[Runtime] User action: Join");
                match A::start(self).await {
                    Ok(addr) => {
                        // The selected fresh-start path owns the single initial
                        // End Device Timeout Request for this join.
                        let ch = self.channel();
                        let pan = self.pan_id();
                        TickResult::Event(StackEvent::Joined {
                            short_address: addr,
                            channel: ch,
                            pan_id: pan,
                        })
                    }
                    Err(_) => {
                        TickResult::Event(StackEvent::CommissioningComplete { success: false })
                    }
                }
            }

            UserAction::Rejoin if A::REJOIN => {
                log::info!("[Runtime] User action: Rejoin");
                A::retry_rejoin(self).await
            }
            UserAction::Rejoin => {
                log::warn!("[Runtime] User action: Rejoin refused (PAN coordinator)");
                TickResult::Idle
            }
            UserAction::Leave => {
                log::info!("[Runtime] User action: Leave");
                let _ = self.leave().await;
                TickResult::Event(StackEvent::Left)
            }
            UserAction::PermitJoin(duration) => {
                log::info!("[Runtime] User action: PermitJoin({}s)", duration);
                let _ = self.bdb.zdo_mut().nlme_permit_joining(duration).await;
                TickResult::Event(StackEvent::PermitJoinChanged { open: duration > 0 })
            }
            UserAction::FactoryReset => {
                log::info!("[Runtime] User action: Factory Reset");
                self.factory_reset(None).await;
                TickResult::Event(StackEvent::Left)
            }
        }
    }

    /// Send a ZCL Report Attributes command for the given endpoint and cluster.
    ///
    /// Records are packed whole into as many Report Attributes frames as
    /// needed, each no larger than one unfragmented APS payload, and sent via
    /// APS→NWK→MAC. Returns [`SendError::PayloadTooLong`] when a single record
    /// can never fit a frame (it is skipped; the others are still sent), or the
    /// first send error (later records are then not sent).
    pub async fn send_report(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        report: &zigbee_zcl::foundation::reporting::ReportAttributes,
    ) -> Result<(), SendError> {
        let outcome = self
            .send_report_records(endpoint, cluster_id, &report.reports)
            .await;
        match outcome.failure {
            Some((_, error)) => Err(error),
            None if outcome.skipped_oversize => Err(SendError::PayloadTooLong),
            None => Ok(()),
        }
    }

    /// The binding at `index` of the table if it is one of
    /// `(endpoint, cluster_id)` of this node.
    fn report_binding(
        &self,
        index: usize,
        endpoint: u8,
        cluster_id: u16,
    ) -> Option<&zigbee_aps::binding::BindingDst> {
        let aps = self.bdb.zdo().aps();
        let entry = aps.binding_table().entries().get(index)?;
        (entry.src_endpoint == endpoint
            && entry.cluster_id == cluster_id
            && entry.src_addr == aps.nwk().nib().ieee_address)
            .then_some(&entry.dst)
    }

    /// Where the binding at `index` sends reports, if it is one of
    /// `(endpoint, cluster_id)` and its device's network address is known.
    #[inline(never)]
    fn bound_destination(
        &self,
        index: usize,
        endpoint: u8,
        cluster_id: u16,
    ) -> Option<ReportDestination> {
        use zigbee_aps::binding::BindingDst;

        match *self.report_binding(index, endpoint, cluster_id)? {
            BindingDst::Group(group) => Some(ReportDestination {
                mode: ApsAddressMode::Group,
                address: ApsAddress::Group(group),
                endpoint: 0xFF,
            }),
            BindingDst::Unicast {
                dst_addr,
                dst_endpoint,
            } => {
                let aps = self.bdb.zdo().aps();
                let short = if dst_addr == aps.aib().aps_trust_center_address {
                    ShortAddress::COORDINATOR
                } else {
                    aps.nwk().find_short_by_ieee(&dst_addr)?
                };
                Some(ReportDestination {
                    mode: ApsAddressMode::Short,
                    address: ApsAddress::Short(short),
                    endpoint: dst_endpoint,
                })
            }
        }
    }

    /// Whether reports for `(endpoint, cluster_id)` go to at least one device
    /// and can be acknowledged, not only to groups.
    pub fn reports_to_a_device(&self, endpoint: u8, cluster_id: u16) -> bool {
        let mut only_groups = false;
        for index in 0..self.bdb.zdo().aps().binding_table().len() {
            if let Some(destination) = self.bound_destination(index, endpoint, cluster_id) {
                if destination.is_unicast() {
                    return true;
                }
                only_groups = true;
            }
        }
        // Without a usable binding they go to the coordinator.
        !only_groups
    }

    /// Next destination of a report for `(endpoint, cluster_id)` (ZCL
    /// 2.5.11.2.1), `None` after the last one. `cursor` starts at 0.
    ///
    /// Each source binding of this node is a destination; a unicast binding
    /// to the Trust Center resolves to 0x0000 because a sleepy end device
    /// usually never learns the coordinator's IEEE↔short pairing otherwise.
    /// With no binding (or none resolvable yet) reports still go to the
    /// coordinator so default reporting works before the hub binds.
    #[inline(never)]
    fn next_report_destination(
        &self,
        endpoint: u8,
        cluster_id: u16,
        cursor: &mut usize,
    ) -> Option<ReportDestination> {
        let bindings = self.bdb.zdo().aps().binding_table().len();
        while *cursor < bindings {
            let index = *cursor;
            *cursor += 1;
            let Some(destination) = self.bound_destination(index, endpoint, cluster_id) else {
                if self.report_binding(index, endpoint, cluster_id).is_some() {
                    log::warn!(
                        "[Runtime] Report binding to unknown IEEE skipped: cluster=0x{:04X}",
                        cluster_id
                    );
                }
                continue;
            };
            // Two bindings can name one node and endpoint.
            if (0..index)
                .all(|i| self.bound_destination(i, endpoint, cluster_id) != Some(destination))
            {
                return Some(destination);
            }
        }
        if *cursor == bindings {
            *cursor += 1;
            if (0..bindings).all(|i| self.bound_destination(i, endpoint, cluster_id).is_none()) {
                return Some(ReportDestination {
                    mode: ApsAddressMode::Short,
                    address: ApsAddress::Short(ShortAddress::COORDINATOR),
                    endpoint,
                });
            }
        }
        None
    }

    /// Send a cluster-specific command from `endpoint` to every bound
    /// destination of `cluster_id`, resolved like reports (ZCL 2.5.11.2.1:
    /// with no resolvable binding it goes to the coordinator).
    ///
    /// `server_to_client` sets the ZCL direction bit. Default responses are
    /// disabled: the commands this serves (for example Poll Control
    /// Check-in) have their own response. Returns the ZCL sequence number
    /// used, or the last error when no destination took the frame.
    pub async fn send_bound_cluster_command(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        server_to_client: bool,
        command_id: u8,
        payload: &[u8],
    ) -> Result<u8, SendError> {
        if !self.is_joined() {
            return Err(SendError::NotJoined);
        }
        self.send_cluster_command(
            None,
            endpoint,
            cluster_id,
            server_to_client,
            command_id,
            payload,
        )
        .await
    }

    /// Send a cluster-specific command from `endpoint` unicast to the node
    /// whose IEEE address is `dst_ieee`, at `dst_endpoint` (the Trust
    /// Center's address is the coordinator's): for example an IAS Zone's
    /// Zone Enroll Request and Zone Status Change Notification to its CIE,
    /// the `IAS_CIE_Address` attribute (ZCL r8 §8.2.2.2.3), whatever the
    /// zone's bindings. Fails with [`ApsStatus::NoShortAddress`] while the
    /// node's network address is unknown; otherwise as
    /// [`Self::send_bound_cluster_command`].
    #[allow(clippy::too_many_arguments)]
    pub async fn send_cluster_command_to(
        &mut self,
        dst_ieee: u64,
        dst_endpoint: u8,
        endpoint: u8,
        cluster_id: u16,
        server_to_client: bool,
        command_id: u8,
        payload: &[u8],
    ) -> Result<u8, SendError> {
        if !self.is_joined() {
            return Err(SendError::NotJoined);
        }
        let ieee = dst_ieee.to_le_bytes();
        let aps = self.bdb.zdo().aps();
        let short = if ieee == aps.aib().aps_trust_center_address {
            Some(ShortAddress::COORDINATOR)
        } else {
            aps.nwk().find_short_by_ieee(&ieee)
        };
        let Some(short) = short else {
            return Err(SendError::Aps(ApsStatus::NoShortAddress));
        };
        self.send_cluster_command(
            Some(ReportDestination {
                mode: ApsAddressMode::Short,
                address: ApsAddress::Short(short),
                endpoint: dst_endpoint,
            }),
            endpoint,
            cluster_id,
            server_to_client,
            command_id,
            payload,
        )
        .await
    }

    /// One cluster-specific command frame, default response disabled, to
    /// `destination` or, without one, to every bound destination.
    async fn send_cluster_command(
        &mut self,
        destination: Option<ReportDestination>,
        endpoint: u8,
        cluster_id: u16,
        server_to_client: bool,
        command_id: u8,
        payload: &[u8],
    ) -> Result<u8, SendError> {
        const HEADER: usize = 3;
        let mut frame = [0u8; REPORT_FRAME_CAP];
        let Some(body) = frame.get_mut(HEADER..HEADER + payload.len()) else {
            return Err(SendError::PayloadTooLong);
        };
        body.copy_from_slice(payload);
        // Cluster-specific, disable default response, optional direction.
        frame[0] = 0x01 | 0x10 | if server_to_client { 0x08 } else { 0 };
        let sequence = self.next_zcl_seq();
        frame[1] = sequence;
        frame[2] = command_id;
        let mut last_error = ApsStatus::NoBoundDevice;
        let mut accepted = false;
        let mut cursor = 0;
        while let Some(dst) = match destination {
            Some(only) if cursor == 0 => {
                cursor = 1;
                Some(only)
            }
            Some(_) => None,
            None => self.next_report_destination(endpoint, cluster_id, &mut cursor),
        } {
            let req = ApsdeDataRequest {
                dst_addr_mode: dst.mode,
                dst_address: dst.address,
                dst_endpoint: dst.endpoint,
                profile_id: 0x0104, // Home Automation
                cluster_id,
                src_endpoint: endpoint,
                payload: &frame[..HEADER + payload.len()],
                tx_options: ApsTxOptions {
                    use_nwk_key: true,
                    ..ApsTxOptions::default()
                },
                radius: 0,
                alias_src_addr: None,
                alias_seq: None,
            };
            match self.bdb.zdo_mut().aps_mut().apsde_data_request(&req).await {
                Ok(_) => accepted = true,
                Err(e) => last_error = e,
            }
        }
        if accepted {
            Ok(sequence)
        } else {
            Err(SendError::Aps(last_error))
        }
    }

    /// Send `records` as one or more whole-record Report Attributes frames.
    ///
    /// Sending stops at the first failure; [`ReportSendOutcome::failure`]
    /// then identifies the first record that was not handed to APS so the
    /// caller can keep it pending.
    pub(crate) async fn send_report_records(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        records: &[zigbee_zcl::foundation::reporting::AttributeReport],
    ) -> ReportSendOutcome {
        let mut outcome = ReportSendOutcome {
            frames_sent: 0,
            skipped_oversize: false,
            failure: None,
        };
        if !self.is_joined() {
            outcome.failure = Some((0, SendError::NotJoined));
            return outcome;
        }
        // One buffer holds the whole ZCL frame: 3-byte global header followed
        // by whole records. Its size is the largest unfragmented APS payload.
        let mut zcl_buf = [0u8; REPORT_FRAME_CAP];
        let mut next = 0usize;
        while next < records.len() {
            let chunk_start = next;
            let (payload_len, after) =
                crate::zcl_wire::pack_report_records(records, next, &mut zcl_buf[3..]);
            next = after;
            if payload_len == 0 {
                log::warn!(
                    "[Runtime] Report record too large for one frame: ep={} cluster=0x{:04X}",
                    endpoint,
                    cluster_id
                );
                outcome.skipped_oversize = true;
                continue;
            }

            // Frame control: global, server→client, disable default response.
            zcl_buf[0] = REPORT_FRAME_CONTROL;
            zcl_buf[1] = self.next_zcl_seq();
            zcl_buf[2] = REPORT_ATTRIBUTES_COMMAND;

            // A chunk counts as sent when at least one destination took it;
            // only a chunk every destination refused stays pending.
            let mut accepted = false;
            let mut last_error = None;
            let mut cursor = 0;
            while let Some(dst) = self.next_report_destination(endpoint, cluster_id, &mut cursor) {
                let req = ApsdeDataRequest {
                    dst_addr_mode: dst.mode,
                    dst_address: dst.address,
                    dst_endpoint: dst.endpoint,
                    profile_id: 0x0104, // Home Automation
                    cluster_id,
                    src_endpoint: endpoint,
                    payload: &zcl_buf[..3 + payload_len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ack_request: self.report_aps_ack && dst.is_unicast(),
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                };
                match self.bdb.zdo_mut().aps_mut().apsde_data_request(&req).await {
                    Ok(_) => accepted = true,
                    Err(e) => {
                        log::warn!("[Runtime] Report send failed: {:?}", e);
                        last_error = Some(e);
                    }
                }
            }
            if !accepted {
                let error = last_error.unwrap_or(ApsStatus::NoBoundDevice);
                outcome.failure = Some((chunk_start, SendError::Aps(error)));
                return outcome;
            }
            outcome.frames_sent += 1;
            log::debug!(
                "[Runtime] Report sent: ep={} cluster=0x{:04X}",
                endpoint,
                cluster_id
            );
        }
        outcome
    }
}

#[cfg(test)]
mod tests {
    use super::{TickResult, advance_millis, automatic_poll_due, sleep_decision_to_tick};
    use crate::power::SleepDecision;

    #[test]
    fn power_clock_accumulates_elapsed_deltas() {
        let mut now_ms = 0;
        for elapsed_secs in [1, 0, 0, 1] {
            now_ms = advance_millis(now_ms, elapsed_secs);
        }
        assert_eq!(now_ms, 2_000);
    }

    #[test]
    fn commissioning_forces_automatic_sleepy_polling() {
        assert!(automatic_poll_due(true, true, true, false));
        assert!(!automatic_poll_due(false, true, true, false));
        assert!(!automatic_poll_due(true, false, true, false));
        assert!(automatic_poll_due(true, true, false, true));
        assert!(!automatic_poll_due(true, true, false, false));
    }

    #[test]
    fn sleep_decision_maps_to_tick_result() {
        // Both joined-tick tails (the router's out-of-line `tick_power_state`
        // and the sleepy end device's inlined `CAN_ROUTE` tail) funnel through
        // this one mapping, so locking it keeps the two role paths identical.
        assert!(matches!(
            sleep_decision_to_tick(SleepDecision::StayAwake),
            TickResult::Idle
        ));
        assert!(matches!(
            sleep_decision_to_tick(SleepDecision::LightSleep(1_500)),
            TickResult::RunAgain(1_500)
        ));
        assert!(matches!(
            sleep_decision_to_tick(SleepDecision::DeepSleep(60_000)),
            TickResult::RunAgain(60_000)
        ));
    }
}

#[cfg(all(test, feature = "centralized-tclk"))]
mod commissioning_tick_tests {
    //! Event-driven commissioning-security progress from the tick loop.
    //!
    //! GSDK advances the update-tc-link-key handshake from a scheduled event,
    //! independently of whatever else the stack is doing. These tests pin the
    //! platform-independent equivalent: every tick advances the handshake by
    //! exactly one bounded step while it is active, a terminal transition is
    //! reported immediately, and an ordinary application event is never
    //! replaced by the commissioning poll hint.

    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    use zigbee_bdb::TclkStage;
    use zigbee_mac::PlatformServices;
    use zigbee_mac::mock::MockMac;
    use zigbee_mac::primitives::ZigbeeBeaconPayload;
    use zigbee_mac::primitives::{
        AssociationStatus, MacFrame, MlmeAssociateConfirm, PanDescriptor, SuperframeSpec,
    };
    use zigbee_nwk::DeviceType;
    use zigbee_nwk::frames::{NwkFrameControl, NwkFrameType, NwkHeader};
    use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

    use super::{StackEvent, TickResult};
    use crate::ZigbeeDevice;
    use crate::role::EndDevice;

    const LOCAL_IEEE: IeeeAddress = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    const TC_IEEE: IeeeAddress = [0xAA; 8];
    const NETWORK_KEY: [u8; 16] = [0x5A; 16];
    const PAN: u16 = 0x1234;
    const SHORT: u16 = 0x1A2B;
    const CHANNEL: u8 = 15;

    fn block_on<F: Future>(future: F) -> F::Output {
        let mut context = Context::from_waker(Waker::noop());
        let mut future = std::pin::pin!(future);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
                return output;
            }
            std::thread::yield_now();
        }
    }

    /// A plain NWK data frame as relayed by the parent, used to model
    /// "Transport-Key received" together with the pre-installed network key.
    fn parent_relayed_frame() -> heapless::Vec<u8, 32> {
        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Data as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: false,
                source_route: false,
                dst_ieee_present: false,
                src_ieee_present: false,
                end_device_initiator: false,
            },
            dst_addr: ShortAddress(SHORT),
            src_addr: ShortAddress::COORDINATOR,
            radius: 30,
            seq_number: 1,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };
        let mut buf = [0u8; 32];
        let header_len = header.serialize(&mut buf);
        let aps = [0x00u8, 0x01, 0x00, 0x00, 0x04, 0x01, 0x01, 0x2A];
        buf[header_len..header_len + aps.len()].copy_from_slice(&aps);
        let mut frame = heapless::Vec::new();
        let _ = frame.extend_from_slice(&buf[..header_len + aps.len()]);
        frame
    }

    /// A sleepy end device parked one poll away from a joinable coordinator.
    ///
    /// BDB initialization resets the lower layers (and therefore the mock's
    /// scripted radio), so it runs *before* the coordinator is scripted.
    fn joinable_device() -> ZigbeeDevice<MockMac, EndDevice> {
        let mut device = ZigbeeDevice::builder(MockMac::new(LOCAL_IEEE))
            .device_type(DeviceType::EndDevice)
            .build();
        device.bdb_mut().initialize().expect("BDB initialize");
        {
            let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
            nwk.set_rx_on_when_idle(false);
            let mac = nwk.mac_mut();
            mac.add_beacon(PanDescriptor {
                channel: CHANNEL,
                coord_address: MacAddress::Short(PanId(PAN), ShortAddress::COORDINATOR),
                superframe_spec: SuperframeSpec {
                    association_permit: true,
                    pan_coordinator: true,
                    ..Default::default()
                },
                lqi: 200,
                security_use: false,
                zigbee_beacon: ZigbeeBeaconPayload {
                    protocol_id: 0,
                    stack_profile: 2,
                    protocol_version: 2,
                    router_capacity: true,
                    device_depth: 0,
                    end_device_capacity: true,
                    extended_pan_id: [0xBB; 8],
                    tx_offset: [0xFF; 3],
                    update_id: 0,
                },
            });
            mac.set_associate_response(MlmeAssociateConfirm {
                short_address: ShortAddress(SHORT),
                status: AssociationStatus::Success,
            });
            let frame = parent_relayed_frame();
            mac.enqueue_poll_response(MacFrame::from_slice(&frame).unwrap());
        }
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        nwk.nib_mut().security_enabled = true;
        nwk.nib_mut().outgoing_frame_counter_limit = 0x400;
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .aib_mut()
            .aps_trust_center_address = TC_IEEE;
        device
    }

    fn advance_time(device: &mut ZigbeeDevice<MockMac, EndDevice>, micros: u32) {
        block_on(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .mac_mut()
                .delay_micros(micros),
        );
    }

    fn tick(device: &mut ZigbeeDevice<MockMac, EndDevice>) -> TickResult {
        block_on(device.tick(1, &mut []))
    }

    /// Join and leave the device parked on the armed post-network handshake.
    ///
    /// This is `start()` minus its leading `initialize()` (already done while
    /// building the joinable device): the same pre-network steering and the
    /// same join completion the production entry point runs.
    fn commissioning_device() -> ZigbeeDevice<MockMac, EndDevice> {
        let mut device = joinable_device();
        block_on(device.bdb_mut().network_steering()).expect("network steering");
        assert_eq!(block_on(device.finish_join()).ok(), Some(SHORT));
        assert!(
            device.bdb().tclk_exchange_active(),
            "network-up must arm the unique-TCLK handshake"
        );
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::StartDelay)
        );
        assert!(
            device.ed_timeout().start_deferred,
            "the End Device Timeout Request waits for the unique-TCLK exchange"
        );
        device
    }

    /// A still-running unique-TCLK exchange holds the initial End Device
    /// Timeout Request back only for a bounded grace: an EmberZNet parent
    /// was seen ageing out a new child ~10 s after association while a lost
    /// Node_Desc_rsp stretched the exchange.
    #[test]
    fn tclk_exchange_defers_the_ed_timeout_request_only_briefly() {
        let mut device = commissioning_device();
        let mut ticks = 0;
        while device.ed_timeout().start_deferred && ticks < 10 {
            let _ = tick(&mut device);
            ticks += 1;
        }
        assert!(
            !device.ed_timeout().start_deferred,
            "the initial request must go out within the bounded grace"
        );
        assert!(ticks <= 3, "sent after {ticks} one-second ticks");
        assert!(
            device.bdb().tclk_exchange_active(),
            "sent by the grace bound, not by the exchange completing"
        );
        assert!(device.ed_timeout().response_remaining_secs.is_some());
    }

    /// R22 §2.2.5.2.2: an APS retransmission repeats the original *unicast*.
    /// It used to be re-sent to `0xFFFF` with radius 0, which flooded the
    /// network with a frame only one device was expecting while the
    /// acknowledgement being waited for still never arrived.
    ///
    /// It is also paced by `apscAckWaitDuration` rather than by how often
    /// maintenance happens to run: nothing goes out inside the wait window.
    #[test]
    fn an_unacknowledged_aps_unicast_is_retransmitted_to_its_own_destination() {
        let mut device = commissioning_device();
        const PEER: u16 = 0x4763;

        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .register_ack_pending(
                0x31,
                PEER,
                &[0x40, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x31],
            )
            .expect("a free ACK slot");
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .clear_tx_history();

        // Maintenance inside the acknowledgement window transmits nothing, no
        // matter how often the application runs it.
        for _ in 0..10 {
            block_on(device.run_aps_maintenance());
        }
        assert!(
            device.bdb().zdo().aps().nwk().mac().tx_history().is_empty(),
            "no retry may be sent before apscAckWaitDuration has elapsed"
        );

        advance_time(&mut device, zigbee_aps::APS_ACK_WAIT_DURATION_US);
        block_on(device.run_aps_maintenance());

        let history = device.bdb().zdo().aps().nwk().mac().tx_history();
        assert_eq!(history.len(), 1, "exactly one retransmission");
        let (_nwk, _len) = zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice())
            .expect("a parsable NWK frame");
        assert_eq!(
            _nwk.dst_addr,
            ShortAddress(PEER),
            "the retry keeps the original unicast destination, never 0xFFFF"
        );
        assert!(
            _nwk.radius > 0,
            "a retransmission must carry a usable radius"
        );
    }

    #[test]
    fn every_tick_advances_the_tclk_handshake_by_one_step() {
        let mut device = commissioning_device();

        // The start delay is short, but it is still enforced by the monotonic
        // clock rather than by tick counting.
        assert!(matches!(tick(&mut device), TickResult::RunAgain(50)));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::StartDelay)
        );

        advance_time(&mut device, 300_000);
        assert!(matches!(tick(&mut device), TickResult::RunAgain(50)));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::SendNodeDesc)
        );

        assert!(matches!(tick(&mut device), TickResult::RunAgain(50)));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::AwaitNodeDesc),
            "the tick loop must transmit Node_Desc without an extra application step"
        );
    }

    #[test]
    fn an_application_event_is_never_replaced_by_the_commissioning_hint() {
        let device = commissioning_device();
        assert!(device.bdb().tclk_exchange_active());

        // An ordinary tick result that carries an application event survives.
        assert!(matches!(
            device.commissioning_tick_hint(TickResult::Event(StackEvent::LeaveRequested)),
            TickResult::Event(StackEvent::LeaveRequested)
        ));
        // Idle and long sleeps are shortened to the commissioning cadence.
        assert!(matches!(
            device.commissioning_tick_hint(TickResult::Idle),
            TickResult::RunAgain(50)
        ));
        assert!(matches!(
            device.commissioning_tick_hint(TickResult::RunAgain(60_000)),
            TickResult::RunAgain(50)
        ));
        // A shorter deadline than the hint is preserved.
        assert!(matches!(
            device.commissioning_tick_hint(TickResult::RunAgain(10)),
            TickResult::RunAgain(10)
        ));
    }

    fn secured_parent_frame(dst: u16, frame_counter: u32) -> zigbee_mac::MacFrame {
        use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Data as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: true,
                source_route: false,
                dst_ieee_present: false,
                src_ieee_present: false,
                end_device_initiator: false,
            },
            dst_addr: ShortAddress(dst),
            src_addr: ShortAddress::COORDINATOR,
            radius: 5,
            seq_number: frame_counter as u8,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };
        // APS data, unicast to endpoint 1 / cluster 0x0006 / HA profile.
        let aps = [0x00u8, 0x01, 0x06, 0x00, 0x04, 0x01, 0x01, 0x10];
        let mut buf = [0u8; 96];
        let hdr_len = header.serialize(&mut buf);
        let sec_hdr = NwkSecurityHeader {
            security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter,
            source_address: TC_IEEE,
            key_seq_number: 0,
        };
        let sec_len = sec_hdr.serialize(&mut buf[hdr_len..]);
        let aad_len = hdr_len + sec_len;
        let ciphertext = NwkSecurity::new()
            .encrypt(&buf[..aad_len], &aps, &NETWORK_KEY, &sec_hdr)
            .expect("test frame encrypts");
        buf[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        buf[hdr_len] &= !0x07;
        zigbee_mac::MacFrame::from_slice(&buf[..aad_len + ciphertext.len()]).expect("frame fits")
    }

    /// Between the network-security reservation and the Confirm-Key commit
    /// the persisted record is uncommissioned, so the journal cannot hold
    /// replay floors. Authenticated parent traffic in that window (a relayed
    /// broadcast, an early unicast) must be processed with volatile floors
    /// instead of failing the durable receive path with `Corrupt`, which the
    /// product treats as a fatal persistence failure.
    #[test]
    fn authenticated_traffic_during_the_tclk_window_uses_volatile_replay_floors() {
        use crate::security_store::{RamSecurityStateStore, SecurityStateStore};

        let mut device = joinable_device();
        let mut store = RamSecurityStateStore::new();
        {
            let mut persistence =
                crate::CommissioningSecurityPersistence::new(&mut store).expect("persistence");
            block_on(
                device
                    .bdb_mut()
                    .network_steering_with_persistence(&mut persistence),
            )
            .expect("network steering");
            assert!(persistence.take_error().is_none());
        }
        assert_eq!(block_on(device.finish_join()).ok(), Some(SHORT));
        assert!(device.bdb().tclk_exchange_active());
        assert!(!store.load().unwrap().unwrap().commissioned);

        let indication = |frame, dst: u16| zigbee_mac::McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN), ShortAddress(dst)),
            lqi: 200,
            payload: frame,
            security_use: false,
        };
        for (dst, counter) in [(0xFFFF, 0x40), (SHORT, 0x41)] {
            let frame = secured_parent_frame(dst, counter);
            let mac_dst = if dst == 0xFFFF { 0xFFFF } else { SHORT };
            block_on(device.process_incoming_with_security_store(
                &indication(frame, mac_dst),
                &mut [],
                &mut store,
            ))
            .expect("the commissioning window must not fail the durable receive path");
        }
        assert!(device.bdb().tclk_exchange_active());
        assert!(device.is_joined());
        assert!(!store.load().unwrap().unwrap().commissioned);
    }

    /// Device joined with a durable store and parked in the unique-TCLK
    /// window: the staged record is persisted but uncommissioned.
    fn durable_commissioning_device(
        store: &mut crate::security_store::RamSecurityStateStore,
    ) -> ZigbeeDevice<MockMac, EndDevice> {
        use crate::security_store::SecurityStateStore;

        let mut device = joinable_device();
        {
            let mut persistence =
                crate::CommissioningSecurityPersistence::new(&mut *store).expect("persistence");
            block_on(
                device
                    .bdb_mut()
                    .network_steering_with_persistence(&mut persistence),
            )
            .expect("network steering");
            assert!(persistence.take_error().is_none());
        }
        assert_eq!(block_on(device.finish_join()).ok(), Some(SHORT));
        assert!(device.bdb().tclk_exchange_active());
        assert!(!store.load().unwrap().unwrap().commissioned);
        device
    }

    /// A secure-rejoin retry that becomes due inside the TCLK window has no
    /// commissioned network to rejoin. It used to fail the durable tick with
    /// `Corrupt` — which a sleepy sensor treats as a fatal persistence
    /// failure and halts on (seen on an ESP32-C6 whose TC briefly stopped
    /// acknowledging polls). The join is abandoned instead and steering can
    /// start again.
    #[test]
    fn a_rejoin_retry_inside_the_tclk_window_abandons_the_join() {
        use crate::UserAction;
        use crate::security_store::{RamSecurityStateStore, SecurityStateStore};

        for keepalive in [false, true] {
            let mut store = RamSecurityStateStore::new();
            let mut device = durable_commissioning_device(&mut store);
            if keepalive {
                // Three unacknowledged keepalive polls arm the timed retry.
                device.mac_mut().set_poll_failures(3);
                for _ in 0..3 {
                    let _ = block_on(device.poll());
                }
                assert!(device.secure_rejoin_pending());
                advance_time(&mut device, 5_000_000);
                device.mac_mut().set_tx_failures(u32::MAX);
                device.mac_mut().set_poll_failures(u32::MAX);
            } else {
                device.user_action(UserAction::Rejoin);
            }
            let result = block_on(device.tick_with_security_store(1, &mut [], &mut store))
                .expect("an uncommitted join is abandoned, not a persistence failure");
            assert!(
                matches!(
                    result,
                    TickResult::Event(StackEvent::CommissioningComplete { success: false })
                ),
                "{result:?}"
            );
            assert!(!device.is_joined());
            assert!(!device.bdb().tclk_exchange_active());
            assert!(!device.secure_rejoin_pending());
            assert!(
                store
                    .load()
                    .unwrap()
                    .is_none_or(|state| !state.commissioned)
            );
        }
    }

    /// The abandon path only trusts a record that loads: a commissioned
    /// record the end device cannot rejoin (a formed-network record) still
    /// fails closed with `Corrupt`.
    #[test]
    fn an_unrejoinable_commissioned_record_still_fails_closed() {
        use crate::UserAction;
        use crate::security_store::{
            RamSecurityStateStore, SecurityStateStore, SecurityStoreError,
        };

        let mut store = RamSecurityStateStore::new();
        let mut device = durable_commissioning_device(&mut store);
        let mut state = store.load().unwrap().unwrap();
        state.commissioned = true;
        state.short_address = 0x0000;
        state.parent_address = 0xFFFF;
        state.depth = 0;
        assert!(state.is_formed_network());
        store.store(&state).unwrap();
        device.user_action(UserAction::Rejoin);
        assert_eq!(
            block_on(device.tick_with_security_store(1, &mut [], &mut store)).err(),
            Some(SecurityStoreError::Corrupt)
        );
    }

    /// The durable tick path must behave exactly like the plain one: one
    /// bounded handshake step per tick, terminal transition reported at once.
    #[test]
    fn the_durable_tick_path_advances_the_handshake_identically() {
        use crate::security_store::RamSecurityStateStore;

        let mut device = joinable_device();
        let mut store = RamSecurityStateStore::new();
        {
            let mut persistence =
                crate::CommissioningSecurityPersistence::new(&mut store).expect("persistence");
            block_on(
                device
                    .bdb_mut()
                    .network_steering_with_persistence(&mut persistence),
            )
            .expect("network steering");
            assert!(persistence.take_error().is_none());
        }
        assert_eq!(block_on(device.finish_join()).ok(), Some(SHORT));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::StartDelay)
        );

        let mut durable_tick = |device: &mut ZigbeeDevice<MockMac, EndDevice>| {
            block_on(device.tick_with_security_store(1, &mut [], &mut store)).expect("durable tick")
        };

        assert!(matches!(
            durable_tick(&mut device),
            TickResult::RunAgain(50)
        ));
        advance_time(&mut device, 300_000);
        assert!(matches!(
            durable_tick(&mut device),
            TickResult::RunAgain(50)
        ));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::SendNodeDesc)
        );
        assert!(matches!(
            durable_tick(&mut device),
            TickResult::RunAgain(50)
        ));
        assert_eq!(
            device.bdb().tclk_exchange_stage(),
            Some(TclkStage::AwaitNodeDesc)
        );

        // Nothing answers, so the handshake fails strictly and the durable path
        // reports it exactly like the plain tick.
        let mut terminal = None;
        for _ in 0..512 {
            match durable_tick(&mut device) {
                TickResult::Event(event) => {
                    terminal = Some(event);
                    break;
                }
                _ => advance_time(&mut device, 500_000),
            }
        }
        assert!(matches!(
            terminal,
            Some(StackEvent::CommissioningComplete { success: false })
        ));
        assert!(!device.bdb().tclk_exchange_active());
        assert!(!device.is_joined());
    }

    #[test]
    fn a_terminal_handshake_failure_is_reported_from_the_tick_loop() {
        let mut device = commissioning_device();

        // The mock coordinator answers nothing, so every message budget runs
        // out and the exchange fails inside the overall deadline.
        let mut terminal = None;
        for _ in 0..512 {
            match tick(&mut device) {
                TickResult::Event(event) => {
                    terminal = Some(event);
                    break;
                }
                _ => advance_time(&mut device, 500_000),
            }
        }

        assert!(
            matches!(
                terminal,
                Some(StackEvent::CommissioningComplete { success: false })
            ),
            "a failed R21+ initial join must be reported, not silently retried"
        );
        assert!(!device.bdb().tclk_exchange_active());
        assert!(
            !device.is_joined(),
            "a failed initial join must never stay commissioned"
        );
    }
}

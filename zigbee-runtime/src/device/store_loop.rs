//! The `SecurityStateStore`-backed event loop: durable receive and sleepy
//! poll, the role-typed `tick_with_*_security_store` entry points,
//! commissioning progress, application actions, secured-rejoin retries, and
//! the pending Device_annce flush.

use crate::*;

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Process an incoming frame with crash-safe counter maintenance.
    pub async fn process_incoming_with_security_store<S: SecurityStateStore>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        self.process_incoming_with_security_store_mode::<S, false>(indication, clusters, store)
            .await
    }

    /// Run one sleepy-poll cycle and consume the delivered frame through the
    /// *durable* receive path.
    ///
    /// A sleepy end device receives nearly all of its addressed traffic as a
    /// poll response, so this is the path that matters for R22 §4.5.2 frame
    /// counter / replay durability: the delivered frame must commit its NWK
    /// replay counter and any lifecycle transition to the security journal
    /// exactly like a frame taken by the main receive path. `DEFER_RESET`
    /// mirrors the calling tick so Leave/factory-reset ordering is identical
    /// on both paths.
    ///
    /// Routing roles never reach here — see
    /// [`DeviceRole::ed_run_poll_with_security_store`].
    #[inline(never)]
    pub(crate) async fn run_sleepy_poll_with_security_store<
        S: SecurityStateStore,
        const DEFER_RESET: bool,
    >(
        &mut self,
        now_ms: u32,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        // A forced poll fetches an indirect End Device Timeout Response (or a
        // command the parent queued while we slept) and deliberately bypasses
        // the automatic-polling and sleepy gates: it is a keepalive
        // obligation, not an application poll.
        let forced = R::ed_take_forced_poll(self);
        if !forced
            && !event_loop::automatic_poll_due(
                self.automatic_polling,
                self.is_sleepy(),
                self.bdb.tclk_exchange_active(),
                self.power.should_poll(now_ms),
            )
        {
            return Ok(None);
        }
        // Failure accounting and recovery live in the single `poll()` choke
        // point (which also covers application-driven OTA fast polls), so this
        // path only needs to consume a delivered frame.
        let Ok(Some(frame)) = self.poll().await else {
            return Ok(None);
        };
        self.process_incoming_with_security_store_mode::<S, DEFER_RESET>(&frame, clusters, store)
            .await
    }

    /// Process one frame while leaving application-owned reset/recommission
    /// cleanup to the composition root.
    ///
    /// An accepted `Mgmt_Leave_req` still commits its security-state transition
    /// before the APS ACK and `Mgmt_Leave_rsp`; only the later cross-journal
    /// child/APS/application cleanup remains deferred.
    ///
    /// An occupied binding transaction returns `SecurityStoreError::Full`
    /// without processing the new frame. Save the APS tables and complete the
    /// pending binding transaction before receiving another frame.
    pub async fn process_incoming_with_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        self.process_incoming_with_security_store_mode::<S, true>(indication, clusters, store)
            .await
    }

    async fn process_incoming_with_security_store_mode<
        S: SecurityStateStore,
        const DEFER_RESET: bool,
    >(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Binding transaction must complete before another receive");
            return Err(SecurityStoreError::Full);
        }
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        let durable_replay = self.replay_floors_can_be_durable(store)?;
        self.set_nwk_lifecycle_persistence_enabled(true);
        self.set_network_key_persistence_enabled(true);
        self.defer_aps_ack = true;
        let mut replay_error = None;
        let event = {
            let mut replay_commit = |replay| {
                if !durable_replay {
                    return true;
                }
                match store.commit_replay_counter(replay) {
                    Ok(()) => true,
                    Err(error) => {
                        replay_error = Some(error);
                        false
                    }
                }
            };
            self.process_incoming_with_replay_commit(
                indication,
                clusters,
                &mut replay_commit,
                false,
            )
            .await
        };
        if let Some(error) = replay_error {
            self.defer_aps_ack = false;
            self.deferred_mgmt_leave = None;
            self.bdb.zdo_mut().aps_mut().discard_pending_aps_ack();
            self.abort_nwk_lifecycle_persistence();
            self.abort_network_key_persistence();
            self.bdb.zdo_mut().aps_mut().abort_data_persistence();
            return Err(error);
        }
        if self.binding_persistence_pending() {
            // The composition must save its APS snapshot before either replay
            // floor becomes durable or any ACK/response can escape.
            self.defer_aps_ack = false;
            return Ok(event);
        }
        let trust_center_removal = core::mem::take(&mut self.trust_center_removal_pending);
        let deferred_mgmt_leave = self.deferred_mgmt_leave.take();
        // A rejoin request (parent NWK Leave with rejoin, parent left, address
        // conflict) can arrive before the initial commissioning committed —
        // e.g. a parent ages out a child whose unique-TCLK exchange is still
        // running. No commissioned network exists to rejoin, so the join is
        // abandoned like a failed TCLK exchange and steering restarts.
        let commissioning_abandoned = deferred_mgmt_leave.is_none()
            && !trust_center_removal
            && matches!(
                event.as_ref(),
                Some(event_loop::StackEvent::RejoinRequested)
            )
            && (self.bdb.tclk_exchange_active() || Self::commissioning_uncommitted(store));
        let event = if commissioning_abandoned {
            log::warn!(
                "[Runtime] Rejoin requested before commissioning committed — abandoning the join"
            );
            self.abandon_uncommitted_commissioning();
            Some(event_loop::StackEvent::CommissioningComplete { success: false })
        } else {
            event
        };
        let persist_result = (|| {
            if trust_center_removal || commissioning_abandoned {
                self.factory_reset_security_state(store)?;
            } else {
                match &event {
                    Some(event_loop::StackEvent::RejoinRequested) => {
                        self.persist_rejoin_pending(store, true)?;
                    }
                    Some(event_loop::StackEvent::Left | event_loop::StackEvent::LeaveRequested) => {
                        self.factory_reset_security_state(store)?;
                    }
                    _ => {}
                }
            }
            if !trust_center_removal && !commissioning_abandoned && deferred_mgmt_leave.is_none() {
                self.refresh_security_state(store)?;
                self.tombstone_retired_security_state_replay_counters(store)?;
                if let Some(replay) = self.pending_network_key_replay()
                    && durable_replay
                {
                    store.commit_replay_counter(security_store::PersistentReplayCounter::Aps(
                        replay,
                    ))?;
                }
                if let Some(replay) = self.bdb.zdo().aps().pending_data_replay()
                    && durable_replay
                {
                    store.commit_replay_counter(security_store::PersistentReplayCounter::Aps(
                        replay,
                    ))?;
                }
            }
            Ok(())
        })();
        self.defer_aps_ack = false;
        match persist_result {
            Ok(()) => {
                self.bdb.zdo_mut().aps_mut().complete_data_persistence();
                if let Some((_, persistence)) = self.pending_nwk_lifecycle_replay() {
                    match persistence {
                        zigbee_nwk::nlde::NwkLifecyclePersistence::ChildState => {}
                        _ if trust_center_removal
                            || commissioning_abandoned
                            || matches!(
                                event.as_ref(),
                                Some(
                                    event_loop::StackEvent::Left
                                        | event_loop::StackEvent::LeaveRequested
                                )
                            ) =>
                        {
                            self.abort_nwk_lifecycle_persistence();
                        }
                        _ => {
                            // The snapshot above committed the lifecycle
                            // state; the NWK floor itself is RAM-only.
                            self.bdb
                                .zdo_mut()
                                .nwk_mut()
                                .complete_lifecycle_persistence()
                                .await;
                        }
                    }
                } else {
                    self.abort_nwk_lifecycle_persistence();
                }
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .complete_network_key_persistence();
                if let Some(pending) = deferred_mgmt_leave {
                    let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
                    if self
                        .bdb
                        .zdo_mut()
                        .send_deferred_mgmt_leave_response(
                            pending.source,
                            pending.transaction_sequence,
                        )
                        .await
                        .is_err()
                    {
                        log::warn!(
                            "[Runtime] Mgmt_Leave response failed after durable leave intent"
                        );
                    }
                    if pending.request.remove_children {
                        log::info!(
                            "[Runtime] Mgmt_Leave remove-children requested; local leave clears child state"
                        );
                    }
                    self.remote_reporting.clear();
                    let leave_result = self
                        .bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(pending.request.rejoin)
                        .await;
                    if pending.request.rejoin {
                        self.bdb.zdo_mut().nwk_mut().set_joined(false);
                        self.reset_identify_clusters();
                        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    } else {
                        if leave_result.is_err() {
                            log::warn!(
                                "[Runtime] Mgmt_Leave notification failed; clearing local NWK state"
                            );
                            let _ = self.bdb.zdo_mut().nlme_reset(false);
                        }
                        self.mark_left();
                    }
                    return Ok(event);
                }
                if matches!(
                    event.as_ref(),
                    Some(event_loop::StackEvent::RejoinRequested)
                ) {
                    // The only queue this drains on an end device is its own
                    // address-conflict status. It deliberately runs after the
                    // rejoin intent snapshot and NWK replay floor above, so a
                    // received frame cannot expose 0x0D traffic before both
                    // authenticated receive effects are durable.
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .complete_pending_end_device_conflict_announcement()
                        .await;
                }
                self.flush_pending_device_announce_with_security_store(store)
                    .await?;
                #[cfg(any(feature = "application-link-key-installation", feature = "router"))]
                let aps_ack_ready = {
                    #[cfg(feature = "application-link-key-installation")]
                    let application_key_persistence_pending =
                        self.application_key_persistence_pending();
                    #[cfg(not(feature = "application-link-key-installation"))]
                    let application_key_persistence_pending = false;
                    #[cfg(feature = "router")]
                    let security_indication_pending =
                        self.security_indication_persistence_pending();
                    #[cfg(not(feature = "router"))]
                    let security_indication_pending = false;
                    !application_key_persistence_pending && !security_indication_pending
                };
                #[cfg(not(any(
                    feature = "application-link-key-installation",
                    feature = "router"
                )))]
                let aps_ack_ready = true;
                if aps_ack_ready {
                    let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
                }
                // Our own fragmented data may go out only once this frame's
                // security effects are durable, like the APS ACK above.
                #[cfg(feature = "router")]
                self.service_fragmented_send().await;
                if trust_center_removal {
                    if self
                        .bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(false)
                        .await
                        .is_err()
                    {
                        let _ = self.bdb.zdo_mut().nlme_reset(false);
                    }
                    self.mark_left();
                }
                Ok(event)
            }
            Err(error) => {
                self.bdb.zdo_mut().aps_mut().discard_pending_aps_ack();
                self.bdb.zdo_mut().aps_mut().abort_data_persistence();
                self.abort_nwk_lifecycle_persistence();
                self.abort_network_key_persistence();
                Err(error)
            }
        }
    }

    pub(crate) fn persist_rejoin_pending<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        pending: bool,
    ) -> Result<(), SecurityStoreError> {
        let mut state = Self::load_valid_security_state(store)?;
        if !state.commissioned {
            return Err(SecurityStoreError::Corrupt);
        }
        if state.rejoin_pending != pending {
            state.rejoin_pending = pending;
            store.store(&state)?;
        }
        Ok(())
    }

    /// Tick reporting and pending responses with crash-safe counter
    /// maintenance.
    pub fn tick_with_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        #[cfg(any(feature = "router", test))]
        let future = self
            .tick_with_security_store_mode::<S, event_loop::DynamicActionStartup, false>(
                elapsed_secs,
                clusters,
                store,
            );
        #[cfg(not(any(feature = "router", test)))]
        let future = self
            .tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, false>(
                elapsed_secs,
                clusters,
                store,
            );
        future
    }

    /// Tick with pending Join/Toggle actions restricted to Network Steering.
    ///
    /// This is the store-backed tick used by end-device, relay, and parent
    /// router compositions. Its action dispatcher cannot construct the
    /// coordinator formation future.
    pub fn tick_with_steering_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        self.tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Steering-only tick that reports a reset action before mutating durable
    /// security state.
    pub fn tick_with_steering_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        self.tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Tick with pending Join/Toggle actions restricted to coordinator
    /// formation.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_coordinator_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::CoordinatorActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Coordinator tick that reports a reset action before mutating durable
    /// security state.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_coordinator_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::CoordinatorActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Tick with pending Join/Toggle actions restricted to distributed
    /// router-owned network formation.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_distributed_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::DistributedActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Distributed-router tick that reports a reset action before mutating
    /// durable security state.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_distributed_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::DistributedActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    #[inline(never)]
    async fn tick_with_security_store_mode<
        S: SecurityStateStore,
        A: event_loop::ActionStartup<R>,
        const DEFER_RESET: bool,
    >(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError> {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Binding transaction must complete before ticking");
            return Err(SecurityStoreError::Full);
        }
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        self.flush_pending_device_announce_with_security_store(store)
            .await?;
        self.tick_identify_clusters(elapsed_secs);
        #[cfg(feature = "router")]
        if self.pending_action.is_none()
            && let Some(indication) = self.take_pending_security_indication()
        {
            return Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::ApsSecurityIndication(indication),
            ));
        }
        let security_reset_action = matches!(
            self.pending_action,
            Some(UserAction::Leave | UserAction::FactoryReset)
        ) || (matches!(self.pending_action, Some(UserAction::Toggle))
            && self.is_joined());
        // A PAN coordinator never rejoins (`A::REJOIN` is false): it ignores
        // Leave requests (NWK and Mgmt_Leave), has no parent, and its
        // journal record cannot carry a pending rejoin (`validate`). A rejoin
        // armed anyway is dropped here, explicitly, rather than left pending.
        if !A::REJOIN && self.secure_rejoin_pending() {
            log::error!("[Runtime] PAN coordinator: dropping a pending secure rejoin");
            self.secure_rejoin_retry_at = None;
        }
        // A user action that asks for recovery and a due automatic retry both
        // resolve to the same secured rejoin. They are selected together so
        // that rejoin is awaited from a single place: an `.await` embeds the
        // awaited future here, and a second copy of this one would carry a
        // second copy of the whole secured-rejoin sequence in flash.
        let recovery_action = A::REJOIN
            && self.secure_rejoin_pending()
            && matches!(
                self.pending_action,
                Some(UserAction::Join | UserAction::Rejoin | UserAction::Toggle)
            );
        let rejoin_now = A::REJOIN
            && (recovery_action
                || (self.pending_action.is_none() && self.secure_rejoin_retry_due()));
        let result = if security_reset_action {
            self.pending_action = None;
            if !DEFER_RESET {
                await_out_of_line!(self.factory_reset_with_security_store(store)).map_err(
                    |error| match error {
                        event_loop::StartError::PersistenceFailed(error) => error,
                        _ => SecurityStoreError::Hardware,
                    },
                )?;
            }
            event_loop::TickResult::Event(event_loop::StackEvent::Left)
        } else if rejoin_now {
            // Already `None` on the due-retry path; consumed here on the
            // user-action path so the action is not replayed next tick.
            self.pending_action = None;
            await_out_of_line!(A::retry_rejoin_with_security_store(self, store))?
        } else {
            if let Some(action) = self.pending_action.take() {
                if matches!(action, UserAction::Join | UserAction::Toggle) {
                    log::info!("[Runtime] User action: Join");
                    match await_out_of_line!(A::start_with_security_store(self, store)) {
                        Ok(addr) => event_loop::TickResult::Event(event_loop::StackEvent::Joined {
                            short_address: addr,
                            channel: self.channel(),
                            pan_id: self.pan_id(),
                        }),
                        Err(event_loop::StartError::PersistenceFailed(error)) => {
                            return Err(error);
                        }
                        Err(_) => event_loop::TickResult::Event(
                            event_loop::StackEvent::CommissioningComplete { success: false },
                        ),
                    }
                } else {
                    await_out_of_line!(
                        self.handle_action_with_security_store::<A, S>(action, store)
                    )?
                }
            } else {
                await_out_of_line!(self.flush_pending_responses());
                if !self.is_joined() {
                    self.cancel_energy_scan();
                    event_loop::TickResult::Idle
                } else {
                    // Still driven straight from this tick: wrapping the
                    // sequence in a further `async fn` adds several KiB of
                    // transient stack on Series-1 devices. `await_out_of_line!`
                    // keeps each step's state pinned right here and moves only
                    // its code out of this coroutine.
                    await_out_of_line!(self.run_aps_maintenance());
                    await_out_of_line!(self.run_nwk_maintenance(elapsed_secs));
                    // A leaf has no routing maintenance, but an authenticated
                    // Network Update still changes its PAN after the R22
                    // delivery interval. It can also owe the required
                    // 0xFFFD status for its own address conflict. Run only
                    // that bounded lifecycle subset; routers drain it from
                    // their normal pending-routing maintenance above.
                    if !R::CAN_ROUTE {
                        await_out_of_line!(
                            self.bdb
                                .zdo_mut()
                                .aps_mut()
                                .nwk_mut()
                                .process_pending_end_device_lifecycle()
                        );
                    }
                    R::ed_advance_timers(self, elapsed_secs);

                    self.reporting.tick(elapsed_secs);
                    #[cfg(any(feature = "finding-binding", feature = "finding-binding-target"))]
                    self.apply_fb_target_request();
                    #[cfg(feature = "finding-binding")]
                    await_out_of_line!(self.run_finding_binding_tick(elapsed_secs));
                    #[cfg(all(
                        feature = "finding-binding-target",
                        not(feature = "finding-binding")
                    ))]
                    self.run_finding_binding_target_tick(elapsed_secs);
                    await_out_of_line!(self.send_due_reports(clusters));
                    self.update_pending_tx_flag();

                    // Advance commissioning before polling/result generation.
                    // A terminal transition wins immediately; otherwise the
                    // poll still runs and any application event it produces is
                    // returned without being replaced by commissioning.
                    #[cfg(feature = "centralized-tclk")]
                    if self.bdb.tclk_exchange_active()
                        && let Some(event) = await_out_of_line!(
                            self.advance_commissioning_with_security_store(store)
                        )?
                    {
                        self.refresh_security_state(store)?;
                        self.tombstone_retired_security_state_replay_counters(store)?;
                        return Ok(event_loop::TickResult::Event(event));
                    }

                    let now_ms = self.advance_power_clock(elapsed_secs);
                    let poll_event =
                        await_out_of_line!(
                            R::ed_run_poll_with_security_store::<M, S, DEFER_RESET>(
                                self, now_ms, clusters, store
                            )
                        )?;
                    await_out_of_line!(R::ed_service(self));

                    if let Some(event) = poll_event {
                        event_loop::TickResult::Event(event)
                    } else if R::CAN_ROUTE {
                        self.tick_power_state(now_ms)
                    } else {
                        event_loop::sleep_decision_to_tick(self.power.decide(now_ms))
                    }
                }
            }
        };
        let result = self.commissioning_tick_hint(result);
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        Ok(result)
    }

    /// Advance the event-driven unique Trust Center link-key exchange by one
    /// bounded step using the durable security store for persistence.
    ///
    /// Network security was reserved before `Device_annce`; here the unique
    /// TCLK/counter is reserved before Verify-Key and the commissioned network
    /// is committed only after a successful Confirm-Key. Returns a
    /// `CommissioningComplete` event on a terminal transition.
    #[cfg(feature = "centralized-tclk")]
    async fn advance_commissioning_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        if !self.bdb.tclk_exchange_active() {
            return Ok(None);
        }
        let progress = {
            let mut persistence = CommissioningSecurityPersistence::new(store)?;
            let progress = self.bdb.advance_tclk_exchange(Some(&mut persistence)).await;
            if let Some(error) = persistence.take_error() {
                return Err(error);
            }
            progress
        };
        match progress {
            zigbee_bdb::TclkProgress::InProgress => Ok(None),
            zigbee_bdb::TclkProgress::Complete => {
                self.state_dirty = true;
                log::info!("[Runtime] Commissioning security complete — network committed");
                Ok(Some(event_loop::StackEvent::CommissioningComplete {
                    success: true,
                }))
            }
            zigbee_bdb::TclkProgress::Failed(status) => {
                log::warn!("[Runtime] Commissioning security failed: {:?}", status);
                // BDB already reset NWK/MAC and cleared the on-network flag;
                // mirror that in the runtime so we stop servicing consistently.
                self.mark_left();
                Ok(Some(event_loop::StackEvent::CommissioningComplete {
                    success: false,
                }))
            }
        }
    }

    /// Handle one queued user action entirely on the durable path.
    ///
    /// The storeless [`ZigbeeDevice::handle_action_with`] sibling is a single
    /// generic function whose arms cover the whole lifecycle, so naming it
    /// from this tick links a *volatile twin of every lifecycle transition* —
    /// `A::start`, `retry_secure_rejoin`, `secure_rejoin` (and through it a
    /// second `NwkLayer::join_via_rejoin` monomorphization), `leave` and
    /// `factory_reset` — beside the durable versions the product actually
    /// runs. Runtime interception in the caller cannot remove them: the arms
    /// are emitted at monomorphization time regardless of reachability.
    ///
    /// Every arm here therefore resolves to the security-store equivalent, so
    /// a `Rejoin` or `PermitJoin` serviced from this tick commits its result
    /// to the security journal exactly like the paths the caller intercepts.
    async fn handle_action_with_security_store<A, S: SecurityStateStore>(
        &mut self,
        action: UserAction,
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError>
    where
        A: event_loop::ActionStartup<R>,
    {
        let action = match action {
            UserAction::Toggle if self.is_joined() => UserAction::Leave,
            UserAction::Toggle => UserAction::Join,
            other => other,
        };
        match action {
            // `Toggle` cannot reach here — it was resolved above — and is
            // folded into the join arm so no panic path is linked for a state
            // that cannot occur.
            UserAction::Join | UserAction::Toggle => {
                if A::REJOIN && self.secure_rejoin_pending() {
                    return await_in_place!(A::retry_rejoin_with_security_store(self, store));
                }
                log::info!("[Runtime] User action: Join");
                match await_in_place!(A::start_with_security_store(self, store)) {
                    Ok(addr) => Ok(event_loop::TickResult::Event(
                        event_loop::StackEvent::Joined {
                            short_address: addr,
                            channel: self.channel(),
                            pan_id: self.pan_id(),
                        },
                    )),
                    Err(event_loop::StartError::PersistenceFailed(error)) => Err(error),
                    Err(_) => Ok(event_loop::TickResult::Event(
                        event_loop::StackEvent::CommissioningComplete { success: false },
                    )),
                }
            }
            UserAction::Rejoin if A::REJOIN => {
                log::info!("[Runtime] User action: Rejoin");
                await_in_place!(A::retry_rejoin_with_security_store(self, store))
            }
            UserAction::Rejoin => {
                log::warn!("[Runtime] User action: Rejoin refused (PAN coordinator)");
                Ok(event_loop::TickResult::Idle)
            }
            UserAction::Leave | UserAction::FactoryReset => {
                log::info!("[Runtime] User action: Leave/Factory Reset");
                self.factory_reset_with_security_store(store)
                    .await
                    .map_err(|error| match error {
                        event_loop::StartError::PersistenceFailed(error) => error,
                        _ => SecurityStoreError::Hardware,
                    })?;
                Ok(event_loop::TickResult::Event(event_loop::StackEvent::Left))
            }
            UserAction::PermitJoin(duration) => {
                log::info!("[Runtime] User action: PermitJoin({}s)", duration);
                let _ = self.bdb.zdo_mut().nlme_permit_joining(duration).await;
                Ok(event_loop::TickResult::Event(
                    event_loop::StackEvent::PermitJoinChanged { open: duration > 0 },
                ))
            }
        }
    }

    /// A retry armed while the initial commissioning was still staged
    /// (keepalive failures or a user action inside the unique-TCLK window):
    /// no commissioned network exists to rejoin, so the join is abandoned and
    /// steering restarts, exactly as for a rejoin request in that window.
    /// Returns whether it was abandoned. A record that fails to load is not
    /// "uncommitted" and still fails closed in the caller.
    ///
    /// Out of line so the loaded record stays out of the rejoin chain's
    /// async frames (stack-gated on BL702).
    #[inline(never)]
    fn abandon_uncommitted_rejoin_retry<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        if !Self::commissioning_uncommitted(store) {
            return Ok(false);
        }
        log::warn!(
            "[Runtime] Secure-rejoin retry before commissioning committed — abandoning the join"
        );
        self.secure_rejoin_retry_at = None;
        self.abandon_uncommitted_commissioning();
        self.factory_reset_security_state(store)?;
        Ok(true)
    }

    pub(crate) async fn retry_secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError> {
        if self.abandon_uncommitted_rejoin_retry(store)? {
            return Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::CommissioningComplete { success: false },
            ));
        }
        log::info!("[Runtime] Retrying persisted rejoin policy");
        match await_in_place!(self.rejoin_with_security_store(store)) {
            Ok(addr) => Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::Joined {
                    short_address: addr,
                    channel: self.channel(),
                    pan_id: self.pan_id(),
                },
            )),
            Err(event_loop::StartError::PersistenceFailed(error)) => Err(error),
            Err(_) => Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::CommissioningComplete { success: false },
            )),
        }
    }

    pub(crate) async fn flush_pending_device_announce_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        if !self.is_joined() || !self.bdb.zdo().nwk().nib().device_announce_pending {
            return Ok(());
        }
        match self.send_device_annce().await {
            Ok(()) => {
                self.bdb
                    .zdo_mut()
                    .nwk_mut()
                    .nib_mut()
                    .device_announce_pending = false;
                self.refresh_security_state(store)?;
            }
            Err(error) => {
                log::warn!("[Runtime] Pending Device_annce failed: {:?}", error);
            }
        }
        Ok(())
    }

    /// Re-send Device_annce broadcast. Useful after join to retry if
    /// the coordinator missed the initial announcement.
    pub async fn send_device_annce(&mut self) -> Result<(), zigbee_zdo::ZdpStatus> {
        let nwk_addr = self.bdb.zdo().local_nwk_addr();
        let ieee_addr = self.bdb.zdo().local_ieee_addr();
        self.bdb.zdo_mut().device_annce(nwk_addr, ieee_addr).await
    }
}

//! End-device role: the End Device Timeout client (negotiation, response
//! wait, retries) and parent keepalive with its poll/failure accounting.

use crate::*;

/// End-device-only access to the R22 End Device Timeout **client** lifecycle
/// state.
///
/// The client state lives in [`EndDeviceState`](crate::role::EndDeviceState),
/// reached through the [`EndDeviceRole`](crate::role::EndDeviceRole) accessors,
/// so a leaf `EndDevice` is the only role that can name it — a relay/router
/// carries neither the state nor these helpers.
impl<M: MacDriver, R: crate::role::EndDeviceRole> ZigbeeDevice<M, R> {
    /// Shared access to the client End Device Timeout state.
    #[inline]
    pub(crate) fn ed_timeout(&self) -> &EndDeviceTimeoutState {
        R::ed_timeout(&self.role_state)
    }

    /// Exclusive access to the client End Device Timeout state.
    #[inline]
    pub(crate) fn ed_timeout_mut(&mut self) -> &mut EndDeviceTimeoutState {
        R::ed_timeout_mut(&mut self.role_state)
    }

    /// Reset the client lifecycle to its fresh, unjoined state.
    ///
    /// Used by Leave / factory reset via the [`DeviceRole::ed_reset`] hook and
    /// at the start of a fresh negotiation / resume.
    #[inline]
    pub(crate) fn reset_end_device_timeout_state(&mut self) {
        *self.ed_timeout_mut() = EndDeviceTimeoutState::new();
    }
}

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Send an End Device Timeout Request (0x0B) to the parent and arm the
    /// client-side response handling.
    ///
    /// A successful transmission schedules a forced MAC poll for the next
    /// runtime tick (the response is delivered indirectly, so a sleepy device
    /// has to fetch it within the parent's transaction persistence), starts a
    /// bounded response wait, and resets the recurring keepalive interval.
    ///
    /// Never fails a join, resume or tick: a transmission failure only feeds
    /// the bounded keepalive-failure counter.
    ///
    /// Bounded on [`EndDeviceRole`](crate::role::EndDeviceRole): the End Device
    /// Timeout *client* is a leaf-only obligation, so this API exists only on an
    /// end-device-typed device rather than as a success-shaped no-op on a
    /// router/relay.
    pub async fn send_ed_timeout_request(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.send_ed_timeout_request_tracked().await;
    }

    /// Whether the local device negotiates an End Device Timeout at all.
    pub(crate) fn negotiates_end_device_timeout(&self) -> bool {
        self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::EndDevice
    }

    pub(crate) fn end_device_timeout_snapshot(&self) -> EndDeviceTimeoutSnapshot {
        let nib = self.bdb.zdo().nwk().nib();
        EndDeviceTimeoutSnapshot {
            parent_information: nib.parent_information,
            parent_information_valid: nib.parent_information_valid,
            end_device_timeout: nib.end_device_timeout,
            requested_end_device_timeout: nib.requested_end_device_timeout,
            accepts: nib.end_device_timeout_accepts,
        }
    }

    /// Keepalive method implied by the negotiated `nwkParentInformation`.
    ///
    /// A parent that answered with no bits set is a pre-R22 parent: it ages
    /// children on MAC Data Poll only, so polling is the right keepalive.
    /// An unanswered negotiation has to assume nothing and re-run the
    /// request instead.
    fn end_device_keepalive_method(&self) -> KeepaliveMethod {
        let nib = self.bdb.zdo().nwk().nib();
        if !nib.parent_information_valid {
            return KeepaliveMethod::TimeoutRequest;
        }
        if nib.parent_information == 0
            || nib.parent_information & zigbee_nwk::frames::PARENT_INFO_MAC_DATA_POLL_KEEPALIVE != 0
        {
            KeepaliveMethod::MacDataPoll
        } else {
            KeepaliveMethod::TimeoutRequest
        }
    }

    /// Recurring keepalive interval in seconds.
    ///
    /// Strictly below the timeout currently in effect — a third of it — so
    /// two consecutive missed keepalives still leave a margin before the
    /// parent ages the child out of its table.
    pub(crate) fn end_device_keepalive_interval_secs(&self) -> u32 {
        (self.bdb.zdo().nwk().nib().end_device_timeout_seconds() / 3).max(1)
    }

    fn reset_end_device_keepalive(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        let interval = self.end_device_keepalive_interval_secs();
        self.ed_timeout_mut().keepalive_remaining_secs = Some(interval);
    }

    /// Schedule a MAC poll on the next tick regardless of the sleepy-poll
    /// gates, so an indirect response or command can be retrieved.
    pub(crate) fn force_end_device_poll(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.ed_timeout_mut().forced_poll = true;
    }

    /// Consume the forced-poll request, if one is scheduled.
    pub(crate) fn take_forced_poll(&mut self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        core::mem::take(&mut self.ed_timeout_mut().forced_poll)
    }

    /// Whether a MAC Data Poll refreshes this device's entry in the parent's
    /// child table.
    ///
    /// True only after the parent explicitly advertised MAC Data Poll
    /// keepalive, or answered with no bits (the pre-R22 poll-aging behavior).
    ///
    /// While parent information is unknown, ordinary application polls must
    /// not postpone the next 0x0B: the parent may support only End Device
    /// Timeout Request keepalive, in which case successful polls do not reset
    /// its child-aging timer.
    fn mac_poll_refreshes_parent_timer(&self) -> bool {
        let nib = self.bdb.zdo().nwk().nib();
        nib.parent_information_valid
            && (nib.parent_information == 0
                || nib.parent_information & zigbee_nwk::frames::PARENT_INFO_MAC_DATA_POLL_KEEPALIVE
                    != 0)
    }

    /// Note a completed MAC poll for the End Device Timeout lifecycle.
    pub(crate) fn note_end_device_poll(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() || !self.mac_poll_refreshes_parent_timer() {
            return;
        }
        self.reset_end_device_keepalive();
    }

    /// Count one failed poll to the parent (forced keepalive *or*
    /// application-driven, e.g. an OTA fast poll) and, once a small bounded
    /// threshold is reached, hand recovery to the existing secured-rejoin retry
    /// path.
    ///
    /// A recovery is only *scheduled* once: while a secure rejoin is already
    /// pending, further no-ACK polls neither advance the counter nor re-arm the
    /// retry deadline. This prevents a persistently silent parent — which under
    /// an OTA fast-poll cadence can produce many failures per second — from
    /// repeatedly pushing the retry out (a recovery storm / livelock) and lets
    /// the scheduled rejoin actually fire.
    pub(crate) fn record_end_device_keepalive_failure(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.record_parent_failure(false);
    }

    /// Count a poll that was never sent because the channel was busy.
    ///
    /// It says nothing about the parent, so it weighs only a third of an
    /// unanswered one. It still counts: a device that stays shut out of its
    /// channel has no connection either.
    pub(crate) fn record_busy_poll(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.record_parent_failure(true);
    }

    /// Count one failure and schedule the secured rejoin once those since the
    /// last contact weigh as much as [`Self::ED_TIMEOUT_MAX_FAILURES`]
    /// unanswered polls.
    #[inline(never)]
    fn record_parent_failure(&mut self, busy: bool)
    where
        R: crate::role::EndDeviceRole,
    {
        if self.secure_rejoin_pending() {
            return;
        }
        let state = self.ed_timeout_mut();
        if busy {
            state.busy_polls = state.busy_polls.saturating_add(1);
        } else {
            state.failures = state.failures.saturating_add(1);
        }
        let weight = u16::from(state.failures) * u16::from(Self::BUSY_POLLS_PER_FAILURE)
            + u16::from(state.busy_polls);
        let limit =
            u16::from(Self::ED_TIMEOUT_MAX_FAILURES) * u16::from(Self::BUSY_POLLS_PER_FAILURE);
        if weight < limit {
            return;
        }
        state.failures = 0;
        state.busy_polls = 0;
        log::warn!("[Runtime] Polls to parent failing — scheduling secure rejoin");
        self.schedule_secure_rejoin_retry();
        if let Some(SecureRejoinRetry::At(deadline)) = self.secure_rejoin_retry_at {
            self.ed_timeout_mut().keepalive_rejoin_at = Some(deadline);
        }
    }

    pub(crate) fn record_end_device_keepalive_success(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        let state = self.ed_timeout_mut();
        state.failures = 0;
        state.busy_polls = 0;
        // The parent acknowledged again before the keepalive retry it caused
        // became due (e.g. a Trust Center that stopped acknowledging for a
        // few hundred milliseconds while writing flash): the evidence is
        // gone, so that retry — and only that one — is cancelled. A retry
        // already collapsed to `Due`, or re-armed by another cause, stays.
        if let Some(deadline) = state.keepalive_rejoin_at.take()
            && self.secure_rejoin_retry_at == Some(SecureRejoinRetry::At(deadline))
        {
            log::info!("[Runtime] Parent answered again — keepalive secure rejoin cancelled");
            self.secure_rejoin_retry_at = None;
        }
    }

    /// Transmit an End Device Timeout Request and arm the response handling.
    /// Returns whether the frame was actually transmitted.
    #[inline(never)]
    async fn send_ed_timeout_request_tracked(&mut self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() {
            return false;
        }
        match self.bdb.zdo_mut().nwk_mut().send_ed_timeout_request().await {
            Ok(()) => {
                self.ed_timeout_mut().response_remaining_secs =
                    Some(Self::ED_TIMEOUT_RESPONSE_WAIT_SECS);
                // The parent answers with an indirect frame, so a sleepy
                // device must poll for it before transaction persistence
                // expires.
                self.force_end_device_poll();
                self.reset_end_device_keepalive();
                self.record_end_device_keepalive_success();
                true
            }
            Err(status) => {
                log::warn!("[Runtime] ED Timeout Request failed: {:?}", status);
                // Retry through the normal keepalive cadence rather than
                // spinning here; a join must not fail because of this frame.
                self.reset_end_device_keepalive();
                self.record_end_device_keepalive_failure();
                false
            }
        }
    }

    /// Begin a fresh End Device Timeout negotiation after a real join or a
    /// secured rejoin.
    ///
    /// The NWK layer already reset the negotiation at the authoritative
    /// parent-assignment point, so this only clears the client-side timers and
    /// sends exactly one initial request. Called from every path that
    /// establishes a new parent relationship; the silent persisted resume uses
    /// [`Self::resume_end_device_timeout`] instead.
    ///
    /// On a fresh centralized join the request is *deferred* until
    /// commissioning security is established (see
    /// [`Self::end_device_security_ready`]): sent while the network key is
    /// missing or right after network-up, it was observed on hardware (CC2340)
    /// to go unanswered (the parent is still re-delivering the Transport-Key)
    /// and only the bounded retransmission recovered it. A still-running
    /// unique-TCLK exchange holds it back only for
    /// [`Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS`], because a parent may age out
    /// a child that has not negotiated its timeout (observed on PB-03F with
    /// an IKEA EmberZNet parent). The deferred start is sent from
    /// [`Self::service_end_device_timeout`] with the full retry budget intact.
    #[inline(never)]
    pub(crate) async fn begin_end_device_timeout_negotiation(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.reset_end_device_timeout_state();
        if !self.negotiates_end_device_timeout() {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        self.reset_end_device_keepalive();
        if !self.end_device_security_ready() {
            log::info!("[Runtime] ED Timeout Request deferred until security is established");
            self.ed_timeout_mut().start_deferred = true;
            self.ed_timeout_mut().deferred_secs = 0;
            return;
        }
        // A transmission failure is deliberately ignored here: the join or
        // rejoin has already succeeded and the recurring keepalive owns
        // recovery.
        self.send_ed_timeout_request_tracked().await;
    }

    /// Whether NWK security is usable for the End Device Timeout exchange:
    /// an unsecured network, or a network key is installed and either no
    /// unique Trust Center link-key exchange is still in progress or it has
    /// already held the request back for
    /// [`ED_TIMEOUT_TCLK_DEFER_MAX_SECS`](Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS).
    fn end_device_security_ready(&self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        let nwk = self.bdb.zdo().nwk();
        let key_ready = !nwk.nib().security_enabled || nwk.security().active_key().is_some();
        key_ready
            && (!self.bdb.tclk_exchange_active()
                || self.ed_timeout().deferred_secs >= Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS)
    }

    /// Choose the first keepalive after a silent persisted resume.
    ///
    /// The stored parent relationship is still in force, so a device whose
    /// parent advertised MAC Data Poll keepalive (or answered with no bits, a
    /// pre-R22 parent) refreshes it with a forced poll. That poll also
    /// retrieves any frame the parent already has queued for us, so choosing
    /// the cheap keepalive never drops a pending indirect frame. Only a
    /// bit1-only parent, or a relationship that was never negotiated, needs a
    /// fresh End Device Timeout Request.
    #[inline(never)]
    pub(crate) async fn resume_end_device_timeout(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.reset_end_device_timeout_state();
        if !self.negotiates_end_device_timeout() {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        self.reset_end_device_keepalive();
        match self.end_device_keepalive_method() {
            KeepaliveMethod::MacDataPoll => self.force_end_device_poll(),
            KeepaliveMethod::TimeoutRequest => {
                self.send_ed_timeout_request_tracked().await;
            }
        }
    }

    /// Age the End Device Timeout timers by one tick.
    ///
    /// Pure state, run before the tick's polling so a response that arrives in
    /// the same tick can still cancel an expired wait.
    pub(crate) fn advance_end_device_timeout(&mut self, elapsed_secs: u16)
    where
        R: crate::role::EndDeviceRole,
    {
        self.ed_timeout_mut().advance(elapsed_secs);
        // The parent keeps the answer for about 8 s only, less than a slow
        // poll period, and may not have had it ready at the first poll.
        if elapsed_secs > 0 && self.awaits_timeout_answer() {
            self.force_end_device_poll();
        }
    }

    /// Whether a parent that has answered before owes an answer now. One that
    /// never did may not know the command: a device must not stay awake for it
    /// at every keepalive.
    pub(crate) fn awaits_timeout_answer(&self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        let state = self.ed_timeout();
        (state.response_remaining_secs.is_some() || state.unanswered_rejoin_at.is_some())
            && self.bdb.zdo().nwk().nib().parent_information_valid
    }

    /// The parent answered an End Device Timeout Request, if only to refuse:
    /// it knows this device, so a rejoin for want of an answer is off.
    pub(crate) fn note_timeout_answer(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if let Some(deadline) = self.ed_timeout_mut().unanswered_rejoin_at.take()
            && self.secure_rejoin_retry_at == Some(SecureRejoinRetry::At(deadline))
        {
            log::info!("[Runtime] Parent answered after all — secure rejoin cancelled");
            self.secure_rejoin_retry_at = None;
        }
    }

    /// Run the due End Device Timeout work for this tick.
    ///
    /// Ordered after the tick's polling: a forced poll scheduled by the
    /// previous tick has already run, so an outstanding response wait that is
    /// still armed here really did expire.
    #[inline(never)]
    pub(crate) async fn service_end_device_timeout(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() || !self.is_joined() {
            return;
        }

        if self.ed_timeout().start_deferred {
            // Nothing else runs until the initial request has gone out: the
            // keepalive must not race the deferred negotiation.
            if !self.end_device_security_ready() {
                return;
            }
            self.ed_timeout_mut().start_deferred = false;
            self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
            self.reset_end_device_keepalive();
            if self.bdb.tclk_exchange_active() {
                log::info!(
                    "[Runtime] Network key installed, TCLK exchange still running — sending ED Timeout Request"
                );
            } else {
                log::info!("[Runtime] Security established — sending ED Timeout Request");
            }
            self.send_ed_timeout_request_tracked().await;
            return;
        }

        if self.ed_timeout().response_remaining_secs == Some(0) {
            self.ed_timeout_mut().response_remaining_secs = None;
            if self.ed_timeout().retries_left > 0 {
                self.ed_timeout_mut().retries_left -= 1;
                log::warn!("[Runtime] ED Timeout Response missing — retransmitting");
                self.send_ed_timeout_request_tracked().await;
                return;
            }
            let nib = self.bdb.zdo().nwk().nib();
            if nib.parent_information_valid
                && self.end_device_keepalive_method() == KeepaliveMethod::TimeoutRequest
            {
                // R22 §3.6.10.3: a parent that wants these requests as the
                // keepalive answered before and does not now, so it no longer
                // knows this device (parent link failure). It may still
                // acknowledge every poll; that does not cancel this rejoin. A
                // late answer does, so the NWK layer keeps waiting for one.
                log::warn!("[Runtime] Parent stopped answering the keepalive — secure rejoin");
                self.reset_end_device_keepalive();
                // A retry armed by failed polls becomes this one; one that
                // something else armed stays as it is.
                let by_polls = self.ed_timeout_mut().keepalive_rejoin_at.take().is_some();
                let pending = self.secure_rejoin_pending();
                if !pending {
                    self.schedule_secure_rejoin_retry();
                }
                if (by_polls || !pending)
                    && let Some(SecureRejoinRetry::At(deadline)) = self.secure_rejoin_retry_at
                {
                    self.ed_timeout_mut().unanswered_rejoin_at = Some(deadline);
                }
                return;
            }
            // Give up on this negotiation round: the parent information stays
            // invalid and the recurring keepalive falls back to the default
            // enumeration a R22 parent applies anyway. The join is untouched.
            log::warn!("[Runtime] ED Timeout negotiation unanswered — using default timeout");
            self.bdb
                .zdo_mut()
                .nwk_mut()
                .cancel_ed_timeout_response_wait();
            self.reset_end_device_keepalive();
            return;
        }

        if self.ed_timeout().keepalive_remaining_secs != Some(0) {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        match self.end_device_keepalive_method() {
            KeepaliveMethod::MacDataPoll => {
                // Schedule the poll rather than performing it here: the
                // shared forced-poll path routes any frame the parent had
                // queued through `process_incoming`, so choosing the cheap
                // keepalive never drops a pending indirect frame.
                self.reset_end_device_keepalive();
                self.force_end_device_poll();
            }
            KeepaliveMethod::TimeoutRequest => {
                self.send_ed_timeout_request_tracked().await;
            }
        }
    }

    /// Apply the client-side effect of an End Device Timeout Response that the
    /// NWK layer accepted while processing an incoming frame.
    ///
    /// The NWK layer deliberately reports no lifecycle outcome for 0x0C, so
    /// the change is detected by comparing the NIB negotiation fields around
    /// NWK processing.
    #[inline(never)]
    pub(crate) async fn apply_end_device_timeout_change(&mut self, before: EndDeviceTimeoutSnapshot)
    where
        R: crate::role::EndDeviceRole,
    {
        let after = self.end_device_timeout_snapshot();
        if after == before {
            return;
        }

        // Only the durably persisted fields make the application state dirty;
        // the accept counter is a local observation, not persisted state.
        if after.parent_information != before.parent_information
            || after.parent_information_valid != before.parent_information_valid
            || after.end_device_timeout != before.end_device_timeout
        {
            self.state_dirty = true;
        }

        if after.requested_end_device_timeout < before.requested_end_device_timeout {
            // Refused: retry immediately with the lowered enumeration. The NWK
            // layer floors the walk at the default, so this can never retry
            // below it. A refusal of the default itself settles the
            // negotiation (`end_device_timeout_accepts`).
            self.ed_timeout_mut().response_remaining_secs = None;
            self.note_timeout_answer();
            self.send_ed_timeout_request_tracked().await;
            return;
        }

        if after.accepts != before.accepts {
            // Accepted: the negotiation is complete for this parent, including
            // a recurring keepalive that re-confirmed an unchanged timeout.
            self.ed_timeout_mut().response_remaining_secs = None;
            self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
            self.note_timeout_answer();
            self.reset_end_device_keepalive();
            self.record_end_device_keepalive_success();
        }
    }
}

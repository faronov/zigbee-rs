//! End Device Timeout client and keepalive accounting.

use super::*;

#[test]
fn a_fresh_join_negotiation_sends_exactly_one_long_timeout_request() {
    // `finish_join()` is the single choke point every fresh join and
    // secured rejoin passes through, so proving it here proves `start()`,
    // `start_with_security_store()`, the steering branch of
    // `start_or_resume_with_security_store()`, `secure_rejoin()` and the
    // `UserAction::Join`/`Toggle` handlers, which have no request of their
    // own. A full BDB steering join cannot be driven to completion against
    // `MockMac` — nothing transports the network key — so the assertion is
    // made at the shared choke point rather than through a fake join.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().clear_tx_history();
    device.reset_end_device_timeout_state();
    // A real join renegotiates from scratch at the NWK parent-assignment
    // point.
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .reset_end_device_timeout_negotiation();

    block_on(device.finish_join()).unwrap();

    assert_eq!(
        ed_timeout_requests(&device),
        std::vec![[ED_TIMEOUT_ENUM_REQUESTED, 0x00]],
        "a fresh join sends exactly one request, with the reserved byte clear"
    );
    assert!(
        device.ed_timeout().forced_poll,
        "the indirect response needs a forced poll on the next tick"
    );
}

#[test]
fn a_join_still_succeeds_when_the_initial_request_cannot_be_transmitted() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().clear_tx_history();
    device.mac_mut().set_tx_failures(64);
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .reset_end_device_timeout_negotiation();

    let address = block_on(device.finish_join())
        .expect("a join must not fail because a keepalive frame did not go out");

    assert_eq!(address, OUR_SHORT);
    assert!(device.is_joined());
    assert!(
        !device.secure_rejoin_pending(),
        "a single keepalive failure must not schedule a rejoin"
    );
    assert!(
        device.ed_timeout().keepalive_remaining_secs.is_some(),
        "the recurring keepalive owns recovery after a failed request"
    );
}

#[test]
fn the_initial_request_waits_for_the_network_key_and_keeps_its_retries() {
    // Regression (CC2340 HIL): the first request of a fresh join went out
    // before commissioning security was settled and was never answered;
    // only the bounded retransmission recovered it.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().clear_tx_history();
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .nib_mut()
        .reset_end_device_timeout_negotiation();
    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .security_mut()
        .clear_network_keys();

    block_on(device.finish_join()).unwrap();
    assert!(
        ed_timeout_requests(&device).is_empty(),
        "no request may leave before the network key is installed"
    );
    assert!(device.ed_timeout().start_deferred);
    let _ = block_on(device.tick(1, &mut []));
    assert!(ed_timeout_requests(&device).is_empty());

    device
        .bdb
        .zdo_mut()
        .nwk_mut()
        .security_mut()
        .set_network_key(NETWORK_KEY, 0);
    let _ = block_on(device.tick(1, &mut []));

    assert_eq!(
        ed_timeout_requests(&device),
        std::vec![[ED_TIMEOUT_ENUM_REQUESTED, 0x00]],
        "exactly one initial request once security is established"
    );
    assert!(!device.ed_timeout().start_deferred);
    assert_eq!(
        device.ed_timeout().retries_left,
        ZigbeeDevice::<MockMac>::ED_TIMEOUT_MAX_RETRIES,
        "the deferred start keeps the full retransmission budget"
    );
    assert!(device.ed_timeout().response_remaining_secs.is_some());
}

#[test]
fn end_device_tick_runs_common_nwk_maintenance_and_the_ed_timeout_client() {
    // A non-routing end device links no parent/router maintenance, but the
    // joined tick must still run the role-independent NWK maintenance
    // (neighbour-cache aging via `run_common_nwk_maintenance`) and keep the
    // End Device Timeout *client* alive. This proves the maintenance split
    // preserved the mandatory common end-device tick work.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().clear_tx_history();

    // A neighbour learned from a Device_annce (not our parent) starts at
    // age 0 and is never reset by parent traffic, so its age tracks exactly
    // how many seconds of common maintenance the tick applied.
    const NEIGHBOUR: [u8; 8] = [0xC7; 8];
    device
        .bdb
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .update_neighbor_address(ShortAddress(0x2345), NEIGHBOUR);
    assert_eq!(neighbour_age(&device, &NEIGHBOUR), Some(0));

    // The End Device Timeout client is armed after a resume — the common,
    // non-router keepalive path the split must preserve.
    assert!(
        device.ed_timeout().keepalive_remaining_secs.is_some(),
        "a resumed end device tracks its keepalive countdown"
    );

    let _ = block_on(device.tick(5, &mut []));

    assert_eq!(
        neighbour_age(&device, &NEIGHBOUR),
        Some(5),
        "run_common_nwk_maintenance ages the end-device neighbour cache once per elapsed second"
    );
    assert!(
        device.ed_timeout().keepalive_remaining_secs.is_some(),
        "the End Device Timeout client stays armed across the tick"
    );
}

#[test]
fn silent_resume_forces_a_poll_for_a_poll_aging_parent() {
    for (info, valid) in [(0x01, true), (0x03, true), (0x00, true)] {
        let (mut device, _store) = resumed_end_device(negotiated_state(info, valid, 14));

        assert!(
            ed_timeout_requests(&device).is_empty(),
            "info=0x{info:02X}: a poll-aging parent needs no fresh negotiation"
        );
        let polls_before = device.mac().poll_count();
        // A default-built device is AlwaysOn and would never poll
        // automatically, so any poll here proves the forced-poll bypass.
        assert!(!device.is_sleepy());
        let _ = block_on(device.tick(1, &mut []));
        assert_eq!(
            device.mac().poll_count(),
            polls_before + 1,
            "info=0x{info:02X}: the resume keepalive must force one poll"
        );
    }
}

#[test]
fn silent_resume_requests_a_timeout_for_request_only_or_unknown_parents() {
    for (info, valid) in [(0x02, true), (0x00, false)] {
        let (device, _store) = resumed_end_device(negotiated_state(info, valid, 8));

        assert_eq!(
            ed_timeout_requests(&device).len(),
            1,
            "info=0x{info:02X} valid={valid}: a poll would not refresh the parent timer"
        );
    }
}

#[test]
fn a_forced_poll_retrieves_the_indirect_response_and_persists_it() {
    let (mut device, mut store) = resumed_end_device(negotiated_state(0x00, false, 8));
    assert_eq!(ed_timeout_requests(&device).len(), 1);

    device
        .mac_mut()
        .enqueue_poll_response(ed_timeout_response(0x00, 0x01, 1));
    let _ = block_on(device.tick(1, &mut []));

    let nib = device.bdb.zdo().nwk().nib();
    assert!(nib.parent_information_valid);
    assert_eq!(nib.parent_information, 0x01);
    assert_eq!(nib.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);
    assert!(device.state_dirty());

    assert!(device.refresh_security_state(&mut store).unwrap());
    let stored = store.load().unwrap().unwrap();
    assert!(stored.parent_information_valid);
    assert_eq!(stored.parent_information, 0x01);
    assert_eq!(stored.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);

    // A reboot restores the negotiated relationship and then only polls.
    let (rebooted, _store) = resumed_end_device(stored);
    assert!(ed_timeout_requests(&rebooted).is_empty());
    let nib = rebooted.bdb.zdo().nwk().nib();
    assert!(nib.parent_information_valid);
    assert_eq!(nib.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);
}

#[test]
fn a_refused_timeout_is_retried_one_step_lower_and_never_below_the_default() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
    device.mac_mut().clear_tx_history();

    // Enough refusals to walk the request all the way to the floor and
    // then several more. Each response needs a fresh NWK frame counter so
    // the replay window accepts it.
    for counter in 1..=u32::from(ED_TIMEOUT_ENUM_REQUESTED - ED_TIMEOUT_ENUM_DEFAULT + 3) {
        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(0x01, 0x02, counter));
        let _ = block_on(device.tick(1, &mut []));
    }

    let requests = ed_timeout_requests(&device);
    assert!(!requests.is_empty());
    let lowest = requests.iter().map(|request| request[0]).min().unwrap();
    assert_eq!(
        lowest, ED_TIMEOUT_ENUM_DEFAULT,
        "refusals must never retry below the default enumeration"
    );
    assert!(
        requests.iter().all(|request| request[1] == 0),
        "the reserved End Device Configuration byte stays clear"
    );
    assert!(
        !device.bdb.zdo().nwk().nib().parent_information_valid,
        "a refusal never validates parent information"
    );
}

#[test]
fn an_unanswered_negotiation_retries_twice_and_falls_back_to_the_default() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
    device.mac_mut().clear_tx_history();

    // Each tick advances well past the bounded response wait.
    for _ in 0..6 {
        let _ = block_on(device.tick(30, &mut []));
    }

    assert_eq!(
        ed_timeout_requests(&device).len(),
        2,
        "exactly the bounded retransmission budget is spent"
    );
    let nib = device.bdb.zdo().nwk().nib();
    assert!(!nib.parent_information_valid);
    assert_eq!(
        nib.end_device_timeout, ED_TIMEOUT_ENUM_DEFAULT,
        "the recurring fallback is the default enumeration"
    );
    assert!(device.is_joined(), "a silent parent must not undo the join");

    device
        .mac_mut()
        .enqueue_poll_response(ed_timeout_response(0x00, 0x03, 1));
    device.force_end_device_poll();
    let _ = block_on(device.tick(1, &mut []));
    assert!(
        !device.bdb.zdo().nwk().nib().parent_information_valid,
        "a response after the retry round was abandoned must be ignored"
    );
}

/// R22 §3.6.10.3: no End Device Timeout Response from a parent whose only
/// keepalive is the request means the parent no longer knows this device. It
/// still acknowledges the polls, which must not hide that.
#[test]
fn a_request_only_parent_that_stops_answering_triggers_the_secure_rejoin() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    for _ in 0..3 {
        assert!(!device.secure_rejoin_pending(), "two repeats first");
        let _ = block_on(device.tick(30, &mut []));
    }
    assert!(device.secure_rejoin_pending());
    block_on(device.poll()).unwrap();
    assert!(
        device.secure_rejoin_pending(),
        "an acknowledged poll does not cancel it"
    );
    assert!(
        device.is_joined(),
        "it stays usable until the rejoin starts"
    );

    // A parent that never answered may not know the command at all, and one
    // that ages its children by their polls needs no answer.
    for (info, valid) in [(0x00, false), (0x01, true), (0x03, true)] {
        let (mut device, _store) = resumed_end_device(negotiated_state(info, valid, 14));
        for _ in 0..6 {
            device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
            let _ = block_on(device.tick(30, &mut []));
        }
        assert!(
            !device.secure_rejoin_pending(),
            "info=0x{info:02X} valid={valid}"
        );
    }
}

/// A device whose request-only parent has left three requests unanswered.
fn unanswered_end_device() -> ZigbeeDevice<MockMac> {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    for _ in 0..3 {
        let _ = block_on(device.tick(30, &mut []));
    }
    assert!(device.secure_rejoin_pending());
    device
}

/// The parent keeps its answer for about 8 s, less than a slow poll period:
/// the device stays awake for it and polls every second, no more often.
#[test]
fn an_answer_that_is_due_keeps_the_device_polling() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    assert!(device.has_pending_protocol_work());
    for _ in 0..3 {
        let _ = block_on(device.tick(1, &mut []));
        assert!(!device.take_forced_poll(), "one poll per second");
        let polls = device.mac().joined_poll_count();
        let _ = block_on(device.tick(0, &mut []));
        assert_eq!(device.mac().joined_poll_count(), polls);
    }
    assert_eq!(device.mac().joined_poll_count(), 3);
    device
        .mac_mut()
        .enqueue_poll_response(ed_timeout_response(0x00, 0x02, 1));
    let _ = block_on(device.tick(1, &mut []));
    assert!(!device.has_pending_protocol_work());
    assert!(!device.secure_rejoin_pending());

    // Not for a parent that never answered: that would be every keepalive.
    let (device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
    assert!(device.ed_timeout().response_remaining_secs.is_some());
    assert!(!device.has_pending_protocol_work());
}

/// An answer in the seconds before the rejoin starts shows that the parent
/// knows the device. Rejoining could cost it its place: a parent that is full
/// does not offer itself.
#[test]
fn a_late_answer_cancels_the_rejoin_for_want_of_one() {
    for (status, info) in [(0x00, 0x02), (0x01, 0x00)] {
        let mut device = unanswered_end_device();
        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(status, info, 1));
        let _ = block_on(device.tick(1, &mut []));
        assert!(!device.secure_rejoin_pending(), "status {status}");
    }

    // A rejoin that something else asked for since stays.
    let mut device = unanswered_end_device();
    device.secure_rejoin_retry_at = Some(crate::SecureRejoinRetry::Due);
    device.note_timeout_answer();
    assert!(device.secure_rejoin_pending());
}

/// A retry armed by failed polls is cancelled by the next acknowledged one.
/// With the request unanswered as well it is not.
#[test]
fn an_unanswered_request_takes_over_the_retry_of_failed_polls() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    device.ed_timeout_mut().retries_left = 0;
    device.ed_timeout_mut().response_remaining_secs = Some(0);
    device.mac_mut().set_poll_failures(3);
    for _ in 0..3 {
        assert!(block_on(device.poll()).is_err());
    }
    assert!(device.ed_timeout().keepalive_rejoin_at.is_some());
    block_on(device.service_end_device_timeout());
    block_on(device.poll()).unwrap();
    assert!(device.secure_rejoin_pending());
}

/// A parent that refuses even the default timeout answers all the same.
#[test]
fn a_refusal_is_an_answer() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 8));
    let nib = device.bdb.zdo_mut().nwk_mut().nib_mut();
    nib.requested_end_device_timeout = ED_TIMEOUT_ENUM_DEFAULT;
    for counter in 1..=12 {
        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(0x01, 0x00, counter));
        let _ = block_on(device.tick(6, &mut []));
        assert!(!device.secure_rejoin_pending());
        assert_eq!(device.ed_timeout().response_remaining_secs, None);
        device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
        let _ = block_on(device.tick(0, &mut []));
    }
}

#[test]
fn a_repeat_acceptance_cancels_the_response_wait_without_retransmitting() {
    // A bit1-only parent is kept alive by the request itself, so every
    // keepalive re-confirms an unchanged timeout. That must still count as
    // an answer, or each keepalive would burn the whole retransmission
    // budget.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    device.mac_mut().clear_tx_history();
    assert!(device.ed_timeout().response_remaining_secs.is_some());

    device
        .mac_mut()
        .enqueue_poll_response(ed_timeout_response(0x00, 0x02, 1));
    let _ = block_on(device.tick(1, &mut []));

    assert_eq!(
        device.ed_timeout().response_remaining_secs,
        None,
        "an acceptance must cancel the response wait"
    );
    assert!(ed_timeout_requests(&device).is_empty());
    assert_eq!(
        device.ed_timeout().keepalive_remaining_secs,
        Some(device.end_device_keepalive_interval_secs())
    );

    // Several further ticks must not retransmit anything.
    for _ in 0..4 {
        let _ = block_on(device.tick(30, &mut []));
    }
    assert!(ed_timeout_requests(&device).is_empty());
}

#[test]
fn a_poll_for_a_request_only_parent_never_postpones_the_next_request() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    let interval = device.end_device_keepalive_interval_secs();
    device.ed_timeout_mut().keepalive_remaining_secs = Some(7);

    block_on(device.poll()).unwrap();

    assert_eq!(
        device.ed_timeout().keepalive_remaining_secs,
        Some(7),
        "a bit1-only parent does not age its children on polls"
    );

    // Every advertisement that explicitly supports poll aging refreshes
    // the parent timer.
    for (info, valid) in [(0x01, true), (0x03, true), (0x00, true)] {
        let (mut device, _store) = resumed_end_device(negotiated_state(info, valid, 14));
        device.ed_timeout_mut().keepalive_remaining_secs = Some(7);
        block_on(device.poll()).unwrap();
        assert_eq!(
            device.ed_timeout().keepalive_remaining_secs,
            Some(device.end_device_keepalive_interval_secs()),
            "info=0x{info:02X} valid={valid}"
        );
    }

    let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
    device.ed_timeout_mut().keepalive_remaining_secs = Some(7);
    block_on(device.poll()).unwrap();
    assert_eq!(
        device.ed_timeout().keepalive_remaining_secs,
        Some(7),
        "an unknown parent may be request-only, so a poll cannot postpone 0x0B"
    );
    let _ = interval;
}

#[test]
fn the_keepalive_interval_stays_below_the_negotiated_timeout() {
    let (device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let timeout = ed_timeout_enum_to_seconds(ED_TIMEOUT_ENUM_REQUESTED).unwrap();
    let interval = device.end_device_keepalive_interval_secs();
    assert!(interval < timeout);
    assert_eq!(interval, timeout / 3);

    let (device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
    let fallback = ed_timeout_enum_to_seconds(ED_TIMEOUT_ENUM_DEFAULT).unwrap();
    assert_eq!(device.end_device_keepalive_interval_secs(), fallback / 3);
}

#[test]
fn a_due_keepalive_polls_or_requests_by_advertised_method() {
    // Poll-aging parent: the keepalive is a forced poll, not a request.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().clear_tx_history();
    device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
    let polls_before = device.mac().poll_count();
    let _ = block_on(device.tick(0, &mut []));
    let _ = block_on(device.tick(0, &mut []));
    assert!(ed_timeout_requests(&device).is_empty());
    assert!(device.mac().poll_count() > polls_before);
    assert_eq!(
        device.ed_timeout().keepalive_remaining_secs,
        Some(device.end_device_keepalive_interval_secs())
    );

    // Request-only parent: the keepalive is a fresh 0x0B.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
    device.mac_mut().clear_tx_history();
    device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
    let _ = block_on(device.tick(0, &mut []));
    assert_eq!(ed_timeout_requests(&device).len(), 1);
}

#[test]
fn repeated_keepalive_failures_schedule_the_secure_rejoin_retry() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.mac_mut().set_poll_failures(64);
    assert!(!device.secure_rejoin_pending());

    for _ in 0..8 {
        device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
        let _ = block_on(device.tick(0, &mut []));
        let _ = block_on(device.tick(0, &mut []));
        if device.secure_rejoin_pending() {
            break;
        }
    }

    assert!(
        device.secure_rejoin_pending(),
        "a parent that stops answering polls must trigger the rejoin path"
    );
}

#[test]
fn application_driven_polls_that_lose_the_parent_ack_trigger_recovery() {
    // An OTA fast poll is an *application-driven* poll: the app calls the
    // public `poll()` directly (see `service_joined_polls`), bypassing the
    // forced-keepalive gate entirely. A parent that has silently stopped
    // MAC-ACKing Data Requests surfaces as `Err(NoAck)` from the MAC, which
    // must now advance the bounded failure counter in the single `poll()`
    // choke point and hand recovery to the secure-rejoin retry path —
    // exactly like a missed keepalive.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();
    device.mac_mut().set_poll_failures(64);
    assert!(!device.secure_rejoin_pending());

    // Mirror the application OTA fast-poll loop: call `poll()` directly.
    for _ in 0..10 {
        let _ = block_on(device.poll());
        if device.secure_rejoin_pending() {
            break;
        }
    }

    assert!(
        device.secure_rejoin_pending(),
        "no-ACK application/OTA polls must drive the same recovery as keepalive loss"
    );
}

/// The joined device's steady-state poll does not repeat an empty answer
/// with the extended source (one Data Request per poll instead of two).
#[test]
fn a_joined_end_device_polls_without_the_extended_source_fallback() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();
    let (polls, joined) = (device.mac().poll_count(), device.mac().joined_poll_count());
    assert!(matches!(block_on(device.poll()), Ok(None)));
    assert_eq!(device.mac().poll_count(), polls + 1);
    assert_eq!(device.mac().joined_poll_count(), joined + 1);
}

#[test]
fn application_driven_empty_polls_are_normal_and_never_trigger_recovery() {
    // With nothing queued the MAC returns `Ok(None)` — an ACKed-but-empty
    // poll. The parent is reachable, so ordinary empty application polls
    // must neither advance the failure counter nor schedule a rejoin, even
    // when driven from the application `poll()` fast-poll loop.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();
    assert!(!device.secure_rejoin_pending());

    for _ in 0..10 {
        let _ = block_on(device.poll());
    }

    assert!(
        !device.secure_rejoin_pending(),
        "an ACKed-empty poll is normal and must not be conflated with parent loss"
    );
    assert_eq!(
        device.ed_timeout().failures,
        0,
        "successful empty polls keep the failure counter clear"
    );
}

#[test]
fn a_recovered_parent_ack_clears_accumulated_poll_failures() {
    // A few no-ACK polls that stop short of the threshold must not leave a
    // latent count behind once the parent answers again: any acknowledged
    // poll (empty or not) clears the counter through the same choke point.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();

    device.mac_mut().set_poll_failures(2);
    let _ = block_on(device.poll());
    let _ = block_on(device.poll());
    assert_eq!(device.ed_timeout().failures, 2);
    assert!(!device.secure_rejoin_pending());

    // Parent answers (empty) — counter resets before it can trip recovery.
    let _ = block_on(device.poll());
    assert_eq!(device.ed_timeout().failures, 0);
    assert!(!device.secure_rejoin_pending());
}

#[test]
fn a_busy_poll_weighs_a_third_of_an_unanswered_one() {
    // A poll that found the channel busy was never on air: the parent had no
    // chance to answer. Three of them count as one unanswered poll.
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();

    device.mac_mut().set_busy_polls(9);
    for _ in 0..8 {
        let _ = block_on(device.poll());
        assert!(!device.secure_rejoin_pending());
    }
    let _ = block_on(device.poll());
    assert!(
        device.secure_rejoin_pending(),
        "a device that stays shut out of its channel must look for a network"
    );

    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();
    device.mac_mut().set_busy_polls(3);
    device.mac_mut().set_poll_failures(2);
    for _ in 0..4 {
        let _ = block_on(device.poll());
        assert!(!device.secure_rejoin_pending());
    }
    let _ = block_on(device.poll());
    assert!(
        device.secure_rejoin_pending(),
        "three busy and two unanswered polls weigh as much as three unanswered"
    );
}

#[test]
fn contact_with_the_parent_forgets_busy_polls() {
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    let _ = device.take_forced_poll();

    // An answered poll.
    device.mac_mut().set_busy_polls(8);
    for _ in 0..9 {
        let _ = block_on(device.poll());
    }
    assert_eq!(device.ed_timeout().busy_polls, 0);

    // A frame the parent sent by itself. It does not show that the parent
    // hears this device, so unanswered polls stay counted.
    device.mac_mut().set_busy_polls(2);
    device.mac_mut().set_poll_failures(1);
    for _ in 0..3 {
        let _ = block_on(device.poll());
    }
    let nib = device.bdb.zdo().nwk().nib();
    let (pan, own, parent) = (nib.pan_id, nib.network_address, nib.parent_address);
    let from = |source| zigbee_mac::McpsDataIndication {
        src_address: zigbee_types::MacAddress::Short(pan, source),
        dst_address: zigbee_types::MacAddress::Short(pan, own),
        lqi: 200,
        payload: zigbee_mac::MacFrame::from_slice(&[0u8; 12]).unwrap(),
        security_use: false,
    };
    block_on(device.process_incoming(&from(ShortAddress(parent.0 ^ 0x0101)), &mut []));
    assert_eq!(device.ed_timeout().busy_polls, 2);
    block_on(device.process_incoming(&from(parent), &mut []));
    assert_eq!(device.ed_timeout().busy_polls, 0);
    assert_eq!(device.ed_timeout().failures, 1);
}

#[test]
fn sleepy_tick_polls_also_participate_in_failure_accounting() {
    // The automatic sleepy-poll path (`run_sleepy_poll`) shares the same
    // `poll()` choke point, so a silent parent recovers there too.
    let (mut device, _store) = resumed_sleepy_end_device(negotiated_state(0x01, true, 14), 1_000);
    let _ = device.take_forced_poll();
    device.mac_mut().set_poll_failures(64);

    let mut now_ms = 0u32;
    for _ in 0..10 {
        now_ms = now_ms.wrapping_add(1_000);
        let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
        if device.secure_rejoin_pending() {
            break;
        }
    }

    assert!(
        device.secure_rejoin_pending(),
        "automatic sleepy polls must also drive recovery on parent loss"
    );
}

#[test]
fn failed_sleepy_polls_are_paced_independently_of_the_tick_rate() {
    // A silent parent used to leave `last_poll_ms` untouched, so every
    // tick re-polled immediately — and with a secure rejoin pending the
    // failure counter stops, so nothing else bounded the retry rate.
    let (mut device, _store) = resumed_sleepy_end_device(negotiated_state(0x01, true, 14), 10_000);
    let _ = device.take_forced_poll();
    device.schedule_secure_rejoin_retry();
    device.mac_mut().set_poll_failures(u32::MAX);

    let now_ms = device.advance_power_clock(10);
    let polls_before = device.mac().poll_count();
    for _ in 0..20 {
        let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
    }
    assert_eq!(device.mac().poll_count(), polls_before + 1);

    // The first retry follows after the 1 s back-off, not the full
    // 10 s interval, and again only once however fast the caller ticks.
    let now_ms = device.advance_power_clock(1);
    for _ in 0..20 {
        let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
    }
    assert_eq!(device.mac().poll_count(), polls_before + 2);
    assert_eq!(device.power.failed_polls(), 2);
}

#[test]
fn a_poll_that_left_a_frame_behind_is_repeated_at_once() {
    // A poll returns the oldest frame it holds: the parent's answer behind a
    // broadcast must not wait for the next poll interval.
    let (mut device, _store) = resumed_sleepy_end_device(negotiated_state(0x01, true, 14), 10_000);
    let _ = device.take_forced_poll();
    for payload in [1, 2] {
        let frame = zigbee_mac::MacFrame::from_slice(&[payload]).unwrap();
        device.mac_mut().enqueue_poll_response(frame);
    }

    let now_ms = device.advance_power_clock(10);
    let polls_before = device.mac().poll_count();
    for _ in 0..20 {
        let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
    }
    assert_eq!(device.mac().queued_poll_responses(), 0);
    assert_eq!(device.mac().poll_count(), polls_before + 2);
}

#[test]
fn a_pending_rejoin_suppresses_further_failure_accounting() {
    // Once a secure rejoin is scheduled, a persistently silent parent —
    // which under an OTA fast-poll cadence can fail many times per second —
    // must not re-arm the retry or churn the counter (a recovery storm).
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.schedule_secure_rejoin_retry();
    assert!(device.secure_rejoin_pending());

    for _ in 0..20 {
        device.record_end_device_keepalive_failure();
    }

    assert!(
        device.secure_rejoin_pending(),
        "the already-scheduled rejoin must still be pending"
    );
    assert_eq!(
        device.ed_timeout().failures,
        0,
        "no counter churn while a rejoin is already pending"
    );
}

#[test]
fn a_due_secure_rejoin_stays_due_past_half_the_clock_range() {
    // The deadline used to be compared with a half-range wrapping test
    // forever, so a retry that could not run for ~35.8 min read as
    // "in the future" again and the rejoin silently stalled.
    use zigbee_mac::PlatformServices as _;
    let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
    device.schedule_secure_rejoin_retry();
    assert!(!device.secure_rejoin_retry_due());

    let delay = ZigbeeDevice::<MockMac, crate::role::EndDevice>::SECURE_REJOIN_RETRY_DELAY_US;
    block_on(device.mac_mut().delay_micros(delay));
    assert!(device.secure_rejoin_retry_due());

    block_on(device.mac_mut().delay_micros(0x8000_0000));
    assert!(
        device.secure_rejoin_retry_due(),
        "a consumed deadline must not alias back into the future"
    );
    assert!(device.secure_rejoin_pending());
}

#[test]
fn resuming_a_router_never_negotiates_a_timeout() {
    let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    store.store(&commissioned_state()).unwrap();
    block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();

    // A `Router` is not an `EndDeviceRole`, so it carries no End Device
    // Timeout *client* state at all — `ed_timeout()`/`take_forced_poll()`
    // do not even exist on it (see `role_split_removes_ed_client_from_*`).
    // The observable guarantee here is behavioural: resuming a router
    // transmits no client 0x0B request.
    assert!(
        ed_timeout_requests(&device).is_empty(),
        "a router must never transmit an End Device Timeout client request"
    );
}

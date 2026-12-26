//! Child table persistence, removal, reassignment, departure and aging.

use super::*;

#[test]
fn the_runtime_answers_a_child_ed_timeout_request() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    device.mac_mut().clear_tx_history();

    let request = child_secured_command(
        CHILD,
        &[
            zigbee_nwk::frames::NwkCommandId::EdTimeoutRequest as u8,
            14,
            0,
        ],
        1,
    );
    let mut clusters: [ClusterRef<'_>; 0] = [];
    assert!(block_on(device.process_incoming(&request, &mut clusters)).is_none());

    let nwk = device.bdb().zdo().aps().nwk();
    assert_eq!(
        nwk.neighbor_table()
            .find_by_short(CHILD)
            .unwrap()
            .end_device_timeout,
        14,
        "the runtime applied the accepted timeout"
    );
    assert!(
        nwk.indirect_queue().has_pending(CHILD),
        "the response is queued indirectly for the sleepy child"
    );
}

#[test]
fn the_child_table_survives_a_reboot_through_the_durable_store() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    // Negotiate a non-default timeout so the persisted enum is meaningful.
    block_on(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 14),
    )
    .unwrap();

    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    // A fresh router restores the child table before any Parent Announce.
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
    assert!(
        rebooted.parent_annce_due(),
        "a restore schedules a Parent Announce"
    );

    let nwk = rebooted.bdb().zdo().aps().nwk();
    assert_eq!(nwk.known_child_by_ieee(&CHILD_IEEE), Some(CHILD));
    let entry = nwk.neighbor_table().find_by_short(CHILD).unwrap();
    assert_eq!(
        entry.end_device_timeout, 14,
        "the accepted timeout is restored"
    );
    assert_eq!(
        entry.keepalive_remaining_secs,
        zigbee_nwk::frames::ed_timeout_enum_to_seconds(14).unwrap(),
        "a restored child gets a fresh full window"
    );
    assert!(
        !entry.keepalive_confirmed,
        "a restored child is unconfirmed until heard from"
    );
}

#[test]
fn pending_child_removal_is_retried_after_reboot_and_then_committed() {
    use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    let mut capabilities = sleepy_child_capabilities();
    capabilities.rx_on_when_idle = true;
    assert_eq!(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .handle_child_rejoin(CHILD, CHILD_IEEE, capabilities.to_byte(), true)
            .unwrap(),
        CHILD
    );
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());
    let staged = store.load().unwrap().unwrap();
    let child = staged.child(&CHILD_IEEE).unwrap();
    assert!(child.removal_pending);
    assert_eq!(child.removal_attempts, 0);

    device.mac_mut().set_tx_failures(1);
    assert!(matches!(
        block_on(device.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Retry {
            child_address: CHILD_IEEE,
            short_address: 0x89AB,
            attempts: 1,
            ..
        }
    ));
    drop(device);

    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
    assert_eq!(
        rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(CHILD)
    );
    assert_eq!(
        block_on(rebooted.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
            attempts: 2,
            delivered: true,
        }
    );
    assert!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none()
    );
    assert!(store.load().unwrap().unwrap().child(&CHILD_IEEE).is_none());
}

#[test]
fn sleepy_child_removal_waits_for_its_indirect_leave_delivery() {
    use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());

    assert_eq!(
        block_on(device.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Pending {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
            attempts: 1,
        }
    );
    assert_eq!(
        device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(CHILD),
        "queueing an indirect Leave must not evict the child before it polls"
    );
    assert!(device.bdb().zdo().nwk().indirect_queue().has_pending(CHILD));

    assert_eq!(
        block_on(device.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Pending {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
            attempts: 1,
        },
        "repeated service passes must not enqueue duplicate Leave frames"
    );

    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
    assert_eq!(block_on(device.service_parent_commands()).processed, 1);
    assert!(
        device
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none(),
        "the child is evicted only after the MAC acknowledges the queued Leave"
    );
    assert_eq!(
        block_on(device.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
            attempts: 1,
            delivered: true,
        }
    );
    assert!(store.load().unwrap().unwrap().child(&CHILD_IEEE).is_none());
}

#[test]
fn child_reassignment_intent_survives_reboot_before_the_response() {
    use crate::child_store::{ChildReassignmentOutcome, ChildTableStore, RamChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    device.mac_mut().clear_tx_history();

    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    assert!(
        device.mac().tx_history().is_empty(),
        "selecting an address must not transmit before the child journal"
    );
    assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
    let staged = store.load().unwrap().unwrap();
    let pending = staged.pending_reassignment().unwrap();
    let replacement = pending.reassignment_address.unwrap();
    assert_eq!(pending.short_address, CHILD.0);
    assert_ne!(replacement, CHILD.0);
    assert!(
        device.mac().tx_history().is_empty(),
        "committing the intent alone must remain wire-silent"
    );
    drop(device);

    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
    assert_eq!(
        rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(CHILD)
    );
    assert!(matches!(
        block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Pending {
            child_address: CHILD_IEEE,
            old_short_address: 0x89AB,
            new_short_address,
        } if new_short_address == replacement
    ));
    assert_eq!(
        rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(CHILD),
        "queueing an indirect Rejoin Response must not commit the address"
    );
    assert!(
        store
            .load()
            .unwrap()
            .unwrap()
            .pending_reassignment()
            .is_some()
    );
    assert_eq!(
        block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::None,
        "nothing to do before the child polls"
    );
    assert_eq!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .indirect_queue()
            .pending_count(CHILD),
        1,
        "repeated service must not enqueue duplicate Rejoin Responses"
    );

    rebooted
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
    assert_eq!(block_on(rebooted.service_parent_commands()).processed, 1);
    assert!(matches!(
        block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Completed {
            child_address: CHILD_IEEE,
            old_short_address: 0x89AB,
            new_short_address,
            delivery: zigbee_nwk::RejoinResponseDelivery::Indirect,
        } if new_short_address == replacement
    ));
    assert_eq!(
        rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(ShortAddress(replacement))
    );
    let committed = store.load().unwrap().unwrap();
    assert!(committed.pending_reassignment().is_none());
    assert_eq!(
        committed.child(&CHILD_IEEE).unwrap().short_address,
        replacement
    );
}

/// A router whose child listens all the time, with a reassignment staged.
fn staged_reassignment_of_a_listening_child() -> (
    ZigbeeDevice<MockMac, Router>,
    FailingChildStore,
    ShortAddress,
) {
    let child = ShortAddress(0x89AB);
    let mut device = centralized_router();
    let mut capabilities = sleepy_child_capabilities();
    capabilities.rx_on_when_idle = true;
    device
        .bdb_mut()
        .zdo_mut()
        .nwk_mut()
        .handle_child_rejoin(child, CHILD_IEEE, capabilities.to_byte(), true)
        .unwrap();
    let mut store = FailingChildStore::default();
    device.save_child_table(&mut store).unwrap();
    block_on(device.reassign_conflicting_child(child, CHILD_IEEE));
    assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
    device.mac_mut().clear_tx_history();
    (device, store, child)
}

#[test]
fn a_listening_child_that_does_not_acknowledge_ends_its_reassignment() {
    use crate::child_store::{ChildReassignmentOutcome, MAX_CHILD_REASSIGNMENT_ATTEMPTS};

    let (mut device, mut store, child) = staged_reassignment_of_a_listening_child();
    device.mac_mut().set_tx_failures(u32::MAX);
    for _ in 1..MAX_CHILD_REASSIGNMENT_ATTEMPTS {
        assert!(matches!(
            block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
            ChildReassignmentOutcome::Retry { .. }
        ));
    }
    assert_eq!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::None
    );
    // It may be at either address by now: it is no child at both, and the
    // address it left can be given again.
    assert!(store.load().unwrap().unwrap().is_empty());
    let nwk = device.bdb().zdo().nwk();
    assert!(nwk.known_child_by_ieee(&CHILD_IEEE).is_none());

    // It rejoins, and the next conflict has all its attempts.
    device.mac_mut().set_tx_failures(0);
    listening_child(&mut device, 0x22, child);
    device.save_child_table(&mut store).unwrap();
    block_on(device.reassign_conflicting_child(child, CHILD_IEEE));
    assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
    device
        .mac_mut()
        .set_tx_failures(u32::from(MAX_CHILD_REASSIGNMENT_ATTEMPTS) - 1);
    for _ in 1..MAX_CHILD_REASSIGNMENT_ATTEMPTS {
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap();
    }
    assert!(matches!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Completed { .. }
    ));
}

#[test]
fn a_reassignment_of_a_child_that_is_gone_ends() {
    let (mut device, mut store, child) = staged_reassignment_of_a_listening_child();
    device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(child);
    assert_eq!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        crate::child_store::ChildReassignmentOutcome::None
    );
    assert!(store.load().unwrap().unwrap().is_empty());
    assert!(!device.save_child_table_if_dirty(&mut store).unwrap());
}

#[test]
fn a_failed_store_after_the_child_moved_does_not_poison_later_snapshots() {
    let (mut device, mut store, child) = staged_reassignment_of_a_listening_child();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_reassignment(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    let moved = device
        .bdb()
        .zdo()
        .nwk()
        .known_child_by_ieee(&CHILD_IEEE)
        .unwrap();
    assert_ne!(moved, child);
    store.fail_writes = false;
    device.save_child_table(&mut store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert!(table.pending_reassignment().is_none());
    assert_eq!(table.child(&CHILD_IEEE).unwrap().short_address, moved.0);
}

fn listening_child(device: &mut ZigbeeDevice<MockMac, Router>, ieee: u8, short: ShortAddress) {
    let mut capabilities = sleepy_child_capabilities();
    capabilities.rx_on_when_idle = true;
    assert_eq!(
        device.bdb_mut().zdo_mut().nwk_mut().handle_child_rejoin(
            short,
            [ieee; 8],
            capabilities.to_byte(),
            true
        ),
        Ok(short)
    );
}

#[test]
fn a_child_that_takes_the_replacement_address_ends_the_reassignment() {
    let (mut device, mut store, _) = staged_reassignment_of_a_listening_child();
    let replacement = store
        .load()
        .unwrap()
        .unwrap()
        .pending_reassignment()
        .unwrap()
        .reassignment_address
        .unwrap();
    listening_child(&mut device, 0x33, ShortAddress(replacement));
    device.save_child_table(&mut store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert_eq!(table.len(), 2);
    assert!(table.pending_reassignment().is_none());
}

#[test]
fn a_departed_childs_address_may_be_used_before_its_departure_is_reported() {
    let (mut device, mut store) = staged_remote_departure();
    listening_child(&mut device, 0x33, ShortAddress(0x89AB));
    device.save_child_table(&mut store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert_eq!(table.pending_departure().unwrap().short_address, 0x89AB);
    assert_eq!(table.child(&[0x33; 8]).unwrap().short_address, 0x89AB);
}

/// A child that left and is back, but not authenticated yet: its departure
/// waits without a flash write, and the others are reported meanwhile.
#[test]
fn a_departure_of_a_child_that_is_back_waits_without_writing() {
    let (mut device, mut store) = staged_remote_departure();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.nib_mut().permit_joining = true;
    nwk.handle_child_rejoin(
        ShortAddress(0x89AB),
        CHILD_IEEE,
        sleepy_child_capabilities().to_byte(),
        false,
    )
    .unwrap();
    store.fail_writes = true;
    device.mac_mut().clear_tx_history();
    for _ in 0..50 {
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            crate::child_store::ChildDepartureOutcome::None
        );
        assert!(!device.save_child_table_if_dirty(&mut store).unwrap());
    }
    assert!(device.mac().tx_history().is_empty());
    assert!(device.child_departure_pending());

    // Authenticated, it is a child again and has not left.
    store.fail_writes = false;
    listening_child(&mut device, 0x22, ShortAddress(0x89AB));
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    assert!(!device.child_departure_pending());
    assert!(store.load().unwrap().unwrap().pending_departure().is_none());
}

/// A sleepy child that does not poll does not hold up the others.
#[test]
fn a_reassignment_that_waits_for_a_poll_does_not_hold_up_the_next() {
    use crate::child_store::ChildReassignmentOutcome;

    let sleepy = ShortAddress(0x1AAA);
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    device
        .bdb_mut()
        .zdo_mut()
        .nwk_mut()
        .handle_child_rejoin(
            sleepy,
            CHILD_IEEE,
            sleepy_child_capabilities().to_byte(),
            true,
        )
        .unwrap();
    listening_child(&mut device, 0x33, ShortAddress(0x2BBB));
    device.save_child_table(&mut store).unwrap();
    for (short, ieee) in [(sleepy, CHILD_IEEE), (ShortAddress(0x2BBB), [0x33; 8])] {
        block_on(device.reassign_conflicting_child(short, ieee));
        assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
    }
    assert!(matches!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Pending { child_address, .. } if child_address == CHILD_IEEE
    ));
    assert!(matches!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Completed { child_address, .. } if child_address == [0x33; 8]
    ));
    assert_eq!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::None
    );
}

/// With the Trust Center out of reach departures pile up. They give way to
/// the children that are here.
#[test]
fn departures_that_fill_the_table_do_not_stop_its_snapshots() {
    use crate::child_store::MAX_PERSISTED_CHILDREN;

    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    device.save_child_table(&mut store).unwrap();
    for index in 0..=MAX_PERSISTED_CHILDREN as u8 {
        let short = ShortAddress(0x4000 + u16::from(index));
        listening_child(&mut device, index + 1, short);
        device.save_child_table_if_dirty(&mut store).unwrap();
        device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(short);
        block_on(
            device.dispatch_parent_nwk_outcome(crate::ParentNwkOutcome::DeviceLeft {
                src: short,
                ieee: [index + 1; 8],
            }),
        );
        device.stage_pending_child_departure(&mut store).unwrap();
        device.save_child_table_if_dirty(&mut store).unwrap();
    }
    listening_child(&mut device, 0xEE, ShortAddress(0x5000));
    device.save_child_table_if_dirty(&mut store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert_eq!(table.len(), MAX_PERSISTED_CHILDREN);
    assert!(!table.child(&[0xEE; 8]).unwrap().departure_pending);
}

#[test]
fn remove_device_cancels_a_queued_reassignment_response() {
    use crate::child_store::{ChildReassignmentOutcome, ChildTableStore, RamChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
    assert!(matches!(
        block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
        ChildReassignmentOutcome::Pending { .. }
    ));
    assert!(
        device
            .bdb()
            .zdo()
            .nwk()
            .has_pending_indirect_kind(CHILD, zigbee_nwk::IndirectFrameKind::AddressChange)
    );

    assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());
    assert!(
        !device
            .bdb()
            .zdo()
            .nwk()
            .has_pending_indirect_kind(CHILD, zigbee_nwk::IndirectFrameKind::AddressChange)
    );
    let staged = store.load().unwrap().unwrap();
    assert!(staged.pending_reassignment().is_none());
    assert_eq!(
        staged.pending_removal().map(|child| child.ieee_address),
        Some(CHILD_IEEE)
    );
}

#[test]
fn child_departure_survives_reboot_until_local_submission_is_committed() {
    use crate::child_store::ChildDepartureOutcome;

    let (mut device, mut store) = staged_remote_departure();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    assert!(!device.mac().tx_history().is_empty());
    assert!(store.load().unwrap().unwrap().pending_departure().is_some());
    drop(device);

    store.fail_writes = false;
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 0);
    assert_eq!(
        block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: 0x89AB,
        }
    );
    assert!(store.load().unwrap().unwrap().pending_departure().is_none());
    let sent = rebooted.mac().tx_history().len();
    assert!(sent > 0);
    assert_eq!(
        block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::None
    );
    assert_eq!(rebooted.mac().tx_history().len(), sent);
}

#[test]
fn child_departure_submission_failure_keeps_durable_intent_for_retry() {
    use crate::child_store::ChildDepartureOutcome;

    let (mut device, mut store) = staged_remote_departure();
    device.mac_mut().set_tx_failures(16);
    assert!(matches!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::Retry {
            child_address: CHILD_IEEE,
            short_address: 0x89AB,
            ..
        }
    ));
    assert!(store.load().unwrap().unwrap().pending_departure().is_some());
    assert_eq!(device.role_state.child_departure_remote_submitted, None);

    // The route is back, the pause is not over: nothing is sent.
    device.mac_mut().set_tx_failures(0);
    for _ in 0..10 {
        assert!(matches!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::Retry { .. }
        ));
    }
    assert!(device.mac().tx_history().is_empty());
    block_on(
        device
            .mac_mut()
            .delay_micros(crate::child_store::CHILD_DEPARTURE_RETRY_US),
    );
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: 0x89AB,
        }
    );
    assert!(store.load().unwrap().unwrap().pending_departure().is_none());
    assert_eq!(device.role_state.child_departure_remote_submitted, None);
}

#[test]
fn child_departure_completion_failure_does_not_resubmit_in_the_same_boot() {
    use crate::child_store::ChildDepartureOutcome;

    let (mut device, mut store) = staged_remote_departure();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    let sent = device.mac().tx_history().len();
    assert!(sent > 0);
    assert_eq!(
        device.role_state.child_departure_remote_submitted,
        Some(CHILD_IEEE)
    );
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    assert_eq!(device.mac().tx_history().len(), sent);
    store.fail_writes = false;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: 0x89AB,
        }
    );
    assert_eq!(device.mac().tx_history().len(), sent);
    assert!(store.load().unwrap().unwrap().pending_departure().is_none());
    block_on(
        device
            .mac_mut()
            .delay_micros(zigbee_aps::APS_ACK_WAIT_DURATION_US),
    );
    assert!(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .age_ack_table()
            .is_empty()
    );
}

#[test]
fn another_departure_preserves_an_already_submitted_head() {
    let (mut device, mut store) = staged_remote_departure();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    let sent = device.mac().tx_history().len();
    store.fail_writes = false;
    block_on(
        device.dispatch_parent_nwk_outcome(crate::ParentNwkOutcome::DeviceLeft {
            src: ShortAddress(0x9ABC),
            ieee: [0x33; 8],
        }),
    );
    assert!(device.stage_pending_child_departure(&mut store).unwrap());
    assert_eq!(
        device.role_state.child_departure_remote_submitted,
        Some(CHILD_IEEE)
    );
    assert!(matches!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        crate::child_store::ChildDepartureOutcome::Completed {
            child_address: CHILD_IEEE,
            ..
        }
    ));
    assert_eq!(device.mac().tx_history().len(), sent);
    assert_eq!(
        store
            .load()
            .unwrap()
            .unwrap()
            .pending_departure()
            .unwrap()
            .ieee_address,
        [0x33; 8]
    );
}

#[test]
fn deferred_child_update_cannot_notify_for_a_reused_short_address() {
    let mut device = centralized_router();
    let short = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, short);
    device
        .queue_pending_child_update(
            short,
            CHILD_IEEE,
            short,
            zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        )
        .unwrap();
    device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(short);
    device
        .bdb_mut()
        .zdo_mut()
        .nwk_mut()
        .handle_child_rejoin(
            short,
            [0x33; 8],
            sleepy_child_capabilities().to_byte(),
            true,
        )
        .unwrap();
    device.mac_mut().clear_tx_history();
    block_on(device.complete_pending_child_update(short)).unwrap();
    assert!(device.mac().tx_history().is_empty());
    assert_eq!(device.pending_child_update_count(), 0);
}

#[test]
fn factory_reset_clears_pending_device_left_submission() {
    use crate::child_store::ChildDepartureOutcome;

    let (mut device, mut store) = staged_remote_departure();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    store.fail_writes = false;
    block_on(device.bdb_mut().factory_reset()).unwrap();
    device.clear_persisted_child_table(&mut store).unwrap();

    assert_eq!(device.role_state.child_departure_remote_submitted, None);
    assert!(store.load().unwrap().unwrap().is_empty());
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::None
    );
}

#[test]
fn absent_remote_departure_journal_clears_stale_submission() {
    use crate::child_store::ChildDepartureOutcome;

    let (mut device, mut store) = staged_remote_departure();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    store.fail_writes = false;
    let mut table = store.load().unwrap().unwrap();
    assert!(table.complete_departure(&CHILD_IEEE).unwrap());
    store.store(&table).unwrap();

    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::None
    );
    assert_eq!(device.role_state.child_departure_remote_submitted, None);
}

#[test]
fn rejoined_child_supersedes_unsent_departure_without_losing_its_membership() {
    let (mut device, mut store) = staged_remote_departure();
    let new_short = ShortAddress(0x9ABC);
    authenticated_sleepy_child(&mut device, new_short);
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        crate::child_store::ChildDepartureOutcome::None
    );
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    let snapshot = store.load().unwrap().unwrap();
    assert!(snapshot.pending_departure().is_none());
    assert_eq!(
        snapshot.child(&CHILD_IEEE).unwrap().short_address,
        new_short.0
    );
    assert_eq!(
        device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(new_short)
    );
    assert!(device.mac().tx_history().is_empty());
}

#[test]
fn local_trust_center_departure_requires_explicit_completion() {
    use crate::child_store::{ChildDepartureOutcome, ChildTableStore, RamChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_coordinator();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(CHILD);
    block_on(
        device.dispatch_parent_nwk_outcome(crate::ParentNwkOutcome::DeviceLeft {
            src: CHILD,
            ieee: CHILD_IEEE,
        }),
    );
    assert!(device.stage_pending_child_departure(&mut store).unwrap());
    assert_eq!(
        block_on(device.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::PendingLocal {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
        }
    );
    assert!(matches!(
        device.take_pending_security_indication(),
        Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(_))
    ));
    assert!(store.load().unwrap().unwrap().pending_departure().is_some());
    drop(device);

    let mut rebooted = centralized_coordinator();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 0);
    assert_eq!(
        block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::PendingLocal {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
        },
        "a consumed but uncommitted local indication is regenerated after reboot"
    );
    assert!(rebooted.take_pending_security_indication().is_some());
    assert_eq!(
        block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
        ChildDepartureOutcome::PendingLocal {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
        },
        "consuming the indication without explicit completion must requeue it"
    );
    assert!(rebooted.take_pending_security_indication().is_some());
    assert_eq!(
        rebooted.complete_local_child_departure(&mut store, &[0x55; 8]),
        Ok(false),
        "a completion for another address must not delete the journal"
    );
    assert!(store.load().unwrap().unwrap().pending_departure().is_some());
    assert!(
        rebooted
            .complete_local_child_departure(&mut store, &CHILD_IEEE)
            .unwrap()
    );
    assert!(store.load().unwrap().unwrap().pending_departure().is_none());
}

#[test]
fn remove_children_leave_cascade_resumes_after_reboot_without_device_left_ack() {
    use crate::child_store::{ChildLeaveCascadeOutcome, ChildTableStore, RamChildTableStore};
    use crate::role::DeviceRole;

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    <crate::role::Router as DeviceRole>::record_child_leave_cascade(&mut device, true, true);

    assert!(
        device
            .stage_pending_child_leave_cascade(&mut store)
            .unwrap()
    );
    let staged = store.load().unwrap().unwrap();
    assert!(staged.leave_cascade_pending());
    assert!(staged.leave_cascade_rejoin());
    assert!(staged.child(&CHILD_IEEE).unwrap().removal_pending);
    drop(device);

    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
    rebooted.mac_mut().clear_tx_history();
    assert_eq!(
        block_on(rebooted.service_pending_child_leave_cascade(&mut store)).unwrap(),
        ChildLeaveCascadeOutcome::Progress
    );
    assert_eq!(
        rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
        Some(CHILD),
        "a sleepy child remains owned until it polls for the queued Leave"
    );
    rebooted
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
    assert_eq!(block_on(rebooted.service_parent_commands()).processed, 1);
    assert_eq!(
        block_on(rebooted.service_pending_child_leave_cascade(&mut store)).unwrap(),
        ChildLeaveCascadeOutcome::Completed { rejoin: true },
    );
    let completed = store.load().unwrap().unwrap();
    assert!(completed.is_empty());
    assert!(!completed.leave_cascade_pending());
}

#[test]
fn unreachable_revoked_child_is_evicted_after_bounded_leave_retries() {
    use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

    const CHILD: ShortAddress = ShortAddress(0x89AB);
    let mut device = centralized_router();
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();

    for attempts in 1..=crate::child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
        assert_eq!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Pending {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts,
            }
        );
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .tick_router_maintenance(8);
    }
    assert_eq!(
        block_on(device.service_pending_child_removal(&mut store)).unwrap(),
        ChildRemovalOutcome::Completed {
            child_address: CHILD_IEEE,
            short_address: CHILD.0,
            attempts: crate::child_store::MAX_CHILD_REMOVAL_ATTEMPTS,
            delivered: false,
        }
    );
    assert!(
        device
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none()
    );
    assert!(store.load().unwrap().unwrap().is_empty());
}

/// The whole R22 restored-parent path in one place: a router reboots,
/// restores its persisted child table, and only then can answer an orphan
/// notification from that child with a Coordinator Realignment.
#[test]
fn a_restored_child_is_realigned_after_an_orphan_notification() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);

    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    // Fresh power cycle: nothing is known until the table is restored.
    let mut rebooted = centralized_router();
    rebooted
        .mac_mut()
        .enqueue_command_event(orphan_notification(CHILD_IEEE));
    block_on(rebooted.service_parent_commands());
    assert_eq!(
        rebooted.mac().orphan_responses().len(),
        1,
        "the orphan procedure runs, but"
    );
    assert!(
        !rebooted.mac().orphan_responses()[0].associated_member,
        "an unknown device is not our child, so no realignment is sent"
    );
    assert!(
        rebooted.mac().tx_history().is_empty(),
        "R22 terminates the procedure without transmitting"
    );

    // Restore, then the same notification is answered with a realignment
    // naming the address this parent already holds for the child.
    assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
    rebooted.mac_mut().clear_tx_history();
    rebooted
        .mac_mut()
        .enqueue_command_event(orphan_notification(CHILD_IEEE));
    block_on(rebooted.service_parent_commands());

    let responses = rebooted.mac().orphan_responses();
    let response = responses.last().unwrap();
    assert!(response.associated_member);
    assert_eq!(response.orphan_address, CHILD_IEEE);
    assert_eq!(response.short_address, CHILD);

    let tx = rebooted.mac().tx_history();
    assert_eq!(tx.len(), 1, "exactly one Coordinator Realignment");
    let (realignment, source, destination) =
        zigbee_mac::frames::parse_coordinator_realignment_orphan_response(tx[0].payload.as_slice())
            .expect("a well-formed coordinator realignment");
    assert_eq!(destination, CHILD_IEEE);
    assert_eq!(source, ROUTER_IEEE);
    assert_eq!(realignment.pan_id, PAN);
    assert_eq!(realignment.coordinator_short, ROUTER);
    assert_eq!(
        realignment.short_address, CHILD,
        "the child keeps the address the parent persisted for it"
    );
    assert!(tx[0].ack_requested, "an orphan response requests an ACK");
}

#[test]
fn an_orphan_that_is_not_our_child_is_never_realigned() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    device.mac_mut().clear_tx_history();

    device
        .mac_mut()
        .enqueue_command_event(orphan_notification([0x77; 8]));
    block_on(device.service_parent_commands());

    assert!(!device.mac().orphan_responses()[0].associated_member);
    assert!(
        device.mac().tx_history().is_empty(),
        "a stranger must not be handed an address on our network"
    );
}

#[test]
fn a_child_table_from_another_network_is_rejected_rather_than_restored() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    // The same firmware, now commissioned onto a different network.
    let mut rejoined = centralized_router();
    rejoined
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .extended_pan_id = [0x5C; 8];

    assert_eq!(
        rejoined.restore_child_table(&mut store),
        Err(crate::child_store::ChildStoreError::ForeignNetwork)
    );
    assert!(
        rejoined
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none(),
        "no stale child is admitted from a foreign network record"
    );

    // And therefore it still cannot answer an orphan notification.
    rejoined
        .mac_mut()
        .enqueue_command_event(orphan_notification(CHILD_IEEE));
    block_on(rejoined.service_parent_commands());
    assert!(!rejoined.mac().orphan_responses()[0].associated_member);
}

#[test]
fn a_corrupt_child_table_record_is_surfaced_and_admits_nothing() {
    // A journal slot whose CRC no longer covers its contents is skipped by
    // the scan, so the store reports "nothing persisted" rather than
    // handing back a half-decoded table.
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);

    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    // Structurally impossible table: two children on one short address.
    let mut corrupt = crate::child_store::PersistentChildTable::new([0xA5; 8]);
    for ieee in [[0x01u8; 8], [0x02u8; 8]] {
        corrupt
            .push(crate::child_store::PersistentChild {
                ieee_address: ieee,
                short_address: CHILD.0,
                rx_on_when_idle: false,
                security_capable: true,
                is_router: false,
                end_device_timeout: 8,
                removal_pending: false,
                removal_attempts: 0,
                reassignment_address: None,
                departure_pending: false,
            })
            .unwrap();
    }
    assert_eq!(
        corrupt.validate(),
        Err(crate::child_store::ChildStoreError::Corrupt),
        "a duplicate short address can never describe a real child table"
    );

    let mut rebooted = centralized_router();
    assert_eq!(
        rebooted.restore_child_table(&mut crate::child_store::RamChildTableStore::new()),
        Ok(0),
        "an empty store is not an error, it is simply no children"
    );
    assert!(
        rebooted
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none()
    );
}

#[test]
fn the_child_table_is_persisted_on_lifecycle_transitions_only() {
    use crate::child_store::ChildTableStore;

    let mut device = centralized_router();
    let mut store = crate::child_store::RamChildTableStore::new();

    // Nothing committed yet, so the empty table is still "dirty".
    assert!(device.child_table_dirty());
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    assert!(!device.child_table_dirty());
    assert!(
        !device.save_child_table_if_dirty(&mut store).unwrap(),
        "an unchanged table writes no flash"
    );

    // Admission + authorization is a lifecycle transition.
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    assert!(device.child_table_dirty());
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    assert_eq!(store.load().unwrap().unwrap().len(), 1);

    // A keepalive poll is not persisted state.
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
    block_on(device.service_parent_commands());
    assert!(
        !device.child_table_dirty(),
        "a keepalive changes no persisted field"
    );

    // A negotiated End Device Timeout is persisted state.
    block_on(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
    )
    .unwrap();
    assert!(device.child_table_dirty());
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    assert_eq!(
        store
            .load()
            .unwrap()
            .unwrap()
            .children()
            .next()
            .unwrap()
            .end_device_timeout,
        0
    );

    // Aging the child out is a lifecycle transition too. Enumeration 0 is
    // a 10 s window, so one tick retires it.
    let window = zigbee_nwk::frames::ed_timeout_enum_to_seconds(0).unwrap() as u16;
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(device.tick(window, &mut clusters));
    assert!(device.child_table_dirty());
    assert!(device.save_child_table_if_dirty(&mut store).unwrap());
    assert!(store.load().unwrap().unwrap().is_empty());
}

#[test]
fn clearing_the_child_store_blocks_same_network_stale_restore_and_orphan_response() {
    use crate::child_store::ChildTableStore;

    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();
    device.announce_parent();

    device.clear_persisted_child_table(&mut store).unwrap();
    assert!(store.load().unwrap().unwrap().is_empty());
    assert!(
        device
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none(),
        "the live child relationship is invalid once membership is abandoned"
    );
    assert!(
        !device.parent_annce_due(),
        "a reset snapshot also cancels a stale Parent Announce"
    );

    let mut recommissioned = centralized_router();
    assert_eq!(
        recommissioned.restore_child_table(&mut store).unwrap(),
        0,
        "the same EPID must not resurrect children from the old membership"
    );
    recommissioned
        .mac_mut()
        .enqueue_command_event(orphan_notification(CHILD_IEEE));
    block_on(recommissioned.service_parent_commands());
    assert!(!recommissioned.mac().orphan_responses()[0].associated_member);
    assert!(
        recommissioned.mac().tx_history().is_empty(),
        "a former child is not realigned after the reset snapshot was cleared"
    );
}

#[test]
fn a_joined_router_tick_ages_out_a_silent_child() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    let window =
        zigbee_nwk::frames::ed_timeout_enum_to_seconds(zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT)
            .unwrap() as u16;
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(device.tick(window, &mut clusters));
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .neighbor_table()
            .find_by_short(CHILD)
            .is_none(),
        "a silent child ages out via the joined tick"
    );
}

#[test]
fn a_reloaded_child_past_its_timeout_is_not_re_persisted_as_live() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    // Enumeration 0: a 10 s window.
    block_on(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
    )
    .unwrap();
    let mut store = crate::child_store::RamChildTableStore::new();
    device.save_child_table(&mut store).unwrap();

    // Reboot: the child is reloaded, its window starting now.
    let mut rebooted = centralized_router();
    assert_eq!(rebooted.restore_child_table(&mut store), Ok(1));
    block_on(PlatformServices::delay_micros(
        rebooted.mac_mut(),
        9_000_000,
    ));
    rebooted.save_child_table(&mut store).unwrap();
    assert_eq!(
        store.load().unwrap().unwrap().len(),
        1,
        "within its window it stays persisted"
    );

    // Its window elapses before any aging pass: a save no longer keeps
    // it as a live child.
    block_on(PlatformServices::delay_micros(
        rebooted.mac_mut(),
        2_000_000,
    ));
    rebooted.save_child_table(&mut store).unwrap();
    assert!(
        store.load().unwrap().unwrap().is_empty(),
        "an expired child is not re-persisted as live"
    );
    // The aging pass still removes it from the live table.
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(rebooted.tick(11, &mut clusters));
    assert!(
        rebooted
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .neighbor_table()
            .find_by_short(CHILD)
            .is_none()
    );
}

#[test]
fn an_expired_child_with_a_pending_removal_keeps_its_durable_transaction() {
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    block_on(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
    )
    .unwrap();
    let mut store = crate::child_store::RamChildTableStore::new();
    assert_eq!(
        device.stage_child_removal(&mut store, &CHILD_IEEE),
        Ok(true)
    );

    block_on(PlatformServices::delay_micros(device.mac_mut(), 11_000_000));
    device.save_child_table(&mut store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert!(
        table
            .pending_removal()
            .is_some_and(|child| child.ieee_address == CHILD_IEEE),
        "the removal transaction owns the child's eviction"
    );
}

#[test]
fn a_joined_router_tick_runs_the_full_parent_maintenance() {
    // One joined-router tick must drive the whole parent maintenance
    // subgraph a sensor build compiles out: finite permit-join expiry, MAC
    // parent-command servicing, End Device Timeout child aging, and — the
    // path this split moves onto the tick via `run_nwk_maintenance` — a due
    // Parent Announce broadcast.
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);

    // A finite permit window, a queued MAC parent command, and a Parent
    // Announce scheduled (as `restore_child_table` does after a reboot).
    open_for_joining(&mut device, 1);
    device.mac_mut().enqueue_command_event(beacon_request());
    device.set_parent_annce_due(true);
    device.mac_mut().clear_tx_history();

    // One tick long enough to retire the whole jittered
    // `apsParentAnnounceTimer` window (base + max jitter), so the due
    // broadcast is deterministic without pinning the jitter sample.
    const ANNOUNCE_WINDOW_SECS: u16 = zigbee_zdo::parent_annce::APS_PARENT_ANNOUNCE_BASE_TIMER_SECS
        + zigbee_zdo::parent_annce::APS_PARENT_ANNOUNCE_JITTER_MAX_SECS;
    let mut clusters: [ClusterRef<'_>; 0] = [];
    block_on(device.tick(ANNOUNCE_WINDOW_SECS, &mut clusters));

    // Permit-join expiry (run_parent_nwk_maintenance → tick_permit_joining).
    assert!(
        !device.mac().association_permit(),
        "the finite permit window expired on the tick"
    );
    assert!(!device.bdb().zdo().aps().nwk().nib().permit_joining);

    // MAC parent-command servicing (run_parent_nwk_maintenance →
    // service_parent_commands): the queued beacon request was answered.
    assert!(
        !device.mac().beacon_responses().is_empty(),
        "a queued MAC parent command is serviced by the tick"
    );

    // Parent Announce sending (run_nwk_maintenance → service_parent_annce).
    assert!(
        !device.parent_annce_due(),
        "the due Parent Announce was consumed"
    );
    assert!(
        device
            .mac()
            .tx_history()
            .iter()
            .any(|record| matches!(record.dst, MacAddress::Short(_, addr) if addr.0 == 0xFFFF)),
        "a due Parent Announce broadcast goes out on the tick"
    );

    // The child is still within its End Device Timeout window.
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .neighbor_table()
            .find_by_short(CHILD)
            .is_some(),
        "a child kept within its window survives the tick"
    );

    // Child End Device Timeout aging (run_parent_nwk_maintenance →
    // age_end_device_children): a tick past the window evicts the child.
    let window =
        zigbee_nwk::frames::ed_timeout_enum_to_seconds(zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT)
            .unwrap() as u16;
    block_on(device.tick(window, &mut clusters));
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .neighbor_table()
            .find_by_short(CHILD)
            .is_none(),
        "the silent child ages out via the joined tick"
    );
}

#[test]
fn announce_parent_broadcasts_only_when_there_are_children() {
    // A childless router has nothing to reconcile.
    let mut empty = centralized_router();
    block_on(empty.announce_parent_now()).unwrap();
    assert!(empty.mac().tx_history().is_empty());

    // With a child, exactly one broadcast Parent Announce goes out.
    let mut device = centralized_router();
    const CHILD: ShortAddress = ShortAddress(0x89AB);
    authenticated_sleepy_child(&mut device, CHILD);
    device.mac_mut().clear_tx_history();
    block_on(device.announce_parent_now()).unwrap();

    let tx = device.mac().tx_history();
    assert_eq!(tx.len(), 1, "one Parent_annce broadcast frame");
    assert!(
        matches!(tx[0].dst, MacAddress::Short(_, addr) if addr.0 == 0xFFFF),
        "Parent_annce is a NWK broadcast"
    );
}

#[test]
fn a_relay_ignores_a_synthetic_parent_nwk_outcome() {
    // The correctness hole this slice closes: `NwkLayer::can_route` is true
    // for a relay, so a parent-only NWK outcome could previously reach the
    // shared handler and be answered. The static role dispatch now makes a
    // relay ignore it — no response, no state mutation.
    let old_address = ShortAddress(0x3344);

    let mut relay = relay();
    relay.mac_mut().clear_tx_history();
    let event = block_on(relay.handle_nwk_command_outcome(
        zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
            src: old_address,
            ieee: CHILD_IEEE,
            capability_info: sleepy_child_capabilities().to_byte(),
            secured: true,
        },
    ));
    assert!(event.is_none());
    assert!(
        relay.mac().tx_history().is_empty(),
        "a relay never answers a child Rejoin Request"
    );
    assert!(
        !relay
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(old_address),
        "a relay queues no Rejoin Response for a sleepy child"
    );

    // Likewise, a relay must not serve the End Device Timeout request.
    let event = block_on(relay.handle_nwk_command_outcome(
        zigbee_nwk::nlde::NwkCommandOutcome::EndDeviceTimeoutRequest {
            src: old_address,
            ieee: CHILD_IEEE,
            requested_timeout: 14,
        },
    ));
    assert!(event.is_none());
    assert!(
        relay.mac().tx_history().is_empty(),
        "a relay never serves an End Device Timeout Request"
    );
}

#[test]
fn a_router_answers_a_synthetic_child_rejoin_outcome() {
    // The same synthetic outcome that a relay ignores is acted on by a
    // router: it queues the indirect Rejoin Response for the sleepy child
    // and records the deferred Trust Center Update-Device.
    let mut device = centralized_router();
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .nwk_mut()
        .nib_mut()
        .permit_joining = true;
    let old_address = ShortAddress(0x3344);
    device.mac_mut().clear_tx_history();

    let event = block_on(device.handle_nwk_command_outcome(
        zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
            src: old_address,
            ieee: CHILD_IEEE,
            capability_info: sleepy_child_capabilities().to_byte(),
            secured: false,
        },
    ));
    assert!(event.is_none());
    assert!(
        device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(old_address),
        "a router queues the Rejoin Response indirectly for a sleepy child"
    );
    assert_eq!(
        device.pending_child_update_count(),
        1,
        "a router defers the coupled Trust Center Update-Device"
    );
}

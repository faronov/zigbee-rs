//! What is left to do for a child, when another event of that child, or of
//! another one, gets in between.

use super::*;
use crate::child_store::{
    ChildDepartureOutcome, ChildLeaveCascadeOutcome, ChildReassignmentOutcome,
    MAX_PERSISTED_CHILDREN, PersistentChild,
};
use zigbee_aps::apsme::{ApsUpdateDeviceStatus, ApsmeSecurityIndication};
use zigbee_nwk::IndirectFrameKind;
use zigbee_nwk::frames::{LeaveCommand, NwkCommandId, NwkHeader};
use zigbee_nwk::neighbor::{ChildTxn, NeighborEntry};
use zigbee_nwk::security::NwkSecurityHeader;

type Device = ZigbeeDevice<MockMac, Router>;

const CHILD: ShortAddress = ShortAddress(0x89AB);

fn capabilities(sleepy: bool, router: bool) -> u8 {
    let mut capabilities = sleepy_child_capabilities();
    capabilities.rx_on_when_idle = !sleepy;
    capabilities.device_type_ffd = router;
    capabilities.to_byte()
}

/// A secured rejoin of `ieee` that asks for `short`; its address afterwards.
fn rejoin(
    device: &mut Device,
    ieee: IeeeAddress,
    short: ShortAddress,
    sleepy: bool,
) -> Option<ShortAddress> {
    let capabilities = capabilities(sleepy, false);
    block_on(device.handle_child_rejoin_request(short, ieee, capabilities, true));
    device.bdb().zdo().nwk().known_child_by_ieee(&ieee)
}

fn poll(device: &mut Device, short: ShortAddress) {
    device
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, short)));
    assert_eq!(block_on(device.service_parent_commands()).processed, 1);
}

fn leave(device: &mut Device, ieee: IeeeAddress, short: ShortAddress) {
    device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(short);
    let left = crate::ParentNwkOutcome::DeviceLeft { src: short, ieee };
    block_on(device.dispatch_parent_nwk_outcome(left));
}

fn record(ieee: u8, short: u16) -> PersistentChild {
    PersistentChild {
        ieee_address: [ieee; 8],
        short_address: short,
        rx_on_when_idle: false,
        security_capable: true,
        is_router: false,
        end_device_timeout: 8,
        removal_pending: false,
        removal_attempts: 0,
        reassignment_address: None,
        departure_pending: false,
    }
}

/// The journal holds exactly the children and departures that are live, with
/// the same work left to do, and a child is told no address it does not hold.
fn assert_saved(device: &mut Device, store: &mut FailingChildStore) {
    device.save_child_table_if_dirty(store).unwrap();
    let table = store.load().unwrap().unwrap();
    assert_eq!(table.validate(), Ok(()));
    let nwk = device.bdb().zdo().nwk();
    let live = nwk.neighbor_table();
    let mut records = 0;
    for entry in live.children().chain(live.departed()) {
        let stored = table.child(&entry.ieee_address).expect("it is stored");
        let txn = entry.txn();
        let moving = matches!(txn, ChildTxn::Move { .. });
        let left = matches!(txn, ChildTxn::Left { .. });
        let leaving = matches!(txn, ChildTxn::Remove { .. });
        assert_eq!(stored.reassignment_address.is_some(), moving, "{entry:?}");
        assert_eq!(stored.departure_pending, left, "{entry:?}");
        assert_eq!(stored.removal_pending, leaving, "{entry:?}");
        assert!(left || stored.short_address == entry.network_address.0);
        let queued = nwk.indirect_queue().has_pending(entry.network_address);
        assert!(moving || !queued, "{entry:?} is told an old change");
        records += 1;
    }
    assert_eq!(table.len(), records);
}

/// The answer to a child's own rejoin gives it the address it has: a change
/// that comes after it is told on its own. One that waits already is part of
/// the answer.
#[test]
fn the_answer_to_a_rejoin_carries_only_an_address_change_before_it() {
    for conflict_first in [false, true] {
        let mut device = centralized_router();
        let mut store = FailingChildStore::default();
        if conflict_first {
            let new = moving(&mut device, &mut store, true);
            service(&mut device, &mut store);
            assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, true), Some(new));
            assert!(!queued(&device, CHILD, IndirectFrameKind::AddressChange));
            assert!(queued(&device, CHILD, IndirectFrameKind::RejoinResponse));
            assert_saved(&mut device, &mut store);
            poll(&mut device, CHILD);
            continue;
        }
        assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, true), Some(CHILD));
        poll(&mut device, CHILD);
        service(&mut device, &mut store);
        block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
        service(&mut device, &mut store);
        let new = new_address(&mut store);
        assert_eq!(known(&device), Some(CHILD));
        poll(&mut device, CHILD);
        service(&mut device, &mut store);
        assert_eq!(known(&device), Some(CHILD), "it has not been heard there");
        poll(&mut device, new);
        assert_eq!(known(&device), Some(new));
        assert_saved(&mut device, &mut store);
    }
}

/// While one address change waits behind another one, a third device asks for
/// the new address: it gets another one, and nobody hears of an address that
/// the journal does not know.
#[test]
fn a_new_address_waiting_for_its_child_is_not_given_away() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let (other, other_ieee) = (ShortAddress(0x1111), [0x31; 8]);
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    for (short, ieee) in [(other, other_ieee), (CHILD, CHILD_IEEE)] {
        assert!(nwk.restore_child(ieee, short, false, true, false, 8));
    }
    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    let ChildReassignmentOutcome::Pending {
        new_short_address, ..
    } = block_on(device.service_pending_child_reassignment(&mut store)).unwrap()
    else {
        panic!("the response waits for the child's poll");
    };
    let new = ShortAddress(new_short_address);
    block_on(device.reassign_conflicting_child(other, other_ieee));

    let third = rejoin(&mut device, [0x33; 8], new, false).unwrap();
    assert_saved(&mut device, &mut store);
    assert_ne!(third, new);
}

/// Two children never get the same new address.
#[test]
fn two_address_changes_never_name_the_same_address() {
    let second = ([0x31; 8], ShortAddress(0x1111));
    let choose = |first_new: Option<u16>| {
        let mut store = FailingChildStore::default();
        let mut table = PersistentChildTable::new([0xA5; 8]);
        table.push(record(0x31, second.1.0)).unwrap();
        let mut first = record(0x22, CHILD.0);
        first.reassignment_address = first_new;
        table.push(first).unwrap();
        store.store(&table).unwrap();
        let mut device = centralized_router();
        assert_eq!(device.restore_child_table(&mut store), Ok(2));
        block_on(device.reassign_conflicting_child(second.1, second.0));
        assert_saved(&mut device, &mut store);
        let table = store.load().unwrap().unwrap();
        table.child(&second.0).unwrap().reassignment_address
    };
    let free = choose(None).unwrap();
    assert_eq!(choose(None), Some(free), "the draw is repeatable");
    assert_ne!(choose(Some(free)), Some(free));
}

/// The address of a child whose departure is not reported yet is nobody
/// else's, but its own when it comes back.
#[test]
fn the_address_of_an_unreported_departure_is_not_given_away() {
    let (mut device, mut store) = staged_remote_departure();
    let other = rejoin(&mut device, [0x33; 8], CHILD, false).unwrap();
    assert_ne!(other, CHILD);
    assert_saved(&mut device, &mut store);

    // A router from the neighborhood that has the address by now.
    let mut neighbor = NeighborEntry::new_from_annce(CHILD, [0x34; 8]);
    neighbor.device_type = zigbee_nwk::neighbor::NeighborDeviceType::Router;
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.neighbor_table_mut().add_or_update(neighbor).unwrap();
    let capabilities = capabilities(false, true);
    block_on(device.handle_child_rejoin_request(CHILD, [0x34; 8], capabilities, true));
    let nwk = device.bdb().zdo().nwk();
    assert_ne!(nwk.known_child_by_ieee(&[0x34; 8]).unwrap(), CHILD);
    assert_saved(&mut device, &mut store);

    assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, false), Some(CHILD));
    assert_eq!(device.pending_child_departure(), None);
    assert_saved(&mut device, &mut store);
}

/// A child that comes back, but whose rejoin fails, is still a child that
/// left.
#[test]
fn a_failed_return_leaves_the_departure_to_report() {
    for sleepy in [false, true] {
        let (mut device, mut store) = staged_remote_departure();
        if sleepy {
            // No room to defer the report of the return.
            for index in 0x40..0x50u8 {
                let short = ShortAddress(0x4000 + u16::from(index));
                let ieee = [index; 8];
                rejoin(&mut device, ieee, short, false).unwrap();
                let status = ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin;
                let _ = device.queue_pending_child_update(short, ieee, short, status);
            }
        } else {
            device.mac_mut().set_tx_failures(16);
        }
        assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, sleepy), None);
        assert_eq!(device.pending_child_departure(), Some(CHILD_IEEE));
        assert_saved(&mut device, &mut store);

        device.mac_mut().set_tx_failures(0);
        let outcome = block_on(device.service_pending_child_departure(&mut store)).unwrap();
        assert_eq!(
            outcome,
            ChildDepartureOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: CHILD.0
            }
        );
        assert_saved(&mut device, &mut store);
    }
}

/// A router child left and was heard from in the neighborhood before it comes
/// back: it is one child, and its departure is over.
#[test]
fn a_router_that_returns_from_the_neighborhood_is_one_child() {
    let capabilities = capabilities(false, true);
    for failures in [16, 0] {
        let (mut device, mut store) = staged_remote_departure();
        let mut neighbor = NeighborEntry::new_from_annce(ShortAddress(0x5555), CHILD_IEEE);
        neighbor.device_type = zigbee_nwk::neighbor::NeighborDeviceType::Router;
        let nwk = device.bdb_mut().zdo_mut().nwk_mut();
        nwk.neighbor_table_mut().add_or_update(neighbor).unwrap();
        assert_eq!(device.pending_child_departure(), Some(CHILD_IEEE));

        device.mac_mut().set_tx_failures(failures);
        block_on(device.handle_child_rejoin_request(CHILD, CHILD_IEEE, capabilities, true));
        assert_saved(&mut device, &mut store);
        let known = device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE);
        assert_eq!(known.is_none(), failures != 0);
        assert_eq!(device.pending_child_departure().is_some(), failures != 0);
    }
}

/// The local Trust Center does not hear that a child left which is back by
/// then: it would revoke the one that is here.
#[test]
fn a_departure_is_not_applied_to_a_child_that_is_back() {
    for sleepy in [false, true] {
        let mut device = centralized_coordinator();
        let mut store = FailingChildStore::default();
        rejoin(&mut device, CHILD_IEEE, CHILD, false).unwrap();
        device.take_pending_security_indication().unwrap();
        leave(&mut device, CHILD_IEEE, CHILD);
        let outcome = block_on(device.service_pending_child_departure(&mut store)).unwrap();
        assert!(matches!(
            outcome,
            ChildDepartureOutcome::PendingLocal { .. }
        ));

        assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, sleepy), Some(CHILD));
        if sleepy {
            assert_eq!(device.take_pending_security_indication(), None);
            poll(&mut device, CHILD);
        }
        let Some(ApsmeSecurityIndication::UpdateDevice(update)) =
            device.take_pending_security_indication()
        else {
            panic!("the return is reported");
        };
        assert_eq!(
            update.status,
            ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin
        );
        assert_saved(&mut device, &mut store);
    }
}

/// A snapshot that does not fit any more next to the parent: the rest is
/// written, instead of being taken for complete.
#[test]
fn a_restore_without_room_for_every_record_is_not_clean() {
    let mut table = PersistentChildTable::new([0xA5; 8]);
    let mut departed = record(1, 0x2000);
    departed.departure_pending = true;
    table.push(departed).unwrap();
    for index in 2..=MAX_PERSISTED_CHILDREN as u8 {
        table
            .push(record(index, 0x2000 + u16::from(index)))
            .unwrap();
    }
    let mut store = FailingChildStore::default();
    store.store(&table).unwrap();

    let mut device = centralized_router();
    let mut parent = NeighborEntry::new_from_annce(ShortAddress::COORDINATOR, TC_IEEE);
    parent.relationship = zigbee_nwk::neighbor::Relationship::Parent;
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.neighbor_table_mut().add_or_update(parent).unwrap();
    assert_eq!(
        device.restore_child_table(&mut store),
        Ok(MAX_PERSISTED_CHILDREN - 1)
    );
    assert!(device.child_table_dirty());
    assert_saved(&mut device, &mut store);
}

/// A removal is only accepted once it is written, also when it is asked for
/// again after the write failed.
#[test]
fn a_removal_asked_for_again_is_written_before_it_is_accepted() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    rejoin(&mut device, CHILD_IEEE, CHILD, false).unwrap();
    device.save_child_table(&mut store).unwrap();
    store.fail_writes = true;
    for _ in 0..2 {
        assert_eq!(
            device.stage_child_removal(&mut store, &CHILD_IEEE),
            Err(ChildStoreError::Hardware)
        );
    }
    store.fail_writes = false;
    assert_eq!(
        device.stage_child_removal(&mut store, &CHILD_IEEE),
        Ok(false)
    );
    assert!(store.load().unwrap().unwrap().pending_removal().is_some());
}

/// The last write of a remove-children Leave fails: this device still leaves.
#[test]
fn a_failed_last_write_does_not_lose_the_leave_of_the_parent() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    device.begin_child_leave_cascade(true);
    device.save_child_table_if_dirty(&mut store).unwrap();
    store.fail_writes = true;
    assert_eq!(
        block_on(device.service_pending_child_leave_cascade(&mut store)),
        Err(ChildStoreError::Hardware)
    );
    store.fail_writes = false;
    assert_eq!(
        block_on(device.service_pending_child_leave_cascade(&mut store)),
        Ok(ChildLeaveCascadeOutcome::Completed { rejoin: true })
    );
    assert!(!store.load().unwrap().unwrap().leave_cascade_pending());
}

/// A Leave to carry out belongs to its network, also without a child.
#[test]
fn a_leave_without_children_is_not_restored_onto_another_network() {
    let mut store = FailingChildStore::default();
    let mut table = PersistentChildTable::new([0x5C; 8]);
    table.set_leave_cascade(false);
    assert!(!table.is_empty());
    store.store(&table).unwrap();
    let mut device = centralized_router();
    assert_eq!(
        device.restore_child_table(&mut store),
        Err(ChildStoreError::ForeignNetwork)
    );
    assert_eq!(
        block_on(device.service_pending_child_leave_cascade(&mut store)),
        Ok(ChildLeaveCascadeOutcome::None)
    );
}

/// A remove-children Leave asks the children to leave and keeps the
/// departures that wait to be reported.
#[test]
fn a_leave_cascade_keeps_the_departures_before_it() {
    let (mut device, mut store) = staged_remote_departure();
    rejoin(&mut device, [0x33; 8], ShortAddress(0x3333), false).unwrap();
    device.begin_child_leave_cascade(false);
    assert_saved(&mut device, &mut store);
    let table = store.load().unwrap().unwrap();
    assert!(table.child(&CHILD_IEEE).unwrap().departure_pending);
    assert!(table.child(&[0x33; 8]).unwrap().removal_pending);
}

/// A sleepy child is only back once it has taken the answer to its rejoin.
#[test]
fn a_sleepy_child_is_not_back_before_it_took_its_answer() {
    for restart in [false, true] {
        let (mut device, mut store) = staged_remote_departure();
        // It asks for another address, and gets the one the journal has.
        let asked = ShortAddress(0x1234);
        assert_eq!(rejoin(&mut device, CHILD_IEEE, asked, true), Some(CHILD));
        assert_saved(&mut device, &mut store);
        let stored = store.load().unwrap().unwrap();
        assert!(stored.child(&CHILD_IEEE).unwrap().departure_pending);
        if restart {
            device = centralized_router();
            assert_eq!(device.restore_child_table(&mut store), Ok(0));
            assert_eq!(device.pending_child_departure(), Some(CHILD_IEEE));
            continue;
        }
        poll(&mut device, asked);
        assert_saved(&mut device, &mut store);
        let stored = store.load().unwrap().unwrap();
        assert!(!stored.child(&CHILD_IEEE).unwrap().departure_pending);
    }
}

/// The Trust Center has a child removed that is not back yet: it stays a
/// child that left.
#[test]
fn a_removal_of_a_child_that_is_not_back_keeps_its_departure() {
    let (mut device, mut store) = staged_remote_departure();
    rejoin(&mut device, CHILD_IEEE, CHILD, true).unwrap();
    device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();
    assert_eq!(device.pending_child_departure(), Some(CHILD_IEEE));
    assert_saved(&mut device, &mut store);
}

/// This router got the address of one of its children meanwhile: the Trust
/// Center hears that the child is gone.
#[test]
fn a_stored_child_that_cannot_be_restored_is_a_departure() {
    let mut store = FailingChildStore::default();
    let mut table = PersistentChildTable::new([0xA5; 8]);
    table.push(record(0x31, ROUTER.0)).unwrap();
    table.push(record(0x32, 0x2222)).unwrap();
    store.store(&table).unwrap();
    let mut device = centralized_router();
    assert_eq!(device.restore_child_table(&mut store), Ok(1));
    assert!(device.child_table_dirty());
    assert_eq!(device.pending_child_departure(), Some([0x31; 8]));
    assert_saved(&mut device, &mut store);
}

/// The answer to a rejoin does not wait under an address another child is
/// about to get, and a rejoin that fails takes nobody else's answer away.
#[test]
fn an_address_kept_for_a_child_gets_no_answer_of_another_device() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_IEEE, CHILD, false, true, false, 8));
    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    device.save_child_table_if_dirty(&mut store).unwrap();
    let stored = store.load().unwrap().unwrap();
    let new = stored.pending_reassignment().unwrap().reassignment_address;
    let new = ShortAddress(new.unwrap());

    let third = rejoin(&mut device, [0x33; 8], new, true).unwrap();
    assert_ne!(third, new);
    let nwk = device.bdb().zdo().nwk();
    assert!(!nwk.indirect_queue().has_pending(new));

    // This one's answer waits; the next one from there finds no room.
    let polled = ShortAddress(0x5555);
    rejoin(&mut device, [0x34; 8], polled, true).unwrap();
    for index in 0x40..0x48u8 {
        let short = ShortAddress(0x4000 + u16::from(index));
        rejoin(&mut device, [index; 8], short, false).unwrap();
        let status = ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin;
        let _ = device.queue_pending_child_update(short, [index; 8], short, status);
    }
    assert_eq!(
        rejoin(&mut device, [0x35; 8], ShortAddress(0x5556), true),
        None
    );
    let nwk = device.bdb().zdo().nwk();
    assert!(nwk.indirect_queue().has_pending(polled));
}

/// A full indirect queue keeps the change of a sleepy child waiting, not the
/// one of a child that listens; nothing is secured in vain.
#[test]
fn an_address_change_without_room_does_not_hold_up_the_others() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    let (listening, listening_ieee) = (ShortAddress(0x3333), [0x33; 8]);
    assert!(nwk.restore_child(CHILD_IEEE, CHILD, false, true, false, 8));
    assert!(nwk.restore_child(listening_ieee, listening, true, true, false, 8));
    while !nwk.indirect_queue().is_full() {
        nwk.enqueue_indirect_for_child(CHILD, &[0xAA]).unwrap();
    }
    for (short, ieee) in [(CHILD, CHILD_IEEE), (listening, listening_ieee)] {
        block_on(device.reassign_conflicting_child(short, ieee));
    }
    let outcome = block_on(device.service_pending_child_reassignment(&mut store)).unwrap();
    assert!(matches!(
        outcome,
        ChildReassignmentOutcome::Pending { child_address, .. } if child_address == listening_ieee
    ));
    let counter = device.bdb().zdo().nwk().nib().outgoing_frame_counter;
    for _ in 0..3 {
        let outcome = block_on(device.service_pending_child_reassignment(&mut store)).unwrap();
        assert!(matches!(outcome, ChildReassignmentOutcome::Pending { .. }));
    }
    let nib = device.bdb().zdo().nwk().nib();
    assert_eq!(nib.outgoing_frame_counter, counter);
}

/// A child that is asked to leave is not told a new address any more.
#[test]
fn a_leave_cascade_takes_back_a_queued_address_change() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_IEEE, CHILD, false, true, false, 8));
    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    block_on(device.service_pending_child_reassignment(&mut store)).unwrap();
    let nwk = device.bdb().zdo().nwk();
    assert!(nwk.indirect_queue().has_pending(CHILD));
    device.begin_child_leave_cascade(false);
    let nwk = device.bdb().zdo().nwk();
    assert!(!nwk.indirect_queue().has_pending(CHILD));
    assert_saved(&mut device, &mut store);
}

/// The host has a child removed, and the user pairs it again at once: the
/// removal, and a Mgmt_Leave_req that the APS still repeats, were for its
/// former membership.
#[test]
fn a_child_that_pairs_again_is_not_removed_any_more() {
    for restart in [false, true] {
        let mut device = centralized_router();
        let mut store = FailingChildStore::default();
        let nwk = device.bdb_mut().zdo_mut().nwk_mut();
        assert!(nwk.restore_child(CHILD_IEEE, CHILD, false, true, false, 8));
        device.save_child_table(&mut store).unwrap();
        let mgmt_leave = [0x40, 0x73];
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        assert!(
            aps.register_ack_pending(0x73, CHILD.0, &mgmt_leave)
                .is_some()
        );
        assert_eq!(
            device.stage_child_removal(&mut store, &CHILD_IEEE),
            Ok(true)
        );
        block_on(device.service_pending_child_removal(&mut store)).unwrap();
        let nwk = device.bdb().zdo().nwk();
        assert!(nwk.indirect_queue().has_pending(CHILD));
        if restart {
            device = centralized_router();
            device.restore_child_table(&mut store).unwrap();
            assert_eq!(device.pending_child_removal(), Some(CHILD_IEEE));
        }

        let new = associate_sleepy_child(&mut device);
        assert_ne!(new, CHILD);
        assert_eq!(device.pending_child_removal(), None);
        let proof = child_secured_command(new, &[0x0B, 8, 0], 1);
        block_on(device.process_incoming(&proof, &mut []));
        for _ in 0..30 {
            block_on(PlatformServices::delay_micros(device.mac_mut(), 1_000_000));
            block_on(device.tick(1, &mut []));
            block_on(device.service_pending_child_removal(&mut store)).unwrap();
            let nwk = device.bdb().zdo().nwk();
            assert!(!nwk.has_pending_indirect_kind(new, zigbee_nwk::IndirectFrameKind::Leave));
            poll(&mut device, new);
        }
        let to_child = device
            .mac()
            .tx_history()
            .iter()
            .filter(|sent| sent.dst == MacAddress::Short(PAN, new))
            .count();
        assert_eq!(to_child, 1, "only the answer to its own request");
        let nwk = device.bdb().zdo().nwk();
        assert!(nwk.child_is_authorized(&CHILD_IEEE));
        assert_saved(&mut device, &mut store);
        let stored = store.load().unwrap().unwrap();
        assert_eq!(stored.child(&CHILD_IEEE).unwrap().short_address, new.0);
        assert_eq!(stored.pending_removal(), None);
    }
}

/// A child with an address change; its new address.
fn moving(device: &mut Device, store: &mut FailingChildStore, sleepy: bool) -> ShortAddress {
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_IEEE, CHILD, !sleepy, true, false, 8));
    device.save_child_table(store).unwrap();
    block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
    assert_saved(device, store);
    new_address(store)
}

fn new_address(store: &mut FailingChildStore) -> ShortAddress {
    let table = store.load().unwrap().unwrap();
    let new = table.child(&CHILD_IEEE).unwrap().reassignment_address;
    ShortAddress(new.expect("an address change"))
}

fn service(device: &mut Device, store: &mut FailingChildStore) -> ChildReassignmentOutcome {
    block_on(device.service_pending_child_reassignment(store)).unwrap()
}

fn known(device: &Device) -> Option<ShortAddress> {
    device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE)
}

/// An authenticated frame of the child.
fn speak(device: &mut Device, short: ShortAddress, counter: u32) {
    let no_route = [NwkCommandId::NetworkStatus as u8, 0x00, 0x00, 0x00];
    let frame = child_secured_command(short, &no_route, counter);
    block_on(device.process_incoming(&frame, &mut []));
}

/// The last NWK command the parent has sent.
fn last_command(device: &Device) -> std::vec::Vec<u8> {
    let sent = device.mac().tx_history().last().unwrap();
    let frame = sent.payload.as_slice();
    let (_, header_len) = NwkHeader::parse(frame).unwrap();
    let (security, security_len) = NwkSecurityHeader::parse(&frame[header_len..]).unwrap();
    let mut aad = frame[..header_len + security_len].to_vec();
    aad[header_len] |= 0x05;
    zigbee_nwk::security::NwkSecurity::new()
        .decrypt(&aad, &frame[aad.len()..], &NETWORK_KEY, &security)
        .unwrap()
        .to_vec()
}

fn queued(device: &Device, short: ShortAddress, kind: IndirectFrameKind) -> bool {
    let nwk = device.bdb().zdo().nwk();
    nwk.has_pending_indirect_kind(short, kind)
}

fn pass(device: &mut Device, seconds: usize) {
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    for _ in 0..seconds {
        nwk.neighbor_table_mut().age_tick();
    }
}

/// The new address is not free any more: a child that is still at its old one
/// gets another, before it hears of the first or after that.
#[test]
fn a_taken_new_address_is_replaced_once_the_child_is_known_not_to_have_it() {
    for told in [false, true] {
        let mut device = centralized_router();
        let mut store = FailingChildStore::default();
        let new = moving(&mut device, &mut store, true);
        service(&mut device, &mut store);
        if told {
            poll(&mut device, CHILD);
        }
        let nwk = device.bdb_mut().zdo_mut().nwk_mut();
        nwk.update_neighbor_address(new, [0x33; 8]);
        if told {
            // It may be there: neither address is given up, nor for a poll,
            // which can be somebody else's.
            pass(&mut device, 60);
            poll(&mut device, CHILD);
            service(&mut device, &mut store);
            assert_eq!(new_address(&mut store), new);
            assert!(!device.bdb().zdo().nwk().indirect_queue().has_pending(CHILD));
            speak(&mut device, CHILD, 1);
        }
        service(&mut device, &mut store);
        service(&mut device, &mut store);
        let other = new_address(&mut store);
        assert!(other != new && other != CHILD);
        assert_eq!(known(&device), Some(CHILD));
        let nwk = device.bdb().zdo().nwk();
        assert_eq!(nwk.indirect_queue().pending_count(CHILD), 1);
        poll(&mut device, CHILD);
        poll(&mut device, other);
        assert_eq!(known(&device), Some(other));
        assert_saved(&mut device, &mut store);
    }
}

/// A listening child is told once, acknowledged or not, and then only if it
/// is heard at its old address. Until then nothing is written either.
#[test]
fn a_listening_child_is_told_its_new_address_once_and_then_waited_for() {
    for failures in [0, 1] {
        let mut device = centralized_router();
        let mut store = FailingChildStore::default();
        let new = moving(&mut device, &mut store, false);
        device.mac_mut().set_tx_failures(failures);
        device.mac_mut().clear_tx_history();
        store.fail_writes = true;
        for _ in 0..100 {
            service(&mut device, &mut store);
            pass(&mut device, 60);
        }
        assert_eq!(device.mac().tx_history().len(), 1 - failures as usize);
        assert!(!device.has_timed_work(), "waiting keeps nobody awake");
        poll(&mut device, CHILD);
        service(&mut device, &mut store);
        assert_eq!(device.mac().tx_history().len(), 2 - failures as usize);
        assert_eq!(known(&device), Some(CHILD));
        store.fail_writes = false;
        poll(&mut device, new);
        assert_eq!(known(&device), Some(new));
        assert_saved(&mut device, &mut store);
        assert!(matches!(
            service(&mut device, &mut store),
            ChildReassignmentOutcome::None
        ));
    }
}

/// A child that takes the response and stays: after three of them it is asked
/// to rejoin, and gets its new address with the answer. A burst of polls is
/// not three times.
#[test]
fn a_child_that_ignores_its_new_address_is_asked_to_rejoin() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let new = moving(&mut device, &mut store, true);
    for _ in 0..3 {
        service(&mut device, &mut store);
        assert!(queued(&device, CHILD, IndirectFrameKind::AddressChange));
        for _ in 0..10 {
            poll(&mut device, CHILD);
            service(&mut device, &mut store);
            let nwk = device.bdb().zdo().nwk();
            assert!(
                !nwk.indirect_queue().has_pending(CHILD),
                "it was told just now"
            );
        }
        pass(&mut device, 10);
    }
    service(&mut device, &mut store);
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.tick_router_maintenance(200);
    assert!(queued(&device, CHILD, IndirectFrameKind::AddressChange));
    device.mac_mut().clear_tx_history();
    poll(&mut device, CHILD);
    let leave = last_command(&device);
    assert_eq!(leave[0], NwkCommandId::Leave as u8);
    assert!(LeaveCommand::parse(&leave[1..]).unwrap().rejoin);
    assert_eq!(known(&device), Some(CHILD), "it remains a child");
    assert_eq!(new_address(&mut store), new);
    assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, true), Some(new));
    poll(&mut device, CHILD);
    assert_eq!(known(&device), Some(new));
    assert_saved(&mut device, &mut store);
}

/// The Trust Center has it removed while that Leave waits: the one it gets
/// does not ask it back.
#[test]
fn a_removal_replaces_a_leave_that_asks_to_rejoin() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    moving(&mut device, &mut store, true);
    for _ in 0..3 {
        service(&mut device, &mut store);
        poll(&mut device, CHILD);
        pass(&mut device, 10);
    }
    service(&mut device, &mut store);
    assert!(queued(&device, CHILD, IndirectFrameKind::AddressChange));
    device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();
    assert!(!queued(&device, CHILD, IndirectFrameKind::AddressChange));
    block_on(device.service_pending_child_removal(&mut store)).unwrap();
    assert!(queued(&device, CHILD, IndirectFrameKind::Leave));
}

/// It does not rejoin either: the parent leaves it alone until the conflict is
/// reported again.
#[test]
fn an_address_change_ends_after_the_leave() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    moving(&mut device, &mut store, true);
    for _ in 0..4 {
        service(&mut device, &mut store);
        poll(&mut device, CHILD);
        pass(&mut device, 10);
        poll(&mut device, CHILD);
    }
    let outcome = service(&mut device, &mut store);
    assert!(matches!(outcome, ChildReassignmentOutcome::Pending { .. }));
    assert!(!device.bdb().zdo().nwk().indirect_queue().has_pending(CHILD));
    speak(&mut device, CHILD, 1);
    let outcome = service(&mut device, &mut store);
    assert!(matches!(outcome, ChildReassignmentOutcome::None));
    assert_eq!(known(&device), Some(CHILD));
    assert_saved(&mut device, &mut store);
}

/// The child was told, and then not heard for hours, while its parent
/// restarted twice: one record with both addresses, written once, and the
/// child is found at either of them.
#[test]
fn a_child_not_heard_since_it_was_told_is_found_after_restarts() {
    for sleepy in [false, true] {
        for moved in [false, true] {
            let mut device = centralized_router();
            let mut store = FailingChildStore::default();
            let new = moving(&mut device, &mut store, sleepy);
            service(&mut device, &mut store);
            if sleepy {
                poll(&mut device, CHILD);
            }
            let stored = store.load().unwrap().unwrap();
            store.fail_writes = true;
            for _ in 0..3 {
                pass(&mut device, 2 * 3600);
                service(&mut device, &mut store);
                assert_eq!(device.save_child_table_if_dirty(&mut store), Ok(false));
                device = centralized_router();
                assert_eq!(device.restore_child_table(&mut store), Ok(1));
                service(&mut device, &mut store);
            }
            store.fail_writes = false;
            assert_eq!(store.load().unwrap().unwrap(), stored);
            assert_eq!(stored.len(), 1);
            assert_eq!(new_address(&mut store), new);

            if moved {
                poll(&mut device, new);
            } else {
                poll(&mut device, CHILD);
                service(&mut device, &mut store);
                if sleepy {
                    poll(&mut device, CHILD);
                }
                assert_eq!(known(&device), Some(CHILD));
                poll(&mut device, new);
            }
            assert_eq!(known(&device), Some(new));
            assert_saved(&mut device, &mut store);
        }
    }
}

/// A poll does not say who polls. At an address where somebody else is known
/// it says nothing of the child.
#[test]
fn a_poll_of_a_known_device_does_not_complete_an_address_change() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let new = moving(&mut device, &mut store, true);
    service(&mut device, &mut store);
    poll(&mut device, CHILD);
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.update_neighbor_address(new, [0x33; 8]);
    poll(&mut device, new);
    assert_eq!(known(&device), Some(CHILD));
    assert_eq!(new_address(&mut store), new);
}

/// Also a frame of the child says where it is.
#[test]
fn a_frame_of_the_child_completes_its_address_change() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let new = moving(&mut device, &mut store, true);
    service(&mut device, &mut store);
    poll(&mut device, CHILD);
    speak(&mut device, new, 1);
    assert_eq!(known(&device), Some(new));
    assert_saved(&mut device, &mut store);
}

/// Another device polls from the new address while the child is still at its
/// old one: the parent takes that for the child. It heals as for any child
/// that is lost (R22 §3.6.10.4), with its record kept, and the Trust Center
/// does not hear that it left.
#[test]
fn a_change_completed_by_a_poll_of_a_stranger_heals() {
    for told in [false, true] {
        let mut device = centralized_router();
        let mut store = FailingChildStore::default();
        let new = moving(&mut device, &mut store, true);
        service(&mut device, &mut store);
        if told {
            // Its radio acknowledged the response, that was all.
            poll(&mut device, CHILD);
        }
        poll(&mut device, new);
        assert_eq!(known(&device), Some(new));
        assert_saved(&mut device, &mut store);
        device.mac_mut().clear_tx_history();

        let nwk = device.bdb_mut().zdo_mut().nwk_mut();
        nwk.tick_router_maintenance(200);
        let asked = (0..3).any(|_| {
            poll(&mut device, CHILD);
            !device.mac().tx_history().is_empty()
        });
        assert!(asked, "a poll without a parent is answered by a Leave");
        let sent = device.mac().tx_history().last().unwrap();
        assert!(sent.indirect && sent.dst == MacAddress::Short(PAN, CHILD));
        assert_eq!(known(&device), Some(new), "the record is not touched");

        assert_eq!(rejoin(&mut device, CHILD_IEEE, CHILD, true), Some(new));
        poll(&mut device, CHILD);
        poll(&mut device, new);
        assert_eq!(known(&device), Some(new));
        assert_eq!(device.pending_child_departure(), None);
        let table = store.load().unwrap().unwrap();
        assert_eq!((table.len(), table.pending_departure()), (1, None));
        assert_saved(&mut device, &mut store);
    }
}

/// A child that may have its new address is removed: at either address its
/// next poll is answered by a Leave without rejoin.
#[test]
fn a_removal_reaches_a_child_at_its_new_address() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let new = moving(&mut device, &mut store, true);
    service(&mut device, &mut store);
    poll(&mut device, CHILD);
    device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();
    assert_eq!(known(&device), Some(CHILD));
    device.mac_mut().clear_tx_history();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    nwk.tick_router_maintenance(200);
    for _ in 0..3 {
        poll(&mut device, new);
    }
    let sent = device.mac().tx_history().last().unwrap();
    assert_eq!(sent.dst, MacAddress::Short(PAN, new));
    let leave = last_command(&device);
    assert_eq!(leave[0], NwkCommandId::Leave as u8);
    assert!(!LeaveCommand::parse(&leave[1..]).unwrap().rejoin);
}

/// Frames that keep coming for a child do not hold back its removal.
#[test]
fn other_frames_for_a_child_do_not_stop_its_removal() {
    let mut device = centralized_router();
    let mut store = FailingChildStore::default();
    let nwk = device.bdb_mut().zdo_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_IEEE, CHILD, false, true, false, 8));
    device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();
    for _ in 0..40 {
        let nwk = device.bdb_mut().zdo_mut().nwk_mut();
        if nwk.known_child_by_ieee(&CHILD_IEEE).is_none() {
            break;
        }
        if nwk.indirect_queue().pending_count(CHILD) < 2 {
            nwk.enqueue_indirect_for_child(CHILD, &[0xAA]).unwrap();
        }
        nwk.tick_router_maintenance(1);
        block_on(device.service_pending_child_removal(&mut store)).unwrap();
    }
    assert_eq!(known(&device), None, "removed after three attempts");
}

/// A device asks again from another address: nobody else gets its first
/// answer, or the parent would take that for its return.
#[test]
fn a_repeated_rejoin_takes_the_first_answer_back() {
    for sleepy in [false, true] {
        let (mut device, mut store) = staged_remote_departure();
        rejoin(&mut device, CHILD_IEEE, CHILD, true).unwrap();
        assert!(queued(&device, CHILD, IndirectFrameKind::RejoinResponse));
        let elsewhere = ShortAddress(0x1234);
        let sleepy_now = capabilities(sleepy, false);
        block_on(device.handle_child_rejoin_request(elsewhere, CHILD_IEEE, sleepy_now, true));
        assert!(!queued(&device, CHILD, IndirectFrameKind::RejoinResponse));
        assert_eq!(
            queued(&device, elsewhere, IndirectFrameKind::RejoinResponse),
            sleepy
        );
        // Another device polls from the first address.
        poll(&mut device, CHILD);
        assert_saved(&mut device, &mut store);
        let stored = store.load().unwrap().unwrap();
        let departure = stored.child(&CHILD_IEEE).unwrap().departure_pending;
        assert_eq!(departure, sleepy, "only its own poll ends it");
    }
}

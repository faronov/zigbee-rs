//! Initial network-key delivery, its intents and restarts.

use super::*;

/// A joiner that never uses its network key (it cannot decrypt the
/// Transport-Key: a wrong install key; or it is gone) is sent it once
/// per retry interval only until `bdbTrustCenterNodeJoinTimeout`, also
/// when no link-key exchange is required; then its admission is
/// removed and nothing more goes out, also after a restart, which
/// starts a new, equally bounded deadline.
#[test]
fn an_undelivered_network_key_is_resent_only_until_the_join_timeout() {
    for restart in [false, true] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_node_join_timeout = 15;
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        device.mac_mut().clear_tx_history();
        begin_join(&mut runtime, &mut device, CHILD_A, short);
        let (mut device, mut runtime) = if restart {
            run_seconds(&mut runtime, &mut device, 8);
            let saved = runtime.store_mut().load().unwrap().unwrap();
            let mut reboot_store = RamTrustCenterDeviceStore::new();
            reboot_store.store(&saved).unwrap();
            let mut rebooted = restored_coordinator(&mut security_store);
            lenient(&mut rebooted);
            rebooted
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            restore_child_at(&mut rebooted, CHILD_A, short);
            let mut runtime = TrustCenterRuntime::new(reboot_store);
            block_on(runtime.initialize(&mut rebooted)).unwrap();
            (rebooted, runtime)
        } else {
            (device, runtime)
        };
        run_seconds(&mut runtime, &mut device, 60);
        let sent = device.mac().tx_history().len();
        // The first send, then one every 5 s within the 15 s deadline.
        assert!(
            (2..=1 + 15 / 5).contains(&sent),
            "restart {restart}: {sent} Transport-Keys"
        );
        let pending = runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .is_some_and(|stored| stored.network_key_pending && !stored.removal_pending);
        assert!(!pending, "restart {restart}: the admission ended");
        assert!(runtime.table().device(&CHILD_A).is_none());
        device.mac_mut().clear_tx_history();
        run_seconds(&mut runtime, &mut device, 120);
        assert!(
            device.mac().tx_history().is_empty(),
            "restart {restart}: nothing is resent afterwards"
        );
    }
}

/// A joiner that failed at this node joins again through a router just
/// after its first deadline, before the coordinator polled: the removal and
/// the replay clean-up of the first attempt do not end the second.
#[test]
fn a_failed_joiners_deadline_does_not_end_its_join_through_a_router() {
    let mut device = coordinator();
    lenient(&mut device);
    let router = add_child(&mut device, CHILD_A);
    let first = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, router);
    begin_join(&mut runtime, &mut device, CHILD_B, first);
    device.aps_mut().nwk_mut().remove_child_by_ieee(&CHILD_B);
    let timeout = u32::from(device.bdb().attributes().trust_center_node_join_timeout);
    block_on(device.mac_mut().delay_micros((timeout + 1) * 1_000_000));

    let second = join_through_router(&mut runtime, &mut device);
    assert_eq!(runtime.pending_device_replay_tombstone(), None);
    assert_eq!(runtime.pending_local_child_removal(&device), None);
    run_seconds(&mut runtime, &mut device, 2 * timeout);
    assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_B, (CHILD_A, second));
    assert!(device.mac().tx_history().is_empty(), "no Remove-Device");
}

/// A member that is being removed (its unique key verified, the coordinator
/// restarted meanwhile) comes back with a Trust Center rejoin, to this node
/// or to a router, with joining closed or open. A rejoin is no pairing: it
/// gets no network key, and its removal goes to where it is now.
#[test]
fn a_trust_center_rejoin_does_not_end_a_removal() {
    use zigbee_bdb::trust_center::{TrustCenterKeyAttributes, TrustCenterKeyOrigin};
    // (joining open, at a router)
    for case in [(false, false), (false, true), (true, false), (true, true)] {
        let (joining_open, at_router) = case;
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        let router = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, router);
        let short = if at_router {
            join_through_router(&mut runtime, &mut device)
        } else {
            let short = add_child(&mut device, CHILD_B);
            join(&mut runtime, &mut device, CHILD_B, short);
            short
        };
        let mut saved = runtime.store_mut().load().unwrap().unwrap();
        let stored = saved.device_mut(&CHILD_B).unwrap();
        stored.device.link_key = [0xA5; 16];
        stored.device.key_origin = TrustCenterKeyOrigin::GeneratedUnique;
        stored.device.key_attributes = TrustCenterKeyAttributes::Verified;
        stored.removal_pending = true;
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&saved).unwrap();

        let mut rebooted = restored_coordinator(&mut security_store);
        lenient(&mut rebooted);
        restore_child_at(&mut rebooted, CHILD_A, router);
        if !at_router {
            restore_child_at(&mut rebooted, CHILD_B, short);
        }
        rebooted.aps_mut().nwk_mut().nib_mut().permit_joining = joining_open;
        let mut runtime = TrustCenterRuntime::new(store);
        block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store))
            .unwrap();
        rebooted.mac_mut().clear_tx_history();
        block_on(runtime.handle_indication(
            &mut rebooted,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: if at_router { CHILD_A } else { TC },
                device_address: CHILD_B,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            }),
        ))
        .unwrap();
        let stored = *runtime.live_state().unwrap().device(&CHILD_B).unwrap();
        assert!(stored.removal_pending, "{case:?}: still being removed");
        assert!(!stored.network_key_pending, "{case:?}: no network key");
        // The Remove-Device to its router; its own parent asks it to leave.
        assert_eq!(
            rebooted.mac().tx_history().len(),
            usize::from(at_router),
            "{case:?}"
        );
        if at_router {
            complete_pending_submission(&mut runtime, &mut rebooted);
        } else {
            assert_eq!(
                runtime.pending_local_child_removal(&rebooted),
                Some(CHILD_B)
            );
            rebooted.aps_mut().nwk_mut().remove_child_by_ieee(&CHILD_B);
            block_on(runtime.poll(&mut rebooted)).unwrap();
        }
        assert_eq!(
            runtime.pending_device_replay_tombstone(),
            Some(CHILD_B),
            "{case:?}"
        );
        runtime
            .complete_pending_device_revocation(&mut rebooted, CHILD_B)
            .unwrap();
        assert!(
            runtime.table().device(&CHILD_B).is_none(),
            "{case:?}: removed"
        );
    }
}

/// A secured rejoin proves the network key an admission still waits for: its
/// deadline ends. Without it the device would be removed as undelivered.
#[test]
fn a_secured_rejoin_ends_the_network_key_deadline() {
    let mut device = coordinator();
    lenient(&mut device);
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    assert!(device.aps_mut().nwk_mut().authorize_child(short));
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: short,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    run_seconds(&mut runtime, &mut device, 60);
    assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_A, (TC, short));
}

/// A child of this node restored from a backup with a key that is not
/// verified (here the well-known one of a legacy device) has not
/// announced itself to this Trust Center: the restored child table gives
/// its device type. When its first rejoin after the restore is a Trust
/// Center rejoin and the coordinator restarts before it uses the key, it
/// stays a member: the resends end, its record and key stay.
#[test]
fn a_restored_child_rejoining_across_a_restart_stays_a_member() {
    for restart in [false, true] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_node_join_timeout = 15;
        let short = ShortAddress(0x4C21);
        restore_child_at(&mut device, CHILD_A, short);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime
            .restore_link_key(
                &mut device,
                CHILD_A,
                DEFAULT_TC_LINK_KEY,
                zigbee_bdb::trust_center::TrustCenterKeyOrigin::DefaultGlobal,
                zigbee_bdb::trust_center::TrustCenterKeyAttributes::Provisional,
                Some((TC, short)),
            )
            .unwrap();
        let restored = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
        assert_eq!(
            restored.is_router,
            Some(false),
            "the restored child table's type (an end device)"
        );
        // A device that is no child of this node gets no type.
        runtime
            .restore_link_key(
                &mut device,
                CHILD_B,
                DEFAULT_TC_LINK_KEY,
                zigbee_bdb::trust_center::TrustCenterKeyOrigin::DefaultGlobal,
                zigbee_bdb::trust_center::TrustCenterKeyAttributes::Provisional,
                None,
            )
            .unwrap();
        assert_eq!(
            runtime
                .live_state()
                .unwrap()
                .device(&CHILD_B)
                .unwrap()
                .is_router,
            None
        );

        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            }),
        ))
        .unwrap();
        assert!(runtime.table().network_key_delivery_for_member(&CHILD_A));
        let (mut device, mut runtime) = if restart {
            run_seconds(&mut runtime, &mut device, 3);
            let saved = runtime.store_mut().load().unwrap().unwrap();
            let mut reboot_store = RamTrustCenterDeviceStore::new();
            reboot_store.store(&saved).unwrap();
            let mut rebooted = restored_coordinator(&mut security_store);
            lenient(&mut rebooted);
            rebooted
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            restore_child_at(&mut rebooted, CHILD_A, short);
            let mut runtime = TrustCenterRuntime::new(reboot_store);
            block_on(runtime.initialize(&mut rebooted)).unwrap();
            assert!(
                runtime.table().network_key_delivery_for_member(&CHILD_A),
                "re-armed as a member"
            );
            (rebooted, runtime)
        } else {
            (device, runtime)
        };
        run_seconds(&mut runtime, &mut device, 60);
        let kept = *runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap_or_else(|| panic!("restart {restart}: the restored child was removed"));
        assert!(
            !kept.network_key_pending && !kept.removal_pending,
            "restart {restart}"
        );
        assert_eq!(kept.device.link_key, DEFAULT_TC_LINK_KEY);
        assert!(
            runtime.table().device(&CHILD_A).is_some(),
            "restart {restart}"
        );
    }
}

/// A member's Trust Center rejoin whose network key is never used only
/// stops being sent it, also when the coordinator restarts before the
/// key is delivered: its record and committed key stay (the type its
/// membership announced marks it a member after the restart).
#[test]
fn an_undelivered_member_rejoin_survives_a_restart() {
    for restart in [false, true] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        lenient(&mut device);
        device
            .bdb_mut()
            .attributes_mut()
            .trust_center_node_join_timeout = 15;
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        let member = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
        assert!(!member.network_key_pending && member.is_router.is_some());
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            }),
        ))
        .unwrap();
        let stored = *runtime.live_state().unwrap().device(&CHILD_A).unwrap();
        assert!(stored.network_key_pending, "restart {restart}");
        assert_eq!(
            stored.is_router, member.is_router,
            "restart {restart}: the member keeps its announced type"
        );
        assert!(runtime.table().network_key_delivery_for_member(&CHILD_A));
        let (mut device, mut runtime) = if restart {
            run_seconds(&mut runtime, &mut device, 3);
            let saved = runtime.store_mut().load().unwrap().unwrap();
            let mut reboot_store = RamTrustCenterDeviceStore::new();
            reboot_store.store(&saved).unwrap();
            let mut rebooted = restored_coordinator(&mut security_store);
            lenient(&mut rebooted);
            rebooted
                .bdb_mut()
                .attributes_mut()
                .trust_center_node_join_timeout = 15;
            restore_child_at(&mut rebooted, CHILD_A, short);
            let mut runtime = TrustCenterRuntime::new(reboot_store);
            block_on(runtime.initialize(&mut rebooted)).unwrap();
            assert!(
                runtime.table().network_key_delivery_for_member(&CHILD_A),
                "re-armed as a member"
            );
            (rebooted, runtime)
        } else {
            (device, runtime)
        };
        run_seconds(&mut runtime, &mut device, 60);
        let kept = *runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap_or_else(|| panic!("restart {restart}: the member was removed"));
        assert!(
            !kept.network_key_pending && !kept.removal_pending,
            "restart {restart}"
        );
        assert_eq!(kept.device.link_key, member.device.link_key);
        assert!(
            runtime.table().device(&CHILD_A).is_some(),
            "restart {restart}"
        );
        device.mac_mut().clear_tx_history();
        run_seconds(&mut runtime, &mut device, 60);
        assert!(
            device.mac().tx_history().is_empty(),
            "restart {restart}: nothing is resent afterwards"
        );
    }
}

/// More network keys pending after a restart than the table has
/// delivery deadlines (state of an earlier image): those without one are
/// not sent again, their intent ends at the first poll; the others keep
/// their bounded deadline.
#[test]
fn a_restored_network_key_without_a_delivery_deadline_is_not_resent() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    lenient(&mut device);
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    let mut saved = runtime.store_mut().load().unwrap().unwrap();
    let template = *saved.device(&CHILD_A).unwrap();
    assert!(template.network_key_pending);
    let extra = |n: usize| [0x60, n as u8, 0, 0, 0, 0, 0, 0x22];
    for n in 0..MAX_NETWORK_KEY_DELIVERIES {
        let mut copy = template;
        copy.device.ieee_address = extra(n);
        saved.upsert(copy).unwrap();
    }
    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store.store(&saved).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    lenient(&mut rebooted);
    restore_child_at(&mut rebooted, CHILD_A, short);
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    let last = extra(MAX_NETWORK_KEY_DELIVERIES - 1);
    assert!(runtime.table().network_key_delivery_pending(&CHILD_A));
    assert!(!runtime.table().network_key_delivery_pending(&last));
    run_seconds(&mut runtime, &mut rebooted, 1);
    let state = runtime.live_state().unwrap();
    assert!(
        !state.device(&last).unwrap().network_key_pending,
        "no deadline: the intent ends"
    );
    assert!(state.device(&CHILD_A).unwrap().network_key_pending);
    run_seconds(&mut runtime, &mut rebooted, 60);
    rebooted.mac_mut().clear_tx_history();
    run_seconds(&mut runtime, &mut rebooted, 60);
    assert!(rebooted.mac().tx_history().is_empty(), "nothing is resent");
    let state = runtime.live_state().unwrap();
    assert!(
        state
            .devices()
            .iter()
            .all(|stored| !stored.network_key_pending || stored.removal_pending)
    );
}

#[test]
fn initial_sleepy_key_intent_survives_queue_loss_and_mac_delivery() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    assert!(device.mac().tx_history().is_empty());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    block_on(runtime.poll(&mut device)).unwrap();
    let saved = runtime.store_mut().load().unwrap().unwrap();
    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store.store(&saved).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    // The child never received the key, so it returns by an unsecured
    // rejoin that keeps its address (child addresses are stochastic).
    assert_eq!(
        rebooted.aps_mut().nwk_mut().handle_child_rejoin(
            short,
            CHILD_A,
            sleepy_capability(),
            false
        ),
        Ok(short)
    );
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert!(rebooted.mac().tx_history().is_empty());

    poll_child(&mut rebooted, short);
    assert_eq!(rebooted.mac().tx_history().len(), 1);
    assert!(rebooted.mac().tx_history()[0].indirect);
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending,
        "even MAC delivery is not proof of key installation"
    );
    poll_child(&mut rebooted, short);
    assert_eq!(
        rebooted.mac().tx_history().len(),
        1,
        "ordinary polls do not multiply retries"
    );
    block_on(
        rebooted
            .mac_mut()
            .delay_micros(INITIAL_NETWORK_KEY_RETRY_US),
    );
    block_on(runtime.poll(&mut rebooted)).unwrap();
    poll_child(&mut rebooted, short);
    assert_eq!(
        rebooted.mac().tx_history().len(),
        2,
        "lost delivery is retried after a bounded interval"
    );

    assert!(rebooted.aps_mut().nwk_mut().authorize_child(short));
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    runtime
        .handle_device_announce(&rebooted, CHILD_A, short, 0x80)
        .unwrap();
    assert!(
        !runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
}

#[test]
fn initial_key_intent_creation_failure_never_sends_or_admits() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            }),
        )),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    block_on(device.mac_mut().delay_micros(1_000_000));
    block_on(runtime.poll(&mut device)).unwrap();
    poll_child(&mut device, short);
    assert!(device.mac().tx_history().is_empty());
    assert!(runtime.table().device(&CHILD_A).is_none());
    assert!(runtime.live_state().unwrap().device(&CHILD_A).is_none());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .is_none()
    );
    assert!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .is_none()
    );
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    poll_child(&mut device, short);
    assert_eq!(device.mac().tx_history().len(), 1);
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
}

#[test]
fn a_failed_commit_whose_reload_fails_closes_until_reinitialized() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    poll_child(&mut device, short);
    assert!(device.aps_mut().nwk_mut().authorize_child(short));
    runtime.store_mut().fail_next_store = true;
    runtime.store_mut().fail_loads = true;
    assert_eq!(
        runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    // The mutated live state could not be re-synchronised: the runtime
    // refuses everything instead of running ahead of flash.
    assert!(!runtime.is_initialized());
    assert!(runtime.live_state().is_none());
    assert_eq!(
        runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
        Err(TrustCenterRuntimeError::NotJoined)
    );
    // Re-initialization restores the durable (pre-failure) intent.
    runtime.store_mut().fail_loads = false;
    block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
    assert!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
}

#[test]
fn write_into_constructs_the_new_runtime_in_place() {
    let mut storage =
        core::mem::MaybeUninit::<TrustCenterRuntime<RamTrustCenterDeviceStore>>::uninit();
    // Poison: nothing may be read before it is written.
    unsafe {
        storage.as_mut_ptr().write_bytes(0xA5, 1);
        TrustCenterRuntime::write_into(storage.as_mut_ptr(), RamTrustCenterDeviceStore::new());
    }
    let runtime = unsafe { storage.assume_init_mut() };
    assert!(!runtime.is_initialized());
    assert!(runtime.live_state().is_none());
    assert_eq!(runtime.table().devices().count(), 0);
    assert!(!runtime.has_pending_transactions());
    assert_eq!(runtime.last_transport_error(), None);
    assert_eq!(runtime.pending_device_replay_tombstone(), None);
    assert_eq!(runtime.state, PersistentTrustCenterState::new([0; 8]));
    let mut device = coordinator();
    block_on(runtime.initialize(&mut device)).unwrap();
    assert!(runtime.is_initialized());
    unsafe { storage.assume_init_drop() };
}

#[test]
fn initial_key_completion_failure_keeps_live_and_durable_intent() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    poll_child(&mut device, short);
    assert!(device.aps_mut().nwk_mut().authorize_child(short));
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        runtime.handle_device_announce(&device, CHILD_A, short, 0x80),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    runtime
        .handle_device_announce(&device, CHILD_A, short, 0x80)
        .unwrap();
    assert!(
        !runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
}

#[test]
fn new_initial_key_intent_does_not_complete_from_restored_authorization() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    assert!(device.aps().nwk().child_is_authorized(&CHILD_A));
    assert!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    let store = core::mem::take(runtime.store_mut());

    let mut rebooted = restored_coordinator(&mut security_store);
    assert!(
        rebooted
            .aps_mut()
            .nwk_mut()
            .restore_child(CHILD_A, short, true, true, false, 8)
    );
    let mut runtime = TrustCenterRuntime::new(store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
    runtime
        .handle_device_announce(&rebooted, CHILD_A, short, 0x8C)
        .unwrap();
    assert!(
        !runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .network_key_pending
    );
}

#[test]
fn device_announce_completion_is_atomic_and_does_not_admit_unknown_peers() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, short);
    runtime.store_mut().fail_next_store = true;
    runtime
        .handle_device_announce(&device, CHILD_B, ShortAddress(0x1234), 0x8E)
        .unwrap();
    assert!(runtime.store().fail_next_store);
    assert!(runtime.live_state().unwrap().device(&CHILD_B).is_none());
    assert_eq!(
        runtime.handle_device_announce(&device, CHILD_A, short, 0x8E),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    let live = runtime.live_state().unwrap().device(&CHILD_A).unwrap();
    assert!(live.network_key_pending);
    assert_eq!(live.is_router, None);
    let durable = runtime.store_mut().load().unwrap().unwrap();
    assert!(durable.device(&CHILD_A).unwrap().network_key_pending);
    assert_eq!(durable.device(&CHILD_A).unwrap().is_router, None);
    runtime
        .handle_device_announce(&device, CHILD_A, short, 0x8E)
        .unwrap();
    let durable = runtime.store_mut().load().unwrap().unwrap();
    assert!(!durable.device(&CHILD_A).unwrap().network_key_pending);
    assert_eq!(durable.device(&CHILD_A).unwrap().is_router, Some(true));
}

/// A device joined through a router whose record is gone before the device
/// used its network key: the delivery runs into its deadline, also over a
/// restart. Every poll, and every start, used to end in an error.
#[test]
fn an_undelivered_network_key_without_its_parents_record_runs_into_its_deadline() {
    for restart in [false, true] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let parent = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        lenient(&mut device);
        join(&mut runtime, &mut device, CHILD_A, parent);
        for (source_address, device_address, device_short_address, status) in [
            (
                CHILD_A,
                CHILD_B,
                ShortAddress(0x3344),
                ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            ),
            (TC, CHILD_A, parent, ApsUpdateDeviceStatus::DeviceLeft),
        ] {
            block_on(runtime.handle_indication(
                &mut device,
                ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                    source_address,
                    device_address,
                    device_short_address,
                    status,
                }),
            ))
            .unwrap();
        }
        runtime
            .complete_pending_device_revocation(&mut device, CHILD_A)
            .unwrap();
        if restart {
            let snapshot = runtime.store_mut().load().unwrap().unwrap();
            let mut store = RamTrustCenterDeviceStore::new();
            store.store(&snapshot).unwrap();
            device = restored_coordinator(&mut security_store);
            lenient(&mut device);
            runtime = TrustCenterRuntime::new(store);
            block_on(runtime.initialize(&mut device)).unwrap();
            assert!(runtime.is_initialized());
        }
        assert!(runtime.table().device(&CHILD_A).is_none());
        assert!(runtime.table().device(&CHILD_B).is_some());

        let timeout = device.bdb().attributes().trust_center_node_join_timeout;
        run_seconds(&mut runtime, &mut device, u32::from(timeout) + 2);
        assert_eq!(
            runtime.pending_device_replay_tombstone(),
            Some(CHILD_B),
            "restart {restart}"
        );
        assert!(runtime.table().device(&CHILD_B).is_none());
    }
}

#[test]
fn remote_initial_key_waits_for_child_evidence_not_tunnel_delivery() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let parent = add_child(&mut device, CHILD_A);
    let child = ShortAddress(0x3344);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent);
    device.mac_mut().clear_tx_history();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: child,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        }),
    ))
    .unwrap();
    assert_eq!(device.mac().tx_history().len(), 1);
    let snapshot = runtime.store_mut().load().unwrap().unwrap();
    assert!(snapshot.device(&CHILD_B).unwrap().network_key_pending);

    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store.store(&snapshot).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    restore_child_at(&mut rebooted, CHILD_A, parent);
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert_eq!(
        rebooted.mac().tx_history().len(),
        1,
        "reboot resends the tunnel"
    );
    runtime
        .handle_device_announce(&rebooted, CHILD_B, parent, 0x80)
        .unwrap();
    assert!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_B)
            .unwrap()
            .network_key_pending
    );
    runtime
        .handle_device_announce(&rebooted, CHILD_B, child, 0x80)
        .unwrap();
    assert!(
        !runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_B)
            .unwrap()
            .network_key_pending
    );
}

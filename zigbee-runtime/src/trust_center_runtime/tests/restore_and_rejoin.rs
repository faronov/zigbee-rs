//! Restore barrier, rejoins, unknown-key devices, departures, host events
//! and install codes.

use super::*;

#[test]
fn authenticated_policy_denials_do_not_stop_the_trust_center() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let unknown = [0x99; 8];

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: unknown,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: unknown,
            key_type: 0x04,
            hash: [0; 16],
        }),
    ))
    .unwrap();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RemoveDevice(ApsmeRemoveDeviceIndication {
            source_address: unknown,
            child_address: CHILD_A,
        }),
    ))
    .unwrap();

    assert!(!runtime.has_pending_transactions());
}

#[test]
fn restore_barrier_blocks_pending_delivery_and_indications() {
    let mut device = coordinator();
    let child_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    begin_join(&mut runtime, &mut device, CHILD_A, child_short);
    let mut snapshot = runtime.store_mut().load().unwrap().unwrap();
    snapshot.device_mut(&CHILD_A).unwrap().network_key_pending = true;
    runtime.store_mut().store(&snapshot).unwrap();
    device.mac_mut().clear_tx_history();

    runtime.restore_before_replay(&mut device, 0).unwrap();
    assert!(!runtime.is_initialized());
    assert_eq!(
        block_on(runtime.poll(&mut device)),
        Err(TrustCenterRuntimeError::NotJoined)
    );
    assert_eq!(
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: CHILD_A,
                device_short_address: child_short,
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        )),
        Err(TrustCenterRuntimeError::NotJoined)
    );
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

    device
        .restore_incoming_replay_state(&mut RamSecurityStateStore::new())
        .unwrap();
    block_on(runtime.resume_after_replay_restore(&mut device)).unwrap();
    assert!(runtime.is_initialized());
    assert!(!device.mac().tx_history().is_empty());
}

#[test]
fn failed_restore_of_a_live_runtime_closes_the_barrier() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime.store_mut().fail_next_store = true;
    device.mac_mut().clear_tx_history();
    assert_eq!(
        runtime.restore_before_replay(&mut device, 0),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert!(!runtime.is_initialized());
    assert_eq!(
        block_on(runtime.poll(&mut device)),
        Err(TrustCenterRuntimeError::NotJoined)
    );
    assert_eq!(
        block_on(runtime.resume_after_replay_restore(&mut device)),
        Err(TrustCenterRuntimeError::NotJoined)
    );
    assert!(device.mac().tx_history().is_empty());
    runtime.restore_before_replay(&mut device, 0).unwrap();
    block_on(runtime.resume_after_replay_restore(&mut device)).unwrap();
    assert!(runtime.is_initialized());
}

#[test]
fn duplicate_device_left_for_unknown_device_is_idempotent() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let unknown = [0x99; 8];

    for _ in 0..2 {
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: TC,
                device_address: unknown,
                device_short_address: ShortAddress(0x4455),
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        ))
        .unwrap();
        assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
        runtime
            .complete_pending_device_revocation(&mut device, unknown)
            .unwrap();
    }

    assert!(!runtime.has_pending_transactions());
}

/// A restored child without a link key (an EZSP backup lists only its
/// address) rejoins its parent, the NCP, with a network-secured Rejoin
/// Request: the Trust Center admits it, keeps it, and installs no key.
#[test]
fn a_secured_rejoin_of_a_restored_child_without_a_key_is_admitted_and_kept() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    device.mac_mut().clear_tx_history();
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
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_A,
            admitted: true,
            ..
        })
    ));
    let entry = *runtime.table().device(&CHILD_A).unwrap();
    assert_eq!(entry.key_origin, TrustCenterKeyOrigin::Unknown);
    assert_eq!((entry.parent_address, entry.short_address), (TC, short));
    // Durable, without a removal or a key transport on the air.
    let stored = runtime.store_mut().load().unwrap().unwrap();
    assert_eq!(
        stored.device(&CHILD_A).unwrap().device.key_origin,
        TrustCenterKeyOrigin::Unknown
    );
    assert!(!runtime.has_pending_transactions());
    assert!(runtime.pending_delivery.is_none());
    assert!(device.mac().tx_history().is_empty());
    // No APS standing: a private key nobody else holds is installed, so
    // APS never falls back to the default global key for the device.
    let private = device
        .aps()
        .security()
        .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
        .expect("a private key")
        .key;
    assert_ne!(private, DEFAULT_TC_LINK_KEY);
    assert_ne!(private, [0; 16]);
    assert_eq!(private, entry.link_key);
    assert_eq!(stored.device(&CHILD_A).unwrap().device.link_key, private);
    // The child stays where it was, past any join deadline.
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(
        device
            .aps()
            .nwk()
            .neighbor_table()
            .children()
            .any(|child| child.ieee_address == CHILD_A)
    );
    assert!(runtime.table().device(&CHILD_A).is_some());
}

/// A device registered with an unknown key (anyone holding the network
/// key can get there with a secured rejoin) is no parent: its
/// Update-Devices neither move a known device nor report it gone.
#[test]
fn an_unknown_key_device_is_not_an_update_device_parent() {
    let mut device = coordinator();
    let victim_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_B, victim_short);
    let victim = *runtime.table().device(&CHILD_B).unwrap();
    let rogue_short = add_sleepy_child(&mut device, CHILD_A);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: rogue_short,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    assert!(!runtime.table().device(&CHILD_A).unwrap().link_key_known());
    #[cfg(feature = "host-passthrough")]
    while runtime.take_host_event().is_some() {}
    device.mac_mut().clear_tx_history();
    for (short, status) in [
        (0x5A5A, ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin),
        (0x5A5A, ApsUpdateDeviceStatus::DeviceLeft),
        (victim_short.0, ApsUpdateDeviceStatus::DeviceLeft),
    ] {
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: ShortAddress(short),
                status,
            }),
        ))
        .unwrap();
    }
    assert_eq!(runtime.table().device(&CHILD_B), Some(&victim));
    assert_eq!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_B)
            .unwrap()
            .device,
        victim
    );
    #[cfg(feature = "host-passthrough")]
    assert_eq!(runtime.take_host_event(), None);
    assert!(device.mac().tx_history().is_empty());
}

/// Unicast network-key distribution needs a key shared with each
/// router: an unknown-key device is skipped (never sent the key under
/// its private or the global key) and does not block the router list.
#[test]
fn unicast_rotation_skips_unknown_key_devices() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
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
    let target = runtime.prepare_network_key_rotation(&mut device).unwrap();
    device.refresh_security_state(&mut security_store).unwrap();
    // Its role is unknown, yet it does not hold up the router list.
    runtime
        .commit_network_key_rotation(&device, target, NetworkKeyUpdateMethod::Unicast)
        .unwrap();
    // Even announced as a router, it is not a target.
    runtime
        .handle_device_announce(&device, CHILD_A, short, 0x8E)
        .unwrap();
    device.mac_mut().clear_tx_history();
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(device.mac().tx_history().is_empty());
    assert_eq!(
        runtime.network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
}

/// An application key with an unknown-key partner could never reach it:
/// the request is refused and nothing is staged.
#[test]
fn an_application_key_with_an_unknown_key_partner_is_refused() {
    let mut device = coordinator();
    let known = add_child(&mut device, CHILD_B);
    let unknown = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_B, known);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: unknown,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    device.mac_mut().clear_tx_history();
    for (source, partner) in [(CHILD_B, CHILD_A), (CHILD_A, CHILD_B)] {
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
                source_address: source,
                key_type: ApsRequestKeyType::ApplicationLink,
                partner_address: Some(partner),
            }),
        ))
        .unwrap();
    }
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let live = runtime.live_state().unwrap();
    assert!(live.pending_application_key().is_none());
    assert!(live.device(&CHILD_A).unwrap().pending_link_key.is_none());
    assert!(device.mac().tx_history().is_empty());
}

/// The single pending application key cannot hold every other pair off
/// forever: undelivered after its timeout (counted again from the first
/// poll after a reboot), it is dropped and another pair may ask.
#[test]
fn an_undeliverable_application_key_expires_even_across_a_reboot() {
    let mut device = coordinator();
    // No initial key exchange: the partners stay for the whole wait.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_require_key_exchange = false;
    let a = add_child(&mut device, CHILD_A);
    let b = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, a);
    join(&mut runtime, &mut device, CHILD_B, b);
    device.mac_mut().set_tx_failures(u32::MAX);
    let request = |source, partner| {
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: source,
            key_type: ApsRequestKeyType::ApplicationLink,
            partner_address: Some(partner),
        })
    };
    block_on(runtime.handle_indication(&mut device, request(CHILD_A, CHILD_B))).unwrap();
    assert!(
        runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .is_some()
    );
    // Reboot: the pending key is durable, its age is not.
    let durable = runtime.store_mut().load().unwrap().unwrap();
    let mut store = RamTrustCenterDeviceStore::new();
    store.store(&durable).unwrap();
    let mut runtime = TrustCenterRuntime::new(store);
    block_on(runtime.initialize(&mut device)).unwrap();
    block_on(runtime.poll(&mut device)).unwrap();
    for _ in 0..APPLICATION_LINK_KEY_TIMEOUT_SECS - 1 {
        block_on(device.mac_mut().delay_micros(1_000_000));
        block_on(runtime.poll(&mut device)).unwrap();
    }
    assert!(
        runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .is_some(),
        "still within its timeout"
    );
    block_on(device.mac_mut().delay_micros(2_000_000));
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(
        runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .is_none()
    );
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .pending_application_key()
            .is_none()
    );
    // Another pair is served again.
    block_on(runtime.handle_indication(&mut device, request(CHILD_B, CHILD_A))).unwrap();
    assert_eq!(
        runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .map(|pending| pending.initiator_address),
        Some(CHILD_B)
    );
}

fn restored(address: IeeeAddress, key: u8, origin: TrustCenterKeyOrigin) -> LinkKeyRestore {
    LinkKeyRestore {
        address,
        key: [key; 16],
        origin,
        attributes: TrustCenterKeyAttributes::Verified,
        location: None,
        incoming_floor: None,
        is_router: None,
    }
}

fn fill_in<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    keys: &[LinkKeyRestore],
) -> std::vec::Vec<Result<(), TrustCenterRuntimeError>> {
    let mut taken = std::vec![None; keys.len()];
    let stored = runtime.restore_link_keys(
        device,
        keys.len(),
        |index| keys.get(index).copied(),
        |index, result| taken[index] = Some(result),
    );
    taken
        .into_iter()
        .map(|result| result.unwrap_or_else(|| stored.map(|()| unreachable!())))
        .collect()
}

/// The live incoming floor of `address`, once a frame was received.
fn live_floor(device: &ZigbeeDevice<MockMac>, address: &IeeeAddress) -> Option<u32> {
    device
        .aps()
        .security()
        .find_key(address, ApsKeyType::TrustCenterLinkKey)
        .filter(|entry| entry.incoming_frame_counter_valid)
        .map(|entry| entry.incoming_frame_counter)
}

/// The incoming floor of a backup holds after the restore and after a
/// restart of the coordinator.
#[test]
fn a_restored_key_keeps_its_incoming_floor() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    // CHILD_B rejoined before its key came: it is known without one.
    runtime
        .restore_link_key(
            &mut device,
            CHILD_B,
            [0; 16],
            TrustCenterKeyOrigin::Unknown,
            TrustCenterKeyAttributes::Verified,
            Some((TC, ShortAddress(0x1234))),
        )
        .unwrap();
    let keys = [CHILD_A, CHILD_B].map(|address| LinkKeyRestore {
        incoming_floor: Some(50_000),
        ..restored(address, 0x5A, TrustCenterKeyOrigin::GeneratedUnique)
    });
    assert_eq!(fill_in(&mut runtime, &mut device, &keys), [Ok(()), Ok(())]);
    let entry = runtime.table().device(&CHILD_B).unwrap();
    assert_eq!(
        (entry.link_key, entry.short_address),
        ([0x5A; 16], ShortAddress(0x1234))
    );

    let store = core::mem::take(runtime.store_mut());
    let mut rebooted = restored_coordinator(&mut security_store);
    let mut reloaded = TrustCenterRuntime::new(store);
    block_on(reloaded.initialize(&mut rebooted)).unwrap();
    for device in [&mut device, &mut rebooted] {
        for address in [CHILD_A, CHILD_B] {
            let security = device.aps_mut().security_mut();
            assert!(
                !security.incoming_floor_predates_key(&address, ApsKeyType::TrustCenterLinkKey)
            );
            for (counter, fresh) in [(49_999, false), (50_000, false), (50_001, true)] {
                assert_eq!(
                    security.check_frame_counter(&address, ApsKeyType::TrustCenterLinkKey, counter),
                    fresh
                );
            }
        }
    }
}

/// A device the table has stays as it is: its counters, its key's origin
/// and a key replacement under way. Only another key is refused, and the
/// same address given twice.
#[test]
fn a_known_device_is_not_touched_by_a_restored_key() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime
        .restore_link_key(
            &mut device,
            CHILD_A,
            [0x11; 16],
            TrustCenterKeyOrigin::InstallCode,
            TrustCenterKeyAttributes::Verified,
            Some((TC, ShortAddress(0x1234))),
        )
        .unwrap();
    // Received since the last checkpoint.
    device.aps_mut().security_mut().commit_frame_counter(
        &CHILD_A,
        ApsKeyType::TrustCenterLinkKey,
        101,
    );
    runtime.table.await_replacement_key(CHILD_A, 10).unwrap();
    let before = *runtime.table().device(&CHILD_A).unwrap();
    let stores = runtime.store.stores;

    let same = LinkKeyRestore {
        incoming_floor: Some(7),
        ..restored(CHILD_A, 0x11, TrustCenterKeyOrigin::GeneratedUnique)
    };
    let other = restored(CHILD_A, 0x22, TrustCenterKeyOrigin::GeneratedUnique);
    let differs = Err(TrustCenterError::DeviceKeyDiffers.into());
    let twice = Err(TrustCenterError::DuplicateDevice.into());
    assert_eq!(fill_in(&mut runtime, &mut device, &[same]), [Ok(())]);
    assert_eq!(
        fill_in(&mut runtime, &mut device, &[other, same]),
        [differs, twice]
    );
    assert_eq!(runtime.store.stores, stores);
    assert_eq!(*runtime.table().device(&CHILD_A).unwrap(), before);
    assert_eq!(live_floor(&device, &CHILD_A), Some(101));
    assert_eq!(live_tc_key(&device, &CHILD_A), Some([0x11; 16]));
    assert!(runtime.table.has_pending_link_key_for(&CHILD_A));

    // Of two keys for one new device the first counts.
    let b = [0x31, 0x32].map(|key| restored(CHILD_B, key, TrustCenterKeyOrigin::GeneratedUnique));
    assert_eq!(fill_in(&mut runtime, &mut device, &b), [Ok(()), twice]);
    assert_eq!(live_tc_key(&device, &CHILD_B), Some([0x31; 16]));
    assert_eq!(runtime.store.stores, stores + 1);
}

/// A key written after the restore finds its device in the restored child
/// table: the device is a member where it is, and may do a Trust Center
/// rejoin.
#[test]
fn a_key_filled_in_for_a_live_child_has_its_location_and_type() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    restore_child_at(&mut device, CHILD_A, ShortAddress(0x4C21));
    let keys = [CHILD_A, CHILD_B]
        .map(|address| restored(address, 0x5A, TrustCenterKeyOrigin::GeneratedUnique));
    assert_eq!(fill_in(&mut runtime, &mut device, &keys), [Ok(()), Ok(())]);
    let child = runtime.table().device(&CHILD_A).unwrap();
    assert_eq!(
        (child.parent_address, child.short_address),
        (TC, ShortAddress(0x4C21))
    );
    assert!(child.has_completed_admission());
    let state = runtime.live_state().unwrap();
    assert_eq!(state.device(&CHILD_A).unwrap().is_router, Some(false));
    assert!(
        !runtime
            .table()
            .device(&CHILD_B)
            .unwrap()
            .has_completed_admission()
    );
}

/// The live counters are ahead of the stored ones until the next
/// checkpoint. Storing the device again (here: its rejoin) keeps them.
#[test]
fn storing_a_device_again_does_not_lower_its_live_floor() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime
        .provision_link_key(&mut device, CHILD_A, [0x11; 16])
        .unwrap();
    device.aps_mut().security_mut().commit_frame_counter(
        &CHILD_A,
        ApsKeyType::TrustCenterLinkKey,
        101,
    );
    runtime
        .upsert_table_device(&mut device, &CHILD_A, false)
        .unwrap();
    assert_eq!(live_floor(&device, &CHILD_A), Some(101));
}

/// The keys of a restore or a push cost one journal store, not one each;
/// a refused one does not keep the others out.
#[test]
fn restored_keys_are_stored_together() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    let keys = [
        restored(CHILD_A, 0x5A, TrustCenterKeyOrigin::GeneratedUnique),
        restored([0; 8], 0x5B, TrustCenterKeyOrigin::GeneratedUnique),
        restored(CHILD_B, 0x5C, TrustCenterKeyOrigin::EzspHashed),
    ];
    let before = runtime.store.stores;
    let mut taken = [None; 4];
    runtime
        .restore_link_keys(
            &mut device,
            4,
            |index| keys.get(index).copied(),
            |index, result| taken[index] = Some(result.is_ok()),
        )
        .unwrap();
    assert_eq!(taken, [Some(true), Some(false), Some(true), None]);
    assert_eq!(runtime.store.stores, before + 1);
    let stored = runtime.store.inner.load().unwrap().unwrap();
    for key in [keys[0], keys[2]] {
        let device = stored.device(&key.address).unwrap().device;
        assert_eq!((device.link_key, device.key_origin), (key.key, key.origin));
    }
}

/// After a store that failed, the table, the live APS keys and the journal
/// hold the same keys: the old ones when nothing was written, the new ones
/// when only the check after the write failed. A repeated call then finds
/// its keys and writes nothing.
#[test]
fn a_failed_store_leaves_table_live_keys_and_journal_alike() {
    for written in [false, true] {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        runtime
            .provision_link_key(&mut device, CHILD_B, [0x11; 16])
            .unwrap();
        let fail = |runtime: &mut TrustCenterRuntime<FailingStore>| {
            runtime.store.fail_next_store = !written;
            runtime.store.fail_next_check = written;
        };
        let alike = |runtime: &mut TrustCenterRuntime<FailingStore>,
                     device: &ZigbeeDevice<MockMac>,
                     address: IeeeAddress,
                     key: Option<[u8; 16]>| {
            let table = runtime.table().device(&address).map(|d| d.link_key);
            let journal = runtime.store.inner.load().unwrap().unwrap();
            let journal = journal.device(&address).map(|d| d.device.link_key);
            assert_eq!(table, key, "written: {written}");
            assert_eq!(journal, key, "written: {written}");
            assert_eq!(live_tc_key(device, &address), key, "written: {written}");
            assert!(runtime.is_initialized());
        };

        let new = [restored(
            CHILD_A,
            0x5A,
            TrustCenterKeyOrigin::GeneratedUnique,
        )];
        fail(&mut runtime);
        assert!(fill_in(&mut runtime, &mut device, &new)[0].is_err());
        alike(
            &mut runtime,
            &device,
            CHILD_A,
            written.then_some([0x5A; 16]),
        );

        // The host sets another key for a known device.
        fail(&mut runtime);
        assert!(
            runtime
                .provision_link_key(&mut device, CHILD_B, [0x22; 16])
                .is_err()
        );
        let key = if written { [0x22; 16] } else { [0x11; 16] };
        alike(&mut runtime, &device, CHILD_B, Some(key));

        // Again: a key that is there needs no store.
        runtime.store.fail_next_store = written;
        assert_eq!(fill_in(&mut runtime, &mut device, &new), [Ok(())]);
        alike(&mut runtime, &device, CHILD_A, Some([0x5A; 16]));
    }
}

/// A Trust Center rejoin would need the unknown key for the network key:
/// refused without a command, and the restored child entry stays.
#[test]
fn a_refused_trust_center_rejoin_keeps_the_restored_child() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime
        .restore_link_key(
            &mut device,
            CHILD_A,
            [0; 16],
            TrustCenterKeyOrigin::Unknown,
            TrustCenterKeyAttributes::Verified,
            Some((TC, short)),
        )
        .unwrap();
    device.mac_mut().clear_tx_history();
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
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_A,
            admitted: false,
            ..
        })
    ));
    assert!(runtime.pending_delivery.is_none());
    assert!(device.mac().tx_history().is_empty());
    assert!(runtime.table().device(&CHILD_A).is_some());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .is_some()
    );
    assert!(
        device
            .aps()
            .nwk()
            .neighbor_table()
            .children()
            .any(|child| child.ieee_address == CHILD_A)
    );
}

/// With the root of a restored EmberZNet network, a device admitted by a
/// secured rejoin gets the key that Trust Center gave it, installed for
/// APS, and the root survives a reboot with the table.
#[cfg(feature = "ncp-capacity")]
#[test]
fn an_admitted_device_gets_its_ezsp_hashed_key_from_the_restored_root() {
    let mut device = coordinator();
    let short = add_sleepy_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    let root = [0x3C; 16];
    runtime
        .set_ezsp_hashed_link_key_root(&device, Some(root))
        .unwrap();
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
    let expected = zigbee_aps::security::derive_ezsp_hashed_link_key(&root, &CHILD_A);
    let entry = *runtime.table().device(&CHILD_A).unwrap();
    assert_eq!(entry.key_origin, TrustCenterKeyOrigin::EzspHashed);
    assert_eq!(entry.key_attributes, TrustCenterKeyAttributes::Verified);
    assert_eq!(entry.link_key, expected);
    assert_eq!((entry.parent_address, entry.short_address), (TC, short));
    assert_eq!(entry.join_timeout_remaining_secs, 0);
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .map(|key| key.key),
        Some(expected)
    );
    let stored = runtime.store_mut().load().unwrap().unwrap();
    assert_eq!(stored.ezsp_hashed_link_key_root(), Some(root));
    assert_eq!(stored.device(&CHILD_A).unwrap().device.link_key, expected);
    assert_eq!(
        runtime.derive_ezsp_link_key(&mut device, &CHILD_A),
        Some(expected)
    );
}

#[test]
fn rejected_unknown_secured_rejoin_is_removed_without_a_device_record() {
    let mut device = coordinator();
    // The strict policy: no secured rejoin of a device not admitted.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    let parent_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent_short);
    device.mac_mut().clear_tx_history();

    let unknown = [0x99; 8];
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: unknown,
            device_short_address: ShortAddress(0x4455),
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();

    assert!(runtime.table().device(&unknown).is_none());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&unknown)
            .is_none()
    );
    complete_pending_submission(&mut runtime, &mut device);
    assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
    runtime
        .complete_pending_device_revocation(&mut device, unknown)
        .unwrap();
    assert!(!runtime.has_pending_transactions());
}

#[test]
fn delayed_device_left_does_not_revoke_a_new_parent_or_address() {
    let mut device = coordinator();
    device.bdb_mut().attributes_mut().trust_center_allow_rejoins = true;
    let old_short = add_child(&mut device, CHILD_A);
    let parent_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, old_short);
    join(&mut runtime, &mut device, CHILD_B, parent_short);
    device.aps_mut().nwk_mut().remove_neighbor(old_short);
    let new_short = ShortAddress(0x4455);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_B,
            device_address: CHILD_A,
            device_short_address: new_short,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    assert_eq!(
        runtime.table().device(&CHILD_A).unwrap().parent_address,
        CHILD_B
    );
    let stores = runtime.store().stores;
    for (parent, short) in [(TC, old_short), (CHILD_B, old_short)] {
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: parent,
                device_address: CHILD_A,
                device_short_address: short,
                status: ApsUpdateDeviceStatus::DeviceLeft,
            }),
        ))
        .unwrap();
        assert_eq!(runtime.pending_device_replay_tombstone(), None);
        assert_eq!(
            runtime.table().device(&CHILD_A).unwrap().short_address,
            new_short
        );
    }
    assert_eq!(runtime.store().stores, stores);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_B,
            device_address: CHILD_A,
            device_short_address: new_short,
            status: ApsUpdateDeviceStatus::DeviceLeft,
        }),
    ))
    .unwrap();
    assert_eq!(runtime.pending_device_replay_tombstone(), Some(CHILD_A));
}

#[test]
fn device_left_after_completed_revocation_does_not_rewrite_the_tc_store() {
    let mut device = coordinator();
    let child_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(CountingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_short);
    let left = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
        source_address: TC,
        device_address: CHILD_A,
        device_short_address: child_short,
        status: ApsUpdateDeviceStatus::DeviceLeft,
    });
    block_on(runtime.handle_indication(&mut device, left)).unwrap();
    runtime
        .complete_pending_device_revocation(&mut device, CHILD_A)
        .unwrap();
    let stores = runtime.store().stores;
    for _ in 0..2 {
        block_on(runtime.handle_indication(&mut device, left)).unwrap();
        runtime
            .complete_pending_device_revocation(&mut device, CHILD_A)
            .unwrap();
    }
    assert_eq!(runtime.store().stores, stores);
    assert!(runtime.table().device(&CHILD_A).is_none());
    assert!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .is_none()
    );
}

#[test]
fn rejected_unknown_rejoin_propagates_store_failure_before_transmit() {
    let mut device = coordinator();
    // The strict policy: no secured rejoin of a device not admitted.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    let parent_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent_short);
    let unknown = [0x99; 8];
    let indication = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
        source_address: CHILD_A,
        device_address: unknown,
        device_short_address: ShortAddress(0x4455),
        status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
    });
    runtime.store_mut().fail_next_store = true;
    device.mac_mut().clear_tx_history();
    assert_eq!(
        block_on(runtime.handle_indication(&mut device, indication)),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(device.mac().tx_history().is_empty());
    assert!(!runtime.has_pending_transactions());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .pending_unknown_removals()
            .is_empty()
    );

    block_on(runtime.handle_indication(&mut device, indication)).unwrap();
    assert!(!device.mac().tx_history().is_empty());
    complete_pending_submission(&mut runtime, &mut device);
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        runtime.complete_pending_device_revocation(&mut device, unknown),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
    assert_eq!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .pending_unknown_removals()
            .len(),
        1
    );
    // Retrying completion must retry the failed write, not silently clear
    // the in-memory transaction and claim success.
    runtime
        .complete_pending_device_revocation(&mut device, unknown)
        .unwrap();
    assert!(!runtime.has_pending_transactions());
}

#[test]
fn unknown_rejection_finishes_if_its_parent_is_revoked_before_send_commit() {
    let mut device = coordinator();
    // The strict policy: no secured rejoin of a device not admitted.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    let parent_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent_short);
    let unknown = [0x99; 8];
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: unknown,
            device_short_address: ShortAddress(0x4455),
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    assert!(runtime.pending_delivery.is_some());
    device.mac_mut().clear_tx_history();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: parent_short,
            status: ApsUpdateDeviceStatus::DeviceLeft,
        }),
    ))
    .unwrap();
    runtime
        .complete_pending_device_revocation(&mut device, CHILD_A)
        .unwrap();
    assert!(
        runtime.pending_delivery.is_none(),
        "do not retransmit to a revoked parent"
    );
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(runtime.pending_device_replay_tombstone(), Some(unknown));
    runtime
        .complete_pending_device_revocation(&mut device, unknown)
        .unwrap();
    assert!(!runtime.has_pending_transactions());
    assert!(device.mac().tx_history().is_empty());
}

#[test]
fn unregistered_forwarder_cannot_admit_or_remove_devices() {
    let mut device = coordinator();
    let child_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_short);
    let before = runtime.store_mut().load().unwrap();
    for status in [
        ApsUpdateDeviceStatus::DeviceLeft,
        ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
    ] {
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: [0x99; 8],
                device_address: CHILD_A,
                device_short_address: child_short,
                status,
            }),
        ))
        .unwrap();
    }
    assert_eq!(runtime.store_mut().load().unwrap(), before);
    assert!(runtime.pending_device_replay_tombstone().is_none());
    assert!(!runtime.has_pending_transactions());
}

#[test]
fn rejected_unknown_rejoin_survives_reboot_without_becoming_admitted() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    // The strict policy: no secured rejoin of a device not admitted.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    let parent_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent_short);
    let unknown = [0x99; 8];
    let update = ApsmeUpdateDeviceIndication {
        source_address: CHILD_A,
        device_address: unknown,
        device_short_address: ShortAddress(0x4455),
        status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
    };
    block_on(runtime.handle_indication(&mut device, ApsmeSecurityIndication::UpdateDevice(update)))
        .unwrap();
    assert!(runtime.pending_delivery.is_some());
    let store = core::mem::take(runtime.store_mut());
    drop(runtime);
    drop(device); // Lose the volatile local-submission state.

    let mut device = restored_coordinator(&mut security_store);
    assert!(
        device
            .aps_mut()
            .nwk_mut()
            .restore_child(CHILD_A, parent_short, true, true, true, 8)
    );
    let mut rebooted = TrustCenterRuntime::new(store);
    rebooted.restore_before_replay(&mut device, 0).unwrap();
    device
        .restore_incoming_replay_state(&mut security_store)
        .unwrap();
    assert!(device.mac().tx_history().is_empty());
    block_on(rebooted.resume_after_replay_restore(&mut device)).unwrap();
    assert!(
        rebooted.pending_delivery.is_some(),
        "removal is resent after the restore barrier"
    );
    assert!(rebooted.table().device(&unknown).is_none());
    assert!(
        rebooted
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&unknown)
            .is_none()
    );

    // Even an otherwise-permitted new join cannot overtake removal at the
    // old parent and create an admitted entry while that command is live.
    block_on(rebooted.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            ..update
        }),
    ))
    .unwrap();
    assert!(rebooted.table().device(&unknown).is_none());
    complete_pending_submission(&mut rebooted, &mut device);
    rebooted
        .complete_pending_device_revocation(&mut device, unknown)
        .unwrap();
    assert!(
        rebooted
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .pending_unknown_removals()
            .is_empty()
    );
}

#[cfg(feature = "global-aps-counter")]
mod global_aps {
    use super::*;
    use crate::trust_center_store::PersistentTrustCenterDevice;
    use crate::trust_center_store::tests::per_key::state_read_from_version_4;
    use zigbee_bdb::trust_center::TrustCenterDevice;

    fn initialized<S: TrustCenterDeviceStore>(
        store: S,
        device: &mut ZigbeeDevice<MockMac>,
    ) -> TrustCenterRuntime<S> {
        let mut runtime = TrustCenterRuntime::new(store);
        block_on(runtime.initialize(device)).unwrap();
        runtime
    }

    fn take(device: &mut ZigbeeDevice<MockMac>, count: u32) -> u32 {
        let mut last = 0;
        for _ in 0..count {
            last = device
                .aps_mut()
                .security_mut()
                .next_global_frame_counter()
                .unwrap();
        }
        last
    }

    #[test]
    fn fresh_coordinator_reserves_above_the_nwk_limit_before_any_aps_send() {
        let mut device = coordinator();
        let nwk_limit = device.aps().nwk().nib().outgoing_frame_counter_limit;
        // Composed but not initialized: every APS-secured send is refused.
        assert_eq!(device.aps().security().global_outgoing_counter(), None);
        let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
        let checkpoint = runtime.global_aps_counter(&device).unwrap();
        assert_eq!(checkpoint.current, nwk_limit);
        assert_eq!(
            checkpoint.durable_limit,
            nwk_limit + APS_COUNTER_RESERVATION
        );
        assert_eq!(
            runtime
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .global_aps_limit(),
            checkpoint.durable_limit
        );
    }

    #[test]
    fn restart_resumes_at_the_durable_limit_and_never_reuses_a_value() {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
        let used = take(&mut device, 10);
        let limit = runtime.global_aps_counter(&device).unwrap().durable_limit;
        let saved = runtime.store_mut().load().unwrap().unwrap();
        drop(runtime);
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&saved).unwrap();

        let mut rebooted = restored_coordinator(&mut security_store);
        let runtime = initialized(store, &mut rebooted);
        let checkpoint = runtime.global_aps_counter(&rebooted).unwrap();
        assert!(checkpoint.current >= limit && checkpoint.current > used);
        assert_eq!(
            checkpoint.durable_limit,
            checkpoint.current + APS_COUNTER_RESERVATION
        );
    }

    #[test]
    fn version_4_state_migrates_above_every_per_key_reservation() {
        let mut device = coordinator();
        let extended_pan_id = device.aps().nwk().nib().extended_pan_id;
        let state = state_read_from_version_4(
            extended_pan_id,
            PersistentTrustCenterDevice {
                device: TrustCenterDevice {
                    ieee_address: CHILD_A,
                    parent_address: TC,
                    short_address: ShortAddress(0x1234),
                    link_key: [0x5A; 16],
                    key_origin: TrustCenterKeyOrigin::GeneratedUnique,
                    key_attributes: TrustCenterKeyAttributes::Verified,
                    join_timeout_remaining_secs: 0,
                    active: true,
                },
                incoming_frame_counter: 3,
                incoming_frame_counter_valid: true,
                pending_link_key: None,
                network_key_pending: false,
                confirm_key_pending: None,
                removal_pending: false,
                new_network_key_delivered: false,
                is_router: Some(false),
            },
            0x7_0400,
        );
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&state).unwrap();

        // What a restore onto this node goes by, also before a start.
        let mut runtime = TrustCenterRuntime::new(store);
        assert!(runtime.outgoing_aps_bound(&device).unwrap() >= 0x7_0400);
        block_on(runtime.initialize(&mut device)).unwrap();
        let checkpoint = runtime.global_aps_counter(&device).unwrap();
        assert!(checkpoint.current >= 0x7_0400);
        let next = device
            .aps_mut()
            .security_mut()
            .next_frame_counter(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap();
        assert_eq!(next, checkpoint.current);
    }

    /// The APS table journal has a limit for each application key. Firmware
    /// that counted per key used counters below it.
    #[test]
    fn application_keys_of_an_earlier_record_raise_the_counter() {
        use crate::aps_table_store::{ApsTableStore, RamApsTableStore};
        const LIMIT: u32 = 0x9_0000;
        let recorded = |tables: &mut RamApsTableStore| {
            tables.load().unwrap().unwrap().application_keys()[0].outgoing_frame_counter_limit
        };
        let (mut device, mut security_store) = coordinator_with_security_store();
        let security = device.aps_mut().security_mut();
        security
            .add_key(zigbee_aps::security::ApsLinkKeyEntry::new(
                CHILD_B,
                [0x5D; 16],
                ApsKeyType::ApplicationLinkKey,
                0,
                0,
                0,
                false,
            ))
            .unwrap();
        let mut tables = RamApsTableStore::new();
        // Before the first reservation: still a whole range for each key.
        device.save_aps_tables(&mut tables).unwrap();
        assert_eq!(recorded(&mut tables), APS_COUNTER_RESERVATION);
        assert_eq!(device.restore_aps_tables(&mut tables).unwrap(), 1);
        device.aps_mut().security_mut().note_outgoing_limit(LIMIT);
        device.save_aps_tables(&mut tables).unwrap();
        assert_eq!(recorded(&mut tables), LIMIT);

        let mut rebooted = restored_coordinator(&mut security_store);
        assert_eq!(rebooted.restore_aps_tables(&mut tables).unwrap(), 1);
        let runtime = initialized(RamTrustCenterDeviceStore::new(), &mut rebooted);
        let checkpoint = runtime.global_aps_counter(&rebooted).unwrap();
        assert!(checkpoint.current >= LIMIT);
        assert!(!rebooted.aps_tables_dirty());
        rebooted.save_aps_tables(&mut tables).unwrap();
        assert_eq!(recorded(&mut tables), checkpoint.durable_limit);
    }

    /// A build that counts per key leaves the highest limit of the devices it
    /// removed in the security record. Their keys can come back.
    #[test]
    fn the_counter_starts_above_the_devices_removed_by_a_per_key_build() {
        const LIMIT: u32 = 0x9_0000;
        let (mut device, mut security_store) = coordinator_with_security_store();
        let mut record = security_store.load().unwrap().unwrap();
        assert!(record.raise_ended_networks_aps_limit(LIMIT));
        security_store.store(&record).unwrap();
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize_with_security_store(&mut device, &mut security_store)).unwrap();
        assert!(runtime.global_aps_counter(&device).unwrap().current >= LIMIT);
    }

    #[test]
    fn a_failed_reservation_commit_leaves_aps_sends_refused() {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(FailingStore {
            fail_next_store: true,
            ..FailingStore::default()
        });
        assert!(block_on(runtime.initialize(&mut device)).is_err());
        assert_eq!(device.aps().security().global_outgoing_counter(), None);
        assert_eq!(
            device.aps_mut().security_mut().next_global_frame_counter(),
            None
        );
    }

    #[test]
    fn poll_extends_the_reservation_before_it_runs_out() {
        let mut device = coordinator();
        let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
        let first = runtime.global_aps_counter(&device).unwrap();
        take(&mut device, APS_COUNTER_RESERVATION - GLOBAL_APS_LOW_WATER);
        block_on(runtime.poll(&mut device)).unwrap();
        let second = runtime.global_aps_counter(&device).unwrap();
        assert!(second.durable_limit > first.durable_limit);
        assert_eq!(second.commits, first.commits + 1);
        assert_eq!(
            second.durable_limit,
            second.current + APS_COUNTER_RESERVATION
        );
        // A dropped reservation (leave/clear of the key table) is
        // re-installed from the durable limit, never below it.
        device
            .aps_mut()
            .security_mut()
            .clear_global_outgoing_counter();
        block_on(runtime.poll(&mut device)).unwrap();
        let third = runtime.global_aps_counter(&device).unwrap();
        assert!(third.current >= second.durable_limit);
    }

    #[test]
    fn host_floors_only_raise_the_counter() {
        let mut device = coordinator();
        let mut runtime = initialized(RamTrustCenterDeviceStore::new(), &mut device);
        let before = runtime.global_aps_counter(&device).unwrap();
        runtime.raise_global_aps_floor(&mut device, 5).unwrap();
        assert_eq!(runtime.global_aps_counter(&device).unwrap(), before);
        runtime
            .raise_global_aps_floor(&mut device, 0x0100_0000)
            .unwrap();
        let raised = runtime.global_aps_counter(&device).unwrap();
        assert_eq!(raised.current, 0x0100_0000);
        assert_eq!(raised.durable_limit, 0x0100_0000 + APS_COUNTER_RESERVATION);
    }
}

/// `host-passthrough`: join decisions, departure reports and removals
/// are queued for the network co-processor host.
#[test]
#[cfg(feature = "host-passthrough")]
fn trust_center_decisions_are_reported_to_the_host() {
    let mut device = coordinator();
    // The strict policy: no secured rejoin of a device not admitted.
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    let short_a = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    assert_eq!(runtime.take_host_event(), None);

    join(&mut runtime, &mut device, CHILD_A, short_a);
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_A,
            short_address: short_a,
            parent_address: TC,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            admitted: true,
            install_key: false,
        })
    );
    // Its authenticated announcement: it holds the network key.
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Authorized {
            device_address: CHILD_A,
            short_address: short_a,
            result: 0,
            unique_link_key: false,
        })
    );
    assert_eq!(runtime.take_host_event(), None);

    // An unknown device's secured rejoin through CHILD_A is refused.
    let unknown = [0x99; 8];
    let rejoin = ApsmeUpdateDeviceIndication {
        source_address: CHILD_A,
        device_address: unknown,
        device_short_address: ShortAddress(0x4455),
        status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
    };
    block_on(runtime.handle_indication(&mut device, ApsmeSecurityIndication::UpdateDevice(rejoin)))
        .unwrap();
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: unknown,
            short_address: ShortAddress(0x4455),
            parent_address: CHILD_A,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            admitted: false,
            install_key: false,
        })
    );
    complete_pending_submission(&mut runtime, &mut device);
    runtime
        .complete_pending_device_revocation(&mut device, unknown)
        .unwrap();

    // A device that has not completed its admission and rejoins without
    // `allow_rejoins` is removed by the Trust Center.
    let short_b = ShortAddress(0x5566);
    begin_join(&mut runtime, &mut device, CHILD_B, short_b);
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined { admitted: true, .. })
    ));
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: short_b,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_B,
            admitted: false,
            ..
        })
    ));
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Removed {
            device_address: CHILD_B,
            short_address: short_b,
            parent_address: CHILD_A,
        })
    );

    // The coordinator reports its own child's departure.
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: CHILD_A,
            device_short_address: short_a,
            status: ApsUpdateDeviceStatus::DeviceLeft,
        }),
    ))
    .unwrap();
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Left {
            device_address: CHILD_A,
            short_address: short_a,
            parent_address: TC,
        })
    );
    assert_eq!(runtime.take_host_event(), None);
    assert_eq!(runtime.take_host_events_dropped(), 0);
}

#[test]
fn install_keys_are_ram_only_and_need_the_network() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    assert_eq!(
        runtime.set_install_key(&device, CHILD_A, INSTALL_KEY, 60),
        Err(TrustCenterRuntimeError::NotJoined)
    );
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime
        .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
        .unwrap();
    assert_eq!(
        runtime.set_install_key(&device, CHILD_B, [0; 16], 60),
        Err(TrustCenterRuntimeError::Policy(
            TrustCenterError::InvalidInstallKey
        ))
    );
    // Nothing reaches the durable state.
    let stored = runtime.store_mut().load().unwrap().unwrap();
    assert!(stored.device(&CHILD_A).is_none());

    // A re-initialization (a reboot, a restore) starts without entries.
    block_on(runtime.initialize(&mut device)).unwrap();
    assert_eq!(runtime.table().install_keys().count(), 0);

    // So does a Trust Center clear (a wipe), which ends the policy too.
    runtime
        .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
        .unwrap();
    runtime.set_install_codes_only(true);
    runtime.clear(&mut device).unwrap();
    assert_eq!(runtime.table().install_keys().count(), 0);
    assert!(!runtime.install_codes_only());
}

#[test]
fn an_association_with_an_install_key_uses_it_and_it_expires() {
    let mut device = coordinator();
    let short_a = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime
        .set_install_key(&device, CHILD_A, INSTALL_KEY, 30)
        .unwrap();

    begin_join(&mut runtime, &mut device, CHILD_A, short_a);
    #[cfg(feature = "host-passthrough")]
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_A,
            short_address: short_a,
            parent_address: TC,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            admitted: true,
            install_key: true,
        })
    );
    let entry = *runtime.table().device(&CHILD_A).unwrap();
    assert_eq!(entry.link_key, INSTALL_KEY);
    // An entry's key is application-provisioned: once the entry is gone
    // it admits no install-codes-only association.
    assert_eq!(
        entry.key_origin,
        TrustCenterKeyOrigin::ApplicationProvisioned
    );
    // The live APS key the network key goes out under, and the durable
    // record of the committed admission key.
    assert_eq!(live_tc_key(&device, &CHILD_A), Some(INSTALL_KEY));
    let stored = runtime.store_mut().load().unwrap().unwrap();
    assert_eq!(
        stored.device(&CHILD_A).unwrap().device.link_key,
        INSTALL_KEY
    );
    assert!(runtime.table().install_key(&CHILD_A).unwrap().admitted);
    // It used the network key (its announcement): delivered.
    assert!(device.aps_mut().nwk_mut().authorize_child(short_a));
    runtime
        .handle_device_announce(&device, CHILD_A, short_a, 0x8C)
        .unwrap();
    assert!(!runtime.table().network_key_delivery_pending(&CHILD_A));

    // The entry expires on the Trust Center's clock; the device stays.
    lenient(&mut device);
    run_seconds(&mut runtime, &mut device, 29);
    assert!(runtime.table().install_key(&CHILD_A).is_some());
    run_seconds(&mut runtime, &mut device, 1);
    assert!(runtime.table().install_key(&CHILD_A).is_none());
    assert_eq!(
        runtime.table().device(&CHILD_A).unwrap().link_key,
        INSTALL_KEY
    );
    assert_eq!(live_tc_key(&device, &CHILD_A), Some(INSTALL_KEY));
}

#[test]
fn the_install_codes_only_window_admits_only_install_code_joins() {
    let mut device = coordinator();
    lenient(&mut device);
    let legacy = [0x24; 8];
    let short_legacy = add_child(&mut device, legacy);
    let short_a = add_child(&mut device, CHILD_A);
    let short_b = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    // A legacy device admitted on the global key before the window.
    join(&mut runtime, &mut device, legacy, short_legacy);
    #[cfg(feature = "host-passthrough")]
    while runtime.take_host_event().is_some() {}

    runtime.set_install_codes_only(true);
    runtime
        .set_install_key(&device, CHILD_A, INSTALL_KEY, 60)
        .unwrap();
    begin_join(&mut runtime, &mut device, CHILD_B, short_b);
    assert!(runtime.table().device(&CHILD_B).is_none());
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_B,
            admitted: false,
            install_key: false,
            ..
        })
    ));
    begin_join(&mut runtime, &mut device, CHILD_A, short_a);
    assert_eq!(
        runtime.table().device(&CHILD_A).unwrap().link_key,
        INSTALL_KEY
    );
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            device_address: CHILD_A,
            admitted: true,
            install_key: true,
            ..
        })
    ));

    // Rejoins are decided as before: the legacy device keeps its place.
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: legacy,
            device_short_address: short_legacy,
            status: ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        }),
    ))
    .unwrap();
    assert_eq!(
        runtime.table().device(&legacy).unwrap().key_origin,
        TrustCenterKeyOrigin::DefaultGlobal
    );
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined {
            admitted: true,
            install_key: false,
            ..
        })
    ));

    // The policy ends when joining closes; the next window is open to
    // any device.
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(runtime.install_codes_only());
    device.aps_mut().nwk_mut().nib_mut().permit_joining = false;
    block_on(runtime.poll(&mut device)).unwrap();
    assert!(!runtime.install_codes_only());
    device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
    begin_join(&mut runtime, &mut device, CHILD_B, short_b);
    assert_eq!(
        runtime.table().device(&CHILD_B).unwrap().link_key,
        DEFAULT_TC_LINK_KEY
    );
}

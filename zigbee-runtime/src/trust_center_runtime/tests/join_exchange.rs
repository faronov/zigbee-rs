//! The Trust Center link-key exchange, Confirm Key, removals and
//! application keys.

use super::*;
use zigbee_bdb::attributes::TrustCenterLinkKeyRequestPolicy;

/// The field failure (a SONOFF SNZB-01 on Z-Stack HA 1.2 behind a Tuya
/// router): a legacy device never requests a key. With
/// `bdbTrustCenterRequireKeyExchange` FALSE it stays admitted on the
/// global key past `bdbTrustCenterNodeJoinTimeout`, no Remove-Device
/// goes to its parent, and it survives a coordinator reboot.
#[test]
fn a_legacy_device_behind_a_router_stays_admitted_without_a_key_exchange() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    lenient(&mut device);
    let parent = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent);
    let child = join_through_router(&mut runtime, &mut device);
    #[cfg(feature = "host-passthrough")]
    while runtime.take_host_event().is_some() {}

    run_seconds(&mut runtime, &mut device, 40);
    assert!(
        device.mac().tx_history().is_empty(),
        "no Remove-Device to the parent"
    );
    #[cfg(feature = "host-passthrough")]
    assert_eq!(runtime.take_host_event(), None, "not removed");
    assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_B, (CHILD_A, child));

    // A coordinator reboot restores it as it was.
    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store
        .store(&runtime.store_mut().load().unwrap().unwrap())
        .unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    lenient(&mut rebooted);
    restore_child_at(&mut rebooted, CHILD_A, parent);
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store)).unwrap();
    run_seconds(&mut runtime, &mut rebooted, 40);
    assert!(rebooted.mac().tx_history().is_empty());
    assert_admitted_on_the_global_key(&mut runtime, &rebooted, CHILD_B, (CHILD_A, child));

    // Having missed a network-key switch it Trust-Center-rejoins: it is
    // admitted again and gets the network key (under the global key).
    block_on(runtime.handle_indication(
        &mut rebooted,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: child,
            status: ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
        }),
    ))
    .unwrap();
    assert_eq!(rebooted.mac().tx_history().len(), 1, "the tunnelled key");
    runtime
        .handle_device_announce(&rebooted, CHILD_B, child, 0x80)
        .unwrap();
    rebooted.mac_mut().clear_tx_history();
    run_seconds(&mut runtime, &mut rebooted, 20);
    assert!(rebooted.mac().tx_history().is_empty());
    assert_admitted_on_the_global_key(&mut runtime, &rebooted, CHILD_B, (CHILD_A, child));
}

/// The field capture: the host's first unicast to a device that just
/// joined behind a router went out as a Route Request, which the parent
/// may not answer while its child is unauthenticated (R22 §4.6.3.2.1).
/// The parent's Update-Device now routes the device through that parent
/// (where the network key was tunnelled), with its identity recorded;
/// the parent's "device left" drops the route.
#[test]
fn a_device_behind_a_router_is_routed_through_the_reporting_parent() {
    let (mut device, _) = coordinator_with_security_store();
    lenient(&mut device);
    let parent = device
        .aps_mut()
        .nwk_mut()
        .handle_child_association(
            CHILD_A,
            CapabilityInfo {
                device_type_ffd: true,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent);
    let next_hop =
        |device: &ZigbeeDevice<MockMac>, short| device.aps().nwk().routing_table().next_hop(short);

    let child = join_through_router(&mut runtime, &mut device);
    assert_eq!(next_hop(&device, child), Some(parent));
    assert_eq!(device.aps().nwk().find_ieee_by_short(child), Some(CHILD_B));

    let report = |status| {
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: child,
            status,
        })
    };
    block_on(runtime.handle_indication(&mut device, report(ApsUpdateDeviceStatus::DeviceLeft)))
        .unwrap();
    assert_eq!(next_hop(&device, child), None, "gone: no route");

    // Its secured rejoin through the same parent routes it again.
    block_on(runtime.handle_indication(
        &mut device,
        report(ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin),
    ))
    .unwrap();
    assert_eq!(next_hop(&device, child), Some(parent));

    // A late report that the previous owner of the address left.
    let late = ApsmeUpdateDeviceIndication {
        source_address: CHILD_A,
        device_address: [0x99; 8],
        device_short_address: child,
        status: ApsUpdateDeviceStatus::DeviceLeft,
    };
    block_on(runtime.handle_indication(&mut device, ApsmeSecurityIndication::UpdateDevice(late)))
        .unwrap();
    assert_eq!(next_hop(&device, child), Some(parent));
}

/// A sleepy child of the coordinator rejoins through a router. The secured
/// rejoin proves the network key, so the coordinator gives the child up and
/// routes it through the router; a Trust Center rejoin or an association
/// proves nothing yet, and a report about a child just heard may be late.
#[test]
fn a_child_that_rejoined_through_a_router_is_routed_through_it() {
    for (status, silent, moved) in [
        (ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin, 10, true),
        (ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin, 9, false),
        (
            ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
            60,
            false,
        ),
    ] {
        let (mut device, _) = coordinator_with_security_store();
        lenient(&mut device);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        let mut short = [ShortAddress(0); 2];
        for (index, (ieee, router)) in [(CHILD_A, true), (CHILD_B, false)].iter().enumerate() {
            let capability = CapabilityInfo {
                device_type_ffd: *router,
                mains_powered: *router,
                rx_on_when_idle: *router,
                security_capable: true,
                allocate_address: true,
            };
            let nwk = device.aps_mut().nwk_mut();
            short[index] = nwk
                .handle_child_association(*ieee, capability.to_byte())
                .unwrap();
            join(&mut runtime, &mut device, *ieee, short[index]);
        }
        let [parent, child] = short;
        let nwk = device.aps_mut().nwk_mut();
        nwk.tick_router_maintenance(silent);
        block_on(runtime.handle_indication(
            &mut device,
            ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
                source_address: CHILD_A,
                device_address: CHILD_B,
                device_short_address: child,
                status,
            }),
        ))
        .unwrap();
        let nwk = device.aps().nwk();
        assert_eq!(nwk.known_child_by_ieee(&CHILD_B).is_none(), moved);
        assert_eq!(
            nwk.routing_table().next_hop(child),
            moved.then_some(parent),
            "{status:?} after {silent} s"
        );
    }
}

/// The BDB default (`bdbTrustCenterRequireKeyExchange` TRUE) is
/// unchanged: the same device is removed through its parent.
#[test]
fn the_bdb_default_still_removes_a_device_that_skips_the_exchange() {
    let (mut device, _) = coordinator_with_security_store();
    assert!(device.bdb().attributes().trust_center_require_key_exchange);
    let parent = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent);
    // The parent completes its own exchange.
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let key = runtime
        .live_state()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap()
        .key;
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&key),
        }),
    ))
    .unwrap();
    block_on(runtime.poll(&mut device)).unwrap();
    complete_pending_submission(&mut runtime, &mut device);
    join_through_router(&mut runtime, &mut device);
    #[cfg(feature = "host-passthrough")]
    while runtime.take_host_event().is_some() {}

    run_seconds(&mut runtime, &mut device, 20);
    assert_eq!(device.mac().tx_history().len(), 1, "Remove-Device");
    assert!(runtime.table().device(&CHILD_B).is_none());
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Removed {
            device_address: CHILD_B,
            parent_address: CHILD_A,
            ..
        })
    ));
}

/// Without a required exchange an R21 device still gets and verifies a
/// unique key, exactly as before.
#[test]
fn an_r21_device_still_completes_the_exchange_when_it_is_optional() {
    let mut device = coordinator();
    lenient(&mut device);
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    #[cfg(feature = "host-passthrough")]
    assert!(matches!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Joined { admitted: true, .. })
    ));
    // Its announcement proves it holds the network key.
    #[cfg(feature = "host-passthrough")]
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Authorized {
            device_address: CHILD_A,
            short_address: short,
            result: 0,
            unique_link_key: false,
        })
    );
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let pending = runtime
        .live_state()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    assert!(pending.transported);
    assert_ne!(pending.key, DEFAULT_TC_LINK_KEY);
    // The exchange has its deadline.
    assert_eq!(
        runtime
            .table()
            .device(&CHILD_A)
            .unwrap()
            .join_timeout_remaining_secs,
        15
    );
    run_seconds(&mut runtime, &mut device, 5);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&pending.key),
        }),
    ))
    .unwrap();
    block_on(runtime.poll(&mut device)).unwrap();
    complete_pending_submission(&mut runtime, &mut device);
    let entry = *runtime.table().device(&CHILD_A).unwrap();
    assert_eq!(
        (
            entry.link_key,
            entry.key_origin,
            entry.key_attributes,
            entry.join_timeout_remaining_secs
        ),
        (
            pending.key,
            TrustCenterKeyOrigin::GeneratedUnique,
            TrustCenterKeyAttributes::Verified,
            0
        )
    );
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .key,
        pending.key
    );
    #[cfg(feature = "host-passthrough")]
    assert_eq!(
        runtime.take_host_event(),
        Some(TrustCenterHostEvent::Authorized {
            device_address: CHILD_A,
            short_address: short,
            result: 1,
            unique_link_key: true,
        })
    );
    run_seconds(&mut runtime, &mut device, 30);
    assert_eq!(runtime.table().device(&CHILD_A), Some(&entry));
}

/// A device that starts the exchange (Request-Key, the key goes out)
/// and never verifies it keeps the key it was admitted with: the
/// replacement is dropped (in the journal too), the device is not
/// removed, and a later exchange starts afresh.
#[test]
fn an_abandoned_exchange_keeps_the_device_on_its_admission_key() {
    let mut device = coordinator();
    lenient(&mut device);
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    let request_key = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
        source_address: CHILD_A,
        key_type: ApsRequestKeyType::TrustCenterLink,
        partner_address: None,
    });
    block_on(runtime.handle_indication(&mut device, request_key)).unwrap();
    let abandoned = runtime
        .store_mut()
        .load()
        .unwrap()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    assert!(abandoned.transported);
    assert!(runtime.table().has_pending_link_key_for(&CHILD_A));
    #[cfg(feature = "host-passthrough")]
    while runtime.take_host_event().is_some() {}
    device.mac_mut().clear_tx_history();

    run_seconds(&mut runtime, &mut device, 30);
    assert!(device.mac().tx_history().is_empty(), "no Remove-Device");
    #[cfg(feature = "host-passthrough")]
    assert_eq!(runtime.take_host_event(), None, "not removed");
    assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_A, (TC, short));
    // Its Verify-Key for the abandoned key proves nothing now.
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&abandoned.key),
        }),
    ))
    .unwrap();
    assert_admitted_on_the_global_key(&mut runtime, &device, CHILD_A, (TC, short));

    // A later Request-Key gets a fresh key, not the abandoned one.
    block_on(runtime.handle_indication(&mut device, request_key)).unwrap();
    let fresh = runtime
        .live_state()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    assert!(fresh.transported);
    assert_ne!(fresh.key, abandoned.key);
}

/// A durable removal whose parent was revoked first (power lost between
/// the two, or the parent's revocation completing while the
/// Remove-Device could not be sent) is completed locally. It used to
/// fail the Trust Center's start and every later poll.
#[test]
fn a_removal_whose_parent_is_gone_completes_locally() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    lenient(&mut device);
    let parent = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent);
    join_through_router(&mut runtime, &mut device);
    let mut snapshot = runtime.store_mut().load().unwrap().unwrap();
    snapshot.device_mut(&CHILD_B).unwrap().removal_pending = true;
    assert!(snapshot.remove(&CHILD_A));
    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store.store(&snapshot).unwrap();

    let mut rebooted = restored_coordinator(&mut security_store);
    lenient(&mut rebooted);
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize_with_security_store(&mut rebooted, &mut security_store)).unwrap();
    assert_eq!(runtime.pending_device_replay_tombstone(), Some(CHILD_B));
    runtime
        .complete_pending_device_revocation(&mut rebooted, CHILD_B)
        .unwrap();
    assert!(runtime.table().device(&CHILD_B).is_none());
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_B)
            .is_none()
    );
    assert!(rebooted.mac().tx_history().is_empty());
    run_seconds(&mut runtime, &mut rebooted, 5);
}

#[test]
fn unique_tclk_keeps_the_old_key_until_verify_and_survives_a_runtime_restart() {
    let mut device = coordinator();
    let child_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_short);
    device.mac_mut().clear_tx_history();

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let pending = runtime
        .store_mut()
        .load()
        .unwrap()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    assert!(pending.transported);
    assert_ne!(pending.key, DEFAULT_TC_LINK_KEY);
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .key,
        DEFAULT_TC_LINK_KEY,
        "the old key remains usable until Verify-Key succeeds"
    );

    let persisted = runtime.store_mut().load().unwrap().unwrap();
    let mut reboot_store = RamTrustCenterDeviceStore::new();
    reboot_store.store(&persisted).unwrap();
    device.aps_mut().security_mut().clear_keys();
    device.mac_mut().clear_tx_history();
    let mut runtime = TrustCenterRuntime::new(reboot_store);
    block_on(runtime.initialize(&mut device)).unwrap();
    assert!(device.mac().tx_history().is_empty());
    assert_eq!(
        runtime.table().device(&CHILD_A).unwrap().link_key,
        DEFAULT_TC_LINK_KEY
    );
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .key,
        DEFAULT_TC_LINK_KEY
    );

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let resent = runtime
        .store_mut()
        .load()
        .unwrap()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    assert_eq!(resent.key, pending.key);
    assert!(resent.transported);
    device.mac_mut().clear_tx_history();

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&pending.key),
        }),
    ))
    .unwrap();
    assert_eq!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending,
        Some(0)
    );
    block_on(runtime.poll(&mut device)).unwrap();
    let committed = runtime.store_mut().load().unwrap().unwrap();
    let committed = committed.device(&CHILD_A).unwrap();
    assert!(committed.pending_link_key.is_none());
    assert_eq!(committed.confirm_key_pending, Some(0));
    assert_eq!(committed.device.link_key, pending.key);
    assert_eq!(
        committed.device.key_origin,
        TrustCenterKeyOrigin::GeneratedUnique
    );
    assert_eq!(
        committed.device.key_attributes,
        TrustCenterKeyAttributes::Verified
    );
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .key,
        pending.key
    );
    complete_pending_submission(&mut runtime, &mut device);
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending
            .is_none()
    );

    device.mac_mut().clear_tx_history();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&pending.key),
        }),
    ))
    .unwrap();
    block_on(runtime.poll(&mut device)).unwrap();
    assert_eq!(
        device.mac().tx_history().len(),
        1,
        "a repeated Verify-Key restages and resends Confirm-Key"
    );
    assert_eq!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending,
        Some(0)
    );
    complete_pending_submission(&mut runtime, &mut device);
    let repeated = runtime.store_mut().load().unwrap().unwrap();
    let repeated = repeated.device(&CHILD_A).unwrap();
    assert!(repeated.pending_link_key.is_none());
    assert!(repeated.confirm_key_pending.is_none());
}

#[test]
// Asserts a per-key reservation commit before Confirm-Key; with
// `global-aps-counter` the global reservation covers it.
#[cfg(not(feature = "global-aps-counter"))]
fn confirm_key_send_intent_survives_reboot_and_completes_without_aps_ack() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let child_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_short);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let key = runtime
        .live_state()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap()
        .key;
    device.mac_mut().clear_tx_history();

    let verification = ApsmeVerifyKeyIndication {
        source_address: CHILD_A,
        key_type: 0x04,
        hash: derive_verify_key_hash(&key),
    };
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        block_on(runtime.handle_verify_key(&mut device, verification)),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert_eq!(
        runtime.table().device(&CHILD_A).unwrap().link_key,
        DEFAULT_TC_LINK_KEY
    );
    let unchanged = runtime.live_state().unwrap().device(&CHILD_A).unwrap();
    assert_eq!(unchanged.device.link_key, DEFAULT_TC_LINK_KEY);
    assert!(unchanged.pending_link_key.is_some());
    assert!(unchanged.confirm_key_pending.is_none());
    assert!(device.mac().tx_history().is_empty());
    assert_eq!(
        runtime.store_mut().load().unwrap().as_ref(),
        runtime.live_state()
    );

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(verification),
    ))
    .unwrap();
    assert_eq!(
        runtime
            .live_state()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending,
        Some(0)
    );
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        block_on(runtime.resume_confirm_key(&mut device, CHILD_A)),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert!(runtime.pending_delivery.is_some());
    assert_eq!(
        device.mac().tx_history().len(),
        1,
        "Confirm-Key submission precedes the failed counter checkpoint: {:?}, pending {:?}",
        runtime.last_transport_error(),
        runtime.pending_delivery
    );
    let live = device
        .aps_mut()
        .security_mut()
        .find_key_mut(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    live.incoming_frame_counter = 23;
    live.incoming_frame_counter_valid = true;
    runtime.store_mut().fail_next_store = true;
    assert_eq!(
        block_on(runtime.resume_confirm_key(&mut device, CHILD_A)),
        Err(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        ))
    );
    assert!(runtime.pending_delivery.is_some());
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .incoming_frame_counter,
        23,
        "bookkeeping retries must not repeat Confirm-Key's incoming-counter reset"
    );
    assert_eq!(
        device.mac().tx_history().len(),
        1,
        "failed send bookkeeping must not resend"
    );
    assert_security_commands_do_not_request_ack(&device);
    let durable = runtime.store_mut().load().unwrap().unwrap();
    assert_eq!(
        durable.device(&CHILD_A).unwrap().confirm_key_pending,
        Some(0)
    );

    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&durable).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    restore_child_at(&mut rebooted, CHILD_A, child_short);
    rebooted.mac_mut().clear_tx_history();
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    block_on(runtime.poll(&mut rebooted)).unwrap();
    assert_eq!(
        rebooted.mac().tx_history().len(),
        1,
        "restart resends the durable Confirm-Key obligation: {:?}",
        runtime.last_transport_error()
    );
    assert_eq!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending,
        Some(0)
    );

    complete_pending_submission(&mut runtime, &mut rebooted);
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_A)
            .unwrap()
            .confirm_key_pending
            .is_none()
    );
}

#[test]
fn remote_remove_device_revokes_after_local_submission_and_replay_tombstone() {
    let (mut device, mut security_store) = coordinator_with_security_store();
    let parent_short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, parent_short);
    let child_short = ShortAddress(0x3344);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: child_short,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        }),
    ))
    .unwrap();
    device.mac_mut().clear_tx_history();

    runtime
        .stage_removal(&mut device, CHILD_B, CHILD_A, child_short)
        .unwrap();
    block_on(runtime.resume_removal(&mut device, CHILD_B)).unwrap();
    assert_eq!(device.mac().tx_history().len(), 1);
    let durable = runtime.store_mut().load().unwrap().unwrap();
    assert!(durable.device(&CHILD_B).unwrap().removal_pending);

    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    trust_center_store.store(&durable).unwrap();
    let mut rebooted = restored_coordinator(&mut security_store);
    restore_child_at(&mut rebooted, CHILD_A, parent_short);
    rebooted.mac_mut().clear_tx_history();
    let mut runtime = TrustCenterRuntime::new(trust_center_store);
    block_on(runtime.initialize(&mut rebooted)).unwrap();
    assert_eq!(
        rebooted.mac().tx_history().len(),
        1,
        "restart resends the uncommitted Remove-Device send intent: {:?}",
        runtime.last_transport_error()
    );
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD_B)
            .unwrap()
            .removal_pending
    );

    complete_pending_submission(&mut runtime, &mut rebooted);
    let address = runtime.pending_device_replay_tombstone().unwrap();
    security_store
        .tombstone_replay_counters(crate::security_store::ReplayCounterTombstone::Device(
            address,
        ))
        .unwrap();
    runtime
        .complete_pending_device_revocation(&mut rebooted, address)
        .unwrap();
    let completed = runtime.store_mut().load().unwrap().unwrap();
    assert!(completed.device(&CHILD_B).is_none());
    assert!(completed.device(&CHILD_A).is_some());
}

#[test]
fn application_key_broker_delivers_one_key_without_installing_it_at_the_tc() {
    let mut device = coordinator();
    let child_a_short = add_child(&mut device, CHILD_A);
    let child_b_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_a_short);
    join(&mut runtime, &mut device, CHILD_B, child_b_short);
    device.mac_mut().clear_tx_history();

    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::ApplicationLink,
            partner_address: Some(CHILD_B),
        }),
    ))
    .unwrap();

    assert!(runtime.has_pending_transactions());
    assert_eq!(device.mac().tx_history().len(), 1);
    complete_pending_submission(&mut runtime, &mut device);
    assert_eq!(device.mac().tx_history().len(), 2);
    complete_pending_submission(&mut runtime, &mut device);
    assert!(!runtime.has_pending_transactions());
    assert!(
        device
            .aps()
            .security()
            .find_key(&CHILD_A, ApsKeyType::ApplicationLinkKey)
            .is_none()
    );
    assert!(
        device
            .aps()
            .security()
            .find_key(&CHILD_B, ApsKeyType::ApplicationLinkKey)
            .is_none()
    );
}

#[test]
fn application_key_submission_failure_preserves_the_generation_and_progress() {
    let mut device = coordinator();
    let child_a_short = add_child(&mut device, CHILD_A);
    let child_b_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(FailingStore::default());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_a_short);
    join(&mut runtime, &mut device, CHILD_B, child_b_short);
    device.mac_mut().clear_tx_history();
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::ApplicationLink,
            partner_address: Some(CHILD_B),
        }),
    ))
    .unwrap();
    let generation = runtime
        .live_state()
        .unwrap()
        .pending_application_key()
        .unwrap()
        .key;

    for submitted in 1..=2 {
        assert_eq!(device.mac().tx_history().len(), submitted);
        runtime.store_mut().fail_next_store = true;
        assert_eq!(
            block_on(runtime.resume_application_link_key(&mut device)),
            Err(TrustCenterRuntimeError::Store(
                TrustCenterStoreError::Hardware
            ))
        );
        assert_eq!(device.mac().tx_history().len(), submitted);
        let durable = runtime.store_mut().load().unwrap().unwrap();
        assert_eq!(runtime.live_state(), Some(&durable));
        assert_eq!(durable.pending_application_key().unwrap().key, generation);
        assert!(runtime.pending_delivery.is_some());
        block_on(runtime.resume_application_link_key(&mut device)).unwrap();
    }
    assert!(
        runtime
            .live_state()
            .unwrap()
            .pending_application_key()
            .is_none()
    );
    assert_eq!(device.mac().tx_history().len(), 2);
    assert_security_commands_do_not_request_ack(&device);
}

#[test]
fn application_key_allowlist_is_directional_and_durable() {
    let mut device = coordinator();
    let child_a_short = add_child(&mut device, CHILD_A);
    let child_b_short = add_child(&mut device, CHILD_B);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, child_a_short);
    join(&mut runtime, &mut device, CHILD_B, child_b_short);
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_application_key_request_policy =
        zigbee_bdb::attributes::ApplicationLinkKeyRequestPolicy::AllowListOnly;
    device.mac_mut().clear_tx_history();

    let request = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
        source_address: CHILD_A,
        key_type: ApsRequestKeyType::ApplicationLink,
        partner_address: Some(CHILD_B),
    });
    block_on(runtime.handle_indication(&mut device, request)).unwrap();
    assert!(device.mac().tx_history().is_empty());

    runtime
        .allow_application_key_request(&device, CHILD_A, CHILD_B)
        .unwrap();
    block_on(runtime.handle_indication(&mut device, request)).unwrap();
    assert_eq!(device.mac().tx_history().len(), 1);
    complete_pending_submission(&mut runtime, &mut device);
    assert_eq!(device.mac().tx_history().len(), 2);
    complete_pending_submission(&mut runtime, &mut device);
    assert!(
        runtime
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .application_key_request_allowed(&CHILD_A, &CHILD_B)
    );

    device.mac_mut().clear_tx_history();
    let reverse = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
        source_address: CHILD_B,
        key_type: ApsRequestKeyType::ApplicationLink,
        partner_address: Some(CHILD_A),
    });
    block_on(runtime.handle_indication(&mut device, reverse)).unwrap();
    assert!(device.mac().tx_history().is_empty());
}

/// A Verify-Key after its exchange's deadline meets the expired exchange,
/// also when the Trust Center was not polled in between (an idle
/// coordinator polls it seldom): the deadlines that expired are aged
/// before the request is handled, and the abandoned key is never
/// committed.
#[test]
fn a_verify_key_after_the_deadline_does_not_commit_without_a_poll_between() {
    let mut device = coordinator();
    lenient(&mut device);
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let pending = runtime
        .live_state()
        .unwrap()
        .device(&CHILD_A)
        .unwrap()
        .pending_link_key
        .unwrap();
    // The 15 s deadline passes with no poll.
    block_on(device.mac_mut().delay_micros(16_000_000));
    let _ = block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::VerifyKey(ApsmeVerifyKeyIndication {
            source_address: CHILD_A,
            key_type: 0x04,
            hash: derive_verify_key_hash(&pending.key),
        }),
    ));
    let entry = *runtime.table().device(&CHILD_A).unwrap();
    assert_ne!(entry.link_key, pending.key, "the expired key was committed");
    assert_ne!(entry.key_attributes, TrustCenterKeyAttributes::Verified);
    assert!(!runtime.table().has_pending_link_key_for(&CHILD_A));
}

fn verify_key(address: IeeeAddress, key: &[u8; 16]) -> ApsmeVerifyKeyIndication {
    ApsmeVerifyKeyIndication {
        source_address: address,
        key_type: 0x04,
        hash: derive_verify_key_hash(key),
    }
}

/// Every device of a full table has to prove a key of its own, over a restart.
/// The table and the records hold the devices in different orders: a key is
/// found by the device's address, never by its place.
#[test]
fn each_device_proves_the_key_in_its_own_record() {
    fn address(n: usize) -> IeeeAddress {
        [0xD0, n as u8, 1, 0, 0, 0, 0, 1]
    }
    fn key(n: usize) -> [u8; 16] {
        let mut key = [0x6B; 16];
        key[3] = n as u8;
        key
    }
    const COUNT: usize = zigbee_bdb::trust_center::MAX_TRUST_CENTER_DEVICES;
    let mut device = coordinator();
    let network = device.aps().nwk().nib().extended_pan_id;
    let mut state = PersistentTrustCenterState::new(network);
    for n in 0..COUNT {
        let entry = zigbee_bdb::trust_center::TrustCenterDevice {
            ieee_address: address(n),
            parent_address: TC,
            short_address: ShortAddress(0x1000 + n as u16),
            link_key: DEFAULT_TC_LINK_KEY,
            key_origin: TrustCenterKeyOrigin::DefaultGlobal,
            key_attributes: TrustCenterKeyAttributes::Provisional,
            join_timeout_remaining_secs: 10,
            active: true,
        };
        state
            .upsert(PersistentTrustCenterDevice {
                device: entry,
                #[cfg(not(feature = "global-aps-counter"))]
                outgoing_frame_counter: 0,
                #[cfg(not(feature = "global-aps-counter"))]
                outgoing_frame_counter_limit: APS_COUNTER_RESERVATION,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
                network_key_pending: false,
                confirm_key_pending: None,
                removal_pending: false,
                new_network_key_delivered: false,
                is_router: Some(false),
                pending_link_key: Some(PendingTrustCenterLinkKey {
                    key: key(n),
                    #[cfg(not(feature = "global-aps-counter"))]
                    outgoing_frame_counter: APS_COUNTER_RESERVATION,
                    #[cfg(not(feature = "global-aps-counter"))]
                    outgoing_frame_counter_limit: 2 * APS_COUNTER_RESERVATION,
                    transported: true,
                }),
            })
            .unwrap();
    }
    let mut store = RamTrustCenterDeviceStore::new();
    store.store(&state).unwrap();
    let mut runtime = TrustCenterRuntime::new(store);
    block_on(runtime.initialize(&mut device)).unwrap();
    runtime.revoke(&mut device, &address(3)).unwrap();
    assert_awaited_keys_are_recorded(&runtime);
    let in_table = runtime.table().devices().map(|entry| entry.ieee_address);
    let recorded = runtime.live_state().unwrap().devices().iter();
    assert!(
        in_table.ne(recorded.map(|stored| stored.device.ieee_address)),
        "the test needs different orders"
    );

    for n in (0..COUNT).rev().filter(|n| *n != 3) {
        // The key of another device proves nothing.
        let other = verify_key(address(n), &key((n + 1) % COUNT));
        block_on(runtime.handle_verify_key(&mut device, other)).unwrap();
        let entry = *runtime.table().device(&address(n)).unwrap();
        assert_eq!(entry.link_key, DEFAULT_TC_LINK_KEY, "device {n}");
        assert!(runtime.table().has_pending_link_key_for(&address(n)));

        let own = verify_key(address(n), &key(n));
        block_on(runtime.handle_verify_key(&mut device, own)).unwrap();
        let entry = *runtime.table().device(&address(n)).unwrap();
        assert_eq!(entry.link_key, key(n), "device {n}");
        assert_eq!(entry.key_attributes, TrustCenterKeyAttributes::Verified);
        assert!(!runtime.table().has_pending_link_key_for(&address(n)));
        let stored = runtime.live_state().unwrap().device(&address(n)).unwrap();
        assert_eq!(stored.device.link_key, key(n));
        assert_eq!(stored.pending_link_key, None);
        assert_eq!(stored.confirm_key_pending, Some(0));
        assert_eq!(live_tc_key(&device, &address(n)), Some(key(n)));
        assert_awaited_keys_are_recorded(&runtime);
    }
}

/// A removal ends the exchange in the device's record. A Verify-Key that
/// arrives before the device is gone changes nothing.
#[test]
fn a_verify_key_during_a_removal_is_refused() {
    let mut device = coordinator();
    let short = add_child(&mut device, CHILD_A);
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    block_on(runtime.initialize(&mut device)).unwrap();
    join(&mut runtime, &mut device, CHILD_A, short);
    block_on(runtime.handle_indication(
        &mut device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
    let record = |runtime: &TrustCenterRuntime<RamTrustCenterDeviceStore>| {
        *runtime.live_state().unwrap().device(&CHILD_A).unwrap()
    };
    let sent = record(&runtime).pending_link_key.unwrap().key;
    runtime
        .stage_removal(&mut device, CHILD_A, TC, short)
        .unwrap();
    let before = (*runtime.table().device(&CHILD_A).unwrap(), record(&runtime));

    block_on(runtime.handle_verify_key(&mut device, verify_key(CHILD_A, &sent))).unwrap();
    assert_eq!(
        (*runtime.table().device(&CHILD_A).unwrap(), record(&runtime)),
        before
    );
}

fn request_key<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
) {
    block_on(runtime.handle_indication(
        device,
        ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
            source_address: CHILD_A,
            key_type: ApsRequestKeyType::TrustCenterLink,
            partner_address: None,
        }),
    ))
    .unwrap();
}

fn prove<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    key: &[u8; 16],
) {
    let proof = verify_key(CHILD_A, key);
    block_on(runtime.handle_indication(device, ApsmeSecurityIndication::VerifyKey(proof))).unwrap();
}

fn record<S: TrustCenterDeviceStore>(
    runtime: &TrustCenterRuntime<S>,
) -> PersistentTrustCenterDevice {
    *runtime.live_state().unwrap().device(&CHILD_A).unwrap()
}

/// `CHILD_A` has its replacement key, asks for it once more, and that
/// transmission fails: it is still to be sent again. Returns the key.
fn owe_a_resend<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
) -> [u8; 16] {
    let short = add_child(device, CHILD_A);
    block_on(runtime.initialize(device)).unwrap();
    join(runtime, device, CHILD_A, short);
    request_key(runtime, device);
    let first = record(runtime).pending_link_key.unwrap();
    assert!(first.transported);
    device.mac_mut().set_tx_failures(1);
    request_key(runtime, device);
    let again = record(runtime).pending_link_key.unwrap();
    assert_eq!((again.key, again.transported), (first.key, false));
    device.mac_mut().set_tx_failures(0);
    device.mac_mut().clear_tx_history();
    first.key
}

fn assert_exchange_completed<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    key: [u8; 16],
) {
    let stored = record(runtime);
    assert_eq!(stored.device.link_key, key);
    assert_eq!(
        stored.device.key_attributes,
        TrustCenterKeyAttributes::Verified
    );
    assert_eq!(stored.pending_link_key, None);
    assert_eq!(stored.confirm_key_pending, Some(0));
    assert_eq!(*runtime.table().device(&CHILD_A).unwrap(), stored.device);
    assert_eq!(live_tc_key(device, &CHILD_A), Some(key));
    device.mac_mut().clear_tx_history();
    block_on(runtime.poll(device)).unwrap();
    assert_eq!(device.mac().tx_history().len(), 1, "Confirm-Key");
    complete_pending_submission(runtime, device);
    assert_eq!(record(runtime).confirm_key_pending, None);
}

/// A proof shows that the device has the key, whatever became of the resend:
/// it counts, and nothing is sent again. A wrong one is answered as such and
/// changes neither the key nor what is owed.
#[test]
fn a_proof_before_the_resend_counts_and_ends_it() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    let key = owe_a_resend(&mut runtime, &mut device);
    let before = record(&runtime);
    prove(&mut runtime, &mut device, &[0x77; 16]);
    let refused = PersistentTrustCenterDevice {
        confirm_key_pending: Some(0xAD),
        ..before
    };
    assert_eq!(record(&runtime), refused);
    assert!(runtime.table().has_pending_link_key_for(&CHILD_A));
    prove(&mut runtime, &mut device, &key);
    assert_exchange_completed(&mut runtime, &mut device, key);
    device.mac_mut().clear_tx_history();
    run_seconds(&mut runtime, &mut device, 20);
    assert!(device.mac().tx_history().is_empty());
}

/// Power is lost after the key was sent and before the record says so. The
/// device has the key: its proof counts at the restarted Trust Center, whether
/// the key could be sent again by then or not.
#[test]
fn a_proof_counts_after_a_power_loss_between_the_send_and_its_record() {
    for resent in [false, true] {
        let (mut device, mut security_store) = coordinator_with_security_store();
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        request_key(&mut runtime, &mut device);
        // The journal as it was before the last write.
        let mut saved = runtime.store_mut().load().unwrap().unwrap();
        let sent = saved.device_mut(&CHILD_A).unwrap();
        let sent = sent.pending_link_key.as_mut().unwrap();
        assert!(core::mem::take(&mut sent.transported));
        let key = sent.key;
        let mut store = RamTrustCenterDeviceStore::new();
        store.store(&saved).unwrap();

        let mut device = restored_coordinator(&mut security_store);
        restore_child_at(&mut device, CHILD_A, short);
        let mut runtime = TrustCenterRuntime::new(store);
        device.mac_mut().set_tx_failures(u32::from(!resent));
        block_on(runtime.initialize(&mut device)).unwrap();
        device.mac_mut().set_tx_failures(0);
        let pending = record(&runtime).pending_link_key.unwrap();
        assert_eq!((pending.key, pending.transported), (key, resent));
        prove(&mut runtime, &mut device, &key);
        assert_exchange_completed(&mut runtime, &mut device, key);
    }
}

/// The write of a proven key fails. Table, record and live APS key go on
/// alike: with the new key when it was written and only the check failed, with
/// the old one otherwise. The device repeats its proof and finishes.
#[test]
fn a_failed_write_of_a_proven_key_leaves_table_record_and_live_key_alike() {
    for written in [false, true] {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        let short = add_child(&mut device, CHILD_A);
        block_on(runtime.initialize(&mut device)).unwrap();
        join(&mut runtime, &mut device, CHILD_A, short);
        request_key(&mut runtime, &mut device);
        let key = record(&runtime).pending_link_key.unwrap().key;

        runtime.store_mut().fail_next_store = !written;
        runtime.store_mut().fail_next_check = written;
        let proof = verify_key(CHILD_A, &key);
        block_on(runtime.handle_verify_key(&mut device, proof)).unwrap_err();
        let expected = if written { key } else { DEFAULT_TC_LINK_KEY };
        let entry = runtime.table().device(&CHILD_A).unwrap();
        assert_eq!(entry.link_key, expected, "written: {written}");
        assert_eq!(record(&runtime).device.link_key, expected);
        assert_eq!(live_tc_key(&device, &CHILD_A), Some(expected));
        assert_eq!(runtime.table().has_pending_link_key_for(&CHILD_A), !written);

        if !written {
            prove(&mut runtime, &mut device, &key);
        }
        assert_exchange_completed(&mut runtime, &mut device, key);
    }
}

/// A deadline ends an admission, and the write of the removal fails. The device
/// is in the table again, as in its record, and the removal is tried again: for
/// an exchange that was not finished, and for a network key never used.
#[test]
fn a_removal_whose_write_fails_is_tried_again() {
    for (delivered, written) in [(true, false), (true, true), (false, false), (false, true)] {
        let mut device = coordinator();
        if !delivered {
            // Only the delivery has a deadline.
            lenient(&mut device);
        }
        let short = add_child(&mut device, CHILD_A);
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        block_on(runtime.initialize(&mut device)).unwrap();
        if delivered {
            join(&mut runtime, &mut device, CHILD_A, short);
        } else {
            begin_join(&mut runtime, &mut device, CHILD_A, short);
        }
        let policy = TrustCenterPolicy::from_attributes(device.bdb().attributes());
        let action = runtime.table.tick(policy, 255);
        assert!(matches!(action, TrustCenterAction::RemoveDevice { .. }));
        assert!(runtime.table().device(&CHILD_A).is_none());

        runtime.store_mut().fail_next_store = !written;
        runtime.store_mut().fail_next_check = written;
        block_on(runtime.execute_action(&mut device, action)).unwrap_err();
        let case = std::format!("delivered: {delivered}, written: {written}");
        assert_eq!(record(&runtime).removal_pending, written, "{case}");
        let entry = runtime.table().device(&CHILD_A).expect(&case);
        assert_eq!(*entry, record(&runtime).device, "{case}");

        run_seconds(&mut runtime, &mut device, 60);
        let left = runtime.live_state().unwrap().device(&CHILD_A).copied();
        assert!(left.is_none_or(|stored| stored.removal_pending), "{case}");
    }
}

/// The device never answers the resend. Asking again it still finishes, in the
/// running exchange and, where the exchange is optional, after its end.
#[test]
fn a_device_that_ignores_the_resend_finishes_when_it_asks_again() {
    for after_the_end in [false, true] {
        let mut device = coordinator();
        lenient(&mut device);
        let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
        let key = owe_a_resend(&mut runtime, &mut device);
        run_seconds(
            &mut runtime,
            &mut device,
            if after_the_end { 20 } else { 5 },
        );
        let stored = record(&runtime);
        if after_the_end {
            // It ran out cleanly: a member on its admission key.
            assert_eq!(stored.pending_link_key, None);
            assert_eq!(stored.device.link_key, DEFAULT_TC_LINK_KEY);
            assert!(!runtime.table().has_pending_link_key_for(&CHILD_A));
            prove(&mut runtime, &mut device, &key);
            assert_eq!(record(&runtime), stored, "the old key proves nothing");
        }
        request_key(&mut runtime, &mut device);
        let sent = record(&runtime).pending_link_key.unwrap();
        assert!(sent.transported);
        assert_eq!(sent.key == key, !after_the_end);
        prove(&mut runtime, &mut device, &sent.key);
        assert_exchange_completed(&mut runtime, &mut device, sent.key);
    }
}

/// Where the exchange is required, it ends as any other that is not finished:
/// the device is removed, and no step fails.
#[test]
fn a_device_that_ignores_the_resend_is_removed_when_the_exchange_is_required() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    owe_a_resend(&mut runtime, &mut device);
    run_seconds(&mut runtime, &mut device, 40);
    assert!(runtime.table().device(&CHILD_A).is_none());
    let state = runtime.live_state().unwrap();
    assert!(
        state
            .device(&CHILD_A)
            .is_none_or(|stored| stored.removal_pending && stored.pending_link_key.is_none())
    );
}

/// Whether a frame of `address` with this NWK counter is refused under the
/// network key `sequence`.
fn refused(
    device: &ZigbeeDevice<MockMac>,
    address: &IeeeAddress,
    sequence: u8,
    counter: u32,
) -> bool {
    let security = device.aps().nwk().security();
    !security.check_frame_counter_for_key(address, sequence, counter)
}

fn heard(device: &mut ZigbeeDevice<MockMac>, address: &IeeeAddress, sequence: u8, counter: u32) {
    let security = device.aps_mut().nwk_mut().security_mut();
    assert!(security.commit_frame_counter_for_key(address, sequence, counter));
}

fn network_key_sequence(device: &ZigbeeDevice<MockMac>) -> u8 {
    let security = device.aps().nwk().security();
    security.active_key().unwrap().seq_number
}

/// `CHILD_B`, last heard here with the NWK counter 5000, joins again through
/// the listening router `CHILD_A` and asks for its link key. Returns the key
/// it has to prove.
fn a_former_child_joins_through_a_router<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
) -> [u8; 16] {
    let nwk = device.aps_mut().nwk_mut();
    let router = nwk.handle_child_association(CHILD_A, 0x8E).unwrap();
    block_on(runtime.initialize(device)).unwrap();
    join(runtime, device, CHILD_A, router);
    let sequence = network_key_sequence(device);
    heard(device, &CHILD_B, sequence, 5000);
    // Update-Device, the network key, and its Device_annce.
    join_through_router(runtime, device);
    requested_key(runtime, device, CHILD_B)
}

fn requested_key<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    address: IeeeAddress,
) -> [u8; 16] {
    let request = ApsmeSecurityIndication::RequestKey(ApsmeRequestKeyIndication {
        source_address: address,
        key_type: ApsRequestKeyType::TrustCenterLink,
        partner_address: None,
    });
    block_on(runtime.handle_indication(device, request)).unwrap();
    assert_eq!(runtime.last_transport_error(), None, "the key was sent");
    let stored = runtime.live_state().unwrap().device(&address).unwrap();
    stored.pending_link_key.unwrap().key
}

/// A device that was near this coordinator, was erased and joins again through
/// a router: its NWK counter starts again. It is heard again as soon as it
/// has proved the key drawn for its new membership, and not before: anything
/// else can be repeated from its former one.
#[test]
fn a_new_member_behind_a_router_may_start_its_nwk_counter_again() {
    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    let sequence = network_key_sequence(&device);
    let staged = sequence.wrapping_add(1);
    let nwk = device.aps_mut().nwk_mut();
    assert!(nwk.security_mut().stage_network_key([0x77; 16], staged));
    heard(&mut device, &CHILD_B, staged, 6000);
    // Its APS floors: of an application key, and of the global key.
    let application = zigbee_aps::security::ApsLinkKeyEntry::new(
        CHILD_B,
        [0x5D; 16],
        ApsKeyType::ApplicationLinkKey,
        0,
        0,
        40,
        true,
    );
    let global = |counter| zigbee_aps::security::ApsReplayCounter {
        origin: zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { source: CHILD_B },
        key_fingerprint: 0,
        counter,
    };
    let aps = device.aps_mut().security_mut();
    aps.add_key(application).unwrap();
    aps.commit_replay_counter(global(50));

    let key = a_former_child_joins_through_a_router(&mut runtime, &mut device);
    heard(&mut device, &CHILD_A, sequence, 100);
    assert!(refused(&device, &CHILD_B, sequence, 3));
    let proof =
        |address, key: [u8; 16]| ApsmeSecurityIndication::VerifyKey(verify_key(address, &key));
    let wrong = proof(CHILD_B, DEFAULT_TC_LINK_KEY);
    block_on(runtime.handle_indication(&mut device, wrong)).unwrap();
    assert!(refused(&device, &CHILD_B, sequence, 3));
    let right = proof(CHILD_B, key);
    block_on(runtime.handle_indication(&mut device, right)).unwrap();
    assert!(!refused(&device, &CHILD_B, sequence, 3));
    assert!(!refused(&device, &CHILD_B, staged, 3), "under every key");
    assert!(refused(&device, &CHILD_A, sequence, 100), "nobody else's");
    let aps = device.aps().security();
    assert!(!aps.check_frame_counter(&CHILD_B, ApsKeyType::ApplicationLinkKey, 40));
    assert!(!aps.check_replay_counter(&global(50)));

    // The same proof again, a rejoin, and a new key of the member it is now.
    heard(&mut device, &CHILD_B, sequence, 7);
    block_on(runtime.handle_indication(&mut device, right)).unwrap();
    assert!(refused(&device, &CHILD_B, sequence, 7));
    for status in [
        ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
    ] {
        let rejoin = ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: ShortAddress(0x23DA),
            status,
        });
        block_on(runtime.handle_indication(&mut device, rejoin)).unwrap();
        assert!(refused(&device, &CHILD_B, sequence, 7));
    }
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_link_key_request_policy = TrustCenterLinkKeyRequestPolicy::AnyDevice;
    // The router is a child of the coordinator itself: its counter is the
    // present one.
    for (address, counter) in [(CHILD_B, 7), (CHILD_A, 100)] {
        let key = requested_key(&mut runtime, &mut device, address);
        block_on(runtime.handle_indication(&mut device, proof(address, key))).unwrap();
        assert!(refused(&device, &address, sequence, counter));
    }
}

/// The write of the proven key fails, or it is written and only its check
/// fails: the device is heard again in both cases, and its next proof does not
/// open the door a second time.
#[test]
fn a_failed_write_of_the_first_proof_keeps_no_old_nwk_counter() {
    for written in [false, true] {
        let mut device = coordinator();
        let mut runtime = TrustCenterRuntime::new(FailingStore::default());
        let key = a_former_child_joins_through_a_router(&mut runtime, &mut device);
        let sequence = network_key_sequence(&device);
        runtime.store_mut().fail_next_store = !written;
        runtime.store_mut().fail_next_check = written;
        let proof = verify_key(CHILD_B, &key);
        block_on(runtime.handle_verify_key(&mut device, proof)).unwrap_err();
        block_on(runtime.handle_verify_key(&mut device, proof)).unwrap();
        assert!(!refused(&device, &CHILD_B, sequence, 3), "{written}");
        heard(&mut device, &CHILD_B, sequence, 7);
        block_on(runtime.handle_verify_key(&mut device, proof)).unwrap();
        assert!(refused(&device, &CHILD_B, sequence, 7), "{written}");
    }
}

/// The whole way: it loses its router and asks the coordinator to take it, with
/// a counter below that of its former membership.
#[test]
fn a_new_member_that_loses_its_router_can_rejoin_at_the_coordinator() {
    use zigbee_nwk::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
    use zigbee_nwk::security::NwkSecurityHeader;

    fn rejoin_request(device: &ZigbeeDevice<MockMac>, counter: u32) -> zigbee_mac::MacFrame {
        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Command as u8,
                protocol_version: 2,
                discover_route: 0,
                multicast: false,
                security: true,
                source_route: false,
                dst_ieee_present: true,
                src_ieee_present: true,
                end_device_initiator: false,
            },
            dst_addr: ShortAddress::COORDINATOR,
            src_addr: ShortAddress(0x23D9),
            radius: 1,
            seq_number: counter as u8,
            dst_ieee: Some(TC),
            src_ieee: Some(CHILD_B),
            multicast_control: None,
            source_route: None,
        };
        let security = device.aps().nwk().security();
        let key = security.active_key().unwrap();
        let auxiliary = NwkSecurityHeader {
            security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter: counter,
            source_address: CHILD_B,
            key_seq_number: key.seq_number,
        };
        let mut frame = [0u8; 96];
        let header_len = header.serialize(&mut frame);
        let aad_len = header_len + auxiliary.serialize(&mut frame[header_len..]);
        let command = [NwkCommandId::RejoinRequest as u8, sleepy_capability()];
        let ciphertext = security
            .encrypt(&frame[..aad_len], &command, &key.key, &auxiliary)
            .unwrap();
        let len = aad_len + ciphertext.len();
        frame[aad_len..len].copy_from_slice(&ciphertext);
        frame[header_len] &= !0x07;
        zigbee_mac::MacFrame::from_slice(&frame[..len]).unwrap()
    }
    fn asks(device: &mut ZigbeeDevice<MockMac>, counter: u32) -> bool {
        let pan = device.aps().nwk().nib().pan_id;
        let indication = zigbee_mac::McpsDataIndication {
            src_address: zigbee_types::MacAddress::Short(pan, ShortAddress(0x23D9)),
            dst_address: zigbee_types::MacAddress::Short(pan, ShortAddress::COORDINATOR),
            lqi: 200,
            payload: rejoin_request(device, counter),
            security_use: false,
        };
        block_on(device.process_incoming(&indication, &mut []));
        let neighbors = device.aps().nwk().neighbor_table();
        neighbors
            .find_by_ieee(&CHILD_B)
            .is_some_and(|entry| entry.relationship == zigbee_nwk::neighbor::Relationship::Child)
    }

    let mut device = coordinator();
    let mut runtime = TrustCenterRuntime::new(RamTrustCenterDeviceStore::new());
    let key = a_former_child_joins_through_a_router(&mut runtime, &mut device);
    assert!(!asks(&mut device, 3), "nothing is proved yet");
    assert_eq!(device.nwk_rx_security_stats().replay_rejections, 1);
    let proof = verify_key(CHILD_B, &key);
    block_on(runtime.handle_verify_key(&mut device, proof)).unwrap();
    assert!(asks(&mut device, 4));
    assert_eq!(device.nwk_rx_security_stats().replay_rejections, 1);
}

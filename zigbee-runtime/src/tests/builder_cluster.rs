//! Builder-declared clusters, endpoints and the Basic/Identify servers.

use core::mem::MaybeUninit;

use super::{ClusterRef, MAX_ENDPOINTS, ZigbeeDevice};
use zigbee_mac::mock::MockMac;
use zigbee_nwk::DeviceType;
use zigbee_types::ShortAddress;
use zigbee_zcl::clusters::basic::{ATTR_MANUFACTURER_NAME, ATTR_POWER_SOURCE, PowerSource};
use zigbee_zcl::clusters::identify::{CMD_IDENTIFY, CMD_TRIGGER_EFFECT};
use zigbee_zcl::data_types::ZclValue;
use zigbee_zcl::frame::ZclFrame;
use zigbee_zcl::{ClusterDirection, ClusterId, CommandId, DeviceId, ZclStatus};

#[test]
fn endpoint_capacity_features_select_the_smallest_requested_table() {
    let expected = if cfg!(feature = "compact-endpoints") {
        2
    } else if cfg!(feature = "router") {
        8
    } else {
        4
    };
    assert_eq!(MAX_ENDPOINTS, expected);
}

#[test]
fn builder_owned_clusters_are_dispatched_only_when_declared() {
    let mut device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .manufacturer("TestCo")
        .power_source(PowerSource::Battery)
        .endpoint(1, 0x0104, DeviceId::TEMPERATURE_SENSOR, |endpoint| {
            endpoint
                .cluster_server(ClusterId::BASIC)
                .cluster_server(ClusterId::IDENTIFY)
        })
        .endpoint(2, 0x0104, DeviceId::THERMOSTAT, |endpoint| {
            endpoint.cluster_server(ClusterId::IDENTIFY)
        })
        .build();
    let mut clusters: [ClusterRef<'_>; 0] = [];

    assert_eq!(
        device.with_cluster(1, ClusterId::BASIC, &clusters, |cluster| {
            cluster.attributes().get(ATTR_MANUFACTURER_NAME).cloned()
        }),
        Some(Some(ZclValue::CharString(
            heapless::Vec::from_slice(b"TestCo").unwrap()
        )))
    );
    assert_eq!(
        device.with_cluster(1, ClusterId::BASIC, &clusters, |cluster| {
            cluster.attributes().get(ATTR_POWER_SOURCE).cloned()
        }),
        Some(Some(ZclValue::Enum8(PowerSource::Battery as u8)))
    );
    assert!(
        device
            .with_cluster(2, ClusterId::BASIC, &clusters, |_| ())
            .is_none()
    );

    let result = device.with_cluster_mut(1, ClusterId::IDENTIFY, &mut clusters, |cluster| {
        cluster.handle_command(CMD_IDENTIFY, &[5, 0])
    });
    assert!(matches!(result, Some(Ok(_))));
    assert!(device.is_identifying(1));
    assert!(!device.is_identifying(2));
    device.tick_identify_clusters(2);
    assert!(device.is_identifying(1));
    assert!(!device.is_identifying(2));

    let effect = device.with_cluster_mut(2, ClusterId::IDENTIFY, &mut clusters, |cluster| {
        cluster.handle_command(CMD_TRIGGER_EFFECT, &[0x01, 0x02])
    });
    assert!(matches!(effect, Some(Ok(_))));
    assert_eq!(device.take_identify_effect(1), None);
    assert_eq!(device.take_identify_effect(2), Some((0x01, 0x02)));

    device.reset_identify_clusters();
    assert!(!device.is_identifying(1));
    assert!(!device.is_identifying(2));

    let unsupported = device.with_cluster_mut(1, ClusterId::IDENTIFY, &mut clusters, |cluster| {
        cluster.handle_command(CommandId(0xFE), &[])
    });
    assert!(matches!(
        unsupported,
        Some(Err(zigbee_zcl::ZclStatus::UnsupClusterCommand))
    ));
}

#[test]
fn build_into_keeps_identify_state_per_endpoint() {
    let mut storage = MaybeUninit::uninit();
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .endpoint(1, 0x0104, DeviceId::TEMPERATURE_SENSOR, |endpoint| {
            endpoint.cluster_server(ClusterId::IDENTIFY)
        })
        .endpoint(2, 0x0104, DeviceId::THERMOSTAT, |endpoint| {
            endpoint.cluster_server(ClusterId::IDENTIFY)
        })
        .build_into(&mut storage);
    let mut clusters: [ClusterRef<'_>; 0] = [];

    let result = device.with_cluster_mut(2, ClusterId::IDENTIFY, &mut clusters, |cluster| {
        cluster.handle_command(CMD_IDENTIFY, &[5, 0])
    });
    assert!(matches!(result, Some(Ok(_))));
    assert!(!device.is_identifying(1));
    assert!(device.is_identifying(2));
}

#[test]
#[cfg(feature = "router")]
fn router_node_descriptor_reports_ffd_mains_and_receiver_on() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::Router)
        .power_source(PowerSource::MainsSinglePhase)
        .build_router();

    assert_eq!(device.bdb().zdo().node_descriptor().mac_capabilities, 0x8E);
}

#[test]
fn sleepy_battery_end_device_does_not_claim_ffd_mains_or_idle_rx() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::EndDevice)
        .power_mode(crate::power::PowerMode::Sleepy {
            poll_interval_ms: 1_000,
            wake_duration_ms: 100,
        })
        .power_source(PowerSource::Battery)
        .build();

    assert_eq!(device.bdb().zdo().node_descriptor().mac_capabilities, 0x80);
}

#[test]
fn end_device_node_descriptor_advertises_r22_without_service_bits() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::EndDevice)
        .build();

    let node_descriptor = *device.bdb().zdo().node_descriptor();
    assert_eq!(node_descriptor.stack_revision(), 22);
    assert_eq!(node_descriptor.server_mask, 22 << 9);
}

#[test]
#[cfg(feature = "router")]
fn router_node_descriptor_advertises_r22_without_service_bits() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::Router)
        .build_router();

    let node_descriptor = *device.bdb().zdo().node_descriptor();
    assert_eq!(node_descriptor.stack_revision(), 22);
    assert_eq!(node_descriptor.server_mask, 22 << 9);
}

#[test]
#[cfg(feature = "router")]
fn coordinator_node_descriptor_advertises_r22_and_primary_trust_center() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::Coordinator)
        .build_router();

    let node_descriptor = *device.bdb().zdo().node_descriptor();
    assert_eq!(node_descriptor.stack_revision(), 22);
    assert_eq!(node_descriptor.server_mask, (22 << 9) | 0x0001);

    // Bits 7-8 are reserved and the Network Manager / cache services are
    // not implemented, so they must stay clear.
    assert_eq!(node_descriptor.server_mask & 0x0180, 0);
    assert_eq!(node_descriptor.server_mask & 0x007E, 0);
}

/// Storage pre-filled with a non-zero, invalid-for-`bool` pattern so a
/// field that `assemble_into` forgets to write is observable (and is UB
/// that Miri reports) instead of silently reading zeroed memory.
fn poisoned_storage<T>() -> MaybeUninit<T> {
    let mut storage = MaybeUninit::<T>::uninit();
    // SAFETY: writing raw bytes into owned, uninitialized storage.
    unsafe {
        core::ptr::write_bytes(
            storage.as_mut_ptr().cast::<u8>(),
            0xA5,
            core::mem::size_of::<T>(),
        );
    }
    storage
}

fn assert_runtime_fields_match<R: crate::role::DeviceRole>(
    built: &ZigbeeDevice<MockMac, R>,
    built_into: &ZigbeeDevice<MockMac, R>,
) {
    assert_eq!(built.defer_aps_ack, built_into.defer_aps_ack);
    assert!(!built_into.defer_aps_ack);
    assert_eq!(
        built.trust_center_removal_pending,
        built_into.trust_center_removal_pending
    );
    assert!(!built_into.trust_center_removal_pending);
    assert!(built.deferred_mgmt_leave.is_none());
    assert!(built_into.deferred_mgmt_leave.is_none());
    assert_eq!(
        built.binding_persistence.enabled,
        built_into.binding_persistence.enabled
    );
    assert!(!built_into.binding_persistence.enabled);
    assert!(built_into.binding_persistence.response.is_none());
    assert!(!built_into.binding_persistence_pending());
    assert_eq!(
        built.persisted_aps_table_fingerprint,
        built_into.persisted_aps_table_fingerprint
    );
    assert_eq!(built_into.persisted_aps_table_fingerprint, 0);
    assert_eq!(built.aps_tables_persisted, built_into.aps_tables_persisted);
    assert!(!built_into.aps_tables_persisted);
    #[cfg(feature = "router")]
    {
        assert!(built.pending_security_indication.is_none());
        assert!(built_into.pending_security_indication.is_none());
    }
    assert_eq!(built.state_dirty, built_into.state_dirty);
    assert_eq!(
        built.secure_rejoin_retry_at,
        built_into.secure_rejoin_retry_at
    );
    assert!(built_into.pending_action.is_none());
    assert_eq!(built.zcl_seq, built_into.zcl_seq);
    assert_eq!(built.power_now_ms, built_into.power_now_ms);
    assert_eq!(built.automatic_polling, built_into.automatic_polling);
    assert_eq!(built.channel_mask, built_into.channel_mask);
    assert_eq!(built.endpoints.len(), built_into.endpoints.len());
    assert_eq!(
        built.identify_clusters.len(),
        built_into.identify_clusters.len()
    );
    assert!(built_into.pending_responses.is_empty());
    assert_eq!(built.remote_reporting(), built_into.remote_reporting());
}

#[test]
fn build_into_initializes_every_runtime_field_over_poisoned_storage() {
    let make = || {
        ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8])).endpoint(
            1,
            0x0104,
            DeviceId::TEMPERATURE_SENSOR,
            |endpoint| endpoint.cluster_server(ClusterId::IDENTIFY),
        )
    };
    let built = make().build();
    let mut storage = poisoned_storage();
    let built_into = make().build_into(&mut storage);
    assert_runtime_fields_match(&built, built_into);
}

#[test]
#[cfg(feature = "router")]
fn router_build_into_initializes_every_runtime_field_over_poisoned_storage() {
    let make = || ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]));
    let built = make().build_router();
    let mut storage = poisoned_storage();
    assert_runtime_fields_match(&built, make().build_router_into(&mut storage));

    let built = make().build_relay();
    let mut storage = poisoned_storage();
    assert_runtime_fields_match(&built, make().build_relay_into(&mut storage));

    let built = make().build_coordinator();
    let mut storage = poisoned_storage();
    assert_runtime_fields_match(&built, make().build_coordinator_into(&mut storage));
}

#[test]
#[cfg(feature = "router")]
fn both_builder_paths_agree_on_the_node_descriptor() {
    // The role and its device type are now chosen together by the terminal
    // build method, so exercise each role's `build`/`build_into` pair.
    fn assert_agrees<R>(
        build: impl FnOnce(crate::builder::DeviceBuilder<MockMac>) -> ZigbeeDevice<MockMac, R>,
        build_into: impl FnOnce(
            crate::builder::DeviceBuilder<MockMac>,
            &mut MaybeUninit<ZigbeeDevice<MockMac, R>>,
        ) -> &mut ZigbeeDevice<MockMac, R>,
    ) where
        R: crate::role::DeviceRole,
    {
        let built = build(ZigbeeDevice::builder(MockMac::new([
            1, 2, 3, 4, 5, 6, 7, 8,
        ])));
        let mut storage = MaybeUninit::uninit();
        let built_into = build_into(
            ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8])),
            &mut storage,
        );
        assert_eq!(
            built.bdb().zdo().node_descriptor(),
            built_into.bdb().zdo().node_descriptor(),
            "descriptors must match across build paths"
        );
        assert_eq!(
            built.remote_reporting(),
            built_into.remote_reporting(),
            "remote reporting state must be initialized across build paths"
        );
    }

    assert_agrees(|b| b.build(), |b, d| b.build_into(d));
    assert_agrees(|b| b.build_relay(), |b, d| b.build_relay_into(d));
    assert_agrees(|b| b.build_router(), |b, d| b.build_router_into(d));
    assert_agrees(
        |b| b.build_coordinator(),
        |b, d| b.build_coordinator_into(d),
    );
}

#[test]
#[cfg(feature = "router")]
fn node_descriptor_serializes_the_stack_revision_bytes() {
    let device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]))
        .device_type(DeviceType::Coordinator)
        .build_router();

    let mut buf = [0u8; 13];
    let len = device
        .bdb()
        .zdo()
        .node_descriptor()
        .serialize(&mut buf)
        .unwrap();

    assert_eq!(len, 13);
    // Bytes 8-9: server mask, little endian — 0x2C01 = R22 + primary TC.
    assert_eq!([buf[8], buf[9]], [0x01, 0x2C]);
}

#[test]
fn default_response_reverses_command_direction() {
    let mut device = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8])).build();

    crate::zcl_dispatch::queue_default_response(
        &mut device.pending_responses,
        ShortAddress(0x1234),
        1,
        1,
        ClusterId::BASIC.0,
        7,
        0x55,
        ZclStatus::UnsupGeneralCommand,
        ClusterDirection::ServerToClient,
        None,
    );

    let response = ZclFrame::parse(device.pending_responses[0].zcl_data.as_slice()).unwrap();
    assert_eq!(
        response.header.direction(),
        ClusterDirection::ClientToServer
    );
}

/// Every routing role and both construction paths declare endpoint 242 in the
/// ZDO alone; an end device in the same build does not.
#[cfg(feature = "green-power")]
#[test]
fn green_power_routers_declare_endpoint_242_in_the_zdo_only() {
    let make = || {
        ZigbeeDevice::builder(MockMac::new([1; 8])).endpoint(
            1,
            0x0104,
            DeviceId::RANGE_EXTENDER,
            |endpoint| endpoint.cluster_server(ClusterId::BASIC),
        )
    };
    let listed = |zdo: &zigbee_zdo::ZdoLayer<MockMac>| -> heapless::Vec<u8, 4> {
        zdo.endpoints().iter().map(|ep| ep.endpoint).collect()
    };

    let router = make().build_router();
    assert_eq!(listed(router.bdb().zdo()), [1, 242]);
    assert_eq!(router.endpoints().len(), 1);
    let mut storage = MaybeUninit::uninit();
    let in_place = make().build_router_into(&mut storage);
    assert_eq!(
        in_place.bdb().zdo().endpoints(),
        router.bdb().zdo().endpoints()
    );
    assert_eq!(in_place.endpoints().len(), 1);

    assert_eq!(listed(make().build_relay().bdb().zdo()), [1, 242]);
    assert_eq!(listed(make().build_coordinator().bdb().zdo()), [1, 242]);
    assert_eq!(listed(make().build().bdb().zdo()), [1]);
}

/// An application's own endpoint 242 is kept and listed once.
#[cfg(feature = "green-power")]
#[test]
fn an_application_declared_endpoint_242_is_not_duplicated() {
    let router = ZigbeeDevice::builder(MockMac::new([1; 8]))
        .endpoint(242, 0xA1E0, DeviceId(0x0060), |endpoint| endpoint)
        .build_router();
    let endpoints = router.bdb().zdo().endpoints();
    assert_eq!(endpoints.len(), 1);
    assert_eq!(endpoints[0].device_id, 0x0060);
}

/// More endpoints than the tables hold are refused, never dropped: in the
/// builder's own table, in the smaller ZDO table of a constrained router, and
/// for the slot endpoint 242 needs, wherever the application lists it.
#[test]
fn endpoints_that_do_not_fit_are_refused() {
    use crate::builder::BuildError;
    let make = |numbers: &[u8]| {
        numbers.iter().fold(
            ZigbeeDevice::builder(MockMac::new([1; 8])),
            |builder, &number| {
                builder.endpoint(number, 0x0104, DeviceId::ON_OFF_LIGHT, |endpoint| endpoint)
            },
        )
    };
    let numbers: std::vec::Vec<u8> = (1..=64).collect();
    let slots = MAX_ENDPOINTS.min(zigbee_zdo::MAX_LOCAL_ENDPOINTS);
    assert!(make(&numbers[..slots]).try_build().is_ok());
    let too_many = Some(BuildError::TooManyEndpoints);
    assert_eq!(make(&numbers[..slots + 1]).try_build().err(), too_many);

    #[cfg(feature = "green-power")]
    {
        // The application's own 242 takes the slot it would have needed.
        let zdo_slots = zigbee_zdo::MAX_LOCAL_ENDPOINTS;
        let application = (zdo_slots - 1).min(MAX_ENDPOINTS - 1);
        for position in 0..=application {
            let mut own = numbers[..application].to_vec();
            own.insert(position, 242);
            let device = make(&own).try_build_router().ok().unwrap();
            let listed: std::vec::Vec<u8> = device
                .bdb()
                .zdo()
                .endpoints()
                .iter()
                .map(|endpoint| endpoint.endpoint)
                .collect();
            assert_eq!(listed, own);
            if zdo_slots <= MAX_ENDPOINTS {
                own.push(200);
                assert_eq!(make(&own).try_build_router().err(), too_many);
                assert_eq!(
                    make(&numbers[..zdo_slots]).try_build_router().err(),
                    too_many
                );
            }
        }
    }
}

#[test]
#[should_panic(expected = "too many endpoints")]
fn the_panicking_build_refuses_too_many_endpoints() {
    let mut builder = ZigbeeDevice::builder(MockMac::new([1; 8]));
    for endpoint in 1..=MAX_ENDPOINTS as u8 + 1 {
        builder = builder.endpoint(endpoint, 0x0104, DeviceId::ON_OFF_LIGHT, |ep| ep);
    }
    let _ = builder.build();
}

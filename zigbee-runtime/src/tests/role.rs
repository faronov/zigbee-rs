//! Device-role typing and role-specific construction.

use super::ZigbeeDevice;
use super::role::{DeviceRole, EndDevice, ParentRole, RelayRouter, Router};
use crate::builder::{BuildError, DeviceBuilder};
use zigbee_mac::mock::MockMac;
use zigbee_mac::{MacDriver, ParentMacDriver};
use zigbee_nwk::DeviceType;

const IEEE: [u8; 8] = [0x11; 8];

/// Compile-time proof that router construction is bounded on a genuine
/// parent MAC: this only type-checks because `MockMac: ParentMacDriver`.
fn requires_parent_mac<M: ParentMacDriver>(_mac: &M) {}

/// Compile-time proof that the ordinary end-device path needs only
/// `MacDriver`.
fn requires_mac_only<M: MacDriver>(_mac: &M) {}

// Compile-time role invariants (evaluated in const context so clippy does
// not flag them as constant runtime assertions).
const _: () = assert!(!EndDevice::IS_PARENT);
const _: () = assert!(!EndDevice::CAN_ROUTE);
const _: () = assert!(RelayRouter::CAN_ROUTE);
const _: () = assert!(!RelayRouter::IS_PARENT);
const _: () = assert!(Router::IS_PARENT);
const _: () = assert!(Router::CAN_ROUTE);

#[test]
fn role_markers_report_names() {
    assert_eq!(EndDevice::NAME, "end-device");
    assert_eq!(RelayRouter::NAME, "relay-router");
    assert_eq!(Router::NAME, "router");
}

#[test]
fn ordinary_mac_builds_an_end_device() {
    let mac = MockMac::new(IEEE);
    requires_mac_only(&mac);
    // Default role: `ZigbeeDevice<MockMac>` == `ZigbeeDevice<MockMac, EndDevice>`.
    let device: ZigbeeDevice<MockMac> = ZigbeeDevice::builder(mac)
        .device_type(DeviceType::EndDevice)
        .build();
    // The end-device monomorphization is the default role.
    fn assert_end_device<M: MacDriver>(_d: &ZigbeeDevice<M, EndDevice>) {}
    assert_end_device(&device);
    assert_eq!(device.device_type(), DeviceType::EndDevice);
}

#[test]
fn parent_mac_builds_a_router() {
    let mac = MockMac::new(IEEE);
    requires_parent_mac(&mac);
    let device: ZigbeeDevice<MockMac, Router> = ZigbeeDevice::builder(mac)
        .device_type(DeviceType::Router)
        .build_router();
    // The router role satisfies the parent bound used to gate parent-only
    // operational APIs (e.g. `permit_joining`).
    fn assert_parent_role<M: MacDriver, R: ParentRole>(_d: &ZigbeeDevice<M, R>) {}
    assert_parent_role(&device);
    assert_eq!(device.device_type(), DeviceType::Router);
}

#[test]
fn parent_mac_builds_a_relay_router_only_in_router_tests() {
    // A relay does not retain child lifecycle state, but Router advertising
    // still requires ParentMacDriver. MockMac supplies that capability.
    let mac = MockMac::new(IEEE);
    requires_parent_mac(&mac);
    let device: ZigbeeDevice<MockMac, RelayRouter> = ZigbeeDevice::builder(mac).build_relay();
    assert_eq!(device.device_type(), DeviceType::Router);
    const { assert!(RelayRouter::CAN_ROUTE) };
    const { assert!(!RelayRouter::IS_PARENT) };
    // A relay is *not* a `ParentRole`, so parent-only APIs are not present;
    // that absence is enforced by the type system (see the `compile_fail`
    // doctests on `ZigbeeDevice`).
    fn is_routing<M: MacDriver, R: super::role::RoutingRole>(_d: &ZigbeeDevice<M, R>) {}
    is_routing(&device);
}

#[test]
fn coordinator_builds_as_a_parent_router() {
    let device = ZigbeeDevice::builder(MockMac::new(IEEE)).build_coordinator();
    fn assert_parent_role<M: MacDriver, R: ParentRole>(_d: &ZigbeeDevice<M, R>) {}
    assert_parent_role(&device);
    assert_eq!(device.device_type(), DeviceType::Coordinator);
}

#[test]
#[should_panic(expected = "device_type conflicts")]
fn coordinator_builder_rejects_an_explicit_router_type() {
    let _ = ZigbeeDevice::builder(MockMac::new(IEEE))
        .device_type(DeviceType::Router)
        .build_coordinator();
}

#[test]
fn build_rejects_a_routing_device_type() {
    // `build()` yields an end device; a routing/coordinator device type is a
    // misconfiguration surfaced explicitly (not a success-shaped fallback).
    let error = DeviceBuilder::new(MockMac::new(IEEE))
        .device_type(DeviceType::Router)
        .try_build()
        .err()
        .expect("router device_type must be rejected by build()");
    assert_eq!(
        error,
        BuildError::RoleRejectsDeviceType {
            role: "end-device",
            device_type: DeviceType::Router,
        }
    );
    assert!(matches!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::Coordinator)
            .try_build(),
        Err(BuildError::RoleRejectsDeviceType { .. })
    ));
    // The matching device type builds cleanly.
    assert!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::EndDevice)
            .try_build()
            .is_ok()
    );
}

#[test]
fn relay_rejects_a_non_router_device_type() {
    // A relay is only ever a router; an end-device or coordinator type is a
    // misconfiguration.
    assert!(matches!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::EndDevice)
            .try_build_relay(),
        Err(BuildError::RoleRejectsDeviceType { .. })
    ));
    assert!(matches!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::Coordinator)
            .try_build_relay(),
        Err(BuildError::RoleRejectsDeviceType { .. })
    ));
    assert!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::Router)
            .try_build_relay()
            .is_ok()
    );
}

#[test]
fn router_rejects_an_end_device_type() {
    // `build_router` accepts router or coordinator, but not end device.
    assert!(matches!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::EndDevice)
            .try_build_router(),
        Err(BuildError::RoleRejectsDeviceType { .. })
    ));
    assert!(
        DeviceBuilder::new(MockMac::new(IEEE))
            .device_type(DeviceType::Coordinator)
            .try_build_router()
            .is_ok()
    );
}

#[test]
#[should_panic(expected = "device_type conflicts")]
fn ergonomic_build_panics_on_a_mismatch() {
    // The ergonomic `build()` turns the misconfiguration into an explicit
    // panic rather than silently producing a role/device-type mismatch.
    let _ = DeviceBuilder::new(MockMac::new(IEEE))
        .device_type(DeviceType::Router)
        .build();
}

#[test]
fn typed_node_composes_a_router_device() {
    use crate::node::ZigbeeNode;
    use crate::profile::{DeviceProfile, RangeExtender};
    use crate::security_store::RamSecurityStateStore;
    use zigbee_aps::PROFILE_HOME_AUTOMATION;
    use zigbee_zcl::DeviceId;

    let mut device: ZigbeeDevice<MockMac, Router> = ZigbeeDevice::builder(MockMac::new(IEEE))
        .device_type(DeviceType::Router)
        .build_router();
    let mut store = RamSecurityStateStore::new();
    let mut profile = DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::RANGE_EXTENDER,
        RangeExtender,
    );
    // `ZigbeeNode` infers and carries the `Router` role type parameter, so a
    // router product needs no bespoke wrapper.
    let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    fn assert_router_node<'a, S, P>(_n: &ZigbeeNode<'a, MockMac, S, P, Router>)
    where
        S: crate::security_store::SecurityStateStore,
        P: crate::profile::ApplicationProfile,
    {
    }
    assert_router_node(&node);
}

#[test]
fn router_role_exposes_permit_joining() {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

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

    // Parent-only APIs (`permit_joining`, `announce_parent`,
    // `save_child_table`) live behind `ParentRole`; that they resolve here
    // on a router-role device (and not on an end-device- or relay-role
    // device) is the capability boundary. On a not-yet-joined router they
    // are structurally successful no-ops.
    let mut device: ZigbeeDevice<MockMac, Router> = ZigbeeDevice::builder(MockMac::new(IEEE))
        .device_type(DeviceType::Router)
        .build_router();
    assert!(block_on(device.permit_joining(0)).is_ok());
    device.announce_parent();
    assert!(block_on(device.announce_parent_now()).is_ok());
    let mut child_store = crate::child_store::RamChildTableStore::new();
    assert!(device.save_child_table(&mut child_store).is_ok());
}

/// The role-state split gives each role a *distinct* inline runtime state,
/// so no role pays for another's RAM:
/// - a [`RelayRouter`] holds the zero-sized `NonParentState`,
/// - an [`EndDevice`] holds `EndDeviceState` (the R22 End Device Timeout
///   *client* lifecycle only), and
/// - a [`Router`] holds `ParentState` (the deferred child-update queue and
///   Parent Announce flag only).
///
/// So a relay is the smallest of the three, an end device is larger by its
/// client state, and a router is larger by its (bigger) parent state — and,
/// crucially, a router no longer carries the End Device Timeout *client*
/// state at all (it moved out of the common struct into `EndDeviceState`).
#[test]
fn each_role_carries_only_its_own_inline_state() {
    use super::EndDeviceTimeoutState;
    use super::role::{EndDeviceState, NonParentState, ParentState};
    use core::mem::size_of;

    // A relay carries no role RAM; an end device carries exactly the client
    // timeout state; a router carries the (strictly larger) parent state.
    assert_eq!(size_of::<NonParentState>(), 0);
    assert_eq!(
        size_of::<EndDeviceState>(),
        size_of::<EndDeviceTimeoutState>(),
        "the end-device role state is exactly the client timeout lifecycle"
    );
    assert!(size_of::<EndDeviceState>() > 0);
    assert!(
        size_of::<ParentState>() > size_of::<EndDeviceState>(),
        "the parent state (queue + flag) is larger than the client state"
    );

    let relay = size_of::<ZigbeeDevice<MockMac, RelayRouter>>();
    let end_device = size_of::<ZigbeeDevice<MockMac, EndDevice>>();
    let router = size_of::<ZigbeeDevice<MockMac, Router>>();

    // The relay is the leanest role: strictly smaller than an end device
    // (which adds the client state) and than a router (which adds the
    // parent state). Use `>=`/alignment-tolerant bounds so struct-field
    // ordering / padding cannot make the assertions brittle.
    let slack = size_of::<usize>() - 1;
    assert!(
        end_device > relay,
        "an end device carries the client timeout state a relay does not"
    );
    assert!(
        end_device - relay >= size_of::<EndDeviceState>() - slack,
        "the end-device/relay gap ({}) must account for the client state ({})",
        end_device - relay,
        size_of::<EndDeviceState>()
    );
    assert!(
        router > relay,
        "a router carries the parent state a relay does not"
    );
    assert!(
        router - relay >= size_of::<ParentState>() - slack,
        "the router/relay gap ({}) must account for the parent state ({})",
        router - relay,
        size_of::<ParentState>()
    );
    // And a router is larger than an end device, because its parent state is
    // larger than the client state it no longer carries.
    assert!(
        router > end_device,
        "a router (parent state) is larger than an end device (client state)"
    );
}

/// Compile-time proof that the R22 End Device Timeout **client** lifecycle
/// belongs to the end-device role alone: only [`EndDevice`] implements
/// [`EndDeviceRole`](super::role::EndDeviceRole), so only an
/// end-device-typed device can name the client state or its helpers. A
/// [`RelayRouter`] or [`Router`] carries neither the state nor the client
/// code.
#[test]
fn only_the_end_device_role_owns_the_ed_timeout_client() {
    use super::role::EndDeviceRole;

    fn assert_end_device_role<M: MacDriver, R: EndDeviceRole>(_d: &ZigbeeDevice<M, R>) {}

    let end_device = ZigbeeDevice::builder(MockMac::new(IEEE)).build();
    assert_end_device_role(&end_device);

    // The negative side is enforced at compile time by the `compile_fail`
    // doctests on `ZigbeeDevice` and by `EndDeviceRole` being implemented
    // for `EndDevice` only; a relay/router simply has no `ed_timeout()` or
    // `send_ed_timeout_request` method to call.
}

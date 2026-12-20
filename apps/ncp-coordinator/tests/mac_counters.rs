//! `DIAG_GET_COUNTERS` MAC group (spec 7.8): `0x0230`
//! `mac_rx_retransmissions` from the MAC's own count of rejected IEEE
//! 802.15.4 retransmissions, on the real Trust Center coordinator over a
//! mock MAC.

use ncp_coordinator_app::port::CoordinatorPort;
use ncp_coordinator_app::tc::{TcApp, TcPort};
use router_app::{
    NoDiagnostics, NoStatus, NoSupervisor, PersistentChildren, RouterParts, RouterPolicy,
    TrustCenterCoordinatorApp,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_mac::mock::MockMac;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::child_store::RamChildTableStore;
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::RamSecurityStateStore;
use zigbee_runtime::trust_center_store::RamTrustCenterDeviceStore;
use zigbee_types::ChannelMask;
use zigbee_zcl::DeviceId;

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];
const MAC_RX_RETRANSMISSIONS: u16 = 0x0230;

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000,
    join_retry_initial_ms: 10,
    join_retry_max_ms: 100,
    secure_rejoin_failure_limit: 2,
    idle_maintenance_ms: 250,
};

type Profile = DeviceProfile<RangeExtender>;

fn profile() -> Profile {
    DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::COMBINED_INTERFACE,
        RangeExtender,
    )
}

fn device(profile: &Profile, rejected: Option<u32>) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(IEEE);
    mac.set_rx_retransmissions_rejected(rejected);
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .channels(ChannelMask(1 << 15))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build_coordinator()
}

fn clock_ms() -> u32 {
    0
}

fn counters<P: CoordinatorPort>(port: &P, group_mask: u8) -> Vec<(u16, u32)> {
    let mut seen = Vec::new();
    port.visit_counters(group_mask, &mut |id, value| seen.push((id, value)));
    seen
}

fn retransmissions<P: CoordinatorPort>(port: &P, group_mask: u8) -> Option<u32> {
    counters(port, group_mask)
        .into_iter()
        .find(|(id, _)| *id == MAC_RX_RETRANSMISSIONS)
        .map(|(_, value)| value)
}

#[test]
fn mac_retransmissions_are_reported_in_the_mac_group_and_reset_with_it() {
    let mut security = RamSecurityStateStore::new();
    let mut profile = profile();
    let mut device = device(&profile, Some(7));
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    let mut port = TcPort::new(app, IEEE, clock_ms);

    assert_eq!(retransmissions(&port, 0x02), Some(7));
    // Only the MAC group carries it, ahead of the NWK group's counters.
    assert_eq!(retransmissions(&port, 0x04), None);
    let all = counters(&port, 0x06);
    assert_eq!(all.first(), Some(&(MAC_RX_RETRANSMISSIONS, 7)));
    assert!(all[1..].iter().all(|(id, _)| *id >= 0x0301));

    // Resetting another group leaves it; resetting the MAC group zeroes it.
    port.reset_counters(0x04);
    assert_eq!(retransmissions(&port, 0x02), Some(7));
    port.reset_counters(0x02);
    assert_eq!(retransmissions(&port, 0x02), Some(0));

    // The MAC's count keeps running (and wraps) underneath.
    port.app_mut()
        .device_mut()
        .mac_mut()
        .set_rx_retransmissions_rejected(Some(10));
    assert_eq!(retransmissions(&port, 0x02), Some(3));
}

#[test]
fn a_mac_without_retransmission_detection_reports_no_counter() {
    let mut security = RamSecurityStateStore::new();
    let mut profile = profile();
    let mut device = device(&profile, None);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    let mut port = TcPort::new(app, IEEE, clock_ms);

    assert_eq!(retransmissions(&port, 0xFF), None);
    port.reset_counters(0xFF);
    assert_eq!(retransmissions(&port, 0xFF), None);
}

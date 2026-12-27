use core::future::Future;
use core::mem::size_of;
use core::task::{Context, Poll, Waker};
use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::Mutex;

#[cfg(feature = "trust-center")]
use router_app::TrustCenterCoordinatorApp;
use router_app::{
    AlwaysOnEndDeviceApp, CoordinatorApp, DiagnosticEvent, Diagnostics, DistributedRouterApp,
    NoChildren, NoDiagnostics, NoObserver, NoStatus, NodeArchetype, ParentRouterApp,
    PersistentApsTables, PersistentChildren, RelayRouterApp, RouterAppError, RouterObserver,
    RouterParts, RouterPolicy, RouterStatus, StatusSink, Supervisor,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
#[cfg(feature = "trust-center")]
use zigbee_aps::apsme::ApsUpdateDeviceStatus;
use zigbee_aps::binding::{BindingEntry, BindingTable};
use zigbee_aps::frames::{ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader};
use zigbee_aps::group::GroupTable;
use zigbee_aps::security::{
    ApsKeyOrigin, ApsKeyType, ApsLinkKeyEntry, ApsReplayCounter, ApsSecurity, ApsSecurityHeader,
    DISTRIBUTED_SECURITY_TEST_LINK_KEY, KEY_ID_DATA_KEY, KEY_ID_KEY_LOAD, KEY_ID_KEY_TRANSPORT,
    SEC_LEVEL_ENC_MIC_32, derive_key_load_key, derive_key_transport_key,
};
use zigbee_mac::mock::MockMac;
use zigbee_mac::primitives::{
    AssociationStatus, MacFrame, McpsDataIndication, MlmeAssociateConfirm,
    MlmeDataRequestIndication, PanDescriptor, SuperframeSpec, ZigbeeBeaconPayload,
};
use zigbee_mac::{EdValue, MacCommandEvent, MacDriver, PlatformServices};
use zigbee_nwk::DeviceType;
use zigbee_nwk::frames::{
    LeaveCommand, NetworkStatusCommand, NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader,
};
use zigbee_nwk::security::{NwkReplayCounter, NwkSecurity, NwkSecurityHeader};
use zigbee_runtime::UserAction;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::aps_table_store::{
    ApsTableStore, PersistentApsTables as ApsTableSnapshot, RamApsTableStore,
};
use zigbee_runtime::child_store::{
    ChildStoreError, ChildTableStore, PersistentChild, PersistentChildTable,
};
use zigbee_runtime::event_loop::{StackEvent, StartError};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::{EndDevice, RelayRouter, Router};
use zigbee_runtime::security_store::{
    PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
    SecurityStoreError,
};
#[cfg(feature = "trust-center")]
use zigbee_runtime::trust_center_runtime::TrustCenterRuntimeError;
#[cfg(feature = "trust-center")]
use zigbee_runtime::trust_center_store::{
    PersistentTrustCenterState, RamTrustCenterDeviceStore, TrustCenterDeviceStore,
    TrustCenterStoreError,
};
use zigbee_types::{ChannelMask, MacAddress, PanId, ShortAddress};
use zigbee_zcl::clusters::basic::CMD_RESET_TO_FACTORY_DEFAULTS;
use zigbee_zcl::frame::ZclFrame;
use zigbee_zcl::{ClusterDirection, DeviceId};

#[path = "lifecycle/child_model.rs"]
mod child_model;

const LOCAL_IEEE: [u8; 8] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
const COORDINATOR_IEEE: [u8; 8] = [0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x00, 0x01];
/// With `green-power`, every routing frontend requires a durable GP Proxy
/// Table store: give each test app its own leaked RAM store. Without the
/// feature the app is returned unchanged.
trait WithTestGpStore: Sized {
    fn with_test_gp_store(self) -> Self;
}

#[cfg(not(feature = "green-power"))]
impl<T> WithTestGpStore for T {
    fn with_test_gp_store(self) -> Self {
        self
    }
}

#[cfg(feature = "green-power")]
fn leaked_gp_store() -> &'static mut zigbee_runtime::gp_store::RamGpProxyStore {
    Box::leak(Box::new(zigbee_runtime::gp_store::RamGpProxyStore::new()))
}

#[cfg(feature = "green-power")]
macro_rules! impl_with_test_gp_store {
    ($app:ident < $($gen:ident),* > where $($bounds:tt)*) => {
        impl<'a, $($gen),*> WithTestGpStore for router_app::$app<'a, $($gen),*>
        where
            $($bounds)*
        {
            fn with_test_gp_store(mut self) -> Self {
                self.set_green_power_store(leaked_gp_store());
                self
            }
        }
    };
}

#[cfg(feature = "green-power")]
mod gp_test_store_impls {
    use super::{WithTestGpStore, leaked_gp_store};
    use router_app::{ApsTableLifecycle, Diagnostics, RouterObserver, StatusSink, Supervisor};
    use zigbee_mac::{MacDriver, ParentMacDriver};
    use zigbee_runtime::child_store::ChildTableStore;
    use zigbee_runtime::profile::ApplicationProfile;
    use zigbee_runtime::role::{RelayRouter, Router};
    use zigbee_runtime::security_store::SecurityStateStore;

    impl_with_test_gp_store!(RelayRouterApp<M, S, P, St, Sv, D, O> where
        M: MacDriver, S: SecurityStateStore, P: ApplicationProfile, St: StatusSink,
        Sv: Supervisor, D: Diagnostics, O: RouterObserver<M, RelayRouter>,);
    impl_with_test_gp_store!(ParentRouterApp<M, S, P, C, St, Sv, D, O, A> where
        M: ParentMacDriver, S: SecurityStateStore, P: ApplicationProfile, C: ChildTableStore,
        St: StatusSink, Sv: Supervisor, D: Diagnostics, O: RouterObserver<M, Router>,
        A: ApsTableLifecycle<M, S, P, Router>,);
    impl_with_test_gp_store!(DistributedRouterApp<M, S, P, C, St, Sv, D, O, A> where
        M: ParentMacDriver, S: SecurityStateStore, P: ApplicationProfile, C: ChildTableStore,
        St: StatusSink, Sv: Supervisor, D: Diagnostics, O: RouterObserver<M, Router>,
        A: ApsTableLifecycle<M, S, P, Router>,);
    impl_with_test_gp_store!(CoordinatorApp<M, S, P, C, St, Sv, D, O, A> where
        M: ParentMacDriver, S: SecurityStateStore, P: ApplicationProfile, C: ChildTableStore,
        St: StatusSink, Sv: Supervisor, D: Diagnostics, O: RouterObserver<M, Router>,
        A: ApsTableLifecycle<M, S, P, Router>,);
    #[cfg(feature = "trust-center")]
    impl_with_test_gp_store!(TrustCenterCoordinatorApp<M, S, P, C, T, St, Sv, D, O, A> where
        M: ParentMacDriver, S: SecurityStateStore, P: ApplicationProfile, C: ChildTableStore,
        T: zigbee_runtime::trust_center_store::TrustCenterDeviceStore, St: StatusSink,
        Sv: Supervisor, D: Diagnostics, O: RouterObserver<M, Router>,
        A: ApsTableLifecycle<M, S, P, Router>,);
}

const EXTENDED_PAN_ID: [u8; 8] = [0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE];
const PAN_ID: u16 = 0x1A62;
const SHORT_ADDRESS: u16 = 0x3344;
const CHANNEL: u8 = 15;
const NETWORK_KEY: [u8; 16] = [0x42; 16];

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 20_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 3,
    idle_maintenance_ms: 0,
};

static REJOIN_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 2,
    idle_maintenance_ms: 0,
};

static RUN_AGAIN_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 200_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 3,
    idle_maintenance_ms: 0,
};

static FAST_RETRY_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 20_000,
    join_retry_initial_ms: 40,
    join_retry_max_ms: 80,
    secure_rejoin_failure_limit: 3,
    idle_maintenance_ms: 0,
};

type TestProfile = DeviceProfile<RangeExtender>;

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

fn profile() -> TestProfile {
    DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::RANGE_EXTENDER,
        RangeExtender,
    )
}

fn endpoint_builder<M: MacDriver>(
    mac: M,
    profile: &mut TestProfile,
) -> zigbee_runtime::builder::DeviceBuilder<M> {
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
}

fn relay_device(profile: &mut TestProfile) -> ZigbeeDevice<MockMac, RelayRouter> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    endpoint_builder(mac, profile).build_relay()
}

fn always_on_end_device(profile: &mut TestProfile) -> ZigbeeDevice<MockMac, EndDevice> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    endpoint_builder(mac, profile)
        .device_type(DeviceType::EndDevice)
        .build()
}

fn parent_device(profile: &mut TestProfile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    endpoint_builder(mac, profile).build_router()
}

fn distributed_router_device(profile: &mut TestProfile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    mac.add_energy(EdValue {
        channel: 11,
        energy: 90,
    });
    mac.add_energy(EdValue {
        channel: 15,
        energy: 20,
    });
    endpoint_builder(mac, profile)
        .channels(ChannelMask((1 << 11) | (1 << 15)))
        .build_router()
}

fn coordinator_device(profile: &mut TestProfile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    mac.add_energy(EdValue {
        channel: 11,
        energy: 90,
    });
    mac.add_energy(EdValue {
        channel: 15,
        energy: 20,
    });
    endpoint_builder(mac, profile)
        .channels(ChannelMask((1 << 11) | (1 << 15)))
        .build_coordinator()
}

fn commissioned_router_state(rejoin_pending: bool) -> PersistentSecurityState {
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = EXTENDED_PAN_ID;
    state.pan_id = PAN_ID;
    state.short_address = SHORT_ADDRESS;
    state.ieee_address = LOCAL_IEEE;
    state.channel = CHANNEL;
    state.depth = 1;
    state.parent_address = 0x0000;
    state.update_id = 0;
    state.update_id_valid = true;
    state.network_key = NETWORK_KEY;
    state.key_sequence = 0;
    state.global_counter_limit = 0x400;
    state.tclk_present = true;
    state.trust_center_address = COORDINATOR_IEEE;
    state.trust_center_link_key = [0x5A; 16];
    state.tclk_counter_limit = 0x400;
    state.rejoin_pending = rejoin_pending;
    state
}

fn commissioned_coordinator_state() -> PersistentSecurityState {
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = EXTENDED_PAN_ID;
    state.pan_id = PAN_ID;
    state.short_address = ShortAddress::COORDINATOR.0;
    state.ieee_address = LOCAL_IEEE;
    state.channel = CHANNEL;
    state.depth = 0;
    state.parent_address = 0xFFFF;
    state.update_id_valid = true;
    state.network_key = NETWORK_KEY;
    state.global_counter_limit = 0x800;
    state.tclk_counter_limit = 0x600;
    state
}

fn join_beacon() -> PanDescriptor {
    PanDescriptor {
        channel: CHANNEL,
        coord_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        superframe_spec: SuperframeSpec {
            association_permit: true,
            pan_coordinator: true,
            ..Default::default()
        },
        lqi: 220,
        security_use: false,
        zigbee_beacon: ZigbeeBeaconPayload {
            protocol_id: 0,
            stack_profile: 2,
            protocol_version: 2,
            router_capacity: true,
            device_depth: 0,
            end_device_capacity: true,
            extended_pan_id: EXTENDED_PAN_ID,
            tx_offset: [0xFF; 3],
            update_id: 0,
        },
    }
}

fn transport_key_frame() -> MacFrame {
    let mut command = [0u8; 35];
    command[0] = ApsCommandId::TransportKey as u8;
    command[1] = 0x01;
    command[2..18].copy_from_slice(&NETWORK_KEY);
    command[18] = 0;
    command[19..27].copy_from_slice(&LOCAL_IEEE);
    command[27..35].copy_from_slice(&COORDINATOR_IEEE);

    let aps_security = ApsSecurity::new();
    let transport_key = derive_key_transport_key(aps_security.default_tc_link_key());
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ..Default::default()
        },
        aps_counter: 1,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
        frame_counter: 1,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let aps_header_len = aps_header.serialize(&mut aps);
    let security_header_len = security_header.serialize(&mut aps[aps_header_len..]);
    let aad_len = aps_header_len + security_header_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = aps_security
        .encrypt(
            &authenticated_header[..aad_len],
            &command,
            &transport_key,
            &security_header,
        )
        .unwrap();
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    let aps_len = aad_len + encrypted.len();

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 0x02,
            ..Default::default()
        },
        dst_addr: ShortAddress(SHORT_ADDRESS),
        src_addr: ShortAddress::COORDINATOR,
        radius: 30,
        seq_number: 1,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    bytes[header_len..header_len + aps_len].copy_from_slice(&aps[..aps_len]);
    MacFrame::from_slice(&bytes[..header_len + aps_len]).unwrap()
}

fn basic_reset_frame() -> MacFrame {
    let zcl = ZclFrame::new_cluster_specific(
        0x42,
        CMD_RESET_TO_FACTORY_DEFAULTS,
        ClusterDirection::ClientToServer,
        true,
    );
    let mut zcl_bytes = [0u8; 16];
    let zcl_len = zcl.serialize(&mut zcl_bytes).unwrap();

    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_request: true,
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(zigbee_zcl::ClusterId::BASIC.0),
        profile_id: Some(PROFILE_HOME_AUTOMATION),
        src_endpoint: Some(1),
        aps_counter: 2,
        ..Default::default()
    };
    let mut aps = [0u8; 64];
    let aps_header_len = aps_header.serialize(&mut aps);
    aps[aps_header_len..aps_header_len + zcl_len].copy_from_slice(&zcl_bytes[..zcl_len]);
    let aps_len = aps_header_len + zcl_len;

    let nwk_header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 0x02,
            security: true,
            ..Default::default()
        },
        dst_addr: ShortAddress(SHORT_ADDRESS),
        src_addr: ShortAddress::COORDINATOR,
        radius: 5,
        seq_number: 2,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let nwk_header_len = nwk_header.serialize(&mut bytes);
    let security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: 2,
        source_address: COORDINATOR_IEEE,
        key_seq_number: 0,
    };
    let security_header_len = security_header.serialize(&mut bytes[nwk_header_len..]);
    let aad_len = nwk_header_len + security_header_len;
    let encrypted = NwkSecurity::new()
        .encrypt(
            &bytes[..aad_len],
            &aps[..aps_len],
            &NETWORK_KEY,
            &security_header,
        )
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[nwk_header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

fn secured_nwk_frame(
    frame_type: NwkFrameType,
    source_short: ShortAddress,
    source_ieee: [u8; 8],
    destination: ShortAddress,
    sequence: u8,
    frame_counter: u32,
    payload: &[u8],
) -> MacFrame {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: frame_type as u8,
            protocol_version: 0x02,
            security: true,
            ..Default::default()
        },
        dst_addr: destination,
        src_addr: source_short,
        radius: 5,
        seq_number: sequence,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    let security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: source_ieee,
        key_seq_number: 0,
    };
    let security_len = security_header.serialize(&mut bytes[header_len..]);
    let aad_len = header_len + security_len;
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], payload, &NETWORK_KEY, &security_header)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

fn secured_aps_command_frame(
    source_short: ShortAddress,
    source_ieee: [u8; 8],
    destination: ShortAddress,
    link_key: [u8; 16],
    counters: (u8, u32, u32),
    command: &[u8],
) -> MacFrame {
    let (aps_counter, aps_frame_counter, nwk_frame_counter) = counters;
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ack_request: true,
            ..Default::default()
        },
        aps_counter,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter: aps_frame_counter,
        source_address: Some(source_ieee),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let header_len = aps_header.serialize(&mut aps);
    let security_len = security_header.serialize(&mut aps[header_len..]);
    let aad_len = header_len + security_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated_header[header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(
            &authenticated_header[..aad_len],
            command,
            &link_key,
            &security_header,
        )
        .unwrap();
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    secured_nwk_frame(
        NwkFrameType::Data,
        source_short,
        source_ieee,
        destination,
        nwk_frame_counter as u8,
        nwk_frame_counter,
        &aps[..aad_len + encrypted.len()],
    )
}

fn remove_device_frame(
    child: [u8; 8],
    aps_counter: u8,
    aps_frame_counter: u32,
    nwk_frame_counter: u32,
) -> MacFrame {
    let mut command = [0u8; 9];
    command[0] = ApsCommandId::RemoveDevice as u8;
    command[1..].copy_from_slice(&child);
    secured_aps_command_frame(
        ShortAddress::COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(SHORT_ADDRESS),
        [0x5A; 16],
        (aps_counter, aps_frame_counter, nwk_frame_counter),
        &command,
    )
}

#[cfg(feature = "trust-center")]
fn update_device_frame(
    source_short: ShortAddress,
    source_ieee: [u8; 8],
    link_key: [u8; 16],
    device_address: [u8; 8],
    device_short_address: ShortAddress,
    counter: u32,
    status: ApsUpdateDeviceStatus,
) -> MacFrame {
    let mut command = [0u8; 12];
    command[0] = ApsCommandId::UpdateDevice as u8;
    command[1..9].copy_from_slice(&device_address);
    command[9..11].copy_from_slice(&device_short_address.0.to_le_bytes());
    command[11] = status as u8;
    secured_aps_command_frame(
        source_short,
        source_ieee,
        ShortAddress::COORDINATOR,
        link_key,
        (counter as u8, counter, counter),
        &command,
    )
}

fn child_leave_frame_to(
    child_short: u16,
    child_ieee: [u8; 8],
    destination: ShortAddress,
    counter: u32,
) -> MacFrame {
    let command = [
        NwkCommandId::Leave as u8,
        LeaveCommand {
            remove_children: false,
            request: false,
            rejoin: false,
        }
        .serialize(),
    ];
    secured_nwk_frame(
        NwkFrameType::Command,
        ShortAddress(child_short),
        child_ieee,
        destination,
        counter as u8,
        counter,
        &command,
    )
}

#[cfg(not(feature = "global-aps-counter"))]
fn child_leave_frame(child_short: u16, child_ieee: [u8; 8], counter: u32) -> MacFrame {
    child_leave_frame_to(
        child_short,
        child_ieee,
        ShortAddress(SHORT_ADDRESS),
        counter,
    )
}

#[cfg(not(feature = "global-aps-counter"))]
fn remove_children_frame(rejoin: bool, counter: u32) -> MacFrame {
    let command = [
        NwkCommandId::Leave as u8,
        LeaveCommand {
            remove_children: true,
            request: true,
            rejoin,
        }
        .serialize(),
    ];
    secured_nwk_frame(
        NwkFrameType::Command,
        ShortAddress::COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(SHORT_ADDRESS),
        counter as u8,
        counter,
        &command,
    )
}

fn child_conflict_frame(child_short: u16, counter: u32) -> MacFrame {
    let command = [
        NwkCommandId::NetworkStatus as u8,
        NetworkStatusCommand::ADDRESS_CONFLICT,
        child_short as u8,
        (child_short >> 8) as u8,
    ];
    secured_nwk_frame(
        NwkFrameType::Command,
        ShortAddress::COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(SHORT_ADDRESS),
        counter as u8,
        counter,
        &command,
    )
}

fn data_request(child_short: u16) -> MacCommandEvent {
    MacCommandEvent::DataRequest(MlmeDataRequestIndication {
        source_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(child_short)),
        destination_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 170,
        security_use: false,
        acked_without_frame_pending: false,
        ack_frame_pending: None,
    })
}

fn outbound_nwk_command_count(mac: &MockMac, command: NwkCommandId) -> usize {
    mac.tx_history()
        .iter()
        .filter(|record| {
            let Some((header, payload)) = decrypt_outbound_nwk(&record.payload) else {
                return false;
            };
            if header.frame_control.frame_type != NwkFrameType::Command as u8 {
                return false;
            }
            payload.first().copied() == Some(command as u8)
        })
        .count()
}

fn decrypt_outbound_nwk(frame: &MacFrame) -> Option<(NwkHeader, Vec<u8>)> {
    let bytes = frame.as_slice();
    let (header, header_len) = NwkHeader::parse(bytes)?;
    if !header.frame_control.security {
        return Some((header, bytes[header_len..].to_vec()));
    }
    let (security, security_len) = NwkSecurityHeader::parse(&bytes[header_len..])?;
    let aad_len = header_len + security_len;
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[header_len] = (aad[header_len] & !0x07) | 0x05;
    let payload =
        NwkSecurity::new().decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &security)?;
    Some((header, payload.to_vec()))
}

fn outbound_aps_ack_count(mac: &MockMac) -> usize {
    mac.tx_history()
        .iter()
        .filter(|record| {
            let Some((header, payload)) = decrypt_outbound_nwk(&record.payload) else {
                return false;
            };
            if header.frame_control.frame_type != NwkFrameType::Data as u8 {
                return false;
            }
            ApsHeader::parse(&payload).is_some_and(|(header, _)| {
                header.frame_control.frame_type == ApsFrameType::Ack as u8
            })
        })
        .count()
}

fn outbound_unacked_aps_command_counters(mac: &MockMac, command: ApsCommandId) -> Vec<u8> {
    assert!(
        outbound_aps_command_counters(mac, command, true).is_empty(),
        "outgoing security commands must not request APS ACKs"
    );
    outbound_aps_command_counters(mac, command, false)
}

fn outbound_aps_command_counters(
    mac: &MockMac,
    command: ApsCommandId,
    ack_request: bool,
) -> Vec<u8> {
    mac.tx_history()
        .iter()
        .filter_map(|record| {
            let (nwk, payload) = decrypt_outbound_nwk(&record.payload)?;
            if nwk.frame_control.frame_type != NwkFrameType::Data as u8 {
                return None;
            }
            let (header, header_len) = ApsHeader::parse(&payload)?;
            if header.frame_control.frame_type != ApsFrameType::Command as u8
                || header.frame_control.ack_request != ack_request
            {
                return None;
            }
            let command_id = if header.frame_control.security {
                let (security, security_len) = ApsSecurityHeader::parse(&payload[header_len..])?;
                let aad_len = header_len + security_len;
                let mut aad = [0u8; 32];
                aad[..aad_len].copy_from_slice(&payload[..aad_len]);
                aad[header_len] = (aad[header_len] & !0x07) | SEC_LEVEL_ENC_MIC_32;
                ApsSecurity::new()
                    .decrypt(&aad[..aad_len], &payload[aad_len..], &[0x5A; 16], &security)?
                    .first()
                    .copied()
            } else {
                payload.get(header_len).copied()
            };
            (command_id == Some(command as u8)).then_some(header.aps_counter)
        })
        .collect()
}

fn application_transport_key_frame(
    partner: [u8; 8],
    application_key: [u8; 16],
    nwk_frame_counter: u32,
) -> MacFrame {
    let mut command = [0u8; 27];
    command[0] = ApsCommandId::TransportKey as u8;
    command[1] = 0x03;
    command[2..18].copy_from_slice(&application_key);
    command[18..26].copy_from_slice(&partner);
    command[26] = 1;

    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ack_request: true,
            ..Default::default()
        },
        aps_counter: 7,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_KEY_LOAD << 3) | (1 << 5),
        frame_counter: 1,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let aps_header_len = aps_header.serialize(&mut aps);
    let security_header_len = security_header.serialize(&mut aps[aps_header_len..]);
    let aad_len = aps_header_len + security_header_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
    let key_load_key = derive_key_load_key(&[0x5A; 16]);
    let encrypted = ApsSecurity::new()
        .encrypt(
            &authenticated_header[..aad_len],
            &command,
            &key_load_key,
            &security_header,
        )
        .unwrap();
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    let aps_len = aad_len + encrypted.len();

    let nwk_header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 0x02,
            security: true,
            ..Default::default()
        },
        dst_addr: ShortAddress(SHORT_ADDRESS),
        src_addr: ShortAddress::COORDINATOR,
        radius: 5,
        seq_number: nwk_frame_counter as u8,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let nwk_header_len = nwk_header.serialize(&mut bytes);
    let nwk_security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: nwk_frame_counter,
        source_address: COORDINATOR_IEEE,
        key_seq_number: 0,
    };
    let security_header_len = nwk_security_header.serialize(&mut bytes[nwk_header_len..]);
    let nwk_aad_len = nwk_header_len + security_header_len;
    let encrypted = NwkSecurity::new()
        .encrypt(
            &bytes[..nwk_aad_len],
            &aps[..aps_len],
            &NETWORK_KEY,
            &nwk_security_header,
        )
        .unwrap();
    bytes[nwk_aad_len..nwk_aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[nwk_header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..nwk_aad_len + encrypted.len()]).unwrap()
}

/// Script a join whose Transport-Key arrives directly, in the first bounded
/// receive window after association. A fixture that models a silent channel
/// (`set_rx_delay_us(u32::MAX)`) must restore it after `initialize()`.
fn script_fresh_router_join(device: &mut ZigbeeDevice<MockMac, Router>) {
    let mac = device.bdb_mut().zdo_mut().aps_mut().nwk_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.add_beacon(join_beacon());
    mac.set_associate_response(MlmeAssociateConfirm {
        short_address: ShortAddress(SHORT_ADDRESS),
        status: AssociationStatus::Success,
    });
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: transport_key_frame(),
        security_use: false,
    });
}

fn security_store(rejoin_pending: bool) -> RamSecurityStateStore {
    let mut store = RamSecurityStateStore::new();
    store
        .store(&commissioned_router_state(rejoin_pending))
        .unwrap();
    store
}

#[derive(Debug, Default)]
struct RecordingStatus {
    events: Vec<RouterStatus>,
}

impl StatusSink for RecordingStatus {
    fn set(&mut self, status: RouterStatus) {
        self.events.push(status);
    }
}

#[derive(Debug, Default)]
struct TestSupervisor {
    heartbeats: u32,
    max_wait_ms: Option<u32>,
}

impl Supervisor for TestSupervisor {
    fn heartbeat(&mut self) {
        self.heartbeats = self.heartbeats.wrapping_add(1);
    }

    fn max_wait_ms(&self) -> Option<u32> {
        self.max_wait_ms
    }

    fn reset(&mut self) -> ! {
        panic!("unexpected supervisor reset")
    }
}

#[derive(Debug, Default)]
struct RecordingDiagnostics {
    events: Vec<DiagnosticEvent>,
}

impl Diagnostics for RecordingDiagnostics {
    fn record(&mut self, event: DiagnosticEvent) {
        self.events.push(event);
    }
}

fn persistent_child(
    ieee_address: [u8; 8],
    short_address: u16,
    rx_on_when_idle: bool,
) -> PersistentChild {
    PersistentChild {
        ieee_address,
        short_address,
        rx_on_when_idle,
        security_capable: true,
        is_router: false,
        end_device_timeout: 8,
        removal_pending: false,
        removal_attempts: 0,
        reassignment_address: None,
        departure_pending: false,
    }
}

#[derive(Debug, Default)]
struct CountingChildStore {
    table: Option<PersistentChildTable>,
    loads: u32,
    stores: u32,
}

impl CountingChildStore {
    fn with_table(table: PersistentChildTable) -> Self {
        Self {
            table: Some(table),
            loads: 0,
            stores: 0,
        }
    }
}

#[derive(Debug, Default)]
struct FaultChildStoreState {
    table: Option<PersistentChildTable>,
    store_attempts: u32,
    successful_stores: u32,
    fail_next_store: bool,
    fail_store_attempt: Option<u32>,
    /// The failing store has written its record: only the answer is lost.
    fail_after_commit: bool,
}

#[derive(Debug, Clone, Default)]
struct FaultChildStore {
    state: Rc<RefCell<FaultChildStoreState>>,
}

impl FaultChildStore {
    fn with_table(table: PersistentChildTable) -> Self {
        Self {
            state: Rc::new(RefCell::new(FaultChildStoreState {
                table: Some(table),
                ..Default::default()
            })),
        }
    }

    fn fail_next_store(&self) {
        self.state.borrow_mut().fail_next_store = true;
    }

    fn fail_store_after(&self, successful_stores_before_failure: u32) {
        let mut state = self.state.borrow_mut();
        state.fail_store_attempt = Some(
            state
                .store_attempts
                .wrapping_add(successful_stores_before_failure)
                .wrapping_add(1),
        );
    }

    /// Whether the store that `fail_store_after` announced is still to come.
    fn failure_pending(&self) -> bool {
        self.state.borrow().fail_store_attempt.is_some()
    }

    fn table(&self) -> Option<PersistentChildTable> {
        self.state.borrow().table.clone()
    }

    fn store_attempts(&self) -> u32 {
        self.state.borrow().store_attempts
    }

    fn successful_stores(&self) -> u32 {
        self.state.borrow().successful_stores
    }
}

impl ChildTableStore for FaultChildStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        Ok(self.state.borrow().table.clone())
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        table.validate()?;
        let mut state = self.state.borrow_mut();
        state.store_attempts = state.store_attempts.wrapping_add(1);
        if state.fail_next_store || state.fail_store_attempt == Some(state.store_attempts) {
            state.fail_next_store = false;
            state.fail_store_attempt = None;
            if state.fail_after_commit {
                state.table = Some(table.clone());
            }
            return Err(ChildStoreError::Hardware);
        }
        state.successful_stores = state.successful_stores.wrapping_add(1);
        state.table = Some(table.clone());
        Ok(())
    }
}

impl ChildTableStore for CountingChildStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        self.loads = self.loads.wrapping_add(1);
        Ok(self.table.clone())
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        self.stores = self.stores.wrapping_add(1);
        self.table = Some(table.clone());
        Ok(())
    }
}

#[derive(Debug, Default)]
struct FailingApsStore {
    inner: RamApsTableStore,
    fail_next_store: bool,
}

/// A transient restore failure must not turn an unread snapshot into an empty
/// successful write on the next public lifecycle call.
struct ReadFailApsStore {
    inner: RamApsTableStore,
    fail_read: bool,
}

impl ApsTableStore for ReadFailApsStore {
    fn load(
        &mut self,
    ) -> Result<Option<ApsTableSnapshot>, zigbee_runtime::aps_table_store::ApsTableStoreError> {
        if core::mem::take(&mut self.fail_read) {
            return Err(zigbee_runtime::aps_table_store::ApsTableStoreError::Hardware);
        }
        self.inner.load()
    }

    fn store(
        &mut self,
        snapshot: &ApsTableSnapshot,
    ) -> Result<(), zigbee_runtime::aps_table_store::ApsTableStoreError> {
        self.inner.store(snapshot)
    }
}

fn binding_request_indication(unbind: bool, frame_counter: u32) -> McpsDataIndication {
    binding_request_with_security(unbind, frame_counter, false)
}

fn binding_request_with_security(
    unbind: bool,
    frame_counter: u32,
    aps_secured: bool,
) -> McpsDataIndication {
    binding_request(unbind, frame_counter, aps_secured, 1, (COORDINATOR_IEEE, 1))
}

fn binding_request(
    unbind: bool,
    frame_counter: u32,
    aps_secured: bool,
    src_endpoint: u8,
    (dst, dst_endpoint): ([u8; 8], u8),
) -> McpsDataIndication {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ack_request: true,
            security: aps_secured,
            ..Default::default()
        },
        dst_endpoint: Some(0),
        group_address: None,
        cluster_id: Some(if unbind { 0x0022 } else { 0x0021 }),
        profile_id: Some(0),
        src_endpoint: Some(0),
        aps_counter: frame_counter as u8,
        extended_header: None,
    };
    let mut aps = [0; 96];
    let n = header.serialize(&mut aps);
    let mut command = vec![9];
    command.extend_from_slice(&LOCAL_IEEE);
    command.push(src_endpoint);
    command.extend_from_slice(&0x0006u16.to_le_bytes());
    command.push(3); // IEEE destination + endpoint
    command.extend_from_slice(&dst);
    command.push(dst_endpoint);
    let len = if aps_secured {
        let security_header = ApsSecurityHeader {
            security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
            frame_counter,
            source_address: Some(COORDINATOR_IEEE),
            key_seq_number: None,
        };
        let aad_len = n + security_header.serialize(&mut aps[n..]);
        let mut aad = aps;
        aad[n] |= SEC_LEVEL_ENC_MIC_32;
        let encrypted = ApsSecurity::new()
            .encrypt(&aad[..aad_len], &command, &[0x5A; 16], &security_header)
            .unwrap();
        aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
        aad_len + encrypted.len()
    } else {
        aps[n..n + command.len()].copy_from_slice(&command);
        n + command.len()
    };
    McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: secured_nwk_frame(
            NwkFrameType::Data,
            ShortAddress::COORDINATOR,
            COORDINATOR_IEEE,
            ShortAddress(SHORT_ADDRESS),
            frame_counter as u8,
            frame_counter,
            &aps[..len],
        ),
        security_use: false,
    }
}

fn binding_responses(mac: &MockMac, unbind: bool) -> Vec<Vec<u8>> {
    mac.tx_history()
        .iter()
        .filter_map(|tx| {
            let (_, payload) = decrypt_outbound_nwk(&tx.payload)?;
            let (header, n) = ApsHeader::parse(&payload)?;
            (header.cluster_id == Some(if unbind { 0x8022 } else { 0x8021 }))
                .then(|| payload[n..].to_vec())
        })
        .collect()
}

/// A unicast APS request of the coordinator without APS security.
fn coordinator_request(
    endpoint: u8,
    profile_id: u16,
    cluster_id: u16,
    counter: u32,
    asdu: &[u8],
) -> McpsDataIndication {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(endpoint),
        cluster_id: Some(cluster_id),
        profile_id: Some(profile_id),
        src_endpoint: Some(endpoint),
        aps_counter: counter as u8,
        ..Default::default()
    };
    let mut aps = [0; 96];
    let n = header.serialize(&mut aps);
    aps[n..n + asdu.len()].copy_from_slice(asdu);
    McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: secured_nwk_frame(
            NwkFrameType::Data,
            ShortAddress::COORDINATOR,
            COORDINATOR_IEEE,
            ShortAddress(SHORT_ADDRESS),
            counter as u8,
            counter,
            &aps[..n + asdu.len()],
        ),
        security_use: false,
    }
}

fn outbound_asdus(mac: &MockMac, cluster_id: u16) -> Vec<Vec<u8>> {
    mac.tx_history()
        .iter()
        .filter_map(|tx| {
            let (_, payload) = decrypt_outbound_nwk(&tx.payload)?;
            let (header, n) = ApsHeader::parse(&payload)?;
            (header.frame_control.frame_type == ApsFrameType::Data as u8
                && header.cluster_id == Some(cluster_id))
            .then(|| payload[n..].to_vec())
        })
        .collect()
}

/// `Mgmt_NWK_Update_req` for energy scans (R22 2.4.3.3.9) in the running
/// product: every report comes, a request in the pause is refused, and the
/// next one after it is served. Afterwards the router can idle again.
#[test]
fn requested_energy_scans_are_reported_and_leave_the_router_idle() {
    const UPDATE_REQ: u16 = 0x0038;
    const UPDATE_RSP: u16 = 0x8038;
    const TABLE_FULL: u8 = 0x8C;
    let mut p = profile();
    let mut device = parent_device(&mut p);
    for (channel, energy) in [(11, 90), (15, 20)] {
        device.mac_mut().add_energy(EdValue { channel, energy });
    }
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();

    macro_rules! run_while {
        ($device:ident, $condition:expr) => {{
            let mac = app.node_mut().device_mut().mac_mut();
            mac.set_rx_delay_us(u32::MAX);
            let mut steps = 0;
            while {
                let $device = app.node().device();
                $condition
            } {
                block_on(app.step()).unwrap();
                steps += 1;
                assert!(steps < 1_000, "it never ends");
            }
        }};
    }
    macro_rules! request {
        ($tsn:expr) => {{
            let mac = app.node_mut().device_mut().mac_mut();
            mac.set_rx_delay_us(0);
            // Two scans of the channels 11 and 15.
            let request = [$tsn, 0x00, 0x88, 0x00, 0x00, 3, 2];
            let counter = 100 + u32::from($tsn);
            mac.enqueue_rx(coordinator_request(0, 0, UPDATE_REQ, counter, &request));
            block_on(app.step()).unwrap();
        }};
    }
    run_while!(device, device.has_timed_work());
    for tsn in [1, 3] {
        app.node_mut().device_mut().mac_mut().clear_tx_history();
        request!(tsn);
        run_while!(device, device.bdb().zdo().energy_scan_active());
        request!(tsn + 1);
        run_while!(device, device.has_timed_work());

        // Nobody acknowledges the answers: each is repeated.
        let mut answers = Vec::new();
        for tx in app.node().device().mac().tx_history() {
            let (header, payload) = decrypt_outbound_nwk(&tx.payload).unwrap();
            if header.frame_control.frame_type != NwkFrameType::Data as u8 {
                continue;
            }
            let (header, n) = ApsHeader::parse(&payload).unwrap();
            let answer = (header.aps_counter, payload[n..].to_vec());
            if header.cluster_id == Some(UPDATE_RSP) && !answers.contains(&answer) {
                answers.push(answer);
            }
        }
        let answers: Vec<_> = answers.into_iter().map(|(_, asdu)| asdu).collect();
        let report = [tsn, 0, 0x00, 0x88, 0, 0, 0, 0, 0, 0, 2, 90, 20].to_vec();
        let refused = [tsn + 1, TABLE_FULL, 0, 0, 0, 0, 0, 0, 0, 0, 0].to_vec();
        assert_eq!(answers, [report.clone(), report, refused]);

        // The pause.
        for _ in 0..6 {
            let mac = app.node_mut().device_mut().mac_mut();
            block_on(mac.delay_micros(1_000_000));
            block_on(app.step()).unwrap();
        }
    }
}

/// The target half of Finding & Binding (BDB 8.6) as an initiator sees it.
/// Routers have it without the `finding-binding` initiator.
#[test]
fn a_router_is_a_finding_and_binding_target() {
    const IDENTIFY: u16 = 0x0003;
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(binding_store(false)),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();

    for (counter, target) in [(100, false), (102, true)] {
        if target {
            let device = app.node_mut().device_mut();
            device.mac_mut().set_rx_delay_us(u32::MAX);
            block_on(device.bdb_mut().finding_binding_target(1)).unwrap();
            block_on(app.step()).unwrap();
            assert!(app.node().device().is_identifying(1));
        }
        let mac = app.node_mut().device_mut().mac_mut();
        mac.clear_tx_history();
        mac.set_rx_delay_us(0);
        let request = [0x01, counter as u8, 0x01];
        mac.enqueue_rx(coordinator_request(
            1,
            PROFILE_HOME_AUTOMATION,
            IDENTIFY,
            counter,
            &request,
        ));
        block_on(app.step()).unwrap();
        let query_responses = outbound_asdus(app.node().device().mac(), IDENTIFY)
            .iter()
            .filter(|zcl| zcl[0] & 0x03 == 0x01 && zcl[1..3] == [counter as u8, 0x00])
            .count();
        assert_eq!(query_responses, usize::from(target), "target: {target}");
    }

    // The initiator then reads the clusters it binds to.
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    let [low, high] = SHORT_ADDRESS.to_le_bytes();
    mac.enqueue_rx(coordinator_request(0, 0, 0x0004, 103, &[7, low, high, 1]));
    block_on(app.step()).unwrap();
    let descriptors = outbound_asdus(app.node().device().mac(), 0x8004);
    assert_eq!(descriptors.len(), 1);
    assert_eq!(descriptors[0][..2], [7, 0x00]);
}

// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn bind_store_failure_holds_response_ack_and_replay_across_reboot() {
    for aps_secured in [false, true] {
        assert_bind_store_failure_recovers_after_reboot(aps_secured);
    }
}

#[cfg(not(feature = "global-aps-counter"))]
fn assert_bind_store_failure_recovers_after_reboot(aps_secured: bool) {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(FailingApsStore {
            inner: RamApsTableStore::new(),
            fail_next_store: true,
        }),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(binding_request_with_security(false, 100, aps_secured));
    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::ApsTables(_))
    ));
    assert_eq!(app.node().device().aps().binding_table().len(), 1);
    assert!(
        binding_responses(app.node().device().mac(), false).is_empty(),
        "Bind SUCCESS must not escape a failed snapshot commit"
    );
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    let aps_store = core::mem::take(&mut app.aps_tables_mut().store_mut().inner);
    drop(app);
    assert_eq!(nwk_replay_count(&mut security), 0);
    security
        .visit_replay_counters(&mut |_| panic!("a replay floor escaped the failed snapshot"))
        .unwrap();

    // Power loss before persistence: exactly the same authenticated request
    // remains acceptable, and the new response describes a durable binding.
    let mut reboot_profile = profile();
    let mut reboot_device = parent_device(&mut reboot_profile);
    let mut reboot = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut reboot_device, &mut security, &mut reboot_profile),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(reboot.initialize()).unwrap();
    let mac = reboot.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(binding_request_with_security(false, 100, aps_secured));
    block_on(reboot.step()).unwrap();
    assert_eq!(reboot.node().device().aps().binding_table().len(), 1);
    assert_eq!(
        reboot
            .aps_tables_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .bindings()
            .len(),
        1
    );
    assert_eq!(
        binding_responses(reboot.node().device().mac(), false),
        vec![vec![9, 0]]
    );
    assert_eq!(outbound_aps_ack_count(reboot.node().device().mac()), 1);
    assert!(
        reboot
            .node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .security()
            .has_frame_counter_for_key(&COORDINATOR_IEEE, 0),
        "the accepted request's NWK floor is held in RAM"
    );
    drop(reboot);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

#[test]
fn failed_initial_aps_restore_blocks_step_and_can_be_retried() {
    let mut bindings = BindingTable::new();
    bindings
        .add(BindingEntry::unicast(LOCAL_IEEE, 1, 6, COORDINATOR_IEEE, 1))
        .unwrap();
    let snapshot =
        ApsTableSnapshot::capture(EXTENDED_PAN_ID, &bindings, &GroupTable::new()).unwrap();
    let mut stored = RamApsTableStore::new();
    stored.store(&snapshot).unwrap();
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(ReadFailApsStore {
            inner: stored,
            fail_read: true,
        }),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    assert!(matches!(
        block_on(app.initialize()),
        Err(RouterAppError::ApsTables(_))
    ));
    assert!(app.node().device().is_joined());
    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::NotInitialized)
    ));
    assert_eq!(
        app.aps_tables_mut()
            .store_mut()
            .inner
            .load()
            .unwrap()
            .unwrap()
            .bindings()
            .len(),
        1
    );
    block_on(app.initialize()).unwrap();
    assert_eq!(app.node().device().aps().binding_table().len(), 1);
    block_on(app.step()).unwrap();
    assert_eq!(
        app.aps_tables_mut()
            .store_mut()
            .inner
            .load()
            .unwrap()
            .unwrap()
            .bindings()
            .len(),
        1
    );
}

fn binding_store(present: bool) -> RamApsTableStore {
    let mut bindings = BindingTable::new();
    if present {
        bindings
            .add(BindingEntry::unicast(LOCAL_IEEE, 1, 6, COORDINATOR_IEEE, 1))
            .unwrap();
    }
    let mut store = RamApsTableStore::new();
    store
        .store(&ApsTableSnapshot::capture(EXTENDED_PAN_ID, &bindings, &GroupTable::new()).unwrap())
        .unwrap();
    store
}

// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn secured_bind_and_unbind_retry_each_durable_boundary_without_reapplying() {
    use zigbee_runtime::binding_persistence::BindingPersistenceError;

    for unbind in [false, true] {
        // 0: APS-table snapshot failure, 2: APS replay-floor failure. The
        // former NWK replay-floor boundary (1) no longer exists: incoming NWK
        // floors are RAM-only and cannot fail durably.
        for failure in [0, 2] {
            let mut p = profile();
            let mut device = parent_device(&mut p);
            let mut security = FailingApsReplayStore {
                inner: security_store(false),
                fail_next_aps_replay: failure == 2,
                ..Default::default()
            };
            let mut app = ParentRouterApp::new_with_aps_tables(
                ZigbeeNode::new(&mut device, &mut security, &mut p),
                PersistentChildren::new(CountingChildStore::default()),
                PersistentApsTables::new(FailingApsStore {
                    inner: binding_store(unbind),
                    fail_next_store: failure == 0,
                }),
                &POLICY,
                RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
            )
            .unwrap()
            .with_test_gp_store();
            block_on(app.initialize()).unwrap();
            let mac = app.node_mut().device_mut().mac_mut();
            mac.clear_tx_history();
            mac.set_rx_delay_us(0);
            mac.enqueue_rx(binding_request_with_security(unbind, 100, true));
            let result = block_on(app.step());
            if failure == 0 {
                assert!(matches!(result, Err(RouterAppError::ApsTables(_))));
            } else {
                assert!(
                    matches!(
                        result,
                        Err(RouterAppError::Binding(BindingPersistenceError::Security(
                            SecurityStoreError::Hardware
                        )))
                    ),
                    "{result:?}"
                );
            }
            assert!(app.node().device().binding_persistence_pending());
            assert!(app.node().device().aps().pending_data_replay().is_some());
            if failure == 0 {
                assert_eq!(
                    block_on(app.node_mut().complete_binding_persistence()),
                    Err(BindingPersistenceError::SnapshotRequired)
                );
            }
            assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
            assert!(binding_responses(app.node().device().mac(), unbind).is_empty());
            let durable_len = app
                .aps_tables_mut()
                .store_mut()
                .inner
                .load()
                .unwrap()
                .unwrap()
                .bindings()
                .len();
            assert_eq!(
                durable_len,
                usize::from(if failure == 0 { unbind } else { !unbind })
            );
            let (_, store) = app.node_mut().device_and_security_store_mut();
            let mut floors = Vec::new();
            store
                .visit_replay_counters(&mut |floor| floors.push(floor))
                .unwrap();
            assert!(floors.is_empty(), "{floors:?}");

            // Even a caller bypassing app.step cannot overwrite the held
            // request with another receive while persistence is pending.
            let next = binding_request_with_security(!unbind, 101, true);
            assert!(matches!(
                block_on(app.node_mut().process_incoming_deferred_reset(&next)),
                Err(zigbee_runtime::node::NodeError::Persistence(
                    SecurityStoreError::Full
                ))
            ));
            assert!(matches!(
                block_on(app.node_mut().tick_steering(1)),
                Err(zigbee_runtime::node::NodeError::Persistence(
                    SecurityStoreError::Full
                ))
            ));
            app.node_mut()
                .device_mut()
                .mac_mut()
                .set_rx_delay_us(u32::MAX);
            block_on(app.step()).unwrap();
            assert!(!app.node().device().binding_persistence_pending());
            assert_eq!(
                app.aps_tables_mut()
                    .store_mut()
                    .inner
                    .load()
                    .unwrap()
                    .unwrap()
                    .bindings()
                    .len(),
                usize::from(!unbind)
            );
            assert_eq!(
                binding_responses(app.node().device().mac(), unbind),
                vec![vec![9, 0]]
            );
            let frames: Vec<_> = app
                .node()
                .device()
                .mac()
                .tx_history()
                .iter()
                .filter_map(|tx| {
                    let (_, payload) = decrypt_outbound_nwk(&tx.payload)?;
                    ApsHeader::parse(&payload).map(|(header, _)| header)
                })
                .collect();
            let ack = frames
                .iter()
                .position(|header| header.frame_control.frame_type == ApsFrameType::Ack as u8)
                .unwrap();
            let response = frames
                .iter()
                .position(|header| header.cluster_id == Some(if unbind { 0x8022 } else { 0x8021 }))
                .unwrap();
            assert!(ack < response);
            let (_, store) = app.node_mut().device_and_security_store_mut();
            floors.clear();
            store
                .visit_replay_counters(&mut |floor| floors.push(floor))
                .unwrap();
            assert_eq!(floors.len(), 1, "{floors:?}");
            assert!(matches!(floors[0], PersistentReplayCounter::Aps(_)));
        }
    }
}

/// A Bind_rsp (or the APS ACK before it) that cannot be sent used to fail
/// every step: routers reset, an NCP handled no received frame.
#[test]
fn an_undeliverable_binding_response_is_given_up_and_the_next_request_served() {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(binding_store(true)),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    mac.set_tx_failures(100);
    mac.enqueue_rx(binding_request_indication(true, 100));
    block_on(app.step()).unwrap();
    assert!(!app.node().device().binding_persistence_pending());
    assert!(
        app.aps_tables_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .bindings()
            .is_empty(),
        "the binding itself is durable"
    );
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    assert!(binding_responses(app.node().device().mac(), true).is_empty());

    // Given up for good: with the air clear again, nothing old is sent.
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_tx_failures(0);
    mac.set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    assert!(binding_responses(app.node().device().mac(), true).is_empty());

    // The next request is received and answered; one lost ACK is repeated.
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.set_tx_failures(1);
    mac.enqueue_rx(binding_request_indication(false, 101));
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 1);
    assert_eq!(
        binding_responses(app.node().device().mac(), false),
        vec![vec![9, 0]]
    );
}

/// The ACK and the response each have their own attempts, and the ACK slot is
/// only the binding's when it holds the ACK of its request.
#[test]
fn a_lost_binding_ack_leaves_the_response_its_attempts() {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(binding_store(true)),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    // Every attempt at the ACK, and all but the last one at the response.
    mac.set_tx_failures(3 + 2);
    mac.enqueue_rx(binding_request_indication(true, 100));
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    assert_eq!(
        binding_responses(app.node().device().mac(), true),
        vec![vec![9, 0]]
    );

    // A repetition of that request is acknowledged again: that ACK gets lost
    // and stays queued. The next request asks for none, so the binding leaves
    // the old one alone, and all attempts are the response's.
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_tx_failures(100);
    mac.enqueue_rx(binding_request_indication(true, 100 + 256));
    block_on(app.step()).unwrap();
    let mut bind = vec![9];
    bind.extend_from_slice(&LOCAL_IEEE);
    bind.extend_from_slice(&[1, 0x06, 0x00, 3]);
    bind.extend_from_slice(&COORDINATOR_IEEE);
    bind.push(1);
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_tx_failures(2);
    mac.enqueue_rx(coordinator_request(0, 0, 0x0021, 101 + 256, &bind));
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    assert_eq!(
        binding_responses(app.node().device().mac(), false),
        vec![vec![9, 0]]
    );
}

/// An error that is still there after the reset comes back at every boot: the
/// pause bounds the flash writes and network resumes that costs.
#[test]
fn a_fatal_error_resets_after_a_pause_without_acknowledging_children() {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let supervisor = TestSupervisor {
        max_wait_ms: Some(500),
        ..Default::default()
    };
    let mut app = ParentRouterApp::new(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(RecordingStatus::default(), supervisor, NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    let receiver_on = |mac: &MockMac| {
        block_on(mac.mlme_get(zigbee_mac::PibAttribute::MacRxOnWhenIdle)).unwrap()
            == zigbee_mac::PibValue::Bool(true)
    };
    assert!(receiver_on(app.node().device().mac()));
    let before = app.node().device().mac().monotonic_micros();
    let heartbeats = app.parts_mut().supervisor.heartbeats;

    let reset = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        block_on(app.fatal(RouterAppError::NotInitialized));
    }));
    assert_eq!(
        reset.unwrap_err().downcast_ref::<&str>(),
        Some(&"unexpected supervisor reset")
    );
    let mac = app.node().device().mac();
    assert_eq!(mac.monotonic_micros().wrapping_sub(before), 30_000_000);
    assert!(!receiver_on(mac));
    let parts = app.parts_mut();
    // At least one per interval the watchdog allows.
    assert!(parts.supervisor.heartbeats - heartbeats >= 60);
    assert!(matches!(
        parts.status.events.last(),
        Some(RouterStatus::Fault { .. })
    ));
}

/// A receiver that does not start once is started again by the next step; it
/// used to reset the router. One that never starts still ends in an error.
#[test]
fn single_receive_failures_do_not_end_a_step() {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    // The mock reports an error for a window that should deliver a frame
    // (delay 0) and has none.
    for _ in 0..3 {
        for delay in [0, 0, 0, 0, 0, 0, 0, u32::MAX] {
            let mac = app.node_mut().device_mut().mac_mut();
            mac.set_rx_delay_us(delay);
            block_on(app.step()).unwrap();
        }
    }
    app.node_mut().device_mut().mac_mut().set_rx_delay_us(0);
    for _ in 0..7 {
        block_on(app.step()).unwrap();
    }
    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::Mac(zigbee_mac::MacError::Other))
    ));
}

/// A Bind_req the binding store cannot take (the Green Power endpoint, a
/// destination that is no device) is refused. Accepted, it failed to persist
/// and reset the router, again for every repetition.
#[test]
fn a_bind_the_store_cannot_take_is_refused_and_the_router_goes_on() {
    let mut p = profile();
    let mut device = parent_device(&mut p);
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut p),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(binding_store(false)),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.node_mut().device_mut().mac_mut().set_rx_delay_us(0);
    let good = (1, (COORDINATOR_IEEE, 1), 0x00);
    for (i, (src_endpoint, dst, status)) in [
        (242, (COORDINATOR_IEEE, 242), 0x82),
        (1, (COORDINATOR_IEEE, 242), 0x82),
        (1, ([0xFF; 8], 1), 0x84),
        (1, ([0x00; 8], 1), 0x84),
        good,
    ]
    .into_iter()
    .enumerate()
    {
        let mac = app.node_mut().device_mut().mac_mut();
        mac.clear_tx_history();
        let counter = 100 + i as u32;
        mac.enqueue_rx(binding_request(false, counter, false, src_endpoint, dst));
        block_on(app.step()).unwrap();
        assert_eq!(
            binding_responses(app.node().device().mac(), false),
            vec![vec![9, status]],
            "endpoint {src_endpoint} to {dst:02X?}"
        );
    }
    let stored = app.aps_tables_mut().store_mut().load().unwrap().unwrap();
    assert_eq!(
        stored.bindings().entries(),
        [BindingEntry::unicast(LOCAL_IEEE, 1, 6, COORDINATOR_IEEE, 1)]
    );
}

impl ApsTableStore for FailingApsStore {
    fn load(
        &mut self,
    ) -> Result<Option<ApsTableSnapshot>, zigbee_runtime::aps_table_store::ApsTableStoreError> {
        self.inner.load()
    }

    fn store(
        &mut self,
        tables: &ApsTableSnapshot,
    ) -> Result<(), zigbee_runtime::aps_table_store::ApsTableStoreError> {
        if self.fail_next_store {
            self.fail_next_store = false;
            return Err(zigbee_runtime::aps_table_store::ApsTableStoreError::Hardware);
        }
        self.inner.store(tables)
    }
}

#[derive(Default)]
struct FailingApsReplayStore {
    inner: RamSecurityStateStore,
    fail_next_aps_replay: bool,
    fail_next_tombstone: bool,
    fail_replay_visit: Option<Rc<Cell<bool>>>,
}

impl SecurityStateStore for FailingApsReplayStore {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        self.inner.load()
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.inner.store(state)
    }

    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        if self
            .fail_replay_visit
            .as_ref()
            .is_some_and(|fail| fail.get())
        {
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.visit_replay_counters(visitor)
    }

    fn commit_replay_counter(
        &mut self,
        replay: PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        if self.fail_next_aps_replay && matches!(replay, PersistentReplayCounter::Aps(_)) {
            self.fail_next_aps_replay = false;
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.commit_replay_counter(replay)
    }

    fn tombstone_replay_counters(
        &mut self,
        tombstone: zigbee_runtime::security_store::ReplayCounterTombstone,
    ) -> Result<(), SecurityStoreError> {
        if self.fail_next_tombstone {
            self.fail_next_tombstone = false;
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.tombstone_replay_counters(tombstone)
    }
}

#[cfg(feature = "trust-center")]
#[derive(Debug, Default)]
struct FaultTrustCenterStoreState {
    state: Option<PersistentTrustCenterState>,
    store_attempts: u32,
    fail_next_store: bool,
    /// Fail the store of a state that no longer has this device.
    fail_without: Option<[u8; 8]>,
}

#[cfg(feature = "trust-center")]
#[derive(Debug, Clone, Default)]
struct FaultTrustCenterStore {
    state: Rc<RefCell<FaultTrustCenterStoreState>>,
}

#[cfg(feature = "trust-center")]
impl FaultTrustCenterStore {
    fn fail_next_store(&self) {
        self.state.borrow_mut().fail_next_store = true;
    }

    fn state(&self) -> Option<PersistentTrustCenterState> {
        self.state.borrow().state.clone()
    }

    fn store_attempts(&self) -> u32 {
        self.state.borrow().store_attempts
    }

    /// The journal lost its state: the next load finds none.
    #[cfg(feature = "idle-maintenance")]
    fn forget(&self) {
        self.state.borrow_mut().state = None;
    }
}

#[cfg(feature = "trust-center")]
impl TrustCenterDeviceStore for FaultTrustCenterStore {
    fn load_into(
        &mut self,
        state: &mut PersistentTrustCenterState,
    ) -> Result<bool, TrustCenterStoreError> {
        match &self.state.borrow().state {
            Some(stored) => {
                state.copy_from(stored);
                Ok(true)
            }
            None => Ok(false),
        }
    }

    fn store(&mut self, state: &PersistentTrustCenterState) -> Result<(), TrustCenterStoreError> {
        state.validate()?;
        let mut fault = self.state.borrow_mut();
        fault.store_attempts = fault.store_attempts.wrapping_add(1);
        let removed = |address: &[u8; 8]| state.device(address).is_none();
        if fault
            .fail_without
            .take_if(|address| removed(address))
            .is_some()
        {
            return Err(TrustCenterStoreError::Hardware);
        }
        if fault.fail_next_store {
            fault.fail_next_store = false;
            return Err(TrustCenterStoreError::Hardware);
        }
        fault.state = Some(state.clone());
        Ok(())
    }

    fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
        self.state.borrow_mut().state = None;
        Ok(())
    }
}

fn aps_replay_count(store: &mut impl SecurityStateStore) -> usize {
    let mut count = 0;
    store
        .visit_replay_counters(&mut |replay| {
            if matches!(replay, PersistentReplayCounter::Aps(_)) {
                count += 1;
            }
        })
        .unwrap();
    count
}

/// Incoming NWK replay floors are RAM-only. The RAM test store records
/// anything committed, so a non-zero count means the runtime wrote one.
fn nwk_replay_count(store: &mut impl SecurityStateStore) -> usize {
    let mut count = 0;
    store
        .visit_replay_counters(&mut |replay| {
            if matches!(replay, PersistentReplayCounter::Nwk(_)) {
                count += 1;
            }
        })
        .unwrap();
    count
}

fn nwk_replay_sources(store: &mut impl SecurityStateStore) -> Vec<[u8; 8]> {
    let mut sources = Vec::new();
    store
        .visit_replay_counters(&mut |replay| {
            if let PersistentReplayCounter::Nwk(replay) = replay {
                sources.push(replay.source);
            }
        })
        .unwrap();
    sources
}

fn replay_counters(store: &mut impl SecurityStateStore) -> Vec<PersistentReplayCounter> {
    let mut replays = Vec::new();
    store
        .visit_replay_counters(&mut |replay| replays.push(replay))
        .unwrap();
    replays
}

static RELAY_OBSERVER_COUNTS: Mutex<(u32, u32, u32)> = Mutex::new((0, 0, 0));

struct RelayMetricsObserver;

impl RouterObserver<MockMac, RelayRouter> for RelayMetricsObserver {
    fn on_commissioning_attempt(
        _device: &ZigbeeDevice<MockMac, RelayRouter>,
        _attempt: u32,
        _started_us: u32,
    ) {
        RELAY_OBSERVER_COUNTS.lock().unwrap().0 += 1;
    }

    fn on_network_ready(_device: &ZigbeeDevice<MockMac, RelayRouter>) {
        RELAY_OBSERVER_COUNTS.lock().unwrap().1 += 1;
    }

    fn on_before_receive(_device: &ZigbeeDevice<MockMac, RelayRouter>, _timeout_us: u32) {
        RELAY_OBSERVER_COUNTS.lock().unwrap().2 += 1;
    }
}

static PARENT_ORDER: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
static URGENT_RESET_ORDER: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());

#[derive(Debug)]
struct OrderedChildStore {
    inner: CountingChildStore,
}

impl ChildTableStore for OrderedChildStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        PARENT_ORDER.lock().unwrap().push("restore");
        self.inner.load()
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        self.inner.store(table)
    }
}

struct ParentOrderingObserver;

impl RouterObserver<MockMac, Router> for ParentOrderingObserver {
    fn on_before_receive(_device: &ZigbeeDevice<MockMac, Router>, _timeout_us: u32) {
        PARENT_ORDER.lock().unwrap().push("receive");
    }
}

#[derive(Debug, Default)]
struct OrderedResetSecurityStore {
    state: Option<PersistentSecurityState>,
}

impl SecurityStateStore for OrderedResetSecurityStore {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        Ok(self.state)
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        if !state.commissioned {
            URGENT_RESET_ORDER.lock().unwrap().push("security-reset");
        }
        self.state = Some(*state);
        Ok(())
    }
}

#[derive(Debug, Default)]
struct OrderedResetChildStore {
    table: Option<PersistentChildTable>,
}

impl ChildTableStore for OrderedResetChildStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        Ok(self.table.clone())
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        if table.is_empty() {
            URGENT_RESET_ORDER.lock().unwrap().push("child-clear");
        }
        self.table = Some(table.clone());
        Ok(())
    }
}

struct UrgentResetObserver;

impl RouterObserver<MockMac, Router> for UrgentResetObserver {
    fn on_commissioning_attempt(
        _device: &ZigbeeDevice<MockMac, Router>,
        _attempt: u32,
        _started_us: u32,
    ) {
        URGENT_RESET_ORDER.lock().unwrap().push("start");
    }

    fn on_urgent_factory_reset_result(
        _device: &ZigbeeDevice<MockMac, Router>,
        result: Result<(), RouterAppError>,
    ) {
        URGENT_RESET_ORDER.lock().unwrap().push(if result.is_ok() {
            "reset-observer"
        } else {
            "reset-error"
        });
    }
}

#[test]
fn relay_is_zero_child_forwarding_frontend_with_bounded_receive_and_static_observer() {
    assert_eq!(size_of::<NoChildren>(), 0);
    *RELAY_OBSERVER_COUNTS.lock().unwrap() = (0, 0, 0);

    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::<_, _, _, _, _, _, RelayMetricsObserver>::new_observed(
        node, NoChildren, &POLICY, parts,
    )
    .unwrap()
    .with_test_gp_store();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::NotInitialized)
    ));
    block_on(app.initialize()).unwrap();
    assert_eq!(
        block_on(app.initialize()),
        Err(RouterAppError::AlreadyInitialized)
    );
    assert!(app.node().device().is_joined());
    assert_eq!(app.node().device().device_type(), DeviceType::Router);
    assert_eq!(*RELAY_OBSERVER_COUNTS.lock().unwrap(), (1, 1, 0));

    let before = app.node().device().mac().monotonic_micros();
    let events = block_on(app.step()).unwrap();
    let after = app.node().device().mac().monotonic_micros();
    assert!(events.is_empty());
    assert_eq!(after.wrapping_sub(before), POLICY.max_receive_slice_us);
    assert_eq!(*RELAY_OBSERVER_COUNTS.lock().unwrap(), (1, 1, 1));
    assert!(app.parts().status.events.iter().any(|status| matches!(
        status,
        RouterStatus::Online {
            archetype: NodeArchetype::RelayRouter,
            ..
        }
    )));
    assert!(app.parts().supervisor.heartbeats >= 2);
}

#[test]
fn always_on_end_device_is_a_non_routing_rx_on_leaf_with_reset_and_rejoin_lifecycle() {
    let mut profile = profile();
    let mut device = always_on_end_device(&mut profile);
    assert_eq!(device.device_type(), DeviceType::EndDevice);
    assert!(!device.is_sleepy());
    assert!(
        device.rx_on_when_idle(),
        "PowerMode::AlwaysOn must advertise macRxOnWhenIdle"
    );

    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = AlwaysOnEndDeviceApp::new(node, &POLICY, parts).unwrap();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    assert_eq!(app.node().device().device_type(), DeviceType::EndDevice);
    assert!(app.node().device().rx_on_when_idle());
    assert!(app.parts().status.events.iter().any(|status| matches!(
        status,
        RouterStatus::Online {
            archetype: NodeArchetype::AlwaysOnEndDevice,
            ..
        }
    )));

    block_on(app.urgent_factory_reset_and_recommission()).unwrap();
    assert!(!app.node().device().is_joined());
    assert!(
        !app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned
    );

    block_on(app.step()).unwrap();
    assert_eq!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::CommissioningAttempt { .. }))
            .count(),
        2,
        "the frontend must restart Network Steering after a local reset"
    );
}

#[test]
fn always_on_end_device_keeps_a_persisted_secure_rejoin_pending() {
    let mut profile = profile();
    let mut device = always_on_end_device(&mut profile);
    let mut security = security_store(true);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = AlwaysOnEndDeviceApp::new(node, &REJOIN_POLICY, parts).unwrap();

    block_on(app.initialize()).unwrap();
    assert!(!app.node().device().is_joined());
    assert!(app.node().device().secure_rejoin_pending());
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| { matches!(event, DiagnosticEvent::SecureRejoinPending { failures: 1 }) })
    );
}

#[test]
fn public_frontends_reject_role_mismatches_and_sleepy_routing_devices() {
    {
        let mut profile = profile();
        let mut device = coordinator_device(&mut profile);
        let mut security = RamSecurityStateStore::new();
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let result = ParentRouterApp::<_, _, _, _, _, _, _, NoObserver>::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        );
        assert!(matches!(
            result,
            Err(RouterAppError::WrongDeviceType {
                expected: DeviceType::Router,
                actual: DeviceType::Coordinator,
            })
        ));
    }

    {
        let mut profile = profile();
        let mac = MockMac::new(LOCAL_IEEE);
        let mut device = ZigbeeDevice::builder(mac)
            .power_mode(PowerMode::Sleepy {
                poll_interval_ms: 1_000,
                wake_duration_ms: 100,
            })
            .endpoint(
                profile.endpoint(),
                profile.profile_id(),
                profile.device_id(),
                |endpoint| profile.configure_endpoint(endpoint),
            )
            .build_relay();
        let mut security = RamSecurityStateStore::new();
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let result = RelayRouterApp::<_, _, _, _, _, _, NoObserver>::new(
            node,
            NoChildren,
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        );
        assert!(matches!(result, Err(RouterAppError::NotAlwaysOnDevice)));
    }
}

#[test]
fn always_on_end_device_rejects_sleepy_leaf_construction() {
    let mut profile = profile();
    let mut device = ZigbeeDevice::builder(MockMac::new(LOCAL_IEEE))
        .power_mode(PowerMode::Sleepy {
            poll_interval_ms: 1_000,
            wake_duration_ms: 100,
        })
        .device_type(DeviceType::EndDevice)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build();
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let result = AlwaysOnEndDeviceApp::new(
        node,
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    );
    assert!(matches!(result, Err(RouterAppError::NotAlwaysOnDevice)));
}

#[test]
fn parent_frontend_rejects_coordinator_persistence_without_consuming_counters() {
    let original = commissioned_coordinator_state();
    original.validate().unwrap();
    let mut security = RamSecurityStateStore::new();
    security.store(&original).unwrap();
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    assert_eq!(
        block_on(app.initialize()),
        Err(RouterAppError::Start(StartError::PersistenceFailed(
            SecurityStoreError::Corrupt
        )))
    );
    drop(app);
    assert_eq!(
        security.load().unwrap(),
        Some(original),
        "typed parent startup must reject coordinator state before reserving counters"
    );
}

#[test]
fn distributed_frontend_fails_closed_without_a_provisioned_global_key() {
    let mut profile = profile();
    let mut device = distributed_router_device(&mut profile);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = DistributedRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();

    assert!(!app.node().device().is_joined());
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::StartFailed {
                error: StartError::CommissioningFailed(_)
            }
        )
    }));
    drop(app);
    assert!(security.load().unwrap().is_none());
}

#[test]
fn distributed_frontend_forms_and_persists_a_router_owned_pan() {
    let mut profile = profile();
    let mut device = distributed_router_device(&mut profile);
    device.set_distributed_security_link_key(DISTRIBUTED_SECURITY_TEST_LINK_KEY);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = DistributedRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(
            RecordingStatus::default(),
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();

    assert!(app.node().device().is_joined());
    assert_eq!(
        app.node().device().short_address(),
        ShortAddress::COORDINATOR.0
    );
    assert!(app.parts().status.events.iter().any(|status| {
        matches!(
            status,
            RouterStatus::Online {
                archetype: NodeArchetype::DistributedRouter,
                short_address: 0,
                ..
            }
        )
    }));
    drop(app);

    let persisted = security.load().unwrap().unwrap();
    assert_eq!(persisted.short_address, ShortAddress::COORDINATOR.0);
    assert_eq!(persisted.depth, 0);
    assert_eq!(persisted.parent_address, 0xFFFF);
    assert!(persisted.node_join_link_key_type.is_distributed());
    assert_eq!(persisted.trust_center_address, [0xFF; 8]);
}

#[test]
fn distributed_pending_join_action_cannot_fall_back_to_network_steering() {
    let mut profile = profile();
    let mut device = distributed_router_device(&mut profile);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = DistributedRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(!app.node().device().is_joined());

    app.node_mut()
        .device_mut()
        .set_distributed_security_link_key(DISTRIBUTED_SECURITY_TEST_LINK_KEY);
    app.node_mut().device_mut().user_action(UserAction::Join);
    let events = block_on(app.step()).unwrap();

    assert!(matches!(
        events.tick,
        Some(StackEvent::Joined {
            short_address: 0,
            ..
        })
    ));
    assert!(app.node().device().is_joined());
    drop(app);
    let persisted = security.load().unwrap().unwrap();
    assert_eq!(persisted.short_address, ShortAddress::COORDINATOR.0);
    assert_eq!(persisted.depth, 0);
    assert_eq!(persisted.parent_address, 0xFFFF);
    assert!(persisted.node_join_link_key_type.is_distributed());
}

#[test]
fn failed_fresh_commissioning_retries_with_bounded_exponential_delay() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &FAST_RETRY_POLICY, parts)
        .unwrap()
        .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(!app.node().device().is_joined());
    assert_eq!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::CommissioningAttempt { .. }))
            .count(),
        1
    );

    assert!(block_on(app.step()).unwrap().is_empty());
    assert!(block_on(app.step()).unwrap().is_empty());
    assert!(block_on(app.step()).unwrap().is_empty());
    assert_eq!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::CommissioningAttempt { .. }))
            .count(),
        2
    );
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::RetryScheduled {
                attempt: 3,
                delay_ms: 80
            }
        )
    }));
}

#[test]
fn basic_reset_preserves_parent_network_and_child_state() {
    let mut child_table = PersistentChildTable::new(EXTENDED_PAN_ID);
    child_table
        .push(PersistentChild {
            ieee_address: [0x66; 8],
            short_address: 0x5678,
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
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, NoObserver>::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(child_table)),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: basic_reset_frame(),
        security_use: false,
    });

    let events = block_on(app.step()).unwrap();

    assert!(
        matches!(
            events.incoming,
            Some(StackEvent::BasicResetToFactoryDefaults)
        ),
        "{events:?}"
    );
    assert!(app.node().device().is_joined());
    assert!(
        app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned
    );
    assert_eq!(app.children().store().stores, 0);
    assert_eq!(app.children().store().table.as_ref().unwrap().len(), 1);
}

#[test]
fn urgent_parent_reset_preempts_due_retry_and_clears_journals_before_steering() {
    URGENT_RESET_ORDER.lock().unwrap().clear();

    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let mut security = OrderedResetSecurityStore::default();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, UrgentResetObserver>::new_observed(
        node,
        PersistentChildren::new(OrderedResetChildStore::default()),
        &FAST_RETRY_POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(!app.node().device().is_joined());
    assert_eq!(&*URGENT_RESET_ORDER.lock().unwrap(), &["start"]);

    URGENT_RESET_ORDER.lock().unwrap().clear();
    app.parts_mut().status.events.clear();
    app.parts_mut().diagnostics.events.clear();
    block_on(
        app.node_mut()
            .device_mut()
            .mac_mut()
            .delay_micros(FAST_RETRY_POLICY.join_retry_initial_ms * 1_000),
    );

    block_on(app.urgent_factory_reset_and_recommission()).unwrap();

    assert_eq!(
        &*URGENT_RESET_ORDER.lock().unwrap(),
        &["security-reset", "child-clear", "reset-observer"],
        "the due retry must not enter steering while the urgent reset is running"
    );
    assert!(!app.node().device().is_joined());
    assert!(
        !app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned
    );
    assert_eq!(
        app.parts().status.events,
        [
            RouterStatus::Resetting {
                archetype: NodeArchetype::ParentRouter,
            },
            RouterStatus::Recommissioning {
                archetype: NodeArchetype::ParentRouter,
                attempt: 2,
                retry_in_ms: 0,
            },
        ]
    );
    assert_eq!(
        app.parts().diagnostics.events,
        [
            DiagnosticEvent::FactoryReset,
            DiagnosticEvent::ChildTableCleared,
            DiagnosticEvent::RetryScheduled {
                attempt: 2,
                delay_ms: 0,
            },
        ]
    );

    assert!(block_on(app.step()).unwrap().is_empty());
    assert_eq!(
        &*URGENT_RESET_ORDER.lock().unwrap(),
        &["security-reset", "child-clear", "reset-observer", "start"],
        "fresh steering may begin only on the subsequent step"
    );
}

#[test]
fn parent_restores_children_before_receive_and_does_not_rewrite_clean_table() {
    PARENT_ORDER.lock().unwrap().clear();
    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(PersistentChild {
            ieee_address: [0x22; 8],
            short_address: 0x4567,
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

    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let child_store = OrderedChildStore {
        inner: CountingChildStore::with_table(table),
    };
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, ParentOrderingObserver>::new_observed(
        node,
        PersistentChildren::new(child_store),
        &POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert_eq!(&*PARENT_ORDER.lock().unwrap(), &["restore"]);
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| { matches!(event, DiagnosticEvent::ChildrenRestored { count: 1 }) })
    );

    block_on(app.step()).unwrap();
    assert_eq!(&*PARENT_ORDER.lock().unwrap(), &["restore", "receive"]);
    assert_eq!(app.children().store().inner.stores, 0);
}

#[test]
fn parent_persists_only_when_dirty_and_clears_children_before_recommission() {
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert_eq!(app.children().store().loads, 1);
    assert_eq!(app.children().store().stores, 0);

    block_on(app.step()).unwrap();
    assert_eq!(
        app.children().store().stores,
        1,
        "the initially absent snapshot is committed once"
    );
    block_on(app.step()).unwrap();
    assert_eq!(
        app.children().store().stores,
        1,
        "an unchanged child table writes no flash"
    );

    app.node_mut()
        .device_mut()
        .user_action(UserAction::FactoryReset);
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert_eq!(
        app.children().store().stores,
        2,
        "recommissioning explicitly replaces the durable child table"
    );
    assert!(app.children().store().table.as_ref().unwrap().is_empty());
    assert!(!app.node().device().is_joined());
}

#[test]
fn parent_resumes_and_completes_a_durable_remove_device_transaction() {
    const CHILD_IEEE: [u8; 8] = [0x66; 8];
    const CHILD_SHORT: u16 = 0x5678;

    let mut child_table = PersistentChildTable::new(EXTENDED_PAN_ID);
    child_table
        .push(PersistentChild {
            ieee_address: CHILD_IEEE,
            short_address: CHILD_SHORT,
            rx_on_when_idle: true,
            security_capable: true,
            is_router: false,
            end_device_timeout: 8,
            removal_pending: true,
            removal_attempts: 0,
            reassignment_address: None,
            departure_pending: false,
        })
        .unwrap();
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    device.mac_mut().set_tx_failures(1);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(child_table)),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert_eq!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        Some(ShortAddress(CHILD_SHORT))
    );

    block_on(app.step()).unwrap();
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::ChildRemovalRetry {
                child_address: CHILD_IEEE,
                short_address: CHILD_SHORT,
                attempts: 1,
                ..
            }
        )
    }));
    assert!(
        app.children()
            .store()
            .table
            .as_ref()
            .unwrap()
            .child(&CHILD_IEEE)
            .unwrap()
            .removal_pending
    );

    block_on(app.step()).unwrap();
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::ChildRemovalCompleted {
                child_address: CHILD_IEEE,
                short_address: CHILD_SHORT,
                attempts: 2,
                delivered: true,
            }
        )
    }));
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .is_none()
    );
    assert!(app.children().store().table.as_ref().unwrap().is_empty());
}

#[test]
fn secured_remove_device_store_failure_reboots_before_ack_or_child_leave() {
    const CHILD_IEEE: [u8; 8] = [0x61; 8];
    const CHILD_SHORT: u16 = 0x5611;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    child_store.fail_next_store();
    let mut security = security_store(false);

    {
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(child_store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.node_mut().device_mut().mac_mut().clear_tx_history();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: remove_device_frame(CHILD_IEEE, 11, 11, 11),
            security_use: false,
        });

        assert!(matches!(
            block_on(app.step()),
            Err(RouterAppError::ChildStore(ChildStoreError::Hardware))
        ));
        assert!(
            app.node().device().mac().tx_history().is_empty(),
            "neither the APS ACK nor the child Leave may escape before the intent commit"
        );
    }

    assert!(
        !child_store
            .table()
            .unwrap()
            .child(&CHILD_IEEE)
            .unwrap()
            .removal_pending
    );
    assert_eq!(aps_replay_count(&mut security), 0);

    {
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(child_store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.node_mut().device_mut().mac_mut().clear_tx_history();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: remove_device_frame(CHILD_IEEE, 11, 12, 12),
            security_use: false,
        });

        let events = block_on(app.step()).unwrap();
        assert!(matches!(
            events.incoming,
            Some(StackEvent::ApsSecurityIndication(
                zigbee_aps::apsme::ApsmeSecurityIndication::RemoveDevice(_)
            ))
        ));
        assert_eq!(
            outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
            0,
            "the durable APS replay/ACK completes before servicing the child transaction"
        );
        assert!(
            child_store
                .table()
                .unwrap()
                .child(&CHILD_IEEE)
                .unwrap()
                .removal_pending
        );

        app.node_mut()
            .device_mut()
            .mac_mut()
            .set_rx_delay_us(u32::MAX);
        block_on(app.step()).unwrap();
        assert_eq!(
            outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
            1
        );
        assert!(child_store.table().unwrap().is_empty());
    }

    assert_eq!(aps_replay_count(&mut security), 1);
    assert_eq!(child_store.store_attempts(), 3);
    assert_eq!(child_store.successful_stores(), 2);
}

#[test]
fn secured_remove_device_replay_failure_blocks_ack_and_child_leave_until_retry() {
    const CHILD_IEEE: [u8; 8] = [0x64; 8];
    const CHILD_SHORT: u16 = 0x5644;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        fail_next_aps_replay: true,
        ..Default::default()
    };
    security.store(&commissioned_router_state(false)).unwrap();
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: remove_device_frame(CHILD_IEEE, 41, 41, 41),
        security_use: false,
    });
    mac.clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::Node(
            zigbee_runtime::node::NodeError::Persistence(SecurityStoreError::Hardware)
        ))
    ));
    assert!(
        child_store
            .table()
            .unwrap()
            .child(&CHILD_IEEE)
            .unwrap()
            .removal_pending
    );
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 0);
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        0
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 1);
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        1
    );
    assert!(child_store.table().unwrap().is_empty());
    drop(app);
    assert_eq!(aps_replay_count(&mut security), 1);
}

#[test]
fn child_reassignment_store_failure_reboots_without_releasing_response() {
    const CHILD_IEEE: [u8; 8] = [0x62; 8];
    const CHILD_SHORT: u16 = 0x5622;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);

    {
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(child_store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();

        block_on(app.initialize()).unwrap();
        child_store.fail_next_store();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: child_conflict_frame(CHILD_SHORT, 21),
            security_use: false,
        });
        mac.clear_tx_history();

        assert!(matches!(
            block_on(app.step()),
            Err(RouterAppError::ChildStore(ChildStoreError::Hardware))
        ));
        assert_eq!(
            outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
            0,
            "no Rejoin Response may precede the reassignment journal"
        );
        assert!(
            child_store
                .table()
                .unwrap()
                .pending_reassignment()
                .is_none()
        );
    }

    assert_eq!(nwk_replay_count(&mut security), 0);
    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new(
        rebooted_node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: child_conflict_frame(CHILD_SHORT, 22),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(rebooted.step()).unwrap();
    assert_eq!(
        outbound_nwk_command_count(rebooted.node().device().mac(), NwkCommandId::RejoinResponse),
        1
    );
    let committed = child_store.table().unwrap();
    let child = committed.child(&CHILD_IEEE).unwrap();
    assert_ne!(child.short_address, CHILD_SHORT);
    assert!(child.reassignment_address.is_none());
    drop(rebooted);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

/// The reassignment intent is durable before the Rejoin Response leaves; the
/// accepted frame's NWK floor is RAM-only, so no replay write can block the
/// response, and the same frame is still rejected for the rest of the boot.
#[test]
fn secured_reassignment_response_follows_durable_intent_with_a_ram_replay_floor() {
    const CHILD_IEEE: [u8; 8] = [0x63; 8];
    const CHILD_SHORT: u16 = 0x5633;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        ..Default::default()
    };
    security.store(&commissioned_router_state(false)).unwrap();
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let conflict = || McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: child_conflict_frame(CHILD_SHORT, 31),
        security_use: false,
    };
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(conflict());
    mac.clear_tx_history();

    block_on(app.step()).unwrap();
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
        1,
        "the durable reassignment releases exactly one response"
    );
    assert!(
        child_store
            .table()
            .unwrap()
            .pending_reassignment()
            .is_none()
    );

    // Same boot: the RAM floor rejects a replay of the accepted frame.
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(conflict());
    let rejections = app
        .node()
        .device()
        .nwk_rx_security_stats()
        .replay_rejections;
    block_on(app.step()).unwrap();
    assert_eq!(
        app.node()
            .device()
            .nwk_rx_security_stats()
            .replay_rejections,
        rejections + 1
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
        0
    );
    drop(app);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

#[test]
fn sleepy_child_reassignment_commits_only_after_poll_delivery() {
    const CHILD_IEEE: [u8; 8] = [0x64; 8];
    const CHILD_SHORT: u16 = 0x5644;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, false))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: child_conflict_frame(CHILD_SHORT, 32),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(app.step()).unwrap();
    let staged = child_store.table().unwrap();
    let replacement = staged
        .pending_reassignment()
        .and_then(|child| child.reassignment_address)
        .unwrap();
    assert_eq!(
        staged.child(&CHILD_IEEE).unwrap().short_address,
        CHILD_SHORT
    );
    assert_eq!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .indirect_queue()
            .pending_count(ShortAddress(CHILD_SHORT)),
        1
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
        0
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert_eq!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .indirect_queue()
            .pending_count(ShortAddress(CHILD_SHORT)),
        1,
        "repeated service must not duplicate the queued Rejoin Response"
    );
    assert_eq!(
        child_store
            .table()
            .unwrap()
            .child(&CHILD_IEEE)
            .unwrap()
            .short_address,
        CHILD_SHORT
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .enqueue_command_event(data_request(CHILD_SHORT));
    block_on(app.step()).unwrap();
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
        1
    );
    let committed = child_store.table().unwrap();
    assert!(committed.pending_reassignment().is_none());
    assert_eq!(
        committed.child(&CHILD_IEEE).unwrap().short_address,
        replacement
    );
    assert_eq!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE),
        Some(ShortAddress(replacement))
    );
}

#[test]
fn remove_device_cancels_a_sleepy_child_reassignment_response() {
    const CHILD_IEEE: [u8; 8] = [0x65; 8];
    const CHILD_SHORT: u16 = 0x5655;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, false))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: child_conflict_frame(CHILD_SHORT, 33),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(app.step()).unwrap();
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .has_pending_indirect_kind(
                ShortAddress(CHILD_SHORT),
                zigbee_nwk::IndirectFrameKind::AddressChange
            )
    );
    assert!(
        child_store
            .table()
            .unwrap()
            .pending_reassignment()
            .is_some()
    );

    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: remove_device_frame(CHILD_IEEE, 34, 34, 34),
        security_use: false,
    });
    block_on(app.step()).unwrap();

    assert!(
        !app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .has_pending_indirect_kind(
                ShortAddress(CHILD_SHORT),
                zigbee_nwk::IndirectFrameKind::AddressChange
            )
    );
    let staged = child_store.table().unwrap();
    assert!(staged.pending_reassignment().is_none());
    assert_eq!(
        staged.pending_removal().map(|child| child.ieee_address),
        Some(CHILD_IEEE)
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::RejoinResponse),
        0
    );
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ChildEvent {
    /// Another router reports a conflict on the child's address.
    Conflict,
    /// The Trust Center has the child removed.
    Removal,
    /// The child leaves the network.
    Departure,
}

/// Whichever of an address conflict, a removal and a departure crosses
/// another one of the same child, also over a restart: no step fails, and
/// the snapshot stays valid with at most one transaction of the child, and
/// what stays pending is not written again.
///
/// The child sleeps and nothing can be sent, so the first event is always
/// still pending when the second one comes.
#[test]
fn crossing_child_transactions_never_fail_a_step() {
    use ChildEvent::{Conflict, Departure, Removal};
    const CHILD_IEEE: [u8; 8] = [0x66; 8];
    const CHILD_SHORT: u16 = 0x5666;

    for (first, second, expected) in [
        (Conflict, Conflict, Conflict),
        (Conflict, Removal, Removal),
        (Conflict, Departure, Departure),
        (Removal, Conflict, Removal),
        (Removal, Removal, Removal),
        (Removal, Departure, Departure),
        (Departure, Conflict, Departure),
        (Departure, Removal, Departure),
        (Departure, Departure, Departure),
    ] {
        for restart in [false, true] {
            let case = format!("{first:?} then {second:?}, restart {restart}");
            let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
            table
                .push(persistent_child(CHILD_IEEE, CHILD_SHORT, false))
                .unwrap();
            let child_store = FaultChildStore::with_table(table);
            let mut security = security_store(false);
            let mut replacement = None;
            let boots: &[&[ChildEvent]] = if restart {
                &[&[first], &[second]]
            } else {
                &[&[first, second]]
            };
            let mut counter = 40;
            for events in boots {
                let mut test_profile = profile();
                let mut device = parent_device(&mut test_profile);
                let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
                let mut app = ParentRouterApp::new(
                    node,
                    PersistentChildren::new(child_store.clone()),
                    &POLICY,
                    RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
                )
                .unwrap()
                .with_test_gp_store();
                block_on(app.initialize()).unwrap();
                for event in *events {
                    counter += 1;
                    let (source, payload) = match event {
                        Conflict => (0, child_conflict_frame(CHILD_SHORT, counter)),
                        Removal => (
                            0,
                            remove_device_frame(CHILD_IEEE, counter as u8, counter, counter),
                        ),
                        Departure => (
                            CHILD_SHORT,
                            child_leave_frame_to(
                                CHILD_SHORT,
                                CHILD_IEEE,
                                ShortAddress(SHORT_ADDRESS),
                                counter,
                            ),
                        ),
                    };
                    let mac = app.node_mut().device_mut().mac_mut();
                    mac.set_tx_failures(u32::MAX);
                    mac.set_rx_delay_us(0);
                    mac.enqueue_rx(McpsDataIndication {
                        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(source)),
                        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
                        lqi: 220,
                        payload,
                        security_use: false,
                    });
                    block_on(app.step()).unwrap_or_else(|error| panic!("{case}: {error:?}"));
                    app.node_mut()
                        .device_mut()
                        .mac_mut()
                        .set_rx_delay_us(u32::MAX);
                    for _ in 0..3 {
                        block_on(app.step()).unwrap_or_else(|error| panic!("{case}: {error:?}"));
                    }
                    let writes = child_store.store_attempts();
                    for _ in 0..50 {
                        block_on(app.step()).unwrap_or_else(|error| panic!("{case}: {error:?}"));
                    }
                    assert_eq!(child_store.store_attempts(), writes, "{case}: writes on");
                    let table = child_store.table().unwrap();
                    assert_eq!(table.validate(), Ok(()), "{case}");
                    let chosen = table
                        .pending_reassignment()
                        .map(|child| child.reassignment_address);
                    if replacement.is_some() && chosen.is_some() {
                        assert_eq!(
                            chosen, replacement,
                            "{case}: the child gets one new address"
                        );
                    }
                    replacement = chosen;
                }
            }
            let table = child_store.table().unwrap();
            assert_eq!(table.len(), 1, "{case}");
            assert_eq!(
                (
                    table.pending_reassignment().is_some(),
                    table.pending_removal().is_some(),
                    table.pending_departure().is_some(),
                ),
                (
                    expected == Conflict,
                    expected == Removal,
                    expected == Departure,
                ),
                "{case}"
            );
        }
    }
}

/// A sleepy child as it sees itself.
#[derive(Debug, Clone, Copy)]
struct SleepyChild {
    ieee: [u8; 8],
    address: u16,
    left: bool,
}

/// How a child ends up, by the journal, the parent's live table and itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ChildEnd {
    /// All three agree on an address and nothing is pending.
    Here { moved: bool },
    /// The child took its new address, and the power failed before that was
    /// written: the pending change names the address it has.
    Moving,
    /// Neither the journal nor the parent knows it.
    Gone,
    /// Its departure is still to be reported.
    Unreported,
    /// Not finished, or wrong.
    Other,
}

/// The power fails at any write to the child journal, before or after the
/// record is committed, while one or two events of one or two children are
/// worked off. After the restart the work goes on to the same end as without
/// the cut, no step fails, and in the end nothing is written any more. An
/// event whose step was cut short comes again.
///
/// The children poll and listen on the address they have themselves, also
/// if the power fails right after a response has reached them.
#[test]
fn a_power_cut_at_any_write_does_not_change_the_end_of_a_child_transaction() {
    use ChildEvent::{Conflict, Departure, Removal};

    let mut runs: Vec<Vec<(usize, ChildEvent)>> = Vec::new();
    for first in [Conflict, Removal, Departure] {
        runs.push(vec![(0, first)]);
        for second in [Conflict, Removal, Departure] {
            runs.push(vec![(0, first), (0, second)]);
            runs.push(vec![(0, first), (1, second)]);
        }
    }
    let mut cut_after_delivery = 0;
    for events in runs {
        let (ends, _) = run_child_events(&events, None);
        for (index, end) in ends.iter().enumerate() {
            let of_child: Vec<_> = events
                .iter()
                .filter(|event| event.0 == index)
                .map(|event| event.1)
                .collect();
            // Without a Trust Center, `global-aps-counter` refuses the report
            // of the departure.
            let expected = if of_child.contains(&Departure) && cfg!(feature = "global-aps-counter")
            {
                ChildEnd::Unreported
            } else if of_child.contains(&Departure) || of_child.contains(&Removal) {
                ChildEnd::Gone
            } else {
                ChildEnd::Here {
                    moved: of_child.contains(&Conflict),
                }
            };
            assert_eq!(*end, expected, "{events:?}, child {index}");
        }
        for after_commit in [false, true] {
            let mut write = 0;
            loop {
                let (cut_ends, was_cut) = run_child_events(&events, Some((write, after_commit)));
                if !was_cut {
                    assert_eq!(cut_ends, ends, "{events:?}");
                    break;
                }
                for (cut_end, end) in cut_ends.iter().zip(ends) {
                    if *cut_end == ChildEnd::Moving {
                        assert_eq!(end, ChildEnd::Here { moved: true });
                        cut_after_delivery += 1;
                    } else {
                        assert_eq!(
                            *cut_end, end,
                            "{events:?}, write {write}, after commit: {after_commit}"
                        );
                    }
                }
                write += 1;
            }
            assert!(write >= 1, "{events:?}: nothing was written");
        }
    }
    assert!(cut_after_delivery >= 1, "no cut right after a delivery");
}

/// Work off `events` of two sleepy children, with a power cut at one write
/// (its number, and whether its record is committed). How they end up, and
/// whether there was such a write.
fn run_child_events(
    events: &[(usize, ChildEvent)],
    cut: Option<(u32, bool)>,
) -> ([ChildEnd; 2], bool) {
    const ADDRESSES: [u16; 2] = [0x5667, 0x5668];
    let mut children = [0, 1].map(|index| SleepyChild {
        ieee: [0x67 + index as u8; 8],
        address: ADDRESSES[index],
        left: false,
    });
    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    for child in children {
        table
            .push(persistent_child(child.ieee, child.address, false))
            .unwrap();
    }
    let store = FaultChildStore::with_table(table);
    if let Some((write, after_commit)) = cut {
        store.fail_store_after(write);
        store.state.borrow_mut().fail_after_commit = after_commit;
    }
    let mut security = security_store(false);
    let mut counter = 60;
    let mut remaining = events.to_vec();
    let mut boots = 0;
    'boot: loop {
        boots += 1;
        let case = format!("{events:?}, cut {cut:?}, boot {boots}");
        assert!(boots <= 2, "{case}: one cut, one restart");
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();

        // Enough for three attempts to a child that does not poll any more.
        for round in 0..8000 {
            let mac = app.node_mut().device_mut().mac_mut();
            mac.set_rx_delay_us(u32::MAX);
            mac.clear_tx_history();
            let event = remaining.first().copied();
            if let Some((index, event)) = event {
                counter += 1;
                let child = children[index];
                let (source, payload) = match event {
                    ChildEvent::Conflict => (0, child_conflict_frame(child.address, counter)),
                    ChildEvent::Removal => (
                        0,
                        remove_device_frame(child.ieee, counter as u8, counter, counter),
                    ),
                    ChildEvent::Departure => {
                        children[index].left = true;
                        let parent = ShortAddress(SHORT_ADDRESS);
                        let leave =
                            child_leave_frame_to(child.address, child.ieee, parent, counter);
                        (child.address, leave)
                    }
                };
                mac.set_rx_delay_us(0);
                mac.enqueue_rx(McpsDataIndication {
                    src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(source)),
                    dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
                    lqi: 220,
                    payload,
                    security_use: false,
                });
            }
            let known = children.map(|child| {
                let nwk = app.node().device().bdb().zdo().nwk();
                nwk.known_child_by_ieee(&child.ieee).map(|short| short.0)
            });
            let ends = [0, 1].map(|index| {
                let child = children[index];
                match store.table().unwrap().child(&child.ieee) {
                    None if known[index].is_none() => ChildEnd::Gone,
                    Some(stored) if stored.departure_pending && known[index].is_none() => {
                        ChildEnd::Unreported
                    }
                    Some(stored) if child.left || stored.removal_pending => ChildEnd::Other,
                    Some(stored) if stored.reassignment_address == Some(child.address) => {
                        ChildEnd::Moving
                    }
                    Some(stored)
                        if stored.reassignment_address.is_none()
                            && stored.short_address == child.address
                            && known[index] == Some(child.address) =>
                    {
                        ChildEnd::Here {
                            moved: child.address != ADDRESSES[index],
                        }
                    }
                    _ => ChildEnd::Other,
                }
            });
            if event.is_none() && round >= 60 && !ends.contains(&ChildEnd::Other) {
                // Polls of a child the parent does not know at that address
                // are another matter.
                let writes = store.store_attempts();
                for _ in 0..50 {
                    block_on(app.step()).unwrap_or_else(|error| panic!("{case}: {error:?}"));
                }
                assert_eq!(store.store_attempts(), writes, "{case}: writes on");
                return (ends, cut.is_some() && !store.failure_pending());
            }
            if event.is_none() && round % 2 == 0 {
                for (child, known) in children.iter().zip(known) {
                    if !child.left && known == Some(child.address) {
                        let mac = app.node_mut().device_mut().mac_mut();
                        mac.enqueue_command_event(data_request(child.address));
                    }
                }
            }

            let cut_ahead = store.failure_pending();
            let result = block_on(app.step());
            for record in app.node().device().mac().tx_history() {
                let Some((header, payload)) = decrypt_outbound_nwk(&record.payload) else {
                    continue;
                };
                let listening = children
                    .iter_mut()
                    .find(|child| !child.left && child.address == header.dst_addr.0);
                let (Some(child), true) = (listening, record.indirect) else {
                    continue;
                };
                if payload[0] == NwkCommandId::RejoinResponse as u8 {
                    assert_eq!(header.dst_ieee, Some(child.ieee), "{case}");
                    child.address = u16::from_le_bytes([payload[1], payload[2]]);
                } else if payload[0] == NwkCommandId::Leave as u8 {
                    child.left = true;
                }
            }
            let table = store.table().unwrap();
            for child in children.iter().filter(|child| !child.left) {
                let stored = table
                    .child(&child.ieee)
                    .unwrap_or_else(|| panic!("{case}, round {round}: {child:?} is forgotten"));
                assert!(
                    stored.short_address == child.address
                        || stored.reassignment_address == Some(child.address),
                    "{case}: {child:?} has an address the journal does not know: {stored:?}"
                );
            }
            match result {
                Ok(_) if event.is_some() => {
                    remaining.remove(0);
                }
                Ok(_) => {}
                Err(error) => {
                    assert!(cut_ahead && !store.failure_pending(), "{case}: {error:?}");
                    continue 'boot;
                }
            }
        }
        panic!("{case}: not finished: {:?}", store.table());
    }
}

// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn child_departure_store_failure_reboots_without_device_left_notification() {
    const CHILD_IEEE: [u8; 8] = [0x65; 8];
    const CHILD_SHORT: u16 = 0x5655;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);

    {
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(child_store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();

        block_on(app.initialize()).unwrap();
        child_store.fail_next_store();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(CHILD_SHORT)),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 190,
            payload: child_leave_frame(CHILD_SHORT, CHILD_IEEE, 51),
            security_use: false,
        });
        mac.clear_tx_history();

        assert!(matches!(
            block_on(app.step()),
            Err(RouterAppError::ChildStore(ChildStoreError::Hardware))
        ));
        assert!(child_store.table().unwrap().pending_departure().is_none());
        assert!(
            outbound_unacked_aps_command_counters(
                app.node().device().mac(),
                ApsCommandId::UpdateDevice
            )
            .is_empty()
        );
    }

    assert_eq!(nwk_replay_count(&mut security), 0);
    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new(
        rebooted_node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(CHILD_SHORT)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 190,
        payload: child_leave_frame(CHILD_SHORT, CHILD_IEEE, 52),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(rebooted.step()).unwrap();
    let counters = outbound_unacked_aps_command_counters(
        rebooted.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(counters.len(), 1);
    assert!(
        child_store.table().unwrap().pending_departure().is_none(),
        "local submission retires the send intent without any peer ACK"
    );
    rebooted
        .node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(rebooted.step()).unwrap();
    assert!(child_store.table().unwrap().is_empty());
    assert_eq!(
        outbound_unacked_aps_command_counters(
            rebooted.node().device().mac(),
            ApsCommandId::UpdateDevice
        )
        .len(),
        1
    );
    drop(rebooted);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

/// The departure intent is durable before Update-Device(device left) is
/// submitted; the child's NWK floor is RAM-only and needs no journal write.
// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn child_departure_releases_device_left_without_a_nwk_replay_write() {
    const CHILD_IEEE: [u8; 8] = [0x66; 8];
    const CHILD_SHORT: u16 = 0x5666;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        ..Default::default()
    };
    security.store(&commissioned_router_state(false)).unwrap();
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(CHILD_SHORT)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 190,
        payload: child_leave_frame(CHILD_SHORT, CHILD_IEEE, 61),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(app.step()).unwrap();

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    let counters = outbound_unacked_aps_command_counters(
        app.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(counters.len(), 1);
    assert!(child_store.table().unwrap().is_empty());
    block_on(app.step()).unwrap();
    assert!(child_store.table().unwrap().is_empty());
    assert_eq!(
        outbound_unacked_aps_command_counters(
            app.node().device().mac(),
            ApsCommandId::UpdateDevice
        )
        .len(),
        1
    );
    drop(app);
    assert_eq!(
        nwk_replay_count(&mut security),
        0,
        "revoking the departed child must tombstone its durable NWK replay domain"
    );
}

// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn remove_children_cascade_store_failure_reboots_before_child_or_parent_action() {
    const CHILD_IEEE: [u8; 8] = [0x67; 8];
    const CHILD_SHORT: u16 = 0x5677;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);

    {
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = ParentRouterApp::new(
            node,
            PersistentChildren::new(child_store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();

        block_on(app.initialize()).unwrap();
        child_store.fail_next_store();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: remove_children_frame(true, 71),
            security_use: false,
        });
        mac.clear_tx_history();

        assert!(matches!(
            block_on(app.step()),
            Err(RouterAppError::ChildStore(ChildStoreError::Hardware))
        ));
        assert_eq!(
            outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
            0
        );
        assert!(app.node().device().is_joined());
        assert!(!child_store.table().unwrap().leave_cascade_pending());
    }

    assert_eq!(nwk_replay_count(&mut security), 0);
    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new(
        rebooted_node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: remove_children_frame(true, 72),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(rebooted.step()).unwrap();
    assert_eq!(
        outbound_nwk_command_count(rebooted.node().device().mac(), NwkCommandId::Leave),
        1
    );
    let counters = outbound_unacked_aps_command_counters(
        rebooted.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(counters.len(), 1);
    let completed = child_store.table().unwrap();
    assert!(completed.is_empty());
    assert!(!completed.leave_cascade_pending());
    assert!(rebooted.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::SecureRejoinSucceeded { .. }
                | DiagnosticEvent::SecureRejoinFailed { .. }
                | DiagnosticEvent::SecureRejoinPending { .. }
        )
    }));
    assert!(
        rebooted
            .node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .security()
            .has_frame_counter_for_key(&COORDINATOR_IEEE, 0),
        "the accepted parent Leave floor remains valid in RAM while the router may rejoin the same network"
    );
    drop(rebooted);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

/// The leave-cascade intent is durable before the children and the parent
/// act; the parent's NWK floor is RAM-only and needs no journal write.
// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn remove_children_cascade_acts_after_durable_intent_without_a_nwk_replay_write() {
    const CHILD_IEEE: [u8; 8] = [0x68; 8];
    const CHILD_SHORT: u16 = 0x5688;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        ..Default::default()
    };
    security.store(&commissioned_router_state(false)).unwrap();
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: remove_children_frame(true, 81),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(app.step()).unwrap();

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        1
    );
    let counters = outbound_unacked_aps_command_counters(
        app.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(counters.len(), 1);
    assert!(child_store.table().unwrap().is_empty());
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::SecureRejoinSucceeded { .. }
                | DiagnosticEvent::SecureRejoinFailed { .. }
                | DiagnosticEvent::SecureRejoinPending { .. }
        )
    }));
    drop(app);
    assert_eq!(nwk_replay_count(&mut security), 0);
}

// A ParentRouterApp has no Trust Center runtime to install the global APS
// reservation: with `global-aps-counter` its APS-secured sends are refused.
#[cfg(not(feature = "global-aps-counter"))]
#[test]
fn remove_children_cascade_waits_for_two_sleepy_children_and_device_left_submissions() {
    const CHILD1_IEEE: [u8; 8] = [0x69; 8];
    const CHILD1_SHORT: u16 = 0x5691;
    const CHILD2_IEEE: [u8; 8] = [0x6A; 8];
    const CHILD2_SHORT: u16 = 0x5692;

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD1_IEEE, CHILD1_SHORT, false))
        .unwrap();
    table
        .push(persistent_child(CHILD2_IEEE, CHILD2_SHORT, false))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let mut security = security_store(false);
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: remove_children_frame(true, 91),
        security_use: false,
    });
    mac.clear_tx_history();

    block_on(app.step()).unwrap();
    let staged = child_store.table().unwrap();
    assert!(staged.leave_cascade_pending());
    assert!(staged.child(&CHILD1_IEEE).unwrap().removal_pending);
    assert!(staged.child(&CHILD2_IEEE).unwrap().removal_pending);
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .indirect_queue()
            .has_pending(ShortAddress(CHILD1_SHORT))
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        0,
        "a sleepy child's Leave is not on air until its poll"
    );
    assert!(app.node().device().is_joined());

    app.node_mut()
        .device_mut()
        .mac_mut()
        .enqueue_command_event(data_request(CHILD1_SHORT));
    assert_eq!(
        block_on(app.node_mut().device_mut().service_parent_commands()).processed,
        1
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        1
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    let first_update = outbound_unacked_aps_command_counters(
        app.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(first_update.len(), 1);
    let after_first_poll = child_store.table().unwrap();
    assert!(after_first_poll.leave_cascade_pending());
    assert!(after_first_poll.child(&CHILD1_IEEE).is_none());
    assert!(
        after_first_poll
            .child(&CHILD2_IEEE)
            .unwrap()
            .removal_pending
    );
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .indirect_queue()
            .has_pending(ShortAddress(CHILD2_SHORT))
    );
    assert!(app.node().device().is_joined());

    app.node_mut()
        .device_mut()
        .mac_mut()
        .enqueue_command_event(data_request(CHILD2_SHORT));
    assert_eq!(
        block_on(app.node_mut().device_mut().service_parent_commands()).processed,
        1
    );
    assert_eq!(
        outbound_nwk_command_count(app.node().device().mac(), NwkCommandId::Leave),
        2
    );

    block_on(app.step()).unwrap();
    let updates = outbound_unacked_aps_command_counters(
        app.node().device().mac(),
        ApsCommandId::UpdateDevice,
    );
    assert_eq!(updates.len(), 2);
    let completed = child_store.table().unwrap();
    assert!(completed.is_empty());
    assert!(!completed.leave_cascade_pending());
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::SecureRejoinSucceeded { .. }
                | DiagnosticEvent::SecureRejoinFailed { .. }
                | DiagnosticEvent::SecureRejoinPending { .. }
        )
    }));
}

#[test]
fn parent_restores_and_clears_durable_aps_tables_with_network_lifecycle() {
    let mut bindings = BindingTable::new();
    bindings
        .add(BindingEntry::unicast(LOCAL_IEEE, 1, 0x0006, [0x77; 8], 1))
        .unwrap();
    let mut groups = GroupTable::new();
    assert!(groups.add_group(0x1234, 1));
    let snapshot = ApsTableSnapshot::capture(EXTENDED_PAN_ID, &bindings, &groups).unwrap();
    let mut aps_store = RamApsTableStore::new();
    aps_store.store(&snapshot).unwrap();

    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert_eq!(
        app.node().device().bdb().zdo().aps().binding_table().len(),
        1
    );
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .aps()
            .group_table()
            .is_member(0x1234, 1)
    );
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ApsTablesRestored { count: 2 }))
    );

    app.node_mut()
        .device_mut()
        .user_action(UserAction::FactoryReset);
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert!(
        app.aps_tables_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .is_empty()
    );
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ApsTablesCleared))
    );
}

/// GP Proxy Basic lifecycle: the router frontend refuses to start without a
/// durable Proxy Table store, restores a stored table (and its GPEP group)
/// after the APS tables, and wipes it on factory reset.
#[cfg(feature = "green-power")]
#[test]
fn parent_restores_and_clears_durable_gp_proxy_table_with_network_lifecycle() {
    use zigbee_gp::proxy::{ProxyEntry, SinkGroup};
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};
    use zigbee_runtime::gp_store::{GpProxyStore, PersistentGpProxyTable, RamGpProxyStore};

    const GP_GROUP: u16 = 0x0B84;
    const GPEP: u8 = 242;

    // No store: an explicit error, never a silently non-durable proxy.
    {
        let mut profile = profile();
        let mut device = parent_device(&mut profile);
        let mut security = security_store(false);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = ParentRouterApp::new_with_aps_tables(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            PersistentApsTables::new(RamApsTableStore::new()),
            &POLICY,
            RouterParts::new(
                NoStatus,
                TestSupervisor::default(),
                RecordingDiagnostics::default(),
            ),
        )
        .unwrap();
        assert!(matches!(
            block_on(app.initialize()),
            Err(RouterAppError::GreenPowerStoreMissing)
        ));
    }

    let mut entry = ProxyEntry::new(GpdId::SrcId(0x8765_4321));
    entry.security_level = SecurityLevel::Encrypted;
    entry.key_type = KeyType::IndividualKey;
    entry.key = Some([0x5A; 16]);
    entry.frame_counter = 7;
    entry.groupcast_radius = 0xFF;
    entry
        .groups
        .push(SinkGroup {
            group: GP_GROUP,
            alias: None,
        })
        .unwrap();
    let mut gp_store = RamGpProxyStore::new();
    gp_store
        .store(&PersistentGpProxyTable::capture(EXTENDED_PAN_ID, &[entry]).unwrap())
        .unwrap();

    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(RamApsTableStore::new()),
        &POLICY,
        RouterParts::new(
            NoStatus,
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        ),
    )
    .unwrap();
    app.set_green_power_store(&mut gp_store);

    block_on(app.initialize()).unwrap();
    let proxy_entries = app.node().device().gp_proxy().entries();
    assert_eq!(proxy_entries.len(), 1);
    // Skipped ahead by the counter persistence stride on restore.
    assert_eq!(
        proxy_entries[0].frame_counter,
        7 + zigbee_gp::proxy::DEFAULT_COUNTER_PERSIST_STRIDE - 1
    );
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .aps()
            .group_table()
            .is_member(GP_GROUP, GPEP)
    );
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::GpProxyTableRestored { count: 1 }))
    );

    app.node_mut()
        .device_mut()
        .user_action(UserAction::FactoryReset);
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert!(app.node().device().gp_proxy().entries().is_empty());
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::GpProxyTableCleared))
    );
    drop(app);
    let mut reloaded = PersistentGpProxyTable::default();
    assert!(gp_store.load_into(&mut reloaded).unwrap());
    assert!(reloaded.is_empty());
}

/// Range extender plus a Groups server: the minimal endpoint on which a
/// remote ZCL Groups command can reach the runtime's APS group-table bridge.
#[derive(Default)]
struct GroupsRangeExtender {
    groups: zigbee_zcl::clusters::groups::GroupsCluster,
}

impl zigbee_runtime::profile::ProfileComponent for GroupsRangeExtender {
    fn configure_endpoint(
        &self,
        endpoint: zigbee_runtime::builder::EndpointBuilder,
    ) -> zigbee_runtime::builder::EndpointBuilder {
        <RangeExtender as zigbee_runtime::profile::ProfileComponent>::configure_endpoint(
            &RangeExtender,
            endpoint,
        )
        .cluster_server(zigbee_zcl::ClusterId::GROUPS)
    }

    fn collect_clusters<'a>(
        &'a mut self,
        endpoint: u8,
        clusters: &mut zigbee_runtime::profile::ApplicationClusters<'a>,
    ) -> Result<(), zigbee_runtime::profile::ProfileError> {
        clusters
            .push(zigbee_runtime::ClusterRef {
                endpoint,
                cluster: &mut self.groups,
            })
            .map_err(|_| zigbee_runtime::profile::ProfileError::TooManyClusters)
    }

    fn expected_report_cluster_ids(
        &self,
        _out: &mut zigbee_runtime::profile::ExpectedReportClusters,
    ) {
    }
}

/// NWK-secured unicast ZCL Groups command from the coordinator to endpoint 1.
fn groups_command_frame(
    command: zigbee_zcl::CommandId,
    payload: &[u8],
    sequence: u8,
    frame_counter: u32,
) -> MacFrame {
    let mut zcl =
        ZclFrame::new_cluster_specific(sequence, command, ClusterDirection::ClientToServer, true);
    zcl.payload.extend_from_slice(payload).unwrap();
    let mut zcl_bytes = [0u8; 32];
    let zcl_len = zcl.serialize(&mut zcl_bytes).unwrap();
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(zigbee_zcl::ClusterId::GROUPS.0),
        profile_id: Some(PROFILE_HOME_AUTOMATION),
        src_endpoint: Some(1),
        aps_counter: sequence,
        ..Default::default()
    };
    let mut aps = [0u8; 64];
    let aps_header_len = aps_header.serialize(&mut aps);
    aps[aps_header_len..aps_header_len + zcl_len].copy_from_slice(&zcl_bytes[..zcl_len]);
    secured_nwk_frame(
        NwkFrameType::Data,
        ShortAddress::COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(SHORT_ADDRESS),
        sequence,
        frame_counter,
        &aps[..aps_header_len + zcl_len],
    )
}

/// HW-04 trigger coverage for the group-table persistence path that the
/// TLSR8258 HIL could not reach over real RF: a received ZCL Groups
/// Add/Remove Group must drive the runtime group bridge and then the same
/// `persist_aps_tables_if_dirty` -> `ApsTableStore::store` operation.
#[test]
fn received_groups_commands_persist_the_aps_group_table() {
    use zigbee_zcl::clusters::groups::{CMD_ADD_GROUP, CMD_REMOVE_GROUP};

    const GROUP: u16 = 0x2345;

    let mut profile = DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::RANGE_EXTENDER,
        GroupsRangeExtender::default(),
    );
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    let mut device = ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build_router();
    let mut security = security_store(false);
    let mut app = ParentRouterApp::new_with_aps_tables(
        ZigbeeNode::new(&mut device, &mut security, &mut profile),
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(RamApsTableStore::new()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    block_on(app.step()).unwrap();
    let initial = app.aps_tables_mut().store_mut().load().unwrap();
    assert!(initial.as_ref().is_none_or(|tables| tables.is_empty()));

    type GroupsApp<'a> = ParentRouterApp<
        'a,
        MockMac,
        RamSecurityStateStore,
        DeviceProfile<GroupsRangeExtender>,
        CountingChildStore,
        NoStatus,
        TestSupervisor,
        NoDiagnostics,
        NoObserver,
        PersistentApsTables<RamApsTableStore>,
    >;
    fn deliver(app: &mut GroupsApp<'_>, frame: MacFrame) {
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: frame,
            security_use: false,
        });
        block_on(app.step()).unwrap();
    }

    deliver(
        &mut app,
        groups_command_frame(CMD_ADD_GROUP, &[GROUP as u8, (GROUP >> 8) as u8, 0], 10, 10),
    );
    assert!(
        app.node()
            .device()
            .bdb()
            .zdo()
            .aps()
            .group_table()
            .is_member(GROUP, 1)
    );
    let durable = app.aps_tables_mut().store_mut().load().unwrap().unwrap();
    assert!(durable.matches_network(&EXTENDED_PAN_ID));
    assert!(
        durable.groups().is_member(GROUP, 1),
        "Add Group reaches the durable APS table store"
    );

    deliver(
        &mut app,
        groups_command_frame(CMD_REMOVE_GROUP, &[GROUP as u8, (GROUP >> 8) as u8], 11, 11),
    );
    assert!(
        !app.node()
            .device()
            .bdb()
            .zdo()
            .aps()
            .group_table()
            .is_member(GROUP, 1)
    );
    let durable = app.aps_tables_mut().store_mut().load().unwrap().unwrap();
    assert!(
        !durable.groups().is_member(GROUP, 1),
        "Remove Group reaches the durable APS table store"
    );
}

#[test]
fn application_transport_key_is_persisted_before_replay_commit_and_ack() {
    let partner = [0x73; 8];
    let application_key = [0xA7; 16];
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(FailingApsStore {
            inner: RamApsTableStore::new(),
            fail_next_store: true,
        }),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: application_transport_key_frame(partner, application_key, 3),
        security_use: false,
    });
    app.node_mut().device_mut().mac_mut().clear_tx_history();

    let first_step = block_on(app.step());
    assert!(
        matches!(
            first_step,
            Err(RouterAppError::ApsTables(
                zigbee_runtime::aps_table_store::ApsTableStoreError::Hardware
            ))
        ),
        "unexpected first step: {first_step:?}"
    );
    assert!(app.node().device().mac().tx_history().is_empty());
    assert!(app.node().device().application_key_persistence_pending());
    assert!(
        app.node()
            .device()
            .pending_application_key_replay()
            .is_some()
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert!(!app.node().device().application_key_persistence_pending());
    assert!(
        app.node()
            .device()
            .pending_application_key_replay()
            .is_none()
    );
    assert_eq!(app.node().device().mac().tx_history().len(), 1);
    let snapshot = app
        .aps_tables_mut()
        .store_mut()
        .inner
        .load()
        .unwrap()
        .unwrap();
    assert_eq!(snapshot.application_keys().len(), 1);
    assert_eq!(snapshot.application_keys()[0].partner_address, partner);
    assert_eq!(snapshot.application_keys()[0].key, application_key);
}

#[test]
fn application_transport_key_retries_after_reboot_before_aps_table_commit() {
    let partner = [0x74; 8];
    let application_key = [0xA8; 16];
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(FailingApsStore {
            inner: RamApsTableStore::new(),
            fail_next_store: true,
        }),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: application_transport_key_frame(partner, application_key, 3),
        security_use: false,
    });
    app.node_mut().device_mut().mac_mut().clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::ApsTables(
            zigbee_runtime::aps_table_store::ApsTableStoreError::Hardware
        ))
    ));
    assert!(app.node().device().mac().tx_history().is_empty());
    let mut aps_store = std::mem::take(&mut app.aps_tables_mut().store_mut().inner);
    assert!(aps_store.load().unwrap().is_none());
    drop(app);
    assert_eq!(aps_replay_count(&mut security), 0);

    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new_with_aps_tables(
        rebooted_node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: application_transport_key_frame(partner, application_key, 4),
        security_use: false,
    });
    rebooted
        .node_mut()
        .device_mut()
        .mac_mut()
        .clear_tx_history();

    block_on(rebooted.step()).unwrap();
    assert_eq!(rebooted.node().device().mac().tx_history().len(), 1);
    let snapshot = rebooted
        .aps_tables_mut()
        .store_mut()
        .load()
        .unwrap()
        .unwrap();
    assert_eq!(snapshot.application_keys().len(), 1);
    assert_eq!(snapshot.application_keys()[0].partner_address, partner);
    assert_eq!(snapshot.application_keys()[0].key, application_key);
    drop(rebooted);
    assert_eq!(aps_replay_count(&mut security), 1);
}

#[test]
fn application_transport_key_retries_after_reboot_before_replay_commit() {
    let partner = [0x75; 8];
    let application_key = [0xA9; 16];
    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        fail_next_aps_replay: true,
        ..Default::default()
    };
    security.store(&commissioned_router_state(false)).unwrap();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(RamApsTableStore::new()),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: application_transport_key_frame(partner, application_key, 3),
        security_use: false,
    });
    app.node_mut().device_mut().mac_mut().clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::Node(
            zigbee_runtime::node::NodeError::Persistence(SecurityStoreError::Hardware)
        ))
    ));
    assert!(app.node().device().mac().tx_history().is_empty());
    let mut aps_store = std::mem::take(app.aps_tables_mut().store_mut());
    let committed_snapshot = aps_store.load().unwrap().unwrap();
    assert_eq!(committed_snapshot.application_keys().len(), 1);
    drop(app);
    assert_eq!(aps_replay_count(&mut security), 0);

    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new_with_aps_tables(
        rebooted_node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let restored_snapshot = rebooted
        .aps_tables_mut()
        .store_mut()
        .load()
        .unwrap()
        .unwrap();
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: application_transport_key_frame(partner, application_key, 4),
        security_use: false,
    });
    rebooted
        .node_mut()
        .device_mut()
        .mac_mut()
        .clear_tx_history();

    block_on(rebooted.step()).unwrap();
    assert_eq!(rebooted.node().device().mac().tx_history().len(), 1);
    assert_eq!(
        rebooted
            .aps_tables_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap(),
        restored_snapshot
    );
    drop(rebooted);
    assert_eq!(aps_replay_count(&mut security), 1);
}

#[test]
fn application_key_replacement_tombstone_failure_retries_after_reboot() {
    let partner = [0x76; 8];
    let unrelated_partner = [0x77; 8];
    let old_key = [0xB1; 16];
    let new_key = [0xB2; 16];
    let unrelated_key = old_key;

    let mut aps_security = ApsSecurity::new();
    for (partner_address, key) in [(partner, old_key), (unrelated_partner, unrelated_key)] {
        aps_security
            .add_key(ApsLinkKeyEntry::new(
                partner_address,
                key,
                ApsKeyType::ApplicationLinkKey,
                0,
                0,
                0,
                false,
            ))
            .unwrap();
    }
    let snapshot = ApsTableSnapshot::capture_with_security(
        EXTENDED_PAN_ID,
        &BindingTable::new(),
        &GroupTable::new(),
        &aps_security,
    )
    .unwrap();
    let mut aps_store = RamApsTableStore::new();
    aps_store.store(&snapshot).unwrap();

    let old_replay = PersistentReplayCounter::Aps(ApsReplayCounter::from_verified(
        ApsKeyOrigin::KeyPair {
            partner,
            key_type: ApsKeyType::ApplicationLinkKey,
        },
        partner,
        &old_key,
        23,
    ));
    let unrelated_replay = PersistentReplayCounter::Aps(ApsReplayCounter::from_verified(
        ApsKeyOrigin::KeyPair {
            partner: unrelated_partner,
            key_type: ApsKeyType::ApplicationLinkKey,
        },
        unrelated_partner,
        &unrelated_key,
        31,
    ));
    let mut security = FailingApsReplayStore::default();
    security.store(&commissioned_router_state(false)).unwrap();
    security.commit_replay_counter(old_replay).unwrap();
    security.commit_replay_counter(unrelated_replay).unwrap();

    let mut test_profile = profile();
    let mut device = parent_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = ParentRouterApp::new_with_aps_tables(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.node_mut().device_mut().mac_mut().set_rx_delay_us(0);
    app.node_mut()
        .device_mut()
        .mac_mut()
        .enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
            lqi: 220,
            payload: application_transport_key_frame(partner, new_key, 3),
            security_use: false,
        });
    app.node_mut().device_mut().mac_mut().clear_tx_history();
    app.node_mut()
        .device_and_security_store_mut()
        .1
        .fail_next_tombstone = true;

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::Node(
            zigbee_runtime::node::NodeError::Persistence(SecurityStoreError::Hardware)
        ))
    ));
    assert!(app.node().device().mac().tx_history().is_empty());
    assert!(app.node().device().application_key_persistence_pending());
    assert_eq!(
        app.aps_tables_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .application_keys()
            .iter()
            .find(|entry| entry.partner_address == partner)
            .unwrap()
            .key,
        new_key,
        "replacement state commits before replay retirement is attempted"
    );
    let retained = replay_counters(app.node_mut().device_and_security_store_mut().1);
    assert!(retained.contains(&old_replay));
    assert!(retained.contains(&unrelated_replay));

    let aps_store = std::mem::take(app.aps_tables_mut().store_mut());
    drop(app);

    let mut rebooted_profile = profile();
    let mut rebooted_device = parent_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = ParentRouterApp::new_with_aps_tables(
        rebooted_node,
        PersistentChildren::new(CountingChildStore::default()),
        PersistentApsTables::new(aps_store),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(rebooted.initialize()).unwrap();
    let retained = replay_counters(rebooted.node_mut().device_and_security_store_mut().1);
    assert!(!retained.contains(&old_replay));
    assert!(retained.contains(&unrelated_replay));
    assert_eq!(
        rebooted
            .node()
            .device()
            .aps()
            .security()
            .find_key(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap()
            .key,
        new_key
    );
}

#[test]
fn deferred_parent_reset_preserves_journals_until_the_caller_commits() {
    let mut child_table = PersistentChildTable::new(EXTENDED_PAN_ID);
    child_table
        .push(PersistentChild {
            ieee_address: [0x77; 8],
            short_address: 0x6789,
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
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics);
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(child_table)),
        &POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.node_mut()
        .device_mut()
        .user_action(UserAction::FactoryReset);

    let events = block_on(app.step_deferred_factory_reset()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert!(app.factory_reset_pending());
    assert!(app.node().device().is_joined());
    assert!(
        app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned
    );
    assert_eq!(app.children().store().stores, 0);

    block_on(app.complete_pending_factory_reset_and_recommission()).unwrap();
    assert!(!app.factory_reset_pending());
    assert!(!app.node().device().is_joined());
    assert_eq!(app.children().store().stores, 1);
    assert!(app.children().store().table.as_ref().unwrap().is_empty());
}

#[test]
fn runtime_run_again_shortens_the_next_monotonic_receive_window() {
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    script_fresh_router_join(&mut device);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, NoObserver>::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(
            PersistentChildTable::default(),
        )),
        &RUN_AGAIN_POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    assert!(app.node().device().is_joined());

    block_on(app.step()).unwrap();
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| { matches!(event, DiagnosticEvent::RunAgain { delay_ms: 50 }) })
    );

    let before = app.node().device().mac().monotonic_micros();
    block_on(app.step()).unwrap();
    let after = app.node().device().mac().monotonic_micros();
    assert_eq!(
        after.wrapping_sub(before),
        50_000,
        "RunAgain(50) must preempt the 200 ms default receive slice"
    );
}

#[test]
fn coordinator_frontend_forms_then_restarts_the_same_persisted_pan() {
    let mut security = RamSecurityStateStore::new();

    {
        let mut stale_children = PersistentChildTable::new(EXTENDED_PAN_ID);
        stale_children
            .push(PersistentChild {
                ieee_address: [0x77; 8],
                short_address: 0x6789,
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
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let parts = RouterParts::new(
            RecordingStatus::default(),
            TestSupervisor::default(),
            RecordingDiagnostics::default(),
        );
        let mut app = CoordinatorApp::<_, _, _, _, _, _, _, NoObserver>::new(
            node,
            PersistentChildren::new(CountingChildStore::with_table(stale_children)),
            &POLICY,
            parts,
        )
        .unwrap()
        .with_test_gp_store();

        block_on(app.initialize()).unwrap();
        assert_eq!(app.node().device().device_type(), DeviceType::Coordinator);
        assert_eq!(app.node().device().short_address(), 0x0000);
        assert_eq!(app.node().device().channel(), 15);
        assert_eq!(app.children().store().stores, 1);
        assert!(app.children().store().table.as_ref().unwrap().is_empty());
        assert!(app.parts().status.events.iter().any(|status| {
            matches!(
                status,
                RouterStatus::Online {
                    archetype: NodeArchetype::Coordinator,
                    short_address: 0,
                    ..
                }
            )
        }));
    }

    let formed = security.load().unwrap().unwrap();
    assert!(formed.commissioned);
    let formed_key = formed.network_key;
    let formed_pan = formed.pan_id;
    let formed_epid = formed.extended_pan_id;

    {
        let mut profile = profile();
        let mut device = coordinator_device(&mut profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let parts = RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics);
        let mut app = CoordinatorApp::<_, _, _, _, _, _, _, NoObserver>::new(
            node,
            PersistentChildren::new(CountingChildStore::with_table(
                PersistentChildTable::default(),
            )),
            &POLICY,
            parts,
        )
        .unwrap()
        .with_test_gp_store();

        block_on(app.initialize()).unwrap();
        assert_eq!(app.node().device().short_address(), 0x0000);
        assert_eq!(app.node().device().pan_id(), formed_pan);
        assert_eq!(app.node().device().channel(), formed.channel);
    }

    let restarted = security.load().unwrap().unwrap();
    assert_eq!(restarted.pan_id, formed_pan);
    assert_eq!(restarted.extended_pan_id, formed_epid);
    assert_eq!(restarted.network_key, formed_key);
    assert!(restarted.global_counter_limit >= formed.global_counter_limit);
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_coordinator_constructed_in_place_initializes_and_persists() {
    let mut security = RamSecurityStateStore::new();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    // Poison: every field must be written by the in-place constructor.
    fn poisoned<T>(slot: &mut core::mem::MaybeUninit<T>) -> &mut core::mem::MaybeUninit<T> {
        unsafe { slot.as_mut_ptr().write_bytes(0xA5, 1) };
        slot
    }
    let mut storage = Box::new(core::mem::MaybeUninit::uninit());
    let app = TrustCenterCoordinatorApp::new_with_aps_tables_into(
        poisoned(&mut storage),
        node,
        PersistentChildren::new(CountingChildStore::default()),
        router_app::NoApsTables,
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap();
    #[cfg(feature = "green-power")]
    app.set_green_power_store(leaked_gp_store());
    assert!(!app.trust_center().is_initialized());

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    assert!(app.trust_center().is_initialized());
    let epid = app.node().device().bdb().zdo().nwk().nib().extended_pan_id;
    assert!(
        app.trust_center_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .matches_network(&epid)
    );
    block_on(app.step()).unwrap();
    assert!(app.trust_center().is_initialized());
    // The app owns stores and borrows the device: drop it in place.
    unsafe { storage.assume_init_drop() };
}

/// The limits of application keys, from firmware that counted per key, are in
/// the APS table journal alone. A start reads it before it takes the first
/// value of the shared counter.
#[cfg(feature = "global-aps-counter")]
#[test]
fn a_start_takes_the_shared_counter_above_the_application_keys_of_an_earlier_record() {
    const LIMIT: u32 = 0x9_0000;
    let mut security = RamSecurityStateStore::new();
    let mut start = |tables: RamApsTableStore| {
        let mut profile = profile();
        let mut device = coordinator_device(&mut profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = TrustCenterCoordinatorApp::new_with_aps_tables(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            PersistentApsTables::new(tables),
            RamTrustCenterDeviceStore::new(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        let device = app.node().device();
        let counter = app.trust_center().global_aps_counter(device).unwrap();
        let network = device.bdb().zdo().nwk().nib().extended_pan_id;
        (network, counter.current)
    };
    let (network, before) = start(RamApsTableStore::new());
    assert!(before < LIMIT);

    let mut keys = ApsSecurity::new();
    keys.add_key(ApsLinkKeyEntry::new(
        [0x76; 8],
        [0xB1; 16],
        ApsKeyType::ApplicationLinkKey,
        0,
        0,
        0,
        false,
    ))
    .unwrap();
    keys.note_outgoing_limit(LIMIT);
    let mut tables = RamApsTableStore::new();
    tables
        .store(
            &ApsTableSnapshot::capture_with_security(
                network,
                &BindingTable::new(),
                &GroupTable::new(),
                &keys,
            )
            .unwrap(),
        )
        .unwrap();
    let (again, current) = start(tables);
    assert_eq!(again, network);
    assert!(current >= LIMIT, "{current:#x}");
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_factory_reset_is_cross_journal_crash_safe() {
    let mut security = RamSecurityStateStore::new();
    let mut trust_center_store = RamTrustCenterDeviceStore::new();
    let mut stale_trust_center = PersistentTrustCenterState::new([0xA5; 8]);
    stale_trust_center
        .allow_application_key_request([0x31; 8], [0x32; 8])
        .unwrap();
    trust_center_store.store(&stale_trust_center).unwrap();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store,
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    assert!(app.trust_center().is_initialized());
    let first_epid = app.node().device().bdb().zdo().nwk().nib().extended_pan_id;
    let initialized_tc = app.trust_center_mut().store_mut().load().unwrap().unwrap();
    assert!(initialized_tc.matches_network(&first_epid));
    assert!(initialized_tc.application_key_requests().is_empty());

    app.node_mut()
        .device_mut()
        .user_action(UserAction::FactoryReset);
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert!(!app.node().device().is_joined());
    assert!(!app.trust_center().is_initialized());
    assert!(
        !app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned,
        "factory-new security must commit before auxiliary stores are cleared"
    );
    assert!(app.trust_center_mut().store_mut().load().unwrap().is_none());

    block_on(app.step()).unwrap();
    assert!(app.node().device().is_joined());
    assert!(app.trust_center().is_initialized());
    let second_epid = app.node().device().bdb().zdo().nwk().nib().extended_pan_id;
    assert!(
        app.trust_center_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .matches_network(&second_epid)
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_replay_floor_is_reapplied_after_restoring_device_keys() {
    const CHILD_IEEE: [u8; 8] = [0x80; 8];
    const CHILD_KEY: [u8; 16] = [0x90; 16];
    const REPLAY_FLOOR: u32 = 23;

    let mut trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();

    {
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            trust_center_store.clone(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.provision_trust_center_link_key(CHILD_IEEE, CHILD_KEY)
            .unwrap();
    }

    // Power cut after the security journal commits 23, but before the next
    // TC checkpoint: the independent TC snapshot still contains only 17.
    let mut checkpoint = trust_center_store.state().unwrap();
    let stored = checkpoint.device_mut(&CHILD_IEEE).unwrap();
    stored.incoming_frame_counter = 17;
    stored.incoming_frame_counter_valid = true;
    trust_center_store.store(&checkpoint).unwrap();
    let replay = PersistentReplayCounter::Aps(ApsReplayCounter::from_verified(
        ApsKeyOrigin::KeyPair {
            partner: CHILD_IEEE,
            key_type: ApsKeyType::TrustCenterLinkKey,
        },
        CHILD_IEEE,
        &CHILD_KEY,
        REPLAY_FLOOR,
    ));
    security.commit_replay_counter(replay).unwrap();

    // Arm the fault only when TC restore starts, not during the earlier
    // NWK/APS-table restores. Thus the failure occurs with live TC keys but
    // before their replay floors have been re-applied.
    struct ArmReplayFailure {
        inner: FaultTrustCenterStore,
        fail: Rc<Cell<bool>>,
        armed: bool,
    }
    impl TrustCenterDeviceStore for ArmReplayFailure {
        fn load_into(
            &mut self,
            state: &mut PersistentTrustCenterState,
        ) -> Result<bool, TrustCenterStoreError> {
            if self.armed {
                self.fail.set(true);
            }
            self.inner.load_into(state)
        }
        fn store(
            &mut self,
            state: &PersistentTrustCenterState,
        ) -> Result<(), TrustCenterStoreError> {
            self.inner.store(state)
        }
        fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
            self.inner.clear()
        }
    }
    let fail = Rc::new(Cell::new(false));
    let mut security = FailingApsReplayStore {
        inner: security,
        fail_replay_visit: Some(fail.clone()),
        ..Default::default()
    };
    let mut rebooted_profile = profile();
    let mut rebooted_device = coordinator_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = TrustCenterCoordinatorApp::new(
        rebooted_node,
        PersistentChildren::new(CountingChildStore::default()),
        ArmReplayFailure {
            inner: trust_center_store,
            fail: fail.clone(),
            armed: true,
        },
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    assert!(block_on(rebooted.initialize()).is_err());
    assert!(!rebooted.trust_center().is_initialized());
    let request_key = [ApsCommandId::RequestKey as u8, 0x04];
    let mac = rebooted.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(0x4480)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 220,
        payload: secured_aps_command_frame(
            ShortAddress(0x4480),
            CHILD_IEEE,
            ShortAddress::COORDINATOR,
            CHILD_KEY,
            (1, REPLAY_FLOOR, 100),
            &request_key,
        ),
        security_use: false,
    });
    assert!(block_on(rebooted.step()).is_err());
    assert!(!rebooted.trust_center().is_initialized());
    assert!(
        rebooted.node().device().mac().tx_history().is_empty(),
        "failed replay restore must block RX/ACKs and all TC retries"
    );
    rebooted.trust_center_mut().store_mut().armed = false;
    fail.set(false);
    let events = block_on(rebooted.step()).unwrap();
    assert!(rebooted.trust_center().is_initialized());
    assert!(
        !events
            .iter()
            .any(|event| matches!(event, StackEvent::ApsSecurityIndication(_))),
        "APS counter 23 inside a fresh NWK envelope must still be rejected"
    );

    let restored = rebooted
        .node()
        .device()
        .aps()
        .security()
        .find_key(&CHILD_IEEE, ApsKeyType::TrustCenterLinkKey)
        .unwrap();
    assert!(restored.incoming_frame_counter_valid);
    assert_eq!(restored.incoming_frame_counter, REPLAY_FLOOR);
    assert!(
        !rebooted
            .node()
            .device()
            .aps()
            .security()
            .check_frame_counter(&CHILD_IEEE, ApsKeyType::TrustCenterLinkKey, REPLAY_FLOOR)
    );
    rebooted
        .node_mut()
        .device_mut()
        .mac_mut()
        .enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(0x4480)),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            lqi: 220,
            payload: secured_aps_command_frame(
                ShortAddress(0x4480),
                CHILD_IEEE,
                ShortAddress::COORDINATOR,
                CHILD_KEY,
                (2, REPLAY_FLOOR + 1, 101),
                &request_key,
            ),
            security_use: false,
        });
    let events = block_on(rebooted.step()).unwrap();
    assert!(
        events
            .iter()
            .any(|event| matches!(event, StackEvent::ApsSecurityIndication(_))),
        "the next authenticated APS counter must be accepted after recovery"
    );
    assert_eq!(
        rebooted
            .node()
            .device()
            .aps()
            .security()
            .find_key(&CHILD_IEEE, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .incoming_frame_counter,
        REPLAY_FLOOR + 1
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_local_device_left_store_failure_requeues_before_child_cleanup() {
    const CHILD_IEEE: [u8; 8] = [0x81; 8];
    const CHILD_SHORT: u16 = 0x4181;
    const CHILD_KEY: [u8; 16] = [0x91; 16];

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        trust_center_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(CHILD_IEEE, CHILD_KEY)
        .unwrap();
    trust_center_store.fail_next_store();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(CHILD_SHORT)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 190,
        payload: child_leave_frame_to(CHILD_SHORT, CHILD_IEEE, ShortAddress::COORDINATOR, 81),
        security_use: false,
    });
    mac.clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::TrustCenter(TrustCenterRuntimeError::Store(
            TrustCenterStoreError::Hardware
        )))
    ));
    assert!(
        child_store.table().unwrap().pending_departure().is_some(),
        "a failed TC commit must retain the local child departure journal"
    );
    assert!(
        trust_center_store
            .state()
            .unwrap()
            .device(&CHILD_IEEE)
            .is_some(),
        "the failed DeviceLeft store must leave the durable TC device intact"
    );
    assert!(
        outbound_unacked_aps_command_counters(
            app.node().device().mac(),
            ApsCommandId::UpdateDevice
        )
        .is_empty(),
        "the local Trust Center must never send Update-Device to itself"
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert!(child_store.table().unwrap().pending_departure().is_none());
    assert!(
        trust_center_store
            .state()
            .unwrap()
            .device(&CHILD_IEEE)
            .is_none(),
        "the regenerated local indication must retry and durably revoke the device"
    );
    drop(app);
    assert_eq!(
        nwk_replay_count(&mut security),
        0,
        "revoking the departed child must tombstone its durable NWK replay domain"
    );
}

#[cfg(feature = "trust-center")]
fn from_device(short: u16, payload: MacFrame) -> McpsDataIndication {
    McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(short)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 220,
        payload,
        security_use: false,
    }
}

/// A Request-Key that is not granted (another pair is being served; the
/// device names itself) is dropped, and the next command is received.
#[cfg(feature = "trust-center")]
#[test]
fn trust_center_goes_on_receiving_after_a_refused_request() {
    use zigbee_runtime::trust_center_store::PendingApplicationLinkKey;
    const DEVICES: [([u8; 8], u16); 3] = [
        ([0xA1; 8], 0x41A1),
        ([0xA2; 8], 0x41A2),
        ([0xA3; 8], 0x41A3),
    ];
    const KEY: [u8; 16] = [0x97; 16];

    let mut trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    for boot in 0..2 {
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        // Nothing is deliverable: the first key stays pending.
        device.mac_mut().set_tx_failures(u32::MAX);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            trust_center_store.clone(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        if boot == 0 {
            for (address, _) in DEVICES {
                app.provision_trust_center_link_key(address, KEY).unwrap();
            }
            drop(app);
            let mut state = trust_center_store.state().unwrap();
            for (address, short) in DEVICES {
                let device = &mut state.device_mut(&address).unwrap().device;
                device.parent_address = LOCAL_IEEE;
                device.short_address = ShortAddress(short);
            }
            state.set_pending_application_key(Some(PendingApplicationLinkKey {
                initiator_address: DEVICES[0].0,
                responder_address: DEVICES[1].0,
                key: [0x5C; 16],
                delivered_to_initiator: false,
                delivered_to_responder: false,
            }));
            trust_center_store.store(&state).unwrap();
            continue;
        }
        let (source, short) = DEVICES[2];
        let mut application_key = vec![ApsCommandId::RequestKey as u8, 0x02];
        application_key.extend_from_slice(&DEVICES[0].0);
        let mut with_itself = vec![ApsCommandId::RequestKey as u8, 0x02];
        with_itself.extend_from_slice(&source);
        let link_key = vec![ApsCommandId::RequestKey as u8, 0x04];
        for (counter, command) in [(1u32, application_key), (2, with_itself), (3, link_key)] {
            let mac = app.node_mut().device_mut().mac_mut();
            mac.set_rx_delay_us(0);
            mac.enqueue_rx(from_device(
                short,
                secured_aps_command_frame(
                    ShortAddress(short),
                    source,
                    ShortAddress::COORDINATOR,
                    KEY,
                    (counter as u8, counter, 100 + counter),
                    &command,
                ),
            ));
            let events = block_on(app.step()).unwrap();
            assert!(
                events
                    .iter()
                    .any(|event| matches!(event, StackEvent::ApsSecurityIndication(_))),
                "request {counter} was received"
            );
            assert!(
                !app.node()
                    .device()
                    .security_indication_persistence_pending()
            );
        }
        assert_eq!(
            app.trust_center_mut()
                .store_mut()
                .state()
                .unwrap()
                .pending_application_key()
                .unwrap()
                .responder_address,
            DEVICES[1].0
        );
    }
}

/// A journal write that fails once costs one command, not the receiver. The
/// barrier of the lost command ends in the next step: replay floor, then ACK.
#[cfg(feature = "trust-center")]
#[test]
fn trust_center_store_failure_does_not_stop_later_indications() {
    const PARENT_IEEE: [u8; 8] = [0xA4; 8];
    const PARENT_SHORT: u16 = 0x42A4;
    const PARENT_KEY: [u8; 16] = [0x98; 16];
    const DEPARTED_IEEE: [u8; 8] = [0xA5; 8];

    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(PARENT_IEEE, PARENT_KEY)
        .unwrap();
    app.provision_trust_center_link_key(DEPARTED_IEEE, [0x99; 16])
        .unwrap();
    trust_center_store.fail_next_store();
    for (counter, stored) in [(82, false), (83, true), (84, false)] {
        if counter == 84 {
            app.provision_trust_center_link_key(DEPARTED_IEEE, [0x99; 16])
                .unwrap();
            trust_center_store.fail_next_store();
        }
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(from_device(
            PARENT_SHORT,
            update_device_frame(
                ShortAddress(PARENT_SHORT),
                PARENT_IEEE,
                PARENT_KEY,
                DEPARTED_IEEE,
                ShortAddress(0x43A5),
                counter,
                ApsUpdateDeviceStatus::DeviceLeft,
            ),
        ));
        assert_eq!(block_on(app.step()).is_ok(), stored);
        assert_eq!(
            trust_center_store
                .state()
                .unwrap()
                .device(&DEPARTED_IEEE)
                .is_none(),
            stored
        );
    }

    // A network that is left takes its unfinished commands with it.
    assert!(
        app.node()
            .device()
            .security_indication_persistence_pending()
    );
    block_on(app.urgent_factory_reset_and_recommission()).unwrap();
    assert!(
        !app.node()
            .device()
            .security_indication_persistence_pending()
    );
}

/// A coordinator that counts per key: the counter limit of a device that left
/// is in the security record before its own record goes, and the same key
/// provisioned again starts above it.
#[cfg(all(feature = "trust-center", not(feature = "global-aps-counter")))]
#[test]
fn a_departed_devices_counter_limit_is_kept_before_its_record_goes() {
    const PARENT_IEEE: [u8; 8] = [0xA4; 8];
    const PARENT_SHORT: u16 = 0x42A4;
    const PARENT_KEY: [u8; 16] = [0x98; 16];
    const DEPARTED_IEEE: [u8; 8] = [0xA5; 8];
    const DEPARTED_KEY: [u8; 16] = [0x99; 16];

    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(PARENT_IEEE, PARENT_KEY)
        .unwrap();
    app.provision_trust_center_link_key(DEPARTED_IEEE, DEPARTED_KEY)
        .unwrap();
    let departed = |store: &FaultTrustCenterStore| {
        let state = store.state().unwrap();
        state.device(&DEPARTED_IEEE).copied()
    };
    let limit = departed(&trust_center_store)
        .unwrap()
        .outgoing_frame_counter_limit;

    // The write that takes the record away fails: a power cut before it.
    trust_center_store.state.borrow_mut().fail_without = Some(DEPARTED_IEEE);
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(from_device(
        PARENT_SHORT,
        update_device_frame(
            ShortAddress(PARENT_SHORT),
            PARENT_IEEE,
            PARENT_KEY,
            DEPARTED_IEEE,
            ShortAddress(0x43A5),
            82,
            ApsUpdateDeviceStatus::DeviceLeft,
        ),
    ));
    assert!(block_on(app.step()).is_err());
    assert!(departed(&trust_center_store).unwrap().removal_pending);
    let record = app.node_mut().load_security_state().unwrap().unwrap();
    assert_eq!(record.ended_networks_aps_limit(), limit);

    let _ = block_on(app.step());
    assert_eq!(departed(&trust_center_store), None);
    app.provision_trust_center_link_key(DEPARTED_IEEE, DEPARTED_KEY)
        .unwrap();
    let again = departed(&trust_center_store).unwrap();
    assert_eq!(again.outgoing_frame_counter, limit);
}

/// The same over a factory reset: a device joins the next network with the
/// same key.
#[cfg(all(feature = "trust-center", not(feature = "global-aps-counter")))]
#[test]
fn a_key_goes_on_counting_after_a_factory_reset() {
    const DEVICE: [u8; 8] = [0xA5; 8];
    const KEY: [u8; 16] = [0x99; 16];
    let recorded = |store: &FaultTrustCenterStore| {
        let state = store.state().unwrap();
        state.device(&DEVICE).copied().unwrap()
    };

    for requested_by_user in [false, true] {
        let trust_center_store = FaultTrustCenterStore::default();
        let mut security = RamSecurityStateStore::new();
        security.store(&commissioned_coordinator_state()).unwrap();
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            trust_center_store.clone(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.provision_trust_center_link_key(DEVICE, KEY).unwrap();
        let limit = recorded(&trust_center_store).outgoing_frame_counter_limit;
        let old_network = app.node_mut().load_security_state().unwrap().unwrap();

        if requested_by_user {
            let device = app.node_mut().device_mut();
            device.user_action(UserAction::FactoryReset);
            block_on(app.step()).unwrap();
        } else {
            block_on(app.urgent_factory_reset_and_recommission()).unwrap();
        }
        for _ in 0..3 {
            let _ = block_on(app.step());
        }
        let new_network = app.node_mut().load_security_state().unwrap().unwrap();
        assert!(new_network.commissioned);
        assert_ne!(new_network.network_key, old_network.network_key);
        assert_eq!(new_network.ended_networks_aps_limit(), limit);

        app.provision_trust_center_link_key(DEVICE, KEY).unwrap();
        assert_eq!(recorded(&trust_center_store).outgoing_frame_counter, limit);
    }
}

/// The core step fails after it took the command from the APS layer (here:
/// storing the child table), so the Trust Center never sees the event.
#[cfg(feature = "trust-center")]
#[test]
fn a_step_that_fails_after_receiving_a_command_does_not_stop_the_receiver() {
    const DEVICE: [u8; 8] = [0xA6; 8];
    const SHORT: u16 = 0x42A6;
    const KEY: [u8; 16] = [0x9A; 16];

    let child_store = FaultChildStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        FaultTrustCenterStore::default(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(DEVICE, KEY).unwrap();
    block_on(app.step()).unwrap();

    let nwk = app.node_mut().device_mut().aps_mut().nwk_mut();
    nwk.restore_child([0xA7; 8], ShortAddress(0x42A7), true, true, false, 8);
    child_store.fail_next_store();
    for counter in [7u32, 8] {
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(from_device(
            SHORT,
            secured_aps_command_frame(
                ShortAddress(SHORT),
                DEVICE,
                ShortAddress::COORDINATOR,
                KEY,
                (counter as u8, counter, 200 + counter),
                &[ApsCommandId::RequestKey as u8, 0x04],
            ),
        ));
        let result = block_on(app.step());
        if counter == 7 {
            assert_eq!(
                result.err(),
                Some(RouterAppError::ChildStore(ChildStoreError::Hardware))
            );
            continue;
        }
        assert!(
            result
                .unwrap()
                .iter()
                .any(|event| matches!(event, StackEvent::ApsSecurityIndication(_)))
        );
    }
    drop(app);
    let mut floors = Vec::new();
    security
        .visit_replay_counters(&mut |floor| floors.push(floor))
        .unwrap();
    assert!(
        matches!(&floors[..], [PersistentReplayCounter::Aps(replay)] if replay.counter == 8),
        "{floors:?}"
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_device_left_replay_failure_retries_ack_after_tc_commit() {
    const PARENT_IEEE: [u8; 8] = [0x82; 8];
    const PARENT_SHORT: u16 = 0x4282;
    const PARENT_KEY: [u8; 16] = [0x92; 16];
    const DEPARTED_IEEE: [u8; 8] = [0x83; 8];
    const DEPARTED_SHORT: u16 = 0x4383;
    const DEPARTED_KEY: [u8; 16] = [0x93; 16];

    let mut children = PersistentChildTable::new(EXTENDED_PAN_ID);
    children
        .push(persistent_child(PARENT_IEEE, PARENT_SHORT, true))
        .unwrap();
    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = FailingApsReplayStore {
        inner: RamSecurityStateStore::new(),
        fail_next_aps_replay: true,
        ..Default::default()
    };
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(children)),
        trust_center_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(PARENT_IEEE, PARENT_KEY)
        .unwrap();
    app.provision_trust_center_link_key(DEPARTED_IEEE, DEPARTED_KEY)
        .unwrap();
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(PARENT_SHORT)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 210,
        payload: update_device_frame(
            ShortAddress(PARENT_SHORT),
            PARENT_IEEE,
            PARENT_KEY,
            DEPARTED_IEEE,
            ShortAddress(DEPARTED_SHORT),
            82,
            ApsUpdateDeviceStatus::DeviceLeft,
        ),
        security_use: false,
    });
    mac.clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::Node(
            zigbee_runtime::node::NodeError::Persistence(SecurityStoreError::Hardware)
        ))
    ));
    assert!(
        trust_center_store
            .state()
            .unwrap()
            .device(&DEPARTED_IEEE)
            .is_none(),
        "the TC DeviceLeft mutation commits before APS replay persistence"
    );
    assert_eq!(
        outbound_aps_ack_count(app.node().device().mac()),
        0,
        "the APS ACK must remain blocked while replay persistence fails"
    );
    assert!(
        app.node()
            .device()
            .security_indication_persistence_pending()
    );

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 1);
    assert!(
        !app.node()
            .device()
            .security_indication_persistence_pending()
    );
    drop(app);
    assert_eq!(aps_replay_count(&mut security), 1);
}

/// The strict policy (`trust_center_admit_secured_rejoins` off): a
/// secured rejoin of a device the Trust Center does not know is denied.
/// The default admits it (it proved the network key), as EmberZNet does.
#[cfg(feature = "trust-center")]
#[test]
fn trust_center_app_handles_repeated_device_left_and_denied_unknown_secured_rejoin() {
    const PARENT: [u8; 8] = [0x82; 8];
    const PARENT_SHORT: u16 = 0x4282;
    const PARENT_KEY: [u8; 16] = [0x5A; 16];
    const DEPARTED: [u8; 8] = [0x83; 8];
    let mut tc_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    {
        let mut profile = profile();
        let mut device = coordinator_device(&mut profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            tc_store.clone(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.provision_trust_center_link_key(PARENT, PARENT_KEY)
            .unwrap();
        app.provision_trust_center_link_key(DEPARTED, [0x93; 16])
            .unwrap();
    }
    let mut snapshot = tc_store.state().unwrap();
    let parent = &mut snapshot.device_mut(&PARENT).unwrap().device;
    parent.parent_address = LOCAL_IEEE;
    parent.short_address = ShortAddress(PARENT_SHORT);
    tc_store.store(&snapshot).unwrap();
    let mut children = PersistentChildTable::new(EXTENDED_PAN_ID);
    children
        .push(persistent_child(PARENT, PARENT_SHORT, true))
        .unwrap();

    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(children)),
        tc_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.node_mut()
        .device_mut()
        .bdb_mut()
        .attributes_mut()
        .trust_center_admit_secured_rejoins = false;
    app.node_mut().device_mut().mac_mut().clear_tx_history();
    for (index, status) in [
        ApsUpdateDeviceStatus::DeviceLeft, // revoke the existing device
        ApsUpdateDeviceStatus::DeviceLeft, // no longer in either TC table
        ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
        ApsUpdateDeviceStatus::DeviceLeft, // parent confirms the rejection
    ]
    .into_iter()
    .enumerate()
    {
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(PARENT_SHORT)),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            lqi: 220,
            payload: update_device_frame(
                ShortAddress(PARENT_SHORT),
                PARENT,
                PARENT_KEY,
                DEPARTED,
                ShortAddress(0x4383),
                index as u32 + 1,
                status,
            ),
            security_use: false,
        });
        let events =
            block_on(app.step()).expect("authenticated policy denial is not a fatal error");
        assert!(
            events
                .iter()
                .any(|event| matches!(event, StackEvent::ApsSecurityIndication(_)))
        );
        assert!(app.trust_center().table().device(&DEPARTED).is_none());
        assert!(tc_store.state().unwrap().device(&DEPARTED).is_none());
        assert!(
            tc_store
                .state()
                .unwrap()
                .pending_unknown_removals()
                .is_empty()
        );
    }
    assert_eq!(outbound_aps_ack_count(app.node().device().mac()), 5);
    assert_eq!(
        outbound_aps_command_counters(app.node().device().mac(), ApsCommandId::RemoveDevice, false)
            .len(),
        2,
        "each denied rejoin submits a removal without waiting for an APS ACK",
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn remote_device_announce_closes_initial_key_intent_through_the_receive_path() {
    const PARENT: [u8; 8] = [0x82; 8];
    const PARENT_SHORT: u16 = 0x4282;
    const CHILD: [u8; 8] = [0x83; 8];
    const CHILD_SHORT: u16 = 0x4383;
    let mut tc_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    {
        let mut profile = profile();
        let mut device = coordinator_device(&mut profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(CountingChildStore::default()),
            tc_store.clone(),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).unwrap();
        app.provision_trust_center_link_key(PARENT, [0x5A; 16])
            .unwrap();
        app.provision_trust_center_link_key(CHILD, [0x6A; 16])
            .unwrap();
    }
    let mut snapshot = tc_store.state().unwrap();
    let parent = &mut snapshot.device_mut(&PARENT).unwrap().device;
    parent.parent_address = LOCAL_IEEE;
    parent.short_address = ShortAddress(PARENT_SHORT);
    let child = snapshot.device_mut(&CHILD).unwrap();
    child.device.parent_address = PARENT;
    child.device.short_address = ShortAddress(CHILD_SHORT);
    child.network_key_pending = true;
    tc_store.store(&snapshot).unwrap();
    let mut children = PersistentChildTable::new(EXTENDED_PAN_ID);
    children
        .push(persistent_child(PARENT, PARENT_SHORT, true))
        .unwrap();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(children)),
        tc_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();

    for (index, announced_short) in [PARENT_SHORT, CHILD_SHORT].into_iter().enumerate() {
        let counter = index as u32 + 1;
        let mut aps = [0u8; 32];
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Broadcast as u8,
                ..Default::default()
            },
            dst_endpoint: Some(0),
            cluster_id: Some(0x0013),
            profile_id: Some(0),
            src_endpoint: Some(0),
            aps_counter: counter as u8,
            ..Default::default()
        };
        let hlen = header.serialize(&mut aps);
        aps[hlen] = counter as u8;
        aps[hlen + 1..hlen + 3].copy_from_slice(&announced_short.to_le_bytes());
        aps[hlen + 3..hlen + 11].copy_from_slice(&CHILD);
        aps[hlen + 11] = 0x80;
        let frame = secured_nwk_frame(
            NwkFrameType::Data,
            ShortAddress(CHILD_SHORT),
            PARENT,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            counter as u8,
            counter,
            &aps[..hlen + 12],
        );
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(PARENT_SHORT)),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            lqi: 200,
            payload: frame,
            security_use: false,
        });
        let events = block_on(app.step()).unwrap();
        assert_eq!(
            events.iter().any(|event| matches!(event,
                StackEvent::DeviceAnnounced { address, short_address, .. }
                    if *address == CHILD && short_address.0 == CHILD_SHORT)),
            index == 1,
        );
        assert_eq!(
            tc_store
                .state()
                .unwrap()
                .device(&CHILD)
                .unwrap()
                .network_key_pending,
            index == 0
        );
    }
    assert_eq!(
        tc_store.state().unwrap().device(&CHILD).unwrap().is_router,
        Some(false)
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_local_device_left_cleanup_store_failure_retries_cleanup_only() {
    const CHILD_IEEE: [u8; 8] = [0x84; 8];
    const CHILD_SHORT: u16 = 0x4484;
    const CHILD_KEY: [u8; 16] = [0x94; 16];

    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    table
        .push(persistent_child(CHILD_IEEE, CHILD_SHORT, true))
        .unwrap();
    let child_store = FaultChildStore::with_table(table);
    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        trust_center_store.clone(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.provision_trust_center_link_key(CHILD_IEEE, CHILD_KEY)
        .unwrap();
    child_store.fail_store_after(1);
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(CHILD_SHORT)),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 190,
        payload: child_leave_frame_to(CHILD_SHORT, CHILD_IEEE, ShortAddress::COORDINATOR, 84),
        security_use: false,
    });
    mac.clear_tx_history();

    assert!(matches!(
        block_on(app.step()),
        Err(RouterAppError::ChildStore(ChildStoreError::Hardware))
    ));
    assert!(
        trust_center_store
            .state()
            .unwrap()
            .device(&CHILD_IEEE)
            .is_none(),
        "child cleanup may fail only after the TC DeviceLeft state is durable"
    );
    assert!(child_store.table().unwrap().pending_departure().is_some());
    let trust_center_store_attempts = trust_center_store.store_attempts();

    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    block_on(app.step()).unwrap();
    assert!(child_store.table().unwrap().pending_departure().is_none());
    assert_eq!(
        trust_center_store.store_attempts(),
        trust_center_store_attempts,
        "cleanup retry must not re-run an already durable TC DeviceLeft mutation"
    );
    drop(app);
    assert_eq!(
        nwk_replay_count(&mut security),
        0,
        "revoking the departed child must tombstone its durable NWK replay domain"
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn trust_center_app_commits_and_completes_network_key_rotation_in_order() {
    let mut security = RamSecurityStateStore::new();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let old_sequence = app
        .node()
        .device()
        .bdb()
        .zdo()
        .nwk()
        .security()
        .active_key()
        .unwrap()
        .seq_number;
    app.node_mut().device_mut().mac_mut().clear_tx_history();

    block_on(app.request_network_key_rotation()).unwrap();
    let prepared_security = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(prepared_security.staged_network_key_present);
    assert_eq!(
        prepared_security.staged_key_sequence,
        old_sequence.wrapping_add(1)
    );
    assert!(app.trust_center().network_key_rotation().is_some());
    assert!(app.node().device().mac().tx_history().is_empty());

    block_on(app.step()).unwrap();
    assert!(app.trust_center().network_key_rotation().is_none());
    assert_eq!(app.node().device().mac().tx_history().len(), 2);
    let nwk = app.node().device().bdb().zdo().nwk();
    assert_eq!(
        nwk.security().active_key().unwrap().seq_number,
        old_sequence.wrapping_add(1)
    );
    assert_eq!(
        nwk.nib().active_key_seq_number,
        old_sequence.wrapping_add(1)
    );
    let committed_security = app.node_mut().load_security_state().unwrap().unwrap();
    assert_eq!(
        committed_security.key_sequence,
        old_sequence.wrapping_add(1)
    );
    assert!(committed_security.staged_network_key_present);
    assert_eq!(committed_security.staged_key_sequence, old_sequence);
    assert!(committed_security.secondary_network_key_is_previous);
}

#[cfg(feature = "trust-center")]
#[test]
fn network_key_rotation_retains_previous_key_and_recovers_failed_replacement() {
    let mut security = FailingApsReplayStore::default();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    let old_key = app
        .node()
        .device()
        .bdb()
        .zdo()
        .nwk()
        .security()
        .active_key()
        .unwrap()
        .clone();
    let old_replay = PersistentReplayCounter::Nwk(NwkReplayCounter::from_verified(
        [0x91; 8],
        old_key.seq_number,
        &old_key.key,
        17,
    ));
    app.node_mut()
        .device_and_security_store_mut()
        .1
        .commit_replay_counter(old_replay)
        .unwrap();

    block_on(app.request_network_key_rotation()).unwrap();
    let staged_key = app
        .node()
        .device()
        .bdb()
        .zdo()
        .nwk()
        .security()
        .staged_key()
        .unwrap()
        .clone();
    let retained_replay = PersistentReplayCounter::Nwk(NwkReplayCounter::from_verified(
        [0x92; 8],
        staged_key.seq_number,
        &staged_key.key,
        19,
    ));
    let store = app.node_mut().device_and_security_store_mut().1;
    store.commit_replay_counter(retained_replay).unwrap();
    block_on(app.step()).unwrap();
    assert!(
        app.trust_center().network_key_rotation().is_none(),
        "rotation completion retains the old key for receive compatibility"
    );
    let retained = replay_counters(app.node_mut().device_and_security_store_mut().1);
    assert!(retained.contains(&old_replay));
    assert!(retained.contains(&retained_replay));
    let durable = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(
        durable.secondary_network_key_is_previous,
        "the old key remains durable until a subsequent update replaces it"
    );

    let trust_center_store = std::mem::take(app.trust_center_mut().store_mut());
    drop(app);

    let mut rebooted_profile = profile();
    let mut rebooted_device = coordinator_device(&mut rebooted_profile);
    let rebooted_node = ZigbeeNode::new(&mut rebooted_device, &mut security, &mut rebooted_profile);
    let mut rebooted = TrustCenterCoordinatorApp::new(
        rebooted_node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store,
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(rebooted.initialize()).unwrap();

    assert!(rebooted.trust_center().network_key_rotation().is_none());
    let retained = replay_counters(rebooted.node_mut().device_and_security_store_mut().1);
    assert!(retained.contains(&old_replay));
    assert!(retained.contains(&retained_replay));
    assert_eq!(
        rebooted
            .node()
            .device()
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        staged_key.seq_number
    );

    assert!(block_on(rebooted.request_network_key_rotation()).is_err());
    assert!(
        rebooted
            .node()
            .device()
            .aps()
            .nwk()
            .security()
            .staged_key()
            .is_none()
    );
    let broadcast_delay = u32::from(
        rebooted
            .node()
            .device()
            .aps()
            .nwk()
            .nib()
            .broadcast_delivery_time,
    ) * 1_000_000;
    block_on(
        rebooted
            .node_mut()
            .device_mut()
            .mac_mut()
            .delay_micros(broadcast_delay),
    );
    rebooted
        .node_mut()
        .device_mut()
        .mac_mut()
        .clear_tx_history();
    rebooted
        .node_mut()
        .device_and_security_store_mut()
        .1
        .fail_next_tombstone = true;
    assert!(block_on(rebooted.request_network_key_rotation()).is_err());
    assert!(
        !rebooted
            .node_mut()
            .device_and_security_store_mut()
            .1
            .fail_next_tombstone
    );
    assert!(rebooted.trust_center().network_key_rotation().is_none());
    assert!(rebooted.node().device().mac().tx_history().is_empty());
    let prepared = rebooted.node_mut().load_security_state().unwrap().unwrap();
    assert!(prepared.staged_network_key_present);
    assert!(!prepared.secondary_network_key_is_previous);
    let retained = replay_counters(rebooted.node_mut().device_and_security_store_mut().1);
    assert!(
        retained.contains(&old_replay),
        "failed tombstone remains recoverable"
    );
    assert!(retained.contains(&retained_replay));
    let trust_center_store = std::mem::take(rebooted.trust_center_mut().store_mut());
    drop(rebooted);

    let mut recovered_profile = profile();
    let mut recovered_device = coordinator_device(&mut recovered_profile);
    let node = ZigbeeNode::new(&mut recovered_device, &mut security, &mut recovered_profile);
    let mut recovered = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store,
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(recovered.initialize()).unwrap();
    let retained = replay_counters(recovered.node_mut().device_and_security_store_mut().1);
    assert!(!retained.contains(&old_replay));
    assert!(retained.contains(&retained_replay));
    block_on(recovered.step()).unwrap();
    assert!(recovered.trust_center().network_key_rotation().is_none());
    assert_eq!(
        recovered
            .node()
            .device()
            .aps()
            .nwk()
            .security()
            .active_key()
            .unwrap()
            .seq_number,
        staged_key.seq_number.wrapping_add(1)
    );
}

#[cfg(feature = "trust-center")]
#[test]
fn network_key_rotation_rearms_own_sleepy_child_and_honors_profile_window() {
    use zigbee_nwk::IndirectFrameKind;
    use zigbee_runtime::trust_center_store::NetworkKeyRotationPhase;

    const CHILD: [u8; 8] = [0x76; 8];
    const SHORT: u16 = 0x4376;
    const MAX_POLL_US: u32 = 20_000_000;
    let mut children = PersistentChildTable::new(EXTENDED_PAN_ID);
    children
        .push(persistent_child(CHILD, SHORT, false))
        .unwrap();
    let child_store = FaultChildStore::with_table(children);
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    device
        .set_network_key_forwarding_max_poll_interval_us(MAX_POLL_US)
        .unwrap();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(child_store.clone()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    app.node_mut().device_mut().mac_mut().clear_tx_history();
    block_on(app.request_network_key_rotation()).unwrap();
    let prepared = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(prepared.network_key_forwarding_pending);
    let sequence = prepared.staged_key_sequence;
    let kind = IndirectFrameKind::NetworkKeyUpdate(sequence);
    assert!(app.node().device().mac().tx_history().is_empty());
    block_on(app.step()).unwrap();
    assert_eq!(
        app.trust_center().network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
    assert!(
        app.node()
            .device()
            .aps()
            .nwk()
            .has_pending_indirect_kind(ShortAddress(SHORT), kind)
    );
    let tc_store = std::mem::take(app.trust_center_mut().store_mut());
    drop(app);

    let mut test_profile = profile();
    let mut device = coordinator_device(&mut test_profile);
    device
        .set_network_key_forwarding_max_poll_interval_us(MAX_POLL_US)
        .unwrap();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut test_profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(child_store),
        tc_store,
        &POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    block_on(app.step()).unwrap();
    assert!(
        app.node()
            .device()
            .aps()
            .nwk()
            .has_pending_indirect_kind(ShortAddress(SHORT), kind)
    );
    let mac = app.node_mut().device_mut().mac_mut();
    mac.clear_tx_history();
    mac.enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
        source_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT)),
        destination_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        lqi: 180,
        security_use: false,
        acked_without_frame_pending: false,
        ack_frame_pending: None,
    }));
    block_on(app.step()).unwrap();
    assert!(
        !app.node()
            .device()
            .aps()
            .nwk()
            .has_pending_indirect_kind(ShortAddress(SHORT), kind)
    );
    let record = app
        .node()
        .device()
        .mac()
        .tx_history()
        .iter()
        .find(|record| record.dst == MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT)))
        .expect("the restored TC must forward the key on its own child's poll");
    let (nwk, payload) = decrypt_outbound_nwk(&record.payload).unwrap();
    assert_eq!(nwk.src_addr, ShortAddress::COORDINATOR);
    assert_eq!(nwk.dst_addr, ShortAddress(SHORT));
    let (aps, header_len) = ApsHeader::parse(&payload).unwrap();
    assert!(!aps.frame_control.ack_request);
    let command = &payload[header_len..];
    assert_eq!(command[0], ApsCommandId::TransportKey as u8);
    assert_eq!(command[1], 0x01);
    assert_eq!(command[18], sequence);
    assert_eq!(&command[19..27], &[0; 8]);
    assert_eq!(&command[27..35], &LOCAL_IEEE);

    block_on(
        app.node_mut()
            .device_mut()
            .mac_mut()
            .delay_micros(30_000_000),
    );
    block_on(app.step()).unwrap();
    assert_eq!(
        app.trust_center().network_key_rotation().unwrap().phase,
        NetworkKeyRotationPhase::WaitingForPropagation
    );
    block_on(
        app.node_mut()
            .device_mut()
            .mac_mut()
            .delay_micros(10_000_000),
    );
    block_on(app.step()).unwrap();
    assert!(app.trust_center().network_key_rotation().is_none());
    assert_eq!(
        app.node().device().aps().nwk().nib().active_key_seq_number,
        sequence
    );
}

#[test]
fn repeated_secure_rejoin_failure_resets_and_clears_parent_state() {
    let mut child_table = PersistentChildTable::new(EXTENDED_PAN_ID);
    child_table
        .push(PersistentChild {
            ieee_address: [0x66; 8],
            short_address: 0x5678,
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
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(true);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, NoObserver>::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(child_table)),
        &REJOIN_POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(!app.node().device().is_joined());
    assert!(app.node().device().secure_rejoin_pending());
    assert!(
        app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| { matches!(event, DiagnosticEvent::SecureRejoinPending { failures: 1 }) })
    );

    for _ in 0..4 {
        assert!(block_on(app.step()).unwrap().is_empty());
        assert_eq!(
            app.children().store().stores,
            0,
            "a pending secured rejoin must retain the durable child snapshot"
        );
        assert_eq!(app.children().store().table.as_ref().unwrap().len(), 1);
    }

    let events = block_on(app.step()).unwrap();
    assert!(matches!(
        events.tick,
        Some(StackEvent::CommissioningComplete { success: false })
    ));
    assert!(!app.node().device().secure_rejoin_pending());
    assert_eq!(
        app.children().store().stores,
        1,
        "only the reset-time clear may replace the retained snapshot"
    );
    assert!(app.children().store().table.as_ref().unwrap().is_empty());
    assert!(app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::SecureRejoinLimitReached { failures: 2 }
        )
    }));
}

static NEVER_RESET_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 20_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 0,
};

#[test]
fn default_router_policy_never_self_resets() {
    assert_eq!(RouterPolicy::DEFAULT.secure_rejoin_failure_limit, 0);
    assert!(RouterPolicy::DEFAULT.is_valid());
    assert!(!RouterPolicy::DEFAULT.secure_rejoin_limit_reached(u8::MAX));
    assert!(!REJOIN_POLICY.secure_rejoin_limit_reached(1));
    assert!(REJOIN_POLICY.secure_rejoin_limit_reached(2));
}

#[test]
fn unlimited_secure_rejoin_backs_off_and_keeps_parent_state() {
    let mut child_table = PersistentChildTable::new(EXTENDED_PAN_ID);
    child_table
        .push(PersistentChild {
            ieee_address: [0x66; 8],
            short_address: 0x5678,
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
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    let mut security = security_store(true);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::<_, _, _, _, _, _, _, NoObserver>::new(
        node,
        PersistentChildren::new(CountingChildStore::with_table(child_table)),
        &NEVER_RESET_POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().secure_rejoin_pending());

    // Runtime-driven retries are released only on the router backoff:
    // 5 s, 10 s, then capped at 20 s, never at the runtime's 5 s cadence.
    let mut last_us = app.node().device().mac().monotonic_micros();
    let mut gaps_s = Vec::new();
    for _ in 0..200 {
        let events = block_on(app.step()).unwrap();
        if matches!(
            events.tick,
            Some(StackEvent::CommissioningComplete { success: false })
        ) {
            let now_us = app.node().device().mac().monotonic_micros();
            gaps_s.push(now_us.wrapping_sub(last_us).div_ceil(1_000_000));
            last_us = now_us;
            if gaps_s.len() == 5 {
                break;
            }
        }
        assert!(
            app.node().device().secure_rejoin_pending(),
            "a never-reset router must keep its secured rejoin pending"
        );
    }
    assert_eq!(gaps_s, [5, 10, 20, 20, 20]);
    assert!(app.node().device().secure_rejoin_pending());
    assert_eq!(
        app.children().store().stores,
        0,
        "an unlimited rejoin must never clear the durable child snapshot"
    );
    assert_eq!(app.children().store().table.as_ref().unwrap().len(), 1);
    assert!(!app.parts().diagnostics.events.iter().any(|event| {
        matches!(
            event,
            DiagnosticEvent::SecureRejoinLimitReached { .. } | DiagnosticEvent::FactoryReset
        )
    }));
}

#[cfg(feature = "trust-center")]
mod key_power_cuts {
    use super::*;
    use zigbee_runtime::security_store::ReplayCounterTombstone;
    use zigbee_runtime::trust_center_store::NetworkKeyRotationPhase;

    const CHILD: [u8; 8] = [0x76; 8];
    const SHORT: u16 = 0x4376;
    const MAX_POLL_US: u32 = 20_000_000;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Journal {
        Security,
        Replay,
        Tombstone,
        TrustCenter,
        Children,
    }

    #[derive(Default)]
    struct Cuts {
        active: bool,
        fail_at: Option<usize>,
        failed: bool,
        trace: Vec<Journal>,
    }

    impl Cuts {
        fn arm(&mut self, fail_at: Option<usize>) {
            *self = Self {
                active: true,
                fail_at,
                ..Default::default()
            };
        }

        fn before_commit(&mut self, journal: Journal) -> bool {
            if !self.active {
                return false;
            }
            self.trace.push(journal);
            if self.fail_at == Some(self.trace.len() - 1) {
                self.failed = true;
                self.active = false;
            }
            self.failed
        }

        fn finish(&mut self, result: Result<(), RouterAppError>) -> Vec<Journal> {
            self.active = false;
            if let Some(index) = self.fail_at {
                assert!(self.failed, "cut {index} was not reached: {:?}", self.trace);
                assert!(
                    result.is_err(),
                    "cut {index} was swallowed: {:?}",
                    self.trace
                );
            } else {
                result.unwrap();
            }
            self.trace.clone()
        }
    }

    #[derive(Clone, Default)]
    struct CutStore<S> {
        inner: S,
        cuts: Rc<RefCell<Cuts>>,
    }

    impl<S: SecurityStateStore> SecurityStateStore for CutStore<S> {
        fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
            self.inner.load()
        }

        fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
            if self.cuts.borrow_mut().before_commit(Journal::Security) {
                return Err(SecurityStoreError::Hardware);
            }
            self.inner.store(state)
        }

        fn visit_replay_counters(
            &mut self,
            visitor: &mut dyn FnMut(PersistentReplayCounter),
        ) -> Result<(), SecurityStoreError> {
            self.inner.visit_replay_counters(visitor)
        }

        fn commit_replay_counter(
            &mut self,
            replay: PersistentReplayCounter,
        ) -> Result<(), SecurityStoreError> {
            if self.cuts.borrow_mut().before_commit(Journal::Replay) {
                return Err(SecurityStoreError::Hardware);
            }
            self.inner.commit_replay_counter(replay)
        }

        fn tombstone_replay_counters(
            &mut self,
            tombstone: ReplayCounterTombstone,
        ) -> Result<(), SecurityStoreError> {
            if self.cuts.borrow_mut().before_commit(Journal::Tombstone) {
                return Err(SecurityStoreError::Hardware);
            }
            self.inner.tombstone_replay_counters(tombstone)
        }
    }

    impl<S: TrustCenterDeviceStore> TrustCenterDeviceStore for CutStore<S> {
        fn load_into(
            &mut self,
            state: &mut PersistentTrustCenterState,
        ) -> Result<bool, TrustCenterStoreError> {
            self.inner.load_into(state)
        }

        fn store(
            &mut self,
            state: &PersistentTrustCenterState,
        ) -> Result<(), TrustCenterStoreError> {
            if self.cuts.borrow_mut().before_commit(Journal::TrustCenter) {
                return Err(TrustCenterStoreError::Hardware);
            }
            self.inner.store(state)
        }

        fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
            self.inner.clear()
        }
    }

    impl<S: ChildTableStore> ChildTableStore for CutStore<S> {
        fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
            self.inner.load()
        }

        fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
            if self.cuts.borrow_mut().before_commit(Journal::Children) {
                return Err(ChildStoreError::Hardware);
            }
            self.inner.store(table)
        }
    }

    struct Stores {
        security: CutStore<RamSecurityStateStore>,
        children: CutStore<FaultChildStore>,
        tc: CutStore<RamTrustCenterDeviceStore>,
        cuts: Rc<RefCell<Cuts>>,
    }

    impl Stores {
        fn new() -> Self {
            let cuts = Rc::new(RefCell::new(Cuts::default()));
            let mut security = RamSecurityStateStore::new();
            security.store(&commissioned_coordinator_state()).unwrap();
            let mut children = PersistentChildTable::new(EXTENDED_PAN_ID);
            children
                .push(persistent_child(CHILD, SHORT, false))
                .unwrap();
            Self {
                security: CutStore {
                    inner: security,
                    cuts: cuts.clone(),
                },
                children: CutStore {
                    inner: FaultChildStore::with_table(children),
                    cuts: cuts.clone(),
                },
                tc: CutStore {
                    inner: RamTrustCenterDeviceStore::new(),
                    cuts: cuts.clone(),
                },
                cuts,
            }
        }
    }

    type CutApp<'a> = TrustCenterCoordinatorApp<
        'a,
        MockMac,
        CutStore<RamSecurityStateStore>,
        TestProfile,
        CutStore<FaultChildStore>,
        CutStore<RamTrustCenterDeviceStore>,
        NoStatus,
        TestSupervisor,
        NoDiagnostics,
    >;

    fn app<'a>(
        stores: &'a mut Stores,
        device: &'a mut ZigbeeDevice<MockMac, Router>,
        profile: &'a mut TestProfile,
    ) -> CutApp<'a> {
        device
            .set_network_key_forwarding_max_poll_interval_us(MAX_POLL_US)
            .unwrap();
        TrustCenterCoordinatorApp::new(
            ZigbeeNode::new(device, &mut stores.security, profile),
            PersistentChildren::new(stores.children.clone()),
            std::mem::take(&mut stores.tc),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store()
    }

    fn poll_child(app: &mut CutApp<'_>) -> Result<(), RouterAppError> {
        app.node_mut()
            .device_mut()
            .mac_mut()
            .enqueue_command_event(MacCommandEvent::DataRequest(MlmeDataRequestIndication {
                source_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT)),
                destination_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
                lqi: 180,
                security_use: false,
                acked_without_frame_pending: false,
                ack_frame_pending: None,
            }));
        block_on(app.step()).map(|_| ())
    }

    fn nwk_counters(mac: &MockMac) -> Vec<u32> {
        mac.tx_history()
            .iter()
            .filter_map(|record| {
                let (header, len) = NwkHeader::parse(record.payload.as_slice()).unwrap();
                header.frame_control.security.then(|| {
                    NwkSecurityHeader::parse(&record.payload.as_slice()[len..])
                        .unwrap()
                        .0
                        .frame_counter
                })
            })
            .collect()
    }

    fn rotation_cut(fail_at: Option<usize>) -> Vec<Journal> {
        let mut stores = Stores::new();
        let cuts = stores.cuts.clone();
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let mut running = app(&mut stores, &mut device, &mut test_profile);
        block_on(running.initialize()).unwrap();
        let initial = running.node_mut().load_security_state().unwrap().unwrap();
        running.node_mut().device_mut().mac_mut().clear_tx_history();
        cuts.borrow_mut().arm(fail_at);
        let result = block_on(async {
            running.request_network_key_rotation().await?;
            running.step().await?;
            assert_eq!(
                running.trust_center().network_key_rotation().unwrap().phase,
                NetworkKeyRotationPhase::WaitingForPropagation
            );
            poll_child(&mut running)?;
            assert!(
                running
                    .node()
                    .device()
                    .mac()
                    .tx_history()
                    .iter()
                    .any(|frame| frame.indirect)
            );
            running
                .node_mut()
                .device_mut()
                .mac_mut()
                .delay_micros(2 * MAX_POLL_US)
                .await;
            running.step().await?;
            assert!(running.trust_center().network_key_rotation().is_none());
            Ok(())
        });
        let trace = cuts.borrow_mut().finish(result);
        let persisted = running.node_mut().load_security_state().unwrap().unwrap();
        let tc_state = running
            .trust_center_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap();
        if persisted.key_sequence != initial.key_sequence {
            assert!(persisted.secondary_network_key_is_previous);
            assert_eq!(persisted.staged_network_key, initial.network_key);
            assert!(
                tc_state.rotation().is_none_or(|rotation| {
                    rotation.phase == NetworkKeyRotationPhase::Activating
                })
            );
        } else if let Some(rotation) = tc_state.rotation() {
            assert!(persisted.staged_network_key_present);
            assert_eq!(persisted.staged_key_sequence, rotation.target_sequence);
        }
        let before = nwk_counters(running.node().device().mac());
        let tc = std::mem::take(running.trust_center_mut().store_mut());
        drop(running);
        stores.tc = tc;

        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let mut recovered = app(&mut stores, &mut device, &mut test_profile);
        block_on(recovered.initialize()).unwrap();
        assert!(
            recovered
                .node()
                .device()
                .aps()
                .nwk()
                .nib()
                .outgoing_frame_counter
                >= persisted.global_counter_limit
        );
        if !persisted.staged_network_key_present {
            // The first preparation never committed, so no transaction existed
            // on disk. A fresh request is required, not invented by restore.
            assert!(recovered.trust_center().network_key_rotation().is_none());
            block_on(recovered.request_network_key_rotation()).unwrap();
        }
        block_on(recovered.step()).unwrap();
        poll_child(&mut recovered).unwrap();
        if let Some(rotation) = recovered.trust_center().network_key_rotation() {
            assert_eq!(
                rotation.phase,
                NetworkKeyRotationPhase::WaitingForPropagation
            );
            assert_eq!(
                recovered
                    .node()
                    .device()
                    .aps()
                    .nwk()
                    .nib()
                    .active_key_seq_number,
                initial.key_sequence
            );
            block_on(
                recovered
                    .node_mut()
                    .device_mut()
                    .mac_mut()
                    .delay_micros(2 * MAX_POLL_US),
            );
            block_on(recovered.step()).unwrap();
        }
        assert!(recovered.trust_center().network_key_rotation().is_none());
        let completed = recovered.node_mut().load_security_state().unwrap().unwrap();
        assert_eq!(completed.key_sequence, initial.key_sequence.wrapping_add(1));
        assert!(completed.secondary_network_key_is_previous);
        assert_eq!(completed.staged_network_key, initial.network_key);
        assert_eq!(completed.staged_key_sequence, initial.key_sequence);
        if persisted.staged_network_key_present && !persisted.secondary_network_key_is_previous {
            assert_eq!(completed.network_key, persisted.staged_network_key);
        }
        assert_eq!(completed.extended_pan_id, initial.extended_pan_id);
        let after = nwk_counters(recovered.node().device().mac());
        if let (Some(before), Some(after)) = (before.iter().max(), after.iter().min()) {
            assert!(
                after > before,
                "reboot reused a transmitted counter at cut {fail_at:?}"
            );
        }
        assert!(
            recovered
                .coordinator()
                .children()
                .store()
                .inner
                .table()
                .unwrap()
                .child(&CHILD)
                .is_some()
        );
        trace
    }

    #[test]
    fn sleepy_rotation_recovers_at_every_security_and_tc_commit() {
        let control = rotation_cut(None);
        assert!(control.contains(&Journal::Security));
        assert!(control.contains(&Journal::TrustCenter));
        assert!(control.len() <= 32, "keep the sweep bounded: {control:?}");
        for index in 0..control.len() {
            assert_eq!(rotation_cut(Some(index)), control[..=index], "cut {index}");
        }
    }

    fn announce(counter: u32) -> MacFrame {
        let mut aps = [0u8; 32];
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                delivery_mode: ApsDeliveryMode::Broadcast as u8,
                ..Default::default()
            },
            dst_endpoint: Some(0),
            cluster_id: Some(0x0013),
            profile_id: Some(0),
            src_endpoint: Some(0),
            aps_counter: counter as u8,
            ..Default::default()
        };
        let len = header.serialize(&mut aps);
        aps[len] = counter as u8;
        aps[len + 1..len + 3].copy_from_slice(&SHORT.to_le_bytes());
        aps[len + 3..len + 11].copy_from_slice(&CHILD);
        aps[len + 11] = 0x80;
        secured_nwk_frame(
            NwkFrameType::Data,
            ShortAddress(SHORT),
            CHILD,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            counter as u8,
            counter,
            &aps[..len + 12],
        )
    }

    fn receive_announce(app: &mut CutApp<'_>, counter: u32) -> Result<(), RouterAppError> {
        let mac = app.node_mut().device_mut().mac_mut();
        mac.set_rx_delay_us(0);
        mac.enqueue_rx(McpsDataIndication {
            src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT)),
            dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
            lqi: 200,
            payload: announce(counter),
            security_use: false,
        });
        let result = block_on(app.step()).map(|_| ());
        app.node_mut()
            .device_mut()
            .mac_mut()
            .set_rx_delay_us(u32::MAX);
        result
    }

    fn pending(app: &mut CutApp<'_>) -> bool {
        app.trust_center_mut()
            .store_mut()
            .load()
            .unwrap()
            .unwrap()
            .device(&CHILD)
            .unwrap()
            .network_key_pending
    }

    fn initial_completion_cut(fail_at: Option<usize>) -> Vec<Journal> {
        let mut stores = Stores::new();
        let cuts = stores.cuts.clone();
        {
            let mut test_profile = profile();
            let mut device = coordinator_device(&mut test_profile);
            let mut running = app(&mut stores, &mut device, &mut test_profile);
            block_on(running.initialize()).unwrap();
            running
                .provision_trust_center_link_key(CHILD, [0x64; 16])
                .unwrap();
            let store = running.trust_center_mut().store_mut();
            let mut snapshot = store.load().unwrap().unwrap();
            let child = snapshot.device_mut(&CHILD).unwrap();
            child.device.parent_address = LOCAL_IEEE;
            child.device.short_address = ShortAddress(SHORT);
            child.network_key_pending = true;
            store.store(&snapshot).unwrap();
            let tc = std::mem::take(store);
            drop(running);
            stores.tc = tc;
        }
        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let mut running = app(&mut stores, &mut device, &mut test_profile);
        block_on(running.initialize()).unwrap();
        poll_child(&mut running).unwrap();
        assert!(
            running
                .node()
                .device()
                .mac()
                .tx_history()
                .iter()
                .any(|frame| frame.indirect)
        );
        assert!(
            pending(&mut running),
            "MAC delivery is not authenticated completion"
        );
        cuts.borrow_mut().arm(fail_at);
        let result = receive_announce(&mut running, 1);
        let trace = cuts.borrow_mut().finish(result);
        assert_eq!(pending(&mut running), fail_at.is_some());
        // Incoming NWK floors are RAM-only: nothing about the announcement
        // reaches the security journal.
        assert!(
            !nwk_replay_sources(running.node_mut().device_and_security_store_mut().1)
                .contains(&CHILD)
        );
        let tc = std::mem::take(running.trust_center_mut().store_mut());
        drop(running);
        stores.tc = tc;

        let mut test_profile = profile();
        let mut device = coordinator_device(&mut test_profile);
        let mut recovered = app(&mut stores, &mut device, &mut test_profile);
        block_on(recovered.initialize()).unwrap();
        poll_child(&mut recovered).unwrap();
        assert_eq!(
            pending(&mut recovered),
            fail_at.is_some(),
            "neither restore nor a second MAC delivery may close the intent"
        );
        if fail_at.is_some() {
            // The reboot forgot the RAM NWK floor, so the same announcement
            // is fresh again and completes the still-durable intent once.
            receive_announce(&mut recovered, 1).unwrap();
            assert!(!pending(&mut recovered));
            receive_announce(&mut recovered, 2).unwrap();
        }
        assert!(!pending(&mut recovered));
        assert_eq!(
            recovered
                .trust_center_mut()
                .store_mut()
                .load()
                .unwrap()
                .unwrap()
                .device(&CHILD)
                .unwrap()
                .is_router,
            Some(false)
        );
        assert!(
            recovered
                .coordinator()
                .children()
                .store()
                .inner
                .table()
                .unwrap()
                .child(&CHILD)
                .is_some()
        );
        trace
    }

    #[test]
    fn sleepy_initial_completion_recovers_at_every_tc_commit() {
        let control = initial_completion_cut(None);
        assert!(
            !control.contains(&Journal::Replay),
            "incoming NWK floors are RAM-only: {control:?}"
        );
        assert!(control.contains(&Journal::TrustCenter));
        assert!(control.len() <= 16, "keep the sweep bounded: {control:?}");
        for index in 0..control.len() {
            assert_eq!(
                initial_completion_cut(Some(index)),
                control[..=index],
                "cut {index}"
            );
        }
    }
}

fn leave_request_frame(rejoin: bool, counter: u32) -> MacFrame {
    let command = [
        NwkCommandId::Leave as u8,
        LeaveCommand {
            remove_children: false,
            request: true,
            rejoin,
        }
        .serialize(),
    ];
    secured_nwk_frame(
        NwkFrameType::Command,
        ShortAddress::COORDINATOR,
        COORDINATOR_IEEE,
        ShortAddress(SHORT_ADDRESS),
        counter as u8,
        counter,
        &command,
    )
}

fn commissioning_attempts(events: &[DiagnosticEvent]) -> usize {
    events
        .iter()
        .filter(|event| matches!(event, DiagnosticEvent::CommissioningAttempt { .. }))
        .count()
}

#[test]
fn leave_without_rejoin_stays_factory_new_until_commissioning_is_requested() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &FAST_RETRY_POLICY, parts)
        .unwrap()
        .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    assert!(!app.awaiting_commissioning_request());
    assert!(
        !app.request_commissioning(),
        "a joined router ignores a commissioning request"
    );
    let attempts_before = commissioning_attempts(&app.parts().diagnostics.events);

    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: leave_request_frame(false, 61),
        security_use: false,
    });
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.incoming, Some(StackEvent::LeaveRequested)));
    assert!(!app.node().device().is_joined());
    assert!(
        !app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned,
        "Leave without rejoin commits factory-new state"
    );
    assert!(app.awaiting_commissioning_request());
    assert!(
        app.parts()
            .diagnostics
            .events
            .contains(&DiagnosticEvent::AwaitingCommissioningRequest)
    );
    assert!(
        !app.parts()
            .diagnostics
            .events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::RetryScheduled { delay_ms: 0, .. }))
    );

    // Far beyond the 40..80 ms retry policy: no automatic network search.
    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    for _ in 0..50 {
        block_on(app.step()).unwrap();
    }
    assert_eq!(
        commissioning_attempts(&app.parts().diagnostics.events),
        attempts_before,
        "a removed router must wait for an explicit commissioning request"
    );
    assert!(!app.node().device().is_joined());
    assert!(app.awaiting_commissioning_request());

    assert!(app.request_commissioning());
    assert!(!app.awaiting_commissioning_request());
    block_on(app.step()).unwrap();
    assert_eq!(
        commissioning_attempts(&app.parts().diagnostics.events),
        attempts_before + 1,
        "the explicit request starts commissioning on the next step"
    );
    assert!(
        app.parts()
            .diagnostics
            .events
            .contains(&DiagnosticEvent::CommissioningRequested)
    );
}

#[test]
fn local_leave_on_an_always_on_end_device_waits_for_a_commissioning_request() {
    let mut profile = profile();
    let mut device = always_on_end_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = AlwaysOnEndDeviceApp::new(node, &FAST_RETRY_POLICY, parts).unwrap();

    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());
    let attempts_before = commissioning_attempts(&app.parts().diagnostics.events);

    app.node_mut().device_mut().user_action(UserAction::Leave);
    let events = block_on(app.step()).unwrap();
    assert!(matches!(events.tick, Some(StackEvent::Left)));
    assert!(app.awaiting_commissioning_request());
    for _ in 0..50 {
        block_on(app.step()).unwrap();
    }
    assert_eq!(
        commissioning_attempts(&app.parts().diagnostics.events),
        attempts_before
    );

    assert!(app.request_commissioning());
    block_on(app.step()).unwrap();
    assert_eq!(
        commissioning_attempts(&app.parts().diagnostics.events),
        attempts_before + 1
    );
}

#[test]
fn product_requested_reset_still_recommissions_immediately() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &FAST_RETRY_POLICY, parts)
        .unwrap()
        .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    block_on(app.urgent_factory_reset_and_recommission()).unwrap();
    assert!(!app.awaiting_commissioning_request());
    let attempts_before = commissioning_attempts(&app.parts().diagnostics.events);
    block_on(app.step()).unwrap();
    assert_eq!(
        commissioning_attempts(&app.parts().diagnostics.events),
        attempts_before + 1
    );
}

#[test]
fn exhausted_device_annce_backs_off_instead_of_resetting_in_a_tight_loop() {
    let mut profile = profile();
    let mut device = parent_device(&mut profile);
    script_fresh_router_join(&mut device);
    // Association and Transport Key succeed; every Device_annce transmit fails.
    device.mac_mut().set_tx_failures(u32::MAX);
    let mut security = RamSecurityStateStore::new();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        NoStatus,
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = ParentRouterApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        &POLICY,
        parts,
    )
    .unwrap()
    .with_test_gp_store();

    block_on(app.initialize()).unwrap();
    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    assert!(
        app.node()
            .device()
            .steering_diagnostics()
            .device_annce_exhausted(),
        "the scripted join must fail at Device_annce"
    );
    assert!(!app.node().device().is_joined());
    assert!(!app.factory_reset_pending());
    let events = &app.parts().diagnostics.events;
    assert_eq!(
        events
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::FactoryReset))
            .count(),
        1,
        "the partial join is discarded exactly once"
    );
    assert!(events.iter().any(|event| matches!(
        event,
        DiagnosticEvent::RetryScheduled {
            delay_ms: 5_000,
            ..
        }
    )));
    assert!(
        !events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::RetryScheduled { delay_ms: 0, .. })),
        "a repeatable announce failure must not recommission immediately"
    );
    assert_eq!(commissioning_attempts(events), 1);

    // The 5 s backoff is pending: bounded 20 ms steps do not start steering
    // again, and no further factory reset (security journal write) happens.
    for _ in 0..10 {
        block_on(app.step()).unwrap();
    }
    let events = &app.parts().diagnostics.events;
    assert_eq!(commissioning_attempts(events), 1);
    assert_eq!(
        events
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::FactoryReset))
            .count(),
        1
    );
}

// ── NWK Leave authority (R22 §3.6.1.10.3 / §3.6.1.10.4) ─────────────────

/// A neighbouring router that is not this router's parent.
const OTHER_ROUTER: ShortAddress = ShortAddress(0x5555);
const OTHER_ROUTER_IEEE: [u8; 8] = [0x02, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55];

/// Never gives up a secured rejoin within any test horizon, independently of
/// the default give-up limit of the policy under test.
static PATIENT_REJOIN_POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 20_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: u8::MAX,
    idle_maintenance_ms: 0,
};

fn leave_frame(
    source: ShortAddress,
    source_ieee: [u8; 8],
    destination: ShortAddress,
    leave: LeaveCommand,
    counter: u32,
) -> MacFrame {
    let command = [NwkCommandId::Leave as u8, leave.serialize()];
    secured_nwk_frame(
        NwkFrameType::Command,
        source,
        source_ieee,
        destination,
        counter as u8,
        counter,
        &command,
    )
}

type LeaveTestApp<'a> = RelayRouterApp<
    'a,
    MockMac,
    RamSecurityStateStore,
    TestProfile,
    RecordingStatus,
    TestSupervisor,
    RecordingDiagnostics,
>;

fn deliver(
    app: &mut LeaveTestApp<'_>,
    source: ShortAddress,
    frame: MacFrame,
) -> router_app::StepEvents {
    let mac = app.node_mut().device_mut().mac_mut();
    mac.set_rx_delay_us(0);
    mac.enqueue_rx(McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), source),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: frame,
        security_use: false,
    });
    block_on(app.step()).unwrap()
}

/// Let the application run with an idle radio for `steps` service slices.
fn run_idle(app: &mut LeaveTestApp<'_>, steps: usize) {
    app.node_mut()
        .device_mut()
        .mac_mut()
        .set_rx_delay_us(u32::MAX);
    for _ in 0..steps {
        block_on(app.step()).unwrap();
    }
}

fn factory_resets(events: &[DiagnosticEvent]) -> usize {
    events
        .iter()
        .filter(|event| matches!(event, DiagnosticEvent::FactoryReset))
        .count()
}

/// Regression: a router used to treat its join parent's Leave indication as
/// the loss of its own network, start a secured rejoin and, once that failed
/// `secure_rejoin_failure_limit` times, factory-reset. R22 §3.6.1.10.3 keeps a
/// router on the network unless that parent also removed its children.
#[test]
fn router_keeps_its_network_when_its_parent_leaves() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &RouterPolicy::DEFAULT, parts)
        .unwrap()
        .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());

    let parent_left = LeaveCommand {
        remove_children: false,
        request: false,
        rejoin: false,
    };
    let events = deliver(
        &mut app,
        ShortAddress::COORDINATOR,
        leave_frame(
            ShortAddress::COORDINATOR,
            COORDINATOR_IEEE,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            parent_left,
            61,
        ),
    );
    assert!(events.incoming.is_none());
    // Well past the default policy's three 5 s rejoin retries.
    run_idle(&mut app, 3_000);

    assert!(app.node().device().is_joined());
    let state = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(state.commissioned);
    assert!(!state.rejoin_pending);
    assert_eq!(state.network_key, NETWORK_KEY);
    assert_eq!(state.short_address, SHORT_ADDRESS);
    let diagnostics = &app.parts().diagnostics.events;
    assert_eq!(factory_resets(diagnostics), 0);
    assert!(!diagnostics.iter().any(|event| matches!(
        event,
        DiagnosticEvent::StackEvent(_) | DiagnosticEvent::SecureRejoinFailed { .. }
    )));
}

/// R22 §3.6.1.10.4: Leave with rejoin = 1 keeps every network attribute.
/// While the rejoin keeps failing the runtime retries on its timer and the
/// stored network, key and rejoin intent stay intact; only the product's
/// explicit give-up limit may ever discard them.
#[test]
fn leave_with_rejoin_keeps_network_state_while_the_rejoin_fails() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &PATIENT_REJOIN_POLICY, parts)
        .unwrap()
        .with_test_gp_store();
    block_on(app.initialize()).unwrap();

    let events = deliver(
        &mut app,
        ShortAddress::COORDINATOR,
        leave_request_frame(true, 61),
    );
    assert!(matches!(events.incoming, Some(StackEvent::RejoinRequested)));
    // About a minute of an unreachable network.
    run_idle(&mut app, 3_000);

    let state = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(
        state.commissioned,
        "rejoin = 1 must not discard the network"
    );
    assert!(state.rejoin_pending);
    assert_eq!(state.network_key, NETWORK_KEY);
    assert_eq!(state.extended_pan_id, EXTENDED_PAN_ID);
    assert!(state.tclk_present);
    let diagnostics = &app.parts().diagnostics.events;
    assert_eq!(factory_resets(diagnostics), 0);
    let retries = diagnostics
        .iter()
        .filter(|event| matches!(event, DiagnosticEvent::SecureRejoinRetryFailed { .. }))
        .count();
    assert!(retries >= 2, "the rejoin is retried ({retries})");
    assert!(
        retries <= 13,
        "retries are paced by the 5 s timer, not a tight loop ({retries})"
    );
}

/// Without a router parent in the way the coordinator, which is the Trust
/// Center, still removes a router with Leave rejoin = 0 and the router
/// commits factory-new state, as for a Leave from its parent.
#[test]
fn trust_center_leave_without_rejoin_removes_a_router_behind_another_router() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = RamSecurityStateStore::new();
    let mut state = commissioned_router_state(false);
    state.parent_address = OTHER_ROUTER.0;
    state.depth = 2;
    security.store(&state).unwrap();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &FAST_RETRY_POLICY, parts)
        .unwrap()
        .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    assert!(app.node().device().is_joined());

    let events = deliver(&mut app, OTHER_ROUTER, leave_request_frame(false, 61));

    assert!(matches!(events.incoming, Some(StackEvent::LeaveRequested)));
    assert!(!app.node().device().is_joined());
    assert!(
        !app.node_mut()
            .load_security_state()
            .unwrap()
            .unwrap()
            .commissioned
    );
}

/// A Leave request from a router that is neither our parent nor the Trust
/// Center has no authority over this router and changes nothing.
#[test]
fn leave_request_from_an_unrelated_router_is_ignored() {
    let mut profile = profile();
    let mut device = relay_device(&mut profile);
    let mut security = security_store(false);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(
        RecordingStatus::default(),
        TestSupervisor::default(),
        RecordingDiagnostics::default(),
    );
    let mut app = RelayRouterApp::new(node, NoChildren, &RouterPolicy::DEFAULT, parts)
        .unwrap()
        .with_test_gp_store();
    block_on(app.initialize()).unwrap();

    for rejoin in [false, true] {
        let leave = LeaveCommand {
            remove_children: false,
            request: true,
            rejoin,
        };
        let events = deliver(
            &mut app,
            OTHER_ROUTER,
            leave_frame(
                OTHER_ROUTER,
                OTHER_ROUTER_IEEE,
                ShortAddress(SHORT_ADDRESS),
                leave,
                61 + u32::from(rejoin),
            ),
        );
        assert!(events.incoming.is_none());
    }
    run_idle(&mut app, 500);

    assert!(app.node().device().is_joined());
    let state = app.node_mut().load_security_state().unwrap().unwrap();
    assert!(state.commissioned);
    assert!(!state.rejoin_pending);
    assert_eq!(factory_resets(&app.parts().diagnostics.events), 0);
}

/// The coordinator NCPs' idle policy: maintenance every 250 ms while idle.
#[cfg(all(feature = "trust-center", feature = "idle-maintenance"))]
static IDLE_POLICY: RouterPolicy = RouterPolicy {
    idle_maintenance_ms: 250,
    ..POLICY
};

/// An idle Trust Center coordinator reads the Trust Center's readiness at
/// every step, not from the last step's quiescence: a Trust Center closed
/// after it (a failed commit whose reload failed, as a journal compaction
/// can) is initialized again by the very next step, not by the next
/// maintenance an idle interval later.
#[cfg(all(feature = "trust-center", feature = "idle-maintenance"))]
#[test]
fn an_idle_trust_center_coordinator_reopens_a_closed_trust_center_at_once() {
    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store.clone(),
        &IDLE_POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    assert!(app.trust_center().is_initialized());
    // Settled: an idle step, then the maintenance's step; the next step is
    // idle again with a whole interval ahead.
    let mut idle_seen = false;
    let mut settled = false;
    for _ in 0..200 {
        block_on(app.step()).unwrap();
        if app.last_step_idle() {
            idle_seen = true;
        } else if idle_seen {
            settled = true;
            break;
        }
    }
    assert!(settled, "never idle: {:?}", app.maintenance_counters());

    trust_center_store.forget();
    trust_center_store.fail_next_store();
    assert!(
        app.provision_trust_center_link_key([0x80; 8], [0x90; 16])
            .is_err()
    );
    assert!(!app.trust_center().is_initialized());

    block_on(app.step()).unwrap();
    assert!(!app.last_step_idle());
    assert!(app.trust_center().is_initialized());
}

/// While a Trust Center deadline runs (here an install-code admission key
/// ageing out), an idle coordinator's windows end at the Trust Center's
/// next aging second (its own clock, not the stack tick's): the key ages
/// on time, not at the next maintenance up to an idle interval later.
#[cfg(all(feature = "trust-center", feature = "idle-maintenance"))]
#[test]
fn an_idle_trust_center_coordinator_ages_trust_center_deadlines_on_time() {
    let trust_center_store = FaultTrustCenterStore::default();
    let mut security = RamSecurityStateStore::new();
    security.store(&commissioned_coordinator_state()).unwrap();
    let mut profile = profile();
    let mut device = coordinator_device(&mut profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(CountingChildStore::default()),
        trust_center_store.clone(),
        &IDLE_POLICY,
        RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
    )
    .unwrap()
    .with_test_gp_store();
    block_on(app.initialize()).unwrap();
    for _ in 0..40 {
        block_on(app.step()).unwrap();
    }
    // Put the Trust Center's aging second out of step with the stack
    // tick's: it re-initializes (closed by a failed commit) 400 ms later.
    block_on(app.node_mut().device_mut().mac_mut().delay_micros(400_000));
    trust_center_store.forget();
    trust_center_store.fail_next_store();
    assert!(
        app.provision_trust_center_link_key([0x80; 8], [0x90; 16])
            .is_err()
    );
    block_on(app.step()).unwrap();
    assert!(app.trust_center().is_initialized());

    const JOINER: [u8; 8] = [0x81; 8];
    {
        let (trust_center, device) = app.trust_center_and_device_mut();
        trust_center
            .set_install_key(device, JOINER, [0x42; 16], 4)
            .unwrap();
    }
    macro_rules! now {
        ($app:expr) => {
            $app.node().device().mac().monotonic_micros()
        };
    }
    macro_rules! remaining {
        ($app:expr) => {
            $app.trust_center()
                .table()
                .install_key(&JOINER)
                .map_or(0, |entry| entry.remaining_secs)
        };
    }
    let start = now!(app);
    let mut boundary = start.wrapping_add(app.trust_center().next_aging_us(start).unwrap());
    let mut last = remaining!(app);
    let mut late = Vec::new();
    while last != 0 && now!(app).wrapping_sub(start) < 6_000_000 {
        block_on(app.step()).unwrap();
        let current = remaining!(app);
        if current != last {
            late.push(now!(app).wrapping_sub(boundary));
            boundary = boundary.wrapping_add(1_000_000);
            last = current;
        }
    }
    assert_eq!(last, 0, "aged out");
    assert_eq!(late.len(), 4, "{late:?}");
    // Each second aged within one 20 ms window of the Trust Center's.
    assert!(
        late.iter()
            .all(|&us| us <= IDLE_POLICY.max_receive_slice_us),
        "{late:?} us late"
    );
}

//! The NCP against the zigbee-zrhp host link over an in-memory pipe, with
//! the real Trust Center coordinator on a mock MAC.

use ncp_coordinator_app::port::CoordinatorPort;
use ncp_coordinator_app::tc::TcPort;
use ncp_coordinator_app::{LogRing, Ncp, NcpIdentity};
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
use zigbee_zrhp::codec::{Bytes8, Rest};
use zigbee_zrhp::link::LinkConfig;
use zigbee_zrhp::msg::data::{ApsDataRequest, ApsDst, EvtApsDataConfirm};
use zigbee_zrhp::msg::diag::{DiagGetCounters, DiagGetCountersRsp, DiagResetCounters};
use zigbee_zrhp::msg::log::{EvtLogDropped, EvtLogRecord, LogConfig};
use zigbee_zrhp::msg::network::{
    EvtNetworkState, NwkEnergyScan, NwkForm, NwkGetInfoRsp, NwkInit, NwkInitRsp,
    NwkSetManufacturerCode,
};
use zigbee_zrhp::msg::security::{
    EvtFcCheckpoint, SecGetFrameCountersRsp, SecGetNetworkKey, SecLockKeyExport,
};
use zigbee_zrhp::msg::system::{
    EvtNcpReady, SysEcho, SysNegotiateReq, SysNegotiateRsp, SysSetUart, caps,
};
use zigbee_zrhp::msg::{Kind, ids};
use zigbee_zrhp::types::{Endpoint, Status};

mod support;
use support::{Host, Pipe};

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];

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

fn device(profile: &Profile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(IEEE);
    mac.set_rx_delay_us(u32::MAX);
    mac.add_energy(zigbee_mac::EdValue {
        channel: 15,
        energy: 10,
    });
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

fn identity() -> NcpIdentity {
    NcpIdentity {
        fw_version: "test",
        build_id: [0; 8],
        chip: 1,
        chip_rev: 0,
        flash_size: 4 * 1024 * 1024,
        board: "pipe",
        product: "test",
        reset_reason: 1,
        key_export: true,
        max_children: 64,
        max_tc_devices: 256,
        stack_allowed: true,
    }
}

fn clock_ms() -> u32 {
    0
}

/// A few service/drive rounds with the host pumping in between.
fn exchange<A: ncp_coordinator_app::tc::TcApp>(
    ncp: &mut Ncp<8>,
    host: &mut Host,
    port: &mut TcPort<A>,
    pipe: &mut Pipe,
    log: &LogRing<8>,
    now: &mut u64,
) {
    for _ in 0..8 {
        *now += 1_000;
        host.pump(*now, pipe);
        assert!(ncp.service(*now, pipe, port, log).is_none());
        while pollster::block_on(ncp.drive(port, || 0)) {}
        ncp.service(*now, pipe, port, log);
        host.pump(*now, pipe);
    }
}

fn aps_request(
    dst: ApsDst,
    dst_ep: u8,
    src_ep: u8,
    profile: u16,
    cluster: u16,
) -> ApsDataRequest<'static> {
    ApsDataRequest {
        dst,
        dst_ep,
        src_ep,
        profile,
        cluster,
        tx_options: 0,
        radius: 0,
        non_member_radius: 0,
        priority: 1,
        relays: None,
        alias: None,
        asdu: &[0x01, 0x00, 0x00],
    }
}

#[test]
fn host_negotiates_forms_reads_counters_and_sends_data() {
    let mut security = RamSecurityStateStore::new();
    let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
    let mut profile = profile();
    let mut device = device(&profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    // The NCP runs the GP combo; its tables need a store.
    app.set_green_power_store(&mut gp_store);
    let mut port = TcPort::new(app, IEEE, clock_ms);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut now = 1_000u64;
    let mut ncp = Ncp::<8>::new(identity(), 0xC0FF_EE01, now);
    let mut host = Host::new(now);
    macro_rules! exchange {
        () => {
            exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now)
        };
    }

    // Handshake: the NCP announces itself first.
    exchange!();
    let ready: EvtNcpReady = host
        .event(ids::EVT_NCP_READY)
        .expect("EVT_NCP_READY")
        .event();
    assert_eq!(ready.ncp_cookie, 0xC0FF_EE01);
    assert_eq!(ready.network_state, 0);

    // Requests before SYS_NEGOTIATE are refused.
    let early = host.request_empty(ids::NWK_GET_INFO, Endpoint::Zigbee);
    exchange!();
    assert_eq!(host.response(early).status(), Status::InvalidState.to_u8());

    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"pipe-host"),
    });
    exchange!();
    let response = host.response(negotiate);
    let negotiated: SysNegotiateRsp = response.body();
    assert_eq!(negotiated.major, 1);
    assert_ne!(negotiated.ncp_caps & caps::KEY_EXPORT, 0);
    assert_ne!(negotiated.ncp_caps & caps::BACKUP_RESTORE, 0);
    assert_eq!(negotiated.ncp_caps & caps::NCP_FW_UPDATE, 0, "NoPlatform");
    // No settable TX power: no range capacities either.
    assert_eq!(negotiated.ncp_caps & caps::TX_POWER, 0, "NoPlatform");
    assert_eq!(negotiated.capacity(20), None, "tx_power_min_dbm");
    assert_eq!(negotiated.tx_power_range(), None);
    // The host's share of the APS ACK table (20 less a stack reserve of 4;
    // `compact` 12 less 4).
    let inflight = if cfg!(feature = "compact") { 8 } else { 16 };
    assert_eq!(ncp_coordinator_app::ncp::MAX_APS_INFLIGHT, inflight);
    assert_eq!(
        negotiated.capacity(1),
        Some(inflight as u32),
        "max_aps_inflight"
    );
    assert_eq!(negotiated.capacity(7), Some(0x400), "fc_stride");
    // `ncp-capacity` table sizes (spec 8.9), halved by `compact`.
    let (keys, address_map, source_routes, neighbors) = if cfg!(feature = "compact") {
        (128, 256, 64, 64)
    } else {
        (256, 512, 128, 96)
    };
    assert_eq!(negotiated.capacity(3), Some(keys), "link_key_cache");
    assert_eq!(
        negotiated.capacity(4),
        Some(address_map),
        "address_map_cache"
    );
    assert_eq!(
        negotiated.capacity(5),
        Some(source_routes),
        "source_route_cache"
    );
    assert_eq!(negotiated.capacity(11), Some(neighbors), "neighbor_table");

    // NWK_INIT on a factory-new NCP: NOT_FORMED.
    let init = host.request(&NwkInit {
        nwk_fc_floor: 0,
        aps_fc_floor: 0,
    });
    exchange!();
    assert_eq!(host.response(init).status(), Status::NotFormed.to_u8());

    // Formation with NCP-chosen identity, then EVT_NETWORK_STATE(up).
    let form = host.request(&NwkForm {
        channel_mask: 1 << 15,
        pan_id: 0xFFFF,
        ext_pan_id: [0; 8],
        network_key: [0; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    });
    exchange!();
    assert_eq!(host.response(form).status(), 0);
    let state: EvtNetworkState = host.event(ids::EVT_NETWORK_STATE).unwrap().event();
    assert_eq!((state.state, state.req_tid), (2, form));
    assert_eq!(port.state() as u8, 2);
    assert_eq!(
        port.permit_join_remaining_s(),
        0,
        "formation leaves joining closed"
    );

    // Forming again while a network exists: INVALID_STATE.
    let again = host.request(&NwkForm {
        channel_mask: 1 << 15,
        pan_id: 0x1A62,
        ext_pan_id: [1; 8],
        network_key: [2; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    });
    exchange!();
    assert_eq!(host.response(again).status(), Status::InvalidState.to_u8());

    let info = host.request_empty(ids::NWK_GET_INFO, Endpoint::Zigbee);
    exchange!();
    let info_rsp = host.response(info);
    let info: NwkGetInfoRsp = info_rsp.body();
    assert_eq!((info.state, info.short, info.channel), (2, 0x0000, 15));
    assert_eq!(info.ieee.0, IEEE);

    // Frame counters: both domains reserved, and checkpoints announced.
    let counters = host.request_empty(ids::SEC_GET_FRAME_COUNTERS, Endpoint::Zigbee);
    exchange!();
    let counters_rsp = host.response(counters);
    let counters: SecGetFrameCountersRsp = counters_rsp.body();
    assert!(counters.nwk_limit > counters.nwk_current);
    assert!(counters.aps_limit > counters.aps_current);
    assert_eq!(counters.stride, 0x400);
    let mut domains = Vec::new();
    while let Some(checkpoint) = host.event(ids::EVT_FC_CHECKPOINT) {
        let checkpoint: EvtFcCheckpoint = checkpoint.event();
        domains.push((checkpoint.domain, checkpoint.durable_limit));
    }
    assert!(domains.contains(&(1, counters.nwk_limit)), "{domains:?}");
    assert!(domains.contains(&(2, counters.aps_limit)), "{domains:?}");

    // NWK_INIT on a running network only applies the floors.
    let floor = counters.aps_limit + 0x10_0000;
    let init = host.request(&NwkInit {
        nwk_fc_floor: counters.nwk_limit + 0x5000,
        aps_fc_floor: floor,
    });
    exchange!();
    let init_rsp = host.response(init);
    assert_eq!(init_rsp.body::<NwkInitRsp>().network_state, 2);
    let after = port.frame_counters();
    assert!(after.aps_current >= floor);
    assert!(after.nwk_current >= counters.nwk_limit + 0x5000);

    // Key export, then the lock.
    let key = host.request(&SecGetNetworkKey { which: 0 });
    exchange!();
    assert_eq!(host.response(key).status(), 0);
    let bad_lock = host.request(&SecLockKeyExport { confirm: 1 });
    let lock = host.request(&SecLockKeyExport {
        confirm: 0x4B43_4F4C,
    });
    let key = host.request(&SecGetNetworkKey { which: 0 });
    exchange!();
    assert_eq!(
        host.response(bad_lock).status(),
        Status::InvalidParameter.to_u8()
    );
    assert_eq!(host.response(lock).status(), 0);
    assert_eq!(host.response(key).status(), Status::AccessDenied.to_u8());

    // A broadcast ZCL frame: accepted, then confirmed; ZDO to the NCP
    // itself is refused (no loopback).
    let data = host.request(&aps_request(ApsDst::Broadcast(0xFFFD), 0xFF, 1, 0x0104, 6));
    let loopback = host.request(&aps_request(ApsDst::Nwk(0x0000), 0, 0, 0, 5));
    exchange!();
    assert_eq!(host.response(data).status(), 0);
    assert_eq!(
        host.response(loopback).status(),
        Status::InvalidParameter.to_u8()
    );
    let confirm: EvtApsDataConfirm = host.event(ids::EVT_APS_DATA_CONFIRM).unwrap().event();
    assert_eq!((confirm.req_tid, confirm.status), (data, 0));
    // The host frame went out NWK-secured (frame control bit 9).
    let sent = ncp_coordinator_app::tc::TcApp::device(port.app())
        .aps()
        .nwk()
        .mac()
        .tx_history();
    let nwk_frame = sent.last().expect("broadcast sent").payload.as_slice();
    assert_ne!(nwk_frame[1] & 0x02, 0, "NWK security on host data");

    // Echo, an unknown ID, a wrong endpoint, and an unsupported command.
    let echo = host.request(&SysEcho {
        data: Rest(b"ping"),
    });
    let unknown = host.request_empty(0x00F0, Endpoint::System);
    let wrong = host.request_empty(ids::NWK_GET_INFO, Endpoint::System);
    // FW_* without platform firmware services (`NoPlatform`).
    let unsupported = host.request_empty(ids::FW_GET_SLOTS, Endpoint::Bulk);
    exchange!();
    assert_eq!(host.response(echo).payload, b"\x00ping");
    assert_eq!(
        host.response(unknown).status(),
        Status::UnsupportedCommand.to_u8()
    );
    assert_eq!(host.response(wrong).status(), Status::WrongEndpoint.to_u8());
    assert_eq!(
        host.response(unsupported).status(),
        Status::UnsupportedCommand.to_u8()
    );
}

/// `SYS_SET_UART` (spec 7.1): a switch that finds the transmitter still
/// busy is retried, not dropped (the host has already switched), and is
/// kept once a valid frame arrives at the new rate.
#[test]
fn a_uart_switch_waits_for_a_busy_transmitter_and_commits_on_traffic() {
    let mut security = RamSecurityStateStore::new();
    let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
    let mut profile = profile();
    let mut device = device(&profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    app.set_green_power_store(&mut gp_store);
    let mut port = TcPort::new(app, IEEE, clock_ms);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe {
        uart: Some((921_600, true)),
        uart_busy: 2,
        ..Pipe::default()
    };
    let mut now = 1_000u64;
    let mut ncp = Ncp::<8>::new(identity(), 0xC0FF_EE02, now);
    let mut host = Host::new(now);
    macro_rules! exchange {
        () => {
            exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now)
        };
    }
    exchange!();
    host.event(ids::EVT_NCP_READY).expect("EVT_NCP_READY");
    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"pipe-host"),
    });
    exchange!();
    let _: SysNegotiateRsp = host.response(negotiate).body();

    let switch = host.request(&SysSetUart {
        baud: 2_000_000,
        flow: 1,
        apply_delay_ms: 5,
    });
    exchange!();
    assert_eq!(host.response(switch).status(), Status::Success.to_u8());
    for _ in 0..4 {
        exchange!();
    }
    assert_eq!(pipe.uart_busy, 0, "retried while busy");
    assert_eq!(pipe.uart_applied, [(2_000_000, true)]);

    // Traffic at the new rate commits it: no revert after the 3 s window.
    let echo = host.request(&SysEcho {
        data: Rest(b"new rate"),
    });
    exchange!();
    assert_eq!(host.response(echo).status(), Status::Success.to_u8());
    for _ in 0..40 {
        now += 100_000;
        exchange!();
    }
    assert_eq!(pipe.uart_applied, [(2_000_000, true)], "no revert");
    assert_eq!(pipe.uart, Some((2_000_000, true)));
}

/// `SYS_SET_UART` (spec 7.1): with no valid frame at the new rate the NCP
/// reverts after 3 s, and a revert that finds the transmitter busy is
/// retried rather than dropped (the NCP would stay on a rate the host has
/// left).
#[test]
fn a_uart_revert_waits_for_a_busy_transmitter() {
    let mut security = RamSecurityStateStore::new();
    let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
    let mut profile = profile();
    let mut device = device(&profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    app.set_green_power_store(&mut gp_store);
    let mut port = TcPort::new(app, IEEE, clock_ms);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe {
        uart: Some((921_600, true)),
        ..Pipe::default()
    };
    let mut now = 1_000u64;
    let mut ncp = Ncp::<8>::new(identity(), 0xC0FF_EE03, now);
    let mut host = Host::new(now);
    macro_rules! exchange {
        () => {
            exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now)
        };
    }
    exchange!();
    host.event(ids::EVT_NCP_READY).expect("EVT_NCP_READY");
    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"pipe-host"),
    });
    exchange!();
    let _: SysNegotiateRsp = host.response(negotiate).body();
    let switch = host.request(&SysSetUart {
        baud: 2_000_000,
        flow: 1,
        apply_delay_ms: 5,
    });
    exchange!();
    assert_eq!(host.response(switch).status(), Status::Success.to_u8());
    exchange!();
    assert_eq!(pipe.uart_applied, [(2_000_000, true)]);

    // The host never reaches the NCP at the new rate: only the NCP runs,
    // and its transmitter is busy when the revert falls due.
    let mut service = |pipe: &mut Pipe, now: u64| {
        pipe.to_ncp.clear();
        ncp.service(now, pipe, &mut port, &log);
    };
    for _ in 0..29 {
        now += 100_000;
        service(&mut pipe, now);
    }
    assert_eq!(pipe.uart, Some((2_000_000, true)), "not before 3 s");
    pipe.uart_busy = 3;
    for _ in 0..3 {
        now += 100_000;
        service(&mut pipe, now);
    }
    assert_eq!(pipe.uart_busy, 0, "retried while busy");
    for _ in 0..3 {
        now += 1_000;
        service(&mut pipe, now);
    }
    assert_eq!(pipe.uart_applied, [(2_000_000, true), (921_600, true)]);
    assert_eq!(pipe.uart, Some((921_600, true)), "back on the old rate");
}

/// A negotiated session on a factory-new NCP: binds `ncp`, `host`, `port`,
/// `pipe`, `log`, `now` and an `exchange!()` macro in the caller.
macro_rules! negotiated_session {
    ($ncp:ident, $host:ident, $port:ident, $pipe:ident, $log:ident, $now:ident) => {
        negotiated_session!(
            $ncp,
            $host,
            $port,
            $pipe,
            $log,
            $now,
            LinkConfig::desktop_host()
        );
    };
    ($ncp:ident, $host:ident, $port:ident, $pipe:ident, $log:ident, $now:ident, $config:expr) => {
        let mut security = RamSecurityStateStore::new();
        let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
        let mut profile = profile();
        let mut device = device(&profile);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app = TrustCenterCoordinatorApp::new(
            node,
            PersistentChildren::new(RamChildTableStore::new()),
            RamTrustCenterDeviceStore::new(),
            &POLICY,
            RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
        )
        .unwrap();
        app.set_green_power_store(&mut gp_store);
        let mut $port = TcPort::new(app, IEEE, clock_ms);
        let $log = LogRing::<8>::new();
        let mut $pipe = Pipe::default();
        let mut $now = 1_000u64;
        let mut $ncp = Ncp::<8>::new(identity(), 0xC0FF_EE03, $now);
        let mut $host = Host::with_config($now, $config);
        exchange(
            &mut $ncp, &mut $host, &mut $port, &mut $pipe, &$log, &mut $now,
        );
        $host.event(ids::EVT_NCP_READY).expect("EVT_NCP_READY");
        let negotiate = $host.request(&SysNegotiateReq {
            major_min: 1,
            major_max: 1,
            host_caps: 0,
            name: Bytes8(b"pipe-host"),
        });
        exchange(
            &mut $ncp, &mut $host, &mut $port, &mut $pipe, &$log, &mut $now,
        );
        let _: SysNegotiateRsp = $host.response(negotiate).body();
    };
}

/// A desktop host that grants no credit for ZIGBEE: the NCP can send neither
/// events nor responses there until it does.
fn host_without_zigbee_credit() -> LinkConfig {
    LinkConfig {
        initial_credits: [0, 4, 0, 4, 4, 2],
        ..LinkConfig::desktop_host()
    }
}

/// `count` measurements of one channel: a progress event for each, then the
/// result.
fn energy_scan(count: u8) -> NwkEnergyScan {
    NwkEnergyScan {
        channel_mask: 1 << 15,
        duration_exp: 0,
        count,
    }
}

/// Spec 5.9, 6.2: events never take the room of the answers, and an endpoint
/// that is blocked does not hold up another one. A host whose outstanding
/// answers stay within `host_response_bytes` gets every one of them.
#[test]
fn every_request_is_answered_behind_blocked_events() {
    negotiated_session!(
        ncp,
        host,
        port,
        pipe,
        log,
        now,
        host_without_zigbee_credit()
    );
    // More progress events than the queue holds, and nobody reads them.
    let scan = host.request(&energy_scan(200));
    for _ in 0..30 {
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    }
    // Within the smallest budget (384 B): 48 answers of 8 B on each.
    let blocked: Vec<u16> = (0..46)
        .map(|_| host.request(&NwkSetManufacturerCode { code: 0x6D6B }))
        .collect();
    let free: Vec<u16> = (0..48)
        .map(|_| host.request(&SysEcho { data: Rest(&[]) }))
        .collect();
    exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    for tid in free {
        assert_eq!(host.response(tid).status(), 0, "SYSTEM is not blocked");
    }
    assert!(host.inbox.is_empty(), "{:?}", host.inbox);

    host.link.release_credit(Endpoint::Zigbee, 8);
    for _ in 0..4 {
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    }
    assert_eq!(host.response(scan).status(), 0);
    for tid in blocked {
        assert_eq!(host.response(tid).status(), 0);
    }
}

/// Spec 5.11: events the old session did not take are lost, and told. Both
/// kinds: still queued, and sent but not acknowledged.
#[test]
fn events_lost_with_a_session_are_reported_to_the_next_one() {
    for config in [host_without_zigbee_credit(), LinkConfig::desktop_host()] {
        negotiated_session!(ncp, host, port, pipe, log, now, config);
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
        // Three measurements and the result; the host never hears of them.
        host.request(&energy_scan(3));
        host.pump(now, &mut pipe);
        for _ in 0..8 {
            now += 1_000;
            ncp.service(now, &mut pipe, &mut port, &log);
            while pollster::block_on(ncp.drive(&mut port, || 0)) {}
            ncp.service(now, &mut pipe, &mut port, &log);
        }
        pipe.to_host.clear();
        pipe.to_ncp.clear();

        let mut host = Host::new(now);
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
        let ready = host.event(ids::EVT_NCP_READY).expect("EVT_NCP_READY");
        let ready: EvtNcpReady = ready.event();
        assert!(
            ready.dropped_indications >= 4,
            "{}",
            ready.dropped_indications
        );
    }
}

/// `LOG_CONFIG` (spec 7.10) travels on LOG: the host needs a credit there.
#[test]
fn a_host_can_send_log_config() {
    negotiated_session!(ncp, host, port, pipe, log, now);
    for _ in 0..3 {
        let config = host.request(&LogConfig {
            level: 4,
            module_mask: 0,
        });
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
        assert_eq!(host.response(config).status(), 0);
    }
}

/// `SYS_SET_UART` (spec 7.1): the answer leaves at the old rate, also
/// without a delay and with other answers queued before it.
#[test]
fn a_uart_switch_waits_for_its_own_answer() {
    negotiated_session!(ncp, host, port, pipe, log, now);
    pipe.uart = Some((921_600, true));
    for _ in 0..8 {
        host.request(&SysEcho {
            data: Rest(&[0; 64]),
        });
    }
    let switch = host.request(&SysSetUart {
        baud: 2_000_000,
        flow: 1,
        apply_delay_ms: 0,
    });
    host.pump(now, &mut pipe);
    while pipe.uart_applied.is_empty() {
        now += 1_000;
        assert!(now < 1_000_000, "never switched");
        ncp.service(now, &mut pipe, &mut port, &log);
        if pipe.uart_applied.is_empty() {
            host.pump(now, &mut pipe);
        }
    }
    pipe.to_host = std::mem::take(&mut pipe.unread_at_apply);
    host.pump(now, &mut pipe);
    assert_eq!(host.response(switch).status(), 0, "sent before the switch");
}

/// Spec 7.8: a reset covers the link's counters, and a read before it in the
/// same frame still sees the old values.
#[test]
fn a_counter_reset_covers_the_link_and_keeps_its_place() {
    negotiated_session!(ncp, host, port, pipe, log, now);
    for _ in 0..5 {
        host.request(&SysEcho { data: Rest(&[]) });
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    }
    let before = host.request(&DiagGetCounters { group_mask: 1 });
    let reset = host.request(&DiagResetCounters { group_mask: 1 });
    exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    assert_eq!(host.response(reset).status(), 0);
    let after = host.request(&DiagGetCounters { group_mask: 1 });
    exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    let mut tx_frames = |tid| {
        let response = host.response(tid);
        let counters: DiagGetCountersRsp = response.body();
        let id = |c: &zigbee_zrhp::msg::diag::Counter| c.id == 0x0101;
        counters.counters.iter().find(id).unwrap().value
    };
    let (before, after) = (tx_frames(before), tx_frames(after));
    assert!(before >= 7 && after <= 3, "{before} then {after}");
}

/// Z1 (spec 6.2): a burst of requests whose responses exceed the NCP's
/// endpoint queue is answered completely, each request exactly once,
/// `SUCCESS` while the responses fit and `BUSY` beyond; the NCP holds the
/// frame credits until there is room again. (It used to drop responses.)
#[test]
fn a_response_burst_beyond_the_queue_is_answered_in_full() {
    negotiated_session!(ncp, host, port, pipe, log, now);
    const ECHOES: u16 = 48;
    let mut tids = Vec::new();
    for index in 0..ECHOES {
        tids.push(host.request(&SysEcho {
            data: Rest(&[index as u8; 64]),
        }));
    }
    let mut answered = std::collections::HashMap::new();
    for _ in 0..100 {
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
        for message in host.inbox.drain(..) {
            if message.kind == Kind::Response && message.msg_id == ids::SYS_ECHO {
                assert!(
                    answered.insert(message.tid, message.status()).is_none(),
                    "tid {} answered twice",
                    message.tid
                );
            }
        }
        if answered.len() == tids.len() {
            break;
        }
    }
    let missing: Vec<_> = tids
        .iter()
        .filter(|tid| !answered.contains_key(tid))
        .collect();
    assert!(missing.is_empty(), "unanswered: {missing:?}");
    let busy = answered
        .values()
        .filter(|status| **status == Status::Busy.to_u8())
        .count();
    let ok = answered
        .values()
        .filter(|status| **status == Status::Success.to_u8())
        .count();
    assert_eq!(busy + ok, ECHOES as usize);
    assert!(ok >= 16, "the queue's worth is answered: {ok}");
}

/// ACK-first on a UART (spec 5.6): the NCP hands the link the line rate
/// and its transmit ring's fill level. Behind a full ring the host's
/// requests are still acknowledged at once while the responses wait; they
/// follow once the ring has drained.
#[test]
fn a_full_uart_ring_holds_responses_but_not_acks() {
    negotiated_session!(ncp, host, port, pipe, log, now);
    pipe.uart = Some((115_200, false));
    pipe.tx_pending = 4096;
    let tids: Vec<u16> = (0..8u8)
        .map(|index| {
            host.request(&SysEcho {
                data: Rest(&[index; 64]),
            })
        })
        .collect();
    exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    assert_eq!(ncp.link().line_rate(), 115_200);
    assert_eq!(
        ncp.link().rto_floor_us(),
        zigbee_zrhp::link::rto_floor_us(115_200, 1000, 25_000)
    );
    assert_eq!(host.link.tx_unacked().count(), 0, "requests acknowledged");
    assert!(
        !host.inbox.iter().any(|m| m.msg_id == ids::SYS_ECHO),
        "responses wait behind the ring"
    );
    pipe.tx_pending = 0;
    for _ in 0..20 {
        now += 20_000;
        exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now);
    }
    for tid in tids {
        assert_eq!(host.response(tid).status(), Status::Success.to_u8());
    }
    assert_eq!(ncp.link().counters().tx_retransmissions, 0);
}

/// An embedded host grants the LOG endpoint no credit at session start
/// (`LinkConfig::embedded_host`). The NCP keeps its boot records (and the
/// newest ones) until the host grants credit, instead of dropping them.
#[test]
fn boot_logs_wait_for_log_credit() {
    let mut security = RamSecurityStateStore::new();
    let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
    let mut profile = profile();
    let mut device = device(&profile);
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let mut app = TrustCenterCoordinatorApp::new(
        node,
        PersistentChildren::new(RamChildTableStore::new()),
        RamTrustCenterDeviceStore::new(),
        &POLICY,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .unwrap();
    app.set_green_power_store(&mut gp_store);
    let mut port = TcPort::new(app, IEEE, clock_ms);
    let log = LogRing::<8>::new();
    let mut pipe = Pipe::default();
    let mut now = 1_000u64;
    // The boot log, before any host.
    for n in 0..4 {
        log.push(n, 3, format_args!("boot{n}"));
    }
    let mut ncp = Ncp::<8>::new(identity(), 0xC0FF_EE02, now);
    let mut host = Host::with_config(now, LinkConfig::embedded_host());
    macro_rules! exchange {
        () => {
            exchange(&mut ncp, &mut host, &mut port, &mut pipe, &log, &mut now)
        };
    }
    exchange!();
    let negotiate = host.request(&SysNegotiateReq {
        major_min: 1,
        major_max: 1,
        host_caps: 0,
        name: Bytes8(b"embedded"),
    });
    exchange!();
    let _: SysNegotiateRsp = host.response(negotiate).body();
    // The session runs without LOG credit: nothing is sent, nothing lost
    // beyond the ring.
    for n in 0..10 {
        log.push(100 + n, 3, format_args!("run{n}"));
    }
    exchange!();
    assert!(host.event(ids::EVT_LOG_RECORD).is_none());

    host.link.release_credit(Endpoint::Log, 16);
    exchange!();
    let dropped = host.event(ids::EVT_LOG_DROPPED).expect("drops reported");
    let dropped: EvtLogDropped = dropped.event();
    assert_eq!((dropped.count, dropped.first_seq), (6, 4));
    let mut texts = Vec::new();
    while let Some(record) = host.event(ids::EVT_LOG_RECORD) {
        let record: EvtLogRecord<'_> = record.event();
        texts.push(String::from_utf8(record.text.0.to_vec()).unwrap());
    }
    assert_eq!(
        texts,
        [
            "boot0", "boot1", "boot2", "boot3", "run6", "run7", "run8", "run9"
        ]
    );
}

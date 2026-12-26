//! The ZRHP v1 NCP: link pump and command dispatch.
//!
//! [`Ncp::service`] is called from the platform loop between bounded stack
//! steps. It never blocks: it moves bytes between the host transport and
//! the link, dispatches complete requests, answers what it can from stack
//! snapshots, queues stack operations ([`Op`]) for [`Ncp::drive`], and
//! emits events (device, data, frame-counter checkpoints, logs) while the
//! host has credit for them.
//!
//! Implemented command groups (everything else is answered
//! `UNSUPPORTED_COMMAND`, never silently dropped):
//!
//! | Group | Commands |
//! |---|---|
//! | SYSTEM | `SYS_NEGOTIATE`, `SYS_GET_INFO`, `SYS_RESET`, `SYS_GET_STATUS`, `SYS_SET_CONFIG`/`SYS_GET_CONFIG` (`log_level`, `child_poll_interval_ms`, `tc_require_key_exchange`, `concentrator`), `SYS_ECHO`, `SYS_SET_UART` |
//! | DIAG | `DIAG_GET_COUNTERS`/`DIAG_RESET_COUNTERS` (link and queue groups) |
//! | NETWORK | `NWK_INIT`, `NWK_FORM` (NCP-chosen identity), `NWK_LEAVE_RESET`, `NWK_GET_INFO`, `NWK_PERMIT_JOIN` (NCP or all routers; flags bit1 install codes only), `NWK_ADD_ENDPOINT`, `NWK_SET_MANUFACTURER_CODE`, `NWK_CONCENTRATOR` ([`crate::concentrator`]); `EVT_DEVICE_JOINED`, `EVT_DEVICE_AUTHORIZED`, `EVT_DEVICE_LEFT`, `EVT_CHILD_POLL` (host opt-in, [`crate::child_poll`]) |
//! | DATA | `APS_DATA_REQUEST` → `EVT_APS_DATA_CONFIRM` (after the APS ACK outcome with `ack_request`); `EVT_APS_DATA_INDICATION` |
//! | SECURITY | `SEC_GET_NETWORK_KEY`, `SEC_GET_FRAME_COUNTERS`, `SEC_ADD_INSTALL_CODE`, `SEC_ADD_LINK_KEY`, `SEC_DERIVE_EZSP_KEY`, `SEC_LOCK_KEY_EXPORT`, `SEC_SET_INSTALL_KEY`; `EVT_FC_CHECKPOINT` |
//! | LOG | `LOG_CONFIG`; `EVT_LOG_RECORD`, `EVT_LOG_DROPPED` |
//! | GREEN POWER | all of spec 7.11, in [`crate::gp`] |

use heapless::{Deque, Vec};
use zigbee_zrhp::codec::Wire as _;
use zigbee_zrhp::codec::{Bytes8, Bytes16, List, Rest};
use zigbee_zrhp::frame::{ResetReason, TX_BUFFER_LEN};
use zigbee_zrhp::link::{Arena, Link, LinkConfig, LinkEvent, LinkState, PeerChange};
use zigbee_zrhp::msg::data::{ApsDataRequest, ApsDst, EvtApsDataConfirm, EvtApsDataIndication};
use zigbee_zrhp::msg::diag::{Counter, DiagGetCounters, DiagResetCounters};
use zigbee_zrhp::msg::log::{EvtLogDropped, EvtLogRecord, LogConfig};
use zigbee_zrhp::msg::network::{
    AckFramePending, EvtChannelChanged, EvtChildPoll, EvtDeviceJoined, EvtDeviceLeft,
    EvtEnergyScanResult, EvtNetworkState, EvtPermitJoinState, EvtRouteRecord, EvtScanProgress,
    NwkActiveScan, NwkActiveScanRsp, NwkAddEndpoint, NwkChangeChannel, NwkEnergyScan, NwkForm,
    NwkGetInfoRsp, NwkGroupMembership, NwkInit, NwkInitRsp, NwkLeaveReset, NwkPermitJoin,
    NwkRemoveDevice, NwkSetManufacturerCode, NwkSetTxPower, NwkSetTxPowerRsp, leave_reset_flags,
    permit_join_flags,
};
use zigbee_zrhp::msg::security::{
    EvtFcCheckpoint, SecAddInstallCode, SecAddInstallCodeRsp, SecAddLinkKey, SecDeriveEzspKey,
    SecDeriveEzspKeyRsp, SecGetFrameCountersRsp, SecGetNetworkKey, SecGetNetworkKeyRsp,
    SecLockKeyExport, SecSetInstallKey,
};
use zigbee_zrhp::msg::system::{
    Capacity, ConfigReadItem, ConfigStatus, EvtIndicationsDropped, EvtNcpReady, SysGetConfig,
    SysGetConfigRsp, SysGetInfoRsp, SysGetStatusRsp, SysNegotiateReq, SysNegotiateRsp, SysReset,
    SysSetConfig, SysSetConfigRsp, SysSetIeee, SysSetUart, capacity, caps, config, host_caps,
};
use zigbee_zrhp::msg::{Batch, Kind, RawMessage, home_endpoint, ids};
use zigbee_zrhp::queue::{EndpointQueues, TxQueue};
use zigbee_zrhp::types::{Endpoint, Ieee, Status};

use crate::child_poll::{Admit, PollLimiter};
use crate::log_ring::LogRing;
use crate::platform::{NcpPlatform, NoPlatform};
use crate::port::{
    CoordinatorPort, DataConfirm, DataRequest, Destination, DeviceEvent, EndpointError, FormParams,
    HostEndpoint, MAX_ASDU, NetworkState, Op, OpError,
};
use crate::route_record::RouteRecordLimiter;
use crate::stack_health::{Failing, RESTART_AFTER_MS, goes_on};
use crate::transport::{HostTransport, UartChangeError};
use zigbee_zrhp::msg::tables::EvtTblEpochChanged;

/// Link slots each direction (16; 8 with `compact`).
pub const WINDOW: usize = [16, 8][cfg!(feature = "compact") as usize];
/// Bytes of frames to the host kept until acknowledged: six full frames
/// (four with `compact`). Frames are mostly far shorter; when the arena is
/// full the link waits for acknowledgements as for a closed window.
pub const TX_STORE: usize = [4096, 2560][cfg!(feature = "compact") as usize];
/// Bytes of host frames held while an earlier frame is missing (two full
/// frames). Frames in order are lent straight from the COBS buffer; an
/// out-of-order frame that does not fit is dropped and resent by the host.
pub const RX_STORE: usize = 1280;
/// The NCP's link (spec 8.9).
pub type NcpLink = Link<WINDOW, WINDOW, Arena<TX_STORE>, Arena<RX_STORE>>;
/// Counters one `DIAG_GET_COUNTERS` response carries: 6 B each, so that
/// the response fits a frame (spec 7.8). Every group of this NCP fits (all
/// groups with PTA: 82).
pub const MAX_COUNTERS: usize = 100;
/// Bytes of queued outgoing messages per endpoint.
pub const QUEUE_BYTES: usize = [1536, 1024][cfg!(feature = "compact") as usize];
/// `max_aps_inflight`: accepted, not yet confirmed `APS_DATA_REQUEST`s,
/// and the acknowledged unicasts that may await their APS ACK at once: the
/// APS ACK table less the stack's reserve (16 of 20; 8 of 12 `compact`).
pub const MAX_APS_INFLIGHT: usize = {
    let host_share = zigbee_aps::APS_ACK_TABLE_CAPACITY - zigbee_aps::APS_ACK_STACK_RESERVE;
    if host_share < 16 { host_share } else { 16 }
};
/// Outgoing-counter reservation stride (`FRAME_COUNTER_RESERVATION_SIZE`).
pub const FC_STRIDE: u32 = 0x400;
/// ZRHP major version spoken.
pub const MAJOR: u8 = 1;
/// Minor version.
pub const MINOR: u8 = 0;
/// `SEC_LOCK_KEY_EXPORT` confirm word ("LOCK").
pub const LOCK_CONFIRM: u32 = 0x4B43_4F4C;
/// A frame whose bytes make no transport progress for this long is
/// discarded (no host reading); ARQ recovers it once a host is back.
pub const TX_STALL_DISCARD_US: u64 = 50_000;
/// No valid frame for this long after a `SYS_SET_UART` switch ⇒ revert.
pub const UART_REVERT_US: u64 = 3_000_000;
/// Delay between a `SYS_RESET` response and the reset itself.
pub const RESET_DELAY_US: u64 = 50_000;

/// Time for `EVT_FATAL` to reach the host before the restart.
const FATAL_RESET_DELAY_US: u64 = 500_000;

/// `EVT_FATAL.kind`: the stack kept failing, the NCP restarts.
pub const FATAL_STACK_FAILING: u8 = 2;
/// `nwkNetworkBroadcastDeliveryTime` (R22 Table 3-58 with the PRO
/// defaults): the NCP tunes to a new channel this long after its
/// `Mgmt_NWK_Update_req` broadcast, as every receiving router does.
pub const CHANNEL_SWITCH_DELAY_US: u64 =
    zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US as u64;

/// An announced channel change waiting for the broadcast delivery time.
#[derive(Debug, Clone, Copy)]
struct PendingChannel {
    channel: u8,
    update_id: u8,
    req_tid: u16,
    at_us: u64,
}
/// A status-only response (message header + status byte).
const STATUS_RESPONSE: usize = zigbee_zrhp::msg::HEADER_LEN + 1;
/// The largest response message (one frame payload).
const MAX_RESPONSE: usize = zigbee_zrhp::frame::MAX_PAYLOAD;
/// Free queue bytes before the NCP returns an endpoint's held frame
/// credits (spec 6.2: the host may only send more requests on it once
/// their responses can be queued).
pub const CREDIT_GATE: usize = QUEUE_BYTES / 2;
/// `host_response_bytes` (capacity 19): response bytes a host keeps
/// outstanding per endpoint without ever being answered `BUSY` for space.
pub const HOST_RESPONSE_BYTES: usize = QUEUE_BYTES - EVENT_BYTES;
/// Bytes of an endpoint's queue that events may take, one full frame: the
/// rest is kept for the answers of a host within [`HOST_RESPONSE_BYTES`], so
/// a host that reads no events still gets every answer.
const EVENT_BYTES: usize = MAX_RESPONSE;
/// Status responses and APS confirms waiting for queue space: every queued
/// stack operation, every pending counter read and a margin of `BUSY`
/// answers to requests whose responses did not fit.
const DEFERRED: usize = MAX_APS_INFLIGHT + 4 + 4 + 32;

/// The NCP link profile. Credits are returned by `release_credits` once the
/// responses to a frame's requests can be queued (spec 6.2, 5.10). LOG gets
/// one frame for `LOG_CONFIG`: a credit is returned only for a frame that
/// came, so without a first one the command could never be sent.
const fn link_config() -> LinkConfig {
    LinkConfig {
        auto_credit: false,
        initial_credits: [0, 4, 8, 4, 2, 1],
        ..LinkConfig::ncp()
    }
}

/// A response or confirm the NCP owes the host but could not queue yet.
/// Never dropped: sent in order once its endpoint queue has room.
#[derive(Debug, Clone)]
enum Deferred {
    Status { id: u16, tid: u16, status: Status },
    Confirm(EvtApsDataConfirm),
}

impl Deferred {
    fn endpoint(&self) -> Option<Endpoint> {
        match self {
            Self::Status { id, .. } => home_endpoint(*id),
            Self::Confirm(_) => Some(Endpoint::Zigbee),
        }
    }
}

/// Whether an answer for `endpoint` is waiting for room (later ones must
/// wait behind it). What another endpoint owes does not matter.
fn owes(deferred: &Deque<Deferred, DEFERRED>, endpoint: Endpoint) -> bool {
    deferred.iter().any(|d| d.endpoint() == Some(endpoint))
}

/// Upper bound of the response bytes `id` produces (spec 6.2: one response
/// per request, so a request is only taken when this fits).
fn response_bound(id: u16, request_len: usize) -> usize {
    match id {
        ids::SYS_ECHO => STATUS_RESPONSE + request_len,
        ids::APS_DATA_REQUEST
        | ids::NWK_FORM
        | ids::NWK_LEAVE_RESET
        | ids::NWK_PERMIT_JOIN
        | ids::NWK_ADD_ENDPOINT
        | ids::NWK_SET_MANUFACTURER_CODE
        | ids::NWK_GROUP_MEMBERSHIP
        | ids::NWK_CHANGE_CHANNEL
        | ids::NWK_REMOVE_DEVICE
        | ids::NWK_CONCENTRATOR
        | ids::SYS_RESET
        | ids::SYS_SET_UART
        | ids::SYS_SET_IEEE
        | ids::SEC_LOCK_KEY_EXPORT
        | ids::SEC_ADD_LINK_KEY
        | ids::SEC_SET_INSTALL_KEY
        | ids::LOG_CONFIG
        | ids::DIAG_RESET_COUNTERS => STATUS_RESPONSE,
        ids::NWK_ENERGY_SCAN => STATUS_RESPONSE,
        // Sent when the scan completes; taken only while that fits.
        ids::NWK_ACTIVE_SCAN => STATUS_RESPONSE + 1 + 18 * crate::radio::MAX_ACTIVE_SCAN_RESULTS,
        ids::NWK_INIT | ids::NWK_SET_TX_POWER => STATUS_RESPONSE + 1,
        ids::SEC_ADD_INSTALL_CODE | ids::SEC_DERIVE_EZSP_KEY => STATUS_RESPONSE + 16,
        _ => MAX_RESPONSE,
    }
}

/// Static facts the product supplies.
#[derive(Debug, Clone, Copy)]
pub struct NcpIdentity {
    pub fw_version: &'static str,
    pub build_id: [u8; 8],
    /// `SYS_NEGOTIATE.chip`.
    pub chip: u8,
    pub chip_rev: u16,
    /// Fitted flash size (0 = unknown).
    pub flash_size: u32,
    pub board: &'static str,
    pub product: &'static str,
    /// `EVT_NCP_READY.reset_reason`.
    pub reset_reason: u8,
    /// `KEY_EXPORT` built in (spec 7.5, on by default on ESP32).
    pub key_export: bool,
    /// `max_children` of this composition.
    pub max_children: u32,
    /// TC device table size (`max_tc_devices`).
    pub max_tc_devices: u32,
    /// `false` when the partition table does not fit the fitted flash: the
    /// NCP answers `SYS_*` but refuses to start the stack (spec 11.5) and
    /// reports `EVT_FATAL` after every handshake.
    pub stack_allowed: bool,
}

impl NcpIdentity {
    /// An image's identity with the coordinator defaults: the stack's
    /// `max_children` and `max_tc_devices` of this build, `KEY_EXPORT` on,
    /// the stack allowed; no build ID, chip revision, flash size or reset
    /// reason (set them with struct update syntax).
    pub const fn coordinator(
        fw_version: &'static str,
        chip: u8,
        board: &'static str,
        product: &'static str,
    ) -> Self {
        Self {
            fw_version,
            build_id: [0; 8],
            chip,
            chip_rev: 0,
            flash_size: 0,
            board,
            product,
            reset_reason: 0,
            key_export: true,
            max_children: zigbee_runtime::child_store::MAX_PERSISTED_CHILDREN as u32,
            max_tc_devices: zigbee_bdb::trust_center::MAX_TRUST_CENTER_DEVICES as u32,
            stack_allowed: true,
        }
    }
}

/// What the platform must do after [`Ncp::service`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlatformRequest {
    /// Reboot (0) or reboot into the ROM bootloader (1).
    Reset { mode: u8 },
}

#[derive(Debug, Clone, Copy)]
struct UartSwitch {
    /// The request: its answer leaves at the old rate.
    tid: u16,
    apply_at_us: u64,
    baud: u32,
    flow: bool,
    previous: (u32, bool),
    applied_rx_frames: Option<u32>,
    applied_at_us: u64,
}

/// Queue-group counters (DIAG group `0x07xx`).
#[derive(Debug, Clone, Copy, Default)]
struct QueueCounters {
    aps_high_water: u32,
    busy_responses: u32,
    indications_dropped: u32,
    log_dropped: u32,
    bad_batches: u32,
    /// `EVT_CHILD_POLL` sent / polls coalesced within a child's interval /
    /// due polls lost (global cap, full queue, stack queue overflow), while
    /// a host consumes them.
    child_poll_events: u32,
    child_polls_coalesced: u32,
    child_polls_dropped: u32,
    /// `EVT_ROUTE_RECORD` sent / Route Records within a device's interval
    /// with an unchanged path / due ones lost (global budget, full queue,
    /// the stack's queue overflowed), while a host consumes them.
    route_record_events: u32,
    route_records_suppressed: u32,
    route_records_dropped: u32,
    /// APS group (spec 7.8 `0x04xx`).
    aps: [u32; 3],
    /// Security / TC group (`0x05xx`).
    security: [u32; 6],
}

/// `0x0401..`: APS data requests completed, of those failed, indications
/// delivered to the host.
const APS_TX: usize = 0;
const APS_TX_FAILED: usize = 1;
const APS_RX: usize = 2;
/// `0x0501..`: TC join decisions admitted / denied, devices authorized
/// (key delivered or TCLK verified), TCLK verification failures, devices
/// left, associations admitted with an install-code admission key.
const SEC_JOIN_ADMITTED: usize = 0;
const SEC_JOIN_DENIED: usize = 1;
const SEC_AUTHORIZED: usize = 2;
const SEC_AUTH_FAILED: usize = 3;
const SEC_LEFT: usize = 4;
const SEC_INSTALL_KEY_JOINS: usize = 5;

impl QueueCounters {
    fn bump(counter: &mut u32) {
        *counter = counter.wrapping_add(1);
    }

    /// `DIAG_RESET_COUNTERS` of the groups this struct holds.
    fn reset(&mut self, group_mask: u8) {
        if group_mask & 0x08 != 0 {
            self.aps = [0; 3];
        }
        if group_mask & 0x10 != 0 {
            self.security = [0; 6];
        }
        if group_mask & 0x40 != 0 {
            *self = Self {
                aps: self.aps,
                security: self.security,
                ..Self::default()
            };
        }
    }
}

/// The NCP.
pub struct Ncp<const LOG_N: usize> {
    link: NcpLink,
    queues: EndpointQueues<QUEUE_BYTES>,
    tx: [u8; TX_BUFFER_LEN],
    tx_len: usize,
    tx_off: usize,
    tx_progress_us: u64,
    need_delimiter: bool,
    /// The transport could not end the last burst yet (`end_burst` false:
    /// USB's short packet); it is retried at the next pass.
    burst_open: bool,
    identity: NcpIdentity,
    negotiated: bool,
    event_seq: [u16; Endpoint::COUNT],
    ops: Deque<(Op, u64), { MAX_APS_INFLIGHT + 4 }>,
    data_inflight: usize,
    key_export_locked: bool,
    pending_reset: Option<(u8, u64)>,
    uart_switch: Option<UartSwitch>,
    /// Log records dropped and not yet reported (`EVT_LOG_DROPPED`
    /// `count`, `first_seq`).
    log_drop_report: Option<(u32, u16)>,
    counters: QueueCounters,
    /// Counter reads (TID, groups) and resets, in the order they came.
    pending_diag: Deque<(Option<u16>, u8), 4>,
    reported_nwk_limit: u32,
    reported_aps_limit: u32,
    nwk_checkpoints: u32,
    indication_drops_unreported: u32,
    boot_us: u64,
    retry: crate::retry::RetryCache,
    backup: crate::backup::BackupState,
    /// `coex_enable`, `coex_tx_priority_mask` (volatile, spec 7.1).
    coex: (bool, u8),
    host_caps: u64,
    /// Frame credits per endpoint not yet returned to the host
    /// (`auto_credit = false`, see `release_credits`).
    held_credits: [u8; Endpoint::COUNT],
    deferred: Deque<Deferred, DEFERRED>,
    pending_channel: Option<PendingChannel>,
    /// Permit-join seconds last seen by `EVT_PERMIT_JOIN_STATE` tracking
    /// (`None`: a new session, nothing reported yet).
    permit_join_seen: Option<u8>,
    /// Report the permit-join state on the next pass (`NWK_PERMIT_JOIN`
    /// completed).
    permit_join_report: bool,
    /// The running `NWK_ENERGY_SCAN`.
    energy_scan: Option<crate::radio::EnergyScan>,
    /// The running `NWK_ACTIVE_SCAN` (one scan of either kind at a time).
    active_scan: Option<crate::radio::ActiveScan>,
    /// Applied `NWK_SET_TX_POWER` (volatile): re-applied after `NWK_INIT`
    /// and a formation with `tx_power` 0.
    tx_power_request: Option<i8>,
    /// The radio's programmed transmit power as last read.
    tx_power: Option<i8>,
    /// `EVT_CHILD_POLL` opt-in and rate limits.
    child_polls: PollLimiter,
    /// `EVT_ROUTE_RECORD` opt-in and global budget.
    route_records: RouteRecordLimiter,
    /// A `FW_FINISH`/`FW_ACTIVATE` the platform carries out in steps.
    fw_wait: Option<crate::firmware::FwWait>,
    /// When the host last went on with its open firmware transfer.
    fw_transfer_us: Option<u64>,
    /// The same for a restore (only while one is open).
    restore_us: u64,
    /// The host sent a message since [`Self::take_host_activity`].
    host_activity: bool,
}

impl<const LOG_N: usize> Ncp<LOG_N> {
    /// `cookie`: a random non-zero boot cookie from the hardware RNG.
    pub fn new(identity: NcpIdentity, cookie: u32, now_us: u64) -> Self {
        let mut link = Link::new(link_config(), cookie.max(1));
        let reason = match identity.reset_reason {
            3 => ResetReason::Watchdog,
            5 => ResetReason::FirmwareUpdate,
            _ => ResetReason::PowerOn,
        };
        link.open(now_us, reason);
        Self {
            link,
            queues: EndpointQueues::new(),
            tx: [0; TX_BUFFER_LEN],
            tx_len: 0,
            tx_off: 0,
            tx_progress_us: now_us,
            need_delimiter: false,
            burst_open: false,
            identity,
            negotiated: false,
            event_seq: [0; Endpoint::COUNT],
            ops: Deque::new(),
            data_inflight: 0,
            key_export_locked: false,
            pending_reset: None,
            uart_switch: None,
            log_drop_report: None,
            counters: QueueCounters::default(),
            pending_diag: Deque::new(),
            reported_nwk_limit: 0,
            reported_aps_limit: 0,
            nwk_checkpoints: 0,
            indication_drops_unreported: 0,
            boot_us: now_us,
            retry: crate::retry::RetryCache::new(),
            backup: crate::backup::BackupState::new(),
            coex: (false, 0),
            host_caps: 0,
            held_credits: [0; Endpoint::COUNT],
            deferred: Deque::new(),
            pending_channel: None,
            permit_join_seen: None,
            permit_join_report: false,
            energy_scan: None,
            active_scan: None,
            tx_power_request: None,
            tx_power: None,
            child_polls: PollLimiter::new(),
            route_records: RouteRecordLimiter::new(),
            fw_wait: None,
            fw_transfer_us: None,
            restore_us: 0,
            host_activity: false,
        }
    }

    pub fn link(&self) -> &NcpLink {
        &self.link
    }

    /// Whether the host sent a message to the Zigbee, Tables or Bulk
    /// endpoint (a request, a data frame) since the last call; clears it.
    /// Such a request may change the stack outside its step, so the loop
    /// then lets the stack run its maintenance.
    pub fn take_host_activity(&mut self) -> bool {
        core::mem::take(&mut self.host_activity)
    }

    /// Output the transport has not taken yet: a frame written only in
    /// part (USB takes 64 bytes per write) or a burst it could not end.
    /// Nothing signals when it can take more: the loop keeps servicing the
    /// host link while this holds ([`crate::serve`]).
    pub const fn tx_flush_pending(&self) -> bool {
        self.tx_len != 0 || self.burst_open
    }

    /// Session established and negotiated.
    pub fn host_ready(&self) -> bool {
        self.negotiated && self.link.state() == LinkState::Established
    }

    pub fn key_export_locked(&self) -> bool {
        self.key_export_locked
    }

    /// The stack keeps failing: `EVT_STACK_FAILING`.
    pub(crate) fn note_stack_failing(&mut self, failing: Failing) {
        let event = zigbee_zrhp::msg::system::EvtStackFailing {
            since_ms: failing.since_ms,
            failures: failing.failures,
            restart_ms: RESTART_AFTER_MS.saturating_sub(failing.since_ms),
        };
        push_event(&mut self.queues, &mut self.event_seq, &event);
    }

    /// The host is transferring a firmware image, or a restore, that a
    /// restart would throw away.
    pub(crate) fn transfer_open(&self, now_us: u64) -> bool {
        self.fw_wait.is_some()
            || self.fw_transfer_us.is_some_and(|at| goes_on(at, now_us))
            || (self.backup.restore_in_progress() && goes_on(self.restore_us, now_us))
    }

    /// The stack did not recover: `EVT_FATAL`, then the same reboot as
    /// `SYS_RESET` mode 0, which changes no store. A reset already under way
    /// goes first.
    pub(crate) fn restart_failed_stack(&mut self, failing: Failing, now_us: u64) {
        if self.pending_reset.is_some() {
            return;
        }
        let fatal = zigbee_zrhp::msg::system::EvtFatal {
            kind: FATAL_STACK_FAILING,
            code: failing.failures,
            text: Bytes8(b"the stack keeps failing"),
        };
        push_event(&mut self.queues, &mut self.event_seq, &fatal);
        self.pending_reset = Some((0, now_us + FATAL_RESET_DELAY_US));
    }

    /// Earliest time `service` must run again (link timers, deferred work).
    pub fn next_deadline(&self) -> Option<u64> {
        let mut next = self.link.next_deadline();
        let mut fold = |t: u64| next = Some(next.map_or(t, |n: u64| n.min(t)));
        if let Some((_, at)) = self.pending_reset {
            fold(at);
        }
        if let Some(pending) = self.pending_channel {
            fold(pending.at_us);
        }
        if let Some(switch) = self.uart_switch {
            fold(if switch.applied_rx_frames.is_some() {
                switch.applied_at_us + UART_REVERT_US
            } else {
                switch.apply_at_us
            });
        }
        if self.tx_len != 0 {
            fold(self.tx_progress_us + TX_STALL_DISCARD_US);
        }
        if self.fw_wait.is_some() {
            // The next verification step is due now.
            fold(0);
        }
        next
    }

    /// One non-blocking pass. Returns a request the platform must carry out
    /// (repeated on every pass until it is). A product without platform
    /// services ([`NoPlatform`]).
    pub fn service<T: HostTransport, C: CoordinatorPort>(
        &mut self,
        now_us: u64,
        transport: &mut T,
        port: &mut C,
        log: &LogRing<LOG_N>,
    ) -> Option<PlatformRequest> {
        self.service_with(now_us, transport, port, &mut NoPlatform, log)
    }

    /// [`Self::service`] with the product's platform services (`FW_*`,
    /// `SYS_SET_IEEE`, PTA).
    pub fn service_with<T: HostTransport, C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        now_us: u64,
        transport: &mut T,
        port: &mut C,
        platform: &mut P,
        log: &LogRing<LOG_N>,
    ) -> Option<PlatformRequest> {
        self.receive(now_us, transport, port, platform, log);
        // One bounded step of a verification or activation under way.
        crate::firmware::poll_fw(
            &mut self.queues,
            platform,
            &mut self.fw_wait,
            &mut self.pending_reset,
            now_us,
        );
        // A reset is due shortly: what the stack writes until then is what
        // it starts with. Changes nothing when it is written already.
        if matches!(self.pending_reset, Some((0 | 1, _)))
            && let Some(gp) = port.gp()
        {
            gp.settle_counters();
        }
        self.flush_deferred();
        if self.host_ready() {
            self.emit_stack_events(now_us, port);
        }
        self.service_child_polls(now_us, port);
        self.service_route_records(now_us, port);
        self.emit_logs(log);
        self.transmit(now_us, transport);
        // After it: the answer to `SYS_SET_UART` leaves at the old rate.
        self.service_uart_switch(now_us, transport);
        self.flush_deferred();
        self.release_credits();
        // Stays armed once due: the platform reboots and never returns, and
        // a result dropped by a caller (the products ignore it inside their
        // drive loop) is handed out again on the next pass.
        match self.pending_reset {
            Some((mode, at)) if now_us >= at && self.tx_len == 0 => {
                Some(PlatformRequest::Reset { mode })
            }
            _ => None,
        }
    }

    /// Run the next queued stack operation (if any) and queue its outcome.
    /// `now_us` is read again after the operation for confirm timing.
    pub async fn drive<C: CoordinatorPort>(
        &mut self,
        port: &mut C,
        now_us: impl FnMut() -> u64,
    ) -> bool {
        self.drive_with(port, &mut NoPlatform, now_us).await
    }

    /// [`Self::drive`] with the product's platform services.
    pub async fn drive_with<C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        port: &mut C,
        platform: &mut P,
        mut now_us: impl FnMut() -> u64,
    ) -> bool {
        if let Some(pending) = self.pending_channel
            && now_us() >= pending.at_us
        {
            self.pending_channel = None;
            self.finish_channel_change(port, pending).await;
            return true;
        }
        // One energy-scan channel per pass, then a pass for the queued
        // operations and the stack.
        if self.energy_scan.is_some() && await_out_of_line!(self.step_energy_scan(port, platform)) {
            return true;
        }
        if self.active_scan.is_some() && await_out_of_line!(self.step_active_scan(port, platform)) {
            return true;
        }
        let Some((op, accepted_us)) = self.ops.pop_front() else {
            return false;
        };
        // A channel change is announced by a broadcast through the data
        // path's send (one `send` future in the root poll frame).
        let mut announcing = None;
        let op = match op {
            Op::ChangeChannel {
                tid,
                channel,
                update_id,
            } => match self.prepare_channel_change(port, tid, channel, update_id, now_us()) {
                Ok((request, pending)) => {
                    announcing = Some(pending);
                    Op::Data(request)
                }
                Err((status, done)) => {
                    self.respond_status(ids::NWK_CHANGE_CHANNEL, tid, status);
                    if let Some(event) = done {
                        self.event(Endpoint::Zigbee, &event);
                    }
                    return true;
                }
            },
            op => op,
        };
        match op {
            Op::SetIeee { tid, ieee } => {
                let status = match platform.set_ieee_override(ieee) {
                    Err(error) => crate::firmware::status_of(error),
                    // The MAC takes the new IEEE now (the stack is down);
                    // the composition root re-applies the override at boot.
                    Ok(()) => match ieee.or_else(|| platform.factory_ieee()) {
                        Some(active) => op_status(port.set_ieee(active).await),
                        None => Status::Success,
                    },
                };
                self.respond_status(ids::SYS_SET_IEEE, tid, status);
            }
            // The devices of the network that runs are about to change the
            // channel: it is not replaced before the NCP followed them. The
            // restore stays staged.
            Op::RestoreCommit { tid, .. } if self.pending_channel.is_some() => {
                self.respond_status(ids::BKP_RESTORE_COMMIT, tid, Status::Busy);
            }
            Op::RestoreCommit { tid, txn } => {
                let id = ids::BKP_RESTORE_COMMIT;
                let before = self.queued(id);
                let installed = crate::backup::commit_staged(
                    &mut self.queues,
                    tid,
                    txn,
                    &mut self.backup,
                    port,
                    platform,
                )
                .await;
                self.remember_answer(id, tid, before);
                await_out_of_line!(self.restore_tx_power(port, false));
                if installed {
                    // 9.4 rule 5: cached host table state is stale.
                    let event = EvtTblEpochChanged {
                        new_epoch: port.table_epoch(),
                        reason: 2,
                    };
                    self.event(Endpoint::Tables, &event);
                }
            }
            Op::Init {
                tid,
                nwk_fc_floor,
                aps_fc_floor,
            } => {
                let result = port.init(nwk_fc_floor, aps_fc_floor).await;
                await_out_of_line!(self.restore_tx_power(port, result.is_ok()));
                self.network_outcome(tid, result, port);
            }
            Op::Form { tid, params } => {
                let keep_power = params.tx_power == 0;
                let result = port.form(params).await;
                if !keep_power {
                    self.tx_power_request = None;
                }
                await_out_of_line!(self.restore_tx_power(port, result.is_ok() && keep_power));
                self.network_outcome(tid, result, port);
            }
            Op::SetTxPower { tid, dbm } => {
                let result = await_out_of_line!(port.set_tx_power(dbm));
                if result.is_ok() {
                    self.tx_power_request = Some(dbm);
                }
                self.tx_power = await_out_of_line!(port.tx_power());
                match result {
                    Ok(()) => {
                        let response = NwkSetTxPowerRsp { applied_dbm: dbm };
                        let before = self.queued(ids::NWK_SET_TX_POWER);
                        let _ = self.queues.response(tid, Status::Success, Some(&response));
                        self.remember_answer(ids::NWK_SET_TX_POWER, tid, before);
                    }
                    Err(error) => {
                        self.respond_status(ids::NWK_SET_TX_POWER, tid, op_status(Err(error)))
                    }
                }
            }
            // Turned into its broadcast above.
            Op::ChangeChannel { .. } => {}
            Op::PermitJoin {
                duration_s,
                target,
                install_codes_only,
            } => {
                // The restriction is on before the window opens and stays on
                // if opening fails half-way (joining may be open locally);
                // it ends with joining or an accepted request without it.
                let restrict = install_codes_only && duration_s != 0;
                let status = if restrict && port.set_install_codes_only(true).is_err() {
                    Status::UnsupportedCommand
                } else {
                    op_status(port.permit_join(duration_s, target).await)
                };
                if status == Status::Success && !restrict {
                    let _ = port.set_install_codes_only(false);
                }
                self.respond_status(ids::NWK_PERMIT_JOIN, accepted_tid(accepted_us), status);
                self.permit_join_report = status == Status::Success;
            }
            Op::LeaveReset { flags, factory } => {
                let announce = flags & leave_reset_flags::ANNOUNCE_LEAVE != 0;
                let result = port.leave_reset(announce).await;
                if result.is_ok() && flags & leave_reset_flags::KEEP_ENDPOINTS == 0 {
                    port.clear_endpoints();
                }
                let wiped = result.is_ok();
                if port.state() != NetworkState::Up {
                    // What was going on with that network ends with it.
                    self.pending_channel = None;
                    self.backup.end_export();
                }
                await_out_of_line!(self.restore_tx_power(port, wiped));
                let status = op_status(result);
                let request = if factory {
                    ids::SYS_RESET
                } else {
                    ids::NWK_LEAVE_RESET
                };
                self.respond_status(request, accepted_tid(accepted_us), status);
                if wiped {
                    let event = EvtTblEpochChanged {
                        new_epoch: port.table_epoch(),
                        reason: 1,
                    };
                    self.event(Endpoint::Tables, &event);
                }
                if factory {
                    // Reboot once everything is wiped; a failed wipe is
                    // answered and the NCP goes on.
                    self.pending_reset = wiped.then(|| (0, now_us() + RESET_DELAY_US));
                }
            }
            Op::Data(request) => {
                let result = port.send(&request).await;
                if let Some(pending) = announcing {
                    self.announced_channel(port, pending, result);
                    return true;
                }
                self.data_inflight = self.data_inflight.saturating_sub(1);
                if matches!(&result, Ok(confirm) if confirm.deferred()) {
                    // Awaiting the APS ACK: `emit_stack_events` sends the
                    // confirm from `take_data_confirm`.
                    return true;
                }
                let elapsed_ms = now_us().saturating_sub(accepted_us) / 1000;
                let (status, confirm) = match result {
                    Ok(confirm) if confirm.zb_status == 0 => (0, confirm),
                    Ok(confirm) => (1, confirm),
                    Err(error) => (
                        1,
                        crate::port::DataConfirm {
                            zb_status: match error {
                                OpError::Zigbee(status) => status,
                                _ => 0x01,
                            },
                            aps_counter: 0,
                            dst_nwk: 0xFFFF,
                            flags: 0,
                        },
                    ),
                };
                self.count_aps_confirm(confirm.zb_status | status);
                let event = EvtApsDataConfirm {
                    req_tid: request.req_tid,
                    status,
                    zb_status: confirm.zb_status,
                    aps_counter: confirm.aps_counter,
                    dst_nwk: confirm.dst_nwk,
                    flags: confirm.flags,
                    elapsed_ms: elapsed_ms.min(u64::from(u16::MAX)) as u16,
                };
                if owes(&self.deferred, Endpoint::Zigbee) || !self.event(Endpoint::Zigbee, &event) {
                    // Keep it: every accepted request gets its confirm.
                    let _ = self.deferred.push_back(Deferred::Confirm(event));
                }
            }
        }
        true
    }

    // ── Receive and dispatch ────────────────────────────────────────

    fn receive<T: HostTransport, C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        now_us: u64,
        transport: &mut T,
        port: &mut C,
        platform: &mut P,
        log: &LogRing<LOG_N>,
    ) {
        let faults = transport.take_line_faults();
        for index in 0..faults.errors {
            self.link.on_line_error(now_us, index < faults.overruns);
        }
        let mut buf = [0u8; 256];
        loop {
            let count = transport.read(&mut buf);
            if count == 0 {
                break;
            }
            let mut offset = 0;
            while offset < count {
                offset += self.link.push_rx(&buf[offset..count], now_us);
                self.drain_events(now_us, transport, port, platform, log);
            }
        }
        self.drain_events(now_us, transport, port, platform, log);
    }

    fn drain_events<T: HostTransport, C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        now_us: u64,
        transport: &mut T,
        port: &mut C,
        platform: &mut P,
        log: &LogRing<LOG_N>,
    ) {
        let cookie = self.link.cookie();
        // Events borrow the link; dispatch only touches the other fields.
        while let Some(event) = self.link.poll_event() {
            match event {
                LinkEvent::Established(_) => {
                    self.negotiated = false;
                    self.permit_join_seen = None;
                    self.event_seq = [0; Endpoint::COUNT];
                    // The events the stack had handed over and the old
                    // session did not take are lost: counted, and reported
                    // to the new one.
                    let mut lost = self
                        .deferred
                        .iter()
                        .filter(|owed| matches!(owed, Deferred::Confirm(_)))
                        .count() as u32;
                    for endpoint in [Endpoint::Zigbee, Endpoint::Tables] {
                        lost += queued_events(self.queues.queue(endpoint).queued()).0;
                    }
                    note_lost(
                        &mut self.indication_drops_unreported,
                        &mut self.counters,
                        lost,
                    );
                    self.queues.clear();
                    // A new session starts with fresh credit edges; owed
                    // responses belong to the old one.
                    self.held_credits = [0; Endpoint::COUNT];
                    self.deferred.clear();
                    // A verification under way goes on; its answer belongs
                    // to the old session (a retried request gets it).
                    if let Some(w) = self.fw_wait.as_mut() {
                        w.orphan();
                    }
                    let ready = ncp_ready(
                        cookie,
                        &self.identity,
                        self.indication_drops_unreported,
                        port,
                    );
                    if self.backup.restore_in_progress() {
                        // A new session discards a staged restore (9.4).
                        self.backup.abort_all();
                    }
                    push_event(&mut self.queues, &mut self.event_seq, &ready);
                    if !self.identity.stack_allowed {
                        let fatal = zigbee_zrhp::msg::system::EvtFatal {
                            kind: 1,
                            code: self.identity.flash_size,
                            text: Bytes8(b"layout mismatch"),
                        };
                        push_event(&mut self.queues, &mut self.event_seq, &fatal);
                    }
                }
                LinkEvent::PeerReset { change, .. } => {
                    self.negotiated = false;
                    if change != PeerChange::Resync {
                        // PEER_RESTARTED: cached results and staged
                        // transfers belong to the old host session (6.5,
                        // 9.4 rule 1).
                        self.retry.clear();
                        self.backup.abort_all();
                        // Its answer would reach a host that never asked.
                        self.active_scan = None;
                    }
                }
                LinkEvent::LinkDown | LinkEvent::LinkFailed => {
                    self.negotiated = false;
                }
                LinkEvent::Data { endpoint, payload } => {
                    // System (session, config, diagnostics) and LOG
                    // messages leave the stack alone.
                    self.host_activity |= !matches!(endpoint, Endpoint::System | Endpoint::Log);
                    let held = &mut self.held_credits[endpoint as usize];
                    *held = held.saturating_add(1);
                    match Batch::parse(payload) {
                        Ok(batch) => {
                            let mut state = DispatchState {
                                negotiated: &mut self.negotiated,
                                ops: &mut self.ops,
                                data_inflight: &mut self.data_inflight,
                                key_export_locked: &mut self.key_export_locked,
                                pending_reset: &mut self.pending_reset,
                                fw_wait: &mut self.fw_wait,
                                fw_transfer_us: &mut self.fw_transfer_us,
                                restore_us: &mut self.restore_us,
                                uart_switch: &mut self.uart_switch,
                                pending_diag: &mut self.pending_diag,
                                counters: &mut self.counters,
                                identity: &self.identity,
                                boot_us: self.boot_us,
                                backup: &mut self.backup,
                                coex: &mut self.coex,
                                host_caps: &mut self.host_caps,
                                energy_scan: &mut self.energy_scan,
                                active_scan: &mut self.active_scan,
                                tx_power: self.tx_power,
                                child_polls: &mut self.child_polls,
                                route_records: &mut self.route_records,
                                host_activity: &mut self.host_activity,
                            };
                            for message in batch.iter() {
                                let header = message.header;
                                // 6.2: take a request only when its response
                                // fits; otherwise answer BUSY (deferred if even
                                // that does not fit). Nothing is dropped.
                                let reserved = if endpoint == Endpoint::System {
                                    // A reset is answered already.
                                    let reads = state.pending_diag.iter();
                                    reads.filter(|(tid, _)| tid.is_some()).count() * MAX_RESPONSE
                                } else {
                                    0
                                };
                                let room =
                                    self.queues.queue(endpoint).free().saturating_sub(reserved);
                                let busy = header.kind == Kind::Request
                                    && (owes(&self.deferred, endpoint)
                                        || room
                                            < response_bound(header.msg_id, message.payload.len()));
                                if header.kind == Kind::Request && header.retry {
                                    // 6.5: answer from the cache, or let a still
                                    // running operation answer.
                                    if let Some(cached) =
                                        self.retry.lookup(header.tid, header.msg_id)
                                    {
                                        if !owes(&self.deferred, endpoint)
                                            && room >= zigbee_zrhp::msg::HEADER_LEN + cached.len()
                                        {
                                            let _ = self.queues.queue(endpoint).raw(
                                                Kind::Response,
                                                header.msg_id,
                                                header.tid,
                                                cached,
                                            );
                                        } else {
                                            state.counters.busy_responses =
                                                state.counters.busy_responses.saturating_add(1);
                                            Self::owe_status(
                                                &mut self.queues,
                                                &mut self.deferred,
                                                header.msg_id,
                                                header.tid,
                                                Status::Busy,
                                            );
                                        }
                                        continue;
                                    }
                                    // Taken already, and still to be run.
                                    if header.msg_id == ids::NWK_ACTIVE_SCAN
                                        && state
                                            .active_scan
                                            .as_ref()
                                            .is_some_and(|scan| scan.tid == header.tid)
                                    {
                                        continue;
                                    }
                                    if state.ops.iter().any(|(op, slot)| {
                                        answered_later(op, *slot)
                                            == Some((header.msg_id, header.tid))
                                    }) {
                                        continue;
                                    }
                                }
                                if busy {
                                    state.counters.busy_responses =
                                        state.counters.busy_responses.saturating_add(1);
                                    Self::owe_status(
                                        &mut self.queues,
                                        &mut self.deferred,
                                        header.msg_id,
                                        header.tid,
                                        Status::Busy,
                                    );
                                    continue;
                                }
                                let before = self.queues.queue(endpoint).len();
                                Self::dispatch(
                                    &mut self.queues,
                                    &mut state,
                                    now_us,
                                    endpoint,
                                    &message,
                                    transport,
                                    port,
                                    platform,
                                    log,
                                );
                                if header.kind == Kind::Request {
                                    remember_response(
                                        &mut self.retry,
                                        &self.queues.queue(endpoint).queued()[before..],
                                        header.msg_id,
                                        header.tid,
                                    );
                                }
                            }
                        }
                        Err(_) => {
                            self.counters.bad_batches = self.counters.bad_batches.saturating_add(1);
                            let error = zigbee_zrhp::msg::system::EvtProtocolError {
                                endpoint: endpoint as u8,
                                msg_id: Batch::first_msg_id(payload).unwrap_or(0),
                                reason: 1,
                            };
                            push_event(&mut self.queues, &mut self.event_seq, &error);
                        }
                    }
                }
                LinkEvent::TxFailed {
                    endpoint, payload, ..
                } => {
                    // Responses are not retried: the host times out or
                    // resyncs (6.5). Events are told as lost (the host may
                    // have them: only their ACK is known to be missing).
                    if matches!(endpoint, Endpoint::Zigbee | Endpoint::Tables) {
                        note_lost(
                            &mut self.indication_drops_unreported,
                            &mut self.counters,
                            queued_events(payload).0,
                        );
                    }
                }
            }
        }
        // DIAG_GET_COUNTERS needs the link, free again here.
        while let Some((tid, mask)) = self.pending_diag.pop_front() {
            if let Some(tid) = tid {
                self.counters_response(tid, mask, port, platform);
                continue;
            }
            if mask & 0x01 != 0 {
                self.link.reset_counters();
            }
            crate::gp::reset_counters(mask);
            self.counters.reset(mask);
            port.reset_counters(mask);
            platform.reset_counters(mask);
        }
    }

    // Own frame: the request handlers' buffers stay out of the root
    // future's poll frame, which also holds the deepest stack operation.
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn dispatch<T: HostTransport, C: CoordinatorPort, P: NcpPlatform>(
        queues: &mut EndpointQueues<QUEUE_BYTES>,
        state: &mut DispatchState<'_>,
        now_us: u64,
        endpoint: Endpoint,
        message: &RawMessage<'_>,
        transport: &mut T,
        port: &mut C,
        platform: &mut P,
        log: &LogRing<LOG_N>,
    ) {
        if message.header.kind != Kind::Request {
            // No NCP-originated requests exist yet; stray responses/events
            // from the host are ignored.
            return;
        }
        let id = message.header.msg_id;
        let tid = message.header.tid;
        let Some(home) = home_endpoint(id) else {
            let _ = queues
                .queue(endpoint)
                .push_with(|w| w.response_status(id, tid, Status::UnsupportedCommand));
            return;
        };
        let status_only = |queues: &mut EndpointQueues<QUEUE_BYTES>, status: Status| {
            let _ = queues
                .queue(endpoint)
                .push_with(|w| w.response_status(id, tid, status));
        };
        if home != endpoint {
            status_only(queues, Status::WrongEndpoint);
            return;
        }
        if !*state.negotiated && id != ids::SYS_NEGOTIATE {
            status_only(queues, Status::InvalidState);
            return;
        }
        if !state.identity.stack_allowed && matches!(id, ids::NWK_INIT | ids::NWK_FORM) {
            status_only(queues, Status::InvalidState);
            return;
        }
        macro_rules! decode {
            ($ty:ty) => {
                match message.decode::<$ty>() {
                    Ok(value) => value,
                    Err(_) => {
                        status_only(queues, Status::InvalidParameter);
                        return;
                    }
                }
            };
        }
        match id {
            ids::SYS_NEGOTIATE => {
                let request = decode!(SysNegotiateReq);
                if request.major_min > MAJOR || request.major_max < MAJOR {
                    status_only(queues, Status::VersionMismatch);
                    return;
                }
                let info = transport.info();
                let mut ncp_caps = 0u64;
                if state.identity.key_export {
                    ncp_caps |= caps::KEY_EXPORT;
                }
                if info.kind == 2 && info.flow_control {
                    ncp_caps |= caps::UART_FLOW_CONTROL;
                }
                // Green Power combo (spec 7.11).
                let (gp_caps, gp_sink_table, gp_proxy_table) = crate::gp::negotiate_facts(port);
                ncp_caps |= gp_caps | caps::BACKUP_RESTORE | caps::LINK_KEY_BATCH;
                if port.install_codes_supported() {
                    ncp_caps |= caps::INSTALL_CODES;
                }
                if port.groups_supported() {
                    ncp_caps |= caps::GROUP_MEMBERSHIP;
                }
                if port.group_capacity() != 0 {
                    ncp_caps |= caps::APS_GROUP_TABLE;
                }
                if platform.fw_supported() {
                    ncp_caps |= caps::NCP_FW_UPDATE;
                }
                if platform.ieee_rewritable() {
                    ncp_caps |= caps::IEEE_REWRITABLE;
                }
                if platform.pta_supported() {
                    ncp_caps |= caps::PTA_COEX;
                }
                if port.energy_scan_supported() {
                    ncp_caps |= caps::ENERGY_SCAN;
                }
                if port.active_scan_supported() {
                    ncp_caps |= caps::ACTIVE_SCAN;
                }
                if platform.tx_power_step(0).is_some() {
                    ncp_caps |= caps::TX_POWER;
                }
                if port.ezsp_hashed_supported() {
                    ncp_caps |= caps::EZSP_HASHED_TCLK;
                }
                let child_polls = port.child_polls_supported();
                if child_polls {
                    ncp_caps |= caps::CHILD_POLL_EVENTS;
                }
                if port.concentrator().is_some() {
                    ncp_caps |= caps::CONCENTRATOR;
                }
                let route_records = port.route_records_supported();
                if route_records {
                    ncp_caps |= caps::ROUTE_RECORD_EVENTS;
                }
                if port.install_key_capacity() != 0 {
                    ncp_caps |= caps::INSTALL_KEYS;
                }
                *state.host_caps = request.host_caps;
                state.child_polls.restart(
                    child_polls && request.host_caps & host_caps::CHILD_POLL_EVENTS != 0,
                    ms_of(now_us),
                );
                let route_records =
                    route_records && request.host_caps & host_caps::ROUTE_RECORD_EVENTS != 0;
                state.route_records.restart(route_records, ms_of(now_us));
                port.set_route_records(route_records);
                // `NWK_SET_TX_POWER` clamps to the platform's range.
                let tx_power_range = platform
                    .tx_power_step(i8::MIN)
                    .zip(platform.tx_power_step(i8::MAX));
                let mut capacities = [
                    Capacity {
                        id: capacity::MAX_APS_INFLIGHT,
                        value: MAX_APS_INFLIGHT as u32,
                    },
                    Capacity {
                        id: capacity::MAX_CHILDREN,
                        value: state.identity.max_children,
                    },
                    Capacity {
                        id: capacity::MAX_ASDU,
                        value: MAX_ASDU as u32,
                    },
                    Capacity {
                        id: capacity::FC_STRIDE,
                        value: FC_STRIDE,
                    },
                    Capacity {
                        id: capacity::MAX_HOST_ENDPOINTS,
                        value: u32::from(port.max_host_endpoints()),
                    },
                    Capacity {
                        id: capacity::MAX_NCP_REQUESTS,
                        value: 0,
                    },
                    Capacity {
                        id: capacity::MAX_TC_DEVICES,
                        value: state.identity.max_tc_devices,
                    },
                    Capacity {
                        id: capacity::MAX_RESTORE_RECORDS_PER_PUT,
                        value: u32::from(crate::backup::MAX_RECORDS_PER_PUT),
                    },
                    Capacity {
                        id: capacity::MAX_RESTORE_LINK_KEYS,
                        value: crate::backup::MAX_STAGED_KEYS as u32,
                    },
                    // Table sizes of the linked stack (`ncp-capacity`).
                    Capacity {
                        id: capacity::LINK_KEY_CACHE,
                        value: zigbee_aps::security::MAX_KEY_TABLE_ENTRIES as u32,
                    },
                    Capacity {
                        id: capacity::ADDRESS_MAP_CACHE,
                        value: zigbee_nwk::address_map::MAX_ADDRESS_MAP_ENTRIES as u32,
                    },
                    Capacity {
                        id: capacity::SOURCE_ROUTE_CACHE,
                        value: zigbee_nwk::routing::MAX_SOURCE_ROUTES as u32,
                    },
                    Capacity {
                        id: capacity::NEIGHBOR_TABLE,
                        value: zigbee_nwk::neighbor::MAX_NEIGHBORS as u32,
                    },
                    // 0 without a readable group table.
                    Capacity {
                        id: capacity::GROUP_TABLE,
                        value: port.group_capacity() as u32,
                    },
                    Capacity {
                        id: capacity::GP_SINK_TABLE,
                        value: gp_sink_table,
                    },
                    Capacity {
                        id: capacity::GP_PROXY_TABLE,
                        value: gp_proxy_table,
                    },
                    Capacity {
                        id: capacity::HOST_RESPONSE_BYTES,
                        value: HOST_RESPONSE_BYTES as u32,
                    },
                    // 0 without `INSTALL_KEYS`.
                    Capacity {
                        id: capacity::INSTALL_KEY_TABLE,
                        value: port.install_key_capacity() as u32,
                    },
                    // Filled below when the power is settable.
                    Capacity { id: 0, value: 0 },
                    Capacity { id: 0, value: 0 },
                ];
                let mut listed = capacities.len() - 2;
                if let Some((min, max)) = tx_power_range {
                    capacities[listed] = Capacity {
                        id: capacity::TX_POWER_MIN_DBM,
                        value: i32::from(min) as u32,
                    };
                    capacities[listed + 1] = Capacity {
                        id: capacity::TX_POWER_MAX_DBM,
                        value: i32::from(max) as u32,
                    };
                    listed += 2;
                }
                let response = SysNegotiateRsp {
                    major: MAJOR,
                    minor: MINOR,
                    ncp_caps,
                    capacities: List::new(&capacities[..listed]),
                    fw: Bytes8(state.identity.fw_version.as_bytes()),
                    build_id: state.identity.build_id,
                    chip: state.identity.chip,
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
                *state.negotiated = true;
            }
            ids::SYS_GET_INFO => {
                let info = transport.info();
                let active = port.ieee();
                let factory = platform.factory_ieee().unwrap_or(active);
                let response = SysGetInfoRsp {
                    ieee_factory: Ieee(factory),
                    ieee_active: Ieee(active),
                    ieee_source: u8::from(active != factory),
                    chip_rev: state.identity.chip_rev,
                    flash_size: state.identity.flash_size,
                    transport: info.kind,
                    uart_baud: info.baud,
                    uart_flow: u8::from(info.flow_control),
                    board: Bytes8(state.identity.board.as_bytes()),
                    product: Bytes8(state.identity.product.as_bytes()),
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::SYS_RESET => {
                let request = decode!(SysReset);
                match request.mode {
                    0 | 1 => {
                        status_only(queues, Status::Success);
                        *state.pending_reset = Some((request.mode, now_us + RESET_DELAY_US));
                    }
                    2 if request.confirm == zigbee_zrhp::msg::system::FACTORY_RESET_CONFIRM => {
                        if state
                            .ops
                            .push_back((
                                Op::LeaveReset {
                                    flags: 0,
                                    factory: true,
                                },
                                u64::from(tid),
                            ))
                            .is_err()
                        {
                            status_only(queues, Status::Busy);
                            return;
                        }
                        // Answered and rebooted by `drive` after the wipe.
                        *state.pending_reset = Some((2, u64::MAX));
                    }
                    _ => status_only(queues, Status::InvalidParameter),
                }
            }
            ids::SYS_GET_STATUS => {
                let mut flags = 0u8;
                if *state.key_export_locked {
                    flags |= 0x01;
                }
                if coex_on(state.coex.0, platform) {
                    flags |= 0x04;
                }
                if port.permit_join_remaining_s() != 0 {
                    flags |= 0x10;
                }
                let response = SysGetStatusRsp {
                    network_state: port.state() as u8,
                    uptime_s: (now_us.saturating_sub(state.boot_us) / 1_000_000) as u32,
                    // The smaller of the queue's room and, for acknowledged
                    // unicasts, the APS ACK tracking left.
                    free_aps_slots: (MAX_APS_INFLIGHT
                        - (*state.data_inflight).min(MAX_APS_INFLIGHT))
                    .min(port.ack_slots_available().map_or(usize::MAX, |available| {
                        available.saturating_sub(queued_acked(state.ops))
                    })) as u16,
                    host_absent_queue: 0,
                    dirty_writebacks: 0,
                    restore_in_progress: u8::from(state.backup.restore_in_progress()),
                    flags,
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::SYS_SET_CONFIG => {
                let request = decode!(SysSetConfig);
                let mut results: Vec<ConfigStatus, 16> = Vec::new();
                for item in request.values.iter() {
                    let status = match item.id {
                        config::LOG_LEVEL if item.value.0.len() == 1 && item.value.0[0] <= 5 => {
                            log.set_level(item.value.0[0]);
                            Status::Success
                        }
                        config::LOG_LEVEL => Status::InvalidParameter,
                        config::COEX_ENABLE | config::COEX_TX_PRIORITY_MASK
                            if !platform.pta_supported() =>
                        {
                            Status::UnsupportedCommand
                        }
                        config::COEX_ENABLE if item.value.0.len() == 1 && item.value.0[0] <= 1 => {
                            let enable = item.value.0[0] == 1;
                            match platform.set_pta(enable, state.coex.1) {
                                Ok(()) => {
                                    state.coex.0 = enable;
                                    Status::Success
                                }
                                Err(error) => crate::firmware::status_of(error),
                            }
                        }
                        config::COEX_TX_PRIORITY_MASK
                            if item.value.0.len() == 1 && item.value.0[0] <= 0x0F =>
                        {
                            // Validated by the platform even while disabled.
                            let mask = item.value.0[0];
                            match platform.set_pta(coex_on(state.coex.0, platform), mask) {
                                Ok(()) => {
                                    state.coex.1 = mask;
                                    Status::Success
                                }
                                Err(error) => crate::firmware::status_of(error),
                            }
                        }
                        config::COEX_ENABLE | config::COEX_TX_PRIORITY_MASK => {
                            Status::InvalidParameter
                        }
                        config::CHILD_POLL_INTERVAL_MS if !port.child_polls_supported() => {
                            Status::UnsupportedCommand
                        }
                        config::CHILD_POLL_INTERVAL_MS => match item.value.0 {
                            &[low, high]
                                if state
                                    .child_polls
                                    .set_interval_ms(u16::from_le_bytes([low, high])) =>
                            {
                                Status::Success
                            }
                            _ => Status::InvalidParameter,
                        },
                        config::TC_REQUIRE_KEY_EXCHANGE
                            if port.key_exchange_required().is_none() =>
                        {
                            Status::UnsupportedCommand
                        }
                        config::TC_REQUIRE_KEY_EXCHANGE => match item.value.0 {
                            &[value @ (0 | 1)] => {
                                op_status(port.set_key_exchange_required(value == 1))
                            }
                            _ => Status::InvalidParameter,
                        },
                        config::CONCENTRATOR => crate::concentrator::set_config(port, item.value.0),
                        _ => Status::UnsupportedCommand,
                    };
                    // A setting the stack acts on (an immediate MTORR, the
                    // Trust Center's key-exchange rule): the next step runs
                    // its maintenance (System messages are not activity).
                    if status == Status::Success
                        && matches!(
                            item.id,
                            config::CONCENTRATOR | config::TC_REQUIRE_KEY_EXCHANGE
                        )
                    {
                        *state.host_activity = true;
                    }
                    if results
                        .push(ConfigStatus {
                            id: item.id,
                            status,
                        })
                        .is_err()
                    {
                        break;
                    }
                }
                let response = SysSetConfigRsp {
                    results: List::new(&results),
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::SYS_GET_CONFIG => {
                let request = decode!(SysGetConfig);
                let level = [log.level()];
                let coex_enable = [u8::from(coex_on(state.coex.0, platform))];
                let coex_mask = [state.coex.1];
                let pta = platform.pta_supported();
                let child_poll_interval = state.child_polls.interval_ms().to_le_bytes();
                let child_polls = port.child_polls_supported();
                let key_exchange = port
                    .key_exchange_required()
                    .map(|required| [u8::from(required)]);
                let concentrator = crate::concentrator::config_value(port);
                let mut items: Vec<ConfigReadItem<'_>, 16> = Vec::new();
                for config_id in request.ids.iter() {
                    let value: Option<&[u8]> = match config_id {
                        config::LOG_LEVEL => Some(&level),
                        config::COEX_ENABLE if pta => Some(&coex_enable),
                        config::COEX_TX_PRIORITY_MASK if pta => Some(&coex_mask),
                        config::CHILD_POLL_INTERVAL_MS if child_polls => Some(&child_poll_interval),
                        config::TC_REQUIRE_KEY_EXCHANGE => key_exchange.as_ref().map(|v| &v[..]),
                        config::CONCENTRATOR => concentrator.as_ref().map(|v| &v[..]),
                        _ => None,
                    };
                    let item = if let Some(value) = value {
                        ConfigReadItem {
                            id: config_id,
                            status: Status::Success,
                            value: Bytes8(value),
                        }
                    } else {
                        ConfigReadItem {
                            id: config_id,
                            status: Status::UnsupportedCommand,
                            value: Bytes8(&[]),
                        }
                    };
                    if items.push(item).is_err() {
                        break;
                    }
                }
                let response = SysGetConfigRsp {
                    items: List::new(&items),
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::SYS_ECHO => {
                let data = message.payload;
                if data.len() > 64 {
                    status_only(queues, Status::InvalidParameter);
                    return;
                }
                let mut payload = [0u8; 65];
                payload[0] = Status::Success.to_u8();
                payload[1..=data.len()].copy_from_slice(data);
                let _ =
                    queues
                        .queue(endpoint)
                        .raw(Kind::Response, id, tid, &payload[..=data.len()]);
            }
            ids::SYS_SET_UART => {
                let request = decode!(SysSetUart);
                let flow = request.flow != 0;
                let status = match transport.check_uart(request.baud, flow) {
                    Ok(()) => {
                        let info = transport.info();
                        *state.uart_switch = Some(UartSwitch {
                            tid,
                            apply_at_us: now_us + u64::from(request.apply_delay_ms) * 1000,
                            baud: request.baud,
                            flow,
                            previous: (info.baud, info.flow_control),
                            applied_rx_frames: None,
                            applied_at_us: 0,
                        });
                        Status::Success
                    }
                    Err(UartChangeError::InvalidRate) => Status::InvalidParameter,
                    Err(UartChangeError::Busy) => Status::Busy,
                    Err(UartChangeError::Unsupported) => Status::UnsupportedCommand,
                };
                status_only(queues, status);
            }
            ids::DIAG_GET_COUNTERS => {
                let request = decode!(DiagGetCounters);
                // Answered once the link no longer lends this frame.
                if state
                    .pending_diag
                    .push_back((Some(tid), request.group_mask))
                    .is_err()
                {
                    status_only(queues, Status::Busy);
                }
            }
            ids::DIAG_RESET_COUNTERS => {
                let request = decode!(DiagResetCounters);
                // With the reads around it, in their order.
                let kept = state.pending_diag.push_back((None, request.group_mask));
                status_only(
                    queues,
                    if kept.is_ok() {
                        Status::Success
                    } else {
                        Status::Busy
                    },
                );
            }
            ids::NWK_INIT => {
                let request = decode!(NwkInit);
                let network_state = port.state();
                if network_state == NetworkState::None {
                    let _ = queues.response(
                        tid,
                        Status::NotFormed,
                        Some(&NwkInitRsp { network_state: 0 }),
                    );
                    return;
                }
                let op = Op::Init {
                    tid,
                    nwk_fc_floor: request.nwk_fc_floor,
                    aps_fc_floor: request.aps_fc_floor,
                };
                if state.ops.push_back((op, now_us)).is_err() {
                    status_only(queues, Status::Busy);
                    return;
                }
                let _ = queues.response(
                    tid,
                    Status::Success,
                    Some(&NwkInitRsp {
                        network_state: network_state as u8,
                    }),
                );
            }
            ids::NWK_FORM => {
                let request = decode!(NwkForm);
                if port.state() != NetworkState::None {
                    status_only(queues, Status::InvalidState);
                    return;
                }
                let params = FormParams {
                    channel_mask: request.channel_mask,
                    pan_id: request.pan_id,
                    ext_pan_id: request.ext_pan_id,
                    network_key: request.network_key,
                    key_seq: request.key_seq,
                    nwk_update_id: request.nwk_update_id,
                    tx_power: request.tx_power,
                    nwk_manager: request.nwk_manager,
                };
                if state.backup.restore_in_progress() {
                    status_only(queues, Status::InvalidState);
                    return;
                }
                if state
                    .ops
                    .push_back((Op::Form { tid, params }, now_us))
                    .is_err()
                {
                    status_only(queues, Status::Busy);
                    return;
                }
                status_only(queues, Status::Success);
            }
            ids::NWK_LEAVE_RESET => {
                // Older hosts send no flags: clear the host endpoints.
                let flags = message.decode::<NwkLeaveReset>().map_or(0, |r| r.flags);
                if state
                    .ops
                    .push_back((
                        Op::LeaveReset {
                            flags,
                            factory: false,
                        },
                        u64::from(tid),
                    ))
                    .is_err()
                {
                    status_only(queues, Status::Busy);
                }
                // Responded by `drive` after the wipe.
            }
            ids::NWK_ADD_ENDPOINT => {
                let request = decode!(NwkAddEndpoint);
                let status = match host_endpoint(&request) {
                    Some(endpoint) => match port.add_endpoint(&endpoint) {
                        Ok(()) => Status::Success,
                        Err(EndpointError::InvalidParameter) => Status::InvalidParameter,
                        Err(EndpointError::NoSpace) => Status::NoSpace,
                        Err(EndpointError::Unsupported) => Status::UnsupportedCommand,
                    },
                    None => Status::InvalidParameter,
                };
                status_only(queues, status);
            }
            ids::NWK_SET_MANUFACTURER_CODE => {
                let request = decode!(NwkSetManufacturerCode);
                status_only(queues, op_status(port.set_manufacturer_code(request.code)));
            }
            ids::NWK_REMOVE_DEVICE => {
                let request = decode!(NwkRemoveDevice);
                // A child of this NCP is asked to leave (no rejoin) and
                // evicted from its child table, durably. A rejoin, the
                // removal of the device's own children, or a Remove-Device
                // through another parent are not offered: a device that
                // is not a current child is NOT_FOUND.
                let status = if request.flags & 0x03 != 0 {
                    Status::InvalidParameter
                } else {
                    match port.remove_child(request.ieee.0) {
                        Ok(true) => Status::Success,
                        Ok(false) => Status::NotFound,
                        Err(e) => op_status(Err(e)),
                    }
                };
                status_only(queues, status);
            }
            ids::NWK_CHANGE_CHANNEL => {
                let request = decode!(NwkChangeChannel);
                let status = if !port.channel_change_supported() {
                    Status::UnsupportedCommand
                } else if port.state() != NetworkState::Up {
                    Status::InvalidState
                } else if !(11..=26).contains(&request.channel) {
                    Status::InvalidParameter
                } else {
                    let op = Op::ChangeChannel {
                        tid,
                        channel: request.channel,
                        update_id: request.nwk_update_id,
                    };
                    match state.ops.push_back((op, now_us)) {
                        // Responded by `drive` after the broadcast.
                        Ok(()) => return,
                        Err(_) => Status::Busy,
                    }
                };
                status_only(queues, status);
            }
            ids::NWK_ENERGY_SCAN => {
                let request = decode!(NwkEnergyScan);
                let status = if !port.energy_scan_supported() {
                    Status::UnsupportedCommand
                } else {
                    match crate::radio::EnergyScan::new(tid, &request) {
                        Err(status) => status,
                        Ok(_) if state.energy_scan.is_some() || state.active_scan.is_some() => {
                            Status::InProgress
                        }
                        // EVT_ENERGY_SCAN_RESULT follows from `drive`.
                        Ok(scan) => {
                            *state.energy_scan = Some(scan);
                            Status::Success
                        }
                    }
                };
                status_only(queues, status);
            }
            ids::NWK_ACTIVE_SCAN => {
                let request = decode!(NwkActiveScan);
                let status = if !port.active_scan_supported() {
                    Status::UnsupportedCommand
                } else {
                    match crate::radio::ActiveScan::new(tid, &request) {
                        Err(status) => status,
                        Ok(_) if state.energy_scan.is_some() || state.active_scan.is_some() => {
                            Status::InProgress
                        }
                        Ok(scan) => {
                            // Answered by `drive` once every channel is done.
                            *state.active_scan = Some(scan);
                            return;
                        }
                    }
                };
                status_only(queues, status);
            }
            ids::NWK_SET_TX_POWER => {
                let request = decode!(NwkSetTxPower);
                match platform.tx_power_step(request.dbm) {
                    None => status_only(queues, Status::UnsupportedCommand),
                    Some(dbm) => {
                        if state
                            .ops
                            .push_back((Op::SetTxPower { tid, dbm }, now_us))
                            .is_err()
                        {
                            status_only(queues, Status::Busy);
                        }
                        // Responded by `drive`.
                    }
                }
            }
            ids::NWK_GROUP_MEMBERSHIP => {
                let request = decode!(NwkGroupMembership);
                let status = if !port.groups_supported() {
                    Status::UnsupportedCommand
                } else if port.state() != NetworkState::Up {
                    Status::InvalidState
                } else {
                    match port.group_membership(request.op, request.group, request.ep) {
                        Ok(()) => Status::Success,
                        Err(EndpointError::InvalidParameter) => Status::InvalidParameter,
                        Err(EndpointError::NoSpace) => Status::NoSpace,
                        Err(EndpointError::Unsupported) => Status::UnsupportedCommand,
                    }
                };
                status_only(queues, status);
            }
            ids::NWK_GET_INFO => {
                let info = port.info();
                let response = NwkGetInfoRsp {
                    state: info.state as u8,
                    pan_id: info.pan_id,
                    ext_pan_id: info.ext_pan_id,
                    channel: info.channel,
                    channel_mask: info.channel_mask,
                    short: info.short,
                    ieee: Ieee(info.ieee),
                    nwk_update_id: info.nwk_update_id,
                    nwk_manager: info.nwk_manager,
                    key_seq: info.key_seq,
                    security_level: 5,
                    // Before NWK_INIT (state 1) unknown (Z11).
                    tx_power: match (info.state, state.tx_power) {
                        (NetworkState::FormedDown, _) | (_, None) => info.tx_power,
                        (_, Some(dbm)) => platform.tx_power_step(dbm).unwrap_or(dbm),
                    },
                    stack_profile: 2,
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::NWK_PERMIT_JOIN => {
                let request = decode!(NwkPermitJoin);
                if port.state() != NetworkState::Up {
                    status_only(queues, Status::InvalidState);
                    return;
                }
                if !matches!(request.target, 0x0000 | 0xFFFC) {
                    // A single remote router needs Mgmt_Permit_Joining_req
                    // addressed to it; not wired yet.
                    status_only(queues, Status::UnsupportedCommand);
                    return;
                }
                let install_codes_only = request.flags & permit_join_flags::INSTALL_CODES_ONLY != 0;
                if install_codes_only && port.install_key_capacity() == 0 {
                    // Never a window without the restriction asked for.
                    status_only(queues, Status::UnsupportedCommand);
                    return;
                }
                let op = Op::PermitJoin {
                    duration_s: request.duration_s,
                    target: request.target,
                    install_codes_only,
                };
                if state.ops.push_back((op, u64::from(tid))).is_err() {
                    status_only(queues, Status::Busy);
                }
                // Responded by `drive`.
            }
            ids::APS_DATA_REQUEST => {
                let request = decode!(ApsDataRequest);
                // Green Power sink ownership (spec 7.11): CONFLICT in
                // NCP_SINK mode, local proxy loopback in HOST_SINK mode.
                if let Some(status) = crate::gp::screen_data_request(port, &request) {
                    status_only(queues, status);
                    return;
                }
                let status = Self::accept_data(state, port, tid, now_us, &request);
                if status == Status::Busy {
                    state.counters.busy_responses = state.counters.busy_responses.saturating_add(1);
                }
                status_only(queues, status);
            }
            ids::SEC_GET_NETWORK_KEY => {
                let request = decode!(SecGetNetworkKey);
                if !state.identity.key_export || *state.key_export_locked {
                    status_only(queues, Status::AccessDenied);
                    return;
                }
                match port.network_key(request.which) {
                    Some((key, seq)) => {
                        let response = SecGetNetworkKeyRsp {
                            key,
                            seq,
                            nwk_fc_limit: port.frame_counters().nwk_limit,
                        };
                        let _ = queues.response(tid, Status::Success, Some(&response));
                    }
                    None if port.state() == NetworkState::None => {
                        status_only(queues, Status::NotFormed)
                    }
                    None => status_only(queues, Status::NotFound),
                }
            }
            ids::SEC_DERIVE_EZSP_KEY => {
                // The unique TCLK an EmberZNet Trust Center derived for the
                // device from the restored root (spec 7.5). Key-revealing:
                // gated like the other keys.
                let request = decode!(SecDeriveEzspKey);
                if !port.ezsp_hashed_supported() {
                    status_only(queues, Status::UnsupportedCommand);
                    return;
                }
                if !state.identity.key_export || *state.key_export_locked {
                    status_only(queues, Status::AccessDenied);
                    return;
                }
                match port.derive_ezsp_key(request.ieee.0) {
                    Some(key) => {
                        let response = SecDeriveEzspKeyRsp { key };
                        let _ = queues.response(tid, Status::Success, Some(&response));
                    }
                    None if port.state() == NetworkState::None => {
                        status_only(queues, Status::NotFormed)
                    }
                    None => status_only(queues, Status::NotFound),
                }
            }
            ids::SEC_GET_FRAME_COUNTERS => {
                let counters = port.frame_counters();
                let response = SecGetFrameCountersRsp {
                    nwk_current: counters.nwk_current,
                    nwk_limit: counters.nwk_limit,
                    aps_current: counters.aps_current,
                    aps_limit: counters.aps_limit,
                    stride: FC_STRIDE,
                };
                let _ = queues.response(tid, Status::Success, Some(&response));
            }
            ids::SEC_ADD_INSTALL_CODE => {
                let request = decode!(SecAddInstallCode);
                match port.add_install_code(request.ieee.0, request.code.0) {
                    Ok(key) => {
                        let response = SecAddInstallCodeRsp { derived_key: key };
                        let _ = queues.response(tid, Status::Success, Some(&response));
                    }
                    Err(error) => status_only(queues, op_status(Err(error))),
                }
            }
            ids::SEC_SET_INSTALL_KEY => {
                // Install-code admission key (spec 7.5): RAM only, the host
                // replays its pending codes after an NCP reset.
                let request = decode!(SecSetInstallKey);
                let ieee = request.ieee.0;
                let status = if port.install_key_capacity() == 0 {
                    Status::UnsupportedCommand
                } else if ieee == [0; 8]
                    || ieee == [0xFF; 8]
                    || request.ttl_s > zigbee_zrhp::msg::security::MAX_INSTALL_KEY_TTL_S
                    || (request.ttl_s != 0 && request.key == [0; 16])
                {
                    Status::InvalidParameter
                } else {
                    op_status(port.set_install_key(ieee, request.key, request.ttl_s))
                };
                status_only(queues, status);
            }
            ids::SEC_ADD_LINK_KEY => {
                let request = decode!(SecAddLinkKey);
                // A unique TCLK (type 1) before the device joins. The NCP
                // has no temporary keys: flags bit0 keeps it like any
                // provisioned key until SEC_REMOVE_LINK_KEY or a wipe.
                // Application keys (type 3) and incoming floors are not
                // imported this way (TBL_PUSH / restore carry them).
                let status = if request.key_type != 1 || request.rx_floor != 0 {
                    Status::UnsupportedCommand
                } else if request.attrs > 2 {
                    Status::InvalidParameter
                } else {
                    op_status(port.restore_link_key(&crate::port::RestoredKey {
                        ieee: request.ieee.0,
                        key: Some(request.key),
                        origin: 3,
                        attrs: request.attrs,
                        child_nwk: None,
                        rx_floor: None,
                    }))
                };
                status_only(queues, status);
            }
            ids::SEC_LOCK_KEY_EXPORT => {
                let request = decode!(SecLockKeyExport);
                if request.confirm != LOCK_CONFIRM {
                    status_only(queues, Status::InvalidParameter);
                    return;
                }
                *state.key_export_locked = true;
                status_only(queues, Status::Success);
            }
            ids::LOG_CONFIG => {
                let request = decode!(LogConfig);
                if request.level > 5 {
                    status_only(queues, Status::InvalidParameter);
                    return;
                }
                log.set_level(request.level);
                status_only(queues, Status::Success);
            }
            ids::SYS_SET_IEEE => {
                let request = decode!(SysSetIeee);
                if !platform.ieee_rewritable() {
                    status_only(queues, Status::UnsupportedCommand);
                    return;
                }
                if port.state() != NetworkState::None || state.backup.restore_in_progress() {
                    status_only(queues, Status::InvalidState);
                    return;
                }
                let ieee = request.ieee.0;
                if ieee == [0; 8] {
                    status_only(queues, Status::InvalidParameter);
                    return;
                }
                let ieee = (ieee != [0xFF; 8]).then_some(ieee);
                if state
                    .ops
                    .push_back((Op::SetIeee { tid, ieee }, now_us))
                    .is_err()
                {
                    status_only(queues, Status::Busy);
                }
            }
            _ if crate::diag::is_diag_table_request(id) => {
                crate::diag::dispatch_diag_table(queues, endpoint, message, port);
            }
            _ if crate::concentrator::is_concentrator_request(id) => {
                crate::concentrator::dispatch_concentrator(queues, endpoint, message, port);
            }
            _ if crate::firmware::is_fw_request(id) => crate::firmware::dispatch_fw(
                queues,
                endpoint,
                message,
                platform,
                port,
                state.pending_reset,
                state.fw_wait,
                state.fw_transfer_us,
                now_us,
            ),
            _ if crate::tables::is_tables_request(id) => crate::tables::dispatch_tables(
                queues,
                endpoint,
                message,
                state.identity.key_export && !*state.key_export_locked,
                port,
            ),
            _ if crate::backup::is_backup_request(id) => {
                let commit = crate::backup::dispatch_backup(
                    queues,
                    endpoint,
                    message,
                    state.identity.key_export && !*state.key_export_locked,
                    state.backup,
                    port,
                );
                if state.backup.restore_in_progress() {
                    *state.restore_us = now_us;
                }
                if let Some(txn) = commit
                    && state
                        .ops
                        .push_back((Op::RestoreCommit { tid, txn }, now_us))
                        .is_err()
                {
                    status_only(queues, Status::Busy);
                }
            }
            // Remote GP provisioning (spec 7.11): one GP cluster command
            // through the APS queue; the response carries its ZCL TSN.
            _ if crate::gp_remote::is_remote_request(id) => {
                let request = match crate::gp_remote::remote_request(message, tid, port) {
                    Ok(request) => request,
                    Err(status) => {
                        status_only(queues, status);
                        return;
                    }
                };
                let tsn = request.tsn;
                let expect = request.expect;
                let pairing: Option<Vec<u8, { crate::port::MAX_ASDU }>> =
                    request.loopback.then(|| request.data.asdu.clone());
                let status = Self::accept_prepared(state, port, now_us, request.data);
                if status != Status::Success {
                    if status == Status::Busy {
                        state.counters.busy_responses =
                            state.counters.busy_responses.saturating_add(1);
                    }
                    status_only(queues, status);
                    return;
                }
                if let Some(gp) = port.gp() {
                    if let Some(dst) = expect {
                        gp.expect_response(dst, tsn);
                    }
                    // A broadcast never comes back to its sender: the local
                    // proxy learns the pairing here.
                    if let Some(asdu) = &pairing {
                        gp.loopback(asdu[2], &asdu[3..]);
                    }
                }
                let _ = queues.queue(endpoint).push_with(|w| {
                    w.push_with(Kind::Response, false, id, tid, |w| {
                        w.u8(Status::Success.to_u8())?;
                        w.u8(tsn)
                    })
                });
            }
            // GREEN POWER (`0x0Axx`, spec 7.11) and unknown IDs.
            _ => crate::gp::dispatch_gp(
                queues,
                endpoint,
                message,
                state.identity.key_export && !*state.key_export_locked,
                port,
            ),
        }
    }

    /// Queue a frame the NCP built for the host (remote GP provisioning);
    /// the same limits as `APS_DATA_REQUEST`.
    fn accept_prepared<C: CoordinatorPort>(
        state: &mut DispatchState<'_>,
        port: &C,
        now_us: u64,
        data: DataRequest,
    ) -> Status {
        if port.state() != NetworkState::Up {
            return Status::InvalidState;
        }
        if *state.data_inflight >= MAX_APS_INFLIGHT || !ack_slot_free(state.ops, port, &data) {
            return Status::Busy;
        }
        if state.ops.push_back((Op::Data(data), now_us)).is_err() {
            return Status::Busy;
        }
        *state.data_inflight += 1;
        state.counters.aps_high_water = state
            .counters
            .aps_high_water
            .max(*state.data_inflight as u32);
        Status::Success
    }

    fn accept_data<C: CoordinatorPort>(
        state: &mut DispatchState<'_>,
        port: &C,
        tid: u16,
        now_us: u64,
        request: &ApsDataRequest<'_>,
    ) -> Status {
        if port.state() != NetworkState::Up {
            return Status::InvalidState;
        }
        if request.relays.is_some() || request.alias.is_some() {
            // HOST_SOURCE_ROUTES and alias transmission are not advertised.
            return Status::UnsupportedCommand;
        }
        if request.tx_options & 0x08 != 0 && request.asdu.len() > MAX_ASDU {
            return Status::UnsupportedCommand;
        }
        let Ok(asdu) = Vec::from_slice(request.asdu) else {
            return Status::TooLarge;
        };
        let dst = match request.dst {
            ApsDst::Group(group) => Destination::Group(group),
            ApsDst::Nwk(nwk) => Destination::Nwk(nwk),
            ApsDst::Ieee(ieee) => Destination::Ieee(ieee.0),
            ApsDst::Broadcast(address) if address >= 0xFFF8 => Destination::Broadcast(address),
            ApsDst::Broadcast(_) => return Status::InvalidParameter,
        };
        // No ZDO loopback (spec 7.4, decision 10).
        if request.profile == 0
            && match dst {
                Destination::Nwk(nwk) => nwk == port.info().short,
                Destination::Ieee(ieee) => ieee == port.ieee(),
                _ => false,
            }
        {
            return Status::InvalidParameter;
        }
        if *state.data_inflight >= MAX_APS_INFLIGHT {
            return Status::Busy;
        }
        let data = DataRequest {
            req_tid: tid,
            dst,
            dst_ep: request.dst_ep,
            src_ep: request.src_ep,
            profile: request.profile,
            cluster: request.cluster,
            tx_options: request.tx_options,
            radius: request.radius,
            asdu,
        };
        // An acknowledged unicast needs an APS ACK-table entry until its
        // outcome: never accept one the table cannot track (the stack would
        // evict a transaction still waiting, and report it NOT_DELIVERED).
        if !ack_slot_free(state.ops, port, &data) {
            return Status::Busy;
        }
        if state.ops.push_back((Op::Data(data), now_us)).is_err() {
            return Status::Busy;
        }
        *state.data_inflight += 1;
        state.counters.aps_high_water = state
            .counters
            .aps_high_water
            .max(*state.data_inflight as u32);
        Status::Success
    }

    // ── Outgoing events ─────────────────────────────────────────────

    /// After `NWK_INIT`, `NWK_LEAVE_RESET` or a formation (`reapply`: it
    /// succeeded and the host asked to keep the power), or a restore: program
    /// the last `NWK_SET_TX_POWER` again, then read back what the radio
    /// uses.
    async fn restore_tx_power<C: CoordinatorPort>(&mut self, port: &mut C, reapply: bool) {
        if let (true, Some(dbm)) = (reapply, self.tx_power_request) {
            let _ = await_out_of_line!(port.set_tx_power(dbm));
        }
        self.tx_power = await_out_of_line!(port.tx_power());
    }

    /// `NWK_ENERGY_SCAN`: measure the next channel, or report the result.
    /// `false`: this pass is left to the queued operations and the stack.
    async fn step_energy_scan<C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        port: &mut C,
        platform: &P,
    ) -> bool {
        let Some(scan) = self.energy_scan.as_mut() else {
            return false;
        };
        if core::mem::replace(&mut scan.yielded, false) {
            return false;
        }
        if let Some(channel) = scan.next_channel() {
            let result = await_out_of_line!(port.energy_detect(channel, scan.duration_exp()));
            if let Some(scan) = self.energy_scan.as_mut() {
                let channel_done = scan.record(channel, result);
                scan.yielded = true;
                if !channel_done {
                    return true;
                }
                let (done, total) = scan.progress();
                let progress = EvtScanProgress {
                    req_tid: scan.tid,
                    scan: 0,
                    channel,
                    channels_done: done,
                    channels_total: total,
                    networks_found: 0,
                };
                // Best effort (no retry when the queue is full).
                self.event(Endpoint::Zigbee, &progress);
            }
            return true;
        }
        let (status, results) = scan.results(|energy| platform.energy_to_dbm(energy));
        let event = EvtEnergyScanResult {
            req_tid: scan.tid,
            status: status.to_u8(),
            results: List::new(&results),
        };
        if self.event(Endpoint::Zigbee, &event) {
            self.energy_scan = None;
        } else if let Some(scan) = self.energy_scan.as_mut() {
            // Queue full: retry after the host drained it.
            scan.yielded = true;
        }
        true
    }

    /// `NWK_ACTIVE_SCAN`: scan the next channel, or answer. `false`: this
    /// pass is left to the queued operations and the stack.
    async fn step_active_scan<C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        port: &mut C,
        platform: &P,
    ) -> bool {
        let Some(scan) = self.active_scan.as_mut() else {
            return false;
        };
        if core::mem::replace(&mut scan.yielded, false) {
            return false;
        }
        if let Some(channel) = scan.next_channel() {
            let duration_exp = scan.duration_exp();
            let mut sink =
                |beacon: &crate::port::Beacon| scan.record(beacon, platform.lqi_to_dbm(beacon.lqi));
            let result = await_out_of_line!(port.active_scan(channel, duration_exp, &mut sink));
            scan.finish_channel(channel, result);
            scan.yielded = true;
            let (done, total, found) = scan.progress();
            let progress = EvtScanProgress {
                req_tid: scan.tid,
                scan: 1,
                channel,
                channels_done: done,
                channels_total: total,
                networks_found: found,
            };
            // Best effort (no retry when the queue is full).
            self.event(Endpoint::Zigbee, &progress);
            return true;
        }
        let (status, results) = scan.response();
        let response = NwkActiveScanRsp {
            results: List::new(results),
        };
        if self
            .queues
            .response(scan.tid, status, Some(&response))
            .is_ok()
        {
            self.active_scan = None;
        } else {
            // Queue full: retry after the host drained it.
            scan.yielded = true;
        }
        true
    }

    /// APS group: a completed data request and whether it failed.
    fn count_aps_confirm(&mut self, zb_status: u8) {
        QueueCounters::bump(&mut self.counters.aps[APS_TX]);
        if zb_status != 0 {
            QueueCounters::bump(&mut self.counters.aps[APS_TX_FAILED]);
        }
    }

    fn event<'a, T: zigbee_zrhp::codec::Wire<'a> + zigbee_zrhp::msg::MessageDef>(
        &mut self,
        _endpoint: Endpoint,
        body: &T,
    ) -> bool {
        push_event(&mut self.queues, &mut self.event_seq, body)
    }

    /// `NWK_CHANGE_CHANNEL`: the `Mgmt_NWK_Update_req` broadcast to send
    /// (R22 2.4.3.3.9: TSN, ScanChannels with the one target channel,
    /// ScanDuration 0xFE, update ID) and the switch it schedules. Otherwise
    /// the response, and for the current channel (no broadcast) the event
    /// to send after it. A change already announced is `BUSY`.
    #[inline(never)]
    fn prepare_channel_change<C: CoordinatorPort>(
        &self,
        port: &C,
        tid: u16,
        channel: u8,
        update_id: u8,
        now_us: u64,
    ) -> Result<(DataRequest, PendingChannel), (Status, Option<EvtChannelChanged>)> {
        if self.pending_channel.is_some() {
            return Err((Status::Busy, None));
        }
        let info = port.info();
        if channel == info.channel {
            let event = EvtChannelChanged {
                channel,
                nwk_update_id: info.nwk_update_id,
                req_tid: tid,
            };
            return Err((Status::Success, Some(event)));
        }
        let update_id = if update_id == 0 {
            info.nwk_update_id.wrapping_add(1)
        } else {
            update_id
        };
        let mut asdu = heapless::Vec::new();
        let _ = asdu.push(tid as u8);
        let _ = asdu.extend_from_slice(&(1u32 << channel).to_le_bytes());
        let _ = asdu.extend_from_slice(&[0xFE, update_id]);
        let request = DataRequest {
            req_tid: tid,
            dst: Destination::Broadcast(0xFFFD),
            dst_ep: 0,
            src_ep: 0,
            profile: 0x0000,
            cluster: 0x0038,
            tx_options: 0,
            radius: 0,
            asdu,
        };
        let pending = PendingChannel {
            channel,
            update_id,
            req_tid: tid,
            at_us: now_us + CHANNEL_SWITCH_DELAY_US,
        };
        Ok((request, pending))
    }

    /// The broadcast went out: commit the new channel and update ID to NV
    /// (a reboot from now on resumes where the network goes), answer, and
    /// schedule the switch.
    #[inline(never)]
    fn announced_channel<C: CoordinatorPort>(
        &mut self,
        port: &mut C,
        pending: PendingChannel,
        sent: Result<DataConfirm, OpError>,
    ) {
        let result = match sent {
            Ok(confirm) if confirm.zb_status != 0 => Err(OpError::Zigbee(confirm.zb_status)),
            Ok(_) => port.commit_channel(pending.channel, pending.update_id),
            Err(error) => Err(error),
        };
        if result.is_ok() {
            self.pending_channel = Some(pending);
        }
        self.respond_status(ids::NWK_CHANGE_CHANNEL, pending.req_tid, op_status(result));
    }

    /// Tune to the announced channel and report it (`EVT_CHANNEL_CHANGED`).
    /// The new channel is already in NV, so a failure here is reported as
    /// the channel the radio stayed on; a reboot resumes on the new one.
    #[inline(never)]
    async fn finish_channel_change<C: CoordinatorPort>(
        &mut self,
        port: &mut C,
        pending: PendingChannel,
    ) {
        let channel = match port.switch_channel(pending.channel).await {
            Ok(()) => pending.channel,
            Err(_) => port.info().channel,
        };
        let event = EvtChannelChanged {
            channel,
            nwk_update_id: pending.update_id,
            req_tid: pending.req_tid,
        };
        self.event(Endpoint::Zigbee, &event);
    }

    /// `EVT_PERMIT_JOIN_STATE` (7.2): when joining opens or closes on the
    /// NCP (host request, expiry, a `Mgmt_Permit_Joining_req` from the
    /// network), when it is re-armed (the remaining time grows), after every
    /// successful `NWK_PERMIT_JOIN`, and once per session while it is open.
    /// The per-second countdown is not reported.
    #[inline(never)]
    fn emit_permit_join_state<C: CoordinatorPort>(&mut self, port: &C) {
        let remaining = port.permit_join_remaining_s();
        let changed = match self.permit_join_seen {
            None => remaining != 0,
            Some(seen) => (seen == 0) != (remaining == 0) || remaining > seen,
        };
        if (changed || self.permit_join_report)
            && !self.event(
                Endpoint::Zigbee,
                &EvtPermitJoinState {
                    remaining_s: remaining,
                },
            )
        {
            // Queue full: reported on a later pass.
            return;
        }
        self.permit_join_report = false;
        self.permit_join_seen = Some(remaining);
    }

    /// Answer a queued operation with its status, now and to a `RETRY`.
    fn respond_status(&mut self, id: u16, tid: u16, status: Status) {
        self.retry.remember(tid, id, &[status.to_u8()]);
        Self::owe_status(&mut self.queues, &mut self.deferred, id, tid, status);
    }

    /// The bytes queued on the endpoint of `id`.
    fn queued(&mut self, id: u16) -> usize {
        home_endpoint(id).map_or(0, |endpoint| self.queues.queue(endpoint).len())
    }

    /// Keep the answer a queued operation put on the queue after
    /// [`Self::queued`] was `before`, for a `RETRY` (6.5).
    fn remember_answer(&mut self, id: u16, tid: u16, before: usize) {
        if let Some(endpoint) = home_endpoint(id)
            && let Some(answer) = self.queues.queue(endpoint).queued().get(before..)
        {
            remember_response(&mut self.retry, answer, id, tid);
        }
    }

    /// Queue a status response, or keep it (in order) until it fits.
    fn owe_status(
        queues: &mut EndpointQueues<QUEUE_BYTES>,
        deferred: &mut Deque<Deferred, DEFERRED>,
        id: u16,
        tid: u16,
        status: Status,
    ) {
        let Some(endpoint) = home_endpoint(id) else {
            return;
        };
        if !owes(deferred, endpoint)
            && queues
                .queue(endpoint)
                .push_with(|w| w.response_status(id, tid, status))
                .is_ok()
        {
            return;
        }
        if deferred
            .push_back(Deferred::Status { id, tid, status })
            .is_err()
        {
            // Beyond `DEFERRED`: only a host that ignores the credit gate
            // and `host_response_bytes` gets here (spec 6.2).
            debug_assert!(false, "deferred responses exhausted");
        }
    }

    /// Send owed responses and confirms as far as they fit, oldest first on
    /// each endpoint: one that is full does not hold the others up.
    fn flush_deferred(&mut self) {
        let mut full = [false; Endpoint::COUNT];
        for _ in 0..self.deferred.len() {
            let Some(owed) = self.deferred.pop_front() else {
                return;
            };
            let Some(endpoint) = owed.endpoint() else {
                continue;
            };
            let queued = !full[endpoint as usize]
                && match &owed {
                    Deferred::Status { id, tid, status } => self
                        .queues
                        .queue(endpoint)
                        .push_with(|w| w.response_status(*id, *tid, *status))
                        .is_ok(),
                    Deferred::Confirm(event) => {
                        push_event(&mut self.queues, &mut self.event_seq, event)
                    }
                };
            if !queued {
                full[endpoint as usize] = true;
                // The place it was taken from is free.
                let _ = self.deferred.push_back(owed);
            }
        }
    }

    /// Return held frame credits once the endpoint's queue has room for
    /// another frame's responses and nothing is owed (`auto_credit = false`).
    fn release_credits(&mut self) {
        for endpoint in [
            Endpoint::System,
            Endpoint::Zigbee,
            Endpoint::Tables,
            Endpoint::Bulk,
            Endpoint::Log,
        ] {
            let held = &mut self.held_credits[endpoint as usize];
            if *held != 0
                && !owes(&self.deferred, endpoint)
                && self.queues.queue(endpoint).free() >= CREDIT_GATE
            {
                self.link.release_credit(endpoint, core::mem::take(held));
            }
        }
    }

    fn network_outcome<C: CoordinatorPort>(
        &mut self,
        tid: u16,
        result: Result<(), OpError>,
        port: &C,
    ) {
        let (state, zb_status) = match result {
            Ok(()) => (port.state(), 0),
            Err(OpError::Zigbee(status)) => (port.state(), status),
            Err(_) => (port.state(), 0x01),
        };
        let event = EvtNetworkState {
            state: if state == NetworkState::Up { 2 } else { 0 },
            reason: u8::from(result.is_err()),
            zb_status,
            req_tid: tid,
        };
        self.event(Endpoint::Zigbee, &event);
    }

    fn emit_stack_events<C: CoordinatorPort>(&mut self, now_us: u64, port: &mut C) {
        self.emit_permit_join_state(port);
        // Frame-counter checkpoints after every durable reservation.
        let counters = port.frame_counters();
        let key_seq = port.info().key_seq;
        if counters.nwk_limit != self.reported_nwk_limit
            && event_room(self.queues.queue(Endpoint::Zigbee)) >= 32
        {
            self.nwk_checkpoints = self.nwk_checkpoints.wrapping_add(1);
            let event = EvtFcCheckpoint {
                domain: 1,
                key_seq,
                durable_limit: counters.nwk_limit,
                generation: self.nwk_checkpoints,
            };
            if self.event(Endpoint::Zigbee, &event) {
                self.reported_nwk_limit = counters.nwk_limit;
            }
        }
        if counters.aps_limit != self.reported_aps_limit
            && event_room(self.queues.queue(Endpoint::Zigbee)) >= 32
        {
            let event = EvtFcCheckpoint {
                domain: 2,
                key_seq,
                durable_limit: counters.aps_limit,
                generation: counters.aps_commits,
            };
            if self.event(Endpoint::Zigbee, &event) {
                self.reported_aps_limit = counters.aps_limit;
            }
        }
        while event_room(self.queues.queue(Endpoint::Zigbee)) >= 32 {
            let Some(event) = port.take_device_event() else {
                break;
            };
            match event {
                DeviceEvent::Joined {
                    nwk,
                    ieee,
                    parent_nwk,
                    join_type,
                    capability,
                    decision,
                    install_key,
                } => {
                    QueueCounters::bump(
                        &mut self.counters.security[if decision == 0 {
                            SEC_JOIN_ADMITTED
                        } else {
                            SEC_JOIN_DENIED
                        }],
                    );
                    if decision == 0 && install_key {
                        QueueCounters::bump(&mut self.counters.security[SEC_INSTALL_KEY_JOINS]);
                    }
                    self.event(
                        Endpoint::Zigbee,
                        &EvtDeviceJoined {
                            nwk,
                            ieee: Ieee(ieee),
                            parent_nwk,
                            join_type,
                            capability,
                            decision,
                        },
                    );
                }
                DeviceEvent::Left {
                    nwk,
                    ieee,
                    flags,
                    reason,
                } => {
                    QueueCounters::bump(&mut self.counters.security[SEC_LEFT]);
                    self.event(
                        Endpoint::Zigbee,
                        &EvtDeviceLeft {
                            nwk,
                            ieee: Ieee(ieee),
                            flags,
                            reason,
                        },
                    );
                }
                DeviceEvent::Authorized {
                    nwk,
                    ieee,
                    result,
                    link_key_type,
                } => {
                    QueueCounters::bump(
                        &mut self.counters.security[if result == 2 {
                            SEC_AUTH_FAILED
                        } else {
                            SEC_AUTHORIZED
                        }],
                    );
                    self.event(
                        Endpoint::Zigbee,
                        &zigbee_zrhp::msg::network::EvtDeviceAuthorized {
                            nwk,
                            ieee: Ieee(ieee),
                            result,
                            link_key_type,
                        },
                    );
                }
            }
        }
        // Confirms that waited for their APS ACK.
        while event_room(self.queues.queue(Endpoint::Zigbee)) >= 32 {
            let Some(deferred) = port.take_data_confirm() else {
                break;
            };
            let confirm = deferred.confirm;
            self.count_aps_confirm(confirm.zb_status);
            let event = EvtApsDataConfirm {
                req_tid: deferred.req_tid,
                status: u8::from(confirm.zb_status != 0),
                zb_status: confirm.zb_status,
                aps_counter: confirm.aps_counter,
                dst_nwk: confirm.dst_nwk,
                flags: confirm.flags,
                elapsed_ms: deferred.elapsed_ms,
            };
            self.event(Endpoint::Zigbee, &event);
        }
        // Indications only while the queue can take a full-size one; the
        // stack's bounded queue absorbs (and counts) the rest.
        while event_room(self.queues.queue(Endpoint::Zigbee))
            >= 7 + 32 + crate::port::MAX_INDICATION_ASDU
        {
            let Some(indication) = port.take_indication() else {
                break;
            };
            let mut flags = 0u8;
            if indication.aps_secured {
                flags |= 0x01;
            }
            if indication.nwk_secured {
                flags |= 0x02;
            }
            if indication.src_ieee.is_some() {
                flags |= 0x04;
            }
            match indication.dst_mode {
                0x0F => flags |= 0x08,
                0x01 => flags |= 0x10,
                _ => {}
            }
            if indication.handled_by_ncp {
                flags |= 0x40;
            }
            let event = EvtApsDataIndication {
                dst_mode: indication.dst_mode,
                dst: indication.dst,
                dst_ep: indication.dst_ep,
                src_nwk: indication.src_nwk,
                src_ieee: Ieee(indication.src_ieee.unwrap_or([0; 8])),
                src_ep: indication.src_ep,
                profile: indication.profile,
                cluster: indication.cluster,
                flags,
                lqi: indication.lqi,
                rssi: indication.rssi,
                last_hop_nwk: indication.last_hop_nwk,
                aps_counter: indication.aps_counter,
                key_source: indication.key_source,
                rx_time_ms: indication.rx_time_ms,
                asdu: Bytes16(&indication.asdu),
            };
            QueueCounters::bump(&mut self.counters.aps[APS_RX]);
            self.event(Endpoint::Zigbee, &event);
        }
        // Green Power reports and events (spec 7.11).
        crate::gp::emit_gp_events(
            &mut self.queues,
            &mut self.event_seq,
            self.identity.key_export && !self.key_export_locked,
            port,
        );
        let _ = now_us;
        if self.indication_drops_unreported != 0
            && event_room(self.queues.queue(Endpoint::System)) >= 32
        {
            let event = EvtIndicationsDropped {
                endpoint: Endpoint::Zigbee as u8,
                reason: 3,
                count: self.indication_drops_unreported,
                first_ms: 0,
                last_ms: (now_us / 1000) as u32,
            };
            if self.event(Endpoint::System, &event) {
                self.indication_drops_unreported = 0;
            }
        }
    }

    /// Drain the polls of the NCP's children: `EVT_CHILD_POLL` for a
    /// negotiated host that opted in, as [`PollLimiter`] admits them, and
    /// only while the ZIGBEE queue could still take a full-size indication
    /// after the report. Without such a host they are discarded.
    #[inline(never)]
    fn service_child_polls<C: CoordinatorPort>(&mut self, now_us: u64, port: &mut C) {
        // The 13-byte report, then a full-size indication.
        const ROOM: usize = zigbee_zrhp::msg::HEADER_LEN
            + 13
            + zigbee_zrhp::msg::HEADER_LEN
            + 32
            + crate::port::MAX_INDICATION_ASDU;
        let live = self.child_polls.enabled() && self.host_ready();
        let lost = port.take_child_polls_dropped();
        if live {
            self.counters.child_polls_dropped =
                self.counters.child_polls_dropped.wrapping_add(lost);
        }
        let now_ms = ms_of(now_us);
        while let Some(poll) = port.take_child_poll() {
            if !live {
                continue;
            }
            let ack = AckFramePending::from_report(poll.ack_frame_pending);
            let room = event_room(self.queues.queue(Endpoint::Zigbee)) >= ROOM;
            match self.child_polls.admit(poll.nwk, ack, now_ms, room) {
                Admit::Report { unreported } => {
                    let event = EvtChildPoll::new(poll.nwk, poll.ieee.map(Ieee), ack, unreported);
                    let counter = if self.event(Endpoint::Zigbee, &event) {
                        &mut self.counters.child_poll_events
                    } else {
                        &mut self.counters.child_polls_dropped
                    };
                    QueueCounters::bump(counter);
                }
                Admit::Coalesced => QueueCounters::bump(&mut self.counters.child_polls_coalesced),
                Admit::Dropped => QueueCounters::bump(&mut self.counters.child_polls_dropped),
            }
        }
    }

    /// Drain the Route Records the stack recorded for the host:
    /// `EVT_ROUTE_RECORD` for a negotiated host that opted in, within the
    /// global budget and only while the ZIGBEE queue could still take a
    /// full-size indication after it. One the host does not get makes the
    /// device's next Route Record due again.
    #[inline(never)]
    fn service_route_records<C: CoordinatorPort>(&mut self, now_us: u64, port: &mut C) {
        // The event (2 + 8 + 1 + 2 × 8 relays), then a full-size indication.
        const ROOM: usize = zigbee_zrhp::msg::HEADER_LEN
            + 27
            + zigbee_zrhp::msg::HEADER_LEN
            + 32
            + crate::port::MAX_INDICATION_ASDU;
        if !self.route_records.enabled() {
            return;
        }
        let counts = port.take_route_record_counts();
        let counters = &mut self.counters;
        counters.route_records_suppressed = counters
            .route_records_suppressed
            .wrapping_add(counts.suppressed);
        counters.route_records_dropped =
            counters.route_records_dropped.wrapping_add(counts.dropped);
        let live = self.host_ready();
        let now_ms = ms_of(now_us);
        while let Some(record) = port.take_route_record() {
            let room = event_room(self.queues.queue(Endpoint::Zigbee)) >= ROOM;
            let sent = live && self.route_records.admit(now_ms, room) && {
                let event = EvtRouteRecord {
                    src_nwk: record.nwk,
                    src_ieee: Ieee(record.ieee.unwrap_or([0; 8])),
                    relays: List::new(&record.relays),
                };
                self.event(Endpoint::Zigbee, &event)
            };
            if sent {
                QueueCounters::bump(&mut self.counters.route_record_events);
            } else {
                port.route_record_unsent(record.nwk);
                QueueCounters::bump(&mut self.counters.route_records_dropped);
            }
        }
    }

    /// Record indications the stack dropped (its queue was full).
    pub fn note_indications_dropped(&mut self, count: u32) {
        note_lost(
            &mut self.indication_drops_unreported,
            &mut self.counters,
            count,
        );
    }

    fn emit_logs(&mut self, log: &LogRing<LOG_N>) {
        if let Some((count, first_seq)) = log.take_dropped() {
            self.counters.log_dropped = self.counters.log_dropped.saturating_add(count);
            self.log_drop_report = Some(match self.log_drop_report {
                Some((pending, first)) => (pending.saturating_add(count), first),
                None => (count, first_seq),
            });
        }
        if !self.host_ready() || !self.link.can_send(Endpoint::Log) {
            // No session, or no LOG credit (granted by the host when it
            // wants logs, possibly never): the ring keeps the boot records
            // and the newest ones until it can send them.
            return;
        }
        if let Some((count, first_seq)) = self.log_drop_report.take() {
            self.event(Endpoint::Log, &EvtLogDropped { count, first_seq });
        }
        while event_room(self.queues.queue(Endpoint::Log)) >= 7 + 8 + crate::log_ring::MAX_LOG_TEXT
        {
            let Some(record) = log.pop() else {
                break;
            };
            let event = EvtLogRecord {
                time_ms: record.time_ms,
                level: record.level,
                module: 0,
                seq: record.seq,
                text: Rest(record.text.as_bytes()),
            };
            self.event(Endpoint::Log, &event);
        }
    }

    // ── UART rate switch (SYS_SET_UART) ─────────────────────────────

    fn service_uart_switch<T: HostTransport>(&mut self, now_us: u64, transport: &mut T) {
        let Some(mut switch) = self.uart_switch else {
            return;
        };
        let rx_frames = self.link.counters().rx_frames;
        match switch.applied_rx_frames {
            None if now_us >= switch.apply_at_us
                && self.tx_len == 0
                && !answer_queued(
                    self.queues.queue(Endpoint::System).queued(),
                    ids::SYS_SET_UART,
                    switch.tid,
                ) =>
            {
                match transport.apply_uart(switch.baud, switch.flow) {
                    Ok(()) => {
                        switch.applied_rx_frames = Some(rx_frames);
                        switch.applied_at_us = now_us;
                        self.uart_switch = Some(switch);
                    }
                    // A transmit transfer is still draining at the old
                    // rate: switch on a later pass (the host has switched
                    // already, so giving up would strand it).
                    Err(UartChangeError::Busy) => {}
                    Err(_) => self.uart_switch = None,
                }
            }
            Some(at_switch) if rx_frames != at_switch => self.uart_switch = None,
            Some(_) if now_us >= switch.applied_at_us + UART_REVERT_US && self.tx_len == 0 => {
                let (baud, flow) = switch.previous;
                match transport.apply_uart(baud, flow) {
                    // A transmit transfer (a retransmission at the new rate)
                    // is still draining: revert on a later pass, or the NCP
                    // stays on a rate the host has left.
                    Err(UartChangeError::Busy) => {}
                    _ => self.uart_switch = None,
                }
            }
            _ => {}
        }
    }

    // ── Transmit ────────────────────────────────────────────────────

    fn transmit<T: HostTransport>(&mut self, now_us: u64, transport: &mut T) {
        // UART: the link models the line (RTO floor, ACK-first pacing) and
        // follows `SYS_SET_UART` switches; USB reports 0 (unknown).
        self.link.set_line_rate(transport.info().baud);
        loop {
            if self.tx_len != 0 {
                if self.need_delimiter && transport.write(&[0]) == 1 {
                    self.need_delimiter = false;
                }
                let written = if self.need_delimiter {
                    0
                } else {
                    transport.write(&self.tx[self.tx_off..self.tx_len])
                };
                if written != 0 {
                    self.tx_off += written;
                    self.tx_progress_us = now_us;
                }
                if self.tx_off < self.tx_len {
                    if now_us.saturating_sub(self.tx_progress_us) >= TX_STALL_DISCARD_US {
                        // No host is reading: drop the frame; ARQ (or the
                        // next RESET_REQ) replaces it once one is.
                        if self.tx_off != 0 {
                            self.need_delimiter = true;
                        }
                        self.tx_len = 0;
                        self.tx_off = 0;
                        self.link.note_discarded_no_host();
                        continue;
                    }
                    return;
                }
                self.tx_len = 0;
                self.tx_off = 0;
            }
            match self.link.poll_transmit_with_backlog(
                now_us,
                &mut self.queues,
                &mut self.tx,
                transport.tx_backlog(),
            ) {
                Some(length) => {
                    self.tx_len = length;
                    self.tx_off = 0;
                    self.tx_progress_us = now_us;
                }
                None => {
                    self.burst_open = !transport.end_burst();
                    return;
                }
            }
        }
    }

    /// Answer `DIAG_GET_COUNTERS` (link group from the link, queue group
    /// from the NCP). Called from `dispatch` through `service` because the
    /// link is borrowed while frames are delivered.
    fn counters_response<C: CoordinatorPort, P: NcpPlatform>(
        &mut self,
        tid: u16,
        group_mask: u8,
        port: &C,
        platform: &P,
    ) {
        // Encoded straight into the queue (no counter array on the stack):
        // one pass counts, the second writes.
        let (link, counters) = (&self.link, &self.counters);
        let visit = |sink: &mut dyn FnMut(u16, u32)| {
            visit_counters(group_mask, link, counters, port, platform, sink)
        };
        let mut total = 0usize;
        visit(&mut |_, _| total += 1);
        let n = total.min(MAX_COUNTERS);
        let Some(endpoint) = home_endpoint(ids::DIAG_GET_COUNTERS) else {
            return;
        };
        let _ = self.queues.queue(endpoint).push_with(|w| {
            w.push_with(Kind::Response, false, ids::DIAG_GET_COUNTERS, tid, |w| {
                w.u8(Status::Success.to_u8())?;
                w.u8(n as u8)?;
                let mut written = 0;
                let mut result = Ok(());
                visit(&mut |id, value| {
                    if written < n && result.is_ok() {
                        result = Counter { id, value }.write(w);
                        written += 1;
                    }
                });
                result
            })
        });
    }
}

/// Mutable dispatcher state, split from the link so frames can be
/// dispatched while the link lends their payload.
struct DispatchState<'s> {
    backup: &'s mut crate::backup::BackupState,
    coex: &'s mut (bool, u8),
    host_caps: &'s mut u64,
    negotiated: &'s mut bool,
    pending_diag: &'s mut Deque<(Option<u16>, u8), 4>,
    ops: &'s mut Deque<(Op, u64), { MAX_APS_INFLIGHT + 4 }>,
    data_inflight: &'s mut usize,
    key_export_locked: &'s mut bool,
    pending_reset: &'s mut Option<(u8, u64)>,
    fw_wait: &'s mut Option<crate::firmware::FwWait>,
    fw_transfer_us: &'s mut Option<u64>,
    restore_us: &'s mut u64,
    uart_switch: &'s mut Option<UartSwitch>,
    counters: &'s mut QueueCounters,
    identity: &'s NcpIdentity,
    boot_us: u64,
    energy_scan: &'s mut Option<crate::radio::EnergyScan>,
    active_scan: &'s mut Option<crate::radio::ActiveScan>,
    tx_power: Option<i8>,
    child_polls: &'s mut PollLimiter,
    route_records: &'s mut RouteRecordLimiter,
    /// [`Ncp::take_host_activity`]: a System request changed the stack.
    host_activity: &'s mut bool,
}

fn next_seq(seqs: &mut [u16; Endpoint::COUNT], endpoint: Endpoint) -> u16 {
    let seq = &mut seqs[endpoint as usize];
    *seq = seq.wrapping_add(1);
    if *seq == 0 {
        *seq = 1;
    }
    *seq
}

/// The request (`msg_id`, TID) a queued operation answers when it has run;
/// `None` for one answered when it was taken (its outcome is an event).
fn answered_later(op: &Op, slot: u64) -> Option<(u16, u16)> {
    match op {
        Op::PermitJoin { .. } => Some((ids::NWK_PERMIT_JOIN, accepted_tid(slot))),
        Op::LeaveReset { factory: true, .. } => Some((ids::SYS_RESET, accepted_tid(slot))),
        Op::LeaveReset { .. } => Some((ids::NWK_LEAVE_RESET, accepted_tid(slot))),
        Op::ChangeChannel { tid, .. } => Some((ids::NWK_CHANGE_CHANNEL, *tid)),
        Op::SetIeee { tid, .. } => Some((ids::SYS_SET_IEEE, *tid)),
        Op::RestoreCommit { tid, .. } => Some((ids::BKP_RESTORE_COMMIT, *tid)),
        Op::SetTxPower { tid, .. } => Some((ids::NWK_SET_TX_POWER, *tid)),
        Op::Init { .. } | Op::Form { .. } | Op::Data(_) => None,
    }
}

/// Ops answered after completion carry the request TID in the time slot.
fn accepted_tid(slot: u64) -> u16 {
    slot as u16
}

/// Wrapping milliseconds of the NCP clock.
fn ms_of(now_us: u64) -> u32 {
    (now_us / 1000) as u32
}

/// `NWK_ADD_ENDPOINT` as a [`HostEndpoint`]; `None` when a cluster list is
/// longer than [`crate::port::MAX_ENDPOINT_CLUSTERS`].
fn host_endpoint(request: &NwkAddEndpoint<'_>) -> Option<HostEndpoint> {
    let mut endpoint = HostEndpoint {
        endpoint: request.ep,
        profile: request.profile,
        device_id: request.device_id,
        version: request.version,
        in_clusters: Vec::new(),
        out_clusters: Vec::new(),
    };
    for cluster in request.in_clusters.iter() {
        endpoint.in_clusters.push(cluster).ok()?;
    }
    for cluster in request.out_clusters.iter() {
        endpoint.out_clusters.push(cluster).ok()?;
    }
    Some(endpoint)
}

pub(crate) fn op_status(result: Result<(), OpError>) -> Status {
    match result {
        Ok(()) => Status::Success,
        Err(OpError::InvalidState) => Status::InvalidState,
        Err(OpError::NotFormed) => Status::NotFormed,
        Err(OpError::Storage) => Status::StorageError,
        Err(OpError::Unsupported) => Status::UnsupportedCommand,
        Err(OpError::InvalidParameter) => Status::InvalidParameter,
        Err(OpError::NoSpace) => Status::NoSpace,
        Err(OpError::Conflict) => Status::Conflict,
        Err(OpError::AlreadyExists) => Status::AlreadyExists,
        Err(OpError::Zigbee(_)) => Status::Failure,
    }
}

fn ncp_ready<C: CoordinatorPort>(
    cookie: u32,
    identity: &NcpIdentity,
    dropped_indications: u32,
    port: &mut C,
) -> EvtNcpReady {
    let counters = port.frame_counters();
    EvtNcpReady {
        ncp_cookie: cookie,
        reset_reason: identity.reset_reason,
        network_state: port.state() as u8,
        table_epoch: port.table_epoch(),
        nwk_fc_limit: counters.nwk_limit,
        aps_fc_limit: counters.aps_limit,
        dirty_writebacks: 0,
        dropped_indications,
    }
}

/// Queue an event on its home endpoint with that endpoint's next sequence.
pub(crate) fn push_event<'a, T: zigbee_zrhp::codec::Wire<'a> + zigbee_zrhp::msg::MessageDef>(
    queues: &mut EndpointQueues<QUEUE_BYTES>,
    seqs: &mut [u16; Endpoint::COUNT],
    body: &T,
) -> bool {
    let Some(endpoint) = home_endpoint(T::ID) else {
        return false;
    };
    let seq = next_seq(seqs, endpoint);
    let queue = queues.queue(endpoint);
    let room = event_room(queue);
    queue
        .push_with(|w| {
            w.event(seq, body)?;
            if w.written().len() > room {
                return Err(zigbee_zrhp::codec::CodecError::BufferFull);
            }
            Ok(())
        })
        .is_ok()
}

/// `count` events did not reach the host: counted and to be reported.
fn note_lost(unreported: &mut u32, counters: &mut QueueCounters, count: u32) {
    *unreported = unreported.saturating_add(count);
    counters.indications_dropped = counters.indications_dropped.saturating_add(count);
}

/// Bytes `queue` still takes in events ([`EVENT_BYTES`]).
pub(crate) fn event_room(queue: &TxQueue<QUEUE_BYTES>) -> usize {
    let (_, bytes) = queued_events(queue.queued());
    EVENT_BYTES.saturating_sub(bytes).min(queue.free())
}

/// The events among whole encoded `messages`: how many, and their bytes.
fn queued_events(messages: &[u8]) -> (u32, usize) {
    let (mut count, mut bytes, mut rest) = (0, 0, messages);
    while let Ok(header) = zigbee_zrhp::msg::MsgHeader::parse(rest) {
        let end = zigbee_zrhp::msg::HEADER_LEN + usize::from(header.len);
        let Some(next) = rest.get(end..) else {
            break;
        };
        if header.kind == Kind::Event {
            count += 1;
            bytes += end;
        }
        rest = next;
    }
    (count, bytes)
}

impl<const LOG_N: usize> Ncp<LOG_N> {
    /// [`Self::new`] directly into caller-provided (normally static)
    /// storage, field by field: neither the NCP (about 33 KiB) nor its link
    /// engine (about 22 KiB) is built on the stack and moved. Firmware
    /// calls it through [`crate::setup::new_ncp`], its own boot frame.
    pub fn new_into(
        dst: &mut core::mem::MaybeUninit<Self>,
        identity: NcpIdentity,
        cookie: u32,
        now_us: u64,
    ) -> &mut Self {
        // Every field is written below, with the value `new` gives it; a
        // new field must be added to both.
        let _exhaustive = |ncp: &Self| {
            let Self {
                link: _,
                queues: _,
                tx: _,
                tx_len: _,
                tx_off: _,
                tx_progress_us: _,
                need_delimiter: _,
                burst_open: _,
                identity: _,
                negotiated: _,
                event_seq: _,
                ops: _,
                data_inflight: _,
                key_export_locked: _,
                pending_reset: _,
                uart_switch: _,
                log_drop_report: _,
                counters: _,
                pending_diag: _,
                reported_nwk_limit: _,
                reported_aps_limit: _,
                nwk_checkpoints: _,
                indication_drops_unreported: _,
                boot_us: _,
                retry: _,
                backup: _,
                coex: _,
                host_caps: _,
                held_credits: _,
                deferred: _,
                pending_channel: _,
                permit_join_seen: _,
                permit_join_report: _,
                energy_scan: _,
                active_scan: _,
                tx_power_request: _,
                tx_power: _,
                child_polls: _,
                route_records: _,
                fw_wait: _,
                fw_transfer_us: _,
                restore_us: _,
                host_activity: _,
            } = ncp;
        };
        let reason = match identity.reset_reason {
            3 => ResetReason::Watchdog,
            5 => ResetReason::FirmwareUpdate,
            _ => ResetReason::PowerOn,
        };
        let slot = dst.as_mut_ptr();
        // SAFETY: `slot` is valid, aligned, uninitialized storage for `Self`
        // and every field is written exactly once before the reference is
        // created.
        unsafe {
            use core::ptr::addr_of_mut;
            addr_of_mut!((*slot).link).write(Link::new(link_config(), cookie.max(1)));
            addr_of_mut!((*slot).queues).write(EndpointQueues::new());
            // An all-zero byte array is a valid value.
            addr_of_mut!((*slot).tx).write_bytes(0, 1);
            addr_of_mut!((*slot).tx_len).write(0);
            addr_of_mut!((*slot).tx_off).write(0);
            addr_of_mut!((*slot).tx_progress_us).write(now_us);
            addr_of_mut!((*slot).need_delimiter).write(false);
            addr_of_mut!((*slot).burst_open).write(false);
            addr_of_mut!((*slot).identity).write(identity);
            addr_of_mut!((*slot).negotiated).write(false);
            addr_of_mut!((*slot).event_seq).write([0; Endpoint::COUNT]);
            addr_of_mut!((*slot).ops).write(Deque::new());
            addr_of_mut!((*slot).data_inflight).write(0);
            addr_of_mut!((*slot).key_export_locked).write(false);
            addr_of_mut!((*slot).pending_reset).write(None);
            addr_of_mut!((*slot).uart_switch).write(None);
            addr_of_mut!((*slot).log_drop_report).write(None);
            addr_of_mut!((*slot).counters).write(QueueCounters::default());
            addr_of_mut!((*slot).pending_diag).write(Deque::new());
            addr_of_mut!((*slot).reported_nwk_limit).write(0);
            addr_of_mut!((*slot).reported_aps_limit).write(0);
            addr_of_mut!((*slot).nwk_checkpoints).write(0);
            addr_of_mut!((*slot).indication_drops_unreported).write(0);
            addr_of_mut!((*slot).boot_us).write(now_us);
            addr_of_mut!((*slot).retry).write(crate::retry::RetryCache::new());
            crate::backup::BackupState::write_into(addr_of_mut!((*slot).backup));
            addr_of_mut!((*slot).coex).write((false, 0));
            addr_of_mut!((*slot).host_caps).write(0);
            addr_of_mut!((*slot).held_credits).write([0; Endpoint::COUNT]);
            addr_of_mut!((*slot).deferred).write(Deque::new());
            addr_of_mut!((*slot).pending_channel).write(None);
            addr_of_mut!((*slot).permit_join_seen).write(None);
            addr_of_mut!((*slot).permit_join_report).write(false);
            addr_of_mut!((*slot).energy_scan).write(None);
            addr_of_mut!((*slot).active_scan).write(None);
            addr_of_mut!((*slot).tx_power_request).write(None);
            addr_of_mut!((*slot).tx_power).write(None);
            addr_of_mut!((*slot).child_polls).write(PollLimiter::new());
            addr_of_mut!((*slot).route_records).write(RouteRecordLimiter::new());
            addr_of_mut!((*slot).fw_wait).write(None);
            addr_of_mut!((*slot).fw_transfer_us).write(None);
            addr_of_mut!((*slot).restore_us).write(0);
            addr_of_mut!((*slot).host_activity).write(false);
            let ncp = &mut *slot;
            ncp.link.open(now_us, reason);
            ncp
        }
    }
}

/// Whether the response to `(msg_id, tid)` is among the queued `messages`.
fn answer_queued(messages: &[u8], msg_id: u16, tid: u16) -> bool {
    let mut rest = messages;
    while let Ok(header) = zigbee_zrhp::msg::MsgHeader::parse(rest) {
        if header.kind == Kind::Response && header.msg_id == msg_id && header.tid == tid {
            return true;
        }
        let end = zigbee_zrhp::msg::HEADER_LEN + usize::from(header.len);
        let Some(next) = rest.get(end..) else {
            break;
        };
        rest = next;
    }
    false
}

/// Cache the response to `(msg_id, tid)` among the messages just queued
/// (spec 6.5).
fn remember_response(cache: &mut crate::retry::RetryCache, queued: &[u8], msg_id: u16, tid: u16) {
    let mut rest = queued;
    while rest.len() >= zigbee_zrhp::msg::HEADER_LEN {
        let Ok(header) = zigbee_zrhp::msg::MsgHeader::parse(rest) else {
            return;
        };
        let end = zigbee_zrhp::msg::HEADER_LEN + usize::from(header.len);
        if rest.len() < end {
            return;
        }
        if header.kind == Kind::Response && header.msg_id == msg_id && header.tid == tid {
            cache.remember(tid, msg_id, &rest[zigbee_zrhp::msg::HEADER_LEN..end]);
            return;
        }
        rest = &rest[end..];
    }
}

/// Every counter of the groups in `group_mask`, in group then id order
/// (spec 7.8).
fn visit_counters<C: CoordinatorPort, P: NcpPlatform>(
    group_mask: u8,
    link: &NcpLink,
    counters: &QueueCounters,
    port: &C,
    platform: &P,
    sink: &mut dyn FnMut(u16, u32),
) {
    if group_mask & 0x01 != 0 {
        for (id, value) in link.counters().entries() {
            sink(id, value);
        }
    }
    platform.visit_counters(group_mask, sink);
    port.visit_counters(group_mask, sink);
    for (bit, first, values) in [
        (0x08, 0x0401, &counters.aps[..]),
        (0x10, 0x0501, &counters.security[..]),
    ] {
        if group_mask & bit != 0 {
            for (id, value) in (first..).zip(values) {
                sink(id, *value);
            }
        }
    }
    if group_mask & 0x40 != 0 {
        for (id, value) in [
            (0x0701, counters.aps_high_water),
            (0x0702, counters.busy_responses),
            (0x0703, counters.indications_dropped),
            (0x0704, counters.log_dropped),
            (0x0705, counters.bad_batches),
            (0x0706, counters.child_poll_events),
            (0x0707, counters.child_polls_coalesced),
            (0x0708, counters.child_polls_dropped),
        ] {
            sink(id, value);
        }
        for (id, value) in [
            (0x070B, counters.route_record_events),
            (0x070C, counters.route_records_suppressed),
            (0x070D, counters.route_records_dropped),
        ] {
            sink(id, value);
        }
        if let Some(stack) = platform.stack_usage() {
            sink(0x0709, stack.high_water);
            sink(0x070A, stack.size);
        }
    }
    crate::gp::visit_counters(group_mask, sink);
}

/// `coex_enable` as reported (`SYS_GET_STATUS.flags` bit 2, `SYS_GET_CONFIG`)
/// and as passed on with a new priority mask: the platform's own state when
/// it knows it (it may have turned PTA off after a fault), else the last
/// accepted request. Declared last: the lines above keep their numbers.
fn coex_on<P: NcpPlatform>(requested: bool, platform: &P) -> bool {
    platform.pta_active().unwrap_or(requested)
}

/// Acknowledged unicasts accepted but not yet handed to the stack.
fn queued_acked(ops: &Deque<(Op, u64), { MAX_APS_INFLIGHT + 4 }>) -> usize {
    ops.iter()
        .filter(|(op, _)| matches!(op, Op::Data(data) if data.needs_aps_ack()))
        .count()
}

/// Whether `data` fits: anything but an acknowledged unicast always does;
/// that one needs an APS ACK-table entry the port can still track, counting
/// the acknowledged unicasts queued ahead of it.
fn ack_slot_free<C: CoordinatorPort>(
    ops: &Deque<(Op, u64), { MAX_APS_INFLIGHT + 4 }>,
    port: &C,
    data: &DataRequest,
) -> bool {
    if !data.needs_aps_ack() {
        return true;
    }
    port.ack_slots_available()
        .is_none_or(|available| queued_acked(ops) < available)
}

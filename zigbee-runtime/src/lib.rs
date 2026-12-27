//! Zigbee Device Runtime — the top-level integration layer.
//!
//! This crate provides:
//! - `ZigbeeDevice` builder API for easy device creation
//! - Event loop that drives MAC→NWK→APS→ZCL processing
//! - NV storage abstraction for persistent state
//! - Power management hooks for sleepy end devices
//! - Pre-built device type templates (sensor, light, switch, etc.)
//!
//! # Example
//! ```rust,no_run,ignore
//! use zigbee_runtime::ZigbeeDevice;
//! use zigbee_mac::mock::MockMac;
//! use zigbee_zcl::{ClusterId, DeviceId};
//!
//! let mac = MockMac::new([1,2,3,4,5,6,7,8]);
//! let mut device = ZigbeeDevice::builder(mac)
//!     .device_type(DeviceType::EndDevice)
//!     .endpoint(1, 0x0104, DeviceId::TEMPERATURE_SENSOR, |ep| {
//!         ep.cluster_server(ClusterId::BASIC)
//!           .cluster_server(ClusterId::TEMPERATURE)
//!     })
//!     .build();
//!
//! device.start().await;
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

#[cfg(test)]
extern crate std;

#[cfg(feature = "trace")]
macro_rules! rt_trace {
    ($($arg:tt)*) => {
        log::trace!($($arg)*);
    };
}
#[cfg(not(feature = "trace"))]
macro_rules! rt_trace {
    ($($arg:tt)*) => {};
}

/// Await a future with its state machine emitted out of line.
///
/// An `async fn` body compiles to a coroutine whose resume function is a
/// separate MIR body, and `#[inline(never)]` on the `async fn` applies to the
/// constructor that returns the future rather than to that resume function. A
/// future awaited from exactly one place is therefore folded into its caller's
/// state machine however it is annotated, which is how the runtime's tick and
/// receive futures grow into single functions of tens of kilobytes.
///
/// Polling through `Pin<&mut dyn Future>` puts the resume function behind a
/// vtable, so it is emitted once as its own function and the caller keeps only
/// the poll loop. The future is still pinned in the caller's own coroutine
/// frame, where an inline `.await` would also have put it, so this costs one
/// static vtable, one indirect call, and whatever the coroutine layout can no
/// longer overlap now that the sub-future is one opaque blob — measured at
/// +480 bytes of frame for the whole TLSR8258 router tick and receive path
/// against 16.7 KiB of flash.
///
/// It must stay a macro: wrapping the same thing in a generic `async fn` makes
/// the caller hold the moved-from temporary *and* the wrapper coroutine across
/// the await, so every outlined future's state is stored twice. That form
/// measured +13.8 KiB of coroutine frame on the same build, past the 16 KiB
/// SVC stack.
///
/// Use it for large sub-futures awaited once — periodic maintenance, lifecycle
/// transitions, per-frame processing. On a small leaf call the vtable and the
/// indirect call cost more than the inlining saves.
macro_rules! await_out_of_line {
    ($future:expr) => {{
        let future = core::pin::pin!($future);
        let future: core::pin::Pin<&mut dyn core::future::Future<Output = _>> = future;
        future.await
    }};
}
// The `device` submodules `use crate::*`. Without this re-export that glob
// would also carry `zigbee_types::await_out_of_line!` (through
// `use zigbee_types::*`), ambiguous with this macro there. With it the glob
// carries this same macro, which they keep resolving textually.
#[allow(unused_imports)]
pub(crate) use await_out_of_line;

/// Await a sub-future constructed directly in its pinned slot; see
/// `zigbee_types::await_in_place!`. Used only on measured deep poll chains
/// where a non-inlined constructor would otherwise return the whole sub-future
/// into a caller poll-frame temporary (HW-04).
///
/// The TLSR8258 tc32 backend emits that construct-then-move copy on the
/// steering/rejoin chain. So does the EFR32MG22 sleepy sensor's build, whose
/// product enables `in-place-futures` (3.5 KB less stack for 0.3 KB flash).
/// On other targets the per-site constructors cost flash (10-13 KB on
/// ESP32/CC2340) without a stack gain, so they keep a plain `.await`.
#[cfg(any(target_arch = "tc32", feature = "in-place-futures"))]
macro_rules! await_in_place {
    ($future:expr) => {{
        let slot = core::pin::pin!(core::option::Option::None);
        zigbee_types::emplace_future(slot, || $future).await
    }};
}

#[cfg(not(any(target_arch = "tc32", feature = "in-place-futures")))]
macro_rules! await_in_place {
    ($future:expr) => {
        $future.await
    };
}
// Shadows `zigbee_types::await_in_place!` in the `device` submodules' glob
// import, like `await_out_of_line` above.
#[allow(unused_imports)]
pub(crate) use await_in_place;

#[doc(hidden)]
pub use zigbee_types::emplace_future;

pub mod aps_table_store;
pub mod binding_persistence;
pub mod builder;
pub mod child_store;
/// `ZigbeeDevice` behaviour, one `impl` block per responsibility.
mod device;
pub mod event_loop;
pub mod firmware_writer;
#[cfg(test)]
mod flash_source_guard;
pub mod log_nv;
#[cfg(feature = "router")]
mod network_key_forwarding;
#[cfg(feature = "router")]
use network_key_forwarding::ParentNetworkKeyForwarding;
#[cfg(feature = "router")]
pub use network_key_forwarding::{
    DEFAULT_NETWORK_KEY_MAX_POLL_INTERVAL_US, NETWORK_KEY_DISTRIBUTION_WINDOW_US,
};
pub mod node;
pub mod nv_storage;
#[cfg(feature = "ota")]
pub mod ota;
#[cfg(feature = "ota")]
pub mod ota_transport;
#[cfg(all(feature = "green-power", not(feature = "router")))]
compile_error!("`green-power` implements the GP proxy of a router: enable `router` too");
#[cfg(feature = "green-power")]
pub mod gp_store;
#[cfg(feature = "green-power")]
pub mod green_power;
pub mod power;
pub mod profile;
pub mod remote_reporting;
pub mod reporting_store;
pub mod role;
pub mod security_journal;
pub mod security_store;
pub mod synthetic_sensor;
pub mod templates;
#[cfg(feature = "trust-center")]
pub mod trust_center_runtime;
#[cfg(feature = "trust-center")]
pub mod trust_center_store;
pub(crate) mod zcl_dispatch;
pub(crate) mod zcl_wire;

use zigbee_aps::ApsAddress;
use zigbee_bdb::BdbLayer;
/// Re-exported so composition roots that depend only on `zigbee-runtime` can
/// select the unique-TCLK entry policy exposed via [`BdbLayer`].
use zigbee_mac::pib::PibPayload;
use zigbee_mac::{
    AssociationStatus, MacCommandEvent, MacDriver, MacError, McpsDataIndication,
    MlmeAssociateResponse, MlmeBeaconResponse, MlmeOrphanResponse,
};
// `CapabilityInfo` is only decoded on the parent-side Rejoin Request path,
// which is compiled solely in `router` builds.
#[cfg(feature = "router")]
use zigbee_mac::CapabilityInfo;
use zigbee_types::*;
use zigbee_zcl::clusters::Cluster;
use zigbee_zcl::clusters::basic::BasicCluster;
use zigbee_zcl::clusters::identify::IdentifyCluster;
use zigbee_zcl::foundation::reporting::ReportingEngine;
use zigbee_zcl::{ClusterId, DeviceId};

use crate::nv_storage::{NvItemId, NvStorage};
use crate::power::PowerManager;
use crate::security_store::{
    CommissioningSecurityPersistence, PersistentReplayCounter, PersistentSecurityState,
    SecurityStateStore, SecurityStoreError,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ReplayRetirementScope {
    Network,
    TrustCenterLink,
    ApplicationLink,
    GlobalAps,
}

/// Per-device scratch used while buffer-backed indications are alive.
///
/// `process_incoming()` has exclusive `&mut ZigbeeDevice` access, so these
/// cells cannot be accessed concurrently. Keeping them per instance avoids
/// the aliasing and false `Sync` guarantee of the previous global buffers.
struct RuntimeScratch {
    nwk: core::cell::UnsafeCell<[u8; 128]>,
    aps: core::cell::UnsafeCell<zigbee_aps::apsde::ApsFrameBuffer>,
    zcl: core::cell::UnsafeCell<[u8; 253]>,
}

impl RuntimeScratch {
    const fn new() -> Self {
        Self {
            nwk: core::cell::UnsafeCell::new([0; 128]),
            aps: core::cell::UnsafeCell::new(zigbee_aps::apsde::ApsFrameBuffer::new()),
            zcl: core::cell::UnsafeCell::new([0; 253]),
        }
    }
}

#[cfg(test)]
mod runtime_scratch_tests {
    use super::RuntimeScratch;

    #[test]
    fn scratch_storage_is_owned_by_each_runtime_instance() {
        let first = RuntimeScratch::new();
        let second = RuntimeScratch::new();

        unsafe {
            (*first.nwk.get())[0] = 0xA5;
            assert_eq!((*second.nwk.get())[0], 0);
            assert_ne!(first.nwk.get(), second.nwk.get());
        }
    }
}

/// Byte budget of a queued ZCL response payload
/// ([`PendingZclResponse::zcl_data`]).
///
/// Shared with `zcl_dispatch` so its compile-time proof that a cluster-specific
/// response can never overflow this buffer (and therefore never hits
/// `queue_frame`'s drop branch) stays tied to the real capacity.
///
/// Router builds send a longer response as APS fragments. A leaf has no
/// fragmentation: what does not fit one frame could be queued but never sent.
pub(crate) const PENDING_ZCL_DATA_CAP: usize = if cfg!(feature = "router") {
    128
} else {
    zigbee_aps::apsde::APS_MAX_PAYLOAD
};

/// A queued ZCL response to be sent in the next tick().
///
/// Because `process_incoming()` is sync but sending requires async MAC access,
/// we queue responses here and drain them in `tick()`.
pub(crate) struct PendingZclResponse {
    pub(crate) dst_addr: ShortAddress,
    pub(crate) dst_endpoint: u8,
    pub(crate) src_endpoint: u8,
    pub(crate) cluster_id: u16,
    pub(crate) zcl_data: heapless::Vec<u8, PENDING_ZCL_DATA_CAP>,
}

pub(crate) struct EndpointIdentifyCluster {
    pub(crate) endpoint: u8,
    pub(crate) cluster: IdentifyCluster,
}

/// Maximum number of endpoints on a device (endpoint 0 is ZDO, 1-240 are application).
///
/// `compact-endpoints` (implied by `compact-single-endpoint`) retains the
/// selected application endpoint plus one spare without tying capacity to the
/// logical Zigbee role.
#[cfg(feature = "compact-endpoints")]
pub const MAX_ENDPOINTS: usize = 2;
#[cfg(all(not(feature = "compact-endpoints"), feature = "router"))]
pub const MAX_ENDPOINTS: usize = 8;
#[cfg(all(not(feature = "compact-endpoints"), not(feature = "router")))]
pub const MAX_ENDPOINTS: usize = 4;
#[cfg(feature = "compact-endpoints")]
const _: () = assert!(MAX_ENDPOINTS <= zigbee_zdo::MAX_LOCAL_ENDPOINTS);

/// Which rejoin procedures the persisted security regime permits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RejoinFallback {
    /// Not a joined, commissioned record (factory-new or self-formed).
    NotRejoinable,
    /// Distributed security: only the secured NWK rejoin is allowed.
    SecureOnly,
    /// Centralized security: secured rejoin, then unsecured TC rejoin.
    TrustCenterRejoin,
}

/// Counters the legacy NV restore skips past the stored floor. Older records
/// stored the live counter rather than a write-ahead limit.
#[cfg(feature = "legacy-nv")]
pub const LEGACY_NV_FRAME_COUNTER_MARGIN: u32 = 1000;
/// Size of each write-ahead NWK frame-counter reservation in legacy NV.
/// The device stops securing frames when it is exhausted until the next
/// successful `save_state`.
#[cfg(feature = "legacy-nv")]
pub const LEGACY_NV_FRAME_COUNTER_RESERVATION: u32 = 4096;
/// Maximum clusters per endpoint
#[cfg(feature = "router")]
pub const MAX_CLUSTERS_PER_ENDPOINT: usize = 16;
#[cfg(not(feature = "router"))]
pub const MAX_CLUSTERS_PER_ENDPOINT: usize = 8;

/// Endpoint configuration.
#[derive(Debug, Clone)]
pub struct EndpointConfig {
    pub endpoint: u8,
    pub profile_id: u16,
    pub device_id: DeviceId,
    pub device_version: u8,
    pub server_clusters: heapless::Vec<ClusterId, MAX_CLUSTERS_PER_ENDPOINT>,
    pub client_clusters: heapless::Vec<ClusterId, MAX_CLUSTERS_PER_ENDPOINT>,
}

/// A reference to a cluster instance, tagged with its endpoint.
///
/// Pass a slice of these to `tick()` and `process_incoming()` so the runtime
/// can dispatch commands, read/write attributes, and send reports automatically.
/// Basic and Identify are owned by `ZigbeeDevice`; only application-owned
/// sensor and actuator clusters belong in this slice.
pub struct ClusterRef<'a> {
    pub endpoint: u8,
    pub cluster: &'a mut dyn Cluster,
}

/// When the next automatic secure-rejoin attempt may run.
///
/// The concrete deadline is only held while it lies in the future; once it is
/// observed due it collapses to [`SecureRejoinRetry::Due`] and is no longer
/// compared against the wrapping microsecond counter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SecureRejoinRetry {
    /// Attempt at the next opportunity.
    Due,
    /// Attempt once the monotonic microsecond counter reaches this value.
    At(u32),
}

/// User-initiated actions, triggered by button presses or application logic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UserAction {
    /// Join a network (BDB commissioning).
    Join,
    /// Rejoin a previously-joined network using stored NWK key.
    /// Use after `restore_state()` succeeds — skips full BDB commissioning
    /// and performs NWK-level rejoin on the last-known channel.
    Rejoin,
    /// Leave the current network.
    Leave,
    /// Toggle join/leave based on current state.
    Toggle,
    /// Open permit joining (coordinator/router only).
    PermitJoin(u8),
    /// Factory reset — leave network and clear all state.
    FactoryReset,
}

/// Outcome of one bounded, nonblocking parent-command maintenance step.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ParentCommandStep {
    pub processed: u8,
    pub failures: u8,
}

#[derive(Debug, Clone, Copy)]
struct PendingChildUpdate {
    poll_address: ShortAddress,
    device_address: IeeeAddress,
    device_short_address: ShortAddress,
    status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    expires_at_us: u32,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingChildReassignment {
    old_short_address: ShortAddress,
    new_short_address: ShortAddress,
    child_address: IeeeAddress,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct PendingChildDeparture {
    short_address: ShortAddress,
    child_address: IeeeAddress,
}

/// A *parent-only* NWK command outcome, extracted from
/// [`NwkCommandOutcome`](zigbee_nwk::nlde::NwkCommandOutcome) so it can be
/// dispatched statically through the role type.
///
/// Only a [`Router`](crate::role::Router) acts on these; [`EndDevice`] and
/// [`RelayRouter`] ignore them (see
/// [`DeviceRole::service_parent_nwk_outcome`](crate::role::DeviceRole::service_parent_nwk_outcome)),
/// which is what stops a relay — whose `NwkLayer::can_route` is `true` — from
/// answering a child Rejoin Request or serving End Device Timeout.
///
/// Public and `#[doc(hidden)]`: it only needs to be nameable by the role trait
/// method's signature, not part of the supported surface.
#[doc(hidden)]
#[derive(Debug, Clone, Copy)]
pub enum ParentNwkOutcome {
    /// A child asked to rejoin; answer with a Rejoin Response (and coupled
    /// Trust Center Update-Device).
    ChildRejoinRequest {
        src: ShortAddress,
        ieee: IeeeAddress,
        capability_info: u8,
        secured: bool,
    },
    /// A child requested an End Device Timeout; apply policy and transmit the
    /// 0x0C response.
    EndDeviceTimeoutRequest {
        src: ShortAddress,
        ieee: IeeeAddress,
        requested_timeout: u8,
    },
    /// An attached child announced that it left and has already been removed
    /// from the live NWK table.
    DeviceLeft {
        src: ShortAddress,
        ieee: IeeeAddress,
    },
    /// An end-device child's short address is in conflict (R22 §3.6.1.9.3):
    /// pick a new one for it and send an unsolicited Rejoin Response.
    ChildAddressConflict {
        child: ShortAddress,
        ieee: IeeeAddress,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrustCenterMode {
    Unknown,
    Centralized,
    Distributed,
}

/// Keepalive method selected from the negotiated `nwkParentInformation`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KeepaliveMethod {
    /// The parent keeps the child alive on MAC Data Poll. Used when the
    /// parent advertised bit 0, and when it answered with no bits at all
    /// (pre-R22 parents only implement poll-based aging).
    MacDataPoll,
    /// The parent only advertised End Device Timeout Request keepalive, or
    /// never answered at all — a poll would not refresh the child timer, so a
    /// fresh 0x0B has to be sent.
    TimeoutRequest,
}

/// R22 End Device Timeout client lifecycle state.
///
/// All timers are in whole seconds driven by the `elapsed_secs` a tick
/// reports, using saturating subtraction. A negotiated timeout can be days
/// long, which does not fit the microsecond monotonic clock used elsewhere in
/// the runtime.
///
/// This value is the entire runtime payload of the **client** lifecycle, and
/// it now lives *only* inside an [`EndDevice`](crate::role::EndDevice)'s inline
/// [`EndDeviceState`](crate::role::EndDeviceState) role state — a
/// [`RelayRouter`](crate::role::RelayRouter) or [`Router`](crate::role::Router)
/// carries none of it (see [`crate::role`]). Reached through the
/// [`EndDeviceRole`](crate::role::EndDeviceRole) accessors so only an
/// end-device monomorphization can name it.
///
/// Exposed as `pub` (opaque — its fields are `pub(crate)`) only so it can name
/// the return type of the sealed [`EndDeviceRole`](crate::role::EndDeviceRole)
/// accessors, exactly as [`ParentState`](crate::role::ParentState) is; it is
/// hidden from the public docs and carries no externally usable surface.
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EndDeviceTimeoutState {
    /// Seconds until the next keepalive is due. `None` while no keepalive is
    /// scheduled (not joined, or not an end device).
    pub(crate) keepalive_remaining_secs: Option<u32>,
    /// Seconds still allowed for an outstanding End Device Timeout Response.
    /// `Some(0)` means the wait expired and has not been serviced yet.
    pub(crate) response_remaining_secs: Option<u16>,
    /// Remaining no-response retransmissions of the current request.
    pub(crate) retries_left: u8,
    /// Polls and keepalive requests the parent left unanswered since the last
    /// contact with it.
    pub(crate) failures: u8,
    /// Polls since then that found the channel busy and were never on air.
    pub(crate) busy_polls: u8,
    /// A forced MAC poll is scheduled for the next runtime tick.
    pub(crate) forced_poll: bool,
    /// The initial request of a fresh negotiation is waiting for commissioning
    /// security (network key installed; unique-TCLK exchange finished or
    /// the bounded TCLK deferral elapsed).
    pub(crate) start_deferred: bool,
    /// Seconds the initial request has been deferred so far. Bounds how long
    /// a still-running unique-TCLK exchange may hold the request back.
    pub(crate) deferred_secs: u16,
    /// Deadline of the secure-rejoin retry armed by consecutive keepalive
    /// failures. A parent that acknowledges a poll before it is due
    /// disproves the evidence and cancels exactly that retry.
    pub(crate) keepalive_rejoin_at: Option<u32>,
    /// Deadline of the secure-rejoin retry armed because the parent left the
    /// End Device Timeout Request unanswered. Only an answer cancels it, not
    /// an acknowledged poll.
    pub(crate) unanswered_rejoin_at: Option<u32>,
}

impl EndDeviceTimeoutState {
    pub(crate) const fn new() -> Self {
        Self {
            keepalive_remaining_secs: None,
            response_remaining_secs: None,
            retries_left: 0,
            failures: 0,
            busy_polls: 0,
            forced_poll: false,
            start_deferred: false,
            deferred_secs: 0,
            keepalive_rejoin_at: None,
            unanswered_rejoin_at: None,
        }
    }

    /// Age both bounded timers by one tick.
    ///
    /// Saturating subtraction keeps `Some(0)` as the "expired but not yet
    /// serviced" state, which is what distinguishes a lapsed response wait
    /// from `None` (no request outstanding).
    fn advance(&mut self, elapsed_secs: u16) {
        let elapsed = elapsed_secs as u32;
        if let Some(remaining) = self.keepalive_remaining_secs.as_mut() {
            *remaining = remaining.saturating_sub(elapsed);
        }
        if let Some(remaining) = self.response_remaining_secs.as_mut() {
            *remaining = remaining.saturating_sub(elapsed_secs);
        }
        if self.start_deferred {
            self.deferred_secs = self.deferred_secs.saturating_add(elapsed_secs);
        }
    }
}

/// NIB fields that describe the End Device Timeout negotiation.
///
/// Compared around NWK receive processing to detect an accepted or refused End
/// Device Timeout Response without adding a public NWK command outcome.
///
/// Exposed as `pub` (opaque — its fields are private) only so it can name the
/// argument of the sealed, `#[doc(hidden)]`
/// [`DeviceRole::ed_apply_timeout_change`](crate::role::DeviceRole) hook; it is
/// hidden from the public docs and carries no externally usable surface.
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EndDeviceTimeoutSnapshot {
    parent_information: u8,
    parent_information_valid: bool,
    end_device_timeout: u8,
    requested_end_device_timeout: u8,
    accepts: u8,
}

/// The running Zigbee device — owns the full BDB→ZDO→APS→NWK→MAC stack.
///
/// The `R` type parameter is the compile-time logical role (see
/// [`crate::role`]): it
/// defaults to [`EndDevice`](crate::role::EndDevice) so existing
/// `ZigbeeDevice<M>` source keeps building an end device unchanged. A
/// [`Router`](crate::role::Router)-typed device can only be constructed from a
/// [`ParentMacDriver`](zigbee_mac::ParentMacDriver) backend and gains the
/// parent-only operational APIs.
///
/// The parent operational surface is bounded on
/// [`ParentRole`](crate::role::ParentRole), so a leaf end device cannot even
/// name it — the following does not compile:
///
/// ```compile_fail
/// use zigbee_runtime::ZigbeeDevice;
/// use zigbee_mac::mock::MockMac;
///
/// let mut device = ZigbeeDevice::builder(MockMac::new([0x11; 8])).build();
/// // `permit_joining` lives behind `ParentRole`; an `EndDevice` has no such
/// // method, so this is a compile error rather than a silent no-op.
/// let _ = device.permit_joining(0);
/// ```
///
/// The same holds for `announce_parent`, `service_parent_commands` and the
/// child-table persistence APIs:
///
/// ```compile_fail
/// use zigbee_runtime::ZigbeeDevice;
/// use zigbee_mac::mock::MockMac;
///
/// let mut device = ZigbeeDevice::builder(MockMac::new([0x11; 8])).build();
/// let _ = device.announce_parent();
/// ```
///
/// ```compile_fail
/// use zigbee_runtime::ZigbeeDevice;
/// use zigbee_runtime::child_store::RamChildTableStore;
/// use zigbee_mac::mock::MockMac;
///
/// let mut device = ZigbeeDevice::builder(MockMac::new([0x11; 8])).build();
/// let mut store = RamChildTableStore::new();
/// // Durable child-table persistence is parent-only: a leaf device has no
/// // children, so `save_child_table_if_dirty` does not exist on it.
/// let _ = device.save_child_table_if_dirty(&mut store);
/// ```
///
/// ```compile_fail
/// use zigbee_runtime::ZigbeeDevice;
/// use zigbee_mac::mock::MockMac;
///
/// let device = ZigbeeDevice::builder(MockMac::new([0x11; 8])).build();
/// // So is the dirty query that drives it.
/// let _ = device.child_table_dirty();
/// ```
///
/// Symmetrically, the R22 End Device Timeout **client** API is bounded on
/// [`EndDeviceRole`](crate::role::EndDeviceRole), so a router-typed device
/// cannot name it — the following does not compile (rather than being a
/// success-shaped no-op on a router):
///
/// ```compile_fail
/// use zigbee_runtime::ZigbeeDevice;
/// use zigbee_runtime::role::Router;
/// use zigbee_mac::mock::MockMac;
///
/// let mut device: ZigbeeDevice<_, Router> =
///     ZigbeeDevice::builder(MockMac::new([0x11; 8])).build_router();
/// // `send_ed_timeout_request` is the leaf-only client obligation; a `Router`
/// // has no such method.
/// let _ = device.send_ed_timeout_request();
/// ```
#[derive(Debug, Clone, Copy)]
struct DeferredMgmtLeave {
    source: ShortAddress,
    transaction_sequence: u8,
    request: zigbee_zdo::network_mgmt::MgmtLeaveReq,
}

pub struct ZigbeeDevice<M: MacDriver, R: crate::role::DeviceRole = crate::role::EndDevice> {
    /// BDB layer (transitively owns ZDO → APS → NWK → MAC).
    bdb: BdbLayer<M>,
    /// Application endpoint configurations.
    endpoints: heapless::Vec<EndpointConfig, MAX_ENDPOINTS>,
    /// ZCL attribute reporting engine.
    ///
    /// Holds *every* reporting configuration — the product's own defaults as
    /// well as anything a remote client configured. Interview completion is
    /// therefore tracked separately in `remote_reporting`.
    reporting: ReportingEngine,
    /// Clusters a remote ZCL client successfully configured reporting for.
    ///
    /// See [`remote_reporting`](crate::remote_reporting) — deliberately
    /// distinct from `reporting` so a locally installed default can never be
    /// mistaken for a completed coordinator interview.
    remote_reporting: remote_reporting::RemoteReportingState,
    /// Power management.
    power: PowerManager,
    /// Monotonic millisecond clock accumulated from `tick()` deltas.
    power_now_ms: u32,
    /// Whether `tick()` owns sleepy-end-device parent polling.
    automatic_polling: bool,
    /// Pending user action (set by button press, consumed by tick).
    pending_action: Option<UserAction>,
    /// Locally generated Trust Center command awaiting the application-facing
    /// event loop. Incoming commands stay in the APS receive slot only for the
    /// duration of `process_incoming()`.
    #[cfg(feature = "router")]
    pending_security_indication: Option<zigbee_aps::apsme::ApsmeSecurityIndication>,
    /// Final APSDE-DATA.confirm of the last fragmented send, collected from
    /// APS until the application takes it
    /// ([`ZigbeeDevice::take_fragmented_send_confirm`]).
    #[cfg(feature = "router")]
    fragmented_send_confirm: Option<zigbee_aps::apsde::ApsdeDataConfirm>,
    /// Store-backed receive paths delay APS ACKs until security state is durable.
    defer_aps_ack: bool,
    /// Request an APS acknowledgement on unicast attribute reports.
    report_aps_ack: bool,
    /// The current LeaveRequested event came from a self-targeted TC Remove-Device.
    trust_center_removal_pending: bool,
    /// Accepted Mgmt_Leave whose response waits for durable reset/rejoin intent.
    deferred_mgmt_leave: Option<DeferredMgmtLeave>,
    binding_persistence: binding_persistence::BindingPersistence,
    /// ZCL transaction sequence counter.
    zcl_seq: u8,
    /// Standard clusters owned and configured by DeviceBuilder.
    basic_cluster: BasicCluster,
    identify_clusters: heapless::Vec<EndpointIdentifyCluster, MAX_ENDPOINTS>,
    /// Channel mask for network scanning.
    channel_mask: ChannelMask,
    /// Queued ZCL responses to send in next tick().
    #[cfg(feature = "router")]
    pending_responses: heapless::Vec<PendingZclResponse, 4>,
    #[cfg(not(feature = "router"))]
    pending_responses: heapless::Vec<PendingZclResponse, 2>,
    /// Per-instance receive/decrypt/serialize scratch storage.
    scratch: RuntimeScratch,
    /// Flag: network state has changed and should be persisted.
    state_dirty: bool,
    /// Fingerprint of APS binding/group state at the last successful durable
    /// checkpoint.
    persisted_aps_table_fingerprint: u32,
    /// Whether an APS table snapshot has been loaded or stored this power
    /// cycle.
    aps_tables_persisted: bool,
    /// Next automatic secure-rejoin attempt, `None` when none is pending.
    secure_rejoin_retry_at: Option<SecureRejoinRetry>,
    /// Per-role runtime state (see [`crate::role::RoleState`]).
    ///
    /// This is where every role-specific runtime field now lives, keeping each
    /// role's RAM off the others: a [`RelayRouter`](crate::role::RelayRouter)
    /// selects the zero-sized [`NonParentState`](crate::role::NonParentState),
    /// an [`EndDevice`](crate::role::EndDevice) selects
    /// [`EndDeviceState`](crate::role::EndDeviceState) (the R22 End Device
    /// Timeout *client* lifecycle), and a [`Router`](crate::role::Router)
    /// selects [`ParentState`](crate::role::ParentState) (the deferred
    /// child-update queue and Parent Announce flag). So a relay carries no role
    /// RAM at all, an end device carries only the client timeout state, and a
    /// router carries only the parent/server state. Role-only helpers reach the
    /// concrete state through [`ParentRole`](crate::role::ParentRole) /
    /// [`EndDeviceRole`](crate::role::EndDeviceRole).
    role_state: R::State,
    /// Green Power proxy state (GP 1.1 Proxy Basic).
    #[cfg(feature = "green-power")]
    green_power: green_power::GreenPowerState,
    /// Zero-sized compile-time logical role marker.
    _role: core::marker::PhantomData<R>,
}

/// Role-agnostic constructor entry point.
///
/// Pinned to the default [`EndDevice`](crate::role::EndDevice) role so
/// `ZigbeeDevice::builder(mac)` resolves without a role annotation; the actual
/// role is chosen when the returned builder is finalized with
/// [`build`](crate::builder::DeviceBuilder::build) (end device) or
/// [`build_router`](crate::builder::DeviceBuilder::build_router) (router).
impl<M: MacDriver> ZigbeeDevice<M, crate::role::EndDevice> {
    /// Create a new device builder.
    pub fn builder(mac: M) -> builder::DeviceBuilder<M> {
        builder::DeviceBuilder::new(mac)
    }
}

impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    const SECURE_REJOIN_RETRY_DELAY_US: u32 = 5_000_000;
    #[cfg(feature = "router")]
    const PARENT_RX_SLICE_US: u32 = 20_000;
    const MAX_PARENT_COMMANDS_PER_STEP: u8 = 4;
    #[cfg(feature = "router")]
    const PENDING_CHILD_UPDATE_TIMEOUT_US: u32 = 10_000_000;
    /// Poll cadence hint while the event-driven commissioning security
    /// handshake is still running after network-up.
    ///
    /// The handshake advances one bounded step per tick and its shortest
    /// per-message response window is 1.5 s, so the application has to come
    /// back well inside that window for retransmissions and the overall
    /// 15 s deadline to be honoured.
    const COMMISSIONING_POLL_MS: u32 = 50;
    /// How long an End Device Timeout Response may take to arrive. The
    /// response is delivered indirectly, so this has to cover the parent's
    /// transaction persistence plus one forced poll.
    const ED_TIMEOUT_RESPONSE_WAIT_SECS: u16 = 5;
    /// Retransmissions of an End Device Timeout Request that drew no response.
    const ED_TIMEOUT_MAX_RETRIES: u8 = 2;
    /// Longest a still-running unique-TCLK exchange may hold back the initial
    /// End Device Timeout Request once the network key is installed.
    ///
    /// Parents may age out a new child that has not negotiated its timeout
    /// within seconds: an IKEA TRETAKT (EmberZNet) parent dropped a PB-03F
    /// child 9.8 s after association while a lost Node_Desc_rsp stretched the
    /// TCLK exchange, then answered its polls with NWK Leave(rejoin). GSDK
    /// end devices send the request right after network-up, before the TCLK
    /// update. Keep the short grace that lets Transport-Key re-deliveries
    /// settle, but never wait for the whole (up to 45 s) exchange.
    const ED_TIMEOUT_TCLK_DEFER_MAX_SECS: u16 = 2;
    /// Consecutive forced keepalive TX/poll failures tolerated before the
    /// existing secured-rejoin retry path is scheduled.
    const ED_TIMEOUT_MAX_FAILURES: u8 = 3;
    /// Polls refused by a busy channel that weigh as much as one the parent
    /// left unanswered.
    const BUSY_POLLS_PER_FAILURE: u8 = 3;

    /// Provision the product-specific distributed-security global link key.
    ///
    /// The public BDB certification-test key is deliberately not installed by
    /// default; production firmware must supply its certified key explicitly.
    pub fn set_distributed_security_link_key(&mut self, key: zigbee_aps::security::AesKey) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .set_distributed_security_link_key(key);
    }

    /// Allocate the next ZCL sequence number.
    fn next_zcl_seq(&mut self) -> u8 {
        let s = self.zcl_seq;
        self.zcl_seq = self.zcl_seq.wrapping_add(1);
        s
    }
}

/// Raw APS indications for an external host (declared last, see above).
#[cfg(feature = "host-passthrough")]
pub mod host_passthrough;
#[cfg(feature = "host-wake")]
pub mod host_wake;
/// Small durable application settings (declared last: keeps the line
/// numbers above, which panic locations embed, unchanged).
pub mod settings_journal;

/// Table capacity selection: `ncp` with the `ncp-capacity` feature (the
/// coordinator NCP, ZRHP spec 8.9), otherwise `default`. Only evaluated in
/// constant contexts (declared last, like the modules above).
pub(crate) const fn ncp_capacity(default: usize, ncp: usize) -> usize {
    if cfg!(feature = "ncp-capacity") {
        ncp
    } else {
        default
    }
}

/// Background pre-erase of journal spare sectors.
#[cfg(feature = "journal-pre-erase")]
mod spare_erase;
/// Streamed multi-slot Trust Center journal of the coordinator NCP.
#[cfg(feature = "ncp-capacity")]
pub mod trust_center_stream;

/// Combo GP Pairing Configuration and Translation Table, end to end. Two
/// application endpoints plus 242 do not fit the compact endpoint table.
#[cfg(all(
    test,
    feature = "router",
    feature = "green-power-translation-table",
    not(feature = "compact-endpoints")
))]
#[path = "green_power/translation_tests.rs"]
mod gp_translation_tests;

/// GP sink configuration issued by the local application.
#[cfg(feature = "green-power-translation-table")]
#[path = "green_power/local_config.rs"]
mod gp_local_config;

/// GPD Channel Request on a combo, end to end.
#[cfg(all(
    test,
    feature = "router",
    feature = "green-power-channel-request",
    feature = "green-power-bidirectional"
))]
#[path = "green_power/channel_request_tests.rs"]
mod gp_channel_request_tests;

/// gpsSecurityLevel InvolveTC from the join.
#[cfg(feature = "green-power-involve-tc")]
#[path = "green_power/involve_tc.rs"]
mod gp_involve_tc;

/// The sink's view of this node (addresses, network key).
#[cfg(feature = "green-power-sink")]
#[path = "green_power/sink_keys.rs"]
mod gp_sink_keys;

/// GPD key provisioning on a combo, end to end.
#[cfg(all(
    test,
    feature = "router",
    feature = "green-power-key-provisioning",
    feature = "green-power-bidirectional"
))]
#[path = "green_power/key_provisioning_tests.rs"]
mod gp_key_provisioning_tests;

// Runtime tests that span several `device` modules.
#[cfg(test)]
#[path = "tests/builder_cluster.rs"]
mod builder_cluster_tests;

#[cfg(all(test, not(feature = "host-passthrough")))]
#[path = "tests/resume/mod.rs"]
mod resume_tests;

#[cfg(all(test, feature = "router", not(feature = "global-aps-counter")))]
#[path = "tests/parent_router/mod.rs"]
mod parent_router_tests;

/// Typed-role and parent-capability boundary tests.
///
/// These compile-time and runtime checks prove that:
/// - an ordinary [`MacDriver`] backend constructs and uses an end-device-role
///   device (the default role), and
/// - a router-role device is type-bounded by
///   [`ParentMacDriver`](zigbee_mac::ParentMacDriver), so it cannot be built on
///   a MAC backend that cannot parent.
#[cfg(test)]
#[path = "tests/role.rs"]
mod role_tests;

/// Durable IAS Zone enrolment (declared last, like `settings_journal`).
pub mod ias_zone_store;

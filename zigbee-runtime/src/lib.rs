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

/// Await a sub-future constructed directly in its pinned slot; see
/// `zigbee_types::await_in_place!`. Used only on measured deep poll chains
/// where a non-inlined constructor would otherwise return the whole sub-future
/// into a caller poll-frame temporary (HW-04).
///
/// Only the TLSR8258 tc32 backend emits that construct-then-move copy on the
/// steering/rejoin chain; on every other target the per-site constructors
/// cost flash (10-13 KB on ESP32/CC2340) without a stack gain, so they keep a
/// plain `.await`.
#[cfg(target_arch = "tc32")]
macro_rules! await_in_place {
    ($future:expr) => {{
        let slot = core::pin::pin!(core::option::Option::None);
        zigbee_types::emplace_future(slot, || $future).await
    }};
}

#[cfg(not(target_arch = "tc32"))]
macro_rules! await_in_place {
    ($future:expr) => {
        $future.await
    };
}

#[doc(hidden)]
pub use zigbee_types::emplace_future;

pub mod aps_table_store;
pub mod binding_persistence;
pub mod builder;
pub mod child_store;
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

/// Copy an NWK data indication's payload into the receive scratch and extract
/// its routing/security metadata.
///
/// Hoisted out of `process_incoming` as a plain **synchronous, non-generic**
/// helper — it never touches the `MacDriver`, so it is compiled once instead
/// of being monomorphised into every backend's async receive future, the same
/// codegen boundary the synchronous ZCL dispatcher relies on. The two
/// [`NwkIndication`](zigbee_nwk::nlde::NwkIndication) arms differ only in how
/// the payload is stored (borrowed from the MAC buffer vs owned after
/// decryption); folding them into a single copy+unpack removes the duplicated
/// arm from the receive future. Returns `None` when the frame carried no
/// NLDE-DATA payload (a dropped frame), matching the former inline `None` arm.
#[inline(never)]
fn unpack_nwk_indication(
    scratch_nwk: &mut [u8; 128],
    nwk_indication: Option<zigbee_nwk::nlde::NwkIndication<'_>>,
) -> Option<(
    ShortAddress,
    ShortAddress,
    bool,
    zigbee_aps::apsde::IncomingNwkSecurity,
    usize,
)> {
    let nwk = nwk_indication?;
    let (payload, dst, src, security_use, security_source, src_ieee): (
        &[u8],
        ShortAddress,
        ShortAddress,
        bool,
        Option<IeeeAddress>,
        Option<IeeeAddress>,
    ) = match &nwk {
        zigbee_nwk::nlde::NwkIndication::Borrowed(data) => (
            data.payload,
            data.dst_addr,
            data.src_addr,
            data.security_use,
            data.security_source,
            data.src_ieee,
        ),
        zigbee_nwk::nlde::NwkIndication::Owned(data) => (
            data.payload.as_slice(),
            data.dst_addr,
            data.src_addr,
            data.security_use,
            data.security_source,
            data.src_ieee,
        ),
    };
    let len = payload.len().min(scratch_nwk.len());
    scratch_nwk[..len].copy_from_slice(&payload[..len]);
    // The auxiliary security header names the last hop; the NWK header
    // extended source (when present) names the end-to-end originator that
    // APS must authenticate commands such as Update-Device against.
    let mut security = zigbee_aps::apsde::IncomingNwkSecurity::new(security_use, security_source);
    if let Some(originator) = src_ieee {
        security = security.with_originator(originator);
    }
    Some((dst, src, security_use, security, len))
}

/// Extract the APS routing metadata (destination endpoint, cluster and source
/// short address) from a parsed indication and emit the RX trace/log line.
///
/// Like [`unpack_nwk_indication`], this is a synchronous, non-generic step of
/// the receive path, so one `#[inline(never)]` copy is shared by every backend
/// instead of being inlined into each per-`MacDriver` receive future.
/// `profile_id` is only observed by the diagnostic lines, so it is consumed
/// here rather than returned.
#[inline(never)]
fn aps_route_metadata(
    aps_indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
) -> (u8, u16, u16) {
    let dst_ep = aps_indication.dst_endpoint;
    let cluster_id = aps_indication.cluster_id;
    let profile_id = aps_indication.profile_id;
    let src_addr = match aps_indication.src_address {
        ApsAddress::Short(a) => a.0,
        _ => 0,
    };

    rt_trace!(
        "[RT] aps dst_ep={} prof=0x{:04X} cluster=0x{:04X} src=0x{:04X} payload={}",
        dst_ep,
        profile_id,
        cluster_id,
        src_addr,
        aps_indication.payload.len()
    );
    log::info!(
        "[RX] APS dst_ep={} prof=0x{:04X} cluster=0x{:04X} src=0x{:04X} len={}",
        dst_ep,
        profile_id,
        cluster_id,
        src_addr,
        aps_indication.payload.len()
    );
    (dst_ep, cluster_id, src_addr)
}

fn is_device_announce_aps_frame(payload: &[u8]) -> bool {
    let Some((header, _)) = zigbee_aps::frames::ApsHeader::parse(payload) else {
        return false;
    };
    header.frame_control.frame_type == zigbee_aps::frames::ApsFrameType::Data as u8
        && header.dst_endpoint == Some(0)
        && header.cluster_id == Some(zigbee_zdo::DEVICE_ANNCE)
}

/// Validate the operational announcement, not the last relay's identity.
/// NWK authentication can be supplied by a router re-encrypting a broadcast.
fn authenticated_device_announcement(
    indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
    nwk_source: ShortAddress,
    nwk_authenticated: bool,
) -> Option<(IeeeAddress, ShortAddress, u8)> {
    if !nwk_authenticated
        || indication.cluster_id != zigbee_zdo::DEVICE_ANNCE
        || indication.profile_id != 0
        || indication.src_endpoint != 0
        || indication.dst_endpoint != 0
        || indication.payload.len() != 12
    {
        return None;
    }
    let payload = indication.payload;
    let short_address = ShortAddress(u16::from_le_bytes([payload[1], payload[2]]));
    let address: IeeeAddress = payload[3..11].try_into().ok()?;
    if short_address.0 >= 0xFFF8
        || short_address != nwk_source
        || address == [0; 8]
        || address == [0xFF; 8]
    {
        return None;
    }
    Some((address, short_address, payload[11]))
}

#[cfg(test)]
mod receive_stage_helper_tests {
    use super::*;
    use zigbee_nwk::nlde::{NldeDataIndication, NldeDataIndicationOwned, NwkIndication};

    const DST: ShortAddress = ShortAddress(0x1234);
    const SRC: ShortAddress = ShortAddress(0xABCD);
    const SRC_IEEE: IeeeAddress = [1, 2, 3, 4, 5, 6, 7, 8];

    fn borrowed(payload: &[u8]) -> NwkIndication<'_> {
        NwkIndication::Borrowed(NldeDataIndication {
            dst_addr: DST,
            src_addr: SRC,
            payload,
            lqi: 200,
            security_use: true,
            security_source: Some(SRC_IEEE),
            src_ieee: None,
        })
    }

    fn owned(payload: &[u8]) -> NwkIndication<'static> {
        NwkIndication::Owned(NldeDataIndicationOwned {
            dst_addr: DST,
            src_addr: SRC,
            payload: heapless::Vec::from_slice(payload).unwrap(),
            lqi: 200,
            security_use: true,
            security_source: Some(SRC_IEEE),
            src_ieee: None,
        })
    }

    /// The `Borrowed` (unsecured, MAC-buffer) and `Owned` (decrypted) arms must
    /// stage identical scratch bytes and identical metadata — the whole point
    /// of folding the two former inline arms into one helper.
    #[test]
    fn borrowed_and_owned_unpack_identically() {
        let data = [0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02];
        let mut buf_b = [0u8; 128];
        let mut buf_o = [0u8; 128];

        let rb = unpack_nwk_indication(&mut buf_b, Some(borrowed(&data))).unwrap();
        let ro = unpack_nwk_indication(&mut buf_o, Some(owned(&data))).unwrap();

        assert_eq!(rb, ro);
        assert_eq!(
            rb,
            (
                DST,
                SRC,
                true,
                zigbee_aps::apsde::IncomingNwkSecurity::new(true, Some(SRC_IEEE)),
                data.len()
            )
        );
        assert_eq!(&buf_b[..data.len()], &data[..]);
        assert_eq!(buf_b, buf_o);
    }

    /// The NWK header extended source (the end-to-end originator) is handed
    /// to APS separately from the auxiliary-header last hop, so Update-Device
    /// and other originator-checked commands relayed through a router are
    /// attributed to the right device.
    #[test]
    fn nwk_header_extended_source_becomes_the_aps_originator() {
        const ORIGINATOR: IeeeAddress = [9, 9, 9, 9, 9, 9, 9, 9];
        let data = [0x01];
        let mut buf = [0u8; 128];
        let mut indication = borrowed(&data);
        if let NwkIndication::Borrowed(ind) = &mut indication {
            ind.src_ieee = Some(ORIGINATOR);
        }

        let (_, _, _, security, _) = unpack_nwk_indication(&mut buf, Some(indication)).unwrap();

        assert_eq!(
            security,
            zigbee_aps::apsde::IncomingNwkSecurity::new(true, Some(SRC_IEEE))
                .with_originator(ORIGINATOR)
        );
    }

    /// A payload larger than the 128-byte NWK scratch is clamped to the buffer
    /// capacity, exactly as the former inline `min(len, buf.len())` did.
    #[test]
    fn payload_is_truncated_to_scratch_capacity() {
        let data = [0x5A; 200];
        let mut buf = [0u8; 128];

        let r = unpack_nwk_indication(&mut buf, Some(borrowed(&data))).unwrap();

        assert_eq!(r.4, 128);
        assert_eq!(buf, [0x5A; 128]);
    }

    /// A frame that yielded no NLDE-DATA payload (the former inline `None` arm)
    /// stays a drop and leaves the scratch untouched.
    #[test]
    fn none_indication_yields_none() {
        let mut buf = [0u8; 128];
        assert!(unpack_nwk_indication(&mut buf, None).is_none());
        assert_eq!(buf, [0u8; 128]);
    }
}

#[cfg(test)]
mod builder_cluster_tests {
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
        let expected = if cfg!(feature = "compact-single-endpoint") {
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

        let unsupported =
            device.with_cluster_mut(1, ClusterId::IDENTIFY, &mut clusters, |cluster| {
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
}

#[cfg(all(test, not(feature = "host-passthrough")))]
mod resume_tests {
    use core::future::Future;
    use core::task::{Context, Poll, Waker};

    use super::ZigbeeDevice;
    use crate::child_store::ChildTableStore;
    use crate::role::Router;
    use crate::security_store::{
        PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore,
        ReplayCounterTombstone, SecurityStateStore, SecurityStoreError,
    };
    use zigbee_mac::mock::MockMac;
    use zigbee_mac::{EdValue, MacDriver, PibAttribute, PibValue};
    use zigbee_nwk::DeviceType;
    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    use zigbee_types::ChannelMask;
    use zigbee_types::ShortAddress;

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

    fn coordinator_mac(ieee_address: [u8; 8]) -> MockMac {
        let mut mac = MockMac::new(ieee_address);
        mac.add_energy(EdValue {
            channel: 11,
            energy: 90,
        });
        mac.add_energy(EdValue {
            channel: 15,
            energy: 20,
        });
        mac
    }

    struct FailingReplayStore {
        inner: RamSecurityStateStore,
        fail_replay: bool,
        fail_tombstone: bool,
        fail_network_key: Option<[u8; 16]>,
        fail_staged_network_key: Option<[u8; 16]>,
        persist_then_fail_network_key: Option<[u8; 16]>,
        fail_pending_pan_id: Option<u16>,
        persist_then_fail_pending_pan_id: Option<u16>,
        fail_factory_new: bool,
        store_calls: usize,
        replay_calls: usize,
    }

    impl FailingReplayStore {
        const fn new() -> Self {
            Self {
                inner: RamSecurityStateStore::new(),
                fail_replay: false,
                fail_tombstone: false,
                fail_network_key: None,
                fail_staged_network_key: None,
                persist_then_fail_network_key: None,
                fail_pending_pan_id: None,
                persist_then_fail_pending_pan_id: None,
                fail_factory_new: false,
                store_calls: 0,
                replay_calls: 0,
            }
        }
    }

    impl SecurityStateStore for FailingReplayStore {
        fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
            self.inner.load()
        }

        fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
            self.store_calls = self.store_calls.saturating_add(1);
            if self
                .fail_network_key
                .is_some_and(|network_key| state.network_key == network_key)
                || self.fail_staged_network_key.is_some_and(|network_key| {
                    state.staged_network_key_present && state.staged_network_key == network_key
                })
                || self
                    .fail_pending_pan_id
                    .is_some_and(|pan_id| state.pending_pan_id == Some(pan_id))
                || (self.fail_factory_new && !state.commissioned)
            {
                return Err(SecurityStoreError::Hardware);
            }
            self.inner.store(state)?;
            if self.persist_then_fail_network_key == Some(state.network_key) {
                self.persist_then_fail_network_key = None;
                return Err(SecurityStoreError::Hardware);
            }
            if self
                .persist_then_fail_pending_pan_id
                .is_some_and(|pan_id| state.pending_pan_id == Some(pan_id))
            {
                self.persist_then_fail_pending_pan_id = None;
                return Err(SecurityStoreError::Hardware);
            }
            Ok(())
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
            self.replay_calls = self.replay_calls.saturating_add(1);
            if self.fail_replay {
                Err(SecurityStoreError::Hardware)
            } else {
                self.inner.commit_replay_counter(replay)
            }
        }

        fn tombstone_replay_counters(
            &mut self,
            tombstone: ReplayCounterTombstone,
        ) -> Result<(), SecurityStoreError> {
            if self.fail_tombstone {
                self.fail_tombstone = false;
                Err(SecurityStoreError::Hardware)
            } else {
                self.inner.tombstone_replay_counters(tombstone)
            }
        }
    }

    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    #[test]
    fn trust_center_key_replacement_retries_an_exact_shared_key_tombstone() {
        const PARTNER: [u8; 8] = [0x31; 8];
        const APPLICATION_PARTNER: [u8; 8] = [0x32; 8];
        const OLD_KEY: [u8; 16] = zigbee_aps::security::DEFAULT_TC_LINK_KEY;
        const NEW_KEY: [u8; 16] = [0x83; 16];

        let mut device = ZigbeeDevice::builder(MockMac::new([
            0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46,
        ]))
        .build_coordinator();
        for (partner_address, key_type, key) in [
            (
                PARTNER,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                OLD_KEY,
            ),
            (
                APPLICATION_PARTNER,
                zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                OLD_KEY,
            ),
        ] {
            device
                .aps_mut()
                .security_mut()
                .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                    partner_address,
                    key,
                    key_type,
                    outgoing_frame_counter: 0,
                    outgoing_frame_counter_limit: 0,
                    incoming_frame_counter: 0,
                    incoming_frame_counter_valid: false,
                })
                .unwrap();
        }

        let retired =
            PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
                zigbee_aps::security::ApsKeyOrigin::KeyPair {
                    partner: PARTNER,
                    key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                },
                PARTNER,
                &OLD_KEY,
                9,
            ));
        let retained_pair =
            PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
                zigbee_aps::security::ApsKeyOrigin::KeyPair {
                    partner: APPLICATION_PARTNER,
                    key_type: zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                },
                APPLICATION_PARTNER,
                &OLD_KEY,
                11,
            ));
        let retained_global =
            PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter::from_verified(
                zigbee_aps::security::ApsKeyOrigin::PreconfiguredGlobal,
                PARTNER,
                &OLD_KEY,
                13,
            ));
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        for replay in [retired, retained_pair, retained_global] {
            store.commit_replay_counter(replay).unwrap();
        }
        device
            .aps_mut()
            .security_mut()
            .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address: PARTNER,
                key: NEW_KEY,
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();

        store.fail_tombstone = true;
        assert_eq!(
            device.tombstone_retired_trust_center_link_key_replay_counters(&mut store),
            Err(SecurityStoreError::Hardware)
        );
        let mut retained = heapless::Vec::<PersistentReplayCounter, 4>::new();
        store
            .visit_replay_counters(&mut |replay| retained.push(replay).unwrap())
            .unwrap();
        assert!(retained.contains(&retired));
        assert!(retained.contains(&retained_pair));
        assert!(retained.contains(&retained_global));

        assert_eq!(
            device
                .tombstone_retired_trust_center_link_key_replay_counters(&mut store)
                .unwrap(),
            1
        );
        retained.clear();
        store
            .visit_replay_counters(&mut |replay| retained.push(replay).unwrap())
            .unwrap();
        assert!(!retained.contains(&retired));
        assert!(retained.contains(&retained_pair));
        assert!(retained.contains(&retained_global));
    }

    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    #[test]
    fn fresh_coordinator_formation_is_committed_with_reserved_security() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        let mut device = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
            .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
            .build_coordinator();
        let mut store = RamSecurityStateStore::new();

        assert_eq!(
            block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
            ShortAddress::COORDINATOR.0
        );
        assert!(device.is_joined());
        assert_eq!(device.device_type(), DeviceType::Coordinator);
        assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);
        assert_eq!(
            device.channel(),
            15,
            "formation selects the quietest channel"
        );

        let active_key = device
            .bdb()
            .zdo()
            .nwk()
            .security()
            .active_key()
            .expect("formation installs a network key");
        let active_key_bytes = active_key.key;
        let active_key_sequence = active_key.seq_number;
        let nib = device.bdb().zdo().nwk().nib();
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.commissioned);
        assert!(persisted.is_coordinator_network());
        assert_eq!(persisted.pan_id, nib.pan_id.0);
        assert_eq!(persisted.channel, nib.logical_channel);
        assert_eq!(persisted.extended_pan_id, nib.extended_pan_id);
        assert_eq!(persisted.network_key, active_key_bytes);
        assert_eq!(persisted.key_sequence, active_key_sequence);
        assert_eq!(
            persisted.global_counter_limit,
            nib.outgoing_frame_counter_limit
        );
        assert!(
            nib.outgoing_frame_counter < nib.outgoing_frame_counter_limit,
            "formation must install the durable reservation before success"
        );
        assert!(!persisted.tclk_present);
        assert!(!persisted.legacy_default_tclk);
        assert_eq!(persisted.validate(), Ok(()));

        assert_eq!(
            block_on(device.mac_mut().mlme_get(PibAttribute::MacShortAddress)).unwrap(),
            PibValue::ShortAddress(ShortAddress::COORDINATOR)
        );
        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacAssociatedPanCoord)
            )
            .unwrap(),
            PibValue::Bool(false)
        );
    }

    /// A PAN coordinator never rejoins: a rejoin armed in memory (nothing
    /// arms one on a coordinator; its journal record cannot carry one) is
    /// dropped by the next tick, and a queued Rejoin action is refused. The
    /// coordinator stays on its network; the rejoin sequence is not part of
    /// its tick.
    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    #[test]
    fn coordinator_tick_drops_a_pending_rejoin_and_refuses_rejoin_actions() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        let mut device = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
            .channels(ChannelMask(1u32 << 15))
            .build_coordinator();
        let mut store = RamSecurityStateStore::new();
        assert_eq!(
            block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
            ShortAddress::COORDINATOR.0
        );
        let mut rejoin_record = store.load().unwrap().unwrap();
        rejoin_record.rejoin_pending = true;
        assert_eq!(
            rejoin_record.validate(),
            Err(SecurityStoreError::Corrupt),
            "a coordinator record never carries a pending rejoin"
        );

        device.secure_rejoin_retry_at = Some(crate::SecureRejoinRetry::Due);
        let result =
            block_on(device.tick_with_coordinator_security_store(0, &mut [], &mut store)).unwrap();
        assert!(!matches!(
            result,
            crate::event_loop::TickResult::Event(
                crate::event_loop::StackEvent::Joined { .. }
                    | crate::event_loop::StackEvent::CommissioningComplete { .. }
            )
        ));
        assert!(!device.secure_rejoin_pending());
        assert!(device.is_joined());
        assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);

        device.user_action(crate::UserAction::Rejoin);
        let result =
            block_on(device.tick_with_coordinator_security_store(0, &mut [], &mut store)).unwrap();
        assert!(matches!(result, crate::event_loop::TickResult::Idle));
        assert!(!device.secure_rejoin_pending());
        assert!(device.is_joined());
        assert_eq!(device.short_address(), ShortAddress::COORDINATOR.0);
        assert!(!store.load().unwrap().unwrap().rejoin_pending);
    }

    #[test]
    fn persisted_coordinator_restart_preserves_pan_key_and_counter_floors() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const PAN_ID: u16 = 0x2A2A;
        const CHANNEL: u8 = 20;
        const NETWORK_KEY: [u8; 16] = [0xA5; 16];
        const GLOBAL_FLOOR: u32 = 0x800;
        const TCLK_FLOOR: u32 = 0x600;
        const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [0xCC; 8];
        state.pan_id = PAN_ID;
        state.short_address = ShortAddress::COORDINATOR.0;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = CHANNEL;
        state.depth = 0;
        state.parent_address = 0xFFFF;
        state.update_id = 9;
        state.update_id_valid = true;
        state.network_key = NETWORK_KEY;
        state.key_sequence = 7;
        state.global_counter_limit = GLOBAL_FLOOR;
        state.tclk_counter_limit = TCLK_FLOOR;
        assert_eq!(state.validate(), Ok(()));

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut mac = MockMac::new(IEEE_ADDRESS);
        block_on(mac.mlme_set(
            PibAttribute::MacCoordShortAddress,
            PibValue::ShortAddress(ShortAddress(0x1234)),
        ))
        .unwrap();
        block_on(mac.mlme_set(PibAttribute::MacAssociatedPanCoord, PibValue::Bool(true))).unwrap();
        block_on(mac.mlme_set(PibAttribute::MacAssociationPermit, PibValue::Bool(true))).unwrap();
        let mut device = ZigbeeDevice::builder(mac).build_coordinator();

        assert_eq!(
            block_on(device.start_or_resume_coordinator_with_security_store(&mut store)).unwrap(),
            ShortAddress::COORDINATOR.0
        );
        assert!(device.is_joined());
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(device.pan_id(), PAN_ID);
        assert_eq!(device.channel(), CHANNEL);
        let nib = device.bdb().zdo().nwk().nib();
        assert_eq!(nib.extended_pan_id, state.extended_pan_id);
        assert_eq!(nib.nwk_update_id(), Some(9));
        assert_eq!(nib.parent_address, ShortAddress(0xFFFF));
        assert_eq!(nib.outgoing_frame_counter, GLOBAL_FLOOR);
        assert_eq!(nib.outgoing_frame_counter_limit, GLOBAL_FLOOR + RESERVATION);
        assert_eq!(
            device
                .bdb()
                .zdo()
                .nwk()
                .security()
                .active_key()
                .map(|entry| (entry.key, entry.seq_number)),
            Some((NETWORK_KEY, 7))
        );

        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.pan_id, PAN_ID);
        assert_eq!(persisted.channel, CHANNEL);
        assert_eq!(persisted.network_key, NETWORK_KEY);
        assert_eq!(persisted.key_sequence, 7);
        assert_eq!(persisted.global_counter_limit, GLOBAL_FLOOR + RESERVATION);
        assert_eq!(
            persisted.tclk_counter_limit, TCLK_FLOOR,
            "a coordinator has no self-TCLK range to consume on reboot"
        );

        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacCoordShortAddress)
            )
            .unwrap(),
            PibValue::ShortAddress(ShortAddress(0xFFFF))
        );
        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacAssociatedPanCoord)
            )
            .unwrap(),
            PibValue::Bool(false)
        );
        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacAssociationPermit)
            )
            .unwrap(),
            PibValue::Bool(false)
        );
        assert_eq!(
            block_on(device.mac_mut().mlme_get(PibAttribute::MacRxOnWhenIdle)).unwrap(),
            PibValue::Bool(true)
        );
        assert_eq!(
            device.bdb().zdo().aps().aib().aps_trust_center_address,
            IEEE_ADDRESS
        );
        assert!(device.bdb().zdo().aps().aib().aps_designated_coordinator);
    }

    #[cfg(any(not(feature = "end-device"), feature = "router"))]
    #[test]
    fn distributed_router_formation_and_restart_preserve_the_security_model() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x44, 0x49, 0x53, 0x54, 0x52, 0x30, 0x31];
        let mut first = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
            .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
            .build_router();
        first
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .set_distributed_security_link_key(
                zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
            );
        let mut store = RamSecurityStateStore::new();

        assert_eq!(
            block_on(first.start_or_resume_distributed_network_with_security_store(&mut store))
                .unwrap(),
            ShortAddress::COORDINATOR.0
        );
        let first_key = first.bdb().zdo().nwk().security().active_key().unwrap().key;
        let first_pan = first.bdb().zdo().nwk().nib().pan_id;
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.is_distributed_network_owner());
        assert_eq!(persisted.trust_center_address, [0xFF; 8]);
        assert_eq!(
            persisted.node_join_link_key_type,
            zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey
        );

        let old_floor = persisted.global_counter_limit;
        let mut restarted = ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS))
            .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
            .build_router();
        restarted
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .set_distributed_security_link_key(
                zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
            );
        assert_eq!(
            block_on(restarted.start_or_resume_distributed_network_with_security_store(&mut store))
                .unwrap(),
            ShortAddress::COORDINATOR.0
        );
        assert_eq!(restarted.bdb().zdo().nwk().nib().pan_id, first_pan);
        assert_eq!(
            restarted
                .bdb()
                .zdo()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .key,
            first_key
        );
        assert_eq!(
            restarted.bdb().zdo().aps().aib().aps_trust_center_address,
            [0xFF; 8]
        );
        assert_eq!(
            restarted.bdb().attributes().node_join_link_key_type,
            zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey
        );
        assert_eq!(
            restarted.bdb().zdo().nwk().nib().outgoing_frame_counter,
            old_floor
        );
    }

    #[test]
    fn typed_startup_paths_reject_the_wrong_network_kind_without_counter_mutation() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const GLOBAL_FLOOR: u32 = 0x800;
        const TCLK_FLOOR: u32 = 0x600;

        let mut coordinator_state = PersistentSecurityState::empty();
        coordinator_state.commissioned = true;
        coordinator_state.extended_pan_id = [0xCC; 8];
        coordinator_state.pan_id = 0x2A2A;
        coordinator_state.short_address = ShortAddress::COORDINATOR.0;
        coordinator_state.ieee_address = IEEE_ADDRESS;
        coordinator_state.channel = 20;
        coordinator_state.depth = 0;
        coordinator_state.parent_address = 0xFFFF;
        coordinator_state.update_id_valid = true;
        coordinator_state.network_key = [0xA5; 16];
        coordinator_state.global_counter_limit = GLOBAL_FLOOR;
        coordinator_state.tclk_counter_limit = TCLK_FLOOR;
        coordinator_state.validate().unwrap();

        let mut coordinator_store = RamSecurityStateStore::new();
        coordinator_store.store(&coordinator_state).unwrap();
        let mut router = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_router();
        assert_eq!(
            block_on(router.start_or_resume_steering_with_security_store(&mut coordinator_store)),
            Err(crate::event_loop::StartError::PersistenceFailed(
                crate::security_store::SecurityStoreError::Corrupt
            ))
        );
        assert_eq!(
            coordinator_store.load().unwrap().unwrap(),
            coordinator_state,
            "steering startup must reject a coordinator record before reserving counters"
        );

        let mut router_state = coordinator_state;
        router_state.short_address = 0x3344;
        router_state.depth = 1;
        router_state.parent_address = ShortAddress::COORDINATOR.0;
        router_state.tclk_present = true;
        router_state.trust_center_address = [0x11; 8];
        router_state.trust_center_link_key = [0x22; 16];
        router_state.validate().unwrap();
        let mut router_store = RamSecurityStateStore::new();
        router_store.store(&router_state).unwrap();
        let mut coordinator =
            ZigbeeDevice::builder(coordinator_mac(IEEE_ADDRESS)).build_coordinator();
        assert_eq!(
            block_on(
                coordinator.start_or_resume_coordinator_with_security_store(&mut router_store)
            ),
            Err(crate::event_loop::StartError::PersistenceFailed(
                crate::security_store::SecurityStoreError::Corrupt
            ))
        );
        assert_eq!(
            router_store.load().unwrap().unwrap(),
            router_state,
            "coordinator startup must reject a router record before reserving counters"
        );

        let mut wrong_device_store = RamSecurityStateStore::new();
        let mut ordinary_router = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_router();
        assert_eq!(
            block_on(
                ordinary_router
                    .start_or_resume_coordinator_with_security_store(&mut wrong_device_store)
            ),
            Err(crate::event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted
            ))
        );
        assert!(wrong_device_store.load().unwrap().is_none());
    }

    #[test]
    fn legacy_startup_still_dispatches_to_coordinator_resume() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [0xAB; 8];
        state.pan_id = 0x4321;
        state.short_address = ShortAddress::COORDINATOR.0;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 0;
        state.parent_address = 0xFFFF;
        state.update_id_valid = true;
        state.network_key = [0x5A; 16];
        state.global_counter_limit = 0x400;
        state.validate().unwrap();

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build_coordinator();
        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
            ShortAddress::COORDINATOR.0
        );
        assert_eq!(device.pan_id(), state.pan_id);
        assert!(device.is_joined());
    }

    #[test]
    fn a_sensor_role_never_acts_as_a_parent() {
        // The parent operational surface (announce_parent, save/restore child
        // table, permit_joining, service_parent_commands) is now bounded on the
        // typed `ParentRole`, so a leaf `EndDevice` cannot even *name* it — the
        // calls that previously had to be proven inert at runtime no longer
        // compile on a sensor. The `compile_fail` doctest on `ZigbeeDevice`
        // covers that; here we confirm the sensor still builds and its joined
        // tick emits no parent traffic.
        let mut sensor = ZigbeeDevice::builder(MockMac::new([9; 8]))
            .device_type(DeviceType::EndDevice)
            .build();

        // A populated store is irrelevant to a sensor: it owns no child table
        // API to load it through, and its tick performs no parent maintenance.
        let mut store = crate::child_store::RamChildTableStore::new();
        let mut table = crate::child_store::PersistentChildTable::new([0x0Au8; 8]);
        table
            .push(crate::child_store::PersistentChild {
                ieee_address: [1; 8],
                short_address: 0x1234,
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
        store.store(&table).unwrap();
        assert!(store.load().unwrap().is_some());

        // The sensor is not a parent: the Parent Announce and child-table
        // persistence helpers are bounded on `ParentRole`, so it cannot even
        // name them, and its tick transmits nothing.
        block_on(sensor.tick(1, &mut []));
        assert!(sensor.mac().tx_history().is_empty());
    }

    #[test]
    fn resume_restores_parent_address_into_mac_pib() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const PARENT_ADDRESS: ShortAddress = ShortAddress(0x3344);
        let mac = MockMac::new(IEEE_ADDRESS);
        let mut device = ZigbeeDevice::builder(mac)
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [1; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 1;
        state.parent_address = PARENT_ADDRESS.0;
        state.network_key = [2; 16];
        state.global_counter_limit = 0x400;
        state.tclk_present = true;
        state.trust_center_address = [3; 8];
        state.trust_center_link_key = [4; 16];
        state.tclk_counter_limit = 0x400;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
            state.short_address
        );
        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacCoordShortAddress)
            )
            .unwrap(),
            PibValue::ShortAddress(PARENT_ADDRESS)
        );
        assert_eq!(
            block_on(
                device
                    .mac_mut()
                    .mlme_get(PibAttribute::MacAssociatedPanCoord)
            )
            .unwrap(),
            PibValue::Bool(true)
        );
        assert!(device.is_joined());
        assert!(device.bdb.is_on_network());
        device.bdb.zdo_mut().nwk_mut().set_joined(false);
        assert!(
            !device.is_joined(),
            "runtime join state must reflect operational NWK connectivity"
        );
        assert!(
            device.bdb.is_on_network(),
            "losing the parent must not erase commissioned credentials"
        );

        let mut pending_state = state;
        pending_state.rejoin_pending = true;
        let mut pending_store = RamSecurityStateStore::new();
        pending_store.store(&pending_state).unwrap();
        let mut pending_device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(
            pending_device
                .restore_security_state(&mut pending_store)
                .unwrap()
        );
        assert!(pending_device.secure_rejoin_pending());
        assert!(!pending_device.is_joined());
        block_on(pending_device.leave()).unwrap();
        assert!(!pending_device.secure_rejoin_pending());
        assert!(!pending_device.bdb.is_on_network());

        let mut reboot_store = RamSecurityStateStore::new();
        reboot_store.store(&pending_state).unwrap();
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(matches!(
            block_on(rebooted.start_or_resume_with_security_store(&mut reboot_store)),
            Err(crate::event_loop::StartError::CommissioningFailed(_))
        ));
        assert!(
            !rebooted.is_joined(),
            "persisted rejoin-pending state must not silently resume"
        );
        assert!(reboot_store.load().unwrap().unwrap().rejoin_pending);
    }

    /// An ESP32-C6/H2 upgraded from the legacy `LogStructuredNv` persistence
    /// keeps its network: the migrated record is commissioned but has no
    /// persisted unique Trust Center link key. The recoverable post-reboot
    /// path therefore uses the default global key, drawn from the NWK counter
    /// space, without fabricating a Trust Center identity.
    #[test]
    fn legacy_default_tclk_state_resumes_on_the_previous_network() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const FLOOR: u32 = 0x2400;
        const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.legacy_default_tclk = true;
        state.extended_pan_id = [0xAA; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 2;
        state.parent_address = 0x0001;
        state.update_id = 7;
        state.update_id_valid = true;
        state.network_key = [0xCC; 16];
        state.key_sequence = 3;
        state.global_counter_limit = FLOOR;
        state.tclk_counter_limit = FLOOR;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
            state.short_address,
            "a migrated installation must resume, not re-commission"
        );
        assert!(device.is_joined());
        assert_eq!(device.pan_id(), 0x1234);
        assert_eq!(device.channel(), 15);
        assert_eq!(
            device
                .bdb
                .zdo()
                .nwk()
                .security()
                .active_key()
                .map(|key| (key.key, key.seq_number)),
            Some(([0xCC; 16], 3)),
            "the previous network key must survive the format switch"
        );

        // Fresh ranges are reserved from both persisted floors, and committed,
        // before any secured frame can be sent.
        let reserved = store.load().unwrap().unwrap();
        assert!(reserved.commissioned);
        assert!(reserved.legacy_default_tclk);
        assert!(!reserved.tclk_present);
        assert_eq!(reserved.global_counter_limit, FLOOR + RESERVATION);
        assert_eq!(reserved.tclk_counter_limit, FLOOR + RESERVATION);
        let nib = device.bdb.zdo().nwk().nib();
        assert_eq!(
            nib.nwk_update_id(),
            Some(7),
            "a record that marks its update state valid restores it as \
             authoritative"
        );
        assert!(
            (FLOOR..nib.outgoing_frame_counter_limit).contains(&nib.outgoing_frame_counter),
            "the live counter resumes inside the fresh reservation (the resume \
             Device_annce consumes from it) and never below the persisted floor"
        );
        assert_eq!(nib.outgoing_frame_counter_limit, FLOOR + RESERVATION);

        // No Trust Center identity or key is fabricated: APS link-key traffic
        // falls back to the default global key over the NWK counter space.
        assert_eq!(device.bdb.zdo().aps().security().key_count(), 0);
        assert_eq!(
            device.bdb.zdo().aps().aib().aps_trust_center_address,
            [0; 8]
        );

        // A missing unique TCLK is a supported state, not corruption, and the
        // NWK reservation still extends at the low-water mark.
        assert!(!device.refresh_security_state(&mut store).unwrap());
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .outgoing_frame_counter = FLOOR + RESERVATION - 1;
        assert!(device.refresh_security_state(&mut store).unwrap());
        let extended = store.load().unwrap().unwrap();
        assert_eq!(extended.global_counter_limit, FLOOR + 2 * RESERVATION);
        assert_eq!(
            extended.tclk_counter_limit,
            FLOOR + RESERVATION,
            "there is no unique-TCLK counter in flight to extend"
        );
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            FLOOR + 2 * RESERVATION
        );

        // Rebooting on the committed record stays on the same network.
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert_eq!(
            block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap(),
            state.short_address
        );
        assert_eq!(rebooted.pan_id(), 0x1234);
    }

    /// A record migrated from a persistence format that never stored
    /// `NwkUpdateId` restores as *unknown*, and stays unknown across further
    /// persistence — the reboot must not be able to promote the placeholder
    /// into an authoritative `0`, which would make every beacon advertising
    /// `0x81..=0xFF` look stale and strand the device off its own network.
    /// R22 §2.4.3.3.9: a channel change accepted from `Mgmt_NWK_Update_req`
    /// is durable as soon as it is accepted (a reboot inside the delivery
    /// interval resumes on the new channel) and stays durable after the
    /// switch; an unjoined NIB (scan, rejoin) is never persisted.
    #[test]
    fn an_accepted_channel_change_is_persisted_ahead_of_the_switch() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x47];
        const FLOOR: u32 = 0x2400;

        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.legacy_default_tclk = true;
        state.extended_pan_id = [0xAA; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 2;
        state.parent_address = 0x0001;
        state.update_id = 4;
        state.update_id_valid = true;
        state.network_key = [0xCC; 16];
        state.key_sequence = 3;
        state.global_counter_limit = FLOOR;
        state.tclk_counter_limit = FLOOR;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(device.restore_security_state(&mut store).unwrap());
        device.bdb.zdo_mut().nwk_mut().set_joined(true);
        assert!(!device.refresh_security_state(&mut store).unwrap());

        // Accepted (the ZDO handler arms the switch and adopts the ID).
        {
            let nwk = device.bdb.zdo_mut().nwk_mut();
            nwk.arm_channel_change(20);
            nwk.nib_mut().set_nwk_update_id(5);
        }
        assert!(device.refresh_security_state(&mut store).unwrap());
        let persisted = store.load().unwrap().unwrap();
        assert_eq!((persisted.channel, persisted.update_id), (20, 5));
        assert_eq!(device.bdb.zdo().nwk().nib().logical_channel, 15);

        // What a reboot before the switch would resume from.
        let before_switch = store.load().unwrap().unwrap();

        // The switch itself, after nwkNetworkBroadcastDeliveryTime.
        let nwk = device.bdb.zdo_mut().nwk_mut();
        nwk.mac_mut()
            .set_time_micros(zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US);
        block_on(nwk.process_pending_end_device_lifecycle());
        assert_eq!(nwk.nib().logical_channel, 20);
        assert!(!device.refresh_security_state(&mut store).unwrap());
        assert_eq!(store.load().unwrap().unwrap().channel, 20);

        // An unjoined NIB (a rejoin scan moving the channel) is not adopted.
        let nwk = device.bdb.zdo_mut().nwk_mut();
        nwk.set_joined(false);
        nwk.nib_mut().logical_channel = 25;
        assert!(!device.refresh_security_state(&mut store).unwrap());
        assert_eq!(store.load().unwrap().unwrap().channel, 20);

        // A reboot inside the delivery interval resumes on the new channel.
        let mut early = RamSecurityStateStore::new();
        early.store(&before_switch).unwrap();
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(rebooted.restore_security_state(&mut early).unwrap());
        assert_eq!(rebooted.bdb.zdo().nwk().nib().logical_channel, 20);
    }

    #[test]
    fn an_unknown_persisted_update_id_restores_and_persists_as_unknown() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const FLOOR: u32 = 0x2400;
        const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.legacy_default_tclk = true;
        state.extended_pan_id = [0xAA; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 2;
        state.parent_address = 0x0001;
        // The migrated record carries no update state at all.
        state.update_id = 0;
        state.update_id_valid = false;
        state.network_key = [0xCC; 16];
        state.key_sequence = 3;
        state.global_counter_limit = FLOOR;
        state.tclk_counter_limit = FLOOR;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(device.restore_security_state(&mut store).unwrap());

        let nib = device.bdb.zdo().nwk().nib();
        assert_eq!(
            nib.nwk_update_id(),
            None,
            "an unknown persisted update state must never restore as a known 0"
        );
        assert!(!nib.update_id_valid);
        assert_eq!(
            nib.pan_id.0, 0x1234,
            "the rest of the record still restored"
        );

        // Rejoin parent selection therefore rejects nothing as stale.
        assert_eq!(
            device
                .bdb
                .zdo()
                .nwk()
                .rejoin_parent_criteria()
                .nwk_update_id,
            None
        );

        // Further persistence keeps it unknown rather than writing a known 0.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .outgoing_frame_counter = FLOOR + RESERVATION - 1;
        assert!(device.refresh_security_state(&mut store).unwrap());
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.update_id, 0);
        assert!(!persisted.update_id_valid);

        // A reboot on that record is still unknown, not a known 0.
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        assert_eq!(rebooted.bdb.zdo().nwk().nib().nwk_update_id(), None);

        // Once the network's update state is genuinely learned — a rejoin or
        // an accepted `Mgmt_NWK_Update` — it is adopted durably.
        rebooted
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_nwk_update_id(0x90);
        assert!(rebooted.refresh_security_state(&mut store).unwrap());
        let learned = store.load().unwrap().unwrap();
        assert_eq!(learned.update_id, 0x90);
        assert!(learned.update_id_valid);
    }

    #[test]
    fn staged_network_key_rotation_survives_reboot_and_switch() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const FLOOR: u32 = 0x2400;
        const NEXT_KEY: [u8; 16] = [0xDD; 16];

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.legacy_default_tclk = true;
        state.extended_pan_id = [0xAA; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.network_key = [0xCC; 16];
        state.key_sequence = 3;
        state.global_counter_limit = FLOOR;
        state.tclk_counter_limit = FLOOR;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        assert!(device.restore_security_state(&mut store).unwrap());

        {
            let nwk = device.bdb.zdo_mut().nwk_mut();
            assert!(nwk.security_mut().stage_network_key(NEXT_KEY, 4));
        }
        assert!(device.refresh_security_state(&mut store).unwrap());
        let staged = store.load().unwrap().unwrap();
        assert_eq!(staged.network_key, [0xCC; 16]);
        assert_eq!(staged.key_sequence, 3);
        assert!(staged.staged_network_key_present);
        assert_eq!(staged.staged_network_key, NEXT_KEY);
        assert_eq!(staged.staged_key_sequence, 4);

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        assert_eq!(
            rebooted
                .bdb
                .zdo()
                .nwk()
                .security()
                .staged_key()
                .unwrap()
                .key,
            NEXT_KEY
        );
        {
            let nwk = rebooted.bdb.zdo_mut().nwk_mut();
            assert!(nwk.security_mut().activate_network_key(4));
            nwk.nib_mut().active_key_seq_number = 4;
        }
        assert!(rebooted.refresh_security_state(&mut store).unwrap());
        let switched = store.load().unwrap().unwrap();
        assert_eq!(switched.network_key, NEXT_KEY);
        assert_eq!(switched.key_sequence, 4);
        assert!(switched.staged_network_key_present);
        assert_eq!(switched.staged_network_key, [0xCC; 16]);
        assert_eq!(switched.staged_key_sequence, 3);
        assert!(switched.secondary_network_key_is_previous);

        let mut switched_reboot = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        assert!(switched_reboot.restore_security_state(&mut store).unwrap());
        let security = switched_reboot.bdb.zdo().nwk().security();
        assert_eq!(security.active_key().unwrap().key, NEXT_KEY);
        assert_eq!(security.secondary_key().unwrap().key, [0xCC; 16]);
        assert!(security.staged_key().is_none());
    }

    /// If the Trust Center later transports a unique link key to a migrated
    /// node, the APS layer installs it with an outgoing counter of zero and no
    /// reservation. That must become durable before it is used, and the
    /// transitional marker must go away with it.
    #[test]
    fn a_runtime_trust_center_key_is_adopted_into_the_durable_store() {
        const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
        const TC_ADDRESS: [u8; 8] = [0x11; 8];
        const FLOOR: u32 = 0x2400;
        const RESERVATION: u32 = zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.legacy_default_tclk = true;
        state.extended_pan_id = [0xAA; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.network_key = [0xCC; 16];
        state.global_counter_limit = FLOOR;
        state.tclk_counter_limit = FLOOR;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        assert!(device.restore_security_state(&mut store).unwrap());

        // What `Apsde::handle_transport_key` stages for durable adoption.
        device
            .bdb
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address: TC_ADDRESS,
                key: [0xDD; 16],
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0,
                incoming_frame_counter: 7,
                incoming_frame_counter_valid: true,
            })
            .unwrap();

        assert!(device.refresh_security_state(&mut store).unwrap());
        let adopted = store.load().unwrap().unwrap();
        assert!(adopted.commissioned);
        assert!(adopted.tclk_present);
        assert!(
            !adopted.legacy_default_tclk,
            "the transitional marker retires once a real key exists"
        );
        assert_eq!(adopted.trust_center_address, TC_ADDRESS);
        assert_eq!(adopted.trust_center_link_key, [0xDD; 16]);
        assert_eq!(adopted.tclk_incoming_counter, 7);
        assert!(adopted.tclk_incoming_counter_valid);
        // Continues above the migrated floor, never from the live zero.
        assert_eq!(
            adopted.tclk_counter_limit,
            FLOOR + RESERVATION + RESERVATION
        );

        let entry = device
            .bdb
            .zdo()
            .aps()
            .security()
            .find_key(
                &TC_ADDRESS,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .expect("adopted key stays installed");
        assert_eq!(entry.outgoing_frame_counter, FLOOR + RESERVATION);
        assert_eq!(
            entry.outgoing_frame_counter_limit,
            adopted.tclk_counter_limit
        );

        // Steady state afterwards: nothing left to persist, and the record now
        // validates as an ordinary commissioned network.
        assert!(!device.refresh_security_state(&mut store).unwrap());
        assert_eq!(adopted.validate(), Ok(()));

        device
            .bdb
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address: TC_ADDRESS,
                key: [0xEE; 16],
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        assert!(device.refresh_security_state(&mut store).unwrap());
        let replaced = store.load().unwrap().unwrap();
        assert_eq!(replaced.trust_center_link_key, [0xEE; 16]);
        assert_eq!(
            replaced.tclk_counter_limit,
            adopted.tclk_counter_limit + RESERVATION
        );
        let live = device
            .bdb
            .zdo()
            .aps()
            .security()
            .find_key(
                &TC_ADDRESS,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap();
        assert_eq!(live.outgoing_frame_counter, adopted.tclk_counter_limit);
        assert_eq!(
            live.outgoing_frame_counter_limit,
            replaced.tclk_counter_limit
        );
    }

    #[test]
    fn factory_reset_clears_credentials_and_preserves_counter_bounds() {
        let mut device = ZigbeeDevice::builder(MockMac::new([0x99; 8]))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [0x11; 8];
        state.pan_id = 0x1234;
        state.short_address = 0x5678;
        state.ieee_address = [0x99; 8];
        state.network_key = [0xA5; 16];
        state.staged_network_key_present = true;
        state.staged_network_key = [0xC3; 16];
        state.tclk_present = true;
        state.trust_center_address = [0x22; 8];
        state.trust_center_link_key = [0x5A; 16];
        state.rejoin_pending = true;
        state.global_counter_limit = 0x2A400;
        state.tclk_counter_limit = 0x4804;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        device.factory_reset_security_state(&mut store).unwrap();

        let mut expected = PersistentSecurityState::empty();
        expected.global_counter_limit = state.global_counter_limit;
        expected.tclk_counter_limit = state.tclk_counter_limit;
        assert_eq!(store.load().unwrap(), Some(expected));
    }

    #[test]
    fn identity_change_clears_credentials_and_preserves_counter_bounds() {
        const CURRENT_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x99];
        const OLD_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];

        let mut device = ZigbeeDevice::builder(MockMac::new(CURRENT_IEEE))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.ieee_address = OLD_IEEE;
        state.network_key = [0xA5; 16];
        state.trust_center_link_key = [0x5A; 16];
        state.global_counter_limit = 0x2400;
        state.tclk_counter_limit = 0x1800;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        assert!(
            device
                .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
                .unwrap()
        );
        let reset = store.load().unwrap().unwrap();
        assert!(!reset.commissioned);
        assert_eq!(reset.ieee_address, [0; 8]);
        assert_eq!(reset.network_key, [0; 16]);
        assert_eq!(reset.trust_center_link_key, [0; 16]);
        assert_eq!(reset.global_counter_limit, 0x2400);
        assert_eq!(reset.tclk_counter_limit, 0x1800);
        assert!(
            !device
                .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
                .unwrap()
        );
    }

    #[test]
    fn matching_configured_identity_preserves_commissioned_state_before_start() {
        const CURRENT_IEEE: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x99];

        let mut device = ZigbeeDevice::builder(MockMac::new(CURRENT_IEEE))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.ieee_address = CURRENT_IEEE;
        state.network_key = [0xA5; 16];
        state.global_counter_limit = 0x2400;

        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        assert!(
            !device
                .reset_security_state_if_identity_changed(&mut store, CURRENT_IEEE)
                .unwrap()
        );
        assert_eq!(store.load().unwrap(), Some(state));
    }

    // ── Shared NWK receive path ──────────────────────────────

    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x55, 0x4E, 0x33, 0x39, 0x36, 0x34, 0x46];
    const COORDINATOR_IEEE: [u8; 8] = [0x11; 8];
    const NETWORK_KEY: [u8; 16] = [2; 16];
    const KEY_SEQUENCE: u8 = 0;
    const OUR_SHORT: u16 = 0x5678;
    const COORDINATOR: ShortAddress = ShortAddress(0x0000);
    // Only the router relay tests, which need `zigbee-nwk/router`, name a
    // neighbour that is neither us nor our parent.
    #[cfg(feature = "router")]
    const NEIGHBOUR: ShortAddress = ShortAddress(0x2222);
    #[cfg(feature = "router")]
    const NEIGHBOUR_IEEE: [u8; 8] = [0x22; 8];

    fn commissioned_state() -> PersistentSecurityState {
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [1; 8];
        state.pan_id = 0x1234;
        state.short_address = OUR_SHORT;
        state.ieee_address = IEEE_ADDRESS;
        state.channel = 15;
        state.depth = 1;
        state.parent_address = COORDINATOR.0;
        state.network_key = NETWORK_KEY;
        state.key_sequence = KEY_SEQUENCE;
        state.global_counter_limit = 0x400;
        state.tclk_present = true;
        state.trust_center_address = COORDINATOR_IEEE;
        state.trust_center_link_key = [4; 16];
        state.tclk_counter_limit = 0x400;
        state
    }

    fn resumed_device(device_type: DeviceType) -> ZigbeeDevice<MockMac> {
        assert_eq!(device_type, DeviceType::EndDevice);
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
        device
    }

    fn resumed_router() -> ZigbeeDevice<MockMac, Router> {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        device
    }

    #[test]
    fn durable_router_resume_does_not_reannounce_or_rejoin() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap(),
            OUR_SHORT
        );
        assert!(device.mac().tx_history().is_empty());
        assert!(device.is_joined());
    }

    #[test]
    fn factory_reset_clears_live_security_and_preserves_counter_bounds() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let preserved = store.load().unwrap().unwrap();

        assert!(device.bdb().zdo().nwk().security().active_key().is_some());
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
        let _ = device.remote_reporting.record(1, 0x0402);
        assert_eq!(device.remote_reporting_cluster_count(1), 1);

        block_on(device.factory_reset_with_security_store(&mut store)).unwrap();

        assert!(!device.is_joined());
        assert!(!device.bdb().is_on_network());
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
        assert!(device.bdb().zdo().nwk().security().active_key().is_none());
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
        let reset = store.load().unwrap().unwrap();
        assert!(!reset.commissioned);
        assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
        assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
    }

    /// A secured ZDP Bind_req binding cluster 0x0006 on endpoint 1 to the
    /// coordinator's endpoint 1.
    fn bind_req_aps_payload() -> ([u8; 48], usize) {
        let header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: Some(0),
            group_address: None,
            cluster_id: Some(0x0021),
            profile_id: Some(zigbee_zdo::ZDP_PROFILE_ID),
            src_endpoint: Some(0),
            aps_counter: 2,
            extended_header: None,
        };
        let mut payload = [0u8; 48];
        let mut len = header.serialize(&mut payload);
        payload[len] = 0x21; // TSN
        len += 1;
        payload[len..len + 8].copy_from_slice(&IEEE_ADDRESS);
        len += 8;
        payload[len] = 1; // source endpoint
        payload[len + 1..len + 3].copy_from_slice(&0x0006u16.to_le_bytes());
        payload[len + 3] = 0x03; // 64-bit destination + endpoint
        len += 4;
        payload[len..len + 8].copy_from_slice(&COORDINATOR_IEEE);
        len += 8;
        payload[len] = 1; // destination endpoint
        (payload, len + 1)
    }

    /// Reporting persistence restores only on the same joined network and
    /// writes only when the engine configuration changed.
    #[test]
    fn reporting_persistence_restores_matching_network_and_writes_on_change() {
        use crate::reporting_store::{RamReportingStore, ReportingPersistence};
        use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};

        let temperature = |max_interval| ReportingConfig {
            direction: ReportDirection::Send,
            attribute_id: zigbee_zcl::AttributeId(0),
            data_type: zigbee_zcl::data_types::ZclDataType::I16,
            min_interval: 30,
            max_interval,
            reportable_change: Some(zigbee_zcl::data_types::ZclValue::I16(50)),
        };
        let max_interval = |device: &ZigbeeDevice<MockMac>| {
            device
                .reporting()
                .get_config(1, 0x0402, ReportDirection::Send, zigbee_zcl::AttributeId(0))
                .unwrap()
                .max_interval
        };

        let mut unjoined = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut persistence = ReportingPersistence::new(RamReportingStore::new());
        assert_eq!(persistence.restore(&mut unjoined), Ok(0));
        assert_eq!(persistence.sync(&unjoined), Ok(false));
        assert_eq!(unjoined.joined_extended_pan_id(), None);

        let mut security = RamSecurityStateStore::new();
        security.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut security)).unwrap();
        assert_eq!(device.joined_extended_pan_id(), Some([1; 8]));

        // Product defaults: nothing stored yet, nothing written.
        device
            .reporting_mut()
            .configure_for_cluster(1, 0x0402, temperature(300))
            .unwrap();
        assert_eq!(persistence.restore(&mut device), Ok(0));
        assert_eq!(persistence.sync(&device), Ok(false));

        // A coordinator Configure Reporting is written exactly once.
        device
            .reporting_mut()
            .configure_for_cluster(1, 0x0402, temperature(900))
            .unwrap();
        assert_eq!(persistence.sync(&device), Ok(true));
        assert_eq!(persistence.sync(&device), Ok(false));
        assert_eq!(persistence.store_mut().writes, 1);

        // After a reboot the defaults are replaced by the stored value.
        let store = core::mem::take(persistence.store_mut());
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(rebooted.start_or_resume_with_security_store(&mut security)).unwrap();
        rebooted
            .reporting_mut()
            .configure_for_cluster(1, 0x0402, temperature(300))
            .unwrap();
        let mut persistence = ReportingPersistence::new(store);
        assert_eq!(persistence.restore(&mut rebooted), Ok(1));
        assert_eq!(max_interval(&rebooted), 900);
        assert_eq!(persistence.sync(&rebooted), Ok(false));

        // A snapshot from another network is never applied.
        let store = core::mem::take(persistence.store_mut());
        let mut foreign_state = commissioned_state();
        foreign_state.extended_pan_id = [2; 8];
        let mut foreign_security = RamSecurityStateStore::new();
        foreign_security.store(&foreign_state).unwrap();
        let mut foreign = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(foreign.start_or_resume_with_security_store(&mut foreign_security)).unwrap();
        foreign
            .reporting_mut()
            .configure_for_cluster(1, 0x0402, temperature(300))
            .unwrap();
        let mut persistence = ReportingPersistence::new(store);
        assert_eq!(persistence.restore(&mut foreign), Ok(0));
        assert_eq!(max_interval(&foreign), 300);
    }

    /// Poll Control values a coordinator changed are persisted with the
    /// reporting snapshot, restored on the same network only and refused if
    /// outside the product's limits.
    #[test]
    fn reporting_persistence_carries_poll_control_values() {
        use crate::reporting_store::{RamReportingStore, ReportingPersistence};
        use zigbee_zcl::clusters::Cluster;
        use zigbee_zcl::clusters::poll_control::{
            ATTR_CHECK_IN_INTERVAL, PollControlCluster, PollControlConfig, PollControlState,
        };
        use zigbee_zcl::data_types::ZclValue;

        const PRODUCT: PollControlConfig = PollControlConfig {
            check_in_interval: 14400,
            long_poll_interval: 120,
            short_poll_interval: 1,
            fast_poll_timeout: 40,
            check_in_interval_min: 480,
            long_poll_interval_min: 120,
            fast_poll_timeout_max: 240,
            long_poll_interval_max: 240,
            check_in_response_timeout: 32,
        };
        let joined = |security: &mut RamSecurityStateStore| {
            let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
            block_on(device.start_or_resume_with_security_store(security)).unwrap();
            device
        };
        let mut security = RamSecurityStateStore::new();
        security.store(&commissioned_state()).unwrap();

        let mut device = joined(&mut security);
        let mut poll = PollControlCluster::with_config(PRODUCT);
        let mut persistence = ReportingPersistence::new(RamReportingStore::new());
        assert_eq!(
            persistence.restore_with(&mut device, Some(&mut poll)),
            Ok(0)
        );
        // Defaults are not written; a coordinator write is, once.
        assert_eq!(persistence.sync_with(&device, Some(&poll)), Ok(false));
        poll.attributes_mut()
            .set(ATTR_CHECK_IN_INTERVAL, ZclValue::U32(7200))
            .unwrap();
        assert_eq!(persistence.sync_with(&device, Some(&poll)), Ok(true));
        assert_eq!(persistence.sync_with(&device, Some(&poll)), Ok(false));
        let changed = poll.state();

        // Reboot on the same network: restored.
        let store = core::mem::take(persistence.store_mut());
        let mut rebooted = joined(&mut security);
        let mut fresh = PollControlCluster::with_config(PRODUCT);
        let mut persistence = ReportingPersistence::new(store);
        assert_eq!(
            persistence.restore_with(&mut rebooted, Some(&mut fresh)),
            Ok(0)
        );
        assert_eq!(fresh.state(), changed);
        assert_eq!(persistence.sync_with(&rebooted, Some(&fresh)), Ok(false));

        // A product with tighter limits refuses the stored state.
        let store = core::mem::take(persistence.store_mut());
        let mut rebooted = joined(&mut security);
        let mut strict = PollControlCluster::with_config(PollControlConfig {
            check_in_interval_min: 9600,
            ..PRODUCT
        });
        let mut persistence = ReportingPersistence::new(store);
        persistence
            .restore_with(&mut rebooted, Some(&mut strict))
            .unwrap();
        assert_eq!(strict.state().check_in_interval, 14400);

        // Another network: not applied.
        let store = core::mem::take(persistence.store_mut());
        let mut foreign_state = commissioned_state();
        foreign_state.extended_pan_id = [2; 8];
        let mut foreign_security = RamSecurityStateStore::new();
        foreign_security.store(&foreign_state).unwrap();
        let mut foreign = joined(&mut foreign_security);
        let mut other = PollControlCluster::with_config(PRODUCT);
        let mut persistence = ReportingPersistence::new(store);
        persistence
            .restore_with(&mut foreign, Some(&mut other))
            .unwrap();
        assert_eq!(
            other.state(),
            PollControlState {
                check_in_interval: 14400,
                long_poll_interval: 120,
                short_poll_interval: 1,
                fast_poll_timeout: 40,
            }
        );
    }

    /// A device holding a prepared (not yet committed) Bind response.
    fn device_with_pending_binding_response(
        store: &mut RamSecurityStateStore,
    ) -> ZigbeeDevice<MockMac> {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(store)).unwrap();
        device.set_binding_persistence_enabled(true);
        let (aps_payload, aps_len) = bind_req_aps_payload();
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        block_on(device.process_incoming_with_security_store(&indication(frame), &mut [], store))
            .unwrap();
        assert!(device.binding_persistence_pending());
        device
    }

    /// `factory_reset(None)` — what `UserAction::FactoryReset` runs from the
    /// plain tick loop — tears down exactly as much as the store-backed reset,
    /// marks the state dirty, and never lets the outgoing NWK counter regress.
    #[test]
    fn factory_reset_without_store_clears_network_state_and_keeps_counter_floor() {
        let mut store = RamSecurityStateStore::new();
        let mut device = device_with_pending_binding_response(&mut store);
        device.queue_global_response(0x0000, 1, 1, 0x0006, 7, 0x01, &[0x00]);
        assert!(!device.pending_responses.is_empty());
        device.clear_state_dirty();
        let floor = device.bdb().zdo().nwk().nib().outgoing_frame_counter;
        assert!(floor > 0);

        block_on(device.factory_reset(None));

        assert!(!device.binding_persistence_pending());
        assert!(device.pending_responses.is_empty());
        assert!(device.state_dirty());
        assert!(!device.is_joined());
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
        assert!(device.bdb().zdo().aps().binding_table().is_empty());
        let nib = device.bdb().zdo().nwk().nib();
        assert_eq!(nib.outgoing_frame_counter, floor);
        assert_eq!(
            nib.outgoing_frame_counter_limit, floor,
            "no frame may be secured before a new reservation"
        );
    }

    #[test]
    fn store_backed_factory_reset_drops_pending_binding_response() {
        let mut store = RamSecurityStateStore::new();
        let mut device = device_with_pending_binding_response(&mut store);
        let floor = device.bdb().zdo().nwk().nib().outgoing_frame_counter;

        block_on(device.factory_reset_with_security_store(&mut store)).unwrap();

        assert!(!device.binding_persistence_pending());
        assert!(!device.state_dirty());
        assert!(device.bdb().zdo().nwk().nib().outgoing_frame_counter >= floor);
        assert!(!store.load().unwrap().unwrap().commissioned);
    }

    /// Legacy NV loses every network item except the outgoing-counter floor.
    #[test]
    fn legacy_nv_factory_reset_keeps_the_frame_counter_floor() {
        use crate::nv_storage::{NvItemId, NvStorage};
        let mut nv = crate::nv_storage::RamNvStorage::new();
        nv.write(NvItemId::NwkFrameCounter, &0x1234u32.to_le_bytes())
            .unwrap();
        nv.write(NvItemId::BdbNodeIsOnNetwork, &[1]).unwrap();
        nv.write(NvItemId::NwkKey, &NETWORK_KEY).unwrap();
        let mut device = resumed_device(DeviceType::EndDevice);

        block_on(device.factory_reset(Some(&mut nv)));

        let mut buf = [0u8; 16];
        assert_eq!(nv.read(NvItemId::NwkFrameCounter, &mut buf), Ok(4));
        assert_eq!(&buf[..4], &0x1234u32.to_le_bytes());
        assert!(nv.read(NvItemId::BdbNodeIsOnNetwork, &mut buf).is_err());
        assert!(nv.read(NvItemId::NwkKey, &mut buf).is_err());
    }

    #[test]
    fn nwk_replay_floor_is_ram_only_monotonic_in_a_boot_and_forgotten_on_reboot() {
        const FRAME_COUNTER: u32 = 0x1234;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        store.store_calls = 0;
        store.replay_calls = 0;

        let data = |counter| {
            nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                ShortAddress(OUR_SHORT),
                &[0xFF],
                counter,
                true,
            )
        };
        assert!(
            block_on(device.process_incoming_with_security_store(
                &indication(data(FRAME_COUNTER)),
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );
        // Accepting a NWK frame touches no persistent storage.
        assert_eq!(store.replay_calls, 0);
        assert_eq!(store.store_calls, 0);
        assert!(
            !device
                .bdb()
                .zdo()
                .nwk()
                .security()
                .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, FRAME_COUNTER)
        );

        // Within the boot the RAM floor is authoritative: equal and older
        // counters are rejected.
        for stale in [FRAME_COUNTER, FRAME_COUNTER - 1] {
            block_on(device.process_incoming_with_security_store(
                &indication(data(stale)),
                &mut [],
                &mut store,
            ))
            .unwrap();
        }
        assert_eq!(device.nwk_rx_security_stats().replay_rejections, 2);
        assert_eq!(store.replay_calls, 0);
        let mut persisted = 0;
        store
            .visit_replay_counters(&mut |_| persisted += 1)
            .unwrap();
        assert_eq!(persisted, 0);

        // A reboot forgets the NWK floor; the same counter is accepted again
        // (the documented trade-off shared with other Zigbee stacks).
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .security()
                .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, FRAME_COUNTER)
        );
        block_on(rebooted.process_incoming_with_security_store(
            &indication(data(FRAME_COUNTER)),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert_eq!(rebooted.nwk_rx_security_stats().replay_rejections, 0);
        assert_eq!(store.replay_calls, 0);
    }

    #[test]
    fn reboot_forgets_nwk_floors_but_restores_aps_floors() {
        const NWK_COUNTER: u32 = 0x40;
        const APS_COUNTER: u32 = 0x2345;
        const OTHER_DEVICE: [u8; 8] = [0x77; 8];

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        store.replay_calls = 0;

        let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
        block_on(device.process_incoming_with_security_store(
            &indication(nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                ShortAddress(OUR_SHORT),
                &aps_payload[..aps_len],
                NWK_COUNTER,
                true,
            )),
            &mut [],
            &mut store,
        ))
        .unwrap();
        // Exactly one durable append: the APS TCLK floor.
        assert_eq!(store.replay_calls, 1);
        let mut persisted = heapless::Vec::<PersistentReplayCounter, 4>::new();
        store
            .visit_replay_counters(&mut |replay| persisted.push(replay).unwrap())
            .unwrap();
        assert_eq!(persisted.len(), 1);
        assert!(matches!(persisted[0], PersistentReplayCounter::Aps(_)));

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .security()
                .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, NWK_COUNTER),
            "NWK floors are RAM-only"
        );
        assert!(
            !rebooted.bdb().zdo().aps().security().check_frame_counter(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                APS_COUNTER
            ),
            "APS floors stay durable"
        );
    }

    #[test]
    fn aps_tclk_replay_floor_survives_restart_and_precedes_dispatch() {
        const APS_COUNTER: u32 = 0x2345;
        const OTHER_DEVICE: [u8; 8] = [0x77; 8];

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();

        let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        assert!(
            block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        let restored = rebooted
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap();
        assert!(restored.incoming_frame_counter_valid);
        assert_eq!(restored.incoming_frame_counter, APS_COUNTER);

        // A fresh NWK counter lets the frame reach APS, where the persisted
        // TCLK floor rejects the repeated APS nonce before command dispatch.
        let (aps_payload, aps_len) = tc_remove_device_aps_payload(OTHER_DEVICE, 0x31, APS_COUNTER);
        let replay = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            2,
            true,
        );
        assert!(
            block_on(rebooted.process_incoming_with_security_store(
                &indication(replay),
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .aps()
                .security()
                .find_key(
                    &COORDINATOR_IEEE,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .unwrap()
                .incoming_frame_counter,
            APS_COUNTER
        );

        let (aps_payload, aps_len) =
            tc_remove_device_aps_payload(OTHER_DEVICE, 0x32, APS_COUNTER + 1);
        let newer = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            3,
            true,
        );
        assert!(
            block_on(rebooted.process_incoming_with_security_store(
                &indication(newer),
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .aps()
                .security()
                .find_key(
                    &COORDINATOR_IEEE,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .unwrap()
                .incoming_frame_counter,
            APS_COUNTER + 1
        );
    }

    #[cfg(feature = "router")]
    #[test]
    fn durable_security_indication_precedes_replay_commit_and_ack() {
        const APS_FRAME_COUNTER: u32 = 0x3456;
        const CHILD: [u8; 8] = [0x77; 8];

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.bdb.zdo_mut().nwk_mut().nib_mut().permit_joining = true;
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .handle_child_association(
                CHILD,
                zigbee_mac::CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: true,
                    rx_on_when_idle: true,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .unwrap();
        device.mac_mut().clear_tx_history();

        let (aps_payload, aps_len) = tc_remove_device_aps_payload(CHILD, 0x41, APS_FRAME_COUNTER);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::ApsSecurityIndication(
                zigbee_aps::apsme::ApsmeSecurityIndication::RemoveDevice(_)
            ))
        ));
        assert!(device.security_indication_persistence_pending());
        assert!(device.mac().tx_history().is_empty());
        assert_ne!(
            device
                .bdb()
                .zdo()
                .aps()
                .security()
                .find_key(
                    &COORDINATOR_IEEE,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .unwrap()
                .incoming_frame_counter,
            APS_FRAME_COUNTER
        );

        let replay = device.pending_security_indication_replay().unwrap();
        store
            .commit_replay_counter(PersistentReplayCounter::Aps(replay))
            .unwrap();
        block_on(device.complete_security_indication_persistence());
        assert_eq!(device.mac().tx_history().len(), 1);
        assert_eq!(
            device
                .bdb()
                .zdo()
                .aps()
                .security()
                .find_key(
                    &COORDINATOR_IEEE,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .unwrap()
                .incoming_frame_counter,
            APS_FRAME_COUNTER
        );

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        rebooted.mac_mut().clear_tx_history();
        let (aps_payload, aps_len) = tc_remove_device_aps_payload(CHILD, 0x41, APS_FRAME_COUNTER);
        let replayed = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            2,
            true,
        );
        assert!(
            block_on(rebooted.process_incoming_with_security_store(
                &indication(replayed),
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );
        assert_eq!(
            rebooted.mac().tx_history().len(),
            1,
            "an authenticated replay is dropped but re-acknowledged after reboot"
        );
        assert!(!rebooted.security_indication_persistence_pending());
    }

    #[cfg(feature = "router")]
    #[test]
    fn replay_persistence_failure_prevents_ack_and_application_side_effects() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .endpoint(
                1,
                0x0104,
                zigbee_zcl::DeviceId::MAINS_POWER_OUTLET,
                |endpoint| endpoint.cluster_server(zigbee_zcl::ClusterId::ON_OFF),
            )
            .build_router();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        store.fail_replay = true;

        let mut on_off = zigbee_zcl::clusters::on_off::OnOffCluster::new();
        zigbee_zcl::clusters::Cluster::handle_command(
            &mut on_off,
            zigbee_zcl::clusters::on_off::CMD_ON,
            &[],
        )
        .unwrap();
        let request = zigbee_zcl::frame::ZclFrame::new_cluster_specific(
            0x52,
            zigbee_zcl::clusters::on_off::CMD_OFF,
            zigbee_zcl::ClusterDirection::ClientToServer,
            false,
        );
        let mut zcl = [0u8; 16];
        let zcl_len = request.serialize(&mut zcl).unwrap();
        // NWK floors are RAM-only, so the durable replay commit that gates
        // the side effects belongs to the APS (TCLK) security of the frame.
        let aps = tclk_secured_unicast_payload(
            1,
            1,
            zigbee_zcl::ClusterId::ON_OFF.0,
            0x0104,
            0x21,
            0x77,
            &zcl[..zcl_len],
        );
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            aps.as_slice(),
            9,
            true,
        );
        let mut clusters = [super::ClusterRef {
            endpoint: 1,
            cluster: &mut on_off,
        }];

        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut clusters,
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));
        assert!(on_off.is_on(), "ZCL dispatch must wait for replay commit");
        assert!(
            device.mac().tx_history().is_empty(),
            "APS ACK and Default Response must not precede replay durability"
        );
        assert_eq!(store.replay_calls, 1);
        let mut persisted = 0;
        store
            .visit_replay_counters(&mut |_| persisted += 1)
            .unwrap();
        assert_eq!(persisted, 0);
    }

    #[test]
    fn secured_rejoin_keeps_its_nwk_floor_in_ram_without_a_replay_append() {
        const REJOIN_COUNTER: u32 = 0x55;
        const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(REJOIN_COUNTER, NEW_SHORT, 0),
            ShortAddress(OUR_SHORT),
        ));
        // A failing replay append is never reached: the rejoin response
        // floor is RAM-only.
        store.fail_replay = true;
        store.replay_calls = 0;

        assert_eq!(
            block_on(device.secure_rejoin_with_security_store(&mut store)).unwrap(),
            NEW_SHORT.0
        );
        assert!(device.is_joined());
        assert!(!store.load().unwrap().unwrap().rejoin_pending);
        assert_eq!(store.replay_calls, 0);
        let mut persisted = 0;
        store
            .visit_replay_counters(&mut |_| persisted += 1)
            .unwrap();
        assert_eq!(persisted, 0);
        let security = device.bdb().zdo().nwk().security();
        assert!(security.has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE));
        assert!(!security.check_frame_counter_for_key(
            &COORDINATOR_IEEE,
            KEY_SEQUENCE,
            REJOIN_COUNTER
        ));
        assert!(security.check_frame_counter_for_key(
            &COORDINATOR_IEEE,
            KEY_SEQUENCE,
            REJOIN_COUNTER + 1
        ));
    }

    #[test]
    fn network_key_epoch_keeps_live_nwk_floors_until_the_transition_commits() {
        const NEXT_KEY: [u8; 16] = [0x3C; 16];
        const NEXT_SEQUENCE: u8 = KEY_SEQUENCE + 1;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let data = |counter| {
            nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                ShortAddress(OUR_SHORT),
                &[0xFF],
                counter,
                true,
            )
        };
        let transport_key = |nwk_counter, aps_counter| {
            let (aps, aps_len) =
                network_transport_key_aps_payload(NEXT_KEY, NEXT_SEQUENCE, [4; 16], aps_counter);
            nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                ShortAddress(OUR_SHORT),
                &aps[..aps_len],
                nwk_counter,
                true,
            )
        };
        block_on(device.process_incoming_with_security_store(
            &indication(data(0x100)),
            &mut [],
            &mut store,
        ))
        .unwrap();

        // A key update whose snapshot cannot be committed fails closed and
        // keeps the live NWK floor of the active epoch.
        store.fail_staged_network_key = Some(NEXT_KEY);
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(transport_key(0x101, 8)),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));
        assert!(!store.load().unwrap().unwrap().staged_network_key_present);
        // Further receive stays fenced until the snapshot commits.
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(data(0x103)),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));
        assert!(
            !device
                .bdb()
                .zdo()
                .nwk()
                .security()
                .check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, 0x101)
        );

        // The committed update opens a fresh domain for the new sequence and
        // still keeps the active domain's floor.
        store.fail_staged_network_key = None;
        block_on(device.process_incoming_with_security_store(
            &indication(transport_key(0x102, 9)),
            &mut [],
            &mut store,
        ))
        .unwrap();
        block_on(device.process_incoming_with_security_store(
            &indication(data(0x101)),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert_eq!(device.nwk_rx_security_stats().replay_rejections, 1);
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.staged_network_key_present);
        assert_eq!(persisted.staged_network_key, NEXT_KEY);
        let security = device.bdb().zdo().nwk().security();
        assert!(!security.check_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE, 0x102));
        assert!(!security.has_frame_counter_for_key(&COORDINATOR_IEEE, NEXT_SEQUENCE));

        // Activating the new key retains the previous key's floor; a later
        // key that displaces the previous key retires its RAM domain.
        let nwk = device.bdb.zdo_mut().nwk_mut();
        assert!(nwk.switch_active_network_key(NEXT_SEQUENCE));
        assert!(
            nwk.security()
                .has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE)
        );
        assert!(
            nwk.security_mut()
                .stage_network_key([0x4D; 16], NEXT_SEQUENCE + 1)
        );
        assert!(
            !nwk.security()
                .has_frame_counter_for_key(&COORDINATOR_IEEE, KEY_SEQUENCE)
        );
        assert_eq!(store.replay_calls, 1, "only the APS Transport-Key floor");
    }

    #[test]
    fn persisted_centralized_rejoin_falls_back_to_trust_center_rejoin() {
        const CURRENT_KEY: [u8; 16] = [0x9A; 16];
        const CURRENT_SEQUENCE: u8 = 5;
        const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

        let mut state = commissioned_state();
        state.rejoin_pending = true;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x55, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
            NEW_SHORT,
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too
        // (MockMac pops with swap_remove: the last entry is delivered second).
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x65, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        let result = block_on(device.start_or_resume_with_security_store(&mut store));
        assert_eq!(
            result,
            Ok(NEW_SHORT.0),
            "diagnostics={:?}, tx={}, active_key={:?}",
            device.steering_diagnostics(),
            device.mac().tx_history().len(),
            device
                .bdb()
                .zdo()
                .nwk()
                .security()
                .active_key()
                .map(|entry| (entry.seq_number, entry.key))
        );
        assert!(device.is_joined());
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.commissioned);
        assert!(!persisted.rejoin_pending);
        assert_eq!(persisted.short_address, NEW_SHORT.0);
        assert_eq!(persisted.network_key, CURRENT_KEY);
        assert_eq!(persisted.key_sequence, CURRENT_SEQUENCE);
        assert_eq!(persisted.trust_center_link_key, [4; 16]);
        assert_eq!(persisted.tclk_incoming_counter, 7);
        assert!(persisted.tclk_incoming_counter_valid);

        let history = device.mac().tx_history();
        assert!(history.len() >= 4);
        // Secured stage on the last channel, secured widened stage, then
        // the unsecured Trust Center rejoin request.
        for secured in &history[..2] {
            let (secured_request, _) =
                zigbee_nwk::frames::NwkHeader::parse(secured.payload.as_slice()).unwrap();
            assert!(secured_request.frame_control.security);
        }
        let (tc_request, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[2].payload.as_slice()).unwrap();
        assert!(!tc_request.frame_control.security);
        assert_eq!(
            device
                .bdb()
                .zdo()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .key,
            CURRENT_KEY
        );
    }

    #[test]
    fn application_secure_rejoin_falls_back_to_trust_center_rejoin() {
        // `ZigbeeNode::secure_rejoin()` is what applications call after a
        // Leave-with-rejoin or a lost parent. It used to stop after the
        // secured attempt, so a device that missed a key rotation could only
        // recover through the runtime's own retry timer.
        use crate::node::ZigbeeNode;
        use crate::profile::{DeviceProfile, RangeExtender};

        const CURRENT_KEY: [u8; 16] = [0x9C; 16];
        const CURRENT_SEQUENCE: u8 = 5;
        const NEW_SHORT: ShortAddress = ShortAddress(0x6791);

        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        device.mac_mut().add_beacon(rejoin_beacon());
        // The parent refuses the secured rejoin (stale key) ...
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x57, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        // ... and accepts the Trust Center rejoin with the current key.
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
            NEW_SHORT,
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too
        // (MockMac pops with swap_remove: the last entry is delivered second).
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x67, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        let mut profile = DeviceProfile::new(
            1,
            zigbee_aps::PROFILE_HOME_AUTOMATION,
            zigbee_zcl::DeviceId::RANGE_EXTENDER,
            RangeExtender,
        );
        let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        assert_eq!(block_on(node.secure_rejoin()), Ok(NEW_SHORT.0));

        assert!(device.is_joined());
        let history = device.mac().tx_history();
        // Secured stage on the last channel, secured widened stage, then
        // the unsecured Trust Center rejoin request.
        for secured in &history[..2] {
            let (secured_request, _) =
                zigbee_nwk::frames::NwkHeader::parse(secured.payload.as_slice()).unwrap();
            assert!(secured_request.frame_control.security);
        }
        let (tc_request, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[2].payload.as_slice()).unwrap();
        assert!(!tc_request.frame_control.security);
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.network_key, CURRENT_KEY);
        assert_eq!(persisted.short_address, NEW_SHORT.0);
        assert!(!persisted.rejoin_pending);
    }

    #[test]
    fn application_secure_rejoin_never_falls_back_on_distributed_networks() {
        use crate::node::ZigbeeNode;
        use crate::profile::{DeviceProfile, RangeExtender};

        let mut state = commissioned_state();
        state.node_join_link_key_type =
            zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
        state.tclk_present = false;
        state.trust_center_address = [0xFF; 8];
        state.trust_center_link_key = [0; 16];
        state.tclk_counter_limit = 0;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x58, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        let mut profile = DeviceProfile::new(
            1,
            zigbee_aps::PROFILE_HOME_AUTOMATION,
            zigbee_zcl::DeviceId::RANGE_EXTENDER,
            RangeExtender,
        );
        let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        assert!(matches!(
            block_on(node.secure_rejoin()),
            Err(crate::event_loop::StartError::CommissioningFailed(_))
        ));
        assert_eq!(device.mac().tx_history().len(), 1);
    }

    #[test]
    fn requested_trust_center_rejoin_skips_the_secured_attempt() {
        use crate::node::ZigbeeNode;
        use crate::profile::{DeviceProfile, RangeExtender};
        const CURRENT_KEY: [u8; 16] = [0x9A; 16];
        const CURRENT_SEQUENCE: u8 = 5;
        const NEW_SHORT: ShortAddress = ShortAddress(0x6789);

        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let limit_before = store.load().unwrap().unwrap().global_counter_limit;
        device.mac_mut().clear_tx_history();
        device.mac_mut().add_beacon(rejoin_beacon());
        // MockMac pops with swap_remove: the response, then the key.
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, CURRENT_SEQUENCE),
            NEW_SHORT,
        ));

        let mut profile = DeviceProfile::new(
            1,
            zigbee_aps::PROFILE_HOME_AUTOMATION,
            zigbee_zcl::DeviceId::RANGE_EXTENDER,
            RangeExtender,
        );
        let mut node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        assert_eq!(block_on(node.trust_center_rejoin()), Ok(NEW_SHORT.0));

        let history = device.mac().tx_history();
        let (request, _) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice()).unwrap();
        assert!(
            !request.frame_control.security,
            "the first frame must be the unsecured Trust Center rejoin request"
        );
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.short_address, NEW_SHORT.0);
        assert_eq!(persisted.network_key, CURRENT_KEY);
        assert!(
            persisted.global_counter_limit > limit_before,
            "the rejoin must reserve a fresh outgoing counter window"
        );
    }

    #[test]
    fn requested_trust_center_rejoin_is_refused_on_distributed_networks() {
        let mut state = distributed_rejoin_state();
        state.rejoin_pending = false;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();

        assert_eq!(
            block_on(device.trust_center_rejoin_only_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted
            ))
        );
        assert!(device.mac().tx_history().is_empty());
    }

    fn distributed_rejoin_state() -> PersistentSecurityState {
        let mut state = commissioned_state();
        state.rejoin_pending = true;
        state.node_join_link_key_type =
            zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
        state.tclk_present = false;
        state.trust_center_address = [0xFF; 8];
        state.trust_center_link_key = [0; 16];
        state.tclk_counter_limit = 0;
        state
    }

    #[test]
    fn every_scheduled_rejoin_attempt_transmits_after_a_failed_one() {
        // Regression: a failed attempt rolled `node_is_on_a_network` back,
        // and every later attempt ended in NotOnNetwork without a scan.
        let mut store = RamSecurityStateStore::new();
        store.store(&distributed_rejoin_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        for counter in [0x56, 0x57] {
            device.mac_mut().enqueue_rx(rejoin_indication(
                secured_rejoin_response(counter, ShortAddress(OUR_SHORT), 1),
                ShortAddress(OUR_SHORT),
            ));
        }
        assert!(matches!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::CommissioningFailed(_))
        ));
        assert_eq!(device.mac().tx_history().len(), 2);

        for counter in [0x58, 0x59] {
            device.mac_mut().enqueue_rx(rejoin_indication(
                secured_rejoin_response(counter, ShortAddress(OUR_SHORT), 1),
                ShortAddress(OUR_SHORT),
            ));
        }
        assert!(matches!(
            block_on(device.rejoin_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::SteeringFailure
            ))
        ));
        assert_eq!(
            device.mac().tx_history().len(),
            4,
            "the retry must scan and send both secured stages again"
        );
        assert!(store.load().unwrap().unwrap().rejoin_pending);
    }

    #[test]
    fn widened_secured_stage_finds_a_parent_on_another_channel() {
        const NEW_SHORT: ShortAddress = ShortAddress(0x4321);
        let mut store = RamSecurityStateStore::new();
        store.store(&distributed_rejoin_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        // The network moved from the stored channel 15 to channel 20.
        let mut moved = rejoin_beacon();
        moved.channel = 20;
        device.mac_mut().add_beacon(moved);
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x56, NEW_SHORT, 0),
            ShortAddress(OUR_SHORT),
        ));
        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Ok(NEW_SHORT.0)
        );
        // The last-channel stage heard nothing and sent nothing: the first
        // transmission is the widened stage's secured Rejoin Request
        // (followed by Device_annce and the end-device timeout request).
        let (first, _) =
            zigbee_nwk::frames::NwkHeader::parse(device.mac().tx_history()[0].payload.as_slice())
                .unwrap();
        assert!(first.frame_control.security);
        assert_eq!(
            first.frame_control.frame_type,
            zigbee_nwk::frames::NwkFrameType::Command as u8
        );
        assert_eq!(device.channel(), 20);
    }

    #[test]
    fn distributed_persisted_rejoin_never_uses_trust_center_fallback() {
        let mut state = commissioned_state();
        state.rejoin_pending = true;
        state.node_join_link_key_type =
            zigbee_bdb::NodeJoinLinkKeyType::DistributedSecurityGlobalLinkKey;
        state.tclk_present = false;
        state.trust_center_address = [0xFF; 8];
        state.trust_center_link_key = [0; 16];
        state.tclk_counter_limit = 0;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x56, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too.
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x66, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        assert!(matches!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::CommissioningFailed(_))
        ));
        // Current-channel then widened secured stage; never unsecured.
        assert_eq!(device.mac().tx_history().len(), 2);
        for frame in device.mac().tx_history() {
            let (request, _) =
                zigbee_nwk::frames::NwkHeader::parse(frame.payload.as_slice()).unwrap();
            assert!(request.frame_control.security);
        }
        assert!(store.load().unwrap().unwrap().rejoin_pending);
    }

    #[test]
    fn trust_center_rejoin_persists_current_key_before_device_announce() {
        const CURRENT_KEY: [u8; 16] = [0x9B; 16];
        const NEW_SHORT: ShortAddress = ShortAddress(0x6790);

        let mut state = commissioned_state();
        state.rejoin_pending = true;
        let mut store = FailingReplayStore::new();
        store.store(&state).unwrap();
        store.fail_network_key = Some(CURRENT_KEY);
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x57, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 6),
            NEW_SHORT,
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too
        // (MockMac pops with swap_remove: the last entry is delivered second).
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x67, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Hardware
            ))
        );
        assert_eq!(
            device.mac().tx_history().len(),
            3,
            "Device_annce must wait for the current key and counter reservation"
        );
        assert!(!device.is_joined());
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.network_key, NETWORK_KEY);
        assert!(persisted.rejoin_pending);

        store.fail_network_key = None;
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        rebooted.mac_mut().add_beacon(rejoin_beacon());
        rebooted.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x69, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        rebooted.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 6),
            NEW_SHORT,
        ));
        rebooted.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        rebooted.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x6A, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        assert_eq!(
            block_on(rebooted.start_or_resume_with_security_store(&mut store)),
            Ok(NEW_SHORT.0),
            "a Transport-Key whose snapshot failed must remain acceptable after reboot"
        );
        assert_eq!(store.load().unwrap().unwrap().network_key, CURRENT_KEY);
    }

    #[test]
    fn trust_center_rejoin_snapshot_survives_power_loss_before_replay_completion() {
        const CURRENT_KEY: [u8; 16] = [0x9C; 16];
        const NEW_SHORT: ShortAddress = ShortAddress(0x6791);
        const TRANSPORT_COUNTER: u32 = 7;

        let mut state = commissioned_state();
        state.rejoin_pending = true;
        let mut store = FailingReplayStore::new();
        store.store(&state).unwrap();
        store.persist_then_fail_network_key = Some(CURRENT_KEY);

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x59, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 7),
            NEW_SHORT,
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too
        // (MockMac pops with swap_remove: the last entry is delivered second).
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x69, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Err(crate::event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Hardware
            ))
        );
        assert!(!device.is_joined());

        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.network_key, CURRENT_KEY);
        assert_eq!(persisted.key_sequence, 7);
        assert_eq!(persisted.short_address, NEW_SHORT.0);
        assert_eq!(persisted.tclk_incoming_counter, TRANSPORT_COUNTER);
        assert!(persisted.tclk_incoming_counter_valid);
        assert!(persisted.rejoin_pending);

        let replay_calls_before_reboot = store.replay_calls;
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        assert!(
            rebooted
                .restore_steering_security_state(&mut store)
                .unwrap()
        );
        let restored_tclk = rebooted
            .bdb()
            .zdo()
            .aps()
            .security()
            .find_key(
                &COORDINATOR_IEEE,
                zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
            )
            .unwrap();
        assert_eq!(restored_tclk.incoming_frame_counter, TRANSPORT_COUNTER);
        assert!(restored_tclk.incoming_frame_counter_valid);

        let duplicate = rejoin_indication(
            trust_center_rejoin_transport_key(NEW_SHORT, CURRENT_KEY, 7),
            NEW_SHORT,
        );
        assert!(
            block_on(rebooted.process_incoming_with_security_store(
                &duplicate,
                &mut [],
                &mut store,
            ))
            .unwrap()
            .is_none()
        );
        assert_eq!(
            store.replay_calls, replay_calls_before_reboot,
            "the restored Transport-Key replay must not create another durable delta"
        );
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .security()
                .active_key()
                .unwrap()
                .key,
            CURRENT_KEY
        );
        assert!(rebooted.pending_network_key_replay().is_none());
    }

    #[test]
    fn trust_center_rejoin_migrates_legacy_default_tclk_with_replay_floor() {
        const CURRENT_KEY: [u8; 16] = [0x9D; 16];
        const NEW_SHORT: ShortAddress = ShortAddress(0x6792);

        let mut state = commissioned_state();
        state.rejoin_pending = true;
        state.tclk_present = false;
        state.legacy_default_tclk = true;
        state.trust_center_address = [0; 8];
        state.trust_center_link_key = [0; 16];
        state.tclk_incoming_counter = 0;
        state.tclk_incoming_counter_valid = false;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        device.mac_mut().add_beacon(rejoin_beacon());
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x5A, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            trust_center_rejoin_transport_key_with_link_key(
                NEW_SHORT,
                CURRENT_KEY,
                8,
                zigbee_aps::security::DEFAULT_TC_LINK_KEY,
            ),
            NEW_SHORT,
        ));
        device.mac_mut().enqueue_rx(rejoin_indication(
            unsecured_rejoin_response(ShortAddress(OUR_SHORT), NEW_SHORT),
            ShortAddress(OUR_SHORT),
        ));
        // The widened secured stage of the same attempt is refused too
        // (MockMac pops with swap_remove: the last entry is delivered second).
        device.mac_mut().enqueue_rx(rejoin_indication(
            secured_rejoin_response(0x6A, ShortAddress(OUR_SHORT), 1),
            ShortAddress(OUR_SHORT),
        ));

        assert_eq!(
            block_on(device.start_or_resume_with_security_store(&mut store)),
            Ok(NEW_SHORT.0)
        );
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.tclk_present);
        assert!(!persisted.legacy_default_tclk);
        assert_eq!(persisted.trust_center_address, COORDINATOR_IEEE);
        assert_eq!(
            persisted.trust_center_link_key,
            zigbee_aps::security::DEFAULT_TC_LINK_KEY
        );
        assert_eq!(persisted.tclk_incoming_counter, 7);
        assert!(persisted.tclk_incoming_counter_valid);
        assert_eq!(
            device
                .bdb()
                .zdo()
                .aps()
                .security()
                .find_key(
                    &COORDINATOR_IEEE,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .unwrap()
                .incoming_frame_counter,
            7
        );
    }

    // ── NWK security is mandatory once a network key is active ───────
    //
    // A joined and authenticated device on a network with a non-zero
    // nwkSecurityLevel discards every NWK data frame whose security
    // sub-field is clear. APS security does not substitute for it.

    fn persisted_replay_count(store: &mut RamSecurityStateStore) -> usize {
        let mut count = 0;
        store
            .visit_replay_counters(&mut |_| count += 1)
            .expect("RAM store visits");
        count
    }

    #[test]
    fn unsecured_nwk_bind_req_never_reaches_zdo_on_a_secured_network() {
        let mut device = resumed_device(DeviceType::EndDevice);
        assert!(device.bdb().zdo().nwk().nib().security_enabled);
        assert!(device.bdb().zdo().nwk().security().active_key().is_some());
        let (aps_payload, aps_len) = bind_req_aps_payload();

        for destination in [ShortAddress(OUR_SHORT), ShortAddress::BROADCAST] {
            let forged = nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                destination,
                &aps_payload[..aps_len],
                1,
                false,
            );
            assert!(block_on(device.process_incoming(&indication(forged), &mut [])).is_none());
            assert!(
                device.bdb().zdo().aps().binding_table().is_empty(),
                "an unauthenticated Bind_req to 0x{:04X} must not create a binding",
                destination.0
            );
            assert!(
                device.mac().tx_history().is_empty(),
                "an unauthenticated Bind_req must not be answered or acknowledged"
            );
        }

        // The identical request protected with the network key is honoured,
        // so the drop above is about provenance, not about the payload.
        let genuine = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let _ = block_on(device.process_incoming(&indication(genuine), &mut []));
        assert_eq!(device.bdb().zdo().aps().binding_table().len(), 1);
    }

    #[test]
    fn durable_receive_drops_unsecured_nwk_bind_req_before_any_state_change() {
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let state_before = store.load().unwrap();
        let replay_before = persisted_replay_count(&mut store);

        let (aps_payload, aps_len) = bind_req_aps_payload();
        let forged = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            false,
        );
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(forged),
                &mut [],
                &mut store
            )),
            Ok(None)
        ));
        assert!(device.bdb().zdo().aps().binding_table().is_empty());
        assert!(!device.binding_persistence_pending());
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(store.load().unwrap(), state_before);
        assert_eq!(persisted_replay_count(&mut store), replay_before);
    }

    #[test]
    fn unsecured_nwk_zcl_command_never_reaches_a_cluster_on_a_secured_network() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(
                1,
                0x0104,
                zigbee_zcl::DeviceId::MAINS_POWER_OUTLET,
                |endpoint| endpoint.cluster_server(zigbee_zcl::ClusterId::ON_OFF),
            )
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();

        let mut on_off = zigbee_zcl::clusters::on_off::OnOffCluster::new();
        assert!(!on_off.is_on());
        let request = zigbee_zcl::frame::ZclFrame::new_cluster_specific(
            0x52,
            zigbee_zcl::clusters::on_off::CMD_ON,
            zigbee_zcl::ClusterDirection::ClientToServer,
            false,
        );
        let mut zcl = [0u8; 16];
        let zcl_len = request.serialize(&mut zcl).unwrap();
        let aps = aps_unicast_payload(
            1,
            1,
            zigbee_zcl::ClusterId::ON_OFF.0,
            0x0104,
            0x21,
            &zcl[..zcl_len],
        );

        let forged = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            aps.as_slice(),
            1,
            false,
        );
        {
            let mut clusters = [super::ClusterRef {
                endpoint: 1,
                cluster: &mut on_off,
            }];
            assert!(
                block_on(device.process_incoming(&indication(forged), &mut clusters)).is_none()
            );
        }
        assert!(
            !on_off.is_on(),
            "an unauthenticated On command must not switch the actuator"
        );
        assert!(device.mac().tx_history().is_empty());

        let genuine = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            aps.as_slice(),
            1,
            true,
        );
        {
            let mut clusters = [super::ClusterRef {
                endpoint: 1,
                cluster: &mut on_off,
            }];
            let _ = block_on(device.process_incoming(&indication(genuine), &mut clusters));
        }
        assert!(on_off.is_on(), "the NWK-secured On command is honoured");
    }

    #[test]
    fn aps_security_does_not_substitute_for_nwk_security_once_joined() {
        // A Trust Center Transport-Key protected only by the APS key-transport
        // key is the frame a *rejoining* device waits for. Once joined and
        // authenticated, an NWK-unsecured copy must not reach APS at all
        // (R22 §4.3.1.2): it must neither install a key nor
        // advance a durable APS replay floor.
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let state_before = store.load().unwrap();
        let mut replay_before = heapless::Vec::<_, 16>::new();
        store
            .visit_replay_counters(&mut |replay| {
                let _ = replay_before.push(replay);
            })
            .unwrap();

        let frame = trust_center_rejoin_transport_key(ShortAddress(OUR_SHORT), [0x9A; 16], 5);
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut [],
                &mut store
            )),
            Ok(None)
        ));

        let security = device.bdb().zdo().nwk().security();
        let active = security.active_key().expect("network key stays active");
        assert_eq!((active.seq_number, active.key), (KEY_SEQUENCE, NETWORK_KEY));
        assert!(security.key_by_seq(5).is_none());
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(store.load().unwrap(), state_before);
        let mut replay_after = heapless::Vec::<_, 16>::new();
        store
            .visit_replay_counters(&mut |replay| {
                let _ = replay_after.push(replay);
            })
            .unwrap();
        assert_eq!(replay_after, replay_before, "no replay floor may move");
    }

    #[cfg(feature = "router")]
    #[test]
    fn router_does_not_relay_an_unsecured_nwk_unicast() {
        let mut device = resumed_router();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(NEIGHBOUR, [9u8; 8]);
        let forged = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            NEIGHBOUR,
            &[0xAA, 0xBB],
            11,
            false,
        );
        assert!(block_on(device.process_incoming(&indication(forged), &mut [])).is_none());
        assert!(
            device.mac().tx_history().is_empty(),
            "an unsecured unicast must not be relayed and re-secured with our key"
        );

        // The same frame protected with the network key is still relayed.
        let genuine = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            NEIGHBOUR,
            &[0xAA, 0xBB],
            11,
            true,
        );
        assert!(block_on(device.process_incoming(&indication(genuine), &mut [])).is_none());
        assert_eq!(device.mac().tx_history().len(), 1);
    }

    /// Build the NWK frame a coordinator would put on air, secured with the
    /// restored network key exactly like `nlde_data_request` does.
    fn nwk_frame(
        frame_type: zigbee_nwk::frames::NwkFrameType,
        dst: ShortAddress,
        payload: &[u8],
        frame_counter: u32,
        secured: bool,
    ) -> zigbee_mac::MacFrame {
        nwk_frame_from(
            frame_type,
            COORDINATOR,
            COORDINATOR_IEEE,
            dst,
            payload,
            frame_counter,
            secured,
        )
    }

    /// Build an authenticated NWK data frame whose destination identity
    /// conflicts with this device's short address.
    fn local_address_conflict_frame(frame_counter: u32) -> zigbee_mac::MacFrame {
        use zigbee_nwk::frames::{NwkFrameControl, NwkHeader};
        use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: zigbee_nwk::frames::NwkFrameType::Data as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: true,
                source_route: false,
                dst_ieee_present: true,
                src_ieee_present: false,
                end_device_initiator: false,
            },
            dst_addr: ShortAddress(OUR_SHORT),
            src_addr: COORDINATOR,
            radius: 1,
            seq_number: frame_counter as u8,
            dst_ieee: Some([0xA5; 8]),
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };
        let security = NwkSecurityHeader {
            security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter,
            source_address: COORDINATOR_IEEE,
            key_seq_number: KEY_SEQUENCE,
        };
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security_len = security.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_len;
        let ciphertext = NwkSecurity::new()
            .encrypt(&frame[..aad_len], &[0xA5], &NETWORK_KEY, &security)
            .expect("test frame encrypts");
        frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        frame[header_len] &= !0x07;
        zigbee_mac::MacFrame::from_slice(&frame[..aad_len + ciphertext.len()])
            .expect("test frame fits")
    }

    /// The same frame, originated by an explicit device rather than by the
    /// coordinator — a Link Status, say, which describes its sender's own
    /// links and can only come from a neighbour.
    #[allow(clippy::too_many_arguments)]
    fn nwk_frame_from(
        frame_type: zigbee_nwk::frames::NwkFrameType,
        src: ShortAddress,
        src_ieee: [u8; 8],
        dst: ShortAddress,
        payload: &[u8],
        frame_counter: u32,
        secured: bool,
    ) -> zigbee_mac::MacFrame {
        use zigbee_nwk::frames::{NwkFrameControl, NwkHeader};
        use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: frame_type as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: secured,
                source_route: false,
                dst_ieee_present: false,
                src_ieee_present: false,
                end_device_initiator: false,
            },
            dst_addr: dst,
            src_addr: src,
            radius: 5,
            seq_number: frame_counter as u8,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };

        let mut buf = [0u8; 128];
        let hdr_len = header.serialize(&mut buf);
        let total = if secured {
            let sec_hdr = NwkSecurityHeader {
                security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
                frame_counter,
                source_address: src_ieee,
                key_seq_number: KEY_SEQUENCE,
            };
            let sec_len = sec_hdr.serialize(&mut buf[hdr_len..]);
            let aad_len = hdr_len + sec_len;
            let ciphertext = NwkSecurity::new()
                .encrypt(&buf[..aad_len], payload, &NETWORK_KEY, &sec_hdr)
                .expect("test frame encrypts");
            buf[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
            // Zigbee transmits zero in the OTA security-level bits.
            buf[hdr_len] &= !0x07;
            aad_len + ciphertext.len()
        } else {
            buf[hdr_len..hdr_len + payload.len()].copy_from_slice(payload);
            hdr_len + payload.len()
        };

        zigbee_mac::MacFrame::from_slice(&buf[..total]).expect("frame fits")
    }

    #[test]
    fn device_announced_requires_authenticated_matching_origin_after_replay_barrier() {
        use zigbee_nwk::frames::NwkFrameType;
        const PEER: ShortAddress = ShortAddress(0x1735);
        const PEER_IEEE: [u8; 8] = [0x81; 8];
        for case in 0..6 {
            let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
            let mut store = FailingReplayStore::new();
            store.inner.store(&commissioned_state()).unwrap();
            block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
            store.fail_replay = case == 5;
            let mut aps = [0u8; 20];
            // APS data on ZDO endpoint/profile, no ACK.
            aps[2..4].copy_from_slice(&zigbee_zdo::DEVICE_ANNCE.to_le_bytes());
            aps[7] = 1;
            aps[8] = 1; // ZDP transaction sequence
            aps[9..11].copy_from_slice(&PEER.0.to_le_bytes());
            aps[11..19].copy_from_slice(&PEER_IEEE);
            aps[19] = 0x8E;
            if case == 3 {
                aps[4] = 4; // non-ZDO profile
            }
            let length = if case == 2 { 19 } else { 20 };
            let source = if case == 4 {
                ShortAddress(0x1736)
            } else {
                PEER
            };
            let frame = nwk_frame_from(
                NwkFrameType::Data,
                source,
                // The NWK security origin is our relay, not PEER_IEEE.
                COORDINATOR_IEEE,
                ShortAddress(OUR_SHORT),
                &aps[..length],
                100,
                case != 1,
            );
            let result = block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut [],
                &mut store,
            ));
            match case {
                // Case 5: the NWK replay floor is RAM-only, so a failing
                // replay store neither blocks nor sees the announcement.
                0 | 5 => assert!(
                    matches!(
                        result,
                        Ok(Some(crate::event_loop::StackEvent::DeviceAnnounced {
                            address: PEER_IEEE,
                            short_address: PEER,
                            capabilities: 0x8E,
                        }))
                    ),
                    "case={case} result={result:?}"
                ),
                _ => assert!(matches!(result, Ok(None))),
            }
            assert_eq!(store.replay_calls, 0, "case={case}");
        }
    }

    fn network_update_command(new_pan_id: u16, update_id: u8) -> [u8; 13] {
        use zigbee_nwk::frames::{NwkCommandId, PanIdUpdate};

        let mut payload = [0u8; 13];
        payload[0] = NwkCommandId::NetworkUpdate as u8;
        PanIdUpdate {
            epid: [1; 8],
            update_id,
            new_pan_id: zigbee_types::PanId(new_pan_id),
        }
        .serialize(&mut payload[1..])
        .expect("PAN identifier update fits");
        payload
    }

    fn secured_rejoin_response(
        frame_counter: u32,
        new_address: ShortAddress,
        status: u8,
    ) -> zigbee_mac::MacFrame {
        use zigbee_nwk::frames::{NwkFrameControl, NwkFrameType, NwkHeader};
        use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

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
            dst_addr: ShortAddress(OUR_SHORT),
            src_addr: COORDINATOR,
            radius: 1,
            seq_number: frame_counter as u8,
            dst_ieee: Some(IEEE_ADDRESS),
            src_ieee: Some(COORDINATOR_IEEE),
            multicast_control: None,
            source_route: None,
        };
        let security = NwkSecurityHeader {
            security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter,
            source_address: COORDINATOR_IEEE,
            key_seq_number: KEY_SEQUENCE,
        };
        let plaintext = [
            zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
            new_address.0 as u8,
            (new_address.0 >> 8) as u8,
            status,
        ];
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security_len = security.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_len;
        let ciphertext = NwkSecurity::new()
            .encrypt(&frame[..aad_len], &plaintext, &NETWORK_KEY, &security)
            .unwrap();
        frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        frame[header_len] &= !0x07;
        zigbee_mac::MacFrame::from_slice(&frame[..aad_len + ciphertext.len()]).unwrap()
    }

    fn unsecured_rejoin_response(
        current_address: ShortAddress,
        new_address: ShortAddress,
    ) -> zigbee_mac::MacFrame {
        use zigbee_nwk::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};

        let header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Command as u8,
                protocol_version: 2,
                discover_route: 0,
                multicast: false,
                security: false,
                source_route: false,
                dst_ieee_present: true,
                src_ieee_present: true,
                end_device_initiator: false,
            },
            dst_addr: current_address,
            src_addr: COORDINATOR,
            radius: 1,
            seq_number: 0x43,
            dst_ieee: Some(IEEE_ADDRESS),
            src_ieee: Some(COORDINATOR_IEEE),
            multicast_control: None,
            source_route: None,
        };
        let payload = [
            NwkCommandId::RejoinResponse as u8,
            new_address.0 as u8,
            (new_address.0 >> 8) as u8,
            0,
        ];
        let mut frame = [0u8; 64];
        let header_len = header.serialize(&mut frame);
        frame[header_len..header_len + payload.len()].copy_from_slice(&payload);
        zigbee_mac::MacFrame::from_slice(&frame[..header_len + payload.len()]).unwrap()
    }

    fn trust_center_rejoin_transport_key(
        destination: ShortAddress,
        network_key: [u8; 16],
        key_sequence: u8,
    ) -> zigbee_mac::MacFrame {
        trust_center_rejoin_transport_key_with_link_key(
            destination,
            network_key,
            key_sequence,
            [4; 16],
        )
    }

    /// An APS Transport-Key carrying a standard network key, secured with
    /// the key-transport key derived from `link_key`.
    fn network_transport_key_aps_payload(
        network_key: [u8; 16],
        key_sequence: u8,
        link_key: [u8; 16],
        frame_counter: u32,
    ) -> ([u8; 96], usize) {
        network_transport_key_aps_payload_from(
            network_key,
            key_sequence,
            link_key,
            frame_counter,
            COORDINATOR_IEEE,
        )
    }

    /// [`network_transport_key_aps_payload`] from the Trust Center
    /// `tc_ieee` (descriptor source and APS auxiliary-header source).
    fn network_transport_key_aps_payload_from(
        network_key: [u8; 16],
        key_sequence: u8,
        link_key: [u8; 16],
        frame_counter: u32,
        tc_ieee: [u8; 8],
    ) -> ([u8; 96], usize) {
        use zigbee_aps::frames::{
            ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
        };
        use zigbee_aps::security::{
            ApsSecurity, ApsSecurityHeader, KEY_ID_KEY_TRANSPORT, SEC_LEVEL_ENC_MIC_32,
            derive_key_transport_key,
        };

        let mut command = [0u8; 35];
        command[0] = ApsCommandId::TransportKey as u8;
        command[1] = 0x01;
        command[2..18].copy_from_slice(&network_key);
        command[18] = key_sequence;
        command[19..27].copy_from_slice(&IEEE_ADDRESS);
        command[27..35].copy_from_slice(&tc_ieee);

        let aps_header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Command as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                security: true,
                ..Default::default()
            },
            aps_counter: 0x31,
            ..Default::default()
        };
        let aps_security = ApsSecurityHeader {
            security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
            frame_counter,
            source_address: Some(tc_ieee),
            key_seq_number: None,
        };
        let mut aps = [0u8; 96];
        let aps_header_len = aps_header.serialize(&mut aps);
        let aps_security_len = aps_security.serialize(&mut aps[aps_header_len..]);
        let aps_aad_len = aps_header_len + aps_security_len;
        let mut authenticated_header = [0u8; 16];
        authenticated_header[..aps_aad_len].copy_from_slice(&aps[..aps_aad_len]);
        authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
        let encrypted = ApsSecurity::new()
            .encrypt(
                &authenticated_header[..aps_aad_len],
                &command,
                &derive_key_transport_key(&link_key),
                &aps_security,
            )
            .unwrap();
        aps[aps_aad_len..aps_aad_len + encrypted.len()].copy_from_slice(&encrypted);
        (aps, aps_aad_len + encrypted.len())
    }

    fn trust_center_rejoin_transport_key_with_link_key(
        destination: ShortAddress,
        network_key: [u8; 16],
        key_sequence: u8,
        link_key: [u8; 16],
    ) -> zigbee_mac::MacFrame {
        use zigbee_nwk::frames::{NwkFrameControl, NwkFrameType, NwkHeader};

        let (aps, aps_len) =
            network_transport_key_aps_payload(network_key, key_sequence, link_key, 7);

        let nwk_header = NwkHeader {
            frame_control: NwkFrameControl {
                frame_type: NwkFrameType::Data as u8,
                protocol_version: 2,
                security: false,
                ..Default::default()
            },
            dst_addr: destination,
            src_addr: COORDINATOR,
            radius: 5,
            seq_number: 0x32,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };
        let mut frame = [0u8; 128];
        let nwk_header_len = nwk_header.serialize(&mut frame);
        frame[nwk_header_len..nwk_header_len + aps_len].copy_from_slice(&aps[..aps_len]);
        zigbee_mac::MacFrame::from_slice(&frame[..nwk_header_len + aps_len]).unwrap()
    }

    fn rejoin_beacon() -> zigbee_mac::primitives::PanDescriptor {
        zigbee_mac::primitives::PanDescriptor {
            channel: 15,
            coord_address: zigbee_types::MacAddress::Short(
                zigbee_types::PanId(0x1234),
                COORDINATOR,
            ),
            superframe_spec: zigbee_mac::primitives::SuperframeSpec {
                beacon_order: 15,
                superframe_order: 15,
                final_cap_slot: 15,
                battery_life_ext: false,
                pan_coordinator: true,
                association_permit: false,
            },
            lqi: 250,
            security_use: false,
            zigbee_beacon: zigbee_mac::primitives::ZigbeeBeaconPayload {
                protocol_id: 0,
                stack_profile: 2,
                protocol_version: 2,
                router_capacity: true,
                device_depth: 0,
                end_device_capacity: true,
                extended_pan_id: [1; 8],
                tx_offset: [0xFF; 3],
                update_id: 0,
            },
        }
    }

    fn rejoin_indication(
        payload: zigbee_mac::MacFrame,
        destination: ShortAddress,
    ) -> zigbee_mac::McpsDataIndication {
        zigbee_mac::McpsDataIndication {
            src_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), COORDINATOR),
            dst_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), destination),
            lqi: 250,
            payload,
            security_use: true,
        }
    }

    fn indication(payload: zigbee_mac::MacFrame) -> zigbee_mac::McpsDataIndication {
        zigbee_mac::McpsDataIndication {
            src_address: zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), COORDINATOR),
            dst_address: zigbee_types::MacAddress::Short(
                zigbee_types::PanId(0x1234),
                ShortAddress(OUR_SHORT),
            ),
            lqi: 200,
            payload,
            security_use: false,
        }
    }

    /// The same indication, but transmitted by `previous_hop` rather than
    /// directly by the NWK source.
    #[cfg(feature = "router")]
    fn indication_from(
        payload: zigbee_mac::MacFrame,
        previous_hop: ShortAddress,
    ) -> zigbee_mac::McpsDataIndication {
        let mut indication = indication(payload);
        indication.src_address =
            zigbee_types::MacAddress::Short(zigbee_types::PanId(0x1234), previous_hop);
        indication
    }

    fn aps_unicast_payload(
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        profile_id: u16,
        aps_counter: u8,
        payload: &[u8],
    ) -> heapless::Vec<u8, 128> {
        let header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: true,
                extended_header: false,
            },
            dst_endpoint: Some(dst_endpoint),
            group_address: None,
            cluster_id: Some(cluster_id),
            profile_id: Some(profile_id),
            src_endpoint: Some(src_endpoint),
            aps_counter,
            extended_header: None,
        };
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        frame[header_len..header_len + payload.len()].copy_from_slice(payload);
        heapless::Vec::from_slice(&frame[..header_len + payload.len()]).unwrap()
    }

    /// An APS data frame from the Trust Center secured with its link key, so
    /// that accepting it requires a durable APS replay floor.
    #[cfg(feature = "router")]
    #[allow(clippy::too_many_arguments)]
    fn tclk_secured_unicast_payload(
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        profile_id: u16,
        aps_counter: u8,
        frame_counter: u32,
        payload: &[u8],
    ) -> heapless::Vec<u8, 128> {
        use zigbee_aps::security::{
            ApsSecurity, ApsSecurityHeader, KEY_ID_DATA_KEY, SEC_LEVEL_ENC_MIC_32,
        };

        let header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: true,
                ack_request: true,
                extended_header: false,
            },
            dst_endpoint: Some(dst_endpoint),
            group_address: None,
            cluster_id: Some(cluster_id),
            profile_id: Some(profile_id),
            src_endpoint: Some(src_endpoint),
            aps_counter,
            extended_header: None,
        };
        let security_header = ApsSecurityHeader {
            security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
            frame_counter,
            source_address: Some(COORDINATOR_IEEE),
            key_seq_number: None,
        };
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security_len = security_header.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_len;
        let mut aad = [0u8; 32];
        aad[..aad_len].copy_from_slice(&frame[..aad_len]);
        aad[header_len] |= SEC_LEVEL_ENC_MIC_32;
        let encrypted = ApsSecurity::new()
            .encrypt(&aad[..aad_len], payload, &[4; 16], &security_header)
            .expect("APS data encrypts");
        frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
        heapless::Vec::from_slice(&frame[..aad_len + encrypted.len()]).unwrap()
    }

    fn decrypt_outbound_nwk_payload(frame: &zigbee_mac::MacFrame) -> heapless::Vec<u8, 128> {
        let bytes = frame.as_slice();
        let (header, header_len) =
            zigbee_nwk::frames::NwkHeader::parse(bytes).expect("outbound NWK frame parses");
        assert!(header.frame_control.security);
        let (security, security_len) =
            zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[header_len..])
                .expect("outbound NWK security header parses");
        let aad_len = header_len + security_len;
        let mut aad = [0u8; 64];
        aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
        aad[header_len] = (aad[header_len] & !0x07) | 0x05;
        zigbee_nwk::security::NwkSecurity::new()
            .decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &security)
            .expect("outbound NWK frame authenticates")
    }

    fn tc_remove_device_aps_payload(
        target: [u8; 8],
        aps_counter: u8,
        frame_counter: u32,
    ) -> ([u8; 64], usize) {
        use zigbee_aps::frames::{
            ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
        };
        use zigbee_aps::security::{
            ApsSecurity, ApsSecurityHeader, KEY_ID_DATA_KEY, SEC_LEVEL_ENC_MIC_32,
        };

        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Command as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: true,
                ack_request: true,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter,
            extended_header: None,
        };
        let security_header = ApsSecurityHeader {
            security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
            frame_counter,
            source_address: Some(COORDINATOR_IEEE),
            key_seq_number: None,
        };
        let mut frame = [0u8; 64];
        let header_len = header.serialize(&mut frame);
        let security_len = security_header.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_len;
        let mut aad = [0u8; 16];
        aad[..aad_len].copy_from_slice(&frame[..aad_len]);
        aad[header_len] |= SEC_LEVEL_ENC_MIC_32;
        let mut command = [0u8; 9];
        command[0] = ApsCommandId::RemoveDevice as u8;
        command[1..].copy_from_slice(&target);
        let encrypted = ApsSecurity::new()
            .encrypt(&aad[..aad_len], &command, &[4; 16], &security_header)
            .expect("Remove-Device encrypts");
        frame[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
        (frame, aad_len + encrypted.len())
    }

    fn leave_command(rejoin: bool) -> [u8; 2] {
        [
            zigbee_nwk::frames::NwkCommandId::Leave as u8,
            zigbee_nwk::frames::LeaveCommand {
                remove_children: false,
                request: true,
                rejoin,
            }
            .serialize(),
        ]
    }

    /// A parent leaving of its own accord (`request = false`), which the NWK
    /// layer surfaces as [`NwkCommandOutcome::ParentLeft`] rather than a
    /// requested leave.
    fn parent_leave_command() -> [u8; 2] {
        [
            zigbee_nwk::frames::NwkCommandId::Leave as u8,
            zigbee_nwk::frames::LeaveCommand {
                remove_children: false,
                request: false,
                rejoin: false,
            }
            .serialize(),
        ]
    }

    fn mgmt_leave_aps_payload(remove_children: bool, rejoin: bool) -> ([u8; 32], usize) {
        let header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Data as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: Some(0),
            group_address: None,
            cluster_id: Some(zigbee_zdo::MGMT_LEAVE_REQ),
            profile_id: Some(zigbee_zdo::ZDP_PROFILE_ID),
            src_endpoint: Some(0),
            aps_counter: 1,
            extended_header: None,
        };
        let mut payload = [0u8; 32];
        let header_len = header.serialize(&mut payload);
        payload[header_len] = 0x42;
        payload[header_len + 9] = (u8::from(remove_children) << 6) | (u8::from(rejoin) << 7);
        (payload, header_len + 10)
    }

    #[test]
    fn secured_mgmt_leave_clears_persisted_credentials() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
        let _ = device.remote_reporting.record(1, 0x0402);
        assert_eq!(device.remote_reporting_cluster_count(1), 1);
        let preserved = store.load().unwrap().unwrap();

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
        assert!(!device.is_joined());
        let reset = store.load().unwrap().unwrap();
        assert!(!reset.commissioned);
        assert_eq!(reset.ieee_address, [0; 8]);
        assert_eq!(reset.network_key, [0; 16]);
        assert_eq!(reset.trust_center_link_key, [0; 16]);
        assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
        assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
    }

    /// A Leave without rejoin forgets the Trust Center, so the next
    /// network's Trust Center (another IEEE) can hand over its key. The old
    /// address used to survive the Leave: every Transport-Key from the new
    /// Trust Center was rejected as unauthenticated until a reboot (EK2703A
    /// Router removed from one network and joined to another).
    #[test]
    fn mgmt_leave_without_rejoin_accepts_another_trust_center() {
        const OTHER_TC: [u8; 8] = [0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11, 0x00];
        const OTHER_KEY: [u8; 16] = [0xC3; 16];
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        assert_eq!(
            device.bdb().zdo().aps().aib().aps_trust_center_address,
            COORDINATOR_IEEE
        );

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(false, false);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
        let aib = device.bdb().zdo().aps().aib();
        assert_eq!(aib.aps_trust_center_address, [0; 8]);
        assert!(!aib.aps_designated_coordinator);

        // Another network's Trust Center sends the network key, protected
        // with the global link key, as during a join.
        let link_key = *device.bdb().zdo().aps().security().default_tc_link_key();
        let (aps, aps_len) =
            network_transport_key_aps_payload_from(OTHER_KEY, 3, link_key, 9, OTHER_TC);
        let mut decrypted = zigbee_aps::apsde::ApsFrameBuffer::new();
        let _ = device.bdb.zdo_mut().aps_mut().process_incoming_aps_frame(
            &aps[..aps_len],
            ShortAddress::COORDINATOR,
            ShortAddress(OUR_SHORT),
            200,
            zigbee_aps::apsde::IncomingNwkSecurity::new(false, None),
            &mut decrypted,
        );
        let active = device.bdb().zdo().aps().nwk().security().active_key();
        assert_eq!(active.map(|k| (k.key, k.seq_number)), Some((OTHER_KEY, 3)));
        assert_eq!(
            device.bdb().zdo().aps().aib().aps_trust_center_address,
            OTHER_TC
        );
    }

    #[test]
    fn trust_center_remove_device_commits_reset_before_ack_and_leave() {
        const APS_COUNTER: u8 = 0x47;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let preserved = store.load().unwrap().unwrap();

        let (aps_payload, aps_len) = tc_remove_device_aps_payload(IEEE_ADDRESS, APS_COUNTER, 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store_deferred_reset(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::LeaveRequested)
        ));
        assert!(!device.is_joined());
        assert!(!device.bdb().is_on_network());
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
        let reset = store.load().unwrap().unwrap();
        assert!(!reset.commissioned);
        assert_eq!(reset.network_key, [0; 16]);
        assert_eq!(reset.trust_center_link_key, [0; 16]);
        assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
        assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);

        let history = device.mac().tx_history();
        assert_eq!(history.len(), 2, "APS ACK must precede the NWK Leave");
        let ack = decrypt_outbound_nwk_payload(&history[0].payload);
        let (ack_header, _) = zigbee_aps::frames::ApsHeader::parse(&ack).expect("APS ACK parses");
        assert_eq!(
            zigbee_aps::frames::ApsFrameType::from_u8(ack_header.frame_control.frame_type),
            Some(zigbee_aps::frames::ApsFrameType::Ack)
        );
        assert_eq!(ack_header.aps_counter, APS_COUNTER);

        let leave = decrypt_outbound_nwk_payload(&history[1].payload);
        assert_eq!(leave[0], zigbee_nwk::frames::NwkCommandId::Leave as u8);
        let leave = zigbee_nwk::frames::LeaveCommand::parse(&leave[1..]).unwrap();
        assert!(!leave.request);
        assert!(!leave.rejoin);
    }

    #[test]
    fn trust_center_remove_device_sends_nothing_when_reset_persistence_fails() {
        const APS_COUNTER: u8 = 0x48;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        store.fail_factory_new = true;

        let (aps_payload, aps_len) = tc_remove_device_aps_payload(IEEE_ADDRESS, APS_COUNTER, 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        assert!(matches!(
            block_on(device.process_incoming_with_security_store_deferred_reset(
                &indication(frame),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));

        assert!(device.mac().tx_history().is_empty());
        assert!(device.is_joined());
        assert!(store.load().unwrap().unwrap().commissioned);
    }

    #[test]
    fn deferred_mgmt_leave_commits_reset_before_response() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let preserved = store.load().unwrap().unwrap();

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store_deferred_reset(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(event, Some(crate::event_loop::StackEvent::Left)));
        assert!(!device.is_joined());
        let reset = store.load().unwrap().unwrap();
        assert!(!reset.commissioned);
        assert_eq!(reset.network_key, [0; 16]);
        assert_eq!(reset.trust_center_link_key, [0; 16]);
        assert_eq!(reset.global_counter_limit, preserved.global_counter_limit);
        assert_eq!(reset.tclk_counter_limit, preserved.tclk_counter_limit);
        assert_eq!(device.bdb().zdo().diagnostics().response_successes, 1);
    }

    #[test]
    fn deferred_mgmt_leave_sends_no_response_when_reset_persistence_fails() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = FailingReplayStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        store.fail_factory_new = true;

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, false);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        assert!(matches!(
            block_on(device.process_incoming_with_security_store_deferred_reset(
                &indication(frame),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));

        assert!(device.mac().tx_history().is_empty());
        assert!(device.is_joined());
        assert!(store.load().unwrap().unwrap().commissioned);
    }

    #[test]
    fn secured_mgmt_leave_rejoin_flag_requests_secure_rejoin() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert!(!device.is_joined());
        assert!(device.secure_rejoin_pending());
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.commissioned);
        assert!(persisted.rejoin_pending);
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 1);
    }

    /// A parent can age out a new child and send NWK Leave(rejoin) before the
    /// initial commissioning committed (seen on hardware with a Silabs parent
    /// while the unique-TCLK exchange was still running). There is no
    /// commissioned network to rejoin: the join is abandoned as a failed
    /// commissioning instead of failing persistence.
    #[test]
    fn leave_with_rejoin_before_commissioning_committed_abandons_the_join() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let mut store = RamSecurityStateStore::new();
        let mut uncommitted = commissioned_state();
        uncommitted.commissioned = false;
        store.store(&uncommitted).unwrap();
        let counter_before = device.bdb().zdo().nwk().nib().outgoing_frame_counter;
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(true),
            1,
            true,
        );

        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::CommissioningComplete { success: false })
        ));
        assert!(!device.is_joined());
        assert!(!device.secure_rejoin_pending());
        assert!(device.bdb().zdo().nwk().security().active_key().is_none());
        assert!(device.bdb().zdo().nwk().nib().outgoing_frame_counter >= counter_before);
        let persisted = store.load().unwrap().unwrap();
        assert!(!persisted.commissioned);
        assert!(!persisted.rejoin_pending);
        assert!(persisted.global_counter_limit >= uncommitted.global_counter_limit);
    }

    #[test]
    fn failed_leave_notification_still_clears_local_security_state() {
        let mut device = resumed_device(DeviceType::EndDevice);
        device.mac_mut().set_tx_failures(1);

        block_on(device.leave()).unwrap();

        assert!(!device.is_joined());
        assert!(device.bdb().zdo().nwk().security().active_key().is_none());
        assert_eq!(device.bdb().zdo().aps().security().key_count(), 0);
    }

    #[test]
    fn secured_parent_leave_still_drives_rejoin_through_the_shared_nwk_path() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(true),
            1,
            true,
        );

        let event = block_on(device.process_incoming(&indication(frame), &mut []));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert!(!device.is_joined());
        assert!(device.secure_rejoin_pending());
        assert_eq!(
            device.nwk_rx_security_stats().decrypt_successes,
            1,
            "the shared NWK path owns decryption and counter commits"
        );
    }

    #[test]
    fn secured_leave_without_rejoin_reports_a_leave_request() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(false),
            1,
            true,
        );

        let event = block_on(device.process_incoming(&indication(frame), &mut []));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::LeaveRequested)
        ));
        assert!(!device.is_joined());
        assert!(!device.secure_rejoin_pending());
    }

    /// Group-addressed APS data frame (`delivery mode = group`) carrying a
    /// ZCL Identify command with default responses enabled.
    fn group_identify_frame(
        group: u16,
        aps_counter: u8,
        frame_counter: u32,
    ) -> zigbee_mac::MacFrame {
        let [glo, ghi] = group.to_le_bytes();
        let payload = [
            0x0C, // APS FC: data frame, group delivery
            glo,
            ghi,
            0x03,
            0x00, // Identify cluster
            0x04,
            0x01, // HA profile
            0x01, // source endpoint
            aps_counter,
            0x01, // ZCL FC: cluster-specific, client→server, DR enabled
            0x42, // ZCL sequence
            0x00, // Identify
            0x05,
            0x00, // IdentifyTime = 5 s
        ];
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(0xFFFF),
            &payload,
            frame_counter,
            true,
        )
    }

    fn identify_time(
        device: &ZigbeeDevice<MockMac>,
        endpoint: u8,
    ) -> Option<zigbee_zcl::data_types::ZclValue> {
        let clusters: [crate::ClusterRef<'_>; 0] = [];
        device
            .with_cluster(endpoint, crate::ClusterId::IDENTIFY, &clusters, |cluster| {
                cluster
                    .attributes()
                    .get(zigbee_zcl::AttributeId(0x0000))
                    .cloned()
            })
            .flatten()
    }

    const REPORT_TEST_CLUSTER: u16 = 0xFC10;

    /// Four 30-character string attributes, each configured to report on
    /// change: 34 bytes per record, so at most two fit one APS payload.
    fn wide_report_store(
        device: &mut ZigbeeDevice<MockMac>,
    ) -> zigbee_zcl::attribute::AttributeStore<4> {
        use zigbee_zcl::attribute::{AttributeAccess, AttributeDefinition, AttributeStore};
        use zigbee_zcl::data_types::{ZclDataType, ZclValue};
        use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};

        let mut store = AttributeStore::new();
        for id in 0..4u16 {
            let mut text = heapless::Vec::new();
            for n in 0..30u8 {
                text.push(b'a' + (n + id as u8) % 26).unwrap();
            }
            store
                .register(
                    AttributeDefinition {
                        id: zigbee_zcl::AttributeId(id),
                        data_type: ZclDataType::CharString,
                        access: AttributeAccess::ReadOnly,
                        name: "wide",
                    },
                    ZclValue::CharString(text),
                )
                .unwrap();
            device
                .reporting
                .configure_for_cluster(
                    1,
                    REPORT_TEST_CLUSTER,
                    ReportingConfig {
                        direction: ReportDirection::Send,
                        attribute_id: zigbee_zcl::AttributeId(id),
                        data_type: ZclDataType::CharString,
                        min_interval: 0,
                        max_interval: 0,
                        reportable_change: None,
                    },
                )
                .unwrap();
        }
        store
    }

    /// Due reports larger than one frame are split into several whole-record
    /// Report Attributes frames instead of being truncated or dropped.
    #[test]
    fn wide_reports_split_across_frames() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let store = wide_report_store(&mut device);

        assert!(block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));
        let history = device.mac().tx_history();
        assert_eq!(history.len(), 2, "four 34-byte records need two frames");
        assert!(history.iter().all(|tx| tx.payload_len <= 127));

        // Everything was sent, so nothing is due until a value changes.
        device.mac_mut().clear_tx_history();
        assert!(!block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));
        assert!(device.mac().tx_history().is_empty());
    }

    /// A report that APS never accepted stays pending instead of being marked
    /// as reported and lost until the value changes again.
    #[test]
    fn failed_report_send_keeps_records_pending() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let store = wide_report_store(&mut device);

        device.mac_mut().set_tx_failures(u32::MAX);
        assert!(!block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));

        device.mac_mut().set_tx_failures(0);
        device.mac_mut().clear_tx_history();
        assert!(block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));
        assert_eq!(device.mac().tx_history().len(), 2);
    }

    /// Reports follow the node's source bindings: a binding to the Trust
    /// Center goes to 0x0000, one to a known device goes to its short
    /// address, and a group binding is groupcast.
    #[test]
    fn reports_go_to_every_bound_destination() {
        use zigbee_aps::binding::BindingEntry;

        let mut device = resumed_device(DeviceType::EndDevice);
        let store = wide_report_store(&mut device);
        let tc = device.bdb().zdo().aps().aib().aps_trust_center_address;
        let peer = [0x42; 8];
        let zdo = device.bdb_mut().zdo_mut();
        zdo.nwk_mut().update_address_map(ShortAddress(0x1234), peer);
        let table = zdo.aps_mut().binding_table_mut();
        for entry in [
            BindingEntry::unicast(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, tc, 1),
            BindingEntry::unicast(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, peer, 3),
            BindingEntry::group(IEEE_ADDRESS, 1, REPORT_TEST_CLUSTER, 0x4321),
            BindingEntry::unicast(IEEE_ADDRESS, 1, 0x0006, peer, 3),
        ] {
            table.add(entry).unwrap();
        }

        assert!(block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));
        let mut dsts: heapless::Vec<u16, 8> = heapless::Vec::new();
        for tx in device.mac().tx_history() {
            let (header, _) = zigbee_nwk::frames::NwkHeader::parse(tx.payload.as_slice()).unwrap();
            if !dsts.contains(&header.dst_addr.0) {
                dsts.push(header.dst_addr.0).unwrap();
            }
        }
        dsts.sort_unstable();
        assert_eq!(dsts.len(), 3, "destinations: {dsts:?}");
        assert_eq!(dsts[..2], [0x0000, 0x1234]);
        assert!(dsts[2] >= 0xFFF8, "group binding is groupcast");
        assert_eq!(
            device.mac().tx_history().len(),
            6,
            "two frames per destination"
        );
    }

    /// Not being joined must not consume due reports.
    #[test]
    fn reports_are_not_consumed_while_not_joined() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        let store = wide_report_store(&mut device);
        assert!(!block_on(device.check_and_send_cluster_reports(
            1,
            REPORT_TEST_CLUSTER,
            &store
        )));
        assert!(device.mac().tx_history().is_empty());
        let mut due = heapless::Vec::new();
        device
            .reporting
            .check_and_collect_dyn(1, REPORT_TEST_CLUSTER, &store, &mut due);
        assert_eq!(due.len(), 4, "every record must still be due");
    }

    /// A group-addressed frame is delivered to every local endpoint that is a
    /// member of the group — and only those — and, being groupcast, elicits
    /// no Default Response.
    #[test]
    fn group_frames_fan_out_to_member_endpoints_without_responses() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::TEMPERATURE_SENSOR, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::IDENTIFY)
            })
            .endpoint(2, 0x0104, crate::DeviceId::THERMOSTAT, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::IDENTIFY)
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        {
            let aps = device.bdb_mut().zdo_mut().aps_mut();
            for (group, endpoint) in [(0x0007, 1), (0x0007, 2), (0x0008, 2)] {
                let confirm = aps.apsme_add_group(&zigbee_aps::apsme::ApsmeAddGroupRequest {
                    group_address: group,
                    endpoint,
                });
                assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
            }
        }
        let zero = Some(zigbee_zcl::data_types::ZclValue::U16(0));
        let five = Some(zigbee_zcl::data_types::ZclValue::U16(5));

        // Group 0x0008: endpoint 2 only.
        let event = block_on(
            device.process_incoming(&indication(group_identify_frame(0x0008, 1, 1)), &mut []),
        );
        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::CommandReceived { endpoint: 2, .. })
        ));
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), five);
        assert!(device.pending_responses.is_empty());

        // Group 0x0007: both member endpoints.
        device.reset_identify_clusters();
        let _ = block_on(
            device.process_incoming(&indication(group_identify_frame(0x0007, 2, 2)), &mut []),
        );
        assert_eq!(identify_time(&device, 1), five);
        assert_eq!(identify_time(&device, 2), five);
        assert!(device.pending_responses.is_empty());

        // Group 0x0009: no member endpoint, nothing is delivered.
        device.reset_identify_clusters();
        let event = block_on(
            device.process_incoming(&indication(group_identify_frame(0x0009, 3, 3)), &mut []),
        );
        assert!(event.is_none());
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), zero);
        assert!(device.pending_responses.is_empty());
    }

    /// An accepted unicast APS data frame marks inbound activity for a
    /// sleepy application's poll policy; a group frame, an APS
    /// acknowledgement and a replayed frame do not.
    #[test]
    fn only_accepted_unicast_aps_data_marks_inbound_activity() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::TEMPERATURE_SENSOR, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::IDENTIFY)
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let confirm = device.bdb_mut().zdo_mut().aps_mut().apsme_add_group(
            &zigbee_aps::apsme::ApsmeAddGroupRequest {
                group_address: 0x0007,
                endpoint: 1,
            },
        );
        assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
        assert!(!device.power_mut().take_inbound_unicast());

        let _ = block_on(
            device.process_incoming(&indication(group_identify_frame(0x0007, 1, 1)), &mut []),
        );
        assert!(!device.power_mut().take_inbound_unicast(), "group frame");

        // APS data acknowledgement of an unknown transaction.
        let ack = [0x02, 0x01, 0x03, 0x00, 0x04, 0x01, 0x01, 0x33];
        let _ = block_on(device.process_incoming(
            &indication(nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Data,
                ShortAddress(OUR_SHORT),
                &ack,
                2,
                true,
            )),
            &mut [],
        ));
        assert!(!device.power_mut().take_inbound_unicast(), "APS ACK");

        let identify = || {
            cluster_command_frame_from(
                (COORDINATOR, COORDINATOR_IEEE),
                1,
                crate::ClusterId::IDENTIFY.0,
                0x01, // Identify Query
                &[],
                0x44,
            )
        };
        let _ = block_on(device.process_incoming(&indication(identify()), &mut []));
        assert!(device.power_mut().take_inbound_unicast(), "unicast request");
        assert!(!device.power_mut().take_inbound_unicast(), "taken once");
        // The same frame again is a NWK replay.
        let _ = block_on(device.process_incoming(&indication(identify()), &mut []));
        assert!(!device.power_mut().take_inbound_unicast(), "replay");
    }

    /// Unicast Groups-cluster command to `endpoint` (APS unicast, ZCL
    /// cluster-specific client→server).
    #[cfg(feature = "groups")]
    fn groups_command_frame(
        endpoint: u8,
        command: u8,
        group: Option<u16>,
        aps_counter: u8,
        frame_counter: u32,
    ) -> zigbee_mac::MacFrame {
        let mut payload: heapless::Vec<u8, 32> = heapless::Vec::new();
        payload
            .extend_from_slice(&[
                0x00, // APS FC: data frame, unicast
                endpoint,
                0x04,
                0x00, // Groups cluster
                0x04,
                0x01, // HA profile
                0x01, // source endpoint
                aps_counter,
                0x01, // ZCL FC: cluster-specific, client→server
                aps_counter,
                command,
            ])
            .unwrap();
        if let Some(group) = group {
            payload.extend_from_slice(&group.to_le_bytes()).unwrap();
        }
        if command == zigbee_zcl::clusters::groups::CMD_ADD_GROUP.0 {
            payload.push(0x00).unwrap(); // empty group name
        }
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &payload,
            frame_counter,
            true,
        )
    }

    /// A unicast cluster-specific command to `endpoint` on `cluster`.
    #[cfg(feature = "groups")]
    fn cluster_command_frame(
        endpoint: u8,
        cluster: u16,
        command: u8,
        args: &[u8],
        counter: u8,
    ) -> zigbee_mac::MacFrame {
        cluster_command_frame_from(
            (COORDINATOR, COORDINATOR_IEEE),
            endpoint,
            cluster,
            command,
            args,
            counter,
        )
    }

    /// A unicast cluster-specific command from `source` (short, IEEE) to
    /// `endpoint` on `cluster`.
    fn cluster_command_frame_from(
        source: (ShortAddress, [u8; 8]),
        endpoint: u8,
        cluster: u16,
        command: u8,
        args: &[u8],
        counter: u8,
    ) -> zigbee_mac::MacFrame {
        let mut payload: heapless::Vec<u8, 32> = heapless::Vec::new();
        let [cluster_lo, cluster_hi] = cluster.to_le_bytes();
        payload
            .extend_from_slice(&[
                0x00, // APS FC: data frame, unicast
                endpoint, cluster_lo, cluster_hi, 0x04, 0x01, // HA profile
                0x01, // source endpoint
                counter, 0x01, // ZCL FC: cluster-specific, client→server
                counter, command,
            ])
            .unwrap();
        payload.extend_from_slice(args).unwrap();
        nwk_frame_from(
            zigbee_nwk::frames::NwkFrameType::Data,
            source.0,
            source.1,
            ShortAddress(OUR_SHORT),
            &payload,
            u32::from(counter),
            true,
        )
    }

    /// A Zone Enroll Response enrolls the IAS Zone only when it comes from
    /// the CIE written to `IAS_CIE_Address` (ZCL r8 §8.2.2.3.1).
    #[test]
    fn ias_zone_enrolls_only_on_a_response_from_its_cie() {
        use zigbee_zcl::clusters::ias_zone::{
            CMD_ZONE_ENROLL_RESPONSE, IasZoneCluster, ZONE_TYPE_CONTACT_SWITCH,
        };

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::IAS_ZONE, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::IAS_ZONE)
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let mut zone = IasZoneCluster::new(ZONE_TYPE_CONTACT_SWITCH);
        zone.set_cie_address(u64::from_le_bytes(COORDINATOR_IEEE));
        let enroll = |device: &mut ZigbeeDevice<MockMac>,
                      zone: &mut IasZoneCluster,
                      source: (ShortAddress, [u8; 8]),
                      counter: u8| {
            let mut clusters = [crate::ClusterRef {
                endpoint: 1,
                cluster: zone,
            }];
            let frame = cluster_command_frame_from(
                source,
                1,
                crate::ClusterId::IAS_ZONE.0,
                CMD_ZONE_ENROLL_RESPONSE.0,
                &[0x00, 0x07], // Success, ZoneID 7
                counter,
            );
            block_on(device.process_incoming(&indication(frame), &mut clusters));
        };

        // Another node of the network is not the CIE.
        enroll(&mut device, &mut zone, (ShortAddress(0x2345), [0x77; 8]), 1);
        assert!(!zone.is_enrolled(), "only the CIE may enroll the zone");

        enroll(&mut device, &mut zone, (COORDINATOR, COORDINATOR_IEEE), 2);
        assert!(zone.is_enrolled());
        assert_eq!(zone.get_zone_id(), 7);
    }

    /// Store Scene captures the endpoint's On/Off state and Recall Scene
    /// restores it, for a group the endpoint joined over ZCL; a group the
    /// endpoint is not a member of is refused (ZCL r8 §3.7.2.4).
    #[test]
    #[cfg(feature = "groups")]
    fn scenes_store_and_recall_the_endpoint_state_for_member_groups() {
        use zigbee_zcl::clusters::Cluster;
        use zigbee_zcl::clusters::groups::{CMD_ADD_GROUP, GroupsCluster};
        use zigbee_zcl::clusters::on_off::{ATTR_ON_OFF, CMD_OFF, CMD_ON, OnOffCluster};
        use zigbee_zcl::clusters::scenes::{CMD_RECALL_SCENE, CMD_STORE_SCENE, ScenesCluster};
        use zigbee_zcl::data_types::ZclValue;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
                endpoint
                    .cluster_server(crate::ClusterId::IDENTIFY)
                    .cluster_server(crate::ClusterId::GROUPS)
                    .cluster_server(crate::ClusterId::SCENES)
                    .cluster_server(crate::ClusterId::ON_OFF)
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let mut groups = GroupsCluster::new();
        let mut scenes = ScenesCluster::new();
        let mut on_off = OnOffCluster::new();
        let mut counter = 1u8;
        let mut send = |device: &mut ZigbeeDevice<MockMac>,
                        groups: &mut GroupsCluster,
                        scenes: &mut ScenesCluster,
                        on_off: &mut OnOffCluster,
                        cluster: u16,
                        command: u8,
                        args: &[u8]| {
            let mut clusters = [
                crate::ClusterRef {
                    endpoint: 1,
                    cluster: groups,
                },
                crate::ClusterRef {
                    endpoint: 1,
                    cluster: scenes,
                },
                crate::ClusterRef {
                    endpoint: 1,
                    cluster: on_off,
                },
            ];
            let frame = if cluster == crate::ClusterId::GROUPS.0 {
                groups_command_frame(1, command, Some(0x0010), counter, u32::from(counter))
            } else {
                cluster_command_frame(1, cluster, command, args, counter)
            };
            counter += 1;
            block_on(device.process_incoming(&indication(frame), &mut clusters));
        };
        let on = |cluster: &OnOffCluster| cluster.attributes().get(ATTR_ON_OFF).cloned();
        let scenes_id = crate::ClusterId::SCENES.0;
        let on_off_id = crate::ClusterId::ON_OFF.0;

        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            crate::ClusterId::GROUPS.0,
            CMD_ADD_GROUP.0,
            &[],
        );
        assert_eq!(device.bdb.zdo().aps().group_member_endpoints(0x0010), &[1]);

        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            on_off_id,
            CMD_ON.0,
            &[],
        );
        assert_eq!(on(&on_off), Some(ZclValue::Bool(true)));
        // Store scene 3 of group 0x0010 while on.
        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            scenes_id,
            CMD_STORE_SCENE.0,
            &[0x10, 0x00, 0x03],
        );
        assert_eq!(scenes.scene_count(), 1);

        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            on_off_id,
            CMD_OFF.0,
            &[],
        );
        assert_eq!(on(&on_off), Some(ZclValue::Bool(false)));
        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            scenes_id,
            CMD_RECALL_SCENE.0,
            &[0x10, 0x00, 0x03],
        );
        assert_eq!(
            on(&on_off),
            Some(ZclValue::Bool(true)),
            "Recall Scene restores the stored On/Off state"
        );

        // Group 0x0011 has no member endpoint here: nothing is stored.
        send(
            &mut device,
            &mut groups,
            &mut scenes,
            &mut on_off,
            scenes_id,
            CMD_STORE_SCENE.0,
            &[0x11, 0x00, 0x04],
        );
        assert_eq!(scenes.scene_count(), 1);
    }

    /// End to end: Add Group received over ZCL puts the endpoint into the
    /// APS group table, so APS stops dropping that group and the runtime
    /// fans the frame out to the member endpoint only; Remove Group and
    /// Remove All Groups take it out again.
    #[test]
    #[cfg(feature = "groups")]
    fn zcl_group_membership_drives_aps_group_delivery() {
        use zigbee_zcl::clusters::groups::{
            CMD_ADD_GROUP, CMD_REMOVE_ALL_GROUPS, CMD_REMOVE_GROUP, GroupsCluster,
        };
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
                endpoint
                    .cluster_server(crate::ClusterId::IDENTIFY)
                    .cluster_server(crate::ClusterId::GROUPS)
            })
            .endpoint(2, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
                endpoint
                    .cluster_server(crate::ClusterId::IDENTIFY)
                    .cluster_server(crate::ClusterId::GROUPS)
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        let mut groups_1 = GroupsCluster::new();
        let mut groups_2 = GroupsCluster::new();
        let zero = Some(zigbee_zcl::data_types::ZclValue::U16(0));
        let five = Some(zigbee_zcl::data_types::ZclValue::U16(5));
        let mut counter = 1u8;
        let mut send = |device: &mut ZigbeeDevice<MockMac>,
                        groups_1: &mut GroupsCluster,
                        groups_2: &mut GroupsCluster,
                        frame: &dyn Fn(u8) -> zigbee_mac::MacFrame| {
            let mut clusters = [
                crate::ClusterRef {
                    endpoint: 1,
                    cluster: groups_1,
                },
                crate::ClusterRef {
                    endpoint: 2,
                    cluster: groups_2,
                },
            ];
            let frame = frame(counter);
            counter += 1;
            block_on(device.process_incoming(&indication(frame), &mut clusters))
        };

        // Before any Add Group, APS has no member endpoint: dropped.
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            group_identify_frame(0x0010, n, u32::from(n))
        });
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), zero);

        // Add Group 0x0010 on endpoint 2 via ZCL.
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            groups_command_frame(2, CMD_ADD_GROUP.0, Some(0x0010), n, u32::from(n))
        });
        assert_eq!(
            device.bdb.zdo().aps().group_member_endpoints(0x0010),
            &[2],
            "a successful Add Group populates the APS group table"
        );

        // Group 0x0010 reaches endpoint 2 only.
        device.reset_identify_clusters();
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            group_identify_frame(0x0010, n, u32::from(n))
        });
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), five);

        // A group no endpoint belongs to is dropped.
        device.reset_identify_clusters();
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            group_identify_frame(0x0011, n, u32::from(n))
        });
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), zero);

        // Remove Group: the group is dropped again.
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            groups_command_frame(2, CMD_REMOVE_GROUP.0, Some(0x0010), n, u32::from(n))
        });
        assert!(
            device
                .bdb
                .zdo()
                .aps()
                .group_member_endpoints(0x0010)
                .is_empty()
        );
        device.reset_identify_clusters();
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            group_identify_frame(0x0010, n, u32::from(n))
        });
        assert_eq!(identify_time(&device, 2), zero);

        // Remove All Groups on endpoint 1 leaves endpoint 2 a member.
        for endpoint in [1, 2] {
            send(&mut device, &mut groups_1, &mut groups_2, &|n| {
                groups_command_frame(endpoint, CMD_ADD_GROUP.0, Some(0x0020), n, u32::from(n))
            });
        }
        assert_eq!(
            device.bdb.zdo().aps().group_member_endpoints(0x0020),
            &[1, 2]
        );
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            groups_command_frame(1, CMD_REMOVE_ALL_GROUPS.0, None, n, u32::from(n))
        });
        assert_eq!(device.bdb.zdo().aps().group_member_endpoints(0x0020), &[2]);
        device.reset_identify_clusters();
        send(&mut device, &mut groups_1, &mut groups_2, &|n| {
            group_identify_frame(0x0020, n, u32::from(n))
        });
        assert_eq!(identify_time(&device, 1), zero);
        assert_eq!(identify_time(&device, 2), five);
    }

    /// Without the `groups` feature nothing would mirror Groups-cluster
    /// membership into the APS group table, so a Groups server is refused
    /// rather than advertised and silently never receiving a groupcast.
    #[test]
    #[cfg(not(feature = "groups"))]
    fn groups_and_scenes_servers_are_refused_without_the_groups_feature() {
        let device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
                endpoint
                    .cluster_server(crate::ClusterId::IDENTIFY)
                    .cluster_server(crate::ClusterId::GROUPS)
                    .cluster_server(crate::ClusterId::SCENES)
            })
            .build();
        let servers = &device.endpoints[0].server_clusters;
        assert!(servers.contains(&crate::ClusterId::IDENTIFY));
        assert!(!servers.contains(&crate::ClusterId::GROUPS));
        assert!(!servers.contains(&crate::ClusterId::SCENES));
    }

    #[test]
    fn nwk_leave_with_rejoin_clears_remote_reporting_immediately() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let _ = device.remote_reporting.record(1, 0x0402);
        assert_eq!(device.remote_reporting_cluster_count(1), 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(true),
            1,
            true,
        );

        let event = block_on(device.process_incoming(&indication(frame), &mut []));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        // Cleared immediately on the accepted inbound leave, before any later
        // rejoin/lifecycle action.
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
    }

    #[test]
    fn nwk_leave_without_rejoin_clears_remote_reporting_immediately() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let _ = device.remote_reporting.record(1, 0x0402);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(false),
            1,
            true,
        );

        let event = block_on(device.process_incoming(&indication(frame), &mut []));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::LeaveRequested)
        ));
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
    }

    #[test]
    fn parent_leave_clears_remote_reporting_immediately() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let _ = device.remote_reporting.record(1, 0x0402);
        assert_eq!(device.remote_reporting_cluster_count(1), 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &parent_leave_command(),
            1,
            true,
        );

        let event = block_on(device.process_incoming(&indication(frame), &mut []));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
    }

    #[test]
    fn secured_mgmt_leave_rejoin_clears_remote_reporting_immediately() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let _ = device.remote_reporting.record(1, 0x0402);
        assert_eq!(device.remote_reporting_cluster_count(1), 1);

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        // The Mgmt_Leave rejoin transition drops the interview record without
        // waiting for the later `mark_left`.
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
    }

    #[test]
    fn accepted_mgmt_leave_rejoin_survives_response_tx_failure() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        let _ = device.remote_reporting.record(1, 0x0402);
        // Fail the Mgmt_Leave_rsp transmission. The accepted request must
        // still clear interview state and enter the requested rejoin path.
        device.mac_mut().set_tx_failures(1);

        let (aps_payload, aps_len) = mgmt_leave_aps_payload(true, true);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_payload[..aps_len],
            1,
            true,
        );
        let event = block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert!(!device.is_joined());
        assert!(device.secure_rejoin_pending());
        assert_eq!(device.remote_reporting_cluster_count(1), 0);
        assert_eq!(device.bdb().zdo().diagnostics().response_failures, 1);
    }

    #[test]
    fn unsecured_leave_is_ignored_on_a_secured_network() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &leave_command(true),
            1,
            false,
        );

        assert!(block_on(device.process_incoming(&indication(frame), &mut [])).is_none());
        assert!(device.is_joined());
    }

    #[test]
    fn replayed_secured_frames_are_rejected_once_the_counter_is_committed() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let payload = [0x00u8, 0x01, 0x02];
        let first = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &payload,
            7,
            true,
        );
        let replay = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &payload,
            7,
            true,
        );

        let _ = block_on(device.process_incoming(&indication(first), &mut []));
        assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 1);

        let _ = block_on(device.process_incoming(&indication(replay), &mut []));
        assert_eq!(
            device.nwk_rx_security_stats().replay_rejections,
            1,
            "a committed frame counter must reject the replay"
        );
        assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 1);
    }

    #[test]
    fn provisional_parent_proof_is_persisted_across_reboot() {
        let mut state = commissioned_state();
        state.parent_link_provisional = true;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(device.bdb().zdo().nwk().nib().parent_link_provisional);

        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &[0x00, 0x01],
            1,
            true,
        );
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert!(!store.load().unwrap().unwrap().parent_link_provisional);

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        assert!(!rebooted.bdb().zdo().nwk().nib().parent_link_provisional);
    }

    #[cfg(feature = "router")]
    #[test]
    fn failed_pan_transition_snapshot_leaves_the_update_retriable() {
        const NEW_PAN_ID: u16 = 0x4567;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = FailingReplayStore::new();
        store.inner.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        store.replay_calls = 0;
        store.fail_pending_pan_id = Some(NEW_PAN_ID);

        let command = network_update_command(NEW_PAN_ID, 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            &command,
            1,
            true,
        );
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));
        assert_eq!(store.load().unwrap().unwrap().pending_pan_id, None);
        assert_eq!(
            device
                .bdb()
                .zdo()
                .nwk()
                .pending_pan_id_update()
                .map(|pan_id| pan_id.0),
            Some(NEW_PAN_ID),
            "the authenticated update remains staged for an explicit retry"
        );
        assert_eq!(store.replay_calls, 0);
        assert!(
            device.mac().tx_history().is_empty(),
            "the update must not be relayed before the transition is durable"
        );

        store.fail_pending_pan_id = None;
        let retry = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            &command,
            1,
            true,
        );
        block_on(device.process_incoming_with_security_store(
            &indication(retry),
            &mut [],
            &mut store,
        ))
        .unwrap();
        assert_eq!(
            store.load().unwrap().unwrap().pending_pan_id,
            Some(NEW_PAN_ID)
        );
        // The NWK floor is a RAM-only authority; only the transition is
        // written.
        assert_eq!(store.replay_calls, 0);
    }

    #[cfg(feature = "router")]
    #[test]
    fn persisted_pan_transition_recovers_after_power_cut_before_completion() {
        const NEW_PAN_ID: u16 = 0x4567;

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = FailingReplayStore::new();
        store.inner.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        store.replay_calls = 0;
        store.persist_then_fail_pending_pan_id = Some(NEW_PAN_ID);

        let command = network_update_command(NEW_PAN_ID, 1);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            &command,
            2,
            true,
        );
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(
                &indication(frame),
                &mut [],
                &mut store,
            )),
            Err(SecurityStoreError::Hardware)
        ));
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.pending_pan_id, Some(NEW_PAN_ID));
        assert_eq!(persisted.update_id, 1);
        assert!(persisted.update_id_valid);
        assert_eq!(store.replay_calls, 0);
        assert!(
            device.mac().tx_history().is_empty(),
            "a failed transition checkpoint must not leak the relay"
        );

        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .pending_pan_id_update()
                .map(|pan_id| pan_id.0),
            Some(NEW_PAN_ID)
        );
        rebooted.mac_mut().clear_tx_history();
        store.replay_calls = 0;

        let retry = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST_RX_ON_WHEN_IDLE,
            &command,
            2,
            true,
        );
        block_on(rebooted.process_incoming_with_security_store(
            &indication(retry),
            &mut [],
            &mut store,
        ))
        .unwrap();
        // The NWK floor was RAM-only, so the reboot forgot it and the
        // authenticated retry is accepted without any replay append.
        assert_eq!(store.replay_calls, 0);
        // The released relay waits out its broadcast jitter on the schedule.
        block_on(zigbee_mac::PlatformServices::delay_micros(
            rebooted.mac_mut(),
            zigbee_nwk::conflict::MAX_BROADCAST_JITTER_US,
        ));
        block_on(rebooted.bdb.zdo_mut().nwk_mut().process_pending_routing());
        assert!(
            !rebooted.mac().tx_history().is_empty(),
            "the idempotent retry may relay only after the transition is durable"
        );

        block_on(zigbee_mac::PlatformServices::delay_micros(
            rebooted.mac_mut(),
            zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
        ));
        block_on(rebooted.tick_with_security_store(9, &mut [], &mut store)).unwrap();
        assert_eq!(rebooted.pan_id(), NEW_PAN_ID);
        let applied = store.load().unwrap().unwrap();
        assert_eq!(applied.pan_id, NEW_PAN_ID);
        assert_eq!(applied.pending_pan_id, None);
        assert!(!applied.pending_pan_id_broadcast);

        let mut second_reboot = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        block_on(second_reboot.start_or_resume_with_security_store(&mut store)).unwrap();
        assert_eq!(second_reboot.pan_id(), NEW_PAN_ID);
        assert_eq!(
            second_reboot.bdb().zdo().nwk().pending_pan_id_update(),
            None
        );
    }

    #[test]
    fn end_device_persists_a_wrap_aware_network_update_before_replay_and_reboot() {
        const NEW_PAN_ID: u16 = 0x4567;

        let mut state = commissioned_state();
        state.update_id = 0xFF;
        state.update_id_valid = true;
        let mut store = FailingReplayStore::new();
        store.inner.store(&state).unwrap();

        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        // NWK replay floors are RAM-only: a failing replay append is never
        // reached and cannot block the update.
        store.fail_replay = true;

        let command = network_update_command(NEW_PAN_ID, 0);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST,
            &command,
            3,
            true,
        );
        block_on(device.process_incoming_with_security_store(
            &indication(frame),
            &mut [],
            &mut store,
        ))
        .unwrap();

        // Receipt is authenticated, then the update-id and delayed PAN
        // transition are atomically visible in the state record.
        let persisted = store.load().unwrap().unwrap();
        assert_eq!(persisted.update_id, 0);
        assert!(persisted.update_id_valid);
        assert_eq!(persisted.pan_id, state.pan_id);
        assert_eq!(persisted.pending_pan_id, Some(NEW_PAN_ID));
        assert_eq!(store.replay_calls, 0);
        assert!(
            device.mac().tx_history().is_empty(),
            "an end device does not relay the update",
        );

        // A power cut before the delayed transition restores it. The NWK
        // floor was RAM-only, so the authenticated retry with the same
        // counter is accepted after the reboot without treating the
        // persisted update ID as stale.
        let mut rebooted = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(rebooted.start_or_resume_with_security_store(&mut store)).unwrap();
        assert_eq!(rebooted.pan_id(), state.pan_id);
        assert_eq!(rebooted.bdb().zdo().nwk().nib().nwk_update_id(), Some(0),);
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .pending_pan_id_update()
                .map(|pan_id| pan_id.0),
            Some(NEW_PAN_ID),
        );

        store.fail_replay = false;
        let retry = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress::BROADCAST,
            &command,
            3,
            true,
        );
        block_on(rebooted.process_incoming_with_security_store(
            &indication(retry),
            &mut [],
            &mut store,
        ))
        .unwrap();

        block_on(zigbee_mac::PlatformServices::delay_micros(
            rebooted.mac_mut(),
            zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
        ));
        block_on(rebooted.tick_with_security_store(1, &mut [], &mut store)).unwrap();
        assert_eq!(rebooted.pan_id(), NEW_PAN_ID);
        let applied = store.load().unwrap().unwrap();
        assert_eq!(applied.pan_id, NEW_PAN_ID);
        assert_eq!(applied.pending_pan_id, None);
    }

    #[test]
    fn end_device_announces_an_authenticated_local_conflict_before_rejoin() {
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();

        let event = block_on(device.process_incoming_with_security_store(
            &indication(local_address_conflict_frame(4)),
            &mut [],
            &mut store,
        ))
        .unwrap();

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert!(
            store.load().unwrap().unwrap().rejoin_pending,
            "the rejoin intent is durable before the announcement is released",
        );
        let mut replay_count = 0;
        store
            .visit_replay_counters(&mut |_| replay_count += 1)
            .unwrap();
        assert_eq!(replay_count, 0, "incoming NWK replay floors are RAM-only");
        assert_eq!(device.mac().tx_history().len(), 1);
        let (header, _) =
            zigbee_nwk::frames::NwkHeader::parse(device.mac().tx_history()[0].payload.as_slice())
                .expect("the secured conflict status has an NWK header");
        assert_eq!(header.dst_addr, ShortAddress::BROADCAST_RX_ON_WHEN_IDLE);
    }

    #[cfg(feature = "router")]
    #[test]
    fn late_rebroadcast_does_not_break_secured_active_ep_or_on_off_responses() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .endpoint(
                1,
                0x0104,
                zigbee_zcl::DeviceId::MAINS_POWER_OUTLET,
                |endpoint| endpoint.cluster_server(zigbee_zcl::ClusterId::ON_OFF),
            )
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();

        // A neighbour has re-secured a broadcast originated by this device:
        // the end-to-end NWK source is our short address, no source IEEE was
        // present in that header, and the auxiliary source names the relay.
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            zigbee_nwk::conflict::NETWORK_BROADCAST_DELIVERY_TIME_US + 1,
        ));
        let rebroadcast = nwk_frame_from(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            NEIGHBOUR_IEEE,
            ShortAddress::BROADCAST,
            &[0xAA],
            0x31,
            true,
        );
        assert!(
            block_on(device.process_incoming(&indication_from(rebroadcast, NEIGHBOUR), &mut [],))
                .is_none()
        );
        assert_eq!(
            device.bdb().zdo().nwk().nib().network_address,
            ShortAddress(OUR_SHORT),
            "the relay security identity must not move the plug's address"
        );
        device.mac_mut().clear_tx_history();

        // Secured Active_EP_req traverses MAC → NWK → APS → ZDO and produces
        // the secured response Zigbee2MQTT waits for during interview.
        let active_ep_request = aps_unicast_payload(
            0,
            0,
            zigbee_zdo::ACTIVE_EP_REQ,
            zigbee_zdo::ZDP_PROFILE_ID,
            0x20,
            &[0x41, OUR_SHORT as u8, (OUR_SHORT >> 8) as u8],
        );
        let active_ep_frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            active_ep_request.as_slice(),
            1,
            true,
        );
        assert!(block_on(device.process_incoming(&indication(active_ep_frame), &mut [])).is_none());
        {
            let response = decrypt_outbound_nwk_payload(
                &device
                    .mac()
                    .tx_history()
                    .last()
                    .expect("Active_EP_rsp was transmitted")
                    .payload,
            );
            let (aps, consumed) = zigbee_aps::frames::ApsHeader::parse(&response)
                .expect("Active_EP_rsp APS header parses");
            assert_eq!(aps.cluster_id, Some(zigbee_zdo::ACTIVE_EP_RSP));
            assert_eq!(aps.src_endpoint, Some(0));
            assert_eq!(aps.dst_endpoint, Some(0));
            assert_eq!(
                &response[consumed..],
                &[0x41, 0x00, OUR_SHORT as u8, (OUR_SHORT >> 8) as u8, 1, 1]
            );
        }
        device.mac_mut().clear_tx_history();

        // A secured genOnOff.off reaches endpoint 1, changes the actuator, and
        // emits the command-0x0B Success Default Response expected by ZiGate.
        let mut on_off = zigbee_zcl::clusters::on_off::OnOffCluster::new();
        zigbee_zcl::clusters::Cluster::handle_command(
            &mut on_off,
            zigbee_zcl::clusters::on_off::CMD_ON,
            &[],
        )
        .unwrap();
        let zcl_request = zigbee_zcl::frame::ZclFrame::new_cluster_specific(
            0x52,
            zigbee_zcl::clusters::on_off::CMD_OFF,
            zigbee_zcl::ClusterDirection::ClientToServer,
            false,
        );
        let mut zcl_bytes = [0u8; 16];
        let zcl_len = zcl_request.serialize(&mut zcl_bytes).unwrap();
        let on_off_request = aps_unicast_payload(
            1,
            1,
            zigbee_zcl::ClusterId::ON_OFF.0,
            0x0104,
            0x21,
            &zcl_bytes[..zcl_len],
        );
        let on_off_frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            on_off_request.as_slice(),
            2,
            true,
        );
        {
            let mut clusters = [super::ClusterRef {
                endpoint: 1,
                cluster: &mut on_off,
            }];
            assert!(
                block_on(device.process_incoming(&indication(on_off_frame), &mut clusters))
                    .is_some()
            );
            block_on(device.flush_pending_responses());
        }
        assert!(!on_off.is_on());

        let response = decrypt_outbound_nwk_payload(
            &device
                .mac()
                .tx_history()
                .last()
                .expect("On/Off Default Response was transmitted")
                .payload,
        );
        let (aps, consumed) =
            zigbee_aps::frames::ApsHeader::parse(&response).expect("On/Off APS header parses");
        assert_eq!(aps.cluster_id, Some(zigbee_zcl::ClusterId::ON_OFF.0));
        assert_eq!(aps.src_endpoint, Some(1));
        assert_eq!(aps.dst_endpoint, Some(1));
        let zcl = zigbee_zcl::frame::ZclFrame::parse(&response[consumed..])
            .expect("On/Off Default Response parses");
        assert_eq!(zcl.header.seq_number, 0x52);
        assert_eq!(zcl.header.command_id.0, 0x0B);
        assert_eq!(
            zcl.header.direction(),
            zigbee_zcl::ClusterDirection::ServerToClient
        );
        assert_eq!(zcl.payload.as_slice(), &[0x00, 0x00]);
    }

    /// The APS header of an outbound unicast data frame.
    #[cfg(feature = "router")]
    fn outbound_aps_header(frame: &zigbee_mac::MacFrame) -> zigbee_aps::frames::ApsHeader {
        let aps = decrypt_outbound_nwk_payload(frame);
        zigbee_aps::frames::ApsHeader::parse(&aps)
            .expect("outbound APS frame parses")
            .0
    }

    /// A windowed APS acknowledgement from the coordinator (R22 §2.2.5.1.8).
    #[cfg(feature = "router")]
    fn fragment_ack_frame(
        aps_counter: u8,
        window_start: u8,
        bitfield: u8,
        nwk_counter: u32,
    ) -> zigbee_mac::MacFrame {
        use zigbee_aps::frames::{
            ApsDeliveryMode, ApsExtendedHeader, ApsFrameControl, ApsFrameType, ApsHeader,
        };
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Ack as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: true,
            },
            dst_endpoint: Some(1),
            group_address: None,
            cluster_id: Some(0x0000),
            profile_id: Some(0x0104),
            src_endpoint: Some(1),
            aps_counter,
            extended_header: Some(ApsExtendedHeader {
                fragmentation: zigbee_aps::frames::FRAG_FIRST,
                block_number: window_start,
                ack_bitfield: Some(bitfield),
            }),
        };
        let mut aps = [0u8; 32];
        let len = header.serialize(&mut aps);
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps[..len],
            nwk_counter,
            true,
        )
    }

    #[cfg(feature = "router")]
    #[test]
    fn oversized_router_send_is_fragmented_and_reports_its_delivery() {
        let mut device = resumed_router();
        // One block per window, so each acknowledgement has to release the
        // next block.
        device.aps_mut().aib_mut().aps_max_window_size = 1;
        let zcl: [u8; 150] = core::array::from_fn(|index| index as u8);

        block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl))
            .expect("an oversized unicast is accepted for fragmented delivery");
        let history = device.mac().tx_history();
        assert_eq!(history.len(), 1, "only the first window is sent");
        let first = outbound_aps_header(&history[0].payload);
        assert!(first.frame_control.ack_request);
        let ext = first
            .extended_header
            .expect("fragments carry an extended header");
        assert_eq!(ext.fragmentation, zigbee_aps::frames::FRAG_FIRST);
        assert_eq!(
            ext.block_number, 3,
            "the first block carries the block count"
        );
        let counter = first.aps_counter;
        assert!(device.take_fragmented_send_confirm().is_none());

        let mut nwk_counter = 0x100;
        for block in 0..3u8 {
            device.mac_mut().clear_tx_history();
            nwk_counter += 1;
            let ack = fragment_ack_frame(counter, block, 0x01, nwk_counter);
            assert!(block_on(device.process_incoming(&indication(ack), &mut [])).is_none());
            let history = device.mac().tx_history();
            if block < 2 {
                // Processing the ACK sends the next block immediately rather
                // than waiting for maintenance.
                assert_eq!(history.len(), 1, "block {} follows the ACK", block + 1);
                let next = outbound_aps_header(&history[0].payload);
                assert_eq!(next.aps_counter, counter);
                assert_eq!(next.extended_header.unwrap().block_number, block + 1);
                assert!(device.take_fragmented_send_confirm().is_none());
            } else {
                assert!(history.is_empty());
            }
        }

        let confirm = device
            .take_fragmented_send_confirm()
            .expect("the final ACK completes the transaction");
        assert_eq!(confirm.status, zigbee_aps::ApsStatus::Success);
        assert_eq!(confirm.aps_counter, counter);
        assert!(device.take_fragmented_send_confirm().is_none());
    }

    #[cfg(feature = "router")]
    #[test]
    fn unacknowledged_fragmented_send_reports_no_ack_from_maintenance() {
        let mut device = resumed_router();
        let zcl = [0x5A; 150];
        block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl)).unwrap();
        assert_eq!(device.mac().tx_history().len(), 3, "a whole window is sent");

        let mut confirm = None;
        for _ in 0..=zigbee_aps::fragment::APSC_MAX_FRAME_RETRIES + 1 {
            block_on(zigbee_mac::PlatformServices::delay_micros(
                device.mac_mut(),
                zigbee_aps::APS_ACK_WAIT_DURATION_US,
            ));
            block_on(device.run_aps_maintenance());
            confirm = device.take_fragmented_send_confirm();
            if confirm.is_some() {
                break;
            }
        }
        assert_eq!(
            confirm
                .expect("maintenance reports the failed transaction")
                .status,
            zigbee_aps::ApsStatus::NoAck
        );
        assert!(!device.aps().fragmented_tx_active());
    }

    /// Builds without the router feature carry no APS fragmentation: an
    /// oversized send is refused instead of being truncated.
    #[cfg(not(feature = "router"))]
    #[test]
    fn oversized_send_without_fragmentation_is_refused() {
        let mut device = resumed_device(DeviceType::EndDevice);
        let zcl = [0x5A; 150];
        assert_eq!(
            block_on(device.send_zcl_frame(COORDINATOR, 1, 1, 0x0000, &zcl)),
            Err(crate::event_loop::SendError::Aps(
                zigbee_aps::ApsStatus::AsduTooLong
            ))
        );
        assert!(device.mac().tx_history().is_empty());
    }

    // Relaying needs the router routing/BTR/source-route tables, which are
    // compiled to zero capacity without `zigbee-nwk/router`. Run with
    // `cargo test -p zigbee-runtime --features router`.
    #[cfg(feature = "router")]
    #[test]
    fn router_relays_traffic_for_other_devices_and_delivers_its_own_locally() {
        let mut device = resumed_router();
        // The destination must be routable: a one-hop neighbour here. (An
        // unknown destination is never forwarded to the parent as a guess.)
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(NEIGHBOUR, [9u8; 8]);

        // Addressed to another device: authenticated first, then forwarded
        // toward the next hop under freshly applied NWK security.
        let relayed = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            NEIGHBOUR,
            &[0xAA, 0xBB],
            11,
            true,
        );
        assert!(block_on(device.process_incoming(&indication(relayed), &mut [])).is_none());
        {
            let history = device.mac_mut().tx_history();
            assert_eq!(history.len(), 1, "a unicast for another device is relayed");
            let bytes = history[0].payload.as_slice();
            let (header, consumed) =
                zigbee_nwk::frames::NwkHeader::parse(bytes).expect("relayed frame parses");
            assert_eq!(
                header.dst_addr, NEIGHBOUR,
                "relay preserves the destination"
            );
            assert_eq!(
                header.src_addr, COORDINATOR,
                "relay preserves the originator"
            );
            assert_eq!(header.radius, 4, "relay decrements the radius");
            assert!(header.frame_control.security);
            assert!(matches!(
                history[0].dst,
                zigbee_types::MacAddress::Short(_, NEIGHBOUR)
            ));

            // The mutated header is CCM* additional authenticated data, so the
            // relay must re-secure the frame under its own identity instead of
            // forwarding the originator's ciphertext and MIC.
            let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[consumed..])
                .expect("the relay writes its own auxiliary header");
            assert_eq!(aux.source_address, IEEE_ADDRESS);
            assert_ne!(
                aux.frame_counter, 11,
                "the relay allocates its own durable frame counter"
            );
        }
        assert_eq!(
            device.nwk_rx_security_stats().decrypt_successes,
            1,
            "a relayed frame is authenticated before it is forwarded"
        );

        device.mac_mut().clear_tx_history();

        // Addressed to us: delivered upwards, never relayed.
        let local = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &[0xAA, 0xBB],
            12,
            true,
        );
        let _ = block_on(device.process_incoming(&indication(local), &mut []));
        assert!(
            device.mac_mut().tx_history().is_empty(),
            "a frame addressed to us must not be relayed"
        );
        assert_eq!(device.nwk_rx_security_stats().decrypt_successes, 2);
    }

    // Relaying needs the router routing/BTR/source-route tables, which are
    // compiled to zero capacity without `zigbee-nwk/router`. Run with
    // `cargo test -p zigbee-runtime --features router`.
    #[cfg(feature = "router")]
    #[test]
    fn router_relays_to_an_announced_neighbour_instead_of_queueing_it() {
        let mut device = resumed_router();
        // A Device_annce only carries the address pair, so the neighbour entry
        // keeps the default `rx_on_when_idle == false`. It is not a child of
        // ours and must not be treated as a sleeping one: nothing drains the
        // indirect queue, so buffering here would blackhole the traffic.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(NEIGHBOUR, [9u8; 8]);

        let relayed = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            NEIGHBOUR,
            &[0xAA, 0xBB],
            11,
            true,
        );
        assert!(block_on(device.process_incoming(&indication(relayed), &mut [])).is_none());

        assert!(
            !device
                .bdb
                .zdo()
                .nwk()
                .indirect_queue()
                .has_pending(NEIGHBOUR),
            "an announced neighbour must not be parked in an undrainable queue"
        );
        let history = device.mac_mut().tx_history();
        assert_eq!(history.len(), 1, "the frame is relayed directly");
        assert!(matches!(
            history[0].dst,
            zigbee_types::MacAddress::Short(_, NEIGHBOUR)
        ));
    }

    #[test]
    fn router_resume_restarts_router_operation() {
        let device = resumed_router();

        assert_eq!(
            block_on(
                device
                    .bdb
                    .zdo()
                    .nwk()
                    .mac()
                    .mlme_get(PibAttribute::MacRxOnWhenIdle)
            )
            .unwrap(),
            PibValue::Bool(true),
            "a resumed router must restart MAC router operation"
        );
    }

    #[test]
    fn a_router_that_cannot_start_is_reported_instead_of_half_joined() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();

        // NLME-START-ROUTER refuses a device that is not on a network.
        assert_eq!(
            block_on(device.restore_router_operation()),
            Err(crate::event_loop::StartError::InitFailed),
            "an unsupported router start must not be silently ignored"
        );
        assert!(!device.is_joined());
    }

    /// R22 §3.6.1.9.3: "If the conflict is detected on a ZigBee end device ...
    /// the device shall perform a rejoin to obtain a new address." An end
    /// device therefore reports a rejoin rather than picking an address, and
    /// keeps the one it has until the rejoin assigns another.
    #[test]
    fn an_announced_conflict_on_our_own_address_makes_an_end_device_rejoin() {
        let mut device = resumed_device(DeviceType::EndDevice);
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(COORDINATOR, COORDINATOR_IEEE);

        let status = [
            zigbee_nwk::frames::NwkCommandId::NetworkStatus as u8,
            zigbee_nwk::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
            (OUR_SHORT & 0xFF) as u8,
            (OUR_SHORT >> 8) as u8,
        ];
        let event = block_on(device.process_incoming(
            &indication(nwk_frame(
                zigbee_nwk::frames::NwkFrameType::Command,
                ShortAddress(0xFFFD),
                &status,
                33,
                true,
            )),
            &mut [],
        ));

        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::RejoinRequested)
        ));
        assert_eq!(
            device.bdb().zdo().nwk().nib().network_address.0,
            OUR_SHORT,
            "an end device keeps its address until the rejoin assigns one",
        );
        assert!(
            device.mac().tx_history().is_empty(),
            "an end device never announces another device's conflict",
        );
    }

    /// R22 §3.6.1.9.3: a Network Status naming this device's own address makes
    /// a stochastically addressed router pick a new one, announce it with a
    /// `Device_annce`, and persist it — no rejoin, and no leave event.
    #[cfg(feature = "router")]
    #[test]
    fn an_announced_conflict_on_our_own_address_moves_a_router_and_is_persisted() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(NEIGHBOUR, NEIGHBOUR_IEEE);

        let status = [
            zigbee_nwk::frames::NwkCommandId::NetworkStatus as u8,
            zigbee_nwk::frames::NetworkStatusCommand::ADDRESS_CONFLICT,
            (OUR_SHORT & 0xFF) as u8,
            (OUR_SHORT >> 8) as u8,
        ];
        let event = block_on(device.process_incoming(
            &indication_from(
                nwk_frame_from(
                    zigbee_nwk::frames::NwkFrameType::Command,
                    NEIGHBOUR,
                    NEIGHBOUR_IEEE,
                    ShortAddress(0xFFFD),
                    &status,
                    31,
                    true,
                ),
                NEIGHBOUR,
            ),
            &mut [],
        ));

        assert!(
            event.is_none(),
            "a router resolves its own conflict without leaving the network",
        );
        let assigned = device.bdb().zdo().nwk().nib().network_address;
        assert_ne!(
            assigned.0, OUR_SHORT,
            "the conflicting address was given up"
        );
        assert!(assigned.0 < 0xFFF8);
        assert!(
            device.is_joined(),
            "resolving an address conflict is not a leave",
        );

        // R22 §3.6.1.9.2 requires a Device_annce (or a route discovery) before
        // anything else is sent under the new address.
        assert!(
            !device.mac().tx_history().is_empty(),
            "the new address is announced",
        );

        // The durable record must follow, or a silent resume would come back
        // on the address that was in conflict.
        device.refresh_security_state(&mut store).unwrap();
        assert_eq!(store.load().unwrap().unwrap().short_address, assigned.0);
    }

    // Relaying needs the router routing/BTR/source-route tables, which are
    // compiled to zero capacity without `zigbee-nwk/router`. Run with
    // `cargo test -p zigbee-runtime --features router`.
    #[cfg(feature = "router")]
    #[test]
    fn a_relayed_many_to_one_request_routes_through_the_transmitting_neighbour() {
        use zigbee_nwk::frames::{NwkCommandId, RouteRequest};

        let mut device = resumed_router();

        // R22 §3.6.3.5.2: a many-to-one request from a neighbour whose
        // outgoing cost is unknown is discarded, because the reverse direction
        // of that link has never been demonstrated. The neighbour's Link
        // Status is what establishes it (§3.6.3.4.2), so it comes first — as
        // it does on a real network.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(NEIGHBOUR, NEIGHBOUR_IEEE);
        let link_status = [
            NwkCommandId::LinkStatus as u8,
            // First and last frame, one entry: our address at incoming cost 1.
            0x61,
            (OUR_SHORT & 0xFF) as u8,
            (OUR_SHORT >> 8) as u8,
            0x01,
        ];
        assert!(
            block_on(device.process_incoming(
                &indication_from(
                    nwk_frame_from(
                        zigbee_nwk::frames::NwkFrameType::Command,
                        NEIGHBOUR,
                        NEIGHBOUR_IEEE,
                        ShortAddress(0xFFFC),
                        &link_status,
                        20,
                        true,
                    ),
                    NEIGHBOUR,
                ),
                &mut []
            ))
            .is_none()
        );
        assert_eq!(
            device
                .bdb
                .zdo()
                .nwk()
                .neighbor_table()
                .find_by_short(NEIGHBOUR)
                .expect("the neighbour is known")
                .outgoing_cost,
            1,
            "the Link Status establishes the reverse link cost",
        );

        // The concentrator (our coordinator) originated this many-to-one
        // request; the NWK header still names it several hops later. The
        // frame reached us from NEIGHBOUR, and that is the only device the
        // route to the concentrator may go through.
        let rreq = RouteRequest {
            command_options: zigbee_nwk::routing::ConcentratorType::LowRam.rreq_options(),
            route_request_id: 3,
            dst_addr: ShortAddress(0xFFFC),
            path_cost: 1,
            dst_ieee: None,
        };
        let mut command = [0u8; 16];
        command[0] = NwkCommandId::RouteRequest as u8;
        let len = 1 + rreq.serialize(&mut command[1..]);
        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(0xFFFC),
            &command[..len],
            21,
            true,
        );

        assert!(
            block_on(device.process_incoming(&indication_from(frame, NEIGHBOUR), &mut []))
                .is_none()
        );

        let entry = device
            .bdb
            .zdo()
            .nwk()
            .routing_table()
            .get_entry(COORDINATOR)
            .expect("the many-to-one route is installed");
        assert_eq!(
            entry.next_hop, NEIGHBOUR,
            "the runtime carries the MAC previous hop into the NWK layer"
        );
        assert!(entry.many_to_one);

        // And the forwarded copy is still the concentrator's own broadcast.
        // The forward is scheduled, not waited for: maintenance passes put it
        // on air after its 2*R[2,128] ms jitter and repeat it twice at the
        // 254 ms retry interval.
        block_on(device.bdb.zdo_mut().nwk_mut().process_pending_routing());
        assert!(device.mac().tx_history().is_empty());
        for _ in 0..3 {
            block_on(zigbee_mac::PlatformServices::delay_micros(
                device.mac_mut(),
                256_000,
            ));
            block_on(device.bdb.zdo_mut().nwk_mut().process_pending_routing());
        }
        let history = device.mac_mut().tx_history();
        assert_eq!(
            history.len(),
            3,
            "the request is relayed once and retried twice"
        );
        let (header, consumed) =
            zigbee_nwk::frames::NwkHeader::parse(history[0].payload.as_slice())
                .expect("the forward parses");
        assert_eq!(header.src_addr, COORDINATOR);
        assert_eq!(header.radius, 4, "the received radius is decremented");
        assert!(header.frame_control.security);
        let (aux, aux_len) = zigbee_nwk::security::NwkSecurityHeader::parse(
            &history[0].payload.as_slice()[consumed..],
        )
        .expect("the forward carries a fresh auxiliary header");
        assert_eq!(aux_len, zigbee_nwk::security::NWK_AUX_HEADER_LEN);
        assert_eq!(
            aux.source_address, IEEE_ADDRESS,
            "NWK security is hop by hop: this relay signs the forward itself"
        );
        assert_ne!(
            aux.frame_counter, 21,
            "and spends its own durable counter, not the concentrator's"
        );
    }

    /// R22 §2.2.4.1.3 / §2.2.5.1.1.5: an APS *command* frame that requests an
    /// acknowledgement is acknowledged, and Tunnel is such a command. The
    /// Tunnel path returns early from the receive routine — it forwards the
    /// embedded key to the joining child instead of producing a data
    /// indication — so the acknowledgement the APS layer queued has to be
    /// flushed on that path too. Leaving it in the single pending slot would
    /// either drop it or spend it on the APS counter of an unrelated later
    /// frame, and the Trust Center would keep retransmitting the tunnelled
    /// key through us.
    #[test]
    #[cfg(feature = "router")]
    fn a_tunnelled_key_that_requests_an_ack_is_acknowledged_and_still_forwarded() {
        use zigbee_aps::frames::{
            ApsCommandId, ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader,
        };
        use zigbee_aps::security::{ApsSecurityHeader, KEY_ID_KEY_TRANSPORT};
        use zigbee_mac::CapabilityInfo;

        const CHILD_IEEE: [u8; 8] = [0x33; 8];
        const TUNNEL_APS_COUNTER: u8 = 0x37;

        let mut device = resumed_router();

        // The joining child the Trust Center is tunnelling a key to.
        let child = {
            let nwk = device.bdb.zdo_mut().aps_mut().nwk_mut();
            nwk.nib_mut().permit_joining = true;
            nwk.handle_child_association(
                CHILD_IEEE,
                CapabilityInfo {
                    device_type_ffd: false,
                    mains_powered: false,
                    rx_on_when_idle: false,
                    security_capable: true,
                    allocate_address: true,
                }
                .to_byte(),
            )
            .expect("the child associates")
        };

        // The tunnelled payload: an APS-secured, key-transport-keyed command
        // from the Trust Center. Only its header is inspected on this hop —
        // the child owns the decryption — so the ciphertext is opaque here.
        let embedded_header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Command as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: true,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter: 0x12,
            extended_header: None,
        };
        let embedded_security = ApsSecurityHeader {
            security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
            frame_counter: 7,
            source_address: Some(COORDINATOR_IEEE),
            key_seq_number: None,
        };
        let mut embedded = [0u8; 64];
        let mut embedded_len = embedded_header.serialize(&mut embedded);
        embedded_len += embedded_security.serialize(&mut embedded[embedded_len..]);
        embedded[embedded_len..embedded_len + 8].copy_from_slice(&[0xAB; 8]);
        embedded_len += 8;

        // The outer Tunnel command, unsecured at the APS layer as R22 requires
        // and asking for an acknowledgement.
        let tunnel_header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Command as u8,
                delivery_mode: ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: true,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter: TUNNEL_APS_COUNTER,
            extended_header: None,
        };
        let mut aps_frame = [0u8; 96];
        let mut aps_len = tunnel_header.serialize(&mut aps_frame);
        aps_frame[aps_len] = ApsCommandId::Tunnel as u8;
        aps_len += 1;
        aps_frame[aps_len..aps_len + 8].copy_from_slice(&CHILD_IEEE);
        aps_len += 8;
        aps_frame[aps_len..aps_len + embedded_len].copy_from_slice(&embedded[..embedded_len]);
        aps_len += embedded_len;

        let frame = nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Data,
            ShortAddress(OUR_SHORT),
            &aps_frame[..aps_len],
            31,
            true,
        );
        device.mac_mut().clear_tx_history();

        assert!(block_on(device.process_incoming(&indication(frame), &mut [])).is_none());

        // The tunnelled key still reaches the sleepy child's indirect queue.
        assert!(
            device.bdb.zdo().nwk().indirect_queue().has_pending(child),
            "the Tunnel must still be forwarded to the joining child"
        );

        // …and the acknowledgement went out. The child's copy is deliberately
        // *not* NWK-secured and is held for its next poll, so the one frame on
        // the air here is the acknowledgement to the Trust Center.
        let history = device.mac_mut().tx_history();
        assert_eq!(
            history.len(),
            1,
            "the Tunnel command must be acknowledged exactly once"
        );
        let bytes = history[0].payload.as_slice();
        let (nwk_header, nwk_consumed) =
            zigbee_nwk::frames::NwkHeader::parse(bytes).expect("the acknowledgement parses");
        assert_eq!(nwk_header.dst_addr, COORDINATOR);
        assert!(nwk_header.frame_control.security);
        let (aux, aux_len) = zigbee_nwk::security::NwkSecurityHeader::parse(&bytes[nwk_consumed..])
            .expect("the acknowledgement is NWK-secured");
        let aad_len = nwk_consumed + aux_len;
        // Zigbee transmits security level 0 but authenticates the real level 5.
        let mut aad = [0u8; 64];
        aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
        aad[nwk_consumed] = (aad[nwk_consumed] & !0x07) | 0x05;
        let plaintext = zigbee_nwk::security::NwkSecurity::new()
            .decrypt(&aad[..aad_len], &bytes[aad_len..], &NETWORK_KEY, &aux)
            .expect("the acknowledgement decrypts under the network key");
        let (ack, _) = ApsHeader::parse(&plaintext).expect("the APS acknowledgement parses");
        assert_eq!(ack.frame_control.frame_type, ApsFrameType::Ack as u8);
        assert!(
            ack.frame_control.ack_format,
            "an APS command is acknowledged in the command format"
        );
        assert_eq!(
            ack.aps_counter, TUNNEL_APS_COUNTER,
            "the acknowledgement echoes the Tunnel's own APS counter"
        );
    }

    #[test]
    fn end_device_resume_does_not_start_router_operation() {
        let device = resumed_device(DeviceType::EndDevice);

        assert_eq!(
            block_on(
                device
                    .bdb
                    .zdo()
                    .nwk()
                    .mac()
                    .mlme_get(PibAttribute::MacRxOnWhenIdle)
            )
            .unwrap(),
            PibValue::Bool(false),
            "end-device resume behaviour must be unchanged"
        );
    }

    // ── R22 End Device Timeout client lifecycle ──────────────

    use zigbee_nwk::frames::{
        ED_TIMEOUT_ENUM_DEFAULT, ED_TIMEOUT_ENUM_REQUESTED, NwkCommandId,
        ed_timeout_enum_to_seconds,
    };

    /// Payloads of every End Device Timeout Request (0x0B) this device sent.
    ///
    /// Transmissions on a commissioned network are NWK-secured, so the frame
    /// is decrypted with the same network key the test installed before the
    /// command body is inspected.
    fn ed_timeout_requests<R: crate::role::DeviceRole>(
        device: &ZigbeeDevice<MockMac, R>,
    ) -> std::vec::Vec<[u8; 2]> {
        device
            .mac()
            .tx_history()
            .iter()
            .filter_map(|record| {
                let frame = record.payload.as_slice();
                let (header, header_len) = zigbee_nwk::frames::NwkHeader::parse(frame)?;
                let body = if header.frame_control.security {
                    let (sec_hdr, sec_len) =
                        zigbee_nwk::security::NwkSecurityHeader::parse(&frame[header_len..])?;
                    let aad_len = header_len + sec_len;
                    let mut aad = [0u8; 64];
                    aad[..aad_len].copy_from_slice(&frame[..aad_len]);
                    // The over-the-air security level bits are zero; the AAD
                    // uses the real level, exactly like the receive path.
                    aad[header_len] = (aad[header_len] & !0x07) | 0x05;
                    zigbee_nwk::security::NwkSecurity::new().decrypt(
                        &aad[..aad_len],
                        &frame[aad_len..],
                        &NETWORK_KEY,
                        &sec_hdr,
                    )?
                } else {
                    let mut plain = heapless::Vec::<u8, 128>::new();
                    plain.extend_from_slice(frame.get(header_len..)?).ok()?;
                    plain
                };
                if body.first().copied()? != NwkCommandId::EdTimeoutRequest as u8 {
                    return None;
                }
                Some([*body.get(1)?, *body.get(2)?])
            })
            .collect()
    }

    /// Commissioned record whose stored negotiation matches `(info, valid)`.
    fn negotiated_state(
        parent_information: u8,
        valid: bool,
        timeout: u8,
    ) -> PersistentSecurityState {
        let mut state = commissioned_state();
        state.parent_information = parent_information;
        state.parent_information_valid = valid;
        state.end_device_timeout = timeout;
        state
    }

    fn resumed_end_device(
        state: PersistentSecurityState,
    ) -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        (device, store)
    }

    /// A resumed *sleepy* end device whose automatic poll cadence is
    /// `poll_interval_ms`, so `run_sleepy_poll` polls on the application (not
    /// forced-keepalive) path once the interval elapses.
    fn resumed_sleepy_end_device(
        state: PersistentSecurityState,
        poll_interval_ms: u32,
    ) -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::EndDevice)
            .power_mode(crate::power::PowerMode::Sleepy {
                poll_interval_ms,
                wake_duration_ms: 0,
            })
            .build();
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        (device, store)
    }

    /// A secured NWK End Device Timeout Response from the coordinator.
    fn ed_timeout_response(status: u8, parent_info: u8, counter: u32) -> zigbee_mac::MacFrame {
        nwk_frame(
            zigbee_nwk::frames::NwkFrameType::Command,
            ShortAddress(OUR_SHORT),
            &[NwkCommandId::EdTimeoutResponse as u8, status, parent_info],
            counter,
            true,
        )
    }

    #[test]
    fn a_fresh_join_negotiation_sends_exactly_one_long_timeout_request() {
        // `finish_join()` is the single choke point every fresh join and
        // secured rejoin passes through, so proving it here proves `start()`,
        // `start_with_security_store()`, the steering branch of
        // `start_or_resume_with_security_store()`, `secure_rejoin()` and the
        // `UserAction::Join`/`Toggle` handlers, which have no request of their
        // own. A full BDB steering join cannot be driven to completion against
        // `MockMac` — nothing transports the network key — so the assertion is
        // made at the shared choke point rather than through a fake join.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().clear_tx_history();
        device.reset_end_device_timeout_state();
        // A real join renegotiates from scratch at the NWK parent-assignment
        // point.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .reset_end_device_timeout_negotiation();

        block_on(device.finish_join()).unwrap();

        assert_eq!(
            ed_timeout_requests(&device),
            std::vec![[ED_TIMEOUT_ENUM_REQUESTED, 0x00]],
            "a fresh join sends exactly one request, with the reserved byte clear"
        );
        assert!(
            device.ed_timeout().forced_poll,
            "the indirect response needs a forced poll on the next tick"
        );
    }

    #[test]
    fn a_join_still_succeeds_when_the_initial_request_cannot_be_transmitted() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().clear_tx_history();
        device.mac_mut().set_tx_failures(64);
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .reset_end_device_timeout_negotiation();

        let address = block_on(device.finish_join())
            .expect("a join must not fail because a keepalive frame did not go out");

        assert_eq!(address, OUR_SHORT);
        assert!(device.is_joined());
        assert!(
            !device.secure_rejoin_pending(),
            "a single keepalive failure must not schedule a rejoin"
        );
        assert!(
            device.ed_timeout().keepalive_remaining_secs.is_some(),
            "the recurring keepalive owns recovery after a failed request"
        );
    }

    #[test]
    fn the_initial_request_waits_for_the_network_key_and_keeps_its_retries() {
        // Regression (CC2340 HIL): the first request of a fresh join went out
        // before commissioning security was settled and was never answered;
        // only the bounded retransmission recovered it.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().clear_tx_history();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .reset_end_device_timeout_negotiation();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .clear_network_keys();

        block_on(device.finish_join()).unwrap();
        assert!(
            ed_timeout_requests(&device).is_empty(),
            "no request may leave before the network key is installed"
        );
        assert!(device.ed_timeout().start_deferred);
        let _ = block_on(device.tick(1, &mut []));
        assert!(ed_timeout_requests(&device).is_empty());

        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .security_mut()
            .set_network_key(NETWORK_KEY, 0);
        let _ = block_on(device.tick(1, &mut []));

        assert_eq!(
            ed_timeout_requests(&device),
            std::vec![[ED_TIMEOUT_ENUM_REQUESTED, 0x00]],
            "exactly one initial request once security is established"
        );
        assert!(!device.ed_timeout().start_deferred);
        assert_eq!(
            device.ed_timeout().retries_left,
            ZigbeeDevice::<MockMac>::ED_TIMEOUT_MAX_RETRIES,
            "the deferred start keeps the full retransmission budget"
        );
        assert!(device.ed_timeout().response_remaining_secs.is_some());
    }

    /// Current neighbour-cache age for the entry with this IEEE address.
    fn neighbour_age(device: &ZigbeeDevice<MockMac>, ieee: &[u8; 8]) -> Option<u16> {
        device
            .bdb
            .zdo()
            .nwk()
            .neighbor_table()
            .find_by_ieee(ieee)
            .map(|entry| entry.age)
    }

    #[test]
    fn end_device_tick_runs_common_nwk_maintenance_and_the_ed_timeout_client() {
        // A non-routing end device links no parent/router maintenance, but the
        // joined tick must still run the role-independent NWK maintenance
        // (neighbour-cache aging via `run_common_nwk_maintenance`) and keep the
        // End Device Timeout *client* alive. This proves the maintenance split
        // preserved the mandatory common end-device tick work.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().clear_tx_history();

        // A neighbour learned from a Device_annce (not our parent) starts at
        // age 0 and is never reset by parent traffic, so its age tracks exactly
        // how many seconds of common maintenance the tick applied.
        const NEIGHBOUR: [u8; 8] = [0xC7; 8];
        device
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .update_neighbor_address(ShortAddress(0x2345), NEIGHBOUR);
        assert_eq!(neighbour_age(&device, &NEIGHBOUR), Some(0));

        // The End Device Timeout client is armed after a resume — the common,
        // non-router keepalive path the split must preserve.
        assert!(
            device.ed_timeout().keepalive_remaining_secs.is_some(),
            "a resumed end device tracks its keepalive countdown"
        );

        let _ = block_on(device.tick(5, &mut []));

        assert_eq!(
            neighbour_age(&device, &NEIGHBOUR),
            Some(5),
            "run_common_nwk_maintenance ages the end-device neighbour cache once per elapsed second"
        );
        assert!(
            device.ed_timeout().keepalive_remaining_secs.is_some(),
            "the End Device Timeout client stays armed across the tick"
        );
    }

    #[test]
    fn silent_resume_forces_a_poll_for_a_poll_aging_parent() {
        for (info, valid) in [(0x01, true), (0x03, true), (0x00, true)] {
            let (mut device, _store) = resumed_end_device(negotiated_state(info, valid, 14));

            assert!(
                ed_timeout_requests(&device).is_empty(),
                "info=0x{info:02X}: a poll-aging parent needs no fresh negotiation"
            );
            let polls_before = device.mac().poll_count();
            // A default-built device is AlwaysOn and would never poll
            // automatically, so any poll here proves the forced-poll bypass.
            assert!(!device.is_sleepy());
            let _ = block_on(device.tick(1, &mut []));
            assert_eq!(
                device.mac().poll_count(),
                polls_before + 1,
                "info=0x{info:02X}: the resume keepalive must force one poll"
            );
        }
    }

    #[test]
    fn silent_resume_requests_a_timeout_for_request_only_or_unknown_parents() {
        for (info, valid) in [(0x02, true), (0x00, false)] {
            let (device, _store) = resumed_end_device(negotiated_state(info, valid, 8));

            assert_eq!(
                ed_timeout_requests(&device).len(),
                1,
                "info=0x{info:02X} valid={valid}: a poll would not refresh the parent timer"
            );
        }
    }

    #[test]
    fn a_forced_poll_retrieves_the_indirect_response_and_persists_it() {
        let (mut device, mut store) = resumed_end_device(negotiated_state(0x00, false, 8));
        assert_eq!(ed_timeout_requests(&device).len(), 1);

        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(0x00, 0x01, 1));
        let _ = block_on(device.tick(1, &mut []));

        let nib = device.bdb.zdo().nwk().nib();
        assert!(nib.parent_information_valid);
        assert_eq!(nib.parent_information, 0x01);
        assert_eq!(nib.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);
        assert!(device.state_dirty());

        assert!(device.refresh_security_state(&mut store).unwrap());
        let stored = store.load().unwrap().unwrap();
        assert!(stored.parent_information_valid);
        assert_eq!(stored.parent_information, 0x01);
        assert_eq!(stored.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);

        // A reboot restores the negotiated relationship and then only polls.
        let (rebooted, _store) = resumed_end_device(stored);
        assert!(ed_timeout_requests(&rebooted).is_empty());
        let nib = rebooted.bdb.zdo().nwk().nib();
        assert!(nib.parent_information_valid);
        assert_eq!(nib.end_device_timeout, ED_TIMEOUT_ENUM_REQUESTED);
    }

    #[test]
    fn a_refused_timeout_is_retried_one_step_lower_and_never_below_the_default() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
        device.mac_mut().clear_tx_history();

        // Enough refusals to walk the request all the way to the floor and
        // then several more. Each response needs a fresh NWK frame counter so
        // the replay window accepts it.
        for counter in 1..=u32::from(ED_TIMEOUT_ENUM_REQUESTED - ED_TIMEOUT_ENUM_DEFAULT + 3) {
            device
                .mac_mut()
                .enqueue_poll_response(ed_timeout_response(0x01, 0x02, counter));
            let _ = block_on(device.tick(1, &mut []));
        }

        let requests = ed_timeout_requests(&device);
        assert!(!requests.is_empty());
        let lowest = requests.iter().map(|request| request[0]).min().unwrap();
        assert_eq!(
            lowest, ED_TIMEOUT_ENUM_DEFAULT,
            "refusals must never retry below the default enumeration"
        );
        assert!(
            requests.iter().all(|request| request[1] == 0),
            "the reserved End Device Configuration byte stays clear"
        );
        assert!(
            !device.bdb.zdo().nwk().nib().parent_information_valid,
            "a refusal never validates parent information"
        );
    }

    #[test]
    fn an_unanswered_negotiation_retries_twice_and_falls_back_to_the_default() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
        device.mac_mut().clear_tx_history();

        // Each tick advances well past the bounded response wait.
        for _ in 0..6 {
            let _ = block_on(device.tick(30, &mut []));
        }

        assert_eq!(
            ed_timeout_requests(&device).len(),
            2,
            "exactly the bounded retransmission budget is spent"
        );
        let nib = device.bdb.zdo().nwk().nib();
        assert!(!nib.parent_information_valid);
        assert_eq!(
            nib.end_device_timeout, ED_TIMEOUT_ENUM_DEFAULT,
            "the recurring fallback is the default enumeration"
        );
        assert!(device.is_joined(), "a silent parent must not undo the join");

        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(0x00, 0x03, 1));
        device.force_end_device_poll();
        let _ = block_on(device.tick(1, &mut []));
        assert!(
            !device.bdb.zdo().nwk().nib().parent_information_valid,
            "a response after the retry round was abandoned must be ignored"
        );
    }

    #[test]
    fn a_repeat_acceptance_cancels_the_response_wait_without_retransmitting() {
        // A bit1-only parent is kept alive by the request itself, so every
        // keepalive re-confirms an unchanged timeout. That must still count as
        // an answer, or each keepalive would burn the whole retransmission
        // budget.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
        device.mac_mut().clear_tx_history();
        assert!(device.ed_timeout().response_remaining_secs.is_some());

        device
            .mac_mut()
            .enqueue_poll_response(ed_timeout_response(0x00, 0x02, 1));
        let _ = block_on(device.tick(1, &mut []));

        assert_eq!(
            device.ed_timeout().response_remaining_secs,
            None,
            "an acceptance must cancel the response wait"
        );
        assert!(ed_timeout_requests(&device).is_empty());
        assert_eq!(
            device.ed_timeout().keepalive_remaining_secs,
            Some(device.end_device_keepalive_interval_secs())
        );

        // Several further ticks must not retransmit anything.
        for _ in 0..4 {
            let _ = block_on(device.tick(30, &mut []));
        }
        assert!(ed_timeout_requests(&device).is_empty());
    }

    #[test]
    fn a_poll_for_a_request_only_parent_never_postpones_the_next_request() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
        let interval = device.end_device_keepalive_interval_secs();
        device.ed_timeout_mut().keepalive_remaining_secs = Some(7);

        block_on(device.poll()).unwrap();

        assert_eq!(
            device.ed_timeout().keepalive_remaining_secs,
            Some(7),
            "a bit1-only parent does not age its children on polls"
        );

        // Every advertisement that explicitly supports poll aging refreshes
        // the parent timer.
        for (info, valid) in [(0x01, true), (0x03, true), (0x00, true)] {
            let (mut device, _store) = resumed_end_device(negotiated_state(info, valid, 14));
            device.ed_timeout_mut().keepalive_remaining_secs = Some(7);
            block_on(device.poll()).unwrap();
            assert_eq!(
                device.ed_timeout().keepalive_remaining_secs,
                Some(device.end_device_keepalive_interval_secs()),
                "info=0x{info:02X} valid={valid}"
            );
        }

        let (mut device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
        device.ed_timeout_mut().keepalive_remaining_secs = Some(7);
        block_on(device.poll()).unwrap();
        assert_eq!(
            device.ed_timeout().keepalive_remaining_secs,
            Some(7),
            "an unknown parent may be request-only, so a poll cannot postpone 0x0B"
        );
        let _ = interval;
    }

    #[test]
    fn the_keepalive_interval_stays_below_the_negotiated_timeout() {
        let (device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        let timeout = ed_timeout_enum_to_seconds(ED_TIMEOUT_ENUM_REQUESTED).unwrap();
        let interval = device.end_device_keepalive_interval_secs();
        assert!(interval < timeout);
        assert_eq!(interval, timeout / 3);

        let (device, _store) = resumed_end_device(negotiated_state(0x00, false, 8));
        let fallback = ed_timeout_enum_to_seconds(ED_TIMEOUT_ENUM_DEFAULT).unwrap();
        assert_eq!(device.end_device_keepalive_interval_secs(), fallback / 3);
    }

    #[test]
    fn a_due_keepalive_polls_or_requests_by_advertised_method() {
        // Poll-aging parent: the keepalive is a forced poll, not a request.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().clear_tx_history();
        device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
        let polls_before = device.mac().poll_count();
        let _ = block_on(device.tick(0, &mut []));
        let _ = block_on(device.tick(0, &mut []));
        assert!(ed_timeout_requests(&device).is_empty());
        assert!(device.mac().poll_count() > polls_before);
        assert_eq!(
            device.ed_timeout().keepalive_remaining_secs,
            Some(device.end_device_keepalive_interval_secs())
        );

        // Request-only parent: the keepalive is a fresh 0x0B.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x02, true, 14));
        device.mac_mut().clear_tx_history();
        device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
        let _ = block_on(device.tick(0, &mut []));
        assert_eq!(ed_timeout_requests(&device).len(), 1);
    }

    #[test]
    fn repeated_keepalive_failures_schedule_the_secure_rejoin_retry() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.mac_mut().set_poll_failures(64);
        assert!(!device.secure_rejoin_pending());

        for _ in 0..8 {
            device.ed_timeout_mut().keepalive_remaining_secs = Some(0);
            let _ = block_on(device.tick(0, &mut []));
            let _ = block_on(device.tick(0, &mut []));
            if device.secure_rejoin_pending() {
                break;
            }
        }

        assert!(
            device.secure_rejoin_pending(),
            "a parent that stops answering polls must trigger the rejoin path"
        );
    }

    #[test]
    fn application_driven_polls_that_lose_the_parent_ack_trigger_recovery() {
        // An OTA fast poll is an *application-driven* poll: the app calls the
        // public `poll()` directly (see `service_joined_polls`), bypassing the
        // forced-keepalive gate entirely. A parent that has silently stopped
        // MAC-ACKing Data Requests surfaces as `Err(NoAck)` from the MAC, which
        // must now advance the bounded failure counter in the single `poll()`
        // choke point and hand recovery to the secure-rejoin retry path —
        // exactly like a missed keepalive.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        let _ = device.take_forced_poll();
        device.mac_mut().set_poll_failures(64);
        assert!(!device.secure_rejoin_pending());

        // Mirror the application OTA fast-poll loop: call `poll()` directly.
        for _ in 0..10 {
            let _ = block_on(device.poll());
            if device.secure_rejoin_pending() {
                break;
            }
        }

        assert!(
            device.secure_rejoin_pending(),
            "no-ACK application/OTA polls must drive the same recovery as keepalive loss"
        );
    }

    /// The joined device's steady-state poll does not repeat an empty answer
    /// with the extended source (one Data Request per poll instead of two).
    #[test]
    fn a_joined_end_device_polls_without_the_extended_source_fallback() {
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        let _ = device.take_forced_poll();
        let (polls, joined) = (device.mac().poll_count(), device.mac().joined_poll_count());
        assert!(matches!(block_on(device.poll()), Ok(None)));
        assert_eq!(device.mac().poll_count(), polls + 1);
        assert_eq!(device.mac().joined_poll_count(), joined + 1);
    }

    #[test]
    fn application_driven_empty_polls_are_normal_and_never_trigger_recovery() {
        // With nothing queued the MAC returns `Ok(None)` — an ACKed-but-empty
        // poll. The parent is reachable, so ordinary empty application polls
        // must neither advance the failure counter nor schedule a rejoin, even
        // when driven from the application `poll()` fast-poll loop.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        let _ = device.take_forced_poll();
        assert!(!device.secure_rejoin_pending());

        for _ in 0..10 {
            let _ = block_on(device.poll());
        }

        assert!(
            !device.secure_rejoin_pending(),
            "an ACKed-empty poll is normal and must not be conflated with parent loss"
        );
        assert_eq!(
            device.ed_timeout().failures,
            0,
            "successful empty polls keep the failure counter clear"
        );
    }

    #[test]
    fn a_recovered_parent_ack_clears_accumulated_poll_failures() {
        // A few no-ACK polls that stop short of the threshold must not leave a
        // latent count behind once the parent answers again: any acknowledged
        // poll (empty or not) clears the counter through the same choke point.
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        let _ = device.take_forced_poll();

        device.mac_mut().set_poll_failures(2);
        let _ = block_on(device.poll());
        let _ = block_on(device.poll());
        assert_eq!(device.ed_timeout().failures, 2);
        assert!(!device.secure_rejoin_pending());

        // Parent answers (empty) — counter resets before it can trip recovery.
        let _ = block_on(device.poll());
        assert_eq!(device.ed_timeout().failures, 0);
        assert!(!device.secure_rejoin_pending());
    }

    #[test]
    fn sleepy_tick_polls_also_participate_in_failure_accounting() {
        // The automatic sleepy-poll path (`run_sleepy_poll`) shares the same
        // `poll()` choke point, so a silent parent recovers there too.
        let (mut device, _store) =
            resumed_sleepy_end_device(negotiated_state(0x01, true, 14), 1_000);
        let _ = device.take_forced_poll();
        device.mac_mut().set_poll_failures(64);

        let mut now_ms = 0u32;
        for _ in 0..10 {
            now_ms = now_ms.wrapping_add(1_000);
            let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
            if device.secure_rejoin_pending() {
                break;
            }
        }

        assert!(
            device.secure_rejoin_pending(),
            "automatic sleepy polls must also drive recovery on parent loss"
        );
    }

    #[test]
    fn failed_sleepy_polls_are_paced_independently_of_the_tick_rate() {
        // A silent parent used to leave `last_poll_ms` untouched, so every
        // tick re-polled immediately — and with a secure rejoin pending the
        // failure counter stops, so nothing else bounded the retry rate.
        let (mut device, _store) =
            resumed_sleepy_end_device(negotiated_state(0x01, true, 14), 10_000);
        let _ = device.take_forced_poll();
        device.schedule_secure_rejoin_retry();
        device.mac_mut().set_poll_failures(u32::MAX);

        let now_ms = device.advance_power_clock(10);
        let polls_before = device.mac().poll_count();
        for _ in 0..20 {
            let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
        }
        assert_eq!(device.mac().poll_count(), polls_before + 1);

        // The first retry follows after the 1 s back-off, not the full
        // 10 s interval, and again only once however fast the caller ticks.
        let now_ms = device.advance_power_clock(1);
        for _ in 0..20 {
            let _ = block_on(device.run_sleepy_poll(now_ms, &mut []));
        }
        assert_eq!(device.mac().poll_count(), polls_before + 2);
        assert_eq!(device.power.failed_polls(), 2);
    }

    #[test]
    fn a_pending_rejoin_suppresses_further_failure_accounting() {
        // Once a secure rejoin is scheduled, a persistently silent parent —
        // which under an OTA fast-poll cadence can fail many times per second —
        // must not re-arm the retry or churn the counter (a recovery storm).
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.schedule_secure_rejoin_retry();
        assert!(device.secure_rejoin_pending());

        for _ in 0..20 {
            device.record_end_device_keepalive_failure();
        }

        assert!(
            device.secure_rejoin_pending(),
            "the already-scheduled rejoin must still be pending"
        );
        assert_eq!(
            device.ed_timeout().failures,
            0,
            "no counter churn while a rejoin is already pending"
        );
    }

    #[test]
    fn a_due_secure_rejoin_stays_due_past_half_the_clock_range() {
        // The deadline used to be compared with a half-range wrapping test
        // forever, so a retry that could not run for ~35.8 min read as
        // "in the future" again and the rejoin silently stalled.
        use zigbee_mac::PlatformServices as _;
        let (mut device, _store) = resumed_end_device(negotiated_state(0x01, true, 14));
        device.schedule_secure_rejoin_retry();
        assert!(!device.secure_rejoin_retry_due());

        let delay = ZigbeeDevice::<MockMac, crate::role::EndDevice>::SECURE_REJOIN_RETRY_DELAY_US;
        block_on(device.mac_mut().delay_micros(delay));
        assert!(device.secure_rejoin_retry_due());

        block_on(device.mac_mut().delay_micros(0x8000_0000));
        assert!(
            device.secure_rejoin_retry_due(),
            "a consumed deadline must not alias back into the future"
        );
        assert!(device.secure_rejoin_pending());
    }

    #[test]
    fn resuming_a_router_never_negotiates_a_timeout() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .device_type(DeviceType::Router)
            .build_router();
        let mut store = RamSecurityStateStore::new();
        store.store(&commissioned_state()).unwrap();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();

        // A `Router` is not an `EndDeviceRole`, so it carries no End Device
        // Timeout *client* state at all — `ed_timeout()`/`take_forced_poll()`
        // do not even exist on it (see `role_split_removes_ed_client_from_*`).
        // The observable guarantee here is behavioural: resuming a router
        // transmits no client 0x0B request.
        assert!(
            ed_timeout_requests(&device).is_empty(),
            "a router must never transmit an End Device Timeout client request"
        );
    }
}

/// Byte budget of a queued ZCL response payload
/// ([`PendingZclResponse::zcl_data`]).
///
/// Shared with `zcl_dispatch` so its compile-time proof that a cluster-specific
/// response can never overflow this buffer (and therefore never hits
/// `queue_frame`'s drop branch) stays tied to the real capacity.
pub(crate) const PENDING_ZCL_DATA_CAP: usize = 128;

/// A queued ZCL response to be sent in the next tick().
///
/// Because `process_incoming()` is sync but sending requires async MAC access,
/// we queue responses here and drain them in `tick()`.
pub(crate) struct PendingZclResponse {
    pub(crate) dst_addr: ShortAddress,
    pub(crate) dst_endpoint: u8,
    pub(crate) src_endpoint: u8,
    pub(crate) cluster_id: u16,
    #[cfg(feature = "router")]
    pub(crate) zcl_data: heapless::Vec<u8, PENDING_ZCL_DATA_CAP>,
    #[cfg(not(feature = "router"))]
    pub(crate) zcl_data: heapless::Vec<u8, PENDING_ZCL_DATA_CAP>,
}

pub(crate) struct EndpointIdentifyCluster {
    pub(crate) endpoint: u8,
    pub(crate) cluster: IdentifyCluster,
}

/// Maximum number of endpoints on a device (endpoint 0 is ZDO, 1-240 are application).
///
/// `compact-single-endpoint` retains the selected application endpoint plus
/// one spare without tying capacity to the logical Zigbee role.
#[cfg(feature = "compact-single-endpoint")]
pub const MAX_ENDPOINTS: usize = 2;
#[cfg(all(not(feature = "compact-single-endpoint"), feature = "router"))]
pub const MAX_ENDPOINTS: usize = 8;
#[cfg(all(not(feature = "compact-single-endpoint"), not(feature = "router")))]
pub const MAX_ENDPOINTS: usize = 4;
#[cfg(feature = "compact-single-endpoint")]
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
    /// Consecutive forced keepalive TX/poll failures.
    pub(crate) failures: u8,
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
}

impl EndDeviceTimeoutState {
    pub(crate) const fn new() -> Self {
        Self {
            keepalive_remaining_secs: None,
            response_remaining_secs: None,
            retries_left: 0,
            failures: 0,
            forced_poll: false,
            start_deferred: false,
            deferred_secs: 0,
            keepalive_rejoin_at: None,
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

/// Parent-only operational API, available only on a router/parent-role device.
///
/// These operations are meaningless on a leaf end device, so they live behind
/// the [`ParentRole`](crate::role::ParentRole) bound instead of being exposed
/// as success-shaped no-ops on every device. A router-role device can only be
/// constructed from a [`ParentMacDriver`](zigbee_mac::ParentMacDriver) backend
/// (see [`DeviceBuilder::build_router`](crate::builder::DeviceBuilder::build_router)),
/// so reaching this API already implies genuine parent capability.
impl<M: MacDriver, R: crate::role::ParentRole> ZigbeeDevice<M, R> {
    /// Open or close child joining through this coordinator/router.
    ///
    /// `0` closes immediately, `0xFF` is indefinite, and `1..=254` is a
    /// duration in seconds aged by [`tick`](Self::tick).
    pub async fn permit_joining(&mut self, duration: u8) -> Result<(), zigbee_nwk::NwkStatus> {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nlme_permit_joining(duration)
            .await
    }

    /// Schedule the R22 Parent Announce for this router/coordinator's
    /// end-device children.
    ///
    /// Starts `apsParentAnnounceTimer` (10 s + 0..=10 s jitter, R22
    /// §2.4.3.1.12). The child list is built when that timer expires, and the
    /// joined tick performs the broadcast; a table larger than one frame arms a
    /// fresh jittered timer before each additional message. Fired automatically
    /// by [`restore_child_table`](Self::restore_child_table), so a product
    /// normally does not call this — it exists for a product that rebuilds its
    /// child table by some other means.
    ///
    /// Only available on a parent role, so a leaf device cannot emit it.
    pub fn announce_parent(&mut self) {
        // `apsParentAnnounceTimer` lives in the ZDO layer's `router` build; a
        // non-routing build has no child table to announce, so this is a
        // structural no-op there rather than a link error.
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().schedule_parent_annce();
    }

    /// Broadcast the Parent Announce immediately, bypassing
    /// `apsParentAnnounceTimer`.
    ///
    /// The jittered [`announce_parent`](Self::announce_parent) is the normative
    /// path; this is the un-jittered escape hatch for lab binaries and
    /// deterministic tests. Only available on a parent role.
    pub async fn announce_parent_now(&mut self) -> Result<(), zigbee_zdo::ZdoError> {
        self.send_parent_annce_inner().await
    }

    /// Drain a bounded number of already-received MAC parent-management events
    /// (beacon requests, association requests, child data requests).
    ///
    /// Only available on a parent role. A structural no-op until the device is
    /// a joined, child-capable parent.
    ///
    /// Persistent callers must [`refresh_security_state`](Self::refresh_security_state)
    /// before servicing each batch and propagate any storage error without
    /// entering this method. A secured indirect transmission consumes a fresh
    /// reserved NWK counter at the actual poll, not just when it is queued.
    /// This store-free primitive cannot extend reservations; exhaustion and
    /// uncheckpointed key activation fail closed in NWK without dequeueing.
    pub async fn service_parent_commands(&mut self) -> ParentCommandStep {
        self.service_parent_commands_inner().await
    }

    /// Snapshot this router/coordinator's authenticated child table into a
    /// durable [`ChildTableStore`](crate::child_store::ChildTableStore).
    ///
    /// Only available on a parent role — a leaf device has no children to
    /// persist.
    pub fn save_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        self.save_child_table_inner(store)?;
        self.mark_child_table_persisted();
        Ok(())
    }

    /// Replace the durable child table with an empty snapshot.
    ///
    /// A product must call this before recommissioning after Leave or factory
    /// reset. Extended-PAN-ID binding alone cannot distinguish two separate
    /// memberships in the same network, so retaining the old snapshot could
    /// re-admit former children and answer their orphan notifications with
    /// stale short addresses.
    pub fn clear_persisted_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().cancel_parent_annce();
        self.bdb.zdo_mut().nwk_mut().clear_child_table();
        store.store(&child_store::PersistentChildTable::default())?;
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_updates.clear();
        state.persisted_child_fingerprint = 0;
        state.child_table_persisted = true;
        state.pending_child_removal = false;
        state.delivered_child_leave = None;
        state.pending_child_reassignment = None;
        state.child_reassignment_pending = false;
        state.delivered_child_reassignment = None;
        state.pending_child_departure = None;
        state.child_departure_pending = false;
        state.child_departure_local_queued = false;
        state.child_departure_remote_submitted = None;
        state.pending_child_leave_cascade = None;
        state.child_leave_cascade_pending = false;
        Ok(())
    }

    /// Restore the authenticated child table from durable persistence.
    ///
    /// Only available on a parent role.
    pub fn restore_child_table<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, child_store::ChildStoreError> {
        self.restore_child_table_inner(store)
    }

    /// Whether a durable child Remove-Device transaction still needs service.
    pub fn child_removal_pending(&self) -> bool {
        R::parent_state(&self.role_state).pending_child_removal
    }

    /// Whether a durable child departure transaction still needs service.
    pub fn child_departure_pending(&self) -> bool {
        R::parent_state(&self.role_state).child_departure_pending
    }

    /// Durably accept a Trust Center Remove-Device command for one current
    /// child before attempting the NWK Leave transaction.
    ///
    /// Returns `Ok(true)` when a new transaction was staged and `Ok(false)`
    /// for an idempotent replay or a child that is no longer owned here.
    pub fn stage_child_removal<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        child_address: &IeeeAddress,
    ) -> Result<bool, child_store::ChildStoreError> {
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(child_address)
            .is_none()
        {
            return Ok(false);
        }
        let previous = store.load()?;
        let mut table = self.capture_child_table(previous.as_ref())?;
        if let Some(reassignment) = table.pending_reassignment()
            && reassignment.ieee_address == *child_address
        {
            self.bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .cancel_pending_indirect_kind(
                    ShortAddress(reassignment.short_address),
                    zigbee_nwk::IndirectFrameKind::RejoinResponse,
                )
                .map_err(|_| child_store::ChildStoreError::Hardware)?;
        }
        let staged = table.stage_removal(child_address)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        R::parent_state_mut(&mut self.role_state).pending_child_removal =
            table.pending_removal().is_some();
        if staged {
            R::parent_state_mut(&mut self.role_state).delivered_child_leave = None;
            R::parent_state_mut(&mut self.role_state).delivered_child_reassignment = None;
        }
        R::parent_state_mut(&mut self.role_state).child_reassignment_pending =
            table.pending_reassignment().is_some();
        Ok(staged)
    }

    /// Commit the child-address conflict intent selected by the receive path
    /// before any unsolicited Rejoin Response is allowed onto the wire.
    pub fn stage_pending_child_reassignment<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(pending) = R::parent_state(&self.role_state).pending_child_reassignment else {
            return Ok(false);
        };
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&pending.child_address)
            != Some(pending.old_short_address)
        {
            R::parent_state_mut(&mut self.role_state).pending_child_reassignment = None;
            return Ok(false);
        }
        let previous = store.load()?;
        let mut table = self.capture_child_table(previous.as_ref())?;
        let staged =
            table.stage_reassignment(&pending.child_address, pending.new_short_address.0)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_reassignment = None;
        state.child_reassignment_pending = table.pending_reassignment().is_some();
        if staged {
            state.delivered_child_reassignment = None;
        }
        Ok(staged)
    }

    /// Service one durable child-address conflict transaction.
    ///
    /// The child journal already contains the old and replacement addresses,
    /// so a reboot can retry the same unsolicited Rejoin Response without
    /// selecting a different address.
    pub async fn service_pending_child_reassignment<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildReassignmentOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_reassignment_pending {
            return Ok(child_store::ChildReassignmentOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_reassignment_pending = false;
            state.delivered_child_reassignment = None;
            return Ok(child_store::ChildReassignmentOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_reassignment().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_reassignment_pending = false;
            state.delivered_child_reassignment = None;
            return Ok(child_store::ChildReassignmentOutcome::None);
        };
        let Some(new_short_address) = pending.reassignment_address else {
            return Err(child_store::ChildStoreError::Corrupt);
        };
        let old_short_address = ShortAddress(pending.short_address);
        let new_short_address = ShortAddress(new_short_address);

        let delivered_indirect = R::parent_state(&self.role_state).delivered_child_reassignment
            == Some(old_short_address);
        if !delivered_indirect
            && self.bdb.zdo().nwk().has_pending_indirect_kind(
                old_short_address,
                zigbee_nwk::IndirectFrameKind::RejoinResponse,
            )
        {
            return Ok(child_store::ChildReassignmentOutcome::Pending {
                child_address: pending.ieee_address,
                old_short_address: old_short_address.0,
                new_short_address: new_short_address.0,
            });
        }
        let delivery = if delivered_indirect {
            zigbee_nwk::RejoinResponseDelivery::Indirect
        } else {
            match self
                .bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .send_rejoin_response(
                    old_short_address,
                    pending.ieee_address,
                    new_short_address,
                    0x00,
                    true,
                    pending.rx_on_when_idle,
                )
                .await
            {
                Ok(zigbee_nwk::RejoinResponseDelivery::Indirect) => {
                    return Ok(child_store::ChildReassignmentOutcome::Pending {
                        child_address: pending.ieee_address,
                        old_short_address: old_short_address.0,
                        new_short_address: new_short_address.0,
                    });
                }
                Ok(delivery) => delivery,
                Err(error) => {
                    return Ok(child_store::ChildReassignmentOutcome::Retry {
                        child_address: pending.ieee_address,
                        old_short_address: old_short_address.0,
                        new_short_address: new_short_address.0,
                        error,
                    });
                }
            }
        };

        {
            let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
            if nwk.known_child_by_ieee(&pending.ieee_address) != Some(new_short_address)
                && !nwk.reassign_child_address(
                    old_short_address,
                    new_short_address,
                    pending.ieee_address,
                )
            {
                return Err(child_store::ChildStoreError::Corrupt);
            }
        }
        table.complete_reassignment(&pending.ieee_address)?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_reassignment_pending = table.pending_reassignment().is_some();
        state.delivered_child_reassignment = None;
        Ok(child_store::ChildReassignmentOutcome::Completed {
            child_address: pending.ieee_address,
            old_short_address: old_short_address.0,
            new_short_address: new_short_address.0,
            delivery,
        })
    }

    /// Commit an authenticated child Leave as a durable DeviceLeft
    /// notification intent before releasing the incoming NWK replay.
    pub fn stage_pending_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(pending) = R::parent_state(&self.role_state).pending_child_departure else {
            return Ok(false);
        };
        let previous = store.load()?;
        let departed = previous
            .as_ref()
            .and_then(|table| table.child(&pending.child_address))
            .copied()
            .unwrap_or(child_store::PersistentChild {
                ieee_address: pending.child_address,
                short_address: pending.short_address.0,
                rx_on_when_idle: false,
                security_capable: true,
                is_router: false,
                end_device_timeout: child_store::DEFAULT_END_DEVICE_TIMEOUT,
                removal_pending: false,
                removal_attempts: 0,
                reassignment_address: None,
                departure_pending: false,
            });
        let mut table = self.capture_child_table(previous.as_ref())?;
        let staged = table.stage_departure(departed)?;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let previous_departure = previous
            .as_ref()
            .and_then(|table| table.pending_departure());
        let preserve_submission = previous_departure.is_some_and(|old| {
            table.pending_departure().is_some_and(|current| {
                old.ieee_address == current.ieee_address
                    && old.short_address == current.short_address
            })
        });
        let state = R::parent_state_mut(&mut self.role_state);
        state.pending_child_departure = None;
        state.child_departure_pending = table.pending_departure().is_some();
        if !preserve_submission {
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
        }
        Ok(staged)
    }

    /// Notify the Trust Center of one durably recorded child departure.
    ///
    /// The composition root must complete the incoming lifecycle replay barrier
    /// and retire the child's replay domains before calling this store-only API.
    /// Remote completion records successful local submission, not TC receipt.
    /// A failed completion write retains a volatile marker so retries within
    /// this boot only repeat the journal write; reboot may repeat submission.
    pub async fn service_pending_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildDepartureOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_departure_pending {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_departure().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        };

        // A new local membership supersedes an unsent departure. Persist the
        // current child instead of notifying the TC about its old incarnation.
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&pending.ieee_address)
            .is_some()
        {
            table = self.capture_child_table(Some(&table))?;
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = table.pending_departure().is_some();
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::None);
        }

        if R::parent_state(&self.role_state).child_departure_local_queued {
            #[cfg(feature = "router")]
            let local_indication_pending = self.pending_security_indication.is_some();
            #[cfg(not(feature = "router"))]
            let local_indication_pending = false;
            if local_indication_pending {
                return Ok(child_store::ChildDepartureOutcome::PendingLocal {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                });
            }
            #[cfg(feature = "router")]
            {
                return match self.queue_local_update_device(
                    pending.ieee_address,
                    ShortAddress(pending.short_address),
                    zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                ) {
                    Ok(()) => Ok(child_store::ChildDepartureOutcome::PendingLocal {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                    }),
                    Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                        error,
                    }),
                };
            }
            #[cfg(not(feature = "router"))]
            {
                return Ok(child_store::ChildDepartureOutcome::Retry {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                    error: zigbee_aps::ApsStatus::InvalidParameter,
                });
            }
        }

        if R::parent_state(&self.role_state).child_departure_remote_submitted
            == Some(pending.ieee_address)
        {
            table.complete_departure(&pending.ieee_address)?;
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = table.pending_departure().is_some();
            state.child_departure_remote_submitted = None;
            return Ok(child_store::ChildDepartureOutcome::Completed {
                child_address: pending.ieee_address,
                short_address: pending.short_address,
            });
        }

        match self.trust_center_mode() {
            TrustCenterMode::Distributed => {
                table.complete_departure(&pending.ieee_address)?;
                store.store(&table)?;
                self.mark_child_table_persisted();
                let state = R::parent_state_mut(&mut self.role_state);
                state.child_departure_pending = table.pending_departure().is_some();
                state.child_departure_remote_submitted = None;
                Ok(child_store::ChildDepartureOutcome::Completed {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                })
            }
            TrustCenterMode::Unknown => Ok(child_store::ChildDepartureOutcome::Retry {
                child_address: pending.ieee_address,
                short_address: pending.short_address,
                error: zigbee_aps::ApsStatus::InvalidParameter,
            }),
            TrustCenterMode::Centralized if self.bdb.zdo().aps().is_trust_center() => {
                #[cfg(feature = "router")]
                {
                    match self.queue_local_update_device(
                        pending.ieee_address,
                        ShortAddress(pending.short_address),
                        zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                    ) {
                        Ok(()) => {
                            let state = R::parent_state_mut(&mut self.role_state);
                            state.child_departure_local_queued = true;
                            state.child_departure_remote_submitted = None;
                            Ok(child_store::ChildDepartureOutcome::PendingLocal {
                                child_address: pending.ieee_address,
                                short_address: pending.short_address,
                            })
                        }
                        Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                            child_address: pending.ieee_address,
                            short_address: pending.short_address,
                            error,
                        }),
                    }
                }
                #[cfg(not(feature = "router"))]
                {
                    Ok(child_store::ChildDepartureOutcome::Retry {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                        error: zigbee_aps::ApsStatus::InvalidParameter,
                    })
                }
            }
            TrustCenterMode::Centralized => match self
                .bdb
                .zdo_mut()
                .aps_mut()
                .send_update_device(
                    &pending.ieee_address,
                    ShortAddress(pending.short_address),
                    zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft,
                )
                .await
            {
                Ok(()) => {
                    R::parent_state_mut(&mut self.role_state).child_departure_remote_submitted =
                        Some(pending.ieee_address);
                    table.complete_departure(&pending.ieee_address)?;
                    store.store(&table)?;
                    self.mark_child_table_persisted();
                    let state = R::parent_state_mut(&mut self.role_state);
                    state.child_departure_pending = table.pending_departure().is_some();
                    state.child_departure_remote_submitted = None;
                    Ok(child_store::ChildDepartureOutcome::Completed {
                        child_address: pending.ieee_address,
                        short_address: pending.short_address,
                    })
                }
                Err(error) => Ok(child_store::ChildDepartureOutcome::Retry {
                    child_address: pending.ieee_address,
                    short_address: pending.short_address,
                    error,
                }),
            },
        }
    }

    /// Remove one local Trust Center child-departure record only after the
    /// composition root has durably applied its DeviceLeft indication and
    /// completed any deferred security replay/ACK persistence.
    pub fn complete_local_child_departure<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
        child_address: &IeeeAddress,
    ) -> Result<bool, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_departure_local_queued {
            return Ok(false);
        }
        #[cfg(feature = "router")]
        if self.pending_security_indication.is_some() {
            return Err(child_store::ChildStoreError::Corrupt);
        }
        let Some(mut table) = store.load()? else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(false);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_departure().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.child_departure_pending = false;
            state.child_departure_local_queued = false;
            state.child_departure_remote_submitted = None;
            return Ok(false);
        };
        if pending.ieee_address != *child_address {
            return Err(child_store::ChildStoreError::Corrupt);
        }
        table.complete_departure(child_address)?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_departure_pending = table.pending_departure().is_some();
        state.child_departure_local_queued = false;
        state.child_departure_remote_submitted = None;
        Ok(true)
    }

    /// Commit a parent-directed remove-children Leave before transmitting any
    /// child Leave requests.
    pub fn stage_pending_child_leave_cascade<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        let Some(rejoin) = R::parent_state(&self.role_state).pending_child_leave_cascade else {
            return Ok(false);
        };
        let pending_departure = R::parent_state(&self.role_state).pending_child_departure;
        let previous = store.load()?;
        let previous_departure = previous
            .as_ref()
            .and_then(child_store::PersistentChildTable::pending_departure)
            .map(|child| child.ieee_address);
        let mut table = self.capture_child_table(previous.as_ref())?;
        let departure_staged = if let Some(pending) = pending_departure {
            let departed = previous
                .as_ref()
                .and_then(|snapshot| snapshot.child(&pending.child_address))
                .copied()
                .unwrap_or(child_store::PersistentChild {
                    ieee_address: pending.child_address,
                    short_address: pending.short_address.0,
                    rx_on_when_idle: false,
                    security_capable: true,
                    is_router: false,
                    end_device_timeout: child_store::DEFAULT_END_DEVICE_TIMEOUT,
                    removal_pending: false,
                    removal_attempts: 0,
                    reassignment_address: None,
                    departure_pending: false,
                });
            table.stage_departure(departed)?
        } else {
            false
        };
        let cascade_staged = table.stage_leave_cascade(rejoin)?;
        let staged = departure_staged || cascade_staged;
        if staged {
            store.store(&table)?;
            self.mark_child_table_persisted();
        }
        let current_departure = table.pending_departure().map(|child| child.ieee_address);
        let preserve_departure_delivery =
            previous_departure.is_some() && previous_departure == current_departure;
        {
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_leave_cascade = None;
            state.child_leave_cascade_pending = table.leave_cascade_pending();
            state.pending_child_removal = table.pending_removal().is_some();
            state.delivered_child_leave = None;
            state.pending_child_reassignment = None;
            state.child_reassignment_pending = table.pending_reassignment().is_some();
            state.delivered_child_reassignment = None;
            state.pending_child_departure = None;
            state.child_departure_pending = current_departure.is_some();
            if !preserve_departure_delivery {
                state.child_departure_local_queued = false;
                state.child_departure_remote_submitted = None;
            }
        }
        Ok(staged)
    }

    /// Service one bounded child Leave/eviction pass for a durable
    /// remove-children cascade.
    pub async fn service_pending_child_leave_cascade<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildLeaveCascadeOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).child_leave_cascade_pending {
            return Ok(child_store::ChildLeaveCascadeOutcome::None);
        }
        let _ = self.service_pending_child_removal(store).await?;
        let _ = self.service_pending_child_departure(store).await?;
        let Some(mut table) = store.load()? else {
            return Err(child_store::ChildStoreError::Corrupt);
        };
        if !table.leave_cascade_pending() {
            R::parent_state_mut(&mut self.role_state).child_leave_cascade_pending = false;
            return Ok(child_store::ChildLeaveCascadeOutcome::None);
        }
        if !table.is_empty() {
            return Ok(child_store::ChildLeaveCascadeOutcome::Progress);
        }
        let rejoin = table.leave_cascade_rejoin();
        table.complete_leave_cascade()?;
        store.store(&table)?;
        self.mark_child_table_persisted();
        let state = R::parent_state_mut(&mut self.role_state);
        state.child_leave_cascade_pending = false;
        state.pending_child_removal = false;
        Ok(child_store::ChildLeaveCascadeOutcome::Completed { rejoin })
    }

    /// Service at most one durable parent-side Remove-Device transaction.
    ///
    /// The NWK Leave request is protected by the active network key. Failed
    /// transmissions are committed and retried across reboots; after a bounded
    /// number of attempts the already-revoked child is evicted locally anyway.
    pub async fn service_pending_child_removal<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<child_store::ChildRemovalOutcome, child_store::ChildStoreError> {
        if !R::parent_state(&self.role_state).pending_child_removal {
            return Ok(child_store::ChildRemovalOutcome::None);
        }
        let Some(mut table) = store.load()? else {
            R::parent_state_mut(&mut self.role_state).pending_child_removal = false;
            return Ok(child_store::ChildRemovalOutcome::None);
        };
        table.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let Some(pending) = table.pending_removal().copied() else {
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_removal = false;
            state.delivered_child_leave = None;
            return Ok(child_store::ChildRemovalOutcome::None);
        };
        let child_address = pending.ieee_address;
        let notify_departure = table.leave_cascade_pending()
            && self.trust_center_mode() == TrustCenterMode::Centralized;
        let live_short = self.bdb.zdo().nwk().known_child_by_ieee(&child_address);
        let Some(short_address) = live_short else {
            let delivered =
                R::parent_state(&self.role_state).delivered_child_leave == Some(child_address);
            if notify_departure {
                table.complete_removal_with_departure(&child_address)?;
            } else {
                table.complete_removal(&child_address)?;
            }
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_removal = table.pending_removal().is_some();
            state.delivered_child_leave = None;
            state.child_reassignment_pending = table.pending_reassignment().is_some();
            state.delivered_child_reassignment = None;
            state.child_departure_pending = table.pending_departure().is_some();
            return Ok(child_store::ChildRemovalOutcome::Completed {
                child_address,
                short_address: pending.short_address,
                attempts: pending.removal_attempts,
                delivered,
            });
        };

        if self
            .bdb
            .zdo()
            .aps()
            .nwk()
            .indirect_queue()
            .has_pending(short_address)
        {
            return Ok(child_store::ChildRemovalOutcome::Pending {
                child_address,
                short_address: short_address.0,
                attempts: pending.removal_attempts,
            });
        }

        if pending.removal_attempts >= child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
            self.bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .remove_child_by_ieee(&child_address);
            if notify_departure {
                table.complete_removal_with_departure(&child_address)?;
            } else {
                table.complete_removal(&child_address)?;
            }
            store.store(&table)?;
            self.mark_child_table_persisted();
            let state = R::parent_state_mut(&mut self.role_state);
            state.pending_child_removal = table.pending_removal().is_some();
            state.delivered_child_leave = None;
            state.child_departure_pending = table.pending_departure().is_some();
            return Ok(child_store::ChildRemovalOutcome::Completed {
                child_address,
                short_address: short_address.0,
                attempts: pending.removal_attempts,
                delivered: false,
            });
        }

        let delivery = self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .send_leave_request(short_address, false, false)
            .await;
        match delivery {
            Ok(zigbee_nwk::LeaveRequestDelivery::Direct) => {
                let attempts = pending.removal_attempts.saturating_add(1);
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .remove_child_by_ieee(&child_address);
                if notify_departure {
                    table.complete_removal_with_departure(&child_address)?;
                } else {
                    table.complete_removal(&child_address)?;
                }
                store.store(&table)?;
                self.mark_child_table_persisted();
                let state = R::parent_state_mut(&mut self.role_state);
                state.pending_child_removal = table.pending_removal().is_some();
                state.child_departure_pending = table.pending_departure().is_some();
                Ok(child_store::ChildRemovalOutcome::Completed {
                    child_address,
                    short_address: short_address.0,
                    attempts,
                    delivered: true,
                })
            }
            Ok(zigbee_nwk::LeaveRequestDelivery::Indirect) => {
                let attempts = table.record_removal_failure(&child_address)?;
                store.store(&table)?;
                self.mark_child_table_persisted();
                R::parent_state_mut(&mut self.role_state).pending_child_removal = true;
                Ok(child_store::ChildRemovalOutcome::Pending {
                    child_address,
                    short_address: short_address.0,
                    attempts,
                })
            }
            Err(error) => {
                let attempts = table.record_removal_failure(&child_address)?;
                if attempts >= child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_child_by_ieee(&child_address);
                    if notify_departure {
                        table.complete_removal_with_departure(&child_address)?;
                    } else {
                        table.complete_removal(&child_address)?;
                    }
                    store.store(&table)?;
                    self.mark_child_table_persisted();
                    let state = R::parent_state_mut(&mut self.role_state);
                    state.pending_child_removal = table.pending_removal().is_some();
                    state.child_departure_pending = table.pending_departure().is_some();
                    Ok(child_store::ChildRemovalOutcome::Completed {
                        child_address,
                        short_address: short_address.0,
                        attempts,
                        delivered: false,
                    })
                } else {
                    store.store(&table)?;
                    self.mark_child_table_persisted();
                    R::parent_state_mut(&mut self.role_state).pending_child_removal = true;
                    Ok(child_store::ChildRemovalOutcome::Retry {
                        child_address,
                        short_address: short_address.0,
                        attempts,
                        error,
                    })
                }
            }
        }
    }

    /// Whether the live child table differs from the last snapshot committed
    /// to durable storage.
    ///
    /// Mirrors [`state_dirty`](Self::state_dirty) for the child table: a
    /// product checks it after `tick`/`process_incoming` and calls
    /// [`save_child_table_if_dirty`](Self::save_child_table_if_dirty). It
    /// becomes true on any change to the persisted fields — admission,
    /// authorization, rejoin with a new short address, End Device Timeout
    /// aging, leave, Parent Announce reconciliation or a restore — because it
    /// compares a fingerprint of the whole table rather than relying on each
    /// mutation site remembering to flag itself.
    pub fn child_table_dirty(&self) -> bool {
        let state = R::parent_state(&self.role_state);
        !state.child_table_persisted
            || state.persisted_child_fingerprint != self.bdb.zdo().nwk().child_table_fingerprint()
    }

    /// Persist the child table only when it actually changed.
    ///
    /// Returns `Ok(true)` when a snapshot was written, `Ok(false)` when the
    /// stored table was already current. This is the call a router product
    /// puts in its event loop: flash is only written on a real child lifecycle
    /// transition, never on every tick.
    pub fn save_child_table_if_dirty<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, child_store::ChildStoreError> {
        if !self.child_table_dirty() {
            return Ok(false);
        }
        self.save_child_table_inner(store)?;
        self.mark_child_table_persisted();
        Ok(true)
    }

    /// Restore a distributed-security PAN formed by this router.
    #[cfg(any(feature = "router", test))]
    fn restore_distributed_network_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router
            || !state.is_distributed_network_owner()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        state.global_counter_limit = global_limit;
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = [0xFF; 8];
        aps.aib_mut().aps_designated_coordinator = false;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Record that the live child table is now the committed snapshot.
    fn mark_child_table_persisted(&mut self) {
        let fingerprint = self.bdb.zdo().nwk().child_table_fingerprint();
        let state = R::parent_state_mut(&mut self.role_state);
        state.persisted_child_fingerprint = fingerprint;
        state.child_table_persisted = true;
    }
}

/// Test-only accessors for the parent runtime state, so parent tests reach the
/// role-specific [`ParentState`](crate::role::ParentState) through the
/// [`ParentRole`](crate::role::ParentRole) accessors rather than a common
/// field (which no longer exists on a leaf/relay device).
#[cfg(all(test, feature = "router", not(feature = "global-aps-counter")))]
impl<M: MacDriver, R: crate::role::ParentRole> ZigbeeDevice<M, R> {
    /// Whether a R22 Parent Announce is currently scheduled
    /// (`apsParentAnnounceTimer` running).
    fn parent_annce_due(&self) -> bool {
        self.bdb.zdo().parent_annce_timer_secs() != 0
    }

    /// Schedule / cancel the Parent Announce (mirrors a post-restore state).
    fn set_parent_annce_due(&mut self, due: bool) {
        if due {
            self.bdb.zdo_mut().schedule_parent_annce();
        } else {
            self.bdb.zdo_mut().cancel_parent_annce();
        }
    }

    /// Number of queued deferred Trust Center Update-Device notifications.
    fn pending_child_update_count(&self) -> usize {
        R::parent_state(&self.role_state)
            .pending_child_updates
            .len()
    }
}

/// End-device-only access to the R22 End Device Timeout **client** lifecycle
/// state.
///
/// The client state lives in [`EndDeviceState`](crate::role::EndDeviceState),
/// reached through the [`EndDeviceRole`](crate::role::EndDeviceRole) accessors,
/// so a leaf `EndDevice` is the only role that can name it — a relay/router
/// carries neither the state nor these helpers.
impl<M: MacDriver, R: crate::role::EndDeviceRole> ZigbeeDevice<M, R> {
    /// Shared access to the client End Device Timeout state.
    #[inline]
    pub(crate) fn ed_timeout(&self) -> &EndDeviceTimeoutState {
        R::ed_timeout(&self.role_state)
    }

    /// Exclusive access to the client End Device Timeout state.
    #[inline]
    pub(crate) fn ed_timeout_mut(&mut self) -> &mut EndDeviceTimeoutState {
        R::ed_timeout_mut(&mut self.role_state)
    }

    /// Reset the client lifecycle to its fresh, unjoined state.
    ///
    /// Used by Leave / factory reset via the [`DeviceRole::ed_reset`] hook and
    /// at the start of a fresh negotiation / resume.
    #[inline]
    pub(crate) fn reset_end_device_timeout_state(&mut self) {
        *self.ed_timeout_mut() = EndDeviceTimeoutState::new();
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

    // ── Network lifecycle ───────────────────────────────────

    /// Initialize and join a Zigbee network via BDB commissioning.
    ///
    /// Performs BDB initialize and the pre-network part of Network Steering.
    /// Returns the assigned short address once the network is up. The
    /// post-network unique Trust Center link-key exchange is advanced by
    /// [`Self::tick`], which emits `CommissioningComplete` on its terminal
    /// transition.
    #[inline(never)]
    pub async fn start(&mut self) -> Result<u16, event_loop::StartError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.start_coordinator_inner().await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.start_steering().await
    }

    /// Initialize and join a network through Network Steering only.
    ///
    /// This is the non-persistent counterpart of
    /// [`Self::start_or_resume_steering_with_security_store`]. It exists for
    /// legacy user-action ticks that do not carry a security store; persistent
    /// applications should use the store-backed startup API instead.
    #[inline(never)]
    pub async fn start_steering(&mut self) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        rt_trace!("[RT] start: init");
        let r = self.bdb.initialize();
        rt_trace!("[RT] bdb_init={}", if r.is_ok() { "ok" } else { "ERR" });
        if r.is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        rt_trace!("[RT] start: commission");
        let r = self.bdb.network_steering().await;
        rt_trace!("[RT] bdb_comm={}", if r.is_ok() { "ok" } else { "ERR" });
        if let Err(status) = r {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        rt_trace!("[RT] start: finish");
        self.finish_join().await
    }

    /// Initialize and form a coordinator PAN without a security store.
    ///
    /// Persistent coordinator applications should use
    /// [`Self::start_or_resume_coordinator_with_security_store`] so the network
    /// key and outgoing-counter reservation are committed before success.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_coordinator(&mut self) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.start_coordinator_inner().await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_coordinator_inner(&mut self) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        rt_trace!("[RT] start coordinator: init");
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        rt_trace!("[RT] start coordinator: form");
        self.bdb
            .network_formation()
            .await
            .map_err(event_loop::StartError::CommissioningFailed)?;
        self.finish_join().await
    }

    /// Initialize and form a distributed-security PAN as a Zigbee router.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_distributed_network(&mut self) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        self.bdb
            .network_formation()
            .await
            .map_err(event_loop::StartError::CommissioningFailed)?;
        self.finish_join().await
    }

    /// Initialize and join while durably reserving all security counters.
    ///
    /// The pre-network work (scan → join → initial Transport-Key → reserve
    /// network security → `Device_annce`) is awaited here. The post-network
    /// unique Trust Center link-key handshake is **not** awaited: on success
    /// the device is on the network and the caller must drive commissioning
    /// security to completion by calling [`Self::tick_with_security_store`]
    /// each tick/poll (GSDK network-steering / update-tc-link-key split).
    /// `CommissioningComplete { success: true }` is emitted from the tick loop
    /// only after Verify/Confirm (or a pre-R21 determination).
    #[inline(never)]
    pub async fn start_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        let r = self.bdb.initialize();
        if r.is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self
                .start_fresh_coordinator_with_security_store(store)
                .await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }

        self.start_fresh_steering_with_security_store(store).await
    }

    /// Join a new network through Network Steering with crash-safe security
    /// persistence.
    ///
    /// This future is intentionally unable to name Network Formation or any
    /// coordinator-only persistence operation. Router application frontends
    /// call it through [`Self::start_or_resume_steering_with_security_store`]
    /// so async lowering cannot merge coordinator formation into their startup
    /// state machine.
    #[inline(never)]
    async fn start_fresh_steering_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_steering_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    /// Form and persist a fresh coordinator PAN.
    ///
    /// Kept separate from Network Steering before async lowering so a router
    /// or relay composition that never calls this method cannot retain the
    /// formation future, coordinator entropy path, or formed-PAN persistence.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_fresh_coordinator_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_formation_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_fresh_distributed_network_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut persistence = CommissioningSecurityPersistence::new(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self
            .bdb
            .network_formation_with_persistence(&mut persistence)
            .await;
        if let Some(error) = persistence.take_error() {
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        if let Err(status) = result {
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        self.finish_join().await
    }

    /// Resume a committed non-coordinator network when available, otherwise
    /// join a new one through Network Steering.
    ///
    /// This is the statically selected startup entry point for end devices,
    /// forwarding relays, and parent routers. Its body contains no Network
    /// Formation call and no formed-coordinator persistence path.
    #[inline(never)]
    pub async fn start_or_resume_steering_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        if self
            .restore_steering_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            if self.secure_rejoin_pending() {
                self.configure_restored_network().await?;
                return await_in_place!(self.rejoin_with_security_store(store));
            }
            let announce_pending = self.bdb.zdo().nwk().nib().device_announce_pending;
            let address = self.rejoin_mode(!announce_pending).await?;
            if announce_pending {
                self.flush_pending_device_announce_with_security_store(store)
                    .await
                    .map_err(event_loop::StartError::PersistenceFailed)?;
                R::ed_resume(self).await;
            }
            return Ok(address);
        }

        await_in_place!(self.start_fresh_steering_with_security_store(store))
    }

    /// Resume a committed coordinator PAN when available, otherwise form and
    /// persist a fresh one.
    ///
    /// Only parent-capable role types expose this public entry point. A
    /// [`Router`](crate::role::Router) configured as an ordinary router is
    /// rejected before any persisted record or formation state is touched.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_or_resume_coordinator_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.start_or_resume_coordinator_inner(store).await
    }

    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    async fn start_or_resume_coordinator_inner<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }

        if self
            .restore_coordinator_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            return self.resume_formed_network().await;
        }

        self.start_fresh_coordinator_with_security_store(store)
            .await
    }

    /// Resume a router-owned distributed PAN or form a fresh one.
    #[cfg(any(feature = "router", test))]
    #[inline(never)]
    pub async fn start_or_resume_distributed_network_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError>
    where
        R: crate::role::ParentRole,
    {
        self.remote_reporting.clear();
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        if self.bdb.initialize().is_err() {
            return Err(event_loop::StartError::InitFailed);
        }
        if self
            .restore_distributed_network_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?
        {
            return self.resume_formed_network().await;
        }
        self.start_fresh_distributed_network_with_security_store(store)
            .await
    }

    /// Resume a committed network when available, otherwise commission a new
    /// one while using the same durable security store.
    ///
    /// Like [`Self::start_with_security_store`], commissioning of a new network
    /// leaves the unique-TCLK handshake pending; drive it via
    /// [`Self::tick_with_security_store`].
    #[inline(never)]
    pub async fn start_or_resume_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.start_or_resume_coordinator_inner(store).await;
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.start_or_resume_steering_with_security_store(store)
            .await
    }

    fn prepare_joined_identity(&mut self) -> u16 {
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        let ieee = self.bdb.zdo().nwk().nib().ieee_address;
        log::info!("[Runtime] Joined network as 0x{:04X}", addr);

        self.bdb.zdo_mut().set_local_nwk_addr(ShortAddress(addr));
        self.bdb.zdo_mut().set_local_ieee_addr(ieee);

        self.state_dirty = !self.bdb.tclk_exchange_active();
        self.secure_rejoin_retry_at = None;
        addr
    }

    #[inline(never)]
    async fn finish_join(&mut self) -> Result<u16, event_loop::StartError> {
        let addr = self.prepare_joined_identity();
        // Single choke point for the R22 End Device Timeout negotiation: every
        // real join and secured rejoin passes through here, so the initial
        // request cannot be duplicated or forgotten by an individual entry
        // point. The silent persisted resume does *not* call this and uses
        // `resume_end_device_timeout` instead. Dispatched statically so only an
        // `EndDevice` runs (and links) the client negotiation.
        R::ed_begin_negotiation(self).await;
        Ok(addr)
    }

    /// Rejoin a previously-joined network using stored NWK credentials.
    ///
    /// Uses a silent resume approach: restores MAC-layer addresses (PAN ID,
    /// short address, channel) so the device can immediately start polling
    /// its parent and responding to frames without scanning, associating, or
    /// broadcasting Device_annce.
    ///
    /// This avoids the NWK Rejoin Request/Response exchange which some
    /// coordinators (e.g. ZHA/EZSP) handle unreliably. If the parent has
    /// disappeared, the caller should fall back to `start()` for a full
    /// BDB steering join.
    ///
    /// Call `restore_security_state()` first — it sets up NIB, security keys,
    /// and marks `node_is_on_a_network = true`.
    #[inline(never)]
    pub async fn rejoin(&mut self) -> Result<u16, event_loop::StartError> {
        self.rejoin_mode(true).await
    }

    async fn rejoin_mode(
        &mut self,
        resume_end_device: bool,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        log::info!("[Runtime] Resuming on previous network…");
        let addr = self.configure_restored_network().await?;

        // Mark as joined so NWK/ZDO accept frames
        self.bdb.zdo_mut().nwk_mut().set_joined(true);

        // A router must resume MAC router operation before announcing itself:
        // otherwise it advertises a routing device that never starts its
        // receiver or accepts children.
        #[cfg(any(feature = "router", test))]
        self.restore_router_operation().await?;

        // Silent resume keeps the stored parent relationship, so the cheapest
        // keepalive the parent advertised is enough to refresh the child
        // timer — no fresh negotiation is needed. Dispatched statically so only
        // an `EndDevice` runs (and links) the client resume.
        if resume_end_device {
            R::ed_resume(self).await;
        }

        self.state_dirty = true;
        self.secure_rejoin_retry_at = None;
        Ok(addr)
    }

    /// Restart a persisted coordinator PAN without creating a parent
    /// relationship or generating fresh security material.
    ///
    /// [`restore_security_state`](Self::restore_security_state) has already
    /// installed the persisted NWK key and reserved a fresh outgoing-counter
    /// range. This method restores only the MAC coordinator operation and
    /// local addresses. Joining is deliberately closed after reboot until the
    /// application explicitly opens it again.
    #[cfg(any(feature = "router", test))]
    async fn resume_formed_network(&mut self) -> Result<u16, event_loop::StartError> {
        let nib = self.bdb.zdo().nwk().nib();
        let addr = nib.network_address;
        let channel = nib.logical_channel;
        let pan_id = nib.pan_id;
        let parent = nib.parent_address;
        if addr != ShortAddress::COORDINATOR || nib.depth != 0 || parent != ShortAddress(0xFFFF) {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }

        log::info!(
            "[Runtime] Resuming formed PAN=0x{:04X} ch={}",
            pan_id.0,
            channel
        );

        let hw_ieee = match self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_get(zigbee_mac::PibAttribute::MacExtendedAddress)
            .await
        {
            Ok(zigbee_mac::PibValue::ExtendedAddress(address)) => address,
            _ => return Err(event_loop::StartError::InitFailed),
        };
        let restored_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if restored_ieee != [0; 8] && restored_ieee != hw_ieee {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }

        let mac = self.bdb.zdo_mut().nwk_mut().mac_mut();
        mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(channel),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(pan_id),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress::COORDINATOR),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress(0xFFFF)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordExtendedAddress,
            zigbee_mac::PibValue::ExtendedAddress([0; 8]),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociatedPanCoord,
            zigbee_mac::PibValue::Bool(false),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacRxOnWhenIdle,
            zigbee_mac::PibValue::Bool(true),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociationPermit,
            zigbee_mac::PibValue::Bool(false),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_start(zigbee_mac::MlmeStartRequest {
            pan_id,
            channel,
            beacon_order: 15,
            superframe_order: 15,
            pan_coordinator: true,
            battery_life_ext: false,
        })
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;

        {
            let nwk = self.bdb.zdo_mut().nwk_mut();
            nwk.nib_mut().ieee_address = hw_ieee;
            nwk.nib_mut().permit_joining = false;
            nwk.nib_mut().permit_joining_duration = 0;
            nwk.set_joined(true);
        }
        self.bdb
            .zdo_mut()
            .set_local_nwk_addr(ShortAddress::COORDINATOR);
        self.bdb.zdo_mut().set_local_ieee_addr(hw_ieee);
        self.state_dirty = true;
        self.secure_rejoin_retry_at = None;
        Ok(ShortAddress::COORDINATOR.0)
    }

    async fn configure_restored_network(&mut self) -> Result<u16, event_loop::StartError> {
        let nib = self.bdb.zdo().nwk().nib();
        let addr = nib.network_address.0;
        let channel = nib.logical_channel;
        let pan_id = nib.pan_id;
        let parent = nib.parent_address;

        log::info!(
            "[Runtime] Resume: addr=0x{:04X} PAN=0x{:04X} ch={} parent=0x{:04X}",
            addr,
            pan_id.0,
            channel,
            parent.0
        );

        let mac = self.bdb.zdo_mut().nwk_mut().mac_mut();
        mac.mlme_set(
            zigbee_mac::PibAttribute::PhyCurrentChannel,
            zigbee_mac::PibValue::U8(channel),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacPanId,
            zigbee_mac::PibValue::PanId(PanId(pan_id.0)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacShortAddress,
            zigbee_mac::PibValue::ShortAddress(ShortAddress(addr)),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacCoordShortAddress,
            zigbee_mac::PibValue::ShortAddress(parent),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;
        mac.mlme_set(
            zigbee_mac::PibAttribute::MacAssociatedPanCoord,
            zigbee_mac::PibValue::Bool(true),
        )
        .await
        .map_err(|_| event_loop::StartError::InitFailed)?;

        let hw_ieee = match self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_get(zigbee_mac::PibAttribute::MacExtendedAddress)
            .await
        {
            Ok(zigbee_mac::PibValue::ExtendedAddress(address)) => address,
            _ => return Err(event_loop::StartError::InitFailed),
        };
        let restored_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if restored_ieee != [0; 8] && restored_ieee != hw_ieee {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }
        self.bdb.zdo_mut().nwk_mut().nib_mut().ieee_address = hw_ieee;
        self.bdb.zdo_mut().set_local_nwk_addr(ShortAddress(addr));
        self.bdb.zdo_mut().set_local_ieee_addr(hw_ieee);
        log::info!("[Runtime] NIB IEEE set from MAC: {:02X?}", hw_ieee);
        Ok(addr)
    }

    /// Re-establish the parent relationship with a secured NWK rejoin.
    ///
    /// Unlike [`Self::rejoin`], this performs the over-the-air Rejoin
    /// Request/Response exchange. Use it when a parent sends a Leave command
    /// with the rejoin bit set or when silent resume can no longer poll.
    #[inline(never)]
    pub async fn secure_rejoin(&mut self) -> Result<u16, event_loop::StartError> {
        let mut volatile_commit = |_| true;
        self.secure_rejoin_with_replay_commit(&mut volatile_commit)
            .await
    }

    /// Rejoin using the persisted security regime.
    ///
    /// R22 secure rejoin is always attempted first. A failed secure rejoin may
    /// fall back to an unsecured Trust Center rejoin only for a centralized
    /// network whose persisted Table 6 link-key type is centralized.
    pub async fn rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match Self::rejoin_fallback_policy(store)? {
            RejoinFallback::NotRejoinable => Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            )),
            RejoinFallback::SecureOnly => {
                await_in_place!(self.staged_secure_rejoin_with_security_store(store))
            }
            RejoinFallback::TrustCenterRejoin => {
                await_in_place!(self.secure_then_trust_center_rejoin_with_security_store(store))
            }
        }
    }

    /// One scheduled rejoin attempt's secured stages (R22 §3.6.1.4.2 / BDB
    /// §7.1): a secured rejoin on the last operating channel, then — only if
    /// that over-the-air exchange failed — a secured rejoin over the widened
    /// channel sets (all channels when the sets are the home channel).
    ///
    /// The stages share one await site so the secured-rejoin future is
    /// embedded once.
    async fn staged_secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        let mut widened = false;
        loop {
            self.bdb.set_rejoin_scan_widened(widened);
            let result = await_in_place!(self.secure_rejoin_with_security_store(store));
            match result {
                Err(event_loop::StartError::CommissioningFailed(_)) if !widened => widened = true,
                other => return other,
            }
        }
    }

    /// Secured rejoin with the persisted fallback policy, for application
    /// driven recovery (Leave-with-rejoin, lost parent).
    ///
    /// Behaves like [`Self::rejoin_with_security_store`] for a commissioned
    /// centralized end device or router — a failed secured rejoin falls back
    /// to an unsecured Trust Center rejoin — but, unlike it, keeps the plain
    /// secured attempt (no fallback) for a distributed or self-formed network
    /// instead of rejecting the request.
    pub async fn secure_rejoin_with_fallback_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match Self::rejoin_fallback_policy(store)? {
            RejoinFallback::TrustCenterRejoin => {
                await_in_place!(self.secure_then_trust_center_rejoin_with_security_store(store))
            }
            RejoinFallback::NotRejoinable | RejoinFallback::SecureOnly => {
                await_in_place!(self.secure_rejoin_with_security_store(store))
            }
        }
    }

    /// Classify the persisted record without keeping it alive across the
    /// rejoin awaits (the full record would otherwise sit in every caller's
    /// future for the whole multi-second exchange).
    fn rejoin_fallback_policy<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<RejoinFallback, event_loop::StartError> {
        let state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        Ok(Self::classify_rejoin_fallback(&state))
    }

    fn classify_rejoin_fallback(state: &PersistentSecurityState) -> RejoinFallback {
        if !state.commissioned || state.is_formed_network() {
            RejoinFallback::NotRejoinable
        } else if state.node_join_link_key_type.is_distributed() {
            RejoinFallback::SecureOnly
        } else {
            RejoinFallback::TrustCenterRejoin
        }
    }

    /// Whether replay floors of a received frame can be committed durably.
    ///
    /// Between the network-security reservation and the Confirm-Key commit
    /// (the unique-TCLK exchange window) the persisted record is deliberately
    /// uncommissioned. The journal refuses replay floors for such a record
    /// and a reboot discards it in favour of fresh steering, so floors
    /// learned in that window can only be volatile. Treating the impossible
    /// durable commit as a failure fail-stopped a node whose parent
    /// re-delivered the join Transport-Key or relayed a broadcast while the
    /// exchange was still running. Every other state keeps the fail-closed
    /// durable requirement.
    fn replay_floors_can_be_durable<S: SecurityStateStore>(
        &self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        if !self.bdb.tclk_exchange_active() {
            return Ok(true);
        }
        Ok(store.load()?.is_none_or(|state| state.commissioned))
    }

    /// Load the persisted record, requiring it to exist and validate.
    ///
    /// Shared by every rejoin step so the store read, presence check and
    /// validation exist once per store type.
    #[inline(never)]
    fn load_valid_security_state<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<PersistentSecurityState, SecurityStoreError> {
        let state = store.load()?.ok_or(SecurityStoreError::NotFound)?;
        state.validate()?;
        Ok(state)
    }

    async fn secure_then_trust_center_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        match await_in_place!(self.staged_secure_rejoin_with_security_store(store)) {
            // A Trust Center rejoin only helps when the network was heard
            // (the node may have missed a key update). With no beacon on any
            // channel a third scan would only lengthen the outage.
            Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NoScanResponse,
            )) => {
                return Err(event_loop::StartError::CommissioningFailed(
                    zigbee_bdb::BdbStatus::NoScanResponse,
                ));
            }
            // Only a failed over-the-air exchange may widen to the unsecured
            // Trust Center rejoin; persistence failures stop here.
            Err(event_loop::StartError::CommissioningFailed(status)) => {
                log::info!(
                    "[Runtime] Secured rejoin failed ({:?}); falling back to Trust Center rejoin",
                    status
                );
            }
            other => return other,
        }
        // The Trust Center rejoin scans the widened sets as well.
        self.bdb.set_rejoin_scan_widened(true);
        self.trust_center_rejoin_fallback_with_security_store(store)
            .await
    }

    /// Perform the unsecured Trust Center rejoin directly, without the
    /// secured attempt that normally precedes it.
    ///
    /// This is a maintenance/validation entry point for the centralized
    /// fallback path that
    /// [`Self::secure_rejoin_with_fallback_with_security_store`] only reaches
    /// after a secured rejoin has failed. It applies the same persisted
    /// policy, counter reservation and rollback as that fallback, and scans
    /// only the last operating channel. A record that does not permit an
    /// unsecured Trust Center rejoin (distributed security, self-formed or
    /// not commissioned) is rejected with
    /// [`BdbStatus::NotPermitted`](zigbee_bdb::BdbStatus::NotPermitted)
    /// before anything is transmitted.
    pub async fn trust_center_rejoin_only_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        if Self::rejoin_fallback_policy(store)? != RejoinFallback::TrustCenterRejoin {
            return Err(event_loop::StartError::CommissioningFailed(
                zigbee_bdb::BdbStatus::NotPermitted,
            ));
        }
        self.bdb.set_rejoin_scan_widened(false);
        await_in_place!(self.trust_center_rejoin_fallback_with_security_store(store))
    }

    async fn trust_center_rejoin_fallback_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        // Reload after the secured attempt: its failure path refreshed the
        // stored counters, and the record is only needed from here on.
        let state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        if Self::classify_rejoin_fallback(&state) != RejoinFallback::TrustCenterRejoin {
            return Err(event_loop::StartError::PersistenceFailed(
                SecurityStoreError::Corrupt,
            ));
        }
        // The secured attempt may have moved the MAC to a candidate channel.
        // Restore the persisted parent-facing PIB values before starting the
        // unsecured centralized fallback.
        self.configure_restored_network().await?;
        self.bdb.attributes_mut().node_is_on_a_network = true;
        self.trust_center_rejoin_with_security_store(store, &state)
            .await
    }

    async fn secure_rejoin_with_replay_commit<F>(
        &mut self,
        replay_commit: &mut F,
    ) -> Result<u16, event_loop::StartError>
    where
        F: FnMut(zigbee_nwk::security::NwkReplayCounter) -> bool,
    {
        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let result = match self
            .bdb
            .rejoin_previous_network_with_replay_commit(replay_commit)
            .await
        {
            Ok(()) => Ok(self.prepare_joined_identity()),
            Err(status) => Err(event_loop::StartError::CommissioningFailed(status)),
        };
        #[cfg(any(feature = "router", test))]
        let mut result = result;
        #[cfg(any(feature = "router", test))]
        {
            if result.is_ok()
                && let Err(error) = self.restore_router_operation().await
            {
                result = Err(error);
            }
        }
        if result.is_ok() {
            if let Err(error) = self.send_device_annce().await {
                log::warn!(
                    "[Runtime] Device_annce after secured rejoin failed: {:?}",
                    error
                );
            }
            R::ed_begin_negotiation(self).await;
            self.secure_rejoin_retry_at = None;
        } else {
            self.schedule_secure_rejoin_retry();
        }
        result
    }

    /// Resume MAC router operation after a resume or secured rejoin.
    ///
    /// Fresh BDB steering already issues NLME-START-ROUTER; the persisted
    /// resume and rejoin paths skip commissioning entirely, so the router has
    /// to be restarted here. End devices and coordinators are unaffected.
    ///
    /// A router that cannot start is reported as a start failure instead of
    /// being left half-operational: the device would otherwise look like a
    /// router to the network while never enabling its receiver or accepting
    /// children. On failure the joined flag is cleared so the stack stops
    /// transmitting as if it were on the network; the commissioned
    /// credentials are kept so the caller can retry a resume or fall back to
    /// steering.
    ///
    /// `StartError` deliberately gains no new variant here — downstream
    /// applications match it exhaustively — so the NWK status is logged and
    /// mapped onto [`event_loop::StartError::InitFailed`].
    #[cfg(any(feature = "router", test))]
    async fn restore_router_operation(&mut self) -> Result<(), event_loop::StartError> {
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Router {
            return Ok(());
        }
        match self.bdb.zdo_mut().nwk_mut().nlme_start_router().await {
            Ok(()) => {
                log::info!("[Runtime] Router operation restored after resume");
                Ok(())
            }
            Err(status) => {
                rt_trace!("[RT] start_router=err {:?}", status);
                log::error!(
                    "[Runtime] NLME-START-ROUTER failed after resume: {:?}",
                    status
                );
                self.bdb.zdo_mut().nwk_mut().set_joined(false);
                Err(event_loop::StartError::InitFailed)
            }
        }
    }

    /// Perform a secured NWK rejoin while preserving crash-safe counters and
    /// persisting any new short address or parent selected by the network.
    #[inline(never)]
    pub async fn secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<u16, event_loop::StartError> {
        self.refresh_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        self.persist_rejoin_pending(store, true)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        // A previous failed attempt rolled the BDB "on a network" flag back;
        // the commissioned record just validated above is what authorizes
        // this attempt, as for the Trust Center fallback. Without this every
        // retry after the first failure ended in NotOnNetwork without
        // transmitting anything.
        self.bdb.attributes_mut().node_is_on_a_network = true;

        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        // Incoming NWK replay floors are RAM-only; the rejoin exchange only
        // records them in the NWK replay table.
        let rejoin = {
            let mut commit_replay = |_: zigbee_nwk::security::NwkReplayCounter| true;
            await_in_place!(
                self.bdb
                    .rejoin_previous_network_with_replay_commit(&mut commit_replay)
            )
        };
        if let Err(status) = rejoin {
            self.schedule_secure_rejoin_retry();
            self.refresh_security_state(store)
                .map_err(event_loop::StartError::PersistenceFailed)?;
            return Err(event_loop::StartError::CommissioningFailed(status));
        }
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        let mut state = Self::load_valid_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;

        // A secured rejoin re-selects a parent, so the negotiation the NWK
        // layer just reset (and whatever the new parent has already answered)
        // is committed together with the new parent address.
        Self::copy_rejoined_location(&mut state, self.bdb.zdo().nwk().nib());
        state.rejoin_pending = false;
        state.device_announce_pending = true;
        state.parent_link_provisional = false;
        if let Err(error) = store.store(&state) {
            self.bdb.zdo_mut().nwk_mut().set_joined(false);
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }

        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.device_announce_pending = true;
            nib.parent_link_provisional = false;
        }
        self.prepare_joined_identity();
        #[cfg(any(feature = "router", test))]
        {
            if let Err(error) = self.restore_router_operation().await {
                self.schedule_secure_rejoin_retry();
                return Err(error);
            }
        }
        self.flush_pending_device_announce_with_security_store(store)
            .await
            .map_err(event_loop::StartError::PersistenceFailed)?;
        R::ed_begin_negotiation(self).await;
        self.refresh_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;

        Ok(addr)
    }

    async fn trust_center_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        previous_state: &PersistentSecurityState,
    ) -> Result<u16, event_loop::StartError> {
        self.remote_reporting.clear();
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let live_current = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        let live_limit = self.bdb.zdo().nwk().nib().outgoing_frame_counter_limit;
        self.set_network_key_persistence_enabled(true);

        let accepted = match self.bdb.trust_center_rejoin_previous_network().await {
            Err(status) => Err(event_loop::StartError::CommissioningFailed(status)),
            Ok(()) => match self.pending_network_key_replay() {
                None => Err(event_loop::StartError::PersistenceFailed(
                    SecurityStoreError::Corrupt,
                )),
                Some(replay) => self
                    .persist_trust_center_rejoin_network(store, replay)
                    .map_err(event_loop::StartError::PersistenceFailed),
            },
        };
        if let Err(error) = accepted {
            return Err(self.restore_after_failed_trust_center_rejoin(
                previous_state,
                live_current,
                live_limit,
                error,
            ));
        }
        let addr = self.bdb.zdo().nwk().nib().network_address.0;
        self.complete_network_key_persistence().await;

        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.device_announce_pending = true;
            nib.parent_link_provisional = true;
        }
        if let Err(error) = self.persist_rejoin_pending(store, false) {
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        self.prepare_joined_identity();
        #[cfg(any(feature = "router", test))]
        {
            if let Err(error) = self.restore_router_operation().await {
                self.schedule_secure_rejoin_retry();
                return Err(error);
            }
        }
        self.flush_pending_device_announce_with_security_store(store)
            .await
            .map_err(event_loop::StartError::PersistenceFailed)?;
        R::ed_begin_negotiation(self).await;
        if let Err(error) = self.refresh_security_state(store) {
            self.schedule_secure_rejoin_retry();
            return Err(event_loop::StartError::PersistenceFailed(error));
        }
        Ok(addr)
    }

    /// Roll a failed Trust Center rejoin back to the persisted network
    /// security and arm the secured-rejoin retry. Returns the error to
    /// report: `error`, or the restore failure if the persisted record can no
    /// longer be installed (in which case no retry is scheduled).
    fn restore_after_failed_trust_center_rejoin(
        &mut self,
        previous_state: &PersistentSecurityState,
        live_current: u32,
        live_limit: u32,
        error: event_loop::StartError,
    ) -> event_loop::StartError {
        self.abort_network_key_persistence();
        if let Err(restore) =
            self.install_restored_network_security(previous_state, live_current, live_limit)
        {
            return event_loop::StartError::PersistenceFailed(restore);
        }
        // The BDB failure paths already left the NWK off-network; clearing
        // it again is idempotent and covers the post-accept failures.
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        self.schedule_secure_rejoin_retry();
        error
    }

    /// Copy the network position a successful rejoin selected from the NIB.
    ///
    /// Shared by the secured and Trust Center rejoin checkpoints. The NIB's
    /// own notion of `nwkUpdateId` validity is round-tripped: a rejoin that
    /// started from an unknown update state and has not yet learned one must
    /// not be persisted as an authoritative `0`.
    #[inline(never)]
    fn copy_rejoined_location(state: &mut PersistentSecurityState, nib: &zigbee_nwk::nib::Nib) {
        state.extended_pan_id = nib.extended_pan_id;
        state.pan_id = nib.pan_id.0;
        state.short_address = nib.network_address.0;
        state.channel = nib.logical_channel;
        state.depth = nib.depth;
        state.parent_address = nib.parent_address.0;
        match nib.nwk_update_id() {
            Some(update_id) => {
                state.update_id = update_id;
                state.update_id_valid = true;
            }
            None => {
                state.update_id = 0;
                state.update_id_valid = false;
            }
        }
        state.parent_information = nib.parent_information;
        state.parent_information_valid = nib.parent_information_valid;
        state.end_device_timeout = nib.end_device_timeout;
    }

    fn persist_trust_center_rejoin_network<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        replay: zigbee_aps::security::ApsReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        let mut state = Self::load_valid_security_state(store)?;
        if Self::classify_rejoin_fallback(&state) != RejoinFallback::TrustCenterRejoin
            || (!state.tclk_present && !state.legacy_default_tclk)
        {
            return Err(SecurityStoreError::Corrupt);
        }

        let (network_key, key_sequence) = self
            .bdb
            .zdo()
            .nwk()
            .security()
            .active_key()
            .map(|entry| (entry.key, entry.seq_number))
            .ok_or(SecurityStoreError::Corrupt)?;
        let nib = self.bdb.zdo().nwk().nib();
        let current = core::cmp::max(nib.outgoing_frame_counter, state.global_counter_limit);
        let limit = current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;

        Self::copy_rejoined_location(&mut state, nib);
        state.ieee_address = nib.ieee_address;
        state.network_key = network_key;
        state.key_sequence = key_sequence;
        state.staged_network_key_present = false;
        state.staged_network_key = [0; 16];
        state.staged_key_sequence = 0;
        state.secondary_network_key_is_previous = false;
        state.network_key_forwarding_pending = false;
        state.global_counter_limit = limit;
        state.rejoin_pending = true;
        state.device_announce_pending = true;
        state.parent_link_provisional = true;

        let mut legacy_tclk_install = None;
        if state.tclk_present {
            let tclk = self
                .bdb
                .zdo()
                .aps()
                .security()
                .find_key(
                    &state.trust_center_address,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .ok_or(SecurityStoreError::Corrupt)?;
            if tclk.key != state.trust_center_link_key
                || tclk.outgoing_frame_counter > state.tclk_counter_limit
            {
                return Err(SecurityStoreError::Corrupt);
            }
            if !matches!(
                replay.origin,
                zigbee_aps::security::ApsReplayOrigin::KeyPair {
                    partner,
                    key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                } if partner == state.trust_center_address
            ) {
                return Err(SecurityStoreError::Corrupt);
            }
            state.tclk_incoming_counter =
                core::cmp::max(tclk.incoming_frame_counter, replay.counter);
            state.tclk_incoming_counter_valid = true;
        } else {
            let trust_center_address = self.bdb.zdo().aps().aib().aps_trust_center_address;
            if !state.legacy_default_tclk
                || trust_center_address == [0u8; 8]
                || trust_center_address == [0xFFu8; 8]
                || !matches!(
                    replay.origin,
                    zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { source }
                        if source == trust_center_address
                )
            {
                return Err(SecurityStoreError::Corrupt);
            }
            let current = state.tclk_counter_limit;
            let tclk_limit = current
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?;
            state.tclk_present = true;
            state.legacy_default_tclk = false;
            state.trust_center_address = trust_center_address;
            state.trust_center_link_key = zigbee_aps::security::DEFAULT_TC_LINK_KEY;
            state.tclk_counter_limit = tclk_limit;
            state.tclk_incoming_counter = replay.counter;
            state.tclk_incoming_counter_valid = true;
            legacy_tclk_install = Some(zigbee_aps::security::ApsLinkKeyEntry {
                partner_address: trust_center_address,
                key: zigbee_aps::security::DEFAULT_TC_LINK_KEY,
                key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                outgoing_frame_counter: current,
                outgoing_frame_counter_limit: tclk_limit,
                incoming_frame_counter: replay.counter,
                incoming_frame_counter_valid: true,
            });
        }

        state.validate()?;
        if let Some(entry) = legacy_tclk_install {
            if self.bdb.zdo().aps().security().key_count()
                >= zigbee_aps::security::MAX_KEY_TABLE_ENTRIES
            {
                return Err(SecurityStoreError::Full);
            }
            store.store(&state)?;
            self.bdb
                .zdo_mut()
                .aps_mut()
                .security_mut()
                .add_key(entry)
                .map_err(|_| SecurityStoreError::Full)?;
        } else {
            store.store(&state)?;
        }
        let installed = self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(current, limit);
        debug_assert!(installed);
        Ok(())
    }

    /// Leave the current Zigbee network.
    pub async fn leave(&mut self) -> Result<(), event_loop::StartError> {
        log::info!("[Runtime] Leaving network…");
        if self
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nlme_leave(false)
            .await
            .is_err()
        {
            log::warn!("[Runtime] Leave notification failed; clearing local state");
            let _ = self.bdb.zdo_mut().nlme_reset(false);
        }
        self.mark_left();
        log::info!("[Runtime] Left network");
        Ok(())
    }

    fn mark_left(&mut self) {
        self.clear_network_runtime_state();
        self.state_dirty = true;
    }

    /// Drop an initial join that lost its network before commissioning
    /// committed, keeping the outgoing NWK counter as an exhausted floor
    /// (the same rule as [`factory_reset_stack`](Self::factory_reset_stack)).
    /// Whether the persisted record proves that no network was committed yet:
    /// none at all, or the staged record of an initial commissioning whose
    /// unique-TCLK exchange has not confirmed. A load error is not such
    /// proof (the caller keeps failing closed on it). Out of line: the loaded
    /// record stays in this frame.
    #[inline(never)]
    fn commissioning_uncommitted<S: SecurityStateStore>(store: &mut S) -> bool {
        store
            .load()
            .is_ok_and(|state| state.is_none_or(|state| !state.commissioned))
    }

    fn abandon_uncommitted_commissioning(&mut self) {
        let counter_floor = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        self.bdb.abandon_initial_commissioning();
        self.mark_left();
        let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
        if nib.outgoing_frame_counter < counter_floor {
            let installed = nib.set_frame_counter_reservation(counter_floor, counter_floor);
            debug_assert!(installed);
        }
    }

    /// Clear every piece of runtime state bound to the network being left.
    ///
    /// This is the single teardown shared by a local Leave, an accepted
    /// Mgmt_Leave / NWK Leave, and both factory-reset paths, so none of them
    /// can keep a stale binding response, deferred leave, queued ZCL response,
    /// APS persistence transaction, key, or rejoin timer behind.
    #[inline(never)]
    fn clear_network_runtime_state(&mut self) {
        self.binding_persistence.response = None;
        self.deferred_mgmt_leave = None;
        self.trust_center_removal_pending = false;
        // Responses were addressed on the network being left.
        self.pending_responses.clear();
        self.bdb.attributes_mut().node_is_on_a_network = false;
        self.bdb.zdo_mut().nwk_mut().set_joined(false);
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.abort_data_persistence();
        aps.discard_pending_aps_ack();
        aps.binding_table_mut().clear();
        aps.group_table_mut().clear();
        aps.security_mut().clear_keys();
        // The next network may have another Trust Center: a Leave without
        // rejoin (local, Mgmt_Leave, TC Remove-Device, failed TCLK exchange)
        // must not keep the old address (`Aib::forget_trust_center`).
        aps.aib_mut().forget_trust_center();
        self.reset_identify_clusters();
        // The interview belongs to the network that was just left; the next
        // coordinator re-runs it from scratch.
        self.remote_reporting.clear();
        self.secure_rejoin_retry_at = None;
        #[cfg(feature = "green-power")]
        self.green_power.clear();
        R::ed_reset(self);
    }

    /// Shared factory-reset core: BDB reset plus the full runtime teardown.
    ///
    /// NLME-RESET rebuilds the NIB, zeroing the outgoing NWK frame counter.
    /// The counter reached so far is reinstalled as an exhausted reservation
    /// (`current == limit`): nothing can be sent until commissioning reserves
    /// a new window, and that reservation starts at or above this floor
    /// (R22 §4.3.1.1 forbids reusing a counter value with a key), even when
    /// no durable security store backs the reset.
    #[inline(never)]
    async fn factory_reset_stack(
        &mut self,
        announce_leave: bool,
    ) -> Result<(), zigbee_bdb::BdbStatus> {
        let counter_floor = self.bdb.zdo().nwk().nib().outgoing_frame_counter;
        let result = if announce_leave {
            self.bdb.factory_reset().await
        } else {
            self.bdb.factory_reset_locally().await
        };
        self.clear_network_runtime_state();
        self.basic_cluster.reset_to_factory_defaults();
        let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
        if nib.outgoing_frame_counter < counter_floor {
            let installed = nib.set_frame_counter_reservation(counter_floor, counter_floor);
            debug_assert!(installed);
        }
        result
    }

    /// Factory reset: leave network, clear all state, wipe NV.
    ///
    /// After this the device is in a "fresh out of box" state and
    /// must be commissioned again. Runs the same teardown as
    /// [`factory_reset_with_security_store`](Self::factory_reset_with_security_store)
    /// and marks the state dirty so the application persists the reset.
    ///
    /// With legacy NV, every network item is removed except
    /// `NwkFrameCounter`, which is kept as the outgoing-counter floor so a
    /// later commissioning cannot reuse counter values.
    pub async fn factory_reset(&mut self, nv: Option<&mut dyn NvStorage>) {
        log::info!("[Runtime] Factory reset…");

        let _ = self.factory_reset_stack(true).await;

        // Clear NV storage if provided
        if let Some(nv) = nv {
            let items = [
                NvItemId::NwkPanId,
                NvItemId::NwkChannel,
                NvItemId::NwkShortAddress,
                NvItemId::NwkExtendedPanId,
                NvItemId::NwkIeeeAddress,
                NvItemId::NwkKey,
                NvItemId::NwkKeySeqNum,
                NvItemId::NwkDepth,
                NvItemId::NwkParentAddress,
                NvItemId::NwkUpdateId,
                NvItemId::BdbNodeIsOnNetwork,
                NvItemId::BdbCommissioningMode,
                NvItemId::BdbPrimaryChannelSet,
                NvItemId::BdbSecondaryChannelSet,
                NvItemId::BdbCommissioningGroupId,
                NvItemId::ApsBindingTable,
                NvItemId::ApsGroupTable,
            ];
            for id in &items {
                let _ = nv.delete(*id);
            }
        }

        self.state_dirty = true;
        log::info!("[Runtime] Factory reset complete");
    }

    // ── User action API ─────────────────────────────────────

    /// Queue a user action (e.g., from a button press).
    /// Will be processed on the next call to `tick()`.
    pub fn user_action(&mut self, action: UserAction) {
        self.pending_action = Some(action);
    }

    /// Take the next parsed APSME security command awaiting Trust Center
    /// policy.
    #[cfg(feature = "router")]
    pub fn take_pending_security_indication(
        &mut self,
    ) -> Option<zigbee_aps::apsme::ApsmeSecurityIndication> {
        self.pending_security_indication.take()
    }

    // ── Query state ─────────────────────────────────────────

    /// Whether the device is currently joined to a network.
    pub fn is_joined(&self) -> bool {
        self.bdb.is_on_network() && self.bdb.zdo().nwk().is_joined()
    }

    /// Protocol exchanges which must stay responsive instead of entering a
    /// long radio-off wait. Hardware queue/ACK quiescence is checked by the MAC.
    pub fn has_pending_protocol_work(&self) -> bool {
        self.has_pending_exchange_work() || self.bdb.zdo().aps().has_pending_ack()
    }

    /// Whether the only pending protocol work is waiting for APS
    /// acknowledgements of unicasts that are already on air.
    ///
    /// Such a wait needs no CPU between parent polls: the acknowledgement
    /// is queued at the parent and fetched by the next poll, and the APS
    /// retransmission timer runs on the monotonic clock
    /// ([`zigbee_aps::APS_ACK_WAIT_DURATION_US`]), so a sleepy device may
    /// light-sleep through it. A fragmented transmission, a key exchange, a
    /// rejoin, a user action or queued responses are not included.
    pub fn awaits_aps_ack_only(&self) -> bool {
        !self.has_pending_exchange_work() && self.bdb.zdo().aps().awaits_unicast_ack_only()
    }

    fn has_pending_exchange_work(&self) -> bool {
        self.bdb.tclk_exchange_active()
            || self.secure_rejoin_pending()
            || self.pending_action.is_some()
            || !self.pending_responses.is_empty()
    }

    /// Request (or stop requesting) an APS acknowledgement on unicast
    /// attribute reports. Off by default. With it on, every unicast report
    /// is end-to-end evidence: a parent that MAC-acknowledges polls and
    /// frames but delivers nothing shows up in
    /// [`consecutive_aps_ack_failures`](Self::consecutive_aps_ack_failures).
    /// Group and broadcast destinations never request an ACK.
    pub fn set_report_aps_ack(&mut self, enabled: bool) {
        self.report_aps_ack = enabled;
    }

    /// Acknowledged unicasts that exhausted every APS retry since the last
    /// APS ACK arrived (or since [`clear_aps_ack_failures`](Self::clear_aps_ack_failures)).
    pub fn consecutive_aps_ack_failures(&self) -> u8 {
        self.bdb.zdo().aps().consecutive_ack_failures()
    }

    /// Forget accumulated end-to-end APS failures, e.g. after a rejoin.
    pub fn clear_aps_ack_failures(&mut self) {
        self.bdb.zdo_mut().aps_mut().clear_ack_failures();
    }

    /// Whether a coordinator-requested secure rejoin still needs retrying.
    pub fn secure_rejoin_pending(&self) -> bool {
        self.secure_rejoin_retry_at.is_some()
    }

    /// Whether the pending secure rejoin may be attempted now.
    ///
    /// A concrete deadline is consumed (collapsed to
    /// [`SecureRejoinRetry::Due`]) the first time it is observed due, so a
    /// retry left pending for longer than half the 32-bit microsecond range
    /// (~35.8 min) can never alias back into the future.
    pub(crate) fn secure_rejoin_retry_due(&mut self) -> bool {
        match self.secure_rejoin_retry_at {
            None => false,
            Some(SecureRejoinRetry::Due) => true,
            Some(SecureRejoinRetry::At(deadline)) => {
                let now = self.bdb.zdo().nwk().mac().monotonic_micros();
                let due = now.wrapping_sub(deadline) < 0x8000_0000;
                if due {
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                }
                due
            }
        }
    }

    fn schedule_secure_rejoin_retry(&mut self) {
        let now = self.bdb.zdo().nwk().mac().monotonic_micros();
        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::At(
            now.wrapping_add(Self::SECURE_REJOIN_RETRY_DELAY_US),
        ));
    }

    /// The device's NWK short address (0xFFFF if not joined).
    pub fn short_address(&self) -> u16 {
        self.bdb.zdo().nwk().nib().network_address.0
    }

    /// The current operating channel (0 if not joined).
    pub fn channel(&self) -> u8 {
        self.bdb.zdo().nwk().nib().logical_channel
    }

    /// The current PAN ID (0xFFFF if not joined).
    pub fn pan_id(&self) -> u16 {
        self.bdb.zdo().nwk().nib().pan_id.0
    }

    /// The device type (coordinator / router / end device).
    pub fn device_type(&self) -> zigbee_nwk::DeviceType {
        self.bdb.zdo().nwk().device_type()
    }

    /// The configured application endpoints.
    pub fn endpoints(&self) -> &[EndpointConfig] {
        &self.endpoints
    }

    /// The manufacturer name.
    pub fn manufacturer_name(&self) -> &str {
        self.basic_cluster.manufacturer_name()
    }

    /// The model identifier.
    pub fn model_identifier(&self) -> &str {
        self.basic_cluster.model_identifier()
    }

    /// The configured channel mask.
    pub fn channel_mask(&self) -> ChannelMask {
        self.channel_mask
    }

    pub fn steering_diagnostics(&self) -> zigbee_bdb::SteeringDiagnostics {
        self.bdb.steering_diagnostics()
    }

    pub fn nwk_rx_security_stats(&self) -> zigbee_nwk::NwkRxSecurityStats {
        self.bdb.zdo().aps().nwk().rx_security_stats()
    }

    pub fn aps_security_handshake_stats(&self) -> zigbee_aps::ApsSecurityHandshakeStats {
        self.bdb.zdo().aps().security_handshake_stats()
    }

    pub fn zdo_diagnostics(&self) -> zigbee_zdo::ZdoDiagnostics {
        self.bdb.zdo().diagnostics()
    }

    /// The software build identifier.
    pub fn sw_build_id(&self) -> &str {
        self.basic_cluster.sw_build_id()
    }

    /// The date code (Basic cluster attribute).
    pub fn date_code(&self) -> &str {
        self.basic_cluster.date_code()
    }

    /// Whether the Identify cluster is active on the given endpoint.
    pub fn is_identifying(&self, endpoint: u8) -> bool {
        self.identify_clusters
            .iter()
            .find(|entry| entry.endpoint == endpoint)
            .is_some_and(|entry| entry.cluster.is_identifying())
    }

    /// Consume a pending Identify trigger effect for an endpoint.
    pub fn take_identify_effect(&mut self, endpoint: u8) -> Option<(u8, u8)> {
        self.identify_clusters
            .iter_mut()
            .find(|entry| entry.endpoint == endpoint)
            .and_then(|entry| entry.cluster.take_pending_effect())
    }

    fn tick_identify_clusters(&mut self, elapsed_secs: u16) {
        for entry in &mut self.identify_clusters {
            entry.cluster.tick(elapsed_secs);
        }
    }

    fn reset_identify_clusters(&mut self) {
        for entry in &mut self.identify_clusters {
            entry.cluster = IdentifyCluster::new();
        }
    }

    #[cfg(test)]
    fn endpoint_has_server_cluster(&self, endpoint: u8, cluster_id: ClusterId) -> bool {
        self.endpoints.iter().any(|configured| {
            configured.endpoint == endpoint && configured.server_clusters.contains(&cluster_id)
        })
    }

    // Immutable cluster lookup. The receive path's read-only ZCL dispatch now
    // lives in the `MacDriver`-independent `zcl_dispatch::LocalZclCtx`, so this
    // is only exercised by the cluster-routing unit tests below.
    #[cfg(test)]
    fn with_cluster<T>(
        &self,
        endpoint: u8,
        cluster_id: ClusterId,
        clusters: &[ClusterRef<'_>],
        access: impl FnOnce(&dyn Cluster) -> T,
    ) -> Option<T> {
        if !self.endpoint_has_server_cluster(endpoint, cluster_id) {
            return None;
        }
        match cluster_id {
            ClusterId::BASIC => Some(access(&self.basic_cluster)),
            ClusterId::IDENTIFY => self
                .identify_clusters
                .iter()
                .find(|entry| entry.endpoint == endpoint)
                .map(|entry| access(&entry.cluster)),
            _ => clusters
                .iter()
                .find(|cluster| {
                    cluster.endpoint == endpoint && cluster.cluster.cluster_id() == cluster_id
                })
                .map(|cluster| access(&*cluster.cluster)),
        }
    }

    #[cfg(test)]
    fn with_cluster_mut<T>(
        &mut self,
        endpoint: u8,
        cluster_id: ClusterId,
        clusters: &mut [ClusterRef<'_>],
        access: impl FnOnce(&mut dyn Cluster) -> T,
    ) -> Option<T> {
        if !self.endpoint_has_server_cluster(endpoint, cluster_id) {
            return None;
        }
        match cluster_id {
            ClusterId::BASIC => Some(access(&mut self.basic_cluster)),
            ClusterId::IDENTIFY => self
                .identify_clusters
                .iter_mut()
                .find(|entry| entry.endpoint == endpoint)
                .map(|entry| access(&mut entry.cluster)),
            _ => clusters
                .iter_mut()
                .find(|cluster| {
                    cluster.endpoint == endpoint && cluster.cluster.cluster_id() == cluster_id
                })
                .map(|cluster| access(&mut *cluster.cluster)),
        }
    }

    /// Access the power manager (for sleep decisions).
    pub fn power(&self) -> &PowerManager {
        &self.power
    }

    /// Access the power manager mutably.
    pub fn power_mut(&mut self) -> &mut PowerManager {
        &mut self.power
    }

    /// Whether this device is configured as a sleepy end device.
    pub fn is_sleepy(&self) -> bool {
        !matches!(self.power.mode(), power::PowerMode::AlwaysOn)
    }

    /// Whether the NWK/MAC association capability keeps the receiver on when
    /// idle.
    ///
    /// The builder couples [`power::PowerMode::AlwaysOn`] to this setting, so
    /// a mains-powered [`role::EndDevice`] is an
    /// always-on end device rather than a sleepy child. Exposed for
    /// composition frontends to validate that invariant before commissioning.
    pub fn rx_on_when_idle(&self) -> bool {
        self.bdb.zdo().nwk().rx_on_when_idle()
    }

    /// Whether [`tick`](Self::tick) owns sleepy-end-device parent polling.
    ///
    /// Applications that drain a bounded parent-poll window themselves must
    /// disable this through
    /// [`DeviceBuilder::automatic_polling`](crate::builder::DeviceBuilder::automatic_polling)
    /// so each indirect frame has exactly one poll owner.
    pub const fn automatic_polling_enabled(&self) -> bool {
        self.automatic_polling
    }

    /// Whether the network state has changed since last save.
    ///
    /// Check this after `tick()` returns — if true, call `save_state(nv)`
    /// and then `clear_state_dirty()` to persist the new state.
    pub fn state_dirty(&self) -> bool {
        self.state_dirty
    }

    /// Clear the dirty flag after saving state.
    pub fn clear_state_dirty(&mut self) {
        self.state_dirty = false;
    }

    // ── Reporting / Interview Detection ────────────────────

    /// Check whether this device has any reporting configuration for a
    /// specific cluster.
    ///
    /// This includes locally installed defaults, so it answers whether the
    /// reporting engine can produce reports for the cluster, not whether a
    /// remote client completed its interview. Use
    /// [`is_cluster_remotely_configured`](Self::is_cluster_remotely_configured)
    /// for remote Configure Reporting state.
    pub fn is_cluster_reporting_configured(&self, endpoint: u8, cluster_id: u16) -> bool {
        self.reporting.has_cluster_configured(endpoint, cluster_id)
    }

    /// Count how many distinct clusters have *any* reporting configuration on
    /// an endpoint.
    ///
    /// This includes the product's own defaults installed through
    /// [`ApplicationProfile::configure_default_reporting`](crate::profile::ApplicationProfile::configure_default_reporting),
    /// so it answers "will this device send reports?", **not** "has a remote
    /// client finished configuring us?". Use
    /// [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count)
    /// for interview completion.
    pub fn configured_cluster_count(&self, endpoint: u8) -> usize {
        self.reporting.configured_cluster_count(endpoint)
    }

    // ── Remote (client-configured) reporting ───────────────

    /// The clusters a remote ZCL client has successfully configured reporting
    /// for, tracked separately from local defaults.
    ///
    /// See [`crate::remote_reporting`] for the exact recording rule.
    pub const fn remote_reporting(&self) -> &remote_reporting::RemoteReportingState {
        &self.remote_reporting
    }

    /// Whether a remote client fully configured reporting for this cluster.
    ///
    /// `true` only after a non-empty, well-formed Configure Reporting command
    /// for `(endpoint, cluster_id)` made entirely of Send-direction records in
    /// which every record returned `Success`. A locally configured default
    /// never sets this.
    pub fn is_cluster_remotely_configured(&self, endpoint: u8, cluster_id: u16) -> bool {
        self.remote_reporting.contains(endpoint, cluster_id)
    }

    /// Number of distinct clusters a remote client configured on `endpoint`.
    ///
    /// This is generic diagnostic state and may include unrelated server
    /// clusters. Do not use a bare count comparison for profile interview
    /// completion; use [`remote_reporting_covers`](Self::remote_reporting_covers)
    /// with the profile's exact expected cluster IDs, or use
    /// [`ZigbeeNode::remote_reporting_is_complete`](crate::node::ZigbeeNode::remote_reporting_is_complete).
    pub fn remote_reporting_cluster_count(&self, endpoint: u8) -> usize {
        self.remote_reporting.cluster_count(endpoint)
    }

    /// Number of cluster IDs from `expected` that a remote client has fully
    /// configured for outbound reporting on `endpoint`.
    ///
    /// Unlike [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count),
    /// unrelated clusters retained by the generic state do not inflate this
    /// profile/application progress count.
    pub fn remote_reporting_coverage(&self, endpoint: u8, expected: &[u16]) -> usize {
        expected
            .iter()
            .filter(|&&cluster_id| self.remote_reporting.contains(endpoint, cluster_id))
            .count()
    }

    /// Whether a remote client has fully configured reporting for *every*
    /// cluster in `expected` on `endpoint`.
    ///
    /// Exact-membership interview completion: unlike a bare
    /// [`remote_reporting_cluster_count`](Self::remote_reporting_cluster_count)
    /// comparison, a coordinator that configured an unrelated cluster cannot
    /// substitute for a missing expected one. Applications built on the
    /// profile/node contract get this via
    /// [`ZigbeeNode::remote_reporting_is_complete`](crate::node::ZigbeeNode::remote_reporting_is_complete);
    /// this device-level entry point serves products that compose clusters
    /// directly and pass their own expected cluster-ID list.
    pub fn remote_reporting_covers(&self, endpoint: u8, expected: &[u16]) -> bool {
        self.remote_reporting_coverage(endpoint, expected) == expected.len()
    }

    /// Forget every remotely configured cluster.
    ///
    /// Network start, resume, secured rejoin, leave, and factory-reset paths
    /// clear this automatically. This explicit API is available to
    /// applications that begin an equivalent product-specific lifecycle
    /// outside those entry points.
    pub fn reset_remote_reporting(&mut self) {
        self.remote_reporting.clear();
    }

    /// Allow incoming APS Transport-Key to install application link keys.
    ///
    /// A composition root must enable this only when it owns durable APS-table
    /// storage and completes each pending mutation before processing another
    /// frame.
    #[cfg(feature = "application-link-key-installation")]
    pub fn set_application_link_key_installation_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .set_application_link_key_installation_enabled(enabled);
    }

    fn set_network_key_persistence_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .aps_mut()
            .set_network_key_persistence_enabled(enabled);
    }

    fn pending_network_key_replay(&self) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_network_key_replay()
    }

    async fn complete_network_key_persistence(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_network_key_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    fn abort_network_key_persistence(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.abort_network_key_persistence();
        aps.discard_pending_aps_ack();
    }

    fn set_nwk_lifecycle_persistence_enabled(&mut self, enabled: bool) {
        self.bdb
            .zdo_mut()
            .nwk_mut()
            .set_lifecycle_persistence_enabled(enabled);
    }

    pub fn pending_nwk_lifecycle_replay(
        &self,
    ) -> Option<(
        zigbee_nwk::security::NwkReplayCounter,
        zigbee_nwk::nlde::NwkLifecyclePersistence,
    )> {
        self.bdb.zdo().nwk().pending_lifecycle_replay()
    }

    /// Record a deferred NWK lifecycle floor in the RAM replay table and
    /// release its deferred effects. NWK floors are never persisted.
    async fn complete_pending_nwk_lifecycle_replay(&mut self) {
        if self.pending_nwk_lifecycle_replay().is_none() {
            return;
        }
        self.bdb
            .zdo_mut()
            .nwk_mut()
            .complete_lifecycle_persistence()
            .await;
    }

    fn abort_nwk_lifecycle_persistence(&mut self) {
        self.bdb.zdo_mut().nwk_mut().abort_lifecycle_persistence();
    }

    pub fn application_key_persistence_pending(&self) -> bool {
        self.bdb.zdo().aps().application_key_persistence_pending()
    }

    pub fn pending_application_key_replay(&self) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_application_key_replay()
    }

    /// Release a deferred APS acknowledgement after the application-key table
    /// was durably committed.
    pub async fn complete_application_key_persistence(&mut self) {
        if !self.application_key_persistence_pending() {
            return;
        }
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_application_key_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    #[cfg(feature = "router")]
    pub fn security_indication_persistence_pending(&self) -> bool {
        self.bdb
            .zdo()
            .aps()
            .security_indication_persistence_pending()
    }

    #[cfg(feature = "router")]
    pub fn pending_security_indication_replay(
        &self,
    ) -> Option<zigbee_aps::security::ApsReplayCounter> {
        self.bdb.zdo().aps().pending_security_indication_replay()
    }

    /// Release a deferred security-command acknowledgement after its
    /// upper-layer mutation and replay floor are both durable.
    #[cfg(feature = "router")]
    pub async fn complete_security_indication_persistence(&mut self) {
        if !self.security_indication_persistence_pending() {
            return;
        }
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.complete_security_indication_persistence();
        let _ = aps.send_pending_aps_ack().await;
    }

    // ── NV Persistence ─────────────────────────────────────

    /// Whether the live APS binding/group tables differ from the last
    /// successfully loaded or stored snapshot.
    pub fn aps_tables_dirty(&self) -> bool {
        !self.aps_tables_persisted
            || self.persisted_aps_table_fingerprint != self.live_aps_table_fingerprint()
            || self
                .bdb
                .zdo()
                .aps()
                .security()
                .key_table()
                .iter()
                .filter(|entry| {
                    entry.key_type == zigbee_aps::security::ApsKeyType::ApplicationLinkKey
                })
                .any(|entry| {
                    entry
                        .outgoing_frame_counter_limit
                        .saturating_sub(entry.outgoing_frame_counter)
                        <= aps_table_store::APPLICATION_KEY_LOW_WATER
                })
    }

    /// Persist the APS binding and group tables for the current network.
    // Out of line so the snapshot stays one frame-local instead of being
    // merged into the calling async state machine's poll frame (HW-04).
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn save_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), aps_table_store::ApsTableStoreError> {
        let aps = self.bdb.zdo().aps();
        let mut snapshot = aps_table_store::PersistentApsTables::default();
        snapshot.capture_with_security_into(
            self.bdb.zdo().nwk().nib().extended_pan_id,
            aps.binding_table(),
            aps.group_table(),
            aps.security(),
        )?;
        store.store(&snapshot)?;
        let aps = self.bdb.zdo_mut().aps_mut();
        for stored in snapshot.application_keys() {
            let entry = aps
                .security_mut()
                .find_key_mut(
                    &stored.partner_address,
                    zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                )
                .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?;
            if entry.key != stored.key {
                return Err(aps_table_store::ApsTableStoreError::Corrupt);
            }
            if entry.outgoing_frame_counter_limit != stored.outgoing_frame_counter_limit {
                entry.outgoing_frame_counter = stored
                    .outgoing_frame_counter_limit
                    .checked_sub(aps_table_store::APPLICATION_KEY_RESERVATION)
                    .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?;
                entry.outgoing_frame_counter_limit = stored.outgoing_frame_counter_limit;
            }
        }
        self.mark_aps_tables_persisted();
        Ok(())
    }

    /// Persist APS binding/group tables only when their full fingerprint
    /// changed.
    ///
    /// Returns `Ok(true)` when a snapshot was written.
    pub fn save_aps_tables_if_dirty<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, aps_table_store::ApsTableStoreError> {
        if !self.aps_tables_dirty() {
            return Ok(false);
        }
        self.save_aps_tables(store)?;
        Ok(true)
    }

    /// Restore APS binding/group tables for the currently joined network.
    ///
    /// A non-empty snapshot from another Extended PAN ID is rejected instead
    /// of installing application state from an old membership.
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn restore_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, aps_table_store::ApsTableStoreError> {
        let mut snapshot = aps_table_store::PersistentApsTables::default();
        if !store.load_into(&mut snapshot)? {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.binding_table_mut().clear();
            aps.group_table_mut().clear();
            aps.security_mut().clear_application_link_keys();
            self.mark_aps_tables_persisted();
            return Ok(0);
        }
        snapshot.validate()?;
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !snapshot.is_empty() && !snapshot.matches_network(&extended_pan_id) {
            return Err(aps_table_store::ApsTableStoreError::ForeignNetwork);
        }

        for key in snapshot.application_keys_mut() {
            key.outgoing_frame_counter_limit = key
                .outgoing_frame_counter_limit
                .checked_add(aps_table_store::APPLICATION_KEY_RESERVATION)
                .ok_or(aps_table_store::ApsTableStoreError::CounterExhausted)?;
        }
        if !snapshot.application_keys().is_empty() {
            store.store(&snapshot)?;
        }
        let restored =
            snapshot.bindings().len() + snapshot.groups().len() + snapshot.application_keys().len();
        let aps = self.bdb.zdo_mut().aps_mut();
        // `snapshot` is consumed here: swapping moves the restored tables into
        // the live APS layer without a stack clone of either table (HW-04).
        let (bindings, groups) = snapshot.tables_mut();
        core::mem::swap(aps.binding_table_mut(), bindings);
        core::mem::swap(aps.group_table_mut(), groups);
        aps.security_mut().clear_application_link_keys();
        for stored in snapshot.application_keys() {
            aps.security_mut()
                .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                    partner_address: stored.partner_address,
                    key: stored.key,
                    key_type: zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                    outgoing_frame_counter: stored
                        .outgoing_frame_counter_limit
                        .checked_sub(aps_table_store::APPLICATION_KEY_RESERVATION)
                        .ok_or(aps_table_store::ApsTableStoreError::Corrupt)?,
                    outgoing_frame_counter_limit: stored.outgoing_frame_counter_limit,
                    incoming_frame_counter: stored.incoming_frame_counter,
                    incoming_frame_counter_valid: stored.incoming_frame_counter_valid,
                })
                .map_err(|_| aps_table_store::ApsTableStoreError::Full)?;
        }
        self.mark_aps_tables_persisted();
        Ok(restored)
    }

    /// Clear both live and durable APS binding/group state.
    #[cfg_attr(target_arch = "tc32", inline(never))]
    pub fn clear_persisted_aps_tables<S: aps_table_store::ApsTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), aps_table_store::ApsTableStoreError> {
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.binding_table_mut().clear();
        aps.group_table_mut().clear();
        aps.security_mut().clear_application_link_keys();
        store.store(&aps_table_store::PersistentApsTables::new([0u8; 8]))?;
        self.mark_aps_tables_persisted();
        Ok(())
    }

    fn live_aps_table_fingerprint(&self) -> u32 {
        let aps = self.bdb.zdo().aps();
        aps_table_store::aps_table_fingerprint(
            self.bdb.zdo().nwk().nib().extended_pan_id,
            aps.binding_table(),
            aps.group_table(),
            aps.security(),
        )
    }

    fn mark_aps_tables_persisted(&mut self) {
        self.persisted_aps_table_fingerprint = self.live_aps_table_fingerprint();
        self.aps_tables_persisted = true;
    }

    /// Snapshot this router/coordinator's authenticated child table into a
    /// durable [`ChildTableStore`](crate::child_store::ChildTableStore).
    ///
    /// Persists every authenticated child (identity, short address,
    /// capability/configuration and accepted End Device Timeout enumeration)
    /// so a reboot can restore live child state before Parent Announce. An end
    /// device or non-routing build has no children and stores an empty table.
    ///
    /// This store is independent of the security journal: it never reads or
    /// writes NWK/APS frame counters, so persisting the child table can never
    /// disturb the crash-safe counter reservation.
    ///
    /// This is the private implementation. The public
    /// [`save_child_table`](Self::save_child_table) lives behind
    /// [`ParentRole`](crate::role::ParentRole) so a leaf device never exposes
    /// child-table persistence.
    fn capture_child_table(
        &self,
        previous: Option<&child_store::PersistentChildTable>,
    ) -> Result<child_store::PersistentChildTable, child_store::ChildStoreError> {
        use zigbee_nwk::neighbor::{NeighborDeviceType, Relationship};

        // The snapshot is bound to the network these children belong to, so a
        // later restore can reject a table left over from a previous network.
        let nwk = self.bdb.zdo().nwk();
        let extended_pan_id = nwk.nib().extended_pan_id;
        let mut table = child_store::PersistentChildTable::new(extended_pan_id);
        for entry in nwk.neighbor_table().iter() {
            if entry.relationship != Relationship::Child {
                continue;
            }
            let pending = previous
                .filter(|snapshot| snapshot.matches_network(&extended_pan_id))
                .and_then(|snapshot| snapshot.child(&entry.ieee_address))
                .filter(|child| !child.departure_pending);
            // A child past its End Device Timeout is not re-persisted as
            // live even before the aging pass evicts it (that pass still
            // reports it to the host). A child with a durable removal or
            // address-reassignment transaction keeps its record: that
            // transaction owns its eviction.
            let transaction = pending
                .is_some_and(|child| child.removal_pending || child.reassignment_address.is_some());
            if !nwk.child_is_live(entry) && !transaction {
                continue;
            }
            let child = child_store::PersistentChild {
                ieee_address: entry.ieee_address,
                short_address: entry.network_address.0,
                rx_on_when_idle: entry.rx_on_when_idle,
                security_capable: entry.security_capable,
                is_router: entry.device_type == NeighborDeviceType::Router,
                end_device_timeout: entry.end_device_timeout,
                removal_pending: pending.is_some_and(|child| child.removal_pending),
                removal_attempts: pending.map_or(0, |child| child.removal_attempts),
                reassignment_address: pending.and_then(|child| child.reassignment_address),
                departure_pending: pending.is_some_and(|child| child.departure_pending),
            };
            if table.push(child).is_err() {
                // The neighbour table cannot hold more children than the
                // persisted table, so this is unreachable, but never silently
                // drop children — report the overflow.
                return Err(child_store::ChildStoreError::Full);
            }
        }
        if let Some(previous) =
            previous.filter(|snapshot| snapshot.matches_network(&extended_pan_id))
        {
            for departed in previous.pending_departures() {
                if table.child(&departed.ieee_address).is_none() {
                    table.push(*departed)?;
                }
            }
            if previous.leave_cascade_pending() {
                table.stage_leave_cascade(previous.leave_cascade_rejoin())?;
            }
        }
        Ok(table)
    }

    fn save_child_table_inner<S: child_store::ChildTableStore>(
        &self,
        store: &mut S,
    ) -> Result<(), child_store::ChildStoreError> {
        let previous = store.load()?;
        let table = self.capture_child_table(previous.as_ref())?;
        store.store(&table)
    }

    /// Restore the authenticated child table from durable persistence.
    ///
    /// Must run **before** Parent Announce so the announced child list is
    /// authoritative. Re-installs each persisted child as an authenticated
    /// neighbour and re-arms an end-device child's End Device Timeout deadline
    /// to a fresh full window. Returns the number of children restored (`0` if
    /// nothing was persisted or this is not a routing device).
    ///
    /// A corrupt or unreadable store is surfaced as an error rather than
    /// silently treated as "no children", so a caller can distinguish "no
    /// child table yet" (`Ok(0)`) from a real persistence fault.
    ///
    /// This is the private implementation. The public
    /// [`restore_child_table`](Self::restore_child_table) lives behind
    /// [`ParentRole`](crate::role::ParentRole).
    fn restore_child_table_inner<S: child_store::ChildTableStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, child_store::ChildStoreError>
    where
        R: crate::role::ParentRole,
    {
        let Some(table) = store.load()? else {
            return Ok(0);
        };
        table.validate()?;
        if !self.bdb.zdo().nwk().can_route() {
            return Ok(0);
        }
        // A persisted table only describes children of the network it was
        // taken on. Restoring it onto a different (or not yet known) network
        // would install neighbours that are not this device's children, and
        // could then answer an orphan notification for a stranger, so a
        // mismatch is an explicit error rather than a silent partial restore.
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !table.is_empty() && !table.matches_network(&extended_pan_id) {
            log::warn!("[Runtime] Persisted child table belongs to another network — discarded");
            return Err(child_store::ChildStoreError::ForeignNetwork);
        }
        let mut restored = 0;
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        for child in table.children() {
            if child.departure_pending {
                continue;
            }
            if nwk.restore_child(
                child.ieee_address,
                ShortAddress(child.short_address),
                child.rx_on_when_idle,
                child.security_capable,
                child.is_router,
                child.end_device_timeout,
            ) {
                restored += 1;
            }
        }
        R::parent_state_mut(&mut self.role_state).pending_child_removal =
            table.pending_removal().is_some();
        R::parent_state_mut(&mut self.role_state).pending_child_reassignment = None;
        R::parent_state_mut(&mut self.role_state).child_reassignment_pending =
            table.pending_reassignment().is_some();
        R::parent_state_mut(&mut self.role_state).delivered_child_reassignment = None;
        R::parent_state_mut(&mut self.role_state).pending_child_departure = None;
        R::parent_state_mut(&mut self.role_state).child_departure_pending =
            table.pending_departure().is_some();
        R::parent_state_mut(&mut self.role_state).child_departure_local_queued = false;
        R::parent_state_mut(&mut self.role_state).child_departure_remote_submitted = None;
        R::parent_state_mut(&mut self.role_state).pending_child_leave_cascade = None;
        R::parent_state_mut(&mut self.role_state).child_leave_cascade_pending =
            table.leave_cascade_pending();
        // R22 §2.4.3.1.12 generating conditions: the device has rebooted and
        // is a joined, authenticated router/coordinator. Schedule the jittered
        // `apsParentAnnounceTimer` rather than announcing now; the child list
        // is built when it expires, so a child that (re)joins during the delay
        // is announced too. Scheduled even when nothing was restored, because
        // an empty constructed message is discarded at expiry anyway and a
        // child re-admitted meanwhile must still be reconciled.
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().schedule_parent_annce();
        // What is now live is exactly what is stored, so the table is not
        // dirty until something changes it.
        self.mark_child_table_persisted();
        log::info!("[Runtime] Restored {restored} children from durable child table");
        Ok(restored)
    }

    /// Broadcast a R22 Parent Announce for this router/coordinator's
    /// end-device children immediately, bypassing `apsParentAnnounceTimer`.
    ///
    /// Private implementation of the un-jittered transmit. Bounded on
    /// [`ParentRole`](crate::role::ParentRole), so a leaf device never links
    /// it.
    async fn send_parent_annce_inner(&mut self) -> Result<(), zigbee_zdo::ZdoError>
    where
        R: crate::role::ParentRole,
    {
        #[cfg(feature = "router")]
        self.bdb.zdo_mut().cancel_parent_annce();
        self.bdb.zdo_mut().send_parent_annce().await
    }

    /// Age `apsParentAnnounceTimer` and broadcast one message when it expires.
    ///
    /// Dispatched from the joined tick only for a
    /// [`Router`](crate::role::Router) role (see
    /// [`DeviceRole::run_role_nwk_maintenance`](crate::role::DeviceRole::run_role_nwk_maintenance)),
    /// so a non-parent role never links the Parent Announce transmit code.
    ///
    /// The timer only advances once the network is actually up, so the R22
    /// "joined and authenticated" precondition holds at expiry rather than the
    /// announcement firing into a network this device has not rejoined yet.
    #[cfg(feature = "router")]
    pub(crate) async fn service_due_parent_annce(&mut self, elapsed_secs: u16)
    where
        R: crate::role::ParentRole,
    {
        if !self.is_joined() || !self.bdb.zdo().nwk().can_route() {
            return;
        }
        if !self.bdb.zdo_mut().tick_parent_annce_timer(elapsed_secs) {
            return;
        }
        if let Err(error) = self.bdb.zdo_mut().send_due_parent_annce().await {
            // Re-arm so a later tick retries once the path is up; the pending
            // per-child flags are untouched by a failed transmit.
            self.bdb.zdo_mut().schedule_parent_annce();
            log::warn!("[Runtime] Parent_annce send failed: {:?}", error);
        }
    }

    fn load_commissioned_security_state<S: SecurityStateStore>(
        store: &mut S,
    ) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        let Some(state) = store.load()? else {
            return Ok(None);
        };
        state.validate()?;
        if !state.commissioned {
            return Ok(None);
        }
        Ok(Some(state))
    }

    fn check_restored_ieee(
        &self,
        state: &PersistentSecurityState,
    ) -> Result<(), SecurityStoreError> {
        let configured_ieee = self.bdb.zdo().nwk().nib().ieee_address;
        if configured_ieee != [0; 8] && configured_ieee != state.ieee_address {
            return Err(SecurityStoreError::Corrupt);
        }
        Ok(())
    }

    fn install_restored_network_security(
        &mut self,
        state: &PersistentSecurityState,
        global_current: u32,
        global_limit: u32,
    ) -> Result<(), SecurityStoreError> {
        {
            let nwk = self.bdb.zdo_mut().nwk_mut();
            nwk.security_mut()
                .set_network_key(state.network_key, state.key_sequence);
            if state.staged_network_key_present {
                let restored = if state.secondary_network_key_is_previous {
                    nwk.security_mut().restore_previous_network_key(
                        state.staged_network_key,
                        state.staged_key_sequence,
                    )
                } else {
                    nwk.security_mut()
                        .stage_network_key(state.staged_network_key, state.staged_key_sequence)
                };
                if !restored {
                    return Err(SecurityStoreError::Corrupt);
                }
            }
            let nib = nwk.nib_mut();
            nib.extended_pan_id = state.extended_pan_id;
            nib.pan_id = PanId(state.pan_id);
            nib.network_address = ShortAddress(state.short_address);
            nib.ieee_address = state.ieee_address;
            nib.logical_channel = state.channel;
            nib.depth = state.depth;
            nib.parent_address = ShortAddress(state.parent_address);
            // Record version 4 stores `nwkUpdateId` validity explicitly, so a
            // record migrated from a format that never held the value (a
            // legacy log-structured NV region, say) restores as *unknown*
            // rather than as an authoritative `0`. Records written by
            // versions 1..=3 always decode as valid, so an existing
            // installation keeps the update state it had.
            nib.restore_nwk_update_id(if state.update_id_valid {
                Some(state.update_id)
            } else {
                None
            });
            nib.device_announce_pending = state.device_announce_pending;
            nib.parent_link_provisional = state.parent_link_provisional;
            nib.active_key_seq_number = state.key_sequence;
            nib.security_enabled = true;
            // The stored parent relationship is still in force after a silent
            // resume, so the negotiated keepalive method and timeout are
            // restored with it. A record that fails validation here has
            // already been rejected by `state.validate()`.
            if !nib.restore_end_device_timeout(
                state.parent_information,
                state.parent_information_valid,
                state.end_device_timeout,
            ) {
                return Err(SecurityStoreError::Corrupt);
            }
            if !nib.set_frame_counter_reservation(global_current, global_limit) {
                return Err(SecurityStoreError::Corrupt);
            }
        }
        if let Some(pending_pan_id) = state.pending_pan_id
            && !self.bdb.zdo_mut().nwk_mut().restore_pending_pan_id_update(
                PanId(pending_pan_id),
                state.pending_pan_id_broadcast,
            )
        {
            return Err(SecurityStoreError::Corrupt);
        }
        Ok(())
    }

    fn install_restored_trust_center_link_key(
        &mut self,
        state: &PersistentSecurityState,
        tclk_current: u32,
        tclk_limit: u32,
    ) -> Result<(), SecurityStoreError> {
        if state.tclk_present {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = state.trust_center_address;
            aps.security_mut()
                .add_key(zigbee_aps::security::ApsLinkKeyEntry {
                    partner_address: state.trust_center_address,
                    key: state.trust_center_link_key,
                    key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                    outgoing_frame_counter: tclk_current,
                    outgoing_frame_counter_limit: tclk_limit,
                    incoming_frame_counter: state.tclk_incoming_counter,
                    incoming_frame_counter_valid: state.tclk_incoming_counter_valid,
                })
                .map_err(|_| SecurityStoreError::Full)?;
        } else if cfg!(any(feature = "distributed-security", test))
            && state.node_join_link_key_type.is_distributed()
        {
            let aps = self.bdb.zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = [0xFF; 8];
            aps.aib_mut().aps_designated_coordinator = false;
        }
        // Otherwise this is a `legacy_default_tclk` network (see
        // `PersistentSecurityState`): no unique Trust Center link key was ever
        // persisted, so none is invented here. APS link-key traffic falls back
        // to the default global key, which draws its outgoing counter from the
        // NWK reservation installed above, and the Trust Center address stays
        // unset until the network transports a real key.
        Ok(())
    }

    fn finish_restored_security_state(&mut self, state: &PersistentSecurityState) {
        self.bdb.attributes_mut().node_is_on_a_network = true;
        self.bdb.attributes_mut().node_join_link_key_type = state.node_join_link_key_type;
        self.bdb.attributes_mut().primary_channel_set = ChannelMask(1u32 << state.channel);
        self.bdb.attributes_mut().secondary_channel_set = ChannelMask(0);
        self.state_dirty = false;
        self.secure_rejoin_retry_at = state.rejoin_pending.then_some(SecureRejoinRetry::Due);
        #[cfg(feature = "router")]
        R::record_network_key_snapshot(self, state);
        #[cfg(feature = "router")]
        self.bdb
            .zdo_mut()
            .aps_mut()
            .complete_network_key_forwarding_checkpoint();
    }

    /// Restore only a non-coordinator commissioned network.
    ///
    /// This helper has no formed-PAN or coordinator Trust Center branch, so a
    /// steering startup future cannot pull coordinator persistence into a
    /// router or relay image.
    ///
    /// Kept out of line so the decoded `PersistentSecurityState` lives in this
    /// short synchronous frame instead of the caller's async poll frame, which
    /// stays live under the whole steering/rejoin chain (HW-04).
    #[cfg_attr(target_arch = "tc32", inline(never))]
    fn restore_steering_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator
            || state.is_formed_network()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        #[cfg(not(any(feature = "distributed-security", test)))]
        if state.node_join_link_key_type.is_distributed() {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        #[cfg(any(feature = "distributed-security", test))]
        let reserve_tclk = state.tclk_present || state.legacy_default_tclk;
        #[cfg(not(any(feature = "distributed-security", test)))]
        let reserve_tclk = true;
        let tclk_current = state.tclk_counter_limit;
        let tclk_limit = if reserve_tclk {
            tclk_current
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?
        } else {
            0
        };

        state.global_counter_limit = global_limit;
        if reserve_tclk {
            state.tclk_counter_limit = tclk_limit;
        }
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        self.install_restored_trust_center_link_key(&state, tclk_current, tclk_limit)?;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Restore only a commissioned coordinator PAN.
    #[cfg(any(feature = "router", test))]
    fn restore_coordinator_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        let Some(mut state) = Self::load_commissioned_security_state(store)? else {
            return Ok(false);
        };
        if self.bdb.zdo().nwk().device_type() != zigbee_nwk::DeviceType::Coordinator
            || !state.is_coordinator_network()
        {
            return Err(SecurityStoreError::Corrupt);
        }
        self.check_restored_ieee(&state)?;

        let global_current = state.global_counter_limit;
        let global_limit = global_current
            .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
            .ok_or(SecurityStoreError::CounterExhausted)?;
        // A coordinator has no self-TCLK counter space. Preserve any
        // historical floor (for a later role change/factory reset) but do not
        // consume a fresh range on every coordinator reboot.
        state.global_counter_limit = global_limit;
        store.store(&state)?;

        self.install_restored_network_security(&state, global_current, global_limit)?;
        let aps = self.bdb.zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = state.ieee_address;
        aps.aib_mut().aps_designated_coordinator = true;
        self.finish_restored_security_state(&state);
        self.restore_incoming_replay_state(store)?;
        Ok(true)
    }

    /// Restore a fully commissioned network and reserve fresh counter ranges
    /// before any secured rejoin traffic can be sent.
    ///
    /// This compatibility entry point remains device-type aware. New typed
    /// application frontends should call the narrow steering or coordinator
    /// startup APIs instead so their async state machines remain disjoint.
    pub fn restore_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        #[cfg(any(feature = "router", test))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return self.restore_coordinator_security_state(store);
        }
        #[cfg(not(any(feature = "router", test)))]
        if self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator {
            return Err(SecurityStoreError::Corrupt);
        }
        self.restore_steering_security_state(store)
    }

    /// Restore durable incoming APS replay floors whose key identities still
    /// match the live APS security material. Incoming NWK floors are RAM-only
    /// and start empty after a reboot.
    pub fn restore_incoming_replay_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        let mut restored = 0usize;
        store.visit_replay_counters(&mut |replay| {
            let accepted = match replay {
                // Incoming NWK floors are RAM-only and deliberately forgotten
                // across a reboot, even if a store still reports one.
                security_store::PersistentReplayCounter::Nwk(_) => false,
                security_store::PersistentReplayCounter::Aps(replay) => self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .security_mut()
                    .restore_replay_counter(replay),
            };
            if accepted {
                restored = restored.saturating_add(1);
            }
        })?;
        Ok(restored)
    }

    fn replay_counter_in_retirement_scope(
        replay: PersistentReplayCounter,
        scope: ReplayRetirementScope,
    ) -> bool {
        matches!(
            (replay, scope),
            (
                PersistentReplayCounter::Nwk(_),
                ReplayRetirementScope::Network
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::KeyPair {
                        key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                        ..
                    },
                    ..
                }),
                ReplayRetirementScope::TrustCenterLink,
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::KeyPair {
                        key_type: zigbee_aps::security::ApsKeyType::ApplicationLinkKey,
                        ..
                    },
                    ..
                }),
                ReplayRetirementScope::ApplicationLink,
            ) | (
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin: zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { .. }
                        | zigbee_aps::security::ApsReplayOrigin::DistributedGlobal { .. },
                    ..
                }),
                ReplayRetirementScope::GlobalAps,
            )
        )
    }

    fn replay_counter_key_is_live(&self, replay: PersistentReplayCounter) -> bool {
        match replay {
            PersistentReplayCounter::Nwk(replay) => self
                .bdb
                .zdo()
                .nwk()
                .security()
                .replay_counter_key_is_live(&replay),
            PersistentReplayCounter::Aps(replay) => self
                .bdb
                .zdo()
                .aps()
                .security()
                .replay_counter_key_is_live(&replay),
        }
    }

    fn tombstone_retired_replay_counters_in_scope<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        scope: ReplayRetirementScope,
    ) -> Result<usize, SecurityStoreError> {
        store.retain_replay_counters(&|replay| {
            !Self::replay_counter_in_retirement_scope(replay, scope)
                || self.replay_counter_key_is_live(replay)
        })
    }

    pub(crate) fn tombstone_retired_network_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(store, ReplayRetirementScope::Network)
    }

    pub(crate) fn tombstone_retired_trust_center_link_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(
            store,
            ReplayRetirementScope::TrustCenterLink,
        )
    }

    pub(crate) fn tombstone_retired_application_link_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(
            store,
            ReplayRetirementScope::ApplicationLink,
        )
    }

    pub(crate) fn tombstone_retired_global_aps_key_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, SecurityStoreError> {
        self.tombstone_retired_replay_counters_in_scope(store, ReplayRetirementScope::GlobalAps)
    }

    fn tombstone_retired_security_state_replay_counters<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        // Coordinator per-device TCLKs are restored from the separate Trust
        // Center journal after the core security state. Their owner performs
        // this sweep once that table has been installed.
        #[cfg(any(feature = "router", test))]
        let retain_trust_center_link_keys =
            self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator;
        #[cfg(not(any(feature = "router", test)))]
        let retain_trust_center_link_keys = false;
        store.retain_replay_counters(&|replay| {
            let in_scope = match replay {
                PersistentReplayCounter::Nwk(_) => true,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::PreconfiguredGlobal { .. }
                        | zigbee_aps::security::ApsReplayOrigin::DistributedGlobal { .. },
                    ..
                }) => true,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::KeyPair {
                            key_type: zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                            ..
                        },
                    ..
                }) => !retain_trust_center_link_keys,
                PersistentReplayCounter::Aps(zigbee_aps::security::ApsReplayCounter {
                    origin:
                        zigbee_aps::security::ApsReplayOrigin::KeyPair {
                            key_type:
                                zigbee_aps::security::ApsKeyType::ApplicationLinkKey
                                | zigbee_aps::security::ApsKeyType::TrustCenterMasterKey
                                | zigbee_aps::security::ApsKeyType::NetworkKey,
                            ..
                        },
                    ..
                }) => false,
            };
            !in_scope || self.replay_counter_key_is_live(replay)
        })?;
        Ok(())
    }

    /// Persist updated incoming counters and extend low outgoing reservations.
    ///
    /// Call before and after runtime operations that may send or accept secured
    /// frames. Storage is committed before in-memory limits are extended.
    pub fn refresh_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        const LOW_WATER: u32 = 32;

        /// The counter fields of the installed unique Trust Center link key.
        /// Copied out so the APS key table is not borrowed while the state is
        /// updated and committed.
        #[derive(Clone, Copy)]
        struct TclkCounters {
            outgoing: u32,
            limit: u32,
            incoming: u32,
            incoming_valid: bool,
        }

        let Some(mut state) = store.load()? else {
            return Ok(false);
        };
        state.validate()?;
        if !state.commissioned {
            return Ok(false);
        }
        let coordinator = state.is_coordinator_network();
        let device_coordinator =
            self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::Coordinator;
        #[cfg(any(feature = "router", test))]
        if coordinator != device_coordinator {
            return Err(SecurityStoreError::Corrupt);
        }
        #[cfg(not(any(feature = "router", test)))]
        if coordinator || device_coordinator {
            return Err(SecurityStoreError::Corrupt);
        }

        let nwk = self.bdb.zdo().nwk();
        let nib = nwk.nib();
        let active_network_key = nwk
            .security()
            .active_key()
            .ok_or(SecurityStoreError::Corrupt)?;
        let staged_sequence = nwk.security().staged_key().map(|entry| entry.seq_number);
        let staged_network_key = nwk.security().secondary_key().map(|entry| {
            (
                entry.key,
                entry.seq_number,
                staged_sequence != Some(entry.seq_number),
            )
        });
        // R22 §3.6.1.13.3 makes the *short* PAN ID mutable at runtime: the
        // network manager can move the whole network off a conflicting one.
        // The extended PAN ID and the IEEE address stay the record's identity
        // anchors, so a short PAN ID that moved while they agree is adopted
        // below rather than read as a corrupt record.
        let pan_id_changed = nib.pan_id.0 != state.pan_id;
        if nib.ieee_address != state.ieee_address
            || nib.extended_pan_id != state.extended_pan_id
            || nib.outgoing_frame_counter > nib.outgoing_frame_counter_limit
            || nib.outgoing_frame_counter_limit != state.global_counter_limit
            || nib.active_key_seq_number != active_network_key.seq_number
        {
            return Err(SecurityStoreError::Corrupt);
        }
        // R22 §3.6.1.9.3 address conflict resolution can move this device's
        // own short address. Persisting the new one is what keeps a later
        // silent resume from restoring the address that was in conflict.
        let short_address_changed =
            nib.network_address.0 != state.short_address && nib.network_address.0 < 0xFFF8;
        let network_key_changed = state.network_key != active_network_key.key
            || state.key_sequence != active_network_key.seq_number;
        // Preserve zero-destination intent through activation, not through an
        // unrelated newly staged update. A received descriptor supplies fresh
        // intent below, committed atomically with its key.
        let same_forwarding_target = if state.secondary_network_key_is_previous {
            nwk.security().staged_key().is_none() && !network_key_changed
        } else {
            nwk.security()
                .staged_key()
                .or_else(|| nwk.security().active_key())
                .is_some_and(|key| {
                    key.seq_number == state.staged_key_sequence
                        && key.key == state.staged_network_key
                })
        };
        let old_forwarding_pending = state.network_key_forwarding_pending;
        state.network_key_forwarding_pending &=
            same_forwarding_target && staged_network_key.is_some() && R::IS_PARENT;
        #[cfg(feature = "router")]
        if let Some(intent) = self.bdb.zdo().aps().network_key_forwarding_intent() {
            state.network_key_forwarding_pending = R::IS_PARENT
                && match intent {
                    zigbee_aps::NetworkKeyForwardingIntent::Stop => false,
                    zigbee_aps::NetworkKeyForwardingIntent::Forward(sequence) => {
                        staged_sequence == Some(sequence)
                    }
                };
        }
        let forwarding_changed = old_forwarding_pending != state.network_key_forwarding_pending;
        if network_key_changed {
            state.network_key = active_network_key.key;
            state.key_sequence = active_network_key.seq_number;
        }
        let staged_key_changed = match staged_network_key {
            Some((key, sequence, is_previous)) => {
                let changed = !state.staged_network_key_present
                    || state.staged_network_key != key
                    || state.staged_key_sequence != sequence
                    || state.secondary_network_key_is_previous != is_previous;
                state.staged_network_key_present = true;
                state.staged_network_key = key;
                state.staged_key_sequence = sequence;
                state.secondary_network_key_is_previous = is_previous;
                changed
            }
            None => {
                let changed =
                    state.staged_network_key_present || state.secondary_network_key_is_previous;
                state.staged_network_key_present = false;
                state.staged_network_key = [0; 16];
                state.staged_key_sequence = 0;
                state.secondary_network_key_is_previous = false;
                changed
            }
        };

        // A device restored with an unknown `nwkUpdateId` — a migrated record,
        // say — learns one from its first successful rejoin or from an
        // accepted `Mgmt_NWK_Update`. Adopt that durably so the unknown state
        // is not re-read on every boot. The converse never happens here: an
        // unknown NIB value leaves the stored record untouched, so this path
        // can never promote a placeholder into an authoritative `0`.
        let update_id_changed = match nib.nwk_update_id() {
            Some(update_id) => {
                let changed = !state.update_id_valid || state.update_id != update_id;
                state.update_id = update_id;
                state.update_id_valid = true;
                changed
            }
            None => false,
        };
        // R22 §2.4.3.3.9: a channel change accepted from the network manager
        // (`Mgmt_NWK_Update_req`) is persisted as soon as it is accepted, the
        // pending channel ahead of the radio, so that a reboot inside
        // nwkNetworkBroadcastDeliveryTime resumes where the network goes.
        // Only a joined NIB is authoritative (scans and rejoins move it).
        let operating_channel = nwk.pending_channel_change().unwrap_or(nib.logical_channel);
        let channel_changed = nwk.is_joined()
            && (11..=26).contains(&operating_channel)
            && operating_channel != state.channel;
        if channel_changed {
            log::warn!(
                "[Runtime] Persisting channel change {} -> {}",
                state.channel,
                operating_channel,
            );
            state.channel = operating_channel;
        }
        let pending_pan_id = nwk.pending_pan_id_update().map(|pan_id| pan_id.0);
        let pending_pan_id_broadcast = nwk.pan_id_update_broadcast_pending();
        let nwk_lifecycle_changed = state.pending_pan_id != pending_pan_id
            || state.pending_pan_id_broadcast != pending_pan_id_broadcast
            || state.device_announce_pending != nib.device_announce_pending
            || state.parent_link_provisional != nib.parent_link_provisional;
        if nwk_lifecycle_changed {
            state.pending_pan_id = pending_pan_id;
            state.pending_pan_id_broadcast = pending_pan_id_broadcast;
            state.device_announce_pending = nib.device_announce_pending;
            state.parent_link_provisional = nib.parent_link_provisional;
        }

        // R22 End Device Timeout negotiation result. Persisting it is what
        // lets a silent resume pick the cheap MAC-poll keepalive instead of
        // renegotiating on every reboot; the NIB is authoritative here because
        // both the NWK receive path and a parent change write it directly.
        let end_device_timeout_changed = state.parent_information != nib.parent_information
            || state.parent_information_valid != nib.parent_information_valid
            || state.end_device_timeout != nib.end_device_timeout;
        if end_device_timeout_changed {
            state.parent_information = nib.parent_information;
            state.parent_information_valid = nib.parent_information_valid;
            state.end_device_timeout = nib.end_device_timeout;
        }
        if pan_id_changed {
            log::warn!(
                "[Runtime] Persisting PAN ID change 0x{:04X} -> 0x{:04X}",
                state.pan_id,
                nib.pan_id.0,
            );
            state.pan_id = nib.pan_id.0;
        }
        if short_address_changed {
            log::warn!(
                "[Runtime] Persisting short address change 0x{:04X} -> 0x{:04X}",
                state.short_address,
                nib.network_address.0,
            );
            state.short_address = nib.network_address.0;
        }

        // Set when a unique Trust Center link key transported at runtime is
        // adopted into the durable store below; the live APS entry then has to
        // start from the reserved floor rather than its counter of zero.
        let mut adopted_current: Option<u32> = None;

        let tclk = if coordinator {
            // The coordinator is the Trust Center and never adopts one of its
            // per-device child keys as a fictitious self-TCLK.
            None
        } else if state.tclk_present {
            let tclk = self
                .bdb
                .zdo()
                .aps()
                .security()
                .find_key(
                    &state.trust_center_address,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .ok_or(SecurityStoreError::Corrupt)?;
            if tclk.key != state.trust_center_link_key {
                let current = tclk.outgoing_frame_counter.max(state.tclk_counter_limit);
                let limit = current
                    .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                    .ok_or(SecurityStoreError::CounterExhausted)?;
                state.trust_center_link_key = tclk.key;
                state.tclk_counter_limit = limit;
                state.tclk_incoming_counter = tclk.incoming_frame_counter;
                state.tclk_incoming_counter_valid = tclk.incoming_frame_counter_valid;
                adopted_current = Some(current);
                Some(TclkCounters {
                    outgoing: current,
                    limit,
                    incoming: tclk.incoming_frame_counter,
                    incoming_valid: tclk.incoming_frame_counter_valid,
                })
            } else {
                if tclk.outgoing_frame_counter > tclk.outgoing_frame_counter_limit
                    || tclk.outgoing_frame_counter_limit != state.tclk_counter_limit
                {
                    return Err(SecurityStoreError::Corrupt);
                }
                Some(TclkCounters {
                    outgoing: tclk.outgoing_frame_counter,
                    limit: tclk.outgoing_frame_counter_limit,
                    incoming: tclk.incoming_frame_counter,
                    incoming_valid: tclk.incoming_frame_counter_valid,
                })
            }
        } else if cfg!(any(feature = "distributed-security", test))
            && state.node_join_link_key_type.is_distributed()
        {
            None
        } else {
            // A `legacy_default_tclk` network has no unique key to maintain:
            // the default global Trust Center link key draws from the NWK
            // counter space handled above, so there is no separate APS
            // reservation to extend. If the Trust Center transports a unique
            // key to such a node, though, the APS layer installs it with no
            // reservation and an outgoing counter of zero — a reboot would
            // replay it. Adopt it durably here instead, which also retires the
            // transitional representation.
            let adopted = self
                .bdb
                .zdo()
                .aps()
                .security()
                .key_table()
                .iter()
                .find(|entry| {
                    entry.key_type == zigbee_aps::security::ApsKeyType::TrustCenterLinkKey
                })
                .map(|entry| {
                    (
                        entry.partner_address,
                        entry.key,
                        entry.outgoing_frame_counter,
                        entry.incoming_frame_counter,
                        entry.incoming_frame_counter_valid,
                    )
                });
            match adopted {
                Some((partner, key, outgoing, incoming, incoming_valid)) => {
                    let current = outgoing.max(state.tclk_counter_limit);
                    let limit = current
                        .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                        .ok_or(SecurityStoreError::CounterExhausted)?;
                    state.tclk_present = true;
                    state.legacy_default_tclk = false;
                    state.trust_center_address = partner;
                    state.trust_center_link_key = key;
                    state.tclk_counter_limit = limit;
                    state.tclk_incoming_counter = incoming;
                    state.tclk_incoming_counter_valid = incoming_valid;
                    state.validate()?;
                    adopted_current = Some(current);
                    Some(TclkCounters {
                        outgoing: current,
                        limit,
                        incoming,
                        incoming_valid,
                    })
                }
                None => None,
            }
        };

        let mut changed = adopted_current.is_some()
            || forwarding_changed
            || network_key_changed
            || staged_key_changed
            || update_id_changed
            || pan_id_changed
            || channel_changed
            || short_address_changed
            || nwk_lifecycle_changed
            || end_device_timeout_changed;
        let mut new_global_limit = nib.outgoing_frame_counter_limit;
        if nib
            .outgoing_frame_counter_limit
            .saturating_sub(nib.outgoing_frame_counter)
            <= LOW_WATER
        {
            new_global_limit = nib
                .outgoing_frame_counter_limit
                .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                .ok_or(SecurityStoreError::CounterExhausted)?;
            state.global_counter_limit = new_global_limit;
            changed = true;
        }

        let mut new_tclk_limit = state.tclk_counter_limit;
        if let Some(tclk) = tclk {
            if tclk.limit.saturating_sub(tclk.outgoing) <= LOW_WATER {
                new_tclk_limit = tclk
                    .limit
                    .checked_add(zigbee_bdb::FRAME_COUNTER_RESERVATION_SIZE)
                    .ok_or(SecurityStoreError::CounterExhausted)?;
                state.tclk_counter_limit = new_tclk_limit;
                changed = true;
            }

            // Incoming replay floors are appended through
            // `commit_replay_counter` before any frame side effect. Keep the
            // full snapshot current when another mutation already requires a
            // checkpoint, but never rewrite it solely for an incoming frame.
            state.tclk_incoming_counter = tclk.incoming;
            state.tclk_incoming_counter_valid = tclk.incoming_valid;
        }

        if !changed {
            #[cfg(feature = "router")]
            R::record_network_key_snapshot(self, &state);
            #[cfg(feature = "router")]
            self.bdb
                .zdo_mut()
                .aps_mut()
                .complete_network_key_forwarding_checkpoint();
            return Ok(false);
        }
        store.store(&state)?;

        self.bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .outgoing_frame_counter_limit = new_global_limit;
        if tclk.is_some() {
            let entry = self
                .bdb
                .zdo_mut()
                .aps_mut()
                .security_mut()
                .find_key_mut(
                    &state.trust_center_address,
                    zigbee_aps::security::ApsKeyType::TrustCenterLinkKey,
                )
                .ok_or(SecurityStoreError::Corrupt)?;
            entry.outgoing_frame_counter_limit = new_tclk_limit;
            if let Some(current) = adopted_current {
                entry.outgoing_frame_counter = current;
            }
        }
        #[cfg(feature = "router")]
        R::record_network_key_snapshot(self, &state);
        #[cfg(feature = "router")]
        self.bdb
            .zdo_mut()
            .aps_mut()
            .complete_network_key_forwarding_checkpoint();
        Ok(true)
    }

    /// Clear commissioned state while preserving outgoing counter bounds.
    pub fn factory_reset_security_state<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        let (global_counter_limit, tclk_counter_limit) = store
            .load()?
            .map(|state| (state.global_counter_limit, state.tclk_counter_limit))
            .unwrap_or((0, 0));
        let mut state = PersistentSecurityState::empty();
        state.global_counter_limit = global_counter_limit;
        state.tclk_counter_limit = tclk_counter_limit;
        store.store(&state)
    }

    /// Clear persisted network identity when firmware selects a different EUI.
    ///
    /// Outgoing counter reservations are preserved, so reflashing one board
    /// with a different device role cannot reuse a prior key/counter pair.
    pub fn reset_security_state_if_identity_changed<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        configured_ieee: IeeeAddress,
    ) -> Result<bool, SecurityStoreError> {
        let Some(state) = store.load()? else {
            return Ok(false);
        };
        if state.ieee_address == [0; 8] || state.ieee_address == configured_ieee {
            return Ok(false);
        }
        self.factory_reset_security_state(store)?;
        Ok(true)
    }

    /// Factory-reset the stack while retaining outgoing counter bounds that
    /// prevent key/counter reuse on a later commissioning attempt.
    pub async fn factory_reset_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_with_security_store_mode(store, true)
            .await
    }

    /// [`Self::factory_reset_with_security_store`] without transmitting the
    /// NWK Leave ([`zigbee_bdb::BdbLayer::factory_reset_locally`]): a host
    /// wipes its coordinator before a restore or a new network.
    pub async fn local_factory_reset_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_with_security_store_mode(store, false)
            .await
    }

    async fn factory_reset_with_security_store_mode<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        announce_leave: bool,
    ) -> Result<(), event_loop::StartError> {
        self.factory_reset_security_state(store)
            .map_err(event_loop::StartError::PersistenceFailed)?;
        let result = self.factory_reset_stack(announce_leave).await;
        // The reset state is already durable in `store`.
        self.state_dirty = false;
        result.map_err(event_loop::StartError::CommissioningFailed)
    }

    /// Process an incoming frame with crash-safe counter maintenance.
    pub async fn process_incoming_with_security_store<S: SecurityStateStore>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        self.process_incoming_with_security_store_mode::<S, false>(indication, clusters, store)
            .await
    }

    /// Run one sleepy-poll cycle and consume the delivered frame through the
    /// *durable* receive path.
    ///
    /// A sleepy end device receives nearly all of its addressed traffic as a
    /// poll response, so this is the path that matters for R22 §4.5.2 frame
    /// counter / replay durability: the delivered frame must commit its NWK
    /// replay counter and any lifecycle transition to the security journal
    /// exactly like a frame taken by the main receive path. `DEFER_RESET`
    /// mirrors the calling tick so Leave/factory-reset ordering is identical
    /// on both paths.
    ///
    /// Routing roles never reach here — see
    /// [`DeviceRole::ed_run_poll_with_security_store`].
    #[inline(never)]
    pub(crate) async fn run_sleepy_poll_with_security_store<
        S: SecurityStateStore,
        const DEFER_RESET: bool,
    >(
        &mut self,
        now_ms: u32,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        // A forced poll fetches an indirect End Device Timeout Response (or a
        // command the parent queued while we slept) and deliberately bypasses
        // the automatic-polling and sleepy gates: it is a keepalive
        // obligation, not an application poll.
        let forced = R::ed_take_forced_poll(self);
        if !forced
            && !event_loop::automatic_poll_due(
                self.automatic_polling,
                self.is_sleepy(),
                self.bdb.tclk_exchange_active(),
                self.power.should_poll(now_ms),
            )
        {
            return Ok(None);
        }
        // Failure accounting and recovery live in the single `poll()` choke
        // point (which also covers application-driven OTA fast polls), so this
        // path only needs to consume a delivered frame.
        let Ok(Some(frame)) = self.poll().await else {
            return Ok(None);
        };
        self.process_incoming_with_security_store_mode::<S, DEFER_RESET>(&frame, clusters, store)
            .await
    }

    /// Process one frame while leaving application-owned reset/recommission
    /// cleanup to the composition root.
    ///
    /// An accepted `Mgmt_Leave_req` still commits its security-state transition
    /// before the APS ACK and `Mgmt_Leave_rsp`; only the later cross-journal
    /// child/APS/application cleanup remains deferred.
    ///
    /// An occupied binding transaction returns `SecurityStoreError::Full`
    /// without processing the new frame. Save the APS tables and complete the
    /// pending binding transaction before receiving another frame.
    pub async fn process_incoming_with_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        self.process_incoming_with_security_store_mode::<S, true>(indication, clusters, store)
            .await
    }

    async fn process_incoming_with_security_store_mode<
        S: SecurityStateStore,
        const DEFER_RESET: bool,
    >(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Binding transaction must complete before another receive");
            return Err(SecurityStoreError::Full);
        }
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        let durable_replay = self.replay_floors_can_be_durable(store)?;
        self.set_nwk_lifecycle_persistence_enabled(true);
        self.set_network_key_persistence_enabled(true);
        self.defer_aps_ack = true;
        let mut replay_error = None;
        let event = {
            let mut replay_commit = |replay| {
                if !durable_replay {
                    return true;
                }
                match store.commit_replay_counter(replay) {
                    Ok(()) => true,
                    Err(error) => {
                        replay_error = Some(error);
                        false
                    }
                }
            };
            self.process_incoming_with_replay_commit(
                indication,
                clusters,
                &mut replay_commit,
                false,
            )
            .await
        };
        if let Some(error) = replay_error {
            self.defer_aps_ack = false;
            self.deferred_mgmt_leave = None;
            self.bdb.zdo_mut().aps_mut().discard_pending_aps_ack();
            self.abort_nwk_lifecycle_persistence();
            self.abort_network_key_persistence();
            self.bdb.zdo_mut().aps_mut().abort_data_persistence();
            return Err(error);
        }
        if self.binding_persistence_pending() {
            // The composition must save its APS snapshot before either replay
            // floor becomes durable or any ACK/response can escape.
            self.defer_aps_ack = false;
            return Ok(event);
        }
        let trust_center_removal = core::mem::take(&mut self.trust_center_removal_pending);
        let deferred_mgmt_leave = self.deferred_mgmt_leave.take();
        // A rejoin request (parent NWK Leave with rejoin, parent left, address
        // conflict) can arrive before the initial commissioning committed —
        // e.g. a parent ages out a child whose unique-TCLK exchange is still
        // running. No commissioned network exists to rejoin, so the join is
        // abandoned like a failed TCLK exchange and steering restarts.
        let commissioning_abandoned = deferred_mgmt_leave.is_none()
            && !trust_center_removal
            && matches!(
                event.as_ref(),
                Some(event_loop::StackEvent::RejoinRequested)
            )
            && (self.bdb.tclk_exchange_active() || Self::commissioning_uncommitted(store));
        let event = if commissioning_abandoned {
            log::warn!(
                "[Runtime] Rejoin requested before commissioning committed — abandoning the join"
            );
            self.abandon_uncommitted_commissioning();
            Some(event_loop::StackEvent::CommissioningComplete { success: false })
        } else {
            event
        };
        let persist_result = (|| {
            if trust_center_removal || commissioning_abandoned {
                self.factory_reset_security_state(store)?;
            } else {
                match &event {
                    Some(event_loop::StackEvent::RejoinRequested) => {
                        self.persist_rejoin_pending(store, true)?;
                    }
                    Some(event_loop::StackEvent::Left | event_loop::StackEvent::LeaveRequested) => {
                        self.factory_reset_security_state(store)?;
                    }
                    _ => {}
                }
            }
            if !trust_center_removal && !commissioning_abandoned && deferred_mgmt_leave.is_none() {
                self.refresh_security_state(store)?;
                self.tombstone_retired_security_state_replay_counters(store)?;
                if let Some(replay) = self.pending_network_key_replay()
                    && durable_replay
                {
                    store.commit_replay_counter(security_store::PersistentReplayCounter::Aps(
                        replay,
                    ))?;
                }
                if let Some(replay) = self.bdb.zdo().aps().pending_data_replay()
                    && durable_replay
                {
                    store.commit_replay_counter(security_store::PersistentReplayCounter::Aps(
                        replay,
                    ))?;
                }
            }
            Ok(())
        })();
        self.defer_aps_ack = false;
        match persist_result {
            Ok(()) => {
                self.bdb.zdo_mut().aps_mut().complete_data_persistence();
                if let Some((_, persistence)) = self.pending_nwk_lifecycle_replay() {
                    match persistence {
                        zigbee_nwk::nlde::NwkLifecyclePersistence::ChildState => {}
                        _ if trust_center_removal
                            || commissioning_abandoned
                            || matches!(
                                event.as_ref(),
                                Some(
                                    event_loop::StackEvent::Left
                                        | event_loop::StackEvent::LeaveRequested
                                )
                            ) =>
                        {
                            self.abort_nwk_lifecycle_persistence();
                        }
                        _ => {
                            // The snapshot above committed the lifecycle
                            // state; the NWK floor itself is RAM-only.
                            self.bdb
                                .zdo_mut()
                                .nwk_mut()
                                .complete_lifecycle_persistence()
                                .await;
                        }
                    }
                } else {
                    self.abort_nwk_lifecycle_persistence();
                }
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .complete_network_key_persistence();
                if let Some(pending) = deferred_mgmt_leave {
                    let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
                    if self
                        .bdb
                        .zdo_mut()
                        .send_deferred_mgmt_leave_response(
                            pending.source,
                            pending.transaction_sequence,
                        )
                        .await
                        .is_err()
                    {
                        log::warn!(
                            "[Runtime] Mgmt_Leave response failed after durable leave intent"
                        );
                    }
                    if pending.request.remove_children {
                        log::info!(
                            "[Runtime] Mgmt_Leave remove-children requested; local leave clears child state"
                        );
                    }
                    self.remote_reporting.clear();
                    let leave_result = self
                        .bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(pending.request.rejoin)
                        .await;
                    if pending.request.rejoin {
                        self.bdb.zdo_mut().nwk_mut().set_joined(false);
                        self.reset_identify_clusters();
                        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    } else {
                        if leave_result.is_err() {
                            log::warn!(
                                "[Runtime] Mgmt_Leave notification failed; clearing local NWK state"
                            );
                            let _ = self.bdb.zdo_mut().nlme_reset(false);
                        }
                        self.mark_left();
                    }
                    return Ok(event);
                }
                if matches!(
                    event.as_ref(),
                    Some(event_loop::StackEvent::RejoinRequested)
                ) {
                    // The only queue this drains on an end device is its own
                    // address-conflict status. It deliberately runs after the
                    // rejoin intent snapshot and NWK replay floor above, so a
                    // received frame cannot expose 0x0D traffic before both
                    // authenticated receive effects are durable.
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .complete_pending_end_device_conflict_announcement()
                        .await;
                }
                self.flush_pending_device_announce_with_security_store(store)
                    .await?;
                #[cfg(any(feature = "application-link-key-installation", feature = "router"))]
                let aps_ack_ready = {
                    #[cfg(feature = "application-link-key-installation")]
                    let application_key_persistence_pending =
                        self.application_key_persistence_pending();
                    #[cfg(not(feature = "application-link-key-installation"))]
                    let application_key_persistence_pending = false;
                    #[cfg(feature = "router")]
                    let security_indication_pending =
                        self.security_indication_persistence_pending();
                    #[cfg(not(feature = "router"))]
                    let security_indication_pending = false;
                    !application_key_persistence_pending && !security_indication_pending
                };
                #[cfg(not(any(
                    feature = "application-link-key-installation",
                    feature = "router"
                )))]
                let aps_ack_ready = true;
                if aps_ack_ready {
                    let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
                }
                // Our own fragmented data may go out only once this frame's
                // security effects are durable, like the APS ACK above.
                #[cfg(feature = "router")]
                self.service_fragmented_send().await;
                if trust_center_removal {
                    if self
                        .bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(false)
                        .await
                        .is_err()
                    {
                        let _ = self.bdb.zdo_mut().nlme_reset(false);
                    }
                    self.mark_left();
                }
                Ok(event)
            }
            Err(error) => {
                self.bdb.zdo_mut().aps_mut().discard_pending_aps_ack();
                self.bdb.zdo_mut().aps_mut().abort_data_persistence();
                self.abort_nwk_lifecycle_persistence();
                self.abort_network_key_persistence();
                Err(error)
            }
        }
    }

    fn persist_rejoin_pending<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
        pending: bool,
    ) -> Result<(), SecurityStoreError> {
        let mut state = Self::load_valid_security_state(store)?;
        if !state.commissioned {
            return Err(SecurityStoreError::Corrupt);
        }
        if state.rejoin_pending != pending {
            state.rejoin_pending = pending;
            store.store(&state)?;
        }
        Ok(())
    }

    /// Tick reporting and pending responses with crash-safe counter
    /// maintenance.
    pub fn tick_with_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        #[cfg(any(feature = "router", test))]
        let future = self
            .tick_with_security_store_mode::<S, event_loop::DynamicActionStartup, false>(
                elapsed_secs,
                clusters,
                store,
            );
        #[cfg(not(any(feature = "router", test)))]
        let future = self
            .tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, false>(
                elapsed_secs,
                clusters,
                store,
            );
        future
    }

    /// Tick with pending Join/Toggle actions restricted to Network Steering.
    ///
    /// This is the store-backed tick used by end-device, relay, and parent
    /// router compositions. Its action dispatcher cannot construct the
    /// coordinator formation future.
    pub fn tick_with_steering_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        self.tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Steering-only tick that reports a reset action before mutating durable
    /// security state.
    pub fn tick_with_steering_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    {
        self.tick_with_security_store_mode::<S, event_loop::SteeringActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Tick with pending Join/Toggle actions restricted to coordinator
    /// formation.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_coordinator_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::CoordinatorActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Coordinator tick that reports a reset action before mutating durable
    /// security state.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_coordinator_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::CoordinatorActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Tick with pending Join/Toggle actions restricted to distributed
    /// router-owned network formation.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_distributed_security_store<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::DistributedActionStartup, false>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    /// Distributed-router tick that reports a reset action before mutating
    /// durable security state.
    #[cfg(any(feature = "router", test))]
    pub fn tick_with_distributed_security_store_deferred_reset<S: SecurityStateStore>(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> impl core::future::Future<Output = Result<event_loop::TickResult, SecurityStoreError>>
    where
        R: crate::role::ParentRole,
    {
        self.tick_with_security_store_mode::<S, event_loop::DistributedActionStartup, true>(
            elapsed_secs,
            clusters,
            store,
        )
    }

    #[inline(never)]
    async fn tick_with_security_store_mode<
        S: SecurityStateStore,
        A: event_loop::ActionStartup<R>,
        const DEFER_RESET: bool,
    >(
        &mut self,
        elapsed_secs: u16,
        clusters: &mut [ClusterRef<'_>],
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError> {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Binding transaction must complete before ticking");
            return Err(SecurityStoreError::Full);
        }
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        self.flush_pending_device_announce_with_security_store(store)
            .await?;
        self.tick_identify_clusters(elapsed_secs);
        #[cfg(feature = "router")]
        if self.pending_action.is_none()
            && let Some(indication) = self.take_pending_security_indication()
        {
            return Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::ApsSecurityIndication(indication),
            ));
        }
        let security_reset_action = matches!(
            self.pending_action,
            Some(UserAction::Leave | UserAction::FactoryReset)
        ) || (matches!(self.pending_action, Some(UserAction::Toggle))
            && self.is_joined());
        // A PAN coordinator never rejoins (`A::REJOIN` is false): it ignores
        // Leave requests (NWK and Mgmt_Leave), has no parent, and its
        // journal record cannot carry a pending rejoin (`validate`). A rejoin
        // armed anyway is dropped here, explicitly, rather than left pending.
        if !A::REJOIN && self.secure_rejoin_pending() {
            log::error!("[Runtime] PAN coordinator: dropping a pending secure rejoin");
            self.secure_rejoin_retry_at = None;
        }
        // A user action that asks for recovery and a due automatic retry both
        // resolve to the same secured rejoin. They are selected together so
        // that rejoin is awaited from a single place: an `.await` embeds the
        // awaited future here, and a second copy of this one would carry a
        // second copy of the whole secured-rejoin sequence in flash.
        let recovery_action = A::REJOIN
            && self.secure_rejoin_pending()
            && matches!(
                self.pending_action,
                Some(UserAction::Join | UserAction::Rejoin | UserAction::Toggle)
            );
        let rejoin_now = A::REJOIN
            && (recovery_action
                || (self.pending_action.is_none() && self.secure_rejoin_retry_due()));
        let result = if security_reset_action {
            self.pending_action = None;
            if !DEFER_RESET {
                await_out_of_line!(self.factory_reset_with_security_store(store)).map_err(
                    |error| match error {
                        event_loop::StartError::PersistenceFailed(error) => error,
                        _ => SecurityStoreError::Hardware,
                    },
                )?;
            }
            event_loop::TickResult::Event(event_loop::StackEvent::Left)
        } else if rejoin_now {
            // Already `None` on the due-retry path; consumed here on the
            // user-action path so the action is not replayed next tick.
            self.pending_action = None;
            await_out_of_line!(A::retry_rejoin_with_security_store(self, store))?
        } else {
            if let Some(action) = self.pending_action.take() {
                if matches!(action, UserAction::Join | UserAction::Toggle) {
                    log::info!("[Runtime] User action: Join");
                    match await_out_of_line!(A::start_with_security_store(self, store)) {
                        Ok(addr) => event_loop::TickResult::Event(event_loop::StackEvent::Joined {
                            short_address: addr,
                            channel: self.channel(),
                            pan_id: self.pan_id(),
                        }),
                        Err(event_loop::StartError::PersistenceFailed(error)) => {
                            return Err(error);
                        }
                        Err(_) => event_loop::TickResult::Event(
                            event_loop::StackEvent::CommissioningComplete { success: false },
                        ),
                    }
                } else {
                    await_out_of_line!(
                        self.handle_action_with_security_store::<A, S>(action, store)
                    )?
                }
            } else {
                await_out_of_line!(self.flush_pending_responses());
                if !self.is_joined() {
                    event_loop::TickResult::Idle
                } else {
                    // Still driven straight from this tick: wrapping the
                    // sequence in a further `async fn` adds several KiB of
                    // transient stack on Series-1 devices. `await_out_of_line!`
                    // keeps each step's state pinned right here and moves only
                    // its code out of this coroutine.
                    await_out_of_line!(self.run_aps_maintenance());
                    await_out_of_line!(self.run_nwk_maintenance(elapsed_secs));
                    // A leaf has no routing maintenance, but an authenticated
                    // Network Update still changes its PAN after the R22
                    // delivery interval. It can also owe the required
                    // 0xFFFD status for its own address conflict. Run only
                    // that bounded lifecycle subset; routers drain it from
                    // their normal pending-routing maintenance above.
                    if !R::CAN_ROUTE {
                        await_out_of_line!(
                            self.bdb
                                .zdo_mut()
                                .aps_mut()
                                .nwk_mut()
                                .process_pending_end_device_lifecycle()
                        );
                    }
                    R::ed_advance_timers(self, elapsed_secs);

                    self.reporting.tick(elapsed_secs);
                    #[cfg(any(feature = "finding-binding", feature = "finding-binding-target"))]
                    self.apply_fb_target_request();
                    #[cfg(feature = "finding-binding")]
                    await_out_of_line!(self.run_finding_binding_tick(elapsed_secs));
                    #[cfg(all(
                        feature = "finding-binding-target",
                        not(feature = "finding-binding")
                    ))]
                    self.run_finding_binding_target_tick(elapsed_secs);
                    await_out_of_line!(self.send_due_reports(clusters));
                    self.update_pending_tx_flag();

                    // Advance commissioning before polling/result generation.
                    // A terminal transition wins immediately; otherwise the
                    // poll still runs and any application event it produces is
                    // returned without being replaced by commissioning.
                    #[cfg(feature = "centralized-tclk")]
                    if self.bdb.tclk_exchange_active()
                        && let Some(event) = await_out_of_line!(
                            self.advance_commissioning_with_security_store(store)
                        )?
                    {
                        self.refresh_security_state(store)?;
                        self.tombstone_retired_security_state_replay_counters(store)?;
                        return Ok(event_loop::TickResult::Event(event));
                    }

                    let now_ms = self.advance_power_clock(elapsed_secs);
                    let poll_event =
                        await_out_of_line!(
                            R::ed_run_poll_with_security_store::<M, S, DEFER_RESET>(
                                self, now_ms, clusters, store
                            )
                        )?;
                    await_out_of_line!(R::ed_service(self));

                    if let Some(event) = poll_event {
                        event_loop::TickResult::Event(event)
                    } else if R::CAN_ROUTE {
                        self.tick_power_state(now_ms)
                    } else {
                        event_loop::sleep_decision_to_tick(self.power.decide(now_ms))
                    }
                }
            }
        };
        let result = self.commissioning_tick_hint(result);
        self.refresh_security_state(store)?;
        self.tombstone_retired_security_state_replay_counters(store)?;
        Ok(result)
    }

    /// Advance the event-driven unique Trust Center link-key exchange by one
    /// bounded step using the durable security store for persistence.
    ///
    /// Network security was reserved before `Device_annce`; here the unique
    /// TCLK/counter is reserved before Verify-Key and the commissioned network
    /// is committed only after a successful Confirm-Key. Returns a
    /// `CommissioningComplete` event on a terminal transition.
    #[cfg(feature = "centralized-tclk")]
    async fn advance_commissioning_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<Option<event_loop::StackEvent>, SecurityStoreError> {
        if !self.bdb.tclk_exchange_active() {
            return Ok(None);
        }
        let progress = {
            let mut persistence = CommissioningSecurityPersistence::new(store)?;
            let progress = self.bdb.advance_tclk_exchange(Some(&mut persistence)).await;
            if let Some(error) = persistence.take_error() {
                return Err(error);
            }
            progress
        };
        match progress {
            zigbee_bdb::TclkProgress::InProgress => Ok(None),
            zigbee_bdb::TclkProgress::Complete => {
                self.state_dirty = true;
                log::info!("[Runtime] Commissioning security complete — network committed");
                Ok(Some(event_loop::StackEvent::CommissioningComplete {
                    success: true,
                }))
            }
            zigbee_bdb::TclkProgress::Failed(status) => {
                log::warn!("[Runtime] Commissioning security failed: {:?}", status);
                // BDB already reset NWK/MAC and cleared the on-network flag;
                // mirror that in the runtime so we stop servicing consistently.
                self.mark_left();
                Ok(Some(event_loop::StackEvent::CommissioningComplete {
                    success: false,
                }))
            }
        }
    }

    /// Handle one queued user action entirely on the durable path.
    ///
    /// The storeless [`ZigbeeDevice::handle_action_with`] sibling is a single
    /// generic function whose arms cover the whole lifecycle, so naming it
    /// from this tick links a *volatile twin of every lifecycle transition* —
    /// `A::start`, `retry_secure_rejoin`, `secure_rejoin` (and through it a
    /// second `NwkLayer::join_via_rejoin` monomorphization), `leave` and
    /// `factory_reset` — beside the durable versions the product actually
    /// runs. Runtime interception in the caller cannot remove them: the arms
    /// are emitted at monomorphization time regardless of reachability.
    ///
    /// Every arm here therefore resolves to the security-store equivalent, so
    /// a `Rejoin` or `PermitJoin` serviced from this tick commits its result
    /// to the security journal exactly like the paths the caller intercepts.
    async fn handle_action_with_security_store<A, S: SecurityStateStore>(
        &mut self,
        action: UserAction,
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError>
    where
        A: event_loop::ActionStartup<R>,
    {
        let action = match action {
            UserAction::Toggle if self.is_joined() => UserAction::Leave,
            UserAction::Toggle => UserAction::Join,
            other => other,
        };
        match action {
            // `Toggle` cannot reach here — it was resolved above — and is
            // folded into the join arm so no panic path is linked for a state
            // that cannot occur.
            UserAction::Join | UserAction::Toggle => {
                if A::REJOIN && self.secure_rejoin_pending() {
                    return await_in_place!(A::retry_rejoin_with_security_store(self, store));
                }
                log::info!("[Runtime] User action: Join");
                match await_in_place!(A::start_with_security_store(self, store)) {
                    Ok(addr) => Ok(event_loop::TickResult::Event(
                        event_loop::StackEvent::Joined {
                            short_address: addr,
                            channel: self.channel(),
                            pan_id: self.pan_id(),
                        },
                    )),
                    Err(event_loop::StartError::PersistenceFailed(error)) => Err(error),
                    Err(_) => Ok(event_loop::TickResult::Event(
                        event_loop::StackEvent::CommissioningComplete { success: false },
                    )),
                }
            }
            UserAction::Rejoin if A::REJOIN => {
                log::info!("[Runtime] User action: Rejoin");
                await_in_place!(A::retry_rejoin_with_security_store(self, store))
            }
            UserAction::Rejoin => {
                log::warn!("[Runtime] User action: Rejoin refused (PAN coordinator)");
                Ok(event_loop::TickResult::Idle)
            }
            UserAction::Leave | UserAction::FactoryReset => {
                log::info!("[Runtime] User action: Leave/Factory Reset");
                self.factory_reset_with_security_store(store)
                    .await
                    .map_err(|error| match error {
                        event_loop::StartError::PersistenceFailed(error) => error,
                        _ => SecurityStoreError::Hardware,
                    })?;
                Ok(event_loop::TickResult::Event(event_loop::StackEvent::Left))
            }
            UserAction::PermitJoin(duration) => {
                log::info!("[Runtime] User action: PermitJoin({}s)", duration);
                let _ = self.bdb.zdo_mut().nlme_permit_joining(duration).await;
                Ok(event_loop::TickResult::Event(
                    event_loop::StackEvent::PermitJoinChanged { open: duration > 0 },
                ))
            }
        }
    }

    /// A retry armed while the initial commissioning was still staged
    /// (keepalive failures or a user action inside the unique-TCLK window):
    /// no commissioned network exists to rejoin, so the join is abandoned and
    /// steering restarts, exactly as for a rejoin request in that window.
    /// Returns whether it was abandoned. A record that fails to load is not
    /// "uncommitted" and still fails closed in the caller.
    ///
    /// Out of line so the loaded record stays out of the rejoin chain's
    /// async frames (stack-gated on BL702).
    #[inline(never)]
    fn abandon_uncommitted_rejoin_retry<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, SecurityStoreError> {
        if !Self::commissioning_uncommitted(store) {
            return Ok(false);
        }
        log::warn!(
            "[Runtime] Secure-rejoin retry before commissioning committed — abandoning the join"
        );
        self.secure_rejoin_retry_at = None;
        self.abandon_uncommitted_commissioning();
        self.factory_reset_security_state(store)?;
        Ok(true)
    }

    async fn retry_secure_rejoin_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<event_loop::TickResult, SecurityStoreError> {
        if self.abandon_uncommitted_rejoin_retry(store)? {
            return Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::CommissioningComplete { success: false },
            ));
        }
        log::info!("[Runtime] Retrying persisted rejoin policy");
        match await_in_place!(self.rejoin_with_security_store(store)) {
            Ok(addr) => Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::Joined {
                    short_address: addr,
                    channel: self.channel(),
                    pan_id: self.pan_id(),
                },
            )),
            Err(event_loop::StartError::PersistenceFailed(error)) => Err(error),
            Err(_) => Ok(event_loop::TickResult::Event(
                event_loop::StackEvent::CommissioningComplete { success: false },
            )),
        }
    }

    /// Save critical network state to non-volatile storage.
    ///
    /// Call after: join, key update, bind/unbind, group changes, or before sleep.
    ///
    /// Every write error is returned; the record is only complete when this
    /// returns `Ok`. The NWK frame counter is persisted write-ahead: the stored
    /// value is a reservation limit that every counter the device can transmit
    /// stays below, and the live NIB reservation is only extended after that
    /// limit is durably written.
    ///
    /// This legacy item-by-item format is not crash-safe as a whole and does
    /// not persist the Trust Center link key, APS key table, bindings or
    /// groups. New secured devices must use `SecurityStateStore` and
    /// `start_or_resume_with_security_store()`.
    #[cfg(feature = "legacy-nv")]
    #[deprecated(
        note = "legacy NV does not persist TCLK/bindings; use SecurityStateStore with start_or_resume_with_security_store()"
    )]
    pub fn save_state(&mut self, nv: &mut dyn NvStorage) -> Result<(), crate::nv_storage::NvError> {
        // Write-ahead the frame counter first so a later item failure can never
        // leave the NIB transmitting above the durable limit.
        if let Some(key_entry) = self.bdb.zdo().nwk().security().active_key() {
            let (key, seq) = (key_entry.key, key_entry.seq_number);
            let nib = self.bdb.zdo().nwk().nib();
            let current = nib.outgoing_frame_counter;
            let limit = current
                .saturating_add(LEGACY_NV_FRAME_COUNTER_RESERVATION)
                .max(nib.outgoing_frame_counter_limit);
            nv.write(NvItemId::NwkFrameCounter, &limit.to_le_bytes())?;
            let extended = self
                .bdb
                .zdo_mut()
                .nwk_mut()
                .nib_mut()
                .set_frame_counter_reservation(current, limit);
            debug_assert!(extended);
            nv.write(NvItemId::NwkKey, &key)?;
            nv.write(NvItemId::NwkKeySeqNum, &[seq])?;
        }

        let nib = self.bdb.zdo().nwk().nib();
        // Network identity
        nv.write(NvItemId::NwkPanId, &nib.pan_id.0.to_le_bytes())?;
        nv.write(NvItemId::NwkChannel, &[nib.logical_channel])?;
        nv.write(
            NvItemId::NwkShortAddress,
            &nib.network_address.0.to_le_bytes(),
        )?;
        nv.write(NvItemId::NwkExtendedPanId, &nib.extended_pan_id)?;
        nv.write(NvItemId::NwkIeeeAddress, &nib.ieee_address)?;
        nv.write(NvItemId::NwkDepth, &[nib.depth])?;
        nv.write(
            NvItemId::NwkParentAddress,
            &nib.parent_address.0.to_le_bytes(),
        )?;
        // Only a known-good `nwkUpdateId` may be written. Persisting the
        // placeholder of an unknown state would let the next boot read back a
        // "known" 0 and start rejecting every beacon in 0x81..=0xFF as stale,
        // so the item is removed instead and the unknown state survives.
        match nib.nwk_update_id() {
            Some(update_id) => nv.write(NvItemId::NwkUpdateId, &[update_id])?,
            None => match nv.delete(NvItemId::NwkUpdateId) {
                Ok(()) | Err(crate::nv_storage::NvError::NotFound) => {}
                Err(error) => return Err(error),
            },
        }

        // BDB state
        let attributes = self.bdb.attributes();
        nv.write(
            NvItemId::BdbCommissioningMode,
            &[attributes.commissioning_mode.0],
        )?;
        nv.write(
            NvItemId::BdbPrimaryChannelSet,
            &attributes.primary_channel_set.0.to_le_bytes(),
        )?;
        nv.write(
            NvItemId::BdbSecondaryChannelSet,
            &attributes.secondary_channel_set.0.to_le_bytes(),
        )?;
        nv.write(
            NvItemId::BdbCommissioningGroupId,
            &attributes.commissioning_group_id.to_le_bytes(),
        )?;
        // Written last: a record interrupted part-way still restores as
        // "not on a network" (or as the previous complete record).
        let on_network: u8 = if self.bdb.is_on_network() { 1 } else { 0 };
        nv.write(NvItemId::BdbNodeIsOnNetwork, &[on_network])?;

        log::debug!(
            "[NV] Saved network state (PAN=0x{:04X}, ch={}, addr=0x{:04X})",
            nib.pan_id.0,
            nib.logical_channel,
            nib.network_address.0
        );
        Ok(())
    }

    /// Restore network state from non-volatile storage.
    ///
    /// Call on startup before `start()`. If state is found, the device can
    /// attempt rejoin instead of full commissioning.
    /// Returns `Ok(true)` if valid state was restored and `Ok(false)` when
    /// there is no complete on-network record.
    ///
    /// The stored frame counter is treated as a floor: the device resumes
    /// `LEGACY_NV_FRAME_COUNTER_MARGIN` above it (covering records written by
    /// the older format, which stored the live counter rather than a limit)
    /// and writes the new reservation limit back *before* installing it, so a
    /// reset between restore and the next save can never reuse a counter. If
    /// that write-ahead fails nothing is applied and the error is returned.
    ///
    /// This legacy format is not suitable for production secured restore; use
    /// `restore_security_state()` through
    /// `start_or_resume_with_security_store()` instead.
    #[cfg(feature = "legacy-nv")]
    #[deprecated(
        note = "legacy NV does not persist TCLK/bindings; use SecurityStateStore with start_or_resume_with_security_store()"
    )]
    pub fn restore_state(
        &mut self,
        nv: &mut dyn NvStorage,
    ) -> Result<bool, crate::nv_storage::NvError> {
        let mut buf = [0u8; 16];

        // Check if we have stored network state
        let on_network = match nv.read(NvItemId::BdbNodeIsOnNetwork, &mut buf) {
            Ok(1) => buf[0] != 0,
            _ => return Ok(false),
        };
        if !on_network {
            return Ok(false);
        }

        // Read and validate the whole record before touching the NIB.
        let pan_id = match nv.read(NvItemId::NwkPanId, &mut buf) {
            Ok(2) => PanId(u16::from_le_bytes([buf[0], buf[1]])),
            _ => return Ok(false),
        };
        let channel = match nv.read(NvItemId::NwkChannel, &mut buf) {
            Ok(1) => buf[0],
            _ => return Ok(false),
        };
        let short_addr = match nv.read(NvItemId::NwkShortAddress, &mut buf) {
            Ok(2) => ShortAddress(u16::from_le_bytes([buf[0], buf[1]])),
            _ => return Ok(false),
        };
        let mut epid = [0u8; 8];
        if nv.read(NvItemId::NwkExtendedPanId, &mut epid).is_err() {
            return Ok(false);
        }
        let depth = match nv.read(NvItemId::NwkDepth, &mut buf) {
            Ok(1) => buf[0],
            _ => 1,
        };
        let parent = match nv.read(NvItemId::NwkParentAddress, &mut buf) {
            Ok(2) => ShortAddress(u16::from_le_bytes([buf[0], buf[1]])),
            _ => ShortAddress(0x0000),
        };
        // A record written before this item existed — or one saved while the
        // update state was unknown — says nothing about the network's update
        // state. Restore "unknown" rather than a known 0.
        let update_id = match nv.read(NvItemId::NwkUpdateId, &mut buf) {
            Ok(1) => Some(buf[0]),
            _ => {
                log::debug!("[NV] No NwkUpdateId item — nwkUpdateId restored as unknown");
                None
            }
        };
        let mut ieee = None;
        let mut ieee_buf = [0u8; 8];
        if let Ok(8) = nv.read(NvItemId::NwkIeeeAddress, &mut ieee_buf) {
            ieee = Some(ieee_buf);
        }

        let mut network_key = None;
        let mut key_buf = [0u8; 16];
        if let Ok(16) = nv.read(NvItemId::NwkKey, &mut key_buf) {
            let seq = match nv.read(NvItemId::NwkKeySeqNum, &mut buf) {
                Ok(1) => buf[0],
                _ => 0,
            };
            // A key without its counter floor cannot be resumed safely.
            let stored = match nv.read(NvItemId::NwkFrameCounter, &mut buf) {
                Ok(4) => u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]),
                _ => return Ok(false),
            };
            let current = stored.saturating_add(LEGACY_NV_FRAME_COUNTER_MARGIN);
            let limit = current.saturating_add(LEGACY_NV_FRAME_COUNTER_RESERVATION);
            // Write-ahead: the new limit is durable before any counter below
            // it can be transmitted.
            nv.write(NvItemId::NwkFrameCounter, &limit.to_le_bytes())?;
            network_key = Some((key_buf, seq, current, limit, stored));
        }

        // Apply to NIB
        {
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.pan_id = pan_id;
            nib.logical_channel = channel;
            nib.network_address = short_addr;
            nib.extended_pan_id = epid;
            nib.depth = depth;
            nib.parent_address = parent;
            nib.restore_nwk_update_id(update_id);
            // Restore IEEE address (critical for NWK security headers)
            if let Some(ieee) = ieee {
                nib.ieee_address = ieee;
            }
        }

        if let Some((key, seq, current, limit, stored)) = network_key {
            self.bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .set_network_key(key, seq);
            let nib = self.bdb.zdo_mut().nwk_mut().nib_mut();
            nib.active_key_seq_number = seq;
            nib.security_enabled = true;
            let installed = nib.set_frame_counter_reservation(current, limit);
            debug_assert!(installed);
            log::info!(
                "[NV] Restored NWK key seq={}, fc={} (stored floor={}, limit={})",
                seq,
                current,
                stored,
                limit
            );
        }

        // Mark as on-network in BDB
        self.bdb.attributes_mut().node_is_on_a_network = true;

        // Restore BDB attributes
        if let Ok(1) = nv.read(NvItemId::BdbCommissioningMode, &mut buf) {
            self.bdb.attributes_mut().commissioning_mode = zigbee_bdb::CommissioningMode(buf[0]);
        }
        if let Ok(4) = nv.read(NvItemId::BdbPrimaryChannelSet, &mut buf) {
            self.bdb.attributes_mut().primary_channel_set =
                ChannelMask(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
        }
        if let Ok(4) = nv.read(NvItemId::BdbSecondaryChannelSet, &mut buf) {
            self.bdb.attributes_mut().secondary_channel_set =
                ChannelMask(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]));
        }
        if let Ok(2) = nv.read(NvItemId::BdbCommissioningGroupId, &mut buf) {
            self.bdb.attributes_mut().commissioning_group_id = u16::from_le_bytes([buf[0], buf[1]]);
        }

        log::info!(
            "[NV] Restored network state (PAN=0x{:04X}, ch={}, addr=0x{:04X})",
            pan_id.0,
            channel,
            short_addr.0
        );
        Ok(true)
    }

    // ── MAC proxy ───────────────────────────────────────────

    fn parent_mode_active(&self) -> bool {
        // A device whose logical role is not a parent never serves children,
        // even if it is a routing FFD — this is the typed parent invariant.
        if !R::IS_PARENT {
            return false;
        }
        let nwk = self.bdb.zdo().aps().nwk();
        let capabilities = nwk.mac().capabilities();
        nwk.can_route()
            && match nwk.device_type() {
                zigbee_nwk::DeviceType::Coordinator => capabilities.coordinator,
                zigbee_nwk::DeviceType::Router => capabilities.router,
                zigbee_nwk::DeviceType::EndDevice => false,
            }
    }

    fn parent_beacon_response(&self) -> MlmeBeaconResponse {
        let nwk = self.bdb.zdo().aps().nwk();
        let nib = nwk.nib();
        let capacity = nwk.child_capacity();
        let mut nwk_info = u16::from(nib.stack_profile & 0x0F) | (2u16 << 4);
        if capacity.router {
            nwk_info |= 1 << 10;
        }
        nwk_info |= u16::from(nib.depth.min(15)) << 11;
        if capacity.end_device {
            nwk_info |= 1 << 15;
        }
        let mut bytes = [0u8; 15];
        bytes[0] = 0; // Zigbee protocol ID
        bytes[1..3].copy_from_slice(&nwk_info.to_le_bytes());
        bytes[3..11].copy_from_slice(&nib.extended_pan_id);
        bytes[11..14].fill(0xFF); // undefined TX offset in a non-beacon network
        bytes[14] = nib.update_id;

        let mut response =
            MlmeBeaconResponse::new(PibPayload::from_slice(&bytes).expect("fixed beacon payload"));
        response.pan_coordinator = nwk.device_type() == zigbee_nwk::DeviceType::Coordinator;
        response.association_permit =
            nib.permit_joining && (capacity.router || capacity.end_device);
        for child in nwk.indirect_queue().pending_children() {
            if !response.pending_short_addresses.contains(&child)
                && response.pending_short_addresses.push(child).is_err()
            {
                break;
            }
        }
        response
    }

    fn trust_center_mode(&self) -> TrustCenterMode {
        let address = self.bdb.zdo().aps().aib().aps_trust_center_address;
        if address == [0; 8] {
            TrustCenterMode::Unknown
        } else if address == [0xFF; 8] {
            TrustCenterMode::Distributed
        } else {
            TrustCenterMode::Centralized
        }
    }

    fn child_update_status(
        secured_rejoin: Option<bool>,
    ) -> zigbee_aps::apsme::ApsUpdateDeviceStatus {
        use zigbee_aps::apsme::ApsUpdateDeviceStatus;

        match secured_rejoin {
            None => ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
            Some(true) => ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            Some(false) => ApsUpdateDeviceStatus::StandardDeviceTrustCenterRejoin,
        }
    }

    async fn notify_trust_center_of_child(
        &mut self,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), zigbee_aps::ApsStatus> {
        match self.trust_center_mode() {
            TrustCenterMode::Distributed => {
                #[cfg(feature = "router")]
                {
                    if status
                        != zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin
                    {
                        return Ok(());
                    }
                    let (network_key, key_sequence) = self
                        .bdb
                        .zdo()
                        .aps()
                        .nwk()
                        .security()
                        .active_key()
                        .map(|entry| (entry.key, entry.seq_number))
                        .ok_or(zigbee_aps::ApsStatus::SecurityFail)?;
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .send_distributed_network_key(
                            device_short_address,
                            &device_address,
                            &network_key,
                            key_sequence,
                        )
                        .await
                }
                #[cfg(not(feature = "router"))]
                {
                    let _ = (device_address, device_short_address, status);
                    Err(zigbee_aps::ApsStatus::InvalidParameter)
                }
            }
            TrustCenterMode::Unknown => Err(zigbee_aps::ApsStatus::InvalidParameter),
            TrustCenterMode::Centralized => {
                if self.bdb.zdo().aps().is_trust_center() {
                    #[cfg(feature = "router")]
                    {
                        self.queue_local_update_device(device_address, device_short_address, status)
                    }
                    #[cfg(not(feature = "router"))]
                    {
                        Err(zigbee_aps::ApsStatus::InvalidParameter)
                    }
                } else {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .send_update_device(&device_address, device_short_address, status)
                        .await
                }
            }
        }
    }

    #[cfg(feature = "router")]
    fn queue_local_update_device(
        &mut self,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), zigbee_aps::ApsStatus> {
        if self.pending_security_indication.is_some() {
            return Err(zigbee_aps::ApsStatus::TableFull);
        }
        self.pending_security_indication =
            Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(
                zigbee_aps::apsme::ApsmeUpdateDeviceIndication {
                    source_address: self.bdb.zdo().aps().nwk().nib().ieee_address,
                    device_address,
                    device_short_address,
                    status,
                },
            ));
        Ok(())
    }

    fn prune_pending_child_updates(&mut self)
    where
        R: crate::role::ParentRole,
    {
        let now = self.bdb.zdo().nwk().mac().monotonic_micros();
        R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .retain(|pending| now.wrapping_sub(pending.expires_at_us) >= 0x8000_0000);
    }

    /// Drop runtime-owned state coupled to a child the NWK layer just evicted.
    ///
    /// The NWK layer already cleaned the neighbour entry, indirect queue,
    /// routing entry, replay counters and MAC Frame Pending for `child`; a
    /// deferred Trust Center Update-Device is the runtime's own coupled state,
    /// so it is dropped here to keep the two consistent. A child that later
    /// re-associates re-runs the notification from scratch.
    ///
    /// Only a parent evicts children, so this is compiled only in `router`
    /// builds; a sensor image never links End Device Timeout child eviction.
    #[cfg(feature = "router")]
    fn forget_evicted_child(&mut self, child: ShortAddress)
    where
        R: crate::role::ParentRole,
    {
        R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .retain(|pending| {
                pending.poll_address != child && pending.device_short_address != child
            });
    }

    #[cfg(feature = "router")]
    fn queue_pending_child_update(
        &mut self,
        poll_address: ShortAddress,
        device_address: IeeeAddress,
        device_short_address: ShortAddress,
        status: zigbee_aps::apsme::ApsUpdateDeviceStatus,
    ) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        self.prune_pending_child_updates();
        let expires_at_us = self
            .bdb
            .zdo()
            .nwk()
            .mac()
            .monotonic_micros()
            .wrapping_add(Self::PENDING_CHILD_UPDATE_TIMEOUT_US);
        let pending = PendingChildUpdate {
            poll_address,
            device_address,
            device_short_address,
            status,
            expires_at_us,
        };
        let updates = &mut R::parent_state_mut(&mut self.role_state).pending_child_updates;
        if let Some(existing) = updates.iter_mut().find(|existing| {
            existing.poll_address == poll_address || existing.device_address == device_address
        }) {
            *existing = pending;
            return Ok(());
        }
        updates
            .push(pending)
            .map_err(|_| MacError::TransactionOverflow)
    }

    async fn complete_pending_child_update(
        &mut self,
        poll_address: ShortAddress,
    ) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        self.prune_pending_child_updates();
        let Some(index) = R::parent_state(&self.role_state)
            .pending_child_updates
            .iter()
            .position(|pending| pending.poll_address == poll_address)
        else {
            return Ok(());
        };
        let pending = R::parent_state_mut(&mut self.role_state)
            .pending_child_updates
            .swap_remove(index);
        if self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&pending.device_address)
            != Some(pending.device_short_address)
        {
            log::warn!("[Runtime] Dropping Update-Device for superseded child membership");
            return Ok(());
        }
        self.notify_trust_center_of_child(
            pending.device_address,
            pending.device_short_address,
            pending.status,
        )
        .await
        .map_err(|_| MacError::SecurityError)
    }

    async fn handle_parent_command(&mut self, event: MacCommandEvent) -> Result<(), MacError>
    where
        R: crate::role::ParentRole,
    {
        match event {
            MacCommandEvent::BeaconRequest(_) => {
                let response = self.parent_beacon_response();
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_beacon_response(response)
                    .await
            }
            MacCommandEvent::AssociationRequest(indication) => {
                let (was_existing, association) = {
                    let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
                    let was_existing = nwk
                        .known_child_by_ieee(&indication.device_address)
                        .is_some();
                    let association = nwk.handle_child_association(
                        indication.device_address,
                        indication.capability_info.to_byte(),
                    );
                    (was_existing, association)
                };
                let (short_address, status) = match association {
                    Ok(address) => (address, AssociationStatus::Success),
                    Err(zigbee_nwk::NwkStatus::NeighborTableFull) => {
                        (ShortAddress(0xFFFF), AssociationStatus::PanAtCapacity)
                    }
                    Err(_) => (ShortAddress(0xFFFF), AssociationStatus::PanAccessDenied),
                };
                let response = MlmeAssociateResponse {
                    device_address: indication.device_address,
                    short_address,
                    status,
                };
                let result = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_associate_response(response)
                    .await;
                if result.is_err() && status == AssociationStatus::Success && !was_existing {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_neighbor(short_address);
                }
                result
            }
            MacCommandEvent::AssociationResponseDelivery(delivery) => {
                if delivery.status != AssociationStatus::Success {
                    return Ok(());
                }
                if let Err(error) = delivery.result {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_unauthenticated_child(
                            &delivery.device_address,
                            delivery.short_address,
                        );
                    return Err(error);
                }

                let status = Self::child_update_status(None);
                self.notify_trust_center_of_child(
                    delivery.device_address,
                    delivery.short_address,
                    status,
                )
                .await
                .map_err(|_| MacError::SecurityError)
            }
            MacCommandEvent::DataRequest(indication) => {
                let outcome = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .service_child_data_request(&indication)
                    .await?;
                if let zigbee_nwk::ChildPollOutcome::Delivered { child, kind, .. } = outcome {
                    match kind {
                        zigbee_nwk::IndirectFrameKind::ChildUpdate => {
                            self.complete_pending_child_update(child).await?;
                        }
                        zigbee_nwk::IndirectFrameKind::RejoinResponse => {
                            R::parent_state_mut(&mut self.role_state)
                                .delivered_child_reassignment = Some(child);
                            self.complete_pending_child_update(child).await?;
                        }
                        zigbee_nwk::IndirectFrameKind::Leave => {
                            let removed = self
                                .bdb
                                .zdo_mut()
                                .aps_mut()
                                .nwk_mut()
                                .remove_child_by_short(child);
                            if let Some(child_address) = removed {
                                R::parent_state_mut(&mut self.role_state).delivered_child_leave =
                                    Some(child_address);
                            }
                        }
                        zigbee_nwk::IndirectFrameKind::Data => {}
                        #[cfg(feature = "router")]
                        zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(sequence) => {
                            self.complete_child_network_key_forwarding(child, sequence);
                        }
                    }
                }
                Ok(())
            }
            MacCommandEvent::OrphanNotification(indication) => {
                // R22 §3.6.1.4.3.2 parent procedure. The NWK layer decides
                // whether the orphan is genuinely one of this device's
                // authenticated children; if it is not, the primitive is still
                // issued with `associated_member = false` so a backend can
                // observe the explicit "not my child" decision, and it
                // transmits nothing.
                let short_address = self
                    .bdb
                    .zdo()
                    .nwk()
                    .orphan_child_short(&indication.orphan_address);
                let response = MlmeOrphanResponse {
                    orphan_address: indication.orphan_address,
                    short_address: short_address.unwrap_or(ShortAddress(0xFFFF)),
                    associated_member: short_address.is_some(),
                };
                if let Some(short_address) = short_address {
                    log::info!(
                        "[Runtime] Orphan 0x{:04X} is our child — realigning",
                        short_address.0
                    );
                }
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mlme_orphan_response(response)
                    .await
            }
        }
    }

    /// Drain a bounded number of already-received MAC management events.
    ///
    /// The zero-timeout poll never starts a long radio window. Limiting each
    /// call to four events prevents beacon/association traffic from starving
    /// normal MCPS data.
    ///
    /// Private implementation. The public
    /// [`service_parent_commands`](Self::service_parent_commands) is bounded on
    /// [`ParentRole`](crate::role::ParentRole); this inert helper is likewise
    /// parent-only and is dispatched into a router monomorphization by the
    /// static role hooks, so a non-parent role never links it. It is also a
    /// structural no-op whenever [`parent_mode_active`](Self::parent_mode_active)
    /// is false.
    pub(crate) async fn service_parent_commands_inner(&mut self) -> ParentCommandStep
    where
        R: crate::role::ParentRole,
    {
        let mut outcome = ParentCommandStep::default();
        if !self.parent_mode_active() {
            return outcome;
        }
        #[cfg(feature = "router")]
        await_out_of_line!(self.service_network_key_forwarding());
        self.prune_pending_child_updates();
        for _ in 0..Self::MAX_PARENT_COMMANDS_PER_STEP {
            // `mac_command_event_timeout` is fully inlined by LLVM (no own
            // symbol), so this bounded loop's resume dispatch would re-emit the
            // whole MAC command-event body at every resume edge.
            let event = await_out_of_line!(
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .mac_mut()
                    .mac_command_event_timeout(0)
            );
            let event = match event {
                Ok(event) => event,
                Err(MacError::NoData | MacError::Unsupported) => break,
                Err(_) => {
                    outcome.failures = outcome.failures.saturating_add(1);
                    break;
                }
            };
            outcome.processed = outcome.processed.saturating_add(1);
            #[cfg(feature = "router")]
            self.prune_network_key_forwarding();
            // Outlined: this is awaited from inside a bounded loop, so the
            // coroutine's resume dispatch would otherwise re-emit the whole
            // parent-command body (association, child data request, beacon
            // request, deferred Update-Device completion) at every resume edge
            // of the loop. The macro pins the future in this frame — the loop
            // still holds exactly one copy of its state — while reaching its
            // poll code through a vtable, so the body is emitted once.
            if await_out_of_line!(self.handle_parent_command(event)).is_err() {
                outcome.failures = outcome.failures.saturating_add(1);
            }
        }
        outcome
    }

    /// Wait for an incoming MAC frame. Blocks until a frame arrives.
    ///
    /// Use with `select!` and a timer for non-blocking operation:
    /// ```rust,ignore
    /// select! {
    ///     frame = device.receive() => { device.process_incoming(&frame.unwrap()); }
    ///     _ = Timer::after(Duration::from_secs(1)) => { device.tick(1).await; }
    /// }
    /// ```
    pub async fn receive(&mut self) -> Result<McpsDataIndication, MacError> {
        // Parent RX slicing (interleaving MAC parent-command servicing with the
        // receive window) exists only in router builds. A non-routing device
        // waits on the MAC directly and never links the parent-command path.
        #[cfg(feature = "router")]
        if self.parent_mode_active() {
            return self.receive_timeout(Self::PARENT_RX_SLICE_US).await;
        }
        self.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .mcps_data_indication()
            .await
    }

    /// Wait for an incoming MAC frame for at most `timeout_us`.
    ///
    /// Parent-mode command servicing runs before and after the bounded RX
    /// window, matching [`Self::receive`] while allowing an application to
    /// shorten the slice when [`event_loop::TickResult::RunAgain`] requests an
    /// earlier runtime deadline. The parent servicing is dispatched statically
    /// through the role, so only a router monomorphization links (and runs) it.
    ///
    /// Persistent parents must [`refresh_security_state`](Self::refresh_security_state)
    /// immediately before this call and not enter RX if that checkpoint fails:
    /// either parent-service batch may transmit secured indirect data using a
    /// fresh reserved NWK counter. This method has no store and cannot reserve
    /// counters itself. Refreshing a reservation does not release a pending
    /// receive-side activation; its snapshot and replay commit remain required.
    pub async fn receive_timeout(
        &mut self,
        timeout_us: u32,
    ) -> Result<McpsDataIndication, MacError> {
        // Parent-command servicing is dispatched statically through the role:
        // only a `Router` monomorphization materializes the servicing future,
        // and it self-gates on `parent_mode_active`. A relay/end device is a
        // compile-time no-op here, so no parent future is instantiated.
        R::run_role_parent_servicing(self).await;
        let result = self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .mcps_data_indication_timeout(timeout_us)
            .await;
        R::run_role_parent_servicing(self).await;
        result
    }

    /// Poll the parent for pending data (Sleepy End Device).
    ///
    /// Sends a MAC Data Request to the coordinator/parent and returns
    /// any queued frame. Returns `None` if no data is pending.
    /// After calling this, feed the result into `process_incoming()`.
    ///
    /// A completed poll also refreshes the R22 End Device Timeout keepalive
    /// deadline — unless the parent advertised *only* End Device Timeout
    /// Request keepalive, in which case a poll does not reset its child timer
    /// and must not postpone the next request either.
    ///
    /// This is the joined device's poll ([`MacDriver::mlme_poll_joined`]):
    /// an empty answer is not repeated with the extended source address.
    /// Join and rejoin poll through BDB/NWK, which keep that fallback for
    /// frames a parent queues by EUI-64 (Rejoin Response, join
    /// Transport-Key); a parent that lost this child is recovered by the
    /// keepalive / End Device Timeout failure path and its secured rejoin.
    pub async fn poll(&mut self) -> Result<Option<McpsDataIndication>, MacError> {
        // Any application-driven parent poll also satisfies a pending forced
        // End Device Timeout poll. Clear that request before touching the MAC
        // so the following runtime tick cannot issue a duplicate poll.
        let _ = R::ed_take_forced_poll(self);
        let frame = match self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .mac_mut()
            .mlme_poll_joined()
            .await
        {
            Ok(frame) => frame,
            Err(error) => {
                // The MAC now distinguishes an ACKed-but-empty poll (`Ok(None)`)
                // from a poll that exhausted retries with no MAC ACK (this
                // `Err`, e.g. `NoAck`): the parent is silent. Feed the bounded
                // consecutive-failure counter — this is the single choke point
                // every poll passes through (forced keepalive, automatic sleepy,
                // and application-driven OTA fast polls via the public API), so
                // a silently-stalled parent drives the existing storm-guarded
                // secure-rejoin recovery regardless of what issued the poll. The
                // hook is inert on non-end-device roles.
                log::debug!("[Runtime] Poll to parent failed: {:?}", error);
                // Pace the retry with a bounded back-off. Without this a
                // failed poll left `last_poll_ms` untouched, so every tick
                // re-polled immediately and the retry rate (and battery drain)
                // depended on the caller's tick rate — notably while a secure
                // rejoin is pending, when the failure counter stops advancing.
                self.power.record_failed_poll(self.power_now_ms);
                R::ed_note_forced_poll_result(self, false);
                return Err(error);
            }
        };
        self.power.record_poll(self.power_now_ms);
        R::ed_note_poll(self);
        // An acknowledged poll (empty or not) proves the parent is reachable and
        // clears the consecutive-failure counter.
        R::ed_note_forced_poll_result(self, true);
        match frame {
            Some(frame) => {
                self.power.record_activity(self.power_now_ms);
                // Wrap the raw poll response in a McpsDataIndication.
                // The parent address comes from NIB; LQI is unknown from poll.
                let parent = self.bdb.zdo().nwk().nib().parent_address;
                let pan_id = self.bdb.zdo().nwk().nib().pan_id;
                let our_addr = self.bdb.zdo().nwk().nib().network_address;
                Ok(Some(McpsDataIndication {
                    src_address: zigbee_types::MacAddress::Short(pan_id, parent),
                    dst_address: zigbee_types::MacAddress::Short(pan_id, our_addr),
                    lqi: 0, // not available from poll
                    payload: frame,
                    security_use: false,
                }))
            }
            None => Ok(None),
        }
    }

    // ── Incoming frame processing ───────────────────────────

    /// Answer a child's Rejoin Request and notify the Trust Center.
    ///
    /// Only a parent accepts children, so this is bounded on
    /// [`ParentRole`](crate::role::ParentRole) and compiled only in `router`
    /// builds. It is reached through the static role dispatch of
    /// [`ParentNwkOutcome::ChildRejoinRequest`], so a sensor/relay build
    /// neither observes it nor links this rejoin / Update-Device path.
    #[cfg(feature = "router")]
    async fn handle_child_rejoin_request(
        &mut self,
        request_address: ShortAddress,
        device_address: IeeeAddress,
        capability_info: u8,
        secured: bool,
    ) where
        R: crate::role::ParentRole,
    {
        let capability = CapabilityInfo::from_byte(capability_info);
        let trust_center_mode = self.trust_center_mode();
        let was_existing = self
            .bdb
            .zdo()
            .nwk()
            .known_child_by_ieee(&device_address)
            .is_some();
        let admission = if trust_center_mode == TrustCenterMode::Unknown
            || (!secured && trust_center_mode == TrustCenterMode::Distributed)
        {
            Err(zigbee_nwk::NwkStatus::NotPermitted)
        } else {
            self.bdb.zdo_mut().aps_mut().nwk_mut().handle_child_rejoin(
                request_address,
                device_address,
                capability_info,
                secured,
            )
        };
        let (assigned_address, rejoin_status) = match admission {
            Ok(address) => (address, 0x00),
            Err(zigbee_nwk::NwkStatus::NeighborTableFull) => (ShortAddress(0xFFFF), 0x01),
            Err(_) => (ShortAddress(0xFFFF), 0x02),
        };

        let delivery = self
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .send_rejoin_response(
                request_address,
                device_address,
                assigned_address,
                rejoin_status,
                secured,
                capability.rx_on_when_idle,
            )
            .await;
        let delivery = match delivery {
            Ok(delivery) => delivery,
            Err(error) => {
                log::warn!(
                    "[Runtime] Rejoin Response to 0x{:04X} failed: {:?}",
                    request_address.0,
                    error
                );
                if rejoin_status == 0x00 && !was_existing {
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .remove_neighbor(assigned_address);
                }
                return;
            }
        };
        if rejoin_status != 0x00 || trust_center_mode != TrustCenterMode::Centralized {
            return;
        }

        let update_status = Self::child_update_status(Some(secured));
        match delivery {
            zigbee_nwk::RejoinResponseDelivery::Direct => {
                if let Err(error) = self
                    .notify_trust_center_of_child(device_address, assigned_address, update_status)
                    .await
                {
                    log::warn!("[Runtime] Rejoin Update-Device failed: {:?}", error);
                }
            }
            zigbee_nwk::RejoinResponseDelivery::Indirect => {
                if let Err(error) = self.queue_pending_child_update(
                    request_address,
                    device_address,
                    assigned_address,
                    update_status,
                ) {
                    log::warn!("[Runtime] Cannot defer Rejoin Update-Device: {:?}", error);
                    if !was_existing {
                        self.bdb
                            .zdo_mut()
                            .aps_mut()
                            .nwk_mut()
                            .remove_neighbor(assigned_address);
                    }
                }
            }
        }
    }

    /// Apply the runtime policy for a NWK command reported by the NWK layer.
    ///
    /// The NWK layer owns validation (security, addressing and parent
    /// authorization) and has already dropped its joined state. The runtime
    /// owns rejoin scheduling and the application-visible event.
    async fn handle_nwk_command_outcome(
        &mut self,
        command: zigbee_nwk::nlde::NwkCommandOutcome,
    ) -> Option<event_loop::StackEvent> {
        match command {
            zigbee_nwk::nlde::NwkCommandOutcome::ParentLeft { src } => {
                rt_trace!("[RT] parent_left src=0x{:04X}", src.0);
                log::warn!("[RX] Parent 0x{:04X} left the network", src.0);
                // The interview belongs to the network we just lost the parent
                // for; drop it now rather than waiting for the eventual
                // rejoin/leave lifecycle action, so a stale record can never be
                // read as "interview complete" during the rejoin window.
                self.remote_reporting.clear();
                self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                Some(event_loop::StackEvent::RejoinRequested)
            }
            zigbee_nwk::nlde::NwkCommandOutcome::LeaveRequested {
                src,
                rejoin,
                remove_children,
            } => {
                rt_trace!(
                    "[RT] leave src=0x{:04X} remove_children={} rejoin={}",
                    src.0,
                    remove_children,
                    rejoin
                );
                log::warn!(
                    "[RX] NWK Leave request from 0x{:04X} (remove_children={}, rejoin={})",
                    src.0,
                    remove_children,
                    rejoin
                );
                // Whether or not the coordinator asked us to rejoin, the
                // current network's interview is over; clear the remote
                // reporting record immediately on this accepted inbound leave
                // rather than deferring to a later `mark_left`/factory-reset.
                self.remote_reporting.clear();
                R::record_child_leave_cascade(self, rejoin, remove_children);
                if remove_children && R::IS_PARENT {
                    // The parent composition root owns the child journal. It
                    // will release this frame's replay floor after committing
                    // the cascade intent, service every child, then perform
                    // this device's own Leave/Rejoin.
                    return None;
                }
                if rejoin {
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    Some(event_loop::StackEvent::RejoinRequested)
                } else {
                    self.secure_rejoin_retry_at = None;
                    Some(event_loop::StackEvent::LeaveRequested)
                }
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
                src,
                ieee,
                capability_info,
                secured,
            } => {
                // Only a parent answers a child's Rejoin Request. Dispatched
                // statically through the role type so a relay (whose
                // `NwkLayer::can_route` is true) or an end device never answers
                // it and never materializes the rejoin / Update-Device future.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::ChildRejoinRequest {
                        src,
                        ieee,
                        capability_info,
                        secured,
                    },
                )
                .await;
                None
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::DeviceLeft { src, ieee } => {
                R::service_parent_nwk_outcome(self, ParentNwkOutcome::DeviceLeft { src, ieee })
                    .await;
                None
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::EndDeviceTimeoutRequest {
                src,
                ieee,
                requested_timeout,
            } => {
                // The NWK layer validated the request came from an
                // authenticated attached child; a parent applies the policy and
                // transmits the 0x0C response (indirectly for a sleepy child).
                // Dispatched statically through the role type so a relay/end
                // device never answers it and never links the End Device
                // Timeout *server*.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::EndDeviceTimeoutRequest {
                        src,
                        ieee,
                        requested_timeout,
                    },
                )
                .await;
                None
            }
            zigbee_nwk::nlde::NwkCommandOutcome::AddressConflict {
                previous,
                resolution,
            } => {
                self.resolve_local_address_conflict(previous, resolution)
                    .await
            }
            #[cfg(feature = "router")]
            zigbee_nwk::nlde::NwkCommandOutcome::ChildAddressConflict { child, ieee } => {
                // R22 §3.6.1.9.3: only the parent of the conflicting child may
                // reassign it, so this goes through the parent role hook and is
                // never linked into a relay or end-device build.
                R::service_parent_nwk_outcome(
                    self,
                    ParentNwkOutcome::ChildAddressConflict { child, ieee },
                )
                .await;
                None
            }
        }
    }

    /// Apply R22 §3.6.1.9.3 to a conflict on this device's own short address.
    ///
    /// A device that must rejoin re-enters the network through the existing
    /// secured-rejoin path, which is also what clears the interview record. A
    /// stochastically addressed router instead picks a new address, announces
    /// it with a `Device_annce` as R22 §3.6.1.9.2 requires before it sends
    /// anything else, and lets the next persistence pass adopt it. If picking a
    /// new address fails there is no safe address left to operate under, so the
    /// device falls back to rejoining.
    async fn resolve_local_address_conflict(
        &mut self,
        previous: ShortAddress,
        resolution: zigbee_nwk::conflict::AddressConflictResolution,
    ) -> Option<event_loop::StackEvent> {
        // A build without the routing capability can only rejoin, so the
        // resolution the NWK layer chose is unused there.
        let _ = resolution;
        log::warn!("[RX] Address conflict on our address 0x{:04X}", previous.0);
        #[cfg(feature = "router")]
        if resolution == zigbee_nwk::conflict::AddressConflictResolution::NewLocalAddress {
            let assigned = self
                .bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .assign_new_local_address()
                .await;
            match assigned {
                Ok(address) => {
                    self.bdb
                        .zdo_mut()
                        .nwk_mut()
                        .nib_mut()
                        .device_announce_pending = true;
                    if self.pending_nwk_lifecycle_replay().is_none() {
                        match self.send_device_annce().await {
                            Ok(()) => {
                                self.bdb
                                    .zdo_mut()
                                    .nwk_mut()
                                    .nib_mut()
                                    .device_announce_pending = false;
                            }
                            Err(error) => {
                                log::warn!(
                                    "[Runtime] Device_annce after address change failed: {:?}",
                                    error
                                );
                            }
                        }
                    }
                    log::warn!(
                        "[Runtime] Short address 0x{:04X} replaced by 0x{:04X}",
                        previous.0,
                        address.0,
                    );
                    return None;
                }
                Err(error) => {
                    log::error!("[Runtime] Address conflict resolution failed: {:?}", error);
                }
            }
        }
        // Rejoin branch: an end device, a device whose address came from its
        // parent, or a router that could not pick a replacement.
        self.remote_reporting.clear();
        self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
        Some(event_loop::StackEvent::RejoinRequested)
    }

    /// Perform a router's response to a parent-only NWK command outcome.
    ///
    /// Bounded on [`ParentRole`](crate::role::ParentRole) and reached only from
    /// [`Router`](crate::role::Router)'s
    /// [`service_parent_nwk_outcome`](crate::role::DeviceRole::service_parent_nwk_outcome)
    /// hook, so a relay/end device build neither observes nor links the child
    /// rejoin / Update-Device / End Device Timeout server subgraph.
    #[cfg(feature = "router")]
    pub(crate) async fn dispatch_parent_nwk_outcome(&mut self, outcome: ParentNwkOutcome)
    where
        R: crate::role::ParentRole,
    {
        match outcome {
            ParentNwkOutcome::ChildRejoinRequest {
                src,
                ieee,
                capability_info,
                secured,
            } => {
                self.handle_child_rejoin_request(src, ieee, capability_info, secured)
                    .await;
            }
            ParentNwkOutcome::EndDeviceTimeoutRequest {
                src,
                ieee,
                requested_timeout,
            } => {
                if let Err(error) = self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .respond_to_end_device_timeout_request(src, ieee, requested_timeout)
                    .await
                {
                    log::warn!(
                        "[Runtime] ED Timeout Response to 0x{:04X} failed: {:?}",
                        src.0,
                        error
                    );
                }
            }
            ParentNwkOutcome::DeviceLeft { src, ieee } => {
                log::info!(
                    "[Runtime] Child 0x{:04X} ({:02X?}) left the network",
                    src.0,
                    ieee
                );
                let state = R::parent_state_mut(&mut self.role_state);
                if state.pending_child_departure.is_none() {
                    state.pending_child_departure = Some(PendingChildDeparture {
                        short_address: src,
                        child_address: ieee,
                    });
                }
            }
            ParentNwkOutcome::ChildAddressConflict { child, ieee } => {
                self.reassign_conflicting_child(child, ieee).await;
            }
        }
    }

    /// R22 §3.6.1.9.3 parent behavior for a child whose address is in conflict.
    ///
    /// The parent selects a new address but does not transmit yet. The product
    /// composition root first commits the intent to the child journal, then
    /// persists the incoming replay floor, and only then services the
    /// unsolicited Rejoin Response.
    #[cfg(feature = "router")]
    async fn reassign_conflicting_child(&mut self, child: ShortAddress, ieee: IeeeAddress)
    where
        R: crate::role::ParentRole,
    {
        if R::parent_state(&self.role_state)
            .pending_child_reassignment
            .is_some()
        {
            log::warn!("[Runtime] Child-address reassignment already pending");
            return;
        }
        let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
        let Some(entry) = nwk.neighbor_table().find_by_short(child) else {
            return;
        };
        if entry.ieee_address != ieee {
            return;
        }
        let mut assigned = child;
        for _ in 0..32 {
            let candidate = nwk.assign_child_address(&ieee);
            if candidate != child && nwk.neighbor_table().find_by_short(candidate).is_none() {
                assigned = candidate;
                break;
            }
        }
        if assigned == child {
            log::warn!(
                "[Runtime] No alternative address for child 0x{:04X}",
                child.0
            );
            return;
        }
        log::warn!(
            "[Runtime] Reassigning conflicting child 0x{:04X} -> 0x{:04X}",
            child.0,
            assigned.0,
        );
        R::parent_state_mut(&mut self.role_state).pending_child_reassignment =
            Some(PendingChildReassignment {
                old_short_address: child,
                new_short_address: assigned,
                child_address: ieee,
            });
    }

    async fn send_pending_aps_ack_if_ready(&mut self) {
        if !self.defer_aps_ack {
            let _ = self.bdb.zdo_mut().aps_mut().send_pending_aps_ack().await;
        }
    }

    /// Process an incoming MAC frame through the full stack.
    ///
    /// MAC → NWK → APS → ZDO (endpoint 0) or ZCL (app endpoints).
    /// Async because ZDO handling sends responses directly through the stack.
    ///
    /// Pass registered cluster instances so the runtime can automatically:
    /// - Handle Read/Write/Discover Attributes using cluster attribute stores
    /// - Dispatch cluster-specific commands to `Cluster::handle_command()`
    /// - Sync Groups cluster actions to the APS group table
    #[inline(never)]
    pub async fn process_incoming(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
    ) -> Option<event_loop::StackEvent> {
        let mut volatile_commit = |_| true;
        let event = self
            .process_incoming_with_replay_commit(indication, clusters, &mut volatile_commit, true)
            .await;
        #[cfg(feature = "router")]
        self.service_fragmented_send().await;
        event
    }

    /// Send the next window of an in-flight fragmented transaction as soon as
    /// a received APS ACK released it (R22 §2.2.8.4.5), instead of waiting for
    /// the next maintenance tick, and collect its final confirm.
    #[cfg(feature = "router")]
    #[inline(never)]
    async fn service_fragmented_send(&mut self) {
        let aps = self.bdb.zdo_mut().aps_mut();
        if aps.fragmented_tx_active() {
            aps.service_fragment_tx().await;
        }
        self.collect_fragmented_send_confirm();
    }

    /// Move a finished fragmented transaction's APSDE-DATA.confirm out of
    /// APS, logging its outcome.
    #[cfg(feature = "router")]
    pub(crate) fn collect_fragmented_send_confirm(&mut self) {
        let Some(confirm) = self.bdb.zdo_mut().aps_mut().take_fragmented_tx_confirm() else {
            return;
        };
        if confirm.status == zigbee_aps::ApsStatus::Success {
            log::info!(
                "[Runtime] Fragmented send counter={} delivered",
                confirm.aps_counter
            );
        } else {
            log::warn!(
                "[Runtime] Fragmented send counter={} failed: {:?}",
                confirm.aps_counter,
                confirm.status
            );
        }
        self.fragmented_send_confirm = Some(confirm);
    }

    /// Final delivery result of the last fragmented
    /// [`send_zcl_frame`](Self::send_zcl_frame): `SUCCESS` once every block
    /// was acknowledged, `NO_ACK` after the retries ran out. `None` while the
    /// transaction is in flight or after the result was taken.
    #[cfg(feature = "router")]
    pub fn take_fragmented_send_confirm(&mut self) -> Option<zigbee_aps::apsde::ApsdeDataConfirm> {
        self.fragmented_send_confirm.take()
    }

    async fn process_incoming_with_replay_commit<F>(
        &mut self,
        indication: &McpsDataIndication,
        clusters: &mut [ClusterRef<'_>],
        replay_commit: &mut F,
        release_local_conflict_announcement: bool,
    ) -> Option<event_loop::StackEvent>
    where
        F: FnMut(security_store::PersistentReplayCounter) -> bool,
    {
        if self.binding_persistence_pending() {
            log::error!("[Runtime] Dropping frame while a binding transaction is pending");
            return None;
        }
        let mac_payload = indication.payload.as_slice();

        // Green Power data frames (NWK protocol version 3) bypass the Zigbee
        // NWK layer, which only speaks protocol version 2.
        #[cfg(all(feature = "green-power", not(feature = "green-power-bidirectional")))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            self.gp_receive_gpdf(indication);
            // Combo: the sink's translation of a GPDF heard directly.
            #[cfg(feature = "green-power-sink")]
            return self.gp_sink_deliver(clusters);
            #[cfg(not(feature = "green-power-sink"))]
            return None;
        }
        // A bidirectional GPD listens gpTxOffset after this GPDF; the
        // TempMaster reply goes out from here, before any other work of the
        // event loop (persistence, reporting) can delay it.
        #[cfg(all(
            feature = "green-power-bidirectional",
            not(feature = "green-power-sink")
        ))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            if let Some(downlink) = self.gp_receive_gpdf_bidirectional(indication) {
                self.gp_send_downlink(downlink).await;
            }
            return None;
        }
        // Combo TempMaster: the reply goes out before the proxy and the sink
        // process the GPDF (the sink's commissioning work and its logging
        // cost more than the 20 ms gpTxOffset on hardware).
        #[cfg(all(feature = "green-power-bidirectional", feature = "green-power-sink"))]
        if zigbee_gp::frame::is_gpdf(mac_payload) {
            if let Some(downlink) = self.gp_downlink_first(indication) {
                self.gp_send_downlink(downlink).await;
            }
            self.gp_receive_gpdf(indication);
            // Combo: the sink's translation of a GPDF heard directly.
            return self.gp_sink_deliver(clusters);
        }

        // NWK layer: header parsing, broadcast eligibility, BTR/relay for
        // routing devices, replay checks, decryption and NWK command
        // dispatch all live in the shared NWK implementation. The runtime
        // only routes the outcome onwards — it must not duplicate the
        // security-counter check/commit sequence.
        // The MAC source address is the neighbour that actually transmitted
        // this frame. NWK routing state is hop by hop — a propagated Route
        // Request still carries the *originator* in its NWK header — so the
        // previous hop has to travel with the frame into the NWK layer or the
        // next hops installed from it would name a device several hops away.
        let previous_hop = match indication.src_address {
            zigbee_types::MacAddress::Short(_, addr) if addr.0 < 0xFFF8 => Some(addr),
            // Extended or broadcast MAC source: unknown short address, so the
            // NWK layer falls back to the NWK source address.
            _ => None,
        };

        let negotiates_timeout = self.negotiates_end_device_timeout();
        let timeout_before = negotiates_timeout.then(|| self.end_device_timeout_snapshot());

        let (nwk_indication, command_outcome) = {
            let nwk = self.bdb.zdo_mut().aps_mut().nwk_mut();
            // Incoming NWK replay floors are RAM-only: the NWK replay table
            // records them and nothing is written to the security store.
            let mut commit = |_| true;
            let nwk_indication =
                await_out_of_line!(nwk.process_incoming_nwk_frame_from_with_replay_commit(
                    mac_payload,
                    indication.lqi,
                    previous_hop,
                    &mut commit,
                ));
            // Collected in the same borrow as the call that produced it: the
            // NWK layer clears this slot per frame, so nothing stale can leak
            // into a later frame.
            (nwk_indication, nwk.take_command_outcome())
        };

        // An End Device Timeout Response (0x0C) changes NIB state only and
        // deliberately reports no lifecycle outcome, so the client lifecycle
        // is driven from the before/after difference. This also covers the
        // negotiation reset a Leave performs. Dispatched statically so only an
        // `EndDevice` runs (and links) the client-side apply.
        if let Some(before) = timeout_before {
            R::ed_apply_timeout_change(self, before).await;
        }

        // NWK commands never carry an NLDE-DATA payload; a lifecycle outcome
        // is the whole result of the frame.
        if let Some(command) = command_outcome {
            let event = self.handle_nwk_command_outcome(command).await;
            // The storeless path commits the NWK replay floor immediately in
            // `process_incoming_nwk_frame_from_with_replay_commit`, so it may
            // release a pending local address-conflict announcement before the
            // rejoin event escapes. The store-backed caller defers the same
            // release until it has committed its snapshot and replay floor.
            if release_local_conflict_announcement
                && matches!(event, Some(event_loop::StackEvent::RejoinRequested))
            {
                self.bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .complete_pending_end_device_conflict_announcement()
                    .await;
            }
            return event;
        }

        let (dst, src, nwk_security, incoming_nwk_security, len) = {
            let scratch_nwk = unsafe { &mut *self.scratch.nwk.get() };
            match unpack_nwk_indication(scratch_nwk, nwk_indication) {
                Some(v) => v,
                None => {
                    rt_trace!("[RT] nwk_rx=dropped len={}", mac_payload.len());
                    return None;
                }
            }
        };

        let buf = unsafe { &*self.scratch.nwk.get() };
        let defer_device_announce_replay = is_device_announce_aps_frame(&buf[..len]);
        let defer_binding = self.defer_aps_ack
            && self.binding_persistence.enabled
            && binding_persistence::is_binding_request(&buf[..len]);

        rt_trace!(
            "[RT] nwk src=0x{:04X} dst=0x{:04X} sec={} len={}",
            src.0,
            dst.0,
            nwk_security as u8,
            len
        );
        log::info!(
            "[RX] NWK data src=0x{:04X} dst=0x{:04X} sec={} len={}",
            src.0,
            dst.0,
            nwk_security,
            len
        );

        if matches!(
            self.pending_nwk_lifecycle_replay(),
            Some((_, zigbee_nwk::nlde::NwkLifecyclePersistence::LocalData))
        ) && !defer_device_announce_replay
            && !defer_binding
        {
            self.complete_pending_nwk_lifecycle_replay().await;
        }

        // APS decryption buffer (for APS-secured frames like Transport Key)
        let aps_decrypt_buf = unsafe { &mut *self.scratch.aps.get() };

        // APS layer: parse APS header
        let received = {
            let aps = self.bdb.zdo_mut().aps_mut();
            let mut commit =
                |counter| replay_commit(security_store::PersistentReplayCounter::Aps(counter));
            let indication = aps.process_incoming_aps_frame_with_data_persistence(
                &buf[..len],
                src,
                dst,
                indication.lqi,
                incoming_nwk_security,
                aps_decrypt_buf,
                defer_binding,
                &mut commit,
            );
            #[cfg(feature = "router")]
            let tunnel = aps.take_pending_tunnel();
            #[cfg(feature = "router")]
            let security_indication = aps.take_pending_security_indication();
            let local_remove_device = aps.take_local_remove_device();
            #[cfg(feature = "router")]
            {
                (indication, tunnel, security_indication, local_remove_device)
            }
            #[cfg(not(feature = "router"))]
            {
                (indication, local_remove_device)
            }
        };
        #[cfg(feature = "router")]
        let (aps_indication, pending_tunnel, pending_security_indication, local_remove_device) =
            received;
        #[cfg(not(feature = "router"))]
        let (aps_indication, local_remove_device) = received;
        #[cfg(feature = "router")]
        if let Some(tunnel) = pending_tunnel {
            // A Tunnel command is an APS *command* frame like any other, so if
            // it asked for an acknowledgement the APS layer queued one. Flush
            // it before forwarding: the acknowledgement precedes the resulting
            // application action (R22 §2.2.5.1), and this path returns early,
            // so leaving the single pending-ACK slot occupied would either
            // acknowledge the Tunnel with the APS counter of an unrelated later
            // frame or drop the acknowledgement entirely — either way the Trust
            // Center keeps retransmitting the tunnelled key. `send_pending_aps_ack`
            // takes the slot, so this can never send it twice.
            self.send_pending_aps_ack_if_ready().await;
            if let Err(error) = self.bdb.zdo_mut().aps_mut().forward_tunnel(&tunnel).await {
                log::warn!("[Runtime] APS Tunnel forwarding failed: {:?}", error);
            }
            return None;
        }
        #[cfg(feature = "router")]
        if let Some(indication) = pending_security_indication {
            self.send_pending_aps_ack_if_ready().await;
            return Some(event_loop::StackEvent::ApsSecurityIndication(indication));
        }
        if local_remove_device {
            if self.defer_aps_ack {
                self.trust_center_removal_pending = true;
            } else {
                self.send_pending_aps_ack_if_ready().await;
                if self
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .nlme_leave(false)
                    .await
                    .is_err()
                {
                    let _ = self.bdb.zdo_mut().nlme_reset(false);
                }
                self.mark_left();
            }
            return Some(event_loop::StackEvent::LeaveRequested);
        }
        let aps_indication = match aps_indication {
            Some(v) => v,
            None => {
                rt_trace!("[RT] aps_process=none");
                // An APS *command* frame never produces a data indication, and
                // neither does a duplicate that was dropped after its
                // acknowledgement was regenerated (R22 §2.2.4.1.3). Either way
                // the acknowledgement that was queued has to be flushed here or
                // it would be left for an unrelated later frame.
                self.send_pending_aps_ack_if_ready().await;
                return None;
            }
        };

        // Route by destination endpoint. Reading the metadata and emitting the
        // RX trace/log line is a synchronous, `MacDriver`-independent step, so
        // it runs in the shared `#[inline(never)]` `aps_route_metadata` helper
        // kept out of the per-backend receive future.
        let (dst_ep, cluster_id, src_addr) = aps_route_metadata(&aps_indication);
        // Network activity for a sleepy application's poll policy: an
        // accepted unicast APS data frame. APS acknowledgements, commands and
        // duplicates never reach this point; group and broadcast frames are
        // not a peer talking to this device.
        if dst.0 < 0xFFF8 {
            self.power.record_inbound_unicast();
        }

        // Send APS ACK now if the incoming frame requested one. This must happen for *every* endpoint (ZDO and application clusters alike),
        // not just for ZDO — otherwise the coordinator/TC retransmits ZCL Read Attributes (e.g. Basic Manufacturer/Model) until the ZHA
        // interview times out, leaving the device as `unk_manufacturer / unk_model` with empty endpoints. Spec: APS sub-layer ACKs precede any application-level response (ZB R22 §2.2.5.1).
        self.send_pending_aps_ack_if_ready().await;
        #[cfg(feature = "host-passthrough")]
        if self.host_passthrough_capture(&aps_indication, indication, src, nwk_security) {
            return None;
        }

        if dst_ep == 0x00 {
            if defer_binding {
                match self.bdb.zdo_mut().prepare_binding_response(&aps_indication) {
                    Ok(response) => self.binding_persistence.response = response,
                    Err(error) => log::warn!("[Runtime] Invalid binding request: {:?}", error),
                }
                return None;
            }
            let announced = authenticated_device_announcement(&aps_indication, src, nwk_security);
            // Proxies act on every authenticated Device_annce, including the
            // all-ones-IEEE announcements other proxies send for aliases.
            #[cfg(feature = "green-power")]
            if cluster_id == zigbee_zdo::DEVICE_ANNCE && nwk_security {
                self.gp_device_annce(aps_indication.payload);
            }
            if cluster_id == zigbee_zdo::DEVICE_ANNCE && announced.is_none() {
                return None;
            }
            // ZDO endpoint — dispatch to ZDP handler which sends responses
            // directly through the APS layer.
            rt_trace!(
                "[RT] zdo_req cluster=0x{:04X} from=0x{:04X} len={}",
                cluster_id,
                src_addr,
                aps_indication.payload.len()
            );
            log::info!(
                "[Runtime] ZDO request: cluster=0x{:04X} from 0x{:04X} len={}",
                cluster_id,
                src_addr,
                aps_indication.payload.len(),
            );
            if cluster_id == zigbee_zdo::MGMT_LEAVE_REQ
                && self.bdb.zdo().nwk().nib().security_enabled
                && !nwk_security
            {
                log::warn!("[Runtime] Ignoring unsecured Mgmt_Leave_req");
                return None;
            }
            // Classify Mgmt_Leave acceptance before attempting its response.
            // Response delivery is independent: a valid authorized local
            // leave remains accepted even when Mgmt_Leave_rsp cannot be sent.
            let accepted_mgmt_leave = if cluster_id == zigbee_zdo::MGMT_LEAVE_REQ {
                aps_indication.payload.get(1..).and_then(|payload| {
                    self.bdb
                        .zdo()
                        .classify_mgmt_leave_request(ShortAddress(src_addr), payload)
                        .ok()
                        .flatten()
                })
            } else {
                None
            };
            let defer_mgmt_leave_response = self.defer_aps_ack && accepted_mgmt_leave.is_some();
            if self.defer_aps_ack
                && let Some(request) = accepted_mgmt_leave
            {
                self.deferred_mgmt_leave = Some(DeferredMgmtLeave {
                    source: ShortAddress(src_addr),
                    transaction_sequence: aps_indication.payload[0],
                    request,
                });
            }
            if cluster_id == zigbee_zdo::MGMT_PERMIT_JOINING_REQ
                && self.bdb.zdo().nwk().nib().security_enabled
                && !nwk_security
            {
                log::warn!("[Runtime] Ignoring unsecured Mgmt_Permit_Joining_req");
                return None;
            }
            #[cfg(feature = "router")]
            {
                let (allow_remote_policy_change, use_whitelist) = {
                    let attributes = self.bdb.attributes();
                    (
                        attributes.trust_center_allow_remote_policy_change,
                        attributes.trust_center_use_whitelist,
                    )
                };
                self.bdb.zdo_mut().set_trust_center_permit_joining_policy(
                    allow_remote_policy_change,
                    use_whitelist,
                );
            }
            if !defer_mgmt_leave_response {
                match await_out_of_line!(self.bdb.zdo_mut().handle_indication(&aps_indication)) {
                    Ok(()) => {
                        rt_trace!("[RT] zdo_ok cluster=0x{:04X}", cluster_id);
                        log::info!("[Runtime] ZDO OK cluster=0x{:04X}", cluster_id);
                    }
                    Err(e) => {
                        rt_trace!("[RT] zdo_fail cluster=0x{:04X} err={:?}", cluster_id, e);
                        log::warn!("[Runtime] ZDO FAIL cluster=0x{:04X}: {:?}", cluster_id, e,);
                    }
                }
            }
            #[cfg(feature = "router")]
            {
                if let Some(allow_joins) = self.bdb.zdo_mut().take_trust_center_allow_joins_update()
                {
                    self.bdb.attributes_mut().trust_center_allow_joins = allow_joins;
                }
            }

            // Execute every accepted local Mgmt_Leave after its response
            // attempt, whether that attempt succeeded or failed.
            if let Some(request) = accepted_mgmt_leave {
                if defer_mgmt_leave_response {
                    return Some(if request.rejoin {
                        event_loop::StackEvent::RejoinRequested
                    } else {
                        event_loop::StackEvent::Left
                    });
                }
                if request.remove_children {
                    log::info!(
                        "[Runtime] Mgmt_Leave remove-children requested; local leave clears child state"
                    );
                }
                // The accepted request ends this network's interview
                // immediately. Clear before awaiting the leave notification so
                // neither a slow/failed transmission nor the later lifecycle
                // action can leave stale completion visible.
                self.remote_reporting.clear();
                log::info!("[Runtime] Executing NLME-LEAVE after Mgmt_Leave response attempt");
                let leave_result = await_out_of_line!(
                    self.bdb
                        .zdo_mut()
                        .aps_mut()
                        .nwk_mut()
                        .nlme_leave(request.rejoin)
                );
                if request.rejoin {
                    self.bdb.zdo_mut().nwk_mut().set_joined(false);
                    self.reset_identify_clusters();
                    self.secure_rejoin_retry_at = Some(SecureRejoinRetry::Due);
                    return Some(event_loop::StackEvent::RejoinRequested);
                }
                if leave_result.is_err() {
                    log::warn!(
                        "[Runtime] Mgmt_Leave notification failed; clearing local NWK state"
                    );
                    let _ = self.bdb.zdo_mut().nlme_reset(false);
                }
                self.mark_left();
                return Some(event_loop::StackEvent::Left);
            }

            // A `Device_annce` can reveal an address conflict (R22 §3.6.1.9.2),
            // which the NWK layer parks as a lifecycle outcome exactly as a NWK
            // command does. Collect it here, after ZDO processing, so it is
            // resolved now rather than left in the slot for a later frame.
            if let Some(command) = self.bdb.zdo_mut().nwk_mut().take_command_outcome() {
                #[cfg(feature = "router")]
                let persistence = match command {
                    zigbee_nwk::nlde::NwkCommandOutcome::ChildAddressConflict { .. }
                    | zigbee_nwk::nlde::NwkCommandOutcome::DeviceLeft { .. } => {
                        zigbee_nwk::nlde::NwkLifecyclePersistence::ChildState
                    }
                    _ => zigbee_nwk::nlde::NwkLifecyclePersistence::SecurityState,
                };
                #[cfg(not(feature = "router"))]
                let persistence = zigbee_nwk::nlde::NwkLifecyclePersistence::SecurityState;
                self.bdb
                    .zdo_mut()
                    .nwk_mut()
                    .classify_pending_lifecycle_replay(persistence);
                return self.handle_nwk_command_outcome(command).await;
            }

            if defer_device_announce_replay {
                self.complete_pending_nwk_lifecycle_replay().await;
            }

            // The store-backed wrapper checkpoints security and propagates
            // replay-write failures before exposing this event to TC policy.
            // Admission and router-list journal updates remain outside ZDO.
            return announced.map(|(address, short_address, capabilities)| {
                event_loop::StackEvent::DeviceAnnounced {
                    address,
                    short_address,
                    capabilities,
                }
            });
        }

        // Application endpoint — local ZCL work runs in a synchronous,
        // `MacDriver`-independent dispatcher so the full ZCL command/attribute
        // engine is not monomorphised into every backend's async receive
        // future. It parses the ZCL frame, runs foundation and cluster-specific
        // handling against runtime-local state, and enqueues responses into the
        // shared pending-response queue (drained by `flush_pending_responses`).
        // The only `M`-generic side effects — APS group-table updates and the
        // Finding & Binding Identify collection — are returned as actions and
        // applied here, after the borrow of runtime-local state is released.
        #[cfg(feature = "green-power-sink")]
        self.green_power.set_rx_unicast(
            dst.0 < 0xFFF8 && aps_indication.dst_addr_mode != zigbee_aps::ApsAddressMode::Group,
        );
        #[cfg(feature = "green-power")]
        if self.gp_handle_aps(&aps_indication, src_addr, nwk_security) {
            // Combo: translated GPD commands from a GP Notification.
            #[cfg(feature = "green-power-sink")]
            return self.gp_sink_deliver(clusters);
            #[cfg(not(feature = "green-power-sink"))]
            return None;
        }
        self.dispatch_application_zcl(clusters, &aps_indication, dst_ep, cluster_id, src_addr, dst)
    }

    /// The IEEE address of `src` from the NWK neighbor table/address map,
    /// or the Trust Center address for the coordinator (`0x0000`) of a
    /// centralized-security network.
    fn source_ieee(&self, src: ShortAddress) -> Option<u64> {
        let ieee = self.bdb.zdo().nwk().find_ieee_by_short(src).or_else(|| {
            let tc = self.bdb.zdo().aps().aib().aps_trust_center_address;
            (src.0 == 0x0000 && tc != [0; 8] && tc != [0xFF; 8]).then_some(tc)
        })?;
        Some(u64::from_le_bytes(ieee))
    }

    /// Deliver one application APS indication to the local ZCL dispatcher.
    ///
    /// Synchronous and `#[inline(never)]` so the fan-out loop and its locals
    /// never become part of the async receive future's layout.
    ///
    /// Delivery follows R22 §2.2.4.1.1: a group-addressed frame goes to every
    /// local endpoint that is a member of the group in the APS group table;
    /// the broadcast endpoint 0xFF goes to every application endpoint; other
    /// frames go to the addressed endpoint. Group and NWK-broadcast frames are
    /// dispatched as non-unicast, so they never elicit a Default Response or a
    /// Groups cluster response. When several endpoints produce an event, the
    /// first is returned (the receive API carries a single event); every
    /// endpoint's cluster state and group-table side effects are applied.
    #[inline(never)]
    fn dispatch_application_zcl(
        &mut self,
        clusters: &mut [ClusterRef<'_>],
        aps_indication: &zigbee_aps::apsde::ApsdeDataIndication<'_>,
        dst_ep: u8,
        cluster_id: u16,
        src_addr: u16,
        nwk_dst: ShortAddress,
    ) -> Option<event_loop::StackEvent> {
        let group = match (aps_indication.dst_addr_mode, aps_indication.dst_address) {
            (zigbee_aps::ApsAddressMode::Group, ApsAddress::Group(group)) => Some(group),
            _ => None,
        };
        let unicast = group.is_none() && nwk_dst.0 < 0xFFF8;
        let aps = self.bdb.zdo().aps();
        let targets = zcl_dispatch::delivery_endpoints(
            &self.endpoints,
            dst_ep,
            group.map(|group| aps.group_member_endpoints(group)),
        );
        if targets.is_empty() {
            rt_trace!("[RT] zcl_rx no member endpoint for dst_ep={}", dst_ep);
        }
        // Only IAS Zone needs the sender's identity (Zone Enroll Response).
        let src_ieee = if cluster_id == zigbee_zcl::ClusterId::IAS_ZONE.0 {
            self.source_ieee(ShortAddress(src_addr))
        } else {
            None
        };
        let mut event = None;
        for target in targets {
            let zcl_scratch = unsafe { &mut *self.scratch.zcl.get() };
            let ctx = zcl_dispatch::LocalZclCtx::new(
                &self.endpoints,
                &mut self.basic_cluster,
                &mut self.identify_clusters,
                &mut self.reporting,
                &mut self.remote_reporting,
                &mut self.pending_responses,
                clusters,
                zcl_scratch,
            )
            .with_unicast(unicast)
            .with_source_ieee(src_ieee);
            #[cfg(any(feature = "groups", test))]
            let ctx = ctx.with_group_table(self.bdb.zdo().aps().group_table());
            let outcome = ctx.dispatch(
                target,
                aps_indication.src_endpoint,
                cluster_id,
                src_addr,
                aps_indication.payload,
            );

            #[cfg(any(feature = "groups", test))]
            if let Some(action) = outcome.group_action {
                let aps = self.bdb.zdo_mut().aps_mut();
                match action {
                    zcl_dispatch::GroupTableAction::Add { group, endpoint } => {
                        let _ = aps.apsme_add_group(&zigbee_aps::apsme::ApsmeAddGroupRequest {
                            group_address: group,
                            endpoint,
                        });
                    }
                    zcl_dispatch::GroupTableAction::Remove { group, endpoint } => {
                        let _ =
                            aps.apsme_remove_group(&zigbee_aps::apsme::ApsmeRemoveGroupRequest {
                                group_address: group,
                                endpoint,
                            });
                    }
                    zcl_dispatch::GroupTableAction::RemoveAll { endpoint } => {
                        let _ = aps.apsme_remove_all_groups(
                            &zigbee_aps::apsme::ApsmeRemoveAllGroupsRequest { endpoint },
                        );
                    }
                }
            }

            #[cfg(feature = "finding-binding")]
            if let Some((addr, ep)) = outcome.fb_identify_target {
                let _ = self.bdb.fb_identify_responses.push((addr, ep));
            }

            if event.is_none() {
                event = outcome.event;
            }
        }
        event
    }

    /// Send a raw ZCL frame via APS→NWK→MAC.
    ///
    /// A frame larger than one APS payload is sent with APS fragmentation on
    /// router builds: `Ok` then means the first window was handed to NWK, and
    /// the delivery result is reported by
    /// [`take_fragmented_send_confirm`](Self::take_fragmented_send_confirm).
    /// Other builds refuse it with `SendError::Aps(AsduTooLong)`.
    pub async fn send_zcl_frame(
        &mut self,
        dst_addr: ShortAddress,
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        zcl_data: &[u8],
    ) -> Result<(), event_loop::SendError> {
        if !self.is_joined() {
            return Err(event_loop::SendError::NotJoined);
        }

        // R22 §2.2.8.4.5: a frame larger than one APS payload is sent
        // fragmented, which requires APS acknowledgement. Only router builds
        // carry APS fragmentation; elsewhere APS refuses it with
        // ASDU_TOO_LONG.
        let fragmented =
            cfg!(feature = "router") && zcl_data.len() > zigbee_aps::apsde::APS_MAX_PAYLOAD;
        let req = zigbee_aps::apsde::ApsdeDataRequest {
            dst_addr_mode: zigbee_aps::ApsAddressMode::Short,
            dst_address: ApsAddress::Short(dst_addr),
            dst_endpoint,
            profile_id: 0x0104, // Home Automation
            cluster_id,
            src_endpoint,
            payload: zcl_data,
            tx_options: zigbee_aps::ApsTxOptions {
                use_nwk_key: true,
                ack_request: fragmented,
                fragmentation_permitted: fragmented,
                ..zigbee_aps::ApsTxOptions::default()
            },
            radius: 0,
            alias_src_addr: None,
            alias_seq: None,
        };

        match self.bdb.zdo_mut().aps_mut().apsde_data_request(&req).await {
            Ok(_) => Ok(()),
            Err(e) => {
                log::warn!("[Runtime] ZCL frame send failed: {:?}", e);
                Err(event_loop::SendError::Aps(e))
            }
        }
    }

    // ── Reporting ───────────────────────────────────────────

    /// Access the reporting engine (e.g., to configure reports).
    pub fn reporting(&self) -> &ReportingEngine {
        &self.reporting
    }

    /// Mutable access to the reporting engine.
    pub fn reporting_mut(&mut self) -> &mut ReportingEngine {
        &mut self.reporting
    }

    /// Access the underlying MAC driver (e.g., for platform-specific power management).
    pub fn mac_mut(&mut self) -> &mut M {
        self.bdb.zdo_mut().nwk_mut().mac_mut()
    }

    /// Shared access to the APS layer for role-specific management services.
    pub fn aps(&self) -> &zigbee_aps::ApsLayer<M> {
        self.bdb.zdo().aps()
    }

    /// Mutable access to the APS layer for role-specific management services.
    pub fn aps_mut(&mut self) -> &mut zigbee_aps::ApsLayer<M> {
        self.bdb.zdo_mut().aps_mut()
    }

    /// Shared access to the underlying MAC driver.
    pub fn mac(&self) -> &M {
        self.bdb.zdo().nwk().mac()
    }

    /// Check if any attribute reports are due for a cluster and send them.
    ///
    /// Call this after updating cluster attributes (e.g., after reading sensors).
    /// The reporting engine checks configured min/max intervals and value changes,
    /// then sends a ZCL Report Attributes (0x0A) frame if needed.
    ///
    /// Due records are split across as many whole-record Report Attributes
    /// frames as needed. Records that could not be handed to APS stay pending
    /// and are reported again once their minimum interval has elapsed.
    ///
    /// Returns `true` if at least one report frame was sent.
    ///
    /// # Example
    /// ```rust,no_run,ignore
    /// temp_cluster.set_temperature(2350);
    /// let sent = device.check_and_send_cluster_reports(
    ///     1,          // endpoint
    ///     0x0402,     // Temperature Measurement cluster
    ///     temp_cluster.attributes(),
    /// ).await;
    /// ```
    pub async fn check_and_send_cluster_reports(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        store: &dyn zigbee_zcl::clusters::AttributeStoreAccess,
    ) -> bool {
        use zigbee_zcl::foundation::reporting::{AttributeReport, MAX_REPORT_CONFIGS};

        // Collecting a report marks it as reported in the engine, so never
        // collect while the send is certain to fail.
        if !self.is_joined() {
            return false;
        }

        let mut reports: heapless::Vec<AttributeReport, MAX_REPORT_CONFIGS> = heapless::Vec::new();
        self.reporting
            .check_and_collect_dyn(endpoint, cluster_id, store, &mut reports);

        if reports.is_empty() {
            return false;
        }

        let outcome = self
            .send_report_records(endpoint, cluster_id, &reports)
            .await;
        if let Some((first_unsent, _)) = outcome.failure {
            self.rearm_unsent_reports(endpoint, cluster_id, &reports[first_unsent..]);
        }
        outcome.frames_sent > 0
    }

    /// Keep reports that were collected but never handed to APS pending.
    ///
    /// The reporting engine marks a record as reported while collecting it.
    /// Re-applying the unchanged configuration clears its last reported value,
    /// so the record becomes due again once its minimum interval has elapsed
    /// instead of being silently lost until the next value change or maximum
    /// interval.
    #[inline(never)]
    fn rearm_unsent_reports(
        &mut self,
        endpoint: u8,
        cluster_id: u16,
        unsent: &[zigbee_zcl::foundation::reporting::AttributeReport],
    ) {
        use zigbee_zcl::foundation::reporting::ReportDirection;
        for record in unsent {
            let Some(config) = self
                .reporting
                .get_config(endpoint, cluster_id, ReportDirection::Send, record.id)
                .cloned()
            else {
                continue;
            };
            let _ = self
                .reporting
                .configure_for_cluster(endpoint, cluster_id, config);
        }
    }

    // ── ZCL global command response helpers ──────────────────

    /// Queue a ZCL global command response for sending in the next tick.
    ///
    /// Used by applications to respond to Read Attributes (0x00→0x01),
    /// Write Attributes (0x02→0x04), and Discover Attributes (0x0C→0x0D).
    #[allow(clippy::too_many_arguments)]
    pub fn queue_global_response(
        &mut self,
        dst_addr: u16,
        dst_endpoint: u8,
        src_endpoint: u8,
        cluster_id: u16,
        seq: u8,
        response_cmd: u8,
        payload: &[u8],
    ) {
        zcl_dispatch::queue_global_response_inner(
            &mut self.pending_responses,
            dst_addr,
            dst_endpoint,
            src_endpoint,
            cluster_id,
            seq,
            response_cmd,
            payload,
        );
    }

    // ── Layer access (for advanced use) ─────────────────────

    /// Access the BDB layer.
    pub fn bdb(&self) -> &BdbLayer<M> {
        &self.bdb
    }

    /// Mutable access to the BDB layer.
    pub fn bdb_mut(&mut self) -> &mut BdbLayer<M> {
        &mut self.bdb
    }

    async fn flush_pending_device_announce_with_security_store<S: SecurityStateStore>(
        &mut self,
        store: &mut S,
    ) -> Result<(), SecurityStoreError> {
        if !self.is_joined() || !self.bdb.zdo().nwk().nib().device_announce_pending {
            return Ok(());
        }
        match self.send_device_annce().await {
            Ok(()) => {
                self.bdb
                    .zdo_mut()
                    .nwk_mut()
                    .nib_mut()
                    .device_announce_pending = false;
                self.refresh_security_state(store)?;
            }
            Err(error) => {
                log::warn!("[Runtime] Pending Device_annce failed: {:?}", error);
            }
        }
        Ok(())
    }

    /// Re-send Device_annce broadcast. Useful after join to retry if
    /// the coordinator missed the initial announcement.
    pub async fn send_device_annce(&mut self) -> Result<(), zigbee_zdo::ZdpStatus> {
        let nwk_addr = self.bdb.zdo().local_nwk_addr();
        let ieee_addr = self.bdb.zdo().local_ieee_addr();
        self.bdb.zdo_mut().device_annce(nwk_addr, ieee_addr).await
    }

    /// Send an End Device Timeout Request (0x0B) to the parent and arm the
    /// client-side response handling.
    ///
    /// A successful transmission schedules a forced MAC poll for the next
    /// runtime tick (the response is delivered indirectly, so a sleepy device
    /// has to fetch it within the parent's transaction persistence), starts a
    /// bounded response wait, and resets the recurring keepalive interval.
    ///
    /// Never fails a join, resume or tick: a transmission failure only feeds
    /// the bounded keepalive-failure counter.
    ///
    /// Bounded on [`EndDeviceRole`](crate::role::EndDeviceRole): the End Device
    /// Timeout *client* is a leaf-only obligation, so this API exists only on an
    /// end-device-typed device rather than as a success-shaped no-op on a
    /// router/relay.
    pub async fn send_ed_timeout_request(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.send_ed_timeout_request_tracked().await;
    }

    /// Whether the local device negotiates an End Device Timeout at all.
    fn negotiates_end_device_timeout(&self) -> bool {
        self.bdb.zdo().nwk().device_type() == zigbee_nwk::DeviceType::EndDevice
    }

    fn end_device_timeout_snapshot(&self) -> EndDeviceTimeoutSnapshot {
        let nib = self.bdb.zdo().nwk().nib();
        EndDeviceTimeoutSnapshot {
            parent_information: nib.parent_information,
            parent_information_valid: nib.parent_information_valid,
            end_device_timeout: nib.end_device_timeout,
            requested_end_device_timeout: nib.requested_end_device_timeout,
            accepts: nib.end_device_timeout_accepts,
        }
    }

    /// Keepalive method implied by the negotiated `nwkParentInformation`.
    ///
    /// A parent that answered with no bits set is a pre-R22 parent: it ages
    /// children on MAC Data Poll only, so polling is the right keepalive.
    /// An unanswered negotiation has to assume nothing and re-run the
    /// request instead.
    fn end_device_keepalive_method(&self) -> KeepaliveMethod {
        let nib = self.bdb.zdo().nwk().nib();
        if !nib.parent_information_valid {
            return KeepaliveMethod::TimeoutRequest;
        }
        if nib.parent_information == 0
            || nib.parent_information & zigbee_nwk::frames::PARENT_INFO_MAC_DATA_POLL_KEEPALIVE != 0
        {
            KeepaliveMethod::MacDataPoll
        } else {
            KeepaliveMethod::TimeoutRequest
        }
    }

    /// Recurring keepalive interval in seconds.
    ///
    /// Strictly below the timeout currently in effect — a third of it — so
    /// two consecutive missed keepalives still leave a margin before the
    /// parent ages the child out of its table.
    fn end_device_keepalive_interval_secs(&self) -> u32 {
        (self.bdb.zdo().nwk().nib().end_device_timeout_seconds() / 3).max(1)
    }

    fn reset_end_device_keepalive(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        let interval = self.end_device_keepalive_interval_secs();
        self.ed_timeout_mut().keepalive_remaining_secs = Some(interval);
    }

    /// Schedule a MAC poll on the next tick regardless of the sleepy-poll
    /// gates, so an indirect response or command can be retrieved.
    fn force_end_device_poll(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.ed_timeout_mut().forced_poll = true;
    }

    /// Consume the forced-poll request, if one is scheduled.
    pub(crate) fn take_forced_poll(&mut self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        core::mem::take(&mut self.ed_timeout_mut().forced_poll)
    }

    /// Whether a MAC Data Poll refreshes this device's entry in the parent's
    /// child table.
    ///
    /// True only after the parent explicitly advertised MAC Data Poll
    /// keepalive, or answered with no bits (the pre-R22 poll-aging behavior).
    ///
    /// While parent information is unknown, ordinary application polls must
    /// not postpone the next 0x0B: the parent may support only End Device
    /// Timeout Request keepalive, in which case successful polls do not reset
    /// its child-aging timer.
    fn mac_poll_refreshes_parent_timer(&self) -> bool {
        let nib = self.bdb.zdo().nwk().nib();
        nib.parent_information_valid
            && (nib.parent_information == 0
                || nib.parent_information & zigbee_nwk::frames::PARENT_INFO_MAC_DATA_POLL_KEEPALIVE
                    != 0)
    }

    /// Note a completed MAC poll for the End Device Timeout lifecycle.
    pub(crate) fn note_end_device_poll(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() || !self.mac_poll_refreshes_parent_timer() {
            return;
        }
        self.reset_end_device_keepalive();
    }

    /// Count one failed poll to the parent (forced keepalive *or*
    /// application-driven, e.g. an OTA fast poll) and, once a small bounded
    /// threshold is reached, hand recovery to the existing secured-rejoin retry
    /// path.
    ///
    /// A recovery is only *scheduled* once: while a secure rejoin is already
    /// pending, further no-ACK polls neither advance the counter nor re-arm the
    /// retry deadline. This prevents a persistently silent parent — which under
    /// an OTA fast-poll cadence can produce many failures per second — from
    /// repeatedly pushing the retry out (a recovery storm / livelock) and lets
    /// the scheduled rejoin actually fire.
    pub(crate) fn record_end_device_keepalive_failure(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if self.secure_rejoin_pending() {
            return;
        }
        let failures = self.ed_timeout().failures.saturating_add(1);
        self.ed_timeout_mut().failures = failures;
        if failures < Self::ED_TIMEOUT_MAX_FAILURES {
            return;
        }
        self.ed_timeout_mut().failures = 0;
        log::warn!("[Runtime] Polls to parent failing — scheduling secure rejoin");
        self.schedule_secure_rejoin_retry();
        if let Some(SecureRejoinRetry::At(deadline)) = self.secure_rejoin_retry_at {
            self.ed_timeout_mut().keepalive_rejoin_at = Some(deadline);
        }
    }

    pub(crate) fn record_end_device_keepalive_success(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        let state = self.ed_timeout_mut();
        state.failures = 0;
        // The parent acknowledged again before the keepalive retry it caused
        // became due (e.g. a Trust Center that stopped acknowledging for a
        // few hundred milliseconds while writing flash): the evidence is
        // gone, so that retry — and only that one — is cancelled. A retry
        // already collapsed to `Due`, or re-armed by another cause, stays.
        if let Some(deadline) = state.keepalive_rejoin_at.take()
            && self.secure_rejoin_retry_at == Some(SecureRejoinRetry::At(deadline))
        {
            log::info!("[Runtime] Parent answered again — keepalive secure rejoin cancelled");
            self.secure_rejoin_retry_at = None;
        }
    }

    /// Transmit an End Device Timeout Request and arm the response handling.
    /// Returns whether the frame was actually transmitted.
    #[inline(never)]
    async fn send_ed_timeout_request_tracked(&mut self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() {
            return false;
        }
        match self.bdb.zdo_mut().nwk_mut().send_ed_timeout_request().await {
            Ok(()) => {
                self.ed_timeout_mut().response_remaining_secs =
                    Some(Self::ED_TIMEOUT_RESPONSE_WAIT_SECS);
                // The parent answers with an indirect frame, so a sleepy
                // device must poll for it before transaction persistence
                // expires.
                self.force_end_device_poll();
                self.reset_end_device_keepalive();
                self.record_end_device_keepalive_success();
                true
            }
            Err(status) => {
                log::warn!("[Runtime] ED Timeout Request failed: {:?}", status);
                // Retry through the normal keepalive cadence rather than
                // spinning here; a join must not fail because of this frame.
                self.reset_end_device_keepalive();
                self.record_end_device_keepalive_failure();
                false
            }
        }
    }

    /// Begin a fresh End Device Timeout negotiation after a real join or a
    /// secured rejoin.
    ///
    /// The NWK layer already reset the negotiation at the authoritative
    /// parent-assignment point, so this only clears the client-side timers and
    /// sends exactly one initial request. Called from every path that
    /// establishes a new parent relationship; the silent persisted resume uses
    /// [`Self::resume_end_device_timeout`] instead.
    ///
    /// On a fresh centralized join the request is *deferred* until
    /// commissioning security is established (see
    /// [`Self::end_device_security_ready`]): sent while the network key is
    /// missing or right after network-up, it was observed on hardware (CC2340)
    /// to go unanswered (the parent is still re-delivering the Transport-Key)
    /// and only the bounded retransmission recovered it. A still-running
    /// unique-TCLK exchange holds it back only for
    /// [`Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS`], because a parent may age out
    /// a child that has not negotiated its timeout (observed on PB-03F with
    /// an IKEA EmberZNet parent). The deferred start is sent from
    /// [`Self::service_end_device_timeout`] with the full retry budget intact.
    #[inline(never)]
    async fn begin_end_device_timeout_negotiation(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.reset_end_device_timeout_state();
        if !self.negotiates_end_device_timeout() {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        self.reset_end_device_keepalive();
        if !self.end_device_security_ready() {
            log::info!("[Runtime] ED Timeout Request deferred until security is established");
            self.ed_timeout_mut().start_deferred = true;
            self.ed_timeout_mut().deferred_secs = 0;
            return;
        }
        // A transmission failure is deliberately ignored here: the join or
        // rejoin has already succeeded and the recurring keepalive owns
        // recovery.
        self.send_ed_timeout_request_tracked().await;
    }

    /// Whether NWK security is usable for the End Device Timeout exchange:
    /// an unsecured network, or a network key is installed and either no
    /// unique Trust Center link-key exchange is still in progress or it has
    /// already held the request back for
    /// [`ED_TIMEOUT_TCLK_DEFER_MAX_SECS`](Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS).
    fn end_device_security_ready(&self) -> bool
    where
        R: crate::role::EndDeviceRole,
    {
        let nwk = self.bdb.zdo().nwk();
        let key_ready = !nwk.nib().security_enabled || nwk.security().active_key().is_some();
        key_ready
            && (!self.bdb.tclk_exchange_active()
                || self.ed_timeout().deferred_secs >= Self::ED_TIMEOUT_TCLK_DEFER_MAX_SECS)
    }

    /// Choose the first keepalive after a silent persisted resume.
    ///
    /// The stored parent relationship is still in force, so a device whose
    /// parent advertised MAC Data Poll keepalive (or answered with no bits, a
    /// pre-R22 parent) refreshes it with a forced poll. That poll also
    /// retrieves any frame the parent already has queued for us, so choosing
    /// the cheap keepalive never drops a pending indirect frame. Only a
    /// bit1-only parent, or a relationship that was never negotiated, needs a
    /// fresh End Device Timeout Request.
    #[inline(never)]
    async fn resume_end_device_timeout(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        self.reset_end_device_timeout_state();
        if !self.negotiates_end_device_timeout() {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        self.reset_end_device_keepalive();
        match self.end_device_keepalive_method() {
            KeepaliveMethod::MacDataPoll => self.force_end_device_poll(),
            KeepaliveMethod::TimeoutRequest => {
                self.send_ed_timeout_request_tracked().await;
            }
        }
    }

    /// Age the End Device Timeout timers by one tick.
    ///
    /// Pure state, run before the tick's polling so a response that arrives in
    /// the same tick can still cancel an expired wait.
    fn advance_end_device_timeout(&mut self, elapsed_secs: u16)
    where
        R: crate::role::EndDeviceRole,
    {
        self.ed_timeout_mut().advance(elapsed_secs);
    }

    /// Run the due End Device Timeout work for this tick.
    ///
    /// Ordered after the tick's polling: a forced poll scheduled by the
    /// previous tick has already run, so an outstanding response wait that is
    /// still armed here really did expire.
    #[inline(never)]
    async fn service_end_device_timeout(&mut self)
    where
        R: crate::role::EndDeviceRole,
    {
        if !self.negotiates_end_device_timeout() || !self.is_joined() {
            return;
        }

        if self.ed_timeout().start_deferred {
            // Nothing else runs until the initial request has gone out: the
            // keepalive must not race the deferred negotiation.
            if !self.end_device_security_ready() {
                return;
            }
            self.ed_timeout_mut().start_deferred = false;
            self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
            self.reset_end_device_keepalive();
            if self.bdb.tclk_exchange_active() {
                log::info!(
                    "[Runtime] Network key installed, TCLK exchange still running — sending ED Timeout Request"
                );
            } else {
                log::info!("[Runtime] Security established — sending ED Timeout Request");
            }
            self.send_ed_timeout_request_tracked().await;
            return;
        }

        if self.ed_timeout().response_remaining_secs == Some(0) {
            self.ed_timeout_mut().response_remaining_secs = None;
            if self.ed_timeout().retries_left > 0 {
                self.ed_timeout_mut().retries_left -= 1;
                log::warn!("[Runtime] ED Timeout Response missing — retransmitting");
                self.send_ed_timeout_request_tracked().await;
                return;
            }
            // Give up on this negotiation round: the parent information stays
            // invalid and the recurring keepalive falls back to the default
            // enumeration a R22 parent applies anyway. The join is untouched.
            log::warn!("[Runtime] ED Timeout negotiation unanswered — using default timeout");
            self.bdb
                .zdo_mut()
                .nwk_mut()
                .cancel_ed_timeout_response_wait();
            self.reset_end_device_keepalive();
            return;
        }

        if self.ed_timeout().keepalive_remaining_secs != Some(0) {
            return;
        }
        self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
        match self.end_device_keepalive_method() {
            KeepaliveMethod::MacDataPoll => {
                // Schedule the poll rather than performing it here: the
                // shared forced-poll path routes any frame the parent had
                // queued through `process_incoming`, so choosing the cheap
                // keepalive never drops a pending indirect frame.
                self.reset_end_device_keepalive();
                self.force_end_device_poll();
            }
            KeepaliveMethod::TimeoutRequest => {
                self.send_ed_timeout_request_tracked().await;
            }
        }
    }

    /// Apply the client-side effect of an End Device Timeout Response that the
    /// NWK layer accepted while processing an incoming frame.
    ///
    /// The NWK layer deliberately reports no lifecycle outcome for 0x0C, so
    /// the change is detected by comparing the NIB negotiation fields around
    /// NWK processing.
    #[inline(never)]
    async fn apply_end_device_timeout_change(&mut self, before: EndDeviceTimeoutSnapshot)
    where
        R: crate::role::EndDeviceRole,
    {
        let after = self.end_device_timeout_snapshot();
        if after == before {
            return;
        }

        // Only the durably persisted fields make the application state dirty;
        // the accept counter is a local observation, not persisted state.
        if after.parent_information != before.parent_information
            || after.parent_information_valid != before.parent_information_valid
            || after.end_device_timeout != before.end_device_timeout
        {
            self.state_dirty = true;
        }

        if after.requested_end_device_timeout < before.requested_end_device_timeout {
            // Refused: retry immediately with the lowered enumeration. The NWK
            // layer floors the walk at the default, so this can never retry
            // below it. A refusal that could not lower the enumeration any
            // further leaves the bounded retransmission budget to run out.
            self.ed_timeout_mut().response_remaining_secs = None;
            self.send_ed_timeout_request_tracked().await;
            return;
        }

        if after.accepts != before.accepts {
            // Accepted: the negotiation is complete for this parent, including
            // a recurring keepalive that re-confirmed an unchanged timeout.
            self.ed_timeout_mut().response_remaining_secs = None;
            self.ed_timeout_mut().retries_left = Self::ED_TIMEOUT_MAX_RETRIES;
            self.reset_end_device_keepalive();
            self.record_end_device_keepalive_success();
        }
    }
}

#[cfg(all(test, feature = "router", not(feature = "global-aps-counter")))]
mod parent_router_tests {
    use super::child_store::{
        ChildStoreError, ChildTableStore, PersistentChildTable, RamChildTableStore,
    };
    use super::role::Router;
    use super::security_store::{
        PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore, SecurityStateStore,
    };
    use super::{ClusterRef, ZigbeeDevice};
    use core::future::Future;
    use core::task::{Context, Poll, Waker};
    use zigbee_mac::frames::parse_zigbee_beacon;
    use zigbee_mac::mock::MockMac;
    use zigbee_mac::{
        AssociationStatus, CapabilityInfo, MacCommandEvent, MacDriver, MacError, MacFrame,
        McpsDataIndication, MlmeAssociateIndication, MlmeAssociateResponseDelivery,
        MlmeBeaconRequestIndication, MlmeDataRequestIndication, PlatformServices,
    };
    use zigbee_nwk::DeviceType;
    use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

    const PAN: PanId = PanId(0x1234);
    const ROUTER: ShortAddress = ShortAddress(0x0001);
    const CHILD_IEEE: IeeeAddress = [0x22; 8];
    const ROUTER_IEEE: IeeeAddress = [1, 2, 3, 4, 5, 6, 7, 8];
    const TC_IEEE: IeeeAddress = [0x44; 8];
    const NETWORK_KEY: [u8; 16] = [0x55; 16];

    #[derive(Default)]
    struct FailingChildStore {
        inner: RamChildTableStore,
        fail_writes: bool,
    }

    impl ChildTableStore for FailingChildStore {
        fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
            self.inner.load()
        }

        fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
            if self.fail_writes {
                return Err(ChildStoreError::Hardware);
            }
            self.inner.store(table)
        }
    }

    fn staged_remote_departure() -> (ZigbeeDevice<MockMac, Router>, FailingChildStore) {
        let mut device = centralized_router();
        let child = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, child);
        let mut store = FailingChildStore::default();
        device.save_child_table(&mut store).unwrap();
        device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(child);
        block_on(
            device.dispatch_parent_nwk_outcome(super::ParentNwkOutcome::DeviceLeft {
                src: child,
                ieee: CHILD_IEEE,
            }),
        );
        assert!(device.stage_pending_child_departure(&mut store).unwrap());
        device.mac_mut().clear_tx_history();
        (device, store)
    }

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

    fn router() -> ZigbeeDevice<MockMac, Router> {
        let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE))
            .device_type(DeviceType::Router)
            .build_router();
        device.bdb_mut().attributes_mut().node_is_on_a_network = true;
        {
            let aps = device.bdb_mut().zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = [0xFF; 8];
            let nwk = aps.nwk_mut();
            nwk.set_joined(true);
            let nib = nwk.nib_mut();
            nib.pan_id = PAN;
            nib.network_address = ROUTER;
            nib.extended_pan_id = [0xA5; 8];
            nib.depth = 3;
            // A router on a network holds an authoritative update state.
            nib.set_nwk_update_id(7);
        }
        device
    }

    fn centralized_router() -> ZigbeeDevice<MockMac, Router> {
        let mut device = router();
        // A joined router's MAC PIB carries macPANId / macShortAddress /
        // phyCurrentChannel (start/resume writes them). The parent-side MAC
        // primitives that must name the network — the Coordinator Realignment
        // in particular — read them from the PIB, so the test router mirrors
        // the resumed state instead of only setting the NIB.
        {
            let mac = device.mac_mut();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::MacPanId,
                zigbee_mac::PibValue::PanId(PAN),
            ))
            .unwrap();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::MacShortAddress,
                zigbee_mac::PibValue::ShortAddress(ROUTER),
            ))
            .unwrap();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::PhyCurrentChannel,
                zigbee_mac::PibValue::U8(15),
            ))
            .unwrap();
        }
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let nwk = aps.nwk_mut();
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        let nib = nwk.nib_mut();
        nib.ieee_address = ROUTER_IEEE;
        nib.parent_address = ShortAddress::COORDINATOR;
        nib.security_enabled = true;
        nib.active_key_seq_number = 0;
        nib.outgoing_frame_counter_limit = 0x400;
        device
    }

    fn centralized_coordinator() -> ZigbeeDevice<MockMac, Router> {
        let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE)).build_coordinator();
        device.bdb_mut().attributes_mut().node_is_on_a_network = true;
        {
            let mac = device.mac_mut();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::MacPanId,
                zigbee_mac::PibValue::PanId(PAN),
            ))
            .unwrap();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::MacShortAddress,
                zigbee_mac::PibValue::ShortAddress(ShortAddress::COORDINATOR),
            ))
            .unwrap();
            block_on(mac.mlme_set(
                zigbee_mac::PibAttribute::PhyCurrentChannel,
                zigbee_mac::PibValue::U8(15),
            ))
            .unwrap();
        }
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = ROUTER_IEEE;
        let nwk = aps.nwk_mut();
        nwk.set_joined(true);
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        let nib = nwk.nib_mut();
        nib.pan_id = PAN;
        nib.network_address = ShortAddress::COORDINATOR;
        nib.extended_pan_id = [0xA5; 8];
        nib.ieee_address = ROUTER_IEEE;
        nib.depth = 0;
        nib.security_enabled = true;
        nib.active_key_seq_number = 0;
        nib.outgoing_frame_counter_limit = 0x400;
        nib.set_nwk_update_id(7);
        device
    }

    struct KeyForwardingStore {
        inner: RamSecurityStateStore,
        fail_snapshot: bool,
        fail_aps_replay: bool,
        aps_replay_attempts: usize,
    }

    impl SecurityStateStore for KeyForwardingStore {
        fn load(&mut self) -> Result<Option<PersistentSecurityState>, super::SecurityStoreError> {
            self.inner.load()
        }

        fn store(
            &mut self,
            state: &PersistentSecurityState,
        ) -> Result<(), super::SecurityStoreError> {
            if self.fail_snapshot && state.staged_network_key_present {
                return Err(super::SecurityStoreError::Hardware);
            }
            self.inner.store(state)
        }

        fn visit_replay_counters(
            &mut self,
            visitor: &mut dyn FnMut(PersistentReplayCounter),
        ) -> Result<(), super::SecurityStoreError> {
            self.inner.visit_replay_counters(visitor)
        }

        fn commit_replay_counter(
            &mut self,
            replay: PersistentReplayCounter,
        ) -> Result<(), super::SecurityStoreError> {
            assert!(
                !matches!(replay, PersistentReplayCounter::Nwk(_)),
                "NWK replay floors are RAM-only"
            );
            if matches!(replay, PersistentReplayCounter::Aps(_)) {
                self.aps_replay_attempts += 1;
                assert!(
                    self.inner.load()?.unwrap().staged_network_key_present,
                    "the key snapshot must commit before the APS replay floor"
                );
                if self.fail_aps_replay {
                    return Err(super::SecurityStoreError::Hardware);
                }
            }
            self.inner.commit_replay_counter(replay)
        }
    }

    fn forwarding_store(device: &mut ZigbeeDevice<MockMac, Router>) -> KeyForwardingStore {
        let nwk = device.bdb.zdo().nwk();
        let nib = nwk.nib();
        let mut snapshot = PersistentSecurityState::empty();
        snapshot.commissioned = true;
        snapshot.legacy_default_tclk = nwk.device_type() != DeviceType::Coordinator;
        snapshot.extended_pan_id = nib.extended_pan_id;
        snapshot.pan_id = nib.pan_id.0;
        snapshot.short_address = nib.network_address.0;
        snapshot.ieee_address = nib.ieee_address;
        snapshot.channel = 15;
        snapshot.depth = nib.depth;
        snapshot.parent_address = nib.parent_address.0;
        snapshot.network_key = NETWORK_KEY;
        snapshot.global_counter_limit = nib.outgoing_frame_counter_limit;
        snapshot.tclk_counter_limit = nib.outgoing_frame_counter_limit;
        let mut inner = RamSecurityStateStore::new();
        inner.store(&snapshot).unwrap();
        KeyForwardingStore {
            inner,
            fail_snapshot: false,
            fail_aps_replay: false,
            aps_replay_attempts: 0,
        }
    }

    fn authorized_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>) -> ShortAddress {
        let child = associate_sleepy_child(device);
        assert!(device.bdb.zdo_mut().nwk_mut().authorize_child(child));
        device.mac_mut().clear_tx_history();
        child
    }

    #[test]
    fn local_tc_key_fanout_waits_for_checkpoint_poll_and_full_window() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        store.fail_snapshot = true;
        assert!(device.begin_network_key_forwarding(&mut store).is_err());
        block_on(device.service_parent_commands());
        assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
        store.fail_snapshot = false;
        assert!(device.begin_network_key_forwarding(&mut store).unwrap());
        block_on(device.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        assert!(device.mac().tx_history().is_empty());
        assert!(!device.network_key_distribution_window_complete(1));

        // A missing MAC ACK keeps the same transaction available.
        device.mac_mut().set_tx_failures(1);
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(device.service_parent_commands()).failures, 1);
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(device.service_parent_commands()).failures, 0);
        assert!(
            !device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        block_on(device.service_parent_commands());
        assert!(
            !device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind),
            "MAC delivery, not enqueue, stops this child's retries"
        );
        assert!(
            !device.network_key_distribution_window_complete(1),
            "local child success cannot shorten remote parents' distribution window"
        );
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            super::NETWORK_KEY_DISTRIBUTION_WINDOW_US,
        ));
        assert!(device.network_key_distribution_window_complete(1));
    }

    #[test]
    fn local_tc_fanout_recovers_orphaned_intent_without_tc_journal() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        device.refresh_security_state(&mut store).unwrap();
        assert!(
            !store
                .load()
                .unwrap()
                .unwrap()
                .network_key_forwarding_pending
        );
        assert!(device.begin_network_key_forwarding(&mut store).unwrap());
        let snapshot = store.load().unwrap().unwrap();
        assert!(snapshot.network_key_forwarding_pending);
        assert!(device.mac().tx_history().is_empty());

        // Crash after the forwarding write-ahead snapshot but BEFORE a TC
        // rotation-intent commit: deliberately create no TC journal at all.
        // Restoring only security and child journals must recover local fanout.
        let mut rebooted = centralized_coordinator();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        block_on(rebooted.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert!(
            rebooted
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        assert!(rebooted.mac().tx_history().is_empty());
        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
        assert_eq!(rebooted.mac().tx_history().len(), 1);
        let tx = rebooted.mac().tx_history()[0].payload.as_slice();
        let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
        let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
        assert!(aux.frame_counter >= snapshot.global_counter_limit);
    }

    #[test]
    fn local_tc_fanout_repeated_arming_preserves_restored_window_and_delivery() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        assert!(device.begin_network_key_forwarding(&mut store).unwrap());

        let mut rebooted = centralized_coordinator();
        rebooted
            .set_network_key_forwarding_max_poll_interval_us(1_000)
            .unwrap();
        assert!(rebooted.restore_security_state(&mut store).unwrap());
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        block_on(rebooted.service_parent_commands());
        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
        assert_eq!(rebooted.mac().tx_history().len(), 1);

        // The initializer restores replay floors then calls begin again.
        // Neither checkpoint/re-arm may restart the restored window or lose
        // the already-delivered child bit, even when no snapshot write is due.
        block_on(zigbee_mac::PlatformServices::delay_micros(
            rebooted.mac_mut(),
            1_999,
        ));
        rebooted.restore_incoming_replay_state(&mut store).unwrap();
        assert!(rebooted.begin_network_key_forwarding(&mut store).unwrap());
        assert!(!rebooted.network_key_distribution_window_complete(1));
        block_on(rebooted.service_parent_commands());
        assert!(!rebooted.bdb.zdo().nwk().indirect_queue().has_pending(child));
        assert_eq!(rebooted.mac().tx_history().len(), 1);

        block_on(zigbee_mac::PlatformServices::delay_micros(
            rebooted.mac_mut(),
            1,
        ));
        assert!(rebooted.network_key_distribution_window_complete(1));
        assert!(rebooted.begin_network_key_forwarding(&mut store).unwrap());
        assert!(rebooted.network_key_distribution_window_complete(1));
        block_on(rebooted.service_parent_commands());
        assert!(!rebooted.bdb.zdo().nwk().indirect_queue().has_pending(child));
        assert_eq!(rebooted.mac().tx_history().len(), 1);
    }

    #[test]
    fn parent_poll_requires_durable_fresh_counter_reservation() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        device.begin_network_key_forwarding(&mut store).unwrap();
        block_on(device.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        let old_limit = store.load().unwrap().unwrap().global_counter_limit;
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .outgoing_frame_counter = old_limit;

        // The queued ciphertext is not permission to reuse its earlier counter.
        // Even an unguarded caller must fail closed at the actual child poll.
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(device.service_parent_commands()).failures, 1);
        assert!(device.mac().tx_history().is_empty());
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );

        store.fail_snapshot = true;
        assert_eq!(
            device.refresh_security_state(&mut store),
            Err(super::SecurityStoreError::Hardware)
        );
        assert_eq!(
            store.load().unwrap().unwrap().global_counter_limit,
            old_limit
        );
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            old_limit
        );
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(device.service_parent_commands()).failures, 1);
        assert!(device.mac().tx_history().is_empty());
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );

        store.fail_snapshot = false;
        assert!(device.refresh_security_state(&mut store).unwrap());
        let new_limit = store.load().unwrap().unwrap().global_counter_limit;
        assert!(new_limit > old_limit);
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            new_limit
        );
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        // The production receive path surrounds RX with the same parent loop.
        assert!(matches!(
            block_on(device.receive_timeout(0)),
            Err(MacError::NoData)
        ));
        assert_eq!(device.mac().tx_history().len(), 1);
        assert!(
            !device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );
        let tx = device.mac().tx_history()[0].payload.as_slice();
        let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
        let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
        assert!((old_limit..new_limit).contains(&aux.frame_counter));
        assert_eq!(aux.key_seq_number, 0);
    }

    fn remote_network_key_update(destination: IeeeAddress) -> McpsDataIndication {
        let mut tc = centralized_coordinator();
        {
            let aps = tc.bdb.zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = TC_IEEE;
            aps.nwk_mut().nib_mut().ieee_address = TC_IEEE;
            aps.nwk_mut().update_neighbor_address(ROUTER, ROUTER_IEEE);
        }
        block_on(tc.bdb.zdo_mut().aps_mut().send_transport_key(
            ROUTER,
            &destination,
            1,
            &[0x66; 16],
            1,
            &TC_IEEE,
        ))
        .unwrap();
        McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ROUTER),
            lqi: 200,
            payload: zigbee_mac::MacFrame::from_slice(
                tc.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        }
    }

    /// GP TempMaster end to end (`green-power-bidirectional`): the sink's GP
    /// Response appoints this router TempMaster for a bidirectional GPD
    /// (zigpy sends a Commissioning Reply this way); the GPD's next rxAfterTx
    /// Commissioning GPDF triggers the queued GPDF, transmitted with timed
    /// TX gpTxOffset (20 ms) after the end of the received frame, once.
    #[cfg(feature = "green-power-bidirectional")]
    #[test]
    fn gp_tempmaster_answers_rx_after_tx_at_the_tx_offset() {
        use zigbee_aps::ApsTxOptions;
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode};
        use zigbee_gp::cluster::{Response, client_cmd};
        use zigbee_gp::types::GpdId;

        const SRC: u32 = 0x1234_5678;
        // Commissioning Reply options: none of PAN ID / key / ... present.
        const REPLY: [u8; 1] = [0x00];
        // Unprotected Data GPDF, NWK FC extension, rxAfterTx, SrcID,
        // Commissioning (0xE0): device 0x02, options RxOnCapability.
        const COMMISSIONING: [u8; 9] = [0x8C, 0x40, 0x78, 0x56, 0x34, 0x12, 0xE0, 0x02, 0x02];
        const RX_END_US: u32 = 4_000_000;

        // One sink for the whole test: its NWK frame counter must advance.
        let mut sink = centralized_coordinator();
        let mut gp_response = |temp_master: u16| {
            let channel = 15;
            let response = Response {
                gpd_id: GpdId::SrcId(SRC),
                transmit_on_endpoint_match: false,
                temp_master_short: temp_master,
                temp_master_tx_channel: channel - 11,
                command_id: 0xF0,
                payload: &REPLY,
            };
            let mut zcl = [0u8; 64];
            zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
            let len = 3 + response.encode(&mut zcl[3..]).unwrap();
            block_on(
                sink.bdb
                    .zdo_mut()
                    .aps_mut()
                    .apsde_data_request(&ApsdeDataRequest {
                        dst_addr_mode: ApsAddressMode::Short,
                        dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                        dst_endpoint: 242,
                        profile_id: 0xA1E0,
                        cluster_id: 0x0021,
                        src_endpoint: 242,
                        payload: &zcl[..len],
                        tx_options: ApsTxOptions {
                            use_nwk_key: true,
                            ..ApsTxOptions::default()
                        },
                        radius: 0,
                        alias_src_addr: None,
                        alias_seq: None,
                    }),
            )
            .unwrap();
            McpsDataIndication {
                src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
                dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
                lqi: 200,
                payload: MacFrame::from_slice(
                    sink.mac().tx_history().last().unwrap().payload.as_slice(),
                )
                .unwrap(),
                security_use: false,
            }
        };
        // A joined router's NIB carries the channel of its PIB.
        let joined_router = || {
            let mut router = centralized_router();
            router.bdb.zdo_mut().nwk_mut().nib_mut().logical_channel = 15;
            router
        };
        let gpdf = |mac_seq: u8| McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&COMMISSIONING)
                .unwrap()
                .with_mac_sequence(mac_seq)
                .with_rx_end_us(RX_END_US),
            security_use: false,
        };

        // Without timed TX the proxy is unidirectional: the Response is
        // refused and nothing is sent into the window.
        let mut router = joined_router();
        router.mac_mut().set_time_micros(RX_END_US + 900);
        let response = gp_response(ROUTER.0);
        assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
        assert!(block_on(router.process_incoming(&gpdf(1), &mut [])).is_none());
        assert!(!router.gp_proxy().bidirectional());

        let mut router = joined_router();
        router.mac_mut().set_timed_tx(true);
        router.mac_mut().set_time_micros(RX_END_US + 900);
        // A Response appointing another proxy queues nothing.
        let other = gp_response(0x4A76);
        assert!(block_on(router.process_incoming(&other, &mut [])).is_none());
        assert!(block_on(router.process_incoming(&gpdf(1), &mut [])).is_none());
        assert!(router.mac().timed_tx_history().is_empty());

        let response = gp_response(ROUTER.0);
        assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
        assert!(router.gp_proxy().bidirectional());
        router.mac_mut().set_time_micros(RX_END_US + 900);
        assert!(block_on(router.process_incoming(&gpdf(2), &mut [])).is_none());
        let sent = router.mac().timed_tx_history();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].at_us, RX_END_US + 20_000);
        // MAC: data, short broadcast destination, no source, no ACK request.
        assert_eq!(&sent[0].frame[..2], &[0x01, 0x08]);
        assert_eq!(&sent[0].frame[3..7], &[0xFF; 4]);
        let reply = zigbee_gp::frame::parse(&sent[0].frame[7..], sent[0].frame[2], None).unwrap();
        assert!(reply.header.to_gpd);
        assert!(!reply.header.rx_after_tx);
        assert_eq!(reply.header.gpd_id, Some(GpdId::SrcId(SRC)));
        assert_eq!(reply.clear_command_id(), Some(0xF0));
        assert_eq!(&sent[0].frame[sent[0].frame.len() - REPLY.len()..], &REPLY);

        // The queued GPDF is sent once; the next window gets nothing.
        router.mac_mut().set_time_micros(RX_END_US + 900);
        assert!(block_on(router.process_incoming(&gpdf(3), &mut [])).is_none());
        assert_eq!(router.mac().timed_tx_history().len(), 1);

        // A missed instant is reported by the MAC and not retried.
        let response = gp_response(ROUTER.0);
        assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
        router.mac_mut().set_timed_tx(false);
        router.mac_mut().set_time_micros(RX_END_US + 900);
        assert!(block_on(router.process_incoming(&gpdf(4), &mut [])).is_none());
        assert_eq!(router.mac().timed_tx_history().len(), 1);
    }

    /// GP Channel Configuration delivery off the operational channel
    /// (`green-power-full-proxy`, GP 1.1 A.3.9.1 step 8): the TempMaster
    /// tunes the radio to the GPD's transmit channel, answers its Channel
    /// Request there and returns to the operational channel.
    #[cfg(feature = "green-power-full-proxy")]
    #[test]
    fn gp_tempmaster_delivers_channel_configuration_on_the_transmit_channel() {
        use zigbee_aps::ApsTxOptions;
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode};
        use zigbee_gp::cluster::{Response, client_cmd};
        use zigbee_gp::types::GpdId;
        use zigbee_mac::{PibAttribute, PibValue};

        const OPERATIONAL: u8 = 15;
        const TRANSMIT: u8 = 20;
        // Basic Channel Configuration: operational channel 15.
        const CONFIGURATION: [u8; 1] = [0x10 | (OPERATIONAL - 11)];
        // Maintenance GPDF without extension: Channel Request (0xE3).
        const CHANNEL_REQUEST: [u8; 3] = [0x0D, 0xE3, 0x99];
        const RX_END_US: u32 = 4_000_000;

        let mut sink = centralized_coordinator();
        let response = Response {
            gpd_id: GpdId::SrcId(0),
            transmit_on_endpoint_match: false,
            temp_master_short: ROUTER.0,
            temp_master_tx_channel: TRANSMIT - 11,
            command_id: 0xF3,
            payload: &CONFIGURATION,
        };
        let mut zcl = [0u8; 64];
        zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
        let len = 3 + response.encode(&mut zcl[3..]).unwrap();
        block_on(
            sink.bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Short,
                    dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint: 242,
                    payload: &zcl[..len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        let response = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                sink.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        };
        let channel_request = McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&CHANNEL_REQUEST)
                .unwrap()
                .with_mac_sequence(7)
                .with_rx_end_us(RX_END_US),
            security_use: false,
        };

        let mut router = centralized_router();
        router.bdb.zdo_mut().nwk_mut().nib_mut().logical_channel = OPERATIONAL;
        router.mac_mut().set_timed_tx(true);
        let radio_channel = |router: &mut ZigbeeDevice<MockMac, _>| {
            let mac: &mut MockMac = router.mac_mut();
            match block_on(mac.mlme_get(PibAttribute::PhyCurrentChannel)) {
                Ok(PibValue::U8(channel)) => channel,
                other => panic!("{other:?}"),
            }
        };
        block_on(
            router
                .mac_mut()
                .mlme_set(PibAttribute::PhyCurrentChannel, PibValue::U8(OPERATIONAL)),
        )
        .unwrap();

        assert!(block_on(router.process_incoming(&response, &mut [])).is_none());
        assert_eq!(router.gp_next_wait_us(), Some(0));
        block_on(router.gp_poll());
        assert_eq!(radio_channel(&mut router), TRANSMIT);

        router.mac_mut().set_time_micros(RX_END_US + 900);
        assert!(block_on(router.process_incoming(&channel_request, &mut [])).is_none());
        let sent = router.mac().timed_tx_history();
        assert_eq!(sent.len(), 1);
        assert_eq!(&sent[0].frame[7..], &[0x0D, 0xF3, CONFIGURATION[0]]);
        assert_eq!(radio_channel(&mut router), OPERATIONAL);
    }

    /// GP Proxy Basic end to end: a sink's GP Pairing arrives over the
    /// secured NWK, a paired L3 GPDF is tunnelled as a groupcast GP
    /// Notification under the GPD alias, a replay is rejected, and the
    /// persisted Proxy Table restores the entry, its group and its counter.
    #[cfg(feature = "green-power")]
    #[test]
    fn gp_proxy_tunnels_paired_gpdf_and_restores_its_table() {
        use zigbee_aps::ApsTxOptions;
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode};
        use zigbee_gp::cluster::{Notification, Pairing, PairingSink, client_cmd, server_cmd};
        use zigbee_gp::types::{CommunicationMode, GpdId, KeyType, SecurityLevel};

        const SRC: u32 = 0x8765_4321;
        const GROUP: u16 = 0x0B84;
        const KEY: [u8; 16] = [
            0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD,
            0xCE, 0xCF,
        ];
        // GP 1.1 A.1.5.5.4: L3, shared key, frame counter 2, Off (0x20).
        const L3_GPDF: [u8; 15] = [
            0x8C, 0x18, 0x21, 0x43, 0x65, 0x87, 0x02, 0x00, 0x00, 0x00, 0x83, 0xCA, 0x43, 0x24,
            0xDD,
        ];
        const GPDF_MAC_SEQ: u8 = 0x20;

        let gpdf = || McpsDataIndication {
            src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 180,
            payload: MacFrame::from_slice(&L3_GPDF)
                .unwrap()
                .with_mac_sequence(GPDF_MAC_SEQ),
            security_use: false,
        };

        // The sink (as ZHA does) pairs the GPD for commissioned groupcast.
        let mut sink = centralized_coordinator();
        sink.bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .ieee_address = TC_IEEE;
        let pairing = Pairing {
            gpd_id: GpdId::SrcId(SRC),
            add_sink: true,
            remove_gpd: false,
            communication_mode: CommunicationMode::CommissionedGroupcast,
            gpd_fixed: false,
            mac_seq_cap: true,
            security_level: SecurityLevel::Encrypted,
            key_type: KeyType::GpdGroupKey,
            sink: PairingSink::Group(GROUP),
            device_id: Some(0x02),
            frame_counter: Some(1),
            key: Some(KEY),
            assigned_alias: None,
            groupcast_radius: None,
        };
        let mut zcl = [0u8; 64];
        zcl[..3].copy_from_slice(&[0x19, 0x42, client_cmd::PAIRING]);
        let len = 3 + pairing.encode(&mut zcl[3..]).unwrap();
        block_on(
            sink.bdb
                .zdo_mut()
                .aps_mut()
                .apsde_data_request(&ApsdeDataRequest {
                    dst_addr_mode: ApsAddressMode::Short,
                    dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                    dst_endpoint: 242,
                    profile_id: 0xA1E0,
                    cluster_id: 0x0021,
                    src_endpoint: 242,
                    payload: &zcl[..len],
                    tx_options: ApsTxOptions {
                        use_nwk_key: true,
                        ..ApsTxOptions::default()
                    },
                    radius: 0,
                    alias_src_addr: None,
                    alias_seq: None,
                }),
        )
        .unwrap();
        let pairing_frame = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
            lqi: 200,
            payload: MacFrame::from_slice(
                sink.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        };

        let mut router = centralized_router();
        assert!(block_on(router.process_incoming(&pairing_frame, &mut [])).is_none());
        assert_eq!(router.gp_proxy().entries().len(), 1);
        assert!(
            router
                .bdb
                .zdo()
                .aps()
                .group_member_endpoints(GROUP)
                .contains(&242)
        );

        // A paired GPDF is tunnelled after the tunnelling delay.
        router.mac_mut().clear_tx_history();
        assert!(block_on(router.process_incoming(&gpdf(), &mut [])).is_none());
        block_on(router.mac_mut().delay_micros(150_000));
        block_on(router.gp_poll());
        let history = router.mac().tx_history();
        assert_eq!(history.len(), 1);
        let nwk = history[0].payload.as_slice();
        // Secured NWK data frame under the GPD alias.
        assert_eq!(nwk[1] & 0x02, 0x02);
        assert_eq!(u16::from_le_bytes([nwk[4], nwk[5]]), SRC as u16);
        assert_eq!(nwk[7], GPDF_MAC_SEQ.wrapping_sub(9));

        // The sink decrypts a GP Notification for the GPD.
        let nwk_frame: heapless::Vec<u8, 128> = heapless::Vec::from_slice(nwk).unwrap();
        let indication = block_on(
            sink.bdb
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .process_incoming_nwk_frame(&nwk_frame, 200),
        );
        let Some(zigbee_nwk::nlde::NwkIndication::Owned(aps)) = indication else {
            panic!("sink must decrypt the tunnelled frame");
        };
        assert_eq!(aps.src_addr, ShortAddress(SRC as u16));
        // APS group frame: FC, group, cluster, profile, src EP, counter.
        // GP 1.1.2 A.3.6.3.3.2: the APS counter equals the alias NWK
        // sequence number.
        assert_eq!(aps.payload[8], GPDF_MAC_SEQ.wrapping_sub(9));
        let zcl = &aps.payload[9..];
        assert_eq!(zcl[2], server_cmd::NOTIFICATION);
        let decoded = Notification::decode(&zcl[3..]).unwrap();
        assert_eq!(decoded.gpd_id, GpdId::SrcId(SRC));
        assert_eq!(decoded.frame_counter, 2);
        assert_eq!(decoded.command_id, 0x20);

        // Replays are dropped, also after the duplicate window.
        router.mac_mut().clear_tx_history();
        block_on(router.mac_mut().delay_micros(3_000_000));
        assert!(block_on(router.process_incoming(&gpdf(), &mut [])).is_none());
        block_on(router.mac_mut().delay_micros(150_000));
        block_on(router.gp_poll());
        assert!(router.mac().tx_history().is_empty());

        // The table survives a reboot with its group and its frame counter.
        // An Off command is an event: its counter was written exactly, so
        // the restore floor is the counter itself (no frame accepted twice,
        // none lost).
        let mut store = crate::gp_store::RamGpProxyStore::new();
        assert!(router.save_gp_proxy_table_if_dirty(&mut store).unwrap());
        assert!(!router.save_gp_proxy_table_if_dirty(&mut store).unwrap());
        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_gp_proxy_table(&mut store).unwrap(), 1);
        assert!(rebooted.gp_proxy().entries()[0].counter_exact());
        assert_eq!(rebooted.gp_proxy().entries()[0].frame_counter, 2);
        assert!(
            rebooted
                .bdb
                .zdo()
                .aps()
                .group_member_endpoints(GROUP)
                .contains(&242)
        );
        assert!(block_on(rebooted.process_incoming(&gpdf(), &mut [])).is_none());
        block_on(rebooted.mac_mut().delay_micros(150_000));
        block_on(rebooted.gp_poll());
        assert!(rebooted.mac().tx_history().is_empty());

        // A snapshot from another network is refused.
        let mut foreign = centralized_router();
        foreign
            .bdb
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .extended_pan_id = [0x5A; 8];
        assert_eq!(
            foreign.restore_gp_proxy_table(&mut store),
            Err(crate::gp_store::GpStoreError::ForeignNetwork)
        );
        assert!(foreign.gp_proxy().entries().is_empty());
    }

    /// A joined router with an On/Off light endpoint 1, as a GP combo.
    #[cfg(feature = "green-power-sink")]
    fn gp_combo_router() -> ZigbeeDevice<MockMac, Router> {
        let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE))
            .device_type(DeviceType::Router)
            .endpoint(1, 0x0104, crate::DeviceId::ON_OFF_LIGHT, |endpoint| {
                endpoint.cluster_server(crate::ClusterId::ON_OFF)
            })
            .build_router();
        device.bdb_mut().attributes_mut().node_is_on_a_network = true;
        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.aib_mut().aps_trust_center_address = TC_IEEE;
        let nwk = aps.nwk_mut();
        nwk.set_joined(true);
        nwk.security_mut().set_network_key(NETWORK_KEY, 0);
        let nib = nwk.nib_mut();
        nib.pan_id = PAN;
        nib.network_address = ROUTER;
        nib.extended_pan_id = [0xA5; 8];
        nib.depth = 3;
        nib.set_nwk_update_id(7);
        nib.ieee_address = ROUTER_IEEE;
        nib.parent_address = ShortAddress::COORDINATOR;
        nib.security_enabled = true;
        nib.active_key_seq_number = 0;
        nib.outgoing_frame_counter_limit = 0x400;
        nib.logical_channel = 15;
        device
            .gp_sink_mut()
            .set_config(zigbee_gp::sink::SinkConfig {
                endpoint: Some(1),
                ..zigbee_gp::sink::SinkConfig::default()
            });
        device
    }

    /// Combo as its own TempMaster (`green-power-sink` +
    /// `green-power-bidirectional`): the sink hears a bidirectional GPD's
    /// Commissioning GPDF directly and answers with a GP Response appointing
    /// this node; the GPD's next rxAfterTx GPDF must get the Commissioning
    /// Reply by timed TX, also when another sink (zigpy) answers the same
    /// GPDF with a Response appointing another proxy in between.
    #[cfg(all(feature = "green-power-sink", feature = "green-power-bidirectional"))]
    #[test]
    fn gp_combo_is_its_own_temp_master_for_direct_bidirectional_commissioning() {
        use zigbee_aps::ApsTxOptions;
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode};
        use zigbee_gp::cluster::{Response, client_cmd};
        use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
        use zigbee_gp::frame::{FrameType, GpdfParams};
        use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
        use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

        const SRC: u32 = 0x6A2B_3E41;
        const KEY: [u8; 16] = [0x5D; 16];
        const RX_END_US: u32 = 4_000_000;
        let gpd = GpdId::SrcId(SRC);
        let commissioning = |mac_seq: u8| {
            let wrapped = security::wrap_key(
                &mut MockMac::new([0; 8]),
                &DEFAULT_TC_LINK_KEY,
                &gpd,
                Direction::FromGpd,
                0,
                &KEY,
            )
            .unwrap();
            let p = CommissioningPayload {
                device_id: 0x33,
                mac_seq_num_capability: false,
                rx_on_capability: true,
                pan_id_request: false,
                security_key_request: false,
                fixed_location: true,
                security: Some(CommissioningSecurity {
                    level: SecurityLevel::Encrypted,
                    key_type: KeyType::IndividualKey,
                    key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                    outgoing_counter: Some(6000),
                }),
                app_info: None,
            };
            let mut b = [0u8; 64];
            let n = p.encode(&mut b).unwrap();
            let mut raw = [0u8; 127];
            let len = security::build_gpdf(
                &mut MockMac::new([0; 8]),
                None,
                &GpdfParams {
                    frame_type: FrameType::Data,
                    auto_commissioning: false,
                    src_id: Some(SRC),
                    security_level: SecurityLevel::None,
                    individual_key: false,
                    rx_after_tx: true,
                    to_gpd: false,
                    frame_counter: 0,
                },
                mac_seq,
                0xE0,
                &b[..n],
                &mut raw,
            )
            .unwrap();
            McpsDataIndication {
                src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                lqi: 180,
                payload: MacFrame::from_slice(&raw[7..len])
                    .unwrap()
                    .with_mac_sequence(mac_seq)
                    .with_rx_end_us(RX_END_US),
                security_use: false,
            }
        };
        // zigpy's GP Response for the same GPD, appointing `temp_master`.
        let mut coordinator = centralized_coordinator();
        let mut zigpy_response =
            |temp_master: u16| {
                let response = Response {
                    gpd_id: gpd,
                    transmit_on_endpoint_match: false,
                    temp_master_short: temp_master,
                    temp_master_tx_channel: 15 - 11,
                    command_id: 0xF0,
                    payload: &[0x00],
                };
                let mut zcl = [0u8; 64];
                zcl[..3].copy_from_slice(&[0x19, 0x43, client_cmd::RESPONSE]);
                let len = 3 + response.encode(&mut zcl[3..]).unwrap();
                block_on(coordinator.bdb.zdo_mut().aps_mut().apsde_data_request(
                    &ApsdeDataRequest {
                        dst_addr_mode: ApsAddressMode::Short,
                        dst_address: ApsAddress::Short(ShortAddress(0xFFFD)),
                        dst_endpoint: 242,
                        profile_id: 0xA1E0,
                        cluster_id: 0x0021,
                        src_endpoint: 242,
                        payload: &zcl[..len],
                        tx_options: ApsTxOptions {
                            use_nwk_key: true,
                            ..ApsTxOptions::default()
                        },
                        radius: 0,
                        alias_src_addr: None,
                        alias_seq: None,
                    },
                ))
                .unwrap();
                McpsDataIndication {
                    src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
                    dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
                    lqi: 200,
                    payload: MacFrame::from_slice(
                        coordinator
                            .mac()
                            .tx_history()
                            .last()
                            .unwrap()
                            .payload
                            .as_slice(),
                    )
                    .unwrap(),
                    security_use: false,
                }
            };

        for zigpy_in_between in [None, Some(0x4A76u16), Some(ROUTER.0)] {
            let mut router = gp_combo_router();
            router.mac_mut().set_timed_tx(true);
            router.gp_sink_enter_commissioning(true).unwrap();
            block_on(router.gp_poll());
            router.mac_mut().clear_tx_history();

            // First Commissioning GPDF: nothing queued yet; the sink answers.
            router.mac_mut().set_time_micros(RX_END_US + 900);
            assert!(block_on(router.process_incoming(&commissioning(1), &mut [])).is_none());
            assert!(router.mac().timed_tx_history().is_empty());
            block_on(router.gp_poll());
            assert!(
                router.gp_proxy().bidirectional(),
                "case {zigpy_in_between:?}: the combo must be a TempMaster"
            );
            if let Some(temp_master) = zigpy_in_between {
                let response = zigpy_response(temp_master);
                block_on(router.process_incoming(&response, &mut []));
            }

            // The GPD retries; the Commissioning Reply goes out in its window,
            // before the stack decrypts anything (the sink unwraps the GPD
            // key of this Commissioning GPDF only after the TX).
            router.mac_mut().set_time_micros(RX_END_US + 900);
            let keyings = router.mac().aes_keyings();
            block_on(router.process_incoming(&commissioning(2), &mut []));
            assert!(
                router.mac().aes_keyings() > keyings,
                "the sink processes the GPDF"
            );
            let sent = router.mac().timed_tx_history();
            assert_eq!(
                sent.len(),
                1,
                "case {zigpy_in_between:?}: Commissioning Reply in the window"
            );
            assert_eq!(sent[0].at_us, RX_END_US + 20_000);
            assert_eq!(
                sent[0].aes_keyings_before, keyings,
                "case {zigpy_in_between:?}: the reply must leave before the sink's work"
            );
            let reply =
                zigbee_gp::frame::parse(&sent[0].frame[7..], sent[0].frame[2], None).unwrap();
            assert!(reply.header.to_gpd);
            assert_eq!(reply.header.gpd_id, Some(gpd));
            assert_eq!(reply.clear_command_id(), Some(0xF0));
        }
    }

    /// The Commissioning Reply is armed in the radio as soon as the sink
    /// queues it; the radio sends it gpTxOffset after the GPD's next
    /// Commissioning GPDF however late the task handles that GPDF, and the
    /// task then neither sends it again nor keeps it queued. Seen on
    /// hardware 2026-11-17: the task saw triggers 68–173 ms late.
    #[cfg(all(feature = "green-power-sink", feature = "green-power-bidirectional"))]
    #[test]
    fn gp_combo_radio_sends_the_armed_reply_however_late_the_task_is() {
        use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
        use zigbee_gp::frame::{FrameType, GpdfParams};
        use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
        use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

        const SRC: u32 = 0x6A2B_3E41;
        const KEY: [u8; 16] = [0x5D; 16];
        let gpd = GpdId::SrcId(SRC);
        // Unprotected Commissioning GPDF carrying a TC-LK-protected key, as
        // the MG22 sends it: (MAC frame, indication).
        let commissioning = |mac_seq: u8, rx_end_us: u32| {
            let wrapped = security::wrap_key(
                &mut MockMac::new([0; 8]),
                &DEFAULT_TC_LINK_KEY,
                &gpd,
                Direction::FromGpd,
                0,
                &KEY,
            )
            .unwrap();
            let p = CommissioningPayload {
                device_id: 0x33,
                mac_seq_num_capability: false,
                rx_on_capability: true,
                pan_id_request: false,
                security_key_request: false,
                fixed_location: true,
                security: Some(CommissioningSecurity {
                    level: SecurityLevel::Encrypted,
                    key_type: KeyType::IndividualKey,
                    key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                    outgoing_counter: Some(6000),
                }),
                app_info: None,
            };
            let mut b = [0u8; 64];
            let n = p.encode(&mut b).unwrap();
            let mut raw = [0u8; 127];
            let len = security::build_gpdf(
                &mut MockMac::new([0; 8]),
                None,
                &GpdfParams {
                    frame_type: FrameType::Data,
                    auto_commissioning: false,
                    src_id: Some(SRC),
                    security_level: SecurityLevel::None,
                    individual_key: false,
                    rx_after_tx: true,
                    to_gpd: false,
                    frame_counter: 0,
                },
                mac_seq,
                0xE0,
                &b[..n],
                &mut raw,
            )
            .unwrap();
            let indication = McpsDataIndication {
                src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                lqi: 180,
                payload: MacFrame::from_slice(&raw[7..len])
                    .unwrap()
                    .with_mac_sequence(mac_seq)
                    .with_rx_end_us(rx_end_us),
                security_use: false,
            };
            (
                heapless::Vec::<u8, 127>::from_slice(&raw[..len]).unwrap(),
                indication,
            )
        };

        for radio_first in [true, false] {
            let mut router = gp_combo_router();
            router.mac_mut().set_timed_tx(true);
            router.mac_mut().set_gp_reply_radio(true);
            router.gp_sink_enter_commissioning(true).unwrap();
            block_on(router.gp_poll());
            assert!(router.mac().armed_gp_reply().is_none());

            // First attempt: the sink answers; the reply is armed at once.
            router.mac_mut().set_time_micros(1_000_000);
            let (_, first) = commissioning(1, 1_000_000);
            block_on(router.process_incoming(&first, &mut []));
            block_on(router.gp_poll());
            let (armed_src, armed, offset) = router.mac().armed_gp_reply().unwrap();
            assert_eq!((armed_src, offset), (SRC, 20_000));
            let reply = zigbee_gp::frame::parse(&armed[7..], armed[2], None).unwrap();
            assert!(reply.header.to_gpd && !reply.header.rx_after_tx);
            assert_eq!(reply.header.gpd_id, Some(gpd));
            assert_eq!(reply.header.security_level, SecurityLevel::None);
            assert_eq!(reply.clear_command_id(), Some(0xF0));
            let armed = heapless::Vec::<u8, 127>::from_slice(armed).unwrap();

            // Second attempt, 500 ms later; the task sees it 150 ms late.
            let rx_end = 1_500_000;
            let (mac_frame, second) = commissioning(2, rx_end);
            router.mac_mut().set_time_micros(rx_end + 150_000);
            if radio_first {
                assert!(
                    router
                        .mac_mut()
                        .radio_receive_gp_trigger(&mac_frame, rx_end)
                );
                block_on(router.process_incoming(&second, &mut []));
            } else {
                // The task was quick; the radio still sends at the instant.
                block_on(router.process_incoming(&second, &mut []));
                assert!(
                    router
                        .mac_mut()
                        .radio_receive_gp_trigger(&mac_frame, rx_end)
                );
            }
            assert!(
                router.mac().timed_tx_history().is_empty(),
                "radio_first {radio_first}: the task must not send the reply again"
            );
            let sent = router.mac().gp_reply_history();
            assert_eq!(sent.len(), 1);
            assert_eq!(sent[0].at_us, rx_end + 20_000);
            assert_eq!(sent[0].frame, armed);

            // The sink answered the second attempt too (a GPD that missed the
            // reply retries; one that got it sends Success instead): its new
            // reply is armed, with the next MAC sequence number, and serves
            // the third attempt — again from the radio only.
            block_on(router.gp_poll());
            let (_, rearmed, _) = router.mac().armed_gp_reply().unwrap();
            assert_eq!(rearmed[2], armed[2].wrapping_add(1));
            assert_eq!(rearmed[3..], armed[3..]);
            let (mac_frame, third) = commissioning(3, 2_000_000);
            router.mac_mut().set_time_micros(2_000_900);
            block_on(router.process_incoming(&third, &mut []));
            assert!(
                router
                    .mac_mut()
                    .radio_receive_gp_trigger(&mac_frame, 2_000_000)
            );
            assert!(router.mac().timed_tx_history().is_empty());
            assert_eq!(router.mac().gp_reply_history().len(), 2);
            // Leaving the network disarms the radio.
            block_on(router.gp_poll());
            assert!(router.mac().armed_gp_reply().is_some());
            let _ = block_on(router.leave());
            block_on(router.gp_poll());
            assert!(router.mac().armed_gp_reply().is_none());
        }
    }

    /// GP Combo end to end (`green-power-sink`): sink commissioning mode,
    /// a GPD Commissioning GPDF heard directly, the Sink Table entry and GP
    /// Pairing, a secured Toggle GPDF that toggles the local On/Off cluster,
    /// a replay rejected, a GP Notification from another proxy toggling it
    /// back, that proxy's duplicate dropped, and a reboot through the GP
    /// journal that keeps the entry and its counter floor.
    #[cfg(feature = "green-power-sink")]
    #[test]
    fn gp_combo_commissions_a_switch_and_toggles_the_local_light() {
        use zigbee_aps::ApsTxOptions;
        use zigbee_aps::apsde::ApsdeDataRequest;
        use zigbee_aps::{ApsAddress, ApsAddressMode};
        use zigbee_gp::cluster::{Notification, Pairing, ProxyInfo, client_cmd, server_cmd};
        use zigbee_gp::commissioning::{CommissioningPayload, CommissioningSecurity};
        use zigbee_gp::frame::{FrameType, GpdfParams};
        use zigbee_gp::security::{self, DEFAULT_TC_LINK_KEY, Direction};
        use zigbee_gp::sink::SinkEvent;
        use zigbee_gp::types::{GpdId, KeyType, SecurityLevel, derive_alias};
        use zigbee_zcl::clusters::on_off::OnOffCluster;

        const SRC: u32 = 0x7C1D_3E41;
        const KEY: [u8; 16] = [
            0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD,
            0xCE, 0xCF,
        ];
        let gpd = GpdId::SrcId(SRC);
        let alias = derive_alias(&gpd);

        // A GPDF as the MAC hands it up: NWK bytes, MAC sequence number.
        // MockMac provides the software AES.
        let mut aes = MockMac::new([0; 8]);
        let mut gpdf = |level: SecurityLevel, counter: u32, command: u8, payload: &[u8]| {
            let mut raw = [0u8; 127];
            let n = security::build_gpdf(
                &mut aes,
                level.is_protected().then_some(&KEY),
                &GpdfParams {
                    frame_type: FrameType::Data,
                    auto_commissioning: false,
                    src_id: Some(SRC),
                    security_level: level,
                    individual_key: level.is_protected(),
                    rx_after_tx: false,
                    to_gpd: false,
                    frame_counter: counter,
                },
                counter as u8,
                command,
                payload,
                &mut raw,
            )
            .unwrap();
            McpsDataIndication {
                src_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                dst_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
                lqi: 180,
                payload: MacFrame::from_slice(&raw[7..n])
                    .unwrap()
                    .with_mac_sequence(counter as u8),
                security_use: false,
            }
        };
        let commissioning = {
            let wrapped = security::wrap_key(
                &mut MockMac::new([0; 8]),
                &DEFAULT_TC_LINK_KEY,
                &gpd,
                Direction::FromGpd,
                0,
                &KEY,
            )
            .unwrap();
            let p = CommissioningPayload {
                device_id: 0x02,
                mac_seq_num_capability: true,
                rx_on_capability: false,
                pan_id_request: false,
                security_key_request: false,
                fixed_location: true,
                security: Some(CommissioningSecurity {
                    level: SecurityLevel::Encrypted,
                    key_type: KeyType::IndividualKey,
                    key: Some((wrapped.key, Some(u32::from_le_bytes(wrapped.mic)))),
                    outgoing_counter: Some(10),
                }),
                app_info: None,
            };
            let mut b = [0u8; 64];
            let n = p.encode(&mut b).unwrap();
            gpdf(SecurityLevel::None, 1, 0xE0, &b[..n])
        };

        let mut router = gp_combo_router();
        let mut on_off = OnOffCluster::new();
        let process = |router: &mut ZigbeeDevice<MockMac, Router>,
                       on_off: &mut OnOffCluster,
                       frame: &McpsDataIndication| {
            let mut clusters = [crate::ClusterRef {
                endpoint: 1,
                cluster: on_off,
            }];
            block_on(router.process_incoming(frame, &mut clusters))
        };

        // Button: sink commissioning mode, proxies told by broadcast.
        router.gp_sink_enter_commissioning(true).unwrap();
        assert_eq!(router.gp_next_wait_us(), Some(0));
        block_on(router.gp_poll());
        assert_eq!(router.mac().tx_history().len(), 1);

        // The GPD's Commissioning GPDF, heard directly.
        router.mac_mut().clear_tx_history();
        assert!(process(&mut router, &mut on_off, &commissioning).is_none());
        let entry = &router.gp_sink().entries()[0];
        assert_eq!(entry.gpd_id, gpd);
        assert_eq!(entry.key, Some(KEY));
        assert_eq!(entry.frame_counter, 10);
        assert!(!router.gp_sink().in_commissioning_mode());
        assert!(
            router
                .bdb
                .zdo()
                .aps()
                .group_member_endpoints(alias)
                .contains(&242)
        );
        // Our proxy did not tunnel the GPDF to us (it is not in proxy
        // commissioning mode); the sink broadcasts GP Pairing, the alias
        // Device_annce and GP Proxy Commissioning Mode (exit).
        block_on(router.gp_poll());
        assert_eq!(router.mac().tx_history().len(), 3);
        assert!(router.gp_proxy().entries().is_empty());
        let mut coordinator = centralized_coordinator();
        let decrypt = |coordinator: &mut ZigbeeDevice<MockMac, Router>, nwk: &[u8]| {
            let nwk_frame: heapless::Vec<u8, 128> = heapless::Vec::from_slice(nwk).unwrap();
            match block_on(
                coordinator
                    .bdb
                    .zdo_mut()
                    .aps_mut()
                    .nwk_mut()
                    .process_incoming_nwk_frame(&nwk_frame, 200),
            ) {
                Some(zigbee_nwk::nlde::NwkIndication::Owned(aps)) => aps,
                other => panic!("undecodable frame {other:?}"),
            }
        };
        let pairing = decrypt(
            &mut coordinator,
            router.mac().tx_history()[0].payload.as_slice(),
        );
        // APS data broadcast to endpoint 242: FC, dst EP, cluster, profile,
        // src EP, counter; then ZCL server → client.
        let zcl = &pairing.payload[8..];
        assert_eq!(zcl[0] & 0x08, 0x08);
        assert_eq!(zcl[2], client_cmd::PAIRING);
        let p = Pairing::decode(&zcl[3..]).unwrap();
        assert_eq!(p.gpd_id, gpd);
        assert!(p.add_sink);
        assert_eq!(p.key, Some(KEY));
        let mut commissioned = false;
        while let Some(event) = router.gp_sink_take_event() {
            commissioned |= matches!(event, SinkEvent::Commissioned { .. });
        }
        assert!(commissioned);

        // A secured Toggle switches the local light on.
        assert!(!on_off.is_on());
        let toggle = gpdf(SecurityLevel::Encrypted, 11, 0x22, &[]);
        let event = process(&mut router, &mut on_off, &toggle);
        assert!(on_off.is_on());
        assert!(matches!(
            event,
            Some(crate::event_loop::StackEvent::CommandReceived {
                endpoint: 1,
                source_endpoint: 242,
                command_id: 0x02,
                ..
            })
        ));
        // No ZCL response to the locally delivered command goes on air.
        router.mac_mut().clear_tx_history();
        block_on(router.gp_poll());
        assert!(router.mac().tx_history().is_empty());
        // The repeated copy and a later replay are rejected.
        assert!(process(&mut router, &mut on_off, &toggle).is_none());
        block_on(router.mac_mut().delay_micros(3_000_000));
        assert!(process(&mut router, &mut on_off, &toggle).is_none());
        assert!(on_off.is_on());

        // Another proxy tunnels the next Toggle as a groupcast GP
        // Notification to the derived group.
        let notification = Notification {
            gpd_id: gpd,
            also_unicast: false,
            also_derived_group: true,
            also_commissioned_group: false,
            security_level: SecurityLevel::Encrypted,
            key_type: KeyType::IndividualKey,
            rx_after_tx: false,
            tx_queue_full: false,
            bidirectional_cap: false,
            frame_counter: 12,
            command_id: 0x22,
            payload: Some(&[]),
            proxy_info: ProxyInfo::None,
        };
        let mut zcl = [0u8; 64];
        zcl[..3].copy_from_slice(&[0x11, 0x21, server_cmd::NOTIFICATION]);
        let len = 3 + notification.encode(&mut zcl[3..]).unwrap();
        let mut tunnel =
            || {
                block_on(coordinator.bdb.zdo_mut().aps_mut().apsde_data_request(
                    &ApsdeDataRequest {
                        dst_addr_mode: ApsAddressMode::Group,
                        dst_address: ApsAddress::Group(alias),
                        dst_endpoint: 242,
                        profile_id: 0xA1E0,
                        cluster_id: 0x0021,
                        src_endpoint: 242,
                        payload: &zcl[..len],
                        tx_options: ApsTxOptions {
                            use_nwk_key: true,
                            ..ApsTxOptions::default()
                        },
                        radius: 0,
                        alias_src_addr: None,
                        alias_seq: None,
                    },
                ))
                .unwrap();
                McpsDataIndication {
                    src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
                    dst_address: MacAddress::Short(PAN, ShortAddress(0xFFFF)),
                    lqi: 200,
                    payload: MacFrame::from_slice(
                        coordinator
                            .mac()
                            .tx_history()
                            .last()
                            .unwrap()
                            .payload
                            .as_slice(),
                    )
                    .unwrap(),
                    security_use: false,
                }
            };
        let first = tunnel();
        assert!(process(&mut router, &mut on_off, &first).is_some());
        assert!(!on_off.is_on());
        // The same GPDF tunnelled again (another copy) is dropped.
        let second = tunnel();
        process(&mut router, &mut on_off, &second);
        assert!(!on_off.is_on());
        assert_eq!(router.gp_sink().entries()[0].frame_counter, 12);

        // The Sink Table survives a reboot through the GP journal. Toggles
        // are events: their counter is written exactly (the full record,
        // then a counter record re-asserting the exact mode), so the first
        // press after a reboot is accepted.
        let mut journal = crate::gp_store::GpProxyJournal::<_, 4096>::new(
            crate::gp_store::tests::MockFlash::new(),
            0,
            4096,
        );
        assert!(router.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
        let mut rebooted = gp_combo_router();
        assert_eq!(rebooted.restore_gp_proxy_table(&mut journal).unwrap(), 1);
        let restored = &rebooted.gp_sink().entries()[0];
        assert_eq!(restored.key, Some(KEY));
        assert!(restored.counter_exact());
        assert_eq!(restored.frame_counter, 12);
        assert!(
            rebooted
                .bdb
                .zdo()
                .aps()
                .group_member_endpoints(alias)
                .contains(&242)
        );
        let mut light = OnOffCluster::new();
        assert!(process(&mut rebooted, &mut light, &toggle).is_none());
        assert!(!light.is_on());
        // The very next press is accepted and journalled (a compact counter
        // record); a second reboot keeps it exactly.
        let fresh = gpdf(SecurityLevel::Encrypted, 13, 0x22, &[]);
        assert!(process(&mut rebooted, &mut light, &fresh).is_some());
        assert!(light.is_on());
        assert!(rebooted.save_gp_proxy_table_if_dirty(&mut journal).unwrap());
        let mut again = gp_combo_router();
        assert_eq!(again.restore_gp_proxy_table(&mut journal).unwrap(), 1);
        assert_eq!(again.gp_sink().entries()[0].frame_counter, 13);
        assert!(process(&mut again, &mut light, &fresh).is_none());
    }

    #[test]
    fn remote_key_descriptor_controls_durable_fanout_after_restart() {
        for (destination, forward) in [(ROUTER_IEEE, false), ([0xFF; 8], true)] {
            let mut device = centralized_router();
            let child = authorized_sleepy_child(&mut device);
            let mut children = crate::child_store::RamChildTableStore::new();
            device.save_child_table(&mut children).unwrap();
            let mut store = forwarding_store(&mut device);
            let incoming = remote_network_key_update(destination);
            block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store))
                .unwrap();
            let snapshot = store.load().unwrap().unwrap();
            assert!(snapshot.staged_network_key_present);
            assert_eq!(snapshot.network_key_forwarding_pending, forward);
            let mut rebooted = centralized_router();
            assert!(rebooted.restore_security_state(&mut store).unwrap());
            rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
            rebooted.restore_child_table(&mut children).unwrap();
            block_on(rebooted.service_parent_commands());
            let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
            assert_eq!(
                rebooted
                    .bdb
                    .zdo()
                    .nwk()
                    .has_pending_indirect_kind(child, kind),
                forward
            );
            rebooted
                .mac_mut()
                .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
            block_on(rebooted.service_parent_commands());
            assert_eq!(rebooted.mac().tx_history().len(), usize::from(forward));
        }
    }

    #[test]
    fn fanout_profile_policy_expires_before_poll_and_survives_clock_wrap() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        assert!(
            device
                .set_network_key_forwarding_max_poll_interval_us(0)
                .is_err()
        );
        assert!(
            device
                .set_network_key_forwarding_max_poll_interval_us(u32::MAX)
                .is_err()
        );
        device
            .set_network_key_forwarding_max_poll_interval_us(1_000)
            .unwrap();
        assert_eq!(device.network_key_forwarding_window_us(), 2_000);
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            u32::MAX - 1_000,
        ));
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        device.begin_network_key_forwarding(&mut store).unwrap();
        assert!(
            device
                .set_network_key_forwarding_max_poll_interval_us(2_000)
                .is_err()
        );
        block_on(device.service_parent_commands());
        assert!(device.bdb.zdo().nwk().indirect_queue().has_pending(child));
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            1_999,
        ));
        assert!(!device.network_key_distribution_window_complete(1));
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            1,
        ));
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(device.service_parent_commands());
        assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
        assert!(
            device.mac().tx_history().is_empty(),
            "expired key must not be delivered to a polling child"
        );
        block_on(zigbee_mac::PlatformServices::delay_micros(
            device.mac_mut(),
            u32::MAX - 1_999,
        ));
        block_on(device.service_parent_commands());
        assert!(
            device.network_key_distribution_window_complete(1),
            "expiry must latch across a full clock wrap"
        );
        assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
        assert!(core::mem::size_of::<super::ParentNetworkKeyForwarding>() <= 36);
    }

    #[test]
    fn fanout_activation_and_reboot_keep_previous_key_receive_only() {
        let mut device = centralized_coordinator();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        assert!(
            device
                .bdb
                .zdo_mut()
                .nwk_mut()
                .security_mut()
                .stage_network_key([0x66; 16], 1)
        );
        device.begin_network_key_forwarding(&mut store).unwrap();
        block_on(device.service_parent_commands());
        {
            let nwk = device.bdb.zdo_mut().nwk_mut();
            assert!(nwk.security_mut().activate_network_key(1));
            nwk.nib_mut().active_key_seq_number = 1;
        }
        device.refresh_security_state(&mut store).unwrap();
        let snapshot = store.load().unwrap().unwrap();
        assert!(snapshot.secondary_network_key_is_previous);
        assert!(snapshot.network_key_forwarding_pending);
        assert_eq!(snapshot.staged_network_key, NETWORK_KEY);

        // Deliver the already queued old-key ciphertext after activation; NWK
        // must rebuild under the new active key, not transmit the previous key.
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(device.service_parent_commands());
        assert_eq!(device.mac().tx_history().len(), 1);
        let tx = device.mac().tx_history()[0].payload.as_slice();
        let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
        let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
        assert_eq!(aux.key_seq_number, 1);

        let mut rebooted = centralized_coordinator();
        rebooted.restore_security_state(&mut store).unwrap();
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        block_on(rebooted.service_parent_commands());
        assert!(
            rebooted.bdb.zdo().nwk().has_pending_indirect_kind(
                child,
                zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1)
            )
        );
        assert!(
            !rebooted.bdb.zdo().nwk().has_pending_indirect_kind(
                child,
                zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(0)
            )
        );
    }

    #[test]
    fn parent_poll_cannot_bypass_a_failed_activation_snapshot() {
        // NWK replay floors are RAM-only, so the activation snapshot is the
        // only durable checkpoint that can fail on this path.
        let mut device = centralized_router();
        let child = authorized_sleepy_child(&mut device);
        let mut children = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut children).unwrap();
        let mut store = forwarding_store(&mut device);
        let incoming = remote_network_key_update([0xFF; 8]);
        block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store))
            .unwrap();
        block_on(device.service_parent_commands());
        let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
        assert!(
            device
                .bdb
                .zdo()
                .nwk()
                .has_pending_indirect_kind(child, kind)
        );

        // The initial broadcast was legitimately relayed under the old key.
        device.mac_mut().clear_tx_history();

        // An authenticated frame under the staged key implicitly activates
        // it. The unknown APS command has no unrelated application effect.
        let mut tc = centralized_coordinator();
        {
            let nwk = tc.bdb.zdo_mut().nwk_mut();
            nwk.security_mut().set_network_key([0x66; 16], 1);
            nwk.nib_mut().active_key_seq_number = 1;
            nwk.nib_mut().ieee_address = TC_IEEE;
            nwk.update_neighbor_address(ROUTER, ROUTER_IEEE);
            block_on(nwk.nlde_data_request(ROUTER, 5, &[1, 51, 0xFF], true, false)).unwrap();
        }
        let incoming = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ROUTER),
            lqi: 200,
            payload: MacFrame::from_slice(tc.mac().tx_history().last().unwrap().payload.as_slice())
                .unwrap(),
            security_use: false,
        };
        store.fail_snapshot = true;
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store,)),
            Err(super::SecurityStoreError::Hardware)
        ));
        assert_eq!(device.bdb.zdo().nwk().nib().active_key_seq_number, 1);
        assert_eq!(store.load().unwrap().unwrap().key_sequence, 0);
        let counter = device.bdb.zdo().nwk().nib().outgoing_frame_counter;

        // Neither retrying a failed checkpoint nor using a store-free
        // parent loop may clear the pending receive-activation fence.
        for retry_checkpoint in [false, true] {
            if retry_checkpoint {
                store.fail_snapshot = false;
                device.refresh_security_state(&mut store).unwrap();
            }
            device
                .mac_mut()
                .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
            assert_eq!(block_on(device.service_parent_commands()).failures, 1);
            assert!(device.mac().tx_history().is_empty());
            assert!(
                device
                    .bdb
                    .zdo()
                    .nwk()
                    .has_pending_indirect_kind(child, kind)
            );
            assert_eq!(device.bdb.zdo().nwk().nib().outgoing_frame_counter, counter);
        }

        // Reboot uses the committed active key, durable child membership
        // and a new counter range, never the queued old-key ciphertext.
        let reserved_floor = store.load().unwrap().unwrap().global_counter_limit;
        let mut rebooted = centralized_router();
        rebooted.restore_security_state(&mut store).unwrap();
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        rebooted.restore_child_table(&mut children).unwrap();
        rebooted.refresh_security_state(&mut store).unwrap();
        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        assert_eq!(block_on(rebooted.service_parent_commands()).failures, 0);
        assert_eq!(rebooted.mac().tx_history().len(), 1);
        let tx = rebooted.mac().tx_history()[0].payload.as_slice();
        let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(tx).unwrap();
        let (aux, _) = zigbee_nwk::security::NwkSecurityHeader::parse(&tx[header_len..]).unwrap();
        assert_eq!(aux.key_seq_number, 1);
        assert!(aux.frame_counter >= reserved_floor);
    }

    #[test]
    fn high_security_transport_stops_fanout_durably_without_installing_unsupported_key() {
        let mut device = centralized_router();
        let child = authorized_sleepy_child(&mut device);
        let mut store = forwarding_store(&mut device);
        let incoming = remote_network_key_update([0xFF; 8]);
        block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store))
            .unwrap();
        block_on(device.service_parent_commands());
        assert!(device.bdb.zdo().nwk().indirect_queue().has_pending(child));

        let mut tc = centralized_coordinator();
        tc.bdb.zdo_mut().nwk_mut().nib_mut().ieee_address = TC_IEEE;
        tc.bdb.zdo_mut().nwk_mut().nib_mut().outgoing_frame_counter = 50;
        tc.bdb
            .zdo_mut()
            .nwk_mut()
            .update_neighbor_address(ROUTER, ROUTER_IEEE);
        let mut frame = [0; 37];
        frame[0] = 1; // APS command, no ACK and no APS encryption
        frame[1] = 50;
        frame[2] = 5; // Transport-Key
        frame[3] = 5; // Unsupported legacy high-security Network Key
        frame[4..20].fill(0x77);
        frame[20] = 2;
        frame[29..37].copy_from_slice(&TC_IEEE);
        block_on(
            tc.bdb
                .zdo_mut()
                .nwk_mut()
                .nlde_data_request(ROUTER, 5, &frame, true, false),
        )
        .unwrap();
        let incoming = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ROUTER),
            lqi: 200,
            payload: zigbee_mac::MacFrame::from_slice(
                tc.mac().tx_history().last().unwrap().payload.as_slice(),
            )
            .unwrap(),
            security_use: false,
        };
        store.fail_snapshot = true;
        assert!(matches!(
            block_on(device.process_incoming_with_security_store(&incoming, &mut [], &mut store)),
            Err(super::SecurityStoreError::Hardware)
        ));
        // Even a failed supersession checkpoint must stop the live old queue.
        block_on(device.service_parent_commands());
        assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));
        store.fail_snapshot = false;
        device.refresh_security_state(&mut store).unwrap();
        assert!(
            !store
                .load()
                .unwrap()
                .unwrap()
                .network_key_forwarding_pending
        );
        assert!(device.bdb.zdo().nwk().security().key_by_seq(2).is_none());
        let mut rebooted = centralized_router();
        rebooted.restore_security_state(&mut store).unwrap();
        rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
        assert!(!rebooted.network_key_distribution_window_complete(1));
        assert!(!rebooted.prune_network_key_forwarding());
    }

    #[test]
    fn remote_parent_key_snapshot_precedes_aps_replay_and_reboot_recovers_fanout() {
        for fail_snapshot in [true, false] {
            let mut device = centralized_router();
            let child = authorized_sleepy_child(&mut device);
            let mut children = crate::child_store::RamChildTableStore::new();
            device.save_child_table(&mut children).unwrap();
            let mut store = forwarding_store(&mut device);
            store.fail_snapshot = fail_snapshot;
            store.fail_aps_replay = !fail_snapshot;
            // NWK unicast with a zero descriptor is intentionally distinct
            // from router-addressed unicast. Keep APS encryption here to
            // exercise the key/intent-before-APS-replay crash boundary.
            let incoming = remote_network_key_update([0; 8]);
            assert!(matches!(
                block_on(device.process_incoming_with_security_store(
                    &incoming,
                    &mut [],
                    &mut store,
                )),
                Err(super::SecurityStoreError::Hardware)
            ));
            assert_eq!(store.aps_replay_attempts, usize::from(!fail_snapshot));
            assert_eq!(
                store
                    .inner
                    .load()
                    .unwrap()
                    .unwrap()
                    .staged_network_key_present,
                !fail_snapshot
            );
            assert!(device.mac().tx_history().is_empty());
            assert!(!device.bdb.zdo().nwk().indirect_queue().has_pending(child));

            store.fail_snapshot = false;
            store.fail_aps_replay = false;
            let mut rebooted = centralized_router();
            assert!(rebooted.restore_security_state(&mut store).unwrap());
            rebooted.bdb.zdo_mut().nwk_mut().set_joined(true);
            rebooted.restore_child_table(&mut children).unwrap();
            block_on(rebooted.service_parent_commands());
            let kind = zigbee_nwk::IndirectFrameKind::NetworkKeyUpdate(1);
            assert_eq!(
                rebooted
                    .bdb
                    .zdo()
                    .nwk()
                    .has_pending_indirect_kind(child, kind),
                !fail_snapshot,
                "a durable key alone recovers forwarding even if its APS replay append failed"
            );
            if !fail_snapshot {
                rebooted
                    .mac_mut()
                    .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
                block_on(rebooted.service_parent_commands());
                assert!(
                    !rebooted
                        .bdb
                        .zdo()
                        .nwk()
                        .has_pending_indirect_kind(child, kind)
                );
                assert_eq!(rebooted.mac().tx_history().len(), 1);
            }
        }
    }

    fn beacon_request() -> MacCommandEvent {
        MacCommandEvent::BeaconRequest(MlmeBeaconRequestIndication {
            destination_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 200,
            security_use: false,
        })
    }

    /// A joined forwarding-only [`RelayRouter`], mirroring [`router`] but
    /// retaining no child lifecycle state. MockMac supplies the parent MAC
    /// capability required for Router advertising.
    fn relay() -> ZigbeeDevice<MockMac, super::role::RelayRouter> {
        let mut device = ZigbeeDevice::builder(MockMac::new(ROUTER_IEEE)).build_relay();
        device.bdb_mut().attributes_mut().node_is_on_a_network = true;
        {
            let aps = device.bdb_mut().zdo_mut().aps_mut();
            aps.aib_mut().aps_trust_center_address = [0xFF; 8];
            let nwk = aps.nwk_mut();
            nwk.set_joined(true);
            let nib = nwk.nib_mut();
            nib.pan_id = PAN;
            nib.network_address = ROUTER;
            nib.extended_pan_id = [0xA5; 8];
            nib.depth = 3;
            // A router on a network holds an authoritative update state.
            nib.set_nwk_update_id(7);
        }
        device
    }

    #[test]
    fn a_joined_relay_tick_runs_routing_but_not_parent_maintenance() {
        // A relay routes (permit-join expiry / router maintenance run) but is
        // not a parent: it never services MAC parent commands, ages children,
        // or sends a Parent Announce. This is the routing/parent split enforced
        // by the typed role rather than the `router` feature alone.
        let mut relay = relay();
        {
            let nib = relay.bdb_mut().zdo_mut().aps_mut().nwk_mut().nib_mut();
            nib.permit_joining = true;
            nib.permit_joining_duration = 1;
        }
        relay.mac_mut().enqueue_command_event(beacon_request());
        // A relay's role state is the zero-sized `NonParentState`, and the
        // Parent Announce schedule/transmit helpers are bounded on
        // `ParentRole`, so the type system already forbids a relay from ever
        // scheduling (or servicing) a Parent Announce.
        relay.mac_mut().clear_tx_history();

        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(relay.tick(1, &mut clusters));

        // Routing maintenance ran: the finite permit window expired.
        assert!(
            !relay.bdb().zdo().aps().nwk().nib().permit_joining,
            "a relay runs permit-join expiry (routing maintenance)"
        );
        // Parent-command servicing did NOT run: the queued beacon request is
        // left untouched (no beacon response emitted).
        assert!(
            relay.mac().beacon_responses().is_empty(),
            "a relay never services MAC parent commands"
        );
        // No parent broadcast (Parent Announce) went out on the tick.
        assert!(
            relay.mac().tx_history().is_empty(),
            "a relay emits no parent broadcast on the tick"
        );
    }

    fn association_request(ieee: IeeeAddress, capability_info: CapabilityInfo) -> MacCommandEvent {
        MacCommandEvent::AssociationRequest(MlmeAssociateIndication {
            device_address: ieee,
            coordinator_address: MacAddress::Short(PAN, ROUTER),
            capability_info,
            lqi: 180,
            security_use: false,
        })
    }

    fn sleepy_child_capabilities() -> CapabilityInfo {
        CapabilityInfo {
            device_type_ffd: false,
            mains_powered: false,
            rx_on_when_idle: false,
            security_capable: true,
            allocate_address: true,
        }
    }

    fn orphan_notification(orphan: IeeeAddress) -> MacCommandEvent {
        MacCommandEvent::OrphanNotification(zigbee_mac::MlmeOrphanIndication {
            orphan_address: orphan,
            destination_address: MacAddress::Short(PanId(0xFFFF), ShortAddress(0xFFFF)),
            lqi: 160,
            security_use: false,
        })
    }

    fn data_request(source_address: MacAddress) -> MacCommandEvent {
        MacCommandEvent::DataRequest(MlmeDataRequestIndication {
            source_address,
            destination_address: MacAddress::Short(PAN, ROUTER),
            lqi: 170,
            security_use: false,
            acked_without_frame_pending: false,
            ack_frame_pending: None,
        })
    }

    fn open_for_joining(device: &mut ZigbeeDevice<MockMac, Router>, duration: u8) {
        block_on(device.permit_joining(duration)).unwrap();
    }

    fn associate_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>) -> ShortAddress {
        open_for_joining(device, 0xFF);
        device
            .mac_mut()
            .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
        assert_eq!(block_on(device.service_parent_commands()).processed, 2);
        let response = device.mac().association_responses().last().unwrap();
        assert_eq!(response.status, AssociationStatus::Success);
        response.short_address
    }

    #[test]
    fn beacon_uses_nib_capacity_and_join_state() {
        let mut device = router();
        {
            let nib = device.bdb_mut().zdo_mut().aps_mut().nwk_mut().nib_mut();
            nib.max_routers = 0;
            nib.max_children = 1;
        }
        open_for_joining(&mut device, 0xFF);
        device.mac_mut().enqueue_command_event(beacon_request());
        assert_eq!(block_on(device.service_parent_commands()).processed, 1);

        let response = &device.mac().beacon_responses()[0];
        let beacon = parse_zigbee_beacon(response.beacon_payload.as_slice());
        assert_eq!(beacon.protocol_id, 0);
        assert_eq!(beacon.stack_profile, 2);
        assert_eq!(beacon.protocol_version, 2);
        assert!(!beacon.router_capacity);
        assert!(beacon.end_device_capacity);
        assert_eq!(beacon.device_depth, 3);
        assert_eq!(beacon.extended_pan_id, [0xA5; 8]);
        assert_eq!(beacon.tx_offset, [0xFF; 3]);
        assert_eq!(beacon.update_id, 7);
        assert!(response.association_permit);

        let _ = associate_sleepy_child(&mut device);
        device.mac_mut().enqueue_command_event(beacon_request());
        block_on(device.service_parent_commands());
        let full = device.mac().beacon_responses().last().unwrap();
        let full_payload = parse_zigbee_beacon(full.beacon_payload.as_slice());
        assert!(!full_payload.end_device_capacity);
        assert!(!full.association_permit);
    }

    #[test]
    fn association_is_accepted_or_denied_by_policy_and_capacity() {
        let mut accepted = router();
        let short = associate_sleepy_child(&mut accepted);
        assert_ne!(short, ShortAddress(0xFFFF));
        assert_eq!(
            accepted
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE),
            Some(short)
        );

        let mut closed = router();
        closed
            .mac_mut()
            .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
        block_on(closed.service_parent_commands());
        assert_eq!(
            closed.mac().association_responses()[0].status,
            AssociationStatus::PanAccessDenied
        );

        let mut full = router();
        full.bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .max_children = 0;
        open_for_joining(&mut full, 0xFF);
        full.mac_mut()
            .enqueue_command_event(association_request(CHILD_IEEE, sleepy_child_capabilities()));
        block_on(full.service_parent_commands());
        assert_eq!(
            full.mac().association_responses()[0].status,
            AssociationStatus::PanAtCapacity
        );

        let mut invalid = router();
        open_for_joining(&mut invalid, 0xFF);
        let mut capabilities = sleepy_child_capabilities();
        capabilities.allocate_address = false;
        invalid
            .mac_mut()
            .enqueue_command_event(association_request(CHILD_IEEE, capabilities));
        block_on(invalid.service_parent_commands());
        assert_eq!(
            invalid.mac().association_responses()[0].status,
            AssociationStatus::PanAccessDenied
        );
    }

    #[test]
    fn tick_expires_finite_permit_but_not_indefinite_permit() {
        let mut finite = router();
        open_for_joining(&mut finite, 2);
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(finite.tick(1, &mut clusters));
        assert!(finite.mac().association_permit());
        block_on(finite.tick(1, &mut clusters));
        assert!(!finite.mac().association_permit());
        assert!(!finite.bdb().zdo().aps().nwk().nib().permit_joining);

        let mut indefinite = router();
        open_for_joining(&mut indefinite, 0xFF);
        block_on(indefinite.tick(u16::MAX, &mut clusters));
        assert!(indefinite.mac().association_permit());
        assert_eq!(
            indefinite
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .nib()
                .permit_joining_duration,
            0xFF
        );
    }

    #[test]
    fn child_poll_sends_one_frame_and_tracks_remaining_pending_data() {
        let mut device = router();
        let child = associate_sleepy_child(&mut device);
        {
            let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
            // Queue real NWK frames: the poll path now validates/refreshes
            // queued security instead of blindly transmitting arbitrary bytes.
            block_on(nwk.nlde_data_request(child, 1, &[1, 2], false, false)).unwrap();
            block_on(nwk.nlde_data_request(child, 1, &[3, 4], false, false)).unwrap();
        }
        device.mac_mut().clear_tx_history();
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(device.service_parent_commands());

        assert_eq!(device.mac().tx_history().len(), 1);
        assert!(device.mac().tx_history()[0].indirect);
        let first = device.mac().tx_history()[0].payload.as_slice();
        let (_, header_len) = zigbee_nwk::frames::NwkHeader::parse(first).unwrap();
        assert_eq!(&first[header_len..], &[1, 2]);
        assert_eq!(
            device.mac().indirect_pending_history().last(),
            Some(&(MacAddress::Short(PAN, child), true))
        );

        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(device.service_parent_commands());
        assert_eq!(device.mac().tx_history().len(), 2);
        assert_eq!(
            device.mac().indirect_pending_history().last(),
            Some(&(MacAddress::Short(PAN, child), false))
        );
    }

    #[test]
    fn unknown_and_extended_polls_do_not_dequeue_nwk_indirect_data() {
        let mut device = router();
        let child = associate_sleepy_child(&mut device);
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .enqueue_indirect_for_child(child, &[9])
            .unwrap();
        device.mac_mut().clear_tx_history();
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, ShortAddress(0x7788))));
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Extended(PAN, CHILD_IEEE)));
        block_on(device.service_parent_commands());
        assert!(device.mac().tx_history().is_empty());
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(child)
        );
    }

    #[test]
    fn expired_indirect_transaction_clears_frame_pending() {
        let mut device = router();
        let child = associate_sleepy_child(&mut device);
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .enqueue_indirect_for_child(child, &[9])
            .unwrap();
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(device.tick(8, &mut clusters));

        assert!(
            !device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(child)
        );
        assert_eq!(
            device.mac().indirect_pending_history().last(),
            Some(&(MacAddress::Short(PAN, child), false))
        );
    }

    #[test]
    fn command_drain_is_bounded_to_four_events() {
        let mut device = router();
        for _ in 0..5 {
            device.mac_mut().enqueue_command_event(beacon_request());
        }
        let first = block_on(device.service_parent_commands());
        assert_eq!(first.processed, 4);
        assert_eq!(device.mac().beacon_responses().len(), 4);
        let second = block_on(device.service_parent_commands());
        assert_eq!(second.processed, 1);
        assert_eq!(device.mac().beacon_responses().len(), 5);
    }

    #[test]
    fn update_device_waits_for_association_response_delivery() {
        let mut device = centralized_router();
        open_for_joining(&mut device, 0xFF);

        block_on(
            device.handle_parent_command(association_request(
                CHILD_IEEE,
                sleepy_child_capabilities(),
            )),
        )
        .unwrap();
        let response = device.mac().association_responses()[0].clone();
        assert!(
            device.mac().tx_history().is_empty(),
            "queueing the Association Response must not notify the Trust Center"
        );
        assert!(
            !device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .child_is_authorized(&CHILD_IEEE)
        );

        let step = block_on(device.service_parent_commands());
        assert_eq!(step.processed, 1);
        assert_eq!(step.failures, 0);
        assert_eq!(
            device.mac().tx_history().len(),
            2,
            "the global TC key produces encrypted and NWK-only Update-Device copies"
        );
        assert_eq!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE),
            Some(response.short_address)
        );
    }

    #[test]
    fn coordinator_admits_its_child_without_sending_update_device_to_itself() {
        let mut device = centralized_coordinator();
        open_for_joining(&mut device, 0xFF);

        block_on(
            device.handle_parent_command(association_request(
                CHILD_IEEE,
                sleepy_child_capabilities(),
            )),
        )
        .unwrap();
        let response = device.mac().association_responses()[0].clone();
        let step = block_on(device.service_parent_commands());

        assert_eq!(step.failures, 0);
        assert!(
            device.mac().tx_history().is_empty(),
            "the local Trust Center must not send Update-Device to itself"
        );
        assert_eq!(
            device.take_pending_security_indication(),
            Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(
                zigbee_aps::apsme::ApsmeUpdateDeviceIndication {
                    source_address: ROUTER_IEEE,
                    device_address: CHILD_IEEE,
                    device_short_address: response.short_address,
                    status: zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
                }
            ))
        );
    }

    #[test]
    fn failed_association_response_delivery_rolls_back_a_provisional_child() {
        let mut device = centralized_router();
        open_for_joining(&mut device, 0xFF);
        block_on(
            device.handle_parent_command(association_request(
                CHILD_IEEE,
                sleepy_child_capabilities(),
            )),
        )
        .unwrap();
        let response = device.mac().association_responses()[0].clone();

        assert_eq!(
            block_on(
                device.handle_parent_command(MacCommandEvent::AssociationResponseDelivery(
                    MlmeAssociateResponseDelivery {
                        device_address: CHILD_IEEE,
                        short_address: response.short_address,
                        status: AssociationStatus::Success,
                        result: Err(MacError::NoAck),
                    },
                ),)
            ),
            Err(MacError::NoAck)
        );
        assert_eq!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE),
            None
        );
    }

    #[test]
    fn sleepy_rejoin_notifies_the_trust_center_only_after_the_response_poll() {
        let mut device = centralized_router();
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .permit_joining = true;
        let old_address = ShortAddress(0x3344);

        block_on(device.handle_child_rejoin_request(
            old_address,
            CHILD_IEEE,
            sleepy_child_capabilities().to_byte(),
            false,
        ));
        assert!(device.mac().tx_history().is_empty());
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(old_address)
        );
        assert_eq!(device.pending_child_update_count(), 1);

        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, old_address)));
        let step = block_on(device.service_parent_commands());
        assert_eq!(step.processed, 1);
        assert_eq!(step.failures, 0);
        assert_eq!(device.pending_child_update_count(), 0);
        let history = device.mac().tx_history();
        assert_eq!(history.len(), 3);
        assert!(history[0].indirect);
        let response = history[0].payload.as_slice();
        let (header, consumed) = zigbee_nwk::frames::NwkHeader::parse(response).unwrap();
        assert_eq!(header.dst_addr, old_address);
        assert!(!header.frame_control.security);
        assert_eq!(
            &response[consumed..],
            &[
                zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
                old_address.0 as u8,
                (old_address.0 >> 8) as u8,
                0,
            ]
        );
    }

    #[test]
    fn distributed_security_rejects_an_unsecured_trust_center_rejoin() {
        let mut device = router();
        let old_address = ShortAddress(0x4455);
        let mut capability = sleepy_child_capabilities();
        capability.rx_on_when_idle = true;

        block_on(device.handle_child_rejoin_request(
            old_address,
            CHILD_IEEE,
            capability.to_byte(),
            false,
        ));

        assert_eq!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE),
            None
        );
        let history = device.mac().tx_history();
        assert_eq!(history.len(), 1);
        let response = history[0].payload.as_slice();
        let (_, consumed) = zigbee_nwk::frames::NwkHeader::parse(response).unwrap();
        assert_eq!(
            &response[consumed..],
            &[
                zigbee_nwk::frames::NwkCommandId::RejoinResponse as u8,
                0xFF,
                0xFF,
                0x02,
            ]
        );
    }

    #[test]
    fn distributed_parent_transports_the_network_key_after_association() {
        let mut device = router();
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .security_mut()
            .set_distributed_security_link_key(
                zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
            );
        {
            let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
            nwk.security_mut().set_network_key(NETWORK_KEY, 0);
            let nib = nwk.nib_mut();
            nib.ieee_address = ROUTER_IEEE;
            nib.security_enabled = true;
            nib.active_key_seq_number = 0;
            nib.outgoing_frame_counter_limit = 0x400;
        }
        open_for_joining(&mut device, 0xFF);
        let mut capability = sleepy_child_capabilities();
        capability.rx_on_when_idle = true;
        device
            .mac_mut()
            .enqueue_command_event(association_request(CHILD_IEEE, capability));

        let step = block_on(device.service_parent_commands());
        assert_eq!(step.processed, 2);
        assert_eq!(step.failures, 0);
        let record = device
            .mac()
            .tx_history()
            .last()
            .expect("distributed Transport-Key is transmitted");
        let on_air = record.payload.as_slice();
        let (nwk_header, nwk_len) = zigbee_nwk::frames::NwkHeader::parse(on_air).unwrap();
        assert!(!nwk_header.frame_control.security);

        let aps_frame = &on_air[nwk_len..];
        let (aps_header, aps_len) = zigbee_aps::frames::ApsHeader::parse(aps_frame).unwrap();
        assert!(aps_header.frame_control.security);
        let (security_header, security_len) =
            zigbee_aps::security::ApsSecurityHeader::parse(&aps_frame[aps_len..]).unwrap();
        assert_eq!(security_header.source_address, Some(ROUTER_IEEE));
        let aad_len = aps_len + security_len;
        let mut aad = [0u8; 32];
        aad[..aad_len].copy_from_slice(&aps_frame[..aad_len]);
        aad[aps_len] = (aad[aps_len] & !0x07) | zigbee_aps::security::SEC_LEVEL_ENC_MIC_32;
        let transport_key = zigbee_aps::security::derive_key_transport_key(
            &zigbee_aps::security::DISTRIBUTED_SECURITY_TEST_LINK_KEY,
        );
        let command = zigbee_aps::security::ApsSecurity::new()
            .decrypt(
                &aad[..aad_len],
                &aps_frame[aad_len..],
                &transport_key,
                &security_header,
            )
            .expect("distributed Transport-Key authenticates");
        assert_eq!(
            command[0],
            zigbee_aps::frames::ApsCommandId::TransportKey as u8
        );
        assert_eq!(command[1], 0x01);
        assert_eq!(&command[19..27], &CHILD_IEEE);
        assert_eq!(&command[27..35], &[0xFF; 8]);
    }

    #[test]
    fn runtime_forwards_a_tunneled_apdu_unchanged_to_a_sleepy_child() {
        let mut device = centralized_router();
        {
            let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
            nwk.nib_mut().permit_joining = true;
            nwk.handle_child_association(CHILD_IEEE, sleepy_child_capabilities().to_byte())
                .unwrap();
        }
        let child = device
            .bdb()
            .zdo()
            .aps()
            .nwk()
            .known_child_by_ieee(&CHILD_IEEE)
            .unwrap();

        let embedded_header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Command as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: true,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter: 7,
            extended_header: None,
        };
        let mut embedded = [0u8; 64];
        let embedded_header_len = embedded_header.serialize(&mut embedded);
        let embedded_security = zigbee_aps::security::ApsSecurityHeader {
            security_control: (zigbee_aps::security::KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
            frame_counter: 9,
            source_address: Some(TC_IEEE),
            key_seq_number: None,
        };
        let embedded_security_len =
            embedded_security.serialize(&mut embedded[embedded_header_len..]);
        let embedded_len = embedded_header_len + embedded_security_len + 5;
        embedded[embedded_header_len + embedded_security_len..embedded_len]
            .copy_from_slice(&[1, 2, 3, 4, 5]);

        let outer_header = zigbee_aps::frames::ApsHeader {
            frame_control: zigbee_aps::frames::ApsFrameControl {
                frame_type: zigbee_aps::frames::ApsFrameType::Command as u8,
                delivery_mode: zigbee_aps::frames::ApsDeliveryMode::Unicast as u8,
                ack_format: false,
                security: false,
                ack_request: false,
                extended_header: false,
            },
            dst_endpoint: None,
            group_address: None,
            cluster_id: None,
            profile_id: None,
            src_endpoint: None,
            aps_counter: 8,
            extended_header: None,
        };
        let mut outer = [0u8; 96];
        let outer_header_len = outer_header.serialize(&mut outer);
        outer[outer_header_len] = zigbee_aps::frames::ApsCommandId::Tunnel as u8;
        outer[outer_header_len + 1..outer_header_len + 9].copy_from_slice(&CHILD_IEEE);
        outer[outer_header_len + 9..outer_header_len + 9 + embedded_len]
            .copy_from_slice(&embedded[..embedded_len]);
        let outer_len = outer_header_len + 9 + embedded_len;

        let nwk_header = zigbee_nwk::frames::NwkHeader {
            frame_control: zigbee_nwk::frames::NwkFrameControl {
                frame_type: zigbee_nwk::frames::NwkFrameType::Data as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: true,
                source_route: false,
                dst_ieee_present: false,
                src_ieee_present: false,
                end_device_initiator: false,
            },
            dst_addr: ROUTER,
            src_addr: ShortAddress::COORDINATOR,
            radius: 5,
            seq_number: 9,
            dst_ieee: None,
            src_ieee: None,
            multicast_control: None,
            source_route: None,
        };
        let mut nwk_frame = [0u8; 128];
        let nwk_header_len = nwk_header.serialize(&mut nwk_frame);
        let nwk_security = zigbee_nwk::security::NwkSecurityHeader {
            security_control: zigbee_nwk::security::NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter: 1,
            source_address: TC_IEEE,
            key_seq_number: 0,
        };
        let nwk_security_len = nwk_security.serialize(&mut nwk_frame[nwk_header_len..]);
        let aad_len = nwk_header_len + nwk_security_len;
        let ciphertext = zigbee_nwk::security::NwkSecurity::new()
            .encrypt(
                &nwk_frame[..aad_len],
                &outer[..outer_len],
                &NETWORK_KEY,
                &nwk_security,
            )
            .unwrap();
        nwk_frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        nwk_frame[nwk_header_len] &= !0x07;
        let frame_len = aad_len + ciphertext.len();
        let indication = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ShortAddress::COORDINATOR),
            dst_address: MacAddress::Short(PAN, ROUTER),
            lqi: 200,
            payload: MacFrame::from_slice(&nwk_frame[..frame_len]).unwrap(),
            security_use: false,
        };

        let mut clusters: [ClusterRef<'_>; 0] = [];
        assert!(block_on(device.process_incoming(&indication, &mut clusters)).is_none());
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(child)
        );

        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, child)));
        block_on(device.service_parent_commands());
        let record = &device.mac().tx_history()[0];
        assert!(record.indirect);
        let bytes = record.payload.as_slice();
        let (forward_header, consumed) = zigbee_nwk::frames::NwkHeader::parse(bytes).unwrap();
        assert!(!forward_header.frame_control.security);
        assert_eq!(&bytes[consumed..], &embedded[..embedded_len]);
    }

    // ── APS binding/group persistence ───────────────────────

    #[test]
    fn aps_tables_are_network_bound_and_persisted_only_when_dirty() {
        use crate::aps_table_store::{ApsTableStore, ApsTableStoreError, RamApsTableStore};
        use zigbee_aps::binding::BindingEntry;

        let mut device = centralized_router();
        let mut store = RamApsTableStore::new();

        assert!(device.aps_tables_dirty());
        assert!(device.save_aps_tables_if_dirty(&mut store).unwrap());
        assert!(!device.aps_tables_dirty());
        assert!(!device.save_aps_tables_if_dirty(&mut store).unwrap());

        let aps = device.bdb_mut().zdo_mut().aps_mut();
        aps.binding_table_mut()
            .add(BindingEntry::unicast(ROUTER_IEEE, 1, 0x0006, CHILD_IEEE, 1))
            .unwrap();
        assert!(aps.group_table_mut().add_group(0x1234, 1));
        assert!(device.aps_tables_dirty());
        assert!(device.save_aps_tables_if_dirty(&mut store).unwrap());
        assert_eq!(
            store.load().unwrap().unwrap().bindings().len(),
            1,
            "the whole binding table is stored"
        );

        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_aps_tables(&mut store).unwrap(), 2);
        assert!(!rebooted.aps_tables_dirty());
        assert_eq!(rebooted.bdb().zdo().aps().binding_table().len(), 1);
        assert!(
            rebooted
                .bdb()
                .zdo()
                .aps()
                .group_table()
                .is_member(0x1234, 1)
        );

        let mut foreign = centralized_router();
        foreign
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .extended_pan_id = [0x5C; 8];
        assert_eq!(
            foreign.restore_aps_tables(&mut store),
            Err(ApsTableStoreError::ForeignNetwork)
        );
        assert!(foreign.bdb().zdo().aps().binding_table().is_empty());

        rebooted.clear_persisted_aps_tables(&mut store).unwrap();
        assert!(rebooted.bdb().zdo().aps().binding_table().is_empty());
        assert!(rebooted.bdb().zdo().aps().group_table().is_empty());
        assert!(store.load().unwrap().unwrap().is_empty());
        assert!(!rebooted.aps_tables_dirty());
    }

    #[test]
    fn application_link_keys_reserve_before_use_and_skip_old_ranges_on_restore() {
        use crate::aps_table_store::{ApsTableStore, RamApsTableStore};
        use zigbee_aps::security::{ApsKeyOrigin, ApsKeyType, ApsLinkKeyEntry, ApsReplayCounter};

        let partner = [0xA6; 8];
        let key = [0x5D; 16];
        let mut device = centralized_router();
        device
            .aps_mut()
            .security_mut()
            .add_key(ApsLinkKeyEntry {
                partner_address: partner,
                key,
                key_type: ApsKeyType::ApplicationLinkKey,
                outgoing_frame_counter: 0,
                outgoing_frame_counter_limit: 0,
                incoming_frame_counter: 0,
                incoming_frame_counter_valid: false,
            })
            .unwrap();
        let mut store = RamApsTableStore::new();

        device.save_aps_tables(&mut store).unwrap();
        let live = device
            .aps()
            .security()
            .find_key(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap();
        assert_eq!(live.outgoing_frame_counter, 0);
        assert_eq!(live.outgoing_frame_counter_limit, 0x400);
        assert_eq!(
            store.load().unwrap().unwrap().application_keys()[0].outgoing_frame_counter_limit,
            0x400
        );

        let live = device
            .aps_mut()
            .security_mut()
            .find_key_mut(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap();
        live.outgoing_frame_counter = 0x3F0;
        live.incoming_frame_counter = 17;
        live.incoming_frame_counter_valid = true;
        assert!(device.aps_tables_dirty());
        device.save_aps_tables(&mut store).unwrap();
        let live = device
            .aps()
            .security()
            .find_key(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap();
        assert_eq!(live.outgoing_frame_counter, 0x400);
        assert_eq!(live.outgoing_frame_counter_limit, 0x800);

        let mut replay_store = RamSecurityStateStore::new();
        let mut replay_state = PersistentSecurityState::empty();
        replay_state.commissioned = true;
        replay_state.extended_pan_id = device.bdb().zdo().nwk().nib().extended_pan_id;
        replay_state.ieee_address = device.bdb().zdo().nwk().nib().ieee_address;
        replay_store.store(&replay_state).unwrap();
        replay_store
            .commit_replay_counter(PersistentReplayCounter::Aps(
                ApsReplayCounter::from_verified(
                    ApsKeyOrigin::KeyPair {
                        partner,
                        key_type: ApsKeyType::ApplicationLinkKey,
                    },
                    partner,
                    &key,
                    23,
                ),
            ))
            .unwrap();

        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_aps_tables(&mut store).unwrap(), 1);
        let snapshot_restored = rebooted
            .aps()
            .security()
            .find_key(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap();
        assert_eq!(snapshot_restored.key, key);
        assert_eq!(snapshot_restored.outgoing_frame_counter, 0x800);
        assert_eq!(snapshot_restored.outgoing_frame_counter_limit, 0xC00);
        assert_eq!(snapshot_restored.incoming_frame_counter, 17);
        assert!(snapshot_restored.incoming_frame_counter_valid);
        assert_eq!(
            rebooted
                .restore_incoming_replay_state(&mut replay_store)
                .unwrap(),
            1
        );
        let replay_restored = rebooted
            .aps()
            .security()
            .find_key(&partner, ApsKeyType::ApplicationLinkKey)
            .unwrap();
        assert_eq!(replay_restored.incoming_frame_counter, 23);
        assert!(replay_restored.incoming_frame_counter_valid);
        assert_eq!(
            store.load().unwrap().unwrap().application_keys()[0].outgoing_frame_counter_limit,
            0xC00
        );
    }

    // ── R22 End Device Timeout server + persistence (runtime) ─

    /// Build a secured NWK command frame sent by an authenticated child to the
    /// router, produced with the shared network key like real over-the-air
    /// traffic.
    fn child_secured_command(
        child: ShortAddress,
        command: &[u8],
        frame_counter: u32,
    ) -> McpsDataIndication {
        let header = zigbee_nwk::frames::NwkHeader {
            frame_control: zigbee_nwk::frames::NwkFrameControl {
                frame_type: zigbee_nwk::frames::NwkFrameType::Command as u8,
                protocol_version: 0x02,
                discover_route: 0,
                multicast: false,
                security: true,
                source_route: false,
                dst_ieee_present: false,
                src_ieee_present: true,
                end_device_initiator: false,
            },
            dst_addr: ROUTER,
            src_addr: child,
            radius: 1,
            seq_number: frame_counter as u8,
            dst_ieee: None,
            src_ieee: Some(CHILD_IEEE),
            multicast_control: None,
            source_route: None,
        };
        let mut frame = [0u8; 128];
        let header_len = header.serialize(&mut frame);
        let security = zigbee_nwk::security::NwkSecurityHeader {
            security_control: zigbee_nwk::security::NwkSecurityHeader::ZIGBEE_DEFAULT,
            frame_counter,
            source_address: CHILD_IEEE,
            key_seq_number: 0,
        };
        let security_len = security.serialize(&mut frame[header_len..]);
        let aad_len = header_len + security_len;
        let ciphertext = zigbee_nwk::security::NwkSecurity::new()
            .encrypt(&frame[..aad_len], command, &NETWORK_KEY, &security)
            .unwrap();
        frame[aad_len..aad_len + ciphertext.len()].copy_from_slice(&ciphertext);
        frame[header_len] &= !0x07;
        let frame_len = aad_len + ciphertext.len();
        McpsDataIndication {
            src_address: MacAddress::Short(PAN, child),
            dst_address: MacAddress::Short(PAN, ROUTER),
            lqi: 200,
            payload: MacFrame::from_slice(&frame[..frame_len]).unwrap(),
            security_use: false,
        }
    }

    /// Admit `CHILD_IEEE` at `child` as a secured, authenticated sleepy child.
    fn authenticated_sleepy_child(device: &mut ZigbeeDevice<MockMac, Router>, child: ShortAddress) {
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        let assigned = nwk
            .handle_child_rejoin(
                child,
                CHILD_IEEE,
                sleepy_child_capabilities().to_byte(),
                true,
            )
            .expect("the child is admitted");
        assert_eq!(assigned, child);
    }

    #[test]
    fn the_runtime_answers_a_child_ed_timeout_request() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        device.mac_mut().clear_tx_history();

        let request = child_secured_command(
            CHILD,
            &[
                zigbee_nwk::frames::NwkCommandId::EdTimeoutRequest as u8,
                14,
                0,
            ],
            1,
        );
        let mut clusters: [ClusterRef<'_>; 0] = [];
        assert!(block_on(device.process_incoming(&request, &mut clusters)).is_none());

        let nwk = device.bdb().zdo().aps().nwk();
        assert_eq!(
            nwk.neighbor_table()
                .find_by_short(CHILD)
                .unwrap()
                .end_device_timeout,
            14,
            "the runtime applied the accepted timeout"
        );
        assert!(
            nwk.indirect_queue().has_pending(CHILD),
            "the response is queued indirectly for the sleepy child"
        );
    }

    #[test]
    fn the_child_table_survives_a_reboot_through_the_durable_store() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        // Negotiate a non-default timeout so the persisted enum is meaningful.
        block_on(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 14),
        )
        .unwrap();

        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        // A fresh router restores the child table before any Parent Announce.
        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
        assert!(
            rebooted.parent_annce_due(),
            "a restore schedules a Parent Announce"
        );

        let nwk = rebooted.bdb().zdo().aps().nwk();
        assert_eq!(nwk.known_child_by_ieee(&CHILD_IEEE), Some(CHILD));
        let entry = nwk.neighbor_table().find_by_short(CHILD).unwrap();
        assert_eq!(
            entry.end_device_timeout, 14,
            "the accepted timeout is restored"
        );
        assert_eq!(
            entry.keepalive_remaining_secs,
            zigbee_nwk::frames::ed_timeout_enum_to_seconds(14).unwrap(),
            "a restored child gets a fresh full window"
        );
        assert!(
            !entry.keepalive_confirmed,
            "a restored child is unconfirmed until heard from"
        );
    }

    #[test]
    fn pending_child_removal_is_retried_after_reboot_and_then_committed() {
        use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        let mut capabilities = sleepy_child_capabilities();
        capabilities.rx_on_when_idle = true;
        assert_eq!(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .handle_child_rejoin(CHILD, CHILD_IEEE, capabilities.to_byte(), true)
                .unwrap(),
            CHILD
        );
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());
        let staged = store.load().unwrap().unwrap();
        let child = staged.child(&CHILD_IEEE).unwrap();
        assert!(child.removal_pending);
        assert_eq!(child.removal_attempts, 0);

        device.mac_mut().set_tx_failures(1);
        assert!(matches!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Retry {
                child_address: CHILD_IEEE,
                short_address: 0x89AB,
                attempts: 1,
                ..
            }
        ));
        drop(device);

        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
        assert_eq!(
            rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(CHILD)
        );
        assert_eq!(
            block_on(rebooted.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts: 2,
                delivered: true,
            }
        );
        assert!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none()
        );
        assert!(store.load().unwrap().unwrap().child(&CHILD_IEEE).is_none());
    }

    #[test]
    fn sleepy_child_removal_waits_for_its_indirect_leave_delivery() {
        use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());

        assert_eq!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Pending {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts: 1,
            }
        );
        assert_eq!(
            device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(CHILD),
            "queueing an indirect Leave must not evict the child before it polls"
        );
        assert!(device.bdb().zdo().nwk().indirect_queue().has_pending(CHILD));

        assert_eq!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Pending {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts: 1,
            },
            "repeated service passes must not enqueue duplicate Leave frames"
        );

        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
        assert_eq!(block_on(device.service_parent_commands()).processed, 1);
        assert!(
            device
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none(),
            "the child is evicted only after the MAC acknowledges the queued Leave"
        );
        assert_eq!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts: 1,
                delivered: true,
            }
        );
        assert!(store.load().unwrap().unwrap().child(&CHILD_IEEE).is_none());
    }

    #[test]
    fn child_reassignment_intent_survives_reboot_before_the_response() {
        use crate::child_store::{ChildReassignmentOutcome, ChildTableStore, RamChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        device.mac_mut().clear_tx_history();

        block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
        assert!(
            device.mac().tx_history().is_empty(),
            "selecting an address must not transmit before the child journal"
        );
        assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
        let staged = store.load().unwrap().unwrap();
        let pending = staged.pending_reassignment().unwrap();
        let replacement = pending.reassignment_address.unwrap();
        assert_eq!(pending.short_address, CHILD.0);
        assert_ne!(replacement, CHILD.0);
        assert!(
            device.mac().tx_history().is_empty(),
            "committing the intent alone must remain wire-silent"
        );
        drop(device);

        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
        assert_eq!(
            rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(CHILD)
        );
        assert!(matches!(
            block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
            ChildReassignmentOutcome::Pending {
                child_address: CHILD_IEEE,
                old_short_address: 0x89AB,
                new_short_address,
            } if new_short_address == replacement
        ));
        assert_eq!(
            rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(CHILD),
            "queueing an indirect Rejoin Response must not commit the address"
        );
        assert!(
            store
                .load()
                .unwrap()
                .unwrap()
                .pending_reassignment()
                .is_some()
        );
        assert!(matches!(
            block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
            ChildReassignmentOutcome::Pending { .. }
        ));
        assert_eq!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .indirect_queue()
                .pending_count(CHILD),
            1,
            "repeated service must not enqueue duplicate Rejoin Responses"
        );

        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
        assert_eq!(block_on(rebooted.service_parent_commands()).processed, 1);
        assert!(matches!(
            block_on(rebooted.service_pending_child_reassignment(&mut store)).unwrap(),
            ChildReassignmentOutcome::Completed {
                child_address: CHILD_IEEE,
                old_short_address: 0x89AB,
                new_short_address,
                delivery: zigbee_nwk::RejoinResponseDelivery::Indirect,
            } if new_short_address == replacement
        ));
        assert_eq!(
            rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(ShortAddress(replacement))
        );
        let committed = store.load().unwrap().unwrap();
        assert!(committed.pending_reassignment().is_none());
        assert_eq!(
            committed.child(&CHILD_IEEE).unwrap().short_address,
            replacement
        );
    }

    #[test]
    fn remove_device_cancels_a_queued_reassignment_response() {
        use crate::child_store::{ChildReassignmentOutcome, ChildTableStore, RamChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        block_on(device.reassign_conflicting_child(CHILD, CHILD_IEEE));
        assert!(device.stage_pending_child_reassignment(&mut store).unwrap());
        assert!(matches!(
            block_on(device.service_pending_child_reassignment(&mut store)).unwrap(),
            ChildReassignmentOutcome::Pending { .. }
        ));
        assert!(
            device
                .bdb()
                .zdo()
                .nwk()
                .has_pending_indirect_kind(CHILD, zigbee_nwk::IndirectFrameKind::RejoinResponse)
        );

        assert!(device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap());
        assert!(
            !device
                .bdb()
                .zdo()
                .nwk()
                .has_pending_indirect_kind(CHILD, zigbee_nwk::IndirectFrameKind::RejoinResponse)
        );
        let staged = store.load().unwrap().unwrap();
        assert!(staged.pending_reassignment().is_none());
        assert_eq!(
            staged.pending_removal().map(|child| child.ieee_address),
            Some(CHILD_IEEE)
        );
    }

    #[test]
    fn child_departure_survives_reboot_until_local_submission_is_committed() {
        use crate::child_store::ChildDepartureOutcome;

        let (mut device, mut store) = staged_remote_departure();
        store.fail_writes = true;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        assert!(!device.mac().tx_history().is_empty());
        assert!(store.load().unwrap().unwrap().pending_departure().is_some());
        drop(device);

        store.fail_writes = false;
        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 0);
        assert_eq!(
            block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: 0x89AB,
            }
        );
        assert!(store.load().unwrap().unwrap().pending_departure().is_none());
        let sent = rebooted.mac().tx_history().len();
        assert!(sent > 0);
        assert_eq!(
            block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::None
        );
        assert_eq!(rebooted.mac().tx_history().len(), sent);
    }

    #[test]
    fn child_departure_submission_failure_keeps_durable_intent_for_retry() {
        use crate::child_store::ChildDepartureOutcome;

        let (mut device, mut store) = staged_remote_departure();
        device.mac_mut().set_tx_failures(16);
        assert!(matches!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::Retry {
                child_address: CHILD_IEEE,
                short_address: 0x89AB,
                ..
            }
        ));
        assert!(store.load().unwrap().unwrap().pending_departure().is_some());
        assert_eq!(device.role_state.child_departure_remote_submitted, None);

        device.mac_mut().set_tx_failures(0);
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: 0x89AB,
            }
        );
        assert!(store.load().unwrap().unwrap().pending_departure().is_none());
        assert_eq!(device.role_state.child_departure_remote_submitted, None);
    }

    #[test]
    fn child_departure_completion_failure_does_not_resubmit_in_the_same_boot() {
        use crate::child_store::ChildDepartureOutcome;

        let (mut device, mut store) = staged_remote_departure();
        store.fail_writes = true;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        let sent = device.mac().tx_history().len();
        assert!(sent > 0);
        assert_eq!(
            device.role_state.child_departure_remote_submitted,
            Some(CHILD_IEEE)
        );
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        assert_eq!(device.mac().tx_history().len(), sent);
        store.fail_writes = false;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: 0x89AB,
            }
        );
        assert_eq!(device.mac().tx_history().len(), sent);
        assert!(store.load().unwrap().unwrap().pending_departure().is_none());
        block_on(
            device
                .mac_mut()
                .delay_micros(zigbee_aps::APS_ACK_WAIT_DURATION_US),
        );
        assert!(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .age_ack_table()
                .is_empty()
        );
    }

    #[test]
    fn another_departure_preserves_an_already_submitted_head() {
        let (mut device, mut store) = staged_remote_departure();
        store.fail_writes = true;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        let sent = device.mac().tx_history().len();
        store.fail_writes = false;
        block_on(
            device.dispatch_parent_nwk_outcome(super::ParentNwkOutcome::DeviceLeft {
                src: ShortAddress(0x9ABC),
                ieee: [0x33; 8],
            }),
        );
        assert!(device.stage_pending_child_departure(&mut store).unwrap());
        assert_eq!(
            device.role_state.child_departure_remote_submitted,
            Some(CHILD_IEEE)
        );
        assert!(matches!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            super::child_store::ChildDepartureOutcome::Completed {
                child_address: CHILD_IEEE,
                ..
            }
        ));
        assert_eq!(device.mac().tx_history().len(), sent);
        assert_eq!(
            store
                .load()
                .unwrap()
                .unwrap()
                .pending_departure()
                .unwrap()
                .ieee_address,
            [0x33; 8]
        );
    }

    #[test]
    fn deferred_child_update_cannot_notify_for_a_reused_short_address() {
        let mut device = centralized_router();
        let short = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, short);
        device
            .queue_pending_child_update(
                short,
                CHILD_IEEE,
                short,
                zigbee_aps::apsme::ApsUpdateDeviceStatus::StandardDeviceSecuredRejoin,
            )
            .unwrap();
        device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(short);
        device
            .bdb_mut()
            .zdo_mut()
            .nwk_mut()
            .handle_child_rejoin(
                short,
                [0x33; 8],
                sleepy_child_capabilities().to_byte(),
                true,
            )
            .unwrap();
        device.mac_mut().clear_tx_history();
        block_on(device.complete_pending_child_update(short)).unwrap();
        assert!(device.mac().tx_history().is_empty());
        assert_eq!(device.pending_child_update_count(), 0);
    }

    #[test]
    fn factory_reset_clears_pending_device_left_submission() {
        use crate::child_store::ChildDepartureOutcome;

        let (mut device, mut store) = staged_remote_departure();
        store.fail_writes = true;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        store.fail_writes = false;
        block_on(device.bdb_mut().factory_reset()).unwrap();
        device.clear_persisted_child_table(&mut store).unwrap();

        assert_eq!(device.role_state.child_departure_remote_submitted, None);
        assert!(store.load().unwrap().unwrap().is_empty());
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::None
        );
    }

    #[test]
    fn absent_remote_departure_journal_clears_stale_submission() {
        use crate::child_store::ChildDepartureOutcome;

        let (mut device, mut store) = staged_remote_departure();
        store.fail_writes = true;
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)),
            Err(ChildStoreError::Hardware)
        );
        store.fail_writes = false;
        let mut table = store.load().unwrap().unwrap();
        assert!(table.complete_departure(&CHILD_IEEE).unwrap());
        store.store(&table).unwrap();

        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::None
        );
        assert_eq!(device.role_state.child_departure_remote_submitted, None);
    }

    #[test]
    fn rejoined_child_supersedes_unsent_departure_without_losing_its_membership() {
        let (mut device, mut store) = staged_remote_departure();
        let new_short = ShortAddress(0x9ABC);
        authenticated_sleepy_child(&mut device, new_short);
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            super::child_store::ChildDepartureOutcome::None
        );
        let snapshot = store.load().unwrap().unwrap();
        assert!(snapshot.pending_departure().is_none());
        assert_eq!(
            snapshot.child(&CHILD_IEEE).unwrap().short_address,
            new_short.0
        );
        assert_eq!(
            device.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(new_short)
        );
        assert!(device.mac().tx_history().is_empty());
    }

    #[test]
    fn local_trust_center_departure_requires_explicit_completion() {
        use crate::child_store::{ChildDepartureOutcome, ChildTableStore, RamChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_coordinator();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        device.bdb_mut().zdo_mut().nwk_mut().remove_neighbor(CHILD);
        block_on(
            device.dispatch_parent_nwk_outcome(super::ParentNwkOutcome::DeviceLeft {
                src: CHILD,
                ieee: CHILD_IEEE,
            }),
        );
        assert!(device.stage_pending_child_departure(&mut store).unwrap());
        assert_eq!(
            block_on(device.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::PendingLocal {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
            }
        );
        assert!(matches!(
            device.take_pending_security_indication(),
            Some(zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(_))
        ));
        assert!(store.load().unwrap().unwrap().pending_departure().is_some());
        drop(device);

        let mut rebooted = centralized_coordinator();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 0);
        assert_eq!(
            block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::PendingLocal {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
            },
            "a consumed but uncommitted local indication is regenerated after reboot"
        );
        assert!(rebooted.take_pending_security_indication().is_some());
        assert_eq!(
            block_on(rebooted.service_pending_child_departure(&mut store)).unwrap(),
            ChildDepartureOutcome::PendingLocal {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
            },
            "consuming the indication without explicit completion must requeue it"
        );
        assert!(rebooted.take_pending_security_indication().is_some());
        assert_eq!(
            rebooted.complete_local_child_departure(&mut store, &[0x55; 8]),
            Err(crate::child_store::ChildStoreError::Corrupt),
            "a completion for another address must not delete the journal"
        );
        assert!(store.load().unwrap().unwrap().pending_departure().is_some());
        assert!(
            rebooted
                .complete_local_child_departure(&mut store, &CHILD_IEEE)
                .unwrap()
        );
        assert!(store.load().unwrap().unwrap().pending_departure().is_none());
    }

    #[test]
    fn remove_children_leave_cascade_resumes_after_reboot_without_device_left_ack() {
        use crate::child_store::{ChildLeaveCascadeOutcome, ChildTableStore, RamChildTableStore};
        use crate::role::DeviceRole;

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        <super::role::Router as DeviceRole>::record_child_leave_cascade(&mut device, true, true);

        assert!(
            device
                .stage_pending_child_leave_cascade(&mut store)
                .unwrap()
        );
        let staged = store.load().unwrap().unwrap();
        assert!(staged.leave_cascade_pending());
        assert!(staged.leave_cascade_rejoin());
        assert!(staged.child(&CHILD_IEEE).unwrap().removal_pending);
        drop(device);

        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
        rebooted.mac_mut().clear_tx_history();
        assert_eq!(
            block_on(rebooted.service_pending_child_leave_cascade(&mut store)).unwrap(),
            ChildLeaveCascadeOutcome::Progress
        );
        assert_eq!(
            rebooted.bdb().zdo().nwk().known_child_by_ieee(&CHILD_IEEE),
            Some(CHILD),
            "a sleepy child remains owned until it polls for the queued Leave"
        );
        rebooted
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
        assert_eq!(block_on(rebooted.service_parent_commands()).processed, 1);
        assert_eq!(
            block_on(rebooted.service_pending_child_leave_cascade(&mut store)).unwrap(),
            ChildLeaveCascadeOutcome::Completed { rejoin: true },
        );
        let completed = store.load().unwrap().unwrap();
        assert!(completed.is_empty());
        assert!(!completed.leave_cascade_pending());
    }

    #[test]
    fn unreachable_revoked_child_is_evicted_after_bounded_leave_retries() {
        use crate::child_store::{ChildRemovalOutcome, ChildTableStore};

        const CHILD: ShortAddress = ShortAddress(0x89AB);
        let mut device = centralized_router();
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        device.stage_child_removal(&mut store, &CHILD_IEEE).unwrap();

        for attempts in 1..=crate::child_store::MAX_CHILD_REMOVAL_ATTEMPTS {
            assert_eq!(
                block_on(device.service_pending_child_removal(&mut store)).unwrap(),
                ChildRemovalOutcome::Pending {
                    child_address: CHILD_IEEE,
                    short_address: CHILD.0,
                    attempts,
                }
            );
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .tick_router_maintenance(8);
        }
        assert_eq!(
            block_on(device.service_pending_child_removal(&mut store)).unwrap(),
            ChildRemovalOutcome::Completed {
                child_address: CHILD_IEEE,
                short_address: CHILD.0,
                attempts: crate::child_store::MAX_CHILD_REMOVAL_ATTEMPTS,
                delivered: false,
            }
        );
        assert!(
            device
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none()
        );
        assert!(store.load().unwrap().unwrap().is_empty());
    }

    /// The whole R22 restored-parent path in one place: a router reboots,
    /// restores its persisted child table, and only then can answer an orphan
    /// notification from that child with a Coordinator Realignment.
    #[test]
    fn a_restored_child_is_realigned_after_an_orphan_notification() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);

        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        // Fresh power cycle: nothing is known until the table is restored.
        let mut rebooted = centralized_router();
        rebooted
            .mac_mut()
            .enqueue_command_event(orphan_notification(CHILD_IEEE));
        block_on(rebooted.service_parent_commands());
        assert_eq!(
            rebooted.mac().orphan_responses().len(),
            1,
            "the orphan procedure runs, but"
        );
        assert!(
            !rebooted.mac().orphan_responses()[0].associated_member,
            "an unknown device is not our child, so no realignment is sent"
        );
        assert!(
            rebooted.mac().tx_history().is_empty(),
            "R22 terminates the procedure without transmitting"
        );

        // Restore, then the same notification is answered with a realignment
        // naming the address this parent already holds for the child.
        assert_eq!(rebooted.restore_child_table(&mut store).unwrap(), 1);
        rebooted.mac_mut().clear_tx_history();
        rebooted
            .mac_mut()
            .enqueue_command_event(orphan_notification(CHILD_IEEE));
        block_on(rebooted.service_parent_commands());

        let responses = rebooted.mac().orphan_responses();
        let response = responses.last().unwrap();
        assert!(response.associated_member);
        assert_eq!(response.orphan_address, CHILD_IEEE);
        assert_eq!(response.short_address, CHILD);

        let tx = rebooted.mac().tx_history();
        assert_eq!(tx.len(), 1, "exactly one Coordinator Realignment");
        let (realignment, source, destination) =
            zigbee_mac::frames::parse_coordinator_realignment_orphan_response(
                tx[0].payload.as_slice(),
            )
            .expect("a well-formed coordinator realignment");
        assert_eq!(destination, CHILD_IEEE);
        assert_eq!(source, ROUTER_IEEE);
        assert_eq!(realignment.pan_id, PAN);
        assert_eq!(realignment.coordinator_short, ROUTER);
        assert_eq!(
            realignment.short_address, CHILD,
            "the child keeps the address the parent persisted for it"
        );
        assert!(tx[0].ack_requested, "an orphan response requests an ACK");
    }

    #[test]
    fn an_orphan_that_is_not_our_child_is_never_realigned() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        device.mac_mut().clear_tx_history();

        device
            .mac_mut()
            .enqueue_command_event(orphan_notification([0x77; 8]));
        block_on(device.service_parent_commands());

        assert!(!device.mac().orphan_responses()[0].associated_member);
        assert!(
            device.mac().tx_history().is_empty(),
            "a stranger must not be handed an address on our network"
        );
    }

    #[test]
    fn a_child_table_from_another_network_is_rejected_rather_than_restored() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        // The same firmware, now commissioned onto a different network.
        let mut rejoined = centralized_router();
        rejoined
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .extended_pan_id = [0x5C; 8];

        assert_eq!(
            rejoined.restore_child_table(&mut store),
            Err(crate::child_store::ChildStoreError::ForeignNetwork)
        );
        assert!(
            rejoined
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none(),
            "no stale child is admitted from a foreign network record"
        );

        // And therefore it still cannot answer an orphan notification.
        rejoined
            .mac_mut()
            .enqueue_command_event(orphan_notification(CHILD_IEEE));
        block_on(rejoined.service_parent_commands());
        assert!(!rejoined.mac().orphan_responses()[0].associated_member);
    }

    #[test]
    fn a_corrupt_child_table_record_is_surfaced_and_admits_nothing() {
        // A journal slot whose CRC no longer covers its contents is skipped by
        // the scan, so the store reports "nothing persisted" rather than
        // handing back a half-decoded table.
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);

        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        // Structurally impossible table: two children on one short address.
        let mut corrupt = crate::child_store::PersistentChildTable::new([0xA5; 8]);
        for ieee in [[0x01u8; 8], [0x02u8; 8]] {
            corrupt
                .push(crate::child_store::PersistentChild {
                    ieee_address: ieee,
                    short_address: CHILD.0,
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
        }
        assert_eq!(
            corrupt.validate(),
            Err(crate::child_store::ChildStoreError::Corrupt),
            "a duplicate short address can never describe a real child table"
        );

        let mut rebooted = centralized_router();
        assert_eq!(
            rebooted.restore_child_table(&mut crate::child_store::RamChildTableStore::new()),
            Ok(0),
            "an empty store is not an error, it is simply no children"
        );
        assert!(
            rebooted
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none()
        );
    }

    #[test]
    fn the_child_table_is_persisted_on_lifecycle_transitions_only() {
        use crate::child_store::ChildTableStore;

        let mut device = centralized_router();
        let mut store = crate::child_store::RamChildTableStore::new();

        // Nothing committed yet, so the empty table is still "dirty".
        assert!(device.child_table_dirty());
        assert!(device.save_child_table_if_dirty(&mut store).unwrap());
        assert!(!device.child_table_dirty());
        assert!(
            !device.save_child_table_if_dirty(&mut store).unwrap(),
            "an unchanged table writes no flash"
        );

        // Admission + authorization is a lifecycle transition.
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        assert!(device.child_table_dirty());
        assert!(device.save_child_table_if_dirty(&mut store).unwrap());
        assert_eq!(store.load().unwrap().unwrap().len(), 1);

        // A keepalive poll is not persisted state.
        device
            .mac_mut()
            .enqueue_command_event(data_request(MacAddress::Short(PAN, CHILD)));
        block_on(device.service_parent_commands());
        assert!(
            !device.child_table_dirty(),
            "a keepalive changes no persisted field"
        );

        // A negotiated End Device Timeout is persisted state.
        block_on(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
        )
        .unwrap();
        assert!(device.child_table_dirty());
        assert!(device.save_child_table_if_dirty(&mut store).unwrap());
        assert_eq!(
            store
                .load()
                .unwrap()
                .unwrap()
                .children()
                .next()
                .unwrap()
                .end_device_timeout,
            0
        );

        // Aging the child out is a lifecycle transition too. Enumeration 0 is
        // a 10 s window, so one tick retires it.
        let window = zigbee_nwk::frames::ed_timeout_enum_to_seconds(0).unwrap() as u16;
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(device.tick(window, &mut clusters));
        assert!(device.child_table_dirty());
        assert!(device.save_child_table_if_dirty(&mut store).unwrap());
        assert!(store.load().unwrap().unwrap().is_empty());
    }

    #[test]
    fn clearing_the_child_store_blocks_same_network_stale_restore_and_orphan_response() {
        use crate::child_store::ChildTableStore;

        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();
        device.announce_parent();

        device.clear_persisted_child_table(&mut store).unwrap();
        assert!(store.load().unwrap().unwrap().is_empty());
        assert!(
            device
                .bdb()
                .zdo()
                .nwk()
                .known_child_by_ieee(&CHILD_IEEE)
                .is_none(),
            "the live child relationship is invalid once membership is abandoned"
        );
        assert!(
            !device.parent_annce_due(),
            "a reset snapshot also cancels a stale Parent Announce"
        );

        let mut recommissioned = centralized_router();
        assert_eq!(
            recommissioned.restore_child_table(&mut store).unwrap(),
            0,
            "the same EPID must not resurrect children from the old membership"
        );
        recommissioned
            .mac_mut()
            .enqueue_command_event(orphan_notification(CHILD_IEEE));
        block_on(recommissioned.service_parent_commands());
        assert!(!recommissioned.mac().orphan_responses()[0].associated_member);
        assert!(
            recommissioned.mac().tx_history().is_empty(),
            "a former child is not realigned after the reset snapshot was cleared"
        );
    }

    #[test]
    fn a_joined_router_tick_ages_out_a_silent_child() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        let window = zigbee_nwk::frames::ed_timeout_enum_to_seconds(
            zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT,
        )
        .unwrap() as u16;
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(device.tick(window, &mut clusters));
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .neighbor_table()
                .find_by_short(CHILD)
                .is_none(),
            "a silent child ages out via the joined tick"
        );
    }

    #[test]
    fn a_reloaded_child_past_its_timeout_is_not_re_persisted_as_live() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        // Enumeration 0: a 10 s window.
        block_on(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
        )
        .unwrap();
        let mut store = crate::child_store::RamChildTableStore::new();
        device.save_child_table(&mut store).unwrap();

        // Reboot: the child is reloaded, its window starting now.
        let mut rebooted = centralized_router();
        assert_eq!(rebooted.restore_child_table(&mut store), Ok(1));
        block_on(PlatformServices::delay_micros(
            rebooted.mac_mut(),
            9_000_000,
        ));
        rebooted.save_child_table(&mut store).unwrap();
        assert_eq!(
            store.load().unwrap().unwrap().len(),
            1,
            "within its window it stays persisted"
        );

        // Its window elapses before any aging pass: a save no longer keeps
        // it as a live child.
        block_on(PlatformServices::delay_micros(
            rebooted.mac_mut(),
            2_000_000,
        ));
        rebooted.save_child_table(&mut store).unwrap();
        assert!(
            store.load().unwrap().unwrap().is_empty(),
            "an expired child is not re-persisted as live"
        );
        // The aging pass still removes it from the live table.
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(rebooted.tick(11, &mut clusters));
        assert!(
            rebooted
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .neighbor_table()
                .find_by_short(CHILD)
                .is_none()
        );
    }

    #[test]
    fn an_expired_child_with_a_pending_removal_keeps_its_durable_transaction() {
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        block_on(
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .nwk_mut()
                .respond_to_end_device_timeout_request(CHILD, CHILD_IEEE, 0),
        )
        .unwrap();
        let mut store = crate::child_store::RamChildTableStore::new();
        assert_eq!(
            device.stage_child_removal(&mut store, &CHILD_IEEE),
            Ok(true)
        );

        block_on(PlatformServices::delay_micros(device.mac_mut(), 11_000_000));
        device.save_child_table(&mut store).unwrap();
        let table = store.load().unwrap().unwrap();
        assert!(
            table
                .pending_removal()
                .is_some_and(|child| child.ieee_address == CHILD_IEEE),
            "the removal transaction owns the child's eviction"
        );
    }

    #[test]
    fn a_joined_router_tick_runs_the_full_parent_maintenance() {
        // One joined-router tick must drive the whole parent maintenance
        // subgraph a sensor build compiles out: finite permit-join expiry, MAC
        // parent-command servicing, End Device Timeout child aging, and — the
        // path this split moves onto the tick via `run_nwk_maintenance` — a due
        // Parent Announce broadcast.
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);

        // A finite permit window, a queued MAC parent command, and a Parent
        // Announce scheduled (as `restore_child_table` does after a reboot).
        open_for_joining(&mut device, 1);
        device.mac_mut().enqueue_command_event(beacon_request());
        device.set_parent_annce_due(true);
        device.mac_mut().clear_tx_history();

        // One tick long enough to retire the whole jittered
        // `apsParentAnnounceTimer` window (base + max jitter), so the due
        // broadcast is deterministic without pinning the jitter sample.
        const ANNOUNCE_WINDOW_SECS: u16 =
            zigbee_zdo::parent_annce::APS_PARENT_ANNOUNCE_BASE_TIMER_SECS
                + zigbee_zdo::parent_annce::APS_PARENT_ANNOUNCE_JITTER_MAX_SECS;
        let mut clusters: [ClusterRef<'_>; 0] = [];
        block_on(device.tick(ANNOUNCE_WINDOW_SECS, &mut clusters));

        // Permit-join expiry (run_parent_nwk_maintenance → tick_permit_joining).
        assert!(
            !device.mac().association_permit(),
            "the finite permit window expired on the tick"
        );
        assert!(!device.bdb().zdo().aps().nwk().nib().permit_joining);

        // MAC parent-command servicing (run_parent_nwk_maintenance →
        // service_parent_commands): the queued beacon request was answered.
        assert!(
            !device.mac().beacon_responses().is_empty(),
            "a queued MAC parent command is serviced by the tick"
        );

        // Parent Announce sending (run_nwk_maintenance → service_parent_annce).
        assert!(
            !device.parent_annce_due(),
            "the due Parent Announce was consumed"
        );
        assert!(
            device
                .mac()
                .tx_history()
                .iter()
                .any(|record| matches!(record.dst, MacAddress::Short(_, addr) if addr.0 == 0xFFFF)),
            "a due Parent Announce broadcast goes out on the tick"
        );

        // The child is still within its End Device Timeout window.
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .neighbor_table()
                .find_by_short(CHILD)
                .is_some(),
            "a child kept within its window survives the tick"
        );

        // Child End Device Timeout aging (run_parent_nwk_maintenance →
        // age_end_device_children): a tick past the window evicts the child.
        let window = zigbee_nwk::frames::ed_timeout_enum_to_seconds(
            zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT,
        )
        .unwrap() as u16;
        block_on(device.tick(window, &mut clusters));
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .neighbor_table()
                .find_by_short(CHILD)
                .is_none(),
            "the silent child ages out via the joined tick"
        );
    }

    #[test]
    fn announce_parent_broadcasts_only_when_there_are_children() {
        // A childless router has nothing to reconcile.
        let mut empty = centralized_router();
        block_on(empty.announce_parent_now()).unwrap();
        assert!(empty.mac().tx_history().is_empty());

        // With a child, exactly one broadcast Parent Announce goes out.
        let mut device = centralized_router();
        const CHILD: ShortAddress = ShortAddress(0x89AB);
        authenticated_sleepy_child(&mut device, CHILD);
        device.mac_mut().clear_tx_history();
        block_on(device.announce_parent_now()).unwrap();

        let tx = device.mac().tx_history();
        assert_eq!(tx.len(), 1, "one Parent_annce broadcast frame");
        assert!(
            matches!(tx[0].dst, MacAddress::Short(_, addr) if addr.0 == 0xFFFF),
            "Parent_annce is a NWK broadcast"
        );
    }

    #[test]
    fn a_relay_ignores_a_synthetic_parent_nwk_outcome() {
        // The correctness hole this slice closes: `NwkLayer::can_route` is true
        // for a relay, so a parent-only NWK outcome could previously reach the
        // shared handler and be answered. The static role dispatch now makes a
        // relay ignore it — no response, no state mutation.
        let old_address = ShortAddress(0x3344);

        let mut relay = relay();
        relay.mac_mut().clear_tx_history();
        let event = block_on(relay.handle_nwk_command_outcome(
            zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
                src: old_address,
                ieee: CHILD_IEEE,
                capability_info: sleepy_child_capabilities().to_byte(),
                secured: true,
            },
        ));
        assert!(event.is_none());
        assert!(
            relay.mac().tx_history().is_empty(),
            "a relay never answers a child Rejoin Request"
        );
        assert!(
            !relay
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(old_address),
            "a relay queues no Rejoin Response for a sleepy child"
        );

        // Likewise, a relay must not serve the End Device Timeout request.
        let event = block_on(relay.handle_nwk_command_outcome(
            zigbee_nwk::nlde::NwkCommandOutcome::EndDeviceTimeoutRequest {
                src: old_address,
                ieee: CHILD_IEEE,
                requested_timeout: 14,
            },
        ));
        assert!(event.is_none());
        assert!(
            relay.mac().tx_history().is_empty(),
            "a relay never serves an End Device Timeout Request"
        );
    }

    #[test]
    fn a_router_answers_a_synthetic_child_rejoin_outcome() {
        // The same synthetic outcome that a relay ignores is acted on by a
        // router: it queues the indirect Rejoin Response for the sleepy child
        // and records the deferred Trust Center Update-Device.
        let mut device = centralized_router();
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .nwk_mut()
            .nib_mut()
            .permit_joining = true;
        let old_address = ShortAddress(0x3344);
        device.mac_mut().clear_tx_history();

        let event = block_on(device.handle_nwk_command_outcome(
            zigbee_nwk::nlde::NwkCommandOutcome::ChildRejoinRequest {
                src: old_address,
                ieee: CHILD_IEEE,
                capability_info: sleepy_child_capabilities().to_byte(),
                secured: false,
            },
        ));
        assert!(event.is_none());
        assert!(
            device
                .bdb()
                .zdo()
                .aps()
                .nwk()
                .indirect_queue()
                .has_pending(old_address),
            "a router queues the Rejoin Response indirectly for a sleepy child"
        );
        assert_eq!(
            device.pending_child_update_count(),
            1,
            "a router defers the coupled Trust Center Update-Device"
        );
    }
}

/// Typed-role and parent-capability boundary tests.
///
/// These compile-time and runtime checks prove that:
/// - an ordinary [`MacDriver`] backend constructs and uses an end-device-role
///   device (the default role), and
/// - a router-role device is type-bounded by
///   [`ParentMacDriver`](zigbee_mac::ParentMacDriver), so it cannot be built on
///   a MAC backend that cannot parent.
#[cfg(test)]
mod role_tests {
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
}

/// Legacy item-by-item NV persistence of `nwkUpdateId` (R22 §3.6.1.4.1).
///
/// The item is optional in that format: records written before it existed
/// carry no update state at all. Restoring such a record as a *known* `0`
/// would arm the rejoin staleness gate against a value the device never
/// learned, and every beacon in `0x81..=0xFF` would then look stale.
#[cfg(all(test, feature = "legacy-nv"))]
#[allow(deprecated)]
mod legacy_nv_update_id_tests {
    use super::ZigbeeDevice;
    use crate::nv_storage::{NvError, NvItemId, NvStorage, RamNvStorage};
    use zigbee_mac::mock::MockMac;
    use zigbee_nwk::DeviceType;

    const IEEE: [u8; 8] = [0x21; 8];

    fn new_device() -> ZigbeeDevice<MockMac> {
        ZigbeeDevice::builder(MockMac::new(IEEE))
            .device_type(DeviceType::EndDevice)
            .build()
    }

    /// A minimal legacy record that `restore_state` accepts, without the
    /// `NwkUpdateId` item.
    fn write_legacy_record(nv: &mut RamNvStorage) {
        nv.write(NvItemId::BdbNodeIsOnNetwork, &[1]).unwrap();
        nv.write(NvItemId::NwkPanId, &0x1A2Bu16.to_le_bytes())
            .unwrap();
        nv.write(NvItemId::NwkChannel, &[15]).unwrap();
        nv.write(NvItemId::NwkShortAddress, &0x4321u16.to_le_bytes())
            .unwrap();
        nv.write(NvItemId::NwkExtendedPanId, &[0xAA; 8]).unwrap();
        nv.write(NvItemId::NwkIeeeAddress, &IEEE).unwrap();
        nv.write(NvItemId::NwkDepth, &[1]).unwrap();
        nv.write(NvItemId::NwkParentAddress, &0x0000u16.to_le_bytes())
            .unwrap();
    }

    #[test]
    fn legacy_restore_without_the_item_leaves_the_update_id_unknown() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        assert!(!nv.exists(NvItemId::NwkUpdateId).unwrap());

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));

        let nib = device.bdb.zdo().nwk().nib();
        assert_eq!(
            nib.nwk_update_id(),
            None,
            "an absent NwkUpdateId item must restore as unknown, never as a known 0"
        );
        assert!(!nib.update_id_valid);

        // The rest of the record still restored.
        assert_eq!(nib.logical_channel, 15);
        assert_eq!(nib.network_address.0, 0x4321);
    }

    #[test]
    fn legacy_restore_with_the_item_marks_the_update_id_known() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0x2A));

        // Including a genuine, authoritative 0.
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0]).unwrap();
        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0));
    }

    /// A malformed item is not authoritative either.
    #[test]
    fn legacy_restore_ignores_a_wrong_length_item() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x07, 0x08]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), None);
    }

    #[test]
    fn saving_an_unknown_update_id_removes_the_item_instead_of_writing_zero() {
        let mut nv = RamNvStorage::new();
        // A stale item from a previous commissioning.
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), None);
        device.save_state(&mut nv).unwrap();

        assert!(
            !nv.exists(NvItemId::NwkUpdateId).unwrap(),
            "an unknown update state must not be persisted as a known value"
        );
    }

    #[test]
    fn saving_a_known_update_id_writes_the_item() {
        let mut nv = RamNvStorage::new();
        let mut device = new_device();
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_nwk_update_id(0x2A);
        device.save_state(&mut nv).unwrap();

        let mut buf = [0u8; 4];
        assert_eq!(nv.read(NvItemId::NwkUpdateId, &mut buf).unwrap(), 1);
        assert_eq!(buf[0], 0x2A);
    }

    /// Save/reboot/restore round trip: an unknown state stays unknown across a
    /// reboot, and cannot be promoted to a known `0`.
    #[test]
    fn an_unknown_update_id_survives_a_save_and_restore_cycle_as_unknown() {
        let mut nv = RamNvStorage::new();
        write_legacy_record(&mut nv);
        nv.write(NvItemId::NwkUpdateId, &[0x2A]).unwrap();

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        assert_eq!(device.bdb.zdo().nwk().nib().nwk_update_id(), Some(0x2A));

        // Something clears the update state (a leave, say) and the record is
        // saved again.
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .clear_nwk_update_id();
        write_legacy_record(&mut nv);
        device.save_state(&mut nv).unwrap();

        let mut rebooted = new_device();
        assert_eq!(rebooted.restore_state(&mut nv), Ok(true));
        assert_eq!(rebooted.bdb.zdo().nwk().nib().nwk_update_id(), None);
    }

    /// Fails every write to one item; everything else is RAM-backed.
    struct FailingItemNv {
        inner: RamNvStorage,
        fail: NvItemId,
    }

    impl NvStorage for FailingItemNv {
        fn read(&mut self, id: NvItemId, buf: &mut [u8]) -> Result<usize, NvError> {
            self.inner.read(id, buf)
        }
        fn write(&mut self, id: NvItemId, data: &[u8]) -> Result<(), NvError> {
            if id == self.fail {
                return Err(NvError::HardwareError);
            }
            self.inner.write(id, data)
        }
        fn delete(&mut self, id: NvItemId) -> Result<(), NvError> {
            self.inner.delete(id)
        }
        fn exists(&mut self, id: NvItemId) -> Result<bool, NvError> {
            self.inner.exists(id)
        }
        fn item_length(&mut self, id: NvItemId) -> Result<usize, NvError> {
            self.inner.item_length(id)
        }
        fn compact(&mut self) -> Result<(), NvError> {
            self.inner.compact()
        }
    }

    fn stored_counter(nv: &mut dyn NvStorage) -> u32 {
        let mut buf = [0u8; 4];
        assert_eq!(nv.read(NvItemId::NwkFrameCounter, &mut buf).unwrap(), 4);
        u32::from_le_bytes(buf)
    }

    fn write_secured_record(nv: &mut RamNvStorage, counter: u32) {
        write_legacy_record(nv);
        nv.write(NvItemId::NwkKey, &[0x5A; 16]).unwrap();
        nv.write(NvItemId::NwkKeySeqNum, &[3]).unwrap();
        nv.write(NvItemId::NwkFrameCounter, &counter.to_le_bytes())
            .unwrap();
    }

    #[test]
    fn restore_writes_the_counter_reservation_ahead_of_use() {
        let mut nv = RamNvStorage::new();
        write_secured_record(&mut nv, 500);

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Ok(true));
        let nib = device.bdb.zdo().nwk().nib();
        let current = 500 + super::LEGACY_NV_FRAME_COUNTER_MARGIN;
        let limit = current + super::LEGACY_NV_FRAME_COUNTER_RESERVATION;
        assert_eq!(nib.outgoing_frame_counter, current);
        assert_eq!(nib.outgoing_frame_counter_limit, limit);
        assert_eq!(nib.active_key_seq_number, 3);
        // Durable before any counter of the reservation is used: a reset
        // right now resumes above every counter this boot can transmit.
        assert_eq!(stored_counter(&mut nv), limit);

        let mut rebooted = new_device();
        assert_eq!(rebooted.restore_state(&mut nv), Ok(true));
        assert!(rebooted.bdb.zdo().nwk().nib().outgoing_frame_counter >= limit);
    }

    #[test]
    fn a_failed_counter_write_ahead_restores_nothing() {
        let mut ram = RamNvStorage::new();
        write_secured_record(&mut ram, 500);
        let mut nv = FailingItemNv {
            inner: ram,
            fail: NvItemId::NwkFrameCounter,
        };

        let mut device = new_device();
        assert_eq!(device.restore_state(&mut nv), Err(NvError::HardwareError));
        assert!(!device.bdb.is_on_network());
        assert_ne!(device.bdb.zdo().nwk().nib().network_address.0, 0x4321);
        assert_eq!(device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit, 0);
    }

    #[test]
    fn save_reports_write_errors_and_extends_only_a_durable_reservation() {
        let mut ram = RamNvStorage::new();
        write_secured_record(&mut ram, 500);
        let mut device = new_device();
        assert_eq!(device.restore_state(&mut ram), Ok(true));
        let before = device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit;
        // Consume most of the reservation.
        let current = before - 10;
        device
            .bdb
            .zdo_mut()
            .nwk_mut()
            .nib_mut()
            .set_frame_counter_reservation(current, before);

        let mut failing = FailingItemNv {
            inner: ram,
            fail: NvItemId::NwkFrameCounter,
        };
        assert_eq!(device.save_state(&mut failing), Err(NvError::HardwareError));
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            before,
            "a reservation must not grow past what is durably stored"
        );

        let mut ram = failing.inner;
        assert_eq!(device.save_state(&mut ram), Ok(()));
        let extended = current + super::LEGACY_NV_FRAME_COUNTER_RESERVATION;
        assert_eq!(
            device.bdb.zdo().nwk().nib().outgoing_frame_counter_limit,
            extended
        );
        assert_eq!(stored_counter(&mut ram), extended);

        // Any later item failure is reported, not swallowed.
        let mut failing = FailingItemNv {
            inner: ram,
            fail: NvItemId::BdbNodeIsOnNetwork,
        };
        assert_eq!(device.save_state(&mut failing), Err(NvError::HardwareError));
    }
}

// Kept at the end of the file: inserting code above existing functions
// shifts their panic-location line numbers and changes every image built
// from this crate.
impl<M: MacDriver, R: crate::role::DeviceRole> ZigbeeDevice<M, R> {
    /// Start (or with `0` stop) local identification on `endpoint`, as if
    /// IdentifyTime had been written to `seconds` — for example from a
    /// product button. Returns `false` when the endpoint has no Identify
    /// server cluster. The time counts down in [`tick`](Self::tick) like a
    /// remotely started identify.
    pub fn start_identify(&mut self, endpoint: u8, seconds: u16) -> bool {
        self.identify_clusters
            .iter_mut()
            .find(|entry| entry.endpoint == endpoint)
            .is_some_and(|entry| {
                entry
                    .cluster
                    .attributes_mut()
                    .set_raw(
                        zigbee_zcl::clusters::identify::ATTR_IDENTIFY_TIME,
                        zigbee_zcl::data_types::ZclValue::U16(seconds),
                    )
                    .is_ok()
            })
    }
}

#[cfg(test)]
mod start_identify_tests {
    use super::ZigbeeDevice;
    use zigbee_mac::mock::MockMac;
    use zigbee_zcl::data_types::ZclValue;

    const IEEE_ADDRESS: [u8; 8] = [0x02, 0x49, 0x44, 0x45, 0x4E, 0x54, 0x30, 0x31];

    fn identify_time(device: &ZigbeeDevice<MockMac>, endpoint: u8) -> Option<ZclValue> {
        let clusters: [crate::ClusterRef<'_>; 0] = [];
        device
            .with_cluster(endpoint, crate::ClusterId::IDENTIFY, &clusters, |cluster| {
                cluster
                    .attributes()
                    .get(zigbee_zcl::AttributeId(0x0000))
                    .cloned()
            })
            .flatten()
    }

    /// A local identify request behaves like a written IdentifyTime and only
    /// reaches an endpoint that declares the Identify server.
    #[test]
    fn start_identify_sets_and_ticks_the_local_identify_time() {
        let mut device = ZigbeeDevice::builder(MockMac::new(IEEE_ADDRESS))
            .endpoint(1, 0x0104, zigbee_zcl::DeviceId(0x0008), |ep| {
                ep.cluster_server(crate::ClusterId::IDENTIFY)
            })
            .endpoint(2, 0x0104, zigbee_zcl::DeviceId(0x000C), |ep| {
                ep.cluster_server(crate::ClusterId::ANALOG_INPUT)
            })
            .build();
        assert!(!device.is_identifying(1));
        assert!(device.start_identify(1, 10));
        assert!(device.is_identifying(1));
        assert_eq!(identify_time(&device, 1), Some(ZclValue::U16(10)));
        device.tick_identify_clusters(4);
        assert_eq!(identify_time(&device, 1), Some(ZclValue::U16(6)));
        assert!(!device.start_identify(2, 10), "no Identify on endpoint 2");
        assert!(!device.start_identify(9, 10), "no endpoint 9");
        assert!(device.start_identify(1, 0));
        assert!(!device.is_identifying(1));
    }
}

/// Raw APS indications for an external host (declared last, see above).
#[cfg(feature = "host-passthrough")]
pub mod host_passthrough;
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

/// Combo GP Pairing Configuration and Translation Table, end to end.
#[cfg(all(test, feature = "router", feature = "green-power-translation-table"))]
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

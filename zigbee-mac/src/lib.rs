//! IEEE 802.15.4 MAC abstraction layer for zigbee-rs.
//!
//! This crate defines the `MacDriver` trait — the single abstraction boundary
//! between platform-specific 802.15.4 radio hardware and the platform-independent
//! Zigbee stack (NWK, APS, ZCL, BDB).
//!
//! Each hardware platform implements `MacDriver` once (~500 lines). The entire
//! upper stack is built against this trait and never touches hardware directly.
//!
//! # Architecture
//!
//! ```text
//! ┌─────────────────────────────────────────┐
//! │  Zigbee Stack (NWK / APS / ZCL / BDB)   │  platform-independent
//! └────────────────┬────────────────────────┘
//!                  │ MacDriver trait
//! ┌────────────────┴────────────────────────┐
//! │  MAC backends: esp / nrf / bl702 / …     │  platform-specific
//! └─────────────────────────────────────────┘
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod ack_pending;
#[cfg(any(test, feature = "fem"))]
pub mod fem;
#[cfg(any(test, feature = "fem"))]
pub mod fem_phy;
pub mod frames;
#[cfg(feature = "timed-tx")]
pub mod gp_reply;
pub mod lqi;
pub mod phy;
pub mod pib;
pub mod platform;
pub mod primitives;
pub mod soft_mac;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31",
    feature = "esp-shared",
    feature = "nrf52840",
    any(feature = "nrf52833", feature = "cc26x2")
))]
mod aes_kat;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
mod esp_aes;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
mod esp_identity;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31",
    feature = "esp-shared"
))]
mod esp_entropy;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
#[cfg_attr(not(feature = "esp-parent"), allow(dead_code))]
mod esp_cca;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
mod esp_rssi;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
mod esp_phy_track;

#[cfg(any(
    test,
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
mod rx_drain;

#[cfg(any(test, feature = "nrf52840", feature = "nrf52833"))]
mod nrf_aes;

#[cfg(any(test, feature = "nrf-isr-phy"))]
pub mod nrf_ack;

#[cfg(any(test, feature = "nrf-fem"))]
pub mod nrf_fem;

#[cfg(any(
    feature = "esp32c6",
    feature = "esp32h2",
    feature = "esp32c5",
    feature = "esp32s31"
))]
pub mod esp;

/// ESP pieces shared with platform crates outside this one (`esp-shared`):
/// the ESP-IDF radio backend (`esp-idf-radio`) runs the same hardware-RNG
/// health test and the same AES-128 known-answer vectors as the esp-hal
/// backend (`esp`).
#[cfg(feature = "esp-shared")]
pub mod esp_shared {
    /// FIPS-197 C.1 and SP 800-38A F.1.1 AES-128 vectors
    /// `(key, plaintext, ciphertext)` that every hardware AES engine of this
    /// crate must reproduce before it is used.
    pub use crate::aes_kat::AES_128_KATS;
    /// Health-checked RNG word stream and its failure (see the module
    /// documentation of `esp_entropy`): start-up test plus repetition count
    /// test, final until reset.
    pub use crate::esp_entropy::{Entropy, Failure as EntropyFailure, STARTUP_WORDS};
}

#[cfg(any(feature = "nrf52840", feature = "nrf52833"))]
pub mod nrf;

#[cfg(feature = "bl702")]
pub mod bl702;

#[cfg(feature = "cc2340")]
pub mod cc2340;

#[cfg(feature = "tlsr8258")]
pub mod telink;

#[cfg(feature = "phy6222")]
pub mod phy6222;

#[cfg(feature = "efr32")]
pub mod efr32;

#[cfg(any(feature = "efr32mg21", feature = "efr32mg22", feature = "efr32mg24"))]
pub mod efr32s2;

#[cfg(feature = "cc26x2")]
pub mod cc26x2;

#[cfg(any(test, feature = "stm32wb"))]
pub mod stm32wb;

#[cfg(any(test, feature = "mock"))]
pub mod mock;

// Re-exports for convenience
pub use phy::{
    AckResult, MAX_PHY_FRAME_LEN, PhyAddressFilter, PhyCapabilities, PhyError, PhyRxFrame,
    PollAckReport, RadioPhy, TxParams,
};
pub use pib::{MacPib, PibAttribute, PibError, PibValue};
pub use platform::{ForwardAesProvider, PlatformServices, WrappingTickExtender};
pub use primitives::*;
pub use soft_mac::{
    AckWaitTx, EndDevice, FullTx, MacRole, Parent, SoftMacCore, SoftwareTx, TxOffload,
};

use zigbee_types::{MacAddress, TxPower};

// ── Error types ─────────────────────────────────────────────────

/// MAC layer error
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacError {
    /// No beacon received during scan
    NoBeacon,
    /// Invalid parameters supplied to primitive
    InvalidParameter,
    /// Radio hardware error
    RadioError,
    /// Channel access failure (CSMA-CA failed)
    ChannelAccessFailure,
    /// No acknowledgement received
    NoAck,
    /// Frame too long for PHY
    FrameTooLong,
    /// Operation not supported by this backend
    Unsupported,
    /// Security processing failed
    SecurityError,
    /// Frame pending in indirect queue
    TransactionOverflow,
    /// Transaction expired before delivery
    TransactionExpired,
    /// Scan already in progress
    ScanInProgress,
    /// Superframe tracking lost
    TrackingOff,
    /// Association denied by coordinator
    AssociationDenied,
    /// PAN at capacity
    PanAtCapacity,
    /// Unknown error
    Other,
    /// No data frame received within timeout
    NoData,
}

// ── The MAC Driver trait ────────────────────────────────────────

/// Abstract async MAC driver — the sole interface between hardware and stack.
///
/// Implementors provide platform-specific 802.15.4 radio access. The trait
/// covers the minimal complete set of MLME/MCPS primitives needed for
/// Zigbee PRO R22 operation as End Device, Router, or Coordinator.
///
/// All methods are async to accommodate interrupt-driven radios with
/// Embassy/async executors. Implementations MUST be safe to call from
/// a single-threaded async executor (no `Send`/`Sync` requirement).
pub trait MacDriver: PlatformServices {
    // ── MLME: Scan ──────────────────────────────────────────

    /// MLME-SCAN.request — perform ED, Active, Passive, or Orphan scan.
    ///
    /// Scans the channels specified in `req.channel_mask` for the given
    /// `req.scan_duration`. Returns discovered PAN descriptors (active/passive)
    /// or energy measurements (ED scan).
    async fn mlme_scan(&mut self, req: MlmeScanRequest) -> Result<MlmeScanConfirm, MacError>;

    // ── MLME: Association ───────────────────────────────────

    /// MLME-ASSOCIATE.request — request association with a coordinator.
    ///
    /// Sends an Association Request command to `req.coord_address` on
    /// `req.channel`. Returns the assigned short address on success.
    async fn mlme_associate(
        &mut self,
        req: MlmeAssociateRequest,
    ) -> Result<MlmeAssociateConfirm, MacError>;

    /// MLME-ASSOCIATE.response — respond to an association indication.
    ///
    /// Only needed for Coordinator/Router roles. Retains the response as a
    /// bounded indirect transaction, sets ACK Frame Pending for the joining
    /// EUI-64, and transmits only after that device sends a matching extended
    /// address Data Request. `Ok(())` confirms queueing, not over-air delivery.
    async fn mlme_associate_response(&mut self, rsp: MlmeAssociateResponse)
    -> Result<(), MacError>;

    /// Transmit an on-demand beacon after a Beacon Request.
    ///
    /// Backends that cannot act as a parent retain an unsupported default.
    async fn mlme_beacon_response(&mut self, _rsp: MlmeBeaconResponse) -> Result<(), MacError> {
        Err(MacError::Unsupported)
    }

    /// MLME-DISASSOCIATE.request — leave the PAN.
    async fn mlme_disassociate(&mut self, req: MlmeDisassociateRequest) -> Result<(), MacError>;

    // ── MLME: Start / Reset ─────────────────────────────────

    /// MLME-RESET.request — reset MAC to default state.
    ///
    /// If `set_default_pib` is true, all PIB attributes are reset to defaults.
    fn mlme_reset(&mut self, set_default_pib: bool) -> Result<(), MacError>;

    /// MLME-START.request — start a PAN (coordinator) or begin transmitting
    /// beacons (router). End devices do not use this.
    async fn mlme_start(&mut self, req: MlmeStartRequest) -> Result<(), MacError>;

    // ── MLME: PIB access ────────────────────────────────────

    /// MLME-GET.request — read a MAC PIB attribute.
    async fn mlme_get(&self, attr: PibAttribute) -> Result<PibValue, MacError>;

    /// MLME-SET.request — write a MAC PIB attribute.
    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue) -> Result<(), MacError>;

    // ── MLME: Orphan / Sync / Poll ──────────────────────────

    /// MLME-POLL.request — request data from coordinator (for sleepy devices).
    ///
    /// Sends a Data Request command to the coordinator and waits for
    /// any pending indirect frame.
    async fn mlme_poll(&mut self) -> Result<Option<MacFrame>, MacError>;

    /// MLME-POLL of a joined end device that knows its short address.
    ///
    /// Like [`Self::mlme_poll`], but a backend that follows an empty
    /// short-source poll with a second, extended-source one
    /// ([`crate::RadioPhy::POLL_EXTENDED_FALLBACK`]) does not: a parent keys
    /// the frames of a joined child by its short address. The EUI-64 poll
    /// only retrieves what a parent queues by extended address while the
    /// child cannot know its short address yet — an Association or Rejoin
    /// Response, some parents' join Transport-Key — so join and rejoin keep
    /// [`Self::mlme_poll`]. Defaults to [`Self::mlme_poll`] (the same
    /// future, no extra state machine).
    fn mlme_poll_joined(&mut self) -> impl Future<Output = Result<Option<MacFrame>, MacError>> {
        self.mlme_poll()
    }

    /// Whether a received data frame waits for the next poll or data
    /// indication. A poll returns one frame, the oldest, so the answer of the
    /// parent can still be here after it.
    fn holds_received_data(&self) -> bool {
        false
    }

    /// MLME-ORPHAN.response — answer an orphan notification from a child.
    ///
    /// A parent that recognises the orphan as its child transmits a
    /// Coordinator Realignment carrying the PAN ID, this device's short
    /// address, the operating channel and the network address the parent
    /// already holds for the orphan (IEEE 802.15.4 §7.3.8, R22 §3.6.1.4.3.2).
    /// With `associated_member == false` the primitive completes without
    /// transmitting anything, as R22 requires.
    ///
    /// Backends that cannot act as a parent retain this unsupported default,
    /// so the capability claim stays truthful.
    async fn mlme_orphan_response(&mut self, _rsp: MlmeOrphanResponse) -> Result<(), MacError> {
        Err(MacError::Unsupported)
    }

    /// Poll the coordinator, discarding any response completed after the
    /// supplied timeout.
    async fn mlme_poll_timeout(&mut self, timeout_us: u32) -> Result<Option<MacFrame>, MacError> {
        let started = self.monotonic_micros();
        let result = self.mlme_poll().await?;
        if self.monotonic_micros().wrapping_sub(started) >= timeout_us {
            Ok(None)
        } else {
            Ok(result)
        }
    }

    // ── MCPS: Data service ──────────────────────────────────

    /// MCPS-DATA.request — transmit a MAC frame.
    ///
    /// Sends `req.payload` to `req.dst_address` with the specified options
    /// (ack request, security, etc.). Returns TX confirmation.
    async fn mcps_data(&mut self, req: McpsDataRequest<'_>) -> Result<McpsDataConfirm, MacError>;

    /// MCPS-DATA.indication — receive the next incoming MAC frame.
    ///
    /// Blocks until a frame is received from the radio. The caller is
    /// responsible for filtering by frame type / addressing.
    async fn mcps_data_indication(&mut self) -> Result<McpsDataIndication, MacError>;

    /// Receive the next incoming MAC frame before `timeout_us` expires.
    ///
    /// Unlike [`Self::mcps_data_indication`], this primitive must not block
    /// beyond the supplied timeout and returns [`MacError::NoData`] when the
    /// deadline expires.
    async fn mcps_data_indication_timeout(
        &mut self,
        timeout_us: u32,
    ) -> Result<McpsDataIndication, MacError>;

    /// [`Self::mcps_data_indication_timeout`] for a parent's service window
    /// (the runtime's receive between two parent-command batches): a MAC
    /// may also end it early, as [`MacError::NoData`], when a parent
    /// command (a child's Data Request, a joiner's Beacon or Association
    /// Request, an Orphan Notification) is queued, so that the caller
    /// services it at once. A procedure's window (a rejoin or join
    /// response) uses [`Self::mcps_data_indication_timeout`], which such
    /// commands never end. Default: the same as it.
    async fn mcps_data_indication_service_timeout(
        &mut self,
        timeout_us: u32,
    ) -> Result<McpsDataIndication, MacError> {
        self.mcps_data_indication_timeout(timeout_us).await
    }

    /// Configure whether ACKs to Data Requests from `child` carry the Frame
    /// Pending bit.
    ///
    /// The caller owns the indirect transaction queue and must arm this
    /// before the child polls, then clear it after its last queued transaction
    /// is dequeued. Implementations must bound the remembered child set.
    fn set_indirect_data_pending(
        &mut self,
        _child: MacAddress,
        _pending: bool,
    ) -> Result<(), MacError> {
        Err(MacError::Unsupported)
    }

    /// Transmit one indirect transaction already dequeued by the upper layer.
    ///
    /// This is called only after a matching Data Request event. It does not
    /// transfer queue ownership to the backend.
    async fn mcps_indirect_data(
        &mut self,
        _req: McpsDataRequest<'_>,
    ) -> Result<McpsDataConfirm, MacError> {
        Err(MacError::Unsupported)
    }

    // ── MAC management/command events ─────────────────────

    /// Receive the next MAC command event independently of MCPS data.
    ///
    /// Backends that do not expose command frames retain their existing
    /// behavior through this default no-event implementation.
    async fn mac_command_event(&mut self) -> Result<MacCommandEvent, MacError> {
        Err(MacError::NoData)
    }

    /// Receive a MAC command event before `timeout_us` expires.
    ///
    /// Implementations must retain any normal data frame observed while
    /// waiting so it remains available through `mcps_data_indication`.
    async fn mac_command_event_timeout(
        &mut self,
        _timeout_us: u32,
    ) -> Result<MacCommandEvent, MacError> {
        self.mac_command_event().await
    }

    // ── Timed transmission (`timed-tx`) ─────────────────────

    /// Whether [`Self::transmit_raw_at`] works and received payloads carry
    /// [`MacFrame::rx_end_us`].
    #[cfg(feature = "timed-tx")]
    fn timed_tx_supported(&self) -> bool {
        false
    }

    /// Transmit a complete MAC frame (without FCS) starting at `at_us`
    /// ([`PlatformServices::monotonic_micros`] time), without CSMA-CA and
    /// without an ACK request; see [`RadioPhy::transmit_at`]. A missed
    /// instant is [`MacError::TransactionExpired`]; nothing was sent.
    #[cfg(feature = "timed-tx")]
    async fn transmit_raw_at(&mut self, _frame: &[u8], _at_us: u32) -> Result<(), MacError> {
        Err(MacError::Unsupported)
    }

    /// Arm a Green Power TempMaster reply in the radio: `frame` (a MAC frame
    /// without FCS) is started `offset_us` after the end of the next
    /// unprotected rxAfterTx GPDF from SrcID `src_id`, by the radio's own
    /// receive and timer interrupts (see [`gp_reply`]). Replaces an armed
    /// reply. [`MacError::Unsupported`] when the radio cannot; the caller
    /// then relies on [`Self::transmit_raw_at`] from the task.
    #[cfg(feature = "timed-tx")]
    fn arm_gp_reply(
        &mut self,
        _src_id: u32,
        _frame: &[u8],
        _offset_us: u32,
    ) -> Result<(), MacError> {
        Err(MacError::Unsupported)
    }

    /// Cancel an armed reply.
    #[cfg(feature = "timed-tx")]
    fn disarm_gp_reply(&mut self) {}

    /// What became of the last armed reply that was triggered, once.
    #[cfg(feature = "timed-tx")]
    fn take_gp_reply_outcome(&mut self) -> Option<gp_reply::GpReplyOutcome> {
        None
    }

    // ── Diagnostics ─────────────────────────────────────────

    /// IEEE 802.15.4 retransmissions rejected since boot (wrapping): an
    /// acknowledged data frame to this device repeated by its sender with the
    /// same source address and DSN shortly after (the sender missed the ACK),
    /// acknowledged again and dropped instead of being indicated twice.
    /// `None` when the backend does not detect them.
    fn rx_retransmissions_rejected(&self) -> Option<u32> {
        None
    }

    /// Whether a pending [`Self::mcps_data_indication_timeout`] future may be
    /// dropped before it completes with nothing lost and no MAC timing cut:
    /// it then only waits for a frame (an Imm-Ack is the radio's own; no
    /// software ACK or other transmission is in progress inside it), a frame
    /// already received stays queued for the next call, and the radio keeps
    /// receiving.
    ///
    /// The stack ends an idle receive wait early this way when its owner
    /// asks (an NCP's host link, `zigbee-runtime` `host-wake`); a backend
    /// that answers `false` (the default) always runs its window to the end.
    fn data_indication_wait_cancel_safe(&self) -> bool {
        false
    }

    // ── Capability queries ──────────────────────────────────

    /// Returns the hardware capabilities of this MAC backend.
    fn capabilities(&self) -> MacCapabilities;
}

// ── Capability descriptor ───────────────────────────────────────

/// What this MAC backend can do — lets the stack adapt behavior.
#[derive(Debug, Clone, Copy)]
pub struct MacCapabilities {
    /// Can act as PAN coordinator (start network, assign addresses)
    pub coordinator: bool,
    /// Can act as router (relay frames)
    pub router: bool,
    /// Whether the backend performs autonomous MAC-level 802.15.4 security
    /// in hardware (frame encryption/authentication offloaded to the radio).
    ///
    /// This is **not** a "the silicon has an AES block" flag: a backend whose
    /// portable Rust stack still performs Zigbee CCM* itself — even when it
    /// sources the block cipher from a hardware accelerator via
    /// `ForwardAesProvider` — reports `false`.
    pub hardware_security: bool,
    /// Maximum frame payload size (typically 127 - overhead)
    pub max_payload: u16,
    /// Supported TX power range
    pub tx_power_min: TxPower,
    pub tx_power_max: TxPower,
}

impl MacCapabilities {
    /// Capabilities for a backend that does **not** implement the sealed
    /// [`ParentMacDriver`] parent primitives.
    ///
    /// [`coordinator`](Self::coordinator) and [`router`](Self::router) are
    /// forced to `false` because a backend that retains the
    /// `Unsupported`/`NoData` [`MacDriver`] defaults for
    /// `mlme_associate_response`, `mlme_beacon_response`,
    /// `mlme_orphan_response`, `set_indirect_data_pending`,
    /// `mcps_indirect_data` and `mac_command_event` can neither relay for a
    /// network nor admit children.
    ///
    /// This matters beyond documentation: the runtime activates parent
    /// servicing on `capabilities().router` / `.coordinator`, and
    /// `zigbee-bdb` network formation is gated on `.coordinator`. A backend
    /// that reported `router: true` while keeping the defaults would arm
    /// parent mode over primitives that can only fail — so the claim is made
    /// unrepresentable here rather than repeated as a literal in every
    /// backend.
    ///
    /// A backend that gains real parent primitives (and therefore
    /// `ParentMacDriver`) must stop using this constructor and state its
    /// capabilities explicitly, which is the point at which the claim is
    /// reviewed.
    pub const fn non_parent(
        max_payload: u16,
        tx_power_min: TxPower,
        tx_power_max: TxPower,
    ) -> Self {
        Self {
            coordinator: false,
            router: false,
            // Every in-tree backend performs Zigbee CCM* in the portable Rust
            // stack, so none offloads autonomous MAC-level security. A
            // backend that genuinely does must not use this constructor.
            hardware_security: false,
            max_payload,
            tx_power_min,
            tx_power_max,
        }
    }
}

// ── Parent-side capability boundary ─────────────────────────────

/// Capability marker for a MAC backend that genuinely implements the
/// parent-side 802.15.4 operations required to accept and serve children.
///
/// The base [`MacDriver`] trait keeps `mlme_beacon_response`,
/// `set_indirect_data_pending`, `mcps_indirect_data`,
/// `mac_command_event`, `mac_command_event_timeout` and
/// `mlme_orphan_response` as `Unsupported`/`NoData` defaults so that an
/// **end-device** backend needs to implement only [`MacDriver`]. Implementing
/// `ParentMacDriver` is an explicit, *truthful* assertion that a backend
/// overrides those parent primitives with real behavior:
///
/// - on-demand beacon response to a Beacon Request,
/// - association indication → response with ACK Frame Pending,
/// - child Data Request events with indirect (frame-pending) delivery,
/// - orphan notification indication → Coordinator Realignment response.
///
/// A backend that only satisfies the [`MacDriver`] defaults (returning
/// `Unsupported`/`NoData`) **must not** implement this trait, so a router role
/// cannot be constructed on top of a MAC that cannot parent. This keeps a
/// platform's capability claim honest and lets the runtime bound router
/// construction on a genuine parent MAC rather than the Cargo `router` feature
/// alone.
///
/// # Sealed, audited capability assertion — not compiler proof
///
/// `ParentMacDriver` is **sealed**: its private `SealedParent` supertrait can
/// only be named inside this crate, so the trait can be implemented **only by
/// in-tree MAC backends** whose parent primitives have actually been reviewed.
/// This is deliberately an *audited assertion*, not a mechanical proof — the
/// type system cannot verify that a backend truly answers Beacon Requests,
/// associates children and delivers indirect data, so sealing prevents an
/// arbitrary downstream crate from falsely claiming the capability to unlock
/// router construction. Adding a new parent backend therefore requires an
/// in-crate `impl sealed::SealedParent` plus `impl ParentMacDriver`, which is
/// the point at which the parent behaviour is reviewed.
///
/// The trait carries no additional methods in this phase: it is a compile-time
/// capability boundary layered over the existing [`MacDriver`] surface. Moving
/// the parent primitive *declarations* out of [`MacDriver`] and into this
/// trait is deferred to a later slice (it ripples through every backend and the
/// feature-gated `receive`/`tick` parent interleaving).
pub trait ParentMacDriver: MacDriver + sealed::SealedParent {}

pub(crate) mod sealed {
    /// Seals [`ParentMacDriver`](super::ParentMacDriver) to in-tree backends.
    ///
    /// Only backends defined in this crate can name and implement this trait,
    /// so the parent-capability assertion cannot be forged by a downstream
    /// crate. See the `ParentMacDriver` docs for why this is an audited
    /// assertion rather than a compiler-checked proof.
    pub trait SealedParent {}
}

/// `Some(indication)` for a frame received from the PHY. With `rx-rssi` the
/// indication's payload also carries the frame's RSSI; without it this is
/// exactly `Some(indication)`.
#[cfg(feature = "rx-rssi")]
macro_rules! rx_indication {
    ($frame:expr, $indication:expr) => {{
        let mut indication = $indication;
        indication.payload.set_rssi_dbm($frame.rssi_dbm);
        Some(indication)
    }};
}
#[cfg(not(feature = "rx-rssi"))]
macro_rules! rx_indication {
    ($frame:expr, $indication:expr) => {
        Some($indication)
    };
}
pub(crate) use rx_indication;

/// Store a received frame's RSSI (`rx-rssi`); without the feature the
/// arguments are not evaluated and no code is generated.
#[cfg(feature = "rx-rssi")]
#[allow(unused_macros)]
macro_rules! rx_rssi {
    ($frame:expr, $rssi_dbm:expr) => {
        $frame.rssi_dbm = $rssi_dbm
    };
}
#[cfg(not(feature = "rx-rssi"))]
#[allow(unused_macros)]
macro_rules! rx_rssi {
    ($frame:expr, $rssi_dbm:expr) => {};
}
#[allow(unused_imports)]
pub(crate) use rx_rssi;

#[cfg(feature = "rx-rssi")]
pub use phy::RSSI_UNKNOWN_DBM;

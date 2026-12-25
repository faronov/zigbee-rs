//! Zigbee PRO R22 Base Device Behavior (BDB) commissioning layer (v3.0.1).
//!
//! BDB defines standardised commissioning methods for Zigbee 3.0 devices:
//!
//! | Method              | Module              | BDB spec |
//! |---------------------|---------------------|----------|
//! | Network Steering    | [`steering`]        | §§8.1–8.2 |
//! | Network Formation   | [`formation`]       | §8.3     |
//! | Finding & Binding   | [`finding_binding`] | §§8.4–8.5 |
//! | Touchlink           | `touchlink` feature | §§8.6–8.7 |
//!
//! # Architecture
//! ```text
//! ┌──────────────────────────────────────┐
//! │  Application                         │
//! └──────────────┬───────────────────────┘
//!                │ BDB commissioning API
//! ┌──────────────┴───────────────────────┐
//! │  BDB Layer (this crate)              │
//! │  ├── state_machine: top-level FSM    │
//! │  ├── steering: join existing network │
//! │  ├── formation: create network       │
//! │  ├── finding_binding: EZ-Mode F&B    │
//! │  ├── touchlink: experimental feature │
//! │  └── attributes: BDB attributes      │
//! └──────────────┬───────────────────────┘
//!                │ ZDP services / NLME-*
//! ┌──────────────┴───────────────────────┐
//! │  ZDO Layer (zigbee-zdo)              │
//! └──────────────────────────────────────┘
//! ```

#![no_std]
#![allow(async_fn_in_trait)]

pub mod attributes;
#[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
pub mod finding_binding;
#[cfg(any(not(feature = "end-device"), feature = "formation", test))]
pub mod formation;
pub mod security_persistence;
pub mod state_machine;
pub mod steering;
#[cfg(feature = "centralized-tclk")]
pub mod tclk_exchange;
#[cfg(feature = "touchlink")]
pub mod touchlink;
#[cfg(feature = "trust-center")]
pub mod trust_center;

use zigbee_mac::MacDriver;
use zigbee_zdo::ZdoLayer;

pub use attributes::{BdbAttributes, NodeJoinLinkKeyType};
pub use security_persistence::{
    CounterReservation, FRAME_COUNTER_RESERVATION_SIZE, NetworkSecurityState, SecurityPersistence,
    SecurityPersistenceError, TrustCenterLinkKeyState,
};
pub use state_machine::{BdbState, CommissioningMode};
#[cfg(feature = "centralized-tclk")]
pub use tclk_exchange::{TclkExchange, TclkProgress, TclkStage};

// ── BDB status codes ────────────────────────────────────────

/// BDB commissioning status (BDB spec Table 4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum BdbStatus {
    /// Commissioning completed successfully
    Success = 0x00,
    /// Commissioning is currently in progress
    InProgress = 0x01,
    /// The node is not on a network (for operations that require it)
    NotOnNetwork = 0x02,
    /// The operation is not supported by this device type
    NotPermitted = 0x03,
    /// No scan response — no beacons received during steering
    NoScanResponse = 0x04,
    /// Network formation failed
    FormationFailure = 0x05,
    /// Network steering failed after all retries
    SteeringFailure = 0x06,
    /// No Identify Query response during Finding & Binding
    NoIdentifyResponse = 0x07,
    /// Binding table full or cluster matching failed
    BindingTableFull = 0x08,
    /// Touchlink commissioning failed or not supported
    TouchlinkFailure = 0x09,
    /// Target device is not in identifying mode
    TargetFailure = 0x0A,
    /// Operation timed out
    Timeout = 0x0B,
    /// Trust Center link-key exchange failed
    TrustCenterLinkKeyExchangeFailure = 0x0C,
    /// Security state could not be durably persisted.
    PersistenceFailure = 0x0D,
}

/// Last significant stage reached by off-network steering.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum SteeringStage {
    #[default]
    Idle = 0,
    Scanning = 1,
    Joining = 2,
    WaitingForTransportKey = 3,
    TransportKeyReceived = 4,
    Announcing = 5,
    VerifyingLinkKey = 6,
    Complete = 7,
    NoNetworks = 8,
    NoJoinCandidate = 9,
    JoinFailed = 10,
    TransportKeyMissing = 11,
    RequestingTrustCenterLinkKey = 12,
    WaitingForTrustCenterLinkKey = 13,
    WaitingForConfirmKey = 14,
    TrustCenterLinkKeyExchangeFailed = 15,
    QueryingTrustCenterNodeDescriptor = 16,
    PersistenceFailed = 17,
    PermitJoiningFailed = 18,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum KeyFrameResult {
    #[default]
    None = 0,
    NwkParseFailed = 1,
    SecuredNoActiveKey = 2,
    SecurityHeaderParseFailed = 3,
    ActiveKeyDecryptFailed = 4,
    UnsecuredAps = 5,
    ApsProcessedNoKey = 6,
    KeyInstalled = 7,
}

/// Compact steering telemetry that remains valid after a failed join attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SteeringDiagnostics {
    pub stage: SteeringStage,
    pub attempt_started_us: u32,
    pub association_complete_us: u32,
    pub transport_key_received_us: u32,
    pub security_reserved_us: u32,
    pub device_annce_sent_us: u32,
    pub network_up_us: u32,
    pub tclk_complete_us: u32,
    pub scan_requests: u16,
    pub networks_discovered: u16,
    pub permit_closed_rejects: u16,
    pub join_attempts: u16,
    pub join_successes: u16,
    pub last_join_status: u8,
    pub channel: u8,
    pub pan_id: u16,
    pub parent_address: u16,
    pub parent_lqi: u8,
    pub parent_depth: u8,
    pub assigned_address: u16,
    pub passive_rx_frames: u16,
    pub poll_attempts: u16,
    pub poll_data_frames: u16,
    pub poll_errors: u16,
    pub last_frame_len: u8,
    pub last_frame_prefix: [u8; 16],
    pub nwk_header_len: u8,
    pub nwk_security: bool,
    pub key_frame_result: KeyFrameResult,
    pub transport_key_received: bool,
    pub device_annce_attempts: u8,
    pub device_annce_failures: u8,
    pub verify_key_attempts: u16,
    pub verify_key_successes: u16,
    pub verify_key_error: u8,
    pub request_key_attempts: u16,
    pub request_key_send_successes: u16,
    pub request_key_send_failures: u16,
    pub request_key_error: u8,
    pub node_desc_requests: u16,
    pub node_desc_send_failures: u16,
    pub node_desc_responses: u16,
    pub node_desc_timeouts: u16,
    pub node_desc_parse_failures: u16,
    pub last_node_desc_status: u8,
    pub trust_center_server_mask: u16,
    pub trust_center_stack_revision: u8,
    pub tclk_installations: u16,
    pub confirm_key_frames: u32,
    pub confirm_key_successes: u32,
    pub confirm_key_rejections: u32,
    pub last_confirm_key_status: u8,
}

impl SteeringDiagnostics {
    /// `true` when steering stopped after every `Device_annce` attempt failed.
    pub const fn device_annce_exhausted(&self) -> bool {
        matches!(self.stage, SteeringStage::Announcing)
            && self.device_annce_attempts != 0
            && self.device_annce_attempts == self.device_annce_failures
    }
}

// ── BDB layer ───────────────────────────────────────────────

/// The BDB commissioning layer — wraps the ZDO layer and drives
/// the Zigbee 3.0 commissioning state machine.
///
/// Generic over `M: MacDriver` — the hardware-specific MAC.
///
/// # Usage
/// ```rust,ignore
/// let bdb = BdbLayer::new(zdo_layer);
/// bdb.initialize()?;
/// bdb.commission().await?;
/// while bdb.tclk_exchange_active() {
///     // Process normal incoming stack traffic, then:
///     bdb.advance_tclk_exchange(None).await;
/// }
/// ```
pub struct BdbLayer<M: MacDriver> {
    zdo: ZdoLayer<M>,
    attributes: BdbAttributes,
    state: BdbState,
    steering_diagnostics: SteeringDiagnostics,
    /// Pending Find & Bind target request: (endpoint, identify_time_secs).
    #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
    pub fb_target_request: Option<(u8, u16)>,
    /// Remaining Find & Bind target Identify interval, armed only after the
    /// runtime has applied [`Self::fb_target_request`] to the ZCL cluster.
    #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
    fb_target_remaining: Option<u16>,
    /// Collected F&B identify query responses: (nwk_addr, endpoint).
    #[cfg(any(feature = "finding-binding", test))]
    pub fb_identify_responses: heapless::Vec<(u16, u8), 8>,
    /// F&B initiator window — seconds remaining to collect responses.
    /// When > 0, the initiator is waiting for Identify Query Responses.
    #[cfg(any(feature = "finding-binding", test))]
    pub fb_window_remaining: u16,
    /// Endpoint being used for F&B initiator procedure.
    #[cfg(any(feature = "finding-binding", test))]
    fb_initiator_endpoint: u8,
    /// Current stage of the event-driven F&B initiator descriptor/binding
    /// state machine. `Idle` when no initiator procedure is running.
    #[cfg(any(feature = "finding-binding", test))]
    fb_stage: finding_binding::FbStage,
    /// Deduplicated (nwk_addr, endpoint) targets still to be processed after
    /// the identify-response collection window closed.
    #[cfg(any(feature = "finding-binding", test))]
    fb_targets: heapless::Vec<finding_binding::FbTarget, 8>,
    /// The target currently being resolved/bound (IEEE lookup → Simple_Desc →
    /// binding), if any.
    #[cfg(any(feature = "finding-binding", test))]
    fb_current: Option<finding_binding::FbTarget>,
    /// IEEE address resolved for `fb_current`, once known. Never a `[0; 8]`
    /// placeholder — a unicast binding is only created once this is `Some`.
    #[cfg(any(feature = "finding-binding", test))]
    fb_current_ieee: Option<zigbee_types::IeeeAddress>,
    /// In-flight event-driven unique Trust Center link-key exchange.
    ///
    /// Armed after network-up + `Device_annce`; advanced one bounded step per
    /// tick/poll via [`BdbLayer::advance_tclk_exchange`]. `None` when no
    /// post-network commissioning security handshake is pending.
    #[cfg(feature = "centralized-tclk")]
    tclk_exchange: Option<TclkExchange>,
    /// The next previous-network rejoin scans the widened BDB channel sets
    /// instead of only the last operating channel (set after a failure).
    rejoin_scan_widened: bool,
    /// Primary and secondary channel set of the product: see
    /// [`Self::set_channel_sets`].
    product_channels: [zigbee_types::ChannelMask; 2],
}

/// What a product has that does not choose.
const DEFAULT_CHANNELS: [zigbee_types::ChannelMask; 2] = [
    attributes::BDB_PRIMARY_CHANNEL_SET,
    attributes::BDB_SECONDARY_CHANNEL_SET,
];

impl<M: MacDriver> BdbLayer<M> {
    /// Create a new BDB layer wrapping the given ZDO layer.
    #[inline(never)]
    pub fn new(zdo: ZdoLayer<M>) -> Self {
        Self {
            zdo,
            attributes: BdbAttributes::default(),
            state: BdbState::Idle,
            steering_diagnostics: SteeringDiagnostics::default(),
            #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
            fb_target_request: None,
            #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
            fb_target_remaining: None,
            #[cfg(any(feature = "finding-binding", test))]
            fb_identify_responses: heapless::Vec::new(),
            #[cfg(any(feature = "finding-binding", test))]
            fb_window_remaining: 0,
            #[cfg(any(feature = "finding-binding", test))]
            fb_initiator_endpoint: 0,
            #[cfg(any(feature = "finding-binding", test))]
            fb_stage: finding_binding::FbStage::Idle,
            #[cfg(any(feature = "finding-binding", test))]
            fb_targets: heapless::Vec::new(),
            #[cfg(any(feature = "finding-binding", test))]
            fb_current: None,
            #[cfg(any(feature = "finding-binding", test))]
            fb_current_ieee: None,
            #[cfg(feature = "centralized-tclk")]
            tclk_exchange: None,
            rejoin_scan_widened: false,
            product_channels: DEFAULT_CHANNELS,
        }
    }

    /// Construct a BDB layer directly into caller-provided storage.
    ///
    /// # Safety
    /// `slot` must point to valid, properly aligned, uninitialized storage for `Self`.
    #[inline(never)]
    pub unsafe fn write_into(slot: *mut Self, mac: M, device_type: zigbee_nwk::DeviceType) {
        unsafe {
            ZdoLayer::write_into(core::ptr::addr_of_mut!((*slot).zdo), mac, device_type);
            core::ptr::addr_of_mut!((*slot).attributes).write(BdbAttributes::default());
            core::ptr::addr_of_mut!((*slot).state).write(BdbState::Idle);
            core::ptr::addr_of_mut!((*slot).steering_diagnostics)
                .write(SteeringDiagnostics::default());
            #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
            {
                core::ptr::addr_of_mut!((*slot).fb_target_request).write(None);
                core::ptr::addr_of_mut!((*slot).fb_target_remaining).write(None);
            }
            #[cfg(any(feature = "finding-binding", test))]
            {
                core::ptr::addr_of_mut!((*slot).fb_identify_responses).write(heapless::Vec::new());
                core::ptr::addr_of_mut!((*slot).fb_window_remaining).write(0);
                core::ptr::addr_of_mut!((*slot).fb_initiator_endpoint).write(0);
                core::ptr::addr_of_mut!((*slot).fb_stage).write(finding_binding::FbStage::Idle);
                core::ptr::addr_of_mut!((*slot).fb_targets).write(heapless::Vec::new());
                core::ptr::addr_of_mut!((*slot).fb_current).write(None);
                core::ptr::addr_of_mut!((*slot).fb_current_ieee).write(None);
            }
            #[cfg(feature = "centralized-tclk")]
            core::ptr::addr_of_mut!((*slot).tclk_exchange).write(None);
            core::ptr::addr_of_mut!((*slot).rejoin_scan_widened).write(false);
            core::ptr::addr_of_mut!((*slot).product_channels).write(DEFAULT_CHANNELS);
        }
    }

    // ── Layer access ────────────────────────────────────────

    pub fn zdo(&self) -> &ZdoLayer<M> {
        &self.zdo
    }

    pub fn zdo_mut(&mut self) -> &mut ZdoLayer<M> {
        &mut self.zdo
    }

    pub fn attributes(&self) -> &BdbAttributes {
        &self.attributes
    }

    pub fn attributes_mut(&mut self) -> &mut BdbAttributes {
        &mut self.attributes
    }

    pub fn state(&self) -> &BdbState {
        &self.state
    }

    pub fn steering_diagnostics(&self) -> SteeringDiagnostics {
        self.steering_diagnostics
    }

    /// Whether the device is currently on a Zigbee network.
    pub fn is_on_network(&self) -> bool {
        self.attributes.node_is_on_a_network
    }

    /// Choose the channels of the product: for now, and for the time after each
    /// Leave and factory reset. Without a call these are the BDB defaults.
    ///
    /// The sets in [`Self::attributes`] are those in use. A resumed network or a
    /// host narrows them there, and [`Self::restore_channel_sets`] ends that.
    pub fn set_channel_sets(
        &mut self,
        primary: zigbee_types::ChannelMask,
        secondary: zigbee_types::ChannelMask,
    ) {
        self.product_channels = [primary, secondary];
        self.restore_channel_sets();
    }

    /// The network that narrowed the channels in use is left for good.
    pub fn restore_channel_sets(&mut self) {
        [
            self.attributes.primary_channel_set,
            self.attributes.secondary_channel_set,
        ] = self.product_channels;
    }

    /// Reset BDB attributes to factory defaults.
    ///
    /// Called as part of factory reset — restores the BDB attributes
    /// to their default values and clears internal F&B state. The channel sets
    /// go back to those of [`Self::set_channel_sets`].
    pub fn reset_attributes(&mut self) {
        // Never leak a pending ZDO request-response slot: cancel it before
        // the F&B state that references it is discarded.
        #[cfg(any(feature = "finding-binding", test))]
        {
            match self.fb_stage {
                finding_binding::FbStage::AwaitIeee { slot, .. }
                | finding_binding::FbStage::AwaitSimpleDesc { slot, .. } => {
                    self.zdo.cancel_pending(slot);
                }
                _ => {}
            }
        }
        self.attributes = BdbAttributes::default();
        self.restore_channel_sets();
        #[cfg(any(feature = "finding-binding", feature = "finding-binding-target", test))]
        {
            self.fb_target_request = None;
            self.fb_target_remaining = None;
        }
        #[cfg(any(feature = "finding-binding", test))]
        {
            self.fb_identify_responses.clear();
            self.fb_window_remaining = 0;
            self.fb_initiator_endpoint = 0;
            self.fb_stage = finding_binding::FbStage::Idle;
            self.fb_targets.clear();
            self.fb_current = None;
            self.fb_current_ieee = None;
        }
        #[cfg(feature = "centralized-tclk")]
        self.discard_tclk_exchange();
        self.state = BdbState::Idle;
    }

    /// Provision this node's install code (joiner side).
    ///
    /// `code` is the full installation code including its trailing
    /// little-endian CRC-16 (8, 10, 14 or 18 bytes). The derived AES-MMO key
    /// becomes the preconfigured Trust Center link key used to decrypt the
    /// initial Transport-Key; after a successful join
    /// `bdbNodeJoinLinkKeyType` reports
    /// `InstallCodeDerivedPreconfiguredLinkKey` and the node still performs
    /// the unique-TCLK Request-Key/Verify-Key exchange (BDB v3.0.1 §10.2.5).
    ///
    /// The Trust Center must hold the same install code for this node.
    /// Requires the `install-code` feature (AES-MMO derivation); images that
    /// provision the derived key directly can use
    /// [`Self::set_preconfigured_tc_link_key`] instead.
    ///
    /// The AES-MMO hash runs on the MAC's AES provider (the platform hardware
    /// engine where one is installed), never on a separate software path.
    #[cfg(feature = "install-code")]
    pub fn set_install_code(&mut self, code: &[u8]) -> Result<(), zigbee_crypto::InstallCodeError> {
        let key = zigbee_crypto::derive_install_code_key_with(
            self.zdo.aps_mut().nwk_mut().mac_mut(),
            code,
        )?;
        self.set_preconfigured_tc_link_key(key);
        Ok(())
    }

    /// Set the preconfigured Trust Center link key used for the next join
    /// (an install-code-derived key or a product-specific key).
    #[cfg(feature = "centralized-tclk")]
    pub fn set_preconfigured_tc_link_key(&mut self, key: zigbee_aps::security::AesKey) {
        self.zdo
            .aps_mut()
            .security_mut()
            .set_default_tc_link_key(key);
    }

    /// Restore the well-known ZigBeeAlliance09 preconfigured link key.
    #[cfg(feature = "centralized-tclk")]
    pub fn clear_install_code(&mut self) {
        self.set_preconfigured_tc_link_key(zigbee_aps::security::DEFAULT_TC_LINK_KEY);
    }

    /// Drop any armed unique-TCLK exchange, releasing the ZDO request-response
    /// slot it may still own (Node_Desc_req) so the bounded pending table
    /// cannot leak across steering attempts or resets.
    #[cfg(feature = "centralized-tclk")]
    pub(crate) fn discard_tclk_exchange(&mut self) {
        if let Some(slot) = self
            .tclk_exchange
            .as_mut()
            .and_then(|exchange| exchange.node_desc_slot.take())
        {
            self.zdo.cancel_pending(slot);
        }
        self.tclk_exchange = None;
    }

    /// Select the scan of the next previous-network rejoin: `false` scans
    /// only the last operating channel, `true` the widened channel sets
    /// (every 2.4 GHz channel when they add nothing to the last channel).
    ///
    /// Each rejoin attempt still flips the selection afterwards; a caller
    /// that drives an explicit staged schedule sets it before every stage.
    pub fn set_rejoin_scan_widened(&mut self, widened: bool) {
        self.rejoin_scan_widened = widened;
    }

    /// Whether an event-driven unique Trust Center link-key exchange is still
    /// running. The runtime uses this to decide when to advance commissioning
    /// security from its tick/poll loop.
    #[cfg(feature = "centralized-tclk")]
    pub fn tclk_exchange_active(&self) -> bool {
        self.tclk_exchange.is_some()
    }

    /// Whether a centralized unique-TCLK exchange is in progress.
    ///
    /// A distributed-security-only build never arms this optional procedure.
    #[cfg(not(feature = "centralized-tclk"))]
    pub const fn tclk_exchange_active(&self) -> bool {
        false
    }

    /// The current stage of the in-flight unique-TCLK exchange, if any.
    #[cfg(feature = "centralized-tclk")]
    pub fn tclk_exchange_stage(&self) -> Option<TclkStage> {
        self.tclk_exchange.as_ref().map(|exchange| exchange.stage)
    }

    /// Arm a unique-TCLK exchange directly, bypassing scan/join, for tests.
    #[cfg(all(test, feature = "centralized-tclk"))]
    pub(crate) fn arm_tclk_exchange_for_test(
        &mut self,
        tc_addr: zigbee_types::ShortAddress,
        tc_ieee: zigbee_types::IeeeAddress,
    ) {
        let now = self.zdo.aps().nwk().mac().monotonic_micros();
        self.attributes.node_is_on_a_network = true;
        let join_key = *self.zdo.aps().security().default_tc_link_key();
        let mut exchange = TclkExchange::new(tc_addr, tc_ieee, now)
            .with_join_link_key(join_key)
            .with_attempts_max(self.attributes.tc_link_key_exchange_attempts_max);
        exchange.baseline_handshake_counters(&self.zdo.aps().security_handshake_stats());
        self.tclk_exchange = Some(exchange);
    }
}

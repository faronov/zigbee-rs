//! The coordinator as the NCP dispatcher sees it.
//!
//! [`CoordinatorPort`] keeps the ZRHP dispatcher ([`crate::Ncp`])
//! independent of the concrete stack composition: the dispatcher answers
//! what it can from snapshots and turns every operation that awaits the
//! stack (formation, resume, transmissions) into an [`Op`] that the
//! platform loop executes with [`crate::Ncp::drive`]. The production
//! implementation over `router_app::TrustCenterCoordinatorApp` is
//! [`crate::tc::TcPort`]; host tests use a model.

use heapless::Vec;

/// Largest unfragmented ASDU the NCP accepts from the host (`max_asdu`).
pub const MAX_ASDU: usize = 82;
/// Largest ASDU forwarded to the host in `EVT_APS_DATA_INDICATION`.
pub const MAX_INDICATION_ASDU: usize = 128;

/// `EVT_NCP_READY.network_state` / `NWK_INIT` response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NetworkState {
    /// No network in NV.
    None = 0,
    /// A network is in NV but not running (waiting for `NWK_INIT`).
    FormedDown = 1,
    /// Running.
    Up = 2,
}

/// `NWK_GET_INFO` fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkInfo {
    pub state: NetworkState,
    pub pan_id: u16,
    pub ext_pan_id: [u8; 8],
    pub channel: u8,
    pub channel_mask: u32,
    pub short: u16,
    pub ieee: [u8; 8],
    pub nwk_update_id: u8,
    pub nwk_manager: u16,
    pub key_seq: u8,
    pub tx_power: i8,
}

/// Outgoing frame counters (`SEC_GET_FRAME_COUNTERS`, `EVT_FC_CHECKPOINT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FrameCounters {
    pub nwk_current: u32,
    /// Durable NWK limit.
    pub nwk_limit: u32,
    pub aps_current: u32,
    /// Durable global APS limit.
    pub aps_limit: u32,
    /// Global APS reservation commits (checkpoint generation).
    pub aps_commits: u32,
}

/// Destination of an outgoing APS frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Destination {
    Group(u16),
    Nwk(u16),
    Ieee([u8; 8]),
    Broadcast(u16),
}

/// A host `APS_DATA_REQUEST` accepted into the APS queue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataRequest {
    pub req_tid: u16,
    pub dst: Destination,
    pub dst_ep: u8,
    pub src_ep: u8,
    pub profile: u16,
    pub cluster: u16,
    /// ZRHP `tx_options` bits (spec 7.3).
    pub tx_options: u8,
    pub radius: u8,
    pub asdu: Vec<u8, MAX_ASDU>,
}

impl DataRequest {
    /// A unicast asking for an APS ACK (`tx_options` bit0): it holds an APS
    /// ACK-table entry until the ACK arrives or its retries run out.
    pub fn needs_aps_ack(&self) -> bool {
        self.tx_options & 0x01 != 0
            && match self.dst {
                Destination::Nwk(nwk) => nwk < 0xFFF8,
                Destination::Ieee(_) => true,
                Destination::Group(_) | Destination::Broadcast(_) => false,
            }
    }
}

/// Outcome of a transmission (`EVT_APS_DATA_CONFIRM`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DataConfirm {
    /// Raw Zigbee status (0 = success).
    pub zb_status: u8,
    pub aps_counter: u8,
    pub dst_nwk: u16,
    /// bit0 APS ACK received.
    pub flags: u8,
}

/// A received APS data frame for the host.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Indication {
    /// `0x01` group, `0x02` unicast, `0x0F` broadcast.
    pub dst_mode: u8,
    pub dst: u16,
    pub dst_ep: u8,
    pub src_nwk: u16,
    pub src_ieee: Option<[u8; 8]>,
    pub src_ep: u8,
    pub profile: u16,
    pub cluster: u16,
    pub aps_secured: bool,
    pub nwk_secured: bool,
    /// Link key of an APS-secured frame ([`key_source`]).
    pub key_source: u8,
    /// ZDO request already answered by the NCP.
    pub handled_by_ncp: bool,
    pub lqi: u8,
    /// Last hop RSSI in dBm; -128 when the radio does not measure it.
    pub rssi: i8,
    pub last_hop_nwk: u16,
    pub aps_counter: u8,
    pub rx_time_ms: u32,
    pub asdu: Vec<u8, MAX_INDICATION_ASDU>,
}

/// A device event for the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceEvent {
    /// `EVT_DEVICE_JOINED`: a Trust Center join decision.
    Joined {
        nwk: u16,
        ieee: [u8; 8],
        /// `0xFFFF` when the parent's short address is unknown.
        parent_nwk: u16,
        /// [`joined`]`::JOIN_*`.
        join_type: u8,
        /// MAC capability of a child of the NCP; 0 when the device joined
        /// through another parent (its `Device_annce` carries it).
        capability: u8,
        /// [`joined`]`::ADMITTED` or [`joined`]`::DENIED`.
        decision: u8,
        /// An admitted association whose network key went out under the
        /// device's `SEC_SET_INSTALL_KEY` admission key (DIAG `0x0506`).
        install_key: bool,
    },
    /// `EVT_DEVICE_LEFT`.
    Left {
        nwk: u16,
        /// All zero when unknown.
        ieee: [u8; 8],
        /// [`left`]`::FLAG_*`.
        flags: u8,
        /// [`left`]`::REASON_*`.
        reason: u8,
    },
    /// `EVT_DEVICE_AUTHORIZED`: 0 network key delivered (the device used
    /// it: its first authenticated Device_annce or Request-Key), 1 unique
    /// TCLK verified, 2 TCLK verification failed.
    Authorized {
        nwk: u16,
        ieee: [u8; 8],
        result: u8,
        /// 0 global default TCLK, 1 a key of the device's own (unique,
        /// install-code or provisioned TCLK).
        link_key_type: u8,
    },
}

/// A MAC Data Request of a child of the NCP (`EVT_CHILD_POLL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChildPoll {
    pub nwk: u16,
    /// `None` when the NCP does not know it.
    pub ieee: Option<[u8; 8]>,
    /// Frame Pending of the MAC ACK to the poll; `None` when the radio
    /// backend does not know it exactly.
    pub ack_frame_pending: Option<bool>,
}

/// A Route Record the NCP accepted as a concentrator (`EVT_ROUTE_RECORD`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RouteRecord {
    /// The device whose path it records.
    pub nwk: u16,
    /// `None` when the NCP does not know it.
    pub ieee: Option<[u8; 8]>,
    /// Relays in Route Record order: the first nearest the device.
    pub relays: heapless::Vec<u16, { zigbee_nwk::routing::MAX_SOURCE_ROUTE_RELAYS }>,
}

/// Route Records not reported to the host since the last
/// [`CoordinatorPort::take_route_record_counts`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RouteRecordCounts {
    /// Within the device's interval with its path unchanged.
    pub suppressed: u32,
    /// Due, but lost in the stack's bounded queue.
    pub dropped: u32,
}

/// Formation parameters from `NWK_FORM` (zero/`FFFF` = NCP chooses).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FormParams {
    pub channel_mask: u32,
    pub pan_id: u16,
    pub ext_pan_id: [u8; 8],
    pub network_key: [u8; 16],
    pub key_seq: u8,
    pub nwk_update_id: u8,
    pub tx_power: i8,
    pub nwk_manager: u16,
}

impl FormParams {
    /// Whether every identity field is left to the NCP (the only form the
    /// runtime supports today; see [`OpError::Unsupported`]).
    pub fn ncp_chosen_identity(&self) -> bool {
        self.pan_id == 0xFFFF
            && self.ext_pan_id == [0; 8]
            && self.network_key == [0; 16]
            && self.key_seq == 0
            && self.nwk_update_id == 0
            && self.nwk_manager == 0
    }
}

/// An operation the platform loop runs with [`crate::Ncp::drive`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Op {
    Init {
        tid: u16,
        nwk_fc_floor: u32,
        aps_fc_floor: u32,
    },
    Form {
        tid: u16,
        params: FormParams,
    },
    PermitJoin {
        duration_s: u8,
        target: u16,
        /// `NWK_PERMIT_JOIN` flags bit1: admit only install-code joins
        /// while this window is open ([`CoordinatorPort::set_install_codes_only`]).
        install_codes_only: bool,
    },
    /// `NWK_CHANGE_CHANNEL` (`update_id` 0: current + 1).
    ChangeChannel {
        tid: u16,
        channel: u8,
        update_id: u8,
    },
    Data(DataRequest),
    /// `flags`: `NWK_LEAVE_RESET` flags (bit1 keep host endpoints).
    LeaveReset {
        flags: u8,
        /// `SYS_RESET` mode 2: answered as that, then a reboot.
        factory: bool,
    },
    /// `SYS_SET_IEEE` (`None`: back to the factory IEEE).
    SetIeee {
        tid: u16,
        ieee: Option<[u8; 8]>,
    },
    /// `BKP_RESTORE_COMMIT` of the restore `txn`.
    RestoreCommit {
        tid: u16,
        txn: u16,
    },
    /// `NWK_SET_TX_POWER` with the platform's supported step `dbm`.
    SetTxPower {
        tid: u16,
        dbm: i8,
    },
}

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpError {
    /// Not allowed now (`INVALID_STATE`).
    InvalidState,
    /// No network in NV (`NOT_FORMED`).
    NotFormed,
    /// Persistence failed (`STORAGE_ERROR`).
    Storage,
    /// Not implemented by this NCP build (`UNSUPPORTED_COMMAND`).
    Unsupported,
    /// Malformed or out-of-range parameters (`INVALID_PARAMETER`).
    InvalidParameter,
    /// A table is full (`NO_SPACE`).
    NoSpace,
    /// The entry is known with other contents, which stay (`CONFLICT`).
    Conflict,
    /// The entry was given twice (`ALREADY_EXISTS`).
    AlreadyExists,
    /// Zigbee-level failure with its raw status.
    Zigbee(u8),
}

/// Most endpoints of one APS group (`zigbee_aps` `MAX_ENDPOINTS_PER_GROUP`).
pub const MAX_GROUP_ENDPOINTS: usize = 8;

/// Most groups any port's APS group table holds (`zigbee_aps` `MAX_GROUPS`
/// with `router`): the staging bound of a restore.
pub const MAX_GROUPS: usize = 16;

/// One group of the coordinator's APS group table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupView {
    pub group: u16,
    pub endpoints: Vec<u8, MAX_GROUP_ENDPOINTS>,
}

/// Whether `endpoint` may be a member of `group` (spec 7.2
/// `NWK_GROUP_MEMBERSHIP`, `APS_GROUP` restore): host endpoints 1..=240 and
/// the NCP-owned GP endpoint 242 (H5: GP Notifications groupcast to the
/// sink group), groups up to `0xFFF7`.
pub const fn group_member_valid(group: u16, endpoint: u8) -> bool {
    group <= 0xFFF7 && (matches!(endpoint, 1..=240) || endpoint == 242)
}

/// The coordinator stack behind the NCP.
#[allow(async_fn_in_trait)]
pub trait CoordinatorPort {
    fn ieee(&self) -> [u8; 8];
    fn state(&self) -> NetworkState;
    fn info(&self) -> NetworkInfo;
    fn frame_counters(&self) -> FrameCounters;
    /// Active (`which = 0`) or alternate network key and its sequence.
    fn network_key(&self, which: u8) -> Option<([u8; 16], u8)>;
    fn permit_join_remaining_s(&self) -> u8;
    /// Next received frame for the host, if any.
    fn take_indication(&mut self) -> Option<Indication>;
    /// Next device event, if any.
    fn take_device_event(&mut self) -> Option<DeviceEvent>;
    /// `CHILD_POLL_EVENTS` capability: [`Self::take_child_poll`] reports
    /// the polls of the NCP's children.
    fn child_polls_supported(&self) -> bool {
        false
    }
    /// Next poll of a child of the NCP, oldest first. Drained on every
    /// service pass, whether a host consumes them or not.
    fn take_child_poll(&mut self) -> Option<ChildPoll> {
        None
    }
    /// Polls the stack's bounded queue lost since the last call.
    fn take_child_polls_dropped(&mut self) -> u32 {
        0
    }
    /// `ROUTE_RECORD_EVENTS` capability: [`Self::take_route_record`]
    /// reports the Route Records the NCP accepts as a concentrator.
    fn route_records_supported(&self) -> bool {
        false
    }
    /// Record accepted Route Records for a host that asked for them, or
    /// stop (forgetting the queued ones).
    fn set_route_records(&mut self, _enabled: bool) {}
    /// Next recorded Route Record, oldest first: at most one per device per
    /// discovery period unless its path changed.
    fn take_route_record(&mut self) -> Option<RouteRecord> {
        None
    }
    /// The host did not get the Route Record of `nwk` taken last: the
    /// device's next one is due again.
    fn route_record_unsent(&mut self, _nwk: u16) {}
    /// Route Records not recorded since the last call.
    fn take_route_record_counts(&mut self) -> RouteRecordCounts {
        RouteRecordCounts::default()
    }
    /// `tc_require_key_exchange` (config `0x000C`,
    /// `bdbTrustCenterRequireKeyExchange`): whether the Trust Center removes
    /// a joined device that does not complete the TCLK exchange within the
    /// join timeout. `None` when the port has no Trust Center policy.
    fn key_exchange_required(&self) -> Option<bool> {
        None
    }
    /// Set [`Self::key_exchange_required`] (volatile).
    fn set_key_exchange_required(&mut self, _required: bool) -> Result<(), OpError> {
        Err(OpError::Unsupported)
    }
    /// The many-to-one concentrator setting (config `0x000D`,
    /// `NWK_CONCENTRATOR`); `None` when the port cannot be a concentrator
    /// (no `CONCENTRATOR` capability).
    fn concentrator(&self) -> Option<ConcentratorSetting> {
        None
    }
    /// Apply [`Self::concentrator`] (volatile: a reboot restores the image
    /// default). Turning it on, or changing it, sends an MTORR at once when
    /// the network is up. The caller validated `setting`.
    fn set_concentrator(&mut self, setting: ConcentratorSetting) -> Result<(), OpError> {
        let _ = setting;
        Err(OpError::Unsupported)
    }

    /// Resume the network from NV, then raise the outgoing counters to the
    /// host floors before the first transmission.
    async fn init(&mut self, nwk_fc_floor: u32, aps_fc_floor: u32) -> Result<(), OpError>;
    /// Form a new network.
    async fn form(&mut self, params: FormParams) -> Result<(), OpError>;
    async fn permit_join(&mut self, duration_s: u8, target: u16) -> Result<(), OpError>;
    async fn send(&mut self, request: &DataRequest) -> Result<DataConfirm, OpError>;
    /// How many more acknowledged unicasts ([`DataRequest::needs_aps_ack`])
    /// [`Self::send`] can track to their APS ACK without displacing one
    /// still waiting for it; `None` when the port has no such limit. The
    /// NCP admits host requests against it (`BUSY` otherwise).
    fn ack_slots_available(&self) -> Option<usize> {
        None
    }
    /// Wipe the network state (`NWK_LEAVE_RESET`). `announce_leave`:
    /// broadcast a NWK Leave first (flags bit2, an explicit host "leave
    /// network"); every other wipe (a restore, a formation over a stored
    /// network, a factory reset) transmits nothing.
    async fn leave_reset(&mut self, announce_leave: bool) -> Result<(), OpError>;

    /// The Green Power combo (spec 7.11), `None` when this stack runs none
    /// (the GREEN POWER commands are then `UNSUPPORTED_COMMAND`).
    fn gp(&mut self) -> Option<&mut dyn crate::gp::GpPort> {
        None
    }
    /// The final confirm of a [`Self::send`] whose confirm was
    /// [`DataConfirm::deferred`] (APS ACK received, or not), if one is ready.
    fn take_data_confirm(&mut self) -> Option<DeferredConfirm> {
        None
    }
    /// `max_host_endpoints`; 0 when [`Self::add_endpoint`] is unsupported.
    fn max_host_endpoints(&self) -> u8 {
        0
    }
    /// Register (or replace) a host endpoint (`NWK_ADD_ENDPOINT`): the NCP's
    /// ZDO server answers `Active_EP`, `Simple_Desc` and `Match_Desc` with it.
    fn add_endpoint(&mut self, endpoint: &HostEndpoint) -> Result<(), EndpointError> {
        let _ = endpoint;
        Err(EndpointError::Unsupported)
    }
    /// Forget every host endpoint (`NWK_LEAVE_RESET` without flags bit1).
    fn clear_endpoints(&mut self) {}
    /// The manufacturer code of the NCP's node descriptor
    /// (`NWK_SET_MANUFACTURER_CODE`): what its ZDO server answers a
    /// `Node_Desc_req` with. Volatile: a reboot restores the image's.
    fn set_manufacturer_code(&mut self, code: u16) -> Result<(), OpError> {
        let _ = code;
        Err(OpError::Unsupported)
    }
    /// `NWK_CHANGE_CHANNEL` is implemented ([`Self::commit_channel`],
    /// [`Self::switch_channel`]).
    fn channel_change_supported(&self) -> bool {
        false
    }
    /// A channel change (R22 2.4.3.3.9, the network manager moving the
    /// network) was broadcast as `Mgmt_NWK_Update_req{channel, update_id}`:
    /// adopt `update_id` and commit `channel` to NV, so that a reboot
    /// before the switch resumes where the network went. The radio stays on
    /// the current channel.
    fn commit_channel(&mut self, channel: u8, update_id: u8) -> Result<(), OpError> {
        let _ = (channel, update_id);
        Err(OpError::Unsupported)
    }
    /// Second half, `nwkNetworkBroadcastDeliveryTime` later: tune the radio.
    async fn switch_channel(&mut self, channel: u8) -> Result<(), OpError> {
        let _ = channel;
        Err(OpError::Unsupported)
    }
    /// `GROUP_MEMBERSHIP` capability: [`Self::group_membership`] works.
    fn groups_supported(&self) -> bool {
        false
    }
    /// `NWK_GROUP_MEMBERSHIP` on the running network's APS group table
    /// (persisted with it): `op` 1 adds `endpoint` to `group`, 2 removes it
    /// (idempotent), 3 removes `endpoint` from every group. `NoSpace` when
    /// the table is full.
    fn group_membership(&mut self, op: u8, group: u16, endpoint: u8) -> Result<(), EndpointError> {
        let _ = (op, group, endpoint);
        Err(EndpointError::Unsupported)
    }
    /// Store the APS group table now; [`Self::group_membership`] leaves that
    /// to a later step.
    fn store_groups(&mut self) -> Result<(), OpError> {
        Ok(())
    }
    /// Group `index` of the APS group table (`APS_GROUP` records of
    /// `TBL_READ` and the backup); `None` past the end.
    fn group(&self, index: usize) -> Option<GroupView> {
        let _ = index;
        None
    }
    /// Groups the APS group table holds (at most [`MAX_GROUPS`]); 0 when
    /// [`Self::group`] is not implemented: no `APS_GROUP_TABLE`
    /// capability, table `0x0D` answers `UNSUPPORTED_COMMAND`, backups
    /// carry no groups and a restore ignores them.
    fn group_capacity(&self) -> usize {
        0
    }

    // ── Network images, Trust Center devices (formation parameters,
    //    TABLES, BACKUP) ──────────────────────────────────────────────

    /// End the network there is, running or not, for `image` to follow with
    /// [`Self::install_network`]. Nothing is transmitted. An image that
    /// could not start is refused before anything changes.
    async fn clear_for_network(&mut self, image: &NetworkImage) -> Result<(), OpError> {
        let _ = image;
        Err(OpError::Unsupported)
    }

    /// Raise [`RestoredKey::rx_floor`] of `keys` to the incoming counters
    /// the network that ended had for the same device with the same key, so
    /// that an older backup does not make old frames valid again. Between
    /// [`Self::clear_for_network`] and [`Self::install_network`].
    fn raise_incoming_floors(
        &mut self,
        keys: &mut [RestoredKey],
        hashed_root: Option<[u8; 16]>,
    ) -> Result<(), OpError> {
        let _ = (keys, hashed_root);
        Ok(())
    }

    /// Write `image` (and the NCP's `children`) to NV and start it (host
    /// formation parameters, `BKP_RESTORE_COMMIT`), after
    /// [`Self::clear_for_network`]. An error before the network is in NV
    /// leaves none there.
    async fn install_network(
        &mut self,
        image: &NetworkImage,
        children: &[RestoredChild],
        trust_center: &TrustCenterImage<'_>,
    ) -> Result<InstalledKeys, OpError> {
        let _ = (image, children, trust_center);
        Err(OpError::Unsupported)
    }
    /// The global Trust Center link key in use.
    fn tc_link_key(&self) -> Option<[u8; 16]> {
        None
    }
    /// Trust Center device table capacity (`max_tc_devices`).
    fn device_capacity(&self) -> usize {
        0
    }
    /// Entries of a `DIAG_GET_*` table (`DiagTable`), the coordinator's
    /// Mgmt_Lqi / Mgmt_Rtg view (spec 7.8). None by default.
    fn diag_count(&self, _table: DiagTable) -> usize {
        0
    }

    /// Neighbour `index` (0-based, in table order).
    fn diag_neighbor(&self, _index: usize) -> Option<zigbee_zrhp::msg::diag::Neighbor> {
        None
    }

    /// Route `index`.
    fn diag_route(&self, _index: usize) -> Option<zigbee_zrhp::msg::diag::Route> {
        None
    }

    /// Child `index`.
    fn diag_child(&self, _index: usize) -> Option<zigbee_zrhp::msg::diag::Child> {
        None
    }

    /// Cached source route `index` (`DIAG_GET_SOURCE_ROUTES`).
    fn diag_source_route(&self, _index: usize) -> Option<SourceRouteView> {
        None
    }

    /// The `index`-th known device (Trust Center records first, then
    /// children without a record); `None` past the end. Only children the
    /// NCP still vouches for carry `child`: authenticated, and not past
    /// their End Device Timeout even if the aging pass has not run yet.
    fn device(&self, index: usize) -> Option<DeviceView> {
        let _ = index;
        None
    }
    /// `INSTALL_CODES` capability: `add_install_code` is implemented.
    fn install_codes_supported(&self) -> bool {
        false
    }
    /// Provision the key derived from an install code (8/10/14/18 bytes
    /// including the CRC) before the device joins (`SEC_ADD_INSTALL_CODE`).
    fn add_install_code(&mut self, ieee: [u8; 8], code: &[u8]) -> Result<[u8; 16], OpError> {
        let _ = (ieee, code);
        Err(OpError::Unsupported)
    }
    /// `install_key_table` (capacity 22): admission keys
    /// [`Self::set_install_key`] holds at once; 0 when it is not implemented
    /// (no `INSTALL_KEYS` capability: `SEC_SET_INSTALL_KEY` and the
    /// install-codes-only `NWK_PERMIT_JOIN` are `UNSUPPORTED_COMMAND`).
    fn install_key_capacity(&self) -> usize {
        0
    }
    /// `SEC_SET_INSTALL_KEY`: add or replace (`ttl_s` 1..=86400) or remove
    /// (`ttl_s` 0) the Trust Center's install-code admission key of `ieee`.
    /// RAM only. `InvalidState` without a running network, `NoSpace` when
    /// the table is full, `InvalidParameter` for an invalid IEEE, key or
    /// lifetime.
    fn set_install_key(&mut self, ieee: [u8; 8], key: [u8; 16], ttl_s: u32) -> Result<(), OpError> {
        let _ = (ieee, key, ttl_s);
        Err(OpError::Unsupported)
    }
    /// Turn the install-codes-only joining policy on or off (`NWK_PERMIT_JOIN`
    /// flags bit1). It ends by itself when joining closes on the NCP.
    fn set_install_codes_only(&mut self, enabled: bool) -> Result<(), OpError> {
        if enabled {
            Err(OpError::Unsupported)
        } else {
            Ok(())
        }
    }
    /// Whether the install-codes-only joining policy is on.
    fn install_codes_only(&self) -> bool {
        false
    }
    /// A value that changes with the devices [`Self::device`] lists, their
    /// order or their link keys, and with nothing else (no counter, address
    /// or signal level): a backup taken in several reads is one table only
    /// while it stays the same.
    fn device_fingerprint(&self) -> u32 {
        0
    }
    /// The network is up, but the Trust Center lost its table (a journal
    /// that can be neither written nor read) and reads it again at the next
    /// step: what [`Self::device`] says until then is not to be told.
    fn devices_unknown(&self) -> bool {
        false
    }
    /// Fill in `count` devices (at most 64) the Trust Center does not have,
    /// with their link keys and one journal store (`BKP_RESTORE_COMMIT`,
    /// `TBL_PUSH`). A known device keeps what it has: with another key it is
    /// refused ([`OpError::Conflict`]). `key` gives each by its place, more
    /// than once; `taken` is told what became of each. An error is the
    /// store's: none of the others was taken.
    fn restore_link_keys(
        &mut self,
        count: usize,
        key: &dyn Fn(usize) -> Option<RestoredKey>,
        taken: &mut dyn FnMut(usize, Result<(), OpError>),
    ) -> Result<(), OpError> {
        let _ = (count, key, taken);
        Err(OpError::Unsupported)
    }
    /// Set a device's link key, in place of the one it has
    /// (`SEC_ADD_LINK_KEY`).
    fn restore_link_key(&mut self, key: &RestoredKey) -> Result<(), OpError> {
        let _ = key;
        Err(OpError::Unsupported)
    }
    /// `EZSP_HASHED_TCLK` capability (spec 7.5): the port keeps the
    /// EmberZNet hashed-TCLK root of a restored network and derives the
    /// unique TCLKs from it.
    fn ezsp_hashed_supported(&self) -> bool {
        false
    }
    /// The EmberZNet hashed-TCLK root kept from a restore; `None` without
    /// one (or while the network is down).
    fn ezsp_hashed_root(&self) -> Option<[u8; 16]> {
        None
    }
    /// The unique TCLK the EmberZNet Trust Center gave `ieee` (HMAC-AES-MMO
    /// of the EUI-64, on-air order, keyed with the root); `None` without a
    /// root.
    fn derive_ezsp_key(&mut self, ieee: [u8; 8]) -> Option<[u8; 16]> {
        let _ = ieee;
        None
    }
    /// Drop a device's Trust Center record and key (host deletion).
    fn forget_device(&mut self, ieee: [u8; 8]) -> Result<bool, OpError> {
        let _ = ieee;
        Err(OpError::Unsupported)
    }
    /// The host removes the device `ieee` (`NWK_REMOVE_DEVICE`): when it
    /// is a current child, it is asked to leave and evicted from the child
    /// table, durably (also when it never answers: it left already).
    /// `false` when it is not a current child.
    fn remove_child(&mut self, ieee: [u8; 8]) -> Result<bool, OpError> {
        let _ = ieee;
        Err(OpError::Unsupported)
    }
    /// Use `ieee` as the radio's EUI-64 from now on (the product persists
    /// the override separately). Only while the stack is stopped.
    async fn set_ieee(&mut self, ieee: [u8; 8]) -> Result<(), OpError> {
        let _ = ieee;
        Err(OpError::Unsupported)
    }
    /// `table_epoch` (spec 8.5): changes whenever the network in NV is
    /// wiped or replaced; 0 without a network.
    fn table_epoch(&mut self) -> u32 {
        0
    }
    /// `ENERGY_SCAN` capability: [`Self::energy_detect`] works, with or
    /// without a running network.
    fn energy_scan_supported(&self) -> bool {
        false
    }
    /// One energy measurement of `channel` for `(2^duration_exp + 1)`
    /// superframe periods (IEEE 802.15.4 ED scale 0..=255). The radio
    /// returns to the operating channel afterwards; traffic is not
    /// received meanwhile.
    async fn energy_detect(&mut self, channel: u8, duration_exp: u8) -> Result<u8, OpError> {
        let _ = (channel, duration_exp);
        Err(OpError::Unsupported)
    }
    /// `ACTIVE_SCAN` capability: [`Self::active_scan`] works, with or
    /// without a running network.
    fn active_scan_supported(&self) -> bool {
        false
    }
    /// One MLME-SCAN (active) of `channel` for `(2^duration_exp + 1)`
    /// superframe periods: a beacon request, then every beacon heard, each
    /// passed to `sink` (one per coordinator/router and EPID). The radio
    /// returns to the operating channel afterwards; other traffic is not
    /// received meanwhile. No beacon is `Ok`.
    async fn active_scan(
        &mut self,
        channel: u8,
        duration_exp: u8,
        sink: &mut dyn FnMut(&Beacon),
    ) -> Result<(), OpError> {
        let _ = (channel, duration_exp, sink);
        Err(OpError::Unsupported)
    }
    /// Program the radio's transmit power (`PhyTransmitPower`, a value the
    /// platform's radio supports). Volatile.
    async fn set_tx_power(&mut self, dbm: i8) -> Result<(), OpError> {
        let _ = dbm;
        Err(OpError::Unsupported)
    }
    /// The radio's programmed transmit power (`PhyTransmitPower`), `None`
    /// when unknown.
    async fn tx_power(&mut self) -> Option<i8> {
        None
    }
    /// Stack counters of the `DIAG_GET_COUNTERS` groups in `group_mask`
    /// (spec 7.8: bit1 MAC `0x0230` when the MAC keeps it, after the
    /// platform's radio counters; bit2 NWK `0x03xx`; bit4 security `0x05xx`).
    /// Each as `sink(id, value)` in id order, the same on every call.
    fn visit_counters(&self, group_mask: u8, sink: &mut dyn FnMut(u16, u32)) {
        let _ = (group_mask, sink);
    }
    /// `DIAG_RESET_COUNTERS` for the groups in `group_mask`.
    fn reset_counters(&mut self, group_mask: u8) {
        let _ = group_mask;
    }
}

/// One beacon of an active scan (`NWK_ACTIVE_SCAN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beacon {
    pub channel: u8,
    pub pan: u16,
    /// Extended PAN ID in air byte order.
    pub epid: [u8; 8],
    /// The sender's short address.
    pub src: u16,
    pub lqi: u8,
    pub permit: bool,
    pub stack_profile: u8,
    pub update_id: u8,
}

/// A device link key carried by a backup (`DEVICE` record with a link
/// block), or a device listed without one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RestoredKey {
    pub ieee: [u8; 8],
    /// `None`: the backup lists the device without a link key. It is
    /// registered with an unknown key (a private one nobody else holds:
    /// network-level membership without APS standing), which a secured rejoin
    /// keeps and an EZSP hashed-TCLK root replaces with the derived key.
    pub key: Option<[u8; 16]>,
    /// `LinkBlock::origin` of `key`: 1 install code, 2 generated by the Trust
    /// Center, 3 provisioned by the application, 4 derived from an EZSP
    /// hashed-TCLK root. Any other one is malformed, unless the key is the
    /// global one.
    pub origin: u8,
    /// `LinkBlock::attrs`: 0 provisional, 1 unverified, 2 verified.
    pub attrs: u8,
    /// Short address of a child of the NCP (its parent is the NCP), when the
    /// backup knows it.
    pub child_nwk: Option<u16>,
    /// `LinkBlock::rx_floor`: the highest APS frame counter received under
    /// this key, which can be 0 when it comes from the NCP's own table; `None`
    /// when none was (0 on the wire).
    pub rx_floor: Option<u32>,
}

/// A child of the NCP carried by a backup (`DEVICE` record with a child
/// block): it keeps its parent and short address across a restore. It has
/// not been heard yet: its End Device Timeout window starts when the
/// restored network starts, and it ages out like any other child if it
/// never keeps alive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RestoredChild {
    pub ieee: [u8; 8],
    pub nwk: u16,
    /// MAC capability information (bit1 FFD, bit3 RX on when idle, bit6
    /// security capable).
    pub capability: u8,
    /// R22 End Device Timeout enumeration (0..=14): the backup's when it is
    /// defined, the R22 default 8 (256 min) otherwise.
    pub timeout: u8,
}

/// A complete network to install (`NWK_FORM` with host parameters,
/// `BKP_RESTORE_COMMIT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetworkImage {
    pub pan_id: u16,
    pub ext_pan_id: [u8; 8],
    pub channel: u8,
    pub channel_mask: u32,
    pub nwk_update_id: u8,
    pub nwk_manager: u16,
    /// dBm; `None` keeps the product default.
    pub tx_power: Option<i8>,
    pub network_key: [u8; 16],
    pub key_seq: u8,
    /// First outgoing NWK frame counter; the durable reservation starts here.
    pub nwk_fc_start: u32,
    /// Floor of the global outgoing APS counter (0 = none).
    pub aps_fc_start: u32,
}

/// What the Trust Center of an installed network knows from the start.
#[derive(Debug, Clone, Copy, Default)]
pub struct TrustCenterImage<'a> {
    /// The EmberZNet hashed-TCLK root; a device without a key gets the one
    /// derived from it.
    pub hashed_root: Option<[u8; 16]>,
    /// At most 64 devices.
    pub keys: &'a [RestoredKey],
}

/// What became of the keys of a [`TrustCenterImage`] (devices known without
/// a key are not counted).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct InstalledKeys {
    pub stored: u16,
    /// Malformed, or a device given twice.
    pub refused: u16,
}

/// The tables `DIAG_GET_NEIGHBORS` / `_ROUTES` / `_CHILDREN` /
/// `_SOURCE_ROUTES` read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiagTable {
    Neighbors,
    Routes,
    Children,
    SourceRoutes,
}

/// Most relays of one source route (`max_source_route_relays`).
pub const MAX_SOURCE_ROUTE_RELAYS: usize = zigbee_nwk::routing::MAX_SOURCE_ROUTE_RELAYS;

/// One cached source route (`DIAG_GET_SOURCE_ROUTES`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SourceRouteView {
    pub dst: u16,
    /// Path order from the coordinator: entry 0 is the first hop (the
    /// `SOURCE_ROUTE` record order, spec 9.3).
    pub relays: Vec<u16, MAX_SOURCE_ROUTE_RELAYS>,
}

/// The many-to-one concentrator setting (config `concentrator`, 0x000D, and
/// `NWK_CONCENTRATOR`, spec 7.1/7.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConcentratorSetting {
    /// 0 off, 1 low-RAM, 2 high-RAM.
    pub mode: u8,
    /// Shortest time between two MTORRs (a repair MTORR waits for it).
    pub min_s: u16,
    /// Longest time between two MTORRs (`nwkConcentratorDiscoveryTime`);
    /// 0: at startup and on repairs only.
    pub max_s: u16,
    /// `nwkConcentratorRadius`; 0: the default (30).
    pub radius: u8,
}

impl ConcentratorSetting {
    pub const OFF: u8 = 0;
    pub const LOW_RAM: u8 = 1;
    pub const HIGH_RAM: u8 = 2;
    /// Lowest `min_s`: at most one repair MTORR per 5 s (EmberZNet hosts
    /// use 5–10 s).
    pub const MIN_MIN_S: u16 = 5;
    /// Lowest non-zero `max_s`.
    pub const MIN_MAX_S: u16 = 30;
    /// Highest `min_s` / `max_s`.
    pub const MAX_S: u16 = 3600;
    /// Wire size (the `NWK_CONCENTRATOR` layout).
    pub const LEN: usize = 6;

    /// The default for this image: high-RAM, 10 s / 60 s, default radius
    /// (the EmberZNet settings of zigpy-bellows); off on the `compact` tier,
    /// whose 64-entry source-route cache cannot hold its 128-device network.
    pub const fn image_default() -> Self {
        Self {
            mode: if cfg!(feature = "compact") {
                Self::OFF
            } else {
                Self::HIGH_RAM
            },
            min_s: zigbee_nwk::routing::CONCENTRATOR_MIN_INTERVAL_SECS,
            max_s: zigbee_nwk::routing::CONCENTRATOR_MAX_INTERVAL_SECS,
            radius: 0,
        }
    }

    /// Mode 0..=2; `5 <= min_s <= 3600`; `max_s` 0, or `30..=3600` and not
    /// below `min_s`. The intervals are checked in every mode, so an "off"
    /// setting keeps values that are valid to turn on again.
    pub const fn is_valid(&self) -> bool {
        self.mode <= Self::HIGH_RAM
            && self.min_s >= Self::MIN_MIN_S
            && self.min_s <= Self::MAX_S
            && (self.max_s == 0
                || (self.max_s >= self.min_s
                    && self.max_s >= Self::MIN_MAX_S
                    && self.max_s <= Self::MAX_S))
    }

    pub const fn encode(&self) -> [u8; Self::LEN] {
        let min = self.min_s.to_le_bytes();
        let max = self.max_s.to_le_bytes();
        [self.mode, min[0], min[1], max[0], max[1], self.radius]
    }

    /// A 6-byte value, or a 1-byte mode that keeps `self`'s other fields.
    pub fn decode(&self, value: &[u8]) -> Option<Self> {
        match *value {
            [mode] => Some(Self { mode, ..*self }),
            [mode, min0, min1, max0, max1, radius] => Some(Self {
                mode,
                min_s: u16::from_le_bytes([min0, min1]),
                max_s: u16::from_le_bytes([max0, max1]),
                radius,
            }),
            _ => None,
        }
    }

    /// The NWK configuration it selects; `None` when off.
    pub fn nwk_config(&self) -> Option<zigbee_nwk::routing::ConcentratorConfig> {
        use zigbee_nwk::routing::{ConcentratorConfig, ConcentratorType};
        let kind = match self.mode {
            Self::LOW_RAM => ConcentratorType::LowRam,
            Self::HIGH_RAM => ConcentratorType::HighRam,
            _ => return None,
        };
        let mut config = ConcentratorConfig::new(kind);
        config.min_interval_secs = self.min_s;
        config.max_interval_secs = self.max_s;
        config.radius = self.radius;
        Some(config)
    }
}

/// A device known to the Trust Center or the child table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeviceView {
    pub ieee: [u8; 8],
    pub nwk: Option<u16>,
    /// `(capability, timeout_exp)` when it is a child of the NCP.
    pub child: Option<(u8, u8)>,
    pub link: Option<LinkView>,
}

/// A device's Trust Center link key: its own, or the default global key
/// (origin 0) of a device admitted without a link-key exchange.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkView {
    pub key: [u8; 16],
    /// 0 provisional, 1 unverified, 2 verified.
    pub attrs: u8,
    /// 0 global, 1 install code, 2 TC generated, 3 imported/host, 4 EZSP
    /// hashed.
    pub origin: u8,
    pub rx_floor: u32,
}

/// `EVT_DEVICE_JOINED` values.
pub mod joined {
    /// MAC association (Update-Device "standard device unsecured join").
    pub const JOIN_ASSOCIATION: u8 = 0;
    /// NWK rejoin secured with the network key.
    pub const JOIN_SECURED_REJOIN: u8 = 1;
    /// Unsecured (Trust Center) rejoin.
    pub const JOIN_UNSECURED_REJOIN: u8 = 2;
    /// Admitted by the Trust Center.
    pub const ADMITTED: u8 = 0;
    /// Rejected or removed by Trust Center policy.
    pub const DENIED: u8 = 1;
}

/// `EVT_DEVICE_LEFT` values.
pub mod left {
    /// The device announced a Leave with the rejoin bit set.
    pub const FLAG_REJOIN: u8 = 0x01;
    /// The Trust Center removed it.
    pub const FLAG_REMOVED_BY_TC: u8 = 0x02;
    /// Its parent router reported the departure (Update-Device).
    pub const FLAG_REPORTED_BY_PARENT: u8 = 0x04;
    /// It announced its departure with a NWK Leave heard by the NCP.
    pub const REASON_LEAVE: u8 = 1;
    /// Its parent router reported it with Update-Device "device left".
    pub const REASON_PARENT_REPORT: u8 = 2;
    /// Trust Center removal: a rejected rejoin, an expired join timeout or
    /// a failed key exchange.
    pub const REASON_TC_REMOVAL: u8 = 3;
    /// A child of the NCP aged out: an end device missed its End Device
    /// Timeout, or a router child stopped sending Link Status.
    pub const REASON_CHILD_TIMEOUT: u8 = 4;
}

/// `EVT_APS_DATA_INDICATION.key_source` values.
pub mod key_source {
    pub const NONE: u8 = 0;
    pub const GLOBAL_TRUST_CENTER: u8 = 1;
    pub const UNIQUE_TRUST_CENTER: u8 = 2;
    pub const APPLICATION: u8 = 3;
}

impl DataConfirm {
    /// `flags` bit0: the APS ACK was received.
    pub const FLAG_ACK_RECEIVED: u8 = 0x01;
    /// Port-internal `flags` marker, never sent to the host: the frame went
    /// out with `ack_request` and its final confirm follows from
    /// [`CoordinatorPort::take_data_confirm`].
    pub const DEFERRED: u8 = 0x80;

    /// Whether the final confirm follows from
    /// [`CoordinatorPort::take_data_confirm`].
    pub const fn deferred(&self) -> bool {
        self.flags & Self::DEFERRED != 0
    }
}

/// The final `EVT_APS_DATA_CONFIRM` of an acknowledged send.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeferredConfirm {
    pub req_tid: u16,
    /// `zb_status` 0 with [`DataConfirm::FLAG_ACK_RECEIVED`] once the APS ACK
    /// arrived; `0xA7` (APS `NO_ACK`) when the retries were exhausted, ACK
    /// tracking was lost, or the network was reset.
    pub confirm: DataConfirm,
    /// From the transmission to the outcome.
    pub elapsed_ms: u16,
}

/// Most host endpoints the NCP registers (`max_host_endpoints`).
pub const MAX_HOST_ENDPOINTS: usize = 8;
/// Most input (or output) clusters of one host endpoint.
pub const MAX_ENDPOINT_CLUSTERS: usize = 16;

/// A host endpoint (`NWK_ADD_ENDPOINT`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostEndpoint {
    /// 1..=240.
    pub endpoint: u8,
    pub profile: u16,
    pub device_id: u16,
    pub version: u8,
    pub in_clusters: Vec<u16, MAX_ENDPOINT_CLUSTERS>,
    pub out_clusters: Vec<u16, MAX_ENDPOINT_CLUSTERS>,
}

/// Why `NWK_ADD_ENDPOINT` failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EndpointError {
    /// Endpoint outside 1..=240, or too many clusters (`INVALID_PARAMETER`).
    InvalidParameter,
    /// `max_host_endpoints` reached, or the ZDO registry is full
    /// (`NO_SPACE`).
    NoSpace,
    /// Not supported by this port (`UNSUPPORTED_COMMAND`).
    Unsupported,
}

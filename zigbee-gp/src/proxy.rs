//! Green Power proxy (GP spec A.3.5.2, A.3.6.3, A.3.9.1) – sans-IO core.
//!
//! [`Proxy`] owns the Proxy Table, the duplicate filter, the commissioning
//! mode state and a small queue of scheduled transmissions. The caller
//! (normally `zigbee-runtime`) feeds:
//!
//! * received GPDFs ([`Proxy::on_gpdf`]),
//! * received Green Power cluster commands addressed to the GP client
//!   ([`Proxy::on_client_command`]) and overheard proxy → sink commands
//!   ([`Proxy::on_server_command`]),
//! * `Device_annce` frames ([`Proxy::on_device_annce`]),
//!
//! and drains [`GpTx`] transmissions with [`Proxy::poll`]. Group membership
//! changes for the GP endpoint and persistence are reported back to the
//! caller; this module never touches the radio, flash or a clock.

use zigbee_crypto::{AesKey, ForwardAesProvider};

use crate::cluster::{
    self, CommissioningNotification, GP_CLUSTER_REVISION, GppGpdLink, Notification,
    NotificationResponse, Pairing, PairingSink, ProxyCommissioningMode, ProxyInfo,
    ProxyTableRequest, Response, attr, client_cmd, exit_mode, functionality, server_cmd,
};
use crate::codec::{Reader, Writer};
use crate::counter::Persisted;
use crate::dup::DuplicateFilter;
#[cfg(feature = "proxy-bidirectional")]
use crate::frame::GpdfParams;
use crate::frame::{FrameType, Gpdf};
use crate::security::{self, Direction};
use crate::types::{
    ApplicationId, CommunicationMode, GpdId, IeeeAddress, KeyType, SecurityLevel, alias_seq, cmd,
    derive_alias,
};
use crate::{Error, Result};

/// Maximum unicast sinks per Proxy Table entry.
pub const MAX_UNICAST_SINKS: usize = 2;
/// Maximum commissioned groups per Proxy Table entry.
pub const MAX_SINK_GROUPS: usize = 2;
/// Maximum destinations of one scheduled transmission.
pub const MAX_DESTINATIONS: usize = MAX_UNICAST_SINKS + MAX_SINK_GROUPS + 1;
/// Maximum Green Power cluster command payload produced by the proxy.
pub const MAX_GP_COMMAND_LEN: usize = 128;
/// Largest Green Power cluster command payload that fits one unfragmented,
/// NWK-secured APS frame: 127-byte PSDU − 9 MAC header − 2 FCS − 8 NWK header
/// − 14 NWK auxiliary header − 4 MIC − 8 APS header − 3 ZCL header.
pub const MAX_TX_PAYLOAD: usize = 79;
/// Maximum encoded length of one Proxy Table entry.
pub const MAX_ENTRY_ENCODED_LEN: usize = 2
    + 9
    + 2
    + 1
    + 16
    + 4
    + 1
    + MAX_UNICAST_SINKS * 10
    + 1
    + MAX_SINK_GROUPS * 4
    + 1
    + 1
    + 1
    + 1
    + MAX_UNICAST_SINKS * 10;
/// Dmin_u of the tunnelling delay for a GPDF with `RxAfterTx` cleared
/// (GP 1.1.1 A.3.6.3.1), ms.
pub const D_MIN_U_MS: u32 = 5;
/// Dmin_b of the tunnelling delay for a GPDF with `RxAfterTx` set (GP 1.1.1
/// A.3.6.3.1), ms. It keeps every proxy's forward out of the GPD's receive
/// window, which opens `gpTxOffset` (20 ms) after the GPDF.
pub const D_MIN_B_MS: u32 = 32;
/// QualityBasedDelay per Link quality step below Excellent (A.3.6.3.1), ms.
pub const QUALITY_STEP_MS: u32 = 32;
/// Dmax of the tunnelling delay (A.3.6.3.1), ms.
pub const D_MAX_MS: u32 = 100;
/// Default commissioning window, s (gpsCommissioningWindow default).
pub const DEFAULT_COMMISSIONING_WINDOW_S: u16 = 180;
/// NWK broadcast address for all RxOnWhenIdle devices.
pub const BROADCAST_RX_ON_WHEN_IDLE: u16 = 0xFFFD;
/// gpTxQueue length: the GP 1.0a A.1.5.2.1.1 minimum.
#[cfg(feature = "proxy-bidirectional")]
pub const GP_TX_QUEUE_LEN: usize = 5;
/// Largest GPD command payload a GP Response can queue for a GPD. A
/// Commissioning Reply with PAN ID, TC-LK protected key, key MIC and frame
/// counter is 27 bytes.
#[cfg(feature = "proxy-bidirectional")]
pub const MAX_DOWNLINK_PAYLOAD: usize = 32;
/// Default gpTxQueueEntryLifetime, ms.
pub const DEFAULT_TX_QUEUE_LIFETIME_MS: u32 = 10_000;
/// How long a TempMaster stays on a GPD's transmit channel waiting for the
/// Channel Request that releases a queued Channel Configuration, ms. Matches
/// the Silicon Labs GP client's channel-delivery timeout.
#[cfg(feature = "proxy-full")]
pub const CHANNEL_DELIVERY_TIMEOUT_MS: u32 = 5_000;
/// gpTxOffset: a queued GPDF starts (first preamble symbol) this long after
/// the *end* of the triggering GPDF, in µs. GP 1.1.1 measures gpTxOffset
/// (20 ms) from the *start* of the triggering GPDF and allows
/// gpMaxTxOffsetVariation (5 ms) on top (A.1.5.2.1.2/3); counting from the
/// end adds the GPDF duration (at most 4.3 ms for a 127-byte PSDU), so the
/// reply starts 20.2 to 24.3 ms after the start, inside that window, and a
/// GPD that listens for gpdMinRxWindow (5 ms + the GPDF duration,
/// A.1.6.3.2) from 20 ms after the start receives it. Reference stacks
/// agree: ZBOSS `ZB_GPD_RX_OFFSET_MS` 20, EmberZNet `GP_RX_OFFSET_USEC`
/// 20500 from the RX time stamp. Default of [`ProxyConfig::tx_offset_us`].
pub const GP_TX_OFFSET_US: u32 = 20_000;

/// Default [`ProxyConfig::counter_persist_stride`].
pub const DEFAULT_COUNTER_PERSIST_STRIDE: u32 = 64;
/// GP 1.1 default gppNotificationRetryNumber (A.3.4.2).
#[cfg(feature = "proxy-full")]
pub const DEFAULT_NOTIFICATION_RETRY_NUMBER: u8 = 2;
/// GP 1.1 default gppNotificationRetryTimer, milliseconds (A.3.4.2).
#[cfg(feature = "proxy-full")]
pub const DEFAULT_NOTIFICATION_RETRY_TIMER_MS: u8 = 100;
/// Bounded outstanding full-unicast acknowledgements for the router's
/// default four pending forwards and two full-unicast sinks per entry.
#[cfg(feature = "proxy-full")]
pub const NOTIFICATION_RETRY_QUEUE_LEN: usize = 8;

/// Proxy configuration selected by the product.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProxyConfig {
    /// Commissioning window used when a Proxy Commissioning Mode command
    /// requests neither a window nor an exit mode.
    pub default_commissioning_window_s: u16,
    /// Persist a protected GPD's frame counter only after it advanced by
    /// this many values since the last persisted value, and on
    /// [`Proxy::restore`] skip it ahead by `stride - 1`: every counter
    /// accepted before a reboot was below `persisted + stride`, so none is
    /// accepted again after it. 1 persists every update and skips nothing.
    ///
    /// The trade-off is flash wear against frames lost after a reboot: up to
    /// `stride - 1` genuinely new frames per GPD are rejected as stale until
    /// its counter passes the skipped-ahead floor. The default 64 keeps one
    /// GPD reporting every 60 s near ten years of a 10k-cycle, 4 KiB-sector
    /// two-sector journal (one write per ~64 min; see the GP design doc).
    ///
    /// This batched mode applies to reports; event commands (switches) are
    /// written exactly while [`exact_counter_burst`](Self::exact_counter_burst)
    /// allows it (see [`crate::counter`]).
    pub counter_persist_stride: u32,
    /// Exact counter writes allowed in a burst ([`crate::counter`]); 0 keeps
    /// every entry batched.
    pub exact_counter_burst: u8,
    /// One exact counter write is refilled per this many milliseconds.
    pub exact_counter_refill_ms: u32,
    /// gpTxQueueEntryLifetime of a GPDF queued by a GP Response, ms
    /// (bidirectional proxies only).
    pub tx_queue_lifetime_ms: u32,
    /// Number of GP Notification retries after the initial full-unicast
    /// transmission.
    #[cfg(feature = "proxy-full")]
    pub notification_retry_number: u8,
    /// Delay between full-unicast GP Notification transmissions, ms.
    #[cfg(feature = "proxy-full")]
    pub notification_retry_timer_ms: u8,
    /// Start of a GPDF sent from the gpTxQueue, in µs after the end of the
    /// GPDF that opened the GPD's receive window ([`GP_TX_OFFSET_US`]).
    #[cfg(feature = "proxy-bidirectional")]
    pub tx_offset_us: u32,
}

impl Default for ProxyConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl ProxyConfig {
    /// The defaults, usable in constants.
    pub const DEFAULT: Self = Self {
        default_commissioning_window_s: DEFAULT_COMMISSIONING_WINDOW_S,
        counter_persist_stride: DEFAULT_COUNTER_PERSIST_STRIDE,
        exact_counter_burst: crate::counter::DEFAULT_EXACT_COUNTER_BURST,
        exact_counter_refill_ms: crate::counter::DEFAULT_EXACT_COUNTER_REFILL_MS,
        tx_queue_lifetime_ms: DEFAULT_TX_QUEUE_LIFETIME_MS,
        #[cfg(feature = "proxy-full")]
        notification_retry_number: DEFAULT_NOTIFICATION_RETRY_NUMBER,
        #[cfg(feature = "proxy-full")]
        notification_retry_timer_ms: DEFAULT_NOTIFICATION_RETRY_TIMER_MS,
        #[cfg(feature = "proxy-bidirectional")]
        tx_offset_us: GP_TX_OFFSET_US,
    };
}

/// A unicast sink of a Proxy Table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnicastSink {
    /// Sink IEEE address.
    pub ieee: IeeeAddress,
    /// Sink NWK address.
    pub nwk: u16,
    /// Full unicast (with GP Notification Response) instead of lightweight.
    pub full: bool,
}

/// A commissioned group of a Proxy Table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SinkGroup {
    /// Group address.
    pub group: u16,
    /// Alias assigned for this group (`None` = the alias derived from the
    /// GPD ID, stored as 0xFFFF).
    pub alias: Option<u16>,
}

/// One Proxy Table entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProxyEntry {
    /// GPD identity.
    pub gpd_id: GpdId,
    /// EntryActive.
    pub active: bool,
    /// EntryValid.
    pub valid: bool,
    /// GPD MAC sequence number is incremental.
    pub mac_seq_cap: bool,
    /// Derived groupcast sink present.
    pub derived_group: bool,
    /// FirstToForward.
    pub first_to_forward: bool,
    /// InRange.
    pub in_range: bool,
    /// GPDfixed.
    pub gpd_fixed: bool,
    /// HasAllUnicastRoutes.
    pub has_all_unicast_routes: bool,
    /// Assigned alias of the derived groupcast and full unicast modes; a
    /// commissioned group has its own ([`SinkGroup::alias`]).
    pub assigned_alias: Option<u16>,
    /// Security level.
    pub security_level: SecurityLevel,
    /// Key type.
    pub key_type: KeyType,
    /// GPD key (`None` for key types the proxy has no key material for).
    pub key: Option<AesKey>,
    /// Last accepted security frame counter (or MAC sequence number).
    pub frame_counter: u32,
    /// Unicast sinks.
    pub unicast_sinks: heapless::Vec<UnicastSink, MAX_UNICAST_SINKS>,
    /// Commissioned groups.
    pub groups: heapless::Vec<SinkGroup, MAX_SINK_GROUPS>,
    /// Groupcast radius (0 = stack default).
    pub groupcast_radius: u8,
    /// Search counter (inactive / invalid entries).
    pub search_counter: u8,
    /// The last write of the counter ([`crate::counter`]).
    persisted: Persisted,
}

/// Key field of an entry whose key the proxy does not know.
const NO_KEY: AesKey = [0; 16];

impl ProxyEntry {
    /// A new, empty, active and valid entry.
    pub fn new(gpd_id: GpdId) -> Self {
        Self {
            gpd_id,
            active: true,
            valid: true,
            mac_seq_cap: false,
            derived_group: false,
            first_to_forward: false,
            in_range: false,
            gpd_fixed: false,
            has_all_unicast_routes: false,
            assigned_alias: None,
            security_level: SecurityLevel::None,
            key_type: KeyType::NoKey,
            key: None,
            frame_counter: 0,
            unicast_sinks: heapless::Vec::new(),
            groups: heapless::Vec::new(),
            groupcast_radius: 0,
            search_counter: 0,
            persisted: Persisted::default(),
        }
    }

    /// Whether the frame counter is stored exactly (written on every
    /// accepted frame) rather than batched; persistence stores this with
    /// the counter ([`crate::counter`]).
    pub fn counter_exact(&self) -> bool {
        self.persisted.exact
    }

    /// The entry as restored from storage that recorded the counter mode
    /// `exact` (storage without the mode restores batched: `false`).
    pub fn with_counter_exact(mut self, exact: bool) -> Self {
        self.persisted.exact = exact;
        self
    }

    /// Whether `self` and `other` differ at most in the frame counter.
    fn same_except_counter(&mut self, other: &Self) -> bool {
        let counters = (self.frame_counter, self.persisted);
        self.frame_counter = other.frame_counter;
        self.persisted = other.persisted;
        let same = *self == *other;
        (self.frame_counter, self.persisted) = counters;
        same
    }

    /// Forget the assigned alias once no sink uses it: with commissioned
    /// groups only, a stored one is how firmware up to 0.1.11 kept the alias
    /// of the group.
    fn drop_unused_alias(&mut self) {
        if !self.derived_group && self.unicast_sinks.is_empty() {
            self.assigned_alias = None;
        }
    }

    /// Whether any sink communication mode remains.
    pub fn has_sinks(&self) -> bool {
        self.derived_group || !self.unicast_sinks.is_empty() || !self.groups.is_empty()
    }

    /// The alias of this GPD outside commissioned groups.
    pub fn alias(&self) -> u16 {
        self.assigned_alias
            .unwrap_or_else(|| derive_alias(&self.gpd_id))
    }

    /// The alias used together with a commissioned group.
    fn group_alias(&self, group: &SinkGroup) -> u16 {
        group.alias.unwrap_or_else(|| derive_alias(&self.gpd_id))
    }

    /// Add commissioned group `group`, or give it another alias. Returns
    /// whether it is new.
    fn add_group(&mut self, group: u16, alias: Option<u16>) -> Result<bool> {
        let alias = alias.filter(|a| *a != 0xFFFF);
        if let Some(g) = self.groups.iter_mut().find(|g| g.group == group) {
            g.alias = alias.or(g.alias);
            return Ok(false);
        }
        self.groups
            .push(SinkGroup { group, alias })
            .map_err(|_| Error::BufferFull)?;
        Ok(true)
    }

    /// Whether another group is forwarded under the alias of `group`.
    fn alias_collides(&self, group: u16) -> bool {
        let Some(own) = self.groups.iter().find(|g| g.group == group) else {
            return false;
        };
        self.groups
            .iter()
            .any(|g| g.group != group && self.group_alias(g) == self.group_alias(own))
    }

    fn uses_group(&self, group: u16) -> bool {
        (self.derived_group && derive_alias(&self.gpd_id) == group)
            || self.groups.iter().any(|g| g.group == group)
    }

    /// Encode in the Proxy Table attribute format (GP 1.1 Table 39), with
    /// the live frame counter. Persistent storage takes
    /// [`encode_stored`](Self::encode_stored).
    pub fn encode(&self, out: &mut [u8]) -> Result<usize> {
        self.encode_counter(self.frame_counter, out)
    }

    /// [`encode`](Self::encode) for persistent storage: a protected entry
    /// carries the counter of its last requested write, which
    /// [`counter_exact`](Self::counter_exact) describes, not the live one. The
    /// live counter of a restored entry is skipped ahead
    /// ([`Proxy::restore`]); stored as if received, every restart would skip
    /// ahead further.
    pub fn encode_stored(&self, out: &mut [u8]) -> Result<usize> {
        let counter = if self.security_level.is_protected() {
            self.persisted.stored(self.frame_counter)
        } else {
            self.frame_counter
        };
        self.encode_counter(counter, out)
    }

    fn encode_counter(&self, frame_counter: u32, out: &mut [u8]) -> Result<usize> {
        let light = self.unicast_sinks.iter().filter(|s| !s.full).count();
        let full = self.unicast_sinks.len() - light;
        let sec_use = self.security_level != SecurityLevel::None;
        let opts: u16 = (self.gpd_id.application_id() as u16)
            | (self.active as u16) << 3
            | (self.valid as u16) << 4
            | (self.mac_seq_cap as u16) << 5
            | ((light > 0) as u16) << 6
            | (self.derived_group as u16) << 7
            | (!self.groups.is_empty() as u16) << 8
            | (self.first_to_forward as u16) << 9
            | (self.in_range as u16) << 10
            | (self.gpd_fixed as u16) << 11
            | (self.has_all_unicast_routes as u16) << 12
            | (self.assigned_alias.is_some() as u16) << 13
            | (sec_use as u16) << 14
            | ((full > 0) as u16) << 15;
        let mut w = Writer::new(out);
        w.u16(opts)?;
        match self.gpd_id {
            GpdId::SrcId(s) => w.u32(s)?,
            GpdId::Ieee { ieee, endpoint } => {
                w.bytes(&ieee)?;
                w.u8(endpoint)?;
            }
        }
        if let Some(a) = self.assigned_alias {
            w.u16(a)?;
        }
        if sec_use {
            w.u8(self.security_level as u8 | (self.key_type as u8) << 2)?;
            w.bytes(&self.key.unwrap_or(NO_KEY))?;
        }
        if sec_use || self.mac_seq_cap {
            w.u32(frame_counter)?;
        }
        let write_sinks = |w: &mut Writer<'_>, want_full: bool| -> Result<()> {
            let n = self
                .unicast_sinks
                .iter()
                .filter(|s| s.full == want_full)
                .count();
            w.u8(n as u8)?;
            for s in self.unicast_sinks.iter().filter(|s| s.full == want_full) {
                w.bytes(&s.ieee)?;
                w.u16(s.nwk)?;
            }
            Ok(())
        };
        if light > 0 {
            write_sinks(&mut w, false)?;
        }
        if !self.groups.is_empty() {
            w.u8(self.groups.len() as u8)?;
            for g in &self.groups {
                w.u16(g.group)?;
                w.u16(g.alias.unwrap_or(0xFFFF))?;
            }
        }
        w.u8(self.groupcast_radius)?;
        if !self.active || !self.valid {
            w.u8(self.search_counter)?;
        }
        if full > 0 {
            // Extended options: bit 0 = Full unicast GPS.
            w.u8(0x01)?;
            write_sinks(&mut w, true)?;
        }
        Ok(w.len())
    }

    /// Decode one entry from the Proxy Table attribute format, returning
    /// the entry and the consumed length.
    pub fn decode(buf: &[u8]) -> Result<(Self, usize)> {
        let mut r = Reader::new(buf);
        let o = r.u16()?;
        let gpd_id = match ApplicationId::from_bits(o as u8)? {
            ApplicationId::SrcId => GpdId::SrcId(r.u32()?),
            ApplicationId::Ieee => {
                let ieee = r.array::<8>()?;
                GpdId::Ieee {
                    ieee,
                    endpoint: r.u8()?,
                }
            }
            ApplicationId::Lped => return Err(Error::Unsupported),
        };
        let mut e = Self::new(gpd_id);
        e.active = o & (1 << 3) != 0;
        e.valid = o & (1 << 4) != 0;
        e.mac_seq_cap = o & (1 << 5) != 0;
        e.derived_group = o & (1 << 7) != 0;
        e.first_to_forward = o & (1 << 9) != 0;
        e.in_range = o & (1 << 10) != 0;
        e.gpd_fixed = o & (1 << 11) != 0;
        e.has_all_unicast_routes = o & (1 << 12) != 0;
        if o & (1 << 13) != 0 {
            e.assigned_alias = Some(r.u16()?);
        }
        let sec_use = o & (1 << 14) != 0;
        if sec_use {
            let so = r.u8()?;
            e.security_level = SecurityLevel::from_bits(so);
            if !e.security_level.is_protected() {
                return Err(Error::Unsupported);
            }
            e.key_type = KeyType::from_bits(so >> 2)?;
            // An entry without a key is encoded with zeros.
            e.key = Some(r.array::<16>()?).filter(|k| *k != NO_KEY);
        }
        if sec_use || e.mac_seq_cap {
            e.frame_counter = r.u32()?;
        }
        e.persisted = Persisted::at(e.frame_counter, false);
        let read_sinks = |r: &mut Reader<'_>, e: &mut Self, full: bool| -> Result<()> {
            let n = r.u8()?;
            for _ in 0..n {
                let ieee = r.array::<8>()?;
                let nwk = r.u16()?;
                e.unicast_sinks
                    .push(UnicastSink { ieee, nwk, full })
                    .map_err(|_| Error::BufferFull)?;
            }
            Ok(())
        };
        if o & (1 << 6) != 0 {
            read_sinks(&mut r, &mut e, false)?;
        }
        if o & (1 << 8) != 0 {
            let n = r.u8()?;
            for _ in 0..n {
                let group = r.u16()?;
                let alias = r.u16()?;
                e.groups
                    .push(SinkGroup {
                        group,
                        alias: (alias != 0xFFFF).then_some(alias),
                    })
                    .map_err(|_| Error::BufferFull)?;
            }
        }
        e.groupcast_radius = r.u8()?;
        if !e.active || !e.valid {
            e.search_counter = r.u8()?;
        }
        if o & (1 << 15) != 0 {
            let ext = r.u8()?;
            if ext & 0x01 != 0 {
                read_sinks(&mut r, &mut e, true)?;
            }
        }
        Ok((e, buf.len() - r.remaining()))
    }

    /// Locate the GPD ID bytes and the 4-byte frame counter (when present)
    /// in an entry produced by [`encode`](Self::encode), without decoding
    /// the rest, so storage can update a counter in place.
    pub fn encoded_layout(buf: &[u8]) -> Result<(core::ops::Range<usize>, Option<usize>)> {
        let mut r = Reader::new(buf);
        let o = r.u16()?;
        let id_len = match ApplicationId::from_bits(o as u8)? {
            ApplicationId::SrcId => 4,
            ApplicationId::Ieee => 9,
            ApplicationId::Lped => return Err(Error::Unsupported),
        };
        let id = 2..2 + id_len;
        let sec_use = o & (1 << 14) != 0;
        let at = id.end + if o & (1 << 13) != 0 { 2 } else { 0 } + if sec_use { 17 } else { 0 };
        let counter = (sec_use || o & (1 << 5) != 0).then_some(at);
        if buf.len() < counter.map_or(at, |c| c + 4) {
            return Err(Error::Truncated);
        }
        Ok((id, counter))
    }
}

/// Destination address of a proxy transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DestAddr {
    /// APS group addressing (NWK broadcast 0xFFFD).
    Group(u16),
    /// NWK broadcast with APS unicast delivery to the GP endpoint.
    Broadcast(u16),
    /// APS unicast.
    Unicast {
        /// Sink NWK address.
        nwk: u16,
        /// Sink IEEE address, when known.
        ieee: Option<IeeeAddress>,
    },
}

/// Payload of a proxy transmission.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TxFrame {
    /// Green Power cluster command from the GP client to the GP server
    /// (APS profile 0xA1E0, endpoints 242 → 242, no APS ACK).
    GpCommand {
        /// ZCL command identifier ([`server_cmd`]).
        command_id: u8,
        /// ZCL payload.
        payload: heapless::Vec<u8, MAX_GP_COMMAND_LEN>,
    },
    /// ZDO `Device_annce` for an alias (A.3.6.3.4.2): NWK address = alias,
    /// IEEE 0xFFFFFFFFFFFFFFFF, ZDO TSN 0.
    DeviceAnnce {
        /// The alias being defended.
        alias: u16,
    },
}

/// One transmission requested by the proxy.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GpTx {
    /// Destination.
    pub dest: DestAddr,
    /// NWK alias source address and sequence number, if aliasing is used.
    pub alias: Option<(u16, u8)>,
    /// NWK radius (0 = stack default).
    pub radius: u8,
    /// Frame to send.
    pub frame: TxFrame,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Dest {
    addr: DestAddr,
    alias: Option<(u16, u8)>,
    radius: u8,
    #[cfg(feature = "proxy-full")]
    full_unicast: bool,
}

#[cfg(feature = "proxy-full")]
#[derive(Debug, Clone, PartialEq, Eq)]
struct NotificationRetry {
    due_ms: u32,
    gpd_id: GpdId,
    frame_counter: u32,
    sink_nwk: u16,
    sink_ieee: IeeeAddress,
    tx: GpTx,
    retries_left: u8,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct Pending {
    due_ms: u32,
    /// GPDF identity (GPD, counter) for cancellation by other proxies.
    origin: Option<(GpdId, u32)>,
    rx_after_tx: bool,
    link: GppGpdLink,
    frame: TxFrame,
    dests: heapless::Vec<Dest, MAX_DESTINATIONS>,
    /// At least one destination was handed out by `poll`.
    started: bool,
}

/// One gpTxQueue entry: a GPDF waiting for the GPD's next `rxAfterTx`
/// window.
#[cfg(feature = "proxy-bidirectional")]
#[derive(Debug, Clone, PartialEq, Eq)]
struct TxQueueEntry {
    /// GPD the frame is for; SrcID 0 for a Maintenance frame (Channel
    /// Configuration).
    gpd_id: GpdId,
    command_id: u8,
    payload: heapless::Vec<u8, MAX_DOWNLINK_PAYLOAD>,
    expires_ms: u32,
    /// Queued by this node's own sink (a combo commissioning a GPD it hears
    /// directly): kept when another sink's Response appoints another
    /// TempMaster, and not replaced by another sink's Response.
    #[cfg(feature = "sink")]
    local: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CommissioningState {
    originator: u16,
    deadline_ms: Option<u32>,
    exit_on_first_pairing: bool,
    unicast: bool,
}

/// Why a GPDF did not produce a transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DropReason {
    /// Frame direction is towards a GPD.
    ToGpd,
    /// Commissioning-class command outside commissioning mode.
    NotCommissioning,
    /// No active and valid Proxy Table entry.
    NoEntry,
    /// Security level / key type do not match the entry.
    SecurityMismatch,
    /// MIC verification failed or no key is available.
    AuthFailed,
    /// Frame counter / sequence number is not fresh.
    Stale,
    /// Duplicate within gpDuplicateTimeout.
    Duplicate,
    /// Reserved SrcID or malformed payload.
    Invalid,
    /// IEEE-addressed GPDs require the Full Proxy feature.
    UnsupportedApplicationId,
    /// The proxy is temporarily on a GPD's transmit channel to deliver a
    /// Channel Configuration; only that GPD's Channel Request is served.
    OffChannel,
    /// Transmission queue full.
    QueueFull,
}

/// Result of feeding a GPDF to the proxy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpdfOutcome {
    /// A GP Notification was scheduled.
    Notification,
    /// A GP Commissioning Notification was scheduled.
    CommissioningNotification,
    /// The frame was dropped.
    Dropped(DropReason),
}

/// Group membership change for the GP endpoint requested by the proxy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GroupChange {
    /// Add GPEP (242) to the group.
    Join(u16),
    /// Remove GPEP (242) from the group.
    Leave(u16),
}

/// Why the proxy left commissioning mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommissioningExit {
    /// The originating sink sent Proxy Commissioning Mode (exit).
    Explicit,
    /// A GP Pairing arrived and the window requested exit on first pairing.
    FirstPairing,
    /// The commissioning window elapsed (reported by
    /// [`Proxy::take_commissioning_timeout`]).
    Timeout,
}

/// Commissioning mode transition caused by a Green Power cluster command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommissioningEvent {
    /// Commissioning mode entered. `window_s` is `None` when the window
    /// ends only on an explicit exit or the first pairing.
    Entered {
        originator: u16,
        window_s: Option<u16>,
    },
    /// The originator sent a new enter command while the proxy was in
    /// commissioning mode; the previous window ends and this one starts.
    Replaced { window_s: Option<u16> },
    /// Commissioning mode left.
    Left(CommissioningExit),
}

/// Effects of a received Green Power cluster command.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CommandEffects {
    /// GPEP group membership changes.
    pub groups: heapless::Vec<GroupChange, 4>,
    /// Commissioning mode transition, if any.
    pub commissioning: Option<CommissioningEvent>,
    /// The Pairing left the GPD with two commissioned groups under one
    /// alias. GP Notifications to both carry the same alias sequence number
    /// too (A.3.6.3.3.2), so the network takes the second for a repeat of
    /// the first and drops it. Both are kept: the entry has room for them
    /// (A.3.5.2.3), and the second is reached once the first is removed.
    pub alias_collision: bool,
}

/// GPDF forwarding counters (wrapping), for diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ForwardStats {
    /// GPDF forwards (GP Notification / Commissioning Notification) whose
    /// first transmission [`Proxy::poll`] handed out.
    pub sent: u32,
    /// GPDF forwards cancelled before any transmission because another
    /// proxy tunnelled the same GPDF first (A.3.5.2.1).
    pub cancelled: u32,
    /// Full-unicast forwards whose retry state could not be queued.
    #[cfg(feature = "proxy-full")]
    pub retry_queue_full: u32,
}

/// Our pending forward of a GPDF that another proxy's GP Notification
/// cancelled (returned by [`Proxy::on_server_command`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CancelledForward {
    /// GPD of the cancelled forward.
    pub gpd_id: GpdId,
    /// Security frame counter / sequence number of the GPDF.
    pub frame_counter: u32,
}

/// The Green Power proxy state machine with `N` Proxy Table entries and a
/// transmission queue of `Q` scheduled GPDF forwards.
pub struct Proxy<const N: usize, const Q: usize> {
    config: ProxyConfig,
    own_nwk: u16,
    table: heapless::Vec<ProxyEntry, N>,
    dup: DuplicateFilter<8>,
    commissioning: Option<CommissioningState>,
    pending: heapless::Vec<Pending, Q>,
    #[cfg(feature = "proxy-full")]
    notification_retries: heapless::Vec<NotificationRetry, NOTIFICATION_RETRY_QUEUE_LEN>,
    dirty: bool,
    /// Bounds exact frame-counter writes ([`crate::counter`]).
    exact_budget: crate::counter::ExactBudget,
    /// The GP Response being handled came from this node's own sink.
    #[cfg(feature = "sink")]
    response_from_own_sink: bool,
    /// The commissioning window elapsed and the owner was not told yet.
    commissioning_timed_out: bool,
    stats: ForwardStats,
    #[cfg(feature = "proxy-bidirectional")]
    bidi: Bidirectional,
}

/// TempMaster state of a bidirectional proxy.
#[cfg(feature = "proxy-bidirectional")]
struct Bidirectional {
    /// The platform transmits a GPDF at gpTxOffset after a received GPDF.
    capable: bool,
    /// IEEE 802.15.4 channel of the network (0 = unknown).
    operational_channel: u8,
    tx_queue: heapless::Vec<TxQueueEntry, GP_TX_QUEUE_LEN>,
    /// GPD this proxy was last appointed TempMaster for; it uses the
    /// shortest tunnelling delay for that GPD (A.3.9.1 step 12).
    temp_master_for: Option<GpdId>,
    /// Temporary transmit channel for a Channel Configuration delivery
    /// (A.3.9.1 step 8), and when the proxy gives up waiting there.
    #[cfg(feature = "proxy-full")]
    transmit_channel: Option<TransmitChannel>,
}

#[cfg(feature = "proxy-full")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TransmitChannel {
    channel: u8,
    until_ms: u32,
}

fn due(now: u32, deadline: u32) -> bool {
    now.wrapping_sub(deadline) < 0x8000_0000
}

/// gppTunnelingDelay (GP 1.1.1 A.3.6.3.1) for a GPDF received with `link`.
///
/// `Dmin` is [`D_MIN_B_MS`] when the GPDF had `RxAfterTx` set, otherwise
/// [`D_MIN_U_MS`]. `shortest` (FirstToForward of a full unicast entry, or
/// the TempMaster) gives `Dmin`; `no_route` gives `Dmin + Dmax`; otherwise
/// `Dmin` plus [`QUALITY_STEP_MS`] per Link quality step below Excellent
/// (0, 32, 64 or 96 ms).
pub fn tunneling_delay_ms(
    rx_after_tx: bool,
    shortest: bool,
    no_route: bool,
    link: GppGpdLink,
) -> u32 {
    let d_min = if rx_after_tx { D_MIN_B_MS } else { D_MIN_U_MS };
    if no_route {
        return d_min + D_MAX_MS;
    }
    if shortest {
        return d_min;
    }
    d_min + (3 - u32::from(link.link_quality())) * QUALITY_STEP_MS
}

impl<const N: usize, const Q: usize> Proxy<N, Q> {
    /// Create an empty proxy.
    pub const fn new(config: ProxyConfig) -> Self {
        Self {
            config,
            own_nwk: 0xFFFE,
            table: heapless::Vec::new(),
            dup: DuplicateFilter::new(crate::dup::DUPLICATE_TIMEOUT_MS),
            commissioning: None,
            pending: heapless::Vec::new(),
            #[cfg(feature = "proxy-full")]
            notification_retries: heapless::Vec::new(),
            dirty: false,
            exact_budget: crate::counter::ExactBudget::new(),
            #[cfg(feature = "sink")]
            response_from_own_sink: false,
            commissioning_timed_out: false,
            stats: ForwardStats {
                sent: 0,
                cancelled: 0,
                #[cfg(feature = "proxy-full")]
                retry_queue_full: 0,
            },
            #[cfg(feature = "proxy-bidirectional")]
            bidi: Bidirectional {
                capable: false,
                operational_channel: 0,
                tx_queue: heapless::Vec::new(),
                temp_master_for: None,
                #[cfg(feature = "proxy-full")]
                transmit_channel: None,
            },
        }
    }

    fn counter_policy(&self) -> crate::counter::CounterPolicy {
        crate::counter::CounterPolicy {
            stride: self.config.counter_persist_stride.max(1),
            exact_burst: self.config.exact_counter_burst,
            exact_refill_ms: self.config.exact_counter_refill_ms,
        }
    }

    /// Active configuration.
    pub fn config(&self) -> &ProxyConfig {
        &self.config
    }

    /// Replace the configuration (product policy).
    pub fn set_config(&mut self, config: ProxyConfig) {
        self.config = config;
    }

    /// Drop the Proxy Table and all volatile state (leave / factory reset).
    /// The emptied table is reported by [`take_dirty`](Self::take_dirty) so
    /// the owner persists the reset.
    pub fn clear(&mut self) {
        self.table.clear();
        self.pending.clear();
        #[cfg(feature = "proxy-full")]
        self.notification_retries.clear();
        self.commissioning = None;
        self.commissioning_timed_out = false;
        self.dup = DuplicateFilter::new(crate::dup::DUPLICATE_TIMEOUT_MS);
        self.dirty = true;
        #[cfg(feature = "proxy-bidirectional")]
        {
            self.bidi.tx_queue.clear();
            self.bidi.temp_master_for = None;
            #[cfg(feature = "proxy-full")]
            {
                self.bidi.transmit_channel = None;
            }
        }
    }

    /// Whether this proxy acts as TempMaster: built with
    /// `proxy-bidirectional` and the platform declared, through
    /// [`set_bidirectional_capable`](Self::set_bidirectional_capable), that it
    /// can transmit a GPDF at gpTxOffset after a received one.
    pub fn bidirectional(&self) -> bool {
        #[cfg(feature = "proxy-bidirectional")]
        {
            self.bidi.capable
        }
        #[cfg(not(feature = "proxy-bidirectional"))]
        {
            false
        }
    }

    /// Declare whether the platform can transmit a queued GPDF at
    /// [`ProxyConfig::tx_offset_us`] after the end of a received GPDF,
    /// without CSMA/CA. Without it the proxy stays unidirectional: it does not
    /// advertise bidirectional operation and rejects GP Responses that
    /// appoint it TempMaster.
    #[cfg(feature = "proxy-bidirectional")]
    pub fn set_bidirectional_capable(&mut self, capable: bool) {
        self.bidi.capable = capable;
        if !capable {
            self.bidi.tx_queue.clear();
            #[cfg(feature = "proxy-full")]
            {
                self.bidi.transmit_channel = None;
            }
        }
    }

    /// Update the network's IEEE 802.15.4 channel (11..=26).
    #[cfg(feature = "proxy-bidirectional")]
    pub fn set_operational_channel(&mut self, channel: u8) {
        if self.bidi.operational_channel != channel {
            self.bidi.operational_channel = channel;
            self.bidi.tx_queue.clear();
            #[cfg(feature = "proxy-full")]
            {
                self.bidi.transmit_channel = None;
            }
        }
    }

    /// The channel the radio must be on for a Channel Configuration
    /// delivery (A.3.9.1 step 8), or `None` when the proxy needs the
    /// operational channel. The owner tunes the radio to it and back; while
    /// it is set the proxy serves only Channel Requests and defers its
    /// network transmissions.
    #[cfg(feature = "proxy-full")]
    pub fn transmit_channel(&self, now_ms: u32) -> Option<u8> {
        self.bidi
            .transmit_channel
            .filter(|t| !due(now_ms, t.until_ms))
            .map(|t| t.channel)
    }

    /// Leave the transmit channel once its delivery is done or timed out,
    /// dropping an undelivered Channel Configuration.
    #[cfg(feature = "proxy-full")]
    fn expire_transmit_channel(&mut self, now_ms: u32) {
        if self
            .bidi
            .transmit_channel
            .is_some_and(|t| due(now_ms, t.until_ms))
        {
            self.end_transmit_channel();
        }
    }

    #[cfg(feature = "proxy-full")]
    fn end_transmit_channel(&mut self) {
        if self.bidi.transmit_channel.take().is_some() {
            self.bidi.tx_queue.retain(|e| e.gpd_id != GpdId::SrcId(0));
        }
    }

    /// Drop a pending Channel Configuration delivery, e.g. when the radio
    /// cannot tune to its transmit channel.
    #[cfg(feature = "proxy-full")]
    pub fn abandon_transmit_channel(&mut self) {
        self.end_transmit_channel();
    }

    #[cfg(feature = "proxy-full")]
    fn on_transmit_channel(&self, now_ms: u32) -> bool {
        self.transmit_channel(now_ms).is_some()
    }

    /// Whether this proxy has no gpTxQueue room for `gpd` (Notification
    /// option gppTxQueueFull, A.3.5.2.1). A proxy that cannot act as
    /// TempMaster has no room for any GPD.
    fn tx_queue_full_for(&self, _gpd: &GpdId, _now_ms: u32) -> bool {
        #[cfg(feature = "proxy-bidirectional")]
        {
            let q = &self.bidi.tx_queue;
            !self.bidi.capable
                || (!q.iter().any(|e| e.gpd_id.matches(_gpd))
                    && q.iter().filter(|e| !due(_now_ms, e.expires_ms)).count() >= GP_TX_QUEUE_LEN)
        }
        #[cfg(not(feature = "proxy-bidirectional"))]
        {
            true
        }
    }

    /// Whether this proxy is the GPD's current TempMaster.
    fn is_temp_master_for(&self, _gpd: &GpdId) -> bool {
        #[cfg(feature = "proxy-bidirectional")]
        {
            self.bidi.temp_master_for.is_some_and(|g| g.matches(_gpd))
        }
        #[cfg(not(feature = "proxy-bidirectional"))]
        {
            false
        }
    }

    /// Update this node's NWK address (after join / rejoin / conflict).
    pub fn set_own_nwk(&mut self, nwk: u16) {
        self.own_nwk = nwk;
    }

    /// Whether the proxy is in commissioning mode.
    pub fn in_commissioning_mode(&self) -> bool {
        self.commissioning.is_some()
    }

    /// Returns and clears the "commissioning window elapsed" event. The
    /// window is closed by [`poll`](Self::poll) or by the next Green Power
    /// cluster command once its deadline passed; check this after both.
    pub fn take_commissioning_timeout(&mut self) -> bool {
        core::mem::take(&mut self.commissioning_timed_out)
    }

    /// GPDF forwarding counters since start-up.
    pub fn forward_stats(&self) -> ForwardStats {
        self.stats
    }

    fn expire_commissioning(&mut self, now_ms: u32) {
        if let Some(c) = self.commissioning
            && c.deadline_ms.is_some_and(|d| due(now_ms, d))
        {
            self.commissioning = None;
            self.commissioning_timed_out = true;
        }
    }

    /// Write the counters of quiet GPDs exactly ([`crate::counter`]) as far
    /// as the budget allows.
    fn settle_counters(&mut self, now_ms: u32) {
        if !self
            .exact_budget
            .settle_due()
            .is_some_and(|d| due(now_ms, d))
        {
            return;
        }
        let policy = self.counter_policy();
        let mut left = false;
        for e in self.table.iter_mut().filter(|e| e.persisted.unsettled) {
            left = !self.exact_budget.take(now_ms, &policy);
            if left {
                break;
            }
            e.persisted.write_exactly(e.frame_counter);
            self.dirty = true;
        }
        self.exact_budget.settled(left, &policy);
    }

    /// Before a restart that is known ahead: every counter is to be written
    /// exactly, so that no new frame is rejected afterwards. The table is
    /// then dirty if one was not.
    pub fn settle_all(&mut self) {
        for e in &mut self.table {
            if e.security_level.is_protected()
                && (!e.persisted.exact || e.persisted.counter != e.frame_counter)
            {
                e.persisted.write_exactly(e.frame_counter);
                self.dirty = true;
            }
        }
    }

    /// Proxy Table entries.
    pub fn entries(&self) -> &[ProxyEntry] {
        &self.table
    }

    /// Restore an entry from persistent storage.
    ///
    /// A protected entry's frame counter is moved to the highest value the
    /// proxy may have accepted before the reboot: the stored counter when it
    /// was written exactly, otherwise `stored + counter_persist_stride - 1`
    /// ([`crate::counter`]), so no frame it saw is accepted again. The
    /// persisted value stays the stored one.
    pub fn restore(&mut self, mut entry: ProxyEntry) -> Result<()> {
        if entry.security_level.is_protected() {
            entry.frame_counter = self
                .counter_policy()
                .restore_floor(entry.persisted.counter, entry.persisted.exact);
        }
        if let Some(i) = self.find(&entry.gpd_id) {
            self.table[i] = entry;
            return Ok(());
        }
        self.table.push(entry).map_err(|_| Error::BufferFull)
    }

    /// GPEP groups required by the current table (for restoring group
    /// membership after reboot).
    pub fn required_groups(&self) -> impl Iterator<Item = u16> + '_ {
        self.table.iter().flat_map(|e| {
            let derived = e.derived_group.then(|| derive_alias(&e.gpd_id));
            derived.into_iter().chain(e.groups.iter().map(|g| g.group))
        })
    }

    /// Encode a GP *client* cluster attribute served by this proxy (GP 1.1
    /// A.3.4.2) into `out` as ZCL data. Returns the ZCL data type and the
    /// encoded length, or `None` for an unsupported attribute.
    ///
    /// The Proxy Table attribute is a long octet string of the encoded
    /// entries; when it does not fit `out` the result is
    /// [`Error::BufferFull`] and sinks use Proxy Table Request instead.
    pub fn read_attribute(&self, id: u16, out: &mut [u8]) -> Result<Option<(u8, usize)>> {
        const UINT8: u8 = 0x20;
        const UINT16: u8 = 0x21;
        const BITMAP24: u8 = 0x1A;
        const LONG_OCTET_STRING: u8 = 0x43;
        let mut w = Writer::new(out);
        let data_type = match id {
            attr::GPP_MAX_PROXY_TABLE_ENTRIES => {
                w.u8(N.min(u8::MAX as usize) as u8)?;
                UINT8
            }
            #[cfg(feature = "proxy-full")]
            attr::GPP_NOTIFICATION_RETRY_NUMBER => {
                w.u8(self.config.notification_retry_number)?;
                UINT8
            }
            #[cfg(feature = "proxy-full")]
            attr::GPP_NOTIFICATION_RETRY_TIMER => {
                w.u8(self.config.notification_retry_timer_ms)?;
                UINT8
            }
            attr::PROXY_TABLE => {
                let mut total = 0usize;
                let mut tmp = [0u8; MAX_ENTRY_ENCODED_LEN];
                for e in &self.table {
                    total += e.encode(&mut tmp)?;
                }
                w.u16(u16::try_from(total).map_err(|_| Error::BufferFull)?)?;
                for e in &self.table {
                    let n = e.encode(&mut tmp)?;
                    w.bytes(&tmp[..n])?;
                }
                LONG_OCTET_STRING
            }
            attr::GPP_FUNCTIONALITY => {
                let bidirectional = if self.bidirectional() {
                    functionality::BIDIRECTIONAL
                } else {
                    0
                };
                let full_proxy = if cfg!(feature = "proxy-full") {
                    functionality::FULL_UNICAST | functionality::IEEE_ADDRESS
                } else {
                    0
                };
                w.u24(functionality::BASIC_PROXY | bidirectional | full_proxy)?;
                BITMAP24
            }
            attr::GPP_ACTIVE_FUNCTIONALITY => {
                // A.3.4.2.8: GP feature set, remaining sub-fields reserved 1.
                w.u24(0x00FF_FFFF)?;
                BITMAP24
            }
            attr::CLUSTER_REVISION => {
                w.u16(GP_CLUSTER_REVISION)?;
                UINT16
            }
            _ => return Ok(None),
        };
        Ok(Some((data_type, w.len())))
    }

    /// Returns and clears the "table changed, persist it" flag.
    pub fn take_dirty(&mut self) -> bool {
        core::mem::take(&mut self.dirty)
    }

    /// Set the "table changed, persist it" flag again, e.g. after the owner
    /// failed to persist a snapshot.
    pub fn mark_dirty(&mut self) {
        self.dirty = true;
    }

    fn find(&self, gpd: &GpdId) -> Option<usize> {
        self.table.iter().position(|e| e.gpd_id.matches(gpd))
    }

    /// Next time `poll` has work, if any.
    pub fn next_deadline(&self) -> Option<u32> {
        // Network transmissions wait until the radio is back on the
        // operational channel.
        #[cfg(feature = "proxy-full")]
        if let Some(t) = self.bidi.transmit_channel {
            return Some(t.until_ms);
        }
        let mut best: Option<u32> = self.commissioning.and_then(|c| c.deadline_ms);
        for p in &self.pending {
            best = Some(match best {
                Some(b) if due(p.due_ms, b) => b,
                _ => p.due_ms,
            });
        }
        #[cfg(feature = "proxy-full")]
        for retry in &self.notification_retries {
            best = Some(match best {
                Some(b) if due(retry.due_ms, b) => b,
                _ => retry.due_ms,
            });
        }
        if let Some(settle) = self.exact_budget.settle_due() {
            best = Some(match best {
                Some(b) if due(settle, b) => b,
                _ => settle,
            });
        }
        best
    }

    /// Process timers and return the next due transmission, if any. Call
    /// repeatedly until it returns `None`.
    pub fn poll(&mut self, now_ms: u32) -> Option<GpTx> {
        self.expire_commissioning(now_ms);
        self.settle_counters(now_ms);
        #[cfg(feature = "proxy-full")]
        {
            self.expire_transmit_channel(now_ms);
            if self.on_transmit_channel(now_ms) {
                return None;
            }
        }
        #[cfg(feature = "proxy-full")]
        if let Some(i) = self
            .notification_retries
            .iter()
            .position(|r| due(now_ms, r.due_ms))
        {
            let mut retry = self.notification_retries.remove(i);
            let sink = self.find(&retry.gpd_id).and_then(|i| {
                self.table[i]
                    .unicast_sinks
                    .iter()
                    .find(|sink| sink.ieee == retry.sink_ieee && sink.full)
                    .copied()
            });
            if let Some(sink) = sink {
                retry.sink_nwk = sink.nwk;
                retry.tx.dest = DestAddr::Unicast {
                    nwk: sink.nwk,
                    ieee: Some(sink.ieee),
                };
                let tx = retry.tx.clone();
                if retry.retries_left > 1 {
                    retry.retries_left -= 1;
                    retry.due_ms =
                        now_ms.wrapping_add(u32::from(self.config.notification_retry_timer_ms));
                    let _ = self.notification_retries.push(retry);
                }
                return Some(tx);
            }
        }
        let idx = self.pending.iter().position(|p| due(now_ms, p.due_ms))?;
        let p = &mut self.pending[idx];
        if p.origin.is_some() && !p.started {
            self.stats.sent = self.stats.sent.wrapping_add(1);
        }
        p.started = true;
        let d = p.dests.remove(0);
        let tx = GpTx {
            dest: d.addr,
            alias: d.alias,
            radius: d.radius,
            frame: p.frame.clone(),
        };
        let forwarded_group = matches!(d.addr, DestAddr::Group(_));
        let origin = p.origin;
        #[cfg(feature = "proxy-full")]
        let retry = (d.full_unicast && self.config.notification_retry_number > 0)
            .then(|| {
                let (gpd_id, frame_counter) = origin?;
                let DestAddr::Unicast {
                    nwk: sink_nwk,
                    ieee: Some(sink_ieee),
                } = d.addr
                else {
                    return None;
                };
                Some(NotificationRetry {
                    due_ms: now_ms.wrapping_add(u32::from(self.config.notification_retry_timer_ms)),
                    gpd_id,
                    frame_counter,
                    sink_nwk,
                    sink_ieee,
                    tx: tx.clone(),
                    retries_left: self.config.notification_retry_number,
                })
            })
            .flatten();
        if p.dests.is_empty() {
            self.pending.swap_remove(idx);
        }
        if forwarded_group
            && let Some((gpd, _)) = origin
            && let Some(i) = self.find(&gpd)
        {
            self.table[i].first_to_forward = true;
        }
        #[cfg(feature = "proxy-full")]
        if let Some(retry) = retry
            && self.notification_retries.push(retry).is_err()
        {
            self.stats.retry_queue_full = self.stats.retry_queue_full.wrapping_add(1);
        }
        Some(tx)
    }

    fn schedule(&mut self, p: Pending) -> Result<()> {
        self.pending.push(p).map_err(|_| Error::BufferFull)
    }

    /// Take destination `heard` from the pending forwards of GPDF (`gpd`,
    /// `counter`) for which `yields` holds; counts those left without any
    /// before their first transmission as cancelled.
    fn cancel_where(
        &mut self,
        gpd: &GpdId,
        counter: u32,
        heard: DestAddr,
        mut yields: impl FnMut(&Pending) -> bool,
    ) -> Option<CancelledForward> {
        let mut cancelled = None;
        let stats = &mut self.stats;
        self.pending.retain_mut(|p| {
            let same = p
                .origin
                .is_some_and(|(g, c)| g.matches(gpd) && c == counter);
            if !same || !yields(p) {
                return true;
            }
            p.dests.retain(|d| d.addr != heard);
            if !p.dests.is_empty() {
                return true;
            }
            if !p.started {
                stats.cancelled = stats.cancelled.wrapping_add(1);
                cancelled = Some(CancelledForward {
                    gpd_id: *gpd,
                    frame_counter: counter,
                });
            }
            false
        });
        cancelled
    }

    /// Process a received GPDF.
    ///
    /// `link` is the GPP-GPD link computed from the received RSSI/LQI.
    pub fn on_gpdf<P: ForwardAesProvider>(
        &mut self,
        aes: &mut P,
        frame: &Gpdf<'_>,
        link: GppGpdLink,
        now_ms: u32,
    ) -> GpdfOutcome {
        use DropReason::*;
        let h = &frame.header;
        if h.to_gpd {
            return GpdfOutcome::Dropped(ToGpd);
        }
        if h.app_id == ApplicationId::Ieee && !cfg!(feature = "proxy-full") {
            return GpdfOutcome::Dropped(UnsupportedApplicationId);
        }
        // The Channel Request that releases the Channel Configuration was
        // already served by `take_downlink`; nothing is tunnelled from here.
        #[cfg(feature = "proxy-full")]
        {
            self.expire_transmit_channel(now_ms);
            if self.on_transmit_channel(now_ms) {
                return GpdfOutcome::Dropped(OffChannel);
            }
        }
        let gpd = h.gpd_id.unwrap_or(GpdId::SrcId(0));
        let entry_idx = self.find(&gpd);
        let protected = h.security_level.is_protected();
        let counter = if protected {
            h.frame_counter
        } else {
            frame.mac_seq as u32
        };

        // Security processing (GP-SEC, A.3.7.3).
        let mut clear = security::GpdPayload::new();
        let sec_ok = if protected {
            match entry_idx.and_then(|i| {
                let e = &self.table[i];
                let key_ok = e.security_level == h.security_level
                    && e.key_type.is_individual() == h.individual_key;
                key_ok.then_some(e.key).flatten()
            }) {
                Some(key) => match security::open(aes, &key, frame, Direction::FromGpd) {
                    Ok(pt) => {
                        clear = pt;
                        true
                    }
                    Err(_) => false,
                },
                None => false,
            }
        } else {
            let _ = clear.extend_from_slice(frame.payload);
            true
        };

        let command_id = if sec_ok { clear.first().copied() } else { None };
        let commissioning_cmd =
            command_id.is_some_and(cmd::is_commissioning) || h.frame_type == FrameType::Maintenance;

        // GP 1.1.2 A.3.9.1 step 12.
        if self.commissioning.is_some()
            && (!sec_ok
                || commissioning_cmd
                || command_id.is_some_and(cmd::is_manufacturer_defined)
                || h.auto_commissioning)
        {
            if gpd.is_reserved() && command_id != Some(cmd::CHANNEL_REQUEST) {
                return GpdfOutcome::Dropped(Invalid);
            }
            // Before the frame counts as seen: a repeat may find room.
            if self.pending.is_full() {
                return GpdfOutcome::Dropped(QueueFull);
            }
            if self.dup.check_and_record(&gpd, counter, now_ms) {
                return GpdfOutcome::Dropped(Duplicate);
            }
            return self.commissioning_notification(frame, &gpd, sec_ok, &clear, link, now_ms);
        }

        // A paired GPD may say outside commissioning mode that it starts anew
        // or leaves: its sinks are told (A.3.5.2.3). Everything else waits for
        // commissioning mode.
        let for_sinks = h.frame_type != FrameType::Maintenance
            && entry_idx.is_some()
            && matches!(command_id, Some(cmd::COMMISSIONING | cmd::DECOMMISSIONING));
        if commissioning_cmd && !for_sinks {
            return GpdfOutcome::Dropped(NotCommissioning);
        }
        let Some(i) = entry_idx else {
            return GpdfOutcome::Dropped(NoEntry);
        };
        {
            let e = &mut self.table[i];
            if e.active && !e.in_range {
                e.in_range = true;
            }
            if !e.active || !e.valid {
                return GpdfOutcome::Dropped(NoEntry);
            }
            if e.security_level != h.security_level
                || (protected && e.key_type.is_individual() != h.individual_key)
            {
                return GpdfOutcome::Dropped(SecurityMismatch);
            }
        }
        if !sec_ok {
            return GpdfOutcome::Dropped(AuthFailed);
        }
        if clear.is_empty() {
            return GpdfOutcome::Dropped(Invalid);
        }
        // Freshness (A.3.6.1.3): without protection every number that passes
        // the duplicate filter is accepted. The GPD may have been out of reach
        // for any number of frames.
        {
            let e = &self.table[i];
            if protected && h.frame_counter <= e.frame_counter {
                return GpdfOutcome::Dropped(Stale);
            }
            // Before the frame counts as seen: a repeat may find room.
            if e.has_sinks() && self.pending.is_full() {
                return GpdfOutcome::Dropped(QueueFull);
            }
        }
        if self.dup.check_and_record(&gpd, counter, now_ms) {
            return GpdfOutcome::Dropped(Duplicate);
        }
        let policy = self.counter_policy();
        let e = &mut self.table[i];
        if protected {
            e.frame_counter = counter;
            let event = command_id.is_some_and(crate::counter::is_event_command);
            if e.persisted
                .on_accepted(counter, event, &mut self.exact_budget, &policy, now_ms)
            {
                self.dirty = true;
            }
        } else if e.mac_seq_cap {
            // Nothing is checked against it, so it is not worth a write.
            e.frame_counter = counter;
        }
        match self.notification(i, frame, &clear, link, now_ms) {
            Ok(()) => GpdfOutcome::Notification,
            Err(_) => GpdfOutcome::Dropped(QueueFull),
        }
    }

    fn notification(
        &mut self,
        i: usize,
        frame: &Gpdf<'_>,
        clear: &[u8],
        link: GppGpdLink,
        now_ms: u32,
    ) -> Result<()> {
        let h = &frame.header;
        // A commissioning command gets no reply in operational mode (A.3.5.2.3).
        let rx_after_tx = h.rx_after_tx && !cmd::is_commissioning(clear[0]);
        let e = &self.table[i];
        let light_unicast = e.unicast_sinks.iter().any(|s| !s.full);
        let full_unicast = e.unicast_sinks.iter().any(|s| s.full);
        let n = Notification {
            gpd_id: e.gpd_id,
            also_unicast: light_unicast || full_unicast,
            also_derived_group: e.derived_group,
            also_commissioned_group: !e.groups.is_empty(),
            security_level: h.security_level,
            key_type: if h.security_level.is_protected() {
                e.key_type
            } else {
                KeyType::NoKey
            },
            rx_after_tx,
            tx_queue_full: rx_after_tx && self.tx_queue_full_for(&e.gpd_id, now_ms),
            bidirectional_cap: self.bidirectional(),
            frame_counter: if h.security_level.is_protected() {
                h.frame_counter
            } else {
                frame.mac_seq as u32
            },
            command_id: clear[0],
            payload: Some(&clear[1..]),
            proxy_info: if rx_after_tx {
                ProxyInfo::Link {
                    gpp_short: self.own_nwk,
                    link,
                }
            } else {
                ProxyInfo::None
            },
        };
        let mut payload = heapless::Vec::<u8, MAX_GP_COMMAND_LEN>::new();
        payload
            .resize_default(MAX_GP_COMMAND_LEN)
            .map_err(|_| Error::BufferFull)?;
        let len = n.encode(&mut payload)?;
        payload.truncate(len);

        let mut dests = heapless::Vec::<Dest, MAX_DESTINATIONS>::new();
        for s in &e.unicast_sinks {
            let _ = dests.push(Dest {
                addr: DestAddr::Unicast {
                    nwk: s.nwk,
                    ieee: Some(s.ieee),
                },
                alias: None,
                radius: 0,
                #[cfg(feature = "proxy-full")]
                full_unicast: s.full,
            });
        }
        if e.derived_group {
            let _ = dests.push(Dest {
                addr: DestAddr::Group(derive_alias(&e.gpd_id)),
                alias: Some((
                    e.alias(),
                    alias_seq::derive(frame.mac_seq, alias_seq::DERIVED_GROUPCAST),
                )),
                radius: e.groupcast_radius,
                #[cfg(feature = "proxy-full")]
                full_unicast: false,
            });
        }
        for g in &e.groups {
            let _ = dests.push(Dest {
                addr: DestAddr::Group(g.group),
                alias: Some((
                    e.group_alias(g),
                    alias_seq::derive(frame.mac_seq, alias_seq::COMMISSIONED_GROUPCAST),
                )),
                radius: e.groupcast_radius,
                #[cfg(feature = "proxy-full")]
                full_unicast: false,
            });
        }
        if dests.is_empty() {
            return Ok(());
        }
        // FirstToForward only counts for full unicast (A.3.6.3.1); a
        // TempMaster always uses the shortest delay (A.3.9.1 step 12).
        let delay = if full_unicast || rx_after_tx {
            let shortest =
                (full_unicast && e.first_to_forward) || self.is_temp_master_for(&e.gpd_id);
            tunneling_delay_ms(rx_after_tx, shortest, false, link)
        } else {
            D_MIN_U_MS
        };
        let origin = Some((e.gpd_id, n.frame_counter));
        self.schedule(Pending {
            due_ms: now_ms.wrapping_add(delay),
            origin,
            rx_after_tx,
            link,
            frame: TxFrame::GpCommand {
                command_id: server_cmd::NOTIFICATION,
                payload,
            },
            dests,
            started: false,
        })
    }

    fn commissioning_notification(
        &mut self,
        frame: &Gpdf<'_>,
        gpd: &GpdId,
        sec_ok: bool,
        clear: &[u8],
        link: GppGpdLink,
        now_ms: u32,
    ) -> GpdfOutcome {
        let h = &frame.header;
        let Some(c) = self.commissioning else {
            return GpdfOutcome::Dropped(DropReason::NotCommissioning);
        };
        let protected = h.security_level.is_protected();
        let (command_id, payload, security_failed) = if sec_ok {
            if clear.is_empty() {
                return GpdfOutcome::Dropped(DropReason::Invalid);
            }
            (clear[0], &clear[1..], None)
        } else {
            let mic = frame.mic.map(u32::from_le_bytes).unwrap_or(0);
            (frame.payload[0], &frame.payload[1..], Some(mic))
        };
        let key_type = if !protected {
            KeyType::NoKey
        } else if let Some(i) = self.find(gpd) {
            self.table[i].key_type
        } else if h.individual_key {
            KeyType::IndividualKey
        } else {
            KeyType::GpdGroupKey
        };
        let n = CommissioningNotification {
            gpd_id: *gpd,
            rx_after_tx: h.rx_after_tx,
            security_level: h.security_level,
            key_type,
            security_failed,
            bidirectional_cap: self.bidirectional(),
            frame_counter: if protected {
                h.frame_counter
            } else {
                frame.mac_seq as u32
            },
            command_id,
            payload: Some(payload),
            proxy_info: ProxyInfo::Link {
                gpp_short: self.own_nwk,
                link,
            },
        };
        let mut buf = heapless::Vec::<u8, MAX_GP_COMMAND_LEN>::new();
        let _ = buf.resize_default(MAX_GP_COMMAND_LEN);
        let Ok(len) = n.encode(&mut buf) else {
            return GpdfOutcome::Dropped(DropReason::Invalid);
        };
        buf.truncate(len);

        let mut dests = heapless::Vec::<Dest, MAX_DESTINATIONS>::new();
        let (dest_addr, alias) = if c.unicast {
            (
                DestAddr::Unicast {
                    nwk: c.originator,
                    ieee: None,
                },
                None,
            )
        } else if h.rx_after_tx {
            (DestAddr::Broadcast(BROADCAST_RX_ON_WHEN_IDLE), None)
        } else {
            let alias = self
                .find(gpd)
                .map(|i| self.table[i].alias())
                .unwrap_or_else(|| derive_alias(gpd));
            (
                DestAddr::Broadcast(BROADCAST_RX_ON_WHEN_IDLE),
                Some((
                    alias,
                    alias_seq::derive(frame.mac_seq, alias_seq::COMMISSIONING_NOTIFICATION),
                )),
            )
        };
        let _ = dests.push(Dest {
            addr: dest_addr,
            alias,
            radius: 0,
            #[cfg(feature = "proxy-full")]
            full_unicast: false,
        });
        let delay = if h.rx_after_tx {
            tunneling_delay_ms(true, self.is_temp_master_for(gpd), false, link)
        } else {
            D_MIN_U_MS
        };
        match self.schedule(Pending {
            due_ms: now_ms.wrapping_add(delay),
            origin: Some((*gpd, n.frame_counter)),
            rx_after_tx: h.rx_after_tx,
            link,
            frame: TxFrame::GpCommand {
                command_id: server_cmd::COMMISSIONING_NOTIFICATION,
                payload: buf,
            },
            dests,
            started: false,
        }) {
            Ok(()) => GpdfOutcome::CommissioningNotification,
            Err(_) => GpdfOutcome::Dropped(DropReason::QueueFull),
        }
    }

    /// Process a Green Power cluster command sent to the GP client
    /// (server → client direction) from `src_nwk`.
    ///
    /// Commands that need a reply (Proxy Table Request) return it through
    /// `reply`.
    pub fn on_client_command(
        &mut self,
        src_nwk: u16,
        command_id: u8,
        payload: &[u8],
        now_ms: u32,
        reply: &mut Option<GpTx>,
    ) -> Result<CommandEffects> {
        let mut fx = CommandEffects::default();
        match command_id {
            client_cmd::PROXY_COMMISSIONING_MODE => {
                let m = ProxyCommissioningMode::decode(payload)?;
                self.on_proxy_commissioning_mode(src_nwk, &m, now_ms, &mut fx);
            }
            client_cmd::PAIRING => {
                let p = Pairing::decode(payload)?;
                self.on_pairing(&p, now_ms, &mut fx)?;
            }
            client_cmd::RESPONSE => {
                let r = Response::decode(payload)?;
                #[cfg(feature = "sink")]
                {
                    self.response_from_own_sink = src_nwk == self.own_nwk;
                }
                self.on_response(&r, now_ms)?;
            }
            client_cmd::NOTIFICATION_RESPONSE => {
                let r = NotificationResponse::decode(payload)?;
                #[cfg(feature = "proxy-full")]
                self.acknowledge_notification(src_nwk, &r.gpd_id, r.frame_counter, r.no_pairing);
                if let Some(i) = self.find(&r.gpd_id) {
                    let e = &mut self.table[i];
                    e.first_to_forward |= r.first_to_forward;
                    if r.no_pairing {
                        e.unicast_sinks.retain(|s| s.nwk != src_nwk);
                        e.drop_unused_alias();
                        self.dirty = true;
                    }
                }
            }
            client_cmd::PROXY_TABLE_REQUEST => {
                let req = ProxyTableRequest::decode(payload)?;
                *reply = Some(self.proxy_table_response(src_nwk, &req)?);
            }
            _ => return Err(Error::Unsupported),
        }
        Ok(fx)
    }

    #[cfg(feature = "proxy-full")]
    fn acknowledge_notification(
        &mut self,
        src_nwk: u16,
        gpd_id: &GpdId,
        frame_counter: u32,
        no_pairing: bool,
    ) {
        let current_sink = self.find(gpd_id).and_then(|i| {
            self.table[i]
                .unicast_sinks
                .iter()
                .find(|sink| sink.nwk == src_nwk && sink.full)
                .map(|sink| sink.ieee)
        });
        self.notification_retries.retain(|retry| {
            let same_delivery = retry.gpd_id.matches(gpd_id)
                && (retry.sink_nwk == src_nwk || Some(retry.sink_ieee) == current_sink)
                && (no_pairing || retry.frame_counter == frame_counter);
            !same_delivery
        });
    }

    fn on_proxy_commissioning_mode(
        &mut self,
        src_nwk: u16,
        m: &ProxyCommissioningMode,
        now_ms: u32,
        fx: &mut CommandEffects,
    ) {
        self.expire_commissioning(now_ms);
        if let Some(c) = self.commissioning
            && c.originator != src_nwk
        {
            // Only the sink that put us in commissioning mode controls it.
            return;
        }
        if !m.enter {
            if self.commissioning.take().is_some() {
                fx.commissioning = Some(CommissioningEvent::Left(CommissioningExit::Explicit));
            }
            return;
        }
        let window = match (m.window_s, m.exit_mode) {
            (Some(w), _) => Some(w),
            (None, 0) => Some(self.config.default_commissioning_window_s),
            (None, _) => None,
        };
        let replaced = self
            .commissioning
            .replace(CommissioningState {
                originator: src_nwk,
                deadline_ms: window.map(|w| now_ms.wrapping_add(w as u32 * 1000)),
                exit_on_first_pairing: m.exit_mode & exit_mode::ON_FIRST_PAIRING != 0,
                unicast: m.unicast,
            })
            .is_some();
        fx.commissioning = Some(if replaced {
            CommissioningEvent::Replaced { window_s: window }
        } else {
            CommissioningEvent::Entered {
                originator: src_nwk,
                window_s: window,
            }
        });
    }

    fn mode_supported(mode: CommunicationMode) -> bool {
        cfg!(feature = "proxy-full") || !matches!(mode, CommunicationMode::FullUnicast)
    }

    fn release_groups(&self, groups: &[u16], fx: &mut CommandEffects) {
        for &g in groups {
            if !self.table.iter().any(|e| e.uses_group(g)) {
                let _ = fx.groups.push(GroupChange::Leave(g));
            }
        }
    }

    fn on_pairing(&mut self, p: &Pairing, now_ms: u32, fx: &mut CommandEffects) -> Result<()> {
        self.expire_commissioning(now_ms);
        if let Some(c) = self.commissioning
            && c.exit_on_first_pairing
        {
            self.commissioning = None;
            fx.commissioning = Some(CommissioningEvent::Left(CommissioningExit::FirstPairing));
        }
        let idx = self.find(&p.gpd_id);
        if p.remove_gpd {
            if let Some(i) = idx {
                let e = self.table.swap_remove(i);
                self.dup.forget(&e.gpd_id);
                let mut gs = heapless::Vec::<u16, { MAX_SINK_GROUPS + 1 }>::new();
                if e.derived_group {
                    let _ = gs.push(derive_alias(&e.gpd_id));
                }
                for g in &e.groups {
                    let _ = gs.push(g.group);
                }
                self.release_groups(&gs, fx);
                self.dirty = true;
            }
            return Ok(());
        }
        // A.3.5.2.3: a Pairing with the reserved security level neither
        // creates nor changes an entry. (Stored, it would not decode.)
        if !Self::mode_supported(p.communication_mode)
            || p.security_level == SecurityLevel::Reserved
        {
            return Err(Error::Unsupported);
        }
        if !p.add_sink {
            let Some(i) = idx else { return Ok(()) };
            let e = &mut self.table[i];
            let mut released = None;
            match (p.communication_mode, p.sink) {
                (CommunicationMode::DerivedGroupcast, _) => {
                    e.derived_group = false;
                    released = Some(derive_alias(&e.gpd_id));
                }
                (CommunicationMode::CommissionedGroupcast, PairingSink::Group(g)) => {
                    e.groups.retain(|x| x.group != g);
                    released = Some(g);
                }
                (_, PairingSink::Unicast { ieee, .. }) => {
                    e.unicast_sinks.retain(|s| s.ieee != ieee);
                }
                _ => {}
            }
            e.drop_unused_alias();
            if !e.has_sinks() {
                let e = self.table.swap_remove(i);
                self.dup.forget(&e.gpd_id);
            }
            if let Some(g) = released {
                self.release_groups(&[g], fx);
            }
            self.dirty = true;
            return Ok(());
        }

        // Changed as a copy: a refused Pairing leaves the entry as it was.
        let mut e = match idx {
            Some(i) => self.table[i].clone(),
            None if self.table.is_full() => return Err(Error::BufferFull),
            None => ProxyEntry::new(p.gpd_id),
        };
        let mut join = None;
        e.active = true;
        e.valid = true;
        e.search_counter = 0;
        e.gpd_fixed = p.gpd_fixed;
        e.mac_seq_cap = p.mac_seq_cap;
        e.security_level = p.security_level;
        e.key_type = if p.security_level.is_protected() {
            p.key_type
        } else {
            KeyType::NoKey
        };
        if let Some(k) = p.key {
            e.key = Some(k).filter(|k| *k != NO_KEY);
        }
        if !p.security_level.is_protected() {
            e.key = None;
        }
        if let Some(fc) = p.frame_counter {
            e.frame_counter = fc;
        }
        // A.3.4.2.2.2.3: the alias of a commissioned group is stored with it.
        if p.assigned_alias.is_some()
            && p.communication_mode != CommunicationMode::CommissionedGroupcast
        {
            e.assigned_alias = p.assigned_alias;
        }
        if let Some(r) = p.groupcast_radius {
            e.groupcast_radius = r;
        }
        match (p.communication_mode, p.sink) {
            (CommunicationMode::DerivedGroupcast, PairingSink::Group(_)) => {
                if !e.derived_group {
                    e.derived_group = true;
                    join = Some(derive_alias(&e.gpd_id));
                }
            }
            (CommunicationMode::CommissionedGroupcast, PairingSink::Group(g)) => {
                if e.add_group(g, p.assigned_alias)? {
                    join = Some(g);
                }
                fx.alias_collision = e.alias_collides(g);
            }
            (mode, PairingSink::Unicast { ieee, nwk }) => {
                let full = mode == CommunicationMode::FullUnicast;
                if let Some(s) = e.unicast_sinks.iter_mut().find(|s| s.ieee == ieee) {
                    s.nwk = nwk;
                    s.full = full;
                } else {
                    e.unicast_sinks
                        .push(UnicastSink { ieee, nwk, full })
                        .map_err(|_| Error::BufferFull)?;
                }
            }
            _ => return Err(Error::Unsupported),
        }
        // An unchanged entry is not written again; a counter-only change
        // follows the frame-counter persistence stride (as for GPDFs).
        let stride = self.config.counter_persist_stride.max(1);
        let old = idx.map(|i| &self.table[i]);
        let new_entry = old.is_none();
        let old_counter = old.map(|o| o.frame_counter);
        let stride_passed = e.frame_counter.wrapping_sub(e.persisted.counter) >= stride;
        if old.is_none_or(|o| !e.same_except_counter(o)) || stride_passed {
            // A pairing that says nothing new about the counter leaves its
            // last write as it was: the live one may be skipped ahead.
            if stride_passed || old_counter != Some(e.frame_counter) {
                e.persisted.write(e.frame_counter);
            }
            // A new entry has accepted nothing yet: its counter is exact.
            // An existing one keeps its mode.
            if new_entry && self.config.exact_counter_burst != 0 {
                e.persisted.exact = true;
            }
            self.dirty = true;
        } else if e.persisted.exact && old_counter != Some(e.frame_counter) {
            // An exact counter is written with every change: this one is no
            // event, so it leaves the exact mode.
            e.persisted.write(e.frame_counter);
            e.persisted.exact = false;
            self.dirty = true;
        }
        match idx {
            Some(i) => self.table[i] = e,
            None => self.table.push(e).map_err(|_| Error::BufferFull)?,
        }
        if let Some(g) = join {
            let _ = fx.groups.push(GroupChange::Join(g));
        }
        Ok(())
    }

    /// GP Response (A.3.5.2.1 / A.3.9.1 steps 8 and 14).
    ///
    /// A Response appointing this proxy TempMaster queues the GPDF for the
    /// GPD's next `rxAfterTx` window and sets FirstToForward. It fails with
    /// [`Error::Unsupported`] when this proxy cannot act as TempMaster
    /// (unidirectional build or platform), or when the TempMaster would have
    /// to switch to another channel: only a `proxy-full` build switches, and
    /// only for a Maintenance Channel Configuration (see
    /// [`transmit_channel`](Self::transmit_channel)). A full gpTxQueue returns
    /// [`Error::BufferFull`]. A Response appointing another proxy drops our
    /// queued GPDF for that GPD and clears FirstToForward.
    ///
    /// `sink` builds: a Response from this node's own sink
    /// (`response_from_own_sink`) queues a *local* GPDF.
    /// Its queued GPDF is the combo's own commissioning reply to a GPD it
    /// heard directly; a concurrent commissioning by another sink (zigpy
    /// answers every Commissioning Notification and appoints the TempMaster
    /// it prefers) must not cancel or replace it; the own sink appointing
    /// another proxy does. Seen on hardware
    /// 2026-11-17: zigpy appointed a proxy that could not transmit, which
    /// cancelled the combo's queued reply for every attempt of the GPD.
    fn on_response(&mut self, r: &Response<'_>, _now_ms: u32) -> Result<()> {
        if r.temp_master_short == self.own_nwk {
            #[cfg(feature = "proxy-bidirectional")]
            return self.queue_response(r, _now_ms);
            #[cfg(not(feature = "proxy-bidirectional"))]
            return Err(Error::Unsupported);
        }
        #[cfg(feature = "proxy-bidirectional")]
        {
            #[cfg(feature = "sink")]
            if !self.response_from_own_sink
                && self
                    .bidi
                    .tx_queue
                    .iter()
                    .any(|e| e.local && e.gpd_id.matches(&r.gpd_id))
            {
                return Ok(());
            }
            self.bidi.tx_queue.retain(|e| !e.gpd_id.matches(&r.gpd_id));
            if self.is_temp_master_for(&r.gpd_id) {
                self.bidi.temp_master_for = None;
            }
            // Another proxy delivers the Channel Configuration.
            #[cfg(feature = "proxy-full")]
            if r.gpd_id == GpdId::SrcId(0) {
                self.end_transmit_channel();
            }
        }
        if let Some(i) = self.find(&r.gpd_id) {
            self.table[i].first_to_forward = false;
        }
        Ok(())
    }

    /// Drop the replies of this node's own sink whose commissioning is no
    /// longer in progress (`pending`: [`Sink::is_pending`]): the GPD was
    /// removed, or the commissioning window closed. Returns whether one was
    /// queued; the radio may still have it armed.
    ///
    /// [`Sink::is_pending`]: crate::sink::Sink::is_pending
    #[cfg(all(feature = "proxy-bidirectional", feature = "sink"))]
    pub fn retain_own_replies(&mut self, pending: impl Fn(&GpdId) -> bool) -> bool {
        let q = &mut self.bidi.tx_queue;
        let before = q.len();
        // A Channel Configuration (SrcID 0) belongs to no GPD yet.
        q.retain(|e| !e.local || e.gpd_id == GpdId::SrcId(0) || pending(&e.gpd_id));
        q.len() != before
    }

    #[cfg(feature = "proxy-bidirectional")]
    fn queue_response(&mut self, r: &Response<'_>, now_ms: u32) -> Result<()> {
        #[cfg(feature = "sink")]
        let local = self.response_from_own_sink;
        if !self.bidi.capable || r.transmit_on_endpoint_match {
            return Err(Error::Unsupported);
        }
        if self.bidi.operational_channel == 0 {
            return Err(Error::Unsupported);
        }
        let off_channel = r.tx_channel() != self.bidi.operational_channel;
        #[cfg(feature = "proxy-full")]
        {
            self.expire_transmit_channel(now_ms);
            let other_channel = self
                .bidi
                .transmit_channel
                .is_some_and(|t| t.channel != r.tx_channel());
            // A.3.9.1 step 8: only a Maintenance Channel Configuration is
            // delivered off the operational channel, one channel at a time.
            if off_channel
                && (r.gpd_id != GpdId::SrcId(0)
                    || r.command_id != cmd::CHANNEL_CONFIGURATION
                    || other_channel)
            {
                return Err(Error::Unsupported);
            }
        }
        // Without proxy-full there is no channel switch.
        #[cfg(not(feature = "proxy-full"))]
        if off_channel {
            return Err(Error::Unsupported);
        }
        let payload = heapless::Vec::from_slice(r.payload).map_err(|_| Error::BufferFull)?;
        let entry = TxQueueEntry {
            gpd_id: r.gpd_id,
            command_id: r.command_id,
            payload,
            expires_ms: now_ms.wrapping_add(self.config.tx_queue_lifetime_ms),
            #[cfg(feature = "sink")]
            local,
        };
        let q = &mut self.bidi.tx_queue;
        q.retain(|e| !due(now_ms, e.expires_ms));
        if let Some(e) = q.iter_mut().find(|e| e.gpd_id.matches(&r.gpd_id)) {
            // Another sink's Response never replaces our own sink's reply.
            #[cfg(feature = "sink")]
            if e.local && !local {
                return Ok(());
            }
            *e = entry; // ENTRY_REPLACED
        } else {
            q.push(entry).map_err(|_| Error::BufferFull)?; // QUEUE_FULL
        }
        self.bidi.temp_master_for = Some(r.gpd_id);
        if let Some(i) = self.find(&r.gpd_id) {
            self.table[i].first_to_forward = true;
        }
        #[cfg(feature = "proxy-full")]
        if off_channel {
            self.bidi.transmit_channel = Some(TransmitChannel {
                channel: r.tx_channel(),
                until_ms: now_ms.wrapping_add(CHANNEL_DELIVERY_TIMEOUT_MS),
            });
        }
        Ok(())
    }

    /// TempMaster transmission (A.1.5.2.2, A.3.9.1 steps 8 and 14).
    ///
    /// Call for every received GPDF *before* [`on_gpdf`](Self::on_gpdf).
    /// When the GPDF opens a receive window (`rxAfterTx`, or a Channel
    /// Request) and the gpTxQueue holds a GPDF for its GPD, the queued GPDF
    /// is built into `out` (MAC frame without FCS) and removed from the
    /// queue; the caller starts it [`ProxyConfig::tx_offset_us`] after the
    /// end of the received GPDF, without CSMA/CA and without a MAC ACK
    /// request.
    ///
    /// The reply uses the security parameters of the triggering GPDF: a
    /// protected trigger must pass the Proxy Table entry's MIC and
    /// freshness checks and the reply is protected with the same key and
    /// frame counter (direction GPP → GPD). A queued GPDF for SrcID 0 is
    /// sent as an unprotected Maintenance frame.
    #[cfg(feature = "proxy-bidirectional")]
    pub fn take_downlink<P: ForwardAesProvider>(
        &mut self,
        aes: &mut P,
        frame: &Gpdf<'_>,
        now_ms: u32,
        mac_seq: u8,
        out: &mut [u8],
    ) -> Option<usize> {
        if !self.bidi.capable || self.bidi.tx_queue.is_empty() {
            return None;
        }
        let h = &frame.header;
        if h.to_gpd {
            return None;
        }
        let channel_request = frame.clear_command_id() == Some(cmd::CHANNEL_REQUEST);
        if !h.rx_after_tx && !channel_request {
            return None;
        }
        #[cfg(feature = "proxy-full")]
        let on_transmit_channel = {
            self.expire_transmit_channel(now_ms);
            self.on_transmit_channel(now_ms)
        };
        #[cfg(feature = "proxy-full")]
        if on_transmit_channel && !channel_request {
            return None;
        }
        self.bidi.tx_queue.retain(|e| !due(now_ms, e.expires_ms));
        let gpd = h.gpd_id.unwrap_or(GpdId::SrcId(0));
        let q = &self.bidi.tx_queue;
        let idx = q.iter().position(|e| e.gpd_id.matches(&gpd)).or_else(|| {
            channel_request
                .then(|| q.iter().position(|e| e.gpd_id == GpdId::SrcId(0)))
                .flatten()
        })?;
        let maintenance = q[idx].gpd_id == GpdId::SrcId(0);
        let GpdId::SrcId(src_id) = gpd else {
            // ApplicationID 0b010 GPDs are not served by the TempMaster.
            return None;
        };
        let key = if h.security_level.is_protected() && !maintenance {
            let i = self.find(&gpd)?;
            let e = &self.table[i];
            if !e.active
                || !e.valid
                || e.security_level != h.security_level
                || e.key_type.is_individual() != h.individual_key
                || h.frame_counter <= e.frame_counter
            {
                return None;
            }
            let key = e.key?;
            security::open(aes, &key, frame, Direction::FromGpd).ok()?;
            Some(key)
        } else {
            None
        };
        let params = if maintenance {
            // A.1.4.1.2: the Extended NWK FC may be omitted towards the GPD;
            // with it, a SrcID would have to follow.
            GpdfParams {
                frame_type: FrameType::Maintenance,
                auto_commissioning: false,
                src_id: None,
                security_level: SecurityLevel::None,
                individual_key: false,
                rx_after_tx: false,
                to_gpd: false,
                frame_counter: 0,
            }
        } else {
            GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(src_id),
                security_level: if key.is_some() {
                    h.security_level
                } else {
                    SecurityLevel::None
                },
                individual_key: key.is_some() && h.individual_key,
                rx_after_tx: false,
                to_gpd: true,
                frame_counter: if key.is_some() { h.frame_counter } else { 0 },
            }
        };
        let e = &self.bidi.tx_queue[idx];
        let n = security::build_gpdf(
            aes,
            key.as_ref(),
            &params,
            mac_seq,
            e.command_id,
            &e.payload,
            out,
        )
        .ok()?;
        self.bidi.tx_queue.swap_remove(idx);
        // A.3.9.1 step 8: back to the operational channel. The Channel
        // Request is not tunnelled, or the sink would answer it with yet
        // another off-channel GP Response.
        #[cfg(feature = "proxy-full")]
        if maintenance && on_transmit_channel {
            self.end_transmit_channel();
            let counter = u32::from(frame.mac_seq);
            let _ = self.dup.check_and_record(&gpd, counter, now_ms);
        }
        Some(n)
    }

    /// The gpTxQueue GPDF a radio can send by itself (`zigbee_mac`
    /// `arm_gp_reply`): built into `out` (MAC frame without FCS) as
    /// [`take_downlink`](Self::take_downlink) builds it for an
    /// *unprotected* `rxAfterTx` GPDF from its GPD, and returned with the
    /// GPD's SrcID. The entry stays queued until
    /// [`radio_downlink_sent`](Self::radio_downlink_sent).
    ///
    /// The radio sends the frame only in reply to an unprotected GPDF
    /// (Commissioning, or a GPD without security): such a trigger has no
    /// MIC or counter to verify and gets an unprotected reply, so no check
    /// of [`take_downlink`](Self::take_downlink) is skipped. Protected
    /// triggers are still answered from the task. Maintenance frames
    /// (Channel Configuration) and ApplicationID 0b010 GPDs are not armed.
    ///
    /// Owners call this whenever the queue may have changed and re-arm the
    /// radio when the frame differs; `None` means nothing to arm (also
    /// while a Channel Configuration is delivered off-channel).
    #[cfg(feature = "proxy-bidirectional")]
    pub fn radio_downlink<P: ForwardAesProvider>(
        &mut self,
        aes: &mut P,
        now_ms: u32,
        mac_seq: u8,
        out: &mut [u8],
    ) -> Option<(u32, usize)> {
        if !self.bidi.capable {
            return None;
        }
        #[cfg(feature = "proxy-full")]
        {
            self.expire_transmit_channel(now_ms);
            if self.on_transmit_channel(now_ms) {
                return None;
            }
        }
        self.bidi.tx_queue.retain(|e| !due(now_ms, e.expires_ms));
        let e = self
            .bidi
            .tx_queue
            .iter()
            .find(|e| matches!(e.gpd_id, GpdId::SrcId(src_id) if src_id != 0))?;
        let GpdId::SrcId(src_id) = e.gpd_id else {
            return None;
        };
        let params = GpdfParams {
            frame_type: FrameType::Data,
            auto_commissioning: false,
            src_id: Some(src_id),
            security_level: SecurityLevel::None,
            individual_key: false,
            rx_after_tx: false,
            to_gpd: true,
            frame_counter: 0,
        };
        let n = security::build_gpdf(aes, None, &params, mac_seq, e.command_id, &e.payload, out)
            .ok()?;
        Some((src_id, n))
    }

    /// The radio sent the [`radio_downlink`](Self::radio_downlink) GPDF for
    /// SrcID `src_id`: it leaves the gpTxQueue as after
    /// [`take_downlink`](Self::take_downlink). Returns whether it was
    /// still queued.
    #[cfg(feature = "proxy-bidirectional")]
    pub fn radio_downlink_sent(&mut self, src_id: u32) -> bool {
        let gpd = GpdId::SrcId(src_id);
        let q = &mut self.bidi.tx_queue;
        match q.iter().position(|e| e.gpd_id == gpd) {
            Some(i) => {
                q.swap_remove(i);
                true
            }
            None => false,
        }
    }

    fn proxy_table_response(&self, dst: u16, req: &ProxyTableRequest) -> Result<GpTx> {
        let mut payload = heapless::Vec::<u8, MAX_GP_COMMAND_LEN>::new();
        let _ = payload.resize_default(MAX_GP_COMMAND_LEN);
        let total = self.table.len() as u8;
        let mut w = Writer::new(&mut payload);
        let (status, start, slice): (u8, u8, &[ProxyEntry]) = match *req {
            ProxyTableRequest::ByGpdId(id) => match self.find(&id) {
                Some(i) => (cluster::status::SUCCESS, 0xFF, &self.table[i..=i]),
                None => (cluster::status::NOT_FOUND, 0xFF, &[]),
            },
            ProxyTableRequest::ByIndex(i) if (i as usize) < self.table.len() => {
                (cluster::status::SUCCESS, i, &self.table[i as usize..])
            }
            ProxyTableRequest::ByIndex(i) => (cluster::status::NOT_FOUND, i, &[]),
        };
        w.u8(status)?;
        w.u8(total)?;
        w.u8(start)?;
        let mut encoded = [0u8; MAX_GP_COMMAND_LEN];
        let mut used = 0usize;
        let mut count = 0u8;
        // Status, total, start index and entry count precede the entries.
        let budget = MAX_TX_PAYLOAD - 4;
        for e in slice {
            let mut tmp = [0u8; MAX_ENTRY_ENCODED_LEN];
            let n = e.encode(&mut tmp)?;
            if used + n > budget {
                break;
            }
            encoded[used..used + n].copy_from_slice(&tmp[..n]);
            used += n;
            count += 1;
        }
        w.u8(count)?;
        w.bytes(&encoded[..used])?;
        let len = w.len();
        payload.truncate(len);
        Ok(GpTx {
            dest: DestAddr::Unicast {
                nwk: dst,
                ieee: None,
            },
            alias: None,
            radius: 0,
            frame: TxFrame::GpCommand {
                command_id: server_cmd::PROXY_TABLE_RESPONSE,
                payload,
            },
        })
    }

    /// Process an overheard client → server command (GP Notification or
    /// GP Commissioning Notification) another proxy sent to `dest`: our own
    /// pending forward of the same GPDF to that destination is not needed
    /// any more, where A.3.5.2.1 lets a proxy drop it. Returns the forward if
    /// that cancelled all of it before its first transmission.
    ///
    /// Dropped are forwards that wait for gppTunnelingDelay: those of a
    /// bidirectional proxy for a GPDF with `RxAfterTx`, when the other proxy
    /// is the better TempMaster, and those with full unicast sinks. Any other
    /// is sent whatever is heard (A.3.5.2.3).
    pub fn on_server_command(
        &mut self,
        src_nwk: u16,
        dest: DestAddr,
        command_id: u8,
        payload: &[u8],
    ) -> Option<CancelledForward> {
        if src_nwk == self.own_nwk {
            return None;
        }
        let (gpd, counter, rx_after_tx, other_usable, other) = match command_id {
            server_cmd::NOTIFICATION => match Notification::decode(payload) {
                Ok(n) => (
                    n.gpd_id,
                    n.frame_counter,
                    n.rx_after_tx,
                    n.bidirectional_cap & !n.tx_queue_full,
                    n.proxy_info,
                ),
                Err(_) => return None,
            },
            server_cmd::COMMISSIONING_NOTIFICATION => {
                match CommissioningNotification::decode(payload) {
                    Ok(n) => (
                        n.gpd_id,
                        n.frame_counter,
                        n.rx_after_tx,
                        n.bidirectional_cap,
                        n.proxy_info,
                    ),
                    Err(_) => return None,
                }
            }
            _ => return None,
        };
        let own = self.own_nwk;
        let bidirectional = self.bidirectional();
        self.cancel_where(&gpd, counter, dest, |p| {
            if !p.rx_after_tx {
                #[cfg(feature = "proxy-full")]
                return p.dests.iter().any(|d| d.full_unicast);
                #[cfg(not(feature = "proxy-full"))]
                return false;
            }
            // A forwarder unable to queue the reply must not pre-empt us.
            if !bidirectional || !rx_after_tx || !other_usable {
                return false;
            }
            let (other_short, other_link) = match other {
                ProxyInfo::Link { gpp_short, link } => (gpp_short, link),
                ProxyInfo::Distance {
                    gpp_short,
                    distance,
                } => (gpp_short, GppGpdLink(distance)),
                ProxyInfo::None => return false,
            };
            let ours = (p.link.link_quality(), p.link.0 & 0x3F);
            let theirs = (other_link.link_quality(), other_link.0 & 0x3F);
            theirs > ours || (theirs == ours && other_short <= own)
        })
    }

    /// Process a received `Device_annce` / Update Device: refresh unicast
    /// sink addresses and defend aliases (A.3.5.2.1). `random` selects the
    /// Dmin..Dmax defence delay.
    pub fn on_device_annce(&mut self, nwk: u16, ieee: IeeeAddress, now_ms: u32, random: u32) {
        if ieee == [0xFF; 8] {
            return;
        }
        let mut changed = false;
        let mut conflict = false;
        for e in self.table.iter_mut() {
            for s in e.unicast_sinks.iter_mut() {
                if s.ieee == ieee && s.nwk != nwk {
                    s.nwk = nwk;
                    changed = true;
                }
            }
            if e.alias() == nwk
                || (e.derived_group && derive_alias(&e.gpd_id) == nwk)
                || e.groups.iter().any(|g| e.group_alias(g) == nwk)
            {
                conflict = true;
            }
        }
        if changed {
            self.dirty = true;
        }
        let already = self
            .pending
            .iter()
            .any(|p| p.frame == TxFrame::DeviceAnnce { alias: nwk });
        if conflict && !already {
            let mut dests = heapless::Vec::new();
            let _ = dests.push(Dest {
                addr: DestAddr::Broadcast(BROADCAST_RX_ON_WHEN_IDLE),
                alias: Some((nwk, 0)),
                radius: 0,
                #[cfg(feature = "proxy-full")]
                full_unicast: false,
            });
            let delay = D_MIN_U_MS + random % (D_MAX_MS - D_MIN_U_MS + 1);
            let _ = self.schedule(Pending {
                due_ms: now_ms.wrapping_add(delay),
                origin: None,
                rx_after_tx: false,
                link: GppGpdLink(0),
                frame: TxFrame::DeviceAnnce { alias: nwk },
                dests,
                started: false,
            });
        }
    }

    /// An identical alias `Device_annce` was overheard: drop our pending one.
    pub fn on_alias_device_annce(&mut self, alias: u16) {
        self.pending
            .retain(|p| p.frame != TxFrame::DeviceAnnce { alias });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::parse;
    use zigbee_crypto::SoftwareAesProvider;

    const KEY_C0: AesKey = [
        0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xCE,
        0xCF,
    ];
    const SRC: u32 = 0x8765_4321;
    // A.1.5.5.4 L3 shared-key frame, FC 2, OFF.
    const L3_SHARED: [u8; 15] = [
        0x8C, 0x18, 0x21, 0x43, 0x65, 0x87, 0x02, 0x00, 0x00, 0x00, 0x83, 0xCA, 0x43, 0x24, 0xDD,
    ];

    type P = Proxy<4, 4>;

    fn zha_pcm(enter: bool) -> heapless::Vec<u8, 8> {
        let mut b = [0u8; 8];
        let n = ProxyCommissioningMode {
            enter,
            exit_mode: exit_mode::ON_EXPLICIT_EXIT,
            window_s: enter.then_some(180),
            channel: None,
            unicast: false,
        }
        .encode(&mut b)
        .unwrap();
        heapless::Vec::from_slice(&b[..n]).unwrap()
    }

    fn zha_pairing(fc: u32) -> heapless::Vec<u8, 64> {
        let p = Pairing {
            gpd_id: GpdId::SrcId(SRC),
            add_sink: true,
            remove_gpd: false,
            communication_mode: CommunicationMode::CommissionedGroupcast,
            gpd_fixed: false,
            mac_seq_cap: true,
            security_level: SecurityLevel::Encrypted,
            key_type: KeyType::GpdGroupKey,
            sink: PairingSink::Group(0x0B84),
            device_id: Some(0x02),
            frame_counter: Some(fc),
            key: Some(KEY_C0),
            assigned_alias: None,
            groupcast_radius: None,
        };
        let mut b = [0u8; 64];
        let n = p.encode(&mut b).unwrap();
        heapless::Vec::from_slice(&b[..n]).unwrap()
    }

    fn paired_proxy(fc: u32) -> P {
        paired_proxy_with(ProxyConfig::default(), fc)
    }

    /// Batched counter persistence only (the original behaviour).
    const BATCHED: ProxyConfig = ProxyConfig {
        exact_counter_burst: 0,
        ..ProxyConfig::DEFAULT
    };

    fn batched_proxy(fc: u32) -> P {
        paired_proxy_with(BATCHED, fc)
    }

    fn paired_proxy_with(config: ProxyConfig, fc: u32) -> P {
        let mut p = P::new(config);
        p.set_own_nwk(0x1234);
        let mut reply = None;
        let fx = p
            .on_client_command(0x0000, client_cmd::PAIRING, &zha_pairing(fc), 0, &mut reply)
            .unwrap();
        assert_eq!(&fx.groups[..], &[GroupChange::Join(0x0B84)]);
        assert!(p.take_dirty());
        p
    }

    #[test]
    fn serves_mandatory_client_attributes() {
        let p = paired_proxy(1);
        let mut out = [0u8; 128];
        assert_eq!(
            p.read_attribute(attr::GPP_MAX_PROXY_TABLE_ENTRIES, &mut out),
            Ok(Some((0x20, 1)))
        );
        assert_eq!(out[0], 4);
        assert_eq!(
            p.read_attribute(attr::GPP_FUNCTIONALITY, &mut out),
            Ok(Some((0x1A, 3)))
        );
        assert_eq!(
            u32::from_le_bytes([out[0], out[1], out[2], 0]),
            functionality::BASIC_PROXY
                | if cfg!(feature = "proxy-full") {
                    functionality::FULL_UNICAST | functionality::IEEE_ADDRESS
                } else {
                    0
                }
        );
        #[cfg(feature = "proxy-full")]
        {
            assert_eq!(
                p.read_attribute(attr::GPP_NOTIFICATION_RETRY_NUMBER, &mut out),
                Ok(Some((0x20, 1)))
            );
            assert_eq!(out[0], DEFAULT_NOTIFICATION_RETRY_NUMBER);
            assert_eq!(
                p.read_attribute(attr::GPP_NOTIFICATION_RETRY_TIMER, &mut out),
                Ok(Some((0x20, 1)))
            );
            assert_eq!(out[0], DEFAULT_NOTIFICATION_RETRY_TIMER_MS);
        }
        assert_eq!(
            p.read_attribute(attr::GPP_ACTIVE_FUNCTIONALITY, &mut out),
            Ok(Some((0x1A, 3)))
        );
        assert_eq!(&out[..3], &[0xFF, 0xFF, 0xFF]);
        let Ok(Some((0x43, n))) = p.read_attribute(attr::PROXY_TABLE, &mut out) else {
            panic!()
        };
        let body = u16::from_le_bytes([out[0], out[1]]) as usize;
        assert_eq!(n, body + 2);
        let (entry, used) = ProxyEntry::decode(&out[2..n]).unwrap();
        assert_eq!(used, body);
        assert_eq!(entry.gpd_id, GpdId::SrcId(SRC));
        assert_eq!(p.read_attribute(attr::GP_LINK_KEY, &mut out), Ok(None));
        let mut tiny = [0u8; 4];
        assert_eq!(
            p.read_attribute(attr::PROXY_TABLE, &mut tiny),
            Err(Error::BufferFull)
        );
    }

    #[test]
    fn proxy_table_response_fits_one_unfragmented_frame() {
        let mut p = P::new(ProxyConfig::default());
        for i in 0..4u32 {
            let mut e = ProxyEntry::new(GpdId::SrcId(0x1000 + i));
            e.security_level = SecurityLevel::Encrypted;
            e.key_type = KeyType::IndividualKey;
            e.key = Some(KEY_C0);
            e.groups
                .push(SinkGroup {
                    group: 0x0B84,
                    alias: None,
                })
                .unwrap();
            p.restore(e).unwrap();
        }
        let mut reply = None;
        p.on_client_command(
            0x0000,
            client_cmd::PROXY_TABLE_REQUEST,
            &[0x08, 0x00],
            0,
            &mut reply,
        )
        .unwrap();
        let TxFrame::GpCommand { payload, .. } = reply.unwrap().frame else {
            panic!()
        };
        assert!(payload.len() <= MAX_TX_PAYLOAD);
        // Status, total entries, start index, then at least one entry.
        assert_eq!(&payload[..3], &[0x00, 4, 0]);
        assert!(payload[3] >= 1 && payload[3] < 4);
    }

    #[test]
    fn forwards_secured_gpdf_as_commissioned_groupcast_notification() {
        let mut p = paired_proxy(1);
        let mut aes = SoftwareAesProvider;
        let f = parse(&L3_SHARED, 0x20, None).unwrap();
        let out = p.on_gpdf(&mut aes, &f, GppGpdLink(0xC0 | 40), 1000);
        assert_eq!(out, GpdfOutcome::Notification);
        assert!(p.poll(1000 + D_MIN_U_MS - 1).is_none());
        let tx = p.poll(1000 + D_MIN_U_MS).unwrap();
        assert_eq!(tx.dest, DestAddr::Group(0x0B84));
        assert_eq!(tx.alias, Some((0x4321, 0x20u8.wrapping_sub(9))));
        let TxFrame::GpCommand {
            command_id,
            payload,
        } = tx.frame
        else {
            panic!()
        };
        assert_eq!(command_id, server_cmd::NOTIFICATION);
        let n = Notification::decode(&payload).unwrap();
        assert_eq!(n.command_id, cmd::OFF);
        assert_eq!(n.frame_counter, 2);
        assert_eq!(n.security_level, SecurityLevel::Encrypted);
        assert_eq!(n.key_type, KeyType::GpdGroupKey);
        assert!(n.also_commissioned_group);
        assert!(p.poll(5000).is_none());

        // Replay is rejected (stale), even after the duplicate timeout.
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 10_000),
            GpdfOutcome::Dropped(DropReason::Stale)
        );
    }

    /// An unprotected GPD that was out of reach for half its number range, or
    /// that counts at random, is not shut out: only repeats are (A.3.6.1.3).
    #[test]
    fn unprotected_gpd_is_heard_again_after_any_gap() {
        let mut pr = Pairing::decode(&zha_pairing(7)).unwrap();
        pr.security_level = SecurityLevel::None;
        pr.key_type = KeyType::NoKey;
        pr.key = None;
        let mut b = [0u8; 64];
        let n = pr.encode(&mut b).unwrap();
        let mut p = P::new(ProxyConfig::default());
        p.set_own_nwk(0x1234);
        pair(&mut p, &b[..n]);
        p.take_dirty();
        let mut msdu = [0x0C, 0, 0, 0, 0, cmd::TOGGLE];
        msdu[1..5].copy_from_slice(&SRC.to_le_bytes());
        let mut now = 0;
        for seq in [8, 8 + 200, 100, 7] {
            now += 10_000;
            let f = parse(&msdu, seq, None).unwrap();
            for repeat in [false, true] {
                let expected = if repeat {
                    GpdfOutcome::Dropped(DropReason::Duplicate)
                } else {
                    GpdfOutcome::Notification
                };
                let outcome = p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), now);
                assert_eq!(outcome, expected, "{seq}");
            }
            drain(&mut p, now + 100);
        }
        assert!(!p.take_dirty(), "nothing to keep");
    }

    /// Outside commissioning mode the sinks of a paired GPD hear that it
    /// starts anew or leaves, as a GP Notification without a reply; the other
    /// commissioning commands, and those of strangers, wait (A.3.5.2.3).
    #[test]
    fn paired_gpd_may_commission_and_leave_in_operational_mode() {
        let send = |p: &mut P, fc: u32, command: u8| {
            let raw = secure_command(fc, true, command, &[0x02, 0x00]);
            let f = parse(&raw, fc as u8, None).unwrap();
            p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), fc * 1_000)
        };
        let mut p = paired_proxy(1);
        for (fc, command) in [(2, cmd::COMMISSIONING), (3, cmd::DECOMMISSIONING)] {
            assert_eq!(send(&mut p, fc, command), GpdfOutcome::Notification);
            let tx = p.poll(fc * 1_000 + D_MIN_U_MS).unwrap();
            let TxFrame::GpCommand {
                command_id,
                payload,
            } = tx.frame
            else {
                panic!()
            };
            assert_eq!(command_id, server_cmd::NOTIFICATION);
            let n = Notification::decode(&payload).unwrap();
            assert_eq!((n.command_id, n.rx_after_tx), (command, false));
            assert_eq!(n.payload, Some(&[0x02, 0x00][..]));
        }
        let waits = GpdfOutcome::Dropped(DropReason::NotCommissioning);
        for command in [cmd::SUCCESS, cmd::CHANNEL_REQUEST, 0xE4, 0xEF] {
            assert_eq!(send(&mut p, 4, command), waits);
        }
        p.table[0].key = Some([0; 16]);
        assert_eq!(
            send(&mut p, 5, cmd::DECOMMISSIONING),
            GpdfOutcome::Dropped(DropReason::AuthFailed)
        );
        let mut stranger = P::new(ProxyConfig::default());
        assert_eq!(
            send(&mut stranger, 5, cmd::DECOMMISSIONING),
            GpdfOutcome::Dropped(DropReason::NoEntry)
        );

        // In commissioning mode the sink gets the whole commissioning range
        // and the manufacturer's commands (A.3.9.1 step 12).
        let mut p = paired_proxy(1);
        let mut reply = None;
        p.on_client_command(
            0,
            client_cmd::PROXY_COMMISSIONING_MODE,
            &zha_pcm(true),
            0,
            &mut reply,
        )
        .unwrap();
        for (fc, command, outcome) in [
            (2, 0xE4, GpdfOutcome::CommissioningNotification),
            (3, 0xEF, GpdfOutcome::CommissioningNotification),
            (4, 0xB0, GpdfOutcome::CommissioningNotification),
            (5, 0xBF, GpdfOutcome::CommissioningNotification),
            (6, 0xC0, GpdfOutcome::Notification),
        ] {
            assert_eq!(send(&mut p, fc, command), outcome, "{command:#x}");
            drain(&mut p, fc * 1_000 + 500);
        }
    }

    #[test]
    fn rejects_frame_counter_not_above_paired_value() {
        let mut p = paired_proxy(2);
        let mut aes = SoftwareAesProvider;
        let f = parse(&L3_SHARED, 0x20, None).unwrap();
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Dropped(DropReason::Stale)
        );
    }

    #[test]
    fn wrong_key_and_unpaired_are_dropped() {
        let mut aes = SoftwareAesProvider;
        let f = parse(&L3_SHARED, 0x20, None).unwrap();
        let mut p = P::new(ProxyConfig::default());
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Dropped(DropReason::NoEntry)
        );
        let mut p = paired_proxy(0);
        p.table[0].key = Some([0; 16]);
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Dropped(DropReason::AuthFailed)
        );
        let mut p = paired_proxy(0);
        p.table[0].key_type = KeyType::IndividualKey;
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Dropped(DropReason::SecurityMismatch)
        );
    }

    #[test]
    fn commissioning_gpdf_needs_commissioning_mode() {
        let mut aes = SoftwareAesProvider;
        // Unprotected Commissioning GPDF: FC 0x0C, SrcID, 0xE0, dev 0x02, opts 0x00.
        let msdu = [0x0C, 0x78, 0x56, 0x34, 0x12, 0xE0, 0x02, 0x00];
        let f = parse(&msdu, 7, None).unwrap();
        let mut p = P::new(ProxyConfig::default());
        p.set_own_nwk(0x1234);
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Dropped(DropReason::NotCommissioning)
        );
        let mut reply = None;
        let fx = p
            .on_client_command(
                0,
                client_cmd::PROXY_COMMISSIONING_MODE,
                &zha_pcm(true),
                0,
                &mut reply,
            )
            .unwrap();
        assert_eq!(
            fx.commissioning,
            Some(CommissioningEvent::Entered {
                originator: 0,
                window_s: Some(180)
            })
        );
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0xC0 | 30), 10),
            GpdfOutcome::CommissioningNotification
        );
        let tx = p.poll(10 + D_MIN_U_MS).unwrap();
        assert_eq!(tx.dest, DestAddr::Broadcast(0xFFFD));
        assert_eq!(tx.alias, Some((0x5678, 7u8.wrapping_sub(12))));
        let TxFrame::GpCommand { payload, .. } = tx.frame else {
            panic!()
        };
        let n = CommissioningNotification::decode(&payload).unwrap();
        assert_eq!(n.gpd_id, GpdId::SrcId(0x1234_5678));
        assert_eq!(n.command_id, cmd::COMMISSIONING);
        assert_eq!(n.payload, Some(&[0x02, 0x00][..]));
        assert_eq!(n.frame_counter, 7);
        // Duplicate suppressed.
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 20),
            GpdfOutcome::Dropped(DropReason::Duplicate)
        );
        // Another sink cannot close the window; the originator can.
        let fx = p
            .on_client_command(
                9,
                client_cmd::PROXY_COMMISSIONING_MODE,
                &zha_pcm(false),
                30,
                &mut reply,
            )
            .unwrap();
        assert_eq!(fx.commissioning, None);
        assert!(p.in_commissioning_mode());
        let fx = p
            .on_client_command(
                0,
                client_cmd::PROXY_COMMISSIONING_MODE,
                &zha_pcm(false),
                30,
                &mut reply,
            )
            .unwrap();
        assert_eq!(
            fx.commissioning,
            Some(CommissioningEvent::Left(CommissioningExit::Explicit))
        );
        assert!(!p.take_commissioning_timeout());
    }

    #[test]
    fn commissioning_window_expires() {
        let mut p = P::new(ProxyConfig::default());
        let mut reply = None;
        p.on_client_command(
            0,
            client_cmd::PROXY_COMMISSIONING_MODE,
            &zha_pcm(true),
            100,
            &mut reply,
        )
        .unwrap();
        assert_eq!(p.next_deadline(), Some(100 + 180_000));
        p.poll(100 + 179_999);
        assert!(p.in_commissioning_mode());
        assert!(!p.take_commissioning_timeout());
        p.poll(100 + 180_000);
        assert!(!p.in_commissioning_mode());
        // Reported exactly once.
        assert!(p.take_commissioning_timeout());
        p.poll(100 + 180_001);
        assert!(!p.take_commissioning_timeout());
    }

    fn pcm(enter: bool, exit: u8, window_s: Option<u16>) -> heapless::Vec<u8, 8> {
        let mut b = [0u8; 8];
        let n = ProxyCommissioningMode {
            enter,
            exit_mode: exit,
            window_s,
            channel: None,
            unicast: false,
        }
        .encode(&mut b)
        .unwrap();
        heapless::Vec::from_slice(&b[..n]).unwrap()
    }

    #[test]
    fn commissioning_window_replaced_then_left_on_first_pairing() {
        let mut p = P::new(ProxyConfig::default());
        p.set_own_nwk(0x1234);
        let mut reply = None;
        let pcm_cmd = client_cmd::PROXY_COMMISSIONING_MODE;
        let fx = p
            .on_client_command(0, pcm_cmd, &zha_pcm(true), 0, &mut reply)
            .unwrap();
        assert!(matches!(
            fx.commissioning,
            Some(CommissioningEvent::Entered { .. })
        ));
        // ZHA re-opening permit-join replaces the running window.
        let first_pairing = exit_mode::ON_FIRST_PAIRING;
        let fx = p
            .on_client_command(
                0,
                pcm_cmd,
                &pcm(true, first_pairing, None),
                1_000,
                &mut reply,
            )
            .unwrap();
        assert_eq!(
            fx.commissioning,
            Some(CommissioningEvent::Replaced { window_s: None })
        );
        // The replacement has no deadline: the old 180 s one is gone.
        assert_eq!(p.next_deadline(), None);
        p.poll(1_000 + 180_000);
        assert!(p.in_commissioning_mode());
        assert!(!p.take_commissioning_timeout());
        let fx = p
            .on_client_command(0, client_cmd::PAIRING, &zha_pairing(1), 2_000, &mut reply)
            .unwrap();
        assert_eq!(
            fx.commissioning,
            Some(CommissioningEvent::Left(CommissioningExit::FirstPairing))
        );
        assert!(!p.in_commissioning_mode());
        // Leaving twice reports nothing.
        let fx = p
            .on_client_command(0, pcm_cmd, &zha_pcm(false), 3_000, &mut reply)
            .unwrap();
        assert_eq!(fx.commissioning, None);
    }

    #[test]
    fn elapsed_window_is_a_timeout_not_a_replacement() {
        let mut p = P::new(ProxyConfig::default());
        let mut reply = None;
        let pcm_cmd = client_cmd::PROXY_COMMISSIONING_MODE;
        p.on_client_command(0, pcm_cmd, &pcm(true, 0, Some(10)), 0, &mut reply)
            .unwrap();
        // No poll ran since the deadline; the next enter starts a new window.
        let fx = p
            .on_client_command(0, pcm_cmd, &zha_pcm(true), 10_000, &mut reply)
            .unwrap();
        assert!(p.take_commissioning_timeout());
        assert_eq!(
            fx.commissioning,
            Some(CommissioningEvent::Entered {
                originator: 0,
                window_s: Some(180)
            })
        );
        // An explicit exit after expiry is not reported twice.
        p.on_client_command(0, pcm_cmd, &pcm(true, 0, Some(10)), 20_000, &mut reply)
            .unwrap();
        assert!(!p.take_commissioning_timeout());
        let fx = p
            .on_client_command(0, pcm_cmd, &zha_pcm(false), 30_000, &mut reply)
            .unwrap();
        assert!(p.take_commissioning_timeout());
        assert_eq!(fx.commissioning, None);
        // Leave / factory reset drops a pending report.
        p.on_client_command(0, pcm_cmd, &pcm(true, 0, Some(1)), 40_000, &mut reply)
            .unwrap();
        p.poll(41_000);
        p.clear();
        assert!(!p.take_commissioning_timeout());
    }

    /// The commissioned group of `paired_proxy`.
    const GROUP: DestAddr = DestAddr::Group(0x0B84);

    /// A.3.5.2.3: a groupcast after Dmin is sent whatever other proxies send.
    #[test]
    fn a_basic_groupcast_is_not_cancelled() {
        let mut p = paired_proxy(1);
        #[cfg(feature = "proxy-bidirectional")]
        p.set_bidirectional_capable(true);
        for (fc, rx_after_tx) in [(2, false), (3, true)] {
            #[cfg(feature = "proxy-bidirectional")]
            if rx_after_tx {
                p.set_bidirectional_capable(false);
            }
            let raw = secure_off(fc, rx_after_tx);
            let f = parse(&raw, fc as u8, None).unwrap();
            p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), 0);
            let better = ProxyInfo::Link {
                gpp_short: 0x0001,
                link: GppGpdLink(0xC0 | 40),
            };
            let info = if rx_after_tx { better } else { ProxyInfo::None };
            let other = others_notification(fc, rx_after_tx, info);
            assert_eq!(
                p.on_server_command(0x4321, GROUP, server_cmd::NOTIFICATION, &other),
                None
            );
            assert_eq!(p.poll(1_000).unwrap().dest, GROUP);
        }
        assert_eq!(p.forward_stats().cancelled, 0);
    }

    /// Another proxy's copy to one group leaves our copy to the other one.
    #[cfg(feature = "proxy-bidirectional")]
    #[test]
    fn a_copy_to_one_group_cancels_only_that_group() {
        let mut p = paired_proxy(1);
        p.set_bidirectional_capable(true);
        let mut b = [0u8; 64];
        let mut pr = Pairing::decode(&zha_pairing(1)).unwrap();
        pr.sink = PairingSink::Group(0x1234);
        let n = pr.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        let better = ProxyInfo::Link {
            gpp_short: 0x4321,
            link: GppGpdLink(0xC0 | 40),
        };
        for (fc, heard) in [(2, 1), (3, 2)] {
            let raw = secure_off(fc, true);
            let f = parse(&raw, fc as u8, None).unwrap();
            p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), 0);
            let other = others_notification(fc, true, better);
            let groups = [GROUP, DestAddr::Group(0x1234)];
            for (i, &group) in groups.iter().take(heard).enumerate() {
                assert_eq!(
                    p.on_server_command(0x4321, group, server_cmd::NOTIFICATION, &other)
                        .is_some(),
                    i == 1
                );
            }
            let left: heapless::Vec<_, 2> = core::iter::from_fn(|| p.poll(1_000))
                .map(|tx| tx.dest)
                .collect();
            assert_eq!(left, groups[heard..]);
        }
        assert_eq!(p.forward_stats().cancelled, 1);
    }

    /// Encrypted OFF GPDF of SRC with KEY_C0, NWK part (no MAC header).
    fn secure_off(fc: u32, rx_after_tx: bool) -> heapless::Vec<u8, 64> {
        secure_command(fc, rx_after_tx, cmd::OFF, &[])
    }

    fn secure_command(
        fc: u32,
        rx_after_tx: bool,
        command: u8,
        payload: &[u8],
    ) -> heapless::Vec<u8, 64> {
        let params = crate::frame::GpdfParams {
            frame_type: FrameType::Data,
            auto_commissioning: false,
            src_id: Some(SRC),
            security_level: SecurityLevel::Encrypted,
            individual_key: false,
            rx_after_tx,
            to_gpd: false,
            frame_counter: fc,
        };
        let mut out = [0u8; 64];
        let n = security::build_gpdf(
            &mut SoftwareAesProvider,
            Some(&KEY_C0),
            &params,
            fc as u8,
            command,
            payload,
            &mut out,
        )
        .unwrap();
        let mac = crate::frame::parse_mac(&out[..n]).unwrap();
        heapless::Vec::from_slice(&out[mac.payload_offset..n]).unwrap()
    }

    /// Another proxy's GP Notification of SRC's frame `fc`.
    fn others_notification(fc: u32, rx_after_tx: bool, info: ProxyInfo) -> heapless::Vec<u8, 48> {
        others_notification_bidi(fc, rx_after_tx, rx_after_tx, false, info)
    }

    fn others_notification_bidi(
        fc: u32,
        rx_after_tx: bool,
        bidi: bool,
        queue_full: bool,
        info: ProxyInfo,
    ) -> heapless::Vec<u8, 48> {
        let n = Notification {
            gpd_id: GpdId::SrcId(SRC),
            also_unicast: false,
            also_derived_group: false,
            also_commissioned_group: true,
            security_level: SecurityLevel::Encrypted,
            key_type: KeyType::GpdGroupKey,
            rx_after_tx,
            tx_queue_full: queue_full,
            bidirectional_cap: bidi,
            frame_counter: fc,
            command_id: cmd::OFF,
            payload: Some(&[]),
            proxy_info: info,
        };
        let mut b = [0u8; 48];
        let len = n.encode(&mut b).unwrap();
        heapless::Vec::from_slice(&b[..len]).unwrap()
    }

    #[cfg(feature = "proxy-bidirectional")]
    #[test]
    fn forward_stats_count_sent_and_cancelled_forwards() {
        let mut p = paired_proxy(1);
        p.set_bidirectional_capable(true);
        let mut aes = SoftwareAesProvider;
        let notify = server_cmd::NOTIFICATION;
        assert_eq!(p.forward_stats(), ForwardStats::default());
        let better = ProxyInfo::Link {
            gpp_short: 0x4321,
            link: GppGpdLink(0xC0 | 40),
        };

        // fc 2: we tunnel first.
        let raw = secure_off(2, true);
        let f = parse(&raw, 2, None).unwrap();
        assert_eq!(
            p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0),
            GpdfOutcome::Notification
        );
        assert!(p.poll(1_000).is_some());
        assert!(p.poll(1_000).is_none());
        // A late duplicate from another proxy cancels nothing.
        let late = others_notification(2, true, better);
        assert_eq!(p.on_server_command(0x4321, GROUP, notify, &late), None);

        // fc 3: another proxy tunnels first; ours is cancelled.
        let raw = secure_off(3, true);
        let f = parse(&raw, 3, None).unwrap();
        p.on_gpdf(&mut aes, &f, GppGpdLink(0), 2_000);
        // Our own Notification (heard back) cancels nothing.
        let own = others_notification(3, true, better);
        assert_eq!(p.on_server_command(0x1234, GROUP, notify, &own), None);
        // Another GPDF's Notification cancels nothing.
        let other_fc = others_notification(4, true, better);
        assert_eq!(p.on_server_command(0x4321, GROUP, notify, &other_fc), None);
        assert_eq!(
            p.on_server_command(0x4321, GROUP, notify, &own),
            Some(CancelledForward {
                gpd_id: GpdId::SrcId(SRC),
                frame_counter: 3
            })
        );
        assert!(p.poll(3_000).is_none());
        assert_eq!(
            p.forward_stats(),
            ForwardStats {
                sent: 1,
                cancelled: 1,
                #[cfg(feature = "proxy-full")]
                retry_queue_full: 0,
            }
        );
    }

    #[cfg(feature = "proxy-bidirectional")]
    #[test]
    fn rx_after_tx_forward_cancelled_only_by_a_better_proxy() {
        let mut p = paired_proxy(1);
        p.set_bidirectional_capable(true);
        let mut aes = SoftwareAesProvider;
        let notify = server_cmd::NOTIFICATION;
        let link = GppGpdLink(0x80 | 30);
        let raw = secure_off(2, true);
        let f = parse(&raw, 2, None).unwrap();
        assert_eq!(p.on_gpdf(&mut aes, &f, link, 0), GpdfOutcome::Notification);
        // A worse proxy does not cancel ours.
        let worse = ProxyInfo::Link {
            gpp_short: 0x0001,
            link: GppGpdLink(0x80 | 10),
        };
        assert_eq!(
            p.on_server_command(0x0001, GROUP, notify, &others_notification(2, true, worse)),
            None
        );
        // Nor does a better one that cannot act as TempMaster (GP 1.1.1
        // A.3.5.2.1).
        let better = ProxyInfo::Link {
            gpp_short: 0x4321,
            link: GppGpdLink(0xC0 | 40),
        };
        assert_eq!(
            p.on_server_command(
                0x4321,
                GROUP,
                notify,
                &others_notification_bidi(2, true, false, false, better)
            ),
            None
        );
        // A proxy with a full queue cannot accept the sink's response.
        assert_eq!(
            p.on_server_command(
                0x4321,
                GROUP,
                notify,
                &others_notification_bidi(2, true, true, true, better)
            ),
            None
        );
        // A better bidirectional one does.
        let better = ProxyInfo::Link {
            gpp_short: 0x4321,
            link: GppGpdLink(0xC0 | 40),
        };
        assert!(
            p.on_server_command(0x4321, GROUP, notify, &others_notification(2, true, better))
                .is_some()
        );
        assert!(p.poll(1_000).is_none());
        assert_eq!(
            p.forward_stats(),
            ForwardStats {
                sent: 0,
                cancelled: 1,
                #[cfg(feature = "proxy-full")]
                retry_queue_full: 0,
            }
        );
    }

    #[cfg(feature = "proxy-bidirectional")]
    #[test]
    fn rx_after_tx_equal_link_prefers_lower_short_address() {
        for (other_short, cancelled) in [(0x0001, true), (0x4321, false)] {
            let mut p = paired_proxy(1);
            p.set_bidirectional_capable(true);
            let raw = secure_off(2, true);
            let frame = parse(&raw, 2, None).unwrap();
            let link = GppGpdLink(0x80 | 30);
            p.on_gpdf(&mut SoftwareAesProvider, &frame, link, 0);
            let info = ProxyInfo::Link {
                gpp_short: other_short,
                link,
            };
            assert_eq!(
                p.on_server_command(
                    other_short,
                    GROUP,
                    server_cmd::NOTIFICATION,
                    &others_notification(2, true, info)
                )
                .is_some(),
                cancelled
            );
        }
    }

    fn pair(p: &mut P, pairing: &[u8]) -> CommandEffects {
        let mut reply = None;
        p.on_client_command(0, client_cmd::PAIRING, pairing, 0, &mut reply)
            .unwrap()
    }

    #[test]
    fn repeated_pairing_does_not_rewrite_the_table() {
        const S: u32 = DEFAULT_COUNTER_PERSIST_STRIDE;
        // ZHA sends the same GP Pairing for every commissioning GPDF.
        let mut p = batched_proxy(1000);
        let fx = pair(&mut p, &zha_pairing(1000));
        assert!(fx.groups.is_empty());
        assert!(!p.take_dirty(), "identical pairing");
        // Counter-only changes follow the persistence stride.
        pair(&mut p, &zha_pairing(1001));
        pair(&mut p, &zha_pairing(1002));
        assert!(!p.take_dirty(), "counter +2");
        assert_eq!(p.entries()[0].frame_counter, 1002);
        pair(&mut p, &zha_pairing(1000 + S - 1));
        assert!(!p.take_dirty(), "counter +stride-1");
        pair(&mut p, &zha_pairing(1000 + S));
        assert!(p.take_dirty(), "counter +stride since the last write");
        pair(&mut p, &zha_pairing(1000 + S + 1));
        assert!(!p.take_dirty(), "stride restarts at the written value");
        // GPDFs and Pairings share the stride.
        let mut aes = SoftwareAesProvider;
        let raw = secure_off(1000 + 2 * S - 1, false);
        let f = parse(&raw, 0, None).unwrap();
        p.on_gpdf(&mut aes, &f, GppGpdLink(0), 0);
        assert!(!p.take_dirty(), "GPDF +stride-1");
        pair(&mut p, &zha_pairing(1000 + 2 * S));
        assert!(p.take_dirty(), "pairing completes the stride");
    }

    /// GPDFs that find every forwarding slot busy do not count as received:
    /// a repeat is forwarded once there is room, and only once.
    #[test]
    fn a_repeat_is_forwarded_after_the_queue_was_full() {
        let mut p = paired_proxy(10);
        assert!(p.entries()[0].counter_exact());
        for fc in 11..15 {
            assert_eq!(gpdf(&mut p, fc, 0), GpdfOutcome::Notification);
        }
        p.take_dirty();
        let full = GpdfOutcome::Dropped(DropReason::QueueFull);
        assert_eq!(gpdf(&mut p, 15, 1), full);
        assert_eq!(p.entries()[0].frame_counter, 14);
        assert!(!p.take_dirty());
        while p.poll(D_MIN_U_MS).is_some() {}
        assert_eq!(gpdf(&mut p, 15, 10), GpdfOutcome::Notification);
        for now in [11, 3_000] {
            assert_eq!(
                gpdf(&mut p, 15, now),
                GpdfOutcome::Dropped(DropReason::Stale)
            );
        }
        while p.poll(3_000).is_some() {}

        // Commissioning: the duplicate filter is all there is.
        p.on_client_command(
            0,
            client_cmd::PROXY_COMMISSIONING_MODE,
            &zha_pcm(true),
            3_000,
            &mut None,
        )
        .unwrap();
        let mut commissioning = |seq: u8, now_ms: u32| {
            // Unprotected Commissioning GPDF of another GPD.
            let raw = [0x0C, 0x78, 0x56, 0x34, 0x12, 0xE0, 0x02, 0x00];
            let f = parse(&raw, seq, None).unwrap();
            let outcome = p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), now_ms);
            if seq == 5 && outcome == full {
                while p.poll(now_ms + D_MIN_U_MS).is_some() {}
            }
            outcome
        };
        for seq in 1..5 {
            assert_eq!(
                commissioning(seq, 3_000),
                GpdfOutcome::CommissioningNotification
            );
        }
        assert_eq!(commissioning(5, 3_001), full);
        assert_eq!(
            commissioning(5, 3_010),
            GpdfOutcome::CommissioningNotification
        );
        assert_eq!(
            commissioning(5, 3_011),
            GpdfOutcome::Dropped(DropReason::Duplicate)
        );
    }

    /// The Proxy Table snapshot the runtime journals when the proxy
    /// reports it dirty.
    /// Each entry's stored encoding and counter mode.
    type Flash = heapless::Vec<(heapless::Vec<u8, MAX_ENTRY_ENCODED_LEN>, bool), 4>;

    fn journal(p: &P) -> Flash {
        let mut out = [0u8; MAX_ENTRY_ENCODED_LEN];
        p.entries()
            .iter()
            .map(|e| {
                let n = e.encode_stored(&mut out).unwrap();
                (
                    heapless::Vec::from_slice(&out[..n]).unwrap(),
                    e.counter_exact(),
                )
            })
            .collect()
    }

    /// A fresh (rebooted) proxy restored from `flash`.
    fn reboot(config: ProxyConfig, flash: &Flash) -> P {
        let mut rebooted = P::new(config);
        rebooted.set_own_nwk(0x1234);
        for (bytes, exact) in flash {
            let (entry, used) = ProxyEntry::decode(bytes).unwrap();
            assert_eq!(used, bytes.len());
            rebooted.restore(entry.with_counter_exact(*exact)).unwrap();
        }
        rebooted
    }

    fn gpdf(p: &mut P, fc: u32, now_ms: u32) -> GpdfOutcome {
        let raw = secure_off(fc, false);
        let f = parse(&raw, fc as u8, None).unwrap();
        p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), now_ms)
    }

    #[test]
    fn reboot_skips_the_counter_ahead_by_the_stride() {
        const S: u32 = DEFAULT_COUNTER_PERSIST_STRIDE;
        let mut p = batched_proxy(1000);
        let flash = journal(&p);
        // Accept frames up to the last one before the next write.
        let mut now = 0;
        for fc in [1001, 1000 + S / 2, 1000 + S - 1] {
            now += 1_000;
            assert_eq!(gpdf(&mut p, fc, now), GpdfOutcome::Notification);
            assert!(!p.take_dirty(), "fc {fc} is inside the stride");
        }
        // Power loss: the flash still holds 1000.
        let mut p = reboot(p.config, &flash);
        let floor = 1000 + S - 1;
        assert_eq!(p.entries()[0].frame_counter, floor);
        // Replays of everything accepted before the reboot are stale.
        for fc in [1000, 1001, 1000 + S / 2, floor] {
            now += 1_000;
            assert_eq!(
                gpdf(&mut p, fc, now),
                GpdfOutcome::Dropped(DropReason::Stale),
                "replayed fc {fc}"
            );
        }
        assert!(!p.take_dirty());
        // The first frame above the floor is forwarded and persisted.
        now += 1_000;
        assert_eq!(gpdf(&mut p, floor + 1, now), GpdfOutcome::Notification);
        assert!(p.take_dirty(), "first frame after the reboot is written");
        // ...after which the stride batches again.
        now += 1_000;
        assert_eq!(gpdf(&mut p, floor + S, now), GpdfOutcome::Notification);
        assert!(!p.take_dirty());
        now += 1_000;
        assert_eq!(gpdf(&mut p, floor + S + 1, now), GpdfOutcome::Notification);
        assert!(p.take_dirty());
    }

    #[test]
    fn reboot_after_a_write_rejects_replays_below_the_new_floor() {
        const S: u32 = DEFAULT_COUNTER_PERSIST_STRIDE;
        let mut p = batched_proxy(1000);
        assert_eq!(gpdf(&mut p, 1000 + S, 1_000), GpdfOutcome::Notification);
        assert!(p.take_dirty(), "written at 1000+stride");
        let flash = journal(&p);
        assert_eq!(
            gpdf(&mut p, 1000 + 2 * S - 1, 2_000),
            GpdfOutcome::Notification
        );
        assert!(!p.take_dirty());
        let mut p = reboot(p.config, &flash);
        // The snapshot written at 1000+stride bounds every accepted counter.
        assert_eq!(p.entries()[0].frame_counter, 1000 + 2 * S - 1);
        assert_eq!(
            gpdf(&mut p, 1000 + 2 * S - 1, 3_000),
            GpdfOutcome::Dropped(DropReason::Stale)
        );
        assert_eq!(gpdf(&mut p, 1000 + 2 * S, 4_000), GpdfOutcome::Notification);
    }

    #[test]
    fn stride_one_restores_the_exact_counter() {
        let mut p = P::new(ProxyConfig {
            counter_persist_stride: 1,
            ..ProxyConfig::default()
        });
        p.set_own_nwk(0x1234);
        pair(&mut p, &zha_pairing(1000));
        assert!(p.take_dirty());
        assert_eq!(gpdf(&mut p, 1001, 1_000), GpdfOutcome::Notification);
        assert!(p.take_dirty(), "stride 1 writes every frame");
        let mut p = reboot(p.config, &journal(&p));
        assert_eq!(p.entries()[0].frame_counter, 1001);
        assert_eq!(
            gpdf(&mut p, 1001, 2_000),
            GpdfOutcome::Dropped(DropReason::Stale)
        );
        assert_eq!(gpdf(&mut p, 1002, 3_000), GpdfOutcome::Notification);
    }

    /// Send every due notification (keeps the forward queue empty).
    fn drain(p: &mut P, now_ms: u32) {
        while p.poll(now_ms.wrapping_add(1_000)).is_some() {}
    }

    /// An attribute report (0xA0, batched persistence) with counter `fc`.
    fn report(p: &mut P, fc: u32, now_ms: u32) -> GpdfOutcome {
        let raw = secure_command(fc, false, 0xA0, &[0x02, 0x04, 0x00, 0x00, 0x29, 0x10, 0x09]);
        let f = parse(&raw, fc as u8, None).unwrap();
        p.on_gpdf(&mut SoftwareAesProvider, &f, GppGpdLink(0), now_ms)
    }

    /// Reboot after `n` frames of a switch (exact) or a sensor (batched):
    /// nothing accepted before is accepted again, and a switch's next press
    /// is accepted at once.
    #[test]
    fn reboot_after_1_2_64_65_frames_in_both_modes() {
        const S: u32 = DEFAULT_COUNTER_PERSIST_STRIDE;
        for n in [1u32, 2, 64, 65] {
            for switch in [true, false] {
                let mut p = paired_proxy(1000);
                let mut flash = journal(&p);
                let mut now = 0;
                for fc in 1001..=1000 + n {
                    // A press or report a minute apart (inside the budget).
                    now += 60_000;
                    let outcome = if switch {
                        gpdf(&mut p, fc, now)
                    } else {
                        report(&mut p, fc, now)
                    };
                    assert_eq!(outcome, GpdfOutcome::Notification, "n {n} fc {fc}");
                    drain(&mut p, now);
                    if p.take_dirty() {
                        flash = journal(&p);
                    }
                }
                let mut r = reboot(p.config, &flash);
                for fc in 1000..=1000 + n {
                    now += 1_000;
                    let outcome = if switch {
                        gpdf(&mut r, fc, now)
                    } else {
                        report(&mut r, fc, now)
                    };
                    assert_eq!(
                        outcome,
                        GpdfOutcome::Dropped(DropReason::Stale),
                        "n {n} switch {switch}: replayed {fc}"
                    );
                }
                let next = 1000 + n + 1;
                now += 60_000;
                if switch {
                    assert!(p.entries()[0].counter_exact());
                    assert_eq!(
                        gpdf(&mut r, next, now),
                        GpdfOutcome::Notification,
                        "n {n}: the first press after the reboot"
                    );
                } else {
                    let floor = r.entries()[0].frame_counter;
                    assert!(floor >= 1000 + n && floor < 1000 + n + S, "n {n}: {floor}");
                    assert!(!p.entries()[0].counter_exact());
                }
            }
        }
    }

    #[test]
    fn presses_beyond_the_budget_fall_back_to_batched_safely() {
        let mut p = paired_proxy(0);
        let mut flash = journal(&p);
        let mut writes = 0;
        // 40 presses inside one second: the burst of 16 is written exactly,
        // then one batched write, then nothing until the stride.
        for fc in 1..=40 {
            assert_eq!(gpdf(&mut p, fc, fc * 10), GpdfOutcome::Notification);
            drain(&mut p, fc * 10);
            if p.take_dirty() {
                writes += 1;
                flash = journal(&p);
            }
        }
        assert_eq!(writes, 17);
        assert!(!p.entries()[0].counter_exact());
        let mut r = reboot(p.config, &flash);
        for fc in 1..=40 {
            assert_eq!(
                gpdf(&mut r, fc, 1_000),
                GpdfOutcome::Dropped(DropReason::Stale),
                "replayed {fc}"
            );
        }
        // Quiet, and the budget has a write again: a reboot then loses no
        // press.
        assert_eq!(p.next_deadline(), Some(400 + crate::counter::SETTLE_MS));
        drain(&mut p, 5_400);
        assert!(!p.take_dirty(), "no budget yet");
        let at = p.next_deadline().unwrap();
        assert!((60_000..=60_400).contains(&at), "{at}");
        drain(&mut p, at);
        assert!(p.take_dirty() && p.entries()[0].counter_exact());
        assert_eq!(p.next_deadline(), None);
        let mut r = reboot(p.config, &journal(&p));
        assert_eq!(gpdf(&mut r, 41, 1_000), GpdfOutcome::Notification);
        // A minute later there is a write for the next press.
        assert_eq!(gpdf(&mut p, 41, 130_000), GpdfOutcome::Notification);
        assert!(p.take_dirty());
        assert!(p.entries()[0].counter_exact());
        let mut r = reboot(p.config, &journal(&p));
        assert_eq!(gpdf(&mut r, 42, 131_000), GpdfOutcome::Notification);
    }

    #[test]
    fn skip_ahead_saturates_and_leaves_unprotected_entries_alone() {
        let mut p = batched_proxy(u32::MAX - 3);
        let p2 = reboot(p.config, &journal(&p));
        assert_eq!(p2.entries()[0].frame_counter, u32::MAX, "exhausted");
        // An unsecured MAC-sequence entry keeps its 8-bit window.
        let mut pr = Pairing::decode(&zha_pairing(7)).unwrap();
        pr.security_level = SecurityLevel::None;
        pr.key_type = KeyType::NoKey;
        pr.key = None;
        let mut b = [0u8; 64];
        let n = pr.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        let p3 = reboot(p.config, &journal(&p));
        assert_eq!(p3.entries()[0].frame_counter, 7);
    }

    #[test]
    fn a_counter_a_pairing_raises_survives_a_reboot() {
        // An exact counter, as after a press.
        let mut p = paired_proxy(10);
        assert!(p.entries()[0].counter_exact());
        pair(&mut p, &zha_pairing(40));
        assert!(p.take_dirty());
        let mut r = reboot(p.config, &journal(&p));
        for fc in [30, 40] {
            assert_eq!(
                gpdf(&mut r, fc, 1_000),
                GpdfOutcome::Dropped(DropReason::Stale)
            );
        }
        // From here on the stride counts.
        pair(&mut p, &zha_pairing(41));
        assert!(!p.take_dirty());
    }

    #[test]
    fn pairing_counter_decrease_is_persisted() {
        let mut p = paired_proxy(1000);
        // A re-commissioned GPD restarted its counter: a stale persisted
        // value above it would reject its frames after a reboot.
        pair(&mut p, &zha_pairing(5));
        assert!(p.take_dirty());
        assert_eq!(p.entries()[0].frame_counter, 5);
        pair(&mut p, &zha_pairing(5));
        assert!(!p.take_dirty());
    }

    #[test]
    fn pairing_changing_the_entry_is_persisted() {
        let mut p = paired_proxy(1);
        // New key.
        let mut b = [0u8; 64];
        let mut pr = Pairing::decode(&zha_pairing(1)).unwrap();
        pr.key = Some([0x11; 16]);
        let n = pr.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert!(p.take_dirty(), "key");
        // Another sink group, with its own alias.
        pr.sink = PairingSink::Group(0x1234);
        pr.assigned_alias = Some(0x5678);
        let n = pr.encode(&mut b).unwrap();
        let fx = pair(&mut p, &b[..n]);
        assert_eq!(&fx.groups[..], &[GroupChange::Join(0x1234)]);
        assert!(p.take_dirty(), "group");
        // Inactive entry re-activated.
        p.table[0].active = false;
        pair(&mut p, &b[..n]);
        assert!(p.take_dirty(), "activation");
        // Removal is always written.
        let rm = Pairing {
            gpd_id: GpdId::SrcId(SRC),
            add_sink: false,
            remove_gpd: true,
            communication_mode: CommunicationMode::CommissionedGroupcast,
            gpd_fixed: false,
            mac_seq_cap: false,
            security_level: SecurityLevel::None,
            key_type: KeyType::NoKey,
            sink: PairingSink::None,
            device_id: None,
            frame_counter: None,
            key: None,
            assigned_alias: None,
            groupcast_radius: None,
        };
        let n = rm.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert!(p.take_dirty(), "removal");
        assert!(p.entries().is_empty());
    }

    /// A.3.5.2.3: a Pairing with the reserved security level is refused and
    /// changes nothing.
    #[test]
    fn reserved_security_level_is_refused() {
        let mut p = paired_proxy(10);
        let before = p.entries()[0].clone();
        let mut b = [0u8; 64];
        let mut reply = None;
        for (gpd_id, add_sink) in [
            (GpdId::SrcId(SRC), true),
            (GpdId::SrcId(SRC), false),
            (GpdId::SrcId(SRC + 1), true),
        ] {
            let mut pr = Pairing::decode(&zha_pairing(500)).unwrap();
            pr.gpd_id = gpd_id;
            pr.security_level = SecurityLevel::Reserved;
            if !add_sink {
                pr.add_sink = false;
                pr.device_id = None;
                pr.frame_counter = None;
                pr.key = None;
            }
            let n = pr.encode(&mut b).unwrap();
            assert_eq!(
                p.on_client_command(0, client_cmd::PAIRING, &b[..n], 0, &mut reply),
                Err(Error::Unsupported)
            );
            assert_eq!(p.entries(), core::slice::from_ref(&before));
            assert!(!p.take_dirty());
        }
        // RemoveGPD applies whatever the level.
        let rm = Pairing {
            add_sink: false,
            remove_gpd: true,
            security_level: SecurityLevel::Reserved,
            sink: PairingSink::None,
            device_id: None,
            frame_counter: None,
            key: None,
            ..Pairing::decode(&zha_pairing(500)).unwrap()
        };
        let n = rm.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert!(p.entries().is_empty());
    }

    /// Whatever a Pairing may ask for, the entry it leaves is read back from
    /// storage as it was.
    #[test]
    fn every_accepted_pairing_round_trips_through_storage() {
        let ieee = [1, 2, 3, 4, 5, 6, 7, 8];
        let mut accepted = 0;
        for bits in 0..1u32 << 11 {
            let bit = |i: u32| bits >> i & 1 != 0;
            let mode = CommunicationMode::from_bits(bits as u8);
            let pr = Pairing {
                gpd_id: if bit(2) {
                    GpdId::Ieee { ieee, endpoint: 3 }
                } else {
                    GpdId::SrcId(SRC)
                },
                add_sink: true,
                remove_gpd: false,
                communication_mode: mode,
                gpd_fixed: bit(3),
                mac_seq_cap: bit(3),
                security_level: SecurityLevel::from_bits((bits >> 4) as u8),
                key_type: [
                    KeyType::NoKey,
                    KeyType::NwkKey,
                    KeyType::GpdGroupKey,
                    KeyType::DerivedIndividualKey,
                ][(bits >> 6 & 3) as usize],
                sink: if mode.is_unicast() {
                    PairingSink::Unicast { ieee, nwk: 0x1234 }
                } else {
                    PairingSink::Group(0x0B84)
                },
                device_id: Some(2),
                frame_counter: bit(3).then_some(77),
                key: match (bit(8), bit(9)) {
                    (false, _) => None,
                    (true, false) => Some([0; 16]),
                    (true, true) => Some(KEY_C0),
                },
                assigned_alias: bit(10).then_some(0xFFFF),
                groupcast_radius: bit(10).then_some(3),
            };
            let mut b = [0u8; 80];
            let n = pr.encode(&mut b).unwrap();
            // Nothing is skipped ahead on the restore.
            let mut p = P::new(ProxyConfig {
                counter_persist_stride: 1,
                ..ProxyConfig::default()
            });
            if p.on_client_command(0, client_cmd::PAIRING, &b[..n], 0, &mut None)
                .is_err()
            {
                assert!(p.entries().is_empty(), "{pr:?}");
                continue;
            }
            accepted += 1;
            let r = reboot(p.config, &journal(&p));
            assert_eq!(r.entries(), p.entries(), "{pr:?}");
        }
        assert!(accepted > 1_000);
    }

    /// A sink the entry has no room for changes nothing of it.
    #[test]
    fn a_pairing_beyond_the_sink_list_changes_nothing() {
        let mut p = paired_proxy(10);
        let mut b = [0u8; 80];
        let with_sink = |n: u16, b: &mut [u8]| {
            let mut pr = Pairing::decode(&zha_pairing(10)).unwrap();
            pr.communication_mode = CommunicationMode::LightweightUnicast;
            pr.sink = PairingSink::Unicast {
                ieee: [n as u8; 8],
                nwk: n,
            };
            if n > MAX_UNICAST_SINKS as u16 {
                pr.security_level = SecurityLevel::FullCounterMic;
                pr.key_type = KeyType::IndividualKey;
                pr.key = Some([0x11; 16]);
                pr.frame_counter = Some(5_000);
                pr.assigned_alias = Some(0x7777);
                pr.groupcast_radius = Some(9);
                pr.gpd_fixed = true;
            }
            pr.encode(b).unwrap()
        };
        for i in 1..=MAX_UNICAST_SINKS as u16 {
            let n = with_sink(i, &mut b);
            pair(&mut p, &b[..n]);
        }
        assert!(p.take_dirty());
        let before = p.entries()[0].clone();
        let n = with_sink(MAX_UNICAST_SINKS as u16 + 1, &mut b);
        assert_eq!(
            p.on_client_command(0, client_cmd::PAIRING, &b[..n], 0, &mut None),
            Err(Error::BufferFull)
        );
        assert_eq!(p.entries(), core::slice::from_ref(&before));
        assert!(!p.take_dirty());
        // The GPD is still served.
        assert_eq!(gpdf(&mut p, 11, 0), GpdfOutcome::Notification);
    }

    /// Commissioned groups of one GPD are forwarded under their own aliases,
    /// or no broadcast transaction table passes the second one on.
    #[test]
    fn commissioned_groups_are_forwarded_under_their_own_alias() {
        let mut p = paired_proxy(10);
        let mut b = [0u8; 64];
        let mut pr = Pairing::decode(&zha_pairing(10)).unwrap();
        pr.sink = PairingSink::Group(0x1234);
        pr.assigned_alias = Some(0x5678);
        let n = pr.encode(&mut b).unwrap();
        let fx = pair(&mut p, &b[..n]);
        assert_eq!(&fx.groups[..], &[GroupChange::Join(0x1234)]);
        assert!(!fx.alias_collision);
        // The first group keeps the derived alias (A.3.4.2.2.2.3).
        assert_eq!(p.entries()[0].assigned_alias, None);
        // Announced again without an alias: nothing changes.
        pr.assigned_alias = None;
        let n = pr.encode(&mut b).unwrap();
        p.take_dirty();
        pair(&mut p, &b[..n]);
        assert!(!p.take_dirty());

        let mut p = reboot(p.config, &journal(&p));
        assert_eq!(gpdf(&mut p, 11, 0), GpdfOutcome::Notification);
        let seq = 11u8.wrapping_sub(alias_seq::COMMISSIONED_GROUPCAST);
        for (group, alias) in [(0x0B84, 0x4321), (0x1234, 0x5678)] {
            let tx = p.poll(D_MIN_U_MS).unwrap();
            assert_eq!(tx.dest, DestAddr::Group(group));
            assert_eq!(tx.alias, Some((alias, seq)));
        }
        assert!(p.poll(D_MIN_U_MS).is_none());
        // Both aliases are defended.
        for nwk in [0x4321, 0x5678] {
            p.on_device_annce(nwk, [7; 8], 1_000, 0);
            let tx = p.poll(2_000).unwrap();
            assert_eq!(tx.frame, TxFrame::DeviceAnnce { alias: nwk });
        }
    }

    /// A.3.5.2.3: a second group without an alias of its own is stored while
    /// there is room, reported, and served once the first is removed.
    #[test]
    fn a_group_with_a_colliding_alias_is_kept() {
        let mut p = paired_proxy(10);
        let mut b = [0u8; 64];
        let mut pr = Pairing::decode(&zha_pairing(10)).unwrap();
        pr.sink = PairingSink::Group(0x1234);
        let n = pr.encode(&mut b).unwrap();
        let fx = pair(&mut p, &b[..n]);
        assert_eq!(&fx.groups[..], &[GroupChange::Join(0x1234)]);
        assert!(fx.alias_collision);
        let sent = |p: &mut P, fc: u32| -> heapless::Vec<DestAddr, 4> {
            assert_eq!(gpdf(p, fc, fc * 1_000), GpdfOutcome::Notification);
            core::iter::from_fn(|| p.poll(fc * 1_000 + D_MIN_U_MS))
                .map(|tx| {
                    let seq = (fc as u8).wrapping_sub(alias_seq::COMMISSIONED_GROUPCAST);
                    assert_eq!(tx.alias, Some((0x4321, seq)));
                    tx.dest
                })
                .collect()
        };
        assert_eq!(
            sent(&mut p, 11),
            [DestAddr::Group(0x0B84), DestAddr::Group(0x1234)]
        );
        // The first sink leaves.
        let gone = Pairing {
            add_sink: false,
            sink: PairingSink::Group(0x0B84),
            device_id: None,
            frame_counter: None,
            key: None,
            ..pr
        };
        let n = gone.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert_eq!(sent(&mut p, 12), [DestAddr::Group(0x1234)]);
    }

    /// An assigned alias without a sink that uses it would be read from
    /// storage as the alias of the remaining group.
    #[test]
    fn an_unused_assigned_alias_is_forgotten() {
        let mut p = paired_proxy(10);
        let mut b = [0u8; 64];
        let mut pr = Pairing::decode(&zha_pairing(10)).unwrap();
        pr.communication_mode = CommunicationMode::DerivedGroupcast;
        pr.assigned_alias = Some(0x5678);
        let n = pr.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert_eq!(p.entries()[0].assigned_alias, Some(0x5678));
        let gone = Pairing {
            add_sink: false,
            device_id: None,
            frame_counter: None,
            key: None,
            assigned_alias: None,
            ..pr
        };
        let n = gone.encode(&mut b).unwrap();
        pair(&mut p, &b[..n]);
        assert_eq!(p.entries()[0].assigned_alias, None);
        assert_eq!(p.entries()[0].groups[0].alias, None);
    }

    #[test]
    fn encoded_layout_locates_id_and_counter() {
        let mut buf = [0u8; MAX_ENTRY_ENCODED_LEN];
        let mut e = ProxyEntry::new(GpdId::Ieee {
            ieee: [1, 2, 3, 4, 5, 6, 7, 8],
            endpoint: 9,
        });
        e.assigned_alias = Some(0x1234);
        e.security_level = SecurityLevel::Encrypted;
        e.key_type = KeyType::IndividualKey;
        e.key = Some([0xA5; 16]);
        e.frame_counter = 0xDEAD_BEEF;
        e.derived_group = true;
        let n = e.encode(&mut buf).unwrap();
        let (id, counter) = ProxyEntry::encoded_layout(&buf[..n]).unwrap();
        assert_eq!(&buf[id], &[1, 2, 3, 4, 5, 6, 7, 8, 9]);
        let c = counter.unwrap();
        assert_eq!(buf[c..c + 4], 0xDEAD_BEEFu32.to_le_bytes());
        assert_eq!(
            ProxyEntry::encoded_layout(&buf[..c + 3]),
            Err(Error::Truncated)
        );

        // Unsecured, no MAC sequence capability: no counter.
        let mut plain = ProxyEntry::new(GpdId::SrcId(0x0102_0304));
        plain.derived_group = true;
        let n = plain.encode(&mut buf).unwrap();
        let (id, counter) = ProxyEntry::encoded_layout(&buf[..n]).unwrap();
        assert_eq!(buf[id], 0x0102_0304u32.to_le_bytes());
        assert_eq!(counter, None);

        // Unsecured with incremental MAC sequence: counter present.
        plain.mac_seq_cap = true;
        plain.frame_counter = 77;
        let n = plain.encode(&mut buf).unwrap();
        let c = ProxyEntry::encoded_layout(&buf[..n]).unwrap().1.unwrap();
        assert_eq!(buf[c..c + 4], 77u32.to_le_bytes());
    }

    #[test]
    fn remove_gpd_leaves_group_and_entry_round_trips() {
        let mut p = paired_proxy(5);
        let mut buf = [0u8; MAX_ENTRY_ENCODED_LEN];
        let n = p.entries()[0].encode(&mut buf).unwrap();
        let (e, used) = ProxyEntry::decode(&buf[..n]).unwrap();
        assert_eq!(used, n);
        // The counter mode is stored next to the entry, not in it.
        assert!(!e.counter_exact());
        assert_eq!(e.with_counter_exact(true), p.entries()[0]);

        let rm = Pairing {
            gpd_id: GpdId::SrcId(SRC),
            add_sink: false,
            remove_gpd: true,
            communication_mode: CommunicationMode::CommissionedGroupcast,
            gpd_fixed: false,
            mac_seq_cap: false,
            security_level: SecurityLevel::None,
            key_type: KeyType::NoKey,
            sink: PairingSink::None,
            device_id: None,
            frame_counter: None,
            key: None,
            assigned_alias: None,
            groupcast_radius: None,
        };
        let mut b = [0u8; 16];
        let len = rm.encode(&mut b).unwrap();
        let mut reply = None;
        let fx = p
            .on_client_command(0, client_cmd::PAIRING, &b[..len], 0, &mut reply)
            .unwrap();
        assert_eq!(&fx.groups[..], &[GroupChange::Leave(0x0B84)]);
        assert!(p.entries().is_empty());
    }

    #[test]
    fn alias_conflict_triggers_device_annce() {
        let mut p = paired_proxy(0);
        p.on_device_annce(0x4321, [1, 2, 3, 4, 5, 6, 7, 8], 0, 1000);
        let deadline = p.next_deadline().unwrap();
        assert!((D_MIN_U_MS..=D_MAX_MS).contains(&deadline));
        let tx = p.poll(deadline).unwrap();
        assert_eq!(tx.frame, TxFrame::DeviceAnnce { alias: 0x4321 });
        assert_eq!(tx.alias, Some((0x4321, 0)));
    }

    #[test]
    fn proxy_table_request_by_index() {
        let mut p = paired_proxy(0);
        let mut reply = None;
        p.on_client_command(
            0x0000,
            client_cmd::PROXY_TABLE_REQUEST,
            &[0x08, 0x00],
            0,
            &mut reply,
        )
        .unwrap();
        let tx = reply.unwrap();
        let TxFrame::GpCommand {
            command_id,
            payload,
        } = tx.frame
        else {
            panic!()
        };
        assert_eq!(command_id, server_cmd::PROXY_TABLE_RESPONSE);
        assert_eq!(&payload[..4], &[0x00, 1, 0, 1]);
        let (e, _) = ProxyEntry::decode(&payload[4..]).unwrap();
        assert_eq!(e.gpd_id, GpdId::SrcId(SRC));
    }

    #[test]
    fn tunneling_delay_follows_gp_1_1_1() {
        // A.3.6.3.1: Dmin_u / Dmin_b by RxAfterTx, 32 ms per Link quality
        // step below Excellent; RSSI does not enter the delay.
        for rssi in [0u8, 40, 59] {
            assert_eq!(
                tunneling_delay_ms(false, false, false, GppGpdLink(0xC0 | rssi)),
                5
            );
            assert_eq!(
                tunneling_delay_ms(false, false, false, GppGpdLink(0x80 | rssi)),
                37
            );
            assert_eq!(
                tunneling_delay_ms(false, false, false, GppGpdLink(0x40 | rssi)),
                69
            );
            assert_eq!(
                tunneling_delay_ms(false, false, false, GppGpdLink(rssi)),
                101
            );
            assert_eq!(
                tunneling_delay_ms(true, false, false, GppGpdLink(0xC0 | rssi)),
                32
            );
            assert_eq!(
                tunneling_delay_ms(true, false, false, GppGpdLink(rssi)),
                128
            );
        }
        assert_eq!(
            tunneling_delay_ms(false, true, false, GppGpdLink(0)),
            D_MIN_U_MS
        );
        assert_eq!(
            tunneling_delay_ms(true, true, false, GppGpdLink(0)),
            D_MIN_B_MS
        );
        assert_eq!(
            tunneling_delay_ms(true, false, true, GppGpdLink(0xC0)),
            D_MIN_B_MS + D_MAX_MS
        );
        // Every rxAfterTx forward starts after the GPD's receive window
        // opens at gpTxOffset.
        const { assert!(D_MIN_B_MS > GP_TX_OFFSET_US / 1000) };
    }

    #[cfg(feature = "proxy-full")]
    #[test]
    fn full_unicast_notification_retries_and_stops_on_matching_response() {
        let gpd_id = GpdId::SrcId(SRC);
        let sink_nwk = 0x4567;
        let mut proxy = P::new(ProxyConfig {
            counter_persist_stride: 1,
            ..ProxyConfig::default()
        });
        let mut entry = ProxyEntry::new(gpd_id);
        entry
            .unicast_sinks
            .push(UnicastSink {
                ieee: [1, 2, 3, 4, 5, 6, 7, 8],
                nwk: sink_nwk,
                full: true,
            })
            .unwrap();
        proxy.restore(entry).unwrap();
        let frame = parse(&[0x0C, 0x21, 0x43, 0x65, 0x87, cmd::TOGGLE], 9, None).unwrap();
        assert_eq!(
            proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0),
            GpdfOutcome::Notification
        );

        let first = proxy.poll(D_MIN_U_MS).unwrap();
        assert_eq!(
            first.dest,
            DestAddr::Unicast {
                nwk: sink_nwk,
                ieee: Some([1, 2, 3, 4, 5, 6, 7, 8]),
            }
        );
        assert_eq!(proxy.next_deadline(), Some(D_MIN_U_MS + 100));
        assert!(proxy.poll(D_MIN_U_MS + 99).is_none());
        let retry = proxy.poll(D_MIN_U_MS + 100).unwrap();
        assert_eq!(retry, first);
        assert_eq!(proxy.next_deadline(), Some(D_MIN_U_MS + 200));

        let response = NotificationResponse {
            gpd_id,
            first_to_forward: true,
            no_pairing: false,
            frame_counter: 9,
        };
        let mut payload = [0u8; 16];
        let len = response.encode(&mut payload).unwrap();
        let mut reply = None;
        proxy
            .on_client_command(
                sink_nwk + 1,
                client_cmd::NOTIFICATION_RESPONSE,
                &payload[..len],
                D_MIN_U_MS + 110,
                &mut reply,
            )
            .unwrap();
        assert_eq!(proxy.next_deadline(), Some(D_MIN_U_MS + 200));

        let stale_response = NotificationResponse {
            frame_counter: 8,
            ..response
        };
        let stale_len = stale_response.encode(&mut payload).unwrap();
        proxy
            .on_client_command(
                sink_nwk,
                client_cmd::NOTIFICATION_RESPONSE,
                &payload[..stale_len],
                D_MIN_U_MS + 115,
                &mut reply,
            )
            .unwrap();
        assert_eq!(proxy.next_deadline(), Some(D_MIN_U_MS + 200));

        let len = response.encode(&mut payload).unwrap();
        proxy
            .on_client_command(
                sink_nwk,
                client_cmd::NOTIFICATION_RESPONSE,
                &payload[..len],
                D_MIN_U_MS + 120,
                &mut reply,
            )
            .unwrap();
        assert_eq!(proxy.next_deadline(), None);
        assert!(proxy.poll(D_MIN_U_MS + 500).is_none());
    }

    #[cfg(feature = "proxy-full")]
    #[test]
    fn full_unicast_retry_count_is_bounded() {
        let gpd_id = GpdId::SrcId(SRC);
        let mut proxy = P::new(ProxyConfig {
            notification_retry_number: 1,
            ..ProxyConfig::default()
        });
        let mut entry = ProxyEntry::new(gpd_id);
        entry
            .unicast_sinks
            .push(UnicastSink {
                ieee: [1, 2, 3, 4, 5, 6, 7, 8],
                nwk: 0x4567,
                full: true,
            })
            .unwrap();
        proxy.restore(entry).unwrap();
        let frame = parse(&[0x0C, 0x21, 0x43, 0x65, 0x87, cmd::TOGGLE], 9, None).unwrap();
        proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0);

        assert!(proxy.poll(D_MIN_U_MS).is_some());
        assert!(proxy.poll(D_MIN_U_MS + 100).is_some());
        assert_eq!(proxy.next_deadline(), None);
        assert!(proxy.poll(D_MIN_U_MS + 200).is_none());
    }

    #[cfg(feature = "proxy-full")]
    #[test]
    fn no_pairing_response_cancels_pending_full_unicast_retries() {
        let gpd_id = GpdId::SrcId(SRC);
        let mut proxy = P::new(ProxyConfig::default());
        let mut entry = ProxyEntry::new(gpd_id);
        entry
            .unicast_sinks
            .push(UnicastSink {
                ieee: [1, 2, 3, 4, 5, 6, 7, 8],
                nwk: 0x4567,
                full: true,
            })
            .unwrap();
        proxy.restore(entry).unwrap();
        let frame = parse(&[0x0C, 0x21, 0x43, 0x65, 0x87, cmd::TOGGLE], 9, None).unwrap();
        proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0);
        assert!(proxy.poll(D_MIN_U_MS).is_some());

        let response = NotificationResponse {
            gpd_id,
            first_to_forward: false,
            no_pairing: true,
            frame_counter: 2,
        };
        let mut payload = [0u8; 16];
        let len = response.encode(&mut payload).unwrap();
        let mut reply = None;
        proxy
            .on_client_command(
                0x4567,
                client_cmd::NOTIFICATION_RESPONSE,
                &payload[..len],
                D_MIN_U_MS,
                &mut reply,
            )
            .unwrap();

        assert_eq!(proxy.next_deadline(), None);
        assert!(proxy.poll(D_MIN_U_MS + 100).is_none());
    }

    #[cfg(feature = "proxy-full")]
    #[test]
    fn full_unicast_retry_tracks_sink_device_annce_address_update() {
        let gpd_id = GpdId::SrcId(SRC);
        let ieee = [1, 2, 3, 4, 5, 6, 7, 8];
        let mut proxy = P::new(ProxyConfig::default());
        let mut entry = ProxyEntry::new(gpd_id);
        entry
            .unicast_sinks
            .push(UnicastSink {
                ieee,
                nwk: 0x4567,
                full: true,
            })
            .unwrap();
        proxy.restore(entry).unwrap();
        let frame = parse(&[0x0C, 0x21, 0x43, 0x65, 0x87, cmd::TOGGLE], 9, None).unwrap();
        proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0);
        assert!(proxy.poll(D_MIN_U_MS).is_some());

        proxy.on_device_annce(0x6789, ieee, D_MIN_U_MS, 0);
        let retry = proxy.poll(D_MIN_U_MS + 100).unwrap();
        assert_eq!(
            retry.dest,
            DestAddr::Unicast {
                nwk: 0x6789,
                ieee: Some(ieee),
            }
        );
    }

    #[cfg(not(feature = "proxy-full"))]
    #[test]
    fn basic_proxy_rejects_ieee_addressed_gpdfs() {
        let ieee = [0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE];
        let frame = parse(&[0x8C, 0x02, 0x0B, cmd::TOGGLE], 7, Some(ieee)).unwrap();
        let mut proxy = P::new(ProxyConfig::default());
        assert_eq!(
            proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0),
            GpdfOutcome::Dropped(DropReason::UnsupportedApplicationId)
        );
    }

    #[cfg(feature = "proxy-full")]
    #[test]
    fn full_proxy_authenticates_and_forwards_protected_ieee_gpdfs() {
        let ieee = [0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE];
        let gpd = GpdId::Ieee {
            ieee,
            endpoint: 0x0B,
        };
        let mut proxy = P::new(ProxyConfig::default());
        let mut entry = ProxyEntry::new(gpd);
        entry.security_level = SecurityLevel::Encrypted;
        entry.key_type = KeyType::GpdGroupKey;
        entry.key = Some(KEY_C0);
        entry.frame_counter = 1;
        entry.persisted = Persisted::at(1, false);
        entry.derived_group = true;
        proxy.restore(entry).unwrap();

        let frame_counter = 100;
        let header = [
            0x8C,
            0x02 | ((SecurityLevel::Encrypted as u8) << 3),
            0x0B,
            frame_counter as u8,
            (frame_counter >> 8) as u8,
            (frame_counter >> 16) as u8,
            (frame_counter >> 24) as u8,
        ];
        let mut protected = [0u8; 16];
        let protected_len = security::seal(
            &mut SoftwareAesProvider,
            &KEY_C0,
            &security::SealContext {
                gpd,
                frame_counter,
                level: SecurityLevel::Encrypted,
                direction: Direction::FromGpd,
            },
            &header,
            &[cmd::TOGGLE],
            &mut protected,
        )
        .unwrap();
        let mut msdu = heapless::Vec::<u8, 32>::new();
        msdu.extend_from_slice(&header).unwrap();
        msdu.extend_from_slice(&protected[..protected_len]).unwrap();

        let mut forged = msdu.clone();
        *forged.last_mut().unwrap() ^= 1;
        let forged_frame = parse(&forged, 7, Some(ieee)).unwrap();
        assert_eq!(
            proxy.on_gpdf(&mut SoftwareAesProvider, &forged_frame, GppGpdLink(0xC0), 0),
            GpdfOutcome::Dropped(DropReason::AuthFailed)
        );

        let frame = parse(&msdu, 7, Some(ieee)).unwrap();

        assert_eq!(
            proxy.on_gpdf(&mut SoftwareAesProvider, &frame, GppGpdLink(0xC0), 0),
            GpdfOutcome::Notification
        );
        let tx = proxy.poll(D_MIN_U_MS).unwrap();
        let TxFrame::GpCommand { payload, .. } = tx.frame else {
            panic!()
        };
        assert_eq!(Notification::decode(&payload).unwrap().gpd_id, gpd);
    }

    #[cfg(feature = "proxy-bidirectional")]
    mod bidirectional {
        use super::*;
        use crate::frame::{FrameType, GpdfParams, parse_mac};
        use crate::security::{self, Direction};

        const CHANNEL: u8 = 25;

        fn bidi_proxy(fc: u32) -> P {
            let mut p = paired_proxy(fc);
            p.set_bidirectional_capable(true);
            p.set_operational_channel(CHANNEL);
            p
        }

        fn response(
            p: &mut P,
            gpd: GpdId,
            temp_master: u16,
            channel: u8,
            command_id: u8,
            payload: &[u8],
            now_ms: u32,
        ) -> Result<()> {
            let r = Response {
                gpd_id: gpd,
                transmit_on_endpoint_match: false,
                temp_master_short: temp_master,
                temp_master_tx_channel: channel - 11,
                command_id,
                payload,
            };
            let mut b = [0u8; 64];
            let n = r.encode(&mut b).unwrap();
            let mut reply = None;
            p.on_client_command(0x0000, client_cmd::RESPONSE, &b[..n], now_ms, &mut reply)
                .map(|_| ())
        }

        /// GPD → GPP frame (MAC header included, no FCS).
        fn uplink(
            src: Option<u32>,
            key: Option<&AesKey>,
            fc: u32,
            rx_after_tx: bool,
            command_id: u8,
            payload: &[u8],
        ) -> heapless::Vec<u8, 64> {
            let params = GpdfParams {
                frame_type: if src.is_some() {
                    FrameType::Data
                } else {
                    FrameType::Maintenance
                },
                auto_commissioning: false,
                src_id: src,
                security_level: if key.is_some() {
                    SecurityLevel::Encrypted
                } else {
                    SecurityLevel::None
                },
                individual_key: false,
                rx_after_tx,
                to_gpd: false,
                frame_counter: fc,
            };
            let mut out = [0u8; 64];
            let n = security::build_gpdf(
                &mut SoftwareAesProvider,
                key,
                &params,
                fc as u8,
                command_id,
                payload,
                &mut out,
            )
            .unwrap();
            heapless::Vec::from_slice(&out[..n]).unwrap()
        }

        fn gpdf(raw: &[u8]) -> Gpdf<'_> {
            let mac = parse_mac(raw).unwrap();
            parse(&raw[mac.payload_offset..], mac.seq, None).unwrap()
        }

        fn take(p: &mut P, raw: &[u8], now_ms: u32) -> Option<heapless::Vec<u8, 64>> {
            let mut out = [0u8; 64];
            let n =
                p.take_downlink(&mut SoftwareAesProvider, &gpdf(raw), now_ms, 0x42, &mut out)?;
            Some(heapless::Vec::from_slice(&out[..n]).unwrap())
        }

        #[test]
        fn functionality_and_notification_follow_capability() {
            let mut p = paired_proxy(1);
            let mut out = [0u8; 4];
            p.read_attribute(attr::GPP_FUNCTIONALITY, &mut out).unwrap();
            assert_eq!(u32::from_le_bytes(out) & functionality::BIDIRECTIONAL, 0);
            // A unidirectional proxy has no gpTxQueue room for anyone.
            let raw = uplink(Some(SRC), Some(&KEY_C0), 2, true, cmd::TOGGLE, &[]);
            p.on_gpdf(&mut SoftwareAesProvider, &gpdf(&raw), GppGpdLink(0), 0);
            let tx = (0..1000).find_map(|t| p.poll(t)).unwrap();
            let TxFrame::GpCommand { payload, .. } = &tx.frame else {
                panic!()
            };
            let n = Notification::decode(payload).unwrap();
            assert!(n.rx_after_tx && n.tx_queue_full && !n.bidirectional_cap);

            p.set_bidirectional_capable(true);
            p.read_attribute(attr::GPP_FUNCTIONALITY, &mut out).unwrap();
            assert_ne!(u32::from_le_bytes(out) & functionality::BIDIRECTIONAL, 0);
            let raw = uplink(Some(SRC), Some(&KEY_C0), 3, true, cmd::TOGGLE, &[]);
            p.on_gpdf(&mut SoftwareAesProvider, &gpdf(&raw), GppGpdLink(0), 2000);
            let tx = (2000..3000).find_map(|t| p.poll(t)).unwrap();
            let TxFrame::GpCommand { payload, .. } = &tx.frame else {
                panic!()
            };
            let n = Notification::decode(payload).unwrap();
            assert!(n.rx_after_tx && !n.tx_queue_full && n.bidirectional_cap);
        }

        #[test]
        fn unsupported_temp_master_appointments_fail_explicitly() {
            let gpd = GpdId::SrcId(SRC);
            let mut p = paired_proxy(1);
            assert_eq!(
                response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0),
                Err(Error::Unsupported)
            );
            p.set_bidirectional_capable(true);
            // No operational channel known yet.
            assert_eq!(
                response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0),
                Err(Error::Unsupported)
            );
            p.set_operational_channel(CHANNEL);
            // Delivery on another channel needs a channel switch (proxy-full).
            assert_eq!(
                response(&mut p, gpd, 0x1234, 15, 0xF0, &[0x98], 0),
                Err(Error::Unsupported)
            );
            assert_eq!(
                response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0),
                Ok(())
            );
        }

        #[test]
        fn protected_trigger_gets_sealed_reply_with_trigger_counter() {
            let mut p = bidi_proxy(1);
            let gpd = GpdId::SrcId(SRC);
            response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0).unwrap();
            assert!(p.entries()[0].first_to_forward);

            // Without rxAfterTx the GPD is not listening.
            let plain = uplink(Some(SRC), Some(&KEY_C0), 2, false, cmd::TOGGLE, &[]);
            assert!(take(&mut p, &plain, 10).is_none());
            // A forged MIC does not release the queued GPDF.
            let mut forged = uplink(Some(SRC), Some(&KEY_C0), 3, true, cmd::TOGGLE, &[]);
            let last = forged.len() - 1;
            forged[last] ^= 1;
            assert!(take(&mut p, &forged, 10).is_none());
            // A stale frame counter neither.
            let stale = uplink(Some(SRC), Some(&KEY_C0), 1, true, cmd::TOGGLE, &[]);
            assert!(take(&mut p, &stale, 10).is_none());

            let trigger = uplink(Some(SRC), Some(&KEY_C0), 7, true, cmd::TOGGLE, &[]);
            let down = take(&mut p, &trigger, 20).unwrap();
            assert_eq!(&down[..7], &[0x01, 0x08, 0x42, 0xFF, 0xFF, 0xFF, 0xFF]);
            let f = gpdf(&down);
            assert_eq!(f.header.frame_type, FrameType::Data);
            assert!(f.header.to_gpd && !f.header.rx_after_tx);
            assert_eq!(f.header.gpd_id, Some(gpd));
            assert_eq!(f.header.security_level, SecurityLevel::Encrypted);
            assert_eq!(f.header.frame_counter, 7);
            let clear =
                security::open(&mut SoftwareAesProvider, &KEY_C0, &f, Direction::ToGpd).unwrap();
            assert_eq!(&clear[..], &[0xF0, 0x98]);
            // Sent once; the trigger is still forwarded to the sinks.
            assert!(take(&mut p, &trigger, 20).is_none());
            assert_eq!(
                p.on_gpdf(&mut SoftwareAesProvider, &gpdf(&trigger), GppGpdLink(0), 20),
                GpdfOutcome::Notification
            );
        }

        /// The frame a radio arms is byte for byte the reply the task would
        /// build for an unprotected trigger; it stays queued until the
        /// radio reports it sent, and expiry or a Maintenance-only queue
        /// arms nothing.
        #[test]
        fn radio_downlink_matches_the_task_reply_to_an_unprotected_trigger() {
            let src = 0x6D6B_F300;
            let gpd = GpdId::SrcId(src);
            let radio = |p: &mut P, now_ms: u32| {
                let mut out = [0u8; 64];
                p.radio_downlink(&mut SoftwareAesProvider, now_ms, 0x42, &mut out)
                    .map(|(src, n)| (src, heapless::Vec::<u8, 64>::from_slice(&out[..n]).unwrap()))
            };
            let mut p = bidi_proxy(1);
            assert!(radio(&mut p, 0).is_none());
            // A Channel Configuration (Maintenance) is never armed.
            response(&mut p, GpdId::SrcId(0), 0x1234, CHANNEL, 0xF3, &[0x1F], 0).unwrap();
            assert!(radio(&mut p, 0).is_none());
            response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0).unwrap();
            let (armed_src, armed) = radio(&mut p, 5).unwrap();
            assert_eq!(armed_src, src);
            // Still queued: the task builds the same frame.
            let trigger = uplink(Some(src), None, 0, true, cmd::COMMISSIONING, &[0x02]);
            let mut q = bidi_proxy(1);
            response(&mut q, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0).unwrap();
            assert_eq!(take(&mut q, &trigger, 5).unwrap(), armed);
            // Sent by the radio: gone, exactly once.
            assert!(p.radio_downlink_sent(src));
            assert!(!p.radio_downlink_sent(src));
            assert!(take(&mut p, &trigger, 5).is_none());
            assert!(radio(&mut p, 5).is_none());
            // An expired entry is not armed.
            response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 10).unwrap();
            assert!(radio(&mut p, 10).is_some());
            let lifetime = p.config().tx_queue_lifetime_ms;
            assert!(radio(&mut p, 10 + lifetime).is_none());
        }

        #[test]
        fn unprotected_commissioning_gets_clear_reply() {
            let mut p = bidi_proxy(1);
            let gpd = GpdId::SrcId(0x6D6B_F300);
            response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0).unwrap();
            let trigger = uplink(
                Some(0x6D6B_F300),
                None,
                0,
                true,
                cmd::COMMISSIONING,
                &[0x02],
            );
            let down = take(&mut p, &trigger, 5).unwrap();
            let f = gpdf(&down);
            assert!(f.header.to_gpd);
            assert_eq!(f.header.security_level, SecurityLevel::None);
            assert_eq!(f.header.gpd_id, Some(gpd));
            assert_eq!(f.payload, &[0xF0, 0x98]);
        }

        #[test]
        fn channel_request_gets_maintenance_channel_configuration() {
            let mut p = bidi_proxy(1);
            // zigpy: GP Response for GPD SrcID 0, transmitted on the
            // requested channel (here the operational one).
            response(&mut p, GpdId::SrcId(0), 0x1234, CHANNEL, 0xF3, &[0x1E], 0).unwrap();
            let req = uplink(None, None, 0, false, cmd::CHANNEL_REQUEST, &[0xEE]);
            let down = take(&mut p, &req, 5).unwrap();
            assert_eq!(&down[7..], &[0x0D, 0xF3, 0x1E]);
        }

        #[test]
        fn queue_replaces_fills_and_expires() {
            let mut p = bidi_proxy(1);
            for i in 0..GP_TX_QUEUE_LEN as u32 {
                response(
                    &mut p,
                    GpdId::SrcId(0x100 + i),
                    0x1234,
                    CHANNEL,
                    0xF0,
                    &[0],
                    0,
                )
                .unwrap();
            }
            // ENTRY_REPLACED for a GPD already queued.
            response(&mut p, GpdId::SrcId(0x100), 0x1234, CHANNEL, 0xF0, &[1], 0).unwrap();
            assert_eq!(
                response(&mut p, GpdId::SrcId(0x200), 0x1234, CHANNEL, 0xF0, &[0], 0),
                Err(Error::BufferFull)
            );
            let t = uplink(Some(0x100), None, 0, true, cmd::COMMISSIONING, &[0x02]);
            let down = take(&mut p, &t, 1).unwrap();
            assert_eq!(gpdf(&down).payload, &[0xF0, 1]);
            // Lifetime elapsed: queued GPDFs are dropped, room again.
            let late = DEFAULT_TX_QUEUE_LIFETIME_MS;
            let t = uplink(Some(0x101), None, 0, true, cmd::COMMISSIONING, &[0x02]);
            assert!(take(&mut p, &t, late).is_none());
            response(
                &mut p,
                GpdId::SrcId(0x200),
                0x1234,
                CHANNEL,
                0xF0,
                &[0],
                late,
            )
            .unwrap();
        }

        #[cfg(feature = "proxy-full")]
        fn commissioning(p: &mut P, now_ms: u32) {
            let mut reply = None;
            p.on_client_command(
                0,
                client_cmd::PROXY_COMMISSIONING_MODE,
                &zha_pcm(true),
                now_ms,
                &mut reply,
            )
            .unwrap();
        }

        #[cfg(feature = "proxy-full")]
        #[test]
        fn channel_configuration_is_delivered_on_the_gpd_transmit_channel() {
            const TX_CHANNEL: u8 = 15;
            let mut p = bidi_proxy(1);
            commissioning(&mut p, 0);
            // Only a Maintenance Channel Configuration may move the radio.
            assert_eq!(
                response(
                    &mut p,
                    GpdId::SrcId(SRC),
                    0x1234,
                    TX_CHANNEL,
                    0xF3,
                    &[0x1E],
                    0
                ),
                Err(Error::Unsupported)
            );
            assert_eq!(p.transmit_channel(0), None);
            response(
                &mut p,
                GpdId::SrcId(0),
                0x1234,
                TX_CHANNEL,
                0xF3,
                &[0x1E],
                0,
            )
            .unwrap();
            assert_eq!(p.transmit_channel(0), Some(TX_CHANNEL));
            // One channel at a time.
            assert_eq!(
                response(&mut p, GpdId::SrcId(0), 0x1234, 20, 0xF3, &[0x1E], 1),
                Err(Error::Unsupported)
            );
            assert_eq!(p.next_deadline(), Some(CHANNEL_DELIVERY_TIMEOUT_MS));

            // Off channel: other GPDFs are neither answered nor tunnelled,
            // and network transmissions wait.
            let data = uplink(Some(SRC), Some(&KEY_C0), 2, true, cmd::TOGGLE, &[]);
            assert!(take(&mut p, &data, 10).is_none());
            assert_eq!(
                p.on_gpdf(&mut SoftwareAesProvider, &gpdf(&data), GppGpdLink(0), 10),
                GpdfOutcome::Dropped(DropReason::OffChannel)
            );
            assert!(p.poll(10).is_none());

            let req = uplink(None, None, 0, false, cmd::CHANNEL_REQUEST, &[0xEE]);
            let down = take(&mut p, &req, 20).unwrap();
            assert_eq!(&down[7..], &[0x0D, 0xF3, 0x1E]);
            assert_eq!(p.transmit_channel(20), None);
            // The releasing Channel Request is not tunnelled back to the sink.
            assert_eq!(
                p.on_gpdf(&mut SoftwareAesProvider, &gpdf(&req), GppGpdLink(0), 20),
                GpdfOutcome::Dropped(DropReason::Duplicate)
            );
        }

        #[cfg(feature = "proxy-full")]
        #[test]
        fn undelivered_channel_configuration_times_out_back_to_operation() {
            let mut p = bidi_proxy(1);
            response(&mut p, GpdId::SrcId(0), 0x1234, 15, 0xF3, &[0x1E], 0).unwrap();
            let end = CHANNEL_DELIVERY_TIMEOUT_MS;
            assert_eq!(p.transmit_channel(end - 1), Some(15));
            assert_eq!(p.transmit_channel(end), None);
            assert!(p.poll(end).is_none());
            assert_eq!(p.next_deadline(), None);
            // The undelivered frame is gone; a later Channel Request on the
            // operational channel gets nothing.
            let req = uplink(None, None, 0, false, cmd::CHANNEL_REQUEST, &[0xEE]);
            assert!(take(&mut p, &req, end + 1).is_none());
            // Normal tunnelling resumes.
            let data = uplink(Some(SRC), Some(&KEY_C0), 2, false, cmd::TOGGLE, &[]);
            assert_eq!(
                p.on_gpdf(
                    &mut SoftwareAesProvider,
                    &gpdf(&data),
                    GppGpdLink(0),
                    end + 1
                ),
                GpdfOutcome::Notification
            );
        }

        #[cfg(feature = "proxy-full")]
        #[test]
        fn other_temp_master_ends_our_channel_delivery() {
            let mut p = bidi_proxy(1);
            response(&mut p, GpdId::SrcId(0), 0x1234, 15, 0xF3, &[0x1E], 0).unwrap();
            response(&mut p, GpdId::SrcId(0), 0x5678, 15, 0xF3, &[0x1E], 1).unwrap();
            assert_eq!(p.transmit_channel(1), None);
        }

        #[test]
        fn response_for_other_temp_master_drops_our_entry() {
            let mut p = bidi_proxy(1);
            let gpd = GpdId::SrcId(SRC);
            response(&mut p, gpd, 0x1234, CHANNEL, 0xF0, &[0x98], 0).unwrap();
            assert!(p.entries()[0].first_to_forward);
            response(&mut p, gpd, 0x5678, CHANNEL, 0xF0, &[0x98], 1).unwrap();
            assert!(!p.entries()[0].first_to_forward);
            let trigger = uplink(Some(SRC), Some(&KEY_C0), 7, true, cmd::TOGGLE, &[]);
            assert!(take(&mut p, &trigger, 2).is_none());
        }
    }
}

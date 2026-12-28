//! NWK neighbor table.
//!
//! Tracks all known neighbors (parents, children, siblings) with
//! their addresses, relationship, LQI, and aging information.

use crate::frames::{ED_TIMEOUT_ENUM_DEFAULT, ed_timeout_enum_to_seconds};
use zigbee_types::*;

/// Maximum number of neighbors we track
#[cfg(feature = "router")]
pub const MAX_NEIGHBORS: usize = crate::ncp_capacity_tier(32, 96, 64);
#[cfg(not(feature = "router"))]
pub const MAX_NEIGHBORS: usize = 8;

/// Relationship with a neighbor
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Relationship {
    /// Our parent (coordinator or router we joined through)
    Parent,
    /// Our child (device that joined through us)
    Child,
    /// Sibling (same parent, used for routing)
    Sibling,
    /// Previous child, kept until its departure is reported
    /// ([`ChildTxn::Left`]). It is no neighbor any more: it has no address,
    /// and no lookup or iteration but [`NeighborTable::departed`] sees it.
    PreviousChild,
    /// Unauthenticated child (joined but not yet authenticated)
    UnauthenticatedChild,
}

/// What a parent still has to do for one child. At most one thing at a time;
/// it is part of the child's entry, is stored with it in the child journal,
/// and ends with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ChildTxn {
    #[default]
    None,
    /// The address is in conflict: tell the child its new one. It has that
    /// address once it is heard there; until then it is at one of the two.
    Move { new: ShortAddress, told: Told },
    /// Ask it to leave, then evict it. `report`: its end is a departure the
    /// Trust Center has to hear of (a remove-children Leave of the parent).
    Remove { attempts: u8, report: bool },
    /// It left; `short` was its address, which no other child gets until the
    /// departure is reported. The entry is a [`Relationship::PreviousChild`],
    /// or the device is back and not admitted for good yet. `offered`: the
    /// local Trust Center was told, and has not stored it yet.
    Left { short: ShortAddress, offered: bool },
}

/// How far a child is told its new address ([`ChildTxn::Move`]). Volatile: a
/// parent that has restarted does not know, and tells the child again.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Told(u8);

impl Told {
    /// Responses the child took and stayed, before it is asked to rejoin.
    pub const RESPONSES: u8 = 3;

    const TAKEN: u8 = 0x07;
    /// The child may be at its new address.
    const SENT: u8 = 0x08;
    /// A child that listens is not told again before it is heard at its old
    /// address.
    const SILENT: u8 = 0x10;
    /// Seconds left for the child to move. Polls of the same burst do not
    /// count as "it stayed".
    const PAUSE: u8 = 0xE0;
    #[cfg(feature = "router")]
    const PAUSE_ONE: u8 = 0x20;

    /// After a restart of the parent.
    pub const RESTORED: Self = Self(Self::SENT);

    /// Messages the child took: the responses, then the Leave.
    pub fn taken(self) -> u8 {
        self.0 & Self::TAKEN
    }

    pub fn may_have_moved(self) -> bool {
        self.0 & Self::SENT != 0
    }

    pub fn is_silent(self) -> bool {
        self.0 & Self::SILENT != 0
    }

    pub fn is_paused(self) -> bool {
        self.0 & Self::PAUSE != 0
    }

    /// The child was sent a message. An ACK says that it took it, not that it
    /// has moved; without an ACK it may have, too.
    #[must_use]
    fn sent(self, acknowledged: bool) -> Self {
        let taken = (self.taken() + u8::from(acknowledged)).min(Self::TAKEN);
        Self(taken | Self::SENT | Self::SILENT | Self::PAUSE)
    }

    /// The child was heard at its old address. A poll does not say who polls,
    /// so it is told again, but its new address is not given up for that
    /// (`proved`: an authenticated frame).
    #[cfg(feature = "router")]
    #[must_use]
    fn stayed(self, proved: bool) -> Self {
        if self.is_paused() {
            self
        } else if proved {
            Self(self.taken())
        } else {
            Self(self.0 & !Self::SILENT)
        }
    }

    #[cfg(feature = "router")]
    fn age(&mut self) {
        if self.is_paused() {
            self.0 -= Self::PAUSE_ONE;
        }
    }
}

/// Device type of a neighbor
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NeighborDeviceType {
    Coordinator,
    Router,
    EndDevice,
    Unknown,
}

/// A single neighbor entry
#[derive(Debug, Clone)]
pub struct NeighborEntry {
    /// Extended IEEE address
    pub ieee_address: IeeeAddress,
    /// Short network address
    pub network_address: ShortAddress,
    /// Device type
    pub device_type: NeighborDeviceType,
    /// Rx on when idle (false = sleepy end device)
    pub rx_on_when_idle: bool,
    /// Security-capable bit supplied by the device during admission.
    pub security_capable: bool,
    /// Relationship to us
    pub relationship: Relationship,
    /// Link Quality Indicator (rolling average)
    pub lqi: u8,
    /// Incoming cost (1-7) — this device's own estimate of the cost of the
    /// link *from* this neighbor, derived from [`Self::lqi`] (R22 §3.6.3.1).
    ///
    /// This is the value advertised in the incoming-cost field of a Link
    /// Status entry naming this neighbor (R22 §3.4.8.3.2).
    pub incoming_cost: u8,
    /// Outgoing cost (0-7) — the cost of the link *to* this neighbor, as
    /// measured by the neighbor itself (R22 §3.6.1.5).
    ///
    /// Only ever written from a received Link Status command that names this
    /// device, or reset to `0` by router aging. `0` means "no Link Status
    /// listing this device has been received", which R22 §3.6.3.5.2 treats as
    /// "this link may not be used for many-to-one or symmetric-link routing".
    pub outgoing_cost: u8,
    /// Number of `nwkLinkStatusPeriod` intervals since the last Link Status
    /// command frame was received from this neighbor (R22 §3.6.1.5), saturated
    /// at [`ROUTER_AGE_LIMIT`] + 1.
    ///
    /// Separate from [`Self::age`], which counts seconds and drives neighbor
    /// eviction ordering and provisional-child expiry.
    ///
    /// An end device sends no Link Status. For an end-device child this is the
    /// NWK sequence number of the last frame heard from it directly (0: none
    /// yet, a real 0 is kept as 1): see `NwkLayer::release_moved_child`.
    pub link_status_age: u8,
    /// Network depth of the neighbor
    pub depth: u8,
    /// Permit joining (for routers/coordinator)
    pub permit_joining: bool,
    /// Age counter — incremented on each aging tick, reset on frame receipt
    pub age: u16,
    /// R22 accepted End Device Timeout enumeration (0..=14) for an end-device
    /// child. Only meaningful when this entry is an authenticated end-device
    /// [`Relationship::Child`]; other entries leave it at the default.
    ///
    /// A child that never negotiates keeps [`ED_TIMEOUT_ENUM_DEFAULT`] (8), the
    /// value a R22 parent applies by default, so a missing negotiation can
    /// never grant a longer child lifetime than the parent actually intended.
    pub end_device_timeout: u8,
    /// R22 End Device Timeout deadline countdown, in whole seconds.
    ///
    /// Armed to `ed_timeout_enum_to_seconds(end_device_timeout)` when an
    /// end-device child becomes authenticated and reset on every keepalive the
    /// parent advertises (MAC Data Poll, End Device Timeout Request) plus valid
    /// secured traffic. Aged down each tick with saturating subtraction; when
    /// it reaches `0` the child is evicted. `u32` because enum 14 is
    /// ≈ 11 days (983040 s), which overflows the `u16` [`Self::age`] counter.
    /// `0` on a non-child / unauthenticated entry means "not armed" and is
    /// never aged.
    pub keepalive_remaining_secs: u32,
    /// Whether this child has proven liveness in the current power cycle.
    ///
    /// `true` for a child admitted or kept alive at runtime (association,
    /// rejoin, key proof, MAC poll, End Device Timeout Request, valid secured
    /// traffic); `false` for a child re-installed from durable persistence
    /// that has not yet been heard from. Used by Parent Announce so a router
    /// yields an unconfirmed restored child to whichever parent it actually
    /// keeps alive with, and defends a child it is actively parenting.
    pub keepalive_confirmed: bool,
    /// This end-device child still has to be named in a R22 Parent Announce
    /// (§2.4.3.1.12).
    ///
    /// Set for every end-device child when the `apsParentAnnounceTimer` first
    /// expires after a reboot ("construct the message"; the spec explicitly
    /// ignores Keepalive Received at that point), cleared as each child is
    /// packed into a broadcast chunk. A keepalive received *after* that
    /// construction also clears it, which is R22's "if the device must send
    /// multiple Parent_annce messages but receives a keepalive from an end
    /// device before it has sent the message, it shall not include that device
    /// in the message".
    ///
    /// Keeping the pending set as one bit per neighbour avoids a second
    /// 32×8-byte IEEE snapshot buffer in a router build, and gating it on the
    /// `router` feature keeps an end-device neighbour table exactly the size
    /// it was: only a parent ever sends a Parent Announce.
    #[cfg(feature = "router")]
    pub parent_annce_pending: bool,
    /// A router child admitted (or restored) by this parent that has not yet
    /// sent a Link Status covering this device.
    ///
    /// Its association or rejoin was a two-way MAC exchange, so it is a
    /// usable direct hop until its first Link Status reports the real link
    /// costs (R22 §3.6.3.4.2) or `nwkRouterAgeLimit` periods pass without one
    /// (§3.6.3.4.3). Cleared by that Link Status and by a MAC NoAck to it.
    #[cfg(feature = "router")]
    pub awaiting_link_status: bool,
    /// This parent sent a Route Record for this end-device child to a
    /// high-RAM concentrator since the last many-to-one Route Request it
    /// accepted.
    ///
    /// A high-RAM concentrator keeps the path, so one record per child and
    /// MTORR is enough, as the parent's own record (R22 §3.6.3.5.4); a
    /// record before every relayed frame of the child doubles its uplink
    /// airtime. Cleared by every accepted MTORR (CCB 1487) and by a new
    /// entry (association, rejoin), so a new path is recorded at once. A
    /// low-RAM concentrator keeps no path: its children's frames always get
    /// a record, whatever this says.
    #[cfg(feature = "router")]
    pub route_recorded: bool,
    /// What the parent still has to do for this child.
    #[cfg(feature = "router")]
    pub child_txn: ChildTxn,
    /// Whether this entry is occupied
    pub active: bool,
}

impl NeighborEntry {
    fn empty() -> Self {
        Self {
            ieee_address: [0; 8],
            network_address: ShortAddress(0xFFFF),
            device_type: NeighborDeviceType::Unknown,
            rx_on_when_idle: false,
            security_capable: false,
            relationship: Relationship::Sibling,
            lqi: 0,
            incoming_cost: link_cost_from_lqi(0),
            outgoing_cost: 0,
            link_status_age: 0,
            depth: 0,
            permit_joining: false,
            age: 0,
            end_device_timeout: ED_TIMEOUT_ENUM_DEFAULT,
            keepalive_remaining_secs: 0,
            keepalive_confirmed: false,
            #[cfg(feature = "router")]
            parent_annce_pending: false,
            #[cfg(feature = "router")]
            awaiting_link_status: false,
            #[cfg(feature = "router")]
            route_recorded: false,
            #[cfg(feature = "router")]
            child_txn: ChildTxn::None,
            active: false,
        }
    }

    /// Occupied by a device that is still a neighbor.
    fn is_here(&self) -> bool {
        self.active
            && !(cfg!(feature = "router") && self.relationship == Relationship::PreviousChild)
    }

    /// A child, authenticated or not. Only a parent has children.
    fn is_child(&self) -> bool {
        cfg!(feature = "router")
            && matches!(
                self.relationship,
                Relationship::Child | Relationship::UnauthenticatedChild
            )
    }

    /// What the parent still has to do for this child.
    #[cfg(feature = "router")]
    pub fn txn(&self) -> ChildTxn {
        self.child_txn
    }

    /// Only a parent has children.
    #[cfg(not(feature = "router"))]
    pub fn txn(&self) -> ChildTxn {
        ChildTxn::None
    }

    pub fn set_txn(&mut self, txn: ChildTxn) {
        #[cfg(feature = "router")]
        {
            self.child_txn = txn;
        }
        #[cfg(not(feature = "router"))]
        let _ = txn;
    }

    /// The child is authenticated: a departure not reported yet is obsolete.
    pub(crate) fn authenticated(&mut self) {
        self.relationship = Relationship::Child;
        if matches!(self.txn(), ChildTxn::Left { .. }) {
            self.set_txn(ChildTxn::None);
        }
    }

    /// End this entry. A departure that has to be reported stays.
    fn end(&mut self) {
        let short = match self.txn() {
            ChildTxn::Remove { report: true, .. } => self.network_address,
            ChildTxn::Left { short, .. } => short,
            _ => {
                self.active = false;
                return;
            }
        };
        self.relationship = Relationship::PreviousChild;
        self.network_address = ShortAddress(0xFFFF);
        self.age = 0;
        self.set_txn(ChildTxn::Left {
            short,
            offered: false,
        });
    }

    /// Create a minimal neighbor entry from a Device_annce.
    pub fn new_from_annce(nwk_addr: ShortAddress, ieee_addr: IeeeAddress) -> Self {
        let mut e = Self::empty();
        e.network_address = nwk_addr;
        e.ieee_address = ieee_addr;
        e.active = true;
        e
    }

    /// Calculate the incoming link cost from LQI (R22 §3.6.3.1).
    ///
    /// Only the *incoming* cost is a local measurement. The outgoing cost is
    /// the neighbor's own measurement and may only be written by Link Status
    /// receive processing (R22 §3.6.3.4.2) or cleared by router aging
    /// (§3.6.3.4.3).
    pub fn update_incoming_cost_from_lqi(&mut self) {
        self.incoming_cost = link_cost_from_lqi(self.lqi);
    }

    /// Fold a freshly received frame's LQI into the rolling average and
    /// refresh the incoming link cost.
    ///
    /// R22 §3.6.1.5 requires a neighbor table entry to be updated on every
    /// frame received from that neighbor; §3.6.3.1 requires the initial cost
    /// estimate to be based on *average* LQI rather than a single sample.
    pub fn observe_frame(&mut self, lqi: u8) {
        self.lqi = if self.lqi == 0 {
            lqi
        } else {
            (((self.lqi as u16) * 3 + lqi as u16) / 4) as u8
        };
        self.update_incoming_cost_from_lqi();
    }

    /// Whether this neighbor is a router or the coordinator, i.e. a device
    /// that participates in routing and exchanges Link Status frames.
    pub fn is_router(&self) -> bool {
        matches!(
            self.device_type,
            NeighborDeviceType::Router | NeighborDeviceType::Coordinator
        )
    }

    /// Whether a unicast addressed to this neighbor may be handed to it
    /// directly without further evidence (R22 §3.6.3.3, §3.6.3.4).
    ///
    /// * An end-device child is always one hop away: it can only be reached
    ///   through us.
    /// * A router child is confirmed by its association or rejoin (a two-way
    ///   MAC exchange) only until its first Link Status covering us arrives,
    ///   and only while that Link Status is not overdue (R22 §3.6.3.4.3).
    ///   After that it is judged like every other router neighbor, so a NoAck
    ///   penalty or a Link Status that omits us takes effect.
    /// * Any other neighbor needs a known cost in *both* directions below the
    ///   worst link cost 7: an outgoing cost reported in its Link Status
    ///   (`0` = it does not hear us, or never told us; R22 §3.6.3.4.2) and our
    ///   own LQI-based incoming cost (§3.6.3.1). Hearing a device — even a
    ///   coordinator that never ACKs us — does not make the link usable for
    ///   transmission (§3.6.3.4: links may be asymmetric).
    #[cfg(feature = "router")]
    pub fn is_confirmed_direct_hop(&self) -> bool {
        let bidirectional =
            (1..7).contains(&self.outgoing_cost) && (1..7).contains(&self.incoming_cost);
        match self.relationship {
            Relationship::Child | Relationship::UnauthenticatedChild if !self.is_router() => true,
            Relationship::Child | Relationship::UnauthenticatedChild => {
                bidirectional
                    || (self.awaiting_link_status && self.link_status_age <= ROUTER_AGE_LIMIT)
            }
            _ => bidirectional,
        }
    }

    /// A router child that has missed more than `nwkRouterAgeLimit` Link
    /// Status periods: R22 §3.6.3.4.3 lets its table entry be reused.
    #[cfg(feature = "router")]
    pub fn is_stale_router_child(&self) -> bool {
        self.relationship == Relationship::Child
            && self.is_router()
            && self.link_status_age > ROUTER_AGE_LIMIT
    }

    /// Whether a full table may overwrite this entry: anything outside an
    /// active parent/child authorization relationship, plus a stale router
    /// child.
    fn is_evictable(&self) -> bool {
        #[cfg(feature = "router")]
        if self.is_stale_router_child() {
            return true;
        }
        self.relationship == Relationship::Sibling
    }

    /// Order among evictable entries: the largest rank is overwritten first.
    ///
    /// A router build also evicts stale router children, but only after every
    /// non-child entry; within each class the longest-silent entry goes.
    #[cfg(feature = "router")]
    fn eviction_rank(&self) -> (bool, u16) {
        (self.relationship != Relationship::Child, self.age)
    }

    /// Order among evictable entries: the longest-silent entry goes first.
    #[cfg(not(feature = "router"))]
    fn eviction_rank(&self) -> u16 {
        self.age
    }

    /// Re-arm the R22 End Device Timeout deadline from the stored enumeration.
    ///
    /// Called when an end-device child is authenticated and on every keepalive
    /// it performs. Falls back to the default enumeration's window if the
    /// stored enumeration is somehow undefined, so an armed child always has a
    /// finite, positive deadline rather than an immediate eviction.
    pub fn refresh_end_device_timeout(&mut self) {
        self.keepalive_remaining_secs = ed_timeout_enum_to_seconds(self.end_device_timeout)
            .or_else(|| ed_timeout_enum_to_seconds(ED_TIMEOUT_ENUM_DEFAULT))
            .unwrap_or(1);
    }
}

/// Convert a received-frame LQI into the bounded Zigbee link cost used by
/// route discovery and by parent selection (R22 §3.6.3.1).
///
/// The result is always in `1..=7`; `1` is the best link and `7` the worst.
pub const fn link_cost_from_lqi(lqi: u8) -> u8 {
    match lqi {
        0..=50 => 7,
        51..=100 => 5,
        101..=150 => 3,
        151..=200 => 2,
        201..=255 => 1,
    }
}

/// `nwkLinkStatusPeriod` — seconds between Link Status command frames
/// (R22 Table 3-58 default `0x0f`).
pub const LINK_STATUS_PERIOD_SECS: u16 = 15;

/// `nwkRouterAgeLimit` — missed Link Status frames after which a router
/// neighbor's outgoing cost is discarded (R22 Table 3-58 default `3`).
pub const ROUTER_AGE_LIMIT: u8 = 3;

/// NWK neighbor table
pub struct NeighborTable {
    entries: [NeighborEntry; MAX_NEIGHBORS],
    count: usize,
}

impl NeighborTable {
    pub fn new() -> Self {
        Self {
            entries: core::array::from_fn(|_| NeighborEntry::empty()),
            count: 0,
        }
    }

    /// Construct an empty table in place, entry by entry, without a
    /// table-sized temporary on the stack (the layers are built in static
    /// storage at boot, see `NwkLayer::write_into`).
    ///
    /// # Safety
    /// `slot` must be valid for writes and properly aligned. Any previous
    /// value is overwritten without being dropped.
    #[inline(never)]
    pub unsafe fn write_empty(slot: *mut Self) {
        unsafe {
            let entries = core::ptr::addr_of_mut!((*slot).entries).cast::<NeighborEntry>();
            for index in 0..MAX_NEIGHBORS {
                entries.add(index).write(NeighborEntry::empty());
            }
            core::ptr::addr_of_mut!((*slot).count).write(0);
        }
    }

    /// Empty the table in place: the same state as [`Self::new`], without
    /// building a table-sized temporary (NLME-RESET and leave run deep in the
    /// tick's call chain).
    pub fn reset(&mut self) {
        // SAFETY: `self` is valid and aligned; the entries own no resources
        // (plain data), so overwriting them without a drop leaks nothing.
        unsafe { Self::write_empty(self) }
    }

    /// Find neighbor by short address.
    pub fn find_by_short(&self, addr: ShortAddress) -> Option<&NeighborEntry> {
        self.entries[..self.count]
            .iter()
            .find(|e| e.is_here() && e.network_address == addr)
    }

    /// Table slot of `addr`, which it keeps while it is a neighbor.
    #[cfg(feature = "router")]
    pub(crate) fn slot_of(&self, addr: ShortAddress) -> Option<usize> {
        self.entries
            .iter()
            .position(|e| e.is_here() && e.network_address == addr)
    }

    /// Every active neighbor with its table slot.
    #[cfg(feature = "router")]
    pub(crate) fn slots(&self) -> impl Iterator<Item = (usize, &NeighborEntry)> {
        self.entries.iter().enumerate().filter(|(_, e)| e.is_here())
    }

    /// Find neighbor by IEEE address.
    pub fn find_by_ieee(&self, addr: &IeeeAddress) -> Option<&NeighborEntry> {
        self.entries[..self.count]
            .iter()
            .find(|e| e.is_here() && e.ieee_address == *addr)
    }

    /// Find neighbor by IEEE address (mutable).
    pub fn find_by_ieee_mut(&mut self, addr: &IeeeAddress) -> Option<&mut NeighborEntry> {
        self.entries[..self.count]
            .iter_mut()
            .find(|e| e.is_here() && e.ieee_address == *addr)
    }

    /// Find neighbor by short address (mutable).
    pub fn find_by_short_mut(&mut self, addr: ShortAddress) -> Option<&mut NeighborEntry> {
        self.entries[..self.count]
            .iter_mut()
            .find(|e| e.is_here() && e.network_address == addr)
    }

    /// Get our parent entry.
    pub fn parent(&self) -> Option<&NeighborEntry> {
        self.entries[..self.count]
            .iter()
            .find(|e| e.active && e.relationship == Relationship::Parent)
    }

    /// Get all children.
    pub fn children(&self) -> impl Iterator<Item = &NeighborEntry> {
        self.entries[..self.count].iter().filter(|e| {
            e.active
                && matches!(
                    e.relationship,
                    Relationship::Child | Relationship::UnauthenticatedChild
                )
        })
    }

    /// Whether a child can be inserted without evicting a parent or a live
    /// child.
    pub fn has_child_slot(&self) -> bool {
        self.entries
            .iter()
            .any(|entry| !entry.is_here() || entry.is_evictable())
    }

    /// Add or update a neighbor entry. Returns Ok if added, Err if table full.
    #[allow(clippy::result_unit_err)]
    pub fn add_or_update(&mut self, entry: NeighborEntry) -> Result<(), ()> {
        // Both addresses are unique identifiers. Merge any stale entries that
        // match either one so IEEE and short-address lookups cannot disagree.
        // Of what the parent has to do for the child, a removal goes on, and
        // a departure until the child is here for good
        // ([`Self::child_returned`]).
        let mut entry = entry;
        let mut existing_index = None;
        for index in 0..self.count {
            let old = &mut self.entries[index];
            let same_device = old.active && old.ieee_address == entry.ieee_address;
            let matches = if !old.is_here() {
                same_device && entry.is_child()
            } else if !same_device && old.network_address == entry.network_address {
                old.end();
                !old.active
            } else {
                same_device
            };
            if !matches {
                continue;
            }
            if same_device
                && entry.is_child()
                && entry.txn() == ChildTxn::None
                && let txn @ (ChildTxn::Remove { .. } | ChildTxn::Left { .. }) = old.txn()
            {
                entry.set_txn(txn);
            }
            if existing_index.is_none() {
                existing_index = Some(index);
            } else {
                old.active = false;
            }
        }
        if let Some(index) = existing_index {
            self.entries[index] = entry;
            self.entries[index].active = true;
            return Ok(());
        }

        // Find empty slot
        if let Some(slot) = self.entries.iter_mut().find(|e| !e.active) {
            *slot = entry;
            slot.active = true;
            if self.count < MAX_NEIGHBORS {
                self.count += 1;
            }
            Ok(())
        } else {
            // Table full — evict only entries outside an active
            // parent/child authorization relationship, or a router child
            // that stopped sending Link Status (R22 §3.6.3.4.3), in
            // `eviction_rank` order.
            // A child also takes the place of a departure.
            let victim = self
                .entries
                .iter()
                .enumerate()
                .filter(|(_, e)| e.is_evictable())
                .max_by_key(|(_, e)| e.eviction_rank())
                .map(|(index, _)| index);
            let victim = match victim {
                None if entry.is_child() => self.oldest_departure(),
                victim => victim,
            };
            let Some(index) = victim else {
                return Err(());
            };
            self.entries[index] = entry;
            self.entries[index].active = true;
            Ok(())
        }
    }

    /// The departure to give up for a new child in a full table: one the Trust
    /// Center was already told of, or else the oldest.
    fn oldest_departure(&self) -> Option<usize> {
        let offered = |e: &NeighborEntry| matches!(e.txn(), ChildTxn::Left { offered: true, .. });
        let (index, entry) = self
            .entries
            .iter()
            .enumerate()
            .filter(|(_, e)| e.active && !e.is_here())
            .max_by_key(|(_, e)| (offered(e), e.age))?;
        if !offered(entry) {
            log::warn!(
                "[NWK] No room: the Trust Center is not told that {:02X?} left",
                entry.ieee_address
            );
        }
        Some(index)
    }

    /// Children that left and whose departure is not reported yet.
    pub fn departed(&self) -> impl Iterator<Item = &NeighborEntry> {
        self.entries.iter().filter(|e| e.active && !e.is_here())
    }

    fn departed_mut(&mut self, ieee_address: &IeeeAddress) -> Option<&mut NeighborEntry> {
        self.entries
            .iter_mut()
            .find(|e| e.active && !e.is_here() && e.ieee_address == *ieee_address)
    }

    /// Record that the child `ieee_address` left; `short` was its address.
    /// `false`: it is a child again, is recorded already, or has no place.
    pub fn note_departed(&mut self, ieee_address: IeeeAddress, short: ShortAddress) -> bool {
        if self
            .find_by_ieee(&ieee_address)
            .is_some_and(NeighborEntry::is_child)
            || self.departed().any(|e| e.ieee_address == ieee_address)
        {
            return false;
        }
        let place = self
            .entries
            .iter()
            .position(|e| !e.active)
            .or_else(|| self.entries.iter().position(NeighborEntry::is_evictable));
        let Some(index) = place else {
            log::warn!("[NWK] Table full: departure of {ieee_address:02X?} not recorded");
            return false;
        };
        let mut entry = NeighborEntry::new_from_annce(short, ieee_address);
        entry.device_type = NeighborDeviceType::EndDevice;
        entry.security_capable = true;
        entry.set_txn(ChildTxn::Left {
            short,
            offered: false,
        });
        entry.end();
        self.entries[index] = entry;
        self.count = self.count.max(index + 1);
        true
    }

    /// Whether a device other than `ieee_address` has `address`, or is about
    /// to get it, or left it and that is not reported yet. No child gets such
    /// an address: the journal could not tell the two apart.
    pub fn address_spoken_for(&self, address: ShortAddress, ieee_address: &IeeeAddress) -> bool {
        self.entries.iter().any(|e| {
            e.active
                && e.ieee_address != *ieee_address
                && (e.network_address == address
                    || match e.txn() {
                        ChildTxn::Move { new, .. } => new == address,
                        ChildTxn::Left { short, .. } => short == address,
                        _ => false,
                    })
        })
    }

    /// The authenticated child `ieee_address` is here for good: its departure
    /// not reported yet is obsolete. Until then the end of the entry is that
    /// departure again, and the journal has only the departure.
    pub fn child_returned(&mut self, ieee_address: &IeeeAddress) {
        if let Some(entry) = self
            .find_by_ieee_mut(ieee_address)
            .filter(|entry| entry.relationship == Relationship::Child)
        {
            entry.authenticated();
        }
    }

    /// The child `ieee_address` was heard at `address`, one of its two during
    /// an address change. `true`: it is the new one.
    #[cfg(feature = "router")]
    pub(crate) fn child_moved(
        &mut self,
        address: ShortAddress,
        ieee: &IeeeAddress,
        proved: bool,
    ) -> bool {
        if let Some(entry) = self.find_by_ieee_mut(ieee)
            && let ChildTxn::Move { new, told } = entry.txn()
        {
            if entry.network_address == address {
                let told = told.stayed(proved);
                entry.set_txn(ChildTxn::Move { new, told });
            }
            return new == address;
        }
        false
    }

    /// A frame of its address change goes to the child at `address`, or was
    /// acknowledged by it.
    pub fn child_told(&mut self, address: ShortAddress, acknowledged: bool) {
        if let Some(entry) = self.find_by_short_mut(address)
            && let ChildTxn::Move { new, told } = entry.txn()
        {
            let told = told.sent(acknowledged);
            entry.set_txn(ChildTxn::Move { new, told });
        }
    }

    /// Entries the child journal has to hold.
    pub fn journal_entries(&self) -> usize {
        self.entries
            .iter()
            .filter(|e| {
                e.active
                    && (e.relationship == Relationship::Child
                        || matches!(e.txn(), ChildTxn::Left { .. }))
            })
            .count()
    }

    /// Give up departures until a journal of `capacity` records holds the
    /// rest, in the order of a full table.
    pub fn limit_departures(&mut self, capacity: usize) {
        while self.journal_entries() > capacity {
            let Some(index) = self.oldest_departure() else {
                return;
            };
            self.entries[index].active = false;
        }
    }

    /// The departure of `ieee_address` is reported.
    pub fn forget_departed(&mut self, ieee_address: &IeeeAddress) -> bool {
        self.departed_mut(ieee_address)
            .map(|entry| entry.active = false)
            .is_some()
    }

    /// The local Trust Center was told that `ieee_address` left.
    pub fn note_departure_offered(&mut self, ieee_address: &IeeeAddress) {
        if let Some(entry) = self.departed_mut(ieee_address)
            && let ChildTxn::Left { short, .. } = entry.txn()
        {
            entry.set_txn(ChildTxn::Left {
                short,
                offered: true,
            });
        }
    }

    /// Drop every departure, for a network that is left.
    pub fn clear_departed(&mut self) {
        for entry in &mut self.entries {
            entry.active = entry.is_here();
        }
    }

    /// Remove a neighbor by short address.
    pub fn remove(&mut self, addr: ShortAddress) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.is_here() && e.network_address == addr)
        {
            entry.end();
        }
    }

    /// Age all entries. Called periodically to expire stale neighbors.
    pub fn age_tick(&mut self) {
        for entry in self.entries.iter_mut().filter(|e| e.active) {
            entry.age = entry.age.saturating_add(1);
            #[cfg(feature = "router")]
            if let ChildTxn::Move { told, .. } = &mut entry.child_txn {
                told.age();
            }
        }
    }

    /// Age router neighbors by one `nwkLinkStatusPeriod` (R22 §3.6.3.4.3).
    ///
    /// A router that fails to send [`ROUTER_AGE_LIMIT`] Link Status frames in
    /// a row has its outgoing cost discarded: the reverse-direction cost we
    /// hold for it is no longer evidence of a working link, so it must not
    /// keep feeding many-to-one or symmetric-link route decisions. End devices
    /// never issue Link Status frames and are therefore never aged this way.
    pub fn age_router_link_status(&mut self) {
        for entry in self
            .entries
            .iter_mut()
            .filter(|entry| entry.active && entry.is_router())
        {
            entry.link_status_age = entry
                .link_status_age
                .saturating_add(1)
                .min(ROUTER_AGE_LIMIT.saturating_add(1));
            if entry.link_status_age > ROUTER_AGE_LIMIT && entry.outgoing_cost != 0 {
                log::debug!(
                    "[NWK] Router neighbor 0x{:04X} stale after {} missed link status frames",
                    entry.network_address.0,
                    entry.link_status_age,
                );
                entry.outgoing_cost = 0;
            }
        }
    }

    /// Collect this device's router neighbors, sorted ascending by network
    /// address as R22 §3.4.8.3.2 requires of the link status list.
    ///
    /// The list is built by insertion rather than by sorting afterwards:
    /// `[T]::sort_unstable_by_key` instantiates the generic pattern-defeating
    /// quicksort, which costs several kilobytes of flash — far more than the
    /// whole link status path — for a list bounded by
    /// [`MAX_NEIGHBORS`] entries.
    pub fn router_link_status_entries(
        &self,
    ) -> heapless::Vec<crate::frames::LinkStatusEntry, MAX_NEIGHBORS> {
        let mut entries: heapless::Vec<crate::frames::LinkStatusEntry, MAX_NEIGHBORS> =
            heapless::Vec::new();
        for neighbor in self
            .iter()
            .filter(|neighbor| neighbor.is_router() && neighbor.network_address.0 < 0xFFF8)
        {
            let entry = crate::frames::LinkStatusEntry {
                address: neighbor.network_address,
                // R22 §3.4.8.3.2: our own estimate of the link from them, and
                // the outgoing cost field straight out of the neighbor table.
                incoming_cost: neighbor.incoming_cost.clamp(1, 7),
                outgoing_cost: neighbor.outgoing_cost,
            };
            let position = entries
                .iter()
                .position(|existing| existing.address.0 > entry.address.0)
                .unwrap_or(entries.len());
            if entries.push(entry).is_err() {
                break;
            }
            // Shift the tail up by one to open `position`.
            let mut index = entries.len() - 1;
            while index > position {
                entries.swap(index, index - 1);
                index -= 1;
            }
        }
        entries
    }

    /// Remove provisional children that did not prove network-key possession.
    pub fn expire_unauthenticated(
        &mut self,
        max_age: u16,
    ) -> heapless::Vec<ShortAddress, MAX_NEIGHBORS> {
        let mut expired = heapless::Vec::new();
        for entry in self.entries.iter_mut().filter(|entry| {
            entry.active
                && entry.relationship == Relationship::UnauthenticatedChild
                && entry.age >= max_age
        }) {
            let _ = expired.push(entry.network_address);
            entry.end();
        }
        expired
    }

    /// Number of neighbors.
    pub fn len(&self) -> usize {
        self.iter().count()
    }

    /// Whether every place is taken, by a neighbor or an unreported departure.
    pub fn is_full(&self) -> bool {
        self.entries.iter().all(|e| e.active)
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Iterate all active neighbors.
    pub fn iter(&self) -> impl Iterator<Item = &NeighborEntry> {
        self.entries.iter().filter(|e| e.is_here())
    }

    /// Iterate all active neighbors (mutable).
    pub fn iter_mut_all(&mut self) -> impl Iterator<Item = &mut NeighborEntry> {
        self.entries.iter_mut().filter(|e| e.is_here())
    }
}

impl Default for NeighborTable {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(all(test, feature = "router"))]
mod tests {
    use super::*;

    fn entry(index: usize, relationship: Relationship) -> NeighborEntry {
        let mut entry =
            NeighborEntry::new_from_annce(ShortAddress((index + 1) as u16), [(index + 1) as u8; 8]);
        entry.relationship = relationship;
        entry.age = index as u16;
        entry
    }

    #[test]
    fn in_place_construction_and_reset_match_new() {
        use std::format;
        let fresh = format!("{:?}", NeighborTable::new().entries);
        let mut storage = std::boxed::Box::new(core::mem::MaybeUninit::<NeighborTable>::uninit());
        // Poisoned storage: a field `write_empty` skipped would keep 0xA5.
        let table = unsafe {
            core::ptr::write_bytes(
                storage.as_mut_ptr().cast::<u8>(),
                0xA5,
                core::mem::size_of::<NeighborTable>(),
            );
            NeighborTable::write_empty(storage.as_mut_ptr());
            storage.assume_init_mut()
        };
        assert_eq!(format!("{:?}", table.entries), fresh);
        assert!(table.is_empty());

        for index in 0..4 {
            table
                .add_or_update(entry(index, Relationship::Child))
                .unwrap();
        }
        assert_eq!(table.len(), 4);
        table.reset();
        assert_eq!(format!("{:?}", table.entries), fresh);
        assert!(table.is_empty());
    }

    #[test]
    fn provisional_child_is_not_evicted_from_a_full_table() {
        let mut table = NeighborTable::new();
        table
            .add_or_update(entry(0, Relationship::UnauthenticatedChild))
            .unwrap();
        for index in 1..MAX_NEIGHBORS {
            table
                .add_or_update(entry(index, Relationship::Child))
                .unwrap();
        }

        assert!(
            table
                .add_or_update(entry(MAX_NEIGHBORS, Relationship::Sibling))
                .is_err()
        );
        assert_eq!(
            table.find_by_short(ShortAddress(1)).unwrap().relationship,
            Relationship::UnauthenticatedChild
        );
    }

    #[test]
    fn ieee_address_update_reuses_the_existing_neighbor_slot() {
        let mut table = NeighborTable::new();
        let announced = entry(0, Relationship::Sibling);
        let ieee = announced.ieee_address;
        table.add_or_update(announced).unwrap();

        let mut child = entry(1, Relationship::UnauthenticatedChild);
        child.ieee_address = ieee;
        table.add_or_update(child).unwrap();

        assert_eq!(table.len(), 1);
        assert!(table.find_by_short(ShortAddress(1)).is_none());
        let found = table.find_by_ieee(&ieee).unwrap();
        assert_eq!(found.network_address, ShortAddress(2));
        assert_eq!(found.relationship, Relationship::UnauthenticatedChild);
    }

    /// A child with `seed` left; `age` seconds ago.
    fn departed(table: &mut NeighborTable, seed: u8, age: u16) {
        assert!(table.note_departed([seed; 8], ShortAddress(u16::from(seed))));
        table.departed_mut(&[seed; 8]).unwrap().age = age;
    }

    #[test]
    fn a_departed_child_is_no_neighbor_and_its_address_is_free() {
        let mut table = NeighborTable::new();
        let mut child = entry(0, Relationship::Child);
        child.set_txn(ChildTxn::Remove {
            attempts: 1,
            report: true,
        });
        table.add_or_update(child).unwrap();
        table.remove(ShortAddress(1));

        assert!(table.find_by_ieee(&[1; 8]).is_none());
        assert!(table.find_by_ieee_mut(&[1; 8]).is_none());
        for address in [ShortAddress(1), ShortAddress(0xFFFF)] {
            assert!(table.find_by_short(address).is_none());
            assert!(table.find_by_short_mut(address).is_none());
            assert!(table.slot_of(address).is_none());
        }
        assert_eq!(table.iter().count() + table.children().count(), 0);
        assert_eq!(table.iter_mut_all().count() + table.slots().count(), 0);
        assert_eq!(table.departed().count(), 1);

        // Another device has the address now; its leaving changes nothing.
        let mut other = entry(1, Relationship::Child);
        other.network_address = ShortAddress(1);
        table.add_or_update(other).unwrap();
        table.remove(ShortAddress(1));
        let left = table.departed().next().unwrap();
        assert_eq!(left.ieee_address, [1; 8]);
        assert!(matches!(left.txn(), ChildTxn::Left { short, .. } if short.0 == 1));
        assert!(table.forget_departed(&[1; 8]));
        assert!(table.is_empty());
    }

    #[test]
    fn a_child_that_loses_its_address_to_another_device_is_still_reported() {
        for report in [false, true] {
            let mut table = NeighborTable::new();
            let mut child = entry(0, Relationship::Child);
            child.set_txn(ChildTxn::Remove {
                attempts: 0,
                report,
            });
            table.add_or_update(child).unwrap();
            let mut other = entry(1, Relationship::UnauthenticatedChild);
            other.network_address = ShortAddress(1);
            table.add_or_update(other).unwrap();

            let holder = table.find_by_short(ShortAddress(1)).unwrap();
            assert_eq!(holder.ieee_address, [2; 8]);
            assert_eq!(holder.txn(), ChildTxn::None);
            assert_eq!(table.departed().count(), usize::from(report));
        }
    }

    #[test]
    fn a_departure_waits_for_the_authentication_of_a_returned_child() {
        for authenticated in [true, false] {
            let mut table = NeighborTable::new();
            departed(&mut table, 1, 5);
            let mut back = entry(0, Relationship::UnauthenticatedChild);
            back.network_address = ShortAddress(9);
            table.add_or_update(back).unwrap();
            assert_eq!((table.len(), table.departed().count()), (1, 0));

            if authenticated {
                let child = table.find_by_short_mut(ShortAddress(9)).unwrap();
                child.authenticated();
                assert_eq!(child.txn(), ChildTxn::None);
            }
            table.remove(ShortAddress(9));
            let left = table.departed().map(NeighborEntry::txn).next();
            assert_eq!(
                left,
                (!authenticated).then_some(ChildTxn::Left {
                    short: ShortAddress(1),
                    offered: false
                })
            );
        }
    }

    #[test]
    fn only_a_child_takes_the_place_of_a_departure_and_an_offered_one_first() {
        let mut table = NeighborTable::new();
        for index in 3..MAX_NEIGHBORS {
            table
                .add_or_update(entry(index, Relationship::Child))
                .unwrap();
        }
        departed(&mut table, 1, 50);
        departed(&mut table, 2, 90);
        departed(&mut table, 3, 10);
        table.note_departure_offered(&[3; 8]);
        assert!(table.has_child_slot());
        assert!(
            table
                .add_or_update(entry(MAX_NEIGHBORS, Relationship::Sibling))
                .is_err()
        );
        for (index, rest) in [&[1, 2][..], &[1], &[]].into_iter().enumerate() {
            table
                .add_or_update(entry(
                    MAX_NEIGHBORS + index,
                    Relationship::UnauthenticatedChild,
                ))
                .unwrap();
            let mut left: std::vec::Vec<u8> = table.departed().map(|e| e.ieee_address[0]).collect();
            left.sort();
            assert_eq!(left, rest);
        }
        assert!(!table.has_child_slot());
    }
}

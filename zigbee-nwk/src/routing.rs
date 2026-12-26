//! NWK routing table and route discovery (AODV mesh routing).

use zigbee_types::ShortAddress;

// ── Concentrator type ─────────────────────────────────────────

/// Many-to-one concentrator type (Zigbee R22 §3.4.1.3.1.1, bits 3-4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConcentratorType {
    /// Low-RAM concentrator (many-to-one value 2): it does not maintain a
    /// complete Route Record table, so routers send a Route Record before
    /// every data frame routed to it.
    LowRam,
    /// High-RAM concentrator (many-to-one value 1): it maintains a Route
    /// Record table, so a new Route Record is needed only for a new or changed
    /// path.
    HighRam,
}

impl ConcentratorType {
    /// Route Request command_options byte for MTOR RREQ.
    ///
    /// The two-bit many-to-one sub-field occupies bits 3-4:
    /// value 1 (`0x08`) means a Route Record table is available, value 2
    /// (`0x10`) means it is not, and value 3 (`0x18`) is reserved.
    pub const fn rreq_options(self) -> u8 {
        match self {
            ConcentratorType::LowRam => 0x10,
            ConcentratorType::HighRam => 0x08,
        }
    }

    /// Decode the many-to-one sub-field from a Route Request command-options
    /// byte. Zero is a normal Route Request and value three is reserved.
    pub const fn from_rreq_options(options: u8) -> Option<Self> {
        match (options >> 3) & 0x03 {
            1 => Some(Self::HighRam),
            2 => Some(Self::LowRam),
            _ => None,
        }
    }
}

// ── Source Route Table ────────────────────────────────────────

/// Maximum relay hops in a source route (Zigbee spec limit).
pub const MAX_SOURCE_ROUTE_RELAYS: usize = 8;

/// Mix local timing and routing state for protocol jitter/neighbor selection.
///
/// Zigbee requires pseudo-random routing choices, not cryptographic entropy.
/// Keeping this mixer inside NWK avoids pulling a platform entropy harvester
/// and DRBG into constrained router images solely for a millisecond backoff.
///
/// Public because R22 requires the same class of non-cryptographic jitter
/// above NWK as well — `apsParentAnnounceTimer` (§2.4.3.1.12) is drawn from it
/// by ZDO. It must never be used where unpredictability matters: keys, frame
/// counters, nonces and address selection against an adversary all require
/// `PlatformServices::fill_random`.
pub const fn routing_random_sample(mut seed: u32) -> u32 {
    seed ^= 0xA511_E9B3;
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^ (seed << 5)
}

/// Maximum number of source route table entries: only a concentrator keeps
/// source routes (`concentrator` feature).
#[cfg(feature = "concentrator")]
pub const MAX_SOURCE_ROUTES: usize = crate::ncp_capacity_tier(32, 128, 64);
#[cfg(not(feature = "concentrator"))]
pub const MAX_SOURCE_ROUTES: usize = 0;

/// Whether this build can be a many-to-one concentrator (`concentrator`
/// feature); [`crate::NwkLayer::configure_concentrator`] refuses otherwise.
pub const CONCENTRATOR_SUPPORTED: bool = cfg!(feature = "concentrator");

/// A source route table entry — stores the full relay path to a destination.
/// Populated from incoming Route Record commands at the concentrator.
#[derive(Debug, Clone)]
pub struct SourceRouteEntry {
    pub destination: ShortAddress,
    pub relay_list: heapless::Vec<ShortAddress, MAX_SOURCE_ROUTE_RELAYS>,
    pub age: u16,
    /// Seconds since this path was last reported to a host (ZRHP
    /// `EVT_ROUTE_RECORD`, `host-passthrough`), saturating;
    /// [`NEVER_REPORTED`] for a path no host got yet. Unlike [`Self::age`]
    /// it is not restarted by the frames the path carries.
    pub report_age: u16,
    pub active: bool,
}

/// [`SourceRouteEntry::report_age`] of a path no host got yet.
pub const NEVER_REPORTED: u16 = u16::MAX;

impl SourceRouteEntry {
    fn empty() -> Self {
        Self {
            destination: ShortAddress(0xFFFF),
            relay_list: heapless::Vec::new(),
            age: 0,
            report_age: NEVER_REPORTED,
            active: false,
        }
    }
}

/// Source Route Table — used by concentrators to store relay paths learned
/// from Route Record commands. When sending data to a device, the concentrator
/// looks up the path here and attaches it as a source route subframe.
pub struct SourceRouteTable {
    entries: [SourceRouteEntry; MAX_SOURCE_ROUTES],
}

impl SourceRouteTable {
    pub fn new() -> Self {
        Self {
            entries: core::array::from_fn(|_| SourceRouteEntry::empty()),
        }
    }

    /// Insert or update a source route for a destination.
    pub fn insert(&mut self, destination: ShortAddress, relay_list: &[ShortAddress]) {
        // Update existing entry
        if let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.active && e.destination == destination)
        {
            entry.relay_list.clear();
            for addr in relay_list.iter().take(MAX_SOURCE_ROUTE_RELAYS) {
                let _ = entry.relay_list.push(*addr);
            }
            entry.age = 0;
            return;
        }

        // Find empty slot
        let slot = if let Some(slot) = self.entries.iter_mut().find(|e| !e.active) {
            slot
        } else {
            // Evict oldest entry
            match self
                .entries
                .iter_mut()
                .filter(|e| e.active)
                .max_by_key(|e| e.age)
            {
                Some(victim) => victim,
                None => return,
            }
        };

        slot.destination = destination;
        slot.relay_list.clear();
        for addr in relay_list.iter().take(MAX_SOURCE_ROUTE_RELAYS) {
            let _ = slot.relay_list.push(*addr);
        }
        slot.age = 0;
        slot.report_age = NEVER_REPORTED;
        slot.active = true;
    }

    /// Whether the stored path of `destination` differs from `relay_list`
    /// (none stored counts as different).
    pub fn path_differs(&self, destination: ShortAddress, relay_list: &[ShortAddress]) -> bool {
        self.lookup(destination) != Some(relay_list)
    }

    /// Whether the path of `destination` is due for a host report: it
    /// `changed`, no host got it yet, or `interval_secs` passed since its
    /// last report. A due path counts as reported from now on (its report
    /// age restarts); [`Self::mark_unreported`] undoes that when the report
    /// could not be sent. `false` without an entry.
    pub fn take_report_due(
        &mut self,
        destination: ShortAddress,
        interval_secs: u16,
        changed: bool,
    ) -> bool {
        let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.active && e.destination == destination)
        else {
            return false;
        };
        let due = changed || entry.report_age >= interval_secs;
        if due {
            entry.report_age = 0;
        }
        due
    }

    /// The host did not get the report of `destination`'s path: its next
    /// Route Record is due again.
    pub fn mark_unreported(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.active && e.destination == destination)
        {
            entry.report_age = NEVER_REPORTED;
        }
    }

    /// Look up the source route (relay list) for a destination.
    pub fn lookup(&self, destination: ShortAddress) -> Option<&[ShortAddress]> {
        self.entries
            .iter()
            .find(|e| e.active && e.destination == destination)
            .map(|e| e.relay_list.as_slice())
    }

    /// Current age of a stored source route, in seconds.
    pub fn entry_age(&self, destination: ShortAddress) -> Option<u16> {
        self.entries
            .iter()
            .find(|entry| entry.active && entry.destination == destination)
            .map(|entry| entry.age)
    }

    /// Remove a source route entry.
    pub fn remove(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.active && e.destination == destination)
        {
            entry.active = false;
        }
    }

    /// Restart the idle age of a source route that just carried a frame.
    pub fn note_used(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .entries
            .iter_mut()
            .find(|e| e.active && e.destination == destination)
        {
            entry.age = 0;
        }
    }

    /// Age all entries by elapsed seconds and expire those exceeding max_age.
    pub fn age_and_expire(&mut self, elapsed_secs: u16, max_age: u16) {
        for entry in self.entries.iter_mut().filter(|e| e.active) {
            entry.age = entry.age.saturating_add(elapsed_secs);
            entry.report_age = entry.report_age.saturating_add(elapsed_secs);
            if entry.age > max_age {
                entry.active = false;
                log::debug!(
                    "[NWK] Source route to 0x{:04X} expired (age={})",
                    entry.destination.0,
                    entry.age,
                );
            }
        }
    }

    /// Age all entries by elapsed seconds without imposing an
    /// implementation-specific expiry policy.
    pub fn age_by(&mut self, elapsed_secs: u16) {
        for entry in self.entries.iter_mut().filter(|entry| entry.active) {
            entry.age = entry.age.saturating_add(elapsed_secs);
            entry.report_age = entry.report_age.saturating_add(elapsed_secs);
        }
    }

    /// Number of active entries.
    pub fn len(&self) -> usize {
        self.entries.iter().filter(|e| e.active).count()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Active entries, in table order. Relay lists are in source-route wire
    /// order (R22 §3.3.1.9.3): the relay closest to the destination first.
    pub fn iter(&self) -> impl Iterator<Item = &SourceRouteEntry> {
        self.entries.iter().filter(|entry| entry.active)
    }

    /// Forget every source route (the network they describe is gone).
    pub fn clear(&mut self) {
        for entry in self.entries.iter_mut() {
            entry.active = false;
        }
    }
}

impl Default for SourceRouteTable {
    fn default() -> Self {
        Self::new()
    }
}

// ── Concentrator (many-to-one route discovery originator) ─────

/// Default shortest time between two many-to-one Route Requests (MTORRs),
/// seconds. A repair MTORR (route errors, a delivery failure, a Route Record
/// miss) waits at least this long after the previous one. EmberZNet
/// `minTime` as zigpy-bellows sets it.
pub const CONCENTRATOR_MIN_INTERVAL_SECS: u16 = 10;
/// Default `nwkConcentratorDiscoveryTime` (R22 Table 3-58), seconds:
/// EmberZNet `maxTime` as zigpy-bellows and zigbee-herdsman set it.
pub const CONCENTRATOR_MAX_INTERVAL_SECS: u16 = 60;
/// MTORR radius used for `nwkConcentratorRadius` 0: `2 * nwkMaxDepth`, the
/// radius of every other Route Request this stack originates (EmberZNet
/// converts `maxHops` 0 to its maximum the same way).
pub const CONCENTRATOR_DEFAULT_RADIUS: u8 = 30;
/// Network Status 0x0B/0x0C reports that trigger a repair MTORR: every one.
///
/// EmberZNet hosts (bellows, herdsman) set `routeErrorThreshold` 3, which a
/// small network may never reach. A router whose many-to-one route failed
/// reports one 0x0C and then stays cut off from the concentrator until the
/// next MTORR (R22 §3.6.3.7.1: no rediscovery), so with two routers two
/// reports are all the concentrator gets and the routers wait out the whole
/// discovery period, or two of them when that periodic MTORR is lost. A
/// report only arrives after a real failure, and the minimum interval still
/// bounds the repair rate.
pub const CONCENTRATOR_ROUTE_ERROR_THRESHOLD: u8 = 1;
/// Delivery failures that trigger a repair MTORR (EmberZNet
/// `deliveryFailureThreshold`, "APS delivery failures"): a source-routed
/// frame its first relay did not acknowledge, or an APS-acknowledged unicast
/// that ran out of retries.
pub const CONCENTRATOR_DELIVERY_FAILURE_THRESHOLD: u8 = 1;
/// Destinations whose Route Record miss already triggered a repair MTORR and
/// that have not recorded a path since. A miss for one of them does not
/// trigger again, so a device that never records (gone, or a router that
/// ignores many-to-one routing) does not keep pulling MTORRs forward on its
/// own. This memory is not what bounds the MTORR rate: Route Record misses
/// as a class schedule at most one repair per discovery period (see
/// `Concentrator::note_route_record_miss`), however many destinations miss.
pub const CONCENTRATOR_MISS_MEMORY: usize = 8;
/// A failed many-to-one route is kept as a tombstone, which blocks route
/// discovery toward its concentrator (R22 §3.6.3.7.1: many-to-one routes are
/// not rediscovered on route errors), for this long. A concentrator that has
/// not re-announced itself in this time (five default discovery periods) has
/// most likely stopped being one; the destination is then an ordinary one
/// again instead of unreachable until this router restarts.
pub const MANY_TO_ONE_TOMBSTONE_SECS: u16 = 300;

/// Many-to-one concentrator configuration: R22 `nwkIsConcentrator`,
/// `nwkConcentratorRadius` and `nwkConcentratorDiscoveryTime` (Table 3-58),
/// plus the repair policy EmberZNet concentrators use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConcentratorConfig {
    /// High-RAM (keeps a Route Record table) or low-RAM.
    pub kind: ConcentratorType,
    /// Shortest time between two MTORRs; the earliest a repair MTORR goes
    /// out after the previous MTORR.
    pub min_interval_secs: u16,
    /// `nwkConcentratorDiscoveryTime`: the longest time between two MTORRs.
    /// `0`: MTORRs at startup, on repairs and on request only.
    pub max_interval_secs: u16,
    /// `nwkConcentratorRadius`; `0` selects [`CONCENTRATOR_DEFAULT_RADIUS`].
    pub radius: u8,
    /// Network Status 0x0B/0x0C reports that trigger a repair MTORR.
    pub route_error_threshold: u8,
    /// Delivery failures (a source-routed frame its first relay did not
    /// acknowledge, an APS-acknowledged unicast out of retries) that trigger
    /// a repair MTORR.
    pub delivery_failure_threshold: u8,
}

impl ConcentratorConfig {
    /// The defaults for `kind`: 10 s minimum, 60 s maximum, default radius
    /// (the EmberZNet settings of bellows), one route error, one delivery
    /// failure.
    pub const fn new(kind: ConcentratorType) -> Self {
        Self {
            kind,
            min_interval_secs: CONCENTRATOR_MIN_INTERVAL_SECS,
            max_interval_secs: CONCENTRATOR_MAX_INTERVAL_SECS,
            radius: 0,
            route_error_threshold: CONCENTRATOR_ROUTE_ERROR_THRESHOLD,
            delivery_failure_threshold: CONCENTRATOR_DELIVERY_FAILURE_THRESHOLD,
        }
    }

    /// The radius an MTORR is sent with.
    pub const fn effective_radius(&self) -> u8 {
        if self.radius == 0 {
            CONCENTRATOR_DEFAULT_RADIUS
        } else {
            self.radius
        }
    }

    /// A minimum of at least one second, a maximum of zero (no periodic
    /// MTORR) or not below the minimum, and non-zero thresholds.
    pub const fn is_valid(&self) -> bool {
        self.min_interval_secs != 0
            && (self.max_interval_secs == 0 || self.max_interval_secs >= self.min_interval_secs)
            && self.route_error_threshold != 0
            && self.delivery_failure_threshold != 0
    }
}

/// Why a many-to-one Route Request goes out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MtorrReason {
    /// Concentrator start or (re)start of the network (R22 §3.6.3.5.1:
    /// "discoveries are done at start up").
    Startup,
    /// `nwkConcentratorDiscoveryTime` elapsed.
    Periodic,
    /// Network Status 0x0B/0x0C reports reached the threshold.
    RouteErrors,
    /// Delivery failures reached the threshold: source-routed transmissions
    /// failed at the first relay, or APS-acknowledged unicasts ran out of
    /// retries.
    DeliveryFailure,
    /// A unicast to a multi-hop destination found neither a source route nor
    /// a route.
    RouteRecordMiss,
    /// The next higher layer asked for one.
    Requested,
}

/// Concentrator counters (`u32`, wrapping), for diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ConcentratorStats {
    /// Many-to-one Route Requests transmitted.
    pub mtorr_sent: u32,
    /// Route Records received and stored.
    pub route_records: u32,
    /// Unicasts originated with a source-route subframe.
    pub source_routed_tx: u32,
    /// Unicasts to a multi-hop destination without a source route or route.
    pub route_record_misses: u32,
    /// Network Status 0x0B (source route failure) / 0x0C (many-to-one route
    /// failure) received.
    pub route_errors: u32,
    /// Source-routed transmissions the first relay did not acknowledge.
    pub delivery_failures: u32,
}

/// Concentrator state of the NWK layer: configuration, the MTORR schedule
/// and its repair triggers.
#[cfg(feature = "concentrator")]
#[derive(Debug, Clone)]
pub struct Concentrator {
    config: Option<ConcentratorConfig>,
    /// Seconds since the last MTORR (or since the concentrator started).
    since_last_secs: u16,
    /// An MTORR that ignores the minimum interval (startup, request).
    immediate: Option<MtorrReason>,
    /// A repair MTORR, sent once the minimum interval has passed.
    repair: Option<MtorrReason>,
    route_errors: u8,
    delivery_failures: u8,
    missed: heapless::Vec<ShortAddress, CONCENTRATOR_MISS_MEMORY>,
    /// A Route Record miss happened since the last MTORR: the next MTORR,
    /// whatever its reason, also serves it.
    misses_since_mtorr: bool,
    /// Seconds before a Route Record miss may schedule a repair again
    /// ([`Self::note_route_record_miss`]).
    miss_holdoff_secs: u16,
    stats: ConcentratorStats,
}

#[cfg(feature = "concentrator")]
impl Concentrator {
    pub const fn new() -> Self {
        Self {
            config: None,
            since_last_secs: 0,
            immediate: None,
            repair: None,
            route_errors: 0,
            delivery_failures: 0,
            missed: heapless::Vec::new(),
            misses_since_mtorr: false,
            miss_holdoff_secs: 0,
            stats: ConcentratorStats {
                mtorr_sent: 0,
                route_records: 0,
                source_routed_tx: 0,
                route_record_misses: 0,
                route_errors: 0,
                delivery_failures: 0,
            },
        }
    }

    /// The active configuration; `None` when this device is no concentrator.
    pub const fn config(&self) -> Option<ConcentratorConfig> {
        self.config
    }

    pub const fn stats(&self) -> ConcentratorStats {
        self.stats
    }

    pub fn reset_stats(&mut self) {
        self.stats = ConcentratorStats::default();
    }

    /// Become a concentrator (or change its configuration) and schedule the
    /// startup MTORR.
    pub fn start(&mut self, config: ConcentratorConfig) {
        self.config = Some(config);
        self.since_last_secs = 0;
        self.immediate = Some(MtorrReason::Startup);
        self.repair = None;
        self.route_errors = 0;
        self.delivery_failures = 0;
        self.missed.clear();
        self.misses_since_mtorr = false;
        self.miss_holdoff_secs = 0;
    }

    pub fn stop(&mut self) {
        self.config = None;
        self.immediate = None;
        self.repair = None;
    }

    /// Send an MTORR at the next routing pass, minimum interval or not.
    pub fn request(&mut self, reason: MtorrReason) {
        if self.config.is_some() {
            self.immediate.get_or_insert(reason);
        }
    }

    /// An MTORR is due at the next routing pass regardless of the minimum
    /// interval (startup, host request).
    pub const fn immediate_pending(&self) -> bool {
        self.immediate.is_some()
    }

    pub fn tick(&mut self, elapsed_secs: u16) {
        if self.config.is_some() {
            self.since_last_secs = self.since_last_secs.saturating_add(elapsed_secs);
            self.miss_holdoff_secs = self.miss_holdoff_secs.saturating_sub(elapsed_secs);
        }
    }

    /// The window of the Route Record miss class: the discovery period, or
    /// the default one when periodic MTORRs are off.
    fn miss_window_secs(config: ConcentratorConfig) -> u16 {
        if config.max_interval_secs != 0 {
            config.max_interval_secs
        } else {
            CONCENTRATOR_MAX_INTERVAL_SECS
        }
    }

    /// The MTORR due now, if any.
    pub fn due(&self) -> Option<MtorrReason> {
        let config = self.config?;
        if let Some(reason) = self.immediate {
            return Some(reason);
        }
        if let Some(reason) = self.repair
            && self.since_last_secs >= config.min_interval_secs
        {
            return Some(reason);
        }
        (config.max_interval_secs != 0 && self.since_last_secs >= config.max_interval_secs)
            .then_some(MtorrReason::Periodic)
    }

    /// An MTORR for `reason` went out: restart both intervals and the repair
    /// counters.
    ///
    /// An MTORR at startup or on request, one sent for a Route Record miss,
    /// and any MTORR that went out after a miss (it re-arms the Route Record
    /// of every router just the same) opens a new miss window: no miss
    /// schedules a repair for the next discovery period.
    pub fn note_sent(&mut self, reason: MtorrReason) {
        if let Some(config) = self.config
            && (self.misses_since_mtorr
                || matches!(
                    reason,
                    MtorrReason::Startup | MtorrReason::Requested | MtorrReason::RouteRecordMiss
                ))
        {
            self.miss_holdoff_secs = Self::miss_window_secs(config);
        }
        self.misses_since_mtorr = false;
        self.since_last_secs = 0;
        self.immediate = None;
        self.repair = None;
        self.route_errors = 0;
        self.delivery_failures = 0;
        self.stats.mtorr_sent = self.stats.mtorr_sent.wrapping_add(1);
    }

    /// An MTORR could not be sent (no key, no counter space, MAC error):
    /// retry as a repair one minimum interval later, never in a tight loop.
    pub fn note_send_failed(&mut self, reason: MtorrReason) {
        self.since_last_secs = 0;
        self.immediate = None;
        self.repair.get_or_insert(reason);
    }

    /// A Network Status 0x0B/0x0C reached this concentrator.
    pub fn note_route_error(&mut self) {
        let Some(config) = self.config else {
            return;
        };
        self.stats.route_errors = self.stats.route_errors.wrapping_add(1);
        self.route_errors = self.route_errors.saturating_add(1);
        if self.route_errors >= config.route_error_threshold {
            self.repair.get_or_insert(MtorrReason::RouteErrors);
        }
    }

    /// The first relay of a source-routed transmission did not acknowledge it.
    pub fn note_delivery_failure(&mut self) {
        if self.config.is_none() {
            return;
        }
        self.stats.delivery_failures = self.stats.delivery_failures.wrapping_add(1);
        self.count_delivery_failure();
    }

    /// An APS-acknowledged unicast this concentrator originated ran out of
    /// retries. The broken part may be the way back: the destination's
    /// many-to-one route, after whose failure a router stays cut off until
    /// the next MTORR. Counts toward the repair like any delivery failure
    /// (EmberZNet counts APS delivery failures), but not in
    /// [`ConcentratorStats::delivery_failures`], which keeps counting
    /// source-routed frames lost at their first relay.
    pub fn note_aps_delivery_failure(&mut self) {
        if self.config.is_some() {
            self.count_delivery_failure();
        }
    }

    fn count_delivery_failure(&mut self) {
        let Some(config) = self.config else {
            return;
        };
        self.delivery_failures = self.delivery_failures.saturating_add(1);
        if self.delivery_failures >= config.delivery_failure_threshold {
            self.repair.get_or_insert(MtorrReason::DeliveryFailure);
        }
    }

    /// A unicast to `destination`, several hops away, found neither a source
    /// route nor a route, so a repair MTORR may make its next upstream frame
    /// record its path.
    ///
    /// Misses as a class schedule at most one repair per discovery period
    /// (`max_interval_secs`, or the 60 s default when periodic MTORRs are
    /// off): a miss schedules one only when no MTORR at startup, on request,
    /// for a miss or after a miss went out within that period. Any number
    /// of destinations missing in rotation (devices gone, routers that send
    /// no Route Record, a host's startup burst) therefore never adds more
    /// than the periodic MTORR rate; a miss after a quiet period still gets
    /// its repair a minimum interval later. Beyond that, a destination that
    /// already triggered a repair does not trigger another until it has
    /// recorded a path ([`CONCENTRATOR_MISS_MEMORY`]).
    pub fn note_route_record_miss(&mut self, destination: ShortAddress) {
        if self.config.is_none() {
            return;
        }
        self.stats.route_record_misses = self.stats.route_record_misses.wrapping_add(1);
        self.misses_since_mtorr = true;
        if self.miss_holdoff_secs != 0 || self.missed.contains(&destination) {
            return;
        }
        if self.missed.is_full() {
            self.missed.remove(0);
        }
        let _ = self.missed.push(destination);
        self.repair.get_or_insert(MtorrReason::RouteRecordMiss);
    }

    /// Whether a Route Record miss for `destination` already triggered a
    /// repair MTORR that it has not answered with a Route Record yet.
    pub fn miss_suppressed(&self, destination: ShortAddress) -> bool {
        self.missed.contains(&destination)
    }

    /// A Route Record from `source` was stored.
    pub fn note_route_record(&mut self, source: ShortAddress) {
        self.stats.route_records = self.stats.route_records.wrapping_add(1);
        self.missed.retain(|missed| *missed != source);
    }

    /// A unicast went out with a source-route subframe.
    pub fn note_source_routed(&mut self) {
        self.stats.source_routed_tx = self.stats.source_routed_tx.wrapping_add(1);
    }
}

#[cfg(feature = "concentrator")]
impl Default for Concentrator {
    fn default() -> Self {
        Self::new()
    }
}

/// A build without the `concentrator` feature is never a concentrator: it
/// originates no MTORR and keeps no source routes (it still answers other
/// concentrators' MTORRs and relays source-routed frames with `router`).
#[cfg(not(feature = "concentrator"))]
#[derive(Debug, Clone, Default)]
pub struct Concentrator;

#[cfg(not(feature = "concentrator"))]
impl Concentrator {
    pub const fn new() -> Self {
        Self
    }

    pub const fn config(&self) -> Option<ConcentratorConfig> {
        None
    }

    pub const fn stats(&self) -> ConcentratorStats {
        ConcentratorStats {
            mtorr_sent: 0,
            route_records: 0,
            source_routed_tx: 0,
            route_record_misses: 0,
            route_errors: 0,
            delivery_failures: 0,
        }
    }

    pub fn reset_stats(&mut self) {}

    pub const fn immediate_pending(&self) -> bool {
        false
    }

    pub fn tick(&mut self, _elapsed_secs: u16) {}

    pub fn note_route_error(&mut self) {}

    pub fn note_route_record(&mut self, _source: ShortAddress) {}

    pub fn note_delivery_failure(&mut self) {}

    pub fn note_aps_delivery_failure(&mut self) {}

    pub fn note_source_routed(&mut self) {}
}

/// Maximum routing table entries
#[cfg(feature = "router")]
pub const MAX_ROUTES: usize = 32;
#[cfg(not(feature = "router"))]
pub const MAX_ROUTES: usize = 0;

/// Maximum pending route discoveries
#[cfg(feature = "router")]
pub const MAX_ROUTE_DISCOVERIES: usize = 8;
#[cfg(not(feature = "router"))]
pub const MAX_ROUTE_DISCOVERIES: usize = 0;

/// Idle time after which an unused normal route is retired.
///
/// R22 does not fix a routing-table entry lifetime; ten minutes keeps a route
/// across a sleepy end device's slowest normal reporting cadence while
/// letting the table forget destinations that have left or moved.
pub const ROUTE_EXPIRY_SECS: u16 = 600;

/// Minimum idle time before an `Active` route may be displaced by a new one
/// when the table is full: `nwkRouteDiscoveryTime` (10 s), so a route just
/// installed by a discovery is not reclaimed before it carries its frame.
pub const ROUTE_EVICTION_MIN_AGE_SECS: u16 = 10;

/// `nwkRouteDiscoveryTime` (spec default 10 s) expressed in microseconds.
///
/// A discovery older than this is failed so the destination becomes eligible
/// for a fresh Route Request.
pub const ROUTE_DISCOVERY_TIMEOUT_US: u32 = 10_000_000;

/// Route table entry status
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteStatus {
    Active,
    DiscoveryUnderway,
    DiscoveryFailed,
    Inactive,
    ValidationUnderway,
}

/// A single routing table entry (Zigbee spec Table 3-62)
#[derive(Debug, Clone)]
pub struct RouteEntry {
    pub destination: ShortAddress,
    pub next_hop: ShortAddress,
    pub status: RouteStatus,
    /// Whether the destination is a concentrator (many-to-one)
    pub many_to_one: bool,
    /// Whether a route record is required
    pub route_record_required: bool,
    /// Concentrators without a Route Record table require a Route Record
    /// before every data frame.
    pub route_record_every_frame: bool,
    /// Whether the destination is a group address
    pub group_id: bool,
    /// Path cost (sum of link costs along the route)
    pub path_cost: u8,
    /// Age counter for expiration
    pub age: u16,
    pub active: bool,
}

impl RouteEntry {
    fn empty() -> Self {
        Self {
            destination: ShortAddress(0xFFFF),
            next_hop: ShortAddress(0xFFFF),
            status: RouteStatus::Inactive,
            many_to_one: false,
            route_record_required: false,
            route_record_every_frame: false,
            group_id: false,
            path_cost: 0xFF,
            age: 0,
            active: false,
        }
    }
}

/// Route discovery table entry (R22 Table 3-68).
///
/// One route discovery is identified network-wide by the pair
/// (`originator`, `request_id`): route request IDs are allocated per
/// originator, so the ID alone is ambiguous on any router that relays
/// discoveries for several devices.
#[derive(Debug, Clone)]
pub struct RouteDiscovery {
    pub request_id: u8,
    /// Network address of the device that initiated the route request.
    pub originator: ShortAddress,
    pub destination: ShortAddress,
    /// Neighbour that sent the lowest-cost copy of the route request: the
    /// next hop a Route Reply is forwarded to on its way to the originator.
    pub sender: ShortAddress,
    /// Lowest accumulated cost from the originator to this device.
    pub forward_cost: u8,
    /// Lowest cost reported back from the destination to this device.
    pub residual_cost: u8,
    pub timestamp: u32,
    pub active: bool,
}

impl RouteDiscovery {
    fn empty() -> Self {
        Self {
            request_id: 0,
            originator: ShortAddress(0xFFFF),
            destination: ShortAddress(0xFFFF),
            sender: ShortAddress(0xFFFF),
            forward_cost: 0xFF,
            residual_cost: 0xFF,
            timestamp: 0,
            active: false,
        }
    }
}

/// NWK routing table — supports both tree and AODV mesh routing.
pub struct RoutingTable {
    routes: [RouteEntry; MAX_ROUTES],
    discoveries: [RouteDiscovery; MAX_ROUTE_DISCOVERIES],
}

impl RoutingTable {
    pub fn new() -> Self {
        Self {
            routes: core::array::from_fn(|_| RouteEntry::empty()),
            discoveries: core::array::from_fn(|_| RouteDiscovery::empty()),
        }
    }

    /// Look up the next hop for a destination.
    pub fn next_hop(&self, destination: ShortAddress) -> Option<ShortAddress> {
        self.routes
            .iter()
            .find(|r| r.active && r.destination == destination && r.status == RouteStatus::Active)
            .map(|r| r.next_hop)
    }

    /// Add or update a route entry.
    #[allow(clippy::result_unit_err)]
    pub fn update_route(
        &mut self,
        destination: ShortAddress,
        next_hop: ShortAddress,
        cost: u8,
    ) -> Result<(), ()> {
        // Update existing
        if let Some(entry) = self
            .routes
            .iter_mut()
            .find(|r| r.active && r.destination == destination)
        {
            entry.next_hop = next_hop;
            entry.path_cost = cost;
            entry.status = RouteStatus::Active;
            entry.age = 0;
            return Ok(());
        }

        let Some(slot) = self.reclaim_slot() else {
            return Err(());
        };
        *slot = RouteEntry {
            destination,
            next_hop,
            status: RouteStatus::Active,
            many_to_one: false,
            route_record_required: false,
            route_record_every_frame: false,
            group_id: false,
            path_cost: cost,
            age: 0,
            active: true,
        };
        Ok(())
    }

    /// The slot a new route may take when no entry exists for its destination.
    ///
    /// R22 §3.6.3.2 leaves routing-table capacity management to the
    /// implementation; entries are reclaimed in this order:
    ///
    /// 1. a free slot that does not hold a failed many-to-one tombstone;
    /// 2. the oldest entry whose status is not `Active` (failed or abandoned
    ///    discovery, validation);
    /// 3. the least recently used `Active` normal route that has been idle
    ///    for at least [`ROUTE_EVICTION_MIN_AGE_SECS`], so a route that a
    ///    discovery in flight has just installed is never displaced;
    /// 4. a failed many-to-one tombstone, which only suppresses rediscovery
    ///    toward a concentrator that has not re-announced itself.
    ///
    /// An `Active` many-to-one route is never reclaimed: losing it would
    /// silently cut every upstream path to its concentrator until the next
    /// MTOR, and R22 forbids rediscovering it on demand.
    fn reclaim_slot(&mut self) -> Option<&mut RouteEntry> {
        let routes = &self.routes;
        let index = routes
            .iter()
            .position(|r| !r.active && !r.many_to_one)
            .or_else(|| {
                (0..routes.len())
                    .filter(|&i| routes[i].active && routes[i].status != RouteStatus::Active)
                    .max_by_key(|&i| routes[i].age)
            })
            .or_else(|| {
                (0..routes.len())
                    .filter(|&i| {
                        let r = &routes[i];
                        r.active
                            && r.status == RouteStatus::Active
                            && !r.many_to_one
                            && r.age >= ROUTE_EVICTION_MIN_AGE_SECS
                    })
                    .max_by_key(|&i| routes[i].age)
            })
            .or_else(|| routes.iter().position(|r| !r.active))?;
        Some(&mut self.routes[index])
    }

    /// A frame was delivered to `next_hop` on the route to `destination`:
    /// the route is in use, so its idle age restarts.
    pub fn note_used(&mut self, destination: ShortAddress, next_hop: ShortAddress) {
        if let Some(entry) = self.routes.iter_mut().find(|r| {
            r.active
                && r.status == RouteStatus::Active
                && r.destination == destination
                && r.next_hop == next_hop
        }) {
            entry.age = 0;
        }
    }

    /// Mark a route as discovery underway.
    pub fn mark_discovery(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .routes
            .iter_mut()
            .find(|r| r.active && r.destination == destination)
        {
            entry.status = RouteStatus::DiscoveryUnderway;
        }
    }

    /// Remove a route.
    ///
    /// A removed many-to-one route stays behind as a tombstone (see
    /// [`Self::has_failed_many_to_one`]); its age restarts so that
    /// [`Self::expire_stale`] retires it [`MANY_TO_ONE_TOMBSTONE_SECS`] later.
    pub fn remove(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .routes
            .iter_mut()
            .find(|r| r.active && r.destination == destination)
        {
            entry.active = false;
            entry.status = RouteStatus::Inactive;
            entry.age = 0;
        }
    }

    /// Remove every normal route to `addr` or through `addr` as next hop: the
    /// address no longer names a device. Many-to-one routes keep their own
    /// failure path (R22 §3.6.3.7.1), so their tombstones stay meaningful.
    pub fn remove_through(&mut self, addr: ShortAddress) {
        for entry in self
            .routes
            .iter_mut()
            .filter(|r| r.active && !r.many_to_one && (r.destination == addr || r.next_hop == addr))
        {
            entry.active = false;
            entry.status = RouteStatus::Inactive;
        }
    }

    /// Add a pending route discovery.
    #[allow(clippy::result_unit_err)]
    pub fn add_discovery(&mut self, discovery: RouteDiscovery) -> Result<(), ()> {
        if let Some(slot) = self.discoveries.iter_mut().find(|d| !d.active) {
            *slot = discovery;
            slot.active = true;
            Ok(())
        } else {
            Err(())
        }
    }

    /// Active route discovery table entries.
    pub fn discoveries(&self) -> impl Iterator<Item = &RouteDiscovery> {
        self.discoveries.iter().filter(|d| d.active)
    }

    /// The route discovery identified by (`originator`, `request_id`).
    pub fn find_discovery_for(
        &self,
        originator: ShortAddress,
        request_id: u8,
    ) -> Option<&RouteDiscovery> {
        self.discoveries
            .iter()
            .find(|d| d.active && d.originator == originator && d.request_id == request_id)
    }

    /// Mutable access to the route discovery identified by (`originator`,
    /// `request_id`).
    pub fn find_discovery_for_mut(
        &mut self,
        originator: ShortAddress,
        request_id: u8,
    ) -> Option<&mut RouteDiscovery> {
        self.discoveries
            .iter_mut()
            .find(|d| d.active && d.originator == originator && d.request_id == request_id)
    }

    /// Complete the route discovery identified by (`originator`,
    /// `request_id`).
    pub fn complete_discovery_for(&mut self, originator: ShortAddress, request_id: u8) {
        if let Some(d) = self.find_discovery_for_mut(originator, request_id) {
            d.active = false;
        }
    }

    /// Find a pending route discovery by request ID alone.
    ///
    /// Ambiguous on a router that relays discoveries for several
    /// originators; prefer [`Self::find_discovery_for`].
    pub fn find_discovery(&self, request_id: u8) -> Option<&RouteDiscovery> {
        self.discoveries
            .iter()
            .find(|d| d.active && d.request_id == request_id)
    }

    /// Whether a route discovery for `destination` is still outstanding.
    ///
    /// Used to suppress repeated Route Requests while an earlier discovery
    /// for the same destination is still within its timeout window.
    pub fn has_active_discovery(&self, destination: ShortAddress) -> bool {
        self.discoveries
            .iter()
            .any(|d| d.active && d.destination == destination)
    }

    /// Abandon a route discovery that never reached the air.
    ///
    /// Route discovery state is installed *before* the Route Request is
    /// transmitted, so a burst of data requests for the same destination
    /// cannot flood the mesh. When the transmission itself fails — no network
    /// key, an exhausted frame-counter reservation, a MAC error — nothing was
    /// broadcast, so the record must not keep suppressing the immediate retry
    /// either. The route entry is left in [`RouteStatus::DiscoveryFailed`],
    /// the same state [`RoutingTable::expire_discoveries`] leaves behind.
    pub fn fail_discovery(&mut self, request_id: u8) {
        let Some(disc) = self
            .discoveries
            .iter_mut()
            .find(|d| d.active && d.request_id == request_id)
        else {
            return;
        };
        Self::fail_discovery_entry(disc, &mut self.routes);
    }

    /// Abandon the route discovery identified by (`originator`,
    /// `request_id`); see [`Self::fail_discovery`].
    pub fn fail_discovery_for(&mut self, originator: ShortAddress, request_id: u8) {
        let Some(disc) = self
            .discoveries
            .iter_mut()
            .find(|d| d.active && d.originator == originator && d.request_id == request_id)
        else {
            return;
        };
        Self::fail_discovery_entry(disc, &mut self.routes);
    }

    fn fail_discovery_entry(disc: &mut RouteDiscovery, routes: &mut [RouteEntry]) {
        disc.active = false;
        let destination = disc.destination;
        if let Some(route) = routes
            .iter_mut()
            .find(|r| r.destination == destination && r.status == RouteStatus::DiscoveryUnderway)
        {
            route.status = RouteStatus::DiscoveryFailed;
        }
    }

    /// Complete a route discovery by request ID alone.
    ///
    /// Ambiguous on a router that relays discoveries for several
    /// originators; prefer [`Self::complete_discovery_for`].
    pub fn complete_discovery(&mut self, request_id: u8) {
        if let Some(d) = self
            .discoveries
            .iter_mut()
            .find(|d| d.active && d.request_id == request_id)
        {
            d.active = false;
        }
    }

    /// Tree routing: calculate next hop using CSkip algorithm.
    ///
    /// For tree topology, the next hop is either:
    /// - Parent (if destination is outside our subtree)
    /// - One of our children (if destination is in their subtree)
    pub fn tree_route(
        &self,
        our_addr: ShortAddress,
        dst_addr: ShortAddress,
        depth: u8,
        max_routers: u8,
        max_depth: u8,
    ) -> Option<ShortAddress> {
        let cskip = cskip_value(depth, max_routers, max_depth);
        if cskip == 0 {
            return None; // Leaf node, must route to parent
        }

        let dst = dst_addr.0 as u32;
        let our = our_addr.0 as u32;

        // Is destination in our address space?
        if dst > our && dst < our + cskip as u32 {
            // Destination is one of our children
            // Find which child subtree it belongs to
            for i in 1..=max_routers as u32 {
                let child_addr = our + (i - 1) * cskip as u32 + 1;
                if dst >= child_addr && dst < child_addr + cskip as u32 {
                    return Some(ShortAddress(child_addr as u16));
                }
            }
            // Must be an end device child (address = our + Rm*Cskip + n)
            Some(ShortAddress(dst as u16))
        } else {
            None // Not in our subtree, route to parent
        }
    }

    /// Age all route entries, and failed many-to-one tombstones, by elapsed
    /// seconds.
    pub fn age_by(&mut self, elapsed_secs: u16) {
        for route in self.routes.iter_mut().filter(|r| r.active || r.many_to_one) {
            route.age = route.age.saturating_add(elapsed_secs);
        }
    }

    /// Number of active routes.
    pub fn len(&self) -> usize {
        self.routes.iter().filter(|r| r.active).count()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Look up a route entry for a destination (read-only).
    pub fn get_entry(&self, destination: ShortAddress) -> Option<&RouteEntry> {
        self.routes
            .iter()
            .find(|r| r.active && r.destination == destination && r.status == RouteStatus::Active)
    }

    /// Whether a many-to-one route was retired after failure and has not yet
    /// been replaced by a new MTOR discovery.
    ///
    /// R22 explicitly forbids automatic rediscovery of a failed many-to-one
    /// route. Keeping this tombstone prevents tree/parent fallback from
    /// silently reusing the destination until a new MTOR Route Request
    /// installs an active entry.
    pub fn has_failed_many_to_one(&self, destination: ShortAddress) -> bool {
        if self.get_entry(destination).is_some() {
            return false;
        }
        self.routes
            .iter()
            .any(|route| !route.active && route.destination == destination && route.many_to_one)
    }

    /// Whether more than one concentrator has a many-to-one route here.
    #[cfg(feature = "router")]
    pub(crate) fn has_several_concentrators(&self) -> bool {
        self.routes
            .iter()
            .filter(|route| route.active && route.many_to_one)
            .nth(1)
            .is_some()
    }

    /// Add or update a route to a many-to-one concentrator.
    ///
    /// Every accepted many-to-one Route Request arms the Route Record
    /// requirement: R22 §3.6.3.5.2 sets "the route record required field
    /// ... to TRUE" (CCB 1487), and the R23 text drops the older "otherwise
    /// it remains unchanged". A concentrator that lost its source routes (a
    /// restart, an evicted entry) relearns a stable path with its next MTORR
    /// instead of never. `concentrator_type` controls what happens after the
    /// record went out:
    /// - `LowRam`: the requirement stays armed (a record before every frame).
    /// - `HighRam`: it is cleared once the record went out
    ///   ([`Self::clear_route_record_required`]), until the next MTORR.
    #[allow(clippy::result_unit_err)]
    pub fn update_route_many_to_one(
        &mut self,
        destination: ShortAddress,
        next_hop: ShortAddress,
        cost: u8,
        concentrator_type: ConcentratorType,
    ) -> Result<(), ()> {
        let no_route_cache = concentrator_type == ConcentratorType::LowRam;

        // Update an existing or retired entry for this destination before
        // consuming an unrelated free slot. Reusing a failed MTOR tombstone
        // also makes the new discovery immediately authoritative.
        if let Some(entry) = self
            .routes
            .iter_mut()
            .find(|route| route.destination == destination)
        {
            entry.next_hop = next_hop;
            entry.path_cost = cost;
            entry.status = RouteStatus::Active;
            entry.many_to_one = true;
            entry.route_record_every_frame = no_route_cache;
            entry.route_record_required = true;
            entry.age = 0;
            entry.active = true;
            return Ok(());
        }

        // Find empty slot
        let new_entry = RouteEntry {
            destination,
            next_hop,
            status: RouteStatus::Active,
            many_to_one: true,
            route_record_required: true, // Always required on first install
            route_record_every_frame: no_route_cache,
            group_id: false,
            path_cost: cost,
            age: 0,
            active: true,
        };

        let Some(slot) = self.reclaim_slot() else {
            return Err(());
        };
        *slot = new_entry;
        Ok(())
    }

    /// Clear a one-shot Route Record requirement after successful transmission.
    ///
    /// Low-RAM concentrators have no Route Record table and therefore require
    /// a fresh Route Record before every data frame.
    pub fn clear_route_record_required(&mut self, destination: ShortAddress) {
        if let Some(entry) = self
            .routes
            .iter_mut()
            .find(|r| r.active && r.destination == destination)
            && !entry.route_record_every_frame
        {
            entry.route_record_required = false;
        }
    }

    /// Iterate over active route entries.
    pub fn iter(&self) -> impl Iterator<Item = &RouteEntry> {
        self.routes.iter().filter(|r| r.active)
    }

    /// Retire normal routes that have been idle for longer than `max_age`
    /// seconds.
    ///
    /// Many-to-one routes are kept: they are refreshed by the concentrator's
    /// periodic MTOR and must not be rediscovered on demand. A route whose
    /// discovery is underway is left to [`Self::expire_discoveries`].
    ///
    /// A failed many-to-one tombstone older than
    /// [`MANY_TO_ONE_TOMBSTONE_SECS`] is retired as well: its concentrator
    /// sent no new MTORR in that time, so the destination may be reached by
    /// ordinary route discovery again.
    pub fn expire_stale(&mut self, max_age: u16) {
        for route in self
            .routes
            .iter_mut()
            .filter(|r| r.active && !r.many_to_one && r.status != RouteStatus::DiscoveryUnderway)
        {
            if route.age > max_age {
                route.status = RouteStatus::Inactive;
                route.active = false;
                log::debug!(
                    "[NWK] Route to 0x{:04X} expired (age={})",
                    route.destination.0,
                    route.age,
                );
            }
        }
        for tombstone in self
            .routes
            .iter_mut()
            .filter(|r| !r.active && r.many_to_one && r.age > MANY_TO_ONE_TOMBSTONE_SECS)
        {
            tombstone.many_to_one = false;
            log::info!(
                "[NWK] No MTORR from concentrator 0x{:04X} since its route failed: \
                 it is an ordinary destination again",
                tombstone.destination.0,
            );
        }
    }

    /// Fail discoveries that have been active longer than `max_age` ticks.
    pub fn expire_discoveries(&mut self, max_age: u32, current_time: u32) {
        for disc in self.discoveries.iter_mut().filter(|d| d.active) {
            let elapsed = current_time.wrapping_sub(disc.timestamp);
            if elapsed > max_age {
                disc.active = false;
                // Update the corresponding route entry to DiscoveryFailed
                if let Some(route) = self.routes.iter_mut().find(|r| {
                    r.destination == disc.destination && r.status == RouteStatus::DiscoveryUnderway
                }) {
                    route.status = RouteStatus::DiscoveryFailed;
                }
                log::debug!(
                    "[NWK] Route discovery for 0x{:04X} timed out (elapsed={})",
                    disc.destination.0,
                    elapsed,
                );
            }
        }
    }
}

/// CSkip value calculation for tree addressing.
///
/// Spec form: `CSkip(d) = (1 + Cm - Rm - Cm * Rm^(Lm-d-1)) / (1 - Rm)` for
/// `Rm != 1`. Both the numerator and the denominator of that expression are
/// negative, so it is evaluated here in the algebraically identical unsigned
/// form `(Cm * Rm^(Lm-d-1) + Rm - Cm - 1) / (Rm - 1)`.
///
/// `Rm^(Lm-d-1)` overflows 32 bits for ordinary parameters (for example the
/// NIB defaults `Rm = 5`, `Lm = 15`, `d = 0`), and the result may exceed the
/// 16-bit address space. Every step is therefore checked, and a value that
/// cannot be represented yields 0 — "no tree route from here", which makes
/// [`RoutingTable::tree_route`] fall through to the parent instead of routing
/// on a wrapped, meaningless CSkip.
fn cskip_value(depth: u8, max_routers: u8, max_depth: u8) -> u16 {
    if depth >= max_depth {
        return 0;
    }
    let rm = max_routers as u32;
    if rm == 0 {
        return 0;
    }
    if rm == 1 {
        return 1;
    }
    let cm = 20u32; // max_children default
    let remaining = max_depth as u32 - depth as u32 - 1;
    let Some(rm_pow) = rm.checked_pow(remaining) else {
        return 0;
    };
    let Some(numerator) = cm
        .checked_mul(rm_pow)
        .and_then(|v| v.checked_add(rm))
        .and_then(|v| v.checked_sub(cm + 1))
    else {
        return 0;
    };
    let cskip = numerator / (rm - 1);
    u16::try_from(cskip).unwrap_or(0)
}

impl Default for RoutingTable {
    fn default() -> Self {
        Self::new()
    }
}

// ── Broadcast Transaction Record ──────────────────────────────

/// Maximum BTR entries for broadcast deduplication
#[cfg(feature = "router")]
pub const MAX_BTR: usize = 16;
#[cfg(not(feature = "router"))]
pub const MAX_BTR: usize = 0;

/// Broadcast Transaction Record — tracks seen broadcasts to prevent storms.
/// Spec: Table 3-68.
#[derive(Debug, Clone)]
pub struct BtrEntry {
    pub src_addr: ShortAddress,
    pub seq_number: u8,
    /// Remaining lifetime in seconds (spec default: 9s = nwkNetworkBroadcastDeliveryTime)
    pub expiry: u8,
    pub active: bool,
}

impl BtrEntry {
    fn empty() -> Self {
        Self {
            src_addr: ShortAddress(0xFFFF),
            seq_number: 0,
            expiry: 0,
            active: false,
        }
    }
}

/// BTR table for broadcast relay deduplication.
pub struct BtrTable {
    entries: [BtrEntry; MAX_BTR],
}

impl BtrTable {
    pub fn new() -> Self {
        Self {
            entries: core::array::from_fn(|_| BtrEntry::empty()),
        }
    }

    /// Check if this broadcast was already seen. Returns true if duplicate.
    pub fn is_duplicate(&self, src: ShortAddress, seq: u8) -> bool {
        self.entries
            .iter()
            .any(|e| e.active && e.src_addr == src && e.seq_number == seq)
    }

    /// Whether every entry is live, so a new broadcast cannot be recorded.
    pub fn is_full(&self) -> bool {
        self.entries.iter().all(|e| e.active)
    }

    /// Record a broadcast (must call after is_duplicate check).
    ///
    /// Returns `false` when the table is full. A live entry is never evicted
    /// (R22 §3.6.5): forgetting a broadcast that is still circulating would
    /// make this router accept and relay it again when a neighbour's copy
    /// arrives, so the caller drops the *new* broadcast instead — see
    /// [`Self::is_full`].
    pub fn record(&mut self, src: ShortAddress, seq: u8) -> bool {
        let Some(slot) = self.entries.iter_mut().find(|e| !e.active) else {
            return false;
        };
        *slot = BtrEntry {
            src_addr: src,
            seq_number: seq,
            expiry: 9,
            active: true,
        };
        true
    }

    /// Age entries. Call every second.
    pub fn age(&mut self) {
        for e in self.entries.iter_mut() {
            if e.active {
                e.expiry = e.expiry.saturating_sub(1);
                if e.expiry == 0 {
                    e.active = false;
                }
            }
        }
    }
}

impl Default for BtrTable {
    fn default() -> Self {
        Self::new()
    }
}

// ── Broadcast transmission schedule (R22 §3.6.5, §3.6.3.5.2) ──

/// Broadcasts this router still has to put on air: relays waiting out their
/// jitter, and transmitted broadcasts kept for passive acknowledgement or
/// Route Request retries.
#[cfg(feature = "router")]
pub const MAX_PENDING_BROADCASTS: usize = 4;
/// With this many router neighbours heard relaying a broadcast it is around
/// already: the ones still missing get one more copy instead of
/// `nwkMaxBroadcastRetries`, or every broadcast would go out four times from
/// every router of a dense mesh, where some relay is always missed.
#[cfg(feature = "router")]
pub const DENSE_PASSIVE_ACKS: u32 = 8;

/// Slots of the neighbor table, one bit each: the neighbours heard relaying a
/// broadcast.
#[cfg(feature = "router")]
#[derive(Default)]
pub(crate) struct HeardNeighbors([u32; crate::neighbor::MAX_NEIGHBORS.div_ceil(32)]);

#[cfg(feature = "router")]
impl HeardNeighbors {
    pub fn insert(&mut self, slot: usize) {
        self.0[slot / 32] |= 1 << (slot % 32);
    }

    pub fn contains(&self, slot: usize) -> bool {
        self.0[slot / 32] & 1 << (slot % 32) != 0
    }

    pub fn count(&self) -> u32 {
        self.0.iter().map(|word| word.count_ones()).sum()
    }
}

/// A broadcast this router transmits on a deadline instead of waiting for it
/// in line.
///
/// A relayed broadcast or Route Request is first held for its random jitter
/// (`sent == false`). Once on air, an ordinary broadcast is kept for
/// retransmission until each of its router neighbours has been heard relaying
/// it (passive acknowledgement) or `nwkMaxBroadcastRetries` is exhausted; a
/// forwarded Route Request is repeated `nwkcRREQRetries` times at
/// `nwkcRREQRetryInterval` regardless of what was overheard.
///
/// Every deadline is serviced from the maintenance pass, so the receive path
/// keeps draining the radio while a broadcast waits.
#[cfg(feature = "router")]
pub(crate) struct PendingBroadcast {
    pub src: ShortAddress,
    pub seq: u8,
    /// NWK header and plaintext payload. Every copy is secured when it goes on
    /// air: a frame counter drawn earlier would be behind those of the frames
    /// sent in the meantime, and every neighbour that heard one of these would
    /// refuse the copy as a replay (R22 §4.3.1.2). Neighbours that have the
    /// broadcast know a copy by its source and sequence number.
    pub frame: heapless::Vec<u8, { crate::nlde::MAX_NWK_FRAME }>,
    /// Transmissions still owed after the next one goes on air.
    pub retries_left: u8,
    /// When the next transmission is due.
    pub deadline_us: u32,
    /// Whether the frame has been put on air at least once.
    pub sent: bool,
    /// A forwarded Route Request: fixed retries, passive acks ignored.
    pub rreq: bool,
    /// MAC handle reused for every copy of a Route Request.
    pub handle: u8,
    /// Neighbours heard (re)transmitting this broadcast.
    pub heard: HeardNeighbors,
}

/// Broadcasts waiting for their next transmission deadline.
#[cfg(feature = "router")]
pub(crate) struct BroadcastTxTable {
    pub entries: heapless::Vec<PendingBroadcast, MAX_PENDING_BROADCASTS>,
}

#[cfg(feature = "router")]
impl BroadcastTxTable {
    pub const fn new() -> Self {
        Self {
            entries: heapless::Vec::new(),
        }
    }

    /// Whether a broadcast that has not been put on air yet would be
    /// accepted by [`Self::schedule`].
    pub fn can_schedule(&self) -> bool {
        !self.entries.is_full() || self.entries.iter().any(|e| e.sent)
    }

    /// Entries still waiting for their first transmission. Only these can
    /// make the schedule refuse a new broadcast.
    fn unsent(&self) -> usize {
        self.entries.iter().filter(|e| !e.sent).count()
    }

    /// Whether a queued Route Request forward may take an entry now.
    ///
    /// A forward is held back while scheduling it would leave no entry for
    /// an ordinary relay: Route Request forwards wait in their own queue,
    /// whereas a relay that finds the schedule full is lost. One discovery
    /// flood heard over many neighbours therefore cannot crowd out a
    /// Device_annce or a ZDO request broadcast arriving at the same time.
    pub fn can_schedule_route_request(&self) -> bool {
        self.unsent() + 1 < MAX_PENDING_BROADCASTS
    }

    /// Unsent Route Request forwards, for the schedule-full diagnostic.
    pub fn unsent_route_requests(&self) -> usize {
        self.entries.iter().filter(|e| e.rreq && !e.sent).count()
    }

    /// Hold a broadcast for its next transmission.
    ///
    /// A broadcast that has not been on air yet outranks the optional
    /// retransmissions of one that has: with no free entry it displaces a
    /// transmitted broadcast (an ordinary one before a Route Request, whose
    /// retries are unconditional). A broadcast that was already transmitted
    /// never displaces anything, and one still waiting for its first
    /// transmission is never displaced.
    pub fn schedule(&mut self, pending: PendingBroadcast) -> bool {
        if self.entries.is_full() && !pending.sent {
            let victim = self
                .entries
                .iter()
                .position(|e| e.sent && !e.rreq)
                .or_else(|| self.entries.iter().position(|e| e.sent));
            if let Some(index) = victim {
                self.entries.swap_remove(index);
            }
        }
        self.entries.push(pending).is_ok()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

// ── Route Request forwarding records ──────────────────────────

/// Maximum route-request forwarding records.
///
/// One entry per (originator, route request ID) pair currently being
/// propagated. Sized like the route discovery table: a router only has to
/// remember the discoveries that are still inside their lifetime.
#[cfg(feature = "router")]
pub(crate) const MAX_RREQ_RECORDS: usize = 8;

/// Lifetime of a route-request forwarding record, in seconds.
///
/// `nwkRouteDiscoveryTime` is 10 s; the record has to outlive the discovery it
/// describes so a late duplicate of the *same* request cannot restart the
/// propagation after the broadcast transaction record has already expired
/// (BTR entries live 9 s).
#[cfg(feature = "router")]
const RREQ_RECORD_LIFETIME_SECS: u8 = 12;
#[cfg(feature = "router")]
const MAX_RREQ_SENDERS: usize = crate::neighbor::MAX_NEIGHBORS;

/// A route request this device has already acted upon.
///
/// Keyed by the *original* NWK originator and the route request ID carried in
/// the command payload — the pair that identifies one route discovery across
/// every hop it is propagated over. The NWK sequence number cannot be used for
/// this: a retry from the originator carries a fresh sequence number, so the
/// broadcast transaction record no longer suppresses it.
#[cfg(feature = "router")]
#[derive(Debug, Clone, Copy)]
pub(crate) struct RreqRecord {
    originator: ShortAddress,
    route_request_id: u8,
    /// Immediate neighbors whose copies were accepted at the current best
    /// cost. Retained so their interleaved MAC retries stay suppressed.
    senders: [ShortAddress; MAX_RREQ_SENDERS],
    sender_count: u8,
    /// Best (lowest) accumulated cost this request has arrived with.
    forward_cost: u8,
    expiry: u8,
    active: bool,
}

#[cfg(feature = "router")]
impl RreqRecord {
    const fn empty() -> Self {
        Self {
            originator: ShortAddress(0xFFFF),
            route_request_id: 0,
            senders: [ShortAddress(0xFFFF); MAX_RREQ_SENDERS],
            sender_count: 0,
            forward_cost: 0xFF,
            expiry: 0,
            active: false,
        }
    }
}

/// Route request forwarding records — deduplicates route discoveries per
/// (originator, route request ID), path cost, and immediate sender.
///
/// Compiled to zero capacity without the `router` feature, where nothing may
/// be forwarded in the first place.
#[cfg(feature = "router")]
pub(crate) struct RreqRecordTable {
    entries: [RreqRecord; MAX_RREQ_RECORDS],
}

#[cfg(feature = "router")]
impl RreqRecordTable {
    pub(crate) const fn new() -> Self {
        Self {
            entries: [RreqRecord::empty(); MAX_RREQ_RECORDS],
        }
    }

    /// Decide whether a route request may be acted upon, recording it.
    ///
    /// Returns `true` for a request that has not been seen inside the record
    /// lifetime, a lower-cost copy, or an equal-cost copy from another
    /// neighbor. R22 drops only a strictly more expensive path, while the
    /// sender set lets NWK suppress repeated MAC transmissions of the same
    /// copy without hiding an equal-cost alternate path.
    pub(crate) fn admit(
        &mut self,
        originator: ShortAddress,
        route_request_id: u8,
        sender: ShortAddress,
        forward_cost: u8,
    ) -> bool {
        if let Some(entry) = self.entries.iter_mut().find(|e| {
            e.active && e.originator == originator && e.route_request_id == route_request_id
        }) {
            if forward_cost > entry.forward_cost {
                return false;
            }
            if forward_cost < entry.forward_cost {
                entry.senders[0] = sender;
                entry.sender_count = 1;
            } else {
                let sender_count = usize::from(entry.sender_count);
                if entry.senders[..sender_count].contains(&sender) {
                    return false;
                }
                if sender_count == entry.senders.len() {
                    return false;
                }
                entry.senders[sender_count] = sender;
                entry.sender_count += 1;
            }
            entry.forward_cost = forward_cost;
            entry.expiry = RREQ_RECORD_LIFETIME_SECS;
            return true;
        }

        let slot = match self.entries.iter_mut().find(|entry| !entry.active) {
            Some(slot) => slot,
            // A live route-discovery entry cannot be evicted: without a free
            // entry this device has no routing capacity for another request.
            None => return false,
        };
        *slot = RreqRecord {
            originator,
            route_request_id,
            senders: {
                let mut senders = [ShortAddress(0xFFFF); MAX_RREQ_SENDERS];
                senders[0] = sender;
                senders
            },
            sender_count: 1,
            forward_cost,
            expiry: RREQ_RECORD_LIFETIME_SECS,
            active: true,
        };
        true
    }

    /// Forget a request that could not allocate its corresponding routing
    /// state. A device without both table entries has no routing capacity and
    /// must not retain a half-created discovery.
    pub(crate) fn remove(&mut self, originator: ShortAddress, route_request_id: u8) {
        if let Some(entry) = self.entries.iter_mut().find(|entry| {
            entry.active
                && entry.originator == originator
                && entry.route_request_id == route_request_id
        }) {
            entry.active = false;
        }
    }

    /// Age entries. Call every second.
    pub(crate) fn age(&mut self) {
        for entry in self.entries.iter_mut().filter(|e| e.active) {
            entry.expiry = entry.expiry.saturating_sub(1);
            if entry.expiry == 0 {
                entry.active = false;
            }
        }
    }

    /// Best cost recorded for a route request, while the record is still live.
    pub(crate) fn recorded_cost(
        &self,
        originator: ShortAddress,
        route_request_id: u8,
    ) -> Option<u8> {
        self.entries
            .iter()
            .find(|e| {
                e.active && e.originator == originator && e.route_request_id == route_request_id
            })
            .map(|e| e.forward_cost)
    }
}

#[cfg(feature = "router")]
impl Default for RreqRecordTable {
    fn default() -> Self {
        Self::new()
    }
}

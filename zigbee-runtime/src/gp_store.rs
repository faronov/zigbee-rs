//! Durable Green Power Proxy Table.
//!
//! GP 1.1 requires the Proxy Table, including each GPD's security frame
//! counter, to survive a reboot. This module is the opt-in persistence for
//! the runtime's [`zigbee_gp::proxy::Proxy`]:
//!
//! - [`PersistentGpProxyTable`] is a bounded snapshot of every Proxy Table
//!   entry in the GP 1.1 Proxy Table attribute encoding (Table 39), bound to
//!   the network's extended PAN ID so a snapshot is never applied to another
//!   network;
//! - [`GpProxyJournal`] is an atomic two-sector flash journal of those
//!   snapshots (CRC, commit marker, read-back verification, generation
//!   ordering; an interrupted write or erase leaves the previous snapshot).
//!   A change confined to frame counters is appended as 32-byte counter
//!   records after the last full 1 KiB record instead of a new full record;
//! - [`ZigbeeDevice::restore_gp_proxy_table`],
//!   [`ZigbeeDevice::save_gp_proxy_table_if_dirty`] and
//!   [`ZigbeeDevice::clear_persisted_gp_proxy_table`] are the lifecycle.
//!
//! With `green-power-sink` the same snapshot and journal also carry the
//! combo's Sink Table (see [`GpProxyJournal`]); journals written without it
//! load unchanged.
//!
//! The proxy marks its table dirty when an entry changes and, for incoming
//! GPD frame counters, only every
//! [`ProxyConfig::counter_persist_stride`](zigbee_gp::proxy::ProxyConfig)
//! frames, which bounds flash wear. On restore it skips each protected
//! entry's counter ahead by `stride - 1`, the most it can have accepted
//! since the last write, so no frame seen before a power loss is accepted
//! again; the price is up to `stride - 1` new frames per GPD rejected as
//! stale after a reboot. The only remaining window is a frame accepted
//! after its write was triggered but before the journal write in the same
//! router loop pass completed.

use embedded_storage::nor_flash::NorFlash;
use zigbee_gp::proxy::{MAX_ENTRY_ENCODED_LEN, ProxyEntry};
use zigbee_mac::MacDriver;
use zigbee_types::IeeeAddress;

use crate::ZigbeeDevice;
use crate::green_power::GP_PROXY_TABLE_ENTRIES;
#[cfg(feature = "green-power-sink")]
use crate::green_power::GP_SINK_TABLE_ENTRIES;
use crate::role::DeviceRole;
use crate::security_journal::crc32;
#[cfg(feature = "green-power-sink")]
use zigbee_gp::sink::{MAX_SINK_ENTRY_ENCODED_LEN, SinkEntry};

/// Largest encoded snapshot payload: an entry count, then every entry as a
/// length byte followed by its Proxy Table attribute encoding.
pub const MAX_ENCODED_GP_PROXY_TABLE_LEN: usize =
    1 + GP_PROXY_TABLE_ENTRIES * (1 + MAX_ENTRY_ENCODED_LEN);

/// Largest encoded Sink Table payload: an entry count, then every entry as a
/// length byte followed by its Sink Table attribute encoding.
#[cfg(feature = "green-power-sink")]
pub const MAX_ENCODED_GP_SINK_TABLE_LEN: usize =
    1 + GP_SINK_TABLE_ENTRIES * (1 + MAX_SINK_ENTRY_ENCODED_LEN);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpStoreError {
    /// Flash access failed or the configured geometry is unusable.
    Hardware,
    /// A stored snapshot is malformed or the live table cannot be encoded.
    Corrupt,
    /// The stored table does not fit the live Proxy Table.
    Full,
    /// The 32-bit journal generation is exhausted.
    GenerationExhausted,
    /// A non-empty snapshot belongs to another network.
    ForeignNetwork,
}

/// Bounded, network-bound snapshot of a Proxy Table.
#[derive(Clone, PartialEq, Eq)]
pub struct PersistentGpProxyTable {
    extended_pan_id: IeeeAddress,
    len: usize,
    payload: [u8; MAX_ENCODED_GP_PROXY_TABLE_LEN],
    /// Bit `i`: entry `i`'s frame counter was written exactly
    /// ([`zigbee_gp::counter`]); clear restores it batched.
    exact: u32,
    /// The combo's Sink Table, same layout (count, then length-prefixed
    /// Sink Table attribute entries).
    #[cfg(feature = "green-power-sink")]
    sink_len: usize,
    #[cfg(feature = "green-power-sink")]
    sink_payload: [u8; SINK_PAYLOAD_CAPACITY],
    /// Exact-counter bits of the Sink Table entries.
    #[cfg(feature = "green-power-sink")]
    sink_exact: u32,
}

impl core::fmt::Debug for PersistentGpProxyTable {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // The payload carries GPD keys: never print it.
        let mut f = f.debug_struct("PersistentGpProxyTable");
        f.field("extended_pan_id", &self.extended_pan_id)
            .field("entries", &self.payload[0]);
        #[cfg(feature = "green-power-sink")]
        f.field("sink_entries", &self.sink_payload[0]);
        f.finish_non_exhaustive()
    }
}

impl Default for PersistentGpProxyTable {
    fn default() -> Self {
        Self::empty([0; 8])
    }
}

impl PersistentGpProxyTable {
    /// A snapshot holding no entries.
    pub const fn empty(extended_pan_id: IeeeAddress) -> Self {
        Self {
            extended_pan_id,
            len: 1,
            payload: [0; MAX_ENCODED_GP_PROXY_TABLE_LEN],
            exact: 0,
            #[cfg(feature = "green-power-sink")]
            sink_len: 1,
            #[cfg(feature = "green-power-sink")]
            sink_payload: [0; SINK_PAYLOAD_CAPACITY],
            #[cfg(feature = "green-power-sink")]
            sink_exact: 0,
        }
    }

    /// Encode `entries` for the network `extended_pan_id`.
    ///
    /// A protected entry without a key is left out. Its key field would be
    /// zeros, which firmware up to 0.1.11 takes for a key anyone knows, and
    /// without the key nothing of the GPD is forwarded. After a restart the
    /// GPD is unknown: each sink that paired it has to send its GP Pairing
    /// again, not only the one that brings the key.
    pub fn capture(
        extended_pan_id: IeeeAddress,
        entries: &[ProxyEntry],
    ) -> Result<Self, GpStoreError> {
        let mut snapshot = Self::empty(extended_pan_id);
        if entries.len() > GP_PROXY_TABLE_ENTRIES {
            return Err(GpStoreError::Full);
        }
        let mut at = 1;
        let usable = |e: &&ProxyEntry| !e.security_level.is_protected() || e.key.is_some();
        for (index, entry) in entries.iter().filter(usable).enumerate() {
            snapshot.payload[0] = index as u8 + 1;
            let out = &mut snapshot.payload[at + 1..at + 1 + MAX_ENTRY_ENCODED_LEN];
            let n = entry
                .encode_stored(out)
                .map_err(|_| GpStoreError::Corrupt)?;
            snapshot.payload[at] = n as u8;
            snapshot.exact |= u32::from(entry.counter_exact()) << index;
            at += 1 + n;
        }
        snapshot.len = at;
        Ok(snapshot)
    }

    /// Rebuild a snapshot from its stored parts, checking that the payload
    /// divides into its entries.
    pub fn from_parts(extended_pan_id: IeeeAddress, payload: &[u8]) -> Result<Self, GpStoreError> {
        Self::validate_payload(payload)?;
        let mut snapshot = Self::empty(extended_pan_id);
        snapshot.set_validated(extended_pan_id, payload);
        Ok(snapshot)
    }

    /// Validate a stored payload in place, without a snapshot-sized copy.
    fn validate_payload(payload: &[u8]) -> Result<(), GpStoreError> {
        if payload.is_empty() || payload.len() > MAX_ENCODED_GP_PROXY_TABLE_LEN {
            return Err(GpStoreError::Corrupt);
        }
        if payload[0] as usize > GP_PROXY_TABLE_ENTRIES {
            return Err(GpStoreError::Corrupt);
        }
        split_entries(payload).try_for_each(|entry| entry.map(|_| ()))
    }

    /// Overwrite with a payload [`validate_payload`](Self::validate_payload)
    /// accepted.
    fn set_validated(&mut self, extended_pan_id: IeeeAddress, payload: &[u8]) {
        self.extended_pan_id = extended_pan_id;
        self.payload[..payload.len()].copy_from_slice(payload);
        self.len = payload.len();
        self.exact = 0;
    }

    /// Whether every Proxy Table entry of `payload` is understood.
    fn readable(payload: &[u8]) -> bool {
        split_entries(payload)
            .flatten()
            .all(|entry| decode_entry(entry, ProxyEntry::decode).is_some())
    }

    /// Remove the Proxy Table entries that are not understood.
    fn drop_unreadable(&mut self) {
        let (mut read, mut write, mut kept, mut exact) = (1, 1, 0usize, 0);
        for index in 0..self.len() {
            let next = read + 1 + self.payload[read] as usize;
            if decode_entry(&self.payload[read + 1..next], ProxyEntry::decode).is_some() {
                self.payload.copy_within(read..next, write);
                exact = set_bit(exact, kept, self.exact >> index & 1 != 0);
                write += next - read;
                kept += 1;
            }
            read = next;
        }
        self.payload[0] = kept as u8;
        self.len = write;
        self.exact = exact;
    }

    /// Exact-counter bits of the Proxy Table entries (bit `i`: entry `i`).
    pub fn exact_counters(&self) -> u32 {
        self.exact
    }

    /// Whether any Proxy Table (or Sink Table) entry has an exact counter.
    pub fn has_exact_counters(&self) -> bool {
        #[cfg(feature = "green-power-sink")]
        if self.sink_exact != 0 {
            return true;
        }
        self.exact != 0
    }

    pub fn extended_pan_id(&self) -> IeeeAddress {
        self.extended_pan_id
    }

    /// Number of stored entries.
    pub fn len(&self) -> usize {
        self.payload[0] as usize
    }

    /// Whether the snapshot holds no Proxy Table (and, with
    /// `green-power-sink`, no Sink Table) entry.
    pub fn is_empty(&self) -> bool {
        #[cfg(feature = "green-power-sink")]
        if self.sink_len() != 0 {
            return false;
        }
        self.len() == 0
    }

    pub fn payload(&self) -> &[u8] {
        &self.payload[..self.len]
    }

    /// Decode the stored entries. An entry that is not understood is left
    /// out; a malformed payload yields [`GpStoreError::Corrupt`].
    ///
    /// Firmware up to 0.1.11 kept the alias of a commissioned group for the
    /// whole entry. With that group as the only sink there is no other use
    /// for it, so it is moved to the group.
    pub fn entries(&self) -> impl Iterator<Item = Result<ProxyEntry, GpStoreError>> + '_ {
        split_entries(self.payload())
            .enumerate()
            .filter_map(|(index, bytes)| {
                let exact = self.exact >> index & 1 != 0;
                bytes
                    .map(|b| decode_entry(b, ProxyEntry::decode))
                    .map(|e| e.map(|e| move_group_alias(e).with_counter_exact(exact)))
                    .transpose()
            })
    }
}

/// See [`PersistentGpProxyTable::entries`].
fn move_group_alias(mut entry: ProxyEntry) -> ProxyEntry {
    if !entry.derived_group
        && entry.unicast_sinks.is_empty()
        && let [group] = &mut entry.groups[..]
        && group.alias.is_none()
    {
        group.alias = entry.assigned_alias.take();
    }
    entry
}

/// Locates the GPD ID and frame counter of one encoded entry.
type LocateEntry = fn(&[u8]) -> zigbee_gp::Result<(core::ops::Range<usize>, Option<usize>)>;
/// The key of one encoded, protected entry.
type EntryKey = fn(&[u8]) -> Option<[u8; 16]>;

fn proxy_key(entry: &[u8]) -> Option<[u8; 16]> {
    decode_entry(entry, ProxyEntry::decode)
        .filter(|e| e.security_level.is_protected())
        .and_then(|e| e.key)
}

#[cfg(feature = "green-power-sink")]
fn sink_key(entry: &[u8]) -> Option<[u8; 16]> {
    decode_entry(entry, SinkEntry::decode)
        .filter(|e| e.security_level.is_protected())
        .and_then(|e| e.key)
}

/// The frame counter one record knows of a GPD and its key.
struct KnownCounter {
    /// CRC32 of the GPD ID and of the key.
    of: [u32; 2],
    counter: u32,
    exact: bool,
}

/// The counters of the protected entries of one table payload.
struct KnownCounters<const N: usize>(heapless::Vec<KnownCounter, N>);

impl<const N: usize> KnownCounters<N> {
    /// Offset and identity of the counter of entry `index` in `payload`.
    fn find(
        payload: &[u8],
        index: usize,
        locate: LocateEntry,
        key: EntryKey,
    ) -> Option<(usize, [u32; 2])> {
        let at = split_entries(payload)
            .flatten()
            .take(index)
            .fold(1, |at, entry| at + 1 + entry.len());
        let entry = split_entries(payload).nth(index)?.ok()?;
        let (id, counter) = locate(entry).ok()?;
        let of = [crc32(&entry[id]), crc32(&key(entry)?)];
        Some((at + 1 + counter?, of))
    }

    fn of(payload: &[u8], exact: u32, locate: LocateEntry, key: EntryKey) -> Self {
        let mut known = heapless::Vec::new();
        for index in 0..payload[0] as usize {
            if let Some((at, of)) = Self::find(payload, index, locate, key) {
                let _ = known.push(KnownCounter {
                    of,
                    counter: counter_at(payload, at),
                    exact: exact >> index & 1 != 0,
                });
            }
        }
        Self(known)
    }

    /// Raise the counters of `payload` to the known ones. One that either
    /// side stored batched may have been passed without a write: it stays
    /// batched.
    fn raise(&self, payload: &mut [u8], exact: &mut u32, locate: LocateEntry, key: EntryKey) {
        for index in 0..payload[0] as usize {
            let Some((at, of)) = Self::find(payload, index, locate, key) else {
                continue;
            };
            if let Some(known) = self.0.iter().find(|k| k.of == of) {
                let counter = counter_at(payload, at).max(known.counter);
                payload[at..at + 4].copy_from_slice(&counter.to_le_bytes());
                *exact = set_bit(*exact, index, *exact >> index & 1 != 0 && known.exact);
            }
        }
    }
}

fn counter_at(payload: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([
        payload[at],
        payload[at + 1],
        payload[at + 2],
        payload[at + 3],
    ])
}

/// The encoded entries of a non-empty table payload;
/// [`GpStoreError::Corrupt`] ends one that does not divide into them.
fn split_entries(payload: &[u8]) -> impl Iterator<Item = Result<&[u8], GpStoreError>> + '_ {
    let mut at = 1usize;
    let mut left = payload[0] as usize;
    core::iter::from_fn(move || {
        if left == 0 && at == payload.len() {
            return None;
        }
        let entry = payload
            .get(at)
            .filter(|_| left != 0)
            .and_then(|&n| payload.get(at + 1..at + 1 + n as usize));
        let Some(entry) = entry else {
            left = 0;
            at = payload.len();
            return Some(Err(GpStoreError::Corrupt));
        };
        left -= 1;
        at += 1 + entry.len();
        Some(Ok(entry))
    })
}

/// Decode one stored entry. `None` when its content is not understood
/// (written by other firmware): the entries around it are still good.
fn decode_entry<E>(bytes: &[u8], decode: fn(&[u8]) -> zigbee_gp::Result<(E, usize)>) -> Option<E> {
    let (entry, used) = decode(bytes).ok()?;
    (used == bytes.len()).then_some(entry)
}

#[cfg(feature = "green-power-sink")]
impl PersistentGpProxyTable {
    /// Add the Sink Table `entries` to a snapshot.
    pub fn with_sink(mut self, entries: &[SinkEntry]) -> Result<Self, GpStoreError> {
        if entries.len() > GP_SINK_TABLE_ENTRIES {
            return Err(GpStoreError::Full);
        }
        self.sink_payload[0] = entries.len() as u8;
        self.sink_exact = 0;
        let mut at = 1;
        for (index, entry) in entries.iter().enumerate() {
            let out = &mut self.sink_payload[at + 1..at + 1 + MAX_SINK_ENTRY_ENCODED_LEN];
            let n = entry
                .encode_stored(out)
                .map_err(|_| GpStoreError::Corrupt)?;
            self.sink_payload[at] = n as u8;
            self.sink_exact |= u32::from(entry.counter_exact()) << index;
            at += 1 + n;
        }
        self.sink_len = at;
        Ok(self)
    }

    /// Number of stored Sink Table entries.
    pub fn sink_len(&self) -> usize {
        self.sink_payload[0] as usize
    }

    pub fn sink_payload(&self) -> &[u8] {
        &self.sink_payload[..self.sink_len]
    }

    /// Decode the stored Sink Table entries, like [`entries`](Self::entries).
    pub fn sink_entries(&self) -> impl Iterator<Item = Result<SinkEntry, GpStoreError>> + '_ {
        split_entries(self.sink_payload())
            .enumerate()
            .filter_map(|(index, bytes)| {
                let exact = self.sink_exact >> index & 1 != 0;
                bytes
                    .map(|b| decode_entry(b, SinkEntry::decode))
                    .map(|e| e.map(|e| e.with_counter_exact(exact)))
                    .transpose()
            })
    }

    /// Exact-counter bits of the Sink Table entries.
    pub fn sink_exact_counters(&self) -> u32 {
        self.sink_exact
    }

    /// Validate a stored Sink Table payload in place.
    fn validate_sink_payload(payload: &[u8]) -> Result<(), GpStoreError> {
        if payload.is_empty() || payload.len() > MAX_ENCODED_GP_SINK_TABLE_LEN {
            return Err(GpStoreError::Corrupt);
        }
        if payload[0] as usize > GP_SINK_TABLE_ENTRIES {
            return Err(GpStoreError::Corrupt);
        }
        split_entries(payload).try_for_each(|entry| entry.map(|_| ()))
    }

    fn set_sink_validated(&mut self, payload: &[u8]) {
        self.sink_payload[..payload.len()].copy_from_slice(payload);
        self.sink_len = payload.len();
        self.sink_exact = 0;
    }
}

/// Durable storage for one [`PersistentGpProxyTable`].
pub trait GpProxyStore {
    /// Load the newest snapshot into `snapshot`; `Ok(false)` leaves it
    /// untouched when nothing is stored.
    fn load_into(&mut self, snapshot: &mut PersistentGpProxyTable) -> Result<bool, GpStoreError>;
    fn store(&mut self, snapshot: &PersistentGpProxyTable) -> Result<(), GpStoreError>;
}

/// Volatile store for tests and products without a GP partition.
#[derive(Default)]
pub struct RamGpProxyStore {
    snapshot: Option<PersistentGpProxyTable>,
    pub writes: usize,
}

impl RamGpProxyStore {
    pub const fn new() -> Self {
        Self {
            snapshot: None,
            writes: 0,
        }
    }
}

impl GpProxyStore for RamGpProxyStore {
    fn load_into(&mut self, snapshot: &mut PersistentGpProxyTable) -> Result<bool, GpStoreError> {
        match &self.snapshot {
            Some(stored) => {
                snapshot.clone_from(stored);
                Ok(true)
            }
            None => Ok(false),
        }
    }

    fn store(&mut self, snapshot: &PersistentGpProxyTable) -> Result<(), GpStoreError> {
        self.snapshot = Some(snapshot.clone());
        self.writes += 1;
        Ok(())
    }
}

/// Erase-unit size assumed for each journal sector.
pub const GP_PROXY_JOURNAL_SECTOR_SIZE: usize = 4096;
/// Size of one GP Proxy Table journal slot.
pub const GP_PROXY_JOURNAL_SLOT_SIZE: usize = 1024;
/// Size of one compact frame-counter record.
pub const GP_COUNTER_RECORD_SIZE: usize = 32;

const RECORD_MAGIC: [u8; 4] = *b"ZBGP";
const RECORD_VERSION: u8 = 1;
const RECORD_EPID_OFFSET: usize = 12;
const RECORD_PAYLOAD_OFFSET: usize = 20;
const RECORD_CRC_OFFSET: usize = GP_PROXY_JOURNAL_SLOT_SIZE - 12;
const RECORD_COMMIT_OFFSET: usize = GP_PROXY_JOURNAL_SLOT_SIZE - 8;
const RECORD_COMMIT: [u8; 4] = *b"CMIT";

// Compact counter record: magic, version, entry index, 2 reserved bytes,
// base generation, GPD ID tag, frame counter, CRC32 of bytes 0..20, then
// the commit marker at 24..28; 28..32 stay erased.
const COUNTER_MAGIC: [u8; 4] = *b"ZBGC";
/// Sink Table record magic (`green-power-sink`). A sink record has the
/// full-record layout and immediately precedes, in the same sector, the
/// Proxy Table record of the same generation.
#[cfg(feature = "green-power-sink")]
const SINK_RECORD_MAGIC: [u8; 4] = *b"ZBGS";
/// Byte 7 of a Proxy Table record (zero, and not checked, in the original
/// format): set when a sink record of the same generation precedes it. A
/// lone sink record left by an interrupted pair write is never paired with a
/// later Proxy Table record that reuses its generation.
#[cfg(feature = "green-power-sink")]
const RECORD_PAIRED_WITH_SINK: u8 = 0x01;
/// Counter records of Sink Table entries carry this bit in the entry index;
/// firmware without the sink ignores them (index beyond its table).
#[cfg(feature = "green-power-sink")]
const SINK_COUNTER_INDEX: u8 = 0x80;
const COUNTER_VERSION: u8 = 1;
/// Counter record byte 6 (written zero, and never read, before adaptive
/// persistence): flags of the stored counter.
const COUNTER_FLAGS_OFFSET: usize = 6;
/// The counter was written exactly: restore it as is, not skipped ahead.
/// Firmware that ignores the byte restores it batched, which is safe.
const COUNTER_FLAG_EXACT: u8 = 0x01;
const COUNTER_CRC_OFFSET: usize = 20;

/// `bits` with bit `index` set to `value`.
const fn set_bit(bits: u32, index: usize, value: bool) -> u32 {
    if value {
        bits | 1 << index
    } else {
        bits & !(1 << index)
    }
}
const COUNTER_COMMIT_OFFSET: usize = 24;

const _: () = assert!(RECORD_PAYLOAD_OFFSET + MAX_ENCODED_GP_PROXY_TABLE_LEN <= RECORD_CRC_OFFSET);
const _: () = assert!(GP_PROXY_JOURNAL_SLOT_SIZE.is_multiple_of(GP_COUNTER_RECORD_SIZE));
const _: () = assert!(GP_PROXY_TABLE_ENTRIES <= u8::MAX as usize);
const _: () = assert!(GP_PROXY_TABLE_ENTRIES <= u32::BITS as usize);
#[cfg(feature = "green-power-sink")]
const _: () = assert!(RECORD_PAYLOAD_OFFSET + MAX_ENCODED_GP_SINK_TABLE_LEN <= RECORD_CRC_OFFSET);
#[cfg(feature = "green-power-sink")]
const _: () = assert!(GP_SINK_TABLE_ENTRIES < SINK_COUNTER_INDEX as usize);
#[cfg(feature = "green-power-sink")]
const _: () = assert!(GP_SINK_TABLE_ENTRIES <= u32::BITS as usize);
#[cfg(feature = "green-power-sink")]
const _: () = assert!(GP_PROXY_TABLE_ENTRIES < SINK_COUNTER_INDEX as usize);

/// Where each entry's GPD ID tag and frame counter sit in a snapshot
/// payload. A zero counter offset means the entry carries no counter (or is
/// not understood).
#[cfg(not(feature = "green-power-sink"))]
struct PayloadLayout {
    entries: usize,
    tags: [u32; GP_PROXY_TABLE_ENTRIES],
    counter_at: [u16; GP_PROXY_TABLE_ENTRIES],
}

#[cfg(not(feature = "green-power-sink"))]
impl PayloadLayout {
    /// Lay out a payload [`PersistentGpProxyTable::validate_payload`]
    /// accepted.
    fn of(payload: &[u8]) -> Result<Self, GpStoreError> {
        let mut layout = Self {
            entries: payload[0] as usize,
            tags: [0; GP_PROXY_TABLE_ENTRIES],
            counter_at: [0; GP_PROXY_TABLE_ENTRIES],
        };
        if layout.entries > GP_PROXY_TABLE_ENTRIES {
            return Err(GpStoreError::Corrupt);
        }
        let mut at = 1usize;
        for index in 0..layout.entries {
            let n = *payload.get(at).ok_or(GpStoreError::Corrupt)? as usize;
            let entry = payload
                .get(at + 1..at + 1 + n)
                .ok_or(GpStoreError::Corrupt)?;
            if let Ok((id, Some(counter))) = ProxyEntry::encoded_layout(entry) {
                layout.tags[index] = crc32(&entry[id]);
                layout.counter_at[index] = (at + 1 + counter) as u16;
            }
            at += 1 + n;
        }
        Ok(layout)
    }

    fn counter(&self, payload: &[u8], index: usize) -> Option<u32> {
        let at = self.counter_at[index] as usize;
        (at != 0).then(|| {
            u32::from_le_bytes([
                payload[at],
                payload[at + 1],
                payload[at + 2],
                payload[at + 3],
            ])
        })
    }

    /// Whether payload byte `at` belongs to a frame counter.
    fn in_counter(&self, at: usize) -> bool {
        self.counter_at[..self.entries]
            .iter()
            .any(|&c| c != 0 && (c as usize..c as usize + 4).contains(&at))
    }
}

/// With `green-power-sink` one layout type serves both tables: where each
/// entry's GPD ID tag and frame counter sit in a Proxy Table or Sink Table
/// payload (zero counter offset: no counter).
#[cfg(feature = "green-power-sink")]
struct EntryLayout {
    entries: usize,
    tags: [u32; LAYOUT_ENTRIES],
    counter_at: [u16; LAYOUT_ENTRIES],
}

#[cfg(feature = "green-power-sink")]
const LAYOUT_ENTRIES: usize = if GP_PROXY_TABLE_ENTRIES > GP_SINK_TABLE_ENTRIES {
    GP_PROXY_TABLE_ENTRIES
} else {
    GP_SINK_TABLE_ENTRIES
};

#[cfg(feature = "green-power-sink")]
type PayloadLayout = EntryLayout;

#[cfg(feature = "green-power-sink")]
impl EntryLayout {
    /// Lay out a Proxy Table payload.
    fn of(payload: &[u8]) -> Result<Self, GpStoreError> {
        Self::walk(payload, GP_PROXY_TABLE_ENTRIES, ProxyEntry::encoded_layout)
    }

    /// Lay out a Sink Table payload.
    fn of_sink(payload: &[u8]) -> Result<Self, GpStoreError> {
        Self::walk(payload, GP_SINK_TABLE_ENTRIES, SinkEntry::encoded_layout)
    }

    #[inline(never)]
    fn walk(payload: &[u8], max: usize, locate: LocateEntry) -> Result<Self, GpStoreError> {
        let mut layout = Self {
            entries: *payload.first().ok_or(GpStoreError::Corrupt)? as usize,
            tags: [0; LAYOUT_ENTRIES],
            counter_at: [0; LAYOUT_ENTRIES],
        };
        if layout.entries > max {
            return Err(GpStoreError::Corrupt);
        }
        let mut at = 1usize;
        for index in 0..layout.entries {
            let n = *payload.get(at).ok_or(GpStoreError::Corrupt)? as usize;
            let entry = payload
                .get(at + 1..at + 1 + n)
                .ok_or(GpStoreError::Corrupt)?;
            if let Ok((id, Some(counter))) = locate(entry) {
                layout.tags[index] = crc32(&entry[id]);
                layout.counter_at[index] = (at + 1 + counter) as u16;
            }
            at += 1 + n;
        }
        Ok(layout)
    }

    fn counter(&self, payload: &[u8], index: usize) -> Option<u32> {
        let at = self.counter_at[index] as usize;
        (at != 0).then(|| {
            u32::from_le_bytes([
                payload[at],
                payload[at + 1],
                payload[at + 2],
                payload[at + 3],
            ])
        })
    }

    /// Whether payload byte `at` belongs to a frame counter.
    fn in_counter(&self, at: usize) -> bool {
        self.counter_at[..self.entries]
            .iter()
            .any(|&c| c != 0 && (c as usize..c as usize + 4).contains(&at))
    }
}

/// The Sink Table record of the newest full record.
#[cfg(feature = "green-power-sink")]
#[derive(Clone, Copy)]
struct SinkBase {
    /// Slot of the sink record (the Proxy Table record's slot - 1).
    slot: u8,
    /// Encoded Sink Table payload length.
    len: u16,
    /// Effective frame counter of each Sink Table entry.
    counters: [u32; GP_SINK_TABLE_ENTRIES],
    /// Effective exact-counter bit of each Sink Table entry.
    exact: u32,
}

/// Where a full Proxy Table record is.
#[derive(Clone, Copy)]
struct Place {
    generation: u32,
    sector: usize,
    slot: usize,
    len: usize,
}

/// The newest full record and the counter records appended after it.
#[derive(Clone, Copy)]
struct Base {
    generation: u32,
    sector: u8,
    slot: u8,
    /// Encoded payload length of the full record.
    len: u16,
    /// Sector offset of the next erased counter record unit.
    append: u16,
    /// Effective frame counter of each entry: the full record's value
    /// overlaid by the newest counter record for that entry.
    counters: [u32; GP_PROXY_TABLE_ENTRIES],
    /// Effective exact-counter bit of each entry (a full record: none).
    exact: u32,
    /// The Sink Table record paired with this full record, if any.
    #[cfg(feature = "green-power-sink")]
    sink: Option<SinkBase>,
}

/// Atomic two-sector journal of GP Proxy Table snapshots.
///
/// A structural change appends a full CRC-protected record (1 KiB slot) to
/// the next erased slot of the current sector, writing its commit marker
/// last and verifying the whole slot by read-back. A full sector rolls over
/// by erasing the other sector, so an interrupted erase or write always
/// leaves the previous snapshot.
///
/// A snapshot that differs from the stored one only in frame counters is
/// written as compact 32-byte counter records appended after the full
/// record, one per changed entry, each bound to the full record's
/// generation and to its GPD by a tag; the newest one wins on load. Only
/// when the sector has no room for them is a full record written. An
/// unchanged snapshot is not written at all. Journals holding only full
/// records (the original format) load unchanged; firmware without counter
/// record support ignores them and restores the full record's counters.
///
/// `green-power-sink`: a snapshot with Sink Table entries is written as two
/// consecutive slots of one sector, a `ZBGS` sink record (same layout as the
/// full record) and then the `ZBGP` Proxy Table record of the same
/// generation, flagged as paired in its (formerly zero, unchecked) byte 7;
/// its commit marker commits both. Load pairs a flagged newest `ZBGP` record
/// with the `ZBGS` record of the same generation in the slot before it;
/// anything else (no flag, a torn pair, a journal written without the sink)
/// means an empty Sink Table. Sink entry frame counters use counter
/// records with bit 7 set in the entry index. A snapshot without sink
/// entries is written exactly as without the feature. Firmware without the
/// sink ignores `ZBGS` slots and sink counter records, so its Proxy Table
/// still loads.
pub struct GpProxyJournal<S, const SECTOR_SIZE: usize = GP_PROXY_JOURNAL_SECTOR_SIZE> {
    storage: S,
    sectors: [u32; 2],
    /// Newest committed full record, once scanned.
    current: Option<Base>,
    scanned: bool,
}

impl<S: NorFlash, const SECTOR_SIZE: usize> GpProxyJournal<S, SECTOR_SIZE> {
    const SLOTS_PER_SECTOR: usize = SECTOR_SIZE / GP_PROXY_JOURNAL_SLOT_SIZE;
    /// Whether the flash can program counter records (body, then commit).
    const COUNTER_RECORDS: bool = COUNTER_COMMIT_OFFSET.is_multiple_of(S::WRITE_SIZE)
        && RECORD_COMMIT.len().is_multiple_of(S::WRITE_SIZE)
        && GP_COUNTER_RECORD_SIZE.is_multiple_of(S::READ_SIZE);

    pub const fn new(storage: S, first_sector: u32, second_sector: u32) -> Self {
        assert!(SECTOR_SIZE >= GP_PROXY_JOURNAL_SLOT_SIZE);
        assert!(SECTOR_SIZE.is_multiple_of(GP_PROXY_JOURNAL_SLOT_SIZE));
        assert!(SECTOR_SIZE <= u16::MAX as usize);
        Self {
            storage,
            sectors: [first_sector, second_sector],
            current: None,
            scanned: false,
        }
    }

    pub fn into_storage(self) -> S {
        self.storage
    }

    pub const fn storage(&self) -> &S {
        &self.storage
    }

    /// Start of the sector with the newest snapshot, after a load or a store
    /// that succeeded and found or wrote one. The other sector only holds older
    /// ones: a store may use this to erase it ahead of time.
    pub fn newest_sector(&self) -> Option<u32> {
        self.current
            .as_ref()
            .map(|base| self.sectors[usize::from(base.sector)])
    }

    fn geometry_ok(&self) -> bool {
        self.sectors[0].abs_diff(self.sectors[1]) >= SECTOR_SIZE as u32
            && S::READ_SIZE != 0
            && S::WRITE_SIZE != 0
            && S::ERASE_SIZE != 0
            && GP_PROXY_JOURNAL_SLOT_SIZE.is_multiple_of(S::READ_SIZE)
            && RECORD_COMMIT_OFFSET.is_multiple_of(S::WRITE_SIZE)
            && RECORD_COMMIT.len().is_multiple_of(S::WRITE_SIZE)
            && SECTOR_SIZE.is_multiple_of(S::ERASE_SIZE)
            && self.sectors.iter().all(|sector| {
                (*sector as usize).is_multiple_of(S::ERASE_SIZE)
                    && (*sector as usize)
                        .checked_add(SECTOR_SIZE)
                        .is_some_and(|end| end <= self.storage.capacity())
            })
    }

    fn slot_address(&self, sector: usize, slot: usize) -> u32 {
        self.sectors[sector] + (slot * GP_PROXY_JOURNAL_SLOT_SIZE) as u32
    }

    fn read_slot(
        &mut self,
        sector: usize,
        slot: usize,
        record: &mut [u8; GP_PROXY_JOURNAL_SLOT_SIZE],
    ) -> Result<(), GpStoreError> {
        let address = self.slot_address(sector, slot);
        self.storage
            .read(address, record)
            .map_err(|_| GpStoreError::Hardware)
    }

    /// Generation and payload length of a committed, CRC-valid record.
    #[cfg(not(feature = "green-power-sink"))]
    fn header(record: &[u8; GP_PROXY_JOURNAL_SLOT_SIZE]) -> Option<(u32, usize)> {
        if record[0..4] != RECORD_MAGIC
            || record[4] != RECORD_VERSION
            || record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4] != RECORD_COMMIT
        {
            return None;
        }
        let len = u16::from_le_bytes([record[5], record[6]]) as usize;
        if len == 0 || len > MAX_ENCODED_GP_PROXY_TABLE_LEN {
            return None;
        }
        let crc = u32::from_le_bytes([
            record[RECORD_CRC_OFFSET],
            record[RECORD_CRC_OFFSET + 1],
            record[RECORD_CRC_OFFSET + 2],
            record[RECORD_CRC_OFFSET + 3],
        ]);
        if crc32(&record[..RECORD_CRC_OFFSET]) != crc {
            return None;
        }
        Some((
            u32::from_le_bytes([record[8], record[9], record[10], record[11]]),
            len,
        ))
    }

    /// Entry index, GPD ID tag, frame counter and exact flag of a committed,
    /// CRC-valid counter record bound to the full record `generation`.
    fn counter_record(unit: &[u8], generation: u32) -> Option<(usize, u32, u32, bool)> {
        let word =
            |at: usize| u32::from_le_bytes([unit[at], unit[at + 1], unit[at + 2], unit[at + 3]]);
        (unit[0..4] == COUNTER_MAGIC
            && unit[4] == COUNTER_VERSION
            && unit[COUNTER_COMMIT_OFFSET..COUNTER_COMMIT_OFFSET + 4] == RECORD_COMMIT
            && crc32(&unit[..COUNTER_CRC_OFFSET]) == word(COUNTER_CRC_OFFSET)
            && word(8) == generation)
            .then(|| {
                (
                    unit[5] as usize,
                    word(12),
                    word(16),
                    unit[COUNTER_FLAGS_OFFSET] & COUNTER_FLAG_EXACT != 0,
                )
            })
    }

    /// The newest valid full record of which every entry is understood, and
    /// the newest of which not. Equal generations prefer scan order.
    #[inline(never)]
    fn find_newest(&mut self) -> Result<(Option<Place>, Option<Place>), GpStoreError> {
        if !self.geometry_ok() {
            return Err(GpStoreError::Hardware);
        }
        let mut record = [0u8; GP_PROXY_JOURNAL_SLOT_SIZE];
        let mut readable: Option<Place> = None;
        let mut partial: Option<Place> = None;
        for sector in 0..2 {
            for slot in 0..Self::SLOTS_PER_SECTOR {
                self.read_slot(sector, slot, &mut record)?;
                let Some((generation, len)) = Self::header(&record) else {
                    continue;
                };
                let payload = &record[RECORD_PAYLOAD_OFFSET..RECORD_PAYLOAD_OFFSET + len];
                if PersistentGpProxyTable::validate_payload(payload).is_err() {
                    continue;
                }
                let newest = if PersistentGpProxyTable::readable(payload) {
                    &mut readable
                } else {
                    &mut partial
                };
                if newest.is_none_or(|n| generation > n.generation) {
                    *newest = Some(Place {
                        generation,
                        sector,
                        slot,
                        len,
                    });
                }
            }
        }
        Ok((readable, partial))
    }

    /// Scan both sectors, copying the newest valid snapshot, with the
    /// newest counter record of each entry applied, into `snapshot` (when
    /// given).
    fn scan(
        &mut self,
        snapshot: Option<&mut PersistentGpProxyTable>,
    ) -> Result<bool, GpStoreError> {
        self.current = None;
        self.scanned = false;
        let (readable, partial) = self.find_newest()?;
        let (newest, other) = match (readable, partial) {
            (None, None) => {
                self.scanned = true;
                return Ok(false);
            }
            // Of one generation, the readable record is the later one:
            // firmware up to 0.1.11 went on from the last one it could read.
            (Some(r), Some(p)) if p.generation == r.generation => (r, partial),
            (Some(r), Some(p)) if p.generation > r.generation => (p, readable),
            (None, Some(p)) => (p, None),
            (Some(r), _) => {
                self.read_table(r, snapshot)?;
                return Ok(true);
            }
        };
        match snapshot {
            Some(snapshot) => self.reconcile(newest, other, snapshot)?,
            None => self.read_table(newest, None)?,
        }
        Ok(true)
    }

    /// Load `newest` into `snapshot` when it, or the `other` record of its
    /// generation, has an entry that is not understood.
    ///
    /// Firmware up to 0.1.11 rejects such a record, goes on from the newest
    /// one it can read and counts there. So the counters are raised to those
    /// of `other` (same network, GPD and key), and what is understood is
    /// stored again, which either firmware reads.
    #[inline(never)]
    fn reconcile(
        &mut self,
        newest: Place,
        other: Option<Place>,
        snapshot: &mut PersistentGpProxyTable,
    ) -> Result<(), GpStoreError> {
        if let Some(other) = other {
            self.read_table(other, Some(snapshot))?;
        }
        let network = other.map(|_| snapshot.extended_pan_id);
        let proxy = KnownCounters::<GP_PROXY_TABLE_ENTRIES>::of(
            snapshot.payload(),
            snapshot.exact,
            ProxyEntry::encoded_layout,
            proxy_key,
        );
        #[cfg(feature = "green-power-sink")]
        let sink = KnownCounters::<GP_SINK_TABLE_ENTRIES>::of(
            snapshot.sink_payload(),
            snapshot.sink_exact,
            SinkEntry::encoded_layout,
            sink_key,
        );
        self.read_table(newest, Some(snapshot))?;
        if network == Some(snapshot.extended_pan_id) {
            proxy.raise(
                &mut snapshot.payload[..snapshot.len],
                &mut snapshot.exact,
                ProxyEntry::encoded_layout,
                proxy_key,
            );
            #[cfg(feature = "green-power-sink")]
            sink.raise(
                &mut snapshot.sink_payload[..snapshot.sink_len],
                &mut snapshot.sink_exact,
                SinkEntry::encoded_layout,
                sink_key,
            );
            // Next to `newest` first: the new record may need the sector of
            // `other`.
            self.commit_counters(snapshot)?;
        }
        snapshot.drop_unreadable();
        self.commit(snapshot)
    }

    /// Make the full record at `place` the current one and load it, with the
    /// newest counter record of each entry applied, into `snapshot`.
    #[inline(never)]
    fn read_table(
        &mut self,
        place: Place,
        mut snapshot: Option<&mut PersistentGpProxyTable>,
    ) -> Result<(), GpStoreError> {
        let Place {
            generation,
            sector,
            slot,
            len,
        } = place;
        self.current = None;
        self.scanned = false;
        let mut record = [0u8; GP_PROXY_JOURNAL_SLOT_SIZE];

        // The sink record of this generation sits in the slot before it.
        #[cfg(feature = "green-power-sink")]
        let (mut sink, sink_layout) =
            self.scan_sink(sector, slot, generation, &mut record, &mut snapshot)?;
        self.read_slot(sector, slot, &mut record)?;
        let payload = &record[RECORD_PAYLOAD_OFFSET..RECORD_PAYLOAD_OFFSET + len];
        let layout = PayloadLayout::of(payload)?;
        let mut base = Base {
            generation,
            sector: sector as u8,
            slot: slot as u8,
            len: len as u16,
            append: SECTOR_SIZE as u16,
            counters: [0; GP_PROXY_TABLE_ENTRIES],
            exact: 0,
            #[cfg(feature = "green-power-sink")]
            sink: None,
        };
        for index in 0..layout.entries {
            base.counters[index] = layout.counter(payload, index).unwrap_or(0);
        }
        if let Some(snapshot) = snapshot.as_deref_mut() {
            let mut extended_pan_id = [0u8; 8];
            extended_pan_id.copy_from_slice(&record[RECORD_EPID_OFFSET..RECORD_EPID_OFFSET + 8]);
            snapshot.set_validated(extended_pan_id, payload);
        }

        if Self::COUNTER_RECORDS {
            'walk: for unit_slot in slot + 1..Self::SLOTS_PER_SECTOR {
                self.read_slot(sector, unit_slot, &mut record)?;
                for (unit_index, unit) in record.chunks_exact(GP_COUNTER_RECORD_SIZE).enumerate() {
                    if unit.iter().all(|byte| *byte == 0xFF) {
                        base.append = (unit_slot * GP_PROXY_JOURNAL_SLOT_SIZE
                            + unit_index * GP_COUNTER_RECORD_SIZE)
                            as u16;
                        break 'walk;
                    }
                    // Torn or foreign units are skipped.
                    if let Some((index, tag, counter, exact)) =
                        Self::counter_record(unit, generation)
                        && index < layout.entries
                        && layout.counter_at[index] != 0
                        && layout.tags[index] == tag
                    {
                        base.counters[index] = counter;
                        base.exact = set_bit(base.exact, index, exact);
                    }
                    #[cfg(feature = "green-power-sink")]
                    if let (Some(sink), Some((index, tag, counter, exact))) =
                        (sink.as_mut(), Self::counter_record(unit, generation))
                        && index & SINK_COUNTER_INDEX as usize != 0
                    {
                        let index = index & !(SINK_COUNTER_INDEX as usize);
                        if index < sink_layout.entries
                            && sink_layout.counter_at[index] != 0
                            && sink_layout.tags[index] == tag
                        {
                            sink.counters[index] = counter;
                            sink.exact = set_bit(sink.exact, index, exact);
                        }
                    }
                }
            }
            if let Some(snapshot) = snapshot {
                snapshot.exact = base.exact;
                for index in 0..layout.entries {
                    let at = layout.counter_at[index] as usize;
                    if at != 0 {
                        snapshot.payload[at..at + 4]
                            .copy_from_slice(&base.counters[index].to_le_bytes());
                    }
                }
                #[cfg(feature = "green-power-sink")]
                if let Some(sink) = &sink {
                    snapshot.sink_exact = sink.exact;
                    for index in 0..sink_layout.entries {
                        let at = sink_layout.counter_at[index] as usize;
                        if at != 0 {
                            snapshot.sink_payload[at..at + 4]
                                .copy_from_slice(&sink.counters[index].to_le_bytes());
                        }
                    }
                }
            }
        }
        #[cfg(feature = "green-power-sink")]
        {
            base.sink = sink;
        }
        self.current = Some(base);
        self.scanned = true;
        Ok(())
    }

    /// First fully erased slot of `sector` from slot `from`.
    fn first_erased_slot(
        &mut self,
        sector: usize,
        from: usize,
    ) -> Result<Option<usize>, GpStoreError> {
        let mut record = [0u8; GP_PROXY_JOURNAL_SLOT_SIZE];
        for slot in from..Self::SLOTS_PER_SECTOR {
            self.read_slot(sector, slot, &mut record)?;
            if record.iter().all(|byte| *byte == 0xFF) {
                return Ok(Some(slot));
            }
        }
        Ok(None)
    }

    #[cfg(not(feature = "green-power-sink"))]
    fn write_record(
        &mut self,
        sector: usize,
        slot: usize,
        generation: u32,
        snapshot: &PersistentGpProxyTable,
    ) -> Result<(), GpStoreError> {
        let payload = snapshot.payload();
        let mut record = [0xFFu8; GP_PROXY_JOURNAL_SLOT_SIZE];
        record[0..4].copy_from_slice(&RECORD_MAGIC);
        record[4] = RECORD_VERSION;
        record[5..7].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        record[7] = 0;
        record[8..12].copy_from_slice(&generation.to_le_bytes());
        record[RECORD_EPID_OFFSET..RECORD_EPID_OFFSET + 8]
            .copy_from_slice(&snapshot.extended_pan_id);
        record[RECORD_PAYLOAD_OFFSET..RECORD_PAYLOAD_OFFSET + payload.len()]
            .copy_from_slice(payload);
        let crc = crc32(&record[..RECORD_CRC_OFFSET]);
        record[RECORD_CRC_OFFSET..RECORD_CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());

        let address = self.slot_address(sector, slot);
        self.storage
            .write(address, &record[..RECORD_COMMIT_OFFSET])
            .map_err(|_| GpStoreError::Hardware)?;
        record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4].copy_from_slice(&RECORD_COMMIT);
        self.storage
            .write(
                address + RECORD_COMMIT_OFFSET as u32,
                &record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4],
            )
            .map_err(|_| GpStoreError::Hardware)?;

        // Verify in place, reusing the record buffer's comparison window.
        let mut chunk = [0u8; 64];
        for (index, expected) in record.chunks(chunk.len()).enumerate() {
            let at = address + (index * chunk.len()) as u32;
            let window = &mut chunk[..expected.len()];
            self.storage
                .read(at, window)
                .map_err(|_| GpStoreError::Hardware)?;
            if window != expected {
                return Err(GpStoreError::Hardware);
            }
        }
        Ok(())
    }

    /// Whether the stored full record equals `snapshot` in everything but
    /// the frame counters (network, length and every other byte).
    #[cfg(not(feature = "green-power-sink"))]
    fn same_structure(
        &mut self,
        base: &Base,
        snapshot: &PersistentGpProxyTable,
        layout: &PayloadLayout,
    ) -> Result<bool, GpStoreError> {
        let payload = snapshot.payload();
        if base.len as usize != payload.len() {
            return Ok(false);
        }
        let address = self.slot_address(base.sector as usize, base.slot as usize);
        let mut epid = [0u8; 8];
        self.storage
            .read(address + RECORD_EPID_OFFSET as u32, &mut epid)
            .map_err(|_| GpStoreError::Hardware)?;
        if epid != snapshot.extended_pan_id {
            return Ok(false);
        }
        let mut chunk = [0u8; 64];
        for (index, expected) in payload.chunks(chunk.len()).enumerate() {
            let start = index * chunk.len();
            let window = &mut chunk[..expected.len()];
            self.storage
                .read(address + (RECORD_PAYLOAD_OFFSET + start) as u32, window)
                .map_err(|_| GpStoreError::Hardware)?;
            let differs = window
                .iter()
                .zip(expected)
                .enumerate()
                .any(|(i, (stored, new))| stored != new && !layout.in_counter(start + i));
            if differs {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Append one counter record at `base.append`, verified by read-back.
    /// `Ok(false)`: the unit is not erased, write a full record instead.
    fn write_counter_record(
        &mut self,
        base: &Base,
        index: usize,
        tag: u32,
        (counter, exact): (u32, bool),
    ) -> Result<bool, GpStoreError> {
        let address = self.sectors[base.sector as usize] + base.append as u32;
        let mut unit = [0u8; GP_COUNTER_RECORD_SIZE];
        self.storage
            .read(address, &mut unit)
            .map_err(|_| GpStoreError::Hardware)?;
        if unit.iter().any(|byte| *byte != 0xFF) {
            return Ok(false);
        }
        unit[0..4].copy_from_slice(&COUNTER_MAGIC);
        unit[4] = COUNTER_VERSION;
        unit[5] = index as u8;
        unit[COUNTER_FLAGS_OFFSET] = if exact { COUNTER_FLAG_EXACT } else { 0 };
        unit[7] = 0;
        unit[8..12].copy_from_slice(&base.generation.to_le_bytes());
        unit[12..16].copy_from_slice(&tag.to_le_bytes());
        unit[16..20].copy_from_slice(&counter.to_le_bytes());
        let crc = crc32(&unit[..COUNTER_CRC_OFFSET]);
        unit[COUNTER_CRC_OFFSET..COUNTER_COMMIT_OFFSET].copy_from_slice(&crc.to_le_bytes());
        self.storage
            .write(address, &unit[..COUNTER_COMMIT_OFFSET])
            .map_err(|_| GpStoreError::Hardware)?;
        unit[COUNTER_COMMIT_OFFSET..COUNTER_COMMIT_OFFSET + 4].copy_from_slice(&RECORD_COMMIT);
        self.storage
            .write(
                address + COUNTER_COMMIT_OFFSET as u32,
                &unit[COUNTER_COMMIT_OFFSET..COUNTER_COMMIT_OFFSET + 4],
            )
            .map_err(|_| GpStoreError::Hardware)?;
        let mut check = [0u8; GP_COUNTER_RECORD_SIZE];
        self.storage
            .read(address, &mut check)
            .map_err(|_| GpStoreError::Hardware)?;
        if check != unit {
            return Err(GpStoreError::Hardware);
        }
        Ok(true)
    }

    /// Persist a counter-only change (a counter or its exact flag) as
    /// counter records. `Ok(false)` when a full record is needed
    /// (structural change or no room).
    fn commit_counters(&mut self, snapshot: &PersistentGpProxyTable) -> Result<bool, GpStoreError> {
        let Some(mut base) = self.current else {
            return Ok(false);
        };
        if !Self::COUNTER_RECORDS {
            return Ok(false);
        }
        let payload = snapshot.payload();
        let layout = PayloadLayout::of(payload)?;
        if !self.same_structure(&base, snapshot, &layout)? {
            return Ok(false);
        }
        #[cfg(feature = "green-power-sink")]
        let sink_layout = EntryLayout::of_sink(snapshot.sink_payload())?;
        #[cfg(feature = "green-power-sink")]
        if !self.same_sink_structure(&base, snapshot, &sink_layout)? {
            return Ok(false);
        }
        // (counter, exact) of entry `index` when it differs from `stored`.
        let changed_at = |layout: &PayloadLayout,
                          payload: &[u8],
                          exact: u32,
                          index: usize,
                          counters: &[u32],
                          stored_exact: u32|
         -> Option<(u32, bool)> {
            let counter = layout.counter(payload, index)?;
            let flag = exact >> index & 1 != 0;
            (counter != counters[index] || flag != (stored_exact >> index & 1 != 0))
                .then_some((counter, flag))
        };
        let changed = (0..layout.entries)
            .filter(|&index| {
                changed_at(
                    &layout,
                    payload,
                    snapshot.exact,
                    index,
                    &base.counters,
                    base.exact,
                )
                .is_some()
            })
            .count();
        #[cfg(feature = "green-power-sink")]
        let changed = changed
            + base.sink.map_or(0, |sink| {
                (0..sink_layout.entries)
                    .filter(|&index| {
                        changed_at(
                            &sink_layout,
                            snapshot.sink_payload(),
                            snapshot.sink_exact,
                            index,
                            &sink.counters,
                            sink.exact,
                        )
                        .is_some()
                    })
                    .count()
            });
        if base.append as usize + changed * GP_COUNTER_RECORD_SIZE > SECTOR_SIZE {
            return Ok(false);
        }
        for index in 0..layout.entries {
            let Some(value) = changed_at(
                &layout,
                payload,
                snapshot.exact,
                index,
                &base.counters,
                base.exact,
            ) else {
                continue;
            };
            if !self.write_counter_record(&base, index, layout.tags[index], value)? {
                return Ok(false);
            }
            base.counters[index] = value.0;
            base.exact = set_bit(base.exact, index, value.1);
            base.append += GP_COUNTER_RECORD_SIZE as u16;
            self.current = Some(base);
        }
        #[cfg(feature = "green-power-sink")]
        if let Some(mut sink) = base.sink {
            let sink_payload = snapshot.sink_payload();
            for index in 0..sink_layout.entries {
                let Some(value) = changed_at(
                    &sink_layout,
                    sink_payload,
                    snapshot.sink_exact,
                    index,
                    &sink.counters,
                    sink.exact,
                ) else {
                    continue;
                };
                let unit_index = SINK_COUNTER_INDEX as usize | index;
                if !self.write_counter_record(&base, unit_index, sink_layout.tags[index], value)? {
                    return Ok(false);
                }
                sink.counters[index] = value.0;
                sink.exact = set_bit(sink.exact, index, value.1);
                base.append += GP_COUNTER_RECORD_SIZE as u16;
                base.sink = Some(sink);
                self.current = Some(base);
            }
        }
        Ok(true)
    }

    fn erase_sector(&mut self, sector: usize) -> Result<(), GpStoreError> {
        let start = self.sectors[sector];
        self.storage
            .erase(start, start + SECTOR_SIZE as u32)
            .map_err(|_| GpStoreError::Hardware)
    }

    fn commit(&mut self, snapshot: &PersistentGpProxyTable) -> Result<(), GpStoreError> {
        if !self.scanned {
            self.scan(None)?;
        }
        if self.commit_counters(snapshot)? {
            return Ok(());
        }
        // A full record restores every counter batched; exact ones are
        // re-asserted by counter records right after it, so leave room for
        // them in the same sector.
        let reassert = snapshot.has_exact_counters() && Self::SLOTS_PER_SECTOR > 1;
        self.commit_full(snapshot, reassert)?;
        if reassert {
            // No room (or a failure) leaves them batched, which is safe.
            self.commit_counters(snapshot)?;
        }
        Ok(())
    }

    fn commit_full(
        &mut self,
        snapshot: &PersistentGpProxyTable,
        reassert: bool,
    ) -> Result<(), GpStoreError> {
        #[cfg(feature = "green-power-sink")]
        if snapshot.sink_len() != 0 {
            return self.commit_with_sink(snapshot, reassert);
        }
        let (generation, sector, slot) = match self.current {
            Some(base) => {
                let generation = base
                    .generation
                    .checked_add(1)
                    .ok_or(GpStoreError::GenerationExhausted)?;
                let sector = base.sector as usize;
                match self.first_erased_slot(sector, base.slot as usize + 1)? {
                    Some(slot) if !reassert || slot + 1 < Self::SLOTS_PER_SECTOR => {
                        (generation, sector, slot)
                    }
                    _ => {
                        let target = 1 - sector;
                        self.erase_sector(target)?;
                        (generation, target, 0)
                    }
                }
            }
            None => {
                self.erase_sector(0)?;
                (0, 0, 0)
            }
        };
        self.write_record(sector, slot, generation, snapshot)?;
        let payload = snapshot.payload();
        let layout = PayloadLayout::of(payload)?;
        let mut base = Base {
            generation,
            sector: sector as u8,
            slot: slot as u8,
            len: payload.len() as u16,
            append: ((slot + 1) * GP_PROXY_JOURNAL_SLOT_SIZE) as u16,
            counters: [0; GP_PROXY_TABLE_ENTRIES],
            exact: 0,
            #[cfg(feature = "green-power-sink")]
            sink: None,
        };
        for index in 0..layout.entries {
            base.counters[index] = layout.counter(payload, index).unwrap_or(0);
        }
        self.current = Some(base);
        Ok(())
    }
}

#[cfg(feature = "green-power-sink")]
impl<S: NorFlash, const SECTOR_SIZE: usize> GpProxyJournal<S, SECTOR_SIZE> {
    /// Generation and payload length of a committed, CRC-valid record with
    /// `magic` and a payload of at most `max_len` bytes.
    #[inline(never)]
    fn record_header(
        record: &[u8; GP_PROXY_JOURNAL_SLOT_SIZE],
        magic: [u8; 4],
        max_len: usize,
    ) -> Option<(u32, usize)> {
        if record[0..4] != magic
            || record[4] != RECORD_VERSION
            || record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4] != RECORD_COMMIT
        {
            return None;
        }
        let len = u16::from_le_bytes([record[5], record[6]]) as usize;
        if len == 0 || len > max_len {
            return None;
        }
        let crc = u32::from_le_bytes([
            record[RECORD_CRC_OFFSET],
            record[RECORD_CRC_OFFSET + 1],
            record[RECORD_CRC_OFFSET + 2],
            record[RECORD_CRC_OFFSET + 3],
        ]);
        if crc32(&record[..RECORD_CRC_OFFSET]) != crc {
            return None;
        }
        Some((
            u32::from_le_bytes([record[8], record[9], record[10], record[11]]),
            len,
        ))
    }

    /// Generation and payload length of a committed, CRC-valid Proxy Table
    /// record.
    fn header(record: &[u8; GP_PROXY_JOURNAL_SLOT_SIZE]) -> Option<(u32, usize)> {
        Self::record_header(record, RECORD_MAGIC, MAX_ENCODED_GP_PROXY_TABLE_LEN)
    }

    /// Generation and payload length of a committed, CRC-valid sink record.
    fn sink_header(record: &[u8; GP_PROXY_JOURNAL_SLOT_SIZE]) -> Option<(u32, usize)> {
        Self::record_header(record, SINK_RECORD_MAGIC, MAX_ENCODED_GP_SINK_TABLE_LEN)
    }

    /// A full Proxy Table record on its own (no sink record before it).
    fn write_record(
        &mut self,
        sector: usize,
        slot: usize,
        generation: u32,
        snapshot: &PersistentGpProxyTable,
    ) -> Result<(), GpStoreError> {
        let epid = snapshot.extended_pan_id;
        self.write_pair_record(
            sector,
            slot,
            (RECORD_MAGIC, 0),
            generation,
            &epid,
            (snapshot.payload(), &[]),
        )
    }

    /// Whether the stored Proxy Table record equals `snapshot` in everything
    /// but the frame counters.
    fn same_structure(
        &mut self,
        base: &Base,
        snapshot: &PersistentGpProxyTable,
        layout: &PayloadLayout,
    ) -> Result<bool, GpStoreError> {
        let address = self.slot_address(base.sector as usize, base.slot as usize);
        let mut epid = [0u8; 8];
        self.storage
            .read(address + RECORD_EPID_OFFSET as u32, &mut epid)
            .map_err(|_| GpStoreError::Hardware)?;
        if epid != snapshot.extended_pan_id {
            return Ok(false);
        }
        self.same_payload(address, base.len, snapshot.payload(), layout)
    }

    /// Whether the record at `address` holds `payload` (stored length
    /// `stored_len`) up to the frame counter bytes of `layout`.
    #[inline(never)]
    fn same_payload(
        &mut self,
        address: u32,
        stored_len: u16,
        payload: &[u8],
        layout: &EntryLayout,
    ) -> Result<bool, GpStoreError> {
        if stored_len as usize != payload.len() {
            return Ok(false);
        }
        let mut chunk = [0u8; 64];
        for (index, expected) in payload.chunks(chunk.len()).enumerate() {
            let start = index * chunk.len();
            let window = &mut chunk[..expected.len()];
            self.storage
                .read(address + (RECORD_PAYLOAD_OFFSET + start) as u32, window)
                .map_err(|_| GpStoreError::Hardware)?;
            let differs = window
                .iter()
                .zip(expected)
                .enumerate()
                .any(|(i, (stored, new))| stored != new && !layout.in_counter(start + i));
            if differs {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Load the sink record paired with the Proxy Table record at
    /// (`sector`, `slot`) of `generation`, into `snapshot` when given.
    fn scan_sink(
        &mut self,
        sector: usize,
        slot: usize,
        generation: u32,
        record: &mut [u8; GP_PROXY_JOURNAL_SLOT_SIZE],
        snapshot: &mut Option<&mut PersistentGpProxyTable>,
    ) -> Result<(Option<SinkBase>, EntryLayout), GpStoreError> {
        let empty = EntryLayout {
            entries: 0,
            tags: [0; LAYOUT_ENTRIES],
            counter_at: [0; LAYOUT_ENTRIES],
        };
        if let Some(snapshot) = snapshot.as_deref_mut() {
            snapshot.set_sink_validated(&[0]);
            #[cfg(feature = "green-power-translation-table")]
            snapshot.set_translation_tail(&[]);
        }
        if slot == 0 {
            return Ok((None, empty));
        }
        self.read_slot(sector, slot, record)?;
        if record[7] != RECORD_PAIRED_WITH_SINK {
            return Ok((None, empty));
        }
        self.read_slot(sector, slot - 1, record)?;
        let Some((sink_generation, len)) = Self::sink_header(record) else {
            return Ok((None, empty));
        };
        let payload = &record[RECORD_PAYLOAD_OFFSET..RECORD_PAYLOAD_OFFSET + len];
        if sink_generation != generation
            || PersistentGpProxyTable::validate_sink_payload(payload).is_err()
        {
            return Ok((None, empty));
        }
        let layout = EntryLayout::of_sink(payload)?;
        let mut sink = SinkBase {
            slot: (slot - 1) as u8,
            len: len as u16,
            counters: [0; GP_SINK_TABLE_ENTRIES],
            exact: 0,
        };
        for index in 0..layout.entries {
            sink.counters[index] = layout.counter(payload, index).unwrap_or(0);
        }
        if let Some(snapshot) = snapshot.as_deref_mut() {
            snapshot.set_sink_validated(payload);
            #[cfg(feature = "green-power-translation-table")]
            snapshot.set_translation_tail(translations::stored_tail(record, len));
        }
        Ok((Some(sink), layout))
    }

    /// Whether the stored sink record equals the snapshot's Sink Table in
    /// everything but the frame counters (no sink record: an empty table).
    fn same_sink_structure(
        &mut self,
        base: &Base,
        snapshot: &PersistentGpProxyTable,
        layout: &EntryLayout,
    ) -> Result<bool, GpStoreError> {
        let Some(sink) = base.sink else {
            return Ok(snapshot.sink_len() == 0);
        };
        let address = self.slot_address(base.sector as usize, sink.slot as usize);
        #[cfg(feature = "green-power-translation-table")]
        if !self.same_translation_tail(address, sink.len, snapshot)? {
            return Ok(false);
        }
        self.same_payload(address, sink.len, snapshot.sink_payload(), layout)
    }

    /// Write one record of a pair (full-record layout; `kind` is the magic
    /// and byte 7), commit marker last, verified by read-back. `tail`
    /// follows the payload inside the CRC-covered record (a sink record's
    /// translation section); the header length counts the payload only.
    fn write_pair_record(
        &mut self,
        sector: usize,
        slot: usize,
        (magic, flags): ([u8; 4], u8),
        generation: u32,
        extended_pan_id: &IeeeAddress,
        (payload, tail): (&[u8], &[u8]),
    ) -> Result<(), GpStoreError> {
        let mut record = [0xFFu8; GP_PROXY_JOURNAL_SLOT_SIZE];
        record[0..4].copy_from_slice(&magic);
        record[4] = RECORD_VERSION;
        record[5..7].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        record[7] = flags;
        record[8..12].copy_from_slice(&generation.to_le_bytes());
        record[RECORD_EPID_OFFSET..RECORD_EPID_OFFSET + 8].copy_from_slice(extended_pan_id);
        record[RECORD_PAYLOAD_OFFSET..RECORD_PAYLOAD_OFFSET + payload.len()]
            .copy_from_slice(payload);
        let tail_at = RECORD_PAYLOAD_OFFSET + payload.len();
        record[tail_at..tail_at + tail.len()].copy_from_slice(tail);
        let crc = crc32(&record[..RECORD_CRC_OFFSET]);
        record[RECORD_CRC_OFFSET..RECORD_CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());
        let address = self.slot_address(sector, slot);
        self.storage
            .write(address, &record[..RECORD_COMMIT_OFFSET])
            .map_err(|_| GpStoreError::Hardware)?;
        record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4].copy_from_slice(&RECORD_COMMIT);
        self.storage
            .write(
                address + RECORD_COMMIT_OFFSET as u32,
                &record[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4],
            )
            .map_err(|_| GpStoreError::Hardware)?;
        let mut chunk = [0u8; 64];
        for (index, expected) in record.chunks(chunk.len()).enumerate() {
            let at = address + (index * chunk.len()) as u32;
            let window = &mut chunk[..expected.len()];
            self.storage
                .read(at, window)
                .map_err(|_| GpStoreError::Hardware)?;
            if window != expected {
                return Err(GpStoreError::Hardware);
            }
        }
        Ok(())
    }

    /// First slot `s >= from` of `sector` with slots `s` and `s + 1` erased.
    fn erased_slot_pair(
        &mut self,
        sector: usize,
        from: usize,
    ) -> Result<Option<usize>, GpStoreError> {
        let mut slot = from;
        while slot + 1 < Self::SLOTS_PER_SECTOR {
            let Some(first) = self.first_erased_slot(sector, slot)? else {
                return Ok(None);
            };
            if first + 1 >= Self::SLOTS_PER_SECTOR {
                return Ok(None);
            }
            if self.first_erased_slot(sector, first + 1)? == Some(first + 1) {
                return Ok(Some(first));
            }
            slot = first + 1;
        }
        Ok(None)
    }

    /// Full commit of a snapshot with Sink Table entries: sink record, then
    /// the Proxy Table record of the same generation in the next slot.
    fn commit_with_sink(
        &mut self,
        snapshot: &PersistentGpProxyTable,
        reassert: bool,
    ) -> Result<(), GpStoreError> {
        if Self::SLOTS_PER_SECTOR < 2 {
            return Err(GpStoreError::Hardware);
        }
        let (generation, sector, slot) = match self.current {
            Some(base) => {
                let generation = base
                    .generation
                    .checked_add(1)
                    .ok_or(GpStoreError::GenerationExhausted)?;
                let sector = base.sector as usize;
                match self.erased_slot_pair(sector, base.slot as usize + 1)? {
                    Some(slot) if !reassert || slot + 2 < Self::SLOTS_PER_SECTOR => {
                        (generation, sector, slot)
                    }
                    _ => {
                        let target = 1 - sector;
                        self.erase_sector(target)?;
                        (generation, target, 0)
                    }
                }
            }
            None => {
                self.erase_sector(0)?;
                (0, 0, 0)
            }
        };
        let epid = snapshot.extended_pan_id;
        self.write_pair_record(
            sector,
            slot,
            (SINK_RECORD_MAGIC, sink_record_flags(snapshot)),
            generation,
            &epid,
            (snapshot.sink_payload(), sink_record_tail(snapshot)),
        )?;
        self.write_pair_record(
            sector,
            slot + 1,
            (RECORD_MAGIC, RECORD_PAIRED_WITH_SINK),
            generation,
            &epid,
            (snapshot.payload(), &[]),
        )?;
        let payload = snapshot.payload();
        let layout = PayloadLayout::of(payload)?;
        let sink_payload = snapshot.sink_payload();
        let sink_layout = EntryLayout::of_sink(sink_payload)?;
        let mut base = Base {
            generation,
            sector: sector as u8,
            slot: (slot + 1) as u8,
            len: payload.len() as u16,
            append: ((slot + 2) * GP_PROXY_JOURNAL_SLOT_SIZE) as u16,
            counters: [0; GP_PROXY_TABLE_ENTRIES],
            exact: 0,
            sink: Some(SinkBase {
                slot: slot as u8,
                len: sink_payload.len() as u16,
                counters: [0; GP_SINK_TABLE_ENTRIES],
                exact: 0,
            }),
        };
        for index in 0..layout.entries {
            base.counters[index] = layout.counter(payload, index).unwrap_or(0);
        }
        if let Some(sink) = base.sink.as_mut() {
            for index in 0..sink_layout.entries {
                sink.counters[index] = sink_layout.counter(sink_payload, index).unwrap_or(0);
            }
        }
        self.current = Some(base);
        Ok(())
    }
}

/// Sink record byte 7: the record carries the translation section after
/// the Sink Table payload (`green-power-translation-table`). Zero, and not
/// checked, in journals written before it.
#[cfg(feature = "green-power-sink")]
const SINK_RECORD_HAS_TRANSLATIONS: u8 = 0x02;
/// Capacity of [`PersistentGpProxyTable`]'s Sink Table buffer: the payload
/// and, with `green-power-translation-table`, the translation section
/// behind it.
#[cfg(feature = "green-power-sink")]
const SINK_PAYLOAD_CAPACITY: usize = MAX_ENCODED_GP_SINK_TABLE_LEN + SINK_TAIL_CAPACITY;
#[cfg(all(
    feature = "green-power-sink",
    not(feature = "green-power-translation-table")
))]
const SINK_TAIL_CAPACITY: usize = 0;
#[cfg(feature = "green-power-translation-table")]
const SINK_TAIL_CAPACITY: usize = translations::MAX_TAIL_LEN;
#[cfg(feature = "green-power-translation-table")]
const _: () = assert!(
    RECORD_PAYLOAD_OFFSET + MAX_ENCODED_GP_SINK_TABLE_LEN + SINK_TAIL_CAPACITY <= RECORD_CRC_OFFSET
);

/// Byte 7 of a snapshot's sink record.
#[cfg(feature = "green-power-sink")]
fn sink_record_flags(snapshot: &PersistentGpProxyTable) -> u8 {
    if sink_record_tail(snapshot).is_empty() {
        0
    } else {
        SINK_RECORD_HAS_TRANSLATIONS
    }
}

/// The translation section written after a snapshot's Sink Table payload.
#[cfg(all(
    feature = "green-power-sink",
    not(feature = "green-power-translation-table")
))]
fn sink_record_tail(_: &PersistentGpProxyTable) -> &[u8] {
    &[]
}

#[cfg(feature = "green-power-translation-table")]
fn sink_record_tail(snapshot: &PersistentGpProxyTable) -> &[u8] {
    snapshot.translation_tail()
}

impl<S: NorFlash, const SECTOR_SIZE: usize> GpProxyStore for GpProxyJournal<S, SECTOR_SIZE> {
    fn load_into(&mut self, snapshot: &mut PersistentGpProxyTable) -> Result<bool, GpStoreError> {
        let result = self.scan(Some(snapshot));
        if result.is_err() {
            self.scanned = false;
            self.current = None;
        }
        result
    }

    fn store(&mut self, snapshot: &PersistentGpProxyTable) -> Result<(), GpStoreError> {
        let result = self.commit(snapshot);
        if result.is_err() {
            // Rescan before the next attempt instead of trusting the cache.
            self.scanned = false;
            self.current = None;
        }
        result
    }
}

impl<M: MacDriver, R: DeviceRole> ZigbeeDevice<M, R> {
    /// Restore the Proxy Table (and, with `green-power-sink`, the Sink Table)
    /// for the joined network and re-establish the GPEP group membership they
    /// require. Returns the number of restored entries of both tables.
    ///
    /// Call it whenever the device has a network again: after it restored its
    /// network state, after a rejoin, and after joining another one. After a
    /// rejoin the live tables are newer than the snapshot, which may lack a change
    /// of the last moment. They stay, and are saved if they changed: no pairing is
    /// lost, no removed one comes back, and no counter is skipped ahead for
    /// nothing. Live tables of another extended PAN ID are dropped, whether they
    /// were saved or not. A network that is left for good is cleared with
    /// [`clear_persisted_gp_proxy_table`](Self::clear_persisted_gp_proxy_table).
    ///
    /// An empty or
    /// missing snapshot leaves an empty table. A non-empty snapshot from
    /// another extended PAN ID is rejected with
    /// [`GpStoreError::ForeignNetwork`]; the caller then clears it with
    /// [`clear_persisted_gp_proxy_table`](Self::clear_persisted_gp_proxy_table).
    /// A stored entry this firmware does not understand is left out.
    pub fn restore_gp_proxy_table<S: GpProxyStore + ?Sized>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, GpStoreError> {
        let network = self.bdb.zdo().nwk().nib().extended_pan_id;
        if network != [0; 8] && network == self.green_power.network && self.gp_is_live() {
            self.gp_restore_groups();
            self.save_gp_proxy_table_if_dirty(store)?;
            let live = self.gp_proxy().entries().len();
            #[cfg(feature = "green-power-sink")]
            let live = live + self.gp_sink().entries().len();
            return Ok(live);
        }
        self.load_gp_proxy_table(store)
    }

    // Out of line: the snapshot must not lie on the stack below the one of the
    // save above.
    #[inline(never)]
    fn load_gp_proxy_table<S: GpProxyStore + ?Sized>(
        &mut self,
        store: &mut S,
    ) -> Result<usize, GpStoreError> {
        let mut snapshot = PersistentGpProxyTable::default();
        self.green_power.clear();
        // Nobody's until all is read: after an error the empty tables must not
        // pass for the newer ones.
        self.green_power.network = [0; 8];
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        if !store.load_into(&mut snapshot)? || snapshot.is_empty() {
            self.gp_take_dirty();
            self.green_power.network = extended_pan_id;
            return Ok(0);
        }
        if snapshot.extended_pan_id() != extended_pan_id {
            self.gp_take_dirty();
            return Err(GpStoreError::ForeignNetwork);
        }
        let mut restored = 0;
        for entry in snapshot.entries() {
            let entry = entry?;
            self.gp_proxy_mut()
                .restore(entry)
                .map_err(|_| GpStoreError::Full)?;
            restored += 1;
        }
        #[cfg(feature = "green-power-sink")]
        for entry in snapshot.sink_entries() {
            let entry = entry?;
            self.gp_sink_mut()
                .restore(entry)
                .map_err(|_| GpStoreError::Full)?;
            restored += 1;
        }
        #[cfg(feature = "green-power-translation-table")]
        snapshot.restore_translations(self.gp_sink_mut())?;
        let stored = snapshot.len();
        #[cfg(feature = "green-power-sink")]
        let stored = stored + snapshot.sink_len();
        if restored != stored {
            log::warn!("[GP] {} stored entries not understood", stored - restored);
        }
        self.gp_restore_groups();
        self.gp_take_dirty();
        self.green_power.network = extended_pan_id;
        Ok(restored)
    }

    /// Persist the Proxy Table when the proxy reported a change.
    ///
    /// Returns `Ok(true)` when a snapshot was written. A failed write keeps
    /// the table dirty so the next call retries it. Entries that belong to
    /// another network than the present one are not written:
    /// [`GpStoreError::ForeignNetwork`] until
    /// [`restore_gp_proxy_table`](Self::restore_gp_proxy_table) has run.
    pub fn save_gp_proxy_table_if_dirty<S: GpProxyStore + ?Sized>(
        &mut self,
        store: &mut S,
    ) -> Result<bool, GpStoreError> {
        if !self.gp_take_dirty() {
            return Ok(false);
        }
        let extended_pan_id = self.bdb.zdo().nwk().nib().extended_pan_id;
        let owner = self.green_power.network;
        if owner != [0; 8] && owner != extended_pan_id && self.gp_has_entries() {
            self.gp_mark_dirty();
            return Err(GpStoreError::ForeignNetwork);
        }
        #[cfg(not(feature = "green-power-sink"))]
        let result = PersistentGpProxyTable::capture(extended_pan_id, self.gp_proxy().entries())
            .and_then(|snapshot| store.store(&snapshot));
        #[cfg(all(
            feature = "green-power-sink",
            not(feature = "green-power-translation-table")
        ))]
        let result = PersistentGpProxyTable::capture(extended_pan_id, self.gp_proxy().entries())
            .and_then(|snapshot| snapshot.with_sink(self.gp_sink().entries()))
            .and_then(|snapshot| store.store(&snapshot));
        #[cfg(feature = "green-power-translation-table")]
        let result = PersistentGpProxyTable::capture(extended_pan_id, self.gp_proxy().entries())
            .and_then(|snapshot| snapshot.with_sink(self.gp_sink().entries()))
            .and_then(|mut snapshot| {
                snapshot.set_translations(self.gp_sink())?;
                store.store(&snapshot)
            });
        if result.is_err() {
            self.gp_mark_dirty();
        }
        result.map(|()| true)
    }

    /// Clear both the live and the durable Proxy Table.
    pub fn clear_persisted_gp_proxy_table<S: GpProxyStore + ?Sized>(
        &mut self,
        store: &mut S,
    ) -> Result<(), GpStoreError> {
        self.green_power.clear();
        store.store(&PersistentGpProxyTable::empty([0; 8]))?;
        self.gp_take_dirty();
        self.green_power.network = self.bdb.zdo().nwk().nib().extended_pan_id;
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use embedded_storage::nor_flash::{ErrorType, NorFlashErrorKind, ReadNorFlash};
    use zigbee_gp::types::{GpdId, KeyType, SecurityLevel};

    const EPID: IeeeAddress = [0x33; 8];
    const SECTOR: usize = GP_PROXY_JOURNAL_SECTOR_SIZE;

    fn entry(src_id: u32, counter: u32) -> ProxyEntry {
        let mut entry = ProxyEntry::new(GpdId::SrcId(src_id));
        entry.derived_group = true;
        entry.security_level = SecurityLevel::Encrypted;
        entry.key_type = KeyType::IndividualKey;
        entry.key = Some([0xA5; 16]);
        entry.frame_counter = counter;
        entry.groupcast_radius = 0xFF;
        entry
    }

    /// `entry` with a structural (non-counter) difference.
    fn entry_radius(src_id: u32, counter: u32, radius: u8) -> ProxyEntry {
        let mut entry = entry(src_id, counter);
        entry.groupcast_radius = radius;
        entry
    }

    fn capture(entries: &[ProxyEntry]) -> PersistentGpProxyTable {
        PersistentGpProxyTable::capture(EPID, entries).unwrap()
    }

    #[derive(Debug)]
    pub(crate) struct FlashError;

    impl embedded_storage::nor_flash::NorFlashError for FlashError {
        fn kind(&self) -> NorFlashErrorKind {
            NorFlashErrorKind::Other
        }
    }

    pub(crate) struct MockFlash {
        data: [u8; 2 * SECTOR],
        /// Successful program operations left before every write fails.
        pub(crate) programs_left: Option<usize>,
        pub(crate) unreadable: bool,
        erases: usize,
    }

    impl MockFlash {
        pub(crate) fn new() -> Self {
            Self {
                data: [0xFF; 2 * SECTOR],
                programs_left: None,
                unreadable: false,
                erases: 0,
            }
        }
    }

    impl ErrorType for MockFlash {
        type Error = FlashError;
    }

    impl ReadNorFlash for MockFlash {
        const READ_SIZE: usize = 1;

        fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), FlashError> {
            if self.unreadable {
                return Err(FlashError);
            }
            let start = offset as usize;
            bytes.copy_from_slice(
                self.data
                    .get(start..start + bytes.len())
                    .ok_or(FlashError)?,
            );
            Ok(())
        }

        fn capacity(&self) -> usize {
            self.data.len()
        }
    }

    impl NorFlash for MockFlash {
        const WRITE_SIZE: usize = 4;
        const ERASE_SIZE: usize = SECTOR;

        fn erase(&mut self, from: u32, to: u32) -> Result<(), FlashError> {
            self.erases += 1;
            self.data
                .get_mut(from as usize..to as usize)
                .ok_or(FlashError)?
                .fill(0xFF);
            Ok(())
        }

        fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), FlashError> {
            if let Some(left) = self.programs_left.as_mut() {
                if *left == 0 {
                    return Err(FlashError);
                }
                *left -= 1;
            }
            let start = offset as usize;
            let target = self
                .data
                .get_mut(start..start + bytes.len())
                .ok_or(FlashError)?;
            for (cell, byte) in target.iter_mut().zip(bytes) {
                // NOR programming only clears bits.
                *cell &= *byte;
            }
            Ok(())
        }
    }

    fn journal(flash: MockFlash) -> GpProxyJournal<MockFlash> {
        GpProxyJournal::new(flash, 0, SECTOR as u32)
    }

    fn load(journal: &mut GpProxyJournal<MockFlash>) -> Option<PersistentGpProxyTable> {
        let mut snapshot = PersistentGpProxyTable::default();
        journal
            .load_into(&mut snapshot)
            .unwrap()
            .then_some(snapshot)
    }

    fn counters(snapshot: &PersistentGpProxyTable) -> heapless::Vec<u32, 8> {
        snapshot
            .entries()
            .map(|entry| entry.unwrap().frame_counter)
            .collect()
    }

    fn exact_entry(src_id: u32, counter: u32) -> ProxyEntry {
        entry(src_id, counter).with_counter_exact(true)
    }

    fn exact_bits(snapshot: &PersistentGpProxyTable) -> heapless::Vec<bool, 8> {
        snapshot
            .entries()
            .map(|entry| entry.unwrap().counter_exact())
            .collect()
    }

    /// The exact-counter flag survives a full record (re-asserted by a
    /// counter record right after it), counter records and a reboot; a
    /// flag-only change is a counter record, not a full record.
    #[test]
    fn exact_counter_flags_round_trip_through_the_journal() {
        let mut journal = journal(MockFlash::new());
        let first = capture(&[exact_entry(1, 10), entry(2, 20)]);
        assert_eq!(first.exact_counters(), 0b01);
        journal.store(&first).unwrap();
        // Full record in slot 0, then one re-assert counter record.
        let slot = GP_PROXY_JOURNAL_SLOT_SIZE;
        assert_eq!(journal.storage.data[slot..slot + 4], *b"ZBGC");
        assert_eq!(
            journal.storage.data[slot + COUNTER_FLAGS_OFFSET],
            COUNTER_FLAG_EXACT
        );
        assert!(
            journal.storage.data[slot + GP_COUNTER_RECORD_SIZE..2 * slot]
                .iter()
                .all(|b| *b == 0xFF)
        );
        let mut rebooted =
            GpProxyJournal::<_, SECTOR>::new(journal.into_storage(), 0, SECTOR as u32);
        let loaded = load(&mut rebooted).unwrap();
        assert_eq!(exact_bits(&loaded).as_slice(), &[true, false]);
        assert_eq!(counters(&loaded).as_slice(), &[10, 20]);

        // The switch is pressed (exact, counter record); the sensor leaves
        // nothing to write; then the switch falls back to batched: a
        // flag-only change is one more counter record.
        rebooted
            .store(&capture(&[exact_entry(1, 11), entry(2, 20)]))
            .unwrap();
        rebooted
            .store(&capture(&[entry(1, 11), entry(2, 20)]))
            .unwrap();
        let data = &rebooted.storage.data;
        assert_eq!(data[slot + 2 * GP_COUNTER_RECORD_SIZE..][..4], *b"ZBGC");
        assert_eq!(
            data[slot + 2 * GP_COUNTER_RECORD_SIZE + COUNTER_FLAGS_OFFSET],
            0
        );
        assert_eq!(rebooted.storage.erases, 1);
        let mut again = GpProxyJournal::<_, SECTOR>::new(rebooted.into_storage(), 0, SECTOR as u32);
        let loaded = load(&mut again).unwrap();
        assert_eq!(exact_bits(&loaded).as_slice(), &[false, false]);
        assert_eq!(counters(&loaded).as_slice(), &[11, 20]);
        // Unchanged: nothing written.
        let before = again.storage.data;
        again
            .store(&capture(&[entry(1, 11), entry(2, 20)]))
            .unwrap();
        assert_eq!(again.storage.data, before);
    }

    /// A store that prepares the other sector relies on this.
    #[test]
    fn the_newest_sector_is_known_after_a_load_and_after_a_store() {
        let mut journal = GpProxyJournal::<_, SECTOR>::new(MockFlash::new(), 0, SECTOR as u32);
        assert_eq!(journal.newest_sector(), None);
        let mut snapshot = PersistentGpProxyTable::default();
        assert_eq!(journal.load_into(&mut snapshot), Ok(false));
        assert_eq!(journal.newest_sector(), None, "nothing is stored");
        for radius in 1..=9u8 {
            journal
                .store(&capture(&[entry_radius(1, 5, radius)]))
                .unwrap();
            let expected = u32::from((radius - 1) / 4 % 2) * SECTOR as u32;
            assert_eq!(journal.newest_sector(), Some(expected), "{radius}");
            let mut next =
                GpProxyJournal::<_, SECTOR>::new(journal.into_storage(), 0, SECTOR as u32);
            assert_eq!(next.load_into(&mut snapshot), Ok(true));
            assert_eq!(next.newest_sector(), Some(expected), "{radius}");
            journal = next;
        }
    }

    /// A journal without exact flags (the original format), and a torn
    /// re-assert record after a full record, both restore batched, which
    /// is always safe.
    #[test]
    fn missing_or_torn_exact_flags_restore_batched() {
        let legacy = capture(&[entry(1, 10)]);
        let mut flash = MockFlash::new();
        flash.data[..1024].copy_from_slice(&legacy_record(4, &legacy));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(
            exact_bits(&load(&mut journal).unwrap()).as_slice(),
            &[false]
        );

        // Power fails after the full record's commit, before the re-assert
        // record's commit marker.
        let mut flash = MockFlash::new();
        // Erase, then: full record body + commit, re-assert body only.
        flash.programs_left = Some(3);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let _ = journal.store(&capture(&[exact_entry(1, 10)]));
        let mut flash = journal.into_storage();
        flash.programs_left = None;
        let mut rebooted = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let loaded = load(&mut rebooted).unwrap();
        assert_eq!(counters(&loaded).as_slice(), &[10]);
        assert_eq!(exact_bits(&loaded).as_slice(), &[false]);
    }

    /// A full record never lands in a sector's last slot while an exact
    /// flag must follow it: the journal rolls over instead.
    #[test]
    fn full_record_leaves_room_for_the_exact_flags() {
        let mut journal = journal(MockFlash::new());
        // Fill slots 0..=2 with structural changes of a batched table.
        for radius in 0..3 {
            journal
                .store(&capture(&[entry_radius(1, 10, radius)]))
                .unwrap();
        }
        assert_eq!(journal.current.unwrap().slot, 2);
        // Slot 3 is the last one: an exact entry rolls over to sector 1.
        journal
            .store(&capture(&[exact_entry(1, 10).clone()]).clone())
            .unwrap();
        let mut changed = exact_entry(1, 10);
        changed.groupcast_radius = 9;
        journal.store(&capture(&[changed])).unwrap();
        let base = journal.current.unwrap();
        assert_eq!(base.sector, 1);
        assert_eq!(base.exact, 0b1);
        let mut rebooted =
            GpProxyJournal::<_, SECTOR>::new(journal.into_storage(), 0, SECTOR as u32);
        assert_eq!(
            exact_bits(&load(&mut rebooted).unwrap()).as_slice(),
            &[true]
        );
    }

    #[test]
    fn snapshot_round_trips_every_entry() {
        let entries = [entry(0x1111_1111, 7), entry(0x2222_2222, 9)];
        let snapshot = PersistentGpProxyTable::capture(EPID, &entries).unwrap();
        let parsed = PersistentGpProxyTable::from_parts(EPID, snapshot.payload()).unwrap();
        assert_eq!(parsed.len(), 2);
        let decoded: heapless::Vec<ProxyEntry, 2> = parsed.entries().map(Result::unwrap).collect();
        assert_eq!(decoded[0].gpd_id, GpdId::SrcId(0x1111_1111));
        assert_eq!(decoded[1].key, Some([0xA5; 16]));
        assert_eq!(decoded[1].frame_counter, 9);
    }

    #[test]
    fn maximal_table_fits_one_slot() {
        let entries: heapless::Vec<ProxyEntry, GP_PROXY_TABLE_ENTRIES> = (0
            ..GP_PROXY_TABLE_ENTRIES as u32)
            .map(|i| entry(0x1000 + i, i))
            .collect();
        let snapshot = PersistentGpProxyTable::capture(EPID, &entries).unwrap();
        assert_eq!(snapshot.len(), GP_PROXY_TABLE_ENTRIES);
        let mut journal = journal(MockFlash::new());
        journal.store(&snapshot).unwrap();
        assert_eq!(load(&mut journal).unwrap(), snapshot);
    }

    #[test]
    fn malformed_payload_is_rejected() {
        let snapshot = PersistentGpProxyTable::capture(EPID, &[entry(1, 1)]).unwrap();
        let mut bytes = [0u8; MAX_ENCODED_GP_PROXY_TABLE_LEN];
        let len = snapshot.payload().len();
        bytes[..len].copy_from_slice(snapshot.payload());
        // Count claims a second entry that is not there.
        bytes[0] = 2;
        assert_eq!(
            PersistentGpProxyTable::from_parts(EPID, &bytes[..len]),
            Err(GpStoreError::Corrupt)
        );
        // Trailing garbage after the declared entries.
        bytes[0] = 1;
        assert_eq!(
            PersistentGpProxyTable::from_parts(EPID, &bytes[..len + 1]),
            Err(GpStoreError::Corrupt)
        );
        // Entry length byte shorter than the entry: bytes are left over.
        bytes[1] -= 1;
        assert_eq!(
            PersistentGpProxyTable::from_parts(EPID, &bytes[..len]),
            Err(GpStoreError::Corrupt)
        );
    }

    /// `entry` as older firmware stored it with the reserved security level,
    /// which no firmware can decode.
    fn undecodable(payload: &[u8], index: usize) -> heapless::Vec<u8, 1024> {
        let mut bytes = heapless::Vec::from_slice(payload).unwrap();
        let mut at = 1;
        for _ in 0..index {
            at += 1 + bytes[at] as usize;
        }
        // Options, SrcID, then the security options.
        let security = at + 1 + 2 + 4;
        assert_eq!(bytes[security] & 0x03, SecurityLevel::Encrypted as u8);
        bytes[security] = SecurityLevel::Reserved as u8;
        bytes
    }

    /// The same record or pair with another generation.
    #[cfg(feature = "green-power-sink")]
    fn renumbered(records: &[u8], generation: u32) -> heapless::Vec<u8, 2048> {
        let mut records: heapless::Vec<u8, 2048> = heapless::Vec::from_slice(records).unwrap();
        for record in records.chunks_exact_mut(1024) {
            record[8..12].copy_from_slice(&generation.to_le_bytes());
            let crc = crc32(&record[..1012]);
            record[1012..1016].copy_from_slice(&crc.to_le_bytes());
        }
        records
    }

    /// 0.1.11 wrote generation 6 with an entry it cannot read, restarted
    /// from generation 5 and counted on there. Neither counter is lost, also
    /// when the power fails at any point of the repair, and what is stored
    /// is readable for 0.1.11 again.
    #[test]
    fn counters_of_an_older_generation_in_use_are_kept() {
        let rekeyed = |counter| {
            let mut entry = entry(4, counter);
            entry.key = Some([0x11; 16]);
            entry
        };
        let fifth = |first| capture(&[entry(1, first), entry(2, 20), entry(3, 30), entry(4, 900)]);
        let mut flash = MockFlash::new();
        flash.data[2048..3072].copy_from_slice(&legacy_record(5, &fifth(10)));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        journal.store(&fifth(420)).unwrap();
        let mut flash = journal.into_storage();
        assert_eq!(flash.data[3072..3076], *b"ZBGC");
        let sixth = capture(&[entry(1, 74), entry(2, 84), entry(3, 94), rekeyed(40)]);
        let bytes = undecodable(sixth.payload(), 1);
        let sixth = PersistentGpProxyTable::from_parts(EPID, &bytes).unwrap();
        flash.data[SECTOR..SECTOR + 1024].copy_from_slice(&legacy_record(6, &sixth));

        // GPD 4 has another key now: its old counter says nothing.
        let expected = [420, 94, 40];
        for power in 0.. {
            let mut torn = MockFlash::new();
            torn.data = flash.data;
            torn.programs_left = Some(power);
            let mut journal = GpProxyJournal::<_, SECTOR>::new(torn, 0, SECTOR as u32);
            let mut loaded = PersistentGpProxyTable::default();
            let done = journal.load_into(&mut loaded).is_ok();
            let mut flash = journal.into_storage();
            flash.programs_left = None;
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(counters(&loaded).as_slice(), &expected, "power {power}");
            assert_eq!(loaded.len(), 3);
            assert_eq!(journal.current.unwrap().generation, 7);
            if done {
                assert!(power > 2);
                break;
            }
        }
    }

    /// As above, but 0.1.11 also changed the table: its generation 6 is the
    /// later one, wherever it is, and takes the higher counters of the other.
    #[test]
    fn of_one_generation_the_readable_record_is_the_later() {
        let ours = capture(&[entry(1, 500), entry(3, 30), entry(5, 50)]);
        let unread = capture(&[entry(1, 74), entry(2, 84), entry(3, 94)]);
        let bytes = undecodable(unread.payload(), 1);
        let unread = PersistentGpProxyTable::from_parts(EPID, &bytes).unwrap();
        for (ours_at, unread_at) in [(3072, SECTOR), (SECTOR, 3072)] {
            let mut flash = MockFlash::new();
            flash.data[ours_at..ours_at + 1024].copy_from_slice(&legacy_record(6, &ours));
            flash.data[unread_at..unread_at + 1024].copy_from_slice(&legacy_record(6, &unread));
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(counters(&loaded).as_slice(), &[500, 94, 50]);
        }
    }

    /// Nothing is taken from the table of another network.
    #[test]
    fn counters_of_another_network_are_not_taken() {
        let other = PersistentGpProxyTable::capture([0x44; 8], &[entry(1, 500)]).unwrap();
        let unread = capture(&[entry(1, 74), entry(2, 84)]);
        let bytes = undecodable(unread.payload(), 1);
        let unread = PersistentGpProxyTable::from_parts(EPID, &bytes).unwrap();
        let mut flash = MockFlash::new();
        flash.data[..1024].copy_from_slice(&legacy_record(5, &other));
        flash.data[SECTOR..SECTOR + 1024].copy_from_slice(&legacy_record(6, &unread));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[74]);
    }

    /// A counter that was written as 0 is one: restarts do not add their
    /// skip-ahead to it. The exact flag of the pairing got lost.
    #[test]
    fn a_stored_counter_of_zero_does_not_move() {
        use zigbee_gp::proxy::{DEFAULT_COUNTER_PERSIST_STRIDE as S, ProxyConfig};
        let mut p = TestProxy::new(ProxyConfig::DEFAULT);
        let mut pairing = group_pairing(SENSOR, 0x0B84);
        pairing.frame_counter = Some(0);
        send_pairing(&mut p, &pairing);
        let mut flash = MockFlash::new();
        // Erase, then: full record and its commit, counter record without.
        flash.programs_left = Some(3);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert!(journal.store(&capture(p.entries())).is_err());
        for boot in 0..3 {
            let mut flash = journal.into_storage();
            flash.programs_left = None;
            journal = GpProxyJournal::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(counters(&loaded).as_slice(), &[0], "boot {boot}");
            let mut p = TestProxy::new(ProxyConfig::DEFAULT);
            p.restore(loaded.entries().next().unwrap().unwrap())
                .unwrap();
            assert_eq!(p.entries()[0].frame_counter, S - 1);
            journal.store(&capture(p.entries())).unwrap();
        }
    }

    /// The alias 0.1.11 stored for the entry belongs to its only group. With
    /// another use for it, or read from anywhere else, it stays.
    #[test]
    fn the_alias_of_an_older_record_moves_to_its_group() {
        let mut old = entry(1, 10);
        old.derived_group = false;
        old.assigned_alias = Some(0x5678);
        old.groups
            .push(zigbee_gp::proxy::SinkGroup {
                group: 0x0B84,
                alias: None,
            })
            .unwrap();
        let mut derived = old.clone();
        derived.derived_group = true;
        let snapshot = capture(&[old.clone(), derived]);
        let aliases: heapless::Vec<_, 2> = snapshot
            .entries()
            .map(|e| e.unwrap())
            .map(|e| (e.assigned_alias, e.groups[0].alias))
            .collect();
        assert_eq!(
            aliases.as_slice(),
            &[(None, Some(0x5678)), (Some(0x5678), None)]
        );
        let mut wire = [0u8; MAX_ENTRY_ENCODED_LEN];
        let n = old.encode(&mut wire).unwrap();
        let read = ProxyEntry::decode(&wire[..n]).unwrap().0;
        assert_eq!(read.assigned_alias, Some(0x5678));
    }

    /// 0.1.11 takes a key field of zeros for a key: such an entry is not
    /// stored.
    #[test]
    fn an_entry_without_its_key_is_not_stored() {
        let mut keyless = entry(2, 20);
        keyless.key = None;
        let mut unprotected = entry(3, 30);
        unprotected.security_level = SecurityLevel::None;
        unprotected.key_type = KeyType::NoKey;
        unprotected.key = None;
        let snapshot = capture(&[
            entry(1, 10),
            keyless.clone(),
            unprotected,
            exact_entry(4, 40),
        ]);
        let ids: heapless::Vec<_, 4> = snapshot.entries().map(|e| e.unwrap().gpd_id).collect();
        assert_eq!(ids.as_slice(), &[1, 3, 4].map(GpdId::SrcId));
        assert_eq!(exact_bits(&snapshot).as_slice(), &[false, false, true]);
        assert_eq!(snapshot.len(), 3);
        assert!(capture(&[keyless]).is_empty());
    }

    /// One entry that is not understood costs neither the others nor their
    /// counter records.
    #[test]
    fn an_undecodable_entry_does_not_cost_the_snapshot() {
        let good = capture(&[entry(1, 10), entry(2, 20), entry(3, 30)]);
        let bytes = undecodable(good.payload(), 1);
        let stored = PersistentGpProxyTable::from_parts(EPID, &bytes).unwrap();
        let mut flash = MockFlash::new();
        flash.data[..1024].copy_from_slice(&legacy_record(4, &stored));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let loaded = load(&mut journal).unwrap();
        assert_eq!(counters(&loaded).as_slice(), &[10, 30]);
        // The exact flag belongs to the stored position.
        let mut stored = stored;
        stored.exact = 0b100;
        assert_eq!(exact_bits(&stored).as_slice(), &[false, true]);
        stored.drop_unreadable();
        assert_eq!(exact_bits(&stored).as_slice(), &[false, true]);
        // The next change writes a table without it.
        let next = capture(&[entry(1, 10), entry(3, 31)]);
        journal.store(&next).unwrap();
        let mut journal =
            GpProxyJournal::<_, SECTOR>::new(journal.into_storage(), 0, SECTOR as u32);
        assert_eq!(load(&mut journal).unwrap(), next);
    }

    #[test]
    fn erased_flash_loads_nothing() {
        let mut journal = journal(MockFlash::new());
        assert!(load(&mut journal).is_none());
    }

    #[test]
    fn newest_generation_wins_across_rollover() {
        let mut journal = journal(MockFlash::new());
        let slots = 2 * (SECTOR / GP_PROXY_JOURNAL_SLOT_SIZE) + 3;
        for counter in 0..slots as u32 {
            // A structural change each time: one full record per store.
            journal
                .store(&capture(&[entry_radius(1, counter, counter as u8)]))
                .unwrap();
        }
        // A fresh journal over the same flash finds the newest record.
        let flash = journal.into_storage();
        assert!(flash.erases >= 2);
        let mut reopened = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let loaded = load(&mut reopened).unwrap();
        assert_eq!(counters(&loaded).as_slice(), &[slots as u32 - 1]);
    }

    #[test]
    fn interrupted_write_keeps_previous_snapshot() {
        let mut journal = journal(MockFlash::new());
        let first = PersistentGpProxyTable::capture(EPID, &[entry(1, 5)]).unwrap();
        journal.store(&first).unwrap();
        let mut flash = journal.into_storage();
        // The body is programmed, the commit marker is not.
        flash.programs_left = Some(1);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let second = capture(&[entry_radius(1, 6, 7)]);
        assert_eq!(journal.store(&second), Err(GpStoreError::Hardware));
        let mut flash = journal.into_storage();
        flash.programs_left = None;
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(load(&mut journal).unwrap(), first);
        // The torn slot is skipped by the next commit.
        journal.store(&second).unwrap();
        assert_eq!(load(&mut journal).unwrap(), second);
    }

    #[test]
    fn corrupted_crc_falls_back_to_older_record() {
        let mut journal = journal(MockFlash::new());
        let first = PersistentGpProxyTable::capture(EPID, &[entry(1, 5)]).unwrap();
        let second = capture(&[entry_radius(1, 6, 7)]);
        journal.store(&first).unwrap();
        journal.store(&second).unwrap();
        let mut flash = journal.into_storage();
        // Flip a payload bit of the second slot.
        flash.data[GP_PROXY_JOURNAL_SLOT_SIZE + RECORD_PAYLOAD_OFFSET + 4] ^= 0x01;
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(load(&mut journal).unwrap(), first);
    }

    #[test]
    fn exhausted_generation_is_reported() {
        let mut journal = journal(MockFlash::new());
        let snapshot = PersistentGpProxyTable::capture(EPID, &[entry(1, 5)]).unwrap();
        journal.store(&snapshot).unwrap();
        let mut flash = journal.into_storage();
        // Rewrite the record with the last generation and a valid CRC.
        let mut record = [0u8; GP_PROXY_JOURNAL_SLOT_SIZE];
        record.copy_from_slice(&flash.data[..GP_PROXY_JOURNAL_SLOT_SIZE]);
        record[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
        let crc = crc32(&record[..RECORD_CRC_OFFSET]);
        record[RECORD_CRC_OFFSET..RECORD_CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());
        flash.data[..GP_PROXY_JOURNAL_SLOT_SIZE].copy_from_slice(&record);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(
            journal.store(&capture(&[entry_radius(1, 5, 7)])),
            Err(GpStoreError::GenerationExhausted)
        );
        // The stored record is still readable.
        assert_eq!(load(&mut journal).unwrap(), snapshot);
        // Counter records do not consume generations.
        journal.store(&capture(&[entry(1, 70)])).unwrap();
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[70]);
    }

    /// Byte offset of counter record `n` after a full record in slot 0.
    const fn unit(n: usize) -> usize {
        GP_PROXY_JOURNAL_SLOT_SIZE + n * GP_COUNTER_RECORD_SIZE
    }

    /// A full record exactly as the original (counter-record-less) journal
    /// wrote it, built from the format description rather than the code.
    fn legacy_record(generation: u32, snapshot: &PersistentGpProxyTable) -> [u8; 1024] {
        let payload = snapshot.payload();
        let mut record = [0xFFu8; 1024];
        record[0..4].copy_from_slice(b"ZBGP");
        record[4] = 1;
        record[5..7].copy_from_slice(&(payload.len() as u16).to_le_bytes());
        record[7] = 0;
        record[8..12].copy_from_slice(&generation.to_le_bytes());
        record[12..20].copy_from_slice(&snapshot.extended_pan_id());
        record[20..20 + payload.len()].copy_from_slice(payload);
        let crc = crc32(&record[..1012]);
        record[1012..1016].copy_from_slice(&crc.to_le_bytes());
        record[1016..1020].copy_from_slice(b"CMIT");
        record
    }

    #[test]
    fn counter_updates_append_compact_records_until_the_sector_is_full() {
        let mut journal = journal(MockFlash::new());
        journal
            .store(&capture(&[entry(1, 100), entry(2, 200)]))
            .unwrap();
        let mut full = [0u8; GP_PROXY_JOURNAL_SLOT_SIZE];
        full.copy_from_slice(&journal.storage.data[..GP_PROXY_JOURNAL_SLOT_SIZE]);
        let per_sector = (SECTOR - GP_PROXY_JOURNAL_SLOT_SIZE) / GP_COUNTER_RECORD_SIZE;
        assert_eq!(per_sector, 96);
        for step in 1..=per_sector as u32 {
            journal
                .store(&capture(&[entry(1, 100 + 64 * step), entry(2, 200)]))
                .unwrap();
        }
        let flash = journal.into_storage();
        // No erase beyond the first, the full record is untouched and only
        // the changed entry got records.
        assert_eq!(flash.erases, 1);
        assert_eq!(flash.data[..GP_PROXY_JOURNAL_SLOT_SIZE], full);
        assert_eq!(flash.data[unit(0)..unit(0) + 4], *b"ZBGC");
        assert_eq!(flash.data[unit(0) + 5], 0, "entry index");
        assert!(flash.data[SECTOR..].iter().all(|b| *b == 0xFF));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let last = 100 + 64 * per_sector as u32;
        assert_eq!(
            counters(&load(&mut journal).unwrap()).as_slice(),
            &[last, 200]
        );
        // The next update has no room: a full record in the other sector.
        journal
            .store(&capture(&[entry(1, last + 64), entry(2, 200)]))
            .unwrap();
        assert_eq!(journal.storage.erases, 2);
        assert_eq!(journal.storage.data[SECTOR..SECTOR + 4], *b"ZBGP");
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(
            counters(&load(&mut journal).unwrap()).as_slice(),
            &[last + 64, 200]
        );
    }

    #[test]
    fn unchanged_snapshot_is_not_written_again() {
        let mut journal = journal(MockFlash::new());
        let snapshot = capture(&[entry(1, 100)]);
        journal.store(&snapshot).unwrap();
        let before = journal.storage.data;
        journal.store(&snapshot).unwrap();
        // Also after a reboot, and with counter records applied.
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        journal.store(&snapshot).unwrap();
        assert_eq!(journal.storage.data, before);
        let moved = capture(&[entry(1, 164)]);
        journal.store(&moved).unwrap();
        let before = journal.storage.data;
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        journal.store(&moved).unwrap();
        assert_eq!(journal.storage.data, before);
    }

    #[test]
    fn structural_change_writes_a_full_record_and_drops_older_counter_records() {
        let mut journal = journal(MockFlash::new());
        journal.store(&capture(&[entry(1, 100)])).unwrap();
        for counter in [164, 228, 292] {
            journal.store(&capture(&[entry(1, counter)])).unwrap();
        }
        // A sink re-pairs the GPD with a lower counter and a new radius.
        journal.store(&capture(&[entry_radius(1, 150, 9)])).unwrap();
        // Counter records filled part of slot 1: the full record is in slot 2.
        assert_eq!(
            journal.storage.data[2 * GP_PROXY_JOURNAL_SLOT_SIZE..][..4],
            *b"ZBGP"
        );
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let loaded = load(&mut journal).unwrap();
        assert_eq!(counters(&loaded).as_slice(), &[150]);
        assert_eq!(
            loaded.entries().next().unwrap().unwrap().groupcast_radius,
            9
        );
        // New counter records bind to the new full record.
        journal.store(&capture(&[entry_radius(1, 214, 9)])).unwrap();
        assert_eq!(
            journal.storage.data[3 * GP_PROXY_JOURNAL_SLOT_SIZE..][..4],
            *b"ZBGC"
        );
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[214]);
    }

    #[test]
    fn torn_or_corrupt_counter_records_are_skipped() {
        let mut journal = journal(MockFlash::new());
        journal.store(&capture(&[entry(1, 100)])).unwrap();
        journal.store(&capture(&[entry(1, 164)])).unwrap();
        // Power loss after the body, before the commit marker.
        journal.storage.programs_left = Some(1);
        assert_eq!(
            journal.store(&capture(&[entry(1, 228)])),
            Err(GpStoreError::Hardware)
        );
        let mut flash = journal.into_storage();
        flash.programs_left = None;
        assert_ne!(flash.data[unit(1)], 0xFF, "torn record body programmed");
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[164]);
        // The retry appends after the torn unit.
        journal.store(&capture(&[entry(1, 228)])).unwrap();
        assert_eq!(journal.storage.data[unit(2)..unit(2) + 4], *b"ZBGC");
        let mut flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[228]);
        // A bit flip in the newest record falls back to the previous one.
        flash = journal.into_storage();
        flash.data[unit(2) + 16] ^= 0x01;
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[164]);
    }

    #[test]
    fn counter_records_for_another_generation_index_or_gpd_are_ignored() {
        let mut journal = journal(MockFlash::new());
        journal
            .store(&capture(&[entry(1, 100), entry(2, 200)]))
            .unwrap();
        let mut base = journal.current.unwrap();
        // Wrong GPD tag for entry 0.
        let tag = crc32(&1u32.to_le_bytes());
        assert!(
            journal
                .write_counter_record(&base, 0, tag ^ 1, (999, false))
                .unwrap()
        );
        base.append += GP_COUNTER_RECORD_SIZE as u16;
        // Entry index past the table.
        assert!(
            journal
                .write_counter_record(&base, 2, tag, (999, false))
                .unwrap()
        );
        base.append += GP_COUNTER_RECORD_SIZE as u16;
        // Older generation.
        base.generation = base.generation.wrapping_sub(1);
        assert!(
            journal
                .write_counter_record(&base, 0, tag, (999, false))
                .unwrap()
        );
        base.append += GP_COUNTER_RECORD_SIZE as u16;
        // The matching record still applies.
        base.generation = base.generation.wrapping_add(1);
        assert!(
            journal
                .write_counter_record(&base, 0, tag, (333, false))
                .unwrap()
        );
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(
            counters(&load(&mut journal).unwrap()).as_slice(),
            &[333, 200]
        );
    }

    #[test]
    fn legacy_full_record_journal_loads_and_takes_counter_records() {
        // A journal as written before counter records existed (both the
        // ZBT-1 and the H2-Zero GP partitions hold this format): an older
        // generation in sector 0, the two newest in sector 1.
        let old = capture(&[entry(1, 10)]);
        let current = capture(&[entry(1, 74), entry_radius(2, 5, 3)]);
        let mut flash = MockFlash::new();
        flash.data[..1024].copy_from_slice(&legacy_record(3, &old));
        flash.data[SECTOR..SECTOR + 1024].copy_from_slice(&legacy_record(4, &old));
        flash.data[SECTOR + 1024..SECTOR + 2048].copy_from_slice(&legacy_record(5, &current));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(load(&mut journal).unwrap(), current);
        // A counter-only update appends a compact record after it.
        journal
            .store(&capture(&[entry(1, 138), entry_radius(2, 5, 3)]))
            .unwrap();
        let at = SECTOR + 2 * GP_PROXY_JOURNAL_SLOT_SIZE;
        assert_eq!(journal.storage.data[at..at + 4], *b"ZBGC");
        assert_eq!(journal.storage.erases, 0);
        // The full record is untouched, so older firmware still restores
        // it (with its counter), and its slot search skips the used slot.
        assert_eq!(
            journal.storage.data[SECTOR + 1024..SECTOR + 2048],
            legacy_record(5, &current)
        );
        assert_eq!(journal.first_erased_slot(1, 0).unwrap(), Some(3));
        let flash = journal.into_storage();
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[138, 5]);
        // Without the compact record (older firmware's view) the full
        // record's counter remains.
        let mut flash = journal.into_storage();
        flash.data[at..at + GP_COUNTER_RECORD_SIZE].fill(0);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(counters(&load(&mut journal).unwrap()).as_slice(), &[74, 5]);
    }

    /// End to end: a paired proxy persists through counter records, reboots
    /// from them with the counter skipped ahead, and rejects every frame it
    /// accepted before the reboot.
    #[test]
    fn reboot_from_counter_records_skips_ahead_and_rejects_replays() {
        use zigbee_gp::cluster::{GppGpdLink, Pairing, PairingSink, client_cmd};
        use zigbee_gp::frame::{FrameType, GpdfParams, parse, parse_mac};
        use zigbee_gp::proxy::{
            DEFAULT_COUNTER_PERSIST_STRIDE, DropReason, GpdfOutcome, Proxy, ProxyConfig,
        };
        use zigbee_gp::security::build_gpdf;
        use zigbee_gp::types::{CommunicationMode, cmd};

        type P = Proxy<GP_PROXY_TABLE_ENTRIES, 4>;
        const SRC: u32 = 0x6A2B_3E41;
        const KEY: [u8; 16] = [0x5C; 16];
        const S: u32 = DEFAULT_COUNTER_PERSIST_STRIDE;
        // Batched persistence only (exact writes are covered separately).
        const BATCHED: ProxyConfig = ProxyConfig {
            exact_counter_burst: 0,
            ..ProxyConfig::DEFAULT
        };
        let mut aes = zigbee_mac::mock::MockMac::new([0; 8]);

        let mut gpdf = |p: &mut P, fc: u32, now_ms: u32| {
            let params = GpdfParams {
                frame_type: FrameType::Data,
                auto_commissioning: false,
                src_id: Some(SRC),
                security_level: SecurityLevel::Encrypted,
                individual_key: false,
                rx_after_tx: false,
                to_gpd: false,
                frame_counter: fc,
            };
            let mut out = [0u8; 64];
            let n = build_gpdf(
                &mut aes,
                Some(&KEY),
                &params,
                fc as u8,
                cmd::OFF,
                &[],
                &mut out,
            )
            .unwrap();
            let mac = parse_mac(&out[..n]).unwrap();
            let frame = parse(&out[mac.payload_offset..n], fc as u8, None).unwrap();
            let outcome = p.on_gpdf(&mut aes, &frame, GppGpdLink(0), now_ms);
            // Drain the tunnelled notification.
            while p.poll(now_ms + 200).is_some() {}
            outcome
        };
        let mut journal = journal(MockFlash::new());
        let persist = |p: &mut P, journal: &mut GpProxyJournal<MockFlash>| {
            if p.take_dirty() {
                journal.store(&capture(p.entries())).unwrap();
            }
        };

        let mut p = P::new(BATCHED);
        p.set_own_nwk(0x4E3D);
        let pairing = Pairing {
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
            frame_counter: Some(1000),
            key: Some(KEY),
            assigned_alias: None,
            groupcast_radius: None,
        };
        let mut buf = [0u8; 64];
        let n = pairing.encode(&mut buf).unwrap();
        p.on_client_command(0, client_cmd::PAIRING, &buf[..n], 0, &mut None)
            .unwrap();
        persist(&mut p, &mut journal);

        let last = 1000 + 3 * S + 5;
        let mut now = 0;
        for fc in 1001..=last {
            now += 1_000;
            assert_eq!(gpdf(&mut p, fc, now), GpdfOutcome::Notification, "fc {fc}");
            persist(&mut p, &mut journal);
        }
        // The pairing's full record; a second one at the first stride,
        // because the first forwards also set InRange and FirstToForward;
        // then counter records only, no rollover.
        let mut flash = journal.into_storage();
        assert_eq!(flash.erases, 1);
        let slot = GP_PROXY_JOURNAL_SLOT_SIZE;
        assert_eq!(flash.data[slot..slot + 4], *b"ZBGP");
        let records = 2 * slot..2 * slot + 2 * GP_COUNTER_RECORD_SIZE;
        assert!(
            records
                .clone()
                .step_by(GP_COUNTER_RECORD_SIZE)
                .all(|at| flash.data[at..at + 4] == *b"ZBGC")
        );
        assert!(flash.data[records.end..].iter().all(|b| *b == 0xFF));
        flash.programs_left = Some(0);

        // Power loss and reboot.
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        let snapshot = load(&mut journal).unwrap();
        let mut p = P::new(BATCHED);
        p.set_own_nwk(0x4E3D);
        for entry in snapshot.entries() {
            p.restore(entry.unwrap()).unwrap();
        }
        let floor = 1000 + 3 * S + S - 1;
        assert_eq!(p.entries()[0].frame_counter, floor);
        for fc in [1000, 1001, 1000 + 3 * S, last, floor] {
            now += 10_000;
            assert_eq!(
                gpdf(&mut p, fc, now),
                GpdfOutcome::Dropped(DropReason::Stale),
                "replayed fc {fc}"
            );
        }
        assert!(!p.take_dirty());
        now += 10_000;
        assert_eq!(gpdf(&mut p, floor + 1, now), GpdfOutcome::Notification);
    }

    const TEST_KEY: [u8; 16] = [0x5C; 16];

    /// A protected GPDF of `src_id` as `receive` parses it.
    fn with_gpdf<R>(
        (src_id, counter, command): (u32, u32, u8),
        receive: impl FnOnce(&mut zigbee_mac::mock::MockMac, &zigbee_gp::frame::Gpdf<'_>) -> R,
    ) -> R {
        use zigbee_gp::frame::{FrameType, GpdfParams, parse, parse_mac};
        let mut aes = zigbee_mac::mock::MockMac::new([0; 8]);
        let params = GpdfParams {
            frame_type: FrameType::Data,
            auto_commissioning: false,
            src_id: Some(src_id),
            security_level: SecurityLevel::Encrypted,
            individual_key: false,
            rx_after_tx: false,
            to_gpd: false,
            frame_counter: counter,
        };
        let mut out = [0u8; 64];
        let n = zigbee_gp::security::build_gpdf(
            &mut aes,
            Some(&TEST_KEY),
            &params,
            counter as u8,
            command,
            &[],
            &mut out,
        )
        .unwrap();
        let mac = parse_mac(&out[..n]).unwrap();
        let frame = parse(&out[mac.payload_offset..n], counter as u8, None).unwrap();
        receive(&mut aes, &frame)
    }

    const SENSOR: u32 = 0x0000_1111;
    const SWITCH: u32 = 0x0000_2222;
    const REPORT: u8 = zigbee_gp::types::cmd::ATTRIBUTE_REPORTING;
    const PRESS: u8 = zigbee_gp::types::cmd::TOGGLE;

    type TestProxy = zigbee_gp::proxy::Proxy<GP_PROXY_TABLE_ENTRIES, 4>;

    fn send_pairing(p: &mut TestProxy, pairing: &zigbee_gp::cluster::Pairing) {
        let mut bytes = [0u8; 64];
        let n = pairing.encode(&mut bytes).unwrap();
        p.on_client_command(
            0,
            zigbee_gp::cluster::client_cmd::PAIRING,
            &bytes[..n],
            0,
            &mut None,
        )
        .unwrap();
    }

    fn group_pairing(src_id: u32, group: u16) -> zigbee_gp::cluster::Pairing {
        zigbee_gp::cluster::Pairing {
            gpd_id: GpdId::SrcId(src_id),
            add_sink: true,
            remove_gpd: false,
            communication_mode: zigbee_gp::types::CommunicationMode::CommissionedGroupcast,
            gpd_fixed: false,
            mac_seq_cap: true,
            security_level: SecurityLevel::Encrypted,
            key_type: KeyType::GpdGroupKey,
            sink: zigbee_gp::cluster::PairingSink::Group(group),
            device_id: Some(0x02),
            frame_counter: Some(1_000),
            key: Some(TEST_KEY),
            assigned_alias: None,
            groupcast_radius: None,
        }
    }

    /// A sensor and a switch, restarted over and over. Only the switch is
    /// used: what is stored of the sensor stays what was received from it,
    /// its skip-ahead does not add up, and nothing it sent before is
    /// accepted again.
    #[test]
    fn restarts_do_not_move_the_counter_of_a_quiet_gpd() {
        use zigbee_gp::cluster::GppGpdLink;
        use zigbee_gp::proxy::{
            DEFAULT_COUNTER_PERSIST_STRIDE as S, DropReason, GpdfOutcome, ProxyConfig,
        };

        let receive = |p: &mut TestProxy, frame: (u32, u32, u8), now_ms: u32| {
            let outcome = with_gpdf(frame, |aes, f| p.on_gpdf(aes, f, GppGpdLink(0), now_ms));
            while p.poll(now_ms + 200).is_some() {}
            outcome
        };
        let restart = |flash: MockFlash| {
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let snapshot = load(&mut journal).unwrap();
            let mut p = TestProxy::new(ProxyConfig::DEFAULT);
            for entry in snapshot.entries() {
                p.restore(entry.unwrap()).unwrap();
            }
            (journal, p, counters(&snapshot))
        };

        let mut journal = journal(MockFlash::new());
        let mut p = TestProxy::new(ProxyConfig::DEFAULT);
        send_pairing(&mut p, &group_pairing(SENSOR, 0x0B84));
        send_pairing(&mut p, &group_pairing(SWITCH, 0x0B84));
        let mut last = 1_000;
        for i in 1..=20 {
            last = 1_000 + i;
            assert_eq!(
                receive(&mut p, (SENSOR, last, REPORT), i * 60_000),
                GpdfOutcome::Notification
            );
            if p.take_dirty() {
                journal.store(&capture(p.entries())).unwrap();
            }
        }
        // The first report was written, the others are covered by its stride.
        let written = 1_001;
        assert!(last < written + S);

        let mut now = 0;
        for boot in 1..=30 {
            let flash = journal.into_storage();
            let counters;
            (journal, p, counters) = restart(flash);
            assert_eq!(counters[0], written, "boot {boot}");
            for replayed in [1_000, written, last] {
                now += 5_000;
                assert_eq!(
                    receive(&mut p, (SENSOR, replayed, REPORT), now),
                    GpdfOutcome::Dropped(DropReason::Stale),
                    "boot {boot}: replayed {replayed}"
                );
            }
            // The other GPD changes the table.
            now += 5_000;
            assert_eq!(
                receive(&mut p, (SWITCH, 1_000 + boot, PRESS), now),
                GpdfOutcome::Notification
            );
            // So does a new sink address of the sensor.
            if boot % 10 == 0 {
                let mut moved = group_pairing(SENSOR, 0x0B84);
                moved.frame_counter = None;
                moved.groupcast_radius = Some(boot as u8);
                send_pairing(&mut p, &moved);
            }
            assert!(p.take_dirty());
            journal.store(&capture(p.entries())).unwrap();
        }
        // The sensor's next frame past the stride is accepted.
        let (_, mut p, _) = restart(journal.into_storage());
        assert_eq!(
            receive(&mut p, (SENSOR, written + S, REPORT), now + 60_000),
            GpdfOutcome::Notification
        );
    }

    #[test]
    fn unusable_geometry_is_a_hardware_error() {
        let mut journal = GpProxyJournal::<_, SECTOR>::new(MockFlash::new(), 0, 0);
        let mut snapshot = PersistentGpProxyTable::default();
        assert_eq!(
            journal.load_into(&mut snapshot),
            Err(GpStoreError::Hardware)
        );
    }

    /// A sink-less build ignores sink (`ZBGS`) records: the Proxy Table
    /// record after one loads, takes counter records and new records.
    #[test]
    fn records_of_another_kind_are_skipped() {
        let proxy = capture(&[entry(1, 10)]);
        let mut sink_like = legacy_record(7, &proxy);
        sink_like[0..4].copy_from_slice(b"ZBGS");
        let crc = crc32(&sink_like[..1012]);
        sink_like[1012..1016].copy_from_slice(&crc.to_le_bytes());
        let mut flash = MockFlash::new();
        flash.data[..1024].copy_from_slice(&sink_like);
        flash.data[1024..2048].copy_from_slice(&legacy_record(7, &proxy));
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(load(&mut journal).unwrap().payload(), proxy.payload());
        journal.store(&capture(&[entry(1, 74)])).unwrap();
        journal.store(&capture(&[entry_radius(1, 74, 3)])).unwrap();
        let flash = journal.into_storage();
        assert_eq!(flash.data[..1024], sink_like);
        let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(
            load(&mut journal).unwrap().payload(),
            capture(&[entry_radius(1, 74, 3)]).payload()
        );
    }

    #[cfg(feature = "green-power-sink")]
    mod sink {
        use super::*;

        fn sink_entry(src_id: u32, counter: u32) -> SinkEntry {
            let mut entry = SinkEntry::new(GpdId::SrcId(src_id));
            entry.security_level = SecurityLevel::Encrypted;
            entry.key_type = KeyType::IndividualKey;
            entry.key = Some([0x5A; 16]);
            entry.frame_counter = counter;
            entry.device_id = 0x02;
            entry
        }

        fn combo(proxy: &[ProxyEntry], sink: &[SinkEntry]) -> PersistentGpProxyTable {
            capture(proxy).with_sink(sink).unwrap()
        }

        fn sink_counters(snapshot: &PersistentGpProxyTable) -> heapless::Vec<u32, 8> {
            snapshot
                .sink_entries()
                .map(|entry| entry.unwrap().frame_counter)
                .collect()
        }

        /// As `restarts_do_not_move_the_counter_of_a_quiet_gpd`, for the
        /// Sink Table.
        #[test]
        fn restarts_do_not_move_the_counter_of_a_quiet_sink_entry() {
            use zigbee_gp::sink::{
                DEFAULT_SINK_COUNTER_PERSIST_STRIDE as S, SinkConfig, SinkDrop, SinkOutcome,
            };
            type TestSink = zigbee_gp::sink::Sink<GP_SINK_TABLE_ENTRIES, 4>;

            fn paired(src_id: u32) -> SinkEntry {
                let mut entry = sink_entry(src_id, 1_000);
                entry.key_type = KeyType::GpdGroupKey;
                entry.key = Some(TEST_KEY);
                entry
            }
            let receive = |s: &mut TestSink, frame: (u32, u32, u8), now_ms: u32| {
                with_gpdf(frame, |aes, f| s.on_gpdf(aes, f, now_ms))
            };
            let restart = |flash: MockFlash| {
                let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
                let snapshot = load(&mut journal).unwrap();
                let mut s = TestSink::new(SinkConfig::default());
                for entry in snapshot.sink_entries() {
                    s.restore(entry.unwrap()).unwrap();
                }
                (journal, s, sink_counters(&snapshot))
            };

            let mut journal = journal(MockFlash::new());
            let mut s = TestSink::new(SinkConfig::default());
            s.import(paired(SENSOR), false).unwrap();
            s.import(paired(SWITCH), false).unwrap();
            for (counter, now) in [(1_001, 60_000), (1_020, 120_000)] {
                assert_eq!(
                    receive(&mut s, (SENSOR, counter, REPORT), now),
                    SinkOutcome::PassedThrough
                );
                if s.take_dirty() {
                    journal.store(&combo(&[], s.entries())).unwrap();
                }
            }

            for boot in 1..=30 {
                let flash = journal.into_storage();
                let counters;
                (journal, s, counters) = restart(flash);
                assert_eq!(counters[0], 1_001, "boot {boot}");
                for (i, replayed) in [1_000, 1_001, 1_020].into_iter().enumerate() {
                    assert_eq!(
                        receive(&mut s, (SENSOR, replayed, REPORT), i as u32),
                        SinkOutcome::Dropped(SinkDrop::Stale),
                        "boot {boot}: replayed {replayed}"
                    );
                }
                assert_eq!(
                    receive(&mut s, (SWITCH, 1_000 + boot, PRESS), 10_000),
                    SinkOutcome::PassedThrough
                );
                assert!(s.take_dirty());
                journal.store(&combo(&[], s.entries())).unwrap();
            }
            let (_, mut s, _) = restart(journal.into_storage());
            assert_eq!(
                receive(&mut s, (SENSOR, 1_001 + S, REPORT), 0),
                SinkOutcome::PassedThrough
            );
        }

        /// As `counters_of_an_older_generation_in_use_are_kept`, for the
        /// Sink Table of a combo.
        #[test]
        fn sink_counters_of_an_older_generation_in_use_are_kept() {
            let mut older = journal(MockFlash::new());
            let fifth = |sink| combo(&[entry(1, 10)], &[sink_entry(8, sink), sink_entry(9, 5)]);
            older.store(&fifth(20)).unwrap();
            older.store(&fifth(700)).unwrap();
            let mut flash = older.into_storage();
            let mut newer = journal(MockFlash::new());
            newer
                .store(&combo(
                    &[entry(1, 74), entry(2, 84)],
                    &[sink_entry(8, 84), sink_entry(9, 69)],
                ))
                .unwrap();
            let pair = newer.into_storage().data;
            let mut pair = renumbered(&pair[..2048], 1);
            let at = 1024 + RECORD_PAYLOAD_OFFSET;
            let len = usize::from(u16::from_le_bytes([pair[1024 + 5], pair[1024 + 6]]));
            let bytes = undecodable(&pair[at..at + len], 1);
            pair[at..at + len].copy_from_slice(&bytes);
            let pair = renumbered(&pair, 1);
            flash.data[SECTOR..SECTOR + 2048].copy_from_slice(&pair);
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            for _ in 0..2 {
                let loaded = load(&mut journal).unwrap();
                assert_eq!(counters(&loaded).as_slice(), &[74]);
                assert_eq!(sink_counters(&loaded).as_slice(), &[700, 69]);
                assert_eq!(journal.current.unwrap().generation, 2);
                journal = GpProxyJournal::new(journal.into_storage(), 0, SECTOR as u32);
            }
        }

        /// As `a_stored_counter_of_zero_does_not_move`, for the Sink Table.
        #[test]
        fn a_stored_sink_counter_of_zero_does_not_move() {
            use zigbee_gp::sink::{DEFAULT_SINK_COUNTER_PERSIST_STRIDE as S, SinkConfig};
            type TestSink = zigbee_gp::sink::Sink<GP_SINK_TABLE_ENTRIES, 4>;
            let mut s = TestSink::new(SinkConfig::default());
            s.import(sink_entry(SENSOR, 0), false).unwrap();
            let mut flash = MockFlash::new();
            // Both records of the pair with their commits, then the counter
            // record without.
            flash.programs_left = Some(5);
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            assert!(journal.store(&combo(&[], s.entries())).is_err());
            for boot in 0..3 {
                let mut flash = journal.into_storage();
                flash.programs_left = None;
                journal = GpProxyJournal::new(flash, 0, SECTOR as u32);
                let loaded = load(&mut journal).unwrap();
                assert_eq!(sink_counters(&loaded).as_slice(), &[0], "boot {boot}");
                let mut s = TestSink::new(SinkConfig::default());
                s.restore(loaded.sink_entries().next().unwrap().unwrap())
                    .unwrap();
                assert_eq!(s.entries()[0].frame_counter, S - 1);
                journal.store(&combo(&[], s.entries())).unwrap();
            }
        }

        /// Sink entries carry their own exact flags (bit 7 index records).
        #[test]
        fn sink_exact_counter_flags_round_trip() {
            let mut journal = journal(MockFlash::new());
            let switch = sink_entry(2, 20).with_counter_exact(true);
            journal
                .store(&combo(
                    &[entry(1, 10)],
                    &[switch.clone(), sink_entry(3, 30)],
                ))
                .unwrap();
            let mut rebooted =
                GpProxyJournal::<_, SECTOR>::new(journal.into_storage(), 0, SECTOR as u32);
            let loaded = load(&mut rebooted).unwrap();
            let flags: heapless::Vec<bool, 8> = loaded
                .sink_entries()
                .map(|e| e.unwrap().counter_exact())
                .collect();
            assert_eq!(flags.as_slice(), &[true, false]);
            assert_eq!(exact_bits(&loaded).as_slice(), &[false]);
            // A press: one sink counter record, still exact.
            let mut pressed = switch.clone();
            pressed.frame_counter = 21;
            rebooted
                .store(&combo(&[entry(1, 10)], &[pressed, sink_entry(3, 30)]))
                .unwrap();
            let mut again =
                GpProxyJournal::<_, SECTOR>::new(rebooted.into_storage(), 0, SECTOR as u32);
            let loaded = load(&mut again).unwrap();
            assert_eq!(sink_counters(&loaded).as_slice(), &[21, 30]);
            assert!(
                loaded
                    .sink_entries()
                    .next()
                    .unwrap()
                    .unwrap()
                    .counter_exact()
            );
        }

        #[test]
        fn sink_snapshot_round_trips_and_counts_as_content() {
            let snapshot = combo(&[], &[sink_entry(1, 7), sink_entry(2, 9)]);
            assert!(!snapshot.is_empty());
            assert_eq!(snapshot.len(), 0);
            assert_eq!(snapshot.sink_len(), 2);
            assert_eq!(sink_counters(&snapshot).as_slice(), &[7, 9]);
            assert!(PersistentGpProxyTable::default().is_empty());
            let full: heapless::Vec<SinkEntry, GP_SINK_TABLE_ENTRIES> = (0..GP_SINK_TABLE_ENTRIES
                as u32)
                .map(|i| sink_entry(i + 1, i))
                .collect();
            let over: heapless::Vec<SinkEntry, { GP_SINK_TABLE_ENTRIES + 1 }> =
                full.iter().cloned().chain([sink_entry(0x99, 9)]).collect();
            assert_eq!(
                capture(&[]).with_sink(&over).err(),
                Some(GpStoreError::Full)
            );
            let _ = capture(&[]).with_sink(&full).unwrap();
        }

        /// Pair layout: sink record then the Proxy Table record of the same
        /// generation; load restores both; a legacy journal loads with an
        /// empty Sink Table and the next sink commit writes the pair.
        #[test]
        fn journal_keeps_proxy_and_sink_tables() {
            let legacy = capture(&[entry(1, 10)]);
            let mut flash = MockFlash::new();
            flash.data[..1024].copy_from_slice(&legacy_record(4, &legacy));
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(loaded.payload(), legacy.payload());
            assert_eq!(loaded.sink_len(), 0);

            let both = combo(&[entry(1, 10)], &[sink_entry(2, 20)]);
            journal.store(&both).unwrap();
            let data = &journal.storage.data;
            assert_eq!(data[1024..1028], *b"ZBGS");
            assert_eq!(data[2048..2052], *b"ZBGP");
            assert_eq!(data[1024 + 8..1024 + 12], 5u32.to_le_bytes());
            assert_eq!(data[2048 + 8..2048 + 12], 5u32.to_le_bytes());
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            assert_eq!(load(&mut journal).unwrap(), both);

            // A sink counter change is a compact record with the sink bit.
            let moved = combo(&[entry(1, 10)], &[sink_entry(2, 84)]);
            journal.store(&moved).unwrap();
            let at = 3 * GP_PROXY_JOURNAL_SLOT_SIZE;
            assert_eq!(journal.storage.data[at..at + 4], *b"ZBGC");
            assert_eq!(journal.storage.data[at + 5], 0x80);
            assert_eq!(journal.storage.erases, 0);
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(sink_counters(&loaded).as_slice(), &[84]);
            assert_eq!(counters(&loaded).as_slice(), &[10]);
            // Unchanged: nothing written.
            let before = journal.storage.data;
            journal.store(&moved).unwrap();
            assert_eq!(journal.storage.data, before);
        }

        #[test]
        fn torn_pair_keeps_the_previous_tables() {
            let first = combo(&[entry(1, 10)], &[sink_entry(2, 20)]);
            let mut journal = journal(MockFlash::new());
            journal.store(&first).unwrap();
            // Power fails after the sink record, before the proxy record.
            let next = combo(&[entry(1, 10)], &[sink_entry(2, 20), sink_entry(3, 1)]);
            journal.storage.programs_left = Some(2);
            assert_eq!(journal.store(&next), Err(GpStoreError::Hardware));
            let mut flash = journal.into_storage();
            flash.programs_left = None;
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            assert_eq!(load(&mut journal).unwrap(), first);
            // The retry pairs records of the same (reused) generation.
            journal.store(&next).unwrap();
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            assert_eq!(load(&mut journal).unwrap(), next);
        }

        #[test]
        fn pairs_roll_over_and_an_emptied_sink_table_drops_its_record() {
            let mut journal = journal(MockFlash::new());
            let mut last = PersistentGpProxyTable::default();
            for radius in 0..6u8 {
                last = combo(&[entry_radius(1, 10, radius)], &[sink_entry(2, 20)]);
                journal.store(&last).unwrap();
            }
            assert!(journal.storage.erases >= 2);
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            assert_eq!(load(&mut journal).unwrap(), last);
            // Removing every sink entry writes a lone Proxy Table record;
            // the older sink record before it is not paired.
            let proxy_only = capture(&[entry_radius(1, 10, 9)]);
            journal.store(&proxy_only).unwrap();
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(loaded.payload(), proxy_only.payload());
            assert_eq!(loaded.sink_len(), 0);
        }

        /// A sink record left by an interrupted pair is not paired with the
        /// next (proxy-only) record, which reuses its generation.
        #[test]
        fn orphan_sink_record_is_not_resurrected() {
            let first = combo(&[entry(1, 10)], &[sink_entry(2, 20)]);
            let mut journal = journal(MockFlash::new());
            journal.store(&first).unwrap();
            journal.storage.programs_left = Some(2);
            let attempted = combo(&[entry(1, 10)], &[sink_entry(2, 20), sink_entry(3, 1)]);
            assert_eq!(journal.store(&attempted), Err(GpStoreError::Hardware));
            journal.storage.programs_left = None;
            let proxy_only = capture(&[entry(1, 10)]);
            journal.store(&proxy_only).unwrap();
            // The orphan (generation 1) sits right before the new record
            // (generation 1).
            assert_eq!(journal.storage.data[2048..2052], *b"ZBGS");
            assert_eq!(journal.storage.data[3072..3076], *b"ZBGP");
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(loaded.payload(), proxy_only.payload());
            assert_eq!(loaded.sink_len(), 0);
        }

        #[test]
        fn sink_record_of_another_generation_is_not_paired() {
            let both = combo(&[entry(1, 10)], &[sink_entry(2, 20)]);
            let mut journal = journal(MockFlash::new());
            journal.store(&both).unwrap();
            // Corrupt the sink record's CRC: the proxy record still loads.
            journal.storage.data[100] ^= 1;
            let flash = journal.into_storage();
            let mut journal = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
            let loaded = load(&mut journal).unwrap();
            assert_eq!(loaded.payload(), both.payload());
            assert_eq!(loaded.sink_len(), 0);
        }
    }

    #[test]
    fn foreign_bytes_in_both_sectors_are_erased_before_use() {
        // A window that held the tail of a larger application image or a
        // test pattern: nothing loads, and every sector is erased before
        // the journal writes into it.
        let mut flash = MockFlash::new();
        for (i, byte) in flash.data.iter_mut().enumerate() {
            *byte = (i as u8).wrapping_mul(31) ^ 0x5A;
        }
        let mut journal = journal(flash);
        assert!(load(&mut journal).is_none());
        let first = capture(&[entry(7, 100)]);
        journal.store(&first).unwrap();
        assert_eq!(load(&mut journal).unwrap().payload(), first.payload());
        // Roll over into the second (foreign) sector.
        let slots = SECTOR / GP_PROXY_JOURNAL_SLOT_SIZE + 1;
        for radius in 0..slots as u8 {
            journal
                .store(&capture(&[entry_radius(7, 200, radius)]))
                .unwrap();
        }
        let last = capture(&[entry_radius(7, 200, slots as u8 - 1)]);
        let flash = journal.into_storage();
        assert!(flash.erases >= 2);
        let mut reopened = GpProxyJournal::<_, SECTOR>::new(flash, 0, SECTOR as u32);
        assert_eq!(load(&mut reopened).unwrap().payload(), last.payload());
    }
}

#[cfg(feature = "green-power-translation-table")]
mod translations;

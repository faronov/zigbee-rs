//! APS security — link key encryption/decryption.
//!
//! The APS layer provides an additional security layer on top of NWK security.
//! While NWK security uses a shared network key, APS security uses per-device
//! link keys for end-to-end encryption between two specific devices.
//!
//! Key types (Zigbee spec 4.4.1):
//! - **Trust Center Master Key**: pre-installed, used to derive TC link key
//! - **Trust Center Link Key**: shared between device and TC, used to encrypt
//!   APS transport commands
//! - **Network Key**: distributed by TC, used for NWK-level encryption
//! - **Application Link Key**: shared between two application devices for
//!   APS-level end-to-end encryption
//!
//! Zigbee 3.0 default: All devices have a well-known Trust Center link key
//! ("ZigBeeAlliance09") pre-installed. During joining, the TC uses this key
//! to distribute the actual network key securely.

pub use zigbee_crypto::AesKey;
use zigbee_crypto::{
    ForwardAesProvider, SoftwareAesProvider, aes_mmo_hash_with, ccm_star_decrypt_with,
    ccm_star_encrypt_with,
};
use zigbee_types::IeeeAddress;

/// Maximum number of link key entries (256 with `ncp-capacity`, spec 8.9).
#[cfg(feature = "trust-center")]
pub const MAX_KEY_TABLE_ENTRIES: usize = key_table_entries();
#[cfg(not(feature = "trust-center"))]
pub const MAX_KEY_TABLE_ENTRIES: usize = 16;

/// Number of distinct key-pair entries one partner can hold: a Trust Center
/// link key and an application link key (R22 Table 4-15 key types 0x01/0x03).
pub const MAX_KEY_PAIRS_PER_PARTNER: usize = 2;
/// Maximum durable replay records reserved for global commissioning keys.
///
/// Domain equality aggregates source addresses, so this capacity is available
/// for key-fingerprint changes across provisioning history rather than being
/// consumable by attacker-chosen IEEE addresses.
pub const MAX_GLOBAL_REPLAY_ENTRIES: usize = 16;
/// Live replay state has exactly one domain for each global key regime.
const MAX_ACTIVE_GLOBAL_REPLAY_DOMAINS: usize = 2;

/// Well-known Zigbee 3.0 default Trust Center link key ("ZigBeeAlliance09").
pub const DEFAULT_TC_LINK_KEY: [u8; 16] = [
    0x5A, 0x69, 0x67, 0x42, 0x65, 0x65, 0x41, 0x6C, // ZigBeeAl
    0x6C, 0x69, 0x61, 0x6E, 0x63, 0x65, 0x30, 0x39, // liance09
];

/// BDB 3.0.1 distributed-security key reserved for certification testing.
///
/// Production products must install the company-specific key received during
/// certification instead of shipping this public test value.
pub const DISTRIBUTED_SECURITY_TEST_LINK_KEY: [u8; 16] = [
    0xD0, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE, 0xDF,
];

// ── Key types ───────────────────────────────────────────────────

/// APS key types (Zigbee spec Table 4-15).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ApsKeyType {
    /// Trust Center Master Key (pre-installed)
    TrustCenterMasterKey = 0x00,
    /// Trust Center Link Key (derived from master or well-known)
    TrustCenterLinkKey = 0x01,
    /// Network Key (shared by all devices on the network)
    NetworkKey = 0x02,
    /// Application Link Key (between two application devices)
    ApplicationLinkKey = 0x03,
}

impl ApsKeyType {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0x00 => Some(Self::TrustCenterMasterKey),
            0x01 => Some(Self::TrustCenterLinkKey),
            0x02 => Some(Self::NetworkKey),
            0x03 => Some(Self::ApplicationLinkKey),
            _ => None,
        }
    }
}

// ── APS security header (auxiliary header) ──────────────────────

/// APS auxiliary security header (Zigbee spec 4.5.1).
///
/// Prepended to the APS payload when APS security is enabled.
/// ```text
/// ┌─────────────────────────────────────────────────────────┐
/// │ Security Control (1 byte)                                │
/// │  ├── Security Level    (bits 0-2)                        │
/// │  ├── Key Identifier    (bits 3-4)                        │
/// │  └── Extended Nonce    (bit 5)                            │
/// ├─────────────────────────────────────────────────────────┤
/// │ Frame Counter (4 bytes LE)                                │
/// │ Source Address (8 bytes) — if Extended Nonce bit set      │
/// │ Key Sequence Number (1 byte) — if Key ID = Network Key   │
/// └─────────────────────────────────────────────────────────┘
/// ```
#[derive(Debug, Clone)]
pub struct ApsSecurityHeader {
    /// Security control field
    pub security_control: u8,
    /// Frame counter (for replay protection)
    pub frame_counter: u32,
    /// Source IEEE address (present if extended nonce bit set)
    pub source_address: Option<IeeeAddress>,
    /// Key sequence number (present if key identifier = 0x01 Network Key)
    pub key_seq_number: Option<u8>,
}

/// Security level values (Zigbee spec Table 4-28)
pub const SEC_LEVEL_NONE: u8 = 0x00;
pub const SEC_LEVEL_MIC_32: u8 = 0x01;
pub const SEC_LEVEL_MIC_64: u8 = 0x02;
pub const SEC_LEVEL_MIC_128: u8 = 0x03;
pub const SEC_LEVEL_ENC: u8 = 0x04;
pub const SEC_LEVEL_ENC_MIC_32: u8 = 0x05;
pub const SEC_LEVEL_ENC_MIC_64: u8 = 0x06;
pub const SEC_LEVEL_ENC_MIC_128: u8 = 0x07;

/// Key identifier values (Zigbee spec Table 4-29)
pub const KEY_ID_DATA_KEY: u8 = 0x00; // Link key
pub const KEY_ID_NETWORK_KEY: u8 = 0x01; // Network key
pub const KEY_ID_KEY_TRANSPORT: u8 = 0x02; // Key-transport key
pub const KEY_ID_KEY_LOAD: u8 = 0x03; // Key-load key

impl ApsSecurityHeader {
    /// APS security default: Security Level 5 (ENC-MIC-32), Key ID = Data Key
    pub const APS_DEFAULT: u8 = SEC_LEVEL_ENC_MIC_32 | (KEY_ID_DATA_KEY << 3);

    /// APS security with extended nonce
    pub const APS_DEFAULT_EXT_NONCE: u8 = SEC_LEVEL_ENC_MIC_32 | (KEY_ID_DATA_KEY << 3) | (1 << 5);

    /// Extract security level from security control byte.
    pub fn security_level(sc: u8) -> u8 {
        sc & 0x07
    }

    /// Extract key identifier from security control byte.
    pub fn key_identifier(sc: u8) -> u8 {
        (sc >> 3) & 0x03
    }

    /// Whether extended nonce is present.
    pub fn extended_nonce(sc: u8) -> bool {
        (sc >> 5) & 1 != 0
    }

    /// Parse from raw bytes. Returns (header, bytes_consumed).
    pub fn parse(data: &[u8]) -> Option<(Self, usize)> {
        if data.len() < 5 {
            return None;
        }

        let security_control = data[0];
        let frame_counter = u32::from_le_bytes([data[1], data[2], data[3], data[4]]);
        let mut offset = 5;

        // Extended nonce: 8-byte source address
        let source_address = if Self::extended_nonce(security_control) {
            if data.len() < offset + 8 {
                return None;
            }
            let mut addr = [0u8; 8];
            addr.copy_from_slice(&data[offset..offset + 8]);
            offset += 8;
            Some(addr)
        } else {
            None
        };

        // Key sequence number: present when Key ID = 0x01 (Network Key)
        let key_seq_number = if Self::key_identifier(security_control) == KEY_ID_NETWORK_KEY {
            if data.len() <= offset {
                return None;
            }
            let seq = data[offset];
            offset += 1;
            Some(seq)
        } else {
            None
        };

        Some((
            Self {
                security_control,
                frame_counter,
                source_address,
                key_seq_number,
            },
            offset,
        ))
    }

    /// Serialize into a buffer. Returns bytes written.
    pub fn serialize(&self, buf: &mut [u8]) -> usize {
        buf[0] = self.security_control;
        buf[1..5].copy_from_slice(&self.frame_counter.to_le_bytes());
        let mut offset = 5;

        if let Some(ref addr) = self.source_address {
            buf[offset..offset + 8].copy_from_slice(addr);
            offset += 8;
        }

        if let Some(seq) = self.key_seq_number {
            buf[offset] = seq;
            offset += 1;
        }

        offset
    }
}

// ── Link key table entry ────────────────────────────────────────

/// Identifies the security material that protects one APS frame.
///
/// R22 §4.4.1 scopes *all* APS security state — the key itself, the outgoing
/// frame counter and the incoming (replay) frame counter — to a single entry
/// of the `apsDeviceKeyPairSet`, i.e. to a (partner address, key type) pair.
/// A device may simultaneously hold a Trust Center link key *and* an
/// application link key for the same partner; those are two independent
/// key-pair entries with two independent counter spaces, so "the peer" is not
/// a sufficient identity for replay protection or for reserving an outgoing
/// counter.
///
/// [`Self::PreconfiguredGlobal`] and [`Self::DistributedGlobal`] name the two
/// preconfigured global keys used before any key-pair entry exists for a
/// partner. They have no per-partner counter state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApsKeyOrigin {
    /// A key-table entry (`apsDeviceKeyPairSet`).
    KeyPair {
        /// Partner IEEE address of the entry.
        partner: IeeeAddress,
        /// Key type of the entry.
        key_type: ApsKeyType,
    },
    /// The centralized preconfigured global link key.
    PreconfiguredGlobal,
    /// The distributed-security global link key.
    DistributedGlobal,
}

/// Durable identity of one APS incoming replay domain.
#[derive(Debug, Clone, Copy)]
pub enum ApsReplayOrigin {
    KeyPair {
        partner: IeeeAddress,
        key_type: ApsKeyType,
    },
    /// Aggregate replay domain for the preconfigured global key.
    ///
    /// `source` records the authenticated sender for persistence transitions
    /// and diagnostics, but it is deliberately not part of domain equality.
    PreconfiguredGlobal { source: IeeeAddress },
    /// Aggregate replay domain for the distributed-security global key.
    ///
    /// `source` records the authenticated sender for persistence transitions
    /// and diagnostics, but it is deliberately not part of domain equality.
    DistributedGlobal { source: IeeeAddress },
}

impl PartialEq for ApsReplayOrigin {
    fn eq(&self, other: &Self) -> bool {
        match (*self, *other) {
            (
                Self::KeyPair {
                    partner: left_partner,
                    key_type: left_key_type,
                },
                Self::KeyPair {
                    partner: right_partner,
                    key_type: right_key_type,
                },
            ) => left_partner == right_partner && left_key_type == right_key_type,
            (Self::PreconfiguredGlobal { .. }, Self::PreconfiguredGlobal { .. })
            | (Self::DistributedGlobal { .. }, Self::DistributedGlobal { .. }) => true,
            _ => false,
        }
    }
}

impl Eq for ApsReplayOrigin {}

/// Durable incoming APS replay floor bound to the key that authenticated it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApsReplayCounter {
    pub origin: ApsReplayOrigin,
    pub key_fingerprint: u32,
    pub counter: u32,
}

impl ApsReplayCounter {
    pub fn from_verified(
        origin: ApsKeyOrigin,
        source: IeeeAddress,
        key: &AesKey,
        counter: u32,
    ) -> Self {
        let origin = match origin {
            ApsKeyOrigin::KeyPair { partner, key_type } => {
                ApsReplayOrigin::KeyPair { partner, key_type }
            }
            ApsKeyOrigin::PreconfiguredGlobal => ApsReplayOrigin::PreconfiguredGlobal { source },
            ApsKeyOrigin::DistributedGlobal => ApsReplayOrigin::DistributedGlobal { source },
        };
        Self {
            origin,
            key_fingerprint: zigbee_crypto::key_fingerprint(key),
            counter,
        }
    }
}

/// A key-pair entry candidate: which entry it is and the key it holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApsKeyPair {
    /// Key type of the key-table entry.
    pub key_type: ApsKeyType,
    /// Key material held by the entry.
    pub key: AesKey,
}

/// APS link key table entry — stores a per-device key.
#[derive(Debug, Clone)]
pub struct ApsLinkKeyEntry {
    /// Partner device IEEE address
    pub partner_address: IeeeAddress,
    /// 128-bit link key
    pub key: AesKey,
    /// Key type (TC link key or application link key)
    pub key_type: ApsKeyType,
    /// Outgoing frame counter for this key. With `global-aps-counter` one
    /// counter serves every key and the entry has none.
    #[cfg(not(feature = "global-aps-counter"))]
    outgoing_frame_counter: u32,
    /// Exclusive upper bound of the durably reserved outgoing-counter range.
    #[cfg(not(feature = "global-aps-counter"))]
    outgoing_frame_counter_limit: u32,
    /// Incoming frame counter for replay protection
    pub incoming_frame_counter: u32,
    /// Whether an authenticated incoming frame counter has been committed.
    pub incoming_frame_counter_valid: bool,
}

impl ApsLinkKeyEntry {
    /// `outgoing_frame_counter` and its limit are dropped with
    /// `global-aps-counter`.
    pub const fn new(
        partner_address: IeeeAddress,
        key: AesKey,
        key_type: ApsKeyType,
        outgoing_frame_counter: u32,
        outgoing_frame_counter_limit: u32,
        incoming_frame_counter: u32,
        incoming_frame_counter_valid: bool,
    ) -> Self {
        #[cfg(feature = "global-aps-counter")]
        let _ = (outgoing_frame_counter, outgoing_frame_counter_limit);
        Self {
            partner_address,
            key,
            key_type,
            #[cfg(not(feature = "global-aps-counter"))]
            outgoing_frame_counter,
            #[cfg(not(feature = "global-aps-counter"))]
            outgoing_frame_counter_limit,
            incoming_frame_counter,
            incoming_frame_counter_valid,
        }
    }

    /// The next outgoing counter of this key; 0 with `global-aps-counter`.
    pub const fn outgoing_frame_counter(&self) -> u32 {
        #[cfg(not(feature = "global-aps-counter"))]
        return self.outgoing_frame_counter;
        #[cfg(feature = "global-aps-counter")]
        0
    }

    /// The end of the reserved outgoing range of this key (exclusive); 0 with
    /// `global-aps-counter`.
    pub const fn outgoing_frame_counter_limit(&self) -> u32 {
        #[cfg(not(feature = "global-aps-counter"))]
        return self.outgoing_frame_counter_limit;
        #[cfg(feature = "global-aps-counter")]
        0
    }

    /// Set the outgoing range of this key; nothing with `global-aps-counter`.
    pub fn set_outgoing_range(&mut self, counter: u32, limit: u32) {
        self.set_outgoing_frame_counter(counter);
        self.set_outgoing_frame_counter_limit(limit);
    }

    /// The first half of [`Self::set_outgoing_range`].
    pub fn set_outgoing_frame_counter(&mut self, counter: u32) {
        #[cfg(not(feature = "global-aps-counter"))]
        {
            self.outgoing_frame_counter = counter;
        }
        #[cfg(feature = "global-aps-counter")]
        let _ = counter;
    }

    /// The second half of [`Self::set_outgoing_range`].
    pub fn set_outgoing_frame_counter_limit(&mut self, limit: u32) {
        #[cfg(not(feature = "global-aps-counter"))]
        {
            self.outgoing_frame_counter_limit = limit;
        }
        #[cfg(feature = "global-aps-counter")]
        let _ = limit;
    }
}

/// One bit per key-table slot.
struct StaleFloors([u32; MAX_KEY_TABLE_ENTRIES.div_ceil(32)]);

impl StaleFloors {
    const NONE: Self = Self([0; MAX_KEY_TABLE_ENTRIES.div_ceil(32)]);

    fn get(&self, slot: usize) -> bool {
        self.0[slot / 32] & (1 << (slot % 32)) != 0
    }

    fn set(&mut self, slot: usize, stale: bool) {
        let bit = 1 << (slot % 32);
        if stale {
            self.0[slot / 32] |= bit;
        } else {
            self.0[slot / 32] &= !bit;
        }
    }
}

// ── APS Security context ────────────────────────────────────────

/// APS security state — manages link keys and APS-level encryption.
pub struct ApsSecurity {
    /// Link key table
    key_table: heapless::Vec<ApsLinkKeyEntry, MAX_KEY_TABLE_ENTRIES>,
    /// Pre-configured Trust Center link key (default: ZigBeeAlliance09)
    default_tc_link_key: AesKey,
    /// Product-specific distributed-security global key.
    ///
    /// It is absent by default because the public BDB test key must never be
    /// mistaken for production provisioning.
    distributed_security_link_key: Option<AesKey>,
    /// Aggregate replay state for the two global commissioning keys.
    ///
    /// One floor per global key regardless of sender (finding F15, kept by design): per-sender floors would let attacker-chosen IEEE addresses exhaust the table or evict the Trust Center's floor. The accepted
    /// cost is that a *second* legitimate sender under the same global key
    /// (or a Trust Center whose APS counter restarted, e.g. after its own
    /// factory reset) is rejected until its counter passes the floor. The
    /// floor is dropped by [`Self::clear_keys`] (leave / factory reset) and
    /// whenever the global key value changes.
    global_replay_table: heapless::Vec<ApsReplayCounter, MAX_ACTIVE_GLOBAL_REPLAY_DOMAINS>,
    /// Key-pair entries whose key was replaced by [`Self::add_key`] while carrying a committed incoming floor: that floor was established under the previous key and no frame has yet been verified with the new one.
    /// One bit per `key_table` slot. It moves with the slot's entry and is clear in every unused slot.
    stale_incoming_floors: StaleFloors,
    #[cfg(feature = "global-aps-counter")]
    global_outgoing: Option<GlobalApsCounter>,
    /// The highest outgoing limit of a key read from a journal that has one
    /// per key ([`Self::note_outgoing_limit`]).
    #[cfg(feature = "global-aps-counter")]
    noted_outgoing_limit: u32,
}

impl ApsSecurity {
    pub fn new() -> Self {
        Self {
            key_table: heapless::Vec::new(),
            default_tc_link_key: DEFAULT_TC_LINK_KEY,
            distributed_security_link_key: None,
            global_replay_table: heapless::Vec::new(),
            stale_incoming_floors: StaleFloors::NONE,
            #[cfg(feature = "global-aps-counter")]
            global_outgoing: None,
            #[cfg(feature = "global-aps-counter")]
            noted_outgoing_limit: 0,
        }
    }

    fn set_stale_incoming_floor(
        &mut self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
        stale: bool,
    ) {
        if let Some(index) = self.key_index(partner, key_type) {
            self.stale_incoming_floors.set(index, stale);
        }
    }

    /// Whether the committed incoming replay floor of this key-pair entry was
    /// established under a previous key value (the key was replaced and no
    /// frame has been verified with the new key since).
    pub fn incoming_floor_predates_key(&self, partner: &IeeeAddress, key_type: ApsKeyType) -> bool {
        self.key_index(partner, key_type)
            .is_some_and(|index| self.stale_incoming_floors.get(index))
    }

    /// Reset the incoming replay floor of a key-pair entry only if it belongs
    /// to a previous key value. A floor committed under the current key is
    /// never lowered: that would re-admit already-seen frames (R22 §4.4.1.2).
    /// Returns whether the floor was reset.
    pub fn reset_stale_incoming_floor(
        &mut self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
    ) -> bool {
        if !self.incoming_floor_predates_key(partner, key_type) {
            return false;
        }
        self.set_stale_incoming_floor(partner, key_type, false);
        if let Some(entry) = self.find_key_mut(partner, key_type) {
            entry.incoming_frame_counter = 0;
            entry.incoming_frame_counter_valid = false;
            return true;
        }
        false
    }

    /// Set the default Trust Center link key.
    pub fn set_default_tc_link_key(&mut self, key: AesKey) {
        if self.default_tc_link_key != key {
            self.global_replay_table.retain(|entry| {
                !matches!(entry.origin, ApsReplayOrigin::PreconfiguredGlobal { .. })
            });
        }
        self.default_tc_link_key = key;
    }

    /// Get the default Trust Center link key.
    pub fn default_tc_link_key(&self) -> &AesKey {
        &self.default_tc_link_key
    }

    /// Install the product's distributed-security global link key.
    pub fn set_distributed_security_link_key(&mut self, key: AesKey) {
        if self.distributed_security_link_key != Some(key) {
            self.global_replay_table
                .retain(|entry| !matches!(entry.origin, ApsReplayOrigin::DistributedGlobal { .. }));
        }
        self.distributed_security_link_key = Some(key);
    }

    /// Remove the distributed-security global link key.
    pub fn clear_distributed_security_link_key(&mut self) {
        self.distributed_security_link_key = None;
        self.global_replay_table
            .retain(|entry| !matches!(entry.origin, ApsReplayOrigin::DistributedGlobal { .. }));
    }

    /// Return the configured distributed-security global link key.
    pub fn distributed_security_link_key(&self) -> Option<&AesKey> {
        self.distributed_security_link_key.as_ref()
    }

    /// Whether any currently installed APS key uses `key_fingerprint`.
    ///
    /// Replay-counter retirement uses a key-wide tombstone, so callers must
    /// not apply one while the same key material remains live in another
    /// key-pair entry or global commissioning-key domain.
    pub fn key_fingerprint_is_live(&self, key_fingerprint: u32) -> bool {
        zigbee_crypto::key_fingerprint(&self.default_tc_link_key) == key_fingerprint
            || self
                .distributed_security_link_key
                .as_ref()
                .is_some_and(|key| zigbee_crypto::key_fingerprint(key) == key_fingerprint)
            || self
                .key_table
                .iter()
                .any(|entry| zigbee_crypto::key_fingerprint(&entry.key) == key_fingerprint)
    }

    /// Whether `replay` still names the same live APS key domain.
    pub fn replay_counter_key_is_live(&self, replay: &ApsReplayCounter) -> bool {
        let key = match replay.origin {
            ApsReplayOrigin::KeyPair { partner, key_type } => {
                self.find_key(&partner, key_type).map(|entry| entry.key)
            }
            ApsReplayOrigin::PreconfiguredGlobal { .. } => Some(self.default_tc_link_key),
            ApsReplayOrigin::DistributedGlobal { .. } => self.distributed_security_link_key,
        };
        key.is_some_and(|key| zigbee_crypto::key_fingerprint(&key) == replay.key_fingerprint)
    }

    /// Add a link key to the key table. Returns Err if table is full.
    pub fn add_key(&mut self, entry: ApsLinkKeyEntry) -> Result<(), ApsLinkKeyEntry> {
        // Update existing entry for same partner
        if let Some(existing) = self.find_key_mut(&entry.partner_address, entry.key_type) {
            let key_changed = existing.key != entry.key;
            existing.key = entry.key;
            #[cfg(not(feature = "global-aps-counter"))]
            {
                existing.outgoing_frame_counter = entry.outgoing_frame_counter;
                existing.outgoing_frame_counter_limit = entry.outgoing_frame_counter_limit;
            }
            existing.incoming_frame_counter = entry.incoming_frame_counter;
            existing.incoming_frame_counter_valid = entry.incoming_frame_counter_valid;
            if key_changed {
                self.set_stale_incoming_floor(
                    &entry.partner_address,
                    entry.key_type,
                    entry.incoming_frame_counter_valid,
                );
            }
            return Ok(());
        }
        self.key_table.push(entry)?;
        Ok(())
    }

    /// Remove a link key by partner address and key type.
    pub fn remove_key(&mut self, partner: &IeeeAddress, key_type: ApsKeyType) -> bool {
        if let Some(idx) = self.key_index(partner, key_type) {
            self.wipe_and_remove_key_slot(idx);
            true
        } else {
            false
        }
    }

    /// Remove the entry at `index` without leaving its key — or a stale copy
    /// of any other key — in a released slot: the entry is swapped (both
    /// slots rewritten) to the tail, wiped there in place, then popped. The
    /// tail entry's stale-floor bit goes to `index` with it.
    fn wipe_and_remove_key_slot(&mut self, index: usize) {
        let last = self.key_table.len() - 1;
        let tail_is_stale = self.stale_incoming_floors.get(last);
        self.stale_incoming_floors.set(index, tail_is_stale);
        self.stale_incoming_floors.set(last, false);
        self.key_table.swap(index, last);
        zigbee_crypto::zeroize_key(&mut self.key_table[last].key);
        if let Some(mut removed) = self.key_table.pop() {
            zigbee_crypto::zeroize_key(&mut removed.key);
        }
    }

    /// Remove all negotiated link keys while retaining the configured default Trust Center key. Key material is wiped before the slots are released.
    #[cfg(not(feature = "global-aps-counter"))]
    pub fn clear_keys(&mut self) {
        for entry in self.key_table.iter_mut() {
            zigbee_crypto::zeroize_key(&mut entry.key);
        }
        self.key_table.clear();
        self.global_replay_table.clear();
        self.stale_incoming_floors = StaleFloors::NONE;
    }

    /// Remove application link keys while retaining Trust Center link keys.
    pub fn clear_application_link_keys(&mut self) {
        let mut index = 0;
        while index < self.key_table.len() {
            if self.key_table[index].key_type == ApsKeyType::ApplicationLinkKey {
                self.wipe_and_remove_key_slot(index);
            } else {
                index += 1;
            }
        }
    }

    /// Index of the key-pair entry for `(partner, key_type)`. Every key-table
    /// lookup goes through this one out-of-line search.
    #[inline(never)]
    fn key_index(&self, partner: &IeeeAddress, key_type: ApsKeyType) -> Option<usize> {
        self.key_table
            .iter()
            .position(|e| e.partner_address == *partner && e.key_type == key_type)
    }

    /// Find a link key for a partner device.
    pub fn find_key(
        &self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
    ) -> Option<&ApsLinkKeyEntry> {
        let index = self.key_index(partner, key_type)?;
        self.key_table.get(index)
    }

    /// Find a mutable link-key entry for a partner device.
    pub fn find_key_mut(
        &mut self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
    ) -> Option<&mut ApsLinkKeyEntry> {
        let index = self.key_index(partner, key_type)?;
        self.key_table.get_mut(index)
    }

    /// Find any link key for a partner device (TC link key preferred).
    pub fn find_any_key(&self, partner: &IeeeAddress) -> Option<&ApsLinkKeyEntry> {
        // Prefer TC link key, then application link key
        self.find_key(partner, ApsKeyType::TrustCenterLinkKey)
            .or_else(|| self.find_key(partner, ApsKeyType::ApplicationLinkKey))
    }

    /// Key-pair entries that can secure traffic with `partner`, most specific
    /// first (Trust Center link key, then application link key).
    ///
    /// An incoming APS frame does not name the key-pair entry that secured it
    /// — the key identifier only distinguishes data/key-transport/key-load
    /// derivations of *some* link key (R22 Table 4-29). When a partner holds
    /// both a Trust Center and an application link key, the receiver must be
    /// able to try each entry and bind the replay counter to the one whose MIC
    /// actually verified, instead of assuming one of them.
    pub fn key_pairs_for(
        &self,
        partner: &IeeeAddress,
    ) -> heapless::Vec<ApsKeyPair, MAX_KEY_PAIRS_PER_PARTNER> {
        let mut pairs = heapless::Vec::new();
        for key_type in [
            ApsKeyType::TrustCenterLinkKey,
            ApsKeyType::ApplicationLinkKey,
        ] {
            if let Some(entry) = self.find_key(partner, key_type) {
                let _ = pairs.push(ApsKeyPair {
                    key_type,
                    key: entry.key,
                });
            }
        }
        pairs
    }

    /// Key material currently installed for `origin`.
    ///
    /// Returns `None` when the key-pair entry named by `origin` has been
    /// removed (a Remove-Device, a re-key that dropped the entry, or a factory
    /// reset), so a caller that must re-secure a frame fails explicitly rather
    /// than falling back to another key.
    pub fn key_for_origin(&self, origin: &ApsKeyOrigin) -> Option<AesKey> {
        match origin {
            ApsKeyOrigin::KeyPair { partner, key_type } => {
                self.find_key(partner, *key_type).map(|entry| entry.key)
            }
            ApsKeyOrigin::PreconfiguredGlobal => Some(self.default_tc_link_key),
            ApsKeyOrigin::DistributedGlobal => self.distributed_security_link_key,
        }
    }

    /// Get the key table as a slice.
    pub fn key_table(&self) -> &[ApsLinkKeyEntry] {
        &self.key_table
    }

    /// Number of keys in the table.
    pub fn key_count(&self) -> usize {
        self.key_table.len()
    }

    /// Check incoming frame counter for replay (read-only — does NOT update state).
    /// Returns true if the frame counter is valid (newer than last seen).
    /// Call `commit_frame_counter()` only after successful MIC verification.
    pub fn check_frame_counter(
        &self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
        counter: u32,
    ) -> bool {
        if let Some(entry) = self.find_key(partner, key_type) {
            !entry.incoming_frame_counter_valid || counter > entry.incoming_frame_counter
        } else {
            // Unknown partner — allow with default TC link key (first contact)
            true
        }
    }

    /// Commit frame counter after successful decryption + MIC verification.
    /// This is the second phase of the two-phase replay protection.
    pub fn commit_frame_counter(
        &mut self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
        counter: u32,
    ) {
        if let Some(entry) = self
            .find_key_mut(partner, key_type)
            .filter(|e| !e.incoming_frame_counter_valid || counter > e.incoming_frame_counter)
        {
            entry.incoming_frame_counter = counter;
            entry.incoming_frame_counter_valid = true;
            // The floor is now established under the current key.
            self.set_stale_incoming_floor(partner, key_type, false);
        }
    }

    /// Replay check scoped to the key-pair entry that would decrypt the frame.
    ///
    /// The replay window belongs to the key, not to the peer: a partner that
    /// holds both a Trust Center and an application link key has two
    /// independent windows, and advancing one must never suppress or admit a
    /// frame protected by the other.
    ///
    /// Global keys have no key-pair entry and therefore no committed counter;
    /// they are used only for the initial authenticated key transport.
    pub fn check_frame_counter_for(&self, origin: &ApsKeyOrigin, counter: u32) -> bool {
        match origin {
            ApsKeyOrigin::KeyPair { partner, key_type } => {
                self.check_frame_counter(partner, *key_type, counter)
            }
            ApsKeyOrigin::PreconfiguredGlobal | ApsKeyOrigin::DistributedGlobal => true,
        }
    }

    /// Commit a verified frame counter to the key-pair entry named by
    /// `origin`. Call only after the MIC has verified with that entry's key.
    pub fn commit_frame_counter_for(&mut self, origin: &ApsKeyOrigin, counter: u32) {
        if let ApsKeyOrigin::KeyPair { partner, key_type } = origin {
            self.commit_frame_counter(partner, *key_type, counter);
        }
    }

    /// Check a replay floor for either a key-pair entry or an aggregate global
    /// commissioning-key domain.
    pub fn check_replay_counter(&self, replay: &ApsReplayCounter) -> bool {
        match replay.origin {
            ApsReplayOrigin::KeyPair { partner, key_type } => {
                self.check_frame_counter(&partner, key_type, replay.counter)
            }
            ApsReplayOrigin::PreconfiguredGlobal { .. }
            | ApsReplayOrigin::DistributedGlobal { .. } => {
                if let Some(entry) = self
                    .global_replay_table
                    .iter()
                    .find(|entry| entry.origin == replay.origin)
                {
                    replay.counter > entry.counter
                } else {
                    !self.global_replay_table.is_full()
                }
            }
        }
    }

    /// Commit a verified APS replay floor after durable storage succeeds.
    pub fn commit_replay_counter(&mut self, replay: ApsReplayCounter) {
        match replay.origin {
            ApsReplayOrigin::KeyPair { partner, key_type } => {
                self.commit_frame_counter(&partner, key_type, replay.counter);
            }
            ApsReplayOrigin::PreconfiguredGlobal { .. }
            | ApsReplayOrigin::DistributedGlobal { .. } => {
                if let Some(entry) = self
                    .global_replay_table
                    .iter_mut()
                    .find(|entry| entry.origin == replay.origin)
                {
                    if replay.counter > entry.counter {
                        *entry = replay;
                    }
                } else {
                    let _ = self.global_replay_table.push(replay);
                }
            }
        }
    }

    /// Restore a durable APS replay floor only if its key identity still
    /// matches live security material.
    pub fn restore_replay_counter(&mut self, replay: ApsReplayCounter) -> bool {
        let key = match replay.origin {
            ApsReplayOrigin::KeyPair { partner, key_type } => {
                self.find_key(&partner, key_type).map(|entry| entry.key)
            }
            ApsReplayOrigin::PreconfiguredGlobal { .. } => Some(self.default_tc_link_key),
            ApsReplayOrigin::DistributedGlobal { .. } => self.distributed_security_link_key,
        };
        let Some(key) = key else {
            return false;
        };
        if zigbee_crypto::key_fingerprint(&key) != replay.key_fingerprint {
            return false;
        }
        self.commit_replay_counter(replay);
        true
    }

    /// Increment outgoing frame counter for a partner key. Returns the pre-increment value.
    #[cfg(not(feature = "global-aps-counter"))]
    pub fn next_frame_counter(
        &mut self,
        partner: &IeeeAddress,
        key_type: ApsKeyType,
    ) -> Option<u32> {
        if let Some(entry) = self.find_key_mut(partner, key_type) {
            if entry.outgoing_frame_counter >= entry.outgoing_frame_counter_limit {
                log::error!("[APS] Link-key frame counter reservation exhausted");
                return None;
            }
            let fc = entry.outgoing_frame_counter;
            entry.outgoing_frame_counter += 1;
            Some(fc)
        } else {
            None
        }
    }

    /// Encrypt an APS payload using AES-128-CCM* with a link key.
    ///
    /// # Arguments
    /// * `aps_header` - Serialized APS header (authenticated but not encrypted)
    /// * `payload` - Plaintext APS payload
    /// * `key` - Link key to use
    /// * `security_header` - APS security auxiliary header
    ///
    /// Returns: encrypted payload + 4-byte MIC appended.
    ///
    /// Software-AES wrapper over [`Self::encrypt_with`]; the embedded data
    /// path uses `encrypt_with` with the MAC so a hardware AES backend can
    /// serve CCM*.
    pub fn encrypt(
        &self,
        aps_header: &[u8],
        payload: &[u8],
        key: &AesKey,
        security_header: &ApsSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        self.encrypt_with(
            &mut SoftwareAesProvider::new(),
            aps_header,
            payload,
            key,
            security_header,
        )
    }

    /// Encrypt an APS payload using CCM* keyed by `provider`.
    ///
    /// A hardware AES failure surfaces as `None` (never a silent software
    /// fall-back) — see the `Err` arm.
    pub fn encrypt_with<P: ForwardAesProvider>(
        &self,
        provider: &mut P,
        aps_header: &[u8],
        payload: &[u8],
        key: &AesKey,
        security_header: &ApsSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        let nonce = self.build_nonce(security_header);
        let mut cipher = provider.forward_cipher(key);
        match ccm_star_encrypt_with(&mut cipher, &nonce, aps_header, payload) {
            Ok(result) => result,
            Err(_hardware_error) => {
                log::error!("[APS] Hardware AES encrypt failed; dropping frame");
                None
            }
        }
    }

    /// Decrypt an APS payload (software-AES wrapper over
    /// [`Self::decrypt_with`]).
    pub fn decrypt(
        &self,
        aps_header: &[u8],
        ciphertext: &[u8],
        key: &AesKey,
        security_header: &ApsSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        self.decrypt_with(
            &mut SoftwareAesProvider::new(),
            aps_header,
            ciphertext,
            key,
            security_header,
        )
    }

    /// Decrypt and verify an APS payload using CCM* keyed by `provider`.
    ///
    /// Returns `None` on a MIC mismatch **and** on a hardware AES failure —
    /// both hard failures with no software fall-back.
    pub fn decrypt_with<P: ForwardAesProvider>(
        &self,
        provider: &mut P,
        aps_header: &[u8],
        ciphertext: &[u8],
        key: &AesKey,
        security_header: &ApsSecurityHeader,
    ) -> Option<heapless::Vec<u8, 128>> {
        if ciphertext.len() < 4 {
            return None;
        }
        let nonce = self.build_nonce(security_header);
        let mut cipher = provider.forward_cipher(key);
        match ccm_star_decrypt_with(&mut cipher, &nonce, aps_header, ciphertext) {
            Ok(result) => result,
            Err(_hardware_error) => {
                log::error!("[APS] Hardware AES decrypt failed; dropping frame");
                None
            }
        }
    }

    /// Build CCM* nonce from APS security header.
    /// Nonce (13 bytes) = source_address(8) || frame_counter(4) || security_control(1)
    ///
    /// Per Zigbee spec B.4.1: the SecurityLevel in the nonce must use the ACTUAL
    /// security level (5 = ENC-MIC-32), not the OTA value (always 0 on the wire).
    fn build_nonce(&self, hdr: &ApsSecurityHeader) -> [u8; 13] {
        let mut nonce = [0u8; 13];
        if let Some(ref addr) = hdr.source_address {
            nonce[0..8].copy_from_slice(addr);
        }
        nonce[8..12].copy_from_slice(&hdr.frame_counter.to_le_bytes());
        // Replace OTA security level (0) with actual level (5 = ENC-MIC-32)
        let actual_sc = (hdr.security_control & !0x07) | SEC_LEVEL_ENC_MIC_32;
        nonce[12] = actual_sc;
        nonce
    }
}

impl Default for ApsSecurity {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod ccm_tests {
    use super::*;

    fn link_key_entry(partner: u8, key: u8, key_type: ApsKeyType) -> ApsLinkKeyEntry {
        ApsLinkKeyEntry::new([partner; 8], [key; 16], key_type, 0, 0x100, 0, false)
    }

    /// Key bytes of the first `slots` (previously initialised) table slots,
    /// including slots past `len()` that removal released.
    fn raw_slot_keys(security: &ApsSecurity, slots: usize) -> heapless::Vec<AesKey, 4> {
        let base = security.key_table.as_ptr();
        (0..slots)
            .map(|index| {
                // SAFETY: every inspected slot lies within the inline buffer
                // and was fully initialised by an earlier `add_key`.
                unsafe { core::ptr::read(core::ptr::addr_of!((*base.add(index)).key)) }
            })
            .collect()
    }

    /// Finding F14: removing, clearing or swap-removing link keys wipes the
    /// key material instead of leaving it in released table slots.
    #[test]
    fn removed_link_keys_do_not_linger_in_released_slots() {
        let mut security = ApsSecurity::new();
        security
            .add_key(link_key_entry(1, 0xA1, ApsKeyType::TrustCenterLinkKey))
            .unwrap();
        security
            .add_key(link_key_entry(2, 0xA2, ApsKeyType::ApplicationLinkKey))
            .unwrap();
        security
            .add_key(link_key_entry(3, 0xA3, ApsKeyType::TrustCenterLinkKey))
            .unwrap();

        // swap_remove of the first entry moves entry 3 into slot 0.
        assert!(security.remove_key(&[1; 8], ApsKeyType::TrustCenterLinkKey));
        assert!(
            !raw_slot_keys(&security, 3).contains(&[0xA1; 16]),
            "the removed key must be wiped"
        );

        security.clear_application_link_keys();
        assert!(!raw_slot_keys(&security, 3).contains(&[0xA2; 16]));
        assert!(
            security
                .find_key(&[3; 8], ApsKeyType::TrustCenterLinkKey)
                .is_some()
        );

        security.clear_keys();
        assert!(!raw_slot_keys(&security, 3).contains(&[0xA3; 16]));
    }

    /// Finding F9: replacing a key value that carries a committed floor marks
    /// the floor stale; verifying a frame under the new key, or re-adding the
    /// same key value, does not.
    #[test]
    fn replay_floor_is_stale_only_after_a_key_value_change() {
        let mut security = ApsSecurity::new();
        let partner = [7; 8];
        let mut entry = link_key_entry(7, 0x11, ApsKeyType::TrustCenterLinkKey);
        entry.incoming_frame_counter = 50;
        entry.incoming_frame_counter_valid = true;
        security.add_key(entry.clone()).unwrap();
        security.add_key(entry.clone()).unwrap();
        assert!(!security.incoming_floor_predates_key(&partner, ApsKeyType::TrustCenterLinkKey));
        assert!(!security.reset_stale_incoming_floor(&partner, ApsKeyType::TrustCenterLinkKey));

        entry.key = [0x22; 16];
        security.add_key(entry).unwrap();
        assert!(security.incoming_floor_predates_key(&partner, ApsKeyType::TrustCenterLinkKey));
        security.commit_frame_counter(&partner, ApsKeyType::TrustCenterLinkKey, 51);
        assert!(!security.incoming_floor_predates_key(&partner, ApsKeyType::TrustCenterLinkKey));
        assert!(!security.reset_stale_incoming_floor(&partner, ApsKeyType::TrustCenterLinkKey));
        assert_eq!(
            security
                .find_key(&partner, ApsKeyType::TrustCenterLinkKey)
                .unwrap()
                .incoming_frame_counter,
            51
        );
    }

    /// The stale mark belongs to a `(partner, key type)`: it follows the entry
    /// to another slot, and a slot's next entry does not inherit it. Compared
    /// with a model over a long random run of all operations on the table.
    #[test]
    fn stale_floors_follow_their_entries_through_every_table_change() {
        const KINDS: [ApsKeyType; 2] = [
            ApsKeyType::TrustCenterLinkKey,
            ApsKeyType::ApplicationLinkKey,
        ];
        // More pairs than slots with 16 entries: a refused add is covered too.
        const PARTNERS: usize = 10;
        let mut security = ApsSecurity::new();
        // Key value and stale mark of every installed pair.
        let mut model = [[None::<(u8, bool)>; 2]; PARTNERS];
        let mut random = 0x2545_F491u32;
        let (mut moved, mut refused) = (0, 0);
        for _ in 0..20_000 {
            random ^= random << 13;
            random ^= random >> 17;
            random ^= random << 5;
            let partner = (random >> 8) as usize % PARTNERS;
            let kind = (random >> 16) as usize % 2;
            let address = [partner as u8; 8];
            match random % 64 {
                0..=31 => {
                    let mut entry =
                        link_key_entry(partner as u8, (random >> 20) as u8 % 3, KINDS[kind]);
                    entry.incoming_frame_counter_valid = random >> 24 & 1 != 0;
                    let (key, valid) = (entry.key[0], entry.incoming_frame_counter_valid);
                    if security.add_key(entry).is_err() {
                        refused += 1;
                        assert_eq!(security.key_count(), MAX_KEY_TABLE_ENTRIES);
                        continue;
                    }
                    let stale = match model[partner][kind] {
                        None => false,
                        Some((old, stale)) if old == key => stale,
                        Some(_) => valid,
                    };
                    model[partner][kind] = Some((key, stale));
                }
                32..=50 => {
                    let tail = security
                        .key_table
                        .last()
                        .map(|entry| (entry.partner_address, entry.key_type));
                    let removed = security.remove_key(&address, KINDS[kind]);
                    assert_eq!(removed, model[partner][kind].take().is_some());
                    moved += u32::from(removed && tail != Some((address, KINDS[kind])));
                }
                51..=56 => {
                    security.commit_frame_counter(&address, KINDS[kind], u32::MAX);
                    if let Some((_, stale)) = &mut model[partner][kind] {
                        *stale = false;
                    }
                }
                57..=60 => {
                    let stale = model[partner][kind].is_some_and(|(_, stale)| stale);
                    assert_eq!(
                        security.reset_stale_incoming_floor(&address, KINDS[kind]),
                        stale
                    );
                    if let Some((_, stale)) = &mut model[partner][kind] {
                        *stale = false;
                    }
                }
                61..=62 => {
                    security.clear_application_link_keys();
                    model.iter_mut().for_each(|kinds| kinds[1] = None);
                }
                _ => {
                    security.clear_keys();
                    model = Default::default();
                }
            }
            for (partner, kinds) in model.iter().enumerate() {
                for (kind, expected) in kinds.iter().enumerate() {
                    assert_eq!(
                        security.incoming_floor_predates_key(&[partner as u8; 8], KINDS[kind]),
                        expected.is_some_and(|(_, stale)| stale),
                    );
                }
            }
            let unused = security.key_count()..MAX_KEY_TABLE_ENTRIES;
            assert!(
                unused
                    .clone()
                    .all(|slot| !security.stale_incoming_floors.get(slot))
            );
        }
        assert!(moved > 100, "entries moved to another slot: {moved}");
        assert!(MAX_KEY_TABLE_ENTRIES > 2 * PARTNERS || refused > 0);
    }

    #[test]
    fn aps_security_builds_the_expected_nonce() {
        let security = ApsSecurity::new();
        let header = ApsSecurityHeader {
            security_control: 0x30,
            frame_counter: 0x000B_5053,
            source_address: Some([0xF2, 0xA6, 0xC9, 0xFE, 0xFF, 0x27, 0x71, 0x84]),
            key_seq_number: None,
        };
        let expected_nonce = [
            0xF2, 0xA6, 0xC9, 0xFE, 0xFF, 0x27, 0x71, 0x84, 0x53, 0x50, 0x0B, 0x00, 0x35,
        ];

        assert_eq!(security.build_nonce(&header), expected_nonce);
    }

    #[test]
    fn aps_security_matches_the_shared_ccm_golden_vector() {
        let key = [
            0x4B, 0xAB, 0x0F, 0x17, 0x3E, 0x14, 0x34, 0xA2, 0xD5, 0x72, 0xE1, 0xC1, 0xEF, 0x47,
            0x87, 0x82,
        ];
        let header = ApsSecurityHeader {
            security_control: 0x30,
            frame_counter: 0x000B_5053,
            source_address: Some([0xF2, 0xA6, 0xC9, 0xFE, 0xFF, 0x27, 0x71, 0x84]),
            key_seq_number: None,
        };
        let aad = [
            0x21, 0x95, 0x35, 0x53, 0x50, 0x0B, 0x00, 0xF2, 0xA6, 0xC9, 0xFE, 0xFF, 0x27, 0x71,
            0x84,
        ];
        let plaintext = [
            0x05, 0x01, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55,
            0x66, 0x77, 0x88, 0x99, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09,
            0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10,
        ];
        let expected = [
            0xB6, 0x78, 0x43, 0xD6, 0x39, 0xC1, 0x70, 0xF2, 0x0B, 0x53, 0x6F, 0xDA, 0x11, 0xB4,
            0x67, 0xCA, 0xAF, 0xEC, 0xD6, 0xC2, 0x4C, 0xD8, 0x2D, 0xFB, 0xD1, 0xD8, 0x33, 0x8A,
            0x1D, 0xBD, 0x15, 0xEE, 0x18, 0x92, 0xAE, 0x51, 0xAB, 0x41, 0xEB,
        ];

        let encrypted = ApsSecurity::new()
            .encrypt(&aad, &plaintext, &key, &header)
            .expect("encrypt");
        assert_eq!(encrypted.as_slice(), expected);
    }

    #[test]
    fn global_key_replay_floor_is_aggregate_and_restorable() {
        let source = [0x33; 8];
        let other = [0x44; 8];
        let key = *ApsSecurity::new().default_tc_link_key();
        let replay =
            ApsReplayCounter::from_verified(ApsKeyOrigin::PreconfiguredGlobal, source, &key, 17);

        let mut first = ApsSecurity::new();
        assert!(first.check_replay_counter(&replay));
        first.commit_replay_counter(replay);
        assert!(!first.check_replay_counter(&replay));
        let other_source =
            ApsReplayCounter::from_verified(ApsKeyOrigin::PreconfiguredGlobal, other, &key, 1);
        assert!(
            !first.check_replay_counter(&other_source),
            "all users of the global key share one replay floor"
        );
        let newer_other =
            ApsReplayCounter::from_verified(ApsKeyOrigin::PreconfiguredGlobal, other, &key, 18);
        assert!(first.check_replay_counter(&newer_other));
        first.commit_replay_counter(newer_other);

        let mut rebooted = ApsSecurity::new();
        assert!(rebooted.restore_replay_counter(newer_other));
        assert!(!rebooted.check_replay_counter(&replay));
        assert!(!rebooted.check_replay_counter(&other_source));
    }

    #[test]
    fn arbitrary_sources_cannot_exhaust_global_replay_domains() {
        let mut security = ApsSecurity::new();
        let default_key = *security.default_tc_link_key();
        let distributed_key = [0xD7; 16];
        security.set_distributed_security_link_key(distributed_key);

        let established = [0xA5; 8];
        let established_key = [0x5A; 16];
        security
            .add_key(ApsLinkKeyEntry::new(
                established,
                established_key,
                ApsKeyType::ApplicationLinkKey,
                0,
                0x1000,
                77,
                true,
            ))
            .unwrap();

        // More distinct authenticated source addresses than the old table
        // capacity must still consume exactly one slot per global key.
        for counter in 1..=64u32 {
            let mut source = [0xC0; 8];
            source[..4].copy_from_slice(&counter.to_le_bytes());

            let preconfigured = ApsReplayCounter::from_verified(
                ApsKeyOrigin::PreconfiguredGlobal,
                source,
                &default_key,
                counter,
            );
            assert!(security.check_replay_counter(&preconfigured));
            security.commit_replay_counter(preconfigured);

            let distributed = ApsReplayCounter::from_verified(
                ApsKeyOrigin::DistributedGlobal,
                source,
                &distributed_key,
                counter,
            );
            assert!(security.check_replay_counter(&distributed));
            security.commit_replay_counter(distributed);
        }

        assert_eq!(security.global_replay_table.len(), 2);

        let unseen_source = [0xE1; 8];
        let default_replay = ApsReplayCounter::from_verified(
            ApsKeyOrigin::PreconfiguredGlobal,
            unseen_source,
            &default_key,
            64,
        );
        let distributed_replay = ApsReplayCounter::from_verified(
            ApsKeyOrigin::DistributedGlobal,
            unseen_source,
            &distributed_key,
            64,
        );
        assert!(!security.check_replay_counter(&default_replay));
        assert!(!security.check_replay_counter(&distributed_replay));

        let established_replay = ApsReplayCounter::from_verified(
            ApsKeyOrigin::KeyPair {
                partner: established,
                key_type: ApsKeyType::ApplicationLinkKey,
            },
            established,
            &established_key,
            77,
        );
        assert!(
            !security.check_replay_counter(&established_replay),
            "global-domain churn must not weaken an established key-pair floor"
        );
    }
}

// ── Matyas-Meyer-Oseas Hash & HMAC-MMO ──────────────────────────
// Used for APS key derivation (Zigbee spec Appendix B).

/// HMAC-MMO keyed hash (Zigbee spec B.1.4), keyed through `provider`.
///
/// HMAC(Key, M) = Hash( (Key XOR opad) || Hash( (Key XOR ipad) || M ) ).
/// Returns `None` on an AES backend failure.
fn hmac_mmo_with<P: ForwardAesProvider>(
    provider: &mut P,
    key: &[u8; 16],
    message: &[u8],
) -> Option<[u8; 16]> {
    let mut ipad_key = [0x36u8; 16];
    let mut opad_key = [0x5Cu8; 16];
    for i in 0..16 {
        ipad_key[i] ^= key[i];
        opad_key[i] ^= key[i];
    }

    // Inner hash: Hash(ipad_key || message)
    let mut inner_input = [0u8; 48]; // 16 + max 16 bytes message
    inner_input[..16].copy_from_slice(&ipad_key);
    let inner_len = 16 + message.len();
    inner_input[16..inner_len].copy_from_slice(message);
    let inner_hash = aes_mmo_hash_with(provider, &inner_input[..inner_len]).ok();
    zigbee_crypto::zeroize(&mut inner_input);
    zigbee_crypto::zeroize_key(&mut ipad_key);
    let Some(mut inner_hash) = inner_hash else {
        zigbee_crypto::zeroize_key(&mut opad_key);
        return None;
    };

    // Outer hash: Hash(opad_key || inner_hash)
    let mut outer_input = [0u8; 32];
    outer_input[..16].copy_from_slice(&opad_key);
    outer_input[16..32].copy_from_slice(&inner_hash);
    let result = aes_mmo_hash_with(provider, &outer_input).ok();
    // The pads and the inner hash are key-equivalent; wipe the stack copies.
    zigbee_crypto::zeroize(&mut outer_input);
    zigbee_crypto::zeroize_key(&mut opad_key);
    zigbee_crypto::zeroize_key(&mut inner_hash);
    result
}

/// Derive Key-Transport Key from TC link key (Zigbee spec §4.5.3.4).
///
/// Key-Transport Key = HMAC-MMO(Link Key, 0x00). Software-AES wrapper over
/// [`derive_key_transport_key_with`].
pub fn derive_key_transport_key(link_key: &AesKey) -> AesKey {
    derive_key_transport_key_with(&mut SoftwareAesProvider::new(), link_key)
        .expect("software AES is infallible")
}

/// [`derive_key_transport_key`] keyed through `provider`; `None` on an AES
/// backend failure.
pub fn derive_key_transport_key_with<P: ForwardAesProvider>(
    provider: &mut P,
    link_key: &AesKey,
) -> Option<AesKey> {
    hmac_mmo_with(provider, link_key, &[0x00])
}

/// Derive Key-Load Key from TC link key (Zigbee spec §4.5.3.4).
///
/// Key-Load Key = HMAC-MMO(Link Key, 0x02). Software-AES wrapper over
/// [`derive_key_load_key_with`].
pub fn derive_key_load_key(link_key: &AesKey) -> AesKey {
    derive_key_load_key_with(&mut SoftwareAesProvider::new(), link_key)
        .expect("software AES is infallible")
}

/// [`derive_key_load_key`] keyed through `provider`; `None` on an AES backend
/// failure.
pub fn derive_key_load_key_with<P: ForwardAesProvider>(
    provider: &mut P,
    link_key: &AesKey,
) -> Option<AesKey> {
    hmac_mmo_with(provider, link_key, &[0x02])
}

/// Derive the Verify-Key hash for APSME-VERIFY-KEY (Zigbee spec B.1.4).
///
/// Verify-Key Hash = HMAC-MMO(Link Key, 0x03). The source IEEE address is a
/// separate command field and is not part of the keyed-hash input.
/// Software-AES wrapper over [`derive_verify_key_hash_with`].
pub fn derive_verify_key_hash(link_key: &AesKey) -> AesKey {
    derive_verify_key_hash_with(&mut SoftwareAesProvider::new(), link_key)
        .expect("software AES is infallible")
}

/// [`derive_verify_key_hash`] keyed through `provider`; `None` on an AES
/// backend failure.
pub fn derive_verify_key_hash_with<P: ForwardAesProvider>(
    provider: &mut P,
    link_key: &AesKey,
) -> Option<AesKey> {
    hmac_mmo_with(provider, link_key, &[0x03])
}

/// The unique Trust Center link key an EmberZNet Trust Center in hashed
/// link-key mode (`EMBER_TRUST_CENTER_USES_HASHED_LINK_KEY`) uses for
/// `device`: the keyed hash (B.1.4) of the device's EUI-64 with the root
/// key `root` (`stack_specific.ezsp.hashed_tclk` of an EmberZNet backup).
///
/// GSDK 4.5.0 `protocol/zigbee/stack/security/zigbee-security-manager-
/// no-vault.c` `zb_sec_man_derive_key` (`SL_ZB_SEC_MAN_DERIVED_KEY_TYPE_
/// TC_HASHED_LINK_KEY`): `sl_zb_sec_man_hmac_aes_mmo(context->eui64, 8, ..)`
/// keyed with the loaded root, the same HMAC (pads 0x36/0x5C, AES-MMO) as
/// [`derive_key_transport_key`]; `aps-keys.c` `sli_zigbee_get_link_key`
/// passes the `EmberEUI64` as stored, i.e. in over-the-air (little-endian)
/// byte order, which is the order of [`IeeeAddress`] here.
/// Software-AES wrapper over [`derive_ezsp_hashed_link_key_with`].
pub fn derive_ezsp_hashed_link_key(root: &AesKey, device: &[u8; 8]) -> AesKey {
    derive_ezsp_hashed_link_key_with(&mut SoftwareAesProvider::new(), root, device)
        .expect("software AES is infallible")
}

/// [`derive_ezsp_hashed_link_key`] keyed through `provider`; `None` on an
/// AES backend failure.
pub fn derive_ezsp_hashed_link_key_with<P: ForwardAesProvider>(
    provider: &mut P,
    root: &AesKey,
    device: &[u8; 8],
) -> Option<AesKey> {
    hmac_mmo_with(provider, root, device)
}

#[cfg(test)]
mod mmo_tests {
    use super::*;

    /// "ZigBeeAlliance09" default global TC link key.
    const ZBA09: AesKey = [
        0x5A, 0x69, 0x67, 0x42, 0x65, 0x65, 0x41, 0x6C, 0x6C, 0x69, 0x61, 0x6E, 0x63, 0x65, 0x30,
        0x39,
    ];

    /// Zigbee spec §B.6 reference: HMAC-MMO(ZBA09, 0x00) = Key-Transport Key.
    #[test]
    fn key_transport_key_zba09() {
        let kt = derive_key_transport_key(&ZBA09);
        assert_eq!(
            kt,
            [
                0x4B, 0xAB, 0x0F, 0x17, 0x3E, 0x14, 0x34, 0xA2, 0xD5, 0x72, 0xE1, 0xC1, 0xEF, 0x47,
                0x87, 0x82,
            ]
        );
    }

    /// HMAC-MMO(ZBA09, 0x02) = Key-Load Key (verified via pycryptodome).
    #[test]
    fn key_load_key_zba09() {
        let kl = derive_key_load_key(&ZBA09);
        assert_eq!(
            kl,
            [
                0xC5, 0xA4, 0x70, 0x35, 0xC3, 0x32, 0xCC, 0xBF, 0x25, 0x15, 0x71, 0xD8, 0xBA, 0xDE,
                0xD1, 0x88,
            ]
        );
    }

    /// Zigbee specification Annex C.6.1 (keyed hash function for message
    /// authentication): key 0x40..=0x4F, message 0xC0.
    #[test]
    fn keyed_hash_specification_vector() {
        let key: AesKey = core::array::from_fn(|i| 0x40 + i as u8);
        assert_eq!(
            hmac_mmo_with(&mut SoftwareAesProvider::new(), &key, &[0xC0]),
            Some([
                0x45, 0x12, 0x80, 0x7B, 0xF9, 0x4C, 0xB3, 0x40, 0x0F, 0x0E, 0x2C, 0x25, 0xFB, 0x76,
                0xE9, 0x99,
            ])
        );
    }

    /// EmberZNet hashed link key: the keyed hash of the EUI-64 bytes in
    /// over-the-air order. Regression vectors of this implementation, whose
    /// keyed hash matches the specification vector above; the hardware
    /// cross-check against a key an EmberZNet Trust Center derived is gate
    /// H5 of the host-protocol specification.
    #[test]
    fn ezsp_hashed_link_key_vectors() {
        let root: AesKey = core::array::from_fn(|i| 0x40 + i as u8);
        // EUI-64 60:55:F9:00:00:0A:0B:0C, stored least-significant first.
        let device = [0x0C, 0x0B, 0x0A, 0x00, 0x00, 0xF9, 0x55, 0x60];
        assert_eq!(
            derive_ezsp_hashed_link_key(&root, &device),
            [
                0x5E, 0x48, 0xA2, 0xD0, 0x01, 0xEB, 0x29, 0xD3, 0x2A, 0xE7, 0x43, 0x56, 0xDE, 0xDA,
                0xDB, 0x0C,
            ]
        );
        assert_eq!(
            derive_ezsp_hashed_link_key(&ZBA09, &device),
            [
                0x85, 0x36, 0x30, 0xDA, 0x4E, 0xB9, 0x88, 0xA4, 0x54, 0x10, 0x1B, 0xC6, 0xE9, 0x65,
                0xC8, 0xAF,
            ]
        );
        // The byte order matters, and every device gets its own key.
        let mut reversed = device;
        reversed.reverse();
        assert_ne!(
            derive_ezsp_hashed_link_key(&root, &device),
            derive_ezsp_hashed_link_key(&root, &reversed)
        );
        // host-protocol-vectors/ezsp_hashed_tclk.json (independent Python
        // implementation): IEEE 00:17:88:01:02:A1:B2:C3, on-air order.
        let seed = [
            0x0F, 0x1E, 0x2D, 0x3C, 0x4B, 0x5A, 0x69, 0x78, 0x87, 0x96, 0xA5, 0xB4, 0xC3, 0xD2,
            0xE1, 0xF0,
        ];
        assert_eq!(
            derive_ezsp_hashed_link_key(&seed, &[0xC3, 0xB2, 0xA1, 0x02, 0x01, 0x88, 0x17, 0x00]),
            [
                0x89, 0x4D, 0xB2, 0x3B, 0x28, 0xA4, 0x8C, 0x56, 0x63, 0x39, 0x1D, 0x7D, 0xFF, 0x11,
                0x05, 0x5C,
            ]
        );
        assert_eq!(
            derive_ezsp_hashed_link_key(&seed, &[0x0C, 0x0B, 0x0A, 0xFE, 0xFF, 0x14, 0x2E, 0x84]),
            [
                0xFF, 0x5B, 0x23, 0x60, 0x29, 0x3D, 0x50, 0x1E, 0x7C, 0x14, 0x12, 0x64, 0x81, 0xC5,
                0x0C, 0xBD,
            ]
        );
    }

    /// HMAC-MMO(ZBA09, 0x03) = APSME-VERIFY-KEY hash.
    /// Independently verified with pycryptodome after checking the same
    /// implementation against the published 0x00 Key-Transport vector.
    #[test]
    fn verify_key_hash_zba09() {
        let vk = derive_verify_key_hash(&ZBA09);
        assert_eq!(
            vk,
            [
                0x1A, 0xB1, 0x28, 0xDF, 0x16, 0x39, 0xA1, 0x24, 0x6A, 0xAB, 0xA7, 0x2A, 0x6A, 0x55,
                0x91, 0x24,
            ]
        );
    }
}

// Global outgoing APS counter (`global-aps-counter`). Kept in a submodule
// at the end of the file so builds without the feature keep every line
// number (panic locations) of this file.
#[cfg(feature = "global-aps-counter")]
mod global;
#[cfg(feature = "global-aps-counter")]
pub use global::GlobalApsCounter;

/// Coordinator NCP link-key table (`ncp-capacity`, ZRHP spec 8.9).
#[cfg(all(test, feature = "ncp-capacity", not(feature = "ncp-capacity-compact")))]
mod ncp_capacity_tests {
    use super::*;

    fn entry(index: u16) -> ApsLinkKeyEntry {
        let [lo, hi] = index.to_le_bytes();
        ApsLinkKeyEntry::new(
            [lo, hi, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A],
            [lo; 16],
            ApsKeyType::TrustCenterLinkKey,
            0,
            0x400,
            0,
            false,
        )
    }

    #[test]
    fn the_link_key_table_holds_256_unique_keys_and_then_refuses() {
        assert_eq!(MAX_KEY_TABLE_ENTRIES, 256);
        let mut security = ApsSecurity::new();
        for index in 0..MAX_KEY_TABLE_ENTRIES as u16 {
            assert!(security.add_key(entry(index)).is_ok(), "key {index}");
        }
        assert_eq!(security.key_count(), MAX_KEY_TABLE_ENTRIES);
        let last = entry(MAX_KEY_TABLE_ENTRIES as u16 - 1);
        assert_eq!(
            security
                .find_key(&last.partner_address, ApsKeyType::TrustCenterLinkKey)
                .map(|found| found.key),
            Some(last.key)
        );
        // Fail closed: a full table refuses a new partner.
        assert!(security.add_key(entry(0x7FFF)).is_err());
    }
}

/// Compact coordinator NCP link-key table (`ncp-capacity-compact`).
#[cfg(all(test, feature = "ncp-capacity-compact"))]
mod ncp_capacity_compact_tests {
    use super::*;

    fn entry(index: u16) -> ApsLinkKeyEntry {
        let [lo, hi] = index.to_le_bytes();
        ApsLinkKeyEntry::new(
            [lo, hi, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A],
            [lo; 16],
            ApsKeyType::TrustCenterLinkKey,
            0,
            0x400,
            0,
            false,
        )
    }

    #[test]
    fn the_link_key_table_holds_128_unique_keys_and_then_refuses() {
        assert_eq!(MAX_KEY_TABLE_ENTRIES, 128);
        let mut security = ApsSecurity::new();
        for index in 0..MAX_KEY_TABLE_ENTRIES as u16 {
            assert!(security.add_key(entry(index)).is_ok(), "key {index}");
        }
        assert_eq!(security.key_count(), MAX_KEY_TABLE_ENTRIES);
        assert!(security.add_key(entry(0x7FFF)).is_err());
    }
}

/// Link-key table size: 32, 256 with `ncp-capacity`, 128 with
/// `ncp-capacity-compact` (declared last: keeps the line numbers above
/// unchanged).
#[cfg(feature = "trust-center")]
const fn key_table_entries() -> usize {
    if cfg!(feature = "ncp-capacity-compact") {
        128
    } else if cfg!(feature = "ncp-capacity") {
        256
    } else {
        32
    }
}

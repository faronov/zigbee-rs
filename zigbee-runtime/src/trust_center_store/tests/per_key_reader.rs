//! The decoder of the Trust Center record as it was when every key still had
//! an outgoing counter of its own in RAM, kept unchanged as the reference:
//! what earlier NCP firmware makes of a record, and which counter it starts
//! at. Do not adapt it to later changes of `trust_center_store`.

use super::{
    APPLICATION_KEY_REQUEST_ENTRY_LEN, ApplicationKeyRequestEntry, DEVICE_ENCODED_LEN,
    MAX_APPLICATION_KEY_REQUESTS, MAX_PENDING_UNKNOWN_REMOVALS, NetworkKeyRotation,
    NetworkKeyRotationPhase, NetworkKeyUpdateMethod, PendingApplicationLinkKey,
    PendingUnknownRemoval, ROTATION_TRAILER_LEN, STATE_HEADER_LEN, SliceSource, SnapshotSource,
    TrustCenterStoreError, UNKNOWN_REMOVAL_ENTRY_LEN, UNKNOWN_REMOVAL_HEADER_LEN,
    decode_attributes, decode_origin,
};
use heapless::Vec;
use zigbee_bdb::trust_center::{MAX_TRUST_CENTER_DEVICES, TrustCenterDevice};
use zigbee_types::{IeeeAddress, ShortAddress};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistentTrustCenterDevice {
    pub device: TrustCenterDevice,
    pub outgoing_frame_counter: u32,
    pub outgoing_frame_counter_limit: u32,
    pub incoming_frame_counter: u32,
    pub incoming_frame_counter_valid: bool,
    /// Initial Network-Key transport has not completed yet.
    pub network_key_pending: bool,
    /// Confirm-Key local submission has not been durably recorded.
    pub confirm_key_pending: Option<u8>,
    /// Parent-directed removal/local revocation intent, not proof of departure.
    pub removal_pending: bool,
    /// The router's unicast update was transmitted, not a receipt confirmation.
    pub new_network_key_delivered: bool,
    /// Router capability learned from an authenticated Device_annce.
    pub is_router: Option<bool>,
    /// New TCLK durably staged before its Transport-Key is transmitted.
    pub pending_link_key: Option<PendingTrustCenterLinkKey>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PendingTrustCenterLinkKey {
    pub key: [u8; 16],
    pub outgoing_frame_counter: u32,
    pub outgoing_frame_counter_limit: u32,
    /// Transport-Key was sent; the old key remains current until Verify-Key.
    pub transported: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PersistentTrustCenterState {
    pub extended_pan_id: IeeeAddress,
    pub pending_application_key: Option<PendingApplicationLinkKey>,
    pub rotation: Option<NetworkKeyRotation>,
    pub application_key_requests: Vec<ApplicationKeyRequestEntry, MAX_APPLICATION_KEY_REQUESTS>,
    pub devices: Vec<PersistentTrustCenterDevice, MAX_TRUST_CENTER_DEVICES>,
    pub pending_unknown_removals: Vec<PendingUnknownRemoval, MAX_PENDING_UNKNOWN_REMOVALS>,
    /// Exclusive, durably reserved limit of the global outgoing APS counter
    /// (`global-aps-counter`); 0 = never reserved (a record written before
    /// the migration, version <= 4).
    pub global_aps_limit: u32,
    /// Root key of an EmberZNet Trust Center in hashed link-key mode, kept
    /// from a restored EZSP backup (`ncp-capacity`, record version 7): every
    /// device the table does not know gets the key that Trust Center gave
    /// it (`zigbee_aps::security::derive_ezsp_hashed_link_key`).
    #[cfg(feature = "ncp-capacity")]
    pub ezsp_hashed_link_key_root: Option<[u8; 16]>,
}

impl PersistentTrustCenterState {
    pub fn new(extended_pan_id: IeeeAddress) -> Self {
        Self {
            extended_pan_id,
            pending_application_key: None,
            rotation: None,
            application_key_requests: Vec::new(),
            devices: Vec::new(),
            pending_unknown_removals: Vec::new(),
            global_aps_limit: 0,
            #[cfg(feature = "ncp-capacity")]
            ezsp_hashed_link_key_root: None,
        }
    }

    pub fn device(&self, address: &IeeeAddress) -> Option<&PersistentTrustCenterDevice> {
        self.devices
            .iter()
            .find(|device| device.device.ieee_address == *address)
    }

    pub fn validate(&self) -> Result<(), TrustCenterStoreError> {
        if self.extended_pan_id == [0u8; 8] || self.extended_pan_id == [0xFFu8; 8] {
            return Err(TrustCenterStoreError::Corrupt);
        }
        for (index, pending) in self.pending_unknown_removals.iter().enumerate() {
            if pending.parent_address == [0; 8]
                || pending.parent_address == [0xFF; 8]
                || pending.device_address == [0; 8]
                || pending.device_address == [0xFF; 8]
                || self.device(&pending.device_address).is_some()
                || self.pending_unknown_removals[index + 1..]
                    .iter()
                    .any(|other| other.device_address == pending.device_address)
            {
                return Err(TrustCenterStoreError::Corrupt);
            }
        }
        if self.pending_application_key.is_some_and(|pending| {
            pending.initiator_address == [0u8; 8]
                || pending.initiator_address == [0xFFu8; 8]
                || pending.responder_address == [0u8; 8]
                || pending.responder_address == [0xFFu8; 8]
                || pending.initiator_address == pending.responder_address
                || self.device(&pending.initiator_address).is_none()
                || self.device(&pending.responder_address).is_none()
        }) {
            return Err(TrustCenterStoreError::Corrupt);
        }
        if self.rotation.is_none()
            && self
                .devices
                .iter()
                .any(|stored| stored.new_network_key_delivered)
        {
            return Err(TrustCenterStoreError::Corrupt);
        }
        for (index, entry) in self.application_key_requests.iter().enumerate() {
            if entry.initiator_address == [0u8; 8]
                || entry.initiator_address == [0xFFu8; 8]
                || entry.responder_address == [0u8; 8]
                || entry.responder_address == [0xFFu8; 8]
                || entry.initiator_address == entry.responder_address
                || self.application_key_requests[index + 1..]
                    .iter()
                    .any(|other| other == entry)
            {
                return Err(TrustCenterStoreError::Corrupt);
            }
        }
        for (index, stored) in self.devices.iter().enumerate() {
            let device = stored.device;
            if !device.active
                || device.ieee_address == [0u8; 8]
                || device.ieee_address == [0xFFu8; 8]
                || self.devices[index + 1..]
                    .iter()
                    .any(|other| other.device.ieee_address == device.ieee_address)
                || stored.outgoing_frame_counter >= stored.outgoing_frame_counter_limit
                || stored.pending_link_key.is_some_and(|pending| {
                    pending.outgoing_frame_counter >= pending.outgoing_frame_counter_limit
                })
                || stored
                    .confirm_key_pending
                    .is_some_and(|status| status != 0x00 && status != 0xAD)
            {
                return Err(TrustCenterStoreError::Corrupt);
            }
            let provisioned =
                device.parent_address == [0u8; 8] && device.short_address == ShortAddress(0xFFFF);
            let joined = device.parent_address != [0u8; 8]
                && device.parent_address != [0xFFu8; 8]
                && device.short_address.0 <= 0xFFF7;
            if !provisioned && !joined {
                return Err(TrustCenterStoreError::Corrupt);
            }
        }
        Ok(())
    }

    /// Reset `self` in place to the empty state of `extended_pan_id`.
    pub fn reset(&mut self, extended_pan_id: IeeeAddress) {
        self.extended_pan_id = extended_pan_id;
        self.pending_application_key = None;
        self.rotation = None;
        self.application_key_requests.clear();
        self.devices.clear();
        self.pending_unknown_removals.clear();
        {
            self.global_aps_limit = 0;
        }
        #[cfg(feature = "ncp-capacity")]
        {
            self.ezsp_hashed_link_key_root = None;
        }
    }

    /// Decode into `self` in place: every field is overwritten, nothing of
    /// the previous contents survives a successful decode.
    fn decode_version_into(
        &mut self,
        source: &mut impl SnapshotSource,
        layout: Layout,
    ) -> Result<(), TrustCenterStoreError> {
        let total = source.remaining();
        let trailer_len = usize::from(layout.count_high)
            + if layout.global_limit { 4 } else { 0 }
            + if layout.hashed_root { 17 } else { 0 };
        let body_len = total
            .checked_sub(trailer_len)
            .ok_or(TrustCenterStoreError::Corrupt)?;
        let count_high = if layout.count_high {
            source.byte_at(body_len)?
        } else {
            0
        };
        let mut header = [0u8; STATE_HEADER_LEN];
        if body_len < STATE_HEADER_LEN {
            return Err(TrustCenterStoreError::Corrupt);
        }
        source.take(&mut header)?;
        let mut extended_pan_id = [0u8; 8];
        extended_pan_id.copy_from_slice(&header[0..8]);
        let count = usize::from(header[8]) | (usize::from(count_high) << 8);
        let device_bytes_len = STATE_HEADER_LEN + count * DEVICE_ENCODED_LEN;
        if count > MAX_TRUST_CENTER_DEVICES || body_len < device_bytes_len {
            return Err(TrustCenterStoreError::Corrupt);
        }
        self.reset(extended_pan_id);
        let state = self;
        state.pending_application_key = match header[9] {
            0 => {
                if header[10..43].iter().any(|byte| *byte != 0) {
                    return Err(TrustCenterStoreError::Corrupt);
                }
                None
            }
            1 => {
                if header[42] & !0x03 != 0 {
                    return Err(TrustCenterStoreError::Corrupt);
                }
                let mut initiator_address = [0u8; 8];
                initiator_address.copy_from_slice(&header[10..18]);
                let mut responder_address = [0u8; 8];
                responder_address.copy_from_slice(&header[18..26]);
                let mut key = [0u8; 16];
                key.copy_from_slice(&header[26..42]);
                Some(PendingApplicationLinkKey {
                    initiator_address,
                    responder_address,
                    key,
                    delivered_to_initiator: header[42] & 0x01 != 0,
                    delivered_to_responder: header[42] & 0x02 != 0,
                })
            }
            _ => return Err(TrustCenterStoreError::Corrupt),
        };
        let mut encoded = [0u8; DEVICE_ENCODED_LEN];
        for _ in 0..count {
            source.take(&mut encoded)?;
            state
                .devices
                .push(decode_device(&encoded, layout)?)
                .map_err(|_| TrustCenterStoreError::Full)?;
        }
        // Body bytes after the device records.
        let rest = body_len - device_bytes_len;
        if layout.rotation {
            if rest == 0 {
                return Err(TrustCenterStoreError::Corrupt);
            }
            let allow_count = usize::from(source.byte()?);
            let removal_offset = 1 + allow_count * APPLICATION_KEY_REQUEST_ENTRY_LEN + 3;
            if allow_count > MAX_APPLICATION_KEY_REQUESTS
                || rest < removal_offset
                || (!layout.unknown_removals && rest != removal_offset)
            {
                return Err(TrustCenterStoreError::Corrupt);
            }
            state.decode_application_key_requests(source, allow_count)?;
            let mut rotation = [0u8; ROTATION_TRAILER_LEN];
            source.take(&mut rotation)?;
            state.rotation = match rotation[0] {
                0 => {
                    if rotation[1] != 0 || rotation[2] != 0 {
                        return Err(TrustCenterStoreError::Corrupt);
                    }
                    None
                }
                phase => Some(NetworkKeyRotation {
                    target_sequence: rotation[1],
                    phase: NetworkKeyRotationPhase::from_u8(phase)
                        .ok_or(TrustCenterStoreError::Corrupt)?,
                    method: NetworkKeyUpdateMethod::from_u8(rotation[2])
                        .ok_or(TrustCenterStoreError::Corrupt)?,
                }),
            };
            if layout.unknown_removals {
                if rest == removal_offset {
                    return Err(TrustCenterStoreError::Corrupt);
                }
                let removal_count = usize::from(source.byte()?);
                if removal_count > MAX_PENDING_UNKNOWN_REMOVALS
                    || rest
                        != removal_offset
                            + UNKNOWN_REMOVAL_HEADER_LEN
                            + removal_count * UNKNOWN_REMOVAL_ENTRY_LEN
                {
                    return Err(TrustCenterStoreError::Corrupt);
                }
                let mut entry = [0u8; UNKNOWN_REMOVAL_ENTRY_LEN];
                for _ in 0..removal_count {
                    source.take(&mut entry)?;
                    let mut parent_address = [0; 8];
                    parent_address.copy_from_slice(&entry[0..8]);
                    let mut device_address = [0; 8];
                    device_address.copy_from_slice(&entry[8..16]);
                    state
                        .pending_unknown_removals
                        .push(PendingUnknownRemoval {
                            parent_address,
                            device_address,
                        })
                        .map_err(|_| TrustCenterStoreError::Full)?;
                }
            }
        } else if rest != 0 {
            let allow_count = usize::from(source.byte()?);
            if allow_count > MAX_APPLICATION_KEY_REQUESTS
                || rest != 1 + allow_count * APPLICATION_KEY_REQUEST_ENTRY_LEN
            {
                return Err(TrustCenterStoreError::Corrupt);
            }
            state.decode_application_key_requests(source, allow_count)?;
        }
        if layout.count_high {
            // Already applied above (peeked before the devices).
            source.byte()?;
        }
        if layout.global_limit {
            let mut limit = [0u8; 4];
            source.take(&mut limit)?;
            {
                state.global_aps_limit = u32::from_le_bytes(limit);
            }
        }
        if layout.hashed_root {
            let mut trailer = [0u8; 17];
            source.take(&mut trailer)?;
            let mut root = [0u8; 16];
            root.copy_from_slice(&trailer[1..]);
            let root = match trailer[0] {
                0 if root == [0; 16] => None,
                1 => Some(root),
                _ => return Err(TrustCenterStoreError::Corrupt),
            };
            #[cfg(feature = "ncp-capacity")]
            {
                state.ezsp_hashed_link_key_root = root;
            }
            #[cfg(not(feature = "ncp-capacity"))]
            let _ = root;
        }
        if source.remaining() != 0 {
            return Err(TrustCenterStoreError::Corrupt);
        }
        state.validate()
    }

    fn decode_application_key_requests(
        &mut self,
        source: &mut impl SnapshotSource,
        count: usize,
    ) -> Result<(), TrustCenterStoreError> {
        let mut entry = [0u8; APPLICATION_KEY_REQUEST_ENTRY_LEN];
        for _ in 0..count {
            source.take(&mut entry)?;
            let mut initiator_address = [0u8; 8];
            initiator_address.copy_from_slice(&entry[0..8]);
            let mut responder_address = [0u8; 8];
            responder_address.copy_from_slice(&entry[8..16]);
            self.application_key_requests
                .push(ApplicationKeyRequestEntry {
                    initiator_address,
                    responder_address,
                })
                .map_err(|_| TrustCenterStoreError::Full)?;
        }
        Ok(())
    }

    /// Decode a record of `version`.
    pub fn read(version: u8, bytes: &[u8]) -> Result<Self, TrustCenterStoreError> {
        let layout = layout_of(version).ok_or(TrustCenterStoreError::Corrupt)?;
        let mut state = Self::new([0; 8]);
        state.decode_version_into(&mut SliceSource::new(bytes), layout)?;
        Ok(state)
    }

    /// The global outgoing counter that firmware starts at: above every limit
    /// it finds, after a new reservation for each key.
    pub fn start(&self) -> u32 {
        let mut start = self.global_aps_limit;
        for stored in &self.devices {
            start = start.max(stored.outgoing_frame_counter_limit + 0x400);
            if let Some(pending) = stored.pending_link_key {
                start = start.max(pending.outgoing_frame_counter_limit + 0x400);
            }
        }
        start
    }
}

/// Optional sections of one record version's encoding.
#[derive(Debug, Clone, Copy)]
struct Layout {
    /// Version 2: application-key allowlist count is mandatory, followed by
    /// the network-key rotation trailer.
    pub rotation: bool,
    /// Version 3: parent-directed removal intents for unknown devices.
    unknown_removals: bool,
    /// Version 4: router capability flag in each device record.
    router_capability: bool,
    /// Version 6: high byte of the device count before the APS limit.
    count_high: bool,
    /// Version 5: durable global outgoing APS limit.
    global_limit: bool,
    /// Version 7: EZSP hashed link-key root after the global limit.
    hashed_root: bool,
}

impl Layout {
    const V1: Self = Self {
        rotation: false,
        unknown_removals: false,
        router_capability: false,
        count_high: false,
        global_limit: false,
        hashed_root: false,
    };
    const V2: Self = Self {
        rotation: true,
        ..Self::V1
    };
    const V3: Self = Self {
        unknown_removals: true,
        ..Self::V2
    };
    const V4: Self = Self {
        router_capability: true,
        ..Self::V3
    };
    const V5: Self = Self {
        global_limit: true,
        ..Self::V4
    };
    #[cfg(feature = "ncp-capacity")]
    const V6: Self = Self {
        count_high: true,
        ..Self::V5
    };
    #[cfg(feature = "ncp-capacity")]
    const V7: Self = Self {
        hashed_root: true,
        ..Self::V6
    };
}

/// The layout of record `version`; `None` for one this build cannot read.
fn layout_of(version: u8) -> Option<Layout> {
    Some(match version {
        #[cfg(feature = "ncp-capacity")]
        7 => Layout::V7,
        #[cfg(feature = "ncp-capacity")]
        6 => Layout::V6,
        5 => Layout::V5,
        4 => Layout::V4,
        3 => Layout::V3,
        2 => Layout::V2,
        1 => Layout::V1,
        _ => return None,
    })
}

fn decode_device(
    encoded: &[u8; DEVICE_ENCODED_LEN],
    layout: Layout,
) -> Result<PersistentTrustCenterDevice, TrustCenterStoreError> {
    let mut ieee_address = [0u8; 8];
    ieee_address.copy_from_slice(&encoded[0..8]);
    let mut parent_address = [0u8; 8];
    parent_address.copy_from_slice(&encoded[8..16]);
    let mut link_key = [0u8; 16];
    link_key.copy_from_slice(&encoded[18..34]);
    let key_origin = decode_origin(encoded[34])?;
    let key_attributes = decode_attributes(encoded[35])?;
    let allowed_flags = if layout.router_capability {
        0xFF
    } else if layout.rotation {
        0x7F
    } else {
        0x3F
    };
    if encoded[37] & !allowed_flags != 0 || (encoded[37] & 0x20 != 0 && encoded[37] & 0x02 == 0) {
        return Err(TrustCenterStoreError::Corrupt);
    }
    let word = |offset: usize| {
        u32::from_le_bytes([
            encoded[offset],
            encoded[offset + 1],
            encoded[offset + 2],
            encoded[offset + 3],
        ])
    };
    let pending_link_key = if encoded[37] & 0x02 != 0 {
        let mut key = [0u8; 16];
        key.copy_from_slice(&encoded[50..66]);
        Some(PendingTrustCenterLinkKey {
            key,
            outgoing_frame_counter: word(66),
            outgoing_frame_counter_limit: word(70),
            transported: encoded[37] & 0x20 != 0,
        })
    } else {
        if encoded[50..74].iter().any(|byte| *byte != 0) {
            return Err(TrustCenterStoreError::Corrupt);
        }
        None
    };
    let is_router = if layout.router_capability && encoded[37] & 0x80 != 0 {
        Some(encoded[74] & 0x40 != 0)
    } else {
        if encoded[74] & 0x40 != 0 {
            return Err(TrustCenterStoreError::Corrupt);
        }
        None
    };
    let status = encoded[74] & !0x40;
    let confirm_key_pending = if encoded[37] & 0x08 != 0 {
        Some(status)
    } else {
        if status != 0 {
            return Err(TrustCenterStoreError::Corrupt);
        }
        None
    };
    Ok(PersistentTrustCenterDevice {
        device: TrustCenterDevice {
            ieee_address,
            parent_address,
            short_address: ShortAddress(u16::from_le_bytes([encoded[16], encoded[17]])),
            link_key,
            key_origin,
            key_attributes,
            join_timeout_remaining_secs: encoded[36],
            active: true,
        },
        incoming_frame_counter_valid: encoded[37] & 0x01 != 0,
        network_key_pending: encoded[37] & 0x04 != 0,
        confirm_key_pending,
        removal_pending: encoded[37] & 0x10 != 0,
        new_network_key_delivered: layout.rotation && encoded[37] & 0x40 != 0,
        is_router,
        outgoing_frame_counter: word(38),
        outgoing_frame_counter_limit: word(42),
        incoming_frame_counter: word(46),
        pending_link_key,
    })
}

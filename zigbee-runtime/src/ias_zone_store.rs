//! Durable IAS Zone enrolment.
//!
//! ZCL r8 §8.2.2.2.3: a zone keeps `IAS_CIE_Address`, `ZoneID` and
//! `ZoneState` across resets, so a power cycle does not un-enroll it and its
//! alarms reach the CIE without a new enrolment. Without this module an
//! [`IasZoneCluster`] starts every boot un-enrolled with no CIE, and stays so
//! until the CIE happens to enroll it again.
//!
//! [`IasZonePersistence`] keeps the [`IasZoneEnrollment`] of every zone of a
//! node in one record of a [`SettingsStore`] (normally a
//! [`SettingsJournal`](crate::settings_journal::SettingsJournal): atomic,
//! CRC-checked, an interrupted write leaves the previous record), bound to
//! the network's extended PAN ID and to each zone's endpoint:
//!
//! - [`restore`](IasZonePersistence::restore), once at start-up, applies the
//!   stored enrolments only when the stack resumed the network they were
//!   made in from non-volatile state — never after a fresh join, even to
//!   the same extended PAN ID. When the stack resumed that network's
//!   credentials but is not yet joined (a secure rejoin is pending), the
//!   stored record is kept pending: [`sync`](IasZonePersistence::sync)
//!   applies it the first time the node is joined to that network again,
//!   never overwrites it meanwhile, and drops it only when the node gives
//!   the network up (the NIB's extended PAN ID is cleared or replaced, or
//!   the node is no longer commissioned: Leave, factory reset, another
//!   network);
//! - [`sync`](IasZonePersistence::sync), called from the main loop, forgets
//!   every enrolment when the node leaves its network (the NWK layer's
//!   extended PAN ID is cleared or replaced: Leave, factory reset, a fresh
//!   join elsewhere; a rejoin keeps it), and writes the record only when an
//!   enrolment changed;
//! - [`observe`](IasZonePersistence::observe) learns the CIE's endpoint
//!   from its Write of `IAS_CIE_Address` and its Zone Enroll Response, which
//!   is where the zone then sends its Enroll Request and notifications
//!   (`IAS_CIE_Address` carries no endpoint).
//!
//! A Write of another `IAS_CIE_Address` (the CIE was replaced) un-enrolls
//! the zone in the cluster itself ([`IasZoneCluster::set_cie_address`]), and
//! `sync` persists that like any other change.
//!
//! The record holds at most [`MAX_PERSISTED_IAS_ZONES`] zones; a node with
//! more is refused at [`restore`](IasZonePersistence::restore) rather than
//! silently losing some.

use zigbee_mac::MacDriver;
use zigbee_types::{IeeeAddress, ShortAddress};
use zigbee_zcl::ClusterId;
use zigbee_zcl::clusters::ias_zone::{IasZoneCluster, IasZoneEnrollment};
use zigbee_zcl::frame::ZclFrameType;

use crate::ZigbeeDevice;
use crate::event_loop::StackEvent;
use crate::role::DeviceRole;
use crate::settings_journal::{MAX_SETTINGS_PAYLOAD, SettingsError, SettingsRecord, SettingsStore};

/// First byte of the record (distinct from the NCP identity record's
/// format 1, should both ever meet in one window).
pub const IAS_ZONE_RECORD_FORMAT: u8 = 0x1A;
/// Format byte and extended PAN ID.
const HEADER_LEN: usize = 1 + 8;
/// Endpoint, CIE address, CIE endpoint (0: unknown), ZoneID, ZoneState.
const ZONE_LEN: usize = 1 + 8 + 1 + 1 + 1;
/// Zones one settings record holds.
pub const MAX_PERSISTED_IAS_ZONES: usize = (MAX_SETTINGS_PAYLOAD - HEADER_LEN) / ZONE_LEN;

const _: () = assert!(MAX_PERSISTED_IAS_ZONES >= 2);

/// One zone of the node: its endpoint and its cluster.
pub type IasZoneSlot<'a> = (u8, &'a mut IasZoneCluster);

/// Persistence failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IasZoneStoreError {
    /// The settings store failed.
    Settings(SettingsError),
    /// More zones than [`MAX_PERSISTED_IAS_ZONES`].
    TooManyZones,
}

impl From<SettingsError> for IasZoneStoreError {
    fn from(error: SettingsError) -> Self {
        Self::Settings(error)
    }
}

type Encoded = heapless::Vec<u8, MAX_SETTINGS_PAYLOAD>;

/// The record of no enrolment (also what blank storage means).
const EMPTY: [u8; 1] = [IAS_ZONE_RECORD_FORMAT];

fn encode(
    extended_pan_id: IeeeAddress,
    zones: &[IasZoneSlot<'_>],
) -> Result<Encoded, IasZoneStoreError> {
    let mut out = Encoded::new();
    let _ = out.push(IAS_ZONE_RECORD_FORMAT);
    let mut any = false;
    for (endpoint, zone) in zones {
        let enrollment = zone.enrollment();
        if enrollment.is_none() {
            continue;
        }
        if !any {
            let _ = out.extend_from_slice(&extended_pan_id);
            any = true;
        }
        let mut record = [0u8; ZONE_LEN];
        record[0] = *endpoint;
        record[1..9].copy_from_slice(&enrollment.cie_address.to_le_bytes());
        record[9] = enrollment.cie_endpoint.unwrap_or(0);
        record[10] = enrollment.zone_id.unwrap_or(0xFF);
        record[11] = u8::from(enrollment.zone_id.is_some());
        out.extend_from_slice(&record)
            .map_err(|_| IasZoneStoreError::TooManyZones)?;
    }
    Ok(out)
}

/// The extended PAN ID and the zone records of a stored record of ours;
/// `None` for anything else (another format, a torn length).
fn decode(bytes: &[u8]) -> Option<(IeeeAddress, &[u8])> {
    if bytes.first() != Some(&IAS_ZONE_RECORD_FORMAT) || bytes.len() < HEADER_LEN {
        return None;
    }
    let zones = &bytes[HEADER_LEN..];
    if !zones.len().is_multiple_of(ZONE_LEN) {
        return None;
    }
    let mut epid = [0u8; 8];
    epid.copy_from_slice(&bytes[1..HEADER_LEN]);
    Some((epid, zones))
}

fn decode_zone(record: &[u8]) -> (u8, IasZoneEnrollment) {
    let mut cie = [0u8; 8];
    cie.copy_from_slice(&record[1..9]);
    let enrolled = record[11] == 1;
    (
        record[0],
        IasZoneEnrollment {
            cie_address: u64::from_le_bytes(cie),
            cie_endpoint: (record[9] != 0).then_some(record[9]),
            zone_id: enrolled.then_some(record[10]),
        },
    )
}

/// Restore-once / forget-on-leave / write-on-change policy for the IAS
/// Zone enrolments of one node (see the [module](self) documentation).
pub struct IasZonePersistence<S> {
    store: S,
    /// The record known to be stored; `None` before [`Self::restore`] or
    /// when the store holds something else.
    saved: Option<Encoded>,
    /// The network the zones' enrolments belong to.
    network: Option<IeeeAddress>,
    /// The resumed network whose stored record (`saved`) awaits the
    /// node's rejoin before it is applied.
    pending: Option<IeeeAddress>,
}

impl<S: SettingsStore> IasZonePersistence<S> {
    pub const fn new(store: S) -> Self {
        Self {
            store,
            saved: None,
            network: None,
            pending: None,
        }
    }

    pub fn store_mut(&mut self) -> &mut S {
        &mut self.store
    }

    /// Apply the stored enrolments to `zones`; call once after the stack
    /// started. `resumed` is the extended PAN ID of the network the stack
    /// resumed from its security journal (the commissioned
    /// `PersistentSecurityState` read before the start), `None` when it
    /// joined afresh or is not on a network: only a resumed network gets its
    /// enrolments back. Returns the number of zones restored.
    ///
    /// When the stack holds the resumed network's credentials but is not
    /// joined yet (a secure rejoin is pending), nothing is applied now
    /// (`Ok(0)`): the record stays [pending](Self::restore_pending) and
    /// [`Self::sync`] applies it once the node is joined to that network.
    pub fn restore<M: MacDriver, R: DeviceRole>(
        &mut self,
        device: &ZigbeeDevice<M, R>,
        resumed: Option<IeeeAddress>,
        zones: &mut [IasZoneSlot<'_>],
    ) -> Result<usize, IasZoneStoreError> {
        if zones.len() > MAX_PERSISTED_IAS_ZONES {
            return Err(IasZoneStoreError::TooManyZones);
        }
        let record = self.store.load()?;
        let bytes = record.as_ref().map_or(&EMPTY[..], SettingsRecord::as_slice);
        // A record of another format is not ours to keep: the next change
        // replaces it.
        let ours = bytes == EMPTY || decode(bytes).is_some();
        self.saved = if ours {
            Encoded::from_slice(bytes).ok()
        } else {
            None
        };
        self.network = None;
        self.pending = None;
        let Some(network) = resumed else {
            return Ok(0);
        };
        if device.joined_extended_pan_id() == Some(network) {
            self.network = Some(network);
            return Ok(Self::apply(self.saved.as_deref(), network, zones));
        }
        // Resumed but not joined: keep the record for the rejoin while the
        // stack still holds that network and the record is that network's.
        if Self::holds_network(device, network)
            && self
                .saved
                .as_deref()
                .and_then(decode)
                .is_some_and(|(epid, _)| epid == network)
        {
            self.pending = Some(network);
        }
        Ok(0)
    }

    /// Whether a stored record awaits the node's rejoin to its network
    /// (see [`Self::restore`]).
    pub const fn restore_pending(&self) -> bool {
        self.pending.is_some()
    }

    /// Whether the stack still holds `network`'s commissioning (joined or
    /// not): it is commissioned and the NIB keeps its extended PAN ID.
    fn holds_network<M: MacDriver, R: DeviceRole>(
        device: &ZigbeeDevice<M, R>,
        network: IeeeAddress,
    ) -> bool {
        device.bdb().is_on_network() && device.bdb().zdo().nwk().nib().extended_pan_id == network
    }

    /// Apply the zones of the stored `record` when it is `network`'s;
    /// returns the number of zones applied.
    fn apply(record: Option<&[u8]>, network: IeeeAddress, zones: &mut [IasZoneSlot<'_>]) -> usize {
        let Some((epid, stored)) = record.and_then(decode) else {
            return 0;
        };
        if epid != network {
            return 0;
        }
        let mut restored = 0;
        for record in stored.chunks_exact(ZONE_LEN) {
            let (endpoint, enrollment) = decode_zone(record);
            if let Some((_, zone)) = zones.iter_mut().find(|(ep, _)| *ep == endpoint) {
                zone.restore_enrollment(enrollment);
                restored += 1;
            }
        }
        restored
    }

    /// Learn the CIE's endpoint from a received frame: a Write Attributes
    /// (`IAS_CIE_Address`) or a Zone Enroll Response to a zone's endpoint,
    /// sent by the node whose IEEE address is the zone's `IAS_CIE_Address`.
    /// Feed it every [`StackEvent`] the node reports, after the stack has
    /// processed the frame.
    pub fn observe<M: MacDriver, R: DeviceRole>(
        &mut self,
        device: &ZigbeeDevice<M, R>,
        event: &StackEvent,
        zones: &mut [IasZoneSlot<'_>],
    ) {
        let StackEvent::CommandReceived {
            src_addr,
            source_endpoint,
            endpoint,
            cluster_id,
            frame_type,
            command_id,
            ..
        } = *event
        else {
            return;
        };
        let enrolment = match frame_type {
            // Write Attributes, Undivided, No Response.
            ZclFrameType::Global => matches!(command_id, 0x02 | 0x03 | 0x05),
            // Zone Enroll Response.
            ZclFrameType::ClusterSpecific => command_id == 0x00,
        };
        if cluster_id != ClusterId::IAS_ZONE.0 || !enrolment {
            return;
        }
        let Some((_, zone)) = zones.iter_mut().find(|(ep, _)| *ep == endpoint) else {
            return;
        };
        if device
            .source_ieee(ShortAddress(src_addr))
            .is_some_and(|ieee| zone.is_from_cie(ieee))
        {
            zone.set_cie_endpoint(source_endpoint);
        }
    }

    /// Forget the enrolments of a network the node left, and store the
    /// enrolments when they changed. Returns `true` when a record was
    /// written; a failed write is retried by the next call.
    ///
    /// A record left [pending](Self::restore_pending) by [`Self::restore`]
    /// is applied here the first time the node is joined to its network,
    /// and is never overwritten while it waits; it is dropped (and the
    /// record then follows the zones as usual) once the node gives that
    /// network up.
    pub fn sync<M: MacDriver, R: DeviceRole>(
        &mut self,
        device: &ZigbeeDevice<M, R>,
        zones: &mut [IasZoneSlot<'_>],
    ) -> Result<bool, IasZoneStoreError> {
        if let Some(network) = self.pending {
            if !Self::holds_network(device, network) {
                // Leave / factory reset / another network: the stored
                // enrolments are not this node's any more.
                self.pending = None;
            } else if device.joined_extended_pan_id() == Some(network) {
                // The rejoin succeeded: the zones are enrolled again, and
                // the record they encode is the stored one.
                self.pending = None;
                self.network = Some(network);
                Self::apply(self.saved.as_deref(), network, zones);
            } else {
                // Still rejoining: keep the stored record as it is.
                return Ok(false);
            }
        }
        let nib_epid = device.bdb().zdo().nwk().nib().extended_pan_id;
        if let Some(network) = self.network
            && nib_epid != network
        {
            // Leave / factory reset (NLME-RESET clears the NIB) or another
            // network; a rejoin keeps the extended PAN ID.
            for (_, zone) in zones.iter_mut() {
                zone.forget_enrollment();
            }
            self.network = None;
        }
        let target = match device.joined_extended_pan_id() {
            Some(epid) => {
                self.network = Some(epid);
                encode(epid, zones)?
            }
            None if zones.iter().all(|(_, zone)| zone.enrollment().is_none()) => {
                Encoded::from_slice(&EMPTY).unwrap_or_default()
            }
            // Off the network with an enrolment (a rejoin in progress): the
            // stored record stays as it is.
            None => return Ok(false),
        };
        if self.saved.as_ref() == Some(&target) {
            return Ok(false);
        }
        self.store.store(&SettingsRecord::new(&target)?)?;
        self.saved = Some(target);
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use zigbee_zcl::clusters::ias_zone::ZONE_TYPE_FIRE_SENSOR;

    const EPID: IeeeAddress = [0x33; 8];
    const CIE: u64 = 0x00AA_BBCC_DDEE_FF01;

    fn enrolled(zone_id: u8, cie_endpoint: u8) -> IasZoneCluster {
        let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
        zone.set_cie_address(CIE);
        zone.set_cie_endpoint(cie_endpoint);
        zone.handle_enroll_response_from(CIE, &[0, zone_id])
            .unwrap();
        zone
    }

    #[test]
    fn records_round_trip_per_endpoint() {
        let (mut a, mut b) = (enrolled(5, 1), IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR));
        b.set_cie_address(CIE);
        let bytes = encode(EPID, &[(1, &mut a), (2, &mut b)]).unwrap();
        assert_eq!(bytes.len(), HEADER_LEN + 2 * ZONE_LEN);
        let (epid, zones) = decode(&bytes).unwrap();
        assert_eq!(epid, EPID);
        let mut it = zones.chunks_exact(ZONE_LEN).map(decode_zone);
        assert_eq!(it.next(), Some((1, a.enrollment())));
        assert_eq!(
            it.next(),
            Some((
                2,
                IasZoneEnrollment {
                    cie_address: CIE,
                    cie_endpoint: None,
                    zone_id: None,
                }
            ))
        );
        assert_eq!(it.next(), None);
    }

    /// No enrolment encodes as the one-byte empty record, whatever the
    /// network: blank flash and a forgotten enrolment read the same.
    #[test]
    fn no_enrolment_is_the_empty_record() {
        let mut zone = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
        assert_eq!(encode(EPID, &[(1, &mut zone)]).unwrap(), EMPTY);
        assert_eq!(decode(&EMPTY), None);
    }

    /// Another format (the NCP identity record is format 1) or a torn
    /// length is not a record of ours.
    #[test]
    fn foreign_and_torn_records_are_rejected() {
        let mut zone = enrolled(5, 1);
        let bytes = encode(EPID, &[(1, &mut zone)]).unwrap();
        let mut foreign = bytes.clone();
        foreign[0] = 1;
        assert_eq!(decode(&foreign), None);
        assert_eq!(decode(&bytes[..bytes.len() - 1]), None);
        assert_eq!(decode(&bytes[..HEADER_LEN - 1]), None);
        assert!(decode(&bytes[..HEADER_LEN]).is_some());
    }
}

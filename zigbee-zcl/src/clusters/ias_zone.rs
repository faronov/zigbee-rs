//! IAS Zone cluster (0x0500).

use crate::attribute::{AttributeAccess, AttributeDefinition, AttributeStore};
use crate::clusters::{AttributeStoreAccess, AttributeStoreMutAccess, Cluster};
use crate::data_types::{ZclDataType, ZclValue};
use crate::{AttributeId, ClusterId, CommandId, ZclStatus};

// Attribute IDs
pub const ATTR_ZONE_STATE: AttributeId = AttributeId(0x0000);
pub const ATTR_ZONE_TYPE: AttributeId = AttributeId(0x0001);
pub const ATTR_ZONE_STATUS: AttributeId = AttributeId(0x0002);
pub const ATTR_IAS_CIE_ADDRESS: AttributeId = AttributeId(0x0010);
pub const ATTR_ZONE_ID: AttributeId = AttributeId(0x0011);
pub const ATTR_NUM_ZONE_SENSITIVITY_LEVELS: AttributeId = AttributeId(0x0012);
pub const ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL: AttributeId = AttributeId(0x0013);

// Zone state values
pub const ZONE_STATE_NOT_ENROLLED: u8 = 0x00;
pub const ZONE_STATE_ENROLLED: u8 = 0x01;

// Zone type values
pub const ZONE_TYPE_STANDARD_CIE: u16 = 0x0000;
pub const ZONE_TYPE_MOTION_SENSOR: u16 = 0x000D;
pub const ZONE_TYPE_CONTACT_SWITCH: u16 = 0x0015;
pub const ZONE_TYPE_FIRE_SENSOR: u16 = 0x0028;
pub const ZONE_TYPE_WATER_SENSOR: u16 = 0x002A;
pub const ZONE_TYPE_CO_SENSOR: u16 = 0x002B;
pub const ZONE_TYPE_PERSONAL_EMERGENCY: u16 = 0x002C;
pub const ZONE_TYPE_VIBRATION_SENSOR: u16 = 0x002D;
pub const ZONE_TYPE_REMOTE_CONTROL: u16 = 0x010F;
pub const ZONE_TYPE_KEY_FOB: u16 = 0x0115;
pub const ZONE_TYPE_KEYPAD: u16 = 0x021D;
pub const ZONE_TYPE_STANDARD_WARNING: u16 = 0x0225;

// Command IDs (client to server)
pub const CMD_ZONE_ENROLL_RESPONSE: CommandId = CommandId(0x00);
pub const CMD_INITIATE_NORMAL_OP_MODE: CommandId = CommandId(0x01);
pub const CMD_INITIATE_TEST_MODE: CommandId = CommandId(0x02);

// Command IDs (server to client)
pub const CMD_ZONE_STATUS_CHANGE_NOTIFICATION: CommandId = CommandId(0x00);
pub const CMD_ZONE_ENROLL_REQUEST: CommandId = CommandId(0x01);

/// The zone's enrolment with its CIE: the state ZCL r8 §8.2.2.2.3 keeps
/// across resets (`IAS_CIE_Address`, `ZoneID`, `ZoneState`), and the
/// CIE's endpoint, which `IAS_CIE_Address` does not carry.
///
/// [`IasZoneCluster::enrollment`] captures it for non-volatile storage and
/// [`IasZoneCluster::restore_enrollment`] puts it back after a reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IasZoneEnrollment {
    /// `IAS_CIE_Address`; 0 (or all ones) while no CIE is set.
    pub cie_address: u64,
    /// The CIE's endpoint, learnt from its Write of `IAS_CIE_Address` or
    /// its Zone Enroll Response; `None` while unknown.
    pub cie_endpoint: Option<u8>,
    /// `ZoneID` while `ZoneState` is Enrolled, `None` while not enrolled.
    pub zone_id: Option<u8>,
}

impl IasZoneEnrollment {
    /// No CIE, not enrolled: the factory-new zone.
    pub const NONE: Self = Self {
        cie_address: 0,
        cie_endpoint: None,
        zone_id: None,
    };

    /// Whether `ieee` can be a CIE address (not unset, not all ones).
    pub const fn is_valid_cie(ieee: u64) -> bool {
        ieee != 0 && ieee != u64::MAX
    }

    /// Nothing worth keeping: no CIE (an enrolment needs one).
    pub const fn is_none(&self) -> bool {
        !Self::is_valid_cie(self.cie_address)
    }
}

/// IAS Zone cluster implementation.
pub struct IasZoneCluster {
    store: AttributeStore<10>,
    /// The CIE's endpoint (not a ZCL attribute), see
    /// [`IasZoneEnrollment::cie_endpoint`].
    cie_endpoint: Option<u8>,
}

impl IasZoneCluster {
    pub fn new(zone_type: u16) -> Self {
        let mut store = AttributeStore::new();
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_ZONE_STATE,
                data_type: ZclDataType::Enum8,
                access: AttributeAccess::ReadOnly,
                name: "ZoneState",
            },
            ZclValue::Enum8(ZONE_STATE_NOT_ENROLLED),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_ZONE_TYPE,
                data_type: ZclDataType::Enum16,
                access: AttributeAccess::ReadOnly,
                name: "ZoneType",
            },
            ZclValue::Enum16(zone_type),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_ZONE_STATUS,
                data_type: ZclDataType::Bitmap16,
                access: AttributeAccess::ReadOnly,
                name: "ZoneStatus",
            },
            ZclValue::Bitmap16(0),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_IAS_CIE_ADDRESS,
                data_type: ZclDataType::IeeeAddr,
                access: AttributeAccess::ReadWrite,
                name: "IAS_CIE_Address",
            },
            ZclValue::IeeeAddr(0),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_ZONE_ID,
                data_type: ZclDataType::U8,
                access: AttributeAccess::ReadOnly,
                name: "ZoneID",
            },
            ZclValue::U8(0xFF),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_NUM_ZONE_SENSITIVITY_LEVELS,
                data_type: ZclDataType::U8,
                access: AttributeAccess::ReadOnly,
                name: "NumberOfZoneSensitivityLevelsSupported",
            },
            ZclValue::U8(2),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL,
                data_type: ZclDataType::U8,
                access: AttributeAccess::ReadWrite,
                name: "CurrentZoneSensitivityLevel",
            },
            ZclValue::U8(0),
        );
        Self {
            store,
            cie_endpoint: None,
        }
    }

    /// Update zone status bits.
    pub fn set_zone_status(&mut self, status: u16) {
        let _ = self
            .store
            .set_raw(ATTR_ZONE_STATUS, ZclValue::Bitmap16(status));
    }

    /// Read the current zone status from the attribute store.
    pub fn get_zone_status(&self) -> u16 {
        match self.store.get(ATTR_ZONE_STATUS) {
            Some(ZclValue::Bitmap16(v)) => *v,
            _ => 0,
        }
    }

    /// Read the current zone ID from the attribute store.
    pub fn get_zone_id(&self) -> u8 {
        match self.store.get(ATTR_ZONE_ID) {
            Some(ZclValue::U8(v)) => *v,
            _ => 0xFF,
        }
    }

    /// Build a Zone Status Change Notification (command ID 0x00, server → client).
    /// Returns the payload bytes: zone_status(2) + extended_status(1) + zone_id(1) + delay(2)
    pub fn build_zone_status_change_notification(&self) -> heapless::Vec<u8, 6> {
        let mut buf = heapless::Vec::new();
        let status = self.get_zone_status();
        let _ = buf.extend_from_slice(&status.to_le_bytes());
        let _ = buf.push(0x00); // extended_status
        let zone_id = self.get_zone_id();
        let _ = buf.push(zone_id);
        let _ = buf.extend_from_slice(&0u16.to_le_bytes()); // delay
        buf
    }

    /// Build a Zone Enroll Request (command ID 0x01, server → client).
    /// Returns the payload bytes: zone_type(2) + manufacturer_code(2)
    /// The device sends this to CIE to request enrollment.
    pub fn build_zone_enroll_request(&self, manufacturer_code: u16) -> heapless::Vec<u8, 4> {
        let mut buf = heapless::Vec::new();
        let zone_type = match self.store.get(ATTR_ZONE_TYPE) {
            Some(ZclValue::Enum16(v)) => *v,
            _ => 0,
        };
        let _ = buf.extend_from_slice(&zone_type.to_le_bytes());
        let _ = buf.extend_from_slice(&manufacturer_code.to_le_bytes());
        buf
    }

    /// Check if the zone is enrolled.
    pub fn is_enrolled(&self) -> bool {
        matches!(
            self.store.get(ATTR_ZONE_STATE),
            Some(ZclValue::Enum8(ZONE_STATE_ENROLLED))
        )
    }

    /// Set the CIE IEEE address (written by the CIE during enrollment setup).
    ///
    /// Another address than the current one un-enrolls the zone, as a
    /// Write of `IAS_CIE_Address` does: an enrolment belongs to the CIE
    /// that granted it, so a replaced CIE starts a new one.
    pub fn set_cie_address(&mut self, ieee: u64) {
        let changed = self.get_cie_address() != ieee;
        let _ = self
            .store
            .set_raw(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(ieee));
        if changed {
            self.cie_changed();
        }
    }

    /// A new CIE: the old one's zone ID and endpoint no longer apply.
    fn cie_changed(&mut self) {
        self.set_zone_state(None);
        self.cie_endpoint = None;
    }

    fn set_zone_state(&mut self, zone_id: Option<u8>) {
        let state = match zone_id {
            Some(_) => ZONE_STATE_ENROLLED,
            None => ZONE_STATE_NOT_ENROLLED,
        };
        let _ = self.store.set_raw(ATTR_ZONE_STATE, ZclValue::Enum8(state));
        let _ = self
            .store
            .set_raw(ATTR_ZONE_ID, ZclValue::U8(zone_id.unwrap_or(0xFF)));
    }

    /// The CIE's endpoint, once learnt (see [`IasZoneEnrollment`]).
    pub fn cie_endpoint(&self) -> Option<u8> {
        self.cie_endpoint
    }

    /// Record the CIE's endpoint: the source endpoint of its Write of
    /// `IAS_CIE_Address` or of its Zone Enroll Response. Ignored while no
    /// CIE is set and for endpoints outside 1–240.
    pub fn set_cie_endpoint(&mut self, endpoint: u8) {
        if IasZoneEnrollment::is_valid_cie(self.get_cie_address()) && (1..=240).contains(&endpoint)
        {
            self.cie_endpoint = Some(endpoint);
        }
    }

    /// The enrolment to keep across resets (ZCL r8 §8.2.2.2.3).
    pub fn enrollment(&self) -> IasZoneEnrollment {
        let cie_address = self.get_cie_address();
        if !IasZoneEnrollment::is_valid_cie(cie_address) {
            return IasZoneEnrollment::NONE;
        }
        IasZoneEnrollment {
            cie_address,
            cie_endpoint: self.cie_endpoint,
            zone_id: self.is_enrolled().then(|| self.get_zone_id()),
        }
    }

    /// Put back an enrolment captured by [`Self::enrollment`] (at start-up,
    /// from non-volatile storage). An enrolment without a valid CIE address
    /// restores the factory-new state.
    pub fn restore_enrollment(&mut self, enrollment: IasZoneEnrollment) {
        if enrollment.is_none() {
            self.forget_enrollment();
            return;
        }
        let _ = self.store.set_raw(
            ATTR_IAS_CIE_ADDRESS,
            ZclValue::IeeeAddr(enrollment.cie_address),
        );
        self.set_zone_state(enrollment.zone_id);
        self.cie_endpoint = None;
        if let Some(endpoint) = enrollment.cie_endpoint {
            self.set_cie_endpoint(endpoint);
        }
    }

    /// Back to factory-new: no CIE, not enrolled. For a Leave of the
    /// network the enrolment was made in (a Basic Reset to Factory Defaults
    /// keeps it, see [`Cluster::reset_to_factory_defaults`]).
    pub fn forget_enrollment(&mut self) {
        let _ = self
            .store
            .set_raw(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(0));
        self.cie_changed();
    }

    /// Whether `src_ieee` is the enrolled CIE (`IAS_CIE_Address`).
    ///
    /// Only the CIE may enroll the zone: the dispatcher SHOULD call
    /// [`Self::handle_enroll_response_from`] (or check this first) instead of
    /// passing a Zone Enroll Response from any source to `handle_command`.
    pub fn is_from_cie(&self, src_ieee: u64) -> bool {
        let cie = self.get_cie_address();
        IasZoneEnrollment::is_valid_cie(cie) && cie == src_ieee
    }

    /// Process a Zone Enroll Response, accepting it only from the CIE whose
    /// address is in `IAS_CIE_Address`. Returns `Err(Failure)` and leaves the
    /// enrollment state untouched otherwise.
    pub fn handle_enroll_response_from(
        &mut self,
        src_ieee: u64,
        payload: &[u8],
    ) -> Result<(), ZclStatus> {
        if !self.is_from_cie(src_ieee) {
            return Err(ZclStatus::Failure);
        }
        self.handle_command(CMD_ZONE_ENROLL_RESPONSE, payload)
            .map(|_| ())
    }

    fn sensitivity_supported(&self, level: u8) -> bool {
        match self.store.get(ATTR_NUM_ZONE_SENSITIVITY_LEVELS) {
            Some(ZclValue::U8(n)) => level < *n,
            _ => level == 0,
        }
    }

    /// Get the CIE IEEE address.
    pub fn get_cie_address(&self) -> u64 {
        match self.store.get(ATTR_IAS_CIE_ADDRESS) {
            Some(ZclValue::IeeeAddr(v)) => *v,
            _ => 0,
        }
    }
}

impl AttributeStoreMutAccess for IasZoneCluster {
    /// A Write of another `IAS_CIE_Address` un-enrolls the zone (see
    /// [`IasZoneCluster::set_cie_address`]); writing the same address
    /// again keeps the enrolment. ZCL r8 §8.2.2.2.3.1 leaves it to the zone
    /// when to permit the write; refusing it while enrolled would strand
    /// the zone when its CIE is replaced.
    fn set(&mut self, id: AttributeId, value: ZclValue) -> Result<(), ZclStatus> {
        AttributeStoreMutAccess::validate_set(self, id, &value)?;
        let before = self.get_cie_address();
        self.store.set(id, value)?;
        if id == ATTR_IAS_CIE_ADDRESS && self.get_cie_address() != before {
            self.cie_changed();
        }
        Ok(())
    }
    fn set_raw(&mut self, id: AttributeId, value: ZclValue) -> Result<(), ZclStatus> {
        self.store.set_raw(id, value)
    }
    fn find(&self, id: AttributeId) -> Option<&AttributeDefinition> {
        self.store.find(id)
    }
    fn validate_set(&self, id: AttributeId, value: &ZclValue) -> Result<(), ZclStatus> {
        self.store.validate_set(id, value)?;
        match (id, value) {
            (ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL, ZclValue::U8(v))
                if !self.sensitivity_supported(*v) =>
            {
                Err(ZclStatus::InvalidValue)
            }
            _ => Ok(()),
        }
    }
}

impl Cluster for IasZoneCluster {
    fn cluster_id(&self) -> ClusterId {
        ClusterId::IAS_ZONE
    }

    fn handle_command(
        &mut self,
        cmd_id: CommandId,
        payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        match cmd_id {
            CMD_ZONE_ENROLL_RESPONSE => {
                if payload.len() < 2 {
                    return Err(ZclStatus::MalformedCommand);
                }
                // Success (0x00) enrolls with the given ZoneID; any other
                // code (not supported / no enroll permit / too many zones)
                // leaves the zone un-enrolled (ZCL r8 §8.2.2.3.1).
                self.set_zone_state((payload[0] == 0x00).then_some(payload[1]));
                Ok(heapless::Vec::new())
            }
            CMD_INITIATE_NORMAL_OP_MODE => Ok(heapless::Vec::new()),
            CMD_INITIATE_TEST_MODE => {
                // Payload: test mode duration (u8) + current zone sensitivity level (u8)
                if payload.len() < 2 {
                    return Err(ZclStatus::MalformedCommand);
                }
                let _test_mode_duration = payload[0];
                // Only supported sensitivity levels are applied; an
                // unsupported level keeps the current one.
                if self.sensitivity_supported(payload[1]) {
                    let _ = self.store.set_raw(
                        ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL,
                        ZclValue::U8(payload[1]),
                    );
                }
                Ok(heapless::Vec::new())
            }
            _ => Err(ZclStatus::UnsupClusterCommand),
        }
    }

    fn handle_command_from(
        &mut self,
        src_ieee: Option<u64>,
        cmd_id: CommandId,
        payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        if cmd_id == CMD_ZONE_ENROLL_RESPONSE {
            // Only the CIE may enroll the zone.
            let src_ieee = src_ieee.ok_or(ZclStatus::Failure)?;
            return self
                .handle_enroll_response_from(src_ieee, payload)
                .map(|()| heapless::Vec::new());
        }
        self.handle_command(cmd_id, payload)
    }

    fn received_commands(&self) -> heapless::Vec<u8, 32> {
        let mut v = heapless::Vec::new();
        let _ = v.push(CMD_ZONE_ENROLL_RESPONSE.0);
        let _ = v.push(CMD_INITIATE_NORMAL_OP_MODE.0);
        let _ = v.push(CMD_INITIATE_TEST_MODE.0);
        v
    }

    fn generated_commands(&self) -> heapless::Vec<u8, 32> {
        let mut v = heapless::Vec::new();
        let _ = v.push(CMD_ZONE_STATUS_CHANGE_NOTIFICATION.0);
        let _ = v.push(CMD_ZONE_ENROLL_REQUEST.0);
        v
    }

    fn attributes(&self) -> &dyn AttributeStoreAccess {
        &self.store
    }
    fn attributes_mut(&mut self) -> &mut dyn AttributeStoreMutAccess {
        self
    }

    /// `ZoneState`/`ZoneID`/`IAS_CIE_Address` describe the CIE enrollment
    /// relationship — analogous to a binding — and MUST NOT be cleared by a
    /// Basic cluster reset; only a full BDB factory reset (which also
    /// leaves the network) may un-enroll the zone. `ZoneStatus` is a live
    /// alarm-condition reading fed by the driver via `set_zone_status`, and
    /// `ZoneType` is a physical-capability constructor parameter.
    /// `CurrentZoneSensitivityLevel` is the only attribute reset here.
    fn reset_to_factory_defaults(&mut self) {
        let _ = self
            .store
            .set_raw(ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL, ZclValue::U8(0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CIE: u64 = 0x00AA_BBCC_DDEE_FF01;

    fn state(z: &IasZoneCluster) -> (Option<&ZclValue>, Option<&ZclValue>) {
        (
            z.attributes().get(ATTR_ZONE_STATE),
            z.attributes().get(ATTR_ZONE_ID),
        )
    }

    #[test]
    fn enroll_response_is_accepted_only_from_the_cie() {
        let mut z = IasZoneCluster::new(ZONE_TYPE_CONTACT_SWITCH);
        // No CIE address configured yet.
        assert_eq!(
            z.handle_enroll_response_from(CIE, &[0, 7]),
            Err(ZclStatus::Failure)
        );
        z.set_cie_address(CIE);
        assert_eq!(
            z.handle_enroll_response_from(CIE + 1, &[0, 7]),
            Err(ZclStatus::Failure)
        );
        assert!(!z.is_enrolled());
        z.handle_enroll_response_from(CIE, &[0, 7]).unwrap();
        assert!(z.is_enrolled());
        assert_eq!(z.get_zone_id(), 7);
    }

    /// The dispatcher-facing `handle_command_from` gates Zone Enroll
    /// Response on the CIE through `dyn Cluster`, and passes other commands
    /// through unchanged.
    #[test]
    fn dyn_dispatch_enrolls_only_from_the_cie() {
        let mut z = IasZoneCluster::new(ZONE_TYPE_CONTACT_SWITCH);
        z.set_cie_address(CIE);
        let cluster: &mut dyn Cluster = &mut z;
        assert_eq!(
            cluster.handle_command_from(None, CMD_ZONE_ENROLL_RESPONSE, &[0, 7]),
            Err(ZclStatus::Failure)
        );
        assert_eq!(
            cluster.handle_command_from(Some(CIE + 1), CMD_ZONE_ENROLL_RESPONSE, &[0, 7]),
            Err(ZclStatus::Failure)
        );
        cluster
            .handle_command_from(None, CMD_INITIATE_NORMAL_OP_MODE, &[])
            .unwrap();
        assert!(!z.is_enrolled());
        let cluster: &mut dyn Cluster = &mut z;
        cluster
            .handle_command_from(Some(CIE), CMD_ZONE_ENROLL_RESPONSE, &[0, 7])
            .unwrap();
        assert!(z.is_enrolled());
    }

    #[test]
    fn failed_enroll_response_unenrolls() {
        let mut z = IasZoneCluster::new(ZONE_TYPE_CONTACT_SWITCH);
        z.handle_command(CMD_ZONE_ENROLL_RESPONSE, &[0, 7]).unwrap();
        assert!(z.is_enrolled());
        z.handle_command(CMD_ZONE_ENROLL_RESPONSE, &[0x02, 9])
            .unwrap();
        assert_eq!(
            state(&z),
            (
                Some(&ZclValue::Enum8(ZONE_STATE_NOT_ENROLLED)),
                Some(&ZclValue::U8(0xFF))
            )
        );
    }

    fn enrolled(cie: u64, zone_id: u8) -> IasZoneCluster {
        let mut z = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
        z.attributes_mut()
            .set(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(cie))
            .unwrap();
        z.set_cie_endpoint(2);
        z.handle_enroll_response_from(cie, &[0, zone_id]).unwrap();
        z
    }

    /// The enrolment survives a reset through `enrollment` /
    /// `restore_enrollment` (ZCL r8 §8.2.2.2.3): a cold restart needs no new
    /// CIE write or enroll response.
    #[test]
    fn enrollment_round_trips_through_a_restart() {
        let z = enrolled(CIE, 7);
        let saved = z.enrollment();
        assert_eq!(
            saved,
            IasZoneEnrollment {
                cie_address: CIE,
                cie_endpoint: Some(2),
                zone_id: Some(7),
            }
        );
        let mut rebooted = IasZoneCluster::new(ZONE_TYPE_FIRE_SENSOR);
        assert_eq!(rebooted.enrollment(), IasZoneEnrollment::NONE);
        rebooted.restore_enrollment(saved);
        assert!(rebooted.is_enrolled());
        assert_eq!(rebooted.get_zone_id(), 7);
        assert_eq!(rebooted.get_cie_address(), CIE);
        assert_eq!(rebooted.cie_endpoint(), Some(2));
        assert!(rebooted.is_from_cie(CIE));
        assert_eq!(rebooted.enrollment(), saved);
    }

    /// A CIE set but not enrolled yet is kept too; an enrolment without a
    /// valid CIE address is nothing to keep.
    #[test]
    fn enrollment_needs_a_valid_cie() {
        let mut z = IasZoneCluster::new(ZONE_TYPE_CO_SENSOR);
        z.handle_command(CMD_ZONE_ENROLL_RESPONSE, &[0, 3]).unwrap();
        assert!(z.is_enrolled());
        assert_eq!(z.enrollment(), IasZoneEnrollment::NONE);
        z.set_cie_endpoint(1);
        assert_eq!(z.cie_endpoint(), None, "no CIE: no CIE endpoint");

        let mut z = IasZoneCluster::new(ZONE_TYPE_CO_SENSOR);
        z.set_cie_address(CIE);
        z.set_cie_endpoint(0);
        z.set_cie_endpoint(241);
        assert_eq!(
            z.enrollment(),
            IasZoneEnrollment {
                cie_address: CIE,
                cie_endpoint: None,
                zone_id: None,
            }
        );
        let mut restored = enrolled(CIE + 1, 9);
        restored.restore_enrollment(IasZoneEnrollment {
            cie_address: u64::MAX,
            cie_endpoint: Some(1),
            zone_id: Some(4),
        });
        assert_eq!(restored.enrollment(), IasZoneEnrollment::NONE);
        assert!(!restored.is_enrolled());
        assert_eq!(restored.get_zone_id(), 0xFF);
    }

    /// A Write of another `IAS_CIE_Address` (a replaced CIE) un-enrolls the
    /// zone and forgets the old CIE's endpoint; the same address written
    /// again keeps the enrolment.
    #[test]
    fn a_new_cie_address_unenrolls_the_zone() {
        let mut z = enrolled(CIE, 7);
        z.attributes_mut()
            .set(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(CIE))
            .unwrap();
        assert!(z.is_enrolled(), "same CIE written again");
        assert_eq!(z.cie_endpoint(), Some(2));

        z.attributes_mut()
            .set(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(CIE + 1))
            .unwrap();
        assert!(!z.is_enrolled());
        assert_eq!(z.get_zone_id(), 0xFF);
        assert_eq!(z.cie_endpoint(), None);
        // The old CIE can no longer enroll it; the new one can.
        assert_eq!(
            z.handle_enroll_response_from(CIE, &[0, 7]),
            Err(ZclStatus::Failure)
        );
        z.handle_enroll_response_from(CIE + 1, &[0, 8]).unwrap();
        assert_eq!(z.get_zone_id(), 8);

        z.set_cie_address(CIE);
        assert!(!z.is_enrolled(), "set_cie_address follows the write");
    }

    /// Leave: back to factory-new. Basic Reset keeps the enrolment.
    #[test]
    fn forget_and_basic_reset() {
        let mut z = enrolled(CIE, 7);
        z.reset_to_factory_defaults();
        assert!(z.is_enrolled());
        z.forget_enrollment();
        assert_eq!(z.enrollment(), IasZoneEnrollment::NONE);
        assert!(!z.is_enrolled());
        assert_eq!(z.get_cie_address(), 0);
    }

    #[test]
    fn sensitivity_level_is_limited_to_supported_levels() {
        let mut z = IasZoneCluster::new(ZONE_TYPE_MOTION_SENSOR);
        // Default: 2 levels supported (0, 1).
        z.handle_command(CMD_INITIATE_TEST_MODE, &[10, 5]).unwrap();
        assert_eq!(
            z.attributes().get(ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL),
            Some(&ZclValue::U8(0))
        );
        z.handle_command(CMD_INITIATE_TEST_MODE, &[10, 1]).unwrap();
        assert_eq!(
            z.attributes().get(ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL),
            Some(&ZclValue::U8(1))
        );
        assert_eq!(
            z.attributes_mut()
                .set(ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL, ZclValue::U8(2)),
            Err(ZclStatus::InvalidValue)
        );
        z.attributes_mut()
            .set(ATTR_CURRENT_ZONE_SENSITIVITY_LEVEL, ZclValue::U8(0))
            .unwrap();
    }
}

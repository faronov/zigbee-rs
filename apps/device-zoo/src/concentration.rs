//! A concentration measurement cluster (ZCL 4.13: 0x040C–0x042F share
//! one layout): `MeasuredValue`, `Min`/`MaxMeasuredValue` and `Tolerance`
//! as single-precision floats, for the clusters `zigbee-zcl` has no type
//! of its own for (PM10, TVOC, formaldehyde…).
//!
//! Units as ZCL: a fraction of one (ppm × 10⁻⁶) for gases, µg/m³ for
//! particles.

use zigbee_zcl::attribute::{AttributeAccess, AttributeDefinition, AttributeStore};
use zigbee_zcl::clusters::{AttributeStoreAccess, AttributeStoreMutAccess, Cluster};
use zigbee_zcl::data_types::{ZclDataType, ZclValue};
use zigbee_zcl::{AttributeId, ClusterId, CommandId, ZclStatus};

pub const ATTR_MEASURED_VALUE: AttributeId = AttributeId(0x0000);
pub const ATTR_MIN_MEASURED_VALUE: AttributeId = AttributeId(0x0001);
pub const ATTR_MAX_MEASURED_VALUE: AttributeId = AttributeId(0x0002);
pub const ATTR_TOLERANCE: AttributeId = AttributeId(0x0003);

pub const PM10: ClusterId = ClusterId(0x042D);
pub const FORMALDEHYDE: ClusterId = ClusterId(0x042B);
pub const TVOC: ClusterId = ClusterId(0x042E);

pub struct Concentration {
    id: ClusterId,
    store: AttributeStore<4>,
}

impl Concentration {
    /// `max` in the cluster's unit.
    pub fn new(id: ClusterId, max: f32) -> Self {
        let mut store = AttributeStore::new();
        for (attr, access, name, value) in [
            (
                ATTR_MEASURED_VALUE,
                AttributeAccess::Reportable,
                "MeasuredValue",
                0.0,
            ),
            (
                ATTR_MIN_MEASURED_VALUE,
                AttributeAccess::ReadOnly,
                "MinMeasuredValue",
                0.0,
            ),
            (
                ATTR_MAX_MEASURED_VALUE,
                AttributeAccess::ReadOnly,
                "MaxMeasuredValue",
                max,
            ),
            (ATTR_TOLERANCE, AttributeAccess::ReadOnly, "Tolerance", 0.0),
        ] {
            let _ = store.register(
                AttributeDefinition {
                    id: attr,
                    data_type: ZclDataType::Float32,
                    access,
                    name,
                },
                ZclValue::Float32(value),
            );
        }
        Self { id, store }
    }

    /// The reading, held to `MinMeasuredValue..=MaxMeasuredValue` (what
    /// the cluster advertises); not a number is ignored.
    pub fn set(&mut self, value: f32) {
        if value.is_nan() {
            return;
        }
        let v = value.clamp(
            self.float(ATTR_MIN_MEASURED_VALUE),
            self.float(ATTR_MAX_MEASURED_VALUE),
        );
        let _ = self
            .store
            .set_raw(ATTR_MEASURED_VALUE, ZclValue::Float32(v));
    }

    pub fn value(&self) -> f32 {
        self.float(ATTR_MEASURED_VALUE)
    }

    fn float(&self, attr: AttributeId) -> f32 {
        match self.store.get(attr) {
            Some(ZclValue::Float32(v)) => *v,
            _ => 0.0,
        }
    }
}

impl Cluster for Concentration {
    fn cluster_id(&self) -> ClusterId {
        self.id
    }

    fn handle_command(
        &mut self,
        _cmd_id: CommandId,
        _payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        Err(ZclStatus::UnsupClusterCommand)
    }

    fn attributes(&self) -> &dyn AttributeStoreAccess {
        &self.store
    }

    fn attributes_mut(&mut self) -> &mut dyn AttributeStoreMutAccess {
        &mut self.store
    }

    /// No writable attributes: the reading is the sensor's.
    fn reset_to_factory_defaults(&mut self) {}
}

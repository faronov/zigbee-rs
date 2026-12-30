//! Complete Zigbee profile selected by this firmware product.
//!
//! Both chips report the same clusters (Temperature, Humidity, Power
//! Configuration on the Home Automation Temperature Sensor device ID) with
//! the same reporting cadence, so the base profile is shared. Only the
//! selected ESP32 build has an OTA backend. The checked partition table is a
//! startup requirement, so the OTA client descriptor never changes at runtime.

use crate::ENDPOINT;
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_runtime::profile::{
    BatteryDescriptor, DeviceProfile, EnvironmentalReporting, TemperatureHumidityBattery,
    TemperatureRange,
};
use zigbee_zcl::DeviceId;

/// Temperature + Humidity + Power Configuration, no OTA.
pub type BaseSensorProfile = DeviceProfile<TemperatureHumidityBattery>;

fn environment() -> TemperatureHumidityBattery {
    TemperatureHumidityBattery::new(
        TemperatureRange {
            min_centi_celsius: -4_000,
            max_centi_celsius: 12_500,
        },
        BatteryDescriptor {
            size: 4,
            quantity: 2,
            rated_voltage_100mv: 15,
        },
        EnvironmentalReporting::default(),
    )
}

/// Build the shared base profile (no OTA).
pub fn base_profile() -> BaseSensorProfile {
    DeviceProfile::new(
        ENDPOINT,
        PROFILE_HOME_AUTOMATION,
        DeviceId::TEMPERATURE_SENSOR,
        environment(),
    )
}

// `DevkitOtaFlash` wraps the board's ROM SPI flash driver, which only builds
// for the Espressif target (see `esp32-zigbee-devkit::flash`); this module
// is gated the same way. The writer itself is tested on the host in `esp-ota`.
#[cfg(target_os = "none")]
mod with_ota {
    use super::{BaseSensorProfile, base_profile};
    use crate::ota::{DevkitOtaFlash, OtaInitError, ota_flash};
    use crate::{ENDPOINT, OTA_HARDWARE_VERSION, OTA_IMAGE_TYPE, OTA_MANUFACTURER_CODE};
    use esp_ota::EspFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};
    use zigbee_runtime::profile::{ProfileError, WithOta};

    /// The OTA writer: the ESP image writer, behind the signed-envelope
    /// check with feature `signed-ota`.
    #[cfg(not(feature = "signed-ota"))]
    pub type OtaWriter = EspFirmwareWriter<DevkitOtaFlash>;
    #[cfg(feature = "signed-ota")]
    pub type OtaWriter = esp_ota::SignedEspWriter<DevkitOtaFlash>;

    /// The ESP32 profile: the shared base profile plus the mandatory OTA
    /// Upgrade client cluster.
    pub type SensorProfile = WithOta<BaseSensorProfile, OtaWriter>;

    /// The product's OTA writer for a build advertising `firmware_version`
    /// (with `signed-ota`, also the oldest envelope version accepted).
    #[cfg_attr(not(feature = "signed-ota"), allow(unused_variables))]
    pub fn ota_writer(firmware_version: u32, reset: fn() -> !) -> Result<OtaWriter, OtaInitError> {
        #[cfg(not(feature = "signed-ota"))]
        let writer = esp_ota::unsigned_writer(ota_flash(), reset);
        #[cfg(feature = "signed-ota")]
        let writer = esp_ota::signed_writer(
            ota_flash(),
            reset,
            mcuboot_image::KeySet::new(&crate::signed_ota::TRUSTED_KEYS),
            esp_ota::image_version(firmware_version),
        );
        writer
    }

    /// The ESP image writer inside [`OtaWriter`].
    fn esp_writer(writer: &OtaWriter) -> &EspFirmwareWriter<DevkitOtaFlash> {
        #[cfg(feature = "signed-ota")]
        let writer = writer.inner();
        writer
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum SensorProfileError {
        OtaInitialization(OtaInitError),
        Profile(ProfileError),
    }

    impl From<OtaInitError> for SensorProfileError {
        fn from(error: OtaInitError) -> Self {
            Self::OtaInitialization(error)
        }
    }

    impl From<ProfileError> for SensorProfileError {
        fn from(error: ProfileError) -> Self {
            Self::Profile(error)
        }
    }

    /// The OTA client of an image of `image_type`.
    fn ota_manager(
        firmware_version: u32,
        image_type: u16,
        reset: fn() -> !,
    ) -> Result<OtaManager<OtaWriter>, OtaInitError> {
        let config = OtaConfig {
            manufacturer_code: OTA_MANUFACTURER_CODE,
            image_type,
            current_version: firmware_version,
            endpoint: ENDPOINT,
            block_size: 48,
            auto_accept: true,
            hardware_version: Some(OTA_HARDWARE_VERSION),
        };
        let writer = ota_writer(firmware_version, reset)?;
        log::info!(
            "[ESP32] OTA ready: running slot {}, staging slot {}, version {}",
            esp_writer(&writer).running_slot(),
            esp_writer(&writer).target_slot(),
            firmware_version
        );
        Ok(OtaManager::new(writer, config))
    }

    /// The always-on End Device's endpoint plus the OTA Upgrade client.
    #[cfg(feature = "roles")]
    pub type EndDeviceOtaProfile = WithOta<crate::end_device::EndDeviceProfile, OtaWriter>;

    /// [`sensor_profile`] for the always-on End Device: the same writer and
    /// keys, its own image type.
    #[cfg(feature = "roles")]
    pub fn end_device_ota_profile(
        firmware_version: u32,
        reset: fn() -> !,
    ) -> Result<EndDeviceOtaProfile, SensorProfileError> {
        let manager = ota_manager(firmware_version, crate::END_DEVICE_OTA_IMAGE_TYPE, reset)?;
        Ok(WithOta::new(
            crate::end_device::end_device_profile(),
            manager,
        )?)
    }

    /// Build the selected ESP32 profile.
    ///
    /// `reset` performs the software reset that hands control to the
    /// bootloader after an upgrade is staged and verified; it is provided by
    /// the composition root (`main.rs`) rather than depended on directly here,
    /// keeping reset policy in the composition root.
    ///
    /// A missing/incompatible partition table or unavailable live MMU
    /// running-image evidence is an explicit typed startup failure.
    /// This OTA-capable image always advertises the OTA Upgrade
    /// client cluster, so it cannot safely continue with a different endpoint
    /// descriptor after partition discovery.
    pub fn sensor_profile(
        firmware_version: u32,
        reset: fn() -> !,
    ) -> Result<SensorProfile, SensorProfileError> {
        let manager = ota_manager(firmware_version, OTA_IMAGE_TYPE, reset)?;
        Ok(WithOta::new(base_profile(), manager)?)
    }
}

#[cfg(all(target_os = "none", feature = "roles"))]
pub use with_ota::{EndDeviceOtaProfile, end_device_ota_profile};
#[cfg(target_os = "none")]
pub use with_ota::{OtaWriter, SensorProfile, SensorProfileError, ota_writer, sensor_profile};

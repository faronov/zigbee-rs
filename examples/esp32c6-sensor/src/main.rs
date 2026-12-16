//! # ESP32-C6 Zigbee Sensor (SED)
//!
//! Full-featured Zigbee 3.0 sleepy end device for ESP32-C6.
//! Uses the built-in IEEE 802.15.4 radio via `esp-radio`.
//!
//! # Features
//! - Auto-join on boot, secure rejoin on restart with saved state
//! - Sleepy End Device: poll parent for indirect frames
//! - Fast poll (250ms) during ZHA interview/OTA, slow poll (30s) normal
//! - Device_annce retries for reliable coordinator discovery
//! - OTA Upgrade client, requiring the product OTA partition table
//! - Button: BOOT (GPIO9) — short=toggle, long=factory reset
//!
//! # Architecture
//! `esp32-zigbee-devkit-product` (see `products/esp32-zigbee-devkit`) owns
//! the typed [`SensorProfile`](esp32_zigbee_devkit_product::profile::SensorProfile)
//! (endpoint/cluster declaration + OTA composition) and the durable
//! [`SecurityStore`](esp32_zigbee_devkit_product::storage::SecurityStore).
//! This file is only the composition root: platform startup, resource
//! construction, and handing both to [`zigbee_runtime::node::ZigbeeNode`]
//! before running the shared [`sensor_sed_app::SensorApp`] lifecycle.
//!
//! # Build & flash
//! ```bash
//! cargo build --release
//! espflash flash \
//!   --partition-table ../../products/esp32-zigbee-devkit/partitions/esp32-4mb-ota.csv \
//!   --target-app-partition ota_0 \
//!   --erase-parts otadata \
//!   --monitor target/riscv32imac-unknown-none-elf/release/esp32c6-sensor
//! ```

#![no_std]
#![no_main]

extern crate alloc;

esp_bootloader_esp_idf::esp_app_desc!();

mod platform;

include!(concat!(env!("OUT_DIR"), "/firmware_version.rs"));

use esp32_zigbee_devkit_product::wake::SensorWake;
use esp_backtrace as _;
use esp_hal::gpio::{Input, InputConfig, Pull};
use esp_hal::tsens::{Config as TsensConfig, TemperatureSensor};
use platform::{C6Environment, EspDiagnostics, EspSupervisor};

use esp32_zigbee_devkit_product::executor::block_on;
use sensor_sed_app::{FixedBattery, SensorApp, SensorSedParts, ToggleJoinAction};
use static_cell::StaticCell;

use esp32_zigbee_devkit_product as product;
use zigbee_mac::esp::{EspRadioPhy, EspSoftMac};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::profile::{ApplicationProfile, BatteryMeasurement};
use zigbee_runtime::ZigbeeDevice;
use zigbee_zcl::clusters::basic::PowerSource;

/// The status sink: none, or the WS2812 for Identify (`identify-led`).
#[cfg(feature = "identify-led")]
type C6Status = product::identify_led::IdentifyLed;
#[cfg(not(feature = "identify-led"))]
type C6Status = sensor_sed_app::NoStatus;

type C6Parts = SensorSedParts<
    SensorWake<'static>,
    C6Status,
    C6Environment<'static>,
    FixedBattery,
    product::ota_transport::OtaTransport,
    ToggleJoinAction,
    EspSupervisor,
    EspDiagnostics,
>;
type C6App = SensorApp<
    'static,
    EspSoftMac<'static>,
    product::storage::SecurityStore,
    product::profile::SensorProfile,
    C6Parts,
>;

// Bridge `log` crate → esp_println so stack-internal log::info! appears on serial
struct EspLogger;
impl log::Log for EspLogger {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }
    fn log(&self, record: &log::Record) {
        esp_println::println!("[{}] {}", record.level(), record.args());
    }
    fn flush(&self) {}
}
static LOGGER: EspLogger = EspLogger;

/// Builds the radio, the MAC and the device outside `main`.
///
/// The PHY, the `SoftMacCore` value, its `Result` and the device builder are
/// temporaries; in the never-returning `main` they would occupy its frame for
/// the whole run. Here they live in a frame that is popped before
/// `block_on(app.run())`, and the device goes straight into its `'static`
/// cell.
#[inline(never)]
fn build_device(
    radio: esp_hal::peripherals::IEEE802154<'static>,
    aes: esp_hal::peripherals::AES<'static>,
    profile: &product::profile::SensorProfile,
) -> &'static mut ZigbeeDevice<EspSoftMac<'static>> {
    static DEVICE: StaticCell<ZigbeeDevice<EspSoftMac<'static>>> = StaticCell::new();

    let mac = build_mac(radio, aes);
    // `build_into` assembles the device directly in its static cell instead
    // of returning a device-sized temporary.
    ZigbeeDevice::builder(mac)
        .power_mode(product::policy::SENSOR_POLICY.power_mode())
        .automatic_polling(false)
        .manufacturer(product::MANUFACTURER)
        .model(product::MODEL)
        .application_version(product::firmware::application_version(FIRMWARE_VERSION))
        .date_code(product::DATE_CODE)
        .sw_build(FIRMWARE_VERSION_STR)
        // A battery sensor design (Power Configuration reports the battery),
        // also while a devkit runs it from USB.
        .power_source(PowerSource::Battery)
        .channels(STEERING_CHANNELS)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |ep| profile.configure_endpoint(ep),
        )
        .build_into(DEVICE.uninit())
}

/// Steering channels: all of 2.4 GHz, or only `ZIGBEE_LAB_CHANNEL` (11–26)
/// when a lab build sets it, so a factory-new lab sensor cannot join another
/// network that happens to permit joining on an earlier channel. A bad value
/// fails the build.
const STEERING_CHANNELS: zigbee_types::ChannelMask = match option_env!("ZIGBEE_LAB_CHANNEL") {
    None => zigbee_types::ChannelMask::ALL_2_4GHZ,
    Some(value) => {
        let digits = value.as_bytes();
        assert!(
            digits.len() == 2 && digits[0].is_ascii_digit() && digits[1].is_ascii_digit(),
            "ZIGBEE_LAB_CHANNEL: a channel number 11..=26"
        );
        let channel = (digits[0] - b'0') * 10 + (digits[1] - b'0');
        assert!(
            matches!(channel, 11..=26),
            "ZIGBEE_LAB_CHANNEL: a channel number 11..=26"
        );
        zigbee_types::ChannelMask(1 << channel)
    }
};

/// Bring up the radio and the shared software MAC.
///
/// Separate from [`build_device`] so the PHY (and its parked-RX ring) is not
/// a live temporary while the device is assembled.
#[inline(never)]
fn build_mac(
    radio: esp_hal::peripherals::IEEE802154<'static>,
    aes: esp_hal::peripherals::AES<'static>,
) -> EspSoftMac<'static> {
    let ieee802154 = esp_radio::ieee802154::Ieee802154::new(radio);
    let mut phy = EspRadioPhy::new(ieee802154, esp_radio::ieee802154::Config::default());
    phy.install_aes_engine(aes)
        .expect("ESP32-C6 hardware AES KAT");
    esp_println::println!("[ESP32-C6] Hardware AES KAT passed");
    // Panic without formatting the MacError so no extra Debug impl is linked.
    let Ok(mac) = phy.into_soft_mac() else {
        panic!("ESP32-C6 radio configuration failed");
    };
    esp_println::println!("[ESP32-C6] Radio ready");
    mac
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    // Initialize heap — required by zigbee-mac's alloc feature
    esp_alloc::heap_allocator!(size: 32768);

    // Initialize log → esp_println bridge
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(log::LevelFilter::Info);

    esp_println::println!("[ESP32-C6] Booting...");

    // Start embassy time driver
    product::time_driver::init(peripherals.SYSTIMER);

    #[cfg(feature = "light-sleep")]
    let sleep = Some(product::sleep::LightSleep::new(
        esp_hal::rtc_cntl::Rtc::new(peripherals.LPWR),
        peripherals.LP_TIMER,
        peripherals.PMU,
        peripherals.LP_AON,
    ));
    #[cfg(not(feature = "light-sleep"))]
    let sleep = None;
    esp_println::println!(
        "[ESP32-C6] retained light sleep: {}",
        cfg!(feature = "light-sleep")
    );

    esp_println::println!("[ESP32-C6] Zigbee Sensor starting");

    // BOOT button (GPIO9, active low)
    let button = Input::new(
        peripherals.GPIO9,
        InputConfig::default().with_pull(Pull::Up),
    );

    // ESP32-C6-DevKitC-1 has a WS2812 addressable RGB LED on GPIO8, not a
    // simple GPIO LED. For now we just log status instead of blinking.
    esp_println::println!("[ESP32-C6] Boot signal (no simple LED on devkit)");

    // On-chip temperature sensor
    let temp_sensor = TemperatureSensor::new(peripherals.TSENS, TsensConfig::default())
        .expect("temp sensor init failed");

    // OTA pending verification runs before persistence is opened, so an
    // image that never confirmed resets into the previous slot before it
    // touches the network state again.
    // A freshly installed image is confirmed once it proves network
    // operation; see `esp32_zigbee_devkit_product::ota_boot`.
    match product::ota_boot::begin() {
        Ok(product::ota::BootCheck::RolledBack { slot }) => {
            esp_println::println!(
                "[ESP32-C6] OTA image unconfirmed; rolling back to slot {}",
                slot
            );
            esp_hal::system::software_reset();
        }
        check => esp_println::println!("[ESP32-C6] OTA boot check: {:?}", check),
    }

    // Product-owned durable security store and endpoint/OTA profile.
    //
    // `open_security_store` also runs the one-time legacy persistence
    // migration (see `esp32_zigbee_devkit_product::migration`): a device
    // already joined under the old `LogStructuredNv` format keeps its network
    // and is upgraded to the crash-safe journal without reusing a frame
    // counter. A migration error means the reserved NV region may still be
    // intact, so halt rather than silently commissioning as factory-new.
    let (security, migration) = product::storage::open_security_store().unwrap_or_else(|error| {
        esp_println::println!(
            "[ESP32-C6] FATAL: persistence migration failed: {:?}",
            error
        );
        loop {
            core::hint::spin_loop();
        }
    });
    esp_println::println!("[ESP32-C6] Persistence migration: {:?}", migration);
    let profile =
        product::profile::sensor_profile(FIRMWARE_VERSION, esp_hal::system::software_reset)
            .unwrap_or_else(|error| {
                esp_println::println!(
                    "[ESP32-C6] FATAL: required OTA partition layout is invalid: {:?}",
                    error
                );
                loop {
                    core::hint::spin_loop();
                }
            });
    esp_println::println!("[ESP32-C6] OTA enabled");

    // `ZigbeeNode` borrows the device, security store and profile for its
    // whole lifetime; giving them `'static` storage (like the EFR32MG1
    // product) keeps that borrow trivially valid across the diverging
    // `block_on` call below, regardless of how the `#[esp_hal::main]` macro
    // structures the generated entry point.
    static SECURITY: StaticCell<product::storage::SecurityStore> = StaticCell::new();
    static PROFILE: StaticCell<product::profile::SensorProfile> = StaticCell::new();
    static APP: StaticCell<C6App> = StaticCell::new();

    let security = SECURITY.init(security);
    let profile = PROFILE.init(profile);
    let device = build_device(peripherals.IEEE802154, peripherals.AES, profile);

    // Persisted keys and counters belong to the EUI-64 they were joined
    // under. If it changed (the pre-fix ESP derivation was byte-reversed),
    // start factory-new instead of failing the restore; the outgoing counter
    // reservations are kept.
    let ieee = device.mac().pib().extended_address();
    match device.reset_security_state_if_identity_changed(security, ieee) {
        Ok(false) => {}
        Ok(true) => esp_println::println!(
            "[ESP32-C6] EUI-64 changed; cleared network state for a fresh join"
        ),
        // Not formatting the error keeps its Debug impl out of the image.
        Err(_) => {
            esp_println::println!("[ESP32-C6] FATAL: identity guard failed");
            loop {
                core::hint::spin_loop();
            }
        }
    }

    let node = ZigbeeNode::new(device, security, profile);
    let parts = SensorSedParts {
        wake: SensorWake::new(button, sleep),
        #[cfg(feature = "identify-led")]
        status: product::identify_led::IdentifyLed::new(peripherals.RMT, peripherals.GPIO8),
        #[cfg(not(feature = "identify-led"))]
        status: sensor_sed_app::NoStatus,
        environment: C6Environment::new(temp_sensor),
        battery: FixedBattery::new(
            3_300,
            BatteryMeasurement {
                voltage_100mv: 33,
                percentage_remaining: 200,
            },
        ),
        ota: product::ota_transport::OtaTransport::new(),
        actions: ToggleJoinAction,
        supervisor: EspSupervisor,
        diagnostics: EspDiagnostics,
    };
    let app = APP.init(
        SensorApp::new(node, &product::policy::SENSOR_POLICY, parts)
            .expect("valid ESP32-C6 sensor application composition"),
    );

    esp_println::println!("[ESP32-C6] Flash NV storage ready (security-state journal)");

    block_on(app.run())
}

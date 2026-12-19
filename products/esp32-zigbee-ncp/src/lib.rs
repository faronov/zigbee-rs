//! ESP32-H2 ZRHP network co-processor product, with ESP32-C6 and ESP32-S31
//! variants.
//!
//! The NCP runs a zigbee-rs coordinator, Trust Center and Green Power combo
//! and speaks ZRHP v1 to a host
//! (`docs/book/src/advanced/host-protocol.md`). This crate owns what is
//! product-specific:
//!
//! * identity ([`MANUFACTURER`], [`MODEL`], [`CHIP`], the security-journal
//!   [`ROLE_TAG`]);
//! * both partition tables and the `zbnv` journal placement ([`layout`]);
//! * the fitted-flash check ([`flash_size`]) and the flash windows
//!   (`flash`, target only);
//! * the host transport and its UART policy ([`transport`]);
//! * the NV journals bound to their windows (`stores`, target only);
//! * the product platform services behind ZRHP ([`platform`]): firmware
//!   update into the inactive OTA slot ([`fw`], spec 7.9), the trial boot
//!   window, and the persisted IEEE override ([`identity`], spec 9.4).
//! * PTA coexistence on the Thread BR board (`pta`, feature `pta`).
//!
//! The coordinator stack, the ZRHP protocol and the NCP command dispatch
//! live in the shared crates; the composition root is `examples/esp32-ncp`
//! (H2/C6; the ESP32-S31 image `examples/esp32s31-ncp` builds the same
//! source on the esp-hal 1.2 train).
//!
//! ESP32-S31 (`esp32s31`, ESP32-S31-Function-CoreBoard-1): USB-Serial-JTAG
//! only, the 4 MB table on the 16 MiB flash, every flash access through the
//! board's shared `RawFlash` (NOR semantics; esp-storage 0.10's sector
//! rewriting `write` is unreachable), the fitted size from the board's
//! start-up check. No PTA, no Thread BR board, core 1 never started.
//! Build- and host-tested only.

#![cfg_attr(not(test), no_std)]

#[cfg(all(
    target_os = "none",
    not(any(feature = "esp32h2", feature = "esp32c6", feature = "esp32s31"))
))]
compile_error!("select the chip: esp32h2, esp32c6 or esp32s31");
#[cfg(any(
    all(feature = "esp32h2", feature = "esp32c6"),
    all(feature = "esp32h2", feature = "esp32s31"),
    all(feature = "esp32c6", feature = "esp32s31"),
))]
compile_error!("select exactly one chip: esp32h2, esp32c6 or esp32s31");
#[cfg(all(
    any(feature = "esp32c6", feature = "esp32s31"),
    any(feature = "thread-br-h2", feature = "waveshare-h2-zero")
))]
compile_error!("the selected board carries an ESP32-H2");
// The S31 board has only the USB-Serial-JTAG link here (no UART stream),
// no PTA wiring, and its 16 MiB flash takes the 4 MB table.
#[cfg(all(feature = "esp32s31", feature = "transport-uart"))]
compile_error!("the ESP32-S31 NCP speaks ZRHP over USB-Serial-JTAG only (transport-usj)");
#[cfg(all(feature = "esp32s31", feature = "flash-2mb"))]
compile_error!("the ESP32-S31-WROOM-3 fits 16 MiB flash: use the 4 MB table");
#[cfg(all(feature = "thread-br-h2", feature = "waveshare-h2-zero"))]
compile_error!("select one board");
#[cfg(all(feature = "zbbridge-pr2", feature = "rtscts-reserved-lines"))]
compile_error!(
    "rtscts-reserved-lines are the Thread BR board's links: the ZBBridge-PR2 has its own (zbbridge-pr2)"
);

#[cfg(target_os = "none")]
pub mod flash;
pub mod flash_size;
pub mod fw;
#[cfg(target_os = "none")]
pub mod fw_flash;
#[cfg(target_os = "none")]
pub mod host;
pub mod identity;
pub mod layout;
pub mod platform;
pub mod radio;
// The devkit product's MMU running-slot evidence, compiled against this
// product's `crate::layout` (the NCP slot addresses). The file also carries
// ESP32-C5 paths behind a feature this product does not have.
#[cfg(test)]
mod gp_journal_tests;
#[cfg(feature = "pta")]
pub mod pta;
#[cfg(any(target_os = "none", test))]
#[allow(dead_code, unexpected_cfgs)]
#[path = "../../esp32-zigbee-devkit/src/running_image.rs"]
mod running_image;
#[cfg(target_os = "none")]
pub mod stores;
#[cfg(test)]
mod test_support;
pub mod transport;

pub const MANUFACTURER: &str = "Zigbee-RS";
#[cfg(not(any(feature = "esp32c6", feature = "esp32s31")))]
pub const MODEL: &str = "ESP32-H2-NCP";
#[cfg(feature = "esp32c6")]
pub const MODEL: &str = "ESP32-C6-NCP";
#[cfg(feature = "esp32s31")]
pub const MODEL: &str = "ESP32-S31-NCP";
/// `SYS_NEGOTIATE.chip`: 1 = ESP32-H2, 2 = ESP32-C6, 13 = ESP32-S31
/// (host-protocol.md 7.1).
pub const CHIP: u8 = if cfg!(feature = "esp32c6") {
    2
} else if cfg!(feature = "esp32s31") {
    13
} else {
    1
};
/// `SYS_GET_INFO.board`: the ZBBridge-PR2's own name, so its hub tells this
/// image (RTS/CTS on GPIO11/12, 2 MB) from the Thread BR board's.
pub const BOARD_NAME: &str = if cfg!(feature = "zbbridge-pr2") {
    "sonoff-zbbridge-pr2"
} else if cfg!(feature = "thread-br-h2") {
    "esp-thread-br-zigbee-gw"
} else if cfg!(feature = "waveshare-h2-zero") {
    "waveshare-esp32-h2-zero"
} else if cfg!(feature = "esp32c6") {
    "esp32-c6-devkit"
} else if cfg!(feature = "esp32s31") {
    "esp32-s31-function-coreboard-1"
} else {
    "esp32-h2-devkitm-1"
};
/// `SYS_GET_INFO.product`.
pub const PRODUCT_NAME: &str = "zigbee-rs-ncp";

/// Coordinator lifecycle policy: 2 ms receive slices while the stack has
/// work (ZRHP `ack_delay` 1 ms, spec 5.8); while the network is idle the
/// stack's time-driven maintenance runs every 250 ms (`router_app`
/// `idle-maintenance`) and an idle receive window lasts until then: host
/// bytes end it at once (the transport's receive interrupt signals
/// `ncp_coordinator_app::host_wake`, see `host`; `NcpHooks::HOST_WAKE`) and
/// the host link's own deadlines bound it.
#[cfg(target_os = "none")]
pub static POLICY: router_app::RouterPolicy = router_app::RouterPolicy {
    max_receive_slice_us: 2_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 250,
};

/// Security-journal role tag of the coordinator NCP. The devkit images use
/// 0x5201 (router) and 0x5202 (end device); the NCP journal lives in its own
/// `zbnv`, and the tag additionally stops any other role from resuming it.
pub const ROLE_TAG: u16 = 0x5203;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_strings_fit_zrhp_fields() {
        // ZRHP strings are bounded to 32 bytes (spec 3.3).
        assert!(MODEL.len() <= 32 && BOARD_NAME.len() <= 32 && PRODUCT_NAME.len() <= 32);
        assert_ne!(ROLE_TAG, 0x5201);
        assert_ne!(ROLE_TAG, 0x5202);
    }

    #[cfg(feature = "esp32s31")]
    #[test]
    fn s31_identity() {
        assert_eq!(MODEL, "ESP32-S31-NCP");
        assert_eq!(CHIP, 13);
        assert_eq!(BOARD_NAME, "esp32-s31-function-coreboard-1");
    }
}

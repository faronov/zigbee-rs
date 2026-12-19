//! ZRHP network co-processor product for CC2652P7 radios behind a UART
//! bridge: USB dongles (`cc2652p7-dongle`) and the RF-BM-2652P4I radio of
//! HMG-01 Plus / UZG-01 class ESP32 gateways (`rf-bm-2652p4i`).
//!
//! The NCP runs a zigbee-rs coordinator, Trust Center and Green Power
//! combo and speaks ZRHP v1 to a host
//! (`docs/book/src/advanced/host-protocol.md`) over the board's UART.
//! This crate owns what is product-specific:
//!
//! * identity ([`MANUFACTURER`], [`MODEL`], [`CHIP`], [`ROLE_TAG`]);
//! * the NV journal placement ([`layout`], `link/memory-<chip>.x`);
//! * the journals and their opening policy ([`stores`]);
//! * the host transport and its UART policy ([`transport`]);
//! * the NCP platform services ([`platform`]): transmit power steps and the
//!   painted-stack high-water mark;
//! * the CCFG ([`ccfg`]): the serial ROM bootloader stays enabled — it is
//!   the NCP's firmware-update path (no A/B slots, see the platform guide).
//!
//! The coordinator stack, the ZRHP protocol and the NCP dispatch live in
//! the shared crates; the composition root is `examples/cc26x2-ncp`.

#![cfg_attr(not(test), no_std)]

#[cfg(any(
    all(feature = "zbdongle-p", feature = "cc2652p7-dongle"),
    all(feature = "zbdongle-p", feature = "rf-bm-2652p4i"),
    all(feature = "cc2652p7-dongle", feature = "rf-bm-2652p4i"),
))]
compile_error!("cc26x2-ncp-product: enable exactly one board variant");
#[cfg(feature = "zbdongle-p")]
compile_error!(
    "the full-capacity NCP (160 KiB of NV journals) does not fit the CC2652P's \
     352 KiB flash; see docs/book/src/platform-guides/cc26x2.md (ZRHP network co-processor)"
);

pub mod ccfg;
pub mod layout;
pub mod platform;
pub mod stores;
pub mod transport;

pub const MANUFACTURER: &str = "Zigbee-RS";
#[cfg(any(feature = "cc2652p7-dongle", feature = "rf-bm-2652p4i"))]
pub const MODEL: &str = "CC2652P7-NCP";
#[cfg(feature = "zbdongle-p")]
pub const MODEL: &str = "CC2652P-NCP";
/// `SYS_NEGOTIATE.chip` (spec 7.1): 10 = CC2652P, 11 = CC2652P7.
pub const CHIP: u8 = if cfg!(feature = "zbdongle-p") { 10 } else { 11 };
/// `SYS_GET_INFO.board`.
pub const BOARD_NAME: &str = cc26x2_dongle::BOARD_NAME;
/// `SYS_GET_INFO.product`.
pub const PRODUCT_NAME: &str = "zigbee-rs-ncp";
/// Default `phyTransmitPower`, until the host sets another with
/// `NWK_SET_TX_POWER` (volatile: the host replays it after a reset).
///
/// - USB dongles: +5 dBm, the standard PA (see the router product for the
///   ETSI rationale).
/// - RF-BM-2652P4I gateways: +8 dBm, the 10 dBm setting of the +20 dBm PA
///   (an exact table step), as the SONOFF Dongle-M NCP. In the EU the
///   binding limit for 802.15.4 is EN 300 328's 10 dBm/MHz EIRP power
///   spectral density, about 11.5 dBm EIRP for the 2 Mchip/s O-QPSK
///   spectrum: +8 dBm conducted leaves about 3.5 dB for antenna gain (the
///   gateways ship with an external dipole, typically 2..5 dBi). Koenkk's
///   Z-Stack for this module defaults to +9..+10 dBm. The NCP applies no
///   regulatory limit; the host can set −20..+20 dBm and the regional limit
///   is the user's responsibility.
#[cfg(not(feature = "rf-bm-2652p4i"))]
pub const TX_POWER_DBM: i8 = 5;
#[cfg(feature = "rf-bm-2652p4i")]
pub const TX_POWER_DBM: i8 = 8;
/// Security-journal role tag of the coordinator NCP (same as the ESP NCP;
/// the router image uses 0x5201).
pub const ROLE_TAG: u16 = 0x5203;

/// Coordinator lifecycle policy: 2 ms receive slices so the host link is
/// serviced at least every ~2 ms (ZRHP `ack_delay` 1 ms, spec 5.8); while
/// the network is idle the stack's time-driven maintenance runs every
/// 250 ms instead of after every slice (`router_app` `idle-maintenance`).
pub static POLICY: router_app::RouterPolicy = router_app::RouterPolicy {
    max_receive_slice_us: 2_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 250,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_strings_fit_zrhp_fields() {
        assert!(MODEL.len() <= 32 && BOARD_NAME.len() <= 32 && PRODUCT_NAME.len() <= 32);
        assert_ne!(ROLE_TAG, 0x5201);
    }

    /// The default is a PA table step of the board, so a host that reads it
    /// back and sets it again changes nothing.
    #[test]
    fn default_tx_power_is_a_step_of_the_board() {
        use cc26x2_hal::rf::settings::{Pa, range, select};
        let tables = cc26x2_dongle::HIGH_PA_TABLES;
        let (min, max) = range(tables);
        assert!((min..=max).contains(&TX_POWER_DBM));
        assert_eq!(select(TX_POWER_DBM, tables).dbm, TX_POWER_DBM);
        #[cfg(feature = "rf-bm-2652p4i")]
        assert_eq!(
            (TX_POWER_DBM, select(TX_POWER_DBM, tables).pa),
            (8, Pa::High10)
        );
        #[cfg(not(feature = "rf-bm-2652p4i"))]
        assert_eq!(select(TX_POWER_DBM, tables).pa, Pa::Standard);
    }
}

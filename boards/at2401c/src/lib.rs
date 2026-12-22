//! AT2401C 2.4 GHz RF front end (PA + LNA, two control pins,
//! SKY66112-11/RFX2401C-compatible): the part as every board that fits it
//! describes it.
//!
//! The values are those devbis/nrf-ncp runs the part with
//! (`nrf52840dk_nrf52840.overlay`):
//!
//! ```text
//! compatible = "skyworks,sky66112-11", "generic-fem-two-ctrl-pins";
//! rx-gain-db = <5>;
//! ```
//!
//! What the overlay does not set is the `skyworks,sky66112-11` binding's
//! default (`tx-gain-db` 22, `ctx-settle-time-us` 23, `crx-settle-time-us`
//! 5). They are nominal figures, not a calibration.
//!
//! Control lines: CTX (TXEN) high = PA, CRX (RXEN) high = LNA, both low =
//! shutdown, where neither path conducts. Pins belong to the board crates,
//! the output cap to the products.

#![no_std]

/// CTX (PA enable) is active high.
pub const CTX_ACTIVE_HIGH: bool = true;
/// CRX (LNA enable) is active high.
pub const CRX_ACTIVE_HIGH: bool = true;
/// PA gain (dB).
pub const TX_GAIN_DB: u8 = 22;
/// LNA gain (dB).
pub const RX_GAIN_DB: u8 = 5;
/// CTX assertion to first transmitted symbol (µs).
pub const CTX_SETTLE_US: u8 = 23;
/// CRX assertion to start of reception (µs).
pub const CRX_SETTLE_US: u8 = 5;

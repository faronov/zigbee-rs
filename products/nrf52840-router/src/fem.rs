//! Transmit-power policy of the AT2401C front-end variant
//! (`fem-at2401c`). The board crate describes the fitted part (pins, gains,
//! settle times); the product owns what may be radiated.
//!
//! **Hardware-unverified:** no FEM board has run this configuration.
//! Re-derive both values for the actual antenna gain and target market
//! before shipping.

/// Limit of every build that may be connected to an antenna, at the antenna
/// port (dBm). It may not radiate more than 10 dBm in any 1 MHz
/// (ETSI EN 300 328 V2.2.2, 4.3.2.3.3), about 11.5 dBm in all for this
/// modulation, long before the 20 dBm total of 4.3.2.2.3. Neither the front
/// end's real gain nor the antenna's has been measured, so +6 dBm it is, one
/// step below +10; raise it after a measurement of the radiated spectrum.
pub const RADIATED_MAX_OUTPUT_DBM: i8 = 6;

/// Limit of `fem-bench-power`, for a cable or a dummy load only: above the
/// spectral density limit, so not to be radiated.
pub const BENCH_MAX_OUTPUT_DBM: i8 = 18;

/// Cap on the output at the antenna port (dBm). The radio is never programmed
/// so that `radio + PA gain` exceeds this value.
pub const MAX_OUTPUT_DBM: i8 = if cfg!(feature = "fem-bench-power") {
    BENCH_MAX_OUTPUT_DBM
} else {
    RADIATED_MAX_OUTPUT_DBM
};

/// `phyTransmitPower` installed at start and restored by MLME-RESET
/// (antenna-referred). With the add-on's 22 dB PA, +6 dBm programs the radio
/// at -16 dBm.
pub const DEFAULT_OUTPUT_DBM: i8 = MAX_OUTPUT_DBM;

const _: () = assert!(DEFAULT_OUTPUT_DBM <= MAX_OUTPUT_DBM && MAX_OUTPUT_DBM <= 20);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn more_than_6_dbm_needs_the_bench_feature() {
        let expected = if cfg!(feature = "fem-bench-power") {
            18
        } else {
            6
        };
        assert_eq!((DEFAULT_OUTPUT_DBM, MAX_OUTPUT_DBM), (expected, expected));
    }
}

//! Product services of the EFR32MG24 ZRHP NCP behind
//! `ncp_coordinator_app::platform::NcpPlatform`: transmit power
//! (`NWK_SET_TX_POWER`, capability `TX_POWER`, range capacities 20/21) and
//! what the receiver was brought back from (`DIAG_GET_COUNTERS`).
//! Everything else keeps the trait's "unsupported" default.

use ncp_coordinator_app::platform::NcpPlatform;

use efr32s2_hal::radio::{RxRecoveries, TX_POWER_RANGE_DBM, rx_recoveries, tx_power_step_dbm};

/// Highest transmit power the NCP accepts: the fitted PA's
/// ([`crate::board::PA_MAX_DBM`]). No regulatory limit is applied here: the
/// user (or the host for them) is responsible for the regional limit. The
/// platform guide estimates the EU one (EN 300 328's power spectral
/// density limit, which scales with the antenna gain).
pub const TX_POWER_MAX_DBM: i8 = crate::board::PA_MAX_DBM;

/// The MG24 NCP's [`NcpPlatform`].
#[derive(Debug, Default, Clone, Copy)]
pub struct Mg24Platform {
    /// The driver's counters at the last `DIAG_RESET_COUNTERS`.
    base: RxRecoveries,
}

impl NcpPlatform for Mg24Platform {
    /// The PA table entry a request selects ([`tx_power_step_dbm`]),
    /// capped at [`TX_POWER_MAX_DBM`]. `None` in a build without a
    /// validated PA table.
    fn tx_power_step(&self, dbm: i8) -> Option<i8> {
        let (min, max) = TX_POWER_RANGE_DBM;
        if min >= max {
            return None;
        }
        Some(tx_power_step_dbm(dbm.min(TX_POWER_MAX_DBM)))
    }

    /// `0x0208` `mac_ack_stall_recoveries` and `0x0209` `mac_rx_dropped`
    /// (spec 7.8).
    fn visit_counters(&self, group_mask: u8, sink: &mut dyn FnMut(u16, u32)) {
        if group_mask & 0x02 != 0 {
            let now = rx_recoveries();
            sink(0x0208, now.restarts.wrapping_sub(self.base.restarts));
            sink(0x0209, now.overflows.wrapping_sub(self.base.overflows));
        }
    }

    fn reset_counters(&mut self, group_mask: u8) {
        if group_mask & 0x02 != 0 {
            self.base = rx_recoveries();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_power_range_is_the_pa_table_up_to_the_fitted_pa() {
        let platform = Mg24Platform::default();
        let (min, max) = TX_POWER_RANGE_DBM;
        assert_eq!(platform.tx_power_step(i8::MIN), Some(min));
        assert_eq!(
            platform.tx_power_step(i8::MAX),
            Some(max.min(TX_POWER_MAX_DBM))
        );
        // The product default is a step, so a host that reads it back and
        // sets it again changes nothing.
        assert_eq!(
            platform.tx_power_step(crate::TX_POWER_DBM),
            Some(crate::TX_POWER_DBM)
        );
        for dbm in i8::MIN..=i8::MAX {
            let step = platform.tx_power_step(dbm).unwrap();
            assert!(step <= dbm.max(min), "{dbm} -> {step}");
            assert_eq!(platform.tx_power_step(step), Some(step));
        }
    }

    #[test]
    #[cfg(any(feature = "sonoff-dongle-m", feature = "wstk-brd4187"))]
    fn hp_pa_boards_reach_20_dbm() {
        assert_eq!(Mg24Platform::default().tx_power_step(20), Some(20));
        assert_eq!(Mg24Platform::default().tx_power_step(-128), Some(-24));
    }

    #[test]
    #[cfg(any(feature = "ek2703a", feature = "rf-bm-mg24b1"))]
    fn mp_pa_boards_reach_10_dbm() {
        assert_eq!(Mg24Platform::default().tx_power_step(20), Some(10));
        assert_eq!(Mg24Platform::default().tx_power_step(-128), Some(-30));
    }
}

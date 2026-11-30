//! Product services of the CC26x2 ZRHP NCP behind
//! `ncp_coordinator_app::platform::NcpPlatform`:
//!
//! * transmit power (`NWK_SET_TX_POWER`, capability `TX_POWER`, range
//!   capacities 20/21): the PA table steps of the board's RF design
//!   ([`cc26x2_dongle::HIGH_PA_TABLES`]), as the radio programs them;
//! * the main stack's high-water mark (`DIAG_GET_COUNTERS` group bit 6,
//!   `stack_high_water` 0x0709 / `stack_size` 0x070A), read from the stack
//!   cortex-m-rt paints at reset (`paint-stack`).
//!
//! Everything else keeps the trait's "unsupported" default.

use cc26x2_hal::rf::settings::{range, select};
use ncp_coordinator_app::platform::{NcpPlatform, StackUsage};

pub use ncp_coordinator_app::platform::{PaintedStack, STACK_PAINT};

/// The CC26x2 NCP's [`NcpPlatform`].
#[derive(Debug, Clone, Copy)]
pub struct Cc26x2Platform {
    stack: Option<PaintedStack>,
}

impl Cc26x2Platform {
    /// `stack`: the painted main stack, or `None` when the image does not
    /// paint it (no stack counters).
    pub const fn new(stack: Option<PaintedStack>) -> Self {
        Self { stack }
    }
}

/// The step the radio programs for a request of `dbm`: the highest PA table
/// entry of the board not above it (the lowest entry below the range). No
/// regulatory limit is applied; see [`crate::TX_POWER_DBM`].
pub fn tx_power_step(dbm: i8) -> i8 {
    select(dbm, cc26x2_dongle::HIGH_PA_TABLES).dbm
}

/// The board's TX power range in dBm.
pub const fn tx_power_range() -> (i8, i8) {
    range(cc26x2_dongle::HIGH_PA_TABLES)
}

impl NcpPlatform for Cc26x2Platform {
    fn tx_power_step(&self, dbm: i8) -> Option<i8> {
        Some(tx_power_step(dbm))
    }

    fn stack_usage(&self) -> Option<StackUsage> {
        self.stack.map(|stack| stack.usage())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_power_steps_are_the_board_table() {
        let platform = Cc26x2Platform::new(None);
        let (min, max) = tx_power_range();
        assert_eq!(platform.tx_power_step(i8::MIN), Some(min));
        assert_eq!(platform.tx_power_step(i8::MAX), Some(max));
        assert_eq!(
            platform.tx_power_step(crate::TX_POWER_DBM),
            Some(crate::TX_POWER_DBM)
        );
        for dbm in i8::MIN..=i8::MAX {
            let step = platform.tx_power_step(dbm).unwrap();
            assert!(step <= dbm.max(min), "{dbm} -> {step}");
            assert_eq!(platform.tx_power_step(step), Some(step));
        }
        assert_eq!(platform.stack_usage(), None);
    }

    #[test]
    #[cfg(feature = "rf-bm-2652p4i")]
    fn rf_bm_2652p4i_reaches_20_dbm_through_both_pa_settings() {
        assert_eq!(tx_power_range(), (-20, 20));
        let steps: Vec<i8> = (5..=20).map(tx_power_step).collect();
        assert_eq!(
            steps,
            [5, 6, 7, 8, 9, 10, 10, 10, 10, 14, 15, 16, 17, 18, 19, 20]
        );
    }

    #[test]
    fn painted_stack_high_water_is_the_deepest_changed_word() {
        let mut region = [STACK_PAINT; 64];
        // Used from the top down to word 40; word 45 happens to hold the
        // paint value and does not end the scan early.
        for word in &mut region[40..] {
            *word = 0x2000_0000;
        }
        region[45] = STACK_PAINT;
        let range = region.as_ptr_range();
        let stack = unsafe { PaintedStack::new(range.start, range.end) };
        assert_eq!(
            stack.usage(),
            StackUsage {
                high_water: 24 * 4,
                size: 64 * 4
            }
        );
        let platform = Cc26x2Platform::new(Some(stack));
        assert_eq!(platform.stack_usage(), Some(stack.usage()));

        region[0] = 0;
        let range = region.as_ptr_range();
        let overflowed = unsafe { PaintedStack::new(range.start, range.end) };
        assert_eq!(overflowed.usage().high_water, 64 * 4);
    }
}

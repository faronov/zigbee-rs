//! `EVT_NCP_READY.reset_reason` (ZRHP spec 7.1) from `POWER.RESETREAS`.
//!
//! RESETREAS accumulates until cleared, so the boot reads and clears it
//! ([`take`]); several bits can be set. A resident bootloader (UF2, nRF5
//! SDK) may read and clear it before the application starts: the NCP then
//! sees 0 and reports a power-on. The reset pin and the debug interface
//! are driven by the host side (the DK's J-Link, a dongle's RESET button),
//! so both report a host request (7).

/// `POWER.RESETREAS` bits (nRF52840 PS 5.3.7.11).
pub mod bits {
    pub const RESETPIN: u32 = 1 << 0;
    pub const DOG: u32 = 1 << 1;
    pub const SREQ: u32 = 1 << 2;
    pub const LOCKUP: u32 = 1 << 3;
    pub const OFF: u32 = 1 << 16;
    pub const LPCOMP: u32 = 1 << 17;
    pub const DIF: u32 = 1 << 18;
    pub const NFC: u32 = 1 << 19;
    pub const VBUS: u32 = 1 << 20;
}

/// The ZRHP reset reason: 6 (fatal) after a recorded fault or a lockup,
/// otherwise the most specific RESETREAS cause.
pub fn zrhp_reset_reason(resetreas: u32, fatal_recorded: bool) -> u8 {
    if fatal_recorded || resetreas & bits::LOCKUP != 0 {
        6
    } else if resetreas & bits::DOG != 0 {
        3
    } else if resetreas & bits::SREQ != 0 {
        2
    } else if resetreas & (bits::RESETPIN | bits::DIF) != 0 {
        7
    } else if resetreas == 0 {
        // Power-on (also a brown-out, which resets like a power-on).
        1
    } else {
        // Wake from System OFF: the NCP never enters it.
        0
    }
}

/// Read and clear `POWER.RESETREAS`.
#[cfg(target_os = "none")]
pub fn take() -> u32 {
    const POWER_RESETREAS: usize = 0x4000_0400;
    // SAFETY: POWER.RESETREAS, read once at boot and cleared by writing
    // its set bits back (write-one-to-clear).
    unsafe {
        let value = core::ptr::read_volatile(POWER_RESETREAS as *const u32);
        core::ptr::write_volatile(POWER_RESETREAS as *mut u32, value);
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resetreas_maps_to_zrhp_reasons() {
        assert_eq!(zrhp_reset_reason(0, false), 1);
        assert_eq!(zrhp_reset_reason(bits::SREQ, false), 2);
        assert_eq!(zrhp_reset_reason(bits::DOG, false), 3);
        assert_eq!(zrhp_reset_reason(bits::LOCKUP, false), 6);
        assert_eq!(zrhp_reset_reason(bits::RESETPIN, false), 7);
        assert_eq!(zrhp_reset_reason(bits::DIF, false), 7);
        assert_eq!(zrhp_reset_reason(bits::OFF, false), 0);
        // A recorded fault wins over the plain software reset it used.
        assert_eq!(zrhp_reset_reason(bits::SREQ, true), 6);
        // Accumulated bits: the watchdog outranks an earlier pin reset.
        assert_eq!(zrhp_reset_reason(bits::DOG | bits::RESETPIN, false), 3);
    }
}

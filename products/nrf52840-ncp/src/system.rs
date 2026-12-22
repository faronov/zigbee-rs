//! Watchdog and resets.
//!
//! The NCP runs the nRF52840 WDT ([`WATCHDOG_TIMEOUT_MS`], paused while a
//! debugger halts the CPU, running in sleep) where nothing else needs the
//! chip after a soft reset ([`WATCHDOG`]). The composition root feeds it
//! from an executor task, so a busy-looping or interrupt-starved main task
//! ends in a watchdog reset (`reset_reason` 3); the flash windows feed it
//! between page erases (`crate::flash`).
//!
//! Once started the WDT cannot be stopped, and a soft reset does not stop
//! it (only a power-on, brown-out, pin or watchdog reset does). On the UF2
//! boards `SYS_RESET` mode 1 soft-resets into the resident bootloader
//! ([`reboot_to_bootloader`]), which is not known to feed a watchdog the
//! application started: a running WDT would reset it out of its update
//! mode after [`WATCHDOG_TIMEOUT_MS`]. Those boards therefore run without
//! the WDT. The DK and the GTW360 have no bootloader, and the open USB bootloader
//! (PCA10059, MDK dongle with the Open Bootloader) is entered by a pin
//! reset (or a power-on with the button held), which stops the WDT.

use embassy_nrf::peripherals::WDT;
use embassy_nrf::wdt::{Config, HaltConfig, SleepConfig, Watchdog, WatchdogHandle};

/// DC/DC regulators `(REG0, REG1)` (VDDH→VDD, VDD→core). Only the DK's
/// inductors are known (the nRF52840 router and sensor images run on it
/// with both on); the dongles keep the LDOs, which work without inductors
/// (an NCP is USB powered). The GTW360 does not start with REG1's DC/DC on
/// (devbis/nrf-ncp): both stay LDO, the reset state.
pub const DCDC: (bool, bool) = if cfg!(feature = "dk") {
    (true, true)
} else {
    (false, false)
};

#[cfg(feature = "gtw360")]
const _: () = {
    let (reg0, reg1) = crate::board::DCDC_FITTED;
    assert!(DCDC.0 == reg0 && DCDC.1 == reg1);
};

/// Whether this board runs the WDT (see the module documentation).
pub const WATCHDOG: bool = !cfg!(any(feature = "mdk-dongle", feature = "promicro"));

/// WDT timeout. The longest synchronous step (a 32 KiB journal sector
/// erased in partial slices, fed per page) stays far below it.
pub const WATCHDOG_TIMEOUT_MS: u32 = 4_000;
/// LFCLK ticks per millisecond (32 768 Hz).
const TICKS_PER_S: u32 = 32_768;

/// Start the watchdog with one reload handle. `None` on a board without
/// it ([`WATCHDOG`]), or when it was already running with another
/// configuration (started by a previous image before a soft reset): the
/// caller keeps feeding through [`feed_watchdog`] either way, which reloads
/// handle 0.
pub fn start_watchdog(wdt: WDT) -> Option<WatchdogHandle> {
    if !WATCHDOG {
        return None;
    }
    let mut config = Config::default();
    config.timeout_ticks = WATCHDOG_TIMEOUT_MS * TICKS_PER_S / 1000;
    config.action_during_sleep = SleepConfig::RUN;
    config.action_during_debug_halt = HaltConfig::PAUSE;
    match Watchdog::try_new::<1>(wdt, config) {
        Ok((_, [handle])) => Some(handle),
        Err(_) => None,
    }
}

/// Reload WDT handle 0 (a no-op while the WDT is stopped).
pub fn feed_watchdog() {
    const WDT_RR0: usize = 0x4001_0600;
    const RELOAD: u32 = 0x6E52_4635;
    // SAFETY: write-only reload register of handle 0; a reload request is
    // idempotent and has no effect while the WDT does not run.
    unsafe { core::ptr::write_volatile(WDT_RR0 as *mut u32, RELOAD) }
}

/// `GPREGRET` value that makes the board's resident bootloader stay in its
/// update mode after a soft reset, if it has one.
///
/// * Adafruit nRF52 UF2 bootloader (MDK dongle, ProMicro): `0x57`
///   (`DFU_MAGIC_UF2_RESET`: UF2 mass storage plus serial DFU).
/// * nRF5 SDK open USB bootloader (PCA10059, MDK dongle with Makerdiary's
///   Open Bootloader): `None`. The PCA10059's stock build enters DFU on a
///   pin reset only (`NRF_BL_DFU_ENTER_METHOD_GPREGRET` is 0): press the
///   dongle's side RESET button; the MDK's, hold its button while plugging
///   it in. A GPREGRET entry is not assumed for either.
/// * DK, GTW360: no resident bootloader. The MCUboot of `gtw360-mcuboot` is
///   entered by a pin alone (P0.22 low at a pin reset or power-on)
pub const fn bootloader_gpregret() -> Option<u8> {
    if cfg!(any(feature = "mdk-dongle", feature = "promicro")) {
        Some(0x57)
    } else {
        None
    }
}

/// `SYS_RESET` mode 1: reboot into the resident bootloader when the board
/// has a software entry, else a plain reboot (the host is told by the
/// platform guide; the reset reason stays 2).
pub fn reboot_to_bootloader() -> ! {
    const POWER_GPREGRET: usize = 0x4000_051C;
    if let Some(magic) = bootloader_gpregret() {
        // SAFETY: POWER.GPREGRET, retained across the soft reset below and
        // read by the bootloader.
        unsafe { core::ptr::write_volatile(POWER_GPREGRET as *mut u32, u32::from(magic)) };
    }
    system_reset()
}

/// Plain software reset (`SYSRESETREQ`).
pub fn system_reset() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

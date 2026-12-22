//! Entry from the MCUboot of devbis/nrf-ncp release 2.9.2-20251110
//! (`gtw360-mcuboot`).
//!
//! What that bootloader leaves behind when it starts the image (`do_boot`,
//! `nrf_cleanup_peripheral`, `cleanup_arm_nvic`; observed by running its
//! binary in an emulator, `tools/ncp-release/gtw360-mcuboot-emu`):
//!
//! * VTOR still at its own table: `__pre_init` points it at ours, so a
//!   fault this early is already recorded by our handler;
//! * interrupts masked (`cpsid i`, never re-enabled), all of them disabled
//!   and none pending in the NVIC;
//! * RTC1 stopped but not cleared, UARTE0/1 disabled, UARTE1 with P0.14 and
//!   P0.16 still selected, every PPI channel off;
//! * LFCLK started from the crystal, and possibly the HFXO. `LFCLKSRC` may
//!   only change while LFCLK is stopped, and `embassy-nrf` waits without a
//!   limit for the started events;
//! * `DCDCEN0` set (the REG0 stage; it acts only on a chip powered through
//!   VDDH), REG1 on its LDO;
//! * the nRF52840 DK's UART0 pins still configured: P0.05 and P0.06 driven,
//!   P0.07 and P0.08 with pull-ups; P0.22 (its entry pin) with a pull-up.
//!   None of them is known on this board, so they go back to their reset
//!   state;
//! * its own flash write-protected (ACL) until the next reset;
//! * `RESETREAS` untouched, and the fault record's RAM (the bootloader uses
//!   the SRAM below `0x20006000`, the record lies above our statics).
//!
//! The serial recovery is entered only while P0.22 is low at a pin reset or
//! a power-on (`RESETREAS` is checked), never after a software reset: a host's
//! `SYS_RESET`, a fault or the UICR restart come straight back to the image.

const CLOCK_TASKS_HFCLKSTOP: usize = 0x4000_0004;
const CLOCK_TASKS_LFCLKSTOP: usize = 0x4000_000C;
const CLOCK_EVENTS_HFCLKSTARTED: usize = 0x4000_0100;
const CLOCK_EVENTS_LFCLKSTARTED: usize = 0x4000_0104;
const CLOCK_LFCLKSTAT: usize = 0x4000_0418;
const LFCLKSTAT_RUNNING: u32 = 1 << 16;
const RTC1_EVENTS_TICK: usize = 0x4001_1100;
const RTC1_EVENTS_OVRFLW: usize = 0x4001_1104;
const RTC1_EVENTS_COMPARE0: usize = 0x4001_1140;
const UARTE1_ENABLE: usize = 0x4002_8500;
const UARTE1_PSEL_RTS: usize = 0x4002_8508;
const POWER_DCDCEN: usize = 0x4000_0578;
const POWER_DCDCEN0: usize = 0x4000_0580;
const P0_PIN_CNF: usize = 0x5000_0700;
/// Input buffer disconnected, no pull: the reset state of a pin.
const PIN_CNF_RESET: u32 = 2;
/// Pins the bootloader configured and this board does not know.
const FOREIGN_PINS: [usize; 5] = [5, 6, 7, 8, 22];
/// LFCLK stops within a few of its own cycles. The bound only matters when a
/// running watchdog keeps it on, and then nothing below depends on it.
const LFCLK_STOP_SPINS: u32 = 100_000;

/// Take the chip over from the bootloader. First thing in `main`, before any
/// peripheral is set up; enables interrupts.
///
/// # Safety
///
/// Must run once, before anything else uses CLOCK, POWER, RTC1, UARTE1 or a
/// GPIO, with VTOR at this image's vector table.
pub unsafe fn take_over() {
    // SAFETY: fixed nRF52840 registers, exclusively ours per the contract.
    unsafe {
        let write = |address: usize, value: u32| {
            core::ptr::write_volatile(address as *mut u32, value);
        };
        write(UARTE1_ENABLE, 0);
        // PSEL.RTS, TXD, CTS, RXD disconnected.
        for index in 0..4 {
            write(UARTE1_PSEL_RTS + 4 * index, u32::MAX);
        }
        for pin in FOREIGN_PINS {
            write(P0_PIN_CNF + 4 * pin, PIN_CNF_RESET);
        }
        // Both regulator stages on their LDOs, as after a reset.
        write(POWER_DCDCEN0, 0);
        write(POWER_DCDCEN, 0);
        write(CLOCK_TASKS_LFCLKSTOP, 1);
        let mut spins = 0;
        while core::ptr::read_volatile(CLOCK_LFCLKSTAT as *const u32) & LFCLKSTAT_RUNNING != 0
            && spins < LFCLK_STOP_SPINS
        {
            spins += 1;
        }
        write(CLOCK_TASKS_HFCLKSTOP, 1);
        write(CLOCK_EVENTS_HFCLKSTARTED, 0);
        write(CLOCK_EVENTS_LFCLKSTARTED, 0);
        // A stale overflow or compare would advance the time driver.
        write(RTC1_EVENTS_TICK, 0);
        write(RTC1_EVENTS_OVRFLW, 0);
        for index in 0..4 {
            write(RTC1_EVENTS_COMPARE0 + 4 * index, 0);
        }
        cortex_m::asm::dsb();
        cortex_m::interrupt::enable();
    }
}

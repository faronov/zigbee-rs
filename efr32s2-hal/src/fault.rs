//! Main stack limit, HardFault entry and the restart after a fault.
//!
//! The stack grows down towards `.bss`. The Cortex-M33 compares every change
//! of the stack pointer with `MSPLIM`; [`stack_limit_and_hard_fault!`] sets
//! it to `_stack_end` before anything else runs, so an overflow is a
//! HardFault at the instruction that caused it instead of a silent write to
//! statics (the AES engine's DMA descriptors, radio buffers, key state).
//!
//! No handler can run where the overflow left the stack pointer. The macro
//! therefore:
//!
//! * sets `CCR.STKOFHFNMIGN`, so that the limit does not apply to the
//!   HardFault exception: its entry frame (32 or 104 bytes) may lie below;
//! * enters the handler on an empty stack with the limit off. Only the
//!   handler runs from then on, and it must end in a reset.
//!
//! Interrupts share the main stack and its limit: an overflow in one is the
//! same HardFault.
//!
//! # Restart
//!
//! A fault that is still there comes back after every restart, and each
//! costs battery, flash (frame counter reservations) and air time. The node
//! therefore rests [`RESTART_PAUSE_MS`] in between. Nothing in a fault
//! handler can be trusted to time that or to switch the radio off, so
//! [`restart`] only leaves a mark and resets. The reset switches the radio
//! off, and the next boot, asked by [`take_restart_mark`] before it starts the
//! radio, waits with working clocks: asleep, if it runs on a battery.
//!
//! The mark is in `.uninit` RAM, which a software reset keeps and start-up
//! does not touch. A loader that runs in between must not use that address.
//! The zigbee-rs loader does not on the EFR32MG22: it has 280 bytes of
//! statics at the bottom of the RAM and needs 7 KiB of stack at the top, the
//! mark is above the application's statics (14 to 16 KiB). If it is lost, the
//! boot goes on without the pause.
//!
//! Checked in QEMU (Cortex-M33: overflow by a call, by an interrupt and by
//! the HardFault entry itself; a plain fault; the mark), not on silicon yet.

use core::cell::UnsafeCell;
use core::mem::MaybeUninit;

/// Pause of a boot that follows a fault, before it starts the radio.
pub const RESTART_PAUSE_MS: u32 = 30_000;

/// Two words, so that RAM after power-on is not taken for a mark.
const MARK: [u32; 2] = [0x5245_5354, 0x4641_554C];

struct MarkCell(UnsafeCell<MaybeUninit<[u32; 2]>>);

// SAFETY: written only in `restart` with no other code left to run, and in
// `take_restart_mark`, which boot code calls once.
unsafe impl Sync for MarkCell {}

#[cfg_attr(
    all(target_arch = "arm", target_os = "none"),
    unsafe(link_section = ".uninit.efr32s2_restart_mark")
)]
static RESTART_MARK: MarkCell = MarkCell(UnsafeCell::new(MaybeUninit::zeroed()));

fn set_restart_mark(value: [u32; 2]) {
    // SAFETY: see `MarkCell`; volatile, because only the next boot reads it.
    unsafe {
        RESTART_MARK
            .0
            .get()
            .cast::<[u32; 2]>()
            .write_volatile(value)
    }
}

/// Reset after a fault. The next boot sees [`take_restart_mark`].
///
/// For the panic and HardFault handlers.
#[cfg(all(target_arch = "arm", target_os = "none"))]
pub fn restart() -> ! {
    cortex_m::interrupt::disable();
    set_restart_mark(MARK);
    crate::reset::system_reset()
}

/// Whether this boot follows a fault ([`restart`]). Clears the mark.
///
/// Then rest for [`RESTART_PAUSE_MS`] before the radio starts. On a battery:
/// `sleep_after_fault`.
pub fn take_restart_mark() -> bool {
    // SAFETY: see `MarkCell`; any bit pattern is a valid value.
    let value = unsafe { RESTART_MARK.0.get().cast::<[u32; 2]>().read_volatile() };
    set_restart_mark([0; 2]);
    value == MARK
}

/// If this boot follows a fault, rest [`RESTART_PAUSE_MS`] in EM2.
///
/// `report` runs before the sleep: log it, and flush the log. For images on a
/// battery; needs the started time driver, as every [`crate::power`] sleep.
#[cfg(all(target_arch = "arm", target_os = "none", feature = "time-driver"))]
pub fn sleep_after_fault(report: impl FnOnce()) {
    if take_restart_mark() {
        report();
        let ticks = crate::rtcc::ms_to_ticks(RESTART_PAUSE_MS);
        // An error is a storm of wake-ups: the pause ends early.
        let _ = crate::power::sleep_em2(ticks, || false);
    }
}

/// Define `__pre_init` (the stack limit) and `HardFault` of an image.
///
/// `$handler` is an `extern "C" fn(pc: u32, lr: u32) -> !` that gets the
/// program counter and link register of the fault.
#[macro_export]
macro_rules! stack_limit_and_hard_fault {
    ($handler:path) => {
        const _: extern "C" fn(u32, u32) -> ! = $handler;

        /// Called by the reset handler before RAM is initialised.
        // SAFETY: the name is cortex-m-rt's hook. It only sets two core
        // registers and uses no stack.
        #[unsafe(naked)]
        #[unsafe(no_mangle)]
        unsafe extern "C" fn __pre_init() {
            ::core::arch::naked_asm!(
                "ldr r0, =0xE000ED14", // SCB->CCR
                "ldr r1, [r0]",
                "orr r1, r1, #0x400", // STKOFHFNMIGN
                "str r1, [r0]",
                // MSPLIM ignores the low three bits: round up.
                "ldr r0, =_stack_end",
                "adds r0, #7",
                "msr msplim, r0",
                "dsb",
                "isb",
                "bx lr",
            )
        }

        // SAFETY: the name is cortex-m-rt's HardFault vector.
        #[unsafe(naked)]
        #[unsafe(no_mangle)]
        unsafe extern "C" fn HardFault() -> ! {
            ::core::arch::naked_asm!(
                "mrs r2, msp",
                "movs r3, #0",
                "msr msplim, r3",
                "ldr r3, =_stack_start",
                "ldr r0, [r2, #24]", // stacked PC
                "ldr r1, [r2, #20]", // stacked LR
                "msr msp, r3",
                "b {handler}",
                handler = sym $handler,
            )
        }
    };
}

/// Whether a stack overflow caused the fault (`CFSR.UFSR.STKOF`); for the
/// HardFault handler.
#[cfg(all(target_arch = "arm", target_os = "none"))]
pub fn is_stack_overflow() -> bool {
    const CFSR: *const u32 = 0xE000_ED28 as *const u32;
    const STKOF: u32 = 1 << 20;
    // SAFETY: a read of a core register that always exists.
    unsafe { CFSR.read_volatile() & STKOF != 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_boot_sees_the_mark_of_a_fault_once() {
        assert!(!take_restart_mark());
        set_restart_mark(MARK);
        assert!(take_restart_mark());
        assert!(!take_restart_mark());
        // Half a mark is what other RAM contents look like.
        set_restart_mark([MARK[0], 0]);
        assert!(!take_restart_mark());
    }
}

//! Lab-only boot diagnostics (feature `boot-trace`; never in shipped
//! images). Every function is a no-op without the feature.
//!
//! On the Thread BR board the H2's UART0 is both the ZRHP link and the only
//! console, so a hang or panic before the link works is invisible. With
//! `boot-trace`:
//!
//! * [`boot`] prints a marker into the UART0 FIFO at the ROM rate
//!   (115 200), then reports what the previous run left in RTC fast memory
//!   (kept across software and watchdog resets, not across EN): its panic
//!   message, its last [`stage`] and its UART transport counters; it arms
//!   the RTC watchdog (3 s);
//! * [`tick`] (run loop) feeds the watchdog for the first 6 s of uptime and
//!   snapshots the transport counters, so a stalled link ends in a watchdog
//!   reset that reports them;
//! * [`panic`] keeps the panic message for the next boot.
//!
//! Raw FIFO writes bypass the link framing; the host sees them as noise.
//!
//! With `uart-stall-lab` (HIL of the host UART's flow control; never in
//! shipped images) [`stall`] does two things, each on its own period
//! (build-time environment, milliseconds):
//!
//! * `NCP_LAB_STALL_MS` every `NCP_LAB_STALL_EVERY_MS` (default 20 every
//!   250): the run loop stops with every interrupt masked, as a flash erase
//!   does; the UART's DMA keeps receiving.
//! * `NCP_LAB_RTS_MS` every `NCP_LAB_RTS_EVERY_MS` (default 300 every
//!   2000): the NCP holds its RTS "not ready" (software RTS, hardware flow
//!   control off) while it keeps running: a host that obeys its CTS stops
//!   sending, so its requests wait (the round-trip latency shows it); one
//!   that does not keeps the NCP answering.
//!
//! 0 turns either off.

#[cfg(feature = "boot-trace")]
mod imp {
    use core::fmt::Write;

    const PANIC_MAGIC_VALUE: u32 = 0x5041_4E43;
    const COUNTERS_MAGIC: u32 = 0x4C41_4231;

    #[esp_hal::ram(unstable(rtc_fast, persistent))]
    static mut PANIC_MAGIC: u32 = 0;
    #[esp_hal::ram(unstable(rtc_fast, persistent))]
    static mut PANIC_LEN: usize = 0;
    #[esp_hal::ram(unstable(rtc_fast, persistent))]
    static mut PANIC_BUF: [u8; 384] = [0; 384];
    #[esp_hal::ram(unstable(rtc_fast, persistent))]
    static mut STAGE: u8 = 0;
    #[esp_hal::ram(unstable(rtc_fast, persistent))]
    static mut COUNTERS: [u32; 8] = [0; 8];
    static mut WATCHDOG: Option<esp_hal::rtc_cntl::Rtc<'static>> = None;

    /// Raw bytes into the UART0 TX FIFO at its current rate.
    pub fn trace(text: &[u8]) {
        let uart = esp_hal::peripherals::UART0::regs();
        for &byte in text {
            while uart.status().read().txfifo_cnt().bits() >= 120 {}
            uart.fifo()
                .write(|w| unsafe { w.rxfifo_rd_byte().bits(byte) });
        }
    }

    struct Console;
    impl Write for Console {
        fn write_str(&mut self, text: &str) -> core::fmt::Result {
            trace(text.as_bytes());
            Ok(())
        }
    }

    struct Keep;
    impl Write for Keep {
        fn write_str(&mut self, text: &str) -> core::fmt::Result {
            // SAFETY: single-threaded panic path.
            unsafe {
                let len = core::ptr::addr_of_mut!(PANIC_LEN);
                let buf = core::ptr::addr_of_mut!(PANIC_BUF).cast::<u8>();
                for &byte in text.as_bytes() {
                    if *len < 384 {
                        buf.add(*len).write(byte);
                        *len += 1;
                    }
                }
            }
            Ok(())
        }
    }

    pub fn boot() {
        let _ = write!(Console, "\r\n[ncp] boot\r\n");
        // SAFETY: before anything else runs; RTC memory is plain data.
        unsafe {
            if core::ptr::addr_of!(PANIC_MAGIC).read_volatile() == PANIC_MAGIC_VALUE {
                let len = core::ptr::addr_of!(PANIC_LEN).read_volatile().min(384);
                let buf =
                    core::slice::from_raw_parts(core::ptr::addr_of!(PANIC_BUF).cast::<u8>(), len);
                trace(b"[ncp] previous panic: ");
                trace(buf);
                trace(b"\r\n");
            }
            core::ptr::addr_of_mut!(PANIC_MAGIC).write_volatile(0);
            let stage = core::ptr::addr_of!(STAGE).read_volatile();
            let _ = write!(Console, "[ncp] previous stage {}\r\n", stage);
            core::ptr::addr_of_mut!(STAGE).write_volatile(0);
            let counters = core::ptr::addr_of!(COUNTERS).read_volatile();
            if counters[7] == COUNTERS_MAGIC {
                let _ = write!(
                    Console,
                    "[ncp] previous uart: rx {} tx {} transfers {} refused {} completed {} \
                     overflow {} line errors {}\r\n",
                    counters[0],
                    counters[1],
                    counters[2],
                    counters[3],
                    counters[4],
                    counters[5],
                    counters[6]
                );
            }
            core::ptr::addr_of_mut!(COUNTERS).write_volatile([0; 8]);
            let mut rtc = esp_hal::rtc_cntl::Rtc::new(esp_hal::peripherals::LPWR::steal());
            rtc.rwdt.set_timeout(
                esp_hal::rtc_cntl::RwdtStage::Stage0,
                esp_hal::time::Duration::from_millis(3000),
            );
            rtc.rwdt.enable();
            *core::ptr::addr_of_mut!(WATCHDOG) = Some(rtc);
        }
    }

    pub fn stage(stage: u8) {
        // SAFETY: plain byte store into RTC memory.
        unsafe { core::ptr::addr_of_mut!(STAGE).write_volatile(stage) };
    }

    pub fn tick(_host: &crate::product::host::Host) {
        // SAFETY: only the run loop touches the watchdog after boot.
        if let Some(rtc) = unsafe { (*core::ptr::addr_of_mut!(WATCHDOG)).as_mut() }
            && crate::now_ms() < 6_000
        {
            rtc.rwdt.feed();
        }
        #[cfg(feature = "transport-uart")]
        {
            let c = _host.counters();
            // SAFETY: plain stores into RTC memory.
            unsafe {
                core::ptr::addr_of_mut!(COUNTERS).write_volatile([
                    c.rx_bytes,
                    c.tx_bytes,
                    c.tx_transfers,
                    c.tx_refused,
                    c.tx_completed,
                    c.rx_overflow,
                    c.rx_line_errors,
                    COUNTERS_MAGIC,
                ]);
            }
        }
    }

    pub fn panic(info: &core::panic::PanicInfo) {
        // SAFETY: single-threaded panic path.
        unsafe { core::ptr::addr_of_mut!(PANIC_LEN).write_volatile(0) };
        let _ = write!(Keep, "{}", info);
        // SAFETY: as above.
        unsafe { core::ptr::addr_of_mut!(PANIC_MAGIC).write_volatile(PANIC_MAGIC_VALUE) };
        let _ = write!(Console, "\r\n[ncp] PANIC {}\r\n", info);
    }
}

#[cfg(feature = "boot-trace")]
pub use imp::{boot, panic, stage, tick};

#[cfg(not(feature = "boot-trace"))]
#[inline(always)]
pub fn boot() {}

#[cfg(not(feature = "boot-trace"))]
#[inline(always)]
pub fn stage(_stage: u8) {}

#[cfg(not(feature = "boot-trace"))]
#[inline(always)]
pub fn tick(_host: &crate::product::host::Host) {}

#[cfg(not(feature = "boot-trace"))]
#[inline(always)]
pub fn panic(_info: &core::panic::PanicInfo) {}

#[cfg(feature = "uart-stall-lab")]
mod stall_imp {
    use core::sync::atomic::{AtomicBool, Ordering::Relaxed};
    use portable_atomic::AtomicU64;

    const fn parse(text: Option<&str>, default: u64) -> u64 {
        let Some(text) = text else { return default };
        let bytes = text.as_bytes();
        let mut value = 0u64;
        let mut i = 0;
        while i < bytes.len() {
            assert!(bytes[i].is_ascii_digit(), "NCP_LAB_*: digits only");
            value = value * 10 + (bytes[i] - b'0') as u64;
            i += 1;
        }
        value
    }

    const STALL_US: u64 = parse(option_env!("NCP_LAB_STALL_MS"), 20) * 1000;
    const STALL_EVERY_US: u64 = parse(option_env!("NCP_LAB_STALL_EVERY_MS"), 250) * 1000;
    const RTS_US: u64 = parse(option_env!("NCP_LAB_RTS_MS"), 300) * 1000;
    const RTS_EVERY_US: u64 = parse(option_env!("NCP_LAB_RTS_EVERY_MS"), 2000) * 1000;

    /// RTS "not ready" by software (`false`), or back to the hardware.
    fn hold_rts(hold: bool) {
        let regs = esp_hal::peripherals::UART0::regs();
        regs.hwfc_conf().modify(|_, w| w.rx_flow_en().bit(!hold));
        // SW_RTS 0 drives RTS high ("not ready"), 1 low.
        regs.conf0().modify(|_, w| w.sw_rts().bit(!hold));
        regs.reg_update().modify(|_, w| w.reg_update().set_bit());
        while regs.reg_update().read().reg_update().bit_is_set() {}
    }

    pub fn stall(now_us: u64) {
        static NEXT_STALL_US: AtomicU64 = AtomicU64::new(STALL_EVERY_US);
        static NEXT_RTS_US: AtomicU64 = AtomicU64::new(RTS_EVERY_US);
        static HELD: AtomicBool = AtomicBool::new(false);
        if RTS_US != 0 && now_us >= NEXT_RTS_US.load(Relaxed) {
            let held = !HELD.load(Relaxed);
            hold_rts(held);
            HELD.store(held, Relaxed);
            NEXT_RTS_US.store(
                now_us + if held { RTS_US } else { RTS_EVERY_US - RTS_US },
                Relaxed,
            );
        }
        if STALL_US != 0 && now_us >= NEXT_STALL_US.load(Relaxed) {
            critical_section::with(|_| {
                let start = crate::now_us();
                while crate::now_us().wrapping_sub(start) < STALL_US {}
            });
            NEXT_STALL_US.store(crate::now_us() + STALL_EVERY_US, Relaxed);
        }
    }
}

#[cfg(feature = "uart-stall-lab")]
pub use stall_imp::stall;

#[cfg(not(feature = "uart-stall-lab"))]
#[inline(always)]
pub fn stall(_now_us: u64) {}

/// `cpu-lab` (never in shipped images): every 5 s, the share of time the
/// executor was busy (not waiting for an interrupt: the NCP loop, its
/// interrupt handlers and the radio's timer polls), and per second the loop
/// passes, the polls of the root future (executor wake-ups) and the stack's
/// maintenance runs (`maintenance`: the coordinator's running count), as a
/// LOG endpoint record (`cpu: busy 12.3% idle 87.7%, 48 passes/s, 60
/// polls/s, 4 maintenance/s`). Called at the top of every pass.
#[cfg(feature = "cpu-lab")]
mod cpu_imp {
    use core::sync::atomic::AtomicU32;
    use core::sync::atomic::Ordering::Relaxed;

    use esp32_zigbee_devkit_product::executor;
    use portable_atomic::AtomicU64;

    const WINDOW_US: u64 = 5_000_000;

    pub fn cpu(now_us: u64, maintenance: u32) {
        static START_US: AtomicU64 = AtomicU64::new(0);
        static START_IDLE: AtomicU32 = AtomicU32::new(0);
        static START_POLLS: AtomicU32 = AtomicU32::new(0);
        static START_MAINTENANCE: AtomicU32 = AtomicU32::new(0);
        static PASSES: AtomicU32 = AtomicU32::new(0);
        let passes = PASSES.fetch_add(1, Relaxed) + 1;
        let start = START_US.load(Relaxed);
        let idle = executor::idle_us();
        let polls = executor::polls();
        let restart = || {
            START_US.store(now_us, Relaxed);
            START_IDLE.store(idle, Relaxed);
            START_POLLS.store(polls, Relaxed);
            START_MAINTENANCE.store(maintenance, Relaxed);
            PASSES.store(0, Relaxed);
        };
        if start == 0 {
            restart();
            return;
        }
        let elapsed = now_us.saturating_sub(start);
        if elapsed < WINDOW_US {
            return;
        }
        let idle_us = u64::from(idle.wrapping_sub(START_IDLE.load(Relaxed))).min(elapsed);
        let idle_permille = idle_us * 1000 / elapsed;
        let busy_permille = 1000 - idle_permille;
        let per_s = |n: u32| u64::from(n) * 1_000_000 / elapsed;
        log::info!(
            "cpu: busy {}.{}% idle {}.{}%, {} passes/s, {} polls/s, {} maintenance/s",
            busy_permille / 10,
            busy_permille % 10,
            idle_permille / 10,
            idle_permille % 10,
            per_s(passes),
            per_s(polls.wrapping_sub(START_POLLS.load(Relaxed))),
            per_s(maintenance.wrapping_sub(START_MAINTENANCE.load(Relaxed))),
        );
        restart();
    }
}

#[cfg(feature = "cpu-lab")]
pub use cpu_imp::cpu;

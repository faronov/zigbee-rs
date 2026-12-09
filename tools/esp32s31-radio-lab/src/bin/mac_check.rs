//! ESP32-S31 check of `zigbee-mac`'s ESP backend (lab binary, not a shipped
//! image): the parts that need the chip but not the Zigbee stack.
//!
//! - **AES:** `EspRadioPhy::install_aes_engine` runs the hardware AES
//!   known-answer test. This needs the S31 coupled-reset release
//!   (`HP_SYS_CLKRST.CRYPTO_CTRL0`).
//! - **EUI-64:** `into_soft_mac` reads it from the eFuse
//!   (`EFUSE.RD_MAC_SYS0/1`), as ESP-IDF's
//!   `esp_read_mac(ESP_MAC_IEEE802154)` does. `zigbee-mac` logs it as
//!   `[ESP] EUI-64: …`; the `MAC_EXT` bytes are printed next to it.
//! - **TX power:** `RadioPhy::capabilities` reports the TX power range, taken
//!   from the PHY library's table.
//!
//! Output is one `mac-check:` line per item and `mac-check-done: pass: N
//! fail: M` at the end. The summary repeats every 5 s so a host that
//! connects late still sees it.

#![no_std]
#![no_main]

extern crate alloc;

use esp_backtrace as _;
use esp_hal::main;
use esp_hal::time::{Duration, Instant};
use esp_println::println;
use esp_radio::ieee802154::{Config, Ieee802154};
use zigbee_mac::RadioPhy;
use zigbee_mac::esp::EspRadioPhy;

esp_bootloader_esp_idf::esp_app_desc!();

struct Logger;

impl log::Log for Logger {
    fn enabled(&self, _: &log::Metadata<'_>) -> bool {
        true
    }
    fn log(&self, record: &log::Record<'_>) {
        println!("[{}] {}", record.level(), record.args());
    }
    fn flush(&self) {}
}

static LOGGER: Logger = Logger;

/// `embassy-time` clock for `zigbee-mac` (1 MHz ticks, as the products'
/// driver). mac-check awaits no timer: a wake request wakes at once, which is
/// correct for a polling executor and never used here.
struct LabClock;

impl embassy_time_driver::Driver for LabClock {
    fn now(&self) -> u64 {
        Instant::now().duration_since_epoch().as_micros()
    }

    fn schedule_wake(&self, _at: u64, waker: &core::task::Waker) {
        waker.wake_by_ref();
    }
}

embassy_time_driver::time_driver_impl!(static CLOCK: LabClock = LabClock);

/// Flash MMU entry that maps this function's code, read from the SPI0
/// (`SPI_MEM_C`) MMU as ESP-IDF v6.1.1 `hal/esp32s31/include/hal/mmu_ll.h`
/// does: `PAGE_SIZE` code 0/1/2/3 = 256/128/64/32 KiB, 1024 entries over
/// the flash window at `0x4000_0000`, entry = page number in bits 0..10,
/// `FLASH_VALID` bit 12, `FLASH_SENSITIVE` (encrypted) bit 13. PSRAM has its
/// own MMU (`SPI_MEM_S`). Returns (page code, entry, raw entry, physical
/// address); an address outside the window gives entry 1024 and raw 0.
#[inline(never)]
fn flash_mmu_evidence() -> (u8, u32, u32, u32) {
    let vaddr = flash_mmu_evidence as *const () as usize as u32;
    let spi0 = esp_hal::peripherals::SPI0::regs();
    let page_code = spi0.mmu_power_ctrl().read().mmu_page_size().bits();
    let shift = 18 - u32::from(page_code);
    let entry = vaddr
        .checked_sub(0x4000_0000)
        .map(|offset| offset >> shift)
        .filter(|entry| *entry < 1024)
        .unwrap_or(1024);
    if entry == 1024 {
        return (page_code, entry, 0, 0);
    }
    // Index/content pair: serialize and restore the index selector. The
    // second core is not started by this binary.
    let raw = critical_section::with(|_| {
        let saved = spi0.mmu_item_index().read().bits();
        // SAFETY: an index below the 1024-entry table; restored below.
        spi0.mmu_item_index().write(|w| unsafe { w.bits(entry) });
        let raw = spi0.mmu_item_content().read().bits();
        // SAFETY: the value read above.
        spi0.mmu_item_index().write(|w| unsafe { w.bits(saved) });
        raw
    });
    let physical = ((raw & 0x7ff) << shift) | (vaddr & ((1 << shift) - 1));
    (page_code, entry, raw, physical)
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_alloc::heap_allocator!(size: 32 * 1024);
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(log::LevelFilter::Info);

    // Give a host that opens the port after reset a moment.
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(1500) {}

    let mut pass = 0u32;
    let mut fail = 0u32;
    let mut verdict = |ok: bool| {
        if ok {
            pass += 1;
            "ok"
        } else {
            fail += 1;
            "fail"
        }
    };

    // `EspRadioPhy::new` starts the TRNG and runs `esp_entropy`'s start-up
    // test on it; a failure is logged as `[ERROR] [RADIO] hardware RNG failed`.
    let mut phy = EspRadioPhy::new(Ieee802154::new(peripherals.IEEE802154), Config::default());
    let rng = esp_hal::rng::Rng::new();
    let words = [rng.random(), rng.random(), rng.random(), rng.random()];
    let distinct = words.windows(2).all(|pair| pair[0] != pair[1]);
    println!(
        "mac-check: rng_words: {:08x} {:08x} {:08x} {:08x} {}",
        words[0],
        words[1],
        words[2],
        words[3],
        verdict(distinct)
    );
    let aes = phy.install_aes_engine(peripherals.AES);
    println!("mac-check: aes_kat: {:?} {}", aes, verdict(aes.is_ok()));

    let caps = phy.capabilities();
    println!(
        "mac-check: tx_power_range: {}..{} dBm {}",
        caps.tx_power_min,
        caps.tx_power_max,
        verdict(caps.tx_power_min < caps.tx_power_max)
    );
    let compensation = phy.rssi_compensation_db();
    println!(
        "mac-check: rssi_compensation_db: {} {}",
        compensation,
        verdict(compensation == 0)
    );

    // The eFuse words the EUI-64 is built from (MAC_EXT = RD_MAC_SYS1[31:16]).
    let efuse = esp_hal::peripherals::EFUSE::regs();
    let (lo, hi) = (
        efuse.rd_mac_sys0().read().bits(),
        efuse.rd_mac_sys1().read().bits(),
    );
    println!(
        "mac-check: mac_ext: {:04x} {}",
        (hi >> 16) as u16,
        verdict(lo != 0 || hi != 0)
    );

    let (page_code, entry, raw, physical) = flash_mmu_evidence();
    // espflash writes this image at 0x10000 (factory partition); it is far
    // below 1 MiB.
    // Only page bits and FLASH_VALID; not FLASH_SENSITIVE or reserved bits.
    let mapped =
        raw & !0x17ff == 0 && raw & (1 << 12) != 0 && (0x1_0000..0x10_0000).contains(&physical);
    println!(
        "mac-check: flash_mmu: page_code {} entry {} raw {:04x} paddr {:06x} {}",
        page_code,
        entry,
        raw,
        physical,
        verdict(mapped)
    );

    let mac = phy.into_soft_mac();
    println!(
        "mac-check: soft_mac: {} {}",
        if mac.is_ok() { "ready" } else { "error" },
        verdict(mac.is_ok())
    );

    loop {
        println!("mac-check-done: pass: {pass} fail: {fail}");
        let tick = Instant::now();
        while tick.elapsed() < Duration::from_secs(5) {}
    }
}

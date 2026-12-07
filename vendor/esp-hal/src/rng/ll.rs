use esp_sync::NonReentrantMutex;

use crate::{clock::Clocks, peripherals::RNG};

// TODO: find a better place for these
#[inline]
#[cfg(soc_cpu_has_prv_mode)]
fn tee_enabled() -> bool {
    false
}

#[inline]
fn current_cpu_cycles() -> usize {
    cfg_if::cfg_if! {
        if #[cfg(xtensa)] {
            xtensa_lx::timer::get_cycle_count() as usize
        } else if #[cfg(soc_cpu_has_csr_pc)] {
            const PRV_M: usize = 3;
            macro_rules! read_csr_fn {
                ($fnname:ident, $csr:literal) => {
                    #[inline]
                    fn $fnname() -> usize {
                        riscv::read_csr!($csr);

                        unsafe { _read() }
                    }
                }
            }

            read_csr_fn!(read_pccr_machine, 0x7e2);
            read_csr_fn!(read_pccr_user, 0x802);

            fn read_prv_mode() -> usize {
                #[cfg(soc_cpu_has_prv_mode)]
                if tee_enabled() {
                    riscv::read_csr!(0x810);
                    return unsafe { _read() };
                }

                PRV_M
            }

            if read_prv_mode() == PRV_M {
                read_pccr_machine()
            } else {
                read_pccr_user()
            }
        } else {
            riscv::register::mcycle::read()
        }
    }
}

static LAST_READ: NonReentrantMutex<usize> = NonReentrantMutex::new(0);

/// The RNG's data register.
#[cfg(not(esp32h2))]
#[inline]
fn read_data() -> u32 {
    RNG::regs().data().read().bits()
}

/// The RNG's data register. ESP32-H2 v1.2 (ECO5) inserted `LPPERI_RNG_CFG_REG`
/// at offset 0x08, where the PAC (and older revisions) have the data, which
/// moved to 0x0C: a read at 0x08 there returns 0 every time. The layout is
/// told by `LPPERI_DATE_REG` (0x3FC, bits 30:0) as ESP-IDF v5.5.1 does
/// (`soc/esp32h2/register/soc/lpperi_reg.h`, `LPPERI_REG_OFFSET`): 0x2308030
/// or later is the v1.2 layout. Upstream esp-hal 1.1.2 has the same fix in
/// its RNG overlay (`src/peripherals/overlay_h2.rs`,
/// `RngRegisterBlock::data()`, esp-rs/esp-hal#4969), by the eFuse chip
/// revision (at least v1.2); both name the ECO5 silicon. This copy is the
/// vendored 1.0.0's (`vendor/esp-hal/LOCAL-PATCHES.md`).
#[cfg(esp32h2)]
#[inline]
fn read_data() -> u32 {
    const REV1_2_DATE: u32 = 0x0230_8030;
    let base = RNG::regs() as *const _ as usize;
    // SAFETY: LPPERI registers, read only (`date` and the data register).
    let date = unsafe { core::ptr::read_volatile((base + 0x3FC) as *const u32) } & 0x7FFF_FFFF;
    let data = if date >= REV1_2_DATE {
        base + 0x0C
    } else {
        base + 0x08
    };
    unsafe { core::ptr::read_volatile(data as *const u32) }
}

fn read_one(wait_cycles: usize) -> u32 {
    loop {
        let random = LAST_READ.with(|last_wait_start| {
            let now: usize = current_cpu_cycles();
            if now.wrapping_sub(*last_wait_start) >= wait_cycles {
                *last_wait_start = now;
                Some(read_data())
            } else {
                None
            }
        });
        if let Some(random) = random {
            return random;
        }
    }
}

pub(super) fn fill_ptr_range(data: *mut u8, len: usize) {
    let clocks = Clocks::get();
    let cpu_to_apb_freq_ratio = clocks.cpu_clock / clocks.apb_clock;
    let wait_cycles = cpu_to_apb_freq_ratio as usize * property!("rng.apb_cycle_wait_num");

    let mut remaining = len;
    let mut dst = data;
    while remaining > 0 {
        let random_bytes = read_one(wait_cycles).to_le_bytes();
        let bytes_to_copy = random_bytes.len().min(remaining);
        unsafe {
            dst.copy_from_nonoverlapping(random_bytes.as_ptr(), bytes_to_copy);
            dst = dst.add(bytes_to_copy);
        }
        remaining -= bytes_to_copy;
    }
}

//! The eFuse values this crate needs, read from the registers.
//!
//! esp-hal has them too, but under different names: `Efuse::…` in 1.0, free
//! functions since 1.1. The registers are the same for every version, so a
//! product may use any esp-hal its other crates need.
//!
//! ESP32-C6 and ESP32-H2 only; the C5 and S31 need esp-hal 1.1 and 1.2 anyway.
//!
//! Sources: ESP-IDF v5.5.1 `components/efuse/<chip>/esp_efuse_table.csv` (bit
//! positions) and `soc/<chip>/register/soc/efuse_reg.h` (EFUSE_RD_WR_DIS_REG
//! +0x2c, EFUSE_RD_MAC_SYS_0_REG +0x44, EFUSE_RD_SYS_PART1_DATA0_REG +0x5c);
//! the same as esp-hal's `efuse/<chip>/fields.rs`.

/// `len` bits from bit `bit` of a block.
#[derive(Clone, Copy)]
struct Field {
    /// Offset of the block's first read register.
    block: usize,
    bit: usize,
    len: u32,
}

const BLOCK0: usize = 0x2C;
const BLOCK1: usize = 0x44;
#[cfg(any(test, feature = "esp32h2"))]
const BLOCK2: usize = 0x5C;

struct Fields {
    spi_boot_crypt_cnt: Field,
    /// Major, minor.
    wafer_version: [Field; 2],
    /// Major, minor.
    blk_version: [Field; 2],
}

const fn field(block: usize, bit: usize, len: u32) -> Field {
    Field { block, bit, len }
}

#[cfg(any(test, feature = "esp32c6"))]
const ESP32C6: Fields = Fields {
    spi_boot_crypt_cnt: field(BLOCK0, 82, 3),
    wafer_version: [field(BLOCK1, 118, 2), field(BLOCK1, 114, 4)],
    blk_version: [field(BLOCK1, 126, 2), field(BLOCK1, 123, 3)],
};
#[cfg(any(test, feature = "esp32h2"))]
const ESP32H2: Fields = Fields {
    spi_boot_crypt_cnt: field(BLOCK0, 82, 3),
    wafer_version: [field(BLOCK1, 117, 2), field(BLOCK1, 114, 3)],
    blk_version: [field(BLOCK2, 133, 2), field(BLOCK2, 130, 3)],
};

/// `word` reads the register at an offset. No field crosses a word.
fn get(field: Field, word: &impl Fn(usize) -> u32) -> u32 {
    let shift = field.bit % 32;
    (word(field.block + field.bit / 32 * 4) >> shift) & ((1 << field.len) - 1)
}

/// `major * 100 + minor`, as ESP-IDF and the image header encode revisions.
fn revision([major, minor]: [Field; 2], word: &impl Fn(usize) -> u32) -> u16 {
    (get(major, word) * 100 + get(minor, word)) as u16
}

/// Encryption is on with an odd number of the counter's bits set.
fn encrypted(fields: &Fields, word: &impl Fn(usize) -> u32) -> bool {
    get(fields.spi_boot_crypt_cnt, word).count_ones() % 2 == 1
}

#[cfg(target_os = "none")]
mod chip {
    #[cfg(feature = "esp32c6")]
    use super::ESP32C6 as FIELDS;
    #[cfg(feature = "esp32h2")]
    use super::ESP32H2 as FIELDS;

    fn word(offset: usize) -> u32 {
        let base = core::ptr::from_ref(esp_hal::peripherals::EFUSE::regs()).cast::<u8>();
        // SAFETY: `offset` is a read register of blocks 0 to 2, inside the
        // register block; reading it has no effect.
        unsafe { base.add(offset).cast::<u32>().read_volatile() }
    }

    pub fn chip_revision() -> u16 {
        super::revision(FIELDS.wafer_version, &word)
    }

    pub fn block_revision() -> u16 {
        super::revision(FIELDS.blk_version, &word)
    }

    pub fn flash_encryption() -> bool {
        super::encrypted(&FIELDS, &word)
    }
}

#[cfg(target_os = "none")]
pub use chip::{block_revision, chip_revision, flash_encryption};

#[cfg(test)]
mod tests {
    use super::*;

    /// Registers with the given `(offset, value)`; every other bit is set, so
    /// a field read from the wrong place shows.
    fn registers<'a>(values: &'a [(usize, u32)]) -> impl Fn(usize) -> u32 + 'a {
        |offset| {
            values
                .iter()
                .find(|(at, _)| *at == offset)
                .map_or(u32::MAX, |(_, value)| *value)
        }
    }

    #[test]
    fn revisions_come_from_the_bits_of_the_efuse_table() {
        // C6: block 1 word 3 holds all four, v0.2 and block v0.3.
        let word = registers(&[(0x50, (2 << 18) | (3 << 27))]);
        assert_eq!(revision(ESP32C6.wafer_version, &word), 2);
        assert_eq!(revision(ESP32C6.blk_version, &word), 3);
        let word = registers(&[(0x50, (15 << 18) | (3 << 22) | (7 << 27) | (3 << 30))]);
        assert_eq!(revision(ESP32C6.wafer_version, &word), 315);
        assert_eq!(revision(ESP32C6.blk_version, &word), 307);

        // H2: wafer version in block 1 word 3, block version in block 2 word 4.
        let word = registers(&[(0x50, (2 << 18) | (1 << 21)), (0x6C, (4 << 2) | (1 << 5))]);
        assert_eq!(revision(ESP32H2.wafer_version, &word), 102);
        assert_eq!(revision(ESP32H2.blk_version, &word), 104);
    }

    #[test]
    fn an_odd_count_means_encrypted_flash() {
        for (count, expected) in [
            (0b000, false),
            (0b001, true),
            (0b011, false),
            (0b111, true),
            (0b100, true),
        ] {
            // Block 0 word 2, bits 18 to 20; the bits around it are set.
            let value = !(0b111 << 18) | (count << 18);
            let values = [(0x34, value)];
            let word = registers(&values);
            assert_eq!(encrypted(&ESP32C6, &word), expected, "{count:03b}");
            assert_eq!(encrypted(&ESP32H2, &word), expected, "{count:03b}");
        }
    }
}

//! The product's flash layout, as far as an update needs to know it.
//!
//! The addresses belong to the product: it writes one [`OtaLayout`] constant
//! that agrees with its partition table. Everything in this crate that
//! touches flash takes the addresses from there, and
//! [`check_partition_table`](crate::writer::check_partition_table) compares
//! them with the table that is really on the chip before anything is written.

use crate::esp_image::{EXPECTED_CHIP_ID, chip_map};

/// Flash the chip can run code from: its MMU's pages of 64 KiB.
const MAPPABLE_FLASH: u64 = match chip_map(EXPECTED_CHIP_ID) {
    Some(map) => map.flash_pages as u64 * 0x1_0000,
    None => panic!("no address map for the selected chip"),
};

/// Flash sector (erase) size.
pub const SECTOR_SIZE: u32 = 4096;

/// Flash word (program) size.
pub const WORD_SIZE: u32 = 4;

/// Address of the ESP-IDF partition table.
pub const PARTITION_TABLE_OFFSET: u32 = 0x0000_8000;

/// Size of the ESP-IDF partition table binary.
pub const PARTITION_TABLE_SIZE: u32 = 0x0000_0C00;

/// Size of one ESP-IDF partition-table entry.
pub const PARTITION_ENTRY_SIZE: usize = 32;

/// Size of `otadata`: two redundant sectors of boot-slot selection entries.
pub const OTADATA_SIZE: u32 = 2 * SECTOR_SIZE;

/// Number of application slots the bootloader alternates between.
pub const OTA_SLOT_COUNT: u8 = 2;

/// Rows of the partition table an [`OtaLayout`] describes.
pub const PARTITION_COUNT: usize = 4;

/// The four partitions of a product with two application slots, in the order
/// of its partition table: `otadata`, `ota_0`, `ota_1` and one data partition
/// for the Zigbee state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Partitions {
    /// Flash size the partition table is made for. The chip may have more.
    pub flash_size: u32,
    /// `otadata` ([`OTADATA_SIZE`] bytes).
    pub otadata_offset: u32,
    /// First application slot.
    pub ota_0_offset: u32,
    /// Second application slot.
    pub ota_1_offset: u32,
    /// Size of each application slot.
    pub ota_slot_size: u32,
    /// Data partition of the product (type `data`, subtype `undefined`). An
    /// update never writes there.
    pub data_offset: u32,
    pub data_size: u32,
    /// Name of the data partition, at most 16 bytes.
    pub data_label: &'static str,
}

/// Checked [`Partitions`]. Build it in a `const`: a layout that cannot work
/// is then a compile error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OtaLayout(Partitions);

impl OtaLayout {
    /// # Panics
    ///
    /// When partitions overlap, are not aligned, reach past the flash, cover
    /// the bootloader or the partition table, or when the chip cannot run an
    /// image from a slot.
    pub const fn new(partitions: Partitions) -> Self {
        let Partitions {
            flash_size,
            otadata_offset,
            ota_0_offset,
            ota_1_offset,
            ota_slot_size,
            data_offset,
            data_size,
            data_label,
        } = partitions;
        // The bound on every size keeps the sums below inside 32 bits.
        assert!(
            flash_size <= 1 << 30
                && otadata_offset < flash_size
                && ota_0_offset < flash_size
                && ota_1_offset < flash_size
                && data_offset < flash_size
                && ota_slot_size <= flash_size
                && data_size <= flash_size,
            "a partition reaches past the flash"
        );
        assert!(
            otadata_offset.is_multiple_of(SECTOR_SIZE)
                && ota_slot_size.is_multiple_of(SECTOR_SIZE)
                && data_offset.is_multiple_of(SECTOR_SIZE)
                && data_size.is_multiple_of(SECTOR_SIZE),
            "partitions must be aligned to flash sectors"
        );
        assert!(
            ota_0_offset.is_multiple_of(0x1_0000) && ota_1_offset.is_multiple_of(0x1_0000),
            "application slots must be aligned to 64 KiB"
        );
        assert!(
            ota_slot_size > 0 && data_size > 0 && data_label.len() <= 16,
            "empty partition or a label longer than 16 bytes"
        );
        assert!(
            PARTITION_TABLE_OFFSET + PARTITION_TABLE_SIZE <= otadata_offset
                && otadata_offset + OTADATA_SIZE <= ota_0_offset
                && ota_0_offset + ota_slot_size <= ota_1_offset
                && ota_1_offset + ota_slot_size <= data_offset
                && data_offset + data_size <= flash_size,
            "partitions overlap or are not in the order otadata, ota_0, ota_1, data"
        );
        assert!(
            (ota_1_offset + ota_slot_size) as u64 <= MAPPABLE_FLASH,
            "the chip cannot map the second slot"
        );
        Self(partitions)
    }

    /// The addresses.
    pub const fn partitions(&self) -> &Partitions {
        &self.0
    }

    /// Size of each application slot.
    pub const fn slot_size(&self) -> u32 {
        self.0.ota_slot_size
    }

    /// Base address of an application slot.
    pub const fn slot_offset(&self, slot: u8) -> u32 {
        match slot {
            0 => self.0.ota_0_offset,
            _ => self.0.ota_1_offset,
        }
    }

    /// The application slot that holds the flash address `address`.
    pub const fn slot_of(&self, address: u32) -> Option<u8> {
        let mut slot = 0;
        while slot < OTA_SLOT_COUNT {
            let base = self.slot_offset(slot);
            if address >= base && address < base + self.0.ota_slot_size {
                return Some(slot);
            }
            slot += 1;
        }
        None
    }

    /// Base address of an `otadata` sector (0 or 1).
    pub const fn otadata_sector_offset(&self, sector: u8) -> u32 {
        self.0.otadata_offset + (sector as u32) * SECTOR_SIZE
    }

    /// Whether `[address, address + len)` may be erased or programmed by an
    /// update.
    ///
    /// Only the two application slots and `otadata` are writable. The
    /// bootloader, the partition table and the product's data must never be
    /// touched, so this is checked on every flash operation instead of
    /// trusting the offset arithmetic above it.
    pub const fn is_writable(&self, address: u32, len: u32) -> bool {
        let Some(end) = address.checked_add(len) else {
            return false;
        };
        if len == 0 {
            return false;
        }
        const fn inside(address: u32, end: u32, start: u32, size: u32) -> bool {
            address >= start && end <= start + size
        }
        inside(address, end, self.0.otadata_offset, OTADATA_SIZE)
            || inside(address, end, self.0.ota_0_offset, self.0.ota_slot_size)
            || inside(address, end, self.0.ota_1_offset, self.0.ota_slot_size)
    }

    /// Row `index` of the ESP-IDF partition table this layout stands for.
    pub fn partition_entry(&self, index: usize) -> [u8; PARTITION_ENTRY_SIZE] {
        let table = &self.0;
        let rows: [(u8, u8, u32, u32, &str); PARTITION_COUNT] = [
            (0x01, 0x00, table.otadata_offset, OTADATA_SIZE, "otadata"),
            (0x00, 0x10, table.ota_0_offset, table.ota_slot_size, "ota_0"),
            (0x00, 0x11, table.ota_1_offset, table.ota_slot_size, "ota_1"),
            (
                0x01,
                0x06,
                table.data_offset,
                table.data_size,
                table.data_label,
            ),
        ];
        let (kind, subtype, offset, size, label) = rows[index];
        let mut entry = [0u8; PARTITION_ENTRY_SIZE];
        entry[..2].copy_from_slice(&[0xAA, 0x50]);
        entry[2] = kind;
        entry[3] = subtype;
        entry[4..8].copy_from_slice(&offset.to_le_bytes());
        entry[8..12].copy_from_slice(&size.to_le_bytes());
        entry[12..12 + label.len()].copy_from_slice(label.as_bytes());
        entry
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A 4 MiB table with two slots of 1,984 KiB.
    pub(crate) static LAYOUT: OtaLayout = OtaLayout::new(TABLE);
    /// A 2 MiB table with two slots of 896 KiB.
    pub(crate) static SMALL_LAYOUT: OtaLayout = OtaLayout::new(Partitions {
        flash_size: 0x20_0000,
        ota_1_offset: 0xF_0000,
        ota_slot_size: 0xE_0000,
        data_offset: 0x1D_0000,
        data_size: 0x3_0000,
        ..TABLE
    });
    const TABLE: Partitions = Partitions {
        flash_size: 0x40_0000,
        otadata_offset: 0x9000,
        ota_0_offset: 0x1_0000,
        ota_1_offset: 0x20_0000,
        ota_slot_size: 0x1F_0000,
        data_offset: 0x3F_0000,
        data_size: 0x1_0000,
        data_label: "zbnv",
    };

    #[test]
    fn slots_and_otadata_sectors_have_the_addresses_of_the_table() {
        assert_eq!(LAYOUT.slot_offset(0), 0x1_0000);
        assert_eq!(LAYOUT.slot_offset(1), 0x20_0000);
        assert_eq!(LAYOUT.otadata_sector_offset(0), 0x9000);
        assert_eq!(LAYOUT.otadata_sector_offset(1), 0xA000);
        for (address, slot) in [
            (0xFFFF, None),
            (0x1_0000, Some(0)),
            (0x1F_FFFF, Some(0)),
            (0x20_0000, Some(1)),
            (0x3E_FFFF, Some(1)),
            (0x3F_0000, None),
        ] {
            assert_eq!(LAYOUT.slot_of(address), slot, "{address:#x}");
        }
        // A gap between the slots belongs to neither.
        let gap = OtaLayout::new(Partitions {
            ota_slot_size: 0x10_0000,
            ..TABLE
        });
        assert_eq!(gap.slot_of(0x11_0000), None);
    }

    #[test]
    fn only_otadata_and_the_app_slots_are_writable() {
        assert!(LAYOUT.is_writable(0x9000, OTADATA_SIZE));
        assert!(LAYOUT.is_writable(0x1_0000, 0x1F_0000));
        assert!(LAYOUT.is_writable(0x20_0000, 0x1F_0000));

        // Bootloader, partition table and the product's data.
        assert!(!LAYOUT.is_writable(0, SECTOR_SIZE));
        assert!(!LAYOUT.is_writable(PARTITION_TABLE_OFFSET, PARTITION_TABLE_SIZE));
        assert!(!LAYOUT.is_writable(0x3F_0000, 0x1_0000));
        assert!(!LAYOUT.is_writable(0x3F_E000, 0x2000));

        // Ranges that start inside a window but run past its end.
        assert!(!LAYOUT.is_writable(0x9000, OTADATA_SIZE + 4));
        assert!(!LAYOUT.is_writable(0x3F_0000 - 4, SECTOR_SIZE));
        assert!(!LAYOUT.is_writable(0x40_0000 - 4, 8));
        assert!(!LAYOUT.is_writable(0x1_0000, 0));
        assert!(!LAYOUT.is_writable(u32::MAX, 4));
    }

    #[test]
    fn partition_entries_have_the_esp_idf_format() {
        // Row `ota_1` of the 4 MiB table as gen_esp32part.py writes it.
        let mut expected = [0u8; PARTITION_ENTRY_SIZE];
        expected[..12].copy_from_slice(&[0xAA, 0x50, 0, 0x11, 0, 0, 0x20, 0, 0, 0, 0x1F, 0]);
        expected[12..17].copy_from_slice(b"ota_1");
        assert_eq!(LAYOUT.partition_entry(2), expected);

        let data = LAYOUT.partition_entry(3);
        assert_eq!(data[2..4], [0x01, 0x06]);
        assert_eq!(data[12..17], *b"zbnv\0");
    }

    /// 16 MiB on the C6, H2 and C5; the S31 maps more than a layout can have.
    #[test]
    fn a_slot_the_chip_cannot_map_is_refused() {
        let far = |ota_1_offset| Partitions {
            flash_size: 0x200_0000,
            ota_1_offset,
            data_offset: 0x1F0_0000,
            ..TABLE
        };
        let _ = OtaLayout::new(far(0x100_0000 - TABLE.ota_slot_size));
        let refused = std::panic::catch_unwind(|| {
            OtaLayout::new(far(0x100_0000 - TABLE.ota_slot_size + 0x1_0000))
        })
        .is_err();
        assert_eq!(refused, !cfg!(feature = "esp32s31"));
    }

    #[test]
    fn a_layout_that_cannot_work_is_refused() {
        let wrong = [
            // otadata over the partition table
            Partitions {
                otadata_offset: 0x8000,
                ..TABLE
            },
            // otadata into the first slot
            Partitions {
                otadata_offset: 0xF000,
                ..TABLE
            },
            // slots overlap
            Partitions {
                ota_1_offset: 0x1F_0000,
                ..TABLE
            },
            // second slot into the data
            Partitions {
                data_offset: 0x3E_0000,
                ..TABLE
            },
            // data past the flash
            Partitions {
                data_size: 0x1_1000,
                ..TABLE
            },
            // a slot the MMU cannot map
            Partitions {
                ota_1_offset: 0x1F_8000,
                ota_slot_size: 0x1E_0000,
                ..TABLE
            },
            // unaligned
            Partitions {
                ota_slot_size: 0x1E_0800,
                ..TABLE
            },
            // sums that would wrap around 32 bits
            Partitions {
                data_offset: 0xFFFF_F000,
                data_size: 0x1000,
                ..TABLE
            },
            Partitions {
                data_label: "seventeen letters",
                ..TABLE
            },
        ];
        for partitions in wrong {
            assert!(
                std::panic::catch_unwind(|| OtaLayout::new(partitions)).is_err(),
                "{partitions:x?}"
            );
        }
    }
}

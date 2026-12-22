//! Memory map of the nRF52840 NCPs (mirrors `link/memory-<board>.x`).
//!
//! Addresses are nRF52840 bus addresses (flash at 0). The NV journals
//! follow the other ZRHP NCPs (spec 8.9: 160 KiB) on the nRF52840's 4 KiB
//! pages and sit directly below whatever the board keeps at the top of
//! flash, so an application update (J-Link, UF2 or DFU) never reaches
//! them:
//!
//! ```text
//! board           application              NV journals          kept above
//! dk              0x00000..0xD8000 (864K)  0xD8000..0x100000   -
//! gtw360          as dk
//! gtw360-mcuboot  0x0C200..0x7EE00 (459K)  0xCD000..0xF5000    ZBOSS NVRAM and settings of the previous firmware 0xF6000..
//! pca10059        0x01000..0xB8000 (732K)  0xB8000..0xE0000    open USB bootloader 0xE0000.., MBR params, settings
//! mdk-dongle      0x01000..0xCC000 (812K)  0xCC000..0xF4000    UF2 bootloader 0xF4000.., MBR params, settings
//! mdk-dongle-open 0x01000..0xB8000 (732K)  0xB8000..0xE0000    open USB bootloader 0xE0000.., MBR params, settings
//! promicro        0x26000..0xC8000 (648K)  0xC8000..0xF0000    guard 0xF0000.., UF2 bootloader 0xF4000..
//! ```
//!
//! `mdk-dongle-open` is the MDK dongle with Makerdiary's Open Bootloader
//! (Nordic's nRF5 SDK open USB bootloader): the PCA10059 map. The UF2 map
//! would put the journals over that bootloader.
//!
//! `gtw360-mcuboot`: behind the MCUboot of devbis/nrf-ncp release
//! 2.9.2-20251110 (its compiled-in flash map: MCUboot `0x0..0xC000`, primary
//! slot `0xC000..0x81000`, secondary `0x81000..0xF6000`, then the ZBOSS
//! NVRAM and settings of that firmware). The application follows the 512-byte
//! image header in the primary slot; the end of its window leaves room for
//! the TLVs, the sector swap-using-move needs and the trailer sector. The
//! journals lie in the secondary slot, which this product never uses for an
//! image, below its last sector: MCUboot reads the trailer there and, without
//! the 16-byte swap magic in it, neither validates nor erases anything in
//! the slot (`loader.c`, `swap_move.c`). An upload over the UART writes the
//! primary slot only.
//!
//! `pca10059`, `mdk-dongle-open`: the open bootloader updates the application in place
//! (`NRF_DFU_SINGLE_BANK_APP_UPDATES`) and erases only the pages the new
//! image occupies; it keeps the 12 KiB below itself as application data.
//! Its bank-0 limit is therefore well above the 732 KiB window, and the
//! journals survive a DFU update. UF2 bootloaders write only the blocks of
//! the UF2 file.

/// nRF52840 main flash.
pub const FLASH_SIZE: u32 = 1024 * 1024;
/// NVMC page (erase unit).
pub const PAGE_SIZE: usize = 4096;

/// One journal: start address, total size (two halves) and the logical
/// sector (half) size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    pub start: u32,
    pub size: usize,
    pub sector: usize,
}

impl Window {
    pub const fn end(&self) -> u32 {
        self.start + self.size as u32
    }
}

const fn below(end: u32, sector: usize) -> Window {
    Window {
        start: end - 2 * sector as u32,
        size: 2 * sector,
        sector,
    }
}

/// First byte of the application (after the MBR, or the MBR + S140).
#[cfg(any(
    feature = "dk",
    all(feature = "gtw360", not(feature = "gtw360-mcuboot"))
))]
pub const APPLICATION_START: u32 = 0;
#[cfg(any(
    feature = "pca10059",
    feature = "mdk-dongle",
    feature = "mdk-dongle-open"
))]
pub const APPLICATION_START: u32 = 0x1000;
#[cfg(feature = "promicro")]
pub const APPLICATION_START: u32 = 0x2_6000;
#[cfg(feature = "gtw360-mcuboot")]
pub const APPLICATION_START: u32 = mcuboot::PRIMARY_START + mcuboot::HEADER_SIZE;

/// The flash map compiled into the MCUboot of devbis/nrf-ncp release
/// 2.9.2-20251110 (read from its image; the partitions in that repository's
/// `mcuboot.overlay` are not what was built).
#[cfg(feature = "gtw360-mcuboot")]
pub mod mcuboot {
    use super::PAGE_SIZE;

    pub const PRIMARY_START: u32 = 0xC000;
    pub const SECONDARY_START: u32 = 0x8_1000;
    pub const SLOT_SIZE: u32 = 0x7_5000;
    /// Image header, padded so that the vector table is aligned.
    pub const HEADER_SIZE: u32 = 0x200;
    /// SHA-256, key hash and ECDSA-P256 signature TLVs (at most 152 bytes).
    pub const TLV_RESERVE: u32 = 0x200;
    /// Largest signed image: the slot without its trailer sector
    /// (`bootutil_max_image_size`) and without the sector that
    /// swap-using-move shifts the image by.
    pub const MAX_SIGNED_IMAGE: u32 = SLOT_SIZE - 2 * PAGE_SIZE as u32;
    /// The secondary slot's trailer sector.
    pub const SECONDARY_TRAILER: u32 = SECONDARY_START + SLOT_SIZE - PAGE_SIZE as u32;
}

/// End of the NV journals: the first byte the board keeps above them.
#[cfg(any(
    feature = "dk",
    all(feature = "gtw360", not(feature = "gtw360-mcuboot"))
))]
pub const NV_END: u32 = FLASH_SIZE;
#[cfg(any(feature = "pca10059", feature = "mdk-dongle-open"))]
pub const NV_END: u32 = 0xE_0000;
#[cfg(feature = "mdk-dongle")]
pub const NV_END: u32 = 0xF_4000;
#[cfg(feature = "promicro")]
pub const NV_END: u32 = 0xF_0000;
#[cfg(feature = "gtw360-mcuboot")]
pub const NV_END: u32 = mcuboot::SECONDARY_TRAILER;

/// NWK/APS reservations, keys and replay floors: 2 x 16 KiB (the full
/// `ncp-capacity` replay snapshot needs 16 KiB sectors).
pub const SECURITY: Window = below(NV_END, 16 * 1024);
/// Trust Center devices (256), streamed snapshots: 2 x 32 KiB.
pub const TRUST_CENTER: Window = below(SECURITY.start, 32 * 1024);
/// 64 children in 1 KiB slots: 2 x 8 KiB.
pub const CHILDREN: Window = below(TRUST_CENTER.start, 8 * 1024);
/// GP combo (Proxy 8 + Sink 16): 2 x 8 KiB.
pub const GREEN_POWER: Window = below(CHILDREN.start, 8 * 1024);
/// APS bindings, groups and application keys: 2 x 8 KiB.
pub const APS_TABLES: Window = below(GREEN_POWER.start, 8 * 1024);
/// Identity and settings (reserved, not used yet): 2 x 8 KiB.
pub const IDENTITY: Window = below(APS_TABLES.start, 8 * 1024);

/// Start of the NV journals = end of the application window.
pub const NV_START: u32 = IDENTITY.start;
/// Total NV size.
pub const NV_SIZE: usize = (NV_END - NV_START) as usize;
#[cfg(not(feature = "gtw360-mcuboot"))]
pub const APPLICATION_END: u32 = NV_START;
#[cfg(feature = "gtw360-mcuboot")]
pub const APPLICATION_END: u32 =
    mcuboot::PRIMARY_START + mcuboot::MAX_SIGNED_IMAGE - mcuboot::TLV_RESERVE;
/// Largest application image.
pub const APPLICATION_SIZE: u32 = APPLICATION_END - APPLICATION_START;

const _: () = {
    assert!(NV_SIZE == 160 * 1024);
    assert!(NV_END <= FLASH_SIZE);
    assert!((NV_START as usize).is_multiple_of(PAGE_SIZE));
    assert!((NV_END as usize).is_multiple_of(PAGE_SIZE));
    // Behind MCUboot the image header takes the start of the page.
    assert!(
        cfg!(feature = "gtw360-mcuboot") || (APPLICATION_START as usize).is_multiple_of(PAGE_SIZE)
    );
    assert!(SECURITY.sector.is_multiple_of(PAGE_SIZE));
    assert!(TRUST_CENTER.sector.is_multiple_of(PAGE_SIZE));
    assert!(CHILDREN.sector.is_multiple_of(PAGE_SIZE));
};

// link/memory-<board>.x
#[cfg(any(
    feature = "dk",
    all(feature = "gtw360", not(feature = "gtw360-mcuboot"))
))]
const _: () = assert!(NV_START == 0xD_8000 && SECURITY.start == 0xF_8000);
#[cfg(any(feature = "pca10059", feature = "mdk-dongle-open"))]
const _: () = assert!(NV_START == 0xB_8000 && SECURITY.start == 0xD_8000);
#[cfg(feature = "mdk-dongle")]
const _: () = assert!(NV_START == 0xC_C000 && SECURITY.start == 0xE_C000);
#[cfg(feature = "promicro")]
const _: () = assert!(NV_START == 0xC_8000 && SECURITY.start == 0xE_8000);
#[cfg(feature = "gtw360-mcuboot")]
const _: () = {
    assert!(NV_START == 0xC_D000 && SECURITY.start == 0xE_D000 && NV_END == 0xF_5000);
    assert!(APPLICATION_START == 0xC200 && APPLICATION_END == 0x7_EE00);
    // Inside the secondary slot, clear of its trailer sector and of the
    // primary slot.
    assert!(NV_START >= mcuboot::SECONDARY_START);
    assert!(APPLICATION_END < mcuboot::SECONDARY_START);
    // VTOR: 64 vectors, 256-byte alignment.
    assert!(APPLICATION_START.is_multiple_of(256));
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn windows_tile_the_nv_region_without_overlap() {
        let order = [
            IDENTITY,
            APS_TABLES,
            GREEN_POWER,
            CHILDREN,
            TRUST_CENTER,
            SECURITY,
        ];
        let mut at = NV_START;
        for w in order {
            assert_eq!(w.start, at);
            assert!((w.start as usize).is_multiple_of(PAGE_SIZE));
            assert_eq!(w.size, 2 * w.sector);
            at = w.end();
        }
        assert_eq!(at, NV_END);
    }

    #[test]
    fn application_window_leaves_the_kept_regions_alone() {
        const { assert!(APPLICATION_START < APPLICATION_END) };
        // At least 640 KiB for the image on every board but in the MCUboot
        // slot.
        #[cfg(not(feature = "gtw360-mcuboot"))]
        const {
            assert!(APPLICATION_SIZE >= 640 * 1024)
        };
        // The open bootloader's bank-0 limit: below the 12 KiB application
        // data area under the bootloader.
        #[cfg(any(feature = "pca10059", feature = "mdk-dongle-open"))]
        const {
            assert!(APPLICATION_END <= 0xE_0000 - 12 * 1024)
        };
    }
}

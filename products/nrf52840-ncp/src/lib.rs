//! zigbee-rs ZRHP network co-processor products for nRF52840 boards: a
//! zigbee-rs coordinator, Trust Center and Green Power combo speaking ZRHP
//! v1 (`docs/book/src/advanced/host-protocol.md`) to a host.
//!
//! Boards (feature, exactly one) and their host transport:
//!
//! | Feature | Board | Transport | Bootloader kept | Image |
//! |---|---|---|---|---|
//! | `dk` | nRF52840 DK (PCA10056) | UARTE0 on the J-Link VCOM, or USB CDC-ACM on "nRF USB" | none (J-Link) | `.hex` |
//! | `gtw360` | Geniatech GTW360 gateway | UARTE0 to its i.MX6ULL, 115200 baud | none (SWD) | `.hex` |
//! | `gtw360-mcuboot` | the same, behind devbis/nrf-ncp's MCUboot | as `gtw360` | MCUboot at `0x0..0xC000` | signed `.bin` (UART) |
//! | `pca10059` | Nordic nRF52840 Dongle | USB CDC-ACM | nRF5 SDK open USB bootloader at `0xE0000` | DFU `.zip` |
//! | `mdk-dongle` | Makerdiary nRF52840 MDK USB Dongle | USB CDC-ACM | UF2 bootloader at `0xF4000` | `.uf2` |
//! | `promicro` | nice!nano-compatible ProMicro / SuperMini | USB CDC-ACM | Adafruit UF2 at `0xF4000`, S140 below `0x26000` | `.uf2` |
//!
//! This crate owns what is product-specific:
//!
//! * identity ([`MANUFACTURER`], [`MODEL`], [`CHIP`], [`ROLE_TAG`]);
//! * the memory map ([`layout`], `link/memory-<board>.x`): the NV journals
//!   sit directly below the resident bootloader (or at the top of flash on
//!   the DK and the GTW360), outside every application image;
//! * the journals and their opening policy ([`stores`]) over a bounded NVMC
//!   window driver with partial page erase (`flash`), so interrupts (radio
//!   Imm-Ack, UART DMA) keep running while a journal page is erased;
//! * the host transports and their policy ([`transport`]): the UARTE0
//!   EasyDMA receive ring (`uarte`) and USB CDC-ACM (`usb`);
//! * transmit power ([`platform`]), the fatal-fault record ([`fatal`]), the
//!   reset reason ([`reset`]), the watchdog and the bootloader entry
//!   (`system`);
//! * the NCP status light on the PCA10059's LEDs (`status_led`).
//!
//! The coordinator stack, the ZRHP protocol and the NCP dispatch live in
//! the shared crates; the composition root is `examples/nrf52840-ncp`.

#![cfg_attr(not(test), no_std)]

/// Board variants enabled (exactly one).
const BOARD_VARIANTS: usize = cfg!(feature = "dk") as usize
    + cfg!(feature = "gtw360") as usize
    + cfg!(feature = "pca10059") as usize
    + cfg!(feature = "mdk-dongle") as usize
    + cfg!(feature = "mdk-dongle-open") as usize
    + cfg!(feature = "promicro") as usize;
const _: () = assert!(
    BOARD_VARIANTS == 1,
    "nrf52840-ncp-product: enable exactly one board variant (`dk`, `gtw360`, `pca10059`, \
     `mdk-dongle`, `mdk-dongle-open` or `promicro`)"
);
#[cfg(all(feature = "transport-uart", feature = "transport-usb"))]
compile_error!("nrf52840-ncp-product: enable exactly one host transport");
#[cfg(not(any(feature = "transport-uart", feature = "transport-usb")))]
compile_error!(
    "nrf52840-ncp-product: enable a host transport (`transport-uart` or `transport-usb`)"
);
#[cfg(all(
    feature = "transport-uart",
    not(any(feature = "dk", feature = "gtw360"))
))]
compile_error!(
    "nrf52840-ncp-product: only the DK (J-Link VCOM) and the GTW360 wire a UART to their host"
);
#[cfg(all(feature = "transport-usb", feature = "gtw360"))]
compile_error!("nrf52840-ncp-product: the GTW360's host link is its UART");
#[cfg(all(feature = "fem-bench-power", feature = "gtw360"))]
compile_error!("nrf52840-ncp-product: `fem-bench-power` is for the DK on a cable or a dummy load");
#[cfg(all(feature = "fem-at2401c", not(any(feature = "dk", feature = "gtw360"))))]
compile_error!("nrf52840-ncp-product: the AT2401C is described for the DK and the GTW360 only");

pub mod fatal;
#[cfg(target_os = "none")]
pub mod flash;
pub mod layout;
#[cfg(all(target_os = "none", feature = "gtw360-mcuboot"))]
pub mod mcuboot;
pub mod platform;
pub mod reset;
#[cfg(target_os = "none")]
pub mod status_led;
pub mod stores;
#[cfg(target_os = "none")]
pub mod system;
pub mod transport;
#[cfg(all(target_os = "none", feature = "transport-uart"))]
pub mod uarte;
#[cfg(all(target_os = "none", feature = "transport-usb"))]
pub mod usb;

#[cfg(all(target_os = "none", feature = "dk"))]
pub use nrf52840_dk as board;
#[cfg(all(target_os = "none", feature = "gtw360"))]
pub use nrf52840_gtw360 as board;
#[cfg(all(
    target_os = "none",
    any(feature = "mdk-dongle", feature = "mdk-dongle-open")
))]
pub use nrf52840_mdk_usb_dongle as board;
#[cfg(all(target_os = "none", feature = "pca10059"))]
pub use nrf52840_pca10059 as board;
#[cfg(all(target_os = "none", feature = "promicro"))]
pub use nrf52840_promicro as board;

pub const MANUFACTURER: &str = "Zigbee-RS";
/// Basic `ModelIdentifier` of the coordinator.
#[cfg(feature = "dk")]
pub const MODEL: &str = "nRF52840-DK-NCP";
#[cfg(feature = "gtw360")]
pub const MODEL: &str = "nRF52840-GTW360-NCP";
#[cfg(feature = "pca10059")]
pub const MODEL: &str = "nRF52840-Dongle-NCP";
#[cfg(any(feature = "mdk-dongle", feature = "mdk-dongle-open"))]
pub const MODEL: &str = "nRF52840-MDK-Dongle-NCP";
#[cfg(feature = "promicro")]
pub const MODEL: &str = "nRF52840-ProMicro-NCP";
/// `SYS_GET_INFO.board`.
#[cfg(feature = "dk")]
pub const BOARD_NAME: &str = "nRF52840 DK (PCA10056)";
#[cfg(feature = "gtw360")]
pub const BOARD_NAME: &str = "Geniatech GTW360 (nRF52840)";
#[cfg(feature = "pca10059")]
pub const BOARD_NAME: &str = "nRF52840 Dongle (PCA10059)";
#[cfg(feature = "mdk-dongle")]
pub const BOARD_NAME: &str = "Makerdiary nRF52840 MDK Dongle";
#[cfg(feature = "mdk-dongle-open")]
pub const BOARD_NAME: &str = "Makerdiary MDK Dongle (Open BL)";
#[cfg(feature = "promicro")]
pub const BOARD_NAME: &str = "nRF52840 ProMicro (UF2)";
/// `SYS_GET_INFO.product`.
pub const PRODUCT_NAME: &str = "zigbee-rs-ncp";
/// `SYS_NEGOTIATE.chip` (spec 7.1): 3 = nRF52840.
pub const CHIP: u8 = 3;
/// Security-journal role tag of the coordinator NCP (same as the ESP,
/// CC26x2 and EFR32MG24 NCPs).
pub const ROLE_TAG: u16 = 0x5203;
/// USB identity of the CDC-ACM host port: the pid.codes test VID/PID
/// pair (as the WB55 dongle). Hosts find a ZRHP NCP by probing the port
/// (spec 12.2), not by VID/PID.
pub const USB_VID: u16 = 0x1209;
pub const USB_PID: u16 = 0x0001;

/// Coordinator lifecycle policy: 2 ms receive slices so the host link is
/// serviced at least every ~2 ms (ZRHP `ack_delay` 1 ms, spec 5.8); while
/// the network is idle the stack's time-driven maintenance runs every
/// 250 ms instead of after every slice (`router_app` `idle-maintenance`).
pub static POLICY: router_app::RouterPolicy = router_app::RouterPolicy {
    max_receive_slice_us: 2_000,
    join_retry_initial_ms: 5_000,
    join_retry_max_ms: 60_000,
    secure_rejoin_failure_limit: 0,
    idle_maintenance_ms: 250,
};

/// `SYS_GET_INFO.build_id`: the first 8 bytes of the source commit, which
/// the release workflow passes as `ZRHP_BUILD_ID` (16 hex digits); zero in
/// other builds.
pub const BUILD_ID: [u8; 8] = match option_env!("ZRHP_BUILD_ID") {
    Some(hex) => parse_build_id(hex.as_bytes()),
    None => [0; 8],
};

/// Identity record kept in every image (`.rodata.zrhp_image_info`), so
/// the release tooling (`tools/ncp-release/nrf_release.py`) can check an
/// image's firmware version, build ID and board before packaging it.
#[repr(C)]
pub struct ImageInfo {
    /// [`IMAGE_INFO_MAGIC`].
    pub magic: [u8; 8],
    pub build_id: [u8; 8],
    /// `CARGO_PKG_VERSION`, NUL padded.
    pub version: [u8; 24],
    /// Release board ID (`dk`, `dk-usb`, `gtw360`, `gtw360-mcuboot`, `pca10059`, `mdk-dongle`,
    /// `mdk-dongle-open`, `promicro`), NUL padded.
    pub board: [u8; 16],
}

pub const IMAGE_INFO_MAGIC: [u8; 8] = *b"ZRHPNRF1";

impl ImageInfo {
    pub const fn new(version: &str, board: &str) -> Self {
        Self {
            magic: IMAGE_INFO_MAGIC,
            build_id: BUILD_ID,
            version: padded(version.as_bytes()),
            board: padded(board.as_bytes()),
        }
    }
}

const fn padded<const N: usize>(text: &[u8]) -> [u8; N] {
    assert!(text.len() < N, "image info field too long");
    let mut out = [0; N];
    let mut i = 0;
    while i < text.len() {
        out[i] = text[i];
        i += 1;
    }
    out
}

const _: () = assert!(core::mem::size_of::<ImageInfo>() == 56);

const fn parse_build_id(hex: &[u8]) -> [u8; 8] {
    const fn nibble(c: u8) -> u8 {
        match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            b'A'..=b'F' => c - b'A' + 10,
            _ => panic!("ZRHP_BUILD_ID: not a hex digit"),
        }
    }
    assert!(hex.len() == 16, "ZRHP_BUILD_ID: expected 16 hex digits");
    let mut id = [0; 8];
    let mut i = 0;
    while i < 8 {
        id[i] = (nibble(hex[2 * i]) << 4) | nibble(hex[2 * i + 1]);
        i += 1;
    }
    id
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_strings_fit_zrhp_fields() {
        assert!(MODEL.len() <= 32 && BOARD_NAME.len() <= 32 && PRODUCT_NAME.len() <= 32);
        assert_eq!(ROLE_TAG, 0x5203);
        assert_eq!(CHIP, 3);
    }

    #[test]
    fn image_info_layout() {
        let info = ImageInfo::new("0.1.6-rc.1", "dk-usb");
        assert_eq!(&info.magic, b"ZRHPNRF1");
        assert_eq!(&info.version[..10], b"0.1.6-rc.1");
        assert_eq!(info.version[10], 0);
        assert_eq!(&info.board[..6], b"dk-usb");
    }

    #[test]
    fn build_id_parses_sixteen_hex_digits() {
        assert_eq!(
            parse_build_id(b"0123456789abcdef"),
            [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]
        );
    }
}

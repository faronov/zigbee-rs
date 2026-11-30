//! BSP for CC2652P / CC2652P7 Zigbee radios behind a UART bridge: USB
//! dongles and the radio module of ESP32 gateways.
//!
//! **`zbdongle-p`** — Sonoff ZBDongle-P (ITead "Zigbee 3.0 USB Dongle
//! Plus"): CC2652P1F (7x7 mm RGZ, 352 KiB flash, 80 KiB SRAM, +20 dBm PA)
//! behind a CP2102 USB-UART bridge. Identified on the lab unit over the ROM
//! bootloader (FCFG1 wafer 0xBB41, `USER_ID.PA` = 1, 44 x 8 KiB flash,
//! EUI-64 00:12:4B:00:20:CD:1D:7D) and from its shipped CCFG.
//!
//! **`cc2652p7-dongle`** — a CC2652P7 dongle wired the same way (UART0 on
//! DIO12/DIO13, backdoor DIO15, LAUNCHXL-CC1352P-2-style RF path). No such
//! unit has been inspected: this variant is build-only.
//!
//! **`rf-bm-2652p4i`** — the radio of HamGeek HMG-01 Plus (PCB "HMG01 PLUS
//! CC2652P7 V1.5"), ZigStar UZG-01 v0.2+ and similar ESP32 gateways: an
//! RF-star RF-BM-2652P4I module (CC2652P7, 704 KiB flash, 144 KiB SRAM,
//! 48 MHz and 32.768 kHz crystals, +20 dBm PA, u.FL antenna) whose UART
//! and boot lines go to an ESP32 (and, through an analog mux, to a CH340C
//! on USB-C). No unit has been inspected: this variant is build- and
//! host-tested only. Sources:
//!
//! - RF-star "RF-BM-2652P4 / RF-BM-2652P4I Hardware Datasheet" V1.0: pads
//!   DIO5..DIO27 only (pad 8 DIO12, pad 9 DIO13, pad 16 DIO15); DIO28 and
//!   DIO29 drive the on-module RF switch, "+5..+20 dBm: DIO28 = 0, DIO29 =
//!   1; < 5 dBm: DIO28 = 1, DIO29 = 0"; max +20 dBm.
//! - ESP32 side (XZG `src/const/hw.cpp`, board "HG POE Plus" = UZG-01 =
//!   Zigbee config 0; ZigStar `uzg-firmware` `config.h`): ESP32 TX GPIO4 ->
//!   radio RX, radio TX -> ESP32 RX GPIO36, radio RESET_N <- GPIO16, BSL
//!   <- GPIO32 (driven low with RESET to enter the ROM bootloader), UART
//!   mux select GPIO33, 115 200 baud. A teardown of an earlier HMG-01 Plus
//!   (xyzroe/XZG#50) traced GPIO32 to DIO15 and the mux to DIO12/DIO13.
//! - Every community image for these gateways keeps the ROM bootloader on
//!   DIO15 active low (Koenkk `CC1352P7_*`; the ZigStar firmware refuses
//!   uploads without it).
//!
//! The CCFG is the one of the dongles, byte-identical to the CCFG of the
//! community RF-BM-2652P4I build for these gateways (XZG
//! `CC1352P7_coordinator_20240710_20dbm_20240909`, made from the module
//! schematic: DC/DC on, factory HFXO cap trim, VDDR boost for the +20 dBm
//! PA). Koenkk's `CC1352P7` image (the `LP_CC1352P7_4` LaunchPad build)
//! differs: DC/DC off, HFXO cap-array delta 0xC1, no VDDR boost. Which one
//! a given gateway ships with is not known; both run on the module.
//!
//! ZBDongle-P wiring (the RF-BM-2652P4I gateways: see above):
//!
//! | signal | DIO | evidence |
//! |---|---|---|
//! | UART0 RX (from host) | 12 | ROM bootloader and Z-Stack MT answered through the CP2102 (the ROM BSL serial pins are fixed at DIO12/13) |
//! | UART0 TX (to host) | 13 | same |
//! | ROM BSL backdoor | 15, active low | shipped CCFG `BL_CONFIG` = `0xC5FE0FC5` |
//! | RESET / backdoor control | CP2102 DTR/RTS | measured: (DTR=0, RTS=1) holds RESET, (DTR=1, RTS=0) pulls DIO15 low |
//! | 32.768 kHz crystal | — | shipped CCFG `SCLK_LF_OPTION` = XOSC_LF; not running on some V1.3 units (the images fall back to RCOSC_LF at boot, `cc26x2_hal::setup::start_lf_clock`) |
//! | RF switch, +20 dBm PA path | 29 (high = PA) | Koenkk Z-Stack adapter table ("RF switch DIO_29: 20dBm PA"); the shipped image is the LAUNCHXL-CC1352P-2 build, which drives it low for receive and the standard PA |
//!
//! The RF switch line is driven by [`BoardRadio`]: low for receive and the
//! standard PA, RF core high-PA enable (RFC_GPO3) when the +20 dBm PA is
//! selected. Left floating (the first bring-up images) the switch state is
//! undefined.
//!
//! The same table lists optional UART flow control (DIO18 RTS, DIO19 CTS,
//! through an on-board DIP switch); it is not verified on the lab unit and
//! not used — the CP2102's RTS/DTR also drive RESET and the backdoor. No LED
//! or button is wired to the CC2652P that this crate can confirm, so none is
//! exposed. The product owns the memory
//! layout and persistence; this crate exposes fitted resources only.

#![no_std]

#[cfg(any(
    all(feature = "zbdongle-p", feature = "cc2652p7-dongle"),
    all(feature = "zbdongle-p", feature = "rf-bm-2652p4i"),
    all(feature = "cc2652p7-dongle", feature = "rf-bm-2652p4i"),
))]
compile_error!("cc26x2-dongle: enable exactly one board variant");
#[cfg(not(any(
    feature = "zbdongle-p",
    feature = "cc2652p7-dongle",
    feature = "rf-bm-2652p4i"
)))]
compile_error!(
    "cc26x2-dongle: enable one board variant (zbdongle-p, cc2652p7-dongle or rf-bm-2652p4i)"
);

pub use cc26x2_hal;
use cc26x2_hal::ccfg::{Backdoor, Ccfg, LfClock};
use cc26x2_hal::gpio::RfControlPin;
use cc26x2_hal::rf::settings::HighPaTables;
use cc26x2_hal::rf::{FrontEnd, RfSwitch};
use cc26x2_hal::uart::{Uart0, Uart0Pins, UartError};
use core::sync::atomic::{AtomicBool, Ordering};

#[cfg(feature = "zbdongle-p")]
pub const BOARD_NAME: &str = "Sonoff ZBDongle-P";
#[cfg(feature = "cc2652p7-dongle")]
pub const BOARD_NAME: &str = "CC2652P7 USB dongle";
#[cfg(feature = "rf-bm-2652p4i")]
pub const BOARD_NAME: &str = "RF-BM-2652P4I gateway radio";

pub const MCU_PART: &str = cc26x2_hal::chip::PART;

pub const UART_RX_DIO: u8 = 12;
pub const UART_TX_DIO: u8 = 13;
/// ROM bootloader backdoor (active low).
pub const BSL_BACKDOOR_DIO: u8 = 15;

/// RF front-end switch: line selecting the +20 dBm PA output. On the
/// ZBDongle-P only DIO29 is wired (Koenkk Z-Stack adapter table: "RF switch
/// DIO_29: 20dBm PA"; the dongle runs the LAUNCHXL-CC1352P-2 image, which
/// drives it low for the standard PA and receive). Left floating, the
/// switch state is undefined.
#[cfg(feature = "zbdongle-p")]
pub const RF_HIGH_PA_DIO: Option<u8> = Some(29);
/// RF front-end switch: line selecting the 2.4 GHz standard path.
#[cfg(feature = "zbdongle-p")]
pub const RF_24GHZ_DIO: Option<u8> = None;
/// Assumed RF-STAR RF-BM-2652P4I / LaunchPad wiring (DIO28 2.4 GHz,
/// DIO29 +20 dBm PA); not confirmed on hardware.
#[cfg(feature = "cc2652p7-dongle")]
pub const RF_HIGH_PA_DIO: Option<u8> = Some(29);
/// See [`RF_HIGH_PA_DIO`].
#[cfg(feature = "cc2652p7-dongle")]
pub const RF_24GHZ_DIO: Option<u8> = Some(28);
/// RF-BM-2652P4I on-module RF switch (datasheet §3.3): DIO29 high selects
/// the +20 dBm PA output, DIO28 high the standard 2.4 GHz path.
#[cfg(feature = "rf-bm-2652p4i")]
pub const RF_HIGH_PA_DIO: Option<u8> = Some(29);
/// See [`RF_HIGH_PA_DIO`].
#[cfg(feature = "rf-bm-2652p4i")]
pub const RF_24GHZ_DIO: Option<u8> = Some(28);

/// The +20 dBm PA settings of the board's RF design. The ZBDongle-P and the
/// generic CC2652P7 dongle keep the LAUNCHXL-CC1352P-2 20 dBm setting
/// (14..20 dBm) they were built with. The RF-BM-2652P4I gets both settings
/// TI characterizes for a +20 dBm output matched for 2.4 GHz on the
/// CC2652P7 (`LP-CC1352P7-4_10dBm` 6..10 dBm, `LP-CC1352P7-2_20dBm`
/// 14..20 dBm): Koenkk's image for it uses the first, the community
/// "20 dBm" build both tables (with the 10 dBm override list).
#[cfg(not(feature = "rf-bm-2652p4i"))]
pub const HIGH_PA_TABLES: HighPaTables = HighPaTables::Max20;
#[cfg(feature = "rf-bm-2652p4i")]
pub const HIGH_PA_TABLES: HighPaTables = HighPaTables::Max10And20;
const _: () = assert!(HIGH_PA_TABLES.supported());
/// Default host/log rate: the rate the shipped Z-Stack and the ROM
/// bootloader tooling use on this dongle (and the ESP32 bridges' default on
/// the RF-BM-2652P4I gateways).
pub const UART_BAUD: u32 = 115_200;

/// The board's physical CCFG options: 32.768 kHz crystal and the serial
/// ROM bootloader on DIO15 active low. Identical to the shipped CCFG of the
/// inspected ZBDongle-P (`cc26x2_hal::ccfg` test).
pub const CCFG: Ccfg = Ccfg::ti_default()
    .lf_clock(LfClock::Crystal)
    .rom_bootloader(Backdoor {
        pin: BSL_BACKDOOR_DIO,
        active_high: false,
    });

const _: () = assert!(CCFG.check_recoverable().is_ok());

static TAKEN: AtomicBool = AtomicBool::new(false);

/// Complete singleton resource set.
pub struct BoardResources {
    pub host_uart: HostUartToken,
    /// RF core and its front-end switch (needs XOSC_HF:
    /// `cc26x2_hal::setup::start_xosc_hf`).
    pub radio: BoardRadio,
    pub rtc: cc26x2_hal::aon_rtc::RtcToken,
    pub trng: cc26x2_hal::trng::TrngToken,
    /// CRYPTO engine (AES-128).
    pub crypto: cc26x2_hal::crypto::CryptoToken,
    /// Raw internal flash; the product bounds it to its partitions.
    pub flash: cc26x2_hal::flash::Flash,
}

/// The RF core with this board's front-end switch lines.
pub struct BoardRadio {
    token: cc26x2_hal::rf::RadioToken,
    rf_switch: cc26x2_hal::rf::RfSwitch,
}

impl BoardRadio {
    /// Power up the radio at `tx_power_dbm` with the switch set for the
    /// selected PA and the board's +20 dBm PA settings.
    pub fn init(
        self,
        tx_power_dbm: i8,
    ) -> Result<cc26x2_hal::rf::Radio, cc26x2_hal::rf::RadioError> {
        self.token.init_with_front_end(
            tx_power_dbm,
            FrontEnd {
                switch: self.rf_switch,
                high_pa: HIGH_PA_TABLES,
            },
        )
    }
}

/// UART0 on DIO12/DIO13 (unopened).
pub struct HostUartToken {
    token: cc26x2_hal::uart::Uart0Token,
    pins: Uart0Pins,
}

impl HostUartToken {
    /// Open 8N1 at `baud` without flow control.
    pub fn open(self, baud: u32) -> Result<Uart0, UartError> {
        Uart0::new(self.token, self.pins, baud)
    }
}

impl BoardResources {
    /// Acquire all board resources once.
    pub fn take() -> Option<Self> {
        if TAKEN.swap(true, Ordering::AcqRel) {
            return None;
        }
        let cc26x2_hal::Peripherals {
            mut pins,
            uart0,
            rtc,
            trng,
            crypto,
            flash,
            radio,
        } = cc26x2_hal::Peripherals::take()?;
        let tx = pins.dio(UART_TX_DIO)?;
        let rx = pins.dio(UART_RX_DIO)?;
        let mut switch_pin = |dio: Option<u8>| match dio {
            Some(n) => pins.dio(n).map(|d| Some(RfControlPin::new(d))),
            None => Some(None),
        };
        let rf_switch = RfSwitch {
            high_pa: switch_pin(RF_HIGH_PA_DIO)?,
            path_24ghz: switch_pin(RF_24GHZ_DIO)?,
        };
        Some(Self {
            host_uart: HostUartToken {
                token: uart0,
                pins: Uart0Pins {
                    tx,
                    rx: Some(rx),
                    flow: None,
                },
            },
            radio: BoardRadio {
                token: radio,
                rf_switch,
            },
            rtc,
            trng,
            crypto,
            flash,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The CCFG of the community RF-BM-2652P4I build for the HMG-01 Plus /
    /// UZG-01 (XZG `CC1352P7_coordinator_20240710_20dbm_20240909.bin`,
    /// SHA-256 88f9bd32…cb8f1839f, words at 0xAFFA8). Koenkk's
    /// `CC1352P7_coordinator_20250321` differs in MODE_CONF_1 (0xFF800010)
    /// and MODE_CONF (0xFFB9C1FF: DC/DC off, cap-array delta 0xC1).
    const RF_BM_2652P4I_COMMUNITY_20DBM: [u32; 22] = [
        0x0180_0000,
        0xFFC0_0010,
        0x0058_FFFD,
        0xF1BB_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xC5FE_0FC5,
        0xFFFF_FFFF,
        0xFFFF_FF00,
        0xFFC5_C500,
        0xFF00_0000,
        0x0000_0000,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
        0xFFFF_FFFF,
    ];

    #[test]
    fn ccfg_keeps_the_dio15_bootloader_and_matches_the_community_p4i_build() {
        assert_eq!(CCFG.check_recoverable(), Ok(()));
        assert_eq!(
            CCFG.bootloader_backdoor(),
            Some(cc26x2_hal::ccfg::Backdoor {
                pin: BSL_BACKDOOR_DIO,
                active_high: false
            })
        );
        assert_eq!(CCFG.words(), RF_BM_2652P4I_COMMUNITY_20DBM);
    }

    #[test]
    fn rf_switch_and_pa_settings() {
        assert_eq!(RF_HIGH_PA_DIO, Some(29));
        #[cfg(feature = "rf-bm-2652p4i")]
        assert_eq!(RF_24GHZ_DIO, Some(28));
        assert_eq!((UART_RX_DIO, UART_TX_DIO, BSL_BACKDOOR_DIO), (12, 13, 15));
        #[cfg(feature = "rf-bm-2652p4i")]
        assert_eq!(
            cc26x2_hal::rf::settings::range(HIGH_PA_TABLES),
            (-20, 20),
            "both +20 dBm PA settings"
        );
        #[cfg(not(feature = "rf-bm-2652p4i"))]
        assert_eq!(HIGH_PA_TABLES, HighPaTables::Max20);
        assert!(BOARD_NAME.len() <= 32);
    }
}

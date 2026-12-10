//! Espressif Thread Border Router / Zigbee Gateway board, ESP32-H2 side,
//! and the SONOFF ZBBridge-PR2, whose H2 is wired the same way except for
//! its flow-control lines.
//!
//! The board's ESP32-H2-MINI-1 (2 MB `-H2S` or 4 MB `-H4S` flash) is wired
//! to the ESP32-S3 host (schematic v1.3, "Interface" sheet). This crate
//! states the physical wiring and builds the host UART on it; baud-rate policy, the protocol and which
//! transport an image uses are product decisions.
//!
//! | Signal | ESP32-S3 | ESP32-H2 |
//! |---|---|---|
//! | host → H2 (U0RXD) | GPIO18 | GPIO23 |
//! | H2 → host (U0TXD) | GPIO17 | GPIO24 |
//! | H2 RTS → S3 CTS (reserved 0 Ω R19) | GPIO5 | GPIO4 |
//! | S3 RTS → H2 CTS (reserved 0 Ω R20) | GPIO4 | GPIO5 |
//! | PTA request / grant / priority / tx_line | 12 / 13 / 10 / 11 | 0 / 1 / 2 / 3 |
//! | RCP RESET / BOOT (host-driven) | 7 / 8 | EN / GPIO9 |
//!
//! RTS/CTS run over the schematic's "Reserved" 0 Ω links R19/R20 (feature
//! `rtscts-reserved-lines`, the Thread BR profile's default since ZRHP
//! decision N10). They are fitted on the hwlab board (verified both ways,
//! 2026-11-19); H2 GPIO4/5 (MTCK/MTDI) are then UART pins, not pad JTAG
//! (USB-JTAG stays). The H2's CTS input has a pull-down, so a host that
//! does not drive its RTS never blocks the H2's transmitter.
//!
//! **SONOFF ZBBridge-PR2** (feature `zbbridge-pr2`): the same H2 UART0
//! (GPIO24/23), EN, GPIO9 strap and PTA lines; the S3 side has its UART
//! pins swapped (TX GPIO17, RX GPIO18), which the H2 does not see. It has
//! no R19/R20 links (H2 GPIO4/5 reach no S3 pad); its two spare S3 ↔ H2
//! lines carry RTS/CTS instead (ZRHP decision N11):
//!
//! | Signal | ESP32-S3 | ESP32-H2 |
//! |---|---|---|
//! | H2 RTS → S3 CTS | GPIO16 | GPIO11 |
//! | S3 RTS → H2 CTS | GPIO15 | GPIO12 |
//!
//! H2 GPIO11 (VDDPST1, analog function ZCD1) and GPIO12 (VDDA_PMU/VBAT
//! domain) are no strapping pins (ESP32-H2 datasheet v1.3, chapter 3: GPIO8,
//! GPIO9, GPIO25), no flash or USB pins (GPIO26/27) and have no pull at
//! reset; both are routed through the GPIO matrix. The ROM loader leaves
//! them floating, so the S3's CTS input has a pull-down too.

#![cfg_attr(not(test), no_std)]

#[cfg(all(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
compile_error!("one board: rtscts-reserved-lines (Thread BR) or zbbridge-pr2");

/// The host UART has RTS/CTS wired (either board's lines).
pub const RTS_CTS_WIRED: bool = cfg!(any(
    feature = "rtscts-reserved-lines",
    feature = "zbbridge-pr2"
));

/// UART wiring as fitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HostUartWiring {
    /// UART instance of the Zigbee chip.
    pub uart: u8,
    pub tx_gpio: u8,
    pub rx_gpio: u8,
    /// `Some` only when both RTS and CTS are wired.
    pub rts_cts_gpio: Option<(u8, u8)>,
}

/// PTA (external 802.15.4/Wi-Fi coexistence) lines of the Zigbee chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PtaWiring {
    pub request_gpio: u8,
    pub grant_gpio: u8,
    pub priority_gpio: u8,
    pub tx_line_gpio: u8,
}

/// Thread BR board, H2 side (and the ZBBridge-PR2's with `zbbridge-pr2`).
pub const THREAD_BR_H2_UART: HostUartWiring = HostUartWiring {
    uart: 0,
    tx_gpio: 24,
    rx_gpio: 23,
    rts_cts_gpio: if cfg!(feature = "rtscts-reserved-lines") {
        Some(RESERVED_LINES_RTS_CTS)
    } else if cfg!(feature = "zbbridge-pr2") {
        Some(ZBBRIDGE_PR2_RTS_CTS)
    } else {
        None
    },
};

/// Thread BR board with the reserved 0 Ω links R19/R20 fitted
/// (`rtscts-reserved-lines`), H2 side: RTS on GPIO4 (to S3 GPIO5), CTS on
/// GPIO5 (from S3 GPIO4).
pub const RESERVED_LINES_RTS_CTS: (u8, u8) = (4, 5);

/// ZBBridge-PR2, H2 side: RTS on GPIO11 (to S3 GPIO16), CTS on GPIO12
/// (from S3 GPIO15).
pub const ZBBRIDGE_PR2_RTS_CTS: (u8, u8) = (11, 12);

/// Thread BR board PTA wiring (H2 side; the H2 is the 4-wire follower,
/// driven by `esp32-zigbee-ncp-product`'s `pta::Pta`, feature `pta`).
pub const THREAD_BR_H2_PTA: PtaWiring = PtaWiring {
    request_gpio: 0,
    grant_gpio: 1,
    priority_gpio: 2,
    tx_line_gpio: 3,
};

/// The configured host UART of the Thread BR board's H2 (UART0 on
/// GPIO24/23). With RTS/CTS wired ([`RTS_CTS_WIRED`]) `rts` and `cts` are
/// the board's pins: GPIO4/GPIO5 with `rtscts-reserved-lines`, GPIO11/GPIO12
/// with `zbbridge-pr2`; both through the GPIO matrix, the CTS input pulled
/// down. Whether flow control is enabled is the UART configuration's
/// (product) decision.
#[cfg(target_os = "none")]
pub fn thread_br_h2_uart(
    uart0: esp_hal::peripherals::UART0<'static>,
    tx: esp_hal::peripherals::GPIO24<'static>,
    rx: esp_hal::peripherals::GPIO23<'static>,
    #[cfg(any(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
    rts: impl esp_hal::gpio::interconnect::PeripheralOutput<'static>,
    #[cfg(any(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
    cts: impl esp_hal::gpio::InputPin + 'static,
    config: esp_hal::uart::Config,
) -> Result<esp_hal::uart::Uart<'static, esp_hal::Blocking>, esp_hal::uart::ConfigError> {
    let uart = esp_hal::uart::Uart::new(uart0, config)?
        .with_tx(tx)
        .with_rx(rx);
    // The pull-down is set first and the signal frozen, so `with_cts` keeps
    // it: an undriven host RTS reads as "ready" instead of stalling TX.
    #[cfg(any(feature = "rtscts-reserved-lines", feature = "zbbridge-pr2"))]
    let uart = {
        use esp_hal::gpio::{Input, InputConfig, Pull};
        let cts = Input::new(cts, InputConfig::default().with_pull(Pull::Down));
        uart.with_rts(rts).with_cts(cts.peripheral_input())
    };
    Ok(uart)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thread_br_uart_is_uart0_on_the_documented_pins() {
        assert_eq!(THREAD_BR_H2_UART.uart, 0);
        assert_eq!(
            (THREAD_BR_H2_UART.tx_gpio, THREAD_BR_H2_UART.rx_gpio),
            (24, 23)
        );
        assert_eq!(THREAD_BR_H2_UART.rts_cts_gpio.is_some(), RTS_CTS_WIRED);
    }

    /// The entries of `tools/ncp-release/boards.json` as (name, features,
    /// `wiring` as written there), in file order. A flat array of flat
    /// objects but for `wiring`: enough to split on `"name": `.
    fn released_boards() -> Vec<(&'static str, Vec<&'static str>, Option<&'static str>)> {
        let json = include_str!("../../../tools/ncp-release/boards.json");
        let value = |entry: &'static str, key: &str| {
            let at = entry.find(&format!("\"{key}\": \""))? + key.len() + 5;
            Some(&entry[at..at + entry[at..].find('"')?])
        };
        json.split("\"name\": ")
            .skip(1)
            .map(|entry| {
                let name = &entry[1..1 + entry[1..].find('"').unwrap()];
                let features = value(entry, "features")
                    .unwrap_or_else(|| panic!("{name}: no features"))
                    .split(',')
                    .collect();
                let wiring = entry.find("\"wiring\": ").map(|at| {
                    let w = &entry[at + "\"wiring\": ".len()..];
                    &w[..=w.find('}').unwrap()]
                });
                (name, features, wiring)
            })
            .collect()
    }

    /// What boards.json must say for an image built with these features:
    /// this crate's UART pins and the RTS/CTS pins of the board feature it
    /// names (`rtscts-reserved-lines`, `zbbridge-pr2`, or none).
    fn wiring_for(features: &[&str]) -> String {
        let w = THREAD_BR_H2_UART;
        let rts_cts = match (
            features.contains(&"rtscts-reserved-lines"),
            features.contains(&"zbbridge-pr2"),
        ) {
            (true, false) => Some(RESERVED_LINES_RTS_CTS),
            (false, true) => Some(ZBBRIDGE_PR2_RTS_CTS),
            (false, false) => None,
            (true, true) => panic!("one board: rtscts-reserved-lines or zbbridge-pr2"),
        };
        let flow = rts_cts.map_or(String::new(), |(rts, cts)| {
            format!(", \"rts\": {rts}, \"cts\": {cts}")
        });
        format!(
            "{{\"uart\": {}, \"tx\": {}, \"rx\": {}{flow}}}",
            w.uart, w.tx_gpio, w.rx_gpio
        )
    }

    #[test]
    fn the_released_boards_wiring_is_this_crates() {
        // tools/ncp-release/boards.json's `wiring` (the H2 side, which
        // zigbee-rs-hub checks its board definitions against): for every
        // UART image, what this crate's constants give for the features it
        // is built with; none for the other images. Feature-independent:
        // every feature set CI builds checks all entries.
        let boards = released_boards();
        assert!(boards.len() >= 4, "{boards:?}");
        let mut uart = 0;
        for (name, features, wiring) in &boards {
            if features.contains(&"transport-uart") {
                uart += 1;
                assert_eq!(*wiring, Some(wiring_for(features).as_str()), "{name}");
            } else {
                assert_eq!(*wiring, None, "{name}: wiring without transport-uart");
            }
        }
        assert!(uart >= 2, "the Thread BR and ZBBridge-PR2 images");
    }

    #[test]
    fn each_board_has_its_flow_control_pins() {
        let pins = THREAD_BR_H2_UART.rts_cts_gpio;
        if cfg!(feature = "rtscts-reserved-lines") {
            assert_eq!(pins, Some((4, 5)));
        } else if cfg!(feature = "zbbridge-pr2") {
            assert_eq!(pins, Some((11, 12)));
        } else {
            assert_eq!(pins, None);
        }
        // Never a strapping (8, 9, 25), USB (26, 27), UART or PTA pin.
        if let Some((rts, cts)) = pins {
            for pin in [rts, cts] {
                assert!(![0, 1, 2, 3, 8, 9, 23, 24, 25, 26, 27].contains(&pin));
            }
        }
    }
}

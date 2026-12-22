//! Physical wiring of the nRF52840 in the Geniatech GTW360 gateway: an
//! i.MX6ULL (Cortex-A7) running Linux, with the nRF52840 and its AT2401C
//! front end on one of its UARTs.
//!
//! Known wiring, all of it from devbis/nrf-ncp, whose firmware runs on the
//! gateway:
//!
//! | signal | nRF52840 |
//! |---|---|
//! | UART to the i.MX6ULL, nRF TXD | P0.14 |
//! | UART from the i.MX6ULL, nRF RXD | P0.16 |
//! | AT2401C CTX (PA enable, active high) | P1.04 |
//! | AT2401C CRX (LNA enable, active high) | P1.02 |
//! | DC/DC inductors | not usable: the board does not start with the DC/DC on |
//! | 32 MHz crystal | fitted (the radio needs it) |
//!
//! No RTS/CTS. The other pins are unknown and must stay as reset leaves
//! them: inputs with the buffer disconnected. In particular the nRF52840
//! DK's LED1..LED4 (P0.13..P0.16) and VCOM (P0.05..P0.08) assignments do
//! not apply: two of those LED pins are this board's UART. A 32.768 kHz
//! crystal is not known to be fitted.

#![no_std]

use embassy_nrf::{peripherals, uarte};

/// Whether the regulators' DC/DC converters may be enabled `(REG0, REG1)`.
/// The board does not start with REG1's on; REG0's inductor is unknown.
pub const DCDC_FITTED: (bool, bool) = (false, false);

/// UART rate the gateway's software uses: 115200 8N1, no flow control.
pub const HOST_BAUDRATE: uarte::Baudrate = uarte::Baudrate::BAUD115200;

/// The UART to the i.MX6ULL; the signature fixes the board wiring.
pub struct HostUartPins {
    /// nRF transmit, P0.14.
    pub txd: peripherals::P0_14,
    /// nRF receive, P0.16.
    pub rxd: peripherals::P0_16,
}

pub fn host_uart_pins(txd: peripherals::P0_14, rxd: peripherals::P0_16) -> HostUartPins {
    HostUartPins { txd, rxd }
}

/// The fitted AT2401C (part values: `at2401c`). It has no CSD/PDN line:
/// both enables low is its shutdown state, in which the antenna is cut off
/// from the radio, so every image must drive it.
pub mod fem_at2401c {
    pub use at2401c::*;
    use embassy_nrf::peripherals;

    /// CTX and CRX in the P1 registers: both are driven low from reset
    /// until the FEM driver takes them.
    pub const P1_LINES: u32 = 1 << 4 | 1 << 2;

    /// The front end's control pins; the signature fixes the board wiring.
    pub struct Pins {
        /// CTX / PA enable, P1.04.
        pub ctx: peripherals::P1_04,
        /// CRX / LNA enable, P1.02.
        pub crx: peripherals::P1_02,
    }

    pub fn pins(ctx: peripherals::P1_04, crx: peripherals::P1_02) -> Pins {
        Pins { ctx, crx }
    }
}

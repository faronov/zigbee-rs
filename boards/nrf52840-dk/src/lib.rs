//! Board support for the Nordic nRF52840 DK (PCA10056).
//!
//! This crate exposes only the DK's physically fitted, board-specific
//! wiring: LED1, LED2, Button 1, the external I2C sensor header
//! (BME280/SHT31 breakout), and VCOM0 (UARTE0 TXD P0.06, RXD P0.08, RTS
//! P0.05, CTS P0.07 to the interface MCU's USB CDC port). It has no dependency on `zigbee-runtime` and owns no
//! partition layout, NV placement, security persistence, or firmware
//! identity — those are product concerns. See `products/nrf52840-sensor`
//! for the product crate that builds on this board and selects them.
//!
//! The radio, RNG, SAADC, and internal flash controller (NVMC) are
//! chip-generic mechanisms already provided directly by `embassy-nrf` (this
//! board's role is analogous to `efr32mg1-hal` for the EFR32MG1P product —
//! the difference is `embassy-nrf` plays that chip-HAL role as an external
//! crate here, so there is no bespoke HAL crate in this workspace). This
//! board crate does not re-wrap them; callers construct
//! `embassy_nrf::radio`, `embassy_nrf::rng`, `embassy_nrf::saadc`, and
//! `embassy_nrf::nvmc` directly from `embassy_nrf::Peripherals`.
//!
//! With `fem-at2401c` the crate also describes an AT2401C RF front-end
//! add-on ([`fem_at2401c`]): its pins, active levels, gains and settle
//! times. The regulatory output cap belongs to the product.

#![no_std]

use embassy_nrf::{gpio, interrupt, peripherals, twim, uarte};

/// LED1, active low (matches the DK schematic).
pub const LED_ACTIVE_LOW: bool = true;
/// Button 1, active low with an internal pull-up (matches the DK schematic).
pub const BUTTON_ACTIVE_LOW: bool = true;
/// External sensor header I2C bus frequency (BME280/SHT31 breakout).
pub const SENSOR_I2C_FREQUENCY: twim::Frequency = twim::Frequency::K400;

/// Construct LED1 (P0.13) as a push-pull output, initially off (active low).
pub fn led(pin: peripherals::P0_13) -> gpio::Output<'static> {
    gpio::Output::new(pin, gpio::Level::High, gpio::OutputDrive::Standard)
}

/// Construct LED1 (P0.13) as the product status output, initially off.
///
/// This named alias lets always-on products state the semantic purpose while
/// preserving [`led`] for the existing sensor composition.
pub fn status_led(pin: peripherals::P0_13) -> gpio::Output<'static> {
    led(pin)
}

/// Construct LED2 (P0.14) as an active-low RX-activity output, initially off.
pub fn rx_activity_led(pin: peripherals::P0_14) -> gpio::Output<'static> {
    gpio::Output::new(pin, gpio::Level::High, gpio::OutputDrive::Standard)
}

/// Drive LED1 on from a fault path, bypassing the owned [`led`] output.
///
/// Uses only the P0 OUTCLR/DIRSET registers for pin 13, so it is safe with
/// interrupts disabled and whatever state the `Output` was left in.
pub fn emergency_led_on() {
    const P0_OUTCLR: usize = 0x5000_050C;
    const P0_DIRSET: usize = 0x5000_0518;
    const LED1: u32 = 1 << 13;
    // SAFETY: write-one-to-act registers; only LED1's bit is touched.
    unsafe {
        core::ptr::write_volatile(P0_OUTCLR as *mut u32, LED1);
        core::ptr::write_volatile(P0_DIRSET as *mut u32, LED1);
    }
}

/// Construct Button 1 (P0.11) as an input with an internal pull-up.
pub fn button(pin: peripherals::P0_11) -> gpio::Input<'static> {
    gpio::Input::new(pin, gpio::Pull::Up)
}

/// The board's external sensor I2C bus: TWISPI0 on P0.26 (SDA) / P0.27 (SCL).
pub type SensorI2c<'d> = twim::Twim<'d, peripherals::TWISPI0>;

/// Construct the board's external sensor I2C bus (BME280/SHT31 header) at
/// the board's default 400 kHz.
///
/// `irqs` must bind `embassy_nrf::interrupt::typelevel::TWISPI0` to
/// `twim::InterruptHandler<peripherals::TWISPI0>` (typically via
/// `embassy_nrf::bind_interrupts!` in the composition root).
pub fn sensor_i2c<'d>(
    twispi0: peripherals::TWISPI0,
    irqs: impl interrupt::typelevel::Binding<
        interrupt::typelevel::TWISPI0,
        twim::InterruptHandler<peripherals::TWISPI0>,
    > + 'd,
    sda: peripherals::P0_26,
    scl: peripherals::P0_27,
) -> SensorI2c<'d> {
    let mut config = twim::Config::default();
    config.frequency = SENSOR_I2C_FREQUENCY;
    twim::Twim::new(twispi0, irqs, sda, scl, config)
}

/// Transmit half of VCOM0: UARTE0 TXD on P0.06, routed by the DK's
/// interface MCU to a USB CDC serial port.
pub type VcomTx<'d> = uarte::UarteTx<'d, peripherals::UARTE0>;

/// VCOM0 line rate: 115200 8N1, no flow control.
pub const VCOM_BAUDRATE: uarte::Baudrate = uarte::Baudrate::BAUD115200;

/// Construct the VCOM0 transmitter at [`VCOM_BAUDRATE`].
///
/// `irqs` must bind `embassy_nrf::interrupt::typelevel::UARTE0` to
/// `uarte::InterruptHandler<peripherals::UARTE0>`.
pub fn vcom_tx<'d>(
    uarte0: peripherals::UARTE0,
    irqs: impl interrupt::typelevel::Binding<
        interrupt::typelevel::UARTE0,
        uarte::InterruptHandler<peripherals::UARTE0>,
    > + 'd,
    txd: peripherals::P0_06,
) -> VcomTx<'d> {
    let mut config = uarte::Config::default();
    config.baudrate = VCOM_BAUDRATE;
    config.parity = uarte::Parity::EXCLUDED;
    uarte::UarteTx::new(uarte0, irqs, txd, config)
}

/// VCOM0 as the interface MCU (J-Link OB) wires it, including the
/// hardware flow-control lines: UARTE TXD P0.06 and RXD P0.08, RTS P0.05
/// (out, "ready to receive") and CTS P0.07 (in). The signature fixes the
/// board wiring; the product's UART driver owns the lines.
pub struct VcomPins {
    pub txd: peripherals::P0_06,
    pub rxd: peripherals::P0_08,
    pub rts: peripherals::P0_05,
    pub cts: peripherals::P0_07,
}

pub fn vcom_pins(
    txd: peripherals::P0_06,
    rxd: peripherals::P0_08,
    rts: peripherals::P0_05,
    cts: peripherals::P0_07,
) -> VcomPins {
    VcomPins { txd, rxd, rts, cts }
}

/// AT2401C RF front-end add-on (two control pins, SKY66112-11-compatible)
/// wired as in devbis/nrf-ncp's `nrf52840dk_nrf52840.overlay`:
///
/// ```text
/// compatible = "skyworks,sky66112-11", "generic-fem-two-ctrl-pins";
/// ctx-gpios = <&gpio1 4 GPIO_ACTIVE_HIGH>;   // PA enable (TXEN)
/// crx-gpios = <&gpio1 2 GPIO_ACTIVE_HIGH>;   // LNA enable (RXEN)
/// rx-gain-db = <5>;
/// ```
///
/// Values the overlay does not override are the `skyworks,sky66112-11`
/// binding defaults (`tx-gain-db` 22, `ctx-settle-time-us` 23,
/// `crx-settle-time-us` 5). The add-on has no CSD/PDN line: both enables low
/// is its shutdown state. **Hardware-unverified** in zigbee-rs.
#[cfg(feature = "fem-at2401c")]
pub mod fem_at2401c {
    use embassy_nrf::peripherals;

    /// CTX (PA enable) is active high.
    pub const CTX_ACTIVE_HIGH: bool = true;
    /// CRX (LNA enable) is active high.
    pub const CRX_ACTIVE_HIGH: bool = true;
    /// PA gain (dB), SKY66112-11 binding default kept by the overlay.
    pub const TX_GAIN_DB: u8 = 22;
    /// LNA gain (dB), `rx-gain-db = <5>` in the overlay.
    pub const RX_GAIN_DB: u8 = 5;
    /// CTX assertion to first transmitted symbol (µs).
    pub const CTX_SETTLE_US: u8 = 23;
    /// CRX assertion to start of reception (µs).
    pub const CRX_SETTLE_US: u8 = 5;

    /// The add-on's control pins; the signature fixes the board wiring.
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

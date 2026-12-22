//! AT2401C RF front-end composition (`fem-at2401c`: the GTW360, the DK with
//! the add-on).
//!
//! Joins the board's description of the front end (`fem_at2401c`: pins; part
//! values from `at2401c`) with the product's output cap
//! (`nrf52840-ncp-product` `platform::fem`) and reserves the hardware
//! channels the PPI pin control uses: GPIOTE 6/7 and PPI 16..=19 (the
//! radio keeps PPI 20/26/27, the host UART PPI 0). **Hardware-unverified.**

use embassy_nrf::peripherals;
use embassy_nrf::ppi::ConfigurableChannel;
use nrf52840_ncp_product::board::fem_at2401c as board;
use nrf52840_ncp_product::platform::fem as policy;
use zigbee_mac::fem::{FemConfigError, FemParams};
use zigbee_mac::nrf::{FemLine, NrfFem, NrfFemHost, NrfFemPhy};

/// Board gains/timing with the product's output cap.
pub const PARAMS: FemParams = FemParams {
    tx_gain_db: board::TX_GAIN_DB,
    rx_gain_db: board::RX_GAIN_DB,
    pa_settle_us: board::CTX_SETTLE_US,
    lna_settle_us: board::CRX_SETTLE_US,
    max_output_dbm: policy::MAX_OUTPUT_DBM,
    default_output_dbm: policy::DEFAULT_OUTPUT_DBM,
};

/// Hardware channels reserved for the FEM.
pub struct Channels {
    pub gpiote_ctx: peripherals::GPIOTE_CH6,
    pub gpiote_crx: peripherals::GPIOTE_CH7,
    pub ppi: (
        peripherals::PPI_CH16,
        peripherals::PPI_CH17,
        peripherals::PPI_CH18,
        peripherals::PPI_CH19,
    ),
}

fn at2401c(pins: board::Pins, channels: Channels) -> Result<NrfFem<'static>, FemConfigError> {
    let (a, b, c, d) = channels.ppi;
    NrfFem::two_pin(
        PARAMS,
        FemLine::new(pins.ctx, board::CTX_ACTIVE_HIGH),
        FemLine::new(pins.crx, board::CRX_ACTIVE_HIGH),
        None,
        channels.gpiote_ctx,
        channels.gpiote_crx,
        [a.degrade(), b.degrade(), c.degrade(), d.degrade()],
    )
}

/// Attach the front end to `phy`, or halt: a FEM build must never run its
/// radio without the front end it was configured for.
pub fn attach<P: NrfFemHost>(
    phy: P,
    pins: board::Pins,
    channels: Channels,
) -> NrfFemPhy<'static, P> {
    match at2401c(pins, channels) {
        Ok(fem) => NrfFemPhy::new(phy, fem),
        Err(_) => crate::halt(),
    }
}

/// `with_fem!(phy, p)`: `phy` wrapped with the front end, whose pins and
/// channels are taken from the `Peripherals` `p`.
macro_rules! with_fem {
    ($phy:ident, $p:ident) => {
        crate::fem::attach(
            $phy,
            nrf52840_ncp_product::board::fem_at2401c::pins($p.P1_04, $p.P1_02),
            crate::fem::Channels {
                gpiote_ctx: $p.GPIOTE_CH6,
                gpiote_crx: $p.GPIOTE_CH7,
                ppi: ($p.PPI_CH16, $p.PPI_CH17, $p.PPI_CH18, $p.PPI_CH19),
            },
        )
    };
}
pub(crate) use with_fem;

// CTX and CRX low within the first instructions after any reset: until then
// the pins float, and the RAM painting, the clocks and (once after a mass
// erase) the UICR writes with their reset come before the FEM driver. Called
// by `__pre_init`: registers r0/r1 only, no stack, no RAM.
core::arch::global_asm!(
    ".section .text.fem_lines_low,\"ax\",%progbits",
    ".global fem_lines_low",
    ".thumb_func",
    "fem_lines_low:",
    "ldr r0, =0x50000800",      // P1 OUT group (OUTSET 0x808 - 8)
    "movs r1, #{lines}",
    "str r1, [r0, #0x0C]",      // P1.OUTCLR
    "str r1, [r0, #0x18]",      // P1.DIRSET
    "bx lr",
    lines = const board::P1_LINES,
);

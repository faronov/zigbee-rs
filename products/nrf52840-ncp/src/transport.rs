//! ZRHP host transport policy (spec 4) and the [`HostTransport`] of the
//! UART link.
//!
//! * DK, `transport-uart`: UARTE0 on the J-Link OB virtual COM port (TXD
//!   P0.06, RXD P0.08, RTS P0.05, CTS P0.07). The interface MCU bridges it
//!   to USB CDC on the host and takes its UART rate from the host's line
//!   coding. Default [`UART_DEFAULT`]: 1 Mbaud without RTS/CTS.
//!   `SYS_SET_UART` accepts the rates of [`uart_rate_supported`] with or
//!   without RTS/CTS (volatile; the default returns at reboot).
//!
//!   Measured on a PCA10056 with J-Link OB-SAM3U128-V2-NordicSemi
//!   (firmware of 2025-07-08, mass storage enabled), on Linux:
//!
//!   - 1 Mbaud, 460 800 and 115 200 carry ZRHP with and without RTS/CTS
//!     (SYS_ECHO flood: 38.5 KiB/s each way at 1 Mbaud, 17.3 KiB/s at
//!     460 800, no retransmission, no bad frame);
//!   - with RTS/CTS the probe stops asserting its RTS (the NCP's CTS) once
//!     its buffer towards a closed host port fills, and does not resume
//!     when the next host opens the port at the same rate: the NCP's
//!     output stays blocked until the line coding changes. Without RTS/CTS
//!     the probe drops what no host reads, and the next session starts
//!     cleanly. Hence the default without flow control: reception never
//!     needs it (the EasyDMA ring always has room, ZRHP credits bound the
//!     host), and the probe keeps up at 1 Mbaud;
//!   - host → NCP USB transfers longer than one 64-byte packet are
//!     corrupted (mass-storage status blocks, `USBS…`, spliced into the
//!     stream) or dropped by the probe. Hosts on this VCOM write at most
//!     64 bytes per write (`tools/zrhp-host --write-chunk 64`), or the
//!     probe's mass storage is disabled (J-Link Commander `MSDDisable`).
//! * GTW360, `transport-uart`: UARTE0 to the gateway's i.MX6ULL (TXD
//!   P0.14, RXD P0.16), 115 200 baud; RTS/CTS are not wired, so
//!   `SYS_SET_UART` with flow control is refused.
//! * `transport-usb`: native USB CDC-ACM; line coding is ignored, flow
//!   control is USB NAK (spec 4.2). Reported as transport 1, baud 0.

use ncp_coordinator_app::transport::{TransportInfo, UartChangeError};

/// Product default line (volatile `SYS_SET_UART` changes revert to it on
/// reboot), without RTS/CTS: 1 Mbaud on the DK, 115 200 baud on the GTW360
/// (see the module documentation).
pub const UART_DEFAULT: Line = Line {
    baud: if cfg!(feature = "gtw360") {
        115_200
    } else {
        1_000_000
    },
    flow_control: false,
};

/// Whether RTS/CTS reach the host.
pub const FLOW_CONTROL_WIRED: bool = !cfg!(feature = "gtw360");

/// Longest wait for queued output before a host-requested reset. A full 4 KiB
/// transmit ring takes 360 ms at 115 200 baud.
pub const RESET_DRAIN_MS: u64 = if cfg!(feature = "gtw360") { 400 } else { 50 };

/// A UART line setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Line {
    pub baud: u32,
    pub flow_control: bool,
}

/// Rates `SYS_SET_UART` accepts. 921 600 is not offered: the UARTE's
/// nearest setting is 941 176 baud (+2.1 %).
pub const fn uart_rate_supported(baud: u32) -> bool {
    matches!(baud, 115_200 | 460_800 | 1_000_000)
}

/// Check a `SYS_SET_UART` request. RTS/CTS is wired on the DK (to the
/// interface MCU), so both settings are accepted at every supported rate;
/// not on the GTW360, where waiting for CTS would silence the NCP.
pub const fn check_uart_change(baud: u32, flow_control: bool) -> Result<(), UartChangeError> {
    if flow_control && !FLOW_CONTROL_WIRED {
        return Err(UartChangeError::Unsupported);
    }
    if !uart_rate_supported(baud) {
        return Err(UartChangeError::InvalidRate);
    }
    Ok(())
}

/// `SYS_GET_INFO` of the USB CDC-ACM link (spec 7.1: transport 1, baud 0).
pub const USB_INFO: TransportInfo = TransportInfo {
    kind: 1,
    baud: 0,
    flow_control: false,
};

#[cfg(all(target_os = "none", feature = "transport-uart"))]
pub use uart::Host;

#[cfg(all(target_os = "none", feature = "transport-uart"))]
mod uart {
    use super::*;
    use crate::uarte::{HostUart, HostUartError, LineConfig};
    use ncp_coordinator_app::transport::{HostTransport, LineFaults};

    /// The UART host link.
    pub struct Host {
        uart: HostUart,
        overruns: u32,
        line_errors: u32,
    }

    impl Host {
        pub fn new(uart: HostUart) -> Self {
            Self {
                overruns: uart.rx_overruns(),
                line_errors: uart.rx_line_errors(),
                uart,
            }
        }

        /// Nothing queued and the transmitter idle (drain before a reset).
        pub fn tx_idle(&self) -> bool {
            self.uart.tx_idle()
        }
    }

    impl HostTransport for Host {
        fn read(&mut self, buf: &mut [u8]) -> usize {
            self.uart.read(buf)
        }

        fn write(&mut self, data: &[u8]) -> usize {
            self.uart.try_write(data)
        }

        fn tx_backlog(&self) -> usize {
            self.uart.tx_pending()
        }

        fn take_line_faults(&mut self) -> LineFaults {
            let overruns = self.uart.rx_overruns();
            let line_errors = self.uart.rx_line_errors();
            let new_overruns = overruns.wrapping_sub(self.overruns);
            let new_errors = line_errors.wrapping_sub(self.line_errors);
            self.overruns = overruns;
            self.line_errors = line_errors;
            LineFaults {
                errors: new_overruns.saturating_add(new_errors),
                overruns: new_overruns,
            }
        }

        fn info(&self) -> TransportInfo {
            let line = self.uart.line();
            TransportInfo {
                kind: 2,
                baud: line.baud,
                flow_control: line.flow_control,
            }
        }

        fn check_uart(&self, baud: u32, flow_control: bool) -> Result<(), UartChangeError> {
            check_uart_change(baud, flow_control)
        }

        fn apply_uart(&mut self, baud: u32, flow_control: bool) -> Result<(), UartChangeError> {
            check_uart_change(baud, flow_control)?;
            self.uart
                .set_line(LineConfig { baud, flow_control })
                .map_err(|error| match error {
                    HostUartError::Baud => UartChangeError::InvalidRate,
                    HostUartError::FlowControl => UartChangeError::Unsupported,
                    HostUartError::Busy | HostUartError::Hardware => UartChangeError::Busy,
                })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uart_policy() {
        assert!(check_uart_change(UART_DEFAULT.baud, UART_DEFAULT.flow_control).is_ok());
        assert!(check_uart_change(115_200, false).is_ok());
        assert!(check_uart_change(460_800, false).is_ok());
        #[cfg(not(feature = "gtw360"))]
        assert!(check_uart_change(460_800, true).is_ok());
        #[cfg(feature = "gtw360")]
        {
            assert_eq!(UART_DEFAULT.baud, 115_200);
            assert_eq!(
                check_uart_change(115_200, true),
                Err(UartChangeError::Unsupported)
            );
        }
        assert_eq!(
            check_uart_change(921_600, false),
            Err(UartChangeError::InvalidRate)
        );
        assert_eq!(
            check_uart_change(2_000_000, false),
            Err(UartChangeError::InvalidRate)
        );
    }
}

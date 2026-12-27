//! Supervisor and diagnostics for images without a watchdog or log sink.

use sensor_sed_app::{DiagnosticEvent, Diagnostics, Supervisor};

/// No watchdog; a reset is the chip's software reset.
#[derive(Debug, Default, Clone, Copy)]
pub struct TelinkSupervisor;

impl Supervisor for TelinkSupervisor {
    fn heartbeat(&mut self) {}

    fn max_wait_ms(&self) -> Option<u32> {
        None
    }

    fn reset(&mut self) -> ! {
        tlsr8258_hal::mmio::disable_all_irqs();
        tlsr8258_hal::reset::reboot()
    }
}

/// Discards lifecycle diagnostics.
#[derive(Debug, Default, Clone, Copy)]
pub struct TelinkNoDiagnostics;

impl Diagnostics for TelinkNoDiagnostics {
    fn record(&mut self, _event: DiagnosticEvent) {}
}

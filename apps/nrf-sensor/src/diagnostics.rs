//! Compact `defmt` rendering for shared lifecycle diagnostics.

use sensor_sed_app::{DiagnosticEvent, Diagnostics};
use zigbee_runtime::security_store::SecurityStoreError;

#[derive(Debug, Default, Clone, Copy)]
pub struct NrfDiagnostics;

impl Diagnostics for NrfDiagnostics {
    #[inline(always)]
    fn record(&mut self, event: DiagnosticEvent) {
        match event {
            DiagnosticEvent::SecurityFailure(error) => match error {
                SecurityStoreError::NotFound => {
                    defmt::error!("Security persistence failed: not found")
                }
                SecurityStoreError::Corrupt => {
                    defmt::error!("Security persistence failed: corrupt state")
                }
                SecurityStoreError::Full => {
                    defmt::error!("Security persistence failed: full")
                }
                SecurityStoreError::Hardware => {
                    defmt::error!("Security persistence failed: hardware")
                }
                SecurityStoreError::CounterExhausted => {
                    defmt::error!("Security persistence failed: counter exhausted")
                }
                SecurityStoreError::GenerationExhausted => {
                    defmt::error!("Security persistence failed: generation exhausted")
                }
            },
            DiagnosticEvent::ProfileFailure(error) => {
                defmt::error!("Profile error: {:?}", defmt::Debug2Format(&error))
            }
            DiagnosticEvent::JoinedOrResumed {
                short_address,
                channel,
                pan_id,
            } => defmt::info!(
                "Joined/resumed network: addr=0x{:04X} ch={} pan=0x{:04X}",
                short_address,
                channel,
                pan_id
            ),
            DiagnosticEvent::ZigbeeInitializationFailed => {
                defmt::warn!("Zigbee initialization failed")
            }
            DiagnosticEvent::CommissioningFailed { status } => {
                defmt::warn!("Commissioning failed: status=0x{:02X}", status)
            }
            DiagnosticEvent::SecureRejoinSucceeded { short_address } => {
                defmt::info!("Secure rejoin succeeded: addr=0x{:04X}", short_address)
            }
            DiagnosticEvent::SecureRejoinInitializationFailed => {
                defmt::warn!("Secure rejoin initialization failed")
            }
            DiagnosticEvent::SecureRejoinFailed { status } => {
                defmt::warn!("Secure rejoin failed: status=0x{:02X}", status)
            }
            DiagnosticEvent::FactoryResetInitializationFailed => {
                defmt::warn!("Factory reset initialization failed")
            }
            DiagnosticEvent::FactoryResetFailed { status } => {
                defmt::warn!("Factory reset failed: status=0x{:02X}", status)
            }
            DiagnosticEvent::SecureRejoinPending { failures } => {
                defmt::warn!("Secure rejoin pending — will retry (failures={})", failures)
            }
            DiagnosticEvent::SecureRejoinLimitReached { failures } => defmt::warn!(
                "Secure rejoin failed {} times — resetting and rejoining fresh",
                failures
            ),
            DiagnosticEvent::Environment(reading) => {
                if let Some(pressure) = reading.pressure_tenth_kpa {
                    defmt::info!(
                        "T={}.{:02}°C H={}.{:02}% P={}hPa",
                        reading.temperature_centi_celsius / 100,
                        (reading.temperature_centi_celsius % 100).unsigned_abs(),
                        reading.humidity_centi_percent / 100,
                        reading.humidity_centi_percent % 100,
                        pressure,
                    );
                } else {
                    defmt::info!(
                        "T={}.{:02}°C H={}.{:02}%",
                        reading.temperature_centi_celsius / 100,
                        (reading.temperature_centi_celsius % 100).unsigned_abs(),
                        reading.humidity_centi_percent / 100,
                        reading.humidity_centi_percent % 100,
                    );
                }
            }
            DiagnosticEvent::EnvironmentReadFailed => {
                defmt::warn!("Environmental sensor read failed")
            }
            DiagnosticEvent::Measurement { cluster_id, value } => {
                defmt::info!("Cluster 0x{:04x} measured {}", cluster_id, value)
            }
            DiagnosticEvent::MeasurementFailed { cluster_id } => {
                defmt::warn!("Cluster 0x{:04x} measurement failed", cluster_id)
            }
            DiagnosticEvent::BatteryReadFailed => defmt::warn!("Battery read failed"),
            DiagnosticEvent::Battery {
                millivolts,
                percentage,
            } => defmt::info!("Battery: {}mV ({}%)", millivolts, percentage),
            DiagnosticEvent::DefaultReportingConfigured => {
                defmt::info!("Default reporting configured")
            }
            DiagnosticEvent::FastPollStarted { duration_ms } => {
                defmt::info!("Fast poll ON ({}ms) — post-join", duration_ms)
            }
            DiagnosticEvent::Joined {
                short_address,
                channel,
                pan_id,
            } => defmt::info!(
                "Joined! addr=0x{:04X} ch={} pan=0x{:04X}",
                short_address,
                channel,
                pan_id
            ),
            DiagnosticEvent::Left => defmt::info!("Left network"),
            DiagnosticEvent::AttributeReport {
                src_addr,
                endpoint,
                cluster_id,
                attr_id,
            } => defmt::info!(
                "Attribute report src=0x{:04X} ep={} cluster=0x{:04X} attr=0x{:04X}",
                src_addr,
                endpoint,
                cluster_id,
                attr_id
            ),
            DiagnosticEvent::ReportingConfigured {
                cluster_id,
                configured,
                expected,
            } => defmt::info!(
                "Remote ConfigureReporting: cluster=0x{:04X} {}/{} clusters",
                cluster_id,
                configured,
                expected
            ),
            DiagnosticEvent::InterviewConfigurationComplete {
                configured,
                expected,
            } => defmt::info!(
                "Interview configuration complete: {}/{} clusters",
                configured,
                expected
            ),
            DiagnosticEvent::ReportingRejected {
                cluster_id,
                configured,
                expected,
            } => defmt::warn!(
                "Remote ConfigureReporting rejected: cluster=0x{:04X} ({}/{} clusters)",
                cluster_id,
                configured,
                expected
            ),
            DiagnosticEvent::UnhandledCommand {
                src_addr,
                cluster_id,
                command_id,
            } => defmt::info!(
                "Unhandled command src=0x{:04X} cluster=0x{:04X} cmd=0x{:02X}",
                src_addr,
                cluster_id,
                command_id
            ),
            DiagnosticEvent::Identify {
                command_id,
                argument,
            } => defmt::info!("Identify cmd=0x{:02X} arg={}", command_id, argument),
            DiagnosticEvent::CommissioningComplete { success: true } => {
                defmt::info!("Commissioning: ok")
            }
            DiagnosticEvent::CommissioningComplete { success: false } => {
                defmt::info!("Commissioning: failed")
            }
            DiagnosticEvent::DefaultResponse {
                src_addr,
                cluster_id,
                command_id,
                status,
            } => defmt::info!(
                "Default response src=0x{:04X} cluster=0x{:04X} cmd=0x{:02X} status=0x{:02X}",
                src_addr,
                cluster_id,
                command_id,
                status
            ),
            DiagnosticEvent::PermitJoinChanged { open } => {
                defmt::info!("Permit join changed: open={}", open)
            }
            DiagnosticEvent::ReportSent => defmt::info!("Report sent"),
            DiagnosticEvent::UnexpectedOtaEvent => {
                defmt::warn!("Unexpected OTA event for a non-OTA profile")
            }
            DiagnosticEvent::LeaveRequested => {
                defmt::info!("Leave requested by coordinator — resetting and rejoining")
            }
            DiagnosticEvent::BasicResetToFactoryDefaults => {
                defmt::info!("Basic cluster attributes reset to factory defaults")
            }
            DiagnosticEvent::RejoinRequested => {
                defmt::info!("Coordinator requested secure rejoin")
            }
            DiagnosticEvent::DeviceAnnounceRetry { retries_left } => {
                defmt::info!("Re-sending Device_annce ({} left)", retries_left)
            }
            DiagnosticEvent::JoinRetry { attempt } => {
                defmt::info!("Not joined — retrying (attempt {})…", attempt)
            }
            DiagnosticEvent::JoinBackoff { delay_ms } => {
                defmt::info!("Not joined — next attempt in {} ms", delay_ms)
            }
            DiagnosticEvent::WaitingForButton => {
                defmt::info!("Left network — press the button to join")
            }
            DiagnosticEvent::FactoryResetRequested => defmt::info!("FACTORY RESET"),
            DiagnosticEvent::SecurityResetRebooting => {
                defmt::info!("Security state reset — rebooting")
            }
            DiagnosticEvent::ForceReport {
                configured,
                expected,
            } => defmt::info!(
                "Button → force report (interview configuration {}/{})",
                configured,
                expected
            ),
            DiagnosticEvent::ButtonJoin => defmt::info!("Button → join"),
            DiagnosticEvent::ButtonLeave => defmt::info!("Button → leave"),
            DiagnosticEvent::FastPollStopped {
                configured,
                expected,
            } => defmt::info!(
                "Fast poll OFF — remote client configured {}/{} report clusters",
                configured,
                expected
            ),
            DiagnosticEvent::ParentLossSuspected { strikes } => {
                defmt::warn!("Parent loss suspected after {} strikes; rejoining", strikes)
            }
            DiagnosticEvent::Anomaly { reason, total } => {
                defmt::warn!("Anomaly reason {} (total {})", reason.code(), total)
            }
            DiagnosticEvent::WakeFailed => defmt::error!("Atomic radio wait failed"),
        }
    }
}

/// The security journal failed before the application took over: restart
/// after the same pause as the application does.
pub async fn persistence_failure(error: SecurityStoreError) -> ! {
    let mut diagnostics = NrfDiagnostics;
    diagnostics.record(DiagnosticEvent::SecurityFailure(error));
    embassy_time::Timer::after_secs(30).await;
    cortex_m::peripheral::SCB::sys_reset()
}

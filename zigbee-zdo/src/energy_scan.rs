//! The energy scan of a `Mgmt_NWK_Update_req` (R22 2.4.3.3.9), done one
//! channel at a time.
//!
//! `ScanCount` asks for that many scans, each with a report of its own. A scan
//! of all 16 channels can take 8 s, and the device hears nothing of its own
//! network while it measures. So the request is only noted, and the runtime
//! has one channel measured at a time. Before the next one the device spends
//! at least as long on its own channel and does its other work.
//!
//! Anybody in the network may ask. So that nobody can keep the device deaf,
//! a pause follows each request, four times as long as the measuring took.

use heapless::Vec;
use zigbee_mac::MacDriver;
use zigbee_types::{ChannelMask, ShortAddress};

use crate::network_mgmt::MgmtNwkUpdateRsp;
use crate::{ZdoLayer, ZdpStatus};

/// Largest `ScanCount` (R22 Table 2-108).
const MAX_SCAN_COUNT: u8 = 5;

/// Shortest pause after a request.
const MIN_PAUSE_US: u32 = 5_000_000;

/// The scan being worked on, and the time to stay on the own channel.
#[derive(Debug, Default)]
pub(crate) struct EnergyScans {
    scan: Option<EnergyScan>,
    /// Nothing is measured for `rest_us` from `rest_since_us` on; 0: no rest.
    rest_since_us: u32,
    rest_us: u32,
}

#[derive(Debug)]
struct EnergyScan {
    requester: ShortAddress,
    tsn: u8,
    duration: u8,
    /// Scans still to report, the current one included.
    scans: u8,
    channels: u32,
    /// Channels measured in the current scan, and what was found there.
    measured: u32,
    energy: Vec<u8, 16>,
    /// Time spent measuring for the whole request, at most 5 x 16 x 507 ms.
    measuring_us: u32,
}

impl<M: MacDriver> ZdoLayer<M> {
    /// Note a scan of `channels`. `Err`: the status to answer with, nothing is
    /// scanned. That is so while another scan runs and in the pause after it.
    pub(crate) fn request_energy_scan(
        &mut self,
        requester: ShortAddress,
        tsn: u8,
        channels: u32,
        duration: u8,
        count: u8,
    ) -> Result<(), ZdpStatus> {
        let channels = channels & ChannelMask::ALL_2_4GHZ.0;
        if channels == 0 {
            return Err(ZdpStatus::InvRequestType);
        }
        if self.energy_scan_active() || self.energy_scan_rests() {
            return Err(ZdpStatus::TableFull);
        }
        self.energy_scans.scan = Some(EnergyScan {
            requester,
            tsn,
            duration,
            scans: count.clamp(1, MAX_SCAN_COUNT),
            channels,
            measured: 0,
            energy: Vec::new(),
            measuring_us: 0,
        });
        Ok(())
    }

    /// Whether [`Self::step_energy_scan`] still has something to measure.
    pub fn energy_scan_active(&self) -> bool {
        self.energy_scans.scan.is_some()
    }

    /// Forget the scan: the requester's network is no longer ours.
    pub fn cancel_energy_scan(&mut self) {
        self.energy_scans = EnergyScans::default();
    }

    /// Whether the device has to stay on its own channel for now.
    fn energy_scan_rests(&mut self) -> bool {
        let now = self.nwk().mac().monotonic_micros();
        let scans = &mut self.energy_scans;
        if now.wrapping_sub(scans.rest_since_us) >= scans.rest_us {
            // Cleared, so that the clock may wrap.
            scans.rest_us = 0;
        }
        scans.rest_us != 0
    }

    /// Measure the next channel if it is time for that, and report when it was
    /// the last of a scan. To be called with every tick of a joined device.
    pub async fn step_energy_scan(&mut self) {
        if self.energy_scan_rests() {
            return;
        }
        let Some(scan) = &self.energy_scans.scan else {
            return;
        };
        let left = scan.channels & !scan.measured;
        let channel = left & left.wrapping_neg();
        let duration = scan.duration;
        let start = self.nwk().mac().monotonic_micros();
        let result = self
            .nwk_mut()
            .nlme_ed_scan(ChannelMask(channel), duration)
            .await;
        let end = self.nwk().mac().monotonic_micros();

        let scans = &mut self.energy_scans;
        let Some(scan) = &mut scans.scan else {
            return;
        };
        scans.rest_since_us = end;
        scans.rest_us = end.wrapping_sub(start);
        scan.measuring_us = scan.measuring_us.saturating_add(scans.rest_us);
        let status = match result {
            Ok(confirm) => {
                // A channel the MAC did not measure is left out of the report.
                if let Some(ed) = confirm.energy_list.first() {
                    let _ = scan.energy.push(ed.energy);
                    scan.measured |= channel;
                } else {
                    scan.channels &= !channel;
                }
                if scan.measured != scan.channels {
                    return;
                }
                ZdpStatus::Success
            }
            Err(error) => {
                log::warn!("[ZDO] ED scan failed: {error:?}");
                scan.energy.clear();
                scan.measured = 0;
                scan.scans = 1;
                ZdpStatus::NotSupported
            }
        };

        let report = MgmtNwkUpdateRsp {
            scanned_channels: core::mem::take(&mut scan.measured),
            energy_values: core::mem::take(&mut scan.energy),
            ..MgmtNwkUpdateRsp::status_only(status)
        };
        let (requester, tsn) = (scan.requester, scan.tsn);
        scan.scans -= 1;
        if scan.scans == 0 || scan.channels == 0 {
            scans.rest_us = scan.measuring_us.saturating_mul(4).max(MIN_PAUSE_US);
            scans.scan = None;
        }
        let mut payload = [0u8; 1 + 10 + 16];
        payload[0] = tsn;
        if let Ok(len) = report.serialize(&mut payload[1..]) {
            // A report that cannot be sent is not repeated: the next scan's
            // follows, and the requester can ask again.
            let _ = self
                .send_response(requester, crate::MGMT_NWK_UPDATE_RSP, &payload[..1 + len])
                .await;
        }
    }
}

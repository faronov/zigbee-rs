//! Signed updates over Zigbee for the always-on End Device (feature
//! `ed-ota`): the boot check of a new image, its trial, and the restart into
//! the next one.
//!
//! The download and the rules of the trial are [`RouterOta`]'s; flash and
//! signature are `esp-ota`'s. This file is what a product writes itself, and
//! the example for one outside this repository.

use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

use embassy_time::{Duration, Instant};
use esp32_zigbee_devkit_product as product;
use esp_hal::rtc_cntl::{Rtc, Rwdt, RwdtStage};
use product::ota::BootCheck;
use router_app::{
    ImageTrial, OtaStep, RouterOta, RouterOtaPolicy, RouterPolicy, StepEvents, TrialVerdict,
};

use crate::{roles::halt, App, FIRMWARE_VERSION};

/// Basic + Identify with the OTA Upgrade client.
pub type Profile = product::profile::EndDeviceOtaProfile;
pub use product::end_device::END_DEVICE_POLICY as POLICY;

const _: () = {
    let policy: &RouterPolicy = &POLICY;
    // A limit would erase the network state before the previous image returns.
    assert!(policy.secure_rejoin_failure_limit == 0);
};

/// Wait after a restart that was prepared or activated without success.
const RESTART_RETRY: Duration = Duration::from_secs(60);

/// An image on trial whose main loop stands still for this long is restarted.
/// Well above the longest pause of a working one: joining a network takes
/// seconds, and a fatal error waits 30 s before its own restart.
const WATCHDOG_PERIOD: esp_hal::time::Duration = esp_hal::time::Duration::from_secs(120);

/// This boot has not confirmed its image yet: whatever stops it has to
/// restart the chip, so that the previous image comes back. Also before
/// [`boot`] has looked: then a bootloader with rollback decides.
static ON_TRIAL: AtomicBool = AtomicBool::new(true);

/// The RTC watchdog, running only during a trial.
fn watchdog() -> Rwdt {
    // SAFETY: nothing else in this image uses the RTC controller, and this
    // file calls it from the main loop only.
    Rtc::new(unsafe { esp_hal::peripherals::LPWR::steal() }).rwdt
}

pub fn on_trial() -> bool {
    ON_TRIAL.load(Relaxed)
}

/// After a panic or a CPU exception, which `esp-backtrace` has printed.
#[no_mangle]
fn custom_halt() -> ! {
    if !on_trial() {
        // Do not loop through boots on a persistent fault. A trial must
        // return to the previous image immediately.
        esp_hal::delay::Delay::new().delay_millis(30_000);
    }
    reset()
}

/// The once-per-boot check. Call it before the network state is opened: an
/// image that was started before and never confirmed must not touch it again.
pub fn boot() {
    match product::ota::check_boot(&mut product::ota::ota_flash()) {
        Ok(BootCheck::RolledBack { slot }) => {
            log::warn!("[OTA] image not confirmed; back to slot {}", slot);
            esp_hal::system::software_reset()
        }
        Ok(BootCheck::PendingVerify { slot }) => {
            log::warn!("[OTA] slot {} on trial", slot);
            let mut watchdog = watchdog();
            watchdog.set_timeout(RwdtStage::Stage0, WATCHDOG_PERIOD);
            watchdog.enable();
            watchdog.feed();
            return;
        }
        Ok(check) => log::info!("[OTA] boot check: {:?}", check),
        // `profile` stops at the same fault, with its reason.
        Err(error) => log::error!("[OTA] boot check failed: {:?}", error),
    }
    ON_TRIAL.store(false, Relaxed);
}

/// The endpoint with this image's version and the trusted keys. Stops if the
/// chip carries another partition table: updates would go nowhere.
pub fn profile() -> Profile {
    product::profile::end_device_ota_profile(FIRMWARE_VERSION, reset).unwrap_or_else(|error| {
        log::error!("[OTA] not available: {:?}", error);
        halt()
    })
}

fn reset() -> ! {
    esp_hal::system::software_reset()
}

/// What [`crate::run`] calls after every step.
pub struct Updates {
    ota: RouterOta,
    /// No restart is tried before.
    retry_at: Instant,
}

impl Updates {
    pub fn new() -> Self {
        let mut ota = RouterOta::new(RouterOtaPolicy::coordinator(product::ENDPOINT), true, reset);
        if on_trial() {
            ota.begin_trial(ImageTrial::WINDOW_MS);
        }
        Self {
            ota,
            retry_at: Instant::now(),
        }
    }

    pub async fn after_step(&mut self, app: &mut App, events: &StepEvents) {
        if on_trial() {
            watchdog().feed();
        }
        let step = self.ota.after_step(app.node_mut(), events).await;

        // A product with more to it than the network asks here whether that
        // works too, for example the link to the device it controls.
        let product_works = true;
        match self.ota.trial_verdict(product_works) {
            TrialVerdict::Wait => {}
            TrialVerdict::Confirm => {
                if self.ota.confirm_image(app.node_mut()) {
                    ON_TRIAL.store(false, Relaxed);
                    watchdog().disable();
                }
            }
            TrialVerdict::RollBack => {
                match product::ota::roll_back(&mut product::ota::ota_flash()) {
                    Ok(slot) => log::warn!("[OTA] image failed its trial; back to {:?}", slot),
                    // The next boot check tries again.
                    Err(error) => log::error!("[OTA] rollback failed: {:?}", error),
                }
                reset()
            }
        }

        // ... and here whether a restart is welcome now.
        let may_restart = true;
        if step == OtaStep::RestartReady && may_restart && Instant::now() >= self.retry_at {
            self.retry_at = Instant::now() + RESTART_RETRY;
            match app.prepare_restart().await {
                // Returns only if the image could not be activated.
                Ok(prepared) => {
                    self.ota.restart(app.node_mut(), prepared);
                }
                Err(error) => log::warn!("[OTA] restart put off: {:?}", error),
            }
        }
    }
}

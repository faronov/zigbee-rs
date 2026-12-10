//! The NCP status light ([`ncp_coordinator_app::status`]) on the board's
//! LEDs. Seen on a PCA10059 (2026-12-10).
//!
//! PCA10059 (`pca10059`): LED2 (RGB) shows `NcpStatus::rgb`: red no host
//! session, blue a session without a network, green the network up,
//! blinking white while joining is permitted. LED1 (green) flashes on radio
//! frames received or transmitted, rate limited by `ActivityFlash`
//! (25 ms on, at least 40 ms dark), so a burst flickers. The NCP loop
//! reports changes (`StatusLeds::set_status`,
//! `StatusLeds::radio_activity`, from the MAC's RX/TX counters, which the
//! RADIO handler already keeps) and its `poll` hook renders the pattern
//! (`StatusLeds::render`): GPIO writes from the main task only, nothing
//! in an interrupt, nothing blocking.
//!
//! Other boards: [`ENABLED`] is `false` and [`StatusLeds`] does nothing
//! (the composition root then never derives a status).

/// Whether this board shows the NCP status.
pub const ENABLED: bool = cfg!(feature = "pca10059");

#[cfg(feature = "pca10059")]
pub use pca10059::StatusLeds;

#[cfg(feature = "pca10059")]
mod pca10059 {
    use embassy_nrf::gpio::{Level, Output};
    use embassy_nrf::peripherals::{P0_06, P0_08, P0_12, P1_09};
    use ncp_coordinator_app::status::{ActivityFlash, NcpStatus, Rgb};

    use crate::board;

    /// LED1 (activity) and LED2 (status) of the PCA10059.
    pub struct StatusLeds {
        activity: Output<'static>,
        red: Output<'static>,
        green: Output<'static>,
        blue: Output<'static>,
        status: NcpStatus,
        flash: ActivityFlash,
        /// What the pins show now (`None`: not written yet).
        shown: Option<(Rgb, bool)>,
    }

    impl StatusLeds {
        /// LED1 P0.06; LED2 red P0.08, green P1.09, blue P0.12; all off.
        pub fn new(led1: P0_06, red: P0_08, green: P1_09, blue: P0_12) -> Self {
            Self {
                activity: board::status_led(led1),
                red: board::led2_red(red),
                green: board::led2_green(green),
                blue: board::led2_blue(blue),
                status: NcpStatus::NoHost,
                flash: ActivityFlash::new(),
                shown: None,
            }
        }

        pub fn set_status(&mut self, status: NcpStatus) {
            self.status = status;
        }

        /// Radio frames were received or transmitted.
        pub fn radio_activity(&mut self) {
            self.flash.trigger();
        }

        /// Show the patterns at `now_ms` (writes only on a change).
        pub fn render(&mut self, now_ms: u32) {
            let shown = (self.status.rgb(now_ms), self.flash.update(now_ms));
            if self.shown == Some(shown) {
                return;
            }
            self.shown = Some(shown);
            let (rgb, lit) = shown;
            drive(&mut self.red, rgb.red, board::LED2_ACTIVE_LOW);
            drive(&mut self.green, rgb.green, board::LED2_ACTIVE_LOW);
            drive(&mut self.blue, rgb.blue, board::LED2_ACTIVE_LOW);
            drive(&mut self.activity, lit, board::STATUS_LED_ACTIVE_LOW);
        }
    }

    fn drive(pin: &mut Output<'static>, on: bool, active_low: bool) {
        pin.set_level(Level::from(on != active_low));
    }
}

/// A board without a status light: nothing to drive.
#[cfg(not(feature = "pca10059"))]
pub struct StatusLeds;

#[cfg(not(feature = "pca10059"))]
impl StatusLeds {
    pub fn set_status(&mut self, _status: ncp_coordinator_app::NcpStatus) {}
    pub fn radio_activity(&mut self) {}
    pub fn render(&mut self, _now_ms: u32) {}
}

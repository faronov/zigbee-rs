//! Status indication (an LED) from the NCP's own state.
//!
//! [`NcpStatus`] is derived from what the NCP already tracks: the ZRHP host
//! session ([`crate::Ncp::host_ready`]: link established and negotiated;
//! a keepalive timeout or a host reset takes it down), the network
//! ([`CoordinatorPort::state`](crate::CoordinatorPort::state)) and the
//! permit-join time left
//! ([`CoordinatorPort::permit_join_remaining_s`](crate::CoordinatorPort::permit_join_remaining_s)).
//! Radio activity is the platform's own frame counter
//! ([`NcpPlatform::radio_frames`](crate::NcpPlatform::radio_frames)).
//!
//! A product opts in through [`NcpHooks`](crate::NcpHooks): with
//! `const STATUS: bool = true` the NCP loop derives the status every pass
//! and calls `NcpHooks::status` when it changes and
//! `NcpHooks::radio_activity` when the frame counter moved. Without it
//! (the default) nothing is derived or read.
//!
//! [`NcpStatus::rgb`] and [`ActivityFlash`] are the light patterns a
//! product can render from those calls (wrapping millisecond time); they
//! touch no hardware.

use crate::port::NetworkState;

/// What the NCP is doing, most significant last.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NcpStatus {
    /// No ZRHP host session.
    NoHost,
    /// A host session, no network running.
    HostNoNetwork,
    /// The network is up.
    NetworkUp,
    /// The network is up and permits joining.
    PermitJoin,
}

/// An RGB light's channels (on = lit).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rgb {
    pub red: bool,
    pub green: bool,
    pub blue: bool,
}

impl Rgb {
    pub const OFF: Self = Self::new(false, false, false);
    pub const RED: Self = Self::new(true, false, false);
    pub const GREEN: Self = Self::new(false, true, false);
    pub const BLUE: Self = Self::new(false, false, true);
    pub const WHITE: Self = Self::new(true, true, true);

    pub const fn new(red: bool, green: bool, blue: bool) -> Self {
        Self { red, green, blue }
    }
}

/// Half period of the permit-join blink: white for this long, then off.
pub const PERMIT_JOIN_BLINK_MS: u32 = 250;

impl NcpStatus {
    /// The status of an NCP whose host session is `host_ready`, whose
    /// network is `network` and which permits joining for `permit_join_s`
    /// more seconds. The network is shown only within a host session; an
    /// open permit join overrides a running network.
    pub const fn derive(host_ready: bool, network: NetworkState, permit_join_s: u8) -> Self {
        match (host_ready, network) {
            (false, _) => Self::NoHost,
            (true, NetworkState::Up) if permit_join_s != 0 => Self::PermitJoin,
            (true, NetworkState::Up) => Self::NetworkUp,
            (true, _) => Self::HostNoNetwork,
        }
    }

    /// The colour at `now_ms`: red without a host session, blue with a
    /// session and no network, green with the network up, white blinking
    /// ([`PERMIT_JOIN_BLINK_MS`]) while joining is permitted.
    pub const fn rgb(self, now_ms: u32) -> Rgb {
        match self {
            Self::NoHost => Rgb::RED,
            Self::HostNoNetwork => Rgb::BLUE,
            Self::NetworkUp => Rgb::GREEN,
            Self::PermitJoin if (now_ms / PERMIT_JOIN_BLINK_MS) & 1 == 0 => Rgb::WHITE,
            Self::PermitJoin => Rgb::OFF,
        }
    }
}

/// How long one activity flash is lit.
pub const ACTIVITY_ON_MS: u32 = 25;
/// Least dark time between two activity flashes, so a burst flickers
/// instead of holding the light on.
pub const ACTIVITY_GAP_MS: u32 = 40;

/// A rate-limited activity light: one [`ACTIVITY_ON_MS`] flash per
/// [`trigger`](Self::trigger), at least [`ACTIVITY_GAP_MS`] dark between
/// flashes. Triggers while lit merge into that flash; a trigger in the gap
/// flashes once the gap is over. Continuous activity therefore flickers at
/// `ON + GAP`. Wrapping millisecond time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActivityFlash {
    /// When the current flash started.
    lit_at: Option<u32>,
    /// When the last flash ended (`None`: none yet).
    dark_at: Option<u32>,
    /// A trigger is waiting for the gap to pass.
    pending: bool,
}

impl Default for ActivityFlash {
    fn default() -> Self {
        Self::new()
    }
}

impl ActivityFlash {
    pub const fn new() -> Self {
        Self {
            lit_at: None,
            dark_at: None,
            pending: false,
        }
    }

    /// Activity happened (any number of frames since the last call).
    pub fn trigger(&mut self) {
        if self.lit_at.is_none() {
            self.pending = true;
        }
    }

    /// Advance to `now_ms`; whether the light is lit.
    pub fn update(&mut self, now_ms: u32) -> bool {
        if let Some(lit_at) = self.lit_at {
            if now_ms.wrapping_sub(lit_at) < ACTIVITY_ON_MS {
                return true;
            }
            self.lit_at = None;
            self.dark_at = Some(lit_at.wrapping_add(ACTIVITY_ON_MS));
        }
        let gap_over = self
            .dark_at
            .is_none_or(|dark_at| now_ms.wrapping_sub(dark_at) >= ACTIVITY_GAP_MS);
        if self.pending && gap_over {
            self.pending = false;
            self.lit_at = Some(now_ms);
            return true;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_follows_session_network_and_permit_join() {
        use NetworkState::{FormedDown, Up};
        // No session: red whatever the network does.
        for network in [NetworkState::None, FormedDown, Up] {
            assert_eq!(NcpStatus::derive(false, network, 0), NcpStatus::NoHost);
            assert_eq!(NcpStatus::derive(false, network, 60), NcpStatus::NoHost);
        }
        assert_eq!(
            NcpStatus::derive(true, NetworkState::None, 0),
            NcpStatus::HostNoNetwork
        );
        assert_eq!(
            NcpStatus::derive(true, FormedDown, 0),
            NcpStatus::HostNoNetwork
        );
        assert_eq!(NcpStatus::derive(true, Up, 0), NcpStatus::NetworkUp);
        // Permit join overrides the running network, and ends with it.
        assert_eq!(NcpStatus::derive(true, Up, 1), NcpStatus::PermitJoin);
        assert_eq!(NcpStatus::derive(true, Up, 254), NcpStatus::PermitJoin);
        assert_eq!(NcpStatus::derive(true, Up, 0), NcpStatus::NetworkUp);
        // A stale permit-join count without a running network is not shown.
        assert_eq!(
            NcpStatus::derive(true, FormedDown, 30),
            NcpStatus::HostNoNetwork
        );
    }

    #[test]
    fn colours_and_permit_join_blink() {
        for now in [0, 1_000, u32::MAX] {
            assert_eq!(NcpStatus::NoHost.rgb(now), Rgb::RED);
            assert_eq!(NcpStatus::HostNoNetwork.rgb(now), Rgb::BLUE);
            assert_eq!(NcpStatus::NetworkUp.rgb(now), Rgb::GREEN);
        }
        let blink = NcpStatus::PermitJoin;
        assert_eq!(blink.rgb(0), Rgb::WHITE);
        assert_eq!(blink.rgb(PERMIT_JOIN_BLINK_MS - 1), Rgb::WHITE);
        assert_eq!(blink.rgb(PERMIT_JOIN_BLINK_MS), Rgb::OFF);
        assert_eq!(blink.rgb(2 * PERMIT_JOIN_BLINK_MS - 1), Rgb::OFF);
        assert_eq!(blink.rgb(2 * PERMIT_JOIN_BLINK_MS), Rgb::WHITE);
    }

    #[test]
    fn single_activity_is_one_flash() {
        let mut flash = ActivityFlash::new();
        assert!(!flash.update(1_000));
        flash.trigger();
        assert!(flash.update(1_000));
        assert!(flash.update(1_000 + ACTIVITY_ON_MS - 1));
        assert!(!flash.update(1_000 + ACTIVITY_ON_MS));
        // Nothing more without another trigger.
        assert!(!flash.update(5_000));
    }

    #[test]
    fn triggers_while_lit_merge_into_the_flash() {
        let mut flash = ActivityFlash::new();
        flash.trigger();
        assert!(flash.update(0));
        flash.trigger();
        flash.trigger();
        assert!(flash.update(10));
        assert!(!flash.update(ACTIVITY_ON_MS));
        assert!(!flash.update(ACTIVITY_ON_MS + 2 * ACTIVITY_GAP_MS));
    }

    #[test]
    fn continuous_activity_flickers() {
        let mut flash = ActivityFlash::new();
        let mut lit = [false; 200];
        // A frame every millisecond for 200 ms.
        for (now, lit) in lit.iter_mut().enumerate() {
            flash.trigger();
            *lit = flash.update(now as u32);
        }
        let period = (ACTIVITY_ON_MS + ACTIVITY_GAP_MS) as usize;
        for (now, &lit) in lit.iter().enumerate() {
            assert_eq!(lit, now % period < ACTIVITY_ON_MS as usize, "at {now} ms");
        }
    }

    #[test]
    fn trigger_in_the_gap_waits_for_it() {
        let mut flash = ActivityFlash::new();
        flash.trigger();
        assert!(flash.update(0));
        assert!(!flash.update(ACTIVITY_ON_MS));
        flash.trigger();
        let gap_end = ACTIVITY_ON_MS + ACTIVITY_GAP_MS;
        assert!(!flash.update(gap_end - 1));
        assert!(flash.update(gap_end));
    }

    #[test]
    fn flash_across_the_millisecond_wrap() {
        let mut flash = ActivityFlash::new();
        let start = u32::MAX - 5;
        flash.trigger();
        assert!(flash.update(start));
        assert!(flash.update(start.wrapping_add(ACTIVITY_ON_MS - 1)));
        assert!(!flash.update(start.wrapping_add(ACTIVITY_ON_MS)));
        flash.trigger();
        assert!(!flash.update(start.wrapping_add(ACTIVITY_ON_MS + ACTIVITY_GAP_MS - 1)));
        assert!(flash.update(start.wrapping_add(ACTIVITY_ON_MS + ACTIVITY_GAP_MS)));
    }
}

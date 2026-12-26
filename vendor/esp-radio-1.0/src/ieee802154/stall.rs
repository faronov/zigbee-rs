//! When a transmission started from the radio interrupts has stalled (local
//! patch `ieee802154-triggered-watchdog`, see `LOCAL-PATCHES.md`). No hardware
//! access: product host tests source-link this file.

/// Its interrupt is overdue after this long: the longest frame takes 4.3 ms.
pub(crate) const LIMIT_US: u64 = 10_000;

/// What waits for an interrupt that does not come.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Stalled {
    /// The timer that starts the frame.
    Countdown,
    /// The end of the frame.
    OnAir,
}

/// `target_us`: when the running countdown ends. `fired_us`: when the frame on
/// the air was started.
pub(crate) fn stalled(
    target_us: Option<u64>,
    fired_us: Option<u64>,
    now_us: u64,
) -> Option<Stalled> {
    let overdue =
        |since: Option<u64>| since.is_some_and(|since| now_us.saturating_sub(since) > LIMIT_US);
    if overdue(target_us) {
        Some(Stalled::Countdown)
    } else if overdue(fired_us) {
        Some(Stalled::OnAir)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_countdown_and_a_frame_are_given_up_only_when_overdue() {
        assert_eq!(stalled(None, None, u64::MAX), None);
        // Counting down for 20 ms is what it is for.
        assert_eq!(stalled(Some(20_000), None, 0), None);
        assert_eq!(stalled(Some(20_000), None, 20_000 + LIMIT_US), None);
        assert_eq!(
            stalled(Some(20_000), None, 20_001 + LIMIT_US),
            Some(Stalled::Countdown)
        );
        assert_eq!(stalled(None, Some(500), 500 + LIMIT_US), None);
        assert_eq!(
            stalled(None, Some(500), 501 + LIMIT_US),
            Some(Stalled::OnAir)
        );
    }
}

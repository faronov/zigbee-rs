//! When an installed image has proven itself, and when it has not.
//!
//! A bootloader (or the product's own boot check) starts a new image on
//! trial: until the image is confirmed, the previous one can come back.
//! [`ImageTrial`] is the decision, without flash and without a clock of its
//! own. The application classifies what it sees on the network as
//! [`TrialEvidence`]; the product carries out the [`TrialVerdict`].

/// One observation about the running image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrialEvidence {
    /// A completed exchange with the network: the image sends, receives and
    /// has working keys.
    Proven,
    /// A sign of life that does not prove both directions, for example a
    /// network state restored without a radio exchange. It confirms the
    /// image only if nothing withdraws it for the whole window.
    Weak,
    /// The network connection is failing: weak evidence no longer counts.
    Withdrawn,
    /// The image cannot keep the previous image's network state.
    Fatal,
}

/// What the caller must do with the running, unconfirmed image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrialVerdict {
    /// Keep waiting for evidence.
    Wait,
    /// The image has proven itself: confirm it to the bootloader.
    Confirm,
    /// The image failed: select the previous one and reset.
    RollBack,
}

/// The trial of one boot of an unconfirmed image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageTrial {
    deadline_ms: u64,
    weak: bool,
}

impl ImageTrial {
    /// How long an image with only weak evidence must run before it is
    /// confirmed, and how long an image without any may run before it is
    /// rolled back. Covers several secured rejoins at the usual retry
    /// intervals.
    pub const WINDOW_MS: u64 = 15 * 60 * 1_000;

    /// Start a trial of `window_ms` at `now_ms` of a monotonic clock.
    pub const fn new(now_ms: u64, window_ms: u64) -> Self {
        Self {
            deadline_ms: now_ms.saturating_add(window_ms),
            weak: false,
        }
    }

    /// Account for one observation. [`TrialEvidence::Proven`] and
    /// [`TrialEvidence::Fatal`] decide at once; the caller acts on the
    /// verdict, it is not remembered.
    pub fn observe(&mut self, evidence: TrialEvidence) -> TrialVerdict {
        match evidence {
            TrialEvidence::Proven => TrialVerdict::Confirm,
            TrialEvidence::Weak => {
                self.weak = true;
                TrialVerdict::Wait
            }
            TrialEvidence::Withdrawn => {
                self.weak = false;
                TrialVerdict::Wait
            }
            TrialEvidence::Fatal => TrialVerdict::RollBack,
        }
    }

    /// Check the deadline.
    pub fn poll(&self, now_ms: u64) -> TrialVerdict {
        if now_ms < self.deadline_ms {
            TrialVerdict::Wait
        } else if self.weak {
            TrialVerdict::Confirm
        } else {
            TrialVerdict::RollBack
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proof_and_failure_decide_at_once() {
        let mut trial = ImageTrial::new(0, 1_000);
        assert_eq!(trial.observe(TrialEvidence::Proven), TrialVerdict::Confirm);
        assert_eq!(trial.observe(TrialEvidence::Fatal), TrialVerdict::RollBack);
        assert_eq!(trial.poll(999), TrialVerdict::Wait);
    }

    #[test]
    fn weak_evidence_must_last_until_the_deadline() {
        let mut trial = ImageTrial::new(500, 1_000);
        assert_eq!(trial.observe(TrialEvidence::Weak), TrialVerdict::Wait);
        assert_eq!(trial.poll(1_499), TrialVerdict::Wait);
        assert_eq!(trial.poll(1_500), TrialVerdict::Confirm);
        assert_eq!(trial.observe(TrialEvidence::Withdrawn), TrialVerdict::Wait);
        assert_eq!(trial.poll(1_500), TrialVerdict::RollBack);
    }

    #[test]
    fn no_evidence_rolls_back_at_the_deadline() {
        let trial = ImageTrial::new(0, ImageTrial::WINDOW_MS);
        assert_eq!(trial.poll(ImageTrial::WINDOW_MS - 1), TrialVerdict::Wait);
        assert_eq!(trial.poll(ImageTrial::WINDOW_MS), TrialVerdict::RollBack);
        let trial = ImageTrial::new(u64::MAX, 1);
        assert_eq!(trial.poll(u64::MAX), TrialVerdict::RollBack);
    }
}

//! Why the radio did not start a transmission that begins with a clear
//! channel assessment (local patch `ieee802154-cca`, see `LOCAL-PATCHES.md`).
//! No hardware access: product host tests source-link this file.

/// The clear channel assessment refused the transmission: nothing was sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CcaRefusal {
    /// The energy on the channel was at or above the threshold.
    Busy,
    /// The radio could not measure.
    Failed,
}

impl CcaRefusal {
    /// `tx_abort_status` values (ESP-IDF v5.5.1
    /// `ieee802154_ll_tx_abort_reason_t`).
    pub(crate) const FAILED: u8 = 24;
    pub(crate) const BUSY: u8 = 25;

    /// The refusal behind a TX_ABORT with this `tx_abort_status`; `None` for
    /// every other end of a transmission.
    pub(crate) const fn from_abort(reason: u8) -> Option<Self> {
        match reason {
            Self::BUSY => Some(Self::Busy),
            Self::FAILED => Some(Self::Failed),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_two_cca_aborts_are_refusals() {
        for reason in 0..=u8::MAX {
            let expected = match reason {
                24 => Some(CcaRefusal::Failed),
                25 => Some(CcaRefusal::Busy),
                // No ACK (16), stopped (17), no grant (18), security (19)...
                _ => None,
            };
            assert_eq!(CcaRefusal::from_abort(reason), expected, "{reason}");
        }
    }
}

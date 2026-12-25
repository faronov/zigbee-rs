//! Data polls from devices that are not this parent's children
//! (R22 §3.6.10.4).
//!
//! A parent can lose a child that still believes in it: a restored or
//! replaced coordinator, a reset, a child aged out. Its polls are still
//! acknowledged by the radio, which the child takes as "the parent remembers
//! me", so it never looks for a new parent. R22 has the parent answer such a
//! poll with a Leave request asking it to rejoin.
//!
//! The Leave reaches a sleepy device only after an ACK with Frame Pending = 1,
//! and a radio that acknowledges by itself has already said 0 to the poll that
//! revealed the device. So that poll only *arms* Frame Pending for its source,
//! and the Leave is built when a later poll was acknowledged with it, however
//! long the device sleeps in between: no frame is held, no counter used before.
//!
//! A poll carries no proof of who sent it. [`StrayPolls`] therefore bounds what
//! polls can cost: a few devices at a time, a growing pause per device and a
//! budget for all of them.

use zigbee_types::ShortAddress;

/// Devices followed at once.
const SLOTS: usize = crate::ncp_capacity_tier(4, 8, 4);

/// Every Leave costs this many seconds of the common budget, which holds
/// [`BUDGET_SECS`]: 8 Leaves at once, then one every 15 s.
const LEAVE_COST_SECS: u16 = 15;
const BUDGET_SECS: u16 = 8 * LEAVE_COST_SECS;

/// Seconds before a device that was asked to rejoin is asked again, doubled
/// for each Leave up to `<< MAX_BACKOFF` (64 min).
const PAUSE_SECS: u16 = 60;
const MAX_BACKOFF: u8 = 6;

/// An armed device that has not polled for this long makes room for another.
const ARMED_KEEP_SECS: u16 = 15 * 60;

/// No device: the coordinator polls nobody.
const FREE: ShortAddress = ShortAddress(0);

#[derive(Debug, Clone, Copy)]
struct Slot {
    address: ShortAddress,
    /// Seconds until another device may take the slot.
    keep: u16,
    /// Seconds until the device is asked to rejoin again.
    pause: u16,
    /// Leaves sent to it.
    leaves: u8,
    /// Frame Pending is set for it.
    armed: bool,
}

impl Slot {
    const EMPTY: Self = Self {
        address: FREE,
        keep: 0,
        pause: 0,
        leaves: 0,
        armed: false,
    };
}

/// What to do about one poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum StrayAction {
    Ignore,
    /// Set Frame Pending for the source, after clearing it for `displaced`.
    Arm {
        displaced: Option<ShortAddress>,
    },
    /// Its receiver is on: send the Leave.
    Leave,
}

pub(crate) struct StrayPolls {
    slots: [Slot; SLOTS],
    /// Seconds of the budget used up; they run off with time.
    spent_secs: u16,
}

impl StrayPolls {
    /// All zeros.
    pub(crate) const fn new() -> Self {
        Self {
            slots: [Slot::EMPTY; SLOTS],
            spent_secs: 0,
        }
    }

    #[inline(never)]
    pub(crate) fn age(&mut self, elapsed_secs: u16) {
        for slot in &mut self.slots {
            slot.keep = slot.keep.saturating_sub(elapsed_secs);
            slot.pause = slot.pause.saturating_sub(elapsed_secs);
        }
        self.spent_secs = self.spent_secs.saturating_sub(elapsed_secs);
    }

    /// `acked_without_frame_pending` and `ack_frame_pending` as in
    /// [`ChildPoll`](crate::ChildPoll). A MAC that does not report the ACK's
    /// bit is trusted to have used the one armed before.
    pub(crate) fn poll(
        &mut self,
        address: ShortAddress,
        acked_without_frame_pending: bool,
        ack_frame_pending: Option<bool>,
    ) -> StrayAction {
        let mut displaced = None;
        if self.slot_mut(address).is_none() {
            let mut free = self.slot_mut(FREE);
            if free.is_none() {
                free = self.slots.iter_mut().find(|slot| slot.keep == 0);
            }
            let Some(slot) = free else {
                return StrayAction::Ignore;
            };
            displaced = slot.armed.then_some(slot.address);
            *slot = Slot {
                address,
                ..Slot::EMPTY
            };
        }
        let Some(slot) = self.slot_mut(address).filter(|slot| slot.pause == 0) else {
            return StrayAction::Ignore;
        };
        let was_armed = slot.armed;
        slot.armed = true;
        slot.keep = ARMED_KEEP_SECS;
        let listening = ack_frame_pending.unwrap_or(was_armed && !acked_without_frame_pending);
        if !listening {
            return StrayAction::Arm { displaced };
        }
        if self.spent_secs > BUDGET_SECS - LEAVE_COST_SECS {
            return StrayAction::Ignore;
        }
        self.spent_secs += LEAVE_COST_SECS;
        StrayAction::Leave
    }

    /// The device acknowledged its Leave: pause.
    #[inline(never)]
    pub(crate) fn leave_sent(&mut self, address: ShortAddress) {
        if let Some(slot) = self.slot_mut(address) {
            slot.armed = false;
            slot.keep = PAUSE_SECS;
            slot.pause = PAUSE_SECS << slot.leaves;
            slot.leaves = (slot.leaves + 1).min(MAX_BACKOFF);
        }
    }

    /// The device is a child (again), or could not be armed.
    #[inline(never)]
    pub(crate) fn forget(&mut self, address: ShortAddress) {
        if let Some(slot) = self.slot_mut(address) {
            *slot = Slot::EMPTY;
        }
    }

    /// Give up one armed device, whose Frame Pending entry a child needs.
    pub(crate) fn yield_armed(&mut self) -> Option<ShortAddress> {
        let slot = self.slots.iter_mut().find(|slot| slot.armed)?;
        let address = slot.address;
        *slot = Slot::EMPTY;
        Some(address)
    }

    #[inline(never)]
    fn slot_mut(&mut self, address: ShortAddress) -> Option<&mut Slot> {
        self.slots.iter_mut().find(|slot| slot.address == address)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: ShortAddress = ShortAddress(0x2001);

    /// Poll as an exact radio reports it: Frame Pending as armed before.
    fn exact(polls: &mut StrayPolls, address: ShortAddress, armed: bool) -> StrayAction {
        polls.poll(address, !armed, Some(armed))
    }

    #[test]
    fn a_device_that_ignores_its_leave_is_asked_ever_less_often() {
        let mut polls = StrayPolls::new();
        let mut armed = false;
        let mut leaves = std::vec::Vec::new();
        // A poll every second for a day.
        for second in 0..86_400u32 {
            match exact(&mut polls, A, armed) {
                StrayAction::Arm { .. } => armed = true,
                StrayAction::Leave => {
                    polls.leave_sent(A);
                    armed = false;
                    leaves.push(second);
                }
                StrayAction::Ignore => {}
            }
            polls.age(1);
        }
        let gaps: std::vec::Vec<u32> = leaves.windows(2).map(|w| w[1] - w[0]).collect();
        assert_eq!(&gaps[..4], [61, 121, 241, 481], "{gaps:?}");
        assert!(gaps[6..].iter().all(|gap| *gap == 3841), "{gaps:?}");
    }

    #[test]
    fn many_addresses_share_one_budget() {
        let mut polls = StrayPolls::new();
        let mut sent = 0u32;
        // Every second a new address polls until it got its Leave.
        for second in 0..3_600u32 {
            let address = ShortAddress(0x1000 + second as u16);
            if matches!(exact(&mut polls, address, false), StrayAction::Arm { .. })
                && exact(&mut polls, address, true) == StrayAction::Leave
            {
                polls.leave_sent(address);
                sent += 1;
            }
            polls.age(1);
        }
        assert!(
            sent > 0 && sent <= u32::from(BUDGET_SECS + 3_600) / u32::from(LEAVE_COST_SECS),
            "{sent}"
        );
    }

    #[test]
    fn a_device_that_never_acknowledges_its_leave_costs_no_more_than_the_budget() {
        let mut polls = StrayPolls::new();
        exact(&mut polls, A, false);
        let mut sent = 0u32;
        // Four polls a second for an hour, no `leave_sent`.
        for quarter in 0..4 * 3_600u32 {
            if exact(&mut polls, A, true) == StrayAction::Leave {
                sent += 1;
            }
            if quarter % 4 == 3 {
                polls.age(1);
            }
        }
        assert!(
            (240..=248).contains(&sent),
            "8 at once, then one every 15 s: {sent}"
        );
    }

    #[test]
    fn a_device_that_sleeps_for_hours_keeps_its_slot_while_nobody_needs_it() {
        let mut polls = StrayPolls::new();
        assert_eq!(
            exact(&mut polls, A, false),
            StrayAction::Arm { displaced: None }
        );
        polls.age(4 * 3_600);
        assert_eq!(exact(&mut polls, A, true), StrayAction::Leave);
    }

    #[test]
    fn a_full_table_waits_for_a_stale_device_and_disarms_it() {
        let mut polls = StrayPolls::new();
        for index in 0..SLOTS as u16 {
            exact(&mut polls, ShortAddress(0x3000 + index), false);
            polls.age(1);
        }
        assert_eq!(exact(&mut polls, A, false), StrayAction::Ignore);
        polls.age(ARMED_KEEP_SECS - SLOTS as u16);
        assert_eq!(
            exact(&mut polls, A, false),
            StrayAction::Arm {
                displaced: Some(ShortAddress(0x3000))
            }
        );
    }

    #[test]
    fn a_mac_that_does_not_report_its_ack_is_served_at_the_second_poll() {
        let mut polls = StrayPolls::new();
        assert_eq!(
            polls.poll(A, false, None),
            StrayAction::Arm { displaced: None }
        );
        assert_eq!(polls.poll(A, false, None), StrayAction::Leave);
    }
}

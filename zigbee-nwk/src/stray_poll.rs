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
//!
//! Nor does the Leave say whom it is for (R22 §3.6.10.4.1: no destination IEEE
//! address): a router that uses the same short address would obey it as well.
//! So no Leave goes to an address that another device may hold
//! (`NwkLayer::stray_poll_leave`), and none at all while the parent cannot
//! know: for [`QUIET_SECS`] after its network started or an address conflict.
//!
//! A child that was removed on purpose and never took its Leave is not asked
//! back: the same mechanism completes the removal ([`StrayPolls::note_removed`]).

use crate::ChildPoll;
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

/// A device waiting for its second poll keeps its slot this long, whoever
/// else polls: longer than the slowest usual poll, or a few devices that poll
/// rarely would push each other out for ever.
const WAITING_KEEP_SECS: u16 = 2 * 60 * 60;

/// Twelve Link Status periods: the routers around are known again.
const QUIET_SECS: u8 = 180;

/// Removals remembered; the oldest gives way.
const REMOVED: usize = 8;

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
    /// Frame Pending is set for it: the MAC's entry is this slot's until the
    /// MAC has cleared it.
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
    /// Set Frame Pending for the source, then [`StrayPolls::set_armed`].
    Arm,
    /// The source can have the slot of this device, whose Frame Pending has
    /// to be cleared first.
    Displace(ShortAddress),
    /// Its receiver is on: send the Leave.
    Leave,
}

pub(crate) struct StrayPolls {
    slots: [Slot; SLOTS],
    /// Seconds of the budget used up; they run off with time.
    spent_secs: u16,
    /// Seconds until the first Leave.
    quiet_secs: u8,
    /// Children removed on purpose that never took their Leave, newest first.
    removed: [ShortAddress; REMOVED],
}

impl StrayPolls {
    pub(crate) const fn new() -> Self {
        Self {
            slots: [Slot::EMPTY; SLOTS],
            spent_secs: 0,
            quiet_secs: QUIET_SECS,
            removed: [FREE; REMOVED],
        }
    }

    #[inline(never)]
    pub(crate) fn age(&mut self, elapsed_secs: u16) {
        for slot in &mut self.slots {
            slot.keep = slot.keep.saturating_sub(elapsed_secs);
            slot.pause = slot.pause.saturating_sub(elapsed_secs);
        }
        self.spent_secs = self.spent_secs.saturating_sub(elapsed_secs);
        self.quiet_secs = self.quiet_secs.saturating_sub(elapsed_secs.min(255) as u8);
    }

    /// Whose address is whose has to be learned (again): no Leave meanwhile.
    pub(crate) fn hold_off(&mut self) {
        self.quiet_secs = QUIET_SECS;
    }

    /// A MAC that does not report the bit of its ACK is trusted to have used
    /// the one armed before.
    pub(crate) fn poll(&mut self, address: ShortAddress, poll: &ChildPoll) -> StrayAction {
        if self.quiet_secs != 0 {
            return StrayAction::Ignore;
        }
        if self.slot_mut(address).is_none() {
            let mut free = self.slot_mut(FREE);
            if free.is_none() {
                free = self.slots.iter_mut().find(|slot| slot.keep == 0);
            }
            let Some(slot) = free else {
                return StrayAction::Ignore;
            };
            if slot.armed {
                return StrayAction::Displace(slot.address);
            }
            *slot = Slot {
                address,
                ..Slot::EMPTY
            };
        }
        let Some(slot) = self.slot_mut(address).filter(|slot| slot.pause == 0) else {
            return StrayAction::Ignore;
        };
        slot.keep = WAITING_KEEP_SECS;
        let listening = poll
            .ack_frame_pending
            .unwrap_or(slot.armed && !poll.acked_without_frame_pending);
        if !listening {
            return StrayAction::Arm;
        }
        if self.spent_secs > BUDGET_SECS - LEAVE_COST_SECS {
            return StrayAction::Ignore;
        }
        self.spent_secs += LEAVE_COST_SECS;
        StrayAction::Leave
    }

    /// Whether the MAC now has Frame Pending set for the device.
    #[inline(never)]
    pub(crate) fn set_armed(&mut self, address: ShortAddress, armed: bool) {
        if let Some(slot) = self.slot_mut(address) {
            slot.armed = armed;
        }
    }

    /// The device in slot `index`, if Frame Pending is set for it.
    pub(crate) fn armed(&self, index: usize) -> Option<ShortAddress> {
        let slot = self.slots.get(index)?;
        slot.armed.then_some(slot.address)
    }

    pub(crate) const fn slots() -> usize {
        SLOTS
    }

    /// The device acknowledged its Leave: pause.
    #[inline(never)]
    pub(crate) fn leave_sent(&mut self, address: ShortAddress) {
        if let Some(slot) = self.slot_mut(address) {
            slot.keep = PAUSE_SECS;
            slot.pause = PAUSE_SECS << slot.leaves;
            slot.leaves = (slot.leaves + 1).min(MAX_BACKOFF);
        }
    }

    /// The device is a child (again). Its Frame Pending is not touched.
    #[inline(never)]
    pub(crate) fn forget(&mut self, address: ShortAddress) {
        if let Some(slot) = self.slot_mut(address) {
            *slot = Slot::EMPTY;
        }
        self.forget_removed(address);
    }

    /// The child at `address` was removed and did not take its Leave.
    #[inline(never)]
    pub(crate) fn note_removed(&mut self, address: ShortAddress) {
        self.forget_removed(address);
        self.removed.rotate_right(1);
        self.removed[0] = address;
    }

    pub(crate) fn is_removed(&self, address: ShortAddress) -> bool {
        self.removed.contains(&address)
    }

    /// `address` no longer names the removed device.
    #[inline(never)]
    pub(crate) fn forget_removed(&mut self, address: ShortAddress) {
        for removed in &mut self.removed {
            if *removed == address {
                *removed = FREE;
            }
        }
    }

    /// The network they were removed from is gone.
    pub(crate) fn clear_removed(&mut self) {
        self.removed = [FREE; REMOVED];
    }

    #[inline(never)]
    fn slot_mut(&mut self, address: ShortAddress) -> Option<&mut Slot> {
        self.slots.iter_mut().find(|slot| slot.address == address)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    const A: ShortAddress = ShortAddress(0x2001);

    fn after_the_quiet_time() -> StrayPolls {
        let mut polls = StrayPolls::new();
        polls.age(u16::from(QUIET_SECS));
        polls
    }

    fn slot(polls: &StrayPolls, address: ShortAddress) -> Option<Slot> {
        polls.slots.into_iter().find(|slot| slot.address == address)
    }

    /// A poll as an exact radio reports it, with what the NWK layer does
    /// about it: whether the device was sent a Leave, which it acknowledged.
    fn served(polls: &mut StrayPolls, address: ShortAddress) -> bool {
        let armed = slot(polls, address).is_some_and(|slot| slot.armed);
        let poll = ChildPoll {
            ack_frame_pending: Some(armed),
            ..zigbee_types::MacAddress::Short(zigbee_types::PanId(1), address).into()
        };
        let mut action = polls.poll(address, &poll);
        if let StrayAction::Displace(owner) = action {
            polls.set_armed(owner, false);
            action = polls.poll(address, &poll);
        }
        match action {
            StrayAction::Arm => polls.set_armed(address, true),
            StrayAction::Leave => {
                polls.leave_sent(address);
                polls.set_armed(address, false);
                return true;
            }
            StrayAction::Ignore => {}
            StrayAction::Displace(_) => panic!("displaced twice"),
        }
        false
    }

    #[test]
    fn a_device_that_ignores_its_leave_is_asked_ever_less_often() {
        let mut polls = after_the_quiet_time();
        let mut leaves = Vec::new();
        // A poll every second for a day.
        for second in 0..86_400u32 {
            if served(&mut polls, A) {
                leaves.push(second);
            }
            polls.age(1);
        }
        let gaps: Vec<u32> = leaves.windows(2).map(|w| w[1] - w[0]).collect();
        assert_eq!(&gaps[..4], [61, 121, 241, 481], "{gaps:?}");
        assert!(gaps[6..].iter().all(|gap| *gap == 3841), "{gaps:?}");
    }

    #[test]
    fn many_addresses_share_one_budget() {
        let mut polls = after_the_quiet_time();
        let mut sent = 0u32;
        // Every second a new address polls until it got its Leave.
        for second in 0..3_600u32 {
            let address = ShortAddress(0x1000 + second as u16);
            served(&mut polls, address);
            sent += u32::from(served(&mut polls, address));
            polls.age(1);
        }
        assert!(
            sent > 0 && sent <= u32::from(BUDGET_SECS + 3_600) / u32::from(LEAVE_COST_SECS),
            "{sent}"
        );
    }

    #[test]
    fn a_device_that_never_acknowledges_its_leave_costs_no_more_than_the_budget() {
        let mut polls = after_the_quiet_time();
        served(&mut polls, A);
        let armed = ChildPoll {
            ack_frame_pending: Some(true),
            ..zigbee_types::MacAddress::Short(zigbee_types::PanId(1), A).into()
        };
        let mut sent = 0u32;
        // Four polls a second for an hour, no `leave_sent`.
        for quarter in 0..4 * 3_600u32 {
            if polls.poll(A, &armed) == StrayAction::Leave {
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

    /// Three times more devices than slots, one poll each every 20 minutes,
    /// evenly spread, and none obeys its Leave: every one gets it.
    #[test]
    fn devices_that_poll_rarely_do_not_push_each_other_out() {
        const PERIOD: u32 = 20 * 60;
        let devices = 3 * SLOTS as u32;
        let mut polls = after_the_quiet_time();
        let mut leaves = std::vec![0u32; devices as usize];
        for second in 0..24 * 3_600u32 {
            for index in 0..devices {
                if second % PERIOD == index * PERIOD / devices {
                    let address = ShortAddress(0x3000 + index as u16);
                    leaves[index as usize] += u32::from(served(&mut polls, address));
                }
            }
            polls.age(1);
        }
        assert!(leaves.iter().all(|count| *count > 0), "{leaves:?}");
    }

    #[test]
    fn a_waiting_device_that_never_returns_gives_its_slot_up() {
        let mut polls = after_the_quiet_time();
        for index in 0..SLOTS as u16 {
            served(&mut polls, ShortAddress(0x3000 + index));
        }
        served(&mut polls, A);
        assert!(slot(&polls, A).is_none(), "they were first");
        polls.age(WAITING_KEEP_SECS);
        served(&mut polls, A);
        assert!(slot(&polls, A).is_some_and(|slot| slot.armed));
    }

    #[test]
    fn a_mac_that_does_not_report_its_ack_is_served_at_the_second_poll() {
        let mut polls = after_the_quiet_time();
        let poll = zigbee_types::MacAddress::Short(zigbee_types::PanId(1), A).into();
        assert_eq!(polls.poll(A, &poll), StrayAction::Arm);
        polls.set_armed(A, true);
        assert_eq!(polls.poll(A, &poll), StrayAction::Leave);
    }
}

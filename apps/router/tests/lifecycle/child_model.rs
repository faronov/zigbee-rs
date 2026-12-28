//! A parent and its children, with random events in random order.
//!
//! The devices are modelled on their own: each one knows its address, and
//! changes it only by a frame that really reached it. After every step the
//! parent, its journal and the devices are compared; a quiet phase at the end
//! has to bring them to agree.
//!
//! `CHILD_MODEL_RUNS=first,count` runs other seeds, goes on after a failure
//! and prints the first sequence of every kind of failure.

use super::*;
use zigbee_mac::{CapabilityInfo, MlmeAssociateIndication};
use zigbee_nwk::neighbor::{ChildTxn, NeighborEntry, Relationship};

const DEVICES: usize = 5;
/// Places for children, fewer than there are devices.
const CHILD_SLOTS: usize = 4;
const ROUTERS: [[u8; 8]; 2] = [[0xB1; 8], [0xB2; 8]];
const EVENTS: usize = 28;

/// xorshift64*.
struct Random(u64);

impl Random {
    fn below(&mut self, limit: usize) -> usize {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) as usize % limit
    }

    fn one_in(&mut self, n: usize) -> bool {
        self.below(n) == 0
    }

    fn of<T: Copy>(&mut self, values: &[T]) -> T {
        values[self.below(values.len())]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Off the network. It has the address of before, but does not use it.
    Out,
    /// It asked to rejoin, from its address, and waits for the answer.
    Rejoining { secured: bool },
    /// `proved`: the parent has seen that it has the network key.
    Joined { proved: bool },
}

#[derive(Debug, Clone, Copy)]
struct Device {
    ieee: [u8; 8],
    address: u16,
    sleepy: bool,
    state: State,
    /// It rejoins if it is off the network.
    wants_in: bool,
    /// It takes no new address that it did not ask for.
    stubborn: bool,
    /// It has a new address, and has not said so yet.
    announces: bool,
}

impl Device {
    fn joined(&self) -> bool {
        matches!(self.state, State::Joined { .. })
    }
}

#[derive(Debug, Default)]
struct StoreState {
    table: Option<PersistentChildTable>,
    /// What this step has stored.
    stored: Vec<PersistentChildTable>,
    attempts: u32,
    /// The next store fails, after its record is committed or before.
    fail: Option<bool>,
}

/// Validates like the real journal.
#[derive(Debug, Clone, Default)]
struct ModelStore(Rc<RefCell<StoreState>>);

impl ChildTableStore for ModelStore {
    fn load(&mut self) -> Result<Option<PersistentChildTable>, ChildStoreError> {
        Ok(self.0.borrow().table.clone())
    }

    fn store(&mut self, table: &PersistentChildTable) -> Result<(), ChildStoreError> {
        table.validate()?;
        let mut state = self.0.borrow_mut();
        state.attempts += 1;
        let fail = state.fail.take();
        if fail != Some(false) {
            state.table = Some(table.clone());
            state.stored.push(table.clone());
        }
        match fail {
            Some(_) => Err(ChildStoreError::Hardware),
            None => Ok(()),
        }
    }
}

type App<'a> = ParentRouterApp<
    'a,
    MockMac,
    RamSecurityStateStore,
    TestProfile,
    ModelStore,
    NoStatus,
    TestSupervisor,
    NoDiagnostics,
>;

/// What the parent has for one device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Known {
    address: u16,
    sleepy: bool,
    authenticated: bool,
    txn: ChildTxn,
    departed: bool,
}

impl Known {
    fn left(&self) -> bool {
        matches!(self.txn, ChildTxn::Left { .. })
    }

    fn moving_to(&self) -> Option<u16> {
        match self.txn {
            ChildTxn::Move { new, .. } => Some(new.0),
            _ => None,
        }
    }

    fn removing(&self) -> bool {
        matches!(self.txn, ChildTxn::Remove { .. })
    }
}

fn known(app: &App<'_>, ieee: &[u8; 8]) -> Option<Known> {
    let table = app.node().device().bdb().zdo().nwk().neighbor_table();
    let entry = table
        .children()
        .chain(table.departed())
        .find(|entry| entry.ieee_address == *ieee)?;
    Some(Known {
        address: entry.network_address.0,
        sleepy: !entry.rx_on_when_idle,
        authenticated: entry.relationship == Relationship::Child,
        txn: entry.txn(),
        departed: entry.relationship == Relationship::PreviousChild,
    })
}

fn association_request(ieee: [u8; 8], sleepy: bool) -> MacCommandEvent {
    MacCommandEvent::AssociationRequest(MlmeAssociateIndication {
        device_address: ieee,
        coordinator_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        // Allocate address and security, and the receiver's state.
        capability_info: CapabilityInfo::from_byte(0xC0 | (u8::from(!sleepy) << 3)),
        lqi: 180,
        security_use: false,
    })
}

fn nwk_frame(
    header: (u16, Option<[u8; 8]>, u16, bool),
    secured_by: [u8; 8],
    counter: u32,
    command: &[u8],
) -> MacFrame {
    let (source, source_ieee, destination, secured) = header;
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            security: secured,
            src_ieee_present: source_ieee.is_some(),
            ..Default::default()
        },
        dst_addr: ShortAddress(destination),
        src_addr: ShortAddress(source),
        radius: 1,
        seq_number: counter as u8,
        dst_ieee: None,
        src_ieee: source_ieee,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    if !secured {
        bytes[header_len..header_len + command.len()].copy_from_slice(command);
        return MacFrame::from_slice(&bytes[..header_len + command.len()]).unwrap();
    }
    let security = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: counter,
        source_address: secured_by,
        key_seq_number: 0,
    };
    let aad_len = header_len + security.serialize(&mut bytes[header_len..]);
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], command, &NETWORK_KEY, &security)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

/// One frame to the parent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Event {
    Nothing,
    /// Another router reports a conflict on this address.
    Conflict(u16),
    /// A router is heard at this address.
    Router(usize, u16),
    Rejoin {
        device: usize,
        address: u16,
        secured: bool,
        sleepy: bool,
    },
    Leave(usize),
    /// A Leave of a device from an address it does not have any more.
    /// `relayed`: another router has passed it on, without its source IEEE.
    LateLeave {
        device: usize,
        address: u16,
        relayed: bool,
    },
    /// The Trust Center has a child removed.
    Remove(usize),
    /// A frame of a joined device, secured with the network key.
    Speak(usize),
    /// It is paired again: joining is open, and it associates.
    Pair(usize),
}

struct World {
    devices: [Device; DEVICES],
    store: ModelStore,
    security: RamSecurityStateStore,
    counter: u32,
    fill: bool,
    /// What reaches a joined device in this step is acknowledged by its radio,
    /// but never gets to its stack.
    deaf: bool,
    /// So many of the frames of this step are not acknowledged, but arrive.
    lost_acks: usize,
    /// Its answer was one of them: the parent may not take it for a child.
    unsure: [bool; DEVICES],
    /// The devices whose answer was queued at the address they asked from.
    asked: Vec<(usize, u16)>,
    /// The addresses of the routers the parent knows.
    routers: Vec<u16>,
    /// Its rejoin was answered in this step.
    answered: [bool; DEVICES],
    /// It was paired again in this step.
    paired: [bool; DEVICES],
    /// It was joined when this step began.
    was_joined: [bool; DEVICES],
    /// The answer to its rejoin went to another device on that address.
    misled: [bool; DEVICES],
    trace: Vec<String>,
}

type Failure = String;

macro_rules! ensure {
    ($condition:expr, $($message:tt)*) => {
        if !$condition {
            return Err(format!($($message)*));
        }
    };
}

impl World {
    fn device_at(&self, address: u16) -> impl Iterator<Item = usize> + '_ {
        (0..DEVICES).filter(move |&index| self.devices[index].address == address)
    }

    fn frame(&mut self, event: Event) -> Option<(u16, MacFrame)> {
        self.counter += 1;
        let counter = self.counter;
        let leave = [
            NwkCommandId::Leave as u8,
            LeaveCommand {
                remove_children: false,
                request: false,
                rejoin: false,
            }
            .serialize(),
        ];
        Some(match event {
            Event::Nothing | Event::Pair(_) => return None,
            Event::Conflict(address) => (0, child_conflict_frame(address, counter)),
            Event::Router(router, address) => {
                let command = [NwkCommandId::LinkStatus as u8, 0x60];
                let header = (address, Some(ROUTERS[router]), 0xFFFC, true);
                (
                    address,
                    nwk_frame(header, ROUTERS[router], counter, &command),
                )
            }
            Event::Rejoin {
                device,
                address,
                secured,
                sleepy,
            } => {
                let device = &mut self.devices[device];
                device.address = address;
                device.sleepy = sleepy;
                device.state = State::Rejoining { secured };
                device.wants_in = true;
                // Allocate address and security, and the receiver's state.
                let capability = 0xC0 | (u8::from(!sleepy) << 3);
                let command = [NwkCommandId::RejoinRequest as u8, capability];
                let header = (address, Some(device.ieee), SHORT_ADDRESS, secured);
                (address, nwk_frame(header, device.ieee, counter, &command))
            }
            Event::Leave(device) => {
                let device = &mut self.devices[device];
                device.state = State::Out;
                device.wants_in = false;
                let header = (device.address, Some(device.ieee), 0xFFFD, true);
                let frame = nwk_frame(header, device.ieee, counter, &leave);
                (device.address, frame)
            }
            Event::LateLeave {
                device,
                address,
                relayed,
            } => {
                let ieee = self.devices[device].ieee;
                if relayed {
                    let header = (address, None, SHORT_ADDRESS, true);
                    (0xA0A0, nwk_frame(header, ROUTERS[0], counter, &leave))
                } else {
                    let header = (address, None, SHORT_ADDRESS, true);
                    (address, nwk_frame(header, ieee, counter, &leave))
                }
            }
            Event::Remove(device) => {
                let ieee = self.devices[device].ieee;
                let frame = remove_device_frame(ieee, counter as u8, counter, counter);
                (0, frame)
            }
            Event::Speak(device) => {
                let device = self.devices[device];
                let command = [NwkCommandId::EdTimeoutRequest as u8, 8, 0];
                let header = (device.address, Some(device.ieee), SHORT_ADDRESS, true);
                let frame = nwk_frame(header, device.ieee, counter, &command);
                (device.address, frame)
            }
        })
    }

    /// One step of the parent, with one frame to it and one poll at most.
    /// `Ok(false)`: the power failed in it.
    fn step(
        &mut self,
        app: &mut App<'_>,
        event: Event,
        poller: Option<usize>,
    ) -> Result<bool, Failure> {
        let before = self.devices.map(|device| known(app, &device.ieee));
        let journal_before = self.store.0.borrow().table.clone();
        let full = {
            let table = app.node().device().bdb().zdo().nwk().neighbor_table();
            table.children().count() + table.departed().count() >= CHILD_SLOTS
        };
        // The answer to its rejoin waits where it polls. There is one at most
        // per address, for the last one that asked from there.
        let answer_waits: [bool; DEVICES] = core::array::from_fn(|index| {
            let address = self.devices[index].address;
            let last = self.asked.iter().rev().find(|asked| asked.1 == address);
            let answer = zigbee_nwk::IndirectFrameKind::RejoinResponse;
            let nwk = app.node().device().bdb().zdo().nwk();
            last.is_some_and(|last| last.0 == index)
                && nwk.has_pending_indirect_kind(ShortAddress(address), answer)
        });
        // Where the parent has heard a router before this step.
        let table = app.node().device().bdb().zdo().nwk().neighbor_table();
        self.routers = table
            .iter()
            .filter(|entry| entry.relationship == Relationship::Sibling)
            .map(|entry| entry.network_address.0)
            .collect();
        let addresses = self.devices.map(|device| device.address);
        // The devices whose new address the parent knows somebody else at.
        let taken: [bool; DEVICES] = core::array::from_fn(|index| {
            let nwk = app.node().device().bdb().zdo().nwk();
            let new = before[index].and_then(|known| known.moving_to());
            new.and_then(|new| nwk.find_ieee_by_short(ShortAddress(new)))
                .is_some_and(|ieee| ieee != self.devices[index].ieee)
        });
        self.was_joined = self.devices.map(|device| device.joined());
        let frame = self.frame(event);
        let poll_address = poller.map(|index| self.devices[index].address);
        self.store.0.borrow_mut().stored.clear();
        self.answered = [false; DEVICES];
        self.paired = [false; DEVICES];
        self.unsure = [false; DEVICES];
        self.misled = [false; DEVICES];
        let fault = self.store.0.borrow().fail.is_some();
        let mac = app.node_mut().device_mut().mac_mut();
        mac.clear_tx_history();
        mac.set_lost_acks(self.lost_acks as u32);
        mac.set_rx_delay_us(u32::MAX);
        if let Some((source, payload)) = frame {
            mac.set_rx_delay_us(0);
            mac.enqueue_rx(McpsDataIndication {
                src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(source)),
                dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
                lqi: 220,
                payload,
                security_use: false,
            });
        }
        if let Some(address) = poll_address {
            mac.enqueue_command_event(data_request(address));
        }
        let paired = mac.association_responses().len();
        if let Event::Pair(device) = event {
            mac.enqueue_command_event(association_request(
                self.devices[device].ieee,
                self.devices[device].sleepy,
            ));
        }

        let result = block_on(app.step());
        if let Event::Pair(index) = event
            && let Some(response) = app
                .node()
                .device()
                .mac()
                .association_responses()
                .get(paired)
            && response.status == AssociationStatus::Success
        {
            // Nothing meant for it before is for it now. One whose removal, or
            // address change, was done in this step before it asked can get
            // that address by chance.
            let address = response.short_address.0;
            ensure!(
                before[index].is_none_or(|known| {
                    !known.authenticated || known.txn != ChildTxn::None || known.address != address
                }),
                "a device that pairs again has its former address: {:?}",
                before[index]
            );
            let device = &mut self.devices[index];
            device.address = address;
            device.state = State::Joined { proved: false };
            device.wants_in = true;
            self.answered[index] = true;
            self.paired[index] = true;
            let known = known(app, &device.ieee);
            ensure!(
                known.is_none_or(|known| !known.removing()),
                "a device that pairs again is still to be removed"
            );
        }
        let journal: Vec<PersistentChildTable> = journal_before
            .into_iter()
            .chain(self.store.0.borrow().stored.iter().cloned())
            .collect();
        let mac = app.node().device().mac();
        ensure!(
            result.is_err() || mac.queued_command_events() == 0,
            "a poll is not served"
        );
        let reported =
            !outbound_aps_command_counters(mac, ApsCommandId::UpdateDevice, false).is_empty();
        let sent: Vec<_> = mac
            .tx_history()
            .iter()
            .enumerate()
            .filter_map(|(index, record)| {
                let (header, payload) = decrypt_outbound_nwk(&record.payload)?;
                let acknowledged = index >= self.lost_acks;
                Some((record.indirect, acknowledged, header, payload))
            })
            .collect();
        // Not one that has another address with this step.
        let table = app.node().device().bdb().zdo().nwk().neighbor_table();
        self.routers
            .retain(|&router| table.find_by_short(ShortAddress(router)).is_some());
        for (indirect, acknowledged, header, payload) in &sent {
            let receivers: Vec<usize> = if *indirect {
                poller.into_iter().collect()
            } else {
                self.device_at(header.dst_addr.0)
                    .filter(|&index| match self.devices[index].state {
                        State::Out => false,
                        State::Joined { .. } => true,
                        // Its receiver is on right after the request.
                        State::Rejoining { .. } => {
                            matches!(event, Event::Rejoin { device, .. } if device == index)
                                || !self.devices[index].sleepy
                        }
                    })
                    .collect()
            };
            for index in receivers {
                if self.paired[index] {
                    // A frame of this step from before that. It was on no
                    // network then.
                    continue;
                }
                let removed = event == Event::Remove(index)
                    || before[index].is_none_or(|known| known.departed || known.removing());
                // Two devices can poll from one address, because one of them
                // came with it. The parent cannot tell them apart; it is to
                // blame if it had a way to know that this one is there: it is
                // its child at this address, or its answer waited there until
                // another device asked from the same address.
                let address = self.devices[index].address;
                let child_there = |known: Option<Known>| {
                    known.is_some_and(|known| !known.departed && known.address == address)
                };
                let replaced = matches!(
                    event,
                    Event::Rejoin { device, address: asked, .. }
                        if device != index && asked == address
                );
                let expected = child_there(before[index])
                    || child_there(known(app, &self.devices[index].ieee))
                    || (answer_waits[index] && !replaced);
                let shared = !indirect || !expected;
                let moving = before[index].and_then(|known| known.moving_to()).is_some();
                self.receive(index, header, payload, shared, (removed, moving), &journal)?;
                self.unsure[index] |= self.answered[index] && !acknowledged;
            }
        }

        // A poll does not say who polls: the parent takes one from the new
        // address of a child for the child, if it knows nobody else there.
        // The child is still at its old address, where its next poll finds no
        // parent.
        for (index, before) in before.iter().enumerate() {
            let device = &mut self.devices[index];
            if let Some(new) = before.and_then(|known| known.moving_to())
                && device.joined()
                && device.address != new
                && addresses[index] != new
                && known(app, &device.ieee).is_some_and(|known| known.address == new)
            {
                ensure!(
                    poller != Some(index) && poll_address == Some(new) && !taken[index],
                    "a change is done that is not: {device:?}"
                );
                device.state = State::Out;
                device.wants_in = true;
            }
        }

        // It took its new address, and is removed before it was heard there:
        // its next poll finds no parent.
        if let Event::Remove(index) = event
            && let device = &mut self.devices[index]
            && before[index].and_then(|known| known.moving_to()) == Some(device.address)
            && device.joined()
        {
            device.state = State::Out;
            device.wants_in = false;
        }

        // At an address that is somebody else's nothing waits for it, nor if
        // there was no room for it.
        if let Event::Rejoin {
            device, address, ..
        } = event
            && known(app, &self.devices[device].ieee).is_some_and(|known| !known.departed)
            && !{
                let table = app.node().device().bdb().zdo().nwk().neighbor_table();
                table.address_spoken_for(ShortAddress(address), &self.devices[device].ieee)
            }
        {
            self.asked.push((device, address));
        }

        if let Err(error) = result {
            let fired = fault && self.store.0.borrow().fail.is_none();
            ensure!(
                fired && matches!(error, RouterAppError::ChildStore(ChildStoreError::Hardware)),
                "a step fails: {error:?}"
            );
            return Ok(false);
        }

        // The live table is what is stored.
        let table = self.store.0.borrow().table.clone().unwrap();
        let mut records = 0;
        for (index, &was) in before.iter().enumerate() {
            let device = self.devices[index];
            let after = known(app, &device.ieee);
            let stored = table.child(&device.ieee);
            let expected = after.filter(|known| known.authenticated || known.left());
            records += usize::from(expected.is_some());
            let agree = match (stored, expected) {
                (None, None) => true,
                (Some(stored), Some(known)) => {
                    let address = match known.txn {
                        ChildTxn::Left { short, .. } => short.0,
                        _ => known.address,
                    };
                    stored.short_address == address
                        && stored.departure_pending == known.left()
                        && stored.removal_pending == known.removing()
                        && stored.reassignment_address == known.moving_to()
                }
                _ => false,
            };
            ensure!(
                agree,
                "journal and live table differ: {stored:?}, {after:?}"
            );

            // A child does not vanish by itself.
            let was_child = was.filter(|known| !known.departed);
            let is_child = after.filter(|known| !known.departed);
            if let Some(child) = was_child
                && is_child.is_none()
            {
                // Its Leave may have been missed before.
                let left = event == Event::Leave(index)
                    || matches!(event, Event::LateLeave { device, .. } if device == index);
                let removal = child.removing() || event == Event::Remove(index);
                ensure!(
                    left || removal || !child.authenticated,
                    "a child vanishes: {child:?}"
                );
                if self.devices[index].joined() {
                    self.devices[index].state = State::Out;
                }
                ensure!(
                    !left
                        || removal
                        || !child.authenticated
                        || reported
                        || after.is_some_and(|known| known.left()),
                    "a departure is not recorded"
                );
            }

            // Neither does a departure.
            if was.is_some_and(|known| known.left()) && !after.is_some_and(|known| known.left()) {
                let returned = is_child.is_some_and(|known| known.authenticated)
                    && matches!(device.state, State::Joined { .. })
                    && is_child.map(|known| known.address) == Some(device.address);
                ensure!(
                    reported || returned || full || self.misled[index],
                    "a departure is lost: {:?} -> {after:?}, {device:?}",
                    was
                );
            }
        }
        ensure!(
            records == table.len(),
            "the journal has an unknown record: {table:?}"
        );

        // The answer that reached a device is true now, not only when it was
        // queued.
        for (index, device) in self.devices.iter().enumerate() {
            let leaves = matches!(event, Event::Remove(device) | Event::Leave(device) if device == index)
                || before[index].is_some_and(|known| known.removing());
            let known = known(app, &device.ieee).filter(|known| !known.departed);
            ensure!(
                !self.answered[index]
                    || self.unsure[index]
                    || leaves
                    || !device.joined()
                    || known.is_some_and(|known| {
                        // Its answer may be a response of its address change.
                        known.address == device.address || known.moving_to() == Some(device.address)
                    }),
                "an outdated answer: {known:?}, {device:?}"
            );
        }

        // Its next poll or keepalive finds no parent at its address.
        for index in 0..DEVICES {
            let device = &mut self.devices[index];
            let known = known(app, &device.ieee).filter(|known| !known.departed);
            if self.unsure[index]
                && device.joined()
                && known.is_none_or(|known| known.address != device.address)
            {
                device.state = State::Out;
                device.wants_in = true;
            }
        }

        // Each child has the address the parent knows, and one of its own.
        for (index, &was) in before.iter().enumerate() {
            let device = self.devices[index];
            let Some(known) = known(app, &device.ieee).filter(|known| !known.departed) else {
                if device.joined() {
                    // Its next poll is answered by a Leave with rejoin.
                    ensure!(!self.was_joined[index] || was.is_none(), "forgotten");
                    self.devices[index].state = State::Out;
                }
                continue;
            };
            ensure!(
                !device.joined()
                    || known.address == device.address
                    || known.moving_to() == Some(device.address),
                "parent and child differ: {known:?}, {device:?}"
            );
            for other in &self.devices[index + 1..] {
                let claims = |device: &Device, known: Known| {
                    [Some(known.address), known.moving_to()]
                        .into_iter()
                        .flatten()
                        .chain(device.joined().then_some(device.address))
                        .collect::<Vec<_>>()
                };
                if let Some(others) = self::known(app, &other.ieee).filter(|known| !known.departed)
                {
                    let others = claims(other, others);
                    ensure!(
                        !claims(&device, known).iter().any(|a| others.contains(a)),
                        "two children share an address: {device:?} {known:?}, {other:?} {:?}",
                        self::known(app, &other.ieee)
                    );
                }
            }
        }
        Ok(true)
    }

    /// A frame reaches the device.
    fn receive(
        &mut self,
        index: usize,
        header: &NwkHeader,
        payload: &[u8],
        shared: bool,
        (removed, moving): (bool, bool),
        journal: &[PersistentChildTable],
    ) -> Result<(), Failure> {
        let device = &mut self.devices[index];
        if header.frame_control.frame_type == NwkFrameType::Data as u8 {
            ensure!(
                payload == device.ieee || shared,
                "data of another device: {payload:02x?} for {device:?}"
            );
            return Ok(());
        }
        if let Some(ieee) = header.dst_ieee.filter(|ieee| *ieee != device.ieee) {
            ensure!(shared, "a frame of another device for {device:?}");
            // The parent believes that the other one has its answer.
            if payload[0] == NwkCommandId::RejoinResponse as u8
                && let Some(other) = self.devices.iter().position(|other| other.ieee == ieee)
            {
                // Also if it has asked again in this step.
                self.misled[other] = !(self.was_joined[other] && self.devices[other].joined());
            }
            return Ok(());
        }
        if payload[0] == NwkCommandId::Leave as u8 {
            let rejoin = LeaveCommand::parse(&payload[1..]).unwrap().rejoin;
            ensure!(
                removed || shared || (moving && rejoin),
                "a Leave of another device for {device:?}"
            );
            ensure!(
                shared || moving || !rejoin,
                "a removed child is asked to come back: {device:?}"
            );
            // One that waits for an answer is on no network to leave.
            if device.joined() && !self.deaf {
                device.state = State::Out;
                device.wants_in = rejoin;
            }
        } else if payload[0] == NwkCommandId::RejoinResponse as u8 {
            let address = u16::from_le_bytes([payload[1], payload[2]]);
            if payload[3] != 0 {
                if matches!(device.state, State::Rejoining { .. }) {
                    device.state = State::Out;
                }
                return Ok(());
            }
            let stored = |wanted: &dyn Fn(&PersistentChild) -> bool| {
                journal
                    .iter()
                    .any(|table| table.child(&device.ieee).is_some_and(wanted))
            };
            match device.state {
                State::Out => return Ok(()),
                // The answer to a request it has repeated.
                State::Joined { .. } if address == device.address => {}
                State::Joined { .. } => {
                    ensure!(
                        stored(&|child| child.reassignment_address == Some(address)),
                        "a new address before the journal has it: {address:04x}, {device:?}"
                    );
                    ensure!(
                        !self.routers.contains(&address),
                        "a new address that a router has: {address:04x}, {device:?}"
                    );
                    if self.deaf || device.stubborn {
                        return Ok(());
                    }
                    device.announces = true;
                }
                // Its address may not be stored yet. If the power fails now,
                // it is asked to rejoin.
                State::Rejoining { secured } => {
                    device.state = State::Joined { proved: secured };
                    self.answered[index] = true;
                }
            }
            if address != device.address {
                device.address = address;
            }
        }
        Ok(())
    }

    /// The power is back: the parent has its journal only.
    fn restarted(&mut self) -> Result<(), Failure> {
        let table = self.store.0.borrow().table.clone().unwrap();
        for (device, paired) in self.devices.iter_mut().zip(self.paired) {
            if paired {
                // It was not stored yet: its next poll is answered by a Leave
                // with rejoin.
                device.state = State::Out;
            }
        }
        for (device, answered) in self.devices.iter_mut().zip(self.answered) {
            if !device.joined() {
                continue;
            }
            match table.child(&device.ieee) {
                Some(child) if !child.departure_pending => {
                    let there = child.short_address == device.address
                        || child.reassignment_address == Some(device.address);
                    ensure!(
                        there || answered,
                        "after a restart parent and child differ: {child:?}, {device:?}"
                    );
                    if !there {
                        // Its answer was not stored yet: its next poll is
                        // answered by a Leave with rejoin.
                        device.state = State::Out;
                    }
                }
                _ => device.state = State::Out,
            }
        }
        Ok(())
    }

    /// An address in use, or about to be.
    fn any_address(&self, random: &mut Random) -> u16 {
        let mut addresses = vec![0x1001, 0x1002, 0x1003, 0x1004];
        addresses.extend(self.devices.map(|device| device.address));
        if let Some(table) = &self.store.0.borrow().table {
            for child in table.children() {
                addresses.push(child.short_address);
                addresses.extend([child.reassignment_address; 3].into_iter().flatten());
            }
        }
        random.of(&addresses)
    }

    fn random_event(&self, random: &mut Random) -> Event {
        let device = random.below(DEVICES);
        let joined = self.devices[device].joined();
        if let Some(device) = (0..DEVICES).find(|&index| self.devices[index].announces) {
            return Event::Speak(device);
        }
        match random.below(20) {
            0..=3 if joined => Event::Conflict(self.devices[device].address),
            4 => Event::Conflict(self.any_address(random)),
            5 => Event::Router(random.below(ROUTERS.len()), self.any_address(random)),
            6..=10 => Event::Rejoin {
                device,
                address: if random.one_in(2) {
                    self.devices[device].address
                } else {
                    self.any_address(random)
                },
                secured: !random.one_in(4),
                sleepy: !random.one_in(3),
            },
            11..=12 if joined => Event::Leave(device),
            13..=14 => {
                let address = self.any_address(random);
                if self.devices[device].state != State::Out {
                    return Event::Nothing;
                }
                Event::LateLeave {
                    device,
                    address,
                    relayed: random.one_in(2),
                }
            }
            15 => Event::Remove(device),
            16..=17 if !joined && random.one_in(2) => Event::Pair(device),
            16..=17 if joined => Event::Speak(device),
            _ => Event::Nothing,
        }
    }

    /// What is still to be settled for this device, if anything.
    fn unsettled(&self, app: &App<'_>, index: usize) -> bool {
        let device = &self.devices[index];
        let unreportable = cfg!(feature = "global-aps-counter");
        match known(app, &device.ieee) {
            _ if matches!(device.state, State::Rejoining { .. }) => true,
            None => device.joined() || device.wants_in,
            Some(known) if known.departed => !unreportable || device.joined() || device.wants_in,
            Some(known) => {
                !device.joined()
                    || !known.authenticated
                    || known.txn != ChildTxn::None
                    || known.address != device.address
            }
        }
    }
}

fn run(seed: u64, trace: &mut Vec<String>) -> Result<(), Failure> {
    let mut random = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..4 {
        random.below(2);
    }
    let mut world = World {
        devices: core::array::from_fn(|index| Device {
            ieee: [0x61 + index as u8; 8],
            address: 0x1001 + index as u16,
            sleepy: true,
            state: State::Out,
            wants_in: false,
            stubborn: random.one_in(3),
            announces: false,
        }),
        store: ModelStore::default(),
        security: security_store(false),
        counter: 60,
        fill: random.one_in(2),
        deaf: false,
        lost_acks: 0,
        unsure: [false; DEVICES],
        asked: Vec::new(),
        routers: Vec::new(),
        answered: [false; DEVICES],
        paired: [false; DEVICES],
        misled: [false; DEVICES],
        was_joined: [false; DEVICES],
        trace: Vec::new(),
    };
    let mut table = PersistentChildTable::new(EXTENDED_PAN_ID);
    for device in &mut world.devices[..3] {
        device.sleepy = !random.one_in(4);
        device.state = State::Joined { proved: true };
        table
            .push(persistent_child(
                device.ieee,
                device.address,
                !device.sleepy,
            ))
            .unwrap();
    }
    world.store.0.borrow_mut().table = Some(table);
    let mut security = core::mem::take(&mut world.security);
    let result = run_boots(&mut world, &mut random, &mut security);
    *trace = world.trace;
    result
}

fn run_boots(
    world: &mut World,
    random: &mut Random,
    security: &mut RamSecurityStateStore,
) -> Result<(), Failure> {
    let mut events = 0;
    let mut quiet = 0;
    loop {
        world.trace.push("-- start".into());
        world.restarted()?;
        let mut test_profile = profile();
        let mut device = parent_device(&mut test_profile);
        let node = ZigbeeNode::new(&mut device, security, &mut test_profile);
        let mut app: App<'_> = ParentRouterApp::new(
            node,
            PersistentChildren::new(world.store.clone()),
            &POLICY,
            RouterParts::new(NoStatus, TestSupervisor::default(), NoDiagnostics),
        )
        .unwrap()
        .with_test_gp_store();
        block_on(app.initialize()).map_err(|error| format!("no start: {error:?}"))?;
        let nwk = app.node_mut().device_mut().bdb_mut().zdo_mut().nwk_mut();
        nwk.nib_mut().max_children = CHILD_SLOTS as u8;
        nwk.nib_mut().permit_joining = true;
        if world.fill {
            // Neighbors that nobody displaces.
            for index in 0..zigbee_nwk::neighbor::MAX_NEIGHBORS - CHILD_SLOTS {
                let short = ShortAddress(0xE000 + index as u16);
                let mut entry = NeighborEntry::new_from_annce(short, [0x90 + index as u8; 8]);
                entry.relationship = Relationship::Parent;
                let _ = nwk.neighbor_table_mut().add_or_update(entry);
            }
        }

        let running = loop {
            let nwk = app.node_mut().device_mut().bdb_mut().zdo_mut().nwk_mut();
            nwk.nib_mut().permit_joining = true;
            let mac = app.node_mut().device_mut().mac_mut();
            let (event, poller) = if events < EVENTS {
                events += 1;
                mac.set_tx_failures(if random.one_in(6) {
                    1 + random.below(5) as u32
                } else {
                    0
                });
                world.lost_acks = random.below(8).saturating_sub(5);
                world.deaf = random.one_in(6);
                if random.one_in(8) {
                    let seconds = 1 + random.below(9) as u32;
                    world.trace.push(format!("{seconds} s pass"));
                    block_on(mac.delay_micros(seconds * 1_000_000));
                }
                if random.one_in(10) {
                    let after_commit = random.one_in(2);
                    world.store.0.borrow_mut().fail = Some(after_commit);
                    world
                        .trace
                        .push(format!("next store fails, {after_commit}"));
                }
                if random.one_in(6) {
                    // The application sends something to a child.
                    let device = world.devices[random.below(DEVICES)];
                    if let Some(known) =
                        known(&app, &device.ieee).filter(|known| known.authenticated)
                    {
                        world.trace.push(format!("data to {:04x}", known.address));
                        let nwk = app.node_mut().device_mut().bdb_mut().zdo_mut().nwk_mut();
                        let short = ShortAddress(known.address);
                        let _ =
                            block_on(nwk.nlde_data_request(short, 1, &device.ieee, true, false));
                    }
                }
                let event = world.random_event(random);
                // Its announcement may be lost.
                let heard = !random.one_in(3);
                for device in &mut world.devices {
                    device.announces = false;
                }
                let event = match event {
                    Event::Speak(_) if !heard => Event::Nothing,
                    event => event,
                };
                (
                    event,
                    Some(random.below(DEVICES)).filter(|_| !random.one_in(3)),
                )
            } else {
                // Now everything works, and the devices do what they can to be
                // on the network again.
                quiet += 1;
                mac.set_tx_failures(0);
                world.lost_acks = 0;
                world.deaf = false;
                block_on(mac.delay_micros(700_000));
                world.store.0.borrow_mut().fail = None;
                let index = quiet % DEVICES;
                let device = world.devices[index];
                let unsettled = world.unsettled(&app, index);
                let event = match device.state {
                    State::Joined { .. } if !unsettled => Event::Nothing,
                    // The parent has lost what it said of itself with its last
                    // rejoin: they do not hear each other.
                    State::Joined { .. }
                        if quiet % 32 < DEVICES
                            && known(&app, &device.ieee)
                                .is_some_and(|known| known.sleepy != device.sleepy) =>
                    {
                        Event::Rejoin {
                            device: index,
                            address: device.address,
                            secured: true,
                            sleepy: device.sleepy,
                        }
                    }
                    // Every device sends something now and then.
                    State::Joined { proved }
                        if !proved || !device.sleepy || quiet % 64 < DEVICES =>
                    {
                        Event::Speak(index)
                    }
                    // The parent may have missed its Leave, or was off.
                    State::Out if !device.wants_in => {
                        let parent = known(&app, &device.ieee);
                        if let Some(parent) = parent.filter(|_| unsettled && quiet % 16 < DEVICES) {
                            world.devices[index].address = parent.address;
                            Event::Leave(index)
                        } else {
                            Event::Nothing
                        }
                    }
                    State::Out | State::Rejoining { .. } if quiet % 16 < DEVICES => Event::Rejoin {
                        device: index,
                        address: device.address,
                        secured: true,
                        sleepy: device.sleepy,
                    },
                    _ => Event::Nothing,
                };
                (event, Some((quiet / DEVICES + index) % DEVICES))
            };
            // Only a sleepy device polls, and one that is out does not.
            let poller = poller.filter(|&index| {
                let device = &world.devices[index];
                let acts = match event {
                    Event::Leave(device) | Event::Rejoin { device, .. } | Event::Pair(device) => {
                        device == index
                    }
                    _ => false,
                };
                device.sleepy && device.state != State::Out && !acts
            });
            world.trace.push(format!(
                "{event:?}, poll of {:04x?}, {} ACKs lost{}",
                poller.map(|index| (index, world.devices[index].address)),
                world.lost_acks,
                if world.deaf { ", deaf" } else { "" }
            ));
            if !world.step(&mut app, event, poller)? {
                break true;
            }
            if let Event::Speak(index) = event
                && let State::Joined { proved } = &mut world.devices[index].state
            {
                *proved = true;
            }
            let table = app.node().device().bdb().zdo().nwk().neighbor_table();
            world.trace.push(format!(
                "   {:04x?} {:04x?}",
                table
                    .children()
                    .chain(table.departed())
                    .map(|entry| (entry.ieee_address[0], entry.network_address.0, entry.txn()))
                    .collect::<Vec<_>>(),
                world
                    .devices
                    .map(|device| (device.address, device.state, device.sleepy)),
            ));
            if quiet > DEVICES {
                let children = table.children().count();
                let open: Vec<_> = (0..DEVICES)
                    .filter(|&index| world.unsettled(&app, index))
                    // More devices than places.
                    .filter(|&index| {
                        children < CHILD_SLOTS
                            || known(&app, &world.devices[index].ieee)
                                .is_some_and(|known| !known.departed)
                    })
                    .collect();
                if open.is_empty() {
                    break false;
                }
                ensure!(quiet < 400, "parent and devices do not come to agree");
            }
        };
        if running {
            world.trace.push("-- power cut".into());
            continue;
        }
        let attempts = world.store.0.borrow().attempts;
        for _ in 0..5 {
            world.step(&mut app, Event::Nothing, None)?;
        }
        ensure!(
            world.store.0.borrow().attempts == attempts,
            "the journal is written on and on"
        );
        return Ok(());
    }
}

/// Fixed seeds, so that a failure can be repeated.
#[test]
fn parent_and_children_agree_after_any_sequence_of_events() {
    let runs = std::env::var("CHILD_MODEL_RUNS").ok();
    let (first, count) = match &runs {
        Some(runs) => {
            let (first, count) = runs.split_once(',').expect("first,count");
            (first.parse().unwrap(), count.parse().unwrap())
        }
        None => (0u64, 2000u64),
    };
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(4) as u64);
    // The first sequence of every kind of failure, and how many there are.
    let failures: Mutex<Vec<(String, u64, u32)>> = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for thread in 0..threads {
            let failures = &failures;
            let go_on = runs.is_some();
            scope.spawn(move || {
                for seed in (first + thread..first + count).step_by(threads as usize) {
                    let mut trace = Vec::new();
                    let result = run(seed, &mut trace);
                    let mut failures = failures.lock().unwrap();
                    if !go_on && !failures.is_empty() {
                        return;
                    }
                    let Err(failure) = result else { continue };
                    let kind = failure.split(':').next().unwrap_or_default().to_string();
                    if let Some(known) = failures.iter_mut().find(|known| known.0 == kind) {
                        known.2 += 1;
                    } else {
                        println!("seed {seed}: {failure}\n  {}", trace.join("\n  "));
                        failures.push((kind, seed, 1));
                    }
                }
            });
        }
    });
    let failures = failures.into_inner().unwrap();
    assert!(failures.is_empty(), "{failures:#?}");
}

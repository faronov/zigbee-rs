//! Replacing the network of an NCP (a restore, a formation with host
//! parameters, a wipe) with a power cut or a failed write at every place: NV
//! holds the old network, none, or the complete new one, and nothing a
//! failure left behind gets into the next network.
//!
//! All networks here have the same extended PAN ID, the only thing the child,
//! APS and Green Power tables and the Trust Center's database are bound to.

use core::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};

use embedded_storage::nor_flash::{ErrorType, NorFlash, ReadNorFlash};
use ncp_coordinator_app::port::{
    CoordinatorPort, FormParams, NetworkImage, NetworkState, OpError, RestoredChild, RestoredKey,
    TrustCenterImage,
};
use ncp_coordinator_app::tc::{TcApp, TcPort};
use router_app::{
    NoDiagnostics, NoObserver, NoStatus, NoSupervisor, PersistentApsTables, PersistentChildren,
    RouterParts, RouterPolicy, TrustCenterCoordinatorApp,
};
use zigbee_aps::security::{ApsKeyOrigin, ApsKeyType, ApsReplayCounter};
use zigbee_gp::sink::SinkEntry;
use zigbee_gp::types::GpdId;
use zigbee_mac::mock::MockMac;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::aps_table_store::{ApsTableStore, ApsTableStoreError, RamApsTableStore};
use zigbee_runtime::child_store::{ChildStoreError, ChildTableStore, RamChildTableStore};
use zigbee_runtime::gp_store::{GpProxyStore, GpStoreError, RamGpProxyStore};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::{
    PersistentReplayCounter, PersistentSecurityState, RamSecurityStateStore,
    ReplayCounterTombstone, SecurityStateStore, SecurityStoreError,
};
use zigbee_runtime::trust_center_store::{
    PersistentTrustCenterState, TrustCenterDeviceStore, TrustCenterStoreError,
};
use zigbee_runtime::trust_center_stream::TrustCenterStreamJournal;
use zigbee_types::ChannelMask;
use zigbee_zcl::DeviceId;

const IEEE: [u8; 8] = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];
const GROUP: u16 = 0x0101;

static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000,
    join_retry_initial_ms: 10,
    join_retry_max_ms: 100,
    secure_rejoin_failure_limit: 2,
    idle_maintenance_ms: 250,
};

type Profile = DeviceProfile<RangeExtender>;

fn profile() -> Profile {
    DeviceProfile::new(
        1,
        zigbee_aps::PROFILE_HOME_AUTOMATION,
        DeviceId::COMBINED_INTERFACE,
        RangeExtender,
    )
}

fn device(profile: &Profile) -> ZigbeeDevice<MockMac, Router> {
    let mut mac = MockMac::new(IEEE);
    mac.set_rx_delay_us(u32::MAX);
    mac.add_energy(zigbee_mac::EdValue {
        channel: 15,
        energy: 10,
    });
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .channels(ChannelMask(1 << 15))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .build_coordinator()
}

fn clock_ms() -> u32 {
    0
}

/// What happens at the write [`WRITES_LEFT`] counts down to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fault {
    /// The power is cut: that write and all after it are not made.
    Cut,
    /// It is not made and reports an error; the next ones work.
    Fail,
    /// It is made, but its check fails; the next ones work.
    Check,
}

const FAULTS: [Fault; 3] = [Fault::Cut, Fault::Fail, Fault::Check];

thread_local! {
    static WRITES_LEFT: Cell<Option<u32>> = const { Cell::new(None) };
    static FAULT: Cell<Fault> = const { Cell::new(Fault::Cut) };
    /// Reads of the security record that fail next.
    static FAILED_READS: Cell<u32> = const { Cell::new(0) };
}

fn arm(writes: u32, fault: Fault) {
    WRITES_LEFT.set(Some(writes));
    FAULT.set(fault);
}

/// Whether the fault did not happen.
fn disarm() -> bool {
    let left = WRITES_LEFT.replace(None);
    left.is_some_and(|left| left > 0)
}

fn write<T, E>(error: E, make: impl FnOnce() -> Result<T, E>) -> Result<T, E> {
    match WRITES_LEFT.get() {
        None => make(),
        Some(0) => match FAULT.get() {
            Fault::Cut => Err(error),
            Fault::Fail => {
                WRITES_LEFT.set(None);
                Err(error)
            }
            Fault::Check => {
                WRITES_LEFT.set(None);
                let _ = make();
                Err(error)
            }
        },
        Some(left) => {
            WRITES_LEFT.set(Some(left - 1));
            make()
        }
    }
}

const TRUST_CENTER_SECTOR: usize = 32 * 1024;
/// The Trust Center's journal as the NCP images have it: a restore depends on
/// where it puts what.
type TrustCenterJournal = TrustCenterStreamJournal<Flash, TRUST_CENTER_SECTOR>;

/// The journal's two flash sectors.
#[derive(Default)]
struct Flash(Vec<u8>);

impl Flash {
    fn at(&mut self, from: u32, len: usize) -> &mut [u8] {
        self.0.resize(2 * TRUST_CENTER_SECTOR, 0xFF);
        &mut self.0[from as usize..][..len]
    }
}

impl ErrorType for Flash {
    type Error = core::convert::Infallible;
}

impl ReadNorFlash for Flash {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        bytes.copy_from_slice(self.at(offset, bytes.len()));
        Ok(())
    }

    fn capacity(&self) -> usize {
        2 * TRUST_CENTER_SECTOR
    }
}

impl NorFlash for Flash {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = 4096;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.at(from, (to - from) as usize).fill(0xFF);
        Ok(())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        for (cell, byte) in self.at(offset, bytes.len()).iter_mut().zip(bytes) {
            assert_eq!(*cell & byte, *byte, "programmed over a zero");
            *cell &= byte;
        }
        Ok(())
    }
}

fn trust_center_journal(flash: Flash) -> TrustCenterJournal {
    TrustCenterJournal::new(flash, 0, TRUST_CENTER_SECTOR as u32)
}

/// The NCP's journals, which survive a boot.
struct Nv {
    security: RamSecurityStateStore,
    children: RamChildTableStore,
    trust_center: TrustCenterJournal,
    aps: RamApsTableStore,
    gp: RamGpProxyStore,
}

struct Faulty<'n, T>(&'n mut T);

impl SecurityStateStore for Faulty<'_, RamSecurityStateStore> {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        if FAILED_READS.get() > 0 {
            FAILED_READS.set(FAILED_READS.get() - 1);
            return Err(SecurityStoreError::Hardware);
        }
        self.0.load()
    }
    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        write(SecurityStoreError::Hardware, || self.0.store(state))
    }
    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.0.visit_replay_counters(visitor)
    }
    fn commit_replay_counter(
        &mut self,
        replay: PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        write(SecurityStoreError::Hardware, || {
            self.0.commit_replay_counter(replay)
        })
    }
    fn tombstone_replay_counters(
        &mut self,
        tombstone: ReplayCounterTombstone,
    ) -> Result<(), SecurityStoreError> {
        write(SecurityStoreError::Hardware, || {
            self.0.tombstone_replay_counters(tombstone)
        })
    }
}

impl ChildTableStore for Faulty<'_, RamChildTableStore> {
    fn load(
        &mut self,
    ) -> Result<Option<zigbee_runtime::child_store::PersistentChildTable>, ChildStoreError> {
        self.0.load()
    }
    fn store(
        &mut self,
        table: &zigbee_runtime::child_store::PersistentChildTable,
    ) -> Result<(), ChildStoreError> {
        write(ChildStoreError::Hardware, || self.0.store(table))
    }
}

impl TrustCenterDeviceStore for Faulty<'_, TrustCenterJournal> {
    fn load_into(
        &mut self,
        state: &mut PersistentTrustCenterState,
    ) -> Result<bool, TrustCenterStoreError> {
        self.0.load_into(state)
    }
    fn store(&mut self, state: &PersistentTrustCenterState) -> Result<(), TrustCenterStoreError> {
        write(TrustCenterStoreError::Hardware, || self.0.store(state))
    }
    fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
        write(TrustCenterStoreError::Hardware, || self.0.clear())
    }
    fn store_replacement(
        &mut self,
        state: &PersistentTrustCenterState,
    ) -> Result<(), TrustCenterStoreError> {
        write(TrustCenterStoreError::Hardware, || {
            self.0.store_replacement(state)
        })
    }
    fn load_last_run_into(
        &mut self,
        state: &mut PersistentTrustCenterState,
    ) -> Result<bool, TrustCenterStoreError> {
        self.0.load_last_run_into(state)
    }
    fn holds_replacement(&mut self) -> Result<bool, TrustCenterStoreError> {
        self.0.holds_replacement()
    }
}

impl ApsTableStore for Faulty<'_, RamApsTableStore> {
    fn load(
        &mut self,
    ) -> Result<Option<zigbee_runtime::aps_table_store::PersistentApsTables>, ApsTableStoreError>
    {
        self.0.load()
    }
    fn store(
        &mut self,
        tables: &zigbee_runtime::aps_table_store::PersistentApsTables,
    ) -> Result<(), ApsTableStoreError> {
        write(ApsTableStoreError::Hardware, || self.0.store(tables))
    }
}

impl GpProxyStore for Faulty<'_, RamGpProxyStore> {
    fn load_into(
        &mut self,
        snapshot: &mut zigbee_runtime::gp_store::PersistentGpProxyTable,
    ) -> Result<bool, GpStoreError> {
        self.0.load_into(snapshot)
    }
    fn store(
        &mut self,
        snapshot: &zigbee_runtime::gp_store::PersistentGpProxyTable,
    ) -> Result<(), GpStoreError> {
        write(GpStoreError::Hardware, || self.0.store(snapshot))
    }
}

/// One boot of the NCP over `$nv`.
macro_rules! boot {
    ($nv:ident, |$port:ident| $body:block) => {{
        // A boot knows of the journal only what its flash has.
        let journal = trust_center_journal(Flash::default());
        let flash = std::mem::replace(&mut $nv.trust_center, journal).into_storage();
        $nv.trust_center = trust_center_journal(flash);
        let mut profile = profile();
        let mut device = device(&profile);
        let mut security = Faulty(&mut $nv.security);
        let mut gp = Faulty(&mut $nv.gp);
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let mut app =
            TrustCenterCoordinatorApp::<_, _, _, _, _, _, _, _, NoObserver, _>::new_observed_with_aps_tables(
                node,
                PersistentChildren::new(Faulty(&mut $nv.children)),
                PersistentApsTables::new(Faulty(&mut $nv.aps)),
                Faulty(&mut $nv.trust_center),
                &POLICY,
                RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
            )
            .unwrap();
        app.set_green_power_store(&mut gp);
        let mut $port = TcPort::new(app, IEEE, clock_ms);
        $body
    }};
}

/// A network with one child, a device behind a router, and for the old one a
/// group and a Green Power device.
#[derive(Debug, Clone, Copy)]
struct Network {
    pan_id: u16,
    child: Option<u8>,
    routed: u8,
}

const OLD: Network = Network {
    pan_id: 0x1111,
    child: Some(0x11),
    routed: 0x12,
};
const A: Network = Network {
    pan_id: 0x2222,
    child: Some(0x21),
    routed: 0x22,
};
const B: Network = Network {
    pan_id: 0x3333,
    child: None,
    routed: 0x32,
};

fn ieee(id: u8) -> [u8; 8] {
    [id; 8]
}

impl Network {
    fn image(self) -> NetworkImage {
        NetworkImage {
            pan_id: self.pan_id,
            // The coordinator's own, as in a network the NCP forms itself.
            ext_pan_id: IEEE,
            channel: 15,
            channel_mask: 1 << 15,
            nwk_update_id: 0,
            nwk_manager: 0,
            tx_power: None,
            network_key: [self.pan_id as u8; 16],
            key_seq: 0,
            nwk_fc_start: 0,
            aps_fc_start: 0,
        }
    }

    fn install<A: TcApp<Mac = MockMac>>(self, port: &mut TcPort<A>) -> Result<(), OpError> {
        let children: Vec<RestoredChild> = self
            .child
            .iter()
            .map(|&id| RestoredChild {
                ieee: ieee(id),
                nwk: 0x4000 | u16::from(id),
                capability: 0x80,
                timeout: 8,
            })
            .collect();
        let keys: Vec<RestoredKey> = self
            .child
            .into_iter()
            .chain([self.routed])
            .map(|id| RestoredKey {
                ieee: ieee(id),
                key: Some([id; 16]),
                origin: 2,
                attrs: 2,
                child_nwk: None,
                rx_floor: None,
            })
            .collect();
        let image = self.image();
        pollster::block_on(port.clear_for_network(&image))?;
        let installed = pollster::block_on(port.install_network(
            &image,
            &children,
            &TrustCenterImage {
                hashed_root: None,
                keys: &keys,
            },
        ))?;
        assert_eq!(installed.refused, 0);
        Ok(())
    }

    fn contents(self) -> Contents {
        let old = self.pan_id == OLD.pan_id;
        Contents {
            pan_id: self.pan_id,
            children: self.child.into_iter().map(ieee).collect(),
            keys: self
                .child
                .into_iter()
                .chain([self.routed])
                .map(|id| (ieee(id), [id; 16]))
                .collect(),
            // 1 is the Green Power device's.
            groups: if old { vec![GROUP, 1] } else { vec![] },
            green_power: usize::from(old),
        }
    }
}

/// All a network consists of.
#[derive(Debug, PartialEq, Eq)]
struct Contents {
    pan_id: u16,
    children: BTreeSet<[u8; 8]>,
    keys: BTreeMap<[u8; 8], [u8; 16]>,
    groups: Vec<u16>,
    green_power: usize,
}

/// The network of a running port.
fn contents<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>) -> Contents {
    let devices: Vec<_> = (0..).map_while(|index| port.device(index)).collect();
    Contents {
        pan_id: port.info().pan_id,
        children: devices
            .iter()
            .filter(|device| device.child.is_some())
            .map(|device| device.ieee)
            .collect(),
        keys: devices
            .iter()
            .filter_map(|device| Some((device.ieee, device.link.as_ref()?.key)))
            .collect(),
        groups: (0..)
            .map_while(|index| port.group(index))
            .map(|group| group.group)
            .collect(),
        green_power: port.gp().unwrap().sink_entries().len(),
    }
}

fn steps<A: TcApp>(port: &mut TcPort<A>, count: usize) {
    for _ in 0..count {
        pollster::block_on(port.step()).unwrap();
    }
}

/// Runs a test on a stack that holds the frames of several boots.
fn on_large_stack(test: fn()) {
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(test)
        .unwrap()
        .join()
        .unwrap();
}

/// NV after a while on the network [`OLD`].
fn old_network() -> Nv {
    let mut nv = Nv {
        security: RamSecurityStateStore::new(),
        children: RamChildTableStore::new(),
        trust_center: trust_center_journal(Flash::default()),
        aps: RamApsTableStore::new(),
        gp: RamGpProxyStore::new(),
    };
    boot!(nv, |port| {
        OLD.install(&mut port).unwrap();
        port.group_membership(1, GROUP, 1).unwrap();
        port.gp()
            .unwrap()
            .import(SinkEntry::new(GpdId::SrcId(0x0170_0001)), false)
            .unwrap();
        port.note_activity();
        steps(&mut port, 3);
    });
    assert_eq!(started(&mut nv), Some(OLD.contents()));
    nv
}

fn ncp_chosen() -> FormParams {
    FormParams {
        channel_mask: 1 << 15,
        pan_id: 0xFFFF,
        ext_pan_id: [0; 8],
        network_key: [0; 16],
        key_seq: 0,
        nwk_update_id: 0,
        tx_power: 0,
        nwk_manager: 0,
    }
}

/// Boots the NCP and starts the network in NV; what it is, `None` without one.
fn started(nv: &mut Nv) -> Option<Contents> {
    boot!(nv, |port| {
        if port.state() == NetworkState::None {
            return None;
        }
        pollster::block_on(port.init(0, 0)).unwrap();
        assert_eq!(port.state(), NetworkState::Up);
        Some(contents(&mut port))
    })
}

/// The writes that prepare the end of the old network: the last one ends it.
const FIRST_WRITES: u32 = 2;

/// Nothing a stopped port does forms a network. One whose network did not
/// end yet runs on.
fn stays_stopped<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, writes: u32) {
    let state = port.state();
    if writes < FIRST_WRITES - 1 {
        assert_eq!(state, NetworkState::Up);
        assert_eq!(contents(port), OLD.contents());
        return;
    }
    assert_ne!(state, NetworkState::Up);
    for _ in 0..20 {
        assert!(pollster::block_on(port.step()).is_err());
        port.app_mut().device_mut().mac_mut().set_rx_delay_us(0);
    }
    assert_eq!(port.state(), state);
}

/// Restore A over OLD with a fault at each write; then restore B, in the same
/// session or after a reboot, with a fault at each write; then B once more.
#[test]
fn a_failed_restore_leaves_nothing_for_the_next_one() {
    on_large_stack(|| {
        let mut last = 0;
        for first_fault in FAULTS {
            for first in 0.. {
                let mut nv = old_network();
                let (result, state) = boot!(nv, |port| {
                    pollster::block_on(port.init(0, 0)).unwrap();
                    arm(first, first_fault);
                    let result = A.install(&mut port);
                    if result.is_err() {
                        stays_stopped(&mut port, first);
                    }
                    (result, port.state())
                });
                if disarm() {
                    assert_eq!(result, Ok(()), "without a fault");
                    last = last.max(first);
                    break;
                }
                let label = format!("A: {first_fault:?} at write {first}");
                let found = started(&mut nv);
                if result.is_err() {
                    let formed = state != NetworkState::None;
                    assert_eq!(formed, found.is_some(), "{label}: {state:?}");
                }
                match found {
                    Some(found) if found.pan_id == OLD.pan_id => {
                        assert_eq!(found, OLD.contents(), "{label}");
                        assert!(first < FIRST_WRITES, "{label}");
                    }
                    Some(found) => assert_eq!(found, A.contents(), "{label}"),
                    None => assert!(result.is_err(), "{label}"),
                }

                for reboot in [true, false] {
                    // After a power cut there is no other way.
                    if first_fault == Fault::Cut && !reboot {
                        continue;
                    }
                    for second_fault in FAULTS {
                        for second in 0.. {
                            let label = format!(
                                "{label}; B (rebooted: {reboot}): {second_fault:?} at write {second}"
                            );
                            let mut nv = old_network();
                            let mut done = false;
                            macro_rules! restore_b {
                                ($port:ident) => {{
                                    arm(second, second_fault);
                                    let result = B.install(&mut $port);
                                    done = disarm();
                                    assert!(!done || result.is_ok(), "{label}");
                                }};
                            }
                            boot!(nv, |port| {
                                pollster::block_on(port.init(0, 0)).unwrap();
                                arm(first, first_fault);
                                let _ = A.install(&mut port);
                                let _ = disarm();
                                if !reboot {
                                    restore_b!(port);
                                }
                            });
                            if reboot {
                                boot!(nv, |port| { restore_b!(port) });
                            }
                            if let Some(found) = started(&mut nv) {
                                assert!(
                                    [OLD, A, B].iter().any(|n| n.contents() == found),
                                    "{label}: {found:?}"
                                );
                            }
                            boot!(nv, |port| { B.install(&mut port).unwrap() });
                            assert_eq!(started(&mut nv), Some(B.contents()), "{label}");
                            if done {
                                break;
                            }
                        }
                    }
                }
            }
        }
        // APS counter, end record, children, groups, Green Power, Trust
        // Center, children, network, and what its start writes.
        assert!(last >= 8, "{last} writes");
    });
}

/// A wipe that fails leaves the port stopped: a step after it never forms a
/// network, although the coordinator's address is the old network's
/// extended PAN ID, so that its Trust Center table would fit.
#[test]
fn a_failed_wipe_never_forms_a_network() {
    on_large_stack(|| {
        for fault in FAULTS {
            for writes in 0.. {
                let mut nv = old_network();
                boot!(nv, |port| {
                    pollster::block_on(port.init(0, 0)).unwrap();
                    arm(writes, fault);
                    let _ = pollster::block_on(port.leave_reset(false));
                    stays_stopped(&mut port, writes);
                });
                let done = disarm();
                if let Some(found) = started(&mut nv) {
                    assert_eq!(found, OLD.contents(), "{fault:?} at write {writes}");
                    assert!(writes < FIRST_WRITES, "{fault:?} at write {writes}");
                }
                if done {
                    break;
                }
            }
        }
    });
}

/// A restore whose network is in NV but did not start is started by the
/// host's next `NWK_INIT`, without a reboot.
#[test]
fn a_start_that_failed_is_tried_again() {
    on_large_stack(|| {
        let mut again = 0;
        for fault in [Fault::Fail, Fault::Check] {
            for writes in FIRST_WRITES.. {
                let mut nv = old_network();
                let done = boot!(nv, |port| {
                    pollster::block_on(port.init(0, 0)).unwrap();
                    arm(writes, fault);
                    let result = A.install(&mut port);
                    let done = disarm();
                    if result.is_err() && port.state() == NetworkState::FormedDown {
                        again += 1;
                        pollster::block_on(port.init(0, 0)).unwrap();
                        assert_eq!(port.state(), NetworkState::Up);
                        steps(&mut port, 3);
                        assert_eq!(contents(&mut port), A.contents(), "{fault:?} at {writes}");
                    }
                    done
                });
                if done {
                    break;
                }
            }
        }
        // The network's record whose check fails, and the reservations of the
        // network's and the Trust Center's counters.
        assert!(again >= 5, "{again}");
    });
}

/// [`A`] in NV, joined, and a Trust Center that did not start: calls `then`
/// for each write of the start that leaves that, and says how often.
fn with_a_half_start(fault: Fault, mut then: impl FnMut(&mut dyn HalfStart, &str)) -> usize {
    let mut found = 0;
    for writes in 1.. {
        let mut nv = old_network();
        let done = boot!(nv, |port| {
            pollster::block_on(port.init(0, 0)).unwrap();
            arm(writes, fault);
            let result = A.install(&mut port);
            let done = disarm();
            if result.is_err()
                && port.state() == NetworkState::FormedDown
                && port.app().device().is_joined()
                && !port.app().tc_initialized()
            {
                found += 1;
                then(&mut port, &format!("{fault:?} at write {writes}"));
            }
            done
        });
        if done {
            return found;
        }
    }
    unreachable!()
}

/// What the tests do with a port whose type they cannot name.
trait HalfStart {
    fn start(&mut self, nwk_fc_floor: u32) -> Result<(), OpError>;
    fn replace_with(&mut self, network: Network) -> Result<(), OpError>;
    fn is_up(&self) -> bool;
    fn network(&mut self) -> Contents;
    fn steps_on(&mut self) -> bool;
    /// The live NWK counter, its live limit and the one in NV.
    fn nwk_counter(&mut self) -> (u32, u32, u32);
}

impl<P: TcApp<Mac = MockMac>> HalfStart for TcPort<P> {
    fn start(&mut self, nwk_fc_floor: u32) -> Result<(), OpError> {
        pollster::block_on(CoordinatorPort::init(self, nwk_fc_floor, 0))
    }
    fn replace_with(&mut self, network: Network) -> Result<(), OpError> {
        network.install(self)
    }
    fn is_up(&self) -> bool {
        self.state() == NetworkState::Up
    }
    fn network(&mut self) -> Contents {
        contents(self)
    }
    fn steps_on(&mut self) -> bool {
        pollster::block_on(TcPort::step(self)).is_ok()
    }
    fn nwk_counter(&mut self) -> (u32, u32, u32) {
        let (device, store) = self.app_mut().device_and_store_mut();
        let nib = device.aps().nwk().nib();
        let stored = store.load().unwrap().unwrap().global_counter_limit;
        (
            nib.outgoing_frame_counter,
            nib.outgoing_frame_counter_limit,
            stored,
        )
    }
}

/// The host's floor reaches a stack that is on the network while the port
/// does not run yet, and what the stack may use is what NV has reserved, also
/// after a store that was made and reported as failed.
#[test]
fn a_retried_start_takes_the_hosts_floor() {
    const FLOOR: u32 = 100_000;
    fn started(port: &mut dyn HalfStart, least: u32, label: &str) {
        assert!(port.is_up(), "{label}");
        let (current, limit, stored) = port.nwk_counter();
        assert!(current >= least && current < limit, "{label}: {current}");
        assert_eq!(limit, stored, "{label}");
        assert!((0..3).all(|_| port.steps_on()), "{label}");
    }
    on_large_stack(|| {
        for fault in [Fault::Fail, Fault::Check] {
            let found = with_a_half_start(fault, |port, label| {
                assert!(port.nwk_counter().0 < FLOOR);
                port.start(FLOOR).unwrap();
                started(port, FLOOR, label);
            });
            assert!(found > 0);
            with_a_half_start(fault, |port, label| {
                arm(0, Fault::Check);
                assert_eq!(port.start(FLOOR), Err(OpError::Storage), "{label}");
                assert!(!disarm() && !port.is_up(), "{label}");
                port.start(0).unwrap();
                started(port, 0, label);
            });
        }
    });
}

/// A start is not completed over a reset that is still to be finished: the
/// port is up only with a Trust Center that serves the network.
#[test]
fn a_pending_reset_is_no_start() {
    on_large_stack(|| {
        let mut refused = 0;
        for writes in 0..3 {
            with_a_half_start(Fault::Fail, |port, label| {
                arm(writes, Fault::Fail);
                let replaced = port.replace_with(B);
                assert!(!disarm() && replaced.is_err(), "{label}");
                if port.start(0).is_err() {
                    refused += 1;
                    assert!(!port.is_up() && !port.steps_on(), "{label}, then {writes}");
                } else {
                    assert_eq!(port.network(), A.contents(), "{label}, then {writes}");
                    assert!((0..3).all(|_| port.steps_on()), "{label}, then {writes}");
                }
            });
        }
        assert!(refused > 0);
    });
}

/// A port whose stack is not on a network any more stops, instead of letting
/// a step form one.
#[test]
fn a_port_without_a_network_stops() {
    on_large_stack(|| {
        let mut nv = old_network();
        boot!(nv, |port| {
            pollster::block_on(port.init(0, 0)).unwrap();
            let device = port.app_mut().device_mut();
            device.aps_mut().nwk_mut().set_joined(false);
            stays_stopped(&mut port, FIRST_WRITES);
            assert!(!port.running());
            assert_eq!(port.state(), NetworkState::FormedDown);
        });
        assert_eq!(started(&mut nv), Some(OLD.contents()));
    });
}

/// After a failed wipe the host can still form a network in that session.
#[test]
fn a_network_is_formed_after_a_failed_wipe() {
    on_large_stack(|| {
        let mut nv = old_network();
        boot!(nv, |port| {
            pollster::block_on(port.init(0, 0)).unwrap();
            // The network has ended, the child table is not cleared.
            arm(FIRST_WRITES, Fault::Fail);
            assert_eq!(
                pollster::block_on(port.leave_reset(false)),
                Err(OpError::Storage)
            );
            assert!(!disarm());
            assert_eq!(port.state(), NetworkState::None);
            // Not the product's own channels, which the wipe goes back to.
            let params = FormParams {
                channel_mask: 1 << 20,
                ..ncp_chosen()
            };
            pollster::block_on(port.form(params)).unwrap();
            let formed = contents(&mut port);
            assert!(formed.children.is_empty() && formed.keys.is_empty());
            assert!(formed.groups.is_empty() && formed.green_power == 0);
            assert_eq!(port.info().channel_mask, 1 << 20);
        });
    });
}

/// A network whose counters leave no room to start is refused before the
/// running one ends, and the refused counters are not kept.
#[test]
fn an_image_without_counters_left_changes_nothing() {
    on_large_stack(|| {
        let mut nv = old_network();
        boot!(nv, |port| {
            pollster::block_on(port.init(0, 0)).unwrap();
            let before = port.frame_counters();
            for (nwk, aps) in [
                (u32::MAX, 0),
                (u32::MAX - 0x400, 0),
                (0, u32::MAX),
                (0, u32::MAX - 0x400),
            ] {
                let image = NetworkImage {
                    nwk_fc_start: nwk,
                    aps_fc_start: aps,
                    ..A.image()
                };
                assert_eq!(
                    pollster::block_on(port.clear_for_network(&image)),
                    Err(OpError::InvalidParameter)
                );
                assert_eq!(port.state(), NetworkState::Up);
            }
            assert_eq!(contents(&mut port), OLD.contents());
            A.install(&mut port).unwrap();
            assert!(port.frame_counters().aps_current < before.aps_current + 0x1000);
        });
        // The highest that are taken: the network starts, and starts again.
        let image = NetworkImage {
            nwk_fc_start: u32::MAX - (1 << 20),
            aps_fc_start: u32::MAX - (1 << 20),
            ..A.image()
        };
        boot!(nv, |port| {
            pollster::block_on(port.clear_for_network(&image)).unwrap();
            pollster::block_on(port.install_network(&image, &[], &TrustCenterImage::default()))
                .unwrap();
            assert_eq!(port.state(), NetworkState::Up);
        });
        for _ in 0..3 {
            assert_eq!(started(&mut nv).unwrap().pan_id, A.pan_id);
        }
    });
}

/// A key counts as stored or as refused by what it is, not by the origin the
/// host gives it: the global key is one whatever that says, and any other key
/// of an unknown origin is none.
#[test]
fn an_unknown_origin_is_not_a_device_without_a_key() {
    on_large_stack(|| {
        let mut nv = old_network();
        let key = |id, key, origin| RestoredKey {
            ieee: ieee(id),
            key,
            origin,
            attrs: 2,
            child_nwk: None,
            rx_floor: None,
        };
        let global = Some(*b"ZigBeeAlliance09");
        let keys = [
            key(0x41, global, 5),
            key(0x42, Some([0x42; 16]), 5),
            key(0x43, None, 5),
        ];
        boot!(nv, |port| {
            pollster::block_on(port.clear_for_network(&A.image())).unwrap();
            let trust_center = TrustCenterImage {
                hashed_root: None,
                keys: &keys,
            };
            let installed =
                pollster::block_on(port.install_network(&A.image(), &[], &trust_center)).unwrap();
            assert_eq!((installed.stored, installed.refused), (1, 1));
            let known: Vec<_> = (0..)
                .map_while(|index| port.device(index))
                .map(|device| (device.ieee, device.link.map(|link| Some(link.key))))
                .collect();
            assert_eq!(known, [(ieee(0x41), Some(global)), (ieee(0x43), None)]);
        });
    });
}

/// A key the radio cannot derive from the EmberZNet root fails the restore:
/// the device would have a key nobody knows.
#[test]
fn a_key_that_cannot_be_derived_fails_the_restore() {
    on_large_stack(|| {
        let mut nv = old_network();
        let keyless = [RestoredKey {
            ieee: ieee(0x41),
            key: None,
            origin: 0,
            attrs: 0,
            child_nwk: None,
            rx_floor: None,
        }];
        let trust_center = TrustCenterImage {
            hashed_root: Some([0x55; 16]),
            keys: &keyless,
        };
        let image = A.image();
        boot!(nv, |port| {
            pollster::block_on(port.clear_for_network(&image)).unwrap();
            port.app_mut().device_mut().mac_mut().set_aes_failures(1);
            assert_eq!(
                pollster::block_on(port.install_network(&image, &[], &trust_center)),
                Err(OpError::Storage)
            );
            assert_eq!(port.state(), NetworkState::None);
            let installed =
                pollster::block_on(port.install_network(&image, &[], &trust_center)).unwrap();
            assert_eq!((installed.stored, installed.refused), (1, 0));
        });
        let keys = started(&mut nv).unwrap().keys;
        assert!(keys.contains_key(&ieee(0x41)));
    });
}

const DEVICE: [u8; 8] = [0x51; 8];
const DEVICE_KEY: [u8; 16] = [0x52; 16];
/// What the backup says: the first outgoing APS counter and the incoming one
/// of [`DEVICE`].
const BACKUP_APS: u32 = 5_000_000;
const BACKUP_FLOOR: u32 = 100;
/// How far the network went since.
const USED_APS: u32 = 5_600_000;
const HEARD: u32 = 500;

fn restore_backup<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    key: [u8; 16],
    hashed_root: Option<[u8; 16]>,
) -> Result<(), OpError> {
    let key = hashed_root.is_none().then_some(key);
    restore_device(port, key, hashed_root, Some(BACKUP_FLOOR))
}

/// Restores [`OLD`] with [`DEVICE`] as its only device.
fn restore_device<A: TcApp<Mac = MockMac>>(
    port: &mut TcPort<A>,
    key: Option<[u8; 16]>,
    hashed_root: Option<[u8; 16]>,
    rx_floor: Option<u32>,
) -> Result<(), OpError> {
    let image = NetworkImage {
        aps_fc_start: BACKUP_APS,
        ..OLD.image()
    };
    let mut keys = [RestoredKey {
        ieee: DEVICE,
        key,
        origin: 3,
        attrs: 2,
        child_nwk: None,
        rx_floor,
    }];
    pollster::block_on(port.clear_for_network(&image))?;
    port.raise_incoming_floors(&mut keys, hashed_root)?;
    pollster::block_on(port.install_network(
        &image,
        &[],
        &TrustCenterImage {
            hashed_root,
            keys: &keys,
        },
    ))
    .map(|_| ())
}

fn floor<A: TcApp<Mac = MockMac>>(port: &TcPort<A>) -> u32 {
    (0..)
        .map_while(|index| port.device(index))
        .find(|device| device.ieee == DEVICE)
        .and_then(|device| device.link)
        .expect("the device's key")
        .rx_floor
}

/// NV of the restored network after it went on for a while. The incoming
/// counter since the last store of the Trust Center's table is in the replay
/// journal only.
fn used_network(hashed_root: Option<[u8; 16]>) -> Nv {
    let key = hashed_root.is_none().then_some(DEVICE_KEY);
    network_that_heard(key, hashed_root, HEARD)
}

fn network_that_heard(key: Option<[u8; 16]>, hashed_root: Option<[u8; 16]>, heard: u32) -> Nv {
    let mut nv = Nv {
        security: RamSecurityStateStore::new(),
        children: RamChildTableStore::new(),
        trust_center: trust_center_journal(Flash::default()),
        aps: RamApsTableStore::new(),
        gp: RamGpProxyStore::new(),
    };
    let key = boot!(nv, |port| {
        restore_device(&mut port, key, hashed_root, None).unwrap();
        pollster::block_on(port.init(0, USED_APS)).unwrap();
        port.device(0).unwrap().link.unwrap().key
    });
    nv.security
        .commit_replay_counter(PersistentReplayCounter::Aps(
            ApsReplayCounter::from_verified(
                ApsKeyOrigin::KeyPair {
                    partner: DEVICE,
                    key_type: ApsKeyType::TrustCenterLinkKey,
                },
                DEVICE,
                &key,
                heard,
            ),
        ))
        .unwrap();
    nv
}

/// The same old backup is restored again and again, with a fault at every
/// write of the first time: no outgoing APS counter is used twice, and no
/// frame received before is taken again.
#[test]
fn counters_never_go_back() {
    on_large_stack(|| {
        for running in [true, false] {
            for wipe in [false, true] {
                for fault in FAULTS {
                    for writes in 0.. {
                        let label =
                            format!("running {running}, wipe {wipe}, {fault:?} at {writes}");
                        let mut nv = used_network(None);
                        let mut used = USED_APS;
                        boot!(nv, |port| {
                            if running {
                                pollster::block_on(port.init(0, 0)).unwrap();
                                used = port.frame_counters().aps_current;
                                assert!(used >= USED_APS);
                                assert_eq!(floor(&port), HEARD);
                            }
                            arm(writes, fault);
                            let _ = if wipe {
                                pollster::block_on(port.leave_reset(false))
                            } else {
                                restore_backup(&mut port, DEVICE_KEY, None)
                            };
                        });
                        let done = disarm();
                        // A wiped table is gone with its floors.
                        let mut heard = if wipe { BACKUP_FLOOR } else { HEARD };
                        for _ in 0..2 {
                            boot!(nv, |port| {
                                restore_backup(&mut port, DEVICE_KEY, None).unwrap();
                                let counters = port.frame_counters();
                                assert!(counters.aps_current >= used, "{label}: {counters:?}");
                                used = counters.aps_current + 1;
                                assert!(floor(&port) >= heard, "{label}: {}", floor(&port));
                                heard = floor(&port);
                            });
                            // Also without the Trust Center's journal.
                            let record = nv.security.load().unwrap().unwrap();
                            assert!(record.ended_networks_aps_limit() >= USED_APS, "{label}");
                        }
                        if done {
                            break;
                        }
                    }
                }
            }
        }
    });
}

/// A network the NCP forms itself after a wipe also starts above the APS
/// counters of the one before: devices without an exchanged key have the
/// same well-known one there.
#[test]
fn a_formed_network_starts_above_the_wiped_one() {
    on_large_stack(|| {
        let mut nv = used_network(None);
        boot!(nv, |port| {
            pollster::block_on(port.leave_reset(false)).unwrap();
        });
        for _ in 0..2 {
            boot!(nv, |port| {
                pollster::block_on(port.leave_reset(false)).unwrap();
            });
        }
        boot!(nv, |port| {
            pollster::block_on(port.form(ncp_chosen())).unwrap();
            assert!(port.frame_counters().aps_current >= USED_APS);
        });
    });
}

/// Another key starts with the backup's counter, and a key derived from the
/// EmberZNet root keeps its own.
#[test]
fn incoming_counters_belong_to_the_key() {
    on_large_stack(|| {
        let mut nv = used_network(None);
        boot!(nv, |port| {
            restore_backup(&mut port, [0x53; 16], None).unwrap();
            assert_eq!(floor(&port), BACKUP_FLOOR);
        });
        let root = Some([0x55; 16]);
        let mut nv = used_network(root);
        boot!(nv, |port| {
            restore_backup(&mut port, [0; 16], root).unwrap();
            assert_eq!(floor(&port), HEARD);
            restore_backup(&mut port, [0; 16], Some([0x56; 16])).unwrap();
            assert_eq!(floor(&port), BACKUP_FLOOR);
        });
    });
}

/// A restore takes the keys of the whole table in one store, before the
/// network's record: with a power cut there are all of them or no network.
#[test]
fn the_whole_table_is_restored_at_once() {
    const DEVICES: usize = zigbee_bdb::trust_center::MAX_TRUST_CENTER_DEVICES;
    fn keys() -> Vec<RestoredKey> {
        (0..DEVICES)
            .map(|index| RestoredKey {
                ieee: (0x5100_0000_0000 + index as u64).to_le_bytes(),
                key: Some([index as u8 ^ 0xA5; 16]),
                origin: 2,
                attrs: 2,
                child_nwk: None,
                rx_floor: Some(1 + index as u32),
            })
            .collect()
    }
    on_large_stack(|| {
        for writes in 0.. {
            let mut nv = old_network();
            let result = boot!(nv, |port| {
                pollster::block_on(port.init(0, 0)).unwrap();
                arm(writes, Fault::Cut);
                pollster::block_on(async {
                    port.clear_for_network(&A.image()).await?;
                    let trust_center = TrustCenterImage {
                        hashed_root: None,
                        keys: &keys(),
                    };
                    port.install_network(&A.image(), &[], &trust_center).await
                })
            });
            let done = disarm();
            boot!(nv, |port| {
                if port.state() != NetworkState::None && port.info().pan_id == A.pan_id {
                    pollster::block_on(port.init(0, 0)).unwrap();
                    let known: Vec<_> = (0..)
                        .map_while(|index| port.device(index))
                        .map(|device| (device.ieee, device.link.unwrap()))
                        .map(|(ieee, link)| (ieee, link.key, link.rx_floor))
                        .collect();
                    let expected: Vec<_> = keys()
                        .iter()
                        .map(|key| (key.ieee, key.key.unwrap(), key.rx_floor.unwrap()))
                        .collect();
                    assert_eq!(known, expected, "{writes} writes");
                }
            });
            if done {
                let installed = result.unwrap();
                assert_eq!(
                    (usize::from(installed.stored), installed.refused),
                    (DEVICES, 0)
                );
                break;
            }
        }
        // A device given twice counts once.
        let mut nv = old_network();
        boot!(nv, |port| {
            let mut keys = keys();
            keys[DEVICES - 1].ieee = keys[0].ieee;
            pollster::block_on(port.clear_for_network(&A.image())).unwrap();
            let trust_center = TrustCenterImage {
                hashed_root: None,
                keys: &keys,
            };
            let installed =
                pollster::block_on(port.install_network(&A.image(), &[], &trust_center)).unwrap();
            assert_eq!(
                (usize::from(installed.stored), installed.refused),
                (DEVICES - 1, 1)
            );
        });
    });
}

/// The same key keeps its counter however the backup gives it: as such, or as
/// the root it is derived from. What the backup calls it does not matter.
#[test]
fn a_derived_key_is_the_same_as_that_key_given() {
    on_large_stack(|| {
        let root = Some([0x55; 16]);
        let derived = zigbee_aps::security::derive_ezsp_hashed_link_key(&[0x55; 16], &DEVICE);
        for (before, after, floor_after) in [
            ((Some(derived), None), (None, root), HEARD),
            ((None, root), (Some(derived), None), HEARD),
            ((Some([0x57; 16]), root), (None, root), BACKUP_FLOOR),
        ] {
            let mut nv = network_that_heard(before.0, before.1, HEARD);
            boot!(nv, |port| {
                restore_device(&mut port, after.0, after.1, Some(BACKUP_FLOOR)).unwrap();
                assert_eq!(floor(&port), floor_after, "{before:?} {after:?}");
            });
        }
    });
}

/// 0 is a counter like any other: a frame with it is not taken again after a
/// restore whose backup knows of none.
#[test]
fn a_counter_of_zero_is_kept() {
    on_large_stack(|| {
        let valid = |heard: Option<u32>| {
            let mut nv = match heard {
                Some(heard) => network_that_heard(Some(DEVICE_KEY), None, heard),
                None => old_network(),
            };
            boot!(nv, |port| {
                restore_device(&mut port, Some(DEVICE_KEY), None, None).unwrap();
                let security = port.app().device().aps().security();
                let key = security
                    .find_key(&DEVICE, ApsKeyType::TrustCenterLinkKey)
                    .unwrap();
                (key.incoming_frame_counter, key.incoming_frame_counter_valid)
            })
        };
        assert_eq!(valid(Some(0)), (0, true));
        assert_eq!(valid(None), (0, false));
    });
}

/// The counters of the last network that ran outlive networks that never came
/// to be, also several different ones after each other: each fails at every
/// write, by a power cut or an error, in one session or with a restart. Then
/// the old backup is restored.
#[test]
fn a_network_that_never_was_forgets_no_counter() {
    #[derive(Debug, Clone, Copy)]
    enum Attempt {
        Restore(Network),
        Form,
    }
    fn attempt<A: TcApp<Mac = MockMac>>(port: &mut TcPort<A>, attempt: Attempt) {
        let _ = match attempt {
            Attempt::Restore(network) => network.install(port),
            Attempt::Form => pollster::block_on(port.form(ncp_chosen())),
        };
    }
    on_large_stack(|| {
        let mut kept = 0;
        for fault in FAULTS {
            for second in [Attempt::Restore(B), Attempt::Restore(A), Attempt::Form] {
                for restart in [true, false] {
                    if fault == Fault::Cut && !restart {
                        continue;
                    }
                    for writes in 0..12 {
                        let label = format!("{fault:?} at {writes}, {second:?}, {restart}");
                        let mut nv = used_network(None);
                        boot!(nv, |port| {
                            arm(writes, fault);
                            attempt(&mut port, Attempt::Restore(A));
                            if !restart {
                                arm(writes, fault);
                                attempt(&mut port, second);
                            }
                        });
                        if restart {
                            boot!(nv, |port| {
                                arm(writes, fault);
                                attempt(&mut port, second);
                            });
                        }
                        disarm();
                        let there = nv.security.load().unwrap();
                        if there
                            .is_some_and(|state| state.commissioned && state.pan_id != OLD.pan_id)
                        {
                            // It became a network: its counters are the last.
                            continue;
                        }
                        kept += 1;
                        boot!(nv, |port| {
                            restore_backup(&mut port, DEVICE_KEY, None).unwrap();
                            assert_eq!(floor(&port), HEARD, "{label}");
                        });
                    }
                }
            }
        }
        assert!(kept > 50, "{kept}");
    });
}

/// A network that was committed and never started is the last one all the
/// same: the counters of its newer backup stay when an older one follows.
#[test]
fn a_committed_network_need_not_start_to_keep_its_counters() {
    on_large_stack(|| {
        let newer = HEARD + 400;
        let mut committed = 0;
        for writes in 0..12 {
            let mut nv = used_network(None);
            boot!(nv, |port| {
                arm(writes, Fault::Cut);
                let _ = restore_device(&mut port, Some(DEVICE_KEY), None, Some(newer));
            });
            disarm();
            let is_newer = nv.trust_center.load().unwrap().is_some_and(|table| {
                let device = table.device(&DEVICE);
                device.is_some_and(|device| device.incoming_frame_counter == newer)
            });
            let there = nv.security.load().unwrap().unwrap().commissioned && is_newer;
            // A replacement still: the start would have stored it again.
            committed += u32::from(there && nv.trust_center.holds_replacement().unwrap());
            boot!(nv, |port| {
                restore_backup(&mut port, DEVICE_KEY, None).unwrap();
                let least = if there { newer } else { HEARD };
                assert_eq!(floor(&port), least, "cut at {writes}");
            });
        }
        assert!(committed > 0);
    });
}

/// A security record that cannot be read is no reason to put the table of its
/// network aside.
#[test]
fn a_failed_read_costs_no_table() {
    on_large_stack(|| {
        for reads in 1..5 {
            let mut nv = old_network();
            FAILED_READS.set(reads);
            boot!(nv, |port| {
                let _ = pollster::block_on(port.form(ncp_chosen()));
            });
            FAILED_READS.set(0);
            assert_eq!(started(&mut nv), Some(OLD.contents()), "{reads} reads");
        }
    });
}

/// A network the NCP is asked to form by itself needs counters too: without
/// any left nothing is stored.
#[test]
fn a_formation_without_counters_left_stores_nothing() {
    on_large_stack(|| {
        let mut nv = old_network();
        boot!(nv, |port| {
            pollster::block_on(port.init(0, u32::MAX - 0x400)).unwrap();
            pollster::block_on(port.leave_reset(false)).unwrap();
            assert_eq!(
                pollster::block_on(port.form(ncp_chosen())),
                Err(OpError::InvalidParameter)
            );
            assert_eq!(port.state(), NetworkState::None);
        });
        assert_eq!(started(&mut nv), None);
    });
}

/// Without a network in NV the newest Trust Center database names none and has
/// no device, and it holds the APS counter's limit: NCP 0.1.13 takes a
/// database over by its extended PAN ID alone, and reads the limit there only.
/// After a failure that is so from the next start on.
#[test]
fn an_ended_network_leaves_no_table_for_older_firmware() {
    on_large_stack(|| {
        for wipe in [true, false] {
            for fault in FAULTS {
                for writes in 0..12 {
                    let label = format!("wipe {wipe}, {fault:?} at {writes}");
                    let mut nv = used_network(None);
                    let done = boot!(nv, |port| {
                        arm(writes, fault);
                        if wipe {
                            pollster::block_on(port.leave_reset(false)).is_ok()
                        } else {
                            A.install(&mut port).is_ok()
                        }
                    });
                    // A finished wipe leaves nothing to the next start.
                    if !(disarm() && done) {
                        started(&mut nv);
                    }
                    let network = nv.security.load().unwrap();
                    if network.is_some_and(|state| state.commissioned) {
                        continue;
                    }
                    let table = nv.trust_center.load().unwrap().expect(&label);
                    assert!(!table.matches_network(&IEEE), "{label}");
                    assert!(table.devices().is_empty(), "{label}");
                    assert!(table.global_aps_limit() >= USED_APS, "{label}");
                }
            }
        }
    });
}

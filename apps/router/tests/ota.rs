//! `RouterOta`: an always-on End Device and a parent router download an image
//! from an OTA server over the mock MAC, wait for a quiet moment and for the
//! product, save their state and restart.

use core::future::Future;
use core::task::{Context, Poll, Waker};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

use router_app::{
    AlwaysOnEndDeviceApp, ImageTrial, NoDiagnostics, NoStatus, NoSupervisor, OtaStep,
    ParentRouterApp, PersistentChildren, RouterAppError, RouterOta, RouterOtaPolicy, RouterParts,
    RouterPolicy, TrialVerdict,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_aps::frames::{ApsFrameControl, ApsFrameType, ApsHeader};
use zigbee_mac::mock::MockMac;
use zigbee_mac::primitives::{MacFrame, McpsDataIndication};
use zigbee_nwk::DeviceType;
use zigbee_nwk::frames::{LeaveCommand, NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::builder::DeviceBuilder;
use zigbee_runtime::child_store::RamChildTableStore;
use zigbee_runtime::firmware_writer::{FirmwareError, FirmwareWriter, MockFirmwareWriter};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::ota::{OtaConfig, OtaManager};
use zigbee_runtime::ota_client::OtaClientPolicy;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender, WithOta};
use zigbee_runtime::role::{EndDevice, Router};
use zigbee_runtime::security_store::{
    PersistentSecurityState, RamSecurityStateStore, SecurityStateStore, SecurityStoreError,
};
use zigbee_types::{MacAddress, PanId, ShortAddress};
use zigbee_zcl::{ClusterId, DeviceId};

const LOCAL_IEEE: [u8; 8] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
const COORDINATOR_IEEE: [u8; 8] = [0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x00, 0x01];
const NETWORK_KEY: [u8; 16] = [0x42; 16];
const PAN_ID: u16 = 0x1A62;
const SHORT_ADDRESS: u16 = 0x3344;
const NEW_VERSION: u32 = 2;

const QUERY: u8 = 0x01;
const BLOCK: u8 = 0x03;
const END: u8 = 0x06;

/// One second per receive window: a step without traffic is a second.
static POLICY: RouterPolicy = RouterPolicy {
    max_receive_slice_us: 1_000_000,
    ..RouterPolicy::DEFAULT
};

const OTA_POLICY: RouterOtaPolicy = RouterOtaPolicy {
    client: OtaClientPolicy {
        first_query_delay_secs: 20,
        query_interval_secs: 60,
        ..OtaClientPolicy::coordinator(1)
    },
    query_spread_secs: 10,
    max_quiet_wait_secs: 40,
};

type Profile = WithOta<DeviceProfile<RangeExtender>, Writer>;

fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = std::pin::pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}

fn reset() -> ! {
    panic!("reset into the bootloader")
}

/// The mock slot, with an activation that can fail.
struct Writer {
    slot: Box<MockFirmwareWriter>,
    fail_activation: Rc<Cell<bool>>,
    /// Confirmations to refuse, and those done.
    fail_confirm: bool,
    confirmed: u32,
}

impl FirmwareWriter for Writer {
    fn erase_slot(&mut self) -> Result<(), FirmwareError> {
        self.slot.erase_slot()
    }
    fn write_block(&mut self, offset: u32, data: &[u8]) -> Result<(), FirmwareError> {
        self.slot.write_block(offset, data)
    }
    fn verify(&mut self, size: u32, hash: Option<&[u8]>) -> Result<(), FirmwareError> {
        self.slot.verify(size, hash)
    }
    fn activate(&mut self) -> Result<(), FirmwareError> {
        if self.fail_activation.replace(false) {
            return Err(FirmwareError::ActivateFailed);
        }
        self.slot.activate()
    }
    fn confirm_image(&mut self) -> Result<(), FirmwareError> {
        if core::mem::take(&mut self.fail_confirm) {
            return Err(FirmwareError::WriteFailed);
        }
        self.confirmed += 1;
        Ok(())
    }
    fn slot_size(&self) -> u32 {
        self.slot.slot_size()
    }
    fn abort(&mut self) -> Result<(), FirmwareError> {
        self.slot.abort()
    }
}

/// Security store shared with the test, whose next store can fail.
#[derive(Clone)]
struct Store {
    inner: Rc<RefCell<RamSecurityStateStore>>,
    fail: Rc<Cell<bool>>,
}

impl Store {
    fn new(commissioned: bool) -> Self {
        let mut inner = RamSecurityStateStore::new();
        if commissioned {
            let mut state = PersistentSecurityState::empty();
            state.commissioned = true;
            state.extended_pan_id = [0x10; 8];
            state.pan_id = PAN_ID;
            state.short_address = SHORT_ADDRESS;
            state.ieee_address = LOCAL_IEEE;
            state.channel = 15;
            state.depth = 1;
            state.update_id_valid = true;
            state.network_key = NETWORK_KEY;
            state.global_counter_limit = 0x400;
            state.tclk_present = true;
            state.trust_center_address = COORDINATOR_IEEE;
            state.trust_center_link_key = [0x5A; 16];
            state.tclk_counter_limit = 0x400;
            inner.store(&state).unwrap();
        }
        Self {
            inner: Rc::new(RefCell::new(inner)),
            fail: Rc::default(),
        }
    }

    fn check(&self) -> Result<(), SecurityStoreError> {
        if self.fail.get() {
            return Err(SecurityStoreError::Hardware);
        }
        Ok(())
    }
}

impl SecurityStateStore for Store {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        self.check()?;
        self.inner.borrow_mut().load()
    }
    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.check()?;
        self.inner.borrow_mut().store(state)
    }
    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(zigbee_runtime::security_store::PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.inner.borrow_mut().visit_replay_counters(visitor)
    }
    fn commit_replay_counter(
        &mut self,
        replay: zigbee_runtime::security_store::PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        self.inner.borrow_mut().commit_replay_counter(replay)
    }
}

/// An OTA file with a firmware of 200 bytes.
fn ota_file() -> Vec<u8> {
    let firmware: Vec<u8> = (0..200).collect();
    let mut file = Vec::new();
    file.extend(0x0BEE_F11Eu32.to_le_bytes());
    file.extend(0x0100u16.to_le_bytes());
    file.extend(56u16.to_le_bytes());
    file.extend(0u16.to_le_bytes());
    file.extend(0x1234u16.to_le_bytes());
    file.extend(1u16.to_le_bytes());
    file.extend(NEW_VERSION.to_le_bytes());
    file.extend(2u16.to_le_bytes());
    file.extend([0; 32]);
    file.extend((62 + firmware.len() as u32).to_le_bytes());
    file.extend(0u16.to_le_bytes());
    file.extend((firmware.len() as u32).to_le_bytes());
    file.extend(firmware);
    file
}

fn secured(kind: NwkFrameType, counter: u32, payload: &[u8]) -> McpsDataIndication {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: kind as u8,
            protocol_version: 2,
            security: true,
            ..Default::default()
        },
        dst_addr: ShortAddress(SHORT_ADDRESS),
        src_addr: ShortAddress::COORDINATOR,
        radius: 5,
        seq_number: counter as u8,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    let security = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: counter,
        source_address: COORDINATOR_IEEE,
        key_seq_number: 0,
    };
    let aad_len = header_len + security.serialize(&mut bytes[header_len..]);
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], payload, &NETWORK_KEY, &security)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[header_len] &= !0x07;
    McpsDataIndication {
        src_address: MacAddress::Short(PanId(PAN_ID), ShortAddress::COORDINATOR),
        dst_address: MacAddress::Short(PanId(PAN_ID), ShortAddress(SHORT_ADDRESS)),
        lqi: 220,
        payload: MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap(),
        security_use: true,
    }
}

/// The OTA server on the coordinator.
struct Server {
    counter: u32,
    /// Commands received: `(command, file offset of a block request)`.
    requests: Vec<(u8, u32)>,
    /// Highest NWK frame counter the device used.
    device_counter: u32,
    lose_answers: u32,
    /// The coordinator has no OTA server: it answers with Default Responses.
    no_ota_server: bool,
}

impl Server {
    fn new() -> Self {
        Self {
            counter: 1,
            requests: Vec::new(),
            device_counter: 0,
            lose_answers: 0,
            no_ota_server: false,
        }
    }

    fn send(&mut self, mac: &mut MockMac, sequence: u8, command: u8, payload: &[u8]) {
        // Cluster-specific, server to client, no default response.
        self.send_zcl(mac, &[&[0x19, sequence, command], payload].concat());
    }

    fn send_zcl(&mut self, mac: &mut MockMac, zcl: &[u8]) {
        let header = ApsHeader {
            frame_control: ApsFrameControl {
                frame_type: ApsFrameType::Data as u8,
                ..Default::default()
            },
            dst_endpoint: Some(1),
            cluster_id: Some(ClusterId::OTA_UPGRADE.0),
            profile_id: Some(PROFILE_HOME_AUTOMATION),
            src_endpoint: Some(1),
            aps_counter: self.counter as u8,
            ..Default::default()
        };
        let mut aps = [0u8; 100];
        let len = header.serialize(&mut aps);
        let end = len + zcl.len();
        aps[len..end].copy_from_slice(zcl);
        mac.enqueue_rx(secured(NwkFrameType::Data, self.counter, &aps[..end]));
        self.counter += 1;
    }

    fn notify(&mut self, mac: &mut MockMac) {
        self.send(mac, 0, 0x00, &[0, 100]);
    }

    /// Answer what the device has sent since the last call.
    fn serve(&mut self, mac: &mut MockMac) {
        let frames: Vec<Vec<u8>> = mac
            .tx_history()
            .iter()
            .map(|record| record.payload.as_slice().to_vec())
            .collect();
        mac.clear_tx_history();
        for frame in frames {
            let bytes = &frame[..];
            let (_, header_len) = NwkHeader::parse(bytes).unwrap();
            let (security, len) = NwkSecurityHeader::parse(&bytes[header_len..]).unwrap();
            self.device_counter = self.device_counter.max(security.frame_counter);
            let mut aad = bytes[..header_len + len].to_vec();
            aad[header_len] = (aad[header_len] & !0x07) | 0x05;
            let Some(aps) = NwkSecurity::new().decrypt(
                &aad,
                &bytes[header_len + len..],
                &NETWORK_KEY,
                &security,
            ) else {
                continue;
            };
            let Some((header, len)) = ApsHeader::parse(&aps) else {
                continue;
            };
            if header.cluster_id == Some(ClusterId::OTA_UPGRADE.0) {
                self.answer(mac, &aps[len..]);
            }
        }
    }

    fn answer(&mut self, mac: &mut MockMac, zcl: &[u8]) {
        let (sequence, command) = (zcl[1], zcl[2]);
        let offset = match command {
            BLOCK => u32::from_le_bytes(zcl[12..16].try_into().unwrap()),
            _ => 0,
        };
        self.requests.push((command, offset));
        if self.lose_answers != 0 {
            self.lose_answers -= 1;
            return;
        }
        if self.no_ota_server {
            // Global Default Response: UNSUP_CLUSTER.
            self.send_zcl(mac, &[0x18, sequence, 0x0B, command, 0xC3]);
            return;
        }
        let file = ota_file();
        let mut identity = Vec::new();
        identity.extend(0x1234u16.to_le_bytes());
        identity.extend(1u16.to_le_bytes());
        identity.extend(NEW_VERSION.to_le_bytes());
        match command {
            QUERY => {
                let mut answer = vec![0];
                answer.extend(identity);
                answer.extend((file.len() as u32).to_le_bytes());
                self.send(mac, sequence, 0x02, &answer);
            }
            BLOCK => {
                let start = offset as usize;
                let block = &file[start..(start + 48).min(file.len())];
                let mut answer = vec![0];
                answer.extend(identity);
                answer.extend(offset.to_le_bytes());
                answer.push(block.len() as u8);
                answer.extend(block);
                self.send(mac, sequence, 0x05, &answer);
            }
            END => {
                let mut answer = identity;
                answer.extend([0; 8]); // now
                self.send(mac, sequence, 0x07, &answer);
            }
            _ => panic!("unexpected OTA command {command:#04x}"),
        }
    }

    fn count(&self, command: u8) -> usize {
        self.requests.iter().filter(|(c, _)| *c == command).count()
    }
}

fn profile(fail_activation: &Rc<Cell<bool>>) -> Profile {
    let config = OtaConfig {
        manufacturer_code: 0x1234,
        image_type: 1,
        current_version: 1,
        endpoint: 1,
        ..OtaConfig::default()
    };
    let writer = Writer {
        slot: Box::new(MockFirmwareWriter::new(4096)),
        fail_activation: fail_activation.clone(),
        fail_confirm: false,
        confirmed: 0,
    };
    WithOta::new(
        DeviceProfile::new(
            1,
            PROFILE_HOME_AUTOMATION,
            DeviceId::RANGE_EXTENDER,
            RangeExtender,
        ),
        OtaManager::new(writer, config),
    )
    .unwrap()
}

fn builder(profile: &mut Profile) -> DeviceBuilder<MockMac> {
    let mut mac = MockMac::new(LOCAL_IEEE);
    mac.set_rx_delay_us(u32::MAX);
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
}

fn end_device(profile: &mut Profile) -> ZigbeeDevice<MockMac, EndDevice> {
    builder(profile).device_type(DeviceType::EndDevice).build()
}

fn router(profile: &mut Profile) -> ZigbeeDevice<MockMac, Router> {
    builder(profile).build_router()
}

/// A queued frame arrives at once; without one the window lasts its second.
fn arm_receiver(mac: &mut MockMac) {
    let waiting = mac.queued_rx() != 0;
    mac.set_rx_delay_us(if waiting { 0 } else { u32::MAX });
}

/// One application step, the OTA client after it, then the server.
macro_rules! step {
    ($app:expr, $ota:expr, $server:expr) => {{
        arm_receiver($app.node_mut().device_mut().mac_mut());
        let events = block_on($app.step()).unwrap();
        let result = block_on($ota.after_step($app.node_mut(), &events));
        $server.serve($app.node_mut().device_mut().mac_mut());
        result
    }};
}

/// Step until the client reports `$wanted`; the number of steps.
macro_rules! step_until {
    ($wanted:expr, $app:expr, $ota:expr, $server:expr) => {{
        let mut steps = 0;
        while step!($app, $ota, $server) != $wanted {
            steps += 1;
            assert!(steps < 500, "not {:?}: {:?}", $wanted, $server.requests);
        }
        steps
    }};
}

/// Step while `$busy`; no step may report `RestartReady`.
macro_rules! step_while {
    ($busy:expr, $app:expr, $ota:expr, $server:expr) => {{
        let mut steps = 0;
        while $busy {
            assert_ne!(step!($app, $ota, $server), OtaStep::RestartReady);
            steps += 1;
            assert!(steps < 500, "stuck: {:?}", $server.requests);
        }
    }};
}

macro_rules! end_device_app {
    ($app:ident, $store:expr, $fail:expr) => {
        let mut profile = profile($fail);
        let mut device = end_device(&mut profile);
        let mut security = $store.clone();
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let parts = RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics);
        let mut $app = AlwaysOnEndDeviceApp::new(node, &POLICY, parts).unwrap();
        block_on($app.initialize()).unwrap();
    };
}

macro_rules! router_app {
    ($app:ident, $store:expr) => {
        let mut profile = profile(&Rc::default());
        let mut device = router(&mut profile);
        let mut security = $store.clone();
        let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
        let children = PersistentChildren::new(RamChildTableStore::new());
        let parts = RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics);
        let mut $app = ParentRouterApp::new(node, children, &POLICY, parts).unwrap();
        #[cfg(feature = "green-power")]
        let mut gp_store = zigbee_runtime::gp_store::RamGpProxyStore::new();
        #[cfg(feature = "green-power")]
        $app.set_green_power_store(&mut gp_store);
        block_on($app.initialize()).unwrap();
    };
}

macro_rules! activated {
    ($app:expr) => {
        $app.node().profile().ota().writer().slot.is_activated()
    };
}

/// From the first query to the restart, the same for both roles.
macro_rules! check_upgrade {
    ($app:ident, $store:expr) => {{
        let mut ota = RouterOta::new(OTA_POLICY, true, reset);
        let mut server = Server::new();

        let idle = step_until!(OtaStep::Active, $app, ota, server);
        assert!((19..=31).contains(&idle), "first query after {idle} s");
        assert_eq!(server.count(QUERY), 1);

        step_until!(OtaStep::RestartReady, $app, ota, server);
        let offsets: Vec<u32> = server
            .requests
            .iter()
            .filter(|(command, _)| *command == BLOCK)
            .map(|(_, offset)| *offset)
            .collect();
        assert_eq!(offsets, [0, 48, 96, 144, 192, 240]);
        assert_eq!(server.count(END), 1);

        // The product is busy: nothing restarts, and neither another notify nor
        // the next scheduled query disturbs the staged image.
        let requests = server.requests.len();
        server.notify($app.node_mut().device_mut().mac_mut());
        for _ in 0..100 {
            step!($app, ota, server);
        }
        assert_eq!(step!($app, ota, server), OtaStep::RestartReady);
        assert_eq!(server.requests.len(), requests);
        assert!(!activated!($app));

        let prepared = block_on($app.prepare_restart()).unwrap();
        let restart = std::panic::catch_unwind(core::panic::AssertUnwindSafe(|| {
            ota.restart($app.node_mut(), prepared);
        }));
        assert!(restart.is_err(), "resets after the activation");
        assert!(activated!($app));

        // The next boot starts above every frame counter that was used.
        let state = $store.clone().load().unwrap().unwrap();
        assert!(state.commissioned && state.short_address == SHORT_ADDRESS);
        assert!(server.device_counter > 0x400);
        assert!(state.global_counter_limit > server.device_counter);
    }};
}

#[test]
fn an_always_on_end_device_upgrades_when_the_product_allows_it() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    check_upgrade!(app, store);
}

#[test]
fn a_parent_router_upgrades_when_the_product_allows_it() {
    let store = Store::new(true);
    router_app!(app, store);
    check_upgrade!(app, store);
}

#[test]
fn a_router_does_not_restart_while_joining_is_open() {
    let store = Store::new(true);
    router_app!(app, store);
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    step_until!(OtaStep::Active, app, ota, server);
    block_on(app.node_mut().device_mut().permit_joining(30)).unwrap();
    step_while!(server.count(END) == 0, app, ota, server);
    let waited = step_until!(OtaStep::RestartReady, app, ota, server);
    let nwk = app.node().device().bdb().zdo().nwk();
    assert!(!nwk.nib().permit_joining);
    assert!((10..=31).contains(&waited), "waited {waited} s");
}

#[test]
fn a_network_that_stays_open_does_not_hold_the_restart_for_ever() {
    let store = Store::new(true);
    router_app!(app, store);
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    step_until!(OtaStep::Active, app, ota, server);
    // 255: open until it is closed.
    block_on(app.node_mut().device_mut().permit_joining(255)).unwrap();
    step_while!(server.count(END) == 0, app, ota, server);
    let waited = step_until!(OtaStep::RestartReady, app, ota, server);
    let nwk = app.node().device().bdb().zdo().nwk();
    assert!(nwk.nib().permit_joining);
    assert!((38..=42).contains(&waited), "waited {waited} s");
}

#[test]
fn lost_answers_are_asked_for_again() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.notify(app.node_mut().device_mut().mac_mut());
    step_while!(server.count(BLOCK) < 3, app, ota, server);
    server.lose_answers = 2;
    step_until!(OtaStep::RestartReady, app, ota, server);
    let repeats = server.count(BLOCK) - 6;
    assert_eq!(repeats, 2, "{:?}", server.requests);
}

#[test]
fn a_failed_save_does_not_restart_and_can_be_repeated() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.notify(app.node_mut().device_mut().mac_mut());
    step_until!(OtaStep::RestartReady, app, ota, server);

    store.fail.set(true);
    let error = block_on(app.prepare_restart()).unwrap_err();
    assert_eq!(
        error,
        RouterAppError::Security(SecurityStoreError::Hardware)
    );
    store.fail.set(false);
    assert!(!activated!(app));
    assert_eq!(step!(app, ota, server), OtaStep::RestartReady);
    assert!(block_on(app.prepare_restart()).is_ok());
}

#[test]
fn a_failed_activation_keeps_the_device_running_and_a_new_session_works() {
    let store = Store::new(true);
    let fail = Rc::new(Cell::new(true));
    end_device_app!(app, store, &fail);
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.notify(app.node_mut().device_mut().mac_mut());
    step_until!(OtaStep::RestartReady, app, ota, server);
    let prepared = block_on(app.prepare_restart()).unwrap();
    let error = ota.restart(app.node_mut(), prepared);
    assert_eq!(error, FirmwareError::ActivateFailed);
    assert_eq!(step!(app, ota, server), OtaStep::Idle);

    server.notify(app.node_mut().device_mut().mac_mut());
    step_until!(OtaStep::RestartReady, app, ota, server);
    assert_eq!(server.count(END), 2);
}

#[test]
fn a_pending_factory_reset_is_not_lost_in_a_restart() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let leave = LeaveCommand {
        remove_children: false,
        request: true,
        rejoin: false,
    };
    let command = [NwkCommandId::Leave as u8, leave.serialize()];
    let frame = secured(NwkFrameType::Command, 1, &command);
    let mac = app.node_mut().device_mut().mac_mut();
    mac.enqueue_rx(frame);
    arm_receiver(mac);
    block_on(app.step_deferred_factory_reset()).unwrap();
    assert!(app.factory_reset_pending());
    assert_eq!(
        block_on(app.prepare_restart()).unwrap_err(),
        RouterAppError::FactoryResetPending
    );
}

#[test]
fn a_device_without_a_network_or_a_loader_sends_nothing() {
    // A loader that trusts none of the build's keys.
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, false, reset);
    let mut server = Server::new();
    for _ in 0..60 {
        assert_eq!(step!(app, ota, server), OtaStep::Idle);
    }
    assert!(server.requests.is_empty());

    // No network: the time before joining does not count.
    let store = Store::new(false);
    let mut profile = profile(&Rc::default());
    let mut device = end_device(&mut profile);
    let mut security = store.clone();
    let node = ZigbeeNode::new(&mut device, &mut security, &mut profile);
    let parts = RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics);
    let mut app = AlwaysOnEndDeviceApp::new(node, &POLICY, parts).unwrap();
    block_on(app.initialize()).unwrap();
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    for _ in 0..60 {
        let events = block_on(app.step()).unwrap();
        assert_eq!(
            block_on(ota.after_step(app.node_mut(), &events)),
            OtaStep::Idle
        );
    }
}

/// Steps (seconds) until the trial of `$app` has a verdict.
macro_rules! step_until_verdict {
    ($app:expr, $ota:expr, $server:expr, $works:expr) => {{
        let mut steps = 0u32;
        let works = $works;
        loop {
            step!($app, $ota, $server);
            steps += 1;
            assert!(steps < 1_000, "no verdict");
            match $ota.trial_verdict(works(steps)) {
                TrialVerdict::Wait => {}
                verdict => break (verdict, steps),
            }
        }
    }};
}

const WINDOW_SECS: core::ops::RangeInclusive<u32> = 899..=902;

#[test]
fn an_answer_of_the_server_confirms_an_image_on_trial() {
    let store = Store::new(true);
    router_app!(app, store);
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    assert_eq!(ota.trial_verdict(true), TrialVerdict::Wait);
    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| true);
    assert_eq!(verdict, TrialVerdict::Confirm);
    assert!((5..10).contains(&secs), "confirmed after {secs} s");

    // A flash error: the trial goes on.
    app.node_mut()
        .profile_mut()
        .ota_mut()
        .writer_mut()
        .fail_confirm = true;
    assert!(!ota.confirm_image(app.node_mut()));
    assert_eq!(ota.trial_verdict(true), TrialVerdict::Confirm);
    assert!(ota.confirm_image(app.node_mut()));
    assert_eq!(app.node().profile().ota().writer().confirmed, 1);
    assert_eq!(ota.trial_verdict(true), TrialVerdict::Wait);
}

#[test]
fn a_coordinator_without_an_ota_server_confirms_too() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.no_ota_server = true;
    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| true);
    assert_eq!(verdict, TrialVerdict::Confirm);
    assert!(secs < 10, "confirmed after {secs} s");
}

#[test]
fn a_lost_answer_is_asked_for_again() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.lose_answers = 1;
    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| true);
    assert_eq!(verdict, TrialVerdict::Confirm);
    assert!((60..200).contains(&secs), "confirmed after {secs} s");
}

/// The free slot may hold the previous image.
#[test]
fn nothing_is_staged_during_a_trial() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    ota.begin_trial(ImageTrial::WINDOW_MS);
    // The server offers an image at once; the product does not work yet.
    for _ in 0..200 {
        step!(app, ota, server);
        assert_eq!(ota.trial_verdict(false), TrialVerdict::Wait);
    }
    server.notify(app.node_mut().device_mut().mac_mut());
    for _ in 0..10 {
        step!(app, ota, server);
    }
    assert!(server.count(QUERY) >= 2);
    assert_eq!(server.count(BLOCK), 0);

    assert_eq!(ota.trial_verdict(true), TrialVerdict::Confirm);
    assert!(ota.confirm_image(app.node_mut()));
    // The scheduled queries go on, and the offer is taken.
    step_until!(OtaStep::RestartReady, app, ota, server);
}

/// An image that hears the network but whose frames reach nobody: only the
/// whole window confirms it.
#[test]
fn hearing_the_network_is_no_proof() {
    let store = Store::new(true);
    router_app!(app, store);
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.lose_answers = u32::MAX;
    // A frame the device did not ask for.
    let mac = app.node_mut().device_mut().mac_mut();
    server.send(mac, 7, 0x05, &[0x95]);
    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| true);
    assert_eq!(verdict, TrialVerdict::Confirm);
    assert!(WINDOW_SECS.contains(&secs), "after {secs} s");
    assert!(server.count(QUERY) > 5, "it went on asking");
}

#[test]
fn an_image_that_hears_nothing_is_rolled_back() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    server.lose_answers = u32::MAX;
    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| true);
    assert_eq!(verdict, TrialVerdict::RollBack);
    assert!(WINDOW_SECS.contains(&secs), "after {secs} s");
}

#[test]
fn an_image_whose_product_does_not_work_is_not_confirmed() {
    let store = Store::new(true);
    end_device_app!(app, store, &Rc::default());
    let mut ota = RouterOta::new(OTA_POLICY, true, reset);
    let mut server = Server::new();
    ota.begin_trial(ImageTrial::WINDOW_MS);
    // The serial link comes up after a minute.
    let (verdict, secs) = step_until_verdict!(app, ota, server, |secs| secs >= 60);
    assert_eq!((verdict, secs), (TrialVerdict::Confirm, 60));

    ota.begin_trial(ImageTrial::WINDOW_MS);
    let (verdict, secs) = step_until_verdict!(app, ota, server, |_| false);
    assert_eq!(verdict, TrialVerdict::RollBack);
    assert!(WINDOW_SECS.contains(&secs), "after {secs} s");
}

//! Trust Center runtime tests on the mock MAC. Shared fixtures live here;
//! the tests are grouped by topic in the submodules.

use core::future::Future;
use core::task::{Context, Poll, Waker};

use super::*;
use crate::security_store::{RamSecurityStateStore, SecurityStateStore};
use crate::trust_center_store::{RamTrustCenterDeviceStore, TrustCenterDeviceStore};
use zigbee_aps::apsme::{
    ApsRequestKeyType, ApsUpdateDeviceStatus, ApsmeRemoveDeviceIndication,
    ApsmeRequestKeyIndication, ApsmeUpdateDeviceIndication, ApsmeVerifyKeyIndication,
};
use zigbee_aps::security::{ApsKeyType, DEFAULT_TC_LINK_KEY, derive_verify_key_hash};
use zigbee_bdb::trust_center::{TrustCenterKeyAttributes, TrustCenterKeyOrigin};
use zigbee_mac::mock::MockMac;
use zigbee_mac::{CapabilityInfo, EdValue, PlatformServices};
use zigbee_types::ChannelMask;

const TC: IeeeAddress = [0x10; 8];
const CHILD_A: IeeeAddress = [0x21; 8];
const CHILD_B: IeeeAddress = [0x22; 8];

#[derive(Debug, Default)]
struct CountingStore {
    inner: RamTrustCenterDeviceStore,
    stores: usize,
}

impl TrustCenterDeviceStore for CountingStore {
    fn load_into(
        &mut self,
        state: &mut PersistentTrustCenterState,
    ) -> Result<bool, TrustCenterStoreError> {
        self.inner.load_into(state)
    }

    fn store(&mut self, state: &PersistentTrustCenterState) -> Result<(), TrustCenterStoreError> {
        self.stores += 1;
        self.inner.store(state)
    }

    fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
        self.inner.clear()
    }
}

#[derive(Debug, Default)]
struct FailingStore {
    inner: RamTrustCenterDeviceStore,
    fail_next_store: bool,
    /// The next store is written and then reported as failed.
    fail_next_check: bool,
    fail_loads: bool,
}

impl TrustCenterDeviceStore for FailingStore {
    fn load_into(
        &mut self,
        state: &mut PersistentTrustCenterState,
    ) -> Result<bool, TrustCenterStoreError> {
        if self.fail_loads {
            // A reload that fails half way leaves `state` garbled.
            state.reset([0x5A; 8]);
            return Err(TrustCenterStoreError::Hardware);
        }
        self.inner.load_into(state)
    }

    fn store(&mut self, state: &PersistentTrustCenterState) -> Result<(), TrustCenterStoreError> {
        if self.fail_next_store {
            self.fail_next_store = false;
            return Err(TrustCenterStoreError::Hardware);
        }
        self.inner.store(state)?;
        if core::mem::take(&mut self.fail_next_check) {
            return Err(TrustCenterStoreError::Hardware);
        }
        Ok(())
    }

    fn clear(&mut self) -> Result<(), TrustCenterStoreError> {
        self.inner.clear()
    }
}

fn block_on<F: Future>(future: F) -> F::Output {
    let mut context = Context::from_waker(Waker::noop());
    let mut future = std::pin::pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
        std::thread::yield_now();
    }
}

fn coordinator_with_security_store() -> (ZigbeeDevice<MockMac>, RamSecurityStateStore) {
    let mut mac = MockMac::new(TC);
    mac.add_energy(EdValue {
        channel: 11,
        energy: 80,
    });
    mac.add_energy(EdValue {
        channel: 15,
        energy: 10,
    });
    let mut device = crate::ZigbeeDevice::builder(mac)
        .channels(ChannelMask((1u32 << 11) | (1u32 << 15)))
        .build_coordinator();
    let mut security_store = RamSecurityStateStore::new();
    block_on(device.start_or_resume_coordinator_with_security_store(&mut security_store)).unwrap();
    device.bdb_mut().attributes_mut().trust_center_allow_joins = true;
    device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
    device.mac_mut().clear_tx_history();
    (device, security_store)
}

fn coordinator() -> ZigbeeDevice<MockMac> {
    coordinator_with_security_store().0
}

fn restored_coordinator(security_store: &mut RamSecurityStateStore) -> ZigbeeDevice<MockMac> {
    let mut device = crate::ZigbeeDevice::builder(MockMac::new(TC)).build_coordinator();
    block_on(device.start_or_resume_coordinator_with_security_store(security_store)).unwrap();
    device.bdb_mut().attributes_mut().trust_center_allow_joins = true;
    device.aps_mut().nwk_mut().nib_mut().permit_joining = true;
    device.mac_mut().clear_tx_history();
    device
}

fn begin_rotation<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    security_store: &mut RamSecurityStateStore,
    method: NetworkKeyUpdateMethod,
) -> u8 {
    let target = runtime.prepare_network_key_rotation(device).unwrap();
    assert!(device.refresh_security_state(security_store).unwrap());
    runtime
        .commit_network_key_rotation(device, target, method)
        .unwrap();
    target
}

fn add_child(device: &mut ZigbeeDevice<MockMac>, address: IeeeAddress) -> ShortAddress {
    device
        .aps_mut()
        .nwk_mut()
        .handle_child_association(
            address,
            CapabilityInfo {
                device_type_ffd: false,
                mains_powered: true,
                rx_on_when_idle: true,
                security_capable: true,
                allocate_address: true,
            }
            .to_byte(),
        )
        .unwrap()
}

/// Re-installs a child at the short address it held before a reboot,
/// as a restored child table would. Child addresses are stochastic, so a
/// fresh association after a reboot is not expected to reproduce them.
fn restore_child_at(device: &mut ZigbeeDevice<MockMac>, address: IeeeAddress, short: ShortAddress) {
    assert!(device.aps_mut().nwk_mut().restore_child(
        address,
        short,
        true,
        true,
        false,
        zigbee_nwk::frames::ED_TIMEOUT_ENUM_DEFAULT,
    ));
}

fn begin_join<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    address: IeeeAddress,
    short: ShortAddress,
) {
    block_on(runtime.handle_indication(
        device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: TC,
            device_address: address,
            device_short_address: short,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        }),
    ))
    .unwrap();
}

fn join<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    address: IeeeAddress,
    short: ShortAddress,
) {
    begin_join(runtime, device, address, short);
    assert!(device.aps_mut().nwk_mut().authorize_child(short));
    runtime
        .handle_device_announce(device, address, short, 0x8C)
        .unwrap();
    block_on(runtime.poll(device)).unwrap();
}

fn sleepy_capability() -> u8 {
    CapabilityInfo {
        device_type_ffd: false,
        mains_powered: false,
        rx_on_when_idle: false,
        security_capable: true,
        allocate_address: true,
    }
    .to_byte()
}

fn add_sleepy_child(device: &mut ZigbeeDevice<MockMac>, address: IeeeAddress) -> ShortAddress {
    device
        .aps_mut()
        .nwk_mut()
        .handle_child_association(address, sleepy_capability())
        .unwrap()
}

fn poll_child(device: &mut ZigbeeDevice<MockMac>, short: ShortAddress) {
    let pan = device.aps().nwk().nib().pan_id;
    device
        .mac_mut()
        .enqueue_command_event(zigbee_mac::MacCommandEvent::DataRequest(
            zigbee_mac::MlmeDataRequestIndication {
                source_address: zigbee_types::MacAddress::Short(pan, short),
                destination_address: zigbee_types::MacAddress::Short(
                    pan,
                    ShortAddress::COORDINATOR,
                ),
                lqi: 200,
                security_use: false,
                acked_without_frame_pending: false,
                ack_frame_pending: None,
            },
        ));
    block_on(device.service_parent_commands());
}

/// The table waits for a Verify-Key only of devices whose record has the key,
/// a device that is being removed aside.
fn assert_awaited_keys_are_recorded<S: TrustCenterDeviceStore>(runtime: &TrustCenterRuntime<S>) {
    let state = runtime.live_state().unwrap();
    for device in runtime.table().devices() {
        let address = &device.ieee_address;
        if runtime.table().has_pending_link_key_for(address) {
            let stored = state.device(address).expect("a record of the device");
            assert!(stored.pending_link_key.is_some() || stored.removal_pending);
        }
    }
}

fn complete_pending_submission<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
) {
    assert!(runtime.pending_delivery.is_some());
    block_on(runtime.poll(device)).unwrap();
    assert_awaited_keys_are_recorded(runtime);
    assert_security_commands_do_not_request_ack(device);
}

/// Run the Trust Center for `secs` seconds of radio time, one poll per
/// second.
fn run_seconds<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
    secs: u32,
) {
    for _ in 0..secs {
        block_on(device.mac_mut().delay_micros(1_000_000));
        block_on(runtime.poll(device)).unwrap();
        assert_awaited_keys_are_recorded(runtime);
    }
}

fn lenient(device: &mut ZigbeeDevice<MockMac>) {
    device
        .bdb_mut()
        .attributes_mut()
        .trust_center_require_key_exchange = false;
}

/// `CHILD_B` joins through the router `CHILD_A` (Update-Device, then
/// the tunnelled network key) and announces itself; returns its
/// address. `CHILD_A` must already be admitted.
fn join_through_router<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &mut ZigbeeDevice<MockMac>,
) -> ShortAddress {
    let child = ShortAddress(0x23D9);
    device.mac_mut().clear_tx_history();
    block_on(runtime.handle_indication(
        device,
        ApsmeSecurityIndication::UpdateDevice(ApsmeUpdateDeviceIndication {
            source_address: CHILD_A,
            device_address: CHILD_B,
            device_short_address: child,
            status: ApsUpdateDeviceStatus::StandardDeviceUnsecuredJoin,
        }),
    ))
    .unwrap();
    assert_eq!(device.mac().tx_history().len(), 1, "the tunnelled key");
    runtime
        .handle_device_announce(device, CHILD_B, child, 0x80)
        .unwrap();
    device.mac_mut().clear_tx_history();
    child
}

/// `address` is admitted at `(parent, short)` on the default global key,
/// with no exchange running, in the table, the APS key table and the
/// journal alike.
fn assert_admitted_on_the_global_key<S: TrustCenterDeviceStore>(
    runtime: &mut TrustCenterRuntime<S>,
    device: &ZigbeeDevice<MockMac>,
    address: IeeeAddress,
    (parent, short): (IeeeAddress, ShortAddress),
) {
    let entry = *runtime.table().device(&address).expect("still admitted");
    assert_eq!(
        (
            entry.parent_address,
            entry.short_address,
            entry.link_key,
            entry.key_origin,
            entry.key_attributes,
            entry.join_timeout_remaining_secs,
        ),
        (
            parent,
            short,
            DEFAULT_TC_LINK_KEY,
            TrustCenterKeyOrigin::DefaultGlobal,
            TrustCenterKeyAttributes::Provisional,
            0,
        )
    );
    assert!(!runtime.table().has_pending_link_key_for(&address));
    // APS secures what it sends to the device (a Transport-Key on a
    // Trust Center rejoin) with the global key the device holds.
    assert_eq!(
        device
            .aps()
            .security()
            .find_key(&address, ApsKeyType::TrustCenterLinkKey)
            .unwrap()
            .key,
        DEFAULT_TC_LINK_KEY
    );
    let persisted = runtime.store_mut().load().unwrap().unwrap();
    let stored = persisted.device(&address).expect("journaled");
    assert_eq!(stored.device, entry);
    assert!(stored.pending_link_key.is_none());
    assert!(!stored.network_key_pending);
    assert!(!stored.removal_pending);
}

fn assert_security_commands_do_not_request_ack(device: &ZigbeeDevice<MockMac>) {
    use zigbee_aps::frames::{ApsFrameType, ApsHeader};
    use zigbee_nwk::frames::{NwkFrameType, NwkHeader};
    use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

    for record in device.mac().tx_history() {
        let bytes = record.payload.as_slice();
        let (nwk, header_len) = NwkHeader::parse(bytes).unwrap();
        if nwk.frame_control.frame_type != NwkFrameType::Data as u8 {
            continue;
        }
        let plaintext;
        let payload = if nwk.frame_control.security {
            let (security, security_len) = NwkSecurityHeader::parse(&bytes[header_len..]).unwrap();
            let aad_len = header_len + security_len;
            let mut aad = bytes[..aad_len].to_vec();
            aad[header_len] = (aad[header_len] & !0x07) | 0x05;
            let key = device
                .aps()
                .nwk()
                .security()
                .key_by_seq(security.key_seq_number)
                .unwrap();
            plaintext = NwkSecurity::new()
                .decrypt(&aad, &bytes[aad_len..], &key.key, &security)
                .unwrap();
            plaintext.as_slice()
        } else {
            &bytes[header_len..]
        };
        let (aps, _) = ApsHeader::parse(payload).unwrap();
        if aps.frame_control.frame_type == ApsFrameType::Command as u8 {
            assert!(!aps.frame_control.ack_request, "R22 4.4.10 requires AR=0");
        }
    }
}

/// The key of the Silicon Labs example install code (zigbee-crypto vector).
const INSTALL_KEY: [u8; 16] = [
    0xFA, 0x80, 0x81, 0xCA, 0xAA, 0x41, 0xD5, 0xAD, 0xE9, 0xB5, 0x65, 0x87, 0x99, 0x26, 0x8B, 0x88,
];

fn live_tc_key(device: &ZigbeeDevice<MockMac>, address: &IeeeAddress) -> Option<[u8; 16]> {
    device
        .aps()
        .security()
        .find_key(address, ApsKeyType::TrustCenterLinkKey)
        .map(|entry| entry.key)
}

mod join_exchange;
mod key_rotation;
mod network_key_delivery;
#[cfg(not(feature = "global-aps-counter"))]
mod removed_keys;
mod restore_and_rejoin;

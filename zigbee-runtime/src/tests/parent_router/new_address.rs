//! An end device gets another short address from its parent (R22 §3.6.1.9.3).

use super::*;
use crate::role::EndDevice;
use crate::security_store::SecurityStoreError;
use zigbee_nwk::frames::{NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};

const OLD: ShortAddress = ShortAddress(0x89AB);
const NEW: ShortAddress = ShortAddress(0x4321);

struct Child {
    device: ZigbeeDevice<MockMac, EndDevice>,
    store: RamSecurityStateStore,
}

impl Child {
    fn new() -> Self {
        let mut state = PersistentSecurityState::empty();
        state.commissioned = true;
        state.extended_pan_id = [0xA5; 8];
        state.pan_id = PAN.0;
        state.short_address = OLD.0;
        state.ieee_address = CHILD_IEEE;
        state.channel = 15;
        state.depth = 1;
        state.parent_address = ROUTER.0;
        state.network_key = NETWORK_KEY;
        state.global_counter_limit = 0x400;
        state.tclk_present = true;
        state.trust_center_address = TC_IEEE;
        state.trust_center_link_key = [4; 16];
        state.tclk_counter_limit = 0x400;
        let mut store = RamSecurityStateStore::new();
        store.store(&state).unwrap();
        let mut device = ZigbeeDevice::builder(MockMac::new(CHILD_IEEE)).build();
        block_on(device.start_or_resume_with_security_store(&mut store)).unwrap();
        device.mac_mut().clear_tx_history();
        Self { device, store }
    }

    /// Its parent sends it this frame.
    fn receive(&mut self, payload: MacFrame) {
        let frame = McpsDataIndication {
            src_address: MacAddress::Short(PAN, ROUTER),
            dst_address: MacAddress::Short(PAN, self.address()),
            lqi: 200,
            payload,
            security_use: false,
        };
        let Self { device, store } = self;
        let event = block_on(device.process_incoming_with_security_store(&frame, &mut [], store));
        event.unwrap();
    }

    fn address(&self) -> ShortAddress {
        self.device.bdb().zdo().nwk().nib().network_address
    }

    fn stored_address(&mut self) -> ShortAddress {
        ShortAddress(self.store.load().unwrap().unwrap().short_address)
    }
}

struct Response {
    from: ShortAddress,
    from_ieee: Option<IeeeAddress>,
    to: ShortAddress,
    to_ieee: Option<IeeeAddress>,
    secured_by: Option<IeeeAddress>,
    address: ShortAddress,
    status: u8,
}

/// The response of the parent as it has to be.
const RESPONSE: Response = Response {
    from: ROUTER,
    from_ieee: Some(ROUTER_IEEE),
    to: OLD,
    to_ieee: Some(CHILD_IEEE),
    secured_by: Some(ROUTER_IEEE),
    address: NEW,
    status: 0,
};

fn frame(response: &Response, counter: u32) -> MacFrame {
    let [low, high] = response.address.0.to_le_bytes();
    let command = [
        NwkCommandId::RejoinResponse as u8,
        low,
        high,
        response.status,
    ];
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Command as u8,
            protocol_version: 0x02,
            security: response.secured_by.is_some(),
            dst_ieee_present: response.to_ieee.is_some(),
            src_ieee_present: response.from_ieee.is_some(),
            ..Default::default()
        },
        dst_addr: response.to,
        src_addr: response.from,
        radius: 1,
        seq_number: counter as u8,
        dst_ieee: response.to_ieee,
        src_ieee: response.from_ieee,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0; 128];
    let len = header.serialize(&mut bytes);
    let Some(source_address) = response.secured_by else {
        bytes[len..len + command.len()].copy_from_slice(&command);
        return MacFrame::from_slice(&bytes[..len + command.len()]).unwrap();
    };
    let security = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter: counter,
        source_address,
        key_seq_number: 0,
    };
    let aad_len = len + security.serialize(&mut bytes[len..]);
    let encrypted = NwkSecurity::new()
        .encrypt(&bytes[..aad_len], &command, &NETWORK_KEY, &security)
        .unwrap();
    bytes[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    bytes[len] &= !0x07;
    MacFrame::from_slice(&bytes[..aad_len + encrypted.len()]).unwrap()
}

/// The parent of a sleepy child finds its address in conflict; the child is
/// this stack, too. After one poll and one announcement both have the new
/// address, stored, and nobody has rejoined.
#[test]
fn a_child_moves_to_the_address_its_parent_gives_it() {
    let mut parent = centralized_router();
    let mut journal = FailingChildStore::default();
    let nwk = parent.bdb_mut().zdo_mut().nwk_mut();
    assert!(nwk.restore_child(CHILD_IEEE, OLD, false, true, false, 8));
    parent.save_child_table(&mut journal).unwrap();
    let mut child = Child::new();

    block_on(parent.reassign_conflicting_child(OLD, CHILD_IEEE));
    block_on(parent.service_pending_child_reassignment(&mut journal)).unwrap();
    parent
        .mac_mut()
        .enqueue_command_event(data_request(MacAddress::Short(PAN, OLD)));
    assert_eq!(block_on(parent.service_parent_commands()).processed, 1);
    let response = &parent.mac().tx_history().last().unwrap().payload;
    let response = MacFrame::from_slice(response.as_slice()).unwrap();
    child.receive(response);

    let new = child.address();
    assert_ne!(new, OLD);
    assert_eq!(child.stored_address(), new);
    assert!(child.device.is_joined());
    let nib = child.device.bdb().zdo().nwk().nib();
    assert!(!nib.device_announce_pending);
    let mac = child.device.mac_mut();
    assert_eq!(mac.poll_count(), 0);
    let [announcement] = mac.tx_history() else {
        panic!("one Device_annce, and nothing else");
    };
    let announcement = McpsDataIndication {
        src_address: MacAddress::Short(PAN, new),
        dst_address: MacAddress::Short(PAN, ROUTER),
        lqi: 200,
        payload: MacFrame::from_slice(announcement.payload.as_slice()).unwrap(),
        security_use: false,
    };
    block_on(parent.process_incoming(&announcement, &mut []));
    let nwk = parent.bdb().zdo().nwk();
    assert_eq!(nwk.known_child_by_ieee(&CHILD_IEEE), Some(new));
    assert_eq!(nwk.find_ieee_by_short(new), Some(CHILD_IEEE));
    assert_eq!(parent.save_child_table_if_dirty(&mut journal), Ok(true));
    let table = journal.load().unwrap().unwrap();
    assert!(table.pending_reassignment().is_none());
    assert_eq!(table.child(&CHILD_IEEE).unwrap().short_address, new.0);
}

/// Everything about it has to be right, or it is ignored.
#[test]
fn a_new_address_is_taken_only_from_the_parent_and_only_if_it_is_meant() {
    const STRANGER: IeeeAddress = [0x77; 8];
    for (case, response) in [
        (
            "another sender",
            Response {
                from: ShortAddress(0x0002),
                ..RESPONSE
            },
        ),
        (
            "no source IEEE",
            Response {
                from_ieee: None,
                ..RESPONSE
            },
        ),
        (
            "another source IEEE",
            Response {
                from_ieee: Some(STRANGER),
                ..RESPONSE
            },
        ),
        (
            "another short address",
            Response {
                to: ShortAddress(0x89AC),
                ..RESPONSE
            },
        ),
        (
            "no destination IEEE",
            Response {
                to_ieee: None,
                ..RESPONSE
            },
        ),
        (
            "another device",
            Response {
                to_ieee: Some(STRANGER),
                ..RESPONSE
            },
        ),
        (
            "not secured",
            Response {
                secured_by: None,
                ..RESPONSE
            },
        ),
        (
            "secured by another device",
            Response {
                secured_by: Some(STRANGER),
                ..RESPONSE
            },
        ),
        (
            "refused",
            Response {
                status: 1,
                ..RESPONSE
            },
        ),
        (
            "the coordinator's",
            Response {
                address: ShortAddress(0),
                ..RESPONSE
            },
        ),
        (
            "the parent's",
            Response {
                address: ROUTER,
                ..RESPONSE
            },
        ),
        (
            "a broadcast address",
            Response {
                address: ShortAddress(0xFFFD),
                ..RESPONSE
            },
        ),
        (
            "its own",
            Response {
                address: OLD,
                ..RESPONSE
            },
        ),
    ] {
        let mut child = Child::new();
        child.receive(frame(&response, 5));
        assert_eq!(child.address(), OLD, "{case}");
        assert_eq!(child.stored_address(), OLD, "{case}");
        // One for another device at this address is an address conflict.
        let conflict = response.to == OLD && response.to_ieee == Some(STRANGER);
        assert!(
            conflict || child.device.mac().tx_history().is_empty(),
            "{case}"
        );
    }
    // The old network key.
    let mut child = Child::new();
    let nwk = child.device.bdb_mut().zdo_mut().nwk_mut();
    nwk.security_mut().set_network_key([0x66; 16], 1);
    nwk.nib_mut().active_key_seq_number = 1;
    child.receive(frame(&RESPONSE, 5));
    assert_eq!(child.address(), OLD);

    let mut child = Child::new();
    child.receive(frame(&RESPONSE, 5));
    assert_eq!(child.address(), NEW);
}

/// The new address is stored before a frame with it is sent.
#[test]
fn a_new_address_that_is_not_stored_is_not_announced() {
    struct FailingStore(RamSecurityStateStore);
    impl SecurityStateStore for FailingStore {
        fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
            self.0.load()
        }
        fn store(&mut self, _: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
            Err(SecurityStoreError::Hardware)
        }
    }
    let Child { mut device, store } = Child::new();
    let mut store = FailingStore(store);
    let frame = McpsDataIndication {
        src_address: MacAddress::Short(PAN, ROUTER),
        dst_address: MacAddress::Short(PAN, OLD),
        lqi: 200,
        payload: frame(&RESPONSE, 5),
        security_use: false,
    };
    let result = block_on(device.process_incoming_with_security_store(&frame, &mut [], &mut store));
    assert!(result.is_err());
    assert!(device.mac().tx_history().is_empty());
    let stored = store.load().unwrap().unwrap();
    assert_eq!(stored.short_address, OLD.0);
}

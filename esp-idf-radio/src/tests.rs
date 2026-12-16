//! Host tests of [`crate::IdfRadioPhy`] against the fake ESP-IDF C API.

use zigbee_crypto::{Aes128Forward, ForwardAesProvider};
use zigbee_mac::{
    AckResult, MacCommandEvent, MacError, PhyAddressFilter, PhyError, PhyRxFrame, PibAttribute,
    PibValue, PlatformServices, PollAckReport, RadioPhy,
};
use zigbee_types::{IeeeAddress, MacAddress, PanId, ShortAddress};

use crate::fake::{self, AckAbort, Call, TxScript, block_on};
use crate::sys;
use crate::{IdfRadioError, IdfRadioPhy, RX_RING_DEPTH, radio_stats};

/// A MAC Data Request (PAN 0x1A62, short source 0x3C5B, ACK requested).
const DATA_REQUEST: [u8; 10] = [0x63, 0x88, 0x42, 0x62, 0x1A, 0x00, 0x00, 0x5B, 0x3C, 0x04];

/// A broadcast data frame (no ACK request).
fn data_frame(sequence: u8) -> [u8; 9] {
    [0x41, 0x88, sequence, 0x62, 0x1A, 0xFF, 0xFF, 0x00, 0x00]
}

/// A unicast data frame with an ACK request.
fn acked_frame(sequence: u8) -> [u8; 12] {
    [
        0x61, 0x88, sequence, 0x62, 0x1A, 0x00, 0x00, 0x5B, 0x3C, 0xAA, 0xBB, 0xCC,
    ]
}

/// An Imm-Ack (MAC bytes) for `sequence`.
fn ack(sequence: u8, frame_pending: bool) -> Vec<u8> {
    vec![if frame_pending { 0x12 } else { 0x02 }, 0x00, sequence]
}

fn phy() -> IdfRadioPhy {
    let phy = IdfRadioPhy::new().expect("radio starts");
    fake::clear_calls();
    phy
}

fn receive(phy: &mut IdfRadioPhy, timeout_us: u32) -> Option<PhyRxFrame> {
    let mut frame = PhyRxFrame::EMPTY;
    block_on(phy.receive(timeout_us, &mut frame))
        .unwrap()
        .then_some(frame)
}

// ── start-up and ownership ─────────────────────────────────────────────

#[test]
fn start_up_configures_filtered_auto_ack_reception() {
    let _env = fake::Env::new();
    let phy = IdfRadioPhy::new().unwrap();
    assert_eq!(
        fake::calls(),
        [
            Call::Register,
            Call::Enable,
            Call::SetPromiscuous(false),
            Call::SetRxWhenIdle(true),
            Call::SetCoordinator(false),
            Call::SetPendingMode(sys::AUTO_PENDING_ENABLE),
            Call::SetTxPower(10),
            Call::ResetPending(true),
            Call::ResetPending(false),
            Call::Receive,
        ]
    );
    let capabilities = phy.capabilities();
    assert!(capabilities.hardware_auto_ack && capabilities.hardware_address_filter);
    assert_eq!(
        (capabilities.tx_power_min, capabilities.tx_power_max),
        (-24, 20)
    );
    assert_eq!(phy.entropy_failure(), None);

    // One radio: the callbacks have no context.
    assert_eq!(IdfRadioPhy::new().err(), Some(IdfRadioError::AlreadyInUse));
    drop(phy);
    let calls = fake::calls();
    assert_eq!(calls[calls.len() - 2..], [Call::Disable, Call::Unregister]);
    drop(IdfRadioPhy::new().unwrap());
}

#[test]
fn a_radio_enabled_elsewhere_is_refused_and_released() {
    let _env = fake::Env::new();
    fake::set_register_result(sys::ESP_FAIL);
    assert_eq!(
        IdfRadioPhy::new().err(),
        Some(IdfRadioError::RegisterCallbacks(sys::ESP_FAIL))
    );
    fake::set_register_result(sys::ESP_OK);
    drop(IdfRadioPhy::new().unwrap());
}

#[test]
fn a_failed_aes_self_test_refuses_the_radio() {
    let _env = fake::Env::new();
    fake::set_aes_corrupt(true);
    assert_eq!(
        IdfRadioPhy::new().err(),
        Some(IdfRadioError::Aes(
            crate::IdfAesError::KnownAnswerTestFailed(1)
        ))
    );
    assert!(!fake::calls().contains(&Call::Enable));
    fake::set_aes_corrupt(false);
    drop(IdfRadioPhy::new().unwrap());
}

// ── receive ────────────────────────────────────────────────────────────

#[test]
fn received_frames_arrive_in_order_and_driver_buffers_return_at_once() {
    let _env = fake::Env::new();
    let mut phy = phy();
    for sequence in 0..3 {
        fake::receive_frame(&data_frame(sequence), -60, false);
    }
    fake::deliver_events();
    // Every driver buffer went back inside its callback.
    assert_eq!(fake::buffers_in_use(), 0);
    assert_eq!(fake::handled().len(), 3);
    for sequence in 0..3 {
        let frame = receive(&mut phy, 1_000).unwrap();
        assert_eq!(frame.as_slice(), data_frame(sequence));
        assert_eq!(frame.lqi, zigbee_mac::lqi::from_rssi_dbm(-60));
        assert!(!frame.acked_without_frame_pending());
    }
    assert_eq!(radio_stats().rx_frames, 3);
}

#[test]
fn a_full_ring_drops_new_frames_but_still_returns_every_driver_buffer() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let total = RX_RING_DEPTH + 3;
    for index in 0..total {
        fake::receive_frame(&data_frame(index as u8), -50, false);
        fake::deliver_events();
    }
    assert_eq!(fake::handled().len(), total);
    assert_eq!(fake::buffers_in_use(), 0);
    let stats = radio_stats();
    assert_eq!(
        (stats.rx_frames, stats.rx_ring_full),
        (RX_RING_DEPTH as u32, 3)
    );
    for index in 0..RX_RING_DEPTH {
        assert_eq!(
            receive(&mut phy, 0).unwrap().as_slice(),
            data_frame(index as u8)
        );
    }
    assert!(receive(&mut phy, 0).is_none());
    // The ring keeps working after an overflow.
    fake::receive_frame(&data_frame(0xEE), -50, false);
    assert_eq!(
        receive(&mut phy, 1_000).unwrap().as_slice(),
        data_frame(0xEE)
    );
}

#[test]
fn a_malformed_frame_is_dropped_and_its_buffer_returned() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::receive_raw_phr(2);
    fake::deliver_events();
    assert_eq!(fake::handled().len(), 1);
    assert_eq!(radio_stats().rx_invalid, 1);
    assert!(receive(&mut phy, 0).is_none());
}

#[test]
fn receive_times_out_on_the_monotonic_clock() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let started = fake::now();
    assert!(receive(&mut phy, 5_000).is_none());
    let waited = fake::now() - started;
    assert!((5_000..6_000).contains(&waited), "waited {waited} µs");
}

#[test]
fn a_frame_arriving_while_waiting_is_returned() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::receive_frame(&data_frame(7), -40, false);
    let frame = receive(&mut phy, 100_000).unwrap();
    assert_eq!(frame.as_slice(), data_frame(7));
}

#[cfg(feature = "rx-rssi")]
#[test]
fn received_rssi_is_the_drivers() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::receive_frame(&data_frame(1), -77, false);
    assert_eq!(receive(&mut phy, 1_000).unwrap().rssi_dbm, -77);
}

/// The marks are the Frame Pending the driver *configured* for each
/// frame's auto-ACK (`frame_info.pending`).
#[test]
fn each_data_request_carries_its_own_auto_ack_decision() {
    let _env = fake::Env::new();
    let mut phy = phy();
    // Acked with Frame Pending: served at once (not marked).
    fake::receive_frame(&DATA_REQUEST, -50, true);
    fake::deliver_events();
    // The driver never clears `pending`; the callback does.
    assert!(!fake::info_pending(0));
    let poll = receive(&mut phy, 0).unwrap();
    assert!(!poll.acked_without_frame_pending());
    // The same driver buffer, acked without Frame Pending: marked.
    fake::receive_frame(&DATA_REQUEST, -50, false);
    let poll = receive(&mut phy, 1_000).unwrap();
    assert!(poll.acked_without_frame_pending());
    // Not a Data Request: never marked.
    fake::receive_frame(&acked_frame(3), -50, true);
    assert!(
        !receive(&mut phy, 1_000)
            .unwrap()
            .acked_without_frame_pending()
    );
}

// ── aborted auto-ACKs (the driver's intent, not an on-air fact) ─────────

/// ESP-IDF v6.1.1 delivers a frame whose auto-ACK was abandoned exactly as
/// an acknowledged one, so no mark may be reported as the ACK's value.
#[test]
fn polls_are_reported_unknown() {
    assert_eq!(
        <IdfRadioPhy as RadioPhy>::POLL_ACK_REPORT,
        PollAckReport::Unknown
    );
}

#[test]
fn an_ack_abandoned_in_the_interrupt_still_delivers_its_frame_with_the_intent_mark() {
    let _env = fake::Env::new();
    let mut phy = phy();
    for reason in [AckAbort::CoexBreak, AckAbort::AckTimeout] {
        for configured_fp in [true, false] {
            fake::receive_frame_ack_aborted(&DATA_REQUEST, -50, configured_fp, reason);
            let poll = receive(&mut phy, 1_000).unwrap();
            assert_eq!(poll.as_slice(), DATA_REQUEST, "{reason:?}");
            // The mark follows the configured FP (it still holds frames
            // back for a poll configured FP = 0: the child repeats an
            // unacknowledged poll).
            assert_eq!(poll.acked_without_frame_pending(), !configured_fp);
        }
    }
    assert_eq!(fake::buffers_in_use(), 0);
    assert_eq!(fake::handled().len(), 4);
}

#[test]
fn an_ack_stopped_by_energy_detect_delivers_its_frame_inside_the_call() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::frame_in_tx_ack(&DATA_REQUEST, -50, true);
    let ed = phy.energy_detect(128);
    assert_eq!(block_on(ed), Ok(zigbee_mac::lqi::ed_from_dbm(-90)));
    // `stop_tx_ack` ran inside `esp_ieee802154_energy_detect`.
    assert_eq!(radio_stats().rx_frames, 1);
    assert_eq!(fake::buffers_in_use(), 0);
    let poll = receive(&mut phy, 0).unwrap();
    assert_eq!(poll.as_slice(), DATA_REQUEST);
    assert!(!poll.acked_without_frame_pending());
}

#[test]
fn an_ack_stopped_by_sleep_is_discarded_with_the_idle_reception() {
    let _env = fake::Env::new();
    let mut phy = phy();
    phy.set_address_filter(Some(PhyAddressFilter {
        pan_id: PanId(0x1A62),
        short_address: ShortAddress(0),
        extended_address: [3; 8],
    }))
    .unwrap();
    fake::frame_in_tx_ack(&DATA_REQUEST, -50, false);
    phy.sleep().unwrap();
    assert_eq!(radio_stats().rx_frames, 1);
    assert_eq!(fake::buffers_in_use(), 0);
    phy.wake().unwrap();
    assert!(receive(&mut phy, 0).is_none());
}

/// Through the parent core: the configured FP drives the hold
/// (`acked_without_frame_pending`), the host gets no value
/// (`ack_frame_pending: None`), for sent and abandoned ACKs alike.
#[test]
fn the_parent_mac_reports_auto_acked_polls_as_unknown() {
    let _env = fake::Env::new();
    let mut mac = phy().into_parent_mac().unwrap();
    mac.set_pib(PibAttribute::MacPanId, PibValue::PanId(PanId(0x1A62)))
        .unwrap();
    mac.set_pib(
        PibAttribute::MacShortAddress,
        PibValue::ShortAddress(ShortAddress(0x0000)),
    )
    .unwrap();
    let cases = [
        (true, None),
        (false, None),
        (true, Some(AckAbort::CoexBreak)),
        (false, Some(AckAbort::AckTimeout)),
    ];
    for (configured_fp, abort) in cases {
        match abort {
            None => fake::receive_frame(&DATA_REQUEST, -50, configured_fp),
            Some(reason) => {
                fake::receive_frame_ack_aborted(&DATA_REQUEST, -50, configured_fp, reason)
            }
        }
        match block_on(mac.command_event(10_000)).unwrap() {
            MacCommandEvent::DataRequest(poll) => {
                assert_eq!(poll.acked_without_frame_pending, !configured_fp);
                assert_eq!(poll.ack_frame_pending, None);
            }
            other => panic!("expected a Data Request, got {other:?}"),
        }
    }
}

// ── transmit ───────────────────────────────────────────────────────────

#[test]
fn an_acknowledged_transmission_reports_the_acks_frame_pending() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_tx(TxScript::Done(Some(ack(0x21, true))));
    let result = block_on(phy.try_transmit_acknowledged(&acked_frame(0x21)));
    assert_eq!(
        result,
        Ok(Some(AckResult {
            frame_pending: true
        }))
    );
    // One CCA + transmission; the PHR covers the FCS the radio appends.
    assert_eq!(
        fake::calls(),
        [Call::Transmit {
            phr: acked_frame(0x21).len() as u8 + 2,
            mac: acked_frame(0x21).to_vec(),
            cca: true
        }]
    );
    // The ACK's driver buffer went back.
    assert_eq!(fake::buffers_in_use(), 0);
    assert_eq!(fake::handled().len(), 1);

    fake::script_tx(TxScript::Done(Some(ack(0x22, false))));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(0x22))),
        Ok(Some(AckResult {
            frame_pending: false
        }))
    );
}

#[test]
fn an_ack_for_another_sequence_number_is_no_ack() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_tx(TxScript::Done(Some(ack(0x99, true))));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(0x21))),
        Ok(None)
    );
    // Sent without an ACK (e.g. promiscuous mode turns ACK RX off).
    fake::script_tx(TxScript::Done(None));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(0x21))),
        Ok(None)
    );
}

#[test]
fn transmit_failures_map_to_the_phy_contract() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let cases = [
        (TxScript::Fail(sys::TX_ERR_NO_ACK), Ok(None)),
        (TxScript::Fail(sys::TX_ERR_INVALID_ACK), Ok(None)),
        (
            TxScript::Fail(sys::TX_ERR_CCA_BUSY),
            Err(PhyError::ChannelBusy),
        ),
        (
            TxScript::Fail(sys::TX_ERR_COEXIST),
            Err(PhyError::ChannelBusy),
        ),
        (
            TxScript::Fail(sys::TX_ERR_SECURITY),
            Err(PhyError::Hardware),
        ),
        // The radio was receiving or ACKing: refused inside the call.
        (
            TxScript::SyncFail(sys::TX_ERR_CCA_BUSY),
            Err(PhyError::ChannelBusy),
        ),
        (
            TxScript::SyncFail(sys::TX_ERR_ABORT),
            Err(PhyError::ChannelBusy),
        ),
    ];
    for (script, expected) in cases {
        fake::script_tx(script.clone());
        assert_eq!(
            block_on(phy.try_transmit_acknowledged(&acked_frame(1))),
            expected,
            "{script:?}"
        );
    }
    // Without an ACK wait, a missing ACK does not fail a sent frame.
    fake::script_tx(TxScript::Fail(sys::TX_ERR_NO_ACK));
    assert_eq!(block_on(phy.try_transmit(&data_frame(1))), Ok(()));
    fake::script_tx(TxScript::Fail(sys::TX_ERR_CCA_BUSY));
    assert_eq!(
        block_on(phy.try_transmit(&data_frame(1))),
        Err(PhyError::ChannelBusy)
    );
    assert_eq!(block_on(phy.try_transmit(&data_frame(2))), Ok(()));
    // Frame limits.
    assert_eq!(
        block_on(phy.try_transmit(&[0; 126])),
        Err(PhyError::FrameTooLong)
    );
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&[0x61, 0x88])),
        Err(PhyError::Unsupported)
    );
    assert_eq!(block_on(phy.send_ack(1, false)), Err(PhyError::Unsupported));
}

#[test]
fn a_transmission_without_result_is_aborted_and_the_radio_stays_usable() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_tx(TxScript::Never);
    let started = fake::now();
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(5))),
        Err(PhyError::ChannelBusy)
    );
    assert!(fake::now() - started >= 20_000);
    assert_eq!(fake::calls().last(), Some(&Call::Receive));
    assert_eq!(radio_stats().tx_timeouts, 1);
    fake::script_tx(TxScript::Done(Some(ack(6, false))));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(6))),
        Ok(Some(AckResult::default()))
    );
}

#[test]
fn a_dropped_transmit_future_aborts_the_dma_transmission() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_tx(TxScript::Never);
    fake::poll_once_and_drop(phy.try_transmit_acknowledged(&acked_frame(9)));
    // Aborted by `esp_ieee802154_receive` before the static buffer can be
    // reused (the fake asserts no transmission starts while one is in
    // flight).
    assert_eq!(fake::calls().last(), Some(&Call::Receive));
    assert_eq!(block_on(phy.try_transmit(&data_frame(10))), Ok(()));
}

#[test]
fn a_tx_done_for_another_frame_is_ignored_but_its_ack_buffer_returned() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::foreign_tx_done(Some(ack(1, true)));
    fake::deliver_events();
    assert_eq!(fake::buffers_in_use(), 0);
    assert_eq!(radio_stats().tx_done, 0);
    fake::script_tx(TxScript::Fail(sys::TX_ERR_NO_ACK));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(1))),
        Ok(None)
    );
}

#[test]
fn idle_reception_is_discarded_before_a_poll_unless_rx_on_when_idle() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::receive_frame(&data_frame(1), -50, false);
    fake::deliver_events();
    block_on(phy.try_transmit_acknowledged(&acked_frame(2))).unwrap();
    assert!(receive(&mut phy, 0).is_none());

    phy.set_rx_on_when_idle(true);
    fake::receive_frame(&data_frame(3), -50, false);
    fake::deliver_events();
    block_on(phy.try_transmit_acknowledged(&acked_frame(4))).unwrap();
    assert_eq!(receive(&mut phy, 0).unwrap().as_slice(), data_frame(3));
}

// ── configuration ──────────────────────────────────────────────────────

#[test]
fn the_address_filter_keeps_over_the_air_byte_order() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let extended: IeeeAddress = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    phy.set_address_filter(Some(PhyAddressFilter {
        pan_id: PanId(0x1A62),
        short_address: ShortAddress(0x3C5B),
        extended_address: extended,
    }))
    .unwrap();
    assert_eq!(
        fake::calls(),
        [
            Call::SetPanId(0x1A62),
            Call::SetShort(0x3C5B),
            // `IeeeAddress` is on-air (least significant first) order, as
            // the driver's `ieee802154_ll_set_multipan_ext_addr` expects.
            Call::SetExtended(extended),
            Call::SetPromiscuous(false),
            Call::Receive,
        ]
    );
    fake::clear_calls();
    phy.set_address_filter(None).unwrap();
    assert_eq!(fake::calls(), [Call::SetPromiscuous(true), Call::Receive]);
}

#[test]
fn channel_and_power_are_validated_before_the_driver_sees_them() {
    let _env = fake::Env::new();
    let mut phy = phy();
    assert_eq!(phy.set_channel(10), Err(PhyError::InvalidChannel));
    assert_eq!(phy.set_channel(27), Err(PhyError::InvalidChannel));
    assert!(fake::calls().is_empty());
    phy.set_channel(15).unwrap();
    assert_eq!(fake::calls(), [Call::SetChannel(15), Call::Receive]);
    fake::clear_calls();
    assert_eq!(phy.set_tx_power(21), Err(PhyError::Unsupported));
    assert_eq!(phy.set_tx_power(-25), Err(PhyError::Unsupported));
    phy.set_tx_power(-24).unwrap();
    assert_eq!(fake::calls(), [Call::SetTxPower(-24)]);
}

#[test]
fn without_a_power_table_no_power_is_supported() {
    let _env = fake::Env::new();
    fake::set_power_table(false);
    let mut phy = phy();
    assert_eq!(phy.set_tx_power(0), Err(PhyError::Unsupported));
    assert_eq!(phy.default_tx_power_dbm(), crate::DEFAULT_TX_POWER_DBM);
}

#[test]
fn sleep_is_vetoed_while_the_receiver_is_needed() {
    let _env = fake::Env::new();
    let mut phy = phy();
    phy.set_rx_on_when_idle(true);
    assert_eq!(phy.sleep(), Err(PhyError::ChannelBusy));
    phy.set_rx_on_when_idle(false);
    phy.set_address_filter(None).unwrap();
    assert_eq!(phy.sleep(), Err(PhyError::ChannelBusy));
    phy.set_address_filter(Some(PhyAddressFilter {
        pan_id: PanId(1),
        short_address: ShortAddress(2),
        extended_address: [3; 8],
    }))
    .unwrap();
    fake::receive_frame(&data_frame(1), -50, false);
    fake::deliver_events();
    fake::clear_calls();
    phy.sleep().unwrap();
    assert_eq!(fake::calls(), [Call::Sleep]);
    // A channel change waits for the wake-up; idle frames were discarded.
    phy.set_channel(20).unwrap();
    assert_eq!(fake::calls(), [Call::Sleep, Call::SetChannel(20)]);
    assert!(receive(&mut phy, 0).is_none());
    assert_eq!(fake::calls().last(), Some(&Call::Receive));
    phy.sleep().unwrap();
    phy.wake().unwrap();
    assert_eq!(fake::calls().last(), Some(&Call::Receive));
}

// ── energy detect ──────────────────────────────────────────────────────

#[test]
fn energy_detect_maps_dbm_and_splits_long_windows() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_ed(Some(-75));
    assert_eq!(block_on(phy.energy_detect(1_000)), Ok(60));
    assert_eq!(fake::calls(), [Call::EnergyDetect(62)]);
    fake::clear_calls();
    // Below the IEEE minimum: 8 symbols.
    fake::script_ed(Some(-100));
    assert_eq!(block_on(phy.energy_detect(0)), Ok(0));
    assert_eq!(fake::calls(), [Call::EnergyDetect(8)]);
    fake::clear_calls();
    // 125 000 symbols: two windows (the register field is 16 bits); the
    // higher level wins.
    fake::script_ed(Some(-90));
    fake::script_ed(Some(-40));
    assert_eq!(
        block_on(phy.energy_detect(2_000_000)),
        Ok(zigbee_mac::lqi::ed_from_dbm(-40))
    );
    assert_eq!(
        fake::calls(),
        [Call::EnergyDetect(65_535), Call::EnergyDetect(59_465)]
    );
}

#[test]
fn an_energy_detect_without_result_fails_and_resumes_reception() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::script_ed(None);
    assert_eq!(block_on(phy.energy_detect(1_600)), Err(PhyError::Hardware));
    assert_eq!(fake::calls().last(), Some(&Call::Receive));
    assert_eq!(radio_stats().ed_timeouts, 1);
    assert_eq!(
        block_on(phy.energy_detect(1_600)),
        Ok(zigbee_mac::lqi::ed_from_dbm(-90))
    );
}

// ── Frame Pending source table ─────────────────────────────────────────

#[test]
fn frame_pending_sources_mirror_into_the_driver_table_in_air_order() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let short = MacAddress::Short(PanId(0x1A62), ShortAddress(0x3C5B));
    let extended = MacAddress::Extended(PanId(0x1A62), [1, 2, 3, 4, 5, 6, 7, 8]);
    phy.set_ack_frame_pending(&short, true).unwrap();
    phy.set_ack_frame_pending(&extended, true).unwrap();
    // Arming again is idempotent: no second driver call.
    phy.set_ack_frame_pending(&short, true).unwrap();
    assert_eq!(
        fake::calls(),
        [
            Call::AddPending(vec![0x5B, 0x3C], true),
            Call::AddPending(vec![1, 2, 3, 4, 5, 6, 7, 8], false),
        ]
    );
    phy.set_ack_frame_pending(&short, false).unwrap();
    assert_eq!(
        fake::pending_table(),
        [(vec![1, 2, 3, 4, 5, 6, 7, 8], false)]
    );
    // Disarming an unknown source succeeds and touches nothing.
    fake::clear_calls();
    phy.set_ack_frame_pending(&short, false).unwrap();
    assert!(fake::calls().is_empty());

    phy.clear_ack_frame_pending();
    assert!(fake::pending_table().is_empty());
    assert_eq!(
        fake::calls(),
        [Call::ResetPending(true), Call::ResetPending(false)]
    );
}

#[test]
fn the_same_address_on_two_pans_keeps_its_driver_entry_until_both_disarm() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let a = MacAddress::Short(PanId(0x1111), ShortAddress(0x0042));
    let b = MacAddress::Short(PanId(0x2222), ShortAddress(0x0042));
    phy.set_ack_frame_pending(&a, true).unwrap();
    phy.set_ack_frame_pending(&b, true).unwrap();
    phy.set_ack_frame_pending(&a, false).unwrap();
    assert_eq!(fake::pending_table(), [(vec![0x42, 0x00], true)]);
    phy.set_ack_frame_pending(&b, false).unwrap();
    assert!(fake::pending_table().is_empty());
}

#[test]
fn a_full_driver_table_fails_arming_explicitly_and_consistently() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::set_pending_capacity(1);
    let first = MacAddress::Short(PanId(1), ShortAddress(1));
    let second = MacAddress::Short(PanId(1), ShortAddress(2));
    phy.set_ack_frame_pending(&first, true).unwrap();
    // Reported as a transaction overflow by the parent core.
    assert_eq!(
        phy.set_ack_frame_pending(&second, true),
        Err(PhyError::Hardware)
    );
    // Not armed in the PHY's table either: disarming clears nothing.
    fake::clear_calls();
    phy.set_ack_frame_pending(&second, false).unwrap();
    assert!(fake::calls().is_empty());
    phy.set_ack_frame_pending(&first, false).unwrap();
    phy.set_ack_frame_pending(&second, true).unwrap();
    assert_eq!(fake::pending_table(), [(vec![2, 0], true)]);
    // Invalid addresses never reach the driver.
    assert_eq!(
        phy.set_ack_frame_pending(&MacAddress::Short(PanId(1), ShortAddress(0xFFFF)), true),
        Err(PhyError::InvalidChannel)
    );
}

#[test]
fn the_phy_capacity_is_the_parent_cores() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::set_pending_capacity(crate::ACK_PENDING_SOURCES);
    for short in 0..crate::ACK_PENDING_SOURCES as u16 {
        phy.set_ack_frame_pending(&MacAddress::Short(PanId(1), ShortAddress(short)), true)
            .unwrap();
    }
    assert_eq!(
        phy.set_ack_frame_pending(&MacAddress::Short(PanId(1), ShortAddress(0x4000)), true),
        Err(PhyError::Hardware)
    );
}

// ── AES, entropy, identity, MAC construction ───────────────────────────

#[test]
fn ccm_star_uses_the_idf_aes_engine() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let key = [0x5A; 16];
    let mut block = [0xA5; 16];
    assert!(phy.forward_cipher(&key).encrypt_block(&mut block).is_ok());
    assert_eq!(block, fake::software_aes(&key, &[0xA5; 16]));
    // Start-up KATs (2 blocks) + this block.
    assert_eq!(fake::aes_calls(), (1, 3, 3));
}

#[test]
fn a_stuck_rng_refuses_random_bytes() {
    let _env = fake::Env::new();
    fake::set_rng_stuck(Some(0x8000_0000));
    let mut phy = phy();
    assert!(phy.entropy_failure().is_some());
    let mut key = [0xAA; 16];
    assert_eq!(phy.fill_random(&mut key), Err(MacError::SecurityError));
    assert_eq!(key, [0; 16]);
}

#[test]
fn healthy_random_bytes_pass_the_health_test() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let mut key = [0u8; 16];
    phy.fill_random(&mut key).unwrap();
    assert_ne!(key, [0; 16]);
    // The stream sticks later: refused from then on.
    fake::set_rng_stuck(Some(7));
    let mut more = [0u8; 8];
    assert_eq!(phy.fill_random(&mut more), Err(MacError::SecurityError));
}

#[test]
fn the_factory_eui64_is_reversed_into_air_order() {
    let _env = fake::Env::new();
    let mut expected = fake::FAKE_EUI64_DISPLAY;
    expected.reverse();
    assert_eq!(crate::factory_eui64(), Ok(expected));
}

#[test]
fn the_soft_macs_build_on_the_phy() {
    let _env = fake::Env::new();
    let mut expected = fake::FAKE_EUI64_DISPLAY;
    expected.reverse();
    let mac = phy().into_soft_mac().unwrap();
    assert_eq!(mac.pib().extended_address(), expected);
    assert_eq!(mac.pib().transmit_power(), crate::DEFAULT_TX_POWER_DBM);
    drop(mac);
    let mac = phy().into_parent_mac().unwrap();
    assert_eq!(mac.pib().extended_address(), expected);
    assert!(fake::calls().contains(&Call::ResetPending(true)));
}

#[test]
fn monotonic_time_is_esp_timer() {
    let _env = fake::Env::new();
    let mut phy = phy();
    fake::set_time(123_456);
    assert_eq!(phy.monotonic_micros(), 123_456);
    block_on(phy.delay_micros(1_000));
    assert!(fake::now() >= 124_456);
}

// ── event-driven waiting ───────────────────────────────────────────────
//
// `fake::block_on` polls a future again only after it was woken, so a
// missing wake-up fails these tests (at the deadline, or as a panic).

#[test]
fn an_idle_receive_parks_until_its_deadline_without_polling() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let started = fake::now();
    assert!(receive(&mut phy, 10_000).is_none());
    assert_eq!(fake::now() - started, 10_000);
    // The first poll and the one its deadline woke: no 200 µs polling.
    assert_eq!(fake::last_polls(), 2);
    assert_eq!(fake::wake_timer_starts(), 0);
}

#[test]
fn a_frame_wakes_a_parked_receive_at_once_through_the_wake_timer() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let started = fake::now();
    // Delivered by the fake "interrupt" once the receive has parked.
    fake::receive_frame(&data_frame(3), -45, false);
    let frame = receive(&mut phy, 100_000).unwrap();
    assert_eq!(frame.as_slice(), data_frame(3));
    assert_eq!(fake::now(), started, "woken by the callback, not a timer");
    assert_eq!(fake::last_polls(), 2);
    assert_eq!(fake::wake_timer_starts(), 1);
    assert_eq!(radio_stats().wakes, 1);
    assert_eq!(radio_stats().wake_errors, 0);
}

#[test]
fn frames_received_while_nobody_waits_start_no_wake_up() {
    let _env = fake::Env::new();
    let mut phy = phy();
    for sequence in 0..4 {
        fake::receive_frame(&data_frame(sequence), -45, false);
    }
    fake::deliver_events();
    assert_eq!(fake::wake_timer_starts(), 0);
    for sequence in 0..4 {
        assert_eq!(
            receive(&mut phy, 0).unwrap().as_slice(),
            data_frame(sequence)
        );
    }
    assert_eq!(fake::wake_timer_starts(), 0);
}

#[test]
fn a_burst_while_parked_starts_one_wake_up_and_keeps_its_order() {
    let _env = fake::Env::new();
    let mut phy = phy();
    for sequence in 0..5 {
        fake::receive_frame(&data_frame(sequence), -45, false);
    }
    assert_eq!(receive(&mut phy, 50_000).unwrap().as_slice(), data_frame(0));
    // The first frame cleared the waiter's bit: the others started nothing.
    assert_eq!(fake::wake_timer_starts(), 1);
    for sequence in 1..5 {
        assert_eq!(
            receive(&mut phy, 50_000).unwrap().as_slice(),
            data_frame(sequence)
        );
    }
    assert_eq!(fake::wake_timer_starts(), 1);
    let stats = radio_stats();
    assert_eq!((stats.rx_frames, stats.rx_ring_full), (5, 0));
}

#[test]
fn an_event_between_the_check_and_the_arming_is_not_lost() {
    use crate::radio::EventWait;
    use crate::shared::{EVENT_RX, SHARED};

    let _env = fake::Env::new();
    let _phy = phy();
    let started = fake::now();
    let deadline = embassy_time::Instant::from_micros(started + 100_000);
    let mut first = true;
    let wait = EventWait::new(EVENT_RX, deadline, || {
        if first {
            // The "interrupt" runs right after the PHY found the ring
            // empty and before it set its bit: no wake-up is started.
            first = false;
            fake::receive_frame(&data_frame(1), -45, false);
            fake::deliver_events();
            return false;
        }
        SHARED.rx_pending()
    });
    assert!(block_on(wait));
    assert_eq!(fake::now(), started, "the re-check found it, no timer");
    assert_eq!(fake::wake_timer_starts(), 0);
}

#[test]
fn a_dropped_receive_leaves_no_waiter_behind() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let mut frame = PhyRxFrame::EMPTY;
    fake::poll_once_and_drop(phy.receive(100_000, &mut frame));
    fake::receive_frame(&data_frame(2), -45, false);
    fake::deliver_events();
    assert_eq!(fake::wake_timer_starts(), 0);
    assert_eq!(receive(&mut phy, 0).unwrap().as_slice(), data_frame(2));
}

#[test]
fn a_tx_result_wakes_the_parked_transmission_at_once() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let started = fake::now();
    fake::script_tx(TxScript::Done(Some(ack(4, true))));
    assert_eq!(
        block_on(phy.try_transmit_acknowledged(&acked_frame(4))),
        Ok(Some(AckResult {
            frame_pending: true
        }))
    );
    assert_eq!(fake::now(), started);
    assert_eq!(fake::last_polls(), 2);
    assert_eq!(fake::wake_timer_starts(), 1);
    // A failure from the interrupt wakes it the same way.
    fake::script_tx(TxScript::Fail(sys::TX_ERR_CCA_BUSY));
    assert_eq!(
        block_on(phy.try_transmit(&data_frame(5))),
        Err(PhyError::ChannelBusy)
    );
    assert_eq!(fake::now(), started);
    assert_eq!(fake::wake_timer_starts(), 2);
}

#[test]
fn an_ed_result_wakes_the_parked_measurement_before_its_margin() {
    let _env = fake::Env::new();
    let mut phy = phy();
    let started = fake::now();
    fake::script_ed(Some(-70));
    assert_eq!(
        block_on(phy.energy_detect(1_600)),
        Ok(zigbee_mac::lqi::ed_from_dbm(-70))
    );
    assert_eq!(fake::now(), started);
    assert_eq!(fake::wake_timer_starts(), 1);
}

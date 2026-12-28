//! OTA Upgrade tests — image header parsing, state machine, and mock download.

use zigbee_zcl::clusters::ota::*;
use zigbee_zcl::clusters::ota_image::*;

// ── Image header parsing tests ──────────────────────────────────

#[test]
fn parse_ota_header_minimal() {
    // Build a minimal valid OTA header (56 bytes)
    let mut data = [0u8; 64];
    // Magic
    data[0..4].copy_from_slice(&OTA_MAGIC.to_le_bytes());
    // Header version
    data[4..6].copy_from_slice(&0x0100u16.to_le_bytes());
    // Header length
    data[6..8].copy_from_slice(&56u16.to_le_bytes());
    // Field control (no optional fields)
    data[8..10].copy_from_slice(&0u16.to_le_bytes());
    // Manufacturer code
    data[10..12].copy_from_slice(&0x1234u16.to_le_bytes());
    // Image type
    data[12..14].copy_from_slice(&0x0001u16.to_le_bytes());
    // File version
    data[14..18].copy_from_slice(&0x00000002u32.to_le_bytes());
    // Stack version
    data[18..20].copy_from_slice(&0x0002u16.to_le_bytes());
    // Header string (32 bytes)
    let header_str = b"Test OTA Image\0";
    data[20..20 + header_str.len()].copy_from_slice(header_str);
    // Total image size
    data[52..56].copy_from_slice(&1024u32.to_le_bytes());

    let (header, consumed) = OtaImageHeader::parse(&data).unwrap();
    assert_eq!(header.magic, OTA_MAGIC);
    assert_eq!(header.header_version, 0x0100);
    assert_eq!(header.header_length, 56);
    assert_eq!(header.manufacturer_code, 0x1234);
    assert_eq!(header.image_type, 0x0001);
    assert_eq!(header.file_version, 0x00000002);
    assert_eq!(header.stack_version, 0x0002);
    assert_eq!(header.total_image_size, 1024);
    assert_eq!(header.payload_size(), 1024 - 56);
    assert_eq!(consumed, 56);
    assert!(header.header_string_str().starts_with("Test OTA Image"));
    assert!(header.security_credential_version.is_none());
    assert!(header.min_hardware_version.is_none());
    assert!(header.max_hardware_version.is_none());
}

#[test]
fn parse_ota_header_bad_magic() {
    let data = [0u8; 64];
    assert_eq!(OtaImageHeader::parse(&data), Err(OtaImageError::BadMagic));
}

#[test]
fn parse_ota_header_too_short() {
    let data = [0u8; 10];
    assert_eq!(OtaImageHeader::parse(&data), Err(OtaImageError::TooShort));
}

#[test]
fn parse_sub_element() {
    let mut data = [0u8; 8];
    // Tag: UpgradeImage (0x0000)
    data[0..2].copy_from_slice(&0x0000u16.to_le_bytes());
    // Length: 512
    data[2..6].copy_from_slice(&512u32.to_le_bytes());

    let (elem, consumed) = OtaSubElement::parse(&data).unwrap();
    assert_eq!(elem.tag, OtaTagId::UpgradeImage);
    assert_eq!(elem.length, 512);
    assert_eq!(consumed, 6);
}

// ── Command serialization/parsing tests ─────────────────────────

#[test]
fn query_request_serialize() {
    let req = QueryNextImageRequest {
        field_control: 0x00,
        manufacturer_code: 0x1234,
        image_type: 0x0001,
        current_file_version: 0x00000001,
        hardware_version: None,
    };
    let mut buf = [0u8; 16];
    let len = req.serialize(&mut buf);
    assert_eq!(len, 9);
    assert_eq!(buf[0], 0x00); // field_control
    assert_eq!(u16::from_le_bytes([buf[1], buf[2]]), 0x1234);
    assert_eq!(u16::from_le_bytes([buf[3], buf[4]]), 0x0001);
    assert_eq!(
        u32::from_le_bytes([buf[5], buf[6], buf[7], buf[8]]),
        0x00000001
    );
}

#[test]
fn query_response_parse_success() {
    let mut data = [0u8; 13];
    data[0] = 0x00; // Success
    data[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    data[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    data[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    data[9..13].copy_from_slice(&4096u32.to_le_bytes());

    let resp = QueryNextImageResponse::parse(&data).unwrap();
    assert_eq!(resp.status, 0x00);
    assert_eq!(resp.manufacturer_code, Some(0x1234));
    assert_eq!(resp.image_type, Some(0x0001));
    assert_eq!(resp.file_version, Some(0x00000002));
    assert_eq!(resp.image_size, Some(4096));
}

#[test]
fn query_response_parse_no_image() {
    let data = [0x98u8]; // NO_IMAGE_AVAILABLE
    let resp = QueryNextImageResponse::parse(&data).unwrap();
    assert_eq!(resp.status, 0x98);
    assert!(resp.file_version.is_none());
}

#[test]
fn block_request_serialize() {
    let req = ImageBlockRequest {
        field_control: 0x00,
        manufacturer_code: 0x1234,
        image_type: 0x0001,
        file_version: 0x00000002,
        file_offset: 256,
        max_data_size: 48,
        minimum_block_period: 0,
    };
    let mut buf = [0u8; 16];
    let len = req.serialize(&mut buf);
    assert_eq!(len, 14);
    assert_eq!(u32::from_le_bytes([buf[9], buf[10], buf[11], buf[12]]), 256);
    assert_eq!(buf[13], 48);

    let paced = ImageBlockRequest {
        field_control: BLOCK_REQUEST_HAS_PERIOD,
        minimum_block_period: 0x03E8,
        ..req
    };
    assert_eq!(paced.serialize(&mut buf), 16);
    assert_eq!(buf[0], 0x02);
    assert_eq!(buf[13..], [48, 0xE8, 0x03]);
}

#[test]
fn block_response_parse_success() {
    let mut data = [0u8; 20];
    data[0] = 0x00; // Success
    data[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    data[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    data[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    data[9..13].copy_from_slice(&0u32.to_le_bytes()); // offset
    data[13] = 4; // data_size
    data[14..18].copy_from_slice(&[0xAA, 0xBB, 0xCC, 0xDD]);

    let parsed = ParsedBlockResponse::parse(&data).unwrap();
    match parsed {
        ParsedBlockResponse::Success(block) => {
            assert_eq!(block.file_offset, 0);
            assert_eq!(block.data_size, 4);
            assert_eq!(block.data.len(), 4);
            assert_eq!(block.data[0], 0xAA);
        }
        _ => panic!("Expected Success"),
    }
}

#[test]
fn block_response_parse_wait() {
    let mut data = [0u8; 11];
    data[0] = 0x97; // WAIT_FOR_DATA
    data[1..5].copy_from_slice(&1000u32.to_le_bytes()); // current_time
    data[5..9].copy_from_slice(&1010u32.to_le_bytes()); // request_time
    data[9..11].copy_from_slice(&5u16.to_le_bytes()); // min_block_period

    let parsed = ParsedBlockResponse::parse(&data).unwrap();
    match parsed {
        ParsedBlockResponse::WaitForData(wait) => {
            assert_eq!(wait.current_time, 1000);
            assert_eq!(wait.request_time, 1010);
            assert_eq!(wait.minimum_block_period, 5);
        }
        _ => panic!("Expected WaitForData"),
    }
}

#[test]
fn upgrade_end_request_serialize() {
    let req = UpgradeEndRequest {
        status: 0x00,
        manufacturer_code: 0x1234,
        image_type: 0x0001,
        file_version: 0x00000002,
    };
    let mut buf = [0u8; 12];
    let len = req.serialize(&mut buf);
    assert_eq!(len, 9);
    assert_eq!(buf[0], 0x00);
}

#[test]
fn upgrade_end_response_parse() {
    let mut data = [0u8; 16];
    data[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    data[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    data[4..8].copy_from_slice(&0x00000002u32.to_le_bytes());
    data[8..12].copy_from_slice(&1000u32.to_le_bytes()); // current_time
    data[12..16].copy_from_slice(&0u32.to_le_bytes()); // upgrade_time = NOW

    let resp = UpgradeEndResponse::parse(&data).unwrap();
    assert_eq!(resp.manufacturer_code, 0x1234);
    assert_eq!(resp.upgrade_time, 0); // Immediate upgrade
}

#[test]
fn ota_delayed_upgrade_activates_after_countdown() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    cluster.start_query();
    let mut query_response = [0u8; 13];
    query_response[0] = 0x00;
    query_response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    query_response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    query_response[5..9].copy_from_slice(&2u32.to_le_bytes());
    query_response[9..13].copy_from_slice(&128u32.to_le_bytes());
    let _ = cluster.process_server_command(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &query_response);
    let _ = cluster.mark_verified();

    let mut response = [0u8; 16];
    response[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    response[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    response[4..8].copy_from_slice(&2u32.to_le_bytes());
    response[8..12].copy_from_slice(&100u32.to_le_bytes());
    response[12..16].copy_from_slice(&105u32.to_le_bytes());

    assert!(matches!(
        cluster.process_server_command(CMD_UPGRADE_END_RESPONSE.0, &response),
        OtaAction::Wait(5)
    ));
    assert_eq!(
        cluster.state(),
        OtaState::WaitingUpgrade {
            delay_secs: 5,
            elapsed: 0
        }
    );
    assert!(matches!(cluster.tick(4), OtaAction::None));
    assert!(matches!(cluster.tick(1), OtaAction::ActivateImage));
    assert_eq!(cluster.state(), OtaState::Done);
}

#[test]
fn ota_upgrade_end_wait_sentinel_is_not_treated_as_a_delay() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    cluster.start_query();
    let mut query_response = [0u8; 13];
    query_response[0] = 0x00;
    query_response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    query_response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    query_response[5..9].copy_from_slice(&2u32.to_le_bytes());
    query_response[9..13].copy_from_slice(&128u32.to_le_bytes());
    let _ = cluster.process_server_command(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &query_response);
    let _ = cluster.mark_verified();

    let mut response = [0u8; 16];
    response[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    response[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    response[4..8].copy_from_slice(&2u32.to_le_bytes());
    response[8..12].copy_from_slice(&100u32.to_le_bytes());
    response[12..16].copy_from_slice(&u32::MAX.to_le_bytes());

    assert!(matches!(
        cluster.process_server_command(CMD_UPGRADE_END_RESPONSE.0, &response),
        OtaAction::None
    ));
    assert_eq!(cluster.state(), OtaState::WaitingUpgradeCommand);
}

#[test]
fn ota_upgrade_end_rejects_wrong_state_and_image() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    let mut response = [0u8; 16];
    response[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    response[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    response[4..8].copy_from_slice(&2u32.to_le_bytes());

    assert!(matches!(
        cluster.process_server_command(CMD_UPGRADE_END_RESPONSE.0, &response),
        OtaAction::None
    ));
    assert_eq!(cluster.state(), OtaState::Idle);

    cluster.start_query();
    let mut query_response = [0u8; 13];
    query_response[0] = 0x00;
    query_response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    query_response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    query_response[5..9].copy_from_slice(&2u32.to_le_bytes());
    query_response[9..13].copy_from_slice(&128u32.to_le_bytes());
    let _ = cluster.process_server_command(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &query_response);
    let _ = cluster.mark_verified();
    response[4..8].copy_from_slice(&3u32.to_le_bytes());

    assert!(matches!(
        cluster.process_server_command(CMD_UPGRADE_END_RESPONSE.0, &response),
        OtaAction::None
    ));
    assert_eq!(cluster.state(), OtaState::WaitingActivate);
}

// ── OTA State Machine tests ─────────────────────────────────────

#[test]
fn ota_cluster_initial_state() {
    let cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    assert_eq!(cluster.state(), OtaState::Idle);
    assert_eq!(cluster.progress_percent(), 0);
}

#[test]
fn ota_cluster_start_query() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    let action = cluster.start_query();
    assert_eq!(cluster.state(), OtaState::QuerySent);
    match action {
        OtaAction::SendQuery(req) => {
            assert_eq!(req.manufacturer_code, 0x1234);
            assert_eq!(req.image_type, 0x0001);
            assert_eq!(req.current_file_version, 0x00000001);
        }
        _ => panic!("Expected SendQuery"),
    }
}

#[test]
fn ota_cluster_no_image_available() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    cluster.start_query();

    // Server responds with no image
    let action = cluster.process_server_command(0x02, &[0x98]);
    assert_eq!(cluster.state(), OtaState::Idle);
    matches!(action, OtaAction::None);
}

#[test]
fn ota_cluster_image_available_starts_download() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    cluster.start_query();

    // Server responds with image available
    let mut resp = [0u8; 13];
    resp[0] = 0x00; // Success
    resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    resp[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    resp[9..13].copy_from_slice(&256u32.to_le_bytes()); // 256 bytes

    let action = cluster.process_server_command(0x02, &resp);
    match cluster.state() {
        OtaState::Downloading { offset, total_size } => {
            assert_eq!(offset, 0);
            assert_eq!(total_size, 256);
        }
        s => panic!("Expected Downloading, got {:?}", s),
    }
    match action {
        OtaAction::SendBlockRequest(req) => {
            assert_eq!(req.file_offset, 0);
            assert_eq!(req.max_data_size, DEFAULT_BLOCK_SIZE);
        }
        a => panic!("Expected SendBlockRequest, got {:?}", a),
    }
}

#[test]
fn ota_cluster_block_write_action() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    cluster.start_query();

    // Query response with 100 byte image
    let mut resp = [0u8; 13];
    resp[0] = 0x00;
    resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    resp[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    resp[9..13].copy_from_slice(&100u32.to_le_bytes());
    cluster.process_server_command(0x02, &resp);

    // Server sends a block
    let mut block = [0u8; 20];
    block[0] = 0x00; // Success
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    block[9..13].copy_from_slice(&0u32.to_le_bytes()); // offset=0
    block[13] = 4; // data_size=4
    block[14..18].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);

    let action = cluster.process_server_command(0x05, &block);
    match action {
        OtaAction::WriteBlock { offset, data } => {
            assert_eq!(offset, 0);
            assert_eq!(data.len(), 4);
            assert_eq!(data[0], 0x11);
        }
        a => panic!("Expected WriteBlock, got {:?}", a),
    }
    // State should advance to offset=4
    match cluster.state() {
        OtaState::Downloading { offset, .. } => assert_eq!(offset, 4),
        s => panic!("Expected Downloading, got {:?}", s),
    }
}

#[test]
fn ota_cluster_ignores_stale_and_future_blocks() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    cluster.start_query();

    let mut query_response = [0u8; 13];
    query_response[0] = 0x00;
    query_response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    query_response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    query_response[5..9].copy_from_slice(&2u32.to_le_bytes());
    query_response[9..13].copy_from_slice(&128u32.to_le_bytes());
    cluster.process_server_command(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &query_response);

    let mut block = [0u8; 18];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&2u32.to_le_bytes());
    block[13] = 4;
    block[14..18].copy_from_slice(&[1, 2, 3, 4]);

    assert!(matches!(
        cluster.process_server_command(CMD_IMAGE_BLOCK_RESPONSE.0, &block),
        OtaAction::WriteBlock { offset: 0, .. }
    ));
    assert!(matches!(
        cluster.state(),
        OtaState::Downloading { offset: 4, .. }
    ));

    let stale = cluster.process_server_command_with_outcome(CMD_IMAGE_BLOCK_RESPONSE.0, &block);
    assert!(!stale.accepted);
    assert!(matches!(stale.action, OtaAction::None));

    block[9..13].copy_from_slice(&8u32.to_le_bytes());
    let future = cluster.process_server_command_with_outcome(CMD_IMAGE_BLOCK_RESPONSE.0, &block);
    assert!(!future.accepted);
    assert!(matches!(future.action, OtaAction::None));
    assert!(matches!(
        cluster.state(),
        OtaState::Downloading { offset: 4, .. }
    ));
}

#[test]
fn ota_cluster_ignores_image_notify_while_active() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    cluster.start_query();

    let outcome = cluster.process_server_command_with_outcome(CMD_IMAGE_NOTIFY.0, &[0x00, 100]);
    assert!(!outcome.accepted);
    assert!(matches!(outcome.action, OtaAction::None));
    assert_eq!(cluster.state(), OtaState::QuerySent);
}

#[test]
fn ota_cluster_abort() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    cluster.start_query();
    assert_eq!(cluster.state(), OtaState::QuerySent);
    cluster.abort();
    assert_eq!(cluster.state(), OtaState::Idle);
}

// ── Mock Firmware Writer tests ──────────────────────────────────

#[test]
fn mock_firmware_writer_basic() {
    use zigbee_runtime::firmware_writer::{FirmwareWriter, MockFirmwareWriter};

    let mut writer = MockFirmwareWriter::new(4096);
    assert_eq!(writer.slot_size(), 4096);
    assert!(!writer.is_activated());

    writer.erase_slot().unwrap();
    writer.write_block(0, &[1, 2, 3, 4]).unwrap();
    writer.write_block(4, &[5, 6, 7, 8]).unwrap();
    assert_eq!(writer.bytes_written(), 8);
    assert_eq!(writer.data(), &[1, 2, 3, 4, 5, 6, 7, 8]);

    writer.verify(8, None).unwrap();
    writer.activate().unwrap();
    assert!(writer.is_activated());
}

#[test]
fn mock_firmware_writer_verify_size_mismatch() {
    use zigbee_runtime::firmware_writer::{FirmwareError, FirmwareWriter, MockFirmwareWriter};

    let mut writer = MockFirmwareWriter::new(4096);
    writer.erase_slot().unwrap();
    writer.write_block(0, &[1, 2, 3, 4]).unwrap();
    assert_eq!(writer.verify(100, None), Err(FirmwareError::VerifyFailed));
}

#[test]
fn mock_firmware_writer_abort() {
    use zigbee_runtime::firmware_writer::{FirmwareWriter, MockFirmwareWriter};

    let mut writer = MockFirmwareWriter::new(4096);
    writer.erase_slot().unwrap();
    writer.write_block(0, &[1, 2]).unwrap();
    writer.abort().unwrap();
    assert_eq!(writer.bytes_written(), 0);
    assert!(!writer.is_activated());
}

// ── OTA Manager tests ───────────────────────────────────────────

/// Build a valid OTA file: [header(56B)] [sub-element(6B)] [firmware payload]
fn build_ota_file(
    mfg: u16,
    img_type: u16,
    version: u32,
    firmware: &[u8],
) -> heapless::Vec<u8, 512> {
    let total_size = 56 + 6 + firmware.len() as u32; // header + sub-element header + payload
    let mut file = heapless::Vec::<u8, 512>::new();

    // OTA header (56 bytes)
    for &b in &0x0BEEF11Eu32.to_le_bytes() {
        let _ = file.push(b);
    } // magic
    for &b in &0x0100u16.to_le_bytes() {
        let _ = file.push(b);
    } // header version
    for &b in &56u16.to_le_bytes() {
        let _ = file.push(b);
    } // header length
    for &b in &0u16.to_le_bytes() {
        let _ = file.push(b);
    } // field control
    for &b in &mfg.to_le_bytes() {
        let _ = file.push(b);
    } // manufacturer
    for &b in &img_type.to_le_bytes() {
        let _ = file.push(b);
    } // image type
    for &b in &version.to_le_bytes() {
        let _ = file.push(b);
    } // file version
    for &b in &0x0002u16.to_le_bytes() {
        let _ = file.push(b);
    } // stack version
    for _ in 0..32 {
        let _ = file.push(0);
    } // header string
    for &b in &total_size.to_le_bytes() {
        let _ = file.push(b);
    } // total image size

    // Sub-element header (6 bytes): tag=0x0000 (UpgradeImage) + length
    for &b in &0x0000u16.to_le_bytes() {
        let _ = file.push(b);
    }
    for &b in &(firmware.len() as u32).to_le_bytes() {
        let _ = file.push(b);
    }

    // Firmware payload
    for &b in firmware {
        let _ = file.push(b);
    }

    file
}

#[test]
fn ota_manager_full_download_flow() {
    use zigbee_runtime::event_loop::StackEvent;
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    let writer = MockFirmwareWriter::new(4096);
    let config = OtaConfig {
        manufacturer_code: 0x1234,
        image_type: 0x0001,
        current_version: 0x00000001,
        endpoint: 1,
        block_size: 48,
        auto_accept: true,
        hardware_version: None,
    };
    let mut mgr = OtaManager::new(writer, config);

    // Build a real OTA file: 56B header + 6B sub-element + 64B firmware = 126B total
    let firmware_payload: [u8; 64] = core::array::from_fn(|i| (i + 0x10) as u8);
    let ota_file = build_ota_file(0x1234, 0x0001, 0x00000002, &firmware_payload);
    let ota_total = ota_file.len() as u32; // 126

    // 1. Start query
    mgr.start_query();
    assert!(mgr.take_pending_frame().is_some()); // Query request queued

    // 2. Receive query response: image available
    let mut resp = [0u8; 13];
    resp[0] = 0x00;
    resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    resp[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    resp[9..13].copy_from_slice(&ota_total.to_le_bytes());
    let event = mgr.handle_incoming(0x02, &resp, None);
    // First block request should emit OtaImageAvailable
    assert!(event.is_some());
    assert!(mgr.take_pending_frame().is_some()); // Block request queued

    // 3. Send OTA file data in 48-byte blocks
    let mut offset = 0u32;
    let mut final_block = [0u8; 64];
    let mut final_block_len = 0usize;
    while offset < ota_total {
        let end = ((offset + 48) as usize).min(ota_file.len());
        let chunk = &ota_file[offset as usize..end];
        let chunk_len = chunk.len();

        let mut block = [0u8; 64];
        block[0] = 0x00; // success
        block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
        block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
        block[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
        block[9..13].copy_from_slice(&offset.to_le_bytes());
        block[13] = chunk_len as u8;
        block[14..14 + chunk_len].copy_from_slice(chunk);
        if end == ota_file.len() {
            final_block_len = 14 + chunk_len;
            final_block[..final_block_len].copy_from_slice(&block[..final_block_len]);
        }

        let event = mgr.handle_incoming(0x05, &block[..14 + chunk_len], None);
        assert!(event.is_some()); // Progress event

        offset += chunk_len as u32;
        if offset < ota_total {
            let next = mgr
                .take_pending_frame()
                .expect("next block request must be queued immediately");
            assert_eq!(pending_block_offset(&next), offset);
        }
    }

    // Download complete — verify + end request are queued by the final block.
    assert!(mgr
        .handle_incoming(0x05, &final_block[..final_block_len], None)
        .is_none());
    let end_request = mgr
        .take_pending_frame()
        .expect("duplicate final block must preserve Upgrade End Request");
    assert_eq!(end_request.zcl_data[2], CMD_UPGRADE_END_REQUEST.0);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);

    // 4. Receive upgrade end response: upgrade NOW
    let mut end_resp = [0u8; 16];
    end_resp[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    end_resp[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    end_resp[4..8].copy_from_slice(&0x00000002u32.to_le_bytes());
    end_resp[8..12].copy_from_slice(&1000u32.to_le_bytes()); // current_time
    end_resp[12..16].copy_from_slice(&u32::MAX.to_le_bytes()); // wait for later command

    let event = mgr.handle_incoming(0x07, &end_resp, None);
    assert!(event.is_none());
    assert_eq!(mgr.state(), OtaState::WaitingUpgradeCommand);
    assert!(mgr.tick(120).is_none());
    assert_eq!(mgr.state(), OtaState::WaitingUpgradeCommand);

    end_resp[12..16].copy_from_slice(&0u32.to_le_bytes()); // upgrade NOW
    let event = mgr.handle_incoming(0x07, &end_resp, None);
    assert!(matches!(event, Some(StackEvent::OtaComplete)));
    mgr.activate().unwrap();
}

#[test]
fn ota_manager_rejects_wrong_manufacturer() {
    use zigbee_runtime::event_loop::StackEvent;
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    let writer = MockFirmwareWriter::new(4096);
    let config = OtaConfig {
        manufacturer_code: 0x1234,
        image_type: 0x0001,
        current_version: 0x00000001,
        endpoint: 1,
        block_size: 64,
        auto_accept: true,
        hardware_version: None,
    };
    let mut mgr = OtaManager::new(writer, config);

    // Build OTA file with WRONG manufacturer
    let firmware: [u8; 32] = [0xAA; 32];
    let ota_file = build_ota_file(0x9999, 0x0001, 0x00000002, &firmware);
    let ota_total = ota_file.len() as u32; // 94 bytes

    mgr.start_query();
    mgr.take_pending_frame();

    // Query response for this device, followed by an OTA header for another device.
    let mut resp = [0u8; 13];
    resp[0] = 0x00;
    resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    resp[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    resp[9..13].copy_from_slice(&ota_total.to_le_bytes());
    mgr.handle_incoming(0x02, &resp, None);
    mgr.take_pending_frame();

    // Send first block — must be >= 56 bytes to trigger header parsing
    let chunk_len = 64.min(ota_file.len());
    let chunk = &ota_file[..chunk_len];
    let mut block = [0u8; 80];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    block[9..13].copy_from_slice(&0u32.to_le_bytes());
    block[13] = chunk_len as u8;
    block[14..14 + chunk_len].copy_from_slice(chunk);

    let event = mgr.handle_incoming(0x05, &block[..14 + chunk_len], None);
    // Should get OtaFailed because manufacturer mismatch
    assert!(matches!(event, Some(StackEvent::OtaFailed)));
    let failure_frame = mgr
        .take_pending_frame()
        .expect("failure Upgrade End Request must remain queued");
    assert_eq!(failure_frame.zcl_data[2], CMD_UPGRADE_END_REQUEST.0);
    assert_eq!(failure_frame.zcl_data[3], 0x96);
}

#[test]
fn ota_manager_times_out_a_stalled_server_response() {
    use zigbee_runtime::event_loop::StackEvent;
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    let mut mgr = OtaManager::new(
        MockFirmwareWriter::new(4096),
        OtaConfig {
            manufacturer_code: 0x1234,
            image_type: 0x0001,
            current_version: 1,
            endpoint: 1,
            block_size: 48,
            auto_accept: true,
            hardware_version: None,
        },
    );
    mgr.start_query();
    let _ = mgr.take_pending_frame();

    assert!(mgr.tick(119).is_none());
    assert_eq!(mgr.state(), OtaState::QuerySent);
    assert!(matches!(mgr.tick(1), Some(StackEvent::OtaFailed)));
    assert_eq!(mgr.state(), OtaState::Idle);
}

#[test]
fn ota_manager_requeues_request_after_transport_failure() {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};
    use zigbee_zcl::clusters::ota::CMD_IMAGE_BLOCK_REQUEST;

    let mut mgr = OtaManager::new(
        MockFirmwareWriter::new(4096),
        OtaConfig {
            manufacturer_code: 0x1234,
            image_type: 0x0001,
            current_version: 1,
            endpoint: 1,
            block_size: 48,
            auto_accept: true,
            hardware_version: None,
        },
    );
    mgr.start_query();

    let frame = mgr.take_pending_frame().expect("query request queued");
    assert!(mgr.requeue_pending_frame(frame));

    let mut response = [0u8; 13];
    response[0] = 0x00;
    response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    response[5..9].copy_from_slice(&2u32.to_le_bytes());
    response[9..13].copy_from_slice(&1024u32.to_le_bytes());
    mgr.handle_incoming(0x02, &response, None);

    let next = mgr
        .take_pending_frame()
        .expect("block request replaces answered query retry");
    assert_eq!(next.zcl_data[2], CMD_IMAGE_BLOCK_REQUEST.0);
}

fn pending_block_offset(frame: &zigbee_runtime::ota::PendingOtaFrame) -> u32 {
    u32::from_le_bytes([
        frame.zcl_data[12],
        frame.zcl_data[13],
        frame.zcl_data[14],
        frame.zcl_data[15],
    ])
}

fn ota_manager_waiting_for_first_block(
) -> zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter> {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    let mut manager = OtaManager::new(
        MockFirmwareWriter::new(4096),
        OtaConfig {
            manufacturer_code: 0x1234,
            image_type: 0x0001,
            current_version: 1,
            endpoint: 1,
            block_size: 48,
            auto_accept: true,
            hardware_version: None,
        },
    );
    manager.start_query();
    let _ = manager.take_pending_frame();

    let mut response = [0u8; 13];
    response[0] = 0x00;
    response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    response[5..9].copy_from_slice(&2u32.to_le_bytes());
    response[9..13].copy_from_slice(&1024u32.to_le_bytes());
    manager.handle_incoming(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &response, None);
    manager
}

#[test]
fn ota_manager_retries_expected_block_after_deadline() {
    let mut manager = ota_manager_waiting_for_first_block();
    let initial = manager
        .take_pending_frame()
        .expect("initial block request must be queued");
    assert_eq!(pending_block_offset(&initial), 0);
    let initial_seq = initial.zcl_data[1];

    assert!(manager.tick(1).is_none());
    assert!(manager.take_pending_frame().is_none());
    assert!(manager.tick(1).is_none());
    let retry = manager
        .take_pending_frame()
        .expect("first logical retry must be queued");
    assert_eq!(pending_block_offset(&retry), 0);
    assert_eq!(retry.zcl_data[1], initial_seq);
}

/// The client keeps re-sending an unanswered block request (2 s backoff
/// growing to a 5 s ceiling) until the response timeout, instead of going
/// quiet after a few retries: zigpy abandons a transfer after 30 s without
/// progress.
#[test]
fn ota_manager_block_retries_continue_until_the_response_timeout() {
    use zigbee_runtime::event_loop::StackEvent;

    let mut manager = ota_manager_waiting_for_first_block();
    let initial = manager
        .take_pending_frame()
        .expect("initial block request must be queued");
    let initial_seq = initial.zcl_data[1];

    let mut retry_times = Vec::new();
    for second in 1..120u32 {
        assert!(manager.tick(1).is_none());
        if let Some(retry) = manager.take_pending_frame() {
            assert_eq!(pending_block_offset(&retry), 0);
            assert_eq!(retry.zcl_data[1], initial_seq);
            retry_times.push(second);
        }
    }
    // 2, 5, 9, then every 5 s up to 119 s.
    assert_eq!(&retry_times[..4], &[2, 5, 9, 14]);
    assert_eq!(retry_times.len(), 25);
    assert!(retry_times.windows(2).all(|gap| gap[1] - gap[0] <= 5));
    assert_eq!(*retry_times.last().unwrap(), 119);

    // Nothing was staged, so the timeout ends the session for good.
    assert!(matches!(manager.tick(1), Some(StackEvent::OtaFailed)));
    assert_eq!(manager.state(), OtaState::Idle);
    assert!(!manager.is_suspended());
}

#[test]
fn ota_manager_queues_next_block_immediately_after_write() {
    let mut manager = ota_manager_waiting_for_first_block();
    let _ = manager.take_pending_frame();

    let mut block = [0u8; 18];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&2u32.to_le_bytes());
    block[13] = 4;
    block[14..18].copy_from_slice(&[1, 2, 3, 4]);

    assert!(manager
        .handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None)
        .is_some());
    let next = manager
        .take_pending_frame()
        .expect("successful write must queue the next block without a tick");
    assert_eq!(pending_block_offset(&next), 4);
}

#[test]
fn ota_manager_stale_block_does_not_cancel_requeued_request() {
    let mut manager = ota_manager_waiting_for_first_block();
    let _ = manager.take_pending_frame();

    let mut block = [0u8; 18];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&2u32.to_le_bytes());
    block[13] = 4;
    block[14..18].copy_from_slice(&[1, 2, 3, 4]);
    manager.handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None);

    let request = manager
        .take_pending_frame()
        .expect("next block request must be queued");
    assert_eq!(pending_block_offset(&request), 4);
    assert!(manager.requeue_pending_frame(request));

    assert!(manager
        .handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None)
        .is_none());
    let preserved = manager
        .take_pending_frame()
        .expect("stale response must not clear the outstanding retry");
    assert_eq!(pending_block_offset(&preserved), 4);
}

#[test]
fn ota_manager_rejects_stale_status_only_block_response() {
    let mut manager = ota_manager_waiting_for_first_block();
    let initial = manager
        .take_pending_frame()
        .expect("initial block request must be queued");
    let initial_seq = initial.zcl_data[1];

    let mut block = [0u8; 18];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&2u32.to_le_bytes());
    block[13] = 4;
    block[14..18].copy_from_slice(&[1, 2, 3, 4]);
    manager.handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None);

    let current = manager
        .take_pending_frame()
        .expect("next block request must be queued");
    let current_seq = current.zcl_data[1];
    assert_ne!(current_seq, initial_seq);
    assert!(manager.requeue_pending_frame(current));

    let mut wait = [0u8; 11];
    wait[0] = 0x97;
    wait[1..5].copy_from_slice(&100u32.to_le_bytes());
    wait[5..9].copy_from_slice(&110u32.to_le_bytes());
    wait[9..11].copy_from_slice(&1u16.to_le_bytes());
    assert!(manager
        .handle_incoming_with_sequence(CMD_IMAGE_BLOCK_RESPONSE.0, &wait, Some(initial_seq), None)
        .is_none());
    assert!(matches!(
        manager.state(),
        OtaState::Downloading { offset: 4, .. }
    ));
    let preserved = manager
        .take_pending_frame()
        .expect("stale status response must not clear the current request");
    assert_eq!(pending_block_offset(&preserved), 4);
    assert_eq!(preserved.zcl_data[1], current_seq);
}

#[test]
fn ota_manager_stale_block_does_not_refresh_response_timeout() {
    use zigbee_runtime::event_loop::StackEvent;

    let mut manager = ota_manager_waiting_for_first_block();
    let _ = manager.take_pending_frame();

    let mut block = [0u8; 18];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&2u32.to_le_bytes());
    block[13] = 4;
    block[14..18].copy_from_slice(&[1, 2, 3, 4]);
    manager.handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None);
    let _ = manager.take_pending_frame();

    assert!(manager.tick(119).is_none());
    assert!(manager
        .handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block, None)
        .is_none());
    assert!(matches!(manager.tick(1), Some(StackEvent::OtaFailed)));
}

#[test]
fn ota_wait_for_data_resumes_download() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 0x00000001);
    cluster.start_query();

    // Query response: 1000 byte image
    let mut resp = [0u8; 13];
    resp[0] = 0x00;
    resp[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    resp[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    resp[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    resp[9..13].copy_from_slice(&1000u32.to_le_bytes());
    cluster.process_server_command(0x02, &resp);

    // Receive first block (offset=0, 48 bytes)
    let mut block = [0u8; 64];
    block[0] = 0x00;
    block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    block[5..9].copy_from_slice(&0x00000002u32.to_le_bytes());
    block[9..13].copy_from_slice(&0u32.to_le_bytes());
    block[13] = 48;
    // fill dummy data
    for i in 14..62 {
        block[i] = i as u8;
    }
    cluster.process_server_command(0x05, &block[..62]);

    // State should be Downloading at offset=48
    assert!(matches!(
        cluster.state(),
        OtaState::Downloading {
            offset: 48,
            total_size: 1000
        }
    ));

    // Server sends WAIT_FOR_DATA
    let mut wait = [0u8; 11];
    wait[0] = 0x97; // WAIT_FOR_DATA status
    wait[1..5].copy_from_slice(&1000u32.to_le_bytes());
    wait[5..9].copy_from_slice(&1010u32.to_le_bytes());
    wait[9..11].copy_from_slice(&500u16.to_le_bytes()); // 500 ms minimum block period
    let action = cluster.process_server_command(0x05, &wait);
    assert!(matches!(action, OtaAction::Wait(10)));
    assert!(matches!(
        cluster.state(),
        OtaState::WaitForData {
            download_offset: 48,
            download_total: 1000,
            ..
        }
    ));

    // Tick 3 seconds — should still be waiting
    let action = cluster.tick(3);
    assert!(matches!(action, OtaAction::None));

    // Tick 7 more seconds — should resume with block request at offset=48
    let action = cluster.tick(7);
    match action {
        OtaAction::SendBlockRequest(req) => {
            assert_eq!(req.file_offset, 48);
        }
        a => panic!("Expected SendBlockRequest, got {:?}", a),
    }
    // State should be back to Downloading
    assert!(matches!(
        cluster.state(),
        OtaState::Downloading { offset: 48, .. }
    ));
}

#[test]
fn ota_upgrade_time_in_the_past_activates_immediately() {
    let mut cluster = OtaCluster::new(0x1234, 0x0001, 1);
    cluster.start_query();
    let mut query_response = [0u8; 13];
    query_response[0] = 0x00;
    query_response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    query_response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    query_response[5..9].copy_from_slice(&2u32.to_le_bytes());
    query_response[9..13].copy_from_slice(&128u32.to_le_bytes());
    let _ = cluster.process_server_command(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &query_response);
    let _ = cluster.mark_verified();

    let mut response = [0u8; 16];
    response[0..2].copy_from_slice(&0x1234u16.to_le_bytes());
    response[2..4].copy_from_slice(&0x0001u16.to_le_bytes());
    response[4..8].copy_from_slice(&2u32.to_le_bytes());
    response[8..12].copy_from_slice(&100u32.to_le_bytes());
    response[12..16].copy_from_slice(&99u32.to_le_bytes());

    assert!(matches!(
        cluster.process_server_command(CMD_UPGRADE_END_RESPONSE.0, &response),
        OtaAction::ActivateImage
    ));
    assert_eq!(cluster.state(), OtaState::Done);
}

// ── ESP32 OTA container ─────────────────────────────────────────
//
// These cover the exact container layout produced by
// `examples/esp32c6-sensor/tools/create-ota.py`: a 60-byte header (the
// hardware-version field control bit is set) followed by a single
// `UpgradeImage` sub-element whose payload is the ESP application image from
// `espflash save-image`. The device has to reproduce that payload byte for
// byte, because the second stage bootloader hashes it.

const ESP_HEADER_LEN: u16 = 60;
const ESP_FIELD_CONTROL_HARDWARE_VERSIONS: u16 = 0x0004;
const ESP_CHIP_ID_ESP32C6: u16 = 0x000D;

/// Synthesise an ESP application image: magic, chip ID, `hash_appended` and a
/// trailing digest placeholder. Only the framing matters here — the on-device
/// SHA-256 check is covered by the board crate's own tests.
fn esp_application_image(payload_len: usize) -> Vec<u8> {
    let mut image = vec![0u8; 24 + payload_len];
    image[0] = 0xE9;
    image[1] = 4; // segment count
    image[12..14].copy_from_slice(&ESP_CHIP_ID_ESP32C6.to_le_bytes());
    image[23] = 1; // hash appended
    for (index, byte) in image[24..].iter_mut().enumerate() {
        *byte = (index % 251) as u8;
    }
    image.extend((0..32u8).map(|b| b ^ 0xA5)); // digest placeholder
    image
}

/// Build the OTA container exactly like `tools/create-ota.py`.
fn build_esp_ota_container(mfg: u16, image_type: u16, version: u32, image: &[u8]) -> Vec<u8> {
    let total_size = ESP_HEADER_LEN as u32 + 6 + image.len() as u32;
    let mut file = Vec::with_capacity(total_size as usize);

    file.extend(0x0BEE_F11Eu32.to_le_bytes());
    file.extend(0x0100u16.to_le_bytes());
    file.extend(ESP_HEADER_LEN.to_le_bytes());
    file.extend(ESP_FIELD_CONTROL_HARDWARE_VERSIONS.to_le_bytes());
    file.extend(mfg.to_le_bytes());
    file.extend(image_type.to_le_bytes());
    file.extend(version.to_le_bytes());
    file.extend(0x0002u16.to_le_bytes()); // Zigbee PRO stack
    let mut header_string = [0u8; 32];
    let text = b"zigbee-rs ESP32-C6 sensor";
    header_string[..text.len()].copy_from_slice(text);
    file.extend(header_string);
    file.extend(total_size.to_le_bytes());
    file.extend(1u16.to_le_bytes()); // min hardware version
    file.extend(1u16.to_le_bytes()); // max hardware version
    assert_eq!(file.len(), ESP_HEADER_LEN as usize);

    file.extend(0x0000u16.to_le_bytes()); // UpgradeImage
    file.extend((image.len() as u32).to_le_bytes());
    file.extend_from_slice(image);
    assert_eq!(file.len() as u32, total_size);
    file
}

#[test]
fn esp_ota_container_header_declares_the_hardware_version_range() {
    let image = esp_application_image(200);
    let container = build_esp_ota_container(0x1234, 0x0001, 2, &image);

    let (header, consumed) = OtaImageHeader::parse(&container).unwrap();
    assert_eq!(consumed, ESP_HEADER_LEN as usize);
    assert_eq!(header.header_length, ESP_HEADER_LEN);
    assert_eq!(header.manufacturer_code, 0x1234);
    assert_eq!(header.image_type, 0x0001);
    assert_eq!(header.file_version, 2);
    assert_eq!(header.min_hardware_version, Some(1));
    assert_eq!(header.max_hardware_version, Some(1));
    assert_eq!(header.security_credential_version, None);
    assert_eq!(header.total_image_size as usize, container.len());
    assert_eq!(header.header_string_str(), "zigbee-rs ESP32-C6 sensor");

    let (sub_element, sub_len) = OtaSubElement::parse(&container[consumed..]).unwrap();
    assert_eq!(sub_element.tag, OtaTagId::UpgradeImage);
    assert_eq!(sub_element.length as usize, image.len());
    assert_eq!(&container[consumed + sub_len..], image.as_slice());
}

#[test]
fn esp_ota_container_round_trip_preserves_the_application_image() {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    let image = esp_application_image(600);
    let container = build_esp_ota_container(0x1234, 0x0001, 2, &image);
    let total = container.len() as u32;

    let mut mgr = OtaManager::new(
        MockFirmwareWriter::new(0x001F_0000),
        OtaConfig {
            manufacturer_code: 0x1234,
            image_type: 0x0001,
            current_version: 1,
            endpoint: 1,
            block_size: 48,
            auto_accept: true,
            hardware_version: Some(1),
        },
    );

    mgr.start_query();
    assert!(mgr.take_pending_frame().is_some());

    let mut response = [0u8; 13];
    response[0] = 0x00;
    response[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
    response[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
    response[5..9].copy_from_slice(&2u32.to_le_bytes());
    response[9..13].copy_from_slice(&total.to_le_bytes());
    mgr.handle_incoming(CMD_QUERY_NEXT_IMAGE_RESPONSE.0, &response, None);
    assert!(mgr.take_pending_frame().is_some());

    // Ragged 48-byte blocks, exactly like a real download.
    let mut offset = 0usize;
    while offset < container.len() {
        let end = (offset + 48).min(container.len());
        let chunk = &container[offset..end];

        let mut block = [0u8; 64];
        block[0] = 0x00;
        block[1..3].copy_from_slice(&0x1234u16.to_le_bytes());
        block[3..5].copy_from_slice(&0x0001u16.to_le_bytes());
        block[5..9].copy_from_slice(&2u32.to_le_bytes());
        block[9..13].copy_from_slice(&(offset as u32).to_le_bytes());
        block[13] = chunk.len() as u8;
        block[14..14 + chunk.len()].copy_from_slice(chunk);

        mgr.handle_incoming(CMD_IMAGE_BLOCK_RESPONSE.0, &block[..14 + chunk.len()], None);
        mgr.tick(0);
        offset = end;
    }

    // The header and sub-element framing must have been stripped, leaving the
    // ESP application image untouched.
    assert_eq!(
        mgr.writer().bytes_written() as usize,
        image.len(),
        "staged size must be the application image size, not the container size"
    );
    assert_eq!(mgr.writer().data(), image.as_slice());
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
}

// ── Resume after an interrupted download ────────────────────────

const RESUME_MFG: u16 = 0x1234;
const RESUME_TYPE: u16 = 0x0001;

fn resume_manager(
    auto_accept: bool,
) -> zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter> {
    resume_manager_with(
        zigbee_runtime::firmware_writer::MockFirmwareWriter::new(4096),
        auto_accept,
    )
}

fn resume_manager_with(
    writer: zigbee_runtime::firmware_writer::MockFirmwareWriter,
    auto_accept: bool,
) -> zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter> {
    use zigbee_runtime::ota::{OtaConfig, OtaManager};

    OtaManager::new(
        writer,
        OtaConfig {
            manufacturer_code: RESUME_MFG,
            image_type: RESUME_TYPE,
            current_version: 1,
            endpoint: 1,
            block_size: 48,
            auto_accept,
            hardware_version: None,
        },
    )
}

fn resume_query_response(version: u32, size: u32) -> [u8; 13] {
    let mut resp = [0u8; 13];
    resp[1..3].copy_from_slice(&RESUME_MFG.to_le_bytes());
    resp[3..5].copy_from_slice(&RESUME_TYPE.to_le_bytes());
    resp[5..9].copy_from_slice(&version.to_le_bytes());
    resp[9..13].copy_from_slice(&size.to_le_bytes());
    resp
}

fn resume_block_response(file: &[u8], version: u32, offset: u32) -> Vec<u8> {
    let end = (offset as usize + 48).min(file.len());
    let chunk = &file[offset as usize..end];
    let mut block = vec![0x00];
    block.extend_from_slice(&RESUME_MFG.to_le_bytes());
    block.extend_from_slice(&RESUME_TYPE.to_le_bytes());
    block.extend_from_slice(&version.to_le_bytes());
    block.extend_from_slice(&offset.to_le_bytes());
    block.push(chunk.len() as u8);
    block.extend_from_slice(chunk);
    block
}

/// Start a session: query, then the server's Query Next Image Response.
fn resume_start_session(
    mgr: &mut zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter>,
    version: u32,
    size: u32,
) -> Option<zigbee_runtime::event_loop::StackEvent> {
    mgr.start_query();
    let query = mgr.take_pending_frame().expect("query request queued");
    assert_eq!(query.zcl_data[2], CMD_QUERY_NEXT_IMAGE_REQUEST.0);
    mgr.handle_incoming(
        CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
        &resume_query_response(version, size),
        None,
    )
}

/// Answer outstanding block requests until the next requested offset
/// reaches `stop_at` (the request is left queued) or no block request is
/// pending any more.
fn resume_serve_blocks(
    mgr: &mut zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter>,
    file: &[u8],
    version: u32,
    stop_at: u32,
) {
    while let Some(frame) = mgr.take_pending_frame() {
        if frame.zcl_data[2] != CMD_IMAGE_BLOCK_REQUEST.0 || pending_block_offset(&frame) >= stop_at
        {
            assert!(mgr.requeue_pending_frame(frame));
            return;
        }
        let offset = pending_block_offset(&frame);
        mgr.handle_incoming_with_sequence(
            CMD_IMAGE_BLOCK_RESPONSE.0,
            &resume_block_response(file, version, offset),
            Some(frame.zcl_data[1]),
            None,
        );
    }
}

/// Answer the outstanding block request with status ABORT, as zigpy does
/// for block requests that arrive after its session timed out.
fn resume_server_abort(
    mgr: &mut zigbee_runtime::ota::OtaManager<zigbee_runtime::firmware_writer::MockFirmwareWriter>,
) -> Option<zigbee_runtime::event_loop::StackEvent> {
    let frame = mgr.take_pending_frame().expect("block request outstanding");
    assert_eq!(frame.zcl_data[2], CMD_IMAGE_BLOCK_REQUEST.0);
    mgr.handle_incoming_with_sequence(
        CMD_IMAGE_BLOCK_RESPONSE.0,
        &[0x95],
        Some(frame.zcl_data[1]),
        None,
    )
}

fn resume_firmware(seed: u8) -> Vec<u8> {
    (0..256u32).map(|i| (i as u8).wrapping_add(seed)).collect()
}

#[test]
fn ota_manager_resumes_the_same_image_at_the_saved_offset_after_a_timeout() {
    use zigbee_runtime::event_loop::StackEvent;
    use zigbee_runtime::ota::OtaImageOffer;

    let firmware = resume_firmware(0);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager(true);

    resume_start_session(&mut mgr, 2, total);
    resume_serve_blocks(&mut mgr, &file, 2, 144);
    // 56 B header + 6 B sub-element header precede the payload.
    assert_eq!(mgr.writer().bytes_written(), 144 - 62);

    // The server goes silent: retries until the response timeout, then the
    // session ends but the staged prefix is kept.
    let mut status = None;
    for _ in 0..120 {
        status = mgr.tick(1);
        let _ = mgr.take_pending_frame();
        if status.is_some() {
            break;
        }
    }
    assert!(matches!(status, Some(StackEvent::OtaFailed)));
    assert_eq!(mgr.state(), OtaState::Idle);
    assert!(mgr.is_suspended());
    let offer = OtaImageOffer {
        manufacturer_code: RESUME_MFG,
        image_type: RESUME_TYPE,
        file_version: 2,
        image_size: total,
    };
    assert_eq!(mgr.suspended_download(), Some((offer, 144)));
    // OtaSession ends the session like this after OtaFailed.
    mgr.end_session();
    assert!(mgr.is_suspended());
    assert_eq!(mgr.writer().bytes_written(), 144 - 62);

    // A new session for the same image continues at the saved offset
    // without erasing the slot.
    resume_start_session(&mut mgr, 2, total);
    assert!(!mgr.is_suspended());
    assert_eq!(
        mgr.state(),
        OtaState::Downloading {
            offset: 144,
            total_size: total
        }
    );
    let request = mgr.take_pending_frame().expect("resumed block request");
    assert_eq!(pending_block_offset(&request), 144);
    assert!(mgr.requeue_pending_frame(request));
    assert_eq!(mgr.writer().bytes_written(), 144 - 62);

    resume_serve_blocks(&mut mgr, &file, 2, u32::MAX);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
    assert_eq!(mgr.writer().data(), &firmware[..]);
    let end = mgr.take_pending_frame().expect("Upgrade End Request");
    assert_eq!(end.zcl_data[2], CMD_UPGRADE_END_REQUEST.0);
    assert_eq!(end.zcl_data[3], 0x00);
}

/// A session the application ends (the keep-awake limit of a sleepy sensor)
/// keeps what a running download staged: the next one goes on from there.
#[test]
fn ota_manager_ending_a_running_download_keeps_it_for_the_next_session() {
    let firmware = resume_firmware(0);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager(true);

    resume_start_session(&mut mgr, 2, total);
    resume_serve_blocks(&mut mgr, &file, 2, 144);
    mgr.end_session();
    assert_eq!(mgr.state(), OtaState::Idle);
    assert_eq!(
        mgr.suspended_download().map(|(_, offset)| offset),
        Some(144)
    );

    resume_start_session(&mut mgr, 2, total);
    let request = mgr.take_pending_frame().expect("resumed block request");
    assert_eq!(pending_block_offset(&request), 144);
    assert!(mgr.requeue_pending_frame(request));
    resume_serve_blocks(&mut mgr, &file, 2, u32::MAX);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
    assert_eq!(mgr.writer().data(), &firmware[..]);
}

/// zigpy answers block requests after its stall timeout with ABORT. That is
/// a server-side stop, not an image problem: the staged data is kept and no
/// failure Upgrade End Request is sent. With `auto_accept = false` the
/// resumed image still needs the application's acceptance.
#[test]
fn ota_manager_server_abort_suspends_and_an_accepted_reoffer_resumes() {
    use zigbee_runtime::event_loop::StackEvent;

    let firmware = resume_firmware(7);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager(false);

    assert!(matches!(
        resume_start_session(&mut mgr, 2, total),
        Some(StackEvent::OtaImageAvailable { .. })
    ));
    assert!(mgr.accept_ota().is_none());
    let _ = mgr.take_pending_frame();
    mgr.handle_incoming(
        CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
        &resume_query_response(2, total),
        None,
    );
    resume_serve_blocks(&mut mgr, &file, 2, 240);

    assert!(matches!(
        resume_server_abort(&mut mgr),
        Some(StackEvent::OtaFailed)
    ));
    assert!(mgr.take_pending_frame().is_none(), "no failure End Request");
    assert_eq!(mgr.state(), OtaState::Idle);
    assert!(mgr.is_suspended());
    assert!(mgr.accepted_image().is_none());
    mgr.end_session();

    // The re-offer is reported again; the staged data survives the wait.
    assert!(matches!(
        resume_start_session(&mut mgr, 2, total),
        Some(StackEvent::OtaImageAvailable { .. })
    ));
    assert!(mgr.take_pending_frame().is_none());
    assert!(mgr.is_suspended());
    assert!(mgr.accept_ota().is_none());
    let _ = mgr.take_pending_frame();
    assert!(mgr.is_suspended(), "re-query keeps the staged download");
    assert!(mgr
        .handle_incoming(
            CMD_QUERY_NEXT_IMAGE_RESPONSE.0,
            &resume_query_response(2, total),
            None,
        )
        .is_none());
    let request = mgr.take_pending_frame().expect("resumed block request");
    assert_eq!(pending_block_offset(&request), 240);
    assert!(mgr.requeue_pending_frame(request));

    resume_serve_blocks(&mut mgr, &file, 2, u32::MAX);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
    assert_eq!(mgr.writer().data(), &firmware[..]);
}

#[test]
fn ota_manager_different_image_discards_staged_data_and_restarts_at_zero() {
    let old_firmware = resume_firmware(0);
    let old_file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &old_firmware);
    let mut mgr = resume_manager(true);

    resume_start_session(&mut mgr, 2, old_file.len() as u32);
    resume_serve_blocks(&mut mgr, &old_file, 2, 144);
    resume_server_abort(&mut mgr);
    mgr.end_session();
    assert!(mgr.is_suspended());

    // Each identity field differs in turn: a newer version, then a
    // different size of the same version.
    let new_firmware = resume_firmware(0x40);
    let new_file = build_ota_file(RESUME_MFG, RESUME_TYPE, 3, &new_firmware);
    resume_start_session(&mut mgr, 3, new_file.len() as u32);
    assert!(!mgr.is_suspended());
    let request = mgr.take_pending_frame().expect("fresh block request");
    assert_eq!(pending_block_offset(&request), 0);
    assert_eq!(mgr.writer().bytes_written(), 0, "slot erased for new image");
    assert!(mgr.requeue_pending_frame(request));
    resume_serve_blocks(&mut mgr, &new_file, 3, 96);
    resume_server_abort(&mut mgr);
    assert!(mgr.is_suspended());

    let shorter = build_ota_file(RESUME_MFG, RESUME_TYPE, 3, &new_firmware[..200]);
    resume_start_session(&mut mgr, 3, shorter.len() as u32);
    assert!(!mgr.is_suspended());
    let request = mgr.take_pending_frame().expect("fresh block request");
    assert_eq!(pending_block_offset(&request), 0);
    assert_eq!(mgr.writer().bytes_written(), 0);
    assert!(mgr.requeue_pending_frame(request));
    resume_serve_blocks(&mut mgr, &shorter, 3, u32::MAX);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
    assert_eq!(mgr.writer().data(), &new_firmware[..200]);
}

/// A resumed download that turns out to be invalid is discarded like any
/// other verification failure, and the next session restarts at offset 0.
#[test]
fn ota_manager_verification_failure_discards_a_resumed_download() {
    use zigbee_runtime::event_loop::StackEvent;

    let firmware = resume_firmware(0);
    let mut file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    // Upgrade Image sub-element claiming more data than the file holds.
    file[58..62].copy_from_slice(&total.to_le_bytes());

    let mut mgr = resume_manager(true);
    resume_start_session(&mut mgr, 2, total);
    // Stop inside the OTA header: its parser state must survive suspension.
    resume_serve_blocks(&mut mgr, &file, 2, 48);
    resume_server_abort(&mut mgr);
    mgr.end_session();
    assert_eq!(mgr.suspended_download().map(|(_, offset)| offset), Some(48));

    resume_start_session(&mut mgr, 2, total);
    let mut status = None;
    if let Some(frame) = mgr.take_pending_frame() {
        assert_eq!(pending_block_offset(&frame), 48);
        status = mgr.handle_incoming_with_sequence(
            CMD_IMAGE_BLOCK_RESPONSE.0,
            &resume_block_response(&file, 2, 48),
            Some(frame.zcl_data[1]),
            None,
        );
    }
    assert!(matches!(status, Some(StackEvent::OtaFailed)));
    assert!(!mgr.is_suspended());
    let end = mgr.take_pending_frame().expect("failure End Request");
    assert_eq!(end.zcl_data[2], CMD_UPGRADE_END_REQUEST.0);
    assert_eq!(end.zcl_data[3], 0x96, "INVALID_IMAGE");
    mgr.end_session();
    assert!(!mgr.is_suspended());
    assert_eq!(mgr.writer().bytes_written(), 0, "staged data discarded");

    resume_start_session(&mut mgr, 2, total);
    let request = mgr.take_pending_frame().expect("fresh block request");
    assert_eq!(pending_block_offset(&request), 0);
}

#[test]
fn ota_manager_explicit_abort_discards_a_suspended_download() {
    let firmware = resume_firmware(0);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager(true);

    resume_start_session(&mut mgr, 2, total);
    resume_serve_blocks(&mut mgr, &file, 2, 144);
    resume_server_abort(&mut mgr);
    assert!(mgr.is_suspended());
    mgr.abort();
    assert!(!mgr.is_suspended());
    assert_eq!(mgr.writer().bytes_written(), 0);

    resume_start_session(&mut mgr, 2, total);
    let request = mgr.take_pending_frame().expect("fresh block request");
    assert_eq!(pending_block_offset(&request), 0);
}

// ── Resume after a reset (persistent checkpoints) ───────────────

/// A "reset" keeps two managers, each holding a 256 KiB mock slot; run the
/// test on a thread with room for them.
fn with_slot_stack(test: fn()) {
    std::thread::Builder::new()
        .stack_size(8 * 1024 * 1024)
        .spawn(test)
        .unwrap()
        .join()
        .unwrap();
}

/// Progress is recorded only when the staged payload crosses a multiple of
/// the interval, never per block, and a manager rebuilt over the same
/// writer (a reset) resumes at the recorded offset.
#[test]
fn ota_manager_checkpoints_at_the_interval_and_resumes_after_a_reset() {
    with_slot_stack(ota_manager_checkpoints_at_the_interval_and_resumes_after_a_reset_body);
}

fn ota_manager_checkpoints_at_the_interval_and_resumes_after_a_reset_body() {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;

    let firmware = resume_firmware(3);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager_with(MockFirmwareWriter::with_resume(4096, 64), true);

    resume_start_session(&mut mgr, 2, total);
    // File blocks of 48 B; the payload starts at file offset 62, so after
    // the block ending at 240 the writer holds 178 payload bytes.
    resume_serve_blocks(&mut mgr, &file, 2, 240);
    assert_eq!(mgr.writer().bytes_written(), 178);
    // Crossed 64 (at 82) and 128 (at 130): two records for four blocks.
    assert_eq!(mgr.writer().checkpoint_count(), 2);
    assert_eq!(mgr.writer().last_checkpoint().map(|r| r.staged), Some(130));

    // Power loss: RAM state is gone, the writer (flash) keeps the record.
    let writer = mgr.into_writer();
    let mut mgr = resume_manager_with(writer, true);
    assert!(mgr.is_suspended());
    assert_eq!(
        mgr.suspended_download()
            .map(|(offer, offset)| (offer.file_version, offset)),
        Some((2, 62 + 130))
    );

    resume_start_session(&mut mgr, 2, total);
    let request = mgr.take_pending_frame().expect("resumed block request");
    assert_eq!(pending_block_offset(&request), 62 + 130);
    assert!(mgr.requeue_pending_frame(request));
    resume_serve_blocks(&mut mgr, &file, 2, u32::MAX);
    assert_eq!(mgr.state(), OtaState::WaitingActivate);
    assert_eq!(mgr.writer().data(), &firmware[..]);
    // The block that completed the payload did not record progress.
    assert_eq!(mgr.writer().checkpoint_count(), 2 + 1);
}

/// After a reset, a different image discards the recorded download and
/// starts at offset 0.
#[test]
fn ota_manager_reset_checkpoint_is_discarded_for_another_image() {
    with_slot_stack(ota_manager_reset_checkpoint_is_discarded_for_another_image_body);
}

fn ota_manager_reset_checkpoint_is_discarded_for_another_image_body() {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;

    let firmware = resume_firmware(5);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager_with(MockFirmwareWriter::with_resume(4096, 64), true);
    resume_start_session(&mut mgr, 2, total);
    resume_serve_blocks(&mut mgr, &file, 2, 240);
    let mut mgr = resume_manager_with(mgr.into_writer(), true);
    assert!(mgr.is_suspended());

    let newer = build_ota_file(RESUME_MFG, RESUME_TYPE, 3, &firmware);
    resume_start_session(&mut mgr, 3, newer.len() as u32);
    assert!(!mgr.is_suspended());
    assert_eq!(mgr.writer().last_checkpoint(), None, "the erase dropped it");
    let request = mgr.take_pending_frame().expect("fresh block request");
    assert_eq!(pending_block_offset(&request), 0);
}

#[test]
fn ota_manager_without_an_interval_restarts_after_a_reset() {
    with_slot_stack(ota_manager_without_an_interval_restarts_after_a_reset_body);
}

fn ota_manager_without_an_interval_restarts_after_a_reset_body() {
    use zigbee_runtime::firmware_writer::MockFirmwareWriter;

    let firmware = resume_firmware(5);
    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &firmware);
    let total = file.len() as u32;
    let mut mgr = resume_manager_with(MockFirmwareWriter::with_resume(4096, 0), true);
    resume_start_session(&mut mgr, 2, total);
    resume_serve_blocks(&mut mgr, &file, 2, 240);
    assert_eq!(mgr.writer().checkpoint_count(), 0);
    let mgr = resume_manager_with(mgr.into_writer(), true);
    assert!(!mgr.is_suspended());
}

/// A server that answers "wait for my signal" (ZCL r8 §11.13.9.6, §11.16): one
/// wildcard command starts all waiting devices, a device asks again every
/// hour, and when the server does not answer any more it is free for another.
#[test]
fn ota_waits_for_the_signal_of_the_server_but_not_for_ever() {
    use zigbee_runtime::event_loop::StackEvent;

    let file = build_ota_file(RESUME_MFG, RESUME_TYPE, 2, &resume_firmware(0));
    let respond = |manufacturer: u16, image_type: u16, version: u32, upgrade_time: u32| {
        let mut response = [0u8; 16];
        response[0..2].copy_from_slice(&manufacturer.to_le_bytes());
        response[2..4].copy_from_slice(&image_type.to_le_bytes());
        response[4..8].copy_from_slice(&version.to_le_bytes());
        response[12..16].copy_from_slice(&upgrade_time.to_le_bytes());
        response
    };
    let waiting = || {
        let mut mgr = resume_manager(true);
        resume_start_session(&mut mgr, 2, file.len() as u32);
        resume_serve_blocks(&mut mgr, &file, 2, u32::MAX);
        assert_eq!(mgr.state(), OtaState::WaitingActivate);
        assert!(mgr.take_pending_frame().is_some());
        let wait = respond(RESUME_MFG, RESUME_TYPE, 2, u32::MAX);
        mgr.handle_incoming(CMD_UPGRADE_END_RESPONSE.0, &wait, None);
        assert_eq!(mgr.state(), OtaState::WaitingUpgradeCommand);
        mgr
    };

    let mut mgr = waiting();
    for (manufacturer, image_type, version, started) in [
        (0x4321, 0xFFFF, u32::MAX, false),
        (0xFFFF, 0x0002, u32::MAX, false),
        (0xFFFF, 0xFFFF, 3, false),
        (0xFFFF, 0xFFFF, u32::MAX, true),
    ] {
        let now = respond(manufacturer, image_type, version, 0);
        let event = mgr.handle_incoming(CMD_UPGRADE_END_RESPONSE.0, &now, None);
        assert_eq!(matches!(event, Some(StackEvent::OtaComplete)), started);
    }

    let mut mgr = waiting();
    assert!(mgr.tick(3599).is_none());
    assert!(mgr.take_pending_frame().is_none());
    assert!(mgr.tick(1).is_none());
    let request = mgr.take_pending_frame().expect("the server is asked again");
    assert_eq!(request.zcl_data[2], CMD_UPGRADE_END_REQUEST.0);
    let wait = respond(RESUME_MFG, RESUME_TYPE, 2, u32::MAX);
    mgr.handle_incoming(CMD_UPGRADE_END_RESPONSE.0, &wait, None);
    assert_eq!(mgr.state(), OtaState::WaitingUpgradeCommand);

    mgr.tick(3600);
    let failed = (0..100).any(|_| {
        let _ = mgr.take_pending_frame();
        matches!(mgr.tick(10), Some(StackEvent::OtaFailed))
    });
    assert!(failed);
    assert_eq!(mgr.state(), OtaState::Idle);
}

//! Records with an outgoing counter per key, as firmware before the shared one
//! wrote them and as earlier NCP firmware still reads them.

use super::per_key_reader::PersistentTrustCenterState as PerKeyState;
use super::*;

/// Every version this build reads.
fn versions() -> std::vec::Vec<u8> {
    (1..=RECORD_VERSION).collect()
}

/// `state` as a record of `version`: `limits` has the counter limit of each
/// device's key and of its pending one, `global` the shared limit.
pub(crate) fn record(
    state: &PersistentTrustCenterState,
    version: u8,
    limits: &[(u32, u32)],
    global: u32,
) -> std::vec::Vec<u8> {
    let mut encoded = [0u8; MAX_ENCODED_TRUST_CENTER_STATE_LEN];
    let len = state.encode(&mut encoded);
    let mut bytes = encoded[..len].to_vec();
    for (index, (key, pending)) in limits.iter().enumerate() {
        let device = STATE_HEADER_LEN + index * DEVICE_ENCODED_LEN;
        for (offset, limit) in [(38, key), (66, pending)] {
            if offset == 38 || bytes[device + 37] & 0x02 != 0 {
                let at = device + offset;
                bytes[at..at + 4].copy_from_slice(&(limit - 1).to_le_bytes());
                bytes[at + 4..at + 8].copy_from_slice(&limit.to_le_bytes());
            }
        }
    }
    let body = len - GLOBAL_APS_TRAILER_LEN;
    let high = &[(state.devices.len() >> 8) as u8][..];
    let global = &global.to_le_bytes()[..];
    let mut out = bytes[..body].to_vec();
    match version {
        7.. => out.extend([high, global, &[0; 17]].concat()),
        6 => out.extend([high, global].concat()),
        5 => out.extend(global),
        3 | 4 => {}
        2 => out.truncate(body - UNKNOWN_REMOVAL_HEADER_LEN),
        _ => out.truncate(body - UNKNOWN_REMOVAL_HEADER_LEN - ROTATION_TRAILER_LEN),
    }
    out
}

/// Where earlier NCP firmware starts with the record in `bytes`.
#[cfg(feature = "ncp-capacity")]
pub(crate) fn start_of_earlier_firmware(version: u8, bytes: &[u8]) -> u32 {
    PerKeyState::read(version, bytes).unwrap().start()
}

fn read(version: u8, bytes: &[u8]) -> Result<PersistentTrustCenterState, TrustCenterStoreError> {
    let mut state = PersistentTrustCenterState::new([0; 8]);
    state.decode_record_version_into(version, bytes).unwrap()?;
    Ok(state)
}

/// Two devices, the second one with a replacement key under way.
fn two_devices() -> PersistentTrustCenterState {
    let mut state = state();
    let mut second = *state.device(&DEVICE).unwrap();
    second.device.ieee_address = PARENT;
    second.device.short_address = ShortAddress(0x2345);
    second.pending_link_key = Some(PendingTrustCenterLinkKey {
        key: [0x66; 16],
        transported: true,
    });
    state.upsert(second).unwrap();
    state
}

/// The state of a version-4 record of a network, whose only device has used
/// counters below `limit`.
pub(crate) fn state_read_from_version_4(
    extended_pan_id: IeeeAddress,
    device: PersistentTrustCenterDevice,
    limit: u32,
) -> PersistentTrustCenterState {
    let mut state = PersistentTrustCenterState::new(extended_pan_id);
    state.upsert(device).unwrap();
    read(4, &record(&state, 4, &[(limit, limit)], 0)).unwrap()
}

fn assert_same_devices(new: &PersistentTrustCenterState, old: &PerKeyState) {
    assert_eq!(new.devices().len(), old.devices.len());
    for (new, old) in new.devices().iter().zip(&old.devices) {
        assert_eq!(new.device, old.device);
        assert_eq!(new.incoming_frame_counter, old.incoming_frame_counter);
        assert_eq!(
            new.incoming_frame_counter_valid,
            old.incoming_frame_counter_valid
        );
        assert_eq!(
            new.pending_link_key
                .map(|pending| (pending.key, pending.transported)),
            old.pending_link_key
                .map(|pending| (pending.key, pending.transported))
        );
    }
}

/// Wherever the highest limit of a record is, the shared counter starts at or
/// above it. The counters below it may have been used.
#[test]
fn the_shared_limit_covers_every_limit_of_any_record_version() {
    const HIGH: u32 = 0x7_0400;
    let state = two_devices();
    for version in versions() {
        for (limits, global) in [
            ([(HIGH, 0x400), (0x800, 0x400)], 0x1000),
            ([(0x400, 0x400), (HIGH, 0x400)], 0x1000),
            ([(0x400, 0x400), (0x800, HIGH)], 0x1000),
            ([(0x400, 0x400), (0x800, 0x400)], HIGH),
        ] {
            if global == HIGH && version < 5 {
                continue;
            }
            let bytes = record(&state, version, &limits, global);
            let new = read(version, &bytes).unwrap();
            let old = PerKeyState::read(version, &bytes).unwrap();
            assert_eq!(new.global_aps_limit(), HIGH, "version {version}");
            assert!(old.start() >= HIGH);
            assert_same_devices(&new, &old);
        }
    }
}

/// A key without a counter left below its limit was refused, and still is.
#[test]
fn an_empty_range_in_a_record_is_refused_as_before() {
    let state = two_devices();
    for version in versions() {
        let good = record(&state, version, &[(0x400, 0x400); 2], 0x400);
        for at in [
            STATE_HEADER_LEN + 38,
            STATE_HEADER_LEN + DEVICE_ENCODED_LEN + 38,
            STATE_HEADER_LEN + DEVICE_ENCODED_LEN + 66,
        ] {
            let mut bad = good.clone();
            bad.copy_within(at + 4..at + 8, at);
            assert_eq!(read(version, &bad), Err(TrustCenterStoreError::Corrupt));
            assert_eq!(
                PerKeyState::read(version, &bad),
                Err(TrustCenterStoreError::Corrupt)
            );
        }
    }
}

/// The newest record in `flash`: its version and state bytes.
fn newest_record(flash: &MockFlash) -> (u8, std::vec::Vec<u8>) {
    let (_, slot) = flash
        .bytes
        .chunks_exact(TRUST_CENTER_JOURNAL_SLOT_SIZE)
        .filter_map(|slot| {
            let slot: &[u8; TRUST_CENTER_JOURNAL_SLOT_SIZE] = slot.try_into().unwrap();
            let generation = TrustCenterDeviceJournal::<MockFlash>::frame_record(slot)?;
            Some((generation, slot))
        })
        .max_by_key(|(generation, _)| *generation)
        .unwrap();
    let len = usize::from(u16::from_le_bytes([slot[5], slot[6]]));
    let state = &slot[RECORD_ENCODED_OFFSET..RECORD_ENCODED_OFFSET + len];
    (slot[4], state.to_vec())
}

fn journal(flash: MockFlash) -> TrustCenterDeviceJournal<MockFlash> {
    TrustCenterDeviceJournal::new(flash, 0, TRUST_CENTER_JOURNAL_SECTOR_SIZE as u32)
}

/// A reservation writes the whole table: after several of them, without any
/// change of a device in between, earlier firmware finds the newest limit in
/// every place, and never starts below it.
#[test]
fn earlier_firmware_starts_above_the_last_of_several_reservations() {
    let mut state = two_devices();
    let mut flash = MockFlash::new();
    for limit in [0x1400, 0x1800, 0x2345, 0x9_0000] {
        assert!(state.set_global_aps_limit(limit));
        let mut journal = journal(flash);
        journal.store(&state).unwrap();
        flash = journal.into_storage();

        let (version, bytes) = newest_record(&flash);
        assert_eq!(version, state.record_version());
        let old = PerKeyState::read(version, &bytes).unwrap();
        assert_eq!(old.global_aps_limit, limit);
        for stored in &old.devices {
            assert_eq!(stored.outgoing_frame_counter_limit, limit);
            if let Some(pending) = stored.pending_link_key {
                assert_eq!(pending.outgoing_frame_counter_limit, limit);
            }
        }
        assert!(old.start() >= limit);
        assert_same_devices(&state, &old);
    }
    // The newest version, which only some states need.
    let mut encoded = [0u8; MAX_ENCODED_TRUST_CENTER_STATE_LEN];
    let len = state.encode(&mut encoded);
    let old = PerKeyState::read(RECORD_VERSION, &encoded[..len]).unwrap();
    assert!(old.start() >= 0x9_0000);
}

/// Nothing reserved yet: still a record that earlier firmware takes.
#[test]
fn a_record_without_a_reservation_is_valid_for_earlier_firmware() {
    let mut state = two_devices();
    state.global_aps_limit = 0;
    let mut encoded = [0u8; MAX_ENCODED_TRUST_CENTER_STATE_LEN];
    let len = state.encode(&mut encoded);
    let old = PerKeyState::read(RECORD_VERSION, &encoded[..len]).unwrap();
    assert_same_devices(&state, &old);
    assert!(PersistentTrustCenterState::decode(&encoded[..len]).is_ok());
}

/// Power is lost at any write of the first start on a record with counters per
/// key. Before the reservation is complete the old limits are found again, by
/// this firmware and by earlier one; after it the new one.
#[test]
fn a_power_cut_at_the_first_start_loses_no_limit() {
    const HIGH: u32 = 0x7_0400;
    for version in versions() {
        let limits = [(0x800, 0x400), (0x400, HIGH)];
        let bytes = record(&two_devices(), version, &limits, 0x1000);
        let mut slot = [0xFFu8; TRUST_CENTER_JOURNAL_SLOT_SIZE];
        slot[0..4].copy_from_slice(&RECORD_MAGIC);
        slot[4] = version;
        slot[5..7].copy_from_slice(&(bytes.len() as u16).to_le_bytes());
        slot[7] = 0;
        slot[8..12].copy_from_slice(&1u32.to_le_bytes());
        slot[RECORD_ENCODED_OFFSET..RECORD_ENCODED_OFFSET + bytes.len()].copy_from_slice(&bytes);
        let crc = crate::security_journal::crc32(&slot[..RECORD_CRC_OFFSET]);
        slot[RECORD_CRC_OFFSET..RECORD_CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());
        slot[RECORD_COMMIT_OFFSET..RECORD_COMMIT_OFFSET + 4].copy_from_slice(&RECORD_COMMIT);
        let mut flash = MockFlash::new();
        flash.bytes[..TRUST_CENTER_JOURNAL_SLOT_SIZE].copy_from_slice(&slot);

        let mut completed = false;
        for programs in 0..8 {
            let mut faulty = flash.clone();
            faulty.programs_before_failure = Some(programs);
            let mut first = journal(faulty);
            let mut state = first.load().unwrap().unwrap();
            assert_eq!(state.global_aps_limit(), HIGH);
            let reserved = HIGH + 0x400;
            assert!(state.set_global_aps_limit(reserved));
            completed = first.store(&state).is_ok();

            let flash = first.into_storage();
            let expected = if completed { reserved } else { HIGH };
            let (version, bytes) = newest_record(&flash);
            let old = PerKeyState::read(version, &bytes).unwrap();
            assert!(old.start() >= expected);
            let again = journal(flash).load().unwrap().unwrap();
            assert_eq!(again.global_aps_limit(), expected, "{programs} writes");
            if completed {
                break;
            }
        }
        assert!(completed);
    }
}

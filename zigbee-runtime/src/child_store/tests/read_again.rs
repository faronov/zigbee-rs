//! The journal remembers where its newest record is. The flash can change
//! after that.

use super::*;

const SLOTS: usize = ChildTableJournal::<MockFlash>::SLOTS_PER_SECTOR;

/// The table of the store number `index`.
fn nth(index: usize) -> PersistentChildTable {
    table(&[child(1, 0x0100 + index as u16, 8)])
}

/// A journal after `stores` stores; the first `SLOTS` are in sector 0, the
/// next ones in sector 1.
fn journal_after(stores: usize) -> ChildTableJournal<MockFlash> {
    let mut store = journal(MockFlash::new());
    for index in 0..stores {
        store.store(&nth(index)).unwrap();
    }
    store
}

fn slot_start(sector: usize, slot: usize) -> usize {
    sector * CHILD_JOURNAL_SECTOR_SIZE + slot * CHILD_JOURNAL_SLOT_SIZE
}

fn damage(store: &mut ChildTableJournal<MockFlash>, sector: usize, slot: usize) {
    store.storage.data[slot_start(sector, slot) + RECORD_ENCODED_OFFSET + 12] ^= 0x01;
}

fn replace(
    store: &mut ChildTableJournal<MockFlash>,
    sector: usize,
    slot: usize,
    record: &[u8; CHILD_JOURNAL_SLOT_SIZE],
) {
    let start = slot_start(sector, slot);
    store.storage.data[start..start + CHILD_JOURNAL_SLOT_SIZE].copy_from_slice(record);
}

/// What a restart finds.
fn after_restart(
    store: ChildTableJournal<MockFlash>,
) -> Result<Option<PersistentChildTable>, ChildStoreError> {
    journal(store.into_storage()).load()
}

/// A record whose CRC is right, but not its table.
fn malformed(generation: u32) -> [u8; CHILD_JOURNAL_SLOT_SIZE] {
    let mut encoded = [0u8; 10];
    encoded[..8].copy_from_slice(&EPID);
    encoded[9] = 3;
    raw_record(generation, RECORD_VERSION, &encoded)
}

#[test]
#[cfg(feature = "journal-pre-erase")]
fn the_last_good_record_is_not_pre_erased() {
    // The current record, alone in sector 1, goes bad after it was read: its
    // bits, or it is another valid record now.
    let damages: [fn(&mut ChildTableJournal<MockFlash>); 3] = [
        |store| damage(store, 1, 0),
        |store| replace(store, 1, 0, &reference_record(1, &nth(77))),
        |store| replace(store, 1, 0, &malformed(SLOTS as u32)),
    ];
    for damage in damages {
        let mut store = journal_after(SLOTS + 1);
        assert_eq!(store.load(), Ok(Some(nth(SLOTS))));
        damage(&mut store);
        while store.pre_erase_step().unwrap() {}
        assert_eq!(after_restart(store), Ok(Some(nth(SLOTS - 1))));
    }
}

#[test]
#[cfg(feature = "journal-pre-erase")]
fn nothing_is_pre_erased_while_the_flash_cannot_be_read() {
    let mut store = journal_after(SLOTS + 1);
    store.storage.fail_reads = true;
    let erases = store.storage.erases;
    assert_eq!(store.pre_erase_step(), Err(ChildStoreError::Hardware));
    assert_eq!(store.storage.erases, erases);
}

/// A finished pre-erase is not checked again and again.
#[test]
#[cfg(feature = "journal-pre-erase")]
fn a_pre_erased_sector_costs_no_more_reads() {
    let mut store = journal_after(SLOTS + 1);
    while store.pre_erase_step().unwrap() {}
    let reads = store.storage.reads;
    assert_eq!(store.pre_erase_step(), Ok(false));
    assert_eq!(store.storage.reads, reads);
}

#[test]
fn the_sector_of_the_last_good_record_is_not_erased_for_a_rollover() {
    // Sector 1 is full, and all of it goes bad.
    let mut store = journal_after(2 * SLOTS);
    for slot in 0..SLOTS {
        damage(&mut store, 1, slot);
    }
    // The power goes after the erase.
    store.storage.programs_before_failure = Some(0);
    assert_eq!(store.store(&nth(100)), Err(ChildStoreError::Hardware));
    store.storage.programs_before_failure = None;
    assert_eq!(after_restart(store), Ok(Some(nth(SLOTS - 1))));
}

#[test]
fn a_rollover_goes_on_from_the_record_that_is_left() {
    let mut store = journal_after(2 * SLOTS);
    for slot in 0..SLOTS {
        damage(&mut store, 1, slot);
    }
    store.store(&nth(100)).unwrap();
    assert_eq!(store.load(), Ok(Some(nth(100))));
    assert_eq!(
        slot_bytes(&store.storage, 1, 0),
        reference_record(SLOTS as u32, &nth(100))
    );
    assert_eq!(after_restart(store), Ok(Some(nth(100))));
}

/// It was valid when it was found, so it is the flash, and not the "corrupt
/// table" that a router replaces by an empty one. The next load scans, and
/// takes what a restart would take.
#[test]
fn a_record_that_is_not_the_same_any_more_is_a_fault_of_the_flash() {
    let records = [
        reference_record(0, &nth(77)),
        malformed(1),
        [0; CHILD_JOURNAL_SLOT_SIZE],
    ];
    for record in records {
        let mut store = journal_after(2);
        replace(&mut store, 0, 1, &record);
        assert_eq!(store.load(), Err(ChildStoreError::Hardware));
        assert_eq!(store.load(), Ok(Some(nth(0))));
    }
}

/// A router stops on an error here when it rejoins.
#[test]
fn one_failed_read_of_the_remembered_record_is_no_error() {
    let mut store = journal_after(2);
    store.storage.bad_reads = 1;
    assert_eq!(store.load(), Ok(Some(nth(1))));
    store.storage.bad_reads = 2;
    assert_eq!(store.load(), Err(ChildStoreError::Hardware));
    assert_eq!(store.load(), Ok(Some(nth(1))));
}

/// Also if many records with a right CRC hold no valid table.
#[test]
fn a_scan_reads_every_slot_once() {
    let mut store = journal(MockFlash::new());
    replace(&mut store, 0, 0, &reference_record(0, &nth(0)));
    for index in 1..2 * SLOTS {
        let record = malformed(index as u32);
        replace(&mut store, index / SLOTS, index % SLOTS, &record);
    }
    assert_eq!(store.load(), Ok(Some(nth(0))));
    assert_eq!(store.storage.reads, 2 * SLOTS + 1);
}

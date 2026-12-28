//! The journal without a copy of the table against the one before it, which
//! decoded every newer record into a table and kept the last.

use super::*;
use std::vec::Vec;

/// `PersistentChildTable::validate` as it was.
fn validate_before(table: &PersistentChildTable) -> Result<(), ChildStoreError> {
    if !table.is_empty()
        && (table.extended_pan_id == [0u8; 8] || table.extended_pan_id == [0xFFu8; 8])
    {
        return Err(ChildStoreError::Corrupt);
    }
    if table.leave_cascade_rejoin && !table.leave_cascade_pending {
        return Err(ChildStoreError::Corrupt);
    }
    for (index, child) in table.children.iter().enumerate() {
        child.validate()?;
        for other in &table.children[index + 1..] {
            if child.short_address == other.short_address
                || child.ieee_address == other.ieee_address
                || child
                    .reassignment_address
                    .is_some_and(|address| address == other.short_address)
                || other
                    .reassignment_address
                    .is_some_and(|address| address == child.short_address)
                || child.reassignment_address.is_some()
                    && child.reassignment_address == other.reassignment_address
            {
                return Err(ChildStoreError::Corrupt);
            }
        }
    }
    Ok(())
}

/// `PersistentChildTable::decode_version` as it was.
fn decode_before(bytes: &[u8], version: u8) -> Result<PersistentChildTable, ChildStoreError> {
    let mut extended_pan_id = [0u8; 8];
    extended_pan_id.copy_from_slice(bytes.get(0..8).ok_or(ChildStoreError::Corrupt)?);
    let (table_flags, count_offset, entries_offset) = if version >= 5 {
        let flags = *bytes.get(8).ok_or(ChildStoreError::Corrupt)?;
        if flags & !TABLE_FLAG_MASK != 0 {
            return Err(ChildStoreError::Corrupt);
        }
        (flags, 9, 10)
    } else {
        (0, 8, 9)
    };
    let count = *bytes.get(count_offset).ok_or(ChildStoreError::Corrupt)? as usize;
    if count > MAX_PERSISTED_CHILDREN {
        return Err(ChildStoreError::Corrupt);
    }
    let entry_len = if version >= 4 {
        CHILD_ENTRY_LEN
    } else {
        LEGACY_CHILD_ENTRY_LEN
    };
    if bytes.len() != entries_offset + count * entry_len {
        return Err(ChildStoreError::Corrupt);
    }
    let mut table = PersistentChildTable::new(extended_pan_id);
    table.leave_cascade_pending = table_flags & TABLE_FLAG_LEAVE_CASCADE_PENDING != 0;
    table.leave_cascade_rejoin = table_flags & TABLE_FLAG_LEAVE_CASCADE_REJOIN != 0;
    for index in 0..count {
        let start = entries_offset + index * entry_len;
        let entry = &bytes[start..start + entry_len];
        table.push(match version {
            2 => PersistentChild::decode_v2(entry.try_into().unwrap())?,
            3 => PersistentChild::decode_v3(entry.try_into().unwrap())?,
            _ => PersistentChild::decode(entry.try_into().unwrap())?,
        })?;
    }
    validate_before(&table)?;
    Ok(table)
}

type Journal = ChildTableJournal<MockFlash>;

/// `ChildTableJournal::scan_into_cache` as it was: generation, sector and
/// slot of the choice, and its table.
fn scan_before(flash: &MockFlash) -> Option<(LocatedRecord, PersistentChildTable)> {
    let mut best: Option<(LocatedRecord, PersistentChildTable)> = None;
    for sector in 0..2 {
        for slot in 0..Journal::SLOTS_PER_SECTOR {
            let record = slot_bytes(flash, sector, slot).try_into().unwrap();
            let Some((generation, version, encoded_len)) = Journal::record_header(record) else {
                continue;
            };
            if best
                .as_ref()
                .is_some_and(|(best, _)| generation <= best.generation)
            {
                continue;
            }
            let encoded = &record[RECORD_ENCODED_OFFSET..RECORD_ENCODED_OFFSET + encoded_len];
            let Ok(table) = decode_before(encoded, version) else {
                continue;
            };
            let located = LocatedRecord {
                generation,
                sector,
                slot,
            };
            best = Some((located, table));
        }
    }
    best
}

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

    /// From so few that two children of one table often have the same.
    fn short_address(&mut self) -> u16 {
        0x0001 + self.below(400) as u16
    }

    /// The bytes of a table of `version`. Most are valid; children in conflict
    /// and undefined values are among them.
    fn encoded(&mut self, version: u8) -> Vec<u8> {
        let mut bytes = std::vec![0xAAu8; 8];
        if self.one_in(16) {
            bytes.fill(self.below(2) as u8 * 0xFF);
        }
        if version >= 5 {
            let flags = [0, 0, 0, 1, 3, 2, 4];
            bytes.push(flags[self.below(flags.len())]);
        }
        let count = match self.below(8) {
            0 => 0,
            // One too many, which has room in a record of version 3.
            1 => MAX_PERSISTED_CHILDREN + self.below(2),
            _ => 1 + self.below(4),
        };
        bytes.push(count as u8);
        for index in 0..count {
            let seed = if self.one_in(64) { 0 } else { index + 1 };
            bytes.extend([seed as u8; 8]);
            let short = if count > 4 {
                0x1000 + index as u16
            } else {
                self.short_address()
            };
            bytes.extend(short.to_le_bytes());
            let mut flags = self.below(8) as u8;
            let mut moved_to = 0xFFFFu16;
            match self.below(8) {
                0 if version >= 3 => flags |= CHILD_FLAG_REMOVAL_PENDING | (1 << 4),
                1 if version >= 4 => {
                    flags |= CHILD_FLAG_REASSIGNMENT_PENDING;
                    moved_to = self.short_address();
                }
                2 if version >= 4 => flags |= CHILD_FLAG_DEPARTURE_PENDING,
                _ => {}
            }
            bytes.push(flags);
            bytes.push(self.below(15) as u8);
            if version >= 4 {
                bytes.extend(moved_to.to_le_bytes());
            }
        }
        match self.below(8) {
            0 => {
                let position = self.below(bytes.len());
                bytes[position] ^= 1 << self.below(8);
            }
            1 => bytes.truncate(self.below(bytes.len())),
            2 if bytes.len() < MAX_ENCODED_CHILD_TABLE_LEN => bytes.push(self.below(256) as u8),
            _ => {}
        }
        bytes
    }
}

#[test]
fn a_table_in_a_record_reads_as_before() {
    let mut random = Random(0x9E37_79B9_7F4A_7C15);
    for version in 2..=5 {
        let mut valid = 0;
        let mut refused = 0;
        for _ in 0..20_000 {
            let bytes = random.encoded(version);
            let before = decode_before(&bytes, version);
            let now =
                EncodedChildTable::parse(&bytes, version).and_then(|encoded| encoded.to_table());
            assert_eq!(now, before, "version {version}: {bytes:02x?}");
            match before {
                Ok(_) => valid += 1,
                Err(_) => refused += 1,
            }
        }
        assert!(valid > 5_000 && refused > 2_000, "{valid} {refused}");
    }
}

/// The whole table is checked in both forms by the same rules.
#[test]
fn a_table_in_ram_is_checked_as_before() {
    let mut random = Random(0xD1B5_4A32_D192_ED03);
    let mut results = [0; 2];
    for _ in 0..20_000 {
        let mut table = PersistentChildTable::new(EPID);
        if random.one_in(8) {
            table.extended_pan_id = [0; 8];
        }
        table.leave_cascade_pending = random.one_in(4);
        table.leave_cascade_rejoin = random.one_in(8);
        for seed in 0..random.below(5) as u8 {
            let mut entry = child(seed, 1 + random.below(20) as u16, 8);
            if random.one_in(3) {
                entry.reassignment_address = Some(1 + random.below(20) as u16);
            }
            entry.ieee_address[0] = 1 + random.below(20) as u8;
            entry.ieee_address[1..].fill(0);
            table.push(entry).unwrap();
        }
        let before = validate_before(&table);
        assert_eq!(table.validate(), before, "{table:?}");
        results[usize::from(before.is_ok())] += 1;
    }
    assert!(results.iter().all(|count| *count > 2_000), "{results:?}");
}

#[test]
fn the_same_record_is_chosen_as_before() {
    let mut random = Random(0xA076_1D64_78BD_642F);
    let mut passed_over = 0;
    let mut equals = 0;
    for _ in 0..3_000 {
        let mut flash = MockFlash::new();
        // Few generations, so that many are equal.
        let generations = 1 + random.below(12);
        let mut newest = None;
        for sector in 0..2 {
            for slot in 0..Journal::SLOTS_PER_SECTOR {
                if random.one_in(3) {
                    continue;
                }
                let version = 2 + random.below(4) as u8;
                let encoded = random.encoded(version);
                let generation = random.below(generations) as u32;
                let mut record = raw_record(generation, version, &encoded);
                match random.below(12) {
                    0 => record[random.below(CHILD_JOURNAL_SLOT_SIZE)] ^= 0x10,
                    1 => record[RECORD_COMMIT_OFFSET..].fill(0xFF),
                    _ => {
                        equals += u32::from(newest == Some(generation));
                        newest = newest.max(Some(generation));
                    }
                }
                let start = sector * CHILD_JOURNAL_SECTOR_SIZE + slot * CHILD_JOURNAL_SLOT_SIZE;
                flash.data[start..start + CHILD_JOURNAL_SLOT_SIZE].copy_from_slice(&record);
            }
        }
        let before = scan_before(&flash);
        let chosen = before.as_ref().map(|(located, _)| *located);
        passed_over += u32::from(newest > chosen.map(|located| located.generation));
        let mut store = journal(flash);
        assert_eq!(store.current(), Ok(chosen));
        assert_eq!(store.load(), Ok(before.map(|(_, table)| table)));
    }
    assert!(passed_over > 300 && equals > 300, "{passed_over} {equals}");
}
